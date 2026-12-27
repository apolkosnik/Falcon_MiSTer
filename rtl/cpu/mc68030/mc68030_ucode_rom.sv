// Motorola MC68030 M10K Entry Decode Table (2048x36b) & Horizontal MicroROM (2048x80b)
// with 16-to-11-bit primary opcode equivalence compressor and 2-level return stack.
// Reference: MC68030UM/AD Sections 1, 8, 9, 10, 11 and M68000PM/AD.

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE BALANCED" *)
module mc68030_ucode_rom
	import mc68030_pkg::*;
#(
	parameter int CPU_MODEL  = MODEL_MC68030,
	parameter     DECODE_HEX = "rtl/cpu/mc68030/rom/mc68030_decode.memh",
	parameter     UCODE_HEX  = "rtl/cpu/mc68030/rom/mc68030_ucode.memh"
) (
	input  wire               clk,
	input  wire               ce,
	input  wire               reset,

	// Primary opcode decode port
	input  wire        [15:0] ir_in,
	input  wire               ir_valid,
	input  wire               decode_latch_en,

	// Microsequencer control & condition inputs
	input  wire               stall,
	input  wire               cond_true,
	input  wire               dispatch_next_ir,
	input  wire               pmmu_walk_req,
	input  wire               fault_inject_req,
	input  wire        [10:0] fault_target_upc,
	input  wire               rte_upc_load_en,
	input  wire        [47:0] rte_upc_state,

	// Decoded instruction entry & active 80-bit microinstruction
	output dec_entry_t        dec_entry,
	output uword_t            uword,
	output logic       [10:0] upc_cur,
	output logic       [47:0] upc_save_state,
	output wire               in_pmmu_walk,
	output wire               pending_dispatch,
	output wire               dec_ready,
	output wire         [1:0] walk_ret_depth
);

	// Idle NOP dispatch vector at end of reset block
	localparam logic [10:0] UPC_IDLE_DISPATCH = 11'h00F;

	// Direct non-EA decode table indices (163 * 12 = 1956..2037)
	localparam logic [10:0] IDX_ILLEGAL      = 11'd1956;
	localparam logic [10:0] IDX_LINEA        = 11'd1957;
	localparam logic [10:0] IDX_LINEF        = 11'd1958;
	localparam logic [10:0] IDX_PMMU_BAD_EA  = 11'd1959;
	localparam logic [10:0] IDX_CPGEN_BAD_EA = 11'd1960;
	localparam logic [10:0] IDX_EXTB_L       = 11'd1961;
	localparam logic [10:0] IDX_MOVEQ        = 11'd1962;
	localparam logic [10:0] IDX_CPBCC_W      = 11'd1963;
	localparam logic [10:0] IDX_CPBCC_L      = 11'd1964;
	localparam logic [10:0] IDX_BCC_BASE     = 11'd1965;
	localparam logic [10:0] IDX_4E_BASE      = 11'd1974;
	localparam logic [10:0] IDX_RSHIFT_BASE  = 11'd1989;
	localparam logic [10:0] IDX_DBF          = 11'd2037;

	localparam bit IS_68020 = (CPU_MODEL == MODEL_MC68020);
	localparam bit IS_68030 = (CPU_MODEL == MODEL_MC68030);

	// -----------------------------------------------------------------------
	// Cyclone V M10K Entry Decode ROM (2048 x 36b) & MicroROM (2048 x 80b)
	// Reset-free synchronous reads ensure 100% M10K block inference.
	// -----------------------------------------------------------------------
	(* ramstyle = "M10K" *) logic [35:0] dec_rom   [0:DEC_DEPTH-1];
	(* ramstyle = "M10K" *) logic [79:0] ucode_rom [0:UCODE_DEPTH-1];

	logic [35:0] dec_q;
	logic [79:0] uword_q;

	initial begin
`ifdef VERILATOR
		int fd;
		fd = $fopen(DECODE_HEX, "r");
		if (fd != 0) begin
			$fclose(fd);
			$readmemh(DECODE_HEX, dec_rom);
			$readmemh(UCODE_HEX, ucode_rom);
		end else begin
			fd = $fopen("../../../rtl/cpu/mc68030/rom/mc68030_decode.memh", "r");
			if (fd != 0) begin
				$fclose(fd);
				$readmemh("../../../rtl/cpu/mc68030/rom/mc68030_decode.memh", dec_rom);
				$readmemh("../../../rtl/cpu/mc68030/rom/mc68030_ucode.memh", ucode_rom);
			end else begin
				$readmemh("../../rtl/cpu/mc68030/rom/mc68030_decode.memh", dec_rom);
				$readmemh("../../rtl/cpu/mc68030/rom/mc68030_ucode.memh", ucode_rom);
			end
		end
`else
		$readmemh(DECODE_HEX, dec_rom);
		$readmemh(UCODE_HEX, ucode_rom);
`endif
	end

	// -----------------------------------------------------------------------
	// 16-bit IR -> 11-bit (0..2047) Primary Opcode Equivalence Compressor
	// -----------------------------------------------------------------------
	logic [10:0] dec_idx_comb;

	always_comb begin : gen_ir_prehash
		logic  [3:0] line;
		logic  [2:0] r11_9;
		logic        b8;
		logic  [1:0] b7_6;
		logic  [2:0] m5_3;
		logic  [2:0] r2_0;
		logic        ea_bad;
		logic  [3:0] ea12;
		logic  [3:0] dst;
		logic        dst_bad;
		logic        use_direct;
		logic [10:0] direct_idx;
		logic  [7:0] grp;
		logic [10:0] c_cls_x3;
		logic [10:0] d_cls;

		line   = ir_in[15:12];
		r11_9  = ir_in[11:9];
		b8     = ir_in[8];
		b7_6   = ir_in[7:6];
		m5_3   = ir_in[5:3];
		r2_0   = ir_in[2:0];

		ea_bad = (m5_3 == 3'b111) && (r2_0 > 3'b100);
		ea12   = (m5_3 != 3'b111) ? {1'b0, m5_3} : (4'd7 + {1'b0, r2_0});

		dst_bad = 1'b0;
		if (ir_in[8:6] != 3'b111) begin
			dst = {1'b0, ir_in[8:6]};
		end else if (r11_9 == 3'b000) begin
			dst = 4'd7;
		end else if (r11_9 == 3'b001) begin
			dst = 4'd8;
		end else begin
			dst     = 4'd0;
			dst_bad = 1'b1;
		end

		c_cls_x3 = (ir_in[11:8] == 4'h0) ? 11'd0 :
		           (ir_in[11:8] == 4'h1) ? 11'd3 : 11'd6;
		d_cls    = (ir_in[7:0] == 8'h00) ? 11'd0 :
		           (ir_in[7:0] == 8'hFF) ? 11'd1 : 11'd2;

		use_direct = 1'b0;
		direct_idx = IDX_ILLEGAL;
		grp        = 8'd0;

		case (line)
			4'h0: begin
				if (ea_bad) begin
					use_direct = 1'b1;
					direct_idx = IDX_ILLEGAL;
				end else if (!b8) begin
					if (!IS_68020 && (r11_9 == 3'd3) && (b7_6 == 2'd3)) begin
						use_direct = 1'b1;
						direct_idx = IDX_ILLEGAL;
					end else begin
						grp = {3'b000, r11_9, b7_6};
					end
				end else begin
					grp = 8'd32 + {6'd0, b7_6};
				end
			end

			4'h1, 4'h2, 4'h3: begin
				if (ea_bad || dst_bad || ((line == 4'h1) && (dst == 4'd1))) begin
					use_direct = 1'b1;
					direct_idx = IDX_ILLEGAL;
				end else if (line == 4'h1) begin
					grp = 8'd36 + ((dst == 4'd0) ? 8'd0 : ({4'd0, dst} - 8'd1));
				end else if (line == 4'h2) begin
					grp = 8'd44 + {4'd0, dst};
				end else begin
					grp = 8'd53 + {4'd0, dst};
				end
			end

			4'h4: begin
				if (!b8) begin
					if (r11_9 <= 3'd6) begin
						if (ea_bad) begin
							use_direct = 1'b1;
							direct_idx = IDX_ILLEGAL;
						end else begin
							grp = 8'd62 + {3'b000, r11_9, b7_6};
						end
					end else if (b7_6 == 2'd0) begin
						use_direct = 1'b1;
						direct_idx = IDX_ILLEGAL;
					end else if (b7_6 == 2'd1) begin
						use_direct = 1'b1;
						if (ir_in[5:4] == 2'b00) begin
							direct_idx = IDX_4E_BASE;
						end else if (m5_3 == 3'd2) begin
							direct_idx = IDX_4E_BASE + 11'd1;
						end else if (m5_3 == 3'd3) begin
							direct_idx = IDX_4E_BASE + 11'd2;
						end else if (m5_3 == 3'd4) begin
							direct_idx = IDX_4E_BASE + 11'd3;
						end else if (m5_3 == 3'd5) begin
							direct_idx = IDX_4E_BASE + 11'd4;
						end else if (m5_3 == 3'd6) begin
							direct_idx = IDX_4E_BASE + 11'd5 + {8'd0, r2_0};
						end else if (r2_0 == 3'd2) begin
							direct_idx = IDX_4E_BASE + 11'd13;
						end else if (r2_0 == 3'd3) begin
							direct_idx = IDX_4E_BASE + 11'd14;
						end else begin
							direct_idx = IDX_ILLEGAL;
						end
					end else if (ea_bad) begin
						use_direct = 1'b1;
						direct_idx = IDX_ILLEGAL;
					end else begin
						grp = (b7_6 == 2'd2) ? 8'd90 : 8'd91;
					end
				end else begin
					if (b7_6 == 2'd1) begin
						use_direct = 1'b1;
						direct_idx = IDX_ILLEGAL;
					end else if ((b7_6 == 2'd3) && (r11_9 == 3'd4) && (m5_3 == 3'd0)) begin
						use_direct = 1'b1;
						direct_idx = IDX_EXTB_L;
					end else if (ea_bad) begin
						use_direct = 1'b1;
						direct_idx = IDX_ILLEGAL;
					end else if (b7_6 == 2'd0) begin
						grp = 8'd92;
					end else if (b7_6 == 2'd2) begin
						grp = 8'd93;
					end else begin
						grp = 8'd94;
					end
				end
			end

			4'h5: begin
				if (ea_bad) begin
					use_direct = 1'b1;
					direct_idx = IDX_ILLEGAL;
				end else if ((ir_in[11:8] == 4'h1) && (ir_in[7:3] == 5'b11_001)) begin
					use_direct = 1'b1;
					direct_idx = IDX_DBF;
				end else if (b7_6 != 2'd3) begin
					grp = (b8 ? 8'd98 : 8'd95) + {6'd0, b7_6};
				end else begin
					grp = 8'd101;
				end
			end

			4'h6: begin
				use_direct = 1'b1;
				direct_idx = IDX_BCC_BASE + c_cls_x3 + d_cls;
			end

			4'h7: begin
				use_direct = 1'b1;
				direct_idx = b8 ? IDX_ILLEGAL : IDX_MOVEQ;
			end

			4'h8: begin
				if (ea_bad) begin
					use_direct = 1'b1;
					direct_idx = IDX_ILLEGAL;
				end else begin
					grp = 8'd102 + {5'd0, ir_in[8:6]};
				end
			end

			4'h9: begin
				if (ea_bad) begin
					use_direct = 1'b1;
					direct_idx = IDX_ILLEGAL;
				end else begin
					grp = 8'd110 + {5'd0, ir_in[8:6]};
				end
			end

			4'hA: begin
				use_direct = 1'b1;
				direct_idx = IDX_LINEA;
			end

			4'hB: begin
				if (ea_bad) begin
					use_direct = 1'b1;
					direct_idx = IDX_ILLEGAL;
				end else begin
					grp = 8'd118 + {5'd0, ir_in[8:6]};
				end
			end

			4'hC: begin
				if (ea_bad) begin
					use_direct = 1'b1;
					direct_idx = IDX_ILLEGAL;
				end else begin
					grp = 8'd126 + {5'd0, ir_in[8:6]};
				end
			end

			4'hD: begin
				if (ea_bad) begin
					use_direct = 1'b1;
					direct_idx = IDX_ILLEGAL;
				end else begin
					grp = 8'd134 + {5'd0, ir_in[8:6]};
				end
			end

			4'hE: begin
				if (b7_6 != 2'd3) begin
					use_direct = 1'b1;
					direct_idx = IDX_RSHIFT_BASE + {5'd0, b7_6, b8, m5_3};
				end else if (ea_bad) begin
					use_direct = 1'b1;
					direct_idx = IDX_ILLEGAL;
				end else begin
					grp = 8'd142 + {4'd0, ir_in[11:8]};
				end
			end

			default: begin // 4'hF
				if (r11_9 == 3'd0) begin
					if (IS_68030 && (ir_in[8:6] == 3'd0)) begin
						if (ea_bad) begin
							use_direct = 1'b1;
							direct_idx = IDX_PMMU_BAD_EA;
						end else begin
							grp = 8'd158;
						end
					end else begin
						use_direct = 1'b1;
						direct_idx = IDX_LINEF;
					end
				end else if (r11_9 == 3'd1) begin
					case (ir_in[8:6])
						3'd0: begin
							if (ea_bad) begin
								use_direct = 1'b1;
								direct_idx = IDX_CPGEN_BAD_EA;
							end else begin
								grp = 8'd159;
							end
						end
						3'd1: begin
							if (ea_bad) begin
								use_direct = 1'b1;
								direct_idx = IDX_LINEF;
							end else begin
								grp = 8'd160;
							end
						end
						3'd2: begin
							use_direct = 1'b1;
							direct_idx = IDX_CPBCC_W;
						end
						3'd3: begin
							use_direct = 1'b1;
							direct_idx = IDX_CPBCC_L;
						end
						3'd4: begin
							if (ea_bad) begin
								use_direct = 1'b1;
								direct_idx = IDX_LINEF;
							end else begin
								grp = 8'd161;
							end
						end
						3'd5: begin
							if (ea_bad) begin
								use_direct = 1'b1;
								direct_idx = IDX_LINEF;
							end else begin
								grp = 8'd162;
							end
						end
						default: begin
							use_direct = 1'b1;
							direct_idx = IDX_LINEF;
						end
					endcase
				end else begin
					use_direct = 1'b1;
					direct_idx = IDX_LINEF;
				end
			end
		endcase

		dec_idx_comb = use_direct ? direct_idx :
		               ({grp, 3'b000} + {1'b0, grp, 2'b00} + {7'd0, ea12});
	end

	// -----------------------------------------------------------------------
	// Sequencer & 2-Level Micro-Subroutine Return Stack State
	// -----------------------------------------------------------------------
	logic [10:0] upc_q;
	logic [10:0] upc_next;
	logic [10:0] upc_next_m10k;

	logic [10:0] uret0_q;
	logic [10:0] uret1_q;
	logic  [1:0] uret_depth_q;
	logic [10:0] uret0_next;
	logic [10:0] uret1_next;
	logic  [1:0] uret_depth_next;

	logic        in_pmmu_walk_q;
	logic  [1:0] walk_ret_depth_q;
	logic        in_pmmu_walk_next;
	logic  [1:0] walk_ret_depth_next;

	logic        pending_dispatch_q;
	logic        pending_dispatch_next;

	logic [15:0] dec_ir_q;
	logic        dec_valid_q;
	dec_entry_t  dec_latched_q;
	logic        latched_valid_q;
	dec_entry_t  dec_latched_next;
	logic        latched_valid_next;

	initial begin
		upc_q              = UPC_RESET_ENTRY;
		uret0_q            = 11'd0;
		uret1_q            = 11'd0;
		uret_depth_q       = 2'd0;
		in_pmmu_walk_q     = 1'b0;
		walk_ret_depth_q   = 2'd0;
		pending_dispatch_q = 1'b0;
		dec_ir_q           = 16'd0;
		dec_valid_q        = 1'b0;
		dec_latched_q      = '0;
		latched_valid_q    = 1'b0;
	end

	// Pure reset-free M10K synchronous reads
	always @(posedge clk) begin
		if (ce || reset) dec_q <= dec_rom[dec_idx_comb];
	end

	always @(posedge clk) begin
		uword_q <= ucode_rom[upc_next_m10k];
	end

	dec_entry_t dec_rom_entry;
	uword_t     uword_cur;
	assign dec_rom_entry = dec_entry_t'(dec_q);
	assign uword_cur     = uword_t'(uword_q);
	wire        dec_q_ready = ir_valid && dec_valid_q && (dec_ir_q == ir_in);

	assign uword          = uword_cur;
	assign dec_entry      = (decode_latch_en || pending_dispatch_q || !latched_valid_q) ?
	                        dec_rom_entry : dec_latched_q;
	assign upc_cur          = upc_q;
	assign upc_save_state   = {dec_entry.op_size, dec_entry.exec_uaddr,
	                           uret_depth_q, uret1_q, uret0_q, upc_q};
	assign in_pmmu_walk     = in_pmmu_walk_q;
	assign pending_dispatch = pending_dispatch_q;
	assign dec_ready        = dec_q_ready;
	assign walk_ret_depth   = walk_ret_depth_q;

	wire eff_cond = (uword_cur.cond_sel == COND_ALWAYS) ? 1'b1 :
	                (uword_cur.cond_sel == COND_NEVER)  ? 1'b0 :
	                                                      cond_true;

	wire mem_bypasses_atc = (uword_cur.mem_op == MEM_PMMU_RD)     ||
	                        (uword_cur.mem_op == MEM_PMMU_RMW_WR) ||
	                        (uword_cur.mem_op == MEM_IACK)        ||
	                        (uword_cur.mem_op == MEM_CIR_RD)      ||
	                        (uword_cur.mem_op == MEM_CIR_WR);

	wire pmmu_walk_trig = pmmu_walk_req && !in_pmmu_walk_q && !mem_bypasses_atc;

	// Precompute unstalled normal next-uPC in parallel so stall / pmmu_walk_trig / fault_inject_req
	// mux at the final single LUT stage right in front of the MicroROM M10K address pins.
	logic [10:0] upc_normal_next;
	always_comb begin
		upc_normal_next = upc_q;
		if (!in_pmmu_walk_q && (pending_dispatch_q || dispatch_next_ir || (uword_cur.seq_op == SEQ_END_INST))) begin
			if (!pending_dispatch_q && (uword_cur.au_op == AU_ADVANCE_IR)) begin
				upc_normal_next = UPC_IDLE_DISPATCH;
			end else if (dec_q_ready) begin
				if (dec_rom_entry.is_linea)
					upc_normal_next = UPC_LINEA_TRAP;
				else if (dec_rom_entry.is_linef)
					upc_normal_next = UPC_LINEF_TRAP;
				else if (dec_rom_entry.is_illegal)
					upc_normal_next = UPC_ILLEGAL_TRAP;
				else if (dec_rom_entry.use_ea_sub)
					upc_normal_next = dec_rom_entry.ea_uaddr;
				else
					upc_normal_next = dec_rom_entry.exec_uaddr;
			end else begin
				upc_normal_next = UPC_IDLE_DISPATCH;
			end
		end else begin
			case (uword_cur.seq_op)
				SEQ_DISPATCH_EXEC: upc_normal_next = dec_entry.exec_uaddr;
				SEQ_CALL:          upc_normal_next = eff_cond ? uword_cur.target_upc : (upc_q + 11'd1);
				SEQ_RET:           upc_normal_next = eff_cond ? uret0_q              : (upc_q + 11'd1);
				SEQ_FAULT_FRAME:   upc_normal_next = (uword_cur.imm16[15:11] == 5'b11001)
				                                   ? fault_target_upc
				                                   : (eff_cond ? uword_cur.target_upc : (upc_q + 11'd1));
				default:           upc_normal_next = eff_cond ? uword_cur.target_upc : (upc_q + 11'd1);
			endcase
		end
	end

	// -----------------------------------------------------------------------
	// Next-uPC & Return Stack Combinational Logic
	// -----------------------------------------------------------------------
	always_comb begin
		uret0_next            = uret0_q;
		uret1_next            = uret1_q;
		uret_depth_next       = uret_depth_q;
		in_pmmu_walk_next     = in_pmmu_walk_q;
		walk_ret_depth_next   = walk_ret_depth_q;
		pending_dispatch_next = pending_dispatch_q;
		dec_latched_next      = dec_latched_q;
		latched_valid_next    = latched_valid_q;

		if (rte_upc_load_en) begin
			uret0_next                  = rte_upc_state[21:11];
			uret1_next                  = rte_upc_state[32:22];
			uret_depth_next             = rte_upc_state[34:33];
			dec_latched_next.exec_uaddr = rte_upc_state[45:35];
			dec_latched_next.op_size    = op_size_t'(rte_upc_state[47:46]);
			latched_valid_next          = 1'b1;
			in_pmmu_walk_next           = 1'b0;
			pending_dispatch_next       = 1'b0;
		end else if (fault_inject_req) begin
			uret0_next            = 11'd0;
			uret1_next            = 11'd0;
			uret_depth_next       = 2'd0;
			in_pmmu_walk_next     = 1'b0;
			pending_dispatch_next = 1'b0;
		end else if (pmmu_walk_trig) begin
			uret1_next          = uret0_q;
			uret0_next          = upc_q;
			walk_ret_depth_next = uret_depth_q;
			uret_depth_next     = (uret_depth_q == 2'd2) ? 2'd2 : (uret_depth_q + 2'd1);
			in_pmmu_walk_next   = 1'b1;
		end else if (!stall) begin
			if (!in_pmmu_walk_q && (pending_dispatch_q || dispatch_next_ir || (uword_cur.seq_op == SEQ_END_INST))) begin
				if (!pending_dispatch_q && (uword_cur.au_op == AU_ADVANCE_IR)) begin
					pending_dispatch_next = 1'b1;
					uret_depth_next       = 2'd0;
				end else if (dec_q_ready) begin
					dec_latched_next      = dec_rom_entry;
					latched_valid_next    = 1'b1;
					pending_dispatch_next = 1'b0;
					in_pmmu_walk_next     = 1'b0;
					uret0_next            = 11'd0;
					uret1_next            = 11'd0;
					uret_depth_next       = 2'd0;
				end else begin
					pending_dispatch_next = 1'b1;
				end
			end else begin
				if (decode_latch_en && dec_q_ready) begin
					dec_latched_next   = dec_rom_entry;
					latched_valid_next = 1'b1;
				end

				case (uword_cur.seq_op)
					SEQ_DISPATCH_EXEC: begin
						uret0_next      = 11'd0;
						uret1_next      = 11'd0;
						uret_depth_next = 2'd0;
					end

					SEQ_CALL: begin
						if (eff_cond) begin
							uret1_next      = uret0_q;
							uret0_next      = upc_q + 11'd1;
							uret_depth_next = (uret_depth_q == 2'd2) ? 2'd2 : (uret_depth_q + 2'd1);
						end
					end

					SEQ_RET: begin
						if (eff_cond) begin
							uret0_next      = uret1_q;
							uret1_next      = 11'd0;
							uret_depth_next = (uret_depth_q == 2'd0) ? 2'd0 : (uret_depth_q - 2'd1);
							if (in_pmmu_walk_q &&
							    ((uret_depth_q == 2'd0) || ((uret_depth_q - 2'd1) == walk_ret_depth_q))) begin
								in_pmmu_walk_next = 1'b0;
							end
						end
					end

					default: begin
						if (in_pmmu_walk_q && (uword_cur.pmmu_op == PMMU_ATC_LOAD) &&
						    eff_cond && (uword_cur.target_upc == UPC_BUS_ERR_LONG)) begin
							in_pmmu_walk_next     = 1'b0;
							uret0_next            = 11'd0;
							uret1_next            = 11'd0;
							uret_depth_next       = 2'd0;
							pending_dispatch_next = 1'b0;
						end
					end
				endcase
			end
		end

		upc_next = rte_upc_load_en  ? rte_upc_state[10:0] :
		           fault_inject_req ? fault_target_upc    :
		           pmmu_walk_trig   ? UPC_PMMU_WALK_ENTRY :
		           stall            ? upc_q               : upc_normal_next;
	end

	assign upc_next_m10k = reset ? UPC_RESET_ENTRY : (ce ? upc_next : upc_q);

	always @(posedge clk) begin
		if (reset) begin
			dec_ir_q           <= 16'd0;
			dec_valid_q        <= 1'b0;
			upc_q              <= UPC_RESET_ENTRY;
			uret0_q            <= 11'd0;
			uret1_q            <= 11'd0;
			uret_depth_q       <= 2'd0;
			in_pmmu_walk_q     <= 1'b0;
			walk_ret_depth_q   <= 2'd0;
			pending_dispatch_q <= 1'b0;
			dec_latched_q      <= '0;
			latched_valid_q    <= 1'b0;
		end else begin
			if (ce) begin
				dec_ir_q           <= ir_in;
				dec_valid_q        <= ir_valid;
				upc_q              <= upc_next;
				uret0_q            <= uret0_next;
				uret1_q            <= uret1_next;
				uret_depth_q       <= uret_depth_next;
				in_pmmu_walk_q     <= in_pmmu_walk_next;
				walk_ret_depth_q   <= walk_ret_depth_next;
				pending_dispatch_q <= pending_dispatch_next;
				dec_latched_q      <= dec_latched_next;
				latched_valid_q    <= latched_valid_next;
			end
		end
	end

endmodule
