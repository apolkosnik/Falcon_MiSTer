// Motorola MC68030 3-Stage Instruction Pipe (Stages B, C, D) & Autonomous Address Unit (AU).
// Reference: MC68030UM/AD Sections 1.2, 2.2, 7.1, 8.2, 8.4, 11.1.

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE BALANCED" *)
module mc68030_pipe_au
	import mc68030_pkg::*;
(
	input  wire               clk,
	input  wire               ce,
	input  wire               reset,
	input  wire               sr_s,

	// Prefetch interface to mc68030_cache_biu
	output logic              ifetch_req,
	output logic       [31:0] ifetch_la,
	output logic        [2:0] ifetch_fc,
	input  wire               ifetch_ready,
	input  wire        [31:0] ifetch_rdata,
	input  wire               ifetch_berr,
	input  wire               ifetch_mmu_fault,

	// Stage D / C / B outputs to decoder, sequencer, and fault framing
	output logic              pipe_ir_valid,
	output logic       [15:0] pipe_ir,
	output logic       [31:0] pipe_ir_pc,
	output logic              pipe_ir_fault,
	output logic              pipe_ext16_valid,
	output logic       [15:0] pipe_ext16,
	output logic              pipe_ext32_valid,
	output logic       [31:0] pipe_ext32,
	output logic              pipe_ext_fault,
	output logic       [15:0] pipe_stage_b,
	output logic       [15:0] pipe_stage_c,
	output logic       [31:0] pipe_stage_b_addr,

	// Autonomous Address Unit & pipe control
	input  au_op_t            au_op,
	input  wire               au_mar_we,
	input  op_size_t          op_size,
	input  wire               an_is_a7,
	input  wire        [31:0] au_base,
	input  wire        [31:0] au_index,
	input  wire         [1:0] au_scale,
	input  wire        [31:0] au_disp,

	// Branch / exception redirect & Format $A/$B RTE pipe restoration
	input  wire               ifetch_suppress,
	input  wire               pc_load_en,
	input  wire        [31:0] pc_load_val,
	input  wire               pipe_restore_en,
	input  wire        [15:0] pipe_restore_b,
	input  wire        [15:0] pipe_restore_c,
	input  wire        [31:0] pipe_restore_b_addr,

	// Computed effective address, Memory Address Register, and next stream PC
	output logic       [31:0] au_out,
	output logic       [31:0] mar_out,
	output wire        [31:0] pipe_next_pc,
	output wire               pipe_stage_c_fault,
	output wire               pipe_stage_b_fault,
	output wire               pipe_ext_flt_latched,
	output wire         [1:0] pipe_ext_take      // extension words consumed in this clock (with ce)
);

	// -----------------------------------------------------------------------
	// 3-Stage Instruction Pipe (D, C, B) + 32-bit Prefetch Holding Buffer
	// Stages C, B, H0, H1 are strictly sequential (b_pc == c_pc+2, h0 == c_pc+4).
	// -----------------------------------------------------------------------
	logic        d_valid_q, c_valid_q, b_valid_q;
	logic [15:0] d_word_q,  c_word_q,  b_word_q;
	logic [31:0] d_pc_q,    c_pc_q;
	logic        flt_d_q,   flt_c_q,   flt_b_q;

	logic  [1:0] h_cnt_q;
	logic [15:0] h0_word_q, h1_word_q;
	logic        h0_flt_q,  h1_flt_q;

	logic [31:0] fetch_ptr_q;
	logic        fetch_halt_flt_q;
	logic        ext_flt_latched_q;
	logic [31:0] mar_q;

	initial begin
		d_valid_q         = 1'b0;
		c_valid_q         = 1'b0;
		b_valid_q         = 1'b0;
		d_word_q          = 16'd0;
		c_word_q          = 16'd0;
		b_word_q          = 16'd0;
		d_pc_q            = 32'd0;
		c_pc_q            = 32'd0;
		flt_d_q           = 1'b0;
		flt_c_q           = 1'b0;
		flt_b_q           = 1'b0;
		h_cnt_q           = 2'd0;
		h0_word_q         = 16'd0;
		h1_word_q         = 16'd0;
		h0_flt_q          = 1'b0;
		h1_flt_q          = 1'b0;
		fetch_ptr_q       = 32'd0;
		fetch_halt_flt_q  = 1'b0;
		ext_flt_latched_q = 1'b0;
		mar_q             = 32'd0;
	end

	wire        do_pc_redirect = pc_load_en || (au_op == AU_LOAD_PC_A);
	wire [31:0] redirect_pc    = pc_load_en ? pc_load_val : au_base;

	wire consume_ext16_req = (au_op == AU_CONSUME_EXT16) ||
	                         (au_op == AU_DISP16)        ||
	                         (au_op == AU_PC_DISP16)     ||
	                         ((au_op == AU_BRIEF_IDX) && c_valid_q);
	wire consume_ext32_req = (au_op == AU_CONSUME_EXT32);

	wire ext_flt_comb = (consume_ext16_req && c_valid_q && flt_c_q) ||
	                    (consume_ext32_req && ((c_valid_q && flt_c_q) || (b_valid_q && flt_b_q)));

	assign pipe_ext_take = (pipe_restore_en || do_pc_redirect || ext_flt_comb) ? 2'd0 :
	                       (consume_ext16_req && c_valid_q)                     ? 2'd1 :
	                       (consume_ext32_req && c_valid_q && b_valid_q)        ? 2'd2 : 2'd0;

	// Prefetch request & outputs (3-stage D/C/B pipe: fetch only when Stage B & holding latch empty)
	wire room_for_fetch = !b_valid_q && (h_cnt_q == 2'd0);

	assign ifetch_fc  = {sr_s, 2'b10};
	assign ifetch_la  = {fetch_ptr_q[31:2], 2'b00};
	assign ifetch_req = !reset && !ifetch_suppress &&
	                    !fetch_halt_flt_q && room_for_fetch;

	wire ifetch_fault_in = ifetch_berr || ifetch_mmu_fault;
	wire ifetch_accept   = ifetch_req && (ifetch_ready || ifetch_fault_in);

	// Shared sequential PC increments (collapses pipe_restore_en +/-2 into existing +4 adders)
	wire [31:0] rest_b_even     = {pipe_restore_b_addr[31:1], 1'b0};
	wire [31:0] next_pc_comb    = c_valid_q ? c_pc_q : fetch_ptr_q;
	wire [31:0] c_plus_2        = next_pc_comb + 32'd2;
	wire [31:0] base_plus_4     = (pipe_restore_en ? rest_b_even : next_pc_comb) +
	                              (pipe_restore_en ? 32'd2 : 32'd4);
	wire [31:0] c_step4_rest_m2 = (pipe_restore_en ? rest_b_even : c_pc_q) +
	                              (pipe_restore_en ? 32'hFFFF_FFFE : 32'd4);
	wire [31:0] fetch_word_next = {fetch_ptr_q[31:2] + 30'd1, 2'b00};

	// Stage D / C / B outputs
	assign pipe_ir_valid     = d_valid_q;
	assign pipe_ir           = d_valid_q ? d_word_q : 16'd0;
	assign pipe_ir_pc        = d_valid_q ? d_pc_q   : fetch_ptr_q;
	assign pipe_ir_fault     = d_valid_q && flt_d_q;

	assign pipe_ext16_valid  = c_valid_q;
	assign pipe_ext16        = c_valid_q ? c_word_q : 16'd0;
	assign pipe_ext32_valid  = c_valid_q && b_valid_q;
	assign pipe_ext32        = {c_valid_q ? c_word_q : 16'd0,
	                            b_valid_q ? b_word_q : 16'd0};
	assign pipe_ext_fault    = ext_flt_comb || ext_flt_latched_q;

	assign pipe_stage_c      = c_valid_q ? c_word_q : 16'd0;
	assign pipe_stage_b      = b_valid_q ? b_word_q : 16'd0;
	assign pipe_stage_b_addr  = d_valid_q ? c_plus_2 : base_plus_4;
	assign pipe_next_pc         = next_pc_comb;
	assign pipe_stage_c_fault   = c_valid_q && flt_c_q;
	assign pipe_stage_b_fault   = b_valid_q && flt_b_q;
	assign pipe_ext_flt_latched = ext_flt_latched_q;

	// -----------------------------------------------------------------------
	// Autonomous Address Unit (AU) Single Shared 3-Input 32-Bit Adder
	// -----------------------------------------------------------------------
	logic [31:0] stride;
	logic [31:0] scaled_index;
	logic [31:0] ext16_sx;
	logic [31:0] brief_d8_sx;
	logic [31:0] au_a, au_b, au_c, au_sum;
	logic [31:0] mar_next;

	always_comb begin
		case (op_size)
			SZ_BYTE: stride = an_is_a7 ? 32'd2 : 32'd1;
			SZ_WORD: stride = 32'd2;
			default: stride = 32'd4;
		endcase

		case (au_scale)
			2'b00: scaled_index = au_index;
			2'b01: scaled_index = {au_index[30:0], 1'b0};
			2'b10: scaled_index = {au_index[29:0], 2'b00};
			2'b11: scaled_index = {au_index[28:0], 3'b000};
		endcase

		ext16_sx    = c_valid_q ? {{16{c_word_q[15]}}, c_word_q} : au_disp;
		brief_d8_sx = c_valid_q ? {{24{c_word_q[7]}}, c_word_q[7:0]} :
		                          {{24{au_disp[7]}}, au_disp[7:0]};

		au_a = au_base;
		au_b = 32'd0;
		au_c = 32'd0;

		case (au_op)
			AU_POSTINC:   begin au_a = au_base;      au_b = stride;       end
			AU_PREDEC:    begin au_a = au_base;      au_b = ~stride;      au_c = 32'd1; end
			AU_DISP16:    begin au_a = au_base;      au_b = ext16_sx;     end
			AU_PC_DISP16: begin au_a = pipe_next_pc; au_b = ext16_sx;     end
			AU_BRIEF_IDX: begin au_a = au_base;      au_b = scaled_index; au_c = brief_d8_sx; end
			AU_ADD_DISP:  begin au_a = au_base;      au_b = au_disp;      end
			AU_ADD_INDEX: begin au_a = au_base;      au_b = scaled_index; end
			AU_LOAD_MAR_A:begin au_a = au_base;                           end
			AU_INC_MAR:   begin au_a = mar_q;        au_b = stride;       end
			AU_DEC_MAR:   begin au_a = mar_q;        au_b = ~stride;      au_c = 32'd1; end
			default:      begin au_a = mar_q;                             end
		endcase

		au_sum = au_a + au_b + au_c;
		au_out = (au_op == AU_CONSUME_EXT32) ? pipe_ext32 : au_sum;

		case (au_op)
			AU_CONSUME_EXT16,
			AU_CONSUME_EXT32,
			AU_LOAD_PC_A,
			AU_NOP,
			AU_ADVANCE_IR:    mar_next = mar_q;
			AU_POSTINC:       mar_next = au_base;
			default:          mar_next = au_sum;
		endcase
	end

	assign mar_out = mar_q;

	// -----------------------------------------------------------------------
	// Next-State Pipe Shift, Branch Flush, RTE Restore, and Prefetch Enqueue
	// -----------------------------------------------------------------------
	logic        d_valid_n, c_valid_n, b_valid_n;
	logic [15:0] d_word_n,  c_word_n,  b_word_n;
	logic [31:0] d_pc_n,    c_pc_n;
	logic        flt_d_n,   flt_c_n,   flt_b_n;
	logic  [1:0] h_cnt_n;
	logic [15:0] h0_word_n, h1_word_n;
	logic        h0_flt_n,  h1_flt_n;
	logic [31:0] fetch_ptr_n;
	logic        fetch_halt_flt_n;
	logic        ext_flt_latched_n;

	always_comb begin : gen_pipe_next
		logic [15:0] in_w0, in_w1;
		logic [31:0] in_pc0, in_pc1;
		logic        in_flt;

		d_valid_n         = d_valid_q;
		c_valid_n         = c_valid_q;
		b_valid_n         = b_valid_q;
		d_word_n          = d_word_q;
		c_word_n          = c_word_q;
		b_word_n          = b_word_q;
		d_pc_n            = d_pc_q;
		c_pc_n            = c_pc_q;
		flt_d_n           = flt_d_q;
		flt_c_n           = flt_c_q;
		flt_b_n           = flt_b_q;
		h_cnt_n           = h_cnt_q;
		h0_word_n         = h0_word_q;
		h1_word_n         = h1_word_q;
		h0_flt_n          = h0_flt_q;
		h1_flt_n          = h1_flt_q;
		fetch_ptr_n       = fetch_ptr_q;
		fetch_halt_flt_n  = fetch_halt_flt_q;
		ext_flt_latched_n = ext_flt_latched_q;

		in_w0       = 16'd0;
		in_w1       = 16'd0;
		in_pc0      = 32'd0;
		in_pc1      = 32'd0;
		in_flt      = 1'b0;

		if (pipe_restore_en) begin
			if (pc_load_en) begin
				d_valid_n = 1'b0;
				d_word_n  = 16'd0;
				d_pc_n    = redirect_pc;
				flt_d_n   = 1'b0;
			end else if (pc_load_val[31:1] != 31'd0) begin
				d_valid_n = 1'b1;
				d_pc_n    = {pc_load_val[31:1], 1'b0};
				flt_d_n   = 1'b0;
			end
			c_valid_n         = ~pipe_restore_b_addr[0];
			c_word_n          = pipe_restore_c;
			c_pc_n            = c_step4_rest_m2;
			flt_c_n           = 1'b0;
			b_valid_n         = (~pipe_restore_b_addr[0]) & (~pc_load_val[0]);
			b_word_n          = pipe_restore_b;
			flt_b_n           = 1'b0;
			h_cnt_n           = 2'd0;
			fetch_ptr_n       = pipe_restore_b_addr[0] ? c_step4_rest_m2 :
			                    pc_load_val[0]         ? rest_b_even     : base_plus_4;
			fetch_halt_flt_n  = 1'b0;
			ext_flt_latched_n = 1'b0;
		end else if (do_pc_redirect) begin
			d_valid_n         = 1'b0;
			c_valid_n         = 1'b0;
			b_valid_n         = 1'b0;
			flt_d_n           = 1'b0;
			flt_c_n           = 1'b0;
			flt_b_n           = 1'b0;
			h_cnt_n           = 2'd0;
			fetch_ptr_n       = redirect_pc;
			fetch_halt_flt_n  = 1'b0;
			ext_flt_latched_n = 1'b0;
		end else begin
			// Step 1: Consume from Stage D or Stage C / C:B
			if (ext_flt_comb) begin
				ext_flt_latched_n = 1'b1;
			end else if (au_op == AU_ADVANCE_IR) begin
				ext_flt_latched_n = 1'b0;
				d_valid_n         = c_valid_n;
				d_word_n          = c_word_n;
				d_pc_n            = c_pc_n;
				flt_d_n           = flt_c_n;

				c_valid_n         = b_valid_n;
				c_word_n          = b_word_n;
				c_pc_n            = c_plus_2;
				flt_c_n           = flt_b_n;

				if (h_cnt_n != 2'd0) begin
					b_valid_n = 1'b1;
					b_word_n  = h0_word_n;
					flt_b_n   = h0_flt_n;
					h0_word_n = h1_word_n;
					h0_flt_n  = h1_flt_n;
					h_cnt_n   = h_cnt_n - 2'd1;
				end else begin
					b_valid_n = 1'b0;
					flt_b_n   = 1'b0;
				end
			end else if (consume_ext16_req && c_valid_n) begin
				c_valid_n = b_valid_n;
				c_word_n  = b_word_n;
				c_pc_n    = c_plus_2;
				flt_c_n   = flt_b_n;

				if (h_cnt_n != 2'd0) begin
					b_valid_n = 1'b1;
					b_word_n  = h0_word_n;
					flt_b_n   = h0_flt_n;
					h0_word_n = h1_word_n;
					h0_flt_n  = h1_flt_n;
					h_cnt_n   = h_cnt_n - 2'd1;
				end else begin
					b_valid_n = 1'b0;
					flt_b_n   = 1'b0;
				end
			end else if (consume_ext32_req && c_valid_n && b_valid_n) begin
				c_pc_n = c_step4_rest_m2;
				if (h_cnt_n == 2'd2) begin
					c_valid_n = 1'b1;
					c_word_n  = h0_word_n;
					flt_c_n   = h0_flt_n;
					b_valid_n = 1'b1;
					b_word_n  = h1_word_n;
					flt_b_n   = h1_flt_n;
					h_cnt_n   = 2'd0;
				end else if (h_cnt_n == 2'd1) begin
					c_valid_n = 1'b1;
					c_word_n  = h0_word_n;
					flt_c_n   = h0_flt_n;
					b_valid_n = 1'b0;
					flt_b_n   = 1'b0;
					h_cnt_n   = 2'd0;
				end else begin
					c_valid_n = 1'b0;
					flt_c_n   = 1'b0;
					b_valid_n = 1'b0;
					flt_b_n   = 1'b0;
				end
			end

			// Step 2: Collapse bubbles from holding buffer into B and C
			if (!b_valid_n && (h_cnt_n != 2'd0)) begin
				b_valid_n = 1'b1;
				b_word_n  = h0_word_n;
				flt_b_n   = h0_flt_n;
				h0_word_n = h1_word_n;
				h0_flt_n  = h1_flt_n;
				h_cnt_n   = h_cnt_n - 2'd1;
			end
			if (!c_valid_n && b_valid_n) begin
				c_valid_n = 1'b1;
				c_word_n  = b_word_n;
				flt_c_n   = flt_b_n;
				b_valid_n = 1'b0;
				flt_b_n   = 1'b0;
			end

			// Step 3: Enqueue incoming 32-bit big-endian longword prefetch
			if (ifetch_accept) begin
				in_flt = ifetch_fault_in;
				if (in_flt) begin
					fetch_halt_flt_n = 1'b1;
				end

				if (fetch_ptr_q[1]) begin
					// Unaligned +2 entry: discard upper half [31:16], keep lower [15:0]
					in_w0       = ifetch_rdata[15:0];
					in_pc0      = fetch_ptr_q;
					fetch_ptr_n = fetch_word_next;

					if (!d_valid_n && !c_valid_n && !b_valid_n) begin
						d_valid_n = 1'b1;
						d_word_n  = in_w0;
						d_pc_n    = in_pc0;
						flt_d_n   = in_flt;
					end else if (!c_valid_n && !b_valid_n) begin
						c_valid_n = 1'b1;
						c_word_n  = in_w0;
						c_pc_n    = in_pc0;
						flt_c_n   = in_flt;
					end else if (!b_valid_n) begin
						b_valid_n = 1'b1;
						b_word_n  = in_w0;
						flt_b_n   = in_flt;
					end else if (h_cnt_n == 2'd0) begin
						h0_word_n = in_w0;
						h0_flt_n  = in_flt;
						h_cnt_n   = 2'd1;
					end else if (h_cnt_n == 2'd1) begin
						h1_word_n = in_w0;
						h1_flt_n  = in_flt;
						h_cnt_n   = 2'd2;
					end
				end else begin
					// Aligned +0 fetch: enqueue upper [31:16] then lower [15:0]
					in_w0       = ifetch_rdata[31:16];
					in_pc0      = {fetch_ptr_q[31:2], 2'b00};
					in_w1       = ifetch_rdata[15:0];
					in_pc1      = {fetch_ptr_q[31:2], 2'b10};
					fetch_ptr_n = fetch_word_next;

					// Word 0 (upper 16b)
					if (!d_valid_n && !c_valid_n && !b_valid_n) begin
						d_valid_n = 1'b1;
						d_word_n  = in_w0;
						d_pc_n    = in_pc0;
						flt_d_n   = in_flt;
					end else if (!c_valid_n && !b_valid_n) begin
						c_valid_n = 1'b1;
						c_word_n  = in_w0;
						c_pc_n    = in_pc0;
						flt_c_n   = in_flt;
					end else if (!b_valid_n) begin
						b_valid_n = 1'b1;
						b_word_n  = in_w0;
						flt_b_n   = in_flt;
					end else if (h_cnt_n == 2'd0) begin
						h0_word_n = in_w0;
						h0_flt_n  = in_flt;
						h_cnt_n   = 2'd1;
					end

					// Word 1 (lower 16b)
					if (!c_valid_n && !b_valid_n) begin
						c_valid_n = 1'b1;
						c_word_n  = in_w1;
						c_pc_n    = in_pc1;
						flt_c_n   = in_flt;
					end else if (!b_valid_n) begin
						b_valid_n = 1'b1;
						b_word_n  = in_w1;
						flt_b_n   = in_flt;
					end else if (h_cnt_n == 2'd0) begin
						h0_word_n = in_w1;
						h0_flt_n  = in_flt;
						h_cnt_n   = 2'd1;
					end else if (h_cnt_n == 2'd1) begin
						h1_word_n = in_w1;
						h1_flt_n  = in_flt;
						h_cnt_n   = 2'd2;
					end
				end
			end
		end
	end

	always @(posedge clk) begin
		if (reset) begin
			d_valid_q         <= 1'b0;
			c_valid_q         <= 1'b0;
			b_valid_q         <= 1'b0;
			d_word_q          <= 16'd0;
			c_word_q          <= 16'd0;
			b_word_q          <= 16'd0;
			d_pc_q            <= 32'd0;
			c_pc_q            <= 32'd0;
			flt_d_q           <= 1'b0;
			flt_c_q           <= 1'b0;
			flt_b_q           <= 1'b0;
			h_cnt_q           <= 2'd0;
			h0_word_q         <= 16'd0;
			h1_word_q         <= 16'd0;
			h0_flt_q          <= 1'b0;
			h1_flt_q          <= 1'b0;
			fetch_ptr_q       <= 32'd0;
			fetch_halt_flt_q  <= 1'b0;
			ext_flt_latched_q <= 1'b0;
			mar_q             <= 32'd0;
		end else if (ce) begin
			d_valid_q         <= d_valid_n;
			c_valid_q         <= c_valid_n;
			b_valid_q         <= b_valid_n;
			d_word_q          <= d_word_n;
			c_word_q          <= c_word_n;
			b_word_q          <= b_word_n;
			d_pc_q            <= d_pc_n;
			c_pc_q            <= c_pc_n;
			flt_d_q           <= flt_d_n;
			flt_c_q           <= flt_c_n;
			flt_b_q           <= flt_b_n;
			h_cnt_q           <= h_cnt_n;
			h0_word_q         <= h0_word_n;
			h1_word_q         <= h1_word_n;
			h0_flt_q          <= h0_flt_n;
			h1_flt_q          <= h1_flt_n;
			fetch_ptr_q       <= fetch_ptr_n;
			fetch_halt_flt_q  <= fetch_halt_flt_n;
			ext_flt_latched_q <= ext_flt_latched_n;
			if (au_mar_we) begin
				mar_q <= mar_next;
			end
		end
	end

endmodule
