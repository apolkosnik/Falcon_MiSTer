// Clean-sheet MC68882 Coprocessor Interface Register (CIR) Bus Unit,
// Conversion Unit (CU) FMOVE concurrency interlock, and $0000/$1F38/$1FD4 FSAVE/FRESTORE engine.
// Reference: Motorola MC68881UM/AD & MC68030UM/AD.

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA" *)
module mc68882_cir_biu
	import mc68882_pkg::*;
#(
	parameter bit FPU_MODEL = 1'b1 // 0 = MC68881 ($1F18/$1FB4), 1 = MC68882 ($1F38/$1FD4 + CU overlap)
) (
	input  logic                clk,          // 40 MHz FPU core clock (posedge only)
	input  logic                reset,

	// MC68030 CPU-Space Coprocessor Bus (FC=7, A[19:16]=4'b0010, CpID=3'b001)
	input  logic                fpu_cs,
	input  logic                cpu_as_n,
	input  logic                cpu_ds_n,
	input  logic                cpu_rw,
	input  logic          [1:0] cpu_siz,
	input  logic          [4:0] cpu_addr,
	input  logic         [31:0] cpu_wdata,
	output logic         [31:0] fpu_rdata,
	output logic                fpu_dsack0_n,
	output logic                fpu_dsack1_n,

	// Unified 256 x 80-bit M10K direct access port
	output logic          [7:0] biu_raddr,
	input  logic         [79:0] biu_rdata,
	output logic          [2:0] biu_we3,
	output logic          [7:0] biu_waddr,
	output logic         [31:0] biu_wdata32,
	output logic                biu_w_copy_ram,
	input  logic          [7:0] fp_valid_mask,
	output logic                fp_reset_null,

	// APU command & result interface
	output logic                apu_abort,
	output logic                cmd_valid,
	output logic                cmd_from_cu,
	output fpu_cmd_kind_e       cmd_kind,
	output logic          [6:0] cmd_opmode,
	output logic          [2:0] cmd_fmt,
	output logic          [2:0] cmd_src_fp,
	output logic          [2:0] cmd_dst_fp,
	output logic          [2:0] cmd_cos_fp,
	output logic                cmd_is_fsincos,
	output logic signed   [6:0] cmd_k_factor,
	output logic                biu_op_we,
	output logic          [1:0] biu_op_widx,
	output logic          [3:0] biu_op_be4,
	output logic         [31:0] biu_op_wdata,
	output logic          [1:0] fpcr_rnd_mode,
	output logic          [1:0] fpcr_rnd_prec,
	output logic                fpcr_exc_en_zero,

	input  logic                apu_busy,
	input  logic                apu_done,
	input  logic          [7:0] apu_dst_mask,
	output logic          [1:0] biu_res_widx,
	input  logic         [31:0] apu_res_word,
	input  logic          [3:0] res_cc,
	input  logic                res_cc_we,
	input  logic          [7:0] res_quot,
	input  logic                res_quot_we,
	input  logic          [7:0] res_exc,
	input  logic          [4:0] res_aexc,

	// $1FD4 Busy FSAVE / FRESTORE snapshot bus
	output logic                snap_freeze,
	output logic                snap_rd_en,
	output logic          [5:0] snap_idx,
	output logic          [1:0] snap_sub,
	input  logic         [31:0] snap_rdata,
	output logic                snap_we,
	output logic         [31:0] snap_wdata,
	input  logic                apu_can_snap
);

	// -----------------------------------------------------------------------
	// Pure Helpers: Opmode Legality, Transfer Lengths, Exception Priority & CC
	// -----------------------------------------------------------------------
	function automatic logic is_valid_opmode(input logic [6:0] op);
		if (op[6]) is_valid_opmode = 1'b0;
		else case (op[5:4])
			2'b00:   is_valid_opmode = (op[3:0] != 4'h5) && (op[3:0] != 4'h7) && (op[3:0] != 4'hB);
			2'b01:   is_valid_opmode = !(op[1:0] == 2'b11 && op[3:2] != 2'b11);
			2'b10:   is_valid_opmode = !op[3] || (op[2:0] == 3'b000);
			default: is_valid_opmode = !op[3] || (!op[2] && !op[0]);
		endcase
	endfunction

	function automatic logic [3:0] fmt_xfer_bytes(input logic [2:0] fmt);
		case (fmt)
			FMT_BYTE:   fmt_xfer_bytes = 4'd1;
			FMT_WORD:   fmt_xfer_bytes = 4'd2;
			FMT_LONG:   fmt_xfer_bytes = 4'd4;
			FMT_SINGLE: fmt_xfer_bytes = 4'd4;
			FMT_DOUBLE: fmt_xfer_bytes = 4'd8;
			default:    fmt_xfer_bytes = 4'd12; // FMT_EXT, FMT_PACKED, FMT_PACKDY
		endcase
	endfunction

	function automatic logic [3:0] cr_xfer_bytes(input logic [2:0] mask);
		case (mask)
			3'b000:                   cr_xfer_bytes = 4'd0;
			3'b001, 3'b010, 3'b100:   cr_xfer_bytes = 4'd4;
			3'b011, 3'b101, 3'b110:   cr_xfer_bytes = 4'd8;
			default:                  cr_xfer_bytes = 4'd12;
		endcase
	endfunction

	// MC68881UM Table 6-1 exception vector priority (BSUN > SNAN > OPERR > OVFL > UNFL > DZ > INEX)
	function automatic logic [7:0] exc_to_vec(input logic [7:0] en_exc);
		if      (en_exc[EXC_BSUN])  exc_to_vec = 8'd48;
		else if (en_exc[EXC_SNAN])  exc_to_vec = 8'd54;
		else if (en_exc[EXC_OPERR]) exc_to_vec = 8'd52;
		else if (en_exc[EXC_OVFL])  exc_to_vec = 8'd53;
		else if (en_exc[EXC_UNFL])  exc_to_vec = 8'd51;
		else if (en_exc[EXC_DZ])    exc_to_vec = 8'd50;
		else if (en_exc[EXC_INEX2]) exc_to_vec = 8'd49;
		else if (en_exc[EXC_INEX1]) exc_to_vec = 8'd49;
		else                        exc_to_vec = 8'd0;
	endfunction

	// MC68881UM/AD Table 4-5: 32 IEEE conditional predicates (bits [3:0] select test; bit [4] enables BSUN)
	function automatic logic eval_fp_cond(input logic [3:0] cond, input logic n, input logic z, input logic nan);
		begin
			case (cond)
				4'h0: eval_fp_cond = 1'b0;              // F / SF
				4'h1: eval_fp_cond = z;                 // EQ / SEQ
				4'h2: eval_fp_cond = ~(nan | z | n);    // OGT / GT
				4'h3: eval_fp_cond = z | ~(nan | n);    // OGE / GE
				4'h4: eval_fp_cond = n & ~(nan | z);    // OLT / LT
				4'h5: eval_fp_cond = z | (n & ~nan);    // OLE / LE
				4'h6: eval_fp_cond = ~(nan | z);        // OGL / GL
				4'h7: eval_fp_cond = ~nan;              // OR / GLE
				4'h8: eval_fp_cond = nan;               // UN / NGLE
				4'h9: eval_fp_cond = nan | z;           // UEQ / NGL
				4'hA: eval_fp_cond = nan | ~(n | z);    // UGT / NLE
				4'hB: eval_fp_cond = nan | z | ~n;      // UGE ($0B) / NLT ($1B)
				4'hC: eval_fp_cond = nan | (n & ~z);    // ULT ($0C) / NGE ($1C)
				4'hD: eval_fp_cond = nan | z | n;       // ULE / NGT
				4'hE: eval_fp_cond = ~z;                // NE / SNE
				4'hF: eval_fp_cond = 1'b1;              // T / ST
			endcase
		end
	endfunction

	// Highest set bit index in 8-bit FMOVEM register mask (7 down to 0)
	function automatic logic [2:0] msb_idx8(input logic [7:0] m);
		if      (m[7]) msb_idx8 = 3'd7;
		else if (m[6]) msb_idx8 = 3'd6;
		else if (m[5]) msb_idx8 = 3'd5;
		else if (m[4]) msb_idx8 = 3'd4;
		else if (m[3]) msb_idx8 = 3'd3;
		else if (m[2]) msb_idx8 = 3'd2;
		else if (m[1]) msb_idx8 = 3'd1;
		else           msb_idx8 = m[0] ? 3'd0 : 3'd0;
	endfunction

	function automatic logic op_writes_fpn(input fpu_cmd_kind_e kind, input logic [6:0] op);
		case (kind)
			FPU_CMD_FMOVECR: op_writes_fpn = 1'b1;
			FPU_CMD_REG_OP,
			FPU_CMD_MEM_OP:  op_writes_fpn = (op != 7'h38) && (op != 7'h3A);
			default:         op_writes_fpn = 1'b0;
		endcase
	endfunction

	// -----------------------------------------------------------------------
	// State Encodings
	// -----------------------------------------------------------------------
	typedef enum logic [3:0] {
		BIU_IDLE           = 4'd0,
		BIU_CMD_PEND       = 4'd1,
		BIU_COND_PEND      = 4'd2,
		BIU_XFER_IN        = 4'd3,
		BIU_GET_DYN_K      = 4'd4,
		BIU_WAIT_APU       = 4'd5,
		BIU_XFER_OUT       = 4'd6,
		BIU_MOVEM_GET_MASK = 4'd7,
		BIU_MOVEM_IN       = 4'd8,
		BIU_MOVEM_OUT      = 4'd9,
		BIU_EXC_HOLD       = 4'd10
	} biu_state_t;

	typedef enum logic [2:0] {
		COMMIT_IDLE   = 3'd0,
		COMMIT_RD_T1  = 3'd1,
		COMMIT_WR_FPC = 3'd2,
		COMMIT_RD_T0  = 3'd3,
		COMMIT_WR_FPN = 3'd4
	} commit_state_t;

	typedef enum logic [1:0] {
		FSAVE_NONE = 2'd0,
		FSAVE_IDLE = 2'd1,
		FSAVE_BUSY = 2'd2
	} fsave_mode_t;

	typedef enum logic [2:0] {
		FREST_NONE            = 3'd0,
		FREST_NULL            = 3'd1,
		FREST_IDLE            = 3'd2,
		FREST_IDLE_DATA       = 3'd3,
		FREST_BUSY_WAIT_ABORT = 3'd4,
		FREST_BUSY_DATA       = 3'd5,
		FREST_ERR             = 3'd6
	} frest_mode_t;

	// -----------------------------------------------------------------------
	// Architectural & Internal Registers (all posedge clk)
	// -----------------------------------------------------------------------
	logic [15:4] fpcr_12_q;
	logic [27:3] fpsr_25_q;
	wire  [31:0] fpcr_q = {16'd0, fpcr_12_q, 4'd0};
	wire  [31:0] fpsr_q = {4'd0, fpsr_25_q, 3'd0};

	// M10K storage for opaddr(4), fpiar(5), cu_buf_fpiar(3), cu_buf_mem_raw[0..2](0..2)
	(* ramstyle = "M10K, no_rw_check" *) reg [3:0][7:0] biu_ram [0:15];
	reg   [31:0] biu_ram_q;
`ifdef VERILATOR
	initial begin
		for (int i = 0; i < 16; i++) biu_ram[i] = 32'd0;
		biu_ram_q = 32'd0;
	end
`endif

	biu_state_t    biu_state_q;
	commit_state_t commit_state_q;
	fsave_mode_t   fsave_mode_q;
	frest_mode_t   frest_mode_q;

	logic        in_null_q;
	logic        need_fpiar_q;
	logic        ca0_null_pend_q;
	logic        xfer_to_buf_q;

	// Pending / immediate / post exception tracking
	logic        pend_exc_valid_q;
	logic        pend_mid_q;             // taken as a mid-instruction exception, not yet saved by FSAVE
	logic  [7:0] pend_exc_vec_q;
	logic        exc_hold_is_post_q;
	logic        exc_hold_is_mid_q;
	logic  [7:0] exc_vec_q;
	logic        cond_bsun_trap_q;
	logic        cond_res_valid_q;
	logic        cond_res_true_q;

	// Current instruction & CIR transfer state
	logic [15:0] cur_cmd_q;
	logic        cur_op_valid_q;
	logic  [5:0] cur_cond_q;
	logic  [3:0] xfer_total_q;
	logic  [3:0] xfer_cnt_q;
	logic        post_exc_pend_q;
	logic  [7:0] movem_mask_q;
	logic  [7:0] regselect_hi_q;
	wire  [15:0] regselect_q = {regselect_hi_q, 8'h00};
	logic  [1:0] movem_word_idx_q;
	logic        movem_rd_wait_q;
	logic  [1:0] movem_wr_wait_q;
	logic        biu_r2m_rdy_q;
	logic        biu_r2m_ext_q;

	// Active APU op metadata (used on apu_done for T0/T1 commit and exception framing)
	logic        active_released_ca0_q;
	fpu_cmd_kind_e active_kind_q;
	logic  [6:0] active_opmode_q;
	logic  [2:0] active_fmt_q;
	logic  [2:0] active_src_fp_q;
	logic  [2:0] active_dst_fp_q;
	logic  [2:0] active_cos_fp_q;
	logic        active_is_fsincos_q;
	logic signed [6:0] active_k_factor_q;

	// Concurrent Conversion Unit (CU) 1-deep buffer (FPU_MODEL == 1)
	logic        cu_buf_valid_q;
	logic [15:0] cu_buf_cmd_q;

	// APU launch & abort pulses
	logic        cmd_valid_q;
	logic        apu_abort_q;
	logic        fp_reset_null_q;
	logic        snap_freeze_q;

	// FSAVE / FRESTORE frame sequencing
	logic  [5:0] fsave_idx_q;
	logic        fsave_apu_busy_q;
	logic        fsave_pend_exc_v_q;
	logic  [1:0] fsave_wait_q;
	logic  [2:0] frest_snap_wait_q;

	// fsave_idx_q merged into fsave_idx_q
	logic  [2:0] frest_drain_cnt_q;
	logic        frest_magic_bad_q;

	// Bus cycle handshake registers
	logic        bus_ack_q;
	logic        cmd_from_cu_q;
	logic [31:0] fpu_rdata_q;
	logic        fsave_snap_out_q;
	logic        ram_rd_wait_q;
	logic  [2:0] cu_latch_cnt_q;
	logic  [2:0] op_pop_cnt_q;
	logic        op_pop_from_cu_q;
	logic  [1:0] clr_ram_cnt_q;

	// -----------------------------------------------------------------------
	// Derived Status & Hazard Signals
	// -----------------------------------------------------------------------
	wire biu_ram_busy_w  = (cu_latch_cnt_q != 3'd0) || (op_pop_cnt_q != 3'd0) || (clr_ram_cnt_q != 2'd0);
	wire apu_active_w    = apu_busy || cmd_valid_q || apu_done || (op_pop_cnt_q != 3'd0);
	wire commit_active_w = (commit_state_q != COMMIT_IDLE);

	wire bus_req_w = fpu_cs && !cpu_as_n && (!cpu_rw || !cpu_ds_n);
	wire bus_stb_w = bus_req_w && !bus_ack_q;

	wire [2:0] bus_chunk_bytes_w = (cpu_siz == 2'b00) ? 3'd4 : {1'b0, cpu_siz};
	// Per MC68881UM/AD §5.1.1 & MC68030UM Table 7-5: 16-bit CIR ports reside on D[31:16]
	wire [15:0] bus_wdata16_w    = cpu_wdata[31:16];
	wire        cir_is_32b_w     = (cpu_addr[4:2] == 3'b100) || // $10..$13 CIR_OPERAND
	                               (cpu_addr[4:2] == 3'b110) || // $18..$1B CIR_INSTADDR
	                               (cpu_addr[4:2] == 3'b111);   // $1C..$1F CIR_OPADDR
	// Combined 2-bit source byte offset for single-stage CIR_OPERAND byte-lane write
	wire [1:0] write_rot2_w = cpu_addr[1:0] - xfer_cnt_q[1:0];

	// Current FMOVEM target FP register index
	wire [2:0] movem_msb_w    = msb_idx8(movem_mask_q);
	wire [2:0] movem_cur_fp_w = cur_cmd_q[12] ? (3'd7 - movem_msb_w) : movem_msb_w;

	// Outputs to APU / reg_rom
	assign fpcr_rnd_mode    = fpcr_q[5:4];
	assign fpcr_rnd_prec    = fpcr_q[7:6];
	assign fpcr_exc_en_zero = (fpcr_q[15:8] == 8'h00);
	assign fp_reset_null    = fp_reset_null_q;
	assign apu_abort        = apu_abort_q;

	assign cmd_valid      = cmd_valid_q;
	assign cmd_from_cu    = cmd_from_cu_q;
	assign cmd_kind       = active_kind_q;
	assign cmd_opmode     = active_opmode_q;
	assign cmd_fmt        = active_fmt_q;
	assign cmd_src_fp     = active_src_fp_q;
	assign cmd_dst_fp     = active_dst_fp_q;
	assign cmd_cos_fp     = active_cos_fp_q;
	assign cmd_is_fsincos = active_is_fsincos_q;
	assign cmd_k_factor   = active_k_factor_q;
	assign biu_res_widx   = xfer_cnt_q[3:2];

	wire  [5:0] fsave_idx_step_w  = fsave_idx_q + ((fsave_mode_q != FSAVE_NONE) ? 6'h3F : 6'd1);
	wire  [5:0] fsave_snap_base_w = FPU_MODEL ? 6'd13 : 6'd8;
	wire [5:0] snap_hi_idx_w     = FPU_MODEL ? 6'd51 : 6'd43;

	// Shared combinational helpers (eliminates duplicated 32b rotators, masks, subtractors, and decoders)
	wire        bus_op_valid_w     = is_valid_opmode(bus_wdata16_w[6:0]);
	wire        fpcr_exc_en_zero_w = (fpcr_q[15:8] == 8'h00);
	wire        cond_bsun_hit_w    = !cur_cond_q[5] && cur_cond_q[4] && fpsr_q[24];
	wire  [7:0] movem_next_mask_w  = movem_mask_q & ~(8'd1 << movem_msb_w);
	wire        movem_last_reg_w   = (movem_next_mask_w == 8'h00);
	wire  [3:0] xfer_next_cnt_w    = xfer_cnt_q + {1'b0, bus_chunk_bytes_w};
	wire        xfer_next_done_w   = (xfer_next_cnt_w >= xfer_total_q);
	wire        frest_is_data_w    = (frest_mode_q == FREST_IDLE_DATA) || (frest_mode_q == FREST_BUSY_DATA);
	wire        frest_busy_wr_w    = bus_stb_w && !cpu_rw && (cpu_addr[4:1] == 4'h8 || cpu_addr[4:1] == 4'h9) &&
	                                 (frest_mode_q == FREST_BUSY_DATA) && !frest_magic_bad_q;
	wire        frest_snap_range_w = !frest_magic_bad_q && (fsave_idx_q >= fsave_snap_base_w) && (fsave_idx_q <= snap_hi_idx_w);

	assign snap_freeze    = snap_freeze_q;
	assign snap_idx       = (frest_drain_cnt_q != 3'd0) ? 6'd38 : (fsave_idx_q - fsave_snap_base_w);
	wire        frest_snap_3cyc_w  = frest_snap_range_w && (snap_idx <= 6'd23);
	wire        frest_snap_need_w  = frest_snap_range_w && ((snap_idx <= 6'd33) || (snap_idx == 6'd38));
	wire        frest_ring_buf_w = frest_busy_wr_w && frest_snap_range_w && (snap_idx >= 6'd34) && (snap_idx <= 6'd37);
	wire        frest_ring_top_w = (frest_mode_q == FREST_BUSY_DATA) && (frest_snap_wait_q == 3'd2) &&
	                                 frest_snap_range_w && (snap_idx == 6'd38) && (frest_drain_cnt_q == 3'd0);
	assign snap_we        = (frest_snap_wait_q >= 3'd2) || (frest_drain_cnt_q != 3'd0);
	assign snap_wdata     = biu_ram_q;
	assign snap_sub       = (frest_mode_q == FREST_BUSY_DATA) ? (frest_snap_wait_q[1:0] ^ 2'd2) : fsave_wait_q;
	wire        frest_movem_cond_w = (frest_mode_q == FREST_BUSY_DATA) && !frest_magic_bad_q &&
	                                 (biu_state_q == BIU_MOVEM_IN) && (movem_mask_q != 8'd0) &&
	                                 ((fsave_idx_q == 6'd4) || (fsave_idx_q == 6'd5));
	wire        movem_in_wr_w      = bus_stb_w && !cpu_rw && (cpu_addr[4:1] == 4'h8 || cpu_addr[4:1] == 4'h9) &&
	                                 !frest_is_data_w && (fsave_mode_q == FSAVE_NONE) && (biu_state_q == BIU_MOVEM_IN);
	wire        movem_in_fast_w    = movem_in_wr_w && !apu_busy && (commit_state_q == COMMIT_IDLE);
	wire        frest_movem_wr_w   = frest_busy_wr_w && frest_movem_cond_w;
	wire        movem_wr_hold_w    = ((movem_in_wr_w && !movem_in_fast_w) || frest_movem_wr_w) && (movem_wr_wait_q != 2'd2);
	wire  [1:0] movem_widx_ff_w    = frest_movem_cond_w ? {1'b0, fsave_idx_q[0]} : movem_word_idx_q;

	// Unified M10K read/write port (mutually exclusive with APU: never drive biu_we3 while apu_busy!)
	always_comb begin
		biu_raddr        = 8'd0;
		biu_we3          = 3'b000;
		biu_waddr        = 8'd0;
		biu_wdata32      = biu_ram_q;
		biu_w_copy_ram   = 1'b0;

		if (commit_state_q == COMMIT_RD_T1) begin
			biu_raddr = 8'd9; // T1 (FSINCOS cosine)
		end else if (commit_state_q == COMMIT_WR_FPC) begin
			biu_raddr      = 8'd8; // Pre-read T0 for next cycle
			biu_we3        = !apu_busy ? 3'b111 : 3'b000;
			biu_waddr      = {5'd0, active_cos_fp_q};
			biu_w_copy_ram = 1'b1;
		end else if (commit_state_q == COMMIT_RD_T0) begin
			biu_raddr = 8'd8; // T0 (primary result)
		end else if (commit_state_q == COMMIT_WR_FPN) begin
			biu_we3        = !apu_busy ? 3'b111 : 3'b000;
			biu_waddr      = {5'd0, active_dst_fp_q};
			biu_w_copy_ram = 1'b1;
		end else if (biu_state_q == BIU_MOVEM_OUT) begin
			biu_raddr = {5'd0, movem_cur_fp_w};
		end else if (movem_in_fast_w) begin
			biu_waddr   = {5'd0, movem_cur_fp_w};
			biu_wdata32 = cpu_wdata;
			case (movem_word_idx_q)
				2'd0: begin biu_we3 = 3'b100; biu_wdata32 = {cpu_wdata[31:16], cpu_wdata[31:16]}; end
				2'd1: begin biu_we3 = 3'b010; end
				2'd2: begin biu_we3 = 3'b001; end
				default: ;
			endcase
		end else if (movem_wr_wait_q == 2'd2) begin
			biu_waddr = {5'd0, movem_cur_fp_w};
			case (movem_widx_ff_w)
				2'd0: begin biu_we3 = !apu_busy ? 3'b100 : 3'b000; biu_wdata32 = {biu_ram_q[31:16], biu_ram_q[31:16]}; end // bank_hi reads [15:0]
				2'd1: begin biu_we3 = !apu_busy ? 3'b010 : 3'b000; end
				2'd2: begin biu_we3 = !apu_busy ? 3'b001 : 3'b000; end
				default: ;
			endcase
		end else if (bus_stb_w && !cpu_rw && (cpu_addr[4:1] == 4'h5)) begin
			biu_raddr = {5'd0, bus_wdata16_w[9:7]};
		end else if ((biu_state_q == BIU_CMD_PEND) || ((biu_state_q == BIU_XFER_OUT) && biu_r2m_ext_q)) begin
			biu_raddr = {5'd0, cur_cmd_q[9:7]};
		end
	end

	// -----------------------------------------------------------------------
	// Bus Read Data & CIR Response Primitive Muxes
	// -----------------------------------------------------------------------
	logic [15:0] cir_resp_w;
	logic        xfer_in_ca_w;
	logic        xfer_out_ca_w;
	logic  [1:0] xfer_vea2_w;

	always_comb begin
		// MC68881UM/AD Table 7-5 ValidEA encodings & MC68882 CA=0 on <ea>->FPn
		xfer_in_ca_w  = (!FPU_MODEL) || (cur_cmd_q[15:13] != 3'b010);
		// MC68881UM/AD Table 7-5 / §7.5.1.3: CA=0 on FMOVEM.L CR-><ea> and non-excepting FPn-><ea>;
		// CA=1 when FPn-><ea> has a pending exception (mid-instruction, $1Dxx after operand transfer)
		xfer_out_ca_w = (cur_cmd_q[15:13] == 3'b011) && post_exc_pend_q;
		if (cur_cmd_q[15:14] == 2'b10) begin
			// FMOVEM.L FPCR/FPSR/FPIAR: .B=FPIAR only (All/An=2'b11), single CR=Data (2'b01), multi=Mem (2'b10)
			if (cur_cmd_q[12:10] == 3'b001)                                     xfer_vea2_w = 2'b11;
			else if ((cur_cmd_q[12:10] == 3'b100) || (cur_cmd_q[12:10] == 3'b010)) xfer_vea2_w = 2'b01;
			else                                                                xfer_vea2_w = 2'b10;
		end else begin
			// .B/.W/.L/.S = Data (2'b01); .D/.X/.P = Memory (2'b10)
			case (cur_cmd_q[12:10])
				FMT_LONG, FMT_SINGLE, FMT_WORD, FMT_BYTE: xfer_vea2_w = 2'b01;
				default:                                  xfer_vea2_w = 2'b10;
			endcase
		end

		begin
			logic [15:0] resp_q;
			logic  [7:0] exc_or_vec_w;
			logic        idle_busy_w, xfer_dir_out_w;
			idle_busy_w    = ca0_null_pend_q || apu_active_w || commit_active_w || cu_buf_valid_q;
			xfer_dir_out_w = (biu_state_q == BIU_XFER_OUT);
			exc_or_vec_w   = (biu_state_q == BIU_IDLE) ? pend_exc_vec_q : exc_vec_q;
			resp_q = 16'h0802;
			case (biu_state_q)
				BIU_IDLE: begin
					if (ca0_null_pend_q && need_fpiar_q) resp_q = 16'hC900;
					else if (idle_busy_w)                resp_q = 16'h0800;
					else if (pend_exc_valid_q && pend_mid_q) resp_q = {8'h1D, exc_or_vec_w};
				end
				BIU_CMD_PEND, BIU_COND_PEND, BIU_WAIT_APU:
					resp_q = {1'b1, need_fpiar_q, 14'h0900};
				BIU_GET_DYN_K, BIU_MOVEM_GET_MASK:
					resp_q = {1'b1, need_fpiar_q, 6'h0C, 5'd0, cur_cmd_q[6:4]};
				BIU_XFER_IN, BIU_XFER_OUT:
					resp_q = {(xfer_dir_out_w ? xfer_out_ca_w : xfer_in_ca_w), need_fpiar_q,
					          xfer_dir_out_w, 1'b1, 1'b0, !xfer_dir_out_w, xfer_vea2_w, 4'd0, xfer_total_q};
				BIU_MOVEM_IN:  resp_q = 16'h810C;
				BIU_MOVEM_OUT: resp_q = 16'h210C;
				BIU_EXC_HOLD:  resp_q = {1'b0, need_fpiar_q, 4'h7, exc_hold_is_post_q, exc_hold_is_mid_q, exc_or_vec_w};
				default: ;
			endcase
			cir_resp_w = resp_q;
		end
	end

	// FSAVE Busy/Idle payload 32-bit word mux & flat 32-bit read data path
	logic        fsave_use_snap_k;
	logic        fsave_is_end_k;
	wire  [5:0] fsave_last_idx_w = (fsave_mode_q == FSAVE_IDLE)
	                             ? (FPU_MODEL ? 6'd13 : 6'd5)
	                             : (FPU_MODEL ? 6'd52 : 6'd44);
	assign fsave_is_end_k   = (fsave_idx_q == fsave_last_idx_w);
	assign fsave_use_snap_k = (fsave_idx_q >= fsave_snap_base_w);

	logic        xfer_buf_we_w;
	(* keep = 1 *) logic [3:0] xfer_be4_w;
	logic [31:0] fsave_word32_w, fsave_word32_q, movem_word32_w, xfer_rot_w, fpu_rdata_32_src_w, xfer_out_rot_w32, rot_in32_w;
	logic [31:0] xfer_out_pre_w32;
	logic  [1:0] rot_sel2_w;
	assign xfer_buf_we_w = bus_stb_w && !cpu_rw && (cpu_addr[4:1] == 4'h8 || cpu_addr[4:1] == 4'h9) &&
	                       !frest_is_data_w && (biu_state_q == BIU_XFER_IN);
	wire   xfer_clr_hi_w = xfer_buf_we_w && (xfer_cnt_q == 4'd0);

	// Flat BIU FSAVE word 7 & RAM-read decode
	wire [31:0] fsave_w7_k = {
		cur_op_valid_q, active_opmode_q[6], active_k_factor_q, exc_vec_q, cur_cond_q, cond_res_valid_q, 8'd0
	};
	wire fsave_uses_ram_w = (fsave_mode_q == FSAVE_BUSY) && !fsave_is_end_k &&
	                        (((fsave_idx_q >= 6'd4) && (fsave_idx_q <= 6'd6)) ||
	                         (FPU_MODEL && (fsave_idx_q >= 6'd8) && (fsave_idx_q <= 6'd11)));
	wire cir_uses_ram_w   = (cpu_addr[4:3] == 2'b11);
	logic [15:0] cir_lo16_k;
	always_comb begin
		logic  [3:0] len4_w;
		case (bus_chunk_bytes_w)
			3'd1:    len4_w = 4'b1000;
			3'd2:    len4_w = 4'b1100;
			3'd3:    len4_w = 4'b1110;
			default: len4_w = 4'b1111;
		endcase
		xfer_be4_w = len4_w >> xfer_cnt_q[1:0];

		case ((biu_state_q == BIU_MOVEM_OUT) ? movem_word_idx_q : xfer_cnt_q[3:2])
			2'd0:    movem_word32_w = {biu_rdata[79:64], 16'h0000};
			2'd1:    movem_word32_w = biu_rdata[63:32];
			default: movem_word32_w = biu_rdata[31:0];
		endcase

		// Rotate only BIU_XFER_OUT operand/CR words BEFORE merging with FSAVE / MOVEM / RAM
		if (cur_cmd_q[15:13] == 3'b101) begin
			case (xfer_cnt_q[3:2])
				2'd0:    xfer_out_pre_w32 = cur_cmd_q[12] ? fpcr_q : (cur_cmd_q[11] ? fpsr_q : biu_ram_q);
				2'd1:    xfer_out_pre_w32 = (cur_cmd_q[12] && cur_cmd_q[11]) ? fpsr_q : biu_ram_q;
				default: xfer_out_pre_w32 = biu_ram_q;
			endcase
		end else begin
			xfer_out_pre_w32 = biu_r2m_ext_q ? movem_word32_w : apu_res_word;
		end

		rot_sel2_w = xfer_cnt_q[1:0];

		fsave_word32_w = 32'd0;
		if (fsave_is_end_k) begin
			fsave_word32_w = {4'h0, ~fsave_pend_exc_v_q, 19'd0, (fsave_pend_exc_v_q ? pend_exc_vec_q : 8'd0)};
		end else if (fsave_mode_q == FSAVE_BUSY) begin
			case (fsave_idx_q[2:0])
				3'h0: fsave_word32_w = BUSY_MAGIC_882;
				3'h1: fsave_word32_w = {
					biu_state_q, xfer_total_q, xfer_cnt_q, regselect_hi_q,
					xfer_to_buf_q, ca0_null_pend_q, need_fpiar_q, exc_hold_is_post_q,
					exc_hold_is_mid_q, fsave_pend_exc_v_q, cu_buf_valid_q, fsave_apu_busy_q,
					active_released_ca0_q, post_exc_pend_q, cond_bsun_trap_q, biu_r2m_ext_q
				};
				3'h2: fsave_word32_w = {cur_cmd_q, cu_buf_cmd_q};
				3'h3: fsave_word32_w = {
					movem_mask_q, movem_word_idx_q, active_kind_q, active_fmt_q,
					active_src_fp_q, active_dst_fp_q, active_cos_fp_q, active_is_fsincos_q, active_opmode_q[5:0]
				};
				3'h7: fsave_word32_w = fsave_w7_k;
				default: ;
			endcase
		end

	end
	assign xfer_out_rot_w32 = {xfer_rot_w[31:16], xfer_out_pre_w32[15:0]};
	wire fpu_rd_ram_w = (fsave_mode_q != FSAVE_NONE) ? fsave_uses_ram_w : cir_uses_ram_w;
	assign fpu_rdata_32_src_w = fpu_rd_ram_w ? biu_ram_q
	                          : ((fsave_mode_q != FSAVE_NONE) ? fsave_word32_q
	                          : ((biu_state_q == BIU_MOVEM_OUT) ? movem_word32_w : xfer_out_rot_w32));

	wire cir_save_not_ready_w = commit_active_w || cmd_valid_q || apu_done ||
	                            (apu_busy && !apu_can_snap) ||
	                            (cu_latch_cnt_q != 3'd0) || (op_pop_cnt_q != 3'd0);
	wire [15:0] cir_save_16_w   = cir_save_not_ready_w ? FMT_NOT_READY
	                            : (in_null_q && !apu_busy && !cu_buf_valid_q && !pend_exc_valid_q && (biu_state_q == BIU_IDLE)) ? FMT_NULL
	                            : (!apu_busy && !cu_buf_valid_q && (biu_state_q == BIU_IDLE)) ? (FPU_MODEL ? FMT_IDLE_882 : FMT_IDLE_881)
	                            : (FPU_MODEL ? FMT_BUSY_882 : FMT_BUSY_881);
	wire [15:0] cir_rest_16_w   = (frest_mode_q == FREST_NULL) ? FMT_NULL
	                            : (frest_mode_q == FREST_IDLE) ? (FPU_MODEL ? FMT_IDLE_882 : FMT_IDLE_881)
	                            : (frest_mode_q == FREST_BUSY_WAIT_ABORT) ? (apu_busy ? FMT_NOT_READY : (FPU_MODEL ? FMT_BUSY_882 : FMT_BUSY_881))
	                            : FMT_ERR;
	always_comb begin
		case (cpu_addr[4:1])
			4'h0:    cir_lo16_k = cond_res_valid_q ? {15'h0480, cond_res_true_q} : cir_resp_w;
			4'h2:    cir_lo16_k = cir_save_16_w;
			4'h3:    cir_lo16_k = cir_rest_16_w;
			default: cir_lo16_k = regselect_q;
		endcase
	end

	// Single shared exception priority encoder for APU completion
	wire [7:0] en_exc_w     = res_exc & fpcr_q[15:8];
	wire [7:0] en_exc_vec_w = exc_to_vec(en_exc_w);

	// Dedicated lean always_ff registers for high-mux-overhead 32-bit datapath FFs
	wire cu_apu_ready_w  = !apu_busy && !cmd_valid_q && (op_pop_cnt_q == 3'd0) &&
	                       (!apu_done || (fpcr_exc_en_zero_w && (en_exc_w == 8'h00)));
	wire cu_dispatch_w   = cu_buf_valid_q && !biu_ram_busy_w && cu_apu_ready_w && !commit_active_w && !pend_exc_valid_q &&
	                       !snap_freeze_q && !apu_abort_q &&
	                       (fsave_mode_q == FSAVE_NONE) && (frest_mode_q == FREST_NONE) &&
	                       (biu_state_q != BIU_EXC_HOLD);
	wire cu_buf_is_reg_w     = (cu_buf_cmd_q[15:13] == 3'b000);
	wire cu_buf_is_fmovecr_w = (cu_buf_cmd_q[15:13] == 3'b010) && (cu_buf_cmd_q[12:10] == 3'b111);
	wire cu_buf_imm_go_w     = cu_dispatch_w && (cu_buf_is_reg_w || cu_buf_is_fmovecr_w);
	wire cu_buf_mem_go_w     = cu_dispatch_w && !(cu_buf_is_reg_w || cu_buf_is_fmovecr_w);
	wire cu_launch_w         = (op_pop_cnt_q == 3'd1) && op_pop_from_cu_q && !snap_freeze_q && !apu_abort_q;
	wire wr_stb_w          = bus_stb_w && !cpu_rw;
	wire rd_stb_w          = bus_stb_w && cpu_rw;
	wire cir_op_addr_w     = (cpu_addr[4:1] == 4'h8 || cpu_addr[4:1] == 4'h9);
	wire cir_save_rd_w     = rd_stb_w && (cpu_addr[4:1] == 4'h2);
	wire cir_rest_rd_w     = rd_stb_w && (cpu_addr[4:1] == 4'h3);
	wire cir_op_rd_w       = rd_stb_w && cir_op_addr_w;
	wire wr_op_w           = wr_stb_w && cir_op_addr_w;
	// format code $00 is the null (reset) frame whatever its length byte
	wire frest_null_w      = wr_stb_w && (cpu_addr[4:1] == 4'h3) && (bus_wdata16_w[15:8] == FMT_NULL[15:8]);
	wire fsave_wait3_w        = (fsave_mode_q == FSAVE_BUSY) && fsave_use_snap_k && !fsave_is_end_k;
	assign snap_rd_en         = cir_op_rd_w && fsave_wait3_w;
	wire [1:0] fsave_wait_target_w = fsave_wait3_w ? 2'd3 : 2'd1;
	wire fpu_rdata_fsave_we_w = cir_op_rd_w && (fsave_mode_q != FSAVE_NONE) && (fsave_wait_q == fsave_wait_target_w);
	wire fsave_step_rd_w      = cir_op_rd_w && (fsave_mode_q != FSAVE_NONE) && !(fsave_wait_q < fsave_wait_target_w);
	wire fsave_busy_end_rd_w  = fsave_step_rd_w && (fsave_mode_q == FSAVE_BUSY) && (fsave_idx_q == 6'd0);
	wire rd_needs_bram_w      = (cpu_addr[4:3] == 2'b11) ||
	                            (cir_op_addr_w &&
	                             (fsave_mode_q == FSAVE_NONE) && (biu_state_q == BIU_XFER_OUT) &&
	                             (cur_cmd_q[15:13] == 3'b101));
	wire fpu_rdata_we_w = rd_stb_w &&
	                      !(rd_needs_bram_w && !ram_rd_wait_q) &&
	                      !(cir_op_addr_w && (
	                          (fsave_mode_q != FSAVE_NONE) ||
	                          ((biu_state_q == BIU_MOVEM_OUT) &&
	                           (movem_word_idx_q == 2'd0) && !movem_rd_wait_q)));
	wire xfer_in_done_w = wr_op_w && !frest_is_data_w && (biu_state_q == BIU_XFER_IN) && xfer_next_done_w;
	wire        cir_cmd_wr_w   = wr_stb_w && (cpu_addr[4:1] == 4'h5);
	wire [15:0] cu_chk_cmd_w   = cir_cmd_wr_w ? bus_wdata16_w  : cur_cmd_q;
	wire        cu_chk_valid_w = cir_cmd_wr_w ? bus_op_valid_w : cur_op_valid_q;
	wire active_src_busy_w = apu_dst_mask[cu_chk_cmd_w[12:10]] ||
	                         (commit_active_w && ((active_dst_fp_q == cu_chk_cmd_w[12:10]) ||
	                          (active_is_fsincos_q && (active_cos_fp_q == cu_chk_cmd_w[12:10]))));
	wire active_dst_busy_w = apu_dst_mask[cu_chk_cmd_w[9:7]] ||
	                         (commit_active_w && ((active_dst_fp_q == cu_chk_cmd_w[9:7]) ||
	                          (active_is_fsincos_q && (active_cos_fp_q == cu_chk_cmd_w[9:7]))));
	wire active_cos_busy_w = apu_dst_mask[cu_chk_cmd_w[2:0]] ||
	                         (commit_active_w && ((active_dst_fp_q == cu_chk_cmd_w[2:0]) ||
	                          (active_is_fsincos_q && (active_cos_fp_q == cu_chk_cmd_w[2:0]))));
	wire bus_is_reg_op_w   = (cu_chk_cmd_w[15:13] == 3'b000);
	wire bus_is_fmovecr_w  = (cu_chk_cmd_w[15:13] == 3'b010) && (cu_chk_cmd_w[12:10] == 3'b111);
	wire bus_is_mem_in_w   = (cu_chk_cmd_w[15:13] == 3'b010) && (cu_chk_cmd_w[12:10] != 3'b111);
	wire bus_no_cu_ovlp_w  = (cu_chk_cmd_w[6:0] == 7'h38) || (cu_chk_cmd_w[6:0] == 7'h3A);
	wire cu_hazard_hit_w   = (bus_is_reg_op_w && active_src_busy_w) ||
	                         (!bus_is_mem_in_w && active_dst_busy_w) ||
	                         (!bus_is_mem_in_w && (cu_chk_cmd_w[6:3] == 4'b0110) && active_cos_busy_w);
	wire cu_can_buf_w      = FPU_MODEL && (apu_active_w || commit_active_w) && !biu_ram_busy_w &&
	                         fpcr_exc_en_zero_w && !cu_buf_valid_q && !pend_exc_valid_q &&
	                         !bus_no_cu_ovlp_w &&
	                         (bus_is_fmovecr_w || ((bus_is_reg_op_w || bus_is_mem_in_w) && cu_chk_valid_w)) &&
	                         !cu_hazard_hit_w;
	wire cu_can_buf_imm_w  = cu_can_buf_w && (bus_is_reg_op_w || bus_is_fmovecr_w);
	wire cu_can_buf_mem_w  = cu_can_buf_w && bus_is_mem_in_w;
	wire pend_can_promote_w= (frest_mode_q == FREST_NONE) && (fsave_mode_q == FSAVE_NONE) &&
	                         (biu_state_q == BIU_CMD_PEND) && apu_busy && !apu_done &&
	                         !snap_freeze_q && !apu_abort_q && !cir_cmd_wr_w && cu_can_buf_w;
	wire pend_promote_imm_w= pend_can_promote_w && (bus_is_reg_op_w || bus_is_fmovecr_w);
	wire pend_promote_mem_w= pend_can_promote_w && bus_is_mem_in_w;
	wire biu_wait_apu_done_w = (frest_mode_q == FREST_NONE) && (fsave_mode_q == FSAVE_NONE) &&
	                           (biu_state_q == BIU_WAIT_APU) && !apu_active_w && !commit_active_w && !need_fpiar_q;
	wire biu_cmd_pend_go_w   = (frest_mode_q == FREST_NONE) && (fsave_mode_q == FSAVE_NONE) && !biu_ram_busy_w &&
	                           (biu_state_q == BIU_CMD_PEND) && !apu_active_w && !commit_active_w && !snap_freeze_q && !apu_abort_q &&
	                           (pend_exc_valid_q || !cu_buf_valid_q);
	wire biu_cond_pend_go_w  = (frest_mode_q == FREST_NONE) && (fsave_mode_q == FSAVE_NONE) && !biu_ram_busy_w &&
	                           (biu_state_q == BIU_COND_PEND) && !apu_active_w && !commit_active_w && !snap_freeze_q && !apu_abort_q &&
	                           (pend_exc_valid_q || !cu_buf_valid_q);
	wire frest_wr_1_w        = frest_busy_wr_w && (fsave_idx_q == 6'd1);
	wire frest_wr_2_w        = frest_busy_wr_w && (fsave_idx_q == 6'd2);
	wire frest_wr_3_w        = frest_busy_wr_w && (fsave_idx_q == 6'd3);
	wire frest_wr_7_w        = frest_busy_wr_w && (fsave_idx_q == 6'd7);
	wire cu_xfer_latch_w     = xfer_in_done_w && xfer_to_buf_q && (cur_cmd_q[15:13] != 3'b100);
	wire xfin_launch_w       = xfer_in_done_w && (cur_cmd_q[15:13] != 3'b100) && !xfer_to_buf_q;

	// M10K biu_ram read address & byte-enabled write port
	logic  [3:0] biu_ram_raddr_k;
	logic        biu_ram_we_k;
	logic  [3:0] biu_ram_waddr_k;
	logic  [3:0] biu_ram_be4_k;
	logic [31:0] biu_ram_wdata_k;
	always_comb begin
		logic [3:0] ram_sub_res_w;
		if (op_pop_cnt_q >= 3'd2 && op_pop_from_cu_q)
			ram_sub_res_w = (op_pop_cnt_q == 3'd4) ? 4'd1 : ((op_pop_cnt_q == 3'd3) ? 4'd2 : 4'd3);
		else if (op_pop_cnt_q >= 3'd2)
			ram_sub_res_w = (op_pop_cnt_q == 3'd4) ? 4'd8 : ((op_pop_cnt_q == 3'd3) ? 4'd9 : 4'd10);
		else
			ram_sub_res_w = (cu_latch_cnt_q == 3'd4) ? 4'd8 : ((cu_latch_cnt_q == 3'd3) ? 4'd9 : 4'd10);

		biu_ram_raddr_k = 4'd5;
		if (frest_ring_top_w) begin
			biu_ram_raddr_k = 4'd15;
		end else if ((frest_mode_q == FREST_BUSY_DATA) && (frest_snap_wait_q != 3'd0)) begin
			biu_ram_raddr_k = 4'd11;
		end else if (movem_wr_wait_q == 2'd1) begin
			biu_ram_raddr_k = {2'b10, movem_widx_ff_w};
		end else if (frest_drain_cnt_q != 3'd0) begin
			biu_ram_raddr_k = 4'd10 + {1'b0, frest_drain_cnt_q};
		end else if (cu_dispatch_w) begin
			biu_ram_raddr_k = 4'd0;
		end else if ((op_pop_cnt_q >= 3'd2) || (cu_latch_cnt_q >= 3'd2)) begin
			biu_ram_raddr_k = ram_sub_res_w;
		end else if (rd_stb_w) begin
			if (cir_op_addr_w) begin
				if (fsave_mode_q == FSAVE_BUSY) begin
					biu_ram_raddr_k = fsave_idx_q[3] ? {2'b00, fsave_idx_q[1:0]} : {2'b10, fsave_idx_q[1:0]};
				end else begin
					biu_ram_raddr_k = 4'd5;
				end
			end else if (cpu_addr[4:1] == 4'hE || cpu_addr[4:1] == 4'hF) begin
				biu_ram_raddr_k = 4'd4;
			end
		end

		begin
			logic        wr_sel_ram_w, clr_hi_eff_w, clr_all_w;
			logic [31:0] wr_data_raw_w;
			biu_ram_we_k    = 1'b0;
			biu_ram_waddr_k = 4'd0;
			biu_ram_be4_k   = 4'b1111;
			wr_sel_ram_w    = 1'b0;
			clr_hi_eff_w    = 1'b0;
			clr_all_w       = (clr_ram_cnt_q != 2'd0);
			if (clr_all_w) begin
				biu_ram_we_k    = 1'b1;
				biu_ram_waddr_k = (clr_ram_cnt_q == 2'd2) ? 4'd4 : 4'd5;
			end else if ((cu_latch_cnt_q >= 3'd1) && (cu_latch_cnt_q <= 3'd3)) begin
				biu_ram_we_k    = 1'b1;
				biu_ram_waddr_k = {2'b00, ~cu_latch_cnt_q[1], (cu_latch_cnt_q[1] & ~cu_latch_cnt_q[0])};
				wr_sel_ram_w    = 1'b1;
			end else if (cu_launch_w) begin
				biu_ram_we_k    = 1'b1;
				biu_ram_waddr_k = 4'd5;
				wr_sel_ram_w    = 1'b1;
			end else if (FPU_MODEL && frest_busy_wr_w && (fsave_idx_q >= 6'd8) && (fsave_idx_q <= 6'd11)) begin
				biu_ram_we_k    = 1'b1;
				biu_ram_waddr_k = {1'b0, fsave_idx_q[2:0]};
			end else if (frest_busy_wr_w && frest_snap_need_w && (frest_snap_wait_q == 3'd0)) begin
				biu_ram_we_k    = 1'b1;
				biu_ram_waddr_k = 4'd11;
			end else if (frest_ring_buf_w) begin
				biu_ram_we_k    = 1'b1;
				biu_ram_waddr_k = {2'b11, snap_idx[1:0] ^ 2'b10};
			end else if (frest_busy_wr_w && (fsave_idx_q >= 6'd4) && (fsave_idx_q <= 6'd6) && (movem_wr_wait_q == 2'd0)) begin
				biu_ram_we_k    = 1'b1;
				biu_ram_waddr_k = {2'b10, fsave_idx_q[1:0]};
			end else if (movem_in_wr_w && (movem_wr_wait_q == 2'd0)) begin
				biu_ram_we_k    = 1'b1;
				biu_ram_waddr_k = {2'b10, movem_word_idx_q};
			end else if (xfer_buf_we_w && (cur_cmd_q[15:13] != 3'b100)) begin
				biu_ram_we_k    = 1'b1;
				biu_ram_waddr_k = {2'b10, xfer_cnt_q[3:2]};
				biu_ram_be4_k   = xfer_clr_hi_w ? 4'b1111 : xfer_be4_w;
				clr_hi_eff_w    = xfer_clr_hi_w;
			end else if (xfer_buf_we_w && (cur_cmd_q[15:13] == 3'b100) && cur_cmd_q[10] &&
			             (xfer_cnt_q[3:2] == ({1'b0, cur_cmd_q[12]} + {1'b0, cur_cmd_q[11]}))) begin
				biu_ram_we_k    = 1'b1;
				biu_ram_waddr_k = 4'd5;
				biu_ram_be4_k   = xfer_be4_w;
			end else if (wr_stb_w && !biu_ram_busy_w && (cpu_addr[4:1] == 4'hC || cpu_addr[4:1] == 4'hD)) begin
				biu_ram_we_k    = 1'b1;
				biu_ram_waddr_k = xfer_to_buf_q ? 4'd3 : 4'd5;
			end else if (wr_stb_w && !biu_ram_busy_w && (cpu_addr[4:1] == 4'hE || cpu_addr[4:1] == 4'hF)) begin
				biu_ram_we_k    = 1'b1;
				biu_ram_waddr_k = 4'd4;
			end

			rot_in32_w = cpu_rw ? xfer_out_pre_w32 : cpu_wdata;
			case (xfer_buf_we_w ? write_rot2_w : (cpu_rw ? rot_sel2_w : 2'd0))
				2'd0:    xfer_rot_w = rot_in32_w;
				2'd1:    xfer_rot_w = {rot_in32_w[23:0], rot_in32_w[31:24]};
				2'd2:    xfer_rot_w = {rot_in32_w[15:0], rot_in32_w[31:16]};
				default: xfer_rot_w = {rot_in32_w[7:0],  rot_in32_w[31:8]};
			endcase
			wr_data_raw_w = wr_sel_ram_w ? biu_ram_q : xfer_rot_w;
			biu_ram_wdata_k = {
				!clr_all_w ? wr_data_raw_w[31:24] : 8'd0,
				(!clr_all_w && (!clr_hi_eff_w || xfer_be4_w[2])) ? wr_data_raw_w[23:16] : 8'd0,
				(!clr_all_w && (!clr_hi_eff_w || xfer_be4_w[1])) ? wr_data_raw_w[15:8]  : 8'd0,
				(!clr_all_w && (!clr_hi_eff_w || xfer_be4_w[0])) ? wr_data_raw_w[7:0]   : 8'd0
			};
		end
	end

	wire direct_op_stream_w = xfer_buf_we_w && (cur_cmd_q[15:13] != 3'b100) && !xfer_to_buf_q && !apu_active_w;
	assign biu_op_we        = direct_op_stream_w
	                       || ((op_pop_cnt_q == 3'd4) && op_pop_from_cu_q)
	                       || (op_pop_cnt_q == 3'd3) || (op_pop_cnt_q == 3'd2)
	                       || ((op_pop_cnt_q == 3'd1) && !op_pop_from_cu_q);
	assign biu_op_widx      = direct_op_stream_w ? xfer_cnt_q[3:2]
	                        : 2'(3'd3 + {2'd0, op_pop_from_cu_q} - op_pop_cnt_q);
	assign biu_op_be4       = direct_op_stream_w ? biu_ram_be4_k   : 4'b1111;
	assign biu_op_wdata     = direct_op_stream_w ? biu_ram_wdata_k : biu_ram_q;

	always @(posedge clk) begin
		biu_ram_q <= biu_ram[biu_ram_raddr_k];
		if (biu_ram_we_k) begin
			if (biu_ram_be4_k[0]) biu_ram[biu_ram_waddr_k][0] <= biu_ram_wdata_k[7:0];
			if (biu_ram_be4_k[1]) biu_ram[biu_ram_waddr_k][1] <= biu_ram_wdata_k[15:8];
			if (biu_ram_be4_k[2]) biu_ram[biu_ram_waddr_k][2] <= biu_ram_wdata_k[23:16];
			if (biu_ram_be4_k[3]) biu_ram[biu_ram_waddr_k][3] <= biu_ram_wdata_k[31:24];
		end
	end

`ifdef VERILATOR
	initial begin
		fpu_rdata_q           = 32'd0;
		fsave_word32_q        = 32'd0;
		pend_exc_vec_q        = 8'd0;
		exc_vec_q             = 8'd0;
		cur_cmd_q             = 16'd0;
		cur_cond_q            = 6'd0;
		xfer_total_q          = 4'd0;
		xfer_cnt_q            = 4'd0;
		movem_mask_q          = 8'd0;
		movem_word_idx_q      = 2'd0;
		active_kind_q         = FPU_CMD_NONE;
		active_opmode_q       = 7'd0;
		active_fmt_q          = 3'd0;
		active_src_fp_q       = 3'd0;
		active_dst_fp_q       = 3'd0;
		active_cos_fp_q       = 3'd0;
		active_is_fsincos_q   = 1'b0;
		active_k_factor_q     = 7'sd0;
		cu_buf_cmd_q          = 16'd0;
		fsave_idx_q           = 6'd0;
			end
`endif

	always @(posedge clk) begin
		if (fpu_rdata_fsave_we_w || (fpu_rdata_we_w && cir_is_32b_w))
			fpu_rdata_q <= fpu_rdata_32_src_w;
		else if (fpu_rdata_we_w)
			fpu_rdata_q <= {cir_lo16_k, cir_lo16_k};
		fsave_word32_q <= fsave_word32_w;
	end

	always_ff @(posedge clk) begin
		if (reset) begin
			fsave_snap_out_q <= 1'b0;
			ram_rd_wait_q    <= 1'b0;
		end else begin
			if (!bus_req_w) begin
				fsave_snap_out_q <= 1'b0;
				ram_rd_wait_q    <= 1'b0;
			end else begin
				if (fpu_rdata_fsave_we_w)
					fsave_snap_out_q <= fsave_wait3_w;
				else if (fpu_rdata_we_w)
					fsave_snap_out_q <= 1'b0;
				if (rd_stb_w && rd_needs_bram_w && !ram_rd_wait_q)
					ram_rd_wait_q <= 1'b1;
				else if (ram_rd_wait_q)
					ram_rd_wait_q <= 1'b0;
			end
		end
	end

	// -----------------------------------------------------------------------
	// DSACK & Read Data Output Drivers
	// -----------------------------------------------------------------------
	// MC68881UM/AD §5.1.1 / §7.2: {dsack1_n, dsack0_n} = 2'b01 (16-bit) on $00..$0E/$14, 2'b00 (32-bit) on $10/$18/$1C
	assign fpu_rdata    = fsave_snap_out_q ? snap_rdata : fpu_rdata_q;
	assign fpu_dsack0_n = !(bus_ack_q && bus_req_w && cir_is_32b_w);
	assign fpu_dsack1_n = !(bus_ack_q && bus_req_w);

	// MC68881UM/AD §6.4.2.2: FMOVEM and FMOVE to/from the control registers do not report a pending
	// exception; opclasses 000/010/011 and the conditionals do.
	wire        pend_report_w        = pend_exc_valid_q && !cur_cmd_q[15] && (cur_cmd_q[14:13] != 2'b01);
	// §7.5.4: the acknowledge does not clear a pending arithmetic exception (vectors 49..54) on the
	// MC68882, only FSAVE (or a null FRESTORE) does; the MC68881 clears it.
	wire        pend_exc_keep_w      = FPU_MODEL && pend_exc_valid_q && (pend_exc_vec_q[7:3] == 5'b00110) &&
	                                   bus_wdata16_w[1] && !bus_wdata16_w[0];

	// Flat pre-decoded launch & sequential updates for command/active metadata registers
	wire        dynk_wr_w            = wr_op_w && (frest_mode_q != FREST_IDLE_DATA) && (frest_mode_q != FREST_BUSY_DATA) && (biu_state_q == BIU_GET_DYN_K);
	wire        launch_is_reg_w      = (biu_cmd_pend_go_w && !pend_exc_valid_q && (cur_cmd_q[15:13] == 3'b000) && cur_op_valid_q) ||
	                                   (cu_buf_imm_go_w && cu_buf_is_reg_w);
	wire        launch_is_fmovecr_w  = (biu_cmd_pend_go_w && !pend_exc_valid_q && (cur_cmd_q[15:13] == 3'b010) && (cur_cmd_q[12:10] == 3'b111)) ||
	                                   (cu_buf_imm_go_w && cu_buf_is_fmovecr_w);
	wire        biu_rdata_snan_w     = (biu_rdata[78:64] == 15'h7FFF) && !biu_rdata[62] && (biu_rdata[61:0] != 62'd0);
	wire        fast_biu_r2m_ext_w   = biu_cmd_pend_go_w && !pend_exc_valid_q && fpcr_exc_en_zero_w &&
	                                   biu_r2m_rdy_q && (cur_cmd_q[15:13] == 3'b011) && (cur_cmd_q[12:10] == FMT_EXT) &&
	                                   !biu_rdata_snan_w;
	wire        launch_is_r2m_w      = biu_cmd_pend_go_w && !pend_exc_valid_q && (cur_cmd_q[15:13] == 3'b011) &&
	                                   (cur_cmd_q[12:10] != FMT_PACKDY) && !fast_biu_r2m_ext_w;
	wire        launch_fast_w        = launch_is_reg_w || launch_is_fmovecr_w || launch_is_r2m_w || dynk_wr_w || xfin_launch_w;
	wire        launch_en_w          = cu_launch_w || launch_fast_w;
	wire [12:0] launch_word_w        = (cu_launch_w || cu_buf_imm_go_w) ? cu_buf_cmd_q[12:0] : cur_cmd_q[12:0];

	wire [2:0]  fmt_bytes_sel_w    = cir_cmd_wr_w ? bus_wdata16_w[12:10] : ((biu_wait_apu_done_w && (active_kind_q == FPU_CMD_REG_TO_MEM)) ? active_fmt_q : cur_cmd_q[12:10]);
	wire [3:0]  fmt_bytes_shared_w = fmt_xfer_bytes(fmt_bytes_sel_w);
	wire        cir_cond_wr_w        = wr_stb_w && (cpu_addr[4:1] == 4'h7);
	wire        cir_ctrl_xab_w       = wr_stb_w && (cpu_addr[4:1] == 4'h1) && (bus_wdata16_w[1] || bus_wdata16_w[0]);
	wire        cir_rest_wr_w        = wr_stb_w && (cpu_addr[4:1] == 4'h3);
	wire        cir_rest_idle_hdr_w  = (bus_wdata16_w == (FPU_MODEL ? FMT_IDLE_882 : FMT_IDLE_881));
	wire        cir_rest_busy_hdr_w  = (bus_wdata16_w == (FPU_MODEL ? FMT_BUSY_882 : FMT_BUSY_881));
	wire        cir_rest_valid_hdr_w = cir_rest_wr_w &&
	                                   ((bus_wdata16_w[15:8] == FMT_NULL[15:8]) || cir_rest_idle_hdr_w || cir_rest_busy_hdr_w);
	wire        movem_out_last_rd_w  = cir_op_rd_w &&
	                                   (fsave_mode_q == FSAVE_NONE) && (biu_state_q == BIU_MOVEM_OUT) && (movem_word_idx_q == 2'd2);
	wire        xfer_out_step_rd_w   = cir_op_rd_w &&
	                                   (fsave_mode_q == FSAVE_NONE) && (biu_state_q == BIU_XFER_OUT) &&
	                                   !(rd_needs_bram_w && !ram_rd_wait_q);
	wire        xfer_in_step_wr_w    = wr_op_w && !frest_is_data_w && (biu_state_q == BIU_XFER_IN);
	wire        movem_in_step_wr_w   = movem_in_fast_w || (movem_in_wr_w && (movem_wr_wait_q == 2'd2));
	wire        movem_get_mask_wr_w  = wr_op_w && !frest_is_data_w && (biu_state_q == BIU_MOVEM_GET_MASK);
	wire        clr_biu_ctrl_w       = reset || cir_ctrl_xab_w || cir_rest_valid_hdr_w || fsave_busy_end_rd_w;
	wire        frest_snap_hold_w    = (frest_snap_wait_q < (frest_snap_3cyc_w ? 3'd4 : 3'd2)) &&
	                                   ((frest_snap_wait_q != 3'd0) || frest_snap_need_w);
	wire        frest_idle_end_w     = wr_op_w && (frest_mode_q == FREST_IDLE_DATA) &&
	                                   (fsave_idx_q == (FPU_MODEL ? 6'd13 : 6'd5));
	wire        frest_drain_wait_w   = (fsave_idx_q == (FPU_MODEL ? 6'd52 : 6'd44)) && (frest_drain_cnt_q != 3'd0);
	wire        frest_busy_step_w    = wr_op_w && (frest_mode_q == FREST_BUSY_DATA) &&
	                                   !frest_drain_wait_w && !frest_snap_hold_w && !movem_wr_hold_w;
	wire        frest_busy_end_w     = frest_busy_step_w && (fsave_idx_q == (FPU_MODEL ? 6'd52 : 6'd44));
	wire        cir_save_null_go_w   = cir_save_rd_w && !cir_save_not_ready_w &&
	                                   in_null_q && !apu_busy && !cu_buf_valid_q && !pend_exc_valid_q && (biu_state_q == BIU_IDLE);
	wire        cir_save_idle_go_w   = cir_save_rd_w && !cir_save_not_ready_w && !cir_save_null_go_w &&
	                                   !apu_busy && !cu_buf_valid_q && (biu_state_q == BIU_IDLE);
	wire        cir_save_busy_go_w   = cir_save_rd_w && !cir_save_not_ready_w && !cir_save_null_go_w &&
	                                   !(!apu_busy && !cu_buf_valid_q && (biu_state_q == BIU_IDLE));
	wire        cr_xfer_wr_w         = xfer_in_step_wr_w && (cur_cmd_q[15:13] == 3'b100);

	always @(posedge clk) begin
		if (frest_wr_2_w)                          cu_buf_cmd_q <= cpu_wdata[15:0];
		else if (cir_cmd_wr_w && cu_can_buf_imm_w) cu_buf_cmd_q <= bus_wdata16_w;
		else if (cu_xfer_latch_w || pend_promote_imm_w) cu_buf_cmd_q <= cur_cmd_q;

		if (frest_wr_2_w)      cur_cmd_q <= cpu_wdata[31:16];
		else if (cir_cmd_wr_w) cur_cmd_q <= bus_wdata16_w;

		if (reset) regselect_hi_q <= 8'd0;
		else if (frest_wr_1_w) regselect_hi_q <= cpu_wdata[19:12];
		else if (biu_cmd_pend_go_w && (cur_cmd_q[15:13] >= 3'b110) && !cur_cmd_q[11]) regselect_hi_q <= cur_cmd_q[7:0];
		else if (movem_get_mask_wr_w) regselect_hi_q <= cpu_wdata[7:0];

		if (reset) cur_op_valid_q <= 1'b0;
		else if (frest_wr_7_w) cur_op_valid_q <= cpu_wdata[31];
		else if (cir_cmd_wr_w) cur_op_valid_q <= bus_op_valid_w;

		if (frest_wr_7_w)
			active_k_factor_q <= $signed(cpu_wdata[29:23]);
		else if (launch_en_w)
			active_k_factor_q <= dynk_wr_w ? $signed(cpu_wdata[6:0]) : (launch_is_r2m_w ? $signed(cur_cmd_q[6:0]) : 7'sd0);

		if (frest_wr_3_w) begin
			active_kind_q        <= fpu_cmd_kind_e'(cpu_wdata[21:19]);
			active_fmt_q         <= cpu_wdata[18:16];
			active_src_fp_q      <= cpu_wdata[15:13];
			active_dst_fp_q      <= cpu_wdata[12:10];
			active_cos_fp_q      <= cpu_wdata[9:7];
			active_is_fsincos_q  <= cpu_wdata[6];
			active_opmode_q[5:0] <= cpu_wdata[5:0];
		end else if (launch_en_w) begin
			active_kind_q        <= launch_is_reg_w     ? FPU_CMD_REG_OP
			                      : launch_is_fmovecr_w ? FPU_CMD_FMOVECR
			                      : (launch_is_r2m_w || dynk_wr_w) ? FPU_CMD_REG_TO_MEM
			                      : ((launch_word_w[6:0] == 7'h3A) ? FPU_CMD_FTST_MEM : FPU_CMD_MEM_OP);
			active_opmode_q[5:0] <= (launch_is_r2m_w || dynk_wr_w) ? 6'd0 : launch_word_w[5:0];
			active_fmt_q         <= dynk_wr_w ? FMT_PACKED
			                      : ((launch_is_reg_w || launch_is_fmovecr_w) ? 3'd0 : launch_word_w[12:10]);
			active_src_fp_q      <= launch_is_fmovecr_w ? 3'd0
			                      : ((launch_is_r2m_w || dynk_wr_w) ? launch_word_w[9:7] : launch_word_w[12:10]);
			active_dst_fp_q      <= launch_word_w[9:7];
			active_cos_fp_q      <= (launch_is_fmovecr_w || launch_is_r2m_w || dynk_wr_w) ? 3'd0 : launch_word_w[2:0];
			active_is_fsincos_q  <= (launch_is_reg_w || cu_launch_w || xfin_launch_w) && (launch_word_w[6:3] == 4'b0110);
		end
		if (frest_wr_7_w)       active_opmode_q[6] <= cpu_wdata[30];
		else if (launch_en_w)   active_opmode_q[6] <= (launch_is_r2m_w || dynk_wr_w) ? 1'b0 : launch_word_w[6];

		// Flat updates for xfer_total_q, xfer_cnt_q, movem_mask_q, cur_cond_q, cond_res_valid_q, exc_vec_q
		if (frest_wr_1_w) begin
			xfer_total_q <= cpu_wdata[27:24];
			xfer_cnt_q   <= cpu_wdata[23:20];
		end else begin
			if (fast_biu_r2m_ext_w) begin
				xfer_total_q <= 4'd12;
				xfer_cnt_q   <= 4'd0;
			end else if (biu_wait_apu_done_w && (active_kind_q == FPU_CMD_REG_TO_MEM)) begin
				xfer_total_q <= fmt_bytes_shared_w;
				xfer_cnt_q   <= 4'd0;
			end else if (biu_cmd_pend_go_w && !pend_report_w) begin
				if ((cur_cmd_q[15:13] == 3'b010) && (cur_cmd_q[12:10] != 3'b111) && cur_op_valid_q) begin
					xfer_total_q <= fmt_bytes_shared_w;
					xfer_cnt_q   <= 4'd0;
				end else if (((cur_cmd_q[15:13] == 3'b100) || (cur_cmd_q[15:13] == 3'b101)) && (cur_cmd_q[12:10] != 3'b000)) begin
					xfer_total_q <= cr_xfer_bytes(cur_cmd_q[12:10]);
					xfer_cnt_q   <= 4'd0;
				end
			end else if ((cir_cmd_wr_w && cu_can_buf_mem_w) || pend_promote_mem_w) begin
				xfer_total_q <= fmt_bytes_shared_w;
				xfer_cnt_q   <= 4'd0;
			end else if (xfer_out_step_rd_w || xfer_in_step_wr_w) begin
				xfer_cnt_q <= xfer_next_cnt_w;
			end
		end

		if (frest_wr_3_w)                                                                                   movem_mask_q <= cpu_wdata[31:24];
		else if (biu_cmd_pend_go_w && (cur_cmd_q[15:13] >= 3'b110) && !cur_cmd_q[11]) movem_mask_q <= cur_cmd_q[7:0];
		else if (movem_get_mask_wr_w)                                                                       movem_mask_q <= cpu_wdata[7:0];
		else if (movem_out_last_rd_w || (movem_in_step_wr_w && (movem_word_idx_q == 2'd2)))               movem_mask_q <= movem_next_mask_w;

		if (clr_biu_ctrl_w || cir_cmd_wr_w || (biu_cond_pend_go_w && !pend_exc_valid_q && cur_cond_q[5]))
			cur_cond_q <= 6'd0;
		else if (frest_wr_7_w)
			cur_cond_q <= cpu_wdata[14:9];
		else if (cir_cond_wr_w)
			cur_cond_q <= bus_wdata16_w[5:0];

		if (clr_biu_ctrl_w || cir_cmd_wr_w || cir_cond_wr_w || (rd_stb_w && (cpu_addr[4:1] == 4'h0) && cond_res_valid_q))
			cond_res_valid_q <= 1'b0;
		else if (frest_wr_7_w)
			cond_res_valid_q <= cpu_wdata[8];
		else if (biu_cond_pend_go_w && !pend_exc_valid_q && !(cond_bsun_hit_w && fpcr_q[15]) && !cur_cond_q[5])
			cond_res_valid_q <= 1'b1;

		if (frest_wr_7_w) begin
			exc_vec_q <= cpu_wdata[22:15];
		end else if (apu_done) begin
			if (active_kind_q == FPU_CMD_REG_TO_MEM)
				exc_vec_q <= en_exc_vec_w;
		end else if (biu_cmd_pend_go_w) begin
			if (pend_report_w)
				exc_vec_q <= pend_exc_vec_q;
			else if ((cur_cmd_q[15:13] == 3'b001) ||
			         (((cur_cmd_q[15:13] == 3'b000) || ((cur_cmd_q[15:13] == 3'b010) && (cur_cmd_q[12:10] != 3'b111))) && !cur_op_valid_q))
				exc_vec_q <= 8'd11;
		end else if (biu_cond_pend_go_w) begin
			if (pend_exc_valid_q) exc_vec_q <= pend_exc_vec_q;
			else if (cur_cond_q[5]) exc_vec_q <= 8'd11;
			else if (cond_bsun_hit_w && fpcr_q[15]) exc_vec_q <= 8'd48;
		end
	end

	// -----------------------------------------------------------------------
	// Main Sequential Control & Handshake Logic (split per concern for flat muxes)
	// -----------------------------------------------------------------------
	always @(posedge clk) begin
		if (reset || (cir_rest_wr_w && frest_null_w)) begin
			fpcr_12_q <= 12'd0;
			fpsr_25_q <= 25'd0;
		end else begin
			if (cr_xfer_wr_w && cur_cmd_q[12] && (xfer_cnt_q[3:2] == 2'd0)) begin
				if (xfer_be4_w[1]) fpcr_12_q[15:8] <= xfer_rot_w[15:8];
				if (xfer_be4_w[0]) fpcr_12_q[7:4]  <= xfer_rot_w[7:4];
			end
			if (apu_done) begin
				fpsr_25_q[15:8] <= res_exc;
				fpsr_25_q[7:3]  <= fpsr_25_q[7:3] | res_aexc;
				if (res_cc_we)   fpsr_25_q[27:24] <= res_cc;
				if (res_quot_we) fpsr_25_q[23:16] <= res_quot;
			end else if (fast_biu_r2m_ext_w) begin
				fpsr_25_q[15:8] <= 8'h00;
			end else if (biu_cond_pend_go_w && !pend_exc_valid_q && cond_bsun_hit_w) begin
				fpsr_25_q[15] <= 1'b1; // EXC_BSUN
				fpsr_25_q[7]  <= 1'b1; // AEXC_IOP
			end else if (cr_xfer_wr_w && cur_cmd_q[11] && (xfer_cnt_q[3:2] == {1'b0, cur_cmd_q[12]})) begin
				if (xfer_be4_w[3]) fpsr_25_q[27:24] <= xfer_rot_w[27:24];
				if (xfer_be4_w[2]) fpsr_25_q[23:16] <= xfer_rot_w[23:16];
				if (xfer_be4_w[1]) fpsr_25_q[15:8]  <= xfer_rot_w[15:8];
				if (xfer_be4_w[0]) fpsr_25_q[7:3]   <= xfer_rot_w[7:3];
			end
		end
	end

	always @(posedge clk) begin
		if (reset) begin
			fsave_mode_q       <= FSAVE_NONE;
			fsave_apu_busy_q   <= 1'b0;
			fsave_pend_exc_v_q <= 1'b0;
			fsave_wait_q       <= 2'd0;
			frest_mode_q       <= FREST_NONE;
			frest_snap_wait_q  <= 3'd0;
			frest_magic_bad_q  <= 1'b0;
			snap_freeze_q      <= 1'b0;
		end else begin
			// FSAVE sequencing
			if (cir_rest_wr_w) begin
				fsave_mode_q <= FSAVE_NONE;
				fsave_wait_q <= 2'd0;
			end else if (cir_save_idle_go_w) begin
				fsave_mode_q       <= FSAVE_IDLE;
				fsave_idx_q        <= FPU_MODEL ? 6'd13 : 6'd5;
				fsave_pend_exc_v_q <= pend_exc_valid_q;
			end else if (cir_save_busy_go_w) begin
				fsave_mode_q       <= FSAVE_BUSY;
				fsave_idx_q        <= FPU_MODEL ? 6'd52 : 6'd44;
				fsave_apu_busy_q   <= apu_busy;
				fsave_pend_exc_v_q <= pend_exc_valid_q;
			end else if (cir_op_rd_w && (fsave_mode_q != FSAVE_NONE)) begin
				if (fsave_wait_q < fsave_wait_target_w) begin
					fsave_wait_q <= fsave_wait_q + 2'd1;
				end else begin
					fsave_wait_q <= 2'd0;
					if (fsave_idx_q == 6'd0) fsave_mode_q <= FSAVE_NONE;
					else                     fsave_idx_q  <= fsave_idx_step_w;
				end
			end

			// FRESTORE sequencing
			if (cir_ctrl_xab_w && !bus_wdata16_w[1]) begin
				frest_mode_q      <= FREST_NONE;
				frest_snap_wait_q <= 3'd0;
			end else if (cir_rest_wr_w) begin
				fsave_idx_q       <= 6'd0;
				frest_snap_wait_q <= 3'd0;
				frest_magic_bad_q <= 1'b0;
				frest_drain_cnt_q <= 3'd0;
				if (frest_null_w)             frest_mode_q <= FREST_NULL;
				else if (cir_rest_idle_hdr_w) frest_mode_q <= FREST_IDLE;
				else if (cir_rest_busy_hdr_w) frest_mode_q <= FREST_BUSY_WAIT_ABORT;
				else                          frest_mode_q <= FREST_ERR;
			end else if (cir_rest_rd_w) begin
				case (frest_mode_q)
					FREST_NULL:            frest_mode_q <= FREST_NONE;
					FREST_IDLE:            frest_mode_q <= FREST_IDLE_DATA;
					FREST_BUSY_WAIT_ABORT: if (!apu_busy) frest_mode_q <= FREST_BUSY_DATA;
					default:               frest_mode_q <= FREST_NONE;
				endcase
			end else if (wr_op_w && (frest_mode_q == FREST_IDLE_DATA)) begin
				if (frest_idle_end_w) frest_mode_q <= FREST_NONE;
				else                  fsave_idx_q  <= fsave_idx_step_w;
			end
			if (frest_drain_cnt_q != 3'd0) frest_drain_cnt_q <= frest_drain_cnt_q - 3'd1;
			else if (frest_ring_top_w) frest_drain_cnt_q <= 3'd4;
			if (wr_op_w && (frest_mode_q == FREST_BUSY_DATA) && !frest_drain_wait_w) begin
				if ((fsave_idx_q == 6'd0) && (cpu_wdata != BUSY_MAGIC_882))
					frest_magic_bad_q <= 1'b1;
				if (frest_snap_hold_w) begin
					frest_snap_wait_q <= frest_snap_wait_q + 3'd1;
				end else if (!movem_wr_hold_w) begin
					frest_snap_wait_q <= 3'd0;
					if (frest_busy_end_w) frest_mode_q <= FREST_NONE;
					else                  fsave_idx_q  <= fsave_idx_step_w;
				end
			end

			// snap_freeze_q
			if (cir_rest_valid_hdr_w)  snap_freeze_q <= cir_rest_busy_hdr_w;
			else if (cir_save_busy_go_w) snap_freeze_q <= 1'b1;
			else if (fsave_busy_end_rd_w || frest_busy_end_w) snap_freeze_q <= 1'b0;
		end
	end

	always @(posedge clk) begin
		if (reset) begin
			cmd_valid_q      <= 1'b0;
			cmd_from_cu_q    <= 1'b0;
			apu_abort_q      <= 1'b0;
			fp_reset_null_q  <= 1'b0;
			bus_ack_q        <= 1'b0;
			cu_latch_cnt_q   <= 3'd0;
			op_pop_cnt_q     <= 3'd0;
			op_pop_from_cu_q <= 1'b0;
			clr_ram_cnt_q    <= 2'd2;
			movem_wr_wait_q  <= 2'd0;
			biu_r2m_rdy_q    <= 1'b0;
			biu_r2m_ext_q    <= 1'b0;
		end else begin
			if (clr_biu_ctrl_w) begin
				biu_r2m_rdy_q <= 1'b0;
				biu_r2m_ext_q <= 1'b0;
			end else begin
				if (cir_cmd_wr_w)
					biu_r2m_rdy_q <= !apu_active_w && !commit_active_w && !cu_buf_valid_q && (biu_state_q != BIU_MOVEM_OUT) && !movem_in_fast_w && (movem_wr_wait_q != 2'd2);
				else if (biu_state_q == BIU_CMD_PEND)
					biu_r2m_rdy_q <= !apu_active_w && !commit_active_w && !cu_buf_valid_q && !movem_in_fast_w && (movem_wr_wait_q != 2'd2);
				else
					biu_r2m_rdy_q <= 1'b0;

				if (frest_wr_1_w)
					biu_r2m_ext_q <= cpu_wdata[0];
				else if (fast_biu_r2m_ext_w)
					biu_r2m_ext_q <= 1'b1;
				else if (cir_cmd_wr_w || biu_cmd_pend_go_w || launch_en_w)
					biu_r2m_ext_q <= 1'b0;
			end
			cmd_valid_q     <= launch_fast_w || ((op_pop_cnt_q == 3'd1) && !snap_freeze_q && !apu_abort_q);
			cmd_from_cu_q   <= cu_buf_imm_go_w || cu_launch_w;
			apu_abort_q     <= cir_rest_valid_hdr_w || fsave_busy_end_rd_w;
			fp_reset_null_q <= cir_rest_wr_w && frest_null_w;

			if (clr_ram_cnt_q != 2'd0) clr_ram_cnt_q <= clr_ram_cnt_q - 2'd1;
			else if (frest_null_w)     clr_ram_cnt_q <= 2'd2;

			if (cir_rest_valid_hdr_w)   cu_latch_cnt_q <= 3'd0;
			else if (cu_latch_cnt_q != 3'd0) cu_latch_cnt_q <= cu_latch_cnt_q - 3'd1;
			else if (cu_xfer_latch_w)   cu_latch_cnt_q <= 3'd4;

			if (cir_rest_valid_hdr_w) begin
				op_pop_cnt_q <= 3'd0;
			end else if (op_pop_cnt_q != 3'd0) begin
				op_pop_cnt_q <= op_pop_cnt_q - 3'd1;
			end else if (cu_buf_mem_go_w) begin
				op_pop_cnt_q     <= 3'd4;
				op_pop_from_cu_q <= 1'b1;
			end

			if (cir_ctrl_xab_w || cir_rest_valid_hdr_w || !bus_req_w) begin
				movem_wr_wait_q <= 2'd0;
			end else if (movem_wr_wait_q == 2'd2) begin
				movem_wr_wait_q <= 2'd0;
			end else if (movem_wr_wait_q == 2'd1) begin
				movem_wr_wait_q <= 2'd2;
			end else if ((movem_in_wr_w && !movem_in_fast_w) || frest_movem_wr_w) begin
				movem_wr_wait_q <= 2'd1;
			end

			if (!bus_req_w) begin
				bus_ack_q <= 1'b0;
			end else if (bus_stb_w) begin
				if (cpu_rw) begin
					if (fpu_rdata_we_w || fsave_step_rd_w) bus_ack_q <= 1'b1;
				end else begin
					if (cpu_addr[4:3] == 2'b11) begin
						if (!biu_ram_busy_w) bus_ack_q <= 1'b1;
					end else if (cir_op_addr_w && (frest_mode_q == FREST_BUSY_DATA)) begin
						if (!frest_drain_wait_w && !frest_snap_hold_w && !movem_wr_hold_w) bus_ack_q <= 1'b1;
					end else if (!movem_wr_hold_w) begin
						bus_ack_q <= 1'b1;
					end
				end
			end
		end
	end

	always @(posedge clk) begin
		if (reset) begin
			biu_state_q           <= BIU_IDLE;
			commit_state_q        <= COMMIT_IDLE;
			in_null_q             <= 1'b1;
			need_fpiar_q          <= 1'b0;
			ca0_null_pend_q       <= 1'b0;
			xfer_to_buf_q         <= 1'b0;
			pend_exc_valid_q      <= 1'b0;
			pend_mid_q            <= 1'b0;
			exc_hold_is_post_q    <= 1'b0;
			exc_hold_is_mid_q     <= 1'b0;
			cond_bsun_trap_q      <= 1'b0;
			cond_res_true_q       <= 1'b0;
			post_exc_pend_q       <= 1'b0;
			movem_rd_wait_q       <= 1'b0;
			active_released_ca0_q <= 1'b0;
			cu_buf_valid_q        <= 1'b0;
		end else begin
			// 1. APU Completion: Exception Latch & T0/T1 Commit
			if (apu_done) begin
				logic suppress_wr;
				suppress_wr = ((en_exc_w & 8'b0110_0100) != 8'h00);

				if (!fpcr_exc_en_zero_w && !suppress_wr && op_writes_fpn(active_kind_q, active_opmode_q))
					commit_state_q <= active_is_fsincos_q ? COMMIT_RD_T1 : COMMIT_RD_T0;

				// §6.1: FMOVE FPn,<ea> stores its operand as with the trap disabled, then takes a
				// mid-instruction exception (below, once the operand is transferred).  An exception of any
				// other instruction is pending for the next one, also when this one still holds the MPU.
				if (active_kind_q == FPU_CMD_REG_TO_MEM) begin
					post_exc_pend_q <= (en_exc_w != 8'h00);
				end else if (en_exc_w != 8'h00) begin
					pend_exc_valid_q <= 1'b1;
					pend_exc_vec_q   <= en_exc_vec_w;
					if (active_released_ca0_q) cu_buf_valid_q <= 1'b0;
				end
			end

			// 2. T0 / T1 -> FPn / FPc Staged Commit FSM
			if (!apu_busy) begin
				case (commit_state_q)
					COMMIT_RD_T1:  commit_state_q <= COMMIT_WR_FPC;
					COMMIT_WR_FPC: commit_state_q <= COMMIT_WR_FPN;
					COMMIT_RD_T0:  commit_state_q <= COMMIT_WR_FPN;
					COMMIT_WR_FPN: commit_state_q <= COMMIT_IDLE;
					default: ;
				endcase
			end

			// 3. BIU_WAIT_APU Progression
			if (biu_wait_apu_done_w)
				biu_state_q <= (active_kind_q == FPU_CMD_REG_TO_MEM) ? BIU_XFER_OUT : BIU_IDLE;

			// 4 & 5. CU Dispatch & Pending Resolution
			if (cu_dispatch_w) begin
				cu_buf_valid_q        <= 1'b0;
				active_released_ca0_q <= 1'b1;
			end

			if (biu_cmd_pend_go_w || biu_cond_pend_go_w) begin
				logic cmd_hold_exc_w;
				cmd_hold_exc_w = biu_cmd_pend_go_w
					? (pend_report_w ||
					   ((cur_cmd_q[15:13] == 3'b000) && !cur_op_valid_q) ||
					   ((cur_cmd_q[15:13] == 3'b010) && (cur_cmd_q[12:10] != 3'b111) && !cur_op_valid_q) ||
					   (cur_cmd_q[15:13] == 3'b001))
					: (pend_exc_valid_q || cur_cond_q[5]);
				if (cmd_hold_exc_w) begin
					exc_hold_is_post_q <= 1'b0;
					exc_hold_is_mid_q  <= 1'b0;
					need_fpiar_q       <= 1'b0;
					biu_state_q        <= BIU_EXC_HOLD;
				end else if (biu_cmd_pend_go_w) begin
					case (cur_cmd_q[15:13])
						3'b000: begin
							logic rel_early;
							rel_early             = FPU_MODEL && fpcr_exc_en_zero_w;
							active_released_ca0_q <= rel_early;
							need_fpiar_q          <= !rel_early;
							ca0_null_pend_q       <= rel_early;
							biu_state_q           <= rel_early ? BIU_IDLE : BIU_WAIT_APU;
						end
						3'b010: begin
							if (cur_cmd_q[12:10] == 3'b111) begin
								logic rel_early;
								rel_early             = FPU_MODEL && fpcr_exc_en_zero_w;
								active_released_ca0_q <= rel_early;
								need_fpiar_q          <= !rel_early;
								ca0_null_pend_q       <= rel_early;
								biu_state_q           <= rel_early ? BIU_IDLE : BIU_WAIT_APU;
							end else begin
								xfer_to_buf_q <= 1'b0;
								need_fpiar_q  <= !(FPU_MODEL && fpcr_exc_en_zero_w);
								biu_state_q   <= BIU_XFER_IN;
							end
						end
						3'b011: begin
							post_exc_pend_q <= 1'b0;
							need_fpiar_q    <= !fast_biu_r2m_ext_w && !(FPU_MODEL && fpcr_exc_en_zero_w);
							if (cur_cmd_q[12:10] == FMT_PACKDY) begin
								biu_state_q <= BIU_GET_DYN_K;
							end else if (fast_biu_r2m_ext_w) begin
								active_released_ca0_q <= 1'b0;
								biu_state_q           <= BIU_XFER_OUT;
							end else begin
								active_released_ca0_q <= 1'b0;
								biu_state_q           <= BIU_WAIT_APU;
							end
						end
						3'b100: begin
							if (cur_cmd_q[12:10] == 3'b000) begin
								biu_state_q <= BIU_IDLE;
							end else begin
								xfer_to_buf_q <= 1'b0;
								need_fpiar_q  <= 1'b0;
								biu_state_q   <= BIU_XFER_IN;
							end
						end
						3'b101: begin
							if (cur_cmd_q[12:10] == 3'b000) begin
								biu_state_q <= BIU_IDLE;
							end else begin
								post_exc_pend_q <= 1'b0;
								need_fpiar_q    <= 1'b0;
								biu_state_q     <= BIU_XFER_OUT;
							end
						end
						3'b110, 3'b111: begin
							movem_rd_wait_q <= 1'b0;
							need_fpiar_q    <= 1'b0;
							biu_state_q     <= cur_cmd_q[11] ? BIU_MOVEM_GET_MASK
							                 : (cur_cmd_q[13] ? BIU_MOVEM_OUT : BIU_MOVEM_IN);
						end
						default: ;
					endcase
				end else begin
					if (cond_bsun_hit_w && fpcr_q[15]) begin
						exc_hold_is_post_q <= 1'b0;
						exc_hold_is_mid_q  <= 1'b0;
						need_fpiar_q       <= 1'b1;
						cond_bsun_trap_q   <= 1'b1;
						biu_state_q        <= BIU_EXC_HOLD;
					end else begin
						cond_res_true_q <= eval_fp_cond(cur_cond_q[3:0], fpsr_q[27], fpsr_q[26], fpsr_q[24]);
						biu_state_q     <= BIU_IDLE;
					end
				end
			end

			// 6. Targeted Bus Events (consolidated idle/abort/restore clear tree)
			if (rd_stb_w && (cpu_addr[4:1] == 4'h0) && !cond_res_valid_q && (biu_state_q == BIU_IDLE) && ca0_null_pend_q && !need_fpiar_q)
				ca0_null_pend_q <= 1'b0;

			if (cir_save_null_go_w || cir_save_idle_go_w) begin
				ca0_null_pend_q <= 1'b0;
				need_fpiar_q    <= 1'b0;
				if (cir_save_idle_go_w) begin
					pend_exc_valid_q <= 1'b0;
					pend_mid_q       <= 1'b0;
				end
			end

			if (fsave_busy_end_rd_w || cir_rest_valid_hdr_w || (cir_ctrl_xab_w && (!bus_wdata16_w[1] || (biu_state_q == BIU_EXC_HOLD)))) begin
				biu_state_q        <= BIU_IDLE;
				exc_hold_is_post_q <= 1'b0;
				exc_hold_is_mid_q  <= 1'b0;
				need_fpiar_q       <= 1'b0;
				ca0_null_pend_q    <= 1'b0;
				xfer_to_buf_q      <= 1'b0;
				post_exc_pend_q    <= 1'b0;
				cond_bsun_trap_q   <= 1'b0;
				pend_exc_valid_q   <= cir_ctrl_xab_w && pend_exc_keep_w;
				pend_mid_q         <= cir_ctrl_xab_w && pend_exc_keep_w && exc_hold_is_mid_q;
				if (fsave_busy_end_rd_w || cir_rest_valid_hdr_w) begin
					cu_buf_valid_q   <= 1'b0;
					commit_state_q   <= COMMIT_IDLE;
					in_null_q        <= cir_rest_valid_hdr_w ? frest_null_w : 1'b0;
				end
			end else if (cir_ctrl_xab_w) begin
				pend_exc_valid_q <= pend_exc_keep_w;
			end else if (cir_rest_wr_w) begin
				ca0_null_pend_q <= 1'b0;
				xfer_to_buf_q   <= 1'b0;
			end

			if (rd_stb_w && (cpu_addr[4:1] == 4'hA) && (movem_mask_q == 8'h00) &&
			    ((biu_state_q == BIU_MOVEM_IN) || (biu_state_q == BIU_MOVEM_OUT))) begin
				biu_state_q <= BIU_IDLE;
			end
			if (cir_op_rd_w && (fsave_mode_q == FSAVE_NONE)) begin
				if (biu_state_q == BIU_MOVEM_OUT) begin
					if ((movem_word_idx_q == 2'd0) && !movem_rd_wait_q)
						movem_rd_wait_q <= 1'b1;
					else if ((movem_word_idx_q == 2'd0) && movem_rd_wait_q)
						movem_rd_wait_q <= 1'b0;
					else if ((movem_word_idx_q == 2'd2) && movem_last_reg_w)
						biu_state_q <= BIU_IDLE;
				end else if (xfer_out_step_rd_w && xfer_next_done_w) begin
					if (post_exc_pend_q) begin
						post_exc_pend_q    <= 1'b0;
						pend_exc_valid_q   <= 1'b1;
						pend_exc_vec_q     <= exc_vec_q;
						exc_hold_is_post_q <= 1'b0;
						exc_hold_is_mid_q  <= 1'b1;
						biu_state_q        <= BIU_EXC_HOLD;
					end else begin
						biu_state_q <= BIU_IDLE;
					end
				end
			end
			if (pend_can_promote_w) begin
				ca0_null_pend_q <= pend_promote_imm_w;
				if (pend_promote_imm_w) cu_buf_valid_q <= 1'b1;
				xfer_to_buf_q   <= pend_promote_mem_w;
				need_fpiar_q    <= 1'b0;
				biu_state_q     <= pend_promote_imm_w ? BIU_IDLE : BIU_XFER_IN;
			end
			if (cir_cmd_wr_w) begin
				pend_mid_q      <= 1'b0;
				in_null_q       <= 1'b0;
				ca0_null_pend_q <= cu_can_buf_imm_w;
				if (cu_can_buf_imm_w) cu_buf_valid_q <= 1'b1;
				xfer_to_buf_q   <= cu_can_buf_mem_w;
				need_fpiar_q    <= 1'b0;
				biu_state_q     <= cu_can_buf_imm_w ? BIU_IDLE : (cu_can_buf_mem_w ? BIU_XFER_IN : BIU_CMD_PEND);
			end
			if (cir_cond_wr_w) begin
				pend_mid_q      <= 1'b0;
				in_null_q       <= 1'b0;
				ca0_null_pend_q <= 1'b0;
				xfer_to_buf_q   <= 1'b0;
				need_fpiar_q    <= 1'b0;
				biu_state_q     <= BIU_COND_PEND;
			end
			if (frest_idle_end_w || frest_busy_end_w) begin
				if (frest_busy_end_w && frest_magic_bad_q) begin
					pend_exc_valid_q <= 1'b1;
					pend_exc_vec_q   <= 8'd14;
				end else begin
					pend_exc_valid_q <= ~cpu_wdata[27];
					pend_exc_vec_q   <= cpu_wdata[7:0];
				end
			end
			if (frest_wr_1_w) begin
				biu_state_q           <= biu_state_t'(cpu_wdata[31:28]);
				xfer_to_buf_q         <= cpu_wdata[11];
				ca0_null_pend_q       <= cpu_wdata[10];
				need_fpiar_q          <= cpu_wdata[9];
				exc_hold_is_post_q    <= cpu_wdata[8];
				exc_hold_is_mid_q     <= cpu_wdata[7];
				cu_buf_valid_q        <= cpu_wdata[5];
				active_released_ca0_q <= cpu_wdata[3];
				post_exc_pend_q       <= cpu_wdata[2];
				cond_bsun_trap_q      <= cpu_wdata[1];
			end
			if (dynk_wr_w) begin
				active_released_ca0_q <= 1'b0;
				biu_state_q           <= BIU_WAIT_APU;
			end
			if (movem_get_mask_wr_w) begin
				movem_rd_wait_q <= 1'b0;
				biu_state_q     <= cur_cmd_q[13] ? BIU_MOVEM_OUT : BIU_MOVEM_IN;
			end
			if ((biu_state_q == BIU_MOVEM_OUT) && (commit_state_q == COMMIT_IDLE) && !cir_op_rd_w && (movem_word_idx_q == 2'd0)) begin
				movem_rd_wait_q <= 1'b1;
			end
			if (movem_in_step_wr_w && (movem_word_idx_q == 2'd2) && movem_last_reg_w) begin
				biu_state_q <= BIU_IDLE;
			end
			if (xfer_in_done_w && (cur_cmd_q[15:13] == 3'b100)) begin
				biu_state_q <= BIU_IDLE;
			end else if (cu_xfer_latch_w) begin
				cu_buf_valid_q <= 1'b1;
				xfer_to_buf_q  <= 1'b0;
				biu_state_q    <= BIU_IDLE;
			end else if (xfin_launch_w) begin
				active_released_ca0_q <= FPU_MODEL;
				biu_state_q           <= FPU_MODEL ? BIU_IDLE : BIU_WAIT_APU;
			end
			if (wr_stb_w && (cpu_addr[4:1] == 4'hC || cpu_addr[4:1] == 4'hD) && !biu_ram_busy_w) begin
				need_fpiar_q <= 1'b0;
			end
		end
	end

	always @(posedge clk) begin
		if (frest_wr_3_w)
			movem_word_idx_q <= cpu_wdata[23:22];
		else if (biu_cmd_pend_go_w && (cur_cmd_q[15:13] >= 3'b110))
			movem_word_idx_q <= 2'd0;
		else if (cir_op_rd_w && (fsave_mode_q == FSAVE_NONE) && (biu_state_q == BIU_MOVEM_OUT)) begin
			if ((movem_word_idx_q == 2'd0) && movem_rd_wait_q) movem_word_idx_q <= 2'd1;
			else if (movem_word_idx_q == 2'd1)                  movem_word_idx_q <= 2'd2;
			else if (movem_word_idx_q == 2'd2)                  movem_word_idx_q <= 2'd0;
		end else if (movem_in_step_wr_w) begin
			movem_word_idx_q <= (movem_word_idx_q == 2'd2) ? 2'd0 : (movem_word_idx_q + 2'd1);
		end
	end

	wire _unused_ok = &{1'b0, fp_valid_mask};

endmodule
