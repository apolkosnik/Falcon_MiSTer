// Clean-sheet MC68882 microcoded 88-bit parallel Arithmetic Processing Unit (APU) & Sequencer.
// Reference: Motorola MC68881UM/AD, IEEE-754.
// Implements shared 1-cycle 88-bit parallel mantissa ALU, 86-bit bidirectional barrel shifter & LZC,
// 18-bit exponent ALU, IEEE-754 RN/RZ/RM/RP (S/D/X) rounder, 8x86b parallel working registers,
// mul/div/sqrt/fmod, circular/hyperbolic CORDIC, BCD .P pack/unpack, and $1FD4 Busy snapshot.

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE BALANCED" *)
module mc68882_apu
	import mc68882_pkg::*;
(
	input  logic                clk,          // 40 MHz FPU core clock (posedge only)
	input  logic                clk_80,       // 80 MHz synchronous FMOD stepper clock
	input  logic                reset,
	input  logic                abort,        // Pulses on FRESTORE Null/Idle to abort active op

	// Command launch from CIR BIU
	input  logic                cmd_valid,
	input  logic                cmd_from_cu,
	input  fpu_cmd_kind_e       cmd_kind,
	input  logic          [6:0] cmd_opmode,   // Command word bits [6:0] (or FMOVECR offset)
	input  logic          [2:0] cmd_fmt,      // External operand format [12:10]
	input  logic          [2:0] cmd_src_fp,   // Source FPm [12:10] when R/M == 0
	input  logic          [2:0] cmd_dst_fp,   // Primary destination FPn [9:7]
	input  logic          [2:0] cmd_cos_fp,   // Secondary cosine FPc [2:0] for FSINCOS
	input  logic                cmd_is_fsincos,
	input  logic signed   [6:0] cmd_k_factor, // Static/dynamic k-factor for .P BCD
	input  logic                biu_op_we,    // 32-bit streamed operand write into cmd_mem_raw_q
	input  logic          [1:0] biu_op_widx,  // 0=[95:64], 1=[63:32], 2=[31:0]
	input  logic          [3:0] biu_op_be4,
	input  logic         [31:0] biu_op_wdata,
	input  logic          [1:0] fpcr_rnd_mode,
	input  logic          [1:0] fpcr_rnd_prec,
	input  logic                fpcr_exc_en_zero,

	// Execution status & concurrency hazard mask
	output logic                apu_busy,
	output logic                apu_done,
	output logic          [7:0] apu_dst_mask, // Bitmask of FP0..FP7 registers read/written by active op

	// Converted memory result & FPSR status updates
	input  logic          [1:0] biu_res_widx, // 0=[95:64], 1=[63:32], 2=[31:0]
	output logic         [31:0] apu_res_word,
	output logic          [3:0] res_cc,
	output logic                res_cc_we,
	output logic          [7:0] res_quot,
	output logic                res_quot_we,
	output logic          [7:0] res_exc,
	output logic          [4:0] res_aexc,

	// Unified 256 x 80-bit M10K storage & 2048 x 72-bit MicroROM + ctrl ROM ports
	output logic          [7:0] apu_raddr_a,
	output logic          [7:0] apu_raddr_b,
	input  logic         [79:0] apu_rdata_a,
	input  logic         [79:0] apu_rdata_b,
	input  logic          [7:0] fp_valid_mask,
	output logic          [2:0] apu_we3,
	output logic          [7:0] apu_waddr,
	output logic         [79:0] apu_wdata80,
	output logic                apu_w_copy_a,
	output logic         [10:0] urom_addr,
	input  fpu_uword_t          urom_word,
	input  fpu_uctrl_t          urom_ctrl,

	// $1FD4 Busy FSAVE / FRESTORE 39 x 32-bit indexed state snapshot bus
	input  logic                snap_freeze,  // Holds APU/sequencer frozen while BIU snapshots state
	input  logic                snap_rd_en,   // Active during 4-byte FSAVE Busy read window
	input  logic          [5:0] snap_idx,     // Word index 0..38 inside Busy frame APU region
	input  logic          [1:0] snap_sub,     // Byte sub-index 0..2 inside 8b chunked slot 0..23
	output logic         [31:0] snap_rdata,
	input  logic                snap_we,
	input  logic         [31:0] snap_wdata,
	output logic                apu_can_snap  // High when APU is idle, at substep boundary, or in steady FMOD fast loop
);

	// -----------------------------------------------------------------------
	// Encodings matching tools/ucode/mc68882_uasm.py
	// -----------------------------------------------------------------------
	localparam logic [2:0]
		CLS_NORM = 3'd0,
		CLS_ZERO = 3'd1,
		CLS_INF  = 3'd2,
		CLS_QNAN = 3'd3,
		CLS_SNAN = 3'd4;

	localparam logic [3:0]
		EXP_A_ABS = 4'd4,
		EXP_A_NEG = 4'd5,
		EXP_B_ABS = 4'd6,
		EXP_B_NEG = 4'd7;

	localparam logic [3:0]
		FLG_CC_WE      = 4'd1,
		FLG_QUOT_WE    = 4'd2,
		FLG_CLR_EXC    = 4'd3,
		FLG_FIN_AEXC   = 4'd4,
		FLG_CC_AND_FIN = 4'd5;

	localparam logic [1:0]
		APU_IDLE  = 2'd0,
		APU_FETCH = 2'd1,
		APU_SETUP = 2'd2,
		APU_EXEC  = 2'd3;

	// -----------------------------------------------------------------------
	// Architectural / Datapath State Registers & 8 x 86-bit Parallel Regfile
	//   Indices: 0=A, 1=B, 2=C, 3=Z, 4=W, 5=T1, 6=T2, 7=T3
	// -----------------------------------------------------------------------
	logic               sign_a, sign_b, sign_c, sign_z, sign_w;
	logic         [2:0] cls_a,  cls_b,  cls_c,  cls_z,  cls_w;
	logic signed [16:0] exp_a,  exp_b, fmod_diff_q, fmod_diff_40_q;
	(* ramstyle = "MLAB, no_rw_check" *) logic [16:0] exp_mlab      [0:7];
	(* ramstyle = "M10K, no_rw_check" *) logic [10:0] ret_stack_ram [0:127];
	logic        [85:0] reg_man_q [0:7];

`ifdef VERILATOR
	initial begin
		for (int i = 0; i < 8; i++) begin
			exp_mlab[i]  = 17'd0;
			reg_man_q[i] = 86'd0;
		end
		for (int i = 0; i < 128; i++) begin
			ret_stack_ram[i] = 11'd0;
		end
	end
`endif

	// Direct parallel metadata wires derived from reg_man_q[0..7]
	logic [7:0] r75_q, reg_nz86_w;
	always_comb begin
		for (int i = 0; i < 8; i++) begin
			r75_q[i]      = reg_man_q[i][85];
			reg_nz86_w[i] = (reg_man_q[i] != 86'd0);
		end
	end

	wire        a75_q           = reg_man_q[0][85];
	wire        a74_q           = reg_man_q[0][84];
	wire        a0_q            = reg_man_q[0][10];
	wire        manta_nz_lo75_w = (reg_man_q[0][84:0] != 85'd0);
	wire        manta_nz_lo74_w = (reg_man_q[0][83:0] != 84'd0);
	wire  [1:0] b_hi2_q         = reg_man_q[1][85:84];
	wire        c75_q           = reg_man_q[2][85];
	wire  [3:0] c_nib16_q       = reg_man_q[2][77:74];
	wire  [7:0] c_hi8_q         = reg_man_q[2][85:78];
	wire        z75_q           = reg_man_q[3][85];
	wire [18:0] z_hi19_q        = reg_man_q[3][85:67];
	wire        w10_q           = reg_man_q[4][10];
	wire        w63_q           = reg_man_q[4][73];
	wire        w72_q           = reg_man_q[4][82];
	wire  [1:0] w_hi2_q         = reg_man_q[4][75:74];
	wire        w_hi57_nz_w     = (reg_man_q[4][85:29] != 57'd0);
	wire        w_nz_hi24_w     = (reg_man_q[4][73:50] != 24'd0);
	wire        w_nz_mid29_w    = (reg_man_q[4][49:21] != 29'd0);
	wire        w_nz_lo11_q     = (reg_man_q[4][20:10] != 11'd0);
	wire  [3:0] sgl_lgrs_w      = {reg_man_q[0][62:60], (reg_man_q[0][59:10] != 50'd0)};
	wire  [3:0] dbl_lgrs_w      = {reg_man_q[0][33:31], (reg_man_q[0][30:10] != 21'd0)};
	wire  [3:0] ext_lgrs_w      = {reg_man_q[0][22:20], (reg_man_q[0][19:10] != 10'd0)};

	logic        b0_q;
	logic  [1:0] w_b2_b1_q;
	logic        int_ovf_q;
	logic  [3:0] mul_b_chk_q;
	logic  [2:0] mul_b_bit_q;

	// Direct 96-bit memory input & 96-bit memory result registers
	logic [31:0] cmd_mem_hi32_q, cmd_mem_w1_q, cmd_mem_w2_q;
	logic [31:0] res_mem_w0_q,   res_mem_w1_q, res_mem_w2_q;
	wire         cmd_w1_nz_q      = (cmd_mem_w1_q != 32'd0);
	wire         cmd_w1_lo31_nz_q = (cmd_mem_w1_q[30:0] != 31'd0);
	wire         cmd_w1_b30_q     = cmd_mem_w1_q[30];
	wire         cmd_w2_nz_q      = (cmd_mem_w2_q != 32'd0);
	logic        write_t_w, write_t1_w;

	fpu_cmd_kind_e      cmd_kind_q;
	assign              cmd_kind_q       = cmd_kind;
	wire          [6:0] cmd_opmode_q     = cmd_opmode;
	wire          [2:0] cmd_fmt_q        = cmd_fmt;
	wire          [2:0] cmd_src_fp_q     = cmd_src_fp;
	wire          [2:0] cmd_dst_fp_q     = cmd_dst_fp;
	wire          [2:0] cmd_cos_fp_q     = cmd_cos_fp;
	wire                cmd_is_fsincos_q = cmd_is_fsincos;
	wire signed   [6:0] cmd_k_factor_q   = cmd_k_factor;
	wire          [1:0] fpcr_rnd_mode_q  = fpcr_rnd_mode;
	wire          [1:0] fpcr_rnd_prec_q  = fpcr_rnd_prec;

	always_comb begin
		logic [2:0] res_idx3_w;
		res_idx3_w = (((cmd_fmt_q == FMT_SINGLE) || (cmd_fmt_q == FMT_DOUBLE)) ? 3'd1 : 3'd0) + {1'b0, biu_res_widx};
		case (res_idx3_w)
			3'd0:    apu_res_word = res_mem_w0_q;
			3'd1:    apu_res_word = res_mem_w1_q;
			default: apu_res_word = res_mem_w2_q;
		endcase
	end

	logic         [1:0] state_q;
	logic               busy_q;
	logic        [10:0] upc_q, ret_tos_q, ret_ram_q;
	logic         [6:0] loop_cnt_q;
	logic         [2:0] sp_q, ret_base_q;
	logic               ret_wait_q;
	logic               t_written_q, res_mem_valid_q, fast_fmovecr_q, fast_fmove_rr_q, snap_armed_q;
	logic               mul_fast_q, div_fast_q, sqrt_fast_q, cordic_fast_q, cordic_ph_q;
	logic         [1:0] mul_step_q;
	logic       [103:0] mul_acc104_q;
	logic        [25:0] mul_lo26_q;
	logic         [5:0] ds40_cnt_q;
	logic               ds_ld_40_q;
	logic               ds80_is_sqrt_q, ds80_last_ge_q;
	logic         [6:0] ds80_cnt_q;
	logic        [75:0] ds80_w_q, ds80_c_q, ds80_b_q, ds80_rem_q;
	logic         [9:0] apu_tail_cnt_q;
	logic               clk40_tog_q, clk80_tog_q;
	logic               fmod_done_q, fmod_rem_q;
	logic         [7:0] fmod_q_q;
	logic               fmod_ld_go_40_q, fmod_diff_ld_40_q, fmod_a76_ld_40_q, fmod_a76_val_40_q, fmod_q_ld_40_q;
	logic        [63:0] fmod_ld_a64_40_q;
	logic signed [16:0] fmod_diff_val_40_q;
	logic        [63:0] fmod_a_q, fmod_b_q;

	logic        [27:0] scratch28_q;
	logic         [2:0] wb_41_39_q, q_41_39_q;
	logic               neg_exp_inc_setup_q;

	logic         [7:0] q_acc_q;
	logic               fmod_a76_q;
	logic               rem_hi_q, sticky_q, aux_flag_q, in_frem_q, div_ge_q;
	logic               orig_sign_a_q, orig_sign_b_q, trig_sign_q;
	logic         [1:0] quad_q, cordic_mode_q;
	logic               cordic_repeat_q, cordic_sigma_q;
	logic         [6:0] cordic_idx_q, lzc_q;
	wire                lzc_ge_76_w = (lzc_q >= 7'd76);
	logic         [4:0] pow10_idx_q, bcd_ndig_q;
	logic               pow10_neg_q, bcd_sign_q, bcd_inex_q;
	logic        [12:0] pow10_mask_q;
	logic signed [23:0] cw_n_q;
	logic        [12:0] ph_aux_q;
	logic               mul_lo_lsb_q, ph_w75_q;
	logic               rnd_tiny_q;
	logic         [2:0] rnd_grs_q;
	logic         [7:0] apu_raddr_a_q, apu_raddr_b_q;
	logic               exp_b_zero_q, fmod_a_zero_q;

	// Setup -> Exec pipeline registers
	logic         [2:0] reg_p_sel_q;
	logic               fmod_fast_q;
	wb_m_sel_e          wb_m_sel_q;
	logic         [5:0] imm_c10_q;
	logic               imm_fill_q;
	logic         [6:0] sh_amt_q;
	logic        [23:0] lzc_abs24_q;
	logic               sh_fill_bit_q;
	logic               wb_sh_c1_b2_val_q;
	logic               wb_sh_msb_ov_static_q;
	logic               wb_a_we_q, wb_rf_we_base_q;
	logic               wb_mem_raw_we_q;
	logic         [2:0] wb_mem_raw_sel_q;
	logic               cordic_init_zero_q;
	logic               cmp_e_gt_q, cmp_e_eq_q, cmp_e_lt_q;
	logic         [1:0] bcd_e_bin_hi2_q;
	wire         [13:0] bcd_e_bin_w = {bcd_e_bin_hi2_q, scratch28_q[27:16]};
	logic         [4:0] bcd_tz_nib_q;

	logic               alu_sub_q, alu_cin_q, sh_right_q;
	logic         [1:0] rdata_mode_q, ld_m64_mode_q;
	logic         [2:0] wb_mask_mode_q, wb_mask_mode_setup_w;
	logic               wb_m_set_qnan_q, fmovecr_gs1_q;
	wire          [2:0] wb_rf_waddr_q    = urom_ctrl.s0.wb_rf_waddr;
	wire          [1:0] bcd_sp_sel_q     = urom_ctrl.s0.bcd_sp_sel;
	wire          [1:0] alu_wb_mode_q    = urom_ctrl.s0.alu_wb_mode;
	logic         [1:0] ex_lzc_sel_q;
	wire                alu_wb_sel_hi_q  = urom_ctrl.s0.alu_wb_sel_hi;
	wire                wb_sh_keep_hi8_q = urom_ctrl.s0.wb_sh_keep_hi8;
	wire                wb_sh_or_q_q     = urom_ctrl.s0.wb_sh_or_q;
	logic               ex_rnd_fp_bcd_q;
	logic               ex_rnd_inc_sgl_q, ex_rnd_inc_dbl_q, ex_rnd_inc_ext_q;
	wire                ex_bcd_fin_s0_q  = urom_ctrl.is_bcd_fin_s0;
	wire                ex_mul_fin_q     = urom_ctrl.is_mul_fin;
	logic               ex_bcd_operr_q;
	logic               wb_cov3_q, wb_cov14_q;

	wb_m_sel_e          wb_m_sel;
	logic               wb_mov_use_p;
	logic               wb_mul_fin_lsb0;
	alu_a_sel_e         alu_a_sel_setup_w;
	alu_const_sel_e     alu_const_sel_setup_w;
	logic               alu_sub_setup_w, alu_cin_setup_w, sh_right_setup_w;
	logic         [1:0] rdata_mode_setup_w, ld_m64_mode_setup_w;
	logic               wb_m_set_qnan_setup_w, fmovecr_gs1_setup_w;
	logic               wb_sh_use_q_q;
	wire                wb_sh_msb_ov_en_q      = urom_ctrl.s0.wb_sh_msb_ov_base;
	wire                wb_sh_msb_ov_use_q10_q = (urom_ctrl.s0.sh_msb_ov_sel == 3'd1);
	wire                wb_sh_c1_b3_en_q       = urom_ctrl.s0.wb_sh_c1_b3_base && !div_ge_q;
	wire                wb_sh_c1_b2_en_q       = (urom_ctrl.s0.sh_c1_b2_mode != 2'd0) && !(urom_ctrl.s0.ov_div_ge && div_ge_q) && !ex_rnd_fp_bcd_q;
	alu_a_sel_e         alu_a_sel_q;
	alu_b_sel_e         alu_b_sel_q;
	alu_const_sel_e     alu_const_sel_q;

	logic               step2_rnd_int_q, cw_n_op4_q;
	wire apu_active_w      = busy_q && !abort && !snap_freeze;
	wire cmd_launch_w      = !abort && !snap_freeze && !busy_q && cmd_valid;
	logic               mul_zskip_c8_w, mul_zskip_w;

	// Fast hardware loop & FMOVE/FABS/FNEG/MEM_FMOVE predicates
	wire        apu_b_rnan_w   = (apu_raddr_b_q < 8'd8) && !fp_valid_mask[apu_raddr_b_q[2:0]];
	wire [79:0] rdata_src80_w  = apu_b_rnan_w ? 80'h7FFF_FFFF_FFFF_FFFF_FFFF : apu_rdata_b;
	wire [14:0] fast_rr_e15_w  = rdata_src80_w[78:64];
	wire [63:0] fast_rr_m64_w  = rdata_src80_w[63:0];
	wire        fast_rr_zero_w = (fast_rr_e15_w == 15'h0000) && (fast_rr_m64_w == 64'd0);
	wire        fast_rr_norm_w = (fast_rr_e15_w != 15'h0000) && (fast_rr_e15_w != 15'h7FFF) && fast_rr_m64_w[63];
	wire        fast_rr_inf_w  = (fast_rr_e15_w == 15'h7FFF) && (fast_rr_m64_w[62:0] == 63'd0);
	wire        fast_rr_qnan_w = (fast_rr_e15_w == 15'h7FFF) && fast_rr_m64_w[62];
	logic       fast_mem_fmove_q;
	logic       mem_unpack_s;
	logic [2:0] mem_unpack_cls;
	logic [14:0] mem_unpack_eraw;
	wire        fast_mem_norm_w= (mem_unpack_cls == CLS_NORM) && (mem_unpack_eraw != 15'd0) &&
	                             ((cmd_fmt_q != FMT_EXT) || cmd_mem_w1_q[31]);
	wire        fast_mem_zero_w= (mem_unpack_cls == CLS_ZERO);
	wire        fast_mem_inf_w = (mem_unpack_cls == CLS_INF);
	wire        fast_mem_qnan_w= (mem_unpack_cls == CLS_QNAN);
	wire        fast_mem_ok_w  = fast_mem_fmove_q && (fast_mem_zero_w || fast_mem_norm_w || fast_mem_inf_w || fast_mem_qnan_w);
	wire [14:0] fast_mem_e15_w = fast_mem_zero_w ? 15'h0000
	                           : ((fast_mem_inf_w || fast_mem_qnan_w) ? 15'h7FFF
	                           : ((cmd_fmt_q == FMT_SINGLE) ? ({7'd0, cmd_mem_hi32_q[30:23]} + 15'd16256)
	                           : ((cmd_fmt_q == FMT_DOUBLE) ? ({4'd0, cmd_mem_hi32_q[30:20]} + 15'd15360)
	                           : cmd_mem_hi32_q[30:16])));
	wire [63:0] fast_mem_m64_w = (cmd_fmt_q == FMT_SINGLE) ? {!fast_mem_zero_w, cmd_mem_hi32_q[22:0], 40'd0}
	                           : ((cmd_fmt_q == FMT_DOUBLE) ? {!fast_mem_zero_w, cmd_mem_hi32_q[19:0], cmd_mem_w1_q, 11'd0}
	                           : {cmd_mem_w1_q, cmd_mem_w2_q});
	wire        fast_rr_ok_w   = (fast_fmove_rr_q && (fast_rr_zero_w || fast_rr_norm_w || fast_rr_inf_w || fast_rr_qnan_w)) ||
	                             fast_mem_ok_w;
	wire        fast_rr_sign_w = fast_mem_fmove_q ? mem_unpack_s
	                           : (fast_rr_qnan_w ? rdata_src80_w[79]
	                           : ((cmd_opmode_q == 7'h18) ? 1'b0
	                           : ((cmd_opmode_q == 7'h1A) ? ~rdata_src80_w[79] : rdata_src80_w[79])));

	logic        fast_r2m_q;
	logic        fast_r2m_ok_w, fast_r2m_inex_w;
	logic [31:0] fast_r2m_w0_w, fast_r2m_w1_w, fast_r2m_w2_w;
	always_comb begin
		logic        s_w, rem11_nz_w, rem40_nz_w, inc_dbl_w, inc_sgl_w, carry_dbl_w, carry_sgl_w;
		logic [51:0] frac52_w;
		logic [22:0] frac23_w;
		logic [10:0] ed11_w;
		logic  [7:0] es8_w;

		s_w         = rdata_src80_w[79];
		rem11_nz_w  = (fast_rr_m64_w[10:0] != 11'd0);
		rem40_nz_w  = (fast_rr_m64_w[39:0] != 40'd0);
		case (fpcr_rnd_mode_q)
			RND_NEAR: begin
				inc_dbl_w = fast_rr_m64_w[10] && ((fast_rr_m64_w[9:0]  != 10'd0) || fast_rr_m64_w[11]);
				inc_sgl_w = fast_rr_m64_w[39] && ((fast_rr_m64_w[38:0] != 39'd0) || fast_rr_m64_w[40]);
			end
			RND_ZERO: begin
				inc_dbl_w = 1'b0;
				inc_sgl_w = 1'b0;
			end
			RND_MINF: begin
				inc_dbl_w = s_w && rem11_nz_w;
				inc_sgl_w = s_w && rem40_nz_w;
			end
			default: begin
				inc_dbl_w = !s_w && rem11_nz_w;
				inc_sgl_w = !s_w && rem40_nz_w;
			end
		endcase

		{carry_dbl_w, frac52_w} = {1'b0, fast_rr_m64_w[62:11]} + {52'd0, inc_dbl_w};
		{carry_sgl_w, frac23_w} = {1'b0, fast_rr_m64_w[62:40]} + {23'd0, inc_sgl_w};
		ed11_w                  = (fast_rr_e15_w[10:0] + 11'h400) + {10'd0, carry_dbl_w};
		es8_w                   = (fast_rr_e15_w[7:0]  + 8'h80)   + {7'd0,  carry_sgl_w};

		fast_r2m_ok_w   = 1'b0;
		fast_r2m_inex_w = 1'b0;
		fast_r2m_w0_w   = {s_w, fast_rr_e15_w, 16'd0};
		fast_r2m_w1_w   = fast_rr_m64_w[63:32];
		fast_r2m_w2_w   = fast_rr_m64_w[31:0];

		if (fast_r2m_q) begin
			case (cmd_fmt_q)
				FMT_EXT: begin
					fast_r2m_ok_w = fast_rr_zero_w || fast_rr_norm_w || fast_rr_inf_w || fast_rr_qnan_w;
				end
				FMT_DOUBLE: begin
					fast_r2m_ok_w   = fast_rr_zero_w || fast_rr_inf_w || fast_rr_qnan_w ||
					                  (fast_rr_norm_w && (fast_rr_e15_w >= 15'd15361) && (fast_rr_e15_w <= 15'd17405));
					fast_r2m_inex_w = fast_rr_norm_w && rem11_nz_w;
					if (fast_rr_zero_w) begin
						fast_r2m_w1_w = {s_w, 11'h000, 20'd0};
						fast_r2m_w2_w = 32'd0;
					end else if (fast_rr_inf_w) begin
						fast_r2m_w1_w = {s_w, 11'h7FF, 20'd0};
						fast_r2m_w2_w = 32'd0;
					end else if (fast_rr_qnan_w) begin
						fast_r2m_w1_w = {s_w, 11'h7FF, 1'b1, fast_rr_m64_w[61:43]};
						fast_r2m_w2_w = fast_rr_m64_w[42:11];
					end else begin
						fast_r2m_w1_w = {s_w, ed11_w, frac52_w[51:32]};
						fast_r2m_w2_w = frac52_w[31:0];
					end
				end
				FMT_SINGLE: begin
					fast_r2m_ok_w   = fast_rr_zero_w || fast_rr_inf_w || fast_rr_qnan_w ||
					                  (fast_rr_norm_w && (fast_rr_e15_w >= 15'd16257) && (fast_rr_e15_w <= 15'd16509));
					fast_r2m_inex_w = fast_rr_norm_w && rem40_nz_w;
					if (fast_rr_zero_w)
						fast_r2m_w1_w = {s_w, 8'h00, 23'd0};
					else if (fast_rr_inf_w)
						fast_r2m_w1_w = {s_w, 8'hFF, 23'd0};
					else if (fast_rr_qnan_w)
						fast_r2m_w1_w = {s_w, 8'hFF, 1'b1, fast_rr_m64_w[61:40]};
					else
						fast_r2m_w1_w = {s_w, es8_w, frac23_w[22:0]};
				end
				default: ;
			endcase
		end
	end

	wire        fast_loop_q       = fmod_fast_q || mul_fast_q || div_fast_q || sqrt_fast_q || cordic_fast_q;
	wire        mul_fast_cand_w   = urom_ctrl.is_mul_step_s0 && (loop_cnt_q == 7'd75);
	wire        div_fast_cand_w   = (urom_word.apu_op == 6'd20) && urom_ctrl.is_step0 && (loop_cnt_q == 7'd75);
	wire        sqrt_fast_cand_w  = (urom_word.apu_op == 6'd23) && urom_ctrl.is_step0 && (loop_cnt_q == 7'd75);
	wire        cordic_fast_cand_w= (urom_word.apu_op == 6'd29) && urom_ctrl.is_step0 && ((loop_cnt_q == 7'd73) || (loop_cnt_q == 7'd75));
	wire        mul_fast_done_w   = mul_fast_q && (mul_step_q == 2'd3);
	wire        div_fast_done_w   = div_fast_q && (ds40_cnt_q == 6'd0);
	wire        sqrt_fast_done_w  = sqrt_fast_q && (ds40_cnt_q == 6'd0);
	wire        cordic_fast_done_w= cordic_fast_q && cordic_ph_q && (loop_cnt_q == 7'd0);

	// MC68881UM/AD Section 8 Tail Cycle-Accuracy Pacer gate (holds at APU_SETUP before WRITE_T0/T1/CC/DONE)
	wire pacer_gate_w = fast_fmovecr_q || fast_rr_ok_w || fast_r2m_ok_w ||
	                    (!t_written_q && (urom_ctrl.is_write_t0 || urom_ctrl.is_write_t1)) ||
	                    (urom_word.apu_op == 6'd38) || (urom_word.apu_op == 6'd39) ||
	                    ((cmd_kind_q == FPU_CMD_REG_TO_MEM) && (urom_word.seq_op == FSEQ_DONE));
	wire tail_hold_w  = apu_active_w && (state_q == APU_SETUP) && pacer_gate_w && (apu_tail_cnt_q != 10'd0);

	wire                short_op_w        = urom_ctrl.is_short_op || mul_zskip_w;
	wire                ret_hold_w        = ret_wait_q && short_op_w && (urom_word.seq_op == FSEQ_RET);
	wire fmod_fast_w          = urom_ctrl.is_fmod_fast;
	wire fmod_wb_w            = urom_ctrl.is_fmod_wb;
	wire fast_fmovecr_setup_w = apu_active_w && (state_q == APU_SETUP) && !tail_hold_w && fast_fmovecr_q;
	wire fast_fmovecr_done_w  = apu_active_w && (state_q == APU_EXEC)  && fast_fmovecr_q;
	wire fast_rr_setup_w      = apu_active_w && (state_q == APU_SETUP) && !tail_hold_w && fast_rr_ok_w;
	wire fast_rr_done_w       = apu_active_w && (state_q == APU_EXEC)  && (fast_fmove_rr_q || fast_mem_fmove_q);
	wire fast_r2m_setup_w     = apu_active_w && (state_q == APU_SETUP) && !tail_hold_w && fast_r2m_ok_w;
	wire fast_imm_op_q        = fast_fmovecr_q || fast_fmove_rr_q || fast_mem_fmove_q || fast_r2m_q;
	wire exec_step_w          = apu_active_w && (state_q == APU_EXEC)  && !fast_imm_op_q;
	wire setup_step_w         = apu_active_w && (state_q == APU_SETUP) && !tail_hold_w && !short_op_w && !fast_fmovecr_q && !fast_rr_ok_w && !fast_r2m_ok_w;
	wire exec_fin_w           = exec_step_w && (
	                            fmod_fast_q   ? fmod_done_q :
	                            mul_fast_q    ? mul_fast_done_w :
	                            div_fast_q    ? div_fast_done_w :
	                            sqrt_fast_q   ? sqrt_fast_done_w :
	                            cordic_fast_q ? cordic_fast_done_w : 1'b1);
	logic [2:0] rnd_res_cls;
	logic       rnd_need_renorm;
	logic       sgl_dbl_cap_w;
	wire substep_advance_w = apu_active_w && !fast_imm_op_q && (((state_q == APU_SETUP) && !tail_hold_w && !fast_rr_ok_w && !fast_r2m_ok_w && short_op_w && !ret_hold_w) || exec_fin_w);
	wire urom_adv_pred_w   = apu_active_w && !fast_imm_op_q && !fmod_fast_q &&
	                         (((state_q == APU_SETUP) && !tail_hold_w && !fast_rr_ok_w && !fast_r2m_ok_w && short_op_w && !ret_hold_w) ||
	                          (exec_step_w && (
	                              mul_fast_q    ? mul_fast_done_w :
	                              div_fast_q    ? div_fast_done_w :
	                              sqrt_fast_q   ? sqrt_fast_done_w :
	                              cordic_fast_q ? cordic_fast_done_w : 1'b1)));

	// -----------------------------------------------------------------------
	// Shared 18-bit Signed Exponent Add/Sub & Range Predicates
	// -----------------------------------------------------------------------
	logic signed [17:0] exp_alu_a18, exp_alu_b18, exp_alu18_w;
	logic               exp_alu_sub, exp_alu_cin;
	logic        [18:0] exp_alu_raw19_w;
	logic         [5:0] cw_split_hi6_w;
	logic signed [23:0] exp_alu24_w;
	wb_exp_sel_e        wb_exp_sel;
	logic signed [16:0] wb_exp, exp_mlab_rdata;
	logic        [2:0]  exp_mlab_raddr;

	assign exp_mlab_rdata = exp_mlab[exp_mlab_raddr];

	logic signed [16:0] ph_sh_s;
	logic         [7:0] ph_abs8, ph_sub8;
	logic               ph_oob_w, ph_neg_w;
	logic         [6:0] ph_rem_w;
	logic         [1:0] ph_zone_w;
	assign ph_sh_s   = exp_alu18_w[16:0];
	assign ph_neg_w  = ph_sh_s[16];
	wire [12:0] exp_alu_abs13_w = exp_alu18_w[17] ? ((~exp_alu18_w[12:0]) + 13'd1) : exp_alu18_w[12:0];
	assign ph_abs8   = exp_alu_abs13_w[7:0];
	assign ph_oob_w  = ph_neg_w ? (!(&ph_sh_s[15:8]) || (ph_sh_s[7:0] == 8'd0) || (ph_abs8 >= 8'd228))
	                            : ((|ph_sh_s[15:8]) || (ph_abs8 >= 8'd228));
	assign ph_sub8   = (ph_abs8 >= 8'd152) ? 8'd152 : ((ph_abs8 >= 8'd76) ? 8'd76 : 8'd0);
	assign ph_rem_w  = 7'(ph_abs8 - ph_sub8);
	assign ph_zone_w = ph_oob_w ? 2'd3 : ((ph_abs8 >= 8'd152) ? 2'd2 : ((ph_abs8 >= 8'd76) ? 2'd1 : 2'd0));

	wire a_is_nan_w        = (cls_a == CLS_SNAN) || (cls_a == CLS_QNAN);
	wire b_is_nan_w        = (cls_b == CLS_SNAN) || (cls_b == CLS_QNAN);
	wire exp_a_neg_w       = exp_a[16];
	wire exp_a_hi14_1_w    = (&exp_a[15:2]);
	wire exp_a_eq_m1_w     = exp_a[16] && exp_a_hi14_1_w && (&exp_a[1:0]);
	wire exp_a_eq_m2_w     = exp_a[16] && exp_a_hi14_1_w && (exp_a[1:0] == 2'b10);
	wire exp_a_lt_m1_w     = exp_a[16] && !exp_a_eq_m1_w;
	wire exp_a_lt_m2_w     = exp_a[16] && !(exp_a_hi14_1_w && exp_a[1]);
	wire exp_a_hi10_0_w    = !(|exp_a[15:6]);
	wire exp_a_gt_31_w     = !exp_a[16] && (!exp_a_hi10_0_w || exp_a[5]);
	wire exp_a_ge_57_w     = !exp_a[16] && (!exp_a_hi10_0_w || (exp_a[5:0] >= 6'd57));
	wire exp_a_ge_63_w     = !exp_a[16] && (!exp_a_hi10_0_w || (&exp_a[5:0]));
	wire exp_a_in_0_31_w   = !exp_a_neg_w && !exp_a_gt_31_w;
	wire exp_a_in_0_56_w   = !exp_a_neg_w && !exp_a_ge_57_w;
	wire exp_a_in_0_62_w   = !exp_a_neg_w && !exp_a_ge_63_w;
	wire exp_b_neg_w       = exp_b[16];
	wire exp_b_ge_16_w     = !exp_b[16] && (|exp_b[15:4]);
	wire exp_b_gt_89_w     = !exp_b[16] && ((|exp_b[15:7]) || (exp_b[6:0] > 7'd89));

	wire signed [23:0] cw_add_res = exp_alu24_w;

	logic signed [17:0] exp_b_inv18_w;
	wire  [6:0] exp_alu_mag7_w    = ph_abs8[6:0];
	wire        exp_alu_oob_w     = exp_alu18_w[17] ? (!(&exp_alu18_w[17:7]) || (exp_alu18_w[6:0] == 7'd0))
	                                                : (|exp_alu18_w[17:7]);
	wire  [6:0] exp_alu18_abs76_w = (exp_alu_oob_w || (exp_alu_mag7_w >= 7'd76)) ? 7'd76 : exp_alu_mag7_w;
	wire  [6:0] exp_alu_abs86_w   = (exp_alu_oob_w || (exp_alu_mag7_w >= 7'd86)) ? 7'd86 : exp_alu_mag7_w;
	wire  [6:0] align_sh_amt_w    =  exp_alu18_w[17] ? exp_alu_abs86_w : 7'd0;
	wire  [6:0] exp_alu_pos86_w   = !exp_alu18_w[17] ? exp_alu_abs86_w : 7'd0;
	logic [16:0] fscale_sc_u17_w;
	assign exp_alu_raw19_w  = {1'b0, exp_alu_a18} + {1'b0, exp_alu_b18} + {18'd0, exp_alu_cin};
	assign exp_alu18_w      = exp_alu_raw19_w[17:0];
	assign cw_split_hi6_w   = (urom_ctrl.is_cw_split_s1 || (urom_ctrl.exp_b_pre == 4'd8))
	                        ? (((urom_ctrl.exp_b_pre == 4'd8) && exp_alu_sub ? ~cw_n_q[23:18] : cw_n_q[23:18]) + {5'd0, exp_alu_raw19_w[18]})
	                        : {6{exp_alu18_w[17]}};
	assign exp_alu24_w      = {cw_split_hi6_w, exp_alu18_w};

	// -----------------------------------------------------------------------
	// Parallel 88-bit Register Read Ports (P and Q)
	// -----------------------------------------------------------------------
	logic  [2:0] reg_p_sel, reg_q_sel;
	wire   [2:0] reg_p_eff_w = reg_p_sel_q;
	wire   [2:0] reg_q_eff_w = snap_freeze ? 3'd5 : urom_ctrl.s0.reg_q_sel;

	wire  [87:0] reg_p88_raw = {2'b00, reg_man_q[reg_p_eff_w]};
	wire  [87:0] reg_p88_w   = cordic_init_zero_q ? 88'd0 : reg_p88_raw;
	wire  [87:0] reg_q88_raw = {2'b00, reg_man_q[reg_q_eff_w]};
	wire  [87:0] reg_q88_w   = ex_bcd_fin_s0_q ? {10'd0, reg_man_q[reg_q_eff_w][77:10], 10'd0} : reg_q88_raw;

	wire         manta_zero_w = fmod_wb_w ? fmod_a_zero_q : !reg_nz86_w[0];

	// Combinational zero-byte skip check on B[85:0] (fallback for mid-MUL_STEP $1FD4 FRESTORE)
	wire   [7:0] mul_b_byte8_w   = (mul_b_chk_q >= 4'd11) ? 8'd0
	                             : ((mul_b_chk_q == 4'd10) ? {2'b00, reg_man_q[1][85:80]} : reg_man_q[1][mul_b_chk_q*8 +: 8]);
	wire         mul_zskip_cand_w = (state_q == APU_SETUP) && urom_ctrl.is_mul_step_s0 && !mul_fast_cand_w && !b0_q && !reg_nz86_w[2] && !r75_q[2] && !reg_nz86_w[6];
	wire         mul_zskip_c1_w   = mul_zskip_cand_w && (mul_b_chk_q == 4'd1) && (mul_b_bit_q == 3'd3) && (mul_b_byte8_w[7:3] == 5'd0) && (loop_cnt_q >= 7'd5);
	assign       mul_zskip_c8_w   = mul_zskip_cand_w && (mul_b_bit_q == 3'd0) && (mul_b_byte8_w == 8'd0) && (loop_cnt_q >= 7'd8);
	assign       mul_zskip_w      = mul_zskip_c1_w || mul_zskip_c8_w;

	// -----------------------------------------------------------------------
	// FMOVECR & M10K Constant/Register Address Resolution
	// -----------------------------------------------------------------------
	(* ramstyle = "M10K" *) logic [16:0] fmovecr_rom_q;
	(* ramstyle = "M10K" *) reg [16:0] fmovecr_rom_arr [0:127];
	initial begin
		for (int k = 0; k < 128; k++) fmovecr_rom_arr[k] = {8'd37, 2'b00, 7'd37};
		fmovecr_rom_arr[7'h00] = {8'd154, 2'b11, 7'd32};
		fmovecr_rom_arr[7'h0B] = {8'd155, 2'b11, 7'd33};
		fmovecr_rom_arr[7'h0C] = {8'd156, 2'b11, 7'd34};
		fmovecr_rom_arr[7'h0D] = {8'd157, 2'b11, 7'd35};
		fmovecr_rom_arr[7'h0E] = {8'd36,  2'b01, 7'd36};
		fmovecr_rom_arr[7'h0F] = {8'd37,  2'b00, 7'd37};
		fmovecr_rom_arr[7'h30] = {8'd158, 2'b11, 7'd38};
		fmovecr_rom_arr[7'h31] = {8'd159, 2'b11, 7'd39};
		for (int k = 2; k <= 7; k++) fmovecr_rom_arr[7'h30 + k[6:0]] = {1'b0, 7'(38 + k), 2'b00, 7'(38 + k)};
		fmovecr_rom_arr[7'h38] = {8'd160, 2'b11, 7'd46};
		fmovecr_rom_arr[7'h39] = {8'd47,  2'b01, 7'd47};
		fmovecr_rom_arr[7'h3A] = {8'd186, 2'b11, 7'd48};
		fmovecr_rom_arr[7'h3B] = {8'd187, 2'b11, 7'd49};
		fmovecr_rom_arr[7'h3C] = {8'd188, 2'b11, 7'd50};
		fmovecr_rom_arr[7'h3D] = {8'd51,  2'b01, 7'd51};
		fmovecr_rom_arr[7'h3E] = {8'd189, 2'b11, 7'd52};
		fmovecr_rom_arr[7'h3F] = {8'd190, 2'b11, 7'd53};
	end
	always @(posedge clk) fmovecr_rom_q <= fmovecr_rom_arr[cmd_opmode_q[6:0]];
	wire [6:0] fmovecr_addr      = fmovecr_rom_q[6:0];
	wire [1:0] fmovecr_gs        = fmovecr_rom_q[8:7];
	wire [7:0] fmovecr_rn_addr   = fmovecr_rom_q[16:9];
	wire       fmovecr_is_zero_w = (fmovecr_addr == 7'd37);

	wire cordic_le25_w = (cordic_idx_q <= 7'd25);
	wire a_is_spec_w   = (urom_word.a_sel[6:3] == 4'd3) && (urom_word.a_sel[2:0] >= 3'd1) && (urom_word.a_sel[2:0] <= 3'd5);
	logic [7:0] raddr_a_spec_w;
	always_comb begin
		case (urom_word.a_sel[2:0])
			3'd1:    raddr_a_spec_w = {5'd0, cmd_dst_fp_q};
			3'd2:    raddr_a_spec_w = {1'b0, fmovecr_addr};
			3'd3:    raddr_a_spec_w = cordic_le25_w ? {3'b100, cordic_idx_q[4:0]} : 8'd128;
			3'd4:    raddr_a_spec_w = cordic_le25_w ? {3'b101, cordic_idx_q[4:0]} : 8'd161;
			default: raddr_a_spec_w = {3'b110, !pow10_neg_q, pow10_idx_q[3:0]};
		endcase
	end

	logic [7:0] raddr_a_comb, raddr_b_comb;
	logic [4:0] bcd_idx_base_w, bcd_idx_m1_w;
	wire        cmp_uses_const_w = (urom_ctrl.b_rom_ov_sel != 4'd0);

	assign bcd_idx_base_w = (urom_ctrl.is_bcd_pack_s4 && (cmd_k_factor_q <= 7'sd0))
	                      ? pow10_idx_q : bcd_ndig_q;
	assign bcd_idx_m1_w   = bcd_idx_base_w - 5'd1;

	assign raddr_a_comb = (upc_q == 11'h00D) ? {5'd0, cmd_dst_fp_q}
	                    : (urom_ctrl.is_ph_m1 ? apu_raddr_a_q
	                    : (a_is_spec_w ? raddr_a_spec_w : {1'b0, urom_word.a_sel}));
	always_comb begin
		if (!busy_q) begin
			raddr_b_comb = (urom_word.b_sel == 7'd24) ? {5'd0, cmd_src_fp_q}
			             : {1'b0, urom_word.b_sel};
		end else if (upc_q == 11'h00D) begin
			raddr_b_comb = {5'd0, cmd_dst_fp_q};
		end else begin
			case (urom_ctrl.b_addr_mode)
				4'd1:    raddr_b_comb = {5'd0, cmd_src_fp_q};
				4'd3:    raddr_b_comb = apu_raddr_b_q;
				4'd4:    raddr_b_comb = raddr_a_comb;
				4'd5:    raddr_b_comb = sign_a ? 8'd245 : 8'd246;
				4'd6:    raddr_b_comb = {4'hF, urom_ctrl.b_rom_ov_sel};
				4'd7,
				4'd10:   raddr_b_comb = {3'b111, bcd_idx_m1_w};
				4'd8:    raddr_b_comb = {3'b111, bcd_ndig_q};
				4'd9:    raddr_b_comb = {3'b111, ((cmd_k_factor_q <= 7'sd0) ? 5'd17 : bcd_ndig_q)};
				default: raddr_b_comb = {1'b0, urom_word.b_sel};
			endcase
		end
	end

	wire cordic_next_rep_w = cordic_mode_q[1] && !cordic_repeat_q &&
	                         ((cordic_idx_q == 7'd4) || (cordic_idx_q == 7'd13) || (cordic_idx_q == 7'd40));
	wire [6:0] cordic_next_idx_w = cordic_next_rep_w ? cordic_idx_q : (cordic_idx_q + 7'd1);
	wire [7:0] cordic_rom_addr_w = (exec_step_w && cordic_fast_q)
	                             ? {2'b10, cordic_mode_q[1], cordic_next_idx_w[4:0]}
	                             : {2'b10, cordic_mode_q[1], cordic_idx_q[4:0]};

	wire fast_fmovecr_launch_w   = (cmd_kind == FPU_CMD_FMOVECR) && (fpcr_rnd_prec == PREC_EXT) && (fpcr_rnd_mode == RND_NEAR);
	wire fast_fmove_rr_launch_w  = (cmd_kind == FPU_CMD_REG_OP) && (fpcr_rnd_prec == PREC_EXT) &&
	                               ((cmd_opmode == 7'h00) || (cmd_opmode == 7'h18) || (cmd_opmode == 7'h1A));
	wire fast_mem_fmove_launch_w = (cmd_kind == FPU_CMD_MEM_OP) && (fpcr_rnd_prec == PREC_EXT) && (cmd_opmode == 7'h00) &&
	                               ((cmd_fmt == FMT_SINGLE) || (cmd_fmt == FMT_DOUBLE) || (cmd_fmt == FMT_EXT));
	wire fast_r2m_launch_w       = (cmd_kind == FPU_CMD_REG_TO_MEM) && fpcr_exc_en_zero &&
	                               ((cmd_fmt == FMT_SINGLE) || (cmd_fmt == FMT_DOUBLE) || (cmd_fmt == FMT_EXT));
	wire is_monadic_launch_w     = !(((cmd_opmode[6:0] >= 7'h20) && (cmd_opmode[6:0] <= 7'h28)) || (cmd_opmode[6:0] == 7'h38));
	wire is_monadic_op_w         = !(((cmd_opmode_q[6:0] >= 7'h20) && (cmd_opmode_q[6:0] <= 7'h28)) || (cmd_opmode_q[6:0] == 7'h38));

	assign apu_raddr_a = cmd_launch_w ? {5'd0, cmd_dst_fp}
	                   : ((substep_advance_w && !fast_loop_q) ? raddr_a_comb : apu_raddr_a_q);
	assign apu_raddr_b = cmd_launch_w ? {5'd0, (((cmd_kind == FPU_CMD_REG_OP) && !is_monadic_launch_w && !fast_fmove_rr_launch_w) ? cmd_dst_fp : cmd_src_fp)}
	                   : (((setup_step_w && cordic_fast_cand_w) || (exec_step_w && cordic_fast_q && cordic_ph_q && (loop_cnt_q != 7'd0))) ? cordic_rom_addr_w
	                   : ((substep_advance_w && !fast_loop_q) ? raddr_b_comb : apu_raddr_b_q));
	assign apu_busy    = busy_q;

	// -----------------------------------------------------------------------
	// Rounding Controls & Effective Precision / Min-Max Exponents
	// -----------------------------------------------------------------------
	wire rnd_do_fp      = urom_ctrl.is_rnd_fp;
	wire rnd_do_mem_fp  = urom_ctrl.is_rnd_mem_fp;
	wire rnd_do_mem_int = urom_ctrl.is_rnd_mem_int;

	wire rnd_fmt_sd_w    = (cmd_fmt_q == FMT_SINGLE) || (cmd_fmt_q == FMT_DOUBLE);
	wire rnd_fmt_int_w   = (cmd_fmt_q == FMT_BYTE) || (cmd_fmt_q == FMT_WORD) || (cmd_fmt_q == FMT_LONG);
	wire rnd_fp_active   = rnd_do_fp || (rnd_do_mem_fp && rnd_fmt_sd_w);
	wire rnd_bcd_active  = urom_ctrl.is_bcd_unp_rnd;
	wire rnd_int_active  = rnd_do_mem_int && rnd_fmt_int_w;
	assign step2_rnd_int_q = urom_ctrl.is_rnd_int_s2 && rnd_fmt_int_w;
	wire rnd_idle_w      = !rnd_fp_active && !rnd_bcd_active && !rnd_do_mem_fp && !rnd_int_active;

	wire transc_ovfl_w   = (cmd_opmode_q == 7'h02) || (cmd_opmode_q == 7'h08) || (cmd_opmode_q == 7'h10) ||
	                       (cmd_opmode_q == 7'h11) || (cmd_opmode_q == 7'h12) || (cmd_opmode_q == 7'h19);

	logic         [1:0] rnd_eff_prec;
	logic               rnd_sgl_exp_ext;
	logic signed [16:0] rnd_min_exp;
	logic               rnd_inc_sgl_w, rnd_inc_dbl_w, rnd_inc_ext_w;

	always_comb begin
		rnd_sgl_exp_ext = 1'b0;
		case (urom_ctrl.rnd_prec_mode)
			2'd1: begin
				rnd_eff_prec    = PREC_SGL;
				rnd_sgl_exp_ext = 1'b1;
			end
			2'd2:    rnd_eff_prec = PREC_EXT;
			2'd3: begin
				case (cmd_fmt_q)
					FMT_SINGLE: rnd_eff_prec = PREC_SGL;
					FMT_DOUBLE: rnd_eff_prec = PREC_DBL;
					default:    rnd_eff_prec = PREC_EXT;
				endcase
			end
			// FGETMAN and FREM are exact (their INEX2 is always clear): not rounded to the FPCR's precision
			default: rnd_eff_prec = ((cmd_opmode_q == 7'h1F) || (cmd_opmode_q == 7'h25)) ? PREC_EXT : fpcr_rnd_prec_q;
		endcase
		case (rnd_eff_prec)
			PREC_SGL: begin
				rnd_inc_sgl_w = 1'b1; rnd_inc_dbl_w = 1'b0; rnd_inc_ext_w = 1'b0;
			end
			PREC_DBL: begin
				rnd_inc_sgl_w = 1'b0; rnd_inc_dbl_w = 1'b1; rnd_inc_ext_w = 1'b0;
			end
			default: begin
				rnd_inc_sgl_w = 1'b0; rnd_inc_dbl_w = 1'b0; rnd_inc_ext_w = 1'b1;
			end
		endcase
		rnd_min_exp = (rnd_bcd_active || rnd_sgl_exp_ext || (rnd_eff_prec == PREC_EXT)) ? -17'sd16383
		            : ((rnd_eff_prec == PREC_DBL) ? -17'sd1022 : -17'sd126);
	end

	wire int_sign_w = cmd_mem_hi32_q[31];
	wire int_zero_w = (cmd_mem_hi32_q[31:24] == 8'd0) &&
	                  ((cmd_fmt_q == FMT_BYTE) ||
	                   ((cmd_mem_hi32_q[23:16] == 8'd0) &&
	                    ((cmd_fmt_q == FMT_WORD) || (cmd_mem_hi32_q[15:0] == 16'd0))));

	// P / Q Read Port Selection
	always_comb begin
		reg_p_sel = (urom_ctrl.s0.ov_div_ge && div_ge_q) ? 3'd0 : urom_ctrl.s0.reg_p_sel;
		reg_q_sel = urom_ctrl.s0.reg_q_sel;

		if (snap_freeze) begin
			reg_q_sel = 3'd5;
			reg_p_sel = (snap_idx <= 6'd23) ? snap_idx[4:2] : 3'd0;
		end else begin
			if (((urom_ctrl.wb_ov_mode == 3'd3) && rnd_fp_active) || (urom_ctrl.wb_ov_mode == 3'd4))
				reg_p_sel = 3'd4;
			else if (rnd_do_mem_fp && (cmd_fmt_q == FMT_EXT))
				reg_p_sel = 3'd2;
			else if (urom_ctrl.is_bcd_pak_i_s0 && (cls_a == CLS_QNAN || cls_a == CLS_SNAN))
				reg_p_sel = 3'd0;
			else if (urom_ctrl.is_pack_sd1)
				reg_p_sel = div_ge_q ? 3'd0 : 3'd4;
		end
	end

	always_comb begin
		if (snap_freeze) begin
			case (snap_idx[1:0])
				2'd2:    exp_mlab_raddr = 3'd2;
				2'd3:    exp_mlab_raddr = 3'd3;
				2'd0:    exp_mlab_raddr = 3'd4;
				default: exp_mlab_raddr = 3'd6;
			endcase
		end else if (rnd_do_mem_fp) begin
			exp_mlab_raddr = 3'd2;
		end else if ((urom_ctrl.s0.exp_a_flat == 4'd11) && !urom_ctrl.s0.exp_abs_use_mlab) begin
			exp_mlab_raddr = (urom_ctrl.s0.exp_mlab_act[1:0] == 2'd3) ? urom_word.imm12[2:0] : 3'd3;
		end else begin
			exp_mlab_raddr = 3'd6;
		end
	end

	// -----------------------------------------------------------------------
	// Parallel 88-bit Memory Operand Unpack, Constant Load & BCD Precompute
	// -----------------------------------------------------------------------
	logic        mem_unp_b_nz_w, mem_unp_b_ext_w, mem_unp_b_dbl_w, mem_unp_b_lsb_w;

	always_comb begin
		logic  [7:0] e8;
		logic [10:0] e11;
		logic [14:0] e15;
		logic [22:0] f23;
		logic        f52_zero_w, m64_zero_w, m63_zero_w;

		e8              = cmd_mem_hi32_q[30:23];
		f23             = cmd_mem_hi32_q[22:0];
		e11             = cmd_mem_hi32_q[30:20];
		e15             = cmd_mem_hi32_q[30:16];
		f52_zero_w      = (cmd_mem_hi32_q[19:0] == 20'd0) && !cmd_w1_nz_q;
		m64_zero_w      = !cmd_w1_nz_q && !cmd_w2_nz_q;
		m63_zero_w      = !cmd_w1_lo31_nz_q && !cmd_w2_nz_q;
		mem_unpack_s    = 1'b0;
		mem_unpack_cls  = CLS_NORM;
		mem_unpack_eraw = 15'd0;
		mem_unp_b_nz_w  = 1'b0;
		mem_unp_b_ext_w = 1'b0;
		mem_unp_b_dbl_w = 1'b0;
		mem_unp_b_lsb_w = 1'b0;

		case (cmd_fmt_q)
			FMT_BYTE, FMT_WORD, FMT_LONG, FMT_SINGLE: begin
				if (cmd_fmt_q == FMT_SINGLE) begin
					mem_unpack_s = cmd_mem_hi32_q[31];
					if (e8 == 8'hFF) begin
						mem_unpack_cls = (f23 == 23'd0) ? CLS_INF : (f23[22] ? CLS_QNAN : CLS_SNAN);
					end else if (e8 == 8'h00) begin
						if (f23 == 23'd0) mem_unpack_cls = CLS_ZERO;
						else              mem_unp_b_nz_w = 1'b1;
					end else begin
						mem_unpack_eraw = {7'd0, e8};
						mem_unp_b_nz_w  = 1'b1;
						mem_unp_b_lsb_w = 1'b1;
					end
				end else begin
					mem_unpack_s   = int_sign_w;
					mem_unpack_cls = int_zero_w ? CLS_ZERO : CLS_NORM;
					if (!int_zero_w) mem_unpack_eraw = 15'd31;
				end
			end
			FMT_DOUBLE: begin
				mem_unpack_s = cmd_mem_hi32_q[31];
				if (e11 == 11'h7FF) begin
					mem_unpack_cls = f52_zero_w ? CLS_INF : (cmd_mem_hi32_q[19] ? CLS_QNAN : CLS_SNAN);
				end else if (e11 == 11'h000) begin
					if (f52_zero_w) mem_unpack_cls = CLS_ZERO;
					else begin mem_unp_b_nz_w = 1'b1; mem_unp_b_dbl_w = 1'b1; end
				end else begin
					mem_unpack_eraw = {4'd0, e11};
					mem_unp_b_nz_w  = 1'b1;
					mem_unp_b_dbl_w = 1'b1;
					mem_unp_b_lsb_w = 1'b1;
				end
			end
			default: begin
				mem_unpack_s = cmd_mem_hi32_q[31];
				if (e15 == 15'h7FFF) begin
					mem_unpack_cls = m63_zero_w ? CLS_INF : (cmd_w1_b30_q ? CLS_QNAN : CLS_SNAN);
				end else if (m64_zero_w) begin
					mem_unpack_cls = CLS_ZERO;
				end else begin
					mem_unpack_eraw = e15;
					mem_unp_b_nz_w  = 1'b1;
					mem_unp_b_ext_w = 1'b1;
					mem_unp_b_dbl_w = 1'b1;
					mem_unp_b_lsb_w = 1'b1;
				end
			end
		endcase
	end

	logic [87:0] mem_unp88_w;
	always_comb begin
		logic sgl_imp, dbl_imp, dbl_norm;
		sgl_imp  = (cmd_mem_hi32_q[30:23] != 8'h00);
		dbl_imp  = (cmd_mem_hi32_q[30:20] != 11'h000);
		dbl_norm = dbl_imp && (cmd_mem_hi32_q[30:20] != 11'h7FF);
		if (ld_m64_mode_q == 2'd1) begin
			mem_unp88_w = {2'b00, cmd_mem_hi32_q[3:0], cmd_mem_w1_q, cmd_mem_w2_q, 18'd0};
		end else if (ld_m64_mode_q == 2'd2) begin
			mem_unp88_w = {2'b00, 1'b1, cmd_mem_w1_q[30:0], cmd_mem_w2_q, 22'd0};
		end else begin
			case (cmd_fmt_q)
				FMT_SINGLE: mem_unp88_w = {2'b00, sgl_imp, cmd_mem_hi32_q[22:0], 62'd0};
				FMT_DOUBLE: mem_unp88_w = dbl_norm
				                        ? {2'b00, 1'b1, cmd_mem_hi32_q[19:0], cmd_mem_w1_q, 33'd0}
				                        : {13'd0, dbl_imp, cmd_mem_hi32_q[19:0], cmd_mem_w1_q, 22'd0};
				FMT_LONG:   mem_unp88_w = {2'b00, cmd_mem_hi32_q, 54'd0};
				FMT_WORD:   mem_unp88_w = {2'b00, {16{int_sign_w}}, cmd_mem_hi32_q[31:16], 54'd0};
				FMT_BYTE:   mem_unp88_w = {2'b00, {24{int_sign_w}}, cmd_mem_hi32_q[31:24], 54'd0};
				default:    mem_unp88_w = {2'b00, cmd_mem_w1_q, cmd_mem_w2_q, 22'd0};
			endcase
		end
	end

	// 80-bit ROM Constant Decoder (rdata_88_w)
	logic [87:0] rdata_88_w, cordic_cz88_w;
	always_comb begin
		logic  [6:0] cz_bit_w;
		cz_bit_w      = 7'd83 - cordic_idx_q;
		cordic_cz88_w = 88'd0;
		if ((cz_bit_w >= 7'd8) && (cz_bit_w <= 7'd57))
			cordic_cz88_w[cz_bit_w] = 1'b1;

		case (rdata_mode_q)
			2'd0:    rdata_88_w = cordic_cz88_w;
			2'd1:    rdata_88_w = {2'b00, rdata_src80_w[79:0], 6'd0};
			2'd2:    rdata_88_w = {2'b00, rdata_src80_w[63:0], fmovecr_gs1_q, 21'd0};
			default: rdata_88_w = {2'b00, rdata_src80_w[75:0], 10'd0};
		endcase
	end

	// -----------------------------------------------------------------------
	// Parallel 86-bit Leading Zero Counter (bit 85 -> 0, 86 when all zero)
	// -----------------------------------------------------------------------
	logic [85:0] lzc_in86_w;
	logic  [6:0] lzc_cnt;
	always_comb begin
		logic [85:0] mulfin_q86_w;
		mulfin_q86_w = c75_q ? reg_q88_w[85:0] : {reg_q88_w[84:0], 1'b0};
		case (ex_lzc_sel_q)
			2'd1:    lzc_in86_w = {rdata_src80_w[63:0], 22'd0};
			2'd2:    lzc_in86_w = ex_mul_fin_q ? mulfin_q86_w : {lzc_abs24_q, 62'd0};
			default: lzc_in86_w = reg_p88_w[85:0];
		endcase

		lzc_cnt = 7'd86;
		for (int b = 0; b < 86; b++) begin
			if (lzc_in86_w[b])
				lzc_cnt = 7'(85 - b);
		end
	end

	// -----------------------------------------------------------------------
	// Parallel 86-bit Bidirectional Barrel Shifter + Exact Sticky Mask
	// -----------------------------------------------------------------------
	logic  [6:0] sh_amt, sh_amt_eff_w;
	logic        sh_right, sh_arith, sh_fill_bit_w, sh_use_q_w, sh_bcd_fin_s0_w;
	logic        is_mov_reg_w, mov_use_p_eff_w, step2_sh_rnd_setup_w;
	wire         rnd_ext_prec_w = rnd_bcd_active || rnd_sgl_exp_ext || (rnd_eff_prec == PREC_EXT);
	wire         rnd_ovfl_chk_w = rnd_ext_prec_w ? (!exp_a[16] && (|exp_a[15:14]))
	                            : ((rnd_eff_prec == PREC_DBL)
	                                ? (!exp_a[16] && (|exp_a[15:10]))
	                                : (!exp_a[16] && (|exp_a[15:7])));
	wire   [6:0] rnd_sub_lim_w      = rnd_ext_prec_w ? 7'd66 : ((rnd_eff_prec == PREC_DBL) ? 7'd55 : 7'd26);
	wire         exp_a_lt_rnd_sub_w = !cw_n_q[23] && ((|cw_n_q[17:7]) || (cw_n_q[6:0] >= rnd_sub_lim_w));

	always_comb begin
		is_mov_reg_w    = urom_ctrl.s0.is_mov_reg_base ||
		                  (urom_ctrl.ov_is_s26_27 && (cls_a == CLS_SNAN)) ||
		                  (urom_ctrl.s0.ov_div_ge && div_ge_q);
		mov_use_p_eff_w = wb_mov_use_p || urom_ctrl.s0.wb_mul_fin_use_p;

		sh_right = urom_ctrl.s0.sh_right;
		sh_arith = urom_ctrl.is_sh_arith;

		if (is_mov_reg_w) begin
			sh_right = 1'b0;
			sh_arith = 1'b0;
			case (urom_ctrl.s0.wb_mov_mode)
				2'd1:    sh_amt = 7'd1;
				2'd2:    sh_amt = 7'd1;
				2'd3:    sh_amt = 7'd47;
				default: sh_amt = 7'd0;
			endcase
		end else if (step2_sh_rnd_setup_w) begin
			sh_right = 1'b0;
			sh_arith = 1'b0;
			sh_amt   = 7'd12;
		end else if (urom_ctrl.is_pack_sd1) begin
			sh_right = div_ge_q;
			sh_arith = 1'b0;
			sh_amt   = div_ge_q ? ((cmd_fmt_q == FMT_SINGLE) ? 7'd8 : 7'd11)
			                    : ((cmd_fmt_q == FMT_SINGLE) ? 7'd4 : 7'd1);
		end else begin
			case (urom_ctrl.sh_amt_mode)
				3'd0: sh_amt = (urom_ctrl.ov_is_s21 && exp_a[0]) ? 7'd0 : {4'd0, urom_ctrl.sh_amt_k3};
				3'd1: sh_amt = lzc_q;
				3'd2: sh_amt = align_sh_amt_w;
				3'd3: sh_amt = exp_alu_pos86_w;
				3'd4: sh_amt = cordic_idx_q;
				3'd5: sh_amt = ph_aux_q[6:0];
				3'd6: sh_amt = exp_a_lt_rnd_sub_w ? 7'd86 : cw_n_q[6:0];
				default: sh_amt = {5'd17 - bcd_ndig_q, 2'b00};
			endcase
		end

		sh_amt_eff_w    = sh_amt;
		sh_bcd_fin_s0_w = urom_ctrl.is_bcd_fin_s0;
		sh_use_q_w      = sh_bcd_fin_s0_w || step2_sh_rnd_setup_w || (is_mov_reg_w && !mov_use_p_eff_w);
		sh_fill_bit_w   = (sh_right && sh_arith && r75_q[sh_use_q_w ? reg_q_sel : reg_p_sel]);
	end

	logic [87:0] sh_out88_w;
	logic        sh_sticky;
	always_comb begin
		logic [85:0] sh_in86_w, sh_res86_w, st_mask86_w;
		logic signed [86:0] sh_sin87_w;
		sh_in86_w   = wb_sh_use_q_q ? reg_q88_w[85:0] : reg_p88_w[85:0];
		sh_sin87_w  = $signed({sh_fill_bit_q, sh_in86_w});
		sh_res86_w  = 86'd0;
		st_mask86_w = 86'd0;
		sh_sticky   = 1'b0;
		if (sh_right_q) begin
			if (sh_amt_q >= 7'd86) begin
				sh_res86_w = {86{sh_fill_bit_q}};
				sh_sticky  = (sh_in86_w != 86'd0);
			end else begin
				sh_res86_w  = 86'(sh_sin87_w >>> sh_amt_q);
				st_mask86_w = (86'd1 << sh_amt_q) - 86'd1;
				sh_sticky   = ((sh_in86_w & st_mask86_w) != 86'd0);
			end
		end else begin
			sh_sticky  = 1'b0;
			sh_res86_w = (sh_amt_q >= 7'd86) ? 86'd0 : (sh_in86_w << sh_amt_q);
		end
		sh_out88_w = {2'b00, sh_res86_w};
	end

	wire       sh_out9_nz_w = (sh_out88_w[9:0] != 10'd0);
	wire [2:0] sh_grs3_w    = {sh_out88_w[9], sh_out88_w[8], (sh_out88_w[7:0] != 8'd0)};
	wire [3:0] sh_bcd_lo_w  = {sh_out88_w[29:27], (sh_out88_w[26:0] != 27'd0)};
	wire [3:0] sh_62_60_w   = {sh_out88_w[62:60], (sh_out88_w[59:56] != 4'd0)};
	wire       sh_nz_c1_w   = (sh_out88_w[55:8] != 48'd0);
	wire       sh_nz_c0_w   = (sh_out88_w[7:0] != 8'd0);

	// -----------------------------------------------------------------------
	// Parallel 88-bit Adder / Subtractor
	// -----------------------------------------------------------------------
	logic rnd_g_bit, rnd_r_bit, rnd_s_bit, rnd_lsb_bit, rnd_lost_bits, rnd_inc_bit;
	logic rnd_int_g, rnd_int_r, rnd_int_s, rnd_int_lost, rnd_int_inc, round_int_inc_eff;

	always_comb begin
		logic l_b, g_b, r_b, s_b;
		case (rnd_bcd_active ? PREC_EXT : rnd_eff_prec)
			PREC_SGL: {l_b, g_b, r_b, s_b} = sgl_lgrs_w;
			PREC_DBL: {l_b, g_b, r_b, s_b} = dbl_lgrs_w;
			default:  {l_b, g_b, r_b, s_b} = ext_lgrs_w;
		endcase
		rnd_lsb_bit   = l_b;
		rnd_g_bit     = g_b;
		rnd_r_bit     = r_b;
		rnd_s_bit     = s_b || sticky_q || (rnd_bcd_active && bcd_inex_q);
		rnd_lost_bits = rnd_g_bit || rnd_r_bit || rnd_s_bit;
		case (fpcr_rnd_mode_q)
			RND_NEAR: rnd_inc_bit = rnd_g_bit && (rnd_r_bit || rnd_s_bit || rnd_lsb_bit);
			RND_ZERO: rnd_inc_bit = 1'b0;
			RND_MINF: rnd_inc_bit = sign_a && rnd_lost_bits;
			RND_PINF: rnd_inc_bit = (!sign_a) && rnd_lost_bits;
		endcase

		rnd_int_g    = rnd_grs_q[2];
		rnd_int_r    = rnd_grs_q[1];
		rnd_int_s    = rnd_grs_q[0];
		rnd_int_lost = rnd_int_g || rnd_int_r || rnd_int_s;
		begin
			logic rnd_int_grs_nz_w, rnd_int_dir_w;
			rnd_int_grs_nz_w  = rnd_int_r || rnd_int_s;
			rnd_int_dir_w     = (fpcr_rnd_mode_q == RND_MINF) ? (sign_a && rnd_int_lost)
			                  : ((fpcr_rnd_mode_q == RND_PINF) ? ((!sign_a) && rnd_int_lost) : 1'b0);
			rnd_int_inc       = (fpcr_rnd_mode_q == RND_NEAR) ? (rnd_int_g && (rnd_int_grs_nz_w || w10_q)) : rnd_int_dir_w;
			round_int_inc_eff = urom_word.imm12[0] ? 1'b0 : ((fpcr_rnd_mode_q == RND_NEAR) ? (rnd_int_g && (rnd_int_grs_nz_w || a0_q)) : rnd_int_dir_w);
		end
	end

	alu_b_sel_e alu_b_sel;
	logic       alu_sub_comb, alu_cin_comb;

	always_comb begin
		logic sigma_p;
		sigma_p      = cordic_mode_q[0] ? c75_q : !z75_q;
		alu_b_sel    = urom_ctrl.s0.alu_b_sel;
		alu_sub_comb = urom_ctrl.s0.alu_sub;
		alu_cin_comb = 1'b0;

		case (urom_ctrl.alu_dyn_mode)
			3'd1: begin alu_sub_comb = aux_flag_q; alu_cin_comb = aux_flag_q && sticky_q; end
			3'd2: alu_sub_comb = r75_q[reg_p_sel];
			3'd4: alu_b_sel = b0_q ? ALUB_REG_Q : ALUB_CONST;
			3'd5: alu_sub_comb = cordic_mode_q[1] ? !sigma_p : sigma_p;
			3'd6: alu_sub_comb = !cordic_sigma_q;
			3'd7: alu_sub_comb = cordic_sigma_q;
			default: begin
				if (urom_ctrl.is_ph_m3_s1) begin
					alu_sub_comb = rem_hi_q;
					alu_cin_comb = rem_hi_q && sticky_q;
				end
			end
		endcase
	end

	assign alu_a_sel_setup_w = step2_rnd_int_q ? ALUA_ZERO : urom_ctrl.s0.alu_a_sel;
	assign write_t_w         = urom_ctrl.is_write_t0 || urom_ctrl.is_write_t1;
	assign write_t1_w        = urom_ctrl.is_write_t1;

	logic [87:0] alu_a88_w, alu_b88_w, alu_sum88_w;
	logic [88:0] alu_sum89_w;

	wire [85:0] cordic_c_sh86_w = (cordic_idx_q >= 7'd86)
	                            ? {86{reg_man_q[2][85]}}
	                            : 86'($signed(reg_man_q[2]) >>> cordic_idx_q);
	wire [85:0] cordic_b_op86_w = cordic_ph_q ? reg_man_q[1] : cordic_c_sh86_w;

	always_comb begin
		logic        alu_const_bit50_w, alu_const_bit19_w;
		logic [12:0] alu_const_lo13_w;
		logic signed [17:0] e18_s;
		logic [87:0] b_eff88_w, a_op88_w, b_op88_w;
		logic        cin0_w;

		alu_const_bit50_w = (alu_const_sel_q == ALUC_RND_INC) && !rnd_bcd_active && ex_rnd_inc_sgl_q;
		alu_const_bit19_w = (alu_const_sel_q == ALUC_BIT19);
		case (alu_const_sel_q)
			ALUC_ONE:     alu_const_lo13_w = 13'd1;
			ALUC_80:      alu_const_lo13_w = 13'h0080;
			ALUC_BCD_DIG: alu_const_lo13_w = {9'd0, reg_man_q[4][85:82]};
			ALUC_RND_INC: alu_const_lo13_w = rnd_bcd_active ? 13'd1 : {1'b0, ex_rnd_inc_dbl_q, 10'd0, ex_rnd_inc_ext_q};
			default:      alu_const_lo13_w = {12'd0, (rnd_int_active && !urom_ctrl.is_step0 && !urom_ctrl.is_step2 && rnd_int_inc)};
		endcase

		case (alu_a_sel_q)
			ALUA_ZERO:       alu_a88_w = 88'd0;
			ALUA_REG_P_SHL:  alu_a88_w = {2'b00, reg_p88_w[83:10], 12'd0};
			ALUA_SQRT_SHL:   alu_a88_w = {2'b00, reg_p88_w[83:10], b_hi2_q, 10'd0};
			ALUA_REG_P_SHL1: alu_a88_w = {2'b00, reg_p88_w[84:10], 11'd0};
			ALUA_RND_M:      alu_a88_w = {12'd0, rnd_lost_bits, 1'b0, reg_p88_w[85:22], 10'd0};
			ALUA_HI57:       alu_a88_w = {2'b00, reg_p88_w[85:29], 29'd0};
			ALUA_HI57_B2:    alu_a88_w = {2'b00, reg_p88_w[85:29], 16'd0, w_b2_b1_q, 11'd0};
			ALUA_LO32,
			ALUA_MULLO32:    alu_a88_w = {46'd0, reg_p88_w[41:10], 10'd0};
			default:         alu_a88_w = reg_p88_w;
		endcase

		e18_s = {exp_a[16], exp_a};
		case (alu_b_sel_q)
			ALUB_REG_Q:      alu_b88_w = reg_q88_w;
			ALUB_MULLO32:    alu_b88_w = {46'd0, reg_q88_w[41:10], 10'd0};
			ALUB_RDATA_B:    alu_b88_w = rdata_88_w;
			ALUB_SQRT_C:     alu_b88_w = {2'b00, reg_q88_w[83:10], 2'b01, 10'd0};
			ALUB_PH_PI2_S0:  alu_b88_w = !a75_q ? 88'd0 : {46'd0, reg_q88_w[22:10], z_hi19_q, 10'd0};
			ALUB_PH_PI2_S1:  alu_b88_w = !a75_q ? 88'd0 : {3'b000, ph_aux_q[11:0], reg_q88_w[85:23], 10'd0};
			ALUB_BCD_EST:    alu_b88_w = {46'd0, {10{e18_s[17]}}, e18_s, 14'd0};
			ALUB_CONST: begin
				if (step2_rnd_int_q)
					alu_b88_w = {40'd0, reg_q88_w[41:10], 16'd0};
				else
					alu_b88_w = {37'd0, alu_const_bit50_w, 20'd0, alu_const_bit19_w, 6'd0, alu_const_lo13_w, 10'd0};
			end
			default:         alu_b88_w = 88'd0;
		endcase

		b_eff88_w = alu_sub_q ? ~{2'b00, alu_b88_w[85:0]} : {2'b00, alu_b88_w[85:0]};
		cin0_w    = step2_rnd_int_q ? sign_a : (alu_sub_q ? !alu_cin_q : alu_cin_q);
		if (cordic_fast_q) begin
			cin0_w   = cordic_ph_q ? !cordic_sigma_q : (cordic_mode_q[1] ? !cordic_sigma_q : cordic_sigma_q);
			a_op88_w = cordic_ph_q ? {2'b00, reg_man_q[2]} : {2'b00, reg_man_q[0]};
			b_op88_w = cin0_w ? ~{2'b00, cordic_b_op86_w} : {2'b00, cordic_b_op86_w};
		end else if ((alu_b_sel_q == ALUB_PH_PI2_S1) && sticky_q) begin
			a_op88_w = {2'b00, alu_a88_w[85:10], 2'b11, alu_a88_w[7:0]};
			b_op88_w = {b_eff88_w[87:10], 2'b01, b_eff88_w[7:0]};
		end else begin
			a_op88_w = {2'b00, alu_a88_w[85:0]};
			b_op88_w = b_eff88_w;
		end
		alu_sum89_w = {1'b0, a_op88_w} + {1'b0, b_op88_w} + {88'd0, cin0_w};
		alu_sum88_w = {2'b00, alu_sum89_w[85:0]};
	end

	// 3-DSP (27x27) pipelined 26x78 hardware multiplier & 86-bit CORDIC Z adder
	wire  [1:0] mul_limb_sel_w = mul_fast_q ? mul_step_q : 2'd0;
	wire [25:0] mul_a0_w       = reg_man_q[0][35:10];
	wire [25:0] mul_a1_w       = reg_man_q[0][61:36];
	wire [25:0] mul_a2_w       = {2'b00, reg_man_q[0][85:62]};
	wire [25:0] mul_b_limb_w   = (mul_limb_sel_w == 2'd0) ? reg_man_q[1][35:10]
	                           : ((mul_limb_sel_w == 2'd1) ? reg_man_q[1][61:36] : {2'b00, reg_man_q[1][85:62]});
	logic [51:0] mul_p0_q, mul_p1_q, mul_p2_q;
`ifdef VERILATOR
	initial begin
		mul_p0_q = 52'd0; mul_p1_q = 52'd0; mul_p2_q = 52'd0;
	end
`endif
	always @(posedge clk) begin
		if ((setup_step_w && mul_fast_cand_w) || (exec_step_w && mul_fast_q)) begin
			mul_p0_q <= mul_a0_w * mul_b_limb_w;
			mul_p1_q <= mul_a1_w * mul_b_limb_w;
			mul_p2_q <= mul_a2_w * mul_b_limb_w;
		end
	end
	wire [103:0] mul_row104_w = {mul_p2_q, mul_p0_q} + {26'd0, mul_p1_q, 26'd0};
	wire [103:0] mul_sum104_w = {26'd0, mul_acc104_q[103:26]} + mul_row104_w;

	wire [85:0] cordic_theta86_w = (cordic_idx_q > 7'd25) ? cordic_cz88_w[85:0] : {apu_rdata_b[79:0], 6'd0};
	wire [85:0] cordic_z_next86_w= reg_man_q[3] + (cordic_sigma_q ? ~cordic_theta86_w : cordic_theta86_w) + {85'd0, cordic_sigma_q};

	wire alu_ge      = alu_sum89_w[88];
	wire alu_bit86   = alu_sum89_w[86];
	wire alu_zero_76 = (alu_sum89_w[85:10] == 76'd0);
	wire alu_b10_w   = alu_sum88_w[10];
	wire alu_bit32_w = alu_sum88_w[42];

	// Dedicated 1-bit/80MHz-edge DIV & SQRT stepper (1 standalone 77-bit subtractor, 2 bits per 40 MHz cycle)
	wire        ds80_run_w    = busy_q && !abort && !snap_freeze && (ds80_cnt_q != 7'd0);
	wire [75:0] ds80_a76_w    = ds80_is_sqrt_q ? {ds80_w_q[73:0], ds80_b_q[75:74]} : ds80_w_q;
	wire [75:0] ds80_b76_w    = ds80_is_sqrt_q ? {ds80_c_q[73:0], 2'b01}           : ds80_b_q;
	wire [76:0] ds80_sub77_w  = {1'b0, ds80_a76_w} - {1'b0, ds80_b76_w};
	wire        ds80_ge_w     = !ds80_sub77_w[76];

	// Fast 1-bit/80MHz-edge FMOD/FREM Stepper (1 subtractor, 2 bits per 40 MHz cycle)
	wire        clk40_ph1_w   = (clk40_tog_q != clk80_tog_q);
	wire        fmod_run_80_w = busy_q && !abort && !snap_freeze && (state_q == APU_EXEC) && fmod_fast_q && !fmod_done_q;
	wire        fmod_a64_nz_w = (fmod_a_q != 64'd0);
	wire        fmod_a_nz_w   = fmod_a76_q || fmod_a64_nz_w;
	/* verilator lint_off UNUSEDSIGNAL */
	wire [64:0] fmod_d1_w     = {fmod_a76_q, fmod_a_q} - {1'b0, fmod_b_q};
	wire        fmod_ge1_w    = !fmod_d1_w[64];
	wire [63:0] fmod_r1_sub_w = fmod_ge1_w ? fmod_d1_w[63:0] : fmod_a_q;
	/* verilator lint_on UNUSEDSIGNAL */

	// -----------------------------------------------------------------------
	// Shared IEEE-754 Rounder & Integer/BCD Pack Outputs
	// -----------------------------------------------------------------------
	logic        rnd_res_sign;
	logic [14:0] rnd_res_exp15;
	logic        rnd_m_zero_w;
	logic  [3:0] rnd_res_cc;
	logic  [7:0] rnd_res_exc;
	logic  [7:0] rnd_mem_int_exc;
	wire         eb_add_ext_w = !rnd_do_mem_fp || ((cmd_fmt_q != FMT_SINGLE) && (cmd_fmt_q != FMT_DOUBLE));
	wire         eb_add_dbl_w = !rnd_do_mem_fp || (cmd_fmt_q != FMT_SINGLE);

	logic        rnd_mask_sgl_w, rnd_mask_dbl_w, rnd_e_ovfl_w, rnd_qnan_msb_or_w;
	logic        rnd_use_ext64_w, rnd_m_res_zero_w;
	logic        rnd_m_hi_msb_w;
	logic [10:0] rnd_fp_exp11_w;
	always_comb begin
		logic round_to_inf_ovfl, e_ovfl_w;
		logic mask_sgl_w, mask_dbl_w;

		rnd_res_sign      = sign_a;
		rnd_res_cls       = cls_a;
		rnd_res_exc       = res_exc;
		rnd_need_renorm   = 1'b0;
		round_to_inf_ovfl = 1'b0;
		mask_sgl_w        = !rnd_bcd_active && (rnd_eff_prec == PREC_SGL);
		mask_dbl_w        = !rnd_bcd_active && (rnd_eff_prec == PREC_DBL);
		rnd_mask_sgl_w    = mask_sgl_w;
		rnd_mask_dbl_w    = mask_dbl_w;

		e_ovfl_w          = rnd_ovfl_chk_w;
		rnd_e_ovfl_w      = e_ovfl_w;

		rnd_qnan_msb_or_w = (cls_a == CLS_QNAN) || ((cls_a == CLS_SNAN) && !(rnd_do_mem_fp && (cmd_fmt_q == FMT_EXT)));
		rnd_m_zero_w      = !(w_nz_hi24_w || (!mask_sgl_w && (w_nz_mid29_w || (!mask_dbl_w && w_nz_lo11_q))));

		if (a_is_nan_w) begin
			rnd_res_cls   = CLS_QNAN;
			if (cls_a == CLS_SNAN) rnd_res_exc[EXC_SNAN] = 1'b1;
		end else if (cls_a == CLS_INF || cls_a == CLS_ZERO) begin
			rnd_res_cls   = cls_a;
		end else if (urom_ctrl.is_step5 || (!rnd_fp_active && !rnd_bcd_active)) begin
			rnd_res_cls   = CLS_NORM;
		end else begin
			if (w_hi2_q[1])
				rnd_res_exc[rnd_bcd_active ? EXC_INEX1 : EXC_INEX2] = 1'b1;

			if (e_ovfl_w) begin
				// §6.1.7: INEX2 is for a mantissa with too many bits only; AEXC(INEX) takes OVFL
				rnd_res_exc[EXC_OVFL] = 1'b1;
				if (transc_ovfl_w) rnd_res_exc[EXC_INEX2] = 1'b1;    // an exponential's result is never exact
				case (fpcr_rnd_mode_q)
					RND_NEAR: round_to_inf_ovfl = 1'b1;
					RND_ZERO: round_to_inf_ovfl = 1'b0;
					RND_MINF: round_to_inf_ovfl = sign_a;
					RND_PINF: round_to_inf_ovfl = !sign_a;
				endcase
				rnd_res_cls = round_to_inf_ovfl ? CLS_INF : CLS_NORM;
			end else if (rnd_m_zero_w) begin
				rnd_res_cls = CLS_ZERO;
				if (rnd_tiny_q) begin
					rnd_res_exc[EXC_UNFL] = 1'b1;
					if (rnd_bcd_active) rnd_res_exc[EXC_INEX1] = 1'b1;
				end
			end else if (rnd_tiny_q) begin
				rnd_res_exc[EXC_UNFL] = 1'b1;
				if ((rnd_bcd_active || (rnd_do_fp && (rnd_eff_prec != PREC_EXT) && !rnd_sgl_exp_ext)) && !w63_q)
					rnd_need_renorm = 1'b1;
			end
		end

		rnd_use_ext64_w  = a_is_nan_w ||
		                   ((cls_a == CLS_NORM) && (urom_ctrl.is_step5 || (!rnd_fp_active && !rnd_bcd_active))) ||
		                   ((cls_a == CLS_INF || cls_a == CLS_ZERO) && rnd_do_mem_fp && (cmd_fmt_q == FMT_EXT));
		rnd_m_res_zero_w = !rnd_use_ext64_w && (rnd_res_cls != CLS_NORM);

		if (rnd_use_ext64_w)
			rnd_m_hi_msb_w = r75_q[0];
		else if (rnd_res_cls != CLS_NORM)
			rnd_m_hi_msb_w = 1'b0;
		else if (e_ovfl_w)
			rnd_m_hi_msb_w = 1'b1;
		else
			rnd_m_hi_msb_w = w63_q;

		case (rnd_res_cls)
			CLS_ZERO: rnd_res_cc = {rnd_res_sign, 1'b1, 1'b0, 1'b0};
			CLS_INF:  rnd_res_cc = {rnd_res_sign, 1'b0, 1'b1, 1'b0};
			CLS_QNAN,
			CLS_SNAN: rnd_res_cc = {rnd_res_sign, 1'b0, 1'b0, 1'b1};
			default:  rnd_res_cc = {rnd_res_sign, 1'b0, 1'b0, 1'b0};
		endcase
	end

	always_comb begin
		logic [14:0] e_biased_w, e_ovfl_biased_w;
		e_ovfl_biased_w = rnd_ext_prec_w ? 15'h7FFE
		                : (rnd_do_mem_fp
		                   ? ((rnd_eff_prec == PREC_DBL) ? 15'd2046 : 15'd254)
		                   : ((rnd_eff_prec == PREC_DBL) ? 15'h43FE : 15'h407E));
		e_biased_w      = (rnd_e_ovfl_w && urom_ctrl.is_step2) ? e_ovfl_biased_w : exp_alu18_w[14:0];
		rnd_res_exp15   = (rnd_res_cls == CLS_ZERO) ? 15'd0
		                : ((rnd_res_cls == CLS_NORM) ? e_biased_w : 15'h7FFF);
		rnd_fp_exp11_w  = ((rnd_res_cls == CLS_NORM) && !rnd_m_hi_msb_w) ? 11'd0 : rnd_res_exp15[10:0];
	end
	assign sgl_dbl_cap_w = substep_advance_w && !fmod_fast_q && rnd_do_mem_fp &&
	                       ((cmd_fmt_q == FMT_SINGLE) || (cmd_fmt_q == FMT_DOUBLE)) &&
	                       ((urom_ctrl.is_step0 && (cls_a != CLS_NORM)) || urom_ctrl.is_step2);

	// Shared exp_a < 0 single-cycle rounder
	wire neg_exp_g_w      = exp_a_eq_m1_w ? a75_q : 1'b0;
	wire neg_exp_r_w      = exp_a_eq_m1_w ? a74_q : (exp_a_eq_m2_w ? a75_q : 1'b0);
	wire neg_exp_s_base_w = exp_a_lt_m2_w || (exp_a_eq_m1_w && manta_nz_lo74_w) || (exp_a_eq_m2_w && manta_nz_lo75_w);
	wire neg_exp_s_eff_w  = neg_exp_s_base_w || (urom_ctrl.is_rnd_int_fp && sticky_q);
	wire neg_exp_sgn_w    = urom_ctrl.is_bcd_pack_rnd ? bcd_sign_q : sign_a;
	wire [1:0] neg_exp_rmode_w = urom_ctrl.is_ov27_rnd0 ? RND_ZERO : fpcr_rnd_mode_q;
	logic neg_exp_inc_w;
	always_comb begin
		case (neg_exp_rmode_w)
			RND_NEAR: neg_exp_inc_w = neg_exp_g_w && (neg_exp_r_w || neg_exp_s_eff_w);
			RND_ZERO: neg_exp_inc_w = 1'b0;
			RND_MINF: neg_exp_inc_w = neg_exp_sgn_w;
			RND_PINF: neg_exp_inc_w = !neg_exp_sgn_w;
		endcase
	end

	// Combinational integer overflow detection on W[42:10] for step2_rnd_int_q
	logic int_ovf_comb_w;
	always_comb begin
		logic [31:0] u32;
		logic        w42;
		u32 = reg_q88_w[41:10];
		w42 = reg_q88_w[42];
		case (cmd_fmt_q)
			FMT_BYTE: int_ovf_comb_w = w42 || (u32[31:8]  != 24'd0) || (u32[7]  && (!sign_a || (u32[6:0]  != 7'd0)));
			FMT_WORD: int_ovf_comb_w = w42 || (u32[31:16] != 16'd0) || (u32[15] && (!sign_a || (u32[14:0] != 15'd0)));
			default:  int_ovf_comb_w = w42 || (u32[31] && (!sign_a || (u32[30:0] != 31'd0)));
		endcase
	end

	// Integer Conversion (.B/.W/.L) for FMOVE.<B/W/L> FPn, <ea>
	logic rnd_int_operr_w, rnd_int_lost_w;
	always_comb begin
		logic eff_int_ovf;
		eff_int_ovf     = step2_rnd_int_q ? int_ovf_comb_w : int_ovf_q;
		rnd_int_operr_w = urom_ctrl.is_step2
		                ? eff_int_ovf
		                : (cls_a == CLS_SNAN || cls_a == CLS_QNAN || cls_a == CLS_INF || exp_a_gt_31_w);
		rnd_int_lost_w  = urom_ctrl.is_step2
		                ? (!eff_int_ovf && rnd_int_lost)
		                : (!rnd_int_operr_w && (cls_a != CLS_ZERO) && exp_a_neg_w);
	end

	always_comb begin
		rnd_mem_int_exc = res_exc;
		if (cls_a == CLS_SNAN) rnd_mem_int_exc[EXC_SNAN] = 1'b1;
		if (rnd_int_operr_w) begin
			if (cls_a != CLS_SNAN) rnd_mem_int_exc[EXC_OPERR] = 1'b1;
		end else if (rnd_int_lost_w) begin
			rnd_mem_int_exc[EXC_INEX2] = 1'b1;
		end
	end

	// -----------------------------------------------------------------------
	// Parallel 17-Nibble BCD Double-Dabble & Pow10 Helpers
	// -----------------------------------------------------------------------
	logic signed [16:0] bcd_nd_s_w;
	(* ramstyle = "M10K" *) reg [11:0] pow10_lo_arr [0:31];
	logic [11:0] pow10_lo_w;
	initial begin
		for (int k = 0; k < 32; k++) pow10_lo_arr[k] = 12'h000;
		pow10_lo_arr[5'h05] = 12'hF02;
		pow10_lo_arr[5'h06] = 12'h3CC;
		pow10_lo_arr[5'h07] = 12'hC67;
		pow10_lo_arr[5'h08] = 12'hDDC;
		pow10_lo_arr[5'h09] = 12'hCC6;
		pow10_lo_arr[5'h0A] = 12'h651;
		pow10_lo_arr[5'h0B] = 12'hA75;
		pow10_lo_arr[5'h0C] = 12'hC95;
		pow10_lo_arr[5'h10] = 12'hCCD;
		pow10_lo_arr[5'h11] = 12'h3D7;
		pow10_lo_arr[5'h12] = 12'hD3C;
		pow10_lo_arr[5'h13] = 12'hFDC;
		pow10_lo_arr[5'h14] = 12'h4C3;
		pow10_lo_arr[5'h15] = 12'h67E;
		pow10_lo_arr[5'h16] = 12'h3F2;
		pow10_lo_arr[5'h17] = 12'hAC8;
		pow10_lo_arr[5'h18] = 12'hFA9;
		pow10_lo_arr[5'h19] = 12'h713;
		pow10_lo_arr[5'h1A] = 12'h87A;
		pow10_lo_arr[5'h1B] = 12'h492;
		pow10_lo_arr[5'h1C] = 12'h2DE;
	end
	always @(posedge clk) pow10_lo_w <= pow10_lo_arr[{pow10_neg_q, pow10_idx_q[3:0]}];

	logic  [3:0] bcd_d16_w;
	logic        bcd_ival_in_range_w, bcd_pack_operr_w, bcd_lost_d_w, bcd_inc_d_w;
	logic [87:0] bcd_dd_step88_w;

	wire         bcd_nd_lt1_w   = bcd_nd_s_w[16] || (bcd_nd_s_w[15:0] == 16'd0);
	wire         bcd_nd_le17_w  = bcd_nd_s_w[16] || ((bcd_nd_s_w[15:5] == 11'd0) && (!bcd_nd_s_w[4] || (bcd_nd_s_w[3:1] == 3'd0)));
	wire         bcd_nd_gt17_w  = !bcd_nd_le17_w;
	assign bcd_d16_w   = cmd_mem_hi32_q[3:0];
	assign bcd_nd_s_w  = exp_alu18_w[16:0];

	wire bcd_unp_nan_w   = (cmd_mem_hi32_q[29:28] == 2'b11) && (cmd_mem_hi32_q[27:16] == 12'hFFF);
	wire bcd_unp_zero_w  = (bcd_d16_w == 4'd0) && !cmd_w1_nz_q && !cmd_w2_nz_q;
	wire bcd_unp_spec_w  = bcd_unp_nan_w || bcd_unp_zero_w;
	wire bcd_pack_spec_w = (a_is_nan_w || (cmd_k_factor_q > 7'sd17) || cls_a == CLS_INF || cls_a == CLS_ZERO);

	logic [67:0] dd_adj68_w;
	always_comb begin
		logic  [3:0] nib;

		if (exp_b_neg_w) begin
			fscale_sc_u17_w = 17'd0;
		end else if (exp_b_ge_16_w) begin
			fscale_sc_u17_w = sign_b ? 17'd65536 : 17'd65535;
		end else begin
			fscale_sc_u17_w = {1'b0, exp_mlab_rdata[15:0]};
		end

		bcd_pack_operr_w    = (cmd_k_factor_q <= 7'sd0) && exp_a_ge_57_w;
		bcd_ival_in_range_w = exp_a_in_0_56_w;
		if (exp_a_neg_w) begin
			bcd_lost_d_w = 1'b1;
			bcd_inc_d_w  = neg_exp_inc_w;
		end else if (exp_a_ge_57_w) begin
			bcd_lost_d_w = 1'b0;
			bcd_inc_d_w  = 1'b0;
		end else begin
			bcd_lost_d_w = sh_bcd_lo_w[2] || sh_bcd_lo_w[1] || sh_sticky || sh_bcd_lo_w[0];
			case (fpcr_rnd_mode_q)
				RND_NEAR: bcd_inc_d_w = sh_bcd_lo_w[2] && (sh_bcd_lo_w[1] || sh_sticky || sh_bcd_lo_w[0] || sh_bcd_lo_w[3]);
				RND_ZERO: bcd_inc_d_w = 1'b0;
				RND_MINF: bcd_inc_d_w = bcd_sign_q && bcd_lost_d_w;
				RND_PINF: bcd_inc_d_w = (!bcd_sign_q) && bcd_lost_d_w;
			endcase
		end

		for (int d = 0; d < 17; d++) begin
			nib = reg_p88_w[10 + d*4 +: 4];
			dd_adj68_w[d*4 +: 4] = (nib >= 4'd5) ? (nib + 4'd3) : nib;
		end
		bcd_dd_step88_w = {10'd0, dd_adj68_w[66:0], reg_q88_w[85], 10'd0};
	end

	// -----------------------------------------------------------------------
	// Comparators & Sequencer Condition Evaluation
	// -----------------------------------------------------------------------
	logic cmp_e_gt_w, cmp_e_eq_w, cmp_e_lt_w;
	wire  cmp_m_ge_w     = alu_ge;
	wire  cmp_m_eq_w     = alu_zero_76;
	wire  cmp_m_gt_w     = alu_ge && !alu_zero_76;
	wire  align_a_gt_b_w = cmp_e_gt_q || (cmp_e_eq_q && cmp_m_ge_w);
	wire  cmp_gt_w       = cmp_e_gt_q || (cmp_e_eq_q && cmp_m_gt_w);
	wire  cmp_eq_w       = cmp_e_eq_q && cmp_m_eq_w;

	always_comb begin
		if (urom_ctrl.s0.sh_diff_sel == 3'd1) begin
			cmp_e_gt_w = !exp_alu18_w[17];
			cmp_e_eq_w = (exp_alu18_w == -18'sd1);
			cmp_e_lt_w = !cmp_e_gt_w && !cmp_e_eq_w;
		end else begin
			cmp_e_gt_w = !exp_alu18_w[17] && (exp_alu18_w != 18'sd0);
			cmp_e_eq_w = (exp_alu18_w == 18'sd0);
			cmp_e_lt_w = exp_alu18_w[17];
		end
	end

	wire        rdata_m63_nz_w = (rdata_src80_w[62:0] != 63'd0);
	wire        ld_s_w         = rdata_src80_w[79];
	wire [14:0] ld_e15_w       = rdata_src80_w[78:64];
	wire        ld_m64_nz_w    = rdata_m63_nz_w || rdata_src80_w[63];
	wire        ld_m63_nz_w    = rdata_m63_nz_w;
	wire        ld_m62_w       = rdata_src80_w[62];

	wire bcd_pr_kpos_w = (cmd_k_factor_q > 7'sd0);
	wire bcd_pr_p17_w  = (pow10_idx_q == 5'd17);
	wire bcd_pr_le1_w  = (pow10_idx_q <= 5'd1);
	wire bcd_pr_ov_w   = w_b2_b1_q[1] || alu_ge;
	wire bcd_pr_done_w = bcd_pr_kpos_w ? !alu_ge
	                   : (bcd_pr_p17_w ? (bcd_pr_ov_w || !w_hi57_nz_w) : (alu_ge || bcd_pr_le1_w));

	logic cond_base_w, cond_met;
	always_comb begin
		case ({urom_ctrl.ext_rsv2[1], urom_word.cond_sel})
			7'd0:  cond_base_w = 1'b1;
			7'd1:  cond_base_w = (cls_a == CLS_NORM);
			7'd3:  cond_base_w = (ld_e15_w != 15'h7FFF) && ld_m64_nz_w;
			7'd4:  cond_base_w = cmp_uses_const_w;
			7'd5:  cond_base_w = !(cmd_fmt_q == FMT_PACKED || cmd_fmt_q == FMT_PACKDY);
			7'd6:  cond_base_w = !(cmd_fmt_q == FMT_PACKED || cmd_fmt_q == FMT_PACKDY) &&
			                     (mem_unpack_cls == CLS_NORM) &&
			                     !((cmd_fmt_q == FMT_SINGLE && cmd_mem_hi32_q[30:23] != 8'd0) ||
			                       (cmd_fmt_q == FMT_DOUBLE && cmd_mem_hi32_q[30:20] != 11'd0 && cmd_mem_hi32_q[30:20] != 11'h7FF) ||
			                       (cmd_fmt_q == FMT_EXT    && cmd_mem_w1_q[31]));
			7'd7:  cond_base_w = (!aux_flag_q && alu_bit86) || (aux_flag_q && sticky_q);
			7'd8:  cond_base_w = pow10_mask_q[0];
			7'd9:  cond_base_w = (cls_a == CLS_NORM) && (cls_b == CLS_NORM);
			7'd10: cond_base_w = c75_q;
			7'd11: cond_base_w = (cls_a == CLS_NORM) && !sign_a;
			7'd12: cond_base_w = (cw_n_q != 24'sd0);
			7'd13: cond_base_w = (cls_b == CLS_NORM) && (!exp_b_zero_q);
			7'd14: cond_base_w = (cls_a == CLS_NORM) && !manta_zero_w;
			7'd15: cond_base_w = in_frem_q && (cls_b == CLS_NORM);
			7'd16: cond_base_w = cmp_gt_w || (cmp_eq_w && q_acc_q[0]);
			7'd17: cond_base_w = manta_zero_w;
			7'd20: cond_base_w = (cls_a == CLS_NORM) && exp_a_in_0_62_w;
			7'd21: cond_base_w = (urom_word.imm12[1:0] == 2'd0) && (cls_a != CLS_ZERO) && !exp_a_neg_w;
			7'd24: cond_base_w = bcd_pack_spec_w;
			7'd25: cond_base_w = (cmd_k_factor_q > 7'sd0) && exp_a_in_0_56_w;
			7'd26: cond_base_w = (cmd_k_factor_q > 7'sd0) && alu_ge;
			7'd28: cond_base_w = (quad_q == 2'd1) || (quad_q == 2'd3);
			7'd29: cond_base_w = lzc_ge_76_w;
			7'd30: cond_base_w = (lzc_q >= 7'd86);
			7'd32: cond_base_w = pow10_neg_q || (pow10_idx_q >= 5'd5);
			7'd33: cond_base_w = (cls_a == CLS_SNAN);
			7'd34: cond_base_w = (cls_b == CLS_SNAN);
			7'd35: cond_base_w = (cls_a == CLS_QNAN);
			7'd37: cond_base_w = (cls_a == CLS_INF);
			7'd38: cond_base_w = (cls_b == CLS_INF);
			7'd39: cond_base_w = (sign_a != sign_b);
			7'd40: cond_base_w = exp_b_zero_q;
			7'd41: cond_base_w = (fpcr_rnd_mode_q == RND_MINF);
			7'd43: cond_base_w = a_is_nan_w || b_is_nan_w;
			7'd45: cond_base_w = (ld_e15_w == 15'h7FFF);
			7'd46: cond_base_w = (mem_unpack_cls != CLS_NORM);
			7'd47: cond_base_w = rem_hi_q;
			7'd48: cond_base_w = ph_aux_q[7];
			7'd49: cond_base_w = (ph_aux_q[9:8] == 2'd1);
			7'd50: cond_base_w = (ph_aux_q[9:8] == 2'd3);
			7'd51: cond_base_w = (ph_aux_q[9:8] == 2'd2);
			7'd52: cond_base_w = w72_q;
			7'd53: cond_base_w = bcd_unp_nan_w;
			7'd54: cond_base_w = bcd_unp_zero_w;
			7'd55: cond_base_w = (cls_a == CLS_ZERO) || exp_a_lt_m1_w;
			7'd56: cond_base_w = div_ge_q;
			7'd57: cond_base_w = (ph_aux_q[9:8] != 2'd0);
			7'd58: cond_base_w = (ph_aux_q[6:0] == 7'd0);
			7'd59: cond_base_w = aux_flag_q;
			7'd60: cond_base_w = (cls_b == CLS_NORM);
			7'd61: cond_base_w = sign_a;
			7'd62: cond_base_w = sign_b;
			7'd63: cond_base_w = (cls_a == CLS_ZERO);
			7'd64: cond_base_w = (cls_b == CLS_ZERO);
			7'd65: cond_base_w = (cmd_kind_q == FPU_CMD_MEM_OP) || (cmd_kind_q == FPU_CMD_FTST_MEM);
			7'd66: cond_base_w = (cmd_kind_q == FPU_CMD_REG_TO_MEM);
			7'd70: cond_base_w = (cls_a == CLS_NORM) && (!urom_ctrl.is_rnd_mem_fp || rnd_fp_active);
			7'd71: cond_base_w = align_a_gt_b_w;
			7'd72: cond_base_w = (cls_a != CLS_ZERO) && sign_a;
			7'd73: cond_base_w = !rnd_int_active || !((cls_a == CLS_NORM) && exp_a_in_0_31_w);
			7'd74: cond_base_w = exp_a_eq_m1_w;
			7'd75: cond_base_w = manta_nz_lo75_w;
			7'd79: cond_base_w = w_hi2_q[0];
			7'd80: cond_base_w = (cls_a == CLS_NORM) && rnd_need_renorm;
			7'd81: cond_base_w = sign_b && ((cmd_fmt_q == FMT_BYTE) || (cmd_fmt_q == FMT_WORD) || (cmd_fmt_q == FMT_LONG));
			7'd82: cond_base_w = (cmd_fmt_q == FMT_SINGLE) || (cmd_fmt_q == FMT_DOUBLE);
			7'd83: cond_base_w = (cmd_fmt_q == FMT_DOUBLE) && ((mem_unpack_cls == CLS_QNAN) || (mem_unpack_cls == CLS_SNAN));
			default: cond_base_w = 1'b0;
		endcase
		cond_met = urom_ctrl.ext_rsv2[0] ? !cond_base_w : cond_base_w;
	end

	logic [10:0] upc_next;
	wire  [10:0] upc_p1_w   = upc_q + 11'd1;
	wire  [10:0] disp_upc_w = (cmd_opmode_q == 7'h22) ? 11'h140
	                        : ((cmd_opmode_q == 7'h28) ? 11'h142 : {5'b00001, cmd_opmode_q[5:0]});
	wire         fast_jmp_5e5_w = (upc_q == 11'h5E2) || (upc_q == 11'h5E3) || (upc_q == 11'h5E4);
	wire         fast_00d_w     = (upc_q == 11'h00D) && !aux_flag_q;
	wire         fast_jmp_012_w = (upc_q == 11'h00F) && is_monadic_op_w;
	wire         fast_r2m_int_w = ((upc_q == 11'h605) || (upc_q == 11'h606) || (upc_q == 11'h607)) &&
	                              (cmd_kind_q == FPU_CMD_REG_TO_MEM) && rnd_fmt_int_w;
	wire         fast_jmp_174_w = ((upc_q == 11'h172) && (cls_a == CLS_NORM) && (cls_b == CLS_NORM)) || (upc_q == 11'h184);
	wire         fast_jmp_62d_w = (upc_q == 11'h157);
	wire         fast_ret_081_w = (upc_q == 11'h159) && (sp_q > 3'd0) && ((ret_tos_q == 11'h141) || (ret_tos_q == 11'h143));

	always_comb begin
		logic        upc_off_w;
		logic [10:0] upc_plus_off_w;
		logic  [1:0] upc_src_w;
		upc_off_w = 1'b0;
		upc_src_w = 2'd0;
		if (!busy_q) begin
			upc_src_w = 2'd3;
		end else if (snap_freeze) begin
			upc_src_w = 2'd0;
			upc_off_w = 1'b0;
		end else begin
			case (urom_word.seq_op)
				FSEQ_NEXT: begin upc_src_w = 2'd0; upc_off_w = !mul_zskip_w; end
				FSEQ_JMP,
				FSEQ_CALL: begin upc_src_w = 2'd1; end
				FSEQ_RET:  begin upc_src_w = (sp_q > 3'd0) ? 2'd2 : 2'd3; end
				FSEQ_BR_COND: begin
					case (urom_word.cond_sel)
						6'd22: begin
							if (bcd_pr_done_w) upc_src_w = 2'd1;
							else begin upc_src_w = 2'd0; upc_off_w = bcd_pr_kpos_w; end
						end
						default: if (cond_met) upc_src_w = 2'd1; else begin upc_src_w = 2'd0; upc_off_w = 1'b1; end
					endcase
				end
				FSEQ_LOOP:     if (loop_cnt_q != 7'd0) upc_src_w = 2'd1; else begin upc_src_w = 2'd0; upc_off_w = 1'b1; end
				FSEQ_DONE,
				FSEQ_DISPATCH: upc_src_w = 2'd3;
			endcase
		end
		upc_plus_off_w = upc_off_w ? upc_p1_w : upc_q;
		case (upc_src_w)
			2'd0:    upc_next = upc_plus_off_w;
			2'd1:    upc_next = urom_word.next_upc;
			2'd2:    upc_next = ret_tos_q;
			default: upc_next = !busy_q ? ((cmd_valid && !abort && !snap_freeze) ? 11'd1 : 11'd0)
			                  : ((urom_word.seq_op == FSEQ_DISPATCH) ? disp_upc_w : 11'd0);
		endcase
		if (busy_q && !snap_freeze) begin
			if (mul_fast_done_w)              upc_next = upc_q + 11'd2;
			else if (div_fast_done_w)         upc_next = upc_q + 11'd3;
			else if (sqrt_fast_done_w)        upc_next = upc_q + 11'd4;
			else if (cordic_fast_done_w)      upc_next = upc_q + 11'd6;
			else if (fast_jmp_5e5_w)          upc_next = 11'h5E5;
			else if (fast_00d_w)              upc_next = is_monadic_op_w ? 11'h012 : 11'h5F8;
			else if (fast_jmp_012_w)          upc_next = 11'h012;
			else if (fast_r2m_int_w)          upc_next = 11'h020;
			else if (fast_jmp_174_w)          upc_next = 11'h174;
			else if ((upc_q == 11'h155) && !cond_met) upc_next = 11'h628;
			else if (fast_jmp_62d_w)          upc_next = 11'h62D;
			else if (fast_ret_081_w)          upc_next = 11'h081;
		end
	end

	// Zero-ALU-dependency speculative MicroROM prefetch address (eliminates APU_FETCH on >98% of steps)
	logic        short_cond_base_w, short_cond_pred_w;
	logic [10:0] launch_upc_w, upc_pred_w;
	always_comb begin
		case ({urom_ctrl.ext_rsv2[1], urom_word.cond_sel})
			7'd0:    short_cond_base_w = 1'b1;
			7'd1:    short_cond_base_w = (cls_a == CLS_NORM);
			7'd3:    short_cond_base_w = (ld_e15_w != 15'h7FFF) && ld_m64_nz_w;
			7'd5:    short_cond_base_w = !(cmd_fmt_q == FMT_PACKED || cmd_fmt_q == FMT_PACKDY);
			7'd6:    short_cond_base_w = !(cmd_fmt_q == FMT_PACKED || cmd_fmt_q == FMT_PACKDY) &&
			                             (mem_unpack_cls == CLS_NORM) &&
			                             !((cmd_fmt_q == FMT_SINGLE && cmd_mem_hi32_q[30:23] != 8'd0) ||
			                               (cmd_fmt_q == FMT_DOUBLE && cmd_mem_hi32_q[30:20] != 11'd0 && cmd_mem_hi32_q[30:20] != 11'h7FF) ||
			                               (cmd_fmt_q == FMT_EXT    && cmd_mem_w1_q[31]));
			7'd9:    short_cond_base_w = (cls_a == CLS_NORM) && (cls_b == CLS_NORM);
			7'd11:   short_cond_base_w = (cls_a == CLS_NORM) && !sign_a;
			7'd33:   short_cond_base_w = (cls_a == CLS_SNAN);
			7'd34:   short_cond_base_w = (cls_b == CLS_SNAN);
			7'd35:   short_cond_base_w = (cls_a == CLS_QNAN);
			7'd37:   short_cond_base_w = (cls_a == CLS_INF);
			7'd38:   short_cond_base_w = (cls_b == CLS_INF);
			7'd39:   short_cond_base_w = (sign_a != sign_b);
			7'd43:   short_cond_base_w = a_is_nan_w || b_is_nan_w;
			7'd46:   short_cond_base_w = (mem_unpack_cls != CLS_NORM);
			7'd59:   short_cond_base_w = aux_flag_q;
			7'd60:   short_cond_base_w = (cls_b == CLS_NORM);
			7'd61:   short_cond_base_w = sign_a;
			7'd62:   short_cond_base_w = sign_b;
			7'd63:   short_cond_base_w = (cls_a == CLS_ZERO);
			7'd64:   short_cond_base_w = (cls_b == CLS_ZERO);
			7'd65:   short_cond_base_w = (cmd_kind_q == FPU_CMD_MEM_OP) || (cmd_kind_q == FPU_CMD_FTST_MEM);
			7'd66:   short_cond_base_w = (cmd_kind_q == FPU_CMD_REG_TO_MEM);
			7'd81:   short_cond_base_w = sign_b && ((cmd_fmt_q == FMT_BYTE) || (cmd_fmt_q == FMT_WORD) || (cmd_fmt_q == FMT_LONG));
			7'd82:   short_cond_base_w = (cmd_fmt_q == FMT_SINGLE) || (cmd_fmt_q == FMT_DOUBLE);
			default: short_cond_base_w = 1'b0;
		endcase
		short_cond_pred_w = urom_ctrl.ext_rsv2[0] ? !short_cond_base_w : short_cond_base_w;

		case (cmd_kind)
			FPU_CMD_REG_OP:     launch_upc_w = (is_monadic_launch_w || fast_fmove_rr_launch_w) ? 11'h5E5 : 11'h5DD;
			FPU_CMD_FMOVECR:    launch_upc_w = 11'h009;
			FPU_CMD_MEM_OP,
			FPU_CMD_FTST_MEM:   launch_upc_w = ((cmd_fmt == FMT_PACKED) || (cmd_fmt == FMT_PACKDY)) ? 11'h5F7 : 11'h5ED;
			FPU_CMD_REG_TO_MEM: launch_upc_w = 11'h600;
			default:            launch_upc_w = 11'd1;
		endcase

		if (mul_fast_done_w)         upc_pred_w = upc_q + 11'd2;
		else if (div_fast_done_w)    upc_pred_w = upc_q + 11'd3;
		else if (sqrt_fast_done_w)   upc_pred_w = upc_q + 11'd4;
		else if (cordic_fast_done_w) upc_pred_w = upc_q + 11'd6;
		else if (fast_jmp_5e5_w)     upc_pred_w = 11'h5E5;
		else if (fast_00d_w)         upc_pred_w = is_monadic_op_w ? 11'h012 : 11'h5F8;
		else if (fast_jmp_012_w)     upc_pred_w = 11'h012;
		else if (fast_r2m_int_w)     upc_pred_w = 11'h020;
		else if (fast_jmp_174_w)     upc_pred_w = 11'h174;
		else if (upc_q == 11'h155)   upc_pred_w = 11'h157;
		else if (fast_jmp_62d_w)     upc_pred_w = 11'h62D;
		else if (fast_ret_081_w)     upc_pred_w = 11'h081;
		else begin
			case (urom_word.seq_op)
				FSEQ_JMP,
				FSEQ_CALL:     upc_pred_w = urom_word.next_upc;
				FSEQ_RET:      upc_pred_w = (sp_q > 3'd0) ? ret_tos_q : 11'd0;
				FSEQ_LOOP:     upc_pred_w = (loop_cnt_q != 7'd0) ? urom_word.next_upc : upc_p1_w;
				FSEQ_BR_COND:  upc_pred_w = ((urom_ctrl.is_short_op || ({urom_ctrl.ext_rsv2[1], urom_word.cond_sel} == 7'd6)) && short_cond_pred_w) ? urom_word.next_upc : upc_p1_w;
				FSEQ_DISPATCH: upc_pred_w = disp_upc_w;
				default:       upc_pred_w = upc_p1_w;
			endcase
		end
	end

	assign urom_addr = cmd_launch_w ? launch_upc_w : (urom_adv_pred_w ? upc_pred_w : upc_q);

	// Single-cycle 80-bit M10K Write Port Drive (direct FPn/FPc when fpcr_exc_en_zero, else T0/T1)
	wire [7:0] dst_fp_or_t0_w = fpcr_exc_en_zero ? {5'd0, cmd_dst_fp_q} : 8'd8;
	wire [7:0] cos_fp_or_t1_w = fpcr_exc_en_zero ? {5'd0, cmd_cos_fp_q} : 8'd9;
	always_comb begin
		apu_we3      = 3'b000;
		apu_waddr    = dst_fp_or_t0_w;
		apu_wdata80  = {res_mem_w0_q[15:0], res_mem_w1_q, res_mem_w2_q};
		apu_w_copy_a = 1'b0;
		if (!abort && !snap_freeze) begin
			if (fast_fmovecr_done_w) begin
				apu_we3      = 3'b111;
				apu_waddr    = dst_fp_or_t0_w;
				apu_w_copy_a = 1'b1;
			end else if (fast_rr_done_w) begin
				apu_we3   = 3'b111;
				apu_waddr = dst_fp_or_t0_w;
			end else if (exec_step_w && !fast_loop_q && write_t_w) begin
				apu_we3   = 3'b111;
				apu_waddr = write_t1_w ? cos_fp_or_t1_w : dst_fp_or_t0_w;
			end
		end
	end

	assign apu_can_snap = !busy_q ||
	                      (snap_armed_q && ((state_q == APU_FETCH) || (state_q == APU_SETUP)) && !t_written_q && !fast_imm_op_q) ||
	                      (fmod_fast_q && exec_step_w && (fmod_diff_40_q >= 17'sd4) && (fmod_a76_q || !fmod_a_zero_q));

	// -----------------------------------------------------------------------
	// $1FD4 Snapshot Read Mux (39 words -> snap_rdata_q)
	// -----------------------------------------------------------------------
	wire  [3:0] snap_base4_w       = {1'b0, snap_idx[1:0], 1'b0} + {2'b00, snap_idx[1:0]};
	wire  [3:0] snap_byte_cidx_w   = snap_base4_w + {2'b00, snap_sub};
	wire  [3:0] snap_rd_cidx_w     = snap_base4_w + {2'b00, (snap_sub - 2'd1)};
	wire        fmod_wb_snap_hit_w = (snap_idx[4:2] == 3'd0) && urom_ctrl.is_fmod_fast;
	wire [87:0] fmod_snap88_w      = {2'b00, fmod_a_q, 22'd0};
	wire [87:0] snap_src88_w       = fmod_wb_snap_hit_w ? fmod_snap88_w : {2'b00, reg_man_q[snap_idx[4:2]]};
	wire  [7:0] snap_cur_byte_w    = (snap_rd_cidx_w <= 4'd10) ? snap_src88_w[snap_rd_cidx_w*8 +: 8] : 8'd0;

	wire        snap_ring_rd_rot_w = !abort && snap_freeze && snap_rd_en && (snap_idx >= 6'd34) && (snap_sub == 2'd3);
	wire        snap_ring_wr_sh_w  = !abort && snap_freeze && snap_we    && (snap_idx >= 6'd34);
	wire        snap_ring_shift_w  = snap_ring_rd_rot_w || snap_ring_wr_sh_w;
	wire [31:0] snap_ring0_w       = {w_b2_b1_q, bcd_sign_q, bcd_ndig_q, cw_n_q};
	wire [31:0] snap_ring1_w       = {cordic_mode_q, exp_b, ph_aux_q};
	wire [31:0] snap_ring2_w       = {cordic_repeat_q, pow10_mask_q, apu_dst_mask, sp_q, loop_cnt_q};
	wire [31:0] snap_ring3_w       = {cordic_idx_q, pow10_idx_q, pow10_neg_q, lzc_q, cordic_sigma_q, upc_q};
	wire [31:0] snap_ring4_w       = {rnd_grs_q, orig_sign_a_q, orig_sign_b_q, rnd_tiny_q, rem_hi_q, q_acc_q, exp_a};
	wire [31:0] snap_ring4_next_w  = snap_ring3_w;
	wire [31:0] snap_ring3_next_w  = snap_ring2_w;
	wire [31:0] snap_ring2_next_w  = snap_ring1_w;
	wire [31:0] snap_ring1_next_w  = snap_ring0_w;
	wire [31:0] snap_ring0_next_w  = snap_ring_wr_sh_w ? snap_wdata : snap_ring4_w;

	logic [31:0] snap_rdata_q;
	logic  [7:0] snap_b01_next_w, snap_b2_next_w, snap_b3_next_w, snap_hi_b8_w;
	always_comb begin
		logic  [7:0] snap_hi8_w, snap_24_b8_w, snap_30_b8_w, snap_34_b8_w;
		logic  [6:0] snap_hi7_w;
		logic [10:0] snap_ret11_w;
		logic [14:0] snap_30_33_hi_w;
		logic [31:0] snap_ring_top_w, snap_io_w32;

		case (snap_idx[3:0])
			4'd8:    snap_io_w32 = cmd_mem_hi32_q;
			4'd9:    snap_io_w32 = cmd_mem_w1_q;
			4'd10:   snap_io_w32 = cmd_mem_w2_q;
			4'd11:   snap_io_w32 = res_mem_w0_q;
			4'd12:   snap_io_w32 = res_mem_w1_q;
			default: snap_io_w32 = res_mem_w2_q;
		endcase

		snap_hi8_w = 8'd0;
		if (!snap_idx[4] && !snap_idx[1]) begin
			case ({snap_idx[3:2], snap_idx[0]})
				3'd0: snap_hi8_w = res_exc;
				3'd1: snap_hi8_w = {4'd0, res_cc};
				3'd2: snap_hi8_w = {3'd0, res_aexc};
				3'd3: snap_hi8_w = {7'd0, mul_lo_lsb_q};
				3'd4: snap_hi8_w = res_quot;
				default: ;
			endcase
		end
		snap_ret11_w = (snap_idx[4:2] == 3'd0) ? ret_tos_q : ret_ram_q;
		case (snap_idx)
			6'd3:    snap_hi7_w = {5'd0, res_cc_we, res_quot_we};
			6'd11:   snap_hi7_w = {6'd0, res_mem_valid_q};
			default: snap_hi7_w = 7'd0;
		endcase

		snap_b01_next_w = (snap_sub[1] && (snap_idx[1:0] == 2'd3)) ? {snap_ret11_w[1:0], snap_cur_byte_w[5:0]} : snap_cur_byte_w;
		snap_b2_next_w  = (snap_idx[1:0] == 2'd3) ? snap_ret11_w[9:2] : snap_cur_byte_w;
		snap_b3_next_w  = (snap_idx[1:0] == 2'd3) ? {snap_hi7_w, snap_ret11_w[10]} : snap_hi8_w;

		case (snap_idx[1:0])
			2'd2:    snap_30_33_hi_w = fmod_diff_40_q[14:0];
			2'd3:    snap_30_33_hi_w = {busy_q, fmod_fast_q, cls_a, cls_b, sign_a, sign_b, sticky_q, aux_flag_q, fmod_a76_q, fmod_diff_40_q[16:15]};
			2'd0:    snap_30_33_hi_w = {cls_c, cls_z, cls_w, sign_c, sign_z, sign_w, trig_sign_q, div_ge_q, in_frem_q};
			default: snap_30_33_hi_w = {11'd0, snap_armed_q, bcd_inex_q, quad_q};
		endcase
		snap_ring_top_w = ((snap_idx == 6'd38) && fmod_fast_q)
		                ? {snap_ring4_w[31:26], fmod_rem_q, fmod_q_q, exp_alu18_w[16:0]}
		                : snap_ring4_w;
		case (snap_sub)
			2'd0:    begin snap_24_b8_w = snap_io_w32[7:0];   snap_30_b8_w = exp_mlab_rdata[7:0];  snap_34_b8_w = snap_ring_top_w[7:0]; end
			2'd1:    begin snap_24_b8_w = snap_io_w32[15:8];  snap_30_b8_w = exp_mlab_rdata[15:8]; snap_34_b8_w = snap_ring_top_w[15:8]; end
			2'd2:    begin snap_24_b8_w = ((snap_idx == 6'd27) && !res_mem_valid_q) ? apu_raddr_b_q : snap_io_w32[23:16]; snap_30_b8_w = {snap_30_33_hi_w[6:0], exp_mlab_rdata[16]}; snap_34_b8_w = snap_ring_top_w[23:16]; end
			default: begin snap_24_b8_w = ((snap_idx == 6'd27) && !res_mem_valid_q) ? apu_raddr_a_q : snap_io_w32[31:24]; snap_30_b8_w = snap_30_33_hi_w[14:7]; snap_34_b8_w = snap_ring_top_w[31:24]; end
		endcase
		snap_hi_b8_w = (snap_idx >= 6'd34) ? snap_34_b8_w : ((snap_idx >= 6'd30) ? snap_30_b8_w : snap_24_b8_w);
	end
	assign snap_rdata = snap_rdata_q;
`ifdef VERILATOR
	initial snap_rdata_q = 32'd0;
`endif
	always @(posedge clk) begin
		if (snap_freeze && snap_rd_en) begin
			if ((snap_idx < 6'd24) && (snap_sub == 2'd3)) begin
				snap_rdata_q <= {snap_b3_next_w, snap_b2_next_w, snap_rdata_q[31:16]};
			end else if ((snap_idx >= 6'd24) || (snap_sub != 2'd0)) begin
				snap_rdata_q <= {(snap_idx >= 6'd24) ? snap_hi_b8_w : snap_b01_next_w, snap_rdata_q[31:8]};
			end
		end
	end

	// -----------------------------------------------------------------------
	// Unified Writeback Control & Parallel 88-bit Write Bus
	// -----------------------------------------------------------------------
	logic       imm_s_w, mov_s_w;
	logic [2:0] imm_c_w, mov_c_w;
	logic [1:0] imm_ov_code;

	always_comb begin
		case (imm_ov_code)
			2'd1: begin imm_s_w = 1'b0; imm_c_w = CLS_ZERO; end
			2'd2: begin imm_s_w = 1'b0; imm_c_w = CLS_NORM; end
			2'd3: begin imm_s_w = 1'b0; imm_c_w = CLS_QNAN; end
			default: begin
				imm_s_w = urom_ctrl.imm_s_base;
				imm_c_w = urom_ctrl.imm_c_base;
			end
		endcase
	end

	typedef enum logic [2:0] {
		WBMRAW_RND_FP   = 3'd0,
		WBMRAW_RND_INT  = 3'd1,
		WBMRAW_BCD_FIN  = 3'd2,
		WBMRAW_RES80    = 3'd3,
		WBMRAW_OPERR    = 3'd4,
		WBMRAW_BCD_NAN  = 3'd5,
		WBMRAW_BCD_INF  = 3'd6,
		WBMRAW_BCD_ZERO = 3'd7
	} wb_mem_raw_sel_e;

	logic            wb_a_we, wb_rf_we, wb_exp_a_we, wb_exp_b_we, wb_exp_b_use_a, wb_mem_raw_we;
	wb_mem_raw_sel_e wb_mem_raw_sel;

	logic            ov_cls_a_we;
	logic      [2:0] ov_cls_a_val;
	logic            ov_exc_snan_rnd, ov_exc_inex2;
	logic            ov_sticky_clr_w;
	logic            ov_rnd_grs_we;
	logic      [2:0] ov_rnd_grs_val;
	logic     [87:0] wb_m88_w;
	logic            wb_rf_we_exec_w, wb_mem_raw_we_exec_w;
	wb_mem_raw_sel_e wb_mem_raw_sel_exec_w;

	wire neg_exp_inc_eff_w   = (state_q == APU_EXEC) ? neg_exp_inc_setup_q : neg_exp_inc_w;
	wire rnd_int_fp_active_w = apu_active_w && (state_q == APU_SETUP || state_q == APU_EXEC) &&
	                           rnd_idle_w && !fmod_fast_w && !fmod_wb_w &&
	                           urom_ctrl.ov_is_s26_27;

	always_comb begin
		ov_cls_a_we     = 1'b0; ov_cls_a_val   = CLS_ZERO;
		ov_exc_snan_rnd = 1'b0; ov_exc_inex2   = 1'b0;
		ov_sticky_clr_w = 1'b0;
		ov_rnd_grs_we   = 1'b0; ov_rnd_grs_val = 3'd0;

		if (rnd_int_fp_active_w) begin
			if (cls_a == CLS_SNAN) begin
				ov_exc_snan_rnd = 1'b1; ov_cls_a_we = 1'b1; ov_cls_a_val = CLS_QNAN;
			end else if (cls_a != CLS_NORM || exp_a_ge_63_w) begin
				;
			end else if (exp_a_neg_w) begin
				ov_exc_inex2    = 1'b1; ov_sticky_clr_w = 1'b1;
				ov_cls_a_we     = 1'b1; ov_cls_a_val = neg_exp_inc_eff_w ? CLS_NORM : CLS_ZERO;
			end else begin
				ov_rnd_grs_we   = 1'b1;
				ov_rnd_grs_val  = {sh_grs3_w[2:1], (sticky_q || sh_sticky || sh_grs3_w[0])};
				ov_exc_inex2    = (sh_grs3_w[2] || sh_grs3_w[1] || sticky_q || sh_sticky || sh_grs3_w[0]);
				ov_sticky_clr_w = 1'b1;
			end
		end
	end

	always_comb begin
		logic  [3:0] exp_b_mux4_w;
		logic  [7:0] lzc8_b_w;
		logic        b_ext_w, b_dbl_w, b_nz_w, b_lsb_w, b_unp_dbl11_w;
		logic [14:0] b_bias15_w;
		if (snap_freeze)
			exp_b_mux4_w = 4'd14;
		else if (urom_ctrl.exp_b_kneg_ov)
			exp_b_mux4_w = (cmd_k_factor_q <= 7'sd0) ? 4'd11 : 4'd15;
		else if (urom_ctrl.exp_b_pre == 4'd12)
			exp_b_mux4_w = (cmd_k_factor_q <= 7'sd0) ? 4'd11 : 4'd3;
		else
			exp_b_mux4_w = urom_ctrl.exp_b_pre;

		lzc8_b_w      = (exp_b_mux4_w == 4'd4) ? (8'd76 + {1'b0, lzc_q}) : {1'b0, lzc_q};
		b_ext_w       = (exp_b_mux4_w == 4'd5) ? eb_add_ext_w : mem_unp_b_ext_w;
		b_dbl_w       = (exp_b_mux4_w == 4'd5) ? eb_add_dbl_w : mem_unp_b_dbl_w;
		b_nz_w        = (exp_b_mux4_w == 4'd5) ? 1'b1         : mem_unp_b_nz_w;
		b_lsb_w       = (exp_b_mux4_w == 4'd5) ? 1'b1         : mem_unp_b_lsb_w;
		b_unp_dbl11_w = (exp_b_mux4_w == 4'd0) && mem_unp_b_dbl_w && !mem_unp_b_ext_w && !mem_unp_b_lsb_w;
		b_bias15_w    = {1'b0, {4{b_ext_w}}, {3{b_dbl_w}}, {3{b_nz_w}},
		                 (b_unp_dbl11_w ? {1'b0, b_lsb_w, ~b_lsb_w, ~b_lsb_w} : {{3{b_nz_w}}, b_lsb_w})};
		case (exp_b_mux4_w)
			4'd0,
			4'd5:    exp_b_inv18_w = {3'd0, b_bias15_w};
			4'd1:    exp_b_inv18_w = {exp_a[16], exp_a};
			4'd2,
			4'd4:    exp_b_inv18_w = {10'd0, lzc8_b_w};
			4'd3:    exp_b_inv18_w = {exp_b[16], exp_b};
			4'd6:    exp_b_inv18_w = urom_ctrl.s0.exp_imm18;
			4'd7:    exp_b_inv18_w = {11'd0, ph_aux_q[6:0]};
			4'd8:    exp_b_inv18_w = cw_n_q[17:0];
			4'd9:    exp_b_inv18_w = {4'd0, bcd_e_bin_w};
			4'd10:   exp_b_inv18_w = {1'b0, fscale_sc_u17_w};
			4'd11:   exp_b_inv18_w = {{11{cmd_k_factor_q[6]}}, cmd_k_factor_q};
			4'd14:   exp_b_inv18_w = {fmod_diff_40_q[16], fmod_diff_40_q};
			default: exp_b_inv18_w = 18'sd0;
		endcase
	end

	always_comb begin
		wb_a_we         = urom_ctrl.s0.wb_a_we;
		wb_rf_we        = urom_ctrl.s0.wb_rf_we;
		wb_exp_a_we     = urom_ctrl.s0.wb_exp_a_we;
		wb_exp_b_we     = urom_ctrl.s0.wb_exp_b_we;
		wb_exp_b_use_a  = urom_ctrl.s0.wb_exp_b_use_a;
		wb_m_sel        = urom_ctrl.s0.wb_m_sel;
		imm_ov_code     = 2'd0;
		wb_mov_use_p    = urom_ctrl.s0.wb_mov_use_p;
		wb_mul_fin_lsb0 = urom_ctrl.s0.wb_mul_fin_lsb0;
		wb_exp_sel      = urom_ctrl.s0.wb_exp_sel;

		wb_mem_raw_we  = 1'b0;
		wb_mem_raw_sel = WBMRAW_RND_FP;
		case (urom_ctrl.wb_mraw_mode)
			3'd1: begin wb_mem_raw_sel = WBMRAW_RES80;  wb_mem_raw_we = (cls_a != CLS_NORM); end
			3'd2: begin wb_mem_raw_sel = WBMRAW_RES80;  wb_mem_raw_we = !(rnd_need_renorm && (cls_a == CLS_NORM)); end
			3'd3: begin wb_mem_raw_sel = WBMRAW_RES80;  wb_mem_raw_we = 1'b1; end
			3'd4: begin wb_mem_raw_sel = WBMRAW_RND_FP; wb_mem_raw_we = (cmd_fmt_q == FMT_EXT); end
			3'd5: begin wb_mem_raw_sel = WBMRAW_RND_FP; wb_mem_raw_we = 1'b1; end
			3'd6: begin wb_mem_raw_sel = WBMRAW_RND_INT;wb_mem_raw_we = rnd_fmt_int_w && !((cls_a == CLS_NORM) && exp_a_in_0_31_w); end
			3'd7: begin
				if (urom_ctrl.is_bcd_fin_s2p) begin
					wb_mem_raw_we = 1'b1; wb_mem_raw_sel = WBMRAW_BCD_FIN;
				end else begin
					if (cls_a == CLS_QNAN || cls_a == CLS_SNAN) begin wb_mem_raw_we = 1'b1; wb_mem_raw_sel = WBMRAW_BCD_NAN; end
					else if (cmd_k_factor_q > 7'sd17)            begin wb_mem_raw_we = 1'b1; wb_mem_raw_sel = WBMRAW_OPERR;   end
					else if (cls_a == CLS_INF)                   begin wb_mem_raw_we = 1'b1; wb_mem_raw_sel = WBMRAW_BCD_INF; end
					else if (cls_a == CLS_ZERO)                  begin wb_mem_raw_we = 1'b1; wb_mem_raw_sel = WBMRAW_BCD_ZERO;end
				end
			end
			default: ;
		endcase

		if (fmod_fast_w) begin
			wb_a_we = 1'b0; wb_rf_we = 1'b0; wb_exp_a_we = 1'b0; wb_exp_b_we = 1'b0;
		end else if (fmod_wb_w) begin
			wb_a_we = 1'b0; wb_rf_we = 1'b0;
		end else case (urom_ctrl.wb_ov_mode)
			3'd1: begin
				if (rnd_fp_active) begin
					if (cls_a == CLS_NORM) begin
						wb_a_we     = 1'b1;
						wb_exp_a_we = 1'b1;
						if (exp_a_lt_rnd_sub_w) begin wb_m_sel = WBM_IMM; imm_ov_code = 2'd1; end
						else                    begin wb_m_sel = WBM_SH_HI; end
					end else begin
						wb_rf_we = 1'b0;
					end
				end
			end
			3'd2: begin
				if (cls_a == CLS_NORM) begin
					wb_a_we     = 1'b1;
					wb_exp_a_we = 1'b1;
					if (exp_a_lt_rnd_sub_w) begin wb_m_sel = WBM_IMM; imm_ov_code = 2'd1; end
					else                    begin wb_m_sel = WBM_SH_HI; end
				end
			end
			3'd3: begin
				if (rnd_fp_active && rnd_need_renorm && (cls_a == CLS_NORM)) begin
					wb_a_we = 1'b1; wb_m_sel = WBM_SH_HI;
				end
			end
			3'd4: begin
				if (cls_a == CLS_NORM) begin
					if (rnd_need_renorm) begin
						wb_a_we = 1'b1; wb_m_sel = WBM_SH_HI;
					end else begin
						wb_exp_a_we = (rnd_res_cls == CLS_INF) || (rnd_res_cls == CLS_ZERO) || rnd_e_ovfl_w;
						wb_a_we     = 1'b1;
						wb_exp_sel  = WBE_M1;
						case (rnd_res_cls)
							CLS_INF:  begin wb_m_sel = WBM_IMM; imm_ov_code = 2'd2; end
							CLS_ZERO: begin wb_m_sel = WBM_IMM; imm_ov_code = 2'd1; end
							default:  begin wb_m_sel = WBM_SH_HI; end
						endcase
					end
				end
			end
			3'd5: begin
				if (rnd_fmt_int_w && !((cls_a == CLS_NORM) && exp_a_in_0_31_w)) begin
					wb_rf_we = 1'b0; wb_m_sel = WBM_IMM;
				end
			end
			3'd6: begin
				wb_a_we = 1'b1;
				if (cls_a == CLS_SNAN) begin
					wb_exp_a_we = 1'b0; wb_m_sel = WBM_MOV_REG;
				end else if (cls_a != CLS_NORM || exp_a_ge_63_w) begin
					wb_a_we = 1'b0; wb_exp_a_we = 1'b0;
				end else if (exp_a_neg_w) begin
					wb_m_sel = WBM_IMM; imm_ov_code = neg_exp_inc_eff_w ? 2'd2 : 2'd1; wb_exp_a_we = 1'b1;
				end
			end
			3'd7: begin
				if (div_ge_q) begin
					wb_m_sel = WBM_MOV_REG; wb_mov_use_p = 1'b1;
				end
			end
			default: ;
		endcase
	end

	logic [87:0] wb_alt88_w, sh_wb88_w, alu_wb88_w, wb_mask88_w;
	logic        cmp_pass_we_w, cmp_pass_operr_w;

	always_comb begin
		logic [87:0] imm88_w, lzc_hi88_w, bcd_sp88_w, wb_raw_exec88_w;
		logic [76:0] sd_base77_w;

		case (urom_word.imm12[2:0])
			3'd0:    begin mov_s_w = sign_a; mov_c_w = cls_a; end
			3'd1:    begin mov_s_w = sign_b; mov_c_w = cls_b; end
			3'd2:    begin mov_s_w = sign_c; mov_c_w = cls_c; end
			3'd3:    begin mov_s_w = sign_z; mov_c_w = cls_z; end
			3'd4:    begin mov_s_w = sign_w; mov_c_w = cls_w; end
			default: begin mov_s_w = 1'b0;   mov_c_w = CLS_ZERO; end
		endcase

		imm88_w    = {2'b00, imm_c10_q, {80{imm_fill_q}}};
		lzc_hi88_w = {2'b00, lzc_abs24_q, 62'd0};
		bcd_sp88_w = (bcd_sp_sel_q == 2'd0) ? bcd_dd_step88_w : {50'd0, scratch28_q, 10'd0};

		case (wb_m_sel_q)
			WBM_IMM:       wb_alt88_w = imm88_w;
			WBM_LD_M64:    wb_alt88_w = mem_unp88_w;
			WBM_RDATA_A76: wb_alt88_w = rdata_88_w;
			WBM_LZC_HI:    wb_alt88_w = lzc_hi88_w;
			default:       wb_alt88_w = bcd_sp88_w;
		endcase

		case (alu_wb_mode_q)
			2'd1:    alu_wb88_w = {2'b00, alu_sum89_w[84:10], 11'd0};
			2'd2:    alu_wb88_w = alu_sum88_w;
			2'd3:    alu_wb88_w = {2'b00, alu_sum89_w[86:11], 10'd0};
			default: alu_wb88_w = alu_wb_sel_hi_q ? {2'b00, alu_sum89_w[82:10], ph_aux_q[9:7], 10'd0} : alu_sum88_w;
		endcase

		sh_wb88_w = sh_out88_w;
		sd_base77_w = 77'd0;
		if (urom_ctrl.is_pack_sd1) begin
			sd_base77_w     = orig_sign_a_q ? 77'd0 : (aux_flag_q ? {77{1'b1}} : sh_out88_w[76:0]);
			sh_wb88_w[87:80]= {2'b00, sign_a, (cmd_fmt_q == FMT_SINGLE) ? exp_a[7:3] : exp_a[10:6]};
			sh_wb88_w[79:72]= (cmd_fmt_q == FMT_SINGLE)
			                ? {exp_a[2:0], (orig_sign_b_q ? 1'b1 : sd_base77_w[76]), sd_base77_w[75:72]}
			                : {exp_a[5:0], (orig_sign_b_q ? 1'b1 : sd_base77_w[73]), sd_base77_w[72]};
			sh_wb88_w[71:0] = sd_base77_w[71:0];
		end else begin
			if (wb_sh_c1_b3_en_q)         sh_wb88_w[11]    = b_hi2_q[1];
			if (wb_sh_c1_b2_en_q)         sh_wb88_w[10]    = wb_sh_c1_b2_val_q;
			if (urom_ctrl.wb_sh_pow10_lo) sh_wb88_w[21:10] = pow10_lo_w;
			if (urom_ctrl.is_rnd_carry_fix) sh_wb88_w[75:73] = {w_hi2_q[1], 1'b0, 1'b1};
			if (wb_sh_keep_hi8_q)
				sh_wb88_w[85:78] = c_hi8_q;
			else if (wb_sh_msb_ov_en_q)
				sh_wb88_w[85] = wb_sh_msb_ov_use_q10_q ? reg_q88_w[10] : wb_sh_msb_ov_static_q;
		end
		if (!wb_sh_keep_hi8_q && wb_sh_or_q_q)
			sh_wb88_w = sh_wb88_w | reg_q88_w;

		case (wb_m_sel_q)
			WBM_ALU_WB: wb_raw_exec88_w = alu_wb88_w;
			WBM_SH_HI:  wb_raw_exec88_w = sh_wb88_w;
			default:    wb_raw_exec88_w = wb_alt88_w;
		endcase

		case (wb_mask_mode_q)
			3'd0:    wb_mask88_w = {2'b00, {76{1'b1}}, 10'd0};
			3'd1:    wb_mask88_w = {2'b00, {68{1'b1}}, 18'd0};
			3'd2:    wb_mask88_w = {2'b00, {57{1'b1}}, 29'd0};
			3'd3:    wb_mask88_w = {2'b00, {24{1'b1}}, 62'd0};
			default: wb_mask88_w = {2'b00, {86{1'b1}}};
		endcase
		if (ex_rnd_fp_bcd_q) begin
			if (wb_mask_mode_q == 3'd2)
				wb_mask88_w = {2'b00, {53{1'b1}}, 33'd0};
			else
				wb_mask88_w[21:0] = 22'd0;
		end else if (urom_ctrl.wb_sh_mov_ph2) begin
			wb_mask88_w[56:10] = 47'd0;
		end

		wb_m88_w = (wb_raw_exec88_w & wb_mask88_w) | {3'b000, wb_m_set_qnan_q, 84'd0};

		if (wb_cov3_q) begin
			cmp_pass_we_w = !align_a_gt_b_w;
		end else if (wb_cov14_q) begin
			if (!bcd_pr_kpos_w)
				cmp_pass_we_w = bcd_pr_p17_w
				              ? (w_b2_b1_q[1] || alu_ge || !w_hi57_nz_w)
				              : (alu_ge || bcd_pr_le1_w);
			else
				cmp_pass_we_w = !alu_ge;
		end else begin
			cmp_pass_we_w = wb_rf_we_base_q;
		end
		cmp_pass_operr_w = (wb_cov14_q && !bcd_pr_kpos_w && bcd_pr_p17_w && (w_b2_b1_q[1] || alu_ge)) ||
		                   ex_bcd_operr_q;

		wb_rf_we_exec_w = cmp_pass_we_w;
		if (cmp_pass_operr_w) begin
			wb_mem_raw_we_exec_w  = 1'b1;
			wb_mem_raw_sel_exec_w = WBMRAW_OPERR;
		end else begin
			wb_mem_raw_we_exec_w  = wb_mem_raw_we_q;
			wb_mem_raw_sel_exec_w = wb_mem_raw_sel_e'(wb_mem_raw_sel_q);
		end
	end

	// Intra-step combinational bypass for scratch28_q[15:0] captured in APU_EXEC
	logic [15:0] scratch16_eff_w;
	always_comb begin
		scratch16_eff_w = scratch28_q[15:0];
		if ((state_q == APU_EXEC) && !fast_loop_q) begin
			if (urom_ctrl.s0.mul_lo_op == 3'd6)
				scratch16_eff_w[11:0] = reg_p88_w[21:10];
			else begin
				case (urom_ctrl.scratch_cap_mode)
					2'd1:    scratch16_eff_w = alu_sum88_w[41:26];
					2'd2:    scratch16_eff_w = sh_out88_w[15:0];
					2'd3:    scratch16_eff_w[13:0] = sh_out88_w[79:66];
					default: ;
				endcase
			end
		end
	end

	always_comb begin
		// Unified 18-bit Signed Exponent & CW Adder/Subtractor
		begin
			logic  [3:0] exp_a_flat_w;
			logic  [2:0] exp_sub_eff_w;
			logic [14:0] exp_a_e15_w;
			exp_a_flat_w  = snap_freeze ? 4'd1 : (((urom_ctrl.s0.exp_a_flat == 4'd9) && (cmd_k_factor_q > 7'sd0)) ? 4'd4 : urom_ctrl.s0.exp_a_flat);
			exp_sub_eff_w = {urom_ctrl.exp_sub_msb, urom_ctrl.s0.exp_sub_mode};

			exp_a_e15_w = (exp_a_flat_w == 4'd2) ? mem_unpack_eraw : rdata_src80_w[78:64];
			case (exp_a_flat_w)
				4'd0:    exp_alu_a18 = {exp_a[16], exp_a};
				4'd1:    exp_alu_a18 = {exp_b[16], exp_b};
				4'd2,
				4'd3:    exp_alu_a18 = {3'd0, exp_a_e15_w};
				4'd4:    exp_alu_a18 = cw_n_q[17:0];
				4'd5:    exp_alu_a18 = urom_ctrl.s0.exp_imm18;
				4'd6:    exp_alu_a18 = {rnd_min_exp[16], rnd_min_exp};
				4'd7:    exp_alu_a18 = {{14{!bcd_tz_nib_q[4]}}, bcd_tz_nib_q[3:0]};
				4'd9:    exp_alu_a18 = {13'd0, pow10_idx_q};
				4'd8,
				4'd10:   exp_alu_a18 = {{2{(exp_a_flat_w == 4'd8) && scratch16_eff_w[15]}}, scratch16_eff_w};
				4'd11:   exp_alu_a18 = {exp_mlab_rdata[16], exp_mlab_rdata};
				default: exp_alu_a18 = 18'sd0;
			endcase

			if (snap_freeze)
				exp_alu_sub = 1'b0;
			else case (exp_sub_eff_w)
				3'd1:    exp_alu_sub = 1'b1;
				3'd2:    exp_alu_sub = cmd_mem_hi32_q[30];
				3'd3:    exp_alu_sub = exp_a_neg_w;
				3'd4:    exp_alu_sub = exp_b[16];
				3'd5:    exp_alu_sub = cw_n_q[23];
				3'd6:    exp_alu_sub = sign_a;
				3'd7:    exp_alu_sub = sign_b;
				default: exp_alu_sub = 1'b0;
			endcase

			exp_alu_b18 = exp_alu_sub ? ~exp_b_inv18_w : exp_b_inv18_w;
		end
		exp_alu_cin = !snap_freeze && (exp_alu_sub || (urom_ctrl.exp_b_kneg_ov ? (cmd_k_factor_q > 7'sd0) : ((urom_ctrl.exp_cin_sticky && sticky_q) || ((state_q == APU_EXEC) && cw_n_op4_q && cmp_m_gt_w))));
		wb_exp      = exp_alu18_w[16:0];
	end

	wire lzc_we_w = exec_step_w && !fast_loop_q && urom_ctrl.s0.lzc_we;

	// -----------------------------------------------------------------------
	// Dedicated Next-State Helpers for cw_n_q, quad_q, bcd_exp_q, exp_mlab
	// -----------------------------------------------------------------------
	logic               cw_n_we, quad_we, bcd_exp_we;
	logic signed [23:0] cw_n_next_w;
	logic         [1:0] quad_next_w;
	logic signed [16:0] bcd_exp_next_w;

	always_comb begin
		logic [2:0] cw_n_sel;
		cw_n_we = 1'b0; cw_n_sel = 3'd0;
		quad_we = 1'b0; quad_next_w = quad_q;
		bcd_exp_we = 1'b0; bcd_exp_next_w = 17'sd0;

		if (snap_freeze) begin
			if (snap_ring_shift_w) begin
				cw_n_we = 1'b1; cw_n_sel = 3'd1;
			end else if (snap_we && (snap_idx == 6'd33)) begin
				quad_we = 1'b1; quad_next_w = snap_wdata[18:17];
			end
		end else if (substep_advance_w && (rnd_idle_w || urom_ctrl.is_fast_exp_step) && !fast_loop_q) begin
			if (urom_ctrl.is_bcd_fin_step) begin
				case (urom_word.imm12[2:0])
					3'd0: cw_n_we = 1'b1;
					3'd1: if (!exp_alu24_w[23]) begin cw_n_we = 1'b1; cw_n_sel = 3'd5; end
					default: if (!exp_alu24_w[23]) cw_n_we = 1'b1;
				endcase
			end
			case (urom_ctrl.s0.cw_n_op)
				3'd1: begin
					cw_n_we = 1'b1;
					if (urom_word.imm12[1:0] != 2'd0 || cls_a == CLS_ZERO || exp_a_lt_m1_w) cw_n_sel = 3'd2;
					else if (exp_a_eq_m1_w) cw_n_sel = manta_nz_lo75_w ? 3'd3 : 3'd2;
					else                    cw_n_sel = 3'd4;
				end
				3'd2: cw_n_we = 1'b1;
				3'd3: if (sign_a) cw_n_we = 1'b1;
				3'd4: cw_n_we = 1'b1;
				3'd5: begin
					if (urom_ctrl.is_bcd_pack_init) begin
						if (!bcd_pack_spec_w) cw_n_we = 1'b1;
					end else begin
						cw_n_we = 1'b1;
					end
				end
				3'd6: if (cmd_k_factor_q > 7'sd0) begin
					if ((urom_ctrl.is_step0 && (exp_a_neg_w || exp_a_ge_57_w)) ||
					    (!urom_ctrl.is_step0 && !urom_ctrl.is_step2 && !alu_ge) || (urom_ctrl.is_step2 && alu_ge))
						cw_n_we = 1'b1;
				end
				3'd7: begin
					if (!bcd_pr_kpos_w) begin
						if (bcd_pr_p17_w && !bcd_pr_ov_w && !w_hi57_nz_w) begin
							cw_n_we = 1'b1; cw_n_sel = 3'd2;
						end else if (!bcd_pr_p17_w) begin
							if (alu_ge)            cw_n_we = 1'b1;
							else if (bcd_pr_le1_w) begin cw_n_we = 1'b1; cw_n_sel = 3'd6; end
						end
					end else if (alu_ge) cw_n_we = 1'b1;
				end
				default: ;
			endcase

			case (urom_ctrl.s0.quad_op)
				2'd1: begin
					if (urom_word.imm12[1:0] != 2'd0 || cls_a == CLS_ZERO || exp_a_lt_m1_w) begin
						quad_we = 1'b1; quad_next_w = 2'b00;
					end else if (exp_a_eq_m1_w) begin
						quad_we = 1'b1; quad_next_w = manta_nz_lo75_w ? (sign_a ? 2'b11 : 2'b01) : 2'b00;
					end
				end
				2'd2: begin quad_we = 1'b1; quad_next_w = sign_a ? exp_alu18_w[1:0] : cw_n_q[1:0]; end
				2'd3: begin quad_we = 1'b1; quad_next_w = reg_p88_w[82] ? (reg_p88_w[84:83] + 2'd1) : reg_p88_w[84:83]; end   // PH_REDUCE 3: N = the two bits above the fraction, rounded
				default: ;
			endcase

			case (urom_ctrl.s0.bcd_exp_op)
				3'd1: if (!bcd_unp_spec_w) begin bcd_exp_we = 1'b1; bcd_exp_next_w = exp_alu24_w[16:0]; end
				3'd2: if (!res_mem_valid_q) begin bcd_exp_we = 1'b1; bcd_exp_next_w = exp_alu24_w[16:0]; end
				3'd3: if (cmd_k_factor_q > 7'sd0) begin
					if (exp_a_neg_w)        begin bcd_exp_we = 1'b1; bcd_exp_next_w = 17'sd1; end
					else if (exp_a_ge_57_w) begin bcd_exp_we = 1'b1; bcd_exp_next_w = -17'sd1; end
				end
				3'd4: if ((cmd_k_factor_q > 7'sd0) && !alu_ge) begin bcd_exp_we = 1'b1; bcd_exp_next_w = 17'sd1; end
				3'd5: if ((cmd_k_factor_q > 7'sd0) &&  alu_ge) begin bcd_exp_we = 1'b1; bcd_exp_next_w = -17'sd1; end
				3'd6: if ((cls_a == CLS_NORM) && (cls_b == CLS_NORM)) begin
					bcd_exp_we = 1'b1; bcd_exp_next_w = {1'b0, scratch16_eff_w};
				end
				default: ;
			endcase
		end

		case (cw_n_sel)
			3'd1:    cw_n_next_w = snap_ring0_next_w[23:0];
			3'd2:    cw_n_next_w = 24'sd0;
			3'd3:    cw_n_next_w = {{23{sign_a}}, 1'b1};
			3'd4:    cw_n_next_w = sh_out88_w[85:62];
			3'd5:    cw_n_next_w = 24'd4999;
			3'd6:    cw_n_next_w = {{17{cmd_k_factor_q[6]}}, cmd_k_factor_q};
			default: cw_n_next_w = cw_add_res;
		endcase
	end

	logic [12:0] ph_aux_next_w;
	logic        ph_aux_we, mul_lo_lsb_we, mul_lo_lsb_next_w;
	always_comb begin
		ph_aux_we         = 1'b0;
		ph_aux_next_w     = ph_aux_q;
		mul_lo_lsb_we     = 1'b0;
		mul_lo_lsb_next_w = mul_lo_lsb_q;

		if (snap_freeze) begin
			if (snap_ring_shift_w) begin
				ph_aux_we = 1'b1; ph_aux_next_w = snap_ring1_next_w[12:0];
			end else if (snap_we && (snap_sub == 2'd0) && (snap_idx == 6'd5)) begin
				mul_lo_lsb_we = 1'b1; mul_lo_lsb_next_w = snap_wdata[24];
			end
		end else if (exec_step_w && mul_fast_done_w) begin
			mul_lo_lsb_we     = 1'b1;
			mul_lo_lsb_next_w = mul_sum104_w[23];
		end else if (substep_advance_w && rnd_idle_w && !fast_loop_q) begin
			case (urom_ctrl.s0.mul_lo_op)
				3'd1: begin ph_aux_we = 1'b1; ph_aux_next_w = 13'd0; end
				3'd2: begin mul_lo_lsb_we = 1'b1; mul_lo_lsb_next_w = mul_zskip_w ? 1'b0 : alu_b10_w; end
				3'd4: begin
					ph_aux_we          = 1'b1;
					ph_aux_next_w[9:8] = ph_zone_w;
					ph_aux_next_w[7:0] = ph_oob_w ? 8'd0 : {ph_neg_w, ph_rem_w};
				end
				3'd6: begin ph_aux_we = 1'b1; ph_aux_next_w = {reg_p88_w[10], reg_p88_w[21:10]}; end
				3'd7: begin
					if (urom_ctrl.is_step0) begin
						ph_aux_we          = 1'b1;
						ph_aux_next_w[9:7] = (state_q == APU_EXEC)
						                   ? (w72_q ? wb_m88_w[41:39] : reg_q88_w[41:39])
						                   : (w72_q ? wb_41_39_q : q_41_39_q);
					end else if (!urom_ctrl.is_step2 && (lzc_q < 7'd76)) begin
						ph_aux_we = 1'b1; ph_aux_next_w[6:0] = lzc_q;
					end
				end
				default: ;
			endcase
		end
	end

`ifdef VERILATOR
	initial begin
		cw_n_q       = 24'sd0;
		quad_q       = 2'd0;
		ph_aux_q     = 13'd0;
		mul_lo_lsb_q = 1'b0;
	end
`endif
	always @(posedge clk) begin
		if (cw_n_we)       cw_n_q       <= cw_n_next_w;
		if (quad_we)       quad_q       <= quad_next_w;
		if (ph_aux_we)     ph_aux_q     <= ph_aux_next_w;
		if (mul_lo_lsb_we) mul_lo_lsb_q <= mul_lo_lsb_next_w;
	end

	// -----------------------------------------------------------------------
	// exp_mlab & FMOD Dual-Edge Stepper Updates
	// -----------------------------------------------------------------------
	logic        exp_mlab_we;
	logic  [2:0] exp_mlab_waddr;
	logic [16:0] exp_mlab_wdata;
	always_comb begin
		logic [3:0] exp_mlab_sel;
		exp_mlab_we    = 1'b0;
		exp_mlab_waddr = 3'd2;
		exp_mlab_sel   = 4'd0;
		if (!reset && !abort) begin
			if (snap_freeze) begin
				if (snap_we && (snap_idx >= 6'd30) && (snap_idx <= 6'd33)) begin
					exp_mlab_we  = 1'b1;
					exp_mlab_sel = 4'd2;
					case (snap_idx[1:0])
						2'd2:    exp_mlab_waddr = 3'd2;
						2'd3:    exp_mlab_waddr = 3'd3;
						2'd0:    exp_mlab_waddr = 3'd4;
						default: exp_mlab_waddr = 3'd6;
					endcase
				end
			end else if (!fast_loop_q && substep_advance_w) begin
				if (bcd_exp_we) begin
					exp_mlab_we = 1'b1; exp_mlab_waddr = 3'd6; exp_mlab_sel = 4'd3;
				end else begin
					case (urom_ctrl.s0.exp_mlab_act)
						4'd1: begin exp_mlab_we = 1'b1; exp_mlab_waddr = 3'd2; exp_mlab_sel = 4'd4; end
						4'd2: begin exp_mlab_we = 1'b1; exp_mlab_waddr = {1'b0, urom_word.imm12[1:0]}; end
						4'd3: begin exp_mlab_we = 1'b1; exp_mlab_waddr = urom_word.imm12[6:4]; exp_mlab_sel = 4'd5; end
						4'd4: begin
							exp_mlab_we = 1'b1; exp_mlab_waddr = 3'd3;
							if (lzc_q < 7'd76) exp_mlab_sel = 4'd5;
						end
						4'd5: if ((quad_q == 2'd1) || (quad_q == 2'd3)) begin
							exp_mlab_we = 1'b1; exp_mlab_waddr = 3'd3; exp_mlab_sel = 4'd6;
						end
						default: ;
					endcase
				end
			end
		end
		case (exp_mlab_sel)
			4'd2:    exp_mlab_wdata = snap_wdata[16:0];
			4'd3:    exp_mlab_wdata = bcd_exp_next_w;
			4'd4:    exp_mlab_wdata = {2'd0, ld_e15_w};
			4'd5:    exp_mlab_wdata = wb_exp;
			4'd6:    exp_mlab_wdata = exp_a;
			default: exp_mlab_wdata = 17'd0;
		endcase
	end

	always @(posedge clk) begin
		if (exp_mlab_we) exp_mlab[exp_mlab_waddr] <= exp_mlab_wdata;
	end

	wire        rf_we_norm_w    = exec_step_w && !fast_loop_q && !write_t_w &&
	                              (fmod_wb_w || wb_rf_we_exec_w || wb_a_we_q);
	wire  [2:0] rf_waddr_eff_w  = (fmod_wb_w || wb_a_we_q) ? 3'd0 : wb_rf_waddr_q;
	wire        snap_mlab_we_w  = !abort && snap_freeze && snap_we && (snap_idx <= 6'd23) && !((snap_idx[1:0] == 2'd3) && (snap_sub == 2'd2));
	wire        mlab_we_norm_w  = !abort && !snap_freeze && rf_we_norm_w;

	logic [7:0] snap_wd8_w;
	always_comb begin
		case (snap_sub)
			2'd0:    snap_wd8_w = snap_wdata[7:0];
			2'd1:    snap_wd8_w = (snap_idx[1:0] == 2'd3) ? {2'b00, snap_wdata[13:8]} : snap_wdata[15:8];
			default: snap_wd8_w = snap_wdata[23:16];
		endcase
	end

	logic [85:0] snap_reg_upd86_w;
	logic [87:0] snap_cur88_w;
	always_comb begin
		snap_cur88_w = {2'b00, reg_man_q[snap_idx[4:2]]};
		if (snap_byte_cidx_w <= 4'd10)
			snap_cur88_w[snap_byte_cidx_w*8 +: 8] = snap_wd8_w;
		snap_reg_upd86_w = snap_cur88_w[85:0];
	end

	wire [85:0] norm_reg_upd86_w = fmod_wb_w ? {fmod_a76_q, fmod_a_q[63:1], 22'd0} : wb_m88_w[85:0];

`ifdef VERILATOR
	initial begin
		clk40_tog_q = 1'b0; clk80_tog_q = 1'b0;
		fmod_diff_q = 17'sd0; fmod_diff_40_q = 17'sd0; fmod_done_q = 1'b0; fmod_rem_q = 1'b0; fmod_q_q = 8'd0;
		fmod_ld_go_40_q = 1'b0; fmod_diff_ld_40_q = 1'b0; fmod_a76_ld_40_q = 1'b0;
		fmod_a76_val_40_q = 1'b0; fmod_q_ld_40_q = 1'b0;
		fmod_ld_a64_40_q = 64'd0; fmod_diff_val_40_q = 17'sd0;
		fmod_a_q = 64'd0; fmod_b_q = 64'd0;
		ds80_is_sqrt_q = 1'b0; ds80_last_ge_q = 1'b0; ds80_cnt_q = 7'd0;
		ds80_w_q = 76'd0; ds80_c_q = 76'd0; ds80_b_q = 76'd0; ds80_rem_q = 76'd0;
	end
`endif
	always @(posedge clk) begin
		clk40_tog_q <= ~clk40_tog_q;
		fmod_diff_40_q <= reset ? 17'sd0 : (fmod_diff_ld_40_q ? fmod_diff_val_40_q : fmod_diff_q);
		if (!reset && !abort && snap_freeze && snap_we && ((snap_idx == 6'd30) || (snap_idx == 6'd31))) begin
			fmod_diff_ld_40_q  <= 1'b1;
			fmod_diff_val_40_q <= (snap_idx == 6'd30) ? {2'b00, snap_wdata[31:17]} : {snap_wdata[18:17], fmod_diff_val_40_q[14:0]};
		end else if (!reset && !abort && !snap_freeze && !fast_loop_q && substep_advance_w && !bcd_exp_we &&
		             (urom_ctrl.s0.exp_mlab_act == 4'd6) &&
		             (cls_a == CLS_NORM) && (cls_b == CLS_NORM)) begin
			fmod_diff_ld_40_q  <= 1'b1;
			fmod_diff_val_40_q <= exp_alu18_w[16:0];
		end else begin
			fmod_diff_ld_40_q  <= 1'b0;
		end

		if (exec_step_w && !fast_loop_q && urom_ctrl.is_fmod_s0) begin
			fmod_ld_go_40_q  <= 1'b1;
			fmod_ld_a64_40_q <= reg_man_q[0][85:22];
			fmod_b_q         <= reg_man_q[1][85:22];
		end else if (snap_mlab_we_w && (snap_idx[4:2] == 3'd0)) begin
			fmod_ld_go_40_q  <= 1'b1;
			fmod_ld_a64_40_q <= snap_reg_upd86_w[85:22];
		end else begin
			fmod_ld_go_40_q  <= 1'b0;
		end
		if (snap_mlab_we_w && (snap_idx[4:2] == 3'd1))
			fmod_b_q <= snap_reg_upd86_w[85:22];

		fmod_a76_ld_40_q  <= (exec_step_w && !fast_loop_q && urom_ctrl.is_fmod_s0) || (!abort && snap_freeze && snap_we && (snap_idx == 6'd31));
		fmod_a76_val_40_q <= (!abort && snap_freeze && snap_we && (snap_idx == 6'd31)) ? snap_wdata[19] : 1'b0;
		fmod_q_ld_40_q    <= (!abort && snap_freeze && snap_we && (snap_idx == 6'd38)) ||
		                     (!reset && !abort && !snap_freeze && !fast_loop_q && substep_advance_w && !bcd_exp_we &&
		                      (urom_ctrl.s0.exp_mlab_act == 4'd6) && (cls_a == CLS_NORM) && (cls_b == CLS_NORM));
	end

	always @(posedge clk_80) begin
		clk80_tog_q <= clk40_tog_q;
		if (reset || abort) begin
			fmod_done_q <= 1'b0;
			fmod_a76_q  <= 1'b0;
			ds80_cnt_q  <= 7'd0;
		end else begin
			if (fmod_run_80_w) begin
				fmod_a76_q <= fmod_r1_sub_w[63];
				fmod_a_q   <= {fmod_r1_sub_w[62:0], 1'b0};
				fmod_q_q   <= {fmod_q_q[6:0], fmod_ge1_w};
				fmod_rem_q <= (fmod_diff_q == 17'sd0) ? 1'b0 : fmod_r1_sub_w[63];
				if (fmod_diff_q == 17'sd0)
					fmod_done_q <= 1'b1;
				else
					fmod_diff_q <= fmod_diff_q - 17'sd1;
			end else if (clk40_ph1_w) begin
				if (fmod_ld_go_40_q)
					fmod_a_q <= fmod_ld_a64_40_q;
				if (fmod_a76_ld_40_q)
					fmod_a76_q <= fmod_a76_val_40_q;
				if (fmod_diff_ld_40_q) begin
					fmod_diff_q <= fmod_diff_val_40_q;
					fmod_done_q <= 1'b0;
				end
				if (fmod_q_ld_40_q) begin
					fmod_q_q   <= q_acc_q;
					fmod_rem_q <= rem_hi_q;
				end
			end

			if (clk40_ph1_w && ds_ld_40_q) begin
				ds80_is_sqrt_q <= sqrt_fast_q;
				ds80_w_q       <= reg_man_q[4][85:10];
				ds80_c_q       <= reg_man_q[2][85:10];
				ds80_b_q       <= reg_man_q[1][85:10];
				ds80_cnt_q     <= (div_fast_q && (cmd_opmode_q == 7'h24)) ? 7'd28 : 7'd76;
			end else if (ds80_run_w) begin
				ds80_cnt_q     <= ds80_cnt_q - 7'd1;
				ds80_c_q       <= {ds80_c_q[74:0], ds80_ge_w};
				ds80_rem_q     <= ds80_sub77_w[75:0];
				ds80_last_ge_q <= ds80_ge_w;
				if (ds80_is_sqrt_q) begin
					ds80_w_q <= ds80_ge_w ? ds80_sub77_w[75:0] : {ds80_w_q[73:0], ds80_b_q[75:74]};
					ds80_b_q <= {ds80_b_q[73:0], 2'b00};
				end else begin
					ds80_w_q <= ds80_ge_w ? {ds80_sub77_w[74:0], 1'b0} : {ds80_w_q[74:0], 1'b0};
				end
			end
		end
	end

	// -----------------------------------------------------------------------
	// Parallel 96-bit Memory Result Pack (res_mem_w0..w2_q) & Register Writes
	// -----------------------------------------------------------------------
	wire res_wr_exec_w    = exec_step_w && !fast_loop_q && wb_mem_raw_we_exec_w;
	wire res_clr_exec_w   =
		(wb_mem_raw_sel_exec_w == WBMRAW_RND_INT) || (wb_mem_raw_sel_exec_w == WBMRAW_BCD_INF) ||
		(wb_mem_raw_sel_exec_w == WBMRAW_BCD_ZERO) || ((wb_mem_raw_sel_exec_w != WBMRAW_OPERR) &&
		(wb_mem_raw_sel_exec_w != WBMRAW_BCD_FIN) && (wb_mem_raw_sel_exec_w != WBMRAW_RND_FP) && rnd_m_res_zero_w);
	wire res_operr_exec_w = (wb_mem_raw_sel_exec_w == WBMRAW_OPERR);
	wire res_ovfl_exec_w  = !res_operr_exec_w && !res_clr_exec_w &&
		(wb_mem_raw_sel_exec_w != WBMRAW_BCD_FIN) && (wb_mem_raw_sel_exec_w != WBMRAW_RND_FP) && rnd_e_ovfl_w && !rnd_use_ext64_w;
	wire res_ov_active_w  = res_operr_exec_w || res_ovfl_exec_w;
	wire res_snap_wr_w    = !abort && snap_freeze && snap_we && (snap_sub == 2'd0);

	logic [31:0] res_pack_w0_w, res_pack_w1_w, res_pack_w2_w, res_int_s2_w0_w;
	always_comb begin
		logic        is_bcd_fin_w, is_ext64_w, use_sgl_m_w, use_dbl_m_w, is_res80_w;
		logic        raw_s, hdr_s_w, int_neg_hit_w;
		logic [14:0] raw_e15, hdr_e15_w;
		logic [63:0] norm64_w, masked64_w;
		logic [31:0] ovf32_w, nan_int32_w, neg1_int32_w, s32_int_w;

		is_bcd_fin_w = (wb_mem_raw_sel_exec_w == WBMRAW_BCD_FIN);
		is_ext64_w   = !is_bcd_fin_w && (rnd_use_ext64_w || (wb_mem_raw_sel_exec_w == WBMRAW_RND_FP));
		use_sgl_m_w  = !is_ext64_w && !is_bcd_fin_w && !res_operr_exec_w && !(rnd_sgl_exp_ext && res_ovfl_exec_w) && !rnd_bcd_active && (rnd_eff_prec == PREC_SGL);
		use_dbl_m_w  = !is_ext64_w && !is_bcd_fin_w && !res_operr_exec_w && !rnd_sgl_exp_ext && !rnd_bcd_active && (rnd_eff_prec == PREC_DBL);

		if (res_ov_active_w) begin
			norm64_w = 64'hFFFF_FFFF_FFFF_FFFF;
		end else if (is_ext64_w) begin
			norm64_w = {
				(wb_mem_raw_sel_exec_w == WBMRAW_BCD_NAN ? 1'b0 : reg_p88_raw[85]),
				((wb_mem_raw_sel_exec_w == WBMRAW_BCD_NAN || rnd_qnan_msb_or_w) ? 1'b1 : reg_p88_raw[84]),
				reg_p88_raw[83:22]
			};
		end else if (is_bcd_fin_w) begin
			norm64_w = reg_q88_raw[73:10];
		end else begin
			norm64_w = reg_p88_raw[73:10];
		end

		if (res_clr_exec_w)      masked64_w = 64'd0;
		else if (use_sgl_m_w)    masked64_w = {norm64_w[63:40], 40'd0};
		else if (use_dbl_m_w)    masked64_w = {norm64_w[63:11], 11'd0};
		else                     masked64_w = norm64_w;

		res_pack_w1_w = masked64_w[63:32];
		res_pack_w2_w = masked64_w[31:0];

		case (cmd_fmt_q)
			FMT_BYTE: ovf32_w = {sign_a ? 8'h80 : 8'h7F, 24'd0};
			FMT_WORD: ovf32_w = {sign_a ? 16'h8000 : 16'h7FFF, 16'd0};
			default:  ovf32_w = sign_a ? 32'h8000_0000 : 32'h7FFF_FFFF;
		endcase

		nan_int32_w = {reg_p88_raw[85], 1'b1, reg_p88_raw[83:54]};
		if (cmd_fmt_q == FMT_BYTE)      nan_int32_w[23:0] = 24'd0;
		else if (cmd_fmt_q == FMT_WORD) nan_int32_w[15:0] = 16'd0;

		case (cmd_fmt_q)
			FMT_BYTE: neg1_int32_w = {sign_a ? 8'hFF : 8'h01, 24'd0};
			FMT_WORD: neg1_int32_w = {sign_a ? 16'hFFFF : 16'h0001, 16'd0};
			default:  neg1_int32_w = sign_a ? 32'hFFFF_FFFF : 32'h0000_0001;
		endcase

		raw_s        = (wb_mem_raw_sel_exec_w == WBMRAW_OPERR) ? 1'b0
		             : ((wb_mem_raw_sel_exec_w == WBMRAW_RES80) ? rnd_res_sign : sign_a);
		raw_e15      = (wb_mem_raw_sel_exec_w == WBMRAW_BCD_ZERO) ? 15'd0
		             : ((wb_mem_raw_sel_exec_w == WBMRAW_RES80) ? rnd_res_exp15 : 15'h7FFF);
		is_res80_w   = (wb_mem_raw_sel_exec_w == WBMRAW_RES80);
		hdr_s_w      = (wb_mem_raw_sel_exec_w == WBMRAW_RND_FP) ? sign_c : raw_s;
		hdr_e15_w    = (wb_mem_raw_sel_exec_w == WBMRAW_RND_FP) ? exp_mlab_rdata[14:0] : raw_e15;
		int_neg_hit_w= exp_a_neg_w && (cls_a != CLS_ZERO) && neg_exp_inc_setup_q;

		case (wb_mem_raw_sel_exec_w)
			WBMRAW_RND_INT: begin
				if (a_is_nan_w)           res_pack_w0_w = nan_int32_w;
				else if (rnd_int_operr_w) res_pack_w0_w = ovf32_w;
				else if (int_neg_hit_w)   res_pack_w0_w = neg1_int32_w;
				else                      res_pack_w0_w = 32'd0;
			end
			WBMRAW_BCD_FIN: begin
				res_pack_w0_w = {
					bcd_sign_q, scratch28_q[16], 2'b00, scratch28_q[11:8],
					scratch28_q[7:4], cw_n_q[3:0],
					1'b0, scratch28_q[14:12], 4'd0,
					4'd0, c_nib16_q
				};
			end
			default: begin
				res_pack_w0_w = is_res80_w ? {16'd0, hdr_s_w, hdr_e15_w} : {hdr_s_w, hdr_e15_w, 16'd0};
			end
		endcase

		s32_int_w = alu_sum88_w[47:16];
		if (int_ovf_comb_w) begin
			res_int_s2_w0_w = ovf32_w;
		end else begin
			case (cmd_fmt_q)
				FMT_BYTE: res_int_s2_w0_w = {s32_int_w[7:0],  24'd0};
				FMT_WORD: res_int_s2_w0_w = {s32_int_w[15:0], 16'd0};
				default:  res_int_s2_w0_w = s32_int_w;
			endcase
		end
	end

`ifdef VERILATOR
	initial begin
		cmd_mem_hi32_q = 32'd0; cmd_mem_w1_q = 32'd0; cmd_mem_w2_q = 32'd0;
		res_mem_w0_q   = 32'd0; res_mem_w1_q = 32'd0; res_mem_w2_q = 32'd0;
		b0_q = 1'b0; mul_b_chk_q = 4'd1; mul_b_bit_q = 3'd3;
		w_b2_b1_q = 2'd0; int_ovf_q = 1'b0;
	end
`endif

	always @(posedge clk) begin
		if (!abort && !snap_freeze && exec_step_w && mul_fast_done_w) begin
			reg_man_q[2] <= {mul_sum104_w[99:24], 10'd0};
			reg_man_q[6] <= {mul_sum104_w[23:0], mul_acc104_q[25:0], mul_lo26_q, 10'd0};
			b0_q         <= 1'b0;
		end else if (!abort && !snap_freeze && exec_step_w && (div_fast_done_w || sqrt_fast_done_w)) begin
			reg_man_q[4] <= {ds80_w_q, 10'd0};
			w_b2_b1_q    <= ds80_w_q[2:1];
			if (div_fast_done_w) begin
				reg_man_q[2] <= (cmd_opmode_q == 7'h24) ? {ds80_c_q[27:0], 58'd0}
				                                        : {ds80_c_q, 10'd0};
				reg_man_q[0] <= {ds80_rem_q[74:0], 11'd0};
			end else begin
				reg_man_q[2] <= {ds80_c_q, 10'd0};
				reg_man_q[1] <= {ds80_b_q, 10'd0};
				b0_q         <= 1'b0;
				reg_man_q[0] <= {ds80_rem_q, 10'd0};
			end
		end else if (!abort && !snap_freeze && exec_step_w && cordic_fast_q) begin
			if (!cordic_ph_q) begin
				reg_man_q[4] <= reg_man_q[0];
				w_b2_b1_q    <= reg_man_q[0][12:11];
				reg_man_q[1] <= sh_out88_w[85:0];
				b0_q         <= sh_out88_w[10];
				reg_man_q[0] <= alu_sum89_w[85:0];
				reg_man_q[3] <= cordic_z_next86_w;
			end else begin
				reg_man_q[2] <= alu_sum89_w[85:0];
			end
		end else if (mlab_we_norm_w) begin
			reg_man_q[rf_waddr_eff_w] <= norm_reg_upd86_w;
			if (rf_waddr_eff_w == 3'd1)
				b0_q <= norm_reg_upd86_w[10];
			if ((rf_waddr_eff_w == 3'd4) && !urom_ctrl.is_bcd_pack_fin && !urom_ctrl.is_bcd_pack_s2)
				w_b2_b1_q <= norm_reg_upd86_w[12:11];
		end else if (snap_mlab_we_w) begin
			reg_man_q[snap_idx[4:2]] <= snap_reg_upd86_w;
		end

		if (snap_ring_shift_w)
			w_b2_b1_q <= snap_ring0_next_w[31:30];
		else if (exec_fin_w && !fast_loop_q && urom_ctrl.is_bcd_pack_s2 && (wb_a_we_q == 1'b0))
			w_b2_b1_q <= {bcd_pack_operr_w, bcd_lost_d_w};

		if (substep_advance_w && !fast_loop_q) begin
			if (urom_ctrl.s0.loop_act == 3'd6) begin
				mul_b_chk_q <= 4'd1;
				mul_b_bit_q <= 3'd3;
			end else if (mul_zskip_w) begin
				mul_b_chk_q <= mul_b_chk_q + 4'd1;
				mul_b_bit_q <= 3'd0;
			end else if (urom_ctrl.is_mul_step_s1) begin
				b0_q <= (mul_b_chk_q >= 4'd11) ? 1'b0 : mul_b_byte8_w[mul_b_bit_q];
				if (mul_b_bit_q == 3'd7) begin
					mul_b_bit_q <= 3'd0;
					mul_b_chk_q <= mul_b_chk_q + 4'd1;
				end else begin
					mul_b_bit_q <= mul_b_bit_q + 3'd1;
				end
			end
		end

		if (biu_op_we) begin
			case (biu_op_widx)
				2'd0: begin
					if (biu_op_be4[3]) cmd_mem_hi32_q[31:24] <= biu_op_wdata[31:24];
					if (biu_op_be4[2]) cmd_mem_hi32_q[23:16] <= biu_op_wdata[23:16];
					if (biu_op_be4[1]) cmd_mem_hi32_q[15:8]  <= biu_op_wdata[15:8];
					if (biu_op_be4[0]) cmd_mem_hi32_q[7:0]   <= biu_op_wdata[7:0];
				end
				2'd1: begin
					if (biu_op_be4[3]) cmd_mem_w1_q[31:24] <= biu_op_wdata[31:24];
					if (biu_op_be4[2]) cmd_mem_w1_q[23:16] <= biu_op_wdata[23:16];
					if (biu_op_be4[1]) cmd_mem_w1_q[15:8]  <= biu_op_wdata[15:8];
					if (biu_op_be4[0]) cmd_mem_w1_q[7:0]   <= biu_op_wdata[7:0];
				end
				2'd2: begin
					if (biu_op_be4[3]) cmd_mem_w2_q[31:24] <= biu_op_wdata[31:24];
					if (biu_op_be4[2]) cmd_mem_w2_q[23:16] <= biu_op_wdata[23:16];
					if (biu_op_be4[1]) cmd_mem_w2_q[15:8]  <= biu_op_wdata[15:8];
					if (biu_op_be4[0]) cmd_mem_w2_q[7:0]   <= biu_op_wdata[7:0];
				end
				default: ;
			endcase
		end else if (res_snap_wr_w) begin
			case (snap_idx)
				6'd24: cmd_mem_hi32_q <= snap_wdata;
				6'd25: cmd_mem_w1_q   <= snap_wdata;
				6'd26: cmd_mem_w2_q   <= snap_wdata;
				default: ;
			endcase
		end

		if (res_snap_wr_w && (snap_idx >= 6'd27) && (snap_idx <= 6'd29)) begin
			case (snap_idx)
				6'd27: res_mem_w0_q <= snap_wdata;
				6'd28: res_mem_w1_q <= snap_wdata;
				default: res_mem_w2_q <= snap_wdata;
			endcase
		end else if (fast_r2m_setup_w) begin
			res_mem_w0_q <= fast_r2m_w0_w;
			res_mem_w1_q <= fast_r2m_w1_w;
			res_mem_w2_q <= fast_r2m_w2_w;
		end else if (fast_rr_setup_w) begin
			res_mem_w0_q <= {16'd0, fast_rr_sign_w, (fast_mem_fmove_q ? fast_mem_e15_w : fast_rr_e15_w)};
			res_mem_w1_q <= fast_mem_fmove_q ? fast_mem_m64_w[63:32] : fast_rr_m64_w[63:32];
			res_mem_w2_q <= fast_mem_fmove_q ? fast_mem_m64_w[31:0]  : fast_rr_m64_w[31:0];
		end else if (exec_step_w && !fast_loop_q && step2_rnd_int_q) begin
			int_ovf_q    <= int_ovf_comb_w;
			res_mem_w0_q <= res_int_s2_w0_w;
		end else if (res_wr_exec_w && !step2_rnd_int_q) begin
			res_mem_w0_q <= res_pack_w0_w;
			res_mem_w1_q <= res_pack_w1_w;
			res_mem_w2_q <= res_pack_w2_w;
		end
	end

	wire snap_wr_w      = !abort && snap_freeze && snap_we;
	wire snap_wr_sub0_w = snap_wr_w && (snap_sub == 2'd0);

	// -----------------------------------------------------------------------
	// 1. Sequencer Control & Call Stack (ret_stack_ram M10K)
	// -----------------------------------------------------------------------
	wire [6:0] ret_raddr_w = snap_freeze ? {4'd0, ret_base_q + snap_idx[4:2]} : {4'd0, ret_base_q + 3'd1};
	always @(posedge clk) begin
		ret_ram_q <= ret_stack_ram[ret_raddr_w];
		if (snap_wr_sub0_w && (snap_idx <= 6'd23) && (snap_idx[1:0] == 2'd3) && (snap_idx[4:2] != 3'd0))
			ret_stack_ram[{4'd0, snap_idx[4:2]}] <= snap_wdata[24:14];
		else if (substep_advance_w && !fast_loop_q && (urom_word.seq_op == FSEQ_CALL) && (sp_q < 3'd6))
			ret_stack_ram[{4'd0, ret_base_q}] <= ret_tos_q;
	end

	wire snap_ret_tos_wr_w     = snap_wr_sub0_w && (snap_idx <= 6'd23) && (snap_idx[1:0] == 2'd3) && (snap_idx[4:2] == 3'd0);
	wire snap_wr_27_raddr_w    = snap_wr_sub0_w && (snap_idx == 6'd27) && !res_mem_valid_q;
	wire apu_seq_done_w        = substep_advance_w && (urom_word.seq_op == FSEQ_DONE);
	wire apu_seq_step_w        = substep_advance_w && (urom_word.seq_op != FSEQ_DONE);

	// MC68881UM/AD Section 8 Tail Cycle Budget Lookup
	logic [9:0] pacer_init_cnt_w;
	always_comb begin
		logic [9:0] op_tail_w, fmt_delta_w, post_clks_w, raw_target_w;
		case (cmd_opmode[6:0])
			7'h00: op_tail_w = 10'd4;    // FMOVE
			7'h1F: op_tail_w = 10'd14;   // FGETMAN
			7'h38,
			7'h3A: op_tail_w = 10'd16;   // FCMP / FTST (17 + 16 = 33)
			7'h18,
			7'h1A: op_tail_w = 10'd18;   // FABS / FNEG (17 + 18 = 35)
			7'h26: op_tail_w = 10'd24;   // FSCALE
			7'h1E: op_tail_w = 10'd28;   // FGETEXP
			7'h01,
			7'h03: op_tail_w = 10'd38;   // FINT / FINTRZ
			7'h22,
			7'h27,
			7'h28: op_tail_w = 10'd39;   // FADD / FSGLMUL / FSUB (17 + 39 = 56)
			7'h24: op_tail_w = 10'd57;   // FSGLDIV (17 + 57 = 74)
			7'h23: op_tail_w = 10'd59;   // FMUL (17 + 59 = 76)
			7'h20: op_tail_w = 10'd91;   // FDIV (17 + 91 = 108)
			7'h04: op_tail_w = 10'd93;   // FSQRT (17 + 93 = 110)
			7'h0E,
			7'h1D: op_tail_w = 10'd377;  // FSIN / FCOS (17 + 377 = 394)
			7'h0A: op_tail_w = 10'd389;  // FATAN (17 + 389 = 406)
			7'h30, 7'h31, 7'h32, 7'h33,
			7'h34, 7'h35, 7'h36, 7'h37:
			       op_tail_w = 10'd437;  // FSINCOS
			7'h0F: op_tail_w = 10'd459;  // FTAN
			7'h10: op_tail_w = 10'd483;  // FETOX (17 + 483 = 500)
			7'h14: op_tail_w = 10'd511;  // FLOGN
			7'h08: op_tail_w = 10'd531;  // FETOXM1
			7'h1C: op_tail_w = 10'd539;  // FACOS
			7'h11,
			7'h12: op_tail_w = 10'd553;  // FTWOTOX / FTENTOX
			7'h06: op_tail_w = 10'd557;  // FLOGNP1
			7'h0C,
			7'h15,
			7'h16: op_tail_w = 10'd567;  // FASIN / FLOG10 / FLOG2
			7'h19: op_tail_w = 10'd593;  // FCOSH
			7'h09: op_tail_w = 10'd647;  // FTANH
			7'h02: op_tail_w = 10'd673;  // FSINH
			7'h0D: op_tail_w = 10'd679;  // FATANH
			default: op_tail_w = 10'd0;
		endcase
		if (cmd_kind == FPU_CMD_FMOVECR)
			op_tail_w = 10'd12;

		case (cmd_fmt)
			FMT_EXT:    fmt_delta_w = (cmd_opmode[6:0] == 7'h00) ? 10'd5 : 10'd4;
			FMT_SINGLE: fmt_delta_w = (cmd_opmode[6:0] == 7'h00) ? 10'd12 : 10'd8;
			FMT_DOUBLE: fmt_delta_w = (cmd_opmode[6:0] == 7'h00) ? 10'd9 : 10'd6;
			FMT_LONG,
			FMT_WORD,
			FMT_BYTE:   fmt_delta_w = 10'd16;
			default:    fmt_delta_w = 10'd0;
		endcase

		post_clks_w = (fast_fmovecr_launch_w || fast_fmove_rr_launch_w || fast_mem_fmove_launch_w || fast_r2m_launch_w ||
		               (cmd_opmode == 7'h38) || (cmd_opmode == 7'h3A)) ? 10'd4
		            : (cmd_is_fsincos ? 10'd13 : 10'd5);

		if (cmd_kind == FPU_CMD_REG_TO_MEM) begin
			raw_target_w = !fast_r2m_launch_w        ? 10'd0
			             : (cmd_fmt == FMT_SINGLE)   ? 10'd10
			             : (cmd_fmt == FMT_DOUBLE)   ? 10'd9
			             : ((cmd_fmt == FMT_LONG) || (cmd_fmt == FMT_WORD) || (cmd_fmt == FMT_BYTE)) ? 10'd32
			             : 10'd0;
		end else if ((cmd_kind == FPU_CMD_MEM_OP) || (cmd_kind == FPU_CMD_FTST_MEM)) begin
			raw_target_w = cmd_from_cu
			             ? ((op_tail_w > 10'd4) ? (op_tail_w - 10'd4) : 10'd0)
			             : (op_tail_w + fmt_delta_w);
		end else begin
			raw_target_w = op_tail_w + (cmd_from_cu ? 10'd0 : (fpcr_exc_en_zero ? 10'd10 : 10'd8));
		end
		pacer_init_cnt_w = (raw_target_w > post_clks_w) ? (raw_target_w - post_clks_w) : 10'd0;
	end

	always_ff @(posedge clk) begin
		if (reset || abort) begin
			state_q         <= APU_IDLE;
			busy_q          <= 1'b0;
			apu_done        <= 1'b0;
			apu_dst_mask    <= 8'h00;
			t_written_q     <= 1'b0;
			fast_fmovecr_q   <= 1'b0;
			fast_fmove_rr_q  <= 1'b0;
			fast_mem_fmove_q <= 1'b0;
			fast_r2m_q       <= 1'b0;
			snap_armed_q     <= 1'b0;
			apu_tail_cnt_q   <= 10'd0;
		end else if (snap_freeze) begin
			apu_done         <= 1'b0;
			fast_fmove_rr_q  <= 1'b0;
			fast_mem_fmove_q <= 1'b0;
			fast_r2m_q       <= 1'b0;
			apu_tail_cnt_q   <= 10'd0;
			state_q          <= busy_q ? APU_FETCH : APU_IDLE;
			if (!abort && snap_we && (snap_idx == 6'd31)) begin
				busy_q  <= snap_wdata[31];
				state_q <= snap_wdata[31] ? APU_FETCH : APU_IDLE;
			end
			if (!abort && snap_we && (snap_idx == 6'd33)) begin
				snap_armed_q <= snap_wdata[20];
			end
			if (snap_ring_shift_w) apu_dst_mask <= snap_ring2_next_w[17:10];
		end else if (state_q == APU_IDLE) begin
			apu_done <= 1'b0;
			if (cmd_valid) begin
				busy_q           <= 1'b1;
				state_q          <= fast_fmovecr_launch_w ? APU_FETCH : APU_SETUP;
				t_written_q      <= 1'b0;
				snap_armed_q     <= (cmd_kind == FPU_CMD_FMOVECR);
				fast_fmovecr_q   <= fast_fmovecr_launch_w;
				fast_fmove_rr_q  <= fast_fmove_rr_launch_w;
				fast_mem_fmove_q <= fast_mem_fmove_launch_w;
				fast_r2m_q       <= fast_r2m_launch_w;
				apu_tail_cnt_q   <= pacer_init_cnt_w;
				case (cmd_kind)
					FPU_CMD_REG_OP,
					FPU_CMD_MEM_OP:     apu_dst_mask <= ((cmd_opmode == 7'h38) || (cmd_opmode == 7'h3A)) ? 8'h00 : ((8'h01 << cmd_dst_fp) | (cmd_is_fsincos ? (8'h01 << cmd_cos_fp) : 8'h00));
					FPU_CMD_FMOVECR:    apu_dst_mask <= (8'h01 << cmd_dst_fp);
					FPU_CMD_REG_TO_MEM: apu_dst_mask <= (8'h01 << cmd_dst_fp);
					default:            apu_dst_mask <= 8'h00;
				endcase
			end
		end else begin
			if (apu_tail_cnt_q != 10'd0) begin
				if (substep_advance_w && (urom_word.seq_op == FSEQ_DISPATCH) &&
				    (cmd_opmode_q != 7'h00) && (cmd_opmode_q != 7'h18) && (cmd_opmode_q != 7'h1A) &&
				    (cmd_opmode_q != 7'h38) && (cmd_opmode_q != 7'h3A) &&
				    ((is_monadic_op_w ? (cls_b != CLS_NORM) : ((cls_a != CLS_NORM) || (cls_b != CLS_NORM))) ||
				     ((cmd_opmode_q == 7'h04) && sign_b))) begin
					apu_tail_cnt_q <= 10'd0;
				end else begin
					apu_tail_cnt_q <= apu_tail_cnt_q - 10'd1;
				end
			end

			if (state_q == APU_FETCH) begin
				apu_done <= 1'b0;
				state_q  <= APU_SETUP;
			end else if (state_q == APU_SETUP) begin
				apu_done <= 1'b0;
				if ((fast_fmove_rr_q || fast_mem_fmove_q) && !fast_rr_ok_w) begin
					fast_fmove_rr_q  <= 1'b0;
					fast_mem_fmove_q <= 1'b0;
				end
				if (fast_r2m_q && !fast_r2m_ok_w) begin
					fast_r2m_q     <= 1'b0;
					apu_tail_cnt_q <= 10'd0;
				end
				if (!tail_hold_w && (fast_fmovecr_q || fast_rr_ok_w || fast_r2m_ok_w || !short_op_w))
					state_q <= APU_EXEC;
			end else if (fast_imm_op_q) begin
				fast_fmovecr_q   <= 1'b0;
				fast_fmove_rr_q  <= 1'b0;
				fast_mem_fmove_q <= 1'b0;
				fast_r2m_q       <= 1'b0;
				busy_q           <= 1'b0;
				apu_done         <= 1'b1;
				apu_dst_mask     <= 8'h00;
				state_q          <= APU_IDLE;
			end else begin
				apu_done <= 1'b0;
				if (!exec_fin_w) state_q <= APU_EXEC;
			end
		end
		if (!reset && !abort && !snap_freeze && substep_advance_w) begin
			if (apu_seq_done_w) begin
				busy_q       <= 1'b0;
				apu_done     <= 1'b1;
				apu_dst_mask <= 8'h00;
				state_q      <= APU_IDLE;
			end else begin
				state_q <= (!fmod_fast_q && (upc_next == upc_pred_w)) ? APU_SETUP : APU_FETCH;
			end
			if (!fast_loop_q && (urom_ctrl.is_write_t0 || urom_ctrl.is_write_t1))
				t_written_q <= 1'b1;
			if ((urom_word.seq_op == FSEQ_DISPATCH) || ((cmd_kind_q == FPU_CMD_REG_TO_MEM) && (urom_ctrl.apu_grp == GRP_LOAD_RA)))
				snap_armed_q <= 1'b1;
		end
	end

	always_ff @(posedge clk) begin
		if (reset || abort) begin
			upc_q      <= 11'd0;
			sp_q       <= 3'd0;
			ret_base_q <= 3'd0;
			ret_tos_q  <= 11'd0;
			ret_wait_q <= 1'b0;
		end else if (snap_freeze) begin
			ret_wait_q <= 1'b0;
			if (snap_ret_tos_wr_w) begin
				ret_tos_q  <= snap_wdata[24:14];
				ret_base_q <= 3'd0;
			end
			if (snap_ring_shift_w) begin
				sp_q  <= snap_ring2_next_w[9:7];
				upc_q <= snap_ring3_next_w[10:0];
			end
		end else if (cmd_launch_w) begin
			upc_q      <= launch_upc_w;
			sp_q       <= 3'd0;
			ret_base_q <= 3'd0;
			ret_tos_q  <= 11'd0;
			ret_wait_q <= 1'b0;
		end else begin
			ret_wait_q <= 1'b0;
			if (substep_advance_w) begin
				upc_q <= upc_next;
				if (apu_seq_step_w) begin
					if ((urom_word.seq_op == FSEQ_CALL) && (sp_q < 3'd6)) begin
						ret_tos_q  <= upc_p1_w;
						ret_base_q <= ret_base_q - 3'd1;
						sp_q       <= sp_q + 3'd1;
						ret_wait_q <= 1'b1;
					end else if (urom_word.seq_op == FSEQ_RET) begin
						ret_tos_q  <= ret_ram_q;
						ret_base_q <= ret_base_q + 3'd1;
						ret_wait_q <= 1'b1;
						if (sp_q > 3'd0) sp_q <= sp_q - 3'd1;
					end
				end
			end
		end
	end

	logic       loop_cnt_we_w;
	logic [6:0] loop_cnt_next_w;
	always_comb begin
		loop_cnt_we_w   = 1'b0;
		loop_cnt_next_w = loop_cnt_q;
		if (snap_freeze) begin
			if (snap_ring_shift_w) begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = snap_ring2_next_w[6:0]; end
		end else if (exec_step_w && (mul_fast_done_w || div_fast_done_w || sqrt_fast_done_w)) begin
			loop_cnt_we_w   = 1'b1;
			loop_cnt_next_w = 7'd0;
		end else if (exec_step_w && (cordic_fast_q && cordic_ph_q && !cordic_fast_done_w)) begin
			loop_cnt_we_w   = 1'b1;
			loop_cnt_next_w = loop_cnt_q - 7'd1;
		end else if (substep_advance_w && !fast_loop_q) begin
			case (urom_ctrl.s0.loop_act)
				3'd1: begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = (urom_word.imm12[1] == 1'b0) ? 7'd73 : 7'd75; end
				3'd2: begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = 7'd63; end
				3'd3: if (!bcd_unp_spec_w) begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = 7'd16 - {2'd0, bcd_tz_nib_q}; end
				3'd4: if (bcd_pr_done_w) begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = 7'd56; end
				3'd5: begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = 7'd56; end
				3'd6: begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = 7'd75; end
				default: if (mul_zskip_w || (urom_word.seq_op == FSEQ_LOOP && (loop_cnt_q != 7'd0))) begin
					loop_cnt_we_w   = 1'b1;
					loop_cnt_next_w = loop_cnt_q - (mul_zskip_w ? (mul_zskip_c8_w ? 7'd8 : 7'd5) : 7'd1);
				end
			endcase
		end
	end

	always_ff @(posedge clk) begin
		if (reset) begin
			apu_raddr_a_q <= 8'd0;
			apu_raddr_b_q <= 8'd0;
			loop_cnt_q    <= 7'd0;
		end else begin
			if (loop_cnt_we_w) loop_cnt_q <= loop_cnt_next_w;
			if (snap_freeze) begin
				if (snap_wr_27_raddr_w) {apu_raddr_a_q, apu_raddr_b_q} <= snap_wdata[31:16];
			end else if (cmd_launch_w) begin
				apu_raddr_a_q <= {5'd0, cmd_dst_fp};
				apu_raddr_b_q <= {5'd0, cmd_src_fp};
			end else if ((state_q == APU_FETCH) && fast_fmovecr_q) begin
				apu_raddr_b_q <= fmovecr_rn_addr;
			end else if ((setup_step_w && cordic_fast_cand_w) || (exec_step_w && cordic_fast_q && cordic_ph_q && (loop_cnt_q != 7'd0))) begin
				apu_raddr_b_q <= cordic_rom_addr_w;
			end else if (substep_advance_w && !fast_loop_q) begin
				apu_raddr_a_q <= raddr_a_comb;
				apu_raddr_b_q <= raddr_b_comb;
			end
		end
	end

	// -----------------------------------------------------------------------
	// 2. Scratch & Working Register Class / Sign / Exponent FFs (A, B, C, Z, W)
	// -----------------------------------------------------------------------
`ifdef VERILATOR
	initial begin
		sign_c = 1'b0; cls_c = CLS_ZERO;
		sign_z = 1'b0; cls_z = CLS_ZERO;
		sign_w = 1'b0; cls_w = CLS_ZERO;
		sign_a = 1'b0; cls_a = CLS_ZERO; exp_a = 17'sd0;
		sign_b = 1'b0; cls_b = CLS_ZERO; exp_b = 17'sd0;
	end
`endif
	wire mov_s_eff_w = (mov_c_w != CLS_QNAN && mov_c_w != CLS_SNAN)
	                 ? (urom_word.imm12[9] ? 1'b0 : (urom_word.imm12[8] ? !mov_s_w : mov_s_w))
	                 : mov_s_w;

	always @(posedge clk) begin
		if (snap_wr_w && (snap_idx == 6'd32)) begin
			{cls_c, cls_z, cls_w, sign_c, sign_z, sign_w} <= snap_wdata[31:20];
		end else if (!snap_freeze && substep_advance_w && !fast_loop_q) begin
			case (urom_ctrl.s0.sc_czw_act)
				3'd1: sign_c <= ld_s_w;
				3'd2: begin
					if (urom_word.imm12[1:0] == 2'd2)      begin sign_c <= 1'b0; cls_c <= CLS_NORM; end
					else if (urom_word.imm12[1:0] == 2'd3) begin sign_z <= 1'b0; cls_z <= CLS_NORM; end
				end
				3'd3: begin
					case (urom_word.imm12[7:4])
						4'd2: begin sign_c <= mov_s_eff_w; cls_c <= mov_c_w; end
						4'd3: begin sign_z <= mov_s_eff_w; cls_z <= mov_c_w; end
						4'd4: begin sign_w <= mov_s_eff_w; cls_w <= mov_c_w; end
						default: ;
					endcase
				end
				3'd4: if (urom_word.imm12[0]) sign_z <= sign_a;
				3'd5: cls_z <= (lzc_q >= 7'd76) ? CLS_ZERO : CLS_NORM;
				3'd6: begin
					case (quad_q)
						2'd1: begin sign_z <= !sign_a; cls_z <= cls_a; end
						2'd2: sign_z <= !sign_z;
						2'd3: begin sign_z <= sign_a; cls_z <= cls_a; end
						default: ;
					endcase
				end
				default: ;
			endcase
		end
	end

	always @(posedge clk) begin
		if (exec_step_w && fmod_fast_w && fmod_done_q) begin
			exp_a <= (!fmod_a_nz_w) ? 17'sd0 : exp_b;
		end else if (snap_ring_shift_w) begin
			exp_a <= $signed(snap_ring4_next_w[16:0]);
		end else if (sgl_dbl_cap_w) begin
			exp_a <= {6'd0, rnd_fp_exp11_w};
		end else if (urom_ctrl.s0.log_exp_we && substep_advance_w) begin
			exp_a <= {17{cmp_m_gt_w}};
		end else if (wb_exp_a_we && !(urom_ctrl.is_ov3 && align_a_gt_b_w) && substep_advance_w) begin
			if (wb_exp_sel == WBE_SQRT)
				exp_a <= exp_a >>> 1;
			else if (wb_exp_sel == WBE_EXPB)
				exp_a <= exp_b;
			else if (wb_exp_sel == WBE_M1)
				exp_a <= (rnd_res_cls == CLS_INF) ? 17'sd16384 : ((rnd_res_cls == CLS_ZERO) ? 17'sd0 : 17'sd16383);
			else if (wb_exp_sel == WBE_FSCALE)
				exp_a <= ((exp_alu18_w[17:15] != 3'b000 && exp_alu18_w[17:15] != 3'b111) ? {{2{exp_alu18_w[17]}}, {15{!exp_alu18_w[17]}}} : exp_alu18_w[16:0]);
			else if (urom_ctrl.ov_is_s26_27 && exp_a_neg_w)
				exp_a <= 17'sd0;
			else
				exp_a <= exp_alu18_w[16:0];
		end
		if (snap_ring_shift_w)
			exp_b <= $signed(snap_ring1_next_w[29:13]);
		else if (wb_exp_b_we && substep_advance_w && !fmod_fast_w && !fast_loop_q && !(urom_ctrl.is_ov3 && align_a_gt_b_w) && !(urom_ctrl.is_load_b_mem && urom_ctrl.is_step2 && b_is_nan_w))
			exp_b <= wb_exp_b_use_a ? exp_a : wb_exp;

		if (snap_wr_w && (snap_idx == 6'd31)) begin
			{cls_a, cls_b, sign_a, sign_b} <= snap_wdata[29:22];
		end else if (!snap_freeze && substep_advance_w && !fast_loop_q) begin
			logic [2:0] ld_cls_w;
			if (ov_cls_a_we) cls_a <= ov_cls_a_val;
			ld_cls_w = (ld_e15_w == 15'h7FFF)
			         ? (!ld_m63_nz_w ? CLS_INF : (ld_m62_w ? CLS_QNAN : CLS_SNAN))
			         : (!ld_m64_nz_w ? CLS_ZERO : CLS_NORM);

			case (urom_ctrl.s0.sign_a_op)
				4'd1:  sign_a <= ld_s_w;
				4'd2:  sign_a <= imm_s_w;
				4'd3:  sign_a <= mov_s_eff_w;
				4'd4:  sign_a <= sign_b;
				4'd5:  if (!align_a_gt_b_w) sign_a <= sign_b;
				4'd6:  if (lzc_ge_76_w) sign_a <= aux_flag_q ? (fpcr_rnd_mode_q == RND_MINF) : sign_a;
				4'd7:  sign_a <= !sign_a;
				4'd8:  sign_a <= r75_q[reg_p_eff_w];
				4'd9:  sign_a <= cw_n_q[23];
				4'd10: sign_a <= w72_q;
				4'd11: if (!a_is_nan_w) sign_a <= sign_a ^ trig_sign_q;
				4'd12: if ((quad_q != 2'd0) || (cls_a != CLS_ZERO)) begin
					logic quad_base_s_w;
					quad_base_s_w = quad_q[0] ? ((quad_q[1] || (cls_z != CLS_ZERO)) ? sign_z : 1'b0) : sign_a;
					sign_a <= (quad_base_s_w ^ quad_q[1]) ^ trig_sign_q;
				end
				4'd13: sign_a <= bcd_sign_q;
				4'd14: sign_a <= sign_a ^ sign_b;
				4'd15: begin
					if (urom_ctrl.is_getexp)
						sign_a <= exp_b[16];
					else if (!urom_ctrl.is_cw_split_n || (cls_a == CLS_ZERO || exp_a_lt_m1_w || (exp_a_eq_m1_w && !manta_nz_lo75_w)))
						sign_a <= 1'b0;
				end
				default: ;
			endcase

			case (urom_ctrl.s0.cls_a_op)
				4'd1:  cls_a <= ld_cls_w;
				4'd2:  cls_a <= imm_c_w;
				4'd3:  cls_a <= urom_ctrl.s0.wb_m_set_qnan_b ? CLS_QNAN : mov_c_w;
				4'd4:  cls_a <= cls_b;
				4'd5:  if (lzc_ge_76_w) cls_a <= CLS_ZERO;
				4'd6:  if (manta_zero_w) cls_a <= CLS_ZERO;
				4'd7:  cls_a <= CLS_NORM;
				4'd8: begin
					if (cls_a == CLS_ZERO || exp_a_lt_m1_w) cls_a <= CLS_ZERO;
					else if (exp_a_eq_m1_w) cls_a <= manta_nz_lo75_w ? CLS_NORM : CLS_ZERO;
				end
				4'd9:  cls_a <= (lzc_q >= 7'd76) ? CLS_ZERO : CLS_NORM;
				4'd10: if (quad_q[0]) cls_a <= cls_z;
				4'd11: if (!rnd_need_renorm) cls_a <= rnd_res_cls;
				4'd12: cls_a <= fmovecr_is_zero_w ? CLS_ZERO : CLS_NORM;
				4'd13: cls_a <= (lzc_q >= 7'd86) ? CLS_ZERO : CLS_NORM;
				4'd14: cls_a <= (cw_n_q == 24'sd0) ? CLS_ZERO : CLS_NORM;
				4'd15: if (lzc_q < 7'd76) cls_a <= CLS_NORM;
				default: ;
			endcase

			case (urom_ctrl.s0.sign_b_op)
				3'd1: sign_b <= ld_s_w;
				3'd2: if (!(cmd_fmt_q == FMT_PACKED || cmd_fmt_q == FMT_PACKDY)) sign_b <= mem_unpack_s;
				3'd3: sign_b <= imm_s_w;
				3'd4: sign_b <= mov_s_eff_w;
				3'd5: sign_b <= sign_a;
				3'd6: sign_b <= 1'b0;
				3'd7: if (bcd_unp_nan_w || bcd_unp_zero_w) sign_b <= cmd_mem_hi32_q[31];
				default: ;
			endcase

			case (urom_ctrl.s0.cls_b_op)
				3'd1: cls_b <= ld_cls_w;
				3'd2: if (!(cmd_fmt_q == FMT_PACKED || cmd_fmt_q == FMT_PACKDY)) cls_b <= mem_unpack_cls;
				3'd3: cls_b <= imm_c_w;
				3'd4: cls_b <= mov_c_w;
				3'd5: cls_b <= cls_a;
				3'd6: if (!(urom_ctrl.is_load_b_mem && urom_ctrl.is_step2 && b_is_nan_w)) cls_b <= lzc_ge_76_w ? CLS_ZERO : CLS_NORM;
				3'd7: begin
					if (urom_ctrl.is_bcd_unp_init) begin
						if (bcd_unp_nan_w)
							cls_b <= bcd_unp_zero_w ? CLS_INF : (cmd_w1_b30_q ? CLS_QNAN : CLS_SNAN);
						else if (bcd_unp_zero_w)
							cls_b <= CLS_ZERO;
					end else begin
						cls_b <= CLS_NORM;
					end
				end
				default: ;
			endcase

			case (urom_word.exp_op)
				EXP_A_ABS: if (cls_a != CLS_QNAN && cls_a != CLS_SNAN) sign_a <= 1'b0;
				EXP_A_NEG: if (cls_a != CLS_QNAN && cls_a != CLS_SNAN) sign_a <= !sign_a;
				EXP_B_ABS: if (cls_b != CLS_QNAN && cls_b != CLS_SNAN) sign_b <= 1'b0;
				EXP_B_NEG: if (cls_b != CLS_QNAN && cls_b != CLS_SNAN) sign_b <= !sign_b;
				default: ;
			endcase
		end
	end

	// -----------------------------------------------------------------------
	// 3. Architectural Result Flags & Valid FFs
	// -----------------------------------------------------------------------
	always_ff @(posedge clk) begin
		if (reset) begin
			res_cc <= 4'd0; res_cc_we <= 1'b0; res_quot <= 8'd0; res_quot_we <= 1'b0;
			res_exc <= 8'd0; res_aexc <= 5'd0; res_mem_valid_q <= 1'b0;
		end else if (abort) begin
			res_mem_valid_q <= 1'b0;
		end else if (snap_wr_w) begin
			if (snap_sub == 2'd0) begin
				case (snap_idx)
					6'd0:  res_exc  <= snap_wdata[31:24];
					6'd1:  res_cc   <= snap_wdata[27:24];
					6'd3:  {res_cc_we, res_quot_we} <= snap_wdata[26:25];
					6'd4:  res_aexc <= snap_wdata[28:24];
					6'd8:  res_quot <= snap_wdata[31:24];
					6'd11: res_mem_valid_q <= snap_wdata[25];
					default: ;
				endcase
			end
		end else if (cmd_launch_w) begin
			res_mem_valid_q <= 1'b0; res_exc <= 8'd0; res_aexc <= 5'd0;
			res_cc <= 4'd0; res_cc_we <= 1'b0; res_quot <= 8'd0; res_quot_we <= 1'b0;
		end else if (fast_fmovecr_setup_w) begin
			res_cc    <= {1'b0, fmovecr_is_zero_w, 2'b00};
			res_cc_we <= 1'b1;
			res_exc   <= {6'd0, |fmovecr_gs, 1'b0};
			res_aexc  <= {4'd0, |fmovecr_gs};
		end else if (fast_r2m_setup_w) begin
			res_mem_valid_q <= 1'b1;
			res_exc         <= fast_r2m_inex_w ? (8'd1 << EXC_INEX2) : 8'd0;
			res_aexc        <= fast_r2m_inex_w ? (5'd1 << AEXC_INEX) : 5'd0;
		end else if (fast_rr_setup_w) begin
			res_cc    <= {fast_rr_sign_w,
			              (fast_mem_fmove_q ? fast_mem_zero_w : fast_rr_zero_w),
			              (fast_mem_fmove_q ? fast_mem_inf_w  : fast_rr_inf_w),
			              (fast_mem_fmove_q ? fast_mem_qnan_w : fast_rr_qnan_w)};
			res_cc_we <= 1'b1;
			res_exc   <= 8'd0;
			res_aexc  <= 5'd0;
		end else if (substep_advance_w && !fast_loop_q) begin
			if (ov_exc_snan_rnd) res_exc[EXC_SNAN]  <= 1'b1;
			if (ov_exc_inex2)    res_exc[EXC_INEX2] <= 1'b1;

			case (urom_ctrl.s0.res_act)
				4'd1: begin
					logic cmp_nan_w, cmp_z_w, cmp_n_w;
					cmp_nan_w = a_is_nan_w || b_is_nan_w;
					cmp_z_w   = !cmp_nan_w && (
					    (cls_a == CLS_ZERO && cls_b == CLS_ZERO) ||
					    (cls_a == CLS_INF  && cls_b == CLS_INF  && sign_a == sign_b) ||
					    (cls_a == CLS_NORM && cls_b == CLS_NORM && sign_a == sign_b && cmp_eq_w));
					cmp_n_w   = cmp_nan_w ? (a_is_nan_w ? sign_a : sign_b)
					          : ((cls_a == CLS_INF || cls_b == CLS_INF || cls_a == CLS_ZERO || cls_b == CLS_ZERO || (sign_a != sign_b))
					             ? ((cls_b == CLS_INF && cls_a != CLS_INF) || (cls_a == CLS_ZERO && cls_b != CLS_ZERO) ? !sign_b : sign_a)
					             : (cmp_eq_w ? 1'b0 : (sign_a ? align_a_gt_b_w : !align_a_gt_b_w)));
					if (cls_a == CLS_SNAN || cls_b == CLS_SNAN) res_exc[EXC_SNAN] <= 1'b1;
					res_cc <= {cmp_n_w, cmp_z_w, 1'b0, cmp_nan_w};
				end
				4'd2: begin
					if (cls_b == CLS_SNAN) res_exc[EXC_SNAN] <= 1'b1;
					res_cc <= {sign_b, (cls_b == CLS_ZERO), (cls_b == CLS_INF), b_is_nan_w};
				end
				4'd3: if (lzc_q >= 7'd76) res_exc[EXC_INEX2] <= 1'b1;
				4'd4: begin
					res_exc <= rnd_res_exc;
					if (rnd_res_exc[EXC_INEX1]) res_aexc[AEXC_INEX] <= 1'b1;
					if (rnd_res_exc[EXC_OVFL]) begin res_aexc[AEXC_OVFL] <= 1'b1; res_aexc[AEXC_INEX] <= 1'b1; end
					if ((rnd_res_cls == CLS_ZERO) && rnd_res_exc[EXC_UNFL]) begin res_aexc[AEXC_UNFL] <= 1'b1; res_aexc[AEXC_INEX] <= 1'b1; end
				end
				4'd5: begin
					if (a_is_nan_w) begin
						if (cls_a == CLS_SNAN) res_exc[EXC_SNAN] <= 1'b1;
						res_mem_valid_q <= 1'b1;
					end else if ((cmd_k_factor_q > 7'sd17) || (cls_a == CLS_INF) || (cls_a == CLS_ZERO)) begin
						if (cmd_k_factor_q > 7'sd17) res_exc[EXC_OPERR] <= 1'b1;
						res_mem_valid_q <= 1'b1;
					end
				end
				4'd6: if (!bcd_pr_kpos_w && bcd_nd_gt17_w) begin
					res_exc[EXC_OPERR] <= 1'b1; res_mem_valid_q <= 1'b1;
				end
				4'd7: begin
					if (!bcd_pr_kpos_w) begin
						if (bcd_pr_p17_w) begin
							if (bcd_pr_ov_w) begin
								res_exc[EXC_OPERR] <= 1'b1; res_exc[EXC_INEX2] <= 1'b0; res_mem_valid_q <= 1'b1;
							end else if (w_b2_b1_q[0]) begin
								res_exc[EXC_INEX2] <= 1'b1;
							end
						end
					end else if (w_b2_b1_q[0]) begin
						res_exc[EXC_INEX2] <= 1'b1;
					end
				end
				4'd8: res_mem_valid_q <= 1'b1;
				4'd9: res_exc <= res_exc | urom_word.imm12[7:0];
				default: ;
			endcase

			if (rnd_fp_active) begin
				if ((urom_ctrl.is_step0 && (cls_a == CLS_NORM)) ||
				    (!urom_ctrl.is_step0 && !urom_ctrl.is_step2 && !urom_ctrl.is_step5)) begin
				end else if (urom_ctrl.is_step2 && rnd_need_renorm) begin
					res_exc <= rnd_res_exc;
				end else begin
					if (rnd_do_fp) begin res_cc <= rnd_res_cc; res_exc <= rnd_res_exc; end
					else           begin res_mem_valid_q <= 1'b1; res_exc <= rnd_res_exc; end
				end
			end else if (rnd_do_mem_fp && urom_ctrl.is_step0) begin
				if (cmd_fmt_q == FMT_EXT) res_mem_valid_q <= 1'b1;
			end else if (rnd_int_active) begin
				if (!(urom_ctrl.is_step0 && (cls_a == CLS_NORM) && exp_a_in_0_31_w) && (urom_ctrl.is_step0 || urom_ctrl.is_step2)) begin
					res_mem_valid_q <= 1'b1; res_exc <= rnd_mem_int_exc;
				end
			end

			case (urom_word.flag_op)
				FLG_CC_WE: res_cc_we <= 1'b1;
				FLG_QUOT_WE: if (cls_a == CLS_NORM || cls_a == CLS_ZERO) begin
					res_quot <= {orig_sign_a_q ^ orig_sign_b_q, q_acc_q[6:0]}; res_quot_we <= 1'b1;
				end
				FLG_CLR_EXC: begin res_exc <= 8'd0; res_aexc <= 5'd0; end
				FLG_FIN_AEXC, FLG_CC_AND_FIN: begin
					logic [7:0] exc_now;
					logic       mem_int_exc_en;
					mem_int_exc_en = (cmd_fmt_q == FMT_BYTE) || (cmd_fmt_q == FMT_WORD) || (cmd_fmt_q == FMT_LONG);
					exc_now = (rnd_do_mem_int && mem_int_exc_en) ? rnd_mem_int_exc : res_exc;
					if (((urom_ctrl.s0.res_act == 4'd1) && (cls_a == CLS_SNAN || cls_b == CLS_SNAN)) ||
					    ((urom_ctrl.s0.res_act == 4'd2) && (cls_b == CLS_SNAN)))
						exc_now[EXC_SNAN] = 1'b1;
					res_aexc[AEXC_IOP]  <= exc_now[EXC_BSUN] || exc_now[EXC_SNAN] || exc_now[EXC_OPERR];
					res_aexc[AEXC_OVFL] <= exc_now[EXC_OVFL];
					res_aexc[AEXC_UNFL] <= exc_now[EXC_UNFL] && (exc_now[EXC_INEX1] || exc_now[EXC_INEX2]);
					res_aexc[AEXC_DZ]   <= exc_now[EXC_DZ];
					res_aexc[AEXC_INEX] <= exc_now[EXC_INEX1] || exc_now[EXC_INEX2] || exc_now[EXC_OVFL];
					if (urom_ctrl.is_cc_and_fin) res_cc_we <= 1'b1;
				end
				default: ;
			endcase
		end
	end

	// -----------------------------------------------------------------------
	// 4. Quotient / Sticky / Aux / Round Flag FFs
	// -----------------------------------------------------------------------
	logic       q_acc_we;
	logic [7:0] q_acc_next_w;
	always_comb begin
		logic [2:0] q_acc_sel;
		q_acc_we = 1'b0; q_acc_sel = 3'd0;
		if (!abort) begin
			if (snap_freeze) begin
				if (snap_ring_shift_w) begin q_acc_we = 1'b1; q_acc_sel = 3'd1; end
			end else if (!cmd_launch_w && !fast_loop_q && substep_advance_w) begin
				case (urom_ctrl.s0.q_acc_op)
					3'd1: begin q_acc_we = 1'b1; q_acc_sel = 3'd0; end
					3'd4: begin q_acc_we = 1'b1; q_acc_sel = 3'd4; end
					default: ;
				endcase
			end
		end
		case (q_acc_sel)
			3'd1:    q_acc_next_w = snap_ring4_next_w[24:17];
			3'd4:    q_acc_next_w = q_acc_q + 8'd1;
			default: q_acc_next_w = 8'd0;
		endcase
	end

	always_ff @(posedge clk) begin
		if (reset) begin
			q_acc_q <= 8'd0; rem_hi_q <= 1'b0; sticky_q <= 1'b0;
			aux_flag_q <= 1'b0; in_frem_q <= 1'b0; div_ge_q <= 1'b0;
			orig_sign_a_q <= 1'b0; orig_sign_b_q <= 1'b0; trig_sign_q <= 1'b0;
			rnd_tiny_q <= 1'b0; rnd_grs_q <= 3'd0;
		end else if (abort) begin
			rnd_tiny_q <= 1'b0;
		end else begin
			if (q_acc_we) q_acc_q <= q_acc_next_w;
			if (snap_ring_shift_w) begin
				rnd_grs_q                                            <= snap_ring4_next_w[31:29];
				{orig_sign_a_q, orig_sign_b_q, rnd_tiny_q, rem_hi_q} <= snap_ring4_next_w[28:25];
			end
			if (snap_wr_w) begin
				if (snap_idx == 6'd31)      {sticky_q, aux_flag_q}             <= snap_wdata[21:20];
				else if (snap_idx == 6'd32) {trig_sign_q, div_ge_q, in_frem_q} <= snap_wdata[19:17];
			end else if (!snap_freeze) begin
				if (exec_step_w && fmod_fast_q && fmod_done_q) begin
					q_acc_q    <= fmod_q_q;
					rem_hi_q   <= fmod_rem_q;
					aux_flag_q <= 1'b1;
				end else if (exec_step_w && (div_fast_done_w || sqrt_fast_done_w)) begin
					div_ge_q <= ds80_last_ge_q;
				end else if (cmd_launch_w) begin
					aux_flag_q <= (cmd_kind == FPU_CMD_FMOVECR);
					sticky_q   <= 1'b0;
					in_frem_q  <= 1'b0;
					rnd_tiny_q <= 1'b0;
				end else if (substep_advance_w && !fast_loop_q) begin
					if (ov_sticky_clr_w) sticky_q  <= 1'b0;
					if (ov_rnd_grs_we)   rnd_grs_q <= ov_rnd_grs_val;

					case (urom_ctrl.s0.aux_op)
						4'd1: aux_flag_q <= (cmd_fmt_q == FMT_PACKED) || (cmd_fmt_q == FMT_PACKDY);
						4'd2: aux_flag_q <= pow10_neg_q || (pow10_idx_q >= 5'd5);
						4'd3: aux_flag_q <= (sign_a != sign_b);
						4'd4: aux_flag_q <= 1'b0;
						4'd5: aux_flag_q <= cmp_e_lt_q;
						4'd6: begin
							case (urom_ctrl.cmp_pred)
								4'd0:  aux_flag_q <= (cls_a != CLS_ZERO) && ((cls_b == CLS_ZERO) || cmp_gt_w);
								4'd1:  aux_flag_q <= (cls_a == CLS_NORM) && cmp_gt_w;
								4'd2:  aux_flag_q <= (cls_a == CLS_ZERO) || cmp_e_lt_q;
								4'd3:  aux_flag_q <= (cls_a == CLS_NORM) && !cmp_e_lt_q;
								4'd4:  aux_flag_q <= (cls_a == CLS_ZERO) || !cmp_gt_w;
								4'd5:  aux_flag_q <= (cls_a == CLS_ZERO) || !align_a_gt_b_w;
								4'd6:  aux_flag_q <= (cls_b == CLS_ZERO);
								4'd7:  aux_flag_q <= cmp_gt_w;
								4'd8:  aux_flag_q <= cmp_eq_w;
								4'd9:  aux_flag_q <= (cls_b == CLS_INF);
								4'd10: aux_flag_q <= b_is_nan_w;
								4'd11: aux_flag_q <= sign_b && cmp_gt_w;
								4'd12: aux_flag_q <= sign_b && cmp_eq_w;
								4'd13: aux_flag_q <= (cls_b == CLS_ZERO) || cmp_e_lt_q || cmp_eq_w;
								4'd14: aux_flag_q <= exp_b_neg_w || exp_b_gt_89_w || (cmp_e_lt_q && sh_sticky);
								default: aux_flag_q <= 1'b0;
							endcase
						end
						4'd7:  aux_flag_q <= trig_sign_q;
						4'd8:  aux_flag_q <= urom_ctrl.aux_mask_z ? (pow10_mask_q[12:1] == 12'd0) : (exp_mlab_rdata == 17'sd0);
						4'd9:  aux_flag_q <= bcd_unp_spec_w;
						4'd10: if (bcd_pack_spec_w) aux_flag_q <= 1'b1;
						4'd11: aux_flag_q <= !((cmd_k_factor_q > 7'sd0) || bcd_nd_le17_w);
						4'd12: if (cmd_k_factor_q <= 7'sd0) aux_flag_q <= 1'b0; else if (exp_a_neg_w || exp_a_ge_57_w) aux_flag_q <= 1'b1;
						4'd13: if (!alu_ge) aux_flag_q <= 1'b1;
						4'd14: aux_flag_q <= alu_ge;
						4'd15: begin
							if (cmd_k_factor_q <= 7'sd0) begin
								if (pow10_idx_q == 5'd17) aux_flag_q <= (w_b2_b1_q[1] || alu_ge);
							end else aux_flag_q <= 1'b0;
						end
						default: ;
					endcase

					case (urom_ctrl.s0.sticky_op)
						4'd1: sticky_q <= fmovecr_is_zero_w ? 1'b0 : fmovecr_gs[0];
						4'd2: sticky_q <= 1'b1;
						4'd3: sticky_q <= sh_sticky || sh_out9_nz_w;
						4'd4: begin
							if (!aux_flag_q && alu_bit86)                   sticky_q <= sticky_q || alu_b10_w;
							else if (aux_flag_q && sticky_q && alu_zero_76) sticky_q <= 1'b0;
						end
						4'd5: if (!rem_hi_q && manta_zero_w) sticky_q <= 1'b0;
						4'd6: if (lzc_ge_76_w) sticky_q <= 1'b0;
						4'd7: sticky_q <= urom_ctrl.sticky_clr_bit ? 1'b0 : (sticky_q || reg_nz86_w[reg_q_eff_w]);
						4'd8: sticky_q <= c75_q ? reg_nz86_w[reg_p_eff_w]
						                        : (alu_ge ? !alu_zero_76 : reg_nz86_w[reg_p_eff_w]);
						4'd9:  sticky_q <= reg_nz86_w[reg_p_eff_w];
						4'd10: if (lzc_q < 7'd86) sticky_q <= 1'b1;
						4'd11: if (!(cls_a == CLS_ZERO || exp_a_lt_m1_w || exp_a_eq_m1_w))
							sticky_q <= sh_62_60_w[2] && (sh_62_60_w[3] || sh_62_60_w[1] || sh_62_60_w[0] || sh_nz_c1_w || sh_nz_c0_w || sh_sticky);
						4'd12: sticky_q <= alu_bit32_w;
						4'd13: sticky_q <= reg_nz86_w[6];
						4'd14: begin
							if (cls_a != CLS_NORM) sticky_q <= 1'b0;
							else begin
								rnd_tiny_q <= 1'b1;
								sticky_q   <= sticky_q || bcd_inex_q || exp_a_lt_rnd_sub_w || sh_sticky || sh_out9_nz_w;
							end
						end
						4'd15: if (!urom_ctrl.is_bcd_unp_init || !bcd_unp_spec_w) sticky_q <= 1'b0;
						default: ;
					endcase

					case (urom_ctrl.s0.rem_hi_op)
						3'd1: rem_hi_q <= 1'b0;
						3'd2: rem_hi_q <= !aux_flag_q && alu_bit86;
						3'd4: rem_hi_q <= w72_q;
						3'd5: rem_hi_q <= alu_bit86;
						default: ;
					endcase

					if (urom_ctrl.s0.div_ge_we) div_ge_q <= alu_ge;
					if (urom_ctrl.s0.trig_sign_op == 2'd1) trig_sign_q <= sign_b;
					if (urom_ctrl.s0.frem_init_en) begin
						in_frem_q     <= urom_word.imm12[0];
						orig_sign_a_q <= sign_a;
						orig_sign_b_q <= sign_b;
					end
					if (urom_ctrl.s0.inex_set_op && (!urom_word.imm12[9] || (cls_a == CLS_NORM)))
						sticky_q <= 1'b1;
					if (urom_ctrl.is_fast_exp_step) begin
						aux_flag_q <= !exp_alu18_w[17] && (exp_alu18_w != 18'd0);
						rnd_tiny_q <= 1'b0;
					end
					if (urom_ctrl.is_bcd_fin_step)
						aux_flag_q <= !exp_alu24_w[23];
					if (urom_ctrl.s0.rnd_tiny_clr && ((urom_ctrl.step_id == 4'd5) || !rnd_need_renorm)) begin
						rnd_tiny_q <= 1'b0;
						sticky_q   <= 1'b0;
					end

					if ((urom_ctrl.apu_grp == GRP_BCD_PACK_RND) && (urom_ctrl.step_id == 4'd2))
						rem_hi_q <= bcd_inc_d_w;
					if (sgl_dbl_cap_w) begin
						aux_flag_q    <= !rnd_use_ext64_w && rnd_e_ovfl_w && (rnd_res_cls == CLS_NORM);
						div_ge_q      <= rnd_use_ext64_w;
						orig_sign_a_q <= !rnd_use_ext64_w && (rnd_res_cls != CLS_NORM);
						orig_sign_b_q <= a_is_nan_w && rnd_qnan_msb_or_w;
					end

					if (rnd_fp_active) begin
						if ((urom_ctrl.step_id == 4'd0) && (cls_a == CLS_NORM)) begin
							rnd_tiny_q <= 1'b1;
							sticky_q   <= sticky_q || exp_a_lt_rnd_sub_w || sh_sticky || sh_out9_nz_w;
						end else if (!((urom_ctrl.step_id == 4'd1) || (urom_ctrl.step_id == 4'd7) || (urom_ctrl.step_id == 4'd3) || (urom_ctrl.step_id == 4'd4) ||
						               ((urom_ctrl.step_id == 4'd2) && rnd_need_renorm))) begin
							rnd_tiny_q <= 1'b0;
						end
					end else if (rnd_int_active && (urom_ctrl.step_id == 4'd0) && (cls_a == CLS_NORM) && exp_a_in_0_31_w) begin
						rnd_grs_q <= {sh_grs3_w[2:1], (sh_sticky || sh_grs3_w[0])};
					end
				end
			end
		end
	end

	// -----------------------------------------------------------------------
	// 5. CORDIC, Pow10 & BCD Loop Iteration State FFs
	// -----------------------------------------------------------------------
`ifdef VERILATOR
	initial begin
		cordic_idx_q = 7'd0; cordic_mode_q = 2'd0; cordic_repeat_q = 1'b0; cordic_sigma_q = 1'b0;
		pow10_idx_q = 5'd0; pow10_neg_q = 1'b0; pow10_mask_q = 13'd0;
		bcd_ndig_q = 5'd0; bcd_sign_q = 1'b0; bcd_inex_q = 1'b0;
	end
`endif
	logic       bcd_ndig_we_w, pow10_idx_we_w;
	logic [4:0] bcd_ndig_next_w, pow10_idx_next_w;
	wire  [4:0] pow10_idx_inc5_w = pow10_idx_q + ((urom_ctrl.s0.iter_act == 4'd6 || (urom_ctrl.s0.iter_act == 4'd9 && !bcd_pr_done_w)) ? 5'h1F : 5'd1);
	always_comb begin
		bcd_ndig_we_w    = 1'b0; bcd_ndig_next_w  = bcd_ndig_q;
		pow10_idx_we_w   = 1'b0; pow10_idx_next_w = pow10_idx_q;
		if (snap_freeze) begin
			if (snap_ring_shift_w) begin
				bcd_ndig_we_w  = 1'b1; bcd_ndig_next_w  = snap_ring0_next_w[28:24];
				pow10_idx_we_w = 1'b1; pow10_idx_next_w = snap_ring3_next_w[24:20];
			end
		end else if (!cmd_launch_w && substep_advance_w && !fast_loop_q) begin
			case (urom_ctrl.s0.iter_act)
				4'd4: begin pow10_idx_we_w = 1'b1; pow10_idx_next_w = 5'd0; end
				4'd5: begin pow10_idx_we_w = 1'b1; pow10_idx_next_w = pow10_idx_inc5_w; end
				4'd7: begin
					if (bcd_pr_kpos_w) begin
						bcd_ndig_we_w = 1'b1; bcd_ndig_next_w = cmd_k_factor_q[4:0];
					end else if (bcd_nd_le17_w) begin
						bcd_ndig_we_w = 1'b1; bcd_ndig_next_w = bcd_nd_lt1_w ? 5'd1 : bcd_nd_s_w[4:0];
					end
				end
				4'd8: begin pow10_idx_we_w = 1'b1; pow10_idx_next_w = !bcd_pr_kpos_w ? 5'd17 : bcd_ndig_q; end
				4'd9: if (!bcd_pr_kpos_w) begin
					if (bcd_pr_done_w) begin
						if (!(bcd_pr_p17_w && bcd_pr_ov_w)) begin
							bcd_ndig_we_w   = 1'b1;
							bcd_ndig_next_w = (!bcd_pr_p17_w && alu_ge) ? pow10_idx_inc5_w : 5'd1;
						end
					end else begin
						pow10_idx_we_w   = 1'b1;
						pow10_idx_next_w = pow10_idx_inc5_w;
					end
				end
				default: ;
			endcase
		end
	end

	logic        cordic_idx_we_w, pow10_mask_we_w;
	logic  [6:0] cordic_idx_next_w;
	logic [12:0] pow10_mask_next_w;
	always_comb begin
		cordic_idx_we_w = 1'b0; cordic_idx_next_w = cordic_idx_q;
		pow10_mask_we_w = 1'b0; pow10_mask_next_w = pow10_mask_q;
		if (snap_freeze) begin
			if (snap_ring_shift_w) begin
				cordic_idx_we_w = 1'b1; cordic_idx_next_w = snap_ring3_next_w[31:25];
				pow10_mask_we_w = 1'b1; pow10_mask_next_w = snap_ring2_next_w[30:18];
			end
		end else if (!cmd_launch_w && exec_step_w && cordic_fast_q && cordic_ph_q) begin
			cordic_idx_we_w   = 1'b1;
			cordic_idx_next_w = cordic_next_idx_w;
		end else if (!cmd_launch_w && substep_advance_w && !fast_loop_q) begin
			case (urom_ctrl.s0.iter_act)
				4'd1: begin cordic_idx_we_w = 1'b1; cordic_idx_next_w = (urom_word.imm12[1] == 1'b0) ? 7'd0 : 7'd1; end
				4'd3: if (!(cordic_mode_q[1] && !cordic_repeat_q &&
				           ((cordic_idx_q == 7'd4) || (cordic_idx_q == 7'd13) || (cordic_idx_q == 7'd40)))) begin
					cordic_idx_we_w   = 1'b1;
					cordic_idx_next_w = cordic_idx_q + 7'd1;
				end
				4'd4: begin
					pow10_mask_we_w   = 1'b1;
					pow10_mask_next_w = exp_alu_abs13_w;
				end
				4'd5: begin
					pow10_mask_we_w   = 1'b1;
					pow10_mask_next_w = {1'b0, pow10_mask_q[12:1]};
				end
				default: ;
			endcase
		end
	end

	always @(posedge clk) begin
		if (bcd_ndig_we_w)   bcd_ndig_q   <= bcd_ndig_next_w;
		if (pow10_idx_we_w)  pow10_idx_q  <= pow10_idx_next_w;
		if (cordic_idx_we_w) cordic_idx_q <= cordic_idx_next_w;
		if (pow10_mask_we_w) pow10_mask_q <= pow10_mask_next_w;
		if (snap_ring_shift_w) begin
			bcd_sign_q      <= snap_ring0_next_w[29];
			cordic_mode_q   <= snap_ring1_next_w[31:30];
			cordic_repeat_q <= snap_ring2_next_w[31];
			pow10_neg_q     <= snap_ring3_next_w[19];
			cordic_sigma_q  <= snap_ring3_next_w[11];
		end else if (snap_wr_w && (snap_idx == 6'd33)) begin
			bcd_inex_q <= snap_wdata[19];
		end else if (!snap_freeze && cmd_launch_w) begin
			bcd_inex_q <= 1'b0;
		end else if (!snap_freeze && setup_step_w && cordic_fast_cand_w) begin
			cordic_sigma_q <= cordic_mode_q[0] ? reg_man_q[2][85] : !reg_man_q[3][85];
		end else if (!snap_freeze && exec_step_w && cordic_fast_q && cordic_ph_q) begin
			cordic_repeat_q <= cordic_next_rep_w;
			if (loop_cnt_q != 7'd0)
				cordic_sigma_q <= cordic_mode_q[0] ? alu_sum89_w[85] : !reg_man_q[3][85];
		end else if (substep_advance_w && !fast_loop_q) begin
			case (urom_ctrl.s0.iter_act)
				4'd1: begin
					cordic_mode_q   <= urom_word.imm12[1:0];
					cordic_repeat_q <= 1'b0;
				end
				4'd2: cordic_sigma_q <= cordic_mode_q[0] ? c75_q : !z75_q;
				4'd3: begin
					cordic_repeat_q <= cordic_mode_q[1] && !cordic_repeat_q &&
					                   ((cordic_idx_q == 7'd4) || (cordic_idx_q == 7'd13) || (cordic_idx_q == 7'd40));
				end
				4'd4: pow10_neg_q <= exp_mlab_rdata[16];
				4'd5: begin
					if (urom_word.imm12[1:0] != 2'd0)
						bcd_inex_q <= bcd_inex_q || sticky_q || (pow10_idx_q >= 5'd6);
				end
				4'd6: if (!bcd_unp_spec_w) begin bcd_sign_q <= cmd_mem_hi32_q[31]; bcd_inex_q <= 1'b0; end
				4'd7: bcd_sign_q <= sign_a;
				default: ;
			endcase
		end
	end

	// -----------------------------------------------------------------------
	// 6. Setup->Exec Control Pipeline & Parallel BCD/Scratch Captures
	// -----------------------------------------------------------------------
	logic      bcd_sp1_setup_w, is_bcd_fff_setup_w, is_mov_reg_setup_w;
	wb_m_sel_e wb_m_sel_setup_w;
	logic      wb_cov3_setup_w, wb_cov14_setup_w;

	always_comb begin
		step2_sh_rnd_setup_w  = ((urom_ctrl.wb_ov_mode == 3'd3 && rnd_fp_active) || (urom_ctrl.wb_ov_mode == 3'd4)) && (cls_a == CLS_NORM) &&
		                        (rnd_need_renorm || ((urom_ctrl.wb_ov_mode == 3'd4) && (rnd_res_cls == CLS_NORM)));
		is_mov_reg_setup_w    = urom_ctrl.s0.is_mov_reg_base ||
		                        (urom_ctrl.ov_is_s26_27 && (cls_a == CLS_SNAN)) ||
		                        (urom_ctrl.s0.ov_div_ge && div_ge_q);
		bcd_sp1_setup_w       = urom_ctrl.is_bcd_sp1_b;
		is_bcd_fff_setup_w    = (cmd_mem_hi32_q[29:28] == 2'b11) && (cmd_mem_hi32_q[27:16] == 12'hFFF);
		wb_m_sel_setup_w      = is_mov_reg_setup_w ? WBM_SH_HI
		                      : (bcd_sp1_setup_w ? (bcd_ival_in_range_w ? WBM_SH_HI : WBM_IMM)
		                      : wb_m_sel);
		wb_cov3_setup_w       = rnd_idle_w && !fmod_fast_w && !fmod_wb_w && urom_ctrl.is_ov3;
		wb_cov14_setup_w      = rnd_idle_w && !fmod_fast_w && !fmod_wb_w && urom_ctrl.is_ov14;
		alu_sub_setup_w       = step2_rnd_int_q ? sign_a : alu_sub_comb;
		alu_cin_setup_w       = step2_rnd_int_q ? sign_a : alu_cin_comb;
		sh_right_setup_w      = (is_mov_reg_setup_w || step2_sh_rnd_setup_w) ? 1'b0 : sh_right;
		wb_mask_mode_setup_w  = step2_sh_rnd_setup_w
		                      ? (rnd_mask_sgl_w ? 3'd3 : (rnd_mask_dbl_w ? 3'd2 : 3'd4))
		                      : urom_ctrl.s0.wb_mask_mode_b;
		wb_m_set_qnan_setup_w = urom_ctrl.s0.wb_m_set_qnan_b || (urom_ctrl.ov_is_s26_27 && (cls_a == CLS_SNAN));
		ld_m64_mode_setup_w   = urom_ctrl.is_bcd_unp_init ? ((!is_bcd_fff_setup_w && urom_ctrl.is_step0) ? 2'd1 : 2'd2) : 2'd3;
		begin
			logic rdata_use_76_ex_w;
			rdata_use_76_ex_w   = urom_ctrl.rdata_use_a_ex_b ? (apu_raddr_a_q == 8'd88 || apu_raddr_a_q == 8'd89) : urom_ctrl.is_cordic_z;
			fmovecr_gs1_setup_w = (urom_ctrl.rdata_use_a_ex_b && urom_ctrl.is_fmovecr) ? fmovecr_gs[1] : 1'b0;
			rdata_mode_setup_w  = (!urom_ctrl.rdata_use_a_ex_b && urom_ctrl.is_cordic_z && (cordic_idx_q > 7'd25)) ? 2'd0
			                    : (rdata_use_76_ex_w ? 2'd1 : (urom_ctrl.is_rdata_short ? 2'd2 : 2'd3));
		end
		if (rnd_fp_active || rnd_bcd_active)
			alu_const_sel_setup_w = rnd_inc_bit ? ALUC_RND_INC : ALUC_ZERO;
		else if (rnd_int_active && (urom_ctrl.wb_ov_mode != 3'd5) && !urom_ctrl.is_rnd_int_s2)
			alu_const_sel_setup_w = ALUC_ZERO;
		else if (urom_ctrl.alu_dyn_mode == 3'd3)
			alu_const_sel_setup_w = round_int_inc_eff ? ALUC_ONE : ALUC_ZERO;
		else if (urom_ctrl.is_bcd_pack_s3)
			alu_const_sel_setup_w = rem_hi_q ? ALUC_BIT19 : ALUC_ZERO;
		else
			alu_const_sel_setup_w = urom_ctrl.s0.alu_c_sel;
	end

	assign ld_m64_mode_q    = ld_m64_mode_setup_w;
	assign wb_m_set_qnan_q  = wb_m_set_qnan_setup_w;
	assign wb_cov3_q        = wb_cov3_setup_w;
	assign wb_cov14_q       = wb_cov14_setup_w;
	assign ex_rnd_inc_sgl_q = rnd_inc_sgl_w;
	assign ex_rnd_inc_dbl_q = rnd_inc_dbl_w;
	assign ex_rnd_inc_ext_q = rnd_inc_ext_w;

	// Parallel 16-nibble BCD trailing-zero encoder & 4-digit BCD exponent converter
	logic  [4:0] bcd_tz_comb_w;
	logic [13:0] bcd_e14_comb_w;
	always_comb begin
		logic [63:0] w12_64;
		logic  [3:0] d3, d2, d1, d0;
		w12_64 = {cmd_mem_w1_q, cmd_mem_w2_q};
		bcd_tz_comb_w = 5'd16;
		for (int n = 15; n >= 0; n--) begin
			if (w12_64[n*4 +: 4] != 4'd0)
				bcd_tz_comb_w = 5'(n);
		end
		d3 = cmd_mem_hi32_q[15:12];
		d2 = cmd_mem_hi32_q[27:24];
		d1 = cmd_mem_hi32_q[23:20];
		d0 = cmd_mem_hi32_q[19:16];
		bcd_e14_comb_w = ({d3, 10'd0} - {5'd0, d3, 5'd0} + {7'd0, d3, 3'd0}) +
		                 ({4'd0, d2, 6'd0} + {5'd0, d2, 5'd0} + {8'd0, d2, 2'd0}) +
		                 ({7'd0, d1, 3'd0} + {9'd0, d1, 1'b0}) + {10'd0, d0};
	end

`ifdef VERILATOR
	initial begin
		ph_w75_q = 1'b0; reg_p_sel_q = 3'd0;
		alu_a_sel_q = ALUA_REG_P; alu_b_sel_q = ALUB_REG_Q; alu_const_sel_q = ALUC_ZERO;
		alu_sub_q = 1'b0; alu_cin_q = 1'b0; sh_right_q = 1'b0;
		wb_mask_mode_q = 3'd0; wb_sh_c1_b2_val_q = 1'b0; wb_sh_msb_ov_static_q = 1'b0;
		ex_rnd_fp_bcd_q = 1'b0; ex_bcd_operr_q = 1'b0;
		wb_m_sel_q = WBM_IMM; imm_c10_q = 6'd0; imm_fill_q = 1'b0;
		wb_mem_raw_sel_q = 3'd0; sh_amt_q = 7'd0; lzc_abs24_q = 24'd0;
		sh_fill_bit_q = 1'b0; wb_sh_use_q_q = 1'b0; rdata_mode_q = 2'd0; fmovecr_gs1_q = 1'b0;
		ex_lzc_sel_q = 2'd0; cw_n_op4_q = 1'b0;
		exp_b_zero_q = 1'b1; fmod_a_zero_q = 1'b1;
		cmp_e_gt_q = 1'b0; cmp_e_eq_q = 1'b0; cmp_e_lt_q = 1'b0;
		bcd_e_bin_hi2_q = 2'd0; bcd_tz_nib_q = 5'd0;
		scratch28_q = 28'd0; wb_41_39_q = 3'd0; q_41_39_q = 3'd0;
		neg_exp_inc_setup_q = 1'b0;
		mul_acc104_q = 104'd0; mul_lo26_q = 26'd0;
	end
`endif

	always_ff @(posedge clk) begin
		if (reset) begin
			lzc_q <= 7'd0; fmod_fast_q <= 1'b0; cordic_init_zero_q <= 1'b0;
			mul_fast_q <= 1'b0; mul_step_q <= 2'd0;
			div_fast_q <= 1'b0; sqrt_fast_q <= 1'b0; ds40_cnt_q <= 6'd0; ds_ld_40_q <= 1'b0;
			cordic_fast_q <= 1'b0; cordic_ph_q <= 1'b0;
			wb_a_we_q <= 1'b0; wb_rf_we_base_q <= 1'b0; wb_mem_raw_we_q <= 1'b0;
		end else begin
			if (lzc_we_w) lzc_q <= lzc_cnt;

			if (abort) begin
				lzc_q              <= 7'd0;
				fmod_fast_q        <= 1'b0;
				mul_fast_q         <= 1'b0; mul_step_q <= 2'd0;
				div_fast_q         <= 1'b0; sqrt_fast_q <= 1'b0; ds40_cnt_q <= 6'd0; ds_ld_40_q <= 1'b0;
				cordic_fast_q      <= 1'b0; cordic_ph_q <= 1'b0;
				cordic_init_zero_q <= 1'b0;
			end else if (snap_freeze) begin
				cordic_init_zero_q <= 1'b0;
				mul_fast_q         <= 1'b0; mul_step_q <= 2'd0;
				div_fast_q         <= 1'b0; sqrt_fast_q <= 1'b0; ds40_cnt_q <= 6'd0; ds_ld_40_q <= 1'b0;
				cordic_fast_q      <= 1'b0; cordic_ph_q <= 1'b0;
				if (snap_ring_shift_w) lzc_q <= snap_ring3_next_w[18:12];
				if (snap_we && (snap_idx == 6'd31))
					fmod_fast_q <= snap_wdata[30];
			end else if (cmd_launch_w) begin
				fmod_fast_q        <= 1'b0;
				mul_fast_q         <= 1'b0; mul_step_q <= 2'd0;
				div_fast_q         <= 1'b0; sqrt_fast_q <= 1'b0; ds40_cnt_q <= 6'd0; ds_ld_40_q <= 1'b0;
				cordic_fast_q      <= 1'b0; cordic_ph_q <= 1'b0;
				cordic_init_zero_q <= 1'b0;
			end else if (setup_step_w) begin
				fmod_fast_q        <= fmod_fast_w;
				mul_fast_q         <= mul_fast_cand_w;
				mul_step_q         <= mul_fast_cand_w ? 2'd1 : 2'd0;
				div_fast_q         <= div_fast_cand_w;
				sqrt_fast_q        <= sqrt_fast_cand_w;
				ds_ld_40_q         <= div_fast_cand_w || sqrt_fast_cand_w;
				ds40_cnt_q         <= (div_fast_cand_w && (cmd_opmode_q == 7'h24)) ? 6'd14 : 6'd38;
				cordic_fast_q      <= cordic_fast_cand_w;
				cordic_ph_q        <= 1'b0;
				cordic_init_zero_q <= urom_ctrl.is_cordic_init && (cls_a == CLS_ZERO);
				wb_a_we_q          <= wb_a_we;
				wb_rf_we_base_q    <= wb_rf_we;
				wb_mem_raw_we_q    <= wb_mem_raw_we;
			end else if (exec_step_w) begin
				ds_ld_40_q <= 1'b0;
				if (fmod_fast_q) begin
					if (fmod_done_q) fmod_fast_q <= 1'b0;
				end else if (mul_fast_q) begin
					if (mul_fast_done_w) begin
						mul_fast_q <= 1'b0;
						mul_step_q <= 2'd0;
					end else begin
						mul_step_q <= mul_step_q + 2'd1;
					end
				end else if (div_fast_q) begin
					if (div_fast_done_w) div_fast_q <= 1'b0;
					else                 ds40_cnt_q <= ds40_cnt_q - 6'd1;
				end else if (sqrt_fast_q) begin
					if (sqrt_fast_done_w) sqrt_fast_q <= 1'b0;
					else                  ds40_cnt_q  <= ds40_cnt_q - 6'd1;
				end else if (cordic_fast_q) begin
					if (cordic_fast_done_w) begin
						cordic_fast_q <= 1'b0;
						cordic_ph_q   <= 1'b0;
					end else begin
						cordic_ph_q <= ~cordic_ph_q;
					end
				end else if ((urom_ctrl.s0.misc_act == 2'd1) && (urom_word.imm12[1:0] == 2'd0)) begin
					lzc_q <= exp_alu18_abs76_w;
				end
			end
		end
	end

	always @(posedge clk) begin
		exp_b_zero_q  <= (exp_b == 17'sd0);
		if (setup_step_w) begin
			cw_n_op4_q  <= (urom_ctrl.s0.cw_n_op == 3'd4);
			lzc_abs24_q <= (urom_ctrl.s0.lzc_hi_mode_base == 2'd2) ? {exp_alu18_w[16:0], 7'd0} : exp_alu24_w;
		end
		fmod_a_zero_q <= !fmod_a64_nz_w;
		if (exec_step_w && mul_fast_q && (mul_step_q == 2'd1)) begin
			mul_acc104_q <= mul_row104_w;
		end else if (exec_step_w && mul_fast_q && (mul_step_q == 2'd2)) begin
			mul_lo26_q   <= mul_acc104_q[25:0];
			mul_acc104_q <= mul_sum104_w;
		end

		if (setup_step_w) begin
			logic mul_fin_lsb_w;
			mul_fin_lsb_w         = wb_mul_fin_lsb0 ? 1'b0 : (urom_ctrl.is_div_fin_grp ? div_ge_q : r75_q[reg_q_sel]);
			reg_p_sel_q           <= cordic_fast_cand_w ? 3'd0 : reg_p_sel;
			rdata_mode_q          <= rdata_mode_setup_w;
			fmovecr_gs1_q         <= fmovecr_gs1_setup_w;
			wb_sh_use_q_q         <= cordic_fast_cand_w ? 1'b0 : sh_use_q_w;
			alu_a_sel_q           <= alu_a_sel_setup_w;
			alu_b_sel_q           <= alu_b_sel;
			ex_lzc_sel_q          <= urom_ctrl.lzc_sel;
			wb_m_sel_q            <= wb_m_sel_setup_w;
			case (bcd_sp1_setup_w ? 2'd1 : imm_ov_code)
				2'd1:    begin imm_c10_q <= 6'h00; imm_fill_q <= 1'b0; end
				2'd2:    begin imm_c10_q <= 6'h20; imm_fill_q <= 1'b0; end
				2'd3:    begin imm_c10_q <= 6'h3F; imm_fill_q <= 1'b1; end
				default: begin imm_c10_q <= {urom_ctrl.imm_m_base[3:0], {2{urom_ctrl.imm_m_base[4]}}}; imm_fill_q <= urom_ctrl.imm_m_base[4]; end
			endcase
			wb_sh_c1_b2_val_q     <= (urom_ctrl.s0.sh_c1_b2_mode == 2'd1) ? b_hi2_q[0]
			                       : ((urom_ctrl.s0.sh_c1_b2_mode == 2'd2) ? mul_fin_lsb_w : 1'b0);
			case (urom_ctrl.s0.sh_msb_ov_sel)
				3'd2:    wb_sh_msb_ov_static_q <= ph_aux_q[12];
				3'd3:    wb_sh_msb_ov_static_q <= mul_lo_lsb_q;
				3'd4:    wb_sh_msb_ov_static_q <= ph_w75_q;
				default: wb_sh_msb_ov_static_q <= 1'b1;
			endcase
			wb_mem_raw_sel_q      <= wb_mem_raw_sel;
			alu_const_sel_q       <= alu_const_sel_setup_w;
			alu_sub_q             <= alu_sub_setup_w;
			alu_cin_q             <= alu_cin_setup_w;
			sh_right_q            <= cordic_fast_cand_w ? 1'b1 : sh_right_setup_w;
			wb_mask_mode_q        <= wb_mask_mode_setup_w;
			ex_rnd_fp_bcd_q       <= step2_sh_rnd_setup_w;
			ex_bcd_operr_q        <= rnd_idle_w && urom_ctrl.is_bcd_pack_init && (urom_ctrl.step_id == 4'd7) && (cmd_k_factor_q <= 7'sd0) && bcd_nd_gt17_w;
			sh_amt_q              <= cordic_fast_cand_w ? cordic_idx_q : sh_amt_eff_w;
			sh_fill_bit_q         <= cordic_fast_cand_w ? reg_man_q[0][85] : sh_fill_bit_w;
			if (urom_ctrl.is_step0 || (urom_ctrl.s0.sh_diff_sel == 3'd1)) begin
				cmp_e_gt_q <= cmp_e_gt_w;
				cmp_e_eq_q <= cmp_e_eq_w;
				cmp_e_lt_q <= cmp_e_lt_w;
			end
			if (urom_ctrl.is_bcd_unp_init && (urom_ctrl.step_id == 4'd1))
				bcd_tz_nib_q <= bcd_tz_comb_w;
			if (urom_ctrl.is_load_b_mem) begin
				bcd_e_bin_hi2_q    <= bcd_e14_comb_w[13:12];
				scratch28_q[27:16] <= bcd_e14_comb_w[11:0];
			end
			neg_exp_inc_setup_q   <= neg_exp_inc_w;
		end else if (exec_step_w && cordic_fast_q) begin
			if (cordic_ph_q && (loop_cnt_q != 7'd0)) begin
				sh_fill_bit_q <= reg_man_q[0][85];
				sh_amt_q      <= cordic_next_idx_w;
			end
		end else if (exec_step_w && !fast_loop_q) begin
			if (urom_ctrl.s0.mul_lo_op == 3'd6) begin
				scratch28_q[11:0] <= reg_p88_w[21:10];
			end else begin
				case (urom_ctrl.scratch_cap_mode)
					2'd1:    scratch28_q[15:0] <= alu_sum88_w[41:26];
					2'd2:    scratch28_q[15:0] <= sh_out88_w[15:0];
					2'd3:    scratch28_q[13:0] <= sh_out88_w[79:66];
					default: ;
				endcase
			end
			wb_41_39_q <= wb_m88_w[41:39];
			q_41_39_q  <= reg_q88_w[41:39];
			if (urom_ctrl.s0.misc_act == 2'd2)
				ph_w75_q <= r75_q[4];
		end
		if (substep_advance_w && !fast_loop_q && urom_ctrl.is_bcd_fin_step) begin
			logic [3:0] bcd_fin_nib_w, bcd_fin_inc_w;
			bcd_fin_nib_w = (urom_word.imm12[2:0] == 3'd2) ? {1'b0, scratch28_q[14:12]}
			              : ((urom_word.imm12[2:0] == 3'd3) ? scratch28_q[11:8] : scratch28_q[7:4]);
			bcd_fin_inc_w = bcd_fin_nib_w + 4'd1;
			if (urom_word.imm12[2:0] == 3'd0)
				{scratch28_q[16], scratch28_q[14:4]} <= {cw_n_q[23], 11'd0};
			else if (!exp_alu24_w[23]) begin
				if (urom_word.imm12[2:0] == 3'd2)      scratch28_q[14:12] <= bcd_fin_inc_w[2:0];
				else if (urom_word.imm12[2:0] == 3'd3) scratch28_q[11:8]  <= bcd_fin_inc_w;
				else if (urom_word.imm12[2:0] == 3'd4) scratch28_q[7:4]   <= bcd_fin_inc_w;
			end
		end
		if (snap_mlab_we_w && (snap_idx[4:2] == 3'd4)) begin
			case (snap_byte_cidx_w)
				4'd1: scratch28_q[5:0]   <= snap_wd8_w[7:2];
				4'd2: scratch28_q[13:6]  <= snap_wd8_w;
				4'd3: scratch28_q[21:14] <= snap_wd8_w;
				4'd4: scratch28_q[27:22] <= snap_wd8_w[5:0];
				default: ;
			endcase
		end
	end

	wire _unused_ok = &{1'b0, apu_rdata_a, cmd_is_fsincos_q, cmd_cos_fp_q, cw_n_q[23:17],
		alu_a88_w[87:86], alu_b88_w[87:86], wb_m88_w[87:86], dd_adj68_w[67], snap_cur88_w[87:86],
		alu_sum89_w[87], exp_alu24_w[23:18], exp_alu18_w[17], sign_w, cls_c, cls_w,
		urom_ctrl.is_ph_m2_s4, urom_ctrl.is_addsub_man, urom_ctrl.is_cordic_fin,
		urom_ctrl.cmp_lhs_is_b, urom_ctrl.is_fmod_init, urom_ctrl.is_frem_adj,
		urom_ctrl.is_log_split, urom_ctrl.s0.sh_rd_en, urom_ctrl.is_align_ab,
		urom_ctrl.ov_is_div, urom_ctrl.ov_is_getexp, urom_ctrl.ov_is_s10,
		urom_ctrl.ph_s15_even, urom_ctrl.is_cw_sub_pi2, urom_ctrl.is_load_b_rb,
		urom_ctrl.s0.spec_clr_rf, urom_ctrl.is_nan_force_q, urom_ctrl.is_cordic_y_s1,
		urom_ctrl.is_load_imm, urom_ctrl.mirror_ra_to_rb, urom_ctrl.is_load_c_76,
		urom_ctrl.is_bcd_pack_chk, urom_ctrl.is_pack_sd2, urom_ctrl.cmp_use_const,
		urom_ctrl.is_bcd_pack_fin, urom_ctrl.is_step_ge2, urom_ctrl.is_bcd_sp0_b,
		urom_ctrl.s0.sh_not_bcd_chk, urom_ctrl.s0.sh_need_chk_stk, urom_ctrl.s0.alu_shr1,
		urom_ctrl.bcd_sp0_m, urom_ctrl.is_alu_b_pi2_s1, urom_ctrl.is_alu_a_rnd_m,
		urom_ctrl.alu_wb_ch1, urom_ctrl.is_mul_fin_lzc2,
		mul_sum104_w[103:100], cordic_cz88_w[87:86],
		urom_ctrl.s0.keep_lo10, urom_ctrl.s0.wb_m_mask,
		urom_word.rnd_op, urom_word.spare9};

endmodule
