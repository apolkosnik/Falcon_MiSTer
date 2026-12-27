// Clean-sheet Motorola MC68881/MC68882 FPU shared package.
// Defines architectural constants, unified 128x80b M10K storage indices,
// horizontal microword layout, and CIR BIU <-> APU/Sequencer contracts
// per Motorola MC68881/MC68882 Floating-Point Coprocessor User's Manual (MC68881UM/AD).

package mc68882_pkg;
/* verilator lint_off UNUSEDPARAM */

	// CIR byte offsets (MC68881UM Section 7.2, Figure 7-1)
	localparam logic [4:0]
		CIR_RESPONSE  = 5'h00, // 16-bit R
		CIR_CONTROL   = 5'h02, // 16-bit W
		CIR_SAVE      = 5'h04, // 16-bit R
		CIR_RESTORE   = 5'h06, // 16-bit R/W
		CIR_OPWORD    = 5'h08, // 16-bit W
		CIR_COMMAND   = 5'h0A, // 16-bit W
		CIR_CONDITION = 5'h0E, // 16-bit W
		CIR_OPERAND   = 5'h10, // 32-bit R/W
		CIR_REGSELECT = 5'h14, // 16-bit R
		CIR_INSTADDR  = 5'h18, // 32-bit R/W (FPIAR)
		CIR_OPADDR    = 5'h1C; // 32-bit R/W

	// State frame format words (MC68881UM Section 6.4.2)
	localparam logic [15:0]
		FMT_NULL      = 16'h0000,
		FMT_NOT_READY = 16'h0100,
		FMT_ERR       = 16'h0200,
		FMT_IDLE_881  = 16'h1F18, // 28 bytes  =  7 longwords
		FMT_BUSY_881  = 16'h1FB4, // 180 bytes = 45 longwords
		FMT_IDLE_882  = 16'h1F38, // 56 bytes  = 14 longwords
		FMT_BUSY_882  = 16'h1FD4; // 212 bytes = 53 longwords

	localparam logic [31:0] BUSY_MAGIC_882 = 32'h6888_2B59;
	localparam logic [79:0] FP_RESET_NAN   = 80'h7FFF_FFFF_FFFF_FFFF_FFFF;

	// External operand data formats (command word bits [12:10])
	localparam logic [2:0]
		FMT_LONG   = 3'd0, // .L (32-bit signed integer)
		FMT_SINGLE = 3'd1, // .S (32-bit IEEE single)
		FMT_EXT    = 3'd2, // .X (96-bit extended in memory -> 80-bit internal)
		FMT_PACKED = 3'd3, // .P{#k} (96-bit packed decimal BCD, static k)
		FMT_WORD   = 3'd4, // .W (16-bit signed integer)
		FMT_DOUBLE = 3'd5, // .D (64-bit IEEE double)
		FMT_BYTE   = 3'd6, // .B (8-bit signed integer)
		FMT_PACKDY = 3'd7; // .P{Dn} (96-bit packed decimal BCD, dynamic k)

	// Unified 128 x 80-bit M10K storage address map:
	//   0..7   : FP0..FP7 architectural floating-point data registers
	//   8..31  : T0..T23 microcode scratch registers
	//   32..53 : FMOVECR documented + undocumented silicon ROM constants
	//   54..95 : 76-bit circular & hyperbolic CORDIC angle tables + pi/ln2/log constants
	//   96..127: Binary/BCD powers-of-10 scaling constants
	localparam logic [6:0]
		RF_BASE_FP      = 7'd0,
		RF_BASE_SCRATCH = 7'd8,
		RF_BASE_FMOVECR = 7'd32,
		RF_BASE_CORDIC  = 7'd54,
		RF_BASE_POW10   = 7'd96;

	// CIR BIU -> APU/Sequencer high-level command kind
	typedef enum logic [2:0] {
		FPU_CMD_NONE       = 3'd0,
		FPU_CMD_REG_OP     = 3'd1, // FPm, FPn (or monadic FPn) arithmetic / transcendental
		FPU_CMD_MEM_OP     = 3'd2, // <ea> -> unpack/convert -> arithmetic/FMOVE into FPn
		FPU_CMD_FMOVECR    = 3'd3, // FMOVECR #rom_offset, FPn (rounded to FPCR mode/prec)
		FPU_CMD_REG_TO_MEM = 3'd4, // FMOVE.<fmt> FPn, <ea> (incl. static/dynamic .P BCD)
		FPU_CMD_FTST_MEM   = 3'd5  // FTST.<fmt> <ea> (sets FPSR CC/EXC without modifying FPn)
	} fpu_cmd_kind_e;

	// FPCR rounding mode (FPCR[5:4]) & precision (FPCR[7:6])
	localparam logic [1:0]
		RND_NEAR = 2'b00,
		RND_ZERO = 2'b01,
		RND_MINF = 2'b10,
		RND_PINF = 2'b11;

	localparam logic [1:0]
		PREC_EXT = 2'b00,
		PREC_SGL = 2'b01,
		PREC_DBL = 2'b10,
		PREC_RSV = 2'b11;

	// FPSR exception status byte bit indices (FPSR[15:8] & FPCR[15:8])
	localparam int
		EXC_INEX1 = 0, // Decimal input inexact
		EXC_INEX2 = 1, // Floating-point rounding inexact
		EXC_DZ    = 2, // Divide by zero
		EXC_UNFL  = 3, // Underflow
		EXC_OVFL  = 4, // Overflow
		EXC_OPERR = 5, // Operand error
		EXC_SNAN  = 6, // Signaling NaN
		EXC_BSUN  = 7; // Branch/Set on Unordered

	// FPSR accrued exception byte bit indices (FPSR[7:3])
	localparam int
		AEXC_INEX = 0,
		AEXC_DZ   = 1,
		AEXC_UNFL = 2,
		AEXC_OVFL = 3,
		AEXC_IOP  = 4;

	// Microsequencer flow-control opcodes
	typedef enum logic [2:0] {
		FSEQ_NEXT    = 3'd0,
		FSEQ_JMP     = 3'd1,
		FSEQ_CALL    = 3'd2,
		FSEQ_RET     = 3'd3,
		FSEQ_BR_COND = 3'd4,
		FSEQ_LOOP    = 3'd5,
		FSEQ_DONE    = 3'd6,
		FSEQ_DISPATCH= 3'd7
	} fseq_op_e;

	// 72-bit horizontal MicroROM word (M10K blocks at 2048 depth)
	typedef struct packed {
		fseq_op_e    seq_op;        // [71:69] Sequencer operation
		logic  [5:0] cond_sel;      // [68:63] Branch/loop condition selector (0..15=seq, 16..31=special, 32..63=!step_cond)
		logic [10:0] next_upc;      // [62:52] Branch/call/loop target uPC (0..2047)
		logic  [6:0] a_sel;         // [51:45] Unified 256x80b M10K port-A read selector / dynamic mux
		logic  [6:0] b_sel;         // [44:38] Unified 256x80b M10K port-B read selector / dynamic mux
		logic  [5:0] apu_op;        // [37:32] Primary 76-bit mantissa / mul / div / sqrt / BCD micro-op
		logic  [3:0] exp_op;        // [31:28] 17-bit signed exponent ALU control
		logic  [2:0] rnd_op;        // [27:25] IEEE-754 S/D/X rounding & subnormal pack control
		logic  [3:0] flag_op;       // [24:21] FPSR CC / QUOT / EXC / AEXC update control
		logic [11:0] imm12;         // [20:9]  Micro-immediate / loop count / constant offset
		logic  [8:0] spare9;        // [8:0]   Reserved (0)
	} fpu_uword_t;

	// Compact datapath mux selectors (shared between ctrl_rom/subctrl_rom M10Ks and mc68882_apu)
	typedef enum logic [3:0] {
		ALUA_ZERO       = 4'd0,
		ALUA_REG_P      = 4'd1,
		ALUA_REG_P_SHL  = 4'd2,
		ALUA_HI57       = 4'd3,
		ALUA_LO32       = 4'd4,
		ALUA_LO13       = 4'd5,
		ALUA_RND_M      = 4'd6,
		ALUA_CW_N       = 4'd7,
		ALUA_REG_P_SHL1 = 4'd8,
		ALUA_SQRT_SHL   = 4'd9,
		ALUA_FMOD       = 4'd10,
		ALUA_PH2        = 4'd11,
		ALUA_RND_INT    = 4'd12,
		ALUA_HI57_B2    = 4'd13,
		ALUA_MULLO32    = 4'd14
	} alu_a_sel_e;

	typedef enum logic [3:0] {
		ALUB_CONST      = 4'd0,
		ALUB_REG_Q      = 4'd1,
		ALUB_CORDIC_ANG = 4'd2,
		ALUB_RDATA_B    = 4'd3,
		ALUB_SQRT_C     = 4'd4,
		ALUB_PH_PI2_S0  = 4'd5,
		ALUB_PH_PI2_S1  = 4'd6,
		ALUB_MULLO32    = 4'd7,
		ALUB_CW_N       = 4'd8,
		ALUB_REG_Q_M3   = 4'd9,
		ALUB_BCD_EST    = 4'd10
	} alu_b_sel_e;

	typedef enum logic [2:0] {
		ALUC_ZERO       = 3'd0,
		ALUC_ONE        = 3'd1,
		ALUC_80         = 3'd2,
		ALUC_BCD_DIG    = 3'd3,
		ALUC_BIT19      = 3'd4,
		ALUC_BCD_STEP   = 3'd5,
		ALUC_RND_INC    = 3'd6,
		ALUC_CWN_RND    = 3'd7
	} alu_const_sel_e;

	typedef enum logic [3:0] {
		WBM_IMM         = 4'd0,
		WBM_LD_M64      = 4'd1,
		WBM_RDATA_A76   = 4'd2,
		WBM_SH_HI       = 4'd3,
		WBM_ALU_WB      = 4'd4,
		WBM_MOV_REG     = 4'd5,
		WBM_OR_SH       = 4'd6,
		WBM_MUL_FIN_LO  = 4'd7,
		WBM_LZC_HI      = 4'd8,
		WBM_SNAP        = 4'd9,
		WBM_MULLO_SH    = 4'd10,
		WBM_BCD_SP      = 4'd11
	} wb_m_sel_e;

	typedef enum logic [3:0] {
		WBE_ZERO        = 4'd0,
		WBE_INF         = 4'd1,
		WBE_MIN_EXT     = 4'd2,
		WBE_M64         = 4'd3,
		WBE_M77         = 4'd4,
		WBE_M1          = 4'd5,
		WBE_RND_MIN     = 4'd6,
		WBE_EXPA        = 4'd7,
		WBE_EXPB        = 4'd8,
		WBE_EXPZ        = 4'd9,
		WBE_IMM         = 4'd10,
		WBE_MOV         = 4'd11,
		WBE_SQRT        = 4'd12,
		WBE_FSCALE      = 4'd13,
		WBE_SUM         = 4'd14,
		WBE_SNAP        = 4'd15
	} wb_exp_sel_e;

	typedef enum logic [3:0] {
		E1_EXPA         = 4'd0,
		E1_EXPB         = 4'd1,
		E1_MEM_BASE     = 4'd2,
		E1_LDE15        = 4'd3,
		E1_CWN          = 4'd4,
		E1_IMM          = 4'd5,
		E1_CW_PI2       = 4'd6,
		E1_RND_MIN      = 4'd7,
		E1_SPEC         = 4'd8
	} exp_op1_sel_e;

	typedef enum logic [2:0] {
		E2_IMM          = 3'd0,
		E2_NEG_LZC      = 3'd1,
		E2_EXPB         = 3'd2,
		E2_NEG_EXPB     = 3'd3,
		E2_P1           = 3'd4,
		E2_M76_LZC      = 3'd5,
		E2_EBIAS        = 3'd6,
		E2_SPEC         = 3'd7
	} exp_op2_sel_e;

	typedef enum logic [3:0] {
		GRP_NONE         = 4'd0,
		GRP_LOAD_RA      = 4'd1,
		GRP_NORM_A       = 4'd2,
		GRP_MUL_STEP     = 4'd3,
		GRP_DIV_STEP     = 4'd4,
		GRP_SQRT_STEP    = 4'd5,
		GRP_PH_REDUCE    = 4'd6,
		GRP_BCD_PACK_RND = 4'd7,
		GRP_FMOD_STEP    = 4'd8,
		GRP_CORDIC_X     = 4'd9,
		GRP_CORDIC_Y     = 4'd10,
		GRP_CORDIC_Z     = 4'd11,
		GRP_CMP_TEST     = 4'd12,
		GRP_SET_EXC      = 4'd13
	} apu_grp_e;

	// 175-bit pre-step static datapath & direct per-FF micro-action word
	typedef struct packed {
		logic signed [17:0] exp_imm18;   // [174:157] Pre-resolved 18-bit ExpALU / CMP constant
		logic           rnd_tiny_clr;    // [156]
		logic           frem_init_en;    // [155]
		logic           inex_set_op;     // [154]
		logic           log_exp_we;      // [153]
		logic     [1:0] trig_sign_op;    // [152:151]
		logic           div_ge_we;       // [150]
		logic     [2:0] q_acc_op;        // [149:147]
		logic     [2:0] rem_hi_op;       // [146:144]
		logic     [3:0] sticky_op;       // [143:140]
		logic     [3:0] aux_op;          // [139:136]
		logic     [2:0] cls_b_op;        // [135:133]
		logic     [2:0] sign_b_op;       // [132:130]
		logic     [3:0] cls_a_op;        // [129:126]
		logic     [3:0] sign_a_op;       // [125:122]
		logic           ov_div_ge;       // [121]     DIV_STEP/SQRT_STEP s1 div_ge_q override
		logic     [1:0] lzc_hi_mode_base;// [120:119] Pre-decoded LZC hi mode (1=cw_sub_pi2,2=getexp,3=other)
		logic           wb_sh_msb_ov_base;// [118]    Pre-decoded (!is_mov_reg_base && sh_msb_ov_sel != 0)
		logic           wb_sh_c1_b3_base;// [117]     Pre-decoded (!is_mov_reg_base && GRP_SQRT_STEP && step==1)
		logic           wb_m_set_qnan_b; // [116]     Pre-decoded (!is_write_t1 && cls_a_op==3 && imm12[10])
		logic           is_mov_reg_base; // [115]     Pre-decoded (wb_m_sel==WBM_MOV_REG && !is_write_t1)
		logic           sh_need_chk_stk; // [114]     Pre-decoded CMP_14 or sticky_op in {3,11,14}
		logic           sh_not_bcd_chk;  // [113]     Pre-decoded !(is_bcd_pack_chk && step_id!=0)
		logic           alu_shr1;        // [112]     Pre-decoded (wb_m_sel==WBM_ALU_WB && alu_wb_mode==3)
		logic           alu_wb_sel_hi;   // [111]     Pre-decoded (alu_wb_sel==3)
		logic     [1:0] sh_c1_b2_mode;   // [110:109] Pre-decoded 0=off,1=b_hi2[0],2=mul_fin_lsb,3=0
		logic     [2:0] wb_mask_mode_b;  // [108:106] Pre-decoded wb_mask_mode (0..4)
		logic     [3:0] res_act;         // [105:102]
		logic     [2:0] sc_czw_act;      // [101:99]
		logic     [2:0] loop_act;        // [98:96]
		logic     [3:0] iter_act;        // [95:92]
		logic     [1:0] misc_act;        // [91:90]
		logic     [2:0] sh_msb_ov_sel;   // [89:87]
		logic           exp_abs_use_mlab;// [86]
		logic     [3:0] exp_mlab_act;    // [85:82]
		logic     [1:0] exp_sub_mode;    // [81:80]
		logic     [1:0] wb_m_mask;       // [79:78] 0=none, 1=mask8, 2=mask19, 3=mask52
		logic           wb_sh_or_q;      // [77]
		logic     [1:0] wb_mov_mode;     // [76:75] 0:mov_reg, 1:mul_fin_lo, 2:mul_lo_sh
		logic     [2:0] reg_p_sel;       // [74:72]
		logic     [2:0] reg_q_sel;       // [71:69]
		alu_a_sel_e     alu_a_sel;       // [68:65]
		alu_b_sel_e     alu_b_sel;       // [64:61]
		alu_const_sel_e alu_c_sel;       // [60:58]
		logic           alu_sub;         // [57]
		logic     [1:0] alu_wb_sel;      // [56:55]
		logic     [1:0] alu_wb_mode;     // [54:53]
		wb_m_sel_e      wb_m_sel;        // [52:49]
		logic           wb_a_we;         // [48]
		logic           wb_rf_we;        // [47]
		logic     [2:0] wb_rf_waddr;     // [46:44]
		logic           wb_exp_a_we;     // [43]
		logic           wb_exp_b_we;     // [42]
		wb_exp_sel_e    wb_exp_sel;      // [41:38]
		logic     [3:0] exp_a_flat;      // [37:34]
		logic           spec_clr_rf;     // [33]      ov_mode in {17, 20, 21}
		logic     [2:0] exp_b_flat;      // [32:30]
		logic           sh_right;        // [29]
		logic     [3:0] sh_amt_sel;      // [28:25]
		logic     [2:0] sh_diff_sel;     // [24:22]
		logic           lzc_we;          // [21]
		logic           keep_lo10;       // [20]
		logic           sh_rd_en;        // [19] Pre-decoded shifter MLAB read active
		logic           wb_exp_b_use_a;  // [18]
		logic           wb_mov_use_p;    // [17]
		logic           wb_mul_fin_use_p;// [16]
		logic           wb_mul_fin_lsb0; // [15]
		logic           wb_rdata_use_b;  // [14]
		logic           wb_sh_keep_hi8;  // [13]
		logic     [1:0] bcd_sp_sel;      // [12:11]
		logic     [2:0] cw_n_op;         // [10:8]
		logic     [1:0] quad_op;         // [7:6]
		logic     [2:0] bcd_exp_op;      // [5:3]
		logic     [2:0] mul_lo_op;       // [2:0]
	} fpu_subctrl_t;

	// 320-bit pre-decoded control word (2048 x 320-bit M10K ROM in mc68882_reg_rom)
	typedef struct packed {
		logic           is_bcd_sp1_b;    // [319]     Pre-decoded (!is_write_t1 && !is_mov_reg_base && wm==11 && bsp==1)
		logic           is_bcd_sp0_b;    // [318]     Pre-decoded (wm==11 && bsp==0)
		logic           rdata_use_a_ex_b;// [317]     Pre-decoded (wm==2 && !wb_rdata_use_b)
		logic     [1:0] ext_rsv2;        // [316:315] [1]=cond_sel[6], [0]=cond_inv
		logic           ov_is_s21;       // [314]
		logic           is_bcd_fin_step; // [313]     Single-cycle BCD_PACK_FIN exponent prep/clamp/sub step
		logic           is_pack_sd2;     // [312]
		logic           is_pack_sd1;     // [311]
		logic     [2:0] sh_amt_mode;     // [310:308]
		logic     [2:0] sh_amt_k3;       // [307:305]
		logic     [4:0] imm_m_base;      // [304:300]
		logic     [2:0] imm_c_base;      // [299:297]
		logic           imm_s_base;      // [296]
		logic           ov_is_s26_27;    // [295]
		logic           ov_is_s10;       // [294]
		logic           ov_is_getexp;    // [293]
		logic     [3:0] b_addr_mode;     // [292:289] Pre-decoded B-port M10K/ROM address mode
		logic           ov_is_div;       // [288]
		logic           is_ov27_rnd0;    // [287]
		logic           is_bcd_fin_s2p;  // [286]     BCD_PACK_FIN step >= 2
		logic           is_rnd_carry_fix; // [285]
		logic           is_fast_exp_step;// [284]
		logic           is_cordic_z;     // [283]
		logic           is_bcd_pack_rnd; // [282]
		logic           bcd_sp0_m;       // [281]     Pre-decoded (wb_m_sel==WBM_BCD_SP && bcd_sp_sel==0)
		logic           is_alu_b_pi2_s1; // [280]     Pre-decoded (wb_m_sel==WBM_ALU_WB && alu_b_sel==ALUB_PH_PI2_S1)
		logic           is_alu_a_rnd_m;  // [279]     Pre-decoded (wb_rf_we && wb_m_sel==WBM_ALU_WB && alu_a_sel==ALUA_RND_M)
		logic           is_bcd_fin_s0;   // [278]
		logic           is_rnd_int_s2;   // [277]     Pre-decoded (is_rnd_mem_int && step_id==2)
		logic           is_sh_arith;     // [276]
		logic           is_ph_m1;        // [275]
		logic           alu_wb_ch1;      // [274]     Pre-decoded (wb_m_sel==WBM_ALU_WB && alu_wb_mode==3)
		logic           is_mul_fin_lzc2; // [273]     Pre-decoded (lzc_sel==2 && is_mul_fin)
		logic           is_ph_m3_s1;     // [272]
		logic           is_ph_m2_s4;     // [271]
		logic           aux_mask_z;      // [270]     Pre-decoded aux_op==8 pow10_mask_q[12:1]==0 select
		logic           ph_s15_even;     // [269]
		logic           sticky_clr_bit;  // [268]     Pre-decoded sticky_op==7 clear-to-0 select
		logic           is_short_op;     // [267]     Pre-decoded (apu_op==0 && exp_op==0 && rnd_op==0) || is_fast_exp_step
		logic           is_cordic_y_s1;  // [266]
		logic           is_bcd_pack_s4;  // [265]
		logic           is_bcd_pack_s3;  // [264]
		logic           is_bcd_pack_s2;  // [263]
		logic           is_cw_split_s1;  // [262]
		logic           is_mul_step_s1;  // [261]
		logic           is_mul_step_s0;  // [260]
		logic           is_fmod_s0;      // [259]
		logic           is_fmod_wb;      // [258]
		logic           is_fmod_fast;    // [257]
		logic           is_step_ge2;     // [256]
		logic           is_step5;        // [255]
		logic           is_step2;        // [254]
		logic           is_step0;        // [253]
		logic           exp_cin_sticky;  // [252]     Add sticky_q into ExpALU carry-in (CW_SPLIT_N step 1)
		logic           is_ov14;         // [251]
		logic           is_ov3;          // [250]
		logic     [2:0] alu_dyn_mode;    // [249:247]
		logic           exp_b_kneg_ov;   // [246]
		logic     [3:0] exp_b_pre;       // [245:242]
		logic     [2:0] wb_mraw_mode;    // [241:239] Pre-decoded wb_mem_raw category
		logic     [2:0] wb_ov_mode;      // [238:236] Pre-decoded writeback override category
		logic     [1:0] rnd_prec_mode;   // [235:234] Pre-decoded effective precision mode
		logic     [1:0] scratch_cap_mode;// [233:232] Pre-decoded scratch28 capture mode
		logic           wb_sh_mov_ph2;   // [231]     Pre-decoded PH_REDUCE step 2 mov
		logic           wb_sh_pow10_lo;  // [230]     Pre-decoded LOAD_B_POW10_LO mov
		logic           is_bcd_pak_i_s0; // [229]     Pre-decoded BCD_PACK_INIT step 0
		logic     [3:0] cmp_pred;        // [228:225] Pre-decoded GRP_CMP_TEST predicate
		logic           cmp_lhs_is_b;    // [224]     GRP_CMP_TEST LHS is exp_b (vs exp_a)
		logic           cmp_use_const;   // [223]     GRP_CMP_TEST uses exp_imm18 RHS
		fpu_subctrl_t   s0;              // [222:48]
		logic     [3:0] step_id;         // [47:44] Static step index within expanded multi-cycle flow (0..10)
		logic     [3:0] b_rom_ov_sel;    // [43:40] 0=none, 1=CMP_12, 2..15 = 8'd240+sel
		apu_grp_e       apu_grp;         // [39:36] Mutually exclusive opcode group
		logic           is_rnd_fp;       // [35]
		logic           is_rnd_mem_fp;   // [34]
		logic           is_rnd_mem_int;  // [33]
		logic           is_bcd_unp_rnd;  // [32]
		logic           exp_sub_msb;     // [31]      Pre-decoded exp_sub_mode[2]
		logic     [1:0] lzc_sel;         // [30:29] Pre-decoded LZC input group
		logic           is_cc_and_fin;   // [28]
		logic           is_align_ab;     // [27]
		logic           is_bcd_pack_init;// [26]
		logic     [1:0] is_nan_force_q;  // [25:24] 0=none, 1=ALIGN/DIV/FMOD/FSCALE, 2=MUL_INIT, 3=DIV_FIN
		logic           is_fmod_init;    // [23]
		logic           is_frem_adj;     // [22]
		logic           is_load_b_rb;    // [21]
		logic           is_mul_fin;      // [20]
		logic           is_cw_sub_pi2;   // [19]
		logic           is_getexp;       // [18]
		logic           is_cordic_init;  // [17]
		logic           is_bcd_pack_fin; // [16]
		logic           is_addsub_man;   // [15]
		logic           is_cordic_fin;   // [14]
		logic           is_rnd_int_fp;   // [13]
		logic           is_bcd_unp_init; // [12]
		logic           is_load_imm;     // [11]
		logic           is_rdata_short;  // [10]
		logic           is_fmovecr;      // [9]
		logic           is_div_fin_grp;  // [8]
		logic           mirror_ra_to_rb; // [7]     Mirror resolved raddr_a to raddr_b so apu_rdata_b holds operand A
		logic           is_cw_split_n;   // [6]
		logic           is_load_c_76;    // [5]
		logic           is_write_t0;     // [4]
		logic           is_write_t1;     // [3]
		logic           is_bcd_pack_chk; // [2]
		logic           is_log_split;    // [1]
		logic           is_load_b_mem;   // [0]
	} fpu_uctrl_t;

/* verilator lint_on UNUSEDPARAM */
endpackage
