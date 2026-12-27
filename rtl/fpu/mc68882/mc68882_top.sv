// Clean-sheet Motorola MC68882 Floating-Point Coprocessor top-level wrapper.
// Drop-in pin-compatible replacement for rtl/iifx_machine.sv (FC=7, CpID=001).

module mc68882_top
	import mc68882_pkg::*;
#(
	parameter bit FPU_MODEL = 1'b1 // 0 = MC68881, 1 = MC68882
) (
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        reset,

	// MC68030 CPU-Space Coprocessor Bus (/SELFPU)
	input  wire        fpu_cs,
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire        cpu_rw,
	input  wire  [1:0] cpu_siz,
	input  wire  [4:0] cpu_addr,
	input  wire [31:0] cpu_wdata,
	output wire [31:0] fpu_rdata,
	output wire        fpu_dsack0_n,
	output wire        fpu_dsack1_n
);

	logic         [7:0] biu_raddr;
	logic        [79:0] biu_rdata;
	logic         [2:0] biu_we3;
	logic         [7:0] biu_waddr;
	logic        [31:0] biu_wdata32;
	logic               biu_w_copy_ram;
	logic         [7:0] fp_valid_mask;
	logic               fp_reset_null;

	logic         [7:0] apu_raddr_a;
	logic         [7:0] apu_raddr_b;
	logic        [79:0] apu_rdata_a;
	logic        [79:0] apu_rdata_b;
	logic         [2:0] apu_we3;
	logic         [7:0] apu_waddr;
	logic        [79:0] apu_wdata80;
	logic               apu_w_copy_a;
	logic        [10:0] urom_addr;
	fpu_uword_t         urom_word;
	fpu_uctrl_t         urom_ctrl;

	logic               apu_abort;
	logic               cmd_valid;
	logic               cmd_from_cu;
	fpu_cmd_kind_e      cmd_kind;
	logic         [6:0] cmd_opmode;
	logic         [2:0] cmd_fmt;
	logic         [2:0] cmd_src_fp;
	logic         [2:0] cmd_dst_fp;
	logic         [2:0] cmd_cos_fp;
	logic               cmd_is_fsincos;
	logic signed  [6:0] cmd_k_factor;
	logic               biu_op_we;
	logic         [1:0] biu_op_widx;
	logic         [3:0] biu_op_be4;
	logic        [31:0] biu_op_wdata;
	logic         [1:0] fpcr_rnd_mode;
	logic         [1:0] fpcr_rnd_prec;
	logic               fpcr_exc_en_zero;

	logic               apu_busy;
	logic               apu_done;
	logic         [7:0] apu_dst_mask;
	logic         [1:0] biu_res_widx;
	logic        [31:0] apu_res_word;
	logic         [3:0] res_cc;
	logic               res_cc_we;
	logic         [7:0] res_quot;
	logic               res_quot_we;
	logic         [7:0] res_exc;
	logic         [4:0] res_aexc;

	logic               snap_freeze;
	logic               snap_rd_en;
	logic         [5:0] snap_idx;
	logic         [1:0] snap_sub;
	logic        [31:0] snap_rdata;
	logic               snap_we;
	logic        [31:0] snap_wdata;
	logic               apu_can_snap;

	mc68882_reg_rom u_reg_rom (
		.clk           (clk_40),
		.reset         (reset),
		.biu_raddr      (biu_raddr),
		.biu_rdata      (biu_rdata),
		.biu_we3        (biu_we3),
		.biu_waddr      (biu_waddr),
		.biu_wdata32    (biu_wdata32),
		.biu_w_copy_ram (biu_w_copy_ram),
		.apu_raddr_a    (apu_raddr_a),
		.apu_raddr_b    (apu_raddr_b),
		.apu_rdata_a    (apu_rdata_a),
		.apu_rdata_b    (apu_rdata_b),
		.apu_we3        (apu_we3),
		.apu_waddr      (apu_waddr),
		.apu_wdata80    (apu_wdata80),
		.apu_w_copy_a   (apu_w_copy_a),
		.fp_valid_mask (fp_valid_mask),
		.fp_reset_null (fp_reset_null),
		.urom_addr     (urom_addr),
		.urom_word     (urom_word),
		.urom_ctrl     (urom_ctrl)
	);

	mc68882_apu u_apu (
		.clk            (clk_40),
		.clk_80         (clk_80),
		.reset          (reset),
		.abort          (apu_abort),
		.cmd_valid      (cmd_valid),
		.cmd_from_cu    (cmd_from_cu),
		.cmd_kind       (cmd_kind),
		.cmd_opmode     (cmd_opmode),
		.cmd_fmt        (cmd_fmt),
		.cmd_src_fp     (cmd_src_fp),
		.cmd_dst_fp     (cmd_dst_fp),
		.cmd_cos_fp     (cmd_cos_fp),
		.cmd_is_fsincos (cmd_is_fsincos),
		.cmd_k_factor   (cmd_k_factor),
		.biu_op_we        (biu_op_we),
		.biu_op_widx      (biu_op_widx),
		.biu_op_be4       (biu_op_be4),
		.biu_op_wdata     (biu_op_wdata),
		.fpcr_rnd_mode    (fpcr_rnd_mode),
		.fpcr_rnd_prec    (fpcr_rnd_prec),
		.fpcr_exc_en_zero (fpcr_exc_en_zero),
		.apu_busy       (apu_busy),
		.apu_done       (apu_done),
		.apu_dst_mask   (apu_dst_mask),
		.biu_res_widx   (biu_res_widx),
		.apu_res_word   (apu_res_word),
		.res_cc         (res_cc),
		.res_cc_we      (res_cc_we),
		.res_quot       (res_quot),
		.res_quot_we    (res_quot_we),
		.res_exc        (res_exc),
		.res_aexc       (res_aexc),
		.apu_raddr_a    (apu_raddr_a),
		.apu_raddr_b    (apu_raddr_b),
		.apu_rdata_a    (apu_rdata_a),
		.apu_rdata_b    (apu_rdata_b),
		.fp_valid_mask  (fp_valid_mask),
		.apu_we3        (apu_we3),
		.apu_waddr      (apu_waddr),
		.apu_wdata80    (apu_wdata80),
		.apu_w_copy_a   (apu_w_copy_a),
		.urom_addr      (urom_addr),
		.urom_word      (urom_word),
		.urom_ctrl      (urom_ctrl),
		.snap_freeze    (snap_freeze),
		.snap_rd_en     (snap_rd_en),
		.snap_idx       (snap_idx),
		.snap_sub       (snap_sub),
		.snap_rdata     (snap_rdata),
		.snap_we        (snap_we),
		.snap_wdata     (snap_wdata),
		.apu_can_snap   (apu_can_snap)
	);

	mc68882_cir_biu #(
		.FPU_MODEL (FPU_MODEL)
	) u_cir_biu (
		.clk            (clk_40),
		.reset          (reset),
		.fpu_cs         (fpu_cs),
		.cpu_as_n       (cpu_as_n),
		.cpu_ds_n       (cpu_ds_n),
		.cpu_rw         (cpu_rw),
		.cpu_siz        (cpu_siz),
		.cpu_addr       (cpu_addr),
		.cpu_wdata      (cpu_wdata),
		.fpu_rdata      (fpu_rdata),
		.fpu_dsack0_n   (fpu_dsack0_n),
		.fpu_dsack1_n   (fpu_dsack1_n),
		.biu_raddr      (biu_raddr),
		.biu_rdata      (biu_rdata),
		.biu_we3        (biu_we3),
		.biu_waddr      (biu_waddr),
		.biu_wdata32    (biu_wdata32),
		.biu_w_copy_ram (biu_w_copy_ram),
		.fp_valid_mask  (fp_valid_mask),
		.fp_reset_null  (fp_reset_null),
		.apu_abort      (apu_abort),
		.cmd_valid      (cmd_valid),
		.cmd_from_cu    (cmd_from_cu),
		.cmd_kind       (cmd_kind),
		.cmd_opmode     (cmd_opmode),
		.cmd_fmt        (cmd_fmt),
		.cmd_src_fp     (cmd_src_fp),
		.cmd_dst_fp     (cmd_dst_fp),
		.cmd_cos_fp     (cmd_cos_fp),
		.cmd_is_fsincos (cmd_is_fsincos),
		.cmd_k_factor   (cmd_k_factor),
		.biu_op_we        (biu_op_we),
		.biu_op_widx      (biu_op_widx),
		.biu_op_be4       (biu_op_be4),
		.biu_op_wdata     (biu_op_wdata),
		.fpcr_rnd_mode    (fpcr_rnd_mode),
		.fpcr_rnd_prec    (fpcr_rnd_prec),
		.fpcr_exc_en_zero (fpcr_exc_en_zero),
		.apu_busy       (apu_busy),
		.apu_done       (apu_done),
		.apu_dst_mask   (apu_dst_mask),
		.biu_res_widx   (biu_res_widx),
		.apu_res_word   (apu_res_word),
		.res_cc         (res_cc),
		.res_cc_we      (res_cc_we),
		.res_quot       (res_quot),
		.res_quot_we    (res_quot_we),
		.res_exc        (res_exc),
		.res_aexc       (res_aexc),
		.snap_freeze    (snap_freeze),
		.snap_rd_en     (snap_rd_en),
		.snap_idx       (snap_idx),
		.snap_sub       (snap_sub),
		.snap_rdata     (snap_rdata),
		.snap_we        (snap_we),
		.snap_wdata     (snap_wdata),
		.apu_can_snap   (apu_can_snap)
	);

endmodule
