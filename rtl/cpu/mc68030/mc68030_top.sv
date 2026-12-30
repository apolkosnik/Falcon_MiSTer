// Motorola MC68030 Top-Level Microprocessor (CPU + On-Die PMMU + 256B I$ + 256B D$ + BIU).
// Parameterizable across MC68020 (CPU_MODEL=0), MC68EC030 (CPU_MODEL=1), and MC68030 (CPU_MODEL=2).
// Reference: Motorola MC68030 Enhanced 32-Bit Microprocessor User's Manual (MC68030UM/AD)
// and M68000 Family Programmer's Reference Manual (M68000PM/AD).

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE BALANCED" *)
module mc68030_top
	import mc68030_pkg::*;
#(
	parameter int CPU_MODEL           = MODEL_MC68030,
	parameter bit ENABLE_PMMU         = (CPU_MODEL == MODEL_MC68030),
	parameter bit ENABLE_DCACHE       = (CPU_MODEL != MODEL_MC68020),
	parameter bit PCREL_PROGRAM_SPACE = 1'b1,
	parameter     DECODE_HEX          = "rtl/cpu/mc68030/rom/mc68030_decode.memh",
	parameter     UCODE_HEX           = "rtl/cpu/mc68030/rom/mc68030_ucode.memh"
) (
	input  wire               clk_80,
	input  wire               clk_40,
	input  wire               ce,
	input  wire               reset_n_i,
	output wire               reset_n_oe,

	// MC68030 synchronous/asynchronous bus pins
	output wire        [31:0] a,
	output wire         [2:0] fc,
	output wire         [1:0] siz,
	output wire               rw,
	output wire               rmc_n,
	output wire               as_n,
	output wire               ds_n,
	output wire               dben_n,
	output wire               ecs_n,
	output wire               ocs_n,
	output wire               ciout_n,
	output wire               cbreq_n,
	output wire               bus_oe,
	output wire        [31:0] d_o,
	output wire               d_oe,
	input  wire        [31:0] d_i,
	input  wire               dsack0_n,
	input  wire               dsack1_n,
	input  wire               sterm_n,
	input  wire               berr_n,
	input  wire               halt_n,
	input  wire               avec_n,
	input  wire               ciin_n,
	input  wire               cback_n,
	input  wire               br_n,
	output wire               bg_n,
	input  wire               bgack_n,
	input  wire         [2:0] ipl_n,
	output wire               ipend_n,
	input  wire               cdis_n,
	input  wire               mmudis_n,
	output wire               refill_n,
	output wire               status_n,

	// External DMA physical-address D-cache snoop invalidation
	input  wire               snoop_we,
	input  wire        [31:0] snoop_addr,

	// Debug & differential lockstep retirement port
	output wire        [31:0] dbg_pc,
	output wire        [15:0] dbg_sr,
	output wire               dbg_halted,
	// Falcon_MiSTer timing hooks (falcon_cpubus's governor), each for one
	// processor clock: an instruction was dispatched; instruction words
	// consumed; a word multiply/divide started (1 MUL.W, 2 DIVU.W, 3 DIVS.W)
	output wire               tm_inst,
	output wire         [1:0] tm_pop,
	output wire         [1:0] tm_md,
	output wire               retire_valid,
	output wire        [31:0] retire_pc,
	output wire        [15:0] retire_ir,
	output wire        [15:0] retire_sr,
	output wire [18*32-1:0]   retire_regs
);

	localparam logic [10:0] UPC_IDLE_DISPATCH = 11'h00F;
	localparam logic [15:0] SR_WRITE_MASK     = 16'hF71F;
	localparam logic [31:0] CACR_STORED_MASK  = (CPU_MODEL == MODEL_MC68020)
	                                          ? 32'h0000_0003 : 32'h0000_3313;

	// Format $B internal fault recovery classification
	localparam logic [2:0] FLT_BOUNDARY   = 3'd0;
	localparam logic [2:0] FLT_EXT_STREAM = 3'd1;
	localparam logic [2:0] FLT_SYNC_RD    = 3'd2;
	localparam logic [2:0] FLT_SYNC_WR    = 3'd3;
	localparam logic [2:0] FLT_HELD_WPB   = 3'd4;

	wire reset = ~reset_n_i;

	// -----------------------------------------------------------------------
	// Architectural & Microarchitectural State Registers (posedge clk_40)
	// -----------------------------------------------------------------------
	logic [15:0] sr_q;
	logic [31:0] cacr_q, caar_q;
	logic  [3:0] cacr_clr_q;
	logic        cacr_clr_pulse_q;
	logic  [2:0] sfc_q, dfc_q;
	logic        halted_q;
	logic        stopped_q;
	logic  [9:0] reset_cnt_q;

	logic [15:0] ir_q;
	logic [31:0] inst_pc_q;
	logic [31:0] exc_pc_q;
	logic [31:0] exc_inst_addr_q;
	logic        tr_t1_q, tr_t0_q, chg_flow_q;
	logic        trace_pend_q, trace_after_exc_q;
	logic        in_exc_q, in_bus_fault_q, late_fault_ack_q;
	logic  [2:0] irq_lvl_q;
	logic        avec_q, spurious_iack_q;

	logic [31:0] mdr_q, mdr_hi_q;
	logic [31:0] au_latched_q;
	logic [15:0] ctrl_ext_q;
	logic [15:0] idx_ext_q;
	logic [15:0] movem_mask_q;
	logic  [3:0] uflags_q; // {N, Z, V, C}
	logic        chk_trap_q;
	logic [31:0] bf_off_q;
	logic  [4:0] bf_w_q;

	// Divide overflow & /0 silicon flag context latched at EU_DIV_START
	logic        div_sgn_q, div_64_q;
	logic        div_dq_msb_q, div_dq_zero_q, div_dr_msb_q, div_dr_zero_q, div_dr_gt_src_q;

	// PMMU table-walk transparent datapath shadow
	logic        walk_save_dmem_q, walk_save_rmw_q, walk_save_df_rerun_q, walk_save_cross_p2_q;
	logic  [1:0] walk_save_siz_q;
	logic        walk_save_bf_q, flt_bf_q;
	logic  [3:0] walk_save_fcrw_q;
	logic [31:0] walk_save_mar_q;

	// Cross-256B unaligned split datapath state (LA_p2 registered on clk_40 for STA)
	logic        cross_p2_q;
	logic [23:0] cross_p2_la_hi_q;
	logic [23:0] cross_p1_data_q;

	// Coprocessor CIR dialog state
	logic [15:0] cir_resp_q;
	logic        cp_is_mult_q;
	logic  [7:0] cp_rem_q;
	logic  [1:0] cp_sub_q;

	// Format $A / $B fault frame pack/unpack state (live datapath regs hold IR/EXT/mask/AU/MDR/TMP4)
	logic  [4:0] flt_idx_q;
	logic [15:0] flt_ssw_q;
	logic [15:0] flt_sc_q, flt_sb_q;
	logic [31:0] flt_fa_q, flt_dob_q, flt_baddr_q, flt_mar_q;
	logic [47:0] flt_upc_state_q;
	logic [24:0] flt_part_q; // [24]=valid, [23:0]=part1 bytes
	logic  [2:0] flt_kind_q;
	logic        flt_ver_err_q;
	logic        rte_mdr_ready_q, rte_wr_done_q, df_rerun_act_q, rte_uflags_hold_q;

	// Registered clk_40 -> clk_80 (ph_negedge40) PMMU-translated BIU staging registers
	logic        biu_ifetch_req_q, biu_ifetch_page_ok_q;
	logic [31:0] biu_ifetch_la_q, biu_ifetch_pa_q;
	logic  [2:0] biu_ifetch_fc_q;
	logic        biu_ifetch_ci_q;

	logic        biu_dmem_req_q;
	mem_op_t     biu_dmem_op_q;
	logic [31:0] biu_dmem_la_q, biu_dmem_pa_q, biu_dmem_wdata_q;
	logic  [2:0] biu_dmem_fc_q;
	op_size_t    biu_dmem_size_q;
	logic        biu_dmem_ci_q, biu_dmem_mmu_ok_q, biu_rmc_hold_q, biu_dmem_seq_next_q;
	logic        reset_pin_drive_q;

`ifdef VERILATOR
	// Differential lockstep retirement state (simulation-only)
	logic        ret_prev_valid_q;
	logic [31:0] ret_prev_pc_q;
	logic [15:0] ret_prev_ir_q;
`endif

	initial begin
		sr_q              = 16'h2700;
		cacr_q            = 32'd0;
		caar_q            = 32'd0;
		cacr_clr_q        = 4'd0;
		cacr_clr_pulse_q  = 1'b0;
		sfc_q             = 3'd0;
		dfc_q             = 3'd0;
		halted_q          = 1'b0;
		stopped_q         = 1'b0;
		reset_cnt_q       = 10'd0;
		ir_q              = 16'h4E71;
		inst_pc_q         = 32'd0;
		exc_pc_q          = 32'd0;
		exc_inst_addr_q   = 32'd0;
		tr_t1_q           = 1'b0;
		tr_t0_q           = 1'b0;
		chg_flow_q        = 1'b0;
		trace_pend_q      = 1'b0;
		trace_after_exc_q = 1'b0;
		in_exc_q          = 1'b1;
		in_bus_fault_q    = 1'b1;
		late_fault_ack_q  = 1'b0;
		irq_lvl_q         = 3'd0;
		avec_q            = 1'b0;
		spurious_iack_q   = 1'b0;
		mdr_q             = 32'd0;
		mdr_hi_q          = 32'd0;
		au_latched_q      = 32'd0;
		ctrl_ext_q        = 16'd0;
		idx_ext_q         = 16'd0;
		movem_mask_q      = 16'd0;
		uflags_q          = 4'd0;
		chk_trap_q        = 1'b0;
		bf_off_q          = 32'd0;
		bf_w_q            = 5'd0;
		div_sgn_q         = 1'b0;
		div_64_q          = 1'b0;
		div_dq_msb_q      = 1'b0;
		div_dq_zero_q     = 1'b0;
		div_dr_msb_q      = 1'b0;
		div_dr_zero_q     = 1'b0;
		div_dr_gt_src_q   = 1'b0;
		walk_save_dmem_q  = 1'b0;
		walk_save_rmw_q   = 1'b0;
		walk_save_df_rerun_q = 1'b0;
		walk_save_cross_p2_q = 1'b0;
		walk_save_siz_q   = 2'd0;
		walk_save_bf_q    = 1'b0;
		flt_bf_q          = 1'b0;
		walk_save_fcrw_q  = 4'd0;
		walk_save_mar_q   = 32'd0;
		cross_p2_q        = 1'b0;
		cross_p2_la_hi_q  = 24'd0;
		cross_p1_data_q   = 24'd0;
		cir_resp_q        = 16'd0;
		cp_is_mult_q      = 1'b0;
		cp_rem_q          = 8'd0;
		cp_sub_q          = 2'd0;
		flt_idx_q         = 5'd0;
		flt_ssw_q         = 16'd0;
		flt_sc_q          = 16'd0;
		flt_sb_q          = 16'd0;
		flt_fa_q          = 32'd0;
		flt_dob_q         = 32'd0;
		flt_baddr_q       = 32'd0;
		flt_mar_q         = 32'd0;
		flt_upc_state_q   = 48'd0;
		flt_part_q        = 25'd0;
		flt_kind_q        = 3'd0;
		flt_ver_err_q     = 1'b0;
		rte_mdr_ready_q   = 1'b0;
		rte_wr_done_q     = 1'b0;
		df_rerun_act_q    = 1'b0;
		rte_uflags_hold_q = 1'b0;
		biu_ifetch_req_q     = 1'b0;
		biu_ifetch_page_ok_q = 1'b0;
		biu_ifetch_la_q      = 32'd0;
		biu_ifetch_pa_q      = 32'd0;
		biu_ifetch_fc_q      = 3'd0;
		biu_ifetch_ci_q      = 1'b0;
		biu_dmem_req_q    = 1'b0;
		biu_dmem_op_q     = MEM_NOP;
		biu_dmem_la_q     = 32'd0;
		biu_dmem_pa_q     = 32'd0;
		biu_dmem_wdata_q  = 32'd0;
		biu_dmem_fc_q     = 3'd0;
		biu_dmem_size_q   = SZ_LONG;
		biu_dmem_ci_q     = 1'b0;
		biu_dmem_mmu_ok_q = 1'b0;
		biu_rmc_hold_q       = 1'b0;
		biu_dmem_seq_next_q  = 1'b0;
		reset_pin_drive_q    = 1'b0;
`ifdef VERILATOR
		ret_prev_valid_q  = 1'b0;
		ret_prev_pc_q     = 32'd0;
		ret_prev_ir_q     = 16'd0;
`endif
	end

	// -----------------------------------------------------------------------
	// Submodule Interconnect Wires
	// -----------------------------------------------------------------------
	dec_entry_t        dec_entry;
	uword_t            uword;
	wire        [10:0] upc_cur;
	wire        [47:0] upc_save_state;
	wire               in_pmmu_walk, seq_pending_dispatch, dec_ready_now;
	wire         [1:0] seq_walk_ret_depth;

	wire               ifetch_req, ifetch_ready, ifetch_berr;
	wire        [31:0] ifetch_la;
	wire         [2:0] ifetch_fc;
	wire        [31:0] ifetch_rdata;

	wire               pipe_ir_valid, pipe_ir_fault, pipe_ext16_valid, pipe_ext32_valid, pipe_ext_fault;
	wire               pipe_stage_c_fault, pipe_stage_b_fault, pipe_ext_flt_latched;
	wire        [15:0] pipe_ir, pipe_ext16, pipe_stage_b, pipe_stage_c;
	wire        [31:0] pipe_ir_pc, pipe_ext32, pipe_stage_b_addr, pipe_next_pc;
	wire        [31:0] au_out, mar_out;

	wire        [31:0] rf_a_rdata, rf_b_rdata;
	wire         [5:0] rf_dn11_9_lo6;
	wire         [2:0] rf_fc_dn_lo3;
	wire [18*32-1:0]   dbg_arch_regs;

	wire        [31:0] eu_res_lo, eu_res_hi;
	wire         [4:0] eu_ccr_out;
	wire         [7:0] eu_div_quot8;
	wire         [3:0] eu_movem_idx_unused, eu_raw_nzvc;
	wire               eu_movem_nz_unused, eu_div_u16_ovf;
	wire               eu_busy, eu_div_zero, eu_div_ovf, eu_chk_trap, ir_cc_true;

	wire               lu_hit, lu_ci, lu_fault_berr, lu_fault_wp, lu_need_walk;
	wire        [31:0] lu_pa, pmmu_dout_lo, pmmu_dout_hi;
	wire               pmmu_cfg_err, pmmu_walk_done, pmmu_walk_fault, pmmu_walk_long_desc;
	wire               pmmu_walk_need_um, pmmu_tc_enable;

	wire               dmem_ready, dmem_berr, dmem_avec, wpb_empty, late_fault_valid;
	wire        [31:0] dmem_rdata, fault_addr_out, fault_wdata_out;
	wire        [15:0] fault_ssw_out;
	wire        [71:0] wpb_save_state;
	wire         [2:0] ipl_level;
	wire               nmi_pend;

	// -----------------------------------------------------------------------
	// MOVEM Mask Priority Tree (Zero-Loop Independent of EU op_a)
	// -----------------------------------------------------------------------
	wire        movem_predec_dir    = (ir_q[5:3] == 3'b100);
	wire [15:0] movem_next_mask_w   = movem_mask_q & (movem_mask_q - 16'd1);
	wire [15:0] b_movem_mask_src    = (biu_dmem_req_q && !movem_predec_dir) ? movem_next_mask_w : movem_mask_q;
	logic [3:0] movem_lsb_idx;
	logic [3:0] top_movem_reg_idx;
	logic [3:0] b_movem_reg_idx;
	wire        top_movem_mask_nz   = (movem_mask_q != 16'd0);
	wire        top_movem_more_next = (movem_next_mask_w != 16'd0);

	function automatic logic [3:0] pri_lsb16(input logic [15:0] mask);
		logic [6:0] m7;
		logic [2:0] m3;
		logic       lo8_nz, lo4_nz, lo2_nz, m2_0;
		begin
			lo8_nz = |mask[7:0];
			m7     = lo8_nz ? mask[6:0] : mask[14:8];
			lo4_nz = |m7[3:0];
			m3     = lo4_nz ? m7[2:0] : m7[6:4];
			lo2_nz = |m3[1:0];
			m2_0   = lo2_nz ? m3[0] : m3[2];
			if (&{1'b0, mask[15], mask[7]}) ;
			pri_lsb16 = {~lo8_nz, ~lo4_nz, ~lo2_nz, ~m2_0};
		end
	endfunction

	always_comb begin
		movem_lsb_idx     = pri_lsb16(movem_mask_q);
		top_movem_reg_idx = movem_predec_dir ? (4'd15 - movem_lsb_idx) : movem_lsb_idx;
		b_movem_reg_idx   = movem_predec_dir ? (4'd15 - movem_lsb_idx) : pri_lsb16(b_movem_mask_src);
	end

	// -----------------------------------------------------------------------
	// Instruction Stream Next-PC & Coprocessor Chunk Helpers
	// -----------------------------------------------------------------------
	wire [31:0] next_stream_pc = pipe_next_pc;

	wire is_ff_op        = (uword.seq_op == SEQ_FAULT_FRAME);
	wire is_df_rerun     = is_ff_op && (uword.imm16 == 16'hDF00);
	wire is_df_load_fa   = is_ff_op && (uword.imm16 == 16'hDF01);
	wire is_b101_pop     = is_ff_op && (uword.imm16 == 16'hB101) && (flt_idx_q >= 5'd13);
	wire is_b1ff_restore = is_ff_op && (uword.imm16 == 16'hB1FF);
	wire is_cp_sz_ovr    = is_ff_op && ((uword.imm16 == 16'hC004) || (uword.imm16 == 16'hC005) || (uword.imm16 == 16'hC009));

	op_size_t cp_chunk_sz;
	logic [2:0] cp_chunk_bytes;
	always_comb begin
		if (cp_rem_q >= 8'd4) begin
			cp_chunk_sz    = SZ_LONG;
			cp_chunk_bytes = 3'd4;
		end else if (cp_rem_q >= 8'd2) begin
			cp_chunk_sz    = SZ_WORD;
			cp_chunk_bytes = 3'd2;
		end else begin
			cp_chunk_sz    = SZ_BYTE;
			cp_chunk_bytes = 3'd1;
		end
	end

	op_size_t df_rerun_sz;
	always_comb begin
		case (flt_ssw_q[5:4])
			2'b01:   df_rerun_sz = SZ_BYTE;
			2'b10:   df_rerun_sz = SZ_WORD;
			2'b11:   df_rerun_sz = SZ_DEC; // 3-byte split rerun in cache_biu
			default: df_rerun_sz = SZ_LONG;
		endcase
	end

	op_size_t eff_size;
	assign eff_size = (uword.op_size != SZ_DEC) ? uword.op_size :
	                  is_cp_sz_ovr              ? cp_chunk_sz   : dec_entry.op_size;

	wire is_bf_eu_op = (uword.eu_op >= EU_BFTST) && (uword.eu_op <= EU_BFFFO);
	op_size_t eu_eff_size;
	assign eu_eff_size = (is_bf_eu_op && (ir_q[5:3] != 3'b000)) ? SZ_BYTE : eff_size;

	// -----------------------------------------------------------------------
	// MOVEC Control Register & PMMU Legality Decoders
	// -----------------------------------------------------------------------
	wire movec_rc_valid = (ctrl_ext_q[11:0] == 12'h000) ||
	                      (ctrl_ext_q[11:0] == 12'h001) ||
	                      (ctrl_ext_q[11:0] == 12'h002) ||
	                      (ctrl_ext_q[11:0] == 12'h800) ||
	                      (ctrl_ext_q[11:0] == 12'h801) ||
	                      (ctrl_ext_q[11:0] == 12'h802) ||
	                      (ctrl_ext_q[11:0] == 12'h803) ||
	                      (ctrl_ext_q[11:0] == 12'h804);

	wire is_movec_inst = (ir_q[15:1] == 15'b0100_1110_0111_101) && !in_exc_q;
	wire movec_is_vbr  = !is_movec_inst || (ctrl_ext_q[11:0] == 12'h801);
	wire movec_is_sp   = is_movec_inst && ((ctrl_ext_q[11:0] == 12'h800) ||
	                                       (ctrl_ext_q[11:0] == 12'h803) ||
	                                       (ctrl_ext_q[11:0] == 12'h804));
	wire       movec_use_rf  = movec_is_vbr || movec_is_sp;
	wire [4:0] movec_rf_addr = movec_is_vbr        ? 5'd26 :
	                           ctrl_ext_q[0]       ? 5'd17 :
	                           ctrl_ext_q[2]       ? 5'd16 : 5'd15;

	function automatic logic pmmu_fc5_ok(input logic [4:0] fc5);
		return (fc5 == 5'b00000) || (fc5 == 5'b00001) ||
		       (fc5[4:3] == 2'b01) || (fc5[4:3] == 2'b10);
	endfunction

	logic pmmu_ext_legal;
	always_comb begin
		logic ir_ctrlalt, ir_no_pc_imm;
		ir_ctrlalt   = (ir_q[5:3] == 3'b010) || (ir_q[5:3] == 3'b101) || (ir_q[5:3] == 3'b110) ||
		               ((ir_q[5:3] == 3'b111) && (ir_q[2:1] == 2'b00));
		ir_no_pc_imm = (ir_q[5:3] != 3'b111) || (ir_q[2:1] == 2'b00);
		pmmu_ext_legal = 1'b0;
		case (ctrl_ext_q[15:13])
			3'b000: begin // PMOVE TT0/TT1
				pmmu_ext_legal = ir_ctrlalt && (ctrl_ext_q[12:11] == 2'b01) &&
				                 (ctrl_ext_q[7:0] == 8'd0) && !(ctrl_ext_q[9] && ctrl_ext_q[8]);
			end
			3'b001: begin // PLOAD / PFLUSH
				case (ctrl_ext_q[12:10])
					3'b000:  pmmu_ext_legal = ir_ctrlalt && (ctrl_ext_q[8:5] == 4'd0) && pmmu_fc5_ok(ctrl_ext_q[4:0]);
					3'b001:  pmmu_ext_legal = ir_no_pc_imm && (ctrl_ext_q[9:0] == 10'd0);
					3'b100:  pmmu_ext_legal = ir_no_pc_imm && (ctrl_ext_q[9:8] == 2'b00) && pmmu_fc5_ok(ctrl_ext_q[4:0]);
					3'b110:  pmmu_ext_legal = ir_ctrlalt && (ctrl_ext_q[9:8] == 2'b00) && pmmu_fc5_ok(ctrl_ext_q[4:0]);
					default: pmmu_ext_legal = 1'b0;
				endcase
			end
			3'b010: begin // PMOVE TC / SRP / CRP
				pmmu_ext_legal = ir_ctrlalt &&
				                 ((ctrl_ext_q[12:10] == 3'b000) || (ctrl_ext_q[12:10] == 3'b010) || (ctrl_ext_q[12:10] == 3'b011)) &&
				                 (ctrl_ext_q[7:0] == 8'd0) && !(ctrl_ext_q[9] && ctrl_ext_q[8]);
			end
			3'b011: begin // PMOVE MMUSR
				pmmu_ext_legal = ir_ctrlalt && (ctrl_ext_q[12:10] == 3'b000) && (ctrl_ext_q[8:0] == 9'd0);
			end
			3'b100: begin // PTEST
				pmmu_ext_legal = ir_ctrlalt && pmmu_fc5_ok(ctrl_ext_q[4:0]) &&
				                 !(ctrl_ext_q[8] && (ctrl_ext_q[12:10] == 3'd0));
			end
			default: pmmu_ext_legal = 1'b0;
		endcase
	end

	// -----------------------------------------------------------------------
	// Unified Register File Slot & Source/Destination Bus Resolution
	// (0xC003 is the only SEQ_FAULT_FRAME op using SEL_EXT_RN_15_12, avoiding 16b imm16 compare)
	// -----------------------------------------------------------------------
	wire [3:0] dyn_ext_rn4 = (uword.au_op == AU_BRIEF_IDX) ? pipe_ext16[15:12] :
	                         (uword.au_op == AU_ADD_INDEX) ? idx_ext_q[15:12]  :
	                         is_ff_op                      ? cir_resp_q[3:0]   : ctrl_ext_q[15:12];

	function automatic void decode_rf_sel(
		input  reg_sel_t   sel,
		input  logic       is_dst,
		input  logic [15:0] ir_v,
		input  logic [15:0] cext_v,
		input  logic  [3:0] ext_rn4,
		input  logic  [3:0] movem_rn,
		input  logic        mv_use_rf,
		input  logic  [4:0] mv_rf_addr,
		input  logic        mv_is_sp,
		output logic        use_rf,
		output logic  [4:0] rf_addr,
		output logic        raw_sp,
		output logic        is_areg,
		output logic        is_a7
	);
		use_rf  = 1'b0;
		rf_addr = 5'd0;
		raw_sp  = 1'b0;
		is_areg = 1'b0;
		is_a7   = 1'b0;
		if (&{1'b0, ir_v, cext_v}) ;

		if (!sel[5]) begin
			if (!is_dst && (sel == SEL_EA_PC)) begin
				use_rf = 1'b0;
			end else begin
				use_rf  = 1'b1;
				rf_addr = sel[4:0];
				raw_sp  = (sel == SEL_ISP_SLOT) || (sel == SEL_MSP_SLOT);
				is_areg = (sel[4:0] >= 5'd8) && (sel[4:0] <= 5'd17);
				is_a7   = (sel == SEL_A7_ACT) || raw_sp;
			end
		end else begin
			case (sel)
				SEL_IR_DN_2_0: begin
					use_rf  = 1'b1;
					rf_addr = {2'b00, ir_v[2:0]};
				end
				SEL_IR_AN_2_0: begin
					use_rf  = 1'b1;
					rf_addr = {2'b01, ir_v[2:0]};
					is_areg = 1'b1;
					is_a7   = (ir_v[2:0] == 3'd7);
				end
				SEL_IR_RN_3_0: begin
					use_rf  = 1'b1;
					rf_addr = {1'b0, ir_v[3:0]};
					is_areg = ir_v[3];
					is_a7   = (ir_v[3:0] == 4'd15);
				end
				SEL_IR_DN_11_9: begin
					use_rf  = 1'b1;
					rf_addr = {2'b00, ir_v[11:9]};
				end
				SEL_IR_AN_11_9: begin
					use_rf  = 1'b1;
					rf_addr = {2'b01, ir_v[11:9]};
					is_areg = 1'b1;
					is_a7   = (ir_v[11:9] == 3'd7);
				end
				SEL_EXT_RN_15_12: begin
					use_rf  = 1'b1;
					rf_addr = {1'b0, ext_rn4};
					is_areg = ext_rn4[3];
					is_a7   = (ext_rn4 == 4'd15);
				end
				SEL_EXT_DN_14_12: begin
					use_rf  = 1'b1;
					rf_addr = {2'b00, cext_v[14:12]};
				end
				SEL_EXT_DN_2_0: begin
					use_rf  = 1'b1;
					rf_addr = {2'b00, cext_v[2:0]};
				end
				SEL_EXT_DN_8_6: begin
					use_rf  = 1'b1;
					rf_addr = is_dst ? {2'b01, cext_v[7:5]} : {2'b00, cext_v[8:6]};
					is_areg = is_dst;
					is_a7   = is_dst && (cext_v[7:5] == 3'd7);
				end
				SEL_MOVEM_RN: begin
					use_rf  = 1'b1;
					rf_addr = {1'b0, movem_rn};
					is_areg = 1'b1;
					is_a7   = (movem_rn == 4'd15);
				end
				SEL_USP_RAW: begin
					use_rf  = 1'b1;
					rf_addr = 5'd15;
					raw_sp  = 1'b1;
					is_areg = 1'b1;
					is_a7   = 1'b1;
				end
				SEL_ISP_RAW: begin
					use_rf  = 1'b1;
					rf_addr = 5'd16;
					raw_sp  = 1'b1;
					is_areg = 1'b1;
					is_a7   = 1'b1;
				end
				SEL_VBR: begin
					use_rf  = mv_use_rf;
					rf_addr = mv_rf_addr;
					raw_sp  = mv_is_sp;
					is_areg = mv_use_rf;
					is_a7   = mv_is_sp;
				end
				default: ;
			endcase
		end
	endfunction

	logic       a_use_rf, b_use_rf, d_use_rf;
	logic [4:0] a_rf_addr_dec, b_rf_addr_dec, d_rf_addr_dec;
	logic       a_raw_sp, d_raw_sp;
	logic       a_is_areg, d_is_areg;
	logic       a_is_a7, d_is_a7;

	// Port A & D share decode_rf_sel; Port B uses a compact 10-selector decode (never uses raw SP or VBR)
	always_comb begin
		decode_rf_sel(uword.a_sel, 1'b0, ir_q, ctrl_ext_q, ctrl_ext_q[15:12], 4'd0,
		              movec_use_rf, movec_rf_addr, movec_is_sp,
		              a_use_rf, a_rf_addr_dec, a_raw_sp, a_is_areg, a_is_a7);
		decode_rf_sel(uword.d_dst, 1'b1, ir_q, ctrl_ext_q, ctrl_ext_q[15:12], top_movem_reg_idx,
		              movec_use_rf, movec_rf_addr, movec_is_sp,
		              d_use_rf, d_rf_addr_dec, d_raw_sp, d_is_areg, d_is_a7);

		b_use_rf      = !uword.b_sel[5];
		b_rf_addr_dec = uword.b_sel[4:0];
		if (uword.b_sel[5]) begin
			b_use_rf = 1'b1;
			case (uword.b_sel)
				SEL_IR_DN_2_0:    b_rf_addr_dec = {2'b00, ir_q[2:0]};
				SEL_IR_AN_2_0:    b_rf_addr_dec = {2'b01, ir_q[2:0]};
				SEL_IR_RN_3_0:    b_rf_addr_dec = {1'b0,  ir_q[3:0]};
				SEL_IR_DN_11_9:   b_rf_addr_dec = {2'b00, ir_q[11:9]};
				SEL_EXT_RN_15_12: b_rf_addr_dec = {1'b0,  dyn_ext_rn4};
				SEL_EXT_DN_14_12: b_rf_addr_dec = {2'b00, ctrl_ext_q[14:12]};
				SEL_EXT_DN_2_0:   b_rf_addr_dec = {2'b00, ctrl_ext_q[2:0]};
				SEL_EXT_DN_8_6:   b_rf_addr_dec = {2'b00, ctrl_ext_q[8:6]};
				SEL_MOVEM_RN:     b_rf_addr_dec = {1'b0,  b_movem_reg_idx};
				default:          b_use_rf      = 1'b0;
			endcase
		end
	end

	wire [4:0] flt_tmp_rf_addr = flt_idx_q + 5'd5; // 18 + (flt_idx_q - 13)
	wire [4:0] a_rf_addr     = !uword.a_sel[5] ? uword.a_sel[4:0] : a_rf_addr_dec;
	wire [4:0] eff_b_rf_addr = (uword.b_sel == SEL_FAULT_INFO) ? flt_tmp_rf_addr : b_rf_addr_dec;
	wire [4:0] eff_d_rf_addr = !uword.d_dst[5] ? uword.d_dst[4:0] :
	                           (uword.d_dst == SEL_NONE)       ? flt_tmp_rf_addr : d_rf_addr_dec;

	// Format $A / $B frame output word mux (reads live datapath registers directly)
	logic [31:0] fmt_frame_word;
	always_comb begin
		case (flt_idx_q)
			5'd0:  fmt_frame_word = {16'h0000, flt_ssw_q};
			5'd1:  fmt_frame_word = {flt_sc_q, flt_sb_q};
			5'd2:  fmt_frame_word = flt_fa_q;
			5'd3:  fmt_frame_word = (uword.imm16 == 16'hA001) ? 32'd0 : flt_mar_q;
			5'd4:  fmt_frame_word = flt_dob_q;
			5'd5:  fmt_frame_word = (uword.imm16 == 16'hA001) ? 32'd0 : (flt_bf_q ? bf_off_q : au_latched_q);
			5'd6:  fmt_frame_word = flt_upc_state_q[31:0];
			5'd7:  fmt_frame_word = flt_baddr_q;
			5'd8:  fmt_frame_word = {flt_kind_q, flt_part_q[24], tr_t1_q, tr_t0_q, chg_flow_q, uflags_q, flt_bf_q, 4'h0, flt_upc_state_q[47:32]};
			5'd9:  fmt_frame_word = mdr_q;
			5'd10: fmt_frame_word = {3'd0, bf_w_q, flt_part_q[23:0]};
			5'd11: fmt_frame_word = {ir_q, ctrl_ext_q};
			5'd12: fmt_frame_word = {idx_ext_q, movem_mask_q};
			default: fmt_frame_word = rf_b_rdata;
		endcase
	end

	// Split SEL_FAULT_INFO read muxes (keeps 14-word Format $B mux off a_bus & eu_b_bus)
	wire [7:0] cp_ea_stride8 = ((cp_rem_q == 8'd1) && (ir_q[2:0] == 3'd7)) ? 8'd2 : cp_rem_q;
	logic [7:0] fault_info_a_byte;
	always_comb begin
		if ((uword.d_dst == SEL_VEC_VA) && (uword.eu_op == EU_ADD)) begin
			fault_info_a_byte = spurious_iack_q ? 8'd0 : {3'd0, irq_lvl_q, 2'b00};
		end else if ((uword.d_dst == SEL_VEC_VA) && (uword.eu_op == EU_PASS_A)) begin
			fault_info_a_byte = {2'b10, ir_q[3:0], 2'b00};
		end else begin
			fault_info_a_byte = cp_rem_q;
		end
	end

	logic [31:0] fault_info_b_eu;
	always_comb begin
		if (is_ff_op && (uword.imm16 == 16'hC006)) begin
			fault_info_b_eu = {24'd0, cp_ea_stride8};
		end else if (is_ff_op && (uword.imm16 == 16'hC007)) begin
			fault_info_b_eu = {24'd0, cp_is_mult_q ? 8'd12 : cp_ea_stride8};
		end else if (is_ff_op && (uword.imm16 == 16'hC008)) begin
			fault_info_b_eu = (cp_is_mult_q && (ir_q[5:3] == 3'b100) && (cp_sub_q == 2'd2))
			                ? 32'hFFFF_FFEC : {29'd0, cp_chunk_bytes};
		end else if (is_ff_op && (uword.imm16 == 16'hBF01)) begin
			fault_info_b_eu = bf_off_q;
		end else begin
			fault_info_b_eu = {{3{bf_off_q[31]}}, bf_off_q[31:3]};
		end
	end

	// SEL_IR_QUICK read mux
	logic [31:0] ir_quick_mux;
	always_comb begin
		case (ir_q[15:12])
			4'h6, 4'h7: ir_quick_mux = {{24{ir_q[7]}}, ir_q[7:0]};
			4'hF:       ir_quick_mux = {16'd0, ir_q};
			default:    ir_quick_mux = (ir_q[11:9] == 3'd0) ? 32'd8 : {29'd0, ir_q[11:9]};
		endcase
	end

	// MOVEC dynamic control-register read mux (VBR/USP/MSP/ISP reside in MLAB regfile)
	logic [31:0] movec_rc_rdata;
	always_comb begin
		case (ctrl_ext_q[11:0])
			12'h000: movec_rc_rdata = {29'd0, sfc_q};
			12'h001: movec_rc_rdata = {29'd0, dfc_q};
			12'h002: movec_rc_rdata = cacr_q;
			12'h802: movec_rc_rdata = caar_q;
			default: movec_rc_rdata = rf_a_rdata;
		endcase
	end

	// MC68020/MC68030 MOVEM <list>, -(An) base-register decrement rule (write data only)
	wire        movem_is_own_an = movem_predec_dir && (top_movem_reg_idx == {1'b1, ir_q[2:0]});

	wire [31:0] pmmu_dout_mux = ((uword.mem_op == MEM_PMMU_RMW_WR) ||
	                             ((uword.pmmu_op == PMMU_REG_RD) && uword.imm16[3])) ? pmmu_dout_hi : pmmu_dout_lo;

	// Fast dedicated source muxes for A-bus, EU B-bus, MAR-load, and Memory WDATA
	logic [31:0] a_bus;
	always_comb begin
		if (uword.eu_op == EU_MASK_CLR_BIT) begin
			a_bus = {16'd0, movem_mask_q};
		end else if (a_use_rf) begin
			a_bus = rf_a_rdata;
		end else if (uword.a_sel == SEL_EA_PC) begin
			a_bus = next_stream_pc;
		end else begin
			case (uword.a_sel)
				SEL_PC:          a_bus = exc_pc_q;
				SEL_SR:          a_bus = {16'd0, sr_q};
				SEL_CCR:         a_bus = {24'd0, 3'b000, sr_q[4:0]};
				SEL_VBR:         a_bus = movec_rc_rdata;
				SEL_MDR:         a_bus = mdr_q;
				SEL_MAR:         a_bus = mar_out;
				SEL_AU_OUT:      a_bus = (uword.au_op == AU_CONSUME_EXT32) ? pipe_ext32 : au_latched_q;
				SEL_PMMU_DOUT:   a_bus = pmmu_dout_mux;
				SEL_UIMM16_ZX:   a_bus = {16'd0, uword.imm16};
				SEL_PIPE_EXT_SX: a_bus = {{16{pipe_ext16[15]}}, pipe_ext16};
				SEL_IR_QUICK:    a_bus = ir_quick_mux;
				SEL_FAULT_INFO:  a_bus = {24'd0, fault_info_a_byte};
				default:         a_bus = 32'd0;
			endcase
		end
	end

	logic [31:0] mar_load_bus;
	always_comb begin
		if (a_use_rf) begin
			mar_load_bus = rf_a_rdata;
		end else begin
			case (uword.a_sel)
				SEL_UIMM16_ZX:  mar_load_bus = {16'd0, uword.imm16};
				SEL_PMMU_DOUT:  mar_load_bus = pmmu_dout_lo;
				SEL_FAULT_INFO: mar_load_bus = 32'hFFFF_FFF1 | {28'd0, irq_lvl_q, 1'b0};
				default:        mar_load_bus = 32'd0;
			endcase
		end
	end

	logic [31:0] b_bus;
	always_comb begin
		if (b_use_rf) begin
			b_bus = rf_b_rdata;
		end else begin
			case (uword.b_sel)
				SEL_MDR:        b_bus = mdr_q;
				SEL_UIMM16_ZX:  b_bus = {16'd0, uword.imm16};
				SEL_UIMM16_SX:  b_bus = {{16{uword.imm16[15]}}, uword.imm16};
				SEL_IR_QUICK:   b_bus = ir_quick_mux;
				SEL_FAULT_INFO: b_bus = fault_info_b_eu;
				default:        b_bus = 32'd0;
			endcase
		end
	end

	wire [5:0] quick_sh_cnt   = (ir_q[11:9] == 3'd0) ? 6'd8 : {3'd0, ir_q[11:9]};
	wire [5:0] fast_shift_cnt = (uword.b_sel == SEL_UIMM16_ZX) ? uword.imm16[5:0] :
	                            (uword.b_sel == SEL_IR_QUICK)  ? quick_sh_cnt     : rf_dn11_9_lo6;

	// Fast 5:1 PC redirect source mux (all AU_LOAD_PC_A microinstructions use EU_PASS_A on one of these 5 sources)
	wire [31:0] pc_load_src = (uword.a_sel == SEL_MDR)   ? mdr_q          :
	                          (uword.a_sel == SEL_MAR)   ? mar_out        :
	                          (uword.a_sel == SEL_EA_PC) ? next_stream_pc :
	                          (uword.a_sel == SEL_PC)    ? exc_pc_q       : rf_a_rdata;

	// Single shared 32-bit +/-2/-4 incrementer for MOVEM -(An) own-An write, Format $B B1FF restart PC, and fault BADDR+2
	wire        inc32_is_movem = (uword.b_sel == SEL_MOVEM_RN);
	wire        inc32_is_b1ff  = !inc32_is_movem && is_b1ff_restore;
	wire [31:0] inc32_base     = inc32_is_movem ? rf_b_rdata :
	                             inc32_is_b1ff  ? flt_baddr_q :
	                             ((uword.au_op == AU_LOAD_PC_A) ? pc_load_src : pipe_ir_pc);
	wire [31:0] inc32_delta    = inc32_is_movem ? ((eff_size == SZ_WORD) ? 32'hFFFF_FFFE : 32'hFFFF_FFFC) :
	                             inc32_is_b1ff  ? 32'hFFFF_FFFE : 32'h0000_0002;
	wire [31:0] inc32_out      = inc32_base + inc32_delta;

	// Dedicated memory write-data mux keyed solely on b_sel (completely decoupled from 23:1 a_bus!)
	wire [31:0] movem_wdata = ((uword.b_sel == SEL_MOVEM_RN) && movem_is_own_an) ? inc32_out : rf_b_rdata;
	logic [31:0] mem_wdata_no_fmt;
	always_comb begin
		if (b_use_rf) begin
			mem_wdata_no_fmt = movem_wdata;
		end else begin
			case (uword.b_sel)
				SEL_MDR:        mem_wdata_no_fmt = mdr_q;
				SEL_PC:         mem_wdata_no_fmt = exc_pc_q;
				SEL_SR:         mem_wdata_no_fmt = {16'd0, sr_q};
				SEL_CCR:        mem_wdata_no_fmt = {24'd0, 3'b000, sr_q[4:0]};
				SEL_PMMU_DOUT:  mem_wdata_no_fmt = pmmu_dout_mux;
				SEL_IR_QUICK:   mem_wdata_no_fmt = {ctrl_ext_q, ir_q};
				SEL_FAULT_INFO: mem_wdata_no_fmt = exc_inst_addr_q;
				default:        mem_wdata_no_fmt = 32'd0;
			endcase
		end
	end
	wire [31:0] mem_wdata_bus = (is_ff_op && ((uword.imm16 == 16'hA001) || (uword.imm16 == 16'hB001)))
	                          ? fmt_frame_word : mem_wdata_no_fmt;

	// -----------------------------------------------------------------------
	// Memory & PMMU Control Signal Generation (df_rerun_active is purely registered off DF01!)
	// -----------------------------------------------------------------------
	wire df_rerun_active = df_rerun_act_q && !in_pmmu_walk;
	wire dmem_suppressed = (rte_mdr_ready_q || rte_wr_done_q) && !in_pmmu_walk &&
	                       (uword.mem_op != MEM_PMMU_RD) && (uword.mem_op != MEM_PMMU_RMW_WR);
	wire uword_dmem_req  = (uword.mem_op != MEM_NOP) && !dmem_suppressed;
	wire dmem_active     = df_rerun_active || uword_dmem_req;

	mem_op_t eff_mem_op;
	assign eff_mem_op = df_rerun_active ? (flt_ssw_q[6] ? MEM_RD_SFC : MEM_WR_DFC) :
	                    dmem_suppressed ? MEM_NOP : uword.mem_op;

	wire is_cp_pcrel_rd = is_ff_op && (uword.imm16 == 16'hC004) &&
	                      (uword.mem_op == MEM_RD_DATA) && PCREL_PROGRAM_SPACE && (ir_q[5:1] == 5'b111_01);

	wire [2:0] prog_fc_cur = {sr_q[13], 2'b10};
	wire [2:0] data_fc_cur = {sr_q[13], 2'b01};

	wire [2:0] dmem_fc_sel = df_rerun_active ? flt_ssw_q[2:0] :
	                         ((uword.mem_op == MEM_RD_PROG) || is_cp_pcrel_rd) ? (PCREL_PROGRAM_SPACE ? prog_fc_cur : data_fc_cur) :
	                         ((uword.mem_op == MEM_RD_SUPV_DATA) ||
	                          (uword.mem_op == MEM_WR_SUPV_DATA) ||
	                          (uword.mem_op == MEM_PMMU_RD)      ||
	                          (uword.mem_op == MEM_PMMU_RMW_WR)) ? 3'b101 :
	                         (uword.mem_op == MEM_RD_SFC)        ? sfc_q  :
	                         (uword.mem_op == MEM_WR_DFC)        ? dfc_q  :
	                         ((uword.mem_op == MEM_CIR_RD) ||
	                          (uword.mem_op == MEM_CIR_WR) ||
	                          (uword.mem_op == MEM_IACK))        ? 3'b111 : data_fc_cur;

	wire dmem_is_rw = (eff_mem_op != MEM_WR_DATA) &&
	                  (eff_mem_op != MEM_WR_SUPV_DATA) &&
	                  (eff_mem_op != MEM_WR_DFC) &&
	                  (eff_mem_op != MEM_RMW_WR) &&
	                  (eff_mem_op != MEM_CIR_WR) &&
	                  (eff_mem_op != MEM_PMMU_RMW_WR);

	wire dmem_is_rmw = (eff_mem_op == MEM_RMW_RD) || (eff_mem_op == MEM_PMMU_RMW_WR);
	wire dmem_is_cir = (eff_mem_op == MEM_CIR_RD) || (eff_mem_op == MEM_CIR_WR);
	wire dmem_is_phys= (eff_mem_op == MEM_PMMU_RD) || (eff_mem_op == MEM_PMMU_RMW_WR);
	wire dmem_no_atc = dmem_is_phys || dmem_is_cir || (eff_mem_op == MEM_IACK) || (eff_mem_op == MEM_RMW_REL);

	wire [4:0]  cir_reg5      = is_cp_sz_ovr ? 5'h10 : mar_out[4:0];
	wire [31:0] cir_full_addr = {12'd0, 4'h2, ir_q[11:9], 8'd0, cir_reg5};
	wire [31:0] eff_dmem_la   = dmem_is_cir ? cir_full_addr : mar_out;

	// A bit field in memory touches only the bytes it spans: 1 to 3 instead of the long the microcode
	// asks for (0x319 reads it, 0x321 writes it back; a field of 25 bits or more keeps the long, and
	// the fifth byte its own cycle at 0x31E / 0x326).  The field stays left-justified in MDR, as the
	// EU expects.  A fault in one of these accesses is marked in the frame (flt_bf_q), which then
	// carries the bit offset in place of the AU latch, dead by then: the handler's own bit-field
	// instructions would otherwise leave theirs behind for the resumed one.
	localparam logic [10:0] UPC_BF_MEM_RD = 11'h319, UPC_BF_MEM_WR = 11'h321,
	                        UPC_BF_MEM_RD5 = 11'h31E, UPC_BF_MEM_WR5 = 11'h326;
	wire       bf_acc       = ((upc_cur == UPC_BF_MEM_RD)  || (upc_cur == UPC_BF_MEM_WR) ||
	                           (upc_cur == UPC_BF_MEM_RD5) || (upc_cur == UPC_BF_MEM_WR5)) && !in_pmmu_walk;
	wire [5:0] bf_span_bits = {3'd0, bf_off_q[2:0]} + ((bf_w_q == 5'd0) ? 6'd32 : {1'b0, bf_w_q});
	wire [1:0] bf_span_n    = (bf_span_bits > 6'd24) ? 2'd0 :
	                          (bf_span_bits > 6'd16) ? 2'd3 :
	                          (bf_span_bits > 6'd8)  ? 2'd2 : 2'd1;
	wire       bf_trim      = ((upc_cur == UPC_BF_MEM_RD) || (upc_cur == UPC_BF_MEM_WR)) &&
	                          !df_rerun_active && !in_pmmu_walk && (bf_span_n != 2'd0);
	wire [1:0] bf_trim_n    = bf_trim ? bf_span_n : 2'd0;
	function automatic logic [31:0] bf_left(input logic [31:0] d, input logic [1:0] n);
		case (n)
			2'd1:    return {d[7:0],  24'd0};
			2'd2:    return {d[15:0], 16'd0};
			2'd3:    return {d[23:0], 8'd0};
			default: return d;
		endcase
	endfunction
	function automatic logic [31:0] bf_right(input logic [31:0] d, input logic [1:0] n);
		case (n)
			2'd1:    return {24'd0, d[31:24]};
			2'd2:    return {16'd0, d[31:16]};
			2'd3:    return {8'd0,  d[31:8]};
			default: return d;
		endcase
	endfunction
	wire [31:0] eff_dmem_wdata= df_rerun_active ? flt_dob_q : bf_right(mem_wdata_bus, bf_trim_n);
	op_size_t   eff_dmem_size;
	assign eff_dmem_size = df_rerun_active       ? df_rerun_sz :
	                       (bf_trim_n == 2'd1)   ? SZ_BYTE     :
	                       (bf_trim_n == 2'd2)   ? SZ_WORD     :
	                       (bf_trim_n == 2'd3)   ? SZ_DEC      : eff_size;

	// Cross-256B unaligned split decode (same-256B splits stay in cache_biu fast path)
	wire [2:0] d_op_bytes = (eff_mem_op == MEM_IACK)   ? 3'd1 :
	                        (eff_dmem_size == SZ_BYTE) ? 3'd1 :
	                        (eff_dmem_size == SZ_WORD) ? 3'd2 :
	                        (eff_dmem_size == SZ_DEC)  ? 3'd3 : 3'd4;
	wire [2:0] d_avail_p1 = 3'd4 - {1'b0, eff_dmem_la[1:0]};
	wire [2:0] d_p1_bytes = (d_op_bytes <= d_avail_p1) ? d_op_bytes : d_avail_p1;
	wire [2:0] d_p2_bytes = d_op_bytes - d_p1_bytes;
	wire       d_two_part = (eff_mem_op != MEM_IACK) && (d_p1_bytes < d_op_bytes);
	wire       d_cross_256b = dmem_active && !dmem_no_atc && d_two_part && (&eff_dmem_la[7:2]);

	op_size_t  d_p1_size, d_p2_size, biu_req_dmem_size;
	always_comb begin
		case (d_p1_bytes)
			3'd1:    d_p1_size = SZ_BYTE;
			3'd2:    d_p1_size = SZ_WORD;
			3'd3:    d_p1_size = SZ_DEC;
			default: d_p1_size = SZ_LONG;
		endcase
		case (d_p2_bytes)
			3'd1:    d_p2_size = SZ_BYTE;
			3'd2:    d_p2_size = SZ_WORD;
			3'd3:    d_p2_size = SZ_DEC;
			default: d_p2_size = SZ_LONG;
		endcase
	end
	assign biu_req_dmem_size = d_cross_256b ? (cross_p2_q ? d_p2_size : d_p1_size) : eff_dmem_size;

	wire [31:0] cross_p2_la = {cross_p2_la_hi_q, 8'h00};
	wire [31:0] cur_dmem_la = (cross_p2_q && !dmem_no_atc) ? cross_p2_la : eff_dmem_la;

	logic [31:0] cross_p1_wdata, cross_p2_wdata;
	always_comb begin
		case (d_p2_bytes)
			3'd1: begin
				cross_p1_wdata = {8'd0,  eff_dmem_wdata[31:8]};
				cross_p2_wdata = {24'd0, eff_dmem_wdata[7:0]};
			end
			3'd2: begin
				cross_p1_wdata = {16'd0, eff_dmem_wdata[31:16]};
				cross_p2_wdata = {16'd0, eff_dmem_wdata[15:0]};
			end
			default: begin
				cross_p1_wdata = {24'd0, eff_dmem_wdata[31:24]};
				cross_p2_wdata = {8'd0,  eff_dmem_wdata[23:0]};
			end
		endcase
	end
	wire [31:0] biu_req_wdata = d_cross_256b ? (cross_p2_q ? cross_p2_wdata : cross_p1_wdata) : eff_dmem_wdata;

	wire [1:0] cur_siz_enc    = (eff_dmem_size == SZ_BYTE) ? 2'b01 :
	                            (eff_dmem_size == SZ_WORD) ? 2'b10 :
	                            (eff_dmem_size == SZ_DEC)  ? 2'b11 : 2'b00;
	wire [1:0] d_p2_siz_enc   = (d_p2_size == SZ_BYTE) ? 2'b01 :
	                            (d_p2_size == SZ_WORD) ? 2'b10 :
	                            (d_p2_size == SZ_DEC)  ? 2'b11 : 2'b00;
	wire [1:0] fault_siz_enc  = (d_cross_256b && cross_p2_q) ? d_p2_siz_enc : cur_siz_enc;
	wire [31:0] eff_dmem_rdata = bf_left((cross_p2_q && d_cross_256b && !dmem_berr)
	                           ? merge_rerun_read(cross_p1_data_q, dmem_rdata[23:0], d_p2_siz_enc)
	                           : dmem_rdata, bf_trim_n);

	// PMMU register selector & FC argument
	logic [2:0] eff_pmmu_reg_sel;
	always_comb begin
		if (uword.imm16[2:0] == 3'd7) begin
			if (ctrl_ext_q[15:13] == 3'b000)
				eff_pmmu_reg_sel = ctrl_ext_q[10] ? 3'd4 : 3'd3;
			else if (ctrl_ext_q[15:13] == 3'b010)
				eff_pmmu_reg_sel = (ctrl_ext_q[12:10] == 3'b000) ? 3'd0 :
				                   (ctrl_ext_q[12:10] == 3'b010) ? 3'd1 : 3'd2;
			else
				eff_pmmu_reg_sel = 3'd5;
		end else begin
			eff_pmmu_reg_sel = uword.imm16[2:0];
		end
	end

	wire [2:0] eff_pmmu_fc_arg = (ctrl_ext_q[4:3] == 2'b10) ? ctrl_ext_q[2:0] :
	                             (ctrl_ext_q[4:3] == 2'b01) ? rf_fc_dn_lo3    :
	                             (ctrl_ext_q[4:0] == 5'd1)  ? dfc_q           : sfc_q;

	// -----------------------------------------------------------------------
	// Condition Selector Mux & Hardware CIR / <ea> Multi-Way Dispatch
	// -----------------------------------------------------------------------
	wire irq_pend_unmasked = nmi_pend || (ipl_level > sr_q[10:8]);
	wire is_cp_cond_inst   = (ir_q[15:9] == 7'b1111_001) &&
	                         ((ir_q[8:6] == 3'b001) || (ir_q[8:6] == 3'b010) || (ir_q[8:6] == 3'b011));
	wire cir_is_null_prim  = !cir_resp_q[13] && (cir_resp_q[12:9] == 4'b0100);
	wire cir_null_busy     = cir_resp_q[15] || (tr_t1_q && !cir_resp_q[1] && !is_cp_cond_inst);
	wire cir_busy_cond     = !cir_resp_q[14] && cir_is_null_prim && cir_null_busy;
	wire cir_is_exc_prim   = !cir_resp_q[15] && !cir_resp_q[13] &&
	                         (cir_resp_q[12:10] == 3'b111) && (cir_resp_q[9:8] != 2'b11);
	wire cir_exc_cond      = !cir_resp_q[14] && cir_is_exc_prim;
	wire cir_is_creg_prim  = !cir_resp_q[13] && (cir_resp_q[12:8] == 5'b01100);
	wire cir_is_mult_prim  = (cir_resp_q[12:8] == 5'b00001);
	wire cir_is_ea_prim    = (cir_resp_q[12:11] == 2'b10);

	// MC68030UM Table 10-4 ValidEA & §10.4.10 FMOVEM.X effective address legality
	wire cp_ea_dn      = (ir_q[5:3] == 3'b000);
	wire cp_ea_an      = (ir_q[5:3] == 3'b001);
	wire cp_ea_pi      = (ir_q[5:3] == 3'b011);
	wire cp_ea_pd      = (ir_q[5:3] == 3'b100);
	wire cp_ea_bad     = (ir_q[5:3] == 3'b111) && (ir_q[2] && (ir_q[1] || ir_q[0]));
	wire cp_ea_pc_i    = (ir_q[5:3] == 3'b111) && (ir_q[2] || ir_q[1]);
	wire cp_ea_imm     = (ir_q[5:0] == 6'b111_100);
	wire cp_ea_is_alt  = !cp_ea_pc_i;
	wire cp_ea_is_data = !cp_ea_an;
	wire cp_ea_is_mem  = !cp_ea_dn && !cp_ea_an;
	wire cp_ea_is_ctrl = cp_ea_is_mem && !cp_ea_pi && !cp_ea_pd && !cp_ea_imm;

	wire cp_vea_cat_ok = (cir_resp_q[9:8] == 2'b00) ? cp_ea_is_ctrl :
	                     (cir_resp_q[9:8] == 2'b01) ? cp_ea_is_data :
	                     (cir_resp_q[9:8] == 2'b10) ? cp_ea_is_mem  : 1'b1;
	wire cp_vea_ok     = !cp_ea_bad && cp_vea_cat_ok && (cir_resp_q[10] || cp_ea_is_alt);
	wire cp_mult_ea_ok = !cp_ea_bad &&
	                     (cir_resp_q[13] ? ((cp_ea_is_ctrl && cp_ea_is_alt) || cp_ea_pd)
	                                     : (cp_ea_is_ctrl || cp_ea_pi));

	wire cir_prim_valid = cir_is_null_prim || cir_is_exc_prim || cir_is_creg_prim ||
	                      (cir_is_mult_prim && cp_mult_ea_ok) ||
	                      (cir_is_ea_prim && cp_vea_ok);

	logic [2:0] cir_disp_idx;
	always_comb begin
		if (!cir_prim_valid)
			cir_disp_idx = 3'd7;
		else if (cir_resp_q[14])
			cir_disp_idx = 3'd0;
		else if (cir_is_null_prim)
			cir_disp_idx = cir_null_busy ? 3'd1 : 3'd3;
		else if (cir_is_exc_prim)
			cir_disp_idx = 3'd2;
		else if (cir_is_creg_prim)
			cir_disp_idx = 3'd4;
		else if (cir_is_mult_prim)
			cir_disp_idx = 3'd5;
		else
			cir_disp_idx = 3'd6;
	end

	wire cp_fast_mem_ok = !cir_is_mult_prim && (cir_resp_q[7:0] != 8'd0);
	wire cp_an_fast     = (ir_q[5:3] == 3'b010) && cp_fast_mem_ok;
	wire cp_d16_fast    = (ir_q[5:3] == 3'b101) && cp_fast_mem_ok;
	wire [3:0] cp_ea_disp_idx = (ir_q[5:4] == 2'b00)  ? {3'b000, cir_resp_q[13]}         :
	                            cp_an_fast            ? (cir_resp_q[13] ? 4'd14 : 4'd12) :
	                            cp_d16_fast           ? (cir_resp_q[13] ? 4'd15 : 4'd13) :
	                            (ir_q[5:3] != 3'b111) ? {1'b0, ir_q[5:3]}                :
	                                                    (4'd7 + {1'b0, ir_q[2:0]});

	wire ef_no_ind = (pipe_ext16[2:0] == 3'b000);
	logic [2:0] ef_disp_idx;
	always_comb begin
		if (!ef_no_ind) begin
			ef_disp_idx = 3'd7;
		end else if (!pipe_ext16[7]) begin
			case ({pipe_ext16[6], pipe_ext16[5:4]})
				3'b0_00, 3'b0_01: ef_disp_idx = 3'd0;
				3'b0_10:          ef_disp_idx = 3'd1;
				3'b0_11:          ef_disp_idx = 3'd2;
				3'b1_00, 3'b1_01: ef_disp_idx = 3'd3;
				3'b1_10:          ef_disp_idx = 3'd4;
				default:          ef_disp_idx = 3'd5;
			endcase
		end else if (!pipe_ext16[6] && (pipe_ext16[5:4] == 2'b11)) begin
			ef_disp_idx = 3'd6;
		end else begin
			ef_disp_idx = 3'd7;
		end
	end

	wire cp_rem_nz     = (cp_rem_q != 8'd0);
	wire cp_rem_ge4    = (cp_rem_q[7:2] != 6'd0);
	wire cp_rem_gt4    = cp_rem_ge4 && (cp_rem_q != 8'd4);
	wire is_c005_uword = is_ff_op && (uword.imm16 == 16'hC005);
	wire is_c008_uword = is_ff_op && ((uword.imm16 == 16'hC008) || (uword.imm16 == 16'hC009));
	wire cp_more_cond  = is_c008_uword  ? (cp_rem_gt4 || (cp_rem_q == 8'd3)) :
	                     is_c005_uword  ? cp_rem_gt4                         :
	                     uword.imm16[2] ? cp_rem_ge4                         : cp_rem_nz;

	logic cir_bit_cond;
	always_comb begin
		case (uword.imm16[1:0])
			2'd0:    cir_bit_cond = cir_resp_q[13];
			2'd1:    cir_bit_cond = cir_resp_q[0];
			2'd2:    cir_bit_cond = cir_resp_q[13] || !cp_rem_nz;
			default: cir_bit_cond = cir_resp_q[14];
		endcase
	end

	wire [5:0] bf_eff_w6    = (bf_w_q == 5'd0) ? 6'd32 : {1'b0, bf_w_q};
	wire       bf_mem_5b    = ({3'd0, bf_off_q[2:0]} + bf_eff_w6) > 6'd32;

	logic cond_mux;
	always_comb begin
		case (uword.cond_sel)
			COND_ALWAYS:         cond_mux = 1'b1;
			COND_NEVER:          cond_mux = 1'b0;
			COND_IR_CC:          cond_mux = ir_cc_true;
			COND_IR_CC_INV:      cond_mux = ~ir_cc_true;
			COND_EU_Z:           cond_mux = uflags_q[2];
			COND_EU_NZ:          cond_mux = ~uflags_q[2];
			COND_EU_N:           cond_mux = uflags_q[3];
			COND_EU_PL:          cond_mux = ~uflags_q[3];
			COND_EU_C:           cond_mux = uflags_q[0];
			COND_EU_NC:          cond_mux = ~uflags_q[0];
			COND_EU_V:           cond_mux = sr_q[1];
			COND_SR_S:           cond_mux = sr_q[13];
			COND_SR_M:           cond_mux = sr_q[12];
			COND_MOVEM_MORE:     cond_mux = (uword.eu_op == EU_MASK_CLR_BIT)
			                              ? top_movem_more_next : top_movem_mask_nz;
			COND_LOOP_NZ:        cond_mux = in_bus_fault_q
			                              ? (flt_idx_q != (uword.imm16[0] ? 5'd6 : 5'd21))
			                              : top_movem_mask_nz;
			COND_EXT_FULL:       cond_mux = pipe_ext16[8];
			COND_EA_IS_REG:      cond_mux = (ir_q[5:4] == 2'b00);
			COND_DIV_ZERO:       cond_mux = eu_div_zero;
			COND_CHK_TRAP:       cond_mux = chk_trap_q;
			COND_MEM_AVEC:       cond_mux = avec_q;
			COND_CIR_BUSY:       cond_mux = cir_busy_cond;
			COND_CIR_EXC:        cond_mux = cir_exc_cond;
			COND_PMMU_DONE:      cond_mux = pmmu_walk_done;
			COND_PMMU_FAULT:     cond_mux = (!in_pmmu_walk && in_bus_fault_q)
			                              ? flt_ver_err_q : pmmu_walk_fault;
			COND_PMMU_NEED_UM:   cond_mux = pmmu_walk_need_um;
			COND_PMMU_LONG_DESC: cond_mux = pmmu_walk_long_desc;
			COND_BF_MEM_5B:      cond_mux = bf_mem_5b;
			COND_RTE_FMT_SHORT:  cond_mux = (ctrl_ext_q[15:12] == 4'h0) || (ctrl_ext_q[15:12] == 4'h1);
			COND_RTE_FMT_LONG:   cond_mux = (ctrl_ext_q[15:12] == 4'hA) || (ctrl_ext_q[15:12] == 4'hB);
			COND_CIR_BIT:        cond_mux = cir_bit_cond;
			COND_CP_MORE:        cond_mux = cp_more_cond;
			COND_CIR_AGAIN:      cond_mux = cir_null_busy;
			default:             cond_mux = 1'b0;
		endcase
	end

	// -----------------------------------------------------------------------
	// Stall, Synchronous Fault & Instruction Boundary Exception Logic
	// -----------------------------------------------------------------------
	wire need_ext16_now = (uword.au_op == AU_CONSUME_EXT16) ||
	                      (uword.au_op == AU_DISP16)        ||
	                      (uword.au_op == AU_PC_DISP16)     ||
	                      (uword.au_op == AU_BRIEF_IDX)     ||
	                      (uword.cond_sel == COND_EXT_FULL);
	wire need_ext32_now = (uword.au_op == AU_CONSUME_EXT32);

	wire ext_stall      = (need_ext16_now && !pipe_ext16_valid) ||
	                      (need_ext32_now && !pipe_ext32_valid);

	wire dmem_phase_done = dmem_ready && (!d_cross_256b || cross_p2_q);
	wire mem_wait_req    = (uword.wait_mem_eu && uword_dmem_req) || df_rerun_active;
	wire mem_stall       = mem_wait_req && !dmem_phase_done;
	wire nop_wpb_stall  = (ir_q == 16'h4E71) && !in_exc_q && (uword.seq_op == SEQ_END_INST) &&
	                      !wpb_empty && !late_fault_valid;
	wire wpb_drain_stall= (is_ff_op && ((uword.imm16 == 16'hA000) || (uword.imm16 == 16'hB000)) && !wpb_empty) ||
	                      nop_wpb_stall;

	wire reset_inst_act = (uword.seq_op == SEQ_SPECIAL) && uword.imm16[0];
	wire reset_stall    = reset_inst_act && (reset_cnt_q != 10'd511);

	wire stop_inst_act  = (uword.seq_op == SEQ_SPECIAL) && uword.imm16[1];
	wire stop_stall     = stop_inst_act && !irq_pend_unmasked;

	wire pmmu_walk_req_raw = dmem_active && !dmem_no_atc && lu_need_walk;

	// Ifetch ATC walk when no data op is active and pipe needs a fetch across an unmapped page
	wire pipe_starved_for_fetch = ((!pipe_ir_valid && (upc_cur == UPC_IDLE_DISPATCH)) ||
	                               (need_ext16_now && !pipe_ext16_valid) ||
	                               (need_ext32_now && !pipe_ext32_valid)) &&
	                              (uword.au_op != AU_LOAD_PC_A) && !is_b1ff_restore;
	wire ifetch_need_walk  = !dmem_active && pipe_starved_for_fetch && lu_need_walk && !in_pmmu_walk;
	wire any_pmmu_walk_req = pmmu_walk_req_raw || ifetch_need_walk;
	wire any_walk_enter    = any_pmmu_walk_req && !in_pmmu_walk;

	// Synchronous mid-instruction faults
	wire cir_init_step     = is_ff_op && (uword.imm16 == 16'hC000);
	wire cir_init_berr     = dmem_active && dmem_is_cir && dmem_ready && dmem_berr && cir_init_step;
	wire sync_mmu_fault    = dmem_active && !dmem_no_atc && !lu_need_walk && (lu_fault_berr || lu_fault_wp);
	wire sync_dmem_berr    = dmem_active && !dmem_is_phys && (eff_mem_op != MEM_IACK) &&
	                         !cir_init_step && dmem_ready && dmem_berr;
	wire sync_held_wpb_flt = uword_dmem_req && late_fault_valid && !in_bus_fault_q;
	wire sync_ext_fault    = !in_bus_fault_q &&
	                         ((need_ext16_now && (pipe_stage_c_fault || pipe_ext_flt_latched)) ||
	                          (need_ext32_now && (pipe_stage_c_fault || pipe_stage_b_fault || pipe_ext_flt_latched)));
	wire movec_ill_trap    = is_ff_op && (uword.imm16 == 16'hE000) && !movec_rc_valid;
	wire pmmu_ill_trap     = is_ff_op && (uword.imm16 == 16'hF000) && !pmmu_ext_legal;
	wire pmmu_cfg_trap     = is_ff_op && (uword.imm16 == 16'hF001) && pmmu_cfg_err;

	wire double_bus_fault  = in_bus_fault_q && (sync_mmu_fault || sync_dmem_berr || (late_fault_valid && !late_fault_ack_q));

	// Format $B RTE restart vs continuation decode
	wire b1ff_is_restart = flt_ssw_q[7] || (flt_kind_q == FLT_BOUNDARY);
	wire [31:0] b1ff_restart_pc = (flt_ssw_q[7] && !flt_ssw_q[8]) ? inc32_out : exc_pc_q;

	// Instruction boundary state (ready to check boundary exceptions or dispatch next IR)
	wire is_pc_flush_now   = (uword.au_op == AU_LOAD_PC_A) || (is_b1ff_restore && b1ff_is_restart);
	wire at_boundary_ready = (seq_pending_dispatch ||
	                          ((uword.seq_op == SEQ_END_INST) &&
	                           (uword.au_op != AU_ADVANCE_IR) &&
	                           !is_pc_flush_now)) &&
	                         !in_pmmu_walk;

	wire irq_wait_wpb_stall = at_boundary_ready && !late_fault_valid && !trace_pend_q &&
	                          irq_pend_unmasked && !wpb_empty;

	wire stall_seq = halted_q || ext_stall || (mem_stall && !sync_mmu_fault && !sync_held_wpb_flt) ||
	                 eu_busy || wpb_drain_stall || reset_stall || stop_stall || irq_wait_wpb_stall;

	// Fast pipe/redirect enable: AU_LOAD_PC_A / AU_ADVANCE_IR / AU_CONSUME_EXT* / AU_DISP16 / AU_PC_DISP16 / AU_BRIEF_IDX
	// never co-occur with MEM_* or EU_MUL/DIV_START, so pipe shifts & odd-PC checks never wait on PMMU/BIU/EU!
	wire pipe_fast_ok = ce && !reset && !halted_q && !ext_stall && !wpb_drain_stall &&
	                    !reset_stall && !stop_stall && !sync_ext_fault;

	// Odd-PC Address Error on AU_LOAD_PC_A (computed directly from fast 5:1 pc_load_src)
	wire next_pc_bit0    = pc_load_src[0];
	wire pc_redirect_now = pipe_fast_ok && (uword.au_op == AU_LOAD_PC_A) && !is_b1ff_restore;
	wire odd_pc_fault    = pc_redirect_now && next_pc_bit0;

	// Boundary exception & instruction dispatch arbitration (MC68030UM Table 8-4)
	wire bnd_late_fault  = at_boundary_ready && !stall_seq && !odd_pc_fault && late_fault_valid;
	wire bnd_trace_Now   = (uword.seq_op == SEQ_END_INST) && !seq_pending_dispatch &&
	                       !in_exc_q && (tr_t1_q || (tr_t0_q && (chg_flow_q || (uword.au_op == AU_LOAD_PC_A))));
	wire eff_trace_pend  = trace_pend_q || bnd_trace_Now;
	wire bnd_trace_trap  = at_boundary_ready && !stall_seq && !odd_pc_fault && !late_fault_valid && eff_trace_pend;
	wire bnd_irq_trap    = at_boundary_ready && !stall_seq && !odd_pc_fault && !late_fault_valid &&
	                       !eff_trace_pend && irq_pend_unmasked && wpb_empty;
	wire bnd_ir_fault    = at_boundary_ready && !stall_seq && !odd_pc_fault && !late_fault_valid &&
	                       !eff_trace_pend && !irq_pend_unmasked && !stopped_q &&
	                       ((pipe_ir_valid && pipe_ir_fault) ||
	                        (!dmem_active && ifetch_req && (ifetch_la[31:2] == pipe_ir_pc[31:2]) && !lu_need_walk && lu_fault_berr));

	wire bnd_can_dispatch= at_boundary_ready && !stall_seq && !odd_pc_fault && !late_fault_valid &&
	                       !eff_trace_pend && !irq_pend_unmasked && !stopped_q && !bnd_ir_fault &&
	                       dec_ready_now && !any_walk_enter;
	wire bnd_priv_trap   = bnd_can_dispatch && dec_entry.priv_inst && !sr_q[13];

	// 1-cycle hardware CIR response (0xC800), CP <ea> (0xC802), & full-extension <ea> (0xC804) multi-way dispatch
	wire        is_cp_multiway = is_ff_op && (uword.imm16[15:11] == 5'b11001);
	wire        is_cp_cir_disp = is_cp_multiway && (uword.imm16[2:1] == 2'b00);
	wire        is_cp_ea_disp  = is_cp_multiway && uword.imm16[1];
	wire        is_ef_disp     = is_cp_multiway && uword.imm16[2];
	wire  [3:0] cp_disp_off    = is_ef_disp    ? {1'b0, ef_disp_idx} :
	                             is_cp_ea_disp ? cp_ea_disp_idx      : {1'b0, cir_disp_idx};
	wire [10:0] cp_disp_upc    = uword.target_upc + {7'd0, cp_disp_off};

	// Mid-coprocessor Come-Again + IA=1 interrupt preemption
	wire mid_cp_irq_trap = !stall_seq &&
	                       ((uword.cond_sel == COND_CIR_BUSY) || is_cp_cir_disp) &&
	                       !cir_resp_q[14] && cir_is_null_prim && cir_resp_q[15] && cir_resp_q[8] &&
	                       irq_pend_unmasked && wpb_empty;

	// Combined fault/exception injection & multi-way jump target into u_ucode_rom
	logic        fault_inject_req;
	logic [10:0] fault_target_upc;

	always_comb begin
		fault_inject_req = 1'b0;
		fault_target_upc = UPC_BUS_ERR_LONG;

		if (double_bus_fault || (odd_pc_fault && in_bus_fault_q)) begin
			fault_inject_req = 1'b1;
			fault_target_upc = 11'h007; // u_double_fault_halt
		end else if (odd_pc_fault) begin
			fault_inject_req = 1'b1;
			fault_target_upc = UPC_ADDR_ERR_ENTRY;
		end else if (cir_init_berr || pmmu_ill_trap) begin
			fault_inject_req = 1'b1;
			fault_target_upc = UPC_LINEF_TRAP;
		end else if (movec_ill_trap) begin
			fault_inject_req = 1'b1;
			fault_target_upc = UPC_ILLEGAL_TRAP;
		end else if (pmmu_cfg_trap) begin
			fault_inject_req = 1'b1;
			fault_target_upc = UPC_MMU_CFG_TRAP;
		end else if (!in_pmmu_walk && (sync_held_wpb_flt || sync_mmu_fault || sync_dmem_berr || sync_ext_fault)) begin
			fault_inject_req = 1'b1;
			fault_target_upc = UPC_BUS_ERR_LONG;
		end else if (is_cp_multiway) begin
			if (mid_cp_irq_trap) begin
				fault_inject_req = 1'b1;
				fault_target_upc = UPC_IRQ_ENTRY;
			end else begin
				fault_target_upc = cp_disp_upc;
			end
		end else if (mid_cp_irq_trap) begin
			fault_inject_req = 1'b1;
			fault_target_upc = UPC_IRQ_ENTRY;
		end else if (bnd_late_fault) begin
			fault_inject_req = 1'b1;
			fault_target_upc = UPC_BUS_ERR_SHORT;
		end else if (bnd_trace_trap) begin
			fault_inject_req = 1'b1;
			fault_target_upc = UPC_TRACE_TRAP;
		end else if (bnd_irq_trap) begin
			fault_inject_req = 1'b1;
			fault_target_upc = UPC_IRQ_ENTRY;
		end else if (bnd_ir_fault) begin
			fault_inject_req = 1'b1;
			fault_target_upc = UPC_BUS_ERR_LONG;
		end else if (bnd_priv_trap) begin
			fault_inject_req = 1'b1;
			fault_target_upc = UPC_PRIV_TRAP;
		end
	end

	wire abort_cur_uword = double_bus_fault || odd_pc_fault || cir_init_berr || pmmu_ill_trap ||
	                       movec_ill_trap || pmmu_cfg_trap ||
	                       (!in_pmmu_walk && (sync_held_wpb_flt || sync_mmu_fault || sync_dmem_berr || sync_ext_fault));

	wire exec_commit = ce && !reset && !stall_seq && !any_walk_enter && !abort_cur_uword;

	// Format $B RTE continuation signals
	wire rte_upc_load_en = exec_commit && is_b1ff_restore && !b1ff_is_restart;
	wire pipe_restore_en = rte_upc_load_en;

	// Lookahead Stage-C decode on AU_ADVANCE_IR for 2.00-BCLK cached throughput
	// (purely speculative M10K read tagged by dec_ir_q; uses registered pipe_stage_c_fault)
	wire lookahead_next_ir = !in_pmmu_walk && (uword.au_op == AU_ADVANCE_IR) &&
	                         pipe_ext16_valid && !pipe_stage_c_fault;
	wire [15:0] ucode_ir_in    = lookahead_next_ir ? pipe_ext16 : pipe_ir;
	wire        ucode_ir_valid = is_pc_flush_now   ? 1'b0       :
	                             lookahead_next_ir ? 1'b1       : pipe_ir_valid;

	// Pipe / AU command & base muxing (decoupled from mem_stall / eu_busy / PMMU CAM lookup!)
	wire walk_exit_ret   = ce && !reset && !halted_q && in_pmmu_walk && (uword.seq_op == SEQ_RET);
	wire walk_exit_fault = ce && !reset && !halted_q && in_pmmu_walk &&
	                       (uword.pmmu_op == PMMU_ATC_LOAD) && (uword.target_upc == UPC_BUS_ERR_LONG);

	wire uword_commit_ok = ce && !reset && !stall_seq && !any_walk_enter &&
	                       !double_bus_fault && !cir_init_berr && !pmmu_ill_trap &&
	                       !movec_ill_trap && !pmmu_cfg_trap &&
	                       !(!in_pmmu_walk && (sync_held_wpb_flt || sync_mmu_fault || sync_dmem_berr));

	au_op_t eff_au_op;
	assign eff_au_op = (is_df_load_fa || (is_b1ff_restore && !b1ff_is_restart)) ? AU_LOAD_MAR_A :
	                   (walk_exit_ret || walk_exit_fault)                       ? AU_LOAD_MAR_A :
	                   (!pipe_fast_ok || (uword.au_op == AU_LOAD_PC_A))         ? AU_NOP        : uword.au_op;

	wire eff_au_mar_we = uword_commit_ok || walk_exit_ret || walk_exit_fault;

	wire [31:0] au_src_fast = (uword.a_sel == SEL_EA_PC) ? next_stream_pc : rf_a_rdata;
	wire [31:0] eff_au_base = is_df_load_fa                       ? flt_fa_q        :
	                          (is_b1ff_restore && !b1ff_is_restart) ? flt_mar_q       :
	                          (walk_exit_ret || walk_exit_fault)    ? walk_save_mar_q :
	                          (uword.au_op == AU_LOAD_MAR_A)        ? mar_load_bus    : au_src_fast;

	wire idx_wl_long = (uword.au_op == AU_BRIEF_IDX) ? pipe_ext16[11] : idx_ext_q[11];
	wire [1:0] eff_au_scale = (uword.au_op == AU_BRIEF_IDX) ? pipe_ext16[10:9] : idx_ext_q[10:9];
	wire [31:0] eff_au_index = idx_wl_long ? b_bus : {{16{b_bus[15]}}, b_bus[15:0]};

	wire [31:0] pc_target_val   = pc_load_src;
	wire        eff_pc_load_en  = (exec_commit && (uword.au_op == AU_LOAD_PC_A) && !odd_pc_fault) ||
	                              (exec_commit && is_b1ff_restore && b1ff_is_restart);
	wire [31:0] eff_pc_load_val = is_b1ff_restore
	                            ? (b1ff_is_restart ? b1ff_restart_pc : {exc_pc_q[31:1], flt_ssw_q[12]})
	                            : pc_target_val;

	// Register file writeback gating (suppresses DIV writeback on overflow)
	wire is_div_wb_uword = ((uword.eu_op == EU_DIV_DONE) ||
	                        ((uword.eu_op == EU_RES_HI) && (ir_q[15:6] == 10'b0100_1100_01)));
	wire suppress_div_wb = is_div_wb_uword && eu_div_ovf;
	wire rf_d_we         = exec_commit && ((d_use_rf && !suppress_div_wb) || is_b101_pop);
	wire [31:0] mover_rdata   = rte_mdr_ready_q ? mdr_q : eff_dmem_rdata;
	wire        areg_sext_mdr = d_is_areg && (uword.a_sel == SEL_MDR) && (uword.eu_op == EU_PASS_A) &&
	                            ((uword.d_dst == SEL_EXT_RN_15_12) || (uword.d_dst == SEL_IR_AN_2_0));
	wire [31:0] areg_mdr_val  = (eff_size == SZ_BYTE) ? {{24{mdr_q[7]}},  mdr_q[7:0]}  :
	                            (eff_size == SZ_WORD) ? {{16{mdr_q[15]}}, mdr_q[15:0]} : mdr_q;
	wire [31:0] rf_d_wdata    = (is_b101_pop || (uword.latch_mdr && in_pmmu_walk)) ? eff_dmem_rdata :
	                            (uword.latch_mdr && (uword.d_dst == SEL_MOVEM_RN)) ?
	                            ((eff_size == SZ_WORD) ? {{16{mover_rdata[15]}}, mover_rdata[15:0]} : mover_rdata) :
	                            areg_sext_mdr ? areg_mdr_val : eu_res_lo;
	op_size_t rf_d_size;
	assign rf_d_size = (is_b101_pop || d_is_areg ||
	                    (uword.d_dst == SEL_MOVEM_RN) ||
	                    (uword.d_dst == SEL_TMP2) ||
	                    (uword.d_dst == SEL_TMP3)) ? SZ_LONG : eff_size;

	// -----------------------------------------------------------------------
	// MC68030 Silicon Divide-Overflow CCR Calculation (32-bit divider datapath)
	// -----------------------------------------------------------------------
	logic [4:0] silicon_div_ccr;
	always_comb begin
		silicon_div_ccr = eu_ccr_out;
		if (eu_div_ovf) begin
			if (!div_sgn_q) begin
				silicon_div_ccr = {sr_q[4], div_dq_msb_q, div_dq_zero_q, 1'b1, 1'b0};
			end else if (div_64_q && div_dr_zero_q) begin
				silicon_div_ccr = {sr_q[4], 1'b0, 1'b1, 1'b1, 1'b0};
			end else if (div_64_q && div_dr_msb_q && div_dr_gt_src_q) begin
				silicon_div_ccr = {sr_q[4], 1'b0, 1'b0, 1'b1, 1'b0};
			end else if (div_dq_zero_q) begin
				silicon_div_ccr = {sr_q[4], 1'b0, 1'b1, 1'b1, 1'b0};
			end else begin
				silicon_div_ccr = {sr_q[4], div_dq_msb_q ^ (div_64_q & div_dr_msb_q), 1'b0, 1'b1, 1'b0};
			end
		end
	end

	// Internal micro-ALU branch flags (reuses u_eu adder/logic flags directly)
	wire [3:0] uflags_next = eu_raw_nzvc;

	// 8-bit popcount helper for FMOVEM.X CIR_REGSELECT
	function automatic logic [3:0] popcount8(input logic [7:0] m);
		logic [3:0] s;
		s = 4'd0;
		for (int i = 0; i < 8; i++)
			s = s + {3'd0, m[i]};
		return s;
	endfunction

	// Late fault acknowledge strobe (registered across full BCLK so ph_negedge40 samples it)
	wire late_fault_ack = late_fault_ack_q;

	// Split Portion-2 read merge helper for Format $B DF=1 rerun
	function automatic logic [31:0] merge_rerun_read(
		input logic [23:0] part1,
		input logic [23:0] part2,
		input logic  [1:0] ssw_siz
	);
		case (ssw_siz)
			2'b01:   return {part1[23:0], part2[7:0]};
			2'b10:   return {part1[15:0], part2[15:0]};
			default: return {part1[7:0],  part2[23:0]};
		endcase
	endfunction

	// -----------------------------------------------------------------------
	// Submodule Instantiations
	// -----------------------------------------------------------------------
	mc68030_ucode_rom #(
		.CPU_MODEL  (CPU_MODEL),
		.DECODE_HEX (DECODE_HEX),
		.UCODE_HEX  (UCODE_HEX)
	) u_ucode_rom (
		.clk              (clk_40),
		.ce               (ce),
		.reset            (reset),
		.ir_in            (ucode_ir_in),
		.ir_valid         (ucode_ir_valid),
		.decode_latch_en  (1'b0),
		.stall            (stall_seq),
		.cond_true        (cond_mux),
		.dispatch_next_ir ((uword.seq_op == SEQ_END_INST) ||
		                   (pipe_fast_ok && is_b1ff_restore && b1ff_is_restart)),
		.pmmu_walk_req    (any_pmmu_walk_req && !fault_inject_req),
		.fault_inject_req (fault_inject_req),
		.fault_target_upc (fault_target_upc),
		.rte_upc_load_en  (rte_upc_load_en),
		.rte_upc_state    (flt_upc_state_q),
		.dec_entry        (dec_entry),
		.uword            (uword),
		.upc_cur          (upc_cur),
		.upc_save_state   (upc_save_state),
		.in_pmmu_walk     (in_pmmu_walk),
		.pending_dispatch (seq_pending_dispatch),
		.dec_ready        (dec_ready_now),
		.walk_ret_depth   (seq_walk_ret_depth)
	);

	wire top_ifetch_suppress    = (uword.au_op == AU_LOAD_PC_A) || is_b1ff_restore;
	wire biu_ifetch_still_valid = biu_ifetch_req_q && ifetch_req &&
	                              (ifetch_la == biu_ifetch_la_q) &&
	                              (ifetch_fc == biu_ifetch_fc_q);

	wire [1:0] pipe_ext_take;
	mc68030_pipe_au u_pipe_au (
		.clk                 (clk_40),
		.ce                  (ce),
		.reset               (reset),
		.sr_s                (sr_q[13]),
		.ifetch_req          (ifetch_req),
		.ifetch_la           (ifetch_la),
		.ifetch_fc           (ifetch_fc),
		.ifetch_ready        (ifetch_ready && biu_ifetch_still_valid && !top_ifetch_suppress),
		.ifetch_rdata        (ifetch_rdata),
		.ifetch_berr         (ifetch_berr  && biu_ifetch_still_valid && !top_ifetch_suppress),
		.ifetch_mmu_fault    (!dmem_active && !in_pmmu_walk && !biu_ifetch_still_valid && !top_ifetch_suppress && !lu_need_walk && lu_fault_berr),
		.pipe_ir_valid       (pipe_ir_valid),
		.pipe_ir             (pipe_ir),
		.pipe_ir_pc          (pipe_ir_pc),
		.pipe_ir_fault       (pipe_ir_fault),
		.pipe_ext16_valid    (pipe_ext16_valid),
		.pipe_ext16          (pipe_ext16),
		.pipe_ext32_valid    (pipe_ext32_valid),
		.pipe_ext32          (pipe_ext32),
		.pipe_ext_fault      (pipe_ext_fault),
		.pipe_stage_b        (pipe_stage_b),
		.pipe_stage_c        (pipe_stage_c),
		.pipe_stage_b_addr   (pipe_stage_b_addr),
		.au_op               (eff_au_op),
		.au_mar_we           (eff_au_mar_we),
		.op_size             (eff_size),
		.an_is_a7            (a_is_a7),
		.au_base             (eff_au_base),
		.au_index            (eff_au_index),
		.au_scale            (eff_au_scale),
		.au_disp             ({{16{pipe_ext16[15]}}, pipe_ext16}),
		.ifetch_suppress     (1'b0),
		.pc_load_en          (eff_pc_load_en),
		.pc_load_val         (eff_pc_load_val),
		.pipe_restore_en     (pipe_restore_en),
		.pipe_restore_b      (flt_sb_q),
		.pipe_restore_c      (flt_sc_q),
		.pipe_restore_b_addr ({flt_baddr_q[31:1], flt_ssw_q[13]}),
		.au_out              (au_out),
		.mar_out             (mar_out),
		.pipe_next_pc        (pipe_next_pc),
		.pipe_stage_c_fault  (pipe_stage_c_fault),
		.pipe_stage_b_fault  (pipe_stage_b_fault),
		.pipe_ext_flt_latched(pipe_ext_flt_latched),
		.pipe_ext_take       (pipe_ext_take)
	);

	mc68030_regfile u_regfile (
		.clk           (clk_40),
		.ce            (ce),
		.reset         (reset),
		.sr_s          (sr_q[13]),
		.sr_m          (sr_q[12]),
		.a_addr        (a_rf_addr),
		.a_raw_sp      (a_raw_sp),
		.a_rdata       (rf_a_rdata),
		.b_addr        (eff_b_rf_addr),
		.b_raw_sp      (1'b0),
		.b_rdata       (rf_b_rdata),
		.d_we          (rf_d_we),
		.d_addr        (eff_d_rf_addr),
		.d_raw_sp      (!is_b101_pop && d_raw_sp),
		.d_size        (rf_d_size),
		.d_is_areg     (!is_b101_pop && d_is_areg),
		.d_wdata       (rf_d_wdata),
		.sh_dn_idx     (ir_q[11:9]),
		.sh_dn_lo6     (rf_dn11_9_lo6),
		.fc_dn_idx     (ctrl_ext_q[2:0]),
		.fc_dn_lo3     (rf_fc_dn_lo3),
		.dbg_arch_regs (dbg_arch_regs)
	);

	mc68030_eu u_eu (
		.clk              (clk_40),
		.ce               (ce),
		.reset            (reset),
		.eu_op            (uword.eu_op),
		.op_size          (eu_eff_size),
		.cc_mode          (uword.cc_mode),
		.op_a             (a_bus),
		.op_b             (b_bus),
		.op_hi            (mdr_hi_q),
		.shift_cnt_in     (fast_shift_cnt),
		.bf_offset        ((ir_q[5:3] == 3'b000) ? bf_off_q[4:0] : {2'b00, bf_off_q[2:0]}),
		.bf_width         (bf_w_q),
		.muldiv_signed    ((eff_size == SZ_WORD) ? uword.imm16[11] : ctrl_ext_q[11]),
		.muldiv_64        ((eff_size != SZ_WORD) && ctrl_ext_q[10]),
		.movem_predec_dir (movem_predec_dir),
		.ccr_in           (sr_q[4:0]),
		.ir_cc_cond       (ir_q[11:8]),
		.res_lo           (eu_res_lo),
		.res_hi           (eu_res_hi),
		.ccr_out          (eu_ccr_out),
		.movem_reg_idx    (eu_movem_idx_unused),
		.movem_mask_nz    (eu_movem_nz_unused),
		.eu_busy          (eu_busy),
		.eu_div_zero      (eu_div_zero),
		.eu_div_ovf       (eu_div_ovf),
		.eu_chk_trap      (eu_chk_trap),
		.ir_cc_true       (ir_cc_true),
		.raw_nzvc_out     (eu_raw_nzvc),
		.div_quot8_out    (eu_div_quot8),
		.div_u16_ovf_out  (eu_div_u16_ovf)
	);

	// Pure registered-input PMMU lookup & control ports (isolates rf_a_rdata from ATC CAM & wr_tc_sum)
	wire        use_walk_saved_lu = (upc_cur == UPC_PMMU_WALK_ENTRY);
	wire        use_dmem_lu       = use_walk_saved_lu ? walk_save_dmem_q : dmem_active;
	wire [31:0] pmmu_lu_la        = use_dmem_lu ? (cross_p2_q ? cross_p2_la : mar_out) : ifetch_la;

	mc68030_pmmu #(
		.ENABLE_PMMU (ENABLE_PMMU)
	) u_pmmu (
		.clk                 (clk_40),
		.ce                  (ce),
		.reset               (reset),
		.mmudis_n            (mmudis_n),
		.lu_req              (!dmem_active || !dmem_no_atc),
		.lu_la               (pmmu_lu_la),
		.lu_fc               (use_walk_saved_lu ? walk_save_fcrw_q[3:1] : (dmem_active ? dmem_fc_sel : ifetch_fc)),
		.lu_rw               (use_walk_saved_lu ? ~walk_save_fcrw_q[0]  : (dmem_active ? dmem_is_rw  : 1'b1)),
		.lu_rmw              (use_walk_saved_lu ? walk_save_rmw_q       : (dmem_active && dmem_is_rmw)),
		.lu_hit              (lu_hit),
		.lu_pa               (lu_pa),
		.lu_ci               (lu_ci),
		.lu_fault_berr       (lu_fault_berr),
		.lu_fault_wp         (lu_fault_wp),
		.lu_need_walk        (lu_need_walk),
		.pmmu_op             (halted_q ? PMMU_NOP : uword.pmmu_op),
		.pmmu_reg_sel        (eff_pmmu_reg_sel),
		.pmmu_din_lo         ((uword.pmmu_op == PMMU_REG_WR) ? mdr_q    : mar_out),
		.pmmu_din_hi         ((uword.pmmu_op == PMMU_REG_WR) ? mdr_hi_q : rf_b_rdata),
		.pmmu_walk_lo        (rf_a_rdata),
		.pmmu_fc_arg         (eff_pmmu_fc_arg),
		.pmmu_mask_arg       (ctrl_ext_q[7:5]),
		.pmmu_ptest_level    ((uword.pmmu_op == PMMU_PLOAD_INIT && ctrl_ext_q[15:13] == 3'b001) ? 3'd0 : ctrl_ext_q[12:10]),
		.pmmu_ptest_rw       ((uword.pmmu_op == PMMU_REG_WR) ? !ctrl_ext_q[8] : ctrl_ext_q[9]),
		.pmmu_walk_berr      (dmem_berr),
		.pmmu_dout_lo        (pmmu_dout_lo),
		.pmmu_dout_hi        (pmmu_dout_hi),
		.pmmu_cfg_err        (pmmu_cfg_err),
		.pmmu_walk_done      (pmmu_walk_done),
		.pmmu_walk_fault     (pmmu_walk_fault),
		.pmmu_walk_long_desc (pmmu_walk_long_desc),
		.pmmu_walk_need_um   (pmmu_walk_need_um),
		.pmmu_tc_enable      (pmmu_tc_enable)
	);

	wire [31:0] cacr_to_biu = cacr_q | {20'd0, cacr_clr_q[3:2], 6'd0, cacr_clr_q[1:0], 2'd0};

	// Same-256B-page MOVEM read/write chaining & registered 3-BCLK synchronous /STERM chaining
	wire       movem_more_after_next = ((movem_next_mask_w & (movem_next_mask_w - 16'd1)) != 16'd0);
	wire       movem_rd_same_page    = (eff_size == SZ_WORD)
	                                 ? ((!biu_dmem_la_q[0]) && (biu_dmem_la_q[7:1] != 7'h7F))
	                                 : ((biu_dmem_la_q[1:0] == 2'b00) && (biu_dmem_la_q[7:2] != 6'h3F));
	wire [7:0] movem_rd_inc          = (eff_size == SZ_WORD) ? 8'd2 : 8'd4;
	wire       movem_chain_base      = biu_dmem_req_q && !halted_q && !in_pmmu_walk &&
	                                   !d_cross_256b && !cross_p2_q &&
	                                   !df_rerun_active && !dmem_suppressed &&
	                                   !late_fault_valid && !dmem_berr &&
	                                   !abort_cur_uword && !any_walk_enter && !fault_inject_req &&
	                                   (uword.au_op == AU_INC_MAR) &&
	                                   (uword.cond_sel == COND_MOVEM_MORE) && top_movem_more_next &&
	                                   movem_rd_same_page;
	wire       movem_rd_chain_ok     = movem_chain_base && (uword.mem_op == MEM_RD_DATA);
	wire       movem_wr_chain_ok     = movem_chain_base && (uword.mem_op == MEM_WR_DATA) && !movem_predec_dir;
	wire       raw_seq_next_arm      = !halted_q && !in_pmmu_walk && !df_rerun_active && !dmem_suppressed &&
	                                   !d_cross_256b && !cross_p2_q &&
	                                   (uword.au_op == AU_INC_MAR) && (uword.mem_op == MEM_RD_DATA) &&
	                                   (eff_size == SZ_LONG) && (uword.cond_sel == COND_MOVEM_MORE) &&
	                                   top_movem_more_next && (eff_dmem_la[1:0] == 2'b00) && (eff_dmem_la[7:2] != 6'h3F);
	wire       dmem_seq_next         = biu_dmem_seq_next_q;

	wire        ifetch_pmmu_flush = (uword.pmmu_op == PMMU_REG_WR)      ||
	                                (uword.pmmu_op == PMMU_PFLUSHA)     ||
	                                (uword.pmmu_op == PMMU_PFLUSH_FC)   ||
	                                (uword.pmmu_op == PMMU_PFLUSH_FCEA) ||
	                                (uword.pmmu_op == PMMU_PLOAD_INIT)  ||
	                                (any_walk_enter && !pmmu_walk_req_raw) ||
	                                (in_pmmu_walk && !walk_save_dmem_q);
	wire        ifetch_same_page  = biu_ifetch_page_ok_q &&
	                                (ifetch_la[31:8] == biu_ifetch_la_q[31:8]) &&
	                                (ifetch_fc == biu_ifetch_fc_q);
	wire        raw_ifetch_ok     = ifetch_same_page || (!dmem_active && !in_pmmu_walk && lu_hit && !lu_fault_berr);
	wire [31:0] raw_ifetch_pa     = ifetch_same_page ? {biu_ifetch_pa_q[31:8], ifetch_la[7:2], 2'b00} : lu_pa;
	wire        raw_ifetch_ci     = ifetch_same_page ? biu_ifetch_ci_q : lu_ci;
	wire        raw_ifetch_req    = ifetch_req && !top_ifetch_suppress && raw_ifetch_ok &&
	                                !eff_pc_load_en && !pipe_restore_en && !odd_pc_fault &&
	                                !ifetch_pmmu_flush;

	wire        raw_dmem_req      = dmem_active && !any_walk_enter && !abort_cur_uword;
	wire [31:0] raw_dmem_pa       = dmem_no_atc ? eff_dmem_la : lu_pa;
	wire        raw_dmem_ci       = dmem_no_atc ? 1'b1 : lu_ci;
	wire        raw_dmem_mmu_ok   = dmem_no_atc ? 1'b1 : (lu_hit && !lu_fault_berr && !lu_fault_wp);

	mc68030_cache_biu #(
		.ENABLE_DCACHE (ENABLE_DCACHE)
	) u_cache_biu (
		.clk_80            (clk_80),
		.clk_40            (clk_40),
		.ce_in             (ce),
		.reset             (reset),
		.cacr              (cacr_to_biu),
		.caar              (caar_q),
		.cacr_clear_apply  (cacr_clr_pulse_q),
		.cdis_n            (cdis_n),
		.snoop_we          (snoop_we),
		.snoop_addr        (snoop_addr),
		.ifetch_req        (biu_ifetch_still_valid),
		.ifetch_la         (biu_ifetch_la_q),
		.ifetch_pa         (biu_ifetch_pa_q),
		.ifetch_fc         (biu_ifetch_fc_q),
		.ifetch_ci         (biu_ifetch_ci_q),
		.ifetch_mmu_ok     (biu_ifetch_still_valid),
		.ifetch_ready      (ifetch_ready),
		.ifetch_rdata      (ifetch_rdata),
		.ifetch_berr       (ifetch_berr),
		.dmem_req          (biu_dmem_req_q),
		.dmem_op           (biu_dmem_op_q),
		.dmem_la           (biu_dmem_la_q),
		.dmem_pa           (biu_dmem_pa_q),
		.dmem_fc           (biu_dmem_fc_q),
		.dmem_size         (biu_dmem_size_q),
		.dmem_ci           (biu_dmem_ci_q),
		.dmem_mmu_ok       (biu_dmem_mmu_ok_q),
		.dmem_wdata        (biu_dmem_wdata_q),
		.rmc_hold          (biu_rmc_hold_q || (cross_p2_q && (dmem_is_rmw || (in_pmmu_walk && walk_save_rmw_q)))),
		.cpu_halted        (halted_q),
		.reset_pin_drive   (reset_pin_drive_q),
		.ipend_assert      (irq_pend_unmasked),
		.dmem_seq_next     (dmem_seq_next),
		.dmem_ready        (dmem_ready),
		.dmem_rdata        (dmem_rdata),
		.dmem_berr         (dmem_berr),
		.dmem_avec         (dmem_avec),
		.wpb_empty         (wpb_empty),
		.late_fault_valid  (late_fault_valid),
		.late_fault_ack    (late_fault_ack),
		.fault_addr_out    (fault_addr_out),
		.fault_wdata_out   (fault_wdata_out),
		.fault_ssw_out     (fault_ssw_out),
		.wpb_save_state    (wpb_save_state),
		.wpb_restore_en    (1'b0),
		.wpb_restore_state (72'd0),
		.ipl_level         (ipl_level),
		.nmi_pend          (nmi_pend),
		.nmi_ack           ((biu_dmem_op_q == MEM_IACK) && dmem_ready && (irq_lvl_q == 3'd7)),
		.a                 (a),
		.fc                (fc),
		.siz               (siz),
		.rw                (rw),
		.rmc_n             (rmc_n),
		.as_n              (as_n),
		.ds_n              (ds_n),
		.dben_n            (dben_n),
		.ecs_n             (ecs_n),
		.ocs_n             (ocs_n),
		.ciout_n           (ciout_n),
		.cbreq_n           (cbreq_n),
		.bus_oe            (bus_oe),
		.d_o               (d_o),
		.d_oe              (d_oe),
		.d_i               (d_i),
		.dsack0_n          (dsack0_n),
		.dsack1_n          (dsack1_n),
		.sterm_n           (sterm_n),
		.berr_n            (berr_n),
		.halt_n            (halt_n),
		.avec_n            (avec_n),
		.ciin_n            (ciin_n),
		.cback_n           (cback_n),
		.br_n              (br_n),
		.bg_n              (bg_n),
		.bgack_n           (bgack_n),
		.ipl_n             (ipl_n),
		.ipend_n           (ipend_n),
		.reset_n_oe        (reset_n_oe),
		.refill_n          (refill_n),
		.status_n          (status_n)
	);

	// -----------------------------------------------------------------------
	// Main Sequential Control & Datapath Latch Updates (posedge clk_40)
	// -----------------------------------------------------------------------
	wire [31:0] bnd_flt_baddr_plus2 = inc32_out;

	always @(posedge clk_40) begin
		if (reset) begin
			sr_q              <= 16'h2700;
			cacr_q            <= 32'd0;
			caar_q            <= 32'd0;
			cacr_clr_q        <= 4'd0;
			cacr_clr_pulse_q  <= 1'b0;
			sfc_q             <= 3'd0;
			dfc_q             <= 3'd0;
			halted_q          <= 1'b0;
			stopped_q         <= 1'b0;
			reset_cnt_q       <= 10'd0;
			ir_q              <= 16'h4E71;
			inst_pc_q         <= 32'd0;
			exc_pc_q          <= 32'd0;
			exc_inst_addr_q   <= 32'd0;
			tr_t1_q           <= 1'b0;
			tr_t0_q           <= 1'b0;
			chg_flow_q        <= 1'b0;
			trace_pend_q      <= 1'b0;
			trace_after_exc_q <= 1'b0;
			in_exc_q          <= 1'b1;
			in_bus_fault_q    <= 1'b1;
			late_fault_ack_q  <= 1'b0;
			irq_lvl_q         <= 3'd0;
			avec_q            <= 1'b0;
			spurious_iack_q   <= 1'b0;
			mdr_q             <= 32'd0;
			mdr_hi_q          <= 32'd0;
			au_latched_q      <= 32'd0;
			ctrl_ext_q        <= 16'd0;
			idx_ext_q         <= 16'd0;
			movem_mask_q      <= 16'd0;
			uflags_q          <= 4'd0;
			chk_trap_q        <= 1'b0;
			bf_off_q          <= 32'd0;
			bf_w_q            <= 5'd0;
			walk_save_dmem_q     <= 1'b0;
			walk_save_rmw_q      <= 1'b0;
			walk_save_df_rerun_q <= 1'b0;
			walk_save_cross_p2_q <= 1'b0;
			walk_save_fcrw_q     <= 4'd0;
			cross_p2_q           <= 1'b0;
			cross_p2_la_hi_q     <= 24'd0;
			cross_p1_data_q      <= 24'd0;
			cir_resp_q        <= 16'd0;
			cp_is_mult_q      <= 1'b0;
			cp_rem_q          <= 8'd0;
			cp_sub_q          <= 2'd0;
			flt_idx_q         <= 5'd0;
			flt_ver_err_q     <= 1'b0;
			rte_mdr_ready_q   <= 1'b0;
			rte_wr_done_q     <= 1'b0;
			df_rerun_act_q    <= 1'b0;
			rte_uflags_hold_q <= 1'b0;
			biu_ifetch_req_q     <= 1'b0;
			biu_ifetch_page_ok_q <= 1'b0;
			biu_ifetch_la_q      <= 32'd0;
			biu_ifetch_pa_q      <= 32'd0;
			biu_ifetch_fc_q      <= 3'd0;
			biu_ifetch_ci_q      <= 1'b0;
			biu_dmem_req_q    <= 1'b0;
			biu_dmem_op_q     <= MEM_NOP;
			biu_dmem_la_q     <= 32'd0;
			biu_dmem_pa_q     <= 32'd0;
			biu_dmem_wdata_q  <= 32'd0;
			biu_dmem_fc_q     <= 3'd0;
			biu_dmem_size_q   <= SZ_LONG;
			biu_dmem_ci_q     <= 1'b0;
			biu_dmem_mmu_ok_q <= 1'b0;
			biu_rmc_hold_q       <= 1'b0;
			biu_dmem_seq_next_q  <= 1'b0;
			reset_pin_drive_q    <= 1'b0;
`ifdef VERILATOR
			ret_prev_valid_q  <= 1'b0;
			ret_prev_pc_q     <= 32'd0;
			ret_prev_ir_q     <= 16'd0;
`endif
		end else if (ce) begin
			cacr_clr_pulse_q <= 1'b0;
			cacr_clr_q       <= 4'd0;
			late_fault_ack_q <= 1'b0;

			// RESET instruction 512-BCLK counter & registered reset_n_oe driver
			reset_pin_drive_q <= reset_inst_act && !halted_q;
			if (reset_inst_act && !halted_q) begin
				reset_cnt_q <= reset_cnt_q + 10'd1;
			end else begin
				reset_cnt_q <= 10'd0;
			end

			// Registered clk_40 -> clk_80 (ph_negedge40) BIU request staging with zero-bubble same-page advance
			if (ifetch_pmmu_flush || walk_exit_fault ||
			    pipe_restore_en || odd_pc_fault || fault_inject_req) begin
				biu_ifetch_req_q     <= 1'b0;
				biu_ifetch_page_ok_q <= 1'b0;
			end else if (eff_pc_load_en) begin
				if (biu_ifetch_page_ok_q &&
				    (eff_pc_load_val[31:8] == biu_ifetch_la_q[31:8]) &&
				    (biu_ifetch_fc_q == {sr_q[13], 2'b10})) begin
					biu_ifetch_req_q <= 1'b1;
					biu_ifetch_la_q  <= {eff_pc_load_val[31:2], 2'b00};
					biu_ifetch_pa_q  <= {biu_ifetch_pa_q[31:8], eff_pc_load_val[7:2], 2'b00};
				end else begin
					biu_ifetch_req_q <= 1'b0;
				end
			end else if (biu_ifetch_req_q) begin
				if (!top_ifetch_suppress && biu_ifetch_still_valid && (ifetch_ready || ifetch_berr)) begin
					if (!ifetch_berr && biu_ifetch_page_ok_q && (biu_ifetch_la_q[7:2] != 6'h3F)) begin
						biu_ifetch_req_q <= 1'b1;
						biu_ifetch_la_q  <= {biu_ifetch_la_q[31:8], biu_ifetch_la_q[7:2] + 6'd1, 2'b00};
						biu_ifetch_pa_q  <= {biu_ifetch_pa_q[31:8], biu_ifetch_pa_q[7:2] + 6'd1, 2'b00};
					end else begin
						biu_ifetch_req_q <= 1'b0;
					end
				end else if ((ifetch_la != biu_ifetch_la_q) || (ifetch_fc != biu_ifetch_fc_q)) begin
					if (ifetch_fc != biu_ifetch_fc_q) begin
						biu_ifetch_page_ok_q <= 1'b0;
					end
					if (raw_ifetch_req) begin
						biu_ifetch_req_q     <= 1'b1;
						biu_ifetch_page_ok_q <= 1'b1;
						biu_ifetch_la_q      <= ifetch_la;
						biu_ifetch_pa_q      <= raw_ifetch_pa;
						biu_ifetch_fc_q      <= ifetch_fc;
						biu_ifetch_ci_q      <= raw_ifetch_ci;
					end else begin
						biu_ifetch_req_q <= 1'b0;
					end
				end
			end else if (raw_ifetch_req) begin
				biu_ifetch_req_q     <= 1'b1;
				biu_ifetch_page_ok_q <= 1'b1;
				biu_ifetch_la_q      <= ifetch_la;
				biu_ifetch_pa_q      <= raw_ifetch_pa;
				biu_ifetch_fc_q      <= ifetch_fc;
				biu_ifetch_ci_q      <= raw_ifetch_ci;
			end

			if (abort_cur_uword || any_walk_enter || fault_inject_req) begin
				biu_dmem_req_q      <= 1'b0;
				biu_rmc_hold_q      <= 1'b0;
				biu_dmem_seq_next_q <= 1'b0;
				if (abort_cur_uword || fault_inject_req) begin
					cross_p2_q <= 1'b0;
				end
			end else if (dmem_ready && d_cross_256b && !cross_p2_q && !dmem_berr) begin
				biu_dmem_req_q      <= 1'b0;
				biu_dmem_seq_next_q <= 1'b0;
				biu_rmc_hold_q      <= dmem_is_rmw;
				cross_p2_q          <= 1'b1;
				cross_p2_la_hi_q    <= mar_out[31:8] + 24'd1;
				if (dmem_is_rw) begin
					cross_p1_data_q <= dmem_rdata[23:0];
				end
			end else if (dmem_ready && !stall_seq) begin
				if (!in_pmmu_walk) begin
					cross_p2_q <= 1'b0;
				end
				if (movem_rd_chain_ok || movem_wr_chain_ok) begin
					biu_dmem_req_q      <= 1'b1;
					biu_dmem_la_q       <= {biu_dmem_la_q[31:8], biu_dmem_la_q[7:0] + movem_rd_inc};
					biu_dmem_pa_q       <= {biu_dmem_pa_q[31:8], biu_dmem_pa_q[7:0] + movem_rd_inc};
					biu_dmem_wdata_q    <= eff_dmem_wdata;
					biu_dmem_seq_next_q <= movem_rd_chain_ok && (eff_size == SZ_LONG) &&
					                       movem_more_after_next && (biu_dmem_la_q[7:2] != 6'h3E);
				end else begin
					biu_dmem_req_q      <= 1'b0;
					biu_rmc_hold_q      <= 1'b0;
					biu_dmem_seq_next_q <= 1'b0;
				end
			end else if (!biu_dmem_req_q && raw_dmem_req) begin
				biu_dmem_req_q      <= 1'b1;
				biu_dmem_op_q       <= eff_mem_op;
				biu_dmem_la_q       <= cur_dmem_la;
				biu_dmem_pa_q       <= raw_dmem_pa;
				biu_dmem_fc_q       <= dmem_fc_sel;
				biu_dmem_size_q     <= biu_req_dmem_size;
				biu_dmem_ci_q       <= raw_dmem_ci;
				biu_dmem_mmu_ok_q   <= raw_dmem_mmu_ok;
				biu_dmem_wdata_q    <= biu_req_wdata;
				biu_rmc_hold_q      <= dmem_is_rmw;
				biu_dmem_seq_next_q <= (d_cross_256b && !cross_p2_q && (!dmem_is_rw || dmem_is_rmw)) ? 1'b1 : raw_seq_next_arm;
			end

			// STOP wakeup
			if (irq_pend_unmasked) begin
				stopped_q <= 1'b0;
			end

			// Latched divide operand context at EU_DIV_START
			if (!stall_seq && !any_walk_enter && (uword.eu_op == EU_DIV_START)) begin
				div_sgn_q       <= (eff_size == SZ_WORD) ? uword.imm16[11] : ctrl_ext_q[11];
				div_64_q        <= (eff_size != SZ_WORD) && ctrl_ext_q[10];
				div_dq_msb_q    <= a_bus[31];
				div_dq_zero_q   <= (a_bus == 32'd0);
				div_dr_msb_q    <= mdr_hi_q[31];
				div_dr_zero_q   <= (mdr_hi_q == 32'd0);
				div_dr_gt_src_q <= b_bus[31] && ($signed(mdr_hi_q) > $signed(b_bus));
			end

			// Automatic PMMU table-walk shadow save/restore of MAR
			if (any_walk_enter && !fault_inject_req) begin
				walk_save_dmem_q     <= dmem_active;
				walk_save_rmw_q      <= dmem_active && dmem_is_rmw;
				walk_save_df_rerun_q <= df_rerun_active;
				walk_save_cross_p2_q <= cross_p2_q;
				walk_save_siz_q      <= fault_siz_enc;
				if (!df_rerun_active) walk_save_bf_q <= bf_acc;
				walk_save_fcrw_q     <= {dmem_active ? dmem_fc_sel : ifetch_fc,
				                         dmem_active ? !dmem_is_rw : 1'b0};
				walk_save_mar_q      <= mar_out;
				if (!in_bus_fault_q) begin
					flt_dob_q <= (dmem_active && !dmem_is_rw)
					           ? (cross_p2_q ? cross_p2_wdata : (df_rerun_active ? flt_dob_q : bf_right(mem_wdata_no_fmt, bf_trim_n)))
					           : 32'd0;
				end
			end else if (walk_exit_fault) begin
				df_rerun_act_q    <= 1'b0;
				rte_uflags_hold_q <= 1'b0;
				cross_p2_q        <= 1'b0;
				if (in_bus_fault_q) begin
					halted_q <= 1'b1;
				end
				// Table-walk faulted (`u_pmmu_walk_fault` -> `u_bus_err_long`):
				// pack authentic Format $B snapshot from saved faulting access!
				in_exc_q         <= 1'b1;
				in_bus_fault_q   <= 1'b1;
				exc_pc_q         <= (upc_cur == UPC_IDLE_DISPATCH || upc_save_state[21:11] == UPC_IDLE_DISPATCH)
				                  ? pipe_ir_pc : inst_pc_q;
				flt_upc_state_q  <= {upc_save_state[47:35],
				                     seq_walk_ret_depth,
				                     11'd0, upc_save_state[32:11]};
				flt_mar_q        <= walk_save_mar_q;
				if (!walk_save_df_rerun_q) flt_bf_q <= walk_save_dmem_q && walk_save_bf_q;
				flt_sc_q         <= pipe_stage_c;
				flt_sb_q         <= pipe_stage_b;
				flt_baddr_q      <= pipe_stage_b_addr;
				flt_part_q       <= (walk_save_dmem_q && walk_save_cross_p2_q && !walk_save_fcrw_q[0])
				                  ? {1'b1, cross_p1_data_q} : 25'd0;
				if (walk_save_dmem_q) begin
					// Data-operand walk fault (includes PC-relative data reads)
					flt_fa_q   <= walk_save_cross_p2_q ? cross_p2_la : walk_save_mar_q;
					flt_ssw_q  <= {2'b00, ~pipe_ext16_valid | pipe_ext_fault, ~pipe_ext32_valid | pipe_ext_fault,
					               3'b000, 1'b1, walk_save_rmw_q, ~walk_save_fcrw_q[0], walk_save_siz_q, 1'b0,
					               walk_save_fcrw_q[3:1]};
					flt_kind_q <= walk_save_df_rerun_q ? FLT_BOUNDARY :
					              (walk_save_fcrw_q[0] ? FLT_SYNC_WR : FLT_SYNC_RD);
				end else begin
					// Instruction/extension prefetch walk fault
					flt_fa_q   <= 32'd0;
					flt_dob_q  <= 32'd0;
					flt_ssw_q  <= {1'b1, 1'b0, 1'b1, 1'b1, 3'b000, 1'b0, 1'b0, 1'b1, 2'b00, 1'b0,
					               walk_save_fcrw_q[3:1]};
					flt_kind_q <= FLT_BOUNDARY;
				end
			end

			// Normal Microinstruction Commit
			if (exec_commit) begin
				// Clear single-shot RTE rerun bypass once resumed microinstruction commits
				if (uword.mem_op != MEM_NOP) begin
					rte_mdr_ready_q <= 1'b0;
					rte_wr_done_q   <= 1'b0;
				end

				// Autonomous Address Unit output latch (only read after AU_PREDEC, AU_POSTINC, AU_ADD_INDEX)
				if (((uword.au_op == AU_PREDEC) || (uword.au_op == AU_POSTINC) || (uword.au_op == AU_ADD_INDEX)) &&
				    !rte_upc_load_en && !in_pmmu_walk && !in_bus_fault_q) begin
					au_latched_q <= au_out;
				end
				if ((uword.au_op == AU_LOAD_PC_A) && !in_bus_fault_q) begin
					chg_flow_q <= 1'b1;
				end

				if (is_df_load_fa) begin
					df_rerun_act_q    <= flt_ssw_q[8] && !flt_ssw_q[7];
					in_bus_fault_q    <= 1'b0;
					rte_uflags_hold_q <= 1'b1;
				end

				// Memory Data Register capture (untouched during automatic PMMU table walks)
				if (is_df_rerun) begin
					df_rerun_act_q <= 1'b0;
					if (flt_ssw_q[6]) begin
						if (flt_ssw_q[8]) begin
							mdr_q <= bf_left(flt_part_q[24]
							       ? merge_rerun_read(flt_part_q[23:0], eff_dmem_rdata[23:0], flt_ssw_q[5:4])
							       : eff_dmem_rdata, flt_bf_q ? bf_span_n : 2'd0);
						end
						if (!b1ff_is_restart && (flt_kind_q == FLT_SYNC_RD))
							rte_mdr_ready_q <= 1'b1;
					end else if (!b1ff_is_restart && (flt_kind_q == FLT_SYNC_WR)) begin
						rte_wr_done_q <= 1'b1;
					end
				end else if (uword.latch_mdr && !rte_mdr_ready_q && !in_pmmu_walk) begin
					mdr_q <= eff_dmem_rdata;
				end

				// IACK autovector / spurious latch
				if (uword.mem_op == MEM_IACK) begin
					avec_q          <= dmem_avec || dmem_berr;
					spurious_iack_q <= dmem_berr;
				end

				// CIR Response latch (by the CIR's register: while an operand is moved to
				// memory MAR holds the memory address)
				if ((uword.mem_op == MEM_CIR_RD) && (cir_reg5 == 5'h00)) begin
					cir_resp_q <= dmem_rdata[15:0];
				end

				// Control/index/mask shadow latches (fast direct bypasses off mc68030_eu critical path)
				if ((uword.d_dst == SEL_TMP7) || ((uword.au_op == AU_CONSUME_EXT16) && (uword.d_dst == SEL_TMP6))) begin
					ctrl_ext_q <= (uword.au_op == AU_CONSUME_EXT16) ? pipe_ext16 :
					              (uword.a_sel == SEL_MDR)          ? mdr_q[15:0] : rf_a_rdata[15:0];
				end
				if ((uword.au_op == AU_CONSUME_EXT16) && (uword.d_dst == SEL_TMP4)) begin
					idx_ext_q <= pipe_ext16;
				end
				if (((uword.d_dst == SEL_TMP4) && (uword.au_op != AU_CONSUME_EXT16)) || (uword.d_dst == SEL_TMP7) || (uword.eu_op == EU_MASK_CLR_BIT)) begin
					if (uword.au_op == AU_CONSUME_EXT16)
						movem_mask_q <= pipe_ext16;
					else if (uword.eu_op == EU_MASK_CLR_BIT)
						movem_mask_q <= movem_mask_q & ~(16'd1 << movem_lsb_idx);
					else if (uword.eu_op == EU_PASS_A)
						movem_mask_q <= (uword.a_sel == SEL_MDR)       ? mdr_q[15:0] :
						                (uword.a_sel == SEL_UIMM16_ZX) ? uword.imm16 : rf_a_rdata[15:0];
					else if (uword.eu_op == EU_AND)
						movem_mask_q <= rf_a_rdata[15:0] & uword.imm16;
					else
						movem_mask_q <= {8'd0, movem_mask_q[7:0] - uword.imm16[7:0]};
				end

				// Internal micro-ALU flags & CHK trap latch (preserved across PMMU walks & Format $B framing)
				if (!in_pmmu_walk && !(in_bus_fault_q && (upc_cur >= 11'h058)) && !is_df_rerun && !is_b1ff_restore && !rte_uflags_hold_q) begin
					uflags_q <= uflags_next;
				end
				if ((uword.eu_op == EU_CHK) || (uword.eu_op == EU_CHK2_HI)) begin
					chk_trap_q <= eu_chk_trap;
				end

				// Divide-by-zero silicon CCR update before Vector 5 trap
				if ((uword.eu_op == EU_DIV_START) && eu_div_zero) begin
					if (eff_size == SZ_WORD) begin
						if (uword.imm16[11])
							sr_q[3:0] <= 4'b0100;
						else
							sr_q[3:0] <= {a_bus[31], (a_bus[31:16] == 16'd0), 1'b1, 1'b0};
					end else if (ctrl_ext_q[11]) begin
						sr_q[3] <= 1'b0;
						sr_q[2] <= 1'b1;
						sr_q[0] <= 1'b0;
					end else begin
						sr_q[3:0] <= {a_bus[31], (a_bus == 32'd0), 1'b1, 1'b0};
					end
				end else if (uword.cc_mode == CC_DIV) begin
					sr_q[4:0] <= silicon_div_ccr;
				end else if (uword.cc_mode != CC_KEEP) begin
					sr_q[4:0] <= eu_ccr_out;
				end

				// Architectural control register writes via d_dst
				case (uword.d_dst)
					SEL_SR:   sr_q     <= eu_res_lo[15:0] & SR_WRITE_MASK;
					SEL_CCR:  sr_q[4:0]<= eu_res_lo[4:0];
					SEL_VBR: begin
						if (is_movec_inst) begin
							case (ctrl_ext_q[11:0])
								12'h000: sfc_q <= rf_a_rdata[2:0];
								12'h001: dfc_q <= rf_a_rdata[2:0];
								12'h002: begin
									cacr_q           <= rf_a_rdata & CACR_STORED_MASK;
									cacr_clr_q       <= {rf_a_rdata[11:10], rf_a_rdata[3:2]};
									cacr_clr_pulse_q <= |(rf_a_rdata & 32'h0000_0C0C);
								end
								12'h802: caar_q <= rf_a_rdata;
								default: ;
							endcase
						end
					end
					SEL_MDR:    mdr_q    <= eu_res_lo;
					SEL_MDR_HI: mdr_hi_q <= eu_res_lo;
					default: ;
				endcase

				// SEQ_SPECIAL (RESET / STOP / HALT)
				if (uword.seq_op == SEQ_SPECIAL) begin
					if (uword.imm16[1] && !irq_pend_unmasked)
						stopped_q <= 1'b1;
					if (uword.imm16[2])
						halted_q <= 1'b1;
				end

				// SEQ_FAULT_FRAME helper actions
				if (is_ff_op) begin
					case (uword.imm16)
						16'h0000: begin
							in_exc_q <= 1'b1;
							exc_pc_q <= inst_pc_q;
						end
						16'h0001: begin
							in_exc_q <= 1'b1;
							sr_q     <= (sr_q & 16'h371F) | 16'h2000;
						end
						16'h0002: begin
							in_exc_q          <= 1'b1;
							exc_pc_q          <= next_stream_pc;
							exc_inst_addr_q   <= inst_pc_q;
							trace_after_exc_q <= tr_t1_q || tr_t0_q;
						end
						16'h000E: begin
							in_exc_q      <= 1'b1;
							exc_pc_q      <= inst_pc_q;
							sr_q[15:14]   <= 2'b00;
						end
						16'h0038: begin
							in_exc_q <= 1'b1;
							sr_q     <= {2'b00, 1'b1, sr_q[12], 1'b0, irq_lvl_q, 3'b000, sr_q[4:0]};
						end
						16'h0080: begin
							in_exc_q          <= 1'b1;
							exc_pc_q          <= next_stream_pc;
							exc_inst_addr_q   <= inst_pc_q;
							trace_after_exc_q <= tr_t1_q || tr_t0_q;
						end
						16'h00FF: begin
							in_exc_q       <= 1'b0;
							in_bus_fault_q <= 1'b0;
							// MC68030UM §8.1.7: an instruction that did not execute (illegal, unimplemented,
							// address error, ...) is not traced; the forced exceptions are in trace_after_exc_q
							tr_t1_q        <= 1'b0;
							tr_t0_q        <= 1'b0;
							chg_flow_q     <= 1'b0;
							if (trace_after_exc_q) begin
								trace_pend_q      <= 1'b1;
								trace_after_exc_q <= 1'b0;
							end
						end
						16'h9000: begin
							in_exc_q          <= 1'b1;
							exc_pc_q          <= next_stream_pc;
							exc_inst_addr_q   <= inst_pc_q;
							trace_after_exc_q <= tr_t1_q;
						end
						16'h9100: begin
							inst_pc_q <= mdr_q;
						end
						16'h9101: begin
							{ctrl_ext_q, ir_q} <= mdr_q;
							in_exc_q           <= 1'b0;
							tr_t1_q            <= sr_q[15];
							tr_t0_q            <= sr_q[14];
						end
						16'hA000, 16'hB000: begin
							in_exc_q       <= 1'b1;
							in_bus_fault_q <= 1'b1;
							flt_idx_q      <= 5'd0;
							sr_q           <= (sr_q & 16'h371F) | 16'h2000;
						end
						16'hA001, 16'hB001: begin
							flt_idx_q <= flt_idx_q + 5'd1;
						end
						16'hA100, 16'hB100: begin
							in_bus_fault_q <= 1'b1;
							flt_idx_q      <= 5'd0;
							flt_ver_err_q  <= 1'b0;
						end
						16'hA101, 16'hB101: begin
							case (flt_idx_q)
								5'd0:  flt_ssw_q <= eff_dmem_rdata[15:0];
								5'd1:  {flt_sc_q, flt_sb_q} <= eff_dmem_rdata;
								5'd2:  flt_fa_q  <= eff_dmem_rdata;
								5'd4:  flt_dob_q <= eff_dmem_rdata;
								default: begin
									if (uword.imm16[12]) begin
										case (flt_idx_q)
											5'd3:  flt_mar_q <= eff_dmem_rdata;
											5'd5:  au_latched_q <= eff_dmem_rdata;
											5'd6:  flt_upc_state_q[31:0] <= eff_dmem_rdata;
											5'd7:  flt_baddr_q <= eff_dmem_rdata;
											5'd8: begin
												flt_kind_q                     <= eff_dmem_rdata[31:29];
												flt_part_q[24]                 <= eff_dmem_rdata[28];
												{tr_t1_q, tr_t0_q, chg_flow_q} <= eff_dmem_rdata[27:25];
												uflags_q                       <= eff_dmem_rdata[24:21];
												flt_bf_q                       <= eff_dmem_rdata[20];
												if (eff_dmem_rdata[20]) bf_off_q <= au_latched_q;   // word 5, read just before
												flt_ver_err_q                  <= (eff_dmem_rdata[19:16] != 4'h0);
												flt_upc_state_q[47:32]         <= eff_dmem_rdata[15:0];
											end
											5'd9:  mdr_q <= eff_dmem_rdata;
											5'd10: begin
												bf_w_q           <= eff_dmem_rdata[28:24];
												flt_part_q[23:0] <= eff_dmem_rdata[23:0];
											end
											5'd11: {ir_q, ctrl_ext_q}        <= eff_dmem_rdata;
											5'd12: {idx_ext_q, movem_mask_q} <= eff_dmem_rdata;
											default: ;
										endcase
									end
								end
							endcase
							flt_idx_q <= flt_idx_q + 5'd1;
						end
						16'hA1FF, 16'hB1FF: begin
							in_bus_fault_q    <= 1'b0;
							in_exc_q          <= 1'b0;
							rte_uflags_hold_q <= 1'b0;
						end
						16'hBF00: begin
							bf_off_q <= ctrl_ext_q[11] ? a_bus : {27'd0, ctrl_ext_q[10:6]};
							bf_w_q   <= ctrl_ext_q[5]  ? b_bus[4:0] : ctrl_ext_q[4:0];
						end
						16'hC001: begin
							cir_resp_q[14] <= 1'b0;
						end
						16'hC802: begin
							logic [3:0] p8;
							p8           = popcount8(mdr_q[15:8]);
							cp_is_mult_q <= (cir_resp_q[12:8] == 5'b00001);
							cp_rem_q     <= (cir_resp_q[12:8] == 5'b00001)
							              ? ({1'b0, p8, 3'b000} + {2'b00, p8, 2'b00}) : cir_resp_q[7:0];
							cp_sub_q     <= 2'd0;
						end
						16'hC005: begin
							cp_rem_q <= (cp_rem_q >= 8'd4) ? (cp_rem_q - 8'd4) : 8'd0;
						end
						16'hC008, 16'hC009: begin
							cp_rem_q <= cp_rem_q - {5'd0, cp_chunk_bytes};
							cp_sub_q <= (cp_sub_q == 2'd2) ? 2'd0 : (cp_sub_q + 2'd1);
						end
						default: ;
					endcase
				end

				// Clear double-bus-fault window once RTE finishes unstacking Format $A/$B frame
				if (in_bus_fault_q && (uword.d_dst == SEL_A7_ACT) && (uword.eu_op == EU_ADD)) begin
					in_bus_fault_q <= 1'b0;
				end

				// Latch MMU1 popped PC during RTE Format $B header pop
				if (!in_pmmu_walk && !in_exc_q && (uword.d_dst == SEL_MMU1) && (ir_q == 16'h4E73)) begin
					exc_pc_q <= mdr_q;
				end
				if (is_b1ff_restore) begin
					inst_pc_q <= exc_pc_q;
				end

				// End-of-instruction Trace Latch
				if ((uword.seq_op == SEQ_END_INST) && !seq_pending_dispatch && !in_exc_q) begin
					if (tr_t1_q || (tr_t0_q && (chg_flow_q || (uword.au_op == AU_LOAD_PC_A)))) begin
						trace_pend_q    <= 1'b1;
						exc_inst_addr_q <= inst_pc_q;
					end
					tr_t1_q    <= 1'b0;
					tr_t0_q    <= 1'b0;
					chg_flow_q <= 1'b0;
				end
			end

			// ---------------------------------------------------------------
			// Fault / Exception Injection Snapshot Capture
			// ---------------------------------------------------------------
			if (fault_inject_req) begin
				df_rerun_act_q    <= 1'b0;
				rte_uflags_hold_q <= 1'b0;
				if (double_bus_fault || (odd_pc_fault && in_bus_fault_q)) begin
					halted_q <= 1'b1;
				end else if (odd_pc_fault) begin
					in_exc_q       <= 1'b1;
					in_bus_fault_q <= 1'b1;
					exc_pc_q       <= inst_pc_q;
					flt_ssw_q      <= {2'b00, 1'b1, 1'b1, 3'b000, 1'b0, 1'b0, 1'b1, 2'b00, 1'b0, prog_fc_cur};
					flt_sc_q       <= 16'd0;
					flt_sb_q       <= 16'd0;
					flt_baddr_q    <= bnd_flt_baddr_plus2;
					flt_fa_q       <= 32'd0;
					flt_dob_q      <= 32'd0;
					flt_kind_q     <= FLT_BOUNDARY;
					flt_bf_q       <= 1'b0;
					trace_pend_q   <= 1'b0;
				end else if (cir_init_berr || pmmu_ill_trap || movec_ill_trap) begin
					in_exc_q <= 1'b1;
					exc_pc_q <= inst_pc_q;
				end else if (pmmu_cfg_trap) begin
					in_exc_q        <= 1'b1;
					exc_pc_q        <= next_stream_pc;
					exc_inst_addr_q <= inst_pc_q;
				end else if (!in_pmmu_walk && (sync_held_wpb_flt || sync_mmu_fault || sync_dmem_berr || sync_ext_fault)) begin
					in_exc_q        <= 1'b1;
					in_bus_fault_q  <= 1'b1;
					exc_pc_q        <= inst_pc_q;
					flt_upc_state_q <= upc_save_state;
					flt_mar_q       <= mar_out;
					if (!is_df_rerun && !df_rerun_active) flt_bf_q <= bf_acc && dmem_active;
					flt_sc_q        <= pipe_stage_c;
					flt_sb_q        <= pipe_stage_b;
					flt_baddr_q     <= pipe_stage_b_addr;

					if (sync_held_wpb_flt) begin
						late_fault_ack_q <= 1'b1;
						flt_fa_q   <= fault_addr_out;
						flt_dob_q  <= fault_wdata_out;
						flt_ssw_q  <= {2'b00, ~pipe_ext16_valid | pipe_ext_fault, ~pipe_ext32_valid | pipe_ext_fault,
						               3'b000, fault_ssw_out[8:0]};
						flt_part_q <= 25'd0;
						flt_kind_q <= is_df_rerun ? FLT_BOUNDARY : FLT_HELD_WPB;
					end else if (sync_ext_fault) begin
						flt_fa_q   <= 32'd0;
						flt_dob_q  <= 32'd0;
						flt_ssw_q  <= {pipe_ext16_valid & pipe_ext_fault, need_ext32_now,
						               1'b1, 1'b1, 3'b000, 1'b0, 1'b0, 1'b1, 2'b00, 1'b0, prog_fc_cur};
						flt_part_q <= 25'd0;
						flt_kind_q <= FLT_EXT_STREAM;
					end else if (sync_mmu_fault) begin
						flt_fa_q   <= cur_dmem_la;
						flt_dob_q  <= dmem_is_rw ? 32'd0 : (cross_p2_q ? cross_p2_wdata : eff_dmem_wdata);
						flt_ssw_q  <= {2'b00, ~pipe_ext16_valid | pipe_ext_fault, ~pipe_ext32_valid | pipe_ext_fault,
						               3'b000, 1'b1, dmem_is_rmw, dmem_is_rw, fault_siz_enc, 1'b0, dmem_fc_sel};
						flt_part_q <= (cross_p2_q && dmem_is_rw) ? {1'b1, cross_p1_data_q} : 25'd0;
						flt_kind_q <= is_df_rerun ? FLT_BOUNDARY : (dmem_is_rw ? FLT_SYNC_RD : FLT_SYNC_WR);
					end else begin
						if (d_cross_256b && !cross_p2_q) begin
							flt_fa_q   <= eff_dmem_la;
							flt_dob_q  <= dmem_is_rw ? 32'd0 : eff_dmem_wdata;
							flt_ssw_q  <= {2'b00, ~pipe_ext16_valid | pipe_ext_fault, ~pipe_ext32_valid | pipe_ext_fault,
							               3'b000, 1'b1, dmem_is_rmw, dmem_is_rw, cur_siz_enc, 1'b0, dmem_fc_sel};
							flt_part_q <= 25'd0;
						end else begin
							flt_fa_q   <= fault_addr_out;
							flt_dob_q  <= fault_wdata_out;
							flt_ssw_q  <= {2'b00, ~pipe_ext16_valid | pipe_ext_fault, ~pipe_ext32_valid | pipe_ext_fault,
							               3'b000, fault_ssw_out[8:0]};
							flt_part_q <= (cross_p2_q && dmem_is_rw) ? {1'b1, cross_p1_data_q} :
							              (dmem_is_rw && (dmem_rdata[25:24] == 2'b11))
							              ? {1'b1, dmem_rdata[23:0]} : 25'd0;
						end
						flt_kind_q <= is_df_rerun ? FLT_BOUNDARY : (dmem_is_rw ? FLT_SYNC_RD : FLT_SYNC_WR);
					end
				end else if (mid_cp_irq_trap) begin
					in_exc_q  <= 1'b1;
					exc_pc_q  <= inst_pc_q;
					irq_lvl_q <= nmi_pend ? 3'd7 : ipl_level;
				end else if (bnd_late_fault) begin
					late_fault_ack_q <= 1'b1;
					in_exc_q       <= 1'b1;
					in_bus_fault_q <= 1'b1;
					exc_pc_q       <= pipe_ir_pc;
					flt_fa_q       <= fault_addr_out;
					flt_dob_q      <= fault_wdata_out;
					flt_ssw_q      <= {2'b00, ~pipe_ext16_valid | pipe_ext_fault, ~pipe_ext32_valid | pipe_ext_fault,
					                   3'b000, fault_ssw_out[8:0]};
					flt_sc_q       <= pipe_stage_c;
					flt_sb_q       <= pipe_stage_b;
					flt_baddr_q    <= pipe_stage_b_addr;
					flt_kind_q     <= FLT_BOUNDARY;
					flt_bf_q       <= 1'b0;
				end else if (bnd_trace_trap) begin
					in_exc_q     <= 1'b1;
					trace_pend_q <= 1'b0;
					tr_t1_q      <= 1'b0;
					tr_t0_q      <= 1'b0;
					chg_flow_q   <= 1'b0;
					exc_pc_q     <= pipe_ir_pc;
					if (bnd_trace_Now) begin
						exc_inst_addr_q <= inst_pc_q;
					end
				end else if (bnd_irq_trap) begin
					in_exc_q  <= 1'b1;
					stopped_q <= 1'b0;
					exc_pc_q  <= pipe_ir_pc;
					irq_lvl_q <= nmi_pend ? 3'd7 : ipl_level;
				end else if (bnd_ir_fault) begin
					in_exc_q       <= 1'b1;
					in_bus_fault_q <= 1'b1;
					exc_pc_q       <= pipe_ir_pc;
					flt_fa_q       <= 32'd0;
					flt_dob_q      <= 32'd0;
					flt_sc_q       <= 16'd0;
					flt_sb_q       <= 16'd0;
					flt_baddr_q    <= bnd_flt_baddr_plus2;
					flt_ssw_q      <= {1'b1, 1'b0, 1'b1, 1'b1, 3'b000, 1'b0, 1'b0, 1'b1, 2'b00, 1'b0, prog_fc_cur};
					flt_kind_q     <= FLT_BOUNDARY;
					flt_bf_q       <= 1'b0;
				end else if (bnd_priv_trap) begin
					in_exc_q  <= 1'b1;
					ir_q      <= pipe_ir;
					inst_pc_q <= pipe_ir_pc;
					exc_pc_q  <= pipe_ir_pc;
					tr_t1_q   <= 1'b0;
					tr_t0_q   <= 1'b0;
					chg_flow_q<= 1'b0;
				end
			end

			// ---------------------------------------------------------------
			// Primary Instruction Dispatch Latch & Lockstep Retirement Tracker
			// ---------------------------------------------------------------
			if (bnd_can_dispatch) begin
				ir_q             <= pipe_ir;
				inst_pc_q        <= pipe_ir_pc;
				exc_pc_q         <= pipe_ir_pc;
				in_exc_q         <= dec_entry.is_illegal || dec_entry.is_linea || dec_entry.is_linef || bnd_priv_trap;
				in_bus_fault_q   <= 1'b0;
				tr_t1_q          <= (dec_entry.is_illegal || dec_entry.is_linea || dec_entry.is_linef || bnd_priv_trap) ? 1'b0 : sr_q[15];
				tr_t0_q          <= (dec_entry.is_illegal || dec_entry.is_linea || dec_entry.is_linef || bnd_priv_trap) ? 1'b0 : sr_q[14];
				chg_flow_q       <= 1'b0;
				rte_mdr_ready_q   <= 1'b0;
				rte_wr_done_q     <= 1'b0;
				rte_uflags_hold_q <= 1'b0;
`ifdef VERILATOR
				ret_prev_valid_q <= 1'b1;
				ret_prev_pc_q    <= pipe_ir_pc;
				ret_prev_ir_q    <= pipe_ir;
`endif
			end
		end
	end

	// -----------------------------------------------------------------------
	// Debug & Differential Lockstep Retirement Outputs
	// -----------------------------------------------------------------------
	assign dbg_pc       = inst_pc_q;
	assign dbg_sr       = sr_q;
	assign dbg_halted   = halted_q;

	logic       tm_inst_q;
	logic [1:0] tm_pop_q, tm_md_d, tm_md_q;
	initial begin tm_inst_q = 1'b0; tm_pop_q = 2'd0; tm_md_d = 2'd0; tm_md_q = 2'd0; end
	always @(posedge clk_40) begin
		if (reset) begin
			tm_inst_q <= 1'b0;
			tm_pop_q  <= 2'd0;
			tm_md_d   <= 2'd0;
			tm_md_q   <= 2'd0;
		end else if (ce) begin
			tm_inst_q <= bnd_can_dispatch;
			tm_pop_q  <= pipe_ext_take + {1'b0, bnd_can_dispatch};
			// the operation starts after its dispatch: its time is the new instruction's
			tm_md_d   <= !bnd_can_dispatch ? 2'd0 :
			             (pipe_ir[15:12] == 4'hC && pipe_ir[7:6] == 2'b11) ? 2'd1 :
			             (pipe_ir[15:12] == 4'h8 && pipe_ir[7:6] == 2'b11) ? {1'b1, pipe_ir[8]} : 2'd0;
			tm_md_q   <= tm_md_d;
		end
	end
	assign tm_inst = tm_inst_q;
	assign tm_pop  = tm_pop_q;
	assign tm_md   = tm_md_q;
`ifdef VERILATOR
	assign retire_valid = ce && !reset && bnd_can_dispatch && ret_prev_valid_q;
	assign retire_pc    = ret_prev_pc_q;
	assign retire_ir    = ret_prev_ir_q;
	assign retire_sr    = sr_q;
	assign retire_regs  = dbg_arch_regs;
`else
	assign retire_valid = 1'b0;
	assign retire_pc    = 32'd0;
	assign retire_ir    = 16'd0;
	assign retire_sr    = 16'd0;
	assign retire_regs  = '0;
	wire _unused_dbg_regs = &{1'b0, dbg_arch_regs};
`endif

	wire _unused_ok = &{1'b0, upc_cur, dec_entry, eu_res_hi,
		eu_movem_idx_unused, eu_movem_nz_unused, eu_div_quot8, eu_div_u16_ovf,
		a_is_areg, d_is_a7, pmmu_tc_enable,
		fault_ssw_out[15:9], wpb_save_state, uword.priv_req};

endmodule
