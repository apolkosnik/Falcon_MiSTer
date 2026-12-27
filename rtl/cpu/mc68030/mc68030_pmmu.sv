// Motorola MC68030 On-Die Paged Memory Management Unit (PMMU):
//   - Architectural TC, 64-bit SRP, 64-bit CRP, TT0, TT1, MMUSR + config validation
//   - True 22-entry fully-associative CAM tags + pseudo-LRU H history replacement
//   - 32x28b async-read MLAB translated-address payload RAM ({PA[31:8], B, CI, WP, M})
//   - Hardware descriptor-index & limit checker assisting microcode table searches
// Reference: MC68030UM/AD Section 9.

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE BALANCED" *)
module mc68030_pmmu
	import mc68030_pkg::*;
#(
	parameter bit ENABLE_PMMU = 1'b1
) (
	input  wire               clk,
	input  wire               ce,
	input  wire               reset,
	input  wire               mmudis_n,

	// 0-clock combinational translation lookup port
	input  wire               lu_req,
	input  wire        [31:0] lu_la,
	input  wire         [2:0] lu_fc,
	input  wire               lu_rw,
	input  wire               lu_rmw,
	output logic              lu_hit,
	output logic       [31:0] lu_pa,
	output logic              lu_ci,
	output logic              lu_fault_berr,
	output logic              lu_fault_wp,
	output logic              lu_need_walk,

	// Microcode control & table-walk assist interface
	input  pmmu_op_t          pmmu_op,
	input  wire         [2:0] pmmu_reg_sel,
	input  wire        [31:0] pmmu_din_lo,
	input  wire        [31:0] pmmu_din_hi,
	input  wire        [31:0] pmmu_walk_lo,
	input  wire         [2:0] pmmu_fc_arg,
	input  wire         [2:0] pmmu_mask_arg,
	input  wire         [2:0] pmmu_ptest_level,
	input  wire               pmmu_ptest_rw,
	input  wire               pmmu_walk_berr,

	output logic       [31:0] pmmu_dout_lo,
	output logic       [31:0] pmmu_dout_hi,
	output logic              pmmu_cfg_err,
	output logic              pmmu_walk_done,
	output logic              pmmu_walk_fault,
	output logic              pmmu_walk_long_desc,
	output logic              pmmu_walk_need_um,
	output logic              pmmu_tc_enable
);

	localparam int ATC_ENTRIES = 22;

	// Helper functions (MC68030UM Section 9)
	function automatic logic tt_match(
		input logic  [7:0] tt_lab,
		input logic  [7:0] tt_lam,
		input logic        tt_e,
		input logic        tt_rw,
		input logic        tt_rmw,
		input logic  [2:0] tt_fcb,
		input logic  [2:0] tt_fcm,
		input logic  [7:0] la_hi,
		input logic  [2:0] fc,
		input logic        rw,
		input logic        rmw
	);
		logic addr_ok, fc_ok, rw_ok;
		addr_ok = (((la_hi ^ tt_lab) & ~tt_lam) == 8'd0);
		fc_ok   = (((fc ^ tt_fcb) & ~tt_fcm) == 3'd0);
		rw_ok   = tt_rmw ? 1'b1 : (!rmw && (rw == tt_rw));
		return tt_e && addr_ok && fc_ok && rw_ok;
	endfunction

	// Extract w-bit index field from LA[31:8] using precomputed next_bitpos = bitpos - w
	function automatic logic [14:0] extract_field(
		input logic [23:0] la_hi,
		input logic  [4:0] next_bp,
		input logic  [3:0] w
	);
		logic  [4:0] shift_r;
		logic [23:0] shifted;
		logic [14:0] mask;
		logic        unused_hi;
		shift_r   = next_bp - 5'd7;
		shifted   = la_hi >> shift_r;
		unused_hi = ^shifted[23:15];
		for (int b = 0; b < 15; b++)
			mask[b] = (w > b[3:0]) ^ (unused_hi & 1'b0);
		return shifted[14:0] & mask;
	endfunction

	// Bitmask of LA[31:8] bits at or below bitpos for early termination
	function automatic logic [23:0] low_mask_24(input logic [4:0] bitpos);
		logic [23:0] m;
		logic  [4:0] bp_i;
		for (int i = 0; i < 24; i++) begin
			bp_i = i[4:0] + 5'd8;
			m[i] = (bp_i <= bitpos);
		end
		return m;
	endfunction

			function automatic logic lim_viol(
				input logic        lu,
				input logic [14:0] lim,
				input logic [14:0] idx
			);
				return lu ? (idx < lim) : (idx > lim);
			endfunction

			// Architectural PMMU registers (MC68030UM Section 9.7)
			logic [31:0] tc_q;
			logic [31:0] srp_hi_q, srp_lo_q;
			logic [31:0] crp_hi_q, crp_lo_q;
			logic [31:0] tt0_q, tt1_q;
			logic [15:0] mmusr_q;
			logic        cfg_err_q;

			wire         tc_e   = tc_q[31];
			wire         tc_sre = tc_q[25];
			wire         tc_fcl = tc_q[24];
			wire   [3:0] tc_ps  = tc_q[23:20];
			wire   [3:0] tc_is  = tc_q[19:16];
			wire   [3:0] tc_tia = tc_q[15:12];
			wire   [3:0] tc_tib = tc_q[11:8];
			wire   [3:0] tc_tic = tc_q[7:4];
			wire   [3:0] tc_tid = tc_q[3:0];

			// Active page-offset mask for LA[14:8] (PS = 8..15 -> 256B..32KB)
			wire [6:0] page_mask_lo = {
				tc_ps[3] & (tc_ps[2:0] <= 3'd6),
				tc_ps[3] & (tc_ps[2:0] <= 3'd5),
				tc_ps[3] & (tc_ps[2:0] <= 3'd4),
				tc_ps[3] & (tc_ps[2:0] <= 3'd3),
				tc_ps[3] & (tc_ps[2:0] <= 3'd2),
				tc_ps[3] & (tc_ps[2:0] <= 3'd1),
				tc_ps[3] & (tc_ps[2:0] == 3'd0)
			};
			wire [23:0] page_mask_24 = {17'h1FFFF, page_mask_lo};

			// Configuration validation (MC68030UM Section 9.7.1 / 9.7.2 / 9.7.5.3)
			wire  [3:0] wr_ps  = pmmu_din_lo[23:20];
			wire  [3:0] wr_is  = pmmu_din_lo[19:16];
			wire  [3:0] wr_tia = pmmu_din_lo[15:12];
			wire  [3:0] wr_tib = pmmu_din_lo[11:8];
			wire  [3:0] wr_tic = pmmu_din_lo[7:4];
			wire  [3:0] wr_tid = pmmu_din_lo[3:0];

			logic [6:0] wr_tc_sum;
			logic       tc_cfg_invalid, rp_cfg_invalid, cfg_err_comb, flush_all_op;
			always_comb begin
				wr_tc_sum = {3'd0, wr_ps} + {3'd0, wr_is} + {3'd0, wr_tia};
				if (wr_tia != 4'd0) begin
					wr_tc_sum = wr_tc_sum + {3'd0, wr_tib};
					if (wr_tib != 4'd0) begin
						wr_tc_sum = wr_tc_sum + {3'd0, wr_tic};
						if (wr_tic != 4'd0)
							wr_tc_sum = wr_tc_sum + {3'd0, wr_tid};
					end
				end
				tc_cfg_invalid = pmmu_din_lo[31] && (!pmmu_din_lo[23] || (wr_tia == 4'd0) || (wr_tc_sum != 7'd32));
				rp_cfg_invalid = (pmmu_din_hi[1:0] == 2'b00);
				cfg_err_comb   = 1'b0;
				if (pmmu_op == PMMU_REG_WR) begin
					case (pmmu_reg_sel)
						3'd0:    cfg_err_comb = tc_cfg_invalid;
						3'd1,
						3'd2:    cfg_err_comb = rp_cfg_invalid;
						default: cfg_err_comb = 1'b0;
					endcase
				end
				// MC68030UM Section 9.7.5.1: valid writes to TC/SRP/CRP/TT0/TT1 flush ATC unless FD=1
				flush_all_op = (pmmu_op == PMMU_PFLUSHA) ||
				               ((pmmu_op == PMMU_REG_WR) && !cfg_err_comb && pmmu_ptest_rw && (pmmu_reg_sel <= 3'd4));
			end

			// 22-entry fully-associative CAM tag array + pseudo-LRU history
			// tag_vpn_q stores page-masked VPN[31:8] (TC write flushes ATC)
			logic [ATC_ENTRIES-1:0] tag_valid_q;
			logic [2:0]             tag_fc_q  [0:ATC_ENTRIES-1];
			logic [23:0]            tag_vpn_q [0:ATC_ENTRIES-1];
			logic [ATC_ENTRIES-1:0] hist_q;

			// 32x28b async-read MLAB payload RAM: {PA[31:8], B, CI, WP, M}
			(* ramstyle = "MLAB, no_rw_check" *) logic [27:0] atc_payload [0:31];

			// 1-cycle deferred write buffer + combinational bypass (no MLAB RDW hazard)
			logic        wb_pend_valid_q;
			logic  [4:0] wb_pend_idx_q;
			logic [27:0] wb_pend_data_q;

			always @(posedge clk) begin
				if (ENABLE_PMMU && ce && wb_pend_valid_q)
					atc_payload[wb_pend_idx_q] <= wb_pend_data_q;
			end

			// Table-walk assist state registers
			logic [23:0] walk_la_hi_q;
			logic  [2:0] walk_fc_q;
			logic        walk_write_q;
			logic        walk_is_ptest_q;
			logic  [2:0] walk_maxlvl_q;
			logic  [2:0] walk_n_q;
			logic        walk_b_q, walk_l_q, walk_s_q, walk_wp_q, walk_i_q, walk_m_q, walk_ci_q;
			logic  [4:0] walk_bitpos_q;
			logic  [1:0] walk_fld_q;
			logic        walk_fld_done_q;
			logic        walk_indirect_q;
			logic [29:0] walk_cur_desc_pa_q;
			logic [29:0] walk_last_desc_pa_q;

			logic [31:0] walk_um_word_q;
			logic        walk_done_q;
			logic        walk_fault_q;
			logic        walk_long_desc_q;
			logic        walk_need_um_q;

			// Single shared 22-entry CAM comparator (0-clock lookup, PFLUSH, PTEST0, ATC_LOAD)
			logic                   cam_aux_mode;
			logic            [23:0] cam_vpn_raw, cam_vpn;
			logic             [2:0] cam_fc;
			logic             [2:0] cam_fc_mask;
			logic                   cam_use_vpn;
			logic [ATC_ENTRIES-1:0] cam_match_vec;
			logic                   cam_hit;
			logic             [4:0] cam_hit_idx;

			always_comb begin
				cam_aux_mode = 1'b0;
				cam_vpn_raw  = lu_la[31:8];
				cam_fc       = lu_fc;
				cam_fc_mask  = 3'b111;
				cam_use_vpn  = 1'b1;

				case (pmmu_op)
					PMMU_PFLUSH_FC: begin
						cam_aux_mode = 1'b1;
						cam_vpn_raw  = 24'd0;
						cam_fc       = pmmu_fc_arg;
						cam_fc_mask  = pmmu_mask_arg;
						cam_use_vpn  = 1'b0;
					end
					PMMU_PFLUSH_FCEA: begin
						cam_aux_mode = 1'b1;
						cam_vpn_raw  = pmmu_din_lo[31:8];
						cam_fc       = pmmu_fc_arg;
						cam_fc_mask  = pmmu_mask_arg;
						cam_use_vpn  = 1'b1;
					end
					PMMU_PTEST0: begin
						cam_aux_mode = 1'b1;
						cam_vpn_raw  = pmmu_din_lo[31:8];
						cam_fc       = pmmu_fc_arg;
						cam_fc_mask  = 3'b111;
						cam_use_vpn  = 1'b1;
					end
					PMMU_ATC_LOAD: begin
						cam_aux_mode = 1'b1;
						cam_vpn_raw  = walk_la_hi_q;
						cam_fc       = walk_fc_q;
						cam_fc_mask  = 3'b111;
						cam_use_vpn  = 1'b1;
					end
					default: ;
				endcase

				cam_vpn = cam_vpn_raw & page_mask_24;

				for (int k = 0; k < ATC_ENTRIES; k++) begin
					cam_match_vec[k] = tag_valid_q[k] &&
					                   (((tag_fc_q[k] ^ cam_fc) & cam_fc_mask) == 3'd0) &&
					                   (!cam_use_vpn || (tag_vpn_q[k] == cam_vpn));
				end
				cam_hit     = |cam_match_vec;
				cam_hit_idx = 5'd0;
				for (int k = 0; k < ATC_ENTRIES; k++) begin
					if (cam_match_vec[k])
						cam_hit_idx = cam_hit_idx | k[4:0];
				end
			end

			// Single async MLAB read port driven directly by cam_hit_idx
			logic [27:0] mlab_raw, mlab_data;
			logic [23:0] mlab_pfn;
			logic        mlab_b, mlab_ci, mlab_wp, mlab_m;

			always_comb begin
				mlab_raw  = atc_payload[cam_hit_idx];
				mlab_data = (wb_pend_valid_q && (cam_hit_idx == wb_pend_idx_q))
				            ? wb_pend_data_q : mlab_raw;
				mlab_pfn  = mlab_data[27:4];
				mlab_b    = mlab_data[3];
				mlab_ci   = mlab_data[2];
				mlab_wp   = mlab_data[1];
				mlab_m    = mlab_data[0];
			end

			// Single shared TT0/TT1 comparator pair (lookup and PTEST #0; PTEST #1..7 walks tables ignoring TT)
			logic [7:0] tt_la_hi;
			logic [2:0] tt_fc;
			logic       tt_rw, tt_rmw, tt_in_ptest;
			logic       tt0_hit, tt1_hit, tt_any_hit, tt_ci;

			always_comb begin
				tt_in_ptest = 1'b0;
				tt_la_hi    = lu_la[31:24];
				tt_fc       = lu_fc;
				tt_rw       = lu_rw;
				tt_rmw      = lu_rmw;
				if (pmmu_op == PMMU_PTEST0) begin
					tt_in_ptest = 1'b1;
					tt_la_hi    = pmmu_din_lo[31:24];
					tt_fc       = pmmu_fc_arg;
					tt_rw       = pmmu_ptest_rw;
					tt_rmw      = 1'b0;
				end

				tt0_hit    = mmudis_n && (tt_fc != 3'b111) &&
				             tt_match(tt0_q[31:24], tt0_q[23:16], tt0_q[15], tt0_q[9], tt0_q[8], tt0_q[6:4], tt0_q[2:0],
				                      tt_la_hi, tt_fc, tt_rw, tt_rmw);
				tt1_hit    = mmudis_n && (tt_fc != 3'b111) &&
				             tt_match(tt1_q[31:24], tt1_q[23:16], tt1_q[15], tt1_q[9], tt1_q[8], tt1_q[6:4], tt1_q[2:0],
				                      tt_la_hi, tt_fc, tt_rw, tt_rmw);
				tt_any_hit = tt0_hit || tt1_hit;
				tt_ci      = (tt0_hit & tt0_q[10]) | (tt1_hit & tt1_q[10]);
			end

			// 0-clock combinational lookup outputs
			wire lu_is_cpu    = (lu_fc == 3'b111);
			wire lu_write     = !lu_rw || lu_rmw;
			wire lu_pause     = cam_aux_mode || tt_in_ptest;
			wire lu_translate = mmudis_n && tc_e && !lu_is_cpu && !tt_any_hit;

			wire lu_atc_hit_ok =
				lu_req && !lu_pause && lu_translate && cam_hit &&
				!mlab_b && !(lu_write && mlab_wp) && !(lu_write && !mlab_m);

			always_comb begin
				lu_hit        = !ENABLE_PMMU;
				lu_pa         = lu_la;
				lu_ci         = lu_is_cpu;
				lu_fault_berr = 1'b0;
				lu_fault_wp   = 1'b0;
				lu_need_walk  = 1'b0;

				if (ENABLE_PMMU && !lu_pause) begin
					if (!lu_translate) begin
						lu_hit = lu_req;
						lu_pa  = lu_la;
						lu_ci  = lu_is_cpu ? 1'b1 : (tt_any_hit ? tt_ci : 1'b0);
					end else if (lu_req) begin
						if (!cam_hit) begin
							lu_need_walk = 1'b1;
						end else begin
							lu_pa = {mlab_pfn[23:7],
							         (mlab_pfn[6:0] & page_mask_lo) | (lu_la[14:8] & ~page_mask_lo),
							         lu_la[7:0]};
							lu_ci = mlab_ci;
							if (mlab_b) begin
								lu_fault_berr = 1'b1;
							end else if (lu_write && mlab_wp) begin
								lu_fault_wp = 1'b1;
							end else if (lu_write && !mlab_m) begin
								lu_need_walk = 1'b1;
							end else begin
								lu_hit = 1'b1;
							end
						end
					end
				end
			end

			// Hardware-authentic fixed-priority pseudo-LRU H-bit victim selection (MC68030UM Section 9.4.3)
			logic [ATC_ENTRIES-1:0] cand_vec;
			logic [4:0]             victim_idx, atc_load_idx;
			logic [ATC_ENTRIES-1:0] atc_load_onehot;
			logic                   do_atc_load, do_pflush_sel;

			always_comb begin
				cand_vec   = (tag_valid_q != {ATC_ENTRIES{1'b1}}) ? ~tag_valid_q : ~hist_q;
				victim_idx = 5'd0;
				for (int k = ATC_ENTRIES - 1; k >= 0; k--) begin
					if (cand_vec[k])
						victim_idx = k[4:0];
				end

				do_atc_load     = (pmmu_op == PMMU_ATC_LOAD) && !walk_l_q;
				do_pflush_sel   = (pmmu_op == PMMU_PFLUSH_FC) || (pmmu_op == PMMU_PFLUSH_FCEA);
				atc_load_idx    = cam_hit ? cam_hit_idx : victim_idx;
				atc_load_onehot = {{(ATC_ENTRIES-1){1'b0}}, 1'b1} << atc_load_idx;
			end

			// Shared table-walk combinational datapath (INIT / PLOAD_INIT / STEP)
			logic        is_walk_init;
			logic [23:0] init_la_hi;
			logic  [2:0] init_fc;
			logic        init_write;
			logic        init_ptest;
			logic  [2:0] init_maxlvl;

			always_comb begin
				is_walk_init = (pmmu_op == PMMU_WALK_INIT) || (pmmu_op == PMMU_PLOAD_INIT);
				init_la_hi   = (pmmu_op == PMMU_WALK_INIT) ? lu_la[31:8] : pmmu_din_lo[31:8];
				init_fc      = (pmmu_op == PMMU_WALK_INIT) ? lu_fc : pmmu_fc_arg;
				init_write   = (pmmu_op == PMMU_WALK_INIT) ? (!lu_rw || lu_rmw) : !pmmu_ptest_rw;
				init_ptest   = (pmmu_op == PMMU_PLOAD_INIT) && (pmmu_ptest_level != 3'd0);
				init_maxlvl  = init_ptest ? pmmu_ptest_level : 3'd7;
			end

			wire        use_srp  = tc_sre && init_fc[2];
			wire [31:0] root_hi  = use_srp ? srp_hi_q : crp_hi_q;
			wire [31:0] root_lo  = use_srp ? srp_lo_q : crp_lo_q;
			wire  [1:0] root_dt  = root_hi[1:0];
			wire        root_lu  = root_hi[31];
			wire [14:0] root_lim = root_hi[30:16];
			wire [27:0] root_ta  = root_lo[31:4];

			// Current step field widths
			logic [3:0] cur_fld_w, next_fld_w;
			always_comb begin
				case (walk_fld_q)
					2'd0:    begin cur_fld_w = tc_tia; next_fld_w = tc_tib; end
					2'd1:    begin cur_fld_w = tc_tib; next_fld_w = tc_tic; end
					2'd2:    begin cur_fld_w = tc_tic; next_fld_w = tc_tid; end
					default: begin cur_fld_w = tc_tid; next_fld_w = 4'd0;   end
				endcase
			end
			wire fld_avail = !walk_fld_done_q && (cur_fld_w != 4'd0);

			// Descriptor decode for PMMU_WALK_STEP (isolated from ATC CAM / wr_tc_sum pmmu_din_lo port)
			wire [31:0] desc_ctrl  = walk_long_desc_q ? pmmu_din_hi : pmmu_walk_lo;
			wire [31:0] desc_addr  = pmmu_walk_lo;
			wire  [1:0] d_dt       = desc_ctrl[1:0];
			wire        d_wp       = desc_ctrl[2];
			wire        d_u        = desc_ctrl[3];
			wire        d_m        = desc_ctrl[4];
			wire        d_ci       = desc_ctrl[6];
			wire        d_s        = walk_long_desc_q && desc_ctrl[8];
			wire        d_lu       = desc_ctrl[31];
			wire [14:0] d_lim      = desc_ctrl[30:16];

			wire        d_is_ind   = d_dt[1] && !fld_avail && !walk_indirect_q;
			wire        d_sv_next  = walk_s_q | (d_s && !walk_fc_q[2]);
			wire        d_wp_next  = walk_wp_q | d_wp;
			wire  [2:0] n_next     = walk_n_q + 3'd1;

			// Shared index extractor, limit checker, and unified 30-bit walk address adder
			wire  [4:0] init_bitpos    = 5'd31 - {1'b0, tc_is};
			wire [23:0] ef_la_hi       = is_walk_init ? init_la_hi : walk_la_hi_q;
			wire  [4:0] ef_bitpos      = is_walk_init ? init_bitpos : walk_bitpos_q;
			wire  [3:0] ef_w           = is_walk_init ? tc_tia : cur_fld_w;
			wire  [4:0] ef_next_bitpos = ef_bitpos - {1'b0, ef_w};
			wire [14:0] ef_idx         = extract_field(ef_la_hi, ef_next_bitpos, ef_w);

			wire        lim_lu_in      = is_walk_init ? root_lu  : d_lu;
			wire [14:0] lim_val_in     = is_walk_init ? root_lim : d_lim;
			wire        lim_err        = lim_viol(lim_lu_in, lim_val_in, ef_idx);

			wire        walk_is_page   = is_walk_init ? (root_dt == 2'b01) : (d_dt == 2'b01);
			wire [27:0] tbl_base_in    = is_walk_init ? root_ta : desc_addr[31:4];
			wire [23:0] pa_off_mask_24 = (!is_walk_init && (walk_indirect_q || !fld_avail))
			                             ? 24'd0 : low_mask_24(ef_bitpos);
			wire [14:0] tbl_idx_in     = (is_walk_init && tc_fcl) ? {12'd0, init_fc} : ef_idx;
			wire        tbl_is_long    = is_walk_init ? (root_dt == 2'b11) : (d_dt == 2'b11);

			wire [29:0] walk_add_a     = walk_is_page
			                             ? {tbl_base_in[27:4] & page_mask_24, 6'd0}
			                             : {tbl_base_in, 2'd0};
			wire [29:0] walk_add_b     = walk_is_page
			                             ? {ef_la_hi & pa_off_mask_24, 6'd0}
			                             : (tbl_is_long ? {14'd0, tbl_idx_in, 1'd0} : {15'd0, tbl_idx_in});
			wire [29:0] walk_add_sum   = walk_add_a + walk_add_b;
			wire [29:0] next_tbl_pa_w  = walk_add_sum;

			// Pre-decoded walk step update helpers to keep sequential muxes small
			wire        step_page_set_m   = walk_write_q && !d_wp_next;
			wire        step_page_need_um = !walk_is_ptest_q && !d_sv_next && (!d_u || (step_page_set_m && !d_m));
			wire        step_tbl_need_u   = !walk_is_ptest_q && !d_sv_next && !d_u && !(walk_is_ptest_q && (n_next == walk_maxlvl_q));
			wire [31:0] step_um_word      = desc_ctrl | 32'h0000_0008 |
			                                ((d_dt == 2'b01 && step_page_set_m) ? 32'h0000_0010 : 32'd0);

			// PTEST0 and PTEST_FIN MMUSR builders (MC68030UM Section 9.7: only PTEST #0 sets T)
			wire [15:0] pt0_mmusr =
				tt_any_hit ? 16'h0040 :
				!cam_hit   ? 16'h0400 :
				             {mlab_b, 1'b0, 1'b0, 1'b0, mlab_wp, mlab_b, mlab_m, 9'd0};

			wire [15:0] ptf_mmusr =
				{walk_b_q, walk_l_q, walk_s_q, 1'b0, walk_wp_q, walk_i_q, walk_m_q,
				 6'b000000, walk_n_q};

			// Architectural register read mux
			logic [31:0] reg_rd_lo, reg_rd_hi;
			always_comb begin
				reg_rd_lo = 32'd0;
				reg_rd_hi = 32'd0;
				case (pmmu_reg_sel)
					3'd0:    reg_rd_lo = tc_q;
					3'd1:    begin reg_rd_hi = srp_hi_q; reg_rd_lo = srp_lo_q; end
					3'd2:    begin reg_rd_hi = crp_hi_q; reg_rd_lo = crp_lo_q; end
					3'd3:    reg_rd_lo = tt0_q;
					3'd4:    reg_rd_lo = tt1_q;
					3'd5:    reg_rd_lo = {16'd0, mmusr_q};
					default: begin reg_rd_lo = 32'd0; reg_rd_hi = 32'd0; end
				endcase
			end

			// Consolidated pseudo-LRU history update vector (shared by hit and ATC_LOAD)
			wire                   hist_set_en   = do_atc_load || lu_atc_hit_ok;
			wire [ATC_ENTRIES-1:0] hist_set_mask = do_atc_load ? atc_load_onehot : cam_match_vec;
			wire [ATC_ENTRIES-1:0] hist_or       = hist_q | hist_set_mask;
			wire [ATC_ENTRIES-1:0] hist_after_set = (&hist_or) ? hist_set_mask : hist_or;

			// Sequential state updates
			always @(posedge clk) begin
				if (ENABLE_PMMU && ce) begin
					if (reset) begin
						// MC68030UM Section 9.2.2: RESET clears TC.E, TT0.E, TT1.E
						tc_q[31]            <= 1'b0;
						tt0_q[15]           <= 1'b0;
						tt1_q[15]           <= 1'b0;
						cfg_err_q           <= 1'b0;
						tag_valid_q         <= '0;
						hist_q              <= '0;
						wb_pend_valid_q     <= 1'b0;
						walk_n_q            <= 3'd0;
						walk_b_q            <= 1'b0;
						walk_l_q            <= 1'b0;
						walk_s_q            <= 1'b0;
						walk_wp_q           <= 1'b0;
						walk_i_q            <= 1'b0;
						walk_m_q            <= 1'b0;
						walk_ci_q           <= 1'b0;
						walk_fld_done_q     <= 1'b0;
						walk_indirect_q     <= 1'b0;
						walk_done_q         <= 1'b0;
						walk_fault_q        <= 1'b0;
						walk_long_desc_q    <= 1'b0;
						walk_need_um_q      <= 1'b0;
					end else begin
						// Deferred MLAB write completes on this edge unless re-armed by ATC_LOAD
						wb_pend_valid_q <= 1'b0;
						cfg_err_q       <= 1'b0;

						// Consolidated ATC valid / history updates
						if (flush_all_op) begin
							tag_valid_q <= '0;
							hist_q      <= '0;
						end else if (do_pflush_sel) begin
							tag_valid_q <= tag_valid_q & ~cam_match_vec;
							hist_q      <= hist_q      & ~cam_match_vec;
						end else begin
							if (hist_set_en)
								hist_q <= hist_after_set;
							if (do_atc_load) begin
								tag_valid_q[atc_load_idx] <= 1'b1;
								wb_pend_valid_q           <= 1'b1;
								wb_pend_idx_q             <= atc_load_idx;
								wb_pend_data_q            <= {walk_cur_desc_pa_q[29:6],
								                              (walk_b_q | walk_i_q | walk_s_q | pmmu_walk_berr),
								                              walk_ci_q, walk_wp_q, walk_m_q};
							end
						end

						// Architectural register writes
						if (pmmu_op == PMMU_REG_WR) begin
							cfg_err_q <= cfg_err_comb;
							if (!cfg_err_comb) begin
								case (pmmu_reg_sel)
									3'd0: tc_q <= pmmu_din_lo & 32'h83FF_FFFF;
									3'd1: begin
										srp_hi_q <= pmmu_din_hi & 32'hFFFF_0003;
										srp_lo_q <= pmmu_din_lo & 32'hFFFF_FFF0;
									end
									3'd2: begin
										crp_hi_q <= pmmu_din_hi & 32'hFFFF_0003;
										crp_lo_q <= pmmu_din_lo & 32'hFFFF_FFF0;
									end
									3'd3: tt0_q   <= pmmu_din_lo & 32'hFFFF_8777;
									3'd4: tt1_q   <= pmmu_din_lo & 32'hFFFF_8777;
									3'd5: mmusr_q <= pmmu_din_lo[15:0] & 16'hEE47;
									default: ;
								endcase
							end
						end else if (pmmu_op == PMMU_PTEST0) begin
							mmusr_q <= pt0_mmusr;
						end else if (pmmu_op == PMMU_PTEST_FIN) begin
							mmusr_q            <= ptf_mmusr;
							walk_cur_desc_pa_q <= walk_last_desc_pa_q;
							walk_need_um_q     <= 1'b0;
						end

						// Table-walk state updates
						if (is_walk_init) begin
							walk_la_hi_q        <= init_la_hi;
							walk_fc_q           <= init_fc;
							walk_write_q        <= init_write;
							walk_is_ptest_q     <= init_ptest;
							walk_maxlvl_q       <= init_maxlvl;
							walk_n_q            <= 3'd0;
							walk_b_q            <= 1'b0;
							walk_l_q            <= 1'b0;
							walk_s_q            <= 1'b0;
							walk_wp_q           <= 1'b0;
							walk_i_q            <= 1'b0;
							walk_m_q            <= 1'b0;
							walk_ci_q           <= 1'b0;
							walk_indirect_q     <= 1'b0;
							walk_last_desc_pa_q <= 30'd0;
							walk_need_um_q      <= 1'b0;

							if (root_dt == 2'b00) begin
								walk_i_q         <= 1'b1;
								walk_done_q      <= 1'b1;
								walk_fault_q     <= 1'b1;
								walk_long_desc_q <= 1'b0;
							end else if (root_dt == 2'b01) begin
								// Early-termination root page descriptor (MC68030UM Section 9.7.1)
								walk_long_desc_q <= 1'b0;
								walk_done_q      <= 1'b1;
								if ((tc_tia != 4'd0) && lim_err) begin
									walk_l_q     <= 1'b1;
									walk_i_q     <= 1'b1;
									walk_fault_q <= 1'b1;
								end else begin
									walk_cur_desc_pa_q <= next_tbl_pa_w;
									walk_m_q           <= init_write && !init_ptest;
									walk_fault_q       <= 1'b0;
								end
							end else if (tc_fcl) begin
								// Function code lookup table first (no root limit check)
								walk_cur_desc_pa_q <= next_tbl_pa_w;
								walk_long_desc_q   <= (root_dt == 2'b11);
								walk_done_q        <= 1'b0;
								walk_fault_q       <= 1'b0;
								walk_fld_q         <= 2'd0;
								walk_bitpos_q      <= init_bitpos;
								walk_fld_done_q    <= (tc_tia == 4'd0);
							end else if (tc_tia == 4'd0) begin
								walk_i_q         <= 1'b1;
								walk_done_q      <= 1'b1;
								walk_fault_q     <= 1'b1;
								walk_long_desc_q <= 1'b0;
							end else if (lim_err) begin
								walk_l_q         <= 1'b1;
								walk_i_q         <= 1'b1;
								walk_done_q      <= 1'b1;
								walk_fault_q     <= 1'b1;
								walk_long_desc_q <= 1'b0;
							end else begin
								walk_cur_desc_pa_q <= next_tbl_pa_w;
								walk_long_desc_q   <= (root_dt == 2'b11);
								walk_done_q        <= 1'b0;
								walk_fault_q       <= 1'b0;
								walk_fld_q         <= 2'd1;
								walk_bitpos_q      <= ef_next_bitpos;
								walk_fld_done_q    <= (tc_tib == 4'd0);
							end
						end else if (pmmu_op == PMMU_WALK_STEP) begin
							walk_need_um_q <= 1'b0;
							if (pmmu_walk_berr) begin
								walk_b_q     <= 1'b1;
								walk_i_q     <= 1'b1;
								walk_done_q  <= 1'b1;
								walk_fault_q <= 1'b1;
							end else begin
								walk_n_q            <= n_next;
								walk_last_desc_pa_q <= walk_cur_desc_pa_q;

								if ((walk_indirect_q && (d_dt != 2'b01)) || (d_dt == 2'b00)) begin
									walk_i_q     <= 1'b1;
									walk_done_q  <= 1'b1;
									walk_fault_q <= 1'b1;
								end else if (d_is_ind) begin
									// Indirect descriptor: 30-bit pointer, no S/WP/U/M bits
									if (walk_is_ptest_q && (n_next == walk_maxlvl_q)) begin
										walk_done_q  <= 1'b1;
										walk_fault_q <= 1'b0;
									end else begin
										walk_indirect_q    <= 1'b1;
										walk_long_desc_q   <= (d_dt == 2'b11);
										walk_cur_desc_pa_q <= desc_addr[31:2];
										walk_done_q        <= 1'b0;
										walk_fault_q       <= 1'b0;
									end
								end else if (d_dt == 2'b01) begin : blk_page_desc
									// Page descriptor (leaf, early-termination, or indirect target)
									logic et_lim_err;
									et_lim_err = walk_long_desc_q && !walk_indirect_q && fld_avail && lim_err;

									walk_s_q           <= d_sv_next;
									walk_wp_q          <= d_wp_next;
									walk_ci_q          <= d_ci;
									walk_cur_desc_pa_q <= next_tbl_pa_w;
									walk_m_q           <= step_page_need_um ? (d_m | step_page_set_m) : d_m;
									walk_done_q  <= 1'b1;
									walk_fault_q <= et_lim_err || d_sv_next;

									if (et_lim_err) begin
										walk_l_q <= 1'b1;
										walk_i_q <= 1'b1;
									end
									if (step_page_need_um) begin
										walk_need_um_q <= 1'b1;
										walk_um_word_q <= step_um_word;
									end
								end else begin : blk_tbl_desc
									// Table descriptor (DT == 2'b10 short or 2'b11 long)
									logic tbl_lim_err;
									walk_s_q  <= d_sv_next;
									walk_wp_q <= d_wp_next;

									if (walk_is_ptest_q && (n_next == walk_maxlvl_q)) begin
										walk_done_q  <= 1'b1;
										walk_fault_q <= 1'b0;
									end else begin
										tbl_lim_err = walk_long_desc_q && lim_err;
										if (step_tbl_need_u) begin
											walk_need_um_q <= 1'b1;
											walk_um_word_q <= step_um_word;
										end
										if (tbl_lim_err) begin
											walk_l_q     <= 1'b1;
											walk_i_q     <= 1'b1;
											walk_done_q  <= 1'b1;
											walk_fault_q <= 1'b1;
										end else begin
											walk_cur_desc_pa_q <= next_tbl_pa_w;
											walk_long_desc_q   <= (d_dt == 2'b11);
											walk_bitpos_q      <= ef_next_bitpos;
											walk_fld_q         <= walk_fld_q + 2'd1;
											walk_fld_done_q    <= (walk_fld_q == 2'd3) || (next_fld_w == 4'd0);
											walk_done_q        <= 1'b0;
											walk_fault_q       <= 1'b0;
										end
									end
								end
							end
						end
					end
				end
			end

			// Reset-free ATC CAM tag payload writes (minimal 1-gate clock enable per entry)
			always @(posedge clk) begin
				if (ENABLE_PMMU && ce && !reset && do_atc_load) begin
					for (int k = 0; k < ATC_ENTRIES; k++) begin
						if (atc_load_onehot[k]) begin
							tag_fc_q[k]  <= walk_fc_q;
							tag_vpn_q[k] <= walk_la_hi_q & page_mask_24;
						end
					end
				end
			end

			// Power-up initial state (no inline procedural initializers)
			initial begin
				tc_q                = 32'd0;
				srp_hi_q            = 32'd0;
				srp_lo_q            = 32'd0;
				crp_hi_q            = 32'd0;
				crp_lo_q            = 32'd0;
				tt0_q               = 32'd0;
				tt1_q               = 32'd0;
				mmusr_q             = 16'd0;
				cfg_err_q           = 1'b0;
				tag_valid_q         = '0;
				hist_q              = '0;
				wb_pend_valid_q     = 1'b0;
				wb_pend_idx_q       = 5'd0;
				wb_pend_data_q      = 28'd0;
				walk_la_hi_q        = 24'd0;
				walk_fc_q           = 3'd0;
				walk_write_q        = 1'b0;
				walk_is_ptest_q     = 1'b0;
				walk_maxlvl_q       = 3'd0;
				walk_n_q            = 3'd0;
				walk_b_q            = 1'b0;
				walk_l_q            = 1'b0;
				walk_s_q            = 1'b0;
				walk_wp_q           = 1'b0;
				walk_i_q            = 1'b0;
				walk_m_q            = 1'b0;
				walk_ci_q           = 1'b0;
				walk_bitpos_q       = 5'd31;
				walk_fld_q          = 2'd0;
				walk_fld_done_q     = 1'b0;
				walk_indirect_q     = 1'b0;
				walk_cur_desc_pa_q  = 30'd0;
				walk_last_desc_pa_q = 30'd0;
				walk_um_word_q      = 32'd0;
				walk_done_q         = 1'b0;
				walk_fault_q        = 1'b0;
				walk_long_desc_q    = 1'b0;
				walk_need_um_q      = 1'b0;
				for (int i = 0; i < ATC_ENTRIES; i++) begin
					tag_fc_q[i]  = 3'd0;
					tag_vpn_q[i] = 24'd0;
				end
				for (int j = 0; j < 32; j++) begin
					atc_payload[j] = 28'd0;
				end
			end

			// Outputs
			always_comb begin
				if (!ENABLE_PMMU) begin
					pmmu_dout_lo        = 32'd0;
					pmmu_dout_hi        = 32'd0;
					pmmu_cfg_err        = 1'b0;
					pmmu_walk_done      = 1'b0;
					pmmu_walk_fault     = 1'b0;
					pmmu_walk_long_desc = 1'b0;
					pmmu_walk_need_um   = 1'b0;
					pmmu_tc_enable      = 1'b0;
				end else begin
					if (pmmu_op == PMMU_REG_RD) begin
						pmmu_dout_lo = reg_rd_lo;
						pmmu_dout_hi = reg_rd_hi;
					end else begin
						pmmu_dout_lo = {walk_cur_desc_pa_q, 2'b00};
						pmmu_dout_hi = walk_um_word_q;
					end
					pmmu_cfg_err        = (pmmu_op == PMMU_REG_WR) ? cfg_err_comb : cfg_err_q;
					pmmu_walk_done      = walk_done_q;
					pmmu_walk_fault     = walk_fault_q;
					pmmu_walk_long_desc = walk_long_desc_q;
					pmmu_walk_need_um   = walk_need_um_q;
					pmmu_tc_enable      = tc_e;
				end
			end

			wire _unused_ok = &{1'b0, tc_q[30:26], srp_hi_q[15:2], srp_lo_q[3:0],
				crp_hi_q[15:2], crp_lo_q[3:0], tt0_q[14:11], tt0_q[7], tt0_q[3],
				tt1_q[14:11], tt1_q[7], tt1_q[3], desc_ctrl[15:9], desc_ctrl[7], desc_ctrl[5],
				desc_addr[1:0], root_hi[15:2], root_lo[3:0]};

endmodule
