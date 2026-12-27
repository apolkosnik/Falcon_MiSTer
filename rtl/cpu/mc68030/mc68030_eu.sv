// Motorola MC68030 Shared Execution Unit (EU):
//   - 32-bit Integer ALU, BCD (ABCD/SBCD/NBCD), PACK/UNPK, CHK/CHK2/CMP2
//   - Single shared 32/64-bit Barrel Shifter, Bitfield (BF*), and PMMU TIx extractor
//   - Iterative Radix-4 Booth Multiplier (28/44 BCLK) & Non-Restoring 64/32 Divider (0 DSPs)
// Reference: M68000PM/AD Sections 3-6 and MC68030UM/AD Section 11.

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE BALANCED" *)
module mc68030_eu
	import mc68030_pkg::*;
(
	input  wire               clk,
	input  wire               ce,
	input  wire               reset,

	// Operation control
	input  eu_op_t            eu_op,
	input  op_size_t          op_size,
	input  cc_mode_t          cc_mode,

	// Datapath operands
	input  wire        [31:0] op_a,
	input  wire        [31:0] op_b,
	input  wire        [31:0] op_hi,
	input  wire         [5:0] shift_cnt_in,
	input  wire         [4:0] bf_offset,
	input  wire         [4:0] bf_width,
	input  wire               muldiv_signed,
	input  wire               muldiv_64,
	input  wire               movem_predec_dir,

	// Condition codes in & M68000 cc condition evaluator
	input  wire         [4:0] ccr_in,       // {X, N, Z, V, C}
	input  wire         [3:0] ir_cc_cond,   // IR[11:8] condition code

	// Results & status flags
	output logic       [31:0] res_lo,
	output logic       [31:0] res_hi,
	output logic        [4:0] ccr_out,
	output logic        [3:0] movem_reg_idx,
	output logic              movem_mask_nz,
	output logic              eu_busy,
	output logic              eu_div_zero,
	output logic              eu_div_ovf,
	output logic              eu_chk_trap,
	output logic              ir_cc_true,
	output logic        [3:0] raw_nzvc_out,
	output wire         [7:0] div_quot8_out,
	output wire               div_u16_ovf_out
);

	// -------------------------------------------------------------------------
	// Size helpers & operand conditioning
	// -------------------------------------------------------------------------
	op_size_t eff_sz;
	logic [31:0] szmask, a_m, b_m, a_sx, b_sx;
	logic  [5:0] nbits;

	function automatic logic msb_of(input logic b31, input logic b15, input logic b7, input op_size_t sz);
		case (sz)
			SZ_BYTE: return b7;
			SZ_WORD: return b15;
			default: return b31;
		endcase
	endfunction

	function automatic logic zero_of(input logic [31:0] v, input op_size_t sz);
		case (sz)
			SZ_BYTE: return (v[7:0]  == 8'd0);
			SZ_WORD: return (v[15:0] == 16'd0);
			default: return (v       == 32'd0);
		endcase
	endfunction

	function automatic logic [31:0] rev32(input logic [31:0] v);
		logic [31:0] r;
		for (int i = 0; i < 32; i++) r[i] = v[31 - i];
		return r;
	endfunction

	always_comb begin
		eff_sz = (op_size == SZ_DEC) ? SZ_LONG : op_size;
		case (eff_sz)
			SZ_BYTE: begin
				szmask = 32'h0000_00FF;
				nbits  = 6'd8;
				a_sx   = {{24{op_a[7]}}, op_a[7:0]};
				b_sx   = {{24{op_b[7]}}, op_b[7:0]};
			end
			SZ_WORD: begin
				szmask = 32'h0000_FFFF;
				nbits  = 6'd16;
				a_sx   = {{16{op_a[15]}}, op_a[15:0]};
				b_sx   = {{16{op_b[15]}}, op_b[15:0]};
			end
			default: begin
				szmask = 32'hFFFF_FFFF;
				nbits  = 6'd32;
				a_sx   = op_a;
				b_sx   = op_b;
			end
		endcase
		a_m = op_a & szmask;
		b_m = op_b & szmask;
	end

	// -------------------------------------------------------------------------
	// M68000 condition code evaluator (IR[11:8])
	// -------------------------------------------------------------------------
	wire ccr_x = ccr_in[4];
	wire ccr_n = ccr_in[3];
	wire ccr_z = ccr_in[2];
	wire ccr_v = ccr_in[1];
	wire ccr_c = ccr_in[0];

	always_comb begin
		case (ir_cc_cond)
			4'h0: ir_cc_true = 1'b1;                         // T
			4'h1: ir_cc_true = 1'b0;                         // F
			4'h2: ir_cc_true = (~ccr_c) & (~ccr_z);          // HI
			4'h3: ir_cc_true = ccr_c | ccr_z;                // LS
			4'h4: ir_cc_true = ~ccr_c;                       // CC / HS
			4'h5: ir_cc_true = ccr_c;                        // CS / LO
			4'h6: ir_cc_true = ~ccr_z;                       // NE
			4'h7: ir_cc_true = ccr_z;                        // EQ
			4'h8: ir_cc_true = ~ccr_v;                       // VC
			4'h9: ir_cc_true = ccr_v;                        // VS
			4'hA: ir_cc_true = ~ccr_n;                       // PL
			4'hB: ir_cc_true = ccr_n;                        // MI
			4'hC: ir_cc_true = ~(ccr_n ^ ccr_v);             // GE
			4'hD: ir_cc_true = ccr_n ^ ccr_v;                // LT
			4'hE: ir_cc_true = (~ccr_z) & (~(ccr_n ^ ccr_v));// GT
			4'hF: ir_cc_true = ccr_z | (ccr_n ^ ccr_v);      // LE
		endcase
	end

	// -------------------------------------------------------------------------
	// MOVEM mask priority helper (balanced 16-bit trailing-zero tree)
	// -------------------------------------------------------------------------
	logic [3:0] movem_lsb_idx;

	always_comb begin
		logic [6:0] m7;
		logic [2:0] m3;
		logic       lo8_nz, lo4_nz, lo2_nz, m2_0;

		movem_mask_nz = (op_a[15:0] != 16'd0);
		lo8_nz = |op_a[7:0];
		m7     = lo8_nz ? op_a[6:0] : op_a[14:8];
		lo4_nz = |m7[3:0];
		m3     = lo4_nz ? m7[2:0] : m7[6:4];
		lo2_nz = |m3[1:0];
		m2_0   = lo2_nz ? m3[0] : m3[2];

		movem_lsb_idx = {~lo8_nz, ~lo4_nz, ~lo2_nz, ~m2_0};
		movem_reg_idx = movem_predec_dir ? (4'd15 - movem_lsb_idx) : movem_lsb_idx;
	end

	// -------------------------------------------------------------------------
	// Compact 6-bit LUT tables for ROXL/ROXR shift count mod 9 / 17 / 33
	// -------------------------------------------------------------------------
	function automatic logic [3:0] mod9_6b(input logic [5:0] x);
		case (x)
			6'd0,  6'd9,  6'd18, 6'd27, 6'd36, 6'd45, 6'd54, 6'd63: return 4'd0;
			6'd1,  6'd10, 6'd19, 6'd28, 6'd37, 6'd46, 6'd55:        return 4'd1;
			6'd2,  6'd11, 6'd20, 6'd29, 6'd38, 6'd47, 6'd56:        return 4'd2;
			6'd3,  6'd12, 6'd21, 6'd30, 6'd39, 6'd48, 6'd57:        return 4'd3;
			6'd4,  6'd13, 6'd22, 6'd31, 6'd40, 6'd49, 6'd58:        return 4'd4;
			6'd5,  6'd14, 6'd23, 6'd32, 6'd41, 6'd50, 6'd59:        return 4'd5;
			6'd6,  6'd15, 6'd24, 6'd33, 6'd42, 6'd51, 6'd60:        return 4'd6;
			6'd7,  6'd16, 6'd25, 6'd34, 6'd43, 6'd52, 6'd61:        return 4'd7;
			default:                                                return 4'd8;
		endcase
	endfunction

	function automatic logic [4:0] mod17_6b(input logic [5:0] x);
		case (x)
			6'd0,  6'd17, 6'd34, 6'd51: return 5'd0;
			6'd1,  6'd18, 6'd35, 6'd52: return 5'd1;
			6'd2,  6'd19, 6'd36, 6'd53: return 5'd2;
			6'd3,  6'd20, 6'd37, 6'd54: return 5'd3;
			6'd4,  6'd21, 6'd38, 6'd55: return 5'd4;
			6'd5,  6'd22, 6'd39, 6'd56: return 5'd5;
			6'd6,  6'd23, 6'd40, 6'd57: return 5'd6;
			6'd7,  6'd24, 6'd41, 6'd58: return 5'd7;
			6'd8,  6'd25, 6'd42, 6'd59: return 5'd8;
			6'd9,  6'd26, 6'd43, 6'd60: return 5'd9;
			6'd10, 6'd27, 6'd44, 6'd61: return 5'd10;
			6'd11, 6'd28, 6'd45, 6'd62: return 5'd11;
			6'd12, 6'd29, 6'd46, 6'd63: return 5'd12;
			6'd13, 6'd30, 6'd47:        return 5'd13;
			6'd14, 6'd31, 6'd48:        return 5'd14;
			6'd15, 6'd32, 6'd49:        return 5'd15;
			default:                    return 5'd16;
		endcase
	endfunction

	function automatic logic [5:0] mod33_6b(input logic [5:0] x);
		return (x >= 6'd33) ? (x - 6'd33) : x;
	endfunction

	function automatic logic [4:0] roxl_amt_6b(input logic [5:0] x, input op_size_t sz);
		logic [3:0] m9;
		logic [4:0] m17;
		begin
			if (sz == SZ_BYTE) begin
				m9 = mod9_6b(x);
				return (m9 == 4'd0) ? 5'd0 : {1'b0, 4'd9 - m9};
			end else if (sz == SZ_WORD) begin
				m17 = mod17_6b(x);
				return (m17 == 5'd0) ? 5'd0 : (5'd17 - m17);
			end else begin
				return ((x == 6'd0) || (x == 6'd33)) ? 5'd0 :
				       ((x < 6'd33) ? 5'(6'd33 - x) : 5'(7'd66 - {1'b0, x}));
			end
		end
	endfunction

	// -------------------------------------------------------------------------
	// Single Shared 3-Stage 4:1 Pruned Right Barrel Shifter (64->33b) + BF* + SWAP
	// ASL/LSL bit-reverse onto the unified right-shift path, sharing low_mask for
	// ASL overflow detection while keeping rotate/BF input fan-in minimal.
	// -------------------------------------------------------------------------
	logic  [5:0] sh_cnt, cnt_mod, cnt_x, bf_w, bf_end, mask_n;
	logic  [4:0] bit_idx, rol_neg5;
	logic  [1:0] sh_hi_sel, sh_lo_sel;
	logic [31:0] sh_rev_a, sh_lin_src, sh_lo_bf, sh_lo_rot, sh_hi, sh_lo;
	logic [63:0] sh_in;
	logic  [4:0] sh_amt5;
	logic [47:0] sh_st1;
	logic [35:0] sh_st2;
	logic [32:0] sh_out;
	logic        sh_a_msb, sh_signfill, sh_bf_gt32;
	logic        is_bf_ext, is_bf_op, is_shift_left, is_roxl_roxr;
	logic [31:0] sh_bf_res, sh_res, sh_lin_res, low_mask, bf_raw, bf_n_src;
	logic [31:0] bf_ge_off, bf_lt_end5, bf_wmask_lo, bf_lo_mask;
	logic [31:0] bit_mask;
	logic  [7:0] bf_res_hi_byte;
	logic  [5:0] bf_lz;
	logic        sh_x, sh_v, sh_c, bf_n, bf_z, bf_is_reg, bit_tested;
	logic [31:0] asl_src_al, asl_diff;

	always_comb begin
		sh_cnt        = shift_cnt_in;
		rol_neg5      = 5'd0 - sh_cnt[4:0];
		bf_w          = (bf_width == 5'd0) ? 6'd32 : {1'b0, bf_width};
		bf_end        = {1'b0, bf_offset} + bf_w;
		bf_is_reg     = (eff_sz == SZ_LONG) && (eu_op != EU_PMMU_FIELD);
		sh_bf_gt32    = (bf_end > 6'd32);
		is_bf_ext     = (eu_op == EU_BFEXTU) || (eu_op == EU_BFEXTS) || (eu_op == EU_PMMU_FIELD);
		is_bf_op      = (eu_op >= EU_BFTST) && (eu_op <= EU_PMMU_FIELD);
		is_shift_left = (eu_op == EU_ASL) || (eu_op == EU_LSL);
		is_roxl_roxr  = (eu_op == EU_ROXL) || (eu_op == EU_ROXR);

		sh_a_msb      = msb_of(a_m[31], a_m[15], a_m[7], eff_sz);
		sh_signfill   = (eu_op == EU_ASR) && sh_a_msb;
		sh_rev_a      = rev32(a_m);
		sh_lin_src    = is_shift_left ? sh_rev_a : (sh_signfill ? (a_m | ~szmask) : a_m);

		case (eff_sz)
			SZ_BYTE: begin
				cnt_mod = {3'd0, sh_cnt[2:0]};
				cnt_x   = {2'd0, mod9_6b(sh_cnt)};
			end
			SZ_WORD: begin
				cnt_mod = {2'd0, sh_cnt[3:0]};
				cnt_x   = {1'd0, mod17_6b(sh_cnt)};
			end
			default: begin
				cnt_mod = {1'd0, sh_cnt[4:0]};
				cnt_x   = mod33_6b(sh_cnt);
			end
		endcase

		sh_hi_sel = 2'd0;
		sh_lo_sel = 2'd0;
		sh_amt5   = 5'd0;

		case (eu_op)
			EU_SWAP: begin
				sh_hi_sel = 2'd0;
				sh_lo_sel = 2'd0;
				sh_amt5   = 5'd16;
			end
			EU_ASL, EU_LSL, EU_ASR, EU_LSR: begin
				sh_hi_sel = 2'd1;
				sh_lo_sel = 2'd1;
				sh_amt5   = sh_cnt[4:0];
			end
			EU_ROL, EU_ROR: begin
				sh_hi_sel = 2'd0;
				sh_lo_sel = (eff_sz == SZ_LONG) ? 2'd0 : 2'd2;
				sh_amt5   = (eu_op == EU_ROR) ? cnt_mod[4:0] :
				            ((eff_sz == SZ_BYTE) ? {2'b00, rol_neg5[2:0]} :
				             (eff_sz == SZ_WORD) ? {1'b0,  rol_neg5[3:0]} : rol_neg5);
			end
			EU_ROXL, EU_ROXR: begin
				sh_hi_sel = 2'd2;
				sh_lo_sel = (eff_sz == SZ_LONG) ? 2'd0 : 2'd2;
				sh_amt5   = (eu_op == EU_ROXR) ? cnt_x[4:0] : roxl_amt_6b(sh_cnt, eff_sz);
			end
			EU_BFINS: begin
				sh_hi_sel = 2'd3;
				sh_lo_sel = 2'd3;
				sh_amt5   = bf_end[4:0];
			end
			default: begin
				sh_hi_sel = 2'd0;
				sh_lo_sel = 2'd0;
				sh_amt5   = 5'd0 - bf_end[4:0];
			end
		endcase

		case (sh_hi_sel)
			2'd1:    sh_hi = {{31{sh_signfill}}, sh_lin_src[31]};
			2'd2:    sh_hi = {a_m[30:0], (eff_sz == SZ_WORD) ? a_m[15] : ccr_x};
			2'd3:    sh_hi = op_b;
			default: sh_hi = op_a;
		endcase

		sh_lo_bf = {((is_bf_op && !bf_is_reg && sh_bf_gt32) ?
		             ((eu_op == EU_PMMU_FIELD) ? 8'd0 : op_hi[31:24]) : op_a[31:24]),
		            op_a[23:0]};

		sh_lo_rot[31:17] = is_roxl_roxr ? op_a[14:0] : op_a[15:1];
		sh_lo_rot[16]    = (eff_sz == SZ_BYTE) ? op_a[7] : (is_roxl_roxr ? ccr_x : op_a[0]);
		sh_lo_rot[15:8]  = (eff_sz == SZ_BYTE) ? (is_roxl_roxr ? {op_a[6:0], ccr_x} : op_a[7:0]) : op_a[15:8];
		sh_lo_rot[7:0]   = op_a[7:0];

		case (sh_lo_sel)
			2'd1:    sh_lo = {sh_lin_src[30:0], 1'b0};
			2'd2:    sh_lo = sh_lo_rot;
			2'd3:    sh_lo = op_b;
			default: sh_lo = sh_lo_bf;
		endcase

		sh_in = {sh_hi, sh_lo};

		// Pruned 3-stage radix-2/4/4 right barrel shifter (64->48->36->33 bits)
		sh_st1 = sh_amt5[4] ? sh_in[63:16] : sh_in[47:0];
		case (sh_amt5[3:2])
			2'd0: sh_st2 = sh_st1[35:0];
			2'd1: sh_st2 = sh_st1[39:4];
			2'd2: sh_st2 = sh_st1[43:8];
			2'd3: sh_st2 = sh_st1[47:12];
		endcase
		case (sh_amt5[1:0])
			2'd0: sh_out = sh_st2[32:0];
			2'd1: sh_out = sh_st2[33:1];
			2'd2: sh_out = sh_st2[34:2];
			2'd3: sh_out = sh_st2[35:3];
		endcase

		mask_n = (eu_op == EU_ASL) ? (sh_cnt + 6'd1) : bf_w;
		for (int i = 0; i < 32; i++) begin
			low_mask[i] = (6'(i) < mask_n);
		end

		asl_src_al = (eff_sz == SZ_BYTE) ? {24'd0, sh_rev_a[31:24]} :
		             (eff_sz == SZ_WORD) ? {16'd0, sh_rev_a[31:16]} : sh_rev_a;
		asl_diff   = (asl_src_al ^ {32{sh_a_msb}}) & low_mask;
		sh_lin_res = (sh_cnt >= 6'd32) ? {32{sh_signfill}} : sh_out[32:1];

		sh_res = (eu_op == EU_SWAP) ? sh_out[31:0] : (sh_out[31:0] & szmask);
		sh_x   = ccr_x;
		sh_v   = 1'b0;
		sh_c   = 1'b0;

		case (eu_op)
			EU_ASL, EU_LSL, EU_ASR, EU_LSR: begin
				sh_res = (is_shift_left ? rev32(sh_lin_res) : sh_lin_res) & szmask;
				if (is_shift_left) begin
					if (sh_cnt > nbits)
						sh_c = 1'b0;
					else if (sh_cnt == 6'd32)
						sh_c = sh_rev_a[31];
					else
						sh_c = (eff_sz == SZ_BYTE) ? sh_out[24] :
						       (eff_sz == SZ_WORD) ? sh_out[16] : sh_out[0];
				end else begin
					sh_c = (sh_cnt >= 6'd32) ? ((sh_cnt == 6'd32) ? sh_lin_src[31] : sh_signfill) : sh_out[0];
				end
				sh_x   = (sh_cnt == 6'd0) ? ccr_x : sh_c;
				if (eu_op == EU_ASL) begin
					if (sh_cnt == 6'd0)
						sh_v = 1'b0;
					else if (sh_cnt >= nbits)
						sh_v = (a_m != 32'd0);
					else
						sh_v = (asl_diff != 32'd0);
				end
			end
			EU_ROL: begin
				sh_c = (sh_cnt == 6'd0) ? 1'b0 : sh_res[0];
			end
			EU_ROR: begin
				sh_c = (sh_cnt == 6'd0) ? 1'b0 : msb_of(sh_res[31], sh_res[15], sh_res[7], eff_sz);
			end
			EU_ROXL, EU_ROXR: begin
				if ((eff_sz == SZ_LONG) &&
				    ((eu_op == EU_ROXR && cnt_x == 6'd32) || (eu_op == EU_ROXL && cnt_x == 6'd1))) begin
					sh_res = {a_m[30:0], ccr_x};
					sh_x   = a_m[31];
				end else begin
					sh_x   = (eff_sz == SZ_BYTE) ? sh_out[8] :
					         (eff_sz == SZ_WORD) ? sh_out[16] : sh_out[32];
				end
				sh_c = sh_x;
			end
			default: ;
		endcase

		// Factored 5-input bitfield masks (pure 5-input LUTs per bit)
		for (int i = 0; i < 32; i++) begin
			bf_ge_off[31 - i]   = (5'(i) >= bf_offset);
			bf_lt_end5[31 - i]  = (5'(i) < bf_end[4:0]);
			bf_wmask_lo[31 - i] = bf_end[5] && bf_lt_end5[31 - i];
			bf_lo_mask[31 - i]  = (bf_ge_off[31 - i] && (bf_end[5] || bf_lt_end5[31 - i])) ||
			                      (bf_is_reg && bf_wmask_lo[31 - i]);
		end

		if (is_bf_op && (eu_op != EU_BFINS)) begin
			bit_idx = ~bf_offset;
		end else if (eu_op == EU_MASK_CLR_BIT) begin
			bit_idx = {1'b0, movem_lsb_idx};
		end else if (eu_op == EU_TAS) begin
			bit_idx = 5'd7;
		end else begin
			case (eff_sz)
				SZ_BYTE: bit_idx = {2'b00, op_b[2:0]};
				SZ_WORD: bit_idx = {1'b0,  op_b[3:0]};
				default: bit_idx = op_b[4:0];
			endcase
		end
		bit_mask = 32'd1 << bit_idx;

		// Read BF* N-flag directly from unshifted op_a[~bf_offset] (or op_b[bf_width-1] on BFINS),
		// sharing the single op_a[bit_idx] mux while completely bypassing the 64-bit barrel shifter.
		bf_n_src   = (eu_op == EU_BFINS) ? op_b : sh_out[31:0];
		bf_raw     = bf_n_src & low_mask;
		bit_tested = op_a[bit_idx];
		bf_n       = (eu_op == EU_BFINS) ? op_b[bf_width - 5'd1] : bit_tested;
		bf_z       = (bf_raw == 32'd0);

		// Balanced 32-bit CLZ tree on extracted bitfield op_a (2-step EU_BFEXTU -> EU_BFFFO)
		begin
			logic [14:0] f15;
			logic  [6:0] f7;
			logic  [2:0] f3;
			logic        hi16, hi8, hi4, hi2, f2_1;
			logic  [4:0] clz5;

			hi16  = |op_a[31:16];
			f15   = hi16 ? op_a[31:17] : op_a[15:1];
			hi8   = |f15[14:7];
			f7    = hi8  ? f15[14:8] : f15[6:0];
			hi4   = |f7[6:3];
			f3    = hi4  ? f7[6:4]   : f7[2:0];
			hi2   = |f3[2:1];
			f2_1  = hi2  ? f3[2]     : f3[0];
			clz5  = {~hi16, ~hi8, ~hi4, ~hi2, ~f2_1};
			bf_lz = (op_a == 32'd0) ? bf_w : (bf_w + {1'b0, clz5} - 6'd32);
		end

		if (is_bf_ext) begin
			if (eu_op == EU_PMMU_FIELD && (bf_width == 5'd0))
				sh_bf_res = 32'd0;
			else if (eu_op == EU_BFEXTS && bf_n)
				sh_bf_res = bf_raw | ~low_mask;
			else
				sh_bf_res = bf_raw;
		end else if (eu_op == EU_BFFFO) begin
			sh_bf_res = {26'd0, bf_lz};
		end else begin
			sh_bf_res = sh_res;
		end

		case (eu_op)
			EU_BFCHG: bf_res_hi_byte = bf_is_reg ? 8'd0 : (op_hi[31:24] ^ bf_wmask_lo[31:24]);
			EU_BFCLR: bf_res_hi_byte = bf_is_reg ? 8'd0 : (op_hi[31:24] & ~bf_wmask_lo[31:24]);
			EU_BFSET: bf_res_hi_byte = bf_is_reg ? 8'd0 : (op_hi[31:24] | bf_wmask_lo[31:24]);
			EU_BFINS: bf_res_hi_byte = bf_is_reg ? 8'd0 :
				((op_hi[31:24] & ~bf_wmask_lo[31:24]) | (sh_out[31:24] & bf_wmask_lo[31:24]));
			default:  bf_res_hi_byte = op_hi[31:24];
		endcase
	end

	// -------------------------------------------------------------------------
	// Shared 33-bit Primary Adder / Subtractor (compact operand selects)
	// -------------------------------------------------------------------------
	op_size_t    add_sz;
	logic  [2:0] add_lhs_sel;
	logic  [1:0] add_rhs_sel;
	logic [31:0] add_szmask, add_lhs, add_rhs, add_rhs_eff, add_res;
	logic [32:0] add_sum33;
	logic        add_is_sub, add_cin, add_cin_eff;
	logic        add_raw_c, add_c, add_v, add_z, add_lhs_msb, add_rhs_msb, add_res_msb;

	always_comb begin
		add_sz      = eff_sz;
		add_lhs_sel = 3'd0;
		add_rhs_sel = 2'd0;
		add_is_sub  = 1'b0;
		add_cin     = 1'b0;

		case (eu_op)
			EU_ADD:                 begin add_lhs_sel = 3'd0; add_rhs_sel = 2'd0; add_is_sub = 1'b0; add_cin = 1'b0;  end
			EU_ADDX:                begin add_lhs_sel = 3'd0; add_rhs_sel = 2'd0; add_is_sub = 1'b0; add_cin = ccr_x; end
			EU_SUB, EU_CMP:         begin add_lhs_sel = 3'd0; add_rhs_sel = 2'd0; add_is_sub = 1'b1; add_cin = 1'b0;  end
			EU_SUB_REV, EU_CHK:     begin add_lhs_sel = 3'd1; add_rhs_sel = 2'd1; add_is_sub = 1'b1; add_cin = 1'b0;  end
			EU_SUBX:                begin add_lhs_sel = 3'd0; add_rhs_sel = 2'd0; add_is_sub = 1'b1; add_cin = ccr_x; end
			EU_NEG:                 begin add_lhs_sel = 3'd2; add_rhs_sel = 2'd1; add_is_sub = 1'b1; add_cin = 1'b0;  end
			EU_NEGX:                begin add_lhs_sel = 3'd2; add_rhs_sel = 2'd1; add_is_sub = 1'b1; add_cin = ccr_x; end
			EU_CHK2_LO, EU_CHK2_HI: begin add_sz = SZ_LONG; add_lhs_sel = 3'd3; add_rhs_sel = 2'd2; add_is_sub = 1'b1; end
			EU_PACK:                begin add_sz = SZ_LONG; add_lhs_sel = 3'd0; add_rhs_sel = 2'd3; end
			EU_UNPK:                begin add_sz = SZ_LONG; add_lhs_sel = 3'd4; add_rhs_sel = 2'd3; end
			default: ;
		endcase

		case (add_sz)
			SZ_BYTE: add_szmask = 32'h0000_00FF;
			SZ_WORD: add_szmask = 32'h0000_FFFF;
			default: add_szmask = 32'hFFFF_FFFF;
		endcase

		case (add_lhs_sel)
			3'd1:    add_lhs = b_m;
			3'd2:    add_lhs = 32'd0;
			3'd3:    add_lhs = b_sx;
			3'd4:    add_lhs = {20'd0, op_a[7:4], 4'd0, op_a[3:0]};
			default: add_lhs = (add_sz == SZ_LONG) ? op_a : a_m;
		endcase

		case (add_rhs_sel)
			2'd1:    add_rhs = a_m;
			2'd2:    add_rhs = a_sx;
			2'd3:    add_rhs = op_b;
			default: add_rhs = b_m;
		endcase

		add_rhs_eff = add_is_sub ? (~add_rhs & add_szmask) : add_rhs;
		add_cin_eff = add_is_sub ? (~add_cin) : add_cin;
		add_sum33   = {1'b0, add_lhs} + {1'b0, add_rhs_eff} + {32'd0, add_cin_eff};
		add_res     = add_sum33[31:0] & add_szmask;

		add_raw_c   = (add_sz == SZ_BYTE) ? add_sum33[8]  :
		              (add_sz == SZ_WORD) ? add_sum33[16] : add_sum33[32];
		add_c       = add_is_sub ? (~add_raw_c) : add_raw_c;
		add_lhs_msb = msb_of(add_lhs[31], add_lhs[15], add_lhs[7], add_sz);
		add_rhs_msb = msb_of(add_rhs[31], add_rhs[15], add_rhs[7], add_sz);
		add_res_msb = msb_of(add_res[31], add_res[15], add_res[7], add_sz);
		add_v       = add_is_sub ? ((add_lhs_msb != add_rhs_msb) && (add_res_msb != add_lhs_msb)) :
		                           ((add_lhs_msb == add_rhs_msb) && (add_res_msb != add_lhs_msb));
		add_z       = zero_of(add_res, add_sz);
	end

	// -------------------------------------------------------------------------
	// Compact 32-bit Bitwise Logic / Single-Bit / TAS / BF-Modify / MOVEM-Clear
	// -------------------------------------------------------------------------
	logic        bw_en_lo, bw_en_b1, bw_en_hi;
	logic  [1:0] bw_m_sel;
	logic  [2:0] bw_op; // 0=PASS_A, 1=AND, 2=ANDN, 3=OR, 4=XOR, 5=BFINS
	logic [31:0] bw_a, bw_m, logic_res;

	always_comb begin
		bw_en_lo = 1'b1;
		bw_en_b1 = (eff_sz != SZ_BYTE);
		bw_en_hi = (eff_sz == SZ_LONG);
		bw_m_sel = 2'd0;
		bw_op    = 3'd0;

		case (eu_op)
			EU_PASS_A, EU_CMP, EU_TST, EU_CHK, EU_CHK2_LO, EU_CHK2_HI, EU_BFTST: begin
				bw_en_b1 = 1'b1; bw_en_hi = 1'b1; bw_op = 3'd0;
			end
			EU_PASS_B:       begin bw_en_lo = 1'b0; bw_en_b1 = 1'b0; bw_en_hi = 1'b0; bw_m_sel = 2'd3; bw_op = 3'd3; end
			EU_CLR:          begin bw_en_lo = 1'b0; bw_en_b1 = 1'b0; bw_en_hi = 1'b0; bw_op = 3'd0; end
			EU_AND:          begin bw_m_sel = 2'd0; bw_op = 3'd1; end
			EU_OR:           begin bw_m_sel = 2'd0; bw_op = 3'd3; end
			EU_EOR:          begin bw_m_sel = 2'd0; bw_op = 3'd4; end
			EU_NOT:          begin bw_m_sel = 2'd3; bw_op = 3'd4; end
			EU_BTST:         begin bw_op = 3'd0; end
			EU_BSET:         begin bw_m_sel = 2'd1; bw_op = 3'd3; end
			EU_TAS:          begin bw_en_b1 = 1'b0; bw_en_hi = 1'b0; bw_m_sel = 2'd1; bw_op = 3'd3; end
			EU_BCLR:         begin bw_m_sel = 2'd1; bw_op = 3'd2; end
			EU_BCHG:         begin bw_m_sel = 2'd1; bw_op = 3'd4; end
			EU_MASK_CLR_BIT: begin bw_en_b1 = 1'b1; bw_en_hi = 1'b0; bw_m_sel = 2'd1; bw_op = 3'd2; end
			EU_BFCHG:        begin bw_en_b1 = 1'b1; bw_en_hi = 1'b1; bw_m_sel = 2'd2; bw_op = 3'd4; end
			EU_BFCLR:        begin bw_en_b1 = 1'b1; bw_en_hi = 1'b1; bw_m_sel = 2'd2; bw_op = 3'd2; end
			EU_BFSET:        begin bw_en_b1 = 1'b1; bw_en_hi = 1'b1; bw_m_sel = 2'd2; bw_op = 3'd3; end
			EU_BFINS:        begin bw_en_b1 = 1'b1; bw_en_hi = 1'b1; bw_m_sel = 2'd2; bw_op = 3'd5; end
			default:         begin bw_en_b1 = 1'b1; bw_en_hi = 1'b1; bw_op = 3'd0; end
		endcase

		bw_a = {op_a[31:16] & {16{bw_en_hi}}, op_a[15:8] & {8{bw_en_b1}}, op_a[7:0] & {8{bw_en_lo}}};

		case (bw_m_sel)
			2'd1:    bw_m = bit_mask;
			2'd2:    bw_m = bf_lo_mask;
			2'd3:    bw_m = (eu_op == EU_PASS_B) ? op_b : szmask;
			default: bw_m = b_m;
		endcase

		case (bw_op)
			3'd1:    logic_res = bw_a & bw_m;
			3'd2:    logic_res = bw_a & ~bw_m;
			3'd3:    logic_res = bw_a | bw_m;
			3'd4:    logic_res = bw_a ^ bw_m;
			3'd5:    logic_res = (bw_a & ~bw_m) | (sh_out[31:0] & bw_m);
			default: logic_res = bw_a;
		endcase
	end

	// -------------------------------------------------------------------------
	// Shared BCD Unit (ABCD / SBCD / NBCD) - MC68020/MC68030 silicon semantics
	// Shares single 5b nibble add/sub, single 10b byte add/sub, and 4b hi adjust.
	// -------------------------------------------------------------------------
	logic        bcd_is_sub, bcd_lo_adj, bcd_hi_adj, abcd_c, bcd_c;
	logic  [7:0] bcd_lhs, bcd_rhs, bcd_byte;
	logic  [4:0] bcd_lo5;
	logic  [9:0] bcd_raw10, bcd_cor10;
	logic  [3:0] bcd_hi_fin;

	always_comb begin
		bcd_is_sub = (eu_op != EU_ABCD);
		bcd_lhs    = (eu_op == EU_NBCD) ? 8'd0      : op_a[7:0];
		bcd_rhs    = (eu_op == EU_NBCD) ? op_a[7:0] : op_b[7:0];

		bcd_lo5    = {1'b0, bcd_lhs[3:0]} +
		             {1'b0, (bcd_is_sub ? (~bcd_rhs[3:0]) : bcd_rhs[3:0])} +
		             {4'd0, (bcd_is_sub ? (~ccr_x) : ccr_x)};
		bcd_lo_adj = bcd_is_sub ? (~bcd_lo5[4]) : (bcd_lo5 > 5'd9);

		bcd_raw10  = {2'd0, bcd_lhs} +
		             (bcd_is_sub ? (~{2'd0, bcd_rhs}) : {2'd0, bcd_rhs}) +
		             {9'd0, (bcd_is_sub ? (~ccr_x) : ccr_x)};
		bcd_cor10  = bcd_raw10 + (bcd_lo_adj ? (bcd_is_sub ? 10'h3FA : 10'd6) : 10'd0);

		abcd_c     = (bcd_cor10[9:4] > 6'd9);
		bcd_hi_adj = bcd_is_sub ? bcd_raw10[9] : abcd_c;
		bcd_hi_fin = bcd_cor10[7:4] + (bcd_hi_adj ? (bcd_is_sub ? 4'hA : 4'd6) : 4'd0);

		bcd_byte   = {bcd_hi_fin, bcd_cor10[3:0]};
		bcd_c      = bcd_is_sub ? bcd_cor10[9] : abcd_c;
	end

	// -------------------------------------------------------------------------
	// CHK and 2-step CHK2/CMP2 range & silicon flag logic
	// -------------------------------------------------------------------------
	logic [31:0] chk2_lo_q;
	logic        chk2_lo_eq_q, chk2_val_lt_lo_u_q, chk2_val_lt_lo_s_q;
	logic        chk2_lv_msb_q, chk2_vl31_q, chk2_ln_q;

	logic        chk_out_of, chk_n, chk_z, chk_v, chk_c;
	logic        chk2_n, chk2_z, chk2_v, chk2_c;

	always_comb begin
		logic v_neg, b_neg, v_gt_b;
		logic hi_eq, val_gt_hi_u, lo_le_hi_u, l_gt_u;
		logic v_lt_l, v_gt_l, v_lt_u, v_gt_u;
		logic ln, un, vn, lv31, uv31, vl31;

		v_neg      = msb_of(a_m[31], a_m[15], a_m[7], eff_sz);
		b_neg      = msb_of(b_m[31], b_m[15], b_m[7], eff_sz);
		v_gt_b     = add_res_msb ^ add_v;
		chk_out_of = v_neg || v_gt_b;
		chk_n      = v_neg;
		chk_z      = zero_of(a_m, eff_sz);
		chk_v      = chk_out_of && add_v;
		chk_c      = chk_out_of && (v_neg ? (v_gt_b || !b_neg) : !b_neg);

		hi_eq       = add_z;
		val_gt_hi_u = add_c;
		lo_le_hi_u  = (chk2_lo_q <= b_sx);
		chk2_z      = chk2_lo_eq_q || hi_eq;
		chk2_c      = lo_le_hi_u ? (chk2_val_lt_lo_u_q || val_gt_hi_u) :
		                           (val_gt_hi_u && chk2_val_lt_lo_u_q);

		ln     = chk2_ln_q;
		un     = b_sx[31];
		vn     = a_sx[31];
		lv31   = chk2_lv_msb_q;
		uv31   = add_res[31];
		vl31   = chk2_vl31_q;
		v_lt_l = chk2_val_lt_lo_s_q;
		v_gt_l = !v_lt_l;
		v_lt_u = (!add_z) && ((vn != un) ? vn : !uv31);
		v_gt_u = !v_lt_u;
		l_gt_u = (ln != un) ? (!ln) : (!lo_le_hi_u);

		chk2_n = 1'b0;
		chk2_v = 1'b0;
		if (chk2_lo_eq_q || hi_eq) begin
			chk2_n = 1'b0;
			chk2_v = 1'b0;
		end else if (ln && !un) begin
			if (v_lt_l)           chk2_n = 1'b1;
			if (!vn && v_lt_u)    chk2_n = 1'b1;
			if (!vn && !lv31) begin
				chk2_v = 1'b1;
				chk2_n = v_gt_u;
			end
		end else if (!ln && un) begin
			if (!vn)              chk2_n = 1'b1;
			if (v_gt_u)           chk2_n = 1'b1;
			if (v_gt_l && !uv31) begin
				chk2_v = 1'b1;
				chk2_n = 1'b0;
			end
		end else if (!ln && !un && l_gt_u) begin
			if (v_gt_u && v_lt_l) chk2_n = 1'b1;
			if (vn && lv31)       chk2_v = 1'b1;
			if (vn && !lv31)      chk2_n = 1'b1;
		end else if (!ln && !un) begin
			if (!vn && v_lt_l)    chk2_n = 1'b1;
			if (v_gt_u)           chk2_n = 1'b1;
			if (vn && uv31) begin
				chk2_v = 1'b1;
				chk2_n = 1'b1;
			end
		end else if (l_gt_u) begin
			if (!vn)              chk2_n = 1'b1;
			if (v_gt_u && v_lt_l) chk2_n = 1'b1;
			if (!vn && vl31) begin
				chk2_n = 1'b0;
				chk2_v = 1'b1;
			end
		end else begin
			if (v_lt_l)           chk2_n = 1'b1;
			if (vn && v_gt_u)     chk2_n = 1'b1;
			if (!vn && vl31) begin
				chk2_n = 1'b1;
				chk2_v = 1'b1;
			end
		end

		eu_chk_trap = (eu_op == EU_CHK)     ? chk_out_of :
		              (eu_op == EU_CHK2_HI) ? chk2_c     : 1'b0;
	end

	// -------------------------------------------------------------------------
	// Iterative Radix-4 Booth Multiplier & Non-Restoring 64/32 Divider (0 DSPs)
	// Single 35-bit carry-chain add/sub handles ALL steps AND sign negations;
	// uniform shift-by-2 MUL finalization eliminates duplicate prod64 mux paths.
	// -------------------------------------------------------------------------
	typedef enum logic [3:0] {
		MD_IDLE        = 4'd0,
		MD_MUL_RUN     = 4'd1,
		MD_DIV_NEG_DVR = 4'd2,
		MD_DIV_NEG_LO  = 4'd3,
		MD_DIV_NEG_HI  = 4'd4,
		MD_DIV_CHK     = 4'd5,
		MD_DIV_RUN     = 4'd6,
		MD_DIV_FIN0    = 4'd7,
		MD_DIV_FIN1    = 4'd8,
		MD_DIV_FIN2    = 4'd9,
		MD_DONE_HOLD   = 4'd10
	} md_state_t;

	md_state_t   md_state;
	logic [34:0] md_acc_hi;
	logic [33:0] md_acc_lo;
	logic [33:0] md_mcand;
	logic        md_booth_prev;
	logic  [5:0] md_cnt;
	logic        md_signed_q, md_64_q, md_word_q, md_is_mul_q;
	logic        md_neg_q, md_neg_r;
	logic        md_ovf_q, md_div_zero_q, md_u16_ovf_q;

	logic        div_is_zero, div_neg_d, div_neg_b;
	logic [63:0] div_dvd64;
	logic [31:0] div_dvr32;
	logic [33:0] mul_a34, mul_b34;

	logic  [1:0] md_lhs_sel;
	logic  [1:0] md_rhs_sel;
	logic        md_lhs_inv, md_step_sub, md_step_cin;
	logic [34:0] md_step_lhs, md_step_lhs_eff, md_step_rhs_eff, md_step_sum;
	logic [31:0] md_hi_view;
	logic        div_fin_ovf;

	always_comb begin
		div_is_zero = (eff_sz == SZ_WORD) ? (op_b[15:0] == 16'd0) : (op_b == 32'd0);

		if (eff_sz == SZ_WORD) begin
			div_dvd64 = muldiv_signed ? {{32{op_a[31]}}, op_a} : {32'd0, op_a};
			div_dvr32 = muldiv_signed ? {{16{op_b[15]}}, op_b[15:0]} : {16'd0, op_b[15:0]};
			mul_a34   = muldiv_signed ? {{18{op_a[15]}}, op_a[15:0]} : {18'd0, op_a[15:0]};
			mul_b34   = muldiv_signed ? {{18{op_b[15]}}, op_b[15:0]} : {18'd0, op_b[15:0]};
		end else begin
			div_dvd64 = muldiv_64 ? {op_hi, op_a} :
			            (muldiv_signed ? {{32{op_a[31]}}, op_a} : {32'd0, op_a});
			div_dvr32 = op_b;
			mul_a34   = muldiv_signed ? {{2{op_a[31]}}, op_a} : {2'b00, op_a};
			mul_b34   = muldiv_signed ? {{2{op_b[31]}}, op_b} : {2'b00, op_b};
		end

		div_neg_d = muldiv_signed && div_dvd64[63];
		div_neg_b = muldiv_signed && div_dvr32[31];

		md_lhs_sel  = 2'b00;
		md_lhs_inv  = 1'b0;
		md_rhs_sel  = 2'b00;
		md_step_sub = 1'b0;
		md_step_cin = 1'b0;

		case (md_state)
			MD_MUL_RUN: begin
				md_lhs_sel = 2'b00;
				case ({md_acc_lo[1:0], md_booth_prev})
					3'b001, 3'b010: begin md_rhs_sel = 2'b01; md_step_sub = 1'b0; end
					3'b011:         begin md_rhs_sel = 2'b10; md_step_sub = 1'b0; end
					3'b100:         begin md_rhs_sel = 2'b10; md_step_sub = 1'b1; end
					3'b101, 3'b110: begin md_rhs_sel = 2'b01; md_step_sub = 1'b1; end
					default:        begin md_rhs_sel = 2'b00; md_step_sub = 1'b0; end
				endcase
				md_step_cin = md_step_sub;
			end
			MD_DIV_NEG_DVR: begin
				md_lhs_sel  = 2'b11;
				md_rhs_sel  = 2'b01;
				md_step_sub = 1'b1;
				md_step_cin = 1'b1;
			end
			MD_DIV_NEG_LO: begin
				md_lhs_sel  = 2'b10;
				md_lhs_inv  = 1'b1;
				md_step_cin = 1'b1;
			end
			MD_DIV_NEG_HI: begin
				md_lhs_sel  = 2'b00;
				md_lhs_inv  = 1'b1;
				md_step_cin = ~md_booth_prev;
			end
			MD_DIV_CHK: begin
				md_lhs_sel  = 2'b00;
				md_rhs_sel  = 2'b01;
				md_step_sub = 1'b1;
				md_step_cin = 1'b1;
			end
			MD_DIV_RUN: begin
				md_lhs_sel  = 2'b01;
				md_rhs_sel  = 2'b01;
				md_step_sub = ~md_acc_hi[34];
				md_step_cin = md_step_sub;
			end
			MD_DIV_FIN0: begin
				md_lhs_sel  = 2'b00;
				md_rhs_sel  = md_acc_hi[34] ? 2'b01 : 2'b00;
				md_step_sub = 1'b0;
				md_step_cin = 1'b0;
			end
			MD_DIV_FIN1: begin
				md_lhs_sel  = 2'b00;
				md_lhs_inv  = md_neg_r;
				md_step_cin = md_neg_r;
			end
			MD_DIV_FIN2: begin
				md_lhs_sel  = 2'b10;
				md_lhs_inv  = md_neg_q;
				md_step_cin = md_neg_q;
			end
			default: ;
		endcase

		case (md_lhs_sel)
			2'b01:   md_step_lhs = {md_acc_hi[33:0], md_acc_lo[31]};
			2'b10:   md_step_lhs = {3'b000, md_acc_lo[31:0]};
			2'b11:   md_step_lhs = 35'd0;
			default: md_step_lhs = md_acc_hi;
		endcase
		md_step_lhs_eff = md_step_lhs ^ {35{md_lhs_inv}};
		md_step_rhs_eff = (({35{md_rhs_sel[1]}} & {md_mcand, 1'b0}) |
		                   ({35{md_rhs_sel[0]}} & {md_mcand[33], md_mcand})) ^
		                  {35{md_step_sub}};
		md_step_sum = md_step_lhs_eff + md_step_rhs_eff + {34'd0, md_step_cin};

		md_hi_view = md_is_mul_q ? {md_acc_hi[29:0], md_acc_lo[33:32]} : md_acc_hi[31:0];

		if (md_word_q) begin
			div_fin_ovf = md_signed_q ?
				(md_neg_q ? (md_acc_lo[31:0] > 32'h0000_8000) : (md_acc_lo[31:15] != 17'd0)) :
				(md_acc_lo[31:16] != 16'd0);
		end else begin
			div_fin_ovf = md_signed_q ?
				(md_neg_q ? (md_acc_lo[31:0] > 32'h8000_0000) : md_acc_lo[31]) :
				1'b0;
		end

		eu_busy = ((md_state != MD_IDLE) && (md_state != MD_DONE_HOLD)) ||
		          ((md_state == MD_IDLE) && (eu_op == EU_MUL_START)) ||
		          ((md_state == MD_IDLE) && (eu_op == EU_DIV_START) && !div_is_zero);

		eu_div_zero = ((md_state == MD_IDLE) && (eu_op == EU_DIV_START)) ? div_is_zero : md_div_zero_q;
		eu_div_ovf  = md_ovf_q;
	end

	initial begin
		chk2_lo_q          = 32'd0;
		chk2_lo_eq_q       = 1'b0;
		chk2_val_lt_lo_u_q = 1'b0;
		chk2_val_lt_lo_s_q = 1'b0;
		chk2_lv_msb_q      = 1'b0;
		chk2_vl31_q        = 1'b0;
		chk2_ln_q          = 1'b0;

		md_state           = MD_IDLE;
		md_acc_hi          = 35'd0;
		md_acc_lo          = 34'd0;
		md_mcand           = 34'd0;
		md_booth_prev      = 1'b0;
		md_cnt             = 6'd0;
		md_signed_q        = 1'b0;
		md_64_q            = 1'b0;
		md_word_q          = 1'b0;
		md_is_mul_q        = 1'b0;
		md_neg_q           = 1'b0;
		md_neg_r           = 1'b0;
		md_ovf_q           = 1'b0;
		md_div_zero_q      = 1'b0;
		md_u16_ovf_q       = 1'b0;
	end

	logic        acc_hi_we, acc_lo_we, mcand_we;
	logic [34:0] acc_hi_next;
	logic [33:0] acc_lo_next, mcand_next;

	always_comb begin
		logic md_start_mul, md_start_div, md_bf_mod;
		md_start_mul = (md_state == MD_IDLE) && (eu_op == EU_MUL_START);
		md_start_div = (md_state == MD_IDLE) && (eu_op == EU_DIV_START) && !div_is_zero;
		md_bf_mod    = (md_state == MD_IDLE) &&
		               (eu_op == EU_BFCHG || eu_op == EU_BFCLR || eu_op == EU_BFSET || eu_op == EU_BFINS);

		mcand_we   = md_start_mul || md_start_div || (md_state == MD_DIV_NEG_DVR);
		mcand_next = (md_state == MD_DIV_NEG_DVR) ? {2'b00, md_step_sum[31:0]} :
		             md_start_mul                 ? mul_a34 : {2'b00, div_dvr32};

		acc_hi_we = md_bf_mod || md_start_mul || md_start_div ||
		            (md_state == MD_MUL_RUN) || (md_state == MD_DIV_NEG_HI) ||
		            (md_state == MD_DIV_RUN) || (md_state == MD_DIV_FIN0) || (md_state == MD_DIV_FIN1);
		if (md_state == MD_MUL_RUN)
			acc_hi_next = {{2{md_step_sum[34]}}, md_step_sum[34:2]};
		else if (md_state == MD_DIV_RUN)
			acc_hi_next = md_step_sum;
		else if (md_state == MD_DIV_NEG_HI || md_state == MD_DIV_FIN0 || md_state == MD_DIV_FIN1)
			acc_hi_next = {3'b000, md_step_sum[31:0]};
		else if (md_start_mul)
			acc_hi_next = 35'd0;
		else if (md_bf_mod)
			acc_hi_next = {3'b000, bf_res_hi_byte, 24'd0};
		else
			acc_hi_next = {3'b000, div_dvd64[63:32]};

		acc_lo_we = md_start_mul || md_start_div || (md_state == MD_MUL_RUN) ||
		            (md_state == MD_DIV_RUN) || (md_state == MD_DIV_NEG_LO) || (md_state == MD_DIV_FIN2);
		if (md_state == MD_MUL_RUN)
			acc_lo_next = {md_step_sum[1:0], md_acc_lo[33:2]};
		else if (md_state == MD_DIV_RUN)
			acc_lo_next = {2'b00, md_acc_lo[30:0], ~md_step_sum[34]};
		else if (md_state == MD_DIV_NEG_LO || md_state == MD_DIV_FIN2)
			acc_lo_next = {2'b00, (md_state == MD_DIV_FIN2 && md_word_q) ? md_acc_hi[15:0] : md_step_sum[31:16],
			               md_step_sum[15:0]};
		else if (md_start_mul)
			acc_lo_next = mul_b34;
		else
			acc_lo_next = {2'b00, div_dvd64[31:0]};
	end

	always @(posedge clk) begin
		if (ce && !reset) begin
			if (eu_op == EU_CHK2_LO)
				chk2_lo_q <= b_sx;
			if (mcand_we)
				md_mcand <= mcand_next;
			if (acc_hi_we)
				md_acc_hi <= acc_hi_next;
			if (acc_lo_we)
				md_acc_lo <= acc_lo_next;
		end
	end

	always @(posedge clk) begin
		if (reset) begin
			chk2_lo_eq_q       <= 1'b0;
			chk2_val_lt_lo_u_q <= 1'b0;
			chk2_val_lt_lo_s_q <= 1'b0;
			chk2_lv_msb_q      <= 1'b0;
			chk2_vl31_q        <= 1'b0;
			chk2_ln_q          <= 1'b0;

			md_state           <= MD_IDLE;
			md_booth_prev      <= 1'b0;
			md_cnt             <= 6'd0;
			md_signed_q        <= 1'b0;
			md_64_q            <= 1'b0;
			md_word_q          <= 1'b0;
			md_is_mul_q        <= 1'b0;
			md_neg_q           <= 1'b0;
			md_neg_r           <= 1'b0;
			md_ovf_q           <= 1'b0;
			md_div_zero_q      <= 1'b0;
			md_u16_ovf_q       <= 1'b0;
		end else if (ce) begin
			if (eu_op == EU_CHK2_LO) begin
				chk2_lo_eq_q       <= add_z;
				chk2_val_lt_lo_u_q <= (!add_c) && (!add_z);
				chk2_val_lt_lo_s_q <= (!add_z) && ((a_sx[31] != b_sx[31]) ? a_sx[31] : !add_res[31]);
				chk2_lv_msb_q      <= add_res[31];
				chk2_vl31_q        <= (add_res == 32'h8000_0000) ? 1'b1 : !add_res[31];
				chk2_ln_q          <= b_sx[31];
			end

			case (md_state)
				MD_IDLE: begin
					if (eu_op == EU_BFCHG || eu_op == EU_BFCLR || eu_op == EU_BFSET || eu_op == EU_BFINS) begin
						md_is_mul_q <= 1'b0;
					end else if (eu_op == EU_MUL_START) begin
						md_booth_prev <= 1'b0;
						md_cnt        <= 6'd17;
						md_signed_q   <= muldiv_signed;
						md_64_q       <= muldiv_64;
						md_word_q     <= (eff_sz == SZ_WORD);
						md_is_mul_q   <= 1'b1;
						md_ovf_q      <= 1'b0;
						md_div_zero_q <= 1'b0;
						md_state      <= MD_MUL_RUN;
					end else if (eu_op == EU_DIV_START) begin
						md_signed_q   <= muldiv_signed;
						md_64_q       <= muldiv_64;
						md_word_q     <= (eff_sz == SZ_WORD);
						md_is_mul_q   <= 1'b0;
						md_neg_q      <= muldiv_signed && (div_neg_d ^ div_neg_b);
						md_neg_r      <= div_neg_d;
						if (div_is_zero) begin
							md_div_zero_q <= 1'b1;
							md_ovf_q      <= 1'b0;
							md_state      <= MD_IDLE;
						end else begin
							md_div_zero_q <= 1'b0;
							md_ovf_q      <= 1'b0;
							md_state      <= div_neg_b ? MD_DIV_NEG_DVR :
							                 div_neg_d ? MD_DIV_NEG_LO  : MD_DIV_CHK;
						end
					end
				end

				MD_MUL_RUN: begin
					md_booth_prev <= md_acc_lo[1];
					if (md_cnt == 6'd1) begin
						md_ovf_q <= (!md_word_q && !md_64_q) &&
						            (md_signed_q ? (md_step_sum[31:0] != {32{md_acc_lo[33]}}) :
						                           (md_step_sum[31:0] != 32'd0));
						md_state <= (eu_op == EU_MUL_START) ? MD_DONE_HOLD : MD_IDLE;
					end else begin
						md_cnt <= md_cnt - 6'd1;
					end
				end

				MD_DIV_NEG_DVR: begin
					md_state <= md_neg_r ? MD_DIV_NEG_LO : MD_DIV_CHK;
				end

				MD_DIV_NEG_LO: begin
					md_booth_prev <= (md_acc_lo[31:0] != 32'd0);
					md_state      <= MD_DIV_NEG_HI;
				end

				MD_DIV_NEG_HI: begin
					md_state <= MD_DIV_CHK;
				end

				MD_DIV_CHK: begin
					if (!md_step_sum[34]) begin
						md_ovf_q <= 1'b1;
						md_state <= (eu_op == EU_DIV_START) ? MD_DONE_HOLD : MD_IDLE;
					end else begin
						md_cnt   <= 6'd32;
						md_state <= MD_DIV_RUN;
					end
				end

				MD_DIV_RUN: begin
					if (md_cnt == 6'd1)
						md_state <= MD_DIV_FIN0;
					else
						md_cnt <= md_cnt - 6'd1;
				end

				MD_DIV_FIN0: begin
					md_ovf_q     <= div_fin_ovf;
					md_u16_ovf_q <= (md_acc_lo[31:16] != 16'd0);
					md_state     <= MD_DIV_FIN1;
				end

				MD_DIV_FIN1: begin
					md_state <= MD_DIV_FIN2;
				end

				MD_DIV_FIN2: begin
					md_state <= (eu_op == EU_DIV_START) ? MD_DONE_HOLD : MD_IDLE;
				end

				MD_DONE_HOLD: begin
					md_state <= MD_IDLE;
				end

				default: begin
					md_state <= MD_IDLE;
				end
			endcase
		end
	end

	// -------------------------------------------------------------------------
	// Compact 4:1 Result Multiplexer & CCR Output Generation
	// -------------------------------------------------------------------------
	logic [31:0] ext_res, byte_misc_res, md_misc_res, non_add_res;
	logic  [1:0] misc_sel, non_add_sel;
	logic        is_add_sub_res;
	logic        ext_sign, is_bf_mod;
	logic        logic_n, logic_z;
	logic        mul_n, mul_z, mul_v;
	logic        div_n, div_z;

	always_comb begin
		ext_sign = (eu_op == EU_EXT_L) ? op_a[15] : op_a[7];
		ext_res  = {(eu_op == EU_EXT_W) ? 16'd0 : {16{ext_sign}},
		            (eu_op == EU_EXT_L) ? op_a[15:8] : {8{ext_sign}},
		            op_a[7:0]};

		if (eu_op == EU_UNPK)
			byte_misc_res = {16'd0, add_res[15:0]};
		else if (eu_op == EU_PACK)
			byte_misc_res = {24'd0, add_res[11:8], add_res[3:0]};
		else
			byte_misc_res = {24'd0, bcd_byte};

		misc_sel = 2'd0;
		case (eu_op)
			EU_RES_HI:                     misc_sel = 2'd1;
			EU_EXT_W, EU_EXT_L, EU_EXTB_L: misc_sel = 2'd2;
			EU_ABCD, EU_SBCD, EU_NBCD,
			EU_PACK, EU_UNPK:              misc_sel = 2'd3;
			default:                       misc_sel = 2'd0;
		endcase

		case (misc_sel)
			2'd1:    md_misc_res = md_hi_view;
			2'd2:    md_misc_res = ext_res;
			2'd3:    md_misc_res = byte_misc_res;
			default: md_misc_res = md_acc_lo[31:0];
		endcase

		is_add_sub_res = (eu_op == EU_ADD) || (eu_op == EU_ADDX) ||
		                 (eu_op == EU_SUB) || (eu_op == EU_SUB_REV) || (eu_op == EU_SUBX) ||
		                 (eu_op == EU_NEG) || (eu_op == EU_NEGX);

		non_add_sel = 2'd0;
		case (eu_op)
			EU_ASL, EU_ASR, EU_LSL, EU_LSR, EU_ROL, EU_ROR, EU_ROXL, EU_ROXR,
			EU_SWAP, EU_BFEXTU, EU_BFEXTS, EU_BFFFO, EU_PMMU_FIELD:
				non_add_sel = 2'd1;
			EU_EXT_W, EU_EXT_L, EU_EXTB_L,
			EU_ABCD, EU_SBCD, EU_NBCD, EU_PACK, EU_UNPK,
			EU_MUL_START, EU_MUL_DONE, EU_DIV_START, EU_DIV_DONE, EU_RES_HI:
				non_add_sel = 2'd2;
			default:
				non_add_sel = 2'd0;
		endcase

		case (non_add_sel)
			2'd1:    non_add_res = sh_bf_res;
			2'd2:    non_add_res = md_misc_res;
			default: non_add_res = logic_res;
		endcase

		res_lo = is_add_sub_res ? add_res : non_add_res;

		is_bf_mod = (eu_op == EU_BFCHG) || (eu_op == EU_BFCLR) ||
		            (eu_op == EU_BFSET) || (eu_op == EU_BFINS);
		res_hi    = is_bf_mod ? {bf_res_hi_byte, 24'd0} : md_hi_view;

		case (eu_op)
			EU_EXT_W:  begin logic_n = op_a[7];  logic_z = (op_a[7:0]  == 8'd0);  end
			EU_EXT_L:  begin logic_n = op_a[15]; logic_z = (op_a[15:0] == 16'd0); end
			EU_EXTB_L: begin logic_n = op_a[7];  logic_z = (op_a[7:0]  == 8'd0);  end
			EU_SWAP:   begin logic_n = op_a[15]; logic_z = (op_a       == 32'd0); end
			EU_TAS:    begin logic_n = op_a[7];  logic_z = (op_a[7:0]  == 8'd0);  end
			default:   begin logic_n = msb_of(logic_res[31], logic_res[15], logic_res[7], eff_sz); logic_z = zero_of(logic_res, eff_sz); end
		endcase

		if (!md_word_q && md_64_q) begin
			mul_n = md_hi_view[31];
			mul_z = (md_hi_view == 32'd0) && (md_acc_lo[31:0] == 32'd0);
			mul_v = 1'b0;
		end else begin
			mul_n = md_acc_lo[31];
			mul_z = (md_acc_lo[31:0] == 32'd0);
			mul_v = md_ovf_q;
		end

		if (md_word_q) begin
			div_n = md_acc_lo[15];
			div_z = (md_acc_lo[15:0] == 16'd0);
		end else begin
			div_n = md_acc_lo[31];
			div_z = (md_acc_lo[31:0] == 32'd0);
		end

		case (cc_mode)
			CC_KEEP:  ccr_out = ccr_in;
			CC_LOGIC: ccr_out = {ccr_x, logic_n, logic_z, 1'b0, 1'b0};
			CC_ADD:   ccr_out = {add_c, add_res_msb, add_z, add_v, add_c};
			CC_SUB:   ccr_out = {add_c, add_res_msb, add_z, add_v, add_c};
			CC_CMP:   ccr_out = {ccr_x, add_res_msb, add_z, add_v, add_c};
			CC_ADDX:  ccr_out = {add_c, add_res_msb, ccr_z & add_z, add_v, add_c};
			CC_SUBX:  ccr_out = {add_c, add_res_msb, ccr_z & add_z, add_v, add_c};
			CC_BCD:   ccr_out = {bcd_c, bcd_byte[7], ccr_z & (bcd_byte == 8'd0), 1'b0, bcd_c};
			CC_SHIFT: ccr_out = {sh_x, msb_of(sh_res[31], sh_res[15], sh_res[7], eff_sz), zero_of(sh_res, eff_sz), sh_v, sh_c};
			CC_BIT:   ccr_out = {ccr_x, ccr_n, ~bit_tested, ccr_v, ccr_c};
			CC_BF:    ccr_out = {ccr_x, bf_n, bf_z, 1'b0, 1'b0};
			CC_MUL:   ccr_out = {ccr_x, mul_n, mul_z, mul_v, 1'b0};
			CC_DIV:   ccr_out = md_ovf_q ? {ccr_x, 1'b1, 1'b0, 1'b1, 1'b0} :
			                               {ccr_x, div_n, div_z, 1'b0, 1'b0};
			CC_CHK:   ccr_out = {ccr_x, chk_n, chk_z, chk_v, chk_c};
			CC_CHK2:  ccr_out = {ccr_x, chk2_n, chk2_z, chk2_v, chk2_c};
			default:  ccr_out = ccr_in;
		endcase

		raw_nzvc_out = ((eu_op == EU_ADD) || (eu_op == EU_SUB) || (eu_op == EU_CMP))
		             ? {add_res_msb, add_z, add_v, add_c}
		             : {logic_n, logic_z, 1'b0, 1'b0};
	end

	assign div_quot8_out   = md_acc_lo[7:0];
	assign div_u16_ovf_out = md_u16_ovf_q;

	wire _unused_ok = &{1'b0, add_sum33[32], bcd_raw10[8:0], bcd_cor10[8],
		md_step_sum[34:32], cnt_mod[5], cnt_x[5], nbits[5]};

endmodule
