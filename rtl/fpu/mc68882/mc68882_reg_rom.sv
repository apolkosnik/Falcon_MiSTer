// Clean-sheet MC68882 unified 128x80b M10K register/constant RAM & 1024x72b MicroROM.
// Implements 3 replicated Simple Dual-Port M10K banks (2 M10Ks each = 6 M10Ks) with
// reset-free synchronous reads, 1-cycle write-through RAW bypass, Reset-NaN gating,
// and an 8-9 M10K 1024x72b horizontal MicroROM.

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE BALANCED" *)
module mc68882_reg_rom
	import mc68882_pkg::*;
#(
	parameter UROM_HEX    = "rtl/fpu/mc68882/rom/mc68882_ucode.memh",
	parameter CTRL_HEX    = "rtl/fpu/mc68882/rom/mc68882_ctrl.memh",
	parameter CONST_HEX   = "rtl/fpu/mc68882/rom/mc68882_const.memh"
) (
	input  logic         clk,          // 40 MHz FPU core clock (posedge only)
	input  logic         reset,

	// BIU direct read/write port (used for FMOVE/FMOVEM/FSAVE/FRESTORE)
	input  logic   [7:0] biu_raddr,
	output logic  [79:0] biu_rdata,
	input  logic   [2:0] biu_we3,       // [2]=hi16, [1]=mid32, [0]=lo32
	input  logic   [7:0] biu_waddr,
	input  logic  [31:0] biu_wdata32,
	input  logic         biu_w_copy_ram,

	// APU / Microcode dual-read + single-write port
	input  logic   [7:0] apu_raddr_a,
	input  logic   [7:0] apu_raddr_b,
	output logic  [79:0] apu_rdata_a,
	output logic  [79:0] apu_rdata_b,
	input  logic   [2:0] apu_we3,       // [2]=hi16, [1]=mid32, [0]=lo32
	input  logic   [7:0] apu_waddr,
	input  logic  [79:0] apu_wdata80,
	input  logic         apu_w_copy_a,

	// Reset-time architectural FP0..FP7 initialized mask (0 -> reads FP_RESET_NAN)
	output logic   [7:0] fp_valid_mask,
	input  logic         fp_reset_null, // Pulses on hardware reset or FRESTORE Null ($0000)

	// 2048 x 72-bit horizontal MicroROM + 320-bit ctrl ROM (reset-free M10Ks)
	input  logic  [10:0] urom_addr,
	output fpu_uword_t   urom_word,
	output fpu_uctrl_t   urom_ctrl
);

	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] bank_biu_lo    [0:255];
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] bank_biu_mid   [0:255];
	(* ramstyle = "M10K, no_rw_check" *) logic [15:0] bank_biu_hi    [0:255];
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] bank_apu_b_lo  [0:255];
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] bank_apu_b_mid [0:255];
	(* ramstyle = "M10K, no_rw_check" *) logic [15:0] bank_apu_b_hi  [0:255];
	(* ramstyle = "M10K" *)              logic [71:0]  urom       [0:2047];
	(* ramstyle = "M10K" *)              logic [319:0] ctrl_rom   [0:2047];

	wire _unused_regrom_ok = &{1'b0, apu_raddr_a, apu_w_copy_a};

	initial begin
		logic [79:0] tmp_const [0:255];
`ifdef VERILATOR
		int fd;
		fd = $fopen(UROM_HEX, "r");
		if (fd != 0) begin
			$fclose(fd);
			$readmemh(UROM_HEX, urom);
			$readmemh(CTRL_HEX, ctrl_rom);
			$readmemh(CONST_HEX, tmp_const);
		end else begin
			fd = $fopen("../../../rtl/fpu/mc68882/rom/mc68882_ucode.memh", "r");
			if (fd != 0) begin
				$fclose(fd);
				$readmemh("../../../rtl/fpu/mc68882/rom/mc68882_ucode.memh", urom);
				$readmemh("../../../rtl/fpu/mc68882/rom/mc68882_ctrl.memh", ctrl_rom);
				$readmemh("../../../rtl/fpu/mc68882/rom/mc68882_const.memh", tmp_const);
			end else begin
				$readmemh("../../rtl/fpu/mc68882/rom/mc68882_ucode.memh", urom);
				$readmemh("../../rtl/fpu/mc68882/rom/mc68882_ctrl.memh", ctrl_rom);
				$readmemh("../../rtl/fpu/mc68882/rom/mc68882_const.memh", tmp_const);
			end
		end
`else
`ifdef OOC_MEMH_FLAT
		$readmemh("rtl/mc68882_ucode.memh", urom);
		$readmemh("rtl/mc68882_ctrl.memh", ctrl_rom);
		$readmemh("rtl/mc68882_const.memh", tmp_const);
`else
		$readmemh(UROM_HEX, urom);
		$readmemh(CTRL_HEX, ctrl_rom);
		$readmemh(CONST_HEX, tmp_const);
`endif
`endif
		for (int i = 0; i < 256; i++) begin
			bank_biu_lo[i]    = tmp_const[i][31:0];
			bank_biu_mid[i]   = tmp_const[i][63:32];
			bank_biu_hi[i]    = tmp_const[i][79:64];
			bank_apu_b_lo[i]  = tmp_const[i][31:0];
			bank_apu_b_mid[i] = tmp_const[i][63:32];
			bank_apu_b_hi[i]  = tmp_const[i][79:64];
		end
	end

	// Unified write mux (u_cir_biu guarantees biu_we3 and apu_we3 are mutually exclusive)
	logic  [2:0] we_mux3;
	logic  [7:0] waddr_mux;
	logic        apu_wr_w, copy_self_w;
	logic [31:0] wdata_lo_mux, wdata_mid_mux;
	logic [15:0] wdata_hi_mux;
	logic [79:0] copy_src_w;

	// Reset-free synchronous M10K reads and writes
	logic [31:0] biu_lo_q,   biu_mid_q;
	logic [15:0] biu_hi_q;
	logic [31:0] apu_b_lo_q, apu_b_mid_q;
	logic [15:0] apu_b_hi_q;
	logic [71:0]  urom_q;
	logic [319:0] ctrl_q;

	assign apu_wr_w      = |apu_we3;
	assign we_mux3       = apu_wr_w ? apu_we3 : biu_we3;
	assign waddr_mux     = apu_wr_w ? apu_waddr : biu_waddr;
	assign copy_self_w   = apu_wr_w ? apu_w_copy_a : biu_w_copy_ram;
	assign copy_src_w    = apu_wr_w ? {apu_b_hi_q, apu_b_mid_q, apu_b_lo_q}
	                                : {biu_hi_q, biu_mid_q, biu_lo_q};
	assign wdata_lo_mux  = copy_self_w ? copy_src_w[31:0]  : (apu_wr_w ? apu_wdata80[31:0]  : biu_wdata32);
	assign wdata_mid_mux = copy_self_w ? copy_src_w[63:32] : (apu_wr_w ? apu_wdata80[63:32] : biu_wdata32);
	assign wdata_hi_mux  = copy_self_w ? copy_src_w[79:64] : (apu_wr_w ? apu_wdata80[79:64] : biu_wdata32[15:0]);

	always @(posedge clk) begin
		if (we_mux3[0]) begin
			bank_biu_lo[waddr_mux]   <= wdata_lo_mux;
			bank_apu_b_lo[waddr_mux] <= wdata_lo_mux;
		end
		if (we_mux3[1]) begin
			bank_biu_mid[waddr_mux]   <= wdata_mid_mux;
			bank_apu_b_mid[waddr_mux] <= wdata_mid_mux;
		end
		if (we_mux3[2]) begin
			bank_biu_hi[waddr_mux]   <= wdata_hi_mux;
			bank_apu_b_hi[waddr_mux] <= wdata_hi_mux;
		end
		biu_lo_q    <= bank_biu_lo[biu_raddr];
		biu_mid_q   <= bank_biu_mid[biu_raddr];
		biu_hi_q    <= bank_biu_hi[biu_raddr];
		apu_b_lo_q  <= bank_apu_b_lo[apu_raddr_b];
		apu_b_mid_q <= bank_apu_b_mid[apu_raddr_b];
		apu_b_hi_q  <= bank_apu_b_hi[apu_raddr_b];
		urom_q      <= urom[urom_addr];
		ctrl_q      <= ctrl_rom[urom_addr];
	end

	// Registered architectural FP0..FP7 valid mask (Reset-NaN checked per-unit)
	always @(posedge clk) begin
		if (reset) begin
			fp_valid_mask <= 8'h00;
		end else begin
			if (fp_reset_null) begin
				fp_valid_mask <= 8'h00;
			end else if (we_mux3[0] && (waddr_mux < 8'd8)) begin
				fp_valid_mask[waddr_mux[2:0]] <= 1'b1;
			end
		end
	end

	logic [7:0] biu_raddr_q;
	always @(posedge clk) biu_raddr_q <= biu_raddr;
	wire biu_rnan_w = (biu_raddr_q < 8'd8) && !fp_valid_mask[biu_raddr_q[2:0]];
	assign biu_rdata    = biu_rnan_w ? 80'h7FFF_FFFF_FFFF_FFFF_FFFF : {biu_hi_q,   biu_mid_q,   biu_lo_q};
	assign apu_rdata_a  = 80'd0;
	assign apu_rdata_b  = {apu_b_hi_q, apu_b_mid_q, apu_b_lo_q};
	assign urom_word    = fpu_uword_t'(urom_q);
	assign urom_ctrl    = fpu_uctrl_t'(ctrl_q);

endmodule
