// tb_ce.sv - one MC68030 (rtl/cpu/mc68030) on a small memory, for tb_ce.cpp:
// two of these run the same program, one with the clock enable, one with its
// clocks really gated, and must agree on every pin in every processor clock.
module tb_ce
(
	input             clk, clk2x, ce, reset,
	input       [2:0] ipl_n,
	input             ld_we,
	input      [21:0] ld_addr,
	input      [31:0] ld_data,
	input             p16, stm,        // memory: 16-bit port, synchronous (STERM)
	input       [1:0] waits,
	output     [31:0] a, d_o, pc,
	output      [2:0] fc,
	output      [1:0] siz,
	output            rw, as_n, ds_n, halted, retire, tm_inst,
	output      [1:0] tm_pop, tm_md,
	output     [15:0] sr,
	output    [575:0] regs
);
wire [31:0] rpc;
wire        rst_oe, bus_oe;
reg  [31:0] ram [0:131071];            // 512 KB at 0
reg  [31:0] rom [0:131071];            // 512 KB at $E00000
wire is_cpu = fc == 3'd7, is_iack = is_cpu && a[19:16] == 4'hF;
wire is_rom = !is_cpu && (a[23:19] == 5'b11100 || (rw && a[23:3] == 21'd0));
wire is_ram = !is_cpu && !is_rom && a[23:19] == 5'd0;
wire ok     = is_rom || is_ram;
reg  [2:0] n;
wire act = ~as_n & (rw | ~ds_n), ans = act && n >= {1'b0, waits};
wire syn = stm && is_ram && !as_n;
wire [31:0] q  = is_rom ? rom[a[18:2]] : ram[a[18:2]];
wire [31:0] di = (p16 && !syn) ? {2{a[1] ? q[15:0] : q[31:16]}} : q;
wire  [2:0] nb = (siz == 2'd0) ? 3'd4 : {1'b0, siz};
wire  [2:0] lo = {1'b0, a[1:0]}, hi0 = lo + nb, lim = (p16 && !syn) ? {1'b0, a[1], 1'b0} + 3'd2 : 3'd4;
wire  [2:0] hi = hi0 > lim ? lim : hi0;
wire [31:0] wd = (p16 && !syn) ? {2{d_o[31:16]}} : d_o;
always @(posedge clk) begin
	if (ld_we) begin if (ld_addr[21]) rom[ld_addr[18:2]] <= ld_data; else ram[ld_addr[18:2]] <= ld_data; end
	else if (ce) begin
		n <= (!act) ? 3'd0 : (n != 3'd7) ? n + 3'd1 : n;
		if (!as_n && !rw && is_ram && (syn || !ds_n))
			for (int i = 0; i < 4; i++) if (i[2:0] >= lo && i[2:0] < hi) ram[a[18:2]][31 - 8*i -: 8] <= wd[31 - 8*i -: 8];
	end
end
mc68030_top cpu
(
	.clk_80(clk2x), .clk_40(clk), .ce(ce), .reset_n_i(~reset), .reset_n_oe(rst_oe),
	.a(a), .fc(fc), .siz(siz), .rw(rw), .rmc_n(), .as_n(as_n), .ds_n(ds_n), .dben_n(), .ecs_n(), .ocs_n(),
	.ciout_n(), .cbreq_n(), .bus_oe(bus_oe), .d_o(d_o), .d_oe(), .d_i(di),
	.dsack0_n(!(ans && ok && !syn && !p16)), .dsack1_n(!(ans && ok && !syn)), .sterm_n(!syn),
	.berr_n(!(act && !ok && !is_iack)), .halt_n(1'b1), .avec_n(!(act && is_iack)), .ciin_n(1'b1), .cback_n(1'b1),
	.br_n(1'b1), .bg_n(), .bgack_n(1'b1), .ipl_n(ipl_n), .ipend_n(), .cdis_n(1'b1), .mmudis_n(1'b1),
	.refill_n(), .status_n(), .snoop_we(1'b0), .snoop_addr(32'd0),
	.dbg_pc(pc), .dbg_sr(sr), .dbg_halted(halted), .tm_inst(tm_inst), .tm_pop(tm_pop), .tm_md(tm_md),
	.retire_valid(retire), .retire_pc(rpc), .retire_ir(), .retire_sr(), .retire_regs(regs)
);
endmodule
