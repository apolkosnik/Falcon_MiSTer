//============================================================================
//  Atari Falcon030 system: CPU, bus, decode, interrupts, devices
//
//  See docs/ARCHITECTURE.md for the memory map, the interrupt wiring and the
//  device bus contract.  Hatari references: ioMemTabFalcon.c (I/O map and
//  the addresses that do not bus error), ioMem.c (STE-compatible bus mode
//  void regions), m68000.c (M68000_Update_intlev: IPL6 = MFP OR DSP, IPL5
//  SCC, IPL4 VBL, IPL2 HBL), mfp.c (GPIP wiring).
//============================================================================

// The ap060 variant (FALCON_CPU060): the AP68060 on its own bus bridge
// (falcon_cpubus060), turbo only; no coprocessor interface, so no FPU bridge.
// The ap040 variant (FALCON_CPU040, with FALCON_CPU060 also defined: the same
// clocks, Fast RAM and snooping): the AP68040 on falcon_cpubus040.
`ifdef FALCON_MC68882          // the 68882 in the FPGA: no ARM bridge
`ifndef FALCON_NO_FPU
`define FALCON_NO_FPU
`endif
`endif
`ifdef FALCON_CPU060
`ifndef FALCON_NO_FPU
`define FALCON_NO_FPU
`endif
`endif

module falcon_system #(
	parameter CLK_HZ = 32000000,
	parameter bit TT = 1           // 0: a Falcon-only build (falcon_memarb's narrow paths)
)
(
	input             clk,
	input             clk_cpu,      // ap060: the processor's clock (50 MHz, asynchronous to clk);
	                                // FALCON_MC68030: twice clk, in phase with it (64 MHz)
	input             reset,        // machine reset
	input             cold_reset,   // power on / cold reset / TOS load
	input             por,          // power on only (memory arbiter)

	input       [3:0] ram_mb,
	input             ram_tos,      // loaded TOS is a RAM TOS behind its loader
	input       [1:0] fast_ram,     // ap060 CT60 mode: Fast RAM 0 off, 1 64 MB, 2 128 MB, 3 240 MB (docs/CT60_MODE.md)
	input       [1:0] monitor,
	input             cpu_turbo,    // 1: CPU on every clock (32 MHz); 0: Falcon, 16/8 MHz ($FF8007 bit 0)
	input             tt_mode,      // TT030 (work in progress): 32-bit decode, TT-RAM, turbo timing
	input       [1:0] ttram_sel,    // TT-RAM: 0 none, 1 64 MB, 2 128 MB, 3 256 MB
	input             tstat_en,     // OSD: the timing counters at $FFF000 (falcon_tstat); 0: bus error there
	input             net_on,       // OSD: a DaynaPORT at SCSI ID 4 (falcon_scsi, tools/falcon_net)
	output            fpu_ok,       // the HPS FPU service answers (falcon_fpu_bridge)
	input       [2:0] vme_sel,      // OSD, TT: the VME card: 0 none, an ATW800/2: 1 2 MB at $FEC00000, 2 2 MB at $FEA00000, 3 4 MB at $FEA00000; 4 a Nova ET4000

	// ROM/cartridge loader
	input             ld_wr,
	input      [23:0] ld_addr,
	input       [7:0] ld_data,
	output            ld_busy,

	// MiSTer inputs
	input      [10:0] ps2_key,
	input      [24:0] ps2_mouse,
	input      [31:0] joy0,
	input      [31:0] joy1,
	input      [15:0] ana0,         // MiSTer left analog sticks (paddles)
	input      [15:0] ana1,
	input      [64:0] rtc,

	// Persistent 50-byte NVRAM image, served by the MiSTer top level.
	input             nv_init,
	input       [5:0] nv_addr,
	input       [7:0] nv_din,
	input             nv_wr,
	output      [7:0] nv_dout,
	output            nv_changed,
	output            nv_ready,

	// disk slots: 0 floppy A, 1 floppy B, 2 IDE master, 3 IDE slave,
	//             4..6 SCSI ID 0..2 (2 = CD-ROM); Main's FALCON_SCSI_SLOT0 = 4
	input       [6:0] img_mounted,
	input             img_readonly,
	input      [63:0] img_size,
	output     [31:0] sd_lba[7],
	output      [6:0] sd_rd,
	output      [6:0] sd_wr,
	output      [5:0] sd_blk_cnt[7],
	input       [6:0] sd_ack,
	input      [13:0] sd_buff_addr,
	input       [7:0] sd_buff_dout,
	output      [7:0] sd_buff_din[7],
	input             sd_buff_wr,

	// video
	output      [7:0] r,
	output      [7:0] g,
	output      [7:0] b,
	output            hsync,
	output            vsync,
	output            hblank,
	output            vblank,
	output            ce_pix,

	// TT: the VME card's picture, for the scaler's frame buffer mode
	output            fb_en,
	output      [4:0] fb_format,
	output     [11:0] fb_width,
	output     [11:0] fb_height,
	output     [31:0] fb_base,        // in DDR3, bytes
	output     [13:0] fb_stride,
	output            fb_pal_wr,
	output      [7:0] fb_pal_addr,
	output     [23:0] fb_pal_rgb,

	// audio
	input  signed [15:0] mic_l,    // signed samples held in clk domain
	input  signed [15:0] mic_r,
	output signed [15:0] audio_l,
	output signed [15:0] audio_r,

	// serial
	input             midi_rx,
	output            midi_tx,
	input             ser_rx,
	output            ser_tx,
	input             ser_hs,       // RTS/CTS to the UART, and the UART is ser_port's alone (off: both ports share it, no handshake)
	input             ser_port,     // with ser_hs: 0 Modem 1 (MFP, RTS = PSG port A bit 3), 1 Modem 2 (SCC B)
	input             ser_cts,      // asserted = high
	output            ser_rts,      // asserted = high

	output            fdd_led,
	output            hdd_led,

	// DDR3
	input             DDRAM_BUSY,
	output      [7:0] DDRAM_BURSTCNT,
	output     [28:0] DDRAM_ADDR,
	input      [63:0] DDRAM_DOUT,
	input             DDRAM_DOUT_READY,
	output            DDRAM_RD,
	output     [63:0] DDRAM_DIN,
	output      [7:0] DDRAM_BE,
	output            DDRAM_WE
);

//////////////////////////////////////////////////////////////////
//  CPU
//////////////////////////////////////////////////////////////////

wire [31:0] cpu_a, cpu_do;
wire  [2:0] cpu_fc;
wire  [1:0] cpu_siz;
wire        cpu_rw, cpu_rmc_n, cpu_as_n, cpu_ds_n, cpu_dben_n, cpu_ecs_n, cpu_ocs_n;
wire        cpu_ciout_n, cpu_cbreq_n, cpu_bus_oe, cpu_d_oe, cpu_bg_n, cpu_ipend_n;
wire        cpu_reset_oe, cpu_refill_n, cpu_status_n, cpu_halted;
wire [31:0] cpu_di;
wire        dsack0_n, dsack1_n, berr_n, avec_n, ciin_n;
wire  [2:0] ipl_n;
reg         cpu_br_n = 1, cpu_bgack_n = 1;
wire        snoop_we;
wire [28:0] snoop_addr;
wire        snoop_hold;   // ap060: the bridge's snoop queue is nearly full
`ifndef FALCON_CPU060
assign snoop_hold = 1'b0;
`endif
wire [31:0] dbg_pc;

// The RESET instruction resets the peripherals only (cpu_reset_oe); the
// CPU itself takes the machine reset.
wire dev_reset = reset | cpu_reset_oe;

wire ld_busy_arb;
assign ld_busy = ld_busy_arb;

// CPU clock (docs/CPU_TIMING.md): the 68030 advances on the clocks with
// cpu_ce.  Turbo: every clock (32 MHz).  Falcon: 16 MHz, or 8 MHz when
// $FF8007 bit 0 is clear, on Hatari's clock count: falcon_cpubus gives
// every bus cycle Hatari's length and holds the processor while an answer
// is late; falcon_cpuclk lets it catch up afterwards.
wire        cpu_16mhz;
wire        cpu_ce, cpu_hold, cpu_fmode, cpu_wbuf_busy, cpu_inst, cpu_idle, cpu_idle_tick;
wire  [1:0] cpu_tm_pop, cpu_tm_md;
wire  [7:0] cpu_back;
wire [95:0] cpu_tm_q;
wire  [2:0] cpu_tm_qn;
wire [31:0] cpu_tm_scan, cpu_fetch_stop;
wire        cpu_tm_flush, cpu_fetch_stop_v, cpu_scan_v;
wire [31:0] cpu_scan_to;
`ifndef FALCON_CPU060
`ifndef FALCON_MC68030
// Hatari's prefetch pipeline (stops before unconditional branches)
falcon_pipescan pipescan
(
	.clk(clk), .ce(cpu_ce), .enable(cpu_fmode), .q(cpu_tm_q), .qn(cpu_tm_qn), .scan(cpu_tm_scan),
	.flush(cpu_tm_flush), .stop_v(cpu_fetch_stop_v), .stop_at(cpu_fetch_stop),
	.scan_v(cpu_scan_v), .scan_to(cpu_scan_to)
);
`endif
wire  [4:0] cpu_tpos;
wire  [3:0] cpu_credit;
wire [15:0] cpu_debt;
falcon_cpuclk cpuclk
(
	.clk(clk), .reset(reset),
	.turbo(!cpu_fmode), .cpu_16mhz(cpu_16mhz),
	.hold(cpu_hold), .credit(cpu_credit), .idle(cpu_idle), .back(cpu_back),
	.cpu_ce(cpu_ce), .idle_tick(cpu_idle_tick), .tpos(cpu_tpos),
	.debt(cpu_debt), .debt_peak(), .forgiven(), .held(), .idled()
);

// the 68882 of the MacIIfx core on the processor's pins: CpID 1 in CPU space
wire cpu_pin_dsack0_n, cpu_pin_dsack1_n;
wire [31:0] cpu_pin_di;
`ifdef FALCON_MC68882
wire        fpu_sel = ~cpu_as_n & cpu_bus_oe & (cpu_fc == 3'd7) & (cpu_a[19:16] == 4'h2) & (cpu_a[15:13] == 3'd1);
wire        fpu_dsack0_n, fpu_dsack1_n;
wire [31:0] fpu_rdata;
mc68882_top fpu68882
(
	.clk_80(clk_cpu), .clk_40(clk), .reset(dev_reset),
	.fpu_cs(fpu_sel), .cpu_as_n(cpu_as_n), .cpu_ds_n(cpu_ds_n), .cpu_rw(cpu_rw), .cpu_siz(cpu_siz),
	.cpu_addr(cpu_a[4:0]), .cpu_wdata(cpu_do),
	.fpu_rdata(fpu_rdata), .fpu_dsack0_n(fpu_dsack0_n), .fpu_dsack1_n(fpu_dsack1_n)
);
assign cpu_pin_di       = fpu_sel ? fpu_rdata : cpu_di;
assign cpu_pin_dsack0_n = fpu_sel ? fpu_dsack0_n : dsack0_n;
assign cpu_pin_dsack1_n = fpu_sel ? fpu_dsack1_n : dsack1_n;
`else
assign cpu_pin_di = cpu_di, cpu_pin_dsack0_n = dsack0_n, cpu_pin_dsack1_n = dsack1_n;
`endif

`ifdef FALCON_MC68030
// The MC68030 of the MacIIfx core (rtl/cpu/mc68030) in place of the AP68030:
// the same pins, clocked by clk and by clk_cpu at twice clk's rate, in phase
// (64 MHz).  cpu_ce stretches both.  It has its own prefetch, not Hatari's:
// no falcon_pipescan; the governor's hooks are there (docs/MC68030.md).
mc68030_top cpu
(
	.clk_80(clk_cpu), .clk_40(clk), .ce(cpu_ce),
	.a(cpu_a), .fc(cpu_fc), .siz(cpu_siz), .rw(cpu_rw), .rmc_n(cpu_rmc_n),
	.as_n(cpu_as_n), .ds_n(cpu_ds_n), .dben_n(cpu_dben_n), .ecs_n(cpu_ecs_n), .ocs_n(cpu_ocs_n),
	.ciout_n(cpu_ciout_n), .cbreq_n(cpu_cbreq_n), .bus_oe(cpu_bus_oe),
	.d_o(cpu_do), .d_oe(cpu_d_oe), .d_i(cpu_pin_di),
	.dsack0_n(cpu_pin_dsack0_n), .dsack1_n(cpu_pin_dsack1_n), .sterm_n(1'b1), .berr_n(berr_n), .halt_n(1'b1),
	.avec_n(avec_n), .ciin_n(ciin_n), .cback_n(1'b1),
	.br_n(cpu_br_n), .bg_n(cpu_bg_n), .bgack_n(cpu_bgack_n),
	.ipl_n(ipl_n), .ipend_n(cpu_ipend_n),
	.reset_n_i(~(reset | sv_busy)), .reset_n_oe(cpu_reset_oe),
	.cdis_n(1'b1), .mmudis_n(1'b1), .refill_n(cpu_refill_n), .status_n(cpu_status_n),
	.snoop_we(snoop_we), .snoop_addr({3'd0, snoop_addr}),
	.dbg_pc(dbg_pc), .dbg_sr(), .dbg_halted(cpu_halted),
	.tm_inst(cpu_inst), .tm_pop(cpu_tm_pop), .tm_md(cpu_tm_md),
	.retire_valid(), .retire_pc(), .retire_ir(), .retire_sr(), .retire_regs()
);
`else
ap030_top #(.USE_CE(1)) cpu
(
	.clk(clk), .ce(cpu_ce),
	.a(cpu_a), .fc(cpu_fc), .siz(cpu_siz), .rw(cpu_rw), .rmc_n(cpu_rmc_n),
	.as_n(cpu_as_n), .ds_n(cpu_ds_n), .dben_n(cpu_dben_n), .ecs_n(cpu_ecs_n), .ocs_n(cpu_ocs_n),
	.ciout_n(cpu_ciout_n), .cbreq_n(cpu_cbreq_n), .bus_oe(cpu_bus_oe),
	.d_o(cpu_do), .d_oe(cpu_d_oe), .d_i(cpu_pin_di),
	.dsack0_n(cpu_pin_dsack0_n), .dsack1_n(cpu_pin_dsack1_n), .sterm_n(1'b1), .berr_n(berr_n), .halt_n(1'b1),
	.avec_n(avec_n), .ciin_n(ciin_n), .cback_n(1'b1),
	.br_n(cpu_br_n), .bg_n(cpu_bg_n), .bgack_n(cpu_bgack_n),
	.ipl_n(ipl_n), .ipend_n(cpu_ipend_n),
	.reset_n_i(~(reset | sv_busy)), .reset_n_oe(cpu_reset_oe),
	.cdis_n(1'b1), .mmudis_n(1'b1), .refill_n(cpu_refill_n), .status_n(cpu_status_n),
	.dbg_pc(dbg_pc), .dbg_sr(), .dbg_state(), .dbg_inst(cpu_inst), .tm_pop(cpu_tm_pop), .tm_md(cpu_tm_md), .dbg_halted(cpu_halted),
	.tm_q(cpu_tm_q), .tm_qn(cpu_tm_qn), .tm_scan(cpu_tm_scan), .tm_flush(cpu_tm_flush),
	.fetch_stop_v(cpu_fetch_stop_v), .fetch_stop(cpu_fetch_stop),
	.fetch_scan_v(cpu_scan_v), .fetch_scan_to(cpu_scan_to),
	.dbg_vbr(), .dbg_cacr(), .dbg_cache_clear(),
	.snoop_we(snoop_we), .snoop_addr({3'd0, snoop_addr}), .nmi_vec_nocache(1'b0),
	.fetch_lazy(cpu_fmode)   // Falcon mode: Hatari's instruction prefetch
);
`endif

`else
// turbo only: the processor runs on every clock, no Falcon timing
assign cpu_ce = 1'b1, cpu_fmode = 1'b0, cpu_idle_tick = 1'b0, cpu_wbuf_busy = 1'b0, cpu_idle = 1'b0;
assign cpu_hold = 1'b0;
wire        cpu060_a_oe, cpu060_d_oe, cpu060_bb_oe, cpu060_rsto_n, cpu060_retire;
wire        cpu060_rw_n, cpu060_ts_n, cpu060_ta_n, cpu060_tea_n, cpu060_tci_n, cpu060_tbi_n, cpu060_avec_n;
wire        cpu060_bg_n, cpu060_bb_n_i, cpu060_btt_n_i, cpu060_ts_n_i, cpu060_snoop_n;
wire  [1:0] cpu060_siz, cpu060_tt, cpu060_tt_i;
wire  [2:0] cpu060_tm;
wire  [3:0] cpu060_bs_n;
wire [31:0] cpu060_a_i;
// the processor runs on clk_cpu with BCLK = CLK; falcon_cpubus060 crosses
// to clk (docs/CT60_MODE.md); its reset is released in clk_cpu and RSTO
// (the RESET instruction) comes back synchronised
wire cpu060_rst, cpu060_rsto_sys, cpu060_ciout_n;
assign cpu_reset_oe = cpu060_rsto_sys;
assign cpu_inst = cpu060_retire;
// the 030 bus names the bench traces: TM is the function code for normal
// accesses, acknowledge cycles (TT 11) are CPU space
assign cpu_as_n = cpu060_ts_n, cpu_bus_oe = cpu060_a_oe, cpu_rw = cpu060_rw_n, cpu_siz = cpu060_siz;
assign cpu_fc = (cpu060_tt == 2'b11) ? 3'd7 : cpu060_tm;
assign berr_n = cpu060_tea_n;
`ifdef FALCON_CPU040
wire        cpu040_mi_n, cpu040_rw_n_i;
wire  [1:0] cpu040_siz_i, cpu040_sc;
assign cpu060_bs_n = 4'b0000;
// (DC1_ATC off, the core's default: DC1's own ATC port is for 60 MHz)
// (DEBUG: the dbg_* outputs, only the simulation's PC trace and monitors use
// them on this path)
ap68040 #(.FPU_PIPE(0), .LOOP_PRED(0), .EARLY_RES(0), .DC1_ATC(0)
`ifdef VERILATOR
	, .DEBUG(1)
`endif
) cpu
(
	.clk(clk_cpu), .bclk_en(1'b1), .rsti_n(~cpu060_rst),
	.a_o(cpu_a), .a_oe(cpu060_a_oe), .a_i(cpu060_a_i), .ts_n_i(cpu060_ts_n_i), .rw_n_i(cpu040_rw_n_i),
	.siz_i(cpu040_siz_i), .tt_i(cpu060_tt_i), .sc(cpu040_sc), .mi_n(cpu040_mi_n), .ta_n_o(), .ta_oe(),
	.d_i(cpu_di), .d_o(cpu_do), .d_oe(cpu060_d_oe),
	.rw_n(cpu060_rw_n), .siz(cpu060_siz), .tt(cpu060_tt), .tm(cpu060_tm), .tln(), .upa(),
	.ciout_n(cpu060_ciout_n), .lock_n(), .locke_n(), .ts_n(cpu060_ts_n), .tip_n(),
	.ta_n(cpu060_ta_n), .tea_n(cpu060_tea_n), .tci_n(cpu060_tci_n), .tbi_n(cpu060_tbi_n),
	.ipl_n(cpu060_rst ? 3'b111 : ipl_n),   // the core synchronises IPL
	.avec_n(cpu060_avec_n),
	.br_n(), .bg_n(cpu060_bg_n), .bb_n_i(cpu060_bb_n_i), .bb_n_o(), .bb_oe(cpu060_bb_oe),
	.rsto_n(cpu060_rsto_n), .cdis_n(1'b1), .mdis_n(1'b1), .ic_self(1'b1), .ipend_n(cpu_ipend_n), .pst(),
	.dbg_pc(dbg_pc), .dbg_retire(cpu060_retire), .dbg_halted(cpu_halted)
);
`else
ap68060 #(.FPU_PIPE(0), .LOOP_PRED(0), .EARLY_RES(0)) cpu
(
	.clk(clk_cpu), .bclk_en(1'b1), .rsti_n(~cpu060_rst),
	.a_o(cpu_a), .a_oe(cpu060_a_oe), .a_i(cpu060_a_i), .ts_n_i(cpu060_ts_n_i), .tt_i(cpu060_tt_i), .snoop_n(cpu060_snoop_n),
	.d_i(cpu_di), .d_o(cpu_do), .d_oe(cpu060_d_oe),
	.rw_n(cpu060_rw_n), .siz(cpu060_siz), .bs_n(cpu060_bs_n), .tt(cpu060_tt), .tm(cpu060_tm), .tln(), .upa(),
	.ciout_n(cpu060_ciout_n), .lock_n(), .locke_n(), .lock_oe(), .ts_n(cpu060_ts_n), .tip_n(), .tip_oe(), .sas_n(), .sas_oe(),
	.ta_n(cpu060_ta_n), .tea_n(cpu060_tea_n), .tra_n(1'b1), .tci_n(cpu060_tci_n), .tbi_n(cpu060_tbi_n), .cla_n(1'b1),
	.ipl_n(cpu060_rst ? 3'b111 : ipl_n),   // at reset: no special bus modes (7.14); the core synchronises IPL
	.avec_n(cpu060_avec_n),
	.br_n(), .bg_n(cpu060_bg_n), .bgr_n(1'b1), .bb_n_i(cpu060_bb_n_i), .bb_n_o(), .bb_oe(cpu060_bb_oe),
	.btt_n_i(cpu060_btt_n_i), .btt_n_o(), .btt_oe(),
	.rsto_n(cpu060_rsto_n), .cdis_n(1'b1), .mdis_n(1'b1), .ic_self(1'b1), .ipend_n(cpu_ipend_n), .pst(),
	.dbg_pc(dbg_pc), .dbg_retire(cpu060_retire), .dbg_halted(cpu_halted)
);
`endif
`endif

//////////////////////////////////////////////////////////////////
//  Bus bridge
//////////////////////////////////////////////////////////////////

wire        cram_req, cram_we, cram_ack;
wire [28:2] cram_addr;
wire  [3:0] cram_be;
wire [31:0] cram_wdata, cram_rdata;
wire [63:0] cram_rdata64;
wire        cram_burst, cram_beat;   // the ap040/ap060 bridges' line read bursts
// the same port behind the CPU's line cache (falcon_l2), to falcon_memarb
wire        mram_req, mram_we, mram_ack, mram_burst, mram_beat;
wire [28:2] mram_addr;
wire  [3:0] mram_be;
wire [31:0] mram_wdata, mram_rdata;
wire [63:0] mram_rdata64;
wire        owr_we;
wire [23:3] owr_addr;

// device bus: the CPU bridge's, or the blitter's while it reaches I/O
wire        c_dev_cs, c_dev_stb, c_dev_we, c_dev_uds, c_dev_lds, dev_super, c_dev_vme, atw_lay4;
wire [23:1] c_dev_addr;
wire [15:0] c_dev_din;
wire        dev_cs, dev_stb, dev_we, dev_uds, dev_lds;
wire [23:1] dev_addr;
wire [15:0] dev_din;
reg  [15:0] dev_dout;
reg         dev_ack, dev_berr;

wire        iack_req;
wire  [2:0] iack_level;
reg         iack_done, iack_avec, iack_spur, iack_mfp;
reg   [7:0] iack_vector;
wire        cpu_cycle_done;

// coprocessor interface registers: the FPU bridge (docs/FPU_ARM.md)
wire        cp_req, cp_we, cp_ack, cp_berr;
wire  [2:0] cp_id;
wire  [4:0] cp_off;
wire  [1:0] cp_siz;
wire [31:0] cp_wdata, cp_rdata;

// the blitter's DMA port (its accesses also count in the CPU's Falcon time)
wire        blt_req, blt_we, blt_ack, blt_pace;
wire        atw_mreq, atw_mwe, atw_busy;
wire [21:3] atw_moff;
wire  [7:0] atw_mbe;
wire [63:0] atw_mwdata, atw_mrdata;
// the card's memory is in the 24-bit map at its own A24 address (falcon_cpubus)
wire [23:1] atw_maddr = {vme_sel == 3'd3 ? {2'b10, atw_moff[21]} + 3'b001 : vme_sel == 3'd1 ? 3'b110 : 3'b101, atw_moff[20:3], 2'b00};
wire        atw_on = vme_sel == 3'd1 || vme_sel == 3'd2 || vme_sel == 3'd3;
// or a Nova ET4000, whose video memory and shadow are in the 24-bit map too
wire        et4k_on = vme_sel == 3'd4;
wire        et_mreq, et_mwe;
wire [23:3] et_maddr;
wire  [7:0] et_mbe;
wire [63:0] et_mwdata;
wire        blit_br;
`ifdef FALCON_CPU060
wire        blit_bg;           // the blitter owns the bus (falcon_cpubus040/060 grants it)
`else
reg         blit_bg = 0;       // the blitter owns the bus
`endif
wire [23:1] blt_addr;
wire  [1:0] blt_be;
wire [15:0] blt_wdata, blt_rdata;

`ifndef FALCON_CPU060
falcon_cpubus cpubus
(
	.clk(clk), .reset(reset | sv_busy),
	.ram_mb(ram_mb), .ram_tos(ram_tos), .tt_mode(tt_mode), .ttram_sel(ttram_sel),
	.a(cpu_a), .fc(cpu_fc), .siz(cpu_siz), .rw(cpu_rw), .as_n(cpu_as_n), .ds_n(cpu_ds_n),
	.bus_oe(cpu_bus_oe), .d_o(cpu_do), .d_i(cpu_di),
	.dsack0_n(dsack0_n), .dsack1_n(dsack1_n), .berr_n(berr_n), .avec_n(avec_n), .ciin_n(ciin_n),
	.ram_req(cram_req), .ram_we(cram_we), .ram_addr(cram_addr), .ram_be(cram_be),
	.ram_wdata(cram_wdata), .ram_rdata(cram_rdata), .ram_ack(cram_ack),
	.dev_cs(c_dev_cs), .dev_stb(c_dev_stb), .dev_we(c_dev_we), .dev_addr(c_dev_addr),
	.dev_uds(c_dev_uds), .dev_lds(c_dev_lds), .dev_din(c_dev_din), .dev_dout(dev_dout),
	.dev_ack(dev_ack), .dev_berr(dev_berr), .dev_super(dev_super),
	.vme_card(atw_on || et4k_on), .vme_base(vme_sel == 3'd1), .vme_4mb(vme_sel == 3'd3), .vme_lay4(atw_lay4),
	.vme_et4k(et4k_on), .dev_vme(c_dev_vme),
	.iack_req(iack_req), .iack_level(iack_level), .iack_done(iack_done), .iack_avec(iack_avec),
	.iack_spur(iack_spur), .iack_vector(iack_vector),
	.cp_req(cp_req), .cp_we(cp_we), .cp_id(cp_id), .cp_off(cp_off), .cp_siz(cp_siz),
	.cp_wdata(cp_wdata), .cp_ack(cp_ack), .cp_berr(cp_berr), .cp_rdata(cp_rdata),
`ifdef FALCON_MC68882
	.cp_pins(1'b1),
`else
	.cp_pins(1'b0),
`endif
	.cycle_done(cpu_cycle_done),
	.fmode_in(!cpu_turbo && !tt_mode), .fmode(cpu_fmode), .cpu_ce(cpu_ce), .tpos(cpu_tpos),
	.inst(cpu_inst & cpu_ce), .hold(cpu_hold), .credit(cpu_credit), .wbuf_busy(cpu_wbuf_busy),
	.ram_rdata64(cram_rdata64), .snoop_we(snoop_we), .snoop_addr(snoop_addr),
	.buf_flush(ld_busy_arb | sv_busy), .iack_mfp(iack_mfp),
	.dispatch(cpu_inst), .tm_pop(cpu_tm_pop), .tm_md(cpu_tm_md),
	.idle(cpu_idle), .idle_tick(cpu_idle_tick), .back(cpu_back), .bus_lost(!cpu_bgack_n), .blit_acc(blt_ack & ~tt_mode), .blit_pace(blt_pace),
	.gov_idle(), .gov_back()
);

`else
assign cp_req = 1'b0, cp_we = 1'b0, cp_id = 3'd0, cp_off = 5'd0, cp_siz = 2'd0, cp_wdata = 32'd0;
`ifdef FALCON_CPU040
falcon_cpubus040 cpubus
(
	.clk(clk), .clk_cpu(clk_cpu), .reset(reset | sv_busy),
	.cpu_rst(cpu060_rst), .rsto(~cpu060_rsto_n), .rsto_sys(cpu060_rsto_sys),
	.ram_mb(ram_mb), .ram_tos(ram_tos), .fast_ram(fast_ram),
	.a(cpu_a), .a_oe(cpu060_a_oe), .d_o(cpu_do), .d_oe(cpu060_d_oe), .rw_n(cpu060_rw_n), .siz(cpu060_siz),
	.tt(cpu060_tt), .tm(cpu060_tm), .ts_n(cpu060_ts_n), .ciout_n(cpu060_ciout_n), .bb_oe(cpu060_bb_oe),
	.avm_address(fr_address), .avm_burstcount(fr_burstcount), .avm_read(fr_read), .avm_write(fr_write),
	.avm_writedata(fr_writedata), .avm_byteenable(fr_byteenable), .avm_waitrequest(fr_waitrequest),
	.avm_readdata(fr_readdata), .avm_readdatavalid(fr_readdatavalid),
	.d_i(cpu_di), .ta_n(cpu060_ta_n), .tea_n(cpu060_tea_n), .tci_n(cpu060_tci_n), .tbi_n(cpu060_tbi_n),
	.avec_n(cpu060_avec_n), .bg_n(cpu060_bg_n), .bb_n_i(cpu060_bb_n_i),
	.a_i(cpu060_a_i), .ts_n_i(cpu060_ts_n_i), .rw_n_i(cpu040_rw_n_i), .siz_i(cpu040_siz_i),
	.tt_i(cpu060_tt_i), .sc(cpu040_sc), .mi_n(cpu040_mi_n),
	.ram_req(cram_req), .ram_we(cram_we), .ram_addr(cram_addr[27:2]), .ram_be(cram_be),
	.ram_wdata(cram_wdata), .ram_rdata(cram_rdata), .ram_rdata64(cram_rdata64), .ram_ack(cram_ack),
	.ram_burst(cram_burst), .ram_beat(cram_beat), .owr_we(owr_we), .owr_addr(owr_addr),
	.dev_cs(c_dev_cs), .dev_stb(c_dev_stb), .dev_we(c_dev_we), .dev_addr(c_dev_addr),
	.dev_uds(c_dev_uds), .dev_lds(c_dev_lds), .dev_din(c_dev_din), .dev_dout(dev_dout),
	.dev_ack(dev_ack), .dev_berr(dev_berr), .dev_super(dev_super),
	.iack_req(iack_req), .iack_level(iack_level), .iack_done(iack_done), .iack_avec(iack_avec),
	.iack_spur(iack_spur), .iack_vector(iack_vector),
	.snoop_we(snoop_we), .snoop_addr(snoop_addr[23:0]), .snoop_hold(snoop_hold), .blit_br(blit_br), .blit_bg(blit_bg),
	.cycle_done(cpu_cycle_done)
);
`else
falcon_cpubus060 cpubus
(
	.clk(clk), .clk_cpu(clk_cpu), .reset(reset | sv_busy),
	.cpu_rst(cpu060_rst), .rsto(~cpu060_rsto_n), .rsto_sys(cpu060_rsto_sys),
	.ram_mb(ram_mb), .ram_tos(ram_tos), .fast_ram(fast_ram),
	.a(cpu_a), .a_oe(cpu060_a_oe), .d_o(cpu_do), .d_oe(cpu060_d_oe), .rw_n(cpu060_rw_n), .siz(cpu060_siz),
	.bs_n(cpu060_bs_n), .tt(cpu060_tt), .tm(cpu060_tm), .ts_n(cpu060_ts_n), .ciout_n(cpu060_ciout_n), .bb_oe(cpu060_bb_oe),
	.avm_address(fr_address), .avm_burstcount(fr_burstcount), .avm_read(fr_read), .avm_write(fr_write),
	.avm_writedata(fr_writedata), .avm_byteenable(fr_byteenable), .avm_waitrequest(fr_waitrequest),
	.avm_readdata(fr_readdata), .avm_readdatavalid(fr_readdatavalid),
	.d_i(cpu_di), .ta_n(cpu060_ta_n), .tea_n(cpu060_tea_n), .tci_n(cpu060_tci_n), .tbi_n(cpu060_tbi_n),
	.avec_n(cpu060_avec_n), .bg_n(cpu060_bg_n), .bb_n_i(cpu060_bb_n_i), .btt_n_i(cpu060_btt_n_i),
	.a_i(cpu060_a_i), .ts_n_i(cpu060_ts_n_i), .tt_i(cpu060_tt_i), .snoop_n(cpu060_snoop_n),
	.ram_req(cram_req), .ram_we(cram_we), .ram_addr(cram_addr[27:2]), .ram_be(cram_be),
	.ram_wdata(cram_wdata), .ram_rdata(cram_rdata), .ram_rdata64(cram_rdata64), .ram_ack(cram_ack),
	.ram_burst(cram_burst), .ram_beat(cram_beat), .owr_we(owr_we), .owr_addr(owr_addr),
	.dev_cs(c_dev_cs), .dev_stb(c_dev_stb), .dev_we(c_dev_we), .dev_addr(c_dev_addr),
	.dev_uds(c_dev_uds), .dev_lds(c_dev_lds), .dev_din(c_dev_din), .dev_dout(dev_dout),
	.dev_ack(dev_ack), .dev_berr(dev_berr), .dev_super(dev_super),
	.iack_req(iack_req), .iack_level(iack_level), .iack_done(iack_done), .iack_avec(iack_avec),
	.iack_spur(iack_spur), .iack_vector(iack_vector),
	.snoop_we(snoop_we), .snoop_addr(snoop_addr[23:0]), .snoop_hold(snoop_hold), .blit_br(blit_br), .blit_bg(blit_bg),
	.cycle_done(cpu_cycle_done)
);
`endif
`endif


//////////////////////////////////////////////////////////////////
//  Memory arbiter
//////////////////////////////////////////////////////////////////

wire        vid_req, vid_ack, vid_valid;
wire [23:3] vid_addr;
wire [63:0] vid_data;

wire        snd_req, snd_we, snd_ack;
wire [23:1] snd_addr;
wire  [1:0] snd_be;
wire [15:0] snd_wdata, snd_rdata;

wire        fdc_dreq, fdc_dwe, fdc_dack;
wire [23:1] fdc_daddr;
wire  [1:0] fdc_dbe;
wire [15:0] fdc_dwdata, fdc_drdata;

// the disk DMA port (memarb d1): the ST DMA chip, and in TT mode the SCSI DMA too
wire        ttd_req, ttd_we;
wire [28:1] ttd_addr;
wire  [1:0] ttd_be;
wire [15:0] ttd_wdata;
wire        d1_ack, d1_bad;
reg         d1_busy, d1_tt;
always @(posedge clk) begin
	if (reset) d1_busy <= 0;
	else if (!d1_busy) begin
		if (fdc_dreq)     begin d1_busy <= 1; d1_tt <= 0; end
		else if (ttd_req) begin d1_busy <= 1; d1_tt <= 1; end
	end
	else if (d1_ack) d1_busy <= 0;
end
wire d1_req = d1_busy && (d1_tt ? ttd_req : fdc_dreq);
assign fdc_dack = d1_ack && d1_busy && !d1_tt;
wire   ttd_ack  = d1_ack && d1_busy &&  d1_tt;
wire [28:0] tt_top = !tt_mode ? 29'd0 : ttram_sel == 2'd1 ? 29'h5000000 : ttram_sel == 2'd2 ? 29'h9000000 :
                     ttram_sel == 2'd3 ? 29'h11000000 : 29'd0;

// The blitter's accesses to the IDE and I/O areas go to the devices
// (Hatari's blitter uses get_word/put_word, which reach the I/O handlers):
// one device-bus cycle per word while the blitter owns the bus.  A bus
// error there reads $0000 and drops the write (STMemory_DMA_*Word).
wire        blt_io = (blt_addr[23:16] == 8'hF0) || (blt_addr[23:15] == 9'h1FF);
wire        mblt_ack;
wire [15:0] mblt_rdata;
reg         bd_cs = 0, bd_stb = 0, bd_ack = 0;
reg  [15:0] bd_rdata;
reg   [9:0] bd_tmo;
always @(posedge clk) begin
	bd_stb <= 0;
	bd_ack <= 0;
	if (reset) bd_cs <= 0;
	else if (!bd_cs) begin
		// the request is still up on the clock of the acknowledge
		if (blt_req && blt_io && !bd_ack) begin bd_cs <= 1; bd_stb <= 1; bd_tmo <= 0; end
	end
	else begin
		bd_tmo <= bd_tmo + 1'd1;
		if (dev_berr || bd_tmo == 10'h3FF) begin bd_cs <= 0; bd_ack <= 1; bd_rdata <= 16'h0000; end
		else if (dev_ack)                 begin bd_cs <= 0; bd_ack <= 1; bd_rdata <= dev_dout; end
	end
end
assign blt_ack   = mblt_ack | bd_ack;
assign blt_rdata = bd_ack ? bd_rdata : mblt_rdata;

assign dev_cs   = bd_cs ? 1'b1      : c_dev_cs;
assign dev_stb  = bd_cs ? bd_stb    : c_dev_stb;
assign dev_we   = bd_cs ? blt_we    : c_dev_we;
assign dev_addr = bd_cs ? blt_addr  : c_dev_addr;
assign dev_uds  = bd_cs ? blt_be[1] : c_dev_uds;
assign dev_lds  = bd_cs ? blt_be[0] : c_dev_lds;
assign dev_din  = bd_cs ? blt_wdata : c_dev_din;

//////////////////////////////////////////////////////////////////
//  RAM TOS system variables (Hatari STMemory_SetDefaultConfig)
//
//  A RAM TOS (TOS 4.92) skips memory sizing and trusts the system
//  variables the TOS that loaded it left behind.  When cold reset ends
//  with a RAM TOS loaded, write them as Hatari does for a Falcon: the
//  memvalid magics, no TT-RAM, phystop = end of ST-RAM and memtop 32 KB
//  below it.  The CPU stays in reset until the 28 bytes are written.
//
//  A TT's ROM TOS does the opposite: it sizes memory unless the magics
//  say it already has, and the Falcon's warm start bit ($FF8007) is not
//  there to overrule them.  The RAM is DDR3 and keeps what the core loaded
//  before left in it -- TOS 4.04's magics after the Falcon core, and TOS
//  3.06 then stops at its logo -- so a cold reset of the TT clears the
//  magics and the reset vector's (resvalid), as power on does.
//////////////////////////////////////////////////////////////////

reg        sv_busy = 0;
reg        sv_wr;
reg  [4:0] sv_idx;
reg        sv_wait;
reg        cold_d;
wire [23:0] phys_top = {ram_mb, 20'd0};
wire [23:0] mem_top  = phys_top - 24'h8000;

wire       sv_clear = tt_mode && !ram_tos;
reg [23:0] sv_addr;
reg  [7:0] sv_data;
always @* begin : sv_table
	reg [31:0] v; reg [11:0] a;
	case (sv_idx[4:2])
		3'd0: begin a = 12'h420; v = 32'h752019F3; end   // memvalid
		3'd1: begin a = 12'h43A; v = 32'h237698AA; end   // memval2
		3'd2: begin a = 12'h51A; v = 32'h5555AAAA; end   // memval3
		3'd3: begin a = 12'h5A4; v = 32'h00000000; end   // ramtop: no TT-RAM
		3'd4: begin a = 12'h5A8; v = 32'h1357BD13; end   // ramvalid
		3'd5: begin a = 12'h42E; v = {8'd0, phys_top}; end // phystop
		3'd6: begin a = 12'h436; v = {8'd0, mem_top}; end // memtop
		default: begin a = 12'h426; v = 32'h00000000; end  // resvalid (the TT's clearing only)
	endcase
	sv_addr = {12'd0, a} + sv_idx[1:0];
	sv_data = sv_clear ? 8'h00 : v[31 - 8 * sv_idx[1:0] -: 8];
end

always @(posedge clk) begin
	cold_d <= cold_reset;
	sv_wr  <= 0;
	if (cold_d && !cold_reset && (ram_tos || tt_mode)) begin
		sv_busy <= 1; sv_idx <= 0; sv_wait <= 0;
	end
	else if (sv_busy) begin
		if (sv_wait) sv_wait <= 0;                 // the arbiter shows busy one clock later
		else if (!ld_busy_arb && !sv_wr) begin
			sv_wr   <= 1;
			sv_wait <= 1;
			if (sv_idx == (sv_clear ? 5'd31 : 5'd27)) sv_busy <= 0;
			else sv_idx <= sv_idx + 1'd1;
		end
	end
end
reg [23:0] sv_addr_q;
reg  [7:0] sv_data_q;
always @(posedge clk) if (!sv_wr) begin sv_addr_q <= sv_addr; sv_data_q <= sv_data; end

// the arbiter's d3 port: the FPU bridge's HPS mailbox, or in a measurement
// build the mailbox latency probe (the bridge then never sees the ARM
// service, so there is no FPU)
wire        d3_req, d3_we, d3_ack;
wire [23:1] d3_addr;
wire  [1:0] d3_be;
wire [15:0] d3_wdata, d3_rdata;
wire        fpu_present;
assign      fpu_ok = fpu_present;
// shared by three masters: p3 (the FPU bridge or the probe), the SCSI DaynaPORT's rings
// and the printer port's ring
wire        p3_req, p3_we, p3_ack;
wire [23:1] p3_addr;
wire  [1:0] p3_be;
wire [15:0] p3_wdata;
wire        net_req, net_we, net_ack;
wire [23:1] net_addr;
wire [15:0] net_wdata;
wire        lpt_req, lpt_we, lpt_ack;
wire        slm_req, slm_we, slm_ack;
wire [23:1] slm_addr;
wire [15:0] slm_wdata;
wire [23:1] lpt_addr;
wire [15:0] lpt_wdata;
reg         d3_busy = 1'b0, d3_net = 1'b0, d3_lpt = 1'b0, d3_slm = 1'b0;
always @(posedge clk) begin
	if (por) d3_busy <= 1'b0;
	else if (!d3_busy) begin
		if (p3_req) begin d3_busy <= 1'b1; d3_net <= 1'b0; d3_lpt <= 1'b0; d3_slm <= 1'b0; end
		else if (net_req) begin d3_busy <= 1'b1; d3_net <= 1'b1; d3_lpt <= 1'b0; d3_slm <= 1'b0; end
		else if (lpt_req) begin d3_busy <= 1'b1; d3_net <= 1'b0; d3_lpt <= 1'b1; d3_slm <= 1'b0; end
		else if (slm_req) begin d3_busy <= 1'b1; d3_net <= 1'b0; d3_lpt <= 1'b0; d3_slm <= 1'b1; end
	end else if (d3_ack) d3_busy <= 1'b0;
end
assign d3_req   = d3_busy & (d3_slm ? slm_req : d3_lpt ? lpt_req : d3_net ? net_req : p3_req);
assign d3_we    = d3_slm ? slm_we : d3_lpt ? lpt_we : d3_net ? net_we : p3_we;
assign d3_addr  = d3_slm ? slm_addr : d3_lpt ? lpt_addr : d3_net ? net_addr : p3_addr;
assign d3_be    = (d3_slm | d3_lpt | d3_net) ? 2'b11 : p3_be;
assign d3_wdata = d3_slm ? slm_wdata : d3_lpt ? lpt_wdata : d3_net ? net_wdata : p3_wdata;
assign p3_ack   = d3_ack & ~d3_net & ~d3_lpt & ~d3_slm;
assign net_ack  = d3_ack & d3_net;
assign lpt_ack  = d3_ack & d3_lpt;
assign slm_ack  = d3_ack & d3_slm;

`ifdef FALCON_MBOX_TEST
falcon_mbox_test #(.CLK_HZ(CLK_HZ)) mbox_test
(
	.clk(clk), .reset(por),
	.dma_req(p3_req), .dma_we(p3_we), .dma_addr(p3_addr), .dma_be(p3_be),
	.dma_wdata(p3_wdata), .dma_rdata(d3_rdata), .dma_ack(p3_ack)
);
`endif

`ifdef FALCON_NO_FPU
// no FPU: every coprocessor cycle ends in BERR (F-line), as before the bridge
reg cp_ack_r;
always @(posedge clk) cp_ack_r <= cp_req;
assign cp_ack = cp_ack_r, cp_berr = 1'b1, cp_rdata = 32'hFFFF_FFFF;
`ifdef FALCON_MC68882
assign fpu_present = 1'b1;     // the FPU is on the processor's pins; other CpIDs: BERR
`else
assign fpu_present = 1'b0;
`endif
`ifndef FALCON_MBOX_TEST
assign p3_req = 1'b0, p3_we = 1'b0, p3_addr = 23'd0, p3_be = 2'b00, p3_wdata = 16'd0;
`endif
`else
falcon_fpu_bridge #(.CLK_HZ(CLK_HZ)) fpu
(
	.clk(clk), .reset(dev_reset), .por(por),
	.cp_req(cp_req), .cp_we(cp_we), .cp_id(cp_id), .cp_off(cp_off), .cp_siz(cp_siz),
	.cp_wdata(cp_wdata), .cp_ack(cp_ack), .cp_berr(cp_berr), .cp_rdata(cp_rdata),
`ifdef FALCON_MBOX_TEST
	.dma_req(), .dma_we(), .dma_addr(), .dma_be(), .dma_wdata(), .dma_rdata(16'd0), .dma_ack(1'b0),
`else
	.dma_req(p3_req), .dma_we(p3_we), .dma_addr(p3_addr), .dma_be(p3_be),
	.dma_wdata(p3_wdata), .dma_rdata(d3_rdata), .dma_ack(p3_ack),
`endif
	.present(fpu_present)
);
`endif

`ifndef FALCON_CPU060
// the CPU's line cache in block RAM (Falcon mode; turbo passes straight through)
falcon_l2 l2
(
	.clk(clk), .reset(reset), .en(cpu_fmode),
	.c_req(cram_req), .c_we(cram_we), .c_addr(cram_addr), .c_be(cram_be), .c_wdata(cram_wdata),
	.c_rdata(cram_rdata), .c_rdata64(cram_rdata64), .c_ack(cram_ack),
	.m_req(mram_req), .m_we(mram_we), .m_addr(mram_addr), .m_be(mram_be), .m_wdata(mram_wdata),
	.m_burst(mram_burst), .m_rdata(mram_rdata), .m_rdata64(mram_rdata64), .m_beat(mram_beat), .m_ack(mram_ack),
	.owr_we(owr_we), .owr_addr(owr_addr)
);
`else
assign cram_addr[28] = 1'b0;   // the 040/060 bridges: the Falcon's 24-bit space (no TT-RAM)
assign mram_req = cram_req, mram_we = cram_we, mram_addr = cram_addr, mram_be = cram_be, mram_wdata = cram_wdata, mram_burst = cram_burst;
assign cram_rdata = mram_rdata, cram_rdata64 = mram_rdata64, cram_ack = mram_ack, cram_beat = mram_beat;
`endif

// falcon_memarb's DDR3 port: straight out, or (ap060) shared with the
// processor's Fast RAM port through falcon_ddr_arb, Fast RAM first
wire        ma_busy, ma_dout_ready, ma_rd, ma_we;
wire  [7:0] ma_burstcnt, ma_be;
wire [28:0] ma_addr;
wire [63:0] ma_dout, ma_din;
wire [28:0] fr_address;
wire  [7:0] fr_burstcount, fr_byteenable;
wire        fr_read, fr_write, fr_waitrequest, fr_readdatavalid;
wire [63:0] fr_writedata, fr_readdata;
`ifdef FALCON_CPU060
falcon_ddr_arb ddr_arb
(
	.clk(clk), .reset(1'b0),
	.m0_address(fr_address), .m0_burstcount(fr_burstcount), .m0_read(fr_read), .m0_write(fr_write),
	.m0_writedata(fr_writedata), .m0_byteenable(fr_byteenable), .m0_waitrequest(fr_waitrequest),
	.m0_readdata(fr_readdata), .m0_readdatavalid(fr_readdatavalid),
	.m1_address(ma_addr), .m1_burstcount(ma_burstcnt), .m1_read(ma_rd), .m1_write(ma_we),
	.m1_writedata(ma_din), .m1_byteenable(ma_be), .m1_waitrequest(ma_busy),
	.m1_readdata(ma_dout), .m1_readdatavalid(ma_dout_ready),
	.s_address(DDRAM_ADDR), .s_burstcount(DDRAM_BURSTCNT), .s_read(DDRAM_RD), .s_write(DDRAM_WE),
	.s_writedata(DDRAM_DIN), .s_byteenable(DDRAM_BE), .s_waitrequest(DDRAM_BUSY),
	.s_readdata(DDRAM_DOUT), .s_readdatavalid(DDRAM_DOUT_READY)
);
`else
assign DDRAM_ADDR = ma_addr, DDRAM_BURSTCNT = ma_burstcnt, DDRAM_RD = ma_rd, DDRAM_WE = ma_we;
assign DDRAM_DIN = ma_din, DDRAM_BE = ma_be;
assign ma_busy = DDRAM_BUSY, ma_dout = DDRAM_DOUT, ma_dout_ready = DDRAM_DOUT_READY;
assign fr_waitrequest = 1'b1, fr_readdata = 64'd0, fr_readdatavalid = 1'b0;
`endif
falcon_memarb #(.TT(TT)) memarb
(
	.clk(clk), .reset(por), .ram_mb(ram_mb), .tt_top(tt_top),
	.vid_req(vid_req), .vid_addr(vid_addr), .vid_ack(vid_ack), .vid_data(vid_data), .vid_valid(vid_valid),
	.ld_wr(ld_wr | sv_wr), .ld_addr(sv_wr ? sv_addr_q : ld_addr), .ld_data(sv_wr ? sv_data_q : ld_data), .ld_busy(ld_busy_arb),
	.d0_req(snd_req), .d0_we(snd_we), .d0_addr(snd_addr), .d0_be(snd_be), .d0_wdata(snd_wdata),
	.d0_rdata(snd_rdata), .d0_ack(snd_ack),
	.d1_req(d1_req), .d1_we(d1_tt ? ttd_we : fdc_dwe), .d1_addr(d1_tt ? ttd_addr : {5'd0, fdc_daddr}),
	.d1_be(d1_tt ? ttd_be : fdc_dbe), .d1_wdata(d1_tt ? ttd_wdata : fdc_dwdata),
	.d1_rdata(fdc_drdata), .d1_ack(d1_ack), .d1_bad(d1_bad),
	// d2 is the blitter's; a TT has none, and the VME card's 2D engine takes it
	.d2_req(tt_mode ? (et4k_on ? et_mreq : atw_mreq) : blt_req & ~blt_io),
	.d2_we(tt_mode ? (et4k_on ? et_mwe : atw_mwe) : blt_we),
	.d2_addr(tt_mode ? (et4k_on ? {et_maddr, 2'b00} : atw_maddr) : blt_addr), .d2_be(blt_be), .d2_wdata(blt_wdata),
	.d2_wide(tt_mode), .d2_wdata64(et4k_on ? et_mwdata : atw_mwdata), .d2_be8(et4k_on ? et_mbe : atw_mbe),
	.d2_rdata64(atw_mrdata),
	.d2_rdata(mblt_rdata), .d2_ack(mblt_ack), .d2_hold(tt_mode ? (et4k_on | atw_busy) : blit_bg), .d2_vme(tt_mode),
	.d3_req(d3_req), .d3_we(d3_we), .d3_addr(d3_addr), .d3_be(d3_be), .d3_wdata(d3_wdata),
	.d3_rdata(d3_rdata), .d3_ack(d3_ack),
	.cpu_req(mram_req), .cpu_we(mram_we), .cpu_addr(mram_addr), .cpu_be(mram_be),
	.cpu_wdata(mram_wdata), .cpu_rdata(mram_rdata), .cpu_rdata64(mram_rdata64), .cpu_ack(mram_ack),
	.cpu_burst(mram_burst), .cpu_beat(mram_beat), .owr_we(owr_we), .owr_addr(owr_addr),
	.snoop_we(snoop_we), .snoop_addr(snoop_addr), .snoop_hold(snoop_hold),
	.DDRAM_BUSY(ma_busy), .DDRAM_BURSTCNT(ma_burstcnt), .DDRAM_ADDR(ma_addr),
	.DDRAM_DOUT(ma_dout), .DDRAM_DOUT_READY(ma_dout_ready), .DDRAM_RD(ma_rd),
	.DDRAM_DIN(ma_din), .DDRAM_BE(ma_be), .DDRAM_WE(ma_we)
);

//////////////////////////////////////////////////////////////////
//  Address decode (ioMemTabFalcon.c)
//////////////////////////////////////////////////////////////////

wire        falcon_bus;      // $FF8007 bit 5: 1 = Falcon bus (more bus errors)
wire        dev_vme = c_dev_vme && !bd_cs;       // a cycle for the VME card: none of the selects below
wire [23:0] da = dev_vme ? 24'd0 : {dev_addr, 1'b0};

wire sel_ide     = (da[23:6]  == 18'h3C000);                   // F00000-F0003F
wire sel_combel  = ((da[23:4] == 20'hFF800) &&                 // FF8000/1, FF8006/7, FF800C/D; the
                    (da[3:0] == 4'h0 || da[3:0] == 4'h6 ||     // holes between them are void only in
                     da[3:0] == 4'hC)) ||                      // the STE-compatible bus mode
                   (da[23:2]  == 22'h3FE480) ||                // FF9200-FF9203
                   (da[23:3]  == 21'h1FF242) ||                // FF9210-FF9217
                   (da[23:2]  == 22'h3FE488);                  // FF9220-FF9223
wire sel_videl   = (da[23:8]  == 16'hFF82) && (da[7:0] < 8'hC4) && (!tt_mode || da[7:4] == 4'h0);  // FF8200-FF82C3 (TT: FF8200-FF820F)
wire sel_ttvid   = tt_mode && ((da[23:6] == 18'h3FE09) || (da[23:9] == 15'h7FC2));  // FF8240-FF827F, FF8400-FF85FF: TT shifter
wire sel_pal     = !tt_mode && (da[23:10] == 14'h3FE6);        // FF9800-FF9BFF
wire sel_fdc     = (da[23:4]  == 20'hFF860) && (da[3:2] != 2'b00); // FF8604-FF860F
wire sel_psg     = (da[23:2]  == 22'h3FE200);                  // FF8800-FF8803
wire sel_xbar    = (da[23:8]  == 16'hFF89) && (da[7:0] < 8'h44);  // FF8900-FF8943
wire sel_nvram   = (da[23:2]  == 22'h3FE258);                  // FF8960-FF8963
wire sel_blit    = !tt_mode && (da[23:6] == 18'h3FE28);                  // FF8A00-FF8A3F
wire sel_scc     = (da[23:3]  == 21'h1FF190);                  // FF8C80-FF8C87
wire sel_dsp     = !tt_mode && (da[23:3] == 21'h1FF440);                 // FFA200-FFA207
wire sel_mfp     = (da[23:6]  == 18'h3FFE8) && (da[5:0] < 6'h30); // FFFA00-FFFA2F
wire sel_mfp2    = tt_mode && (da[23:6] == 18'h3FFEA) && (da[5:0] < 6'h30); // FFFA80-FFFAAF, TT only
wire sel_scu     = tt_mode && (da[23:4] == 20'hFF8E0);         // FF8E00-FF8E0F, TT only
wire sel_ttdma   = tt_mode && (da[23:5] == 19'h7FC38);         // FF8700-FF871F, TT only
wire sel_ttscsi  = tt_mode && (da[23:4] == 20'hFF878);         // FF8780-FF878F, TT only
wire sel_sccdma  = tt_mode && (da[23:5] == 19'h7FC60);         // FF8C00-FF8C1F: SCC DMA registers, TT only
wire sel_ttvoid  = tt_mode && (da[23:3] == 21'h1FF191);        // FF8C88-FF8C8F: no bus error on a TT
wire sel_acia    = (da[23:3]  == 21'h1FFF80);                  // FFFC00-FFFC07
`ifdef FALCON_CPU060
wire sel_tstat   = 1'b0;                                          // no timing counters: bus error
`else
wire sel_tstat   = tstat_en && (da[23:5] == 19'h7FF80);        // FFF000-FFF01F, OSD option (bus error otherwise)
`endif

// addresses that read as $FF/write nothing instead of bus erroring
// (IoMem_FixVoidAccessForCompatibleFalcon in the STE-compatible bus mode,
// plus the "No bus error here" entries that exist in both modes)
function in_rng;
	input [23:0] x, lo, hi;
	in_rng = (x >= lo) && (x <= hi);
endfunction
wire void_always = in_rng(da, 24'hFFFF82, 24'hFFFF83);
wire void_compat = in_rng(da, 24'hFF8002, 24'hFF8005) || in_rng(da, 24'hFF8008, 24'hFF800B) ||
                   in_rng(da, 24'hFF800E, 24'hFF805F) || in_rng(da, 24'hFF8064, 24'hFF81FF) ||
                   in_rng(da, 24'hFF82C4, 24'hFF83FF) || in_rng(da, 24'hFF8804, 24'hFF88FF) ||
                   in_rng(da, 24'hFF8964, 24'hFF896F) || in_rng(da, 24'hFF8C00, 24'hFF8C7F) ||
                   in_rng(da, 24'hFF8C88, 24'hFF8CFF) || in_rng(da, 24'hFF9000, 24'hFF91FF) ||
                   in_rng(da, 24'hFF9204, 24'hFF920F) || in_rng(da, 24'hFF9218, 24'hFF921F) ||
                   in_rng(da, 24'hFF9224, 24'hFF97FF) || in_rng(da, 24'hFF9C00, 24'hFF9FFF);
// STE-compatible mode only (IoMemTabFalc_Compatible_*): byte accesses to
// $FF8560, $FF8564, $FFC020/1, $FFD020, $FFD420 and $FFD425 (uds = even
// byte, lds = odd byte), word accesses to $FFD074, $FFD520 and $FFD530
wire is_byte     = dev_uds ^ dev_lds;
wire void_cbyte  = is_byte && (((da == 24'hFF8560 || da == 24'hFF8564 || da == 24'hFFD020 ||
                                 da == 24'hFFD420) && dev_uds) ||
                               (da == 24'hFFD424 && dev_lds) || (da == 24'hFFC020));
wire void_cword  = !is_byte && (da == 24'hFFD074 || da == 24'hFFD520 || da == 24'hFFD530);
wire sel_void    = void_always || (!falcon_bus && (void_compat || void_cbyte || void_cword));

// per-device bus signals
wire [15:0] ide_dout, combel_dout, videl_dout, fdc_dout, psg_dout, xbar_dout, nvram_dout;
wire [15:0] blit_dout, dsp_dout, mfp_dout, mfp2_dout, acia_dout, tstat_dout, ttdma_dout;
wire        ide_ack, combel_ack, videl_ack, fdc_ack, psg_ack, xbar_ack, nvram_ack;
wire        blit_ack, dsp_ack, mfp_ack, mfp2_ack, acia_ack, tstat_ack, ttdma_ack;
wire  [7:0] ttscsi_dout;

// TT: the SCC DMA's registers, stored only (as Hatari: no SCC DMA transfers are made).
// $FF8C01-07 address, $FF8C09-0F count (odd bytes; the even ones read 0), $FF8C10-13
// residue, $FF8C14 control (reads 0), $FF8C16-1F read 0
reg  [7:0] sccdma_r [0:9];       // address 3..0, count 3..0, then residue words as bytes below
reg [31:0] sccdma_res;
reg [15:0] sccdma_dout;
wire [4:1] sccdma_a = dev_addr[4:1];
always @* begin
	sccdma_dout = 16'h0000;
	if (sccdma_a < 4'd8)       sccdma_dout[7:0] = sccdma_r[sccdma_a];
	else if (sccdma_a == 4'd8) sccdma_dout = sccdma_res[31:16];
	else if (sccdma_a == 4'd9) sccdma_dout = sccdma_res[15:0];
end
always @(posedge clk) if (dev_stb && sel_sccdma && dev_we) begin
	if (sccdma_a < 4'd8 && dev_lds) sccdma_r[sccdma_a] <= dev_din[7:0];
	if (sccdma_a == 4'd8) begin if (dev_uds) sccdma_res[31:24] <= dev_din[15:8]; if (dev_lds) sccdma_res[23:16] <= dev_din[7:0]; end
	if (sccdma_a == 4'd9) begin if (dev_uds) sccdma_res[15:8]  <= dev_din[15:8]; if (dev_lds) sccdma_res[7:0]   <= dev_din[7:0]; end
end
wire [15:0] ttvid_dout;
wire        ttvid_ack;
wire        xbar_berr, fdc_berr;
wire  [7:0] scc_dout;

// TT: a write to an MFP or the SCU ends only once its change to the interrupt request has
// reached the processor's interrupt level (the request a clock later, then the IPL
// synchroniser's two samples), as the real chips' slow cycles see to.  Otherwise an IPL
// lowered right after masking acknowledges a level 6 that has gone: ASV's splvm (IPL 6,
// both IMRs zeroed, IPL 5) then takes a spurious interrupt and panics.
wire       irqw_sel = tt_mode && dev_we && (sel_mfp || sel_mfp2 || sel_scu);
reg  [7:0] irqw_dly;
always @(posedge clk) irqw_dly <= reset ? 8'd0 : {irqw_dly[6:0], dev_stb && irqw_sel};

always @* begin
	dev_dout = 16'hFFFF;
	dev_ack  = 0;
	dev_berr = 0;
	if (dev_cs) begin
		if      (dev_vme)    begin dev_dout = et4k_on ? et_dout : atw_dout; dev_ack = et4k_on ? et_ack : atw_ack; end
		else if (sel_ide)    begin dev_dout = ide_dout;    dev_ack = ide_ack;    end
		else if (sel_combel) begin dev_dout = combel_dout; dev_ack = combel_ack; end
		else if (sel_ttvid)  begin dev_dout = ttvid_dout;  dev_ack = ttvid_ack;  end
		else if (sel_videl || sel_pal) begin dev_dout = videl_dout; dev_ack = videl_ack; end
		else if (sel_fdc)    begin dev_dout = fdc_dout;    dev_ack = fdc_ack;    dev_berr = fdc_berr; end
		else if (sel_psg)    begin dev_dout = psg_dout;    dev_ack = psg_ack;    end
		else if (sel_xbar)   begin dev_dout = xbar_dout;   dev_ack = xbar_ack;   dev_berr = xbar_berr; end
		else if (sel_nvram)  begin dev_dout = nvram_dout;  dev_ack = nvram_ack;  end
		else if (sel_blit)   begin dev_dout = blit_dout;   dev_ack = blit_ack;   end
		else if (sel_scc)    begin dev_dout = {scc_dout, scc_dout}; dev_ack = dev_stb; end   // both lanes, as Hatari
		else if (sel_dsp)    begin dev_dout = dsp_dout;    dev_ack = dsp_ack;    end
		else if (sel_mfp)    begin dev_dout = mfp_dout;    dev_ack = irqw_sel ? irqw_dly[7] : mfp_ack;  end
		else if (sel_mfp2)   begin dev_dout = mfp2_dout;   dev_ack = irqw_sel ? irqw_dly[7] : mfp2_ack; end
		else if (sel_scu)    begin dev_dout = {8'hFF, scu_dout}; dev_ack = irqw_sel ? irqw_dly[7] : dev_stb; end
		else if (sel_ttdma)  begin dev_dout = ttdma_dout;  dev_ack = ttdma_ack;  end
		else if (sel_ttscsi) begin dev_dout = {8'hFF, ttscsi_dout}; dev_ack = dev_stb; end
		else if (sel_sccdma) begin dev_dout = sccdma_dout; dev_ack = dev_stb; end
		else if (sel_ttvoid) begin dev_dout = 16'h0000;    dev_ack = dev_stb; end
		else if (sel_acia)   begin dev_dout = acia_dout;   dev_ack = acia_ack;   end
		else if (sel_tstat)  begin dev_dout = tstat_dout;  dev_ack = tstat_ack;  end
		else if (sel_void)   begin dev_dout = 16'hFFFF;    dev_ack = dev_stb;    end
		else dev_berr = 1;
	end
end

`define DEVBUS(sel) .bus_cs(dev_cs & (sel)), .bus_stb(dev_stb & (sel)), .bus_we(dev_we), .bus_uds(dev_uds), .bus_lds(dev_lds), .bus_din(dev_din)

//////////////////////////////////////////////////////////////////
//  Devices
//////////////////////////////////////////////////////////////////

// ---- CPU timing counters (core diagnostic, OSD option) ----
`ifndef FALCON_CPU060
falcon_tstat tstat
(
	.clk(clk), .reset(reset),
	.bus_cs(dev_cs & sel_tstat), .bus_stb(dev_stb & sel_tstat), .bus_we(dev_we),
	.bus_addr(dev_addr[4:1]), .bus_dout(tstat_dout), .bus_ack(tstat_ack),
	.fmode(cpu_fmode), .cpu_16mhz(cpu_16mhz), .cpu_ce(cpu_ce), .idle_tick(cpu_idle_tick),
	.back(cpu_back), .credit(cpu_credit), .debt(cpu_debt)
);

`else
assign tstat_dout = 16'hFFFF, tstat_ack = 1'b0;
`endif

falcon_combel combel
(
	.clk(clk), .reset(dev_reset), .cold_reset(cold_reset),
	.ram_mb(ram_mb), .monitor(monitor),
	`DEVBUS(sel_combel), .bus_addr(dev_addr), .bus_dout(combel_dout), .bus_ack(combel_ack),
	.joy0(joy0), .joy1(joy1), .ana0(ana0), .ana1(ana1),
	.falcon_bus(falcon_bus), .cpu_16mhz(cpu_16mhz)
);

// ---- Videl ----
wire videl_vbl, videl_hbl, videl_de, videl_de_tb;
// TT: the shifter's registers over the Videl
wire        tt_set, tt_duo_inv, tt_pal_we;
wire  [2:0] tt_res;
wire  [3:0] tt_bank;
wire  [7:0] tt_pal_wa;
wire [11:0] tt_pal_wd;
falcon_ttshift ttshift
(
	.clk(clk), .reset(dev_reset | !tt_mode),
	`DEVBUS(sel_ttvid), .bus_addr(dev_addr[10:1]), .bus_dout(ttvid_dout), .bus_ack(ttvid_ack),
	.tt_set(tt_set), .tt_res(tt_res), .tt_bank(tt_bank), .tt_duo_inv(tt_duo_inv),
	.tt_pal_we(tt_pal_we), .tt_pal_wa(tt_pal_wa), .tt_pal_wd(tt_pal_wd)
);

falcon_videl #(.CLK_HZ(CLK_HZ)) videl
(
	.clk(clk), .reset(dev_reset),
	.bus_cs(dev_cs & sel_videl), .bus_stb(dev_stb & sel_videl),
	.pal_cs(dev_cs & sel_pal), .pal_stb(dev_stb & sel_pal),
	.bus_we(dev_we), .bus_uds(dev_uds), .bus_lds(dev_lds), .bus_din(dev_din),
	.bus_addr(dev_addr[10:1]), .bus_dout(videl_dout), .bus_ack(videl_ack),
	.monitor_type(tt_mode ? 2'b10 : monitor),
	.tt(tt_mode), .tt_set(tt_set), .tt_res(tt_res), .tt_bank(tt_bank), .tt_duo_inv(tt_duo_inv),
	.tt_pal_we(tt_pal_we), .tt_pal_wa(tt_pal_wa), .tt_pal_wd(tt_pal_wd),
	.vid_req(vid_req), .vid_addr(vid_addr), .vid_ack(vid_ack), .vid_data(vid_data), .vid_valid(vid_valid),
	.r(r), .g(g), .b(b), .hsync(hsync), .vsync(vsync), .hblank(hblank), .vblank(vblank),
	.ce_pix(ce_pix), .de(videl_de), .de_tb(videl_de_tb), .vbl(videl_vbl), .hbl(videl_hbl)
);

// ---- PSG ----
wire  [7:0] porta, portb;
wire        porta_oe;
// serial: with the handshake on, the UART belongs to one port (see ser_tx below)
wire       ser_m1 = ser_hs & ~ser_port, ser_m2 = ser_hs & ser_port;
wire signed [15:0] psg_audio;
wire        [15:0] psg_raw;
wire               psg_stb;
falcon_psg #(.CLK_HZ(CLK_HZ), .MIRROR(0)) psg
(
	.clk(clk), .reset(dev_reset),
	`DEVBUS(sel_psg), .bus_addr(dev_addr[7:1]), .bus_dout(psg_dout), .bus_ack(psg_ack),
	.port_a_in(8'hFF), .port_b_in(8'hFF),
	.port_a_out(porta), .port_b_out(portb), .port_a_oe(porta_oe), .port_b_oe(),
	.ch_a(), .ch_b(), .ch_c(),
	.snd_sample(psg_raw), .snd_stb(psg_stb)
);

// The PSG level is Hatari's 0..32767 table value; remove its DC offset
// with a one-pole high-pass (about 5 Hz at the 250 kHz sample rate), as
// Hatari's Falcon path does before the codec.
reg  signed [31:0] psg_dc;
wire signed [16:0] psg_ac = $signed({2'b00, psg_raw[14:0]}) - $signed(psg_dc[31:15]);
always @(posedge clk) begin
	if (reset) psg_dc <= 32'sd16384 <<< 15;
	else if (psg_stb) psg_dc <= psg_dc + ((($signed({2'b00, psg_raw[14:0]}) <<< 15) - psg_dc) >>> 13);
end
assign psg_audio = (psg_ac > 17'sd32767) ? 16'h7FFF : (psg_ac < -17'sd32768) ? 16'h8000 : psg_ac[15:0];

// ---- MFP ----
wire       mfp_irq, mfp_iack_ack, mfp_iack_spur;
reg        mfp_iack;
wire [7:0] mfp_vector;
wire       acia_irq, fdc_irq, ide_irq, blit_busy, sndint, soundint;
// TT with the OSD's mono monitor: GPIP7 low (as the ST's; Hatari also XORs the DMA sound
// line on a TT), so TOS starts in TT high
wire       tt_mono = tt_mode && (monitor == 2'b00);
// the printer port: PSG port B is the data, port A bit 5 /STROBE; BUSY is MFP GPIP0
wire       lpt_busy;
falcon_lpt #(.CLK_HZ(CLK_HZ)) lpt
(
	.clk(clk), .por(por), .reset(dev_reset),
	.strobe_n(porta[5]), .strobe_drv(porta_oe), .data(portb), .busy(lpt_busy),
	.m_req(lpt_req), .m_we(lpt_we), .m_addr(lpt_addr), .m_wdata(lpt_wdata),
	.m_rdata(d3_rdata), .m_ack(lpt_ack)
);

wire       mfp_tdo;
falcon_mfp #(.CLK_HZ(CLK_HZ)) mfp
(
	.clk(clk), .reset(dev_reset),
	`DEVBUS(sel_mfp), .bus_addr(dev_addr[5:1]), .bus_dout(mfp_dout), .bus_ack(mfp_ack),
	.irq(mfp_irq), .iack(mfp_iack), .iack_vector(mfp_vector), .iack_ack(mfp_iack_ack), .iack_spurious(mfp_iack_spur),
	// GPIP3 high while the blitter runs (blitter.c); in TT mode /CTS (2) and /DCD (1) are low: the
	// MiSTer UART is a terminal that is always there (ASV's ttymon waits for carrier on open)
	.gpip_in({sndint ^ tt_mono, 1'b1, ~(fdc_irq | ide_irq), ~acia_irq, blit_busy, ser_m1 ? ~ser_cts : ~tt_mode, ~tt_mode, lpt_busy}),
	.gpip_out(), .gpip_oe(),
	.tai(soundint), .tbi(videl_de_tb),   // one event per source line (Hatari's ST line timing)
	.tao(), .tbo(), .tco(), .tdo(mfp_tdo),
	.si(ser_m2 | ser_rx), .so(mfp_so)
);

// ---- TT-MFP ($FFFA81-$FFFAAF), TT mode only: GPIP7 = NCR 5380 (high), 6 = MC146818 IRQ, 5 = SCSI
// DMA, 4 = disk change, 3 = SCC B ring, 2 = SCC DMA; the rest high, as Hatari reads them.
// Its USART is Serial 1 (not wired out); Timer C's output is TCCLK, the SCC's RTxCB. On the
// IACK daisy chain it is ahead of the ST MFP (MFP_ProcessIACK). ----
wire       mfp2_irq, mfp2_iack_ack;
reg        mfp2_iack;
wire [7:0] mfp2_vector;
wire       mfp2_tco;
wire       rtc_irq;                                   // MC146818 IRQ (periodic: ASV's 128 Hz tick)
wire       scsi_irq;                               // the TT's 5380
wire       scsi_dma_irq = 1'b0;                    // the SCSI DMA's: not raised (as Hatari)
falcon_mfp #(.CLK_HZ(CLK_HZ)) mfp2
(
	.clk(clk), .reset(dev_reset | !tt_mode),
	`DEVBUS(sel_mfp2), .bus_addr(dev_addr[5:1]), .bus_dout(mfp2_dout), .bus_ack(mfp2_ack),
	.irq(mfp2_irq), .iack(mfp2_iack), .iack_vector(mfp2_vector), .iack_ack(mfp2_iack_ack), .iack_spurious(),
	.gpip_in({scsi_irq, ~rtc_irq, ~scsi_dma_irq, 1'b1, 1'b1, 1'b1, 1'b1, 1'b1}),   // the 5380's IRQ is active high (EmuTOS scsi.c, Hatari)
	.gpip_out(), .gpip_oe(),
	.tai(1'b0), .tbi(1'b0),
	.tao(), .tbo(), .tco(mfp2_tco), .tdo(),
	.si(1'b1), .so()
);
reg mfp2_tco_d;
always @(posedge clk) mfp2_tco_d <= mfp2_tco;
wire tcclk_ce = mfp2_tco && !mfp2_tco_d;

// ---- SCC 85C30 ($FF8C81-$FF8C87): channel B is the Falcon's serial port (Modem), A the
// LAN port. PCLK 8 MHz; RTxCA/B = PCLK4, a 3.672 MHz oscillator; TRxCB = BCLKA, the MFP's
// 2.4576 MHz; TRxCA = SYNCA, not connected (scc.c). Channel B shares the MiSTer UART with
// the MFP's USART: both idle high, so whichever TOS uses is heard, and both receive. ----
wire       mfp_so;
wire [7:0] scc_vector;
wire       scc_irq, scc_vector_en;
wire [1:0] scc_txd;
reg        scc_iack;
// With the handshake on, the UART belongs to one port (a shared receive line would fill the
// idle port's buffer, and that port would then hold RTS off for good); the other sees an idle line.
assign ser_tx = (mfp_so | ser_m2) & (scc_txd[1] | ser_m1);
wire [1:0] scc_rts;
assign ser_rts = ser_port ? scc_rts[1] : ~porta[3];

reg  [25:0] scc_pclk_acc, scc_pclk4_acc, scc_bclk_acc;
reg         scc_pclk_ce, scc_pclk4_ce, scc_bclk_ce;
always @(posedge clk) begin
	{scc_pclk_ce,  scc_pclk_acc}  <= scc_pclk_acc  + 26'd8021247 >= CLK_HZ ? {1'b1, scc_pclk_acc  + 26'd8021247 - CLK_HZ[25:0]} : {1'b0, scc_pclk_acc  + 26'd8021247};
	{scc_pclk4_ce, scc_pclk4_acc} <= scc_pclk4_acc + 26'd3672000 >= CLK_HZ ? {1'b1, scc_pclk4_acc + 26'd3672000 - CLK_HZ[25:0]} : {1'b0, scc_pclk4_acc + 26'd3672000};
	{scc_bclk_ce,  scc_bclk_acc}  <= scc_bclk_acc  + 26'd2457600 >= CLK_HZ ? {1'b1, scc_bclk_acc  + 26'd2457600 - CLK_HZ[25:0]} : {1'b0, scc_bclk_acc  + 26'd2457600};
end

scc scc
(
	.clk(clk), .reset(dev_reset),
	.sel(dev_stb & sel_scc & (dev_uds | dev_lds)), .addr(dev_addr[2:1]), .we(dev_we),
	.din(dev_lds ? dev_din[7:0] : dev_din[15:8]), .dout(scc_dout),
	.irq(scc_irq), .iack(scc_iack), .vector(scc_vector), .vector_en(scc_vector_en),
	.pclk_ce(scc_pclk_ce), .rtxc_ce({tt_mode ? tcclk_ce : scc_pclk4_ce, scc_pclk4_ce}), .trxc_ce({scc_bclk_ce, 1'b0}),
	.rxd({ser_m1 | ser_rx, 1'b1}), .txd(scc_txd),
	.dcd(tt_mode ? 2'b00 : 2'b11), .cts(tt_mode ? {ser_m2 & ser_cts, 1'b0} : 2'b11), .sync(2'b00), .rts(scc_rts), .dtr()   // TT: no carrier, Modem 1 (the MFP) has the UART's logins; Falcon: as the stub read
);

// ---- ACIAs + IKBD ----
falcon_acia #(.CLK_HZ(CLK_HZ)) acia
(
	.clk(clk), .reset(dev_reset),
	`DEVBUS(sel_acia), .bus_addr(dev_addr[2:1]), .bus_dout(acia_dout), .bus_ack(acia_ack),
	.irq(acia_irq),
	.ps2_key(ps2_key), .ps2_mouse(ps2_mouse), .joystick_0(joy1), .joystick_1(joy0),   // MiSTer joystick 1 -> ST port 1 (games), 2 -> port 0 (mouse port)
	.midi_rx(midi_rx), .midi_tx(midi_tx)
);

// ---- NVRAM / RTC ----
// Monitor changes must not erase saved language, keyboard or boot settings.
// Defaults use the selected monitor when explicitly initialized by the HPS.

falcon_nvram #(.CLK_HZ(CLK_HZ)) nvram
(
	.clk(clk), .reset(dev_reset),
	`DEVBUS(sel_nvram), .bus_addr(dev_addr[1:1]), .bus_dout(nvram_dout), .bus_ack(nvram_ack),
	.rtc(rtc),
	.cfg_vga(monitor == 2'b10), .cfg_lang(8'd0), .cfg_kbd(8'd0), .nv_init(nv_init),
	.nv_addr(nv_addr), .nv_dout(nv_dout), .nv_din(nv_din), .nv_wr(nv_wr),
	.nv_changed(nv_changed), .nv_ready(nv_ready),
	.irq(rtc_irq)
);

`ifndef FALCON_NO_IDE
// ---- IDE ----
wire ide_led;
wire [5:0] ide_blk_cnt;      // blocks - 1 of the IDE's pending HPS request
assign hdd_led = ide_led | scsi_led;
falcon_ide ide
(
	.clk(clk), .reset(dev_reset),
	`DEVBUS(sel_ide), .bus_addr(dev_addr[5:1]), .bus_dout(ide_dout), .bus_ack(ide_ack),
	.irq(ide_irq),
	.img_mounted(img_mounted[3:2]), .img_readonly(img_readonly), .img_size(img_size),
	.sd_lba0(sd_lba[2]), .sd_lba1(sd_lba[3]), .sd_rd(sd_rd[3:2]), .sd_wr(sd_wr[3:2]), .sd_ack(sd_ack[3:2]),
	.sd_buff_addr(sd_buff_addr), .sd_blk_cnt(ide_blk_cnt), .sd_buff_dout(sd_buff_dout),
	.sd_buff_din0(sd_buff_din[2]), .sd_buff_din1(sd_buff_din[3]), .sd_buff_wr(sd_buff_wr),
	.led(ide_led)
);

`else
// without the IDE controller (the TT030)
assign ide_dout = 16'hFFFF; assign ide_ack = dev_stb & sel_ide; assign ide_irq = 0;
assign hdd_led = scsi_led;
assign ide_blk_cnt = 6'd0;
assign sd_lba[2] = 0; assign sd_lba[3] = 0; assign sd_rd[3:2] = 0; assign sd_wr[3:2] = 0;
assign sd_buff_din[2] = 0; assign sd_buff_din[3] = 0;
`endif

`ifndef FALCON_NO_FDC
// ---- FDC + DMA ----
wire       slm_sel, slm_irq_set, slm_irq_clr, slm_pull_req, f_dma_out;
wire [7:0] slm_rdata;
wire        f_hdc_acc, f_hdc_we, hdc_irq_set, hdc_irq_clr, scsi_led;
wire  [5:0] scsi_blk_cnt;
assign sd_blk_cnt[0] = 6'd0; assign sd_blk_cnt[1] = 6'd0; assign sd_blk_cnt[2] = ide_blk_cnt; assign sd_blk_cnt[3] = ide_blk_cnt;
assign sd_blk_cnt[4] = scsi_blk_cnt; assign sd_blk_cnt[5] = scsi_blk_cnt; assign sd_blk_cnt[6] = scsi_blk_cnt;
wire  [2:0] f_hdc_rs;
wire  [7:0] f_hdc_wdata, hdc_rdata, hdc_push_byte, hdc_pull_byte;
wire        hdc_push_req, hdc_push_ack, hdc_pull_req, hdc_pull_ack, hdc_flush;
falcon_fdc #(.CLK_HZ(CLK_HZ), .EXT_SCSI(1)) fdc
(
	.clk(clk), .reset(dev_reset),
	`DEVBUS(sel_fdc), .bus_addr(dev_addr[3:1]), .bus_dout(fdc_dout), .bus_ack(fdc_ack), .bus_berr(fdc_berr),
	.irq(fdc_irq),
	.drv_sel(porta[2:1]), .side_sel(porta[0]),
	.dma_req(fdc_dreq), .dma_we(fdc_dwe), .dma_addr(fdc_daddr), .dma_be(fdc_dbe),
	.dma_wdata(fdc_dwdata), .dma_rdata(fdc_drdata), .dma_ack(fdc_dack),
	.img_mounted(img_mounted[1:0]), .img_readonly(img_readonly), .img_size(img_size),
	.sd_lba0(sd_lba[0]), .sd_lba1(sd_lba[1]), .sd_rd(sd_rd[1:0]), .sd_wr(sd_wr[1:0]), .sd_ack(sd_ack[1:0]),
	.sd_buff_addr(sd_buff_addr[8:0]), .sd_buff_dout(sd_buff_dout),
	.sd_buff_din0(sd_buff_din[0]), .sd_buff_din1(sd_buff_din[1]), .sd_buff_wr(sd_buff_wr),
	.led(fdd_led),
	.hdc_acc(f_hdc_acc), .hdc_we(f_hdc_we), .hdc_rs(f_hdc_rs), .hdc_wdata(f_hdc_wdata),
	.hdc_rdata(tt_mode ? (slm_sel ? slm_rdata : 8'hFF) : hdc_rdata),
	.hdc_irq_set(tt_mode ? slm_irq_set : hdc_irq_set), .hdc_irq_clr(tt_mode ? slm_irq_clr : hdc_irq_clr),
	.hdc_push_req(hdc_push_req & !tt_mode), .hdc_push_byte(hdc_push_byte), .hdc_push_ack(f_push_ack),
	.hdc_pull_req(tt_mode ? slm_pull_req : hdc_pull_req), .hdc_pull_byte(f_pull_byte), .hdc_pull_ack(f_pull_ack),
	.hdc_flush(hdc_flush & !tt_mode), .hdc_dma_out(f_dma_out)
);

// ---- TT: the ACSI port behind the ST DMA chip, with an SLM laser printer at ID 7 while
// the HPS program for it runs (falcon_slm); nothing there otherwise ----
falcon_slm #(.CLK_HZ(CLK_HZ)) slm
(
	.clk(clk), .por(por), .reset(dev_reset), .enable(tt_mode), .id(3'd7),
	.acc(f_hdc_acc), .we(f_hdc_we), .a1(f_hdc_rs[1]), .wdata(f_hdc_wdata),
	.rdata(slm_rdata), .selected(slm_sel), .irq_set(slm_irq_set), .irq_clr(slm_irq_clr),
	.pull_req(slm_pull_req), .pull_byte(f_pull_byte), .pull_ack(f_pull_ack & tt_mode), .dma_run(f_dma_out),
	.m_req(slm_req), .m_we(slm_we), .m_addr(slm_addr), .m_wdata(slm_wdata),
	.m_rdata(d3_rdata), .m_ack(slm_ack)
);

// ---- TT: the 5380 at $FFFF8781-$FFFF878F (register n at 2n+1) with its own DMA at
// $FF8701; its interrupt to TT-MFP GPIP7.  The ST DMA chip then has no 5380 behind it
// (ACSI, nothing connected). ----
reg        tts_acc, tts_we;
reg  [2:0] tts_rs;
reg  [7:0] tts_wd;
always @(posedge clk) begin
	// falcon_scsi's rdata follows rs on the access clock; its side effects come one clock later
	tts_acc <= dev_stb & sel_ttscsi & dev_lds;
	tts_we  <= dev_we;
	tts_rs  <= dev_addr[3:1];
	tts_wd  <= dev_din[7:0];
end
wire       f_push_ack, f_pull_ack, t_push_ack, t_pull_ack;
wire [7:0] f_pull_byte, t_pull_byte;
assign hdc_push_ack = tt_mode ? t_push_ack : f_push_ack;
assign hdc_pull_ack = tt_mode ? t_pull_ack : f_pull_ack;
assign hdc_pull_byte = tt_mode ? t_pull_byte : f_pull_byte;
wire       scsi_acc   = tt_mode ? tts_acc : f_hdc_acc;
wire       scsi_we    = tt_mode ? tts_we  : f_hdc_we;
wire [2:0] scsi_rs    = tt_mode ? (tts_acc ? tts_rs : dev_addr[3:1]) : f_hdc_rs;
wire [7:0] scsi_wdata = tt_mode ? tts_wd  : f_hdc_wdata;
reg        tt_scsi_irq;
always @(posedge clk) begin
	if (dev_reset || !tt_mode) tt_scsi_irq <= 0;
	else if (hdc_irq_set) tt_scsi_irq <= 1;
	else if (hdc_irq_clr) tt_scsi_irq <= 0;
end
assign scsi_irq = tt_scsi_irq;
assign ttscsi_dout = hdc_rdata;

falcon_ttdma ttdma
(
	.clk(clk), .reset(dev_reset | !tt_mode),
	`DEVBUS(sel_ttdma), .bus_addr(dev_addr[4:1]), .bus_dout(ttdma_dout), .bus_ack(ttdma_ack),
	.push_req(hdc_push_req & tt_mode), .push_byte(hdc_push_byte), .push_ack(t_push_ack),
	.pull_req(hdc_pull_req & tt_mode), .pull_byte(t_pull_byte), .pull_ack(t_pull_ack),
	.dma_req(ttd_req), .dma_we(ttd_we), .dma_addr(ttd_addr), .dma_be(ttd_be), .dma_wdata(ttd_wdata),
	.dma_rdata(fdc_drdata), .dma_ack(ttd_ack), .dma_bad(d1_bad),
	.active()
);

// ---- SCSI: NCR 5380 behind the DMA chip ($FF8604 with DMA mode bit 3) ----
falcon_scsi #(.CLK_HZ(CLK_HZ)) scsi
(
	.clk(clk), .reset(dev_reset), .cd_off(tt_mode),
	.acc(scsi_acc), .we(scsi_we), .rs(scsi_rs), .wdata(scsi_wdata), .rdata(hdc_rdata),
	.irq_set(hdc_irq_set), .irq_clr(hdc_irq_clr),
	.dma_push_req(hdc_push_req), .dma_push_byte(hdc_push_byte), .dma_push_ack(hdc_push_ack),
	.dma_pull_req(hdc_pull_req), .dma_pull_byte(hdc_pull_byte), .dma_pull_ack(hdc_pull_ack),
	.dma_flush(hdc_flush),
	.img_mounted(img_mounted[6:4]), .img_readonly(img_readonly), .img_size(img_size),
	.sd_lba0(sd_lba[4]), .sd_lba1(sd_lba[5]), .sd_lba2(sd_lba[6]),
	.sd_rd(sd_rd[6:4]), .sd_wr(sd_wr[6:4]), .sd_ack(sd_ack[6:4]), .sd_blk_cnt(scsi_blk_cnt),
	.sd_buff_addr(sd_buff_addr), .sd_buff_dout(sd_buff_dout),
	.sd_buff_din0(sd_buff_din[4]), .sd_buff_din1(sd_buff_din[5]), .sd_buff_din2(sd_buff_din[6]),
	.sd_buff_wr(sd_buff_wr),
	.net_on(net_on), .n_req(net_req), .n_we(net_we), .n_addr(net_addr), .n_wdata(net_wdata),
	.n_rdata(d3_rdata), .n_ack(net_ack),
	.led(scsi_led)
);

`else
// bring-up build without the floppy controller
assign fdc_dout = 16'hFFFF; assign fdc_ack = dev_stb & sel_fdc; assign fdc_berr = 0; assign fdc_irq = 0; assign fdd_led = 0;
assign scsi_irq = 0; assign ttscsi_dout = 8'hFF; assign ttdma_dout = 16'hFFFF; assign ttdma_ack = dev_stb & sel_ttdma;
assign ttd_req = 0; assign ttd_we = 0; assign ttd_addr = 0; assign ttd_be = 0; assign ttd_wdata = 0;
assign fdc_dreq = 0; assign fdc_dwe = 0; assign fdc_daddr = 0; assign fdc_dbe = 0; assign fdc_dwdata = 0;
assign sd_lba[0] = 0; assign sd_lba[1] = 0; assign sd_rd[1:0] = 0; assign sd_wr[1:0] = 0;
assign sd_buff_din[0] = 0; assign sd_buff_din[1] = 0;
assign sd_blk_cnt[0] = 0; assign sd_blk_cnt[1] = 0; assign sd_blk_cnt[2] = ide_blk_cnt; assign sd_blk_cnt[3] = ide_blk_cnt;
assign sd_blk_cnt[4] = 0; assign sd_blk_cnt[5] = 0; assign sd_blk_cnt[6] = 0;
`endif

// ---- Blitter: owns the bus through BR/BG/BGACK ----
falcon_blitter blitter
(
	.clk(clk), .reset(dev_reset),
	`DEVBUS(sel_blit), .bus_addr(dev_addr[5:1]), .bus_dout(blit_dout), .bus_ack(blit_ack),
	.br(blit_br), .bg(blit_bg), .cpu_bus_cycle(cpu_cycle_done),
	.fmode(cpu_fmode), .ftick(cpu_ce | cpu_idle_tick), .fpace(blt_pace),
	.busy(blit_busy),
	.dma_req(blt_req), .dma_we(blt_we), .dma_addr(blt_addr), .dma_be(blt_be),
	.dma_wdata(blt_wdata), .dma_rdata(blt_rdata), .dma_ack(blt_ack)
);

`ifndef FALCON_CPU060
// MC68030 arbitration (UM 7.7): BR -> BG -> the new master asserts BGACK,
// negates BR, and keeps BGACK while it owns the bus
always @(posedge clk) begin
	if (reset) begin
		cpu_br_n <= 1; cpu_bgack_n <= 1; blit_bg <= 0;
	end
	else if (!blit_bg) begin
		cpu_br_n <= ~blit_br;
		if (blit_br && !cpu_bg_n && cpu_as_n && !cpu_wbuf_busy) begin   // a posted CPU write first
			cpu_bgack_n <= 0;
			cpu_br_n    <= 1;
			blit_bg     <= 1;
		end
	end
	else if (!blit_br) begin
		cpu_bgack_n <= 1;
		blit_bg     <= 0;
	end
end

`else
`endif

// ---- DMA sound / crossbar / codec ----
wire        ssi_slot_stb, ssi_frame, ssi_tx_valid, ssi_tx_en, ssi_rx_en, ssi_rx_frame, ssi_hs_play_req;
wire [15:0] ssi_rx_data, ssi_tx_data;
falcon_crossbar #(.CLK_HZ(CLK_HZ)) crossbar
(
	.clk(clk), .reset(dev_reset),
	.tt_mode(tt_mode),
	`DEVBUS(sel_xbar), .bus_addr(dev_addr[6:1]), .bus_dout(xbar_dout), .bus_ack(xbar_ack), .bus_berr(xbar_berr),
	.dma_req(snd_req), .dma_we(snd_we), .dma_addr(snd_addr), .dma_be(snd_be),
	.dma_wdata(snd_wdata), .dma_rdata(snd_rdata), .dma_ack(snd_ack),
	.sndint(sndint), .soundint(soundint),
	.psg_audio(psg_audio), .mic_l(mic_l), .mic_r(mic_r),
	.audio_l(audio_l), .audio_r(audio_r), .audio_stb(),
	.ssi_slot_stb(ssi_slot_stb), .ssi_frame(ssi_frame), .ssi_rx_data(ssi_rx_data),
	.ssi_tx_data(ssi_tx_data), .ssi_tx_valid(ssi_tx_valid),
	.ssi_tx_en(ssi_tx_en), .ssi_rx_en(ssi_rx_en), .ssi_rx_frame(ssi_rx_frame), .ssi_hs_play_req(ssi_hs_play_req), .dbg_underrun()
);

`ifndef FALCON_NO_DSP
// ---- DSP56001 ----
wire       dsp_hreq;
wire [7:0] dsp_ivr;
falcon_dsp dsp
(
	.clk(clk), .reset(dev_reset), .dsp_reset(dev_reset | porta[4]),
	`DEVBUS(sel_dsp), .bus_addr(dev_addr[2:1]), .bus_dout(dsp_dout), .bus_ack(dsp_ack),
	.hreq(dsp_hreq), .ivr(dsp_ivr), .iack(1'b0),
	.ssi_slot_stb(ssi_slot_stb), .ssi_frame(ssi_frame), .ssi_rx_data(ssi_rx_data),
	.ssi_tx_data(ssi_tx_data), .ssi_tx_valid(ssi_tx_valid),
	.ssi_tx_en(ssi_tx_en), .ssi_rx_en(ssi_rx_en), .ssi_rx_frame(ssi_rx_frame),
	.ssi_hs_play_req(ssi_hs_play_req)
);

`else
// bring-up build without the DSP
wire       dsp_hreq = 0;
wire [7:0] dsp_ivr = 8'h0F;
assign dsp_dout = 16'hFFFF; assign dsp_ack = dev_stb & sel_dsp;
assign ssi_tx_data = 0; assign ssi_tx_valid = 0; assign ssi_hs_play_req = 0;
`endif

//////////////////////////////////////////////////////////////////
//  Interrupts (M68000_Update_intlev)
//////////////////////////////////////////////////////////////////

reg vbl_pend, hbl_pend;

// TT: the SCU ($FF8E01-$FF8E0F) gates every request on its way to the IPL lines; HBL and
// VBL are the pending latches below, which a mask access drops (hv_clr). No DSP on a TT.
// TT: the VME card, an ATW800/2 (its video memory is falcon_cpubus's)
wire [15:0] atw_dout;
wire        atw_ack;
wire [255:0] atw_vtg;
wire [21:0] atw_fbstart;
wire        atw_fben;
wire  [4:0] atw_fbformat;
wire [11:0] atw_fbwidth, atw_fbheight;
wire [13:0] atw_fbstride;
wire        atw_palwr;
wire  [7:0] atw_paladdr;
wire [23:0] atw_palrgb;
// the video memory is in DDR3 at $30000000 + its A24 address
wire [31:0] atw_fbbase = {8'h30, (vme_sel == 3'd1 ? 24'hC00000 : 24'hA00000) +
                         {2'b00, atw_fbstart[21] & atw_lay4, atw_fbstart[20:0]}};
vme_atw800 atw800 (
	.clk(clk), .reset(cold_reset), .sys_reset(dev_reset), .mem4(vme_sel == 3'd3), .lay4(atw_lay4),
	.bus_cs(dev_cs & dev_vme & ~et4k_on), .bus_stb(dev_stb & dev_vme & ~et4k_on), .bus_we(dev_we),
	.bus_aux(&dev_addr[23:21]), .bus_addr(dev_addr[11:1]),
	.bus_uds(dev_uds), .bus_lds(dev_lds), .bus_din(dev_din),
	.bus_dout(atw_dout), .bus_ack(atw_ack),
	.vtg(atw_vtg),
	.fb_en(atw_fben), .fb_format(atw_fbformat), .fb_width(atw_fbwidth), .fb_height(atw_fbheight),
	.fb_start(atw_fbstart), .fb_stride(atw_fbstride),
	.pal_wr(atw_palwr), .pal_addr(atw_paladdr), .pal_rgb(atw_palrgb),
	.mem_req(atw_mreq), .mem_we(atw_mwe), .mem_addr(atw_moff), .mem_be(atw_mbe), .mem_wdata(atw_mwdata),
	.mem_rdata(atw_mrdata), .mem_ack(mblt_ack & tt_mode & ~et4k_on), .blit_busy(atw_busy)
);

// TT: or a Nova ET4000 (its 1 MB of video memory at $C00000 of the 24-bit map, the shadow
// of its planar modes at $A00000)
wire [15:0] et_dout;
wire        et_ack, et_fben, et_palwr;
wire  [4:0] et_fbformat;
wire [11:0] et_fbwidth, et_fbheight;
wire [23:0] et_fbaddr;
wire [13:0] et_fbstride;
wire  [7:0] et_paladdr;
wire [23:0] et_palrgb;
vme_et4000 #(.CLK_HZ(CLK_HZ)) et4000 (
	.clk(clk), .reset(cold_reset), .sys_reset(dev_reset),
	.bus_cs(dev_cs & dev_vme & et4k_on), .bus_stb(dev_stb & dev_vme & et4k_on), .bus_we(dev_we),
	.bus_mem(dev_addr[23:20] == 4'hC), .bus_addr(dev_addr[19:1]),
	.bus_uds(dev_uds), .bus_lds(dev_lds), .bus_din(dev_din),
	.bus_dout(et_dout), .bus_ack(et_ack),
	.fb_en(et_fben), .fb_format(et_fbformat), .fb_width(et_fbwidth), .fb_height(et_fbheight),
	.fb_addr(et_fbaddr), .fb_stride(et_fbstride),
	.pal_wr(et_palwr), .pal_addr(et_paladdr), .pal_rgb(et_palrgb),
	.mem_req(et_mreq), .mem_we(et_mwe), .mem_addr(et_maddr), .mem_be(et_mbe), .mem_wdata(et_mwdata),
	.mem_rdata(atw_mrdata), .mem_ack(mblt_ack & tt_mode & et4k_on)
);

// the scaler's frame buffer: the card's
assign fb_en       = tt_mode & (et4k_on ? et_fben : atw_fben & atw_on);
assign fb_format   = et4k_on ? et_fbformat : atw_fbformat;
assign fb_width    = et4k_on ? et_fbwidth  : atw_fbwidth;
assign fb_height   = et4k_on ? et_fbheight : atw_fbheight;
assign fb_base     = et4k_on ? {8'h30, et_fbaddr} : atw_fbbase;
assign fb_stride   = et4k_on ? et_fbstride : atw_fbstride;
assign fb_pal_wr   = et4k_on ? et_palwr    : atw_palwr;
assign fb_pal_addr = et4k_on ? et_paladdr  : atw_paladdr;
assign fb_pal_rgb  = et4k_on ? et_palrgb   : atw_palrgb;

wire [7:0] scu_dout;
wire [2:0] scu_ipl;
wire       scu_hv_clr;
scu #(.LATCH_HV(0)) scu
(
	.clk(clk), .reset(dev_reset | !tt_mode), .cold(cold_reset | !tt_mode),
	.sel(dev_stb & sel_scu & dev_lds), .addr(dev_addr[3:1]), .we(dev_we),
	.din(dev_din[7:0]), .dout(scu_dout),
	.hsync(hbl_pend), .vsync(vbl_pend), .mfp_irq(mfp_irq | mfp2_irq), .scc_irq(scc_irq),
	.vme_irq(7'd0), .sysfail(1'b0),
	.iack(1'b0), .iack_level(3'd0),
	.hv_clr(scu_hv_clr), .irq(), .ipl(scu_ipl)
);

reg [2:0] ipl;
always @* begin
	if (tt_mode)            ipl = scu_ipl;
	else if (mfp_irq | dsp_hreq) ipl = 3'd6;
	else if (scc_irq)       ipl = 3'd5;
	else if (vbl_pend)      ipl = 3'd4;
	else if (hbl_pend)      ipl = 3'd2;
	else                    ipl = 3'd0;
end
assign ipl_n = ~ipl;

localparam I_IDLE = 2'd0, I_MFP = 2'd1, I_MFP2 = 2'd2;
reg [1:0] ist;

always @(posedge clk) begin
	iack_done <= 0; iack_avec <= 0; iack_spur <= 0; iack_mfp <= 0;
	mfp_iack  <= 0;
	mfp2_iack <= 0;
	scc_iack  <= 0;

	if (scu_hv_clr) begin vbl_pend <= 0; hbl_pend <= 0; end
	if (videl_vbl) vbl_pend <= 1;
	if (videl_hbl) hbl_pend <= 1;

	if (reset) begin
		vbl_pend <= 0; hbl_pend <= 0; ist <= I_IDLE;
	end
	else case (ist)
	I_IDLE:
		if (iack_req) begin
			case (iack_level)
				3'd6:
					if (mfp2_irq) begin mfp2_iack <= 1; ist <= I_MFP2; end
					else if (mfp_irq) begin mfp_iack <= 1; ist <= I_MFP; end
					else if (dsp_hreq) begin iack_vector <= dsp_ivr; iack_done <= 1; end
					else begin iack_spur <= 1; iack_done <= 1; end
				3'd5:   // the SCC drives its vector, or with No Vector set the CPU autovectors
					if (scc_irq) begin
						scc_iack <= 1;
						iack_vector <= scc_vector;
						if (scc_vector_en) iack_done <= 1; else begin iack_avec <= 1; iack_done <= 1; end
					end
					else begin iack_spur <= 1; iack_done <= 1; end
				3'd4: begin vbl_pend <= videl_vbl; iack_avec <= 1; iack_done <= 1; end
				3'd2: begin hbl_pend <= videl_hbl; iack_avec <= 1; iack_done <= 1; end
				3'd1:   // the SCU's soft interrupt (TT); autovectored
					if (tt_mode) begin iack_avec <= 1; iack_done <= 1; end
					else begin iack_spur <= 1; iack_done <= 1; end
				default: begin iack_spur <= 1; iack_done <= 1; end
			endcase
		end
	I_MFP:
		if (mfp_iack_ack) begin
			iack_vector <= mfp_vector;     // $18 (spurious) when the request vanished
			iack_done   <= 1;
			iack_mfp    <= 1;
			ist         <= I_IDLE;
		end
	I_MFP2:
		if (mfp2_iack_ack) begin
			iack_vector <= mfp2_vector;
			iack_done   <= 1;
			iack_mfp    <= 1;
			ist         <= I_IDLE;
		end
	default: ist <= I_IDLE;
	endcase
end

endmodule
