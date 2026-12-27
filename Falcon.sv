//============================================================================
//
//  Atari Falcon030 for MiSTer
//
//  CPU: AP68030 (rtl/AP68030).  Chipset modelled on the Hatari emulator.
//  Platform: the MiSTer core template (sys/).
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 2 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
//  more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program; if not, write to the Free Software Foundation, Inc.,
//  51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
//
//============================================================================

module emu
(
	`include "sys/emu_ports.vh"
);

///////// Default values for ports not used in this core /////////

assign UART_DTR = 0;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
assign {SDRAM_DQ, SDRAM_A, SDRAM_BA, SDRAM_CLK, SDRAM_CKE, SDRAM_DQML, SDRAM_DQMH, SDRAM_nWE, SDRAM_nCAS, SDRAM_nRAS, SDRAM_nCS} = 'Z;

assign VGA_SL = 0;
assign VGA_F1 = 0;
assign VGA_SCALER  = 0;
assign VGA_DISABLE = 0;
assign HDMI_FREEZE = 0;
assign HDMI_BLACKOUT = 0;
assign HDMI_BOB_DEINT = 0;

assign AUDIO_S = 1;
assign AUDIO_MIX = 0;

assign LED_POWER = 0;
assign BUTTONS = 0;

//////////////////////////////////////////////////////////////////

wire [1:0] ar = status[5:4];
assign VIDEO_ARX = (!ar) ? 12'd4 : (ar - 1'd1);
assign VIDEO_ARY = (!ar) ? 12'd3 : 12'd0;

// OSD
//   status[0]    reset
//   status[2:1]  monitor: VGA, RGB, TV, mono
//   status[3]    ST-RAM: 14 MB, 4 MB
//   status[5:4]  aspect ratio
//   status[6]    the UART: serial or MIDI
//                MIDI is on the user port always (a MIDI adapter or an MT32-pi), so
//                the serial port and MIDI work together
//   status[19]   MT32-pi on the user port: MT-32 or SoundFont mode
//   status[21:20] MT32-pi ROM: MT-32 v1, MT-32 v2, CM-32L
//   status[7]    cold reset (clears the warm start flag)
//   status[8]    reset NVRAM to defaults for the selected monitor
//   status[9]    CPU: 32 MHz turbo (default), Falcon 16 MHz (8 MHz by $FF8007)
//   status[10]   timing counters at $FFF000 (falcon_tstat; off: bus error there)
//   status[12:11] ap060 builds only: Fast RAM off, 64, 128, 240 MB (CT60 mode,
//                docs/CT60_MODE.md; taken at reset, a size change needs a cold reset)
//
// FALCON_TT (TT030.qsf, ./scripts/build.sh TT030) builds the TT030 instead: its own
// core name, so its own games/TT030 folder, config and NVRAM.  It changes:
//   status[1]    monitor: ECL mono (TT high; the mono-detect line), VGA colour
//   status[3]    ST-RAM: 10 MB, 4 MB
//   status[9]    not used (a TT runs at 32 MHz)
//   status[13:12] TT-RAM: 64 MB, 128 MB, 256 MB, none
//   status[14]   network: a DaynaPORT at SCSI ID 4 (served by tools/falcon_net on the HPS)
//   status[25:23] VME card: none, an ATW800/2 of 2 MB at $FEC00000, 2 MB at $FEA00000, 4 MB at
//                $FEA00000, a Nova ET4000 (status[16:15] were the ATW800/2's before; not used)
//   status[17]   HDMI shows the card's picture while its timing generator is on, or the TT's always
//   status[18]   serial handshake: off (Modem 1 and Modem 2 share the UART), RTS/CTS
//   status[22]   with the handshake: the port that has the UART, Modem 1 (ST-MFP) or Modem 2 (SCC B)
`include "build_id.v"
localparam CONF_STR = {
`ifdef FALCON_TT
	"TT030;;",
	"F1,IMGROM,Load TOS;",
	"F2,STCIMGROM,Load Cartridge;",
	"S0,ST ,Floppy A:;",
	"S1,ST ,Floppy B:;",
	"S4,VHDIMGHDF,SCSI 0;",
	"S5,VHDIMGHDF,SCSI 1;",
	"-;",
	"O[1],Monitor,ECL mono (TT high),VGA colour;",
	"O[3],ST-RAM,10 MB,4 MB;",
	"O[13:12],TT-RAM,64 MB,128 MB,256 MB,None;",
	"O[5:4],Aspect ratio,Original,Full Screen,[ARC1],[ARC2];",
	"O[6],UART,Serial,MIDI;",
	"O[19],MT32-pi,MT-32,SoundFont;",
	"O[21:20],MT32-pi ROM,MT-32 v1,MT-32 v2,CM-32L;",
	"O[18],Serial handshake,Off,RTS/CTS;",
	"O[22],Handshake port,Modem 1,Modem 2;",
	"O[14],Network (SCSI 4),Off,DaynaPORT;",
	"O[25:23],VME card,None,ATW800/2 2MB FEC00000,ATW800/2 2MB FEA00000,ATW800/2 4MB FEA00000,Nova ET4000;",
	"O[17],HDMI shows,VME card when on,TT video;",
	"O[10],Timing counters,Off,On;",
`else
	"Falcon;;",
	"F1,IMGROM,Load TOS;",
	"F2,STCIMGROM,Load Cartridge;",
	"S0,ST ,Floppy A:;",
	"S1,ST ,Floppy B:;",
`ifndef FALCON_NO_IDE
	"S2,VHDIMGHDF,IDE Master;",
	"S3,VHDIMGHDF,IDE Slave;",
`endif
	"S4,VHDIMGHDF,SCSI 0;",
	"S5,VHDIMGHDF,SCSI 1;",
	"S6,ISOCUEBIN,SCSI 2 CD-ROM;",
	"-;",
	"O[2:1],Monitor,VGA,RGB,TV,Mono;",
	"O[3],ST-RAM,14 MB,4 MB;",
	"O[5:4],Aspect ratio,Original,Full Screen,[ARC1],[ARC2];",
	"O[6],UART,Serial,MIDI;",
	"O[19],MT32-pi,MT-32,SoundFont;",
	"O[21:20],MT32-pi ROM,MT-32 v1,MT-32 v2,CM-32L;",
	"O[9],CPU,32 MHz turbo,Falcon 16 MHz;",
	"O[10],Timing counters,Off,On;",
`ifdef FALCON_CPU060
	"O[12:11],Fast RAM,Off,64 MB,128 MB,240 MB;",
`endif
`endif
	"-;",
	"T[0],Reset;",
	"T[7],Cold Reset;",
	"T[8],Reset NVRAM;",
	"R[0],Reset and close OSD;",
	// Button names after every selectable entry: Main's menu counts these
	// lines when it maps a selection back to CONF_STR but does not display
	// them, so above an entry they shift its selection by two
	"J,Fire/A,B,C,Pause,Option,1,2,3,4,5,6,7,8,9,*,0,#;",
	"jn,A,B,X,Start,Select;",
	"v,0;",
	"V,v",`BUILD_DATE
};

wire forced_scandoubler;
wire   [1:0] buttons;
wire [127:0] status;
wire  [10:0] ps2_key;
wire  [24:0] ps2_mouse;
wire  [31:0] joy0, joy1;
wire  [15:0] ana0, ana1;
wire  [64:0] rtc;

wire        ioctl_download, ioctl_upload;
wire  [7:0] ioctl_din;
wire        nv_save_req, nv_busy, nv_init, nv_wr, nv_changed, nv_ready;
wire  [5:0] nv_addr;
wire  [7:0] nv_dout, nv_din;
wire [15:0] ioctl_index;
wire        ioctl_wr;
wire [26:0] ioctl_addr;
wire  [7:0] ioctl_dout;
wire        ioctl_wait;

// disk slots: 0 floppy A, 1 floppy B, 2 IDE master, 3 IDE slave, 4..6 SCSI ID 0..2
// (seven is the hps_io ceiling: the mount byte's bit 7 is the read-only flag)
wire  [6:0] img_mounted;
wire        img_readonly;
wire [63:0] img_size;
wire [31:0] sd_lba[7];
wire  [6:0] sd_rd, sd_wr, sd_ack;
wire  [5:0] sd_blk_cnt[7];
wire [13:0] sd_buff_addr;
wire  [7:0] sd_buff_dout;
wire  [7:0] sd_buff_din[7];
wire        sd_buff_wr;

hps_io #(.CONF_STR(CONF_STR), .CONF_STR_BRAM(1), .VDNUM(7)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(),
	.gamma_bus(),

	.forced_scandoubler(forced_scandoubler),

	.buttons(buttons),
	.status(status),
	.status_menumask(0),

	.ioctl_download(ioctl_download),
	.ioctl_upload(ioctl_upload),
	.ioctl_din(ioctl_din),
	.ioctl_upload_req(nv_save_req),
	.ioctl_upload_index(8'd3),
	.ioctl_index(ioctl_index),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_wait(ioctl_wait),

	.img_mounted(img_mounted),
	.img_readonly(img_readonly),
	.img_size(img_size),
	.sd_lba(sd_lba),
	.sd_rd(sd_rd),
	.sd_wr(sd_wr),
	.sd_ack(sd_ack),
	.sd_blk_cnt(sd_blk_cnt),
	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din),
	.sd_buff_wr(sd_buff_wr),

	.RTC(rtc),
	.joystick_0(joy0),
	.joystick_1(joy1),
	.joystick_l_analog_0(ana0),
	.joystick_l_analog_1(ana1),
	.ps2_key(ps2_key),
	.ps2_mouse(ps2_mouse)
);

///////////////////////   CLOCKS   ///////////////////////////////

wire clk_sys;   // 32 MHz: CPU, chipset, DSP, DDR3
wire clk_cpu;   // 50 MHz: the ap060 build's processor (asynchronous to clk_sys, Falcon.sdc);
                // FALCON_MC68030: 64 MHz, twice clk_sys and in phase with it
wire pll_locked;
pll pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(clk_sys),
	.outclk_1(clk_cpu),
	.locked(pll_locked)
);

///////////////////////   RESET / ROM LOAD   ////////////////////

// ioctl index 0 is the boot.rom the MiSTer loads at start, 1 the OSD
// "Load TOS"; both go to $E00000.  Index 2 is a cartridge at $FA0000.
wire rom_download  = ioctl_download && (ioctl_index[5:0] <= 6'd1);
wire cart_download = ioctl_download && (ioctl_index[5:0] == 6'd2);
reg  rom_loaded = 0;
always @(posedge clk_sys) if (rom_download) rom_loaded <= 1;

// A RAM TOS (TOS 4.92) starts with its loader: move #$2700,sr ($46FC2700).
// Remember the first longword of the TOS download to recognise it.
reg [31:0] rom_head = 0;
always @(posedge clk_sys)
	if (rom_download && ioctl_wr && ioctl_addr < 27'd4)
		rom_head <= {rom_head[23:0], ioctl_dout};
wire ram_tos = (rom_head == 32'h46FC2700);

reg [7:0] por_cnt = 0;
wire      por = ~&por_cnt;
always @(posedge clk_sys) if (por && pll_locked) por_cnt <= por_cnt + 1'd1;

wire cold_reset = por | status[7] | rom_download;

// The machine is fixed by the build (falcon_system drops the other one's devices);
// the TT-RAM size changes only at a cold reset
`ifdef FALCON_TT
wire      tt_mode = 1;
reg [1:0] ttram_sel = 0;
always @(posedge clk_sys) if (cold_reset)
	ttram_sel <= status[13:12] == 2'd3 ? 2'd0 : status[13:12] + 2'd1;
`else
wire      tt_mode = 0;
wire [1:0] ttram_sel = 0;
`endif
// (With the 68882 in the FPGA, FALCON_MC68882, fpu_ok is always set.)
// A TT has a 68882, and TOS 3.06 does not start right when it appears late: after power
// on the machine waits for the HPS service (tools/falcon_fpu), four seconds at most, so
// the service may be started as the core is.
wire fpu_ok;
`ifdef FALCON_TT
reg [27:0] fpu_wait = 0;
always @(posedge clk_sys) if (!fpu_wait[27]) fpu_wait <= fpu_ok ? 28'h8000000 : fpu_wait + 1'd1;
wire fpu_hold = ~fpu_wait[27];
`else
wire fpu_hold = 0;
`endif
wire reset      = cold_reset | RESET | status[0] | status[8] | buttons[1] |
                  rom_download | cart_download | nv_busy | ~rom_loaded | fpu_hold;

wire [23:0] ld_addr = rom_download ? {5'b11100, ioctl_addr[18:0]} : {7'b1111101, ioctl_addr[16:0]};
wire        ld_busy;
assign ioctl_wait = ld_busy;

// The controller survives machine resets and saves after one quiet second.
// Restores hold the CPU in reset until all 50 NVRAM bytes have been applied.
falcon_nvram_store nvram_store
(
	.clk(clk_sys), .defaults(status[8]),
	.ioctl_download(ioctl_download), .ioctl_upload(ioctl_upload),
	.ioctl_index(ioctl_index), .ioctl_addr(ioctl_addr),
	.ioctl_wr(ioctl_wr), .ioctl_dout(ioctl_dout), .ioctl_din(ioctl_din),
	.save_req(nv_save_req), .busy(nv_busy),
	.nv_init(nv_init), .nv_ready(nv_ready), .nv_addr(nv_addr),
	.nv_dout(nv_dout), .nv_din(nv_din), .nv_wr(nv_wr), .nv_changed(nv_changed)
);

///////////////////////   SYSTEM    //////////////////////////////

wire [7:0] r, g, b;
wire       hs, vs, hblank, vblank, ce_pix;

`ifdef MISTER_FB
// TT: the VME card's picture is the scaler's, from the card's memory in DDR3
wire        card_fb_en, card_pal_wr;
wire  [4:0] card_fb_format;
wire [11:0] card_fb_width, card_fb_height;
wire [31:0] card_fb_base;
wire [13:0] card_fb_stride;
wire  [7:0] card_pal_addr;
wire [23:0] card_pal_rgb;
assign FB_EN          = card_fb_en & ~status[17];
assign FB_FORMAT      = card_fb_format;
assign FB_WIDTH       = card_fb_width;
assign FB_HEIGHT      = card_fb_height;
assign FB_BASE        = card_fb_base;
assign FB_STRIDE      = card_fb_stride;
assign FB_FORCE_BLANK = 0;
assign FB_PAL_CLK     = clk_sys;
assign FB_PAL_ADDR    = card_pal_addr;
assign FB_PAL_DOUT    = card_pal_rgb;
assign FB_PAL_WR      = card_pal_wr;
`endif
wire signed [15:0] audio_l, audio_r;
wire signed [15:0] mic_l, mic_r;
wire       fdd_led, hdd_led;
wire       midi_tx, ser_tx, ser_rts;
`ifdef FALCON_TT
wire       ser_hs = status[18] & ~status[6];
`else
wire       ser_hs = 0;
`endif

falcon_audio_adc #(.CLK_HZ(32000000)) audio_adc
(
	.clk(clk_sys), .reset(reset), .ADC_BUS(ADC_BUS),
	.mic_l(mic_l), .mic_r(mic_r), .sample_stb()
);

`ifdef FALCON_TT
falcon_system #(.CLK_HZ(32000000), .TT(1)) system
`else
falcon_system #(.CLK_HZ(32000000), .TT(0)) system   // no TT paths in the arbiter
`endif
(
	.clk(clk_sys),
	.clk_cpu(clk_cpu),
	.reset(reset),
	.cold_reset(cold_reset),
	.fpu_ok(fpu_ok),
	.por(por),

	.ram_mb(status[3] ? 4'd4 : tt_mode ? 4'd10 : 4'd14),   // a TT has 10 MB of ST-RAM at most
	.ram_tos(ram_tos),
`ifdef FALCON_TT
	.monitor(status[1] ? 2'b10 : 2'b00),                     // mono or colour: the TT's GPIP7
	.cpu_turbo(1'b1),
	.net_on(status[14]),
	.vme_sel(status[25:23] > 3'd4 ? 3'd0 : status[25:23]),
`else
	.monitor(status[2:1] == 2'd0 ? 2'b10 : status[2:1] == 2'd1 ? 2'b01 : status[2:1] == 2'd2 ? 2'b11 : 2'b00),
	.cpu_turbo(~status[9]),
	.net_on(1'b0),
	.vme_sel(3'd0),
`endif
	.tt_mode(tt_mode), .ttram_sel(ttram_sel),
`ifdef MISTER_FB
	.fb_en(card_fb_en), .fb_format(card_fb_format), .fb_width(card_fb_width), .fb_height(card_fb_height),
	.fb_base(card_fb_base), .fb_stride(card_fb_stride),
	.fb_pal_wr(card_pal_wr), .fb_pal_addr(card_pal_addr), .fb_pal_rgb(card_pal_rgb),
`endif
	.tstat_en(status[10]),
	.fast_ram(status[12:11]),

	.ld_wr(ioctl_wr & (rom_download | cart_download)),
	.ld_addr(ld_addr),
	.ld_data(ioctl_dout),
	.ld_busy(ld_busy),

	.ps2_key(ps2_key),
	.ps2_mouse(ps2_mouse),
	.joy0(joy0),
	.joy1(joy1),
	.ana0(ana0),
	.ana1(ana1),
	.rtc(rtc),
	.nv_init(nv_init), .nv_ready(nv_ready), .nv_addr(nv_addr),
	.nv_dout(nv_dout), .nv_din(nv_din), .nv_wr(nv_wr), .nv_changed(nv_changed),

	.img_mounted(img_mounted),
	.img_readonly(img_readonly),
	.img_size(img_size),
	.sd_lba(sd_lba),
	.sd_rd(sd_rd),
	.sd_wr(sd_wr),
	.sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr),
	.sd_blk_cnt(sd_blk_cnt),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din),
	.sd_buff_wr(sd_buff_wr),

	.r(r), .g(g), .b(b),
	.hsync(hs), .vsync(vs), .hblank(hblank), .vblank(vblank), .ce_pix(ce_pix),

	.mic_l(mic_l), .mic_r(mic_r),
	.audio_l(audio_l),
	.audio_r(audio_r),

	.midi_rx((status[6] ? UART_RXD : 1'b1) & user_midi_rx),
	.midi_tx(midi_tx),
	.ser_rx(status[6] ? 1'b1 : UART_RXD),
	.ser_tx(ser_tx),
	.ser_hs(ser_hs), .ser_port(status[22]), .ser_cts(~UART_CTS), .ser_rts(ser_rts),

	.fdd_led(fdd_led),
	.hdd_led(hdd_led),

	.DDRAM_BUSY(DDRAM_BUSY),
	.DDRAM_BURSTCNT(DDRAM_BURSTCNT),
	.DDRAM_ADDR(DDRAM_ADDR),
	.DDRAM_DOUT(DDRAM_DOUT),
	.DDRAM_DOUT_READY(DDRAM_DOUT_READY),
	.DDRAM_RD(DDRAM_RD),
	.DDRAM_DIN(DDRAM_DIN),
	.DDRAM_BE(DDRAM_BE),
	.DDRAM_WE(DDRAM_WE)
);

assign DDRAM_CLK = clk_sys;
assign UART_TXD  = status[6] ? midi_tx : ser_tx;
// RTS/CTS (TT, OSD): the pins are active low; without it RTS stays asserted
assign UART_RTS  = ser_hs & ~ser_rts;

// MIDI on the user port (sys/mt32pi.sv), whatever the UART option says: MIDI out
// to pin 1, MIDI in from pin 0 (or the MT32-pi's), and an MT32-pi's I2S audio
// mixed in once it has answered on I2C
wire [15:0] mt32_i2s_l, mt32_i2s_r;
wire        mt32_available, user_midi_rx;

mt32pi mt32pi
(
	.CLK_AUDIO(CLK_AUDIO),
	.CLK_VIDEO(CLK_VIDEO),
	.CE_PIXEL(CE_PIXEL),
	.VGA_VS(VGA_VS),
	.VGA_DE(VGA_DE),
	.USER_IN(USER_IN),
	.USER_OUT(USER_OUT),
	.reset(reset),
	.midi_tx(midi_tx),
	.midi_rx(user_midi_rx),
	.mt32_i2s_r(mt32_i2s_r),
	.mt32_i2s_l(mt32_i2s_l),
	.mt32_available(mt32_available),
	.mt32_mode_req(status[19]),
	.mt32_rom_req(status[21:20]),
	.mt32_sf_req(8'd0),
	.mt32_mode(), .mt32_rom(), .mt32_sf(), .mt32_newmode(),
	.mt32_lcd_en(), .mt32_lcd_pix(), .mt32_lcd_update()
);

function [15:0] mix(input signed [15:0] a, input signed [15:0] m);
	reg signed [16:0] sum;
	begin
		sum = a + m;
		mix = (sum[16] == sum[15]) ? sum[15:0] : {sum[16], {15{~sum[16]}}};
	end
endfunction

assign AUDIO_L = mt32_available ? mix(audio_l, mt32_i2s_l) : audio_l;
assign AUDIO_R = mt32_available ? mix(audio_r, mt32_i2s_r) : audio_r;

assign LED_USER = fdd_led;
assign LED_DISK = {1'b0, hdd_led};

///////////////////////   VIDEO    ///////////////////////////////

assign CLK_VIDEO = clk_sys;
assign CE_PIXEL  = ce_pix;

assign VGA_DE = ~(hblank | vblank);
assign VGA_HS = hs;
assign VGA_VS = vs;
assign VGA_R  = r;
assign VGA_G  = g;
assign VGA_B  = b;

endmodule
