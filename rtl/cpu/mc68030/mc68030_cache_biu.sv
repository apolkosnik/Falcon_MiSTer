// Motorola MC68030 On-Chip 256B I-Cache, 256B Write-Through D-Cache, 1-Deep Write-Pending
// Buffer, and Pure Synchronous posedge clk_80 S0..S5 Pin Bus Interface Unit (0 negedge FFs).
// Reference: MC68030UM/AD Sections 5, 6, 7, 8.2.

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE BALANCED" *)
module mc68030_cache_biu
	import mc68030_pkg::*;
#(
	parameter bit ENABLE_DCACHE = 1'b1
) (
	input  wire               clk_80,
	input  wire               clk_40,
	input  wire               ce_in,    // the processor's clock enable (sampled at posedge clk_40)
	input  wire               reset,

	// Cache control & external DMA snoop invalidation
	input  wire        [31:0] cacr,
	input  wire        [31:0] caar,
	input  wire               cacr_clear_apply,
	input  wire               cdis_n,
	input  wire               snoop_we,
	input  wire        [31:0] snoop_addr,

	// Instruction prefetch port (clk_40)
	input  wire               ifetch_req,
	input  wire        [31:0] ifetch_la,
	input  wire        [31:0] ifetch_pa,
	input  wire         [2:0] ifetch_fc,
	input  wire               ifetch_ci,
	input  wire               ifetch_mmu_ok,
	output logic              ifetch_ready,
	output logic       [31:0] ifetch_rdata,
	output logic              ifetch_berr,

	// Data / PMMU descriptor / CIR / IACK port (clk_40)
	input  wire               dmem_req,
	input  mem_op_t           dmem_op,
	input  wire        [31:0] dmem_la,
	input  wire        [31:0] dmem_pa,
	input  wire         [2:0] dmem_fc,
	input  op_size_t          dmem_size,
	input  wire               dmem_ci,
	input  wire               dmem_mmu_ok,
	input  wire        [31:0] dmem_wdata,
	input  wire               rmc_hold,
	input  wire               cpu_halted,
	input  wire               reset_pin_drive,
	input  wire               ipend_assert,
	input  wire               dmem_seq_next,

	output logic              dmem_ready,
	output logic       [31:0] dmem_rdata,
	output logic              dmem_berr,
	output logic              dmem_avec,
	output logic              wpb_empty,

	// Posted-write late fault & Format $A/$B bus state snapshot
	output logic              late_fault_valid,
	input  wire               late_fault_ack,
	output logic       [31:0] fault_addr_out,
	output logic       [31:0] fault_wdata_out,
	output logic       [15:0] fault_ssw_out,
	output logic       [71:0] wpb_save_state,
	input  wire               wpb_restore_en,
	input  wire        [71:0] wpb_restore_state,

	// Synchronized interrupt inputs (clk_40)
	output logic        [2:0] ipl_level,
	output logic              nmi_pend,
	input  wire               nmi_ack,

	// External MC68030 hardware pins (synchronous posedge clk_80 S0..S5)
	output logic       [31:0] a,
	output logic        [2:0] fc,
	output logic        [1:0] siz,
	output logic              rw,
	output logic              rmc_n,
	output logic              as_n,
	output logic              ds_n,
	output logic              dben_n,
	output logic              ecs_n,
	output logic              ocs_n,
	output logic              ciout_n,
	output logic              cbreq_n,
	output logic              bus_oe,
	output logic       [31:0] d_o,
	output logic              d_oe,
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
	output logic              bg_n,
	input  wire               bgack_n,
	input  wire         [2:0] ipl_n,
	output logic              ipend_n,
	output logic              reset_n_oe,
	output logic              refill_n,
	output logic              status_n
);

	// -----------------------------------------------------------------------
	// Constants & Encodings (MC68030UM Sections 6, 7, 8)
	// -----------------------------------------------------------------------
	localparam logic [1:0] SIZ_LONG  = 2'b00;
	localparam logic [1:0] SIZ_BYTE  = 2'b01;
	localparam logic [1:0] SIZ_WORD  = 2'b10;
	localparam logic [1:0] SIZ_3BYTE = 2'b11;

	localparam logic [1:0] PORT_8    = 2'd0;
	localparam logic [1:0] PORT_16   = 2'd1;
	localparam logic [1:0] PORT_32   = 2'd2;

	localparam int CACR_EI  = 0;
	localparam int CACR_FI  = 1;
	localparam int CACR_CEI = 2;
	localparam int CACR_CI  = 3;
	localparam int CACR_IBE = 4;
	localparam int CACR_ED  = 8;
	localparam int CACR_FD  = 9;
	localparam int CACR_CED = 10;
	localparam int CACR_CD  = 11;
	localparam int CACR_DBE = 12;
	localparam int CACR_WA  = 13;

	typedef enum logic [1:0] {
		OWN_NONE = 2'd0,
		OWN_WPB  = 2'd1,
		OWN_DU   = 2'd2,
		OWN_IF   = 2'd3
	} biu_owner_t;

	typedef enum logic [2:0] {
		DU_IDLE        = 3'd0,
		DU_WR_PART2    = 3'd1,
		DU_P1_HIT_LAT  = 3'd2,
		DU_P2_LOOKUP   = 3'd3,
		DU_BUS_REQ     = 3'd4,
		DU_BUS_WAIT    = 3'd5,
		DU_WAIT_CE_CLR = 3'd6
	} du_state_t;

	typedef enum logic [1:0] {
		IF_IDLE        = 2'd0,
		IF_BUS_REQ     = 2'd1,
		IF_BUS_WAIT    = 2'd2,
		IF_WAIT_CE_CLR = 2'd3
	} if_state_t;

	typedef enum logic [3:0] {
		BIU_IDLE        = 4'd0,
		BIU_S0          = 4'd1,
		BIU_S1          = 4'd2,
		BIU_S2          = 4'd3,
		BIU_S3_WAIT     = 4'd4,
		BIU_S3_END      = 4'd5,
		BIU_BURST_EVEN  = 4'd6,
		BIU_BURST_WAIT  = 4'd7,
		BIU_BURST_LATCH = 4'd8,
		BIU_BURST_ABORT = 4'd9,
		BIU_RETRY       = 4'd10,
		BIU_POST        = 4'd11
	} biu_state_t;

	// -----------------------------------------------------------------------
	// Pure Functions for Sizing, Byte-Lane Alignment & Port Extraction
	// -----------------------------------------------------------------------
	function automatic logic [2:0] op_size_bytes(input op_size_t sz);
		case (sz)
			SZ_BYTE: op_size_bytes = 3'd1;
			SZ_WORD: op_size_bytes = 3'd2;
			SZ_DEC:  op_size_bytes = 3'd3;
			default: op_size_bytes = 3'd4;
		endcase
	endfunction

	function automatic logic [1:0] bytes_to_siz(input logic [2:0] n);
		case (n)
			3'd1:    bytes_to_siz = SIZ_BYTE;
			3'd2:    bytes_to_siz = SIZ_WORD;
			3'd3:    bytes_to_siz = SIZ_3BYTE;
			default: bytes_to_siz = SIZ_LONG;
		endcase
	endfunction

	function automatic logic [2:0] siz_to_bytes(input logic [1:0] s);
		case (s)
			SIZ_BYTE:  siz_to_bytes = 3'd1;
			SIZ_WORD:  siz_to_bytes = 3'd2;
			SIZ_3BYTE: siz_to_bytes = 3'd3;
			default:   siz_to_bytes = 3'd4;
		endcase
	endfunction

	function automatic logic [3:0] portion_be(input logic [1:0] off, input logic [2:0] n);
		case (n)
			3'd1: begin
				case (off)
					2'd0:    portion_be = 4'b1000;
					2'd1:    portion_be = 4'b0100;
					2'd2:    portion_be = 4'b0010;
					default: portion_be = 4'b0001;
				endcase
			end
			3'd2: begin
				case (off)
					2'd0:    portion_be = 4'b1100;
					2'd1:    portion_be = 4'b0110;
					default: portion_be = 4'b0011;
				endcase
			end
			3'd3:    portion_be = (off == 2'd0) ? 4'b1110 : 4'b0111;
			default: portion_be = 4'b1111;
		endcase
	endfunction

	// MC68030UM Table 7-5 write data bus lane replication & D-cache lane alignment
	function automatic logic [31:0] table7_5_lanes(
		input logic [31:0] wdata,
		input logic  [2:0] rem_total,
		input logic  [1:0] off
	);
		logic [7:0] r0, r1, r2, r3;
		begin
			case (rem_total)
				3'd1: begin
					r0 = wdata[7:0];
					r1 = wdata[7:0];
					r2 = wdata[7:0];
					r3 = wdata[7:0];
				end
				3'd2: begin
					r0 = wdata[15:8];
					r1 = wdata[7:0];
					r2 = wdata[15:8];
					r3 = wdata[7:0];
				end
				3'd3: begin
					r0 = wdata[23:16];
					r1 = wdata[15:8];
					r2 = wdata[7:0];
					r3 = wdata[23:16];
				end
				default: begin
					r0 = wdata[31:24];
					r1 = wdata[23:16];
					r2 = wdata[15:8];
					r3 = wdata[7:0];
				end
			endcase

			case (off)
				2'b00:   table7_5_lanes = {r0, r1, r2, r3};
				2'b01:   table7_5_lanes = {r0, r0, r1, r2};
				2'b10:   table7_5_lanes = {r0, r1, r0, r1};
				default: table7_5_lanes = {r0, r0, r1, r0};
			endcase
		end
	endfunction

	function automatic logic [31:0] mask_rem_wdata(
		input logic [31:0] wdata,
		input logic  [2:0] rem_total
	);
		case (rem_total)
			3'd1:    mask_rem_wdata = {24'd0, wdata[7:0]};
			3'd2:    mask_rem_wdata = {16'd0, wdata[15:0]};
			3'd3:    mask_rem_wdata = {8'd0,  wdata[23:0]};
			default: mask_rem_wdata = wdata;
		endcase
	endfunction

	function automatic logic [31:0] extract_portion(
		input logic [31:0] entry,
		input logic  [1:0] off,
		input logic  [2:0] n
	);
		logic [31:0] sh;
		begin
			case (off)
				2'd0:    sh = entry;
				2'd1:    sh = {entry[23:0], 8'd0};
				2'd2:    sh = {entry[15:0], 16'd0};
				default: sh = {entry[7:0],  24'd0};
			endcase
			case (n)
				3'd1:    extract_portion = {24'd0, sh[31:24]};
				3'd2:    extract_portion = {16'd0, sh[31:16]};
				3'd3:    extract_portion = {8'd0,  sh[31:8]};
				default: extract_portion = sh;
			endcase
		end
	endfunction

	function automatic logic [31:0] combine_portions(
		input logic [23:0] p1,
		input logic [23:0] p2,
		input logic  [2:0] n2
	);
		case (n2)
			3'd1:    combine_portions = {p1[23:0], p2[7:0]};
			3'd2:    combine_portions = {p1[15:0], p2[15:0]};
			default: combine_portions = {p1[7:0],  p2[23:0]};
		endcase
	endfunction

	function automatic logic [2:0] port_moved_bytes(
		input logic [1:0] port,
		input logic [1:0] off,
		input logic [2:0] want
	);
		logic [2:0] cap;
		begin
			case (port)
				PORT_32: cap = 3'd4 - {1'b0, off};
				PORT_16: cap = 3'd2 - {2'd0, off[0]};
				default: cap = 3'd1;
			endcase
			port_moved_bytes = (want < cap) ? want : cap;
		end
	endfunction

	function automatic logic [3:0] port_supplied_be(
		input logic [1:0] port,
		input logic [1:0] off
	);
		case (port)
			PORT_32: port_supplied_be = 4'b1111;
			PORT_16: port_supplied_be = off[1] ? 4'b0011 : 4'b1100;
			default: begin
				case (off)
					2'd0:    port_supplied_be = 4'b1000;
					2'd1:    port_supplied_be = 4'b0100;
					2'd2:    port_supplied_be = 4'b0010;
					default: port_supplied_be = 4'b0001;
				endcase
			end
		endcase
	endfunction

	// MC68030UM Table 7-4 & Section 6.1.3.1 read byte-lane extraction
	function automatic logic [31:0] merge_port_read(
		input logic [31:0] old_ebuf,
		input logic  [1:0] port,
		input logic  [1:0] off,
		input logic [31:0] din
	);
		case (port)
			PORT_32: merge_port_read = din;
			PORT_16: merge_port_read = off[1] ? {old_ebuf[31:16], din[31:16]}
			                                  : {din[31:16], old_ebuf[15:0]};
			default: begin
				case (off)
					2'd0:    merge_port_read = {din[31:24], old_ebuf[23:0]};
					2'd1:    merge_port_read = {old_ebuf[31:24], din[31:24], old_ebuf[15:0]};
					2'd2:    merge_port_read = {old_ebuf[31:16], din[31:24], old_ebuf[7:0]};
					default: merge_port_read = {old_ebuf[31:8],  din[31:24]};
				endcase
			end
		endcase
	endfunction

	// First missing contiguous byte run in a partially filled 32-bit cache entry
	function automatic logic [4:0] first_missing_span(input logic [3:0] have_be);
		if (!have_be[3]) begin
			first_missing_span = {!have_be[2] ? (!have_be[1] ? (!have_be[0] ? 3'd4 : 3'd3) : 3'd2) : 3'd1, 2'd0};
		end else if (!have_be[2]) begin
			first_missing_span = {!have_be[1] ? (!have_be[0] ? 3'd3 : 3'd2) : 3'd1, 2'd1};
		end else if (!have_be[1]) begin
			first_missing_span = {!have_be[0] ? 3'd2 : 3'd1, 2'd2};
		end else if (!have_be[0]) begin
			first_missing_span = {3'd1, 2'd3};
		end else begin
			first_missing_span = 5'd0;
		end
	endfunction

	// -----------------------------------------------------------------------
	// Phase Alignment Detector (clk_80 = 2x clk_40, 0 ps VCO offset)
	// -----------------------------------------------------------------------
	logic clk40_tog;
	logic clk40_tog_d;

	initial begin
		clk40_tog   = 1'b0;
		clk40_tog_d = 1'b0;
	end

	always @(posedge clk_40) begin
		clk40_tog <= ~clk40_tog;
	end

	always @(posedge clk_80) begin
		clk40_tog_d <= clk40_tog;
	end

	// Falcon_MiSTer: the bus unit runs on the processor's clock enable as if the
	// clock itself were gated: it takes the rising edges of clk_40 with ce_in and
	// the falling edge after each of them.  (Upstream runs the pin state machine
	// on every edge, so a stretched processor clock did not stretch a bus cycle.)
	logic ce_f;
	initial ce_f = 1'b1;
	always @(posedge clk_40) ce_f <= ce_in || reset;

	wire ph_negedge40 = (clk40_tog != clk40_tog_d) && ce_f;             // odd states S1, S3, S5
	wire ph_posedge40 = (clk40_tog == clk40_tog_d) && (ce_in || reset); // even states S0, S2, S4
	wire ce           = 1'b1;   // both phases are already qualified
	wire ph_run       = ph_negedge40 || ph_posedge40;   // the cache RAMs keep their output while the clock is held

	// -----------------------------------------------------------------------
	// Cache Enable Signals
	// -----------------------------------------------------------------------
	wire ic_en      = cacr[CACR_EI] && cdis_n;
	wire ic_fill_ok = ic_en && !cacr[CACR_FI];
	wire dc_en      = ENABLE_DCACHE && cacr[CACR_ED] && cdis_n;
	wire dc_fill_ok = dc_en && !cacr[CACR_FD];
	wire dc_wa      = cacr[CACR_WA];

	// -----------------------------------------------------------------------
	// 256B I-Cache (1 M10K: 64 x 32b + 16 x 25b MLAB tag + 16 x 4b valid)
	// -----------------------------------------------------------------------
	(* ramstyle = "M10K" *) logic [31:0] ic_ram [0:63];
	logic [31:0] ic_ram_q;
	logic  [5:0] ic_ram_raddr;
	logic  [5:0] ic_ram_waddr;
	logic        ic_ram_we;
	logic [31:0] ic_ram_wdata;

	(* ramstyle = "MLAB, no_rw_check" *) logic [24:0] ic_tag_mem [0:15]; // {fc[2], pa[31:8]}
	logic        ic_tag_wpend;
	logic  [3:0] ic_tag_widx;
	logic [24:0] ic_tag_wval;
	logic  [3:0] ic_valid [0:15];

	assign ic_ram_raddr = ifetch_la[7:2];

	// Reset-free M10K read/write block
	always @(posedge clk_80) begin
		if (ic_ram_we) begin
			ic_ram[ic_ram_waddr] <= ic_ram_wdata;
		end
		if (ph_run) ic_ram_q <= ic_ram[ic_ram_raddr];
	end

	// -----------------------------------------------------------------------
	// 256B Write-Through D-Cache (4 Narrow 8-bit M10Ks + MLAB Tags)
	// -----------------------------------------------------------------------
	logic [31:0] dc_ram_q;
	logic  [5:0] dc_ram_raddr;
	logic  [5:0] dc_ram_waddr;
	logic  [3:0] dc_ram_we;
	logic [31:0] dc_ram_wdata;

	logic  [3:0] dc_valid [0:15];

	// Shared deferred BIU fill strobes (registered on ph_negedge40, committed on ph_posedge40;
	// t_pa_word[31:4] and t_fc hold steady across the ph_negedge40 -> ph_posedge40 boundary)
	logic        ic_fill_we_q;
	logic        dc_fill_we_q;
	logic        ic_inv_line_q;
	logic        dc_inv_line_q;
	logic  [1:0] biu_fill_word_q;

	// CPU write-through D-cache command (active on ph_negedge40)
	logic        dc_cpu_wr_req;
	logic [31:2] dc_cpu_wr_pa;
	logic  [2:0] dc_cpu_wr_fc;
	logic  [3:0] dc_cpu_wr_be;
	logic [31:0] dc_cpu_wr_data;
	logic        dc_cpu_inv_req;

	// Snoop tracker for in-flight D-cache line fills (line PA is always t_pa_word[31:4])
	logic        dc_inflight_active;
	logic  [3:0] dc_inflight_snooped;

	// Shared single-port MLAB read wires for I-cache and D-cache tags
	logic  [3:0] ic_tag_ridx;
	wire [24:0] ic_tag_rd   = (ic_tag_wpend && (ic_tag_widx == ic_tag_ridx))
	                        ? ic_tag_wval : ic_tag_mem[ic_tag_ridx];

	logic  [3:0] dc_tag_ridx;
	logic [26:0] dc_tag_rd;
	logic [23:0] dc_snoop_tag_rd;
	logic        dc_tag_we_req;
	logic  [3:0] dc_tag_we_idx;
	logic [26:0] dc_tag_we_val;

	generate
		if (ENABLE_DCACHE) begin : gen_dcache
			(* ramstyle = "M10K" *) logic [7:0] dc_ram_b3 [0:63];
			(* ramstyle = "M10K" *) logic [7:0] dc_ram_b2 [0:63];
			(* ramstyle = "M10K" *) logic [7:0] dc_ram_b1 [0:63];
			(* ramstyle = "M10K" *) logic [7:0] dc_ram_b0 [0:63];

			(* ramstyle = "MLAB, no_rw_check" *) logic [26:0] dc_tag_mem       [0:15];
			(* ramstyle = "MLAB, no_rw_check" *) logic [23:0] dc_snoop_tag_mem [0:15];
			logic        dc_tag_wpend;
			logic  [3:0] dc_tag_widx;
			logic [26:0] dc_tag_wval;

			initial begin
				dc_tag_wpend = 1'b0;
				dc_tag_widx  = 4'd0;
				dc_tag_wval  = 27'd0;
				for (int k = 0; k < 16; k++) begin
					dc_tag_mem[k]       = 27'd0;
					dc_snoop_tag_mem[k] = 24'd0;
				end
				for (int k = 0; k < 64; k++) begin
					dc_ram_b3[k] = 8'd0;
					dc_ram_b2[k] = 8'd0;
					dc_ram_b1[k] = 8'd0;
					dc_ram_b0[k] = 8'd0;
				end
			end

			assign dc_tag_rd = (dc_tag_wpend && (dc_tag_widx == dc_tag_ridx))
			                 ? dc_tag_wval : dc_tag_mem[dc_tag_ridx];
			assign dc_snoop_tag_rd = (dc_tag_wpend && (dc_tag_widx == snoop_addr[7:4]))
			                       ? dc_tag_wval[23:0] : dc_snoop_tag_mem[snoop_addr[7:4]];

			// 1-cycle deferred MLAB write with combinational read-during-write bypass
			always @(posedge clk_80) begin
				if (dc_tag_wpend) begin
					dc_tag_mem[dc_tag_widx]       <= dc_tag_wval;
					dc_snoop_tag_mem[dc_tag_widx] <= dc_tag_wval[23:0];
				end
				if (reset) begin
					dc_tag_wpend <= 1'b0;
				end else begin
					dc_tag_wpend <= dc_tag_we_req;
					if (dc_tag_we_req) begin
						dc_tag_widx <= dc_tag_we_idx;
						dc_tag_wval <= dc_tag_we_val;
					end
				end
			end

			always @(posedge clk_80) begin
				if (dc_ram_we[3]) dc_ram_b3[dc_ram_waddr] <= dc_ram_wdata[31:24];
				if (ph_run) dc_ram_q[31:24] <= dc_ram_b3[dc_ram_raddr];
			end

			always @(posedge clk_80) begin
				if (dc_ram_we[2]) dc_ram_b2[dc_ram_waddr] <= dc_ram_wdata[23:16];
				if (ph_run) dc_ram_q[23:16] <= dc_ram_b2[dc_ram_raddr];
			end

			always @(posedge clk_80) begin
				if (dc_ram_we[1]) dc_ram_b1[dc_ram_waddr] <= dc_ram_wdata[15:8];
				if (ph_run) dc_ram_q[15:8] <= dc_ram_b1[dc_ram_raddr];
			end

			always @(posedge clk_80) begin
				if (dc_ram_we[0]) dc_ram_b0[dc_ram_waddr] <= dc_ram_wdata[7:0];
				if (ph_run) dc_ram_q[7:0] <= dc_ram_b0[dc_ram_raddr];
			end
		end else begin : gen_no_dcache
			assign dc_ram_q        = 32'd0;
			assign dc_tag_rd       = 27'd0;
			assign dc_snoop_tag_rd = 24'd0;
		end
	endgenerate

	// -----------------------------------------------------------------------
	// Internal Controller & Pin BIU State Declarations
	// -----------------------------------------------------------------------
	du_state_t   du_state;
	if_state_t   if_state;
	biu_state_t  bst;
	biu_owner_t  biu_owner;

	// Data Unit active-portion registers (advanced in-place on split Portion 2)
	logic        du_is_wr;
	logic        du_is_iack;
	logic        du_is_rmw_rd;
	logic        du_is_rmw_wr;
	logic        du_rmw_hold;
	logic        du_use_rmc;
	logic        du_cachable;
	logic        du_burst_ok;
	logic        du_two;
	logic        du_stage;
	logic        du_ocs;
	logic        du_nocbreq;
	logic [31:8] du_la_hi;
	logic [31:0] du_pa;
	logic  [2:0] du_fc;
	logic        du_ci;
	logic  [2:0] du_n_cur;
	logic  [2:0] du_n1;
	logic  [2:0] du_total_cur;
	logic [23:0] du_part1_data;

	// Data Unit output handshake registers
	logic        du_hit_ready_q;
	logic  [1:0] du_hit_off_q;
	logic  [2:0] du_hit_nbytes_q;
	logic        du_hit_is_part2_q;
	logic        du_p1_from_bus_q;
	logic        du_done_ready_q;
	logic [31:0] du_bus_rdata_q;
	logic        du_berr_q;
	logic        du_avec_q;

	// I-Fetch Unit staging & output handshake registers
	logic [31:2] if_pa_word_q;
	logic  [2:0] if_fc_q;
	logic        if_ci_q;
	logic        if_aborted_q;
	logic        if_hit_ready_q;
	logic        if_done_ready_q;
	logic [31:0] if_bus_rdata_q;
	logic        if_berr_q;

	// 1-Deep Write-Pending Buffer (WPB: advanced in-place on split Portion 2)
	logic        wpb_valid;
	logic        wpb_two;
	logic        wpb_stage;
	logic [31:8] wpb_la_hi;
	logic [31:0] wpb_pa;
	logic  [2:0] wpb_fc;
	logic        wpb_ci;
	logic  [2:0] wpb_n_cur;
	logic  [2:0] wpb_n1;
	logic  [2:0] wpb_total_cur;
	logic [31:0] wpb_wdata;

	// Fault snapshot extra physical fields
	logic        fault_snap_valid_q;
	logic        fault_snap_ci_q;
	logic [31:8] fault_snap_pa_hi_q;

	// Locked RMW sequence tracker (supports TAS, CAS, dual-operand CAS2, and cross-256B splits)
	logic  [2:0] rmw_cnt;

	// Active Pin BIU transfer registers
	logic        t_valid;
	logic        t_rw;
	logic        t_is_iack;
	logic        t_rmc;
	logic        t_rmc_rel_end;
	logic        t_ciout;
	logic        t_cbreq;
	logic        t_ocs;
	logic        t_cache_fill;
	logic        t_is_icache;
	logic        t_fill_only;
	logic        t_nocache;
	logic        t_first_cyc;
	logic        t_op_reported;
	logic [31:2] t_pa_word;
	logic  [1:0] t_start_off;
	logic  [1:0] t_cur_off;
	logic  [2:0] t_fc;
	logic  [2:0] t_nbytes;
	logic  [2:0] t_rem;
	logic  [2:0] t_total;
	logic  [3:0] t_have;
	logic [31:0] t_ebuf;
	logic [31:0] t_wdata_q;

	// Cycle termination & burst registers
	logic  [1:0] term_port;
	logic        term_err;
	logic        term_retry;
	logic        term_avec;
	logic        term_ciin;
	logic        term_burst;
	logic  [1:0] burst_cnt;
	logic  [1:0] burst_word;
	logic        beat_ciin_lat;
	logic        beat_last_lat;
	logic        beat_clr_cbreq;

	// Pin driver & synchronizer registers
	logic        rmc_pin_q;
	logic        rmc_first_cyc_q;
	logic  [1:0] dsack_s;
	logic        berr_s;
	logic        halt_s;
	logic        avec_s;
	logic        br_s;
	logic        bgack_s;
	logic  [2:0] arb_state;
	logic        arb_g;
	logic        arb_t;
	logic        tristate_q;
	logic  [2:0] ipl_s1;
	logic  [2:0] ipl_s2;
	logic        ipend_q;
	logic        refill_pulse_q;

	// -----------------------------------------------------------------------
	// Combinational Decode & Zero-Adder Registered Cache Tag Lookup Mux
	// -----------------------------------------------------------------------
	wire [31:2] biu_fill_pa = {t_pa_word[31:4], biu_fill_word_q};
	wire        du_on_part2 = (du_state == DU_P2_LOOKUP) || (du_state == DU_WR_PART2);
	assign ic_tag_ridx  = ph_posedge40 ? biu_fill_pa[7:4] : ifetch_la[7:4];
	assign dc_ram_raddr = (du_state == DU_P2_LOOKUP) ? du_pa[7:2] : dmem_la[7:2];
	assign dc_tag_ridx  = ph_posedge40 ? biu_fill_pa[7:4] :
	                      du_on_part2  ? du_pa[7:4]       : dmem_la[7:4];

	// D-cache write-side hit evaluation (uses shared dc_tag_rd on ph_negedge40)
	wire [3:0] dc_wr_idx     = dc_cpu_wr_pa[7:4];
	wire [1:0] dc_wr_ent     = dc_cpu_wr_pa[3:2];
	wire       dc_wr_tag_hit = ENABLE_DCACHE && (dc_tag_rd == {dc_cpu_wr_fc, dc_cpu_wr_pa[31:8]});
	wire       dc_wr_hit     = dc_wr_tag_hit && dc_valid[dc_wr_idx][dc_wr_ent];
	wire       dc_wr_full_lw = (dc_cpu_wr_be == 4'b1111);
	wire       dc_wr_store   = ENABLE_DCACHE && dc_cpu_wr_req &&
	                           (dc_wr_hit || (dc_wa && dc_fill_ok && (dc_wr_full_lw || dc_wr_tag_hit)));
	wire       dc_wr_alloc   = ENABLE_DCACHE && dc_cpu_wr_req && !dc_wr_hit && dc_wa && dc_fill_ok && dc_wr_full_lw;
	wire       dc_wr_kill    = ENABLE_DCACHE && dc_cpu_wr_req && !dc_wr_hit && dc_wa && dc_fill_ok && !dc_wr_full_lw;

	// Single D-cache tag write command mux (ph_posedge40 BIU fill vs ph_negedge40 WA alloc)
	wire dc_fill_snoop_hit = dc_inflight_active && dc_inflight_snooped[biu_fill_word_q];
	wire dc_fill_tag_match = (dc_tag_rd == {t_fc, biu_fill_pa[31:8]});

	always_comb begin
		dc_tag_we_req = 1'b0;
		dc_tag_we_idx = 4'd0;
		dc_tag_we_val = 27'd0;
		if (ENABLE_DCACHE && !reset) begin
			if (ph_posedge40 && !dc_inv_line_q && dc_fill_we_q && !dc_fill_snoop_hit && !dc_fill_tag_match) begin
				dc_tag_we_req = 1'b1;
				dc_tag_we_idx = biu_fill_pa[7:4];
				dc_tag_we_val = {t_fc, biu_fill_pa[31:8]};
			end else if (ph_negedge40 && ce && dc_wr_alloc && !dc_wr_tag_hit && !(cacr_clear_apply && cacr[CACR_CD])) begin
				dc_tag_we_req = 1'b1;
				dc_tag_we_idx = dc_wr_idx;
				dc_tag_we_val = {dc_cpu_wr_fc, dc_cpu_wr_pa[31:8]};
			end
		end
	end

	// M10K write port muxing: Pin BIU fills commit on ph_posedge40; CPU write-throughs commit on ph_negedge40
	always_comb begin
		ic_ram_we    = ph_posedge40 && ic_fill_we_q && !reset;
		ic_ram_waddr = biu_fill_pa[7:2];
		ic_ram_wdata = t_ebuf;

		dc_ram_waddr = ph_posedge40 ? biu_fill_pa[7:2] : dc_cpu_wr_pa[7:2];
		dc_ram_wdata = ph_posedge40 ? t_ebuf           : dc_cpu_wr_data;
		if (ph_posedge40 && dc_fill_we_q && !reset) begin
			dc_ram_we = 4'b1111;
		end else if (ph_negedge40 && dc_wr_store && !reset) begin
			dc_ram_we = dc_cpu_wr_be;
		end else begin
			dc_ram_we = 4'b0000;
		end
	end

	// Incoming dmem_op decode
	wire d_is_rmw_rel = (dmem_op == MEM_RMW_REL);
	wire d_is_iack    = (dmem_op == MEM_IACK);
	wire d_is_cir_rd  = (dmem_op == MEM_CIR_RD);
	wire d_is_cir_wr  = (dmem_op == MEM_CIR_WR);
	wire d_is_cir     = d_is_cir_rd || d_is_cir_wr;
	wire d_is_pmmu_rd = (dmem_op == MEM_PMMU_RD);
	wire d_is_pmmu_wr = (dmem_op == MEM_PMMU_RMW_WR);
	wire d_is_pmmu    = d_is_pmmu_rd || d_is_pmmu_wr;
	wire d_is_rmw_rd  = (dmem_op == MEM_RMW_RD);
	wire d_is_rmw_wr  = (dmem_op == MEM_RMW_WR);

	wire d_is_wr = (dmem_op == MEM_WR_DATA) ||
	               (dmem_op == MEM_WR_SUPV_DATA) ||
	               (dmem_op == MEM_WR_DFC) ||
	               d_is_rmw_wr || d_is_cir_wr || d_is_pmmu_wr;

	// dmem_seq_next suppresses posting on cross-256B Phase 1 writes
	wire d_is_postable_wr = !dmem_seq_next &&
	                        ((dmem_op == MEM_WR_DATA) ||
	                         (dmem_op == MEM_WR_SUPV_DATA) ||
	                         ((dmem_op == MEM_WR_DFC) && (dmem_fc != 3'd7)));

	wire d_need_mmu      = !(d_is_rmw_rel || d_is_iack || d_is_cir || d_is_pmmu);
	wire [31:0] d_eff_pa = (d_is_iack || d_is_cir) ? dmem_la : dmem_pa;
	wire  [2:0] d_eff_fc = d_is_pmmu ? 3'b101 : ((d_is_iack || d_is_cir) ? 3'b111 : dmem_fc);
	wire        d_eff_ci = (d_is_iack || d_is_cir || d_is_pmmu) ? 1'b1 : dmem_ci;

	wire [2:0] d_op_bytes = d_is_iack ? 3'd1 : op_size_bytes(dmem_size);
	wire [2:0] d_avail_p1 = 3'd4 - {1'b0, dmem_la[1:0]};
	wire [2:0] d_p1_bytes = (d_op_bytes <= d_avail_p1) ? d_op_bytes : d_avail_p1;
	wire       d_two_part = !d_is_iack && (d_p1_bytes < d_op_bytes);
	wire [2:0] d_p2_bytes = d_op_bytes - d_p1_bytes;

	// Shared Single 30-bit Physical & 24-bit Logical Portion-2 Incrementers
	wire        s3_wpb_p2_adv = (bst == BIU_S3_END) && (biu_owner == OWN_WPB) && wpb_two && !wpb_stage;
	wire        s3_du_p2_adv  = (bst == BIU_S3_END) && (biu_owner == OWN_DU);
	wire [31:2] pa_inc_in     = s3_wpb_p2_adv ? wpb_pa[31:2] :
	                            ((du_state == DU_IDLE) ? d_eff_pa[31:2] : du_pa[31:2]);
	wire [31:2] pa_inc_out    = pa_inc_in + 30'd1;
	wire [31:8] la_hi_inc_in  = s3_wpb_p2_adv ? wpb_la_hi : (s3_du_p2_adv ? du_la_hi : dmem_la[31:8]);
	wire        la_hi_inc_c   = s3_wpb_p2_adv ? (&wpb_pa[7:2]) : (s3_du_p2_adv ? (&du_pa[7:2]) : (&dmem_la[7:2]));
	wire [31:8] la_hi_inc_out = la_hi_inc_in + {23'd0, la_hi_inc_c};

	// Busy & conservative WPB read-hit hazard interlocks (0 30-bit adders!)
	wire biu_cyc_active = (bst != BIU_IDLE) && (bst != BIU_RETRY) && (bst != BIU_POST);
	wire dburst_busy    = ((biu_owner == OWN_DU) && t_valid) || dc_fill_we_q;
	wire iburst_busy    = ((biu_owner == OWN_IF) && t_valid) || ic_fill_we_q;
	wire rmw_locked     = (rmw_cnt != 3'd0) || rmc_hold;

	wire wpb_p1_hazard = wpb_valid && (wpb_ci || (wpb_two && !wpb_stage) || (wpb_pa[31:2] == d_eff_pa[31:2]));
	wire wpb_p2_hazard = wpb_valid && (wpb_ci || (wpb_two && !wpb_stage) || (wpb_pa[31:2] == du_pa[31:2]));

	// Dedicated internal D-cache write lane crossbar & external pin write lane driver
	wire [31:0] dc_wr_src_wdata  = (du_state == DU_WR_PART2) ? wpb_wdata    : dmem_wdata;
	wire  [2:0] dc_wr_src_rem    = (du_state == DU_WR_PART2) ? du_total_cur : d_op_bytes;
	wire  [1:0] dc_wr_src_off    = (du_state == DU_WR_PART2) ? 2'b00        : dmem_la[1:0];
	wire  [2:0] dc_wr_src_n      = (du_state == DU_WR_PART2) ? du_n_cur     : d_p1_bytes;
	wire [31:0] t_active_wdata   = t_wdata_q;
	wire [31:0] dc_wr_lanes      = table7_5_lanes(dc_wr_src_wdata, dc_wr_src_rem, dc_wr_src_off);
	wire [31:0] biu_pin_wr_lanes = table7_5_lanes(t_active_wdata, t_total, t_cur_off);

	wire        end_eff_retry;
	wire        end_eff_err;
	wire        end_part_done;
	wire        s3_wpb_done    = (bst == BIU_S3_END) && !end_eff_retry && !end_eff_err && !term_avec &&
	                             end_part_done && !t_op_reported && (biu_owner == OWN_WPB) && !(wpb_two && !wpb_stage);
	wire        wpb_can_post   = !wpb_valid || s3_wpb_done;
	wire        wpb_repost_now = ce && !late_fault_valid && (du_state == DU_IDLE) &&
	                             dmem_req && (dmem_op != MEM_NOP) && !d_is_rmw_rel &&
	                             (!d_need_mmu || dmem_mmu_ok) && !dburst_busy &&
	                             d_is_postable_wr && s3_wpb_done;

	always_comb begin
		dc_cpu_wr_req  = 1'b0;
		dc_cpu_wr_pa   = (du_state == DU_WR_PART2) ? du_pa[31:2] : d_eff_pa[31:2];
		dc_cpu_wr_fc   = (du_state == DU_WR_PART2) ? du_fc       : d_eff_fc;
		dc_cpu_wr_be   = portion_be(dc_wr_src_off, dc_wr_src_n);
		dc_cpu_wr_data = dc_wr_lanes;
		dc_cpu_inv_req = 1'b0;

		if (!reset && ph_negedge40 && ce && !late_fault_valid && !dburst_busy) begin
			if ((du_state == DU_IDLE) && dmem_req && (dmem_op != MEM_NOP) && (!d_need_mmu || dmem_mmu_ok) &&
			    d_is_wr && (d_is_postable_wr ? wpb_can_post : !wpb_valid)) begin
				if (d_is_pmmu_wr) begin
					dc_cpu_inv_req = 1'b1;
				end else if (dc_en && !d_eff_ci && (d_eff_fc != 3'd7)) begin
					dc_cpu_wr_req = 1'b1;
				end
			end else if (du_state == DU_WR_PART2) begin
				if (dc_en && !du_ci && (du_fc != 3'd7)) begin
					dc_cpu_wr_req = 1'b1;
				end
			end
		end
	end

	// Unified read output extraction & portion assembly (shared by D$ hit and Pin BIU reads)
	wire        use_dc_ram_word  = du_hit_ready_q || (du_state == DU_P1_HIT_LAT);
	wire [31:0] dc_raw_word      = use_dc_ram_word ? dc_ram_q : du_bus_rdata_q;
	wire [31:0] dc_hit_extracted = extract_portion(dc_raw_word, du_hit_off_q, du_hit_nbytes_q);
	wire [31:0] dc_hit_assembled = du_berr_q
	                             ? (du_hit_is_part2_q ? {6'd0, 2'b11, du_part1_data} : 32'd0)
	                             : (du_hit_is_part2_q
	                                ? combine_portions(du_part1_data, dc_hit_extracted[23:0], du_hit_nbytes_q)
	                                : dc_hit_extracted);

	assign ifetch_ready = if_hit_ready_q || if_done_ready_q;
	assign ifetch_rdata = if_hit_ready_q ? ic_ram_q : if_bus_rdata_q;
	assign ifetch_berr  = if_berr_q;

	assign dmem_ready   = du_hit_ready_q || du_done_ready_q;
	assign dmem_rdata   = dc_hit_assembled;
	assign dmem_berr    = du_berr_q;
	assign dmem_avec    = du_avec_q;

	assign wpb_empty    = !wpb_valid && !(t_valid && !t_rw);

	// Format $A/$B WPB 72-bit state snapshot
	wire [31:0] wpb_cur_wdata = mask_rem_wdata(wpb_wdata, wpb_total_cur);

	always_comb begin
		if (wpb_valid) begin
			wpb_save_state = {1'b1, wpb_ci, 1'b0, bytes_to_siz(wpb_total_cur), wpb_fc, wpb_pa, wpb_cur_wdata};
		end else if (late_fault_valid || fault_snap_valid_q) begin
			wpb_save_state = {fault_snap_valid_q, fault_snap_ci_q, 1'b0,
			                  fault_ssw_out[5:4], fault_ssw_out[2:0],
			                  {fault_snap_pa_hi_q, fault_addr_out[7:0]}, fault_wdata_out};
		end else begin
			wpb_save_state = 72'd0;
		end
	end

	// External write data lane driver (driven strictly by Pin BIU registers)
	wire [31:8] t_owner_la_hi = (biu_owner == OWN_WPB) ? wpb_la_hi : du_la_hi;
	assign d_o        = biu_pin_wr_lanes;
	assign rmc_n      = ~rmc_pin_q;
	assign bus_oe     = ~tristate_q;
	assign ipend_n    = ~ipend_q;
	assign reset_n_oe = reset_pin_drive;
	assign status_n   = ~cpu_halted;

	// -----------------------------------------------------------------------
	// Pin BIU Cycle-End Evaluation Helpers (Evaluated in BIU_S3_END)
	// -----------------------------------------------------------------------
	assign      end_eff_retry = term_retry || (!berr_n && !halt_n);
	assign      end_eff_err   = (term_err || !berr_n) && !end_eff_retry;
	wire [31:0] end_ebuf_next = t_rw ? merge_port_read(t_ebuf, term_port, t_cur_off, d_i) : t_ebuf;
	wire  [3:0] end_have_next = t_rw ? (t_have | port_supplied_be(term_port, t_cur_off)) : t_have;
	wire  [4:0] end_miss_cur  = first_missing_span(t_have);
	wire  [2:0] end_want      = t_fill_only ? end_miss_cur[4:2] : t_rem;
	wire  [2:0] end_mv        = port_moved_bytes(term_port, t_cur_off, end_want);
	wire  [4:0] end_miss_next = first_missing_span(end_have_next);
	assign      end_part_done = !t_fill_only && (t_rem == end_mv);
	wire        end_want_fill = end_part_done && !term_burst && t_rw && t_cache_fill &&
	                            !t_nocache && !term_ciin && (end_have_next != 4'b1111);

	// Restored WPB helper decode
	wire [31:0] rest_pa       = wpb_restore_state[63:32];
	wire  [2:0] rest_bytes    = siz_to_bytes(wpb_restore_state[68:67]);
	wire  [2:0] rest_avail_p1 = 3'd4 - {1'b0, rest_pa[1:0]};
	wire  [2:0] rest_n0       = (rest_bytes <= rest_avail_p1) ? rest_bytes : rest_avail_p1;
	wire        rest_two      = (rest_n0 < rest_bytes);
	wire  [2:0] rest_n1       = rest_bytes - rest_n0;

	// Arbitration request gating (MC68030UM Section 7.7.4, Figure 7-61)
	wire arb_r = br_s && !rmc_pin_q;
	wire arb_a = bgack_s;
	wire biu_halt_gate = reset || cpu_halted || arb_t || arb_r || arb_a || tristate_q || halt_s || !halt_n;

	wire du_seq_chain = ce && dmem_seq_next && (du_state == DU_WAIT_CE_CLR) &&
	                    du_done_ready_q && !du_berr_q && !du_is_wr && !du_two &&
	                    !du_is_iack && !du_use_rmc && !dc_en && !dburst_busy &&
	                    !t_valid && !wpb_valid && !biu_halt_gate && !late_fault_valid &&
	                    ((bst == BIU_IDLE) || (bst == BIU_POST));

	// Shared Pin BIU cycle launch mux (priority: WPB -> du_seq_chain -> IF_BUS_REQ -> DU_BUS_REQ)
	wire        launch_if_req  = (if_state == IF_BUS_REQ) && !rmw_locked;
	wire        launch_from_if = !t_valid && !wpb_valid && !du_seq_chain && launch_if_req;
	wire        launch_from_du = !t_valid && !wpb_valid && (du_seq_chain || (!launch_if_req && (du_state == DU_BUS_REQ)));
	wire [31:0] launch_du_pa   = du_seq_chain ? {pa_inc_out, 2'b00} : du_pa;
	wire        launch_du_ocs  = du_seq_chain ? 1'b1 : du_ocs;
	wire [31:0] launch_pa      = t_valid        ? {t_pa_word, t_cur_off} :
	                             wpb_valid      ? wpb_pa                 :
	                             launch_from_du ? launch_du_pa           : {if_pa_word_q, 2'b00};
	wire  [2:0] launch_fc      = t_valid        ? t_fc   :
	                             wpb_valid      ? wpb_fc :
	                             launch_from_du ? du_fc  : if_fc_q;
	wire  [2:0] launch_tot_b   = t_valid        ? (t_fill_only ? end_miss_cur[4:2] : t_total) :
	                             wpb_valid      ? wpb_total_cur :
	                             launch_from_du ? du_total_cur  : 3'd4;
	wire  [1:0] launch_siz     = bytes_to_siz(launch_tot_b);
	wire        launch_rw      = t_valid        ? t_rw      :
	                             wpb_valid      ? 1'b0      :
	                             launch_from_du ? !du_is_wr : 1'b1;
	wire        launch_ciout   = t_valid        ? t_ciout                :
	                             wpb_valid      ? wpb_ci                 :
	                             launch_from_du ? (du_ci && !du_is_iack) : if_ci_q;
	wire        launch_ocs     = (bst == BIU_RETRY) ? 1'b0          :
	                             t_valid            ? t_ocs         :
	                             wpb_valid          ? !wpb_stage    :
	                             launch_from_du     ? launch_du_ocs : 1'b1;

	// Single-decoder line update signals for ic_valid and dc_valid
	logic       ic_upd_en;
	logic [3:0] ic_upd_line;
	logic [3:0] ic_upd_val;

	logic       dc_upd_en;
	logic [3:0] dc_upd_line;
	logic [3:0] dc_upd_val;

	always_comb begin
		ic_upd_en   = 1'b0;
		ic_upd_line = ph_posedge40 ? biu_fill_pa[7:4] : caar[7:4];
		ic_upd_val  = ic_valid[ic_upd_line];

		if (ph_posedge40) begin
			if (ic_inv_line_q) begin
				ic_upd_en  = 1'b1;
				ic_upd_val = 4'd0;
			end else if (ic_fill_we_q) begin
				ic_upd_en = 1'b1;
				if (ic_tag_rd == {t_fc[2], biu_fill_pa[31:8]}) begin
					ic_upd_val[biu_fill_word_q] = 1'b1;
				end else begin
					ic_upd_val = (4'b0001 << biu_fill_word_q);
				end
			end
		end else if (ce && cacr_clear_apply && cacr[CACR_CEI] && !cacr[CACR_CI]) begin
			ic_upd_en               = 1'b1;
			ic_upd_val[caar[3:2]]   = 1'b0;
		end

		dc_upd_en   = 1'b0;
		dc_upd_line = ph_posedge40 ? biu_fill_pa[7:4] :
		              (cacr_clear_apply && cacr[CACR_CED]) ? caar[7:4] : dc_wr_idx;
		dc_upd_val  = dc_valid[dc_upd_line];

		if (ENABLE_DCACHE) begin
			if (ph_posedge40) begin
				if (dc_inv_line_q) begin
					dc_upd_en  = 1'b1;
					dc_upd_val = 4'd0;
				end else if (dc_fill_we_q && !dc_fill_snoop_hit) begin
					dc_upd_en = 1'b1;
					if (dc_fill_tag_match) begin
						dc_upd_val[biu_fill_word_q] = 1'b1;
					end else begin
						dc_upd_val = (4'b0001 << biu_fill_word_q);
					end
				end
			end else if (ce) begin
				if (cacr_clear_apply && cacr[CACR_CED] && !cacr[CACR_CD]) begin
					dc_upd_en             = 1'b1;
					dc_upd_val[caar[3:2]] = 1'b0;
				end else if (dc_wr_alloc) begin
					dc_upd_en = 1'b1;
					if (dc_wr_tag_hit) begin
						dc_upd_val[dc_wr_ent] = 1'b1;
					end else begin
						dc_upd_val = (4'b0001 << dc_wr_ent);
					end
				end else if (dc_wr_kill || (dc_cpu_inv_req && (dc_tag_rd[23:0] == dc_cpu_wr_pa[31:8]))) begin
					dc_upd_en             = 1'b1;
					dc_upd_val[dc_wr_ent] = 1'b0;
				end
			end
		end
	end

	// -----------------------------------------------------------------------
	// Simulation / Power-Up Initialization
	// -----------------------------------------------------------------------
	initial begin
		for (int i = 0; i < 64; i++) begin
			ic_ram[i] = 32'd0;
		end
		for (int i = 0; i < 16; i++) begin
			ic_tag_mem[i] = 25'd0;
			ic_valid[i]   = 4'd0;
			dc_valid[i]   = 4'd0;
		end
		ic_tag_wpend        = 1'b0;
		ic_tag_widx         = 4'd0;
		ic_tag_wval         = 25'd0;

		ic_fill_we_q        = 1'b0;
		dc_fill_we_q        = 1'b0;
		ic_inv_line_q       = 1'b0;
		dc_inv_line_q       = 1'b0;
		biu_fill_word_q     = 2'd0;

		dc_inflight_active  = 1'b0;
		dc_inflight_snooped = 4'd0;

		du_state            = DU_IDLE;
		if_state            = IF_IDLE;
		bst                 = BIU_IDLE;
		biu_owner           = OWN_NONE;

		du_is_wr            = 1'b0;
		du_is_iack          = 1'b0;
		du_is_rmw_rd        = 1'b0;
		du_is_rmw_wr        = 1'b0;
		du_rmw_hold         = 1'b0;
		du_use_rmc          = 1'b0;
		du_cachable         = 1'b0;
		du_burst_ok         = 1'b0;
		du_two              = 1'b0;
		du_stage            = 1'b0;
		du_ocs              = 1'b0;
		du_nocbreq          = 1'b0;
		du_la_hi            = 24'd0;
		du_pa               = 32'd0;
		du_fc               = 3'd0;
		du_ci               = 1'b0;
		du_n_cur            = 3'd0;
		du_n1               = 3'd0;
		du_total_cur        = 3'd0;
		du_part1_data       = 24'd0;

		du_hit_ready_q      = 1'b0;
		du_hit_off_q        = 2'd0;
		du_hit_nbytes_q     = 3'd0;
		du_hit_is_part2_q   = 1'b0;
		du_p1_from_bus_q    = 1'b0;
		du_done_ready_q     = 1'b0;
		du_bus_rdata_q      = 32'd0;
		du_berr_q           = 1'b0;
		du_avec_q           = 1'b0;

		if_pa_word_q        = 30'd0;
		if_fc_q             = 3'd0;
		if_ci_q             = 1'b0;
		if_aborted_q        = 1'b0;
		if_hit_ready_q      = 1'b0;
		if_done_ready_q     = 1'b0;
		if_bus_rdata_q      = 32'd0;
		if_berr_q           = 1'b0;

		wpb_valid           = 1'b0;
		wpb_two             = 1'b0;
		wpb_stage           = 1'b0;
		wpb_la_hi           = 24'd0;
		wpb_pa              = 32'd0;
		wpb_fc              = 3'd0;
		wpb_ci              = 1'b0;
		wpb_n_cur           = 3'd0;
		wpb_n1              = 3'd0;
		wpb_total_cur       = 3'd0;
		wpb_wdata           = 32'd0;

		late_fault_valid    = 1'b0;
		fault_addr_out      = 32'd0;
		fault_wdata_out     = 32'd0;
		fault_ssw_out       = 16'd0;
		fault_snap_valid_q  = 1'b0;
		fault_snap_ci_q     = 1'b0;
		fault_snap_pa_hi_q  = 24'd0;

		rmw_cnt             = 3'd0;

		t_valid             = 1'b0;
		t_rw                = 1'b1;
		t_is_iack           = 1'b0;
		t_rmc               = 1'b0;
		t_rmc_rel_end       = 1'b0;
		t_ciout             = 1'b0;
		t_cbreq             = 1'b0;
		t_ocs               = 1'b0;
		t_cache_fill        = 1'b0;
		t_is_icache         = 1'b0;
		t_fill_only         = 1'b0;
		t_nocache           = 1'b0;
		t_first_cyc         = 1'b1;
		t_op_reported       = 1'b0;
		t_pa_word           = 30'd0;
		t_start_off         = 2'd0;
		t_cur_off           = 2'd0;
		t_fc                = 3'd0;
		t_nbytes            = 3'd0;
		t_rem               = 3'd0;
		t_total             = 3'd0;
		t_have              = 4'd0;
		t_ebuf              = 32'd0;
		t_wdata_q           = 32'd0;

		term_port           = PORT_32;
		term_err            = 1'b0;
		term_retry          = 1'b0;
		term_avec           = 1'b0;
		term_ciin           = 1'b0;
		term_burst          = 1'b0;
		burst_cnt           = 2'd0;
		burst_word          = 2'd0;
		beat_ciin_lat       = 1'b0;
		beat_last_lat       = 1'b0;
		beat_clr_cbreq      = 1'b0;

		rmc_pin_q           = 1'b0;
		rmc_first_cyc_q     = 1'b0;
		dsack_s             = 2'b00;
		berr_s              = 1'b0;
		halt_s              = 1'b0;
		avec_s              = 1'b0;
		br_s                = 1'b0;
		bgack_s             = 1'b0;
		arb_state           = 3'd0;
		arb_g               = 1'b0;
		arb_t               = 1'b0;
		tristate_q          = 1'b1;
		ipl_s1              = 3'd0;
		ipl_s2              = 3'd0;
		ipl_level           = 3'd0;
		nmi_pend            = 1'b0;
		ipend_q             = 1'b0;
		refill_pulse_q      = 1'b0;

		a                   = 32'd0;
		fc                  = 3'd0;
		siz                 = 2'b00;
		rw                  = 1'b1;
		as_n                = 1'b1;
		ds_n                = 1'b1;
		dben_n              = 1'b1;
		ecs_n               = 1'b1;
		ocs_n               = 1'b1;
		ciout_n             = 1'b1;
		cbreq_n             = 1'b1;
		d_oe                = 1'b0;
		bg_n                = 1'b1;
		refill_n            = 1'b1;
	end

	// -----------------------------------------------------------------------
	// Cache Tag MLABs, Valid Arrays & External DMA Snoop (posedge clk_80)
	// -----------------------------------------------------------------------
	always @(posedge clk_80) begin
		if (ic_tag_wpend) begin
			ic_tag_mem[ic_tag_widx] <= ic_tag_wval;
		end

		if (reset) begin
			ic_tag_wpend <= 1'b0;
			for (int i = 0; i < 16; i++) begin
				ic_valid[i] <= 4'd0;
				dc_valid[i] <= 4'd0;
			end
			dc_inflight_snooped <= 4'd0;
		end else begin
			ic_tag_wpend <= 1'b0;

			if (ph_posedge40 && !ic_inv_line_q && ic_fill_we_q &&
			    (ic_tag_rd != {t_fc[2], biu_fill_pa[31:8]})) begin
				ic_tag_wpend <= 1'b1;
				ic_tag_widx  <= biu_fill_pa[7:4];
				ic_tag_wval  <= {t_fc[2], biu_fill_pa[31:8]};
			end

			if (ph_negedge40 && ce && cacr_clear_apply && cacr[CACR_CI]) begin
				for (int i = 0; i < 16; i++) begin
					ic_valid[i] <= 4'd0;
				end
			end else if (ic_upd_en) begin
				ic_valid[ic_upd_line] <= ic_upd_val;
			end

			if (ENABLE_DCACHE) begin
				if (!dc_inflight_active) begin
					dc_inflight_snooped <= 4'd0;
				end else if (snoop_we && (snoop_addr[31:4] == t_pa_word[31:4])) begin
					dc_inflight_snooped[snoop_addr[3:2]] <= 1'b1;
				end

				if (ph_negedge40 && ce && cacr_clear_apply && cacr[CACR_CD]) begin
					for (int i = 0; i < 16; i++) begin
						dc_valid[i] <= 4'd0;
					end
				end else begin
					if (dc_upd_en) begin
						dc_valid[dc_upd_line] <= dc_upd_val;
					end
					if (snoop_we && (dc_snoop_tag_rd == snoop_addr[31:8])) begin
						dc_valid[snoop_addr[7:4]][snoop_addr[3:2]] <= 1'b0;
					end
				end
			end
		end
	end

	// -----------------------------------------------------------------------
	// Asynchronous Pin Samplers, 3-Wire Bus Arbitration & IRQ Synchronizer
	// -----------------------------------------------------------------------
	always @(posedge clk_80) begin
		// MC68030UM Section 7.1: async inputs sampled on falling edge of BCLK (ph_negedge40)
		if (ph_negedge40) begin
			dsack_s <= {~dsack1_n, ~dsack0_n};
			berr_s  <= ~berr_n;
			halt_s  <= ~halt_n;
			avec_s  <= ~avec_n;
			br_s    <= ~br_n;
			bgack_s <= ~bgack_n;
			bg_n    <= ~arb_g;

			if (reset) begin
				tristate_q <= 1'b1;
			end else if (arb_t) begin
				if (!biu_cyc_active && (!rmc_pin_q || arb_a)) begin
					tristate_q <= 1'b1;
				end
			end else begin
				tristate_q <= 1'b0;
			end

			if (ce) begin
				ipl_s1   <= ~ipl_n;
				ipl_s2   <= ipl_s1;
				refill_n <= ~refill_pulse_q;
			end
		end

		// MC68030UM Figure 7-61 3-wire bus arbitration (active during reset per Section 7.7)
		if (ph_posedge40) begin
			case (arb_state)
				3'd0: begin
					if (arb_a) begin
						arb_state <= 3'd4;
						arb_t     <= 1'b1;
					end else if (arb_r) begin
						arb_state <= 3'd1;
						arb_g     <= 1'b1;
						arb_t     <= 1'b1;
					end
				end
				3'd1: arb_state <= 3'd2;
				3'd2: begin
					if (arb_a || !arb_r) begin
						arb_state <= 3'd3;
						arb_g     <= 1'b0;
					end
				end
				3'd3: arb_state <= 3'd4;
				3'd4: begin
					if (arb_r) begin
						arb_state <= 3'd5;
						arb_g     <= 1'b1;
					end else if (!arb_a) begin
						arb_state <= 3'd0;
						arb_t     <= 1'b0;
					end
				end
				3'd5: arb_state <= 3'd6;
				3'd6: begin
					if (!arb_r) begin
						arb_state <= 3'd3;
						arb_g     <= 1'b0;
					end else if (!arb_a) begin
						arb_state <= 3'd2;
					end
				end
				default: begin
					arb_state <= 3'd0;
					arb_g     <= 1'b0;
					arb_t     <= 1'b0;
				end
			endcase

			if (reset) begin
				tristate_q <= 1'b1;
			end
		end

		// MC68030UM Section 8.1.9 interrupt level & NMI falling-edge recognizer (ph_posedge40 -> full 25ns clk_40 window)
		if (ph_posedge40) begin
			if (reset) begin
				ipl_level <= 3'd0;
				nmi_pend  <= 1'b0;
				ipend_q   <= 1'b0;
			end else if (ce) begin
				if (nmi_ack) begin
					nmi_pend <= 1'b0;
				end
				if (ipl_s1 == ipl_s2) begin
					if ((ipl_s2 == 3'd7) && (ipl_level != 3'd7)) begin
						nmi_pend <= 1'b1;
					end
					ipl_level <= ipl_s2;
				end
				ipend_q <= ipend_assert;
			end
		end
	end

	// -----------------------------------------------------------------------
	// Unified Data Unit, I-Fetch Unit, 1-Deep WPB & S0..S5 Pin BIU (posedge clk_80)
	// -----------------------------------------------------------------------
	always @(posedge clk_80) begin
		if (ph_posedge40) begin
			ic_fill_we_q  <= 1'b0;
			ic_inv_line_q <= 1'b0;
			dc_fill_we_q  <= 1'b0;
			dc_inv_line_q <= 1'b0;
		end

		if (ph_negedge40 && ce) begin
			refill_pulse_q <= 1'b0;
		end

		if (reset) begin
			du_state            <= DU_IDLE;
			if_state            <= IF_IDLE;
			bst                 <= BIU_IDLE;
			biu_owner           <= OWN_NONE;

			du_hit_ready_q      <= 1'b0;
			du_p1_from_bus_q    <= 1'b0;
			du_done_ready_q     <= 1'b0;
			du_berr_q           <= 1'b0;
			du_avec_q           <= 1'b0;

			if_aborted_q        <= 1'b0;
			if_hit_ready_q      <= 1'b0;
			if_done_ready_q     <= 1'b0;
			if_berr_q           <= 1'b0;

			wpb_valid           <= 1'b0;
			wpb_two             <= 1'b0;
			wpb_stage           <= 1'b0;

			late_fault_valid    <= 1'b0;
			fault_addr_out      <= 32'd0;
			fault_wdata_out     <= 32'd0;
			fault_ssw_out       <= 16'd0;
			fault_snap_valid_q  <= 1'b0;

			du_rmw_hold         <= 1'b0;
			rmw_cnt             <= 3'd0;
			t_valid             <= 1'b0;
			t_fill_only         <= 1'b0;
			t_op_reported       <= 1'b0;
			dc_inflight_active  <= 1'b0;

			rmc_pin_q           <= 1'b0;
			rmc_first_cyc_q     <= 1'b0;

			a                   <= 32'd0;
			fc                  <= 3'd0;
			siz                 <= 2'b00;
			rw                  <= 1'b1;
			as_n                <= 1'b1;
			ds_n                <= 1'b1;
			dben_n              <= 1'b1;
			ecs_n               <= 1'b1;
			ocs_n               <= 1'b1;
			ciout_n             <= 1'b1;
			cbreq_n             <= 1'b1;
			d_oe                <= 1'b0;
			ic_fill_we_q        <= 1'b0;
			ic_inv_line_q       <= 1'b0;
			dc_fill_we_q        <= 1'b0;
			dc_inv_line_q       <= 1'b0;
			refill_pulse_q      <= 1'b0;
		end else begin
			// ---------------------------------------------------------------
			// Late Fault Acknowledge & Format $B WPB State Restoration
			// ---------------------------------------------------------------
			if (ph_negedge40 && ce) begin
				if (late_fault_ack) begin
					late_fault_valid   <= 1'b0;
					fault_snap_valid_q <= 1'b0;
				end

				if (wpb_restore_en) begin
					late_fault_valid   <= 1'b0;
					fault_snap_valid_q <= 1'b0;
					if (wpb_restore_state[71]) begin
						wpb_valid     <= 1'b1;
						wpb_stage     <= 1'b0;
						wpb_two       <= rest_two;
						wpb_la_hi     <= rest_pa[31:8];
						wpb_pa        <= rest_pa;
						wpb_fc        <= wpb_restore_state[66:64];
						wpb_ci        <= wpb_restore_state[70];
						wpb_n_cur     <= rest_n0;
						wpb_n1        <= rest_n1;
						wpb_total_cur <= rest_bytes;
						wpb_wdata     <= wpb_restore_state[31:0];
					end else begin
						wpb_valid <= 1'b0;
					end
				end
			end

			// ---------------------------------------------------------------
			// RMC_n Lifecycle & Relinquish-and-Retry (MC68030UM 7.1.1, 7.5.2)
			// ---------------------------------------------------------------
			if (ph_posedge40) begin
				if (!biu_cyc_active && !t_valid && (rmw_cnt == 3'd0) && !rmc_hold) begin
					rmc_pin_q <= 1'b0;
				end
				if ((bst == BIU_RETRY) && rmc_first_cyc_q && br_s) begin
					rmc_pin_q <= 1'b0;
				end
			end

			// ---------------------------------------------------------------
			// Data Unit FSM (clk_40 synchronized via ph_negedge40 / ph_posedge40)
			// ---------------------------------------------------------------
			case (du_state)
				DU_IDLE: begin
					if (ph_negedge40 && ce && !late_fault_valid && dmem_req && (dmem_op != MEM_NOP)) begin
						if (d_is_rmw_rel) begin
							rmw_cnt           <= 3'd0;
							du_bus_rdata_q    <= 32'd0;
							du_hit_off_q      <= 2'd0;
							du_hit_nbytes_q   <= 3'd4;
							du_hit_is_part2_q <= 1'b0;
							du_berr_q         <= 1'b0;
							du_avec_q         <= 1'b0;
							du_done_ready_q   <= 1'b1;
							du_state          <= DU_WAIT_CE_CLR;
						end else if ((!d_need_mmu || dmem_mmu_ok) && !dburst_busy) begin
							if (dmem_op == MEM_WR_SUPV_DATA) begin
								rmw_cnt <= 3'd0;
							end
							if (d_is_postable_wr) begin
								if (wpb_can_post) begin
									wpb_two            <= d_two_part;
									wpb_stage          <= 1'b0;
									wpb_la_hi          <= dmem_la[31:8];
									wpb_pa             <= d_eff_pa;
									wpb_fc             <= d_eff_fc;
									wpb_ci             <= d_eff_ci;
									wpb_n_cur          <= d_p1_bytes;
									wpb_n1             <= d_p2_bytes;
									wpb_total_cur      <= d_op_bytes;
									wpb_wdata          <= dmem_wdata;
									fault_snap_valid_q <= 1'b0;

									if (!d_two_part) begin
										wpb_valid         <= 1'b1;
										du_bus_rdata_q    <= 32'd0;
										du_hit_off_q      <= 2'd0;
										du_hit_nbytes_q   <= 3'd4;
										du_hit_is_part2_q <= 1'b0;
										du_berr_q         <= 1'b0;
										du_avec_q         <= 1'b0;
										du_done_ready_q   <= 1'b1;
										du_state          <= DU_WAIT_CE_CLR;
									end else begin
										// Pre-advance DU to Portion 2 for D-cache write-through on next clock
										du_is_wr     <= 1'b0;
										du_pa        <= {pa_inc_out, 2'b00};
										du_fc        <= d_eff_fc;
										du_ci        <= d_eff_ci;
										du_n_cur     <= d_p2_bytes;
										du_total_cur <= d_p2_bytes;
										du_state     <= DU_WR_PART2;
									end
								end
							end else if (d_is_wr) begin
								// Non-posted synchronous write (RMW_WR, CIR_WR, PMMU_RMW_WR, FC=7 WR_DFC)
								if (!wpb_valid) begin
									du_is_wr     <= 1'b1;
									du_is_iack   <= 1'b0;
									du_is_rmw_rd <= 1'b0;
									du_is_rmw_wr <= d_is_rmw_wr;
									du_rmw_hold  <= dmem_seq_next;
									du_use_rmc   <= d_is_rmw_wr || d_is_pmmu_wr || rmc_hold;
									du_cachable  <= 1'b0;
									du_burst_ok  <= 1'b0;
									du_two       <= d_two_part;
									du_stage     <= 1'b0;
									du_ocs       <= 1'b1;
									du_nocbreq   <= 1'b0;
									du_la_hi     <= dmem_la[31:8];
									du_pa        <= d_eff_pa;
									du_fc        <= d_eff_fc;
									du_ci        <= d_eff_ci;
									du_n_cur     <= d_p1_bytes;
									du_n1        <= d_p2_bytes;
									du_total_cur <= d_op_bytes;
									wpb_wdata    <= dmem_wdata;
									du_state     <= DU_BUS_REQ;
								end
							end else begin
								// Read or IACK
								if (ENABLE_DCACHE && dc_en && !d_eff_ci && (d_eff_fc != 3'd7) &&
								    !d_is_rmw_rd && !d_is_iack && !d_is_cir && !d_is_pmmu &&
								    !wpb_p1_hazard &&
								    dc_valid[dmem_la[7:4]][dmem_la[3:2]] &&
								    (dc_tag_rd == {d_eff_fc, d_eff_pa[31:8]})) begin
									if (!d_two_part) begin
										du_hit_off_q      <= dmem_la[1:0];
										du_hit_nbytes_q   <= d_p1_bytes;
										du_hit_is_part2_q <= 1'b0;
										du_berr_q         <= 1'b0;
										du_avec_q         <= 1'b0;
										du_hit_ready_q    <= 1'b1;
										du_state          <= DU_WAIT_CE_CLR;
									end else begin
										// Portion 1 hit; pre-advance DU directly to Portion 2 registered address!
										du_is_wr        <= 1'b0;
										du_is_iack      <= 1'b0;
										du_is_rmw_rd    <= 1'b0;
										du_is_rmw_wr    <= 1'b0;
										du_use_rmc      <= rmc_hold;
										du_cachable     <= dc_fill_ok && !d_eff_ci && (d_eff_fc != 3'd7);
										du_burst_ok     <= dc_fill_ok && cacr[CACR_DBE] && !d_eff_ci && (d_eff_fc != 3'd7);
										du_two          <= 1'b1;
										du_stage        <= 1'b1;
										du_ocs          <= 1'b1;
										du_nocbreq      <= 1'b0;
										du_la_hi        <= la_hi_inc_out;
										du_pa           <= {pa_inc_out, 2'b00};
										du_fc           <= d_eff_fc;
										du_ci           <= d_eff_ci;
										du_n_cur        <= d_p2_bytes;
										du_n1           <= d_p2_bytes;
										du_total_cur    <= d_p2_bytes;
										du_hit_off_q    <= dmem_la[1:0];
										du_hit_nbytes_q <= d_p1_bytes;
										du_state        <= DU_P1_HIT_LAT;
									end
								end else begin
									du_is_wr     <= 1'b0;
									du_is_iack   <= d_is_iack;
									du_is_rmw_rd <= d_is_rmw_rd;
									du_is_rmw_wr <= 1'b0;
									du_rmw_hold  <= dmem_seq_next;
									du_use_rmc   <= d_is_rmw_rd || rmc_hold;
									du_cachable  <= dc_fill_ok && !d_eff_ci && (d_eff_fc != 3'd7) &&
									                !d_is_iack && !d_is_cir && !d_is_pmmu;
									du_burst_ok  <= dc_fill_ok && cacr[CACR_DBE] && !d_eff_ci && (d_eff_fc != 3'd7) &&
									                !d_is_rmw_rd && !d_is_iack && !d_is_cir && !d_is_pmmu &&
									                !(d_two_part && (dmem_la[3:2] == 2'b11));
									du_two       <= d_two_part;
									du_stage     <= 1'b0;
									du_ocs       <= 1'b1;
									du_nocbreq   <= 1'b0;
									du_la_hi     <= dmem_la[31:8];
									du_pa        <= d_eff_pa;
									du_fc        <= d_eff_fc;
									du_ci        <= d_eff_ci;
									du_n_cur     <= d_p1_bytes;
									du_n1        <= d_p2_bytes;
									du_total_cur <= d_op_bytes;
									du_state     <= DU_BUS_REQ;
								end
							end
						end
					end
				end

				DU_WR_PART2: begin
					if (ph_negedge40 && ce) begin
						if (late_fault_valid) begin
							du_state <= DU_IDLE;
						end else if (!du_is_wr) begin
							// Commit 2-portion posted write into WPB
							wpb_valid         <= 1'b1;
							du_bus_rdata_q    <= 32'd0;
							du_hit_off_q      <= 2'd0;
							du_hit_nbytes_q   <= 3'd4;
							du_hit_is_part2_q <= 1'b0;
							du_berr_q         <= 1'b0;
							du_avec_q         <= 1'b0;
							du_done_ready_q   <= 1'b1;
							du_state          <= DU_WAIT_CE_CLR;
						end else begin
							// Non-posted 2-portion RMW write Portion 2 proceeds to Pin BIU
							du_state <= DU_BUS_REQ;
						end
					end
				end

				DU_P1_HIT_LAT: begin
					if (ph_posedge40) begin
						du_part1_data <= dc_hit_extracted[23:0];
						du_state      <= DU_P2_LOOKUP;
					end
				end

				DU_P2_LOOKUP: begin
					if (ph_posedge40 && du_p1_from_bus_q) begin
						du_part1_data    <= dc_hit_extracted[23:0];
						du_p1_from_bus_q <= 1'b0;
					end
					if (ph_negedge40 && ce && !dburst_busy) begin
						if (late_fault_valid) begin
							du_state <= DU_IDLE;
						end else if (ENABLE_DCACHE && dc_en && !du_ci && (du_fc != 3'd7) &&
						             !wpb_p2_hazard &&
						             dc_valid[du_pa[7:4]][du_pa[3:2]] &&
						             (dc_tag_rd == {du_fc, du_pa[31:8]})) begin
							du_hit_off_q      <= 2'b00;
							du_hit_nbytes_q   <= du_n_cur;
							du_hit_is_part2_q <= 1'b1;
							du_berr_q         <= 1'b0;
							du_avec_q         <= 1'b0;
							du_hit_ready_q    <= 1'b1;
							du_state          <= DU_WAIT_CE_CLR;
						end else begin
							du_burst_ok <= dc_fill_ok && cacr[CACR_DBE] && !du_ci && (du_fc != 3'd7) && !du_nocbreq;
							du_state    <= DU_BUS_REQ;
						end
					end
				end

				DU_BUS_REQ: begin
					if (late_fault_valid) begin
						du_state <= DU_IDLE;
					end
				end

				DU_BUS_WAIT: begin
					// Handled by Pin BIU completion
				end

				DU_WAIT_CE_CLR: begin
					if (ph_posedge40) begin
						if (du_seq_chain) begin
							du_hit_ready_q  <= 1'b0;
							du_done_ready_q <= 1'b0;
							du_berr_q       <= 1'b0;
							du_avec_q       <= 1'b0;
							du_is_wr        <= 1'b0;
							du_pa           <= {pa_inc_out, 2'b00};
							du_ocs          <= 1'b0;
							du_state        <= DU_BUS_WAIT;
						end else if (ce) begin
							du_hit_ready_q  <= 1'b0;
							du_done_ready_q <= 1'b0;
							du_berr_q       <= 1'b0;
							du_avec_q       <= 1'b0;
							du_is_wr        <= 1'b0;
							du_state        <= DU_IDLE;
						end else if (du_hit_ready_q) begin
							du_bus_rdata_q  <= dc_ram_q;
							du_done_ready_q <= 1'b1;
							du_hit_ready_q  <= 1'b0;
						end
					end
				end

				default: du_state <= DU_IDLE;
			endcase

			// ---------------------------------------------------------------
			// Instruction Prefetch Unit FSM
			// ---------------------------------------------------------------
			case (if_state)
				IF_IDLE: begin
					if (ph_negedge40 && ce && !late_fault_valid && ifetch_req && ifetch_mmu_ok && !iburst_busy) begin
						if (ic_en && !ifetch_ci &&
						    ic_valid[ifetch_la[7:4]][ifetch_la[3:2]] &&
						    (ic_tag_rd == {ifetch_fc[2], ifetch_pa[31:8]})) begin
							if_hit_ready_q <= 1'b1;
							if_berr_q      <= 1'b0;
							if (ifetch_la[3:2] == 2'b00) begin
								refill_pulse_q <= 1'b1;
							end
							if_state <= IF_WAIT_CE_CLR;
						end else begin
							if_pa_word_q   <= ifetch_pa[31:2];
							if_fc_q        <= ifetch_fc;
							if_ci_q        <= ifetch_ci;
							if_aborted_q   <= 1'b0;
							refill_pulse_q <= 1'b1;
							if_state       <= IF_BUS_REQ;
						end
					end
				end

				IF_BUS_REQ: begin
					if (late_fault_valid || (ph_negedge40 && ce && !ifetch_req)) begin
						if_state <= IF_IDLE;
					end
				end

				IF_BUS_WAIT: begin
					if (ph_negedge40 && ce &&
					    (!ifetch_req || (ifetch_la[7:2] != if_pa_word_q[7:2]) || (ifetch_fc != if_fc_q))) begin
						if_aborted_q <= 1'b1;
					end
				end

				IF_WAIT_CE_CLR: begin
					if (ph_posedge40) begin
						if (ce) begin
							if_hit_ready_q  <= 1'b0;
							if_done_ready_q <= 1'b0;
							if_berr_q       <= 1'b0;
							if_state        <= IF_IDLE;
						end else if (if_hit_ready_q) begin
							if_bus_rdata_q  <= ic_ram_q;
							if_done_ready_q <= 1'b1;
							if_hit_ready_q  <= 1'b0;
						end
					end
				end

				default: if_state <= IF_IDLE;
			endcase

			// ---------------------------------------------------------------
			// Synchronous posedge clk_80 S0..S5 / Burst / Retry Pin BIU FSM
			// ---------------------------------------------------------------
			case (bst)
				BIU_IDLE, BIU_POST: begin
					if (ph_posedge40) begin
						d_oe   <= 1'b0;
						dben_n <= 1'b1;

						if (t_valid) begin
							// Continue multi-cycle dynamic bus sizing or narrow-port cache entry fill
							if (!biu_halt_gate) begin
								a       <= launch_pa;
								fc      <= launch_fc;
								siz     <= launch_siz;
								rw      <= launch_rw;
								ciout_n <= ~launch_ciout;
								ecs_n   <= 1'b0;
								ocs_n   <= ~launch_ocs;
								as_n    <= 1'b1;
								ds_n    <= 1'b1;
								cbreq_n <= 1'b1;
								t_ocs   <= 1'b0;
								if (t_rmc) begin
									rmc_pin_q <= 1'b1;
								end
								bst <= BIU_S0;
							end else begin
								bst <= BIU_IDLE;
							end
						end else begin
							biu_owner          <= OWN_NONE;
							dc_inflight_active <= 1'b0;

							if (!biu_halt_gate && !late_fault_valid &&
							    (wpb_valid || launch_from_if || launch_from_du)) begin
								t_valid       <= 1'b1;
								t_rw          <= launch_rw;
								t_ciout       <= launch_ciout;
								t_ocs         <= launch_ocs;
								t_fill_only   <= 1'b0;
								t_first_cyc   <= 1'b1;
								t_op_reported <= 1'b0;
								t_pa_word     <= launch_pa[31:2];
								t_start_off   <= launch_pa[1:0];
								t_cur_off     <= launch_pa[1:0];
								t_fc          <= launch_fc;
								t_total       <= launch_tot_b;
								t_have        <= 4'd0;
								t_ebuf        <= 32'd0;
								t_wdata_q     <= wpb_wdata;

								a       <= launch_pa;
								fc      <= launch_fc;
								siz     <= launch_siz;
								rw      <= launch_rw;
								ciout_n <= ~launch_ciout;
								ecs_n   <= 1'b0;
								ocs_n   <= ~launch_ocs;
								as_n    <= 1'b1;
								ds_n    <= 1'b1;
								cbreq_n <= 1'b1;
								bst     <= BIU_S0;

								if (wpb_valid) begin
									biu_owner     <= OWN_WPB;
									t_is_iack     <= 1'b0;
									t_rmc         <= 1'b0;
									t_rmc_rel_end <= 1'b0;
									t_cbreq       <= 1'b0;
									t_cache_fill  <= 1'b0;
									t_is_icache   <= 1'b0;
									t_nocache     <= 1'b1;
									t_nbytes      <= wpb_n_cur;
									t_rem         <= wpb_n_cur;
								end else if (launch_from_if) begin
									biu_owner     <= OWN_IF;
									if_state      <= IF_BUS_WAIT;
									t_is_iack     <= 1'b0;
									t_rmc         <= 1'b0;
									t_rmc_rel_end <= 1'b0;
									t_cbreq       <= ic_fill_ok && cacr[CACR_IBE] && !if_ci_q;
									t_cache_fill  <= ic_fill_ok && !if_ci_q;
									t_is_icache   <= 1'b1;
									t_nocache     <= 1'b0;
									t_nbytes      <= 3'd4;
									t_rem         <= 3'd4;
								end else begin
									biu_owner     <= OWN_DU;
									du_state      <= DU_BUS_WAIT;
									t_is_iack     <= du_is_iack;
									t_rmc         <= du_use_rmc;
									t_rmc_rel_end <= du_is_rmw_wr && !du_rmw_hold && (du_stage || !du_two) && (rmw_cnt <= 3'd1);
									t_cbreq       <= !du_seq_chain && !du_is_wr && du_burst_ok;
									t_cache_fill  <= !du_seq_chain && !du_is_wr && du_cachable;
									t_is_icache   <= 1'b0;
									t_nocache     <= 1'b0;
									t_nbytes      <= du_n_cur;
									t_rem         <= du_n_cur;
									du_ocs        <= 1'b0;

									if (!du_seq_chain && !du_is_wr && du_cachable) begin
										dc_inflight_active <= 1'b1;
									end
									if (du_use_rmc) begin
										rmc_pin_q <= 1'b1;
										if (du_is_rmw_rd && (rmw_cnt == 3'd0) && !du_stage) begin
											rmc_first_cyc_q <= 1'b1;
										end
									end
								end
							end else begin
								bst <= BIU_IDLE;
							end
						end
					end
				end

				// S0 -> S1 (ph_negedge40)
				BIU_S0: begin
					if (ph_negedge40) begin
						ecs_n <= 1'b1;
						ocs_n <= 1'b1;
						as_n  <= 1'b0;
						if (t_rw) begin
							ds_n <= 1'b0;
							if (t_cbreq && t_first_cyc && !t_fill_only) begin
								cbreq_n <= 1'b0;
							end
						end else begin
							d_oe   <= 1'b1;
							dben_n <= 1'b0;
						end
						bst <= BIU_S1;
					end
				end

				// S1 -> S2 (ph_posedge40): sample synchronous STERM_n / CBACK_n / CIIN_n
				BIU_S1: begin
					if (ph_posedge40) begin
						if (t_rw) begin
							dben_n <= 1'b0;
						end
						if (!sterm_n) begin
							term_port  <= PORT_32;
							term_err   <= 1'b0;
							term_retry <= 1'b0;
							term_avec  <= 1'b0;
							term_ciin  <= t_rw && !ciin_n && !t_is_iack;
							term_burst <= t_rw && !cbreq_n && !cback_n && ciin_n &&
							              t_cache_fill && t_first_cyc && !t_fill_only;
							bst        <= BIU_S3_END;
						end else begin
							bst <= BIU_S2;
						end
					end
				end

				// S2 -> S3 / Sw_odd (ph_negedge40): assert write DS_n
				BIU_S2: begin
					if (ph_negedge40) begin
						if (!t_rw) begin
							ds_n <= 1'b0;
						end
						bst <= BIU_S3_WAIT;
					end
				end

				// S3 / Sw_odd -> S4 / Sw_even (ph_posedge40): evaluate async DSACK/BERR/AVEC or sync STERM
				BIU_S3_WAIT: begin
					if (ph_posedge40) begin
						if ((dsack_s != 2'b00) || berr_s || (avec_s && t_is_iack)) begin
							term_port  <= (dsack_s == 2'b11) ? PORT_32 :
							              (dsack_s == 2'b10) ? PORT_16 : PORT_8;
							term_err   <= berr_s;
							term_retry <= berr_s && halt_s;
							term_avec  <= avec_s && t_is_iack && !berr_s;
							term_ciin  <= t_rw && !ciin_n && !t_is_iack;
							term_burst <= 1'b0;
							bst        <= BIU_S3_END;
						end else if (!sterm_n) begin
							term_port  <= PORT_32;
							term_err   <= 1'b0;
							term_retry <= 1'b0;
							term_avec  <= 1'b0;
							term_ciin  <= t_rw && !ciin_n && !t_is_iack;
							term_burst <= t_rw && !cbreq_n && !cback_n && ciin_n &&
							              t_cache_fill && t_first_cyc && !t_fill_only;
							bst        <= BIU_S3_END;
						end else begin
							bst <= BIU_S2;
						end
					end
				end

				// S3 (fast STERM) or S5 (DSACK / waited STERM) falling edge (ph_negedge40)
				BIU_S3_END: begin
					if (ph_negedge40) begin
						if (end_eff_retry) begin
							as_n    <= 1'b1;
							ds_n    <= 1'b1;
							cbreq_n <= 1'b1;
							if (t_rw) begin
								dben_n <= 1'b1;
							end
							bst <= BIU_RETRY;
						end else if (end_eff_err) begin
							as_n            <= 1'b1;
							ds_n            <= 1'b1;
							cbreq_n         <= 1'b1;
							if (t_rw) begin
								dben_n <= 1'b1;
							end
							rmc_first_cyc_q <= 1'b0;
							bst             <= BIU_POST;

							if (t_fill_only) begin
								// MC68030UM 6.1.3.1: error on fill-only completion cycle does not trap
								t_valid     <= 1'b0;
								t_fill_only <= 1'b0;
								t_nocache   <= 1'b1;
							end else begin
								t_valid <= 1'b0;
								if (t_cbreq && t_first_cyc) begin
									biu_fill_word_q <= t_pa_word[3:2];
									if (t_is_icache) begin
										ic_inv_line_q <= 1'b1;
									end else begin
										dc_inv_line_q <= 1'b1;
									end
								end

								if (biu_owner == OWN_WPB) begin
									late_fault_valid   <= 1'b1;
									fault_addr_out     <= {t_owner_la_hi, t_pa_word[7:2], t_cur_off};
									fault_wdata_out    <= mask_rem_wdata(t_active_wdata, t_total);
									fault_ssw_out      <= {7'd0, 1'b1, 1'b0, 1'b0, bytes_to_siz(t_total), 1'b0, t_fc};
									fault_snap_valid_q <= 1'b1;
									fault_snap_ci_q    <= t_ciout;
									fault_snap_pa_hi_q <= t_pa_word[31:8];
									wpb_valid          <= 1'b0;
								end else if (biu_owner == OWN_DU) begin
									fault_addr_out    <= {t_owner_la_hi, t_pa_word[7:2], t_cur_off};
									fault_wdata_out   <= t_rw ? 32'd0 : mask_rem_wdata(t_active_wdata, t_total);
									fault_ssw_out     <= {7'd0, 1'b1, t_rmc, t_rw, bytes_to_siz(t_total), 1'b0, t_fc};
									rmw_cnt           <= 3'd0;
									rmc_pin_q         <= 1'b0;
									du_hit_is_part2_q <= (t_rw && du_two && du_stage);
									du_berr_q         <= 1'b1;
									du_avec_q         <= 1'b0;
									du_done_ready_q   <= 1'b1;
									du_state          <= DU_WAIT_CE_CLR;
								end else if (biu_owner == OWN_IF) begin
									if (ifetch_req && !if_aborted_q &&
									    (ifetch_la[7:2] == if_pa_word_q[7:2]) && (ifetch_fc == if_fc_q)) begin
										if_bus_rdata_q  <= 32'd0;
										if_berr_q       <= 1'b1;
										if_done_ready_q <= 1'b1;
										if_state        <= IF_WAIT_CE_CLR;
									end else begin
										if_state <= IF_IDLE;
									end
								end
							end
						end else if (term_avec) begin
							as_n              <= 1'b1;
							ds_n              <= 1'b1;
							cbreq_n           <= 1'b1;
							dben_n            <= 1'b1;
							rmc_first_cyc_q   <= 1'b0;
							t_valid           <= 1'b0;
							du_bus_rdata_q    <= 32'd0;
							du_hit_off_q      <= 2'd0;
							du_hit_nbytes_q   <= 3'd4;
							du_hit_is_part2_q <= 1'b0;
							du_berr_q         <= 1'b0;
							du_avec_q         <= 1'b1;
							du_done_ready_q   <= 1'b1;
							du_state          <= DU_WAIT_CE_CLR;
							bst               <= BIU_POST;
						end else begin
							// Successful cycle completion
							rmc_first_cyc_q <= 1'b0;
							t_first_cyc     <= 1'b0;
							if (term_ciin) begin
								t_nocache <= 1'b1;
							end
							if (t_rw) begin
								t_ebuf <= end_ebuf_next;
								t_have <= end_have_next;
							end

							// Deliver operand to CPU once critical portion bytes are complete
							if (end_part_done && !t_op_reported) begin
								t_op_reported <= 1'b1;
								if (biu_owner == OWN_WPB) begin
									if (wpb_two && !wpb_stage) begin
										wpb_stage     <= 1'b1;
										wpb_la_hi     <= la_hi_inc_out;
										wpb_pa        <= {pa_inc_out, 2'b00};
										wpb_n_cur     <= wpb_n1;
										wpb_total_cur <= wpb_n1;
									end else if (!(wpb_repost_now && !d_two_part)) begin
										wpb_valid <= 1'b0;
									end
								end else if (biu_owner == OWN_DU) begin
									if (du_is_iack) begin
										du_bus_rdata_q    <= d_i;
										du_hit_off_q      <= (term_port == PORT_32) ? 2'd3 :
										                     (term_port == PORT_16) ? 2'd1 : 2'd0;
										du_hit_nbytes_q   <= 3'd1;
										du_hit_is_part2_q <= 1'b0;
										du_berr_q         <= 1'b0;
										du_avec_q         <= 1'b0;
										du_done_ready_q   <= 1'b1;
										du_state          <= DU_WAIT_CE_CLR;
									end else if (du_two && !du_stage) begin
										// Advance DU in-place to Portion 2 registered address!
										du_stage     <= 1'b1;
										du_la_hi     <= la_hi_inc_out;
										du_pa        <= {pa_inc_out, 2'b00};
										du_n_cur     <= du_n1;
										du_total_cur <= du_n1;
										if (!du_is_wr) begin
											du_bus_rdata_q   <= end_ebuf_next;
											du_hit_off_q     <= t_start_off;
											du_hit_nbytes_q  <= t_nbytes;
											du_p1_from_bus_q <= 1'b1;
											du_nocbreq       <= t_cbreq && term_ciin;
											du_state         <= DU_P2_LOOKUP;
										end else if (dc_en && !du_ci && (du_fc != 3'd7)) begin
											du_state <= DU_WR_PART2;
										end else begin
											du_state <= DU_BUS_REQ;
										end
									end else begin
										if (!du_rmw_hold) begin
											if (du_is_rmw_rd && (rmw_cnt != 3'd7)) begin
												rmw_cnt <= rmw_cnt + 3'd1;
											end else if (du_is_rmw_wr && (rmw_cnt != 3'd0)) begin
												rmw_cnt <= rmw_cnt - 3'd1;
												if (t_rmc_rel_end && !rmc_hold) begin
													rmc_pin_q <= 1'b0;
												end
											end
										end
										if (du_is_wr) begin
											du_bus_rdata_q    <= 32'd0;
											du_hit_off_q      <= 2'd0;
											du_hit_nbytes_q   <= 3'd4;
											du_hit_is_part2_q <= 1'b0;
										end else begin
											du_bus_rdata_q    <= end_ebuf_next;
											du_hit_off_q      <= t_start_off;
											du_hit_nbytes_q   <= t_nbytes;
											du_hit_is_part2_q <= du_two;
										end
										du_berr_q       <= 1'b0;
										du_avec_q       <= 1'b0;
										du_done_ready_q <= 1'b1;
										du_state        <= DU_WAIT_CE_CLR;
									end
								end else if (biu_owner == OWN_IF) begin
									if (ifetch_req && !if_aborted_q &&
									    (ifetch_la[7:2] == if_pa_word_q[7:2]) && (ifetch_fc == if_fc_q)) begin
										if_bus_rdata_q  <= end_ebuf_next;
										if_berr_q       <= 1'b0;
										if_done_ready_q <= 1'b1;
										if_state        <= IF_WAIT_CE_CLR;
									end else begin
										if_state <= IF_IDLE;
									end
								end
							end

							if (term_burst) begin
								// Enter 4-longword wrap-around burst fill (MC68030UM 7.3.7 S4..S9)
								if (!term_ciin && t_cache_fill) begin
									biu_fill_word_q <= t_pa_word[3:2];
									if (t_is_icache) begin
										ic_fill_we_q <= 1'b1;
									end else begin
										dc_fill_we_q <= 1'b1;
									end
								end
								burst_cnt  <= 2'd0;
								burst_word <= t_pa_word[3:2] + 2'd1;
								bst        <= BIU_BURST_EVEN;
							end else begin
								as_n    <= 1'b1;
								ds_n    <= 1'b1;
								cbreq_n <= 1'b1;
								if (t_rw) begin
									dben_n <= 1'b1;
								end
								bst <= BIU_POST;

								if (t_fill_only) begin
									if (term_ciin || (end_have_next == 4'b1111)) begin
										t_valid     <= 1'b0;
										t_fill_only <= 1'b0;
										if (!term_ciin && !t_nocache && (end_have_next == 4'b1111)) begin
											biu_fill_word_q <= t_pa_word[3:2];
											if (t_is_icache) begin
												ic_fill_we_q <= 1'b1;
											end else begin
												dc_fill_we_q <= 1'b1;
											end
										end
									end else begin
										t_cur_off <= end_miss_next[1:0];
									end
								end else if (!end_part_done) begin
									t_cur_off <= t_cur_off + end_mv[1:0];
									t_rem     <= t_rem - end_mv;
									t_total   <= t_total - end_mv;
								end else if (end_want_fill) begin
									t_fill_only <= 1'b1;
									t_cur_off   <= end_miss_next[1:0];
								end else begin
									t_valid <= 1'b0;
									if (t_rw && t_cache_fill && !t_nocache && !term_ciin && (end_have_next == 4'b1111)) begin
										biu_fill_word_q <= t_pa_word[3:2];
										if (t_is_icache) begin
											ic_fill_we_q <= 1'b1;
										end else begin
											dc_fill_we_q <= 1'b1;
										end
									end
								end
							end
						end
					end
				end

				// Burst follow-on beat STERM check (ph_posedge40: S4, S6, S8, or Sw_even)
				BIU_BURST_EVEN: begin
					if (ph_posedge40) begin
						if (berr_s) begin
							bst <= BIU_BURST_ABORT;
						end else if (!sterm_n) begin
							beat_ciin_lat  <= !ciin_n;
							beat_last_lat  <= (burst_cnt == 2'd2) || cback_n || !ciin_n;
							beat_clr_cbreq <= (burst_cnt == 2'd1);
							burst_cnt      <= burst_cnt + 2'd1;
							bst            <= BIU_BURST_LATCH;
						end else if (cback_n) begin
							bst <= BIU_BURST_ABORT;
						end else begin
							bst <= BIU_BURST_WAIT;
						end
					end
				end

				// Burst wait odd half-clock (ph_negedge40)
				BIU_BURST_WAIT: begin
					if (ph_negedge40) begin
						bst <= BIU_BURST_EVEN;
					end
				end

				// Burst follow-on beat data latch (ph_negedge40: S5, S7, S9)
				BIU_BURST_LATCH: begin
					if (ph_negedge40) begin
						if (!berr_n) begin
							// MC68030UM 7.5.1: late /BERR on beat 2..4 silently aborts burst
							as_n    <= 1'b1;
							ds_n    <= 1'b1;
							cbreq_n <= 1'b1;
							dben_n  <= 1'b1;
							t_valid <= 1'b0;
							bst     <= BIU_POST;
						end else begin
							if (!beat_ciin_lat && t_cache_fill) begin
								biu_fill_word_q <= burst_word;
								t_ebuf          <= d_i;
								if (t_is_icache) begin
									ic_fill_we_q <= 1'b1;
								end else begin
									dc_fill_we_q <= 1'b1;
								end
							end
							burst_word <= burst_word + 2'd1;
							if (beat_clr_cbreq) begin
								cbreq_n <= 1'b1;
							end
							if (beat_last_lat) begin
								as_n    <= 1'b1;
								ds_n    <= 1'b1;
								cbreq_n <= 1'b1;
								dben_n  <= 1'b1;
								t_valid <= 1'b0;
								bst     <= BIU_POST;
							end else begin
								bst <= BIU_BURST_EVEN;
							end
						end
					end
				end

				// Burst aborted without STERM (CBACK negated or BERR asserted during burst wait)
				BIU_BURST_ABORT: begin
					if (ph_negedge40) begin
						as_n    <= 1'b1;
						ds_n    <= 1'b1;
						cbreq_n <= 1'b1;
						dben_n  <= 1'b1;
						t_valid <= 1'b0;
						bst     <= BIU_POST;
					end
				end

				// Hardware bus retry (/BERR + /HALT): wait for /HALT negation and bus ownership
				BIU_RETRY: begin
					if (ph_posedge40) begin
						d_oe   <= 1'b0;
						dben_n <= 1'b1;
						if (!biu_halt_gate) begin
							a       <= launch_pa;
							fc      <= launch_fc;
							siz     <= launch_siz;
							rw      <= launch_rw;
							ciout_n <= ~launch_ciout;
							ecs_n   <= 1'b0;
							ocs_n   <= ~launch_ocs;
							as_n    <= 1'b1;
							ds_n    <= 1'b1;
							cbreq_n <= 1'b1;
							if (t_rmc) begin
								rmc_pin_q <= 1'b1;
							end
							bst <= BIU_S0;
						end
					end
				end

				default: bst <= BIU_IDLE;
			endcase
		end
	end

	wire _unused_ok = &{1'b0, cacr[31:14], cacr[7:5], caar[31:8], caar[1:0],
		snoop_we, snoop_addr, ifetch_la[31:8], ifetch_la[1:0], ifetch_pa[1:0], ifetch_fc[1:0],
		wpb_restore_state[69], end_miss_cur[1:0], end_miss_next[4:2],
		dc_ram_raddr, dc_ram_waddr, dc_ram_we, dc_ram_wdata,
		dc_inv_line_q, dc_inflight_active, dc_inflight_snooped,
		dc_cpu_inv_req, dc_tag_ridx, dc_tag_we_req, dc_tag_we_idx, dc_tag_we_val,
		dc_snoop_tag_rd, dc_upd_en, dc_upd_line, dc_upd_val};

endmodule
