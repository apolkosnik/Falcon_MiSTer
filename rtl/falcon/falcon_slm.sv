// falcon_slm.sv - an Atari SLM laser printer on the TT's ACSI bus, handed to the HPS.
//
// The TT keeps the ST's DMA chip for the floppy and the ACSI port; the SLM804 hangs on
// that port.  It has no page memory: the computer renders the page and the printer
// takes it by DMA while the paper moves.  This is the printer's side of the bus: it
// answers the commands Atari's SLM.SYS sends, takes the page out of the DMA chip's
// FIFO at the engine's speed and puts it in a ring in DDR3 (port m_*, the arbiter's d3
// port), from where tools/falcon_slm on the HPS makes an image of it or prints it.
//
// Behavioural reference: Hatari src/slm.c (Slm_WriteCommandByte, Slm_ReadCommandByte,
// Slm_Command, Slm_DmaTransfer, Slm_InterruptHandler).
//
//   INQUIRY     $12  "PAGE PRINTER", read byte by byte after the status when control
//                    bit 7 is set.  With it clear the driver wants the reply by DMA:
//                    that gets status 2 and no data, and the driver asks again the
//                    other way.  (The DMA chip reaches ST RAM only, and the driver's
//                    buffer is wherever it was loaded: in TT RAM it would see nothing.)
//   MODE SENSE  $1A  status, then 10 and ten bytes: lines, dots per line
//   MODE SELECT $15  control bit 7 set: no data; clear: a length and that many bytes
//   PRINT       $0A  byte 4 not 0: more copies follow until a $1B.  The page is then
//                    taken by DMA; at its end the interrupt and the status
//   $1B              the next page is the last copy
//   REQUEST SENSE $03  one byte after the command: 0, no error (Calamus's driver asks
//                    before it prints, and calls the printer off line without an answer)
//   anything else    no answer, as an empty ID (the boot ROM's read of sector 0)
//
// The interrupt of PRINT's last byte goes away when the DMA chip is switched to DMA out:
// SLM.SYS waits for that interrupt, Calamus's driver takes any interrupt after its
// switch for the end of the page.
//
//   guest $EC0000 MAGIC $534C "SL" (HPS)   $EC0002 HEARTBEAT (HPS, ten a second)
//         $EC0004 HEAD (here): words put in the ring, a free-running count
//         $EC0006 TAIL (HPS): words taken out
//         $EC0008 WIDTH (HPS): dots per line, a multiple of 32
//         $EC000A LINES (HPS): a multiple of 4
//         $EC000C PAGES (here): pages that ended whole, a free-running count
//         $EC000E LOST (here): pages given up (the data ran dry, or a reset): the
//                 words since the last whole page are not a page
//         $EC0010 CMDS (here): commands taken, a free-running count
//         $EC0012 LAST (here): the last one's first byte, and its sixth
//         $EC8000 + 2*n ring entry n (0..16383), two bytes of the page, first one high
//
// 16-bit words in guest byte order.  Without the HPS program (no MAGIC, or a HEARTBEAT
// that stands still for a second) there is no printer on the bus.  A full ring holds
// the paper: nothing is taken, and that time does not count as the data running dry.
module falcon_slm #(
	parameter CLK_HZ   = 32000000,
	parameter BLOCK_HZ = 8772         // 8 pages a minute: 16 bytes every 114 us
) (
	input             clk,
	input             por,        // FPGA configuration only
	input             reset,      // the machine's reset
	input             enable,
	input       [2:0] id,         // the printer's ACSI ID

	// the DMA chip's hard disk side: one clock per access of $FF8604
	input             acc,
	input             we,
	input             a1,
	input       [7:0] wdata,
	output      [7:0] rdata,      // for a read, before its access clock
	output reg        selected,
	output reg        irq_set,
	output reg        irq_clr,
	// its FIFO, RAM -> printer
	output reg        pull_req,
	input       [7:0] pull_byte,
	input             pull_ack,
	input             dma_run,    // the DMA chip is set to DMA out to this side

	output reg        m_req,
	output reg        m_we,
	output reg [23:1] m_addr,
	output reg [15:0] m_wdata,
	input      [15:0] m_rdata,
	input             m_ack
);

localparam [23:0] MB     = 24'hEC0000;
localparam [15:0] MAGIC  = 16'h534C;
localparam [15:0] FULL   = 16'd16320;
localparam integer POLL  = CLK_HZ / 250;       // 4 ms
localparam [7:0]  STALE  = 8'd250;             // polls without a new HEARTBEAT: 1 s
localparam integer BLOCK_CLKS = CLK_HZ / BLOCK_HZ;
localparam [6:0]  DRY_MAX = 7'd64;             // block times with nothing to take
localparam [6:0]  TAKE_TO = 7'd100;            // clocks a block may take to leave the FIFO

localparam [7:0] ST_OK = 8'h00, ST_ERROR = 8'h02, ST_UNDERRUN = 8'h08;

// ---- the HPS side ----
localparam [3:0] S_IDLE = 4'd0, S_WAIT = 4'd1, S_WR2 = 4'd2, S_WR3 = 4'd3,
                 S_P1 = 4'd4, S_P2 = 4'd5, S_P3 = 4'd6, S_P4 = 4'd7, S_P5 = 4'd8, S_P6 = 4'd9,
                 S_C2 = 4'd10, S_D2 = 4'd11, S_D3 = 4'd12, S_P7 = 4'd13, S_P8 = 4'd14;
reg  [3:0] st = S_IDLE, ret;
reg [15:0] q;
reg [15:0] head = 16'd0, tail = 16'd0, hb = 16'd0;
reg [15:0] pages = 16'd0, lost = 16'd0;
reg [15:0] width = 16'd2400, lines = 16'd3300;
reg  [7:0] age = STALE;
reg        hb_seen = 1'b0, present = 1'b0, magic_ok = 1'b0;
reg [$clog2(POLL)-1:0] pcnt = '0;
reg        poll = 1'b0;
reg        w_pend = 1'b0;           // a block of the page waits for the ring
reg  [2:0] w_idx;
reg  [7:0] blk [0:15];
wire [15:0] w_data = {blk[{w_idx, 1'b0}], blk[{w_idx, 1'b1}]};
reg        c_ok = 1'b0, c_lost = 1'b0;   // a page count waits to be written
reg        c_cmd = 1'b0;                 // and the command count
reg [15:0] cmds = 16'd0, lastcmd;

wire       full = (head - tail) >= FULL;

task automatic macc(input we_, input [23:0] a, input [15:0] d, input [3:0] next);
	begin
		m_req <= 1'b1; m_we <= we_; m_addr <= a[23:1]; m_wdata <= d;
		ret <= next; st <= S_WAIT;
	end
endtask

// ---- the bus side ----
localparam [1:0] P_IDLE = 2'd0, P_PRINT = 2'd1, P_STREAM = 2'd2;
localparam [1:0] R_NONE = 2'd0, R_INQ = 2'd1, R_SENSE = 2'd2;
reg  [1:0] pst = P_IDLE;
reg        multi, last;
reg  [7:0] cmd [0:5];
reg  [2:0] ncmd;
reg        skip;                    // not a printer command: silent to its end
reg  [8:0] sel_left;                // MODE SELECT data bytes still to come
reg        sel_len;                 // its length byte comes first
reg  [7:0] status;
reg  [1:0] rkind;
reg  [5:0] rpos, rlen;              // reply bytes after the status
reg        rstat;                   // the status byte has not been read yet
reg [21:0] size, got;
reg  [4:0] bi;                      // bytes of the block taken
reg  [6:0] tk;
reg [$clog2(BLOCK_CLKS+1)-1:0] bt;
reg        due;
reg  [6:0] dry;
reg        dma_run_q;
reg        ending, end_ok;          // the page is over: its last word and count go out first

function [7:0] name_byte(input [4:0] i);
	case (i)
		5'd0: name_byte = "P"; 5'd1: name_byte = "A"; 5'd2: name_byte = "G"; 5'd3: name_byte = "E";
		5'd5: name_byte = "P"; 5'd6: name_byte = "R"; 5'd7: name_byte = "I"; 5'd8: name_byte = "N";
		5'd9: name_byte = "T"; 5'd10: name_byte = "E"; 5'd11: name_byte = "R";
		5'd16: name_byte = "S"; 5'd17: name_byte = "L"; 5'd18: name_byte = "M";
		5'd19: name_byte = "8"; 5'd20: name_byte = "0"; 5'd21: name_byte = "4";
		default: name_byte = " ";
	endcase
endfunction
// INQUIRY: 29 bytes: $02 (a printer), 0 0 0, 24, the name
function [7:0] inq_byte(input [5:0] i);
	if (i == 6'd0) inq_byte = 8'h02;
	else if (i < 6'd4) inq_byte = 8'h00;
	else if (i == 6'd4) inq_byte = 8'd24;
	else inq_byte = name_byte(i[4:0] - 5'd5);
endfunction
// MODE SENSE: 11 bytes: 10, lines, dots per line, zeros
function [7:0] sense_byte(input [5:0] i);
	case (i)
		6'd0: sense_byte = 8'd10;
		6'd1: sense_byte = lines[15:8];
		6'd2: sense_byte = lines[7:0];
		6'd3: sense_byte = width[15:8];
		6'd4: sense_byte = width[7:0];
		default: sense_byte = 8'h00;
	endcase
endfunction

assign rdata = (rstat || rpos >= rlen) ? status :
               (rkind == R_INQ) ? inq_byte(rpos) : sense_byte(rpos);

wire known_op = (wdata[4:0] == 5'h00) || (wdata[4:0] == 5'h03) || (wdata[4:0] == 5'h0A) || (wdata[4:0] == 5'h12) ||
                (wdata[4:0] == 5'h15) || (wdata[4:0] == 5'h1A) || (wdata[4:0] == 5'h1B);
wire sel_now  = enable && present && (wdata[7:5] == id);
wire is_sel   = (we && !a1) ? sel_now : selected;

task automatic reply(input [7:0] s, input [1:0] kind, input [5:0] n);
	begin
		status <= s; rkind <= kind; rlen <= n; rpos <= 6'd0; rstat <= 1'b1;
	end
endtask

task automatic command(input [7:0] c5);
	begin
		irq_set <= 1'b1;
		c_cmd   <= 1'b1;
		lastcmd <= {cmd[0], c5};
		case (cmd[0][4:0])
			5'h12: begin
				if (c5[7]) reply(ST_OK, R_INQ, 6'd29);
				else reply(ST_ERROR, R_NONE, 6'd0);
			end
			5'h1A: reply((pst == P_STREAM) ? ST_UNDERRUN : ST_OK, R_SENSE, 6'd11);
			5'h15: begin
				if (c5[7]) reply(ST_OK, R_NONE, 6'd0);
				else begin sel_left <= 9'd1; sel_len <= 1'b1; end
			end
			5'h0A: begin
				multi <= (cmd[4] != 8'd0);
				last  <= 1'b0;
				pst   <= P_PRINT;
				got   <= 22'd0; dry <= 7'd0;
				size  <= width[11:3] * lines[12:0];
				reply(ST_OK, R_NONE, 6'd0);
			end
			5'h1B: begin last <= 1'b1; reply(ST_OK, R_NONE, 6'd0); end
			default: reply(ST_OK, R_NONE, 6'd0);       // TEST UNIT READY
		endcase
	end
endtask

always @(posedge clk) begin
	irq_set <= 1'b0;
	irq_clr <= 1'b0;
	dma_run_q <= dma_run;

	if (pcnt == POLL - 1) begin pcnt <= '0; poll <= 1'b1; end
	else pcnt <= pcnt + 1'd1;

	if (bt == BLOCK_CLKS - 1) begin bt <= '0; due <= 1'b1; end
	else bt <= bt + 1'd1;

	// ---------------- the bus ----------------
	if (reset || !present || !enable) begin
		if (pst != P_IDLE || ending) c_lost <= present;
		pst <= P_IDLE; selected <= 1'b0; ncmd <= 3'd0; skip <= 1'b0; sel_left <= 9'd0; sel_len <= 1'b0;
		status <= ST_OK; rkind <= R_NONE; rlen <= 6'd0; rpos <= 6'd0; rstat <= 1'b0;
		pull_req <= 1'b0; ending <= 1'b0;
		bi <= 5'd0; got <= 22'd0; dry <= 7'd0; multi <= 1'b0; last <= 1'b0;
	end else begin
		if (acc && we) begin
			selected <= is_sel;
			if (is_sel) begin
				irq_clr <= 1'b1;
				if (!a1) begin
					// a new command
					sel_left <= 9'd0; sel_len <= 1'b0;
					if (known_op) begin
						cmd[0] <= wdata; ncmd <= 3'd1; skip <= 1'b0;
						irq_set <= 1'b1; irq_clr <= 1'b0;
					end else begin
						ncmd <= 3'd0; skip <= 1'b1;
					end
				end else if (sel_left != 9'd0) begin
					// MODE SELECT data: a length byte, then that many
					irq_set <= 1'b1; irq_clr <= 1'b0;
					if (sel_len) begin
						sel_len  <= 1'b0;
						sel_left <= {1'b0, wdata};
						if (wdata == 8'd0) reply(ST_OK, R_NONE, 6'd0);
					end else begin
						sel_left <= sel_left - 9'd1;
						if (sel_left == 9'd1) reply(ST_OK, R_NONE, 6'd0);
					end
				end else if (!skip && ncmd != 3'd0) begin
					cmd[ncmd] <= wdata;
					irq_clr <= 1'b0;
					if (ncmd == 3'd5) begin
						ncmd <= 3'd0;
						command(wdata);
					end else begin
						ncmd <= ncmd + 3'd1;
						irq_set <= 1'b1;
					end
				end
			end
		end else if (acc && !we && selected) begin
			// the status, then the reply's bytes
			if (rstat) begin
				rstat <= 1'b0;
				if (rlen == 6'd0) irq_clr <= 1'b1;
			end else if (rpos < rlen) begin
				rpos <= rpos + 6'd1;
				if (rpos + 6'd1 >= rlen) irq_clr <= 1'b1;
			end else irq_clr <= 1'b1;
		end

		// the page: 16 bytes each block time, while the ring has room.  A block leaves
		// the FIFO whole or not at all: the driver restarts the DMA between blocks
		if (ending) begin
			if (!w_pend && !c_ok && !c_lost && st == S_IDLE) begin
				ending <= 1'b0;
				pst <= (end_ok && multi && !last) ? P_PRINT : P_IDLE;
				got <= 22'd0; dry <= 7'd0;
				reply(end_ok ? ST_OK : ST_UNDERRUN, R_NONE, 6'd0);
				irq_set <= 1'b1;
			end
		end else if (pst != P_IDLE) begin
			if (dma_run && !dma_run_q && pst == P_PRINT) irq_clr <= 1'b1;
			if (pull_req) begin
				// the request stands until a whole block has come: taking it back could
				// lose a byte the FIFO hands over in that clock
				if (pull_ack) begin
					tk <= 7'd0;
					blk[bi[3:0]] <= pull_byte;
					if (bi == 5'd15) begin
						pull_req <= 1'b0;
						bi <= 5'd0;
						w_pend <= 1'b1; w_idx <= 3'd0;
						dry <= 7'd0;
						if (pst == P_PRINT) irq_clr <= 1'b1;
						pst <= P_STREAM;
						got <= got + 22'd16;
						if (got + 22'd16 >= size) begin ending <= 1'b1; end_ok <= 1'b1; c_ok <= 1'b1; end
					end else bi <= bi + 5'd1;
				end else begin
					// a block cut short by a new DMA is not part of the page
					if (tk == TAKE_TO) bi <= 5'd0; else tk <= tk + 7'd1;
					if (due) begin
						due <= 1'b0;
						if (pst == P_STREAM) begin
							dry <= dry + 7'd1;
							if (dry == DRY_MAX - 1) begin
								pull_req <= 1'b0;
								ending <= 1'b1; end_ok <= 1'b0; c_lost <= 1'b1;
							end
						end
					end
				end
			end else if (due && !w_pend && !full) begin
				pull_req <= 1'b1;
				bi <= 5'd0;
				tk <= 7'd0;
				due <= 1'b0;
			end
		end
	end

	// ---------------- the ring ----------------
	if (por) begin
		m_req <= 1'b0; m_we <= 1'b0; m_addr <= 23'd0; m_wdata <= 16'd0;
		st <= S_IDLE; present <= 1'b0; age <= STALE; hb_seen <= 1'b0;
		w_pend <= 1'b0; c_ok <= 1'b0; c_lost <= 1'b0; c_cmd <= 1'b0;
	end else case (st)
		S_IDLE:
			if (w_pend) macc(1'b1, MB + 24'h8000 + {9'd0, head[13:0], 1'b0}, w_data, S_WR2);
			else if (c_ok)   begin pages <= pages + 16'd1; macc(1'b1, MB + 24'hC, pages + 16'd1, S_C2); end
			else if (c_lost) begin lost  <= lost  + 16'd1; macc(1'b1, MB + 24'hE, lost  + 16'd1, S_C2); end
			else if (c_cmd)  begin cmds  <= cmds  + 16'd1; macc(1'b1, MB + 24'h10, cmds + 16'd1, S_D2); end
			else if (poll) begin
				poll <= 1'b0;
				if (enable) macc(1'b0, MB, 16'd0, S_P1);            // MAGIC; a Falcon never looks
			end
		S_WAIT: if (m_ack) begin
			m_req <= 1'b0;
			q <= m_rdata;
			st <= ret;
		end
		// a word of the block: the ring entry is written, then HEAD moves
		S_WR2: begin
			head <= head + 16'd1;
			macc(1'b1, MB + 24'h4, head + 16'd1, S_WR3);
		end
		S_WR3: begin
			w_idx <= w_idx + 3'd1;
			if (w_idx == 3'd7) w_pend <= 1'b0;
			st <= S_IDLE;
		end
		S_C2:  begin
			if (c_ok) c_ok <= 1'b0; else c_lost <= 1'b0;
			st <= S_IDLE;
		end
		S_D2:  macc(1'b1, MB + 24'h12, lastcmd, S_D3);
		S_D3:  begin c_cmd <= 1'b0; st <= S_IDLE; end
		// the poll: MAGIC, HEARTBEAT, TAIL, WIDTH, LINES, and HEAD and the page counts when the HPS side appears
		S_P1: begin
			magic_ok <= (q == MAGIC);
			macc(1'b0, MB + 24'h2, 16'd0, S_P2);
		end
		S_P2: begin
			hb <= q;
			hb_seen <= 1'b1;
			if (hb_seen && q != hb) age <= 8'd0;
			else if (age != STALE) age <= age + 1'd1;
			macc(1'b0, MB + 24'h6, 16'd0, S_P3);
		end
		S_P3: begin
			tail <= q;
			if (!(magic_ok && age != STALE)) begin
				present <= 1'b0;
				w_pend <= 1'b0; c_ok <= 1'b0; c_lost <= 1'b0; c_cmd <= 1'b0;
				st <= S_IDLE;
			end else if (pst != P_IDLE) st <= S_IDLE;             // the page size holds while a page runs
			else macc(1'b0, MB + 24'h8, 16'd0, S_P4);
		end
		S_P4: begin
			if (q >= 16'd32 && q <= 16'd2400) width <= {q[15:5], 5'd0};
			macc(1'b0, MB + 24'hA, 16'd0, S_P5);
		end
		S_P5: begin
			if (q >= 16'd4 && q <= 16'd8000) lines <= {q[15:2], 2'd0};
			if (!present) macc(1'b0, MB + 24'h4, 16'd0, S_P6);
			else st <= S_IDLE;
		end
		// the counts go on from what memory holds: the HPS program may have run through a
		// reload of this core, and a count that started again could land on the value it
		// last saw
		S_P6: begin
			head <= q;
			macc(1'b0, MB + 24'hC, 16'd0, S_P7);
		end
		S_P7: begin
			pages <= q;
			macc(1'b0, MB + 24'hE, 16'd0, S_P8);
		end
		S_P8: begin
			lost <= q;
			present <= 1'b1;
			st <= S_IDLE;
		end
		default: st <= S_IDLE;
	endcase
end

endmodule
