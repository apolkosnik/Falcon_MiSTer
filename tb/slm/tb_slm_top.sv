// tb_slm_top.sv - the ST DMA chip (falcon_fdc) with the SLM on its hard disk side, wired
// as falcon_system wires them in a TT.
module tb_slm_top #(parameter CLK_HZ = 32000000, parameter BLOCK_HZ = 8772) (
	input             clk,
	input             por,
	input             reset,
	input             bus_stb,
	input             bus_we,
	input       [3:1] bus_addr,
	input             bus_uds,
	input             bus_lds,
	input      [15:0] bus_din,
	output     [15:0] bus_dout,
	output            bus_ack,
	output            irq,
	output            dma_req,
	output            dma_we,
	output     [23:1] dma_addr,
	output     [15:0] dma_wdata,
	input      [15:0] dma_rdata,
	input             dma_ack,
	output            m_req,
	output            m_we,
	output     [23:1] m_addr,
	output     [15:0] m_wdata,
	input      [15:0] m_rdata,
	input             m_ack
);
wire       acc, we, sel, irq_set, irq_clr, pull_req, pull_ack, dma_run;
wire [2:0] rs;
wire [7:0] wd, rd, pull_byte;
falcon_fdc #(.CLK_HZ(CLK_HZ), .EXT_SCSI(1)) fdc (
	.clk(clk), .reset(reset),
	.bus_cs(1'b1), .bus_stb(bus_stb), .bus_we(bus_we), .bus_addr(bus_addr), .bus_uds(bus_uds), .bus_lds(bus_lds),
	.bus_din(bus_din), .bus_dout(bus_dout), .bus_ack(bus_ack), .bus_berr(),
	.irq(irq),
	.dma_req(dma_req), .dma_we(dma_we), .dma_addr(dma_addr), .dma_be(), .dma_wdata(dma_wdata),
	.dma_rdata(dma_rdata), .dma_ack(dma_ack),
	.drv_sel(2'b11), .side_sel(1'b1),
	.img_mounted(2'b00), .img_readonly(1'b0), .img_size(64'd0),
	.sd_lba0(), .sd_lba1(), .sd_rd(), .sd_wr(), .sd_ack(2'b00),
	.sd_buff_addr(9'd0), .sd_buff_dout(8'd0), .sd_buff_din0(), .sd_buff_din1(), .sd_buff_wr(1'b0),
	.led(),
	.hdc_acc(acc), .hdc_we(we), .hdc_rs(rs), .hdc_wdata(wd),
	.hdc_rdata(sel ? rd : 8'hFF), .hdc_irq_set(irq_set), .hdc_irq_clr(irq_clr),
	.hdc_push_req(1'b0), .hdc_push_byte(8'd0), .hdc_push_ack(),
	.hdc_pull_req(pull_req), .hdc_pull_byte(pull_byte), .hdc_pull_ack(pull_ack),
	.hdc_flush(1'b0), .hdc_dma_out(dma_run)
);
falcon_slm #(.CLK_HZ(CLK_HZ), .BLOCK_HZ(BLOCK_HZ)) slm (
	.clk(clk), .por(por), .reset(reset), .enable(1'b1), .id(3'd7),
	.acc(acc), .we(we), .a1(rs[1]), .wdata(wd), .rdata(rd), .selected(sel),
	.irq_set(irq_set), .irq_clr(irq_clr),
	.pull_req(pull_req), .pull_byte(pull_byte), .pull_ack(pull_ack), .dma_run(dma_run),
	.m_req(m_req), .m_we(m_we), .m_addr(m_addr), .m_wdata(m_wdata), .m_rdata(m_rdata), .m_ack(m_ack)
);
endmodule
