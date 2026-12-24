// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  tl16c554_quad_uart.sv -- TI TL16C554 Quad 16550A UART on BeBox I/O Board
//    - COM3   : ISA 0x380..0x387 (8.000 MHz -> div 26 = 19231 baud), Be IRQ bit 25
//    - COM4   : ISA 0x388..0x38F (8.000 MHz -> div 26 = 19231 baud), Be IRQ bit 24 (F1 Debug)
//    - MIDI 1 : ISA 0x3A0..0x3A7 (500 kHz -> div 1 = 31.25 kbaud), Be IRQ bit 23
//    - MIDI 2 : ISA 0x3A8..0x3AF (500 kHz -> div 1 = 31.25 kbaud), Be IRQ bit 22
//
//  References:
//    - Texas Instruments TL16C554 Asynchronous Communications Element Datasheet
//    - BeBox Hardware Reference (Be, Inc., 1996 -- I/O Board Serial & MIDI Clocks)
//============================================================================

module tl16c554_quad_uart #(
    parameter int CLK_HZ        = 33_333_333,
    parameter bit SIM_REAL_BAUD = 1'b0
)(
    input  logic        clk,
    input  logic        rst,

    input  logic        io_cs,
    input  logic        io_we,
    input  logic [15:0] io_port,
    input  logic  [7:0] io_wdata,
    output logic  [7:0] io_rdata,
    output logic        io_handled,

    output logic        irq_com3,
    output logic        irq_com4,
    output logic        irq_midi1,
    output logic        irq_midi2,

    // Byte streams for COM4 (kernel debug console) & MIDI 1/2
    output logic        com4_tx_valid,
    output logic  [7:0] com4_tx_byte,
    input  logic        com4_rx_valid,
    input  logic  [7:0] com4_rx_byte,

    output logic        midi1_tx_valid,
    output logic  [7:0] midi1_tx_byte,
    input  logic        midi1_rx_valid,
    input  logic  [7:0] midi1_rx_byte,

    output logic        midi2_tx_valid,
    output logic  [7:0] midi2_tx_byte,
    input  logic        midi2_rx_valid,
    input  logic  [7:0] midi2_rx_byte,

    // Per-channel Serial Wire & Modem Handshake ([0]=COM3, [1]=COM4, [2]=MIDI1, [3]=MIDI2)
    input  logic  [3:0] flow_en_in,
    input  logic [31:0] uart_speed_in,
    input  logic  [3:0] midi1_msr_strap,
    input  logic  [3:0] rxd_in,
    output logic  [3:0] txd_out,
    input  logic  [3:0] cts_n_in,
    output logic  [3:0] rts_n_out,
    output logic  [3:0] dtr_n_out,
    input  logic  [3:0] dsr_n_in
);

    wire cs_com3  = io_cs && (io_port[15:3] == 13'h070); // 0x0380..0x0387
    wire cs_com4  = io_cs && (io_port[15:3] == 13'h071); // 0x0388..0x038F
    wire cs_midi1 = io_cs && (io_port[15:3] == 13'h074); // 0x03A0..0x03A7
    wire cs_midi2 = io_cs && (io_port[15:3] == 13'h075); // 0x03A8..0x03AF

    logic [7:0] rd_com3, rd_com4, rd_midi1, rd_midi2;
    logic       com3_txv;
    logic [7:0] com3_txb;
    wire        _unused_com3 = com3_txv | (|com3_txb);

    uart_16550 #(.CLK_HZ(CLK_HZ), .UART_CLK_HZ(8_000_000), .SIM_REAL_BAUD(SIM_REAL_BAUD), .ENABLE_SERIAL_RX(1'b0)) u_com3 (
        .clk(clk), .rst(rst), .cs(cs_com3), .we(io_we), .addr(io_port[2:0]),
        .wdata(io_wdata), .rdata(rd_com3), .irq(irq_com3),
        .ext_flow_en(flow_en_in[0]), .ext_uart_speed(uart_speed_in), .msr_strap(4'h0),
        .rxd(rxd_in[0]), .txd(txd_out[0]),
        .cts_n(cts_n_in[0]), .rts_n(rts_n_out[0]), .dtr_n(dtr_n_out[0]), .dsr_n(dsr_n_in[0]),
        .tx_byte_valid(com3_txv), .tx_byte_out(com3_txb),
        .rx_byte_valid(1'b0), .rx_byte_in(8'h00)
    );

    uart_16550 #(.CLK_HZ(CLK_HZ), .UART_CLK_HZ(8_000_000), .SIM_REAL_BAUD(SIM_REAL_BAUD)) u_com4 (
        .clk(clk), .rst(rst), .cs(cs_com4), .we(io_we), .addr(io_port[2:0]),
        .wdata(io_wdata), .rdata(rd_com4), .irq(irq_com4),
        .ext_flow_en(flow_en_in[1]), .ext_uart_speed(uart_speed_in), .msr_strap(4'h0),
        .rxd(rxd_in[1]), .txd(txd_out[1]),
        .cts_n(cts_n_in[1]), .rts_n(rts_n_out[1]), .dtr_n(dtr_n_out[1]), .dsr_n(dsr_n_in[1]),
        .tx_byte_valid(com4_tx_valid), .tx_byte_out(com4_tx_byte),
        .rx_byte_valid(com4_rx_valid), .rx_byte_in(com4_rx_byte)
    );

    // MIDI 1 MSR[7:4] (ISA 0x3A6) straps the 4-bit BeBox motherboard ID ({DCD,RI,DSR,CTS})
    uart_16550 #(.CLK_HZ(CLK_HZ), .UART_CLK_HZ(500_000), .SIM_REAL_BAUD(SIM_REAL_BAUD), .USE_MSR_STRAP(1'b1)) u_midi1 (
        .clk(clk), .rst(rst), .cs(cs_midi1), .we(io_we), .addr(io_port[2:0]),
        .wdata(io_wdata), .rdata(rd_midi1), .irq(irq_midi1),
        .ext_flow_en(1'b0), .ext_uart_speed(32'd0), .msr_strap(midi1_msr_strap),
        .rxd(rxd_in[2]), .txd(txd_out[2]),
        .cts_n(cts_n_in[2]), .rts_n(rts_n_out[2]), .dtr_n(dtr_n_out[2]), .dsr_n(dsr_n_in[2]),
        .tx_byte_valid(midi1_tx_valid), .tx_byte_out(midi1_tx_byte),
        .rx_byte_valid(midi1_rx_valid), .rx_byte_in(midi1_rx_byte)
    );

    uart_16550 #(.CLK_HZ(CLK_HZ), .UART_CLK_HZ(500_000), .SIM_REAL_BAUD(SIM_REAL_BAUD)) u_midi2 (
        .clk(clk), .rst(rst), .cs(cs_midi2), .we(io_we), .addr(io_port[2:0]),
        .wdata(io_wdata), .rdata(rd_midi2), .irq(irq_midi2),
        .ext_flow_en(1'b0), .ext_uart_speed(32'd0), .msr_strap(4'h0),
        .rxd(rxd_in[3]), .txd(txd_out[3]),
        .cts_n(cts_n_in[3]), .rts_n(rts_n_out[3]), .dtr_n(dtr_n_out[3]), .dsr_n(dsr_n_in[3]),
        .tx_byte_valid(midi2_tx_valid), .tx_byte_out(midi2_tx_byte),
        .rx_byte_valid(midi2_rx_valid), .rx_byte_in(midi2_rx_byte)
    );

    always_comb begin
        io_handled = cs_com3 | cs_com4 | cs_midi1 | cs_midi2;
        if (cs_com3)       io_rdata = rd_com3;
        else if (cs_com4)  io_rdata = rd_com4;
        else if (cs_midi1) io_rdata = rd_midi1;
        else if (cs_midi2) io_rdata = rd_midi2;
        else               io_rdata = 8'hFF;
    end

endmodule
