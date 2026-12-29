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

module tl16c554_quad_uart (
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

    // Shared Wire PHY Client Interface ([0]=COM4, [1]=MIDI1, [2]=MIDI2)
    input  logic        com4_flow_en,
    input  logic  [3:0] midi1_msr_strap,
    input  logic  [2:0] phy_sel,
    input  logic        phy_cts_n,
    input  logic        phy_dsr_n,
    input  logic        phy_tx_ready,
    input  logic        phy_tx_busy,
    input  logic        phy_pace_tick,
    input  logic        phy_rx_push,
    input  logic [10:0] phy_rx_val,
    input  logic        phy_cti_fire,
    output logic [15:0] phy_divisor,
    output logic  [7:0] phy_lcr,
    output logic        phy_loopback,
    output logic        phy_tx_load,
    output logic  [7:0] phy_tx_data,
    output logic        phy_cti_arm,
    output logic        phy_rts_n,
    output logic        phy_dtr_n
);

    wire cs_com3  = io_cs && (io_port[15:3] == 13'h070); // 0x0380..0x0387
    wire cs_com4  = io_cs && (io_port[15:3] == 13'h071); // 0x0388..0x038F
    wire cs_midi1 = io_cs && (io_port[15:3] == 13'h074); // 0x03A0..0x03A7
    wire cs_midi2 = io_cs && (io_port[15:3] == 13'h075); // 0x03A8..0x03AF

    logic [7:0] rd_com3, rd_com4, rd_midi1, rd_midi2;
    logic       com3_txv, com3_rts, com3_dtr, com3_lb, com3_txl, com3_cti;
    logic [7:0] com3_txb, com3_lcr, com3_txd;
    logic [15:0] com3_div;
    wire        _unused_com3 = &{1'b0, com3_txv, com3_txb, com3_rts, com3_dtr,
                                 com3_div, com3_lcr, com3_lb, com3_txl, com3_txd, com3_cti};

    logic [15:0] c_div [0:2];
    logic  [7:0] c_lcr [0:2];
    logic  [2:0] c_lb, c_txl, c_cti, c_rts, c_dtr;
    logic  [7:0] c_txd [0:2];

    uart_16550 #(.ENABLE_EXT_PHY(1'b0)) u_com3 (
        .clk(clk), .rst(rst), .cs(cs_com3), .we(io_we), .addr(io_port[2:0]),
        .wdata(io_wdata), .rdata(rd_com3), .irq(irq_com3),
        .ext_flow_en(1'b0), .msr_strap(4'h0), .rts_n(com3_rts), .dtr_n(com3_dtr),
        .phy_sel(1'b0), .phy_cts_n(1'b0), .phy_dsr_n(1'b0),
        .phy_tx_ready(1'b0), .phy_tx_busy(1'b0), .phy_pace_tick(1'b0),
        .phy_rx_push(1'b0), .phy_rx_val(11'd0), .phy_cti_fire(1'b0),
        .phy_divisor(com3_div), .phy_lcr(com3_lcr), .phy_loopback(com3_lb),
        .phy_tx_load(com3_txl), .phy_tx_data(com3_txd), .phy_cti_arm(com3_cti),
        .tx_byte_valid(com3_txv), .tx_byte_out(com3_txb),
        .rx_byte_valid(1'b0), .rx_byte_in(8'h00)
    );

    uart_16550 #(.ENABLE_EXT_PHY(1'b1)) u_com4 (
        .clk(clk), .rst(rst), .cs(cs_com4), .we(io_we), .addr(io_port[2:0]),
        .wdata(io_wdata), .rdata(rd_com4), .irq(irq_com4),
        .ext_flow_en(com4_flow_en), .msr_strap(4'h0), .rts_n(c_rts[0]), .dtr_n(c_dtr[0]),
        .phy_sel(phy_sel[0]), .phy_cts_n(phy_cts_n), .phy_dsr_n(phy_dsr_n),
        .phy_tx_ready(phy_tx_ready), .phy_tx_busy(phy_tx_busy), .phy_pace_tick(phy_pace_tick),
        .phy_rx_push(phy_rx_push), .phy_rx_val(phy_rx_val), .phy_cti_fire(phy_cti_fire),
        .phy_divisor(c_div[0]), .phy_lcr(c_lcr[0]), .phy_loopback(c_lb[0]),
        .phy_tx_load(c_txl[0]), .phy_tx_data(c_txd[0]), .phy_cti_arm(c_cti[0]),
        .tx_byte_valid(com4_tx_valid), .tx_byte_out(com4_tx_byte),
        .rx_byte_valid(com4_rx_valid), .rx_byte_in(com4_rx_byte)
    );

    // MIDI 1 MSR[7:4] (ISA 0x3A6) straps the 4-bit BeBox motherboard ID ({DCD,RI,DSR,CTS})
    uart_16550 #(.ENABLE_EXT_PHY(1'b1), .USE_MSR_STRAP(1'b1)) u_midi1 (
        .clk(clk), .rst(rst), .cs(cs_midi1), .we(io_we), .addr(io_port[2:0]),
        .wdata(io_wdata), .rdata(rd_midi1), .irq(irq_midi1),
        .ext_flow_en(1'b0), .msr_strap(midi1_msr_strap), .rts_n(c_rts[1]), .dtr_n(c_dtr[1]),
        .phy_sel(phy_sel[1]), .phy_cts_n(phy_cts_n), .phy_dsr_n(phy_dsr_n),
        .phy_tx_ready(phy_tx_ready), .phy_tx_busy(phy_tx_busy), .phy_pace_tick(phy_pace_tick),
        .phy_rx_push(phy_rx_push), .phy_rx_val(phy_rx_val), .phy_cti_fire(phy_cti_fire),
        .phy_divisor(c_div[1]), .phy_lcr(c_lcr[1]), .phy_loopback(c_lb[1]),
        .phy_tx_load(c_txl[1]), .phy_tx_data(c_txd[1]), .phy_cti_arm(c_cti[1]),
        .tx_byte_valid(midi1_tx_valid), .tx_byte_out(midi1_tx_byte),
        .rx_byte_valid(midi1_rx_valid), .rx_byte_in(midi1_rx_byte)
    );

    uart_16550 #(.ENABLE_EXT_PHY(1'b1)) u_midi2 (
        .clk(clk), .rst(rst), .cs(cs_midi2), .we(io_we), .addr(io_port[2:0]),
        .wdata(io_wdata), .rdata(rd_midi2), .irq(irq_midi2),
        .ext_flow_en(1'b0), .msr_strap(4'h0), .rts_n(c_rts[2]), .dtr_n(c_dtr[2]),
        .phy_sel(phy_sel[2]), .phy_cts_n(phy_cts_n), .phy_dsr_n(phy_dsr_n),
        .phy_tx_ready(phy_tx_ready), .phy_tx_busy(phy_tx_busy), .phy_pace_tick(phy_pace_tick),
        .phy_rx_push(phy_rx_push), .phy_rx_val(phy_rx_val), .phy_cti_fire(phy_cti_fire),
        .phy_divisor(c_div[2]), .phy_lcr(c_lcr[2]), .phy_loopback(c_lb[2]),
        .phy_tx_load(c_txl[2]), .phy_tx_data(c_txd[2]), .phy_cti_arm(c_cti[2]),
        .tx_byte_valid(midi2_tx_valid), .tx_byte_out(midi2_tx_byte),
        .rx_byte_valid(midi2_rx_valid), .rx_byte_in(midi2_rx_byte)
    );

    always_comb begin
        if (phy_sel[2]) begin
            phy_divisor  = c_div[2];
            phy_lcr      = c_lcr[2];
            phy_loopback = c_lb[2];
            phy_tx_load  = c_txl[2];
            phy_tx_data  = c_txd[2];
            phy_cti_arm  = c_cti[2];
            phy_rts_n    = c_rts[2];
            phy_dtr_n    = c_dtr[2];
        end else if (phy_sel[1]) begin
            phy_divisor  = c_div[1];
            phy_lcr      = c_lcr[1];
            phy_loopback = c_lb[1];
            phy_tx_load  = c_txl[1];
            phy_tx_data  = c_txd[1];
            phy_cti_arm  = c_cti[1];
            phy_rts_n    = c_rts[1];
            phy_dtr_n    = c_dtr[1];
        end else begin
            phy_divisor  = c_div[0];
            phy_lcr      = c_lcr[0];
            phy_loopback = c_lb[0];
            phy_tx_load  = c_txl[0];
            phy_tx_data  = c_txd[0];
            phy_cti_arm  = c_cti[0];
            phy_rts_n    = c_rts[0];
            phy_dtr_n    = c_dtr[0];
        end

        io_handled = cs_com3 | cs_com4 | cs_midi1 | cs_midi2;
        if (cs_com3)       io_rdata = rd_com3;
        else if (cs_com4)  io_rdata = rd_com4;
        else if (cs_midi1) io_rdata = rd_midi1;
        else if (cs_midi2) io_rdata = rd_midi2;
        else               io_rdata = 8'hFF;
    end

endmodule
