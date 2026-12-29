// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  uart_16550.sv -- 16550A Compatible UART Shell + Shared Wire Serial PHY
//
//  Modules:
//    1. uart_16550    : PC16550D / TL16C554 register file, show-ahead M10K
//                       16-byte TX/RX FIFOs, FCR triggers, IRQ priority,
//                       MCR[4] local loopback, MSR strap, and client hooks
//                       for a shared physical wire PHY (plus paced drain
//                       when unselected).
//    2. uart_wire_phy : Single shared 16-bit DDS baud reference (8.0 MHz /
//                       1.8432 MHz / 500 kHz + 230400/460800 override),
//                       TX frame serializer, 16x oversampling RX deserializer,
//                       10-bit CTI timer, and 2-FF input synchronizers.
//
//  Reference:
//    - National Semiconductor PC16550D Universal Asynchronous Receiver/
//      Transmitter with FIFOs Datasheet (June 1995)
//============================================================================

module uart_16550 #(
    parameter bit ENABLE_EXT_PHY = 1'b0,
    parameter bit USE_MSR_STRAP  = 1'b0
)(
    input  logic        clk,
    input  logic        rst,

    // ISA 8-bit Register Interface (offsets 0..7)
    input  logic        cs,
    input  logic        we,
    input  logic  [2:0] addr,
    input  logic  [7:0] wdata,
    output logic  [7:0] rdata,

    output logic        irq,

    // Optional MiSTer HPS flow hint & motherboard ID strap
    input  logic        ext_flow_en,
    input  logic  [3:0] msr_strap,
    output logic        rts_n,
    output logic        dtr_n,

    // Shared Physical Wire PHY Client Interface (active when ENABLE_EXT_PHY == 1)
    input  logic        phy_sel,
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

    // Direct byte-stream hooks (for Verilator console / debug capture)
    output logic        tx_byte_valid,
    output logic  [7:0] tx_byte_out,
    input  logic        rx_byte_valid,
    input  logic  [7:0] rx_byte_in
);

    // -----------------------------------------------------------------------
    // 1. Registers & Reset-Free Show-Ahead M10K 16-Byte FIFOs
    // -----------------------------------------------------------------------
    logic [7:0] dll, dlm;
    logic [3:0] ier;
    logic [2:0] fcr_r; // {fcr[7:6] trig, fcr[0] fifo_en}
    logic [7:0] lcr, scr;
    logic [4:0] mcr;

    // rx_fifo packs {bi, fe, pe, data[7:0]} per entry; same-addr RDW masked by rx_byp_valid
    (* ramstyle = "M10K, no_rw_check" *) logic [10:0] rx_fifo [0:15];
    logic        rx_ram_we;
    logic  [3:0] rx_ram_waddr, rx_ram_raddr;
    logic [10:0] rx_ram_wdata, rx_ram_q;
    logic        rx_byp_valid;
    logic [10:0] rx_byp_data;

    always_ff @(posedge clk) begin
        if (rx_ram_we) rx_fifo[rx_ram_waddr] <= rx_ram_wdata;
        rx_ram_q <= rx_fifo[rx_ram_raddr];
    end

    // Same-addr RDW masked by tx_byp_valid
    (* ramstyle = "M10K, no_rw_check" *) logic [7:0] tx_fifo [0:15];
    logic       tx_ram_we;
    logic [3:0] tx_ram_waddr, tx_ram_raddr;
    logic [7:0] tx_ram_wdata, tx_ram_q;
    logic       tx_byp_valid;
    logic [7:0] tx_byp_data;

    always_ff @(posedge clk) begin
        if (tx_ram_we) tx_fifo[tx_ram_waddr] <= tx_ram_wdata;
        tx_ram_q <= tx_fifo[tx_ram_raddr];
    end

    logic [3:0] rx_wr_ptr, rx_rd_ptr;
    logic [4:0] rx_count;
    logic [4:0] rx_err_cnt;

    logic [3:0] tx_wr_ptr, tx_rd_ptr;
    logic [4:0] tx_count;

    logic       thre_ip;
    logic       lsr_oe;
    logic       cti_ip;
    logic       tx_pace_busy;

    wire dlab     = lcr[7];
    wire loopback = mcr[4];
    wire fifo_en  = fcr_r[0];

    wire _unused_phy = &{1'b0, phy_sel, phy_cts_n, phy_dsr_n, phy_tx_ready, phy_tx_busy,
                         phy_pace_tick, phy_rx_push, phy_rx_val, phy_cti_fire, msr_strap};

    assign phy_divisor  = ({dlm, dll} == 16'd0) ? 16'd1 : {dlm, dll};
    assign phy_lcr      = lcr;
    assign phy_loopback = loopback;

    // -----------------------------------------------------------------------
    // 2. Modem Handshake, Status & Interrupt Priority
    // -----------------------------------------------------------------------
    wire rx_ge14        = rx_count[4] || (&rx_count[3:1]);
    wire rx_nearly_full = fifo_en && rx_ge14;
    assign rts_n = (~mcr[1]) | (ext_flow_en && rx_nearly_full);
    assign dtr_n = ~mcr[0];

    wire cts_n_eff = (ENABLE_EXT_PHY && phy_sel) ? phy_cts_n : 1'b0;
    wire dsr_n_eff = (ENABLE_EXT_PHY && phy_sel) ? phy_dsr_n : 1'b0;

    wire rx_ready    = (rx_count != 5'd0);
    wire tx_empty    = (tx_count == 5'd0);
    wire rx_full     = fifo_en ? rx_count[4] : rx_ready;
    wire tx_full     = fifo_en ? tx_count[4] : !tx_empty;
    wire tx_busy_eff = ENABLE_EXT_PHY ? (loopback ? 1'b0 : (phy_sel ? phy_tx_busy : tx_pace_busy)) : 1'b0;
    wire temt        = tx_empty && !tx_busy_eff;

    wire [10:0] rx_head_raw   = rx_byp_valid ? rx_byp_data : rx_ram_q;
    wire [10:0] rx_head_entry = rx_ready ? rx_head_raw : 11'd0;
    wire  [7:0] tx_head_byte  = tx_byp_valid ? tx_byp_data : tx_ram_q;

    wire head_pe      = rx_ready && rx_head_entry[8];
    wire head_fe      = rx_ready && rx_head_entry[9];
    wire head_bi      = rx_ready && rx_head_entry[10];
    wire fifo_err_any = fifo_en && (rx_err_cnt != 5'd0);

    wire [7:0] lsr = {
        fifo_err_any,
        temt,
        tx_empty,
        head_bi,
        head_fe,
        head_pe,
        lsr_oe,
        rx_ready
    };

    logic [3:0] modem_prev;
    logic [3:0] modem_delta;
    wire  [3:0] modem_ext  = USE_MSR_STRAP ? msr_strap
                                           : {~dsr_n_eff, 1'b0, ~dsr_n_eff, ~cts_n_eff};
    wire  [3:0] modem_live = loopback ? {mcr[3], mcr[2], mcr[0], mcr[1]} : modem_ext;
    wire  [7:0] msr_reg    = {modem_live, modem_delta};

    logic rda_trig_hit;
    always_comb begin
        unique case (fcr_r[2:1])
            2'b00: rda_trig_hit = rx_ready;
            2'b01: rda_trig_hit = |rx_count[4:2];
            2'b10: rda_trig_hit = |rx_count[4:3];
            2'b11: rda_trig_hit = rx_ge14;
        endcase
    end

    wire rls_pend = lsr_oe | head_pe | head_fe | head_bi;
    wire rda_pend = fifo_en ? rda_trig_hit : rx_ready;
    wire cti_pend = fifo_en && rx_ready && cti_ip;

    logic [3:0] iir_code;
    always_comb begin
        if (ier[2] && rls_pend)
            iir_code = 4'b0110;
        else if (ier[0] && rda_pend)
            iir_code = 4'b0100;
        else if (ier[0] && cti_pend)
            iir_code = 4'b1100;
        else if (ier[1] && thre_ip)
            iir_code = 4'b0010;
        else if (ier[3] && (|modem_delta))
            iir_code = 4'b0000;
        else
            iir_code = 4'b0001;
    end

    assign irq = ~iir_code[0] & (loopback ? 1'b1 : mcr[3]);

    always_comb begin
        unique case (addr)
            3'd0: rdata = dlab ? dll : rx_head_entry[7:0];
            3'd1: rdata = dlab ? dlm : {4'h0, ier};
            3'd2: rdata = {fifo_en ? 2'b11 : 2'b00, 2'b00, iir_code};
            3'd3: rdata = lcr;
            3'd4: rdata = {3'd0, mcr};
            3'd5: rdata = lsr;
            3'd6: rdata = msr_reg;
            3'd7: rdata = scr;
        endcase
    end

    // -----------------------------------------------------------------------
    // 3. Show-Ahead FIFO Control & Shared PHY Client Handshake
    // -----------------------------------------------------------------------
    logic        rx_push_c, rx_pop_c, rx_clr_c;
    logic [10:0] rx_push_val_c;
    logic        tx_push_c, tx_pop_c, tx_clr_c;

    wire [3:0] next_rx_rd_ptr = rx_clr_c ? 4'd0 : (rx_pop_c ? (rx_rd_ptr + 4'd1) : rx_rd_ptr);
    wire [3:0] next_tx_rd_ptr = tx_clr_c ? 4'd0 : (tx_pop_c ? (tx_rd_ptr + 4'd1) : tx_rd_ptr);

    assign rx_ram_we    = rx_push_c && !rx_clr_c;
    assign rx_ram_waddr = rx_wr_ptr;
    assign rx_ram_wdata = rx_push_val_c;
    assign rx_ram_raddr = next_rx_rd_ptr;

    assign tx_ram_we    = tx_push_c && !tx_clr_c;
    assign tx_ram_waddr = tx_wr_ptr;
    assign tx_ram_wdata = wdata;
    assign tx_ram_raddr = next_tx_rd_ptr;

    assign phy_tx_load  = ENABLE_EXT_PHY && phy_sel && tx_pop_c;
    assign phy_tx_data  = tx_head_byte;
    assign phy_cti_arm  = ENABLE_EXT_PHY && fifo_en && rx_ready && !cti_ip &&
                          !rx_push_c && !rx_pop_c && !rx_clr_c;

    always_comb begin
        rx_push_c     = 1'b0;
        rx_pop_c      = 1'b0;
        rx_clr_c      = 1'b0;
        rx_push_val_c = {3'b000, rx_byte_in};
        tx_push_c     = 1'b0;
        tx_pop_c      = 1'b0;
        tx_clr_c      = 1'b0;

        if (rx_byte_valid && !loopback && !rx_full) begin
            rx_push_c     = 1'b1;
            rx_push_val_c = {3'b000, rx_byte_in};
        end else if (loopback && cs && we && addr == 3'd0 && !dlab && !rx_full) begin
            rx_push_c     = 1'b1;
            rx_push_val_c = {3'b000, wdata};
        end else if (ENABLE_EXT_PHY && phy_sel && phy_rx_push && !loopback && !rx_full) begin
            rx_push_c     = 1'b1;
            rx_push_val_c = phy_rx_val;
        end

        if (cs && !we && addr == 3'd0 && !dlab && rx_ready) begin
            rx_pop_c = 1'b1;
        end

        if (cs && we) begin
            if (addr == 3'd0 && !dlab && ENABLE_EXT_PHY && !loopback && !tx_full) begin
                tx_push_c = 1'b1;
            end else if (addr == 3'd2) begin
                if (wdata[0] != fcr_r[0]) begin
                    rx_clr_c = 1'b1;
                    tx_clr_c = 1'b1;
                end
                if (wdata[1]) rx_clr_c = 1'b1;
                if (wdata[2]) tx_clr_c = 1'b1;
            end
        end

        if (ENABLE_EXT_PHY && !loopback && !tx_empty && !tx_clr_c &&
            (phy_sel ? phy_tx_ready : !tx_pace_busy)) begin
            tx_pop_c = 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        tx_byte_valid <= 1'b0;

        if (rst) begin
            dll          <= 8'h06;
            dlm          <= 8'h00;
            ier          <= 4'h0;
            fcr_r        <= 3'd0;
            lcr          <= 8'h03;
            mcr          <= 5'h00;
            scr          <= 8'h00;
            rx_wr_ptr    <= 4'd0;
            rx_rd_ptr    <= 4'd0;
            rx_count     <= 5'd0;
            rx_err_cnt   <= 5'd0;
            rx_byp_valid <= 1'b0;
            tx_wr_ptr    <= 4'd0;
            tx_rd_ptr    <= 4'd0;
            tx_count     <= 5'd0;
            tx_byp_valid <= 1'b0;
            thre_ip      <= 1'b0;
            lsr_oe       <= 1'b0;
            cti_ip       <= 1'b0;
            tx_pace_busy <= 1'b0;
            modem_prev   <= USE_MSR_STRAP ? msr_strap : 4'b1011;
            modem_delta  <= 4'b0000;
        end else begin
            if (modem_live != modem_prev) begin
                modem_delta <= modem_delta | (modem_live ^ modem_prev);
                modem_prev  <= modem_live;
            end

            if ((rx_byte_valid && !loopback && rx_full) ||
                (loopback && cs && we && addr == 3'd0 && !dlab && rx_full) ||
                (ENABLE_EXT_PHY && phy_sel && phy_rx_push && !loopback && rx_full)) begin
                lsr_oe <= 1'b1;
            end

            // Register Read Side-Effects
            if (cs && !we) begin
                if (addr == 3'd2 && iir_code == 4'b0010) begin
                    thre_ip <= 1'b0;
                end else if (addr == 3'd5) begin
                    lsr_oe <= 1'b0;
                end else if (addr == 3'd6) begin
                    modem_delta <= 4'b0000;
                end
            end

            // Register Writes
            if (cs && we) begin
                unique case (addr)
                    3'd0: begin
                        if (dlab) begin
                            dll <= wdata;
                        end else if (!ENABLE_EXT_PHY || loopback) begin
                            if (!loopback) begin
                                tx_byte_valid <= 1'b1;
                                tx_byte_out   <= wdata;
                            end
                            thre_ip <= 1'b1;
                        end else begin
                            thre_ip <= 1'b0;
                        end
                    end
                    3'd1: begin
                        if (dlab) begin
                            dlm <= wdata;
                        end else begin
                            ier <= wdata[3:0];
                            if (wdata[1] && tx_empty) thre_ip <= 1'b1;
                        end
                    end
                    3'd2: begin
                        fcr_r <= {wdata[7:6], wdata[0]};
                        if (wdata[2]) thre_ip <= 1'b1;
                    end
                    3'd3: lcr <= wdata;
                    3'd4: mcr <= wdata[4:0];
                    3'd7: scr <= wdata;
                    default: ;
                endcase
            end

            // Character Timeout Interrupt Flag (timer shared in uart_wire_phy)
            if (rx_clr_c || !fifo_en || (!rx_ready && !rx_push_c) || rx_pop_c) begin
                cti_ip <= 1'b0;
            end else if (ENABLE_EXT_PHY && phy_sel && phy_cti_fire) begin
                cti_ip <= 1'b1;
            end

            // TX FIFO Drain -> Shared PHY (when selected) or Paced Drain (when unselected)
            if (tx_pop_c) begin
                tx_byte_valid <= 1'b1;
                tx_byte_out   <= tx_head_byte;
                if (tx_count == 5'd1 && !tx_push_c) thre_ip <= 1'b1;
                if (!phy_sel) tx_pace_busy <= 1'b1;
            end else if (phy_pace_tick || phy_sel || tx_clr_c || loopback) begin
                tx_pace_busy <= 1'b0;
            end

            // Commit Show-Ahead RX / TX FIFO Pointers, Counters & Same-Cycle Write Bypass
            rx_byp_valid <= 1'b0;
            if (rx_clr_c) begin
                rx_wr_ptr  <= 4'd0;
                rx_rd_ptr  <= 4'd0;
                rx_count   <= 5'd0;
                rx_err_cnt <= 5'd0;
            end else begin
                logic push_has_err, pop_has_err;
                push_has_err = rx_push_c && (|rx_push_val_c[10:8]);
                pop_has_err  = rx_pop_c  && (|rx_head_entry[10:8]);

                if (rx_push_c) begin
                    rx_wr_ptr <= rx_wr_ptr + 4'd1;
                    if (!fifo_en || (rx_wr_ptr == next_rx_rd_ptr)) begin
                        rx_byp_valid <= 1'b1;
                        rx_byp_data  <= rx_push_val_c;
                    end
                end
                rx_rd_ptr <= next_rx_rd_ptr;

                unique case ({rx_push_c, rx_pop_c})
                    2'b10: rx_count <= rx_count + 5'd1;
                    2'b01: rx_count <= rx_count - 5'd1;
                    default: ;
                endcase

                unique case ({push_has_err, pop_has_err})
                    2'b10: rx_err_cnt <= rx_err_cnt + 5'd1;
                    2'b01: rx_err_cnt <= rx_err_cnt - 5'd1;
                    default: ;
                endcase
            end

            tx_byp_valid <= 1'b0;
            if (tx_clr_c) begin
                tx_wr_ptr <= 4'd0;
                tx_rd_ptr <= 4'd0;
                tx_count  <= 5'd0;
            end else begin
                if (tx_push_c) begin
                    tx_wr_ptr <= tx_wr_ptr + 4'd1;
                    if (!fifo_en || (tx_wr_ptr == next_tx_rd_ptr)) begin
                        tx_byp_valid <= 1'b1;
                        tx_byp_data  <= wdata;
                    end
                end
                tx_rd_ptr <= next_tx_rd_ptr;

                unique case ({tx_push_c, tx_pop_c})
                    2'b10: tx_count <= tx_count + 5'd1;
                    2'b01: tx_count <= tx_count - 5'd1;
                    default: ;
                endcase
            end
        end
    end

endmodule

/* verilator lint_off DECLFILENAME */
// ---------------------------------------------------------------------------
// Shared Physical Wire Serial PHY (1 instance muxed across COM4/COM1/MIDI1/MIDI2)
// ---------------------------------------------------------------------------
module uart_wire_phy #(
    parameter int CLK_HZ        = 33_333_333,
    parameter bit SIM_REAL_BAUD = 1'b0
)(
    input  logic        clk,
    input  logic        rst,

    // Active Port Selection & Parameters (0=COM4 8MHz, 1=COM1 1.8432MHz, 2/3=MIDI 500kHz)
    input  logic  [1:0] port_sel,
    input  logic        ext_flow_en,
    input  logic [31:0] ext_uart_speed,
    input  logic [15:0] divisor,
    input  logic  [7:0] lcr,
    input  logic        loopback,
    input  logic        tx_load,
    input  logic  [7:0] tx_data,
    input  logic        cti_arm,

    // Shared Client Outputs
    output logic        tx_ready,
    output logic        tx_busy,
    output logic        pace_tick,
    output logic        rx_push,
    output logic [10:0] rx_val,
    output logic        cti_fire,
    output logic        cts_n_sync_out,
    output logic        dsr_n_sync_out,

    // Physical Asynchronous Serial Wire & Modem Inputs
    input  logic        rxd,
    output logic        txd,
    input  logic        cts_n,
    input  logic        dsr_n
);

    // 2-FF Input Synchronizers
    logic [1:0] rxd_sync;
    logic [1:0] cts_n_sync;
    logic [1:0] dsr_n_sync;

    always_ff @(posedge clk) begin
        if (rst) begin
            rxd_sync   <= 2'b11;
            cts_n_sync <= 2'b00;
            dsr_n_sync <= 2'b00;
        end else begin
            rxd_sync   <= {rxd_sync[0],   rxd};
            cts_n_sync <= {cts_n_sync[0], cts_n};
            dsr_n_sync <= {dsr_n_sync[0], dsr_n};
        end
    end

    assign cts_n_sync_out = cts_n_sync[1];
    assign dsr_n_sync_out = dsr_n_sync[1];

    // 16-Bit Fractional DDS Baud Reference (<45 ppm) & 16x Oversampling Tick
    localparam logic [63:0] INC_8M0_64  = ((64'd8_000_000 << 16) + 64'(CLK_HZ / 2)) / 64'(CLK_HZ);
    localparam logic [63:0] INC_1M8_64  = ((64'd1_843_200 << 16) + 64'(CLK_HZ / 2)) / 64'(CLK_HZ);
    localparam logic [63:0] INC_500K_64 = ((64'd500_000   << 16) + 64'(CLK_HZ / 2)) / 64'(CLK_HZ);
    localparam logic [63:0] INC_230K_64 = ((64'd3_686_400 << 16) + 64'(CLK_HZ / 2)) / 64'(CLK_HZ);
    localparam logic [63:0] INC_460K_64 = ((64'd7_372_800 << 16) + 64'(CLK_HZ / 2)) / 64'(CLK_HZ);

    logic [15:0] phase_inc;
    always_comb begin
        if (ext_flow_en && (divisor == 16'd1) && (ext_uart_speed == 32'd460800))
            phase_inc = INC_460K_64[15:0];
        else if (ext_flow_en && (divisor == 16'd1) && (ext_uart_speed == 32'd230400))
            phase_inc = INC_230K_64[15:0];
        else if (port_sel == 2'd0)
            phase_inc = INC_8M0_64[15:0];
        else if (port_sel == 2'd1)
            phase_inc = INC_1M8_64[15:0];
        else
            phase_inc = INC_500K_64[15:0];
    end

    logic  [1:0] port_sel_prev;
    wire         sel_changed = (port_sel != port_sel_prev);

    logic [15:0] phase_acc;
    logic        ref_clk_ce;
    logic [15:0] baud_div_cnt;
    logic        baud16_tick;
    logic  [9:0] pace_cnt;

`ifdef VERILATOR
    assign pace_tick = SIM_REAL_BAUD ? (pace_cnt == 10'd1023) : (pace_cnt[2:0] == 3'd7);
`else
    assign pace_tick = (pace_cnt == 10'd1023);
`endif

    // Frame Parameters & Parity Helpers
    wire       stop_2    = lcr[2];
    wire       par_en    = lcr[3];
    wire       par_even  = lcr[4];
    wire       par_stick = lcr[5];
    wire       set_brk   = lcr[6];

    function automatic logic calc_parity(
        input logic [7:0] d,
        input logic [1:0] wls,
        input logic       even_p,
        input logic       stick_p
    );
        logic [7:0] masked;
        logic       xr;
        unique case (wls)
            2'd0: masked = {3'b000, d[4:0]};
            2'd1: masked = {2'b00,  d[5:0]};
            2'd2: masked = {1'b0,   d[6:0]};
            2'd3: masked = d;
        endcase
        xr = ^masked;
        if (stick_p) return ~even_p;
        else         return even_p ? xr : ~xr;
    endfunction

    wire       tx_pbit = par_en ? calc_parity(tx_data, lcr[1:0], par_even, par_stick) : 1'b1;
    logic [9:0] tx_frame_vec;
    always_comb begin
        unique case (lcr[1:0])
            2'd0: tx_frame_vec = {3'b111, tx_pbit, tx_data[4:0], 1'b0};
            2'd1: tx_frame_vec = {2'b11,  tx_pbit, tx_data[5:0], 1'b0};
            2'd2: tx_frame_vec = {1'b1,   tx_pbit, tx_data[6:0], 1'b0};
            2'd3: tx_frame_vec = {        tx_pbit, tx_data[7:0], 1'b0};
        endcase
    end
    wire [3:0] tx_total_bits = 4'd7 + {2'd0, lcr[1:0]} + {3'd0, par_en} + {3'd0, stop_2};

    logic [3:0] tx_bit_rem;
    logic [3:0] tx_sub16;
    logic [9:0] tx_shift;

    wire tx_cts_ok     = (!ext_flow_en) || loopback || (~cts_n_sync[1]);
    wire tx_serial_out = set_brk ? 1'b0 : (tx_busy ? tx_shift[0] : 1'b1);
    assign txd         = loopback ? 1'b1 : tx_serial_out;
    assign tx_ready    = !tx_busy && !sel_changed && tx_cts_ok;

    // 16x Oversampling RX Deserializer
    typedef enum logic [2:0] {
        RX_IDLE  = 3'd0,
        RX_START = 3'd1,
        RX_DATA  = 3'd2,
        RX_PAR   = 3'd3,
        RX_STOP  = 3'd4,
        RX_BRK   = 3'd5
    } rx_state_t;

    rx_state_t  rx_st;
    logic [3:0] rx_sub16;
    logic [2:0] rx_bit_rem;
    logic [7:0] rx_shift;
    logic       rx_par_err;
    logic       rx_all_zero;
    logic       rx_line_prev;
    logic [9:0] cti_cnt;

    wire       rx_line         = rxd_sync[1];
    wire [7:0] rx_data_aligned = (lcr[1:0] == 2'd0) ? {3'b000, rx_shift[7:3]} :
                                 (lcr[1:0] == 2'd1) ? {2'b00,  rx_shift[7:2]} :
                                 (lcr[1:0] == 2'd2) ? {1'b0,   rx_shift[7:1]} :
                                                      rx_shift;
    wire       rx_par_exp      = par_stick ? (~par_even) : (par_even ? (^rx_data_aligned) : ~(^rx_data_aligned));

    always_comb begin
        logic is_fe, is_bi;
        is_fe   = 1'b0;
        is_bi   = 1'b0;
        rx_push = 1'b0;
        rx_val  = 11'd0;
        if (!sel_changed && !loopback && (rx_st == RX_STOP) && baud16_tick && (rx_sub16 == 4'd15)) begin
            is_fe   = !rx_line;
            is_bi   = !rx_line && rx_all_zero;
            rx_push = 1'b1;
            rx_val  = {is_bi, (is_fe && !is_bi), (rx_par_err && !is_bi), rx_data_aligned};
        end
    end

    assign cti_fire = !sel_changed && cti_arm && baud16_tick && (cti_cnt == 10'd639);

    always_ff @(posedge clk) begin
        if (rst) begin
            port_sel_prev <= 2'd0;
            phase_acc     <= 16'd0;
            ref_clk_ce    <= 1'b0;
            baud_div_cnt  <= 16'd1;
            baud16_tick   <= 1'b0;
            pace_cnt      <= 10'd0;
            tx_busy       <= 1'b0;
            tx_bit_rem    <= 4'd0;
            tx_sub16      <= 4'd0;
            tx_shift      <= 10'h3FF;
            rx_st         <= RX_IDLE;
            rx_sub16      <= 4'd0;
            rx_bit_rem    <= 3'd0;
            rx_shift      <= 8'd0;
            rx_par_err    <= 1'b0;
            rx_all_zero   <= 1'b0;
            rx_line_prev  <= 1'b1;
            cti_cnt       <= 10'd0;
        end else begin
            port_sel_prev <= port_sel;
            rx_line_prev  <= rx_line;
            pace_cnt      <= pace_cnt + 10'd1;

            if (sel_changed) begin
                phase_acc    <= 16'd0;
                ref_clk_ce   <= 1'b0;
                baud_div_cnt <= 16'd1;
                baud16_tick  <= 1'b0;
                tx_busy      <= 1'b0;
                rx_st        <= RX_IDLE;
                cti_cnt      <= 10'd0;
            end else begin
`ifdef VERILATOR
                if (!SIM_REAL_BAUD)
                    ref_clk_ce <= 1'b1;
                else
                    {ref_clk_ce, phase_acc} <= {1'b0, phase_acc} + {1'b0, phase_inc};
`else
                {ref_clk_ce, phase_acc} <= {1'b0, phase_acc} + {1'b0, phase_inc};
`endif

                baud16_tick <= 1'b0;
                if (ref_clk_ce) begin
                    if (baud_div_cnt[15:1] == 15'd0) begin
                        baud_div_cnt <= divisor;
                        baud16_tick  <= 1'b1;
                    end else begin
                        baud_div_cnt <= baud_div_cnt - 16'd1;
                    end
                end

                // TX Serializer
                if (tx_load && !loopback) begin
                    tx_shift   <= tx_frame_vec;
                    tx_busy    <= 1'b1;
                    tx_bit_rem <= tx_total_bits;
                    tx_sub16   <= 4'd0;
                end else if (tx_busy && baud16_tick) begin
                    if (tx_sub16 == 4'd15) begin
                        tx_sub16 <= 4'd0;
                        tx_shift <= {1'b1, tx_shift[9:1]};
                        if (tx_bit_rem == 4'd1) tx_busy <= 1'b0;
                        else                    tx_bit_rem <= tx_bit_rem - 4'd1;
                    end else begin
                        tx_sub16 <= tx_sub16 + 4'd1;
                    end
                end

                // 16x Oversampling RX Deserializer
                if (loopback) begin
                    rx_st <= RX_IDLE;
                end else begin
                    logic rx_sub_end;
                    rx_sub_end = (rx_st == RX_START) ? (rx_sub16 == 4'd7) : (rx_sub16 == 4'd15);
                    if (rx_st == RX_IDLE) begin
                        if (rx_line_prev && !rx_line) begin
                            rx_st       <= RX_START;
                            rx_sub16    <= 4'd0;
                            rx_bit_rem  <= 3'd4 + {1'b0, lcr[1:0]};
                            rx_par_err  <= 1'b0;
                            rx_all_zero <= 1'b1;
                        end
                    end else if (rx_st == RX_BRK) begin
                        if (rx_line) rx_st <= RX_IDLE;
                    end else if (baud16_tick) begin
                        rx_sub16 <= rx_sub_end ? 4'd0 : (rx_sub16 + 4'd1);
                        if (rx_sub_end) begin
                            unique case (rx_st)
                                RX_START: rx_st <= (!rx_line) ? RX_DATA : RX_IDLE;
                                RX_DATA: begin
                                    rx_shift <= {rx_line, rx_shift[7:1]};
                                    if (rx_line) rx_all_zero <= 1'b0;
                                    if (rx_bit_rem == 3'd0) rx_st <= par_en ? RX_PAR : RX_STOP;
                                    else                    rx_bit_rem <= rx_bit_rem - 3'd1;
                                end
                                RX_PAR: begin
                                    if (rx_line) rx_all_zero <= 1'b0;
                                    rx_par_err <= (rx_line != rx_par_exp);
                                    rx_st      <= RX_STOP;
                                end
                                RX_STOP: begin
                                    rx_st <= (!rx_line && rx_all_zero) ? RX_BRK : RX_IDLE;
                                end
                                default: rx_st <= RX_IDLE;
                            endcase
                        end
                    end
                end

                // Character Timeout Counter (4 character periods = 640 baud16 ticks)
                if (!cti_arm) begin
                    cti_cnt <= 10'd0;
                end else if (baud16_tick) begin
                    if (cti_cnt == 10'd639) cti_cnt <= 10'd0;
                    else                    cti_cnt <= cti_cnt + 10'd1;
                end
            end
        end
    end

endmodule
/* verilator lint_on DECLFILENAME */
