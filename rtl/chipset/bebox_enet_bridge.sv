// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  bebox_enet_bridge.sv -- 64 KB Shared DDR3 Ethernet Frame Ring Bridge
//
//  Maps at ARM physical 0x1FF0_0000 (64-bit Avalon word 29'h03FE_0000),
//  below ascal's 0x2000_0000..0x207F_FFFF HDMI buffer.
//
//  Mailbox layout (64-bit little-endian words; slot payload at +8):
//    +0x0000 (0x0000) MAGIC      "BBXETH01" (0x4242_5845_5448_3031), written last
//    +0x0008 (0x0001) GEN        64-bit reset generation counter
//    +0x0010 (0x0002) TX_WPTR    FPGA TX write index (8 x 2 KB slots)
//    +0x0018 (0x0003) TX_RPTR    ARM TX read index
//    +0x0020 (0x0004) RX_WPTR    ARM RX write index (16 x 2 KB slots)
//    +0x0028 (0x0005) RX_RPTR    FPGA RX read index
//    +0x0030 (0x0006) GUEST_MAC  [63]=valid, [57:56]=rx_mode, [47:0]=MAC
//    +0x0038 (0x0007) HOST_PMAC  [63]=valid, [62]=link_up, [47:0]=seed MAC
//    +0x1000 (0x0200) TX Ring    8 x 2048 B slots
//    +0x5000 (0x0A00) RX Ring    16 x 2048 B slots (frame + 4 B FCS)
//============================================================================

module bebox_enet_bridge #(
    parameter int CLK_HZ = 33_333_333
)(
    input  logic        clk,
    input  logic        pwr_rst,
    input  logic        rst,
    input  logic        enable,

    // TX Frame Interface from DEC 21040 (1-cycle synchronous M10K btx_addr -> btx_q)
    input  logic        btx_req,
    input  logic [10:0] btx_len,
    output logic [10:0] btx_addr,
    input  logic  [7:0] btx_q,
    output logic        btx_done,

    // RX Frame Interface to DEC 21040
    input  logic        brx_ready,
    output logic        brx_start,
    output logic [10:0] brx_len,
    output logic        brx_valid,
    output logic  [7:0] brx_data,

    // Guest MAC & Filter Mode (published to +0x0030)
    input  logic [47:0] guest_mac,
    input  logic  [1:0] guest_rx_mode,
    input  logic        guest_mac_valid,
    input  logic        guest_mac_stb,

    // Host Seed MAC & Link Status (polled from +0x0038)
    output logic [47:0] host_mac,
    output logic        host_mac_valid,
    output logic        link_up,

    // Single-Beat 64-bit DDR3 Master Port
    output logic        m_req,
    output logic        m_we,
    output logic [28:0] m_addr,
    output logic [63:0] m_wdata,
    input  logic [63:0] m_rdata,
    input  logic        m_ack
);

    localparam logic [28:0] BASE     = 29'h03FE_0000;
    localparam logic [12:0] A_MAGIC  = 13'h0000;
    localparam logic [12:0] A_GEN    = 13'h0001;
    localparam logic [12:0] A_TXWPTR = 13'h0002;
    localparam logic [12:0] A_TXRPTR = 13'h0003;
    localparam logic [12:0] A_RXWPTR = 13'h0004;
    localparam logic [12:0] A_RXRPTR = 13'h0005;
    localparam logic [12:0] A_MAC    = 13'h0006;
    localparam logic [12:0] A_PMAC   = 13'h0007;
    localparam logic [12:0] A_TXSLOT = 13'h0200; // +0x1000 (8 x 256 words)
    localparam logic [12:0] A_RXSLOT = 13'h0A00; // +0x5000 (16 x 256 words)

    localparam logic [63:0] MAGIC    = 64'h4242_5845_5448_3031; // "BBXETH01"

    // 50 us RX poll interval
    localparam int POLL_CYC = (CLK_HZ / 20_000 > 16) ? (CLK_HZ / 20_000) : 16;
    localparam int PW       = $clog2(POLL_CYC);

    logic [PW-1:0] poll_cnt;
    wire           poll_tick = (poll_cnt == PW'(POLL_CYC - 1));

    (* syn_encoding = "user" *) typedef enum logic [4:0] {
        S_OFF         = 5'd0,
        S_INIT_CLEAR  = 5'd1,
        S_INIT_GEN    = 5'd2,
        S_INIT_TXWPTR = 5'd3,
        S_INIT_TXRPTR = 5'd4,
        S_INIT_RXWPTR = 5'd5,
        S_INIT_RXRPTR = 5'd6,
        S_INIT_MAC    = 5'd7,
        S_INIT_MAGIC  = 5'd8,
        S_IDLE        = 5'd9,
        S_TX_PRIME    = 5'd10,
        S_TX_PACK     = 5'd11,
        S_TX_WRITE    = 5'd12,
        S_TX_NEXT     = 5'd13,
        S_TX_HDR      = 5'd14,
        S_TX_WPTR     = 5'd15,
        S_PMAC_PARSE  = 5'd16,
        S_RX_POLL     = 5'd17,
        S_RX_HDR      = 5'd18,
        S_RX_READ     = 5'd19,
        S_RX_STREAM   = 5'd20,
        S_RX_RPTR     = 5'd21,
        S_MAC         = 5'd22,
        S_WAIT        = 5'd23
    } bridge_state_t;

    (* syn_encoding = "user" *) bridge_state_t st, ret_st;

    logic [12:0] m_off;
    assign m_addr = {BASE[28:13], m_off};

    logic [15:0] gen_cnt;
    logic [31:0] tx_wptr;
    logic [31:0] rx_rptr;
    logic [31:0] rx_wptr_lat;
    logic [63:0] pack;
    logic [10:0] pos;
    logic [10:0] cur_len;
    logic        mac_dirty;
    logic  [1:0] prev_rx_mode;
    logic        drop_seen;
    logic        disable_pend;

    assign m_wdata = pack;
    assign brx_len = cur_len;

    wire [12:0] tx_slot_base = A_TXSLOT + {2'b00, tx_wptr[2:0], 8'h00};
    wire [12:0] rx_slot_base = A_RXSLOT + {1'b0,  rx_rptr[3:0], 8'h00};

    // Single-call-site DDR3 command latch
    logic        op_go;
    logic        op_we;
    logic [12:0] op_off;
    logic [63:0] op_data;
    (* syn_encoding = "user" *) bridge_state_t op_ret;

    /* verilator lint_off BLKSEQ */
    task automatic issue_ddr(
        input logic          we,
        input logic   [12:0] off,
        input logic   [63:0] data,
        input bridge_state_t nxt
    );
        begin
            op_go   = 1'b1;
            op_we   = we;
            op_off  = off;
            op_data = data;
            op_ret  = nxt;
        end
    endtask
    /* verilator lint_on BLKSEQ */

    always_ff @(posedge clk) begin
        /* verilator lint_off BLKSEQ */
        op_go   = 1'b0;
        op_we   = 1'b0;
        op_off  = 13'd0;
        op_data = 64'd0;
        op_ret  = S_IDLE;
        /* verilator lint_on BLKSEQ */

        btx_done  <= 1'b0;
        brx_start <= 1'b0;
        brx_valid <= 1'b0;

        if (pwr_rst) begin
            gen_cnt <= 16'd0;
        end

        if (rst) begin
            st             <= S_INIT_CLEAR;
            ret_st         <= S_IDLE;
            m_req          <= 1'b0;
            m_we           <= 1'b0;
            m_off          <= 13'd0;
            tx_wptr        <= 32'd0;
            rx_rptr        <= 32'd0;
            rx_wptr_lat    <= 32'd0;
            poll_cnt       <= '0;
            pack           <= 64'd0;
            pos            <= 11'd0;
            cur_len        <= 11'd0;
            btx_addr       <= 11'd0;
            mac_dirty      <= 1'b0;
            prev_rx_mode   <= 2'd0;
            drop_seen      <= 1'b0;
            disable_pend   <= 1'b0;
            host_mac       <= 48'h08_00_2B_BE_B0_01;
            host_mac_valid <= 1'b0;
            link_up        <= 1'b1;
        end else begin
            poll_cnt <= poll_tick ? '0 : (poll_cnt + 1'd1);
            if (guest_mac_stb || (guest_rx_mode != prev_rx_mode)) begin
                mac_dirty    <= 1'b1;
                prev_rx_mode <= guest_rx_mode;
            end
            if (!btx_req) drop_seen <= 1'b0;
            if (!enable && st != S_OFF) disable_pend <= 1'b1;

            unique case (st)
                S_OFF: begin
                    m_req   <= 1'b0;
                    link_up <= 1'b0;
                    if (btx_req && !drop_seen) begin
                        btx_done  <= 1'b1;
                        drop_seen <= 1'b1;
                    end
                    if (enable) begin
                        tx_wptr      <= 32'd0;
                        rx_rptr      <= 32'd0;
                        rx_wptr_lat  <= 32'd0;
                        poll_cnt     <= '0;
                        disable_pend <= 1'b0;
                        link_up      <= 1'b1;
                        st           <= S_INIT_CLEAR;
                    end
                end

                // Zero MAGIC first so host stops touching rings during reset
                S_INIT_CLEAR: begin
                    gen_cnt     <= gen_cnt + 16'd1;
                    tx_wptr     <= 32'd0;
                    rx_rptr     <= 32'd0;
                    rx_wptr_lat <= 32'd0;
                    poll_cnt    <= '0;
                    issue_ddr(1'b1, A_MAGIC, 64'd0, S_INIT_GEN);
                end
                S_INIT_GEN:    issue_ddr(1'b1, A_GEN,    {48'd0, gen_cnt}, S_INIT_TXWPTR);
                S_INIT_TXWPTR: issue_ddr(1'b1, A_TXWPTR, 64'd0,   S_INIT_TXRPTR);
                S_INIT_TXRPTR: issue_ddr(1'b1, A_TXRPTR, 64'd0,   S_INIT_RXWPTR);
                S_INIT_RXWPTR: issue_ddr(1'b1, A_RXWPTR, 64'd0,   S_INIT_RXRPTR);
                S_INIT_RXRPTR: issue_ddr(1'b1, A_RXRPTR, 64'd0,   S_INIT_MAC);
                S_INIT_MAC: begin
                    mac_dirty <= guest_mac_stb;
                    if (enable && !disable_pend) begin
                        issue_ddr(1'b1, A_MAC, {guest_mac_valid, 5'd0, guest_rx_mode, 8'd0, guest_mac}, S_INIT_MAGIC);
                    end else begin
                        disable_pend <= 1'b0;
                        issue_ddr(1'b1, A_MAC, 64'd0, S_OFF);
                    end
                end
                S_INIT_MAGIC: issue_ddr(1'b1, A_MAGIC, MAGIC, S_IDLE);

                S_IDLE: begin
                    if (disable_pend || !enable) begin
                        disable_pend <= 1'b0;
                        st           <= S_INIT_CLEAR;
                    end else if (btx_req && !drop_seen) begin
                        // Pad wire frames < 60 B up to 60 B while preserving 14..2040 B TX
                        pos      <= 11'd0;
                        pack     <= 64'd0;
                        cur_len  <= (btx_len < 11'd60) ? 11'd60 : btx_len;
                        btx_addr <= 11'd0;
                        st       <= S_TX_PRIME;
                    end else if (rx_rptr != rx_wptr_lat && brx_ready) begin
                        // Immediate burst drain of remaining queued RX frames
                        issue_ddr(1'b0, rx_slot_base, 64'd0, S_RX_HDR);
                    end else if (mac_dirty) begin
                        st <= S_MAC;
                    end else if (poll_tick) begin
                        issue_ddr(1'b0, A_PMAC, 64'd0, S_PMAC_PARSE);
                    end
                end

                // ---- TX Path (DEC 21040 tx_ram -> DDR3 TX slot) ----
                S_TX_PRIME: begin
                    // btx_q is valid on the next cycle for btx_addr == pos
                    btx_addr <= pos + 11'd1;
                    st       <= S_TX_PACK;
                end

                S_TX_PACK: begin
                    logic [7:0] wire_b;
                    if (!btx_req) begin
                        st <= S_IDLE;
                    end else begin
                        wire_b = (pos < btx_len) ? btx_q : 8'h00;
                        pack   <= {wire_b, pack[63:8]};
                        if (pos[2:0] == 3'd7) begin
                            st <= S_TX_WRITE;
                        end else begin
                            pos      <= pos + 11'd1;
                            btx_addr <= pos + 11'd2;
                        end
                    end
                end

                S_TX_WRITE: begin
                    issue_ddr(1'b1, tx_slot_base + 13'd1 + {5'd0, pos[10:3]}, pack,
                              (pos + 11'd1 >= cur_len) ? S_TX_HDR : S_TX_NEXT);
                end

                S_TX_NEXT: begin
                    if (!btx_req) begin
                        st <= S_IDLE;
                    end else begin
                        pos      <= pos + 11'd1;
                        pack     <= 64'd0;
                        btx_addr <= pos + 11'd1;
                        st       <= S_TX_PRIME;
                    end
                end

                S_TX_HDR: begin
                    issue_ddr(1'b1, tx_slot_base, {53'd0, cur_len}, S_TX_WPTR);
                end

                S_TX_WPTR: begin
                    tx_wptr   <= tx_wptr + 32'd1;
                    btx_done  <= 1'b1;
                    drop_seen <= 1'b1;
                    issue_ddr(1'b1, A_TXWPTR, {32'd0, tx_wptr + 32'd1}, S_IDLE);
                end

                // ---- Poll HOST_PMAC then RX_WPTR ----
                S_PMAC_PARSE: begin
                    if (pack[63]) begin
                        host_mac       <= pack[47:0];
                        host_mac_valid <= 1'b1;
                        link_up        <= pack[62];
                    end
                    issue_ddr(1'b0, A_RXWPTR, 64'd0, S_RX_POLL);
                end

                S_RX_POLL: begin
                    rx_wptr_lat <= pack[31:0];
                    if (pack[31:0] != rx_rptr && brx_ready) begin
                        issue_ddr(1'b0, rx_slot_base, 64'd0, S_RX_HDR);
                    end else begin
                        st <= S_IDLE;
                    end
                end

                // ---- RX Path (DDR3 RX slot -> DEC 21040 rx_ram) ----
                S_RX_HDR: begin
                    cur_len <= pack[10:0];
                    pos     <= 11'd0;
                    if (pack[10:0] < 11'd64 || pack[10:0] > 11'd2040) begin
                        st <= S_RX_RPTR;
                    end else if (!brx_ready) begin
                        st <= S_IDLE;
                    end else begin
                        brx_start <= 1'b1;
                        issue_ddr(1'b0, rx_slot_base + 13'd1, 64'd0, S_RX_READ);
                    end
                end

                S_RX_READ: begin
                    st <= S_RX_STREAM;
                end

                S_RX_STREAM: begin
                    brx_valid <= 1'b1;
                    brx_data  <= pack[7:0];
                    pack      <= {8'h00, pack[63:8]};
                    if (pos + 11'd1 >= cur_len) begin
                        st <= S_RX_RPTR;
                    end else if (pos[2:0] == 3'd7) begin
                        issue_ddr(1'b0, rx_slot_base + 13'd2 + {5'd0, pos[10:3]}, 64'd0, S_RX_READ);
                    end
                    pos <= pos + 11'd1;
                end

                S_RX_RPTR: begin
                    rx_rptr <= rx_rptr + 32'd1;
                    issue_ddr(1'b1, A_RXRPTR, {32'd0, rx_rptr + 32'd1}, S_IDLE);
                end

                // ---- Guest MAC / Filter Mode Publish ----
                S_MAC: begin
                    mac_dirty <= guest_mac_stb;
                    issue_ddr(1'b1, A_MAC, {guest_mac_valid, 5'd0, guest_rx_mode, 8'd0, guest_mac}, S_IDLE);
                end

                // ---- DDR3 Single-Beat Wait ----
                S_WAIT: begin
                    if (m_ack) begin
                        m_req <= 1'b0;
                        m_we  <= 1'b0;
                        if (!m_we) pack <= m_rdata;
                        st <= ret_st;
                    end
                end

                default: st <= S_IDLE;
            endcase

            if (op_go) begin
                m_req  <= 1'b1;
                m_we   <= op_we;
                m_off  <= op_off;
                if (op_we) pack <= op_data;
                ret_st <= op_ret;
                st     <= S_WAIT;
            end
        end
    end

endmodule
