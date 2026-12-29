// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  dec21040_tulip.sv -- DECchip 21040 ("Tulip") PCI Bus-Master Ethernet NIC
//
//  Implements PCI 1011:0002 (Pass 2.3) in PCI Slot 2 (00:0e.0):
//    - 128-byte PCI I/O BAR0 + 128-byte PCI MMIO BAR1 (8-byte CSR stride)
//    - Coherent 32-bit PCI Bus-Master scatter-gather RX/TX descriptor rings
//      (contiguous DSL rings, TER/RER wrap, TCH/RCH chaining, BS1+BS2 buffers)
//    - 192-byte Setup Frame parser (16-MAC Perfect, 512-bit CRC-32 Hash + 1
//      Perfect, Inverse, and Hash-Only filtering modes)
//    - Dynamic 32-byte CSR9 Ethernet ID ROM with DEC end-around-carry checksum
//    - Internal/External Loopback (CSR6[OM]) with hardware IEEE 802.3 FCS
//    - Reset-free M10K 2 KB TX buffer and dual-slot 4 KB RX ping-pong buffer
//
//  References:
//    - DECchip 21040 Ethernet LAN Controller for PCI Hardware Reference Manual
//      (Digital Equipment Corp., EC-N0752-72, May 1994)
//    - PCI Local Bus Specification, Revision 2.1
//    - IEEE Std 802.3-1993 (CSMA/CD Access Method & CRC-32 FCS)
//============================================================================

module dec21040_tulip #(
    parameter int CLK_HZ = 33_333_333
)(
    input  logic        clk,
    input  logic        rst,
    input  logic        enable,

    // PCI Type 0 Configuration Space (Bus 0, Dev 14, Func 0)
    input  logic        cfg_req,
    input  logic        cfg_we,
    input  logic  [7:0] cfg_reg,
    input  logic  [3:0] cfg_be,
    input  logic [31:0] cfg_wdata,
    output logic [31:0] cfg_rdata,
    output logic        cfg_ack,
    output logic        pci_io_en,
    output logic        pci_mem_en,
    output logic [31:7] io_bar_base,
    output logic [31:7] mem_bar_base,

    // 32-bit CSR Slave (BAR0 PCI I/O or BAR1 PCI Memory, big-endian byte lanes)
    input  logic        reg_cs,
    input  logic        reg_we,
    input  logic  [6:0] reg_addr,
    input  logic  [3:0] reg_be,
    input  logic [31:0] reg_wdata,
    output logic [31:0] reg_rdata,

    // 32-bit PCI Bus-Master DMA (byte-address-invariant big-endian lanes)
    output logic        bm_req,
    output logic        bm_we,
    output logic [31:0] bm_addr,
    output logic  [3:0] bm_be,
    output logic [31:0] bm_wdata_be,
    input  logic        bm_ack,
    input  logic        bm_rvalid,
    input  logic [31:0] bm_rdata_be,

    // PCI INTA# Interrupt (BeBox PCI Slot 2)
    output logic        irq,

    // Host MAC Seed & Link Status (from DDR3 mailbox)
    input  logic [47:0] host_mac,
    input  logic        host_mac_valid,
    input  logic        link_up,

    // Guest Station MAC & Filter Mode (to DDR3 mailbox)
    output logic [47:0] guest_mac,
    output logic  [1:0] guest_rx_mode,
    output logic        guest_mac_valid,
    output logic        guest_mac_stb,

    // TX Frame Interface to DDR3 Bridge
    output logic        btx_req,
    output logic [10:0] btx_len,
    input  logic [10:0] btx_addr,
    output logic  [7:0] btx_q,
    input  logic        btx_done,

    // RX Frame Interface from DDR3 Bridge (includes 4-byte FCS)
    output logic        brx_ready,
    input  logic        brx_start,
    input  logic [10:0] brx_len,
    input  logic        brx_valid,
    input  logic  [7:0] brx_data
);

    // -----------------------------------------------------------------------
    // Helper Functions (Byte-swap, CRC-32 step, DEC ID ROM checksum)
    // -----------------------------------------------------------------------
    function automatic logic [31:0] bswap32(input logic [31:0] v);
        return {v[7:0], v[15:8], v[23:16], v[31:24]};
    endfunction

    function automatic logic [31:0] crc32_2b_le(
        input logic [31:0] crc_in,
        input logic  [1:0] data_2b
    );
        logic [31:0] c;
        c = crc_in ^ {30'd0, data_2b};
        for (int i = 0; i < 2; i++) begin
            if (c[0]) c = (c >> 1) ^ 32'hEDB8_8320;
            else      c = (c >> 1);
        end
        return c;
    endfunction

    function automatic logic [7:0] dec_id_rom_byte(
        input logic [47:0] m,
        input logic [15:0] csum,
        input logic  [4:0] idx
    );
        logic [2:0] mir;
        mir = idx[3] ? ~idx[2:0] : idx[2:0];
        if (!idx[4]) begin
            unique case (mir)
                3'd0: return m[47:40];
                3'd1: return m[39:32];
                3'd2: return m[31:24];
                3'd3: return m[23:16];
                3'd4: return m[15:8];
                3'd5: return m[7:0];
                3'd6: return csum[7:0];
                3'd7: return csum[15:8];
            endcase
        end else if (idx[3]) begin
            unique case (idx[1:0])
                2'd0: return 8'hFF;
                2'd1: return 8'h00;
                2'd2: return 8'h55;
                2'd3: return 8'hAA;
            endcase
        end else begin
            return 8'h00;
        end
    endfunction

    // -----------------------------------------------------------------------
    // 1. PCI Configuration Space
    // -----------------------------------------------------------------------
    logic  [2:0] pci_cmd;
    logic  [7:0] pci_cls;
    logic  [7:0] pci_lat;
    logic [31:7] bar0_io;
    logic [31:7] bar1_mem;
    logic  [7:0] pci_iline;

    wire pci_bm_en = enable && pci_cmd[2];
    assign pci_io_en    = enable && pci_cmd[0];
    assign pci_mem_en   = enable && pci_cmd[1];
    assign io_bar_base  = bar0_io;
    assign mem_bar_base = bar1_mem;
    assign cfg_ack      = cfg_req;

    always_comb begin
        if (!enable) begin
            cfg_rdata = 32'hFFFF_FFFF;
        end else begin
            unique case (cfg_reg[6:2])
                5'h00: cfg_rdata = 32'h0002_1011;
                5'h01: cfg_rdata = {16'h0280, 13'd0, pci_cmd};
                5'h02: cfg_rdata = 32'h0200_0023;
                5'h03: cfg_rdata = {16'h0000, pci_lat, pci_cls};
                5'h04: cfg_rdata = {bar0_io,  7'b0000001};
                5'h05: cfg_rdata = {bar1_mem, 7'b0000000};
                5'h0F: cfg_rdata = {24'h00_0100, pci_iline};
                default: cfg_rdata = 32'h0000_0000;
            endcase
        end
    end

    // -----------------------------------------------------------------------
    // 2. CSR Registers & Station Address State
    // -----------------------------------------------------------------------
    localparam logic [47:0] DEFAULT_MAC = 48'h08_00_2B_BE_B0_01;

    logic        csr0_dbo_r;
    logic [14:0] csr0_lo_r;
    wire  [31:0] csr0 = {11'h7F0, csr0_dbo_r, 4'd0, csr0_lo_r, 1'b0};
    logic [31:0] csr3;
    logic [31:0] csr4;
    logic [14:0] csr5_lat;
    logic [31:0] csr6;
    logic [16:0] csr7;
    logic [16:0] csr8;
    logic  [4:0] csr9_idx;
    logic [16:0] csr11;
    logic        csr11_running;
    logic [15:0] csr13, csr14, csr15;

    wire [4:0] csr0_dsl = csr0_lo_r[5:1];
    wire       csr0_ble = csr0_lo_r[6];
    wire       csr0_dbo = csr0_dbo_r;

    wire       csr6_sr  = csr6[1];
    wire       csr6_pr  = csr6[6];
    wire       csr6_pm  = csr6[7];
    wire [1:0] csr6_om  = csr6[11:10];
    wire       csr6_st  = csr6[13];

    logic [2:0] ts_state;
    logic [2:0] rs_state;

    // Normal Interrupt Summary: TI(0) | TU(2) | RI(6) | ETI(10)
    wire csr5_nis = |((csr5_lat & csr7[14:0]) & 15'h0445);
    // Abnormal Interrupt Summary: TPS(1)|TJT(3)|UNF(5)|RU(7)|RPS(8)|RWT(9)|GTE(11)|LNF(12)|SE(13)
    wire csr5_ais = |((csr5_lat & csr7[14:0]) & 15'h3BBA);

    wire [31:0] csr5_full = {
        9'd0,
        ts_state,
        rs_state,
        csr5_nis,
        csr5_ais,
        csr5_lat
    };

    assign irq = enable && (|({csr5_nis, csr5_ais, csr5_lat} & csr7));

    // Sequential 6-cycle DEC SROM end-around-carry checksum on reset or MAC update
    wire [47:0] rom_mac = host_mac_valid ? host_mac : DEFAULT_MAC;
    logic [47:0] rom_mac_lat;
    logic [17:0] csum_acc;
    logic  [2:0] csum_step;

    wire [15:0] csum_w0  = {rom_mac_lat[39:32], rom_mac_lat[47:40]};
    wire [15:0] csum_w1  = {rom_mac_lat[23:16], rom_mac_lat[31:24]};
    wire [15:0] csum_w2  = {rom_mac_lat[7:0],   rom_mac_lat[15:8]};
    wire [17:0] csum_lhs = (csum_step == 3'd2) ? {csum_acc[16:0], 1'b0} : csum_acc;
    wire [17:0] csum_rhs = (csum_step == 3'd2) ? {1'b0, csum_w1, 1'b0}  :
                           (csum_step == 3'd4) ? {2'd0, csum_w2}        :
                                                 18'h0_FFFF;
    wire [17:0] csum_alu = csum_step[0] ? (csum_lhs - csum_rhs) : (csum_lhs + csum_rhs);
    wire [15:0] rom_csum = csum_acc[15:0];

    always_ff @(posedge clk) begin
        if (rst) begin
            rom_mac_lat <= DEFAULT_MAC;
            csum_acc    <= 18'd0;
            csum_step   <= 3'd0;
        end else begin
            unique case (csum_step)
                3'd0: begin
                    csum_acc  <= {1'b0, csum_w0, 1'b0};
                    csum_step <= 3'd1;
                end
                3'd1, 3'd3, 3'd5: begin
                    if (|csum_acc[17:16]) csum_acc <= csum_alu;
                    csum_step <= csum_step + 3'd1;
                end
                3'd2, 3'd4: begin
                    csum_acc  <= csum_alu;
                    csum_step <= csum_step + 3'd1;
                end
                default: begin
                    if (rom_mac != rom_mac_lat) begin
                        rom_mac_lat <= rom_mac;
                        csum_step   <= 3'd0;
                    end
                end
            endcase
        end
    end

    // Setup Frame Filter State (backed by reset-free M10Ks to save ~1,280 FFs & ~930 ALUTs)
    // filter_mode: 00 = Perfect (16 MACs), 01 = Hash + 1 Perfect, 10 = Inverse, 11 = Hash-Only
    logic  [1:0] filter_mode;
    logic        setup_done;
    logic        has_mcast_entry;

    (* ramstyle = "M10K" *) logic [47:0] perfect_mac_ram [0:15];
    logic        pmac_ram_we;
    logic  [3:0] pmac_ram_waddr, pmac_ram_raddr;
    logic [47:0] pmac_ram_wdata, pmac_ram_q;

    always_ff @(posedge clk) begin
        if (pmac_ram_we) perfect_mac_ram[pmac_ram_waddr] <= pmac_ram_wdata;
        pmac_ram_q <= perfect_mac_ram[pmac_ram_raddr];
    end

    (* ramstyle = "M10K" *) logic [15:0] hash_ram [0:31];
    logic        hash_ram_we;
    logic  [4:0] hash_ram_waddr, hash_ram_raddr;
    logic [15:0] hash_ram_wdata, hash_ram_q;

    always_ff @(posedge clk) begin
        if (hash_ram_we) hash_ram[hash_ram_waddr] <= hash_ram_wdata;
        hash_ram_q <= hash_ram[hash_ram_raddr];
    end

    logic [47:0] guest_mac_r;
    assign guest_mac = guest_mac_valid ? guest_mac_r : DEFAULT_MAC;
    wire [47:0] active_mac = guest_mac_valid ? guest_mac_r : rom_mac;
    assign guest_rx_mode = csr6_pr ? 2'd3 :
                           (csr6_pm || has_mcast_entry || filter_mode[0]) ? 2'd1 : 2'd0;

    // General-purpose timer tick (~204.8 us per count per DECchip 21040 HRM)
    localparam int GPT_DIV = (CLK_HZ / 4883 > 1) ? (CLK_HZ / 4883) : 1;
    localparam int GPT_W   = $clog2(GPT_DIV + 1);
    logic [GPT_W-1:0] gpt_sub;

    // -----------------------------------------------------------------------
    // 3. Reset-Free M10K TX (2 KB) & Dual-Slot RX (4 KB) Packet Buffers
    // -----------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [7:0] tx_ram [0:2047];
    logic        tx_ram_we;
    logic [10:0] tx_ram_waddr;
    logic  [7:0] tx_ram_wdata;
    logic [10:0] tx_ram_raddr;
    logic  [7:0] tx_ram_q;

    always_ff @(posedge clk) begin
        if (tx_ram_we) tx_ram[tx_ram_waddr] <= tx_ram_wdata;
        tx_ram_q <= tx_ram[tx_ram_raddr];
    end

    assign btx_q = tx_ram_q;

    (* ramstyle = "M10K" *) logic [7:0] rx_ram [0:4095];
    logic        rx_ram_we;
    logic [11:0] rx_ram_waddr;
    logic  [7:0] rx_ram_wdata;
    logic [11:0] rx_ram_raddr;
    logic  [7:0] rx_ram_q;

    always_ff @(posedge clk) begin
        if (rx_ram_we) rx_ram[rx_ram_waddr] <= rx_ram_wdata;
        rx_ram_q <= rx_ram[rx_ram_raddr];
    end

    // -----------------------------------------------------------------------
    // 4. Combinational CSR Read Mux (8-byte stride: reg_addr[6:3] = CSR0..15)
    // -----------------------------------------------------------------------
    logic [31:0] csr_rdata_le;
    always_comb begin
        unique case (reg_addr[6:3])
            4'd0:  csr_rdata_le = csr0;
            4'd3:  csr_rdata_le = csr3;
            4'd4:  csr_rdata_le = csr4;
            4'd5:  csr_rdata_le = csr5_full;
            4'd6:  csr_rdata_le = {csr6[31:5], (filter_mode == 2'b10), csr6[3], (filter_mode == 2'b11), csr6[1], filter_mode[0]};
            4'd7:  csr_rdata_le = {15'd0, csr7};
            4'd8:  csr_rdata_le = {15'd0, csr8};
            4'd9:  csr_rdata_le = {24'd0, dec_id_rom_byte(rom_mac_lat, rom_csum, csr9_idx)};
            4'd11: csr_rdata_le = {15'd0, csr11};
            4'd12: csr_rdata_le = link_up ? 32'h0000_0000 : 32'h0000_0006;
            4'd13: csr_rdata_le = {16'd0, csr13};
            4'd14: csr_rdata_le = {16'd0, csr14};
            4'd15: csr_rdata_le = {16'd0, csr15};
            default: csr_rdata_le = 32'h0000_0000;
        endcase
        reg_rdata = bswap32(csr_rdata_le);
    end

    // -----------------------------------------------------------------------
    // 5. RX Ingress Stream & Hardware Destination Address Filter
    // -----------------------------------------------------------------------
    logic  [1:0] rx_slot_valid;
    logic [10:0] rx_slot_len   [0:1];
    logic  [1:0] rx_slot_mcast;
    logic        rx_wr_slot;
    logic        rx_rd_slot;

    logic        rx_in_active;
    logic [10:0] rx_in_target;
    logic [10:0] rx_in_pos;
    logic [47:0] rx_in_dst;
    logic        rx_is_bcast;
    logic [31:0] shared_crc;

    // Sequential 24-cycle MAC CRC-32 + 16-cycle M10K MAC/Hash filter scanner
    logic        filt_scanning;
    logic        filt_crc_busy;
    logic  [4:0] filt_crc_step;
    logic  [4:0] filt_step;
    logic  [4:0] filt_hash_addr;
    logic  [3:0] filt_hash_bit;
    logic        filt_perf_hit;
    logic        filt_hash_hit;
    logic        filt_done;
    logic        rx_commit_pend;

    assign pmac_ram_raddr = filt_step[3:0];
    assign hash_ram_raddr = filt_hash_addr;

    // Loopback stream signals (generated by DMA/TX FSM when CSR6[OM] != 2'b00)
    logic        lb_active;
    logic        lb_start;
    logic [10:0] lb_total_len;
    logic        lb_byte_valid;
    logic  [7:0] lb_byte_data;

    wire rx_src_start = lb_active ? lb_start      : (brx_start && (csr6_om == 2'b00));
    wire [10:0] rx_src_len = lb_active ? lb_total_len : brx_len;
    wire rx_src_valid = lb_active ? lb_byte_valid : (brx_valid && (csr6_om == 2'b00));
    wire [7:0] rx_src_data = lb_active ? lb_byte_data : brx_data;

    assign brx_ready = enable && !rx_slot_valid[rx_wr_slot] && !rx_commit_pend && !lb_active && (csr6_om == 2'b00);

    function automatic logic eval_mac_verdict(
        input logic is_mcast,
        input logic is_bcast,
        input logic perf_hit,
        input logic hash_hit
    );
        if (csr6_pr) return 1'b1;
        if (is_mcast && csr6_pm) return 1'b1;

        unique case (filter_mode)
            2'b00: return perf_hit || (!setup_done && is_bcast);
            2'b01: return is_mcast ? (hash_hit || is_bcast) : perf_hit;
            2'b10: return !perf_hit;
            2'b11: return hash_hit || is_bcast;
        endcase
    endfunction

    // -----------------------------------------------------------------------
    // 6. Unified PCI Bus-Master DMA, Setup Frame, Loopback & TX/RX Rings FSM
    // -----------------------------------------------------------------------
    (* syn_encoding = "user" *) typedef enum logic [4:0] {
        D_IDLE         = 5'd0,
        // Unified TX/RX Descriptor Fetch (dma_is_rx selects ring)
        D_DESC_REQ     = 5'd1,
        D_DESC_WAIT    = 5'd2,
        // TX Setup Frame, Payload Gather, Loopback & Writeback
        D_TX_SETUP_REQ = 5'd3,
        D_TX_SETUP_WAIT= 5'd4,
        D_TX_BUF_REQ   = 5'd5,
        D_TX_BUF_WAIT  = 5'd6,
        D_TX_BUF_UNPACK= 5'd7,
        D_TX_SEND_WAIT = 5'd8,
        D_TX_LOOP_INIT = 5'd9,
        D_TX_LOOP_BODY = 5'd10,
        D_TX_LOOP_PAD  = 5'd11,
        D_TX_LOOP_FCS  = 5'd12,
        D_TX_WB_REQ    = 5'd13,
        D_TX_WB_WAIT   = 5'd14,
        // RX Buffer Scatter & Writeback
        D_RX_PREP_WORD = 5'd15,
        D_RX_PACK_BYTE = 5'd16,
        D_RX_BUF_REQ   = 5'd17,
        D_RX_BUF_WAIT  = 5'd18,
        D_RX_WB_REQ    = 5'd19,
        D_RX_WB_WAIT   = 5'd20
    } dma_state_t;

    (* syn_encoding = "user" *) dma_state_t dma_st;
    logic        dma_is_rx;

    logic [31:0] tx_desc_addr;
    logic [31:0] rx_desc_addr;
    logic        tx_wake;
    logic        rx_wake;
    logic        rr_tx_prio;

    logic  [1:0] desc_idx;
    logic [31:0] des1, des2, des3;

    // Shared active TX/RX DMA working cursors
    logic        dma_seg_second;
    logic [31:0] dma_cur_addr;
    logic [10:0] dma_seg_rem;
    logic [10:0] tx_pkt_len;
    logic [31:0] dma_dw_buf;
    logic  [5:0] setup_dw_idx;
    logic  [3:0] setup_ent;
    logic  [1:0] setup_sub;
    logic [31:0] setup_mac_hi;
    logic        setup_found_mcast;

    // Loopback serializer cursors
    logic [10:0] lb_rd_idx;
    logic [10:0] lb_pad_len;
    logic  [1:0] lb_fcs_idx;
    logic  [1:0] lb_crc_sub;
    logic        lb_primed;

    // RX scatter cursors
    logic [10:0] rx_pkt_pos;
    logic [10:0] rx_pkt_total;
    logic        rx_overflow;
    logic  [3:0] rx_word_be;
    logic  [1:0] rx_pack_lane;
    logic  [2:0] rx_pack_rem;

    // M10K read/write address muxing & single-instance 2-bit/cycle CRC-32 engine
    logic [31:0] crc_comb_out;
    logic  [7:0] setup_b0, setup_b1;
    logic  [7:0] unpack_sel_b;

    wire [31:0] reg_wdata_le     = bswap32(reg_wdata);
    wire  [3:0] reg_be_le        = {reg_be[0], reg_be[1], reg_be[2], reg_be[3]};
    wire [31:0] csr_w32          = merge_be32(csr_rdata_le, reg_wdata_le, reg_be_le);
    wire [31:0] bm_rdata_swapped = csr0_dbo ? bm_rdata_be : bswap32(bm_rdata_be);
    wire        swr_trigger      = reg_cs && reg_we && (reg_addr[6:3] == 4'd0) && reg_be_le[0] && reg_wdata_le[0];
    wire [10:0] rx_in_pos_p1     = rx_in_pos + 11'd1;
    wire [10:0] tx_pkt_len_p1    = tx_pkt_len + 11'd1;
    wire [10:0] lb_rd_idx_p1     = lb_rd_idx + 11'd1;
    wire [10:0] dma_seg_rem_m1   = dma_seg_rem - 11'd1;
    wire [10:0] rx_pkt_pos_p1    = rx_pkt_pos + 11'd1;
    // Shared 48-bit MAC comparator (step 0 checks active_mac; steps 1..16 check M10K perfect table)
    wire        filt_mac_eq      = (rx_in_dst == ((filt_step == 5'd0) ? active_mac : pmac_ram_q));
    // Shared 11-bit RX scatter segment length clamp
    wire [10:0] rx_seg_want      = (dma_st == D_DESC_WAIT) ? rx_slot_len[rx_rd_slot] : (rx_pkt_total - rx_pkt_pos);
    wire [10:0] rx_seg_bs        = (dma_st == D_DESC_WAIT && des1[10:0] != 11'd0) ? des1[10:0] : des1[21:11];
    wire [10:0] rx_seg_min       = (rx_seg_want < rx_seg_bs) ? rx_seg_want : rx_seg_bs;

    // Shared 32-bit DMA descriptor / buffer address adder (2:1 base mux)
    logic [31:0] dma_add_b;
    wire   [5:0] dsl_stride_dw = {1'b0, csr0_dsl} + 6'd4;
    wire  [31:0] cur_desc_base = dma_is_rx ? rx_desc_addr : tx_desc_addr;
    wire         dma_use_desc  = (dma_st == D_DESC_REQ) || (dma_st == D_DESC_WAIT) ||
                                 (dma_st == D_TX_WB_REQ) || (dma_st == D_RX_WB_REQ);
    wire  [31:0] dma_add_a     = dma_use_desc ? cur_desc_base : dma_cur_addr;
    always_comb begin
        unique case (dma_st)
            D_DESC_REQ:      dma_add_b = {28'd0, desc_idx, 2'b00};
            D_DESC_WAIT:     dma_add_b = {24'd0, dsl_stride_dw, 2'b00};
            D_TX_SETUP_REQ:  dma_add_b = {24'd0, setup_dw_idx, 2'b00};
            D_TX_BUF_REQ,
            D_RX_BUF_REQ,
            D_TX_WB_REQ,
            D_RX_WB_REQ:     dma_add_b = 32'd0;
            D_TX_BUF_UNPACK: dma_add_b = 32'd1;
            default:         dma_add_b = 32'd4;
        endcase
    end
    wire [31:0] dma_addr_sum = dma_add_a + dma_add_b;

    always_comb begin
        logic [7:0] filt_mac_byte, crc_src_byte;
        logic [1:0] crc_sub_sel, crc_comb_2b;

        if (dma_st == D_TX_LOOP_INIT)
            tx_ram_raddr = 11'd0;
        else if (dma_st == D_TX_LOOP_BODY)
            tx_ram_raddr = (lb_primed && (lb_crc_sub == 2'd3)) ? lb_rd_idx_p1 : lb_rd_idx;
        else
            tx_ram_raddr = btx_addr;

        rx_ram_raddr = {rx_rd_slot, rx_pkt_pos};

        if (csr0_ble) begin
            setup_b0 = bm_rdata_be[7:0];
            setup_b1 = bm_rdata_be[15:8];
        end else begin
            setup_b0 = bm_rdata_be[31:24];
            setup_b1 = bm_rdata_be[23:16];
        end

        unique case (dma_cur_addr[1:0])
            2'd0: unpack_sel_b = dma_dw_buf[31:24];
            2'd1: unpack_sel_b = dma_dw_buf[23:16];
            2'd2: unpack_sel_b = dma_dw_buf[15:8];
            2'd3: unpack_sel_b = dma_dw_buf[7:0];
        endcase

        rx_ram_we      = !rst && !swr_trigger && rx_in_active && rx_src_valid;
        rx_ram_waddr   = {rx_wr_slot, rx_in_pos};
        rx_ram_wdata   = rx_src_data;

        tx_ram_we      = !rst && !swr_trigger && (dma_st == D_TX_BUF_UNPACK) && (tx_pkt_len < 11'd2040);
        tx_ram_waddr   = tx_pkt_len;
        tx_ram_wdata   = unpack_sel_b;

        hash_ram_we    = !rst && !swr_trigger && (dma_st == D_TX_SETUP_WAIT) && bm_rvalid &&
                         filter_mode[0] && (setup_dw_idx < 6'd32);
        hash_ram_waddr = setup_dw_idx[4:0];
        hash_ram_wdata = {setup_b1, setup_b0};

        pmac_ram_we    = !rst && !swr_trigger && (dma_st == D_TX_SETUP_WAIT) && bm_rvalid &&
                         (filter_mode[0] ? (setup_dw_idx == 6'd41) : (setup_sub == 2'd2));
        pmac_ram_waddr = filter_mode[0] ? 4'd0 : setup_ent;
        pmac_ram_wdata = {setup_mac_hi, setup_b0, setup_b1};

        unique case (filt_crc_step[4:2])
            3'd0:    filt_mac_byte = rx_in_dst[47:40];
            3'd1:    filt_mac_byte = rx_in_dst[39:32];
            3'd2:    filt_mac_byte = rx_in_dst[31:24];
            3'd3:    filt_mac_byte = rx_in_dst[23:16];
            3'd4:    filt_mac_byte = rx_in_dst[15:8];
            default: filt_mac_byte = rx_in_dst[7:0];
        endcase
        if (dma_st == D_TX_LOOP_BODY) begin
            crc_src_byte = tx_ram_q;
            crc_sub_sel  = lb_crc_sub;
        end else if (dma_st == D_TX_LOOP_PAD) begin
            crc_src_byte = 8'h00;
            crc_sub_sel  = lb_crc_sub;
        end else begin
            crc_src_byte = filt_mac_byte;
            crc_sub_sel  = filt_crc_step[1:0];
        end
        unique case (crc_sub_sel)
            2'd0: crc_comb_2b = crc_src_byte[1:0];
            2'd1: crc_comb_2b = crc_src_byte[3:2];
            2'd2: crc_comb_2b = crc_src_byte[5:4];
            2'd3: crc_comb_2b = crc_src_byte[7:6];
        endcase
        crc_comb_out = crc32_2b_le(shared_crc, crc_comb_2b);
    end

    // CSR Write Decode Helpers

    function automatic logic [31:0] merge_be32(
        input logic [31:0] old_v,
        input logic [31:0] new_v,
        input logic  [3:0] be_le
    );
        logic [31:0] r;
        r[ 7: 0] = be_le[0] ? new_v[ 7: 0] : old_v[ 7: 0];
        r[15: 8] = be_le[1] ? new_v[15: 8] : old_v[15: 8];
        r[23:16] = be_le[2] ? new_v[23:16] : old_v[23:16];
        r[31:24] = be_le[3] ? new_v[31:24] : old_v[31:24];
        return r;
    endfunction

    always_ff @(posedge clk) begin
        guest_mac_stb <= 1'b0;
        lb_start      <= 1'b0;
        lb_byte_valid <= 1'b0;

        if (rst) begin
            pci_cmd       <= 3'd0;
            pci_cls       <= 8'h00;
            pci_lat       <= 8'h00;
            bar0_io       <= 25'd0;
            bar1_mem      <= 25'd0;
            pci_iline     <= 8'h00;
        end else if (enable && cfg_req && cfg_we) begin
            unique case (cfg_reg[6:2])
                5'h01: begin
                    if (cfg_be[0]) pci_cmd[2:0] <= cfg_wdata[2:0];
                end
                5'h03: begin
                    if (cfg_be[0]) pci_cls <= cfg_wdata[7:0];
                    if (cfg_be[1]) pci_lat <= cfg_wdata[15:8];
                end
                5'h04: begin
                    if (cfg_be[0]) bar0_io[7]     <= cfg_wdata[7];
                    if (cfg_be[1]) bar0_io[15:8]  <= cfg_wdata[15:8];
                    if (cfg_be[2]) bar0_io[23:16] <= cfg_wdata[23:16];
                    if (cfg_be[3]) bar0_io[31:24] <= cfg_wdata[31:24];
                end
                5'h05: begin
                    if (cfg_be[0]) bar1_mem[7]     <= cfg_wdata[7];
                    if (cfg_be[1]) bar1_mem[15:8]  <= cfg_wdata[15:8];
                    if (cfg_be[2]) bar1_mem[23:16] <= cfg_wdata[23:16];
                    if (cfg_be[3]) bar1_mem[31:24] <= cfg_wdata[31:24];
                end
                5'h0F: begin
                    if (cfg_be[0]) pci_iline <= cfg_wdata[7:0];
                end
                default: ;
            endcase
        end

        if (rst || swr_trigger) begin
            csr0_dbo_r      <= 1'b0;
            csr0_lo_r       <= 15'd0;
            csr3            <= 32'h0000_0000;
            csr4            <= 32'h0000_0000;
            csr5_lat        <= 15'd0;
            csr6            <= 32'h3200_0000;
            csr7            <= 17'd0;
            csr8            <= 17'd0;
            csr9_idx        <= 5'd0;
            csr11           <= 17'd0;
            csr11_running   <= 1'b0;
            csr13           <= 16'd0;
            csr14           <= 16'd0;
            csr15           <= 16'd0;
            gpt_sub         <= '0;

            ts_state        <= 3'b000;
            rs_state        <= 3'b000;
            dma_st          <= D_IDLE;
            dma_is_rx       <= 1'b0;
            bm_req          <= 1'b0;
            bm_we           <= 1'b0;
            btx_req         <= 1'b0;
            btx_len         <= 11'd0;

            tx_wake         <= 1'b0;
            rx_wake         <= 1'b0;
            rr_tx_prio      <= 1'b0;

            rx_slot_valid[0]<= 1'b0;
            rx_slot_valid[1]<= 1'b0;
            rx_wr_slot      <= 1'b0;
            rx_rd_slot      <= 1'b0;
            rx_in_active    <= 1'b0;
            filt_scanning   <= 1'b0;
            filt_crc_busy   <= 1'b0;
            filt_crc_step   <= 5'd0;
            filt_done       <= 1'b0;
            rx_commit_pend  <= 1'b0;
            lb_active       <= 1'b0;
            lb_crc_sub      <= 2'd0;
            lb_primed       <= 1'b0;

            if (rst) begin
                filter_mode     <= 2'b00;
                setup_done      <= 1'b0;
                has_mcast_entry <= 1'b0;
                guest_mac_valid <= 1'b0;
            end
        end else begin
            logic        rx_try_commit, rx_try_perf, rx_try_hash, csr8_inc;
            logic        setup_mac_valid_wr;
            logic [47:0] setup_mac_full;
            logic        dma_addr_ld, dma_addr_align4;
            (* syn_encoding = "user" *) logic  [1:0] dma_addr_sel;
            logic        dma_rem_ld;
            (* syn_encoding = "user" *) logic  [1:0] dma_rem_sel;
            logic        tx_desc_ld, rx_desc_ld;
            (* syn_encoding = "user" *) logic  [1:0] tx_desc_sel, rx_desc_sel; // 0=csr_w32, 1=csr4/csr3, 2=des2
            logic        lb_idx_clr, lb_idx_inc;
            logic        rx_pos_clr, rx_pos_inc;

            rx_try_commit      = 1'b0;
            rx_try_perf        = 1'b0;
            rx_try_hash        = 1'b0;
            csr8_inc           = 1'b0;
            dma_addr_ld        = 1'b0;
            dma_addr_align4    = 1'b0;
            dma_addr_sel       = 2'd0;
            dma_rem_ld         = 1'b0;
            dma_rem_sel        = 2'd0;
            tx_desc_ld         = 1'b0;
            tx_desc_sel        = 2'd0;
            rx_desc_ld         = 1'b0;
            rx_desc_sel        = 2'd0;
            lb_idx_clr         = 1'b0;
            lb_idx_inc         = 1'b0;
            rx_pos_clr         = 1'b0;
            rx_pos_inc         = 1'b0;
            setup_mac_full     = {setup_mac_hi, setup_b0, setup_b1};
            setup_mac_valid_wr = (dma_st == D_TX_SETUP_WAIT) && bm_rvalid &&
                                 (filter_mode[0] ? (setup_dw_idx == 6'd41) : (setup_sub == 2'd2)) &&
                                 !setup_mac_full[40] && (setup_mac_full != 48'd0);

            if (setup_mac_valid_wr) begin
                guest_mac_r     <= setup_mac_full;
                guest_mac_valid <= 1'b1;
            end else if (host_mac_valid && !setup_done && dma_st != D_TX_SETUP_REQ && dma_st != D_TX_SETUP_WAIT &&
                         (!guest_mac_valid || guest_mac_r != host_mac)) begin
                guest_mac_r     <= host_mac;
                guest_mac_valid <= 1'b1;
                guest_mac_stb   <= 1'b1;
            end

            // CSR11 General-Purpose Timer
            if (csr11_running && csr11[15:0] != 16'd0) begin
                if (gpt_sub >= GPT_W'(GPT_DIV - 1)) begin
                    gpt_sub <= '0;
                    if (csr11[15:0] == 16'd1) begin
                        csr5_lat[11] <= 1'b1;
                        if (!csr11[16]) begin
                            csr11[15:0]   <= 16'd0;
                            csr11_running <= 1'b0;
                        end
                    end else begin
                        csr11[15:0] <= csr11[15:0] - 16'd1;
                    end
                end else begin
                    gpt_sub <= gpt_sub + 1'd1;
                end
            end

            if (btx_req && btx_done && dma_st != D_TX_SEND_WAIT) begin
                btx_req <= 1'b0;
            end

            // RX Ingress Capture & Sequential 2b/cyc CRC-32 + M10K Hardware MAC Filtering
            if (filt_scanning) begin
                if (filt_crc_busy) begin
                    shared_crc <= crc_comb_out;
                    if (filt_crc_step == 5'd23) begin
                        filt_crc_busy  <= 1'b0;
                        filt_hash_addr <= crc_comb_out[8:4];
                        filt_hash_bit  <= crc_comb_out[3:0];
                    end else begin
                        filt_crc_step <= filt_crc_step + 5'd1;
                    end
                end else begin
                    logic next_perf, next_hash;
                    next_perf = filt_perf_hit;
                    next_hash = filt_hash_hit;

                    if (filt_step == 5'd0) begin
                        if (!setup_done && (filt_mac_eq || rx_is_bcast))
                            filt_perf_hit <= 1'b1;
                        filt_step <= 5'd1;
                    end else begin
                        if (filt_step == 5'd1) begin
                            next_hash     = hash_ram_q[filt_hash_bit];
                            filt_hash_hit <= next_hash;
                        end
                        if (setup_done && (filt_step == 5'd1 || !filter_mode[0]) && filt_mac_eq) begin
                            next_perf     = 1'b1;
                            filt_perf_hit <= 1'b1;
                        end

                        if (filt_step == 5'd16) begin
                            filt_scanning <= 1'b0;
                            filt_done     <= 1'b1;
                            if (rx_commit_pend) begin
                                rx_commit_pend <= 1'b0;
                                rx_try_commit  = 1'b1;
                                rx_try_perf    = next_perf;
                                rx_try_hash    = next_hash;
                            end
                        end else begin
                            filt_step <= filt_step + 5'd1;
                        end
                    end
                end
            end

            if (rx_src_start && !rx_slot_valid[rx_wr_slot] && !rx_commit_pend) begin
                rx_in_active  <= (rx_src_len >= 11'd18 && rx_src_len <= 11'd2040);
                rx_in_target  <= rx_src_len;
                rx_in_pos     <= 11'd0;
                filt_scanning <= 1'b0;
                filt_crc_busy <= 1'b0;
                filt_done     <= 1'b0;
            end

            if (rx_in_active && rx_src_valid) begin
                logic [47:0] next_dst;

                next_dst = rx_in_dst;
                if (rx_in_pos < 11'd6) begin
                    next_dst = {rx_in_dst[39:0], rx_src_data};
                    rx_in_dst <= next_dst;
                    if (rx_in_pos == 11'd5) begin
                        rx_is_bcast   <= (&next_dst);
                        filt_scanning <= 1'b1;
                        filt_step     <= 5'd0;
                        filt_perf_hit <= 1'b0;
                        filt_hash_hit <= 1'b0;
                        filt_done     <= 1'b0;
                        if (lb_active) begin
                            filt_crc_busy  <= 1'b0;
                            filt_hash_addr <= shared_crc[8:4];
                            filt_hash_bit  <= shared_crc[3:0];
                        end else begin
                            filt_crc_busy <= 1'b1;
                            filt_crc_step <= 5'd0;
                            shared_crc    <= 32'hFFFF_FFFF;
                        end
                    end
                end

                if (rx_in_pos_p1 >= rx_in_target) begin
                    rx_in_active <= 1'b0;
                    if (filt_done) begin
                        rx_try_commit = 1'b1;
                        rx_try_perf   = filt_perf_hit;
                        rx_try_hash   = filt_hash_hit;
                    end else begin
                        rx_commit_pend <= 1'b1;
                    end
                end else begin
                    rx_in_pos <= rx_in_pos_p1;
                end
            end else if (!rx_in_active && rx_slot_valid[rx_wr_slot] && rx_src_start && csr6_sr) begin
                csr8_inc = 1'b1;
            end

            // Single shared RX MAC verdict & slot commit
            if (rx_try_commit && csr6_sr && eval_mac_verdict(rx_in_dst[40], rx_is_bcast, rx_try_perf, rx_try_hash)) begin
                rx_slot_valid[rx_wr_slot] <= 1'b1;
                rx_slot_len[rx_wr_slot]   <= rx_in_target;
                rx_slot_mcast[rx_wr_slot] <= rx_in_dst[40];
                rx_wr_slot                <= ~rx_wr_slot;
            end

            // CSR Read / Write Side Effects (single shared csr_w32 merge)
            if (reg_cs && !reg_we) begin
                if (reg_addr[6:3] == 4'd8) begin
                    csr8 <= 17'd0;
                end else if (reg_addr[6:3] == 4'd9) begin
                    csr9_idx <= csr9_idx + 5'd1;
                end
            end else if (reg_cs && reg_we) begin
                unique case (reg_addr[6:3])
                    4'd0: begin
                        csr0_dbo_r <= csr_w32[20];
                        csr0_lo_r  <= csr_w32[15:1];
                    end
                    4'd1: if (csr6_st) tx_wake <= 1'b1;
                    4'd2: if (csr6_sr) rx_wake <= 1'b1;
                    4'd3: begin
                        csr3 <= {csr_w32[31:2], 2'b00};
                        if (!csr6_sr) begin rx_desc_ld = 1'b1; rx_desc_sel = 2'd0; end
                    end
                    4'd4: begin
                        csr4 <= {csr_w32[31:2], 2'b00};
                        if (!csr6_st) begin tx_desc_ld = 1'b1; tx_desc_sel = 2'd0; end
                    end
                    4'd5: begin
                        csr5_lat <= csr5_lat & ~(reg_wdata_le[14:0] & {{7{reg_be_le[1]}}, {8{reg_be_le[0]}}});
                    end
                    4'd6: begin
                        if (csr_w32[6] != csr6[6] || csr_w32[7] != csr6[7]) begin
                            guest_mac_stb <= 1'b1;
                        end
                        if (!csr6[13] && csr_w32[13]) begin
                            tx_desc_ld  = 1'b1; tx_desc_sel = 2'd1;
                            ts_state    <= 3'b001;
                            tx_wake     <= 1'b1;
                        end else if (csr6[13] && !csr_w32[13]) begin
                            ts_state     <= 3'b000;
                            tx_wake      <= 1'b0;
                            csr5_lat[1]  <= 1'b1;
                        end
                        if (!csr6[1] && csr_w32[1]) begin
                            rx_desc_ld  = 1'b1; rx_desc_sel = 2'd1;
                            rs_state    <= 3'b011;
                            rx_wake     <= 1'b1;
                        end else if (csr6[1] && !csr_w32[1]) begin
                            rs_state     <= 3'b000;
                            rx_wake      <= 1'b0;
                            csr5_lat[8]  <= 1'b1;
                        end
                        csr6 <= csr_w32;
                    end
                    4'd7:  csr7 <= csr_w32[16:0];
                    4'd9:  csr9_idx <= 5'd0;
                    4'd11: begin
                        csr11         <= csr_w32[16:0];
                        csr11_running <= (csr_w32[15:0] != 16'd0);
                        gpt_sub       <= '0;
                    end
                    4'd13: csr13 <= csr_w32[15:0];
                    4'd14: csr14 <= csr_w32[15:0];
                    4'd15: csr15 <= csr_w32[15:0];
                    default: ;
                endcase
            end

            // PCI Bus-Master DMA State Machine
            unique case (dma_st)
                D_IDLE: begin
                    logic want_tx, want_rx;
                    want_tx = pci_bm_en && csr6_st && !btx_req &&
                              ((ts_state != 3'b110 && ts_state != 3'b000) || tx_wake);
                    want_rx = pci_bm_en && csr6_sr && rx_slot_valid[rx_rd_slot];

                    if (rx_wake && rs_state == 3'b100 && csr6_sr) begin
                        rs_state <= 3'b011;
                        rx_wake  <= 1'b0;
                    end

                    if (want_tx && (!want_rx || rr_tx_prio)) begin
                        rr_tx_prio <= 1'b0;
                        tx_wake    <= 1'b0;
                        ts_state   <= 3'b001;
                        dma_is_rx  <= 1'b0;
                        desc_idx   <= 2'd0;
                        dma_st     <= D_DESC_REQ;
                    end else if (want_rx) begin
                        rr_tx_prio <= 1'b1;
                        rx_wake    <= 1'b0;
                        rs_state   <= 3'b111;
                        dma_is_rx  <= 1'b1;
                        desc_idx   <= 2'd0;
                        dma_st     <= D_DESC_REQ;
                    end
                end

                // Unified TX/RX 4-Dword Descriptor Fetch
                D_DESC_REQ: begin
                    bm_req  <= 1'b1;
                    bm_we   <= 1'b0;
                    bm_addr <= {dma_addr_sum[31:2], 2'b00};
                    bm_be   <= 4'hF;
                    dma_st  <= D_DESC_WAIT;
                end

                D_DESC_WAIT: begin
                    if (bm_rvalid) begin
                        bm_req <= 1'b0;
                        unique case (desc_idx)
                            2'd1: des1 <= bm_rdata_swapped;
                            2'd2: des2 <= bm_rdata_swapped;
                            2'd3: des3 <= bm_rdata_swapped;
                            default: ;
                        endcase

                        if (desc_idx == 2'd0 && !bm_rdata_swapped[31]) begin
                            if (!dma_is_rx) begin
                                if (csr6_st) begin
                                    ts_state    <= 3'b110;
                                    csr5_lat[2] <= 1'b1; // TU
                                end
                            end else begin
                                rx_slot_valid[rx_rd_slot] <= 1'b0;
                                rx_rd_slot                <= ~rx_rd_slot;
                                csr5_lat[7]               <= 1'b1; // RU
                                csr8_inc                  = 1'b1;
                                if (csr6_sr) rs_state <= 3'b100;
                            end
                            dma_st <= D_IDLE;
                        end else if (desc_idx < 2'd3) begin
                            desc_idx <= desc_idx + 2'd1;
                            dma_st   <= D_DESC_REQ;
                        end else begin
                            // Reuse des2 (dead after dma_cur_addr latch below) to hold next chained/sequential descriptor
                            des2 <= des1[24] ? {bm_rdata_swapped[31:2], 2'b00} : dma_addr_sum;

                            if (!dma_is_rx) begin
                                ts_state <= 3'b011;
                                if (des1[27]) begin
                                    filter_mode       <= {des1[28], des1[22]};
                                    setup_dw_idx      <= 6'd0;
                                    setup_ent         <= 4'd0;
                                    setup_sub         <= 2'd0;
                                    setup_found_mcast <= 1'b0;
                                    dma_addr_ld       = 1'b1;
                                    dma_addr_sel      = 2'd0; // des2
                                    dma_st            <= D_TX_SETUP_REQ;
                                end else begin
                                    if (des1[29]) tx_pkt_len <= 11'd0;
                                    dma_seg_second <= 1'b0;
                                    dma_addr_ld    = 1'b1;
                                    dma_addr_sel   = 2'd0; // des2
                                    dma_rem_ld     = 1'b1;
                                    dma_rem_sel    = 2'd0; // des1[10:0]
                                    if (des1[10:0] != 11'd0) begin
                                        dma_st <= D_TX_BUF_REQ;
                                    end else if (!des1[24] && des1[21:11] != 11'd0) begin
                                        dma_seg_second <= 1'b1;
                                        dma_addr_sel   = 2'd1; // bm_rdata_swapped
                                        dma_rem_sel    = 2'd1; // des1[21:11]
                                        dma_st         <= D_TX_BUF_REQ;
                                    end else begin
                                        dma_st <= des1[30] ? D_TX_SEND_WAIT : D_TX_WB_REQ;
                                    end
                                end
                            end else begin
                                logic [11:0] cap_total;
                                logic [10:0] bs1, bs2;
                                bs1       = des1[10:0];
                                bs2       = des1[24] ? 11'd0 : des1[21:11];
                                cap_total = {1'b0, bs1} + {1'b0, bs2};

                                rx_pos_clr     = 1'b1;
                                rx_pkt_total   <= rx_slot_len[rx_rd_slot];
                                rx_overflow    <= ({1'b0, rx_slot_len[rx_rd_slot]} > cap_total);
                                dma_seg_second <= 1'b0;
                                dma_addr_ld    = 1'b1;
                                dma_addr_sel   = 2'd0; // des2

                                if (bs1 != 11'd0) begin
                                    dma_rem_ld  = 1'b1;
                                    dma_rem_sel = 2'd2; // rx_seg_min
                                    dma_st      <= D_RX_PREP_WORD;
                                end else if (bs2 != 11'd0) begin
                                    dma_seg_second <= 1'b1;
                                    dma_addr_sel   = 2'd1; // bm_rdata_swapped
                                    dma_rem_ld     = 1'b1;
                                    dma_rem_sel    = 2'd2; // rx_seg_min
                                    dma_st         <= D_RX_PREP_WORD;
                                end else begin
                                    rx_overflow <= 1'b1;
                                    dma_st      <= D_RX_WB_REQ;
                                end
                            end
                        end
                    end
                end

                // ---- 192-Byte Setup Frame DMA & Table Populate ----
                D_TX_SETUP_REQ: begin
                    bm_req  <= 1'b1;
                    bm_we   <= 1'b0;
                    bm_addr <= {dma_addr_sum[31:2], 2'b00};
                    bm_be   <= 4'hF;
                    dma_st  <= D_TX_SETUP_WAIT;
                end

                D_TX_SETUP_WAIT: begin
                    if (bm_rvalid) begin
                        bm_req <= 1'b0;

                        if (filter_mode[0] ? (setup_dw_idx == 6'd39) : (setup_sub == 2'd0))
                            setup_mac_hi[31:16] <= {setup_b0, setup_b1};
                        else if (filter_mode[0] ? (setup_dw_idx == 6'd40) : (setup_sub == 2'd1))
                            setup_mac_hi[15:0] <= {setup_b0, setup_b1};

                        if (!filter_mode[0]) begin
                            if (setup_sub == 2'd2) begin
                                if (setup_mac_full[40] && setup_mac_full != 48'hFF_FF_FF_FF_FF_FF)
                                    setup_found_mcast <= 1'b1;
                                setup_sub <= 2'd0;
                                setup_ent <= setup_ent + 4'd1;
                            end else begin
                                setup_sub <= setup_sub + 2'd1;
                            end
                        end

                        if (setup_dw_idx == 6'd47) begin
                            setup_done      <= 1'b1;
                            has_mcast_entry <= setup_found_mcast;
                            guest_mac_stb   <= 1'b1;
                            dma_st          <= D_TX_WB_REQ;
                        end else begin
                            setup_dw_idx <= setup_dw_idx + 6'd1;
                            dma_st       <= D_TX_SETUP_REQ;
                        end
                    end
                end

                // ---- TX Packet Payload Gather ----
                D_TX_BUF_REQ: begin
                    bm_req  <= 1'b1;
                    bm_we   <= 1'b0;
                    bm_addr <= {dma_addr_sum[31:2], 2'b00};
                    bm_be   <= 4'hF;
                    dma_st  <= D_TX_BUF_WAIT;
                end

                D_TX_BUF_WAIT: begin
                    if (bm_rvalid) begin
                        bm_req     <= 1'b0;
                        dma_dw_buf <= csr0_ble ? bswap32(bm_rdata_be) : bm_rdata_be;
                        dma_st     <= D_TX_BUF_UNPACK;
                    end
                end

                D_TX_BUF_UNPACK: begin
                    if (tx_pkt_len < 11'd2040) begin
                        tx_pkt_len <= tx_pkt_len_p1;
                    end

                    if (dma_seg_rem <= 11'd1) begin
                        if (!dma_seg_second && !des1[24] && des1[21:11] != 11'd0) begin
                            dma_seg_second <= 1'b1;
                            dma_addr_ld    = 1'b1;
                            dma_addr_sel   = 2'd2; // des3
                            dma_rem_ld     = 1'b1;
                            dma_rem_sel    = 2'd1; // des1[21:11]
                            dma_st         <= D_TX_BUF_REQ;
                        end else if (des1[30]) begin
                            if (csr6_om != 2'b00) begin
                                dma_st <= D_TX_LOOP_INIT;
                            end else if (tx_pkt_len_p1 >= 11'd14) begin
                                btx_req <= 1'b1;
                                btx_len <= (tx_pkt_len < 11'd2040) ? tx_pkt_len_p1 : 11'd2040;
                                dma_st  <= D_TX_SEND_WAIT;
                            end else begin
                                dma_st <= D_TX_WB_REQ;
                            end
                        end else begin
                            dma_st <= D_TX_WB_REQ;
                        end
                    end else begin
                        dma_addr_ld  = 1'b1;
                        dma_addr_sel = 2'd3; // dma_addr_sum
                        dma_rem_ld   = 1'b1;
                        dma_rem_sel  = 2'd3; // dma_seg_rem_m1
                        if (dma_cur_addr[1:0] == 2'd3) begin
                            dma_st <= D_TX_BUF_REQ;
                        end
                    end
                end

                D_TX_SEND_WAIT: begin
                    if (!btx_req) begin
                        dma_st <= D_TX_WB_REQ;
                    end else if (btx_done) begin
                        btx_req <= 1'b0;
                        dma_st  <= D_TX_WB_REQ;
                    end
                end

                // ---- Loopback Serializer + 2b/cyc CRC-32 FCS ----
                D_TX_LOOP_INIT: begin
                    logic [10:0] body_len;
                    logic [10:0] fcs_extra;
                    body_len  = (!des1[23] && tx_pkt_len < 11'd60) ? 11'd60 : tx_pkt_len;
                    fcs_extra = des1[26] ? 11'd0 : 11'd4;
                    if (!rx_slot_valid[rx_wr_slot] && tx_pkt_len >= 11'd14) begin
                        lb_active    <= 1'b1;
                        lb_start     <= 1'b1;
                        lb_total_len <= body_len + fcs_extra;
                        lb_pad_len   <= body_len;
                        lb_idx_clr   = 1'b1;
                        lb_crc_sub   <= 2'd0;
                        lb_primed    <= 1'b0;
                        shared_crc   <= 32'hFFFF_FFFF;
                        dma_st       <= D_TX_LOOP_BODY;
                    end else begin
                        dma_st <= D_TX_WB_REQ;
                    end
                end

                D_TX_LOOP_BODY: begin
                    if (!lb_primed) begin
                        lb_primed <= 1'b1;
                    end else begin
                        shared_crc <= crc_comb_out;
                        if (lb_crc_sub == 2'd3) begin
                            lb_crc_sub    <= 2'd0;
                            lb_byte_valid <= 1'b1;
                            lb_byte_data  <= tx_ram_q;
                            if (lb_rd_idx_p1 >= tx_pkt_len) begin
                                if (tx_pkt_len < lb_pad_len) begin
                                    lb_idx_inc = 1'b1;
                                    dma_st     <= D_TX_LOOP_PAD;
                                end else if (!des1[26]) begin
                                    lb_fcs_idx <= 2'd0;
                                    dma_st     <= D_TX_LOOP_FCS;
                                end else begin
                                    dma_st <= D_TX_WB_REQ;
                                end
                            end else begin
                                lb_idx_inc = 1'b1;
                            end
                        end else begin
                            lb_crc_sub <= lb_crc_sub + 2'd1;
                        end
                    end
                end

                D_TX_LOOP_PAD: begin
                    shared_crc <= crc_comb_out;
                    if (lb_crc_sub == 2'd3) begin
                        lb_crc_sub    <= 2'd0;
                        lb_byte_valid <= 1'b1;
                        lb_byte_data  <= 8'h00;
                        if (lb_rd_idx_p1 >= lb_pad_len) begin
                            if (!des1[26]) begin
                                lb_fcs_idx <= 2'd0;
                                dma_st     <= D_TX_LOOP_FCS;
                            end else begin
                                dma_st <= D_TX_WB_REQ;
                            end
                        end else begin
                            lb_idx_inc = 1'b1;
                        end
                    end else begin
                        lb_crc_sub <= lb_crc_sub + 2'd1;
                    end
                end

                D_TX_LOOP_FCS: begin
                    lb_byte_valid <= 1'b1;
                    lb_byte_data  <= ~shared_crc[7:0];
                    shared_crc    <= {8'hFF, shared_crc[31:8]};
                    if (lb_fcs_idx == 2'd3) begin
                        dma_st <= D_TX_WB_REQ;
                    end else begin
                        lb_fcs_idx <= lb_fcs_idx + 2'd1;
                    end
                end

                // ---- TX Descriptor Status Writeback ----
                D_TX_WB_REQ: begin
                    lb_active   <= 1'b0;
                    bm_req      <= 1'b1;
                    bm_we       <= 1'b1;
                    bm_addr     <= {dma_addr_sum[31:2], 2'b00};
                    bm_be       <= 4'hF;
                    bm_wdata_be <= 32'h0000_0000;
                    dma_st      <= D_TX_WB_WAIT;
                end

                D_TX_WB_WAIT: begin
                    if (bm_ack) begin
                        bm_req      <= 1'b0;
                        bm_we       <= 1'b0;
                        tx_desc_ld  = 1'b1;
                        tx_desc_sel = des1[25] ? 2'd1 : 2'd2;
                        if (des1[31] || des1[27]) begin
                            csr5_lat[0] <= 1'b1;
                        end
                        dma_st <= D_IDLE;
                    end
                end

                // ---- RX Packet Payload Scatter ----
                D_RX_PREP_WORD: begin
                    logic [2:0] max_in_dw;
                    max_in_dw    = 3'd4 - {1'b0, dma_cur_addr[1:0]};
                    rx_pack_rem  <= ({8'd0, max_in_dw} < dma_seg_rem) ? max_in_dw : dma_seg_rem[2:0];
                    rx_pack_lane <= dma_cur_addr[1:0];
                    rx_word_be   <= 4'h0;
                    dma_dw_buf   <= 32'd0;
                    rx_pos_inc   = 1'b1;
                    dma_st       <= D_RX_PACK_BYTE;
                end

                D_RX_PACK_BYTE: begin
                    logic [1:0] eff_lane;
                    eff_lane = csr0_ble ? (2'd3 - rx_pack_lane) : rx_pack_lane;
                    unique case (eff_lane)
                        2'd0: begin dma_dw_buf[31:24] <= rx_ram_q; rx_word_be[3] <= 1'b1; end
                        2'd1: begin dma_dw_buf[23:16] <= rx_ram_q; rx_word_be[2] <= 1'b1; end
                        2'd2: begin dma_dw_buf[15: 8] <= rx_ram_q; rx_word_be[1] <= 1'b1; end
                        2'd3: begin dma_dw_buf[ 7: 0] <= rx_ram_q; rx_word_be[0] <= 1'b1; end
                    endcase

                    dma_rem_ld  = 1'b1;
                    dma_rem_sel = 2'd3; // dma_seg_rem_m1
                    if (rx_pack_rem <= 3'd1) begin
                        dma_st <= D_RX_BUF_REQ;
                    end else begin
                        rx_pack_rem  <= rx_pack_rem - 3'd1;
                        rx_pack_lane <= rx_pack_lane + 2'd1;
                        rx_pos_inc   = 1'b1;
                    end
                end

                D_RX_BUF_REQ: begin
                    bm_req      <= 1'b1;
                    bm_we       <= 1'b1;
                    bm_addr     <= {dma_addr_sum[31:2], 2'b00};
                    bm_be       <= rx_word_be;
                    bm_wdata_be <= dma_dw_buf;
                    dma_st      <= D_RX_BUF_WAIT;
                end

                D_RX_BUF_WAIT: begin
                    if (bm_ack) begin
                        bm_req <= 1'b0;
                        bm_we  <= 1'b0;

                        if (dma_seg_rem != 11'd0) begin
                            dma_addr_ld     = 1'b1;
                            dma_addr_sel    = 2'd3; // dma_addr_sum
                            dma_addr_align4 = 1'b1;
                            dma_st          <= D_RX_PREP_WORD;
                        end else if (!dma_seg_second && !des1[24] && des1[21:11] != 11'd0 && (rx_pkt_pos < rx_pkt_total)) begin
                            dma_seg_second <= 1'b1;
                            dma_addr_ld    = 1'b1;
                            dma_addr_sel   = 2'd2; // des3
                            dma_rem_ld     = 1'b1;
                            dma_rem_sel    = 2'd2; // rx_seg_min
                            dma_st         <= D_RX_PREP_WORD;
                        end else begin
                            dma_st <= D_RX_WB_REQ;
                        end
                    end
                end

                // ---- RX Descriptor Status Writeback ----
                D_RX_WB_REQ: begin
                    logic [31:0] new_rdes0;
                    new_rdes0 = {
                        1'b0,
                        4'd0, rx_pkt_total,
                        rx_overflow,
                        rx_overflow,
                        2'b00,
                        1'b0,
                        rx_slot_mcast[rx_rd_slot],
                        1'b1,
                        !rx_overflow,
                        8'h20
                    };
                    bm_req      <= 1'b1;
                    bm_we       <= 1'b1;
                    bm_addr     <= {dma_addr_sum[31:2], 2'b00};
                    bm_be       <= 4'hF;
                    bm_wdata_be <= csr0_dbo ? new_rdes0 : bswap32(new_rdes0);
                    dma_st      <= D_RX_WB_WAIT;
                end

                D_RX_WB_WAIT: begin
                    if (bm_ack) begin
                        bm_req                    <= 1'b0;
                        bm_we                     <= 1'b0;
                        rx_slot_valid[rx_rd_slot] <= 1'b0;
                        rx_rd_slot                <= ~rx_rd_slot;
                        rx_desc_ld                = 1'b1;
                        rx_desc_sel               = des1[25] ? 2'd1 : 2'd2;
                        csr5_lat[6]               <= 1'b1;
                        if (csr6_sr) rs_state <= 3'b011;
                        dma_st <= D_IDLE;
                    end
                end

                default: dma_st <= D_IDLE;
            endcase

            // Single-site DMA pointer, descriptor cursor, & segment counter updates
            if (dma_addr_ld) begin
                unique case (dma_addr_sel)
                    2'd0: dma_cur_addr <= des2;
                    2'd1: dma_cur_addr <= bm_rdata_swapped;
                    2'd2: dma_cur_addr <= des3;
                    2'd3: dma_cur_addr <= dma_addr_align4 ? {dma_addr_sum[31:2], 2'b00} : dma_addr_sum;
                endcase
            end
            if (dma_rem_ld) begin
                unique case (dma_rem_sel)
                    2'd0: dma_seg_rem <= des1[10:0];
                    2'd1: dma_seg_rem <= des1[21:11];
                    2'd2: dma_seg_rem <= rx_seg_min;
                    2'd3: dma_seg_rem <= dma_seg_rem_m1;
                endcase
            end
            if (tx_desc_ld) begin
                unique case (tx_desc_sel)
                    2'd0:    tx_desc_addr <= {csr_w32[31:2], 2'b00};
                    2'd1:    tx_desc_addr <= {csr4[31:2], 2'b00};
                    default: tx_desc_addr <= des2;
                endcase
            end
            if (rx_desc_ld) begin
                unique case (rx_desc_sel)
                    2'd0:    rx_desc_addr <= {csr_w32[31:2], 2'b00};
                    2'd1:    rx_desc_addr <= {csr3[31:2], 2'b00};
                    default: rx_desc_addr <= des2;
                endcase
            end
            if (lb_idx_clr)      lb_rd_idx  <= 11'd0;
            else if (lb_idx_inc) lb_rd_idx  <= lb_rd_idx_p1;
            if (rx_pos_clr)      rx_pkt_pos <= 11'd0;
            else if (rx_pos_inc) rx_pkt_pos <= rx_pkt_pos_p1;

            if (csr8_inc) begin
                if (csr8[15:0] == 16'hFFFF) csr8[16] <= 1'b1;
                else                        csr8[15:0] <= csr8[15:0] + 16'd1;
            end
        end
    end

endmodule
