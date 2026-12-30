// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  bebox_cdc_bridges.sv -- Asynchronous Clock-Domain Crossing Bridges for
//                          Decoupled CPU Cluster (clk_cpu), PCI/ISA System
//                          (clk_sys), and DDR3 Arbiter (clk_ddr)
//
//  Modules:
//    1. bebox_tb_irq_cdc      : clk_sys -> clk_cpu timebase toggle, IRQ & reset sync
//    2. bebox_cpu_to_pci_cdc  : clk_cpu -> clk_sys 64-bit LFB write-combining
//                               coalescer, 256-entry posted PCI-Mem write FIFO,
//                               4 x 64-byte LFB burst read cache & non-posted CDC
//    3. bebox_dma_to_cpu_cdc  : clk_sys -> clk_cpu PCI/ISA DMA toggle bridge
//    4. bebox_cluster_ddr_cdc : clk_cpu <-> clk_ddr dual-clock command/return FIFOs
//
//  References:
//    - MPC105 PCI Bridge/Memory Controller User's Manual (Motorola MPC105UM/AD)
//    - MPC603e & EC603e RISC Microprocessor User's Manual (Motorola MPC603EUM/AD)
//    - PCI Local Bus Specification, Revision 2.1
//    - BeBox Hardware Reference (Be, Inc., 1996)
//============================================================================

/* verilator lint_off DECLFILENAME */

// ---------------------------------------------------------------------------
// 1. Timebase Tick, Level Interrupt Vector & Reset Synchronizer
//    clk_sys (33.33 MHz) -> clk_cpu (66.7 .. 133.3 MHz)
// ---------------------------------------------------------------------------
module bebox_tb_irq_cdc (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        tb_tick_sys,
    input  logic [31:0] irq_sources_sys,

    input  logic        clk_cpu,
    output logic        rst_cpu,
    output logic        tb_tick_cpu,
    output logic [31:0] irq_sources_cpu
);

    // Glitch-free source registers in clk_sys
    logic        rst_sys_r;
    logic        tb_tog_sys;
    logic [31:0] irq_sys_r;

    always_ff @(posedge clk_sys) begin
        rst_sys_r <= rst_sys;
        if (rst_sys) begin
            tb_tog_sys <= 1'b0;
            irq_sys_r  <= 32'd0;
        end else begin
            if (tb_tick_sys)
                tb_tog_sys <= ~tb_tog_sys;
            irq_sys_r <= irq_sources_sys;
        end
    end

    // 2-FF reset synchronizer into clk_cpu (replicated to separate local and external fanout)
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic rst_cpu_meta;
    (* dont_merge, maxfan = 64 *) logic rst_cpu_sync;
    (* dont_merge *) logic rst_cpu_loc;

    always_ff @(posedge clk_cpu) begin
        rst_cpu_meta <= rst_sys_r;
        rst_cpu_sync <= rst_cpu_meta;
        rst_cpu_loc  <= rst_cpu_meta;
    end

    assign rst_cpu = rst_cpu_sync;

    // 2-FF synchronizers + XOR edge detector in clk_cpu
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic        tb_tog_meta;
    logic        tb_tog_sync;
    logic        tb_tog_prev;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [31:0] irq_meta;
    logic [31:0] irq_sync;

    always_ff @(posedge clk_cpu) begin
        if (rst_cpu_loc) begin
            tb_tog_meta <= 1'b0;
            tb_tog_sync <= 1'b0;
            tb_tog_prev <= 1'b0;
            tb_tick_cpu <= 1'b0;
            irq_meta    <= 32'd0;
            irq_sync    <= 32'd0;
        end else begin
            tb_tog_meta <= tb_tog_sys;
            tb_tog_sync <= tb_tog_meta;
            tb_tog_prev <= tb_tog_sync;
            tb_tick_cpu <= tb_tog_sync ^ tb_tog_prev;

            irq_meta    <= irq_sys_r;
            irq_sync    <= irq_meta;
        end
    end

    assign irq_sources_cpu = irq_sync;

endmodule


// ---------------------------------------------------------------------------
// 2. CPU-to-PCI/ISA Bridge with 64-Bit LFB Write-Combining Coalescer,
//    256-Entry Posted PCI-Memory Write FIFO, 4 x 64-Byte Dual-Clock M10K
//    LFB Burst Read Cache, and Strictly Ordered Non-Posted Toggle Handshake
//    clk_cpu (master) -> clk_sys (PCI/ISA slave)
// ---------------------------------------------------------------------------
module bebox_cpu_to_pci_cdc #(
    parameter bit POSTED_MEM_WR = 1'b1
)(
    input  logic        clk_cpu,
    input  logic        rst_cpu,
    input  logic        clk_sys,
    input  logic        rst_sys,

    // Ordering & quiesce controls (clk_cpu)
    input  logic        cpu_sync_drain_req,
    output logic        cpu_posted_empty,
    output logic        cpu_pci_idle,

    // Upstream from MPC105 (clk_cpu)
    input  logic        cpu_pci_cfg_req,
    input  logic        cpu_pci_cfg_we,
    input  logic  [4:0] cpu_pci_cfg_dev,
    input  logic  [2:0] cpu_pci_cfg_func,
    input  logic  [7:0] cpu_pci_cfg_reg,
    input  logic  [3:0] cpu_pci_cfg_be,
    input  logic [31:0] cpu_pci_cfg_wdata,
    output logic [31:0] cpu_pci_cfg_rdata,
    output logic        cpu_pci_cfg_ack,

    input  logic        cpu_pci_io_req,
    input  logic        cpu_pci_io_we,
    input  logic [31:0] cpu_pci_io_addr,
    input  logic  [3:0] cpu_pci_io_be,
    input  logic [31:0] cpu_pci_io_wdata,
    output logic [31:0] cpu_pci_io_rdata,
    output logic        cpu_pci_io_ack,

    input  logic        cpu_pci_mem_req,
    input  logic        cpu_pci_mem_we,
    input  logic [31:0] cpu_pci_mem_addr,
    input  logic  [7:0] cpu_pci_mem_be,
    input  logic [63:0] cpu_pci_mem_wdata,
    output logic [63:0] cpu_pci_mem_rdata,
    output logic        cpu_pci_mem_ack,
    output logic        cpu_pci_mem_rvalid,

    input  logic        cpu_pci_iack_req,
    output logic  [7:0] cpu_pci_iack_vec,
    output logic        cpu_pci_iack_ack,

    // Downstream to pci_fabric & i82378zb_sio (clk_sys)
    output logic        sys_pci_cfg_req,
    output logic        sys_pci_cfg_we,
    output logic  [4:0] sys_pci_cfg_dev,
    output logic  [2:0] sys_pci_cfg_func,
    output logic  [7:0] sys_pci_cfg_reg,
    output logic  [3:0] sys_pci_cfg_be,
    output logic [31:0] sys_pci_cfg_wdata,
    input  logic [31:0] sys_pci_cfg_rdata,
    input  logic        sys_pci_cfg_ack,

    output logic        sys_pci_io_req,
    output logic        sys_pci_io_we,
    output logic [31:0] sys_pci_io_addr,
    output logic  [3:0] sys_pci_io_be,
    output logic [31:0] sys_pci_io_wdata,
    input  logic [31:0] sys_pci_io_rdata,
    input  logic        sys_pci_io_ack,

    output logic        sys_pci_mem_req,
    output logic        sys_pci_mem_we,
    output logic [31:0] sys_pci_mem_addr,
    output logic  [7:0] sys_pci_mem_be,
    output logic [63:0] sys_pci_mem_wdata,
    input  logic [63:0] sys_pci_mem_rdata,
    input  logic        sys_pci_mem_ack,
    input  logic        sys_pci_mem_rvalid,

    output logic        sys_pci_iack_req,
    input  logic  [7:0] sys_pci_iack_vec,
    input  logic        sys_pci_iack_ack
);

    typedef enum logic [1:0] {
        OP_CFG  = 2'd0,
        OP_IO   = 2'd1,
        OP_MEM  = 2'd2,
        OP_IACK = 2'd3
    } np_op_t;

    typedef enum logic [1:0] {
        NP_IDLE     = 2'd0,
        NP_WAIT     = 2'd1,
        NP_DONE     = 2'd2,
        NP_HIT_DONE = 2'd3
    } np_state_t;

    typedef enum logic [1:0] {
        SYS_IDLE    = 2'd0,
        SYS_PW_RD   = 2'd1,
        SYS_PW_WAIT = 2'd2,
        SYS_NP_WAIT = 2'd3
    } sys_state_t;

    function automatic logic [8:0] bin2gray9(input logic [8:0] b);
        return (b >> 1) ^ b;
    endfunction

    // 4 MB SVGA LFB BAR0 window (0x0000_0000..0x003F_FFFF), excluding legacy VGA 0x000A_0000..0x000B_FFFF
    function automatic logic is_lfb_mem_addr(input logic [31:0] addr);
        return (addr[31:22] == 10'd0) && (addr[21:17] != 5'b00101);
    endfunction

    function automatic logic [63:0] merge_be64(
        input logic [63:0] orig,
        input logic [63:0] wdata,
        input logic  [7:0] be
    );
        logic [63:0] r;
        for (int i = 0; i < 8; i++)
            r[i*8 +: 8] = be[i] ? wdata[i*8 +: 8] : orig[i*8 +: 8];
        return r;
    endfunction

    // -----------------------------------------------------------------------
    // 256 x 104b (2 KB) Posted PCI-Memory Write FIFO (reset-free dual-clock M10K)
    // -----------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [103:0] pw_mem [0:255];
    logic [103:0] pw_m10k_q;

    logic [8:0] pw_wptr_bin, pw_wptr_gray;
    logic       pw_full;

    logic [8:0] pw_rptr_bin, pw_rptr_gray;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [8:0] pw_wptr_gray_meta;
    logic [8:0] pw_wptr_gray_sync;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [8:0] pw_rptr_gray_meta;
    logic [8:0] pw_rptr_gray_sync;

    // 64-bit Write-Combining stage ahead of pw_mem (clk_cpu, 0 M10Ks)
    logic        wc_valid;
    logic [31:3] wc_addr;
    logic  [7:0] wc_be;
    logic [63:0] wc_wdata;
    logic  [3:0] wc_idle_cnt;

    // 4 x 64-byte (32 x 64-bit) Dual-Clock SDP M10K LFB Burst Read Cache
    (* ramstyle = "M10K, no_rw_check" *) logic [63:0] lfb_rc_mem [0:31];
    logic [63:0] lfb_rc_q;
    logic  [7:0] lfb_slot_dw_valid [0:3];
    logic [31:6] lfb_rc_tag [0:3];
    logic  [1:0] lfb_rc_rr;
    logic  [1:0] np_fill_slot;
    logic        hit_wc_match_r;
    logic        np_lfb_fill_hold;
    logic        np_fill_inv_r;

    // Non-posted toggle handshake state & shared holding registers
    np_state_t                    np_st;
    (* syn_encoding = "user" *) np_op_t np_op_hold;
    logic        np_we_hold;
    logic [31:0] np_addr_hold;
    logic  [7:0] np_be_hold;
    logic [63:0] np_wdata_hold;
    logic        np_req_tog;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic        np_req_tog_meta;
    logic        np_req_tog_sync;

    logic        np_ack_tog;
    logic [63:0] np_single_rdata;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic        np_ack_tog_meta;
    logic        np_ack_tog_sync;

    logic [63:0] cpu_rdata_r;
    logic        cpu_sync_drain_r;
    logic        pw_ack_r;
    logic        cpu_posted_empty_r;

    (* dont_merge *) logic rst_cpu_loc;
    always_ff @(posedge clk_cpu) begin
        rst_cpu_loc <= rst_cpu;
    end

    // -----------------------------------------------------------------------
    // clk_cpu Domain: Write-Combining Coalescer, LFB Read Cache & Master FSM
    // -----------------------------------------------------------------------
    wire pw_req_raw  = POSTED_MEM_WR && cpu_pci_mem_req && cpu_pci_mem_we;
    wire pw_req_lfb  = is_lfb_mem_addr(cpu_pci_mem_addr);
    wire np_mem_req  = cpu_pci_mem_req && (!cpu_pci_mem_we || !POSTED_MEM_WR);
    wire any_np_req  = cpu_pci_cfg_req || cpu_pci_io_req || cpu_pci_iack_req || np_mem_req;

    wire np_is_lfb_rd = np_mem_req && !cpu_pci_mem_we && pw_req_lfb;

    logic [3:0] lfb_slot_tag_match;
    logic [3:0] lfb_slot_dw_hit;
    logic [3:0] lfb_slot_bfm_alias;
    always_comb begin
        for (int s = 0; s < 4; s++) begin
            lfb_slot_tag_match[s] = (|lfb_slot_dw_valid[s]) &&
                                    (cpu_pci_mem_addr[31:6] == lfb_rc_tag[s]);
            lfb_slot_dw_hit[s]    = lfb_slot_dw_valid[s][cpu_pci_mem_addr[5:3]] &&
                                    (cpu_pci_mem_addr[31:6] == lfb_rc_tag[s]);
            lfb_slot_bfm_alias[s] = (|lfb_slot_dw_valid[s]) &&
                                    (cpu_pci_mem_addr[12:6] == lfb_rc_tag[s][12:6]) &&
                                    (cpu_pci_mem_addr[31:13] != lfb_rc_tag[s][31:13]);
        end
    end

    logic [1:0] lfb_hit_slot;
    always_comb begin
        if      (lfb_slot_dw_hit[0]) lfb_hit_slot = 2'd0;
        else if (lfb_slot_dw_hit[1]) lfb_hit_slot = 2'd1;
        else if (lfb_slot_dw_hit[2]) lfb_hit_slot = 2'd2;
        else                         lfb_hit_slot = 2'd3;
    end

    logic [1:0] lfb_alloc_slot;
    logic       lfb_alloc_use_rr;
    always_comb begin
        lfb_alloc_use_rr = 1'b0;
        if      (lfb_slot_tag_match[0])         lfb_alloc_slot = 2'd0;
        else if (lfb_slot_tag_match[1])         lfb_alloc_slot = 2'd1;
        else if (lfb_slot_tag_match[2])         lfb_alloc_slot = 2'd2;
        else if (lfb_slot_tag_match[3])         lfb_alloc_slot = 2'd3;
        else if (lfb_slot_dw_valid[0] == 8'h00) lfb_alloc_slot = 2'd0;
        else if (lfb_slot_dw_valid[1] == 8'h00) lfb_alloc_slot = 2'd1;
        else if (lfb_slot_dw_valid[2] == 8'h00) lfb_alloc_slot = 2'd2;
        else if (lfb_slot_dw_valid[3] == 8'h00) lfb_alloc_slot = 2'd3;
        else begin
            lfb_alloc_slot   = lfb_rc_rr;
            lfb_alloc_use_rr = 1'b1;
        end
    end

    wire lfb_rc_hit = (np_st == NP_IDLE) && !cpu_pci_cfg_req && !cpu_pci_io_req &&
                      !cpu_pci_iack_req && np_is_lfb_rd && !cpu_sync_drain_req &&
                      (|lfb_slot_dw_hit);

    // 1-cycle posted write acceptance gated directly on live + registered drain barriers
    wire pw_can_gate = pw_req_raw && !pw_ack_r && (np_st == NP_IDLE) && !any_np_req &&
                       !cpu_sync_drain_req && !cpu_sync_drain_r;

    // Coalesce disjoint or overlapping byte lanes within the same 64-bit LFB doubleword
    wire wc_can_merge = wc_valid && pw_req_lfb && (cpu_pci_mem_be != 8'h00) &&
                        (cpu_pci_mem_addr[31:3] == wc_addr);
    wire pw_merge_wc  = pw_can_gate && wc_can_merge;

    wire wc_need_flush = wc_valid && !pw_merge_wc &&
                         ((wc_be == 8'hFF) ||
                          (wc_idle_cnt == 4'd12) ||
                          cpu_sync_drain_req || cpu_sync_drain_r ||
                          ((np_st == NP_IDLE) && any_np_req && !lfb_rc_hit) ||
                          (pw_can_gate && !wc_can_merge));
    wire wc_push_fifo  = wc_need_flush && !pw_full;

    // Bypass empty WC buffer for non-LFB writes and already-full 64-bit LFB doublewords
    wire pw_direct_bypass = !wc_valid && pw_can_gate &&
                            (!pw_req_lfb || (cpu_pci_mem_be == 8'hFF)) && !pw_full;
    wire pw_load_wc_new   = pw_can_gate && pw_req_lfb &&
                            ((!wc_valid && !pw_direct_bypass) ||
                             (wc_valid && !wc_can_merge && !pw_full));

    wire pw_accept = pw_direct_bypass || pw_load_wc_new || pw_merge_wc;
    wire pw_push   = wc_push_fifo || pw_direct_bypass;

    wire [103:0] pw_push_entry = wc_valid ? {wc_addr, 3'b000, wc_be, wc_wdata}
                                          : {cpu_pci_mem_addr, cpu_pci_mem_be, cpu_pci_mem_wdata};

    // Gray read pointer advances only after sys_pci_mem_ack on clk_sys
    wire pw_drained         = (pw_wptr_gray == pw_rptr_gray_sync);
    assign cpu_posted_empty = cpu_posted_empty_r;
    assign cpu_pci_idle     = pw_drained && !wc_valid && !pw_push && !pw_accept && !pw_ack_r &&
                              (np_st == NP_IDLE);

    wire [8:0] pw_wptr_bin_next  = pw_wptr_bin + {8'd0, pw_push};
    wire [8:0] pw_wptr_gray_next = bin2gray9(pw_wptr_bin_next);
    wire       pw_full_next      = (pw_wptr_gray_next == {~pw_rptr_gray_sync[8:7], pw_rptr_gray_sync[6:0]});

    // LFB read cache coherency: overlay active wc_* bytes on hit; clear per-DW valid bit when a DW
    // enters pw_mem; invalidate all 4 slots on I/O, Config write, non-LFB write, drain, or 8 KB BFM alias.
    wire lfb_rc_inv_io_cfg = cpu_pci_io_req || (cpu_pci_cfg_req && cpu_pci_cfg_we) ||
                             cpu_sync_drain_req || cpu_sync_drain_r;
    wire lfb_rc_inv_mem_wr = cpu_pci_mem_req && cpu_pci_mem_we &&
                             (!POSTED_MEM_WR || !pw_req_lfb || (|lfb_slot_bfm_alias));
    wire lfb_rc_inv_now    = lfb_rc_inv_io_cfg || lfb_rc_inv_mem_wr;
    wire pw_inv_dw_en      = wc_push_fifo || (pw_direct_bypass && pw_req_lfb);
    wire [31:6] pw_inv_tag = pw_push_entry[103:78];
    wire  [2:0] pw_inv_dw  = pw_push_entry[77:75];
    wire np_wait_done      = (np_st == NP_WAIT) && (np_ack_tog_sync == np_req_tog);
    wire lfb_rc_fill_done  = np_wait_done && np_lfb_fill_hold && !np_fill_inv_r && !lfb_rc_inv_now;

    wire       lfb_rc_rden  = ((np_st == NP_IDLE) && lfb_rc_hit) || (np_wait_done && np_lfb_fill_hold);
    wire [4:0] lfb_rc_raddr = (np_st == NP_IDLE) ? {lfb_hit_slot, cpu_pci_mem_addr[5:3]}
                                                 : {np_fill_slot, np_addr_hold[5:3]};

    // Reset-free M10K write/read ports and WC payload FFs
    always_ff @(posedge clk_cpu) begin
        if (pw_push)
            pw_mem[pw_wptr_bin[7:0]] <= pw_push_entry;

        if (lfb_rc_rden)
            lfb_rc_q <= lfb_rc_mem[lfb_rc_raddr];

        if (pw_load_wc_new) begin
            wc_addr  <= cpu_pci_mem_addr[31:3];
            wc_be    <= cpu_pci_mem_be;
            wc_wdata <= cpu_pci_mem_wdata;
        end else if (pw_merge_wc) begin
            wc_be    <= wc_be | cpu_pci_mem_be;
            wc_wdata <= merge_be64(wc_wdata, cpu_pci_mem_wdata, cpu_pci_mem_be);
        end

        if (lfb_rc_fill_done)
            lfb_rc_tag[np_fill_slot] <= np_addr_hold[31:6];
    end

    always_ff @(posedge clk_cpu) begin
        if (rst_cpu_loc) begin
            pw_wptr_bin        <= 9'd0;
            pw_wptr_gray       <= 9'd0;
            pw_full            <= 1'b0;
            pw_rptr_gray_meta  <= 9'd0;
            pw_rptr_gray_sync  <= 9'd0;
            wc_valid           <= 1'b0;
            wc_idle_cnt        <= 4'd0;
            for (int s = 0; s < 4; s++)
                lfb_slot_dw_valid[s] <= 8'h00;
            lfb_rc_rr          <= 2'd0;
            np_fill_slot       <= 2'd0;
            hit_wc_match_r     <= 1'b0;
            np_lfb_fill_hold   <= 1'b0;
            np_fill_inv_r      <= 1'b0;
            np_ack_tog_meta    <= 1'b0;
            np_ack_tog_sync    <= 1'b0;
            np_st              <= NP_IDLE;
            np_op_hold         <= OP_CFG;
            np_we_hold         <= 1'b0;
            np_addr_hold       <= 32'd0;
            np_be_hold         <= 8'h00;
            np_wdata_hold      <= 64'd0;
            np_req_tog         <= 1'b0;
            cpu_rdata_r        <= 64'd0;
            cpu_sync_drain_r   <= 1'b0;
            pw_ack_r           <= 1'b0;
            cpu_posted_empty_r <= 1'b1;
        end else begin
            cpu_sync_drain_r   <= cpu_sync_drain_req;
            pw_ack_r           <= pw_accept;
            cpu_posted_empty_r <= pw_drained && !wc_valid && !pw_push && !pw_accept && !pw_ack_r;

            pw_rptr_gray_meta <= pw_rptr_gray;
            pw_rptr_gray_sync <= pw_rptr_gray_meta;

            np_ack_tog_meta   <= np_ack_tog;
            np_ack_tog_sync   <= np_ack_tog_meta;

            pw_wptr_bin       <= pw_wptr_bin_next;
            pw_wptr_gray      <= pw_wptr_gray_next;
            pw_full           <= pw_full_next;

            if (pw_load_wc_new || pw_merge_wc) begin
                wc_valid    <= 1'b1;
                wc_idle_cnt <= 4'd0;
            end else if (wc_push_fifo) begin
                wc_valid    <= 1'b0;
                wc_idle_cnt <= 4'd0;
            end else if (wc_valid && (wc_idle_cnt < 4'd12)) begin
                wc_idle_cnt <= wc_idle_cnt + 4'd1;
            end

            if (lfb_rc_inv_now) begin
                for (int s = 0; s < 4; s++)
                    lfb_slot_dw_valid[s] <= 8'h00;
            end else begin
                if (pw_inv_dw_en) begin
                    for (int s = 0; s < 4; s++) begin
                        if ((|lfb_slot_dw_valid[s]) && (lfb_rc_tag[s] == pw_inv_tag))
                            lfb_slot_dw_valid[s][pw_inv_dw] <= 1'b0;
                    end
                end
                if (lfb_rc_fill_done)
                    lfb_slot_dw_valid[np_fill_slot] <= 8'hFF;
            end

            unique case (np_st)
                NP_IDLE: begin
                    if (lfb_rc_hit) begin
                        hit_wc_match_r <= wc_valid && (cpu_pci_mem_addr[31:3] == wc_addr);
                        np_st          <= NP_HIT_DONE;
                    end else if (any_np_req && !wc_valid && pw_drained) begin
                        // Launch non-posted op only after WC buffer and posted FIFO have drained
                        np_lfb_fill_hold <= 1'b0;
                        np_fill_inv_r    <= 1'b0;
                        if (cpu_pci_cfg_req) begin
                            np_op_hold    <= OP_CFG;
                            np_we_hold    <= cpu_pci_cfg_we;
                            np_addr_hold  <= {16'd0, cpu_pci_cfg_dev, cpu_pci_cfg_func, cpu_pci_cfg_reg};
                            np_be_hold    <= {4'h0, cpu_pci_cfg_be};
                            np_wdata_hold <= {32'd0, cpu_pci_cfg_wdata};
                        end else if (cpu_pci_io_req) begin
                            np_op_hold    <= OP_IO;
                            np_we_hold    <= cpu_pci_io_we;
                            np_addr_hold  <= cpu_pci_io_addr;
                            np_be_hold    <= {4'h0, cpu_pci_io_be};
                            np_wdata_hold <= {32'd0, cpu_pci_io_wdata};
                        end else if (cpu_pci_iack_req) begin
                            np_op_hold    <= OP_IACK;
                            np_we_hold    <= 1'b0;
                            np_addr_hold  <= 32'd0;
                            np_be_hold    <= 8'h00;
                            np_wdata_hold <= 64'd0;
                        end else begin
                            np_op_hold       <= OP_MEM;
                            np_we_hold       <= cpu_pci_mem_we;
                            np_addr_hold     <= cpu_pci_mem_addr;
                            np_be_hold       <= cpu_pci_mem_be;
                            np_wdata_hold    <= cpu_pci_mem_wdata;
                            np_lfb_fill_hold <= np_is_lfb_rd;
                            if (np_is_lfb_rd) begin
                                np_fill_slot <= lfb_alloc_slot;
                                if (!lfb_rc_inv_now)
                                    lfb_slot_dw_valid[lfb_alloc_slot] <= 8'h00;
                                if (lfb_alloc_use_rr)
                                    lfb_rc_rr <= lfb_rc_rr + 2'd1;
                            end
                        end
                        np_req_tog <= ~np_req_tog;
                        np_st      <= NP_WAIT;
                    end
                end

                NP_WAIT: begin
                    if (lfb_rc_inv_now)
                        np_fill_inv_r <= 1'b1;
                    if (np_ack_tog_sync == np_req_tog) begin
                        if (!np_lfb_fill_hold)
                            cpu_rdata_r <= np_single_rdata;
                        np_st <= NP_DONE;
                    end
                end

                NP_DONE,
                NP_HIT_DONE: begin
                    // 1-cycle response pulse; returning directly to NP_IDLE supports stepped 4-beat pci_mem reads
                    np_st <= NP_IDLE;
                end

                default: np_st <= NP_IDLE;
            endcase
        end
    end

    wire        use_lfb_rc_q = (np_st == NP_HIT_DONE) || np_lfb_fill_hold;
    wire [63:0] lfb_rc_out   = ((np_st == NP_HIT_DONE) && hit_wc_match_r)
                             ? merge_be64(lfb_rc_q, wc_wdata, wc_be)
                             : lfb_rc_q;

    assign cpu_pci_cfg_rdata  = cpu_rdata_r[31:0];
    assign cpu_pci_cfg_ack    = (np_st == NP_DONE) && (np_op_hold == OP_CFG);

    assign cpu_pci_io_rdata   = cpu_rdata_r[31:0];
    assign cpu_pci_io_ack     = (np_st == NP_DONE) && (np_op_hold == OP_IO);

    assign cpu_pci_mem_rdata  = use_lfb_rc_q ? lfb_rc_out : cpu_rdata_r;
    assign cpu_pci_mem_ack    = pw_ack_r || ((np_st == NP_DONE) && (np_op_hold == OP_MEM) && np_we_hold);
    assign cpu_pci_mem_rvalid = (np_st == NP_HIT_DONE) ||
                                ((np_st == NP_DONE) && (np_op_hold == OP_MEM) && !np_we_hold);

    assign cpu_pci_iack_vec   = cpu_rdata_r[7:0];
    assign cpu_pci_iack_ack   = (np_st == NP_DONE) && (np_op_hold == OP_IACK);

    // -----------------------------------------------------------------------
    // clk_sys Domain: Posted Write Consumer & Non-Posted Slave FSM
    // -----------------------------------------------------------------------
    sys_state_t                   sys_st;
    (* syn_encoding = "user" *) np_op_t sys_np_op;
    logic        sys_we_r;
    logic [31:0] sys_addr_r;
    logic  [7:0] sys_be_r;
    logic [63:0] sys_wdata_r;
    logic        sys_lfb_fill_r;
    logic  [1:0] sys_fill_slot;
    logic  [2:0] sys_lfb_beat_r;

    wire       pw_empty_sys    = (pw_rptr_gray == pw_wptr_gray_sync);
    wire [8:0] pw_rptr_bin_p1  = pw_rptr_bin + 9'd1;
    wire [8:0] pw_rptr_gray_p1 = bin2gray9(pw_rptr_bin_p1);
    wire       pw_more_after   = (pw_rptr_gray_p1 != pw_wptr_gray_sync);

    // Reset-free synchronous M10K read port (SYS_PW_RD enforces post-sync read ordering)
    wire [7:0] pw_rd_idx = (sys_st == SYS_PW_WAIT) ? pw_rptr_bin_p1[7:0] : pw_rptr_bin[7:0];

    logic [63:0] sys_np_rdata_mux;
    logic        sys_np_done;
    always_comb begin
        unique case (sys_np_op)
            OP_CFG:  begin sys_np_rdata_mux = {32'd0, sys_pci_cfg_rdata}; sys_np_done = sys_pci_cfg_ack; end
            OP_IO:   begin sys_np_rdata_mux = {32'd0, sys_pci_io_rdata};  sys_np_done = sys_pci_io_ack;  end
            OP_MEM:  begin sys_np_rdata_mux = sys_pci_mem_rdata;          sys_np_done = sys_we_r ? sys_pci_mem_ack : sys_pci_mem_rvalid; end
            default: begin sys_np_rdata_mux = {56'd0, sys_pci_iack_vec};  sys_np_done = sys_pci_iack_ack; end
        endcase
    end

    always_ff @(posedge clk_sys) begin
        pw_m10k_q <= pw_mem[pw_rd_idx];
        if ((sys_st == SYS_NP_WAIT) && sys_np_done) begin
            if (sys_lfb_fill_r)
                lfb_rc_mem[{sys_fill_slot, sys_lfb_beat_r}] <= sys_np_rdata_mux;
            else
                np_single_rdata <= sys_np_rdata_mux;
        end
    end

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            pw_wptr_gray_meta <= 9'd0;
            pw_wptr_gray_sync <= 9'd0;
            pw_rptr_bin       <= 9'd0;
            pw_rptr_gray      <= 9'd0;
            np_req_tog_meta   <= 1'b0;
            np_req_tog_sync   <= 1'b0;
            np_ack_tog        <= 1'b0;
            sys_st            <= SYS_IDLE;
            sys_np_op         <= OP_CFG;
            sys_pci_cfg_req   <= 1'b0;
            sys_pci_io_req    <= 1'b0;
            sys_pci_mem_req   <= 1'b0;
            sys_pci_iack_req  <= 1'b0;
            sys_we_r          <= 1'b0;
            sys_addr_r        <= 32'd0;
            sys_be_r          <= 8'h00;
            sys_wdata_r       <= 64'd0;
            sys_lfb_fill_r    <= 1'b0;
            sys_fill_slot     <= 2'd0;
            sys_lfb_beat_r    <= 3'd0;
        end else begin
            pw_wptr_gray_meta <= pw_wptr_gray;
            pw_wptr_gray_sync <= pw_wptr_gray_meta;

            np_req_tog_meta   <= np_req_tog;
            np_req_tog_sync   <= np_req_tog_meta;

            unique case (sys_st)
                SYS_IDLE: begin
                    if (!pw_empty_sys) begin
                        sys_st <= SYS_PW_RD;
                    end else if (np_req_tog_sync != np_ack_tog) begin
                        sys_np_op      <= np_op_hold;
                        sys_we_r       <= np_we_hold;
                        sys_lfb_fill_r <= np_lfb_fill_hold;
                        sys_fill_slot  <= np_fill_slot;
                        sys_lfb_beat_r <= 3'd0;
                        if (np_lfb_fill_hold) begin
                            sys_addr_r <= {np_addr_hold[31:6], 6'b00_0000};
                            sys_be_r   <= 8'hFF;
                        end else begin
                            sys_addr_r <= np_addr_hold;
                            sys_be_r   <= np_be_hold;
                        end
                        sys_wdata_r <= np_wdata_hold;
                        unique case (np_op_hold)
                            OP_CFG:  sys_pci_cfg_req  <= 1'b1;
                            OP_IO:   sys_pci_io_req   <= 1'b1;
                            OP_MEM:  sys_pci_mem_req  <= 1'b1;
                            OP_IACK: sys_pci_iack_req <= 1'b1;
                        endcase
                        sys_st <= SYS_NP_WAIT;
                    end
                end

                SYS_PW_RD: begin
                    sys_pci_mem_req <= 1'b1;
                    sys_we_r        <= 1'b1;
                    sys_addr_r      <= pw_m10k_q[103:72];
                    sys_be_r        <= pw_m10k_q[71:64];
                    sys_wdata_r     <= pw_m10k_q[63:0];
                    sys_st          <= SYS_PW_WAIT;
                end

                SYS_PW_WAIT: begin
                    if (sys_pci_mem_ack) begin
                        // Advance Gray read pointer only after slave acknowledges the write
                        pw_rptr_bin     <= pw_rptr_bin_p1;
                        pw_rptr_gray    <= pw_rptr_gray_p1;
                        sys_pci_mem_req <= 1'b0;
                        sys_we_r        <= 1'b0;
                        sys_st          <= pw_more_after ? SYS_PW_RD : SYS_IDLE;
                    end
                end

                SYS_NP_WAIT: begin
                    if (sys_np_done) begin
                        if (sys_lfb_fill_r && (sys_lfb_beat_r != 3'd7)) begin
                            sys_lfb_beat_r  <= sys_lfb_beat_r + 3'd1;
                            sys_addr_r[5:3] <= sys_lfb_beat_r + 3'd1;
                        end else begin
                            sys_pci_cfg_req  <= 1'b0;
                            sys_pci_io_req   <= 1'b0;
                            sys_pci_mem_req  <= 1'b0;
                            sys_pci_iack_req <= 1'b0;
                            sys_we_r         <= 1'b0;
                            sys_lfb_fill_r   <= 1'b0;
                            np_ack_tog       <= np_req_tog_sync;
                            sys_st           <= SYS_IDLE;
                        end
                    end
                end

                default: sys_st <= SYS_IDLE;
            endcase
        end
    end

    assign sys_pci_cfg_we    = sys_we_r;
    assign sys_pci_cfg_dev   = sys_addr_r[15:11];
    assign sys_pci_cfg_func  = sys_addr_r[10:8];
    assign sys_pci_cfg_reg   = sys_addr_r[7:0];
    assign sys_pci_cfg_be    = sys_be_r[3:0];
    assign sys_pci_cfg_wdata = sys_wdata_r[31:0];

    assign sys_pci_io_we     = sys_we_r;
    assign sys_pci_io_addr   = sys_addr_r;
    assign sys_pci_io_be     = sys_be_r[3:0];
    assign sys_pci_io_wdata  = sys_wdata_r[31:0];

    assign sys_pci_mem_we    = sys_we_r;
    assign sys_pci_mem_addr  = sys_addr_r;
    assign sys_pci_mem_be    = sys_be_r;
    assign sys_pci_mem_wdata = sys_wdata_r;

endmodule


// ---------------------------------------------------------------------------
// 3. PCI/ISA Bus-Master DMA Bridge
//    clk_sys (pci_fabric DMA master) -> clk_cpu (mpc105_eagle DMA slave)
// ---------------------------------------------------------------------------
module bebox_dma_to_cpu_cdc (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        clk_cpu,
    input  logic        rst_cpu,

    output logic        dma_cdc_idle,

    // Upstream from pci_fabric (clk_sys)
    input  logic        sys_dma_req,
    input  logic        sys_dma_we,
    input  logic [31:0] sys_dma_pci_addr,
    input  logic  [3:0] sys_dma_be,
    input  logic [31:0] sys_dma_wdata_be,
    output logic        sys_dma_ack,
    output logic        sys_dma_rvalid,
    output logic [31:0] sys_dma_rdata_be,

    // Downstream to mpc105_eagle (clk_cpu)
    output logic        cpu_dma_req,
    output logic        cpu_dma_we,
    output logic [31:0] cpu_dma_pci_addr,
    output logic  [3:0] cpu_dma_be,
    output logic [31:0] cpu_dma_wdata_be,
    input  logic        cpu_dma_ack,
    input  logic        cpu_dma_rvalid,
    input  logic [31:0] cpu_dma_rdata_be
);

    typedef enum logic [1:0] {
        DMA_SYS_IDLE = 2'd0,
        DMA_SYS_WAIT = 2'd1,
        DMA_SYS_DONE = 2'd2
    } dma_sys_st_t;

    typedef enum logic [0:0] {
        DMA_CPU_IDLE = 1'b0,
        DMA_CPU_WAIT = 1'b1
    } dma_cpu_st_t;

    dma_sys_st_t sys_st;
    logic        req_tog;
    logic        dma_we_hold;
    logic [31:0] dma_addr_hold;
    logic  [3:0] dma_be_hold;
    logic [31:0] dma_wdata_hold;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic        req_tog_meta;
    logic        req_tog_sync;

    dma_cpu_st_t cpu_st;
    logic        ack_tog;
    logic        dma_ack_hold;
    logic        dma_rvalid_hold;
    logic [31:0] dma_rdata_hold;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic        ack_tog_meta;
    logic        ack_tog_sync;

    assign dma_cdc_idle = (sys_st == DMA_SYS_IDLE) && !sys_dma_req;

    // clk_sys domain: launch DMA toggle & return 1-cycle ack / rvalid pulse
    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            ack_tog_meta     <= 1'b0;
            ack_tog_sync     <= 1'b0;
            sys_st           <= DMA_SYS_IDLE;
            req_tog          <= 1'b0;
            dma_we_hold      <= 1'b0;
            dma_addr_hold    <= 32'd0;
            dma_be_hold      <= 4'h0;
            dma_wdata_hold   <= 32'd0;
            sys_dma_ack      <= 1'b0;
            sys_dma_rvalid   <= 1'b0;
            sys_dma_rdata_be <= 32'd0;
        end else begin
            ack_tog_meta <= ack_tog;
            ack_tog_sync <= ack_tog_meta;

            unique case (sys_st)
                DMA_SYS_IDLE: begin
                    sys_dma_ack    <= 1'b0;
                    sys_dma_rvalid <= 1'b0;
                    if (sys_dma_req) begin
                        dma_we_hold    <= sys_dma_we;
                        dma_addr_hold  <= sys_dma_pci_addr;
                        dma_be_hold    <= sys_dma_be;
                        dma_wdata_hold <= sys_dma_wdata_be;
                        req_tog        <= ~req_tog;
                        sys_st         <= DMA_SYS_WAIT;
                    end
                end

                DMA_SYS_WAIT: begin
                    if (ack_tog_sync == req_tog) begin
                        sys_dma_ack      <= dma_ack_hold;
                        sys_dma_rvalid   <= dma_rvalid_hold;
                        sys_dma_rdata_be <= dma_rdata_hold;
                        sys_st           <= DMA_SYS_DONE;
                    end
                end

                DMA_SYS_DONE: begin
                    sys_dma_ack    <= 1'b0;
                    sys_dma_rvalid <= 1'b0;
                    sys_st         <= DMA_SYS_IDLE;
                end

                default: sys_st <= DMA_SYS_IDLE;
            endcase
        end
    end

    // Local synchronous reset FF isolates DMA bridge from shared rst_cpu fanout
    (* dont_merge *) logic rst_cpu_loc;
    always_ff @(posedge clk_cpu) begin
        rst_cpu_loc <= rst_cpu;
    end

    // clk_cpu domain: hold cpu_dma_req until cpu_dma_ack || cpu_dma_rvalid
    always_ff @(posedge clk_cpu) begin
        if (rst_cpu_loc) begin
            req_tog_meta     <= 1'b0;
            req_tog_sync     <= 1'b0;
            cpu_st           <= DMA_CPU_IDLE;
            ack_tog          <= 1'b0;
            dma_ack_hold     <= 1'b0;
            dma_rvalid_hold  <= 1'b0;
            dma_rdata_hold   <= 32'd0;
            cpu_dma_req      <= 1'b0;
            cpu_dma_we       <= 1'b0;
            cpu_dma_pci_addr <= 32'd0;
            cpu_dma_be       <= 4'h0;
            cpu_dma_wdata_be <= 32'd0;
        end else begin
            req_tog_meta <= req_tog;
            req_tog_sync <= req_tog_meta;

            unique case (cpu_st)
                DMA_CPU_IDLE: begin
                    if (req_tog_sync != ack_tog) begin
                        cpu_dma_req      <= 1'b1;
                        cpu_dma_we       <= dma_we_hold;
                        cpu_dma_pci_addr <= dma_addr_hold;
                        cpu_dma_be       <= dma_be_hold;
                        cpu_dma_wdata_be <= dma_wdata_hold;
                        cpu_st           <= DMA_CPU_WAIT;
                    end
                end

                DMA_CPU_WAIT: begin
                    if (cpu_dma_ack || cpu_dma_rvalid) begin
                        cpu_dma_req     <= 1'b0;
                        dma_ack_hold    <= cpu_dma_ack;
                        dma_rvalid_hold <= cpu_dma_rvalid;
                        dma_rdata_hold  <= cpu_dma_rdata_be;
                        ack_tog         <= req_tog_sync;
                        cpu_st          <= DMA_CPU_IDLE;
                    end
                end
            endcase
        end
    end

endmodule


// ---------------------------------------------------------------------------
// 4. CPU/System <-> DDR3 Arbiter Dual-Clock Command & Read-Return FIFOs
//    clk_cpu (33.33 .. 133.3 MHz) <-> clk_ddr (100 MHz)
// ---------------------------------------------------------------------------
module bebox_cluster_ddr_cdc #(
    parameter int RSP_LOG2     = 4,    // Return FIFO depth = 1 << RSP_LOG2 (16 or 128)
    parameter bit RSP_USE_M10K = 1'b1  // 0 = MLAB async read, 1 = M10K sync reset-free read
)(
    input  logic        clk_cpu,
    input  logic        rst_cpu,
    input  logic        clk_ddr,
    input  logic        rst_ddr,

    // High when command FIFO, DDR3 port, inflight reads, and return FIFO are all empty
    output logic        ddr_cdc_idle,

    // Upstream from CPU cluster or clk_sys arbiter (clk_cpu)
    output logic        cpu_ddr_busy,
    input  logic        cpu_ddr_rd,
    input  logic        cpu_ddr_we,
    input  logic  [7:0] cpu_ddr_burstcnt,
    input  logic [28:0] cpu_ddr_addr,
    input  logic  [7:0] cpu_ddr_be,
    input  logic [63:0] cpu_ddr_wdata,
    output logic        cpu_ddr_rvalid,
    output logic [63:0] cpu_ddr_rdata,

    // Downstream to ddr_arbiter (clk_ddr)
    input  logic        ddr_busy,
    output logic        ddr_rd,
    output logic        ddr_we,
    output logic  [7:0] ddr_burstcnt,
    output logic [28:0] ddr_addr,
    output logic  [7:0] ddr_be,
    output logic [63:0] ddr_wdata,
    input  logic        ddr_rvalid,
    input  logic [63:0] ddr_rdata
);

    localparam int RSP_DEPTH = (1 << RSP_LOG2);
    localparam int RSP_PTR_W = RSP_LOG2 + 1;
    localparam int ROOM_W    = (RSP_PTR_W > 7) ? RSP_PTR_W : 7;

    // Burst counts are 1..64 (encoded in [6:0])
    wire _unused_burst_hi = cpu_ddr_burstcnt[7];

    function automatic logic [4:0] bin2gray5(input logic [4:0] b);
        return (b >> 1) ^ b;
    endfunction

    function automatic logic [4:0] gray2bin5(input logic [4:0] g);
        logic [4:0] b;
        b[4] = g[4];
        b[3] = b[4] ^ g[3];
        b[2] = b[3] ^ g[2];
        b[1] = b[2] ^ g[1];
        b[0] = b[1] ^ g[0];
        return b;
    endfunction

    function automatic logic [5:0] bin2gray6(input logic [5:0] b);
        return (b >> 1) ^ b;
    endfunction

    function automatic logic [RSP_PTR_W-1:0] bin2gray_rsp(input logic [RSP_PTR_W-1:0] b);
        return (b >> 1) ^ b;
    endfunction

    function automatic logic [RSP_PTR_W-1:0] gray2bin_rsp(input logic [RSP_PTR_W-1:0] g);
        logic [RSP_PTR_W-1:0] b;
        b[RSP_PTR_W-1] = g[RSP_PTR_W-1];
        for (int i = RSP_PTR_W - 2; i >= 0; i--)
            b[i] = b[i+1] ^ g[i];
        return b;
    endfunction

    // -----------------------------------------------------------------------
    // 16 x 109b Command FIFO (reset-free dual-clock M10K):
    // {we, burstcnt[6:0], addr[28:0], be[7:0], wdata[63:0]}
    // -----------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [108:0] cmd_mem [0:15];
    logic [108:0] cmd_m10k_q;

    logic [4:0] cmd_wptr_bin, cmd_wptr_gray;
    logic       cmd_full;

    logic [4:0] cmd_rptr_bin, cmd_rptr_gray;
    logic [4:0] cmd_mem_rptr_bin;
    logic       cmd_pf_valid_r;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [4:0] cmd_wptr_gray_meta;
    logic [4:0] cmd_wptr_gray_sync;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [4:0] cmd_rptr_gray_meta;
    logic [4:0] cmd_rptr_gray_sync;

    // -----------------------------------------------------------------------
    // Read-Data Return FIFO Pointers (RSP_DEPTH x 64b)
    // -----------------------------------------------------------------------
    logic [RSP_PTR_W-1:0] rsp_wptr_bin, rsp_wptr_gray;
    logic [RSP_PTR_W-1:0] rsp_rptr_bin, rsp_rptr_gray;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [RSP_PTR_W-1:0] rsp_wptr_gray_meta;
    logic [RSP_PTR_W-1:0] rsp_wptr_gray_sync;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [RSP_PTR_W-1:0] rsp_rptr_gray_meta;
    logic [RSP_PTR_W-1:0] rsp_rptr_gray_sync;

    // Exact write-acceptance & read-beat completion trackers for glitch-free ddr_cdc_idle
    logic  [5:0] cpu_wr_issued_bin, cpu_wr_issued_gray;
    logic  [5:0] wr_done_bin, wr_done_gray;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic  [5:0] wr_done_gray_meta;
    logic  [5:0] wr_done_gray_sync;

    logic [11:0] cpu_rd_beats_issued;
    logic [11:0] cpu_rd_beats_ret;

    // Local synchronous reset FF isolates DDR bridge from shared rst_cpu fanout
    (* dont_merge *) logic rst_cpu_loc;
    always_ff @(posedge clk_cpu) begin
        rst_cpu_loc <= rst_cpu;
    end

    // -----------------------------------------------------------------------
    // clk_cpu Domain: Command Enqueue & Read Return Pop
    // -----------------------------------------------------------------------
    assign cpu_ddr_busy = cmd_full || rst_cpu_loc;

    wire       cmd_push      = (cpu_ddr_rd || cpu_ddr_we) && !cmd_full && !rst_cpu_loc;
    wire       cmd_push_we   = cmd_push && cpu_ddr_we;
    wire       cmd_push_rd   = cmd_push && !cpu_ddr_we;
    wire [6:0] push_burst    = (cpu_ddr_burstcnt[6:0] == 7'd0) ? 7'd1 : cpu_ddr_burstcnt[6:0];

    wire [4:0] cmd_wptr_bin_next  = cmd_wptr_bin + {4'd0, cmd_push};
    wire [4:0] cmd_wptr_gray_next = bin2gray5(cmd_wptr_bin_next);
    wire       cmd_full_next      = (cmd_wptr_gray_next == {~cmd_rptr_gray_sync[4:3], cmd_rptr_gray_sync[2:0]});

    wire                 rsp_empty_cpu      = (rsp_rptr_gray == rsp_wptr_gray_sync);
    wire                 rsp_pop            = !rsp_empty_cpu;
    wire [RSP_PTR_W-1:0] rsp_rptr_bin_next  = rsp_rptr_bin + {{(RSP_PTR_W-1){1'b0}}, rsp_pop};
    wire [RSP_PTR_W-1:0] rsp_rptr_gray_next = bin2gray_rsp(rsp_rptr_bin_next);

    wire [5:0] cpu_wr_issued_next = cpu_wr_issued_bin + {5'd0, cmd_push_we};

    // Reset-free command M10K write port
    always_ff @(posedge clk_cpu) begin
        if (cmd_push)
            cmd_mem[cmd_wptr_bin[3:0]] <= {cpu_ddr_we, push_burst, cpu_ddr_addr, cpu_ddr_be, cpu_ddr_wdata};
    end

    always_ff @(posedge clk_cpu) begin
        if (rst_cpu_loc) begin
            cmd_wptr_bin        <= 5'd0;
            cmd_wptr_gray       <= 5'd0;
            cmd_full            <= 1'b0;
            cmd_rptr_gray_meta  <= 5'd0;
            cmd_rptr_gray_sync  <= 5'd0;
            rsp_wptr_gray_meta  <= '0;
            rsp_wptr_gray_sync  <= '0;
            rsp_rptr_bin        <= '0;
            rsp_rptr_gray       <= '0;
            cpu_ddr_rvalid      <= 1'b0;
            cpu_wr_issued_bin   <= 6'd0;
            cpu_wr_issued_gray  <= 6'd0;
            wr_done_gray_meta   <= 6'd0;
            wr_done_gray_sync   <= 6'd0;
            cpu_rd_beats_issued <= 12'd0;
            cpu_rd_beats_ret    <= 12'd0;
        end else begin
            cmd_rptr_gray_meta  <= cmd_rptr_gray;
            cmd_rptr_gray_sync  <= cmd_rptr_gray_meta;

            rsp_wptr_gray_meta  <= rsp_wptr_gray;
            rsp_wptr_gray_sync  <= rsp_wptr_gray_meta;

            wr_done_gray_meta   <= wr_done_gray;
            wr_done_gray_sync   <= wr_done_gray_meta;

            cmd_wptr_bin        <= cmd_wptr_bin_next;
            cmd_wptr_gray       <= cmd_wptr_gray_next;
            cmd_full            <= cmd_full_next;

            cpu_wr_issued_bin   <= cpu_wr_issued_next;
            cpu_wr_issued_gray  <= bin2gray6(cpu_wr_issued_next);

            if (cmd_push_rd)
                cpu_rd_beats_issued <= cpu_rd_beats_issued + {5'd0, push_burst};

            rsp_rptr_bin   <= rsp_rptr_bin_next;
            rsp_rptr_gray  <= rsp_rptr_gray_next;
            cpu_ddr_rvalid <= rsp_pop;
            if (rsp_pop)
                cpu_rd_beats_ret <= cpu_rd_beats_ret + 12'd1;
        end
    end

    assign ddr_cdc_idle = !cmd_push && !cpu_ddr_rvalid &&
                          (cpu_wr_issued_gray == wr_done_gray_sync) &&
                          (cpu_rd_beats_issued == cpu_rd_beats_ret);

    // -----------------------------------------------------------------------
    // clk_ddr Domain: Ordered Command Issue & Read Return Enqueue
    // -----------------------------------------------------------------------
    (* dont_merge *) logic rst_ddr_loc;
    always_ff @(posedge clk_ddr) begin
        rst_ddr_loc <= rst_ddr;
    end

    logic                 ddr_rd_r;
    logic                 ddr_we_r;
    logic           [6:0] ddr_burstcnt_r;
    logic          [28:0] ddr_addr_r;
    logic           [7:0] ddr_be_r;
    logic          [63:0] ddr_wdata_r;
    logic [RSP_PTR_W-1:0] ddr_rd_inflight;
    logic           [4:0] cmd_wptr_bin_sync_r;
    logic [RSP_PTR_W-1:0] prev_rsp_rptr_ddr_bin;
    logic    [ROOM_W-1:0] rsp_room_rem_r;

    wire         out_valid         = ddr_rd_r || ddr_we_r;
    wire         wr_accepted       = ddr_we_r && !ddr_busy;
    wire         cmd_has_unread    = (cmd_mem_rptr_bin != cmd_wptr_bin_sync_r);

    wire [108:0] cmd_head          = cmd_m10k_q;
    wire         cmd_head_we       = cmd_head[108];
    wire   [6:0] cmd_head_burst    = cmd_head[107:101];

    wire [RSP_PTR_W-1:0] rsp_rptr_ddr_bin  = gray2bin_rsp(rsp_rptr_gray_sync);
    wire [RSP_PTR_W-1:0] rsp_consumed_now  = rsp_rptr_ddr_bin - prev_rsp_rptr_ddr_bin;
    wire                 rsp_has_room      = (ROOM_W'(cmd_head_burst) <= rsp_room_rem_r);

    // Issue reads only when return FIFO has guaranteed room for all pending + new beats
    wire                 cmd_pop           = (!out_valid || !ddr_busy) && cmd_pf_valid_r &&
                                             (cmd_head_we || rsp_has_room);
    wire                 cmd_pop_rd        = cmd_pop && !cmd_head_we;
    wire                 cmd_pf_adv        = cmd_has_unread && (!cmd_pf_valid_r || cmd_pop);
    wire           [3:0] cmd_m10k_raddr    = cmd_pop ? cmd_mem_rptr_bin[3:0] : cmd_rptr_bin[3:0];
    wire                 rsp_push          = ddr_rvalid && (ddr_rd_inflight != '0);

    // Reset-free synchronous M10K read port for 1-entry command prefetch
    always_ff @(posedge clk_ddr) begin
        cmd_m10k_q <= cmd_mem[cmd_m10k_raddr];
    end

    wire           [4:0] cmd_rptr_bin_next  = cmd_rptr_bin + {4'd0, cmd_pop};
    wire           [4:0] cmd_rptr_gray_next = bin2gray5(cmd_rptr_bin_next);

    wire [RSP_PTR_W-1:0] rsp_wptr_bin_next  = rsp_wptr_bin + {{(RSP_PTR_W-1){1'b0}}, rsp_push};
    wire [RSP_PTR_W-1:0] rsp_wptr_gray_next = bin2gray_rsp(rsp_wptr_bin_next);

    wire           [5:0] wr_done_bin_next   = wr_done_bin + {5'd0, wr_accepted};

    // Return FIFO RAM: MLAB async read (default 16-deep) or M10K reset-free sync read (128-deep)
    generate
        if (RSP_USE_M10K) begin : g_rsp_m10k
            (* ramstyle = "M10K" *) logic [63:0] rsp_mem [0:RSP_DEPTH-1];
            logic [63:0] rsp_m10k_q;

            always_ff @(posedge clk_ddr) begin
                if (rsp_push)
                    rsp_mem[rsp_wptr_bin[RSP_LOG2-1:0]] <= ddr_rdata;
            end

            // Reset-free synchronous M10K read aligns 1:1 with registered cpu_ddr_rvalid <= rsp_pop
            always_ff @(posedge clk_cpu) begin
                rsp_m10k_q <= rsp_mem[rsp_rptr_bin[RSP_LOG2-1:0]];
            end

            assign cpu_ddr_rdata = rsp_m10k_q;
        end else begin : g_rsp_mlab
            (* ramstyle = "MLAB, no_rw_check" *) logic [63:0] rsp_mem [0:RSP_DEPTH-1];
            logic [63:0] rsp_mlab_q;

            always_ff @(posedge clk_ddr) begin
                if (rsp_push)
                    rsp_mem[rsp_wptr_bin[RSP_LOG2-1:0]] <= ddr_rdata;
            end

            always_ff @(posedge clk_cpu) begin
                if (rst_cpu_loc)
                    rsp_mlab_q <= 64'd0;
                else if (rsp_pop)
                    rsp_mlab_q <= rsp_mem[rsp_rptr_bin[RSP_LOG2-1:0]];
            end

            assign cpu_ddr_rdata = rsp_mlab_q;
        end
    endgenerate

    always_ff @(posedge clk_ddr) begin
        if (rst_ddr_loc) begin
            cmd_wptr_gray_meta    <= 5'd0;
            cmd_wptr_gray_sync    <= 5'd0;
            cmd_rptr_bin          <= 5'd0;
            cmd_rptr_gray         <= 5'd0;
            cmd_mem_rptr_bin      <= 5'd0;
            cmd_pf_valid_r        <= 1'b0;
            rsp_rptr_gray_meta    <= '0;
            rsp_rptr_gray_sync    <= '0;
            rsp_wptr_bin          <= '0;
            rsp_wptr_gray         <= '0;
            ddr_rd_r              <= 1'b0;
            ddr_we_r              <= 1'b0;
            ddr_burstcnt_r        <= 7'd1;
            ddr_addr_r            <= 29'd0;
            ddr_be_r              <= 8'hFF;
            ddr_wdata_r           <= 64'd0;
            ddr_rd_inflight       <= '0;
            cmd_wptr_bin_sync_r   <= 5'd0;
            prev_rsp_rptr_ddr_bin <= '0;
            rsp_room_rem_r        <= ROOM_W'(RSP_DEPTH);
            wr_done_bin           <= 6'd0;
            wr_done_gray          <= 6'd0;
        end else begin
            cmd_wptr_gray_meta    <= cmd_wptr_gray;
            cmd_wptr_gray_sync    <= cmd_wptr_gray_meta;
            cmd_wptr_bin_sync_r   <= gray2bin5(cmd_wptr_gray_sync);

            rsp_rptr_gray_meta    <= rsp_rptr_gray;
            rsp_rptr_gray_sync    <= rsp_rptr_gray_meta;
            prev_rsp_rptr_ddr_bin <= rsp_rptr_ddr_bin;

            cmd_rptr_bin       <= cmd_rptr_bin_next;
            cmd_rptr_gray      <= cmd_rptr_gray_next;

            if (cmd_pf_adv) begin
                cmd_mem_rptr_bin <= cmd_mem_rptr_bin + 5'd1;
                cmd_pf_valid_r   <= 1'b1;
            end else if (cmd_pop) begin
                cmd_pf_valid_r   <= 1'b0;
            end

            rsp_wptr_bin       <= rsp_wptr_bin_next;
            rsp_wptr_gray      <= rsp_wptr_gray_next;

            wr_done_bin        <= wr_done_bin_next;
            wr_done_gray       <= bin2gray6(wr_done_bin_next);

            ddr_rd_inflight    <= ddr_rd_inflight
                                + (cmd_pop_rd ? RSP_PTR_W'(cmd_head_burst) : RSP_PTR_W'(0))
                                - (rsp_push   ? RSP_PTR_W'(1)              : RSP_PTR_W'(0));
            rsp_room_rem_r     <= rsp_room_rem_r
                                + ROOM_W'(rsp_consumed_now)
                                - (cmd_pop_rd ? ROOM_W'(cmd_head_burst)    : ROOM_W'(0));

            if (cmd_pop) begin
                ddr_we_r       <= cmd_head_we;
                ddr_rd_r       <= !cmd_head_we;
                ddr_burstcnt_r <= cmd_head_burst;
                ddr_addr_r     <= cmd_head[100:72];
                ddr_be_r       <= cmd_head[71:64];
                ddr_wdata_r    <= cmd_head[63:0];
            end else if (!ddr_busy) begin
                ddr_rd_r <= 1'b0;
                ddr_we_r <= 1'b0;
            end
        end
    end

    assign ddr_rd       = ddr_rd_r;
    assign ddr_we       = ddr_we_r;
    assign ddr_burstcnt = {1'b0, ddr_burstcnt_r};
    assign ddr_addr     = ddr_addr_r;
    assign ddr_be       = ddr_be_r;
    assign ddr_wdata    = ddr_wdata_r;

endmodule

/* verilator lint_on DECLFILENAME */
