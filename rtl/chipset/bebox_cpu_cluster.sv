// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  bebox_cpu_cluster.sv -- Dual PowerPC 603/603e SMP + Shared IEEE-754 FPU +
//                          MPC105 Eagle + 128 KB Coherent L2 + Flash + Glue
//
//  References:
//    - BeBox Hardware Reference (Be, Inc., 1996)
//    - MPC603e & EC603e RISC Microprocessor User's Manual (Motorola MPC603EUM/AD)
//    - MPC105 PCI Bridge/Memory Controller User's Manual (Motorola MPC105UM/AD)
//============================================================================

module bebox_cpu_cluster #(
    parameter int CACHE_WAYS = 4,    // 4 = 16KB/16KB L1 per CPU
    parameter int L2_LOG2    = 12,   // 12 = 128 KB Coherent M10K L2
    parameter bit SHARED_FPU = 1'b1  // 1 = shared pipelined FPU (~2.8k ALMs saved)
)(
    input  logic        clk,
    input  logic        rst,

    // Configuration & Timebase
    input  logic        cfg_is_603e,
    input  logic  [2:0] cfg_mem_sel,
    input  logic        tb_tick,

    // Boot Nub On-Chip M10K Loader (16 KB @ 0xFFF0_0000)
    input  logic        bootnub_wr,
    input  logic [13:0] bootnub_addr,
    input  logic  [7:0] bootnub_din,

    // Interrupt Sources & Blinkenlights
    input  logic [31:0] irq_sources,
    input  logic        isa_blink_we,
    input  logic  [7:0] isa_blink_wdata,
    output logic  [7:0] blinkenlights,

    // PCI / ISA Bus-Master DMA Slave Port (PCI 0x8000_0000..0xBFFF_FFFF -> Coherent RAM)
    input  logic        dma_req,
    input  logic        dma_we,
    input  logic [31:0] dma_pci_addr,
    input  logic  [3:0] dma_be,
    input  logic [31:0] dma_wdata_be,
    output logic        dma_ack,
    output logic        dma_rvalid,
    output logic [31:0] dma_rdata_be,

    // Downstream PCI Bus 0 Master Interface
    output logic        pci_cfg_req,
    output logic        pci_cfg_we,
    output logic  [4:0] pci_cfg_dev,
    output logic  [2:0] pci_cfg_func,
    output logic  [7:0] pci_cfg_reg,
    output logic  [3:0] pci_cfg_be,
    output logic [31:0] pci_cfg_wdata,
    input  logic [31:0] pci_cfg_rdata,
    input  logic        pci_cfg_ack,

    output logic        pci_io_req,
    output logic        pci_io_we,
    output logic [31:0] pci_io_addr,
    output logic  [3:0] pci_io_be,
    output logic [31:0] pci_io_wdata,
    input  logic [31:0] pci_io_rdata,
    input  logic        pci_io_ack,

    output logic        pci_mem_req,
    output logic        pci_mem_we,
    output logic [31:0] pci_mem_addr,
    output logic  [7:0] pci_mem_be,
    output logic [63:0] pci_mem_wdata,
    input  logic [63:0] pci_mem_rdata,
    input  logic        pci_mem_ack,
    input  logic        pci_mem_rvalid,

    output logic        pci_iack_req,
    input  logic  [7:0] pci_iack_vec,
    input  logic        pci_iack_ack,

    // Backing 64-bit DDR3 Port (Main DRAM + 2 MB Flash ROM arbitrated)
    input  logic        ddram_busy,
    output logic        ddram_rd,
    output logic        ddram_we,
    output logic  [7:0] ddram_burstcnt,
    output logic [28:0] ddram_addr,
    output logic  [7:0] ddram_be,
    output logic [63:0] ddram_wdata,
    input  logic        ddram_rvalid,
    input  logic [63:0] ddram_rdata,

    // Debug / Trace outputs for both CPUs
    output logic [31:0] dbg_c0_pc,
    output logic [31:0] dbg_c0_msr,
    output logic        dbg_c0_retire,
    output logic [31:0] dbg_c0_insn,
    output logic [31:0] dbg_c1_pc,
    output logic [31:0] dbg_c1_msr,
    output logic        dbg_c1_retire,
    output logic [31:0] dbg_c1_insn,
    output logic        dbg_cpu1_reset,

    // Live PLL speed preset, quiesce handshake & PCI posted-write sync barrier
    input  logic  [2:0] cfg_speed_sel,
    input  logic        pause_req_async,
    output logic        pause_ack,
    output logic        pci_sync_drain_req,
    input  logic        pci_posted_empty,

    // Warm-reset L2 dirty write-back flush handshake (async from clk_sys -> clk_cpu)
    input  logic        l2_flush_req_async,
    input  logic        l2_flush_clr_magic_async,
    output logic        l2_flush_done
);

    // Inter-CPU Coherency & Control Wires
    logic        c0_ext_irq, c1_ext_irq;
    logic        c0_smi_irq, c1_smi_irq;
    logic        c1_hard_reset, c1_soft_reset;
    assign dbg_cpu1_reset = c1_hard_reset;

    logic        c0_snoop_inv,  c1_snoop_inv;
    logic [31:0] c0_snoop_paddr,c1_snoop_paddr;
    logic        c0_snoop_icbi, c1_snoop_icbi;

    logic        c0_bcast_icbi, c1_bcast_icbi;
    logic [31:0] c0_icbi_paddr, c1_icbi_paddr;
    logic        c0_bcast_tlbie,c1_bcast_tlbie;
    logic  [4:0] c0_tlbie_set,  c1_tlbie_set;

    logic        c0_pause_ack, c1_pause_ack;
    logic        c0_sync_barrier_req, c1_sync_barrier_req;
    assign pci_sync_drain_req = c0_sync_barrier_req | c1_sync_barrier_req;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic pause_req_meta;
    logic pause_req_sync;
    (* preserve, dont_merge *) logic pause_req_c0_r, pause_req_c1_r;
    always_ff @(posedge clk) begin
        if (rst) begin
            pause_req_meta <= 1'b0;
            pause_req_sync <= 1'b0;
            pause_req_c0_r <= 1'b0;
            pause_req_c1_r <= 1'b0;
        end else begin
            pause_req_meta <= pause_req_async;
            pause_req_sync <= pause_req_meta;
            pause_req_c0_r <= pause_req_sync;
            pause_req_c1_r <= pause_req_sync;
        end
    end

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic l2_flush_req_meta, l2_flush_clr_meta;
    logic l2_flush_req_sync, l2_flush_clr_sync;
    logic l2_flush_req_prev;
    logic l2_flush_req_lat,  l2_flush_clr_lat;
    always_ff @(posedge clk) begin
        if (rst) begin
            l2_flush_req_meta <= 1'b0;
            l2_flush_req_sync <= 1'b0;
            l2_flush_clr_meta <= 1'b0;
            l2_flush_clr_sync <= 1'b0;
            l2_flush_req_prev <= 1'b1;
            l2_flush_req_lat  <= 1'b0;
            l2_flush_clr_lat  <= 1'b0;
        end else begin
            l2_flush_req_meta <= l2_flush_req_async;
            l2_flush_req_sync <= l2_flush_req_meta;
            l2_flush_clr_meta <= l2_flush_clr_magic_async;
            l2_flush_clr_sync <= l2_flush_clr_meta;
            l2_flush_req_prev <= l2_flush_req_sync;

            if (!l2_flush_req_sync) begin
                l2_flush_req_lat <= 1'b0;
                l2_flush_clr_lat <= 1'b0;
            end else if (!l2_flush_req_prev) begin
                l2_flush_req_lat <= 1'b1;
                l2_flush_clr_lat <= l2_flush_clr_sync;
            end
        end
    end

    // Per-CPU dedicated snoop staging FFs (paired with B_IDLE launch in mpc105_eagle for 0-cycle net delta)
    (* dont_merge *) logic        c0_snoop_inv_r, c1_snoop_inv_r;
    (* dont_merge *) logic [31:0] c0_snoop_pa_r,  c1_snoop_pa_r;
    (* dont_merge, maxfan = 8 *) logic c0_snoop_tlbie_r, c1_snoop_tlbie_r;
    (* preserve, dont_merge *)   logic c0_snoop_tlbie_ack_r, c1_snoop_tlbie_ack_r;
    (* dont_merge *) logic  [4:0] c0_snoop_tlbie_set_r, c1_snoop_tlbie_set_r;

    always_ff @(posedge clk) begin
        c0_snoop_inv_r       <= !rst && c0_snoop_inv;
        c1_snoop_inv_r       <= !rst && c1_snoop_inv;
        c0_snoop_pa_r        <= c0_snoop_paddr;
        c1_snoop_pa_r        <= c1_snoop_paddr;
        c0_snoop_tlbie_r     <= !rst && c1_bcast_tlbie;
        c0_snoop_tlbie_ack_r <= !rst && c1_bcast_tlbie;
        c0_snoop_tlbie_set_r <= c1_tlbie_set;
        c1_snoop_tlbie_r     <= !rst && c0_bcast_tlbie;
        c1_snoop_tlbie_ack_r <= !rst && c0_bcast_tlbie;
        c1_snoop_tlbie_set_r <= c0_tlbie_set;
    end

    // Serialize rare same-cycle peer icbi + DMA RAM write snoop_icbi collisions
    logic        c0_pend_icbi, c1_pend_icbi;
    logic [31:0] c0_pend_icbi_pa, c1_pend_icbi_pa;
    logic        c0_snoop_icbi_r, c1_snoop_icbi_r;
    logic [31:0] c0_snoop_icbi_pa_r, c1_snoop_icbi_pa_r;
    wire         c0_icbi_in_v  = c1_bcast_icbi | c0_snoop_icbi | c0_pend_icbi;
    wire  [31:0] c0_icbi_in_pa = c1_bcast_icbi ? c1_icbi_paddr :
                                 (c0_snoop_icbi ? c0_snoop_paddr : c0_pend_icbi_pa);
    wire         c1_icbi_in_v  = c0_bcast_icbi | c1_snoop_icbi | c1_pend_icbi;
    wire  [31:0] c1_icbi_in_pa = c0_bcast_icbi ? c0_icbi_paddr :
                                 (c1_snoop_icbi ? c1_snoop_paddr : c1_pend_icbi_pa);

    always_ff @(posedge clk) begin
        if (rst) begin
            c0_pend_icbi       <= 1'b0;
            c0_pend_icbi_pa    <= 32'd0;
            c1_pend_icbi       <= 1'b0;
            c1_pend_icbi_pa    <= 32'd0;
            c0_snoop_icbi_r    <= 1'b0;
            c0_snoop_icbi_pa_r <= 32'd0;
            c1_snoop_icbi_r    <= 1'b0;
            c1_snoop_icbi_pa_r <= 32'd0;
        end else begin
            c0_snoop_icbi_r    <= c0_icbi_in_v;
            c0_snoop_icbi_pa_r <= c0_icbi_in_pa;
            c1_snoop_icbi_r    <= c1_icbi_in_v;
            c1_snoop_icbi_pa_r <= c1_icbi_in_pa;

            if (c1_bcast_icbi && c0_snoop_icbi) begin
                c0_pend_icbi    <= 1'b1;
                c0_pend_icbi_pa <= c0_snoop_paddr;
            end else if (!c1_bcast_icbi && !c0_snoop_icbi) begin
                c0_pend_icbi    <= 1'b0;
            end
            if (c0_bcast_icbi && c1_snoop_icbi) begin
                c1_pend_icbi    <= 1'b1;
                c1_pend_icbi_pa <= c1_snoop_paddr;
            end else if (!c0_bcast_icbi && !c1_snoop_icbi) begin
                c1_pend_icbi    <= 1'b0;
            end
        end
    end

    // 60x Bus Wires
    logic        c0_req, c0_we, c0_dcbz, c0_burst4, c0_ack, c0_rvalid;
    logic [31:0] c0_paddr;
    logic  [7:0] c0_be;
    logic [63:0] c0_wdata, c0_rdata;

    logic        c1_req, c1_we, c1_dcbz, c1_burst4, c1_ack, c1_rvalid;
    logic [31:0] c1_paddr;
    logic  [7:0] c1_be;
    logic [63:0] c1_wdata, c1_rdata;

    // Shared True Dual-Port M10K Decode & Rotator Mask ROMs (-8 M10Ks across Dual 603e)
    function automatic logic [39:0] build_shared_op31_uop_entry(input logic [9:0] x10);
        logic [8:0] x9;
        logic       oe_b;
        logic [3:0] lut4;
        logic [2:0] nrot_sel;
        logic [1:0] ca_mode;
        logic       add_a_inv, add_use_rb, is_srawi;
        logic [1:0] add_bmode, add_cin_mode;
        logic [2:0] rot_op;
        logic       alu_gpr_we, alu_wa_is_ra;
        logic       is_md, is_mtcrf, cmp_1c, rc_1c_cand;
        logic [3:0] lsu_sz;
        logic       is_sgn, is_brev, is_lwx, is_stx, is_dcbz, is_dcbi, is_dcbf, is_dcbst, is_icbi, is_hint;
        logic       op19_alu, op31_alu;

        x9           = x10[8:0];
        oe_b         = x10[9];
        lut4         = 4'b0000;
        nrot_sel     = 3'd0;
        ca_mode      = 2'd0;
        add_a_inv    = 1'b0;
        add_use_rb   = 1'b1;
        add_bmode    = 2'd0;
        add_cin_mode = 2'd0;
        is_srawi     = 1'b0;

        unique case (x9)
            9'd8:   begin ca_mode = 2'd2; add_a_inv = 1'b1; add_cin_mode = 2'd1; end
            9'd10:  begin ca_mode = 2'd2; end
            9'd40:  begin add_a_inv = 1'b1; add_cin_mode = 2'd1; end
            9'd104: begin add_a_inv = 1'b1; add_use_rb = 1'b0; add_bmode = 2'd2; add_cin_mode = 2'd1; end
            9'd136: begin ca_mode = 2'd2; add_a_inv = 1'b1; add_cin_mode = 2'd2; end
            9'd138: begin ca_mode = 2'd2; add_cin_mode = 2'd2; end
            9'd200: begin ca_mode = 2'd2; add_a_inv = 1'b1; add_use_rb = 1'b0; add_bmode = 2'd2; add_cin_mode = 2'd2; end
            9'd202: begin ca_mode = 2'd2; add_use_rb = 1'b0; add_bmode = 2'd2; add_cin_mode = 2'd2; end
            9'd232: begin ca_mode = 2'd2; add_a_inv = 1'b1; add_use_rb = 1'b0; add_bmode = 2'd3; add_cin_mode = 2'd2; end
            9'd234: begin ca_mode = 2'd2; add_use_rb = 1'b0; add_bmode = 2'd3; add_cin_mode = 2'd2; end
            9'd266: begin nrot_sel = 3'd0; end
            default: begin
                unique case (x10)
                    10'd19:  nrot_sel = 3'd4;
                    10'd28:  begin lut4 = 4'b1000; nrot_sel = 3'd1; end
                    10'd60:  begin lut4 = 4'b0100; nrot_sel = 3'd1; end
                    10'd124: begin lut4 = 4'b0001; nrot_sel = 3'd1; end
                    10'd284: begin lut4 = 4'b1001; nrot_sel = 3'd1; end
                    10'd316: begin lut4 = 4'b0110; nrot_sel = 3'd1; end
                    10'd412: begin lut4 = 4'b1101; nrot_sel = 3'd1; end
                    10'd444: begin lut4 = 4'b1110; nrot_sel = 3'd1; end
                    10'd476: begin lut4 = 4'b0111; nrot_sel = 3'd1; end
                    10'd512: ca_mode = 2'd1;
                    10'd792: ca_mode = 2'd3;
                    10'd824: begin ca_mode = 2'd3; is_srawi = 1'b1; end
                    10'd922: nrot_sel = 3'd2;
                    10'd954: nrot_sel = 3'd3;
                    default: ;
                endcase
            end
        endcase

        op31_alu = ((x9 == 9'd11 && !oe_b) || (x9 == 9'd75 && !oe_b) ||
                    x9 == 9'd235 || x9 == 9'd459 || x9 == 9'd491 ||
                    x9 == 9'd8   || x9 == 9'd10  || x9 == 9'd40  || x9 == 9'd104 ||
                    x9 == 9'd136 || x9 == 9'd138 || x9 == 9'd200 || x9 == 9'd202 ||
                    x9 == 9'd232 || x9 == 9'd234 || x9 == 9'd266) ||
                   (x10 == 10'd0   || x10 == 10'd4   || x10 == 10'd19  || x10 == 10'd24  ||
                    x10 == 10'd26  || x10 == 10'd28  || x10 == 10'd32  || x10 == 10'd60  ||
                    x10 == 10'd124 || x10 == 10'd144 || x10 == 10'd284 || x10 == 10'd316 ||
                    x10 == 10'd412 || x10 == 10'd444 || x10 == 10'd476 || x10 == 10'd512 ||
                    x10 == 10'd536 || x10 == 10'd792 || x10 == 10'd824 || x10 == 10'd922 ||
                    x10 == 10'd954);

        rot_op       = 3'd0;
        alu_gpr_we   = 1'b0;
        alu_wa_is_ra = 1'b0;
        if (op31_alu) begin
            if (x9 == 9'd11  || x9 == 9'd75  || x9 == 9'd235 || x9 == 9'd459 || x9 == 9'd491 ||
                x9 == 9'd8   || x9 == 9'd10  || x9 == 9'd40  || x9 == 9'd136 || x9 == 9'd138 ||
                x9 == 9'd266 || x9 == 9'd104 || x9 == 9'd200 || x9 == 9'd202 || x9 == 9'd232 ||
                x9 == 9'd234) begin
                alu_gpr_we = 1'b1;
            end else begin
                if      (x10 == 10'd24)  rot_op = 3'd4;
                else if (x10 == 10'd536) rot_op = 3'd5;
                else if (x10 == 10'd792) rot_op = 3'd6;
                else if (x10 == 10'd824) rot_op = 3'd7;
                unique case (x10)
                    10'd0, 10'd4, 10'd32, 10'd144, 10'd512: ;
                    10'd19: alu_gpr_we = 1'b1;
                    default: begin
                        alu_gpr_we   = 1'b1;
                        alu_wa_is_ra = 1'b1;
                    end
                endcase
            end
        end

        is_md      = (x9 == 9'd11 && !oe_b) || (x9 == 9'd75 && !oe_b) ||
                     (x9 == 9'd235) || (x9 == 9'd459) || (x9 == 9'd491) || (x10 == 10'd26);
        is_mtcrf   = (x10 == 10'd144) || (x10 == 10'd512);
        cmp_1c     = (x10 == 10'd0)   || (x10 == 10'd32);
        rc_1c_cand = !is_md && (x10 != 10'd0) && (x10 != 10'd4) && (x10 != 10'd19) &&
                     (x10 != 10'd32) && (x10 != 10'd144) && (x10 != 10'd150) && (x10 != 10'd512);

        lsu_sz = 4'd4;
        unique case (x10)
            10'd87, 10'd119, 10'd533, 10'd597,
            10'd215, 10'd247, 10'd661, 10'd725: lsu_sz = 4'd1;
            10'd279, 10'd311, 10'd343, 10'd375, 10'd790,
            10'd407, 10'd439, 10'd918:          lsu_sz = 4'd2;
            10'd599, 10'd631, 10'd727, 10'd759: lsu_sz = 4'd8;
            default:                            lsu_sz = 4'd4;
        endcase
        if (x10 == 10'd54 || x10 == 10'd86 || x10 == 10'd246 || x10 == 10'd278 ||
            x10 == 10'd470 || x10 == 10'd982 || x10 == 10'd1014)
            lsu_sz = 4'd4;

        is_sgn   = (x10 == 10'd343 || x10 == 10'd375);
        is_brev  = (x10 == 10'd534 || x10 == 10'd662 || x10 == 10'd790 || x10 == 10'd918);
        is_lwx   = (x10 == 10'd20);
        is_stx   = (x10 == 10'd150);
        is_dcbz  = (x10 == 10'd1014);
        is_dcbi  = (x10 == 10'd470);
        is_dcbf  = (x10 == 10'd86);
        is_dcbst = (x10 == 10'd54);
        is_icbi  = (x10 == 10'd982);
        is_hint  = (x10 == 10'd246 || x10 == 10'd278);
        op19_alu = (x10 == 10'd0   || x10 == 10'd33  || x10 == 10'd129 ||
                    x10 == 10'd193 || x10 == 10'd225 || x10 == 10'd257 ||
                    x10 == 10'd289 || x10 == 10'd417 || x10 == 10'd449);

        return {op19_alu, is_hint, is_icbi, is_dcbst, is_dcbf, is_dcbi, is_dcbz, is_stx, is_lwx, is_brev, is_sgn,
                lsu_sz, rc_1c_cand, cmp_1c, is_mtcrf, is_md, alu_wa_is_ra, alu_gpr_we, rot_op,
                is_srawi, add_cin_mode, add_bmode, add_use_rb, add_a_inv, ca_mode, nrot_sel, lut4};
    endfunction

    (* ramstyle = "M10K" *) logic [39:0] shared_op31_uop_rom [0:1023];
    (* ramstyle = "M10K" *) logic [31:0] shared_rot_mask_rom [0:1023];
    logic  [9:0] c0_op31_uop_addr, c1_op31_uop_addr;
    logic [39:0] c0_op31_uop_q,    c1_op31_uop_q;
    logic  [9:0] c0_rot_mask_addr, c1_rot_mask_addr;
    logic [31:0] c0_rot_mask_q,    c1_rot_mask_q;

    initial begin
        for (int i = 0; i < 1024; i++) begin
            shared_op31_uop_rom[i] = build_shared_op31_uop_entry(10'(i));
            shared_rot_mask_rom[i] = ppc603e_pkg::ppc_mask32(5'(i >> 5), 5'(i & 31));
        end
    end

    always_ff @(posedge clk) begin
        c0_op31_uop_q <= shared_op31_uop_rom[c0_op31_uop_addr];
        c1_op31_uop_q <= shared_op31_uop_rom[c1_op31_uop_addr];
    end

    always_ff @(posedge clk) begin
        c0_rot_mask_q <= shared_rot_mask_rom[c0_rot_mask_addr];
        c1_rot_mask_q <= shared_rot_mask_rom[c1_rot_mask_addr];
    end

    // Shared FPU Wires
    logic        f0_want, f0_start, f0_ack, f0_is_op, f0_busy, f0_valid, f0_fpr_we, f0_fpscr_we, f0_cr_we;
    logic [31:0] f0_insn, f0_fpscr_in, f0_cr_in, f0_fpscr_out, f0_cr_out;
    logic  [4:0] f0_fpr_wa;
    logic [63:0] f0_fra, f0_frb, f0_frc, f0_fpr_wdata;

    logic        f1_want, f1_start, f1_ack, f1_is_op, f1_busy, f1_valid, f1_fpr_we, f1_fpscr_we, f1_cr_we;
    logic [31:0] f1_insn, f1_fpscr_in, f1_cr_in, f1_fpscr_out, f1_cr_out;
    logic  [4:0] f1_fpr_wa;
    logic [63:0] f1_fra, f1_frb, f1_frc, f1_fpr_wdata;

    // -----------------------------------------------------------------------
    // CPU 0 & CPU 1
    // -----------------------------------------------------------------------
    ppc603e_core #(
        .CACHE_WAYS      (CACHE_WAYS),
        .INTERNAL_FPU    (!SHARED_FPU),
        .USE_SNOOP_PRE   (1'b1),
        .FAST_DCBZ       (1'b1),
        .EXT_DECODE_ROMS (1'b1)
    ) u_cpu0 (
        .clk               (clk),
        .rst               (rst),
        .hard_reset        (1'b0),
        .soft_reset_pulse  (1'b0),
        .cfg_is_603e       (cfg_is_603e),
        .tb_tick           (tb_tick),
        .ext_irq           (c0_ext_irq),
        .smi_irq           (c0_smi_irq),
        .snoop_inv_valid   (c0_snoop_inv_r),
        .snoop_inv_paddr   (c0_snoop_pa_r),
        .snoop_pre_valid   (c0_snoop_inv),
        .snoop_pre_set     (c0_snoop_paddr[11:5]),
        .snoop_icbi_valid  (c0_snoop_icbi_r),
        .snoop_icbi_paddr  (c0_snoop_icbi_pa_r),
        .snoop_tlbie_req   (c0_snoop_tlbie_r),
        .snoop_tlbie_set   (c0_snoop_tlbie_set_r),
        .bcast_icbi_req    (c0_bcast_icbi),
        .bcast_icbi_paddr  (c0_icbi_paddr),
        .bcast_tlbie_req   (c0_bcast_tlbie),
        .bcast_tlbie_set   (c0_tlbie_set),
        .bus_req           (c0_req),
        .bus_we            (c0_we),
        .bus_dcbz          (c0_dcbz),
        .bus_paddr         (c0_paddr),
        .bus_burst4        (c0_burst4),
        .bus_be            (c0_be),
        .bus_wdata         (c0_wdata),
        .bus_ack           (c0_ack),
        .bus_rvalid        (c0_rvalid),
        .bus_rdata         (c0_rdata),
        .ext_op31_uop_addr (c0_op31_uop_addr),
        .ext_op31_uop_q    (c0_op31_uop_q),
        .ext_rot_mask_addr (c0_rot_mask_addr),
        .ext_rot_mask_q    (c0_rot_mask_q),
        .ext_fpu_want      (f0_want),
        .ext_fpu_start     (f0_start),
        .ext_fpu_ack       (f0_ack),
        .ext_fpu_insn      (f0_insn),
        .ext_fpu_fra       (f0_fra),
        .ext_fpu_frb       (f0_frb),
        .ext_fpu_frc       (f0_frc),
        .ext_fpu_fpscr_in  (f0_fpscr_in),
        .ext_fpu_cr_in     (f0_cr_in),
        .ext_fpu_is_op     (f0_is_op),
        .ext_fpu_busy      (f0_busy),
        .ext_fpu_valid     (f0_valid),
        .ext_fpu_fpr_we    (f0_fpr_we),
        .ext_fpu_fpr_wa    (f0_fpr_wa),
        .ext_fpu_fpr_wdata (f0_fpr_wdata),
        .ext_fpu_fpscr_we  (f0_fpscr_we),
        .ext_fpu_fpscr_out (f0_fpscr_out),
        .ext_fpu_cr_we     (f0_cr_we),
        .ext_fpu_cr_out    (f0_cr_out),
        .dbg_pc            (dbg_c0_pc),
        .dbg_msr           (dbg_c0_msr),
        .dbg_retire        (dbg_c0_retire),
        .dbg_insn          (dbg_c0_insn),
        .cfg_speed_sel     (cfg_speed_sel),
        .pause_req         (pause_req_c0_r),
        .pause_ack         (c0_pause_ack),
        .sync_barrier_req  (c0_sync_barrier_req),
        .ext_posted_empty  (pci_posted_empty && !c0_bcast_tlbie && !c1_snoop_tlbie_ack_r && !c1_snoop_icbi_r && !c1_pend_icbi)
    );

    ppc603e_core #(
        .CACHE_WAYS      (CACHE_WAYS),
        .INTERNAL_FPU    (!SHARED_FPU),
        .USE_SNOOP_PRE   (1'b1),
        .FAST_DCBZ       (1'b1),
        .EXT_DECODE_ROMS (1'b1)
    ) u_cpu1 (
        .clk               (clk),
        .rst               (rst),
        .hard_reset        (c1_hard_reset),
        .soft_reset_pulse  (c1_soft_reset),
        .cfg_is_603e       (cfg_is_603e),
        .tb_tick           (tb_tick),
        .ext_irq           (c1_ext_irq),
        .smi_irq           (c1_smi_irq),
        .snoop_inv_valid   (c1_snoop_inv_r),
        .snoop_inv_paddr   (c1_snoop_pa_r),
        .snoop_pre_valid   (c1_snoop_inv),
        .snoop_pre_set     (c1_snoop_paddr[11:5]),
        .snoop_icbi_valid  (c1_snoop_icbi_r),
        .snoop_icbi_paddr  (c1_snoop_icbi_pa_r),
        .snoop_tlbie_req   (c1_snoop_tlbie_r),
        .snoop_tlbie_set   (c1_snoop_tlbie_set_r),
        .bcast_icbi_req    (c1_bcast_icbi),
        .bcast_icbi_paddr  (c1_icbi_paddr),
        .bcast_tlbie_req   (c1_bcast_tlbie),
        .bcast_tlbie_set   (c1_tlbie_set),
        .bus_req           (c1_req),
        .bus_we            (c1_we),
        .bus_dcbz          (c1_dcbz),
        .bus_paddr         (c1_paddr),
        .bus_burst4        (c1_burst4),
        .bus_be            (c1_be),
        .bus_wdata         (c1_wdata),
        .bus_ack           (c1_ack),
        .bus_rvalid        (c1_rvalid),
        .bus_rdata         (c1_rdata),
        .ext_op31_uop_addr (c1_op31_uop_addr),
        .ext_op31_uop_q    (c1_op31_uop_q),
        .ext_rot_mask_addr (c1_rot_mask_addr),
        .ext_rot_mask_q    (c1_rot_mask_q),
        .ext_fpu_want      (f1_want),
        .ext_fpu_start     (f1_start),
        .ext_fpu_ack       (f1_ack),
        .ext_fpu_insn      (f1_insn),
        .ext_fpu_fra       (f1_fra),
        .ext_fpu_frb       (f1_frb),
        .ext_fpu_frc       (f1_frc),
        .ext_fpu_fpscr_in  (f1_fpscr_in),
        .ext_fpu_cr_in     (f1_cr_in),
        .ext_fpu_is_op     (f1_is_op),
        .ext_fpu_busy      (f1_busy),
        .ext_fpu_valid     (f1_valid),
        .ext_fpu_fpr_we    (f1_fpr_we),
        .ext_fpu_fpr_wa    (f1_fpr_wa),
        .ext_fpu_fpr_wdata (f1_fpr_wdata),
        .ext_fpu_fpscr_we  (f1_fpscr_we),
        .ext_fpu_fpscr_out (f1_fpscr_out),
        .ext_fpu_cr_we     (f1_cr_we),
        .ext_fpu_cr_out    (f1_cr_out),
        .dbg_pc            (dbg_c1_pc),
        .dbg_msr           (dbg_c1_msr),
        .dbg_retire        (dbg_c1_retire),
        .dbg_insn          (dbg_c1_insn),
        .cfg_speed_sel     (cfg_speed_sel),
        .pause_req         (pause_req_c1_r),
        .pause_ack         (c1_pause_ack),
        .sync_barrier_req  (c1_sync_barrier_req),
        .ext_posted_empty  (pci_posted_empty && !c1_bcast_tlbie && !c0_snoop_tlbie_ack_r && !c0_snoop_icbi_r && !c0_pend_icbi)
    );

    generate
        if (SHARED_FPU) begin : g_shared_fpu
            shared_fpu_arb u_fpu_arb (
                .clk          (clk),
                .rst          (rst),
                .c0_want      (f0_want),
                .c0_start     (f0_start),
                .c0_ack       (f0_ack),
                .c0_insn      (f0_insn),
                .c0_fra       (f0_fra),
                .c0_frb       (f0_frb),
                .c0_frc       (f0_frc),
                .c0_fpscr_in  (f0_fpscr_in),
                .c0_cr_in     (f0_cr_in),
                .c0_is_op     (f0_is_op),
                .c0_busy      (f0_busy),
                .c0_valid     (f0_valid),
                .c0_fpr_we    (f0_fpr_we),
                .c0_fpr_wa    (f0_fpr_wa),
                .c0_fpr_wdata (f0_fpr_wdata),
                .c0_fpscr_we  (f0_fpscr_we),
                .c0_fpscr_out (f0_fpscr_out),
                .c0_cr_we     (f0_cr_we),
                .c0_cr_out    (f0_cr_out),
                .c1_want      (f1_want),
                .c1_start     (f1_start),
                .c1_ack       (f1_ack),
                .c1_insn      (f1_insn),
                .c1_fra       (f1_fra),
                .c1_frb       (f1_frb),
                .c1_frc       (f1_frc),
                .c1_fpscr_in  (f1_fpscr_in),
                .c1_cr_in     (f1_cr_in),
                .c1_is_op     (f1_is_op),
                .c1_busy      (f1_busy),
                .c1_valid     (f1_valid),
                .c1_fpr_we    (f1_fpr_we),
                .c1_fpr_wa    (f1_fpr_wa),
                .c1_fpr_wdata (f1_fpr_wdata),
                .c1_fpscr_we  (f1_fpscr_we),
                .c1_fpscr_out (f1_fpscr_out),
                .c1_cr_we     (f1_cr_we),
                .c1_cr_out    (f1_cr_out)
            );
        end else begin : g_no_shared_fpu
            assign {f0_ack, f0_is_op, f0_busy, f0_valid, f0_fpr_we, f0_fpr_wa, f0_fpr_wdata, f0_fpscr_we, f0_fpscr_out, f0_cr_we, f0_cr_out} = '0;
            assign {f1_ack, f1_is_op, f1_busy, f1_valid, f1_fpr_we, f1_fpr_wa, f1_fpr_wdata, f1_fpscr_we, f1_fpscr_out, f1_cr_we, f1_cr_out} = '0;
        end
    endgenerate

    // -----------------------------------------------------------------------
    // MPC105 ("Eagle") + Coherent L2 + BeBox Glue + Boot Nub/Flash
    // -----------------------------------------------------------------------
    logic        ram_req, ram_early_req, ram_early_same_mb;
    logic        ram_we, ram_dcbz, ram_burst4, ram_ack, ram_rvalid;
    logic        l2_active;
    logic [27:0] ram_addr;
    logic  [7:0] ram_be;
    logic [63:0] ram_wdata, ram_rdata;

    logic        glue_req, glue_we, glue_cpu_id, glue_ack;
    logic [11:0] glue_offset;
    logic [31:0] glue_wdata, glue_rdata;

    logic        rom_req, rom_we, rom_burst4, rom_ack, rom_rvalid;
    logic [31:0] rom_paddr;
    logic  [7:0] rom_be;
    logic [63:0] rom_wdata, rom_rdata;

    mpc105_eagle u_mpc105 (
        .clk            (clk),
        .rst            (rst),
        .cfg_mem_sel    (cfg_mem_sel),
        .c0_req         (c0_req),
        .c0_we          (c0_we),
        .c0_dcbz        (c0_dcbz),
        .c0_paddr       (c0_paddr),
        .c0_burst4      (c0_burst4),
        .c0_be          (c0_be),
        .c0_wdata       (c0_wdata),
        .c0_ack         (c0_ack),
        .c0_rvalid      (c0_rvalid),
        .c0_rdata       (c0_rdata),
        .c0_snoop_inv   (c0_snoop_inv),
        .c0_snoop_paddr (c0_snoop_paddr),
        .c0_snoop_icbi  (c0_snoop_icbi),
        .c1_req         (c1_req),
        .c1_we          (c1_we),
        .c1_dcbz        (c1_dcbz),
        .c1_paddr       (c1_paddr),
        .c1_burst4      (c1_burst4),
        .c1_be          (c1_be),
        .c1_wdata       (c1_wdata),
        .c1_ack         (c1_ack),
        .c1_rvalid      (c1_rvalid),
        .c1_rdata       (c1_rdata),
        .c1_snoop_inv   (c1_snoop_inv),
        .c1_snoop_paddr (c1_snoop_paddr),
        .c1_snoop_icbi  (c1_snoop_icbi),
        .dma_req        (dma_req),
        .dma_we         (dma_we),
        .dma_pci_addr   (dma_pci_addr),
        .dma_be         (dma_be),
        .dma_wdata_be   (dma_wdata_be),
        .dma_ack        (dma_ack),
        .dma_rvalid     (dma_rvalid),
        .dma_rdata_be      (dma_rdata_be),
        .ram_req           (ram_req),
        .ram_early_req     (ram_early_req),
        .ram_early_same_mb (ram_early_same_mb),
        .ram_we            (ram_we),
        .ram_dcbz       (ram_dcbz),
        .ram_addr       (ram_addr),
        .ram_burst4     (ram_burst4),
        .ram_be         (ram_be),
        .ram_wdata      (ram_wdata),
        .ram_ack        (ram_ack),
        .ram_rvalid     (ram_rvalid),
        .ram_rdata      (ram_rdata),
        .glue_req       (glue_req),
        .glue_we        (glue_we),
        .glue_cpu_id    (glue_cpu_id),
        .glue_offset    (glue_offset),
        .glue_wdata     (glue_wdata),
        .glue_rdata     (glue_rdata),
        .glue_ack       (glue_ack),
        .rom_req        (rom_req),
        .rom_we         (rom_we),
        .rom_paddr      (rom_paddr),
        .rom_burst4     (rom_burst4),
        .rom_be         (rom_be),
        .rom_wdata      (rom_wdata),
        .rom_ack        (rom_ack),
        .rom_rvalid     (rom_rvalid),
        .rom_rdata      (rom_rdata),
        .pci_cfg_req    (pci_cfg_req),
        .pci_cfg_we     (pci_cfg_we),
        .pci_cfg_dev    (pci_cfg_dev),
        .pci_cfg_func   (pci_cfg_func),
        .pci_cfg_reg    (pci_cfg_reg),
        .pci_cfg_be     (pci_cfg_be),
        .pci_cfg_wdata  (pci_cfg_wdata),
        .pci_cfg_rdata  (pci_cfg_rdata),
        .pci_cfg_ack    (pci_cfg_ack),
        .pci_io_req     (pci_io_req),
        .pci_io_we      (pci_io_we),
        .pci_io_addr    (pci_io_addr),
        .pci_io_be      (pci_io_be),
        .pci_io_wdata   (pci_io_wdata),
        .pci_io_rdata   (pci_io_rdata),
        .pci_io_ack     (pci_io_ack),
        .pci_mem_req    (pci_mem_req),
        .pci_mem_we     (pci_mem_we),
        .pci_mem_addr   (pci_mem_addr),
        .pci_mem_be     (pci_mem_be),
        .pci_mem_wdata  (pci_mem_wdata),
        .pci_mem_rdata  (pci_mem_rdata),
        .pci_mem_ack    (pci_mem_ack),
        .pci_mem_rvalid (pci_mem_rvalid),
        .pci_iack_req   (pci_iack_req),
        .pci_iack_vec   (pci_iack_vec),
        .pci_iack_ack   (pci_iack_ack)
    );

    bebox_glue u_glue (
        .clk                   (clk),
        .rst                   (rst),
        .reg_req               (glue_req),
        .reg_we                (glue_we),
        .reg_cpu_id            (glue_cpu_id),
        .reg_offset            (glue_offset),
        .reg_wdata             (glue_wdata),
        .reg_rdata             (glue_rdata),
        .reg_ack               (glue_ack),
        .isa_blink_we          (isa_blink_we),
        .isa_blink_wdata       (isa_blink_wdata),
        .blinkenlights         (blinkenlights),
        .irq_sources           (irq_sources),
        .cpu0_ext_irq          (c0_ext_irq),
        .cpu1_ext_irq          (c1_ext_irq),
        .cpu0_smi_irq          (c0_smi_irq),
        .cpu1_smi_irq          (c1_smi_irq),
        .cpu1_hard_reset       (c1_hard_reset),
        .cpu1_soft_reset_pulse (c1_soft_reset)
    );

    // DDR3 Port Arbiter between Coherent L2 Cache (Port A) and 2 MB Flash Backing Store (Port B)
    logic        l2_mem_busy, l2_mem_rd, l2_mem_we, l2_mem_rvalid;
    logic  [7:0] l2_mem_burstcnt, l2_mem_be;
    logic [28:0] l2_mem_addr;
    logic [63:0] l2_mem_wdata, l2_mem_rdata;

    logic        fl_ext_req, fl_ext_we, fl_ext_burst4, fl_ext_ack, fl_ext_rvalid;
    logic [20:0] fl_ext_offset;
    logic  [7:0] fl_ext_be;
    logic [63:0] fl_ext_wdata, fl_ext_rdata;

    coherent_l2_cache #(.LINES_LOG2(L2_LOG2)) u_l2 (
        .clk             (clk),
        .rst             (rst),
        .req             (ram_req),
        .early_req       (ram_early_req),
        .early_same_mb   (ram_early_same_mb),
        .we              (ram_we),
        .dcbz            (ram_dcbz),
        .addr            (ram_addr),
        .burst4          (ram_burst4),
        .be              (ram_be),
        .wdata           (ram_wdata),
        .ack             (ram_ack),
        .rvalid          (ram_rvalid),
        .rdata           (ram_rdata),
        .active          (l2_active),
        .mem_busy        (l2_mem_busy),
        .mem_rd       (l2_mem_rd),
        .mem_we       (l2_mem_we),
        .mem_burstcnt (l2_mem_burstcnt),
        .mem_addr     (l2_mem_addr),
        .mem_be       (l2_mem_be),
        .mem_wdata       (l2_mem_wdata),
        .mem_rvalid      (l2_mem_rvalid),
        .mem_rdata       (l2_mem_rdata),
        .flush_req       (l2_flush_req_lat),
        .flush_clr_magic (l2_flush_clr_lat),
        .flush_done      (l2_flush_done)
    );

    flash_29f016 u_flash (
        .clk          (clk),
        .rst          (rst),
        .bootnub_wr   (bootnub_wr),
        .bootnub_addr (bootnub_addr),
        .bootnub_din  (bootnub_din),
        .req          (rom_req),
        .we           (rom_we),
        .paddr        (rom_paddr),
        .burst4       (rom_burst4),
        .be           (rom_be),
        .wdata        (rom_wdata),
        .ack          (rom_ack),
        .rvalid       (rom_rvalid),
        .rdata        (rom_rdata),
        .ext_req      (fl_ext_req),
        .ext_we       (fl_ext_we),
        .ext_offset   (fl_ext_offset),
        .ext_burst4   (fl_ext_burst4),
        .ext_be       (fl_ext_be),
        .ext_wdata    (fl_ext_wdata),
        .ext_ack      (fl_ext_ack),
        .ext_rvalid   (fl_ext_rvalid),
        .ext_rdata    (fl_ext_rdata)
    );

    // Simple Non-Preemptive DDR3 Arbiter: L2 Main RAM (word 29'h0600_0000 = byte 0x3000_0000) vs Flash (word 29'h0488_0000 = byte 0x2440_0000)
    typedef enum logic [1:0] {
        D_L2       = 2'd0,
        D_FL_ISSUE = 2'd1,
        D_FL_WAIT  = 2'd2
    } ddr_arb_t;

    ddr_arb_t   darb;
    logic [7:0] l2_rd_rem;
    logic [1:0] fl_rd_rem;

    wire l2_busy_flight = l2_active | l2_mem_rd | l2_mem_we | (l2_rd_rem != 8'd0);
    wire fl_owns        = (darb != D_L2);

    assign pause_ack    = pause_req_sync && pause_req_c0_r && pause_req_c1_r &&
                          c0_pause_ack && c1_pause_ack &&
                          !c0_req && !c1_req && !dma_req && !ram_req && !rom_req &&
                          !l2_busy_flight && !fl_owns &&
                          !c0_snoop_tlbie_ack_r && !c1_snoop_tlbie_ack_r &&
                          !c0_snoop_icbi_r && !c1_snoop_icbi_r && !c0_pend_icbi && !c1_pend_icbi;

    // Flash sits at DDR3 byte 0x2440_0000 -> 64-bit word address 0x0488_0000 + fl_ext_offset[20:3]
    wire [28:0] fl_ddr_addr = 29'h0488_0000 | {11'd0, fl_ext_offset[20:3]};

    assign ddram_addr     = fl_owns ? fl_ddr_addr : l2_mem_addr;
    assign ddram_wdata    = fl_owns ? fl_ext_wdata : l2_mem_wdata;
    assign ddram_be       = fl_owns ? fl_ext_be : l2_mem_be;
    assign ddram_burstcnt = fl_owns ? (fl_ext_burst4 ? 8'd4 : 8'd1) : l2_mem_burstcnt;
    assign ddram_rd       = fl_owns ? (darb == D_FL_ISSUE && !fl_ext_we) : l2_mem_rd;
    assign ddram_we       = fl_owns ? (darb == D_FL_ISSUE &&  fl_ext_we) : l2_mem_we;

    assign l2_mem_busy    = fl_owns | ddram_busy;
    assign l2_mem_rvalid  = ddram_rvalid & !fl_owns;
    assign l2_mem_rdata   = ddram_rdata;

    assign fl_ext_rvalid  = ddram_rvalid & fl_owns;
    assign fl_ext_rdata   = ddram_rdata;

    always_ff @(posedge clk) begin
        fl_ext_ack <= 1'b0;
        if (rst) begin
            darb      <= D_L2;
            l2_rd_rem <= 8'd0;
            fl_rd_rem <= 2'd0;
        end else begin
            if (!fl_owns) begin
                if (l2_mem_rd && !ddram_busy)
                    l2_rd_rem <= l2_rd_rem + l2_mem_burstcnt - (ddram_rvalid ? 8'd1 : 8'd0);
                else if (ddram_rvalid && l2_rd_rem != 8'd0)
                    l2_rd_rem <= l2_rd_rem - 8'd1;

                if (!l2_busy_flight && fl_ext_req) begin
                    darb      <= D_FL_ISSUE;
                    fl_rd_rem <= fl_ext_burst4 ? 2'd3 : 2'd0;
                end
            end else if (darb == D_FL_ISSUE) begin
                if (!ddram_busy) begin
                    if (fl_ext_we) begin
                        fl_ext_ack <= 1'b1;
                        darb       <= D_L2;
                    end else if (ddram_rvalid) begin
                        if (fl_rd_rem == 2'd0) darb <= D_L2;
                        else begin
                            fl_rd_rem <= fl_rd_rem - 2'd1;
                            darb      <= D_FL_WAIT;
                        end
                    end else begin
                        darb <= D_FL_WAIT;
                    end
                end
            end else if (darb == D_FL_WAIT) begin
                if (ddram_rvalid) begin
                    if (fl_rd_rem == 2'd0) darb <= D_L2;
                    else fl_rd_rem <= fl_rd_rem - 2'd1;
                end
            end
        end
    end

endmodule
