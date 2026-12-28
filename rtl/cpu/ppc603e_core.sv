// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
// ppc603e_core.sv -- Motorola PowerPC 603 / 603e 6-Stage Scalar VIPT Core
//
// Pipeline: IF1 -> IF2 -> ID -> EX -> MEM -> WB
//   - IF1: PC mux, 256-entry M10K BTB + 2-bit BHT, VIPT I$ M10K read launch
//   - IF2: Parallel ITLB/IBAT + VIPT I$ tag hit, aligned odd-word prefetch
//          buffer, speculative fault parcel tagging, GPR/FPR M10K read launch
//   - ID:  Decode, even/odd M10K regfile read + RDW/WB bypass, pre_mask
//          precompute, 1-cycle load-use interlock, 64-bit lmw/stmw & string
//          micro-sequencer
//   - EX:  MEM/WB->EX forwarding, single-rotator ALU/mul/div, IEEE-754 FPU,
//          branch resolution & BTB/BHT update, VIPT D$ M10K read launch
//   - MEM: Single precise exception & async IRQ commit point, 1-cycle VIPT D$
//          + 4-entry coherent Store Buffer, unaligned split second beat
//   - WB:  Even/odd banked GPR & 64-bit FPR M10K commit, retirement trace
//
// References: Motorola MPC603EUM/AD, Motorola MPEFPC32B/AD

`ifdef VERILATOR
`verilator_config
lint_off -rule PINMISSING -file "*bebox_top.sv"
`verilog
`endif

module ppc603e_core
    import ppc603e_pkg::*;
#(
    parameter int CACHE_WAYS      = 4,    // 4 = 16KB I$/16KB D$ (603e), 2 = 8KB/8KB (603)
    parameter bit INTERNAL_FPU    = 1'b1, // 1 = instantiate local FPU, 0 = use shared ext FPU port
    parameter bit USE_SNOOP_PRE   = 1'b0, // 1 = pre-compare D$ M2 snoop set 1 cycle ahead
    parameter bit FAST_DCBZ       = 1'b0, // 1 = single-handshake 32B dcbz zero-allocate in L2
    parameter bit EXT_DECODE_ROMS = 1'b0  // 1 = use cluster-level shared dual-port M10K decode ROMs
)(
    input  logic        clk,
    input  logic        rst,

    // Processor control & identity
    input  logic        hard_reset,       // Held high on CPU1 until released by 0x7FFFF4F0
    input  logic        soft_reset_pulse, // CPU1_SRESET pulse -> vector 0x0100
    input  logic        cfg_is_603e,      // 1 = PVR 0x00060103 (603e), 0 = PVR 0x00030101 (603)
    input  logic        tb_tick,          // 8.25 MHz Timebase / Decrementer enable pulse

    // Interrupt inputs
    input  logic        ext_irq,          // External interrupt (vector 0x0500)
    input  logic        smi_irq,          // 603 System Management Interrupt (vector 0x1400, BeBox IPI)

    // Coherency / Snoop ports
    input  logic        snoop_inv_valid,  // Peer CPU or PCI/ISA DMA write snoop
    input  logic [31:0] snoop_inv_paddr,
    input  logic        snoop_pre_valid,  // Unstaged snoop launch (1 cycle ahead of snoop_inv_valid)
    input  logic  [6:0] snoop_pre_set,
    input  logic        snoop_icbi_valid, // Peer CPU icbi broadcast
    input  logic [31:0] snoop_icbi_paddr,
    input  logic        snoop_tlbie_req,  // Peer CPU tlbie broadcast
    input  logic  [4:0] snoop_tlbie_set,
    output logic        bcast_icbi_req,
    output logic [31:0] bcast_icbi_paddr,
    output logic        bcast_tlbie_req,
    output logic  [4:0] bcast_tlbie_set,

    // 64-bit 60x Processor Bus Master Interface (arbitrated between I$ and D$)
    output logic        bus_req,
    output logic        bus_we,
    output logic        bus_dcbz,
    output logic [31:0] bus_paddr,
    output logic        bus_burst4,       // 1 = 4-beat 32-byte burst, 0 = single 64-bit beat
    output logic  [7:0] bus_be,
    output logic [63:0] bus_wdata,
    input  logic        bus_ack,          // Write beat accepted
    input  logic        bus_rvalid,       // Read beat returned
    input  logic [63:0] bus_rdata,

    // Optional External Shared Decode ROM Interface (used when EXT_DECODE_ROMS == 1)
    output logic  [9:0] ext_op31_uop_addr,
    input  logic [39:0] ext_op31_uop_q,
    output logic  [9:0] ext_rot_mask_addr,
    input  logic [31:0] ext_rot_mask_q,

    // Optional External Shared FPU Interface (used when INTERNAL_FPU == 0)
    output logic        ext_fpu_want,
    output logic        ext_fpu_start,
    input  logic        ext_fpu_ack,
    output logic [31:0] ext_fpu_insn,
    output logic [63:0] ext_fpu_fra,
    output logic [63:0] ext_fpu_frb,
    output logic [63:0] ext_fpu_frc,
    output logic [31:0] ext_fpu_fpscr_in,
    output logic [31:0] ext_fpu_cr_in,
    input  logic        ext_fpu_is_op,
    input  logic        ext_fpu_busy,
    input  logic        ext_fpu_valid,
    input  logic        ext_fpu_fpr_we,
    input  logic  [4:0] ext_fpu_fpr_wa,
    input  logic [63:0] ext_fpu_fpr_wdata,
    input  logic        ext_fpu_fpscr_we,
    input  logic [31:0] ext_fpu_fpscr_out,
    input  logic        ext_fpu_cr_we,
    input  logic [31:0] ext_fpu_cr_out,

    // Debug / Trace outputs
    output logic [31:0] dbg_pc,
    output logic [31:0] dbg_msr,
    output logic        dbg_retire,
    output logic [31:0] dbg_insn,

    // Live PLL speed preset, quiesce handshake & external posted-write sync barrier
    input  logic  [2:0] cfg_speed_sel,
    input  logic        pause_req,
    output logic        pause_ack,
    output logic        sync_barrier_req,
    input  logic        ext_posted_empty
);

    (* dont_merge *) logic hard_reset_r;
    (* dont_merge *) logic hard_reset_sub_r;
    always_ff @(posedge clk) begin
        if (rst) begin
            hard_reset_r     <= 1'b1;
            hard_reset_sub_r <= 1'b1;
        end else begin
            hard_reset_r     <= hard_reset;
            hard_reset_sub_r <= hard_reset;
        end
    end
    wire core_rst     = rst | hard_reset_r;
    wire core_rst_sub = rst | hard_reset_sub_r;
    (* dont_merge *) logic ext_irq_r, smi_irq_r;
    (* dont_merge *) logic ext_posted_empty_r;

    // Architectural Registers & Even/Odd Banked M10K Register Files
    // 32 GPRs + 4 TGPR shadow registers (indices 32..35 replace 0..3 when MSR[TGPR]=1).
    // Split into even (addr[0]==0) and odd (addr[0]==1) 32x32 M10K banks across 3 read ports,
    // supporting 1-cycle 64-bit aligned {even, odd} lmw/stmw streaming with 5-bit bypass tags.
    (* ramstyle = "M10K" *) logic [31:0] gpr_ram_a_e [0:31];
    (* ramstyle = "M10K" *) logic [31:0] gpr_ram_a_o [0:31];
    (* ramstyle = "M10K" *) logic [31:0] gpr_ram_b_e [0:31];
    (* ramstyle = "M10K" *) logic [31:0] gpr_ram_b_o [0:31];
    (* ramstyle = "M10K" *) logic [31:0] gpr_ram_s_e [0:31];
    (* ramstyle = "M10K" *) logic [31:0] gpr_ram_s_o [0:31];

    logic [31:0] gpr_ra_e_raw, gpr_ra_o_raw;
    logic [31:0] gpr_rb_e_raw, gpr_rb_o_raw;
    logic [31:0] gpr_rs_e_raw, gpr_rs_o_raw;

    logic        wb_gpr_we_e, wb_gpr_we_o;
    logic  [4:0] wb_gpr_wa_e, wb_gpr_wa_o;
    logic [31:0] wb_gpr_wd_e, wb_gpr_wd_o;

    // 32 x 64-bit FPRs stored in 4 replicated 32x64 M10Ks
    (* ramstyle = "M10K" *) logic [63:0] fpr_ram_a [0:31];
    (* ramstyle = "M10K" *) logic [63:0] fpr_ram_b [0:31];
    (* ramstyle = "M10K" *) logic [63:0] fpr_ram_c [0:31];
    (* ramstyle = "M10K" *) logic [63:0] fpr_ram_s [0:31];

    logic [63:0] fpr_a_raw, fpr_b_raw, fpr_c_raw, fpr_s_raw;
    logic        wb_fpr_we;
    logic  [4:0] wb_fpr_wa;
    logic [63:0] wb_fpr_wdata;

    // Dual 128-entry synchronous M10K BTB + 2-bit BHT + RAS + MSR[IR] tags (IF1 stream + EX->MEM1 redirect target):
    // {epoch[1:0] (2b), tag ({msr_ir, pc[31:10], pc[8]} = 24b), target[31:2] (30b), is_call (1b), is_ret (1b), bht[1:0] (2b)} = 60b
    (* ramstyle = "M10K" *) logic [59:0] btb_m10k_if1   [0:127];
    (* ramstyle = "M10K" *) logic [59:0] btb_m10k_redir [0:127];
    logic [59:0] btb_q_if1;
    logic [59:0] btb_q_redir;
    logic        if1_btb_suppressed_r;
    logic        btb_prev_we_r;
    logic  [6:0] btb_prev_waddr_r;
    logic  [1:0] btb_epoch;
    logic        btb_clr_busy;
    logic  [6:0] btb_clr_idx;
    logic        ex_btb_we;
    logic  [6:0] ex_btb_waddr;
    logic [59:0] ex_btb_wdata;
    logic        m1_btb_we_r;
    logic  [6:0] m1_btb_waddr_r;
    logic [59:0] m1_btb_wdata_r;

    // 4-entry Return Address Stack in deterministic flip-flops
    logic [29:0] ras_stack [0:3];
    logic  [1:0] ras_tos;

    // 32 x 32-bit M10K SPR file for SPRG0..3, EAR, HID2, DABR, HASH1 (slot 27) & mfspr readback of IBAT/DBAT/SDR1/RPA/HID0/IABR
    (* ramstyle = "M10K" *) logic [31:0] spr_m10k [0:31];
    logic [31:0] spr_m10k_q;
    logic [31:0] spr_m10k_valid_r;
    (* syn_encoding = "user" *) logic [2:0] m2_sys_rd_kind_r;
    logic  [5:0] m2_spr_wmap_r;
    logic  [4:0] m2_spr_ra_r;
    logic  [8:0] exc_hash_mask_r;
    logic  [3:0] m2_sr_idx_r;
    logic [31:0] m2_spr_live_r;
    logic        m2_spr_valid_r;
    logic        m2_spr_rdw_r;
    logic [31:0] m2_spr_rdw_wd_r;

    // M10K-backed cold exception SPRs:
    //   Bank A = {0:DSISR, 1:IMISS, 2:DCMP}, Bank B = {0:DAR, 1:DMISS, 2:ICMP},
    //   Bank S0/S1 = dual-slot {SRR0, SRR1} with 1-bit shadow flip on single-step/branch trace exceptions
    (* ramstyle = "M10K" *) logic [31:0] exc_spr_a_m10k [0:3];
    (* ramstyle = "M10K" *) logic [31:0] exc_spr_b_m10k [0:3];
    (* ramstyle = "M10K" *) logic [31:0] srr0_m10k      [0:3];
    (* ramstyle = "M10K" *) logic [31:0] srr1_m10k      [0:3];
    logic [31:0] exc_spr_a_q, exc_spr_b_q;
    logic [31:0] srr0_q, srr1_q;
    logic  [6:0] exc_spr_valid_r; // [0]=DSISR, [1]=IMISS, [2]=DAR, [3]=DMISS, [5]=DCMP, [6]=ICMP
    (* syn_encoding = "user" *) logic [2:0] m2_exc_spr_src_r;
    logic  [1:0] m2_exc_a_ra_r, m2_exc_b_ra_r;
    logic        srr0_valid_r, srr1_valid_r;
    logic        srr1_way_r;

    (* ramstyle = "M10K" *) logic [28:0] ifq0_op31_rom  [0:1023];
    (* ramstyle = "M10K" *) logic [17:0] ifq0_op_rom    [0:63];
    (* ramstyle = "M10K" *) logic [33:0] id_op_uop_rom  [0:63];
    logic [39:0] op31_uop_q;
    logic [28:0] ifq0_op31_q;
    logic [17:0] ifq0_op_q;
    logic [33:0] id_op_uop_q;
    logic [31:0] ex_rot_mask_q;

    function automatic logic [28:0] build_ifq0_op31_entry(input logic [9:0] x10);
        logic [8:0] x9;
        logic       oe_b;
        logic       op19_alu, op31_alu, op31_sys, op31_lsu;
        logic       op31_alu_ra, op31_no_ra, op31_no_rb, op31_rs;
        logic       op31_st, op31_upd, op31_fp_mem, op31_frs, op31_str, op31_str_i;
        logic       op31_rcr, op31_tcr, op63_frb, op63_fra, op63_cmp, op31_unp;

        x9   = x10[8:0];
        oe_b = x10[9];
        op19_alu = (x10 == 10'd0   || x10 == 10'd33  || x10 == 10'd129 ||
                    x10 == 10'd193 || x10 == 10'd225 || x10 == 10'd257 ||
                    x10 == 10'd289 || x10 == 10'd417 || x10 == 10'd449);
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
        op31_sys = (x10 == 10'd83  || x10 == 10'd146 || x10 == 10'd210 || x10 == 10'd242 ||
                    x10 == 10'd306 || x10 == 10'd339 || x10 == 10'd371 || x10 == 10'd467 ||
                    x10 == 10'd566 || x10 == 10'd595 || x10 == 10'd659 || x10 == 10'd598 ||
                    x10 == 10'd854 || x10 == 10'd978 || x10 == 10'd1010);
        op31_lsu = (x10 == 10'd20  || x10 == 10'd23  || x10 == 10'd55  || x10 == 10'd87  ||
                    x10 == 10'd119 || x10 == 10'd150 || x10 == 10'd151 || x10 == 10'd183 ||
                    x10 == 10'd215 || x10 == 10'd247 || x10 == 10'd279 || x10 == 10'd311 ||
                    x10 == 10'd343 || x10 == 10'd375 || x10 == 10'd407 || x10 == 10'd439 ||
                    x10 == 10'd534 || x10 == 10'd662 || x10 == 10'd790 || x10 == 10'd918 ||
                    x10 == 10'd535 || x10 == 10'd567 || x10 == 10'd599 || x10 == 10'd631 ||
                    x10 == 10'd663 || x10 == 10'd695 || x10 == 10'd727 || x10 == 10'd759 ||
                    x10 == 10'd983 || x10 == 10'd533 || x10 == 10'd597 || x10 == 10'd661 ||
                    x10 == 10'd725 || x10 == 10'd54  || x10 == 10'd86  || x10 == 10'd246 ||
                    x10 == 10'd278 || x10 == 10'd982 || x10 == 10'd1014|| x10 == 10'd470);
        op31_alu_ra = ((x9 == 9'd11 && !oe_b) || (x9 == 9'd75 && !oe_b) ||
                       x9 == 9'd235 || x9 == 9'd459 || x9 == 9'd491 ||
                       x9 == 9'd8   || x9 == 9'd10  || x9 == 9'd40  || x9 == 9'd104 ||
                       x9 == 9'd136 || x9 == 9'd138 || x9 == 9'd200 || x9 == 9'd202 ||
                       x9 == 9'd232 || x9 == 9'd234 || x9 == 9'd266) ||
                      (x10 == 10'd0 || x10 == 10'd4 || x10 == 10'd32);
        op31_no_ra  = (x10 == 10'd24  || x10 == 10'd26  || x10 == 10'd28  || x10 == 10'd60  ||
                       x10 == 10'd124 || x10 == 10'd284 || x10 == 10'd316 || x10 == 10'd412 ||
                       x10 == 10'd444 || x10 == 10'd476 || x10 == 10'd536 || x10 == 10'd792 ||
                       x10 == 10'd824 || x10 == 10'd922 || x10 == 10'd954 ||
                       x10 == 10'd19  || x10 == 10'd83  || x10 == 10'd144 || x10 == 10'd146 ||
                       x10 == 10'd210 || x10 == 10'd242 || x10 == 10'd306 || x10 == 10'd339 ||
                       x10 == 10'd371 || x10 == 10'd467 || x10 == 10'd512 || x10 == 10'd566 ||
                       x10 == 10'd595 || x10 == 10'd598 || x10 == 10'd659 || x10 == 10'd854 ||
                       x10 == 10'd978 || x10 == 10'd1010);
        op31_no_rb  = (x9 == 9'd104 || x9 == 9'd200 || x9 == 9'd202 || x9 == 9'd232 || x9 == 9'd234) ||
                      (x10 == 10'd19  || x10 == 10'd26  || x10 == 10'd83  || x10 == 10'd144 ||
                       x10 == 10'd146 || x10 == 10'd210 || x10 == 10'd339 || x10 == 10'd371 ||
                       x10 == 10'd467 || x10 == 10'd512 || x10 == 10'd566 || x10 == 10'd595 ||
                       x10 == 10'd597 || x10 == 10'd598 || x10 == 10'd725 || x10 == 10'd824 ||
                       x10 == 10'd854 || x10 == 10'd922 || x10 == 10'd954);
        op31_rs     = (x10 == 10'd24  || x10 == 10'd26  || x10 == 10'd28  || x10 == 10'd60  ||
                       x10 == 10'd124 || x10 == 10'd284 || x10 == 10'd316 || x10 == 10'd412 ||
                       x10 == 10'd444 || x10 == 10'd476 || x10 == 10'd536 || x10 == 10'd792 ||
                       x10 == 10'd824 || x10 == 10'd922 || x10 == 10'd954 ||
                       x10 == 10'd144 || x10 == 10'd146 || x10 == 10'd210 || x10 == 10'd242 ||
                       x10 == 10'd467 || x10 == 10'd150 || x10 == 10'd151 || x10 == 10'd183 ||
                       x10 == 10'd215 || x10 == 10'd247 || x10 == 10'd407 || x10 == 10'd439 ||
                       x10 == 10'd661 || x10 == 10'd662 || x10 == 10'd725 || x10 == 10'd918);
        op31_st     = (x10 == 10'd150 || x10 == 10'd151 || x10 == 10'd183 || x10 == 10'd662 ||
                       x10 == 10'd663 || x10 == 10'd695 || x10 == 10'd983 || x10 == 10'd215 ||
                       x10 == 10'd247 || x10 == 10'd661 || x10 == 10'd725 || x10 == 10'd407 ||
                       x10 == 10'd439 || x10 == 10'd918 || x10 == 10'd727 || x10 == 10'd759);
        op31_upd    = (x10[5:0] == 6'd55) && ((x10[9:6] <= 4'd6) || (x10[9:8] == 2'b10));
        op31_fp_mem = (x10[4:0] == 5'd23) && ((x10[9:8] == 2'b10) || (x10[9:5] == 5'b11110));
        op31_frs    = (x10[4:0] == 5'd23) && ((x10[9:7] == 3'b101) || (x10[9:5] == 5'b11110));
        op31_str    = (x10 == 10'd533 || x10 == 10'd597 || x10 == 10'd661 || x10 == 10'd725);
        op31_str_i  = (x10 == 10'd597 || x10 == 10'd725);
        op31_rcr    = (x10 == 10'd19  || x10 == 10'd512);
        op31_tcr    = (x10 == 10'd0   || x10 == 10'd19  || x10 == 10'd32  || x10 == 10'd512);
        op63_fra    = (x10 == 10'd0   || x10 == 10'd32);
        op63_frb    = op63_fra || (x10 == 10'd12 || x10 == 10'd14 || x10 == 10'd15 || x10 == 10'd40 ||
                                   x10 == 10'd72 || x10 == 10'd136|| x10 == 10'd264|| x10 == 10'd711);
        op63_cmp    = op63_fra || (x10 == 10'd64);
        op31_unp    = (x10 == 10'd598 || x10 == 10'd854);

        return {(x10 == 10'd528), (x10 == 10'd470), (x10 == 10'd467), (x10 == 10'd371), (x10 == 10'd339),
                (x10 == 10'd150), (x10 == 10'd144), (x10 == 10'd50),  (x10 == 10'd16),
                op31_unp, op63_cmp, op63_fra, op63_frb, op31_tcr, op31_rcr,
                op31_str_i, op31_str, op31_frs, op31_fp_mem, op31_upd, op31_st,
                op31_rs, op31_no_rb, op31_no_ra, op31_alu_ra, op31_lsu, op31_sys, op31_alu, op19_alu};
    endfunction

    function automatic logic [39:0] build_op31_uop_entry(input logic [9:0] x10);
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

    function automatic logic [17:0] build_ifq0_op_entry(input logic [5:0] op);
        logic [3:0] k;
        logic       ill, st, lmw, stmw, upd, fp_m, req_fp, u_frs;
        logic       ra_alw, ra_ne0, u_rb, u_rs, tcr_alw, tcr_rc;
        k   = 4'd5; // UOP_LSU
        ill = 1'b0;
        st  = 1'b0;
        lmw = 1'b0;
        stmw = 1'b0;
        unique case (op)
            6'd32, 6'd33, 6'd34, 6'd35, 6'd40, 6'd41,
            6'd42, 6'd43, 6'd48, 6'd49, 6'd50, 6'd51: k = 4'd5;
            6'd36, 6'd37, 6'd38, 6'd39, 6'd44, 6'd45,
            6'd52, 6'd53, 6'd54, 6'd55: begin k = 4'd5; st = 1'b1; end
            6'd46: begin k = 4'd5; lmw = 1'b1; end
            6'd47: begin k = 4'd5; st = 1'b1; stmw = 1'b1; end
            6'd16, 6'd18: k = 4'd2; // UOP_BRANCH
            6'd59, 6'd63: k = 4'd4; // UOP_FPU
            6'd3, 6'd7, 6'd8, 6'd10, 6'd11, 6'd12, 6'd13, 6'd14, 6'd15,
            6'd20, 6'd21, 6'd23, 6'd24, 6'd25, 6'd26, 6'd27, 6'd28, 6'd29: k = 4'd1; // UOP_ALU
            6'd17, 6'd19, 6'd31: k = 4'd5;
            default: begin k = 4'd5; ill = 1'b1; end
        endcase
        upd     = (op >= 6'd32) && (op <= 6'd55) && op[0] && (op != 6'd47);
        fp_m    = (op[5:3] == 3'b110);
        req_fp  = (op == 6'd59) || (op == 6'd63) || fp_m;
        u_frs   = (op[5:2] == 4'b1101);
        ra_alw  = (op == 6'd3  || op == 6'd7  || op == 6'd8  || op == 6'd10 ||
                   op == 6'd11 || op == 6'd12 || op == 6'd13 || op == 6'd20);
        ra_ne0  = (op == 6'd14) || (op == 6'd15) || ((op >= 6'd32) && (op <= 6'd55));
        u_rb    = (op == 6'd23);
        u_rs    = ((op >= 6'd20) && (op <= 6'd29) && (op != 6'd22)) ||
                  (op == 6'd36 || op == 6'd37 || op == 6'd38 || op == 6'd39 ||
                   op == 6'd44 || op == 6'd45 || op == 6'd47);
        tcr_alw = (op == 6'd10 || op == 6'd11 || op == 6'd13 || op == 6'd28 || op == 6'd29);
        tcr_rc  = (op == 6'd20 || op == 6'd21 || op == 6'd23 || op == 6'd59);
        return {tcr_rc, tcr_alw, u_rs, u_rb, ra_ne0, ra_alw, u_frs, req_fp, fp_m, upd, stmw, lmw, st, ill, k};
    endfunction

    function automatic logic [33:0] build_id_op_uop_entry(input logic [5:0] op);
        logic [3:0] lut4, lsu_sz;
        logic [1:0] log_bm, ca_m, add_bm, add_cm;
        logic [2:0] nrot_s, rot_op;
        logic       a_inv, use_rb, need_raz, gpr_we, wa_ra, sgn_op;
        logic       is_mulli, is_cmpi, is_rc_alw, is_rot_i, is_twi, is_fp_op;
        lut4     = 4'b0000;
        log_bm   = 2'd0;
        nrot_s   = 3'd0;
        ca_m     = 2'd0;
        a_inv    = 1'b0;
        use_rb   = 1'b1;
        add_bm   = 2'd0;
        add_cm   = 2'd0;
        need_raz = 1'b0;
        unique case (op)
            6'd8:          begin ca_m = 2'd2; a_inv = 1'b1; use_rb = 1'b0; add_cm = 2'd1; end
            6'd12, 6'd13:  begin ca_m = 2'd2; use_rb = 1'b0; end
            6'd14:         begin need_raz = 1'b1; use_rb = 1'b0; end
            6'd15:         begin need_raz = 1'b1; use_rb = 1'b0; add_bm = 2'd1; end
            6'd24, 6'd25:  begin lut4 = 4'b1110; log_bm = (op == 6'd24) ? 2'd1 : 2'd2; nrot_s = 3'd1; end
            6'd26, 6'd27:  begin lut4 = 4'b0110; log_bm = (op == 6'd26) ? 2'd1 : 2'd2; nrot_s = 3'd1; end
            6'd28, 6'd29:  begin lut4 = 4'b1000; log_bm = (op == 6'd28) ? 2'd1 : 2'd2; nrot_s = 3'd1; end
            default: ;
        endcase
        unique case (op)
            6'd34, 6'd35, 6'd38, 6'd39:                 lsu_sz = 4'd1;
            6'd40, 6'd41, 6'd42, 6'd43, 6'd44, 6'd45:   lsu_sz = 4'd2;
            6'd50, 6'd51, 6'd54, 6'd55:                 lsu_sz = 4'd8;
            default:                                    lsu_sz = 4'd4;
        endcase
        rot_op    = (op == 6'd20) ? 3'd3 : ((op == 6'd21) ? 3'd1 : ((op == 6'd23) ? 3'd2 : 3'd0));
        gpr_we    = (op == 6'd7) || (op == 6'd8) ||
                    ((op >= 6'd12) && (op <= 6'd15)) ||
                    ((op >= 6'd20) && (op <= 6'd29));
        wa_ra     = (op >= 6'd20) && (op <= 6'd29);
        sgn_op    = (op == 6'd42) || (op == 6'd43);
        is_mulli  = (op == 6'd7);
        is_cmpi   = (op == 6'd10) || (op == 6'd11);
        is_rc_alw = (op == 6'd13) || (op == 6'd28) || (op == 6'd29);
        is_rot_i  = (op == 6'd20) || (op == 6'd21) || (op == 6'd23);
        is_twi    = (op == 6'd3);
        is_fp_op  = (op == 6'd59) || (op == 6'd63);
        return {is_fp_op, is_twi, is_rot_i, is_rc_alw, is_cmpi, is_mulli,
                sgn_op, wa_ra, gpr_we, rot_op, lsu_sz, need_raz,
                add_cm, add_bm, use_rb, a_inv, ca_m, nrot_s, log_bm, lut4};
    endfunction

    initial begin
        for (int i = 0; i < 32; i++) begin
            gpr_ram_a_e[i] = 32'd0; gpr_ram_a_o[i] = 32'd0;
            gpr_ram_b_e[i] = 32'd0; gpr_ram_b_o[i] = 32'd0;
            gpr_ram_s_e[i] = 32'd0; gpr_ram_s_o[i] = 32'd0;
            fpr_ram_a[i]   = 64'd0; fpr_ram_b[i]   = 64'd0;
            fpr_ram_c[i]   = 64'd0; fpr_ram_s[i]   = 64'd0;
            spr_m10k[i]    = 32'd0;
        end
        for (int i = 0; i < 4; i++) begin
            exc_spr_a_m10k[i] = 32'd0;
            exc_spr_b_m10k[i] = 32'd0;
            srr0_m10k[i]      = 32'd0;
            srr1_m10k[i]      = 32'd0;
        end
        for (int i = 0; i < 128; i++) begin
            btb_m10k_if1[i]   = 60'd0;
            btb_m10k_redir[i] = 60'd0;
        end
        for (int i = 0; i < 64; i++) begin
            ifq0_op_rom[i]    = build_ifq0_op_entry(6'(i));
            id_op_uop_rom[i]  = build_id_op_uop_entry(6'(i));
        end
        for (int i = 0; i < 1024; i++) begin
            ifq0_op31_rom[i] = build_ifq0_op31_entry(10'(i));
        end
    end

    // Architectural state committed in MEM
    logic [31:0] msr;
    logic [31:0] cr;
    logic [31:0] xer;
    logic [31:0] lr;
    logic [31:0] ctr;
    logic [31:0] fpscr;

    // OEA & 603/603e SPRs (SPRG0..3/EAR/RPA/HID2/DABR in spr_m10k; DSISR/DAR/DMISS/IMISS/DCMP/ICMP/HASH/SRR in M10Ks)
    logic [31:0] dec, sdr1;
    logic [63:0] tb;
    logic        dec_pending;
    logic        soft_rst_pending;

    logic [31:0] ibatu [4];
    logic [31:0] ibatl [4];
    logic [31:0] dbatu [4];
    logic [31:0] dbatl [4];

    logic [31:0] hid0, iabr;

    wire msr_tgpr = (msr & MSR_TGPR) != 32'd0;
    wire msr_ee   = (msr & MSR_EE)   != 32'd0;
    wire msr_pr   = (msr & MSR_PR)   != 32'd0;
    wire msr_fp   = (msr & MSR_FP)   != 32'd0;
    wire msr_se   = (msr & MSR_SE)   != 32'd0;
    wire msr_be   = (msr & MSR_BE)   != 32'd0;
    wire msr_ip   = (msr & MSR_IP)   != 32'd0;
    wire msr_ir   = (msr & MSR_IR)   != 32'd0;
    wire msr_dr   = (msr & MSR_DR)   != 32'd0;

    function automatic logic [5:0] gpr_idx(input logic [4:0] r, input logic tgpr);
        return {tgpr && (r[4:2] == 3'b000), r};
    endfunction

    function automatic logic [5:0] map_spr_m10k(input logic [9:0] spr);
        if (spr[9:4] == 6'h21)
            return {1'b1, 1'b0, spr[3:0]};   // 0..15: IBAT0U..DBAT3L (528..543)
        if (spr[9:2] == 8'h44)
            return {1'b1, 3'b100, spr[1:0]}; // 16..19: SPRG0..SPRG3 (272..275)
        unique case (spr)
            SPR_EAR:  return {1'b1, 5'd20};
            SPR_SDR1: return {1'b1, 5'd21};
            SPR_RPA:  return {1'b1, 5'd22};
            SPR_HID0: return {1'b1, 5'd23};
            SPR_IABR: return {1'b1, 5'd24};
            SPR_HID2: return {1'b1, 5'd25};
            SPR_DABR: return {1'b1, 5'd26};
            default:  return 6'd0;
        endcase
    endfunction

    // Micro-Op Classification & Data Formatting Helpers
    typedef enum logic [3:0] {
        UOP_NOP     = 4'd0, // Fault parcel or nb==0 string no-op
        UOP_ALU     = 4'd1, // Integer ALU / rotator / mul / div / CR / tw / twi
        UOP_BRANCH  = 4'd2, // b*, bc*, bclr*, bcctr*
        UOP_FASTSPR = 4'd3, // 1-cycle pipelined mflr/mtlr/mfctr/mtctr/mfxer/mtxer
        UOP_FPU     = 4'd4, // IEEE-754 op=59 / op=63
        UOP_LSU     = 4'd5, // Memory load/store, lmw/stmw, lsw/stsw, cache block ops
        UOP_RA_UPD  = 4'd6, // 2nd micro-op of integer load-with-update (writes rA <= saved_ea)
        UOP_SYS     = 4'd7, // Serialized OEA SPR, MSR, SR, TLB, sync/eieio, isync
        UOP_RFI     = 4'd8, // rfi
        UOP_SC      = 4'd9  // sc
    } uop_kind_t;

    function automatic logic classify_alu_op(input logic [31:0] insn);
        logic [5:0] op;
        logic [9:0] x10;
        logic [8:0] x9;
        logic       oe_b;
        op   = insn[31:26];
        x10  = insn[10:1];
        x9   = insn[9:1];
        oe_b = insn[10];
        unique case (op)
            6'd3, 6'd7, 6'd8, 6'd10, 6'd11, 6'd12, 6'd13, 6'd14, 6'd15,
            6'd20, 6'd21, 6'd23, 6'd24, 6'd25, 6'd26, 6'd27, 6'd28, 6'd29:
                return 1'b1;
            6'd19: begin
                unique case (x10)
                    10'd0, 10'd33, 10'd129, 10'd193, 10'd225,
                    10'd257, 10'd289, 10'd417, 10'd449:
                        return 1'b1;
                    default:
                        return 1'b0;
                endcase
            end
            6'd31: begin
                if ((x9 == 9'd11 && !oe_b) || (x9 == 9'd75 && !oe_b) ||
                    x9 == 9'd235 || x9 == 9'd459 || x9 == 9'd491 ||
                    x9 == 9'd8   || x9 == 9'd10  || x9 == 9'd40  || x9 == 9'd104 ||
                    x9 == 9'd136 || x9 == 9'd138 || x9 == 9'd200 || x9 == 9'd202 ||
                    x9 == 9'd232 || x9 == 9'd234 || x9 == 9'd266)
                    return 1'b1;
                unique case (x10)
                    10'd0, 10'd4, 10'd19, 10'd24, 10'd26, 10'd28, 10'd32,
                    10'd60, 10'd124, 10'd144, 10'd284, 10'd316, 10'd412,
                    10'd444, 10'd476, 10'd512, 10'd536, 10'd792, 10'd824,
                    10'd922, 10'd954:
                        return 1'b1;
                    default:
                        return 1'b0;
                endcase
            end
            default:
                return 1'b0;
        endcase
    endfunction

    function automatic logic [79:0] fmt_be64_store(
        input logic  [2:0] off,
        input logic  [3:0] sz,
        input logic [63:0] val
    );
        logic [63:0]  msb_val, rot64;
        logic [15:0]  msb_be, sh_be;
        logic [127:0] dbl128;
        unique case (sz)
            4'd1:    begin msb_val = {val[7:0],  val[55:0]}; msb_be = 16'h8000; end
            4'd2:    begin msb_val = {val[15:0], val[47:0]}; msb_be = 16'hC000; end
            4'd4:    begin msb_val = {val[31:0], val[31:0]}; msb_be = 16'hF000; end
            default: begin msb_val = val[63:0];              msb_be = (sz == 4'd8) ? 16'hFF00 : 16'h0000; end
        endcase
        sh_be  = msb_be >> off;
        dbl128 = {msb_val, msb_val} >> {off, 3'b000};
        rot64  = dbl128[63:0];
        return {sh_be, rot64};
    endfunction

    function automatic logic [31:0] bswap32(input logic [31:0] v);
        return {v[7:0], v[15:8], v[23:16], v[31:24]};
    endfunction

    function automatic logic [15:0] bswap16(input logic [15:0] v);
        return {v[7:0], v[15:8]};
    endfunction

    function automatic logic [31:0] fmt_gval32_hi(
        input logic  [3:0] sz,
        input logic        is_brev,
        input logic        is_sgn,
        input logic [31:0] hi32
    );
        unique case (sz)
            4'd1:    return {24'd0, hi32[31:24]};
            4'd2:    return is_brev ? {16'd0, bswap16(hi32[31:16])} :
                            is_sgn  ? {{16{hi32[31]}}, hi32[31:16]} :
                                      {16'd0, hi32[31:16]};
            default: return is_brev ? bswap32(hi32) : hi32;
        endcase
    endfunction

    function automatic logic [4:0] f32_frac_lz23(input logic [22:0] frac23);
        logic [4:0] lz;
        lz = 5'd0;
        for (int i = 0; i < 23; i++) begin
            if (frac23[i]) lz = 5'(22 - i);
        end
        return lz;
    endfunction

    // Pipeline Stage Registers & Inter-Stage Control Declarations
    // IF2 registers & 2-entry IF3 instruction queue (decouples I$ M10K/tag hit from ID & GPR M10Ks)
    typedef struct packed {
        logic [31:0] pc;
        logic [31:0] insn;
        logic        has_exc;
        logic        pred_taken;
        logic [31:0] pred_target;
        logic        btb_hit;
        logic  [1:0] btb_bht;
        logic  [1:0] ras_tos;
    } ifq_entry_t;

    logic [31:0] if1_pc;
    logic        if2_valid;
    logic [31:0] if2_pc;
    logic        if2_iabr_hi_r, if2_iabr_lo_r;
    logic        if2_pred_taken_r;
    logic [31:0] if2_pred_targ_r;
    logic        if2_btb_hit_r;
    logic  [1:0] if2_btb_bht_r;
    logic  [1:0] if2_ras_tos_r;
    logic        if2_ras_push_pend_r;
    logic        if2_miss_tlb_hit_r;
    logic        if2_miss_hit_way_r;
    logic        if2_miss_ci_r;
    logic        if2_exc_latched_r;
    logic        ic_abort_miss_r;
    logic        ic_inflight_r;
    logic        ic_discard_r;

    logic        odd_pf_valid;
    logic [31:0] odd_pf_insn;

    ifq_entry_t  ifq [3];
    logic  [1:0] ifq_cnt;

    // Shared IF exception metadata latch (at most one has_if_exc parcel in pipeline; HASH2 derived via SDR1 mask)
    logic        if_exc_iabr_r;
    mmu_fault_t  if_exc_fault_r;
    logic [23:0] if_exc_vsid_r;
    logic        if_exc_key_r;
    logic        if_exc_way_r;

    // Pre-decoded static instruction attributes registered at IF3 (ifq) -> ID
    typedef struct packed {
        uop_kind_t   dec_kind;
        logic        dec_illegal;
        logic        req_sup;
        logic        req_fpu;
        logic        dec_serialize;
        logic        uses_ra;
        logic        uses_rb;
        logic        uses_rs;
        logic        uses_fra;
        logic        uses_frb;
        logic        uses_frc;
        logic        uses_frs;
        logic        reads_cr;
        logic        touches_cr;
        logic        reads_lr;
        logic        reads_ctr;
        logic        writes_lr;
        logic        writes_ctr;
        logic        is_xform;
        logic        is_store;
        logic        is_fp_mem;
        logic        is_upd_form;
        logic        is_lmw;
        logic        is_stmw;
        logic        is_str;
        logic        is_str_imm;
    } id_predec_t;

    // ID stage registers & multi-op sequencer state
    logic        id_valid;
    logic [31:0] id_pc;
    logic [31:0] id_insn;
    id_predec_t  id_pre_r;
    logic [31:2] id_br_targ_w_r;
    logic        id_has_if_exc;
    logic        id_pred_taken;
    logic [31:0] id_pred_target;
    logic        id_btb_hit;
    logic  [1:0] id_btb_bht;
    logic  [1:0] id_ras_tos;

    logic        id_seq_active;
    logic        id_seq_rs_active_r;
    logic        id_seq_pair_ok_r;
    logic  [4:0] id_seq_reg;
    logic [31:0] id_seq_ea;
    logic  [7:0] id_seq_bytes_rem;
    logic  [1:0] id_seq_bidx;
    logic        id_upd_phase;

    // ID -> EX decoded micro-op bundle (shared by 1-entry ex_skid and EX stage)
    // Compact operand sharing:
    //   - ra_val holds ea_override when ea_use_override == 1
    //   - rb_val holds br_targ_taken when kind == UOP_BRANCH, and paired stmw odd rS when lm_pair == 1
    typedef struct packed {
        uop_kind_t   kind;
        logic [31:0] pc;
        logic [31:0] insn;
        logic        is_first_uop;
        logic        retire;
        logic        has_if_exc;
        logic        exc_illegal;
        logic        exc_priv;
        logic        exc_no_fpu;
        logic        pred_taken;
        logic        pred_match_disp;
        logic [31:2] pred_targ_w;
        logic        br_ctr_ok;
        logic        btb_hit;
        logic  [1:0] btb_bht;
        logic  [4:0] rd;
        logic  [5:0] ra_phys;
        logic  [5:0] rb_phys;
        logic  [5:0] rs_phys;
        logic [31:0] ra_val;
        logic [31:0] rb_val;
        logic [31:0] rs_val;
        logic        ea_use_override;
        logic        no_ra_fwd;
        logic        no_rb_fwd;
        logic        is_store;
        logic        is_fp_mem;
        logic        is_signed;
        logic        is_byterev;
        logic        is_lwarx;
        logic        is_stwcx;
        logic        is_dcbz;
        logic        is_dcbi;
        logic        is_dcbf;
        logic        is_dcbst;
        logic        is_icbi;
        logic        is_hint;
        logic        is_lmw_stmw;
        logic        lm_pair;
        logic        is_str;
        logic  [1:0] str_bidx;
        logic        str_wr_reg;
        logic        is_gpr_load;
        logic        is_fp_prod;
        logic        wd_is_alu1;
        logic        wd_is_rot1;
        logic        m1_gpr_we;
        logic  [5:0] m1_gpr_phys;
        logic        writes_lr;
        logic        writes_ctr;
        logic        alu_rc_1cyc_h;
        logic        alu_cmp_1cyc_h;
        logic        cr_nonbr_haz_h;
        logic        is_mul_div;
        logic        is_mtcrf_mcrxr;
        logic        is_trap_op;
        logic        wait_alu_op;
        logic        wait_fpu_op;
        logic  [1:0] ras_tos;
        logic  [3:0] lsu_size;
        logic  [2:0] rot_op;
        logic  [4:0] rot_imm_sh;
        logic        rot_use_rb;
        logic        rot_neg_rb;
        logic  [3:0] alu_lut4;
        logic  [1:0] alu_log_bmode;
        logic  [2:0] alu_nrot_sel;
        logic  [1:0] alu_ca_mode;
        logic        alu_add_a_inv;
        logic        alu_add_a_zero;
        logic        alu_add_use_rb;
        logic  [1:0] alu_add_bmode;
        logic  [1:0] alu_add_cin_mode;
        logic        alu_is_srawi;
        logic  [2:0] non_alu1_sel;
        logic  [1:0] base_wd_sel;
    } ex_bundle_t;

    logic        ex_skid_valid;
    ex_bundle_t  ex_skid_r;
    logic        ex_valid;
    ex_bundle_t  ex_r;
    (* dont_merge *)  logic       ex_ra_sel_m1, ex_ra_sel_m2, ex_ra_sel_m1_hi, ex_ra_sel_m2_hi;
    (* dont_merge *)  logic [1:0] ex_ra_wbs_sel, ex_ra_wbs_sel_hi;
    (* dont_merge *)  logic       ex_rb_sel_m1, ex_rb_sel_m2, ex_rb_sel_m1_hi, ex_rb_sel_m2_hi;
    (* dont_merge *)  logic [1:0] ex_rb_wbs_sel, ex_rb_wbs_sel_hi;
    (* dont_merge *)  logic       ex_rs_sel_m1, ex_rs_sel_m2, ex_rs_sel_m1_hi, ex_rs_sel_m2_hi;
    (* dont_merge *)  logic       ex_rs_sel_m1_alo, ex_rs_sel_m2_alo, ex_rs_sel_m1_ahi, ex_rs_sel_m2_ahi;
    (* dont_merge *)  logic [1:0] ex_rs_wbs_sel, ex_rs_wbs_sel_hi, ex_rs_wbs_sel_alo, ex_rs_wbs_sel_ahi;
    (* dont_merge *)  logic       ex_dmmu_ra_m1, ex_dmmu_ra_m2, ex_dmmu_ra_m1_hi, ex_dmmu_ra_m2_hi;
    (* dont_merge *)  logic [1:0] ex_dmmu_ra_wbs, ex_dmmu_ra_wbs_hi;
    (* dont_merge *)  logic       ex_dmmu_rb_m1, ex_dmmu_rb_m2, ex_dmmu_rb_m1_hi, ex_dmmu_rb_m2_hi;
    (* dont_merge *)  logic [1:0] ex_dmmu_rb_wbs, ex_dmmu_rb_wbs_hi;
    (* dont_merge *) logic [4:0] ex_br_bi_r;

    uop_kind_t   ex_kind;
    assign       ex_kind            = ex_r.kind;
    wire [31:0]  ex_pc              = ex_r.pc;
    wire [31:0]  ex_insn            = ex_r.insn;
    wire         ex_is_first_uop    = ex_r.is_first_uop;
    wire         ex_retire          = ex_r.retire;
    wire         ex_has_if_exc      = ex_r.has_if_exc;
    wire         ex_exc_illegal     = ex_r.exc_illegal;
    wire         ex_exc_priv        = ex_r.exc_priv;
    wire         ex_exc_no_fpu      = ex_r.exc_no_fpu;
    wire         ex_pred_taken      = ex_r.pred_taken;
    wire         ex_br_ctr_ok       = ex_r.br_ctr_ok;
    wire [31:0]  ex_br_targ_taken   = ex_r.rb_val;
    wire         ex_btb_hit         = ex_r.btb_hit;
    wire  [1:0]  ex_btb_bht         = ex_r.btb_bht;
    wire  [4:0]  ex_rd              = ex_r.rd;
    wire  [4:0]  ex_ra              = ex_r.insn[20:16];
    wire  [9:0]  ex_xo10            = ex_r.insn[10:1];
    wire  [9:0]  ex_spr_num         = {ex_r.insn[15:11], ex_r.insn[20:16]};
    (* dont_merge, maxfan = 16 *) logic [4:0] ex_fra;
    (* dont_merge, maxfan = 16 *) logic [4:0] ex_frb;
    (* dont_merge, maxfan = 16 *) logic [4:0] ex_frc;
    (* dont_merge, maxfan = 16 *) logic [4:0] ex_frs;
    (* dont_merge *) logic ex_fra_sel_rdw_r, ex_fra_sel_rdw_hi_r;
    (* dont_merge *) logic ex_frb_sel_rdw_r, ex_frb_sel_rdw_hi_r;
    (* dont_merge *) logic ex_frc_sel_rdw_r, ex_frc_sel_rdw_hi_r;
    (* dont_merge *) logic ex_frs_sel_rdw_r, ex_frs_sel_rdw_hi_r;
    (* dont_merge *) logic ex_fpu_want_r;
    wire [31:0]  ex_ra_val          = ex_r.ra_val;
    wire [31:0]  ex_rb_val          = ex_r.rb_val;
    wire [31:0]  ex_rs_val          = ex_r.rs_val;
    wire         ex_ea_use_override = ex_r.ea_use_override;
    wire         ex_is_store        = ex_r.is_store;
    wire         ex_is_fp_mem       = ex_r.is_fp_mem;
    wire         ex_is_signed       = ex_r.is_signed;
    wire         ex_is_byterev      = ex_r.is_byterev;
    wire         ex_is_lwarx        = ex_r.is_lwarx;
    wire         ex_is_stwcx        = ex_r.is_stwcx;
    wire         ex_is_dcbz         = ex_r.is_dcbz;
    wire         ex_is_dcbi         = ex_r.is_dcbi;
    wire         ex_is_dcbf         = ex_r.is_dcbf;
    wire         ex_is_dcbst        = ex_r.is_dcbst;
    wire         ex_is_icbi         = ex_r.is_icbi;
    wire         ex_is_hint         = ex_r.is_hint;
    wire         ex_is_lmw_stmw     = ex_r.is_lmw_stmw;
    wire         ex_lm_pair         = ex_r.lm_pair;
    wire         ex_is_str          = ex_r.is_str;
    wire  [1:0]  ex_str_bidx        = ex_r.str_bidx;
    wire         ex_str_wr_reg      = ex_r.str_wr_reg;
    wire  [3:0]  ex_lsu_size        = ex_r.lsu_size;

    logic [31:0] ex_saved_upd_ea;
    logic        ex_alu_started;
    logic        ex_fpu_started;
    logic        ex_hold_done_r;
    logic        ex_hold_fpr_we, ex_hold_cr_we, ex_hold_xer_we, ex_hold_fpscr_we;
    logic  [2:0] ex_hold_crfd;
    logic  [3:0] ex_hold_cr4;
    logic [31:0] ex_hold_fpscr_val;
    logic [63:0] ex_hold_fpr_wd;
    wire  [31:0] ex_hold_gpr_wd  = ex_hold_fpr_wd[31:0];
    wire  [31:0] ex_hold_xer_val = ex_hold_fpr_wd[63:32];

    // MEM1 stage registers (DMMU Stage-B, VIPT D$ tag/data compare, store lane align, 1-cyc ALU CR0, branch redir)
    logic        m1_valid;
    (* dont_merge *) logic m1_valid_fwd;
    logic        m1_may_redir_r;
    logic        m1_was_stalled_r;
    (* preserve, dont_merge *) logic m1_br_redir_r;
    (* preserve, dont_merge *) logic m1_br_redir_pc_r;
    (* preserve, dont_merge *) logic m1_br_redir_btb_r;
    (* preserve, dont_merge *) logic m1_br_redir_pt_r;
    (* preserve, dont_merge *) logic m1_br_redir_if_r;
    (* preserve, dont_merge *) logic m1_br_redir_ctl_r;
    logic  [1:0] m1_old_ras_tos_r;
    logic        m1_ras_push_r;
    logic        m1_ras_pop_r;
    uop_kind_t   m1_kind;
    logic [31:0] m1_pc;
    logic [31:0] m1_next_pc;
    logic [31:0] m1_insn;
    logic        m1_is_first_uop;
    logic        m1_retire;
    logic        m1_has_if_exc;
    logic        m1_exc_illegal;
    logic        m1_exc_priv;
    logic        m1_exc_no_fpu;
    logic        m1_is_trap_r;
    logic        m1_trap_lt_s_r;
    logic        m1_trap_lt_u_r;
    logic        m1_trap_eq_hi_r;
    logic        m1_trap_eq_lo_r;
    logic        m1_br_taken;
    logic  [4:0] m1_rd;
    logic  [3:0] m1_sr_ridx_r;
    logic        m1_is_mfsr_r;
    logic  [9:0] m1_xo10;
    logic  [9:0] m1_spr_num;
    logic [31:0] m1_rb_val;
    logic        m1_gpr_we_e, m1_gpr_we_o;
    logic        m1_fwd_m2_we_r;
    logic        m1_gpr_wa_odd_r;
    logic  [4:0] m1_gpr_wa_e;
    wire   [4:0] m1_gpr_wa_o = m1_gpr_wa_e;
    logic [31:0] m1_gpr_wd;
    logic        m1_alu_rc_1cyc;
    logic        m1_alu_so_r;
    logic        m1_alu_cmp_1cyc;
    logic  [2:0] m1_cmp_crfd_r;
    logic  [3:0] m1_cmp_cr4_r;
    logic        m1_is_fast_gpr_ld_r;
    logic        m1_is_slow_gpr_load_r;
    logic        m1_is_fp_prod_r;
    logic        m1_needs_dc_r;
    logic        m1_dc_eval_ok_r;
    logic        m1_fast_cand_base_r;
    logic        m1_align_err_r;
    logic        m1_dmmu_req_r;
    (* syn_encoding = "user" *) logic [2:0] m1_sys_rd_kind_r;
    logic        m1_fpr_we;
    logic  [4:0] m1_fpr_wa;
    logic [63:0] m1_data64_r;
    logic        m1_cr_we;
    logic [31:0] m1_cr_val;
    logic        m1_xer_we;
    logic        m1_lr_we;
    logic        m1_ctr_we;
    logic [31:0] m1_ctr_val;
    logic        m1_fpscr_we;
    logic [31:0] m1_aux_spr_val;
    wire  [31:0] m1_xer_val   = m1_aux_spr_val;
    wire  [31:0] m1_lr_val    = m1_aux_spr_val;
    wire  [31:0] m1_fpscr_val = m1_aux_spr_val;
    logic [31:0] m1_ea;
    logic  [2:0] m1_ea_lo_r;
    logic        m1_is_stfs_r;
    logic        m1_stfs_zero_r;
    logic        m1_stfs_sub_r;
    logic        m1_stfs_inf_r;
    logic [23:0] m1_stfs_m24_r;
    logic  [1:0] m1_stfs_sh_lo_r;
    logic        m1_is_store;
    logic        m1_is_fp_mem;
    logic        m1_is_signed;
    logic        m1_is_byterev;
    logic        m1_is_lwarx;
    logic        m1_is_stwcx;
    logic        m1_is_dcbz;
    logic        m1_is_dcbi;
    logic        m1_is_dcbf;
    logic        m1_is_dcbst;
    logic        m1_is_icbi;
    logic        m1_is_hint;
    logic        m1_is_lmw_stmw;
    logic        m1_lm_pair;
    logic        m1_is_str;
    logic  [1:0] m1_str_bidx;
    logic        m1_str_wr_reg;
    logic  [3:0] m1_lsu_size;
    logic  [3:0] m1_split_bytes0;
    logic  [5:0] m1_spr_rmap_r;
    logic  [4:0] m1_spr_ra_r;

    // MEM2 stage registers (Single Precise Commit & Exception Point, Registered VIPT D$ Hit/Data)
    logic        mem_valid;
    (* dont_merge *) logic mem_valid_lsu;
    (* dont_merge *) logic mem_valid_fwd;
    logic        m2_may_redir_r;
    logic        m2_is_ctx_resteer_op_r;
    logic        m2_needs_full_drain_r;
    logic        m2_needs_ext_drain_r;
    logic        m2_fast_gpr_ld_r;
    logic        m2_is_scalar_gpr_ld_r;
    logic        m2_is_lm_pair_ld_r;
    logic        m2_is_split_lsu_r;
    logic        m2_fast_ld_staged_r;
    logic        m2_clean_sys31_r, m2_clean_rfi_r, m2_clean_isync_r;
    logic        m2_is_tlbld_r, m2_is_tlbli_r, m2_is_mtsr_r, m2_is_tlbie_r;
    logic        m2_is_lsu_dc_r, m2_is_lsu_icbi_r, m2_is_lsu_dcbst_r;
    logic        m2_dc_multi_stg_r, m2_dc_inf_stg_r;
    logic        m2_is_lfs_r, m2_is_lfd_r, m2_is_lfd_unalg_r;
    logic        m2_lfs_stage_r;
    logic        m2_lfs_sub_stg_r;
    logic  [4:0] m2_lfs_lz_r;
    (* preserve, dont_merge *) logic [31:0] wb_dtlb_wd_e, wb_dtlb_wd_o;
    logic        m2_align_err_r;
    logic        m2_dmmu_fault_r;
    logic        m2_sync_fault_r;
    logic        m2_sync_exc_r;
    logic        m2_needs_dc_r;
    logic        m2_fast_rd_cand_r;
    logic        m2_fast_wr_cand_r;
    (* dont_merge *) logic [6:0] m2_ea_set_r;
    uop_kind_t   mem_kind;
    logic [31:0] mem_pc;
    logic [31:0] mem_next_pc;
    logic [31:0] mem_insn;
    logic        mem_is_first_uop;
    logic        mem_retire;

    logic        mem_has_if_exc;
    logic        mem_exc_illegal;
    logic        mem_exc_priv;
    logic        mem_exc_no_fpu;
    logic        mem_exc_trap;

    logic        trace_exc_pend_r;
    logic        trace_exc_ip_r;
    logic [31:0] trace_exc_next_msr_r;
    logic [31:0] trace_save_pc_r;
    logic [15:0] trace_save_msr_r;

    logic        mem_br_taken;
    logic  [4:0] mem_rd;
    logic  [9:0] mem_xo10;
    logic  [9:0] mem_spr_num;
    logic [31:0] mem_rb_val;

    // MEM2 pre-computed writeback / forwarding payloads
    logic        mem_gpr_we_e, mem_gpr_we_o;
    logic  [4:0] mem_gpr_wa_e, mem_gpr_wa_o;
    logic [31:0] mem_gpr_wd;
    logic [31:0] m2_slow_ld_wd_r;
    (* preserve, dont_merge *) logic [31:28] m2_slow_ld_sr_r;
    logic        mem_fpr_we;
    logic  [4:0] mem_fpr_wa;
    logic [63:0] mem_data64_r;
    logic        mem_cr_we;
    logic [31:0] mem_cr_val;
    logic        mem_xer_we;
    logic        mem_lr_we;
    logic        mem_ctr_we;
    logic [31:0] mem_ctr_val;
    logic        mem_fpscr_we;
    logic [31:0] mem_aux_spr_val;
    wire  [31:0] mem_xer_val   = mem_aux_spr_val;
    wire  [31:0] mem_lr_val    = mem_aux_spr_val;
    wire  [31:0] mem_fpscr_val = mem_aux_spr_val;
    wire  [31:0] mem_rs_val    = mem_ctr_val;

    // MEM2 LSU & registered DMMU Stage-B payloads
    (* dont_merge *) logic [2:0] mem_ea_lo_r;
    logic [31:0] mem_mmu_ea;
    logic [31:0] m2_d_pa_r;
    logic        m2_d_ci_r;
    mmu_fault_t  m2_d_fault_r;
    logic        m2_d_wr_r;
    logic        m2_dsi_direct_r;
    logic [23:0] m2_d_vsid_r;
    logic        m2_d_key_r, m2_d_way_r;
    logic        m2_dtlb_hit_r, m2_dtlb_hit_way_r;
    logic  [4:0] m2_dtlb_set_r;
    logic        mem_is_store;
    logic        mem_is_fp_mem;
    logic        mem_is_signed;
    logic        mem_is_byterev;
    logic        mem_is_lwarx;
    logic        mem_is_stwcx;
    logic        mem_is_dcbz;
    logic        mem_is_dcbi;
    logic        mem_is_dcbf;
    logic        mem_is_dcbst;
    logic        mem_is_icbi;
    logic        mem_lm_pair;
    logic        mem_is_str;
    logic  [1:0] mem_str_bidx;
    logic  [3:0] mem_lsu_size;
    logic  [7:0] mem_be0;
    logic  [7:0] mem_be1_r;
    logic  [3:0] mem_split_bytes0;

    logic        dc_inflight_r;
    (* preserve, dont_merge *) logic [1:0] dc_inflight_dw_r;
    (* preserve, dont_merge *) logic [1:0] dc_inflight_win_r;
    logic        ex_cr_arch_bit_r;
    logic        mem_split_phase;
    logic        m2_split_dmmu_rdy_r;
    (* keep = 1 *) wire mem_in_progress = dc_inflight_r || mem_split_phase || m2_lfs_stage_r || m2_fast_ld_staged_r;
    logic [63:0] mem_part0_rd;
    logic [31:0] lsw_accum_r;

    // WB stage registers
    logic        wb_valid;
    logic        wb_dbg_retire;
    logic [31:0] wb_dbg_pc;
    logic [31:0] wb_dbg_msr;
    logic [31:0] wb_dbg_insn;

    // M10K same-edge read-during-write (RDW) write-through staging registers (comparators in ID)
    logic  [5:0] gpr_raddr_a_phys_r, gpr_raddr_b_phys_r, gpr_raddr_s_phys_r;
    logic        rdw_we_e_r, rdw_we_o_r;
    logic  [4:0] rdw_wa_e_r, rdw_wa_o_r;
    logic [31:0] rdw_wd_e,   rdw_wd_o;

    logic [63:0] fpr_rdw_data;

    // 1-entry pending local icbi buffer for same-cycle external snoop_icbi_valid collision
    logic        pend_icbi_valid;
    logic [31:0] pend_icbi_paddr;

    // Pipeline control & redirect wires (replicated local 5-input LUT5 late dc_fast_vipt_done muxes)
    logic        dc_done, dc_fast_vipt_done, dc_inflight_done, dc_stwcx_ok, dc_ready_u, dc_sb_empty;
    logic        stall_mem_gate;
    logic        stall_mem_early;
    logic        stall_dc_active;
    logic        stall_early_raw;
    logic        stall_early_raw_ctl;
    logic        stall_early_raw_m1;
    logic        stall_early_raw_ex;
    logic        st_dc_can_run;
    logic        stall_early_gated;
    logic        stall_vipt_gate;
    logic        stall_mem_raw;
    wire         m2_split_xlat_cyc;
    wire         stall_mem             = stall_mem_gate && stall_mem_raw;
    wire         _unused_stall_mem     = &{1'b0, stall_mem, stall_early_gated, stall_vipt_gate};
    (* keep = 1, maxfan = 40 *) wire stall_mem_pipe     = stall_mem_gate && (stall_early_raw_ctl || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    (* keep = 1, maxfan = 40 *) wire stall_mem_pipe_dp  = stall_mem_gate && (stall_early_raw_m1  || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    (* keep = 1, maxfan = 16 *) wire stall_mem_pipe_gwd = stall_mem_gate && (stall_early_raw_m1  || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    (* keep = 1, maxfan = 32 *) wire m2_xlat_dp_en      = m2_split_xlat_cyc || !(stall_mem_gate && (stall_early_raw_ctl || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done)));
    (* keep = 1 *)              wire m2_xlat_flg_en     = m2_split_xlat_cyc || !(stall_mem_gate && (stall_early_raw_ctl || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done)));
    (* keep = 1, maxfan = 40 *) wire stall_mem_pipe_dp1 = stall_mem_gate && (stall_early_raw_m1  || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    (* keep = 1, maxfan = 40 *) wire stall_mem_pipe_dp2 = stall_mem_gate && (stall_early_raw_m1  || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    (* keep = 1, maxfan = 40 *) wire stall_mem_m1_dp0   = stall_mem_gate && (stall_early_raw_m1  || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    (* keep = 1, maxfan = 40 *) wire stall_mem_m1_dp1   = stall_mem_gate && (stall_early_raw_m1  || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    (* keep = 1, maxfan = 40 *) wire stall_mem_m1_dp2   = stall_mem_gate && (stall_early_raw_m1  || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    (* keep = 1, maxfan = 40 *) wire stall_mem_ex0      = stall_mem_gate && (stall_early_raw_ex  || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    (* keep = 1 *)              wire stall_mem_ex_br    = stall_mem_gate && (stall_early_raw_ex  || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    (* keep = 1, maxfan = 40 *) wire stall_mem_ex1      = stall_mem_gate && (stall_early_raw_ex  || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    (* keep = 1 *)              wire stall_mem_ex_u     = stall_mem_gate && (stall_early_raw_ex  || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    (* keep = 1, maxfan = 40 *) wire stall_mem_mmu      = stall_mem_gate && (stall_early_raw_ex  || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    (* keep = 1, maxfan = 40 *) wire stall_mem_dc       = stall_mem_gate && (stall_early_raw_ctl || (st_dc_can_run && !dc_inflight_r && !dc_fast_vipt_done));
    logic        stall_ex;
    logic        hold_id;
    logic        mem_redirect_valid;
    logic [31:0] mem_redirect_pc;

    wire         redir_valid = mem_redirect_valid | m1_br_redir_ctl_r;

    // Submodule Instantiations: MMU, I-Cache, D-Cache, Bus Arbiter, ALU, FPU
    logic        immu_pre_en;
    logic [31:0] immu_pre_ea;
    logic        if_mmu_req;
    logic [31:0] if_pa;
    logic  [3:0] if_wimg;
    logic        if_ok;
    mmu_fault_t  if_fault;
    logic [31:0] if_hash1, if_hash2, if_icmp;
    logic        if_key, if_way, if_tlb_hit, if_hit_way;
    logic        if_use_fast, if_use_real, if_use_tlb, if_tlb_hit1;
    logic  [6:0] if_tlb_hit1_lo, if_tlb_hit1_hi;
    logic  [3:0] if_bat_m;
    logic [19:0] if_rpn_fast, if_rpn_real, if_rpn_bat0, if_rpn_bat1, if_rpn_bat2, if_rpn_bat3, if_rpn_tlb0, if_rpn_tlb1;

    logic        dmmu_pre_en;
    logic [31:0] dmmu_pre_ea;
    logic  [3:0] dmmu_pre_sr_idx_w;
    logic  [4:0] dmmu_pre_set0_w;
    logic  [4:0] dmmu_pre_set1_w;
    logic [19:0] dmmu_pre_set0_s_w;
    logic [19:0] dmmu_pre_set1_s_w;
    logic        d_mmu_req, d_mmu_wr;
    logic [31:0] d_mmu_ea;
    logic [31:0] d_pa;
    logic  [3:0] d_wimg;
    logic        d_ok;
    mmu_fault_t  d_fault;
    logic        d_dsi_direct_store;
    logic [31:0] d_hash1, d_hash2, d_dcmp;
    logic        d_key, d_way, d_tlb_hit, d_hit_way;
    logic        d_use_real, d_use_fast, d_use_tlb, d_tlb_hit1;
    logic  [3:0] d_use_fast_w;
    logic [15:0] d_tlb_hit1_lo, d_tlb_hit1_hi, d_tlb_hit1_w;
    logic  [3:0] d_bat_m;
    logic [19:0] d_rpn_fast, d_rpn_real, d_rpn_bat0, d_rpn_bat1, d_rpn_bat2, d_rpn_bat3, d_rpn_tlb0, d_rpn_tlb1;
    logic [79:0] d_rpn_fast_w;

    logic        sr_we;
    logic  [3:0] sr_idx;
    logic        sr_rd_active;
    logic  [3:0] sr_rd_pre_idx;
    logic        dpre_base_en;
    logic        dpre_vipt_allow;
    logic  [3:0] dmmu_pre_sr_idx_c1_w;
    logic  [3:0] dmmu_pre_sr_use_c1_w;
    logic  [3:0] dmmu_pre_sr_non_agu_w;
    logic  [3:0] dmmu_pre_sr_non_agu_idx_w;
    logic [31:0] sr_wdata, sr_rdata;
    logic        tlbld_req, tlbli_req, tlbie_req;
    logic [31:0] tlb_op_ea;
    logic        ifetch_commit, data_commit;
    logic  [4:0] ifetch_commit_set, data_commit_set;
    logic        ifetch_commit_way, data_commit_way;
    logic        icfi_pulse, dcfi_pulse;
    logic        icfi_pulse_r, dcfi_pulse_r;
    logic        itlb_mlab_busy_r;
    logic        if_fast_ci, if_tlb0_ci, if_tlb1_ci;

    wire [31:0] spr_m10k_out = !m2_spr_valid_r ? 32'd0 :
                               (m2_spr_rdw_r ? m2_spr_rdw_wd_r : spr_m10k_q);
    wire [31:0] eff_srr0     = srr0_valid_r ? srr0_q : 32'd0;
    wire [31:0] eff_srr1     = srr1_valid_r ? srr1_q : 32'd0;
    wire [31:0] eff_dcmp_mmu = exc_spr_valid_r[5] ? {1'b1, exc_spr_a_q[30:0]} : 32'd0;
    wire [31:0] eff_icmp_mmu = exc_spr_valid_r[6] ? {1'b1, exc_spr_b_q[30:0]} : 32'd0;

    ppc603e_mmu #(
        .FAST_DMMU_BYPASS      (1'b0)
    ) u_mmu (
        .clk                   (clk),
        .rst                   (core_rst_sub),
        .msr_ir                (msr_ir),
        .msr_dr                (msr_dr),
        .msr_pr                (msr_pr),
        .sdr1                  (sdr1),
        .rpa_in                (spr_m10k_out),
        .icmp_in               (eff_icmp_mmu),
        .dcmp_in               (eff_dcmp_mmu),
        .srr1_way              (srr1_way_r),
        .ibatu                 (ibatu),
        .ibatl                 (ibatl),
        .dbatu                 (dbatu),
        .dbatl                 (dbatl),
        .sr_we                   (sr_we),
        .sr_idx                  (sr_idx),
        .sr_rd_active            (sr_rd_active),
        .sr_rd_pre_idx           (sr_rd_pre_idx),
        .sr_wdata                (sr_wdata),
        .sr_rdata                (sr_rdata),
        .tlbld_req             (tlbld_req),
        .tlbli_req             (tlbli_req),
        .tlbie_req             (tlbie_req),
        .tlb_op_ea             (tlb_op_ea),
        .snoop_tlbie_req       (snoop_tlbie_req),
        .snoop_tlbie_set       (snoop_tlbie_set),
        .ifetch_pre_en         (immu_pre_en),
        .ifetch_pre_ea         (immu_pre_ea),
        .ifetch_pre_btb_ea     (m1_next_pc[31:12]),
        .ifetch_pre_use_btb    (m1_br_redir_if_r),
        .ifetch_req            (if_mmu_req),
        .ifetch_ea             (if2_pc),
        .ifetch_pa             (if_pa),
        .ifetch_wimg           (if_wimg),
        .ifetch_ok             (if_ok),
        .ifetch_fault          (if_fault),
        .ifetch_hash1          (if_hash1),
        .ifetch_hash2          (if_hash2),
        .ifetch_icmp           (if_icmp),
        .ifetch_key            (if_key),
        .ifetch_way            (if_way),
        .ifetch_tlb_hit        (if_tlb_hit),
        .ifetch_hit_way        (if_hit_way),
        .data_pre_en           (dmmu_pre_en),
        .data_pre_base_en      (dpre_base_en),
        .data_pre_vipt_allow   (dpre_vipt_allow),
        .data_pre_vipt_done    (dc_fast_vipt_done),
        .data_pre_ea           (dmmu_pre_ea),
        .data_pre_sr_idx         (dmmu_pre_sr_idx_w),
        .data_pre_sr_idx_c1      (dmmu_pre_sr_idx_c1_w),
        .data_pre_sr_use_c1      (dmmu_pre_sr_use_c1_w),
        .data_pre_sr_non_agu     (dmmu_pre_sr_non_agu_w),
        .data_pre_sr_non_agu_idx (dmmu_pre_sr_non_agu_idx_w),
        .data_pre_set          (dmmu_pre_set0_w),
        .data_pre_set1         (dmmu_pre_set1_w),
        .data_pre_set0_s       (dmmu_pre_set0_s_w),
        .data_pre_set1_s       (dmmu_pre_set1_s_w),
        .data_req              (d_mmu_req),
        .data_wr               (d_mmu_wr),
        .data_ea               (d_mmu_ea),
        .data_pa               (d_pa),
        .data_wimg             (d_wimg),
        .data_ok               (d_ok),
        .data_fault            (d_fault),
        .data_direct_store_dsi (d_dsi_direct_store),
        .data_hash1            (d_hash1),
        .data_hash2            (d_hash2),
        .data_dcmp             (d_dcmp),
        .data_key              (d_key),
        .data_way              (d_way),
        .data_tlb_hit          (d_tlb_hit),
        .data_hit_way          (d_hit_way),
        .ifetch_commit         (ifetch_commit),
        .ifetch_commit_set     (ifetch_commit_set),
        .ifetch_commit_way     (ifetch_commit_way),
        .data_commit           (data_commit),
        .data_commit_set       (data_commit_set),
        .data_commit_way       (data_commit_way),
        .cfg_is_603e           (cfg_is_603e),
        .ifetch_use_fast       (if_use_fast),
        .ifetch_use_real       (if_use_real),
        .ifetch_bat_m          (if_bat_m),
        .ifetch_use_tlb        (if_use_tlb),
        .ifetch_tlb_hit1       (if_tlb_hit1),
        .ifetch_tlb_hit1_lo    (if_tlb_hit1_lo),
        .ifetch_tlb_hit1_hi    (if_tlb_hit1_hi),
        .ifetch_rpn_fast       (if_rpn_fast),
        .ifetch_rpn_real       (if_rpn_real),
        .ifetch_rpn_bat0       (if_rpn_bat0),
        .ifetch_rpn_bat1       (if_rpn_bat1),
        .ifetch_rpn_bat2       (if_rpn_bat2),
        .ifetch_rpn_bat3       (if_rpn_bat3),
        .ifetch_rpn_tlb0       (if_rpn_tlb0),
        .ifetch_rpn_tlb1       (if_rpn_tlb1),
        .ifetch_fast_ci        (if_fast_ci),
        .ifetch_tlb0_ci        (if_tlb0_ci),
        .ifetch_tlb1_ci        (if_tlb1_ci),
        .data_use_real         (d_use_real),
        .data_use_fast         (d_use_fast),
        .data_use_fast_w       (d_use_fast_w),
        .data_bat_m            (d_bat_m),
        .data_use_tlb          (d_use_tlb),
        .data_tlb_hit1         (d_tlb_hit1),
        .data_tlb_hit1_lo      (d_tlb_hit1_lo),
        .data_tlb_hit1_hi      (d_tlb_hit1_hi),
        .data_tlb_hit1_w       (d_tlb_hit1_w),
        .data_rpn_fast         (d_rpn_fast),
        .data_rpn_fast_w       (d_rpn_fast_w),
        .data_rpn_real         (d_rpn_real),
        .data_rpn_bat0         (d_rpn_bat0),
        .data_rpn_bat1         (d_rpn_bat1),
        .data_rpn_bat2         (d_rpn_bat2),
        .data_rpn_bat3         (d_rpn_bat3),
        .data_rpn_tlb0         (d_rpn_tlb0),
        .data_rpn_tlb1         (d_rpn_tlb1)
    );

    // 1-entry pending icbi merger (external snoop_icbi_valid takes immediate slot;
    // colliding local ic_inv_req is buffered in pend_icbi_* so neither is ever lost)
    logic        ic_inv_req;
    logic [31:0] ic_inv_paddr;
    wire         mux_ic_inv_req   = snoop_icbi_valid | ic_inv_req | pend_icbi_valid;
    wire  [31:0] mux_ic_inv_paddr = snoop_icbi_valid ? snoop_icbi_paddr :
                                    (ic_inv_req ? ic_inv_paddr : pend_icbi_paddr);
    (* dont_merge *) logic        ic_inv_v_local_r;
    (* dont_merge *) logic [31:0] ic_inv_pa_local_r;
    always_ff @(posedge clk) begin
        ic_inv_v_local_r  <= !core_rst_sub && mux_ic_inv_req;
        ic_inv_pa_local_r <= mux_ic_inv_paddr;
    end

    logic        ic_req, ic_lookup_req, ic_valid, ic_valid_if1, ic_valid_if2, ic_valid_btb, ic_valid_q_u, ic_idx_en;
    logic  [3:0] ic_valid_if1_b;
    logic  [3:0] ic_valid_if2_b;
    logic [11:3] ic_idx_ea;
    logic [31:0] ic_rdata, ic_rdata_w01, ic_rdata_w23, ic_rdata_odd;
    logic  [3:0] ic_sel23_b;
    logic        ic_bus_req, ic_bus_burst4, ic_bus_rvalid;
    logic [31:0] ic_bus_paddr;
    logic        ic_ready_u, ic_fill_snooped;
    logic        ic_vipt_ready_for_pc, ic_in_lookup_or_done;
    logic  [8:0] ic_vipt_primed_didx;

    logic        dc_req, dc_lookup_req, dc_we, dc_dcbz, dc_dcbi, dc_ci, dc_lwarx, dc_stwcx;
    logic [31:0] dc_paddr;
    logic  [7:0] dc_be;
    logic [63:0] dc_wdata, dc_rdata;
    logic        dc_idx_en;
    logic [11:3] dc_idx_ea;
    logic        dc_m1_eval_en, dc_m1_ci, dc_m1_latch_m2, dc_m1_clear_m2;
    logic [31:0] dc_m1_paddr;
    logic [63:0] dc_m1_fast_dw, dc_m2_vipt_dw;
    logic [31:0] dc_m1_fast_ld32;
    logic        m2_pre_snoop_hit;
    logic        dc_bus_req, dc_bus_we, dc_bus_dcbz, dc_bus_burst4, dc_bus_ack, dc_bus_rvalid;
    logic        dc_sb_hit_ic_line, dc_sb_bg_only;
    logic [31:0] dc_bus_paddr;
    logic  [7:0] dc_bus_be;
    logic [63:0] dc_bus_wdata;

    wire _unused_cache_ready = &{1'b0, ic_ready_u, ic_valid_q_u, ic_rdata, dc_ready_u, dc_m1_fast_dw, if_hash2, d_hash2,
                                 if_hash1, d_hash1, if_icmp[31], if_icmp[6:0], d_dcmp[31], d_dcmp[6:0],
                                 ic_vipt_ready_for_pc, ic_vipt_primed_didx, ic_in_lookup_or_done,
                                 snoop_pre_valid, snoop_pre_set, exc_spr_valid_r[4],
                                 ext_op31_uop_q, ext_rot_mask_q};

    ppc603e_icache #(
        .WAYS         (CACHE_WAYS),
        .PARALLEL_MMU (1'b1)
    ) u_icache (
        .clk              (clk),
        .rst              (core_rst_sub),
        .cache_en         ((hid0 & HID0_ICE) != 32'd0),
        .cache_lock       ((hid0 & HID0_ILOCK) != 32'd0),
        .flash_inv        (icfi_pulse_r),
        .req              (ic_req),
        .paddr            (if_pa),
        .ci               (if_wimg[2]),
        .valid            (ic_valid_q_u),
        .valid_noreq      (ic_valid),
        .valid_noreq_if1  (ic_valid_if1),
        .valid_noreq_if1_b(ic_valid_if1_b),
        .valid_noreq_if2  (ic_valid_if2),
        .valid_noreq_if2_b(ic_valid_if2_b),
        .valid_noreq_btb  (ic_valid_btb),
        .rdata            (ic_rdata),
        .rdata_w01        (ic_rdata_w01),
        .rdata_w23        (ic_rdata_w23),
        .rdata_sel23_b    (ic_sel23_b),
        .rdata_odd        (ic_rdata_odd),
        .inv_req          (ic_inv_v_local_r),
        .inv_paddr        (ic_inv_pa_local_r),
        .bus_req          (ic_bus_req),
        .bus_paddr        (ic_bus_paddr),
        .bus_burst4       (ic_bus_burst4),
        .bus_rvalid        (ic_bus_rvalid),
        .bus_rdata         (bus_rdata),
        .abort_miss        (ic_abort_miss_r),
        .lookup_req        (ic_lookup_req),
        .idx_en            (ic_idx_en),
        .idx_ea            (ic_idx_ea),
        .rpn_use_fast      (if_use_fast),
        .rpn_use_real      (if_use_real),
        .rpn_bat_m         (if_bat_m),
        .rpn_use_tlb       (if_use_tlb),
        .rpn_tlb_hit1      (if_tlb_hit1),
        .rpn_tlb_hit1_lo   (if_tlb_hit1_lo),
        .rpn_tlb_hit1_hi   (if_tlb_hit1_hi),
        .rpn_fast          (if_rpn_fast),
        .rpn_real          (if_rpn_real),
        .rpn_bat0          (if_rpn_bat0),
        .rpn_bat1          (if_rpn_bat1),
        .rpn_bat2          (if_rpn_bat2),
        .rpn_bat3          (if_rpn_bat3),
        .rpn_tlb0          (if_rpn_tlb0),
        .rpn_tlb1          (if_rpn_tlb1),
        .rpn_fast_ci       (if_fast_ci),
        .rpn_tlb0_ci       (if_tlb0_ci),
        .rpn_tlb1_ci       (if_tlb1_ci),
        .ready             (ic_ready_u),
        .fill_was_snooped  (ic_fill_snooped),
        .vipt_ready_for_pc (ic_vipt_ready_for_pc),
        .vipt_primed_didx  (ic_vipt_primed_didx),
        .in_lookup_or_done (ic_in_lookup_or_done)
    );

    ppc603e_dcache #(
        .WAYS             (CACHE_WAYS),
        .SB_LOG2          (2),
        .PIPELINED_VIPT   (1'b1),
        .PARALLEL_MMU     (1'b1),
        .USE_M2_SNOOP_IN  (USE_SNOOP_PRE),
        .MERGED_REAL_BAT0 (1'b1),
        .FAST_DCBZ        (FAST_DCBZ)
    ) u_dcache (
        .clk             (clk),
        .rst             (core_rst_sub),
        .cache_en        ((hid0 & HID0_DCE) != 32'd0),
        .cache_lock      ((hid0 & HID0_DLOCK) != 32'd0),
        .flash_inv       (dcfi_pulse_r),
        .req             (dc_req),
        .we              (dc_we),
        .dcbz_op         (dc_dcbz),
        .dcbi_op         (dc_dcbi),
        .paddr           (dc_paddr),
        .be              (dc_be),
        .wdata           (dc_wdata),
        .ci              (dc_ci),
        .is_lwarx        (dc_lwarx),
        .is_stwcx        (dc_stwcx),
        .done            (dc_done),
        .rdata           (dc_rdata),
        .stwcx_ok        (dc_stwcx_ok),
        .snoop_inv_valid (snoop_inv_valid),
        .snoop_inv_paddr (snoop_inv_paddr),
        .bus_req         (dc_bus_req),
        .bus_we          (dc_bus_we),
        .bus_dcbz        (dc_bus_dcbz),
        .bus_paddr       (dc_bus_paddr),
        .bus_burst4      (dc_bus_burst4),
        .bus_be          (dc_bus_be),
        .bus_wdata       (dc_bus_wdata),
        .bus_ack         (dc_bus_ack),
        .bus_rvalid      (dc_bus_rvalid),
        .bus_rdata       (bus_rdata),
        .lookup_req      (dc_lookup_req),
        .idx_en          (dc_idx_en),
        .idx_ea          (dc_idx_ea),
        .m1_eval_en      (dc_m1_eval_en),
        .m1_paddr        (dc_m1_paddr),
        .m1_ci           (dc_m1_ci),
        .m1_latch_m2     (dc_m1_latch_m2),
        .m1_clear_m2     (dc_m1_clear_m2),
        .m1_use_real     (d_use_real),
        .m1_use_fast     (d_use_fast),
        .m1_use_fast_w   (d_use_fast_w),
        .m1_bat_m        (d_bat_m),
        .m1_use_tlb      (d_use_tlb),
        .m1_tlb_hit1     (d_tlb_hit1),
        .m1_tlb_hit1_lo  (d_tlb_hit1_lo),
        .m1_tlb_hit1_hi  (d_tlb_hit1_hi),
        .m1_tlb_hit1_w   (d_tlb_hit1_w),
        .m1_rpn_fast     (d_rpn_fast),
        .m1_rpn_fast_w   (d_rpn_fast_w),
        .m1_rpn_real     (d_rpn_real),
        .m1_rpn_bat0     (d_rpn_bat0),
        .m1_rpn_bat1     (d_rpn_bat1),
        .m1_rpn_bat2     (d_rpn_bat2),
        .m1_rpn_bat3     (d_rpn_bat3),
        .m1_rpn_tlb0     (d_rpn_tlb0),
        .m1_rpn_tlb1     (d_rpn_tlb1),
        .m1_ea_lo         (m1_ea_lo_r),
        .m1_ld_size_sel   (m1_lsu_size[2:1]),
        .m1_ld_signed     (m1_is_signed),
        .m1_use_alt_gpr_wd(!m1_is_fast_gpr_ld_r),
        .m1_alt_gpr_wd    (m1_gpr_wd),
        .m2_fast_rd_cand  (m2_fast_rd_cand_r && !mem_in_progress),
        .m2_fast_wr_cand  (m2_fast_wr_cand_r && !mem_in_progress),
        .m2_set          (m2_ea_set_r),
        .m2_snoop_hit_in (m2_pre_snoop_hit),
        .m1_fast_dw      (dc_m1_fast_dw),
        .m1_fast_ld32    (dc_m1_fast_ld32),
        .m2_vipt_dw      (dc_m2_vipt_dw),
        .fast_vipt_done  (dc_fast_vipt_done),
        .inflight_done   (dc_inflight_done),
        .ready           (dc_ready_u),
        .sb_empty        (dc_sb_empty),
        .ic_line_paddr   (ic_bus_paddr[31:5]),
        .sb_hit_ic_line  (dc_sb_hit_ic_line),
        .sb_bg_only      (dc_sb_bg_only)
    );

    // Zero-dead-cycle Local 60x Bus Arbiter (I$ wins over purely background SB drain
    // whenever no valid SB entry matches ic_bus_paddr[31:5])
    typedef enum logic [1:0] {
        ARB_NONE = 2'd0,
        ARB_DC   = 2'd1,
        ARB_IC   = 2'd2
    } local_arb_t;

    local_arb_t arb_owner;
    logic       arb_is_wr;
    logic [1:0] arb_beats_left;

    wire ic_arb_elig = ic_bus_req && (dc_sb_empty || !dc_sb_hit_ic_line);
    wire ic_win_idle = ic_arb_elig && (!dc_bus_req || dc_sb_bg_only);

    local_arb_t eff_arb;
    assign eff_arb = (arb_owner != ARB_NONE) ? arb_owner :
                     ic_win_idle             ? ARB_IC    :
                     dc_bus_req              ? ARB_DC    :
                                               ARB_NONE;

    always_ff @(posedge clk) begin
        if (core_rst_sub) begin
            arb_owner      <= ARB_NONE;
            arb_is_wr      <= 1'b0;
            arb_beats_left <= 2'd0;
        end else begin
            unique case (arb_owner)
                ARB_NONE: begin
                    if (ic_win_idle) begin
                        arb_is_wr <= 1'b0;
                        if (bus_rvalid) begin
                            arb_owner      <= ic_bus_burst4 ? ARB_IC : ARB_NONE;
                            arb_beats_left <= ic_bus_burst4 ? 2'd2   : 2'd0;
                        end else begin
                            arb_owner      <= ARB_IC;
                            arb_beats_left <= ic_bus_burst4 ? 2'd3 : 2'd0;
                        end
                    end else if (dc_bus_req) begin
                        arb_is_wr <= dc_bus_we;
                        if (dc_bus_we) begin
                            arb_owner <= bus_ack ? ARB_NONE : ARB_DC;
                        end else if (bus_rvalid) begin
                            arb_owner      <= dc_bus_burst4 ? ARB_DC : ARB_NONE;
                            arb_beats_left <= dc_bus_burst4 ? 2'd2   : 2'd0;
                        end else begin
                            arb_owner      <= ARB_DC;
                            arb_beats_left <= dc_bus_burst4 ? 2'd3 : 2'd0;
                        end
                    end
                end
                ARB_DC: begin
                    if (arb_is_wr) begin
                        if (bus_ack || !dc_bus_req) arb_owner <= ARB_NONE;
                    end else if (bus_rvalid) begin
                        if (arb_beats_left == 2'd0) arb_owner <= ARB_NONE;
                        else arb_beats_left <= arb_beats_left - 2'd1;
                    end
                end
                ARB_IC: begin
                    if (bus_rvalid) begin
                        if (arb_beats_left == 2'd0) arb_owner <= ARB_NONE;
                        else arb_beats_left <= arb_beats_left - 2'd1;
                    end
                end
                default: arb_owner <= ARB_NONE;
            endcase
        end
    end

    wire arb_sel_ic = (arb_owner == ARB_IC) || ((arb_owner == ARB_NONE) && ic_win_idle);
    (* keep = 1 *) wire cpu_bus_req_w = (arb_owner == ARB_DC) ? dc_bus_req :
                                        ((arb_owner == ARB_IC) ? ic_bus_req : (dc_bus_req || ic_arb_elig));

    always_comb begin
        bus_req       = cpu_bus_req_w;
        bus_we        = !arb_sel_ic && dc_bus_req && dc_bus_we;
        bus_dcbz      = !arb_sel_ic && dc_bus_req && dc_bus_dcbz;
        bus_paddr     = arb_sel_ic ? ic_bus_paddr  : dc_bus_paddr;
        bus_burst4    = arb_sel_ic ? ic_bus_burst4 : dc_bus_burst4;
        bus_be        = arb_sel_ic ? 8'hFF         : dc_bus_be;
        bus_wdata     = dc_bus_wdata;
        dc_bus_ack    = (eff_arb == ARB_DC) && bus_ack;
        dc_bus_rvalid = (eff_arb == ARB_DC) && bus_rvalid;
        ic_bus_rvalid = (eff_arb == ARB_IC) && bus_rvalid;
    end

    // Stage 7: WB (Writeback & Golden Trace Outputs; wb_fpr_wdata registered in MEM2->WB)
    wire ifq_empty = (ifq_cnt == 2'd0);
    ifq_entry_t ifq_head_entry;
    assign ifq_head_entry = ifq[0];

    wire pipe_empty = !if2_valid && ifq_empty && !id_valid && !ex_skid_valid && !ex_valid &&
                      !m1_valid && !mem_valid && !wb_valid &&
                      !ic_inflight_r && !dc_inflight_r && !m2_lfs_stage_r && !m2_fast_ld_staged_r &&
                      !trace_exc_pend_r && !icfi_pulse_r && !dcfi_pulse_r &&
                      !ic_inv_v_local_r && !pend_icbi_valid && !itlb_mlab_busy_r;
    (* preserve, dont_merge *) logic pause_req_loc_r;
    (* dont_merge *) logic pause_ack_r;
    assign pause_ack = core_rst || pause_ack_r;

    assign dbg_retire = wb_dbg_retire;
    assign dbg_insn   = wb_dbg_insn;
    assign dbg_pc     = wb_dbg_retire  ? wb_dbg_pc :
                        (mem_valid     ? mem_pc :
                        (m1_valid      ? m1_pc :
                        (ex_valid      ? ex_pc :
                        (ex_skid_valid ? ex_skid_r.pc :
                        (id_valid      ? id_pc :
                        (!ifq_empty    ? ifq_head_entry.pc :
                        (if2_valid     ? if2_pc : if1_pc)))))));
    assign dbg_msr    = wb_dbg_retire ? wb_dbg_msr : msr;

    // Stage 1 (IF1: BTB/RAS + IMMU Stage-A + VIPT I$ M10K read) -> Stage 2 (IF2: Hit/Fault) -> Collapsing 3-entry ifq[0:2]
    wire ifq_has_exc       = ((ifq_cnt != 2'd0) && ifq[0].has_exc) ||
                             ((ifq_cnt >= 2'd2) && ifq[1].has_exc) ||
                             ((ifq_cnt == 2'd3) && ifq[2].has_exc);
    wire halt_fetch_on_exc = ifq_has_exc ||
                             (id_valid      && id_has_if_exc)   ||
                             (ex_skid_valid && ex_skid_r.has_if_exc) ||
                             (ex_valid      && ex_has_if_exc)   ||
                             (m1_valid      && m1_has_if_exc)   ||
                             (mem_valid     && mem_has_if_exc);

    wire        m1_redir_fast_if2    = m1_br_redir_if_r && !ic_inflight_r && !ic_discard_r && !pause_req_loc_r;
    wire [31:0] if1_prime_pc         = m1_br_redir_pc_r ? m1_next_pc : if1_pc;
    wire  [1:0] m1_ras_recover_tos   = m1_ras_push_r ? (m1_old_ras_tos_r + 2'd1) :
                                       (m1_ras_pop_r ? (m1_old_ras_tos_r - 2'd1) : m1_old_ras_tos_r);
    wire  [1:0] eff_ras_tos          = m1_br_redir_if_r ? m1_ras_recover_tos : ras_tos;

    wire [23:0] btb_if1_tag = {msr_ir, if1_pc[31:10],     if1_pc[8]};
    wire [23:0] btb_m1_tag  = {msr_ir, m1_next_pc[31:10], m1_next_pc[8]};
    wire [23:0] btb_bit_eq;
    wire  [3:0] btb_grp_eq;
    wire  [4:0] btb_tkn_grp;
    genvar gbt, gbg;
    generate
        for (gbt = 0; gbt < 24; gbt++) begin : g_btb_bit_eq
            (* keep = 1 *) wire beq_w = m1_br_redir_btb_r
                ? (btb_q_redir[34 + gbt] == btb_m1_tag[gbt])
                : (btb_q_if1[34 + gbt]   == btb_if1_tag[gbt]);
            assign btb_bit_eq[gbt] = beq_w;
        end
        for (gbg = 0; gbg < 4; gbg++) begin : g_btb_grp_eq
            (* keep = 1 *) wire geq_w = &btb_bit_eq[6*gbg +: 6];
            assign btb_grp_eq[gbg] = geq_w;
        end
    endgenerate
    wire        btb_rdw_if1   = btb_prev_we_r && (btb_prev_waddr_r == {if1_pc[9],     if1_pc[7:2]});
    wire        btb_rdw_redir = btb_prev_we_r && (btb_prev_waddr_r == {m1_next_pc[9], m1_next_pc[7:2]});
    (* keep = 1 *) wire redir_ff6_ok   = m1_br_redir_if_r && !ic_inflight_r && !ic_discard_r &&
                                         !pause_req_loc_r && !btb_clr_busy && !m1_ras_push_r;
    (* keep = 1 *) wire btb_if1_ep_hit = !btb_clr_busy && !if1_btb_suppressed_r && (btb_q_if1[59:58]   == btb_epoch);
    (* keep = 1 *) wire btb_if1_ep_tkn = !btb_clr_busy && !if1_btb_suppressed_r && btb_q_if1[1] && (btb_q_if1[59:58] == btb_epoch);
    (* keep = 1 *) wire btb_red_ep_hit = !btb_rdw_redir && (btb_q_redir[59:58] == btb_epoch);
    (* keep = 1 *) wire btb_red_ep_tkn = !btb_rdw_redir && btb_q_redir[1] && (btb_q_redir[59:58] == btb_epoch);
    // BTB qualification omits !mem_redirect_valid because sel_exc_pc/sel_ctx_pc override if1_pred_taken in if1_pc and IF2 flushes
    (* keep = 1 *) wire if1_btb_qual   = m1_br_redir_r ? (redir_ff6_ok && btb_red_ep_hit) : (!btb_rdw_if1 && btb_if1_ep_hit);
    (* keep = 1 *) wire if1_btb_tkn_q  = m1_br_redir_r ? (redir_ff6_ok && btb_red_ep_tkn) : (!btb_rdw_if1 && btb_if1_ep_tkn);
    generate
        for (gbg = 0; gbg < 4; gbg++) begin : g_btb_tkn_grp
            (* keep = 1 *) wire tgeq_w = if1_btb_tkn_q & (&btb_bit_eq[5*gbg +: 5]);
            assign btb_tkn_grp[gbg] = tgeq_w;
        end
    endgenerate
    (* keep = 1 *) wire btb_tkn_grp4 = if1_btb_tkn_q & (&btb_bit_eq[23:20]);
    assign btb_tkn_grp[4] = btb_tkn_grp4;
    (* keep = 1 *) wire if1_btb_hit             = if1_btb_qual & (&btb_grp_eq);
    (* keep = 1, maxfan = 16 *) wire if1_pred_taken = &btb_tkn_grp;
    wire [3:0] if1_pred_tkn_pc;
    genvar gip;
    generate
        for (gip = 0; gip < 4; gip++) begin : g_if1_tkn_pc
            (* keep = 1 *) wire tkn_w = &btb_tkn_grp;
            assign if1_pred_tkn_pc[gip] = tkn_w;
        end
    endgenerate
    wire  [1:0] if1_btb_bht             = m1_br_redir_r ? btb_q_redir[1:0] : btb_q_if1[1:0];
    wire        if1_btb_is_call         = m1_br_redir_r ? btb_q_redir[3]   : btb_q_if1[3];
    (* keep = 1 *) wire if1_btb_is_ret  = m1_br_redir_r ? btb_q_redir[2]   : btb_q_if1[2];
    wire [29:0] ras_stack_rd            = ras_stack[eff_ras_tos];
    wire [29:0] if1_ras_top             = (if2_ras_push_pend_r && !m1_br_redir_r) ? (if2_pc[31:2] + 30'd1)
                                                                                  : ras_stack_rd;
    wire [31:0] if1_pred_targ;
    assign if1_pred_targ[1:0] = 2'b00;
    genvar gpt;
    generate
        for (gpt = 0; gpt < 30; gpt++) begin : g_if1_pred_targ
            (* keep = 1 *) wire pt_w = if1_btb_is_ret
                ? if1_ras_top[gpt]
                : (m1_br_redir_pt_r ? btb_q_redir[4 + gpt] : btb_q_if1[4 + gpt]);
            assign if1_pred_targ[2 + gpt] = pt_w;
        end
    endgenerate
    wire        if2_iabr_r             = if2_iabr_hi_r && if2_iabr_lo_r;

    wire        if2_raw_exc       = if2_valid && !ic_inflight_r && (if2_iabr_r || !if_ok);
    wire        if2_has_exc_any   = if2_exc_latched_r || if2_raw_exc;
    wire        odd_pf_can_hit    = odd_pf_valid && !mux_ic_inv_req && !ic_inv_v_local_r &&
                                    !snoop_tlbie_req && !icfi_pulse_r;

    assign if_mmu_req    = if2_valid && !ic_discard_r;
    assign ic_lookup_req = if2_valid && !m1_br_redir_r && !odd_pf_can_hit &&
                           !ic_inflight_r && !ic_discard_r;
    assign ic_req        = ic_lookup_req && !halt_fetch_on_exc && !if2_exc_latched_r;

    wire        if2_ic_hit_now    = !ic_discard_r && (ic_req || ic_inflight_r) && ic_valid;
    wire        if2_done_now      = ic_inflight_r ? ic_valid : (if2_exc_latched_r || odd_pf_can_hit || ic_valid);
    wire        if2_push_raw      = if2_valid && !ic_discard_r && !halt_fetch_on_exc && if2_done_now;
    wire        if2_push          = !redir_valid && if2_push_raw;

    wire        if2_icommit_base_ok  = !core_rst && !redir_valid && if2_valid && !ic_discard_r && !halt_fetch_on_exc;
    wire        if2_inflight_tlb_ok  = if2_miss_tlb_hit_r && !(snoop_tlbie_req && (snoop_tlbie_set == if2_pc[16:12]));
    (* keep = 1 *) wire if2_icmt_inf_v  = if2_icommit_base_ok &&  ic_inflight_r && if2_inflight_tlb_ok;
    (* keep = 1 *) wire if2_icmt_hit_v  = if2_icommit_base_ok && !ic_inflight_r && !if2_exc_latched_r && !if2_iabr_r;
    (* keep = 1 *) wire if2_icmt_hit_nv = if2_icommit_base_ok && !ic_inflight_r && !if2_exc_latched_r && !if2_iabr_r && odd_pf_can_hit;
    (* keep = 1 *) wire next_ifetch_commit_w = ic_valid
        ? (if2_icmt_inf_v || (if2_icmt_hit_v  && if_ok && if_tlb_hit))
        : (if2_icmt_hit_nv && if_ok && if_tlb_hit);

    (* keep = 1 *) wire if2_odd_q0 = !ic_inflight_r && odd_pf_can_hit;
    (* keep = 1 *) wire if2_odd_q1 = !ic_inflight_r && odd_pf_can_hit;
    (* keep = 1 *) wire if2_odd_q2 = !ic_inflight_r && odd_pf_can_hit;

    ifq_entry_t if2_q_in;
    always_comb begin
        if2_q_in.pc          = if2_pc;
        if2_q_in.insn        = 32'd0;
        if2_q_in.has_exc     = if2_has_exc_any;
        if2_q_in.pred_taken  = if2_pred_taken_r;
        if2_q_in.pred_target = if2_pred_targ_r;
        if2_q_in.btb_hit     = if2_btb_hit_r;
        if2_q_in.btb_bht     = if2_btb_bht_r;
        if2_q_in.ras_tos     = if2_ras_tos_r;
    end

    // Flow-control credit rule: IF1 only launches into IF2 when ifq_cnt + if2_valid <= 2, guaranteeing IF2 never stalls on ifq
    wire        if1_has_slot         = (ifq_cnt < 2'd2) || ((ifq_cnt == 2'd2) && !if2_valid);
    wire        if1_step_no_exc      = if1_has_slot && !pause_req_loc_r && !ic_discard_r &&
                                       !pend_icbi_valid && !itlb_mlab_busy_r;
    wire        if1_can_step_base    = if1_step_no_exc && !halt_fetch_on_exc;
    (* keep = 1 *) wire if1_adv_if_icv     = !m1_br_redir_r && if1_can_step_base;
    (* keep = 1 *) wire if1_adv_if_icnv    = !m1_br_redir_r && if1_can_step_base &&
                                             (!if2_valid || (!ic_inflight_r && (if2_exc_latched_r || odd_pf_can_hit)));
    (* keep = 1 *) wire if1_we_no_mem_icv  = m1_br_redir_r || if1_can_step_base;
    (* keep = 1 *) wire if1_we_no_mem_icnv = m1_br_redir_r || (if1_can_step_base &&
                                             (!if2_valid || (!ic_inflight_r && (if2_exc_latched_r || odd_pf_can_hit))));
    (* keep = 1 *) wire if1_launch_if_icv  = m1_redir_fast_if2 || if1_adv_if_icv;
    (* keep = 1 *) wire if1_launch_if_icnv = m1_redir_fast_if2 || if1_adv_if_icnv;
    wire        if1_advance_no_redir = ic_valid     ? if1_adv_if_icv    : if1_adv_if_icnv;
    (* keep = 1 *) wire if1_launch_if2_meta = ic_valid_if2 ? if1_launch_if_icv : if1_launch_if_icnv;
    wire        _unused_ic_vif1 = &{1'b0, ic_valid_if1};
    wire  [3:0] if1_pc_we_nm_b;
    wire  [3:0] if1_launch_pc_b;
    wire  [3:0] if1_launch_tg_b;
    genvar gipw;
    generate
        for (gipw = 0; gipw < 4; gipw++) begin : g_if1_pc_we_b
            assign if1_pc_we_nm_b[gipw]  = ic_valid_if1_b[gipw] ? if1_we_no_mem_icv : if1_we_no_mem_icnv;
            (* keep = 1 *) wire lpc_w = ic_valid_if2_b[gipw]    ? if1_launch_if_icv : if1_launch_if_icnv;
            (* keep = 1 *) wire ltg_w = ic_valid_if2_b[gipw]    ? if1_launch_if_icv : if1_launch_if_icnv;
            assign if1_launch_pc_b[gipw] = lpc_w;
            assign if1_launch_tg_b[gipw] = ltg_w;
        end
    endgenerate

    wire [31:0] next_if2_pred_targ;
    genvar gif2;
    generate
        for (gif2 = 0; gif2 < 32; gif2++) begin : g_if2_tg_mux
            (* keep = 1 *) wire tg_b = if1_launch_tg_b[gif2 >> 3] ? if1_pred_targ[gif2] : if2_pred_targ_r[gif2];
            assign next_if2_pred_targ[gif2] = tg_b;
        end
    endgenerate
    wire        if1_iabr_lo_cand    = (if1_prime_pc[15:2] == iabr[15:2]);
    wire        if1_iabr_hi_cand    = iabr[1] && (iabr[0] == msr_ir) && (if1_prime_pc[31:16] == iabr[31:16]);
    (* keep = 1 *) wire next_if2_iabr_lo_w  = ic_valid_if2
        ? (if1_launch_if_icv  ? if1_iabr_lo_cand : if2_iabr_lo_r)
        : (if1_launch_if_icnv ? if1_iabr_lo_cand : if2_iabr_lo_r);
    (* keep = 1 *) wire next_if2_iabr_hi_w  = ic_valid_if2
        ? (if1_launch_if_icv  ? if1_iabr_hi_cand : if2_iabr_hi_r)
        : (if1_launch_if_icnv ? if1_iabr_hi_cand : if2_iabr_hi_r);
    (* keep = 1 *) wire next_if2_pred_tkn_w = ic_valid_if2
        ? (if1_launch_if_icv  ? if1_pred_taken   : if2_pred_taken_r)
        : (if1_launch_if_icnv ? if1_pred_taken   : if2_pred_taken_r);
    (* keep = 1 *) wire next_if2_btb_hit_w  = ic_valid_if2
        ? (if1_launch_if_icv  ? if1_btb_hit      : if2_btb_hit_r)
        : (if1_launch_if_icnv ? if1_btb_hit      : if2_btb_hit_r);
    (* keep = 1 *) wire [1:0] next_if2_bht_w  = ic_valid_if2
        ? (if1_launch_if_icv  ? if1_btb_bht      : if2_btb_bht_r)
        : (if1_launch_if_icnv ? if1_btb_bht      : if2_btb_bht_r);
    (* keep = 1 *) wire [1:0] next_if2_rtos_w = ic_valid_if2
        ? (if1_launch_if_icv  ? eff_ras_tos      : if2_ras_tos_r)
        : (if1_launch_if_icnv ? eff_ras_tos      : if2_ras_tos_r);

    wire [11:3] ic_idx_pc = m1_br_redir_if_r ? m1_next_pc[11:3] : if1_pc[11:3];
    assign immu_pre_en = !ic_inflight_r || ic_discard_r;
    assign immu_pre_ea = {if1_pc[31:12], if1_prime_pc[11:0]};
    assign ic_idx_en   = 1'b1;
    assign ic_idx_ea   = ic_idx_pc;

    wire        btb_ram_we    = btb_clr_busy | m1_btb_we_r;
    wire  [6:0] btb_ram_waddr = btb_clr_busy ? btb_clr_idx : m1_btb_waddr_r;
    wire [59:0] btb_ram_wdata = btb_clr_busy ? 60'd0       : m1_btb_wdata_r;

    logic [6:0] btb_rd_idx;
    logic [6:0] btb_redir_rd_idx;

    // Reset-free synchronous M10K BTB read/write & deterministic FF RAS stack writes
    wire        ras_push_now = (m1_br_redir_r && m1_ras_push_r) || (!m1_br_redir_r && if2_ras_push_pend_r);
    wire  [1:0] ras_push_wa  = (m1_br_redir_r && m1_ras_push_r) ? m1_ras_recover_tos : (if2_ras_tos_r + 2'd1);
    wire [29:0] ras_push_wd  = (m1_br_redir_r && m1_ras_push_r) ? m1_lr_val[31:2]    : (if2_pc[31:2] + 30'd1);
    always_ff @(posedge clk) begin
        if (btb_ram_we) begin
            btb_m10k_if1[btb_ram_waddr]   <= btb_ram_wdata;
            btb_m10k_redir[btb_ram_waddr] <= btb_ram_wdata;
        end
        btb_q_if1   <= btb_m10k_if1[btb_rd_idx];
        btb_q_redir <= btb_m10k_redir[btb_redir_rd_idx];
    end
    always_ff @(posedge clk) begin
        if (core_rst) begin
            for (int i = 0; i < 4; i++)
                ras_stack[i] <= 30'd0;
        end else if (ras_push_now) begin
            ras_stack[ras_push_wa] <= ras_push_wd;
        end
    end

    // Stage 3: ID (Decode, Banked M10K Read + Bypass, Hazards, Multi-Op Seq)
    wire [5:0] id_opcd    = id_insn[31:26];
    wire [4:0] id_rd      = id_insn[25:21];
    wire [4:0] id_rs      = id_insn[25:21];
    wire [4:0] id_ra      = id_insn[20:16];
    wire [4:0] id_rb      = id_insn[15:11];
    wire [4:0] id_rc_f    = id_insn[10:6];
    wire [9:0] id_xo10    = id_insn[10:1];
    wire [4:0] id_xo5     = id_insn[5:1];

    wire is_id_lmw  = id_pre_r.is_lmw;
    wire is_id_stmw = id_pre_r.is_stmw;
    wire is_id_str  = id_pre_r.is_str;
    wire is_id_lswi = id_pre_r.is_str && !id_pre_r.is_store &&  id_pre_r.is_str_imm;
    wire is_id_stswi= id_pre_r.is_str &&  id_pre_r.is_store &&  id_pre_r.is_str_imm;
    wire is_id_stswx= id_pre_r.is_str &&  id_pre_r.is_store && !id_pre_r.is_str_imm;

    // Active rS architectural register for current micro-op step (pure-FF id_seq_rs_active_r severs id_pre_r.is_stmw)
    wire [4:0] id_cur_rs_arch = id_seq_rs_active_r ? id_seq_reg : id_rs;
    wire [5:0] id_ra_phys     = gpr_idx(id_ra,          msr_tgpr);
    wire [5:0] id_rb_phys     = gpr_idx(id_rb,          msr_tgpr);
    wire [5:0] id_rs_phys     = gpr_idx(id_cur_rs_arch, msr_tgpr);

    // M10K output + post-edge RDW bypass + WB->ID write-through bypass (explicit 2-LUT6 RDW comparators)
    (* keep = 1 *) wire rdw_a_e_lo  = (rdw_wa_e_r[2:0] == gpr_raddr_a_phys_r[3:1]);
    (* keep = 1 *) wire rdw_a_o_lo  = (rdw_wa_o_r[2:0] == gpr_raddr_a_phys_r[3:1]);
    (* keep = 1 *) wire rdw_hit_a_e = rdw_we_e_r & rdw_a_e_lo & (rdw_wa_e_r[4:3] == gpr_raddr_a_phys_r[5:4]);
    (* keep = 1 *) wire rdw_hit_a_o = rdw_we_o_r & rdw_a_o_lo & (rdw_wa_o_r[4:3] == gpr_raddr_a_phys_r[5:4]);
    (* keep = 1 *) wire [31:0] m10k_a_e = rdw_hit_a_e ? rdw_wd_e : gpr_ra_e_raw;
    (* keep = 1 *) wire [31:0] m10k_a_o = rdw_hit_a_o ? rdw_wd_o : gpr_ra_o_raw;
    (* keep = 1 *) wire rdw_b_e_lo  = (rdw_wa_e_r[2:0] == gpr_raddr_b_phys_r[3:1]);
    (* keep = 1 *) wire rdw_b_o_lo  = (rdw_wa_o_r[2:0] == gpr_raddr_b_phys_r[3:1]);
    (* keep = 1 *) wire rdw_hit_b_e = rdw_we_e_r & rdw_b_e_lo & (rdw_wa_e_r[4:3] == gpr_raddr_b_phys_r[5:4]);
    (* keep = 1 *) wire rdw_hit_b_o = rdw_we_o_r & rdw_b_o_lo & (rdw_wa_o_r[4:3] == gpr_raddr_b_phys_r[5:4]);
    (* keep = 1 *) wire [31:0] m10k_b_e = rdw_hit_b_e ? rdw_wd_e : gpr_rb_e_raw;
    (* keep = 1 *) wire [31:0] m10k_b_o = rdw_hit_b_o ? rdw_wd_o : gpr_rb_o_raw;
    wire [31:0] m10k_s_e = (rdw_we_e_r && (rdw_wa_e_r == gpr_raddr_s_phys_r[5:1])) ? rdw_wd_e : gpr_rs_e_raw;
    wire [31:0] m10k_s_o = (rdw_we_o_r && (rdw_wa_o_r == gpr_raddr_s_phys_r[5:1])) ? rdw_wd_o : gpr_rs_o_raw;

    wire [31:0] id_ra_val = gpr_raddr_a_phys_r[0] ?
                            ((wb_valid && wb_gpr_we_o && (wb_gpr_wa_o == gpr_raddr_a_phys_r[5:1])) ? wb_gpr_wd_o : m10k_a_o) :
                            ((wb_valid && wb_gpr_we_e && (wb_gpr_wa_e == gpr_raddr_a_phys_r[5:1])) ? wb_gpr_wd_e : m10k_a_e);
    wire [31:0] id_rb_val = gpr_raddr_b_phys_r[0] ?
                            ((wb_valid && wb_gpr_we_o && (wb_gpr_wa_o == gpr_raddr_b_phys_r[5:1])) ? wb_gpr_wd_o : m10k_b_o) :
                            ((wb_valid && wb_gpr_we_e && (wb_gpr_wa_e == gpr_raddr_b_phys_r[5:1])) ? wb_gpr_wd_e : m10k_b_e);
    wire [31:0] id_rs_val = gpr_raddr_s_phys_r[0] ?
                            ((wb_valid && wb_gpr_we_o && (wb_gpr_wa_o == gpr_raddr_s_phys_r[5:1])) ? wb_gpr_wd_o : m10k_s_o) :
                            ((wb_valid && wb_gpr_we_e && (wb_gpr_wa_e == gpr_raddr_s_phys_r[5:1])) ? wb_gpr_wd_e : m10k_s_e);

    // Paired even/odd port-s reads for 64-bit stmw (with RDW + WB->ID write-through bypass)
    wire [31:0] id_rs_pair_even = (wb_valid && wb_gpr_we_e && (wb_gpr_wa_e == gpr_raddr_s_phys_r[5:1])) ? wb_gpr_wd_e : m10k_s_e;
    wire [31:0] id_rs_pair_odd  = (wb_valid && wb_gpr_we_o && (wb_gpr_wa_o == gpr_raddr_s_phys_r[5:1])) ? wb_gpr_wd_o : m10k_s_o;

    // Beat-0 lmw/stmw uses EX's normal AGU and updates local id_seq_ea via single adder;
    // 64-bit doubleword pairing runs on Beats 1..N from pure registered id_seq_ea
    (* keep = 1 *) wire id_ra_is_nz     = (id_ra != 5'd0);
    wire [31:0]         id_ra_m10k_only = !id_ra_is_nz ? 32'd0 : (gpr_raddr_a_phys_r[0] ? m10k_a_o : m10k_a_e);
    wire [31:0]         id_rb_m10k_only = gpr_raddr_b_phys_r[0] ? m10k_b_o : m10k_b_e;

    function automatic logic is_mul_div_insn(input logic [31:0] insn);
        return (insn[31:26] == 6'd7) ||
               ((insn[31:26] == 6'd31) && (
                   (insn[9:1] == 9'd11  && !insn[10]) ||
                   (insn[9:1] == 9'd75  && !insn[10]) ||
                    insn[9:1] == 9'd235 ||
                    insn[9:1] == 9'd459 ||
                    insn[9:1] == 9'd491 ||
                    insn[10:1] == 10'd26));
    endfunction

    function automatic logic is_1cyc_alu_rc(input logic [31:0] insn, input logic is_md);
        logic [5:0] op;
        logic [9:0] x10;
        op  = insn[31:26];
        x10 = insn[10:1];
        if (op == 6'd13 || op == 6'd28 || op == 6'd29) return 1'b1;
        if ((op == 6'd20 || op == 6'd21 || op == 6'd23) && insn[0]) return 1'b1;
        if ((op == 6'd31) && insn[0] && !is_md &&
            (x10 != 10'd0) && (x10 != 10'd4) && (x10 != 10'd19) &&
            (x10 != 10'd32) && (x10 != 10'd144) && (x10 != 10'd150) && (x10 != 10'd512))
            return 1'b1;
        return 1'b0;
    endfunction

    function automatic logic is_1cyc_alu_cmp(input logic [31:0] insn);
        logic [5:0] op;
        logic [9:0] x10;
        op  = insn[31:26];
        x10 = insn[10:1];
        return (op == 6'd10) || (op == 6'd11) ||
               ((op == 6'd19) && (x10 == 10'd0   || x10 == 10'd33  || x10 == 10'd129 ||
                                  x10 == 10'd193 || x10 == 10'd225 || x10 == 10'd257 ||
                                  x10 == 10'd289 || x10 == 10'd417 || x10 == 10'd449)) ||
               ((op == 6'd31) && ((x10 == 10'd0) || (x10 == 10'd32)));
    endfunction

    // IF3 (ifq[0]) -> ID static instruction pre-decoder (op & xo10 tables pre-fetched via M10Ks)
    function automatic id_predec_t predecode_insn(
        input logic [31:0] insn,
        input logic [28:0] xrom,
        input logic [17:0] orom
    );
        id_predec_t  d;
        logic [5:0]  op;
        logic [4:0]  rd_f, ra_f;
        logic [9:0]  spr_f;
        logic [4:0]  xo5_f;
        logic        ra_ne0;
        logic        is_op19, is_op31, is_op59, is_op63, is_aform_fp, fast_spr;
        logic        op19_is_alu, op31_is_alu, op31_is_sys, op31_is_lsu;
        logic        op31_alu_ra, op31_no_ra, op31_no_rb, op31_rs;
        logic        x_eq_16, x_eq_50, x_eq_144, x_eq_150, x_eq_339, x_eq_371, x_eq_467, x_eq_470, x_eq_528;
        logic        unused_cls;

        d            = '0;
        op           = insn[31:26];
        is_op19      = (op == 6'd19);
        is_op31      = (op == 6'd31);
        is_op59      = (op == 6'd59);
        is_op63      = (op == 6'd63);
        rd_f         = insn[25:21];
        ra_f         = insn[20:16];
        xo5_f        = insn[5:1];
        ra_ne0       = (ra_f != 5'd0);
        spr_f        = {insn[15:11], insn[20:16]};
        is_aform_fp  = is_op59 || (is_op63 && insn[5]);
        unused_cls   = classify_alu_op(insn);
        {x_eq_528, x_eq_470, x_eq_467, x_eq_371, x_eq_339, x_eq_150, x_eq_144, x_eq_50, x_eq_16} = xrom[28:20];
        op19_is_alu  = xrom[0];
        op31_is_alu  = xrom[1];
        op31_is_sys  = xrom[2];
        op31_is_lsu  = xrom[3];
        op31_alu_ra  = xrom[4];
        op31_no_ra   = xrom[5];
        op31_no_rb   = xrom[6];
        op31_rs      = xrom[7];
        fast_spr     = is_op31 && (x_eq_339 || x_eq_467) &&
                       (spr_f == SPR_XER || spr_f == SPR_LR || spr_f == SPR_CTR);

        d.dec_kind    = uop_kind_t'(orom[3:0]);
        d.dec_illegal = orom[4] | (1'b0 & unused_cls);
        d.is_store    = is_op31 ? xrom[8] : orom[5];
        d.is_lmw      = orom[6];
        d.is_stmw     = orom[7];

        if (op == 6'd18) begin
            d.writes_lr = insn[0];
        end else if (op == 6'd16) begin
            d.reads_cr   = !rd_f[4];
            d.reads_ctr  = !rd_f[2];
            d.writes_lr  = insn[0];
            d.writes_ctr = !rd_f[2];
        end else if (op == 6'd17) begin
            d.dec_kind    = insn[1] ? UOP_SC : UOP_LSU;
            d.dec_illegal = !insn[1];
        end else if (is_op19) begin
            if (x_eq_16 || x_eq_528) begin
                d.dec_kind   = UOP_BRANCH;
                d.reads_cr   = !rd_f[4];
                d.reads_lr   = x_eq_16;
                d.reads_ctr  = x_eq_528 || !rd_f[2];
                d.writes_lr  = insn[0];
                d.writes_ctr = x_eq_16 && !rd_f[2];
            end else if (x_eq_50) begin
                d.dec_kind = UOP_RFI;
                d.req_sup  = 1'b1;
            end else if (x_eq_150) begin
                d.dec_kind = UOP_SYS;
            end else if (op19_is_alu) begin
                d.dec_kind = UOP_ALU;
                d.reads_cr = 1'b1;
            end else begin
                d.dec_kind    = UOP_LSU;
                d.dec_illegal = 1'b1;
            end
        end else if (is_op59 || is_op63) begin
            d.dec_kind = UOP_FPU;
            d.reads_cr = insn[0] || (is_op63 && !is_aform_fp && xrom[18]);
            if (is_aform_fp) begin
                unique case (xo5_f)
                    5'd24, 5'd26:        d.uses_frb = 1'b1;
                    5'd25:               begin d.uses_fra = 1'b1; d.uses_frc = 1'b1; end
                    5'd18, 5'd20, 5'd21: begin d.uses_fra = 1'b1; d.uses_frb = 1'b1; end
                    default:             begin d.uses_fra = 1'b1; d.uses_frb = 1'b1; d.uses_frc = 1'b1; end
                endcase
            end else begin
                d.uses_fra = xrom[17];
                d.uses_frb = xrom[16];
            end
        end else if (is_op31) begin
            if (fast_spr) begin
                d.dec_kind   = UOP_FASTSPR;
                d.reads_lr   = x_eq_339 && (spr_f == SPR_LR);
                d.reads_ctr  = x_eq_339 && (spr_f == SPR_CTR);
                d.writes_lr  = x_eq_467 && (spr_f == SPR_LR);
                d.writes_ctr = x_eq_467 && (spr_f == SPR_CTR);
            end else if (op31_is_sys) begin
                d.dec_kind = UOP_SYS;
                if (x_eq_371) begin
                    if (spr_f != SPR_TBL_R && spr_f != SPR_TBU_R)
                        d.dec_illegal = 1'b1;
                end else if (x_eq_339) begin
                    if (spr_f[4] && spr_f != SPR_TBL_R && spr_f != SPR_TBU_R)
                        d.req_sup = 1'b1;
                end else if (x_eq_467) begin
                    if (spr_f[4])
                        d.req_sup = 1'b1;
                end else if (!xrom[19]) begin
                    d.req_sup = 1'b1;
                end
            end else if (op31_is_alu) begin
                d.dec_kind = UOP_ALU;
                d.reads_cr = xrom[14] || (x_eq_144 && (insn[19:12] != 8'hFF));
            end else begin
                d.dec_kind    = UOP_LSU;
                d.is_xform    = 1'b1;
                d.dec_illegal = !op31_is_lsu;
                d.req_sup     = x_eq_470;
            end
        end

        d.dec_serialize = ((op == 6'd17) && insn[1]) ||
                          (is_op19 && (x_eq_50 || x_eq_150)) ||
                          (is_op31 && !fast_spr && (op31_is_sys || xrom[12]));
        d.is_upd_form   = orom[8]  || (is_op31 && xrom[9]);
        d.is_fp_mem     = orom[9]  || (is_op31 && xrom[10]);
        d.req_fpu       = orom[10] || (is_op31 && xrom[10]);
        d.uses_frs      = orom[11] || (is_op31 && xrom[11]);
        d.is_str        = is_op31 && xrom[12];
        d.is_str_imm    = is_op31 && xrom[13];

        d.uses_ra = orom[12] || (ra_ne0 && orom[13]) ||
                    (is_op31 && (op31_alu_ra || (ra_ne0 && !op31_no_ra)));
        d.uses_rb = orom[14] || (is_op31 && !op31_no_rb);
        d.uses_rs = orom[15] || (is_op31 && op31_rs);
        d.touches_cr = orom[16] || (orom[17] && insn[0]) ||
                       ((op == 6'd16) && !rd_f[4]) ||
                       (is_op19 && !x_eq_50 && !x_eq_150 && (!rd_f[4] || (!x_eq_16 && !x_eq_528))) ||
                       (is_op31 && ((insn[0] && !x_eq_150) || xrom[15] || (x_eq_144 && (insn[19:12] != 8'hFF)))) ||
                       (is_op63 && (insn[0] || xrom[18]));
        return d;
    endfunction

    id_predec_t ifq_pre0;
    always_comb begin
        ifq_pre0 = predecode_insn(ifq[0].insn, ifq0_op31_q, ifq0_op_q);
    end

    wire [31:2] ifq_br_disp_w = (ifq_head_entry.insn[31:26] == 6'd18) ?
                                {{6{ifq_head_entry.insn[25]}}, ifq_head_entry.insn[25:2]} :
                                {{16{ifq_head_entry.insn[15]}}, ifq_head_entry.insn[15:2]};
    wire [31:2] ifq_br_targ_w = ifq_head_entry.insn[1] ? ifq_br_disp_w : (ifq_head_entry.pc[31:2] + ifq_br_disp_w);

    uop_kind_t id_dec_kind;
    assign id_dec_kind      = id_pre_r.dec_kind;
    wire id_dec_illegal     = !id_has_if_exc && id_pre_r.dec_illegal;
    wire id_dec_priv        = !id_has_if_exc && msr_pr && id_pre_r.req_sup;
    wire id_dec_no_fpu      = !id_has_if_exc && !msr_fp && id_pre_r.req_fpu;
    wire id_dec_serialize   = id_pre_r.dec_serialize && !(is_id_str && id_seq_active);
    wire id_uses_ra         = id_pre_r.uses_ra;
    wire id_uses_rb         = id_pre_r.uses_rb;
    wire id_uses_rs         = id_pre_r.uses_rs;
    wire id_uses_fra        = id_pre_r.uses_fra;
    wire id_uses_frb        = id_pre_r.uses_frb;
    wire id_uses_frc        = id_pre_r.uses_frc;
    wire id_uses_frs        = id_pre_r.uses_frs;
    wire id_reads_cr        = id_pre_r.reads_cr;
    wire id_touches_cr      = id_pre_r.touches_cr;
    wire id_is_op31         = (id_opcd == 6'd31);
    wire id_is_xform        = id_pre_r.is_xform;
    wire id_is_store        = id_pre_r.is_store;
    wire id_is_fp_mem       = id_pre_r.is_fp_mem;
    wire id_is_signed       = id_is_op31 ? op31_uop_q[29]    : id_op_uop_q[27];
    wire id_is_byterev      = id_is_op31 && op31_uop_q[30];
    wire id_is_lwarx        = id_is_op31 && op31_uop_q[31];
    wire id_is_stwcx        = id_is_op31 && op31_uop_q[32];
    wire id_is_dcbz         = id_is_op31 && op31_uop_q[33];
    wire id_is_dcbi         = id_is_op31 && op31_uop_q[34];
    wire id_is_dcbf         = id_is_op31 && op31_uop_q[35];
    wire id_is_dcbst        = id_is_op31 && op31_uop_q[36];
    wire id_is_icbi         = id_is_op31 && op31_uop_q[37];
    wire id_is_hint         = id_is_op31 && op31_uop_q[38];
    wire id_is_upd_form     = id_pre_r.is_upd_form;
    wire [3:0] id_lsu_size         = id_is_op31 ? op31_uop_q[28:25] : id_op_uop_q[21:18];
    wire [2:0] id_rot_op_w         = id_is_op31 ? op31_uop_q[18:16] : id_op_uop_q[24:22];
    wire       id_alu_gpr_we_w     = id_is_op31 ? op31_uop_q[19]    : id_op_uop_q[25];
    wire       id_alu_wa_is_ra_w   = id_is_op31 ? op31_uop_q[20]    : id_op_uop_q[26];
    wire       id_is_mul_div_w     = id_op_uop_q[28] || (id_is_op31 && op31_uop_q[21]);
    wire       id_is_mtcrf_mcrxr_w = id_is_op31 && op31_uop_q[22];
    wire       id_alu_cmp_1cyc_w   = id_op_uop_q[29] ||
                                     ((id_opcd == 6'd19) && op31_uop_q[39]) ||
                                     (id_is_op31 && op31_uop_q[23]);
    wire       id_alu_rc_1cyc_w    = id_op_uop_q[30] ||
                                     (id_op_uop_q[31] && id_insn[0]) ||
                                     (id_is_op31 && id_insn[0] && op31_uop_q[24]);
    wire       id_cr_nonbr_haz_w   = id_alu_cmp_1cyc_w || id_is_mtcrf_mcrxr_w ||
                                     (id_is_op31 && op31_uop_q[21] && id_insn[0]) ||
                                     (id_op_uop_q[33] && (id_insn[0] ||
                                      ((id_opcd == 6'd63) && !id_xo10[4] && (op31_uop_q[23] || (id_xo10 == 10'd64)))));
    wire _unused_id_xo5     = &{1'b0, id_xo5};

    // Integer load-with-update requiring 2nd UOP_RA_UPD micro-op
    wire id_need_2uop_upd = (id_dec_kind == UOP_LSU) && !id_pre_r.dec_illegal &&
                            !(msr_pr && id_pre_r.req_sup) && !(!msr_fp && id_pre_r.req_fpu) &&
                            !id_is_store && !id_is_fp_mem && id_is_upd_form &&
                            (id_ra != 5'd0) && (id_ra != id_rd);

    // lmw / stmw / string unified single-adder next_id_seq_ea (1-LUT6 id_seq_add_a, cin=is_id_str, zero post-adder mux)
    wire                [4:0]  id_lm_cur_reg   = id_seq_active ? id_seq_reg : id_rd;
    wire                       id_lm_do_pair   = id_seq_active && (is_id_lmw || is_id_stmw) && id_seq_pair_ok_r;
    wire                [4:0]  next_id_seq_reg = id_lm_cur_reg + (id_lm_do_pair ? 5'd2 : 5'd1);
    wire [16:2] id_lm_disp_p4_hi = {{2{id_insn[15]}}, id_insn[14:2]} + 15'd1;
    wire [31:0] id_lm_disp_p4    = {{16{id_lm_disp_p4_hi[16]}}, id_lm_disp_p4_hi[15:2], id_insn[1:0]};
    (* keep = 1 *) wire [31:0] id_seq_add_a    = id_seq_active ? id_seq_ea
                                                               : (!id_ra_is_nz ? 32'd0 : (gpr_raddr_a_phys_r[0] ? m10k_a_o : m10k_a_e));
    (* keep = 1 *) wire [31:0] id_seq_add_b    = is_id_str
        ? ((id_seq_active || id_pre_r.is_str_imm) ? 32'd0 : id_rb_m10k_only)
        : (id_seq_active ? (id_lm_do_pair ? 32'd8 : 32'd4) : id_lm_disp_p4);
    wire                [31:0] next_id_seq_ea  = id_seq_add_a + id_seq_add_b + {31'd0, is_id_str};
    wire        id_stmw_pair    = is_id_stmw && id_seq_active && id_seq_pair_ok_r;
    wire        id_eff_uses_ra = id_uses_ra && !id_seq_active;
    wire        id_eff_uses_rb = id_uses_rb && (id_dec_kind != UOP_BRANCH);

    // EX & MEM1/MEM2 hazard inspection for ID interlocks
    wire ex_is_gpr_load      = ex_valid && ex_r.is_gpr_load;
    wire m1_is_fast_gpr_ld   = m1_valid && m1_is_fast_gpr_ld_r;
    wire m1_is_slow_gpr_load = m1_valid && m1_is_slow_gpr_load_r;

    wire ex_is_fp_prod = ex_valid && ex_r.is_fp_prod;
    wire m1_is_fp_prod = m1_is_fp_prod_r;

    (* keep = 1 *) wire ex_lh_ra_a  = (ex_rd[3:1] == id_ra[3:1]);
    (* keep = 1 *) wire ex_lh_ra_b  = ex_is_gpr_load      & (ex_rd[4] == id_ra[4])      & ((ex_rd[0] == id_ra[0])      | (ex_lm_pair & id_ra[0]));
    (* keep = 1 *) wire m1_lh_ra_a  = (m1_rd[3:1] == id_ra[3:1]);
    (* keep = 1 *) wire m1_lh_ra_b  = m1_is_slow_gpr_load & (m1_rd[4] == id_ra[4])      & ((m1_rd[0] == id_ra[0])      | (m1_lm_pair & id_ra[0]));
    (* keep = 1 *) wire ex_lh_rb_a  = (ex_rd[3:1] == id_rb[3:1]);
    (* keep = 1 *) wire ex_lh_rb_b  = ex_is_gpr_load      & (ex_rd[4] == id_rb[4])      & ((ex_rd[0] == id_rb[0])      | (ex_lm_pair & id_rb[0]));
    (* keep = 1 *) wire m1_lh_rb_a  = (m1_rd[3:1] == id_rb[3:1]);
    (* keep = 1 *) wire m1_lh_rb_b  = m1_is_slow_gpr_load & (m1_rd[4] == id_rb[4])      & ((m1_rd[0] == id_rb[0])      | (m1_lm_pair & id_rb[0]));
    (* keep = 1 *) wire ex_lh_rsi_a = (ex_rd[3:1] == id_rs[3:1]);
    (* keep = 1 *) wire ex_lh_rsi_b = ex_is_gpr_load      & (ex_rd[4] == id_rs[4])      & ((ex_rd[0] == id_rs[0])      | (ex_lm_pair & id_rs[0]));
    (* keep = 1 *) wire m1_lh_rsi_a = (m1_rd[3:1] == id_rs[3:1]);
    (* keep = 1 *) wire m1_lh_rsi_b = m1_is_slow_gpr_load & (m1_rd[4] == id_rs[4])      & ((m1_rd[0] == id_rs[0])      | (m1_lm_pair & id_rs[0]));
    (* keep = 1 *) wire ex_lh_rss_a = (ex_rd[3:1] == id_seq_reg[3:1]);
    (* keep = 1 *) wire ex_lh_rss_b = ex_is_gpr_load      & (ex_rd[4] == id_seq_reg[4]) & ((ex_rd[0] == id_seq_reg[0]) | (ex_lm_pair & id_seq_reg[0]));
    (* keep = 1 *) wire m1_lh_rss_a = (m1_rd[3:1] == id_seq_reg[3:1]);
    (* keep = 1 *) wire m1_lh_rss_b = m1_is_slow_gpr_load & (m1_rd[4] == id_seq_reg[4]) & ((m1_rd[0] == id_seq_reg[0]) | (m1_lm_pair & id_seq_reg[0]));

    (* keep = 1 *) wire id_lh_ra  = id_eff_uses_ra & ((ex_lh_ra_a  & ex_lh_ra_b)  | (m1_lh_ra_a  & m1_lh_ra_b));
    (* keep = 1 *) wire id_lh_rb  = id_eff_uses_rb & ((ex_lh_rb_a  & ex_lh_rb_b)  | (m1_lh_rb_a  & m1_lh_rb_b));
    wire                id_rs_use_seq = id_seq_rs_active_r;
    (* keep = 1 *) wire id_lh_rsi = id_uses_rs & ~id_rs_use_seq & ((ex_lh_rsi_a & ex_lh_rsi_b) | (m1_lh_rsi_a & m1_lh_rsi_b));
    (* keep = 1 *) wire id_lh_rss = id_uses_rs &  id_rs_use_seq & ((ex_lh_rss_a & ex_lh_rss_b) | (m1_lh_rss_a & m1_lh_rss_b));
    wire id_gpr_load_use = !id_upd_phase && (id_lh_ra || id_lh_rb || id_lh_rsi || id_lh_rss);

    (* keep = 1 *) wire backend_busy = ex_skid_valid | ex_valid | m1_valid | mem_valid | wb_valid;
    wire m1_lsu_gpr_wr_w  = (m1_kind == UOP_LSU) && !m1_is_store && !m1_is_fp_mem &&
                            (m1_lsu_size != 4'd0) && (!m1_is_str || m1_str_wr_reg);
    wire ex_writes_id_ra  = ex_valid && (
                            ((ex_r.m1_gpr_we || ex_r.is_mul_div) && (ex_r.m1_gpr_phys == id_ra_phys)) ||
                            (ex_r.is_gpr_load && (ex_lm_pair ? (ex_rd[4:1] == id_ra[4:1]) : (ex_rd == id_ra))));
    wire m1_writes_id_ra  = m1_valid && (
                            (id_ra_phys[0] ? (m1_gpr_we_o && (m1_gpr_wa_o == id_ra_phys[5:1]))
                                           : (m1_gpr_we_e && (m1_gpr_wa_e == id_ra_phys[5:1]))) ||
                            (m1_lsu_gpr_wr_w && (m1_lm_pair ? (m1_rd[4:1] == id_ra[4:1]) : (m1_rd == id_ra))));
    wire mem_writes_id_ra = mem_valid && (id_ra_phys[0]
                            ? (mem_gpr_we_o && (mem_gpr_wa_o == id_ra_phys[5:1]))
                            : (mem_gpr_we_e && (mem_gpr_wa_e == id_ra_phys[5:1])));
    wire wb_writes_id_ra  = wb_valid && (id_ra_phys[0]
                            ? (wb_gpr_we_o && (wb_gpr_wa_o == id_ra_phys[5:1]))
                            : (wb_gpr_we_e && (wb_gpr_wa_e == id_ra_phys[5:1])));
    wire sys_rfi_inflight = (ex_valid  && (ex_kind  == UOP_SYS || ex_kind  == UOP_RFI)) ||
                            (m1_valid  && (m1_kind  == UOP_SYS || m1_kind  == UOP_RFI)) ||
                            (mem_valid && (mem_kind == UOP_SYS || mem_kind == UOP_RFI));
    wire stmw_pre_stall   = ex_skid_valid || ex_valid || m1_valid || sys_rfi_inflight ||
                            (id_ra_is_nz && (mem_writes_id_ra || wb_writes_id_ra));
    wire lmw_pre_stall    = (id_ra_is_nz && (id_ra >= id_rd))
                          ? backend_busy
                          : (ex_skid_valid || sys_rfi_inflight ||
                             (id_ra_is_nz && (ex_writes_id_ra || m1_writes_id_ra || mem_writes_id_ra || wb_writes_id_ra)));
    wire id_lm_ra_stall   = !id_seq_active && ((is_id_stmw && stmw_pre_stall) || (is_id_lmw && lmw_pre_stall));

    // Stall ID when a branch or mflr/mfctr reads LR/CTR while an older LR/CTR writer is in flight,
    // allowing ID to precompute branch targets, CTR!=1, and 1-bit BTB target match before EX
    wire id_reads_lr   = id_pre_r.reads_lr;
    wire id_reads_ctr  = id_pre_r.reads_ctr;
    wire ex_writes_lr  = ex_valid && ex_r.writes_lr;
    wire ex_writes_ctr = ex_valid && ex_r.writes_ctr;

    (* keep = 1 *) wire sel_lr_m1     = m1_valid_fwd  && m1_lr_we;
    (* keep = 1 *) wire sel_lr_m2     = mem_valid_fwd && mem_lr_we;
    (* keep = 1 *) wire sel_ctr_m1    = m1_valid_fwd  && m1_ctr_we;
    (* keep = 1 *) wire sel_ctr_m2    = mem_valid_fwd && mem_ctr_we;
    (* keep = 1 *) wire id_sel_lr_m1  = m1_valid_fwd  && m1_lr_we;
    (* keep = 1 *) wire id_sel_lr_m2  = mem_valid_fwd && mem_lr_we;
    (* keep = 1 *) wire id_sel_ctr_m1 = m1_valid_fwd  && m1_ctr_we;
    (* keep = 1 *) wire id_sel_ctr_m2 = mem_valid_fwd && mem_ctr_we;
    wire [31:0] eff_lr  = id_sel_lr_m1  ? m1_lr_val  : (id_sel_lr_m2  ? mem_lr_val  : lr);
    wire [31:0] eff_ctr = id_sel_ctr_m1 ? m1_ctr_val : (id_sel_ctr_m2 ? mem_ctr_val : ctr);
    (* keep = 1 *) wire m1_ctr_neq1_w  = (m1_ctr_val  != 32'd1);
    (* keep = 1 *) wire mem_ctr_neq1_w = (mem_ctr_val != 32'd1);
    (* keep = 1 *) wire ctr_neq1_w     = (ctr         != 32'd1);
    (* keep = 1 *) wire eff_ctr_neq1_w = sel_ctr_m1 ? m1_ctr_neq1_w : (sel_ctr_m2 ? mem_ctr_neq1_w : ctr_neq1_w);

    wire id_lr_ctr_hazard = (id_reads_lr  && (ex_skid_valid || ex_writes_lr)) ||
                            (id_reads_ctr && (ex_skid_valid || ex_writes_ctr));

    (* keep = 1 *) wire ex_f_a0 = (ex_rd[2:0] == id_ra[2:0]);
    (* keep = 1 *) wire ex_f_a1 = id_uses_fra & ex_is_fp_prod & (ex_rd[4:3] == id_ra[4:3]);
    (* keep = 1 *) wire ex_f_b0 = (ex_rd[2:0] == id_rb[2:0]);
    (* keep = 1 *) wire ex_f_b1 = id_uses_frb & ex_is_fp_prod & (ex_rd[4:3] == id_rb[4:3]);
    (* keep = 1 *) wire ex_f_c0 = (ex_rd[2:0] == id_rc_f[2:0]);
    (* keep = 1 *) wire ex_f_c1 = id_uses_frc & ex_is_fp_prod & (ex_rd[4:3] == id_rc_f[4:3]);
    (* keep = 1 *) wire ex_f_s0 = (ex_rd[2:0] == id_rs[2:0]);
    (* keep = 1 *) wire ex_f_s1 = id_uses_frs & ex_is_fp_prod & (ex_rd[4:3] == id_rs[4:3]);

    (* keep = 1 *) wire m1_f_a0 = (m1_rd[2:0] == id_ra[2:0]);
    (* keep = 1 *) wire m1_f_a1 = id_uses_fra & m1_is_fp_prod & (m1_rd[4:3] == id_ra[4:3]);
    (* keep = 1 *) wire m1_f_b0 = (m1_rd[2:0] == id_rb[2:0]);
    (* keep = 1 *) wire m1_f_b1 = id_uses_frb & m1_is_fp_prod & (m1_rd[4:3] == id_rb[4:3]);
    (* keep = 1 *) wire m1_f_c0 = (m1_rd[2:0] == id_rc_f[2:0]);
    (* keep = 1 *) wire m1_f_c1 = id_uses_frc & m1_is_fp_prod & (m1_rd[4:3] == id_rc_f[4:3]);
    (* keep = 1 *) wire m1_f_s0 = (m1_rd[2:0] == id_rs[2:0]);
    (* keep = 1 *) wire m1_f_s1 = id_uses_frs & m1_is_fp_prod & (m1_rd[4:3] == id_rs[4:3]);

    (* keep = 1 *) wire id_ex_fpr_ab = (ex_f_a0 & ex_f_a1) | (ex_f_b0 & ex_f_b1);
    (* keep = 1 *) wire id_ex_fpr_cs = (ex_f_c0 & ex_f_c1) | (ex_f_s0 & ex_f_s1);
    (* keep = 1 *) wire id_m1_fpr_ab = (m1_f_a0 & m1_f_a1) | (m1_f_b0 & m1_f_b1);
    (* keep = 1 *) wire id_m1_fpr_cs = (m1_f_c0 & m1_f_c1) | (m1_f_s0 & m1_f_s1);
    wire id_fpr_hazard = id_ex_fpr_ab | id_ex_fpr_cs | id_m1_fpr_ab | id_m1_fpr_cs;

    wire id_alu_rc_cr_hazard = id_touches_cr && (
        (ex_skid_valid && (ex_skid_r.alu_rc_1cyc_h ||
                           ((id_dec_kind != UOP_BRANCH) && ex_skid_r.cr_nonbr_haz_h))) ||
        (ex_valid      && (ex_r.alu_rc_1cyc_h      ||
                           ((id_dec_kind != UOP_BRANCH) && ex_r.cr_nonbr_haz_h)))      ||
        ((id_opcd == 6'd19) && (id_dec_kind == UOP_ALU) &&
         ((m1_valid && m1_cr_we) || (mem_valid && mem_cr_we)))
    );

    wire id_stwcx_cr_hazard = id_reads_cr && (
        (ex_skid_valid && ex_skid_r.is_stwcx) ||
        (ex_valid      && ex_is_stwcx)        ||
        (m1_valid      && m1_is_stwcx)        ||
        (mem_valid     && mem_is_stwcx)
    );
    (* keep = 1 *) wire id_clean_for_haz = id_valid && !id_has_if_exc && !id_pre_r.dec_illegal &&
                                           !(msr_pr && id_pre_r.req_sup) && (msr_fp || !id_pre_r.req_fpu);
    (* keep = 1 *) wire id_trace_stall   = id_valid && !id_seq_active && !id_upd_phase && (msr_se || msr_be) && backend_busy;
    (* keep = 1 *) wire id_haz_grp_a     = id_gpr_load_use | id_fpr_hazard | id_lm_ra_stall | id_lr_ctr_hazard;
    (* keep = 1 *) wire id_haz_grp_b     = id_alu_rc_cr_hazard | id_stwcx_cr_hazard | (backend_busy & id_dec_serialize);
    wire id_hazard_stall = id_trace_stall | (id_clean_for_haz & (id_haz_grp_a | id_haz_grp_b));

    // Multi-op continuation check (1 = ID retains id_insn for subsequent micro-op)
    wire       id_str_zero_xer = !id_seq_active && !id_pre_r.is_str_imm && (xer[6:0] == 7'd0);
    wire [7:0] id_str_init_nb  = (is_id_lswi || is_id_stswi) ? ((id_rb == 5'd0) ? 8'd32 : {3'd0, id_rb}) :
                                                               {1'b0, xer[6:0]};
    wire [7:0] id_str_cur_rem  = id_seq_active ? id_seq_bytes_rem : id_str_init_nb;

    logic id_multi_more;
    always_comb begin
        id_multi_more = 1'b0;
        if (id_valid && !id_has_if_exc && !id_dec_illegal && !id_dec_priv && !id_dec_no_fpu) begin
            if (id_need_2uop_upd && !id_upd_phase) begin
                id_multi_more = 1'b1;
            end else if (is_id_lmw || is_id_stmw) begin
                if (id_lm_do_pair)
                    id_multi_more = (id_lm_cur_reg < 5'd30);
                else
                    id_multi_more = (id_lm_cur_reg < 5'd31);
            end else if (is_id_str) begin
                id_multi_more = (id_str_cur_rem > 8'd1);
            end
        end
    end

    logic ex_wait_unit;
    wire  id_can_issue = !ex_skid_valid && !id_hazard_stall;
    assign hold_id     = id_valid && (!id_can_issue || id_multi_more);

    // Next GPR M10K read addresses pre-muxed on pure ID/ifq FFs so id_can_issue drives one final 2:1 mux
    wire [5:0] ifq_raddr_a_phys  = gpr_idx(ifq_head_entry.insn[20:16], msr_tgpr);
    wire [5:0] ifq_raddr_b_phys  = gpr_idx(ifq_head_entry.insn[15:11], msr_tgpr);
    wire [5:0] ifq_raddr_s_phys  = gpr_idx(ifq_head_entry.insn[25:21], msr_tgpr);
    wire [4:0] hold_next_rs_step = is_id_stmw ? (id_lm_cur_reg + (id_lm_do_pair ? 5'd2 : 5'd1)) :
                                   ((is_id_stswi || is_id_stswx) && ((id_seq_active ? id_seq_bidx : 2'd0) == 2'd3)) ?
                                   (id_cur_rs_arch + 5'd1) : id_cur_rs_arch;
    wire [5:0] hold_rs_step_phys = gpr_idx(hold_next_rs_step, msr_tgpr);

    (* keep = 1 *) wire [5:0] raddr_a_issue = id_multi_more ? id_ra_phys        : ifq_raddr_a_phys;
    (* keep = 1 *) wire [5:0] raddr_a_stall = id_valid      ? id_ra_phys        : ifq_raddr_a_phys;
    (* keep = 1 *) wire [5:0] raddr_b_issue = id_multi_more ? id_rb_phys        : ifq_raddr_b_phys;
    (* keep = 1 *) wire [5:0] raddr_b_stall = id_valid      ? id_rb_phys        : ifq_raddr_b_phys;
    (* keep = 1 *) wire [5:0] raddr_s_issue = id_multi_more ? hold_rs_step_phys : ifq_raddr_s_phys;
    (* keep = 1 *) wire [5:0] raddr_s_stall = id_valid      ? id_rs_phys        : ifq_raddr_s_phys;

    (* keep = 1 *) wire id_can_issue_rom    = !ex_skid_valid && !id_trace_stall &&
                                              !(id_clean_for_haz && (id_haz_grp_a || id_haz_grp_b));
    (* keep = 1 *) wire id_can_issue_op_rom = !ex_skid_valid && !id_trace_stall &&
                                              !(id_clean_for_haz && (id_haz_grp_a || id_haz_grp_b));
    (* keep = 1 *) wire id_can_issue_ifq    = !ex_skid_valid && !id_trace_stall &&
                                              !(id_clean_for_haz && (id_haz_grp_a || id_haz_grp_b));
    (* keep = 1 *) wire [9:0] xo10_raddr_issue = id_multi_more ? id_insn[10:1]  : ifq_head_entry.insn[10:1];
    (* keep = 1 *) wire [9:0] xo10_raddr_stall = id_valid      ? id_insn[10:1]  : ifq_head_entry.insn[10:1];
    (* keep = 1 *) wire [5:0] op_raddr_issue   = id_multi_more ? id_insn[31:26] : ifq_head_entry.insn[31:26];
    (* keep = 1 *) wire [5:0] op_raddr_stall   = id_valid      ? id_insn[31:26] : ifq_head_entry.insn[31:26];
    wire [9:0] next_xo10_rom_addr = id_can_issue_rom    ? xo10_raddr_issue : xo10_raddr_stall;
    wire [5:0] next_op_rom_addr   = id_can_issue_op_rom ? op_raddr_issue   : op_raddr_stall;

    wire [5:0] next_raddr_a_phys = id_can_issue ? raddr_a_issue : raddr_a_stall;
    wire [5:0] next_raddr_b_phys = id_can_issue ? raddr_b_issue : raddr_b_stall;
    wire [5:0] next_raddr_s_phys = id_can_issue ? raddr_s_issue : raddr_s_stall;

    // FPR M10Ks read directly at the ID/skid -> EX boundary (pre-muxed before stall_ex)
    (* keep = 1 *) wire [19:0] pre_fpr_idx = ex_skid_valid ? ex_skid_r.insn[25:6] : id_insn[25:6];
    (* keep = 1 *) wire pre_fra_rdw = wb_valid && wb_fpr_we && (wb_fpr_wa == pre_fpr_idx[14:10]);
    (* keep = 1 *) wire pre_frb_rdw = wb_valid && wb_fpr_we && (wb_fpr_wa == pre_fpr_idx[9:5]);
    (* keep = 1 *) wire pre_frc_rdw = wb_valid && wb_fpr_we && (wb_fpr_wa == pre_fpr_idx[4:0]);
    (* keep = 1 *) wire pre_frs_rdw = wb_valid && wb_fpr_we && (wb_fpr_wa == pre_fpr_idx[19:15]);
    wire [19:0] next_ex_fpr_idx = stall_ex ? {ex_frs, ex_fra, ex_frb, ex_frc} : pre_fpr_idx;
    wire  [4:0] next_fraddr_a   = next_ex_fpr_idx[14:10];
    wire  [4:0] next_fraddr_b   = next_ex_fpr_idx[9:5];
    wire  [4:0] next_fraddr_c   = next_ex_fpr_idx[4:0];
    wire  [4:0] next_fraddr_s   = next_ex_fpr_idx[19:15];
    wire  [2:0] pre_ex_rot_op   = ex_skid_valid ? ex_skid_r.rot_op : id_rot_op_w;
    wire [14:0] pre_ex_m15      = ex_skid_valid ? ex_skid_r.insn[15:1] : id_insn[15:1];
    wire  [9:0] pre_ex_mask_idx = (pre_ex_rot_op == 3'd7) ? {pre_ex_m15[14:10], 5'd31} : pre_ex_m15[9:0];
    logic       stall_ex_load;
    logic [9:0] ex_rot_mask_idx_r;
    wire  [9:0] eff_rot_mask_idx = stall_ex_load ? pre_ex_mask_idx : ex_rot_mask_idx_r;

    generate
        if (!EXT_DECODE_ROMS) begin : g_local_decode_roms
            (* ramstyle = "M10K" *) logic [39:0] op31_uop_rom [0:1023];
            (* ramstyle = "M10K" *) logic [31:0] rot_mask_rom [0:1023];
            initial begin
                for (int i = 0; i < 1024; i++) begin
                    op31_uop_rom[i] = build_op31_uop_entry(10'(i));
                    rot_mask_rom[i] = ppc_mask32(5'(i >> 5), 5'(i & 31));
                end
            end
            always_ff @(posedge clk) begin
                op31_uop_q    <= op31_uop_rom[next_xo10_rom_addr];
                ex_rot_mask_q <= rot_mask_rom[eff_rot_mask_idx];
            end
            assign ext_op31_uop_addr = 10'd0;
            assign ext_rot_mask_addr = 10'd0;
        end else begin : g_ext_decode_roms
            assign ext_op31_uop_addr = next_xo10_rom_addr;
            assign ext_rot_mask_addr = eff_rot_mask_idx;
            assign op31_uop_q        = ext_op31_uop_q;
            assign ex_rot_mask_q     = ext_rot_mask_q;
        end
    endgenerate

    // Reset-free synchronous M10K GPR & FPR reads and writes
    always_ff @(posedge clk) begin
        if (stall_ex_load)
            ex_rot_mask_idx_r <= pre_ex_mask_idx;
        if (wb_valid && wb_gpr_we_e) begin
            gpr_ram_a_e[wb_gpr_wa_e] <= wb_gpr_wd_e;
            gpr_ram_b_e[wb_gpr_wa_e] <= wb_gpr_wd_e;
            gpr_ram_s_e[wb_gpr_wa_e] <= wb_gpr_wd_e;
        end
        if (wb_valid && wb_gpr_we_o) begin
            gpr_ram_a_o[wb_gpr_wa_o] <= wb_gpr_wd_o;
            gpr_ram_b_o[wb_gpr_wa_o] <= wb_gpr_wd_o;
            gpr_ram_s_o[wb_gpr_wa_o] <= wb_gpr_wd_o;
        end
        id_op_uop_q  <= id_op_uop_rom[next_op_rom_addr];
        gpr_ra_e_raw <= gpr_ram_a_e[next_raddr_a_phys[5:1]];
        gpr_ra_o_raw <= gpr_ram_a_o[next_raddr_a_phys[5:1]];
        gpr_rb_e_raw <= gpr_ram_b_e[next_raddr_b_phys[5:1]];
        gpr_rb_o_raw <= gpr_ram_b_o[next_raddr_b_phys[5:1]];
        gpr_rs_e_raw <= gpr_ram_s_e[next_raddr_s_phys[5:1]];
        gpr_rs_o_raw <= gpr_ram_s_o[next_raddr_s_phys[5:1]];

        if (wb_valid && wb_fpr_we) begin
            fpr_ram_a[wb_fpr_wa] <= wb_fpr_wdata;
            fpr_ram_b[wb_fpr_wa] <= wb_fpr_wdata;
            fpr_ram_c[wb_fpr_wa] <= wb_fpr_wdata;
            fpr_ram_s[wb_fpr_wa] <= wb_fpr_wdata;
        end
        fpr_a_raw <= fpr_ram_a[next_fraddr_a];
        fpr_b_raw <= fpr_ram_b[next_fraddr_b];
        fpr_c_raw <= fpr_ram_c[next_fraddr_c];
        fpr_s_raw <= fpr_ram_s[next_fraddr_s];
    end

    // Stage 4: EX (2-LUT6 Pre-Registered MEM1/MEM2/WB->EX Forwarding Muxes, ALU, FPU, Branch/BTB, VIPT D$ Prime)
    wire        mem_on_split_beat0;

    (* keep = 1 *) wire [15:0] ex_ra_wbs_lo = ex_ra_wbs_sel[1]    ? (ex_ra_wbs_sel[0]    ? m2_slow_ld_wd_r[15:0]  : wb_gpr_wd_o[15:0])
                                                                  : (ex_ra_wbs_sel[0]    ? wb_gpr_wd_e[15:0]      : ex_ra_val[15:0]);
    (* keep = 1 *) wire [15:0] ex_ra_wbs_hi = ex_ra_wbs_sel_hi[1] ? (ex_ra_wbs_sel_hi[0] ? m2_slow_ld_wd_r[31:16] : wb_gpr_wd_o[31:16])
                                                                  : (ex_ra_wbs_sel_hi[0] ? wb_gpr_wd_e[31:16]     : ex_ra_val[31:16]);
    wire [31:0] fwd_ex_ra = {
        ex_ra_sel_m1_hi ? m1_gpr_wd[31:16] : (ex_ra_sel_m2_hi ? mem_gpr_wd[31:16] : ex_ra_wbs_hi),
        ex_ra_sel_m1    ? m1_gpr_wd[15:0]  : (ex_ra_sel_m2    ? mem_gpr_wd[15:0]  : ex_ra_wbs_lo)
    };

    (* keep = 1 *) wire [15:0] ex_rb_wbs_lo = ex_rb_wbs_sel[1]    ? (ex_rb_wbs_sel[0]    ? m2_slow_ld_wd_r[15:0]  : wb_gpr_wd_o[15:0])
                                                                  : (ex_rb_wbs_sel[0]    ? wb_gpr_wd_e[15:0]      : ex_rb_val[15:0]);
    (* keep = 1 *) wire [15:0] ex_rb_wbs_hi = ex_rb_wbs_sel_hi[1] ? (ex_rb_wbs_sel_hi[0] ? m2_slow_ld_wd_r[31:16] : wb_gpr_wd_o[31:16])
                                                                  : (ex_rb_wbs_sel_hi[0] ? wb_gpr_wd_e[31:16]     : ex_rb_val[31:16]);
    wire [31:0] fwd_ex_rb = {
        ex_rb_sel_m1_hi ? m1_gpr_wd[31:16] : (ex_rb_sel_m2_hi ? mem_gpr_wd[31:16] : ex_rb_wbs_hi),
        ex_rb_sel_m1    ? m1_gpr_wd[15:0]  : (ex_rb_sel_m2    ? mem_gpr_wd[15:0]  : ex_rb_wbs_lo)
    };
    (* keep = 1 *) wire  [5:0] ex_rb_wbs_sh      = ex_rb_wbs_sel[1] ? (ex_rb_wbs_sel[0] ? m2_slow_ld_wd_r[5:0] : wb_gpr_wd_o[5:0])
                                                                    : (ex_rb_wbs_sel[0] ? wb_gpr_wd_e[5:0]     : ex_rb_val[5:0]);
    (* keep = 1 *) wire  [5:0] fwd_ex_rb_mask_sh = ex_rb_sel_m1 ? m1_gpr_wd[5:0] : (ex_rb_sel_m2 ? mem_gpr_wd[5:0] : ex_rb_wbs_sh);
    wire                 [5:0] fwd_ex_rb_sh      = {1'b0, fwd_ex_rb_mask_sh[4:0]};

    (* keep = 1 *) wire [16:0] ex_dtlb_ra_wbs_lo = ex_dmmu_ra_wbs[1] ? (ex_dmmu_ra_wbs[0] ? m2_slow_ld_wd_r[16:0] : wb_dtlb_wd_o[16:0])
                                                                     : (ex_dmmu_ra_wbs[0] ? wb_dtlb_wd_e[16:0]    : ex_ra_val[16:0]);
    (* keep = 1 *) wire [16:0] ex_dtlb_rb_wbs_lo = ex_dmmu_rb_wbs[1] ? (ex_dmmu_rb_wbs[0] ? m2_slow_ld_wd_r[16:0] : wb_dtlb_wd_o[16:0])
                                                                     : (ex_dmmu_rb_wbs[0] ? wb_dtlb_wd_e[16:0]    : ex_rb_val[16:0]);
    (* keep = 1 *) wire [16:0] ex_dtlb_ra17 = ex_dmmu_ra_m1 ? m1_gpr_wd[16:0] : (ex_dmmu_ra_m2 ? mem_gpr_wd[16:0] : ex_dtlb_ra_wbs_lo);
    (* keep = 1 *) wire [16:0] ex_dtlb_rb17 = ex_dmmu_rb_m1 ? m1_gpr_wd[16:0] : (ex_dmmu_rb_m2 ? mem_gpr_wd[16:0] : ex_dtlb_rb_wbs_lo);

    (* keep = 1 *) wire [16:0] ex_dmmu_ra_wbs_lo = ex_dmmu_ra_wbs[1]    ? (ex_dmmu_ra_wbs[0]    ? m2_slow_ld_wd_r[16:0]  : wb_dtlb_wd_o[16:0])
                                                                        : (ex_dmmu_ra_wbs[0]    ? wb_dtlb_wd_e[16:0]     : ex_ra_val[16:0]);
    (* keep = 1 *) wire [31:17] ex_dmmu_ra_wbs_h = ex_dmmu_ra_wbs_hi[1] ? (ex_dmmu_ra_wbs_hi[0] ? m2_slow_ld_wd_r[31:17] : wb_dtlb_wd_o[31:17])
                                                                        : (ex_dmmu_ra_wbs_hi[0] ? wb_dtlb_wd_e[31:17]    : ex_ra_val[31:17]);
    (* keep = 1 *) wire [16:0] ex_dmmu_rb_wbs_lo = ex_dmmu_rb_wbs[1]    ? (ex_dmmu_rb_wbs[0]    ? m2_slow_ld_wd_r[16:0]  : wb_dtlb_wd_o[16:0])
                                                                        : (ex_dmmu_rb_wbs[0]    ? wb_dtlb_wd_e[16:0]     : ex_rb_val[16:0]);
    (* keep = 1 *) wire [31:17] ex_dmmu_rb_wbs_h = ex_dmmu_rb_wbs_hi[1] ? (ex_dmmu_rb_wbs_hi[0] ? m2_slow_ld_wd_r[31:17] : wb_dtlb_wd_o[31:17])
                                                                        : (ex_dmmu_rb_wbs_hi[0] ? wb_dtlb_wd_e[31:17]    : ex_rb_val[31:17]);
    (* keep = 1 *) wire [31:0] ex_dmmu_ra32 = {
        ex_dmmu_ra_m1_hi ? m1_gpr_wd[31:17] : (ex_dmmu_ra_m2_hi ? mem_gpr_wd[31:17] : ex_dmmu_ra_wbs_h),
        ex_dmmu_ra_m1    ? m1_gpr_wd[16:0]  : (ex_dmmu_ra_m2    ? mem_gpr_wd[16:0]  : ex_dmmu_ra_wbs_lo)
    };
    (* keep = 1 *) wire [31:0] ex_dmmu_rb32_agu = {
        ex_dmmu_rb_m1_hi ? m1_gpr_wd[31:17] : (ex_dmmu_rb_m2_hi ? mem_gpr_wd[31:17] : ex_dmmu_rb_wbs_h),
        ex_dmmu_rb_m1    ? m1_gpr_wd[16:0]  : (ex_dmmu_rb_m2    ? mem_gpr_wd[16:0]  : ex_dmmu_rb_wbs_lo)
    };
    (* keep = 1 *) wire [31:28] ex_sr_ra_wbs4 = ex_dmmu_ra_wbs_hi[1] ? (ex_dmmu_ra_wbs_hi[0] ? m2_slow_ld_sr_r[31:28] : wb_dtlb_wd_o[31:28])
                                                                     : (ex_dmmu_ra_wbs_hi[0] ? wb_dtlb_wd_e[31:28]    : ex_ra_val[31:28]);
    (* keep = 1 *) wire [31:28] ex_sr_rb_wbs4 = ex_dmmu_rb_wbs_hi[1] ? (ex_dmmu_rb_wbs_hi[0] ? m2_slow_ld_sr_r[31:28] : wb_dtlb_wd_o[31:28])
                                                                     : (ex_dmmu_rb_wbs_hi[0] ? wb_dtlb_wd_e[31:28]    : ex_rb_val[31:28]);

    (* keep = 1 *) wire [15:0] ex_rs_wbs_lo     = ex_rs_wbs_sel[1]     ? (ex_rs_wbs_sel[0]     ? m2_slow_ld_wd_r[15:0]  : wb_gpr_wd_o[15:0])
                                                                       : (ex_rs_wbs_sel[0]     ? wb_gpr_wd_e[15:0]      : ex_rs_val[15:0]);
    (* keep = 1 *) wire [15:0] ex_rs_wbs_hi     = ex_rs_wbs_sel_hi[1]  ? (ex_rs_wbs_sel_hi[0]  ? m2_slow_ld_wd_r[31:16] : wb_gpr_wd_o[31:16])
                                                                       : (ex_rs_wbs_sel_hi[0]  ? wb_gpr_wd_e[31:16]     : ex_rs_val[31:16]);
    (* keep = 1 *) wire [15:0] ex_rs_wbs_alu_lo = ex_rs_wbs_sel_alo[1] ? (ex_rs_wbs_sel_alo[0] ? m2_slow_ld_wd_r[15:0]  : wb_gpr_wd_o[15:0])
                                                                       : (ex_rs_wbs_sel_alo[0] ? wb_gpr_wd_e[15:0]      : ex_rs_val[15:0]);
    (* keep = 1 *) wire [15:0] ex_rs_wbs_alu_hi = ex_rs_wbs_sel_ahi[1] ? (ex_rs_wbs_sel_ahi[0] ? m2_slow_ld_wd_r[31:16] : wb_gpr_wd_o[31:16])
                                                                       : (ex_rs_wbs_sel_ahi[0] ? wb_gpr_wd_e[31:16]     : ex_rs_val[31:16]);
    wire [31:0] fwd_ex_rs = {
        ex_rs_sel_m1_hi ? m1_gpr_wd[31:16] : (ex_rs_sel_m2_hi ? mem_gpr_wd[31:16] : ex_rs_wbs_hi),
        ex_rs_sel_m1    ? m1_gpr_wd[15:0]  : (ex_rs_sel_m2    ? mem_gpr_wd[15:0]  : ex_rs_wbs_lo)
    };
    (* keep = 1 *) wire [31:0] alu_rs_in = {
        ex_rs_sel_m1_ahi ? m1_gpr_wd[31:16] : (ex_rs_sel_m2_ahi ? mem_gpr_wd[31:16] : ex_rs_wbs_alu_hi),
        ex_rs_sel_m1_alo ? m1_gpr_wd[15:0]  : (ex_rs_sel_m2_alo ? mem_gpr_wd[15:0]  : ex_rs_wbs_alu_lo)
    };

    (* keep = 1 *) wire sel_fra_wb  = wb_valid && wb_fpr_we && (wb_fpr_wa == ex_fra);
    (* keep = 1 *) wire sel_frb_wb  = wb_valid && wb_fpr_we && (wb_fpr_wa == ex_frb);
    (* keep = 1 *) wire sel_frc_wb  = wb_valid && wb_fpr_we && (wb_fpr_wa == ex_frc);
    (* keep = 1 *) wire sel_frs_wb      = wb_valid && wb_fpr_we && (wb_fpr_wa == ex_frs);
    (* keep = 1 *) wire sel_frs_wb_exp  = wb_valid && wb_fpr_we && (wb_fpr_wa == ex_frs);

    wire [63:0] fwd_ex_fra = {sel_fra_wb ? wb_fpr_wdata[63:32] : (ex_fra_sel_rdw_hi_r ? fpr_rdw_data[63:32] : fpr_a_raw[63:32]),
                              sel_fra_wb ? wb_fpr_wdata[31:0]  : (ex_fra_sel_rdw_r    ? fpr_rdw_data[31:0]  : fpr_a_raw[31:0])};
    wire [63:0] fwd_ex_frb = {sel_frb_wb ? wb_fpr_wdata[63:32] : (ex_frb_sel_rdw_hi_r ? fpr_rdw_data[63:32] : fpr_b_raw[63:32]),
                              sel_frb_wb ? wb_fpr_wdata[31:0]  : (ex_frb_sel_rdw_r    ? fpr_rdw_data[31:0]  : fpr_b_raw[31:0])};
    wire [63:0] fwd_ex_frc = {sel_frc_wb ? wb_fpr_wdata[63:32] : (ex_frc_sel_rdw_hi_r ? fpr_rdw_data[63:32] : fpr_c_raw[63:32]),
                              sel_frc_wb ? wb_fpr_wdata[31:0]  : (ex_frc_sel_rdw_r    ? fpr_rdw_data[31:0]  : fpr_c_raw[31:0])};
    wire [63:0] fwd_ex_frs = {sel_frs_wb ? wb_fpr_wdata[63:32] : (ex_frs_sel_rdw_hi_r ? fpr_rdw_data[63:32] : fpr_s_raw[63:32]),
                              sel_frs_wb ? wb_fpr_wdata[31:0]  : (ex_frs_sel_rdw_r    ? fpr_rdw_data[31:0]  : fpr_s_raw[31:0])};

    // Non-branch CR consumers stall 1 cycle in ID behind EX CR writers; branches still forward cr_b_m1 in 0 stalls
    wire [31:0] fwd_ex_cr    = (mem_valid_fwd && mem_cr_we) ? mem_cr_val : cr;
    wire [31:0] fwd_ex_xer   = (m1_valid_fwd  && m1_xer_we)    ? m1_xer_val    :
                               ((mem_valid_fwd && mem_xer_we)   ? mem_xer_val   : xer);
    wire [31:0] fwd_ex_lr    = eff_lr;
    wire [31:0] fwd_ex_ctr   = eff_ctr;
    wire [31:0] fwd_ex_fpscr = (m1_valid_fwd  && m1_fpscr_we)  ? m1_fpscr_val  :
                               ((mem_valid_fwd && mem_fpscr_we) ? mem_fpscr_val : fpscr);

    // Hold off starting multi-cycle Mul/Div/FPU while an older MEM1/MEM2 instruction may redirect/fault
    // (id_trace_stall guarantees EX..MEM2 are empty whenever trace_exc_pend_r is asserted)
    wire                async_irq_ready = soft_rst_pending || (msr_ee && (smi_irq_r || ext_irq_r || dec_pending));
    (* keep = 1 *) wire ex_mc_irq_dbg   = msr_se || msr_be || soft_rst_pending || (msr_ee && (smi_irq_r || ext_irq_r));
    (* keep = 1 *) wire ex_mc_hold_b    = (m1_valid || mem_valid) && (ex_mc_irq_dbg || (msr_ee && dec_pending));
    wire                ex_mc_holdoff   = m1_br_redir_r || m1_may_redir_r || m2_may_redir_r || ex_mc_hold_b;

    // Integer ALU & multi-cycle Mul/Div
    wire ex_is_mul_div = ex_r.is_mul_div;

    wire alu_start = ex_valid && (ex_kind == UOP_ALU) && !ex_has_if_exc &&
                     (!ex_is_mul_div || (!ex_hold_done_r && !ex_mc_holdoff && !ex_alu_started));

    logic        alu_valid_u, alu_mul_div_done, alu_busy, alu_is_op_u, alu_trap;
    logic        alu_trap_lt_s, alu_trap_lt_u, alu_trap_eq_hi, alu_trap_eq_lo;
    logic        alu_gpr_we_u, alu_cr_we_u, alu_rc_1cyc_u, alu_next_so_1cyc, alu_cmp_1cyc_u, alu_xer_we_u;
    logic        alu_xer_we_1cyc, alu_add_ca_1cyc, alu_sraw_rb_ca_1cyc, alu_srawi_ca_1cyc;
    logic  [3:0] alu_cmp_cr4;
    logic  [4:0] alu_gpr_wa_u;
    logic [31:0] alu_gpr_wdata_u, alu_cr_out_u, alu_xer_out_u;
    logic [31:0] alu_gpr_wdata_1cyc, alu_rot_wdata_1cyc, alu_rot_raw_1cyc, alu_rot_mask_1cyc, alu_rot_fill_1cyc, alu_non_rot_wdata_1cyc;
    logic [31:0] alu_add_wdata_1cyc, alu_misc_wdata_1cyc, alu_cr_explicit_out, alu_xer_out_1cyc;
    logic        alu_mc_gpr_we, alu_mc_cr_we, alu_mc_xer_we;
    logic  [4:0] alu_mc_gpr_wa;
    logic [31:0] alu_mc_gpr_wdata, alu_mc_cr_out, alu_mc_xer_out;

    ppc603e_alu u_alu (
        .clk                  (clk),
        .rst                  (core_rst_sub),
        .start                (alu_start),
        .rot_op_in            (ex_r.rot_op),
        .rot_imm_sh_in        (ex_r.rot_imm_sh),
        .rot_use_rb_in        (ex_r.rot_use_rb),
        .rot_neg_rb_in        (ex_r.rot_neg_rb),
        .alu_lut4_in          (ex_r.alu_lut4),
        .alu_log_bmode_in     (ex_r.alu_log_bmode),
        .alu_nrot_sel_in      (ex_r.alu_nrot_sel),
        .alu_ca_mode_in       (ex_r.alu_ca_mode),
        .alu_add_a_inv_in     (ex_r.alu_add_a_inv),
        .alu_add_a_zero_in    (ex_r.alu_add_a_zero),
        .alu_add_use_rb_in    (ex_r.alu_add_use_rb),
        .alu_add_bmode_in     (ex_r.alu_add_bmode),
        .alu_add_cin_mode_in  (ex_r.alu_add_cin_mode),
        .alu_is_srawi_in      (ex_r.alu_is_srawi),
        .rot_mask_in          (ex_rot_mask_q),
        .insn                 (ex_insn),
        .ra_val               (fwd_ex_ra),
        .rb_val               (fwd_ex_rb),
        .rb_sh_in             (fwd_ex_rb_sh),
        .rb_mask_sh_in        (fwd_ex_rb_mask_sh),
        .rs_val               (alu_rs_in),
        .cr_in                (fwd_ex_cr),
        .arch_cr_in           (cr),
        .xer_in               (fwd_ex_xer),
        .valid                (alu_valid_u),
        .mul_div_done         (alu_mul_div_done),
        .busy                 (alu_busy),
        .is_alu_op            (alu_is_op_u),
        .trap_taken           (alu_trap),
        .trap_lt_s            (alu_trap_lt_s),
        .trap_lt_u            (alu_trap_lt_u),
        .trap_eq_hi           (alu_trap_eq_hi),
        .trap_eq_lo           (alu_trap_eq_lo),
        .gpr_we               (alu_gpr_we_u),
        .gpr_wa               (alu_gpr_wa_u),
        .gpr_wdata            (alu_gpr_wdata_u),
        .cr_we                (alu_cr_we_u),
        .cr_out               (alu_cr_out_u),
        .rc_1cyc              (alu_rc_1cyc_u),
        .next_so_1cyc         (alu_next_so_1cyc),
        .cmp_1cyc             (alu_cmp_1cyc_u),
        .cmp_cr4              (alu_cmp_cr4),
        .xer_we               (alu_xer_we_u),
        .xer_out              (alu_xer_out_u),
        .gpr_wdata_1cyc       (alu_gpr_wdata_1cyc),
        .rot_wdata_1cyc       (alu_rot_wdata_1cyc),
        .rot_raw_1cyc         (alu_rot_raw_1cyc),
        .rot_mask_1cyc        (alu_rot_mask_1cyc),
        .rot_fill_1cyc        (alu_rot_fill_1cyc),
        .non_rot_wdata_1cyc   (alu_non_rot_wdata_1cyc),
        .add_wdata_1cyc       (alu_add_wdata_1cyc),
        .misc_wdata_1cyc      (alu_misc_wdata_1cyc),
        .cr_explicit_out      (alu_cr_explicit_out),
        .xer_we_1cyc          (alu_xer_we_1cyc),
        .xer_out_1cyc         (alu_xer_out_1cyc),
        .add_ca_1cyc          (alu_add_ca_1cyc),
        .sraw_rb_ca_1cyc      (alu_sraw_rb_ca_1cyc),
        .srawi_ca_1cyc        (alu_srawi_ca_1cyc),
        .mc_gpr_we            (alu_mc_gpr_we),
        .mc_gpr_wa            (alu_mc_gpr_wa),
        .mc_gpr_wdata         (alu_mc_gpr_wdata),
        .mc_cr_we             (alu_mc_cr_we),
        .mc_cr_out            (alu_mc_cr_out),
        .mc_xer_we            (alu_mc_xer_we),
        .mc_xer_out           (alu_mc_xer_out)
    );

    // IEEE-754 FPU (internal or external shared)
    wire fpu_want       = ex_fpu_want_r;
    wire fpu_start      = fpu_want && !ex_mc_holdoff;
    wire fpu_launch_ack = INTERNAL_FPU ? 1'b1 : ext_fpu_ack;

    logic        fpu_is_op_u, fpu_busy, fpu_valid;
    logic        fpu_fpr_we, fpu_fpscr_we, fpu_cr_we;
    logic  [4:0] fpu_fpr_wa;
    logic [63:0] fpu_fpr_wdata;
    logic [31:0] fpu_fpscr_out, fpu_cr_out;

    wire _unused_unit_flags = &{1'b0, dc_done, alu_is_op_u, alu_busy, alu_trap, fpu_is_op_u, fpu_busy, ext_fpu_ack,
                                alu_valid_u, alu_gpr_we_u, alu_gpr_wa_u, alu_gpr_wdata_u,
                                alu_gpr_wdata_1cyc, alu_rot_wdata_1cyc, alu_non_rot_wdata_1cyc, alu_xer_out_1cyc[XER_CA_BIT],
                                alu_cr_we_u, alu_cr_out_u, alu_rc_1cyc_u, alu_cmp_1cyc_u,
                                alu_xer_we_u, alu_xer_out_u, alu_mc_gpr_we, alu_mc_gpr_wa, fpu_fpr_wa,
                                ex_r.ra_phys, ex_r.rb_phys, ex_r.rs_phys, ex_r.no_ra_fwd, ex_r.no_rb_fwd,
                                ex_ra[4], if_wimg[3], if_wimg[1:0], d_wimg[3], d_wimg[1:0]};

    generate
        if (INTERNAL_FPU) begin : g_int_fpu
            ppc603e_fpu #(
                .TRUST_START (1'b1)
            ) u_fpu (
                .clk       (clk),
                .rst       (core_rst_sub),
                .start     (fpu_start),
                .insn      (ex_insn),
                .fra       (fwd_ex_fra),
                .frb       (fwd_ex_frb),
                .frc       (fwd_ex_frc),
                .fpscr_in  (fwd_ex_fpscr),
                .cr_in     (fwd_ex_cr),
                .is_fpu_op (fpu_is_op_u),
                .busy      (fpu_busy),
                .valid     (fpu_valid),
                .fpr_we    (fpu_fpr_we),
                .fpr_wa    (fpu_fpr_wa),
                .fpr_wdata (fpu_fpr_wdata),
                .fpscr_we  (fpu_fpscr_we),
                .fpscr_out (fpu_fpscr_out),
                .cr_we     (fpu_cr_we),
                .cr_out    (fpu_cr_out)
            );
            assign ext_fpu_want     = 1'b0;
            assign ext_fpu_start    = 1'b0;
            assign ext_fpu_insn     = 32'd0;
            assign ext_fpu_fra      = 64'd0;
            assign ext_fpu_frb      = 64'd0;
            assign ext_fpu_frc      = 64'd0;
            assign ext_fpu_fpscr_in = 32'd0;
            assign ext_fpu_cr_in    = 32'd0;
        end else begin : g_ext_fpu
            assign ext_fpu_want     = fpu_want;
            assign ext_fpu_start    = fpu_start;
            assign ext_fpu_insn     = ex_insn;
            assign ext_fpu_fra      = fwd_ex_fra;
            assign ext_fpu_frb      = fwd_ex_frb;
            assign ext_fpu_frc      = fwd_ex_frc;
            assign ext_fpu_fpscr_in = fwd_ex_fpscr;
            assign ext_fpu_cr_in    = fwd_ex_cr;
            assign fpu_is_op_u      = ext_fpu_is_op;
            assign fpu_busy         = ext_fpu_busy;
            assign fpu_valid        = ext_fpu_valid;
            assign fpu_fpr_we       = ext_fpu_fpr_we;
            assign fpu_fpr_wa       = ext_fpu_fpr_wa;
            assign fpu_fpr_wdata    = ext_fpu_fpr_wdata;
            assign fpu_fpscr_we     = ext_fpu_fpscr_we;
            assign fpu_fpscr_out    = ext_fpu_fpscr_out;
            assign fpu_cr_we        = ext_fpu_cr_we;
            assign fpu_cr_out       = ext_fpu_cr_out;
        end
    endgenerate

    wire ex_wait_unit_raw = ex_valid && !ex_hold_done_r &&
                            ((ex_r.wait_alu_op && !alu_mul_div_done) || (ex_r.wait_fpu_op && !fpu_valid));
    assign ex_wait_unit = ex_wait_unit_raw;

    assign stall_ex = stall_mem_ex0 || ex_wait_unit_raw;
    (* keep = 1 *)              wire stall_ex_unit     = stall_mem_ex_u || ex_wait_unit_raw;
    (* keep = 1, maxfan = 48 *) wire stall_ex_load_k   = !(stall_mem_ex0 || ex_wait_unit_raw);
    assign stall_ex_load = stall_ex_load_k;
    (* keep = 1, maxfan = 24 *) wire stall_ex_load_fwd = !(stall_mem_ex1 || ex_wait_unit_raw);

    // Fast AGU Effective Address Adder & VIPT D$ M10K Read Launch (stmw pairs always set ex_ea_use_override=1)
    wire [31:0] ex_calc_ea    = fwd_ex_ra + fwd_ex_rb;
    wire [31:0] ex_ea         = ex_ea_use_override ? ex_ra_val : ex_calc_ea;

    (* keep = 1, maxfan = 16 *) wire mem_on_split_beat0_k = mem_valid && m2_is_split_lsu_r && !mem_split_phase;
    (* keep = 1, maxfan = 16 *) wire m2_split_xlat_cyc_k  = mem_valid && mem_split_phase && !m2_split_dmmu_rdy_r;
    assign mem_on_split_beat0 = mem_on_split_beat0_k;
    assign m2_split_xlat_cyc  = m2_split_xlat_cyc_k;

    (* dont_merge *) logic m2_pre_snoop_hit_r;
    wire [6:0] snp_cmp_set = (!stall_mem_dc && !m2_split_xlat_cyc) ? m1_ea[11:5] :
                             (m2_split_xlat_cyc ? mem_mmu_ea[11:5] : m2_ea_set_r);
    always_ff @(posedge clk) begin
        m2_pre_snoop_hit_r <= !core_rst_sub && snoop_pre_valid && (snoop_pre_set == snp_cmp_set);
    end
    assign m2_pre_snoop_hit = m2_pre_snoop_hit_r;
    wire [31:0] mem_ea_split1      = {mem_mmu_ea[31:3] + 29'd1, 3'b000};
    wire        m1_is_lsu_op       = m1_valid && (m1_kind == UOP_LSU) && !m1_has_if_exc &&
                                     !m1_exc_illegal && !m1_exc_priv && !m1_exc_no_fpu;
    wire        m1_needs_dc        = m1_needs_dc_r;

    wire [31:0] pre_ea_non_agu     = mem_on_split_beat0 ? mem_ea_split1 :
                                     (m2_split_xlat_cyc ? m1_ea         : ex_ra_val);
    wire        pre_ea_use_non_agu = mem_on_split_beat0 || m2_split_xlat_cyc || ex_ea_use_override;

    assign dc_idx_en = 1'b1;
    assign dc_idx_ea = dmmu_pre_ea[11:3];

    // Format 64-bit unshifted store value & coarse 4-bit-step stfs subnormal shift in EX; 2-bit fine shift runs in MEM1
    // (897 & 5'h1F == 1, and when 874 <= exp11 <= 896, sh[4:2] is strictly in 0..5)
    wire [10:0] ex_frs_exp11  = fwd_ex_frs[62:52];
    wire        ex_stfs_zero  = (ex_frs_exp11 < 11'd874);
    wire        ex_stfs_sub   = (ex_frs_exp11 >= 11'd874) && (ex_frs_exp11 <= 11'd896);
    wire        ex_stfs_inf   = (ex_frs_exp11 >= 11'd1151) && (ex_frs_exp11 != 11'h7FF);
    wire [4:0]  stfs_sh_wb_w  = 5'd1 - wb_fpr_wdata[56:52];
    wire [4:0]  stfs_sh_rdw_w = 5'd1 - fpr_rdw_data[56:52];
    wire [4:0]  stfs_sh_raw_w = 5'd1 - fpr_s_raw[56:52];
    (* keep = 1 *) wire [4:0] ex_stfs_sh = sel_frs_wb_exp
        ? stfs_sh_wb_w
        : (ex_frs_sel_rdw_hi_r ? stfs_sh_rdw_w : stfs_sh_raw_w);
    (* keep = 1 *) logic [23:0] ex_stfs_m24;
    always_comb begin
        unique case (ex_stfs_sh[4:2])
            3'd0:    ex_stfs_m24 = {1'b1, fwd_ex_frs[51:29]};
            3'd1:    ex_stfs_m24 = {5'b0_0001, fwd_ex_frs[51:33]};
            3'd2:    ex_stfs_m24 = {9'b0_0000_0001, fwd_ex_frs[51:37]};
            3'd3:    ex_stfs_m24 = {13'b0_0000_0000_0001, fwd_ex_frs[51:41]};
            3'd4:    ex_stfs_m24 = {17'b0_0000_0000_0000_0001, fwd_ex_frs[51:45]};
            default: ex_stfs_m24 = {21'b0_0000_0000_0000_0000_0001, fwd_ex_frs[51:49]};
        endcase
    end
    wire        ex_is_stfiwx  = (ex_xo10 == 10'd983) && (ex_insn[31:26] == 6'd31);
    wire  [7:0] ex_str_sbyte  = fwd_ex_rs[{3'd0, (2'd3 - ex_str_bidx)}*8 +: 8];
    (* keep = 1 *) logic [31:0] ex_rs_store_lo;
    always_comb begin
        if (ex_is_str) begin
            ex_rs_store_lo = {fwd_ex_rs[31:8], ex_str_sbyte};
        end else if (ex_is_byterev) begin
            ex_rs_store_lo = ex_lsu_size[1] ? {fwd_ex_rs[31:16], bswap16(fwd_ex_rs[15:0])} : bswap32(fwd_ex_rs);
        end else begin
            ex_rs_store_lo = fwd_ex_rs;
        end
    end
    wire        ex_d64_use_fp = (ex_kind == UOP_FPU) || ex_is_fp_mem;
    (* keep = 1 *) wire [63:0] ex_d64_fp_val = (ex_kind == UOP_FPU)
        ? (ex_hold_done_r ? ex_hold_fpr_wd : fpu_fpr_wdata)
        : fwd_ex_frs;
    (* keep = 1 *) wire [63:0] next_m1_data64_w = {
        ex_d64_use_fp ? ex_d64_fp_val[63:32] : fwd_ex_rs,
        ex_d64_use_fp ? ex_d64_fp_val[31:0]  : (ex_lm_pair ? fwd_ex_rb : ex_rs_store_lo)
    };

    // Branch resolution & dual-M10K BTB / 2-bit saturating BHT update (targets & arch CR[bi] pre-registered at ID->EX)
    (* keep = 1 *) wire cr_b_m1_raw = m1_cr_val[~ex_br_bi_r];
    (* keep = 1 *) wire cr_b_m2_w   = mem_cr_val[~ex_br_bi_r];
    wire                cr_b_arch_w = ex_cr_arch_bit_r;
    logic        ex_br_cr_bit;
    logic        ex_br_taken, ex_br_taken_cr1, ex_br_taken_cr0;
    logic [31:0] ex_br_target;
    logic        ex_br_lr_we, ex_br_ctr_we;
    logic [31:0] ex_br_lr_val, ex_br_ctr_val;

    always_comb begin
        logic [5:0]  b_op;
        logic        b_lk, cond_ok, cond_ok_cr1, cond_ok_cr0, is_bcctr;
        logic        cr_b_m1;
        logic [31:0] pc_plus4;

        b_op            = ex_insn[31:26];
        b_lk            = ex_insn[0];
        is_bcctr        = (b_op == 6'd19) && (ex_xo10 == 10'd528);
        cr_b_m1         = (m1_alu_cmp_1cyc && (ex_br_bi_r[4:2] == m1_cmp_crfd_r)) ? m1_cmp_cr4_r[~ex_br_bi_r[1:0]]
                                                                                  : cr_b_m1_raw;
        ex_br_cr_bit    = (m1_valid_fwd  && m1_cr_we)  ? cr_b_m1 :
                          ((mem_valid_fwd && mem_cr_we) ? cr_b_m2_w : cr_b_arch_w);
        cond_ok_cr1     = ex_rd[4] ||  ex_rd[3];
        cond_ok_cr0     = ex_rd[4] || !ex_rd[3];
        cond_ok         = ex_br_cr_bit ? cond_ok_cr1 : cond_ok_cr0;
        pc_plus4        = ex_pc + 32'd4;

        ex_br_lr_we     = b_lk;
        ex_br_lr_val    = pc_plus4;
        ex_br_ctr_val   = eff_ctr - 32'd1;
        ex_br_taken_cr1 = (b_op == 6'd18) || (ex_br_ctr_ok && cond_ok_cr1);
        ex_br_taken_cr0 = (b_op == 6'd18) || (ex_br_ctr_ok && cond_ok_cr0);

        if (b_op == 6'd18) begin
            ex_br_ctr_we = 1'b0;
            ex_br_taken  = 1'b1;
        end else if (b_op == 6'd16) begin
            ex_br_ctr_we = !ex_rd[2];
            ex_br_taken  = ex_br_ctr_ok && cond_ok;
        end else begin
            ex_br_ctr_we = !is_bcctr && !ex_rd[2];
            ex_br_taken  = ex_br_ctr_ok && cond_ok;
        end
        ex_br_target = ex_br_taken ? ex_br_targ_taken : pc_plus4;
    end

    wire       ex_is_valid_br     = ex_valid && (ex_kind == UOP_BRANCH) && !ex_has_if_exc;
    wire       ex_nonbr_pred_err  = ex_valid && (ex_kind != UOP_BRANCH) && !ex_has_if_exc && ex_pred_taken;
    wire       ex_pteq0           = (ex_r.pred_targ_w[4:2]   == ex_br_targ_taken[4:2]);
    wire       ex_pteq1           = (ex_r.pred_targ_w[7:5]   == ex_br_targ_taken[7:5]);
    wire       ex_pteq2           = (ex_r.pred_targ_w[10:8]  == ex_br_targ_taken[10:8]);
    wire       ex_pteq3           = (ex_r.pred_targ_w[13:11] == ex_br_targ_taken[13:11]);
    wire       ex_pteq4           = (ex_r.pred_targ_w[16:14] == ex_br_targ_taken[16:14]);
    wire       ex_pteq5           = (ex_r.pred_targ_w[19:17] == ex_br_targ_taken[19:17]);
    wire       ex_pteq6           = (ex_r.pred_targ_w[22:20] == ex_br_targ_taken[22:20]);
    wire       ex_pteq7           = (ex_r.pred_targ_w[25:23] == ex_br_targ_taken[25:23]);
    wire       ex_pteq8           = (ex_r.pred_targ_w[28:26] == ex_br_targ_taken[28:26]);
    wire       ex_pteq9           = (ex_r.pred_targ_w[31:29] == ex_br_targ_taken[31:29]);
    (* keep = 1 *) wire ex_pteq_lo = ex_pteq0 & ex_pteq1 & ex_pteq2 & ex_pteq3 & ex_pteq4;
    (* keep = 1 *) wire ex_pteq_hi = ex_pteq5 & ex_pteq6 & ex_pteq7 & ex_pteq8 & ex_pteq9;
    wire       ex_pred_match_tkn  = (ex_insn[31:26] == 6'd19) ? (ex_pred_taken && ex_pteq_lo && ex_pteq_hi)
                                                              : ex_r.pred_match_disp;
    wire       ex_btb_is_call     = ex_insn[0];
    wire       ex_btb_is_ret      = (ex_insn[31:26] == 6'd19) && (ex_xo10 == 10'd16) &&
                                    ex_rd[4] && ex_rd[2] && !ex_insn[0];

    always_comb begin
        logic [1:0] new_bht;

        ex_btb_we    = !btb_clr_busy && (ex_nonbr_pred_err || (ex_is_valid_br && (ex_br_taken || ex_btb_hit)));
        ex_btb_waddr = {ex_pc[9], ex_pc[7:2]};
        if (ex_nonbr_pred_err) begin
            new_bht = 2'b00;
        end else if ((ex_insn[31:26] == 6'd18) || ex_btb_is_ret) begin
            new_bht = 2'b11;
        end else if (!ex_btb_hit) begin
            new_bht = 2'b10;
        end else if (ex_br_taken) begin
            new_bht = (ex_btb_bht == 2'b11) ? 2'b11 : (ex_btb_bht + 2'b01);
        end else begin
            new_bht = (ex_btb_bht == 2'b00) ? 2'b00 : (ex_btb_bht - 2'b01);
        end
        ex_btb_wdata[59:2] = ex_nonbr_pred_err ? 58'd0 :
            {btb_epoch, {msr_ir, ex_pc[31:10], ex_pc[8]}, ex_br_targ_taken[31:2], ex_btb_is_call, ex_btb_is_ret};
        ex_btb_wdata[1:0]  = new_bht;
    end

    // Stage 5: MEM1 (DMMU Stage-B, VIPT D$ Tag/Data Compare, Store Lane Shift, 1-Cycle ALU Rc=1 CR0, Trap Eval)
    wire m1_trap_eq    = m1_trap_eq_hi_r & m1_trap_eq_lo_r;
    wire m1_trap_gt_s  = ~m1_trap_lt_s_r & ~m1_trap_eq;
    wire m1_trap_gt_u  = ~m1_trap_lt_u_r & ~m1_trap_eq;
    wire m1_trap_match = (m1_rd[4] & m1_trap_lt_s_r) |
                         (m1_rd[3] & m1_trap_gt_s)   |
                         (m1_rd[2] & m1_trap_eq)     |
                         (m1_rd[1] & m1_trap_lt_u_r) |
                         (m1_rd[0] & m1_trap_gt_u);
    wire m1_exc_trap   = m1_is_trap_r && m1_trap_match;

    wire m1_align_err = m1_align_err_r;
    wire m1_dmmu_req  = m1_dmmu_req_r;
    wire _unused_m1_lsu_op = m1_is_lsu_op;
    wire m1_dmmu_wr   = m1_is_store || m1_is_dcbz || m1_is_dcbi;

    assign d_mmu_ea  = m1_ea;
    assign d_mmu_req = m2_split_xlat_cyc ? 1'b1          : m1_dmmu_req;
    assign d_mmu_wr  = m2_split_xlat_cyc ? mem_is_store  : m1_dmmu_wr;

    assign dc_m1_eval_en  = m1_dc_eval_ok_r && !m1_was_stalled_r;
    assign dc_m1_paddr    = {d_pa[31:12], m1_ea[11:0]};
    assign dc_m1_ci       = d_wimg[2];
    assign dc_m1_latch_m2 = !stall_mem_dc;
    assign dc_m1_clear_m2 = m2_split_xlat_cyc;

    logic [23:0] m1_stfs_sub_m;
    always_comb begin
        unique case (m1_stfs_sh_lo_r)
            2'd0: m1_stfs_sub_m = m1_stfs_m24_r;
            2'd1: m1_stfs_sub_m = {1'b0, m1_stfs_m24_r[23:1]};
            2'd2: m1_stfs_sub_m = {2'b00, m1_stfs_m24_r[23:2]};
            2'd3: m1_stfs_sub_m = {3'b000, m1_stfs_m24_r[23:3]};
        endcase
    end
    wire  [30:0] m1_stfs_mag      = m1_stfs_zero_r ? 31'd0 :
                                    m1_stfs_sub_r  ? {8'h00, m1_stfs_sub_m[22:0]} :
                                    m1_stfs_inf_r  ? {8'hFF, 23'd0} :
                                                     {m1_data64_r[62], m1_data64_r[58:52], m1_data64_r[51:29]};
    wire  [31:0] m1_stfs_f32      = {m1_data64_r[63], m1_stfs_mag};
    wire  [63:0] m1_eff_store_d64 = {
        m1_data64_r[63:32],
        m1_is_stfs_r ? m1_stfs_f32 : m1_data64_r[31:0]
    };
    wire  [79:0] m1_store_fmt80   = fmt_be64_store(m1_ea_lo_r, m1_lsu_size, m1_eff_store_d64);
    wire         _unused_fmt80    = &{1'b0, m1_stfs_sub_m[23]};
    wire  [31:0] m1_alu_res      = m1_gpr_wd;
    wire         m1_alu_nz       = (m1_alu_res != 32'd0);
    wire   [3:0] m1_alu_cr0      = {m1_alu_res[31], (!m1_alu_res[31] && m1_alu_nz), !m1_alu_nz, m1_alu_so_r};

    logic [31:0] m1_eff_cr_val;
    always_comb begin
        m1_eff_cr_val = m1_cr_val;
        if (m1_alu_rc_1cyc)
            m1_eff_cr_val[31:28] = m1_alu_cr0;
        else if (m1_alu_cmp_1cyc)
            m1_eff_cr_val[(7 - m1_cmp_crfd_r)*4 +: 4] = m1_cmp_cr4_r;
    end

    // Pre-decode MEM2 barrier & context-resteer flags in MEM1 so MEM2 evaluates them in 1 LUT
    wire m1_sys_op31_dec        = (m1_kind == UOP_SYS) && (m1_insn[31:26] == 6'd31);
    wire m1_needs_full_drain_dec= (m1_kind == UOP_RFI) ||
                                  (m1_sys_op31_dec && (
                                      m1_xo10 == 10'd598 ||
                                      m1_xo10 == 10'd854 ||
                                      m1_xo10 == 10'd306 ||
                                      (m1_xo10 == 10'd467 && m1_spr_num == SPR_HID0)));
    wire m1_needs_ext_drain_dec = m1_needs_full_drain_dec && !(m1_sys_op31_dec && (m1_xo10 == 10'd854));
    wire m1_is_ctx_resteer_dec  = m1_sys_op31_dec && (
                                      m1_xo10 == 10'd146  ||
                                      m1_xo10 == 10'd210  ||
                                      m1_xo10 == 10'd242  ||
                                      m1_xo10 == 10'd306  ||
                                      m1_xo10 == 10'd978  ||
                                      m1_xo10 == 10'd1010 ||
                                      (m1_xo10 == 10'd467 && (
                                          m1_spr_num == SPR_SDR1   || m1_spr_num == SPR_HID0   || m1_spr_num == SPR_IABR   ||
                                          m1_spr_num == SPR_IBAT0U || m1_spr_num == SPR_IBAT0L ||
                                          m1_spr_num == SPR_IBAT1U || m1_spr_num == SPR_IBAT1L ||
                                          m1_spr_num == SPR_IBAT2U || m1_spr_num == SPR_IBAT2L ||
                                          m1_spr_num == SPR_IBAT3U || m1_spr_num == SPR_IBAT3L ||
                                          m1_spr_num == SPR_DBAT0U || m1_spr_num == SPR_DBAT0L ||
                                          m1_spr_num == SPR_DBAT1U || m1_spr_num == SPR_DBAT1L ||
                                          m1_spr_num == SPR_DBAT2U || m1_spr_num == SPR_DBAT2L ||
                                          m1_spr_num == SPR_DBAT3U || m1_spr_num == SPR_DBAT3L)));

    // Stage 6: MEM2 (Single Precise Commit & Exception Point, Pre-Registered Faults & VIPT D$ Hit/Data)
    wire m2_data_staged     = m2_lfs_stage_r || m2_fast_ld_staged_r;
    (* keep = 1 *) wire m2_irq_cand_w   = async_irq_ready && mem_is_first_uop && !ex_alu_started && !ex_fpu_started;
    wire mem_can_take_async_irq = mem_valid_lsu && mem_is_first_uop && !mem_in_progress &&
                                  !ex_alu_started && !ex_fpu_started;
    wire mem_take_async_irq = mem_valid_lsu && m2_irq_cand_w && !mem_in_progress;
    wire mem_fp_en_exc      = ((msr & (MSR_FE0 | MSR_FE1)) != 32'd0) &&
                              mem_fpscr_we && mem_fpscr_val[30]; // FEX == 1 (MPC603EUM/AD 4.5.7)

    wire mem_align_err      = m2_align_err_r;
    wire mem_xlat_ready     = !mem_split_phase || m2_split_dmmu_rdy_r;
    wire mem_dmmu_fault     = m2_dmmu_fault_r;

    // D-Cache request driven strictly from registered MEM2 DMMU PA/WIMG & Beat-0/1 store payload
    wire mem_needs_dc = mem_valid_lsu && m2_needs_dc_r;
    (* keep = 1 *) wire dc_req_no_irq = mem_needs_dc && !m2_data_staged && mem_xlat_ready &&
                                        !mem_align_err && !mem_dmmu_fault && !dc_inflight_r;
    assign dc_lookup_req = mem_needs_dc && !m2_data_staged && mem_xlat_ready && !dc_inflight_r;

    always_comb begin
        dc_req   = dc_req_no_irq && !mem_take_async_irq;
        dc_we    = mem_is_store;
        dc_dcbz  = !mem_split_phase && mem_is_dcbz;
        dc_dcbi  = !mem_split_phase && (mem_is_dcbi || mem_is_dcbf);
        dc_paddr = m2_d_pa_r;
        dc_be    = mem_split_phase ? mem_be1_r : mem_be0;
        dc_wdata = mem_data64_r;
        dc_ci    = m2_d_ci_r;
        dc_lwarx = !mem_split_phase && mem_is_lwarx;
        dc_stwcx = !mem_split_phase && mem_is_stwcx;
    end

    // Load data extraction: single shared 120-bit byte-window barrel shifter across hi32 and lo32
    wire  [63:0] mem_dc_dw = {
        dc_inflight_dw_r[1] ? dc_rdata[63:32] : dc_m2_vipt_dw[63:32],
        dc_inflight_dw_r[0] ? dc_rdata[31:0]  : dc_m2_vipt_dw[31:0]
    };
    (* keep = 1 *) wire [63:0] mem_win_hi64 = {
        mem_split_phase ? mem_part0_rd[63:32] : (dc_inflight_win_r[1] ? dc_rdata[63:32] : dc_m2_vipt_dw[63:32]),
        mem_split_phase ? mem_part0_rd[31:0]  : (dc_inflight_win_r[0] ? dc_rdata[31:0]  : dc_m2_vipt_dw[31:0])
    };
    wire [119:0] mem_sh120     = {mem_win_hi64, mem_dc_dw[63:8]} << {mem_ea_lo_r, 3'b000};
    wire         _unused_sh120 = &{1'b0, mem_sh120[55:0]};
    wire  [31:0] mem_load_hi32 = mem_sh120[119:88];
    wire  [31:0] mem_load_lo32 = mem_sh120[87:56];
    wire  [63:0] mem_load_ext  = (mem_lsu_size == 4'd8) ? {mem_load_hi32, mem_load_lo32}
                                                        : {32'd0, mem_load_hi32};
    wire  [31:0] mem_load_gval = fmt_gval32_hi(mem_lsu_size, mem_is_byterev, mem_is_signed, mem_load_hi32);

    wire        m2_need_lfs_stg     = !m2_lfs_stage_r &&
                                      (m2_is_lfs_r || m2_is_lfd_unalg_r || (m2_is_lfd_r && dc_inflight_r));
    wire        m2_s_sign         = mem_part0_rd[31];
    wire  [7:0] m2_s_exp8         = mem_part0_rd[30:23];
    wire [22:0] m2_s_frac23       = mem_part0_rd[22:0];
    (* keep = 1 *) wire m2_lfs_ez_lo        = (m2_s_exp8[3:0] == 4'd0);
    (* keep = 1 *) wire m2_lfs_ez_hi        = (m2_s_exp8[7:4] == 4'd0);
    (* keep = 1 *) wire m2_lfs_ez_lo_s      = (m2_s_exp8[3:0] == 4'd0);
    (* keep = 1 *) wire m2_lfs_ez_hi_s      = (m2_s_exp8[7:4] == 4'd0);
    wire                m2_lfs_exp_z        = m2_lfs_ez_lo && m2_lfs_ez_hi;
    wire                m2_lfs_frac_z       = (m2_s_frac23 == 23'd0);
    wire                m2_lfs_inf_w        = (m2_s_exp8 == 8'hFF);
    wire                m2_lfs_z_w          = m2_lfs_exp_z && m2_lfs_frac_z;
    wire                m2_lfs_sub_w        = m2_lfs_exp_z && !m2_lfs_frac_z;
    (* keep = 1 *) wire m2_need_lfs_sub_stg = m2_lfs_stage_r && m2_is_lfs_r && !m2_lfs_sub_stg_r &&
                                              m2_lfs_ez_lo_s && m2_lfs_ez_hi_s;
    wire [22:0] m2_s_sub_f        = m2_s_frac23 << (m2_lfs_lz_r + 5'd1);
    wire [10:0] m2_s_sub_e        = 11'd896 - {6'd0, m2_lfs_lz_r};
    wire [10:0] m2_s_nrm_e        = {3'd0, m2_s_exp8} + 11'd896;
    wire [63:0] m2_lfs_f64        = m2_lfs_inf_w ? {m2_s_sign, 11'h7FF,    m2_s_frac23, 29'd0} :
                                    m2_lfs_z_w   ? {m2_s_sign, 63'd0} :
                                    m2_lfs_sub_w ? {m2_s_sign, m2_s_sub_e, m2_s_sub_f,  29'd0} :
                                                   {m2_s_sign, m2_s_nrm_e, m2_s_frac23, 29'd0};
    wire [63:0] mem_load_fval     = m2_lfs_stage_r ? (m2_is_lfs_r ? m2_lfs_f64 : mem_part0_rd)
                                                   : dc_m2_vipt_dw;

    wire  [7:0] mem_str_ld_byte = mem_dc_dw[{3'd0, (3'd7 - mem_ea_lo_r)}*8 +: 8];
    logic [31:0] mem_str_next_acc;
    always_comb begin
        mem_str_next_acc = (mem_str_bidx == 2'd0) ? 32'd0 : lsw_accum_r;
        mem_str_next_acc[{3'd0, (2'd3 - mem_str_bidx)}*8 +: 8] = mem_str_ld_byte;
    end

    // Serialized OEA SPR/SR read pre-mux in MEM1 (serialized UOP_SYS issues with EX..WB empty)
    wire  [5:0] m1_spr_rmap = m1_spr_rmap_r;

    logic [31:0] m1_spr_live_val;
    always_comb begin
        if (m1_xo10 == 10'd83) begin
            m1_spr_live_val = msr;
        end else if (m1_is_mfsr_r) begin
            m1_spr_live_val = sr_rdata;
        end else begin
            unique case (m1_spr_num)
                SPR_PVR:   m1_spr_live_val = cfg_is_603e ? PVR_PPC603E : PVR_PPC603;
                SPR_HID1:  m1_spr_live_val = ppc_hid1_val(cfg_speed_sel, cfg_is_603e);
                default:   m1_spr_live_val = 32'd0;
            endcase
        end
    end

    logic [2:0] m1_exc_spr_src_c;
    always_comb begin
        unique case (m1_spr_num)
            SPR_IMISS: m1_exc_spr_src_c = exc_spr_valid_r[1] ? 3'd0 : 3'd6;
            SPR_DAR:   m1_exc_spr_src_c = exc_spr_valid_r[2] ? 3'd1 : 3'd6;
            SPR_DMISS: m1_exc_spr_src_c = exc_spr_valid_r[3] ? 3'd1 : 3'd6;
            SPR_DCMP:  m1_exc_spr_src_c = exc_spr_valid_r[5] ? 3'd0 : 3'd6;
            SPR_ICMP:  m1_exc_spr_src_c = exc_spr_valid_r[6] ? 3'd1 : 3'd6;
            SPR_SRR0:  m1_exc_spr_src_c = srr0_valid_r ? 3'd4 : 3'd6;
            SPR_SRR1:  m1_exc_spr_src_c = srr1_valid_r ? 3'd5 : 3'd6;
            default:   m1_exc_spr_src_c = exc_spr_valid_r[0] ? 3'd0 : 3'd6; // SPR_DSISR
        endcase
    end

    logic [31:0] exc_spr_m10k_out;
    always_comb begin
        unique case (m2_exc_spr_src_r)
            3'd0:    exc_spr_m10k_out = exc_spr_a_q;
            3'd1:    exc_spr_m10k_out = exc_spr_b_q;
            3'd4:    exc_spr_m10k_out = srr0_q;
            3'd5:    exc_spr_m10k_out = srr1_q;
            default: exc_spr_m10k_out = 32'd0;
        endcase
    end

    wire  [5:0] ex_spr_rmap = map_spr_m10k(ex_spr_num);
    logic [2:0] ex_sys_rd_kind;
    always_comb begin
        ex_sys_rd_kind = 3'd0;
        if ((ex_kind == UOP_SYS) && (ex_insn[31:26] == 6'd31)) begin
            if (ex_xo10 == 10'd371) begin
                ex_sys_rd_kind = (ex_spr_num == SPR_TBL_R) ? 3'd4 : 3'd5;
            end else if (ex_xo10 == 10'd339) begin
                if (ex_spr_rmap[5] || ex_spr_num == SPR_HASH1)
                                                  ex_sys_rd_kind = 3'd1;
                else if (ex_spr_num == SPR_HASH2) ex_sys_rd_kind = 3'd7;
                else if (ex_spr_num == SPR_DSISR || ex_spr_num == SPR_DAR   ||
                         ex_spr_num == SPR_DMISS || ex_spr_num == SPR_IMISS ||
                         ex_spr_num == SPR_DCMP  || ex_spr_num == SPR_ICMP  ||
                         ex_spr_num == SPR_SRR0  || ex_spr_num == SPR_SRR1)
                                                  ex_sys_rd_kind = 3'd6;
                else if (ex_spr_num == SPR_DEC)   ex_sys_rd_kind = 3'd3;
                else if (ex_spr_num == SPR_TBL_R || ex_spr_num == SPR_TBL_W)
                                                  ex_sys_rd_kind = 3'd4;
                else if (ex_spr_num == SPR_TBU_R || ex_spr_num == SPR_TBU_W)
                                                  ex_sys_rd_kind = 3'd5;
                else                              ex_sys_rd_kind = 3'd2;
            end else if (ex_xo10 == 10'd83 || ex_xo10 == 10'd595 || ex_xo10 == 10'd659) begin
                ex_sys_rd_kind = 3'd2;
            end
        end
    end
    wire  [2:0] m1_sys_rd_kind  = m1_sys_rd_kind_r;

    // Barriers requiring Store Buffer & external PCI posted-write drain before completing in MEM.
    // Guard against unit harnesses that leave ext_posted_empty tied 0 from reset.
    (* dont_merge *) logic ext_posted_seen_one;
    (* dont_merge, maxfan = 8 *) logic eff_ext_posted_empty_r;
    wire  eff_ext_posted_empty = eff_ext_posted_empty_r;
    wire  _unused_ext_empty_r  = &{1'b0, ext_posted_empty_r};

    wire mem_needs_full_drain = m2_needs_full_drain_r;
    wire mem_needs_ext_drain  = m2_needs_ext_drain_r;
    wire mem_drain_done       = dc_sb_empty && (!mem_needs_ext_drain || eff_ext_posted_empty);

    logic sync_barrier_req_r;
    assign sync_barrier_req = sync_barrier_req_r;

    wire mem_sync_fault_any = m2_sync_fault_r;

    // MEM2 stall determination (2-level pre-decoded early static stall + 5-input late dc_fast_vipt_done mux)
    wire mem_dc_beat_done_fast = dc_inflight_r ? dc_inflight_done : dc_fast_vipt_done;
    assign stall_mem_gate      = mem_valid_lsu && !mem_sync_fault_any && !(m2_irq_cand_w && !mem_in_progress);
    wire _unused_can_async_irq = &{1'b0, mem_can_take_async_irq};
    assign stall_dc_active     = !(mem_needs_full_drain && !mem_drain_done) &&
                                 m2_is_lsu_dc_r && !m2_need_lfs_sub_stg && !m2_data_staged;
    assign st_dc_can_run       = m2_is_lsu_dc_r && !m2_lfs_stage_r && !m2_fast_ld_staged_r;
    (* keep = 1 *) wire st_drain_w = (m2_needs_full_drain_r && (!dc_sb_empty || (m2_needs_ext_drain_r && !eff_ext_posted_empty))) ||
                                     (m2_is_lsu_dcbst_r && !dc_sb_empty);
    (* keep = 1 *) wire st_icbi_w  = m2_is_lsu_icbi_r &&
                                     (!dc_sb_empty || pend_icbi_valid || bcast_icbi_req || ic_inv_v_local_r);
    (* keep = 1 *) wire dc_inf_stay = dc_inflight_r && (m2_dc_inf_stg_r || !dc_inflight_done);
    (* keep = 1 *) wire st_dc_early = (!mem_split_phase && m2_is_split_lsu_r) ||
                                      ( mem_split_phase && !m2_split_dmmu_rdy_r) ||
                                      m2_dc_multi_stg_r || dc_inf_stay;
    (* keep = 1 *) wire st_early_ctl_k = st_drain_w || st_icbi_w || m2_need_lfs_sub_stg || (st_dc_can_run && st_dc_early);
    (* keep = 1 *) wire st_early_m1_k  = st_drain_w || st_icbi_w || m2_need_lfs_sub_stg || (st_dc_can_run && st_dc_early);
    (* keep = 1 *) wire st_early_ex_k  = st_drain_w || st_icbi_w || m2_need_lfs_sub_stg || (st_dc_can_run && st_dc_early);
    assign stall_early_raw     = st_early_ctl_k;
    assign stall_early_raw_ctl = st_early_ctl_k;
    assign stall_early_raw_m1  = st_early_m1_k;
    assign stall_early_raw_ex  = st_early_ex_k;
    assign stall_mem_early     = (mem_needs_full_drain && !mem_drain_done) ||
                                 st_icbi_w || (m2_is_lsu_dcbst_r && !dc_sb_empty) || m2_need_lfs_sub_stg ||
                                 (stall_dc_active && (!mem_xlat_ready || (m2_is_split_lsu_r && !mem_split_phase) ||
                                     m2_need_lfs_stg || (m2_is_scalar_gpr_ld_r && (!m2_fast_gpr_ld_r || dc_inflight_r))));
    assign stall_early_gated   = stall_mem_gate && stall_early_raw;
    assign stall_vipt_gate     = stall_mem_gate && st_dc_can_run && !dc_inflight_r;
    assign stall_mem_raw       = stall_mem_early || (stall_dc_active && !mem_dc_beat_done_fast);

    // Synchronous MMU/Cache management strobes & redirect generation from MEM
    wire mem_commit_clean = mem_valid && !stall_mem_pipe && !mem_take_async_irq && !mem_sync_fault_any;

    wire mem_sys_op31     = (mem_kind == UOP_SYS) && (mem_insn[31:26] == 6'd31);

    // Acyclic commit strobes for UOP_SYS / UOP_RFI / icbi (clean SYS/RFI/isync flags pre-registered in MEM1)
    wire mem_no_early_exc      = mem_valid && !mem_take_async_irq && !mem_has_if_exc &&
                                 !mem_exc_illegal && !mem_exc_priv && !mem_exc_no_fpu;
    wire mem_sys_nodrain_ready = mem_valid && !async_irq_ready && m2_clean_sys31_r;
    wire mem_sys_ready         = mem_sys_nodrain_ready &&
                                 (!mem_needs_full_drain || mem_drain_done);
    wire mem_rfi_ready         = mem_valid && !async_irq_ready && m2_clean_rfi_r && mem_drain_done;
    wire mem_isync_ready       = mem_valid && !async_irq_ready && m2_clean_isync_r;
    wire mem_icbi_ready        = mem_no_early_exc && (mem_kind == UOP_LSU) && mem_is_icbi &&
                                 !mem_dmmu_fault && dc_sb_empty && !pend_icbi_valid &&
                                 !bcast_icbi_req && !ic_inv_v_local_r;

    // Resteer IF1..EX whenever MEM changes translation/cache/breakpoint context (1-LUT evaluation in MEM2)
    wire mem_ctx_resteer = mem_rfi_ready || mem_isync_ready || mem_icbi_ready ||
                           (mem_sys_ready && m2_is_ctx_resteer_op_r);

    wire mem_take_trace = mem_commit_clean && mem_retire && (mem_kind != UOP_RFI) && (mem_kind != UOP_SC) &&
                          (msr_se || (msr_be && (mem_kind == UOP_BRANCH) && mem_br_taken));

    wire [3:0] ex_sr_ridx_w = (ex_xo10 == 10'd242 || ex_xo10 == 10'd659) ? fwd_ex_rb[31:28] : ex_ra[3:0];
    assign sr_we         = m2_is_mtsr_r && !async_irq_ready;
    assign sr_idx        = m2_sr_idx_r;
    assign sr_rd_active  = m1_valid && m1_is_mfsr_r;
    assign sr_rd_pre_idx = m1_sr_ridx_r;
    assign sr_wdata      = mem_rs_val;

    assign tlbld_req = m2_is_tlbld_r && !async_irq_ready;
    assign tlbli_req = m2_is_tlbli_r && !async_irq_ready;
    assign tlbie_req = m2_is_tlbie_r && !async_irq_ready && mem_drain_done;
    assign tlb_op_ea = mem_rb_val;

    assign icfi_pulse   = mem_sys_ready && (mem_xo10 == 10'd467) &&
                          (mem_spr_num == SPR_HID0) && ((mem_rs_val & HID0_ICFI) != 32'd0);
    assign dcfi_pulse   = mem_sys_ready && (mem_xo10 == 10'd467) &&
                          (mem_spr_num == SPR_HID0) && ((mem_rs_val & HID0_DCFI) != 32'd0);

    // Local I$ invalidation uses registered bcast_icbi_* pulse while IF2 is flushed, breaking MEM->ICACHE->ID
    assign ic_inv_req   = bcast_icbi_req;
    assign ic_inv_paddr = bcast_icbi_paddr;

    // Unified exception & MEM redirect target resolution
    logic        exc_fire;
    logic [15:0] exc_vec;
    logic [31:0] exc_save_pc;
    logic [31:0] exc_srr1_extra;
    logic        exc_is_tlb_miss;

    always_comb begin
        exc_fire        = mem_take_async_irq || (mem_valid && m2_sync_exc_r);
        exc_vec         = EXC_RESET;
        exc_save_pc     = mem_pc;
        exc_srr1_extra  = 32'd0;
        exc_is_tlb_miss = 1'b0;

        if (mem_take_async_irq) begin
            if (soft_rst_pending)            exc_vec = EXC_RESET;
            else if (msr_ee && smi_irq_r)    exc_vec = EXC_SMI;
            else if (msr_ee && ext_irq_r)    exc_vec = EXC_EXT_INT;
            else                             exc_vec = EXC_DEC;
        end else if (mem_valid) begin
            if (mem_has_if_exc) begin
                if (if_exc_iabr_r) begin
                    exc_vec = EXC_IABR;
                end else if (if_exc_fault_r == MMU_ITLB_MISS) begin
                    exc_vec         = EXC_ITLB_MISS;
                    exc_srr1_extra  = {12'd0, if_exc_key_r, 1'b1, if_exc_way_r, 1'b0, 16'd0};
                    exc_is_tlb_miss = 1'b1;
                end else if (if_exc_fault_r == MMU_ISI_NOEXEC) begin
                    exc_vec        = EXC_ISI;
                    exc_srr1_extra = 32'h1000_0000;
                end else begin
                    exc_vec        = EXC_ISI;
                    exc_srr1_extra = 32'h0800_0000;
                end
            end else if (mem_exc_illegal) begin
                exc_vec        = EXC_PROGRAM;
                exc_srr1_extra = 32'h0008_0000;
            end else if (mem_exc_priv) begin
                exc_vec        = EXC_PROGRAM;
                exc_srr1_extra = 32'h0004_0000;
            end else if (mem_exc_no_fpu) begin
                exc_vec        = EXC_NO_FPU;
            end else if (mem_exc_trap) begin
                exc_vec        = EXC_PROGRAM;
                exc_srr1_extra = 32'h0002_0000;
            end else if (mem_fp_en_exc) begin
                exc_vec        = EXC_PROGRAM;
                exc_srr1_extra = 32'h0010_0000;
            end else if (mem_align_err) begin
                exc_vec        = EXC_ALIGNMENT;
            end else if (mem_dmmu_fault) begin
                if (m2_d_fault_r == MMU_DTLB_LMISS) begin
                    exc_vec         = EXC_DTLB_LMISS;
                    exc_srr1_extra  = {12'd0, m2_d_key_r, 1'b0, m2_d_way_r, 1'b0, 16'd0};
                    exc_is_tlb_miss = 1'b1;
                end else if (m2_d_fault_r == MMU_DTLB_SMISS) begin
                    exc_vec         = EXC_DTLB_SMISS;
                    exc_srr1_extra  = {12'd0, m2_d_key_r, 1'b0, m2_d_way_r, 1'b1, 16'd0};
                    exc_is_tlb_miss = 1'b1;
                end else begin
                    exc_vec = EXC_DSI;
                end
            end else if (mem_kind == UOP_SC) begin
                exc_vec     = EXC_SYSCALL;
                exc_save_pc = mem_pc + 32'd4;
            end
        end
    end

    wire [31:0] exc_target_pc = { (msr_ip ? 16'hFFF0 : 16'h0000), exc_vec };

    // Reset-free synchronous 32x32 M10K SPR file (serialized mfspr/tlbld/tlbli reads in MEM1 -> MEM2, mtspr/TLB-miss HASH1 writes in MEM2)
    wire [5:0]  m2_spr_wmap       = m2_spr_wmap_r;
    wire        m1_use_tlbld      = m1_sys_op31_dec && (m1_xo10 == 10'd978);
    wire        m1_use_tlbli      = m1_sys_op31_dec && (m1_xo10 == 10'd1010);
    wire        m2_use_rpa_ra     = m2_is_tlbld_r || m2_is_tlbli_r;
    wire [4:0]  spr_ra_m2_w       = m2_use_rpa_ra ? 5'd22 : m2_spr_ra_r;
    wire [4:0]  spr_ra_m1_w       = m1_spr_ra_r;
    wire [4:0]  spr_m10k_ra       = stall_mem_pipe ? spr_ra_m2_w : spr_ra_m1_w;
    wire        exc_sync_fire_w   = !core_rst && exc_fire && !mem_take_async_irq;
    wire        exc_itlb_miss_we  = exc_sync_fire_w && mem_has_if_exc && !if_exc_iabr_r && (if_exc_fault_r == MMU_ITLB_MISS);
    wire        exc_post_fp_w     = exc_sync_fire_w && !mem_has_if_exc && !mem_exc_illegal && !mem_exc_priv &&
                                    !mem_exc_no_fpu && !mem_exc_trap && !mem_fp_en_exc;
    wire        exc_align_we      = exc_post_fp_w && mem_align_err;
    wire        exc_dtlb_miss_we  = exc_post_fp_w && !mem_align_err && mem_dmmu_fault &&
                                    (m2_d_fault_r == MMU_DTLB_LMISS || m2_d_fault_r == MMU_DTLB_SMISS);
    wire        exc_dsi_we        = exc_post_fp_w && !mem_align_err && mem_dmmu_fault &&
                                    !(m2_d_fault_r == MMU_DTLB_LMISS || m2_d_fault_r == MMU_DTLB_SMISS);
    wire        exc_h_we          = exc_itlb_miss_we || exc_dtlb_miss_we;
    wire [23:0] exc_miss_vsid_w   = exc_itlb_miss_we ? if_exc_vsid_r    : m2_d_vsid_r;
    wire [15:0] exc_miss_page_w   = exc_itlb_miss_we ? mem_pc[27:12]    : mem_mmu_ea[27:12];
    wire [18:0] exc_miss_hash_w   = exc_miss_vsid_w[18:0] ^ {3'b000, exc_miss_page_w};
    wire [31:0] exc_hash1_w       = { sdr1[31:25],
                                      (sdr1[24:16] & ~sdr1[8:0]) | (exc_miss_hash_w[18:10] & sdr1[8:0]),
                                      exc_miss_hash_w[9:0], 6'b000000 };
    wire        spr_m10k_mtspr_we = !core_rst && mem_sys_ready &&
                                    (mem_xo10 == 10'd467) && m2_spr_wmap[5];
    wire        spr_m10k_we       = spr_m10k_mtspr_we || exc_h_we;
    wire [4:0]  spr_m10k_wa       = exc_h_we ? 5'd27 : m2_spr_wmap[4:0];
    wire [31:0] spr_m10k_wd       = exc_h_we ? exc_hash1_w :
                                    ((mem_spr_num == SPR_HID0) ?
                                     (mem_rs_val & ~(HID0_ICFI | HID0_DCFI)) : mem_rs_val);
    wire        spr_rdw_m2_w      = spr_m10k_we && (spr_m10k_wa == spr_ra_m2_w);
    wire        spr_rdw_m1_w      = spr_m10k_we && (spr_m10k_wa == spr_ra_m1_w);
    wire        spr_val_m2_w      = spr_rdw_m2_w || spr_m10k_valid_r[spr_ra_m2_w];
    wire        spr_val_m1_w      = spr_rdw_m1_w || spr_m10k_valid_r[spr_ra_m1_w];
    (* keep = 1 *) wire next_m2_spr_valid_w = !core_rst && (stall_mem_pipe ? spr_val_m2_w : spr_val_m1_w);
    (* keep = 1 *) wire next_m2_spr_rdw_w   = !core_rst && (stall_mem_pipe ? spr_rdw_m2_w : spr_rdw_m1_w);

    wire        mtspr_nodrain_we = !core_rst && !mem_rfi_ready && mem_sys_nodrain_ready && (mem_xo10 == 10'd467);
    wire        mtspr_dsisr_we   = mtspr_nodrain_we && (mem_spr_num == SPR_DSISR);
    wire        mtspr_dar_we     = mtspr_nodrain_we && (mem_spr_num == SPR_DAR);
    wire        mtspr_srr0_we    = mtspr_nodrain_we && (mem_spr_num == SPR_SRR0) && !msr_se;
    wire        mtspr_srr1_we    = mtspr_nodrain_we && (mem_spr_num == SPR_SRR1) && !msr_se;
    wire [31:0] exc_dsi_dsisr_w  = (m2_dsi_direct_r ? 32'h0400_0000 : DSISR_PROTECTED) |
                                   (m2_d_wr_r ? DSISR_STORE : 32'd0);

    wire        exc_a_we = exc_dtlb_miss_we || exc_itlb_miss_we || exc_dsi_we || mtspr_dsisr_we;
    wire  [1:0] exc_a_wa = exc_dtlb_miss_we ? 2'd2 : (exc_itlb_miss_we ? 2'd1 : 2'd0);
    wire [31:0] exc_a_wd = exc_dtlb_miss_we ? {1'b1, m2_d_vsid_r, 1'b0, mem_mmu_ea[27:22]}
                                            : (exc_itlb_miss_we ? mem_pc : (exc_dsi_we ? exc_dsi_dsisr_w : mem_rs_val));
    wire        exc_b_we = exc_itlb_miss_we || exc_dtlb_miss_we || exc_align_we || exc_dsi_we || mtspr_dar_we;
    wire  [1:0] exc_b_wa = exc_itlb_miss_we ? 2'd2 : (exc_dtlb_miss_we ? 2'd1 : 2'd0);
    wire [31:0] exc_b_wd = exc_itlb_miss_we ? {1'b1, if_exc_vsid_r, 1'b0, mem_pc[27:22]}
                                            : ((exc_dtlb_miss_we || exc_align_we || exc_dsi_we) ? mem_mmu_ea : mem_rs_val);
    wire  [1:0] m1_exc_a_ra_w = (m1_use_tlbld || m1_spr_num == SPR_DCMP) ? 2'd2 : {1'b0, (m1_spr_num == SPR_IMISS)};
    wire  [1:0] m1_exc_b_ra_w = (m1_use_tlbli || m1_spr_num == SPR_ICMP) ? 2'd2 : {1'b0, (m1_spr_num == SPR_DMISS)};
    wire  [1:0] exc_a_ra      = stall_mem_pipe ? m2_exc_a_ra_r : m1_exc_a_ra_w;
    wire  [1:0] exc_b_ra      = stall_mem_pipe ? m2_exc_b_ra_r : m1_exc_b_ra_w;

    wire [31:0] exc_srr1_wd_w  = exc_is_tlb_miss
        ? {cr[31:28], 8'h00, exc_srr1_extra[19:16], msr[15:0]}
        : ((exc_srr1_extra & 32'hFFFF_0000) | {16'd0, msr[15:0]});
    wire        srr0_we        = (!core_rst && (exc_fire || trace_exc_pend_r)) || mtspr_srr0_we;
    wire        srr1_we        = (!core_rst && (exc_fire || trace_exc_pend_r)) || mtspr_srr1_we;
    wire [31:0] srr0_wd        = (!core_rst && exc_fire) ? exc_save_pc   : (trace_exc_pend_r ? trace_save_pc_r            : mem_rs_val);
    wire [31:0] srr1_wd        = (!core_rst && exc_fire) ? exc_srr1_wd_w : (trace_exc_pend_r ? {16'd0, trace_save_msr_r} : mem_rs_val);
    wire  [1:0] m10k_slot0_idx = {1'b0, core_rst};

    always_ff @(posedge clk) begin
        if (spr_m10k_we)
            spr_m10k[spr_m10k_wa] <= spr_m10k_wd;
        spr_m10k_q <= spr_m10k[spr_m10k_ra];

        if (exc_a_we)
            exc_spr_a_m10k[exc_a_wa] <= exc_a_wd;
        exc_spr_a_q <= exc_spr_a_m10k[exc_a_ra];

        if (exc_b_we)
            exc_spr_b_m10k[exc_b_wa] <= exc_b_wd;
        exc_spr_b_q <= exc_spr_b_m10k[exc_b_ra];

        if (srr0_we)
            srr0_m10k[m10k_slot0_idx] <= srr0_wd;
        srr0_q <= srr0_m10k[m10k_slot0_idx];

        if (srr1_we)
            srr1_m10k[m10k_slot0_idx] <= srr1_wd;
        srr1_q <= srr1_m10k[m10k_slot0_idx];
    end

    wire m2_final_beat_done    = !((mem_split_bytes0 != 4'd0) && !mem_split_phase) &&
                                 (dc_inflight_r ? dc_inflight_done : (dc_req && dc_fast_vipt_done));
    wire m2_final_beat_no_irq  = !((mem_split_bytes0 != 4'd0) && !mem_split_phase) &&
                                 (dc_inflight_r ? dc_inflight_done : (dc_req_no_irq && dc_fast_vipt_done));
    wire m2_slow_ld_stage      = !m2_fast_ld_staged_r && m2_is_scalar_gpr_ld_r &&
                                 (!m2_fast_gpr_ld_r || dc_inflight_r) && m2_final_beat_no_irq;
    wire _unused_m2_final_beat = &{1'b0, m2_final_beat_done};
    wire [31:0] exc_next_msr  = (
        (msr & ~(MSR_POW | MSR_TGPR | MSR_EE | MSR_PR | MSR_FP | MSR_FE0 |
                 MSR_SE  | MSR_BE   | MSR_FE1 | MSR_IR | MSR_DR | MSR_RI | MSR_LE)) |
        (((msr & MSR_ILE) != 32'd0) ? MSR_LE   : 32'd0) |
        (exc_is_tlb_miss            ? MSR_TGPR : 32'd0)
    ) & MSR_VALID_MASK;

    wire [31:0] exc_trace_target_pc = { (msr_ip ? 16'hFFF0 : 16'h0000), EXC_TRACE };
    wire [31:0] exc_next_msr_trace  = (
        (msr & ~(MSR_POW | MSR_TGPR | MSR_EE | MSR_PR | MSR_FP | MSR_FE0 |
                 MSR_SE  | MSR_BE   | MSR_FE1 | MSR_IR | MSR_DR | MSR_RI | MSR_LE)) |
        (((msr & MSR_ILE) != 32'd0) ? MSR_LE : 32'd0)
    ) & MSR_VALID_MASK;

    wire [31:0] trace_exc_pc_w      = { (trace_exc_ip_r ? 16'hFFF0 : 16'h0000), EXC_TRACE };
    (* keep = 1 *) wire [31:0] mem_non_exc_redir_pc = trace_exc_pend_r ? trace_exc_pc_w :
                                                      ((mem_kind == UOP_RFI) ? {eff_srr0[31:2], 2'b00} : (mem_pc + 32'd4));
    (* keep = 1 *) wire [31:0] if1_seq_pc           = (m1_br_redir_r && !m1_redir_fast_if2) ? m1_next_pc : (if1_prime_pc + 32'd4);
    wire                       sel_exc_pc           = !trace_exc_pend_r && exc_fire;
    (* keep = 1 *) wire        mem_redir_v_pc       = exc_fire || mem_ctx_resteer || trace_exc_pend_r;
    wire                [31:0] mem_redir_pc_w       = sel_exc_pc ? exc_target_pc : mem_non_exc_redir_pc;
    assign mem_redirect_valid = mem_redir_v_pc;
    assign mem_redirect_pc    = mem_redir_pc_w;

    localparam logic [31:0] IF1_RST_PC = 32'hFFF0_0100;
    wire  [3:0] exc_fire_pc_b;
    wire  [3:0] mem_redir_or_rst_b;
    wire  [3:0] if1_pc_en_b;
    wire [31:0] if1_fetch_npc_w;
    wire [31:0] next_if1_pc;
    genvar gif1b, gif1;
    generate
        for (gif1b = 0; gif1b < 4; gif1b++) begin : g_if1_redir_b
            (* keep = 1 *) wire ef_b  = mem_take_async_irq || (mem_valid && m2_sync_exc_r);
            (* keep = 1 *) wire rr_b  = core_rst || ef_b || mem_ctx_resteer || trace_exc_pend_r;
            (* keep = 1 *) wire pen_b = rr_b || if1_pc_we_nm_b[gif1b];
            assign exc_fire_pc_b[gif1b]      = ef_b;
            assign mem_redir_or_rst_b[gif1b] = rr_b;
            assign if1_pc_en_b[gif1b]        = pen_b;
        end
        for (gif1 = 0; gif1 < 32; gif1++) begin : g_if1_pc_mux
            (* keep = 1 *) wire fetch_npc_b    = if1_pred_tkn_pc[gif1 >> 3] ? if1_pred_targ[gif1] : if1_seq_pc[gif1];
            (* keep = 1 *) wire redir_or_rst_b = core_rst
                ? IF1_RST_PC[gif1]
                : ((!trace_exc_pend_r && exc_fire_pc_b[gif1 >> 3]) ? exc_target_pc[gif1] : mem_non_exc_redir_pc[gif1]);
            (* keep = 1 *) wire nip_b          = mem_redir_or_rst_b[gif1 >> 3] ? redir_or_rst_b : fetch_npc_b;
            assign if1_fetch_npc_w[gif1] = fetch_npc_b;
            assign next_if1_pc[gif1]     = nip_b;
        end
    endgenerate
    (* keep = 1 *) wire if1_pred_tkn_btb = if1_btb_tkn_q & (&btb_grp_eq);
    wire                _unused_npc_idx  = &{1'b0, if1_fetch_npc_w};
    localparam int BTB_PC_BITS [7] = '{2, 3, 4, 5, 6, 7, 9};
    genvar gbtbi;
    generate
        for (gbtbi = 0; gbtbi < 7; gbtbi++) begin : g_btb_rd_idx_mux
            localparam int PBIT = BTB_PC_BITS[gbtbi];
            (* keep = 1 *) wire nxt_bi_w = if1_pred_tkn_btb ? if1_pred_targ[PBIT] : if1_seq_pc[PBIT];
            (* keep = 1 *) wire bi_b     = ic_valid_btb
                ? (if1_we_no_mem_icv  ? nxt_bi_w : if1_pc[PBIT])
                : (if1_we_no_mem_icnv ? nxt_bi_w : if1_pc[PBIT]);
            assign btb_rd_idx[gbtbi] = bi_b;
        end
    endgenerate

    (* keep = 1 *) wire ex_raw_redir_cr1 = ex_valid && !m1_br_redir_r && !trace_exc_pend_r &&
        ((ex_is_valid_br && (ex_br_taken_cr1 ? !ex_pred_match_tkn : ex_pred_taken)) || ex_nonbr_pred_err);
    (* keep = 1 *) wire ex_raw_redir_cr0 = ex_valid && !m1_br_redir_r && !trace_exc_pend_r &&
        ((ex_is_valid_br && (ex_br_taken_cr0 ? !ex_pred_match_tkn : ex_pred_taken)) || ex_nonbr_pred_err);
    (* keep = 1 *) wire ex_raw_redir     = ex_br_cr_bit ? ex_raw_redir_cr1 : ex_raw_redir_cr0;
    (* keep = 1 *) wire m1_br_redir_ok   = !core_rst && !exc_fire;
    (* keep = 1 *) wire next_m1_br_redir     = m1_br_redir_ok && !mem_ctx_resteer && !stall_mem_ex_br && !ex_wait_unit && ex_raw_redir;
    (* keep = 1 *) wire next_m1_br_redir_pc  = m1_br_redir_ok && !mem_ctx_resteer && !stall_mem_ex_br && !ex_wait_unit && ex_raw_redir;
    (* keep = 1 *) wire next_m1_br_redir_btb = m1_br_redir_ok && !mem_ctx_resteer && !stall_mem_ex_br && !ex_wait_unit && ex_raw_redir;
    (* keep = 1 *) wire next_m1_br_redir_pt  = m1_br_redir_ok && !mem_ctx_resteer && !stall_mem_ex_br && !ex_wait_unit && ex_raw_redir;
    (* keep = 1 *) wire next_m1_br_redir_if  = m1_br_redir_ok && !mem_ctx_resteer && !stall_mem_ex_br && !ex_wait_unit && ex_raw_redir;
    (* keep = 1 *) wire next_m1_br_redir_ctl = m1_br_redir_ok && !mem_ctx_resteer && !stall_mem_ex_br && !ex_wait_unit && ex_raw_redir;

    (* keep = 1 *) wire ex_btb_cand_cr1 = !btb_clr_busy && (ex_nonbr_pred_err || (ex_is_valid_br && (ex_br_taken_cr1 || ex_btb_hit)));
    (* keep = 1 *) wire ex_btb_cand_cr0 = !btb_clr_busy && (ex_nonbr_pred_err || (ex_is_valid_br && (ex_br_taken_cr0 || ex_btb_hit)));
    (* keep = 1 *) wire m1_btb_issue_ok = !core_rst && !exc_fire && !mem_ctx_resteer &&
                                          !trace_exc_pend_r && !m1_br_redir_r && !ex_wait_unit;
    (* keep = 1 *) wire next_m1_btb_we  = m1_btb_issue_ok && !stall_mem_ex1 &&
                                          (ex_br_cr_bit ? ex_btb_cand_cr1 : ex_btb_cand_cr0);

    // Unmuxed isolated DMMU adders (17b Way-0 DTLB, 17b Way-1 DTLB, 32b DBAT/EA, 28b+4b Carry-Select SR)
    // Non-AGU override (B=0) muxes AFTER the adders and 16:1 SR muxes, keeping ex_sr_ra/rb_hi4 purely on EX forwarding
    (* keep = 1 *) wire [31:28] ex_sr_ra_hi4 = ex_dmmu_ra_m1_hi ? m1_gpr_wd[31:28]
                                             : (ex_dmmu_ra_m2_hi ? mem_gpr_wd[31:28] : ex_sr_ra_wbs4);
    (* keep = 1 *) wire [31:28] ex_sr_rb_hi4 = ex_dmmu_rb_m1_hi ? m1_gpr_wd[31:28]
                                             : (ex_dmmu_rb_m2_hi ? mem_gpr_wd[31:28] : ex_sr_rb_wbs4);
    wire [16:0] dmmu_sum_set0 = ex_dtlb_ra17 + ex_dtlb_rb17;
    wire [16:0] dmmu_sum_set1 = ex_dtlb_ra17 + ex_dtlb_rb17;
    wire [31:0] dmmu_sum_ea   = ex_dmmu_ra32 + ex_dmmu_rb32_agu;
    wire [28:0] ex_sr_lo28    = {1'b0, ex_dmmu_ra32[27:0]} + {1'b0, ex_dmmu_rb32_agu[27:0]};
    wire  [3:0] ex_sr_c0_lo   = ex_sr_ra_hi4 + ex_sr_rb_hi4;
    wire  [3:0] ex_sr_c0_hi   = ex_sr_ra_hi4 + ex_sr_rb_hi4;
    wire  [3:0] ex_sr_c1      = ex_sr_ra_hi4 + ex_sr_rb_hi4 + 4'd1;
    wire  [3:0] ex_sr_c1_hi   = ex_sr_ra_hi4 + ex_sr_rb_hi4 + 4'd1;
    wire        _unused_dmmu_sum_lo = &{1'b0, dmmu_sum_ea[11:0], ex_sr_lo28[27:0], dmmu_sum_set0[11:0], dmmu_sum_set1[11:0]};

    genvar gsr, gds;
    generate
        for (gsr = 0; gsr < 4; gsr++) begin : g_sr_use_c1
            (* keep = 1 *) wire nagu_w = ex_ea_use_override ||
                (mem_valid && (mem_split_phase ? !m2_split_dmmu_rdy_r : m2_is_split_lsu_r));
            assign dmmu_pre_sr_non_agu_w[gsr] = nagu_w;
        end
        for (gds = 0; gds < 4; gds++) begin : g_dtlb_set_slices
            (* keep = 1 *) wire [4:0] s0_w = pre_ea_use_non_agu ? pre_ea_non_agu[16:12] : dmmu_sum_set0[16:12];
            (* keep = 1 *) wire [4:0] s1_w = pre_ea_use_non_agu ? pre_ea_non_agu[16:12] : dmmu_sum_set1[16:12];
            assign dmmu_pre_set0_s_w[gds*5 +: 5] = s0_w;
            assign dmmu_pre_set1_s_w[gds*5 +: 5] = s1_w;
        end
    endgenerate
    assign dmmu_pre_sr_use_c1_w      = {4{ex_sr_lo28[28]}};
    assign dmmu_pre_sr_non_agu_idx_w = pre_ea_non_agu[31:28];
    assign dmmu_pre_sr_idx_w         = ex_sr_c0_lo;
    assign dmmu_pre_sr_idx_c1_w      = ex_sr_c1;
    assign dmmu_pre_set0_w      = {1'b0, ex_sr_c0_hi};
    assign dmmu_pre_set1_w      = {1'b0, ex_sr_c1_hi};
    assign dmmu_pre_ea          = pre_ea_use_non_agu ? pre_ea_non_agu        : {dmmu_sum_ea[31:12], ex_calc_ea[11:0]};
    (* keep = 1 *) wire dpre_base_en_w    = m2_split_xlat_cyc || (!stall_mem_gate || (!stall_early_raw_ex && (!st_dc_can_run || dc_inflight_r))) ||
                                            (mem_on_split_beat0 && dc_inflight_r && dc_inflight_done);
    (* keep = 1 *) wire dpre_vipt_allow_w = (stall_mem_gate && !stall_early_raw_ex && st_dc_can_run && !dc_inflight_r) ||
                                            (mem_on_split_beat0 && !dc_inflight_r);
    assign dpre_base_en    = dpre_base_en_w;
    assign dpre_vipt_allow = dpre_vipt_allow_w;
    wire   _unused_st_mmu  = &{1'b0, stall_mem_mmu};
    assign dmmu_pre_en     = dpre_base_en || (dpre_vipt_allow && dc_fast_vipt_done);

    wire btb_clear_all = icfi_pulse || mux_ic_inv_req || tlbie_req || snoop_tlbie_req ||
                         (mem_sys_nodrain_ready && (mem_xo10 == 10'd210 || mem_xo10 == 10'd242 ||
                          ((mem_xo10 == 10'd467) && (mem_spr_num[9:3] == 7'b10_0001_0))));

    // Precompute branch target (using PC+disp & reads_lr registered at IF3->ID), CTR condition, and BTB match in ID
    wire        id_br_is_bcctr     = id_opcd[0] && !id_pre_r.reads_lr;
    wire [31:0] id_br_targ_taken   = !id_opcd[0] ? {id_br_targ_w_r, 2'b00} :
                                     (id_br_is_bcctr ? {eff_ctr[31:2], 2'b00} : {eff_lr[31:2], 2'b00});
    wire        id_br_ctr_ok       = id_br_is_bcctr || id_rd[2] || (eff_ctr_neq1_w ^ id_rd[1]);
    wire        id_pred_match_disp = !id_has_if_exc && id_pred_taken && (id_pred_target == {id_br_targ_w_r, 2'b00});

    // Pre-decoded next-cycle MEM1 GPR write destination for 1-bit registered EX forwarding selects
    wire       ex_next_m1_we   = ex_valid && ex_r.m1_gpr_we;
    wire [5:0] ex_next_m1_phys = ex_r.m1_gpr_phys;

    wire        m2_wb_e_we        = mem_valid && mem_gpr_we_e;
    wire  [4:0] m2_wb_e_wa        = mem_gpr_wa_e;
    wire        m2_wb_o_we        = mem_valid && mem_gpr_we_o;
    wire  [4:0] m2_wb_o_wa        = mem_gpr_wa_o;
    wire  [5:0] m1_to_m2_phys_w   = {m1_gpr_wa_e, m1_gpr_wa_odd_r};

    function automatic logic [3:0] calc_ex_fwd_sel(
        input logic [5:0] src_p,
        input logic       nm1_we,   input logic [5:0] nm1_p,
        input logic       nm2_we,   input logic [5:0] nm2_p,
        input logic       nwb_e_we, input logic [4:0] nwb_e_wa,
        input logic       nwb_o_we, input logic [4:0] nwb_o_wa
    );
        logic       h1, h2, hw_o, hw_e;
        logic [1:0] wbs;
        h1   = nm1_we && (nm1_p == src_p);
        h2   = nm2_we && (nm2_p == src_p);
        hw_o =  src_p[0] && nwb_o_we && (nwb_o_wa == src_p[5:1]);
        hw_e = !src_p[0] && nwb_e_we && (nwb_e_wa == src_p[5:1]);
        wbs  = (!h1 && !h2) ? (hw_o ? 2'b10 : (hw_e ? 2'b01 : 2'b00)) : 2'b00;
        return {h1, (!h1 && h2), wbs};
    endfunction

    // Pre-decode 1-LUT6 ALU boolean truth table, adder controls, non-rotator result select & XER[CA] mode from id_insn
    logic [3:0] id_alu_lut4;
    logic [1:0] id_alu_log_bmode;
    logic [2:0] id_alu_nrot_sel;
    logic [1:0] id_alu_ca_mode;
    logic       id_alu_add_a_inv;
    logic       id_alu_add_a_zero;
    logic       id_alu_add_use_rb;
    logic [1:0] id_alu_add_bmode;
    logic [1:0] id_alu_add_cin_mode;
    logic       id_alu_is_srawi;
    always_comb begin
        logic [8:0] id_xo9;
        id_xo9 = id_insn[9:1];
        if (id_is_op31) begin
            id_alu_log_bmode  = 2'd0;
            id_alu_add_a_zero = 1'b0;
            {id_alu_is_srawi, id_alu_add_cin_mode, id_alu_add_bmode,
             id_alu_add_use_rb, id_alu_add_a_inv, id_alu_ca_mode,
             id_alu_nrot_sel, id_alu_lut4} = op31_uop_q[15:0];
        end else begin
            id_alu_is_srawi   = 1'b0;
            id_alu_add_a_zero = id_op_uop_q[17] && (id_ra == 5'd0);
            {id_alu_add_cin_mode, id_alu_add_bmode, id_alu_add_use_rb,
             id_alu_add_a_inv, id_alu_ca_mode, id_alu_nrot_sel,
             id_alu_log_bmode, id_alu_lut4} = id_op_uop_q[16:0];
        end
    end

    // Build decoded ID -> ex_skid / EX micro-op bundle & single WB->skid operand bypass
    wire        id_uop_valid = id_valid && id_can_issue && !m1_br_redir_r;
    wire  [5:0] id_rd_phys   = gpr_idx(id_rd, msr_tgpr);
    ex_bundle_t id_uop_bundle;

    always_comb begin
        logic [1:0] cur_b;
        logic       do_ra_upd_c;
        logic [4:0] id_m1_arch_c;
        cur_b                          = id_seq_active ? id_seq_bidx : 2'd0;
        do_ra_upd_c                    = id_is_upd_form && (id_is_store || id_is_fp_mem) && (id_ra != 5'd0);
        id_m1_arch_c                   = (id_upd_phase ||
                                          ((id_dec_kind == UOP_LSU) && do_ra_upd_c) ||
                                          ((id_dec_kind == UOP_ALU) && id_alu_wa_is_ra_w))
                                       ? id_ra : id_rd;
        id_uop_bundle                  = '0;
        id_uop_bundle.pc               = id_pc;
        id_uop_bundle.insn             = id_insn;
        id_uop_bundle.alu_lut4         = id_alu_lut4;
        id_uop_bundle.alu_log_bmode    = id_alu_log_bmode;
        id_uop_bundle.alu_nrot_sel     = id_alu_nrot_sel;
        id_uop_bundle.alu_ca_mode      = id_alu_ca_mode;
        id_uop_bundle.alu_add_a_inv    = id_alu_add_a_inv;
        id_uop_bundle.alu_add_a_zero   = id_alu_add_a_zero;
        id_uop_bundle.alu_add_use_rb   = id_alu_add_use_rb;
        id_uop_bundle.alu_add_bmode    = id_alu_add_bmode;
        id_uop_bundle.alu_add_cin_mode = id_alu_add_cin_mode;
        id_uop_bundle.alu_is_srawi     = id_alu_is_srawi;
        id_uop_bundle.is_first_uop     = !id_seq_active && !id_upd_phase;
        id_uop_bundle.retire           = !id_multi_more;
        id_uop_bundle.has_if_exc       = id_has_if_exc;
        id_uop_bundle.exc_illegal      = id_dec_illegal;
        id_uop_bundle.exc_priv         = id_dec_priv;
        id_uop_bundle.exc_no_fpu       = id_dec_no_fpu;
        id_uop_bundle.pred_taken       = !id_has_if_exc && id_pred_taken;
        id_uop_bundle.pred_match_disp  = id_pred_match_disp;
        id_uop_bundle.pred_targ_w      = id_pred_target[31:2];
        id_uop_bundle.br_ctr_ok        = id_br_ctr_ok;
        id_uop_bundle.btb_hit          = !id_has_if_exc && id_btb_hit;
        id_uop_bundle.btb_bht          = id_btb_bht;
        id_uop_bundle.ras_tos          = id_ras_tos;
        id_uop_bundle.ra_phys          = id_ra_phys;
        id_uop_bundle.rb_phys          = id_rb_phys;
        id_uop_bundle.rs_phys          = id_rs_phys;
        if (id_seq_active && (is_id_lmw || is_id_stmw || is_id_str))
            id_uop_bundle.ra_val = id_seq_ea;
        else if (is_id_lswi || is_id_stswi)
            id_uop_bundle.ra_val = id_ra_m10k_only;
        else if ((id_dec_kind == UOP_LSU) && (id_ra == 5'd0))
            id_uop_bundle.ra_val = 32'd0;
        else
            id_uop_bundle.ra_val = id_ra_val;

        if (id_dec_kind == UOP_BRANCH)
            id_uop_bundle.rb_val = id_br_targ_taken;
        else if (id_stmw_pair)
            id_uop_bundle.rb_val = id_rs_pair_odd;
        else if ((id_dec_kind == UOP_LSU) && !id_is_xform)
            id_uop_bundle.rb_val = {{16{id_insn[15]}}, id_insn[15:0]};
        else
            id_uop_bundle.rb_val = id_rb_val;

        id_uop_bundle.rs_val           = id_stmw_pair ? id_rs_pair_even : id_rs_val;
        id_uop_bundle.lsu_size         = 4'd4;

        id_uop_bundle.m1_gpr_phys = gpr_idx(id_m1_arch_c, msr_tgpr);

        if (id_has_if_exc) begin
            id_uop_bundle.kind         = UOP_NOP;
            id_uop_bundle.non_alu1_sel = 3'd6;
        end else if (id_upd_phase) begin
            id_uop_bundle.kind         = UOP_RA_UPD;
            id_uop_bundle.rd           = id_ra;
            id_uop_bundle.m1_gpr_we    = !id_dec_illegal && !id_dec_priv && !id_dec_no_fpu;
            id_uop_bundle.non_alu1_sel = 3'd6;
        end else begin
            id_uop_bundle.kind           = id_dec_kind;
            id_uop_bundle.rot_op         = id_rot_op_w;
            id_uop_bundle.rot_imm_sh     = (id_rot_op_w == 3'd7) ? (5'd0 - id_insn[15:11]) : id_insn[15:11];
            id_uop_bundle.rot_use_rb     = (id_rot_op_w == 3'd2) || (id_rot_op_w == 3'd4) ||
                                           (id_rot_op_w == 3'd5) || (id_rot_op_w == 3'd6);
            id_uop_bundle.rot_neg_rb     = (id_rot_op_w == 3'd5) || (id_rot_op_w == 3'd6);
            id_uop_bundle.writes_lr      = id_pre_r.writes_lr;
            id_uop_bundle.writes_ctr     = id_pre_r.writes_ctr;
            id_uop_bundle.alu_rc_1cyc_h  = (id_dec_kind == UOP_ALU) && !id_dec_illegal && id_alu_rc_1cyc_w;
            id_uop_bundle.alu_cmp_1cyc_h = (id_dec_kind == UOP_ALU) && !id_dec_illegal && id_alu_cmp_1cyc_w;
            id_uop_bundle.cr_nonbr_haz_h = !id_dec_illegal && id_cr_nonbr_haz_w;
            id_uop_bundle.is_mul_div     = id_is_mul_div_w;
            id_uop_bundle.is_mtcrf_mcrxr = id_is_mtcrf_mcrxr_w;
            id_uop_bundle.wd_is_alu1     = (id_dec_kind == UOP_ALU) && !id_is_mul_div_w;
            id_uop_bundle.wd_is_rot1     = (id_dec_kind == UOP_ALU) && (id_rot_op_w != 3'd0);
            if ((id_dec_kind == UOP_ALU) && (id_rot_op_w != 3'd0))
                id_uop_bundle.non_alu1_sel = 3'd0;
            else if (id_dec_kind == UOP_ALU)
                id_uop_bundle.non_alu1_sel = 3'd1;
            else if (id_dec_kind == UOP_FASTSPR)
                id_uop_bundle.non_alu1_sel = !id_insn[19] ? 3'd2 : (id_insn[16] ? 3'd4 : 3'd3);
            else if (id_dec_kind == UOP_LSU)
                id_uop_bundle.non_alu1_sel = 3'd5;
            else
                id_uop_bundle.non_alu1_sel = 3'd6;
            id_uop_bundle.is_store       = id_is_store;
            id_uop_bundle.is_fp_mem      = id_is_fp_mem;
            id_uop_bundle.is_signed      = id_is_signed;
            id_uop_bundle.is_byterev     = id_is_byterev;
            id_uop_bundle.is_lwarx       = id_is_lwarx;
            id_uop_bundle.is_stwcx       = id_is_stwcx;
            id_uop_bundle.is_dcbz        = id_is_dcbz;
            id_uop_bundle.is_dcbi        = id_is_dcbi;
            id_uop_bundle.is_dcbf        = id_is_dcbf;
            id_uop_bundle.is_dcbst       = id_is_dcbst;
            id_uop_bundle.is_icbi        = id_is_icbi;
            id_uop_bundle.is_hint        = id_is_hint;

            if (id_dec_kind == UOP_BRANCH) begin
                id_uop_bundle.no_rb_fwd = 1'b1;
            end

            if (is_id_lmw || is_id_stmw) begin
                id_uop_bundle.rd              = id_lm_cur_reg;
                id_uop_bundle.ea_use_override = id_seq_active;
                id_uop_bundle.is_lmw_stmw     = 1'b1;
                id_uop_bundle.lm_pair         = id_lm_do_pair;
                id_uop_bundle.lsu_size        = id_lm_do_pair ? 4'd8 : 4'd4;
            end else if (is_id_str) begin
                id_uop_bundle.rd              = id_cur_rs_arch;
                id_uop_bundle.ea_use_override = id_seq_active || is_id_lswi || is_id_stswi;
                id_uop_bundle.lsu_size        = 4'd1;
                id_uop_bundle.is_str          = 1'b1;
                id_uop_bundle.str_bidx        = cur_b;
                id_uop_bundle.str_wr_reg      = !id_is_store && ((cur_b == 2'd3) || !id_multi_more);
            end else begin
                id_uop_bundle.rd       = id_rd;
                id_uop_bundle.lsu_size = id_lsu_size;
            end

            if (id_dec_kind == UOP_LSU) begin
                if (!id_is_xform || id_stmw_pair)
                    id_uop_bundle.no_rb_fwd = 1'b1;
                if (id_uop_bundle.ea_use_override || (id_ra == 5'd0))
                    id_uop_bundle.no_ra_fwd = 1'b1;
            end

            id_uop_bundle.is_gpr_load = ((id_uop_bundle.kind == UOP_LSU) && !id_uop_bundle.is_store &&
                                         !id_uop_bundle.is_fp_mem && (id_uop_bundle.lsu_size != 4'd0) &&
                                         (!id_uop_bundle.is_str || id_uop_bundle.str_wr_reg)) ||
                                        ((id_uop_bundle.kind == UOP_SYS) && (id_opcd == 6'd31) &&
                                         (id_xo10 == 10'd83 || id_xo10 == 10'd339 || id_xo10 == 10'd371 ||
                                          id_xo10 == 10'd595 || id_xo10 == 10'd659));

            if (is_id_str && !id_dec_illegal && !id_dec_priv && id_str_zero_xer) begin
                id_uop_bundle.kind        = UOP_NOP;
                id_uop_bundle.is_gpr_load = 1'b0;
            end
            id_uop_bundle.is_fp_prod = (((id_dec_kind == UOP_LSU) && !id_is_store && id_is_fp_mem) ||
                                        (id_dec_kind == UOP_FPU));

            if (!id_has_if_exc && !id_dec_illegal && !id_dec_priv && !id_dec_no_fpu) begin
                unique case (id_uop_bundle.kind)
                    UOP_ALU:     id_uop_bundle.m1_gpr_we = id_alu_gpr_we_w;
                    UOP_FASTSPR: id_uop_bundle.m1_gpr_we = (id_xo10 == 10'd339);
                    UOP_LSU:     id_uop_bundle.m1_gpr_we = do_ra_upd_c;
                    default: ;
                endcase
            end
        end
        id_uop_bundle.is_trap_op  = !id_has_if_exc && !id_upd_phase && (id_dec_kind == UOP_ALU) &&
                                    (id_op_uop_q[32] || (id_is_op31 && (id_xo10 == 10'd4)));
        id_uop_bundle.wait_alu_op = !id_has_if_exc && !id_upd_phase && (id_dec_kind == UOP_ALU) && id_is_mul_div_w;
        id_uop_bundle.wait_fpu_op = !id_has_if_exc && !id_upd_phase && (id_dec_kind == UOP_FPU) && !id_dec_no_fpu;
        if (id_uop_bundle.wd_is_alu1 && !id_uop_bundle.wd_is_rot1)
            id_uop_bundle.base_wd_sel = (id_uop_bundle.alu_nrot_sel == 3'd0) ? 2'd0 : 2'd1;
        else if (id_uop_bundle.non_alu1_sel == 3'd5)
            id_uop_bundle.base_wd_sel = 2'd2;
        else
            id_uop_bundle.base_wd_sel = 2'd3;
    end

    // Evaluate calc_ex_fwd_sel in parallel on skid vs ID physical indices so ex_skid_valid & id_seq_rs_active_r drive 1 final mux LUT
    wire [5:0] id_seq_rs_phys_w = gpr_idx(id_seq_reg, msr_tgpr);
    wire [5:0] id_ins_rs_phys_w = gpr_idx(id_rs,      msr_tgpr);
    (* keep = 1 *) wire [3:0] skid_ra_fwd = ex_skid_r.no_ra_fwd ? 4'b0000 : calc_ex_fwd_sel(
        ex_skid_r.ra_phys, ex_next_m1_we, ex_next_m1_phys, m1_fwd_m2_we_r, m1_to_m2_phys_w,
        m2_wb_e_we, m2_wb_e_wa, m2_wb_o_we, m2_wb_o_wa);
    (* keep = 1 *) wire [3:0] id_ra_fwd_raw = calc_ex_fwd_sel(
        id_ra_phys, ex_next_m1_we, ex_next_m1_phys, m1_fwd_m2_we_r, m1_to_m2_phys_w,
        m2_wb_e_we, m2_wb_e_wa, m2_wb_o_we, m2_wb_o_wa);
    (* keep = 1 *) wire [3:0] skid_rb_fwd = ex_skid_r.no_rb_fwd ? 4'b0000 : calc_ex_fwd_sel(
        ex_skid_r.rb_phys, ex_next_m1_we, ex_next_m1_phys, m1_fwd_m2_we_r, m1_to_m2_phys_w,
        m2_wb_e_we, m2_wb_e_wa, m2_wb_o_we, m2_wb_o_wa);
    (* keep = 1 *) wire [3:0] id_rb_fwd_raw = calc_ex_fwd_sel(
        id_rb_phys, ex_next_m1_we, ex_next_m1_phys, m1_fwd_m2_we_r, m1_to_m2_phys_w,
        m2_wb_e_we, m2_wb_e_wa, m2_wb_o_we, m2_wb_o_wa);
    (* keep = 1 *) wire [3:0] skid_rs_fwd = calc_ex_fwd_sel(
        ex_skid_r.rs_phys, ex_next_m1_we, ex_next_m1_phys, m1_fwd_m2_we_r, m1_to_m2_phys_w,
        m2_wb_e_we, m2_wb_e_wa, m2_wb_o_we, m2_wb_o_wa);
    (* keep = 1 *) wire [3:0] id_rs_fwd   = calc_ex_fwd_sel(
        id_rs_phys, ex_next_m1_we, ex_next_m1_phys, m1_fwd_m2_we_r, m1_to_m2_phys_w,
        m2_wb_e_we, m2_wb_e_wa, m2_wb_o_we, m2_wb_o_wa);
    wire _unused_rs_phys_split = &{1'b0, id_seq_rs_phys_w, id_ins_rs_phys_w};

    (* keep = 1 *) wire [3:0] load_ex_ra_fwd = ex_skid_valid ? skid_ra_fwd : (id_uop_bundle.no_ra_fwd ? 4'b0000 : id_ra_fwd_raw);
    (* keep = 1 *) wire [3:0] load_ex_rb_fwd = ex_skid_valid ? skid_rb_fwd : (id_uop_bundle.no_rb_fwd ? 4'b0000 : id_rb_fwd_raw);
    (* keep = 1 *) wire [3:0] load_ex_rs_fwd = ex_skid_valid ? skid_rs_fwd : id_rs_fwd;

    wire ex_ra_hold_11  = ex_valid && (ex_ra_wbs_sel == 2'b11);
    wire ex_rb_hold_11  = ex_valid && (ex_rb_wbs_sel == 2'b11);
    wire ex_rs_hold_11  = ex_valid && (ex_rs_wbs_sel == 2'b11);
    wire ex_ra_sel_m2_v = ex_valid && ex_ra_sel_m2;
    wire ex_rb_sel_m2_v = ex_valid && ex_rb_sel_m2;
    wire ex_rs_sel_m2_v = ex_valid && ex_rs_sel_m2;

    (* keep = 1 *) wire [1:0] next_ex_ra_m12_lo = {
        stall_ex_load_fwd ? load_ex_ra_fwd[3] : (ex_valid & stall_mem_ex1 & ex_ra_sel_m1),
        stall_ex_load_fwd ? load_ex_ra_fwd[2] : (stall_mem_ex1 & ex_ra_sel_m2_v & ~m2_slow_ld_stage)
    };
    (* keep = 1 *) wire [1:0] next_ex_ra_m12_hi = {
        stall_ex_load_fwd ? load_ex_ra_fwd[3] : (ex_valid & stall_mem_ex1 & ex_ra_sel_m1_hi),
        stall_ex_load_fwd ? load_ex_ra_fwd[2] : (stall_mem_ex1 & ex_ra_sel_m2_v & ~m2_slow_ld_stage)
    };
    (* keep = 1 *) wire [1:0] next_ex_ra_wbs_lo = {
        stall_ex_load_fwd ? load_ex_ra_fwd[1] : (stall_mem_ex1 & (ex_ra_hold_11 | (m2_slow_ld_stage & ex_ra_sel_m2_v))),
        stall_ex_load_fwd ? load_ex_ra_fwd[0] : (stall_mem_ex1 & (ex_ra_hold_11 | (m2_slow_ld_stage & ex_ra_sel_m2_v)))
    };
    (* keep = 1 *) wire [1:0] next_ex_ra_wbs_hi = {
        stall_ex_load_fwd ? load_ex_ra_fwd[1] : (stall_mem_ex1 & (ex_ra_hold_11 | (m2_slow_ld_stage & ex_ra_sel_m2_v))),
        stall_ex_load_fwd ? load_ex_ra_fwd[0] : (stall_mem_ex1 & (ex_ra_hold_11 | (m2_slow_ld_stage & ex_ra_sel_m2_v)))
    };
    (* keep = 1 *) wire [3:0] next_ex_dmmu_ra_fwd = {
        stall_ex_load_fwd ? load_ex_ra_fwd[3] : (ex_valid & stall_mem_ex1 & ex_dmmu_ra_m1),
        stall_ex_load_fwd ? load_ex_ra_fwd[2] : (stall_mem_ex1 & ex_ra_sel_m2_v & ~m2_slow_ld_stage),
        stall_ex_load_fwd ? load_ex_ra_fwd[1] : (stall_mem_ex1 & (ex_ra_hold_11 | (m2_slow_ld_stage & ex_ra_sel_m2_v))),
        stall_ex_load_fwd ? load_ex_ra_fwd[0] : (stall_mem_ex1 & (ex_ra_hold_11 | (m2_slow_ld_stage & ex_ra_sel_m2_v)))
    };
    (* keep = 1 *) wire [3:0] next_ex_dmmu_ra_fwd_hi = {
        stall_ex_load_fwd ? load_ex_ra_fwd[3] : (ex_valid & stall_mem_ex1 & ex_dmmu_ra_m1_hi),
        stall_ex_load_fwd ? load_ex_ra_fwd[2] : (stall_mem_ex1 & ex_ra_sel_m2_v & ~m2_slow_ld_stage),
        stall_ex_load_fwd ? load_ex_ra_fwd[1] : (stall_mem_ex1 & (ex_ra_hold_11 | (m2_slow_ld_stage & ex_ra_sel_m2_v))),
        stall_ex_load_fwd ? load_ex_ra_fwd[0] : (stall_mem_ex1 & (ex_ra_hold_11 | (m2_slow_ld_stage & ex_ra_sel_m2_v)))
    };

    (* keep = 1 *) wire [1:0] next_ex_rb_m12_lo = {
        stall_ex_load_fwd ? load_ex_rb_fwd[3] : (ex_valid & stall_mem_ex1 & ex_rb_sel_m1),
        stall_ex_load_fwd ? load_ex_rb_fwd[2] : (stall_mem_ex1 & ex_rb_sel_m2_v & ~m2_slow_ld_stage)
    };
    (* keep = 1 *) wire [1:0] next_ex_rb_m12_hi = {
        stall_ex_load_fwd ? load_ex_rb_fwd[3] : (ex_valid & stall_mem_ex1 & ex_rb_sel_m1_hi),
        stall_ex_load_fwd ? load_ex_rb_fwd[2] : (stall_mem_ex1 & ex_rb_sel_m2_v & ~m2_slow_ld_stage)
    };
    (* keep = 1 *) wire [1:0] next_ex_rb_wbs_lo = {
        stall_ex_load_fwd ? load_ex_rb_fwd[1] : (stall_mem_ex1 & (ex_rb_hold_11 | (m2_slow_ld_stage & ex_rb_sel_m2_v))),
        stall_ex_load_fwd ? load_ex_rb_fwd[0] : (stall_mem_ex1 & (ex_rb_hold_11 | (m2_slow_ld_stage & ex_rb_sel_m2_v)))
    };
    (* keep = 1 *) wire [1:0] next_ex_rb_wbs_hi = {
        stall_ex_load_fwd ? load_ex_rb_fwd[1] : (stall_mem_ex1 & (ex_rb_hold_11 | (m2_slow_ld_stage & ex_rb_sel_m2_v))),
        stall_ex_load_fwd ? load_ex_rb_fwd[0] : (stall_mem_ex1 & (ex_rb_hold_11 | (m2_slow_ld_stage & ex_rb_sel_m2_v)))
    };
    (* keep = 1 *) wire [3:0] next_ex_dmmu_rb_fwd = {
        stall_ex_load_fwd ? load_ex_rb_fwd[3] : (ex_valid & stall_mem_ex1 & ex_dmmu_rb_m1),
        stall_ex_load_fwd ? load_ex_rb_fwd[2] : (stall_mem_ex1 & ex_rb_sel_m2_v & ~m2_slow_ld_stage),
        stall_ex_load_fwd ? load_ex_rb_fwd[1] : (stall_mem_ex1 & (ex_rb_hold_11 | (m2_slow_ld_stage & ex_rb_sel_m2_v))),
        stall_ex_load_fwd ? load_ex_rb_fwd[0] : (stall_mem_ex1 & (ex_rb_hold_11 | (m2_slow_ld_stage & ex_rb_sel_m2_v)))
    };
    (* keep = 1 *) wire [3:0] next_ex_dmmu_rb_fwd_hi = {
        stall_ex_load_fwd ? load_ex_rb_fwd[3] : (ex_valid & stall_mem_ex1 & ex_dmmu_rb_m1_hi),
        stall_ex_load_fwd ? load_ex_rb_fwd[2] : (stall_mem_ex1 & ex_rb_sel_m2_v & ~m2_slow_ld_stage),
        stall_ex_load_fwd ? load_ex_rb_fwd[1] : (stall_mem_ex1 & (ex_rb_hold_11 | (m2_slow_ld_stage & ex_rb_sel_m2_v))),
        stall_ex_load_fwd ? load_ex_rb_fwd[0] : (stall_mem_ex1 & (ex_rb_hold_11 | (m2_slow_ld_stage & ex_rb_sel_m2_v)))
    };

    (* keep = 1 *) wire [1:0] next_ex_rs_m12_lo = {
        stall_ex_load_fwd ? load_ex_rs_fwd[3] : (ex_valid & stall_mem_ex1 & ex_rs_sel_m1),
        stall_ex_load_fwd ? load_ex_rs_fwd[2] : (stall_mem_ex1 & ex_rs_sel_m2_v & ~m2_slow_ld_stage)
    };
    (* keep = 1 *) wire [1:0] next_ex_rs_m12_hi = {
        stall_ex_load_fwd ? load_ex_rs_fwd[3] : (ex_valid & stall_mem_ex1 & ex_rs_sel_m1_hi),
        stall_ex_load_fwd ? load_ex_rs_fwd[2] : (stall_mem_ex1 & ex_rs_sel_m2_v & ~m2_slow_ld_stage)
    };
    (* keep = 1 *) wire [1:0] next_ex_rs_m12_alo = {
        stall_ex_load_fwd ? load_ex_rs_fwd[3] : (ex_valid & stall_mem_ex1 & ex_rs_sel_m1_alo),
        stall_ex_load_fwd ? load_ex_rs_fwd[2] : (stall_mem_ex1 & ex_rs_sel_m2_v & ~m2_slow_ld_stage)
    };
    (* keep = 1 *) wire [1:0] next_ex_rs_m12_ahi = {
        stall_ex_load_fwd ? load_ex_rs_fwd[3] : (ex_valid & stall_mem_ex1 & ex_rs_sel_m1_ahi),
        stall_ex_load_fwd ? load_ex_rs_fwd[2] : (stall_mem_ex1 & ex_rs_sel_m2_v & ~m2_slow_ld_stage)
    };
    (* keep = 1 *) wire [1:0] next_ex_rs_wbs_lo = {
        stall_ex_load_fwd ? load_ex_rs_fwd[1] : (stall_mem_ex1 & (ex_rs_hold_11 | (m2_slow_ld_stage & ex_rs_sel_m2_v))),
        stall_ex_load_fwd ? load_ex_rs_fwd[0] : (stall_mem_ex1 & (ex_rs_hold_11 | (m2_slow_ld_stage & ex_rs_sel_m2_v)))
    };
    (* keep = 1 *) wire [1:0] next_ex_rs_wbs_hi = {
        stall_ex_load_fwd ? load_ex_rs_fwd[1] : (stall_mem_ex1 & (ex_rs_hold_11 | (m2_slow_ld_stage & ex_rs_sel_m2_v))),
        stall_ex_load_fwd ? load_ex_rs_fwd[0] : (stall_mem_ex1 & (ex_rs_hold_11 | (m2_slow_ld_stage & ex_rs_sel_m2_v)))
    };
    (* keep = 1 *) wire [1:0] next_ex_rs_wbs_alo = {
        stall_ex_load_fwd ? load_ex_rs_fwd[1] : (stall_mem_ex1 & (ex_rs_hold_11 | (m2_slow_ld_stage & ex_rs_sel_m2_v))),
        stall_ex_load_fwd ? load_ex_rs_fwd[0] : (stall_mem_ex1 & (ex_rs_hold_11 | (m2_slow_ld_stage & ex_rs_sel_m2_v)))
    };
    (* keep = 1 *) wire [1:0] next_ex_rs_wbs_ahi = {
        stall_ex_load_fwd ? load_ex_rs_fwd[1] : (stall_mem_ex1 & (ex_rs_hold_11 | (m2_slow_ld_stage & ex_rs_sel_m2_v))),
        stall_ex_load_fwd ? load_ex_rs_fwd[0] : (stall_mem_ex1 & (ex_rs_hold_11 | (m2_slow_ld_stage & ex_rs_sel_m2_v)))
    };

    (* keep = 1 *) wire skid_ra_wbo = wb_valid && !ex_skid_r.no_ra_fwd &&  ex_skid_r.ra_phys[0] && wb_gpr_we_o && (wb_gpr_wa_o == ex_skid_r.ra_phys[5:1]);
    (* keep = 1 *) wire skid_ra_wbe = wb_valid && !ex_skid_r.no_ra_fwd && !ex_skid_r.ra_phys[0] && wb_gpr_we_e && (wb_gpr_wa_e == ex_skid_r.ra_phys[5:1]);
    (* keep = 1 *) wire skid_rb_wbo = wb_valid && !ex_skid_r.no_rb_fwd &&  ex_skid_r.rb_phys[0] && wb_gpr_we_o && (wb_gpr_wa_o == ex_skid_r.rb_phys[5:1]);
    (* keep = 1 *) wire skid_rb_wbe = wb_valid && !ex_skid_r.no_rb_fwd && !ex_skid_r.rb_phys[0] && wb_gpr_we_e && (wb_gpr_wa_e == ex_skid_r.rb_phys[5:1]);
    (* keep = 1 *) wire skid_rs_wbo = wb_valid &&  ex_skid_r.rs_phys[0] && wb_gpr_we_o && (wb_gpr_wa_o == ex_skid_r.rs_phys[5:1]);
    (* keep = 1 *) wire skid_rs_wbe = wb_valid && !ex_skid_r.rs_phys[0] && wb_gpr_we_e && (wb_gpr_wa_e == ex_skid_r.rs_phys[5:1]);

    ex_bundle_t ex_skid_wb;
    always_comb begin
        ex_skid_wb        = ex_skid_r;
        ex_skid_wb.ra_val = skid_ra_wbo ? wb_gpr_wd_o : (skid_ra_wbe ? wb_gpr_wd_e : ex_skid_r.ra_val);
        ex_skid_wb.rb_val = skid_rb_wbo ? wb_gpr_wd_o : (skid_rb_wbe ? wb_gpr_wd_e : ex_skid_r.rb_val);
        ex_skid_wb.rs_val = skid_rs_wbo ? wb_gpr_wd_o : (skid_rs_wbe ? wb_gpr_wd_e : ex_skid_r.rs_val);
    end

    wire [31:0] next_ex_in_ra = ex_skid_valid ? ex_skid_wb.ra_val : id_uop_bundle.ra_val;
    wire [31:0] next_ex_in_rb = ex_skid_valid ? ex_skid_wb.rb_val : id_uop_bundle.rb_val;
    wire [31:0] next_ex_in_rs = ex_skid_valid ? ex_skid_wb.rs_val : id_uop_bundle.rs_val;

    wire  [1:0] id_str_cur_b = id_seq_active ? id_seq_bidx : 2'd0;

    wire  [3:0] ex_end_off     = {1'b0, ex_ea[2:0]} + ex_lsu_size;

    (* keep = 1 *) logic [31:0] ex_non_alu1_wd;
    always_comb begin
        unique case (ex_r.non_alu1_sel)
            3'd0:    ex_non_alu1_wd = 32'd0;
            3'd1:    ex_non_alu1_wd = ex_hold_done_r ? ex_hold_gpr_wd : alu_mc_gpr_wdata;
            3'd2:    ex_non_alu1_wd = fwd_ex_xer;
            3'd3:    ex_non_alu1_wd = fwd_ex_lr;
            3'd4:    ex_non_alu1_wd = fwd_ex_ctr;
            default: ex_non_alu1_wd = ex_saved_upd_ea;
        endcase
    end
    wire                       ex_sel_rot1 = ex_r.wd_is_rot1;
    (* keep = 1 *) logic [31:0] ex_base_wd;
    always_comb begin
        unique case (ex_r.base_wd_sel)
            2'd0: ex_base_wd = alu_add_wdata_1cyc;
            2'd1: ex_base_wd = alu_misc_wdata_1cyc;
            2'd2: ex_base_wd = ex_ea;
            2'd3: ex_base_wd = ex_non_alu1_wd;
        endcase
    end
    wire [31:0] next_m1_gpr_wd;
    genvar gm1w;
    generate
        for (gm1w = 0; gm1w < 32; gm1w++) begin : g_m1_gpr_wd_mux
            (* keep = 1 *) wire wd_b = ex_sel_rot1
                ? (alu_rot_mask_1cyc[gm1w] ? alu_rot_raw_1cyc[gm1w] : alu_rot_fill_1cyc[gm1w])
                : ex_base_wd[gm1w];
            assign next_m1_gpr_wd[gm1w] = wd_b;
        end
    endgenerate

    (* keep = 1 *) wire ex_use_1cyc_xer = (ex_kind != UOP_FPU) && (ex_kind != UOP_BRANCH) &&
                                          (ex_kind != UOP_FASTSPR) && !ex_hold_done_r && !ex_r.is_mul_div;
    (* keep = 1 *) logic [31:0] ex_aux_other;
    always_comb begin
        if (ex_kind == UOP_FPU) begin
            ex_aux_other = ex_hold_fpscr_val;
        end else if (ex_kind == UOP_BRANCH) begin
            ex_aux_other = ex_br_lr_val;
        end else if (ex_kind == UOP_FASTSPR) begin
            ex_aux_other = (ex_spr_num == SPR_XER) ? (fwd_ex_rs & 32'hE000_007F) : fwd_ex_rs;
        end else if (ex_hold_done_r) begin
            ex_aux_other = ex_hold_xer_val;
        end else begin
            ex_aux_other = alu_mc_xer_out;
        end
    end
    (* keep = 1 *) wire ex_sel_live_fpu = (ex_kind == UOP_FPU) && !ex_hold_done_r;
    (* keep = 1 *) wire ex_aux_base29   = ex_sel_live_fpu ? fpu_fpscr_out[XER_CA_BIT] :
        (ex_use_1cyc_xer ? ((ex_r.alu_ca_mode == 2'd1) ? 1'b0 : fwd_ex_xer[XER_CA_BIT])
                         : ex_aux_other[XER_CA_BIT]);
    (* keep = 1 *) wire [1:0] ex_ca29_sel =
        (ex_use_1cyc_xer && (ex_r.alu_ca_mode == 2'd2)) ? 2'b01 :
        ((ex_use_1cyc_xer && (ex_r.alu_ca_mode == 2'd3)) ? (ex_r.alu_is_srawi ? 2'b11 : 2'b10) : 2'b00);
    logic [31:0] next_m1_aux_spr;
    always_comb begin
        for (int b = 0; b < 32; b++) begin
            if (b == XER_CA_BIT) begin
                next_m1_aux_spr[b] = ex_ca29_sel[1] ? (ex_ca29_sel[0] ? alu_srawi_ca_1cyc : alu_sraw_rb_ca_1cyc)
                                                    : (ex_ca29_sel[0] ? alu_add_ca_1cyc   : ex_aux_base29);
            end else begin
                next_m1_aux_spr[b] = ex_sel_live_fpu ? fpu_fpscr_out[b] :
                                     (ex_use_1cyc_xer ? alu_xer_out_1cyc[b] : ex_aux_other[b]);
            end
        end
    end

    wire m2_part0_split_b1_we = mem_split_phase && dc_inflight_r && dc_inflight_done &&
                                (m2_is_lfs_r || m2_is_lfd_unalg_r);

    logic [31:0] wb_next_wd_dp;
    logic        wb_is_lm_pair_dp;
    wire         wb_is_fp_ld_dp = (mem_kind == UOP_LSU) && !mem_is_store &&
                                  (mem_lsu_size != 4'd0) && mem_is_fp_mem;
    always_comb begin
        wb_is_lm_pair_dp = m2_is_lm_pair_ld_r;
        if (m2_is_lm_pair_ld_r) begin
            wb_next_wd_dp = mem_dc_dw[63:32];
        end else if (m2_is_scalar_gpr_ld_r && m2_fast_ld_staged_r) begin
            wb_next_wd_dp = m2_slow_ld_wd_r;
        end else begin
            unique case (m2_sys_rd_kind_r)
                3'd1:    wb_next_wd_dp = spr_m10k_out;
                3'd2:    wb_next_wd_dp = m2_spr_live_r;
                3'd3:    wb_next_wd_dp = dec;
                3'd4:    wb_next_wd_dp = tb[31:0];
                3'd5:    wb_next_wd_dp = tb[63:32];
                3'd6:    wb_next_wd_dp = exc_spr_m10k_out;
                3'd7:    wb_next_wd_dp = spr_m10k_out ^ (m2_spr_valid_r ? {7'd0, exc_hash_mask_r, 10'h3FF, 6'd0} : 32'd0);
                default: wb_next_wd_dp = mem_gpr_wd;
            endcase
        end
    end

    (* keep = 1 *) wire ifq_pop_raw = !ifq_empty && (!id_valid || (id_can_issue_ifq && !id_multi_more));
    wire ifq_pop     = !redir_valid && ifq_pop_raw;
    // 1-LUT5 IFQ enables directly from id_haz_grp_a/b (eliminates 2 intermediate comb~13/14 LUT levels)
    (* keep = 1 *) wire ifq_c0_b         = (ifq_cnt == 2'd0);
    (* keep = 1 *) wire ifq_id_base_hold = id_valid && (ex_skid_valid || id_multi_more || id_trace_stall);
    wire  [3:0] ifq_en0_ib;
    wire  [3:0] ifq_en1_ib;
    genvar gifqb;
    generate
        for (gifqb = 0; gifqb < 4; gifqb++) begin : g_ifq_byte_en
            (* keep = 1 *) wire e0_w = ifq_c0_b    || !(ifq_id_base_hold || (id_clean_for_haz && (id_haz_grp_a || id_haz_grp_b)));
            (* keep = 1 *) wire e1_w = !ifq_cnt[1] || !(ifq_id_base_hold || (id_clean_for_haz && (id_haz_grp_a || id_haz_grp_b)));
            assign ifq_en0_ib[gifqb] = e0_w;
            assign ifq_en1_ib[gifqb] = e1_w;
        end
    endgenerate
    (* keep = 1 *) wire ifq_en0_pc_w     = ifq_c0_b    || !(ifq_id_base_hold || (id_clean_for_haz && (id_haz_grp_a || id_haz_grp_b)));
    (* keep = 1 *) wire ifq_en0_rom_w    = ifq_c0_b    || !(ifq_id_base_hold || (id_clean_for_haz && (id_haz_grp_a || id_haz_grp_b)));
    (* keep = 1 *) wire ifq_en0_op_rom_w = ifq_c0_b    || !(ifq_id_base_hold || (id_clean_for_haz && (id_haz_grp_a || id_haz_grp_b)));
    (* keep = 1 *) wire ifq_en0_targ_w   = ifq_c0_b    || !(ifq_id_base_hold || (id_clean_for_haz && (id_haz_grp_a || id_haz_grp_b)));
    (* keep = 1 *) wire ifq_en0_flg_w  = ifq_c0_b    || !(ifq_id_base_hold || (id_clean_for_haz && (id_haz_grp_a || id_haz_grp_b)));
    (* keep = 1 *) wire ifq_en1_pc_w   = !ifq_cnt[1] || !(ifq_id_base_hold || (id_clean_for_haz && (id_haz_grp_a || id_haz_grp_b)));
    (* keep = 1 *) wire ifq_en1_targ_w = !ifq_cnt[1] || !(ifq_id_base_hold || (id_clean_for_haz && (id_haz_grp_a || id_haz_grp_b)));
    (* keep = 1 *) wire ifq_en1_flg_w  = !ifq_cnt[1] || !(ifq_id_base_hold || (id_clean_for_haz && (id_haz_grp_a || id_haz_grp_b)));
    (* keep = 1 *) wire ifq_en2_ilo_w  = (ifq_cnt != 2'd3);
    (* keep = 1 *) wire ifq_en2_ihi_w  = (ifq_cnt != 2'd3);
    (* keep = 1 *) wire        ifq_c3_b       = (ifq_cnt == 2'd3);
    (* keep = 1 *) wire        use_early_q0   = ifq_cnt[1] | if2_odd_q0;
    (* keep = 1 *) wire        use_early_q1   = ifq_c3_b   | if2_odd_q1;
    wire                [31:0] ifq0_next_insn;
    wire                 [9:0] ifq0_rom_addr;
    wire                 [5:0] ifq0_op_rom_addr;
    wire                [31:0] ifq1_next_insn;
    wire                [31:0] ifq2_next_insn;
    genvar gifqi;
    generate
        for (gifqi = 0; gifqi < 32; gifqi++) begin : g_ifq_insn_mux
            (* keep = 1 *) wire ev_q0 = ifq_cnt[1] ? ifq[1].insn[gifqi] : odd_pf_insn[gifqi];
            (* keep = 1 *) wire ev_q1 = ifq_c3_b   ? ifq[2].insn[gifqi] : odd_pf_insn[gifqi];
            (* keep = 1 *) wire q0_b  = use_early_q0 ? ev_q0
                : (ic_sel23_b[gifqi >> 3] ? ic_rdata_w23[gifqi] : ic_rdata_w01[gifqi]);
            if (gifqi >= 1 && gifqi <= 10) begin : g_q0_rom
                (* keep = 1 *) wire q0_rom_b = use_early_q0 ? ev_q0
                    : (ic_sel23_b[gifqi >> 3] ? ic_rdata_w23[gifqi] : ic_rdata_w01[gifqi]);
                assign ifq0_rom_addr[gifqi - 1] = q0_rom_b;
            end
            if (gifqi >= 26) begin : g_q0_op_rom
                (* keep = 1 *) wire q0_op_b = use_early_q0 ? ev_q0
                    : (ic_sel23_b[gifqi >> 3] ? ic_rdata_w23[gifqi] : ic_rdata_w01[gifqi]);
                assign ifq0_op_rom_addr[gifqi - 26] = q0_op_b;
            end
            (* keep = 1 *) wire q1_b  = use_early_q1 ? ev_q1
                : (ic_sel23_b[gifqi >> 3] ? ic_rdata_w23[gifqi] : ic_rdata_w01[gifqi]);
            (* keep = 1 *) wire q2_b  = if2_odd_q2 ? odd_pf_insn[gifqi]
                : (ic_sel23_b[gifqi >> 3] ? ic_rdata_w23[gifqi] : ic_rdata_w01[gifqi]);
            assign ifq0_next_insn[gifqi] = q0_b;
            assign ifq1_next_insn[gifqi] = q1_b;
            assign ifq2_next_insn[gifqi] = q2_b;
        end
    endgenerate
    ifq_entry_t         ifq0_next_w;
    ifq_entry_t         ifq1_next_w;
    always_comb begin
        ifq0_next_w      = ifq_cnt[1]        ? ifq[1] : if2_q_in;
        ifq0_next_w.insn = ifq0_next_insn;
        ifq1_next_w      = (ifq_cnt == 2'd3) ? ifq[2] : if2_q_in;
        ifq1_next_w.insn = ifq1_next_insn;
    end

    logic [31:0] wb_post_pc, wb_post_msr;
    always_comb begin
        if (mem_kind == UOP_SC) begin
            wb_post_pc  = exc_target_pc;
            wb_post_msr = exc_next_msr;
        end else if (mem_take_trace) begin
            wb_post_pc  = exc_trace_target_pc;
            wb_post_msr = exc_next_msr_trace;
        end else if (mem_kind == UOP_RFI) begin
            wb_post_pc  = {eff_srr0[31:2], 2'b00};
            wb_post_msr = (msr & ~32'h0006_FF73) | (eff_srr1 & 32'h0000_FF73);
        end else if (mem_sys_op31 && (mem_xo10 == 10'd146)) begin
            wb_post_pc  = mem_pc + 32'd4;
            wb_post_msr = mem_rs_val & MSR_VALID_MASK;
        end else begin
            wb_post_pc  = mem_next_pc;
            wb_post_msr = msr;
        end
    end

    wire [5:0] m1_wa_rd_p      = gpr_idx(m1_rd,        msr_tgpr);
    wire [5:0] m1_wa_rd_po     = gpr_idx(m1_rd | 5'd1, msr_tgpr);
    wire       _unused_m1_wapo = &{1'b0, m1_wa_rd_po[0]};
    wire [31:0] ex_pc_p4_w     = ex_pc + 32'd4;
    wire  [6:0] btb_idx_tkn_w  = {ex_br_targ_taken[9], ex_br_targ_taken[7:2]};
    wire  [6:0] btb_idx_seq_w  = {ex_pc_p4_w[9],       ex_pc_p4_w[7:2]};
    (* keep = 1 *) wire [6:0] btb_ridx_cr1   = ((ex_kind == UOP_BRANCH) && ex_br_taken_cr1) ? btb_idx_tkn_w : btb_idx_seq_w;
    (* keep = 1 *) wire [6:0] btb_ridx_cr0   = ((ex_kind == UOP_BRANCH) && ex_br_taken_cr0) ? btb_idx_tkn_w : btb_idx_seq_w;
    (* keep = 1 *) wire       ex_npc_tkn_cr1 = (ex_kind == UOP_BRANCH) && ex_br_taken_cr1;
    (* keep = 1 *) wire       ex_npc_tkn_cr0 = (ex_kind == UOP_BRANCH) && ex_br_taken_cr0;
    (* keep = 1, maxfan = 16 *) wire ex_npc_sel_tkn = ex_br_cr_bit ? ex_npc_tkn_cr1 : ex_npc_tkn_cr0;
    (* keep = 1 *) wire [31:0] next_m1_npc_w = ex_npc_sel_tkn
                                             ? {ex_br_targ_taken[31:2], 2'b00}
                                             : ex_pc_p4_w;
    assign btb_redir_rd_idx = ex_br_cr_bit ? btb_ridx_cr1 : btb_ridx_cr0;

    wire        m2_ld_is_b      = (mem_lsu_size == 4'd1);
    wire        m2_ld_is_h      = (mem_lsu_size == 4'd2);
    wire [31:0] m2_sl_acc_val   = (mem_str_bidx == 2'd0) ? 32'd0 : lsw_accum_r;
    wire [31:0] m2_sl_const_val = mem_is_str ? m2_sl_acc_val : 32'd0;
    wire  [3:0] m2_sl_str_hit   = {
        mem_is_str && (mem_str_bidx == 2'd0),
        mem_is_str && (mem_str_bidx == 2'd1),
        mem_is_str && (mem_str_bidx == 2'd2),
        mem_is_str && (mem_str_bidx == 2'd3)
    };
    wire  [3:0] m2_sl_use_const = {
        (mem_is_str && !m2_sl_str_hit[3]) || (!mem_is_str && ((m2_ld_is_b && !mem_is_signed) || (m2_ld_is_h && (mem_is_byterev || !mem_is_signed)))),
        (mem_is_str && !m2_sl_str_hit[2]) || (!mem_is_str && ((m2_ld_is_b && !mem_is_signed) || (m2_ld_is_h && (mem_is_byterev || !mem_is_signed)))),
        (mem_is_str && !m2_sl_str_hit[1]) || (!mem_is_str && (m2_ld_is_b && !mem_is_signed)),
        (mem_is_str && !m2_sl_str_hit[0])
    };
    (* keep = 1 *) wire  [3:1] m2_sl_use_sext = {
        !mem_is_str && mem_is_signed && (m2_ld_is_b || (m2_ld_is_h && !mem_is_byterev)),
        !mem_is_str && mem_is_signed && (m2_ld_is_b || (m2_ld_is_h && !mem_is_byterev)),
        !mem_is_str && mem_is_signed && m2_ld_is_b
    };
    wire        m2_sl3_brev     = !mem_is_str && mem_is_byterev;
    wire        m2_sl1_s3       = mem_is_str || (m2_ld_is_h && !mem_is_byterev);
    wire        m2_sl0_s3       = mem_is_str || m2_ld_is_b || mem_is_byterev;
    (* keep = 1 *) wire  [3:0]  m2_sl_use_hc       = {4{m2_fast_ld_staged_r}} | m2_sl_use_const;
    (* keep = 1 *) wire         m2_sl_use_hc_sr3   = m2_fast_ld_staged_r | m2_sl_use_const[3];
    (* keep = 1 *) wire         m2_sl1_use_hcs     = m2_sl_use_hc[1]  || m2_sl_use_sext[1];
    (* keep = 1 *) wire         m2_sl2_use_hcs     = m2_sl_use_hc[2]  || m2_sl_use_sext[2];
    (* keep = 1 *) wire         m2_sl_sext_g3      = !m2_sl_use_hc[3]  && m2_sl_use_sext[3];
    (* keep = 1 *) wire         m2_sl_sext_sr3     = !m2_sl_use_hc_sr3 && m2_sl_use_sext[3];
    (* keep = 1 *) wire         m2_sl3_use_hb      = m2_sl_use_hc[3]  || m2_sl3_brev;
    (* keep = 1 *) wire         m2_sl3_use_hb_sr   = m2_sl_use_hc_sr3 || m2_sl3_brev;
    (* keep = 1 *) wire [31:0]  m2_sl_hc_val       = m2_fast_ld_staged_r ? m2_slow_ld_wd_r : m2_sl_const_val;
    (* keep = 1 *) wire [31:28] m2_sl_hc_sr        = m2_fast_ld_staged_r ? m2_slow_ld_sr_r : m2_sl_const_val[31:28];
    wire [31:0]  next_m2_slow_ld_wd;
    wire [31:28] next_m2_slow_ld_sr;
    genvar gslk;
    generate
        for (gslk = 0; gslk < 8; gslk++) begin : g_m2_slow_ld_bits
            (* keep = 1 *) wire d0_w  = m2_sl0_s3  ? mem_load_hi32[24 + gslk]
                                                   : (m2_ld_is_h     ? mem_load_hi32[16 + gslk] : mem_load_hi32[gslk]);
            (* keep = 1 *) wire d1_w  = m2_sl1_s3  ? mem_load_hi32[24 + gslk]
                                                   : (mem_is_byterev ? mem_load_hi32[16 + gslk] : mem_load_hi32[8 + gslk]);
            (* keep = 1 *) wire d2_w  = mem_is_str ? mem_load_hi32[24 + gslk]
                                                   : (mem_is_byterev ? mem_load_hi32[8 + gslk]  : mem_load_hi32[16 + gslk]);
            (* keep = 1 *) wire b1_w  = m2_sl_use_hc[1] ? m2_sl_hc_val[8 + gslk]  : mem_load_hi32[31];
            (* keep = 1 *) wire b2_w  = m2_sl_use_hc[2] ? m2_sl_hc_val[16 + gslk] : mem_load_hi32[31];
            (* keep = 1 *) wire a3_w  = m2_sl_sext_g3  ? mem_load_hi32[31]       : mem_load_hi32[24 + gslk];
            (* keep = 1 *) wire b3_w  = m2_sl_use_hc[3] ? m2_sl_hc_val[24 + gslk] : mem_load_hi32[gslk];
            (* keep = 1 *) wire sl0_b = m2_sl_use_hc[0] ? m2_sl_hc_val[gslk]      : d0_w;
            (* keep = 1 *) wire sl1_b = m2_sl1_use_hcs  ? b1_w : d1_w;
            (* keep = 1 *) wire sl2_b = m2_sl2_use_hcs  ? b2_w : d2_w;
            (* keep = 1 *) wire sl3_b = m2_sl3_use_hb   ? b3_w : a3_w;
            assign next_m2_slow_ld_wd[gslk]      = sl0_b;
            assign next_m2_slow_ld_wd[8 + gslk]  = sl1_b;
            assign next_m2_slow_ld_wd[16 + gslk] = sl2_b;
            assign next_m2_slow_ld_wd[24 + gslk] = sl3_b;
            if (gslk >= 4) begin : g_sr_hi
                (* keep = 1 *) wire a3_sr_w  = m2_sl_sext_sr3   ? mem_load_hi32[31]       : mem_load_hi32[24 + gslk];
                (* keep = 1 *) wire b3_sr_w  = m2_sl_use_hc_sr3 ? m2_sl_hc_sr[24 + gslk]  : mem_load_hi32[gslk];
                (* keep = 1 *) wire sl3_sr_b = m2_sl3_use_hb_sr ? b3_sr_w : a3_sr_w;
                assign next_m2_slow_ld_sr[24 + gslk] = sl3_sr_b;
            end
        end
    endgenerate
    wire _unused_mem_ld_gv = &{1'b0, mem_load_gval};

    logic [31:0] next_cr_w;
    always_comb begin
        if (core_rst) begin
            next_cr_w = 32'd0;
        end else begin
            next_cr_w = cr;
            if (!exc_fire && mem_valid) begin
                if ((mem_kind == UOP_LSU) && mem_is_stwcx) begin
                    if (dc_inflight_r && dc_inflight_done)
                        next_cr_w[31:28] = {2'b00, dc_stwcx_ok, xer[XER_SO_BIT]};
                end else if (mem_cr_we) begin
                    next_cr_w = mem_cr_val;
                end
            end
        end
    end
    wire  [4:0] load_cr_bi_idx = ex_skid_valid ? ex_skid_r.insn[20:16] : id_insn[20:16];
    wire  [3:0] stwcx_cr0_w    = {2'b00, dc_stwcx_ok, xer[XER_SO_BIT]};
    wire        cr_stw_we_c    = !core_rst && !exc_fire && mem_valid && (mem_kind == UOP_LSU) &&
                                 mem_is_stwcx && dc_inflight_r && dc_inflight_done;
    wire        cr_norm_we_c   = !core_rst && !exc_fire && mem_valid &&
                                 !((mem_kind == UOP_LSU) && mem_is_stwcx) && mem_cr_we;
    wire        cr_ld_old_w    = cr[~load_cr_bi_idx];
    wire        cr_ld_m2_w     = mem_cr_val[~load_cr_bi_idx];
    wire        cr_ld_stw_w    = (load_cr_bi_idx[4:2] == 3'd0) ? stwcx_cr0_w[~load_cr_bi_idx[1:0]] : cr_ld_old_w;
    wire        cr_hd_old_w    = cr[~ex_br_bi_r];
    wire        cr_hd_m2_w     = mem_cr_val[~ex_br_bi_r];
    wire        cr_hd_stw_w    = (ex_br_bi_r[4:2] == 3'd0) ? stwcx_cr0_w[~ex_br_bi_r[1:0]] : cr_hd_old_w;
    (* keep = 1 *) wire cr_next_ld_b = !core_rst && (cr_stw_we_c ? cr_ld_stw_w : (cr_norm_we_c ? cr_ld_m2_w : cr_ld_old_w));
    (* keep = 1 *) wire cr_next_hd_b = !core_rst && (cr_stw_we_c ? cr_hd_stw_w : (cr_norm_we_c ? cr_hd_m2_w : cr_hd_old_w));
    (* keep = 1 *) wire next_ex_cr_arch_bit = stall_ex_load ? cr_next_ld_b : cr_next_hd_b;
    (* keep = 1 *) wire next_fra_rdw_lo = !core_rst && (stall_ex_load ? pre_fra_rdw : sel_fra_wb);
    (* keep = 1 *) wire next_fra_rdw_hi = !core_rst && (stall_ex_load ? pre_fra_rdw : sel_fra_wb);
    (* keep = 1 *) wire next_frb_rdw_lo = !core_rst && (stall_ex_load ? pre_frb_rdw : sel_frb_wb);
    (* keep = 1 *) wire next_frb_rdw_hi = !core_rst && (stall_ex_load ? pre_frb_rdw : sel_frb_wb);
    (* keep = 1 *) wire next_frc_rdw_lo = !core_rst && (stall_ex_load ? pre_frc_rdw : sel_frc_wb);
    (* keep = 1 *) wire next_frc_rdw_hi = !core_rst && (stall_ex_load ? pre_frc_rdw : sel_frc_wb);
    (* keep = 1 *) wire next_frs_rdw_lo = !core_rst && (stall_ex_load ? pre_frs_rdw : sel_frs_wb);
    (* keep = 1 *) wire next_frs_rdw_hi = !core_rst && (stall_ex_load ? pre_frs_rdw : sel_frs_wb);

    wire id_seq_set_now     = id_can_issue && id_multi_more && !(id_need_2uop_upd && !id_upd_phase) &&
                              (is_id_lmw || is_id_stmw || is_id_str);
    (* keep = 1 *) wire id_seq_act_noredir = hold_id && (id_seq_active      || id_seq_set_now);
    (* keep = 1 *) wire id_seq_rs_noredir  = hold_id && (id_seq_rs_active_r || (id_seq_set_now && (is_id_stmw || is_id_str)));

    wire  [2:0] next_lm_ea_lo = 3'(id_seq_add_a[2:0] + (id_seq_active ? (id_lm_do_pair ? 3'd0 : 3'd4) : (id_insn[2:0] + 3'd4)));

    wire ex_alu_done_pulse = (ex_kind == UOP_ALU) && ex_is_mul_div && alu_mul_div_done && !ex_hold_done_r;
    wire ex_fpu_done_pulse = (ex_kind == UOP_FPU) && fpu_valid     && !ex_hold_done_r;
    (* keep = 1 *) wire ex_alu_st_body  = !core_rst && ex_valid && !ex_alu_done_pulse &&
                                          (ex_alu_started || (alu_start && ex_is_mul_div));
    (* keep = 1 *) wire ex_fpu_st_body  = !core_rst && ex_valid && !ex_fpu_done_pulse &&
                                          (ex_fpu_started || (fpu_start && fpu_launch_ack));
    (* keep = 1 *) wire ex_hd_done_body = !core_rst && ex_valid &&
                                          (ex_hold_done_r || ex_alu_done_pulse || ex_fpu_done_pulse);
    (* keep = 1 *) wire next_ex_alu_started = stall_ex_unit & ex_alu_st_body;
    (* keep = 1 *) wire next_ex_fpu_started = stall_ex_unit & ex_fpu_st_body;
    (* keep = 1 *) wire next_ex_hold_done   = stall_ex_unit & ex_hd_done_body;
    (* keep = 1 *) wire [3:0] next_m2_sr_idx = core_rst ? 4'd0 : (stall_mem_pipe ? m2_sr_idx_r : m1_sr_ridx_r);
    (* keep = 1 *) wire mem_fast_spr_ok_lo = !mem_take_async_irq && !m2_sync_exc_r && mem_valid;
    (* keep = 1 *) wire mem_fast_spr_ok_hi = !mem_take_async_irq && !m2_sync_exc_r && mem_valid;

    // 1-LUT Shannon-expanded IF2/IFQ/MEM control registers (zero |ena / |sclr / |asdata LAB packing)
    wire       if2_push_noredir_w   = !core_rst && if2_valid && !ic_discard_r && !halt_fetch_on_exc;
    wire       if2_push_base_w      = !redir_valid && if2_push_noredir_w;
    wire       if2_push_icv_w       = if2_push_base_w;
    wire       if2_push_icnv_w      = if2_push_base_w    && !ic_inflight_r && (if2_exc_latched_r || odd_pf_can_hit);
    wire       if2_push_icv_cnt_w   = if2_push_noredir_w;
    wire       if2_push_icnv_cnt_w  = if2_push_noredir_w && !ic_inflight_r && (if2_exc_latched_r || odd_pf_can_hit);
    (* keep = 1 *) wire [1:0] ifq_cnt_icv_w  = (core_rst || m1_br_redir_ctl_r) ? 2'd0 :
                                               (({if2_push_icv_cnt_w,  ifq_pop_raw} == 2'b10) ? (ifq_cnt + 2'd1) :
                                               (({if2_push_icv_cnt_w,  ifq_pop_raw} == 2'b01) ? (ifq_cnt - 2'd1) : ifq_cnt));
    (* keep = 1 *) wire [1:0] ifq_cnt_icnv_w = (core_rst || m1_br_redir_ctl_r) ? 2'd0 :
                                               (({if2_push_icnv_cnt_w, ifq_pop_raw} == 2'b10) ? (ifq_cnt + 2'd1) :
                                               (({if2_push_icnv_cnt_w, ifq_pop_raw} == 2'b01) ? (ifq_cnt - 2'd1) : ifq_cnt));
    (* keep = 1 *) wire [1:0] next_ifq_cnt_w = mem_redirect_valid ? 2'd0 : (ic_valid ? ifq_cnt_icv_w : ifq_cnt_icnv_w);

    (* keep = 1 *) wire       if2_v_icv_w    = (core_rst || mem_redirect_valid) ? 1'b0 :
                                               (m1_br_redir_r ? m1_redir_fast_if2 :
                                               (ic_discard_r  ? if2_valid :
                                               (if1_adv_if_icv  ? 1'b1 : (if2_push_icv_w  ? 1'b0 : if2_valid))));
    (* keep = 1 *) wire       if2_v_icnv_w   = (core_rst || mem_redirect_valid) ? 1'b0 :
                                               (m1_br_redir_r ? m1_redir_fast_if2 :
                                               (ic_discard_r  ? if2_valid :
                                               (if1_adv_if_icnv ? 1'b1 : (if2_push_icnv_w ? 1'b0 : if2_valid))));
    (* keep = 1 *) wire next_if2_valid_w     = ic_valid ? if2_v_icv_w : if2_v_icnv_w;

    wire       odd_pf_inv_w      = core_rst || redir_valid || mux_ic_inv_req || ic_inv_v_local_r || snoop_tlbie_req || icfi_pulse_r;
    (* keep = 1 *) wire odd_pf_icnv_w = !odd_pf_inv_w && !if2_push_icnv_w && odd_pf_valid;
    wire       odd_pf_icv_hold_w = !odd_pf_inv_w && (ic_discard_r || !if2_valid || halt_fetch_on_exc) && odd_pf_valid;
    wire       odd_pf_arm_base_w = !odd_pf_inv_w && if2_valid && !ic_discard_r && !halt_fetch_on_exc &&
                                   !if2_exc_latched_r && !if2_pc[2] && !ic_fill_snooped &&
                                   ((hid0 & HID0_ICE) != 32'd0) && !if2_pred_taken_r;
    wire       odd_pf_icv_inf_w  = odd_pf_arm_base_w &&  ic_inflight_r && !if2_miss_ci_r;
    wire       odd_pf_icv_hit_w  = odd_pf_arm_base_w && !ic_inflight_r && !odd_pf_can_hit && !if2_iabr_r;
    wire       odd_pf_icv_ok_w   = odd_pf_icv_hold_w || odd_pf_icv_inf_w || odd_pf_icv_hit_w;
    wire       odd_pf_icv_nok_w  = odd_pf_icv_hold_w || odd_pf_icv_inf_w;
    (* keep = 1 *) wire odd_pf_icv_w        = (if_ok && !if_wimg[2]) ? odd_pf_icv_ok_w : odd_pf_icv_nok_w;
    (* keep = 1 *) wire next_odd_pf_valid_w = ic_valid ? odd_pf_icv_w : odd_pf_icnv_w;

    (* keep = 1 *) wire m1_vfwd_hold_w      = !core_rst && !exc_fire && m1_valid_fwd;
    (* keep = 1 *) wire m1_vfwd_step_w      = !core_rst && !exc_fire && !mem_ctx_resteer &&
                                              !trace_exc_pend_r && !m1_br_redir_r && ex_valid && !ex_wait_unit;
    (* keep = 1 *) wire next_m1_valid_fwd_w = stall_mem_pipe ? m1_vfwd_hold_w : m1_vfwd_step_w;

    // Severed from stall_mem_pipe & m2_need_lfs_sub_stg (when m2_lfs_stage_r==1, dc_inflight_r==0 && dc_req==0)
    // and replicated fo=1 per FF so all 9 registers co-pack directly into |d (zero |asdata)
    (* keep = 1 *) wire dc_inf_en_w       = !core_rst && !exc_fire && stall_mem_gate;
    (* keep = 1 *) wire next_dc_inflight_w = dc_inf_en_w && (
        dc_inflight_r ? !(!m2_split_xlat_cyc && dc_inflight_done)
                      :  (!m2_split_xlat_cyc && dc_req && !dc_fast_vipt_done)
    );
    wire [1:0] next_dc_inf_dw_w;
    wire [1:0] next_dc_inf_win_w;
    genvar gdci;
    generate
        for (gdci = 0; gdci < 2; gdci++) begin : g_dc_inf_rep
            (* keep = 1 *) wire ndw_b = dc_inf_en_w && (
                dc_inflight_r ? !(!m2_split_xlat_cyc && dc_inflight_done)
                              :  (!m2_split_xlat_cyc && dc_req && !dc_fast_vipt_done)
            );
            (* keep = 1 *) wire nwn_b = dc_inf_en_w && (
                dc_inflight_r ? !(!m2_split_xlat_cyc && dc_inflight_done)
                              :  (!m2_split_xlat_cyc && dc_req && !dc_fast_vipt_done)
            );
            assign next_dc_inf_dw_w[gdci]  = ndw_b;
            assign next_dc_inf_win_w[gdci] = nwn_b;
        end
    endgenerate
    wire       m1_fast_pre_ok_w   = !core_rst && !exc_fire && !mem_ctx_resteer && !trace_exc_pend_r && m1_valid &&
                                    ((hid0 & HID0_DCE) != 32'd0) && m1_fast_cand_base_r && !m1_was_stalled_r;
    (* keep = 1 *) wire m1_fast_rd_pre_w  = m1_fast_pre_ok_w && !m1_is_store && !m1_is_lwarx;
    (* keep = 1 *) wire m1_fast_wr_pre_w  = m1_fast_pre_ok_w &&  m1_is_store && !m1_is_stwcx;
    (* keep = 1 *) wire m2_fast_rd_hold_w = !core_rst && !exc_fire && !mem_in_progress && m2_fast_rd_cand_r;
    (* keep = 1 *) wire next_m2_fast_rd_w = stall_mem_pipe ? m2_fast_rd_hold_w : (d_ok && !d_wimg[2] && m1_fast_rd_pre_w);
    (* keep = 1 *) wire m2_fast_wr_hold_w = !core_rst && !exc_fire && !mem_in_progress && m2_fast_wr_cand_r;
    (* keep = 1 *) wire next_m2_fast_wr_w = stall_mem_pipe ? m2_fast_wr_hold_w : (d_ok && !d_wimg[2] && m1_fast_wr_pre_w);
    wire       _unused_if2_shannon = &{1'b0, if2_ic_hit_now, if1_advance_no_redir, ifq_pop};

    (* keep = 1 *) wire ex_save_upd_ea_w = ex_valid && (ex_kind == UOP_LSU) && !ex_retire && !ex_is_lmw_stmw && !ex_is_str;
    (* keep = 1 *) wire ex_upd_ea_en_lo  = !stall_mem_ex_u && !ex_wait_unit_raw && ex_save_upd_ea_w;
    (* keep = 1 *) wire ex_upd_ea_en_hi  = !stall_mem_ex_u && !ex_wait_unit_raw && ex_save_upd_ea_w;

    // Reset-free datapath payload registers (1-LUT or unconditional clock enables, zero SCLR)
    always_ff @(posedge clk) begin
        ex_alu_started    <= next_ex_alu_started;
        ex_fpu_started    <= next_ex_fpu_started;
        ex_hold_done_r    <= next_ex_hold_done;
        m2_sr_idx_r       <= next_m2_sr_idx;
        ifetch_commit_set <= if2_pc[16:12];
        ifetch_commit_way <= ic_inflight_r ? if2_miss_hit_way_r : if_hit_way;
        data_commit_set   <= m2_dtlb_set_r;
        data_commit_way   <= m2_dtlb_hit_way_r;

        rdw_wd_e         <= wb_gpr_wd_e;
        rdw_wd_o         <= wb_gpr_wd_o;
        fpr_rdw_data     <= wb_fpr_wdata;
        bcast_icbi_paddr <= m2_d_pa_r;

        if (snoop_icbi_valid && ic_inv_req)
            pend_icbi_paddr <= ic_inv_paddr;

        if2_pred_targ_r  <= next_if2_pred_targ;
        if2_iabr_lo_r    <= next_if2_iabr_lo_w;
        if2_iabr_hi_r    <= next_if2_iabr_hi_w;
        if2_pred_taken_r <= next_if2_pred_tkn_w;
        if2_btb_hit_r    <= next_if2_btb_hit_w;
        if2_btb_bht_r    <= next_if2_bht_w;
        if2_ras_tos_r    <= next_if2_rtos_w;
        for (int b = 0; b < 4; b++) begin
            if (if1_launch_pc_b[b])
                if2_pc[b*8 +: 8] <= if1_prime_pc[b*8 +: 8];
        end

        if (!halt_fetch_on_exc && !if2_exc_latched_r) begin
            if_exc_iabr_r  <= if2_iabr_r;
            if_exc_fault_r <= if_fault;
            if_exc_vsid_r  <= if_icmp[30:7];
            if_exc_key_r   <= if_key;
            if_exc_way_r   <= if_way;
        end

        for (int b = 0; b < 4; b++) begin
            if (ifq_en0_ib[b])
                ifq[0].insn[b*8 +: 8] <= ifq0_next_w.insn[b*8 +: 8];
            if (ifq_en1_ib[b])
                ifq[1].insn[b*8 +: 8] <= ifq1_next_w.insn[b*8 +: 8];
        end
        if (ifq_en0_rom_w)
            ifq0_op31_q <= ifq0_op31_rom[ifq0_rom_addr];
        if (ifq_en0_op_rom_w)
            ifq0_op_q   <= ifq0_op_rom[ifq0_op_rom_addr];
        if (ifq_en0_pc_w)
            ifq[0].pc <= ifq0_next_w.pc;
        if (ifq_en0_targ_w)
            ifq[0].pred_target <= ifq0_next_w.pred_target;
        ifq[0].btb_bht <= ifq_en0_flg_w ? ifq0_next_w.btb_bht : ifq[0].btb_bht;
        ifq[0].ras_tos <= ifq_en0_flg_w ? ifq0_next_w.ras_tos : ifq[0].ras_tos;
        if (ifq_en0_flg_w) begin
            ifq[0].has_exc    <= ifq0_next_w.has_exc;
            ifq[0].pred_taken <= ifq0_next_w.pred_taken;
            ifq[0].btb_hit    <= ifq0_next_w.btb_hit;
        end
        if (ifq_en1_pc_w)
            ifq[1].pc <= ifq1_next_w.pc;
        if (ifq_en1_targ_w)
            ifq[1].pred_target <= ifq1_next_w.pred_target;
        ifq[1].btb_bht <= ifq_en1_flg_w ? ifq1_next_w.btb_bht : ifq[1].btb_bht;
        ifq[1].ras_tos <= ifq_en1_flg_w ? ifq1_next_w.ras_tos : ifq[1].ras_tos;
        if (ifq_en1_flg_w) begin
            ifq[1].has_exc    <= ifq1_next_w.has_exc;
            ifq[1].pred_taken <= ifq1_next_w.pred_taken;
            ifq[1].btb_hit    <= ifq1_next_w.btb_hit;
        end
        if (ifq_cnt != 2'd3) begin
            ifq[2].pc          <= if2_q_in.pc;
            ifq[2].has_exc     <= if2_q_in.has_exc;
            ifq[2].pred_taken  <= if2_q_in.pred_taken;
            ifq[2].pred_target <= if2_q_in.pred_target;
            ifq[2].btb_hit     <= if2_q_in.btb_hit;
            ifq[2].btb_bht     <= if2_q_in.btb_bht;
            ifq[2].ras_tos     <= if2_q_in.ras_tos;
        end
        if (ifq_en2_ilo_w)
            ifq[2].insn[15:0]  <= ifq2_next_insn[15:0];
        if (ifq_en2_ihi_w)
            ifq[2].insn[31:16] <= ifq2_next_insn[31:16];

        if (!odd_pf_valid && !if2_pc[2])
            odd_pf_insn <= ic_rdata_odd;

        if (!hold_id) begin
            id_pc          <= ifq_head_entry.pc;
            id_insn        <= ifq_head_entry.insn;
            id_pre_r       <= ifq_pre0;
            id_br_targ_w_r <= ifq_br_targ_w;
            id_pred_taken  <= ifq_head_entry.pred_taken;
            id_pred_target <= ifq_head_entry.pred_target;
            id_btb_hit     <= ifq_head_entry.btb_hit;
            id_btb_bht     <= ifq_head_entry.btb_bht;
            id_ras_tos     <= ifq_head_entry.ras_tos;
        end

        if (id_can_issue && id_multi_more && !(id_need_2uop_upd && !id_upd_phase)) begin
            id_seq_ea <= next_id_seq_ea;
            if (is_id_lmw || is_id_stmw) begin
                id_seq_reg <= next_id_seq_reg;
            end else if (is_id_str) begin
                id_seq_bytes_rem <= id_str_cur_rem - 8'd1;
                if (id_str_cur_b == 2'd3) begin
                    id_seq_bidx <= 2'd0;
                    id_seq_reg  <= id_cur_rs_arch + 5'd1;
                end else begin
                    id_seq_bidx <= id_str_cur_b + 2'd1;
                    id_seq_reg  <= id_cur_rs_arch;
                end
            end
        end

        if (!ex_skid_valid)
            ex_skid_r <= id_uop_bundle;
        else if (wb_valid)
            ex_skid_r <= ex_skid_wb;

        if (ex_upd_ea_en_lo) ex_saved_upd_ea[15:0]  <= ex_ea[15:0];
        if (ex_upd_ea_en_hi) ex_saved_upd_ea[31:16] <= ex_ea[31:16];
        if (stall_ex_load) begin
            ex_r       <= ex_skid_valid ? ex_skid_wb            : id_uop_bundle;
            ex_br_bi_r <= ex_skid_valid ? ex_skid_r.insn[20:16] : id_insn[20:16];
            {ex_frs, ex_fra, ex_frb, ex_frc} <= pre_fpr_idx;
        end
        ex_cr_arch_bit_r    <= next_ex_cr_arch_bit;
        ex_fra_sel_rdw_r    <= next_fra_rdw_lo;
        ex_fra_sel_rdw_hi_r <= next_fra_rdw_hi;
        ex_frb_sel_rdw_r    <= next_frb_rdw_lo;
        ex_frb_sel_rdw_hi_r <= next_frb_rdw_hi;
        ex_frc_sel_rdw_r    <= next_frc_rdw_lo;
        ex_frc_sel_rdw_hi_r <= next_frc_rdw_hi;
        ex_frs_sel_rdw_r    <= next_frs_rdw_lo;
        ex_frs_sel_rdw_hi_r <= next_frs_rdw_hi;
        ex_r.ra_val         <= stall_ex_load_fwd ? next_ex_in_ra : fwd_ex_ra;
        ex_r.rb_val         <= stall_ex_load_fwd ? next_ex_in_rb : fwd_ex_rb;
        ex_r.rs_val         <= stall_ex_load_fwd ? next_ex_in_rs : fwd_ex_rs;
        {ex_ra_sel_m1,    ex_ra_sel_m2}                            <= next_ex_ra_m12_lo;
        {ex_ra_sel_m1_hi, ex_ra_sel_m2_hi}                         <= next_ex_ra_m12_hi;
        ex_ra_wbs_sel                                              <= next_ex_ra_wbs_lo;
        ex_ra_wbs_sel_hi                                           <= next_ex_ra_wbs_hi;
        {ex_dmmu_ra_m1,    ex_dmmu_ra_m2,    ex_dmmu_ra_wbs}       <= next_ex_dmmu_ra_fwd;
        {ex_dmmu_ra_m1_hi, ex_dmmu_ra_m2_hi, ex_dmmu_ra_wbs_hi}    <= next_ex_dmmu_ra_fwd_hi;
        {ex_rb_sel_m1,    ex_rb_sel_m2}                            <= next_ex_rb_m12_lo;
        {ex_rb_sel_m1_hi, ex_rb_sel_m2_hi}                         <= next_ex_rb_m12_hi;
        ex_rb_wbs_sel                                              <= next_ex_rb_wbs_lo;
        ex_rb_wbs_sel_hi                                           <= next_ex_rb_wbs_hi;
        {ex_dmmu_rb_m1,    ex_dmmu_rb_m2,    ex_dmmu_rb_wbs}       <= next_ex_dmmu_rb_fwd;
        {ex_dmmu_rb_m1_hi, ex_dmmu_rb_m2_hi, ex_dmmu_rb_wbs_hi}    <= next_ex_dmmu_rb_fwd_hi;
        {ex_rs_sel_m1,     ex_rs_sel_m2}                           <= next_ex_rs_m12_lo;
        {ex_rs_sel_m1_hi,  ex_rs_sel_m2_hi}                        <= next_ex_rs_m12_hi;
        {ex_rs_sel_m1_alo, ex_rs_sel_m2_alo}                       <= next_ex_rs_m12_alo;
        {ex_rs_sel_m1_ahi, ex_rs_sel_m2_ahi}                       <= next_ex_rs_m12_ahi;
        ex_rs_wbs_sel                                              <= next_ex_rs_wbs_lo;
        ex_rs_wbs_sel_hi                                           <= next_ex_rs_wbs_hi;
        ex_rs_wbs_sel_alo                                          <= next_ex_rs_wbs_alo;
        ex_rs_wbs_sel_ahi                                          <= next_ex_rs_wbs_ahi;

        if (!stall_mem_m1_dp0) begin
            m1_pc                <= ex_pc;
            m1_next_pc           <= next_m1_npc_w;
            m1_insn              <= ex_insn;
            m1_rd                <= ex_rd;
            m1_sr_ridx_r         <= ex_sr_ridx_w;
            m1_is_mfsr_r         <= (ex_kind == UOP_SYS) && (ex_insn[31:26] == 6'd31) &&
                                    (ex_xo10 == 10'd595 || ex_xo10 == 10'd659) &&
                                    !ex_has_if_exc && !ex_exc_illegal && !ex_exc_priv && !ex_exc_no_fpu;
            m1_xo10              <= ex_xo10;
            m1_spr_num           <= ex_spr_num;
            m1_spr_rmap_r        <= ex_spr_rmap;
            m1_spr_ra_r          <= ((ex_kind == UOP_SYS) && (ex_insn[31:26] == 6'd31) &&
                                     (ex_xo10 == 10'd978 || ex_xo10 == 10'd1010)) ? 5'd22 :
                                    ((ex_spr_num == SPR_HASH1 || ex_spr_num == SPR_HASH2) ? 5'd27 : ex_spr_rmap[4:0]);
            m1_rb_val            <= fwd_ex_rb;
            m1_ea                <= ex_ea;
            m1_ea_lo_r           <= ex_ea[2:0];
            m1_lsu_size          <= ex_lsu_size;
            m1_is_str            <= ex_is_str;
            m1_str_bidx          <= ex_str_bidx;
            m1_str_wr_reg        <= ex_str_wr_reg;
            m1_split_bytes0      <= (!ex_lm_pair && !ex_is_lmw_stmw && !ex_is_str &&
                                     (ex_lsu_size != 4'd0) && (ex_end_off > 4'd8)) ?
                                    (4'd8 - {1'b0, ex_ea[2:0]}) : 4'd0;
            m1_old_ras_tos_r     <= ex_r.ras_tos;
            m1_btb_waddr_r       <= ex_btb_waddr;
            m1_btb_wdata_r       <= ex_btb_wdata;
            m1_gpr_wa_e          <= ex_r.m1_gpr_phys[5:1];
            m1_gpr_wa_odd_r      <= ex_r.m1_gpr_phys[0];
            m1_fpr_wa            <= ex_rd;
            m1_lm_pair           <= ex_lm_pair;
        end

        if (!stall_mem_m1_dp2) begin
            logic dp_early_exc;
            dp_early_exc     = ex_has_if_exc || ex_exc_illegal || ex_exc_priv || ex_exc_no_fpu;
            m1_kind          <= ex_kind;
            m1_sys_rd_kind_r <= ex_sys_rd_kind;
            m1_is_first_uop  <= ex_is_first_uop;
            m1_retire        <= ex_retire;
            m1_exc_illegal   <= ex_exc_illegal;
            m1_exc_priv      <= ex_exc_priv;
            m1_exc_no_fpu    <= ex_exc_no_fpu;
            m1_br_taken      <= ex_br_taken;
            m1_is_stfs_r     <= ex_is_fp_mem && (ex_lsu_size == 4'd4) && !ex_is_stfiwx;
            m1_is_store      <= ex_is_store;
            m1_is_fp_mem     <= ex_is_fp_mem;
            m1_is_signed     <= ex_is_signed;
            m1_is_byterev    <= ex_is_byterev;
            m1_is_lwarx      <= ex_is_lwarx;
            m1_is_stwcx      <= ex_is_stwcx;
            m1_is_dcbz       <= ex_is_dcbz;
            m1_is_dcbi       <= ex_is_dcbi;
            m1_is_dcbf       <= ex_is_dcbf;
            m1_is_dcbst      <= ex_is_dcbst;
            m1_is_icbi       <= ex_is_icbi;
            m1_is_hint       <= ex_is_hint;
            m1_is_lmw_stmw   <= ex_is_lmw_stmw;
            m1_alu_rc_1cyc   <= (ex_kind == UOP_ALU) && !dp_early_exc && !ex_r.is_mul_div && ex_r.alu_rc_1cyc_h;
            m1_alu_cmp_1cyc  <= !dp_early_exc && (
                                ((ex_kind == UOP_ALU) && (ex_r.is_mul_div ? (ex_hold_done_r ? ex_hold_cr_we : alu_mc_cr_we) : ex_r.alu_cmp_1cyc_h)) ||
                                ((ex_kind == UOP_FPU) && (ex_hold_done_r ? ex_hold_cr_we : fpu_cr_we)));
            m1_fpr_we        <= 1'b0;
            m1_cr_we         <= 1'b0;
            m1_xer_we        <= 1'b0;
            m1_lr_we         <= 1'b0;
            m1_ctr_we        <= 1'b0;
            m1_fpscr_we      <= 1'b0;
            if (!dp_early_exc) begin
                unique case (ex_kind)
                    UOP_ALU: begin
                        if (ex_hold_done_r) begin
                            m1_cr_we  <= ex_hold_cr_we;
                            m1_xer_we <= ex_hold_xer_we;
                        end else if (ex_r.is_mul_div) begin
                            m1_cr_we  <= alu_mc_cr_we;
                            m1_xer_we <= alu_mc_xer_we;
                        end else begin
                            m1_cr_we  <= ex_r.alu_rc_1cyc_h || ex_r.cr_nonbr_haz_h;
                            m1_xer_we <= alu_xer_we_1cyc;
                        end
                    end
                    UOP_BRANCH: begin
                        m1_lr_we  <= ex_br_lr_we;
                        m1_ctr_we <= ex_br_ctr_we;
                    end
                    UOP_FASTSPR: begin
                        if (ex_xo10 != 10'd339) begin
                            unique case (ex_spr_num)
                                SPR_XER: m1_xer_we <= 1'b1;
                                SPR_LR:  m1_lr_we  <= 1'b1;
                                default: m1_ctr_we <= 1'b1;
                            endcase
                        end
                    end
                    UOP_FPU: begin
                        if (ex_hold_done_r) begin
                            m1_fpr_we   <= ex_hold_fpr_we;
                            m1_fpscr_we <= ex_hold_fpscr_we;
                            m1_cr_we    <= ex_hold_cr_we;
                        end else if (fpu_valid) begin
                            m1_fpr_we   <= fpu_fpr_we;
                            m1_fpscr_we <= fpu_fpscr_we;
                            m1_cr_we    <= fpu_cr_we;
                        end
                    end
                    default: ;
                endcase
            end
        end

        if (!stall_mem_m1_dp1) begin
            m1_alu_so_r          <= alu_next_so_1cyc;
            m1_cmp_crfd_r        <= (ex_kind == UOP_FPU) ? (ex_hold_done_r ? ex_hold_crfd : fpu_cr_out[6:4])
                                                         : (ex_r.is_mul_div ? 3'd0 : ex_rd[4:2]);
            m1_cmp_cr4_r         <= (ex_kind == UOP_FPU) ? (ex_hold_done_r ? ex_hold_cr4  : fpu_cr_out[3:0])
                                                         : (ex_r.is_mul_div ? (ex_hold_done_r ? ex_hold_cr4 : alu_mc_cr_out[31:28]) : alu_cmp_cr4);
            m1_trap_lt_s_r       <= alu_trap_lt_s;
            m1_trap_lt_u_r       <= alu_trap_lt_u;
            m1_trap_eq_hi_r      <= alu_trap_eq_hi;
            m1_trap_eq_lo_r      <= alu_trap_eq_lo;
            m1_data64_r          <= next_m1_data64_w;
            m1_stfs_zero_r       <= ex_stfs_zero;
            m1_stfs_sub_r        <= ex_stfs_sub;
            m1_stfs_inf_r        <= ex_stfs_inf;
            m1_stfs_m24_r        <= ex_stfs_m24;
            m1_stfs_sh_lo_r      <= ex_stfs_sh[1:0];
            m1_gpr_wd            <= next_m1_gpr_wd;
            m1_cr_val            <= ((ex_kind == UOP_ALU) && ex_r.is_mtcrf_mcrxr) ? alu_cr_explicit_out : fwd_ex_cr;
            m1_ctr_val           <= (ex_kind == UOP_BRANCH) ? ex_br_ctr_val : fwd_ex_rs;
            m1_aux_spr_val       <= next_m1_aux_spr;
        end

        if (ex_valid && !ex_hold_done_r) begin
            if ((ex_kind == UOP_ALU) && ex_is_mul_div && alu_mul_div_done) begin
                ex_hold_fpr_wd <= {alu_mc_xer_out, alu_mc_gpr_wdata};
                ex_hold_crfd   <= 3'd0;
                ex_hold_cr4    <= alu_mc_cr_out[31:28];
            end else if ((ex_kind == UOP_FPU) && fpu_valid) begin
                ex_hold_fpr_wd    <= fpu_fpr_wdata;
                ex_hold_fpscr_val <= fpu_fpscr_out;
                ex_hold_crfd      <= fpu_cr_out[6:4];
                ex_hold_cr4       <= fpu_cr_out[3:0];
            end
        end

        if (!m2_lfs_stage_r && (!mem_split_phase || m2_part0_split_b1_we))
            mem_part0_rd <= (!mem_split_phase && (mem_split_bytes0 != 4'd0)) ? mem_dc_dw : mem_load_ext;

        m2_lfs_lz_r <= f32_frac_lz23(mem_part0_rd[22:0]);

        if (!trace_exc_pend_r) begin
            trace_exc_ip_r       <= msr_ip;
            trace_exc_next_msr_r <= exc_next_msr_trace;
            trace_save_pc_r      <= mem_next_pc;
            trace_save_msr_r     <= msr[15:0];
        end

        if (m2_xlat_dp_en) begin
            m2_ea_set_r  <= m2_split_xlat_cyc ? mem_mmu_ea[11:5] : m1_ea[11:5];
            m2_d_pa_r    <= d_pa;
            m2_d_vsid_r  <= d_dcmp[30:7];
        end

        if (!stall_mem_pipe_gwd)
            mem_gpr_wd <= dc_m1_fast_ld32;

        if (!stall_mem_pipe_dp) begin
            m2_spr_live_r <= m1_spr_live_val;
            mem_data64_r  <= (m1_kind == UOP_FPU) ? m1_data64_r : m1_store_fmt80[63:0];
            mem_be0       <= m1_store_fmt80[79:72];
            mem_be1_r     <= m1_store_fmt80[71:64];
        end
        m2_slow_ld_wd_r <= next_m2_slow_ld_wd;
        m2_slow_ld_sr_r <= next_m2_slow_ld_sr;

        if (!stall_mem_pipe_dp1) begin
            m2_sys_rd_kind_r <= m1_valid ? m1_sys_rd_kind : 3'd0;
            m2_exc_spr_src_r <= m1_exc_spr_src_c;
            m2_exc_a_ra_r    <= m1_exc_a_ra_w;
            m2_exc_b_ra_r    <= m1_exc_b_ra_w;
            m2_spr_wmap_r    <= m1_spr_rmap;
            m2_spr_ra_r      <= m1_spr_ra_r;
            mem_pc           <= m1_pc;
            mem_next_pc      <= m1_next_pc;
            mem_insn         <= m1_insn;
            mem_rd           <= m1_rd;
            mem_xo10         <= m1_xo10;
            mem_spr_num      <= m1_spr_num;
            mem_rb_val       <= m1_rb_val;
            mem_cr_val       <= m1_eff_cr_val;
            mem_aux_spr_val  <= m1_aux_spr_val;
            mem_ctr_val      <= m1_ctr_val;
            mem_retire       <= m1_retire;
            mem_br_taken     <= m1_br_taken;
            mem_fpr_wa       <= m1_fpr_wa;
            mem_ea_lo_r      <= m1_ea_lo_r;
            mem_is_signed    <= m1_is_signed;
            mem_is_byterev   <= m1_is_byterev;
            mem_str_bidx     <= m1_str_bidx;
            mem_lsu_size     <= m1_lsu_size;
            mem_split_bytes0 <= m1_split_bytes0;
            if (m1_lsu_gpr_wr_w || (m1_sys_rd_kind != 3'd0)) begin
                mem_gpr_wa_e <= m1_wa_rd_p[5:1];
                mem_gpr_wa_o <= (m1_lsu_gpr_wr_w && m1_lm_pair) ? m1_wa_rd_po[5:1] : m1_wa_rd_p[5:1];
            end else begin
                mem_gpr_wa_e <= m1_gpr_wa_e;
                mem_gpr_wa_o <= m1_gpr_wa_o;
            end
        end

        if (m2_xlat_flg_en) begin
            m2_d_ci_r         <= d_wimg[2];
            m2_d_fault_r      <= d_fault;
            m2_d_wr_r         <= m2_split_xlat_cyc ? mem_is_store : m1_dmmu_wr;
            m2_dsi_direct_r   <= d_dsi_direct_store;
            m2_d_key_r        <= d_key;
            m2_d_way_r        <= d_way;
            m2_dtlb_hit_r     <= d_tlb_hit;
            m2_dtlb_hit_way_r <= d_hit_way;
            m2_dtlb_set_r     <= m2_split_xlat_cyc ? mem_mmu_ea[16:12] : m1_ea[16:12];
        end

        if (!stall_mem_pipe_dp2) begin
            mem_kind          <= m1_kind;
            mem_is_first_uop  <= m1_is_first_uop;
            mem_has_if_exc    <= m1_has_if_exc;
            mem_exc_illegal   <= m1_exc_illegal;
            mem_exc_priv      <= m1_exc_priv;
            mem_exc_no_fpu    <= m1_exc_no_fpu;
            mem_exc_trap      <= m1_exc_trap;
            if (m1_lsu_gpr_wr_w) begin
                if (m1_lm_pair) begin
                    mem_gpr_we_e <= 1'b1;
                    mem_gpr_we_o <= 1'b1;
                end else begin
                    mem_gpr_we_e <= !m1_wa_rd_p[0];
                    mem_gpr_we_o <=  m1_wa_rd_p[0];
                end
            end else if (m1_sys_rd_kind != 3'd0) begin
                mem_gpr_we_e <= !m1_wa_rd_p[0];
                mem_gpr_we_o <=  m1_wa_rd_p[0];
            end else begin
                mem_gpr_we_e <= m1_gpr_we_e;
                mem_gpr_we_o <= m1_gpr_we_o;
            end
            mem_fpr_we        <= m1_fpr_we;
            mem_cr_we         <= m1_cr_we;
            mem_xer_we        <= m1_xer_we;
            mem_lr_we         <= m1_lr_we;
            mem_ctr_we        <= m1_ctr_we;
            mem_fpscr_we      <= m1_fpscr_we;
            mem_is_store      <= m1_is_store;
            mem_is_fp_mem     <= m1_is_fp_mem;
            mem_is_lwarx      <= m1_is_lwarx;
            mem_is_stwcx      <= m1_is_stwcx;
            mem_is_dcbz       <= m1_is_dcbz;
            mem_is_dcbi       <= m1_is_dcbi;
            mem_is_dcbf       <= m1_is_dcbf;
            mem_is_dcbst      <= m1_is_dcbst;
            mem_is_icbi       <= m1_is_icbi;
            mem_lm_pair       <= m1_lm_pair;
            mem_is_str        <= m1_is_str;
        end

        // Unconditional every-cycle WB datapath payload registers (zero mem_commit_clean |ena, zero SCLR)
        wb_gpr_wa_e  <= mem_gpr_wa_e;
        wb_gpr_wa_o  <= mem_gpr_wa_o;
        wb_gpr_wd_e    <= wb_next_wd_dp;
        wb_gpr_wd_o    <= wb_is_lm_pair_dp ? mem_dc_dw[31:0] : wb_next_wd_dp;
        wb_dtlb_wd_e   <= wb_next_wd_dp;
        wb_dtlb_wd_o   <= wb_is_lm_pair_dp ? mem_dc_dw[31:0] : wb_next_wd_dp;
        wb_fpr_wa      <= wb_is_fp_ld_dp ? mem_rd        : mem_fpr_wa;
        wb_fpr_wdata   <= wb_is_fp_ld_dp ? mem_load_fval : mem_data64_r;
        wb_dbg_pc      <= wb_post_pc;
        wb_dbg_msr     <= wb_post_msr;
        wb_dbg_insn    <= mem_insn;
        m2_spr_valid_r <= next_m2_spr_valid_w;
        m2_spr_rdw_r   <= next_m2_spr_rdw_w;
        ifq_cnt        <= next_ifq_cnt_w;
        if2_valid      <= next_if2_valid_w;
        odd_pf_valid   <= next_odd_pf_valid_w;
        m1_valid_fwd   <= next_m1_valid_fwd_w;
        dc_inflight_r     <= next_dc_inflight_w;
        dc_inflight_dw_r  <= next_dc_inf_dw_w;
        dc_inflight_win_r <= next_dc_inf_win_w;
        pause_req_loc_r   <= !core_rst && pause_req;
        m2_fast_rd_cand_r <= next_m2_fast_rd_w;
        m2_fast_wr_cand_r <= next_m2_fast_wr_w;
    end

    wire  [1:0] ras_upd_tkn_w     = (!m1_br_redir_r || m1_redir_fast_if2)
        ? (if1_btb_is_call ? (eff_ras_tos + 2'd1) : (if1_btb_is_ret ? (eff_ras_tos - 2'd1) : eff_ras_tos))
        : eff_ras_tos;
    wire        ras_rst_or_mred   = core_rst || mem_redirect_valid;
    wire  [1:0] ras_hold_w        = core_rst ? 2'd0 : ras_tos;
    (* keep = 1 *) wire [1:0] ras_icv_tkn_b   = ras_rst_or_mred ? ras_hold_w : ((m1_br_redir_r || if1_adv_if_icv)  ? ras_upd_tkn_w : ras_tos);
    (* keep = 1 *) wire [1:0] ras_icv_ntkn_b  = ras_rst_or_mred ? ras_hold_w : ((m1_br_redir_r || if1_adv_if_icv)  ? eff_ras_tos   : ras_tos);
    (* keep = 1 *) wire [1:0] ras_icnv_tkn_b  = ras_rst_or_mred ? ras_hold_w : ((m1_br_redir_r || if1_adv_if_icnv) ? ras_upd_tkn_w : ras_tos);
    (* keep = 1 *) wire [1:0] ras_icnv_ntkn_b = ras_rst_or_mred ? ras_hold_w : ((m1_br_redir_r || if1_adv_if_icnv) ? eff_ras_tos   : ras_tos);
    wire [1:0] next_ras_tos_w;
    genvar grt;
    generate
        for (grt = 0; grt < 2; grt++) begin : g_ras_tos_mux
            (* keep = 1 *) wire rtos_b = ic_valid
                ? (if1_pred_taken ? ras_icv_tkn_b[grt]  : ras_icv_ntkn_b[grt])
                : (if1_pred_taken ? ras_icnv_tkn_b[grt] : ras_icnv_ntkn_b[grt]);
            assign next_ras_tos_w[grt] = rtos_b;
        end
    endgenerate

    (* keep = 1 *) wire ex_fpu_want_stay    = ex_fpu_want_r && ex_valid && !(fpu_start && fpu_launch_ack) &&
                                              !((ex_kind == UOP_FPU) && fpu_valid);
    (* keep = 1 *) wire ex_fw_hold_or_skid  = !core_rst && !redir_valid &&
                                              (stall_ex ? ex_fpu_want_stay : (ex_skid_valid && ex_skid_r.wait_fpu_op));
    (* keep = 1 *) wire ex_fw_id_en         = !core_rst && !redir_valid && !stall_ex && !ex_skid_valid &&
                                              id_valid && !m1_br_redir_r && id_uop_bundle.wait_fpu_op;
    (* keep = 1 *) wire next_ex_fpu_want_w  = ex_fw_hold_or_skid || (ex_fw_id_en && id_can_issue);

    // Main Sequential Pipeline & Architectural State Machine
    always_ff @(posedge clk) begin
        for (int b = 0; b < 4; b++) begin
            if (if1_pc_en_b[b])
                if1_pc[b*8 +: 8] <= next_if1_pc[b*8 +: 8];
        end
        ras_tos              <= next_ras_tos_w;
        if1_btb_suppressed_r <= core_rst || mem_redirect_valid;
        btb_prev_we_r        <= !core_rst && btb_ram_we;
        btb_prev_waddr_r     <= btb_ram_waddr;
        m1_br_redir_r        <= next_m1_br_redir;
        m1_br_redir_pc_r     <= next_m1_br_redir_pc;
        m1_br_redir_btb_r    <= next_m1_br_redir_btb;
        m1_br_redir_pt_r     <= next_m1_br_redir_pt;
        m1_br_redir_if_r     <= next_m1_br_redir_if;
        m1_br_redir_ctl_r    <= next_m1_br_redir_ctl;
        m1_btb_we_r          <= next_m1_btb_we;
        cr                   <= next_cr_w;
        ic_abort_miss_r <= !core_rst && ic_req && !ic_valid && (mem_redirect_valid || if2_raw_exc);
        ifetch_commit   <= next_ifetch_commit_w;
        ex_fpu_want_r   <= next_ex_fpu_want_w;
        data_commit     <= 1'b0;
        bcast_tlbie_req <= 1'b0;
        bcast_tlbie_set <= 5'd0;
        bcast_icbi_req  <= 1'b0;

        if (core_rst) begin
            // Architectural state
            ext_irq_r          <= 1'b0;
            smi_irq_r          <= 1'b0;
            ext_posted_empty_r <= ext_posted_empty;
            msr              <= MSR_IP;
            xer              <= 32'd0;
            lr               <= 32'd0;
            ctr              <= 32'd0;
            fpscr            <= 32'd0;
            dec              <= 32'hFFFF_FFFF;
            sdr1             <= 32'd0;
            srr0_valid_r     <= 1'b0;
            srr1_valid_r     <= 1'b0;
            srr1_way_r       <= 1'b0;
            for (int i = 0; i < 4; i++) begin
                ibatu[i] <= 32'd0;
                ibatl[i] <= 32'd0;
                dbatu[i] <= 32'd0;
                dbatl[i] <= 32'd0;
            end
            tb               <= 64'd0;
            dec_pending      <= 1'b0;
            soft_rst_pending <= 1'b0;
            hid0             <= 32'd0;
            iabr             <= 32'd0;
            spr_m10k_valid_r <= 32'd0;
            exc_spr_valid_r  <= 7'd0;
            exc_hash_mask_r  <= 9'd0;

            // BTB epoch, RAS & pending icbi
            btb_epoch       <= 2'd1;
            btb_clr_busy    <= 1'b1;
            btb_clr_idx     <= 7'd0;
            pend_icbi_valid <= 1'b0;

            // IF1 / IF2 / IF3 (ifq) & shared IF fault latch (pure payload FFs omit SCLR for LAB packing)
            if2_ras_push_pend_r <= 1'b0;
            if2_miss_tlb_hit_r  <= 1'b0;
            if2_miss_hit_way_r  <= 1'b0;
            if2_miss_ci_r       <= 1'b0;
            if2_exc_latched_r   <= 1'b0;
            ic_inflight_r       <= 1'b0;
            ic_discard_r        <= 1'b0;

            // ID
            id_valid           <= 1'b0;
            id_has_if_exc      <= 1'b0;
            id_seq_active      <= 1'b0;
            id_seq_rs_active_r <= 1'b0;
            id_seq_pair_ok_r   <= 1'b0;
            id_upd_phase       <= 1'b0;

            gpr_raddr_a_phys_r <= 6'd0;
            gpr_raddr_b_phys_r <= 6'd0;
            gpr_raddr_s_phys_r <= 6'd0;
            rdw_we_e_r         <= 1'b0; rdw_we_o_r <= 1'b0;
            rdw_wa_e_r         <= 5'd0; rdw_wa_o_r <= 5'd0;

            // ex_skid & EX
            ex_skid_valid     <= 1'b0;
            ex_valid          <= 1'b0;
            ex_hold_fpr_we    <= 1'b0;
            ex_hold_cr_we     <= 1'b0;
            ex_hold_xer_we    <= 1'b0;
            ex_hold_fpscr_we  <= 1'b0;

            // MEM1 (pure datapath payload FFs live in reset-free block above)
            m1_valid               <= 1'b0;
            m1_may_redir_r         <= 1'b0;
            m1_was_stalled_r       <= 1'b0;
            m1_ras_push_r          <= 1'b0;
            m1_ras_pop_r           <= 1'b0;
            m1_is_fast_gpr_ld_r    <= 1'b0;
            m1_is_slow_gpr_load_r  <= 1'b0;
            m1_is_fp_prod_r        <= 1'b0;
            m1_needs_dc_r          <= 1'b0;
            m1_dc_eval_ok_r        <= 1'b0;
            m1_fast_cand_base_r    <= 1'b0;
            m1_align_err_r         <= 1'b0;
            m1_dmmu_req_r          <= 1'b0;
            m1_has_if_exc          <= 1'b0;
            m1_is_trap_r           <= 1'b0;
            m1_gpr_we_e            <= 1'b0; m1_gpr_we_o <= 1'b0; m1_fwd_m2_we_r <= 1'b0;

            // MEM2
            mem_valid              <= 1'b0;
            mem_valid_lsu          <= 1'b0;
            mem_valid_fwd          <= 1'b0;
            m2_may_redir_r         <= 1'b0;
            m2_is_ctx_resteer_op_r <= 1'b0;
            m2_needs_full_drain_r  <= 1'b0;
            m2_needs_ext_drain_r   <= 1'b0;
            m2_fast_gpr_ld_r       <= 1'b0;
            m2_is_scalar_gpr_ld_r  <= 1'b0;
            m2_is_lm_pair_ld_r     <= 1'b0;
            m2_is_split_lsu_r      <= 1'b0;
            m2_fast_ld_staged_r    <= 1'b0;
            m2_clean_sys31_r       <= 1'b0;
            m2_clean_rfi_r         <= 1'b0;
            m2_clean_isync_r       <= 1'b0;
            m2_is_tlbld_r          <= 1'b0;
            m2_is_tlbli_r          <= 1'b0;
            m2_is_mtsr_r           <= 1'b0;
            m2_is_tlbie_r          <= 1'b0;
            m2_is_lsu_dc_r         <= 1'b0;
            m2_is_lsu_icbi_r       <= 1'b0;
            m2_is_lsu_dcbst_r      <= 1'b0;
            m2_dc_multi_stg_r      <= 1'b0;
            m2_dc_inf_stg_r        <= 1'b0;
            m2_is_lfs_r            <= 1'b0;
            m2_is_lfd_r            <= 1'b0;
            m2_is_lfd_unalg_r      <= 1'b0;
            m2_lfs_stage_r         <= 1'b0;
            m2_lfs_sub_stg_r       <= 1'b0;
            m2_align_err_r         <= 1'b0;
            m2_dmmu_fault_r        <= 1'b0;
            m2_sync_fault_r        <= 1'b0;
            m2_sync_exc_r          <= 1'b0;
            m2_needs_dc_r          <= 1'b0;
            sync_barrier_req_r     <= 1'b0;
            pause_ack_r            <= 1'b0;
            trace_exc_pend_r       <= 1'b0;
            mem_split_phase        <= 1'b0;
            m2_split_dmmu_rdy_r    <= 1'b0;

            // WB
            wb_valid               <= 1'b0;
            wb_gpr_we_e            <= 1'b0; wb_gpr_we_o <= 1'b0;
            wb_fpr_we              <= 1'b0;
            wb_dbg_retire          <= 1'b0;
            ext_posted_seen_one    <= ext_posted_empty;
            eff_ext_posted_empty_r <= 1'b1;
            icfi_pulse_r           <= 1'b0;
            dcfi_pulse_r           <= 1'b0;
            itlb_mlab_busy_r       <= 1'b0;
        end else begin
            ext_irq_r          <= ext_irq;
            smi_irq_r          <= smi_irq;
            ext_posted_empty_r <= ext_posted_empty;
            trace_exc_pend_r   <= 1'b0;
            icfi_pulse_r       <= icfi_pulse;
            dcfi_pulse_r       <= dcfi_pulse;
            itlb_mlab_busy_r   <= tlbli_req;
            sync_barrier_req_r <= mem_valid_lsu && mem_needs_ext_drain && !mem_take_async_irq && dc_sb_empty && !eff_ext_posted_empty;
            pause_ack_r        <= pause_req && pause_req_loc_r && pipe_empty && dc_sb_empty && (eff_arb == ARB_NONE);

            if (ext_posted_empty) begin
                ext_posted_seen_one    <= 1'b1;
                eff_ext_posted_empty_r <= 1'b1;
            end else begin
                eff_ext_posted_empty_r <= !ext_posted_seen_one;
            end

            // 1. Timebase, Decrementer, SRESET latch & pending icbi queue
            if (soft_reset_pulse)
                soft_rst_pending <= 1'b1;

            if (tb_tick) begin
                tb  <= tb + 64'd1;
                dec <= dec - 32'd1;
                if (dec == 32'd0)
                    dec_pending <= 1'b1;
            end

            if (snoop_icbi_valid && ic_inv_req)
                pend_icbi_valid <= 1'b1;
            else if (!snoop_icbi_valid && !ic_inv_req && pend_icbi_valid)
                pend_icbi_valid <= 1'b0;

            // 2. BTB epoch, RAS pointer & post-edge M10K RDW staging
            if (btb_clr_busy) begin
                if (btb_clr_idx == 7'h7F)
                    btb_clr_busy <= 1'b0;
                btb_clr_idx <= btb_clr_idx + 7'd1;
            end else if (btb_clear_all) begin
                if (btb_epoch == 2'd3) begin
                    btb_epoch    <= 2'd1;
                    btb_clr_busy <= 1'b1;
                    btb_clr_idx  <= 7'd0;
                end else begin
                    btb_epoch <= btb_epoch + 2'd1;
                end
            end

            if2_ras_push_pend_r <= !mem_redirect_valid && if1_launch_if2_meta &&
                                   if1_pred_taken && if1_btb_is_call;

            gpr_raddr_a_phys_r <= next_raddr_a_phys;
            gpr_raddr_b_phys_r <= next_raddr_b_phys;
            gpr_raddr_s_phys_r <= next_raddr_s_phys;

            rdw_we_e_r   <= wb_valid && wb_gpr_we_e;
            rdw_wa_e_r   <= wb_gpr_wa_e;
            rdw_we_o_r   <= wb_valid && wb_gpr_we_o;
            rdw_wa_o_r   <= wb_gpr_wa_o;

            // 3. IF1 -> IF2 -> Collapsing 3-Entry IF3 (ifq) & Odd-Word Prefetch Buffer
            if (mem_redirect_valid) begin
                if2_exc_latched_r <= 1'b0;
                if ((ic_discard_r || ic_inflight_r) && !ic_valid) begin
                    ic_discard_r <= 1'b1;
                end else begin
                    ic_inflight_r <= 1'b0;
                    ic_discard_r  <= 1'b0;
                end
            end else if (m1_br_redir_r) begin
                if2_exc_latched_r <= 1'b0;
                if (!m1_redir_fast_if2) begin
                    if (ic_inflight_r && !ic_valid) begin
                        ic_discard_r <= 1'b1;
                    end else begin
                        ic_inflight_r <= 1'b0;
                        ic_discard_r  <= 1'b0;
                    end
                end
            end else begin
                if (ic_discard_r) begin
                    if2_exc_latched_r <= 1'b0;
                    if (ic_valid) begin
                        ic_discard_r  <= 1'b0;
                        ic_inflight_r <= 1'b0;
                    end
                end else begin
                    if (if2_push || halt_fetch_on_exc || !if2_valid)
                        if2_exc_latched_r <= 1'b0;
                    else if (!ic_inflight_r && if2_raw_exc && !odd_pf_can_hit && !ic_valid)
                        if2_exc_latched_r <= 1'b1;

                    if (if2_valid) begin
                        if (ic_req && !ic_valid && !if2_raw_exc) begin
                            ic_inflight_r      <= 1'b1;
                            if2_miss_tlb_hit_r <= if_tlb_hit && !(snoop_tlbie_req && (snoop_tlbie_set == if2_pc[16:12]));
                            if2_miss_hit_way_r <= if_hit_way;
                            if2_miss_ci_r      <= if_wimg[2];
                        end else if (ic_inflight_r && !ic_valid) begin
                            if (snoop_tlbie_req && (snoop_tlbie_set == if2_pc[16:12]))
                                if2_miss_tlb_hit_r <= 1'b0;
                        end else if (ic_inflight_r && ic_valid) begin
                            ic_inflight_r <= 1'b0;
                        end
                    end
                end
            end

            // 4. IF3 (ifq) -> ID & Multi-Op Micro-Sequencer
            if (id_can_issue && (is_id_lmw || is_id_stmw)) begin
                id_seq_pair_ok_r <= (next_lm_ea_lo == 3'b000) &&
                                    !next_id_seq_reg[0] && (next_id_seq_reg != 5'd31);
            end

            id_seq_active      <= !redir_valid && id_seq_act_noredir;
            id_seq_rs_active_r <= !redir_valid && id_seq_rs_noredir;
            if (redir_valid) begin
                id_valid           <= 1'b0;
                id_has_if_exc      <= 1'b0;
                id_upd_phase       <= 1'b0;
            end else if (!hold_id) begin
                id_upd_phase       <= 1'b0;
                id_valid           <= !ifq_empty;
                id_has_if_exc      <= !ifq_empty && ifq_head_entry.has_exc;
            end else if (id_can_issue && id_multi_more) begin
                if (id_need_2uop_upd && !id_upd_phase) begin
                    id_upd_phase <= 1'b1;
                end
            end

            // 5. Multi-Cycle EX Holding
            // Unconditionally capture multi-cycle ALU/FPU completion strobes
            if (ex_valid && !ex_hold_done_r) begin
                if ((ex_kind == UOP_ALU) && ex_is_mul_div && alu_mul_div_done) begin
                    ex_hold_cr_we    <= alu_mc_cr_we;
                    ex_hold_xer_we   <= alu_mc_xer_we;
                    ex_hold_fpr_we   <= 1'b0;
                    ex_hold_fpscr_we <= 1'b0;
                end else if ((ex_kind == UOP_FPU) && fpu_valid) begin
                    ex_hold_xer_we   <= 1'b0;
                    ex_hold_fpr_we   <= fpu_fpr_we;
                    ex_hold_fpscr_we <= fpu_fpscr_we;
                    ex_hold_cr_we    <= fpu_cr_we;
                end
            end

            if (redir_valid) begin
                ex_skid_valid <= 1'b0;
                ex_valid      <= 1'b0;
            end else if (stall_ex) begin
                if (!ex_skid_valid && id_uop_valid)
                    ex_skid_valid <= 1'b1;
            end else begin
                if (ex_skid_valid) begin
                    ex_valid      <= 1'b1;
                    ex_skid_valid <= 1'b0;
                end else if (id_uop_valid) begin
                    ex_valid <= 1'b1;
                end else begin
                    ex_valid <= 1'b0;
                end
            end

            // 6. EX -> MEM1 -> MEM2 & Architectural SPR Commit (non-draining SPRs decoupled from mem_drain_done)
            if (spr_m10k_we) begin
                spr_m10k_valid_r[spr_m10k_wa] <= 1'b1;
                m2_spr_rdw_wd_r               <= spr_m10k_wd;
            end

            if (mem_fast_spr_ok_lo) begin
                if (mem_xer_we)   xer[15:0]   <= mem_xer_val[15:0];
                if (mem_lr_we)    lr[15:0]    <= mem_lr_val[15:0];
                if (mem_ctr_we)   ctr[15:0]   <= mem_ctr_val[15:0];
                if (mem_fpscr_we) fpscr[15:0] <= mem_fpscr_val[15:0];
            end
            if (mem_fast_spr_ok_hi) begin
                if (mem_xer_we)   xer[31:16]   <= mem_xer_val[31:16];
                if (mem_lr_we)    lr[31:16]    <= mem_lr_val[31:16];
                if (mem_ctr_we)   ctr[31:16]   <= mem_ctr_val[31:16];
                if (mem_fpscr_we) fpscr[31:16] <= mem_fpscr_val[31:16];
            end

            if (exc_dsi_we || mtspr_dsisr_we) exc_spr_valid_r[0] <= 1'b1;
            if (exc_itlb_miss_we) begin
                exc_spr_valid_r[1] <= 1'b1;
                exc_spr_valid_r[6] <= 1'b1;
            end
            if (exc_align_we || exc_dsi_we || mtspr_dar_we)
                                              exc_spr_valid_r[2] <= 1'b1;
            if (exc_dtlb_miss_we) begin
                exc_spr_valid_r[3] <= 1'b1;
                exc_spr_valid_r[5] <= 1'b1;
            end
            if (exc_h_we) exc_hash_mask_r <= sdr1[8:0];
            if (srr0_we)  srr0_valid_r       <= 1'b1;
            if (srr1_we)  srr1_valid_r       <= 1'b1;

            if (mem_rfi_ready) begin
                msr <= (msr & ~32'h0006_FF73) | (eff_srr1 & 32'h0000_FF73);
            end else if (mem_sys_nodrain_ready) begin
                unique case (mem_xo10)
                    10'd146: msr <= mem_rs_val & MSR_VALID_MASK;
                    10'd306: begin
                        if (mem_drain_done) begin
                            bcast_tlbie_req <= 1'b1;
                            bcast_tlbie_set <= mem_rb_val[16:12];
                        end
                    end
                    10'd467: begin
                        unique case (mem_spr_num)
                            SPR_DEC: begin
                                if (!dec[31] && mem_rs_val[31])
                                    dec_pending <= 1'b1;
                                dec <= mem_rs_val;
                            end
                            SPR_SDR1:   sdr1      <= mem_rs_val;
                            SPR_SRR1:   if (!msr_se) srr1_way_r <= mem_rs_val[17];
                            SPR_TBL_W:  tb[31:0]  <= mem_rs_val;
                            SPR_TBU_W:  tb[63:32] <= mem_rs_val;
                            SPR_IBAT0U: ibatu[0]  <= mem_rs_val;
                            SPR_IBAT0L: ibatl[0]  <= mem_rs_val;
                            SPR_IBAT1U: ibatu[1]  <= mem_rs_val;
                            SPR_IBAT1L: ibatl[1]  <= mem_rs_val;
                            SPR_IBAT2U: ibatu[2]  <= mem_rs_val;
                            SPR_IBAT2L: ibatl[2]  <= mem_rs_val;
                            SPR_IBAT3U: ibatu[3]  <= mem_rs_val;
                            SPR_IBAT3L: ibatl[3]  <= mem_rs_val;
                            SPR_DBAT0U: dbatu[0]  <= mem_rs_val;
                            SPR_DBAT0L: dbatl[0]  <= mem_rs_val;
                            SPR_DBAT1U: dbatu[1]  <= mem_rs_val;
                            SPR_DBAT1L: dbatl[1]  <= mem_rs_val;
                            SPR_DBAT2U: dbatu[2]  <= mem_rs_val;
                            SPR_DBAT2L: dbatl[2]  <= mem_rs_val;
                            SPR_DBAT3U: dbatu[3]  <= mem_rs_val;
                            SPR_DBAT3L: dbatl[3]  <= mem_rs_val;
                            SPR_HID0: begin
                                if (mem_drain_done)
                                    hid0 <= mem_rs_val & ~(HID0_ICFI | HID0_DCFI);
                            end
                            SPR_IABR:   iabr      <= mem_rs_val;
                            default: ;
                        endcase
                    end
                    default: ;
                endcase
            end

            if (trace_exc_pend_r) begin
                srr1_way_r <= 1'b0;
                msr        <= trace_exc_next_msr_r;
            end

            if (exc_fire) begin
                // Precise Exception & Async Interrupt Entry in MEM2 (MPC603EUM/AD Table 4-4)
                if (mem_take_async_irq) begin
                    if (soft_rst_pending)
                        soft_rst_pending <= 1'b0;
                    else if (!(msr_ee && smi_irq_r) && !(msr_ee && ext_irq_r) && (msr_ee && dec_pending) &&
                             !(tb_tick && (dec == 32'd0)))
                        dec_pending <= 1'b0;
                end else if (!mem_has_if_exc && !mem_exc_illegal && !mem_exc_priv &&
                             !mem_exc_no_fpu && !mem_exc_trap && mem_fp_en_exc) begin
                    // Update FPSCR exception flags before taking FP Enabled Program 0x0700
                    fpscr <= mem_fpscr_val;
                end

                srr1_way_r <= exc_srr1_wd_w[17];
                msr        <= exc_next_msr;

                mem_split_phase        <= 1'b0;
                m2_split_dmmu_rdy_r    <= 1'b0;
                m2_lfs_stage_r         <= 1'b0;
                m2_lfs_sub_stg_r       <= 1'b0;
                m2_fast_ld_staged_r    <= 1'b0;
                mem_valid              <= 1'b0;
                mem_valid_lsu          <= 1'b0;
                mem_valid_fwd          <= 1'b0;
                m2_may_redir_r         <= 1'b0;
                m2_is_ctx_resteer_op_r <= 1'b0;
                m2_needs_full_drain_r  <= 1'b0;
                m2_needs_ext_drain_r   <= 1'b0;
                m2_fast_gpr_ld_r       <= 1'b0;
                m2_is_scalar_gpr_ld_r  <= 1'b0;
                m2_is_lm_pair_ld_r     <= 1'b0;
                m2_is_split_lsu_r      <= 1'b0;
                m2_clean_sys31_r       <= 1'b0;
                m2_clean_rfi_r         <= 1'b0;
                m2_clean_isync_r       <= 1'b0;
                m2_is_tlbld_r          <= 1'b0;
                m2_is_tlbli_r          <= 1'b0;
                m2_is_mtsr_r           <= 1'b0;
                m2_is_tlbie_r          <= 1'b0;
                m2_is_lsu_dc_r         <= 1'b0;
                m2_is_lsu_icbi_r       <= 1'b0;
                m2_is_lsu_dcbst_r      <= 1'b0;
                m2_dc_multi_stg_r      <= 1'b0;
                m2_dc_inf_stg_r        <= 1'b0;
                m2_is_lfs_r            <= 1'b0;
                m2_is_lfd_r            <= 1'b0;
                m2_is_lfd_unalg_r      <= 1'b0;
                m2_align_err_r         <= 1'b0;
                m2_dmmu_fault_r        <= 1'b0;
                m2_sync_fault_r        <= 1'b0;
                m2_sync_exc_r          <= 1'b0;
                m2_needs_dc_r          <= 1'b0;

                m1_valid               <= 1'b0;
                m1_fwd_m2_we_r         <= 1'b0;
                m1_may_redir_r         <= 1'b0;
                m1_was_stalled_r       <= 1'b0;
                m1_ras_push_r          <= 1'b0;
                m1_ras_pop_r           <= 1'b0;
                m1_is_fast_gpr_ld_r    <= 1'b0;
                m1_is_slow_gpr_load_r  <= 1'b0;
                m1_is_fp_prod_r        <= 1'b0;
                m1_needs_dc_r          <= 1'b0;
                m1_dc_eval_ok_r        <= 1'b0;
                m1_fast_cand_base_r    <= 1'b0;
                m1_align_err_r         <= 1'b0;
                m1_dmmu_req_r          <= 1'b0;
                m1_has_if_exc          <= 1'b0;
                m1_is_trap_r           <= 1'b0;
            end else if (stall_mem_pipe) begin
                if (m1_valid)
                    m1_was_stalled_r <= 1'b1;

                if (m2_need_lfs_sub_stg) begin
                    m2_lfs_sub_stg_r <= 1'b1;
                end else if (m2_split_xlat_cyc) begin
                    m2_split_dmmu_rdy_r <= 1'b1;
                    m2_dmmu_fault_r     <= !d_ok;
                    m2_sync_fault_r     <= !d_ok;
                    m2_sync_exc_r       <= !d_ok;
                end else if (dc_req && !dc_fast_vipt_done) begin
                    if (m2_dtlb_hit_r)
                        data_commit <= 1'b1;
                end else if (dc_inflight_r && dc_inflight_done) begin
                    m2_align_err_r    <= 1'b0;
                    m2_dmmu_fault_r   <= 1'b0;
                    m2_sync_fault_r   <= 1'b0;
                    if ((mem_split_bytes0 != 4'd0) && !mem_split_phase) begin
                        mem_split_phase     <= 1'b1;
                        m2_split_dmmu_rdy_r <= 1'b0;
                        mem_mmu_ea          <= mem_ea_split1;
                    end else if (m2_need_lfs_stg) begin
                        m2_lfs_stage_r <= 1'b1;
                    end else if (m2_is_scalar_gpr_ld_r) begin
                        m2_fast_ld_staged_r <= 1'b1;
                    end
                end else if (dc_req && dc_fast_vipt_done && (mem_split_bytes0 != 4'd0) && !mem_split_phase) begin
                    if (m2_dtlb_hit_r)
                        data_commit <= 1'b1;
                    mem_split_phase     <= 1'b1;
                    m2_split_dmmu_rdy_r <= 1'b0;
                    mem_mmu_ea          <= mem_ea_split1;
                    m2_align_err_r      <= 1'b0;
                    m2_dmmu_fault_r     <= 1'b0;
                    m2_sync_fault_r     <= 1'b0;
                end else if (dc_req && dc_fast_vipt_done && m2_need_lfs_stg) begin
                    if (m2_dtlb_hit_r)
                        data_commit <= 1'b1;
                    m2_lfs_stage_r    <= 1'b1;
                    m2_align_err_r    <= 1'b0;
                    m2_dmmu_fault_r   <= 1'b0;
                    m2_sync_fault_r   <= 1'b0;
                end else if (dc_req && dc_fast_vipt_done && m2_is_scalar_gpr_ld_r && !m2_fast_gpr_ld_r) begin
                    if (m2_dtlb_hit_r)
                        data_commit <= 1'b1;
                    m2_fast_ld_staged_r <= 1'b1;
                    m2_align_err_r      <= 1'b0;
                    m2_dmmu_fault_r     <= 1'b0;
                    m2_sync_fault_r     <= 1'b0;
                end
            end else begin
                // MEM2 commits current LSU/trace side effects cleanly (non-LSU SPRs committed above)
                mem_split_phase     <= 1'b0;
                m2_split_dmmu_rdy_r <= 1'b0;
                m2_lfs_stage_r      <= 1'b0;
                m2_lfs_sub_stg_r    <= 1'b0;
                m2_fast_ld_staged_r <= 1'b0;
                m1_was_stalled_r    <= 1'b0;

                if (mem_valid) begin
                    if (dc_req && dc_fast_vipt_done && m2_dtlb_hit_r)
                        data_commit <= 1'b1;
                    if ((mem_kind == UOP_LSU) && mem_is_icbi) begin
                        if (m2_dtlb_hit_r)
                            data_commit <= 1'b1;
                        bcast_icbi_req <= 1'b1;
                    end
                    if ((mem_kind == UOP_LSU) && mem_is_str && !mem_is_store)
                        lsw_accum_r <= m2_fast_ld_staged_r ? m2_slow_ld_wd_r : mem_str_next_acc;

                    if (mem_take_trace)
                        trace_exc_pend_r <= 1'b1;
                end
                mem_mmu_ea <= m1_ea;

                // Advance MEM1 -> MEM2 (payload & *_we registers unconditionally follow !stall_mem_pipe_dp2 above)
                if (mem_ctx_resteer || trace_exc_pend_r || !m1_valid) begin
                    mem_valid              <= 1'b0;
                    mem_valid_lsu          <= 1'b0;
                    mem_valid_fwd          <= 1'b0;
                    m2_may_redir_r         <= 1'b0;
                    m2_is_ctx_resteer_op_r <= 1'b0;
                    m2_needs_full_drain_r  <= 1'b0;
                    m2_needs_ext_drain_r   <= 1'b0;
                    m2_fast_gpr_ld_r       <= 1'b0;
                    m2_is_scalar_gpr_ld_r  <= 1'b0;
                    m2_is_lm_pair_ld_r     <= 1'b0;
                    m2_is_split_lsu_r      <= 1'b0;
                    m2_clean_sys31_r       <= 1'b0;
                    m2_clean_rfi_r         <= 1'b0;
                    m2_clean_isync_r       <= 1'b0;
                    m2_is_tlbld_r          <= 1'b0;
                    m2_is_tlbli_r          <= 1'b0;
                    m2_is_mtsr_r           <= 1'b0;
                    m2_is_tlbie_r          <= 1'b0;
                    m2_is_lsu_dc_r         <= 1'b0;
                    m2_is_lsu_icbi_r       <= 1'b0;
                    m2_is_lsu_dcbst_r      <= 1'b0;
                    m2_dc_multi_stg_r      <= 1'b0;
                    m2_dc_inf_stg_r        <= 1'b0;
                    m2_is_lfs_r            <= 1'b0;
                    m2_is_lfd_r            <= 1'b0;
                    m2_is_lfd_unalg_r      <= 1'b0;
                    m2_align_err_r         <= 1'b0;
                    m2_dmmu_fault_r        <= 1'b0;
                    m2_sync_fault_r        <= 1'b0;
                    m2_sync_exc_r          <= 1'b0;
                    m2_needs_dc_r          <= 1'b0;
                end else begin
                    logic       m1_no_early_exc;
                    logic       m1_clean_sys31;
                    logic       m1_fp_ld;
                    logic       m1_fp_en_exc_c;
                    logic       m1_dmmu_fault_c;
                    m1_no_early_exc = !m1_has_if_exc && !m1_exc_illegal && !m1_exc_priv && !m1_exc_no_fpu;
                    m1_clean_sys31  = m1_sys_op31_dec && m1_no_early_exc;
                    m1_fp_ld        = (m1_kind == UOP_LSU) && !m1_is_store && m1_is_fp_mem;
                    m1_fp_en_exc_c  = ((msr & (MSR_FE0 | MSR_FE1)) != 32'd0) && m1_fpscr_we && m1_fpscr_val[30];
                    m1_dmmu_fault_c = m1_dmmu_req && !d_ok;

                    mem_valid              <= 1'b1;
                    mem_valid_lsu          <= 1'b1;
                    mem_valid_fwd          <= 1'b1;
                    m2_may_redir_r         <= m1_may_redir_r;
                    m2_is_ctx_resteer_op_r <= m1_is_ctx_resteer_dec;
                    m2_needs_full_drain_r  <= m1_needs_full_drain_dec;
                    m2_needs_ext_drain_r   <= m1_needs_ext_drain_dec;
                    m2_fast_gpr_ld_r       <= m1_is_fast_gpr_ld;
                    m2_is_scalar_gpr_ld_r  <= m1_lsu_gpr_wr_w && !m1_lm_pair;
                    m2_is_lm_pair_ld_r     <= m1_lsu_gpr_wr_w &&  m1_lm_pair;
                    m2_is_split_lsu_r      <= (m1_kind == UOP_LSU) && (m1_split_bytes0 != 4'd0);
                    m2_clean_sys31_r       <= m1_clean_sys31;
                    m2_clean_rfi_r         <= (m1_kind == UOP_RFI) && m1_no_early_exc;
                    m2_clean_isync_r       <= (m1_kind == UOP_SYS) && (m1_insn[31:26] == 6'd19) &&
                                              (m1_xo10 == 10'd150) && m1_no_early_exc;
                    m2_is_tlbld_r          <= m1_clean_sys31 && (m1_xo10 == 10'd978);
                    m2_is_tlbli_r          <= m1_clean_sys31 && (m1_xo10 == 10'd1010);
                    m2_is_mtsr_r           <= m1_clean_sys31 && (m1_xo10 == 10'd210 || m1_xo10 == 10'd242);
                    m2_is_tlbie_r          <= m1_clean_sys31 && (m1_xo10 == 10'd306);
                    m2_is_lsu_dc_r         <= (m1_kind == UOP_LSU) && !m1_is_dcbst && !m1_is_icbi && m1_needs_dc;
                    m2_is_lsu_icbi_r       <= (m1_kind == UOP_LSU) && m1_is_icbi;
                    m2_is_lsu_dcbst_r      <= (m1_kind == UOP_LSU) && m1_is_dcbst;
                    m2_dc_multi_stg_r      <= (m1_fp_ld && (m1_lsu_size == 4'd4)) ||
                                              (m1_fp_ld && (m1_lsu_size == 4'd8) && (m1_ea_lo_r != 3'b000)) ||
                                              ((m1_lsu_gpr_wr_w && !m1_lm_pair) && !m1_is_fast_gpr_ld);
                    m2_dc_inf_stg_r        <= (m1_fp_ld && (m1_lsu_size == 4'd8)) ||
                                              (m1_lsu_gpr_wr_w && !m1_lm_pair);
                    m2_is_lfs_r            <= m1_fp_ld && (m1_lsu_size == 4'd4);
                    m2_is_lfd_r            <= m1_fp_ld && (m1_lsu_size == 4'd8);
                    m2_is_lfd_unalg_r      <= m1_fp_ld && (m1_lsu_size == 4'd8) && (m1_ea_lo_r != 3'b000);
                    m2_align_err_r         <= m1_align_err;
                    m2_dmmu_fault_r        <= m1_dmmu_fault_c;
                    m2_sync_fault_r        <= m1_has_if_exc || m1_exc_illegal || m1_exc_priv ||
                                              m1_exc_no_fpu || m1_exc_trap    || m1_fp_en_exc_c ||
                                              m1_align_err  || m1_dmmu_fault_c;
                    m2_sync_exc_r          <= m1_has_if_exc || m1_exc_illegal || m1_exc_priv ||
                                              m1_exc_no_fpu || m1_exc_trap    || m1_fp_en_exc_c ||
                                              m1_align_err  || m1_dmmu_fault_c || (m1_kind == UOP_SC);
                    m2_needs_dc_r          <= m1_needs_dc;
                end

                // Advance EX -> MEM1 (unless MEM2 resteer/trace or MEM1 branch redirect flushed EX, or EX waits on mul/div/fpu)
                if (mem_ctx_resteer || trace_exc_pend_r || m1_br_redir_r || !ex_valid || ex_wait_unit) begin
                    m1_valid              <= 1'b0;
                    m1_may_redir_r        <= 1'b0;
                    m1_ras_push_r         <= 1'b0;
                    m1_ras_pop_r          <= 1'b0;
                    m1_is_fast_gpr_ld_r   <= 1'b0;
                    m1_is_slow_gpr_load_r <= 1'b0;
                    m1_is_fp_prod_r       <= 1'b0;
                    m1_needs_dc_r         <= 1'b0;
                    m1_dc_eval_ok_r       <= 1'b0;
                    m1_fast_cand_base_r   <= 1'b0;
                    m1_align_err_r        <= 1'b0;
                    m1_dmmu_req_r         <= 1'b0;
                    m1_has_if_exc         <= 1'b0;
                    m1_is_trap_r          <= 1'b0;
                    m1_gpr_we_e           <= 1'b0;
                    m1_gpr_we_o           <= 1'b0;
                    m1_fwd_m2_we_r        <= 1'b0;
                end else begin
                    logic ex_early_exc;
                    logic ex_align_err;
                    logic ex_needs_dc;
                    logic ex_fast_gpr_ld;

                    ex_early_exc   = ex_has_if_exc || ex_exc_illegal || ex_exc_priv || ex_exc_no_fpu;
                    ex_align_err   = (ex_kind == UOP_LSU) && !ex_early_exc &&
                                     (ex_is_lwarx || ex_is_stwcx || ex_is_lmw_stmw) && (ex_ea[1:0] != 2'b00);
                    ex_needs_dc    = (ex_kind == UOP_LSU) && !ex_early_exc &&
                                     !ex_is_hint && !ex_is_dcbst && !ex_is_icbi;
                    ex_fast_gpr_ld = (ex_kind == UOP_LSU) && !ex_is_store && !ex_is_fp_mem &&
                                     (ex_lsu_size != 4'd0) && !ex_is_byterev && !ex_is_lwarx &&
                                     !ex_is_lmw_stmw && !ex_is_str && !ex_early_exc &&
                                     ((ex_lsu_size == 4'd1) ||
                                      ((ex_lsu_size == 4'd2) && !ex_ea[0]) ||
                                      ((ex_lsu_size == 4'd4) && (ex_ea[1:0] == 2'b00)));

                    m1_valid              <= 1'b1;
                    m1_may_redir_r        <= (ex_kind != UOP_ALU && ex_kind != UOP_BRANCH &&
                                              ex_kind != UOP_FASTSPR && ex_kind != UOP_RA_UPD) ||
                                             ex_early_exc || ex_r.is_trap_op;
                    m1_ras_push_r         <= ex_is_valid_br && ex_br_taken && ex_btb_is_call;
                    m1_ras_pop_r          <= ex_is_valid_br && ex_br_taken && ex_btb_is_ret;
                    m1_is_fast_gpr_ld_r   <= ex_fast_gpr_ld;
                    m1_is_slow_gpr_load_r <= ex_r.is_gpr_load && !ex_fast_gpr_ld;
                    m1_is_fp_prod_r       <= !ex_early_exc && ex_r.is_fp_prod;
                    m1_needs_dc_r         <= ex_needs_dc;
                    m1_dc_eval_ok_r       <= ex_needs_dc && !ex_align_err;
                    m1_fast_cand_base_r   <= ex_needs_dc && !ex_align_err &&
                                             !ex_is_dcbz && !ex_is_dcbi && !ex_is_dcbf;
                    m1_align_err_r        <= ex_align_err;
                    m1_dmmu_req_r         <= (ex_kind == UOP_LSU) && !ex_early_exc && !ex_align_err &&
                                             !ex_is_hint && !ex_is_dcbst;

                    m1_has_if_exc         <= ex_has_if_exc;
                    m1_is_trap_r          <= ex_r.is_trap_op;

                    m1_gpr_we_e     <= ex_r.m1_gpr_we && !ex_r.m1_gpr_phys[0];
                    m1_gpr_we_o     <= ex_r.m1_gpr_we &&  ex_r.m1_gpr_phys[0];
                    m1_fwd_m2_we_r  <= ex_r.m1_gpr_we || ex_fast_gpr_ld;
                end
            end

            // 7. MEM2 -> WB (Register File Commit & Exact Retirement Trace)
            wb_valid      <= 1'b0;
            wb_gpr_we_e   <= 1'b0;
            wb_gpr_we_o   <= 1'b0;
            wb_fpr_we     <= 1'b0;
            wb_dbg_retire <= 1'b0;

            if (mem_valid && !stall_mem_pipe && !mem_take_async_irq && !mem_sync_fault_any) begin
                wb_valid      <= 1'b1;
                wb_gpr_we_e   <= mem_gpr_we_e;
                wb_gpr_we_o   <= mem_gpr_we_o;
                wb_fpr_we     <= wb_is_fp_ld_dp ? 1'b1 : mem_fpr_we;
                wb_dbg_retire <= mem_retire;
            end
        end
    end

endmodule
