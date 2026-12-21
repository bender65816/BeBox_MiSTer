// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  ppc603e_mmu.sv -- PowerPC 603/603e MMU (BATs + SRs + 64-entry 2-way
//                    ITLB & DTLB + Software TLB-Miss Hardware Assist)
//
//  References:
//    - MPC603e & EC603e RISC Microprocessor User's Manual (Motorola MPC603EUM/AD,
//      Ch. 5 Memory Management Unit & Appendix C MPC603 Differences)
//    - PowerPC Microprocessor Family: The Programming Environments for 32-Bit
//      Microprocessors (Motorola MPEFPC32B/AD, Ch. 7 Memory Management)
//============================================================================

`ifdef VERILATOR
`verilator_config
lint_off -rule PINMISSING -file "*ppc603e_core.sv"
lint_off -rule UNUSEDPARAM -file "*ppc603e_pkg.sv"
lint_off -rule UNUSEDSIGNAL -file "*ppc603e_pkg.sv"
`verilog
`endif

module ppc603e_mmu
    import ppc603e_pkg::*;
#(
    parameter bit FAST_DMMU_BYPASS = 1'b1
)(
    input  logic        clk,
    input  logic        rst,

    // Mode & Control SPRs
    input  logic        msr_ir,
    input  logic        msr_dr,
    input  logic        msr_pr,
    input  logic [31:0] sdr1,
    input  logic [31:0] rpa_in,
    input  logic [31:0] icmp_in,
    input  logic [31:0] dcmp_in,
    input  logic        srr1_way,      // SRR1[17] (PPC bit 14) selects way for tlbld/tlbli

    // BAT registers (from SPR file)
    input  logic [31:0] ibatu [4],
    input  logic [31:0] ibatl [4],
    input  logic [31:0] dbatu [4],
    input  logic [31:0] dbatl [4],

    // Segment Register access (mtsr, mtsrin, mfsr, mfsrin)
    input  logic        sr_we,
    input  logic  [3:0] sr_idx,
    input  logic  [3:0] sr_rd_pre_idx,
    input  logic [31:0] sr_wdata,
    output logic [31:0] sr_rdata,

    // TLB management ops (tlbld, tlbli, tlbie + peer CPU snoop tlbie)
    input  logic        tlbld_req,
    input  logic        tlbli_req,
    input  logic        tlbie_req,
    input  logic [31:0] tlb_op_ea,
    input  logic        snoop_tlbie_req,
    input  logic  [4:0] snoop_tlbie_set,

    // Instruction translation pre-lookup (IF1 -> IF2) & Stage-B hit/PA/fault (IF2)
    input  logic        ifetch_pre_en,
    input  logic [31:0] ifetch_pre_ea,
    input  logic [31:12] ifetch_pre_btb_ea,
    input  logic        ifetch_pre_use_btb,
    input  logic        ifetch_req,
    input  logic [31:0] ifetch_ea,
    output logic [31:0] ifetch_pa,
    output logic  [3:0] ifetch_wimg,
    output logic        ifetch_ok,
    output mmu_fault_t  ifetch_fault,
    output logic [31:0] ifetch_hash1,
    output logic [31:0] ifetch_hash2,
    output logic [31:0] ifetch_icmp,
    output logic        ifetch_key,
    output logic        ifetch_way,
    output logic        ifetch_tlb_hit,
    output logic        ifetch_hit_way,

    // Data translation pre-lookup (EX -> MEM1) & Stage-B hit/PA/fault (MEM1)
    input  logic        data_pre_en,
    input  logic        data_pre_base_en,
    input  logic        data_pre_vipt_allow,
    input  logic        data_pre_vipt_done,
    input  logic [31:0] data_pre_ea,
    input  logic  [3:0] data_pre_sr_idx,
    input  logic  [3:0] data_pre_sr_idx_c1,
    input  logic  [3:0] data_pre_sr_use_c1,
    input  logic  [4:0] data_pre_set,
    input  logic  [4:0] data_pre_set1,
    input  logic [19:0] data_pre_set0_s,
    input  logic [19:0] data_pre_set1_s,
    input  logic        data_req,
    input  logic        data_wr,
    input  logic [31:0] data_ea,
    output logic [31:0] data_pa,
    output logic  [3:0] data_wimg,
    output logic        data_ok,
    output mmu_fault_t  data_fault,
    output logic        data_direct_store_dsi,
    output logic [31:0] data_hash1,
    output logic [31:0] data_hash2,
    output logic [31:0] data_dcmp,
    output logic        data_key,
    output logic        data_way,
    output logic        data_tlb_hit,
    output logic        data_hit_way,

    // LRU update strobes when translation commits cleanly
    input  logic        ifetch_commit,
    input  logic  [4:0] ifetch_commit_set,
    input  logic        ifetch_commit_way,
    input  logic        data_commit,
    input  logic  [4:0] data_commit_set,
    input  logic        data_commit_way,

    // 1 = 603e (saves KEY in SRR1[12] on TLB miss), 0 = 603 (SRR1[12]=0, MPC603EUM/AD C.2)
    input  logic        cfg_is_603e,

    // Parallel RPN candidates & flat 1-LUT hit qualifiers for L1 I$/D$ VIPT tag compare
    output logic        ifetch_use_fast,
    output logic        ifetch_use_tlb,
    output logic        ifetch_tlb_hit1,
    output logic [19:0] ifetch_rpn_fast,
    output logic [19:0] ifetch_rpn_tlb0,
    output logic [19:0] ifetch_rpn_tlb1,
    output logic        ifetch_use_real,
    output logic  [3:0] ifetch_bat_m,
    output logic  [6:0] ifetch_tlb_hit1_lo,
    output logic  [6:0] ifetch_tlb_hit1_hi,
    output logic [19:0] ifetch_rpn_real,
    output logic [19:0] ifetch_rpn_bat0,
    output logic [19:0] ifetch_rpn_bat1,
    output logic [19:0] ifetch_rpn_bat2,
    output logic [19:0] ifetch_rpn_bat3,
    output logic        ifetch_fast_ci,
    output logic        ifetch_tlb0_ci,
    output logic        ifetch_tlb1_ci,

    output logic        data_use_real,
    output logic        data_use_fast,
    output logic  [3:0] data_use_fast_w,
    output logic  [3:0] data_bat_m,
    output logic        data_use_tlb,
    output logic        data_tlb_hit1,
    output logic [15:0] data_tlb_hit1_lo,
    output logic [15:0] data_tlb_hit1_hi,
    output logic [15:0] data_tlb_hit1_w,
    output logic [19:0] data_rpn_fast,
    output logic [79:0] data_rpn_fast_w,
    output logic [19:0] data_rpn_real,
    output logic [19:0] data_rpn_bat0,
    output logic [19:0] data_rpn_bat1,
    output logic [19:0] data_rpn_bat2,
    output logic [19:0] data_rpn_bat3,
    output logic [19:0] data_rpn_tlb0,
    output logic [19:0] data_rpn_tlb1
);

    // 16 Segment Registers in replicated MLABs (16-cycle post-reset clear + 1-cycle deferred write)
    (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] sr_if_ram [0:15];
    (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] sr_da_ram [0:15];

    logic        sr_clr_busy;
    logic  [3:0] sr_clr_idx;
    logic        sr_pend_we;
    logic  [3:0] sr_pend_idx;
    logic [31:0] sr_pend_wd;

    // 64-entry (32 sets x 2 ways) ITLB and DTLB (MLAB payload, FF valid/LRU bits)
    typedef struct packed {
        logic [23:0] vsid;
        logic [10:0] page_hi; // EA[27:17]
        logic [19:0] rpn;     // PA[31:12]
        logic  [3:0] wimg;
        logic        c;       // Changed bit
        logic  [1:0] pp;      // Page protection
    } tlb_payload_t;

    typedef struct packed {
        logic [23:0] vsid;
        logic [19:0] rpn;
        logic  [3:0] wimg;
    } itlb_stg_t;

    typedef struct packed {
        logic [23:0] vsid;
        logic [19:0] rpn;
        logic  [3:0] wimg;
        logic        c;
        logic  [1:0] pp;
    } dtlb_stg_t;

    (* ramstyle = "MLAB, no_rw_check" *) logic [61:0] itlb_m0 [0:31];
    (* ramstyle = "MLAB, no_rw_check" *) logic [61:0] itlb_m1 [0:31];
    (* ramstyle = "MLAB, no_rw_check" *) logic [22:0] dtlb_m0_s0 [0:31];
    (* ramstyle = "MLAB, no_rw_check" *) logic [19:0] dtlb_m0_s1 [0:31];
    (* ramstyle = "MLAB, no_rw_check" *) logic [18:0] dtlb_m0_s2 [0:31];
    (* ramstyle = "MLAB, no_rw_check" *) logic [22:0] dtlb_m1_s0 [0:31];
    (* ramstyle = "MLAB, no_rw_check" *) logic [19:0] dtlb_m1_s1 [0:31];
    (* ramstyle = "MLAB, no_rw_check" *) logic [18:0] dtlb_m1_s2 [0:31];

    logic [31:0] itlb_v0, itlb_v1;
    logic [31:0] dtlb_v0, dtlb_v1;
    logic [31:0] itlb_lru; // bit[set] = next way to replace (0 or 1)
    logic [31:0] dtlb_lru;

    logic        itlb_pend_we, itlb_pend_way;
    logic  [4:0] itlb_pend_set;
    logic [61:0] itlb_pend_pay;

    logic        dtlb_pend_we, dtlb_pend_way;
    logic  [4:0] dtlb_pend_set;
    logic [61:0] dtlb_pend_pay;

    wire  [4:0] tlb_wset  = tlb_op_ea[16:12];
    wire [61:0] itlb_wpay = {
        icmp_in[30:7],
        {icmp_in[5:0], tlb_op_ea[21:17]},
        rpa_in[31:12],
        rpa_in[6:3],
        rpa_in[7],
        rpa_in[1:0]
    };
    wire [61:0] dtlb_wpay = {
        dcmp_in[30:7],
        {dcmp_in[5:0], tlb_op_ea[21:17]},
        rpa_in[31:12],
        rpa_in[6:3],
        rpa_in[7],
        rpa_in[1:0]
    };

    // Stage A -> Stage B registered state
    (* dont_merge *) logic [31:0] if_isr_r;
    logic  [4:0] if_set_r;
    (* preserve, dont_merge *) itlb_stg_t   if_itlb_rd0_r, if_itlb_rd1_r;
    logic        if_pghi_m0_r, if_pghi_m1_r;
    logic        if_tlb_ok0_r, if_tlb_ok1_r;
    logic        if_v0_r, if_v1_r, if_lru_r;

    logic [31:0]  da_ea_r;
    logic [31:12] da_dc_rpn_real_r;
    (* preserve, dont_merge *) logic [19:0]  da_dc_rpn_b0r_r;
    logic [10:0]  da_bat_rpn_hi_r [4];
    (* preserve, dont_merge *) logic [1:0] da_bat_ea43_r [4];
    (* dont_merge *) logic [4:0] da_fast_rpn_lo_r [4];
    (* dont_merge *) logic [31:0] da_dsr_r;
    logic  [4:0]  da_set_r;
    (* dont_merge *) dtlb_stg_t   da_dtlb_rd0_r, da_dtlb_rd1_r;
    logic  [5:0]  da_pghi0_c_r, da_pghi1_c_r;

`ifdef VERILATOR
    initial begin
        for (int i = 0; i < 16; i++) begin
            sr_if_ram[i] = 32'd0;
            sr_da_ram[i] = 32'd0;
        end
        for (int s = 0; s < 32; s++) begin
            itlb_m0[s]    = 62'd0;
            itlb_m1[s]    = 62'd0;
            dtlb_m0_s0[s] = 23'd0; dtlb_m0_s1[s] = 20'd0; dtlb_m0_s2[s] = 19'd0;
            dtlb_m1_s0[s] = 23'd0; dtlb_m1_s1[s] = 20'd0; dtlb_m1_s2[s] = 19'd0;
        end
    end
`endif

    // Localized Stage-A pre-enable replicas (direct 3-input LUTs avoid extra dmmu_pre_en buffer hop)
    (* keep = 1 *) wire dpre_en_dsr_lo   = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_dsr_hi   = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_dtlb0_lo = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_dtlb0_hi = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_dtlb1_lo = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_dtlb1_hi = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_bat      = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_bm       = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_dv       = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_ea_b0    = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_ea_b1    = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_ea_b2    = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_ea_b3    = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_dset     = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_rpn0     = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));
    (* keep = 1 *) wire dpre_en_ctrl     = FAST_DMMU_BYPASS ? data_pre_en : (data_pre_base_en || (data_pre_vipt_allow && data_pre_vipt_done));

    // Stage A: single-address IF1 IMMU & EX DMMU pre-lookups
    wire [31:12] eff_if_pre_ea_hi   = ifetch_pre_use_btb ? ifetch_pre_btb_ea : ifetch_pre_ea[31:12];
    wire  [3:0] pre_isr_idx        = eff_if_pre_ea_hi[31:28];
    wire  [4:0] pre_iset_idx       = eff_if_pre_ea_hi[16:12];
    wire  [3:0] pre_dsr_idx        = data_pre_ea[31:28];
    wire  [3:0] pre_dsr_mlab_idx   = FAST_DMMU_BYPASS ? pre_dsr_idx  : data_pre_sr_idx;
    wire  [4:0] pre_dset_idx       = data_pre_ea[16:12];
    wire  [4:0] pre_dset_mlab0_idx = FAST_DMMU_BYPASS ? pre_dset_idx : data_pre_set;
    wire  [4:0] pre_dset_mlab1_idx = FAST_DMMU_BYPASS ? pre_dset_idx : data_pre_set1;

    logic [31:0]  isr_pre, dsr_pre;
    tlb_payload_t itlb_rd0_pre, itlb_rd1_pre;
    tlb_payload_t dtlb_rd0_pre, dtlb_rd1_pre;

    // Reset-free SR & TLB MLAB payload writes (post-reset SR zero sweep + 1-cycle deferred writes)
    wire        sr_mlab_we  = sr_clr_busy | sr_pend_we;
    wire  [3:0] sr_mlab_idx = sr_pend_we ? sr_pend_idx : sr_clr_idx;
    wire [31:0] sr_mlab_wd  = sr_pend_we ? sr_pend_wd  : 32'd0;

    generate
        if (FAST_DMMU_BYPASS) begin : g_full_byp
            (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] sr_rd_ram [0:15];
`ifdef VERILATOR
            initial begin
                for (int i = 0; i < 16; i++)
                    sr_rd_ram[i] = 32'd0;
            end
`endif
            always_ff @(posedge clk) begin
                if (sr_mlab_we)
                    sr_rd_ram[sr_mlab_idx] <= sr_mlab_wd;
            end
            assign sr_rdata = (sr_pend_we && (sr_pend_idx == sr_idx)) ? sr_pend_wd : sr_rd_ram[sr_idx];

            wire        sr_byp_v     = sr_we || sr_pend_we;
            wire  [3:0] sr_byp_idx   = sr_we ? sr_idx   : sr_pend_idx;
            wire [31:0] sr_byp_wd    = sr_we ? sr_wdata : sr_pend_wd;

            wire        itlb_byp_v0  = (tlbli_req && !srr1_way) || (itlb_pend_we && !itlb_pend_way);
            wire        itlb_byp_v1  = (tlbli_req &&  srr1_way) || (itlb_pend_we &&  itlb_pend_way);
            wire  [4:0] itlb_byp_set = tlbli_req ? tlb_wset  : itlb_pend_set;
            wire [61:0] itlb_byp_pay = tlbli_req ? itlb_wpay : itlb_pend_pay;

            wire        dtlb_byp_v0  = (tlbld_req && !srr1_way) || (dtlb_pend_we && !dtlb_pend_way);
            wire        dtlb_byp_v1  = (tlbld_req &&  srr1_way) || (dtlb_pend_we &&  dtlb_pend_way);
            wire  [4:0] dtlb_byp_set = tlbld_req ? tlb_wset  : dtlb_pend_set;
            wire [61:0] dtlb_byp_pay = tlbld_req ? dtlb_wpay : dtlb_pend_pay;

            assign isr_pre      = (sr_byp_v && (pre_isr_idx == sr_byp_idx)) ? sr_byp_wd : sr_if_ram[pre_isr_idx];
            assign itlb_rd0_pre = (itlb_byp_v0 && (pre_iset_idx == itlb_byp_set)) ? itlb_byp_pay : itlb_m0[pre_iset_idx];
            assign itlb_rd1_pre = (itlb_byp_v1 && (pre_iset_idx == itlb_byp_set)) ? itlb_byp_pay : itlb_m1[pre_iset_idx];

            wire [61:0] dtlb_m0_q_byp = {dtlb_m0_s2[pre_dset_idx], dtlb_m0_s1[pre_dset_idx], dtlb_m0_s0[pre_dset_idx]};
            wire [61:0] dtlb_m1_q_byp = {dtlb_m1_s2[pre_dset_idx], dtlb_m1_s1[pre_dset_idx], dtlb_m1_s0[pre_dset_idx]};
            assign dsr_pre      = (sr_byp_v && (pre_dsr_idx == sr_byp_idx)) ? sr_byp_wd : sr_da_ram[pre_dsr_idx];
            assign dtlb_rd0_pre = (dtlb_byp_v0 && (pre_dset_idx == dtlb_byp_set)) ? dtlb_byp_pay : dtlb_m0_q_byp;
            assign dtlb_rd1_pre = (dtlb_byp_v1 && (pre_dset_idx == dtlb_byp_set)) ? dtlb_byp_pay : dtlb_m1_q_byp;
            wire _unused_sr_cs  = &{1'b0, sr_rd_pre_idx, data_pre_base_en, data_pre_vipt_allow, data_pre_vipt_done,
                                    data_pre_sr_idx_c1, data_pre_sr_use_c1, data_pre_set0_s, data_pre_set1_s};
        end else begin : g_core_byp
            // M10K mfsr/mfsrin readback RAM + split 16-bit dual carry-select SR MLABs (c0 & c1 read directly from unmuxed adders;
            // mtsr/mtsrin trigger mem_ctx_resteer flushing EX..M1 for 4+ cycles so no RDW bypass is needed)
            (* ramstyle = "M10K" *)              logic [31:0] sr_rd_m10k      [0:15];
            (* ramstyle = "MLAB, no_rw_check" *) logic [15:0] sr_da_ram_hi    [0:15];
            (* ramstyle = "MLAB, no_rw_check" *) logic [15:0] sr_da_ram_c1_lo [0:15];
            (* ramstyle = "MLAB, no_rw_check" *) logic [15:0] sr_da_ram_c1_hi [0:15];
            logic [31:0] sr_rd_m10k_q;
            wire         _unused_sr_idx_c = &{1'b0, sr_idx};
            initial begin
                for (int i = 0; i < 16; i++) begin
                    sr_rd_m10k[i]      = 32'd0;
                    sr_da_ram_hi[i]    = 16'd0;
                    sr_da_ram_c1_lo[i] = 16'd0;
                    sr_da_ram_c1_hi[i] = 16'd0;
                end
            end
            always_ff @(posedge clk) begin
                if (sr_mlab_we) begin
                    sr_rd_m10k[sr_mlab_idx]      <= sr_mlab_wd;
                    sr_da_ram_hi[sr_mlab_idx]    <= sr_mlab_wd[31:16];
                    sr_da_ram_c1_lo[sr_mlab_idx] <= sr_mlab_wd[15:0];
                    sr_da_ram_c1_hi[sr_mlab_idx] <= sr_mlab_wd[31:16];
                end
                sr_rd_m10k_q <= sr_rd_m10k[sr_rd_pre_idx];
            end
            assign sr_rdata = sr_rd_m10k_q;

            // 1-LUT sr_pend bypass on isr_pre prevents MLAB MEMORYREGOUT packing on if_isr_r
            assign isr_pre      = (sr_pend_we && (pre_isr_idx == sr_pend_idx)) ? sr_pend_wd : sr_if_ram[pre_isr_idx];
            assign itlb_rd0_pre = (itlb_pend_we && !itlb_pend_way && (pre_iset_idx == itlb_pend_set)) ? itlb_pend_pay : itlb_m0[pre_iset_idx];
            assign itlb_rd1_pre = (itlb_pend_we &&  itlb_pend_way && (pre_iset_idx == itlb_pend_set)) ? itlb_pend_pay : itlb_m1[pre_iset_idx];

            // Split 16-bit dual carry-select SR MLAB halves with 1-LUT3 carry-select mux into da_dsr_r|d
            wire [31:0] sr_da_q0_full = sr_da_ram[pre_dsr_mlab_idx];
            wire        _unused_q0_hi = &{1'b0, sr_da_q0_full[31:16]};
            wire [31:0] sr_da_q0 = {sr_da_ram_hi[data_pre_set[3:0]],    sr_da_q0_full[15:0]};
            wire [31:0] sr_da_q1 = {sr_da_ram_c1_hi[data_pre_set1[3:0]], sr_da_ram_c1_lo[data_pre_sr_idx_c1] ^ {15'd0, 1'b0 & _unused_q0_hi}};
            genvar gsb;
            for (gsb = 0; gsb < 32; gsb++) begin : g_dsr_cs_mux
                (* keep = 1 *) wire dsr_b = data_pre_sr_use_c1[gsb >> 3] ? sr_da_q1[gsb] : sr_da_q0[gsb];
                assign dsr_pre[gsb] = dsr_b;
            end
            assign dtlb_rd0_pre = {
                dtlb_m0_s2[data_pre_set0_s[14:10]],
                dtlb_m0_s1[data_pre_set0_s[9:5]],
                dtlb_m0_s0[data_pre_set0_s[4:0]]
            };
            assign dtlb_rd1_pre = {
                dtlb_m1_s2[data_pre_set1_s[14:10]],
                dtlb_m1_s1[data_pre_set1_s[9:5]],
                dtlb_m1_s0[data_pre_set1_s[4:0]]
            };
        end
    endgenerate

    wire pre_ikey = msr_pr ? isr_pre[29] : isr_pre[30];

    always_ff @(posedge clk) begin
        if (sr_mlab_we) begin
            sr_if_ram[sr_mlab_idx] <= sr_mlab_wd;
            sr_da_ram[sr_mlab_idx] <= sr_mlab_wd;
        end
        if (itlb_pend_we && !itlb_pend_way) itlb_m0[itlb_pend_set] <= itlb_pend_pay;
        if (itlb_pend_we &&  itlb_pend_way) itlb_m1[itlb_pend_set] <= itlb_pend_pay;
        if (dtlb_pend_we && !dtlb_pend_way) begin
            dtlb_m0_s0[dtlb_pend_set] <= dtlb_pend_pay[22:0];
            dtlb_m0_s1[dtlb_pend_set] <= dtlb_pend_pay[42:23];
            dtlb_m0_s2[dtlb_pend_set] <= dtlb_pend_pay[61:43];
        end
        if (dtlb_pend_we &&  dtlb_pend_way) begin
            dtlb_m1_s0[dtlb_pend_set] <= dtlb_pend_pay[22:0];
            dtlb_m1_s1[dtlb_pend_set] <= dtlb_pend_pay[42:23];
            dtlb_m1_s2[dtlb_pend_set] <= dtlb_pend_pay[61:43];
        end
    end

    // IBAT/DBAT match & fast-RPN generation (Stage A pre-match when !FAST_DMMU_BYPASS)
    logic        if_use_real;
    logic        if_use_fast;
    logic        if_use_tlb;
    logic        if_bat_hit;
    logic [19:0] if_fast_rpn;
    logic        if_fast_ci;
    logic  [3:0] if_bat_wimg;
    logic        if_bat_ok;
    logic        ikey;
    logic        if_snoop_inv_prev;
    logic        da_snoop_inv_prev;
    logic        if_prev_commit_hit;
    logic        if_prev_commit_nway;
    (* keep = 1 *) wire da_v0_eff;
    (* keep = 1 *) wire da_v1_eff;
    wire         da_snoop_inv_now = (snoop_tlbie_req && (da_set_r == snoop_tlbie_set)) || da_snoop_inv_prev;

    logic        da_use_real;
    logic        da_use_fast;
    logic        da_use_tlb;
    logic        da_bat_hit;
    logic  [3:0] da_bat_sel;
    logic  [3:0] da_dc_bat_m;
    logic [19:0] da_bat_rpn_i [4];
    logic [19:0] da_bat_rpn;
    logic  [3:0] da_bat_wimg;
    logic        da_bat_perm_ok;
    wire   [3:0] dbat_p_ok_i = {
        (dbatl[3][1:0] != 2'b00) && (!data_wr || (dbatl[3][1:0] == 2'b10)),
        (dbatl[2][1:0] != 2'b00) && (!data_wr || (dbatl[2][1:0] == 2'b10)),
        (dbatl[1][1:0] != 2'b00) && (!data_wr || (dbatl[1][1:0] == 2'b10)),
        (dbatl[0][1:0] != 2'b00) && (!data_wr || (dbatl[0][1:0] == 2'b10))
    };

    always_comb begin
        da_bat_rpn_i[0] = FAST_DMMU_BYPASS
            ? { dbatl[0][31:28], da_bat_rpn_hi_r[0], da_bat_ea43_r[0], da_ea_r[14:12] }
            : da_dc_rpn_b0r_r;
        for (int i = 1; i < 4; i++)
            da_bat_rpn_i[i] = { dbatl[i][31:28], da_bat_rpn_hi_r[i], da_bat_ea43_r[i], da_ea_r[14:12] };
    end

    generate
        if (FAST_DMMU_BYPASS) begin : g_fast_bat
            logic [31:12] if_ea_hi_r;
            (* dont_merge *) logic [31:17] if_ea_bat_r;
            logic [10:0]  if_bat_rpn_hi_r [4];
            (* dont_merge *) logic [31:17] da_ea_bat_r;

            logic [14:0] ibat_mask        [4];
            logic [14:0] ibat_bepi_masked [4];
            logic  [3:0] if_bat_m;
            logic [19:0] if_bat_rpn_i     [4];
            logic [19:0] if_bat_rpn;
            logic  [3:0] da_bat_m;

            always_ff @(posedge clk) begin
                if (ifetch_pre_en) begin
                    if_ea_hi_r  <= eff_if_pre_ea_hi;
                    if_ea_bat_r <= eff_if_pre_ea_hi[31:17];
                    for (int i = 0; i < 4; i++) begin
                        if_bat_rpn_hi_r[i] <= (ibatl[i][27:17] & ~ibatu[i][12:2]) |
                                              (eff_if_pre_ea_hi[27:17] & ibatu[i][12:2]);
                    end
                end
                if (data_pre_en)
                    da_ea_bat_r <= data_pre_ea[31:17];
            end

            always_comb begin
                logic v [4];

                for (int i = 0; i < 4; i++) begin
                    v[i]                = (!msr_pr && ibatu[i][1]) || (msr_pr && ibatu[i][0]);
                    ibat_mask[i]        = ~{4'b0000, ibatu[i][12:2]};
                    ibat_bepi_masked[i] = ibatu[i][31:17] & ~{4'b0000, ibatu[i][12:2]};
                    if_bat_m[i]         = v[i] && ((if_ea_bat_r & ibat_mask[i]) == ibat_bepi_masked[i]);
                    if_bat_rpn_i[i]     = { ibatl[i][31:28], if_bat_rpn_hi_r[i], if_ea_hi_r[16:12] };
                end

                if_bat_hit = |if_bat_m;
                if (if_bat_m[0]) begin
                    if_bat_rpn = if_bat_rpn_i[0]; if_bat_wimg = ibatl[0][6:3];
                end else if (if_bat_m[1]) begin
                    if_bat_rpn = if_bat_rpn_i[1]; if_bat_wimg = ibatl[1][6:3];
                end else if (if_bat_m[2]) begin
                    if_bat_rpn = if_bat_rpn_i[2]; if_bat_wimg = ibatl[2][6:3];
                end else begin
                    if_bat_rpn = if_bat_rpn_i[3]; if_bat_wimg = ibatl[3][6:3];
                end

                if_fast_rpn = !msr_ir ? if_ea_hi_r : if_bat_rpn;
                if_bat_ok   = if_bat_m[0] ? (ibatl[0][1:0] != 2'b00) :
                             (if_bat_m[1] ? (ibatl[1][1:0] != 2'b00) :
                             (if_bat_m[2] ? (ibatl[2][1:0] != 2'b00) :
                                            (ibatl[3][1:0] != 2'b00)));
            end

            always_comb begin
                for (int i = 0; i < 4; i++) begin
                    logic dv;
                    logic [14:0] dmask, dbepi;
                    dv          = (!msr_pr && dbatu[i][1]) || (msr_pr && dbatu[i][0]);
                    dmask       = ~{4'b0000, dbatu[i][12:2]};
                    dbepi       = dbatu[i][31:17] & dmask;
                    da_bat_m[i] = dv && ((da_ea_bat_r & dmask) == dbepi);
                end

                da_bat_hit = |da_bat_m;
                if (da_bat_m[0]) begin
                    da_bat_rpn = da_bat_rpn_i[0]; da_bat_wimg = dbatl[0][6:3]; da_bat_perm_ok = dbat_p_ok_i[0];
                end else if (da_bat_m[1]) begin
                    da_bat_rpn = da_bat_rpn_i[1]; da_bat_wimg = dbatl[1][6:3]; da_bat_perm_ok = dbat_p_ok_i[1];
                end else if (da_bat_m[2]) begin
                    da_bat_rpn = da_bat_rpn_i[2]; da_bat_wimg = dbatl[2][6:3]; da_bat_perm_ok = dbat_p_ok_i[2];
                end else begin
                    da_bat_rpn = da_bat_rpn_i[3]; da_bat_wimg = dbatl[3][6:3]; da_bat_perm_ok = dbat_p_ok_i[3];
                end
            end

            (* keep = 1 *) wire ifetch_bat_m0_w = msr_ir & if_bat_m[0];
            (* keep = 1 *) wire ifetch_bat_m1_w = msr_ir & if_bat_m[1] & ~if_bat_m[0];
            (* keep = 1 *) wire ifetch_bat_m2_w = msr_ir & if_bat_m[2] & ~if_bat_m[1] & ~if_bat_m[0];
            (* keep = 1 *) wire ifetch_bat_m3_w = msr_ir & if_bat_m[3] & ~if_bat_m[2] & ~if_bat_m[1] & ~if_bat_m[0];

            (* keep = 1 *) wire data_bat_m0_w = msr_dr & da_bat_m[0];
            (* keep = 1 *) wire data_bat_m1_w = msr_dr & da_bat_m[1] & ~da_bat_m[0];
            (* keep = 1 *) wire data_bat_m2_w = msr_dr & da_bat_m[2] & ~da_bat_m[1] & ~da_bat_m[0];
            (* keep = 1 *) wire data_bat_m3_w = msr_dr & da_bat_m[3] & ~da_bat_m[2] & ~da_bat_m[1] & ~da_bat_m[0];

            assign if_use_real         = !msr_ir;
            assign if_use_fast         = !msr_ir || if_bat_hit;
            assign if_use_tlb          = msr_ir && !if_bat_hit;
            assign ikey                = msr_pr ? if_isr_r[29] : if_isr_r[30];
            assign ifetch_bat_m        = {ifetch_bat_m3_w, ifetch_bat_m2_w, ifetch_bat_m1_w, ifetch_bat_m0_w};
            assign ifetch_rpn_real     = if_ea_hi_r;
            assign ifetch_rpn_bat0     = if_bat_rpn_i[0];
            assign ifetch_rpn_bat1     = if_bat_rpn_i[1];
            assign ifetch_rpn_bat2     = if_bat_rpn_i[2];
            assign ifetch_rpn_bat3     = if_bat_rpn_i[3];
            assign da_use_real         = !msr_dr;
            assign da_use_fast         = !msr_dr || da_bat_hit;
            assign da_use_tlb          = msr_dr && !da_bat_hit;
            assign da_bat_sel          = {data_bat_m3_w, data_bat_m2_w, data_bat_m1_w, data_bat_m0_w};
            assign da_dc_bat_m         = da_bat_sel;
            assign data_use_fast_w     = {4{da_use_fast}};
            assign data_rpn_fast_w     = {4{!msr_dr ? da_ea_r[31:12] : da_bat_rpn}};
            assign if_snoop_inv_prev   = 1'b0;
            assign da_snoop_inv_prev   = 1'b0;
            assign if_prev_commit_hit  = 1'b0;
            assign if_prev_commit_nway = 1'b0;

            logic da_v0_r, da_v1_r;
            logic da_v0_pre, da_v1_pre;
            logic da_v0_hold, da_v1_hold;

            always_comb begin
                da_v0_pre = dtlb_v0[pre_dset_idx];
                da_v1_pre = dtlb_v1[pre_dset_idx];
                if (tlbld_req && (tlb_wset == pre_dset_idx)) begin
                    if (!srr1_way) da_v0_pre = dcmp_in[31];
                    else           da_v1_pre = dcmp_in[31];
                end
                if ((tlbie_req && (tlb_wset == pre_dset_idx)) ||
                    (snoop_tlbie_req && (snoop_tlbie_set == pre_dset_idx))) begin
                    da_v0_pre = 1'b0;
                    da_v1_pre = 1'b0;
                end

                da_v0_hold = da_v0_r;
                da_v1_hold = da_v1_r;
                if (tlbld_req && (tlb_wset == da_set_r)) begin
                    if (!srr1_way) da_v0_hold = dcmp_in[31];
                    else           da_v1_hold = dcmp_in[31];
                end
                if ((tlbie_req && (tlb_wset == da_set_r)) || da_snoop_inv_now) begin
                    da_v0_hold = 1'b0;
                    da_v1_hold = 1'b0;
                end
            end

            always_ff @(posedge clk) begin
                if (rst) begin
                    da_v0_r <= 1'b0;
                    da_v1_r <= 1'b0;
                end else begin
                    da_v0_r <= data_pre_en ? da_v0_pre : da_v0_hold;
                    da_v1_r <= data_pre_en ? da_v1_pre : da_v1_hold;
                end
            end

            assign da_v0_eff     = da_v0_r;
            assign da_v1_eff     = da_v1_r;
            assign if_fast_ci    = if_use_real ? !(ifetch_ea[31:30] == 2'b00 || ifetch_ea[31:24] == 8'hFF) : if_bat_wimg[2];
        end else begin : g_core_bat
            logic  [3:0] pre_ibat_m;
            logic  [3:0] pre_ibat_wimg;
            logic        pre_ibat_ok;
            logic  [3:0] pre_dbat_m_hi, pre_dbat_m_lo;
            logic  [1:0] pre_nb01_m_hi, pre_nb01_m_lo;

            logic  [3:0] pre_ibat_m_a,    pre_ibat_m_b;
            logic [19:0] pre_ibat_rpn_a [4];
            logic [19:0] pre_ibat_rpn_b [4];
            logic  [3:0] pre_ibat_wimg_a, pre_ibat_wimg_b;
            logic        pre_ibat_ok_a,   pre_ibat_ok_b;
            logic        pre_if_ci_a,     pre_if_ci_b;

            always_comb begin
                for (int c = 0; c < 2; c++) begin
                    logic [31:12] ea_c;
                    logic  [3:0]  m_c;
                    logic [19:0]  rpn_c [4];
                    logic  [3:0]  wimg_c;
                    logic         ok_c;
                    ea_c = (c == 0) ? ifetch_pre_ea[31:12] : ifetch_pre_btb_ea;
                    for (int i = 0; i < 4; i++) begin
                        logic v, eq31_29, eq28_v, eq27_26, eq25_24, eq23_22, eq21_20, eq19_18, eq17;
                        v       = (!msr_pr && ibatu[i][1]) || (msr_pr && ibatu[i][0]);
                        eq31_29 = (ea_c[31:29] == ibatu[i][31:29]);
                        eq28_v  = (ea_c[28]    == ibatu[i][28]) && v;
                        eq27_26 = (((ea_c[27:26] ^ ibatu[i][27:26]) & ~ibatu[i][12:11]) == 2'b00);
                        eq25_24 = (((ea_c[25:24] ^ ibatu[i][25:24]) & ~ibatu[i][10:9])  == 2'b00);
                        eq23_22 = (((ea_c[23:22] ^ ibatu[i][23:22]) & ~ibatu[i][8:7])   == 2'b00);
                        eq21_20 = (((ea_c[21:20] ^ ibatu[i][21:20]) & ~ibatu[i][6:5])   == 2'b00);
                        eq19_18 = (((ea_c[19:18] ^ ibatu[i][19:18]) & ~ibatu[i][4:3])   == 2'b00);
                        eq17    = (((ea_c[17]    ^ ibatu[i][17])    & ~ibatu[i][2])     == 1'b0);
                        m_c[i]  = eq31_29 & eq28_v & eq27_26 & eq25_24 & eq23_22 & eq21_20 & eq19_18 & eq17;
                        rpn_c[i] = {
                            ibatl[i][31:28],
                            (ibatl[i][27:17] & ~ibatu[i][12:2]) | (ea_c[27:17] & ibatu[i][12:2]),
                            ea_c[16:12]
                        };
                    end
                    wimg_c = m_c[0] ? ibatl[0][6:3] :
                            (m_c[1] ? ibatl[1][6:3] :
                            (m_c[2] ? ibatl[2][6:3] : ibatl[3][6:3]));
                    ok_c   = m_c[0] ? (ibatl[0][1:0] != 2'b00) :
                            (m_c[1] ? (ibatl[1][1:0] != 2'b00) :
                            (m_c[2] ? (ibatl[2][1:0] != 2'b00) :
                                      (ibatl[3][1:0] != 2'b00)));
                    if (c == 0) begin
                        pre_ibat_m_a    = m_c;
                        pre_ibat_rpn_a  = rpn_c;
                        pre_ibat_wimg_a = wimg_c;
                        pre_ibat_ok_a   = ok_c;
                        pre_if_ci_a     = !msr_ir ? !(ea_c[31:30] == 2'b00 || ea_c[31:24] == 8'hFF) : wimg_c[2];
                    end else begin
                        pre_ibat_m_b    = m_c;
                        pre_ibat_rpn_b  = rpn_c;
                        pre_ibat_wimg_b = wimg_c;
                        pre_ibat_ok_b   = ok_c;
                        pre_if_ci_b     = !msr_ir ? !(ea_c[31:30] == 2'b00 || ea_c[31:24] == 8'hFF) : wimg_c[2];
                    end
                end
                pre_ibat_m    = ifetch_pre_use_btb ? pre_ibat_m_b    : pre_ibat_m_a;
                pre_ibat_wimg = ifetch_pre_use_btb ? pre_ibat_wimg_b : pre_ibat_wimg_a;
                pre_ibat_ok   = ifetch_pre_use_btb ? pre_ibat_ok_b   : pre_ibat_ok_a;
            end

            genvar gdb;
            for (gdb = 0; gdb < 4; gdb++) begin : g_pre_dbat
                wire        dv       = (!msr_pr && dbatu[gdb][1]) || (msr_pr && dbatu[gdb][0]);
                (* keep = 1 *) wire d_eq31_29 = (data_pre_ea[31:29] == dbatu[gdb][31:29]);
                (* keep = 1 *) wire d_eq28_v  = (data_pre_ea[28]    == dbatu[gdb][28]) && dv;
                (* keep = 1 *) wire d_eq27_26 = (((data_pre_ea[27:26] ^ dbatu[gdb][27:26]) & ~dbatu[gdb][12:11]) == 2'b00);
                (* keep = 1 *) wire d_eq25_24 = (((data_pre_ea[25:24] ^ dbatu[gdb][25:24]) & ~dbatu[gdb][10:9])  == 2'b00);
                (* keep = 1 *) wire d_eq23_22 = (((data_pre_ea[23:22] ^ dbatu[gdb][23:22]) & ~dbatu[gdb][8:7])   == 2'b00);
                (* keep = 1 *) wire d_eq21_20 = (((data_pre_ea[21:20] ^ dbatu[gdb][21:20]) & ~dbatu[gdb][6:5])   == 2'b00);
                (* keep = 1 *) wire d_eq19_18 = (((data_pre_ea[19:18] ^ dbatu[gdb][19:18]) & ~dbatu[gdb][4:3])   == 2'b00);
                (* keep = 1 *) wire d_eq17    = (((data_pre_ea[17]    ^ dbatu[gdb][17])    & ~dbatu[gdb][2])     == 1'b0);
                (* keep = 1 *) wire m_hi_w    = d_eq31_29 & d_eq28_v  & d_eq27_26 & d_eq25_24;
                (* keep = 1 *) wire m_lo_w    = d_eq23_22 & d_eq21_20 & d_eq19_18 & d_eq17;
                assign pre_dbat_m_hi[gdb] = m_hi_w;
                assign pre_dbat_m_lo[gdb] = m_lo_w;
                if (gdb < 2) begin : g_pre_nb01
                    (* keep = 1 *) wire nb_hi_w = d_eq31_29 & d_eq28_v  & d_eq27_26 & d_eq25_24;
                    (* keep = 1 *) wire nb_lo_w = d_eq23_22 & d_eq21_20 & d_eq19_18 & d_eq17;
                    assign pre_nb01_m_hi[gdb] = nb_hi_w;
                    assign pre_nb01_m_lo[gdb] = nb_lo_w;
                end
            end

            logic  [3:0] if_bat_m_r;
            logic        if_bat_hit_r;
            logic        if_use_fast_r;
            logic        if_use_real_r;
            logic        if_use_tlb_r;
            (* preserve, dont_merge *) logic [19:0] if_fast_rpn_r;
            logic        if_fast_ci_r;
            logic  [3:0] if_bat_wimg_r;
            logic        if_bat_ok_r;
            logic        if_ikey_r;
            (* dont_merge *) logic da_use_real_r;
            (* dont_merge *) logic da_dc_real_r;
            (* preserve, dont_merge *) logic       da_dc_nb01_real_r;
            (* preserve, dont_merge *) logic [1:0] da_dc_nb01_hi_r, da_dc_nb01_lo_r;
            (* preserve, dont_merge *) logic [3:0] da_bat_m_hi_r, da_bat_m_lo_r;
            logic        da_v0_sel_r, da_v1_sel_r;
            logic        da_hold_inv_r;
            logic        if_snoop_inv_prev_r;
            logic        snoop_tlbie_prev_v_r;
            logic  [4:0] snoop_tlbie_prev_set_r;
            logic        da_snoop_held_r;
            logic        prev_icommit_v_r;
            logic  [4:0] prev_icommit_set_r;
            logic        prev_icommit_way_r;

            (* keep = 1 *) wire [19:5] pre_if_rpn_a_hi = !msr_ir ? ifetch_pre_ea[31:17] :
                (pre_ibat_m_a[0] ? pre_ibat_rpn_a[0][19:5] : (pre_ibat_m_a[1] ? pre_ibat_rpn_a[1][19:5] :
                (pre_ibat_m_a[2] ? pre_ibat_rpn_a[2][19:5] : pre_ibat_rpn_a[3][19:5])));
            (* keep = 1 *) wire [19:5] pre_if_rpn_b_hi = !msr_ir ? ifetch_pre_btb_ea[31:17] :
                (pre_ibat_m_b[0] ? pre_ibat_rpn_b[0][19:5] : (pre_ibat_m_b[1] ? pre_ibat_rpn_b[1][19:5] :
                (pre_ibat_m_b[2] ? pre_ibat_rpn_b[2][19:5] : pre_ibat_rpn_b[3][19:5])));
            wire [19:0] pre_if_rpn_a = {pre_if_rpn_a_hi, ifetch_pre_ea[16:12]};
            wire [19:0] pre_if_rpn_b = {pre_if_rpn_b_hi, ifetch_pre_btb_ea[16:12]};
            wire [19:0] next_if_fast_rpn_w;
            genvar gifr;
            for (gifr = 0; gifr < 20; gifr++) begin : g_if_fast_rpn_mux
                (* keep = 1 *) wire ifr_b = ifetch_pre_use_btb ? pre_if_rpn_b[gifr] : pre_if_rpn_a[gifr];
                assign next_if_fast_rpn_w[gifr] = ifr_b;
            end

            always_ff @(posedge clk) begin
                prev_icommit_set_r     <= ifetch_commit_set;
                prev_icommit_way_r     <= ifetch_commit_way;
                if (ifetch_pre_en) begin
                    if_fast_rpn_r <= next_if_fast_rpn_w;
                    if_fast_ci_r  <= ifetch_pre_use_btb ? pre_if_ci_b : pre_if_ci_a;
                    if_bat_wimg_r <= pre_ibat_wimg;
                    if_ikey_r     <= pre_ikey;
                end
                if (dpre_en_bm) begin
                    da_bat_m_hi_r   <= pre_dbat_m_hi;
                    da_bat_m_lo_r   <= pre_dbat_m_lo;
                    da_dc_nb01_hi_r <= pre_nb01_m_hi;
                    da_dc_nb01_lo_r <= pre_nb01_m_lo;
                end
                if (dpre_en_dv) begin
                    da_v0_sel_r <= dtlb_v0[data_pre_set0_s[19:15]];
                    da_v1_sel_r <= dtlb_v1[data_pre_set1_s[19:15]];
                end
            end

            always_ff @(posedge clk) begin
                if (rst) begin
                    if_bat_m_r           <= 4'b0000;
                    if_bat_hit_r         <= 1'b0;
                    if_use_fast_r        <= 1'b1;
                    if_use_real_r        <= 1'b1;
                    if_use_tlb_r         <= 1'b0;
                    if_bat_ok_r          <= 1'b0;
                    da_use_real_r        <= 1'b1;
                    da_dc_real_r         <= 1'b1;
                    da_dc_nb01_real_r    <= 1'b1;
                    da_hold_inv_r        <= 1'b0;
                    if_snoop_inv_prev_r  <= 1'b0;
                    snoop_tlbie_prev_v_r <= 1'b0;
                    snoop_tlbie_prev_set_r <= 5'd0;
                    da_snoop_held_r      <= 1'b0;
                    prev_icommit_v_r     <= 1'b0;
                end else begin
                    prev_icommit_v_r       <= ifetch_commit && !tlbli_req;
                    snoop_tlbie_prev_v_r   <= snoop_tlbie_req;
                    snoop_tlbie_prev_set_r <= snoop_tlbie_set;
                    if (ifetch_pre_en) begin
                        if_bat_m_r          <= pre_ibat_m;
                        if_bat_hit_r        <= |pre_ibat_m;
                        if_use_fast_r       <= !msr_ir || (|pre_ibat_m);
                        if_use_real_r       <= !msr_ir;
                        if_use_tlb_r        <= msr_ir && !(|pre_ibat_m);
                        if_bat_ok_r         <= pre_ibat_ok;
                        if_snoop_inv_prev_r <= snoop_tlbie_req && (pre_iset_idx == snoop_tlbie_set);
                    end else if (snoop_tlbie_req && (if_set_r == snoop_tlbie_set)) begin
                        if_snoop_inv_prev_r <= 1'b1;
                    end
                    if (dpre_en_ctrl) begin
                        da_use_real_r     <= !msr_dr;
                        da_dc_real_r      <= !msr_dr;
                        da_dc_nb01_real_r <= !msr_dr;
                        da_hold_inv_r   <= 1'b0;
                        da_snoop_held_r <= 1'b0;
                    end else begin
                        if (snoop_tlbie_prev_v_r && (da_set_r == snoop_tlbie_prev_set_r))
                            da_snoop_held_r <= 1'b1;
                        if ((tlbie_req && (tlb_wset == da_set_r)) || da_snoop_inv_now)
                            da_hold_inv_r <= 1'b1;
                    end
                end
            end

            wire [3:0] da_raw_bat = da_bat_m_hi_r & da_bat_m_lo_r;
            (* keep = 1 *) wire da_dc_bsel0   = da_dc_real_r | (da_bat_m_hi_r[0] & da_bat_m_lo_r[0]);
            (* keep = 1 *) wire da_dc_bsel1   = !da_dc_real_r & ~(da_bat_m_hi_r[0] & da_bat_m_lo_r[0]) &
                                                da_bat_m_hi_r[1] & da_bat_m_lo_r[1];
            (* keep = 1 *) wire da_dc_no_b01  = !da_dc_nb01_real_r & ~(da_dc_nb01_hi_r[0] & da_dc_nb01_lo_r[0]) &
                                                ~(da_dc_nb01_hi_r[1] & da_dc_nb01_lo_r[1]);
            (* keep = 1 *) wire da_dc_bsel2   = da_dc_no_b01 & da_bat_m_hi_r[2] & da_bat_m_lo_r[2];
            (* keep = 1 *) wire da_dc_bsel3   = da_dc_no_b01 & ~(da_bat_m_hi_r[2] & da_bat_m_lo_r[2]) &
                                                da_bat_m_hi_r[3] & da_bat_m_lo_r[3];
            (* keep = 1 *) wire da_dc_use_tlb = da_dc_no_b01 &
                                                ~(da_bat_m_hi_r[2] & da_bat_m_lo_r[2]) &
                                                ~(da_bat_m_hi_r[3] & da_bat_m_lo_r[3]);
            (* keep = 1 *) wire da_bsel0      = !da_use_real_r & da_raw_bat[0];
            (* keep = 1 *) wire da_bsel1      = !da_use_real_r & ~da_raw_bat[0] & da_raw_bat[1];
            (* keep = 1 *) wire da_bsel2      = !da_use_real_r & ~da_raw_bat[0] & ~da_raw_bat[1] & da_raw_bat[2];
            (* keep = 1 *) wire da_bsel3      = !da_use_real_r & ~da_raw_bat[0] & ~da_raw_bat[1] & ~da_raw_bat[2] & da_raw_bat[3];

            assign data_use_fast_w = {da_dc_use_tlb, da_dc_bsel3, da_dc_bsel2, da_dc_no_b01};
            genvar gfr;
            for (gfr = 0; gfr < 4; gfr++) begin : g_fast_rpn_w
                assign data_rpn_fast_w[gfr*20 +: 20] = {15'd0, da_fast_rpn_lo_r[gfr]};
            end

            assign if_use_real         = if_use_real_r;
            assign if_use_fast         = if_use_fast_r;
            assign if_use_tlb          = if_use_tlb_r;
            assign if_bat_hit          = if_bat_hit_r;
            assign if_fast_rpn         = if_fast_rpn_r;
            assign if_fast_ci          = if_fast_ci_r;
            assign if_bat_wimg         = if_bat_wimg_r;
            assign if_bat_ok           = if_bat_ok_r;
            assign ikey                = if_ikey_r;
            assign ifetch_bat_m        = if_bat_m_r;
            assign ifetch_rpn_real     = 20'd0;
            assign ifetch_rpn_bat0     = 20'd0;
            assign ifetch_rpn_bat1     = 20'd0;
            assign ifetch_rpn_bat2     = 20'd0;
            assign ifetch_rpn_bat3     = 20'd0;
            assign da_use_real         = da_use_real_r;
            assign da_bat_hit          = !da_use_real_r && (|da_raw_bat);
            assign da_use_fast         = da_use_real_r || (|da_raw_bat);
            assign da_use_tlb          = !da_use_real_r && !(|da_raw_bat);
            assign da_bat_sel          = {da_bsel3, da_bsel2, da_bsel1, da_bsel0};
            assign da_dc_bat_m         = {da_bsel3, da_bsel2, da_dc_bsel1, da_dc_bsel0};
            assign da_bat_rpn          = ({20{da_bsel0}} & da_bat_rpn_i[0]) |
                                         ({20{da_bsel1}} & da_bat_rpn_i[1]) |
                                         ({20{da_bsel2}} & da_bat_rpn_i[2]) |
                                         ({20{da_bsel3}} & da_bat_rpn_i[3]);
            assign da_bat_wimg         = ({4{da_bsel0}} & dbatl[0][6:3]) |
                                         ({4{da_bsel1}} & dbatl[1][6:3]) |
                                         ({4{da_bsel2}} & dbatl[2][6:3]) |
                                         ({4{da_bsel3}} & dbatl[3][6:3]);
            (* keep = 1 *) wire da_bat_ok01 = da_raw_bat[0] ? dbat_p_ok_i[0] : dbat_p_ok_i[1];
            (* keep = 1 *) wire da_bat_ok23 = da_raw_bat[2] ? dbat_p_ok_i[2] : dbat_p_ok_i[3];
            assign da_bat_perm_ok      = (da_raw_bat[0] | da_raw_bat[1]) ? da_bat_ok01 : da_bat_ok23;
            assign da_v0_eff           = da_v0_sel_r & ~da_hold_inv_r;
            assign da_v1_eff           = da_v1_sel_r & ~da_hold_inv_r;
            assign if_snoop_inv_prev   = if_snoop_inv_prev_r;
            assign da_snoop_inv_prev   = da_snoop_held_r || (snoop_tlbie_prev_v_r && (da_set_r == snoop_tlbie_prev_set_r));
            assign if_prev_commit_hit  = prev_icommit_v_r && (prev_icommit_set_r == if_set_r);
            assign if_prev_commit_nway = ~prev_icommit_way_r;
        end
    endgenerate

    wire [23:0] ivsid   = if_isr_r[23:0];
    wire        inoexec = if_isr_r[28] || if_isr_r[31]; // N=1 or T=1 direct-store forbids fetch
    wire [18:0] ihash   = ivsid[18:0] ^ {3'b000, ifetch_ea[27:12]};

    assign ifetch_hash1 = { sdr1[31:25], (sdr1[24:16] & ~sdr1[8:0]) | (ihash[18:10] & sdr1[8:0]), ihash[9:0], 6'b000000 };
    assign ifetch_hash2 = { sdr1[31:25], (sdr1[24:16] & ~sdr1[8:0]) | ((~ihash[18:10]) & sdr1[8:0]), ~ihash[9:0], 6'b000000 };
    assign ifetch_icmp  = { 1'b1, ivsid, 1'b0, ifetch_ea[27:22] };
    assign ifetch_key   = cfg_is_603e && ikey;

    (* keep = 1 *) wire if_snp_lo        = (if_set_r[2:0] == snoop_tlbie_set[2:0]);
    (* keep = 1 *) wire if_snoop_inv_now = if_snoop_inv_prev || (snoop_tlbie_req && if_snp_lo && (if_set_r[4:3] == snoop_tlbie_set[4:3]));

    (* keep = 1 *) wire eq_i0_0 = (if_itlb_rd0_r.vsid[2:0]   == ivsid[2:0]);
    (* keep = 1 *) wire eq_i0_1 = (if_itlb_rd0_r.vsid[5:3]   == ivsid[5:3]);
    (* keep = 1 *) wire eq_i0_2 = (if_itlb_rd0_r.vsid[8:6]   == ivsid[8:6]);
    (* keep = 1 *) wire eq_i0_3 = (if_itlb_rd0_r.vsid[11:9]  == ivsid[11:9]);
    (* keep = 1 *) wire eq_i0_4 = (if_itlb_rd0_r.vsid[14:12] == ivsid[14:12]);
    (* keep = 1 *) wire eq_i0_5 = (if_itlb_rd0_r.vsid[17:15] == ivsid[17:15]);
    (* keep = 1 *) wire eq_i0_6 = (if_itlb_rd0_r.vsid[20:18] == ivsid[20:18]);
    (* keep = 1 *) wire eq_i0_7 = (if_itlb_rd0_r.vsid[23:21] == ivsid[23:21]);
    (* keep = 1 *) wire i_hit0_lo_w = if_v0_r      & eq_i0_0 & eq_i0_1 & eq_i0_2 & eq_i0_3;
    (* keep = 1 *) wire i_hit0_hi_w = if_pghi_m0_r & eq_i0_4 & eq_i0_5 & eq_i0_6 & eq_i0_7;
    wire raw_itlb_hit0 = i_hit0_lo_w & i_hit0_hi_w;

    (* keep = 1 *) wire eq_i1_0 = (if_itlb_rd1_r.vsid[2:0]   == ivsid[2:0]);
    (* keep = 1 *) wire eq_i1_1 = (if_itlb_rd1_r.vsid[5:3]   == ivsid[5:3]);
    (* keep = 1 *) wire eq_i1_2 = (if_itlb_rd1_r.vsid[8:6]   == ivsid[8:6]);
    (* keep = 1 *) wire eq_i1_3 = (if_itlb_rd1_r.vsid[11:9]  == ivsid[11:9]);
    (* keep = 1 *) wire eq_i1_4 = (if_itlb_rd1_r.vsid[14:12] == ivsid[14:12]);
    (* keep = 1 *) wire eq_i1_5 = (if_itlb_rd1_r.vsid[17:15] == ivsid[17:15]);
    (* keep = 1 *) wire eq_i1_6 = (if_itlb_rd1_r.vsid[20:18] == ivsid[20:18]);
    (* keep = 1 *) wire eq_i1_7 = (if_itlb_rd1_r.vsid[23:21] == ivsid[23:21]);
    (* keep = 1 *) wire i_hit1_lo_w = if_v1_r      & eq_i1_0 & eq_i1_1 & eq_i1_2 & eq_i1_3;
    (* keep = 1 *) wire i_hit1_hi_w = if_pghi_m1_r & eq_i1_4 & eq_i1_5 & eq_i1_6 & eq_i1_7;
    genvar gi;
    generate
        for (gi = 0; gi < 7; gi++) begin : g_i_ic_hit1
            (* keep = 1 *) wire lo_w = if_v1_r      & eq_i1_0 & eq_i1_1 & eq_i1_2 & eq_i1_3;
            (* keep = 1 *) wire hi_w = if_pghi_m1_r & eq_i1_4 & eq_i1_5 & eq_i1_6 & eq_i1_7;
            assign ifetch_tlb_hit1_lo[gi] = lo_w;
            assign ifetch_tlb_hit1_hi[gi] = hi_w;
        end
    endgenerate
    wire raw_itlb_hit1 = i_hit1_lo_w & i_hit1_hi_w;

    wire itlb_hit0    = raw_itlb_hit0 && !if_snoop_inv_now;
    wire itlb_hit1    = raw_itlb_hit1 && !if_snoop_inv_now;
    wire itlb_hit_way = raw_itlb_hit1;

    (* keep = 1 *) wire i_perm_h1_lo   = if_v1_r      & eq_i1_0 & eq_i1_1 & eq_i1_2 & eq_i1_3;
    (* keep = 1 *) wire i_perm_h1_hi   = if_pghi_m1_r & eq_i1_4 & eq_i1_5 & eq_i1_6 & eq_i1_7;
    (* keep = 1 *) wire if_ok0_raw     = !inoexec && if_tlb_ok0_r;
    (* keep = 1 *) wire if_ok1_raw     = !inoexec && if_tlb_ok1_r;
    (* keep = 1 *) wire if_tlb_perm_ok = (i_perm_h1_lo & i_perm_h1_hi) ? if_ok1_raw : (i_hit0_lo_w & i_hit0_hi_w & if_ok0_raw);
    (* keep = 1 *) wire ifetch_ok_w    = if_use_real || !ifetch_req || (if_bat_hit ? if_bat_ok : (!if_snoop_inv_now && if_tlb_perm_ok));
    assign ifetch_ok    = ifetch_ok_w;

    assign ifetch_tlb_hit  = if_use_tlb && !inoexec && (itlb_hit0 || itlb_hit1);
    assign ifetch_hit_way  = itlb_hit_way;

    assign ifetch_use_fast = if_use_fast;
    assign ifetch_use_tlb  = if_use_tlb;
    assign ifetch_tlb_hit1 = 1'b0;
    assign ifetch_rpn_fast = if_fast_rpn;
    assign ifetch_rpn_tlb0 = if_itlb_rd0_r.rpn;
    assign ifetch_rpn_tlb1 = if_itlb_rd1_r.rpn;
    assign ifetch_use_real = if_use_real;

    wire [3:0] if_real_wimg = (ifetch_ea[31:30] == 2'b00 || ifetch_ea[31:24] == 8'hFF) ? 4'b0010 : 4'b0101;
    assign ifetch_fast_ci = if_fast_ci;
    assign ifetch_tlb0_ci = if_itlb_rd0_r.wimg[2];
    assign ifetch_tlb1_ci = if_itlb_rd1_r.wimg[2];
    assign ifetch_pa   = { (if_use_fast ? if_fast_rpn : (raw_itlb_hit1 ? if_itlb_rd1_r.rpn : if_itlb_rd0_r.rpn)),
                           ifetch_ea[11:0] };
    assign ifetch_wimg = if_use_real ? if_real_wimg :
                         (if_bat_hit ? if_bat_wimg : (raw_itlb_hit1 ? if_itlb_rd1_r.wimg : if_itlb_rd0_r.wimg));
    wire if_eff_lru = if_prev_commit_hit ? if_prev_commit_nway : if_lru_r;
    wire da_eff_lru = dtlb_lru[da_set_r];

    assign ifetch_way  = if_eff_lru;

    always_comb begin
        logic ie_g, ie_ok;
        ifetch_fault = MMU_OK;
        ie_g         = raw_itlb_hit1 ? if_itlb_rd1_r.wimg[0] : if_itlb_rd0_r.wimg[0];
        ie_ok        = raw_itlb_hit1 ? if_tlb_ok1_r          : if_tlb_ok0_r;

        if (if_use_real || !ifetch_req) begin
            ifetch_fault = MMU_OK;
        end else if (if_bat_hit) begin
            if (!if_bat_ok)
                ifetch_fault = MMU_ISI_PROT;
        end else if (inoexec) begin
            ifetch_fault = MMU_ISI_NOEXEC;
        end else if (itlb_hit0 || itlb_hit1) begin
            if (ie_g) // G=1 guarded forbids instruction fetch
                ifetch_fault = MMU_ISI_NOEXEC;
            else if (!ie_ok)
                ifetch_fault = MMU_ISI_PROT;
        end else begin
            ifetch_fault = MMU_ITLB_MISS;
        end
    end

    // Stage B: DBAT + DTLB hit / PA / fault evaluation in MEM1 on registered da_ea_r
    wire [23:0] dvsid = da_dsr_r[23:0];
    wire        dkey  = msr_pr ? da_dsr_r[29] : da_dsr_r[30];
    wire [18:0] dhash = dvsid[18:0] ^ {3'b000, da_ea_r[27:12]};

    assign data_hash1            = { sdr1[31:25], (sdr1[24:16] & ~sdr1[8:0]) | (dhash[18:10] & sdr1[8:0]), dhash[9:0], 6'b000000 };
    assign data_hash2            = { sdr1[31:25], (sdr1[24:16] & ~sdr1[8:0]) | ((~dhash[18:10]) & sdr1[8:0]), ~dhash[9:0], 6'b000000 };
    assign data_dcmp             = { 1'b1, dvsid, 1'b0, da_ea_r[27:22] };
    assign data_key              = cfg_is_603e && dkey;
    assign data_direct_store_dsi = da_use_tlb && da_dsr_r[31];

    (* keep = 1 *) wire da_pghi_m0 = &da_pghi0_c_r;
    (* keep = 1 *) wire da_pghi_m1 = &da_pghi1_c_r;

    (* keep = 1 *) wire eq_d0_0 = (da_dtlb_rd0_r.vsid[2:0]   == dvsid[2:0]);
    (* keep = 1 *) wire eq_d0_1 = (da_dtlb_rd0_r.vsid[5:3]   == dvsid[5:3]);
    (* keep = 1 *) wire eq_d0_2 = (da_dtlb_rd0_r.vsid[8:6]   == dvsid[8:6]);
    (* keep = 1 *) wire eq_d0_3 = (da_dtlb_rd0_r.vsid[11:9]  == dvsid[11:9]);
    (* keep = 1 *) wire eq_d0_4 = (da_dtlb_rd0_r.vsid[14:12] == dvsid[14:12]);
    (* keep = 1 *) wire eq_d0_5 = (da_dtlb_rd0_r.vsid[17:15] == dvsid[17:15]);
    (* keep = 1 *) wire eq_d0_6 = (da_dtlb_rd0_r.vsid[20:18] == dvsid[20:18]);
    (* keep = 1 *) wire eq_d0_7 = (da_dtlb_rd0_r.vsid[23:21] == dvsid[23:21]);
    (* keep = 1 *) wire d_hit0_lo_w = da_v0_eff & eq_d0_0 & eq_d0_1 & eq_d0_2 & eq_d0_3;
    (* keep = 1 *) wire d_hit0_hi_w = da_pghi_m0 & eq_d0_4 & eq_d0_5 & eq_d0_6 & eq_d0_7;
    wire raw_dtlb_hit0 = d_hit0_lo_w & d_hit0_hi_w;

    (* keep = 1 *) wire eq_d1_0 = (da_dtlb_rd1_r.vsid[2:0]   == dvsid[2:0]);
    (* keep = 1 *) wire eq_d1_1 = (da_dtlb_rd1_r.vsid[5:3]   == dvsid[5:3]);
    (* keep = 1 *) wire eq_d1_2 = (da_dtlb_rd1_r.vsid[8:6]   == dvsid[8:6]);
    (* keep = 1 *) wire eq_d1_3 = (da_dtlb_rd1_r.vsid[11:9]  == dvsid[11:9]);
    (* keep = 1 *) wire eq_d1_4 = (da_dtlb_rd1_r.vsid[14:12] == dvsid[14:12]);
    (* keep = 1 *) wire eq_d1_5 = (da_dtlb_rd1_r.vsid[17:15] == dvsid[17:15]);
    (* keep = 1 *) wire eq_d1_6 = (da_dtlb_rd1_r.vsid[20:18] == dvsid[20:18]);
    (* keep = 1 *) wire eq_d1_7 = (da_dtlb_rd1_r.vsid[23:21] == dvsid[23:21]);
    (* keep = 1 *) wire d_hit1_lo_w = da_v1_eff & eq_d1_0 & eq_d1_1 & eq_d1_2 & eq_d1_3;
    (* keep = 1 *) wire d_hit1_hi_w = da_pghi_m1 & eq_d1_4 & eq_d1_5 & eq_d1_6 & eq_d1_7;
    genvar gd;
    generate
        for (gd = 0; gd < 16; gd++) begin : g_d_dc_hit1
            (* keep = 1 *) wire lo_w = da_v1_eff  & eq_d1_0 & eq_d1_1 & eq_d1_2 & eq_d1_3;
            (* keep = 1 *) wire hi_w = da_pghi_m1 & eq_d1_4 & eq_d1_5 & eq_d1_6 & eq_d1_7;
            (* keep = 1 *) wire h1_w = lo_w & hi_w;
            assign data_tlb_hit1_lo[gd] = lo_w;
            assign data_tlb_hit1_hi[gd] = hi_w;
            assign data_tlb_hit1_w[gd]  = h1_w;
        end
    endgenerate
    wire raw_dtlb_hit1 = d_hit1_lo_w & d_hit1_hi_w;

    wire dtlb_hit0          = raw_dtlb_hit0 && !da_snoop_inv_now;
    wire dtlb_hit1          = raw_dtlb_hit1 && !da_snoop_inv_now;
    wire dtlb_hit_way       = raw_dtlb_hit1;
    wire [19:0] da_fast_rpn = da_use_real ? da_ea_r[31:12] : da_bat_rpn;

    wire da_tlb_ok0      = (!data_wr || da_dtlb_rd0_r.c) && ppc_page_perm_ok(data_wr, dkey, da_dtlb_rd0_r.pp);
    wire da_tlb_ok1      = (!data_wr || da_dtlb_rd1_r.c) && ppc_page_perm_ok(data_wr, dkey, da_dtlb_rd1_r.pp);
    (* keep = 1 *) wire da_fast_ok_w = da_use_real || !data_req || (da_bat_hit && da_bat_perm_ok);
    (* keep = 1 *) wire da_tlb0_ok_w = !da_bat_hit && !da_dsr_r[31] && !da_snoop_inv_now && da_tlb_ok0;
    (* keep = 1 *) wire da_tlb1_ok_w = !da_bat_hit && !da_dsr_r[31] && !da_snoop_inv_now && da_tlb_ok1;
    (* keep = 1 *) wire data_ok_w    = da_fast_ok_w || (raw_dtlb_hit1 ? da_tlb1_ok_w : (raw_dtlb_hit0 && da_tlb0_ok_w));
    assign data_ok       = data_ok_w;

    assign data_tlb_hit  = da_use_tlb && !da_dsr_r[31] && (dtlb_hit0 || dtlb_hit1);
    assign data_hit_way  = dtlb_hit_way;

    assign data_use_real = da_use_real;
    assign data_use_fast = da_use_fast;
    assign data_bat_m    = da_dc_bat_m;
    assign data_use_tlb  = da_use_tlb;
    assign data_tlb_hit1 = 1'b0;
    assign data_rpn_fast = da_fast_rpn;
    assign data_rpn_real = da_dc_rpn_real_r;
    assign data_rpn_bat0 = da_bat_rpn_i[0];
    assign data_rpn_bat1 = da_bat_rpn_i[1];
    assign data_rpn_bat2 = da_bat_rpn_i[2];
    assign data_rpn_bat3 = da_bat_rpn_i[3];
    assign data_rpn_tlb0 = da_dtlb_rd0_r.rpn;
    assign data_rpn_tlb1 = da_dtlb_rd1_r.rpn;

    wire [3:0] d_real_wimg = (da_ea_r[31:30] == 2'b00) ? 4'b0010 : 4'b0101;
    assign data_pa   = { (da_use_fast ? da_fast_rpn : (raw_dtlb_hit1 ? da_dtlb_rd1_r.rpn : da_dtlb_rd0_r.rpn)),
                         da_ea_r[11:0] };
    assign data_wimg = da_use_real ? d_real_wimg :
                       (da_bat_hit ? da_bat_wimg : (raw_dtlb_hit1 ? da_dtlb_rd1_r.wimg : da_dtlb_rd0_r.wimg));

    always_comb begin
        logic de_c, de_ok;
        data_fault = MMU_OK;
        data_way   = da_eff_lru;
        de_c       = raw_dtlb_hit1 ? da_dtlb_rd1_r.c : da_dtlb_rd0_r.c;
        de_ok      = raw_dtlb_hit1 ? da_tlb_ok1      : da_tlb_ok0;

        if (da_use_real || !data_req) begin
            data_fault = MMU_OK;
        end else if (da_bat_hit) begin
            if (!da_bat_perm_ok)
                data_fault = MMU_DSI_PROT;
        end else if (da_dsr_r[31]) begin
            // Direct-store segment (SR[T]=1): no hardware interface on 603/603e -> DSI (MPC603EUM/AD Table 5-3)
            data_fault = MMU_DSI_PROT;
        end else if (dtlb_hit0 || dtlb_hit1) begin
            if (data_wr && !de_c) begin
                data_fault = MMU_DTLB_SMISS;
                data_way   = dtlb_hit_way;
            end else if (!de_ok) begin
                data_fault = MMU_DSI_PROT;
            end
        end else begin
            data_fault = data_wr ? MMU_DTLB_SMISS : MMU_DTLB_LMISS;
            data_way   = da_eff_lru;
        end
    end

    wire _unused_ok = &{
        1'b0, sdr1[15:9], rpa_in[11:8], rpa_in[2], icmp_in[6], dcmp_in[6],
        tlb_op_ea[31:22], tlb_op_ea[11:0], ifetch_pre_ea[11:0],
        ifetch_pre_btb_ea, ifetch_pre_use_btb, data_ea, data_pre_sr_idx, data_pre_set, data_pre_set1,
        data_pre_set0_s[19:15], data_pre_set1_s[19:15],
        pre_dsr_idx, pre_dsr_mlab_idx, pre_dset_mlab0_idx, pre_dset_mlab1_idx, dpre_en_ctrl, dpre_en_bm, dpre_en_dv,
        da_v0_eff, da_v1_eff,
        isr_pre[28:0],
        (FAST_DMMU_BYPASS ? {da_fast_rpn_lo_r[0], da_fast_rpn_lo_r[1], da_fast_rpn_lo_r[2], da_fast_rpn_lo_r[3]} : {18'd0, if_isr_r[30:29]}),
        if_isr_r[27:24], da_dsr_r[28:24],
        ibatu[0][16:13], ibatu[1][16:13], ibatu[2][16:13], ibatu[3][16:13],
        ibatl[0][16:7],  ibatl[1][16:7],  ibatl[2][16:7],  ibatl[3][16:7],
        ibatl[0][2],     ibatl[1][2],     ibatl[2][2],     ibatl[3][2],
        dbatu[0][16:13], dbatu[1][16:13], dbatu[2][16:13], dbatu[3][16:13],
        dbatl[0][16:7],  dbatl[1][16:7],  dbatl[2][16:7],  dbatl[3][16:7],
        dbatl[0][2],     dbatl[1][2],     dbatl[2][2],     dbatl[3][2],
        itlb_rd0_pre.c,  itlb_rd1_pre.c
    };

    // Explicit 1-LUT hold muxes on da_dtlb_rd0/1_r co-pack MLAB outputs directly into |d (0.00 ns); dsr_pre is already 1-LUT
    wire [50:0] dtlb_rd0_in_bits  = {dtlb_rd0_pre.vsid, dtlb_rd0_pre.rpn, dtlb_rd0_pre.wimg, dtlb_rd0_pre.c, dtlb_rd0_pre.pp};
    wire [50:0] dtlb_rd1_in_bits  = {dtlb_rd1_pre.vsid, dtlb_rd1_pre.rpn, dtlb_rd1_pre.wimg, dtlb_rd1_pre.c, dtlb_rd1_pre.pp};
    wire [50:0] dtlb_rd0_cur_bits = da_dtlb_rd0_r;
    wire [50:0] dtlb_rd1_cur_bits = da_dtlb_rd1_r;
    wire [50:0] next_dtlb_rd0_bits, next_dtlb_rd1_bits;
    genvar gtb;
    generate
        for (gtb = 0; gtb < 51; gtb++) begin : g_dtlb_hold_mux
            (* keep = 1 *) wire n0_w = ((gtb < 26) ? dpre_en_dtlb0_lo : dpre_en_dtlb0_hi)
                                     ? dtlb_rd0_in_bits[gtb] : dtlb_rd0_cur_bits[gtb];
            (* keep = 1 *) wire n1_w = ((gtb < 26) ? dpre_en_dtlb1_lo : dpre_en_dtlb1_hi)
                                     ? dtlb_rd1_in_bits[gtb] : dtlb_rd1_cur_bits[gtb];
            assign next_dtlb_rd0_bits[gtb] = n0_w;
            assign next_dtlb_rd1_bits[gtb] = n1_w;
        end
    endgenerate

    wire [19:0] d_b0r_cand_w = (!FAST_DMMU_BYPASS && !msr_dr) ? data_pre_ea[31:12] : {
        dbatl[0][31:28],
        (dbatl[0][27:17] & ~dbatu[0][12:2]) | (data_pre_ea[27:17] & dbatu[0][12:2]),
        data_pre_ea[16:12]
    };
    wire  [4:0] next_da_dc_rpn_b0r_lo;
    wire  [4:0] next_da_fast_rpn_lo_w [4];
    wire  [5:0] pghi0_eq_w = {
        (dtlb_rd0_pre.page_hi[10]   == data_pre_ea[27]),
        (dtlb_rd0_pre.page_hi[9:8]  == data_pre_ea[26:25]),
        (dtlb_rd0_pre.page_hi[7:6]  == data_pre_ea[24:23]),
        (dtlb_rd0_pre.page_hi[5:4]  == data_pre_ea[22:21]),
        (dtlb_rd0_pre.page_hi[3:2]  == data_pre_ea[20:19]),
        (dtlb_rd0_pre.page_hi[1:0]  == data_pre_ea[18:17])
    };
    wire  [5:0] pghi1_eq_w = {
        (dtlb_rd1_pre.page_hi[10]   == data_pre_ea[27]),
        (dtlb_rd1_pre.page_hi[9:8]  == data_pre_ea[26:25]),
        (dtlb_rd1_pre.page_hi[7:6]  == data_pre_ea[24:23]),
        (dtlb_rd1_pre.page_hi[5:4]  == data_pre_ea[22:21]),
        (dtlb_rd1_pre.page_hi[3:2]  == data_pre_ea[20:19]),
        (dtlb_rd1_pre.page_hi[1:0]  == data_pre_ea[18:17])
    };
    genvar grb, gfw, gfb;
    generate
        for (grb = 0; grb < 5; grb++) begin : g_b0r_hold_mux
            (* keep = 1 *) wire nb0_w = dpre_en_rpn0 ? d_b0r_cand_w[grb] : da_dc_rpn_b0r_r[grb];
            assign next_da_dc_rpn_b0r_lo[grb] = nb0_w;
        end
        for (gfw = 0; gfw < 4; gfw++) begin : g_frlo_way
            for (gfb = 0; gfb < 5; gfb++) begin : g_frlo_bit
                (* keep = 1 *) wire nfl_w = dpre_en_bat ? data_pre_ea[12 + gfb] : da_fast_rpn_lo_r[gfw][gfb];
                assign next_da_fast_rpn_lo_w[gfw][gfb] = nfl_w;
            end
        end
    endgenerate

    // Reset-free Stage-B datapath & deferred-write payload FFs (zero SCLR, single-wire enables)
    always_ff @(posedge clk) begin
        da_dtlb_rd0_r        <= next_dtlb_rd0_bits;
        da_dtlb_rd1_r        <= next_dtlb_rd1_bits;
        da_dc_rpn_b0r_r[4:0] <= next_da_dc_rpn_b0r_lo;
        for (int i = 0; i < 4; i++)
            da_fast_rpn_lo_r[i] <= next_da_fast_rpn_lo_w[i];
        if (sr_we) begin
            sr_pend_idx <= sr_idx;
            sr_pend_wd  <= sr_wdata;
        end
        if (tlbli_req) begin
            itlb_pend_way <= srr1_way;
            itlb_pend_set <= tlb_wset;
            itlb_pend_pay <= itlb_wpay;
        end
        if (tlbld_req) begin
            dtlb_pend_way <= srr1_way;
            dtlb_pend_set <= tlb_wset;
            dtlb_pend_pay <= dtlb_wpay;
        end

        if (ifetch_pre_en) begin
            if_set_r           <= pre_iset_idx;
            if_isr_r           <= isr_pre;
            if_itlb_rd0_r.vsid <= itlb_rd0_pre.vsid;
            if_itlb_rd0_r.rpn  <= itlb_rd0_pre.rpn;
            if_itlb_rd0_r.wimg <= itlb_rd0_pre.wimg;
            if_itlb_rd1_r.vsid <= itlb_rd1_pre.vsid;
            if_itlb_rd1_r.rpn  <= itlb_rd1_pre.rpn;
            if_itlb_rd1_r.wimg <= itlb_rd1_pre.wimg;
            if_pghi_m0_r       <= (itlb_rd0_pre.page_hi == eff_if_pre_ea_hi[27:17]);
            if_pghi_m1_r       <= (itlb_rd1_pre.page_hi == eff_if_pre_ea_hi[27:17]);
            if_tlb_ok0_r       <= !itlb_rd0_pre.wimg[0] && ppc_page_perm_ok(1'b0, pre_ikey, itlb_rd0_pre.pp);
            if_tlb_ok1_r       <= !itlb_rd1_pre.wimg[0] && ppc_page_perm_ok(1'b0, pre_ikey, itlb_rd1_pre.pp);
        end

        if (dpre_en_dsr_lo) da_dsr_r[15:0]  <= dsr_pre[15:0];
        if (dpre_en_dsr_hi) da_dsr_r[31:16] <= dsr_pre[31:16];
        if (dpre_en_ea_b0)  da_ea_r[7:0]    <= data_pre_ea[7:0];
        if (dpre_en_ea_b1)  da_ea_r[15:8]   <= data_pre_ea[15:8];
        if (dpre_en_ea_b2)  da_ea_r[23:16]  <= data_pre_ea[23:16];
        if (dpre_en_ea_b3)  da_ea_r[31:24]  <= data_pre_ea[31:24];
        if (dpre_en_dset)   da_set_r        <= pre_dset_idx;
        if (dpre_en_rpn0) begin
            da_dc_rpn_b0r_r[19:5] <= d_b0r_cand_w[19:5];
            da_dc_rpn_real_r      <= FAST_DMMU_BYPASS ? data_pre_ea[31:12] : 20'd0;
            da_pghi0_c_r          <= pghi0_eq_w;
            da_pghi1_c_r          <= pghi1_eq_w;
        end
        if (dpre_en_bat) begin
            for (int i = 0; i < 4; i++) begin
                da_bat_rpn_hi_r[i]  <= (dbatl[i][27:17] & ~dbatu[i][12:2]) |
                                       (data_pre_ea[27:17] & dbatu[i][12:2]);
                da_bat_ea43_r[i]    <= data_pre_ea[16:15];
            end
        end
    end

    // Pre-indexed IMMU Stage-B valid/LRU FFs (parallel _pre and _hold branches avoid tgt_*set mux)
    logic if_v0_pre,  if_v1_pre,  if_lru_pre;
    logic if_v0_hold, if_v1_hold, if_lru_hold;
    logic next_if_v0, next_if_v1, next_if_lru;

    always_comb begin
        if_v0_pre  = itlb_v0[pre_iset_idx];
        if_v1_pre  = itlb_v1[pre_iset_idx];
        if_lru_pre = itlb_lru[pre_iset_idx];
        if (FAST_DMMU_BYPASS) begin
            if (ifetch_commit && (ifetch_commit_set == pre_iset_idx))
                if_lru_pre = ~ifetch_commit_way;
            if (tlbli_req && (tlb_wset == pre_iset_idx)) begin
                if (!srr1_way) if_v0_pre = icmp_in[31];
                else           if_v1_pre = icmp_in[31];
                if_lru_pre = ~srr1_way;
            end
            if ((tlbie_req && (tlb_wset == pre_iset_idx)) ||
                (snoop_tlbie_req && (snoop_tlbie_set == pre_iset_idx))) begin
                if_v0_pre = 1'b0;
                if_v1_pre = 1'b0;
            end
        end

        if_v0_hold  = if_v0_r;
        if_v1_hold  = if_v1_r;
        if_lru_hold = if_eff_lru;
        if (ifetch_commit && (ifetch_commit_set == if_set_r))
            if_lru_hold = ~ifetch_commit_way;
        if (tlbli_req && (tlb_wset == if_set_r)) begin
            if (!srr1_way) if_v0_hold = icmp_in[31];
            else           if_v1_hold = icmp_in[31];
            if_lru_hold = ~srr1_way;
        end
        if ((tlbie_req && (tlb_wset == if_set_r)) || if_snoop_inv_now) begin
            if_v0_hold = 1'b0;
            if_v1_hold = 1'b0;
        end

        next_if_v0  = ifetch_pre_en ? if_v0_pre  : if_v0_hold;
        next_if_v1  = ifetch_pre_en ? if_v1_pre  : if_v1_hold;
        next_if_lru = ifetch_pre_en ? if_lru_pre : if_lru_hold;
    end

    // Resettable valid / LRU control registers
    always_ff @(posedge clk) begin
        if (rst) begin
            sr_clr_busy  <= 1'b1;
            sr_clr_idx   <= 4'd0;
            sr_pend_we   <= 1'b0;
            itlb_v0      <= 32'd0;
            itlb_v1      <= 32'd0;
            dtlb_v0      <= 32'd0;
            dtlb_v1      <= 32'd0;
            itlb_lru     <= 32'd0;
            dtlb_lru     <= 32'd0;
            itlb_pend_we <= 1'b0;
            dtlb_pend_we <= 1'b0;
            if_v0_r      <= 1'b0;
            if_v1_r      <= 1'b0;
            if_lru_r     <= 1'b0;
        end else begin
            sr_pend_we   <= sr_we;
            itlb_pend_we <= tlbli_req;
            dtlb_pend_we <= tlbld_req;

            if_v0_r  <= next_if_v0;
            if_v1_r  <= next_if_v1;
            if_lru_r <= next_if_lru;

            if (sr_clr_busy && !sr_pend_we) begin
                if (sr_clr_idx == 4'd15)
                    sr_clr_busy <= 1'b0;
                else
                    sr_clr_idx <= sr_clr_idx + 4'd1;
            end

            if (ifetch_commit) begin
                itlb_lru[ifetch_commit_set] <= ~ifetch_commit_way;
            end

            if (data_commit) begin
                dtlb_lru[data_commit_set] <= ~data_commit_way;
            end

            if (tlbli_req) begin
                if (!srr1_way) itlb_v0[tlb_wset] <= icmp_in[31];
                else           itlb_v1[tlb_wset] <= icmp_in[31];
                itlb_lru[tlb_wset] <= ~srr1_way;
            end

            if (tlbld_req) begin
                if (!srr1_way) dtlb_v0[tlb_wset] <= dcmp_in[31];
                else           dtlb_v1[tlb_wset] <= dcmp_in[31];
                dtlb_lru[tlb_wset] <= ~srr1_way;
            end

            if (tlbie_req) begin
                itlb_v0[tlb_wset] <= 1'b0;
                itlb_v1[tlb_wset] <= 1'b0;
                dtlb_v0[tlb_wset] <= 1'b0;
                dtlb_v1[tlb_wset] <= 1'b0;
            end

            if (snoop_tlbie_req) begin
                itlb_v0[snoop_tlbie_set] <= 1'b0;
                itlb_v1[snoop_tlbie_set] <= 1'b0;
                dtlb_v0[snoop_tlbie_set] <= 1'b0;
                dtlb_v1[snoop_tlbie_set] <= 1'b0;
            end
        end
    end

endmodule
