// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  ppc603e_caches.sv -- PowerPC 603/603e Alias-Free VIPT M10K L1 I$ & D$
//                       with 4-Entry Coherent Write-Through Store Buffer
//
//  References:
//    - MPC603e & EC603e RISC Microprocessor User's Manual (Motorola MPC603EUM/AD,
//      Ch. 3 Instruction/Data Cache Operation & Ch. 8 60x Bus Interface)
//
//  64-bit Big-Endian 60x Bus Lane Convention:
//    Byte offset k (0..7) within an 8-byte doubleword is at:
//      data64[(7 - k)*8 +: 8], byte-enable be[7 - k].
//    Word at addr[2]==0 -> data64[63:32] (be=8'hF0)
//    Word at addr[2]==1 -> data64[31:0]  (be=8'h0F)
//
//  Alias-Free VIPT Property:
//    4 ways x 128 sets x 32B = 16 KB (4 KB/way <= 4 KB minimum page size),
//    so EA[11:0] === PA[11:0] with zero virtual synonyms.
//============================================================================

`ifdef VERILATOR
`verilator_config
lint_off -rule DECLFILENAME -file "*ppc603e_caches.sv"
lint_off -rule MULTITOP -file "*ppc603e_caches.sv"
lint_off -rule MULTITOP -file "*ppc603e_mmu.sv"
lint_off -rule PINMISSING -file "*ppc603e_core.sv"
lint_off -rule UNUSEDPARAM -file "*ppc603e_pkg.sv"
lint_off -rule UNUSEDSIGNAL -file "*ppc603e_pkg.sv"
`verilog
`endif

`define PPC603E_TAG20_CMP(PFX, A, B) \
    wire [19:0] PFX``_a = (A); \
    wire [19:0] PFX``_b = (B); \
    (* keep = 1 *) wire PFX``_c0 = (PFX``_a[2:0]   == PFX``_b[2:0]);   \
    (* keep = 1 *) wire PFX``_c1 = (PFX``_a[5:3]   == PFX``_b[5:3]);   \
    (* keep = 1 *) wire PFX``_c2 = (PFX``_a[8:6]   == PFX``_b[8:6]);   \
    (* keep = 1 *) wire PFX``_c3 = (PFX``_a[11:9]  == PFX``_b[11:9]);  \
    (* keep = 1 *) wire PFX``_c4 = (PFX``_a[14:12] == PFX``_b[14:12]); \
    (* keep = 1 *) wire PFX``_c5 = (PFX``_a[17:15] == PFX``_b[17:15]); \
    (* keep = 1 *) wire PFX``_c6 = (PFX``_a[19:18] == PFX``_b[19:18]); \
    (* keep = 1 *) wire PFX``_05 = PFX``_c0 & PFX``_c1 & PFX``_c2 & PFX``_c3 & PFX``_c4 & PFX``_c5

`define PPC603E_TAG15_HI_CMP(PFX, A, B, LO5_EQ) \
    wire [19:5] PFX``_ha = (A); \
    wire [19:5] PFX``_hb = (B); \
    (* keep = 1 *) wire PFX``_hc1 = (PFX``_ha[7:5]   == PFX``_hb[7:5]);   \
    (* keep = 1 *) wire PFX``_hc2 = (PFX``_ha[10:8]  == PFX``_hb[10:8]);  \
    (* keep = 1 *) wire PFX``_hc3 = (PFX``_ha[13:11] == PFX``_hb[13:11]); \
    (* keep = 1 *) wire PFX``_hc4 = (PFX``_ha[16:14] == PFX``_hb[16:14]); \
    (* keep = 1 *) wire PFX``_hc5 = (PFX``_ha[19:17] == PFX``_hb[19:17]); \
    (* keep = 1 *) wire PFX``_eq  = (LO5_EQ) & PFX``_hc1 & PFX``_hc2 & PFX``_hc3 & PFX``_hc4 & PFX``_hc5

module ppc603e_icache #(
    parameter int WAYS         = 4, // 4 ways x 128 sets x 32B = 16 KB (603e); 2 ways = 8 KB (603)
    parameter bit PARALLEL_MMU = 1'b0
)(
    input  logic        clk,
    input  logic        rst,

    // Control
    input  logic        cache_en,      // HID0[ICE]
    input  logic        cache_lock,    // HID0[ILOCK]
    input  logic        flash_inv,     // HID0[ICFI] pulse

    // CPU Fetch Request (32-bit aligned physical address)
    input  logic        req,
    input  logic [31:0] paddr,
    input  logic        ci,            // WIMG[I] caching-inhibited
    output logic        valid,
    output logic        valid_noreq,   // Hit/done valid un-gated by req (severs if_ok -> ic_req -> valid cone)
    output logic        valid_noreq_if1,
    output logic  [3:0] valid_noreq_if1_b,
    output logic        valid_noreq_if2,
    output logic  [3:0] valid_noreq_if2_b,
    output logic        valid_noreq_btb,
    output logic [31:0] rdata,
    output logic [31:0] rdata_w01,
    output logic [31:0] rdata_w23,
    output logic  [3:0] rdata_sel23_b,
    output logic [31:0] rdata_odd,     // Companion odd word [31:0] of aligned 64-bit fetch

    // Local icbi + External Snoop icbi / DMA code write invalidate
    input  logic        inv_req,
    input  logic [31:0] inv_paddr,

    // 64-bit 60x Bus Read Master (burst4 for line fill, single for CI)
    output logic        bus_req,
    output logic [31:0] bus_paddr,
    output logic        bus_burst4,    // 1 = 4x64b 32-byte line fill, 0 = 1x64b single beat
    input  logic        bus_rvalid,
    input  logic [63:0] bus_rdata,

    // Optional VIPT 1-cycle lookahead, parallel MMU RPNs & status ports
    input  logic        abort_miss,
    input  logic        lookup_req,
    input  logic        idx_en,
    input  logic [11:3] idx_ea,
    input  logic        rpn_use_fast,
    input  logic        rpn_use_tlb,
    input  logic        rpn_tlb_hit1,
    input  logic [19:0] rpn_fast,
    input  logic [19:0] rpn_tlb0,
    input  logic [19:0] rpn_tlb1,
    input  logic        rpn_use_real,
    input  logic  [3:0] rpn_bat_m,
    input  logic  [6:0] rpn_tlb_hit1_lo,
    input  logic  [6:0] rpn_tlb_hit1_hi,
    input  logic [19:0] rpn_real,
    input  logic [19:0] rpn_bat0,
    input  logic [19:0] rpn_bat1,
    input  logic [19:0] rpn_bat2,
    input  logic [19:0] rpn_bat3,
    input  logic        rpn_fast_ci,
    input  logic        rpn_tlb0_ci,
    input  logic        rpn_tlb1_ci,
    output logic        ready,
    output logic        fill_was_snooped,
    output logic        vipt_ready_for_pc,
    output logic  [8:0] vipt_primed_didx,
    output logic        in_lookup_or_done
);

    wire _unused_ok = &{1'b0, paddr[1:0], inv_paddr[31:12], inv_paddr[4:0], abort_miss, lookup_req,
                        rpn_use_fast, rpn_use_tlb, rpn_tlb_hit1,
                        rpn_fast, rpn_tlb0, rpn_tlb1,
                        rpn_use_real, rpn_bat_m, rpn_tlb_hit1_lo, rpn_tlb_hit1_hi,
                        rpn_real, rpn_bat0, rpn_bat1, rpn_bat2, rpn_bat3,
                        rpn_fast_ci, rpn_tlb0_ci, rpn_tlb1_ci};

    // 128 sets (addr[11:5]), 4 doublewords per 32B line (addr[4:3]), tag = paddr[31:12] (20 bits)
    (* ramstyle = "M10K" *) logic [63:0]     data_ram    [WAYS][0:511];
    (* ramstyle = "M10K" *) logic [WAYS+1:0] ic_meta_ram [0:127]; // {repl_rr[1:0], valid[WAYS-1:0]}

    logic [WAYS-1:0] valid_q;
    logic [WAYS-1:0] fill_orig_valid;
    logic      [1:0] repl_rr_q;
    logic            ic_clr_busy;
    logic      [6:0] ic_clr_idx;
    logic            idle_snoop_hit;

    // VIPT lookahead & delayed pure-FF snoop RDW tracking
    logic            vipt_primed_r;
    logic      [8:0] vipt_didx_r;
    logic            ic_prev_snp_v_r;
    logic      [6:0] ic_prev_snp_set_r;
    logic            ic_held_snp_r;

    initial begin
        for (int s = 0; s < 128; s++)
            ic_meta_ram[s] = '0;
    end

    typedef enum logic [3:0] {
        IC_IDLE       = 4'd0,
        IC_LOOKUP     = 4'd1,
        IC_FILL       = 4'd2,
        IC_CI         = 4'd3,
        IC_DONE       = 4'd4,
        IC_WAIT_VWR   = 4'd5,
        IC_WAIT_CLR   = 4'd6,
        IC_MISS_REQ   = 4'd7,
        IC_PRE_LOOKUP = 4'd8
    } ic_state_t;

    (* syn_encoding = "onehot" *) ic_state_t state;
    logic [31:3] req_paddr_r;
    (* dont_merge *) logic [6:0] req_cmp_set_r;
    (* dont_merge *) logic       req_cmp_odd_r;
    logic        req_ci_r;
    logic [19:0] tag_rd   [WAYS];
    logic [63:0] data_rd  [WAYS];
    logic  [1:0] fill_beat;
    logic  [1:0] fill_way;
    logic        fill_snooped;
    logic        fill_rv_r;
    logic [63:0] fill_rd_r;
    logic [31:0] fill_word_latch;
    logic [31:0] fill_odd_latch;

    assign ready = (state == IC_IDLE) && !ic_clr_busy && !flash_inv && !inv_req;

    // VIPT index match depends only on registered vipt_didx_r and invariant EA/PA[11:3]
    wire        vipt_can_eval = vipt_primed_r && (paddr[11:3] == vipt_didx_r);
    logic       ic_need_lookup_rd;
    logic [8:0] rd_didx;
    generate
        if (PARALLEL_MMU) begin : g_par_rd_idx
            wire       ic_rd_use_idx = ((state == IC_IDLE) || (state == IC_DONE) || (state == IC_LOOKUP) || abort_miss) && idx_en;
            wire [8:0] par_rd_didx   = ic_rd_use_idx ? idx_ea[11:3] :
                                       ((state == IC_IDLE && vipt_primed_r) ? vipt_didx_r : req_paddr_r[11:3]);
            assign ic_need_lookup_rd = 1'b0;
            assign rd_didx           = par_rd_didx;
        end else begin : g_ser_rd_idx
            wire [8:0] idle_didx = ic_need_lookup_rd ? paddr[11:3] :
                                   idx_en            ? idx_ea[11:3] :
                                   vipt_primed_r     ? vipt_didx_r  :
                                                       paddr[11:3];
            assign ic_need_lookup_rd = lookup_req && !vipt_can_eval;
            assign rd_didx           = (state == IC_IDLE)                                   ? idle_didx    :
                                       ((state == IC_DONE || state == IC_LOOKUP) && idx_en) ? idx_ea[11:3] :
                                                                                              req_paddr_r[11:3];
        end
    endgenerate
    wire        _unused_ic_need_lk = &{1'b0, ic_need_lookup_rd};
    wire [6:0]  rd_set             = rd_didx[8:2];

    logic        way_tag_we  [WAYS];
    logic        way_data_we [WAYS];
    wire  [6:0]  wr_set   = req_paddr_r[11:5];
    wire  [8:0]  wr_didx  = {req_paddr_r[11:5], fill_beat};
    wire  [1:0]  ic_rr_wd = (WAYS == 2) ? {1'b0, ~fill_way[0]} : (fill_way + 2'd1);

    wire         ic_snp_eq_paddr   = (inv_paddr[11:5] == paddr[11:5]);
    wire         ic_snp_eq_req     = (inv_paddr[11:5] == req_cmp_set_r);
    wire         ic_prev_snp_hit   = ic_prev_snp_v_r && (ic_prev_snp_set_r == vipt_didx_r[8:2]);
    wire         ic_idx_snoop_hit  = ic_prev_snp_hit || ic_held_snp_r;

    wire         ic_snoop_hit_set = flash_inv || (inv_req && ic_snp_eq_req);
    wire         ic_fill_vwr_req  = (((state == IC_FILL) && fill_rv_r && (fill_beat == 2'd3)) || (state == IC_WAIT_VWR)) &&
                                    !fill_snooped && !ic_snoop_hit_set;
    logic            ic_meta_we;
    logic      [6:0] ic_meta_wa;
    logic [WAYS+1:0] ic_meta_wd;
    logic [WAYS+1:0] ic_meta_q;

    always_comb begin
        ic_meta_we = 1'b0;
        ic_meta_wa = wr_set;
        ic_meta_wd = '0;
        if (!rst) begin
            if (inv_req) begin
                ic_meta_we = 1'b1;
                ic_meta_wa = inv_paddr[11:5];
                ic_meta_wd = '0;
            end else if (ic_clr_busy) begin
                ic_meta_we = 1'b1;
                ic_meta_wa = ic_clr_idx;
                ic_meta_wd = '0;
            end else if (ic_fill_vwr_req) begin
                ic_meta_we = 1'b1;
                ic_meta_wa = wr_set;
                ic_meta_wd = {ic_rr_wd, (fill_orig_valid | (WAYS'(1) << fill_way))};
            end
        end
    end

    always_ff @(posedge clk) begin
        if (ic_meta_we)
            ic_meta_ram[ic_meta_wa] <= ic_meta_wd;
        ic_meta_q <= ic_meta_ram[rd_set];
    end
    assign {repl_rr_q, valid_q} = ic_meta_q;

    wire             in_idle       = (state == IC_IDLE);
    (* keep = 1 *) wire ic_done_st_w = (state == IC_DONE);
    wire             cmp_ci        = in_idle ? ci            : req_ci_r;
    wire             cmp_word_odd  = in_idle ? paddr[2]      : req_cmp_odd_r;
    wire             cmp_snoop_set = flash_inv || (inv_req && (in_idle ? ic_snp_eq_paddr : ic_snp_eq_req));
    (* keep = 1 *) wire ic_snp_p0  = inv_req & (inv_paddr[5]    == paddr[5]);
    (* keep = 1 *) wire ic_snp_p1  = (inv_paddr[8:6]  == paddr[8:6]);
    (* keep = 1 *) wire ic_snp_p2  = (inv_paddr[11:9] == paddr[11:9]);
    (* keep = 1 *) wire ic_cmp_snp_w = flash_inv | (in_idle ? (ic_snp_p0 & ic_snp_p1 & ic_snp_p2) : (inv_req & ic_snp_eq_req));
    wire             cmp_prior_snp = in_idle ? ic_idx_snoop_hit : idle_snoop_hit;
    wire  [WAYS-1:0] ic_eff_valid  = (cmp_prior_snp || cmp_snoop_set) ? '0 : valid_q;
    logic [WAYS-1:0] raw_way_hit;
    logic      [3:0] ic_wn_ft_b [WAYS];
    logic      [3:0] ic_wn_tt_b [WAYS];
    logic      [1:0] ic_w1_ft_o, ic_w1_tt_o;
    logic [WAYS-1:0] ic_sel_hi;

    assign vipt_ready_for_pc = in_idle && vipt_primed_r && cache_en && !ic_clr_busy && !flash_inv;
    assign vipt_primed_didx  = vipt_didx_r;
    assign in_lookup_or_done = (state == IC_PRE_LOOKUP) || (state == IC_LOOKUP) || (state == IC_DONE);

    (* ramstyle = "M10K, no_rw_check" *) logic [19:0] ic_tag_w0 [0:127];
    (* ramstyle = "M10K, no_rw_check" *) logic [19:0] ic_tag_w1 [0:127];
    (* ramstyle = "M10K, no_rw_check" *) logic [19:0] ic_tag_w2 [0:127];
    (* ramstyle = "M10K, no_rw_check" *) logic [19:0] ic_tag_w3 [0:127];
`ifdef VERILATOR
    initial begin
        for (int s = 0; s < 128; s++) begin
            ic_tag_w0[s] = 20'd0;
            ic_tag_w1[s] = 20'd0;
            ic_tag_w2[s] = 20'd0;
            ic_tag_w3[s] = 20'd0;
        end
    end
`endif
    logic [19:0] ic_tag_q0, ic_tag_q1, ic_tag_q2, ic_tag_q3;
    wire         ic_twe2 = (WAYS > 2) ? way_tag_we[WAYS > 2 ? 2 : 0] : 1'b0;
    wire         ic_twe3 = (WAYS > 3) ? way_tag_we[WAYS > 3 ? 3 : 0] : 1'b0;
    wire         _unused_ic_tq23 = &{1'b0, (WAYS <= 2 ? ic_tag_q2 : 20'd0), (WAYS <= 3 ? ic_tag_q3 : 20'd0)};

    always_ff @(posedge clk) begin
        if (way_tag_we[0]) ic_tag_w0[wr_set] <= req_paddr_r[31:12];
        ic_tag_q0 <= ic_tag_w0[rd_set];
    end
    always_ff @(posedge clk) begin
        if (way_tag_we[1]) ic_tag_w1[wr_set] <= req_paddr_r[31:12];
        ic_tag_q1 <= ic_tag_w1[rd_set];
    end
    always_ff @(posedge clk) begin
        if (ic_twe2) ic_tag_w2[wr_set] <= req_paddr_r[31:12];
        ic_tag_q2 <= ic_tag_w2[rd_set];
    end
    always_ff @(posedge clk) begin
        if (ic_twe3) ic_tag_w3[wr_set] <= req_paddr_r[31:12];
        ic_tag_q3 <= ic_tag_w3[rd_set];
    end

    assign tag_rd[0] = ic_tag_q0;
    assign tag_rd[1] = ic_tag_q1;

    genvar gw;
    generate
        if (WAYS > 2) begin : g_ic_trd2
            assign tag_rd[2] = ic_tag_q2;
        end
        if (WAYS > 3) begin : g_ic_trd3
            assign tag_rd[3] = ic_tag_q3;
        end
        for (gw = 0; gw < WAYS; gw++) begin : g_ic_ways
            always_ff @(posedge clk) begin
                if (way_data_we[gw])
                    data_ram[gw][wr_didx] <= fill_rd_r;
                data_rd[gw] <= data_ram[gw][rd_didx];
            end

            if (PARALLEL_MMU) begin : g_par_cmp
                `PPC603E_TAG20_CMP(ic_t0, tag_rd[gw], rpn_tlb0);
                `PPC603E_TAG20_CMP(ic_t1, tag_rd[gw], rpn_tlb1);
                `PPC603E_TAG20_CMP(ic_tf, tag_rd[gw], rpn_fast);
                `PPC603E_TAG20_CMP(ic_tl, tag_rd[gw], req_paddr_r[31:12]);
                wire ic_unused_c6 = &{1'b0, ic_t0_c6, ic_t1_c6, ic_tf_c6, ic_tl_c6};
                (* keep = 1 *) wire ic_f_en_ev   = in_idle & valid_q[gw] & rpn_use_fast & ~rpn_fast_ci;
                (* keep = 1 *) wire ic_l_en_ev   = (state == IC_LOOKUP) & valid_q[gw] & ~req_ci_r;
                (* keep = 1 *) wire ic_t0_en_ev  = in_idle & valid_q[gw] & rpn_use_tlb & ~rpn_tlb0_ci;
                (* keep = 1 *) wire ic_t1_en_ev  = in_idle & valid_q[gw] & rpn_use_tlb & ~rpn_tlb1_ci;
                (* keep = 1 *) wire ic_tlb_h1_ev = rpn_tlb_hit1_lo[gw] & rpn_tlb_hit1_hi[gw];
                (* keep = 1 *) wire ic_tf_c6_ev  = ic_f_en_ev  & (tag_rd[gw][19:18] == rpn_fast[19:18]);
                (* keep = 1 *) wire ic_tl_c6_ev  = ic_l_en_ev  & (tag_rd[gw][19:18] == req_paddr_r[31:30]);
                (* keep = 1 *) wire ic_t0_c6_ev  = ic_t0_en_ev & (tag_rd[gw][19:18] == rpn_tlb0[19:18]);
                (* keep = 1 *) wire ic_t1_c6_ev  = ic_t1_en_ev & (tag_rd[gw][19:18] == rpn_tlb1[19:18]);
                (* keep = 1 *) wire ic_fl_hit_ev = (ic_tf_05 & ic_tf_c6_ev) | (ic_tl_05 & ic_tl_c6_ev);
                (* keep = 1 *) wire ic_raw_hit_w = ic_fl_hit_ev |
                                                   (ic_tlb_h1_ev ? (ic_t1_05 & ic_t1_c6_ev) : (ic_t0_05 & ic_t0_c6_ev));
                assign raw_way_hit[gw] = ic_raw_hit_w | (1'b0 & ic_unused_c6);
                if (gw > 0) begin : g_ic_dsel
                    (* keep = 1 *) wire ic_en_fast_w = in_idle & valid_q[gw] & rpn_use_fast;
                    (* keep = 1 *) wire ic_en_lat_w  = (state == IC_LOOKUP) & valid_q[gw];
                    (* keep = 1 *) wire ic_tlb_v_w   = in_idle & valid_q[gw] & rpn_use_tlb;
                    (* keep = 1 *) wire ic_tf_c6_w   = ic_en_fast_w & (tag_rd[gw][19:18] == rpn_fast[19:18]);
                    (* keep = 1 *) wire ic_tl_c6_w   = ic_en_lat_w  & (tag_rd[gw][19:18] == req_paddr_r[31:30]);
                    (* keep = 1 *) wire ic_t0_c6_w   = ic_tlb_v_w   & (tag_rd[gw][19:18] == rpn_tlb0[19:18]);
                    (* keep = 1 *) wire ic_t1_c6_w   = ic_tlb_v_w   & (tag_rd[gw][19:18] == rpn_tlb1[19:18]);
                    genvar gibn;
                    for (gibn = 0; gibn < 4; gibn++) begin : g_ic_wn_b
                        (* keep = 1 *) wire ft_b = (ic_tf_05 & ic_tf_c6_w) | (ic_tl_05 & ic_tl_c6_w);
                        (* keep = 1 *) wire tt_b = (rpn_tlb_hit1_lo[3 + gw] & rpn_tlb_hit1_hi[3 + gw])
                                                 ? (ic_t1_05 & ic_t1_c6_w) : (ic_t0_05 & ic_t0_c6_w);
                        assign ic_wn_ft_b[gw][gibn] = ft_b;
                        assign ic_wn_tt_b[gw][gibn] = tt_b;
                    end
                    if (gw == 1) begin : g_ic_dsel_w1
                        genvar gib1;
                        for (gib1 = 0; gib1 < 2; gib1++) begin : g_ic_w1_o
                            (* keep = 1 *) wire ft_o = (ic_tf_05 & ic_tf_c6_w) | (ic_tl_05 & ic_tl_c6_w);
                            (* keep = 1 *) wire tt_o = (rpn_tlb_hit1_lo[3 + gw] & rpn_tlb_hit1_hi[3 + gw])
                                                     ? (ic_t1_05 & ic_t1_c6_w) : (ic_t0_05 & ic_t0_c6_w);
                            assign ic_w1_ft_o[gib1] = ft_o;
                            assign ic_w1_tt_o[gib1] = tt_o;
                        end
                        assign ic_sel_hi[1] = 1'b0;
                    end else begin : g_ic_dsel_w23
                        (* keep = 1 *) wire ic_ft_w   = (ic_tf_05 & ic_tf_c6_w) | (ic_tl_05 & ic_tl_c6_w);
                        (* keep = 1 *) wire ic_tt_w   = (rpn_tlb_hit1_lo[3 + gw] & rpn_tlb_hit1_hi[3 + gw])
                                                      ? (ic_t1_05 & ic_t1_c6_w) : (ic_t0_05 & ic_t0_c6_w);
                        (* keep = 1 *) wire ic_dsel_o = ic_ft_w | ic_tt_w;
                        assign ic_sel_hi[gw] = ic_dsel_o;
                    end
                end else begin : g_ic_dsel0
                    assign ic_wn_ft_b[0] = 4'b0000;
                    assign ic_wn_tt_b[0] = 4'b0000;
                    assign ic_sel_hi[0]  = 1'b0;
                end
            end else begin : g_ser_cmp
                wire [19:0] cmp_tag = in_idle ? paddr[31:12] : req_paddr_r[31:12];
                (* keep = 1 *) wire ic_raw_hit_w = valid_q[gw] && (tag_rd[gw] == cmp_tag);
                assign raw_way_hit[gw] = ic_raw_hit_w;
                if (gw > 0) begin : g_ic_dsel
                    (* keep = 1 *) wire ic_data_sel_word = (state != IC_DONE) && valid_q[gw] && (tag_rd[gw] == cmp_tag);
                    (* keep = 1 *) wire ic_data_sel_odd  = (state != IC_DONE) && valid_q[gw] && (tag_rd[gw] == cmp_tag);
                    if (gw == 1) begin : g_ic_ser_w1
                        assign ic_w1_ft_o = {2{ic_data_sel_odd}};
                        assign ic_w1_tt_o = 2'b00;
                    end
                    assign ic_wn_ft_b[gw] = {4{ic_data_sel_word}};
                    assign ic_wn_tt_b[gw] = 4'b0000;
                    assign ic_sel_hi[gw]  = ic_data_sel_odd;
                end else begin : g_ic_dsel0
                    assign ic_wn_ft_b[0] = 4'b0000;
                    assign ic_wn_tt_b[0] = 4'b0000;
                    assign ic_sel_hi[0]  = 1'b0;
                end
            end
        end
    endgenerate

    always_comb begin
        for (int w = 0; w < WAYS; w++) begin
            way_tag_we[w]  = (state == IC_FILL) && fill_rv_r && (fill_beat == 2'd3) && (int'(fill_way) == w);
            way_data_we[w] = (state == IC_FILL) && fill_rv_r && (int'(fill_way) == w);
        end
    end

    // Way-0-folded IC_DONE + per-way odd/even pre-mux + 1-LUT5 Way-3/2 output mux (snoop & CI gated once at hit_any)
    (* keep = 1 *) wire ic_no_snp_en = cache_en & ~cmp_prior_snp & ~ic_cmp_snp_w & (PARALLEL_MMU ? 1'b1 : ~cmp_ci);
    wire        hit_any = ic_no_snp_en && (|raw_way_hit);
    wire        _unused_ic_way0_hits = &{1'b0, cmp_ci, ic_wn_ft_b[0], ic_wn_tt_b[0], ic_sel_hi[0], ic_sel_hi[1]};
    (* keep = 1 *) logic [31:0] way_word [WAYS];
    wire  [31:0] way_odd0 = (state == IC_DONE) ? fill_odd_latch : data_rd[0][31:0];
    always_comb begin
        way_word[0] = (state == IC_DONE) ? fill_word_latch : (cmp_word_odd ? data_rd[0][31:0] : data_rd[0][63:32]);
        for (int w = 1; w < WAYS; w++)
            way_word[w] = cmp_word_odd ? data_rd[w][31:0] : data_rd[w][63:32];
    end

    logic [31:0] hit_word;
    logic [31:0] hit_odd_word;
    generate
        if (WAYS == 2) begin : g_ic_dw2
            genvar giw2;
            for (giw2 = 0; giw2 < 4; giw2++) begin : g_ic_hw2_b
                (* keep = 1 *) wire [7:0] wd01_b = (ic_wn_ft_b[1][giw2] | ic_wn_tt_b[1][giw2])
                                                 ? way_word[1][giw2*8 +: 8] : way_word[0][giw2*8 +: 8];
                assign rdata_w01[giw2*8 +: 8] = wd01_b;
                assign hit_word[giw2*8 +: 8]  = wd01_b;
            end
            assign rdata_w23          = 32'd0;
            assign rdata_sel23_b      = 4'b0000;
            assign hit_odd_word[15:0]  = (ic_w1_ft_o[0] | ic_w1_tt_o[0]) ? data_rd[1][15:0]  : way_odd0[15:0];
            assign hit_odd_word[31:16] = (ic_w1_ft_o[1] | ic_w1_tt_o[1]) ? data_rd[1][31:16] : way_odd0[31:16];
        end else begin : g_ic_dw4
            wire [31:0] ic_odd_01;
            genvar giw;
            for (giw = 0; giw < 4; giw++) begin : g_ic_hw_b
                (* keep = 1 *) wire [7:0] wd01_b  = (ic_wn_ft_b[1][giw] | ic_wn_tt_b[1][giw])
                                                  ? way_word[1][giw*8 +: 8] : way_word[0][giw*8 +: 8];
                (* keep = 1 *) wire [7:0] wd23_b  = (ic_wn_ft_b[3][giw] | ic_wn_tt_b[3][giw])
                                                  ? way_word[3][giw*8 +: 8] : way_word[2][giw*8 +: 8];
                (* keep = 1 *) wire       sel23_b    = ic_wn_ft_b[3][giw] | ic_wn_tt_b[3][giw] |
                                                       ic_wn_ft_b[2][giw] | ic_wn_tt_b[2][giw];
                (* keep = 1 *) wire       sel23_hw_b = ic_wn_ft_b[3][giw] | ic_wn_tt_b[3][giw] |
                                                       ic_wn_ft_b[2][giw] | ic_wn_tt_b[2][giw];
                assign rdata_w01[giw*8 +: 8] = wd01_b;
                assign rdata_w23[giw*8 +: 8] = wd23_b;
                assign rdata_sel23_b[giw]    = sel23_b;
                assign hit_word[giw*8 +: 8]  = sel23_hw_b ? wd23_b : wd01_b;
            end
            for (giw = 0; giw < 2; giw++) begin : g_ic_ho_h
                (* keep = 1 *) wire [15:0] odd01_h = (ic_w1_ft_o[giw] | ic_w1_tt_o[giw])
                                                   ? data_rd[1][giw*16 +: 16] : way_odd0[giw*16 +: 16];
                assign ic_odd_01[giw*16 +: 16] = odd01_h;
            end
            assign hit_odd_word = ic_sel_hi[3] ? data_rd[3][31:0] : (ic_sel_hi[2] ? data_rd[2][31:0] : ic_odd_01);
        end
    endgenerate

    wire        ic_hit_qual    = (in_idle && req && vipt_can_eval && !ic_clr_busy) || (state == IC_LOOKUP);
    wire        ic_hit_qual_nr = (in_idle && vipt_can_eval && !ic_clr_busy) || (state == IC_LOOKUP);
    (* keep = 1 *) wire ic_qual_en_nr   = ic_no_snp_en & ic_hit_qual_nr;
    (* keep = 1 *) wire ic_valid_nr_w   = ic_done_st_w | (ic_qual_en_nr & (|raw_way_hit));
    (* keep = 1 *) wire ic_valid_nr_if1 = ic_done_st_w | (ic_qual_en_nr & (|raw_way_hit));
    (* keep = 1 *) wire ic_valid_nr_if2 = ic_done_st_w | (ic_qual_en_nr & (|raw_way_hit));
    (* keep = 1 *) wire ic_valid_nr_btb = ic_done_st_w | (ic_qual_en_nr & (|raw_way_hit));
    genvar gvif2;
    generate
        for (gvif2 = 0; gvif2 < 4; gvif2++) begin : g_ic_vnr_if2_b
            (* keep = 1 *) wire v1_b = ic_done_st_w | (ic_qual_en_nr & (|raw_way_hit));
            (* keep = 1 *) wire v2_b = ic_done_st_w | (ic_qual_en_nr & (|raw_way_hit));
            assign valid_noreq_if1_b[gvif2] = v1_b;
            assign valid_noreq_if2_b[gvif2] = v2_b;
        end
    endgenerate

    assign valid            = (state == IC_DONE) || (ic_hit_qual && hit_any);
    assign valid_noreq      = ic_valid_nr_w;
    assign valid_noreq_if1  = ic_valid_nr_if1;
    assign valid_noreq_if2  = ic_valid_nr_if2;
    assign valid_noreq_btb  = ic_valid_nr_btb;
    assign rdata            = hit_word;
    assign rdata_odd        = hit_odd_word;
    assign fill_was_snooped = !in_idle && (fill_snooped || ic_snoop_hit_set);

    always_ff @(posedge clk) begin
        ic_prev_snp_set_r <= inv_paddr[11:5];
        if (in_idle) begin
            req_paddr_r   <= paddr[31:3];
            req_cmp_set_r <= paddr[11:5];
            req_cmp_odd_r <= paddr[2];
        end
        if (bus_rvalid)
            fill_rd_r <= bus_rdata;
        if (fill_rv_r && ((state == IC_CI) || ((state == IC_FILL) && (fill_beat == req_paddr_r[4:3])))) begin
            fill_word_latch <= req_cmp_odd_r ? fill_rd_r[31:0] : fill_rd_r[63:32];
            fill_odd_latch  <= fill_rd_r[31:0];
        end
        if (!PARALLEL_MMU && in_idle && !req && ic_need_lookup_rd)
            vipt_didx_r <= paddr[11:3];
        else if (idx_en)
            vipt_didx_r <= idx_ea[11:3];
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            state           <= IC_IDLE;
            bus_req         <= 1'b0;
            bus_burst4      <= 1'b0;
            req_ci_r        <= 1'b0;
            fill_beat       <= 2'd0;
            fill_way        <= 2'd0;
            fill_snooped    <= 1'b0;
            fill_rv_r       <= 1'b0;
            fill_orig_valid <= '0;
            ic_clr_busy     <= 1'b1;
            ic_clr_idx      <= 7'd0;
            idle_snoop_hit  <= 1'b0;
            vipt_primed_r   <= 1'b0;
            ic_prev_snp_v_r <= 1'b0;
            ic_held_snp_r   <= 1'b0;
        end else begin
            ic_prev_snp_v_r <= !flash_inv && inv_req;
            if (flash_inv || idx_en || !in_idle)
                ic_held_snp_r <= 1'b0;
            else if (vipt_primed_r && ic_prev_snp_hit)
                ic_held_snp_r <= 1'b1;

            if (flash_inv) begin
                ic_clr_busy     <= 1'b1;
                ic_clr_idx      <= 7'd0;
                fill_snooped    <= 1'b1;
                vipt_primed_r   <= 1'b0;
            end else begin
                if (ic_clr_busy && !inv_req) begin
                    if (ic_clr_idx == 7'd127)
                        ic_clr_busy <= 1'b0;
                    else
                        ic_clr_idx <= ic_clr_idx + 7'd1;
                end
                if (inv_req && ic_snp_eq_req) begin
                    fill_snooped    <= 1'b1;
                    fill_orig_valid <= '0;
                end
            end

            unique case (state)
                IC_IDLE: begin
                    req_ci_r        <= ci;
                    fill_way        <= repl_rr_q;
                    fill_orig_valid <= ic_eff_valid;
                    if (!PARALLEL_MMU) begin
                        bus_paddr  <= (!cache_en || ci || cache_lock) ? {paddr[31:3], 3'b000} : {paddr[31:5], 5'b00000};
                        bus_burst4 <= cache_en && !ci && !cache_lock;
                    end
                    if (req) begin
                        if (!cache_en || (!PARALLEL_MMU && ci)) begin
                            fill_snooped  <= 1'b0;
                            vipt_primed_r <= 1'b0;
                            if (PARALLEL_MMU) begin
                                state <= IC_MISS_REQ;
                            end else begin
                                bus_req <= 1'b1;
                                state   <= IC_CI;
                            end
                        end else if (ic_clr_busy || flash_inv) begin
                            fill_snooped  <= 1'b0;
                            vipt_primed_r <= 1'b0;
                            state         <= IC_WAIT_CLR;
                        end else if (vipt_can_eval) begin
                            if (hit_any) begin
                                // 1-cycle VIPT hit: stay in IC_IDLE and prime next index if requested
                                if (idx_en)
                                    vipt_primed_r <= 1'b1;
                            end else begin
                                // VIPT miss: tag check already done, skip IC_LOOKUP
                                fill_snooped  <= 1'b0;
                                vipt_primed_r <= 1'b0;
                                if (PARALLEL_MMU) begin
                                    state <= IC_MISS_REQ;
                                end else if (cache_lock) begin
                                    bus_req <= 1'b1;
                                    state   <= IC_CI;
                                end else begin
                                    fill_beat <= 2'd0;
                                    bus_req   <= 1'b1;
                                    state     <= IC_FILL;
                                end
                            end
                        end else begin
                            // Classic non-VIPT or unprimed address fallback
                            fill_snooped   <= 1'b0;
                            idle_snoop_hit <= flash_inv || (inv_req && ic_snp_eq_paddr);
                            vipt_primed_r  <= 1'b0;
                            state          <= PARALLEL_MMU ? IC_PRE_LOOKUP : IC_LOOKUP;
                        end
                    end else if (ic_clr_busy || flash_inv) begin
                        vipt_primed_r <= 1'b0;
                    end else if (PARALLEL_MMU ? idx_en : (ic_need_lookup_rd || idx_en)) begin
                        vipt_primed_r <= 1'b1;
                    end
                end

                IC_PRE_LOOKUP: begin
                    if (PARALLEL_MMU && abort_miss) begin
                        state <= IC_IDLE;
                        if (idx_en && !ic_clr_busy && !flash_inv)
                            vipt_primed_r <= 1'b1;
                    end else begin
                        if (flash_inv || (inv_req && ic_snp_eq_req))
                            idle_snoop_hit <= 1'b1;
                        state <= IC_LOOKUP;
                    end
                end

                IC_WAIT_CLR: begin
                    if (PARALLEL_MMU && abort_miss) begin
                        state <= IC_IDLE;
                        if (idx_en && !ic_clr_busy && !flash_inv)
                            vipt_primed_r <= 1'b1;
                    end else if (!ic_clr_busy && !flash_inv) begin
                        fill_snooped   <= 1'b0;
                        idle_snoop_hit <= inv_req && ic_snp_eq_req;
                        if (!cache_en || req_ci_r) begin
                            bus_req    <= 1'b1;
                            bus_paddr  <= {req_paddr_r[31:3], 3'b000};
                            bus_burst4 <= 1'b0;
                            state      <= IC_CI;
                        end else begin
                            state <= IC_LOOKUP;
                        end
                    end
                end

                IC_LOOKUP: begin
                    fill_way        <= repl_rr_q;
                    fill_orig_valid <= ic_eff_valid;
                    if (hit_any) begin
                        state <= IC_IDLE;
                        if (idx_en && !ic_clr_busy && !flash_inv)
                            vipt_primed_r <= 1'b1;
                    end else if (PARALLEL_MMU) begin
                        state <= IC_MISS_REQ;
                    end else if (cache_lock) begin
                        bus_req    <= 1'b1;
                        bus_paddr  <= {req_paddr_r[31:3], 3'b000};
                        bus_burst4 <= 1'b0;
                        state      <= IC_CI;
                    end else begin
                        fill_beat  <= 2'd0;
                        bus_req    <= 1'b1;
                        bus_paddr  <= {req_paddr_r[31:5], 5'b00000};
                        bus_burst4 <= 1'b1;
                        state      <= IC_FILL;
                    end
                end

                IC_MISS_REQ: begin
                    if (PARALLEL_MMU && abort_miss) begin
                        state <= IC_IDLE;
                        if (idx_en && !ic_clr_busy && !flash_inv)
                            vipt_primed_r <= 1'b1;
                    end else begin
                        fill_beat <= 2'd0;
                        bus_req   <= 1'b1;
                        if (!cache_en || req_ci_r || cache_lock) begin
                            bus_paddr  <= {req_paddr_r[31:3], 3'b000};
                            bus_burst4 <= 1'b0;
                            state      <= IC_CI;
                        end else begin
                            bus_paddr  <= {req_paddr_r[31:5], 5'b00000};
                            bus_burst4 <= 1'b1;
                            state      <= IC_FILL;
                        end
                    end
                end

                IC_FILL: begin
                    if (bus_rvalid)
                        bus_req <= 1'b0;
                    fill_rv_r <= bus_rvalid;
                    if (fill_rv_r) begin
                        if (fill_beat == 2'd3) begin
                            fill_rv_r <= 1'b0;
                            if (!fill_snooped && !ic_snoop_hit_set && (inv_req || ic_clr_busy))
                                state <= IC_WAIT_VWR;
                            else
                                state <= IC_DONE;
                        end
                        fill_beat <= fill_beat + 2'd1;
                    end
                end

                IC_WAIT_VWR: begin
                    if (fill_snooped || ic_snoop_hit_set || (!inv_req && !ic_clr_busy))
                        state <= IC_DONE;
                end

                IC_CI: begin
                    if (bus_rvalid)
                        bus_req <= 1'b0;
                    fill_rv_r <= bus_rvalid;
                    if (fill_rv_r) begin
                        fill_rv_r <= 1'b0;
                        state     <= IC_DONE;
                    end
                end

                IC_DONE: begin
                    state <= IC_IDLE;
                    if (idx_en && !ic_clr_busy && !flash_inv)
                        vipt_primed_r <= 1'b1;
                end

                default: state <= IC_IDLE;
            endcase
        end
    end

endmodule


module ppc603e_dcache #(
    parameter int WAYS             = 4,
    parameter int SB_LOG2          = 2,
    parameter bit PIPELINED_VIPT   = 1'b0,
    parameter bit PARALLEL_MMU     = 1'b0,
    parameter bit USE_M2_SNOOP_IN  = 1'b0,
    parameter bit MERGED_REAL_BAT0 = 1'b0,
    parameter bit FAST_DCBZ        = 1'b0
)(
    input  logic        clk,
    input  logic        rst,

    // Control
    input  logic        cache_en,      // HID0[DCE]
    input  logic        cache_lock,    // HID0[DLOCK]
    input  logic        flash_inv,     // HID0[DCFI] pulse

    // CPU Memory / Cache Op Request (aligned within 64-bit doubleword)
    input  logic        req,
    input  logic        we,
    input  logic        dcbz_op,       // Zero 32-byte cache line in RAM & local cache
    input  logic        dcbi_op,       // Invalidate 32-byte line locally & broadcast snoop
    input  logic [31:0] paddr,
    input  logic  [7:0] be,            // Big-endian byte enables within 64-bit doubleword
    input  logic [63:0] wdata,
    input  logic        ci,            // WIMG[I] caching-inhibited
    input  logic        is_lwarx,
    input  logic        is_stwcx,
    output logic        done,
    output logic [63:0] rdata,
    output logic        stwcx_ok,

    // External Snoop Invalidate Input (from peer CPU writes or PCI/ISA DMA writes)
    input  logic        snoop_inv_valid,
    input  logic [31:0] snoop_inv_paddr,

    // 64-bit 60x Bus Read/Write Master
    output logic        bus_req,
    output logic        bus_we,
    output logic        bus_dcbz,      // 1 = single-handshake 32B cache-block zero to coherent L2
    output logic [31:0] bus_paddr,
    output logic        bus_burst4,    // 1 = 4x64b 32-byte burst (line fill)
    output logic  [7:0] bus_be,
    output logic [63:0] bus_wdata,
    input  logic        bus_ack,       // Write beat accepted
    input  logic        bus_rvalid,    // Read beat valid
    input  logic [63:0] bus_rdata,

    // Optional VIPT 1-cycle lookahead, MEM1->MEM2 registered VIPT & Store Buffer status ports
    input  logic        lookup_req,    // Fast registered-MEM lookup intent (independent of MMU fault)
    input  logic        idx_en,
    input  logic [11:3] idx_ea,
    input  logic        m1_eval_en,
    input  logic [31:0] m1_paddr,
    input  logic        m1_ci,
    input  logic        m1_latch_m2,
    input  logic        m1_clear_m2,
    input  logic        m1_use_real,
    input  logic        m1_use_fast,
    input  logic  [3:0] m1_use_fast_w,
    input  logic  [3:0] m1_bat_m,
    input  logic        m1_use_tlb,
    input  logic        m1_tlb_hit1,
    input  logic [15:0] m1_tlb_hit1_lo,
    input  logic [15:0] m1_tlb_hit1_hi,
    input  logic [15:0] m1_tlb_hit1_w,
    input  logic [19:0] m1_rpn_fast,
    input  logic [79:0] m1_rpn_fast_w,
    input  logic [19:0] m1_rpn_real,
    input  logic [19:0] m1_rpn_bat0,
    input  logic [19:0] m1_rpn_bat1,
    input  logic [19:0] m1_rpn_bat2,
    input  logic [19:0] m1_rpn_bat3,
    input  logic [19:0] m1_rpn_tlb0,
    input  logic [19:0] m1_rpn_tlb1,
    input  logic  [2:0] m1_ea_lo,
    input  logic  [1:0] m1_ld_size_sel,
    input  logic        m1_ld_signed,
    input  logic        m1_use_alt_gpr_wd,
    input  logic [31:0] m1_alt_gpr_wd,
    input  logic        m2_fast_rd_cand,
    input  logic        m2_fast_wr_cand,
    input  logic [11:5] m2_set,
    input  logic        m2_snoop_hit_in,
    output logic [63:0] m1_fast_dw,    // Unregistered MEM1 VIPT hit doubleword
    output logic [31:0] m1_fast_ld32,  // Pre-aligned 32-bit MEM1 VIPT scalar load result
    output logic [63:0] m2_vipt_dw,    // Pure registered MEM2 VIPT hit doubleword (no DC_DONE mux)
    output logic        fast_vipt_done,// Fast 1-cycle VIPT completion (parallel with MMU fault check)
    output logic        inflight_done, // Non-IDLE completion (independent of req / paddr / MMU fault)
    output logic        ready,
    output logic        sb_empty,
    input  logic [31:5] ic_line_paddr, // I-cache miss line address for fine-grained SB hazard check
    output logic        sb_hit_ic_line,// 1 = valid SB entry targets ic_line_paddr[31:5]
    output logic        sb_bg_only     // 1 = bus_req is purely background SB drain while D$ is idle & !sb_full
);

    localparam int SB_DEPTH = 1 << SB_LOG2;

    wire _unused_ok = &{1'b0, paddr[2:0], snoop_inv_paddr[4:0], m1_paddr[2:0],
                        m1_clear_m2, m1_use_real, m1_use_fast, m1_use_fast_w, m1_bat_m, m1_use_tlb, m1_tlb_hit1,
                        m1_tlb_hit1_lo, m1_tlb_hit1_hi, m1_tlb_hit1_w,
                        m1_rpn_fast, m1_rpn_fast_w, m1_rpn_real, m1_rpn_bat0, m1_rpn_bat1, m1_rpn_bat2, m1_rpn_bat3,
                        m1_rpn_tlb0, m1_rpn_tlb1,
                        m1_ea_lo, m1_ld_size_sel, m1_ld_signed,
                        m1_use_alt_gpr_wd, m1_alt_gpr_wd,
                        m2_fast_rd_cand, m2_fast_wr_cand, m2_set, m2_snoop_hit_in};

    (* ramstyle = "M10K" *) logic [WAYS+1:0] dc_meta_ram [0:127]; // {repl_rr[1:0], valid[WAYS-1:0]}

    logic [WAYS-1:0] valid_q;
    logic [WAYS-1:0] fill_orig_valid;
    logic      [1:0] repl_rr_q;
    logic            dc_clr_busy;
    logic      [6:0] dc_clr_idx;
    logic            idle_snoop_hit;

    // VIPT lookahead & optional MEM1->MEM2 registered tag-compare/data stage
    logic            vipt_primed_r;
    logic      [8:0] vipt_didx_r;
    logic            dc_prev_snp_v_r;
    logic      [6:0] dc_prev_snp_set_r;
    logic            dc_held_snp_r;
    logic            m2_primed_ok_r;
    logic            m2_hit_r;
    logic      [1:0] m2_way_r;
    (* preserve, dont_merge *) logic [1:0] m2_way_q_r [4];
    logic     [63:0] m2_way_dw_r [WAYS];
    logic      [1:0] m2_repl_rr_r;
    logic [WAYS-1:0] m2_orig_valid_r;

    initial begin
        for (int s = 0; s < 128; s++)
            dc_meta_ram[s] = '0;
    end

    // lwarx / stwcx. reservation register (32-byte granule)
    logic        resv_valid;
    logic [31:5] resv_line;

    // Coherent write-through 64-bit coalescing Store Buffer (4 entries in core, SB_DEPTH parameterized):
    // - 32-bit coherency/address metadata ({paddr_hi[31:12], paddr_lo[11:3], wt_hit, wt_way}) in FFs
    // - 72-bit bus payload ({be[7:0], wdata[63:0]}) in reset-free M10K + 1-entry RDW bypass
    typedef struct packed {
        logic [31:12] paddr_hi;
        logic  [11:3] paddr_lo;
        logic         wt_hit;
        logic   [1:0] wt_way;
    } sb_meta_t;

    sb_meta_t   sb_q [SB_DEPTH];
    (* ramstyle = "M10K, no_rw_check" *) logic [71:0] sb_pay_ram [0:SB_DEPTH-1];
    logic           [71:0] sb_pay_q;
    logic                  sb_byp_v;
    logic           [71:0] sb_byp_d;
    logic   [SB_DEPTH-1:0] sb_valid;
    logic    [SB_LOG2-1:0] sb_head;
    logic    [SB_LOG2-1:0] sb_tail;
    logic      [SB_LOG2:0] sb_count;
    logic                  sb_bus_active;
    logic                  sb_push;
    logic                  sb_full_r;
    logic                  sb_empty_r;
    logic           [31:3] sb_last_paddr_r;
    logic            [7:0] sb_last_be_r;
    logic           [63:0] sb_last_wdata_r;
    logic                  sb_last_valid_r;
    logic                  lkp_sb_only_r;
    logic                  lkp_last_popped_r;

`ifdef VERILATOR
    initial begin
        for (int i = 0; i < SB_DEPTH; i++)
            sb_pay_ram[i] = 72'd0;
    end
`endif

    // 1-cycle registered write-through hit update into data_ram (decouples bus_ack from M10Ks)
    logic         wt_wb_valid_r;
    logic   [1:0] wt_wb_way_r;
    logic [31:12] wt_wb_tag_r;
    logic   [8:0] wt_wb_didx_r;
    logic   [7:0] wt_wb_be_r;
    logic  [63:0] wt_wb_wdata_r;
    logic         wt_rdw_valid_r;
    logic   [8:0] wt_rdw_didx_r;

    wire sb_full  = sb_full_r;
    assign sb_empty = sb_empty_r;

    typedef enum logic [3:0] {
        DC_IDLE     = 4'd0,
        DC_LOOKUP   = 4'd1,
        DC_FILL     = 4'd2,
        DC_CI_RD    = 4'd3,
        DC_WT_BUS   = 4'd4,
        DC_DCBZ_BUS = 4'd5,
        DC_DONE     = 4'd6,
        DC_WAIT_VWR = 4'd7,
        DC_WAIT_SB  = 4'd8,
        DC_MISS_REQ = 4'd9
    } dc_state_t;

    dc_state_t   state;
    logic [31:3] req_paddr_r;
    logic  [7:0] req_be_r;
    logic [63:0] req_wdata_r;
    logic        req_we_r, req_ci_r, req_lwarx_r, req_stwcx_r, req_dcbi_r, req_dcbz_r;
    logic [19:0] tag_rd   [WAYS];
    logic [63:0] data_rd  [WAYS];
    logic  [1:0] fill_beat;
    logic  [1:0] fill_way;
    logic        fill_snooped;
    logic        fill_rv_r;
    logic [63:0] fill_rd_r;
    logic        wt_hit_r;
    logic  [1:0] wt_way_r;
    logic [63:0] rdata_latch;
    logic        stwcx_ok_latch;

    assign ready = (state == DC_IDLE) && !dc_clr_busy && !flash_inv;

    // VIPT M10K read address steering (depends only on registered state/didx and invariant EA/PA[11:3])
    wire       in_idle            = (state == DC_IDLE);

    // Store Buffer full [31:3] physical 8-byte doubleword hazard + I-cache line snoop check
    assign sb_bg_only = sb_bus_active && in_idle && !sb_full;
    always_comb begin
        sb_hit_ic_line = in_idle ? ((lookup_req || req) && we && (paddr[31:5] == ic_line_paddr))
                                 : (req_we_r && (req_paddr_r[31:5] == ic_line_paddr));
        for (int i = 0; i < SB_DEPTH; i++) begin
            if (sb_valid[i] && ({sb_q[i].paddr_hi, sb_q[i].paddr_lo[11:5]} == ic_line_paddr))
                sb_hit_ic_line = 1'b1;
        end
    end

    logic eff_sb_hit_dw;
    logic unprimed_rd_sb_ok;
    generate
        if (PIPELINED_VIPT) begin : g_pipelined_sb_hit
            logic m1_sb_hit_any;
            logic m2_sb_hit_dw_r;
            always_comb begin
                m1_sb_hit_any = (wt_wb_valid_r && ({wt_wb_tag_r, wt_wb_didx_r} == m1_paddr[31:3])) ||
                                (in_idle ? ((lookup_req || req) && we && (paddr[31:3] == m1_paddr[31:3]))
                                         : (req_we_r && (req_paddr_r[31:3] == m1_paddr[31:3])));
                for (int i = 0; i < SB_DEPTH; i++) begin
                    if (sb_valid[i] && ({sb_q[i].paddr_hi, sb_q[i].paddr_lo} == m1_paddr[31:3]))
                        m1_sb_hit_any = 1'b1;
                end
            end
            always_ff @(posedge clk) begin
                if (rst || m1_clear_m2) begin
                    m2_sb_hit_dw_r <= 1'b0;
                end else if (m1_latch_m2) begin
                    m2_sb_hit_dw_r <= m1_sb_hit_any;
                end else if (sb_empty_r && !wt_wb_valid_r && !(in_idle && (lookup_req || req) && we)) begin
                    m2_sb_hit_dw_r <= 1'b0;
                end
            end
            assign eff_sb_hit_dw     = m2_sb_hit_dw_r;
            assign unprimed_rd_sb_ok = !m2_sb_hit_dw_r && sb_empty_r;
        end else begin : g_comb_sb_hit
            logic sb_hit_dw_cur;
            always_comb begin
                sb_hit_dw_cur = wt_wb_valid_r && ({wt_wb_tag_r, wt_wb_didx_r} == paddr[31:3]);
                for (int i = 0; i < SB_DEPTH; i++) begin
                    if (sb_valid[i] && ({sb_q[i].paddr_hi, sb_q[i].paddr_lo} == paddr[31:3]))
                        sb_hit_dw_cur = 1'b1;
                end
            end
            assign eff_sb_hit_dw     = sb_hit_dw_cur;
            assign unprimed_rd_sb_ok = !sb_hit_dw_cur;
        end
    endgenerate
    wire       dc_snp_eq_paddr    = (snoop_inv_paddr[11:5] == paddr[11:5]);
    wire       dc_snp_eq_m2       = (snoop_inv_paddr[11:5] == (PIPELINED_VIPT ? m2_set : paddr[11:5]));
    wire       dc_snp_eq_req      = (snoop_inv_paddr[11:5] == req_paddr_r[11:5]);
    wire       dc_snp_eq_m1       = (snoop_inv_paddr[11:5] == m1_paddr[11:5]);
    wire       dc_prev_snp_hit    = dc_prev_snp_v_r && (dc_prev_snp_set_r == vipt_didx_r[8:2]);
    wire       dc_idx_snoop_hit   = dc_prev_snp_hit || dc_held_snp_r;

    wire       dc_snp_m2_active   = USE_M2_SNOOP_IN ? m2_snoop_hit_in : (snoop_inv_valid && dc_snp_eq_m2);
    wire       m2_snoop_now       = flash_inv || dc_snp_m2_active;
    wire       eff_m2_ok          = in_idle && m2_primed_ok_r && !dc_clr_busy && !flash_inv;
    wire       eff_m2_hit         = m2_hit_r && !m2_snoop_now;
    wire [WAYS-1:0] eff_m2_orig_v = m2_snoop_now ? '0 : m2_orig_valid_r;

    wire       vipt_primed_ok     = vipt_primed_r && !(wt_rdw_valid_r && (wt_rdw_didx_r == vipt_didx_r));
    wire       vipt_can_eval      = PIPELINED_VIPT ? eff_m2_ok : (vipt_primed_ok && (paddr[11:3] == vipt_didx_r));
    wire       dc_may_skip_lookup = cache_en && !dcbz_op && !dcbi_op && (we ? !is_stwcx : !is_lwarx);
    wire       dc_need_lookup_rd  = lookup_req && !(dc_may_skip_lookup && vipt_can_eval);
    wire       dc_prime_we        = (in_idle && !req && dc_need_lookup_rd) || idx_en;
    wire       rd_use_idx_ea      = in_idle ? (!dc_need_lookup_rd && idx_en)
                                            : ((state == DC_DONE || state == DC_LOOKUP) && idx_en);
    wire [8:0] rd_alt_didx        = in_idle ? (dc_need_lookup_rd ? paddr[11:3]
                                                                 : (vipt_primed_r ? vipt_didx_r : paddr[11:3]))
                                            : req_paddr_r[11:3];
    wire [6:0] rd_set             = rd_use_idx_ea ? idx_ea[11:5] : rd_alt_didx[8:2];

    wire [1:0] dc_rr_wd = (WAYS == 2) ? {1'b0, ~fill_way[0]} : (fill_way + 2'd1);

    wire       dc_snoop_hit_set = flash_inv || (snoop_inv_valid && dc_snp_eq_req);
    wire       dc_idle_inv_op   = dcbi_op || dcbz_op || (!we && is_lwarx);
    wire       dc_lat_inv_op    = req_dcbi_r || req_dcbz_r || (!req_we_r && req_lwarx_r);

    // Local invalidating ops (dcbi, dcbz, lwarx) wait until sb_empty before invalidating valid_ram & issuing bus op
    wire       dc_idle_inv_fire = (state == DC_IDLE) && req && dc_idle_inv_op &&
                                  !dc_clr_busy && !flash_inv && !snoop_inv_valid && sb_empty;
    wire       dc_wait_inv_fire = (state == DC_WAIT_SB) && dc_lat_inv_op &&
                                  !dc_clr_busy && !flash_inv && !snoop_inv_valid && sb_empty;

    wire       dc_fill_vwr_req  = (((state == DC_FILL) && fill_rv_r && (fill_beat == 2'd3)) || (state == DC_WAIT_VWR)) &&
                                  !fill_snooped && !dc_snoop_hit_set;
    logic            dc_meta_we;
    logic      [6:0] dc_meta_wa;
    logic [WAYS+1:0] dc_meta_wd;
    logic [WAYS+1:0] dc_meta_q;

    always_comb begin
        dc_meta_we = 1'b0;
        dc_meta_wa = req_paddr_r[11:5];
        dc_meta_wd = '0;
        if (!rst) begin
            if (snoop_inv_valid) begin
                dc_meta_we = 1'b1;
                dc_meta_wa = snoop_inv_paddr[11:5];
                dc_meta_wd = '0;
            end else if (dc_clr_busy) begin
                dc_meta_we = 1'b1;
                dc_meta_wa = dc_clr_idx;
                dc_meta_wd = '0;
            end else if (dc_idle_inv_fire) begin
                dc_meta_we = 1'b1;
                dc_meta_wa = paddr[11:5];
                dc_meta_wd = '0;
            end else if (dc_wait_inv_fire) begin
                dc_meta_we = 1'b1;
                dc_meta_wa = req_paddr_r[11:5];
                dc_meta_wd = '0;
            end else if (dc_fill_vwr_req) begin
                dc_meta_we = 1'b1;
                dc_meta_wa = req_paddr_r[11:5];
                dc_meta_wd = {dc_rr_wd, (fill_orig_valid | (WAYS'(1) << fill_way))};
            end
        end
    end

    always_ff @(posedge clk) begin
        if (dc_meta_we)
            dc_meta_ram[dc_meta_wa] <= dc_meta_wd;
        dc_meta_q <= dc_meta_ram[rd_set];
    end
    assign {repl_rr_q, valid_q} = dc_meta_q;

    // Shared 4-way tag comparator for DC_LOOKUP (and DC_IDLE when PIPELINED_VIPT == 0)
    wire [19:0] cmp_tag       = (!PIPELINED_VIPT && in_idle) ? paddr[31:12] : req_paddr_r[31:12];
    wire        cmp_ci        = (!PIPELINED_VIPT && in_idle) ? ci           : req_ci_r;
    wire        cmp_snoop_set = flash_inv || (snoop_inv_valid && ((!PIPELINED_VIPT && in_idle) ? dc_snp_eq_paddr : dc_snp_eq_req));
    wire        cmp_prior_snp = (!PIPELINED_VIPT && in_idle) ? dc_idx_snoop_hit : idle_snoop_hit;

    (* keep = 1 *) wire dc_is_lkp_st = (state == DC_LOOKUP) && !lkp_sb_only_r;
    wire [WAYS-1:0] dc_eff_valid = (cmp_prior_snp || cmp_snoop_set) ? '0 : valid_q;
    logic [WAYS-1:0] raw_dc_way_hit_q     [4];
    logic [WAYS-1:0] raw_dc_way_hit_lat_q [4];
    logic [WAYS-1:0] dc_way_hit;
    logic [WAYS-1:0] dc_lkp_05_vec, dc_lkp_c6v_vec;
    logic            hit_any;
    logic      [1:0] hit_way_idx;
    genvar gcw, gcq;
    generate
        for (gcw = 0; gcw < WAYS; gcw++) begin : g_dc_lkp_cmp
            `PPC603E_TAG20_CMP(dc_lkp, tag_rd[gcw], cmp_tag);
            (* keep = 1 *) wire dc_lkp_way_en = dc_eff_valid[gcw] & cache_en & ~cmp_ci;
            (* keep = 1 *) wire dc_lkp_c6_v   = dc_lkp_way_en & (tag_rd[gcw][19:18] == cmp_tag[19:18]);
            (* keep = 1 *) wire dc_way_hit_w  = dc_lkp_05 & dc_lkp_c6_v;
            assign dc_way_hit[gcw]     = dc_way_hit_w;
            assign dc_lkp_05_vec[gcw]  = dc_lkp_05;
            assign dc_lkp_c6v_vec[gcw] = dc_lkp_c6_v;
            for (gcq = 0; gcq < 4; gcq++) begin : g_dc_lkp_q
                (* keep = 1 *) wire hit_q     = valid_q[gcw] & dc_lkp_05 & dc_lkp_c6;
                (* keep = 1 *) wire hit_q_lat = dc_is_lkp_st & valid_q[gcw] & dc_lkp_05 & dc_lkp_c6;
                assign raw_dc_way_hit_q[gcq][gcw]     = hit_q;
                assign raw_dc_way_hit_lat_q[gcq][gcw] = hit_q_lat;
            end
        end
    endgenerate
    (* keep = 1 *) wire hit_any_w   = |dc_way_hit;
    (* keep = 1 *) wire sb_lkp_h01  = (dc_lkp_05_vec[0] & dc_lkp_c6v_vec[0]) | (dc_lkp_05_vec[1] & dc_lkp_c6v_vec[1]);
    (* keep = 1 *) wire sb_lkp_h23  = ((WAYS > 2) ? (dc_lkp_05_vec[WAYS > 2 ? 2 : 0] & dc_lkp_c6v_vec[WAYS > 2 ? 2 : 0]) : 1'b0) |
                                      ((WAYS > 3) ? (dc_lkp_05_vec[WAYS > 3 ? 3 : 0] & dc_lkp_c6v_vec[WAYS > 3 ? 3 : 0]) : 1'b0);
    always_comb begin
        hit_any     = hit_any_w;
        hit_way_idx = 2'd0;
        for (int w = 1; w < WAYS; w++) begin
            if (dc_way_hit[w])
                hit_way_idx = 2'(w);
        end
    end

    // MEM1 4-way VIPT tag comparator & balanced 4-LUT byte-lane snoop-free load mux
    wire             m1_snoop_set = flash_inv || (snoop_inv_valid && dc_snp_eq_m1);
    wire  [WAYS-1:0] m1_eff_valid = (dc_idx_snoop_hit || m1_snoop_set) ? '0 : valid_q;
    logic [WAYS-1:0] m1_way_hit;
    logic      [3:0] m1_way_dsel     [WAYS];
    logic      [3:0] m1_way3_sel;
    logic [WAYS-1:0] m1_way_fast_ld;
    logic      [3:0] m1_way_tlb_ld   [WAYS];
    logic     [15:0] m1_way_hw       [WAYS];
    logic      [7:0] m1_way_by       [WAYS];
    (* keep = 1 *) logic [31:0] m1_way_ld32 [WAYS];
    logic            m1_hit_any;
    logic      [1:0] m1_hit_way_idx;

    genvar gdw;
    generate
        for (gdw = 0; gdw < WAYS; gdw++) begin : g_dc_m1_cmp
            if (PARALLEL_MMU && MERGED_REAL_BAT0) begin : g_par_merged
                // Direct Level-1 tag compare against pure-FF Real/DBAT0..3 RPNs (cuts 2 upstream MMU mux LUT levels)
                wire  [4:0] rpn_lo5_w = m1_rpn_fast_w[gdw*20 +: 5];
                (* keep = 1 *) wire dc_flo_a = valid_q[gdw] & (tag_rd[gdw][1:0] == rpn_lo5_w[1:0]);
                (* keep = 1 *) wire dc_flo_b = (tag_rd[gdw][4:2] == rpn_lo5_w[4:2]);

                (* keep = 1 *) wire dc_b0_c1 = (tag_rd[gdw][7:5]   == m1_rpn_bat0[7:5]);
                (* keep = 1 *) wire dc_b0_c2 = (tag_rd[gdw][10:8]  == m1_rpn_bat0[10:8]);
                (* keep = 1 *) wire dc_b0_c3 = (tag_rd[gdw][13:11] == m1_rpn_bat0[13:11]);
                (* keep = 1 *) wire dc_b0_c4 = (tag_rd[gdw][16:14] == m1_rpn_bat0[16:14]);
                (* keep = 1 *) wire dc_b0_c5 = (tag_rd[gdw][19:17] == m1_rpn_bat0[19:17]);
                (* keep = 1 *) wire dc_b0_hi = m1_bat_m[0] & dc_b0_c1 & dc_b0_c2 & dc_b0_c3 & dc_b0_c4 & dc_b0_c5;

                (* keep = 1 *) wire dc_b1_c1 = (tag_rd[gdw][7:5]   == m1_rpn_bat1[7:5]);
                (* keep = 1 *) wire dc_b1_c2 = (tag_rd[gdw][10:8]  == m1_rpn_bat1[10:8]);
                (* keep = 1 *) wire dc_b1_c3 = (tag_rd[gdw][13:11] == m1_rpn_bat1[13:11]);
                (* keep = 1 *) wire dc_b1_c4 = (tag_rd[gdw][16:14] == m1_rpn_bat1[16:14]);
                (* keep = 1 *) wire dc_b1_c5 = (tag_rd[gdw][19:17] == m1_rpn_bat1[19:17]);
                (* keep = 1 *) wire dc_b1_hi = m1_bat_m[1] & dc_b1_c1 & dc_b1_c2 & dc_b1_c3 & dc_b1_c4 & dc_b1_c5;

                (* keep = 1 *) wire dc_b2_c1 = (tag_rd[gdw][7:5]   == m1_rpn_bat2[7:5]);
                (* keep = 1 *) wire dc_b2_c2 = (tag_rd[gdw][10:8]  == m1_rpn_bat2[10:8]);
                (* keep = 1 *) wire dc_b2_c3 = (tag_rd[gdw][13:11] == m1_rpn_bat2[13:11]);
                (* keep = 1 *) wire dc_b2_c4 = (tag_rd[gdw][16:14] == m1_rpn_bat2[16:14]);
                (* keep = 1 *) wire dc_b2_c5 = (tag_rd[gdw][19:17] == m1_rpn_bat2[19:17]);
                (* keep = 1 *) wire dc_b2_hi = m1_use_fast_w[1] & dc_b2_c1 & dc_b2_c2 & dc_b2_c3 & dc_b2_c4 & dc_b2_c5;

                (* keep = 1 *) wire dc_b3_c1 = (tag_rd[gdw][7:5]   == m1_rpn_bat3[7:5]);
                (* keep = 1 *) wire dc_b3_c2 = (tag_rd[gdw][10:8]  == m1_rpn_bat3[10:8]);
                (* keep = 1 *) wire dc_b3_c3 = (tag_rd[gdw][13:11] == m1_rpn_bat3[13:11]);
                (* keep = 1 *) wire dc_b3_c4 = (tag_rd[gdw][16:14] == m1_rpn_bat3[16:14]);
                (* keep = 1 *) wire dc_b3_c5 = (tag_rd[gdw][19:17] == m1_rpn_bat3[19:17]);
                (* keep = 1 *) wire dc_b3_hi = m1_use_fast_w[2] & dc_b3_c1 & dc_b3_c2 & dc_b3_c3 & dc_b3_c4 & dc_b3_c5;

                (* keep = 1 *) wire dc_fast_hit_w = dc_flo_a & dc_flo_b & (dc_b0_hi | dc_b1_hi | dc_b2_hi | dc_b3_hi);

                `PPC603E_TAG20_CMP(dc_t0, tag_rd[gdw], m1_rpn_tlb0);
                `PPC603E_TAG20_CMP(dc_t1, tag_rd[gdw], m1_rpn_tlb1);
                wire dc_unused_c6 = &{1'b0, dc_t0_c6, dc_t1_c6, m1_bat_m[3:2], m1_use_fast_w[0],
                                      m1_rpn_fast_w[gdw*20 + 5 +: 15],
                                      m1_rpn_bat0[4:0], m1_rpn_bat1[4:0], m1_rpn_bat2[4:0], m1_rpn_bat3[4:0]};

                (* keep = 1 *) wire dc_t0_c6_w  = valid_q[gdw] & m1_use_fast_w[3] & (tag_rd[gdw][19:18] == m1_rpn_tlb0[19:18]);
                (* keep = 1 *) wire dc_t1_c6_w  = valid_q[gdw] & m1_use_fast_w[3] & (tag_rd[gdw][19:18] == m1_rpn_tlb1[19:18]);
                (* keep = 1 *) wire dc_m1_hit_w = dc_fast_hit_w |
                                                  (m1_tlb_hit1_w[gdw] ? (dc_t1_05 & dc_t1_c6_w) : (dc_t0_05 & dc_t0_c6_w));
                assign m1_way_hit[gdw] = dc_m1_hit_w | (1'b0 & dc_unused_c6);

                if (gdw >= 1) begin : g_dc_dsel_hi
                    assign m1_way_fast_ld[gdw] = 1'b0;
                    assign m1_way_tlb_ld[gdw]  = 4'b0000;
                    genvar gmb_s;
                    for (gmb_s = 0; gmb_s < 4; gmb_s++) begin : g_w_byte
                        localparam int HIDX = (gdw * 4) + gmb_s;
                        (* keep = 1 *) wire dc_way_hit_b = dc_fast_hit_w |
                            (m1_tlb_hit1_w[HIDX] ? (dc_t1_05 & dc_t1_c6_w) : (dc_t0_05 & dc_t0_c6_w));
                        assign m1_way_dsel[gdw][gmb_s] = dc_way_hit_b;
                        if (gdw == 3) begin : g_w3_sel
                            (* keep = 1 *) wire dc_way3_sel_b = dc_fast_hit_w |
                                (m1_tlb_hit1_w[HIDX] ? (dc_t1_05 & dc_t1_c6_w) : (dc_t0_05 & dc_t0_c6_w));
                            assign m1_way3_sel[gmb_s] = dc_way3_sel_b;
                        end
                    end
                end else begin : g_dc_dsel0
                    assign m1_way_fast_ld[0] = 1'b0;
                    assign m1_way_tlb_ld[0]  = 4'b0000;
                    assign m1_way_dsel[0]    = 4'b0000;
                end
            end else if (PARALLEL_MMU) begin : g_par_cmp
                // Share low 6 bits [4:0] (and [2:0] c0) across pure-FF real & BAT0..3 RPNs; pre-fold enables into [19:18] c6 at Level 1
                (* keep = 1 *) wire dc_rf_c0 = (tag_rd[gdw][2:0] == m1_rpn_real[2:0]);
                (* keep = 1 *) wire dc_tr_c1  = (tag_rd[gdw][5:3]   == m1_rpn_real[5:3]);
                (* keep = 1 *) wire dc_tr_c2  = (tag_rd[gdw][8:6]   == m1_rpn_real[8:6]);
                (* keep = 1 *) wire dc_tr_c3  = (tag_rd[gdw][11:9]  == m1_rpn_real[11:9]);
                (* keep = 1 *) wire dc_tr_c4  = (tag_rd[gdw][14:12] == m1_rpn_real[14:12]);
                (* keep = 1 *) wire dc_tr_c5  = (tag_rd[gdw][17:15] == m1_rpn_real[17:15]);
                (* keep = 1 *) wire dc_tr_05  = dc_rf_c0 & dc_tr_c1 & dc_tr_c2 & dc_tr_c3 & dc_tr_c4 & dc_tr_c5;

                (* keep = 1 *) wire dc_tb0_c1 = (tag_rd[gdw][5:3]   == m1_rpn_bat0[5:3]);
                (* keep = 1 *) wire dc_tb0_c2 = (tag_rd[gdw][8:6]   == m1_rpn_bat0[8:6]);
                (* keep = 1 *) wire dc_tb0_c3 = (tag_rd[gdw][11:9]  == m1_rpn_bat0[11:9]);
                (* keep = 1 *) wire dc_tb0_c4 = (tag_rd[gdw][14:12] == m1_rpn_bat0[14:12]);
                (* keep = 1 *) wire dc_tb0_c5 = (tag_rd[gdw][17:15] == m1_rpn_bat0[17:15]);
                (* keep = 1 *) wire dc_tb0_05 = dc_rf_c0 & dc_tb0_c1 & dc_tb0_c2 & dc_tb0_c3 & dc_tb0_c4 & dc_tb0_c5;

                (* keep = 1 *) wire dc_tb1_c1 = (tag_rd[gdw][5:3]   == m1_rpn_bat1[5:3]);
                (* keep = 1 *) wire dc_tb1_c2 = (tag_rd[gdw][8:6]   == m1_rpn_bat1[8:6]);
                (* keep = 1 *) wire dc_tb1_c3 = (tag_rd[gdw][11:9]  == m1_rpn_bat1[11:9]);
                (* keep = 1 *) wire dc_tb1_c4 = (tag_rd[gdw][14:12] == m1_rpn_bat1[14:12]);
                (* keep = 1 *) wire dc_tb1_c5 = (tag_rd[gdw][17:15] == m1_rpn_bat1[17:15]);
                (* keep = 1 *) wire dc_tb1_05 = dc_rf_c0 & dc_tb1_c1 & dc_tb1_c2 & dc_tb1_c3 & dc_tb1_c4 & dc_tb1_c5;

                (* keep = 1 *) wire dc_tb2_c1 = (tag_rd[gdw][5:3]   == m1_rpn_bat2[5:3]);
                (* keep = 1 *) wire dc_tb2_c2 = (tag_rd[gdw][8:6]   == m1_rpn_bat2[8:6]);
                (* keep = 1 *) wire dc_tb2_c3 = (tag_rd[gdw][11:9]  == m1_rpn_bat2[11:9]);
                (* keep = 1 *) wire dc_tb2_c4 = (tag_rd[gdw][14:12] == m1_rpn_bat2[14:12]);
                (* keep = 1 *) wire dc_tb2_c5 = (tag_rd[gdw][17:15] == m1_rpn_bat2[17:15]);
                (* keep = 1 *) wire dc_tb2_05 = dc_rf_c0 & dc_tb2_c1 & dc_tb2_c2 & dc_tb2_c3 & dc_tb2_c4 & dc_tb2_c5;

                (* keep = 1 *) wire dc_tb3_c1 = (tag_rd[gdw][5:3]   == m1_rpn_bat3[5:3]);
                (* keep = 1 *) wire dc_tb3_c2 = (tag_rd[gdw][8:6]   == m1_rpn_bat3[8:6]);
                (* keep = 1 *) wire dc_tb3_c3 = (tag_rd[gdw][11:9]  == m1_rpn_bat3[11:9]);
                (* keep = 1 *) wire dc_tb3_c4 = (tag_rd[gdw][14:12] == m1_rpn_bat3[14:12]);
                (* keep = 1 *) wire dc_tb3_c5 = (tag_rd[gdw][17:15] == m1_rpn_bat3[17:15]);
                (* keep = 1 *) wire dc_tb3_05 = dc_rf_c0 & dc_tb3_c1 & dc_tb3_c2 & dc_tb3_c3 & dc_tb3_c4 & dc_tb3_c5;

                `PPC603E_TAG20_CMP(dc_t0, tag_rd[gdw], m1_rpn_tlb0);
                `PPC603E_TAG20_CMP(dc_t1, tag_rd[gdw], m1_rpn_tlb1);
                wire                dc_unused_c6   = &{1'b0, dc_t0_c6, dc_t1_c6, m1_rpn_bat0[2:0], m1_rpn_bat1[2:0], m1_rpn_bat2[2:0], m1_rpn_bat3[2:0]};

                (* keep = 1 *) wire dc_tr_c6_ev  = valid_q[gdw] & m1_use_real & (tag_rd[gdw][19:18] == m1_rpn_real[19:18]);
                (* keep = 1 *) wire dc_tb0_c6_ev = valid_q[gdw] & m1_bat_m[0] & (tag_rd[gdw][19:18] == m1_rpn_bat0[19:18]);
                (* keep = 1 *) wire dc_tb1_c6_ev = valid_q[gdw] & m1_bat_m[1] & (tag_rd[gdw][19:18] == m1_rpn_bat1[19:18]);
                (* keep = 1 *) wire dc_tb2_c6_ev = valid_q[gdw] & m1_bat_m[2] & (tag_rd[gdw][19:18] == m1_rpn_bat2[19:18]);
                (* keep = 1 *) wire dc_tb3_c6_ev = valid_q[gdw] & m1_bat_m[3] & (tag_rd[gdw][19:18] == m1_rpn_bat3[19:18]);
                (* keep = 1 *) wire dc_t0_c6_ev  = valid_q[gdw] & m1_use_tlb  & (tag_rd[gdw][19:18] == m1_rpn_tlb0[19:18]);
                (* keep = 1 *) wire dc_t1_c6_ev  = valid_q[gdw] & m1_use_tlb  & (tag_rd[gdw][19:18] == m1_rpn_tlb1[19:18]);
                (* keep = 1 *) wire dc_ev_ga     = (dc_tr_05  & dc_tr_c6_ev)  | (dc_tb0_05 & dc_tb0_c6_ev) | (dc_tb1_05 & dc_tb1_c6_ev);
                (* keep = 1 *) wire dc_ev_gb     = (dc_tb2_05 & dc_tb2_c6_ev) | (dc_tb3_05 & dc_tb3_c6_ev);
                (* keep = 1 *) wire dc_ev_gt     = (m1_tlb_hit1_lo[gdw] & m1_tlb_hit1_hi[gdw]) ? (dc_t1_05 & dc_t1_c6_ev)
                                                                                                : (dc_t0_05 & dc_t0_c6_ev);
                (* keep = 1 *) wire dc_m1_hit_w  = dc_ev_ga | dc_ev_gb | dc_ev_gt;
                assign m1_way_hit[gdw] = dc_m1_hit_w | (1'b0 & dc_unused_c6);

                if (gdw > 0) begin : g_dc_dsel
                    wire                dc_ld_v_ok   = valid_q[gdw] & ~m1_use_alt_gpr_wd;
                    (* keep = 1 *) wire dc_tr_c6_ld  = dc_ld_v_ok & m1_use_real & (tag_rd[gdw][19:18] == m1_rpn_real[19:18]);
                    (* keep = 1 *) wire dc_tb0_c6_ld = dc_ld_v_ok & m1_bat_m[0] & (tag_rd[gdw][19:18] == m1_rpn_bat0[19:18]);
                    (* keep = 1 *) wire dc_tb1_c6_ld = dc_ld_v_ok & m1_bat_m[1] & (tag_rd[gdw][19:18] == m1_rpn_bat1[19:18]);
                    (* keep = 1 *) wire dc_tb2_c6_ld = dc_ld_v_ok & m1_bat_m[2] & (tag_rd[gdw][19:18] == m1_rpn_bat2[19:18]);
                    (* keep = 1 *) wire dc_tb3_c6_ld = dc_ld_v_ok & m1_bat_m[3] & (tag_rd[gdw][19:18] == m1_rpn_bat3[19:18]);
                    (* keep = 1 *) wire dc_t0_c6_ld  = dc_ld_v_ok & m1_use_tlb  & (tag_rd[gdw][19:18] == m1_rpn_tlb0[19:18]);
                    (* keep = 1 *) wire dc_t1_c6_ld  = dc_ld_v_ok & m1_use_tlb  & (tag_rd[gdw][19:18] == m1_rpn_tlb1[19:18]);
                    (* keep = 1 *) wire dc_ld_ga     = (dc_tr_05  & dc_tr_c6_ld)  | (dc_tb0_05 & dc_tb0_c6_ld) | (dc_tb1_05 & dc_tb1_c6_ld);
                    (* keep = 1 *) wire dc_ld_gb     = (dc_tb2_05 & dc_tb2_c6_ld) | (dc_tb3_05 & dc_tb3_c6_ld);
                    (* keep = 1 *) wire bat_any_w    = dc_ld_ga | dc_ld_gb;
                    (* keep = 1 *) wire dc_t0_all_ld = dc_t0_05 & dc_t0_c6_ld;
                    (* keep = 1 *) wire dc_t1_all_ld = dc_t1_05 & dc_t1_c6_ld;
                    assign m1_way_fast_ld[gdw] = bat_any_w;
                    genvar gpb;
                    for (gpb = 0; gpb < 4; gpb++) begin : g_wp_byte
                        localparam int HIDX = (gdw * 4) + gpb;
                        (* keep = 1 *) wire dc_tlb_ld  = (m1_tlb_hit1_lo[HIDX] & m1_tlb_hit1_hi[HIDX]) ? dc_t1_all_ld : dc_t0_all_ld;
                        (* keep = 1 *) wire dc_dsel_ld = bat_any_w | dc_tlb_ld;
                        assign m1_way_tlb_ld[gdw][gpb] = dc_tlb_ld;
                        assign m1_way_dsel[gdw][gpb]   = dc_dsel_ld;
                        if (gdw == 3) begin : g_wp3_sel
                            assign m1_way3_sel[gpb] = dc_dsel_ld;
                        end
                    end
                end else begin : g_dc_dsel0
                    assign m1_way_fast_ld[0] = 1'b0;
                    assign m1_way_tlb_ld[0]  = 4'b0000;
                    assign m1_way_dsel[0]    = 4'b0000;
                end
            end else begin : g_ser_cmp
                (* keep = 1 *) wire dc_m1_hit_w = valid_q[gdw] && (tag_rd[gdw] == m1_paddr[31:12]);
                assign m1_way_hit[gdw] = dc_m1_hit_w;
                if (gdw > 0) begin : g_dc_dsel
                    (* keep = 1 *) wire dc_data_sel_ld = valid_q[gdw] && !m1_use_alt_gpr_wd && (tag_rd[gdw] == m1_paddr[31:12]);
                    assign m1_way_fast_ld[gdw] = dc_data_sel_ld;
                    assign m1_way_tlb_ld[gdw]  = 4'b0000;
                    assign m1_way_dsel[gdw]    = {4{dc_data_sel_ld}};
                    if (gdw == 3) begin : g_ws3_sel
                        assign m1_way3_sel = {4{dc_data_sel_ld}};
                    end
                end else begin : g_dc_dsel0
                    assign m1_way_fast_ld[0] = 1'b0;
                    assign m1_way_tlb_ld[0]  = 4'b0000;
                    assign m1_way_dsel[0]    = 4'b0000;
                end
            end
        end
    endgenerate

    logic [63:0] hit_dw;
    genvar ghq;
    generate
        if (WAYS == 2) begin : g_dc_hit_dw2
            for (ghq = 0; ghq < 4; ghq++) begin : g_hq2
                assign hit_dw[ghq*16 +: 16] = raw_dc_way_hit_q[ghq][1] ? data_rd[1][ghq*16 +: 16] : data_rd[0][ghq*16 +: 16];
            end
        end else begin : g_dc_hit_dw4
            for (ghq = 0; ghq < 4; ghq++) begin : g_hq4
                (* keep = 1 *) wire [15:0] dc_dw_01 = raw_dc_way_hit_q[ghq][1] ? data_rd[1][ghq*16 +: 16] : data_rd[0][ghq*16 +: 16];
                (* keep = 1 *) wire [15:0] dc_dw_23 = raw_dc_way_hit_q[ghq][3] ? data_rd[3][ghq*16 +: 16] : data_rd[2][ghq*16 +: 16];
                assign hit_dw[ghq*16 +: 16] = (raw_dc_way_hit_q[ghq][3] | raw_dc_way_hit_q[ghq][2]) ? dc_dw_23 : dc_dw_01;
            end
        end
    endgenerate

    (* keep = 1 *) wire dc_m1_no_snp_en   = cache_en & ~m1_ci & ~dc_idx_snoop_hit & ~m1_snoop_set;
    (* keep = 1 *) wire dc_m1_no_snp_noci = cache_en & ~dc_idx_snoop_hit & ~m1_snoop_set;
    wire                m2_do_latch_hit   = !rst && PIPELINED_VIPT && !flash_inv && in_idle && !m1_clear_m2 && m1_latch_m2;
    wire                m2_do_snp_clr     = PIPELINED_VIPT && !flash_inv && in_idle && !m1_clear_m2 && !m1_latch_m2 && dc_snp_m2_active;
    (* keep = 1 *) wire m2_hit_cand_noci  = m2_do_latch_hit & dc_m1_no_snp_noci & (|m1_way_hit);
    (* keep = 1 *) wire m2_hit_else_val   = !rst && PIPELINED_VIPT && !m2_do_latch_hit && !m2_do_snp_clr && m2_hit_r;
    (* keep = 1 *) wire next_m2_hit_w     = (~m1_ci & m2_hit_cand_noci) | m2_hit_else_val;
    wire                _unused_m1_hit  = &{1'b0, m1_hit_any};
    always_comb begin
        for (int w = 0; w < WAYS; w++) begin
            unique case (m1_ea_lo[2:1])
                2'b00:   m1_way_hw[w] = data_rd[w][63:48];
                2'b01:   m1_way_hw[w] = data_rd[w][47:32];
                2'b10:   m1_way_hw[w] = data_rd[w][31:16];
                default: m1_way_hw[w] = data_rd[w][15:0];
            endcase
            m1_way_by[w] = m1_ea_lo[0] ? m1_way_hw[w][7:0] : m1_way_hw[w][15:8];
            unique case (m1_ld_size_sel)
                2'b00:   m1_way_ld32[w] = {24'd0, m1_way_by[w]};
                2'b01:   m1_way_ld32[w] = {{16{m1_ld_signed & m1_way_hw[w][15]}}, m1_way_hw[w]};
                default: m1_way_ld32[w] = m1_ea_lo[2] ? data_rd[w][31:0] : data_rd[w][63:32];
            endcase
        end
        m1_hit_any     = dc_m1_no_snp_en && (|m1_way_hit);
        m1_hit_way_idx = 2'd0;
        for (int w = 1; w < WAYS; w++) begin
            if (m1_way_hit[w])
                m1_hit_way_idx |= 2'(w);
        end
    end

    wire _unused_way0_hits = &{1'b0, raw_dc_way_hit_q[0][0], raw_dc_way_hit_q[1][0], raw_dc_way_hit_q[2][0], raw_dc_way_hit_q[3][0],
                               raw_dc_way_hit_lat_q[0][1:0], raw_dc_way_hit_lat_q[1][1:0],
                               raw_dc_way_hit_lat_q[2][1:0], raw_dc_way_hit_lat_q[3][1:0],
                               m1_way_dsel[0], m1_tlb_hit1_lo, m1_tlb_hit1_hi};

    genvar gmb;
    generate
        if (WAYS == 2) begin : g_dc_m1_mux2
            assign m1_way3_sel = 4'b0000;
            for (gmb = 0; gmb < 4; gmb++) begin : g_m1_b2
                (* keep = 1 *) wire [7:0] fast_b = m1_use_alt_gpr_wd
                    ? m1_alt_gpr_wd[gmb*8 +: 8]
                    : (m1_way_dsel[1][gmb] ? m1_way_ld32[1][gmb*8 +: 8] : m1_way_ld32[0][gmb*8 +: 8]);
                assign m1_fast_ld32[gmb*8 +: 8] = fast_b;
            end
            assign m2_vipt_dw = m2_way_r[0] ? m2_way_dw_r[1] : m2_way_dw_r[0];
        end else begin : g_dc_m1_mux4
            wire _unused_m1_dsel4 = &{1'b0, m1_way_fast_ld,
                                      m1_way_tlb_ld[0], m1_way_tlb_ld[1], m1_way_tlb_ld[2], m1_way_tlb_ld[3]};
            for (gmb = 0; gmb < 4; gmb++) begin : g_m1_b4
                (* keep = 1 *) wire [7:0] ld01_b = m1_use_alt_gpr_wd
                    ? m1_alt_gpr_wd[gmb*8 +: 8]
                    : (m1_way_dsel[1][gmb] ? m1_way_ld32[1][gmb*8 +: 8] : m1_way_ld32[0][gmb*8 +: 8]);
                (* keep = 1 *) wire [7:0] ld23_b = m1_use_alt_gpr_wd
                    ? m1_alt_gpr_wd[gmb*8 +: 8]
                    : (m1_way3_sel[gmb] ? m1_way_ld32[3][gmb*8 +: 8] : m1_way_ld32[2][gmb*8 +: 8]);
                (* keep = 1 *) wire [7:0] fast_b = (m1_way_dsel[3][gmb] | m1_way_dsel[2][gmb]) ? ld23_b : ld01_b;
                assign m1_fast_ld32[gmb*8 +: 8] = fast_b ^ {7'd0, 1'b0 & _unused_m1_dsel4};
            end
            for (gmb = 0; gmb < 4; gmb++) begin : g_m2_vipt_q
                (* keep = 1 *) wire [15:0] vdw_q = m2_way_dw_r[m2_way_q_r[gmb]][gmb*16 +: 16];
                assign m2_vipt_dw[gmb*16 +: 16] = vdw_q;
            end
        end
    endgenerate

    wire idle_vipt_hit           = PIPELINED_VIPT ? eff_m2_hit    : hit_any;
    wire [1:0] idle_vipt_way     = PIPELINED_VIPT ? m2_way_r      : hit_way_idx;
    wire [1:0] idle_repl_rr      = PIPELINED_VIPT ? m2_repl_rr_r  : repl_rr_q;
    wire [WAYS-1:0] idle_orig_v  = PIPELINED_VIPT ? eff_m2_orig_v : dc_eff_valid;

    // Store Buffer & VIPT single-cycle completion strobes (2-LUT pure-FF evaluation when PIPELINED_VIPT == 1)
    wire fast_idle_rd     = in_idle && !we && cache_en && !ci && !dcbz_op && !dcbi_op && !is_lwarx;
    wire fast_idle_wr     = in_idle &&  we && cache_en && !ci && !dcbz_op && !dcbi_op && !is_stwcx;
    wire eff_fast_rd      = PIPELINED_VIPT ? (in_idle && m2_fast_rd_cand) : fast_idle_rd;
    wire eff_fast_wr      = PIPELINED_VIPT ? (in_idle && m2_fast_wr_cand) : fast_idle_wr;
    wire _unused_fast_rw  = &{1'b0, fast_idle_rd, fast_idle_wr};
    wire fast_vipt_rd_ok  = eff_fast_rd && vipt_can_eval && !dc_clr_busy && !flash_inv && !eff_sb_hit_dw && idle_vipt_hit;
    wire fast_vipt_wr_ok  = eff_fast_wr && vipt_can_eval && !dc_clr_busy && !flash_inv && !sb_full;
    assign fast_vipt_done = fast_vipt_rd_ok || fast_vipt_wr_ok;

    wire idle_cache_rd        = req && eff_fast_rd;
    wire vipt_load_eval_noreq = eff_fast_rd && vipt_can_eval && !dc_clr_busy && !flash_inv && !eff_sb_hit_dw;
    wire vipt_load_eval       = idle_cache_rd && vipt_can_eval && !dc_clr_busy && !flash_inv && !eff_sb_hit_dw;
    wire vipt_store_push   = req && fast_vipt_wr_ok;
    wire lookup_store_push = (state == DC_LOOKUP) && req_we_r && cache_en && !req_ci_r &&
                             !req_stwcx_r && !req_dcbz_r && !req_dcbi_r && !sb_full;

    assign sb_push = vipt_store_push || lookup_store_push;
    wire   sb_pop  = sb_bus_active && bus_ack;

    wire           [31:3] sb_store_paddr  = in_idle ? paddr[31:3] : req_paddr_r[31:3];
    wire            [7:0] sb_store_be     = in_idle ? be          : req_be_r;
    wire           [63:0] sb_store_wdata  = in_idle ? wdata       : req_wdata_r;
    wire    [SB_LOG2-1:0] sb_tail_m1      = sb_tail - SB_LOG2'(1);
    wire                  sb_slot_uniss   = sb_pop ? (sb_count >= (SB_LOG2+1)'(3))
                                                   : (sb_count >= (SB_LOG2+1)'(2));
    wire                  sb_do_coalesce  = sb_push && sb_slot_uniss && (sb_store_paddr == sb_last_paddr_r);
    wire                  sb_alloc        = sb_push && !sb_do_coalesce;
    wire    [SB_LOG2-1:0] sb_wr_idx       = sb_do_coalesce ? sb_tail_m1 : sb_tail;
    wire            [7:0] sb_merged_be    = sb_last_be_r | sb_store_be;
    logic          [63:0] sb_merged_wdata;
    always_comb begin
        for (int b = 0; b < 8; b++)
            sb_merged_wdata[b*8 +: 8] = sb_store_be[b] ? sb_store_wdata[b*8 +: 8] : sb_last_wdata_r[b*8 +: 8];
    end
    wire           [71:0] sb_wr_pay       = sb_do_coalesce ? {sb_merged_be, sb_merged_wdata}
                                                           : {sb_store_be,  sb_store_wdata};

    wire    [SB_LOG2-1:0] sb_next_head    = sb_head + SB_LOG2'(1);
    wire    [SB_LOG2-1:0] next_sb_head_w  = rst ? '0 : (sb_pop ? sb_next_head : sb_head);
    wire                  next_sb_act_w   = rst ? 1'b0 :
                                            (sb_pop ? (sb_count > (SB_LOG2+1)'(1)) :
                                            ((!sb_bus_active && (sb_count != '0)) ? 1'b1 : sb_bus_active));
    wire    [SB_LOG2-1:0] next_sb_raddr   = next_sb_act_w ? (next_sb_head_w + SB_LOG2'(1)) : next_sb_head_w;
    wire           [71:0] sb_pay_eff      = sb_byp_v ? sb_byp_d : sb_pay_q;
    wire            [7:0] sb_pay_be       = sb_pay_eff[71:64];
    wire           [63:0] sb_pay_wdata    = sb_pay_eff[63:0];

    always_ff @(posedge clk) begin
        if (!rst && sb_push)
            sb_pay_ram[sb_wr_idx] <= sb_wr_pay;
        sb_pay_q <= sb_pay_ram[next_sb_raddr];
    end

    sb_meta_t sb_head_e, sb_next_e;
    assign sb_head_e = sb_q[sb_head];
    assign sb_next_e = sb_q[sb_next_head];

    wire sb_head_snoop_now = flash_inv ||
                             (snoop_inv_valid && (snoop_inv_paddr[11:5] == sb_head_e.paddr_lo[11:5]));
    wire sb_wt_latch       = sb_pop && sb_head_e.wt_hit && !sb_head_snoop_now;
    wire stwcx_wt_latch    = (state == DC_WT_BUS) && bus_ack && req_we_r && wt_hit_r &&
                             !fill_snooped && !dc_snoop_hit_set;
    wire wt_wb_snoop_now   = flash_inv ||
                             (snoop_inv_valid && (snoop_inv_paddr[11:5] == wt_wb_didx_r[8:2]));
    wire wt_wb_fire        = wt_wb_valid_r && (state != DC_FILL) && !wt_wb_snoop_now;

    logic        way_tag_we  [WAYS];
    logic        way_data_we [WAYS];
    logic  [7:0] way_data_be;
    logic [63:0] way_data_wd;
    logic  [8:0] way_data_wa;
    logic  [6:0] way_tag_wa;
    logic [19:0] way_tag_wd;

    always_comb begin
        way_data_wd = (state == DC_FILL) ? fill_rd_r : wt_wb_wdata_r;
        way_data_wa = (state == DC_FILL) ? {req_paddr_r[11:5], fill_beat} : wt_wb_didx_r;
        way_data_be = (state == DC_FILL) ? 8'hFF : wt_wb_be_r;
        way_tag_wa  = req_paddr_r[11:5];
        way_tag_wd  = req_paddr_r[31:12];
        for (int w = 0; w < WAYS; w++) begin
            way_tag_we[w]  = 1'b0;
            way_data_we[w] = 1'b0;
            if (state == DC_FILL && fill_rv_r && (int'(fill_way) == w)) begin
                way_data_we[w] = 1'b1;
                if (fill_beat == 2'd3) way_tag_we[w] = 1'b1;
            end else if (wt_wb_fire && (int'(wt_wb_way_r) == w)) begin
                way_data_we[w] = 1'b1;
            end
        end
    end

    // M10K Simple-Dual-Port RDW collision checks against registered paddr/req_paddr_r only (never EX idx_ea)
    wire sb_rdw_paddr = wt_wb_fire && (wt_wb_didx_r == paddr[11:3]);
    wire sb_rdw_req   = wt_wb_fire && (wt_wb_didx_r == req_paddr_r[11:3]);

    (* ramstyle = "M10K, no_rw_check" *) logic [7:0][7:0] dc_data_w0 [0:511];
    (* ramstyle = "M10K, no_rw_check" *) logic [7:0][7:0] dc_data_w1 [0:511];
    (* ramstyle = "M10K, no_rw_check" *) logic [7:0][7:0] dc_data_w2 [0:511];
    (* ramstyle = "M10K, no_rw_check" *) logic [7:0][7:0] dc_data_w3 [0:511];
    (* keep = 1 *) wire [8:0] rd_didx_w0 = rd_use_idx_ea ? idx_ea[11:3] : rd_alt_didx;
    (* keep = 1 *) wire [8:0] rd_didx_w1 = rd_use_idx_ea ? idx_ea[11:3] : rd_alt_didx;
    (* keep = 1 *) wire [8:0] rd_didx_w2 = rd_use_idx_ea ? idx_ea[11:3] : rd_alt_didx;
    (* keep = 1 *) wire [8:0] rd_didx_w3 = rd_use_idx_ea ? idx_ea[11:3] : rd_alt_didx;
    logic [63:0] dc_data_q0, dc_data_q1, dc_data_q2, dc_data_q3;
    wire         dc_dwe2 = (WAYS > 2) ? way_data_we[WAYS > 2 ? 2 : 0] : 1'b0;
    wire         dc_dwe3 = (WAYS > 3) ? way_data_we[WAYS > 3 ? 3 : 0] : 1'b0;
    wire         _unused_dc_q23 = &{1'b0, (WAYS <= 2 ? dc_data_q2 : 64'd0), (WAYS <= 3 ? dc_data_q3 : 64'd0)};

    always_ff @(posedge clk) begin
        if (way_data_we[0]) begin
            if (way_data_be[0]) dc_data_w0[way_data_wa][0] <= way_data_wd[7:0];
            if (way_data_be[1]) dc_data_w0[way_data_wa][1] <= way_data_wd[15:8];
            if (way_data_be[2]) dc_data_w0[way_data_wa][2] <= way_data_wd[23:16];
            if (way_data_be[3]) dc_data_w0[way_data_wa][3] <= way_data_wd[31:24];
            if (way_data_be[4]) dc_data_w0[way_data_wa][4] <= way_data_wd[39:32];
            if (way_data_be[5]) dc_data_w0[way_data_wa][5] <= way_data_wd[47:40];
            if (way_data_be[6]) dc_data_w0[way_data_wa][6] <= way_data_wd[55:48];
            if (way_data_be[7]) dc_data_w0[way_data_wa][7] <= way_data_wd[63:56];
        end
        dc_data_q0 <= dc_data_w0[rd_didx_w0];
    end

    always_ff @(posedge clk) begin
        if (way_data_we[1]) begin
            if (way_data_be[0]) dc_data_w1[way_data_wa][0] <= way_data_wd[7:0];
            if (way_data_be[1]) dc_data_w1[way_data_wa][1] <= way_data_wd[15:8];
            if (way_data_be[2]) dc_data_w1[way_data_wa][2] <= way_data_wd[23:16];
            if (way_data_be[3]) dc_data_w1[way_data_wa][3] <= way_data_wd[31:24];
            if (way_data_be[4]) dc_data_w1[way_data_wa][4] <= way_data_wd[39:32];
            if (way_data_be[5]) dc_data_w1[way_data_wa][5] <= way_data_wd[47:40];
            if (way_data_be[6]) dc_data_w1[way_data_wa][6] <= way_data_wd[55:48];
            if (way_data_be[7]) dc_data_w1[way_data_wa][7] <= way_data_wd[63:56];
        end
        dc_data_q1 <= dc_data_w1[rd_didx_w1];
    end

    always_ff @(posedge clk) begin
        if (dc_dwe2) begin
            if (way_data_be[0]) dc_data_w2[way_data_wa][0] <= way_data_wd[7:0];
            if (way_data_be[1]) dc_data_w2[way_data_wa][1] <= way_data_wd[15:8];
            if (way_data_be[2]) dc_data_w2[way_data_wa][2] <= way_data_wd[23:16];
            if (way_data_be[3]) dc_data_w2[way_data_wa][3] <= way_data_wd[31:24];
            if (way_data_be[4]) dc_data_w2[way_data_wa][4] <= way_data_wd[39:32];
            if (way_data_be[5]) dc_data_w2[way_data_wa][5] <= way_data_wd[47:40];
            if (way_data_be[6]) dc_data_w2[way_data_wa][6] <= way_data_wd[55:48];
            if (way_data_be[7]) dc_data_w2[way_data_wa][7] <= way_data_wd[63:56];
        end
        dc_data_q2 <= dc_data_w2[rd_didx_w2];
    end

    always_ff @(posedge clk) begin
        if (dc_dwe3) begin
            if (way_data_be[0]) dc_data_w3[way_data_wa][0] <= way_data_wd[7:0];
            if (way_data_be[1]) dc_data_w3[way_data_wa][1] <= way_data_wd[15:8];
            if (way_data_be[2]) dc_data_w3[way_data_wa][2] <= way_data_wd[23:16];
            if (way_data_be[3]) dc_data_w3[way_data_wa][3] <= way_data_wd[31:24];
            if (way_data_be[4]) dc_data_w3[way_data_wa][4] <= way_data_wd[39:32];
            if (way_data_be[5]) dc_data_w3[way_data_wa][5] <= way_data_wd[47:40];
            if (way_data_be[6]) dc_data_w3[way_data_wa][6] <= way_data_wd[55:48];
            if (way_data_be[7]) dc_data_w3[way_data_wa][7] <= way_data_wd[63:56];
        end
        dc_data_q3 <= dc_data_w3[rd_didx_w3];
    end

    (* ramstyle = "M10K, no_rw_check" *) logic [19:0] dc_tag_w0 [0:127];
    (* ramstyle = "M10K, no_rw_check" *) logic [19:0] dc_tag_w1 [0:127];
    (* ramstyle = "M10K, no_rw_check" *) logic [19:0] dc_tag_w2 [0:127];
    (* ramstyle = "M10K, no_rw_check" *) logic [19:0] dc_tag_w3 [0:127];
`ifdef VERILATOR
    initial begin
        for (int s = 0; s < 128; s++) begin
            dc_tag_w0[s] = 20'd0;
            dc_tag_w1[s] = 20'd0;
            dc_tag_w2[s] = 20'd0;
            dc_tag_w3[s] = 20'd0;
        end
    end
`endif
    logic [19:0] dc_tag_q0, dc_tag_q1, dc_tag_q2, dc_tag_q3;
    wire         dc_twe2 = (WAYS > 2) ? way_tag_we[WAYS > 2 ? 2 : 0] : 1'b0;
    wire         dc_twe3 = (WAYS > 3) ? way_tag_we[WAYS > 3 ? 3 : 0] : 1'b0;
    wire         _unused_dc_tq23 = &{1'b0, (WAYS <= 2 ? dc_tag_q2 : 20'd0), (WAYS <= 3 ? dc_tag_q3 : 20'd0)};

    always_ff @(posedge clk) begin
        if (way_tag_we[0]) dc_tag_w0[way_tag_wa] <= way_tag_wd;
        dc_tag_q0 <= dc_tag_w0[rd_set];
    end
    always_ff @(posedge clk) begin
        if (way_tag_we[1]) dc_tag_w1[way_tag_wa] <= way_tag_wd;
        dc_tag_q1 <= dc_tag_w1[rd_set];
    end
    always_ff @(posedge clk) begin
        if (dc_twe2) dc_tag_w2[way_tag_wa] <= way_tag_wd;
        dc_tag_q2 <= dc_tag_w2[rd_set];
    end
    always_ff @(posedge clk) begin
        if (dc_twe3) dc_tag_w3[way_tag_wa] <= way_tag_wd;
        dc_tag_q3 <= dc_tag_w3[rd_set];
    end

    assign data_rd[0] = dc_data_q0;
    assign data_rd[1] = dc_data_q1;
    assign tag_rd[0]  = dc_tag_q0;
    assign tag_rd[1]  = dc_tag_q1;

    generate
        if (WAYS > 2) begin : g_dc_rd2
            assign data_rd[2] = dc_data_q2;
            assign tag_rd[2]  = dc_tag_q2;
        end
        if (WAYS > 3) begin : g_dc_rd3
            assign data_rd[3] = dc_data_q3;
            assign tag_rd[3]  = dc_tag_q3;
        end
    endgenerate

    logic lkp_older_sb_hit;
    always_comb begin
        lkp_older_sb_hit = !lkp_last_popped_r && wt_wb_valid_r &&
                           ({wt_wb_tag_r, wt_wb_didx_r} == req_paddr_r[31:3]);
        for (int i = 0; i < SB_DEPTH; i++) begin
            if (sb_valid[i] && (SB_LOG2'(i) != sb_tail_m1) &&
                ({sb_q[i].paddr_hi, sb_q[i].paddr_lo} == req_paddr_r[31:3]))
                lkp_older_sb_hit = 1'b1;
        end
    end
    wire lkp_sb_fwd_ok = lkp_sb_only_r && !dc_clr_busy && !cmp_prior_snp && !cmp_snoop_set &&
                         sb_last_valid_r && ((sb_count != '0) || lkp_last_popped_r) &&
                         (req_be_r != 8'h00) && (sb_last_paddr_r == req_paddr_r[31:3]) &&
                         ((sb_last_be_r & req_be_r) == req_be_r) && !lkp_older_sb_hit;

    assign inflight_done = PIPELINED_VIPT ? (state == DC_DONE)
                                          : (((state == DC_LOOKUP) && !lkp_sb_only_r && !req_we_r && hit_any) ||
                                             lookup_store_push || (state == DC_DONE));
    assign done          = (vipt_load_eval && idle_vipt_hit) || vipt_store_push || inflight_done;
    assign rdata         = PIPELINED_VIPT ? rdata_latch : ((state == DC_DONE) ? rdata_latch : hit_dw);
    assign m1_fast_dw    = 64'd0;
    assign stwcx_ok      = stwcx_ok_latch;

    wire stwcx_resv_ok  = resv_valid && !flash_inv && (resv_line == req_paddr_r[31:5]) &&
                          !(snoop_inv_valid && (snoop_inv_paddr[31:5] == resv_line));
    wire rdata_lat_fill = (state == DC_FILL) && fill_rv_r && (fill_beat == req_paddr_r[4:3]);
    wire rdata_lat_ci   = (state == DC_CI_RD) && bus_rvalid;
    wire bus_load_zero  = (in_idle && !sb_bus_active && (sb_count == '0)) ||
                          (dc_wait_inv_fire && (req_dcbi_r || req_dcbz_r));
    wire bus_load_req   = ((state == DC_MISS_REQ) && req_we_r) ||
                          (!PIPELINED_VIPT && (state == DC_LOOKUP) && req_we_r &&
                           (req_stwcx_r ? stwcx_resv_ok : (!lookup_store_push && sb_empty)));
    wire        sb_idle_load          = !sb_bus_active && (sb_count != '0);
    wire        pre_bus_wdata_idle_en = sb_idle_load || bus_load_zero || bus_load_req;
    wire [63:0] pre_bus_wdata_idle    = sb_idle_load ? sb_pay_wdata : (bus_load_zero ? 64'd0 : req_wdata_r);
    wire        _unused_sb_next_wt    = &{1'b0, sb_next_e.wt_hit, sb_next_e.wt_way};

    wire rdata_lat_sb = (state == DC_LOOKUP) && lkp_sb_only_r;
    (* keep = 1 *) wire [63:0] rdata_fill_sb = rdata_lat_sb ? sb_last_wdata_r : fill_rd_r;
    (* keep = 1 *) wire [63:0] rdata_non_lkp = (rdata_lat_fill || rdata_lat_sb) ? rdata_fill_sb
                                             : (rdata_lat_ci ? bus_rdata : rdata_latch);
    wire [63:0] next_rdata_latch_w;
    genvar grlq;
    generate
        if (WAYS == 2) begin : g_rd_lat2
            assign next_rdata_latch_w = dc_is_lkp_st ? hit_dw : rdata_non_lkp;
        end else begin : g_rd_lat4
            for (grlq = 0; grlq < 4; grlq++) begin : g_rlq4
                (* keep = 1 *) wire [15:0] rl01_w = !dc_is_lkp_st
                    ? rdata_non_lkp[grlq*16 +: 16]
                    : (raw_dc_way_hit_q[grlq][1] ? data_rd[1][grlq*16 +: 16] : data_rd[0][grlq*16 +: 16]);
                (* keep = 1 *) wire [15:0] rlb_w  = raw_dc_way_hit_lat_q[grlq][3] ? data_rd[3][grlq*16 +: 16] :
                                                   (raw_dc_way_hit_lat_q[grlq][2] ? data_rd[2][grlq*16 +: 16] : rl01_w);
                assign next_rdata_latch_w[grlq*16 +: 16] = rlb_w;
            end
        end
    endgenerate

    logic [SB_DEPTH-1:0] sb_base_wth;
    logic [SB_DEPTH-1:0] sb_lkp_we_slot;
    wire  [SB_DEPTH-1:0] next_sb_wth_w;
    always_comb begin
        for (int i = 0; i < SB_DEPTH; i++) begin
            logic wth_c;
            wth_c = sb_q[i].wt_hit;
            if (snoop_inv_valid && sb_valid[i] && (sb_q[i].paddr_lo[11:5] == snoop_inv_paddr[11:5]))
                wth_c = 1'b0;
            if (flash_inv)
                wth_c = 1'b0;
            if ((state == DC_FILL) && sb_valid[i] && (sb_q[i].paddr_lo[11:5] == req_paddr_r[11:5]) && (sb_q[i].wt_way == fill_way))
                wth_c = 1'b0;
            if (vipt_store_push && !sb_do_coalesce && (sb_tail == SB_LOG2'(i)))
                wth_c = idle_vipt_hit;
            sb_base_wth[i]    = !rst && wth_c;
            sb_lkp_we_slot[i] = !rst && lookup_store_push && !sb_do_coalesce && (sb_tail == SB_LOG2'(i));
        end
    end
    genvar gsbi;
    generate
        for (gsbi = 0; gsbi < SB_DEPTH; gsbi++) begin : g_sb_wth_mux
            (* keep = 1 *) wire wth_b = sb_lkp_we_slot[gsbi] ? (sb_lkp_h01 | sb_lkp_h23) : sb_base_wth[gsbi];
            assign next_sb_wth_w[gsbi] = wth_b;
        end
    endgenerate

    // Reset-free datapath registers (zero SCLR, single-wire enables)
    (* keep = 1 *) wire next_m2_way0_w = m1_latch_m2
        ? ((WAYS > 3 ? m1_way_hit[WAYS > 3 ? 3 : 0] : 1'b0) | m1_way_hit[1])
        : m2_way_r[0];
    (* keep = 1 *) wire next_m2_way1_w = m1_latch_m2
        ? ((WAYS > 3 ? m1_way_hit[WAYS > 3 ? 3 : 0] : 1'b0) | (WAYS > 2 ? m1_way_hit[WAYS > 2 ? 2 : 0] : 1'b0))
        : m2_way_r[1];
    wire [1:0] next_m2_way_q_w [4];
    genvar gmwq;
    generate
        for (gmwq = 0; gmwq < 4; gmwq++) begin : g_m2_way_q_next
            (* keep = 1 *) wire nw0_q = m1_latch_m2
                ? ((WAYS > 3 ? m1_way_hit[WAYS > 3 ? 3 : 0] : 1'b0) | m1_way_hit[1])
                : m2_way_q_r[gmwq][0];
            (* keep = 1 *) wire nw1_q = m1_latch_m2
                ? ((WAYS > 3 ? m1_way_hit[WAYS > 3 ? 3 : 0] : 1'b0) | (WAYS > 2 ? m1_way_hit[WAYS > 2 ? 2 : 0] : 1'b0))
                : m2_way_q_r[gmwq][1];
            assign next_m2_way_q_w[gmwq] = {nw1_q, nw0_q};
        end
    endgenerate

    always_ff @(posedge clk) begin
        dc_prev_snp_set_r <= snoop_inv_paddr[11:5];

        if (in_idle) begin
            req_paddr_r <= paddr[31:3];
            req_be_r    <= be;
            req_wdata_r <= wdata;
        end

        if (bus_rvalid)
            fill_rd_r <= bus_rdata;

        if (PIPELINED_VIPT) begin
            m2_way_r <= {next_m2_way1_w, next_m2_way0_w};
            for (int q = 0; q < 4; q++)
                m2_way_q_r[q] <= next_m2_way_q_w[q];
        end
        if (PIPELINED_VIPT && m1_latch_m2) begin
            for (int w = 0; w < WAYS; w++)
                m2_way_dw_r[w] <= data_rd[w];
            m2_repl_rr_r <= repl_rr_q;
        end

        if (dc_prime_we)
            vipt_didx_r <= (in_idle && !req && dc_need_lookup_rd) ? paddr[11:3] : idx_ea[11:3];

        rdata_latch <= next_rdata_latch_w;
        for (int i = 0; i < SB_DEPTH; i++)
            sb_q[i].wt_hit <= next_sb_wth_w[i];

        if (sb_push) begin
            sb_byp_d        <= sb_wr_pay;
            sb_last_paddr_r <= sb_store_paddr;
            sb_last_be_r    <= sb_wr_pay[71:64];
            sb_last_wdata_r <= sb_wr_pay[63:0];
        end

        if (!wt_wb_valid_r || (state != DC_FILL)) begin
            wt_wb_way_r   <= (state == DC_WT_BUS) ? wt_way_r           : sb_head_e.wt_way;
            wt_wb_tag_r   <= (state == DC_WT_BUS) ? req_paddr_r[31:12] : sb_head_e.paddr_hi;
            wt_wb_didx_r  <= (state == DC_WT_BUS) ? req_paddr_r[11:3]  : sb_head_e.paddr_lo;
            wt_wb_be_r    <= (state == DC_WT_BUS) ? req_be_r           : bus_be;
            wt_wb_wdata_r <= (state == DC_WT_BUS) ? req_wdata_r        : bus_wdata;
        end

        if (sb_pop && (sb_count > (SB_LOG2+1)'(1)))
            bus_wdata <= sb_pay_wdata;
        else if (!sb_pop && pre_bus_wdata_idle_en)
            bus_wdata <= pre_bus_wdata_idle;

        if (sb_pop) begin
            bus_paddr  <= {sb_next_e.paddr_hi, sb_next_e.paddr_lo, 3'b000};
            bus_burst4 <= 1'b0;
            bus_be     <= sb_pay_be;
        end else if (sb_idle_load) begin
            bus_paddr  <= {sb_head_e.paddr_hi, sb_head_e.paddr_lo, 3'b000};
            bus_burst4 <= 1'b0;
            bus_be     <= sb_pay_be;
        end else begin
            unique case (state)
                DC_IDLE: begin
                    if (!sb_bus_active) begin
                        if (!PIPELINED_VIPT && vipt_load_eval && !idle_vipt_hit && sb_empty && !cache_lock) begin
                            bus_paddr  <= {paddr[31:5], 5'b00000};
                            bus_burst4 <= 1'b1;
                            bus_be     <= 8'hFF;
                        end else begin
                            bus_paddr  <= (dcbi_op || dcbz_op) ? {paddr[31:5], 5'b00000} : {paddr[31:3], 3'b000};
                            bus_burst4 <= 1'b0;
                            bus_be     <= dcbi_op ? 8'h00 : (dcbz_op ? 8'hFF : be);
                        end
                    end
                end
                DC_WAIT_SB: begin
                    if (!dc_clr_busy && !flash_inv && sb_empty && !(snoop_inv_valid && dc_lat_inv_op)) begin
                        if (req_dcbi_r) begin
                            bus_paddr  <= {req_paddr_r[31:5], 5'b00000};
                            bus_burst4 <= 1'b0;
                            bus_be     <= 8'h00;
                        end else if (req_dcbz_r) begin
                            bus_paddr  <= {req_paddr_r[31:5], 5'b00000};
                            bus_burst4 <= 1'b0;
                            bus_be     <= 8'hFF;
                        end else if (!req_we_r && (!cache_en || req_ci_r || req_lwarx_r)) begin
                            bus_paddr  <= {req_paddr_r[31:3], 3'b000};
                            bus_burst4 <= 1'b0;
                            bus_be     <= req_be_r;
                        end
                    end
                end
                DC_LOOKUP: begin
                    if (!PIPELINED_VIPT && !lkp_sb_only_r) begin
                        if (req_we_r) begin
                            if (req_stwcx_r ? stwcx_resv_ok : (!lookup_store_push && sb_empty)) begin
                                bus_paddr  <= {req_paddr_r[31:3], 3'b000};
                                bus_burst4 <= 1'b0;
                                bus_be     <= req_be_r;
                            end
                        end else if (!hit_any && sb_empty) begin
                            if (cache_lock) begin
                                bus_paddr  <= {req_paddr_r[31:3], 3'b000};
                                bus_burst4 <= 1'b0;
                                bus_be     <= req_be_r;
                            end else begin
                                bus_paddr  <= {req_paddr_r[31:5], 5'b00000};
                                bus_burst4 <= 1'b1;
                                bus_be     <= 8'hFF;
                            end
                        end
                    end
                end
                DC_MISS_REQ: begin
                    if (req_we_r || cache_lock) begin
                        bus_paddr  <= {req_paddr_r[31:3], 3'b000};
                        bus_burst4 <= 1'b0;
                        bus_be     <= req_be_r;
                    end else begin
                        bus_paddr  <= {req_paddr_r[31:5], 5'b00000};
                        bus_burst4 <= 1'b1;
                        bus_be     <= 8'hFF;
                    end
                end
                DC_DCBZ_BUS: begin
                    if (bus_ack && !bus_dcbz && (fill_beat != 2'd3))
                        bus_paddr <= {req_paddr_r[31:5], fill_beat + 2'd1, 3'b000};
                end
                default: ;
            endcase
        end
    end

    always_ff @(posedge clk) begin
        m2_hit_r <= next_m2_hit_w;
        if (rst) begin
            state           <= DC_IDLE;
            bus_req         <= 1'b0;
            bus_we          <= 1'b0;
            bus_dcbz        <= 1'b0;
            req_we_r        <= 1'b0;
            req_ci_r        <= 1'b0;
            req_lwarx_r     <= 1'b0;
            req_stwcx_r     <= 1'b0;
            req_dcbi_r      <= 1'b0;
            req_dcbz_r      <= 1'b0;
            fill_beat       <= 2'd0;
            fill_way        <= 2'd0;
            fill_snooped    <= 1'b0;
            fill_rv_r       <= 1'b0;
            wt_hit_r        <= 1'b0;
            wt_way_r        <= 2'd0;
            stwcx_ok_latch  <= 1'b0;
            resv_valid      <= 1'b0;
            resv_line       <= 27'd0;
            fill_orig_valid <= '0;
            dc_clr_busy     <= 1'b1;
            dc_clr_idx      <= 7'd0;
            idle_snoop_hit  <= 1'b0;
            vipt_primed_r   <= 1'b0;
            dc_prev_snp_v_r <= 1'b0;
            dc_held_snp_r   <= 1'b0;
            m2_primed_ok_r  <= 1'b0;
            m2_orig_valid_r <= '0;
            sb_valid        <= '0;
            sb_head         <= '0;
            sb_tail         <= '0;
            sb_count        <= '0;
            sb_bus_active   <= 1'b0;
            sb_byp_v        <= 1'b0;
            sb_full_r         <= 1'b0;
            sb_empty_r        <= 1'b1;
            sb_last_valid_r   <= 1'b0;
            lkp_sb_only_r     <= 1'b0;
            lkp_last_popped_r <= 1'b0;
            wt_wb_valid_r     <= 1'b0;
            wt_rdw_valid_r  <= 1'b0;
        end else begin
            logic [SB_LOG2:0] next_sb_count;
            logic             next_sb_bus_active;
            logic             next_wt_wb_valid;

            dc_prev_snp_v_r <= !flash_inv && snoop_inv_valid;
            if (flash_inv || dc_prime_we)
                dc_held_snp_r <= 1'b0;
            else if (vipt_primed_r && dc_prev_snp_hit)
                dc_held_snp_r <= 1'b1;

            // Snoop invalidation & Store Buffer wt_hit coherency tracking
            if (snoop_inv_valid) begin
                if (resv_valid && (resv_line == snoop_inv_paddr[31:5]))
                    resv_valid <= 1'b0;
                if (dc_snp_eq_req) begin
                    fill_snooped    <= 1'b1;
                    fill_orig_valid <= '0;
                end
            end

            if (flash_inv) begin
                sb_last_valid_r <= 1'b0;
            end else if (sb_push) begin
                sb_last_valid_r <= !(snoop_inv_valid && (snoop_inv_paddr[11:5] == sb_store_paddr[11:5]));
            end else if ((snoop_inv_valid && (snoop_inv_paddr[11:5] == sb_last_paddr_r[11:5])) ||
                         (in_idle && req && (dc_idle_inv_op || (we && (!cache_en || ci || is_stwcx))))) begin
                sb_last_valid_r <= 1'b0;
            end

            if (flash_inv) begin
                dc_clr_busy     <= 1'b1;
                dc_clr_idx      <= 7'd0;
                fill_snooped    <= 1'b1;
                vipt_primed_r   <= 1'b0;
                m2_primed_ok_r  <= 1'b0;
                resv_valid      <= 1'b0;
            end else if (dc_clr_busy && !snoop_inv_valid) begin
                if (dc_clr_idx == 7'd127)
                    dc_clr_busy <= 1'b0;
                else
                    dc_clr_idx <= dc_clr_idx + 7'd1;
            end

            wt_rdw_valid_r <= wt_wb_fire;
            if (wt_wb_fire)
                wt_rdw_didx_r <= wt_wb_didx_r;

            if (PIPELINED_VIPT) begin
                if (flash_inv || !in_idle || m1_clear_m2) begin
                    m2_primed_ok_r <= 1'b0;
                end else if (m1_latch_m2) begin
                    m2_primed_ok_r  <= m1_eval_en && vipt_primed_ok && (m1_paddr[11:3] == vipt_didx_r) &&
                                       !dc_clr_busy && !(wt_wb_fire && (wt_wb_didx_r == m1_paddr[11:3]));
                    m2_orig_valid_r <= m1_eff_valid;
                end else begin
                    if (req && !(vipt_load_eval && idle_vipt_hit) && !vipt_store_push)
                        m2_primed_ok_r <= 1'b0;
                    else if (wt_wb_fire && (wt_wb_didx_r == paddr[11:3]))
                        m2_primed_ok_r <= 1'b0;
                    if (dc_snp_m2_active) begin
                        m2_orig_valid_r <= '0;
                    end
                end
            end

            // Registered 1-cycle write-through cache data update
            next_wt_wb_valid = wt_wb_valid_r;
            if (wt_wb_snoop_now || (state == DC_FILL && (req_paddr_r[11:5] == wt_wb_didx_r[8:2]) && (fill_way == wt_wb_way_r))) begin
                next_wt_wb_valid = 1'b0;
            end else if (state != DC_FILL) begin
                next_wt_wb_valid = 1'b0;
            end
            if (sb_wt_latch || stwcx_wt_latch)
                next_wt_wb_valid = 1'b1;
            wt_wb_valid_r <= next_wt_wb_valid;

            // Store Buffer FIFO enqueue / coalesce / dequeue & background 60x bus drain engine
            next_sb_bus_active = sb_bus_active;
            if (sb_pop) begin
                sb_valid[sb_head] <= 1'b0;
                sb_head           <= sb_next_head;
                if (sb_count > (SB_LOG2+1)'(1)) begin
                    next_sb_bus_active = 1'b1;
                    bus_req           <= 1'b1;
                    bus_we            <= 1'b1;
                    bus_dcbz          <= 1'b0;
                end else begin
                    next_sb_bus_active = 1'b0;
                    bus_req           <= 1'b0;
                    bus_we            <= 1'b0;
                    bus_dcbz          <= 1'b0;
                end
            end else if (!sb_bus_active && (sb_count != '0)) begin
                next_sb_bus_active = 1'b1;
                bus_req           <= 1'b1;
                bus_we            <= 1'b1;
                bus_dcbz          <= 1'b0;
            end
            sb_bus_active <= next_sb_bus_active;
            sb_byp_v      <= sb_push && (sb_wr_idx == next_sb_raddr);

            if (sb_alloc) begin
                sb_q[sb_tail].paddr_hi <= sb_store_paddr[31:12];
                sb_q[sb_tail].paddr_lo <= sb_store_paddr[11:3];
                sb_q[sb_tail].wt_way   <= in_idle ? idle_vipt_way : hit_way_idx;
                sb_valid[sb_tail]      <= 1'b1;
                sb_tail                <= sb_tail + SB_LOG2'(1);
            end

            unique case ({sb_alloc, sb_pop})
                2'b10:   next_sb_count = sb_count + (SB_LOG2+1)'(1);
                2'b01:   next_sb_count = sb_count - (SB_LOG2+1)'(1);
                default: next_sb_count = sb_count;
            endcase
            sb_count   <= next_sb_count;
            sb_full_r  <= (next_sb_count == (SB_LOG2+1)'(SB_DEPTH));
            sb_empty_r <= !sb_push && (next_sb_count == '0) &&
                          !next_sb_bus_active && !next_wt_wb_valid;

            if ((state != DC_FILL) && (state != DC_DCBZ_BUS))
                fill_beat <= 2'd0;

            unique case (state)
                DC_IDLE: begin
                    lkp_sb_only_r     <= 1'b0;
                    lkp_last_popped_r <= 1'b0;
                    req_we_r        <= we;
                    req_ci_r        <= ci;
                    req_lwarx_r     <= is_lwarx;
                    req_stwcx_r     <= is_stwcx;
                    req_dcbi_r      <= dcbi_op;
                    req_dcbz_r      <= dcbz_op;
                    fill_way        <= idle_repl_rr;
                    fill_orig_valid <= idle_orig_v;
                    fill_snooped    <= 1'b0;
                    wt_hit_r        <= 1'b0;
                    idle_snoop_hit  <= flash_inv || (snoop_inv_valid && dc_snp_eq_paddr);

                    if (req) begin
                        if (fast_vipt_done) begin
                            // 1-cycle VIPT load hit or Store Buffer post: stay in DC_IDLE and prime next index
                            if (idx_en)
                                vipt_primed_r <= 1'b1;
                        end else begin
                            vipt_primed_r   <= 1'b0;

                            if (dc_clr_busy || flash_inv) begin
                                state <= DC_WAIT_SB;
                            end else if (dcbi_op) begin
                                if (!snoop_inv_valid && sb_empty) begin
                                    bus_req <= 1'b1;
                                    bus_we  <= 1'b1;
                                    state   <= DC_WT_BUS;
                                end else begin
                                    state <= DC_WAIT_SB;
                                end
                            end else if (dcbz_op) begin
                                if (!snoop_inv_valid && sb_empty) begin
                                    bus_req  <= 1'b1;
                                    bus_we   <= 1'b1;
                                    bus_dcbz <= FAST_DCBZ && (paddr[31:30] == 2'b00);
                                    state    <= DC_DCBZ_BUS;
                                end else begin
                                    state <= DC_WAIT_SB;
                                end
                            end else if (!we && (!cache_en || ci || is_lwarx)) begin
                                if (!(snoop_inv_valid && is_lwarx) && sb_empty) begin
                                    bus_req <= 1'b1;
                                    bus_we  <= 1'b0;
                                    state   <= DC_CI_RD;
                                end else begin
                                    state <= DC_WAIT_SB;
                                end
                            end else if (we && (!cache_en || ci || is_stwcx)) begin
                                if (sb_empty)
                                    state <= (PIPELINED_VIPT && !is_stwcx) ? DC_MISS_REQ : DC_LOOKUP;
                                else
                                    state <= DC_WAIT_SB;
                            end else if (we) begin
                                // Postable cacheable store (either unprimed classic or sb_full)
                                if (!sb_full && !sb_rdw_paddr)
                                    state <= DC_LOOKUP;
                                else
                                    state <= DC_WAIT_SB;
                            end else if (vipt_load_eval_noreq) begin
                                // VIPT load miss (!hit_any, !sb_hit_dw_cur): skip DC_LOOKUP if bus is free
                                if (sb_empty) begin
                                    if (PIPELINED_VIPT) begin
                                        state <= DC_MISS_REQ;
                                    end else if (cache_lock) begin
                                        bus_req <= 1'b1;
                                        bus_we  <= 1'b0;
                                        state   <= DC_CI_RD;
                                    end else begin
                                        bus_req <= 1'b1;
                                        bus_we  <= 1'b0;
                                        state   <= DC_FILL;
                                    end
                                end else begin
                                    state <= DC_WAIT_SB;
                                end
                            end else begin
                                // Unprimed cacheable load or Store Buffer doubleword hazard
                                if (unprimed_rd_sb_ok && !sb_rdw_paddr) begin
                                    state <= DC_LOOKUP;
                                end else if (eff_sb_hit_dw && sb_last_valid_r &&
                                             ((sb_count != '0) || (PIPELINED_VIPT && wt_wb_valid_r))) begin
                                    lkp_sb_only_r     <= 1'b1;
                                    lkp_last_popped_r <= (PIPELINED_VIPT && (sb_count == '0) && wt_wb_valid_r) ||
                                                         ((sb_count == (SB_LOG2+1)'(1)) && sb_pop);
                                    state             <= DC_LOOKUP;
                                end else begin
                                    state <= DC_WAIT_SB;
                                end
                            end
                        end
                    end else if (dc_clr_busy || flash_inv) begin
                        vipt_primed_r <= 1'b0;
                    end else if (dc_need_lookup_rd || idx_en) begin
                        vipt_primed_r <= 1'b1;
                    end
                end

                DC_WAIT_SB: begin
                    if (!dc_clr_busy && !flash_inv) begin
                        if (req_we_r && cache_en && !req_ci_r && !req_stwcx_r && !req_dcbz_r && !req_dcbi_r) begin
                            // Postable cacheable store waiting only for Store Buffer slot
                            if (!sb_full && !sb_rdw_req) begin
                                fill_snooped   <= 1'b0;
                                wt_hit_r       <= 1'b0;
                                idle_snoop_hit <= snoop_inv_valid && dc_snp_eq_req;
                                state          <= DC_LOOKUP;
                            end
                        end else if (sb_empty && !(snoop_inv_valid && dc_lat_inv_op)) begin
                            fill_snooped   <= 1'b0;
                            wt_hit_r       <= 1'b0;
                            idle_snoop_hit <= snoop_inv_valid && dc_snp_eq_req;
                            if (req_dcbi_r) begin
                                bus_req <= 1'b1;
                                bus_we  <= 1'b1;
                                state   <= DC_WT_BUS;
                            end else if (req_dcbz_r) begin
                                bus_req  <= 1'b1;
                                bus_we   <= 1'b1;
                                bus_dcbz <= FAST_DCBZ && (req_paddr_r[31:30] == 2'b00);
                                state    <= DC_DCBZ_BUS;
                            end else if (!req_we_r && (!cache_en || req_ci_r || req_lwarx_r)) begin
                                bus_req <= 1'b1;
                                bus_we  <= 1'b0;
                                state   <= DC_CI_RD;
                            end else if (PIPELINED_VIPT && req_we_r && !req_stwcx_r && (!cache_en || req_ci_r)) begin
                                state   <= DC_MISS_REQ;
                            end else begin
                                state <= DC_LOOKUP;
                            end
                        end
                    end
                end

                DC_LOOKUP: begin
                    if (lkp_sb_only_r) begin
                        lkp_sb_only_r <= 1'b0;
                        state         <= lkp_sb_fwd_ok ? DC_DONE : DC_WAIT_SB;
                    end else begin
                        fill_way        <= repl_rr_q;
                        fill_orig_valid <= dc_eff_valid;
                        if (req_we_r) begin
                            wt_hit_r <= hit_any;
                            wt_way_r <= hit_way_idx;
                            if (req_stwcx_r) begin
                                resv_valid <= 1'b0;
                                if (stwcx_resv_ok) begin
                                    stwcx_ok_latch <= 1'b1;
                                    if (PIPELINED_VIPT) begin
                                        state <= DC_MISS_REQ;
                                    end else begin
                                        bus_req <= 1'b1;
                                        bus_we  <= 1'b1;
                                        state   <= DC_WT_BUS;
                                    end
                                end else begin
                                    stwcx_ok_latch <= 1'b0;
                                    state          <= DC_DONE;
                                end
                            end else if (lookup_store_push) begin
                                // Posted into Store Buffer
                                if (PIPELINED_VIPT) begin
                                    state <= DC_DONE;
                                end else begin
                                    state <= DC_IDLE;
                                    if (idx_en && !dc_clr_busy && !flash_inv)
                                        vipt_primed_r <= 1'b1;
                                end
                            end else if (sb_empty) begin
                                // Uncached store (!cache_en || req_ci_r)
                                if (PIPELINED_VIPT) begin
                                    state <= DC_MISS_REQ;
                                end else begin
                                    bus_req <= 1'b1;
                                    bus_we  <= 1'b1;
                                    state   <= DC_WT_BUS;
                                end
                            end else begin
                                state <= DC_WAIT_SB;
                            end
                        end else begin
                            // Cacheable load
                            if (hit_any) begin
                                if (PIPELINED_VIPT) begin
                                    state <= DC_DONE;
                                end else begin
                                    state <= DC_IDLE;
                                    if (idx_en && !dc_clr_busy && !flash_inv)
                                        vipt_primed_r <= 1'b1;
                                end
                            end else if (!sb_empty) begin
                                state <= DC_WAIT_SB;
                            end else if (PIPELINED_VIPT) begin
                                state <= DC_MISS_REQ;
                            end else if (cache_lock) begin
                                bus_req <= 1'b1;
                                bus_we  <= 1'b0;
                                state   <= DC_CI_RD;
                            end else begin
                                bus_req <= 1'b1;
                                bus_we  <= 1'b0;
                                state   <= DC_FILL;
                            end
                        end
                    end
                end

                DC_MISS_REQ: begin
                    if (req_stwcx_r &&
                        (flash_inv || (snoop_inv_valid && (snoop_inv_paddr[31:5] == req_paddr_r[31:5])))) begin
                        // Peer CPU or DMA won the 60x bus on reservation granule during DC_LOOKUP -> abort stwcx.
                        bus_req        <= 1'b0;
                        bus_we         <= 1'b0;
                        stwcx_ok_latch <= 1'b0;
                        state          <= DC_DONE;
                    end else begin
                        bus_req <= 1'b1;
                        if (req_we_r) begin
                            bus_we <= 1'b1;
                            state  <= DC_WT_BUS;
                        end else if (cache_lock) begin
                            bus_we <= 1'b0;
                            state  <= DC_CI_RD;
                        end else begin
                            bus_we <= 1'b0;
                            state  <= DC_FILL;
                        end
                    end
                end

                DC_FILL: begin
                    if (bus_rvalid)
                        bus_req <= 1'b0;
                    fill_rv_r <= bus_rvalid;
                    if (fill_rv_r) begin
                        if (fill_beat == 2'd3) begin
                            fill_rv_r <= 1'b0;
                            if (!fill_snooped && !dc_snoop_hit_set && (snoop_inv_valid || dc_clr_busy))
                                state <= DC_WAIT_VWR;
                            else
                                state <= DC_DONE;
                        end
                        fill_beat <= fill_beat + 2'd1;
                    end
                end

                DC_WAIT_VWR: begin
                    if (fill_snooped || dc_snoop_hit_set || (!snoop_inv_valid && !dc_clr_busy))
                        state <= DC_DONE;
                end

                DC_CI_RD: begin
                    if (bus_rvalid) begin
                        bus_req <= 1'b0;
                        if (req_lwarx_r) begin
                            if (!flash_inv && !(snoop_inv_valid && (snoop_inv_paddr[31:5] == req_paddr_r[31:5]))) begin
                                resv_valid <= 1'b1;
                                resv_line  <= req_paddr_r[31:5];
                            end else begin
                                resv_valid <= 1'b0;
                            end
                        end
                        state <= DC_DONE;
                    end else if (req_lwarx_r) begin
                        resv_valid <= 1'b0;
                    end
                end

                DC_WT_BUS: begin
                    if (req_stwcx_r && !bus_ack &&
                        (flash_inv || (snoop_inv_valid && (snoop_inv_paddr[31:5] == req_paddr_r[31:5])))) begin
                        // Peer CPU or DMA won the 60x bus on reservation granule first -> abort stwcx.
                        bus_req        <= 1'b0;
                        bus_we         <= 1'b0;
                        stwcx_ok_latch <= 1'b0;
                        state          <= DC_DONE;
                    end else if (bus_ack) begin
                        bus_req <= 1'b0;
                        bus_we  <= 1'b0;
                        state   <= DC_DONE;
                    end
                end

                DC_DCBZ_BUS: begin
                    if (bus_ack) begin
                        if (bus_dcbz || (fill_beat == 2'd3)) begin
                            bus_req  <= 1'b0;
                            bus_we   <= 1'b0;
                            bus_dcbz <= 1'b0;
                            state    <= DC_DONE;
                        end else begin
                            fill_beat <= fill_beat + 2'd1;
                        end
                    end
                end

                DC_DONE: begin
                    state <= DC_IDLE;
                    if (idx_en && !dc_clr_busy && !flash_inv)
                        vipt_primed_r <= 1'b1;
                end

                default: state <= DC_IDLE;
            endcase
        end
    end

endmodule

`undef PPC603E_TAG20_CMP
