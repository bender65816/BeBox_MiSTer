// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  ppc603e_alu.sv -- PowerPC 603/603e 32-bit Integer ALU, Rotator, Mul & Div
//
//  References:
//    - PowerPC Microprocessor Family: The Programming Environments for 32-Bit
//      Microprocessors (Motorola MPEFPC32B/AD, Ch. 2 & Ch. 4 Integer Instructions)
//    - MPC603e & EC603e RISC Microprocessor User's Manual (Motorola MPC603EUM/AD)
//============================================================================

module ppc603e_alu
    import ppc603e_pkg::*;
(
    input  logic        clk,
    input  logic        rst,

    // Decoded instruction & operands
    input  logic        start,         // Pulse high on first cycle of integer op
    input  logic  [2:0] rot_op_in,     // Pre-decoded rotator/shift op
    input  logic  [4:0] rot_imm_sh_in,
    input  logic        rot_use_rb_in,
    input  logic        rot_neg_rb_in,
    input  logic  [3:0] alu_lut4_in,
    input  logic  [1:0] alu_log_bmode_in,
    input  logic  [2:0] alu_nrot_sel_in,
    input  logic  [1:0] alu_ca_mode_in,
    input  logic        alu_add_a_inv_in,
    input  logic        alu_add_a_zero_in,
    input  logic        alu_add_use_rb_in,
    input  logic  [1:0] alu_add_bmode_in,
    input  logic  [1:0] alu_add_cin_mode_in,
    input  logic        alu_is_srawi_in,
    input  logic [31:0] rot_mask_in,
    input  logic [31:0] insn,
    input  logic [31:0] ra_val,        // Actual GPR[rA]
    input  logic [31:0] rb_val,        // Actual GPR[rB]
    input  logic  [5:0] rb_sh_in,      // Replicated low-fanout GPR[rB][5:0] for barrel rotator
    input  logic  [5:0] rb_mask_sh_in, // Replicated low-fanout GPR[rB][5:0] for shift mask & sraw CA
    input  logic [31:0] rs_val,        // Actual GPR[rS] (insn[25:21])
    input  logic [31:0] cr_in,
    input  logic [31:0] arch_cr_in,
    input  logic [31:0] xer_in,

    // Combinational / multi-cycle outputs
    output logic        valid,         // 1 when result is ready (1-cyc ALU, 4-cyc mul, 20-cyc div)
    output logic        mul_div_done,  // Pure registered completion pulse for 4-cyc mul / 20-cyc div
    output logic        busy,
    output logic        is_alu_op,     // 1 if insn is handled by this ALU
    output logic        trap_taken,    // tw / twi condition matched -> Program 0x0700
    output logic        trap_lt_s,
    output logic        trap_lt_u,
    output logic        trap_eq_hi,
    output logic        trap_eq_lo,
    output logic        gpr_we,
    output logic  [4:0] gpr_wa,
    output logic [31:0] gpr_wdata,
    output logic        cr_we,
    output logic [31:0] cr_out,
    output logic        rc_1cyc,
    output logic        next_so_1cyc,
    output logic        cmp_1cyc,
    output logic  [3:0] cmp_cr4,
    output logic        xer_we,
    output logic [31:0] xer_out,
    output logic [31:0] gpr_wdata_1cyc,
    output logic [31:0] rot_wdata_1cyc,
    output logic [31:0] rot_raw_1cyc,
    output logic [31:0] rot_mask_1cyc,
    output logic [31:0] rot_fill_1cyc,
    output logic [31:0] non_rot_wdata_1cyc,
    output logic [31:0] add_wdata_1cyc,
    output logic [31:0] misc_wdata_1cyc,
    output logic [31:0] cr_explicit_out,
    output logic        xer_we_1cyc,
    output logic [31:0] xer_out_1cyc,
    output logic        add_ca_1cyc,
    output logic        sraw_rb_ca_1cyc,
    output logic        srawi_ca_1cyc,
    output logic        mc_gpr_we,
    output logic  [4:0] mc_gpr_wa,
    output logic [31:0] mc_gpr_wdata,
    output logic        mc_cr_we,
    output logic [31:0] mc_cr_out,
    output logic        mc_xer_we,
    output logic [31:0] mc_xer_out
);

    wire [5:0] opcd  = insn[31:26];
    wire [4:0] rd    = insn[25:21];
    wire [4:0] ra    = insn[20:16];
    wire [4:0] rb    = insn[15:11];
    wire [4:0] sh    = insn[15:11];
    wire [4:0] mb    = insn[10:6];
    wire [4:0] me    = insn[5:1];
    wire       oe    = insn[10];
    wire [9:0] xo10  = insn[10:1];
    wire [8:0] xo9   = insn[9:1];
    wire       rc    = insn[0];

    wire [31:0] simm = {{16{insn[15]}}, insn[15:0]};
    wire [31:0] uimm = {16'h0000, insn[15:0]};

    wire xer_so_in = xer_in[XER_SO_BIT];
    wire xer_ca_in = xer_in[XER_CA_BIT];

    // -----------------------------------------------------------------------
    // 4-Cycle Registered DSP Multiplier & 20-Cycle Radix-4 Divider
    // -----------------------------------------------------------------------
    wire is_op31   = (opcd == 6'd31);
    wire is_mulli  = (opcd == 6'd7);
    wire is_mulhwu = is_op31 && (xo9 == 9'd11)  && !oe;
    wire is_mulhw  = is_op31 && (xo9 == 9'd75)  && !oe;
    wire is_mullw  = is_op31 && (xo9 == 9'd235);
    wire is_mul    = is_mulli || is_mulhwu || is_mulhw || is_mullw;

    wire is_divwu  = is_op31 && (xo9 == 9'd459);
    wire is_divw   = is_op31 && (xo9 == 9'd491);
    wire is_div    = is_divwu || is_divw;
    wire is_cntlzw = is_op31 && (xo10 == 10'd26);

    logic        clz_done_r, clz_rc_r, clz_msb_r;
    logic  [2:0] clz_hi3_r;
    logic  [3:0] clz_nib_r;
    logic  [4:0] clz_ra_r;

    // Balanced 2-stage Binary CLZ Tree: 4-LUT parallel 32->4 pre-select on launch cycle, 1-LUT 4->1 encode in Cycle 2
    wire   [7:0] clz_nz;
    genvar gclz;
    generate
        for (gclz = 0; gclz < 8; gclz++) begin : g_clz_nz
            (* keep = 1 *) wire nz_b = |rs_val[4*gclz +: 4];
            assign clz_nz[gclz] = nz_b;
        end
    endgenerate
    (* keep = 1 *) wire       clz_z16_in = ~(|clz_nz[7:4]);
    (* keep = 1 *) wire       clz_z8_in  = (clz_nz[7] | clz_nz[6]) ? 1'b0 :
                                           ((clz_nz[5] | clz_nz[4]) ? 1'b1 : ~(clz_nz[3] | clz_nz[2]));
    (* keep = 1 *) wire       clz_z8_hi  = ~(clz_nz[7] | clz_nz[6]);
    (* keep = 1 *) wire       clz_z8_lo  = ~(clz_nz[3] | clz_nz[2]);
    (* keep = 1 *) wire       clz_z4_hi  = clz_nz[7] ? 1'b0 : (clz_nz[6] ? 1'b1 : ~clz_nz[5]);
    (* keep = 1 *) wire       clz_z4_lo  = clz_nz[3] ? 1'b0 : (clz_nz[2] ? 1'b1 : ~clz_nz[1]);
    (* keep = 1 *) wire [3:0] clz_nib_hi = clz_z8_hi ? (clz_z4_hi ? rs_val[19:16] : rs_val[23:20])
                                                     : (clz_z4_hi ? rs_val[27:24] : rs_val[31:28]);
    (* keep = 1 *) wire [3:0] clz_nib_lo = clz_z8_lo ? (clz_z4_lo ? rs_val[3:0]   : rs_val[7:4])
                                                     : (clz_z4_lo ? rs_val[11:8]  : rs_val[15:12]);
    wire                      clz_z4_in  = clz_z16_in ? clz_z4_lo  : clz_z4_hi;
    wire                [3:0] clz_nib_in = clz_z16_in ? clz_nib_lo : clz_nib_hi;
    logic  [5:0] clz_cnt;
    always_comb begin
        if (clz_nib_r[3])      clz_cnt = {1'b0, clz_hi3_r, 2'd0};
        else if (clz_nib_r[2]) clz_cnt = {1'b0, clz_hi3_r, 2'd1};
        else if (clz_nib_r[1]) clz_cnt = {1'b0, clz_hi3_r, 2'd2};
        else if (clz_nib_r[0]) clz_cnt = {1'b0, clz_hi3_r, 2'd3};
        else                   clz_cnt = 6'd32;
    end

    logic               mul_s1, mul_s2, mul_s3;
    logic signed [32:0] mul_a_r, mul_b_r;
    logic signed [63:0] mul_prod_r;
    (* preserve *) logic signed [63:0] mul_res_r;
    logic  [4:0]        mul_rd_r;
    logic               mul_hi_r, mul_oe_r, mul_rc_r;

    wire mul_in_flight = mul_s1 | mul_s2;

    wire signed [32:0] mul_op_a = is_mulhwu ? {1'b0, ra_val} : {ra_val[31], ra_val};
    wire signed [32:0] mul_op_b = is_mulli  ? {simm[31], simm} :
                                  is_mulhwu ? {1'b0, rb_val}   : {rb_val[31], rb_val};

    // Reset-free DSP & CLZ operand datapath registers; mul_res_r breaks 64-bit adder from CR0/OV
    always_ff @(posedge clk) begin
        if (!mul_in_flight) begin
            mul_a_r  <= mul_op_a;
            mul_b_r  <= mul_op_b;
            mul_rd_r <= rd;
            mul_hi_r <= is_mulhw || is_mulhwu;
            mul_oe_r <= is_mullw && oe;
            mul_rc_r <= !is_mulli && rc;
        end
        if (!clz_done_r) begin
            clz_hi3_r <= {clz_z16_in, clz_z8_in, clz_z4_in};
            clz_nib_r <= clz_nib_in;
            clz_msb_r <= rs_val[31];
            clz_ra_r  <= ra;
            clz_rc_r  <= rc;
        end
        if (mul_s1) begin
            mul_prod_r <= 64'(mul_a_r * mul_b_r);
        end
        if (mul_s2) begin
            mul_res_r <= mul_prod_r;
        end
    end

    logic        div_init, div_prep, div_active, div_fin, div_done;
    logic        div_signed_r;
    logic [31:0] div_ra_r, div_rb_r;
    logic  [4:0] div_cnt;
    logic [31:0] div_rem, div_quot, div_denom, div_res_r;
    logic [33:0] div_denom3;
    logic        div_neg_q, div_ov, div_oe_r, div_rc_r;
    logic  [4:0] div_rd_r;

    wire div_in_flight = div_init | div_prep | div_active | div_fin;

    wire [31:0] div_abs_a = (div_signed_r && div_ra_r[31]) ? (-div_ra_r) : div_ra_r;
    wire [31:0] div_abs_b = (div_signed_r && div_rb_r[31]) ? (-div_rb_r) : div_rb_r;
    wire        div_ov_in = (div_rb_r == 32'd0) ||
                            (div_signed_r && (div_ra_r == 32'h8000_0000) && (div_rb_r == 32'hFFFF_FFFF));

    // Radix-4 iterations 1..16: parallel trial subtract against 1*D, 2*D, and registered 3*D
    wire [33:0] div_trial = {div_rem, div_quot[31:30]};
    wire [34:0] div_sub1  = {1'b0, div_trial} - {3'b000, div_denom};
    wire [34:0] div_sub2  = {1'b0, div_trial} - {2'b00, div_denom, 1'b0};
    wire [34:0] div_sub3  = {1'b0, div_trial} - {1'b0, div_denom3};

    logic  [1:0] div_step_q;
    logic [31:0] div_step_rem;
    always_comb begin
        if (!div_sub3[34]) begin
            div_step_q   = 2'b11;
            div_step_rem = div_sub3[31:0];
        end else if (!div_sub2[34]) begin
            div_step_q   = 2'b10;
            div_step_rem = div_sub2[31:0];
        end else if (!div_sub1[34]) begin
            div_step_q   = 2'b01;
            div_step_rem = div_sub1[31:0];
        end else begin
            div_step_q   = 2'b00;
            div_step_rem = div_trial[31:0];
        end
    end

    // Reset-free divider datapath registers (decoupled from start)
    always_ff @(posedge clk) begin
        if (!div_in_flight) begin
            div_ra_r     <= ra_val;
            div_rb_r     <= rb_val;
            div_signed_r <= is_divw;
            div_rd_r     <= rd;
            div_oe_r     <= oe;
            div_rc_r     <= rc;
        end
        if (div_init) begin
            div_cnt   <= 5'd16;
            div_rem   <= 32'd0;
            div_quot  <= div_abs_a;
            div_denom <= div_abs_b;
            div_neg_q <= div_signed_r && (div_ra_r[31] ^ div_rb_r[31]);
            div_res_r <= 32'd0;
        end else if (div_prep) begin
            div_denom3 <= {2'b00, div_denom} + {1'b0, div_denom, 1'b0};
        end else if (div_active) begin
            div_rem  <= div_step_rem;
            div_quot <= {div_quot[29:0], div_step_q};
            div_cnt  <= div_cnt - 5'd1;
        end else if (div_fin) begin
            div_res_r <= div_neg_q ? (-div_quot) : div_quot;
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            mul_s1     <= 1'b0;
            mul_s2     <= 1'b0;
            mul_s3     <= 1'b0;
            div_init   <= 1'b0;
            div_prep   <= 1'b0;
            div_active <= 1'b0;
            div_fin    <= 1'b0;
            div_done   <= 1'b0;
            div_ov     <= 1'b0;
            clz_done_r <= 1'b0;
        end else begin
            mul_s1     <= !mul_in_flight && start && is_mul;
            mul_s2     <= mul_s1;
            mul_s3     <= mul_s2;
            div_done   <= 1'b0;
            clz_done_r <= !clz_done_r && start && is_cntlzw;

            div_init   <= !div_in_flight && start && is_div;
            if (div_init) begin
                div_ov   <= div_ov_in;
                div_done <= div_ov_in;
                div_prep <= !div_ov_in;
            end else if (div_prep) begin
                div_prep   <= 1'b0;
                div_active <= 1'b1;
            end else if (div_active) begin
                if (div_cnt == 5'd1) begin
                    div_active <= 1'b0;
                    div_fin    <= 1'b1;
                end
            end else if (div_fin) begin
                div_fin  <= 1'b0;
                div_done <= 1'b1;
            end
        end
    end

    // -----------------------------------------------------------------------
    // Shared 33-bit Adder / Subtractor Datapath
    // -----------------------------------------------------------------------
    (* keep = 1 *) logic [31:0] add_b_const;
    logic [31:0] add_a, add_b;
    logic        add_cin;
    logic [32:0] add_sum;
    logic        add_ov;

    always_comb begin
        unique case (alu_add_bmode_in)
            2'd1:    add_b_const = {insn[15:0], 16'h0000};
            2'd2:    add_b_const = 32'd0;
            2'd3:    add_b_const = 32'hFFFF_FFFF;
            default: add_b_const = simm;
        endcase
        add_a   = alu_add_a_inv_in  ? ~ra_val : (alu_add_a_zero_in ? 32'd0 : ra_val);
        add_b   = alu_add_use_rb_in ?  rb_val : add_b_const;
        add_cin = (alu_add_cin_mode_in == 2'd1) ? 1'b1 :
                  ((alu_add_cin_mode_in == 2'd2) ? xer_ca_in : 1'b0);
    end

    assign add_sum = {1'b0, add_a} + {1'b0, add_b} + {32'd0, add_cin};
    assign add_ov  = (~(add_a[31] ^ add_b[31])) & (add_a[31] ^ add_sum[31]);

    // -----------------------------------------------------------------------
    // Shared 33-bit Magnitude Comparator (cmp, cmpl, cmpi, cmpli, tw, twi)
    // -----------------------------------------------------------------------
    wire [31:0] cmp_b    = (opcd == 6'd10)                 ? uimm :
                           (opcd == 6'd3 || opcd == 6'd11) ? simm :
                                                             rb_val;
    wire [32:0] cmp_sub  = {1'b0, ra_val} - {1'b0, cmp_b};
    wire        cmp_cout = ~cmp_sub[32];
    wire [31:0] cmp_diff = cmp_sub[31:0];
    wire        ceq0     = (ra_val[2:0]   == cmp_b[2:0]);
    wire        ceq1     = (ra_val[5:3]   == cmp_b[5:3]);
    wire        ceq2     = (ra_val[8:6]   == cmp_b[8:6]);
    wire        ceq3     = (ra_val[11:9]  == cmp_b[11:9]);
    wire        ceq4     = (ra_val[14:12] == cmp_b[14:12]);
    wire        ceq5     = (ra_val[17:15] == cmp_b[17:15]);
    wire        ceq6     = (ra_val[20:18] == cmp_b[20:18]);
    wire        ceq7     = (ra_val[23:21] == cmp_b[23:21]);
    wire        ceq8     = (ra_val[26:24] == cmp_b[26:24]);
    wire        ceq9     = (ra_val[29:27] == cmp_b[29:27]);
    wire        ceq10    = (ra_val[31:30] == cmp_b[31:30]);
    (* keep = 1 *) wire cmp_eq_lo = ceq0 & ceq1 & ceq2 & ceq3 & ceq4 & ceq5;
    (* keep = 1 *) wire cmp_eq_hi = ceq6 & ceq7 & ceq8 & ceq9 & ceq10;
    wire        cmp_eq   = cmp_eq_lo & cmp_eq_hi;
    wire        cmp_lt_u = ~cmp_cout;
    wire        cmp_gt_u = cmp_cout & ~cmp_eq;
    wire        cmp_lt_s = (ra_val[31] != cmp_b[31]) ? ra_val[31] : cmp_diff[31];
    wire        cmp_gt_s = ~cmp_lt_s & ~cmp_eq;
    wire        cmp_trap = (rd[4] & cmp_lt_s) |
                           (rd[3] & cmp_gt_s) |
                           (rd[2] & cmp_eq)   |
                           (rd[1] & cmp_lt_u) |
                           (rd[0] & cmp_gt_u);
    wire        is_cmp_uns = (opcd == 6'd10) || (is_op31 && (xo10 == 10'd32));
    logic [3:0] op19_cr4;
    assign      cmp_cr4    = (opcd == 6'd19) ? op19_cr4 :
                             (is_cmp_uns     ? {cmp_lt_u, cmp_gt_u, cmp_eq, xer_so_in}
                                             : {cmp_lt_s, cmp_gt_s, cmp_eq, xer_so_in});

    // -----------------------------------------------------------------------
    // Unified 32-bit Rotate-and-Mask Datapath (rlwimi/rlwinm/rlwnm/slw/srw/sraw/srawi)
    // -----------------------------------------------------------------------
    wire is_rlwinm = (rot_op_in == 3'd1);
    wire is_rlwnm  = (rot_op_in == 3'd2);
    wire is_rlwimi = (rot_op_in == 3'd3);
    wire is_slw    = (rot_op_in == 3'd4);
    wire is_srw    = (rot_op_in == 3'd5);
    wire is_sraw   = (rot_op_in == 3'd6);
    wire is_srawi  = (rot_op_in == 3'd7);
    wire is_shr_op = is_srw || is_sraw || is_srawi;
    wire is_rot_op = is_rlwinm || is_rlwnm || is_rlwimi || is_slw || is_shr_op;

    wire is_sr_or_sra = is_srw || is_sraw;
    (* keep = 1 *) wire use_rb_shift_mask = is_slw || is_sr_or_sra;
    (* keep = 1 *) wire slw_rb_en_w       = is_slw       && !rb_mask_sh_in[5];
    (* keep = 1 *) wire sr_rb_en_w        = is_sr_or_sra && !rb_mask_sh_in[5];
    wire [31:0] rb5_le_k;
    wire [31:0] eff_mask;
    wire        _unused_rot_fields = &{1'b0, sh, mb, me};
    genvar gmsh;
    generate
        for (gmsh = 0; gmsh < 32; gmsh++) begin : g_rb_shift_mask
            if (gmsh == 31) begin : g_rb5_top
                assign rb5_le_k[gmsh] = 1'b1;
            end else begin : g_rb5_cmp
                assign rb5_le_k[gmsh] = (rb_mask_sh_in[4:0] <= 5'(gmsh));
            end
            (* keep = 1 *) wire eff_b = slw_rb_en_w ? rb5_le_k[gmsh]
                                      : (sr_rb_en_w ? rb5_le_k[31 - gmsh] : (~use_rb_shift_mask & rot_mask_in[gmsh]));
            assign eff_mask[gmsh] = eff_b;
        end
    endgenerate

    wire        rb_sh_any01 = |rb_sh_in[1:0];
    wire        rb_sh_any02 = |rb_sh_in[2:0];
    wire        _unused_rb_sh5 = &{1'b0, rb_sh_in[5]};
    logic [1:0] rot_sh_lo [0:3];
    logic [4:2] rot_sh_hi [0:3];
    genvar grs;
    generate
        for (grs = 0; grs < 4; grs++) begin : g_rot_sh_rep
            (* keep = 1 *) wire sh_b0_w = rot_use_rb_in ? rb_sh_in[0] : rot_imm_sh_in[0];
            (* keep = 1 *) wire sh_b1_w = rot_use_rb_in
                ? (rb_sh_in[1] ^ (rot_neg_rb_in & rb_sh_in[0])) : rot_imm_sh_in[1];
            (* keep = 1 *) wire sh_b2_w = rot_use_rb_in
                ? (rb_sh_in[2] ^ (rot_neg_rb_in & rb_sh_any01)) : rot_imm_sh_in[2];
            (* keep = 1 *) wire sh_b3_w = rot_use_rb_in
                ? (rb_sh_in[3] ^ (rot_neg_rb_in & rb_sh_any02)) : rot_imm_sh_in[3];
            (* keep = 1 *) wire sh_b4_w = rot_use_rb_in
                ? (rb_sh_in[4] ^ (rot_neg_rb_in & (rb_sh_in[3] | rb_sh_any02))) : rot_imm_sh_in[4];
            assign rot_sh_lo[grs] = {sh_b1_w, sh_b0_w};
            assign rot_sh_hi[grs] = {sh_b4_w, sh_b3_w, sh_b2_w};
        end
    endgenerate

    (* keep = 1 *) logic [31:0] rot_s0;
    logic [31:0] rot_out;
    always_comb begin
        for (int b = 0; b < 32; b++) begin
            unique case (rot_sh_lo[b >> 3])
                2'd0: rot_s0[b] = rs_val[b];
                2'd1: rot_s0[b] = rs_val[(b + 31) & 31];
                2'd2: rot_s0[b] = rs_val[(b + 30) & 31];
                2'd3: rot_s0[b] = rs_val[(b + 29) & 31];
            endcase
        end
        for (int b = 0; b < 32; b++) begin
            unique case (rot_sh_hi[b >> 3])
                3'd0: rot_out[b] = rot_s0[b];
                3'd1: rot_out[b] = rot_s0[(b + 28) & 31];
                3'd2: rot_out[b] = rot_s0[(b + 24) & 31];
                3'd3: rot_out[b] = rot_s0[(b + 20) & 31];
                3'd4: rot_out[b] = rot_s0[(b + 16) & 31];
                3'd5: rot_out[b] = rot_s0[(b + 12) & 31];
                3'd6: rot_out[b] = rot_s0[(b + 8)  & 31];
                3'd7: rot_out[b] = rot_s0[(b + 4)  & 31];
            endcase
        end
    end

    (* keep = 1 *) wire rot_sra_fill_lo = (is_sraw || is_srawi) & rs_val[31];
    (* keep = 1 *) wire rot_sra_fill_hi = (is_sraw || is_srawi) & rs_val[31];
    wire [31:0] rot_fill = is_rlwimi ? ra_val : {{16{rot_sra_fill_hi}}, {16{rot_sra_fill_lo}}};

    wire [31:0] rot_res = (rot_out & eff_mask) | (rot_fill & ~eff_mask);

    // Explicit 4-LUT balanced tree for sraw XER[CA] (prevents 7-LUT factoring cascade into m1_aux_spr_val[29])
    wire [7:0] sraw_nz_nib;
    wire [7:0] sraw_part_rb;
    genvar gsn;
    generate
        for (gsn = 0; gsn < 8; gsn++) begin : g_sraw_nib
            (* keep = 1 *) wire nz_w = |rs_val[4*gsn +: 4];
            (* keep = 1 *) wire pt_w = (rb_mask_sh_in[1:0] == 2'd1) ? rs_val[4*gsn] :
                                       ((rb_mask_sh_in[1:0] == 2'd2) ? (|rs_val[4*gsn +: 2]) :
                                       ((rb_mask_sh_in[1:0] == 2'd3) ? (|rs_val[4*gsn +: 3]) : 1'b0));
            assign sraw_nz_nib[gsn]  = nz_w;
            assign sraw_part_rb[gsn] = pt_w;
        end
    endgenerate
    wire [3:0] sraw_q_any;
    wire [3:0] sraw_q_sel;
    genvar gsq;
    generate
        for (gsq = 0; gsq < 4; gsq++) begin : g_sraw_qtr
            (* keep = 1 *) wire qa_w = sraw_nz_nib[2*gsq] | sraw_nz_nib[2*gsq + 1];
            (* keep = 1 *) wire qs_w = rb_mask_sh_in[2] ? (sraw_nz_nib[2*gsq] | sraw_part_rb[2*gsq + 1])
                                                       : sraw_part_rb[2*gsq];
            assign sraw_q_any[gsq] = qa_w;
            assign sraw_q_sel[gsq] = qs_w;
        end
    endgenerate
    (* keep = 1 *) wire sraw_ca_part  = (rb_mask_sh_in[4:3] == 2'd0) ? sraw_q_sel[0] :
                                       ((rb_mask_sh_in[4:3] == 2'd1) ? sraw_q_sel[1] :
                                       ((rb_mask_sh_in[4:3] == 2'd2) ? sraw_q_sel[2] : sraw_q_sel[3]));
    (* keep = 1 *) wire sraw_ca_below = ((rb_mask_sh_in[4:3] != 2'd0) & sraw_q_any[0]) |
                                       (rb_mask_sh_in[4]              & sraw_q_any[1]) |
                                       ((rb_mask_sh_in[4:3] == 2'd3) & sraw_q_any[2]);
    (* keep = 1 *) wire sraw_rs_nz    = |sraw_q_any;

    wire [31:0] srawi_ca_mask;
    genvar gscm;
    generate
        for (gscm = 0; gscm < 32; gscm++) begin : g_srawi_ca_rev
            assign srawi_ca_mask[gscm] = ~rot_mask_in[31 - gscm];
        end
    endgenerate
    (* keep = 1 *) wire [10:0] srawi_t = {
        (rs_val[30] & srawi_ca_mask[30]),
        |(rs_val[29:27] & srawi_ca_mask[29:27]),
        |(rs_val[26:24] & srawi_ca_mask[26:24]),
        |(rs_val[23:21] & srawi_ca_mask[23:21]),
        |(rs_val[20:18] & srawi_ca_mask[20:18]),
        |(rs_val[17:15] & srawi_ca_mask[17:15]),
        |(rs_val[14:12] & srawi_ca_mask[14:12]),
        |(rs_val[11:9]  & srawi_ca_mask[11:9]),
        |(rs_val[8:6]   & srawi_ca_mask[8:6]),
        |(rs_val[5:3]   & srawi_ca_mask[5:3]),
        |(rs_val[2:0]   & srawi_ca_mask[2:0])
    };
    (* keep = 1 *) wire srawi_a = |srawi_t[5:0];
    (* keep = 1 *) wire srawi_b = |srawi_t[10:6];
    wire        srawi_any       = srawi_a | srawi_b;
    assign      sraw_rb_ca_1cyc = rs_val[31] & (sraw_ca_part | sraw_ca_below | (rb_mask_sh_in[5] & sraw_rs_nz));
    assign      srawi_ca_1cyc   = rs_val[31] && srawi_any;
    wire        sraw_ca       = alu_is_srawi_in ? srawi_ca_1cyc : sraw_rb_ca_1cyc;
    wire        _unused_alu_ok = &{1'b0, srawi_ca_mask[31]};

    // -----------------------------------------------------------------------
    // Single-cycle Combinational Integer / Rotator / CR / Trap Selection
    // -----------------------------------------------------------------------
    logic [31:0] log_b;
    logic [31:0] logic_res;
    logic [31:0] misc_res;
    logic [31:0] non_rot_res;
    logic [31:0] res_c;
    logic  [4:0] wa_c;
    logic        we_c;
    logic        rc_c;
    logic        cmp_c;
    logic        set_ov_c, ov_val_c;
    logic        cr_explicit_we;
    logic [31:0] cr_explicit_val;
    logic        handled_c;
    logic        trap_c;

    // Pre-decoded 1-LUT6 universal bitwise unit & flat non-rotator result mux
    always_comb begin
        unique case (alu_log_bmode_in)
            2'd1:    log_b = {16'h0000, insn[15:0]};
            2'd2:    log_b = {insn[15:0], 16'h0000};
            default: log_b = rb_val;
        endcase
        for (int b = 0; b < 32; b++) begin
            logic_res[b] = alu_lut4_in[{rs_val[b], log_b[b]}];
        end
        unique case (alu_nrot_sel_in)
            3'd2:    misc_res = {{16{rs_val[15]}}, rs_val[15:0]};
            3'd3:    misc_res = {{24{rs_val[7]}},  rs_val[7:0]};
            3'd4:    misc_res = cr_in;
            default: misc_res = logic_res;
        endcase
        non_rot_res = (alu_nrot_sel_in == 3'd0) ? add_sum[31:0] : misc_res;
    end

    // Shallow 2-LUT explicit CR formatter for mtcrf (xo10=144, insn[10]=0) & mcrxr (xo10=512, insn[10]=1)
    always_comb begin
        cr_explicit_out = cr_in;
        if (insn[10]) begin
            cr_explicit_out[(7 - insn[25:23])*4 +: 4] = xer_in[31:28];
        end else begin
            for (int f = 0; f < 8; f++) begin
                if (insn[12 + f]) cr_explicit_out[f*4 +: 4] = rs_val[f*4 +: 4];
            end
        end
    end

    always_comb begin
        logic [2:0] tmp_crfd, tmp_crfs;
        logic       tmp_ba, tmp_bb, tmp_br;

        res_c            = 32'd0;
        wa_c             = rd;
        we_c             = 1'b0;
        rc_c             = 1'b0;
        cmp_c            = 1'b0;
        set_ov_c         = 1'b0;
        ov_val_c         = 1'b0;
        cr_explicit_we   = 1'b0;
        cr_explicit_val  = cr_explicit_out;
        handled_c        = 1'b0;
        trap_c           = 1'b0;

        tmp_crfd = insn[25:23];
        tmp_crfs = insn[20:18];
        tmp_ba   = 1'b0;
        tmp_bb   = 1'b0;
        tmp_br   = 1'b0;
        op19_cr4 = arch_cr_in[(7 - tmp_crfd)*4 +: 4];

        if (is_rot_op) begin
            handled_c = 1'b1;
            res_c     = rot_res;
            wa_c      = ra;
            we_c      = 1'b1;
            rc_c      = rc;
        end else unique case (opcd)
            6'd3: begin // twi TO, rA, SIMM
                handled_c = 1'b1;
                trap_c    = cmp_trap;
            end

            6'd7: begin // mulli (4-cycle)
                handled_c = 1'b1;
            end

            6'd8: begin // subfic rD, rA, SIMM
                handled_c = 1'b1;
                res_c     = non_rot_res;
                we_c      = 1'b1;
            end

            6'd10, 6'd11: begin // cmpli / cmpi crfD, L, rA, IMM (4-bit CR field merged in MEM1)
                handled_c = 1'b1;
                cmp_c     = 1'b1;
            end

            6'd12, 6'd13: begin // addic / addic.
                handled_c = 1'b1;
                res_c     = non_rot_res;
                we_c      = 1'b1;
                rc_c      = (opcd == 6'd13);
            end

            6'd14, 6'd15: begin // addi / addis
                handled_c = 1'b1;
                res_c     = non_rot_res;
                we_c      = 1'b1;
            end

            6'd19: begin // CR logicals & mcrf (pure arch_cr_in; ID stalls op19 behind in-flight CR writers)
                unique case (xo10)
                    10'd0: begin // mcrf crfD, crfS
                        handled_c = 1'b1;
                        cmp_c     = 1'b1;
                        op19_cr4  = arch_cr_in[(7 - tmp_crfs)*4 +: 4];
                    end
                    10'd33, 10'd129, 10'd193, 10'd225,
                    10'd257, 10'd289, 10'd417, 10'd449: begin
                        handled_c = 1'b1;
                        cmp_c     = 1'b1;
                        tmp_ba    = arch_cr_in[31 - ra];
                        tmp_bb    = arch_cr_in[31 - rb];
                        // PowerPC CR-logical xo10[8:5] directly encodes the 4-bit boolean truth table
                        tmp_br    = xo10[5 + {tmp_ba, tmp_bb}];
                        op19_cr4[2'd3 - rd[1:0]] = tmp_br;
                    end
                    default: ;
                endcase
            end

            6'd24, 6'd25, 6'd26, 6'd27: begin // ori / oris / xori / xoris
                handled_c = 1'b1;
                res_c     = non_rot_res;
                wa_c      = ra;
                we_c      = 1'b1;
            end

            6'd28, 6'd29: begin // andi. / andis.
                handled_c = 1'b1;
                res_c     = non_rot_res;
                wa_c      = ra;
                we_c      = 1'b1;
                rc_c      = 1'b1;
            end

            6'd31: begin
                if (is_mul || is_div) begin
                    handled_c = 1'b1;
                end else begin
                    unique case (xo9)
                        9'd8, 9'd10, 9'd40, 9'd104,
                        9'd136, 9'd138, 9'd200, 9'd202,
                        9'd232, 9'd234, 9'd266: begin
                            handled_c = 1'b1;
                            res_c     = non_rot_res;
                            we_c      = 1'b1;
                            rc_c      = rc;
                            set_ov_c  = oe;
                            ov_val_c  = add_ov;
                        end
                        default: ;
                    endcase

                    if (!handled_c) begin
                        unique case (xo10)
                            10'd0, 10'd32: begin // cmp / cmpl crfD, L, rA, rB
                                handled_c = 1'b1;
                                cmp_c     = 1'b1;
                            end
                            10'd4: begin // tw TO, rA, rB
                                handled_c = 1'b1;
                                trap_c    = cmp_trap;
                            end
                            10'd19: begin // mfcr rD
                                handled_c = 1'b1;
                                res_c     = non_rot_res;
                                wa_c      = rd;
                                we_c      = 1'b1;
                            end
                            10'd26: begin // cntlzw[.] rA, rS (2-cycle registered CLZ)
                                handled_c = 1'b1;
                            end
                            10'd28, 10'd60, 10'd124, 10'd284,
                            10'd316, 10'd412, 10'd444, 10'd476,
                            10'd922, 10'd954: begin
                                handled_c = 1'b1;
                                res_c     = non_rot_res;
                                wa_c      = ra;
                                we_c      = 1'b1;
                                rc_c      = rc;
                            end
                            10'd144: begin // mtcrf FXM, rS
                                handled_c       = 1'b1;
                                cr_explicit_we  = 1'b1;
                                cr_explicit_val = cr_explicit_out;
                            end
                            10'd512: begin // mcrxr crfD
                                handled_c       = 1'b1;
                                cr_explicit_we  = 1'b1;
                                cr_explicit_val = cr_in;
                                cr_explicit_val[(7 - tmp_crfd)*4 +: 4] = xer_in[31:28];
                            end
                            default: ;
                        endcase
                    end
                end
            end

            default: ;
        endcase
    end

    // -----------------------------------------------------------------------
    // Final Output Muxing (1-cycle ALU vs 4-cycle Mul vs 20-cycle Div)
    // -----------------------------------------------------------------------
    assign is_alu_op      = handled_c;
    assign mul_div_done   = mul_s3 | div_done | clz_done_r;
    assign busy           = (start && (is_mul || is_div || is_cntlzw)) || mul_s1 || mul_s2 || div_init || div_prep || div_active || div_fin;
    assign trap_taken     = start && trap_c;
    assign trap_lt_s      = cmp_lt_s;
    assign trap_lt_u      = cmp_lt_u;
    assign trap_eq_hi     = cmp_eq_hi;
    assign trap_eq_lo     = cmp_eq_lo;
    assign rc_1cyc        = !mul_s3 && !div_done && !clz_done_r && start && handled_c && !is_mul && !is_div && !is_cntlzw && !cr_explicit_we && rc_c;
    assign next_so_1cyc   = xer_so_in | (set_ov_c && ov_val_c);
    assign cmp_1cyc       = !mul_s3 && !div_done && !clz_done_r && start && cmp_c;
    assign gpr_wdata_1cyc     = is_rot_op ? rot_res : non_rot_res;
    assign rot_wdata_1cyc     = rot_res;
    assign rot_raw_1cyc       = rot_out;
    assign rot_mask_1cyc      = eff_mask;
    assign rot_fill_1cyc      = rot_fill;
    assign non_rot_wdata_1cyc = non_rot_res;
    assign add_wdata_1cyc     = add_sum[31:0];
    assign misc_wdata_1cyc    = misc_res;
    assign add_ca_1cyc        = add_sum[32];

    always_comb begin
        xer_we_1cyc  = (alu_ca_mode_in != 2'd0) || set_ov_c;
        xer_out_1cyc = xer_in;
        if (alu_ca_mode_in == 2'd1) begin
            xer_out_1cyc[31:30] = 2'b00;
            xer_out_1cyc[28]    = 1'b0;
        end else if (set_ov_c) begin
            xer_out_1cyc[XER_OV_BIT] = ov_val_c;
            xer_out_1cyc[XER_SO_BIT] = next_so_1cyc;
        end
        unique case (alu_ca_mode_in)
            2'd1:    xer_out_1cyc[XER_CA_BIT] = 1'b0;
            2'd2:    xer_out_1cyc[XER_CA_BIT] = add_sum[32];
            2'd3:    xer_out_1cyc[XER_CA_BIT] = sraw_ca;
            default: xer_out_1cyc[XER_CA_BIT] = xer_in[XER_CA_BIT];
        endcase
    end

    // Dedicated registered multi-cycle completion outputs (isolated from 1-cycle ALU cone)
    always_comb begin
        logic [31:0] mres;
        logic        mov;
        logic [31:0] dres;
        logic        next_so;

        mc_gpr_we    = 1'b0;
        mc_gpr_wa    = 5'd0;
        mc_gpr_wdata = 32'd0;
        mc_cr_we     = 1'b0;
        mc_cr_out    = cr_in;
        mc_xer_we    = 1'b0;
        mc_xer_out   = xer_in;
        mres         = 32'd0;
        mov          = 1'b0;
        dres         = 32'd0;
        next_so      = xer_so_in;

        if (mul_s3) begin
            mres         = mul_hi_r ? mul_res_r[63:32] : mul_res_r[31:0];
            mov          = (mul_res_r[63:32] != {32{mul_res_r[31]}});
            next_so      = xer_so_in | (mul_oe_r && mov);
            mc_gpr_we    = 1'b1;
            mc_gpr_wa    = mul_rd_r;
            mc_gpr_wdata = mres;
            if (mul_oe_r) begin
                mc_xer_we  = 1'b1;
                mc_xer_out = {next_so, mov, xer_in[29:0]};
            end
            if (mul_rc_r) begin
                mc_cr_we  = 1'b1;
                mc_cr_out = {ppc_cr0(mres, next_so), cr_in[27:0]};
            end
        end else if (div_done) begin
            dres         = div_res_r;
            next_so      = xer_so_in | (div_oe_r && div_ov);
            mc_gpr_we    = 1'b1;
            mc_gpr_wa    = div_rd_r;
            mc_gpr_wdata = dres;
            if (div_oe_r) begin
                mc_xer_we  = 1'b1;
                mc_xer_out = {next_so, div_ov, xer_in[29:0]};
            end
            if (div_rc_r) begin
                mc_cr_we  = 1'b1;
                mc_cr_out = {ppc_cr0(dres, next_so), cr_in[27:0]};
            end
        end else if (clz_done_r) begin
            mc_gpr_we    = 1'b1;
            mc_gpr_wa    = clz_ra_r;
            mc_gpr_wdata = {26'd0, clz_cnt};
            if (clz_rc_r) begin
                mc_cr_we  = 1'b1;
                mc_cr_out = {1'b0, ~clz_msb_r, clz_msb_r, xer_so_in, cr_in[27:0]};
            end
        end
    end

    always_comb begin
        valid     = 1'b0;
        gpr_we    = 1'b0;
        gpr_wa    = wa_c;
        gpr_wdata = res_c;
        cr_we     = 1'b0;
        cr_out    = cr_in;
        xer_we    = 1'b0;
        xer_out   = xer_in;

        if (mul_div_done) begin
            valid     = 1'b1;
            gpr_we    = mc_gpr_we;
            gpr_wa    = mc_gpr_wa;
            gpr_wdata = mc_gpr_wdata;
            cr_we     = mc_cr_we;
            cr_out    = mc_cr_out;
            xer_we    = mc_xer_we;
            xer_out   = mc_xer_out;
        end else if (start && handled_c && !is_mul && !is_div && !is_cntlzw) begin
            valid     = 1'b1;
            gpr_we    = we_c;
            gpr_wa    = wa_c;
            gpr_wdata = res_c;

            if (xer_we_1cyc) begin
                xer_we  = 1'b1;
                xer_out = xer_out_1cyc;
            end

            if (cr_explicit_we) begin
                cr_we  = 1'b1;
                cr_out = cr_explicit_val;
            end else if (rc_c || cmp_c) begin
                cr_we  = 1'b1;
                cr_out = cr_in;
            end
        end
    end

endmodule
