// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
// ppc603e_fpu.sv -- PowerPC 603/603e 64-bit IEEE-754 Floating-Point Unit
//
// Implements PowerPC 32-bit UISA single (op=59) & double (op=63) FP arithmetic,
// FMA, compare, rounding, integer conversion, and FPSCR ops via O(1) unpack,
// single shared 2-stage 108-bit left/right shifters, 2-stage registered 27x27
// DSP partial products, 55-cycle radix-2 division, and a 1-M10K frsqrte LUT.
//
// References: Motorola MPC603EUM/AD, Motorola MPEFPC32B/AD Ch. 3, IEEE Std 754-1985

module ppc603e_fpu
    import ppc603e_pkg::*;
#(
    parameter bit TRUST_START = 1'b0
) (
    input  logic        clk,
    input  logic        rst,

    input  logic        start,
    input  logic [31:0] insn,
    input  logic [63:0] fra,
    input  logic [63:0] frb,
    input  logic [63:0] frc,
    input  logic [31:0] fpscr_in,
    input  logic [31:0] cr_in,

    output logic        is_fpu_op,
    output logic        busy,
    output logic        valid,
    output logic        fpr_we,
    output logic  [4:0] fpr_wa,
    output logic [63:0] fpr_wdata,
    output logic        fpscr_we,
    output logic [31:0] fpscr_out,
    output logic        cr_we,
    output logic [31:0] cr_out
);

    assign is_fpu_op = (insn[31:26] == 6'd59) || (insn[31:26] == 6'd63);
    wire _unused_cr_in = &{1'b0, cr_in};

    logic [31:0] insn_r, fpscr_r;
    logic [63:0] fra_r, frb_r, frc_r;

    wire [5:0] opcd = insn_r[31:26];
    wire [4:0] frd  = insn_r[25:21];
    wire [9:0] xo10 = insn_r[10:1];
    wire [4:0] xo5  = insn_r[5:1];
    wire       rc   = insn_r[0];

    wire is_op59 = (opcd == 6'd59);
    wire is_op63 = (opcd == 6'd63);

    // In op=63, A-form instructions all have xo10[4] == 1; X-form ops have xo10[4] == 0
    wire is_aform = is_op59 || (is_op63 && xo10[4]);

    // O(1) IEEE-754 double classifier/unpacker (subnormals normalized via shared FSM path)
    typedef struct packed {
        logic               sign;
        logic               is_zero;
        logic               is_subnorm;
        logic               is_inf;
        logic               is_nan;
        logic               is_snan;
        logic signed [13:0] exp;  // Unbiased exponent (-1074..+1023)
        logic        [52:0] mant; // {1, raw_f} for normals; {0, raw_f} prior to subnormal norm
    } fp_unpacked_t;

    localparam fp_unpacked_t FP_ONE = '{
        sign:       1'b0,
        is_zero:    1'b0,
        is_subnorm: 1'b0,
        is_inf:     1'b0,
        is_nan:     1'b0,
        is_snan:    1'b0,
        exp:        14'sd0,
        mant:       {1'b1, 52'd0}
    };

    function automatic fp_unpacked_t unpack_fast_f64(input logic [63:0] d);
        fp_unpacked_t u;
        logic [10:0] raw_e;
        logic [51:0] raw_f;
        logic        e_zero, e_max, f_zero;
        raw_e  = d[62:52];
        raw_f  = d[51:0];
        e_zero = (raw_e == 11'd0);
        e_max  = (raw_e == 11'h7FF);
        f_zero = (raw_f == 52'd0);

        u.sign       = d[63];
        u.is_zero    = e_zero && f_zero;
        u.is_subnorm = e_zero && !f_zero;
        u.is_inf     = e_max  && f_zero;
        u.is_nan     = e_max  && !f_zero;
        u.is_snan    = u.is_nan && !raw_f[51];
        u.exp        = e_zero ? -14'sd1022 : ($signed({3'b000, raw_e}) - 14'sd1023);
        u.mant       = {~e_zero, raw_f};
        return u;
    endfunction

    // Update FPSCR VX, FX, and FEX summary bits (MPEFPC32B/AD Ch. 2.1.4)
    function automatic logic [31:0] finalize_fpscr(input logic [31:0] old_fpscr, input logic [31:0] new_fpscr);
        logic [31:0] r;
        logic        vx, fex, new_exc;
        r       = new_fpscr;
        vx      = |(r & 32'h01F8_0700);
        r[29]   = vx;
        new_exc = |((~old_fpscr & r) & 32'h3FF8_0700);
        if (new_exc) r[31] = 1'b1;
        fex     = (r[29] & r[7]) | (r[28] & r[6]) | (r[27] & r[5]) | (r[26] & r[4]) | (r[25] & r[3]);
        r[30]   = fex;
        return r;
    endfunction

    // 1-M10K 128x32 reciprocal-sqrt lookup ROM ({exp_odd, mant[51:46]}, >8 bits)
    (* ramstyle = "M10K" *) logic [31:0] rsqrt_rom [0:127];
    logic [31:0] rsqrt_rom_q;

    initial begin
        rsqrt_rom[  0] = 32'hFE03F61C; rsqrt_rom[  1] = 32'hFA1B6D50; rsqrt_rom[  2] = 32'hF6498C42; rsqrt_rom[  3] = 32'hF28D7B52;
        rsqrt_rom[  4] = 32'hEEE66DEE; rsqrt_rom[  5] = 32'hEB53A1DE; rsqrt_rom[  6] = 32'hE7D45E95; rsqrt_rom[  7] = 32'hE467F497;
        rsqrt_rom[  8] = 32'hE10DBCEA; rsqrt_rom[  9] = 32'hDDC5188F; rsqrt_rom[ 10] = 32'hDA8D7003; rsqrt_rom[ 11] = 32'hD76632D2;
        rsqrt_rom[ 12] = 32'hD44ED728; rsqrt_rom[ 13] = 32'hD146D972; rsqrt_rom[ 14] = 32'hCE4DBBFC; rsqrt_rom[ 15] = 32'hCB6306A4;
        rsqrt_rom[ 16] = 32'hC8864681; rsqrt_rom[ 17] = 32'hC5B70DA0; rsqrt_rom[ 18] = 32'hC2F4F2BA; rsqrt_rom[ 19] = 32'hC03F90F8;
        rsqrt_rom[ 20] = 32'hBD9687B1; rsqrt_rom[ 21] = 32'hBAF97A35; rsqrt_rom[ 22] = 32'hB8680F96; rsqrt_rom[ 23] = 32'hB5E1F278;
        rsqrt_rom[ 24] = 32'hB366D0E3; rsqrt_rom[ 25] = 32'hB0F65C14; rsqrt_rom[ 26] = 32'hAE904856; rsqrt_rom[ 27] = 32'hAC344CDE;
        rsqrt_rom[ 28] = 32'hA9E223A0; rsqrt_rom[ 29] = 32'hA7998935; rsqrt_rom[ 30] = 32'hA55A3CB4; rsqrt_rom[ 31] = 32'hA323FF99;
        rsqrt_rom[ 32] = 32'hA0F695A3; rsqrt_rom[ 33] = 32'h9ED1C4C0; rsqrt_rom[ 34] = 32'h9CB554EC; rsqrt_rom[ 35] = 32'h9AA1101F;
        rsqrt_rom[ 36] = 32'h9894C233; rsqrt_rom[ 37] = 32'h969038CF; rsqrt_rom[ 38] = 32'h94934355; rsqrt_rom[ 39] = 32'h929DB2CC;
        rsqrt_rom[ 40] = 32'h90AF59CE; rsqrt_rom[ 41] = 32'h8EC80C77; rsqrt_rom[ 42] = 32'h8CE7A059; rsqrt_rom[ 43] = 32'h8B0DEC63;
        rsqrt_rom[ 44] = 32'h893AC8DC; rsqrt_rom[ 45] = 32'h876E0F4F; rsqrt_rom[ 46] = 32'h85A79A81; rsqrt_rom[ 47] = 32'h83E74660;
        rsqrt_rom[ 48] = 32'h822CEFFD; rsqrt_rom[ 49] = 32'h8078757D; rsqrt_rom[ 50] = 32'h7EC9B60C; rsqrt_rom[ 51] = 32'h7D2091D8;
        rsqrt_rom[ 52] = 32'h7B7CEA03; rsqrt_rom[ 53] = 32'h79DEA09A; rsqrt_rom[ 54] = 32'h78459890; rsqrt_rom[ 55] = 32'h76B1B5AF;
        rsqrt_rom[ 56] = 32'h7522DC96; rsqrt_rom[ 57] = 32'h7398F2AB; rsqrt_rom[ 58] = 32'h7213DE19; rsqrt_rom[ 59] = 32'h709385C8;
        rsqrt_rom[ 60] = 32'h6F17D153; rsqrt_rom[ 61] = 32'h6DA0A904; rsqrt_rom[ 62] = 32'h6C2DF5CD; rsqrt_rom[ 63] = 32'h6ABFA144;
        rsqrt_rom[ 64] = 32'h68A2A997; rsqrt_rom[ 65] = 32'h65DF2D86; rsqrt_rom[ 66] = 32'h632BB67E; rsqrt_rom[ 67] = 32'h6087AC08;
        rsqrt_rom[ 68] = 32'h5DF27D7C; rsqrt_rom[ 69] = 32'h5B6BA185; rsqrt_rom[ 70] = 32'h58F295A2; rsqrt_rom[ 71] = 32'h5686DDC0;
        rsqrt_rom[ 72] = 32'h542803CA; rsqrt_rom[ 73] = 32'h51D59754; rsqrt_rom[ 74] = 32'h4F8F2D3C; rsqrt_rom[ 75] = 32'h4D545F5D;
        rsqrt_rom[ 76] = 32'h4B24CC41; rsqrt_rom[ 77] = 32'h490016DE; rsqrt_rom[ 78] = 32'h46E5E652; rsqrt_rom[ 79] = 32'h44D5E5AA;
        rsqrt_rom[ 80] = 32'h42CFC3A6; rsqrt_rom[ 81] = 32'h40D33287; rsqrt_rom[ 82] = 32'h3EDFE7DC; rsqrt_rom[ 83] = 32'h3CF59C55;
        rsqrt_rom[ 84] = 32'h3B140B9B; rsqrt_rom[ 85] = 32'h393AF422; rsqrt_rom[ 86] = 32'h376A1709; rsqrt_rom[ 87] = 32'h35A137F5;
        rsqrt_rom[ 88] = 32'h33E01CEF; rsqrt_rom[ 89] = 32'h32268E45; rsqrt_rom[ 90] = 32'h30745671; rsqrt_rom[ 91] = 32'h2EC941F6;
        rsqrt_rom[ 92] = 32'h2D251F51; rsqrt_rom[ 93] = 32'h2B87BED5; rsqrt_rom[ 94] = 32'h29F0F29F; rsqrt_rom[ 95] = 32'h28608E77;
        rsqrt_rom[ 96] = 32'h26D667C6; rsqrt_rom[ 97] = 32'h25525578; rsqrt_rom[ 98] = 32'h23D42FF4; rsqrt_rom[ 99] = 32'h225BD104;
        rsqrt_rom[100] = 32'h20E913C9; rsqrt_rom[101] = 32'h1F7BD4A9; rsqrt_rom[102] = 32'h1E13F142; rsqrt_rom[103] = 32'h1CB1485E;
        rsqrt_rom[104] = 32'h1B53B9E4; rsqrt_rom[105] = 32'h19FB26C9; rsqrt_rom[106] = 32'h18A7710E; rsqrt_rom[107] = 32'h17587BA8;
        rsqrt_rom[108] = 32'h160E2A81; rsqrt_rom[109] = 32'h14C86268; rsqrt_rom[110] = 32'h13870909; rsqrt_rom[111] = 32'h124A04E2;
        rsqrt_rom[112] = 32'h11113D41; rsqrt_rom[113] = 32'h0FDC9A33; rsqrt_rom[114] = 32'h0EAC0484; rsqrt_rom[115] = 32'h0D7F65B3;
        rsqrt_rom[116] = 32'h0C56A7EC; rsqrt_rom[117] = 32'h0B31B603; rsqrt_rom[118] = 32'h0A107B6B; rsqrt_rom[119] = 32'h08F2E433;
        rsqrt_rom[120] = 32'h07D8DCFD; rsqrt_rom[121] = 32'h06C252FC; rsqrt_rom[122] = 32'h05AF33EB; rsqrt_rom[123] = 32'h049F6E0B;
        rsqrt_rom[124] = 32'h0392F01D; rsqrt_rom[125] = 32'h0289A95C; rsqrt_rom[126] = 32'h0183897B; rsqrt_rom[127] = 32'h008080A1;
    end

    // Multi-cycle arithmetic state machine & pipeline registers
    (* syn_encoding = "user" *) typedef enum logic [4:0] {
        FP_IDLE     = 5'd0,
        FP_NORM1    = 5'd1,
        FP_NORM2    = 5'd2,
        FP_MUL1     = 5'd3,
        FP_MUL2     = 5'd4,
        FP_MUL3     = 5'd5,
        FP_ALIGN0   = 5'd6,
        FP_ALIGN1   = 5'd7,
        FP_ALIGN2   = 5'd8,
        FP_ADD1     = 5'd9,
        FP_ADD2     = 5'd10,
        FP_SUB_SHR1 = 5'd11,
        FP_SUB_SHR2 = 5'd12,
        FP_ROUND1   = 5'd13,
        FP_ROUND2   = 5'd14,
        FP_DIV_PREP = 5'd15,
        FP_UNPACK1  = 5'd16,
        FP_DIV_END  = 5'd17,
        FP_RSQRTE   = 5'd18,
        FP_CVT1     = 5'd19,
        FP_CVT2     = 5'd20,
        FP_CVT3     = 5'd21,
        FP_CMP      = 5'd22,
        FP_FINISH   = 5'd23,
        FP_DIV      = 5'd24,
        FP_UNPACK2  = 5'd25,
        FP_PACK     = 5'd26
    } fp_state_t;

    typedef enum logic [2:0] {
        OP_FMA    = 3'd0,
        OP_DIV    = 3'd1,
        OP_RSQRTE = 3'd2,
        OP_FRSP   = 3'd3,
        OP_FCTIW  = 3'd4,
        OP_CMP    = 3'd5
    } fp_op_kind_t;

    typedef enum logic [1:0] {
        NORM_ADD       = 2'd0,
        NORM_SUB_IN    = 2'd1,
        NORM_SNGL_PACK = 2'd2
    } fp_norm_mode_t;

    typedef enum logic [2:0] {
        PACK_ZERO      = 3'd0,
        PACK_INF       = 3'd1,
        PACK_QNAN_CAN  = 3'd2,
        PACK_QNAN_PROP = 3'd3,
        PACK_MAXFIN    = 3'd4,
        PACK_FINITE    = 3'd5,
        PACK_FCTIW     = 3'd6,
        PACK_CMP       = 3'd7
    } fp_pack_kind_t;

    (* syn_encoding = "user" *) fp_state_t          state;
    logic               in_fp_idle_r;
    (* syn_encoding = "user" *) fp_op_kind_t        op_kind;

    always_ff @(posedge clk) begin
        if (state == FP_IDLE) begin
            insn_r  <= insn;
            fra_r   <= fra;
            frb_r   <= frb;
            frc_r   <= frc;
            fpscr_r <= fpscr_in;
        end
    end
    (* syn_encoding = "user" *) fp_norm_mode_t      norm_mode;
    (* syn_encoding = "user" *) logic         [1:0] subnorm_sel;

    logic               op_single;
    logic         [1:0] op_rn;

    (* preserve, dont_merge *) fp_unpacked_t ua_r, ub_r, uc_r;
    logic               uc_exp_zero_r, uc_exp_max_r, uc_fhi_nz_r, uc_flo_nz_r;
    logic               ub_m_hi31_z_r, ub_m_lo21_z_r;
    logic               do_mul, do_add, neg_b, neg_out;
    logic               unp_valid_mc_r, unp_a_force_one_r;
    logic               unp_use_a_sub_r, unp_use_b_sub_r, unp_use_c_sub_r;

    // Reset-free 27x27 Cyclone V DSP partial product pipeline registers
    logic        [53:0] mul_hh_r, mul_hl_r, mul_lh_r, mul_ll_r;

    // Normalized product & alignment / right-shifter registers
    logic               prod_sign;
    logic signed [13:0] prod_exp;
    logic       [105:0] prod_mant;
    logic               mul_c40_r;
    logic               mul_lo50_nz_r;
    logic         [2:0] shr_csh_r;
    logic         [3:0] shr_lo_pre_r;
    logic         [2:0] sub_csh_r;
    logic         [3:0] sub_lo_r;

    // Registered pack & completion stages (FP_PACK -> FP_FINISH) decoupling result assembly from FPSCR/CR1
    fp_pack_kind_t      pack_kind_r;
    logic               pack_sign_r;
    logic               pack_subn_r;
    logic         [1:0] fctiw_mode_r;
    logic               pack_from_round2_r;
    logic               pack_from_rsqrte_r;
    logic               nan_sign_r;
    logic        [50:0] nan_mant_r;
    logic               fin_is_fast_r;
    logic               fin_fpr_we_r;
    logic        [63:0] fin_fpr_r;
    logic               fin_fpscr_we_r;
    logic               fin_cr_we_r;
    logic               fin_use_cr1_r;
    logic        [31:0] fin_nf_r;
    logic         [3:0] fin_cmp_cr4_r;
    logic         [6:0] cr_nib_out_r;

    assign fpr_wa    = frd;
    assign fpr_wdata = fin_fpr_r;
    assign cr_out    = {25'd0, cr_nib_out_r};

    logic               add_lg_sign, add_sm_sign;
    logic signed [13:0] add_lg_exp;
    logic       [107:0] add_lg_m, add_sm_m; // add_sm_m doubles as Stage-1->Stage-2 right-shift reg
    logic               align_lo13_lt_r, align_lo13_eq_r;
    (* maxfan = 32 *) logic align_exp_ge_r;
    logic               add_is_sub_r;
    logic               add_c54_r;
    logic               add_lo_nz_r;
    logic               add_hi_cancel_r;
    logic               shr_s_r;
    logic         [3:0] shr_lo_r;
    (* preserve *) logic shr_is_sub_m_lo_r;
    (* preserve *) logic shr_is_sub_m_hi_r;
    (* preserve *) logic shr_is_sub_ctrl_r;

    // Left-normalizer, rounding & integer conversion pipeline registers
    logic               norm_sign;
    logic signed [13:0] norm_exp;
    logic       [107:0] norm_mant;
    logic       [107:0] norm_mant_non_s1;
    logic               norm_lo37_nz_r;
    logic signed [13:0] round_exp;
    logic        [55:0] round_grs56;
    logic               round_was_tiny;
    logic        [52:0] rnd_m_r;
    logic signed [13:0] rnd_e_r;
    logic               rnd_zero_r, rnd_m_zero_r, rnd_m_norm_r;
    logic               cvt_exp_ge31_r, cvt_exp_eq31_r;
    logic               cvt_pos_ovf_r;
    logic        [31:0] cvt_signed_r;
    logic               saved_ux, saved_xx, saved_inc;

    // 55-cycle Radix-2 55-bit divider registers (divisor read directly from ub_r.mant)
    logic         [5:0] div_cnt;
    logic        [53:0] div_rem;
    logic        [54:0] div_q;
    logic               div_sign;
    logic signed [13:0] div_exp;
    logic               rsqrte_exact_r;

    // Reset-free synchronous M10K ROM read for frsqrte
    always_ff @(posedge clk) begin
        rsqrt_rom_q <= rsqrt_rom[{ub_r.exp[0], ub_r.mant[51:46]}];
    end

    // 2-stage registered 27x27 Cyclone V DSP 53x53 multiplier datapath
    wire [26:0] mul_a_hi = ua_r.mant[52:26];
    wire [26:0] mul_a_lo = {1'b0, ua_r.mant[25:0]};
    wire [26:0] mul_c_hi = uc_r.mant[52:26];
    wire [26:0] mul_c_lo = {1'b0, uc_r.mant[25:0]};

    (* multstyle = "dsp" *) wire [53:0] dsp_hh = mul_a_hi * mul_c_hi;
    (* multstyle = "dsp" *) wire [53:0] dsp_hl = mul_a_hi * mul_c_lo;
    (* multstyle = "dsp" *) wire [53:0] dsp_lh = mul_a_lo * mul_c_hi;
    (* multstyle = "dsp" *) wire [53:0] dsp_ll = mul_a_lo * mul_c_lo;

    // Reset-free DSP output registers (packs directly into four 27x27 Cyclone V DSP blocks)
    always_ff @(posedge clk) begin
        mul_hh_r <= dsp_hh;
        mul_hl_r <= dsp_hl;
        mul_lh_r <= dsp_lh;
        mul_ll_r <= dsp_ll;
    end

    wire  [79:0] mul_csa_x   = {mul_hh_r[53:0], mul_ll_r[51:26]};
    wire  [79:0] mul_csa_y   = {27'd0, mul_hl_r[52:0]};
    wire  [79:0] mul_csa_z   = {27'd0, mul_lh_r[52:0]};
    wire  [79:0] mul_csa_s   = mul_csa_x ^ mul_csa_y ^ mul_csa_z;
    wire  [79:0] mul_csa_c   = {((mul_csa_x[78:0] & mul_csa_y[78:0]) |
                                 (mul_csa_x[78:0] & mul_csa_z[78:0]) |
                                 (mul_csa_y[78:0] & mul_csa_z[78:0])), 1'b0};
    wire  [40:0] mul_lo41    = {1'b0, mul_csa_s[39:0]} + {1'b0, mul_csa_c[39:0]};

    // Single shared 2-stage 108-bit left normalizer (subnormal in / add / pack)
    logic       [107:0] shl_s1_mant;
    logic signed [13:0] shl_s1_exp;
    logic               shl_s1_lo37_nz;

    always_comb begin
        logic [2:0] coarse;
        logic       nz4, nz20, nz36;
        coarse = 3'd0;
        nz4    = |norm_mant[4:0];
        nz20   = nz4  | (|norm_mant[20:5]);
        nz36   = nz20 | (|norm_mant[36:21]);
        if (norm_mant[107]) begin
            shl_s1_mant    = {1'b0, norm_mant[107:2], norm_mant[1] | norm_mant[0]};
            shl_s1_exp     = norm_exp + 14'sd1;
            shl_s1_lo37_nz = norm_mant[37] | nz36;
        end else begin
            if      (|norm_mant[106:91]) coarse = 3'd0;
            else if (|norm_mant[90:75])  coarse = 3'd1;
            else if (|norm_mant[74:59])  coarse = 3'd2;
            else if (|norm_mant[58:43])  coarse = 3'd3;
            else if (|norm_mant[42:27])  coarse = 3'd4;
            else if (|norm_mant[26:11])  coarse = 3'd5;
            else                         coarse = 3'd6;

            unique case (coarse)
                3'd0:    shl_s1_mant = norm_mant;
                3'd1:    shl_s1_mant = {norm_mant[91:0], 16'd0};
                3'd2:    shl_s1_mant = {norm_mant[75:0], 32'd0};
                3'd3:    shl_s1_mant = {norm_mant[59:0], 48'd0};
                3'd4:    shl_s1_mant = {norm_mant[43:0], 64'd0};
                3'd5:    shl_s1_mant = {norm_mant[27:0], 80'd0};
                default: shl_s1_mant = {norm_mant[11:0], 96'd0};
            endcase
            unique case (coarse)
                3'd0:    shl_s1_lo37_nz = nz36;
                3'd1:    shl_s1_lo37_nz = nz20;
                3'd2:    shl_s1_lo37_nz = nz4;
                default: shl_s1_lo37_nz = 1'b0;
            endcase
            shl_s1_exp = norm_exp - $signed({7'd0, coarse, 4'b0000});
        end
    end

    logic         [3:0] shl_fine_lz;
    logic       [107:0] shl_s2_mant;
    logic signed [13:0] shl_s2_exp;

    always_comb begin
        logic [107:0] shl_a;
        if      (norm_mant[106]) shl_fine_lz = 4'd0;
        else if (norm_mant[105]) shl_fine_lz = 4'd1;
        else if (norm_mant[104]) shl_fine_lz = 4'd2;
        else if (norm_mant[103]) shl_fine_lz = 4'd3;
        else if (norm_mant[102]) shl_fine_lz = 4'd4;
        else if (norm_mant[101]) shl_fine_lz = 4'd5;
        else if (norm_mant[100]) shl_fine_lz = 4'd6;
        else if (norm_mant[99])  shl_fine_lz = 4'd7;
        else if (norm_mant[98])  shl_fine_lz = 4'd8;
        else if (norm_mant[97])  shl_fine_lz = 4'd9;
        else if (norm_mant[96])  shl_fine_lz = 4'd10;
        else if (norm_mant[95])  shl_fine_lz = 4'd11;
        else if (norm_mant[94])  shl_fine_lz = 4'd12;
        else if (norm_mant[93])  shl_fine_lz = 4'd13;
        else if (norm_mant[92])  shl_fine_lz = 4'd14;
        else                     shl_fine_lz = 4'd15;

        unique case (shl_fine_lz[3:2])
            2'd0: shl_a = norm_mant;
            2'd1: shl_a = {norm_mant[103:0], 4'd0};
            2'd2: shl_a = {norm_mant[99:0],  8'd0};
            2'd3: shl_a = {norm_mant[95:0],  12'd0};
        endcase
        unique case (shl_fine_lz[1:0])
            2'd0: shl_s2_mant = shl_a;
            2'd1: shl_s2_mant = {shl_a[106:0], 1'd0};
            2'd2: shl_s2_mant = {shl_a[105:0], 2'd0};
            2'd3: shl_s2_mant = {shl_a[104:0], 3'd0};
        endcase
        shl_s2_exp = norm_exp - $signed({10'd0, shl_fine_lz});
    end

    wire shl_s2_sticky = norm_lo37_nz_r || ((norm_mant[51:37] & (15'h7FFF >> shl_fine_lz)) != 15'd0);

    // Single shared 2-stage 108-bit right shifter + sticky OR
    // (shared by FP_ALIGN0/1/2, FP_SUB_SHR1/2, and FP_CVT1/2/3 fctiw/fctiwz)
    wire signed [13:0] emin_cur       = op_single ? -14'sd126 : -14'sd1022;
    // Precompute (norm_exp - emin_cur) from pure FFs so subnormal check (shl_s2_exp < emin_cur) is a 4-bit compare
    wire signed [14:0] exp_above_emin = $signed({norm_exp[13], norm_exp}) - $signed({emin_cur[13], emin_cur});
    (* keep = 1 *) wire shl_sub_always = exp_above_emin[14];
    (* keep = 1 *) wire shl_sub_in_015 = !exp_above_emin[14] && (exp_above_emin[13:4] == 10'd0);
    (* keep = 1 *) wire shl_sub_lt_lo  = (exp_above_emin[1:0] < shl_fine_lz[1:0]);
    (* keep = 1 *) wire shl_sub_lt_4b  = (exp_above_emin[3:2] < shl_fine_lz[3:2]) ||
                                         ((exp_above_emin[3:2] == shl_fine_lz[3:2]) && shl_sub_lt_lo);
    wire                shl_is_sub_w   = shl_sub_always || (shl_sub_in_015 && shl_sub_lt_4b);

    wire               align_b_sign   = ub_r.sign ^ neg_b;
    wire       [107:0] align_p_ext    = {1'b0, prod_mant, 1'b0};
    wire       [107:0] align_b_ext    = {1'b0, ub_r.mant, 54'd0};
    wire               align_exp_ge   = align_exp_ge_r;
    (* keep = 1 *) wire align_exp_eq  = (prod_exp == ub_r.exp);
    (* keep = 1 *) wire align_lt_hi   = (prod_mant[105:86] <  ub_r.mant[52:33]);
    (* keep = 1 *) wire align_eq_hi   = (prod_mant[105:86] == ub_r.mant[52:33]);
    (* keep = 1 *) wire align_lt_mid  = (prod_mant[85:66]  <  ub_r.mant[32:13]);
    (* keep = 1 *) wire align_eq_mid  = (prod_mant[85:66]  == ub_r.mant[32:13]);
    wire               align_mant_lt  = align_lt_hi || (align_eq_hi && (align_lt_mid || (align_eq_mid && align_lo13_lt_r)));
    wire               align_mant_eq  = align_eq_hi && align_eq_mid && align_lo13_eq_r;
    wire               align_swap_eq  = align_exp_eq && align_mant_lt;
    wire               ua_ge_ub_exp_w  = (ua_r.exp >= ub_r.exp);
    wire               ua_lt_ub_lo13_w = (ua_r.mant[12:0] <  ub_r.mant[12:0]);
    wire               ua_eq_ub_lo13_w = (ua_r.mant[12:0] == ub_r.mant[12:0]);

    // Precompute subnormal right-shift amounts into sub_csh_r / sub_lo_r prior to FP_SUB_SHR1
    function automatic logic [6:0] calc_sub_shr7(input logic signed [13:0] exp_val, input logic is_sngl);
        logic       sat;
        logic [6:0] diff7;
        sat   = (exp_val <= (is_sngl ? -14'sd234 : -14'sd1130));
        diff7 = 7'd2 - exp_val[6:0]; // (-126) mod 128 == (-1022) mod 128 == 2
        return sat ? {3'd7, 4'd0} : diff7;
    endfunction

    (* keep = 1 *) wire [6:0] sub_shr7_norm_w = calc_sub_shr7(shl_s2_exp, op_single);
    wire                [6:0] sub_shr7_ub_w   = calc_sub_shr7(ub_r.exp, op_single);
    wire                [6:0] sub_shr7_ua_w   = calc_sub_shr7(ua_r.exp, op_single);
    wire                [6:0] sub_shr7_pe0_w  = calc_sub_shr7(prod_exp, op_single);
    wire                [6:0] sub_shr7_pe1_w  = calc_sub_shr7(prod_exp + 14'sd1, op_single);
    wire                [6:0] sub_shr7_de0_w  = calc_sub_shr7(div_exp, op_single);
    wire                [6:0] sub_shr7_de1_w  = calc_sub_shr7(div_exp - 14'sd1, op_single);

    logic [107:0] shr_s1_in, shr_s1_out_m;
    logic         shr_s1_out_s;
    logic   [3:0] shr_s1_out_lo;

    always_comb begin
        logic nz0, nz1, nz2, nz3, nz4, nz5, nz6;
        logic [2:0] csh;

        shr_s1_in[55:0]   = shr_is_sub_m_lo_r ? round_grs56 : add_sm_m[55:0];
        shr_s1_in[107:56] = shr_is_sub_m_hi_r ? 52'd0       : add_sm_m[107:56];
        if (shr_is_sub_ctrl_r) begin
            csh           = sub_csh_r;
            shr_s1_out_lo = sub_lo_r;
        end else begin
            csh           = shr_csh_r;
            shr_s1_out_lo = shr_lo_pre_r;
        end

        nz0 = |shr_s1_in[15:0];
        nz1 = |shr_s1_in[31:16];
        nz2 = |shr_s1_in[47:32];
        nz3 = |shr_s1_in[63:48];
        nz4 = |shr_s1_in[79:64];
        nz5 = |shr_s1_in[95:80];
        nz6 = |shr_s1_in[107:96];

        unique case (csh)
            3'd0: begin shr_s1_out_m = shr_s1_in;                     shr_s1_out_s = 1'b0; end
            3'd1: begin shr_s1_out_m = {16'd0, shr_s1_in[107:16]};    shr_s1_out_s = nz0; end
            3'd2: begin shr_s1_out_m = {32'd0, shr_s1_in[107:32]};    shr_s1_out_s = nz1 | nz0; end
            3'd3: begin shr_s1_out_m = {48'd0, shr_s1_in[107:48]};    shr_s1_out_s = nz2 | nz1 | nz0; end
            3'd4: begin shr_s1_out_m = {64'd0, shr_s1_in[107:64]};    shr_s1_out_s = nz3 | nz2 | nz1 | nz0; end
            3'd5: begin shr_s1_out_m = {80'd0, shr_s1_in[107:80]};    shr_s1_out_s = nz4 | nz3 | nz2 | nz1 | nz0; end
            3'd6: begin shr_s1_out_m = {96'd0, shr_s1_in[107:96]};    shr_s1_out_s = nz5 | nz4 | nz3 | nz2 | nz1 | nz0; end
            3'd7: begin shr_s1_out_m = 108'd0;                        shr_s1_out_s = nz6 | nz5 | nz4 | nz3 | nz2 | nz1 | nz0; end
        endcase
    end

    logic [107:0] shr_s2_y;

    always_comb begin
        logic [107:0] x2a, q2;
        logic         s2a, s2b;

        unique case (shr_lo_r[3:2])
            2'd0: begin x2a = add_sm_m;                   s2a = 1'b0; end
            2'd1: begin x2a = {4'd0,  add_sm_m[107:4]};   s2a = |add_sm_m[3:0]; end
            2'd2: begin x2a = {8'd0,  add_sm_m[107:8]};   s2a = |add_sm_m[7:0]; end
            2'd3: begin x2a = {12'd0, add_sm_m[107:12]};  s2a = |add_sm_m[11:0]; end
        endcase
        unique case (shr_lo_r[1:0])
            2'd0: begin q2 = x2a;                  s2b = 1'b0; end
            2'd1: begin q2 = {1'd0, x2a[107:1]};   s2b = x2a[0]; end
            2'd2: begin q2 = {2'd0, x2a[107:2]};   s2b = |x2a[1:0]; end
            2'd3: begin q2 = {3'd0, x2a[107:3]};   s2b = |x2a[2:0]; end
        endcase

        shr_s2_y = {q2[107:1], q2[0] | shr_s_r | s2a | s2b};
    end

    // Shared 55-bit adder across FP_MUL3, FP_ADD1, FP_ADD2, FP_ROUND1, FP_CVT2, and FP_DIV
    wire  [31:0] cvt2_int_abs32 = shr_s2_y[34:3];
    wire         cvt2_g         = shr_s2_y[2];
    wire         cvt2_r         = shr_s2_y[1];
    wire         cvt2_s         = shr_s2_y[0];
    wire         cvt2_xx        = cvt2_g | cvt2_r | cvt2_s;
    logic        cvt2_inc;
    always_comb begin
        unique case (op_rn)
            2'b00: cvt2_inc = cvt2_g && (cvt2_r || cvt2_s || cvt2_int_abs32[0]);
            2'b01: cvt2_inc = 1'b0;
            2'b10: cvt2_inc = !ub_r.sign && cvt2_xx;
            2'b11: cvt2_inc =  ub_r.sign && cvt2_xx;
        endcase
    end

    wire  [52:0] rnd1_in = op_single ? {round_grs56[55:32], 29'd0} : round_grs56[55:3];
    logic [54:0] shared_add_a, shared_add_b;
    logic        shared_add_c;
    always_comb begin
        unique case (state)
            FP_ADD2: begin
                shared_add_a = {1'b0, add_lg_m[107:54]};
                shared_add_b = {1'b0, add_sm_m[107:54]};
                shared_add_c = add_c54_r;
            end
            FP_MUL3: begin
                shared_add_a = {1'b0, add_lg_m[53:0]};
                shared_add_b = {1'b0, add_sm_m[53:0]};
                shared_add_c = mul_c40_r;
            end
            FP_ROUND1: begin
                shared_add_a = {2'b00, rnd1_in};
                shared_add_b = {2'b00, (op_single ? 53'h00_2000_0000 : 53'd0)};
                shared_add_c = ~op_single;
            end
            FP_CVT2: begin
                shared_add_a = {23'd0, (ub_r.sign ? ~cvt2_int_abs32 : cvt2_int_abs32)};
                shared_add_b = 55'd0;
                shared_add_c = ub_r.sign ^ cvt2_inc;
            end
            FP_DIV: begin
                shared_add_a = {1'b0, div_rem};
                shared_add_b = {1'b1, add_sm_m[53:0]};
                shared_add_c = 1'b1;
            end
            default: begin // FP_ADD1
                shared_add_a = {1'b0, add_lg_m[53:0]};
                shared_add_b = {1'b0, add_sm_m[53:0]};
                shared_add_c = add_is_sub_r;
            end
        endcase
    end
    wire  [54:0] shared_sum55 = shared_add_a + shared_add_b + {54'd0, shared_add_c};

    wire  [39:0] mul_hi40    = shared_sum55[39:0];
    wire [105:0] mul_mp106   = {mul_hi40, prod_mant[65:0]};
    wire  [54:0] fp_add_lo55 = shared_sum55;
    wire  [53:0] fp_add_hi54 = shared_sum55[53:0];

    // Fast operations skipping directly FP_IDLE -> FP_FINISH (fmr/fabs/fnabs/fneg/fsel/FPSCR)
    wire [5:0] in_opcd  = insn[31:26];
    wire [4:0] in_frd   = insn[25:21];
    wire [9:0] in_xo10  = insn[10:1];
    wire [4:0] in_xo5   = insn[5:1];
    wire       in_rc    = insn[0];
    wire       in_op63  = (in_opcd == 6'd63);
    wire       in_aform = (in_opcd == 6'd59) || (in_op63 && in_xo10[4]);

    wire is_fast_op = (in_op63 && !in_aform && (
        in_xo10 == 10'd38  || // mtfsb1
        in_xo10 == 10'd40  || // fneg
        in_xo10 == 10'd64  || // mcrfs
        in_xo10 == 10'd70  || // mtfsb0
        in_xo10 == 10'd72  || // fmr
        in_xo10 == 10'd134 || // mtfsfi
        in_xo10 == 10'd136 || // fnabs
        in_xo10 == 10'd264 || // fabs
        in_xo10 == 10'd583 || // mffs
        in_xo10 == 10'd711    // mtfsf
    )) || (in_op63 && in_aform && in_xo5 == 5'd23); // fsel

    fp_unpacked_t ua_in, ub_in;
    always_comb begin
        ua_in = unpack_fast_f64(fra_r);
        ub_in = unpack_fast_f64(frb_r);
    end

    logic        fast_fpr_we, fast_fpscr_we, fast_mcrfs_cr_we;
    logic [63:0] fast_fpr_val;
    logic [31:0] fast_raw_nf;
    logic  [3:0] fast_mcrfs_cr4;

    always_comb begin
        logic [2:0]  crfd, crfs;
        logic [31:0] nf, clr_mask;
        logic [3:0]  imm;
        logic [7:0]  fm;
        logic        fra_ez, fra_em, fra_fnz;
        logic        fast_is_fsel, fast_is_mffs, fast_sel_c, fast_fpr_sign;

        fast_fpr_we      = 1'b0;
        fast_fpscr_we    = 1'b0;
        fast_mcrfs_cr_we = 1'b0;
        fast_mcrfs_cr4   = 4'd0;

        fra_ez       = (fra[62:52] == 11'd0);
        fra_em       = (fra[62:52] == 11'h7FF);
        fra_fnz      = (fra[51:0]  != 52'd0);
        crfd         = insn[25:23];
        crfs         = insn[20:18];
        nf           = fpscr_in;
        clr_mask     = 32'd0;
        imm          = insn[15:12];
        fm           = insn[24:17];
        fast_is_fsel = in_op63 && in_aform && (in_xo5 == 5'd23);
        fast_is_mffs = in_op63 && !in_aform && (in_xo10 == 10'd583);
        fast_sel_c   = fast_is_fsel && !(fra_em && fra_fnz) && ((fra_ez && !fra_fnz) || !fra[63]);

        if (fast_sel_c)
            fast_fpr_sign = frc[63];
        else if (fast_is_fsel)
            fast_fpr_sign = frb[63];
        else if (in_xo10 == 10'd40)
            fast_fpr_sign = ~frb[63];
        else if (in_xo10 == 10'd136 || fast_is_mffs)
            fast_fpr_sign = 1'b1;
        else if (in_xo10 == 10'd264)
            fast_fpr_sign = 1'b0;
        else
            fast_fpr_sign = frb[63];

        fast_fpr_val = {
            fast_fpr_sign,
            fast_sel_c ? frc[62:32] : (fast_is_mffs ? 31'h7FFF_FFFF : frb[62:32]),
            fast_sel_c ? frc[31:0]  : (fast_is_mffs ? fpscr_in      : frb[31:0])
        };

        if (fast_is_fsel) begin
            fast_fpr_we = 1'b1;
        end else if (in_op63 && !in_aform) begin
            unique case (in_xo10)
                10'd40, 10'd72, 10'd136, 10'd264, 10'd583: begin // fneg/fmr/fnabs/fabs/mffs
                    fast_fpr_we = 1'b1;
                end

                10'd64: begin // mcrfs crfD, crfS
                    fast_mcrfs_cr_we = 1'b1;
                    fast_mcrfs_cr4   = fpscr_in[(7 - crfs)*4 +: 4];
                    clr_mask         = (32'hF << ((7 - crfs)*4)) & 32'h9FF8_0700;
                    nf               = fpscr_in & ~clr_mask;
                    fast_fpscr_we    = 1'b1;
                end

                10'd38, 10'd70: begin // mtfsb1 / mtfsb0 crbD
                    if (in_frd != 5'd1 && in_frd != 5'd2) begin
                        nf[31 - in_frd] = (in_xo10 == 10'd38);
                    end
                    if (in_xo10 == 10'd38 && in_frd >= 5'd3 && (31 - in_frd) >= 8 &&
                        ((32'd1 << (31 - in_frd)) & 32'h3FF8_0700) != 0 && !fpscr_in[31 - in_frd])
                        nf[31] = 1'b1;
                    fast_fpscr_we = 1'b1;
                end

                10'd134: begin // mtfsfi crfD, IMM
                    if (crfd == 3'd0) begin
                        nf[31] = imm[3];
                        nf[28] = imm[0];
                    end else begin
                        nf[(7 - crfd)*4 +: 4] = imm;
                    end
                    fast_fpscr_we = 1'b1;
                end

                10'd711: begin // mtfsf FM, frB
                    for (int f = 0; f < 8; f++) begin
                        if (fm[f]) begin
                            if (f == 7) begin
                                nf[31] = frb[31];
                                nf[28] = frb[28];
                            end else begin
                                nf[f*4 +: 4] = frb[f*4 +: 4];
                            end
                        end
                    end
                    fast_fpscr_we = 1'b1;
                end

                default: ;
            endcase
        end
        fast_raw_nf = nf;
    end

    function automatic fp_state_t op_exec_state(input fp_op_kind_t k);
        unique case (k)
            OP_FMA:            return FP_MUL1;
            OP_DIV, OP_RSQRTE: return FP_DIV_PREP;
            OP_CMP:            return FP_CMP;
            default:           return FP_CVT1; // OP_FRSP, OP_FCTIW
        endcase
    endfunction

    // Shared pre-pack datapaths for multi-cycle IEEE-754 result assembly (pure-FF inputs in FP_PACK)
    wire [10:0] pack_exp_sum = rnd_e_r[10:0] + 11'd1023;

    wire         pre_nan_from_cvt1 = (state == FP_CVT1);
    wire         pre_nan_sel_a     = !pre_nan_from_cvt1 && ua_r.is_nan;
    wire         pre_nan_sel_b     = pre_nan_from_cvt1 || (state == FP_DIV_PREP) || (do_add && ub_r.is_nan);
    wire         pre_nan_sign      = pre_nan_sel_a ? ua_r.sign        : (pre_nan_sel_b ? ub_r.sign        : uc_r.sign);
    wire [50:29] pre_nan_m_hi      = pre_nan_sel_a ? ua_r.mant[50:29] : (pre_nan_sel_b ? ub_r.mant[50:29] : uc_r.mant[50:29]);
    wire  [28:0] pre_nan_m_lo      = pre_nan_from_cvt1 ? 29'd0 :
                                     (pre_nan_sel_a ? ua_r.mant[28:0] : (pre_nan_sel_b ? ub_r.mant[28:0] : uc_r.mant[28:0]));

    always_ff @(posedge clk) begin
        if ((state == FP_MUL1) || (state == FP_DIV_PREP) || (state == FP_CVT1)) begin
            nan_sign_r <= pre_nan_sign;
            nan_mant_r <= {pre_nan_m_hi, pre_nan_m_lo};
        end
    end

    wire [10:0] fin_exp_w    = pack_from_rsqrte_r                    ? div_exp[10:0] :
                               (pack_from_round2_r && !rnd_m_norm_r) ? 11'd0         :
                                                                       pack_exp_sum;
    wire [31:0] rsqrte_m32   = rsqrte_exact_r ? 32'd0 : rsqrt_rom_q;
    wire [51:20] fin_mant_w  = pack_from_rsqrte_r ? rsqrte_m32 : rnd_m_r[51:20];

    wire [31:0] cvt_signed_w = cvt_signed_r;
    wire        fp_go        = start && (TRUST_START || is_fpu_op);
    wire        fp_go_fast   = fp_go && is_fast_op;

    // Registered output & multi-cycle IEEE-754 execution FSM
    assign busy = (state != FP_IDLE);
    (* keep = 1 *) wire fp_busy_to_idle = (state == FP_FINISH) ||
                                          ((state == FP_UNPACK2) && !unp_valid_mc_r) ||
                                          (state > FP_PACK);
    (* keep = 1 *) wire next_in_fp_idle = rst ||
                                          (in_fp_idle_r ? !fp_go
                                                        : fp_busy_to_idle);

    function automatic logic [63:0] calc_pack_res(
        input fp_pack_kind_t p_kind,
        input logic          p_sign,
        input logic    [1:0] f_mode,
        input logic          is_sngl,
        input logic          from_round2,
        input logic          n_sign,
        input logic   [50:0] n_mant,
        input logic   [10:0] f_exp,
        input logic  [51:20] f_mant,
        input logic   [19:0] r_lo20,
        input logic   [31:0] c_sgn
    );
        logic [63:0] pr;
        logic  [1:0] hi19_sel;
        logic  [2:0] lo29_sel, lo20_sel;

        unique case (p_kind)
            PACK_MAXFIN:    hi19_sel = 2'd1;
            PACK_QNAN_PROP: hi19_sel = 2'd2;
            PACK_FINITE:    hi19_sel = 2'd3;
            default:        hi19_sel = 2'd0;
        endcase

        if ((p_kind == PACK_MAXFIN && !is_sngl) || (p_kind == PACK_FCTIW && f_mode == 2'd1))
            lo29_sel = 3'd1;
        else if (p_kind == PACK_QNAN_PROP)
            lo29_sel = 3'd2;
        else if (p_kind == PACK_FINITE)
            lo29_sel = 3'd3;
        else if (p_kind == PACK_FCTIW && f_mode == 2'd3)
            lo29_sel = 3'd4;
        else
            lo29_sel = 3'd0;

        lo20_sel = (lo29_sel == 3'd3 && !from_round2) ? 3'd0 : lo29_sel;

        unique case (p_kind)
            PACK_QNAN_CAN:  pr[63] = 1'b0;
            PACK_QNAN_PROP: pr[63] = n_sign;
            PACK_FCTIW:     pr[63] = 1'b1;
            default:        pr[63] = p_sign;
        endcase

        unique case (p_kind)
            PACK_ZERO:   pr[62:52] = 11'd0;
            PACK_MAXFIN: pr[62:52] = is_sngl ? 11'd1150 : 11'h7FE;
            PACK_FINITE: pr[62:52] = f_exp;
            default:     pr[62:52] = 11'h7FF;
        endcase

        unique case (p_kind)
            PACK_ZERO, PACK_INF: pr[51] = 1'b0;
            PACK_FINITE:         pr[51] = f_mant[51];
            default:             pr[51] = 1'b1;
        endcase

        unique case (hi19_sel)
            2'd1:    pr[50:32] = 19'h7_FFFF;
            2'd2:    pr[50:32] = n_mant[50:32];
            2'd3:    pr[50:32] = f_mant[50:32];
            default: pr[50:32] = 19'd0;
        endcase

        unique case (p_kind)
            PACK_QNAN_PROP: pr[31] = n_mant[31];
            PACK_MAXFIN:    pr[31] = 1'b1;
            PACK_FINITE:    pr[31] = f_mant[31];
            PACK_FCTIW:     pr[31] = (f_mode == 2'd2) ? 1'b1 :
                                     ((f_mode == 2'd3) ? c_sgn[31] : 1'b0);
            default:        pr[31] = 1'b0;
        endcase

        if (p_kind == PACK_MAXFIN || (p_kind == PACK_FCTIW && f_mode == 2'd1))
            pr[30:29] = 2'b11;
        else if (p_kind == PACK_QNAN_PROP)
            pr[30:29] = n_mant[30:29];
        else if (p_kind == PACK_FINITE)
            pr[30:29] = f_mant[30:29];
        else if (p_kind == PACK_FCTIW && f_mode == 2'd3)
            pr[30:29] = c_sgn[30:29];
        else
            pr[30:29] = 2'b00;

        unique case (lo29_sel)
            3'd1:    pr[28:20] = 9'h1FF;
            3'd2:    pr[28:20] = n_mant[28:20];
            3'd3:    pr[28:20] = f_mant[28:20];
            3'd4:    pr[28:20] = c_sgn[28:20];
            default: pr[28:20] = 9'd0;
        endcase

        unique case (lo20_sel)
            3'd1:    pr[19:0] = 20'hF_FFFF;
            3'd2:    pr[19:0] = n_mant[19:0];
            3'd3:    pr[19:0] = r_lo20;
            3'd4:    pr[19:0] = c_sgn[19:0];
            default: pr[19:0] = 20'd0;
        endcase
        return pr;
    endfunction

    (* keep = 1 *) wire [107:0] norm_mant_next = (state == FP_NORM1) ? shl_s1_mant : norm_mant_non_s1;

    always_comb begin
        logic a_sub_c, b_sub_c;
        logic signed [13:0] emax_c;
        norm_mant_non_s1 = norm_mant;
        a_sub_c  = ua_r.is_subnorm && unp_use_a_sub_r;
        b_sub_c  = ub_r.is_subnorm && unp_use_b_sub_r;
        emax_c   = op_single ? 14'sd127 : 14'sd1023;
        unique case (state)
            FP_UNPACK2: begin
                norm_mant_non_s1 = a_sub_c ? {2'b00, ua_r.mant[51:0], 54'd0} :
                                   b_sub_c ? {2'b00, ub_r.mant[51:0], 54'd0} :
                                             {2'b00, uc_r.mant[51:0], 54'd0};
            end
            FP_NORM2: begin
                if (norm_mode == NORM_SUB_IN) begin
                    if (subnorm_sel == 2'd0) begin
                        if (ub_r.is_subnorm)
                            norm_mant_non_s1 = {2'b00, ub_r.mant[51:0], 54'd0};
                        else if (uc_r.is_subnorm)
                            norm_mant_non_s1 = {2'b00, uc_r.mant[51:0], 54'd0};
                    end else if (subnorm_sel == 2'd1) begin
                        if (uc_r.is_subnorm)
                            norm_mant_non_s1 = {2'b00, uc_r.mant[51:0], 54'd0};
                    end
                end
            end
            FP_ADD1: begin
                norm_mant_non_s1[53:0] = fp_add_lo55[53:0];
            end
            FP_ADD2: begin
                norm_mant_non_s1[107:54] = fp_add_hi54;
            end
            FP_ROUND2: begin
                if (!rnd_zero_r && !(rnd_e_r > emax_c) && !rnd_m_zero_r && !rnd_m_norm_r && op_single)
                    norm_mant_non_s1 = {1'b0, rnd_m_r, 54'd0};
            end
            default: ;
        endcase
    end

    always_ff @(posedge clk) begin
        norm_mant <= norm_mant_next;
    end

    always_ff @(posedge clk) begin
        logic          commit_mc;
        logic          go_sub_shr1;
        logic          rnd_grs_we;
        (* syn_encoding = "user" *) logic    [2:0] rnd_grs_sel;
        (* syn_encoding = "user" *) fp_pack_kind_t pack_kind;
        logic          pack_sign;
        logic          pack_subn;
        logic    [1:0] fctiw_mode;
        logic   [31:0] commit_nf;
        logic    [3:0] cmp_cr4_val;

        valid       <= 1'b0;
        commit_mc    = 1'b0;
        go_sub_shr1  = 1'b0;
        rnd_grs_we   = 1'b0;
        rnd_grs_sel  = 3'd0;
        pack_kind    = PACK_ZERO;
        pack_sign    = 1'b0;
        pack_subn    = 1'b0;
        fctiw_mode   = 2'd0;
        commit_nf    = fpscr_r;
        cmp_cr4_val  = 4'd0;

        state <= state;
        unique case (state)
            FP_IDLE: ;

            FP_UNPACK1: begin
                fp_op_kind_t nkind;
                logic        nmul, nadd, nnegb, nnego, nsingle;
                logic  [1:0] nrn;
                logic        nvalid_mc, na_one, nuse_a, nuse_b, nuse_c;
                logic        uc_ez;

                nkind     = OP_FMA;
                nmul      = 1'b0;
                nadd      = 1'b0;
                nnegb     = 1'b0;
                nnego     = 1'b0;
                nsingle   = is_op59;
                nrn       = fpscr_r[1:0];
                nvalid_mc = 1'b1;
                na_one    = 1'b0;
                nuse_a    = 1'b1;
                nuse_b    = 1'b1;
                nuse_c    = 1'b1;

                if (is_op63 && !is_aform && (xo10 == 10'd0 || xo10 == 10'd32)) begin
                    // fcmpu (0) / fcmpo (32)
                    nkind  = OP_CMP;
                    nuse_a = 1'b0;
                    nuse_b = 1'b0;
                    nuse_c = 1'b0;
                end else if (is_op63 && !is_aform && xo10 == 10'd12) begin
                    // frsp[.] frD, frB
                    nkind   = OP_FRSP;
                    nsingle = 1'b1;
                    nuse_a  = 1'b0;
                    nuse_c  = 1'b0;
                end else if (is_op63 && !is_aform && (xo10 == 10'd14 || xo10 == 10'd15)) begin
                    // fctiw[.] / fctiwz[.] frD, frB
                    nkind  = OP_FCTIW;
                    if (xo10 == 10'd15) nrn = 2'b01;
                    nuse_a = 1'b0;
                    nuse_c = 1'b0;
                end else if (is_aform && (xo5 == 5'd18 || xo5 == 5'd24 || xo5 == 5'd26)) begin
                    // fdiv[s] (18), fres (24), frsqrte (26)
                    nkind  = (xo5 == 5'd26) ? OP_RSQRTE : OP_DIV;
                    na_one = (xo5 != 5'd18);
                    nuse_a = (xo5 == 5'd18);
                    nuse_c = 1'b0;
                end else if (is_aform) begin
                    nkind = OP_FMA;
                    unique case (xo5)
                        5'd21: begin nmul = 1'b0; nadd = 1'b1; nnegb = 1'b0; nnego = 1'b0; end // fadd
                        5'd20: begin nmul = 1'b0; nadd = 1'b1; nnegb = 1'b1; nnego = 1'b0; end // fsub
                        5'd25: begin nmul = 1'b1; nadd = 1'b0; nnegb = 1'b0; nnego = 1'b0; end // fmul
                        5'd28: begin nmul = 1'b1; nadd = 1'b1; nnegb = 1'b1; nnego = 1'b0; end // fmsub
                        5'd29: begin nmul = 1'b1; nadd = 1'b1; nnegb = 1'b0; nnego = 1'b0; end // fmadd
                        5'd30: begin nmul = 1'b1; nadd = 1'b1; nnegb = 1'b1; nnego = 1'b1; end // fnmsub
                        default: begin nmul = 1'b1; nadd = 1'b1; nnegb = 1'b0; nnego = 1'b1; end // fnmadd (31)
                    endcase
                    nuse_b = nadd;
                    nuse_c = nmul;
                end else begin
                    nvalid_mc = 1'b0;
                    nuse_a    = 1'b0;
                    nuse_b    = 1'b0;
                    nuse_c    = 1'b0;
                end

                uc_ez             = (frc_r[62:52] == 11'd0);
                ua_r              <= ua_in;
                ub_r              <= ub_in;
                uc_r.sign         <= frc_r[63];
                uc_r.is_zero      <= 1'b0;
                uc_r.is_subnorm   <= 1'b0;
                uc_r.is_inf       <= 1'b0;
                uc_r.is_nan       <= 1'b0;
                uc_r.is_snan      <= 1'b0;
                uc_r.exp          <= uc_ez ? -14'sd1022 : ($signed({3'b000, frc_r[62:52]}) - 14'sd1023);
                uc_r.mant         <= {~uc_ez, frc_r[51:0]};
                uc_exp_zero_r     <= uc_ez;
                uc_exp_max_r      <= (frc_r[62:52] == 11'h7FF);
                uc_fhi_nz_r       <= (frc_r[51:26] != 26'd0);
                uc_flo_nz_r       <= (frc_r[25:0]  != 26'd0);
                op_kind           <= nkind;
                do_mul            <= nmul;
                do_add            <= nadd;
                neg_b             <= nnegb;
                neg_out           <= nnego;
                op_single         <= nsingle;
                op_rn             <= nrn;
                unp_valid_mc_r    <= nvalid_mc;
                unp_a_force_one_r <= na_one;
                unp_use_a_sub_r   <= nuse_a;
                unp_use_b_sub_r   <= nuse_b;
                unp_use_c_sub_r   <= nuse_c;
                state             <= FP_UNPACK2;
            end

            FP_UNPACK2: begin
                logic       a_sub, b_sub, c_sub, uc_fnz;
                logic       cvt_sat_in;
                logic [6:0] cvt_d7_in;

                uc_fnz     = uc_fhi_nz_r || uc_flo_nz_r;
                a_sub      = ua_r.is_subnorm && unp_use_a_sub_r;
                b_sub      = ub_r.is_subnorm && unp_use_b_sub_r;
                c_sub      = uc_exp_zero_r && uc_fnz && unp_use_c_sub_r;
                cvt_sat_in = (ub_r.exp <= -14'sd56);
                cvt_d7_in  = 7'd52 - ub_r.exp[6:0];

                if (unp_a_force_one_r)
                    ua_r <= FP_ONE;
                else
                    ua_r.is_subnorm <= a_sub;
                ub_r.is_subnorm <= b_sub;
                uc_r.is_zero    <= uc_exp_zero_r && !uc_fnz;
                uc_r.is_subnorm <= c_sub;
                uc_r.is_inf     <= uc_exp_max_r && !uc_fnz;
                uc_r.is_nan     <= uc_exp_max_r && uc_fnz;
                uc_r.is_snan    <= uc_exp_max_r && uc_fnz && !uc_r.mant[51];

                add_sm_m          <= {52'd0, ub_r.mant, 3'b000};
                prod_exp          <= ua_r.exp;
                prod_mant[105:53] <= ua_r.mant;
                align_exp_ge_r    <= ua_ge_ub_exp_w;
                align_lo13_lt_r   <= ua_lt_ub_lo13_w;
                align_lo13_eq_r   <= ua_eq_ub_lo13_w;
                ub_m_hi31_z_r     <= (ub_r.mant[51:21] == 31'd0);
                ub_m_lo21_z_r  <= (ub_r.mant[20:0] == 21'd0);
                cvt_exp_ge31_r <= (ub_r.exp >= 14'sd31);
                cvt_exp_eq31_r <= (ub_r.exp == 14'sd31);
                subnorm_sel    <= a_sub ? 2'd0 : (b_sub ? 2'd1 : 2'd2);
                norm_mode      <= NORM_SUB_IN;
                norm_exp       <= -14'sd1022;
                shr_csh_r      <= cvt_sat_in ? 3'd7 : cvt_d7_in[6:4];
                shr_lo_pre_r   <= cvt_sat_in ? 4'd0 : cvt_d7_in[3:0];

                if (!unp_valid_mc_r) begin
                    valid        <= 1'b1;
                    fpr_we       <= 1'b0;
                    fpscr_we     <= 1'b0;
                    cr_we        <= 1'b0;
                    state        <= FP_IDLE;
                    in_fp_idle_r <= 1'b1;
                end else if (a_sub || b_sub || c_sub) begin
                    state    <= FP_NORM1;
                end else begin
                    state    <= op_exec_state(op_kind);
                end
            end

            FP_NORM1: begin
                norm_exp       <= shl_s1_exp;
                norm_lo37_nz_r <= shl_s1_lo37_nz;
                state          <= FP_NORM2;
            end

            FP_NORM2: begin
                unique case (norm_mode)
                    NORM_SUB_IN: begin
                        unique case (subnorm_sel)
                            2'd0: begin
                                ua_r.mant       <= shl_s2_mant[106:54];
                                ua_r.exp        <= shl_s2_exp;
                                ua_r.is_subnorm <= 1'b0;
                                if (ub_r.is_subnorm) begin
                                    subnorm_sel <= 2'd1;
                                    norm_exp    <= -14'sd1022;
                                    state       <= FP_NORM1;
                                end else if (uc_r.is_subnorm) begin
                                    subnorm_sel <= 2'd2;
                                    norm_exp    <= -14'sd1022;
                                    state       <= FP_NORM1;
                                end else begin
                                    state <= op_exec_state(op_kind);
                                end
                            end
                            2'd1: begin
                                ub_r.mant       <= shl_s2_mant[106:54];
                                ub_r.exp        <= shl_s2_exp;
                                ub_r.is_subnorm <= 1'b0;
                                cvt_exp_ge31_r  <= 1'b0;
                                cvt_exp_eq31_r  <= 1'b0;
                                if (uc_r.is_subnorm) begin
                                    subnorm_sel <= 2'd2;
                                    norm_exp    <= -14'sd1022;
                                    state       <= FP_NORM1;
                                end else begin
                                    if (op_kind == OP_FRSP || op_kind == OP_FCTIW) begin
                                        shr_csh_r    <= 3'd7;
                                        shr_lo_pre_r <= 4'd0;
                                        add_sm_m     <= {52'd0, shl_s2_mant[106:54], 3'b000};
                                    end
                                    state <= op_exec_state(op_kind);
                                end
                            end
                            default: begin
                                uc_r.mant       <= shl_s2_mant[106:54];
                                uc_r.exp        <= shl_s2_exp;
                                uc_r.is_subnorm <= 1'b0;
                                state           <= op_exec_state(op_kind);
                            end
                        endcase
                    end

                    NORM_SNGL_PACK: begin
                        // Stage normalized single-precision subnormal into FP_ROUND2 to decouple shl_s2 from packer
                        rnd_e_r      <= shl_s2_exp;
                        rnd_m_r      <= {1'b1, shl_s2_mant[105:84], 30'd0};
                        rnd_m_norm_r <= 1'b1;
                        state        <= FP_ROUND2;
                    end

                    default: begin // NORM_ADD
                        go_sub_shr1           = shl_is_sub_w;
                        round_exp            <= shl_s2_exp;
                        {sub_csh_r, sub_lo_r} <= sub_shr7_norm_w;
                        rnd_grs_we            = 1'b1;
                        rnd_grs_sel           = 3'd3;
                        round_was_tiny       <= 1'b0;
                        state                <= go_sub_shr1 ? FP_SUB_SHR1 : FP_ROUND1;
                    end
                endcase
            end

            FP_MUL1: begin
                // Special cases + Cycle 1 of registered 27x27 DSP partial products
                if (ua_r.is_nan || (do_mul && uc_r.is_nan) || (do_add && ub_r.is_nan)) begin
                    if (ua_r.is_snan || (do_mul && uc_r.is_snan) || (do_add && ub_r.is_snan))
                        commit_nf[24] = 1'b1; // VXSNAN
                    pack_kind = PACK_QNAN_PROP;
                    commit_mc = 1'b1;
                    state    <= FP_PACK;
                end else if (do_mul && ((ua_r.is_inf && uc_r.is_zero) || (ua_r.is_zero && uc_r.is_inf))) begin
                    commit_nf[20] = 1'b1; // VXIMZ (Inf * 0)
                    pack_kind     = PACK_QNAN_CAN;
                    commit_mc     = 1'b1;
                    state        <= FP_PACK;
                end else begin
                    logic p_is_inf, p_is_zero, p_sign, b_sign;
                    p_sign    = do_mul ? (ua_r.sign ^ uc_r.sign) : ua_r.sign;
                    p_is_inf  = do_mul ? (ua_r.is_inf || uc_r.is_inf) : ua_r.is_inf;
                    p_is_zero = do_mul ? (ua_r.is_zero || uc_r.is_zero) : ua_r.is_zero;
                    b_sign    = ub_r.sign ^ neg_b;

                    if (!do_add) begin
                        if (p_is_inf || p_is_zero) begin
                            pack_kind = p_is_inf ? PACK_INF : PACK_ZERO;
                            pack_sign = p_sign;
                            commit_mc = 1'b1;
                            state    <= FP_PACK;
                        end else begin
                            prod_sign <= p_sign;
                            state     <= FP_MUL2;
                        end
                    end else begin
                        if (p_is_inf && ub_r.is_inf && (p_sign != b_sign)) begin
                            commit_nf[23] = 1'b1; // VXISI (Inf - Inf)
                            pack_kind     = PACK_QNAN_CAN;
                            commit_mc     = 1'b1;
                            state        <= FP_PACK;
                        end else if (p_is_inf || ub_r.is_inf) begin
                            pack_kind = PACK_INF;
                            pack_sign = (p_is_inf ? p_sign : b_sign) ^ neg_out;
                            commit_mc = 1'b1;
                            state    <= FP_PACK;
                        end else if (p_is_zero && ub_r.is_zero) begin
                            pack_kind = PACK_ZERO;
                            pack_sign = ((p_sign == b_sign) ? p_sign : (op_rn == 2'b11)) ^ neg_out;
                            commit_mc = 1'b1;
                            state    <= FP_PACK;
                        end else if (p_is_zero) begin
                            go_sub_shr1           = (ub_r.exp < emin_cur);
                            norm_sign            <= b_sign ^ neg_out;
                            round_exp            <= ub_r.exp;
                            {sub_csh_r, sub_lo_r} <= sub_shr7_ub_w;
                            rnd_grs_we            = 1'b1;
                            rnd_grs_sel           = 3'd1;
                            round_was_tiny       <= 1'b0;
                            state                <= go_sub_shr1 ? FP_SUB_SHR1 : FP_ROUND1;
                        end else if (ub_r.is_zero && !do_mul) begin
                            go_sub_shr1           = (ua_r.exp < emin_cur);
                            norm_sign            <= p_sign ^ neg_out;
                            round_exp            <= ua_r.exp;
                            {sub_csh_r, sub_lo_r} <= sub_shr7_ua_w;
                            rnd_grs_we            = 1'b1;
                            rnd_grs_sel           = 3'd2;
                            round_was_tiny       <= 1'b0;
                            state                <= go_sub_shr1 ? FP_SUB_SHR1 : FP_ROUND1;
                        end else if (do_mul) begin
                            prod_sign <= p_sign;
                            state     <= FP_MUL2;
                        end else begin
                            prod_sign       <= p_sign;
                            prod_exp        <= ua_r.exp;
                            prod_mant       <= {ua_r.mant, 53'd0};
                            align_lo13_lt_r <= ua_lt_ub_lo13_w;
                            align_exp_ge_r  <= ua_ge_ub_exp_w;
                            state           <= FP_ALIGN0;
                        end
                    end
                end
            end

            FP_MUL2: begin
                // Cycle 2: 80-bit 3:2 CSA + 40-bit low sum (upper CSA muxed into add_lg_m/add_sm_m after endcase)
                prod_mant[65:0] <= {mul_lo41[39:0], mul_ll_r[25:0]};
                mul_c40_r       <= mul_lo41[40];
                mul_lo50_nz_r   <= (|mul_lo41[23:0]) | (|mul_ll_r[25:0]);
                prod_exp        <= ua_r.exp + uc_r.exp;
                state           <= FP_MUL3;
            end

            FP_MUL3: begin
                // Cycle 3: 40-bit high sum + 1-bit product normalization
                logic signed [13:0] re;
                logic               is_tiny;
                logic         [6:0] sub_sh7;

                if (!do_add || ub_r.is_zero) begin
                    norm_sign <= do_add ? (prod_sign ^ neg_out) : prod_sign;
                    if (mul_mp106[105]) begin
                        re      = prod_exp + 14'sd1;
                        is_tiny = ((prod_exp + 14'sd1) < emin_cur);
                        sub_sh7 = sub_shr7_pe1_w;
                    end else begin
                        re      = prod_exp;
                        is_tiny = (prod_exp < emin_cur);
                        sub_sh7 = sub_shr7_pe0_w;
                    end
                    go_sub_shr1           = is_tiny;
                    round_exp            <= re;
                    {sub_csh_r, sub_lo_r} <= sub_sh7;
                    rnd_grs_we            = 1'b1;
                    rnd_grs_sel           = 3'd4;
                    round_was_tiny       <= 1'b0;
                    state                <= go_sub_shr1 ? FP_SUB_SHR1 : FP_ROUND1;
                end else begin
                    logic lo13_lt0, lo13_lt1;
                    lo13_lt0 = (prod_mant[65:53] < ub_r.mant[12:0]);
                    lo13_lt1 = (prod_mant[64:52] < ub_r.mant[12:0]);
                    if (mul_mp106[105]) begin
                        prod_exp        <= prod_exp + 14'sd1;
                        prod_mant       <= mul_mp106;
                        align_lo13_lt_r <= lo13_lt0;
                        align_exp_ge_r  <= ((prod_exp + 14'sd1) >= ub_r.exp);
                    end else begin
                        prod_mant       <= {mul_mp106[104:0], 1'b0};
                        align_lo13_lt_r <= lo13_lt1;
                        align_exp_ge_r  <= (prod_exp >= ub_r.exp);
                    end
                    state <= FP_ALIGN0;
                end
            end

            FP_ALIGN0: begin
                logic signed [13:0] lg_exp_c, sm_exp_c;
                logic        [13:0] aln_diff;
                logic               aln_sat_c, aln_p_ge_b, aln_is_sub;
                logic       [107:0] sm_raw_c, sm_fast_c;

                lg_exp_c   = align_exp_ge ? prod_exp : ub_r.exp;
                sm_exp_c   = align_exp_ge ? ub_r.exp : prod_exp;
                aln_diff   = $unsigned(lg_exp_c - sm_exp_c);
                aln_sat_c  = (|aln_diff[13:7]) ||
                             (aln_diff[6] && aln_diff[5] && (aln_diff[4] || (aln_diff[3] && aln_diff[2])));
                aln_p_ge_b = align_exp_ge && !align_swap_eq;
                aln_is_sub = (prod_sign != align_b_sign);
                sm_raw_c   = aln_p_ge_b ? align_b_ext : align_p_ext;
                sm_fast_c  = aln_sat_c  ? 108'd1      : sm_raw_c;

                add_lg_exp   <= lg_exp_c;
                add_lg_sign  <= aln_p_ge_b ? prod_sign    : align_b_sign;
                add_sm_sign  <= aln_p_ge_b ? align_b_sign : prod_sign;
                add_lg_m     <= aln_p_ge_b ? align_p_ext  : align_b_ext;
                add_is_sub_r <= aln_is_sub;
                shr_csh_r    <= aln_sat_c ? 3'd7 : aln_diff[6:4];
                shr_lo_pre_r <= aln_sat_c ? 4'd0 : aln_diff[3:0];

                if (align_exp_eq || aln_sat_c) begin
                    add_sm_m <= aln_is_sub ? ~sm_fast_c : sm_fast_c;
                    state    <= FP_ADD1;
                end else begin
                    add_sm_m <= sm_raw_c;
                    state    <= FP_ALIGN1;
                end
            end

            FP_ALIGN1: begin
                add_sm_m <= shr_s1_out_m;
                shr_s_r  <= shr_s1_out_s;
                shr_lo_r <= shr_s1_out_lo;
                state    <= FP_ALIGN2;
            end

            FP_ALIGN2: begin
                add_sm_m <= add_is_sub_r ? ~shr_s2_y : shr_s2_y;
                state    <= FP_ADD1;
            end

            FP_ADD1: begin
                add_c54_r       <= fp_add_lo55[54];
                add_lo_nz_r     <= (add_lg_m[53:0] != ~add_sm_m[53:0]);
                add_hi_cancel_r <= add_is_sub_r && (add_lg_m[107:54] == ~add_sm_m[107:54]);
                state           <= FP_ADD2;
            end

            FP_ADD2: begin
                // Pre-registered add_hi_cancel_r decouples 54-bit adder carry chain from zero check
                norm_exp          <= add_lg_exp;
                norm_mode         <= NORM_ADD;
                round_exp         <= 14'sd0;
                rnd_grs_we         = 1'b1;
                rnd_grs_sel        = 3'd0;
                round_was_tiny    <= 1'b0;
                if (add_hi_cancel_r && !add_lo_nz_r) begin
                    norm_sign <= (op_rn == 2'b11) ^ neg_out;
                    state     <= FP_ROUND1;
                end else begin
                    norm_sign <= add_lg_sign ^ neg_out;
                    state     <= FP_NORM1;
                end
            end

            FP_SUB_SHR1: begin
                add_sm_m       <= shr_s1_out_m;
                shr_s_r        <= shr_s1_out_s;
                shr_lo_r       <= shr_s1_out_lo;
                round_exp      <= emin_cur;
                round_was_tiny <= 1'b1;
                state          <= FP_SUB_SHR2;
            end

            FP_SUB_SHR2: begin
                rnd_grs_we  = 1'b1;
                rnd_grs_sel = 3'd5;
                state      <= FP_ROUND1;
            end

            FP_ROUND1: begin
                logic signed [13:0] e_post;
                logic        [52:0] rnd_sum53, m_post;
                logic               rnd_all_ones, rnd_frac_ones, rnd_ovf_hi, m_post_zero, m_post_norm;
                logic               lsb, g, r_b, s_b, xx, inc;

                if (op_single) begin
                    lsb = round_grs56[32];
                    g   = round_grs56[31];
                    r_b = round_grs56[30];
                    s_b = |(round_grs56[29:0]);
                end else begin
                    lsb = round_grs56[3];
                    g   = round_grs56[2];
                    r_b = round_grs56[1];
                    s_b = round_grs56[0];
                end
                xx = g | r_b | s_b;
                unique case (op_rn)
                    2'b00: inc = g && (r_b || s_b || lsb);
                    2'b01: inc = 1'b0;
                    2'b10: inc = !norm_sign && xx;
                    2'b11: inc =  norm_sign && xx;
                endcase

                rnd_sum53     = inc ? shared_sum55[52:0] : rnd1_in;
                rnd_all_ones  = op_single ? (&round_grs56[55:32]) : (&round_grs56[55:3]);
                rnd_frac_ones = op_single ? (&round_grs56[54:32]) : (&round_grs56[54:3]);
                rnd_ovf_hi    = inc && rnd_all_ones;
                m_post        = rnd_ovf_hi ? {1'b1, 52'd0} : rnd_sum53;
                e_post        = rnd_ovf_hi ? (round_exp + 14'sd1) : round_exp;
                m_post_zero   = !inc && (rnd1_in == 53'd0);
                m_post_norm   = round_grs56[55] || (inc && rnd_frac_ones);

                rnd_zero_r   <= (round_grs56 == 56'd0);
                rnd_m_r      <= m_post;
                rnd_e_r      <= e_post;
                rnd_m_zero_r <= m_post_zero;
                rnd_m_norm_r <= m_post_norm;
                saved_ux     <= round_was_tiny && xx;
                saved_xx     <= xx;
                saved_inc    <= inc;
                state        <= FP_ROUND2;
            end

            FP_ROUND2: begin
                logic signed [13:0] emax;
                emax = op_single ? 14'sd127 : 14'sd1023;

                if (rnd_zero_r) begin
                    pack_kind = PACK_ZERO;
                    pack_sign = norm_sign;
                    commit_mc = 1'b1;
                    state    <= FP_PACK;
                end else if (rnd_e_r > emax) begin
                    pack_kind     = (op_rn == 2'b01 || (op_rn == 2'b10 && norm_sign) || (op_rn == 2'b11 && !norm_sign))
                                    ? PACK_MAXFIN : PACK_INF;
                    pack_sign     = norm_sign;
                    commit_nf[28] = 1'b1; // OX
                    if (saved_ux) commit_nf[27] = 1'b1; // UX
                    commit_nf[25] = 1'b1; // XX
                    commit_nf[17] = saved_inc; // FR
                    commit_mc     = 1'b1;
                    state        <= FP_PACK;
                end else if (rnd_m_zero_r) begin
                    pack_kind = PACK_ZERO;
                    pack_sign = norm_sign;
                    if (saved_ux) commit_nf[27] = 1'b1;
                    if (saved_xx) commit_nf[25] = 1'b1;
                    commit_nf[17] = saved_inc;
                    commit_mc     = 1'b1;
                    state        <= FP_PACK;
                end else if (!rnd_m_norm_r && op_single) begin
                    // Normalize single-precision subnormal into double container via shared left shifter
                    norm_mode <= NORM_SNGL_PACK;
                    norm_exp  <= rnd_e_r;
                    state     <= FP_NORM1;
                end else begin
                    pack_kind = PACK_FINITE;
                    pack_sign = norm_sign;
                    pack_subn = !rnd_m_norm_r;
                    if (saved_ux) commit_nf[27] = 1'b1;
                    if (saved_xx) commit_nf[25] = 1'b1;
                    commit_nf[17] = saved_inc;
                    commit_mc     = 1'b1;
                    state        <= FP_PACK;
                end
            end

            FP_DIV_PREP: begin
                // Special cases for fdiv[s] / fres / frsqrte + seed Radix-2 divider (and M10K LUT read)
                logic s;
                s = ua_r.sign ^ ub_r.sign;

                if (ua_r.is_nan || ub_r.is_nan) begin
                    if (ua_r.is_snan || ub_r.is_snan) commit_nf[24] = 1'b1;
                    pack_kind = PACK_QNAN_PROP;
                    commit_mc = 1'b1;
                    state    <= FP_PACK;
                end else if (op_kind == OP_RSQRTE && ub_r.sign && !ub_r.is_zero) begin
                    commit_nf[9] = 1'b1; // VXSQRT
                    pack_kind    = PACK_QNAN_CAN;
                    commit_mc    = 1'b1;
                    state       <= FP_PACK;
                end else if (ua_r.is_inf && ub_r.is_inf) begin
                    commit_nf[22] = 1'b1; // VXIDI
                    pack_kind     = PACK_QNAN_CAN;
                    commit_mc     = 1'b1;
                    state        <= FP_PACK;
                end else if (ua_r.is_zero && ub_r.is_zero) begin
                    commit_nf[21] = 1'b1; // VXZDZ
                    pack_kind     = PACK_QNAN_CAN;
                    commit_mc     = 1'b1;
                    state        <= FP_PACK;
                end else if (ub_r.is_zero) begin
                    commit_nf[26] = 1'b1; // ZX
                    pack_kind     = PACK_INF;
                    pack_sign     = s;
                    commit_mc     = 1'b1;
                    state        <= FP_PACK;
                end else if (ua_r.is_inf || ub_r.is_inf || ua_r.is_zero) begin
                    pack_kind = (ua_r.is_inf && !ub_r.is_inf) ? PACK_INF : PACK_ZERO;
                    pack_sign = s;
                    commit_mc = 1'b1;
                    state    <= FP_PACK;
                end else if (op_kind == OP_RSQRTE) begin
                    logic exact_p4;
                    exact_p4        = !ub_r.exp[0] && (ub_r.mant[51:0] == 52'd0);
                    rsqrte_exact_r <= exact_p4;
                    div_exp        <= (exact_p4 ? 14'sd1023 : 14'sd1022) - (ub_r.exp >>> 1);
                    state          <= FP_RSQRTE;
                end else begin
                    div_sign        <= s;
                    div_exp         <= ua_r.exp - ub_r.exp;
                    div_rem         <= {1'b0, ua_r.mant};
                    add_sm_m[53:0]  <= {1'b1, ~ub_r.mant};
                    div_q           <= 55'd0;
                    div_cnt         <= 6'd55;
                    state           <= FP_DIV;
                end
            end

            FP_DIV: begin
                // 55-cycle Radix-2 restoring divider sharing shared_sum55
                logic [53:0] rem_sub;
                logic        q_bit;

                if (!shared_sum55[54]) begin
                    q_bit   = 1'b1;
                    rem_sub = shared_sum55[53:0];
                end else begin
                    q_bit   = 1'b0;
                    rem_sub = div_rem;
                end

                div_q   <= {div_q[53:0], q_bit};
                div_cnt <= div_cnt - 6'd1;

                if (div_cnt == 6'd1) begin
                    div_rem <= rem_sub;
                    state   <= FP_DIV_END;
                end else begin
                    div_rem <= {rem_sub[52:0], 1'b0};
                    state   <= FP_DIV;
                end
            end

            FP_DIV_END: begin
                logic signed [13:0] next_re;
                norm_sign             <= div_sign;
                next_re                = div_q[54] ? div_exp : (div_exp - 14'sd1);
                go_sub_shr1            = (next_re < emin_cur);
                round_exp             <= next_re;
                {sub_csh_r, sub_lo_r} <= div_q[54] ? sub_shr7_de0_w
                                                   : sub_shr7_de1_w;
                rnd_grs_we             = 1'b1;
                rnd_grs_sel            = 3'd6;
                round_was_tiny        <= 1'b0;
                state                 <= go_sub_shr1 ? FP_SUB_SHR1 : FP_ROUND1;
            end

            FP_RSQRTE: begin
                // Commit frsqrte from synchronous M10K 128x32 LUT (exact on even-exp powers of 4)
                pack_kind = PACK_FINITE;
                pack_sign = 1'b0;
                pack_subn = 1'b0;
                commit_mc = 1'b1;
                state    <= FP_PACK;
            end

            FP_CVT1: begin
                // Decouple right-shifter stage-1 register clock enables from special-case checks
                add_sm_m <= shr_s1_out_m;
                shr_s_r  <= shr_s1_out_s;
                shr_lo_r <= shr_s1_out_lo;
                if (op_kind == OP_FRSP) begin
                    if (ub_r.is_nan) begin
                        if (ub_r.is_snan) commit_nf[24] = 1'b1;
                        pack_kind = PACK_QNAN_PROP;
                        commit_mc = 1'b1;
                        state    <= FP_PACK;
                    end else if (ub_r.is_inf || ub_r.is_zero) begin
                        pack_kind = ub_r.is_inf ? PACK_INF : PACK_ZERO;
                        pack_sign = ub_r.sign;
                        commit_mc = 1'b1;
                        state    <= FP_PACK;
                    end else begin
                        go_sub_shr1           = (ub_r.exp < -14'sd126);
                        norm_sign            <= ub_r.sign;
                        round_exp            <= ub_r.exp;
                        {sub_csh_r, sub_lo_r} <= sub_shr7_ub_w;
                        rnd_grs_we            = 1'b1;
                        rnd_grs_sel           = 3'd1;
                        round_was_tiny       <= 1'b0;
                        state                <= go_sub_shr1 ? FP_SUB_SHR1 : FP_ROUND1;
                    end
                end else begin
                    // OP_FCTIW (fctiw / fctiwz)
                    if (ub_r.is_nan || ub_r.is_inf || cvt_exp_ge31_r) begin
                        logic is_exact_min;
                        is_exact_min = (!ub_r.is_nan && !ub_r.is_inf && ub_r.sign &&
                                        cvt_exp_eq31_r && ub_m_hi31_z_r &&
                                        (ub_m_lo21_z_r || op_rn == 2'b01 || op_rn == 2'b10));
                        if (is_exact_min) begin
                            if (!ub_m_lo21_z_r) commit_nf[25] = 1'b1; // XX
                            fctiw_mode = 2'd2;
                        end else begin
                            if (ub_r.is_snan) commit_nf[24] = 1'b1;
                            commit_nf[8] = 1'b1; // VXCVI
                            fctiw_mode   = (ub_r.is_nan || ub_r.sign) ? 2'd2 : 2'd1;
                        end
                        pack_kind = PACK_FCTIW;
                        commit_mc = 1'b1;
                        state    <= FP_PACK;
                    end else if (ub_r.is_zero) begin
                        pack_kind  = PACK_FCTIW;
                        fctiw_mode = 2'd0;
                        commit_mc  = 1'b1;
                        state     <= FP_PACK;
                    end else begin
                        state <= FP_CVT2;
                    end
                end
            end

            FP_CVT2: begin
                cvt_signed_r  <= shared_sum55[31:0];
                cvt_pos_ovf_r <= !ub_r.sign && (cvt2_int_abs32[31] || (cvt2_inc && (&cvt2_int_abs32[30:0])));
                saved_xx      <= cvt2_xx;
                saved_inc     <= cvt2_inc;
                state         <= FP_CVT3;
            end

            FP_CVT3: begin
                pack_kind = PACK_FCTIW;
                if (cvt_pos_ovf_r) begin
                    commit_nf[8] = 1'b1; // VXCVI
                    fctiw_mode   = 2'd1;
                end else begin
                    if (saved_xx) commit_nf[25] = 1'b1; // XX
                    commit_nf[17] = saved_inc;          // FR
                    commit_nf[16] = saved_xx;           // FI
                    fctiw_mode    = 2'd3;
                end
                commit_mc = 1'b1;
                state    <= FP_PACK;
            end

            FP_CMP: begin
                // fcmpu / fcmpo reusing FP_ALIGN0 exponent/mantissa magnitude comparator
                logic [3:0] cc;
                logic       a_lt_b, cmp_mag_eq, cmp_mag_lt;

                a_lt_b     = 1'b0;
                cmp_mag_eq = align_exp_eq && align_mant_eq;
                cmp_mag_lt = !align_exp_ge || (align_exp_eq && align_mant_lt);
                if (ua_r.is_nan || ub_r.is_nan) begin
                    cc = 4'b0001; // FU
                    if (ua_r.is_snan || ub_r.is_snan) begin
                        commit_nf[24] = 1'b1; // VXSNAN
                        if ((xo10 == 10'd32) && !commit_nf[7]) commit_nf[19] = 1'b1; // VXVC if VE=0
                    end else if (xo10 == 10'd32) begin
                        commit_nf[19] = 1'b1; // VXVC
                    end
                end else if (ua_r.is_zero && ub_r.is_zero) begin
                    cc = 4'b0010; // FE
                end else if ((ua_r.sign == ub_r.sign) && cmp_mag_eq) begin
                    cc = 4'b0010; // FE
                end else begin
                    if (ua_r.sign != ub_r.sign)
                        a_lt_b = ua_r.sign;
                    else
                        a_lt_b = ua_r.sign ^ cmp_mag_lt;
                    cc = a_lt_b ? 4'b1000 : 4'b0100;
                end
                pack_kind        = PACK_CMP;
                commit_nf[15:12] = cc;
                cmp_cr4_val      = cc;
                commit_mc        = 1'b1;
                state           <= FP_PACK;
            end

            FP_PACK: begin
                fin_fpr_r <= calc_pack_res(
                    pack_kind_r, pack_sign_r, fctiw_mode_r, op_single, pack_from_round2_r,
                    nan_sign_r, nan_mant_r, fin_exp_w, fin_mant_w,
                    rnd_m_r[19:0], cvt_signed_w
                );
                unique case (pack_kind_r)
                    PACK_ZERO:                     fin_nf_r[16:12] <= {pack_sign_r, 4'b0010};
                    PACK_INF:                      fin_nf_r[16:12] <= {1'b0, pack_sign_r, ~pack_sign_r, 2'b01};
                    PACK_QNAN_CAN, PACK_QNAN_PROP: fin_nf_r[16:12] <= 5'b10001;
                    PACK_MAXFIN:                   fin_nf_r[16:12] <= {1'b0, pack_sign_r, ~pack_sign_r, 2'b00};
                    PACK_FINITE:                   fin_nf_r[16:12] <= {pack_subn_r, pack_sign_r, ~pack_sign_r, 2'b00};
                    default: ;
                endcase
                state <= FP_FINISH;
            end

            FP_FINISH: begin
                // Finalize FPSCR VX/FX/FEX & CR1 directly from registered fin_*_r FFs
                logic        fast_vx, fast_fex;
                logic [31:0] fin_fpscr;
                logic  [3:0] eff_cr1;
                fast_vx   = |(fin_nf_r & 32'h01F8_0700);
                fast_fex  = (fast_vx & fin_nf_r[7]) | (fin_nf_r[28] & fin_nf_r[6]) |
                            (fin_nf_r[27] & fin_nf_r[5]) | (fin_nf_r[26] & fin_nf_r[4]) |
                            (fin_nf_r[25] & fin_nf_r[3]);
                fin_fpscr = fin_is_fast_r ? {fin_nf_r[31], fast_fex, fast_vx, fin_nf_r[28:0]}
                                          : finalize_fpscr(fpscr_r, fin_nf_r);
                eff_cr1   = fin_fpscr_we_r ? fin_fpscr[31:28] : fpscr_r[31:28];

                valid    <= 1'b1;
                fpr_we   <= fin_fpr_we_r;
                fpscr_we <= fin_fpscr_we_r;
                cr_we    <= fin_cr_we_r;
                if (fin_fpscr_we_r)
                    fpscr_out <= fin_fpscr;
                if (fin_cr_we_r)
                    cr_nib_out_r <= fin_use_cr1_r ? {3'd1, eff_cr1}
                                                  : {frd[4:2], fin_cmp_cr4_r};
                state        <= FP_IDLE;
                in_fp_idle_r <= 1'b1;
            end

            default: begin
                state        <= FP_IDLE;
                in_fp_idle_r <= 1'b1;
            end
        endcase

        if (rnd_grs_we) begin
            unique case (rnd_grs_sel)
                3'd1:    round_grs56 <= {ub_r.mant, 3'b000};
                3'd2:    round_grs56 <= {ua_r.mant, 3'b000};
                3'd3:    round_grs56 <= {shl_s2_mant[106:52], shl_s2_sticky};
                3'd4:    round_grs56 <= mul_mp106[105] ? {mul_mp106[105:51], prod_mant[50] | mul_lo50_nz_r}
                                                       : {mul_mp106[104:50], mul_lo50_nz_r};
                3'd5:    round_grs56 <= shr_s2_y[55:0];
                3'd6:    round_grs56 <= div_q[54] ? {div_q[54:0], (div_rem != 54'd0)}
                                                  : {div_q[53:0], 1'b0, (div_rem != 54'd0)};
                default: round_grs56 <= 56'd0;
            endcase
        end

        // Final 2:1 mux for FP_MUL2 CSA upper-half stash into idle add_lg_m / add_sm_m
        if (state == FP_MUL2) begin
            add_lg_m[39:0] <= mul_csa_s[79:40];
            add_sm_m[39:0] <= mul_csa_c[79:40];
        end

        // Single unified multi-cycle pack stage latch
        if (commit_mc) begin
            pack_kind_r        <= pack_kind;
            pack_sign_r        <= pack_sign;
            pack_subn_r        <= pack_subn;
            fctiw_mode_r       <= fctiw_mode;
            pack_from_round2_r <= (state == FP_ROUND2);
            pack_from_rsqrte_r <= (state == FP_RSQRTE);

            fin_is_fast_r      <= 1'b0;
            fin_fpr_we_r       <= (state != FP_CMP);
            fin_fpscr_we_r     <= 1'b1;
            fin_cr_we_r        <= (state == FP_CMP) ? 1'b1 : rc;
            fin_use_cr1_r      <= (state != FP_CMP);
            fin_nf_r           <= commit_nf;
            fin_cmp_cr4_r      <= cmp_cr4_val;
            state              <= FP_PACK;
        end

        shr_is_sub_m_lo_r <= go_sub_shr1 && !commit_mc;
        shr_is_sub_m_hi_r <= go_sub_shr1 && !commit_mc;
        shr_is_sub_ctrl_r <= go_sub_shr1 && !commit_mc;

        if (in_fp_idle_r) begin
            state[4]   <= fp_go;
            state[3]   <= 1'b0;
            state[2:0] <= {3{fp_go_fast}};
            if (fp_go_fast) begin
                fin_is_fast_r  <= 1'b1;
                fin_fpr_we_r   <= fast_fpr_we;
                fin_fpr_r      <= fast_fpr_val;
                fin_fpscr_we_r <= fast_fpscr_we;
                fin_cr_we_r    <= fast_mcrfs_cr_we || in_rc;
                fin_use_cr1_r  <= in_rc;
                fin_nf_r       <= fast_raw_nf;
                fin_cmp_cr4_r  <= fast_mcrfs_cr4;
            end
        end
        in_fp_idle_r <= next_in_fp_idle;

        // Synchronous reset scoped strictly to FSM state, control flags, and output strobes
        if (rst) begin
            state             <= FP_IDLE;
            op_kind           <= OP_FMA;
            norm_mode         <= NORM_ADD;
            subnorm_sel       <= 2'd0;
            op_single         <= 1'b0;
            op_rn             <= 2'b00;
            do_mul            <= 1'b0;
            do_add            <= 1'b0;
            neg_b             <= 1'b0;
            neg_out           <= 1'b0;
            unp_valid_mc_r    <= 1'b0;
            unp_a_force_one_r <= 1'b0;
            unp_use_a_sub_r   <= 1'b0;
            unp_use_b_sub_r   <= 1'b0;
            unp_use_c_sub_r   <= 1'b0;
            shr_is_sub_m_lo_r <= 1'b0;
            shr_is_sub_m_hi_r <= 1'b0;
            shr_is_sub_ctrl_r <= 1'b0;
            round_was_tiny    <= 1'b0;
            div_cnt        <= 6'd0;
            valid          <= 1'b0;
            fpr_we         <= 1'b0;
            fin_fpr_we_r   <= 1'b0;
            fpscr_we       <= 1'b0;
            cr_we          <= 1'b0;
        end
    end

endmodule
