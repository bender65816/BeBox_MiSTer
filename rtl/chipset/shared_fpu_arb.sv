// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
// shared_fpu_arb.sv -- 2-Way Round-Robin Shared IEEE-754 64-bit FPU Wrapper
//
// Arbitrates CPU0/CPU1 requests directly via c0_ack/c1_ack into one IEEE-754
// FPU engine with a single shared completion register bank and per-CPU valid strobes.
//
// References: Motorola MPC603EUM/AD, IEEE Std 754-1985

module shared_fpu_arb (
    input  logic        clk,
    input  logic        rst,

    // CPU 0 FPU Request / Result
    input  logic        c0_want,
    input  logic        c0_start,
    input  logic [31:0] c0_insn,
    input  logic [63:0] c0_fra,
    input  logic [63:0] c0_frb,
    input  logic [63:0] c0_frc,
    input  logic [31:0] c0_fpscr_in,
    input  logic [31:0] c0_cr_in,
    output logic        c0_ack,
    output logic        c0_is_op,
    output logic        c0_busy,
    output logic        c0_valid,
    output logic        c0_fpr_we,
    output logic  [4:0] c0_fpr_wa,
    output logic [63:0] c0_fpr_wdata,
    output logic        c0_fpscr_we,
    output logic [31:0] c0_fpscr_out,
    output logic        c0_cr_we,
    output logic [31:0] c0_cr_out,

    // CPU 1 FPU Request / Result
    input  logic        c1_want,
    input  logic        c1_start,
    input  logic [31:0] c1_insn,
    input  logic [63:0] c1_fra,
    input  logic [63:0] c1_frb,
    input  logic [63:0] c1_frc,
    input  logic [31:0] c1_fpscr_in,
    input  logic [31:0] c1_cr_in,
    output logic        c1_ack,
    output logic        c1_is_op,
    output logic        c1_busy,
    output logic        c1_valid,
    output logic        c1_fpr_we,
    output logic  [4:0] c1_fpr_wa,
    output logic [63:0] c1_fpr_wdata,
    output logic        c1_fpscr_we,
    output logic [31:0] c1_fpscr_out,
    output logic        c1_cr_we,
    output logic [31:0] c1_cr_out
);

    assign c0_is_op = (c0_insn[31:26] == 6'd59) || (c0_insn[31:26] == 6'd63);
    assign c1_is_op = (c1_insn[31:26] == 6'd59) || (c1_insn[31:26] == 6'd63);

    logic        active, owner; // owner: 0 = CPU0, 1 = CPU1
    logic        rr_last;

    logic        fpu_busy_out, fpu_valid_out;
    logic        fpu_fpr_we, fpu_fpscr_we, fpu_cr_we;
    logic  [4:0] fpu_fpr_wa;
    logic [63:0] fpu_fpr_wdata;
    logic [31:0] fpu_fpscr_out, fpu_cr_out;
    logic        fpu_unused_is_op;

    // Pure-FF candidate select decouples 288-bit operand mux from late c*_start holdoff;
    // dispatch is a single 6-input LUT directly from {active, c0_want, c1_want, rr_last, c0_start, c1_start}
    (* keep = 1 *) wire sel_cpu  = c1_want && (!c0_want || ~rr_last);
    (* keep = 1 *) wire dispatch = !active && ((c1_want && (!c0_want || ~rr_last)) ? c1_start : c0_start);

    genvar gs;
    wire [7:0] sel_cpu_rep;
    generate
        for (gs = 0; gs < 8; gs++) begin : g_sel_rep
            (* keep = 1 *) wire sel_w = c1_want && (!c0_want || ~rr_last);
            assign sel_cpu_rep[gs] = sel_w;
        end
    endgenerate

    assign c0_ack = !active && !sel_cpu && c0_start;
    assign c1_ack = !active &&  sel_cpu && c1_start;

    wire [31:0] fpu_insn     =  sel_cpu_rep[0] ? c1_insn          : c0_insn;
    wire [63:0] fpu_fra      = {sel_cpu_rep[2] ? c1_fra[63:32]    : c0_fra[63:32],
                                sel_cpu_rep[1] ? c1_fra[31:0]     : c0_fra[31:0]};
    wire [63:0] fpu_frb      = {sel_cpu_rep[4] ? c1_frb[63:32]    : c0_frb[63:32],
                                sel_cpu_rep[3] ? c1_frb[31:0]     : c0_frb[31:0]};
    wire [63:0] fpu_frc      = {sel_cpu_rep[6] ? c1_frc[63:32]    : c0_frc[63:32],
                                sel_cpu_rep[5] ? c1_frc[31:0]     : c0_frc[31:0]};
    wire [31:0] fpu_fpscr_in =  sel_cpu_rep[7] ? c1_fpscr_in      : c0_fpscr_in;
    wire [31:0] fpu_cr_in    =  sel_cpu_rep[7] ? c1_cr_in         : c0_cr_in;

    ppc603e_fpu #(
        .TRUST_START (1'b1)
    ) u_shared_fpu (
        .clk       (clk),
        .rst       (rst),
        .start     (dispatch),
        .insn      (fpu_insn),
        .fra       (fpu_fra),
        .frb       (fpu_frb),
        .frc       (fpu_frc),
        .fpscr_in  (fpu_fpscr_in),
        .cr_in     (fpu_cr_in),
        .is_fpu_op (fpu_unused_is_op),
        .busy      (fpu_busy_out),
        .valid     (fpu_valid_out),
        .fpr_we    (fpu_fpr_we),
        .fpr_wa    (fpu_fpr_wa),
        .fpr_wdata (fpu_fpr_wdata),
        .fpscr_we  (fpu_fpscr_we),
        .fpscr_out (fpu_fpscr_out),
        .cr_we     (fpu_cr_we),
        .cr_out    (fpu_cr_out)
    );

    wire _unused_fpu_flags = &{1'b0, fpu_busy_out, fpu_unused_is_op};

    assign c0_valid     = active && fpu_valid_out && (owner == 1'b0);
    assign c0_busy      = (active && (owner == 1'b0)) || (c0_start && !c0_ack);
    assign c0_fpr_we    = fpu_fpr_we;
    assign c0_fpr_wa    = fpu_fpr_wa;
    assign c0_fpr_wdata = fpu_fpr_wdata;
    assign c0_fpscr_we  = fpu_fpscr_we;
    assign c0_fpscr_out = fpu_fpscr_out;
    assign c0_cr_we     = fpu_cr_we;
    assign c0_cr_out    = fpu_cr_out;

    assign c1_valid     = active && fpu_valid_out && (owner == 1'b1);
    assign c1_busy      = (active && (owner == 1'b1)) || (c1_start && !c1_ack);
    assign c1_fpr_we    = fpu_fpr_we;
    assign c1_fpr_wa    = fpu_fpr_wa;
    assign c1_fpr_wdata = fpu_fpr_wdata;
    assign c1_fpscr_we  = fpu_fpscr_we;
    assign c1_fpscr_out = fpu_fpscr_out;
    assign c1_cr_we     = fpu_cr_we;
    assign c1_cr_out    = fpu_cr_out;

    always_ff @(posedge clk) begin
        if (rst) begin
            active  <= 1'b0;
            owner   <= 1'b0;
            rr_last <= 1'b1;
        end else if (dispatch) begin
            active  <= 1'b1;
            owner   <= sel_cpu;
            rr_last <= sel_cpu;
        end else if (active && fpu_valid_out) begin
            active  <= 1'b0;
        end
    end

endmodule
