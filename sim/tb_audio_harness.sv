// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  tb_audio_harness.sv -- Unit Test Harness for CS4231A + Speaker Filter +
//                         CLK_AUDIO (24.576 MHz) Resampler & LTC2308 CDC
//============================================================================

module tb_audio_harness #(
    parameter int CLK_HZ = 33_333_333
) (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        clk_audio,
    input  logic        rst_audio,

    input  logic  [1:0] cfg_out_mode,
    input  logic  [1:0] cfg_in_mode,
    input  logic        cfg_cd_direct,

    // ISA I/O (0x82C..0x833)
    input  logic        cs,
    input  logic        we,
    input  logic [15:0] io_port,
    input  logic  [7:0] wdata,
    output logic  [7:0] rdata,
    output logic        irq,

    // DMA Ch 6 & Ch 7
    output logic        play_dreq,
    input  logic        play_dack,
    input  logic [15:0] play_dma_data,
    input  logic        play_is_16b,

    output logic        cap_dreq,
    input  logic        cap_dack,
    output logic [15:0] cap_dma_data,
    input  logic        cap_is_16b,
    output logic        sdc_cap_active,

    // External Aux / CD-DA / Speaker / Simulated LTC2308 Inputs
    input  logic signed [15:0] cdda_in_l,
    input  logic signed [15:0] cdda_in_r,
    input  logic signed [15:0] aux2_in_l,
    input  logic signed [15:0] aux2_in_r,
    input  logic               spkr_gate,
    input  logic               adc_sync_in,
    input  logic        [23:0] adc_raw_in,

    // Direct clk_sys Codec Outputs
    output logic signed [15:0] wss_l,
    output logic signed [15:0] wss_r,
    output logic signed [15:0] wss_spkr_mono,
    output logic               wss_sample_tog_out,

    // Resampled CLK_AUDIO (24.576 MHz) Outputs
    output logic signed [15:0] resampled_l,
    output logic signed [15:0] resampled_r
);

    logic signed [15:0] spkr_filt_pcm;
    logic signed [15:0] adc_line_l, adc_line_r, adc_mic_l, adc_mic_r;
    logic         [3:0] wss_rate_sel;
    logic               wss_sample_tog, wss_mim_muted;

    bebox_spkr_filter u_spkr (
        .clk       (clk_sys),
        .rst       (rst_sys),
        .spkr_gate (spkr_gate),
        .pcm_out   (spkr_filt_pcm)
    );

    cs4231a_wss #(.CLK_HZ(CLK_HZ)) u_wss (
        .clk            (clk_sys),
        .rst            (rst_sys),
        .cs             (cs),
        .we             (we),
        .io_port        (io_port),
        .wdata          (wdata),
        .rdata          (rdata),
        .irq            (irq),
        .play_dreq      (play_dreq),
        .play_dack      (play_dack),
        .play_dma_data  (play_dma_data),
        .play_is_16b    (play_is_16b),
        .cap_dreq       (cap_dreq),
        .cap_dack       (cap_dack),
        .cap_dma_data   (cap_dma_data),
        .cap_is_16b     (cap_is_16b),
        .sdc_cap_active (sdc_cap_active),
        .aux1_in_l      (cdda_in_l),
        .aux1_in_r      (cdda_in_r),
        .aux2_in_l      (aux2_in_l),
        .aux2_in_r      (aux2_in_r),
        .line_in_l      (adc_line_l),
        .line_in_r      (adc_line_r),
        .mic_in_l       (adc_mic_l),
        .mic_in_r       (adc_mic_r),
        .mono_in        (spkr_filt_pcm),
        .audio_l        (wss_l),
        .audio_r        (wss_r),
        .sample_tog     (wss_sample_tog),
        .rate_sel       (wss_rate_sel),
        .mono_in_muted  (wss_mim_muted),
        .spkr_mono_out  (wss_spkr_mono)
    );

    assign wss_sample_tog_out = wss_sample_tog;

    wire [15:0] pit_ext = wss_mim_muted ? spkr_filt_pcm : 16'sd0;

    bebox_audio_resampler #(.CLK_AUD_HZ(24_576_000)) u_res (
        .clk_sys        (clk_sys),
        .rst_sys        (rst_sys),
        .cfg_out_mode   (cfg_out_mode),
        .cfg_in_mode    (cfg_in_mode),
        .cfg_cd_direct  (cfg_cd_direct),
        .wss_rate_sel   (wss_rate_sel),
        .wss_cur_l      (wss_l),
        .wss_cur_r      (wss_r),
        .wss_sample_tog (wss_sample_tog),
        .wss_spkr_mono  (wss_spkr_mono),
        .spkr_pit_pcm   (pit_ext),
        .cdda_l         (cdda_in_l),
        .cdda_r         (cdda_in_r),
        .adc_line_l     (adc_line_l),
        .adc_line_r     (adc_line_r),
        .adc_mic_l      (adc_mic_l),
        .adc_mic_r      (adc_mic_r),
        .clk_audio      (clk_audio),
        .rst_audio      (rst_audio),
        .adc_sync_in    (adc_sync_in),
        .adc_raw_in     (adc_raw_in),
        .audio_out_l    (resampled_l),
        .audio_out_r    (resampled_r)
    );

endmodule
