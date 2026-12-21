// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  bebox_audio_io.sv -- BeBox Audio Output Resampler (CLK_AUDIO 24.576 MHz),
//                       8254 PIT2 Speaker RC Filter, & LTC2308 ADC Bridge
//
//  Implements:
//    - Glitch-free toggle-handshake CDC from clk_sys to CLK_AUDIO (24.576 MHz)
//    - Single-DSP crystal-exact fractional-phase linear resampler across all
//      14 CS4231A XTAL1 (24.576 MHz) & XTAL2 (16.9344 MHz) sample rates
//    - Band-limited RC low-pass + DC-blocking high-pass filter for 8254 PIT2
//    - DC-blocked stereo ADC capture CDC from MiSTer LTC2308 (48 kHz/ch)
//
//  References:
//    - Crystal Semiconductor CS4231A Parallel Interface Multimedia Audio Codec Datasheet
//    - Linear Technology LTC2308 Low-Noise 500ksps 8-Channel 12-Bit ADC Datasheet
//    - BeBox Hardware Reference (Be, Inc., 1996 -- Audio & Speaker Subsystem)
//============================================================================

// Band-limited 8254 PIT2 speaker filter (clk_sys domain, zero multipliers)
module bebox_spkr_filter (
    input  logic               clk,
    input  logic               rst,
    input  logic               spkr_gate,
    output logic signed [15:0] pcm_out
);

    // 1st-order LPF (~4 kHz @ 36 MHz: alpha = 1/128) + 1st-order HPF DC blocker (~25 Hz)
    logic signed [23:0] lpf_acc;
    logic signed [23:0] dc_acc;

    wire signed [23:0] raw_target = spkr_gate ? (24'sd2048 <<< 8) : 24'sd0;
    wire signed [23:0] ac_sig     = (lpf_acc - dc_acc) >>> 8;

    always_ff @(posedge clk) begin
        if (rst) begin
            lpf_acc <= 24'sd0;
            dc_acc  <= 24'sd0;
            pcm_out <= 16'sd0;
        end else begin
            lpf_acc <= lpf_acc + ((raw_target - lpf_acc) >>> 7);
            dc_acc  <= dc_acc  + ((lpf_acc - dc_acc) >>> 14);
            if (ac_sig > 24'sd32767)       pcm_out <= 16'sd32767;
            else if (ac_sig < -24'sd32768) pcm_out <= $signed(16'h8000);
            else                           pcm_out <= ac_sig[15:0];
        end
    end

endmodule

// CLK_AUDIO (24.576 MHz) Fractional Linear Resampler & Optional LTC2308 ADC CDC
module bebox_audio_resampler #(
    parameter int CLK_AUD_HZ = 24_576_000
)(
    // Core clk_sys domain
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic  [1:0] cfg_out_mode,     // 0=Stereo Line, 1=Line+Spkr, 2=BeBox Mono Spkr
    input  logic  [1:0] cfg_in_mode,      // 0=Loopback, 1=ADC Line, 2=ADC Mic
    input  logic        cfg_cd_direct,    // 1=Mix CD-DA directly at 0 dB

    input  logic  [3:0] wss_rate_sel,     // CS4231A I8[3:0] {CFS2..0, C2SL}
    input  logic [15:0] wss_cur_l,
    input  logic [15:0] wss_cur_r,
    input  logic        wss_sample_tog,
    input  logic [15:0] wss_spkr_mono,
    input  logic [15:0] spkr_pit_pcm,
    input  logic [15:0] cdda_l,
    input  logic [15:0] cdda_r,

    output logic signed [15:0] adc_line_l,
    output logic signed [15:0] adc_line_r,
    output logic signed [15:0] adc_mic_l,
    output logic signed [15:0] adc_mic_r,

    // MiSTer CLK_AUDIO (24.576 MHz) domain
    input  logic        clk_audio,
    input  logic        rst_audio,
    input  logic        adc_sync_in,      // Toggle from ltc2308.dout_sync
    input  logic [23:0] adc_raw_in,       // {ch1[11:0], ch0[11:0]} unsigned 12-bit

    output logic [15:0] audio_out_l,
    output logic [15:0] audio_out_r
);

    function automatic logic signed [15:0] sat17_to_16(input logic signed [16:0] v);
        if (v[16] != v[15]) return v[16] ? $signed(16'h8000) : 16'sd32767;
        else                return v[15:0];
    endfunction

    function automatic logic signed [15:0] sat18_to_16(input logic signed [17:0] v);
        if (v[17:15] == 3'b000 || v[17:15] == 3'b111) return v[15:0];
        else                                          return v[17] ? $signed(16'h8000) : 16'sd32767;
    endfunction

    // -----------------------------------------------------------------------
    // 1. Stage Complete Sample Frame on clk_sys Before Crossing into clk_audio
    // -----------------------------------------------------------------------
    logic [15:0] hold_cur_l, hold_cur_r;
    logic  [3:0] hold_rate;
    logic        hold_tog, prev_wss_tog, hold_r_pend;

    // Slow/quasi-static auxiliary signals (44.1 kHz CD-DA direct & PIT speaker)
    logic [15:0] hold_aux_l, hold_aux_r;
    logic        aux_tog;
    logic  [4:0] aux_div;

    // Shared 2-cycle L/R aux mixer & output-mode mixer on clk_sys
    wire signed [15:0] aux_cdda_ch = aux_div[0] ? $signed(cdda_r) : $signed(cdda_l);
    wire signed [15:0] aux_sat_ch  = sat17_to_16(17'($signed(spkr_pit_pcm)) + (cfg_cd_direct ? 17'(aux_cdda_ch) : 17'sd0));

    wire signed [15:0] cur_in_ch   = hold_r_pend ? $signed(wss_cur_r) : $signed(wss_cur_l);
    wire signed [15:0] cur_sum_ch  = sat17_to_16(17'(cur_in_ch) + 17'($signed(wss_spkr_mono)));
    wire signed [15:0] sel_cur_ch  = (cfg_out_mode == 2'd1) ? cur_sum_ch :
                                     (cfg_out_mode == 2'd2) ? $signed(wss_spkr_mono) : cur_in_ch;

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            hold_cur_l   <= 16'd0;
            hold_cur_r   <= 16'd0;
            hold_rate    <= 4'hC;
            hold_tog     <= 1'b0;
            prev_wss_tog <= 1'b0;
            hold_r_pend  <= 1'b0;
            hold_aux_l   <= 16'd0;
            hold_aux_r   <= 16'd0;
            aux_tog      <= 1'b0;
            aux_div      <= 5'd0;
        end else begin
            if (hold_r_pend) begin
                hold_r_pend <= 1'b0;
                hold_cur_r  <= sel_cur_ch;
                hold_rate   <= wss_rate_sel;
                hold_tog    <= ~hold_tog;
            end else if (wss_sample_tog != prev_wss_tog) begin
                prev_wss_tog <= wss_sample_tog;
                hold_cur_l   <= sel_cur_ch;
                hold_r_pend  <= 1'b1;
            end

            // Sample PIT speaker + optional direct CD-DA every 32 clk_sys cycles (L on 0, R on 1)
            aux_div <= aux_div + 5'd1;
            if (aux_div == 5'd0) begin
                hold_aux_l <= aux_sat_ch;
            end else if (aux_div == 5'd1) begin
                hold_aux_r <= aux_sat_ch;
                aux_tog    <= ~aux_tog;
            end
        end
    end

    // -----------------------------------------------------------------------
    // 2. CLK_AUDIO (24.576 MHz) Crystal-Exact Fractional Linear Resampler
    //    (24-bit phase accumulator + M10K increment ROM + shared output adder)
    // -----------------------------------------------------------------------
    function automatic logic [23:0] aud_phase_inc(input logic [3:0] cfs);
        unique case (cfs)
            4'b0000: return 24'(((64'd24_576_000 << 24) + (64'd1536 * 64'(CLK_AUD_HZ))) / (64'd3072 * 64'(CLK_AUD_HZ)));
            4'b0001: return 24'(((64'd16_934_400 << 24) + (64'd1536 * 64'(CLK_AUD_HZ))) / (64'd3072 * 64'(CLK_AUD_HZ)));
            4'b0010: return 24'(((64'd24_576_000 << 24) + (64'd768  * 64'(CLK_AUD_HZ))) / (64'd1536 * 64'(CLK_AUD_HZ)));
            4'b0011: return 24'(((64'd16_934_400 << 24) + (64'd768  * 64'(CLK_AUD_HZ))) / (64'd1536 * 64'(CLK_AUD_HZ)));
            4'b0100: return 24'(((64'd24_576_000 << 24) + (64'd448  * 64'(CLK_AUD_HZ))) / (64'd896  * 64'(CLK_AUD_HZ)));
            4'b0101: return 24'(((64'd16_934_400 << 24) + (64'd448  * 64'(CLK_AUD_HZ))) / (64'd896  * 64'(CLK_AUD_HZ)));
            4'b0110: return 24'(((64'd24_576_000 << 24) + (64'd384  * 64'(CLK_AUD_HZ))) / (64'd768  * 64'(CLK_AUD_HZ)));
            4'b0111: return 24'(((64'd16_934_400 << 24) + (64'd384  * 64'(CLK_AUD_HZ))) / (64'd768  * 64'(CLK_AUD_HZ)));
            4'b1000: return 24'(((64'd24_576_000 << 24) + (64'd224  * 64'(CLK_AUD_HZ))) / (64'd448  * 64'(CLK_AUD_HZ)));
            4'b1001: return 24'(((64'd16_934_400 << 24) + (64'd224  * 64'(CLK_AUD_HZ))) / (64'd448  * 64'(CLK_AUD_HZ)));
            4'b1010: return 24'(((64'd24_576_000 << 24) + (64'd192  * 64'(CLK_AUD_HZ))) / (64'd384  * 64'(CLK_AUD_HZ)));
            4'b1011: return 24'(((64'd16_934_400 << 24) + (64'd192  * 64'(CLK_AUD_HZ))) / (64'd384  * 64'(CLK_AUD_HZ)));
            4'b1100: return 24'(((64'd24_576_000 << 24) + (64'd256  * 64'(CLK_AUD_HZ))) / (64'd512  * 64'(CLK_AUD_HZ)));
            4'b1101: return 24'(((64'd16_934_400 << 24) + (64'd256  * 64'(CLK_AUD_HZ))) / (64'd512  * 64'(CLK_AUD_HZ)));
            4'b1110: return 24'(((64'd24_576_000 << 24) + (64'd1280 * 64'(CLK_AUD_HZ))) / (64'd2560 * 64'(CLK_AUD_HZ)));
            4'b1111: return 24'(((64'd16_934_400 << 24) + (64'd1280 * 64'(CLK_AUD_HZ))) / (64'd2560 * 64'(CLK_AUD_HZ)));
        endcase
    endfunction

    (* ramstyle = "M10K" *) logic [23:0] aud_inc_rom [0:15];
    logic [23:0] aud_inc_q;
    initial begin
        for (int i = 0; i < 16; i++) aud_inc_rom[i] = aud_phase_inc(4'(i));
    end

    logic        aud_tog_meta, aud_tog_sync, aud_tog_prev;
    logic        aux_tog_meta, aux_tog_sync, aux_tog_prev;

    logic signed [15:0] aud_cur_l, aud_cur_r, aud_prev_l, aud_prev_r;
    logic signed [15:0] aud_aux_l, aud_aux_r;
    logic         [3:0] aud_rate;
    logic        [23:0] aud_phase;
    logic         [1:0] aud_ch_phase;

    // Dedicated reset-free 18x18 hardware DSP block for linear interpolation
    logic signed [17:0] res_dsp_a;
    logic signed [17:0] res_dsp_b;
    logic signed [35:0] res_dsp_p;

    always_ff @(posedge clk_audio) begin
        aud_inc_q <= aud_inc_rom[aud_rate];
        res_dsp_p <= res_dsp_a * res_dsp_b;
    end

    // Single shared channel adder & saturator for L/R resampler output (aud_ch_phase 2 & 3)
    wire signed [15:0] res_prev_ch = aud_ch_phase[0] ? aud_prev_r : aud_prev_l;
    wire signed [15:0] res_aux_ch  = aud_ch_phase[0] ? aud_aux_r  : aud_aux_l;
    wire signed [17:0] res_delta   = res_dsp_p[33:16];
    wire signed [15:0] res_out_sat = sat18_to_16(18'(res_prev_ch) + res_delta + 18'(res_aux_ch));

    // Reset-free DSP input registers (fed directly on aud_ch_phase 0/1)
    wire signed [17:0] res_cur_ch  = aud_ch_phase[0] ? 18'(aud_cur_r)  : 18'(aud_cur_l);
    wire signed [17:0] res_prv_ch  = aud_ch_phase[0] ? 18'(aud_prev_r) : 18'(aud_prev_l);
    always_ff @(posedge clk_audio) begin
        if (!aud_ch_phase[1]) begin
            res_dsp_a <= res_cur_ch - res_prv_ch;
            res_dsp_b <= $signed({2'b00, aud_phase[23:8]});
        end
    end

    always_ff @(posedge clk_audio) begin
        if (rst_audio) begin
            aud_tog_meta <= 1'b0;
            aud_tog_sync <= 1'b0;
            aud_tog_prev <= 1'b0;
            aux_tog_meta <= 1'b0;
            aux_tog_sync <= 1'b0;
            aux_tog_prev <= 1'b0;
            aud_cur_l    <= 16'sd0;
            aud_cur_r    <= 16'sd0;
            aud_prev_l   <= 16'sd0;
            aud_prev_r   <= 16'sd0;
            aud_aux_l    <= 16'sd0;
            aud_aux_r    <= 16'sd0;
            aud_rate     <= 4'hC;
            aud_phase    <= 24'd0;
            aud_ch_phase <= 2'd0;
            audio_out_l  <= 16'd0;
            audio_out_r  <= 16'd0;
        end else begin
            aud_tog_meta <= hold_tog;
            aud_tog_sync <= aud_tog_meta;

            aux_tog_meta <= aux_tog;
            aux_tog_sync <= aux_tog_meta;
            aux_tog_prev <= aux_tog_sync;

            if (aux_tog_sync != aux_tog_prev) begin
                aud_aux_l <= $signed(hold_aux_l);
                aud_aux_r <= $signed(hold_aux_r);
            end

            if (aud_tog_sync != aud_tog_prev && aud_ch_phase == 2'd3) begin
                aud_tog_prev <= aud_tog_sync;
                aud_prev_l   <= aud_cur_l;
                aud_prev_r   <= aud_cur_r;
                aud_cur_l    <= $signed(hold_cur_l);
                aud_cur_r    <= $signed(hold_cur_r);
                aud_rate     <= hold_rate;
                aud_phase    <= 24'd0;
            end else begin
                logic [24:0] next_phase;
                next_phase = {1'b0, aud_phase} + {1'b0, aud_inc_q};
                aud_phase <= next_phase[24] ? 24'hFF_FFFF : next_phase[23:0];
            end

            // 2-channel interleaved linear interpolation: y = prev + ((cur - prev) * phase) >>> 16
            aud_ch_phase <= aud_ch_phase + 2'd1;
            if (aud_ch_phase == 2'd2) audio_out_l <= res_out_sat;
            if (aud_ch_phase == 2'd3) audio_out_r <= res_out_sat;
        end
    end

    // -----------------------------------------------------------------------
    // 3. LTC2308 Stereo 12-bit ADC DC-Blocker (2-cycle L/R shared) -> clk_sys CDC
    // -----------------------------------------------------------------------
    logic               adc_sync_d;
    logic               adc_r_pend;
    logic        [11:0] adc_r_raw;
    logic signed [15:0] adc_dc_l, adc_dc_r;
    logic signed [15:0] adc_hold_l, adc_hold_r;
    logic               adc_hold_tog;

    wire        [11:0] adc_sel_raw = adc_r_pend ? adc_r_raw : adc_raw_in[11:0];
    wire signed [15:0] adc_sel_s   = $signed({~adc_sel_raw[11], adc_sel_raw[10:0], 4'd0});
    wire signed [15:0] adc_sel_dc  = adc_r_pend ? adc_dc_r : adc_dc_l;
    wire signed [16:0] adc_sel_ac  = 17'(adc_sel_s) - 17'(adc_sel_dc);
    wire signed [15:0] adc_dc_next = adc_sel_dc + 16'(adc_sel_ac >>> 10);
    wire signed [15:0] adc_ac_sat  = sat17_to_16(adc_sel_ac);

    always_ff @(posedge clk_audio) begin
        if (rst_audio) begin
            adc_sync_d   <= 1'b0;
            adc_r_pend   <= 1'b0;
            adc_dc_l     <= 16'sd0;
            adc_dc_r     <= 16'sd0;
            adc_hold_l   <= 16'sd0;
            adc_hold_r   <= 16'sd0;
            adc_hold_tog <= 1'b0;
        end else begin
            adc_sync_d <= adc_sync_in;
            if (adc_r_pend) begin
                adc_r_pend   <= 1'b0;
                adc_dc_r     <= adc_dc_next;
                adc_hold_r   <= adc_ac_sat;
                adc_hold_tog <= ~adc_hold_tog;
            end else if (adc_sync_d != adc_sync_in) begin
                adc_r_pend <= 1'b1;
                adc_r_raw  <= adc_raw_in[23:12];
                adc_dc_l   <= adc_dc_next;
                adc_hold_l <= adc_ac_sat;
            end
        end
    end

    logic               adc_tog_meta, adc_tog_sync, adc_tog_prev;
    logic signed [15:0] sys_adc_l, sys_adc_r;

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            adc_tog_meta <= 1'b0;
            adc_tog_sync <= 1'b0;
            adc_tog_prev <= 1'b0;
            sys_adc_l    <= 16'sd0;
            sys_adc_r    <= 16'sd0;
        end else begin
            adc_tog_meta <= adc_hold_tog;
            adc_tog_sync <= adc_tog_meta;
            adc_tog_prev <= adc_tog_sync;
            if (adc_tog_sync != adc_tog_prev) begin
                sys_adc_l <= adc_hold_l;
                sys_adc_r <= adc_hold_r;
            end
        end
    end

    assign adc_line_l = (cfg_in_mode == 2'd1) ? sys_adc_l : 16'sd0;
    assign adc_line_r = (cfg_in_mode == 2'd1) ? sys_adc_r : 16'sd0;
    assign adc_mic_l  = (cfg_in_mode == 2'd2) ? sys_adc_l : 16'sd0;
    assign adc_mic_r  = (cfg_in_mode == 2'd2) ? sys_adc_r : 16'sd0;

endmodule
