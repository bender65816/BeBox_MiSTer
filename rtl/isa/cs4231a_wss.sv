// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  cs4231a_wss.sv -- Crystal CS4231A Windows Sound System 16-bit Stereo Codec
//                    ISA 0x82C..0x82F (WSS Config/ID) + 0x830..0x833 (CS4231A),
//                    DMA Ch 6 Playback, DMA Ch 7 Capture, Be IRQ bit 17 (Sound).
//
//  Implements:
//    - Full Mode 1 (AD1848/CS4248) & Mode 2 (CS4231A) 32-register set
//    - MLAB-backed 64-byte (16-sample) Playback & Capture FIFOs
//    - All 6 hardware formats: 8-bit unsigned PCM, G.711 u-Law, G.711 A-Law,
//      16-bit LE signed PCM, 16-bit BE signed PCM, and 4-bit IMA ADPCM
//    - Crystal-exact XTAL1 (24.576 MHz) & XTAL2 (16.9344 MHz) NCO + 16-bit Timer
//    - Auto-calibration (MCE/ACI), TRD pause-on-INT, SDC single-DMA, & R3 PIO
//    - Single-DSP time-multiplexed 1.5 dB stereo mixer (DAC, Loopback, AUX1/CD,
//      AUX2, LINE, MONO, OLB), ADC input mux/gain/HPF, & BeBox XCTL0/1 speaker pot
//
//  References:
//    - Crystal Semiconductor CS4231A Parallel Interface Multimedia Audio Codec Datasheet
//    - BeBox Hardware Reference (Be, Inc., 1996 -- Audio Subsystem at ISA 0x82C..0x833)
//============================================================================

module cs4231a_wss
    import cs4231a_pkg::*;
#(
    parameter int CLK_HZ = 33_333_333
)(
    input  logic        clk,
    input  logic        rst,

    // ISA I/O Interface (0x82C..0x833)
    input  logic        cs,
    input  logic        we,
    input  logic [15:0] io_port,
    input  logic  [7:0] wdata,
    output logic  [7:0] rdata,

    output logic        irq,              // Be Interrupt Source bit 17 (PPC bit 14)

    // DMA Channel 6 (Playback: Mem -> Codec) & Channel 7 (Capture: Codec -> Mem)
    output logic        play_dreq,
    input  logic        play_dack,
    input  logic [15:0] play_dma_data,
    input  logic        play_is_16b,

    output logic        cap_dreq,
    input  logic        cap_dack,
    output logic [15:0] cap_dma_data,
    input  logic        cap_is_16b,
    output logic        sdc_cap_active,   // 1 when SDC=1 routes capture onto play_dreq/play_dack

    // External Analog / Auxiliary Stereo & Mono Mixer Inputs (16-bit signed)
    input  logic signed [15:0] aux1_in_l, // Internal SCSI CD-ROM Redbook CD-DA Left
    input  logic signed [15:0] aux1_in_r, // Internal SCSI CD-ROM Redbook CD-DA Right
    input  logic signed [15:0] aux2_in_l,
    input  logic signed [15:0] aux2_in_r,
    input  logic signed [15:0] line_in_l, // MiSTer LTC2308 Stereo Line-In Left
    input  logic signed [15:0] line_in_r, // MiSTer LTC2308 Stereo Line-In Right
    input  logic signed [15:0] mic_in_l,  // MiSTer LTC2308 Mic Left
    input  logic signed [15:0] mic_in_r,  // MiSTer LTC2308 Mic Right
    input  logic signed [15:0] mono_in,   // Filtered 8254 PIT2 PC Speaker

    // Stereo 16-bit Signed Line-Out + Resampler Hooks + BeBox Internal Mono Speaker
    output logic [15:0] audio_l,
    output logic [15:0] audio_r,
    output logic        sample_tog,       // Toggles on every new committed output frame
    output logic  [3:0] rate_sel,         // Active I8[3:0] {CFS2..0, C2SL}
    output logic        mono_in_muted,    // 1 when Mode 2 I26[7] MIM mutes mono_in
    output logic [15:0] spkr_mono_out     // BeBox XCTL0/1 digital-pot attenuated mono speaker
);

    // -----------------------------------------------------------------------
    // 1. Compact Active Control Registers + Dual-M10K Full 32-Reg File
    // -----------------------------------------------------------------------
    logic  [7:0] wss_cfg;
    logic  [7:0] iaddr;            // [6]=MCE, [5]=TRD, [4:0]=IA4..IA0
    logic  [7:0] r_i8;
    logic  [7:0] r_i9;
    logic  [1:0] r_i10_xctl;       // I10[7:6]
    logic        r_i10_ien;        // I10[1]
    logic        r_mode2;          // I12[6]
    logic  [7:0] r_i14, r_i15;     // Playback count base
    logic  [7:0] r_i16;            // Alt feature enable 1
    logic        r_i17_hpf, r_i17_apar;
    logic  [7:0] r_i20, r_i21;     // Timer base
    logic        r_i23_acf;
    logic  [6:0] r_i24;            // Alt feature status
    logic        r_i26_mim;        // Mono input mute
    logic  [3:0] r_i28_hi;         // I28[7:4]
    logic  [7:0] r_i30, r_i31;     // Capture count base

    logic [31:0] ireg_wr_mask;
    logic        host_byp_v, mix_byp_v;
    logic  [7:0] ireg_last_wdata;
    logic  [4:0] mix_reg_cur;

    wire        mce_en   = iaddr[6];
    wire        trd_en   = iaddr[5];
    wire        mode2_en = r_mode2;
    wire  [4:0] idx      = mode2_en ? iaddr[4:0] : {1'b0, iaddr[3:0]};

    wire        play_en  = r_i9[0];
    wire        cap_en   = r_i9[1];
    wire        sdc_en   = r_i9[2];
    wire        ppio_en  = r_i9[6];
    wire        cpio_en  = r_i9[7];
    wire        ien      = r_i10_ien;
    wire        dacz_en  = mode2_en && r_i16[0];
    wire        pmce_en  = mode2_en && r_i16[4];
    wire        cmce_en  = mode2_en && r_i16[5];
    wire        timer_en = mode2_en && r_i16[6];
    wire        olb_en   = mode2_en && r_i16[7];
    wire        hpf_en   = mode2_en && r_i17_hpf;
    wire        apar_en  = mode2_en && r_i17_apar;
    wire        acf_en   = mode2_en && r_i23_acf;

    wire        pb_stereo = r_i8[4];
    wire  [2:0] pb_fmt    = mode2_en ? r_i8[7:5] : {1'b0, r_i8[6:5]};
    wire        pb_is_16b = (pb_fmt == 3'b010) || (pb_fmt == 3'b110);
    wire        pb_is_be  = (pb_fmt == 3'b110);
    wire        pb_is_ima = mode2_en && (pb_fmt == 3'b101);

    wire        cap_stereo = mode2_en ? r_i28_hi[0]   : pb_stereo;
    wire  [2:0] cap_fmt    = mode2_en ? r_i28_hi[3:1] : pb_fmt;
    wire        cap_is_16b_fmt = (cap_fmt == 3'b010) || (cap_fmt == 3'b110);
    wire        cap_is_be      = (cap_fmt == 3'b110);
    wire        cap_is_ima     = mode2_en && (cap_fmt == 3'b101);

    wire  [2:0] pb_frame_bytes  = pb_is_ima ? 3'd1 :
                                  (pb_is_16b && pb_stereo) ? 3'd4 :
                                  (pb_is_16b || pb_stereo) ? 3'd2 : 3'd1;
    wire  [2:0] pb_dma_unit     = pb_is_ima ? 3'd4 : pb_frame_bytes;

    wire  [2:0] cap_frame_bytes = cap_is_ima ? 3'd1 :
                                  (cap_is_16b_fmt && cap_stereo) ? 3'd4 :
                                  (cap_is_16b_fmt || cap_stereo) ? 3'd2 : 3'd1;
    wire  [2:0] cap_dma_unit    = cap_is_ima ? 3'd4 : cap_frame_bytes;

    function automatic logic [7:0] ireg_reset_val(input logic [4:0] a);
        case (a)
            5'd2, 5'd3, 5'd4, 5'd5, 5'd18, 5'd19: return 8'h88;
            5'd6, 5'd7:  return 8'h80;
            5'd9:        return 8'h08;
            5'd12:       return 8'h8A;
            5'd25:       return 8'hA0;
            5'd26:       return 8'hC0;
            default:     return 8'h00;
        endcase
    endfunction

    // Dual replicated reset-free MLABs: Port A = Host 0x831 readback, Port B = Sequential Mixer
    (* ramstyle = "MLAB, no_rw_check" *) logic [7:0] ireg_ram_host [0:31];
    (* ramstyle = "MLAB, no_rw_check" *) logic [7:0] ireg_ram_mix  [0:31];
    (* preserve, dont_merge *) logic [7:0] ireg_host_q, ireg_mix_q;

    logic       ireg_wr_en;
    logic [7:0] ireg_wr_data;
    logic [4:0] mix_st;
    logic       mix_start;
    logic [4:0] ireg_mix_raddr;

    wire  [4:0] ireg_host_raddr = (cs && we && io_port == 16'h0830) ?
                                  (mode2_en ? wdata[4:0] : {1'b0, wdata[3:0]}) : idx;

    always_comb begin
        logic       wr_hit;
        logic [7:0] wr_val;
        wr_hit = 1'b0;
        wr_val = wdata;
        if (!rst && cs && we && io_port == 16'h0831) begin
            unique case (idx)
                5'd8: begin
                    if (mce_en || (!play_en && !cap_en)) begin
                        wr_hit = 1'b1;
                        wr_val = mode2_en ? wdata : (wdata & 8'h7F);
                    end else if (pmce_en) begin
                        wr_hit = 1'b1;
                        wr_val = {(mode2_en ? wdata[7:4] : {1'b0, wdata[6:4]}), r_i8[3:0]};
                    end
                end
                5'd9: begin
                    wr_hit = 1'b1;
                    wr_val = (mce_en || (!play_en && !cap_en)) ? (wdata & 8'hDF) : {r_i9[7:2], wdata[1:0]};
                end
                5'd10: begin wr_hit = 1'b1; wr_val = wdata & 8'hCA; end
                5'd11, 5'd12, 5'd22, 5'd24, 5'd25, 5'd27, 5'd29: wr_hit = 1'b0;
                5'd13: begin wr_hit = 1'b1; wr_val = wdata & 8'hFD; end
                5'd16: begin wr_hit = 1'b1; wr_val = mce_en ? wdata : ((r_i16 & 8'h0E) | (wdata & 8'hF1)); end
                5'd17: begin wr_hit = 1'b1; wr_val = wdata & 8'hF7; end
                5'd23: begin wr_hit = 1'b1; wr_val = wdata & 8'h01; end
                5'd26: begin wr_hit = 1'b1; wr_val = wdata & 8'hEF; end
                5'd28: begin
                    if (mce_en || cmce_en || (!play_en && !cap_en)) begin
                        wr_hit = 1'b1;
                        wr_val = wdata & 8'hF0;
                    end
                end
                default: begin wr_hit = 1'b1; wr_val = wdata; end
            endcase
        end
        ireg_wr_en   = wr_hit;
        ireg_wr_data = wr_val;

        if (mix_start) begin
            ireg_mix_raddr = 5'd13;
        end else begin
            unique case (mix_st)
                5'd1:    ireg_mix_raddr = 5'd13;
                5'd2:    ireg_mix_raddr = 5'd6;
                5'd3:    ireg_mix_raddr = 5'd7;
                5'd4:    ireg_mix_raddr = 5'd2;
                5'd5:    ireg_mix_raddr = 5'd3;
                5'd6:    ireg_mix_raddr = 5'd4;
                5'd7:    ireg_mix_raddr = 5'd5;
                5'd8:    ireg_mix_raddr = 5'd18;
                5'd9:    ireg_mix_raddr = 5'd19;
                5'd10:   ireg_mix_raddr = 5'd26;
                5'd14:   ireg_mix_raddr = 5'd26;
                5'd15:   ireg_mix_raddr = 5'd0;
                5'd16:   ireg_mix_raddr = 5'd1;
                default: ireg_mix_raddr = 5'd13;
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (ireg_wr_en) ireg_ram_host[idx] <= ireg_wr_data;
    end

    always_ff @(posedge clk) begin
        if (ireg_wr_en) ireg_ram_mix[idx] <= ireg_wr_data;
    end

    always_ff @(posedge clk) begin
        ireg_host_q <= ireg_ram_host[ireg_host_raddr];
        ireg_mix_q  <= ireg_ram_mix[ireg_mix_raddr];
    end

    wire [7:0] host_ireg_val = host_byp_v ? ireg_last_wdata :
                               (ireg_wr_mask[idx] ? ireg_host_q : ireg_reset_val(idx));
    wire [7:0] mix_reg_val   = mix_byp_v  ? ireg_last_wdata :
                               (ireg_wr_mask[mix_reg_cur] ? ireg_mix_q : ireg_reset_val(mix_reg_cur));

    // -----------------------------------------------------------------------
    // 2. Crystal-Exact Binary Phase Accumulators (24-bit NCO + M10K ROM)
    // -----------------------------------------------------------------------
    function automatic logic [23:0] calc_phase_inc(input logic [3:0] cfs);
        unique case (cfs)
            4'b0000: return 24'(((64'd24_576_000 << 24) + (64'd1536 * 64'(CLK_HZ))) / (64'd3072 * 64'(CLK_HZ)));
            4'b0001: return 24'(((64'd16_934_400 << 24) + (64'd1536 * 64'(CLK_HZ))) / (64'd3072 * 64'(CLK_HZ)));
            4'b0010: return 24'(((64'd24_576_000 << 24) + (64'd768  * 64'(CLK_HZ))) / (64'd1536 * 64'(CLK_HZ)));
            4'b0011: return 24'(((64'd16_934_400 << 24) + (64'd768  * 64'(CLK_HZ))) / (64'd1536 * 64'(CLK_HZ)));
            4'b0100: return 24'(((64'd24_576_000 << 24) + (64'd448  * 64'(CLK_HZ))) / (64'd896  * 64'(CLK_HZ)));
            4'b0101: return 24'(((64'd16_934_400 << 24) + (64'd448  * 64'(CLK_HZ))) / (64'd896  * 64'(CLK_HZ)));
            4'b0110: return 24'(((64'd24_576_000 << 24) + (64'd384  * 64'(CLK_HZ))) / (64'd768  * 64'(CLK_HZ)));
            4'b0111: return 24'(((64'd16_934_400 << 24) + (64'd384  * 64'(CLK_HZ))) / (64'd768  * 64'(CLK_HZ)));
            4'b1000: return 24'(((64'd24_576_000 << 24) + (64'd224  * 64'(CLK_HZ))) / (64'd448  * 64'(CLK_HZ)));
            4'b1001: return 24'(((64'd16_934_400 << 24) + (64'd224  * 64'(CLK_HZ))) / (64'd448  * 64'(CLK_HZ)));
            4'b1010: return 24'(((64'd24_576_000 << 24) + (64'd192  * 64'(CLK_HZ))) / (64'd384  * 64'(CLK_HZ)));
            4'b1011: return 24'(((64'd16_934_400 << 24) + (64'd192  * 64'(CLK_HZ))) / (64'd384  * 64'(CLK_HZ)));
            4'b1100: return 24'(((64'd24_576_000 << 24) + (64'd256  * 64'(CLK_HZ))) / (64'd512  * 64'(CLK_HZ)));
            4'b1101: return 24'(((64'd16_934_400 << 24) + (64'd256  * 64'(CLK_HZ))) / (64'd512  * 64'(CLK_HZ)));
            4'b1110: return 24'(((64'd24_576_000 << 24) + (64'd1280 * 64'(CLK_HZ))) / (64'd2560 * 64'(CLK_HZ)));
            4'b1111: return 24'(((64'd16_934_400 << 24) + (64'd1280 * 64'(CLK_HZ))) / (64'd2560 * 64'(CLK_HZ)));
        endcase
    endfunction

    logic [23:0] phase_inc_q;

    always_ff @(posedge clk) begin
        phase_inc_q <= calc_phase_inc(r_i8[3:0]);
    end

    localparam logic [23:0] TIMER_INC_XTAL1 = 24'(((64'd24_576_000 << 24) + (64'd122 * 64'(CLK_HZ))) / (64'd245 * 64'(CLK_HZ)));
    localparam logic [23:0] TIMER_INC_XTAL2 = 24'(((64'd16_934_400 << 24) + (64'd84  * 64'(CLK_HZ))) / (64'd168 * 64'(CLK_HZ)));

    logic [23:0] phase_acc;
    logic        sample_tick;

    logic [23:0] timer_acc;
    logic [15:0] timer_cnt;

    assign rate_sel      = r_i8[3:0];
    assign mono_in_muted = mode2_en && r_i26_mim;

    // -----------------------------------------------------------------------
    // 3. Auto-Calibration, Error Flags, Interrupts, & BeBox XCTL0/1 Pot
    // -----------------------------------------------------------------------
    logic  [7:0] aci_samples_rem;
    logic        prev_cal_nonzero;
    logic        pur_err, cor_err;
    logic  [1:0] orl_bits, orr_bits;
    logic        int_mode1_flag;
    logic  [5:0] xctl_pot;

    wire         aci_active = (aci_samples_rem != 8'd0);
    wire         int_flag   = (|r_i24[6:4]) || int_mode1_flag;
    assign       irq        = int_flag && ien;

    // -----------------------------------------------------------------------
    // 4. MLAB-Backed 64-Byte Playback & Capture FIFOs + Staging Shifters
    // -----------------------------------------------------------------------
    (* ramstyle = "MLAB, no_rw_check" *) logic [7:0] pb_mem  [0:63];
    (* ramstyle = "MLAB, no_rw_check" *) logic [7:0] cap_mem [0:63];

    (* preserve, dont_merge *) logic [7:0] pb_mem_q, cap_mem_q;
    logic  [6:0] pb_wr_ptr, pb_cmt_ptr, pb_rd_ptr;
    logic        pb_wr_en;
    logic  [5:0] pb_wr_addr;
    logic  [7:0] pb_wr_data;
    logic        pb_pend_valid;
    logic  [7:0] pb_pend_byte;
    logic        pb_prefetch_busy;
    logic  [7:0] pb_stage [0:3];
    logic  [2:0] pb_stage_cnt;
    logic [15:0] pb_cnt;
    logic        pb_started;
    logic        pb_ima_nib_odd;
    logic  [1:0] pb_dma_bpos;

    logic  [6:0] cap_wr_ptr, cap_cmt_ptr, cap_rd_ptr;
    logic        cap_wr_en;
    logic  [5:0] cap_wr_addr;
    logic  [7:0] cap_wr_data;
    logic        cap_prefetch_busy;
    logic  [7:0] cap_stage [0:1];
    logic  [1:0] cap_stage_cnt;
    logic  [7:0] cap_enc_b0, cap_enc_b1;
    logic  [2:0] cap_enc_cnt, cap_enc_idx;
    logic [15:0] cap_cnt;
    logic        cap_ima_nib_odd;
    logic  [3:0] cap_ima_hi_nib;
    logic  [1:0] cap_ima_byte_mod;
    logic        cap_acf_frozen;
    logic  [2:0] cap_dma_burst_rem;

    always_ff @(posedge clk) begin
        if (pb_wr_en) pb_mem[pb_wr_addr] <= pb_wr_data;
    end

    always_ff @(posedge clk) begin
        if (cap_wr_en) cap_mem[cap_wr_addr] <= cap_wr_data;
    end

    always_ff @(posedge clk) begin
        pb_mem_q  <= pb_mem[pb_rd_ptr[5:0]];
        cap_mem_q <= cap_mem[cap_rd_ptr[5:0]];
    end

    wire [6:0] pb_ram_cnt        = pb_wr_ptr - pb_rd_ptr;
    wire       pb_ram_not_full   = (pb_wr_ptr ^ pb_rd_ptr) != 7'b100_0000;
    wire       pb_ram_avail      = (pb_cmt_ptr != pb_rd_ptr);
    wire [6:0] pb_total_cnt      = pb_ram_cnt + {4'd0, pb_stage_cnt} +
                                   {6'd0, pb_prefetch_busy} + {6'd0, pb_pend_valid};

    wire       cap_ram_not_full  = (cap_wr_ptr ^ cap_rd_ptr) != 7'b100_0000;
    wire [6:0] cap_ram_avail_cnt = cap_cmt_ptr - cap_rd_ptr;
    wire [6:0] cap_total_cnt     = cap_ram_avail_cnt + {5'd0, cap_stage_cnt} + {6'd0, cap_prefetch_busy};

    wire [2:0] pb_rem_unit     = pb_dma_unit - {1'b0, pb_dma_bpos};
    wire       trd_block       = trd_en && int_flag;
    wire       pb_fifo_space   = ((pb_total_cnt + {4'd0, pb_rem_unit}) <= 7'd64) && !pb_pend_valid;
    wire       play_dreq_int   = play_en && !ppio_en && !trd_block && pb_fifo_space;

    assign     sdc_cap_active  = sdc_en && !play_en && cap_en;
    wire       eff_cap_is_16b  = sdc_cap_active ? play_is_16b : cap_is_16b;
    wire       cap_stage_ready = eff_cap_is_16b ? ((cap_stage_cnt == 2'd2) || (cap_stage_cnt == 2'd1 && cap_dma_burst_rem == 3'd1))
                                                : (cap_stage_cnt != 2'd0);
    wire       cap_dreq_int    = cap_en && !cpio_en && !trd_block && (cap_dma_burst_rem != 3'd0) && cap_stage_ready;

    assign     play_dreq       = sdc_cap_active ? cap_dreq_int : play_dreq_int;
    assign     cap_dreq        = sdc_en         ? 1'b0         : cap_dreq_int;

    wire       eff_play_dack   = play_en && !ppio_en && play_dack;
    wire       eff_cap_dack    = cap_en  && !cpio_en && (sdc_cap_active ? play_dack : (!sdc_en && cap_dack));

    assign     cap_dma_data    = eff_cap_is_16b ? {cap_stage[0], cap_stage[1]} : {8'h00, cap_stage[0]};

    logic [1:0] pb_pio_bpos, cap_pio_bpos;
    wire        prdy_bit = play_en && ppio_en && pb_fifo_space;
    wire        crdy_bit = cap_en  && cpio_en && (cap_stage_cnt != 2'd0);

    wire        pul_bit  = pb_is_ima ? pb_pio_bpos[0] :
                           pb_is_16b ? (pb_is_be ? ~pb_pio_bpos[0] : pb_pio_bpos[0]) : 1'b1;
    wire        plr_bit  = pb_stereo ? ~(pb_is_16b ? pb_pio_bpos[1] : pb_pio_bpos[0]) : 1'b1;

    wire        cul_bit  = cap_is_ima ? cap_pio_bpos[0] :
                           cap_is_16b_fmt ? (cap_is_be ? ~cap_pio_bpos[0] : cap_pio_bpos[0]) : 1'b1;
    wire        clr_bit  = cap_stereo ? ~(cap_is_16b_fmt ? cap_pio_bpos[1] : cap_pio_bpos[0]) : 1'b1;

    wire        drs_bit  = play_dreq_int | cap_dreq_int;
    wire        ser_bit  = pur_err | cor_err;

    // -----------------------------------------------------------------------
    // 5. IMA ADPCM & G.711 Expand M10K ROMs
    // -----------------------------------------------------------------------
    logic signed [15:0] g711_exp_l, g711_exp_r;

    cs4231a_g711_expand_rom u_g711_exp (
        .clk    (clk),
        .addr_a ({pb_fmt[1], pb_stage[0]}),
        .pcm_a  (g711_exp_l),
        .addr_b ({pb_fmt[1], pb_stage[1]}),
        .pcm_b  (g711_exp_r)
    );

    logic signed [15:0] pb_ima_pred_l, pb_ima_pred_r;
    logic         [6:0] pb_ima_idx_l,  pb_ima_idx_r;
    logic         [3:0] pb_ima_r_nib;

    logic signed [15:0] cap_ima_pred_l, cap_ima_pred_r;
    logic         [6:0] cap_ima_idx_l,  cap_ima_idx_r;
    logic               cap_enc_r_pend;

    logic        [15:0] ima_step_a, ima_step_b_unused;
    logic               cap_sample_rdy;

    // Shared 1-ALU sequential IMA ADPCM encode/decode engine (9 states, 18-bit add/sub)
    (* syn_encoding = "user" *) typedef enum logic [3:0] {
        IMA_IDLE   = 4'd0,
        IMA_LOAD   = 4'd1,
        IMA_ENC1   = 4'd2,
        IMA_ENC2   = 4'd3,
        IMA_ENC3   = 4'd4,
        IMA_DEC0   = 4'd5,
        IMA_DEC1   = 4'd6,
        IMA_DEC2   = 4'd7,
        IMA_COMMIT = 4'd8
    } ima_st_t;

    (* syn_encoding = "user" *) ima_st_t     ima_st;
    logic  [1:0] ima_job; // 0=PB_L, 1=PB_R, 2=CAP_L, 3=CAP_R
    logic [15:0] ima_acc;
    logic  [3:0] ima_nib;

    wire [6:0] ima_rom_idx = (ima_job == 2'd0) ? pb_ima_idx_l :
                             (ima_job == 2'd1) ? pb_ima_idx_r :
                             (ima_job == 2'd2) ? cap_ima_idx_l : cap_ima_idx_r;

    cs4231a_ima_step_rom u_ima_pb (
        .clk    (clk),
        .addr_a (ima_rom_idx),
        .step_a (ima_step_a),
        .addr_b (7'd0),
        .step_b (ima_step_b_unused)
    );

    // -----------------------------------------------------------------------
    // 6. Single-DSP Time-Multiplexed 1.5 dB Stereo Mixer & ADC Gain Engine
    // -----------------------------------------------------------------------
    logic signed [15:0] cur_l, cur_r;
    logic signed [15:0] last_adc_l, last_adc_r;
    logic signed [15:0] hpf_prev_in_l, hpf_prev_in_r;
    logic signed [23:0] hpf_acc_l, hpf_acc_r;
    logic signed [15:0] out_reg_l, out_reg_r;
    logic signed [15:0] spkr_reg;

    assign audio_l       = out_reg_l;
    assign audio_r       = out_reg_r;
    assign spkr_mono_out = spkr_reg;

    // Dedicated reset-free 18x18 DSP (clean single-CE input regs + narrowed 25-bit barrel shifter)
    logic signed [17:0] dsp_a;
    logic signed [17:0] dsp_b;
    logic         [4:0] dsp_sh_off_d1;
    logic signed [35:0] dsp_p;
    logic         [4:0] dsp_sh_off_p;

    logic               mix_ch_en;
    logic         [5:0] mix_ch_att;
    logic signed [17:0] mix_dsp_a_next;
    logic         [4:0] mix_sh_base;

    wire signed [17:0] mix_dsp_b_next = mix_ch_en ? db1p5_mantissa(mix_ch_att[1:0]) : 18'sd0;
    wire         [4:0] mix_sh_next    = mix_ch_en ? (mix_sh_base + {1'b0, mix_ch_att[5:2]}) : 5'd4;

    always_ff @(posedge clk) begin
        if (mix_st != 5'd12) begin
            dsp_a         <= mix_dsp_a_next;
            dsp_b         <= mix_dsp_b_next;
            dsp_sh_off_d1 <= mix_sh_next;
        end
        dsp_p        <= dsp_a * dsp_b;
        dsp_sh_off_p <= dsp_sh_off_d1;
    end

    logic signed [23:0] mix_acc_l, mix_acc_r;

    wire signed [24:0] dsp_shifted   = $signed(dsp_p[35:11]) >>> dsp_sh_off_p;
    wire signed [23:0] dsp_val24     = dsp_shifted[23:0];
    wire signed [15:0] dsp_sat16     = sat16(dsp_val24);
    wire               dsp_sat_ovf   = (dsp_val24[23:15] != 9'h000) && (dsp_val24[23:15] != 9'h1FF);
    wire               dsp_huge      = (dsp_val24[23:16] != 8'h00)  && (dsp_val24[23:16] != 8'hFF);
    wire        [16:0] dsp_abs17     = dsp_val24[23] ? (-dsp_val24[16:0]) : dsp_val24[16:0];
    wire         [1:0] dsp_overrange = (dsp_huge || dsp_abs17 > 17'd38968) ? 2'b11 :
                                       dsp_sat_ovf                         ? 2'b10 :
                                       (dsp_abs17 > 17'd27570)             ? 2'b01 : 2'b00;

    // Single shared 24-bit add/sub + sat16 shared across mixer, OLB, ADC HPF, AND sequential IMA ADPCM!
    wire signed [23:0] hpf_cur_acc  = (mix_st == 5'd19) ? hpf_acc_r     : hpf_acc_l;
    wire signed [15:0] hpf_cur_prev = (mix_st == 5'd19) ? hpf_prev_in_r : hpf_prev_in_l;
    wire signed [23:0] hpf_decayed  = hpf_cur_acc - (hpf_cur_acc >>> 8);
    wire signed [16:0] hpf_delta17  = 17'(dsp_sat16) - 17'(hpf_cur_prev);
    wire               mix_is_hpf   = (mix_st == 5'd18 || mix_st == 5'd19);

    wire signed [15:0] ima_cur_pred = (ima_job == 2'd0) ? pb_ima_pred_l  :
                                      (ima_job == 2'd1) ? pb_ima_pred_r  :
                                      (ima_job == 2'd2) ? cap_ima_pred_l : cap_ima_pred_r;
    wire signed [15:0] ima_cap_samp = ima_job[0] ? last_adc_r : last_adc_l;
    wire         [6:0] ima_nxt_idx  = ima_next_index(ima_rom_idx, ima_nib);
    wire        [15:0] ima_step_sh  = (ima_st == IMA_ENC1 || ima_st == IMA_DEC2) ? ima_step_a :
                                      (ima_st == IMA_ENC2 || ima_st == IMA_DEC1) ? {1'b0, ima_step_a[15:1]} :
                                                                                   {2'b00, ima_step_a[15:2]};
    wire               ima_dec_add  = (ima_st == IMA_DEC0 && ima_nib[0]) ||
                                      (ima_st == IMA_DEC1 && ima_nib[1]) ||
                                      (ima_st == IMA_DEC2 && ima_nib[2]);

    logic signed [23:0] mix_add_lhs, mix_add_rhs;
    logic               mix_add_sub;
    always_comb begin
        if (ima_st != IMA_IDLE) begin
            unique case (ima_st)
                IMA_LOAD: begin
                    mix_add_lhs = 24'(ima_cap_samp);
                    mix_add_rhs = 24'(ima_cur_pred);
                    mix_add_sub = 1'b1;
                end
                IMA_ENC1, IMA_ENC2, IMA_ENC3: begin
                    mix_add_lhs = {8'd0, ima_acc};
                    mix_add_rhs = {8'd0, ima_step_sh};
                    mix_add_sub = 1'b1;
                end
                IMA_DEC0: begin
                    mix_add_lhs = {11'd0, ima_step_a[15:3]};
                    mix_add_rhs = ima_dec_add ? {8'd0, ima_step_sh} : 24'sd0;
                    mix_add_sub = 1'b0;
                end
                IMA_DEC1, IMA_DEC2: begin
                    mix_add_lhs = {8'd0, ima_acc};
                    mix_add_rhs = ima_dec_add ? {8'd0, ima_step_sh} : 24'sd0;
                    mix_add_sub = 1'b0;
                end
                default: begin // IMA_COMMIT
                    mix_add_lhs = 24'(ima_cur_pred);
                    mix_add_rhs = {8'd0, ima_acc};
                    mix_add_sub = ima_nib[3];
                end
            endcase
        end else begin
            mix_add_lhs = mix_is_hpf       ? hpf_decayed :
                          (mix_st == 5'd3) ? (play_en ? 24'(cur_l) : 24'sd0) :
                          (mix_st == 5'd4) ? (play_en ? 24'(cur_r) : 24'sd0) :
                          mix_st[0]        ? mix_acc_l : mix_acc_r;
            mix_add_rhs = mix_is_hpf ? 24'(hpf_delta17) : dsp_val24;
            mix_add_sub = 1'b0;
        end
    end

    wire signed [23:0] mix_add_sum  = mix_add_sub ? (mix_add_lhs - mix_add_rhs) : (mix_add_lhs + mix_add_rhs);
    wire signed [15:0] mix_add_sat  = sat16(mix_add_sum);

    // Shared L/R stereo pair selectors (single 9-way source select feeds dsp_a cleanly)
    wire               mix_lr_r     = (mix_st >= 5'd16) ? mix_st[0] : ~mix_st[0];
    wire signed [15:0] sh_aux1_ch   = mix_lr_r ? aux1_in_r  : aux1_in_l;
    wire signed [15:0] sh_aux2_ch   = mix_lr_r ? aux2_in_r  : aux2_in_l;
    wire signed [15:0] sh_line_ch   = mix_lr_r ? line_in_r  : line_in_l;
    wire signed [15:0] sh_ladc_ch   = mix_lr_r ? last_adc_r : last_adc_l;
    wire signed [15:0] sh_mic_ch    = mix_lr_r ? mic_in_r   : mic_in_l;
    wire signed [15:0] sh_pmix_ch   = mix_lr_r ? out_reg_r  : out_reg_l;
    wire signed [15:0] sh_mic_10x_s = (sh_mic_ch > 16'sd3276)  ? 16'sd32767 :
                                      (sh_mic_ch < -16'sd3276) ? $signed(16'h8000) :
                                      16'((17'(sh_mic_ch) <<< 3) + (17'(sh_mic_ch) <<< 1));
    wire signed [15:0] sh_mic_sel   = mix_reg_val[5] ? sh_mic_10x_s : sh_mic_ch;

    always_comb begin
        logic signed [17:0] mono_mix;
        logic         [5:0] xctl_att;
        logic         [4:0] adc_att;
        logic         [3:0] src_sel;

        mono_mix = (18'($signed(mix_acc_l[15:0])) + 18'($signed(mix_acc_r[15:0]))) >>> 1;
        if (mode2_en && mix_reg_val[5])
            mono_mix = mono_mix + (18'(mono_in) >>> 1);
        xctl_att = ((6'd63 - xctl_pot) >> 1) + (olb_en ? 6'd0 : 6'd2);
        adc_att  = 5'd16 - {1'b0, mix_reg_val[3:0]};

        mix_ch_en   = 1'b0;
        mix_ch_att  = 6'd0;
        mix_sh_base = 5'd4;
        src_sel     = 4'd0;

        unique case (mix_st)
            5'd1, 5'd2: begin
                mix_ch_en  = mix_reg_val[0];
                mix_ch_att = mix_reg_val[7:2];
                src_sel    = 4'd0;
            end
            5'd3, 5'd4: begin
                mix_ch_en  = !mix_reg_val[7];
                mix_ch_att = mix_reg_val[5:0];
                src_sel    = 4'd1;
            end
            5'd5, 5'd6: begin
                mix_ch_en   = !mix_reg_val[7];
                mix_ch_att  = {1'b0, mix_reg_val[4:0]};
                mix_sh_base = 5'd2;
                src_sel     = 4'd2;
            end
            5'd7, 5'd8: begin
                mix_ch_en   = !mix_reg_val[7];
                mix_ch_att  = {1'b0, mix_reg_val[4:0]};
                mix_sh_base = 5'd2;
                src_sel     = 4'd3;
            end
            5'd9, 5'd10: begin
                mix_ch_en   = mode2_en && !mix_reg_val[7];
                mix_ch_att  = {1'b0, mix_reg_val[4:0]};
                mix_sh_base = 5'd2;
                src_sel     = 4'd4;
            end
            5'd11: begin
                mix_ch_en  = !(mode2_en && mix_reg_val[7]);
                mix_ch_att = mode2_en ? {1'b0, mix_reg_val[3:0], 1'b0} : 6'd0;
                src_sel    = 4'd5;
            end
            5'd13, 5'd14: begin
                mix_ch_en  = 1'b1;
                mix_ch_att = olb_en ? 6'd0 : 6'd2;
                src_sel    = 4'd1;
            end
            5'd15: begin
                mix_ch_en  = (xctl_pot != 6'd0);
                mix_ch_att = xctl_att;
                src_sel    = 4'd6;
            end
            5'd16, 5'd17: begin
                mix_ch_en   = 1'b1;
                mix_ch_att  = {1'b0, adc_att};
                mix_sh_base = 5'd0;
                unique case (mix_reg_val[7:6])
                    2'b00: src_sel = 4'd4; // LINE
                    2'b01: src_sel = 4'd2; // AUX1
                    2'b10: src_sel = 4'd7; // MIC
                    2'b11: src_sel = 4'd8; // POST-MIX
                endcase
            end
            default: ;
        endcase

        unique case (src_sel)
            4'd0:    mix_dsp_a_next = 18'(sh_ladc_ch);
            4'd1:    mix_dsp_a_next = 18'(mix_add_sat);
            4'd2:    mix_dsp_a_next = 18'(sh_aux1_ch);
            4'd3:    mix_dsp_a_next = 18'(sh_aux2_ch);
            4'd4:    mix_dsp_a_next = 18'(sh_line_ch);
            4'd5:    mix_dsp_a_next = 18'(mono_in);
            4'd6:    mix_dsp_a_next = mono_mix;
            4'd7:    mix_dsp_a_next = 18'(sh_mic_sel);
            default: mix_dsp_a_next = 18'(sh_pmix_ch);
        endcase
    end

    // Capture serializer byte selector (reads PCM directly from last_adc_l/r; G.711/IMA from cap_enc_b0/1)
    logic [7:0] cap_wr_byte_mux;
    always_comb begin
        unique case (cap_fmt)
            3'b000: cap_wr_byte_mux = (cap_enc_idx[0] ? last_adc_r[15:8] : last_adc_l[15:8]) ^ 8'h80;
            3'b001, 3'b011, 3'b101: cap_wr_byte_mux = cap_enc_idx[0] ? cap_enc_b1 : cap_enc_b0;
            3'b010: begin
                unique case (cap_enc_idx[1:0])
                    2'd0: cap_wr_byte_mux = last_adc_l[7:0];
                    2'd1: cap_wr_byte_mux = last_adc_l[15:8];
                    2'd2: cap_wr_byte_mux = last_adc_r[7:0];
                    2'd3: cap_wr_byte_mux = last_adc_r[15:8];
                endcase
            end
            default: begin
                unique case (cap_enc_idx[1:0])
                    2'd0: cap_wr_byte_mux = last_adc_l[15:8];
                    2'd1: cap_wr_byte_mux = last_adc_l[7:0];
                    2'd2: cap_wr_byte_mux = last_adc_r[15:8];
                    2'd3: cap_wr_byte_mux = last_adc_r[7:0];
                endcase
            end
        endcase
    end

    // Capture G.711 encoder (1-cycle registered ITU-T u-Law/A-Law encoder; last_adc_l latched 1 cycle before cap_sample_rdy)
    wire signed [15:0] cap_g711_in  = cap_sample_rdy ? last_adc_r : last_adc_l;
    logic        [7:0] cap_g711_out;
    always_ff @(posedge clk) begin
        cap_g711_out <= pcm16_to_g711(cap_g711_in, cap_fmt[1]);
    end

    // Shared playback sample format unpackers & ISA port range decodes
    wire hit_wss_cfg = (io_port[15:2] == 14'h020B); // 0x082C..0x082F
    wire hit_wss_cod = (io_port[15:2] == 14'h020C); // 0x0830..0x0833

    logic signed [15:0] pb_sl_c, pb_sr_raw_c;
    always_comb begin
        unique case (pb_fmt)
            3'b000: begin
                pb_sl_c     = $signed({pb_stage[0] ^ 8'h80, 8'h00});
                pb_sr_raw_c = $signed({pb_stage[1] ^ 8'h80, 8'h00});
            end
            3'b001, 3'b011: begin
                pb_sl_c     = g711_exp_l;
                pb_sr_raw_c = g711_exp_r;
            end
            3'b010: begin
                pb_sl_c     = $signed({pb_stage[1], pb_stage[0]});
                pb_sr_raw_c = $signed({pb_stage[3], pb_stage[2]});
            end
            default: begin
                pb_sl_c     = $signed({pb_stage[0], pb_stage[1]});
                pb_sr_raw_c = $signed({pb_stage[2], pb_stage[3]});
            end
        endcase
    end
    wire signed [15:0] pb_sr_c = pb_stereo ? pb_sr_raw_c : pb_sl_c;

    // -----------------------------------------------------------------------
    // 7. Combinational ISA Readback (0x82C..0x833)
    // -----------------------------------------------------------------------
    always_comb begin
        rdata = 8'hFF;
        if (hit_wss_cfg) begin
            if (io_port[1:0] == 2'd3)
                rdata = {1'b0, irq, 6'h04};
            else
                rdata = wss_cfg;
        end else if (hit_wss_cod) begin
            unique case (io_port[1:0])
                2'd0: rdata = iaddr & 8'h7F;
                2'd1: begin
                    unique case (idx)
                        5'd11:   rdata = {cor_err, pur_err, aci_active, drs_bit, orr_bits, orl_bits};
                        5'd12:   rdata = {1'b1, r_mode2, 2'b00, 4'hA};
                        5'd22,
                        5'd27,
                        5'd29:   rdata = 8'h00;
                        5'd24:   rdata = {1'b0, r_i24};
                        5'd25:   rdata = 8'hA0;
                        default: rdata = host_ireg_val;
                    endcase
                end
                2'd2: rdata = {cul_bit, clr_bit, crdy_bit, ser_bit, pul_bit, plr_bit, prdy_bit, int_flag};
                2'd3: rdata = (cap_en && cpio_en && cap_stage_cnt != 2'd0) ? cap_stage[0] : 8'h00;
            endcase
        end
    end

    // -----------------------------------------------------------------------
    // 8. Main Sequential Codec, FIFO, Timer, & Mixer Pipeline
    // -----------------------------------------------------------------------
    always_ff @(posedge clk) begin
        sample_tick    <= 1'b0;
        mix_start      <= 1'b0;
        cap_sample_rdy <= 1'b0;
        pb_wr_en       <= 1'b0;
        cap_wr_en      <= 1'b0;

        if (rst) begin
            wss_cfg           <= 8'h00;
            iaddr             <= 8'h00;
            r_i8              <= 8'h00;
            r_i9              <= 8'h08;
            r_i10_xctl        <= 2'b00;
            r_i10_ien         <= 1'b0;
            r_mode2           <= 1'b0;
            r_i14             <= 8'h00;
            r_i15             <= 8'h00;
            r_i16             <= 8'h00;
            r_i17_hpf         <= 1'b0;
            r_i17_apar        <= 1'b0;
            r_i20             <= 8'h00;
            r_i21             <= 8'h00;
            r_i23_acf         <= 1'b0;
            r_i24             <= 7'd0;
            r_i26_mim         <= 1'b1;
            r_i28_hi          <= 4'h0;
            r_i30             <= 8'h00;
            r_i31             <= 8'h00;
            ireg_wr_mask      <= 32'd0;
            host_byp_v        <= 1'b0;
            mix_byp_v         <= 1'b0;
            mix_reg_cur       <= 5'd13;

            phase_acc         <= 24'd0;
            timer_acc         <= 24'd0;
            timer_cnt         <= 16'd0;

            aci_samples_rem   <= 8'd0;
            prev_cal_nonzero  <= 1'b1;
            pur_err           <= 1'b0;
            cor_err           <= 1'b0;
            orl_bits          <= 2'b00;
            orr_bits          <= 2'b00;
            int_mode1_flag    <= 1'b0;
            xctl_pot          <= 6'd32;

            pb_wr_ptr         <= 7'd0;
            pb_cmt_ptr        <= 7'd0;
            pb_rd_ptr         <= 7'd0;
            pb_pend_valid     <= 1'b0;
            pb_prefetch_busy  <= 1'b0;
            pb_stage_cnt      <= 3'd0;
            pb_cnt            <= 16'd0;
            pb_started        <= 1'b0;
            pb_ima_nib_odd    <= 1'b0;
            pb_dma_bpos       <= 2'd0;
            pb_pio_bpos       <= 2'd0;

            cap_wr_ptr        <= 7'd0;
            cap_cmt_ptr       <= 7'd0;
            cap_rd_ptr        <= 7'd0;
            cap_prefetch_busy <= 1'b0;
            cap_stage_cnt     <= 2'd0;
            cap_enc_cnt       <= 3'd0;
            cap_enc_idx       <= 3'd0;
            cap_cnt           <= 16'd0;
            cap_ima_nib_odd   <= 1'b0;
            cap_ima_byte_mod  <= 2'd0;
            cap_acf_frozen    <= 1'b0;
            cap_dma_burst_rem <= 3'd0;
            cap_pio_bpos      <= 2'd0;

            ima_st            <= IMA_IDLE;
            ima_job           <= 2'd0;
            cap_enc_r_pend    <= 1'b0;

            out_reg_l         <= 16'sd0;
            out_reg_r         <= 16'sd0;
            spkr_reg          <= 16'sd0;
            sample_tog        <= 1'b0;
            mix_st            <= 5'd0;
        end else begin
            logic [24:0] next_phase;
            logic        pb_push_req;
            logic  [7:0] pb_push_byte;
            logic        pb_push_pio;
            logic        pb_push_16b_hi;
            logic        cap_cnt_dec;

            mix_reg_cur <= ireg_mix_raddr;
            host_byp_v  <= ireg_wr_en && (idx == ireg_host_raddr);
            mix_byp_v   <= ireg_wr_en && (idx == ireg_mix_raddr);
            if (ireg_wr_en) begin
                ireg_wr_mask[idx] <= 1'b1;
                ireg_last_wdata   <= ireg_wr_data;
            end

            if (pb_wr_en)  pb_cmt_ptr  <= pb_cmt_ptr + 7'd1;
            if (cap_wr_en) cap_cmt_ptr <= cap_cmt_ptr + 7'd1;

            // A. Sample Rate & High-Resolution Timer Accumulators
            next_phase = {1'b0, phase_acc} + {1'b0, phase_inc_q};
            phase_acc  <= next_phase[23:0];
            if (next_phase[24]) begin
                sample_tick <= 1'b1;
                if (aci_samples_rem != 8'd0)
                    aci_samples_rem <= aci_samples_rem - 8'd1;
            end

            if (timer_en) begin
                logic [24:0] next_tacc;
                logic [23:0] tinc;
                tinc      = r_i8[0] ? TIMER_INC_XTAL2 : TIMER_INC_XTAL1;
                next_tacc = {1'b0, timer_acc} + {1'b0, tinc};
                timer_acc <= next_tacc[23:0];
                if (next_tacc[24]) begin
                    if (timer_cnt == 16'd0) begin
                        timer_cnt <= {r_i21, r_i20};
                        r_i24[6]  <= 1'b1; // TI
                    end else begin
                        timer_cnt <= timer_cnt - 16'd1;
                    end
                end
            end

            // B. Playback FIFO Push (single shared write commit)
            pb_push_req    = 1'b0;
            pb_push_byte   = 8'h00;
            pb_push_pio    = 1'b0;
            pb_push_16b_hi = 1'b0;

            if (pb_pend_valid) begin
                pb_pend_valid <= 1'b0;
                pb_push_req   = 1'b1;
                pb_push_byte  = pb_pend_byte;
            end else if (eff_play_dack) begin
                pb_push_req    = 1'b1;
                pb_push_byte   = play_is_16b ? play_dma_data[15:8] : play_dma_data[7:0];
                pb_push_16b_hi = play_is_16b;
            end else if (cs && we && io_port == 16'h0833 && play_en && ppio_en) begin
                pb_push_req  = 1'b1;
                pb_push_byte = wdata;
                pb_push_pio  = 1'b1;
            end

            if (pb_push_req) begin
                if (pb_ram_not_full) begin
                    logic pb_unit_done;
                    pb_unit_done = ({1'b0, pb_dma_bpos} + 3'd1 >= pb_dma_unit);
                    pb_wr_en     <= 1'b1;
                    pb_wr_addr   <= pb_wr_ptr[5:0];
                    pb_wr_data   <= pb_push_byte;
                    pb_wr_ptr    <= pb_wr_ptr + 7'd1;
                    if (pb_push_16b_hi) begin
                        pb_pend_valid <= 1'b1;
                        pb_pend_byte  <= play_dma_data[7:0];
                    end
                    if (pb_push_pio) begin
                        pb_pio_bpos <= ({1'b0, pb_pio_bpos} + 3'd1 >= pb_dma_unit) ? 2'd0 : (pb_pio_bpos + 2'd1);
                    end else begin
                        pb_dma_bpos <= pb_unit_done ? 2'd0 : (pb_dma_bpos + 2'd1);
                        if (pb_unit_done) begin
                            if (pb_cnt == 16'd0) begin
                                pb_cnt         <= {r_i14, r_i15};
                                r_i24[4]       <= 1'b1; // PI
                                int_mode1_flag <= 1'b1;
                            end else begin
                                pb_cnt <= pb_cnt - 16'd1;
                            end
                        end
                    end
                end else begin
                    r_i24[1] <= 1'b1;
                    pur_err  <= 1'b1;
                end
            end

            // C. Playback Stage Refill & Sample Tick Consumption
            begin
                logic [2:0] pop_pb, rem_cnt;
                logic       push_stage;
                logic       cur_clr, cur_l_ima, cur_r_ima, cur_pcm_ld;
                logic       ima_acc_ld, ima_acc_abs;
                pop_pb      = 3'd0;
                push_stage  = pb_prefetch_busy;
                cur_clr     = 1'b0;
                cur_l_ima   = 1'b0;
                cur_r_ima   = 1'b0;
                cur_pcm_ld  = 1'b0;
                ima_acc_ld  = 1'b0;
                ima_acc_abs = 1'b0;

                // Shared 1-ALU sequential IMA ADPCM engine (reuses mix_add_sum / mix_add_sat!)
                unique case (ima_st)
                    IMA_IDLE: ;
                    IMA_LOAD: begin
                        if (ima_job[1]) begin
                            ima_nib     <= {mix_add_sum[23], 3'b000};
                            ima_acc_ld  = 1'b1;
                            ima_acc_abs = 1'b1;
                            ima_st      <= IMA_ENC1;
                        end else begin
                            ima_st <= IMA_DEC0;
                        end
                    end
                    IMA_ENC1: begin
                        if (!mix_add_sum[23]) begin ima_nib[2] <= 1'b1; ima_acc_ld = 1'b1; end
                        ima_st <= IMA_ENC2;
                    end
                    IMA_ENC2: begin
                        if (!mix_add_sum[23]) begin ima_nib[1] <= 1'b1; ima_acc_ld = 1'b1; end
                        ima_st <= IMA_ENC3;
                    end
                    IMA_ENC3: begin
                        if (!mix_add_sum[23]) ima_nib[0] <= 1'b1;
                        ima_st <= IMA_DEC0;
                    end
                    IMA_DEC0: begin ima_acc_ld = 1'b1; ima_st <= IMA_DEC1; end
                    IMA_DEC1: begin ima_acc_ld = 1'b1; ima_st <= IMA_DEC2; end
                    IMA_DEC2: begin ima_acc_ld = 1'b1; ima_st <= IMA_COMMIT; end
                    IMA_COMMIT: begin
                        unique case (ima_job)
                            2'd0: begin
                                cur_l_ima     = 1'b1;
                                pb_ima_pred_l <= apar_en ? 16'sd0 : mix_add_sat;
                                pb_ima_idx_l  <= ima_nxt_idx;
                                if (pb_stereo) begin
                                    ima_job <= 2'd1;
                                    ima_nib <= pb_ima_r_nib;
                                    ima_st  <= IMA_LOAD;
                                end else begin
                                    cur_r_ima = 1'b1;
                                    mix_start <= 1'b1;
                                    ima_st    <= IMA_IDLE;
                                end
                            end
                            2'd1: begin
                                cur_r_ima     = 1'b1;
                                pb_ima_pred_r <= apar_en ? 16'sd0 : mix_add_sat;
                                pb_ima_idx_r  <= ima_nxt_idx;
                                mix_start     <= 1'b1;
                                ima_st        <= IMA_IDLE;
                            end
                            2'd2: begin
                                cap_ima_pred_l <= mix_add_sat;
                                cap_ima_idx_l  <= ima_nxt_idx;
                                if (cap_stereo) begin
                                    cap_ima_hi_nib <= ima_nib;
                                    ima_job        <= 2'd3;
                                    ima_st         <= IMA_LOAD;
                                end else if (!cap_ima_nib_odd) begin
                                    cap_ima_hi_nib  <= ima_nib;
                                    cap_ima_nib_odd <= 1'b1;
                                    ima_st          <= IMA_IDLE;
                                end else begin
                                    cap_ima_nib_odd  <= 1'b0;
                                    cap_enc_b0       <= {cap_ima_hi_nib, ima_nib};
                                    cap_enc_cnt      <= 3'd1;
                                    cap_enc_idx      <= 3'd0;
                                    cap_ima_byte_mod <= cap_ima_byte_mod + 2'd1;
                                    if (cap_ima_byte_mod == 2'd3 && acf_en)
                                        cap_acf_frozen <= 1'b1;
                                    ima_st <= IMA_IDLE;
                                end
                            end
                            default: begin
                                cap_ima_pred_r   <= mix_add_sat;
                                cap_ima_idx_r    <= ima_nxt_idx;
                                cap_enc_b0       <= {cap_ima_hi_nib, ima_nib};
                                cap_enc_cnt      <= 3'd1;
                                cap_enc_idx      <= 3'd0;
                                cap_ima_byte_mod <= cap_ima_byte_mod + 2'd1;
                                if (cap_ima_byte_mod == 2'd3 && acf_en)
                                    cap_acf_frozen <= 1'b1;
                                ima_st <= IMA_IDLE;
                            end
                        endcase
                    end
                    default: ima_st <= IMA_IDLE;
                endcase

                if (ima_acc_ld)
                    ima_acc <= (ima_acc_abs && mix_add_sum[23]) ? 16'(-mix_add_sum) : mix_add_sum[15:0];

                if (sample_tick) begin
                    if (!play_en || !pb_is_ima || pb_stage_cnt < pb_frame_bytes)
                        mix_start <= 1'b1;
                    if (play_en) begin
                        if (pb_stage_cnt >= pb_frame_bytes) begin
                            pb_started <= 1'b1;

                            if (pb_fmt == 3'b101) begin
                                ima_job <= 2'd0;
                                ima_nib <= (!pb_stereo && pb_ima_nib_odd) ? pb_stage[0][3:0] : pb_stage[0][7:4];
                                ima_st  <= IMA_LOAD;
                                if (pb_stereo) begin
                                    pb_ima_r_nib <= pb_stage[0][3:0];
                                    pop_pb       = 3'd1;
                                end else if (pb_ima_nib_odd) begin
                                    pb_ima_nib_odd <= 1'b0;
                                    pop_pb         = 3'd1;
                                end else begin
                                    pb_ima_nib_odd <= 1'b1;
                                    pop_pb         = 3'd0;
                                end
                            end else begin
                                cur_pcm_ld = 1'b1;
                                pop_pb     = pb_frame_bytes;
                            end
                        end else if (pb_started) begin
                            r_i24[0] <= 1'b1; // PU
                            pur_err  <= 1'b1;
                            if (dacz_en) cur_clr = 1'b1;
                        end
                    end
                end

                // Single-site cur_l / cur_r commit (also cleared on I9 play_en toggle below)
                if (cs && we && hit_wss_cod && io_port[1:0] == 2'd1 && idx == 5'd9 && (wdata[0] != r_i9[0]))
                    cur_clr = 1'b1;

                if (cur_clr)         cur_l <= 16'sd0;
                else if (cur_l_ima)  cur_l <= mix_add_sat;
                else if (cur_pcm_ld) cur_l <= pb_sl_c;

                if (cur_clr)         cur_r <= 16'sd0;
                else if (cur_r_ima)  cur_r <= mix_add_sat;
                else if (cur_pcm_ld) cur_r <= pb_sr_c;

                rem_cnt = pb_stage_cnt - pop_pb;
                if (pop_pb != 3'd0 || push_stage) begin
                    if (pop_pb == 3'd1) begin
                        pb_stage[0] <= pb_stage[1];
                        pb_stage[1] <= pb_stage[2];
                        pb_stage[2] <= pb_stage[3];
                    end else if (pop_pb == 3'd2) begin
                        pb_stage[0] <= pb_stage[2];
                        pb_stage[1] <= pb_stage[3];
                    end
                    if (push_stage)
                        pb_stage[rem_cnt[1:0]] <= pb_mem_q;
                    pb_stage_cnt <= rem_cnt + {2'd0, push_stage};
                end

                if (pb_prefetch_busy) begin
                    pb_prefetch_busy <= 1'b0;
                end else if (pb_ram_avail && rem_cnt < 3'd4) begin
                    pb_rd_ptr        <= pb_rd_ptr + 7'd1;
                    pb_prefetch_busy <= 1'b1;
                end
            end

            // D. Capture Sample Encoding & FIFO Push/Pop
            if (cap_enc_r_pend) begin
                cap_enc_r_pend <= 1'b0;
                cap_enc_b1     <= cap_g711_out;
                cap_enc_cnt    <= 3'd2;
                cap_enc_idx    <= 3'd0;
            end else if (cap_sample_rdy && cap_en && !cap_acf_frozen) begin
                unique case (cap_fmt)
                    3'b000: begin
                        cap_enc_cnt <= cap_stereo ? 3'd2 : 3'd1;
                        cap_enc_idx <= 3'd0;
                    end
                    3'b001, 3'b011: begin
                        cap_enc_b0 <= cap_g711_out;
                        if (cap_stereo) cap_enc_r_pend <= 1'b1;
                        else begin cap_enc_cnt <= 3'd1; cap_enc_idx <= 3'd0; end
                    end
                    3'b010, 3'b110: begin
                        cap_enc_cnt <= cap_stereo ? 3'd4 : 3'd2;
                        cap_enc_idx <= 3'd0;
                    end
                    3'b101: begin
                        ima_job <= 2'd2;
                        ima_st  <= IMA_LOAD;
                    end
                    default: begin
                        cap_enc_cnt <= cap_stereo ? 3'd4 : 3'd2;
                        cap_enc_idx <= 3'd0;
                    end
                endcase
            end else if (cap_enc_idx < cap_enc_cnt) begin
                if (cap_ram_not_full) begin
                    cap_wr_en   <= 1'b1;
                    cap_wr_addr <= cap_wr_ptr[5:0];
                    cap_wr_data <= cap_wr_byte_mux;
                    cap_wr_ptr  <= cap_wr_ptr + 7'd1;
                end else begin
                    r_i24[2] <= 1'b1; // CO
                    cor_err  <= 1'b1;
                end
                cap_enc_idx <= cap_enc_idx + 3'd1;
            end

            if (!acf_en)
                cap_acf_frozen <= 1'b0;

            cap_cnt_dec = 1'b0;
            begin
                logic [1:0] pop_cap, crem;
                logic       push_cap;
                pop_cap  = 2'd0;
                push_cap = cap_prefetch_busy;

                if (eff_cap_dack && cap_dma_burst_rem != 3'd0) begin
                    logic [1:0] step_c;
                    step_c  = (eff_cap_is_16b && cap_dma_burst_rem >= 3'd2 && cap_stage_cnt == 2'd2) ? 2'd2 : 2'd1;
                    pop_cap = step_c;
                    if (cap_dma_burst_rem <= {1'b0, step_c}) begin
                        cap_dma_burst_rem <= 3'd0;
                        cap_cnt_dec       = 1'b1;
                    end else begin
                        cap_dma_burst_rem <= cap_dma_burst_rem - {1'b0, step_c};
                    end
                end else if (cs && !we && io_port == 16'h0833 && cap_en) begin
                    if (cpio_en && cap_stage_cnt != 2'd0) begin
                        logic [1:0] cap_pio_next;
                        logic       cap_pio_wrap;
                        cap_pio_next = cap_pio_bpos + 2'd1;
                        cap_pio_wrap = ({1'b0, cap_pio_bpos} + 3'd1 >= cap_dma_unit);
                        pop_cap      = 2'd1;
                        cap_pio_bpos <= cap_pio_wrap ? 2'd0 : cap_pio_next;
                        if (cap_pio_wrap) cap_cnt_dec = 1'b1;
                    end else if (cpio_en && cap_stage_cnt == 2'd0) begin
                        r_i24[3] <= 1'b1; // CU
                    end
                end else if (cap_en && !cpio_en && cap_dma_burst_rem == 3'd0 && cap_total_cnt >= {4'd0, cap_dma_unit}) begin
                    cap_dma_burst_rem <= cap_dma_unit;
                end

                if (cap_cnt_dec) begin
                    if (cap_cnt == 16'd0) begin
                        cap_cnt        <= {r_i30, r_i31};
                        r_i24[5]       <= 1'b1; // CI
                        int_mode1_flag <= 1'b1;
                    end else begin
                        cap_cnt <= cap_cnt - 16'd1;
                    end
                end

                crem = cap_stage_cnt - pop_cap;
                if (pop_cap != 2'd0 || push_cap) begin
                    if (crem == 2'd1)
                        cap_stage[0] <= cap_stage[pop_cap[0]];
                    if (push_cap)
                        cap_stage[crem[0]] <= cap_mem_q;
                    cap_stage_cnt <= crem + {1'b0, push_cap};
                end

                if (cap_prefetch_busy) begin
                    cap_prefetch_busy <= 1'b0;
                end else if (cap_ram_avail_cnt != 7'd0 && crem < 2'd2) begin
                    cap_rd_ptr        <= cap_rd_ptr + 7'd1;
                    cap_prefetch_busy <= 1'b1;
                end
            end

            // E. Single-DSP Time-Multiplexed 1.5 dB Stereo Mixer & ADC Pipeline
            if (mix_start) begin
                mix_st <= 5'd1;
            end else if (mix_st != 5'd0) begin
                // Independent per-channel accumulators avoid priority-chain muxes
                if (mix_st == 5'd1)
                    mix_acc_l <= 24'sd0;
                else if (mix_st == 5'd5 || mix_st == 5'd7 || mix_st == 5'd9 || mix_st == 5'd11)
                    mix_acc_l <= mix_add_sum;
                else if (mix_st == 5'd13)
                    mix_acc_l <= 24'(mix_add_sat);

                if (mix_st == 5'd1)
                    mix_acc_r <= 24'sd0;
                else if (mix_st == 5'd6 || mix_st == 5'd8 || mix_st == 5'd10 || mix_st == 5'd12)
                    mix_acc_r <= mix_add_sum;
                else if (mix_st == 5'd14)
                    mix_acc_r <= 24'(mix_add_sat);

                if (mix_st == 5'd15) begin
                    out_reg_l <= dsp_sat16;
                end else if (mix_st == 5'd16) begin
                    out_reg_r <= dsp_sat16;
                end else if (mix_st == 5'd17) begin
                    spkr_reg   <= dsp_sat16;
                    sample_tog <= ~sample_tog;
                end else if (mix_st == 5'd18) begin
                    orl_bits <= dsp_overrange;
                    if (hpf_en) begin
                        hpf_prev_in_l <= dsp_sat16;
                        hpf_acc_l     <= mix_add_sum;
                        last_adc_l    <= mix_add_sat;
                    end else begin
                        last_adc_l    <= dsp_sat16;
                    end
                end else if (mix_st == 5'd19) begin
                    orr_bits <= dsp_overrange;
                    if (hpf_en) begin
                        hpf_prev_in_r <= dsp_sat16;
                        hpf_acc_r     <= mix_add_sum;
                        last_adc_r    <= mix_add_sat;
                    end else begin
                        last_adc_r    <= dsp_sat16;
                    end
                    cap_sample_rdy <= 1'b1;
                end

                mix_st <= (mix_st == 5'd19) ? 5'd0 : (mix_st + 5'd1);
            end

            // F. ISA I/O Read Side Effects (Clear latched PUR/COR on I11 read)
            if (cs && !we && io_port == 16'h0831 && idx == 5'd11) begin
                pur_err <= 1'b0;
                cor_err <= 1'b0;
            end

            // G. ISA I/O Register Writes
            if (cs && we) begin
                if (hit_wss_cfg && io_port[1:0] != 2'd3) begin
                    wss_cfg <= wdata;
                end else if (hit_wss_cod) begin
                    unique case (io_port[1:0])
                        2'd0: begin
                            if (iaddr[6] && !wdata[6]) begin
                                unique case (r_i9[4:3])
                                    2'b00: begin
                                        aci_samples_rem  <= prev_cal_nonzero ? 8'd40 : 8'd0;
                                        prev_cal_nonzero <= 1'b0;
                                    end
                                    2'b01: begin aci_samples_rem <= 8'd136; prev_cal_nonzero <= 1'b1; end
                                    2'b10: begin aci_samples_rem <= 8'd40;  prev_cal_nonzero <= 1'b1; end
                                    2'b11: begin aci_samples_rem <= 8'd168; prev_cal_nonzero <= 1'b1; end
                                endcase
                            end
                            iaddr <= wdata & 8'h7F;
                        end

                        2'd1: begin
                            unique case (idx)
                                5'd8: if (ireg_wr_en) r_i8 <= ireg_wr_data;

                                5'd9: begin
                                    logic old_pen, old_cen;
                                    old_pen = r_i9[0];
                                    old_cen = r_i9[1];
                                    r_i9    <= ireg_wr_data;

                                    if (wdata[0] != old_pen) begin
                                        pb_started      <= 1'b0;
                                        pb_ima_pred_l   <= 16'sd0;
                                        pb_ima_pred_r   <= 16'sd0;
                                        pb_ima_idx_l    <= 7'd0;
                                        pb_ima_idx_r    <= 7'd0;
                                        if (ima_st != IMA_IDLE && !ima_job[1])
                                            ima_st <= IMA_IDLE;
                                        pb_ima_nib_odd  <= 1'b0;
                                        pb_dma_bpos     <= 2'd0;
                                        if (wdata[0]) begin
                                            pb_cnt      <= {r_i14, r_i15};
                                            pb_pio_bpos <= 2'd0;
                                        end else begin
                                            pb_wr_ptr        <= 7'd0;
                                            pb_cmt_ptr       <= 7'd0;
                                            pb_rd_ptr        <= 7'd0;
                                            pb_wr_en         <= 1'b0;
                                            pb_pend_valid    <= 1'b0;
                                            pb_prefetch_busy <= 1'b0;
                                            pb_stage_cnt     <= 3'd0;
                                        end
                                    end

                                    if (wdata[1] != old_cen) begin
                                        cap_wr_ptr        <= 7'd0;
                                        cap_cmt_ptr       <= 7'd0;
                                        cap_rd_ptr        <= 7'd0;
                                        cap_wr_en         <= 1'b0;
                                        cap_prefetch_busy <= 1'b0;
                                        cap_stage_cnt     <= 2'd0;
                                        cap_enc_cnt       <= 3'd0;
                                        cap_enc_idx       <= 3'd0;
                                        cap_dma_burst_rem <= 3'd0;
                                        cap_ima_pred_l    <= 16'sd0;
                                        cap_ima_pred_r    <= 16'sd0;
                                        cap_ima_idx_l     <= 7'd0;
                                        cap_ima_idx_r     <= 7'd0;
                                        if (ima_st != IMA_IDLE && ima_job[1])
                                            ima_st <= IMA_IDLE;
                                        cap_enc_r_pend    <= 1'b0;
                                        cap_ima_nib_odd   <= 1'b0;
                                        cap_ima_byte_mod  <= 2'd0;
                                        cap_acf_frozen    <= 1'b0;
                                        if (wdata[1]) begin
                                            cap_cnt      <= {r_i30, r_i31};
                                            cap_pio_bpos <= 2'd0;
                                        end
                                    end
                                end

                                5'd10: begin
                                    if (!r_i10_xctl[0] && wdata[6])
                                        xctl_pot <= 6'd0;
                                    else if (r_i10_xctl[1] && !wdata[7] && xctl_pot != 6'd63)
                                        xctl_pot <= xctl_pot + 6'd1;
                                    r_i10_xctl <= wdata[7:6];
                                    r_i10_ien  <= wdata[1];
                                end

                                5'd12: r_mode2 <= wdata[6];

                                5'd14: begin
                                    r_i14  <= wdata;
                                    pb_cnt <= {wdata, r_i15};
                                end
                                5'd15: begin
                                    r_i15 <= wdata;
                                    if (!mode2_en)
                                        cap_cnt[7:0] <= wdata;
                                end

                                5'd16: begin
                                    if (!r_i16[6] && wdata[6])
                                        timer_cnt <= {r_i21, r_i20};
                                    r_i16 <= ireg_wr_data;
                                end

                                5'd17: begin
                                    r_i17_hpf  <= wdata[0];
                                    r_i17_apar <= wdata[2];
                                    if (wdata[2]) begin
                                        pb_ima_pred_l <= 16'sd0;
                                        pb_ima_pred_r <= 16'sd0;
                                    end
                                end

                                5'd20: begin
                                    r_i20     <= wdata;
                                    timer_cnt <= {r_i21, wdata};
                                end
                                5'd21: r_i21     <= wdata;
                                5'd23: r_i23_acf <= wdata[0];

                                5'd24: begin
                                    r_i24 <= r_i24 & wdata[6:0];
                                    if ((r_i24[6:4] & wdata[6:4]) == 3'b000)
                                        int_mode1_flag <= 1'b0;
                                end

                                5'd26: r_i26_mim <= wdata[7];
                                5'd28: if (ireg_wr_en) r_i28_hi <= wdata[7:4];

                                5'd30: begin
                                    r_i30   <= wdata;
                                    cap_cnt <= {wdata, r_i31};
                                end
                                5'd31: r_i31 <= wdata;

                                default: ;
                            endcase
                        end

                        2'd2: begin
                            int_mode1_flag <= 1'b0;
                            r_i24[6:4]     <= 3'b000;
                        end

                        default: ;
                    endcase
                end
            end
        end
    end

`ifdef VERILATOR
    initial begin
        for (int i = 0; i < 32; i++) begin
            ireg_ram_host[i] = 8'h00;
            ireg_ram_mix[i]  = 8'h00;
        end
        for (int i = 0; i < 64; i++) begin
            pb_mem[i]  = 8'h00;
            cap_mem[i] = 8'h00;
        end
    end
`endif

    initial begin
        for (int b = 0; b < 4; b++) pb_stage[b] = 8'h00;
        cap_stage[0] = 8'h00;
        cap_stage[1] = 8'h00;
    end

endmodule
