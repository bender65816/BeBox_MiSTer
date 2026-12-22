// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  tb_cs4231a_audio.cpp -- Comprehensive Hardware-Accuracy Unit Testbench for
//                          Crystal CS4231A, 1.5 dB Mixer, BeBox XCTL Speaker
//                          Pot, LTC2308 ADC Bridge, & 24.576 MHz Resampler
//============================================================================

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "Vtb_audio_harness.h"
#include "verilated.h"

struct DualClkSim {
    Vtb_audio_harness *dut;
    // Exact integer clock periods in picoseconds:
    //   clk_sys   = 33.333 MHz -> half-period = 15,000 ps
    //   clk_audio = 24.576 MHz -> half-period = 20,345 ps
    static constexpr uint64_t SYS_HALF_PS = 15000;
    static constexpr uint64_t AUD_HALF_PS = 20345;
    uint64_t t_ps      = 0;
    uint64_t next_sys  = SYS_HALF_PS;
    uint64_t next_aud  = AUD_HALF_PS;
    uint64_t sys_edges = 0;

    explicit DualClkSim(Vtb_audio_harness *d) : dut(d) {
        dut->clk_sys       = 0;
        dut->rst_sys       = 1;
        dut->clk_audio     = 0;
        dut->rst_audio     = 1;
        dut->cfg_out_mode  = 0;
        dut->cfg_in_mode   = 0;
        dut->cfg_cd_direct = 0;
        dut->cs            = 0;
        dut->we            = 0;
        dut->io_port       = 0;
        dut->wdata         = 0;
        dut->play_dack     = 0;
        dut->play_dma_data = 0;
        dut->play_is_16b   = 0;
        dut->cap_dack      = 0;
        dut->cap_is_16b    = 0;
        dut->cdda_in_l     = 0;
        dut->cdda_in_r     = 0;
        dut->aux2_in_l     = 0;
        dut->aux2_in_r     = 0;
        dut->spkr_gate     = 0;
        dut->adc_sync_in   = 0;
        dut->adc_raw_in    = 0;
        dut->eval();
    }

    // Advance until one full clk_sys cycle completes while stepping clk_audio asynchronously
    void step_sys(int n = 1) {
        for (int i = 0; i < n; i++) {
            for (int half = 0; half < 2; half++) {
                while (next_aud <= next_sys) {
                    t_ps = next_aud;
                    dut->clk_audio ^= 1;
                    dut->eval();
                    next_aud += AUD_HALF_PS;
                }
                t_ps = next_sys;
                dut->clk_sys ^= 1;
                dut->eval();
                next_sys += SYS_HALF_PS;
                if (dut->clk_sys) sys_edges++;
            }
        }
    }

    void reset() {
        dut->rst_sys   = 1;
        dut->rst_audio = 1;
        step_sys(16);
        dut->rst_sys   = 0;
        dut->rst_audio = 0;
        step_sys(16);
    }

    // Pulse clk_sys reset while keeping clk_audio running out of reset (BeBox warm reset)
    void warm_reset_sys(int hold_cycles = 16) {
        dut->rst_sys   = 1;
        dut->rst_audio = 0;
        step_sys(hold_cycles);
        dut->rst_sys   = 0;
        step_sys(16);
    }

    void io_wr(uint16_t port, uint8_t val) {
        dut->io_port = port;
        dut->wdata   = val;
        dut->we      = 1;
        dut->cs      = 1;
        step_sys(1);
        dut->cs      = 0;
        dut->we      = 0;
        step_sys(1);
    }

    uint8_t io_rd(uint16_t port) {
        dut->io_port = port;
        dut->we      = 0;
        dut->cs      = 1;
        dut->eval();
        uint8_t v = dut->rdata;
        step_sys(1);
        dut->cs = 0;
        step_sys(1);
        return v;
    }

    void ireg_wr(uint8_t idx_flags, uint8_t val) {
        io_wr(0x0830, idx_flags);
        io_wr(0x0831, val);
    }

    uint8_t ireg_rd(uint8_t idx_flags) {
        io_wr(0x0830, idx_flags);
        return io_rd(0x0831);
    }

    void push_dma_byte(uint8_t b) {
        dut->play_dma_data = b;
        dut->play_is_16b   = 0;
        dut->play_dack     = 1;
        step_sys(1);
        dut->play_dack     = 0;
        step_sys(1);
    }

    uint8_t pop_dma_byte() {
        dut->cap_is_16b = 0;
        dut->cap_dack   = 1;
        dut->eval();
        uint8_t v = (uint8_t)(dut->cap_dma_data & 0xFF);
        step_sys(1);
        dut->cap_dack = 0;
        step_sys(1);
        return v;
    }
};

static void check(bool cond, const char *msg) {
    if (!cond) {
        fprintf(stderr, "\n[tb_cs4231a_audio] FAIL: %s\n", msg);
        exit(1);
    }
}

static void write_wav_stereo16(const char *path, uint32_t sample_rate, const std::vector<int16_t> &interleaved) {
    FILE *f = fopen(path, "wb");
    if (!f) return;
    uint32_t data_bytes = (uint32_t)(interleaved.size() * sizeof(int16_t));
    uint32_t riff_size  = 36 + data_bytes;
    uint32_t byte_rate  = sample_rate * 4;
    uint16_t fmt_pcm = 1, ch = 2, blk_align = 4, bps = 16;
    uint32_t fmt_len = 16;
    fwrite("RIFF", 1, 4, f); fwrite(&riff_size, 4, 1, f);
    fwrite("WAVEfmt ", 1, 8, f); fwrite(&fmt_len, 4, 1, f);
    fwrite(&fmt_pcm, 2, 1, f); fwrite(&ch, 2, 1, f);
    fwrite(&sample_rate, 4, 1, f); fwrite(&byte_rate, 4, 1, f);
    fwrite(&blk_align, 2, 1, f); fwrite(&bps, 2, 1, f);
    fwrite("data", 1, 4, f); fwrite(&data_bytes, 4, 1, f);
    fwrite(interleaved.data(), sizeof(int16_t), interleaved.size(), f);
    fclose(f);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    auto *dut = new Vtb_audio_harness;
    DualClkSim sim(dut);

    printf("[tb_cs4231a_audio] Running hardware-accuracy audio unit test suite...\n");

    // -----------------------------------------------------------------------
    // 1. Reset Defaults, WSS ID, Mode 1/2 Masking, & MCE->ACI Calibration
    // -----------------------------------------------------------------------
    printf("  1. Reset defaults, Mode 1/2 masking, & MCE->ACI calibration... ");
    sim.reset();
    check((sim.io_rd(0x082F) & 0x3F) == 0x04, "WSS 0x82F signature must be 0x04");
    check(sim.ireg_rd(2)  == 0x88, "I2 reset must be 0x88");
    check(sim.ireg_rd(6)  == 0x80, "I6 reset must be 0x80");
    check(sim.ireg_rd(9)  == 0x08, "I9 reset must be 0x08 (ACAL=1)");
    check(sim.ireg_rd(12) == 0x8A, "I12 reset must be 0x8A");
    // In Mode 1, IA4 is forced 0 so R0=25 aliases I9 (0x08), not I25 (0xA0)
    check(sim.ireg_rd(25) == 0x08, "Mode 1 must mask IA4=0 (I25 aliases I9)");
    sim.ireg_wr(12, 0x40); // Enable Mode 2
    check(sim.ireg_rd(12) == 0xCA, "Mode 2 I12 readback must be 0xCA");
    check(sim.ireg_rd(25) == 0xA0, "Mode 2 I25 Version/ID must be 0xA0");

    // MCE 1 -> 0 with CAL=10 (40 sample periods @ 48 kHz = 40 * 694.4 = 27,778 clk_sys)
    sim.ireg_wr(0x40 | 8, 0x0C); // 48 kHz
    sim.ireg_wr(0x40 | 9, 0x10); // CAL=10 (DAC cal, 40 samples)
    sim.io_wr(0x0830, 11);       // Clear MCE (1 -> 0), point R0 at I11
    check((sim.io_rd(0x0831) & 0x20) != 0, "ACI (I11[5]) must assert 1 immediately after MCE 1->0");
    sim.step_sys(20 * 694);
    check((sim.io_rd(0x0831) & 0x20) != 0, "ACI must still be 1 at 20/40 sample periods");
    sim.step_sys(22 * 694);
    check((sim.io_rd(0x0831) & 0x20) == 0, "ACI must clear to 0 after 40 sample periods");
    printf("OK\n");

    // -----------------------------------------------------------------------
    // 2. High-Resolution 16-bit Programmable Timer (I20/I21, I16[6] TE, I24[6] TI)
    // -----------------------------------------------------------------------
    printf("  2. 16-bit high-resolution timer (I20/I21, TE, TI)... ");
    sim.ireg_wr(10, 0x02); // IEN=1
    sim.ireg_wr(21, 0x00); // TU=0
    sim.ireg_wr(20, 0x09); // TL=9 -> 10 timer ticks (~99.69 us = ~3323 clk_sys cycles)
    uint64_t t0 = sim.sys_edges;
    sim.ireg_wr(16, 0xC0); // OLB=1, TE=1
    while (!dut->irq && (sim.sys_edges - t0) < 10000) sim.step_sys(1);
    uint64_t dt = sim.sys_edges - t0;
    check(dut->irq, "Timer IRQ must assert");
    check(dt >= 3150 && dt <= 3500, "Timer period must match 10 * 9.969 us @ 33.333 MHz");
    check((sim.ireg_rd(24) & 0x40) != 0, "I24[6] TI must be set");
    sim.ireg_wr(16, 0x80); // TE=0, OLB=1
    sim.ireg_wr(24, 0xBF); // Clear TI
    check(!dut->irq, "IRQ must deassert when TI is cleared");
    printf("OK (%llu cycles)\n", (unsigned long long)dt);

    // -----------------------------------------------------------------------
    // 3. 64-Byte FIFO Bus-Stall Immunity, TRD Gating, & All 6 Audio Formats
    // -----------------------------------------------------------------------
    printf("  3. 64B FIFO stall immunity, TRD gating, & all 6 formats (PCM/G.711/ADPCM)... ");
    sim.ireg_wr(6, 0x00); // Unmute DAC L (0 dB)
    sim.ireg_wr(7, 0x00); // Unmute DAC R (0 dB)
    sim.ireg_wr(0, 0xC0); // Capture L = Post-Mix Output (src=3, 0 dB)
    sim.ireg_wr(1, 0xC0); // Capture R = Post-Mix Output (src=3, 0 dB)

    // 3a. 16-bit Big-Endian Stereo + 64-byte (16-frame) FIFO stall immunity + TRD pause-on-INT
    sim.ireg_wr(0x40 | 8,  0xDC); // 16b BE Stereo, 48 kHz
    sim.ireg_wr(0x40 | 28, 0xD0); // Capture 16b BE Stereo
    sim.io_wr(0x0830, 0);
    while (sim.ireg_rd(11) & 0x20) sim.step_sys(200);
    sim.ireg_wr(15, 7);  // PI after 8 frames
    sim.ireg_wr(14, 0);
    sim.ireg_wr(31, 15);
    sim.ireg_wr(30, 0);
    sim.ireg_wr(0x20 | 9, 0x03); // TRD=1 | I9: PEN=1, CEN=1!

    // Pre-fill entire 64-byte Playback FIFO (16 stereo frames = 64 bytes)
    int pushed = 0;
    for (int f = 0; f < 16; f++) {
        check(dut->play_dreq, "play_dreq must stay high while filling 64-byte FIFO");
        int16_t sl = (int16_t)(4000 + f * 500);
        int16_t sr = (int16_t)(-3000 - f * 500);
        sim.push_dma_byte((sl >> 8) & 0xFF);
        sim.push_dma_byte(sl & 0xFF);
        sim.push_dma_byte((sr >> 8) & 0xFF);
        sim.push_dma_byte(sr & 0xFF);
        pushed += 4;
    }
    check(pushed == 64 && !dut->play_dreq, "play_dreq must drop once 64-byte FIFO is full");

    // Simulate a massive 8-frame (6,000 clk_sys = 166 us) DMA bus stall with ZERO new DMA writes!
    while (!dut->irq) sim.step_sys(10);
    uint8_t i24_st = sim.ireg_rd(0x20 | 24);
    check((i24_st & 0x10) != 0, "PI must assert after 8 frames");
    check((i24_st & 0x0F) == 0, "64B FIFO must suffer ZERO underruns/overruns across 166 us bus stall");
    // Because 8 frames were consumed (32 bytes left in FIFO), space exists, BUT TRD=1 & INT=1 MUST block play_dreq!
    sim.io_wr(0x0830, 0x20 | 9);
    check(!dut->play_dreq, "TRD=1 must suppress play_dreq while INT is pending");
    sim.ireg_wr(0x20 | 24, 0xEF); // Clear PI while keeping TRD=1
    check(dut->play_dreq, "play_dreq must immediately resume once PI is cleared");

    // Verify Post-Mix Capture FIFO recorded our stereo BE16 waveform!
    std::vector<uint8_t> cap_bytes;
    for (int guard = 0; guard < 2000 && cap_bytes.size() < 24; guard++) {
        if (dut->cap_dreq) cap_bytes.push_back(sim.pop_dma_byte());
        else sim.step_sys(5);
    }
    check(cap_bytes.size() == 24, "DMA Ch 7 Post-Mix Capture must produce 6 stereo BE16 frames");
    int16_t cap_l_last = (int16_t)((cap_bytes[20] << 8) | cap_bytes[21]);
    int16_t cap_r_last = (int16_t)((cap_bytes[22] << 8) | cap_bytes[23]);
    check(cap_l_last > 3500 && cap_r_last < -2500, "Captured Post-Mix stereo samples must preserve +L / -R polarity & amplitude");
    sim.ireg_wr(9, 0x00);

    // 3b. G.711 u-Law, G.711 A-Law, 8-bit Unsigned, & 4-bit IMA ADPCM Playback + Capture Round-Trip
    const uint8_t fmts[4] = {0x10 /*8bU*/, 0x30 /*uLaw*/, 0x70 /*ALaw*/, 0xB0 /*IMA Stereo*/};
    for (int fi = 0; fi < 4; fi++) {
        sim.ireg_wr(0x40 | 8,  fmts[fi] | 0x0C);
        sim.ireg_wr(0x40 | 28, fmts[fi]);
        sim.io_wr(0x0830, 0);
        while (sim.ireg_rd(11) & 0x20) sim.step_sys(200);
        dut->cdda_in_l = 12000;
        dut->cdda_in_r = -9000;
        sim.ireg_wr(0, 0x40); // Capture from AUX1 (src=1)
        sim.ireg_wr(1, 0x40);
        sim.step_sys(1600);   // Allow 2 sample ticks for last_adc_l/r to latch AUX1
        sim.ireg_wr(9, 0x02); // Enable Capture
        std::vector<uint8_t> enc;
        for (int g = 0; g < 20000 && enc.size() < 16; g++) {
            if (dut->cap_dreq) enc.push_back(sim.pop_dma_byte());
            else sim.step_sys(4);
        }
        check(enc.size() == 16, "All 4 companded/ADPCM capture formats must emit encoded DMA bytes");
        sim.ireg_wr(9, 0x00);

        // Now play those exact encoded bytes back through the Playback decoder!
        dut->cdda_in_l = 0;
        dut->cdda_in_r = 0;
        sim.ireg_wr(9, 0x01); // PEN=1
        for (uint8_t b : enc) sim.push_dma_byte(b);
        sim.step_sys(((fi == 3) ? 13 : 6) * 695);
        check((int16_t)dut->wss_l > 6000 && (int16_t)dut->wss_r < -4500,
              "Decoded PCM/u-Law/A-Law/IMA-ADPCM stereo output must match +12000/-9000");
        sim.ireg_wr(9, 0x00);
    }

    // 3c. Single-DMA (SDC=1) Capture on play_dreq/play_dack & R3 PIO Playback
    dut->cdda_in_l = 10000;
    dut->cdda_in_r = -10000;
    sim.ireg_wr(0x40 | 28, 0xD0); // 16b BE Stereo capture
    sim.ireg_wr(0x40 | 9,  0x06); // SDC=1, CEN=1, PEN=0
    sim.io_wr(0x0830, 0);
    for (int g = 0; g < 3000 && !dut->play_dreq; g++) sim.step_sys(2);
    check(dut->play_dreq && !dut->cap_dreq && dut->sdc_cap_active, "SDC=1 must divert CDRQ onto play_dreq with cap_dreq=0");
    sim.ireg_wr(0x40 | 9, 0x00);
    dut->cdda_in_l = 0;
    dut->cdda_in_r = 0;

    // R3 PIO Playback (PPIO=1)
    sim.ireg_wr(0x40 | 8, 0xDC);
    sim.ireg_wr(0x40 | 9, 0x41); // PPIO=1, PEN=1
    sim.io_wr(0x0830, 0);
    check((sim.io_rd(0x0832) & 0x02) != 0 && !dut->play_dreq, "PPIO=1 must assert R2 PRDY with play_dreq=0");
    for (int f = 0; f < 4; f++) {
        sim.io_wr(0x0833, 0x40); sim.io_wr(0x0833, 0x00); // L = +16384
        sim.io_wr(0x0833, 0xC0); sim.io_wr(0x0833, 0x00); // R = -16384
    }
    sim.step_sys(3 * 695);
    check((int16_t)dut->wss_l > 16000 && (int16_t)dut->wss_r < -16000, "R3 PIO playback must drive full stereo DAC output");
    sim.ireg_wr(0x40 | 9, 0x00);
    printf("OK\n");

    // -----------------------------------------------------------------------
    // 4. Logarithmic 1.5 dB Stereo Mixer & BeBox XCTL0/1 6-Bit Speaker Pot
    // -----------------------------------------------------------------------
    printf("  4. 1.5 dB logarithmic mixer accuracy & BeBox XCTL0/1 speaker pot... ");
    dut->cdda_in_l = 16000;
    dut->cdda_in_r = 16000;
    sim.ireg_wr(2, 0x08); // AUX1 L = 0.0 dB (16000)
    sim.ireg_wr(3, 0x0C); // AUX1 R = -6.0 dB (8000)
    sim.step_sys(1600);
    check(std::abs((int)(int16_t)dut->wss_l - 16000) <= 16, "AUX1 0.0 dB must be 16000 +/- 16");
    check(std::abs((int)(int16_t)dut->wss_r - 8000)  <= 16, "AUX1 -6.0 dB (step 12) must be 8000 +/- 16");
    sim.ireg_wr(2, 0x06); // AUX1 L = +3.0 dB (~22627)
    sim.ireg_wr(3, 0x09); // AUX1 R = -1.5 dB (~13462)
    sim.step_sys(1600);
    check(std::abs((int)(int16_t)dut->wss_l - 22556) <= 120, "AUX1 +3.0 dB must match 1.4125x within 0.05 dB");
    check(std::abs((int)(int16_t)dut->wss_r - 13462) <= 60,  "AUX1 -1.5 dB must match 0.8414x within 0.05 dB");

    // BeBox XCTL0 (bit 6 reset) & XCTL1 (bit 7 step) internal mono speaker pot
    sim.ireg_wr(2, 0x08);
    sim.ireg_wr(3, 0x08);
    sim.ireg_wr(10, 0x40); sim.ireg_wr(10, 0x00); // Pulse XCTL0 -> pot = 0 (muted)
    sim.step_sys(1600);
    check((int16_t)dut->wss_spkr_mono == 0, "XCTL0 reset must mute BeBox internal mono speaker (pot=0)");
    for (int s = 0; s < 32; s++) { sim.ireg_wr(10, 0x80); sim.ireg_wr(10, 0x00); }
    sim.step_sys(1600);
    int16_t spkr_mid = (int16_t)dut->wss_spkr_mono;
    for (int s = 0; s < 31; s++) { sim.ireg_wr(10, 0x80); sim.ireg_wr(10, 0x00); }
    sim.step_sys(1600);
    int16_t spkr_max = (int16_t)dut->wss_spkr_mono;
    check(spkr_mid > 500 && spkr_max > spkr_mid * 8 && std::abs((int)spkr_max - 16000) <= 32,
          "XCTL1 63 steps must ramp BeBox mono speaker smoothly to 0 dB");
    sim.ireg_wr(2, 0x88);
    sim.ireg_wr(3, 0x88);
    dut->cdda_in_l = 0;
    dut->cdda_in_r = 0;
    printf("OK (pot0=0, pot32=%d, pot63=%d)\n", spkr_mid, spkr_max);

    // -----------------------------------------------------------------------
    // 5. 44.1 kHz -> CLK_AUDIO (24.576 MHz / 48 kHz) Resampler & LTC2308 ADC
    // -----------------------------------------------------------------------
    printf("  5. 44.1 kHz -> 24.576 MHz linear resampler & LTC2308 ADC DC-blocker... ");
    sim.ireg_wr(0x40 | 8, 0xDB); // BeOS default: 16-bit BE Stereo, 44.1 kHz!
    sim.io_wr(0x0830, 0);
    while (sim.ireg_rd(11) & 0x20) sim.step_sys(200);
    sim.ireg_wr(6, 0x00);
    sim.ireg_wr(7, 0x00);
    sim.ireg_wr(9, 0x01); // PEN=1

    const double pi = 3.14159265358979323846;
    int src_idx = 0;
    std::vector<int16_t> wav_48k;
    uint64_t next_48k_ps = sim.t_ps + 20833333ULL; // 48 kHz = 20,833,333 ps
    int max_step_jump = 0;
    int16_t prev_48k_l = 0;

    for (int cyc = 0; cyc < 180000; cyc++) {
        if (dut->play_dreq) {
            int16_t sl = (int16_t)std::lrint(20000.0 * std::sin(2.0 * pi * 1000.0 * src_idx / 44100.0));
            int16_t sr = (int16_t)std::lrint(20000.0 * std::cos(2.0 * pi * 1000.0 * src_idx / 44100.0));
            src_idx++;
            sim.push_dma_byte((sl >> 8) & 0xFF);
            sim.push_dma_byte(sl & 0xFF);
            sim.push_dma_byte((sr >> 8) & 0xFF);
            sim.push_dma_byte(sr & 0xFF);
        } else {
            sim.step_sys(1);
        }
        if (sim.t_ps >= next_48k_ps) {
            next_48k_ps += 20833333ULL;
            int16_t ol   = (int16_t)dut->resampled_l;
            int16_t or_s = (int16_t)dut->resampled_r;
            if (wav_48k.size() >= 40) {
                int diff = std::abs((int)ol - (int)prev_48k_l);
                if (diff > max_step_jump) max_step_jump = diff;
            }
            prev_48k_l = ol;
            wav_48k.push_back(ol);
            wav_48k.push_back(or_s);
        }
    }
    write_wav_stereo16("build/cs4231a_44k1_resampled.wav", 48000, wav_48k);
    // Ideal 1 kHz @ 48 kHz max delta = 20000 * 2*pi*1000/48000 = ~2618 (zero-order hold jumps > 2900 with flat steps)
    check(wav_48k.size() >= 400 && max_step_jump > 2000 && max_step_jump < 3100,
          "Resampled 44.1->48 kHz 1 kHz sine must be continuous without large stair-step discontinuities");
    sim.ireg_wr(9, 0x00);

    // LTC2308 Stereo 12-bit ADC with +300 LSB DC bias -> LINE In
    dut->cfg_in_mode = 1; // MiSTer ADC Line
    sim.ireg_wr(18, 0x08); // Unmute LINE Left (0 dB)
    sim.ireg_wr(19, 0x08); // Unmute LINE Right (0 dB)
    for (int s = 0; s < 3000; s++) {
        int a_l = 2048 + 300 + (int)std::lrint(600.0 * std::sin(2.0 * pi * 1000.0 * s / 48000.0));
        int a_r = 2048 + 300 - (int)std::lrint(600.0 * std::sin(2.0 * pi * 1000.0 * s / 48000.0));
        dut->adc_raw_in  = ((uint32_t)(a_r & 0xFFF) << 12) | (uint32_t)(a_l & 0xFFF);
        dut->adc_sync_in ^= 1;
        sim.step_sys(694);
    }
    // Check AC swing around 0 after DC blocker converges
    int min_l = 32767, max_l = -32768;
    for (int s = 0; s < 120; s++) {
        int a_l = 2048 + 300 + (int)std::lrint(600.0 * std::sin(2.0 * pi * 1000.0 * (3000 + s) / 48000.0));
        int a_r = 2048 + 300 - (int)std::lrint(600.0 * std::sin(2.0 * pi * 1000.0 * (3000 + s) / 48000.0));
        dut->adc_raw_in  = ((uint32_t)(a_r & 0xFFF) << 12) | (uint32_t)(a_l & 0xFFF);
        dut->adc_sync_in ^= 1;
        sim.step_sys(694);
        int16_t cur_wl = (int16_t)dut->wss_l;
        if (cur_wl < min_l) min_l = cur_wl;
        if (cur_wl > max_l) max_l = cur_wl;
    }
    int dc_mid = (min_l + max_l) / 2;
    check(max_l > 7000 && min_l < -7000 && std::abs(dc_mid) < 1200,
          "LTC2308 ADC DC blocker must remove DC bias and pass clean AC stereo Line-In");
    dut->cfg_in_mode = 0;
    sim.ireg_wr(18, 0x88);
    sim.ireg_wr(19, 0x88);
    printf("OK (max_jump=%d, adc_min=%d, adc_max=%d, dc_mid=%d)\n", max_step_jump, min_l, max_l, dc_mid);

    // -----------------------------------------------------------------------
    // 6. Warm-Reset (rst_sys pulsed while rst_audio == 0) Toggle Re-Sync @ 33.333 MHz
    // -----------------------------------------------------------------------
    printf("  6. Warm-reset toggle re-sync (0 dB & -22.5 dB BeOS default @ 44.1 kHz)... ");
    auto run_44k1_playback = [&](uint8_t dac_att, int cycles, int &out_min_l, int &out_max_l,
                                 int &out_min_r, int &out_max_r, int &out_max_jump, int &out_frames,
                                 int &out_nz_trans) {
        sim.ireg_wr(12, 0x40);       // Mode 2
        sim.ireg_wr(0x40 | 8, 0xDB); // 16-bit BE Stereo, 44.1 kHz
        sim.ireg_wr(0x40 | 9, 0x00); // CAL=00
        sim.io_wr(0x0830, 0);        // Clear MCE
        while (sim.ireg_rd(11) & 0x20) sim.step_sys(200);
        sim.ireg_wr(16, 0x80);       // OLB=1 (0 dB output level)
        sim.ireg_wr(6, dac_att);     // DAC Left attenuation
        sim.ireg_wr(7, dac_att);     // DAC Right attenuation
        sim.ireg_wr(9, 0x01);        // PEN=1

        int s_idx = 0;
        uint64_t nxt_48k = sim.t_ps + 20833333ULL;
        out_min_l = 32767; out_max_l = -32768;
        out_min_r = 32767; out_max_r = -32768;
        out_max_jump = 0;
        out_frames   = 0;
        out_nz_trans = 0;
        int16_t prev_l = 0, prev_r = 0;

        for (int cyc = 0; cyc < cycles; cyc++) {
            if (dut->play_dreq) {
                int16_t sl = (int16_t)std::lrint(20000.0 * std::sin(2.0 * pi * 1000.0 * s_idx / 44100.0));
                int16_t sr = (int16_t)std::lrint(20000.0 * std::cos(2.0 * pi * 1000.0 * s_idx / 44100.0));
                s_idx++;
                sim.push_dma_byte((sl >> 8) & 0xFF);
                sim.push_dma_byte(sl & 0xFF);
                sim.push_dma_byte((sr >> 8) & 0xFF);
                sim.push_dma_byte(sr & 0xFF);
            } else {
                sim.step_sys(1);
            }
            if (sim.t_ps >= nxt_48k) {
                nxt_48k += 20833333ULL;
                int16_t ol = (int16_t)dut->resampled_l;
                int16_t or_s = (int16_t)dut->resampled_r;
                if (out_frames >= 20) {
                    if (ol < out_min_l) out_min_l = ol;
                    if (ol > out_max_l) out_max_l = ol;
                    if (or_s < out_min_r) out_min_r = or_s;
                    if (or_s > out_max_r) out_max_r = or_s;
                    int dl = std::abs((int)ol - (int)prev_l);
                    if (dl > out_max_jump) out_max_jump = dl;
                    if (ol != prev_l && or_s != prev_r) out_nz_trans++;
                }
                prev_l = ol;
                prev_r = or_s;
                out_frames++;
            }
        }
    };

    // Prime live playback and stop specifically when wss_sample_tog == 1 and synced into clk_audio
    {
        int pmin_l, pmax_l, pmin_r, pmax_r, pjump, pframes, ptrans;
        run_44k1_playback(0x00, 70000, pmin_l, pmax_l, pmin_r, pmax_r, pjump, pframes, ptrans);
        check(pmax_l > 15000 && pmin_l < -15000, "Pre-warm-reset playback must be active");
        int s_idx = 100;
        bool hit_tog1 = false;
        for (int guard = 0; guard < 10000; guard++) {
            if (dut->play_dreq) {
                int16_t sl = (int16_t)std::lrint(20000.0 * std::sin(2.0 * pi * 1000.0 * s_idx / 44100.0));
                int16_t sr = (int16_t)std::lrint(20000.0 * std::cos(2.0 * pi * 1000.0 * s_idx / 44100.0));
                s_idx++;
                sim.push_dma_byte((sl >> 8) & 0xFF);
                sim.push_dma_byte(sl & 0xFF);
                sim.push_dma_byte((sr >> 8) & 0xFF);
                sim.push_dma_byte(sr & 0xFF);
            } else {
                sim.step_sys(1);
            }
            if (dut->wss_sample_tog_out == 1) {
                sim.step_sys(10); // Ensure hold_tog == 1 crosses into clk_audio
                if (dut->wss_sample_tog_out == 1) {
                    hit_tog1 = true;
                    break;
                }
            }
        }
        check(hit_tog1, "Must catch wss_sample_tog == 1 mid-playback before warm reset");
    }

    // Pulse rst_sys = 1 for 16 clk_sys cycles while rst_audio stays 0
    sim.warm_reset_sys(16);
    check(dut->wss_sample_tog_out == 0, "wss_sample_tog must reset to 0 on warm rst_sys");

    // 6a. Post-warm-reset 44.1 kHz playback at I6/I7 = 0x00 (0 dB)
    int w0_min_l, w0_max_l, w0_min_r, w0_max_r, w0_jump, w0_frames, w0_trans;
    run_44k1_playback(0x00, 160000, w0_min_l, w0_max_l, w0_min_r, w0_max_r, w0_jump, w0_frames, w0_trans);
    check(w0_frames >= 200 && w0_max_l > 18000 && w0_min_l < -18000 &&
          w0_max_r > 18000 && w0_min_r < -18000 && w0_jump > 2000 && w0_jump < 3100 && w0_trans > 150,
          "Post-warm-reset 44.1 kHz 0 dB playback must resume smoothly without stuck toggle");

    // Wait again until wss_sample_tog == 1 and apply a short 4-cycle warm rst_sys pulse
    {
        int s_idx = 200;
        bool hit_tog1 = false;
        for (int guard = 0; guard < 10000; guard++) {
            if (dut->play_dreq) {
                int16_t sl = (int16_t)std::lrint(20000.0 * std::sin(2.0 * pi * 1000.0 * s_idx / 44100.0));
                int16_t sr = (int16_t)std::lrint(20000.0 * std::cos(2.0 * pi * 1000.0 * s_idx / 44100.0));
                s_idx++;
                sim.push_dma_byte((sl >> 8) & 0xFF);
                sim.push_dma_byte(sl & 0xFF);
                sim.push_dma_byte((sr >> 8) & 0xFF);
                sim.push_dma_byte(sr & 0xFF);
            } else {
                sim.step_sys(1);
            }
            if (dut->wss_sample_tog_out == 1) {
                sim.step_sys(10);
                if (dut->wss_sample_tog_out == 1) {
                    hit_tog1 = true;
                    break;
                }
            }
        }
        check(hit_tog1, "Must catch wss_sample_tog == 1 before second warm reset");
    }
    sim.warm_reset_sys(4);
    check(dut->wss_sample_tog_out == 0, "wss_sample_tog must reset to 0 on short warm rst_sys");

    // 6b. Post-warm-reset 44.1 kHz playback at I6/I7 = 0x0F (-22.5 dB BeOS default; peak ~1489)
    int w22_min_l, w22_max_l, w22_min_r, w22_max_r, w22_jump, w22_frames, w22_trans;
    run_44k1_playback(0x0F, 160000, w22_min_l, w22_max_l, w22_min_r, w22_max_r, w22_jump, w22_frames, w22_trans);
    check(w22_frames >= 200 &&
          w22_max_l > 1300 && w22_max_l < 1700 && w22_min_l < -1300 && w22_min_l > -1700 &&
          w22_max_r > 1300 && w22_max_r < 1700 && w22_min_r < -1300 && w22_min_r > -1700 &&
          w22_jump > 120 && w22_jump < 260 && w22_trans > 150,
          "Post-warm-reset 44.1 kHz -22.5 dB playback must produce clean scaled stereo output");
    sim.ireg_wr(9, 0x00);
    printf("OK (0dB=[%d,%d] jump=%d, -22.5dB=[%d,%d] jump=%d)\n",
           w0_min_l, w0_max_l, w0_jump, w22_min_l, w22_max_l, w22_jump);

    // -----------------------------------------------------------------------
    // 7. Back-to-back double rst_sys warm-reset pulses (3 clk_sys gap) @ 44.1 kHz
    // -----------------------------------------------------------------------
    printf("  7. Back-to-back double rst_sys warm-reset (3-cycle gap) mid-playback... ");
    {
        int pmin_l, pmax_l, pmin_r, pmax_r, pjump, pframes, ptrans;
        run_44k1_playback(0x00, 70000, pmin_l, pmax_l, pmin_r, pmax_r, pjump, pframes, ptrans);
        check(pmax_l > 15000 && pmin_l < -15000, "Pre-double-reset playback must be active");

        int s_idx = 300;
        bool hit_tog1 = false;
        for (int guard = 0; guard < 10000; guard++) {
            if (dut->play_dreq) {
                int16_t sl = (int16_t)std::lrint(20000.0 * std::sin(2.0 * pi * 1000.0 * s_idx / 44100.0));
                int16_t sr = (int16_t)std::lrint(20000.0 * std::cos(2.0 * pi * 1000.0 * s_idx / 44100.0));
                s_idx++;
                sim.push_dma_byte((sl >> 8) & 0xFF);
                sim.push_dma_byte(sl & 0xFF);
                sim.push_dma_byte((sr >> 8) & 0xFF);
                sim.push_dma_byte(sr & 0xFF);
            } else {
                sim.step_sys(1);
            }
            if (dut->wss_sample_tog_out == 1) {
                sim.step_sys(10);
                if (dut->wss_sample_tog_out == 1) {
                    hit_tog1 = true;
                    break;
                }
            }
        }
        check(hit_tog1, "Must catch wss_sample_tog == 1 before double warm reset");

        // Back-to-back rst_sys pulses separated by only 3 clk_sys cycles while rst_audio == 0
        dut->rst_audio = 0;
        dut->rst_sys   = 1;
        sim.step_sys(4);
        dut->rst_sys   = 0;
        sim.step_sys(3);
        dut->rst_sys   = 1;
        sim.step_sys(4);
        dut->rst_sys   = 0;
        sim.step_sys(16);
        check(dut->wss_sample_tog_out == 0, "wss_sample_tog must reset to 0 after double warm rst_sys");

        int d_min_l, d_max_l, d_min_r, d_max_r, d_jump, d_frames, d_trans;
        run_44k1_playback(0x00, 160000, d_min_l, d_max_l, d_min_r, d_max_r, d_jump, d_frames, d_trans);
        check(d_frames >= 200 && d_max_l > 18000 && d_min_l < -18000 &&
              d_max_r > 18000 && d_min_r < -18000 && d_jump > 2000 && d_jump < 3100 && d_trans > 150,
              "Post-double-reset 44.1 kHz playback must recover with zero stuck CDC toggles");
        sim.ireg_wr(9, 0x00);
        printf("OK (L=[%d,%d] R=[%d,%d] jump=%d trans=%d)\n",
               d_min_l, d_max_l, d_min_r, d_max_r, d_jump, d_trans);
    }

    // -----------------------------------------------------------------------
    // 8. BeBox Mono Spkr (cfg_out_mode=2) Dynamic Sine & Stepped-Ramp Skew
    // -----------------------------------------------------------------------
    printf("  8. BeBox Mono Spkr (cfg_out_mode=2) dynamic sine/ramp inter-channel skew... ");
    {
        sim.reset();
        dut->cfg_out_mode  = 2; // BeBox Mono Spkr
        dut->cfg_in_mode   = 0;
        dut->cfg_cd_direct = 0;

        sim.ireg_wr(12, 0x40);       // Mode 2
        sim.ireg_wr(0x40 | 8, 0xDB); // 16-bit BE Stereo, 44.1 kHz
        sim.ireg_wr(0x40 | 9, 0x00); // CAL=00
        sim.io_wr(0x0830, 0);        // Clear MCE
        while (sim.ireg_rd(11) & 0x20) sim.step_sys(200);
        sim.ireg_wr(16, 0x80);       // OLB=1 (0 dB)
        sim.ireg_wr(26, 0x00);       // Unmute mono output/input
        sim.ireg_wr(2,  0x88);       // Mute AUX1
        sim.ireg_wr(3,  0x88);
        sim.ireg_wr(6,  0x00);       // DAC L 0 dB
        sim.ireg_wr(7,  0x00);       // DAC R 0 dB

        // Step BeBox XCTL0/1 mono speaker pot to max gain (pot=63, 0 dB)
        sim.ireg_wr(10, 0x40); sim.ireg_wr(10, 0x00);
        for (int s = 0; s < 63; s++) {
            sim.ireg_wr(10, 0x80);
            sim.ireg_wr(10, 0x00);
        }
        sim.ireg_wr(9, 0x01);        // PEN=1

        // 8a. Continuous 1 kHz dynamic sine wave
        int s_idx = 0;
        uint64_t nxt_48k = sim.t_ps + 20833333ULL;
        int m_min_l = 32767, m_max_l = -32768;
        int m_min_r = 32767, m_max_r = -32768;
        int m_frames = 0;
        int max_lr_skew = 0;
        int spkr_tog_mismatches = 0;
        int max_spkr_tog_skew   = 0;
        uint8_t prev_tog = dut->wss_sample_tog_out;
        bool check_spkr_next = false;
        int16_t spkr_at_tog = 0;

        for (int cyc = 0; cyc < 160000; cyc++) {
            if (dut->play_dreq) {
                int16_t sl = (int16_t)std::lrint(24000.0 * std::sin(2.0 * pi * 1000.0 * s_idx / 44100.0));
                int16_t sr = (int16_t)std::lrint(20000.0 * std::sin(2.0 * pi * 1000.0 * s_idx / 44100.0));
                s_idx++;
                sim.push_dma_byte((sl >> 8) & 0xFF);
                sim.push_dma_byte(sl & 0xFF);
                sim.push_dma_byte((sr >> 8) & 0xFF);
                sim.push_dma_byte(sr & 0xFF);
                prev_tog = dut->wss_sample_tog_out;
                check_spkr_next = false;
            } else {
                sim.step_sys(1);
                if (check_spkr_next) {
                    int16_t spkr_after = (int16_t)dut->wss_spkr_mono;
                    int diff = std::abs((int)spkr_after - (int)spkr_at_tog);
                    if (diff != 0) {
                        spkr_tog_mismatches++;
                        if (diff > max_spkr_tog_skew) max_spkr_tog_skew = diff;
                    }
                    check_spkr_next = false;
                }
                if (dut->wss_sample_tog_out != prev_tog) {
                    prev_tog        = dut->wss_sample_tog_out;
                    spkr_at_tog     = (int16_t)dut->wss_spkr_mono;
                    check_spkr_next = true;
                }
            }
            if (sim.t_ps >= nxt_48k) {
                nxt_48k += 20833333ULL;
                int16_t ol   = (int16_t)dut->resampled_l;
                int16_t or_s = (int16_t)dut->resampled_r;
                if (m_frames >= 20) {
                    if (ol < m_min_l) m_min_l = ol;
                    if (ol > m_max_l) m_max_l = ol;
                    if (or_s < m_min_r) m_min_r = or_s;
                    if (or_s > m_max_r) m_max_r = or_s;
                    int lr_diff = std::abs((int)ol - (int)or_s);
                    if (lr_diff > max_lr_skew) max_lr_skew = lr_diff;
                }
                m_frames++;
            }
        }

        // 8b. Dynamic 2-sample-plateau staircase: settled steps must have bit-exact L == R
        int step_idx = 0;
        int plateau_checked = 0;
        int plateau_mismatches = 0;
        int max_plateau_skew = 0;
        int16_t prev_spkr_edge = 0;
        int plateau_delay = -1;
        prev_tog = dut->wss_sample_tog_out;

        for (int cyc = 0; cyc < 50000; cyc++) {
            if (dut->play_dreq) {
                int16_t lvl = (int16_t)(-18000 + ((step_idx >> 1) % 7) * 6000);
                step_idx++;
                sim.push_dma_byte((lvl >> 8) & 0xFF);
                sim.push_dma_byte(lvl & 0xFF);
                sim.push_dma_byte((lvl >> 8) & 0xFF);
                sim.push_dma_byte(lvl & 0xFF);
                prev_tog = dut->wss_sample_tog_out;
                plateau_delay = -1;
            } else {
                sim.step_sys(1);
                if (dut->wss_sample_tog_out != prev_tog) {
                    prev_tog = dut->wss_sample_tog_out;
                    int16_t cur_spkr = (int16_t)dut->wss_spkr_mono;
                    if (cur_spkr != 0 && cur_spkr == prev_spkr_edge)
                        plateau_delay = 24;
                    prev_spkr_edge = cur_spkr;
                } else if (plateau_delay > 0) {
                    plateau_delay--;
                    if (plateau_delay == 0) {
                        int16_t ol   = (int16_t)dut->resampled_l;
                        int16_t or_s = (int16_t)dut->resampled_r;
                        int diff = std::abs((int)ol - (int)or_s);
                        plateau_checked++;
                        if (diff != 0) {
                            plateau_mismatches++;
                            if (diff > max_plateau_skew) max_plateau_skew = diff;
                        }
                    }
                }
            }
        }

        sim.ireg_wr(9, 0x00);
        dut->cfg_out_mode = 0;

        if (spkr_tog_mismatches != 0 || max_lr_skew > 24 || plateau_mismatches != 0) {
            fprintf(stderr,
                    "\n[tb_cs4231a_audio] MonoSpkr stats: L=[%d,%d] R=[%d,%d] max_lr_skew=%d "
                    "tog_mismatches=%d(max=%d) plateau_mismatches=%d/%d(max=%d)\n",
                    m_min_l, m_max_l, m_min_r, m_max_r, max_lr_skew,
                    spkr_tog_mismatches, max_spkr_tog_skew,
                    plateau_mismatches, plateau_checked, max_plateau_skew);
        }
        check(m_frames >= 200 && m_max_l > 18000 && m_min_l < -18000 &&
              m_max_r > 18000 && m_min_r < -18000,
              "BeBox Mono Spkr (cfg_out_mode=2) must output strong non-zero amplitude");
        check(spkr_tog_mismatches == 0,
              "wss_spkr_mono must commit on or before wss_sample_tog edge (zero 1-sample mono skew)");
        check(max_lr_skew <= 24,
              "BeBox Mono Spkr resampled_l and resampled_r must track with zero 1-sample inter-channel skew");
        check(plateau_checked >= 8 && plateau_mismatches == 0,
              "BeBox Mono Spkr settled dynamic plateaus must have bit-exact resampled_l == resampled_r");
        printf("OK (L=[%d,%d] R=[%d,%d] max_lr_skew=%d tog_skew=%d plateau_skew=%d/%d)\n",
               m_min_l, m_max_l, m_min_r, m_max_r, max_lr_skew,
               max_spkr_tog_skew, max_plateau_skew, plateau_checked);
    }

    printf("[tb_cs4231a_audio] ALL AUDIO HARDWARE ACCURACY UNIT TESTS PASSED!\n");
    delete dut;
    return 0;
}
