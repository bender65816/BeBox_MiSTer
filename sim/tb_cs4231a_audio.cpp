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
    // Per CS4231A datasheet (DS139PP2 pp. 15, 25-26), Playback Current Count (I14/I15)
    // decrements on each DMA sample transfer into the 16-sample FIFO, and PDRQ stays active
    // across all bytes of each sample transfer.
    sim.ireg_wr(0x40 | 8,  0xDC); // 16b BE Stereo, 48 kHz
    sim.ireg_wr(0x40 | 28, 0xD0); // Capture 16b BE Stereo
    sim.io_wr(0x0830, 0);
    while (sim.ireg_rd(11) & 0x20) sim.step_sys(200);
    sim.ireg_wr(15, 15); // PI after 16 DMA sample transfers (64-byte FIFO full)
    sim.ireg_wr(14, 0);
    sim.ireg_wr(31, 15);
    sim.ireg_wr(30, 0);
    sim.ireg_wr(0x20 | 9, 0x03); // TRD=1 | I9: PEN=1, CEN=1

    // Pre-fill entire 64-byte Playback FIFO checking play_dreq before every single 8-bit DMA byte
    int pushed = 0;
    for (int f = 0; f < 16; f++) {
        int16_t sl = (int16_t)(4000 + f * 500);
        int16_t sr = (int16_t)(-3000 - f * 500);
        uint8_t fb[4] = {
            (uint8_t)((sl >> 8) & 0xFF), (uint8_t)(sl & 0xFF),
            (uint8_t)((sr >> 8) & 0xFF), (uint8_t)(sr & 0xFF)
        };
        for (int b = 0; b < 4; b++) {
            check(dut->play_dreq, "play_dreq must stay high across all 4 bytes of each sample until 64B FIFO is full");
            sim.push_dma_byte(fb[b]);
            pushed++;
        }
    }
    check(pushed == 64 && !dut->play_dreq, "play_dreq must drop once 64-byte FIFO is full");
    check(dut->irq, "PI must assert immediately upon 16th DMA sample transfer into FIFO");

    // Simulate an 8-frame (~166 us) DMA bus / ISR stall with ZERO new DMA writes while DAC drains 8 frames
    sim.step_sys(8 * 695);
    uint8_t i24_st = sim.ireg_rd(0x20 | 24);
    check((i24_st & 0x10) != 0, "PI must remain latched in I24[4]");
    check((i24_st & 0x0F) == 0, "64B FIFO must suffer ZERO underruns/overruns across 166 us ISR/bus stall");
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

    // 9. CS4231A DACZ Polarity & BeOS R3 Page-Crossing Single-Buffer DMA Stream
    printf("  9. CS4231A DACZ hold/zero polarity & BeOS R3 page-crossing DMA reload... ");
    {
        sim.reset();
        dut->cfg_out_mode  = 0;
        dut->cfg_in_mode   = 0;
        dut->cfg_cd_direct = 0;

        sim.ireg_wr(12, 0x40);       // Mode 2
        sim.ireg_wr(0x40 | 8, 0xDB); // 16-bit BE Stereo, 44.1 kHz
        sim.ireg_wr(0x40 | 9, 0x00); // CAL=00
        sim.io_wr(0x0830, 0);
        while (sim.ireg_rd(11) & 0x20) sim.step_sys(200);
        sim.ireg_wr(2,  0x88);
        sim.ireg_wr(3,  0x88);
        sim.ireg_wr(6,  0x00);       // DAC L 0 dB
        sim.ireg_wr(7,  0x00);       // DAC R 0 dB
        sim.ireg_wr(10, 0x02);       // IEN=1

        // 9a. DACZ=0 (I16=0x80, BeOS R3 setting) must HOLD last valid sample on underrun;
        //     DACZ=1 (I16=0x81) must force DAC output to AC center-scale zero on underrun.
        sim.ireg_wr(16, 0x80);       // OLB=1, DACZ=0 (hold last valid sample)
        sim.ireg_wr(24, 0x00);
        sim.ireg_wr(9,  0x01);       // PEN=1
        for (int f = 0; f < 2; f++) {
            sim.push_dma_byte(0x52); sim.push_dma_byte(0x08); // +21000
            sim.push_dma_byte(0xB5); sim.push_dma_byte(0xC8); // -19000
        }
        sim.step_sys(5 * 760);       // Drain 2 frames and trigger underrun (PU=1)
        check((sim.ireg_rd(24) & 0x01) != 0, "Underrun must set I24[0] PU");
        check(std::abs((int)(int16_t)dut->wss_l - 21000) <= 32 &&
              std::abs((int)(int16_t)dut->wss_r + 19000) <= 32,
              "DACZ=0 (I16[0]=0) must hold last valid sample across playback underrun");
        sim.ireg_wr(9, 0x00);

        sim.ireg_wr(16, 0x81);       // OLB=1, DACZ=1 (go to center-scale zero)
        sim.ireg_wr(24, 0x00);
        sim.ireg_wr(9,  0x01);
        for (int f = 0; f < 2; f++) {
            sim.push_dma_byte(0x52); sim.push_dma_byte(0x08);
            sim.push_dma_byte(0xB5); sim.push_dma_byte(0xC8);
        }
        sim.step_sys(5 * 760);
        check((sim.ireg_rd(24) & 0x01) != 0, "Underrun with DACZ=1 must set I24[0] PU");
        check((int16_t)dut->wss_l == 0 && (int16_t)dut->wss_r == 0,
              "DACZ=1 (I16[0]=1) must force DAC output to AC zero on playback underrun");
        sim.ireg_wr(9, 0x00);

        // 9b. BeOS R3 page-crossing single-buffer DMA streaming (64-frame page + 8-frame 32B tail)
        //     with 180 us (6,000 clk_sys) SMP/MIDI ISR latency on every IRQ 24 before DMA reload!
        sim.ireg_wr(16, 0x80);       // BeOS R3 default: OLB=1, DACZ=0
        sim.ireg_wr(24, 0x00);

        const int seg_frames[6] = {64, 8, 64, 8, 64, 8}; // Alternating main page & 32-byte page tail
        int seg_idx      = 0;
        int dma_rem      = seg_frames[0] * 4;
        int frame_cursor = 0;
        int byte_in_frm  = 0;
        uint8_t cur_fb[4] = {0, 0, 0, 0};

        // Arm Segment 0 with exact BeOS R3 start_playback sequence (I15, I14, R0=0x29 PEN=1)
        sim.ireg_wr(15, (uint8_t)((seg_frames[0] - 1) & 0xFF));
        sim.ireg_wr(14, (uint8_t)((seg_frames[0] - 1) >> 8));
        sim.ireg_wr(0x20 | 9, 0x01); // TRD=1 | I9: PEN=1

        int isr_countdown = -1;
        int completed_irqs = 0;
        uint64_t nxt_48k = sim.t_ps + 20833333ULL;
        int out_cnt = 0;
        int16_t prev1_l = 0, prev2_l = 0;
        int max_d1 = 0, max_d2 = 0;

        while (seg_idx < 6) {
            if (dut->irq && isr_countdown < 0) {
                // Simulate 180 us (6,000 clk_sys cycles) of SMP MIDI synth spinlock + IRQ dispatch
                isr_countdown = 6000;
            }
            if (isr_countdown > 0) {
                isr_countdown--;
            } else if (isr_countdown == 0) {
                isr_countdown = -1;
                completed_irqs++;
                // Execute exact BeOS R3 sound_inth + start_playback register sequence
                uint8_t st24 = sim.ireg_rd(24);
                check((st24 & 0x10) != 0, "sound_inth must observe PI=1 in I24");
                check((st24 & 0x0F) == 0, "16-sample FIFO must absorb 180 us ISR latency with ZERO underruns");
                sim.ireg_wr(24, st24 & 0xEF); // Clear PI
                seg_idx++;
                if (seg_idx < 6) {
                    int nf = seg_frames[seg_idx];
                    sim.ireg_wr(15, (uint8_t)((nf - 1) & 0xFF));
                    sim.ireg_wr(14, (uint8_t)((nf - 1) >> 8));
                    sim.ireg_wr(0x20 | 9, 0x01); // Restore TRD=1 | I9, keep PEN=1
                    dma_rem = nf * 4;
                }
                continue;
            }

            // Single-cycle 82378ZB DMA Ch 6 transfers only while dma_rem > 0 and play_dreq == 1
            if (dma_rem > 0 && dut->play_dreq) {
                if (byte_in_frm == 0) {
                    int16_t sl = (int16_t)std::lrint(22000.0 * std::sin(2.0 * pi * 440.0 * frame_cursor / 44100.0));
                    int16_t sr = (int16_t)std::lrint(22000.0 * std::cos(2.0 * pi * 440.0 * frame_cursor / 44100.0));
                    frame_cursor++;
                    cur_fb[0] = (uint8_t)((sl >> 8) & 0xFF);
                    cur_fb[1] = (uint8_t)(sl & 0xFF);
                    cur_fb[2] = (uint8_t)((sr >> 8) & 0xFF);
                    cur_fb[3] = (uint8_t)(sr & 0xFF);
                }
                sim.push_dma_byte(cur_fb[byte_in_frm]);
                byte_in_frm = (byte_in_frm + 1) & 3;
                dma_rem--;
            } else {
                sim.step_sys(1);
            }

            if (sim.t_ps >= nxt_48k) {
                nxt_48k += 20833333ULL;
                int16_t ol = (int16_t)dut->resampled_l;
                if (out_cnt >= 30) {
                    int d1 = std::abs((int)ol - (int)prev1_l);
                    int d2 = std::abs((int)ol - 2 * (int)prev1_l + (int)prev2_l);
                    if (d1 > max_d1) max_d1 = d1;
                    if (d2 > max_d2) max_d2 = d2;
                }
                prev2_l = prev1_l;
                prev1_l = ol;
                out_cnt++;
            }
        }
        sim.ireg_wr(9, 0x00);
        // Ideal 440 Hz @ 48 kHz: max |d1| = 22000 * 2*pi*440/48000 = ~1267, max |d2| < 250
        check(completed_irqs == 6 && frame_cursor == 216,
              "All 6 BeOS R3 scatter-gather segments (216 stereo frames) must complete cleanly");
        check(max_d1 > 1000 && max_d1 < 1600 && max_d2 < 350,
              "Resampled 48 kHz sine across 6 scatter-gather DMA reloads + 180 us ISRs must be 100% glitch-free");
        printf("OK (irqs=%d, frames=%d, max_d1=%d, max_d2=%d)\n",
               completed_irqs, frame_cursor, max_d1, max_d2);
    }

    printf("[tb_cs4231a_audio] ALL AUDIO HARDWARE ACCURACY UNIT TESTS PASSED!\n");
    delete dut;
    return 0;
}
