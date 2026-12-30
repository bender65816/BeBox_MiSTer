// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  tb_bebox_full.cpp -- Full-System Verilator Simulation of `bebox_top`
//
//  Exercises:
//    - Real MiSTer `ioctl_download` firmware upload (bootnub.rom + r3.rom/bootmain.rom)
//    - Dual PowerPC 603e SMP + MPC105 + 128 KB Coherent L2 + DDR3 arbiter
//    - PCI Bus 0: 82378ZB SIO, NCR 53C810 SCRIPTS SCSI (ID0 HDD, ID3 CD-ROM),
//                 Cirrus Logic CL-GD5434 SVGA, DECchip 21040 ("Tulip") Ethernet
//    - ISA Bus:   82091AA SuperIO (FDC, IDE, COM1/2, LPT1), 8042 PS/2,
//                 bq3285 RTC, CS4231A WSS Audio, TL16C554 (COM3/4, MIDI1/2),
//                 GeekPort MAX186 ADC/Joysticks, Blinkenlights 0x0C00 + HUD
//    - Captures actual scanout video frames (vga_r/g/b + HUD) to PPM!
//============================================================================

#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>
#include "Vbebox_top.h"
#include "verilated.h"

// Backing DDR3 slice (avoids MiSTer ascal HDMI framebuffer at byte 0x2000_0000..0x207F_FFFF):
//   0x0480_0000 .. +4MB/8  : Cirrus SVGA 4 MB VRAM (byte 0x2400_0000)
//   0x0488_0000 .. +2MB/8  : Main Flash ROM 2 MB (byte 0x2440_0000)
//   0x0600_0000 .. +64MB/8 : Main DRAM (byte 0x3000_0000)
static constexpr size_t DRAM_BYTES  = 64 * 1024 * 1024;
static constexpr size_t VRAM_BYTES  = 4 * 1024 * 1024;
static constexpr size_t FLASH_BYTES = 2 * 1024 * 1024;
static constexpr size_t ENET_MB_BYTES = 64 * 1024;

static uint8_t g_dram[DRAM_BYTES];
static uint8_t g_vram[VRAM_BYTES];
static uint8_t g_flash[FLASH_BYTES];
static uint8_t g_enet_mb[ENET_MB_BYTES];

static uint64_t read_le64(const uint8_t *buf, size_t off) {
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) v |= ((uint64_t)buf[off + i]) << (i * 8);
    return v;
}

static void write_le64(uint8_t *buf, size_t off, uint64_t val, uint8_t be) {
    for (int i = 0; i < 8; i++) {
        if (be & (1 << i)) buf[off + i] = (val >> (i * 8)) & 0xFF;
    }
}

static uint64_t read_be64(const uint8_t *buf, size_t off) {
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) v = (v << 8) | buf[off + i];
    return v;
}

static void write_be64(uint8_t *buf, size_t off, uint64_t val, uint8_t be) {
    for (int i = 0; i < 8; i++) {
        int lane = 7 - i;
        if (be & (1 << lane)) {
            buf[off + i] = (val >> (lane * 8)) & 0xFF;
        }
    }
}

static void save_ppm(const char *path, const std::vector<uint8_t> &rgb, int w, int h) {
    FILE *fp = fopen(path, "wb");
    if (!fp) return;
    fprintf(fp, "P6\n%d %d\n255\n", w, h);
    fwrite(rgb.data(), 1, (size_t)w * h * 3, fp);
    fclose(fp);
}

static void upload_rom_via_ioctl(Vbebox_top *top, uint16_t index, const char *path,
                                 auto &step_sys_fn) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(1); }
    std::vector<uint8_t> buf;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    buf.resize(sz);
    if (fread(buf.data(), 1, sz, f) != (size_t)sz) { perror("fread"); exit(1); }
    fclose(f);

    printf("[tb_bebox_full] Uploading %s (%ld bytes) via ioctl_index=%u...\n", path, sz, index);
    top->ioctl_download = 1;
    top->ioctl_index    = index;

    for (size_t a = 0; a < buf.size(); a++) {
        top->ioctl_addr = (uint32_t)a;
        top->ioctl_dout = buf[a];
        top->ioctl_wr   = 1;

        step_sys_fn();
        top->ioctl_wr = 0;

        // Drain ioctl_wait (4-phase bootnub CDC or DDR3 Flash write)
        while (top->ioctl_wait) {
            step_sys_fn();
        }
    }
    top->ioctl_download = 0;
    for (int drain = 0; drain < 16; drain++) {
        step_sys_fn();
    }
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 3) {
        fprintf(stderr, "Usage: %s <bootnub.rom> <bootmain_or_r3.rom> [max_cycles] [out.ppm] [scsi_cd.iso]\n", argv[0]);
        return 1;
    }

    const char *nub_path  = argv[1];
    const char *main_path = argv[2];
    uint64_t max_cycles   = (argc >= 4) ? strtoull(argv[3], nullptr, 0) : 25000000ULL;
    const char *ppm_path  = (argc >= 5) ? argv[4] : "build/bebox_frame.ppm";
    const char *cd_path   = (argc >= 6) ? argv[5] : nullptr;

    bool selftest_mode = (getenv("BEBOX_IO_SELFTEST") != nullptr);

    memset(g_dram, 0, sizeof(g_dram));
    memset(g_vram, 0, sizeof(g_vram));
    memset(g_flash, 0xFF, sizeof(g_flash));
    memset(g_enet_mb, 0, sizeof(g_enet_mb));

    // Seed warm-boot RAM test skip magic for bootnub.rom (leave 0 in selftest so L2 dirty flush is verified)
    if (!selftest_mode) {
        g_dram[0x3014] = 0xFE; g_dram[0x3015] = 0xED; g_dram[0x3016] = 0xBA; g_dram[0x3017] = 0xBE;
        g_dram[0x3028] = 0x00; g_dram[0x3029] = 0x00; g_dram[0x302A] = 0x00; g_dram[0x302B] = 0xFF;
    }

    // Optional virtual SCSI CD-ROM image (VD1) + synthetic 8 MB SCSI HDD (VD0)
    std::vector<uint8_t> vdisk0(8 * 1024 * 1024, 0);
    std::vector<uint8_t> vcd1;
    std::vector<uint8_t> vnvram4(512, 0xFF); // Matches Main_MiSTer pre=1 uncreated saves/BeBox/nvram.sav
    if (cd_path) {
        FILE *fc = fopen(cd_path, "rb");
        if (fc) {
            fseek(fc, 0, SEEK_END);
            long csz = ftell(fc);
            fseek(fc, 0, SEEK_SET);
            vcd1.resize(csz);
            if (fread(vcd1.data(), 1, csz, fc) != (size_t)csz) vcd1.clear();
            fclose(fc);
            printf("[tb_bebox_full] Mounted SCSI CD-ROM ID 3 (%zu bytes): %s\n", vcd1.size(), cd_path);
        }
    } else {
        // Default 2 MB dummy ISO on SCSI ID 3 so NCR 53C810 SCRIPTS bus scan & READ CAPACITY/READ(10) get exercised!
        vcd1.resize(2 * 1024 * 1024, 0);
    }

    auto *top = new Vbebox_top;
    top->clk_sys = 0;
    top->clk_cpu = 0;
    top->clk_ddr = 0;
    top->clk_vid = 0;
    top->pwr_rst = 1;
    top->rst = 1;
    top->warm_rst = 0;
    top->cfg_cpu_603e  = 1;
    top->cfg_cpu_speed = 0; // 92.31 MHz nominal
    top->cpu_pause_req = 0;
    top->cfg_mem_sel   = selftest_mode ? 1 : 4; // 32 MB in selftest (switches to 64 MB on warm_rst #2), 16 MB default
    top->cfg_hud_mode  = 0; // Top-Right Blinkenlights HUD enabled
    top->cfg_uart_sel  = 0;
    top->cfg_enet_en   = 1;
    top->cfg_aud_out_mode = 0;
    top->cfg_cd_direct = 0;
    top->cfg_nvram_save = 0;
    top->ext_line_in_l = 0; top->ext_line_in_r = 0;
    top->ext_mic_in_l  = 0; top->ext_mic_in_r  = 0;
    top->ioctl_download = 0;
    top->ioctl_index    = 0;
    top->ioctl_wr       = 0;
    top->ioctl_addr     = 0;
    top->ioctl_dout     = 0;
    top->img_mounted    = 0;
    top->img_readonly   = 0;
    top->img_size       = 0;
    top->sd_ack         = 0;
    top->sd_buff_addr   = 0;
    top->sd_buff_dout   = 0;
    top->sd_buff_wr     = 0;
    top->ps2_key        = 0;
    top->ps2_mouse      = 0;
    top->ps2_mouse_ext  = 0;
    top->joystick_0     = 0; top->joystick_1 = 0; top->joystick_2 = 0; top->joystick_3 = 0;
    top->joy_analog_0   = 0; top->joy_analog_1 = 0; top->joy_analog_2 = 0; top->joy_analog_3 = 0;
    top->rtc_hps[0] = 0; top->rtc_hps[1] = 0; top->rtc_hps[2] = 0;
    top->hps_uart_mode  = 0;
    top->hps_uart_speed = 0;
    top->uart_rxd       = 1; top->uart_cts = 0; top->uart_dsr = 0;
    top->ddram_busy     = 0;
    top->ddram_dout     = 0;
    top->ddram_dout_ready = 0;

    struct DdrReadBurst {
        uint32_t waddr;
        int      rem;
        int      latency;
    };
    std::deque<DdrReadBurst> ddr_rd_q;
    bool     prev_ddr_valid   = false;
    bool     prev_ddram_busy  = false;
    bool     prev_ddram_rd    = false;
    bool     prev_ddram_we    = false;
    uint32_t prev_ddram_addr  = 0;
    uint8_t  prev_ddram_burst = 0;
    uint8_t  prev_ddram_be    = 0;
    uint64_t prev_ddram_din   = 0;

    uint8_t  next_ddr_rvalid  = 0;
    uint64_t next_ddr_rdata   = 0;
    uint8_t  next_ddr_busy    = 0;
    uint64_t ddr_cyc          = 0;
    int      ddr_stall_rem    = 0;
    bool     ddr_force_bp     = false;

    uint64_t ddr_busy_stalls  = 0;
    uint64_t ddr_wr_acc       = 0;
    uint64_t ddr_rd_beats_acc = 0;
    uint64_t ddr_rd_beats_ret = 0;
    uint64_t ddr_max_inflight = 0;
    uint64_t cur_sys_cyc      = 0;

    auto ddr_inflight_beats = [&]() -> uint64_t {
        return ddr_rd_beats_acc - ddr_rd_beats_ret;
    };

    auto read_ddr = [&](uint32_t wa) -> uint64_t {
        if (wa >= 0x06000000U && wa < 0x06000000U + (DRAM_BYTES / 8))
            return read_be64(g_dram, (wa - 0x06000000U) * 8);
        if (wa >= 0x04800000U && wa < 0x04800000U + (VRAM_BYTES / 8))
            return read_be64(g_vram, (wa - 0x04800000U) * 8);
        if (wa >= 0x04880000U && wa < 0x04880000U + (FLASH_BYTES / 8))
            return read_be64(g_flash, (wa - 0x04880000U) * 8);
        if (wa >= 0x03FE0000U && wa < 0x03FE0000U + (ENET_MB_BYTES / 8))
            return read_le64(g_enet_mb, (wa - 0x03FE0000U) * 8);
        return 0xFFFFFFFFFFFFFFFFULL;
    };

    // Avalon-MM waitrequest stability checker (active whenever !top->rst)
    auto check_ddr_pre = [&](bool pre_busy, bool pre_rd, bool pre_we, uint32_t pre_addr,
                             uint8_t pre_burst, uint8_t pre_be, uint64_t pre_din) {
        if (top->rst) {
            prev_ddr_valid = false;
            return;
        }
        if (pre_rd && pre_we) {
            fprintf(stderr,
                    "\n[tb_bebox_full] AVALON-MM FAIL (sys_cyc=%llu ddr_cyc=%llu): "
                    "ddram_rd and ddram_we asserted simultaneously!\n",
                    (unsigned long long)cur_sys_cyc, (unsigned long long)ddr_cyc);
            exit(1);
        }
        if (prev_ddr_valid && prev_ddram_busy && (prev_ddram_rd || prev_ddram_we)) {
            bool ok = (pre_rd == prev_ddram_rd) &&
                      (pre_we == prev_ddram_we) &&
                      (pre_addr == prev_ddram_addr) &&
                      (pre_burst == prev_ddram_burst) &&
                      (pre_be == prev_ddram_be) &&
                      (!prev_ddram_we || (pre_din == prev_ddram_din));
            if (!ok) {
                fprintf(stderr,
                        "\n[tb_bebox_full] AVALON-MM WAITREQUEST VIOLATION (sys_cyc=%llu ddr_cyc=%llu warm_rst=%u mach_rst=%u):\n"
                        "  prev: rd=%u we=%u addr=0x%08x burst=%u be=0x%02x din=0x%016llx\n"
                        "  curr: rd=%u we=%u addr=0x%08x burst=%u be=0x%02x din=0x%016llx\n",
                        (unsigned long long)cur_sys_cyc, (unsigned long long)ddr_cyc,
                        (unsigned)top->warm_rst, (unsigned)top->mach_rst_out,
                        (unsigned)prev_ddram_rd, (unsigned)prev_ddram_we, prev_ddram_addr,
                        (unsigned)prev_ddram_burst, (unsigned)prev_ddram_be,
                        (unsigned long long)prev_ddram_din,
                        (unsigned)pre_rd, (unsigned)pre_we, pre_addr,
                        (unsigned)pre_burst, (unsigned)pre_be, (unsigned long long)pre_din);
                exit(1);
            }
            ddr_busy_stalls++;
        }
        if (!pre_busy && pre_rd && (pre_burst == 0 || pre_burst > 64)) {
            fprintf(stderr,
                    "\n[tb_bebox_full] AVALON-MM FAIL (sys_cyc=%llu): invalid ddram_burstcnt=%u\n",
                    (unsigned long long)cur_sys_cyc, (unsigned)pre_burst);
            exit(1);
        }
        prev_ddr_valid   = true;
        prev_ddram_busy  = pre_busy;
        prev_ddram_rd    = pre_rd;
        prev_ddram_we    = pre_we;
        prev_ddram_addr  = pre_addr;
        prev_ddram_burst = pre_burst;
        prev_ddram_be    = pre_be;
        prev_ddram_din   = pre_din;
    };

    auto step_ddr_pre = [&](bool pre_busy, bool pre_rvalid, bool pre_rd, bool pre_we,
                            uint32_t pre_addr, uint8_t pre_burst, uint8_t pre_be, uint64_t pre_din) {
        if (pre_rvalid) {
            ddr_rd_beats_ret++;
        }

        if (!pre_busy && pre_rd) {
            int beats = (pre_burst == 0) ? 1 : (int)pre_burst;
            int lat   = (beats > 4) ? 2 : 0;
            ddr_rd_q.push_back({pre_addr, beats, lat});
            ddr_rd_beats_acc += (uint64_t)beats;
        } else if (!pre_busy && pre_we) {
            if (pre_addr >= 0x06000000U && pre_addr < 0x06000000U + (DRAM_BYTES / 8))
                write_be64(g_dram, (pre_addr - 0x06000000U) * 8, pre_din, pre_be);
            else if (pre_addr >= 0x04800000U && pre_addr < 0x04800000U + (VRAM_BYTES / 8))
                write_be64(g_vram, (pre_addr - 0x04800000U) * 8, pre_din, pre_be);
            else if (pre_addr >= 0x04880000U && pre_addr < 0x04880000U + (FLASH_BYTES / 8))
                write_be64(g_flash, (pre_addr - 0x04880000U) * 8, pre_din, pre_be);
            else if (pre_addr >= 0x03FE0000U && pre_addr < 0x03FE0000U + (ENET_MB_BYTES / 8))
                write_le64(g_enet_mb, (pre_addr - 0x03FE0000U) * 8, pre_din, pre_be);
            ddr_wr_acc++;
        }

        next_ddr_rvalid = 0;
        next_ddr_rdata  = 0;
        if (!ddr_rd_q.empty()) {
            DdrReadBurst &front = ddr_rd_q.front();
            if (front.latency > 0) {
                front.latency--;
            } else {
                next_ddr_rvalid = 1;
                next_ddr_rdata  = read_ddr(front.waddr);
                front.waddr++;
                if (--front.rem == 0) ddr_rd_q.pop_front();
            }
        }

        uint64_t q_beats = next_ddr_rvalid ? 1ULL : 0ULL;
        for (const auto &b : ddr_rd_q) q_beats += (uint64_t)b.rem;
        if (q_beats != ddr_inflight_beats()) {
            fprintf(stderr,
                    "\n[tb_bebox_full] DDR3 BEAT TRACKER MISMATCH: q=%llu vs acc-ret=%llu\n",
                    (unsigned long long)q_beats, (unsigned long long)ddr_inflight_beats());
            exit(1);
        }
        if (q_beats > ddr_max_inflight) ddr_max_inflight = q_beats;

        // Periodic 1..4 cycle waitrequest backpressure on bursts and regular cadence
        if (top->rst) {
            ddr_stall_rem = 0;
            next_ddr_busy = 0;
        } else {
            if (ddr_stall_rem == 0) {
                if (ddr_force_bp && ((ddr_cyc % 7ULL) == 0ULL)) {
                    ddr_stall_rem = 2 + (int)((ddr_cyc >> 2) & 1ULL);
                } else if ((ddr_cyc % 29ULL) == 0ULL) {
                    ddr_stall_rem = 1 + (int)((ddr_cyc / 29ULL) & 3ULL);
                } else if (!pre_busy && pre_rd && pre_burst > 1) {
                    ddr_stall_rem = 1 + (int)((ddr_cyc >> 1) & 3ULL);
                }
            }
            if (ddr_stall_rem > 0) {
                ddr_stall_rem--;
                next_ddr_busy = 1;
            } else {
                next_ddr_busy = (ddr_rd_q.size() >= 2) ? 1 : 0;
            }
        }
        ddr_cyc++;
    };

    // 3:1 multi-clock stepper: clk_sys=33.333MHz, clk_cpu=100MHz, clk_ddr=100MHz, clk_vid=50MHz
    uint64_t g_sub = 0;
    auto step_sys_basic = [&]() {
        for (int s = 0; s < 3; s++) {
            bool sys_rise = (s == 0);
            bool vid_rise = ((g_sub & 1ULL) == 0);

            bool     pre_busy   = (top->ddram_busy != 0);
            bool     pre_rvalid = (top->ddram_dout_ready != 0);
            bool     pre_rd     = (top->ddram_rd != 0);
            bool     pre_we     = (top->ddram_we != 0);
            uint32_t pre_addr   = top->ddram_addr;
            uint8_t  pre_burst  = top->ddram_burstcnt;
            uint8_t  pre_be     = top->ddram_be;
            uint64_t pre_din    = top->ddram_din;
            check_ddr_pre(pre_busy, pre_rd, pre_we, pre_addr, pre_burst, pre_be, pre_din);

            top->clk_cpu = 1;
            top->clk_ddr = 1;
            if (sys_rise) top->clk_sys = 1;
            if (vid_rise) top->clk_vid = 1;
            top->eval();

            step_ddr_pre(pre_busy, pre_rvalid, pre_rd, pre_we, pre_addr, pre_burst, pre_be, pre_din);

            top->clk_cpu = 0;
            top->clk_ddr = 0;
            if (sys_rise) top->clk_sys = 0;
            if (vid_rise) top->clk_vid = 0;
            top->ddram_busy       = next_ddr_busy;
            top->ddram_dout_ready = next_ddr_rvalid;
            top->ddram_dout       = next_ddr_rdata;
            top->eval();
            g_sub++;
        }
    };

    top->pwr_rst = 1;
    for (int i = 0; i < 8; i++) step_sys_basic();
    top->pwr_rst = 0;
    for (int i = 0; i < 4; i++) step_sys_basic();

    // Upload Boot Nub (index 2) and Boot Main/R3 (index 1) via ioctl_download
    upload_rom_via_ioctl(top, 2, nub_path,  step_sys_basic);
    upload_rom_via_ioctl(top, 1, main_path, step_sys_basic);

    // Pulse img_mounted for VD0 (SCSI ID0 8MB HDD), VD1 (SCSI ID3 CD-ROM), and VD4 (RTC NVRAM)
    auto mount_vd = [&](int vd, uint64_t bytes, bool ro) {
        top->img_mounted  = (1U << vd);
        top->img_readonly = ro ? 1 : 0;
        top->img_size     = bytes;
        step_sys_basic();
        top->img_mounted  = 0;
        top->eval();
    };
    if (selftest_mode) {
        // Mount blank 0xFF VD4 NVRAM & send UIO_RTC BCD seed (2026-12-28 14:35:58 Mon) while rst == 1
        mount_vd(4, vnvram4.size(), false);
        top->rtc_hps[0] = 0x28143558U;
        top->rtc_hps[1] = 0x40012612U;
        top->rtc_hps[2] = 0x00000001U;
        step_sys_basic();
    }
    top->rst = 0;
    top->eval();
    if (selftest_mode && !top->mach_rst_out) {
        fprintf(stderr, "\n[tb_bebox_full] NVRAM BOOT HOLD FAIL: mach_rst_out dropped before VD4 load!\n");
        delete top;
        return 1;
    }

    mount_vd(0, vdisk0.size(), false);
    mount_vd(1, vcd1.size(),   true);

    // Build synthetic 2-track MCDA TOC blob (Track 1: Data LBA 0..2047, Track 2: Audio LBA 2048..2199)
    uint8_t mcda_toc[1024];
    memset(mcda_toc, 0, sizeof(mcda_toc));
    if (selftest_mode) {
        memcpy(mcda_toc, "MCDA", 4);
        mcda_toc[4]  = 2;
        mcda_toc[5]  = 1;
        mcda_toc[6]  = 2;    // 2 tracks
        mcda_toc[7]  = 1;    // Track 1 is data
        uint32_t leadout = 2200;
        memcpy(&mcda_toc[8], &leadout, 4);
        mcda_toc[12] = 0x03; // has_data | has_audio
        // Track 1 (offset 16): Data (0x14), start LBA = 0
        mcda_toc[16 + 0] = 0x14;
        // Track 2 (offset 24): Audio (0x10), start LBA = 2048
        mcda_toc[24 + 0] = 0x10;
        uint32_t t2_start = 2048;
        memcpy(&mcda_toc[24 + 2], &t2_start, 4);
    }
    int      sd_wr_phase   = 0;
    uint32_t sd_xfer_bytes = 512U;
    bool     mcda_toc_en   = selftest_mode;
    int      audio_nz_samples = 0;

    // Selftest stage hooks: PS/2 Set-2 injection, audio peak verification, & OSD warm_rst
    struct Ps2InjectEvent {
        uint64_t fire_cyc;
        uint16_t code_flags; // [9]=pressed, [8]=ext, [7:0]=Set 2 scancode
    };
    struct Ps2MouseInjectEvent {
        uint64_t fire_cyc;
        uint32_t pkt24; // [23:16]=dy, [15:8]=dx, [7:0]=flags
    };
    std::deque<Ps2InjectEvent> ps2_inject_q;
    std::deque<Ps2MouseInjectEvent> ps2_mouse_inject_q;

    bool    aud_track_en   = false;
    int16_t aud_min_l = 32767, aud_max_l = -32768;
    int16_t aud_min_r = 32767, aud_max_r = -32768;
    bool    saw_pre_aud_ok  = false;
    bool    saw_post_aud_ok = false;

    bool     osd_warm_rst_armed   = false;
    bool     osd_warm_rst_trigger = false;
    int      osd_warm_rst_seq     = 0;
    uint64_t osd_arm_cyc          = 0;
    int      osd_warm_rst_hold    = 0;
    bool     armed_soft_reset     = false;
    bool     saw_soft_reset       = false;
    bool     saw_osd_warm_rst     = false;
    bool     saw_osd_warm_rst_2   = false;
    bool     saw_soft_reboot_ms   = false;
    bool     saw_nvram_autosave   = false;
    bool     saw_nvram_cold_reload= false;
    bool     nvram_manual_pending = false;
    int      nvram_save_btn_hold  = 0;
    uint32_t nvram_wr_count       = 0;
    uint32_t nvram_wr_before_btn  = 0;
    int      warm_rst_transitions = 0;
    bool     prev_mach_rst        = (top->mach_rst_out != 0);

    // MiSTer SD Virtual Block Responder state
    int      sd_active_vd = -1;
    bool     sd_is_wr     = false;
    uint32_t sd_byte_idx  = 0;
    uint32_t sd_lba_lat   = 0;

    // Frame Capture State (from live vga_r/g/b + ce_pixel + vga_de/vs)
    constexpr int MAX_W = 1024, MAX_H = 768;
    std::vector<uint8_t> frame_buf(MAX_W * MAX_H * 3, 0);
    int cur_x = 0, cur_y = 0, cap_w = 640, cap_h = 480;
    bool prev_de = false, prev_vs = false;
    int frames_captured = 0;
    int nonblack_pixels = 0;

    uint8_t  prev_blink = 0xFF;
    bool     saw_c1_rel = false;
    uint64_t c0_ret = 0, c1_ret = 0;
    uint64_t scsi_reads = 0;

    bool     saw_vram_draw = false;
    bool     entered_kernel = false;
    bool     pressed_f1 = (getenv("BEBOX_PRESS_F1") == nullptr);
    uint32_t prev_c0_exc = 0, prev_c1_exc = 0;
    uint64_t exc_0300 = 0, exc_0400 = 0, exc_0500 = 0, exc_0700 = 0, exc_0900 = 0, exc_tlb = 0;

    int      com4_tx_bytes = 0;
    int      uart_txd_fall = 0;
    int      uart_txd_rise = 0;
    uint8_t  prev_uart_txd = 1;
    std::string com4_first_chars;
    std::string uart_rx_decoded;
    int      uart_rx_st    = 0;
    int      uart_rx_cnt   = 0;
    int      uart_rx_bit   = 0;
    uint8_t  uart_rx_byte  = 0;
    int      uart_rx_ferr  = 0;
    const int uart_bit_cyc = 96; // VERILATOR !SIM_REAL_BAUD: ref_clk_ce=1, 16 * divisor(6) = 96 clk_sys/bit (8N1)

    for (uint64_t cyc = 0; cyc < max_cycles; cyc++) {
        cur_sys_cyc = cyc;

        // Optional BEBOX_PRESS_F1=1: hold F1 once kernel_joe loading begins to enable COM4 kernel serial debug
        if (!pressed_f1 && scsi_reads >= 1000ULL) {
            pressed_f1 = true;
            uint32_t tog = ((top->ps2_key >> 10) ^ 1U) & 1U;
            top->ps2_key = (tog << 10) | (1U << 9) | 0x05U; // F1 pressed
        }

        // Scheduled PS/2 Set-2 key & mouse injections for selftest (clk_sys synchronous)
        if (!ps2_inject_q.empty() && cyc >= ps2_inject_q.front().fire_cyc) {
            uint32_t tog = ((top->ps2_key >> 10) ^ 1U) & 1U;
            top->ps2_key = (tog << 10) | ps2_inject_q.front().code_flags;
            ps2_inject_q.pop_front();
        }
        if (!ps2_mouse_inject_q.empty() && cyc >= ps2_mouse_inject_q.front().fire_cyc) {
            uint32_t mtog = ((top->ps2_mouse >> 24) ^ 1U) & 1U;
            top->ps2_mouse = (mtog << 24) | (ps2_mouse_inject_q.front().pkt24 & 0xFFFFFFU);
            ps2_mouse_inject_q.pop_front();
        }

        // OSD warm_rst pulse synchronously aligned to clk_sys
        if (nvram_save_btn_hold > 0) {
            nvram_save_btn_hold--;
            if (nvram_save_btn_hold == 0)
                top->cfg_nvram_save = 0;
        }

        if (osd_warm_rst_hold > 0) {
            osd_warm_rst_hold--;
            if (osd_warm_rst_hold == 0) {
                top->warm_rst = 0;
            }
        } else if (osd_warm_rst_armed && (osd_warm_rst_trigger || (cyc - osd_arm_cyc) >= 30000ULL)) {
            osd_warm_rst_armed   = false;
            osd_warm_rst_trigger = false;
            top->warm_rst        = 1;
            osd_warm_rst_hold    = 16;
            if (osd_warm_rst_seq == 2) saw_osd_warm_rst_2 = true;
            else                       saw_osd_warm_rst   = true;
            printf("[tb_bebox_full] [cyc %llu] Pulsing OSD warm_rst #%d=1 (cfg_mem_sel=%u, inflight_ddr_beats=%llu, ddram_rd=%u, ddram_busy=%u)\n",
                   (unsigned long long)cyc, osd_warm_rst_seq, (unsigned)top->cfg_mem_sel,
                   (unsigned long long)ddr_inflight_beats(),
                   (unsigned)top->ddram_rd, (unsigned)top->ddram_busy);
            fflush(stdout);
        }

        // 3 substeps per clk_sys (33.333 MHz): clk_cpu=100 MHz, clk_ddr=100 MHz, clk_vid=50 MHz
        for (int s = 0; s < 3; s++) {
            bool sys_rise = (s == 0);
            bool vid_rise = ((g_sub & 1ULL) == 0);

            bool     pre_busy   = (top->ddram_busy != 0);
            bool     pre_rvalid = (top->ddram_dout_ready != 0);
            bool     pre_rd     = (top->ddram_rd != 0);
            bool     pre_we     = (top->ddram_we != 0);
            uint32_t pre_addr   = top->ddram_addr;
            uint8_t  pre_burst  = top->ddram_burstcnt;
            uint8_t  pre_be     = top->ddram_be;
            uint64_t pre_din    = top->ddram_din;
            check_ddr_pre(pre_busy, pre_rd, pre_we, pre_addr, pre_burst, pre_be, pre_din);

            // Catch live SVGA DDR3 read burst + waitrequest for OSD warm_rst injection
            if (osd_warm_rst_armed && !osd_warm_rst_trigger &&
                ((pre_rd && pre_burst >= 8 && pre_busy) || ddr_inflight_beats() >= 16ULL)) {
                osd_warm_rst_trigger = true;
                if (ddr_stall_rem < 3) ddr_stall_rem = 3;
            }

            top->clk_cpu = 1;
            top->clk_ddr = 1;
            if (sys_rise) top->clk_sys = 1;
            if (vid_rise) top->clk_vid = 1;
            top->eval();

            // Sample pixel output on clk_vid rising edge when ce_pixel == 1
            if (vid_rise && top->ce_pixel) {
                if (top->vga_vs && !prev_vs) {
                    if (cur_y >= 200) {
                        cap_h = cur_y;
                        frames_captured++;
                        if (nonblack_pixels > 1000) {
                            std::vector<uint8_t> out_rgb((size_t)cap_w * cap_h * 3);
                            for (int y = 0; y < cap_h; y++) {
                                memcpy(&out_rgb[(size_t)y * cap_w * 3],
                                       &frame_buf[(size_t)y * MAX_W * 3],
                                       (size_t)cap_w * 3);
                            }
                            save_ppm(ppm_path, out_rgb, cap_w, cap_h);
                        }
                    }
                    cur_x = 0;
                    cur_y = 0;
                    nonblack_pixels = 0;
                } else if (top->vga_de) {
                    if (cur_x < MAX_W && cur_y < MAX_H) {
                        size_t idx = ((size_t)cur_y * MAX_W + cur_x) * 3;
                        frame_buf[idx + 0] = top->vga_r;
                        frame_buf[idx + 1] = top->vga_g;
                        frame_buf[idx + 2] = top->vga_b;
                        // Count non-HUD screen activity (left 580 columns)
                        if (cur_x < 580 && (top->vga_r != 0 || top->vga_g != 0 || top->vga_b != 0))
                            nonblack_pixels++;
                    }
                    cur_x++;
                } else if (prev_de && !top->vga_de) {
                    if (cur_x >= 320 && cur_x <= MAX_W) cap_w = cur_x;
                    cur_x = 0;
                    cur_y++;
                }
                prev_de = top->vga_de;
                prev_vs = top->vga_vs;
            }

            // Track exception counts & retirements on every clk_cpu posedge
            {
                uint32_t live_pc0 = top->dbg_c0_pc;
                if ((live_pc0 & 0xFFFFE0FFU) == 0x00000000U && live_pc0 >= 0x100U && live_pc0 <= 0x1400U && live_pc0 != prev_c0_exc) {
                    if (live_pc0 == 0x0300U) exc_0300++;
                    else if (live_pc0 == 0x0400U) exc_0400++;
                    else if (live_pc0 == 0x0500U) exc_0500++;
                    else if (live_pc0 == 0x0700U) exc_0700++;
                    else if (live_pc0 == 0x0900U) exc_0900++;
                    else if (live_pc0 >= 0x1000U && live_pc0 <= 0x1300U) exc_tlb++;
                    prev_c0_exc = live_pc0;
                } else if (live_pc0 > 0x2000U) {
                    prev_c0_exc = 0;
                }
            }

            if (top->dbg_c0_retire) {
                c0_ret++;
                uint32_t pc0 = top->dbg_c0_pc;
                if (!entered_kernel && cyc > 20000000ULL && pc0 >= 0x00003100U && pc0 < 0x00060000U) {
                    entered_kernel = true;
                    printf("\n[tb_bebox_full] [cyc %llu] *** ENTERED BEOS R3 PPC KERNEL (kernel_joe) AT PC=0x%08x! ***\n",
                           (unsigned long long)cyc, pc0);
                    fflush(stdout);
                }
            }
            if (top->dbg_c1_retire) {
                c1_ret++;
                uint32_t pc1 = top->dbg_c1_pc;
                if ((pc1 & 0xFFFFF0FFU) == 0x00000000U && pc1 >= 0x100U && pc1 <= 0x1400U && pc1 != prev_c1_exc) {
                    if (pc1 == 0x0700U && exc_0700 <= 16)
                        printf("[tb_bebox_full] [cyc %llu] CPU1 EXC 0x0700 (Program)!\n", (unsigned long long)cyc);
                    prev_c1_exc = pc1;
                } else if (pc1 > 0x2000U) {
                    prev_c1_exc = 0;
                }
            }

            if (!saw_c1_rel && !top->dbg_cpu1_reset) {
                saw_c1_rel = true;
                printf("[tb_bebox_full] [cyc %llu] *** CPU 1 RELEASED FROM HRESET! *** (CPU0 PC=0x%08x)\n",
                       (unsigned long long)cyc, top->dbg_c0_pc);
                fflush(stdout);
            }

            if (sys_rise) {
                if (top->dbg_com4_tx_valid) {
                    char ch = (char)top->dbg_com4_tx_byte;
                    putchar(ch);
                    fflush(stdout);
                    com4_tx_bytes++;
                    if (com4_first_chars.size() < 32) com4_first_chars.push_back(ch);
                }
                if (selftest_mode && !top->mach_rst_out) {
                    uint8_t txd = (uint8_t)(top->uart_txd & 1);
                    if (prev_uart_txd && !txd) uart_txd_fall++;
                    if (!prev_uart_txd && txd) uart_txd_rise++;
                    prev_uart_txd = txd;
                    // Decode 8N1 frames on physical uart_txd pin from shared uart_wire_phy (COM4)
                    if (uart_rx_st == 0) {
                        if (!txd) { uart_rx_st = 1; uart_rx_cnt = uart_bit_cyc / 2; uart_rx_bit = 0; uart_rx_byte = 0; }
                    } else if (--uart_rx_cnt <= 0) {
                        if (uart_rx_st == 1) {
                            if (!txd) { uart_rx_st = 2; uart_rx_cnt = uart_bit_cyc; }
                            else      { uart_rx_st = 0; }
                        } else if (uart_rx_st == 2) {
                            uart_rx_byte |= (uint8_t)(txd << uart_rx_bit);
                            if (++uart_rx_bit == 8) uart_rx_st = 3;
                            uart_rx_cnt = uart_bit_cyc;
                        } else {
                            if (!txd) uart_rx_ferr++;
                            else if (uart_rx_decoded.size() < 16) uart_rx_decoded.push_back((char)uart_rx_byte);
                            uart_rx_st = 0;
                        }
                    }
                } else {
                    prev_uart_txd = (uint8_t)(top->uart_txd & 1);
                    uart_rx_st = 0;
                }

                if ((int16_t)top->audio_l != 0 && (int16_t)top->audio_r != 0) {
                    audio_nz_samples++;
                }
                if (aud_track_en) {
                    int16_t al = (int16_t)top->audio_l;
                    int16_t ar = (int16_t)top->audio_r;
                    if (al < aud_min_l) aud_min_l = al;
                    if (al > aud_max_l) aud_max_l = al;
                    if (ar < aud_min_r) aud_min_r = ar;
                    if (ar > aud_max_r) aud_max_r = ar;
                }

                // Track mach_rst_out transitions & enforce full DDR3 read drain before reset release
                bool cur_mach_rst = (top->mach_rst_out != 0);
                if (!prev_mach_rst && cur_mach_rst) {
                    warm_rst_transitions++;
                    if (selftest_mode && armed_soft_reset) {
                        saw_soft_reset   = true;
                        armed_soft_reset = false;
                    }
                    printf("[tb_bebox_full] [cyc %llu] mach_rst_out 0->1 (warm_rst=%u, inflight_ddr_beats=%llu)\n",
                           (unsigned long long)cyc, (unsigned)top->warm_rst,
                           (unsigned long long)ddr_inflight_beats());
                    fflush(stdout);
                } else if (prev_mach_rst && !cur_mach_rst && !top->rst) {
                    if (ddr_inflight_beats() != 0) {
                        fprintf(stderr,
                                "\n[tb_bebox_full] WARM-RESET DRAIN FAIL (sys_cyc=%llu): "
                                "mach_rst_out released with %llu DDR3 read beats still in flight!\n",
                                (unsigned long long)cyc, (unsigned long long)ddr_inflight_beats());
                        delete top;
                        return 1;
                    }
                    ddr_force_bp = false;
                }
                prev_mach_rst = cur_mach_rst;

                if (top->blinkenlights != prev_blink) {
                    prev_blink = top->blinkenlights;
                    printf("[tb_bebox_full] [cyc %llu] Blinkenlights = 0x%02x (L=%u, R=%u)\n",
                           (unsigned long long)cyc, prev_blink, (prev_blink >> 4) & 0xF, prev_blink & 0xF);
                    fflush(stdout);
                    if (selftest_mode) {
                        if (prev_blink == 0x61) {
                            // Inject Set-2 extended Down Arrow (make + break) and Return (make)
                            ps2_inject_q.push_back({cyc + 32ULL, (1U << 9) | (1U << 8) | 0x72U});
                            ps2_inject_q.push_back({cyc + 64ULL, (0U << 9) | (1U << 8) | 0x72U});
                            ps2_inject_q.push_back({cyc + 96ULL, (1U << 9) | (0U << 8) | 0x5AU});
                        } else if (prev_blink == 0x65 || prev_blink == 0x66 || prev_blink == 0x67) {
                            // Inject 3-byte PS/2 relative mouse movement packet (flags|dx|dy)
                            uint32_t dx = (prev_blink == 0x65) ? 4U : (prev_blink == 0x66) ? 7U : 9U;
                            uint32_t dy = (prev_blink == 0x65) ? 2U : (prev_blink == 0x66) ? 5U : 3U;
                            ps2_mouse_inject_q.push_back({cyc + 16ULL, (dy << 16) | (dx << 8) | 0x08U});
                            if (prev_blink == 0x66 || prev_blink == 0x67) saw_soft_reboot_ms = true;
                        } else if (prev_blink == 0x62 || prev_blink == 0x73) {
                            aud_track_en = true;
                            aud_min_l = 32767; aud_max_l = -32768;
                            aud_min_r = 32767; aud_max_r = -32768;
                        } else if (prev_blink == 0x63 || prev_blink == 0x74) {
                            aud_track_en = false;
                            bool pre = (prev_blink == 0x63);
                            printf("[tb_bebox_full] [cyc %llu] %s-warm-reset CS4231A stereo peaks: L=[%d,%d] R=[%d,%d]\n",
                                   (unsigned long long)cyc, pre ? "Pre" : "Post",
                                   (int)aud_min_l, (int)aud_max_l, (int)aud_min_r, (int)aud_max_r);
                            fflush(stdout);
                            if (aud_max_l < 20000 || aud_min_l > -20000 ||
                                aud_max_r < 16000 || aud_min_r > -16000) {
                                fprintf(stderr,
                                        "\n[tb_bebox_full] %s-warm-reset CS4231A peak check FAILED!\n",
                                        pre ? "Pre" : "Post");
                                delete top;
                                return 1;
                            }
                            if (pre) saw_pre_aud_ok  = true;
                            else     saw_post_aud_ok = true;
                        } else if (prev_blink == 0x71) {
                            armed_soft_reset = true;
                            ddr_force_bp     = true;
                        } else if (prev_blink == 0x72) {
                            ddr_force_bp         = true;
                            osd_warm_rst_armed   = true;
                            osd_warm_rst_trigger = false;
                            osd_warm_rst_seq     = 1;
                            osd_arm_cyc          = cyc;
                        } else if (prev_blink == 0x75) {
                            // Change RAM size (32 MB -> 64 MB) and arm OSD warm_rst #2
                            top->cfg_mem_sel     = 0;
                            ddr_force_bp         = true;
                            osd_warm_rst_armed   = true;
                            osd_warm_rst_trigger = false;
                            osd_warm_rst_seq     = 2;
                            osd_arm_cyc          = cyc;
                        } else if (prev_blink == 0x76) {
                            // Boot #4: pulse OSD R[13] Save RTC NVRAM while CPU0 continuously reads ISA 0x70/0x71
                            if (nvram_wr_count == 0) {
                                fprintf(stderr, "\n[tb_bebox_full] NVRAM AUTOSAVE FAIL: expected >=1 dirty auto-save before Boot #4!\n");
                                delete top;
                                return 1;
                            }
                            saw_nvram_autosave   = true;
                            nvram_wr_before_btn  = nvram_wr_count;
                            nvram_manual_pending = true;
                            top->cfg_nvram_save  = 1;
                            nvram_save_btn_hold  = 8;
                        } else if (prev_blink == 0xA5 || prev_blink == 0xEE) {
                            // Verify Wave-2 SVGA BitBLT (0xC8, narrow 0x88, RMW XOR 0x59), LFB WC overwrite, & 53C810 unaligned 35B PH_DATA_IN
                            bool ext_qa_ok = (prev_blink == 0xA5);
                            if (ext_qa_ok) {
                                static const uint8_t glyph[9] = {0xA5, 0x3C, 0xF0, 0x5A, 0xC3, 0x0F, 0x81, 0x42, 0xAA};
                                for (uint32_t i = 0; i < 128U && ext_qa_ok; i++) {
                                    uint32_t r = i >> 5, c = i & 31U;
                                    uint8_t exp = (c >= 3U && c < 16U && ((glyph[r] >> (7U - ((c - 3U) & 7U))) & 1U)) ? 0xB7U : 0x33U;
                                    uint8_t got = g_vram[0x105800U + i];
                                    if (got != exp) {
                                        fprintf(stderr, "\n[tb_bebox_full] SVGA 0xC8 FAIL i=%u exp=0x%02x got=0x%02x\n", i, exp, got);
                                        ext_qa_ok = false;
                                    }
                                }
                                for (uint32_t i = 0; i < 48U && ext_qa_ok; i++) {
                                    uint32_t r = i >> 4, c = i & 15U;
                                    // CL-GD5434 color-expand packs monochrome source rows to ceil((w + clip) / 8) = 1B/row here
                                    uint8_t exp = (c >= 5U && c < 10U && ((glyph[r] >> (7U - (c - 5U))) & 1U)) ? 0xB7U : 0x33U;
                                    uint8_t got = g_vram[0x105900U + i];
                                    if (got != exp) {
                                        fprintf(stderr, "\n[tb_bebox_full] SVGA narrow 0x88 FAIL i=%u exp=0x%02x got=0x%02x\n", i, exp, got);
                                        ext_qa_ok = false;
                                    }
                                }
                                for (uint32_t i = 0; i < 64U && ext_qa_ok; i++) {
                                    uint32_t c = i & 31U;
                                    uint8_t exp = (uint8_t)(0x20U + i);
                                    if (c >= 3U && c < 22U) exp ^= g_vram[0x100000U + (i & 32U) + (c - 3U)];
                                    if (i == 0U) exp = 0xABU;
                                    if (i == 1U) exp = 0xCDU;
                                    uint8_t got = g_vram[0x105C00U + i];
                                    if (got != exp) {
                                        fprintf(stderr, "\n[tb_bebox_full] SVGA RMW 0x59 / LFB WC FAIL i=%u exp=0x%02x got=0x%02x\n", i, exp, got);
                                        ext_qa_ok = false;
                                    }
                                }
                                static const uint8_t exp_inq35[35] = {
                                    0x05, 0x80, 0x02, 0x02, 31, 0, 0, 0x10,
                                    'T','O','S','H','I','B','A',' ',
                                    'C','D','-','R','O','M',' ','X',
                                    'M','-','3','7','0','1','T','A',
                                    '1','.','0'
                                };
                                if (ext_qa_ok && (g_dram[0x00020101U] != 0xAAU || g_dram[0x00020125U] != 0xAAU)) {
                                    fprintf(stderr, "\n[tb_bebox_full] 53C810 unaligned 35B GUARD FAIL pre=0x%02x post=0x%02x\n",
                                            g_dram[0x00020101U], g_dram[0x00020125U]);
                                    ext_qa_ok = false;
                                }
                                for (uint32_t i = 0; i < 35U && ext_qa_ok; i++) {
                                    uint8_t got = g_dram[0x00020102U + i];
                                    if (got != exp_inq35[i]) {
                                        fprintf(stderr, "\n[tb_bebox_full] 53C810 unaligned 35B DATA FAIL i=%u exp=0x%02x got=0x%02x\n",
                                                i, exp_inq35[i], got);
                                        ext_qa_ok = false;
                                    }
                                }
                            }
                            bool uart_phy_ok = (com4_tx_bytes >= 8) && (uart_txd_fall >= 8) &&
                                               (uart_txd_rise >= 8) && (uart_rx_ferr == 0) &&
                                               (uart_rx_decoded.size() >= 4) &&
                                               (com4_first_chars.rfind(uart_rx_decoded.substr(0, 4), 0) == 0);
                            bool ok = (prev_blink == 0xA5) && (audio_nz_samples > 0) &&
                                      saw_pre_aud_ok && saw_post_aud_ok &&
                                      saw_soft_reset && saw_osd_warm_rst && saw_osd_warm_rst_2 &&
                                      saw_soft_reboot_ms && saw_nvram_autosave && saw_nvram_cold_reload &&
                                      uart_phy_ok && ext_qa_ok && (ddr_busy_stalls > 0);
                            printf("[tb_bebox_full] SELFTEST %s (sys_cyc=%llu, cpu_cyc=%llu, audio_nz=%d, "
                                   "ddr_stalls=%llu, ddr_rd_beats=%llu/%llu, warm_rsts=%d, pre_aud=%d, post_aud=%d, "
                                   "uart_phy=%d fall=%d ferr=%d dec=\"%s\" ext_qa=%d)\n",
                                   ok ? "PASSED" : "FAILED", (unsigned long long)cyc,
                                   (unsigned long long)(cyc * 3ULL), audio_nz_samples,
                                   (unsigned long long)ddr_busy_stalls,
                                   (unsigned long long)ddr_rd_beats_ret,
                                   (unsigned long long)ddr_rd_beats_acc,
                                   warm_rst_transitions, (int)saw_pre_aud_ok, (int)saw_post_aud_ok,
                                   (int)uart_phy_ok, uart_txd_fall, uart_rx_ferr, uart_rx_decoded.c_str(), (int)ext_qa_ok);
                            if (!ok) {
                                delete top;
                                return 1;
                            }

                            // Post-selftest adversarial reset & live-download torture phase
                            int consec_busy = 0;
                            int max_consec_busy = 0;
                            bool adv_prev_mach_rst = (top->mach_rst_out != 0);
                            bool adv_check_release_drain = true;
                            bool adv_saw_burst = false;
                            bool adv_saw_ddr_activity = false;

                            auto step_adv_sys = [&]() {
                                cur_sys_cyc++;
                                for (int s2 = 0; s2 < 3; s2++) {
                                    bool s2_sys = (s2 == 0);
                                    bool s2_vid = ((g_sub & 1ULL) == 0);

                                    bool     b2   = (top->ddram_busy != 0);
                                    bool     rv2  = (top->ddram_dout_ready != 0);
                                    bool     rd2  = (top->ddram_rd != 0);
                                    bool     we2  = (top->ddram_we != 0);
                                    uint32_t a2   = top->ddram_addr;
                                    uint8_t  bc2  = top->ddram_burstcnt;
                                    uint8_t  be2  = top->ddram_be;
                                    uint64_t din2 = top->ddram_din;
                                    check_ddr_pre(b2, rd2, we2, a2, bc2, be2, din2);

                                    if (b2) {
                                        consec_busy++;
                                        if (consec_busy > max_consec_busy) max_consec_busy = consec_busy;
                                    } else {
                                        consec_busy = 0;
                                    }
                                    if (rd2 || ddr_inflight_beats() > 0) adv_saw_burst = true;
                                    if (rd2 || we2 || ddr_inflight_beats() > 0) adv_saw_ddr_activity = true;

                                    top->clk_cpu = 1;
                                    top->clk_ddr = 1;
                                    if (s2_sys) top->clk_sys = 1;
                                    if (s2_vid) top->clk_vid = 1;
                                    top->eval();

                                    if (top->dbg_c0_retire) c0_ret++;
                                    if (top->dbg_c1_retire) c1_ret++;

                                    if (s2_sys) {
                                        bool cur_mr = (top->mach_rst_out != 0);
                                        if (adv_check_release_drain && adv_prev_mach_rst && !cur_mr && !top->rst) {
                                            if (ddr_inflight_beats() != 0) {
                                                fprintf(stderr,
                                                        "\n[tb_bebox_full] ADV DRAIN FAIL (sys_cyc=%llu): "
                                                        "mach_rst_out released with %llu DDR3 beats in flight!\n",
                                                        (unsigned long long)cur_sys_cyc,
                                                        (unsigned long long)ddr_inflight_beats());
                                                delete top;
                                                exit(1);
                                            }
                                        }
                                        adv_prev_mach_rst = cur_mr;
                                    }

                                    step_ddr_pre(b2, rv2, rd2, we2, a2, bc2, be2, din2);

                                    top->clk_cpu = 0;
                                    top->clk_ddr = 0;
                                    if (s2_sys) top->clk_sys = 0;
                                    if (s2_vid) top->clk_vid = 0;
                                    top->ddram_busy       = next_ddr_busy;
                                    top->ddram_dout_ready = next_ddr_rvalid;
                                    top->ddram_dout       = next_ddr_rdata;
                                    top->eval();
                                    g_sub++;
                                }
                            };

                            // ---------------------------------------------------------------
                            // ADV1: 12-cycle ddram_busy stall + 180-cycle sd_ack[0] + warm_rst
                            // ---------------------------------------------------------------
                            // Kick CPU0 out of post-0xA5 spin loop into active Boot #4 fetches
                            top->warm_rst = 1;
                            for (int i = 0; i < 4; i++) step_adv_sys();
                            top->warm_rst = 0;
                            for (int i = 0; i < 20000 && !top->mach_rst_out; i++) step_adv_sys();
                            for (int i = 0; i < 20000 && top->mach_rst_out; i++) step_adv_sys();
                            if (top->mach_rst_out) {
                                fprintf(stderr, "\n[tb_bebox_full] ADV1 FAIL: setup warm_rst did not release!\n");
                                delete top;
                                return 1;
                            }

                            ddr_force_bp = true;
                            adv_saw_burst = false;
                            for (int i = 0; i < 50000 && !adv_saw_burst; i++) step_adv_sys();
                            if (!adv_saw_burst) {
                                fprintf(stderr, "\n[tb_bebox_full] ADV1 FAIL: no active DDR3 read burst observed!\n");
                                delete top;
                                return 1;
                            }

                            // Arm 12 consecutive clk_ddr ddram_busy cycles, 4-cycle warm_rst, wait for mach_rst_out, then 180-cycle sd_ack[0] hold
                            ddr_stall_rem   = 12;
                            consec_busy     = 0;
                            max_consec_busy = 0;
                            top->warm_rst   = 1;
                            top->sd_ack     = 0x1;
                            bool adv1_saw_mr_high = false;
                            for (int i = 0; i < 20000 && !adv1_saw_mr_high; i++) {
                                if (i == 4) top->warm_rst = 0;
                                step_adv_sys();
                                if (top->mach_rst_out) adv1_saw_mr_high = true;
                            }
                            top->warm_rst = 0;
                            if (!adv1_saw_mr_high) {
                                fprintf(stderr, "\n[tb_bebox_full] ADV1 FAIL: mach_rst_out never asserted during warm_rst!\n");
                                delete top;
                                return 1;
                            }
                            for (int i = 0; i < 180; i++) {
                                step_adv_sys();
                                if (!top->mach_rst_out) {
                                    fprintf(stderr,
                                            "\n[tb_bebox_full] ADV1 FAIL: mach_rst_out released early at sd_ack cycle %d!\n",
                                            i);
                                    delete top;
                                    return 1;
                                }
                            }

                            // Drop sd_ack[0] and verify mach_rst_out stays asserted across 2-cycle sd_ack_eff tail
                            top->sd_ack = 0;
                            for (int tail = 0; tail < 2; tail++) {
                                step_adv_sys();
                                if (!top->mach_rst_out) {
                                    fprintf(stderr,
                                            "\n[tb_bebox_full] ADV1 FAIL: mach_rst_out released during sd_ack_eff tail cycle %d!\n",
                                            tail);
                                    delete top;
                                    return 1;
                                }
                            }

                            int rel_wait = 0;
                            while (top->mach_rst_out && rel_wait < 1000) {
                                step_adv_sys();
                                rel_wait++;
                            }
                            if (top->mach_rst_out || ddr_inflight_beats() != 0) {
                                fprintf(stderr,
                                        "\n[tb_bebox_full] ADV1 FAIL: release timeout or beats left (mr=%u, inflight=%llu)\n",
                                        (unsigned)top->mach_rst_out, (unsigned long long)ddr_inflight_beats());
                                delete top;
                                return 1;
                            }
                            if (max_consec_busy < 12) {
                                fprintf(stderr,
                                        "\n[tb_bebox_full] ADV1 FAIL: expected >=12 consecutive ddram_busy cycles, got %d!\n",
                                        max_consec_busy);
                                delete top;
                                return 1;
                            }
                            ddr_force_bp = false;
                            uint64_t adv1_c0_start = c0_ret;
                            for (int i = 0; i < 50000 && (c0_ret - adv1_c0_start) < 1000ULL; i++) step_adv_sys();
                            if ((c0_ret - adv1_c0_start) < 1000ULL) {
                                fprintf(stderr, "\n[tb_bebox_full] ADV1 FAIL: CPU0 stalled after release (ret_delta=%llu)\n",
                                        (unsigned long long)(c0_ret - adv1_c0_start));
                                delete top;
                                return 1;
                            }
                            printf("[tb_bebox_full] ADV1 PASSED (max_consec_busy=%d, sd_ack_hold=180, tail_hold=2, rel_wait=%d, c0_ret_delta=%llu)\n",
                                   max_consec_busy, rel_wait, (unsigned long long)(c0_ret - adv1_c0_start));
                            fflush(stdout);

                            // ---------------------------------------------------------------
                            // ADV2a: Live ioctl_download (index=1, addr=0..63) with rst==0
                            // ---------------------------------------------------------------
                            adv_saw_ddr_activity = false;
                            for (int i = 0; i < 50000 && !adv_saw_ddr_activity; i++) step_adv_sys();
                            if (!adv_saw_ddr_activity || top->rst || top->mach_rst_out) {
                                fprintf(stderr, "\n[tb_bebox_full] ADV2a FAIL: expected active DDR3 traffic with rst=0, mr=0!\n");
                                delete top;
                                return 1;
                            }

                            uint8_t pat1[64];
                            for (int i = 0; i < 64; i++) {
                                pat1[i] = (uint8_t)(0x5AU ^ (uint8_t)(i * 13U + 7U));
                            }
                            if (pat1[0] == 0xFFU || pat1[0] == g_flash[0]) pat1[0] ^= 0x01U;

                            bool adv2a_saw_mr = false;
                            top->ioctl_download = 1;
                            top->ioctl_index    = 1;
                            for (uint32_t a = 0; a < 64; a++) {
                                top->ioctl_addr = a;
                                top->ioctl_dout = pat1[a];
                                top->ioctl_wr   = 1;
                                step_adv_sys();
                                top->ioctl_wr   = 0;
                                adv2a_saw_mr   |= (top->mach_rst_out != 0);
                                int wcnt = 0;
                                while (top->ioctl_wait && wcnt < 20000) {
                                    step_adv_sys();
                                    adv2a_saw_mr |= (top->mach_rst_out != 0);
                                    wcnt++;
                                }
                                if (top->ioctl_wait) {
                                    fprintf(stderr, "\n[tb_bebox_full] ADV2a FAIL: ioctl_wait timeout at byte %u!\n", a);
                                    delete top;
                                    return 1;
                                }
                            }
                            top->ioctl_download = 0;
                            for (int i = 0; i < 20000 && (top->ioctl_wait || top->mach_rst_out || ddr_inflight_beats() != 0); i++) {
                                step_adv_sys();
                            }
                            for (int i = 0; i < 32; i++) step_adv_sys();
                            if (!adv2a_saw_mr || top->mach_rst_out) {
                                fprintf(stderr, "\n[tb_bebox_full] ADV2a FAIL: bad mach_rst_out behavior (saw=%d, now=%u)\n",
                                        (int)adv2a_saw_mr, (unsigned)top->mach_rst_out);
                                delete top;
                                return 1;
                            }
                            for (int i = 0; i < 64; i++) {
                                if (g_flash[i] != pat1[i]) {
                                    fprintf(stderr,
                                            "\n[tb_bebox_full] ADV2a FAIL: Flash mismatch at offset %d (29'h0488_0000+%d): exp=0x%02x got=0x%02x\n",
                                            i, i >> 3, pat1[i], g_flash[i]);
                                    delete top;
                                    return 1;
                                }
                            }
                            printf("[tb_bebox_full] ADV2a PASSED (64B live Flash DL @ 29'h0488_0000+, byte0=0x%02x)\n", g_flash[0]);
                            fflush(stdout);

                            // ---------------------------------------------------------------
                            // ADV2b: Second live ioctl_download + mid-download warm_rst glitch
                            // ---------------------------------------------------------------
                            adv_saw_ddr_activity = false;
                            for (int i = 0; i < 50000 && !adv_saw_ddr_activity; i++) step_adv_sys();
                            if (!adv_saw_ddr_activity || top->rst || top->mach_rst_out) {
                                fprintf(stderr, "\n[tb_bebox_full] ADV2b FAIL: expected active DDR3 traffic with rst=0, mr=0!\n");
                                delete top;
                                return 1;
                            }

                            uint8_t pat2[64];
                            for (int i = 0; i < 64; i++) {
                                pat2[i] = (uint8_t)(0xA3U ^ (uint8_t)(i * 29U + 3U));
                            }
                            if (pat2[0] == 0xFFU || pat2[0] == pat1[0]) pat2[0] ^= 0x01U;

                            top->ioctl_download = 1;
                            top->ioctl_index    = 1;
                            for (uint32_t a = 0; a < 64; a++) {
                                top->ioctl_addr = a;
                                top->ioctl_dout = pat2[a];
                                top->ioctl_wr   = 1;
                                step_adv_sys();
                                top->ioctl_wr   = 0;
                                if (a == 24) {
                                    top->warm_rst = 1;
                                    for (int w = 0; w < 4; w++) step_adv_sys();
                                    top->warm_rst = 0;
                                }
                                int wcnt = 0;
                                while (top->ioctl_wait && wcnt < 20000) {
                                    step_adv_sys();
                                    wcnt++;
                                }
                                if (top->ioctl_wait) {
                                    fprintf(stderr, "\n[tb_bebox_full] ADV2b FAIL: ioctl_wait timeout at byte %u!\n", a);
                                    delete top;
                                    return 1;
                                }
                            }
                            top->ioctl_download = 0;
                            uint64_t hold_after_dl = 0;
                            while (top->mach_rst_out && hold_after_dl < 20000ULL) {
                                step_adv_sys();
                                hold_after_dl++;
                            }
                            if (top->mach_rst_out || hold_after_dl < 128ULL || ddr_inflight_beats() != 0) {
                                fprintf(stderr,
                                        "\n[tb_bebox_full] ADV2b FAIL: post-DL warm_rst hold=%llu (min 128), mr=%u, inflight=%llu\n",
                                        (unsigned long long)hold_after_dl, (unsigned)top->mach_rst_out,
                                        (unsigned long long)ddr_inflight_beats());
                                delete top;
                                return 1;
                            }
                            for (int i = 0; i < 32; i++) step_adv_sys();
                            for (int i = 0; i < 64; i++) {
                                if (g_flash[i] != pat2[i]) {
                                    fprintf(stderr,
                                            "\n[tb_bebox_full] ADV2b FAIL: Flash mismatch at offset %d: exp=0x%02x got=0x%02x\n",
                                            i, pat2[i], g_flash[i]);
                                    delete top;
                                    return 1;
                                }
                            }
                            uint64_t adv2b_c0_start = c0_ret;
                            for (int i = 0; i < 50000 && (c0_ret - adv2b_c0_start) < 1000ULL; i++) step_adv_sys();
                            if ((c0_ret - adv2b_c0_start) < 1000ULL) {
                                fprintf(stderr, "\n[tb_bebox_full] ADV2b FAIL: CPU0 stalled after recovery (ret_delta=%llu)\n",
                                        (unsigned long long)(c0_ret - adv2b_c0_start));
                                delete top;
                                return 1;
                            }
                            printf("[tb_bebox_full] ADV2b PASSED (hold_after_dl=%llu>=128, 64B intact, byte0=0x%02x, c0_ret_delta=%llu)\n",
                                   (unsigned long long)hold_after_dl, g_flash[0], (unsigned long long)(c0_ret - adv2b_c0_start));
                            fflush(stdout);

                            delete top;
                            return 0;
                        }
                    }
                }

                if (cyc > 0 && ((cyc % 5000000ULL) == 0 || (entered_kernel && (cyc % 1000000ULL) == 0))) {
                    int vnz = 0;
                    for (size_t vi = 0; vi < 640 * 480; vi += 4) if (g_vram[vi] != 0) vnz++;
                    if (!saw_vram_draw && vnz > 0) {
                        saw_vram_draw = true;
                        printf("[tb_bebox_full] [cyc %llu] *** CIRRUS CL-GD5434 VRAM PIXELS ACTIVE! ***\n",
                               (unsigned long long)cyc);
                    }
                    printf("[tb_bebox_full] [cyc %llu] CPU0=0x%08x(ret=%llu) CPU1=0x%08x(ret=%llu) frames=%d vram_nz4=%d scsi_rd=%llu exc(dsi=%llu,isi=%llu,ext=%llu,prg=%llu,dec=%llu,tlb=%llu)\n",
                           (unsigned long long)cyc, top->dbg_c0_pc, (unsigned long long)c0_ret,
                           top->dbg_c1_pc, (unsigned long long)c1_ret, frames_captured, vnz,
                           (unsigned long long)scsi_reads,
                           (unsigned long long)exc_0300, (unsigned long long)exc_0400,
                           (unsigned long long)exc_0500, (unsigned long long)exc_0700,
                           (unsigned long long)exc_0900, (unsigned long long)exc_tlb);
                    fflush(stdout);
                }

                // Service MiSTer SD Virtual Block Transfers (512..2048 bytes per sd_blk_cnt burst, clk_sys domain)
                top->sd_buff_wr = 0;
                if (sd_active_vd < 0) {
                    for (int vd = 0; vd < 5; vd++) {
                        if ((top->sd_rd & (1U << vd)) || (top->sd_wr & (1U << vd))) {
                            sd_active_vd  = vd;
                            sd_is_wr      = ((top->sd_wr & (1U << vd)) != 0);
                            sd_lba_lat    = top->sd_lba[vd];
                            sd_xfer_bytes = ((uint32_t)(top->sd_blk_cnt[vd] & 0x3FU) + 1U) * 512U;
                            sd_byte_idx   = 0;
                            sd_wr_phase   = 0;
                            top->sd_buff_addr = 0;
                            top->sd_ack   = (1U << vd);
                            if (vd == 0 || vd == 1) scsi_reads++;
                            if (vd == 4 || scsi_reads <= 8 || (scsi_reads % 256ULL) == 0) {
                                printf("[tb_bebox_full] [cyc %llu] *** BLOCK %s VD%d LBA=%u BLKS=%u (total=%llu) ***\n",
                                       (unsigned long long)cyc, sd_is_wr ? "WRITE" : "READ", vd, sd_lba_lat,
                                       sd_xfer_bytes >> 9, (unsigned long long)scsi_reads);
                                fflush(stdout);
                            }
                            break;
                        }
                    }
                } else {
                    std::vector<uint8_t> *img = (sd_active_vd == 0) ? &vdisk0  :
                                                (sd_active_vd == 1) ? &vcd1    :
                                                (sd_active_vd == 4) ? &vnvram4 : nullptr;
                    uint32_t cur_lba = sd_lba_lat + (sd_byte_idx >> 9);
                    uint32_t in_blk  = sd_byte_idx & 511U;
                    size_t byte_off  = (size_t)sd_lba_lat * 512U + sd_byte_idx;
                    if (!sd_is_wr) {
                        uint8_t out_b = 0;
                        if (sd_active_vd == 1 && mcda_toc_en && cur_lba >= 0x7FFF0000U && cur_lba < 0x7FFF0002U) {
                            out_b = mcda_toc[(cur_lba - 0x7FFF0000U) * 512U + in_blk];
                        } else if (sd_active_vd == 1 && selftest_mode && cur_lba >= 0x40000000U && cur_lba < 0x7C000000U) {
                            uint32_t rel      = cur_lba - 0x40000000U;
                            uint32_t disc_lba = rel / 5U;
                            uint32_t f_off    = (rel % 5U) * 512U + in_blk;
                            if (disc_lba >= 2048U && disc_lba < 2200U && f_off < 2352U) {
                                uint32_t s_idx = f_off >> 2;
                                int16_t  s_l   = (int16_t)(12000 + (int)((s_idx & 15U) * 128U));
                                int16_t  s_r   = (int16_t)(-10000 - (int)((s_idx & 15U) * 128U));
                                uint16_t ul    = (uint16_t)s_l;
                                uint16_t ur    = (uint16_t)s_r;
                                switch (f_off & 3U) {
                                    case 0: out_b = (uint8_t)(ul & 0xFFU); break;
                                    case 1: out_b = (uint8_t)(ul >> 8);    break;
                                    case 2: out_b = (uint8_t)(ur & 0xFFU); break;
                                    case 3: out_b = (uint8_t)(ur >> 8);    break;
                                }
                            }
                        } else if (img && byte_off < img->size()) {
                            out_b = (*img)[byte_off];
                        }
                        top->sd_buff_addr = sd_byte_idx;
                        top->sd_buff_dout = out_b;
                        top->sd_buff_wr   = 1;
                        sd_byte_idx++;
                        if (sd_byte_idx >= sd_xfer_bytes) {
                            top->sd_ack  = 0;
                            sd_active_vd = -1;
                        }
                    } else {
                        // Match sys/hps_io.sv synchronous M10K read timing (sd_buff_addr settles 1+ clk before sampling sd_buff_din)
                        if (sd_wr_phase == 0) {
                            top->sd_buff_addr = sd_byte_idx;
                            sd_wr_phase = 1;
                        } else {
                            if (img && byte_off < img->size()) {
                                (*img)[byte_off] = top->sd_buff_din[sd_active_vd];
                            }
                            sd_wr_phase = 0;
                            sd_byte_idx++;
                            if (sd_byte_idx >= sd_xfer_bytes) {
                                int finished_vd = sd_active_vd;
                                top->sd_ack  = 0;
                                sd_active_vd = -1;
                                if (finished_vd == 4) {
                                    nvram_wr_count++;
                                    if (nvram_manual_pending && nvram_wr_count > nvram_wr_before_btn && vnvram4[64] == 0x04U) {
                                        nvram_manual_pending = false;
                                        // Verify saved 512B sector layout in vnvram4
                                        if (vnvram4[3] != 0x37U || vnvram4[6] != 0x05U || vnvram4[13] != 0xAAU ||
                                            vnvram4[14] != 0x42U || vnvram4[50] != 0x42U || vnvram4[127] != 0xC9U) {
                                            fprintf(stderr,
                                                    "\n[tb_bebox_full] NVRAM SAVE DATA FAIL: [3]=0x%02x [6]=0x%02x [13]=0x%02x [14]=0x%02x [50]=0x%02x [127]=0x%02x\n",
                                                    vnvram4[3], vnvram4[6], vnvram4[13], vnvram4[14], vnvram4[50], vnvram4[127]);
                                            delete top;
                                            return 1;
                                        }
                                        for (size_t pad = 128; pad < 512; pad++) {
                                            if (vnvram4[pad] != 0x00U) {
                                                fprintf(stderr, "\n[tb_bebox_full] NVRAM PAD FAIL at %zu: 0x%02x\n", pad, vnvram4[pad]);
                                                delete top;
                                                return 1;
                                            }
                                        }

                                        // Simulate true cold power-off: first wipe M10K CMOS via blank 0x00 VD4 mount,
                                        // then reload saved vnvram4 across cold pwr_rst + rst -> Boot #5!
                                        std::vector<uint8_t> saved_copy = vnvram4;
                                        std::fill(vnvram4.begin(), vnvram4.end(), 0x00U);

                                        auto drive_vd4_load_while_reset = [&]() {
                                            for (int k = 0; k < 4096; k++) {
                                                if (top->sd_rd & (1U << 4)) {
                                                    top->sd_ack = (1U << 4);
                                                    for (uint32_t b = 0; b < 512; b++) {
                                                        top->sd_buff_addr = b;
                                                        top->sd_buff_dout = vnvram4[b];
                                                        top->sd_buff_wr   = 1;
                                                        step_sys_basic();
                                                    }
                                                    top->sd_buff_wr = 0;
                                                    top->sd_ack     = 0;
                                                    for (int w = 0; w < 200; w++) step_sys_basic();
                                                    return true;
                                                }
                                                step_sys_basic();
                                            }
                                            return false;
                                        };

                                        ddr_rd_q.clear();
                                        ddr_rd_beats_acc = ddr_rd_beats_ret;
                                        next_ddr_busy    = 0;
                                        next_ddr_rvalid  = 0;
                                        ddr_force_bp     = false;

                                        top->pwr_rst = 1;
                                        top->rst     = 1;
                                        for (int r = 0; r < 8; r++) step_sys_basic();
                                        top->pwr_rst = 0;
                                        for (int r = 0; r < 4; r++) step_sys_basic();
                                        mount_vd(4, vnvram4.size(), false);
                                        if (!drive_vd4_load_while_reset()) {
                                            fprintf(stderr, "\n[tb_bebox_full] NVRAM WIPE LOAD FAIL!\n");
                                            delete top;
                                            return 1;
                                        }

                                        // Now cold power-cycle again and mount the saved vnvram4 image
                                        vnvram4 = saved_copy;
                                        top->pwr_rst = 1;
                                        top->rst     = 1;
                                        for (int r = 0; r < 8; r++) step_sys_basic();
                                        top->pwr_rst = 0;
                                        for (int r = 0; r < 4; r++) step_sys_basic();
                                        mount_vd(4, vnvram4.size(), false);
                                        top->rst = 0;
                                        top->eval();
                                        if (!top->mach_rst_out) {
                                            fprintf(stderr, "\n[tb_bebox_full] NVRAM COLD RELOAD HOLD FAIL!\n");
                                            delete top;
                                            return 1;
                                        }
                                        if (!drive_vd4_load_while_reset() || top->mach_rst_out) {
                                            fprintf(stderr, "\n[tb_bebox_full] NVRAM COLD RELOAD RELEASE FAIL (mr=%u)!\n",
                                                    (unsigned)top->mach_rst_out);
                                            delete top;
                                            return 1;
                                        }
                                        // Mount a stock-mount_raw 1-track MCDA 3-session hybrid disc on Boot #5!
                                        // Track 1: ISO9660 PVD @ LBA 16 (vol_blks = 200)
                                        // Track 2: x86 BFS "1SFB" @ LBA 350 (+150 pregap, +512 superblock, num_blocks = 300)
                                        // Track 3: PPC BFS "BFS1" @ LBA 801 (+151 pregap, +0 superblock, total = 1000 sectors)
                                        mcda_toc_en = true;
                                        memset(mcda_toc, 0, sizeof(mcda_toc));
                                        memcpy(mcda_toc, "MCDA", 4);
                                        mcda_toc[4] = 1; mcda_toc[5] = 1; mcda_toc[6] = 1; mcda_toc[7] = 1;
                                        uint32_t raw_lo = 1000U;
                                        memcpy(&mcda_toc[8], &raw_lo, 4);
                                        mcda_toc[16] = 0x14;
                                        vcd1.assign(1000U * 2048U, 0x00U);
                                        for (uint32_t fr = 801U; fr < 803U; fr++) {
                                            uint8_t *fp = &vcd1[(size_t)fr * 2048U];
                                            for (uint32_t b = 0; b < 2048U; b++) {
                                                uint32_t c = ((fr - 801U) << 11) + b;
                                                fp[b] = (uint8_t)(((c * 53U) + ((c >> 4) * 17U) + 0x29U) & 0xFFU);
                                            }
                                        }
                                        // LBA 16: ISO9660 PVD (\x01CD001, big-endian vol_blks = 200 at +84..87)
                                        {
                                            uint8_t *p16 = &vcd1[16U * 2048U];
                                            p16[0] = 0x01U; memcpy(p16 + 1, "CD001", 5);
                                            p16[84] = 0x00U; p16[85] = 0x00U; p16[86] = 0x00U; p16[87] = 200U;
                                        }
                                        // LBA 350 (+512): x86 little-endian BFS ("1SFB", bshift=11, num_blocks=300)
                                        {
                                            uint8_t *p350 = &vcd1[350U * 2048U + 512U];
                                            memcpy(p350 + 32, "1SFB", 4);
                                            p350[44] = 11U;
                                            p350[48] = (uint8_t)(300U & 0xFFU);
                                            p350[49] = (uint8_t)(300U >> 8);
                                        }
                                        // LBA 801 (+0): PowerPC big-endian BFS ("BFS1" at +32..35; rest keeps test pattern)
                                        memcpy(&vcd1[801U * 2048U + 32U], "BFS1", 4);
                                        mount_vd(0, vdisk0.size(), false);
                                        mount_vd(1, vcd1.size(),   true);
                                        prev_mach_rst         = false;
                                        prev_blink            = 0xFF;
                                        saw_nvram_cold_reload = true;
                                        printf("[tb_bebox_full] [cyc %llu] *** COLD POWER-OFF + /saves VD4 RELOAD COMPLETE -> Boot #5 ***\n",
                                               (unsigned long long)cyc);
                                        fflush(stdout);
                                    }
                                }
                            } else {
                                top->sd_buff_addr = sd_byte_idx;
                            }
                        }
                    }
                }
            }

            step_ddr_pre(pre_busy, pre_rvalid, pre_rd, pre_we, pre_addr, pre_burst, pre_be, pre_din);

            top->clk_cpu = 0;
            top->clk_ddr = 0;
            if (sys_rise) top->clk_sys = 0;
            if (vid_rise) top->clk_vid = 0;
            top->ddram_busy       = next_ddr_busy;
            top->ddram_dout_ready = next_ddr_rvalid;
            top->ddram_dout       = next_ddr_rdata;
            top->eval();
            g_sub++;
        }
    }

    // Also dump raw VRAM at offset 0 (640x480) summary stats
    int vram_nonzero = 0;
    for (size_t i = 0; i < 640 * 480; i++) {
        if (g_vram[i] != 0) vram_nonzero++;
    }

    printf("\n[tb_bebox_full] Finished %llu cycles: CPU0 PC=0x%08x (ret=%llu), CPU1 PC=0x%08x (ret=%llu), frames=%d, vram_nonzero_px=%d, scsi_blocks_read=%llu\n",
           (unsigned long long)max_cycles,
           top->dbg_c0_pc, (unsigned long long)c0_ret,
           top->dbg_c1_pc, (unsigned long long)c1_ret,
           frames_captured, vram_nonzero, (unsigned long long)scsi_reads);

    delete top;
    if (selftest_mode) {
        fprintf(stderr, "[tb_bebox_full] SELFTEST TIMED OUT!\n");
        return 1;
    }
    return (saw_c1_rel && vram_nonzero > 1000) ? 0 : 1;
}
