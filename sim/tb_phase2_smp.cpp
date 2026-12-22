// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  tb_phase2_smp.cpp -- Verilator Testbench for Dual-CPU SMP Cluster +
//                       Real BeBox bootnub.rom -> bootmain.rom/r3.rom Bringup
//============================================================================

#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <vector>
#include "Vbebox_cpu_cluster.h"
#include "verilated.h"

// 256 MB backing DDR3 simulation slice:
//   DDR3 word 0x0488_0000 .. (byte 0x2440_0000): 2 MB Main Flash ROM
//   DDR3 word 0x0600_0000 .. (byte 0x3000_0000): up to 256 MB Main DRAM
static constexpr size_t DRAM_SIM_SIZE  = 256 * 1024 * 1024;
static constexpr size_t FLASH_SIM_SIZE = 2 * 1024 * 1024;

static std::vector<uint8_t> g_dram;
static uint8_t g_flash[FLASH_SIM_SIZE];
static uint8_t g_nub[16384];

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

static uint32_t read_be32(const uint8_t *buf, size_t off) {
    return ((uint32_t)buf[off] << 24) | ((uint32_t)buf[off + 1] << 16) |
           ((uint32_t)buf[off + 2] << 8) | (uint32_t)buf[off + 3];
}

struct SimEnv {
    Vbebox_cpu_cluster *top = nullptr;
    bool     ddr_burst_active = false;
    uint32_t ddr_word_addr    = 0;
    int      ddr_beats_rem    = 0;
    uint64_t cyc              = 0;
    uint64_t c0_ret           = 0;
    uint64_t c1_ret           = 0;
    uint8_t  prev_blink       = 0xFF;
    bool     trace            = false;
    bool     saw_pass_fail    = false;
    int      pass_fail_code   = -1;

    void init(uint8_t mem_sel, const uint8_t *nub_img, bool trace_en) {
        trace = trace_en;
        top = new Vbebox_cpu_cluster;
        top->clk = 0;
        top->rst = 1;
        top->cfg_is_603e = 1;
        top->cfg_mem_sel = mem_sel;
        top->tb_tick = 0;
        top->bootnub_wr = 0;
        top->bootnub_addr = 0;
        top->bootnub_din = 0;
        top->irq_sources = 0;
        top->isa_blink_we = 0;
        top->isa_blink_wdata = 0;
        top->dma_req = 0;
        top->dma_we = 0;
        top->dma_pci_addr = 0;
        top->dma_be = 0;
        top->dma_wdata_be = 0;
        top->cfg_speed_sel = 0;
        top->pause_req_async = 0;
        top->l2_flush_req_async = 0;
        top->l2_flush_clr_magic_async = 0;
        top->pci_posted_empty = 1;
        top->pci_cfg_rdata = 0xFFFFFFFFU;
        top->pci_cfg_ack = 0;
        top->pci_io_rdata = 0xFFFFFFFFU;
        top->pci_io_ack = 0;
        top->pci_mem_rdata = 0xFFFFFFFFFFFFFFFFULL;
        top->pci_mem_ack = 0;
        top->pci_mem_rvalid = 0;
        top->pci_iack_vec = 0xFF;
        top->pci_iack_ack = 0;
        top->ddram_busy = 0;
        top->ddram_rvalid = 0;
        top->ddram_rdata = 0;

        // Load 16 KB Boot Nub into on-chip M10K while rst=1
        for (int addr = 0; addr < 16384; addr++) {
            top->bootnub_wr   = 1;
            top->bootnub_addr = addr;
            top->bootnub_din  = nub_img[addr];
            top->clk = 1; top->eval();
            top->clk = 0; top->eval();
        }
        top->bootnub_wr = 0;

        for (int i = 0; i < 8; i++) {
            top->clk = !top->clk;
            top->eval();
        }
        top->rst = 0;
    }

    uint64_t read_ddr_word(uint32_t waddr) const {
        if (waddr >= 0x06000000U && waddr < 0x06000000U + (DRAM_SIM_SIZE / 8)) {
            return read_be64(g_dram.data(), (size_t)(waddr - 0x06000000U) * 8);
        } else if (waddr >= 0x04880000U && waddr < 0x04880000U + (FLASH_SIM_SIZE / 8)) {
            return read_be64(g_flash, (size_t)(waddr - 0x04880000U) * 8);
        }
        return 0xFFFFFFFFFFFFFFFFULL;
    }

    void step(bool allow_test_port) {
        top->tb_tick = ((cyc % 6) == 0) ? 1 : 0; // ~8.33 MHz @ 50 MHz clk_sys
        top->clk = 1;
        top->eval();

        if (top->dbg_c0_retire) {
            c0_ret++;
            if (trace) {
                printf("[cyc %7llu] CPU0 PC=%08x MSR=%08x INSN=%08x\n",
                       (unsigned long long)cyc, top->dbg_c0_pc, top->dbg_c0_msr, top->dbg_c0_insn);
            }
        }
        if (top->dbg_c1_retire) {
            c1_ret++;
            if (trace) {
                printf("[cyc %7llu] CPU1 PC=%08x MSR=%08x INSN=%08x\n",
                       (unsigned long long)cyc, top->dbg_c1_pc, top->dbg_c1_msr, top->dbg_c1_insn);
            }
        }

        if (top->blinkenlights != prev_blink) {
            prev_blink = top->blinkenlights;
            printf("[tb_phase2_smp] [cyc %llu] Blinkenlights = 0x%02x (L=%u, R=%u)\n",
                   (unsigned long long)cyc, prev_blink, (prev_blink >> 4) & 0xF, prev_blink & 0xF);
        }

        // Downstream PCI/ISA Responder Stub for Phase 2
        uint8_t  next_cfg_ack = 0;
        uint32_t next_cfg_rd  = 0xFFFFFFFFU;
        uint8_t  next_io_ack  = 0;
        uint32_t next_io_rd   = 0xFFFFFFFFU;
        uint8_t  next_blink_we = 0;
        uint8_t  next_blink_wd = 0;

        if (top->pci_cfg_req) {
            next_cfg_ack = 1;
            // Stub 82378ZB SIO at dev 11 (0x8086:0x0484)
            if (top->pci_cfg_dev == 11 && top->pci_cfg_func == 0) {
                if (top->pci_cfg_reg == 0x00) next_cfg_rd = 0x04848086U;
                else                          next_cfg_rd = 0x00000000U;
            }
        }

        if (top->pci_io_req) {
            next_io_ack = 1;
            uint32_t ioa = top->pci_io_addr;
            if (top->pci_io_we) {
                if (ioa == 0x0C00U && (top->pci_io_be & 0x8)) {
                    next_blink_we = 1;
                    next_blink_wd = (top->pci_io_wdata >> 24) & 0xFF;
                }
                if (ioa == 0x0388U && (top->pci_io_be & 0x8)) {
                    char ch = (char)((top->pci_io_wdata >> 24) & 0xFF);
                    putchar(ch);
                    fflush(stdout);
                }
                if (allow_test_port && ioa == 0x0F00U && top->pci_io_be == 0xF) {
                    saw_pass_fail = true;
                    if (top->pci_io_wdata == 0x50415353U) {
                        printf("\n[tb_phase2_smp] *** SMP DUAL-CPU TEST PASSED *** (cyc=%llu, CPU0 ret=%llu, CPU1 ret=%llu)\n",
                               (unsigned long long)cyc, (unsigned long long)c0_ret, (unsigned long long)c1_ret);
                        pass_fail_code = 0;
                    } else {
                        printf("\n[tb_phase2_smp] *** SMP DUAL-CPU TEST FAILED: 0x%08x ***\n", top->pci_io_wdata);
                        pass_fail_code = 1;
                    }
                }
            } else {
                // Stub COM4 LSR (0x038D), FDC MSR (0x03F4), 8042 status (0x0064)
                if (ioa == 0x038CU) next_io_rd = 0x00600000U;
                if (ioa == 0x03FCU) next_io_rd = 0x00600000U;
                if (ioa == 0x03F4U) next_io_rd = 0x80000000U;
                if (ioa == 0x0064U) next_io_rd = 0x14000000U;
            }
        }

        // DDR3 Backing Memory Model
        uint8_t  next_ddr_rvalid = 0;
        uint64_t next_ddr_rdata  = 0;

        if (ddr_burst_active) {
            next_ddr_rvalid = 1;
            next_ddr_rdata  = read_ddr_word(ddr_word_addr);
            ddr_word_addr++;
            ddr_beats_rem--;
            if (ddr_beats_rem == 0) ddr_burst_active = false;
        } else if (top->ddram_rd) {
            next_ddr_rvalid = 1;
            next_ddr_rdata  = read_ddr_word(top->ddram_addr);
            if (top->ddram_burstcnt > 1) {
                ddr_burst_active = true;
                ddr_word_addr    = top->ddram_addr + 1;
                ddr_beats_rem    = top->ddram_burstcnt - 1;
            }
        } else if (top->ddram_we) {
            uint32_t waddr = top->ddram_addr;
            if (waddr >= 0x06000000U && waddr < 0x06000000U + (DRAM_SIM_SIZE / 8)) {
                write_be64(g_dram.data(), (size_t)(waddr - 0x06000000U) * 8, top->ddram_wdata, top->ddram_be);
            } else if (waddr >= 0x04880000U && waddr < 0x04880000U + (FLASH_SIM_SIZE / 8)) {
                write_be64(g_flash, (size_t)(waddr - 0x04880000U) * 8, top->ddram_wdata, top->ddram_be);
            }
        }

        // Falling edge
        top->clk             = 0;
        top->pci_cfg_ack     = next_cfg_ack;
        top->pci_cfg_rdata   = next_cfg_rd;
        top->pci_io_ack      = next_io_ack;
        top->pci_io_rdata    = next_io_rd;
        top->pci_mem_ack     = top->pci_mem_req && top->pci_mem_we;
        top->pci_mem_rvalid  = top->pci_mem_req && !top->pci_mem_we;
        top->pci_iack_ack    = top->pci_iack_req;
        top->isa_blink_we    = next_blink_we;
        top->isa_blink_wdata = next_blink_wd;
        top->ddram_rvalid    = next_ddr_rvalid;
        top->ddram_rdata     = next_ddr_rdata;
        top->eval();

        cyc++;
    }

    // Quiesce both CPUs and flush all dirty L2 lines to g_dram (preserving 0x3010..0x3017)
    bool pause_and_flush_l2() {
        top->pause_req_async = 1;
        bool paused = false;
        for (int i = 0; i < 100000; i++) {
            step(false);
            if (top->pause_ack) {
                paused = true;
                break;
            }
        }
        if (!paused) {
            fprintf(stderr, "[tb_phase2_smp] ERROR: timeout waiting for pause_ack before L2 flush\n");
            return false;
        }

        top->l2_flush_clr_magic_async = 0;
        top->l2_flush_req_async = 1;
        bool flushed = false;
        for (int i = 0; i < 200000; i++) {
            step(false);
            if (top->l2_flush_done) {
                flushed = true;
                break;
            }
        }
        top->l2_flush_req_async = 0;
        top->pause_req_async = 0;
        for (int i = 0; i < 8; i++) step(false);
        if (!flushed) {
            fprintf(stderr, "[tb_phase2_smp] ERROR: timeout waiting for l2_flush_done\n");
            return false;
        }
        return true;
    }

    // Coherent 32-bit RAM read through MPC105 DMA slave port (PCI 0x8000_0000 + addr)
    bool dma_read_be32(uint32_t ram_addr, uint32_t &out_val) {
        top->dma_req      = 1;
        top->dma_we       = 0;
        top->dma_pci_addr = 0x80000000U | (ram_addr & 0x3FFFFFFCU);
        top->dma_be       = 0xF;
        top->dma_wdata_be = 0;
        for (int i = 0; i < 2000; i++) {
            step(false);
            if (top->dma_rvalid) {
                out_val = top->dma_rdata_be;
                top->dma_req = 0;
                step(false);
                return true;
            }
        }
        top->dma_req = 0;
        return false;
    }

    ~SimEnv() {
        delete top;
    }
};

// Cold-boot (0x3014 == 0, unseeded) 256 MB (cfg_mem_sel = 3) bootnub.rom regression:
// Exercises full 8-bank SIMM sizing (0xfff00570) + RAM Test #1 (0xfff00788) +
// RAM Test #2 (0xfff007c8..0xfff00850) + bank packing (0xfff00610) through r3.rom handoff.
static int run_cold_256mb_bootnub_test(uint64_t max_cycles, bool trace) {
    printf("\n[tb_phase2_smp] === Cold-Boot 256 MB (cfg_mem_sel=3, unseeded 0x3014=0) bootnub.rom Regression ===\n");

    std::fill(g_dram.begin(), g_dram.end(), 0);

    // Prepare in-memory Boot Nub image: retain RAM Test #1 (0xfff00788) and RAM Test #2
    // (0xfff007c8..0xfff00850), and terminate the test table at 0x39a0 before the two full-RAM
    // linear sweeps (0xfff00854 / 0xfff008b4) so simulation finishes in < 5M cycles.
    uint8_t nub_cold[16384];
    memcpy(nub_cold, g_nub, sizeof(nub_cold));
    if (!getenv("BEBOX_FULL_LINEAR_MEMTEST")) {
        uint32_t e2_ptr = read_be32(nub_cold, 0x39A0);
        uint32_t e2_cnt = read_be32(nub_cold, 0x39A4);
        uint32_t e3_ptr = read_be32(nub_cold, 0x39A8);
        uint32_t e3_cnt = read_be32(nub_cold, 0x39AC);
        if (e2_ptr == 0x00600168U && e2_cnt == 1U && e3_ptr == 0x00600170U && e3_cnt == 1U) {
            memset(&nub_cold[0x39A0], 0, 16);
        }
    }

    SimEnv env;
    env.init(3, nub_cold, trace); // cfg_mem_sel = 3 -> 256 MB

    uint64_t cold_limit = (max_cycles < 8000000ULL) ? 8000000ULL : max_cycles;
    bool saw_ram_size_entry = false;
    bool saw_ram_test2      = false;
    bool saw_ram_init_done  = false;
    bool saw_r3_entry       = false;
    bool hit_zero_ram_halt  = false;
    uint64_t ram_init_done_cyc = 0;

    for (uint64_t i = 0; i < cold_limit; i++) {
        env.step(false);
        if (env.top->dbg_c0_retire) {
            uint32_t pc = env.top->dbg_c0_pc;
            if (pc == 0xFFF0049CU) saw_ram_size_entry = true;
            if (pc == 0xFFF007C8U) saw_ram_test2 = true;
            if (pc == 0xFFF001BCU && !saw_ram_init_done) {
                saw_ram_init_done = true;
                ram_init_done_cyc = env.cyc;
            }
            if (pc == 0xFFF00494U) {
                hit_zero_ram_halt = true;
                break;
            }
            if (saw_ram_init_done &&
                ((pc >= 0xFFF04000U && pc < 0xFFFF0000U) ||
                 (pc >= 0x00003000U && pc < 0x01000000U))) {
                saw_r3_entry = true;
                printf("[tb_phase2_smp] [cold-256MB cyc %llu] bootnub.rom handed off to r3.rom at PC=0x%08x (ram_init_done=%llu, CPU0 ret=%llu)\n",
                       (unsigned long long)env.cyc, pc,
                       (unsigned long long)ram_init_done_cyc, (unsigned long long)env.c0_ret);
                break;
            }
        }
    }

    if (hit_zero_ram_halt) {
        fprintf(stderr, "[tb_phase2_smp] FAIL (cold-256MB): bootnub.rom entered 0-MB RAM fatal halt at 0xFFF00494!\n");
        return 1;
    }

    // Read coherent values via MPC105 DMA before L2 flush, then flush L2 -> g_dram and cross-check
    uint32_t dma_3010 = 0, dma_3014 = 0, dma_3028 = 0;
    bool dma_ok = env.dma_read_be32(0x3010, dma_3010) &&
                  env.dma_read_be32(0x3014, dma_3014) &&
                  env.dma_read_be32(0x3028, dma_3028);

    if (!env.pause_and_flush_l2()) {
        return 1;
    }

    uint32_t ram_3010 = read_be32(g_dram.data(), 0x3010);
    uint32_t ram_3014 = read_be32(g_dram.data(), 0x3014);
    uint32_t ram_3028 = read_be32(g_dram.data(), 0x3028);

    printf("[tb_phase2_smp] [cold-256MB] cyc=%llu PC=0x%08x saw_size=%d saw_test2=%d saw_init_done=%d saw_r3=%d\n",
           (unsigned long long)env.cyc, env.top->dbg_c0_pc,
           (int)saw_ram_size_entry, (int)saw_ram_test2, (int)saw_ram_init_done, (int)saw_r3_entry);
    printf("[tb_phase2_smp] [cold-256MB] Coherent RAM: [0x3014]=0x%08x [0x3010]=0x%08x (%u MB) [0x3028]=0x%08x\n",
           ram_3014, ram_3010, ram_3010 / (1024U * 1024U), ram_3028);
    if (dma_ok) {
        printf("[tb_phase2_smp] [cold-256MB] DMA readback: [0x3014]=0x%08x [0x3010]=0x%08x [0x3028]=0x%08x\n",
               dma_3014, dma_3010, dma_3028);
    }

    bool ok = true;
    if (!saw_ram_size_entry || !saw_ram_test2 || !saw_ram_init_done) {
        fprintf(stderr, "[tb_phase2_smp] FAIL (cold-256MB): bootnub did not execute full cold SIMM sizing + RAM Test #2 "
                "(saw_size=%d saw_test2=%d saw_init_done=%d)\n",
                (int)saw_ram_size_entry, (int)saw_ram_test2, (int)saw_ram_init_done);
        ok = false;
    }
    if (!saw_r3_entry) {
        fprintf(stderr, "[tb_phase2_smp] FAIL (cold-256MB): bootnub did not reach r3.rom handoff within %llu cycles\n",
                (unsigned long long)cold_limit);
        ok = false;
    }
    if (dma_ok && (dma_3010 != ram_3010 || dma_3014 != ram_3014 || dma_3028 != ram_3028)) {
        fprintf(stderr, "[tb_phase2_smp] FAIL (cold-256MB): L2 flush vs DMA readback coherency mismatch!\n");
        ok = false;
    }
    if (ram_3014 != 0xFEEDBABEU) {
        fprintf(stderr, "[tb_phase2_smp] FAIL (cold-256MB): RAM[0x3014] = 0x%08x, expected 0xFEEDBABE\n", ram_3014);
        ok = false;
    }
    if (ram_3010 != 0x10000000U) {
        fprintf(stderr, "[tb_phase2_smp] FAIL (cold-256MB): RAM[0x3010] = 0x%08x (%u MB), expected 0x10000000 (256 MB)\n",
                ram_3010, ram_3010 / (1024U * 1024U));
        ok = false;
    }
    if (ram_3028 != 0x0000000FU) {
        fprintf(stderr, "[tb_phase2_smp] FAIL (cold-256MB): RAM[0x3028] = 0x%08x, expected 0x0000000F (4 x 64 MB SIMM banks 0..3)\n",
                ram_3028);
        ok = false;
    }

    if (ok) {
        printf("[tb_phase2_smp] *** COLD-BOOT 256 MB (4 x 64 MB SIMM BANKS) BOOTNUB REGRESSION PASSED! ***\n");
        return 0;
    }
    return 1;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <nub.rom> [main_flash.rom] [max_cycles]\n", argv[0]);
        return 1;
    }

    const char *nub_path   = argv[1];
    const char *flash_path = (argc >= 3 && strlen(argv[2]) > 0 && strcmp(argv[2], "-") != 0) ? argv[2] : nullptr;
    uint64_t max_cycles    = (argc >= 4) ? strtoull(argv[3], nullptr, 0) : 2000000ULL;
    bool real_rom_mode     = (flash_path != nullptr);
    bool trace             = (getenv("SMP_TRACE") != nullptr);

    g_dram.assign(DRAM_SIM_SIZE, 0);
    memset(g_flash, 0xFF, sizeof(g_flash));
    memset(g_nub, 0xFF, sizeof(g_nub));

    FILE *fn = fopen(nub_path, "rb");
    if (!fn) { perror("fopen nub"); return 1; }
    size_t nub_len = fread(g_nub, 1, sizeof(g_nub), fn);
    fclose(fn);
    printf("[tb_phase2_smp] Loaded Boot Nub (%zu bytes): %s\n", nub_len, nub_path);

    if (flash_path) {
        FILE *ff = fopen(flash_path, "rb");
        if (!ff) { perror("fopen flash"); return 1; }
        size_t fl_len = fread(g_flash, 1, sizeof(g_flash), ff);
        fclose(ff);
        printf("[tb_phase2_smp] Loaded Main Flash (%zu bytes): %s\n", fl_len, flash_path);
        // Pre-seed warm-boot magic if BEBOX_SKIP_MEMTEST=1 for fast Pass 1 dual-CPU bringup
        if (getenv("BEBOX_SKIP_MEMTEST")) {
            g_dram[0x3014] = 0xFE; g_dram[0x3015] = 0xED; g_dram[0x3016] = 0xBA; g_dram[0x3017] = 0xBE;
            g_dram[0x3028] = 0x00; g_dram[0x3029] = 0x00; g_dram[0x302A] = 0x00; g_dram[0x302B] = 0xFF;
        }
    }

    int status_code = -1;

    if (!(real_rom_mode && getenv("BEBOX_COLD_256MB_ONLY"))) {
        SimEnv env;
        env.init(4, g_nub, trace); // 16 MB SIMM in Bank 0 for fast Pass 1 / synthetic SMP tests

        bool saw_cpu1_release = false;
        bool saw_flash_exec   = false;

        for (uint64_t cyc = 0; cyc < max_cycles; cyc++) {
            env.step(true);

            if (env.saw_pass_fail) {
                status_code = env.pass_fail_code;
                break;
            }

            if (env.top->dbg_c0_retire) {
                if (real_rom_mode && !saw_flash_exec && env.top->dbg_c0_pc >= 0xFFF04000U && env.top->dbg_c0_pc < 0xFFFF0000U) {
                    saw_flash_exec = true;
                    printf("[tb_phase2_smp] [cyc %llu] CPU0 entered Main Flash ROM at PC=0x%08x! (RAM size @0x3010 = 0x%08x, magic @0x3014 = 0x%08x)\n",
                           (unsigned long long)cyc, env.top->dbg_c0_pc, read_be32(g_dram.data(), 0x3010), read_be32(g_dram.data(), 0x3014));
                }
                if (real_rom_mode && saw_flash_exec && env.top->dbg_c0_pc < 0x00100000U && env.top->dbg_c0_pc >= 0x00003000U) {
                    printf("[tb_phase2_smp] [cyc %llu] CPU0 jumped to unpacked Be Boot Loader in DRAM at PC=0x%08x!\n",
                           (unsigned long long)cyc, env.top->dbg_c0_pc);
                }
            }

            if (!saw_cpu1_release && !env.top->dbg_cpu1_reset) {
                saw_cpu1_release = true;
                printf("[tb_phase2_smp] [cyc %llu] *** CPU 1 RELEASED FROM HRESET! *** (CPU0 PC=0x%08x)\n",
                       (unsigned long long)cyc, env.top->dbg_c0_pc);
            }
            if (real_rom_mode && saw_cpu1_release && env.c1_ret > 200 && env.top->dbg_c0_pc < 0x01000000U) {
                env.pause_and_flush_l2();
                printf("[tb_phase2_smp] *** REAL BEBOX BOOTNUB -> BOOTMAIN DUAL-CPU BRINGUP VERIFIED! *** (CPU0 ret=%llu PC=0x%08x, CPU1 ret=%llu PC=0x%08x, memsize=0x%08x)\n",
                       (unsigned long long)env.c0_ret, env.top->dbg_c0_pc,
                       (unsigned long long)env.c1_ret, env.top->dbg_c1_pc,
                       read_be32(g_dram.data(), 0x3010));
                status_code = 0;
                break;
            }
        }

        if (status_code < 0) {
            printf("\n[tb_phase2_smp] *** ENDED at %llu cycles (CPU0 PC=0x%08x ret=%llu, CPU1 reset=%d PC=0x%08x ret=%llu, RAM @0x3010=0x%08x) ***\n",
                   (unsigned long long)max_cycles,
                   env.top->dbg_c0_pc, (unsigned long long)env.c0_ret,
                   env.top->dbg_cpu1_reset, env.top->dbg_c1_pc, (unsigned long long)env.c1_ret,
                   read_be32(g_dram.data(), 0x3010));
            return 2;
        }
        if (status_code != 0) {
            return status_code;
        }
    }

    // Pass 2: Cold-boot (unseeded 0x3014 == 0) 256 MB SIMM sizing & RAM Test #2 regression
    if (real_rom_mode) {
        return run_cold_256mb_bootnub_test(max_cycles, trace);
    }

    return 0;
}
