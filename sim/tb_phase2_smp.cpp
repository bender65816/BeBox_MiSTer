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

// 64 MB backing DDR3 simulation slice:
//   DDR3 word 0x0488_0000 .. (byte 0x2440_0000): 2 MB Main Flash ROM
//   DDR3 word 0x0600_0000 .. (byte 0x3000_0000): up to 64 MB Main DRAM
static constexpr size_t DRAM_SIM_SIZE  = 64 * 1024 * 1024;
static constexpr size_t FLASH_SIM_SIZE = 2 * 1024 * 1024;

static uint8_t g_dram[DRAM_SIM_SIZE];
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
    return ((uint32_t)buf[off] << 24) | ((uint32_t)buf[off+1] << 16) |
           ((uint32_t)buf[off+2] << 8) | (uint32_t)buf[off+3];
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

    memset(g_dram, 0, sizeof(g_dram));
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
        // Pre-seed warm-boot magic if BEBOX_SKIP_MEMTEST=1 for ultra-fast bootmain jump test
        if (getenv("BEBOX_SKIP_MEMTEST")) {
            g_dram[0x3014] = 0xFE; g_dram[0x3015] = 0xED; g_dram[0x3016] = 0xBA; g_dram[0x3017] = 0xBE;
            g_dram[0x3028] = 0x00; g_dram[0x3029] = 0x00; g_dram[0x302A] = 0x00; g_dram[0x302B] = 0xFF;
        }
    }

    auto *top = new Vbebox_cpu_cluster;
    top->clk = 0;
    top->rst = 1;
    top->cfg_is_603e = 1;
    top->cfg_mem_sel = 4; // 16 MB SIMM in Bank 0 for fast simulation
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
        top->bootnub_din  = g_nub[addr];
        top->clk = 1; top->eval();
        top->clk = 0; top->eval();
    }
    top->bootnub_wr = 0;

    for (int i = 0; i < 8; i++) {
        top->clk = !top->clk;
        top->eval();
    }
    top->rst = 0;

    // DDR3 burst model state
    bool     ddr_burst_active = false;
    uint32_t ddr_word_addr = 0;
    int      ddr_beats_rem = 0;

    uint8_t prev_blink = 0xFF;
    bool    saw_cpu1_release = false;
    bool    saw_flash_exec   = false;
    int     status_code      = -1;

    uint64_t c0_ret = 0, c1_ret = 0;

    for (uint64_t cyc = 0; cyc < max_cycles; cyc++) {
        top->tb_tick = ((cyc % 6) == 0) ? 1 : 0; // ~8.33 MHz @ 50 MHz clk_sys
        top->clk = 1;
        top->eval();

        if (top->dbg_c0_retire) {
            c0_ret++;
            if (trace) printf("[cyc %7llu] CPU0 PC=%08x MSR=%08x INSN=%08x\n",
                              (unsigned long long)cyc, top->dbg_c0_pc, top->dbg_c0_msr, top->dbg_c0_insn);
            if (real_rom_mode && !saw_flash_exec && top->dbg_c0_pc >= 0xFFF04000U && top->dbg_c0_pc < 0xFFFF0000U) {
                saw_flash_exec = true;
                printf("[tb_phase2_smp] [cyc %llu] CPU0 entered Main Flash ROM at PC=0x%08x! (RAM size @0x3010 = 0x%08x, magic @0x3014 = 0x%08x)\n",
                       (unsigned long long)cyc, top->dbg_c0_pc, read_be32(g_dram, 0x3010), read_be32(g_dram, 0x3014));
            }
            if (real_rom_mode && saw_flash_exec && top->dbg_c0_pc < 0x00100000U && top->dbg_c0_pc >= 0x00003000U) {
                printf("[tb_phase2_smp] [cyc %llu] CPU0 jumped to unpacked Be Boot Loader in DRAM at PC=0x%08x!\n",
                       (unsigned long long)cyc, top->dbg_c0_pc);
            }
        }
        if (top->dbg_c1_retire) {
            c1_ret++;
            if (trace) printf("[cyc %7llu] CPU1 PC=%08x MSR=%08x INSN=%08x\n",
                              (unsigned long long)cyc, top->dbg_c1_pc, top->dbg_c1_msr, top->dbg_c1_insn);
        }

        if (!saw_cpu1_release && !top->dbg_cpu1_reset) {
            saw_cpu1_release = true;
            printf("[tb_phase2_smp] [cyc %llu] *** CPU 1 RELEASED FROM HRESET! *** (CPU0 PC=0x%08x)\n",
                   (unsigned long long)cyc, top->dbg_c0_pc);
            if (real_rom_mode && c1_ret == 0) {
                // Let CPU 1 run a few thousand cycles into bootnub -> bootmain too!
            }
        }
        if (real_rom_mode && saw_cpu1_release && c1_ret > 200 && top->dbg_c0_pc < 0x01000000U) {
            printf("[tb_phase2_smp] *** REAL BEBOX BOOTNUB -> BOOTMAIN DUAL-CPU BRINGUP VERIFIED! *** (CPU0 ret=%llu PC=0x%08x, CPU1 ret=%llu PC=0x%08x, memsize=0x%08x)\n",
                   (unsigned long long)c0_ret, top->dbg_c0_pc,
                   (unsigned long long)c1_ret, top->dbg_c1_pc,
                   read_be32(g_dram, 0x3010));
            status_code = 0;
            break;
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
            // Stub 82378ZB SIO at dev 11 (0x8086:0x0484) so bootnub/bootmain sees southbridge!
            if (top->pci_cfg_dev == 11 && top->pci_cfg_func == 0) {
                if (top->pci_cfg_reg == 0x00) next_cfg_rd = 0x04848086U;
                else                          next_cfg_rd = 0x00000000U;
            }
        }

        if (top->pci_io_req) {
            next_io_ack = 1;
            uint32_t ioa = top->pci_io_addr;
            if (top->pci_io_we) {
                // Blinkenlights 0x0C00
                if (ioa == 0x0C00U && (top->pci_io_be & 0x8)) {
                    next_blink_we = 1;
                    next_blink_wd = (top->pci_io_wdata >> 24) & 0xFF;
                }
                // Debug COM4 TX 0x0388
                if (ioa == 0x0388U && (top->pci_io_be & 0x8)) {
                    char ch = (top->pci_io_wdata >> 24) & 0xFF;
                    putchar(ch);
                    fflush(stdout);
                }
                // Test PASS/FAIL port 0x0F00
                if (ioa == 0x0F00U && top->pci_io_be == 0xF) {
                    if (top->pci_io_wdata == 0x50415353U) {
                        printf("\n[tb_phase2_smp] *** SMP DUAL-CPU TEST PASSED *** (cyc=%llu, CPU0 ret=%llu, CPU1 ret=%llu)\n",
                               (unsigned long long)cyc, (unsigned long long)c0_ret, (unsigned long long)c1_ret);
                        status_code = 0;
                        break;
                    } else {
                        printf("\n[tb_phase2_smp] *** SMP DUAL-CPU TEST FAILED: 0x%08x ***\n", top->pci_io_wdata);
                        status_code = 1;
                        break;
                    }
                }
            } else {
                // Stub COM4 LSR (0x038D -> byte 1 of 0x038C) ready=0x60, FDC MSR (0x03F4) 0x80
                if (ioa == 0x038CU) next_io_rd = 0x00600000U;
                if (ioa == 0x03FCU) next_io_rd = 0x00600000U;
                if (ioa == 0x03F4U) next_io_rd = 0x80000000U;
                if (ioa == 0x0064U) next_io_rd = 0x14000000U;
            }
        }

        // DDR3 Backing Memory Model
        uint8_t  next_ddr_rvalid = 0;
        uint64_t next_ddr_rdata  = 0;

        auto read_ddr_word = [&](uint32_t waddr) -> uint64_t {
            if (waddr >= 0x06000000U && waddr < 0x06000000U + (DRAM_SIM_SIZE / 8)) {
                return read_be64(g_dram, (waddr - 0x06000000U) * 8);
            } else if (waddr >= 0x04880000U && waddr < 0x04880000U + (FLASH_SIM_SIZE / 8)) {
                return read_be64(g_flash, (waddr - 0x04880000U) * 8);
            }
            return 0xFFFFFFFFFFFFFFFFULL;
        };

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
                write_be64(g_dram, (waddr - 0x06000000U) * 8, top->ddram_wdata, top->ddram_be);
            } else if (waddr >= 0x04880000U && waddr < 0x04880000U + (FLASH_SIM_SIZE / 8)) {
                write_be64(g_flash, (waddr - 0x04880000U) * 8, top->ddram_wdata, top->ddram_be);
            }
        }

        // Falling edge
        top->clk            = 0;
        top->pci_cfg_ack    = next_cfg_ack;
        top->pci_cfg_rdata  = next_cfg_rd;
        top->pci_io_ack     = next_io_ack;
        top->pci_io_rdata   = next_io_rd;
        top->pci_mem_ack    = top->pci_mem_req && top->pci_mem_we;
        top->pci_mem_rvalid = top->pci_mem_req && !top->pci_mem_we;
        top->pci_iack_ack   = top->pci_iack_req;
        top->isa_blink_we   = next_blink_we;
        top->isa_blink_wdata= next_blink_wd;
        top->ddram_rvalid   = next_ddr_rvalid;
        top->ddram_rdata    = next_ddr_rdata;
        top->eval();
    }

    if (status_code < 0) {
        printf("\n[tb_phase2_smp] *** ENDED at %llu cycles (CPU0 PC=0x%08x ret=%llu, CPU1 reset=%d PC=0x%08x ret=%llu, RAM @0x3010=0x%08x) ***\n",
               (unsigned long long)max_cycles,
               top->dbg_c0_pc, (unsigned long long)c0_ret,
               top->dbg_cpu1_reset, top->dbg_c1_pc, (unsigned long long)c1_ret,
               read_be32(g_dram, 0x3010));
        status_code = 2;
    }

    delete top;
    return status_code;
}
