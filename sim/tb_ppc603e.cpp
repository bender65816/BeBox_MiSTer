// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  tb_ppc603e.cpp -- Verilator Testbench for PowerPC 603e Core Compliance
//
//  Memory map for unit tests:
//    0x0000_0000 .. 0x003F_FFFF : 4 MB RAM (vectors, page tables, stack, data)
//    0x8000_0388                : Debug UART TX byte output (COM4)
//    0x7FFF_0000                : Test control & perf MMIO:
//      +0x00 write : PASS (0x50415353) or FAIL code
//      +0x04 write : Trigger snoop invalidate at written physical address
//      +0x08 write : Assert/clear ext_irq (bit 0) and smi_irq (bit 1)
//      +0x10 read  : 64-bit cycle counter (BE: +0x10 upper 32b, +0x14 lower 32b)
//      +0x18 read  : 64-bit retired insn counter (BE: +0x18 upper 32b, +0x1C lower 32b)
//      +0x20 write : Golden trace pause (nonzero) / resume (0)
//    0xFFF0_0000 .. 0xFFF0_FFFF : 64 KB Boot ROM (reset entry at 0xFFF0_0100)
//============================================================================

#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <vector>
#include "Vppc603e_core.h"
#include "verilated.h"

static constexpr size_t RAM_SIZE = 4 * 1024 * 1024;
static constexpr size_t ROM_SIZE = 64 * 1024;

static uint8_t g_ram[RAM_SIZE];
static uint8_t g_rom[ROM_SIZE];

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

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <rom_bin> [max_cycles]\n", argv[0]);
        return 1;
    }

    uint64_t max_cycles = (argc >= 3) ? strtoull(argv[2], nullptr, 0) : 500000ULL;
    bool trace = (getenv("PPC_TRACE") != nullptr);
    const char *dump_trace_path = getenv("PPC_DUMP_TRACE");
    const char *verify_trace_path = getenv("PPC_VERIFY_TRACE");

    FILE *dump_fp = nullptr;
    if (dump_trace_path && dump_trace_path[0] != '\0') {
        dump_fp = fopen(dump_trace_path, "w");
        if (!dump_fp) {
            perror("fopen PPC_DUMP_TRACE");
            return 1;
        }
    }

    FILE *verify_fp = nullptr;
    if (verify_trace_path && verify_trace_path[0] != '\0') {
        verify_fp = fopen(verify_trace_path, "r");
        if (!verify_fp) {
            perror("fopen PPC_VERIFY_TRACE");
            if (dump_fp) fclose(dump_fp);
            return 1;
        }
    }

    memset(g_ram, 0, sizeof(g_ram));
    memset(g_rom, 0xFF, sizeof(g_rom));

    FILE *f = fopen(argv[1], "rb");
    if (!f) {
        perror("fopen rom");
        if (dump_fp) fclose(dump_fp);
        if (verify_fp) fclose(verify_fp);
        return 1;
    }
    size_t n = fread(g_rom, 1, sizeof(g_rom), f);
    fclose(f);
    printf("[tb_ppc603e] Loaded %zu bytes into 0xFFF00000..0xFFF0FFFF\n", n);

    auto *top = new Vppc603e_core;
    top->clk = 0;
    top->rst = 1;
    top->hard_reset = 0;
    top->soft_reset_pulse = 0;
    top->cfg_is_603e = 1;
    top->tb_tick = 0;
    top->ext_irq = 0;
    top->smi_irq = 0;
    top->snoop_inv_valid = 0;
    top->snoop_inv_paddr = 0;
    top->snoop_icbi_valid = 0;
    top->snoop_icbi_paddr = 0;
    top->snoop_tlbie_req = 0;
    top->snoop_tlbie_set = 0;
    top->bus_ack = 0;
    top->bus_rvalid = 0;
    top->bus_rdata = 0;
    top->cfg_speed_sel = 0;
    top->pause_req = 0;
    top->ext_posted_empty = 1;
    top->ext_fpu_ack = 0;
    top->ext_fpu_is_op = 0;
    top->ext_fpu_busy = 0;
    top->ext_fpu_valid = 0;
    top->ext_fpu_fpr_we = 0;
    top->ext_fpu_fpr_wa = 0;
    top->ext_fpu_fpr_wdata = 0;
    top->ext_fpu_fpscr_we = 0;
    top->ext_fpu_fpscr_out = 0;
    top->ext_fpu_cr_we = 0;
    top->ext_fpu_cr_out = 0;

    // Reset for 8 cycles
    for (int i = 0; i < 16; i++) {
        top->clk = !top->clk;
        top->eval();
    }
    top->rst = 0;

    bool burst_active = false;
    uint32_t burst_addr = 0;
    int burst_beats_rem = 0;

    int test_status = -1;
    uint64_t retired = 0;
    uint64_t traced = 0;
    bool trace_paused = false;

    for (uint64_t cyc = 0; cyc < max_cycles; cyc++) {
        // Rising edge
        top->tb_tick = ((cyc % 4) == 0) ? 1 : 0;
        top->clk = 1;
        top->eval();

        if (top->dbg_retire) {
            retired++;
            if (trace) {
                printf("[cyc %7llu] PC=%08x MSR=%08x INSN=%08x\n",
                       (unsigned long long)cyc, top->dbg_pc, top->dbg_msr, top->dbg_insn);
            }
            if (!trace_paused) {
                if (dump_fp) {
                    fprintf(dump_fp, "%08x %08x %08x\n",
                            top->dbg_pc, top->dbg_insn, top->dbg_msr);
                }
                if (verify_fp) {
                    uint32_t exp_pc = 0, exp_insn = 0, exp_msr = 0;
                    if (fscanf(verify_fp, "%x %x %x", &exp_pc, &exp_insn, &exp_msr) != 3) {
                        fprintf(stderr,
                                "\n[tb_ppc603e] *** TRACE MISMATCH: actual trace longer than golden "
                                "(%llu entries) at cyc=%llu PC=%08x INSN=%08x MSR=%08x ***\n",
                                (unsigned long long)traced, (unsigned long long)cyc,
                                top->dbg_pc, top->dbg_insn, top->dbg_msr);
                        test_status = 3;
                        break;
                    }
                    if (exp_pc != top->dbg_pc || exp_insn != top->dbg_insn || exp_msr != top->dbg_msr) {
                        fprintf(stderr,
                                "\n[tb_ppc603e] *** TRACE MISMATCH at entry %llu (cyc=%llu, retired=%llu) ***\n"
                                "  expected: PC=%08x INSN=%08x MSR=%08x\n"
                                "  actual:   PC=%08x INSN=%08x MSR=%08x\n",
                                (unsigned long long)traced, (unsigned long long)cyc,
                                (unsigned long long)retired,
                                exp_pc, exp_insn, exp_msr,
                                top->dbg_pc, top->dbg_insn, top->dbg_msr);
                        test_status = 3;
                        break;
                    }
                }
                if (dump_fp || verify_fp) traced++;
            }
        }

        // Default clear 1-cycle bus responses & snoop pulses before computing next cycle's response
        uint8_t  next_ack = 0;
        uint8_t  next_rvalid = 0;
        uint64_t next_rdata = 0;
        uint8_t  next_snoop_valid = 0;
        uint32_t next_snoop_paddr = 0;

        if (burst_active) {
            next_rvalid = 1;
            if (burst_addr < RAM_SIZE) {
                next_rdata = read_be64(g_ram, burst_addr);
            } else if (burst_addr >= 0xFFF00000U && (burst_addr - 0xFFF00000U) < ROM_SIZE) {
                next_rdata = read_be64(g_rom, burst_addr - 0xFFF00000U);
            }
            burst_addr += 8;
            burst_beats_rem--;
            if (burst_beats_rem == 0) burst_active = false;
        } else if (top->bus_req) {
            uint32_t pa = top->bus_paddr & ~7U;
            if (top->bus_we) {
                next_ack = 1;
                if (pa < RAM_SIZE) {
                    write_be64(g_ram, pa, top->bus_wdata, top->bus_be);
                } else if (pa == 0x80000388U) {
                    if (top->bus_be & 0x80) {
                        char ch = (top->bus_wdata >> 56) & 0xFF;
                        putchar(ch);
                        fflush(stdout);
                    }
                } else if (pa == 0x7FFF0000U) {
                    if (top->bus_be & 0xF0) {
                        uint32_t val = (uint32_t)(top->bus_wdata >> 32);
                        if (val == 0x50415353U) {
                            double cpi = (retired > 0) ? ((double)cyc / (double)retired) : 0.0;
                            double ipc = (cyc > 0) ? ((double)retired / (double)cyc) : 0.0;
                            printf("\n[tb_ppc603e] *** TEST PASSED *** (cycles=%llu, retired=%llu, CPI=%.6f, IPC=%.6f)\n",
                                   (unsigned long long)cyc, (unsigned long long)retired, cpi, ipc);
                            test_status = 0;
                            break;
                        } else {
                            printf("\n[tb_ppc603e] *** TEST FAILED: code=0x%08x at PC=0x%08x ***\n",
                                   val, top->dbg_pc);
                            test_status = 1;
                            break;
                        }
                    }
                    if (top->bus_be & 0x0F) {
                        // +0x04: inject external snoop invalidate
                        next_snoop_valid = 1;
                        next_snoop_paddr = (uint32_t)(top->bus_wdata & 0xFFFFFFFFULL);
                    }
                } else if (pa == 0x7FFF0008U) {
                    if (top->bus_be & 0xF0) {
                        uint32_t irq_ctl = (uint32_t)(top->bus_wdata >> 32);
                        top->ext_irq = (irq_ctl & 1) ? 1 : 0;
                        top->smi_irq = (irq_ctl & 2) ? 1 : 0;
                    }
                } else if (pa == 0x7FFF0020U) {
                    if (top->bus_be & 0xF0) {
                        uint32_t ctl = (uint32_t)(top->bus_wdata >> 32);
                        trace_paused = (ctl != 0);
                    }
                }
            } else {
                next_rvalid = 1;
                if (pa < RAM_SIZE) {
                    next_rdata = read_be64(g_ram, pa);
                } else if (pa >= 0xFFF00000U && (pa - 0xFFF00000U) < ROM_SIZE) {
                    next_rdata = read_be64(g_rom, pa - 0xFFF00000U);
                } else if (pa == 0x7FFF0010U) {
                    next_rdata = cyc;
                } else if (pa == 0x7FFF0018U) {
                    next_rdata = retired;
                } else {
                    next_rdata = 0xFFFFFFFFFFFFFFFFULL;
                }
                if (top->bus_burst4) {
                    burst_active = true;
                    burst_addr = pa + 8;
                    burst_beats_rem = 3;
                }
            }
        }

        // Falling edge
        top->clk = 0;
        top->bus_ack = next_ack;
        top->bus_rvalid = next_rvalid;
        top->bus_rdata = next_rdata;
        top->snoop_inv_valid = next_snoop_valid;
        top->snoop_inv_paddr = next_snoop_paddr;
        top->eval();
    }

    if (test_status < 0) {
        double cpi = (retired > 0) ? ((double)max_cycles / (double)retired) : 0.0;
        double ipc = (max_cycles > 0) ? ((double)retired / (double)max_cycles) : 0.0;
        printf("\n[tb_ppc603e] *** TIMEOUT after %llu cycles (PC=0x%08x, retired=%llu, CPI=%.6f, IPC=%.6f) ***\n",
               (unsigned long long)max_cycles, top->dbg_pc, (unsigned long long)retired, cpi, ipc);
        test_status = 2;
    }

    if (verify_fp) {
        if (test_status == 0) {
            uint32_t exp_pc = 0, exp_insn = 0, exp_msr = 0;
            if (fscanf(verify_fp, "%x %x %x", &exp_pc, &exp_insn, &exp_msr) == 3) {
                fprintf(stderr,
                        "[tb_ppc603e] *** TRACE MISMATCH: actual trace ended early after %llu entries "
                        "(next expected: PC=%08x INSN=%08x MSR=%08x) ***\n",
                        (unsigned long long)traced, exp_pc, exp_insn, exp_msr);
                test_status = 3;
            } else {
                printf("[tb_ppc603e] *** TRACE VERIFIED *** (%llu entries matched)\n",
                       (unsigned long long)traced);
            }
        }
        fclose(verify_fp);
    }

    if (dump_fp) {
        fclose(dump_fp);
        if (test_status == 0) {
            printf("[tb_ppc603e] Dumped %llu trace entries to %s\n",
                   (unsigned long long)traced, dump_trace_path);
        }
    }

    delete top;
    return test_status;
}
