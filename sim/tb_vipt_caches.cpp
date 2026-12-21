// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  tb_vipt_caches.cpp -- Standalone Verilator Testbench for Alias-Free VIPT
//                        1-Cycle I$/D$, 4-Entry Coherent Store Buffer, SMP
//                        Snoop Races, and MPC603e MMU Refinements
//
//  Build & run (0 warnings with -Wall):
//    verilator -Wall --cc --exe --build -j 0 --Mdir /tmp/obj_vipt
//      rtl/cpu/ppc603e_caches.sv rtl/cpu/ppc603e_pkg.sv rtl/cpu/ppc603e_mmu.sv
//      sim/tb_vipt_caches.cpp -o /tmp/tb_vipt_caches && /tmp/tb_vipt_caches
//============================================================================

#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include "Vppc603e_caches.h"
#include "verilated.h"

static constexpr size_t RAM_SIZE = 1024 * 1024; // 1 MB backing memory
static uint8_t g_ram[RAM_SIZE];

#define CHECK(cond, msg, ...) do { \
    if (!(cond)) { \
        fprintf(stderr, "\n[tb_vipt_caches] FAIL at line %d: " msg "\n", __LINE__, ##__VA_ARGS__); \
        std::exit(1); \
    } \
} while (0)

static uint64_t ram_rd64(uint32_t pa) {
    uint32_t off = (pa & ~7U) & (RAM_SIZE - 1);
    uint64_t v = 0;
    for (int i = 0; i < 8; i++)
        v = (v << 8) | g_ram[off + i];
    return v;
}

static uint32_t ram_rd32(uint32_t pa) {
    uint32_t off = (pa & ~3U) & (RAM_SIZE - 1);
    uint32_t v = 0;
    for (int i = 0; i < 4; i++)
        v = (v << 8) | g_ram[off + i];
    return v;
}

static void ram_wr64(uint32_t pa, uint64_t val, uint8_t be) {
    uint32_t off = (pa & ~7U) & (RAM_SIZE - 1);
    for (int i = 0; i < 8; i++) {
        int lane = 7 - i;
        if (be & (1U << lane))
            g_ram[off + i] = static_cast<uint8_t>((val >> (lane * 8)) & 0xFFU);
    }
}

static void ram_wr32(uint32_t pa, uint32_t val) {
    uint32_t off = (pa & ~3U) & (RAM_SIZE - 1);
    g_ram[off + 0] = static_cast<uint8_t>((val >> 24) & 0xFFU);
    g_ram[off + 1] = static_cast<uint8_t>((val >> 16) & 0xFFU);
    g_ram[off + 2] = static_cast<uint8_t>((val >>  8) & 0xFFU);
    g_ram[off + 3] = static_cast<uint8_t>( val        & 0xFFU);
}

template <typename T>
static auto step_mmu_clk(T *top, uint8_t clk_val, uint8_t rst_val, int)
    -> decltype((void)top->ppc603e_mmu__02Eclk, void()) {
    top->ppc603e_mmu__02Eclk = clk_val;
    top->ppc603e_mmu__02Erst = rst_val;
}

template <typename T>
static void step_mmu_clk(T *, uint8_t, uint8_t, long) {}

// Simple configurable-latency 60x bus responders for I$ and D$
struct BusSim {
    Vppc603e_caches *top = nullptr;
    uint64_t cyc = 0;

    // I$ bus state
    int      ic_rd_delay_cfg = 1;
    bool     ic_active       = false;
    bool     ic_burst        = false;
    uint32_t ic_addr         = 0;
    int      ic_beats_left   = 0;
    int      ic_wait         = 0;

    // D$ bus state
    int      dc_rd_delay_cfg = 1;
    int      dc_wr_delay_cfg = 1;
    bool     dc_stall_writes = false;
    bool     dc_active       = false;
    bool     dc_is_wr        = false;
    bool     dc_burst        = false;
    uint32_t dc_addr         = 0;
    uint8_t  dc_be           = 0;
    uint64_t dc_wdata        = 0;
    int      dc_beats_left   = 0;
    int      dc_wait         = 0;

    // Recorded D$ bus history for ordering verification
    uint32_t dc_log_addr[32] = {};
    uint8_t  dc_log_we[32]   = {};
    int      dc_log_cnt      = 0;

    void clear_log() { dc_log_cnt = 0; }

    // Advance one full clock cycle: inputs set by caller before tick() are sampled at posedge;
    // bus responses update on negedge so combinational outputs settle cleanly for next cycle.
    void tick(uint8_t rst = 0) {
        top->ppc603e_icache__02Erst = rst;
        top->ppc603e_dcache__02Erst = rst;
        top->ppc603e_icache__02Elookup_req = top->ppc603e_icache__02Ereq;
        top->ppc603e_dcache__02Elookup_req = top->ppc603e_dcache__02Ereq;
        step_mmu_clk(top, 0, rst, 0);
        top->eval();

        // Posedge
        top->ppc603e_icache__02Eclk = 1;
        top->ppc603e_dcache__02Eclk = 1;
        step_mmu_clk(top, 1, rst, 0);
        top->eval();
        cyc++;

        // Compute next cycle's I$ bus response from post-posedge outputs
        uint8_t  next_ic_rvalid = 0;
        uint64_t next_ic_rdata  = 0;
        if (rst) {
            ic_active = false;
        } else {
            if (!ic_active && top->ppc603e_icache__02Ebus_req) {
                ic_active     = true;
                ic_burst      = (top->ppc603e_icache__02Ebus_burst4 != 0);
                ic_addr       = top->ppc603e_icache__02Ebus_paddr & ~7U;
                ic_beats_left = ic_burst ? 4 : 1;
                ic_wait       = ic_rd_delay_cfg - 1;
            }
            if (ic_active) {
                if (ic_wait > 0) {
                    ic_wait--;
                } else {
                    next_ic_rvalid = 1;
                    next_ic_rdata  = ram_rd64(ic_addr);
                    ic_addr += 8;
                    ic_beats_left--;
                    if (ic_beats_left == 0)
                        ic_active = false;
                    else
                        ic_wait = ic_rd_delay_cfg - 1;
                }
            }
        }

        // Compute next cycle's D$ bus response from post-posedge outputs
        uint8_t  next_dc_ack    = 0;
        uint8_t  next_dc_rvalid = 0;
        uint64_t next_dc_rdata  = 0;
        if (rst) {
            dc_active = false;
        } else {
            // If master aborted request (e.g. stwcx. cancelled by snoop), drop pending write
            if (dc_active && dc_is_wr && !top->ppc603e_dcache__02Ebus_req) {
                dc_active = false;
            }
            if (!dc_active && top->ppc603e_dcache__02Ebus_req) {
                dc_active = true;
                dc_is_wr  = (top->bus_we != 0);
                dc_burst  = (!dc_is_wr && top->ppc603e_dcache__02Ebus_burst4 != 0);
                dc_addr   = top->ppc603e_dcache__02Ebus_paddr & ~7U;
                dc_be     = top->bus_be;
                dc_wdata  = top->bus_wdata;
                dc_beats_left = dc_burst ? 4 : 1;
                dc_wait   = (dc_is_wr ? dc_wr_delay_cfg : dc_rd_delay_cfg) - 1;
            }
            if (dc_active) {
                if (dc_is_wr) {
                    if (!dc_stall_writes) {
                        if (dc_wait > 0) {
                            dc_wait--;
                        } else {
                            next_dc_ack = 1;
                            ram_wr64(dc_addr, top->bus_wdata, top->bus_be);
                            if (dc_log_cnt < 32) {
                                dc_log_addr[dc_log_cnt] = dc_addr;
                                dc_log_we[dc_log_cnt]   = 1;
                                dc_log_cnt++;
                            }
                            dc_active = false;
                        }
                    }
                } else {
                    if (dc_wait > 0) {
                        dc_wait--;
                    } else {
                        next_dc_rvalid = 1;
                        next_dc_rdata  = ram_rd64(dc_addr);
                        if (dc_log_cnt < 32) {
                            dc_log_addr[dc_log_cnt] = dc_addr;
                            dc_log_we[dc_log_cnt]   = 0;
                            dc_log_cnt++;
                        }
                        dc_addr += 8;
                        dc_beats_left--;
                        if (dc_beats_left == 0)
                            dc_active = false;
                        else
                            dc_wait = dc_rd_delay_cfg - 1;
                    }
                }
            }
        }

        // Negedge
        top->ppc603e_icache__02Eclk        = 0;
        top->ppc603e_dcache__02Eclk        = 0;
        top->ppc603e_icache__02Ebus_rvalid = next_ic_rvalid;
        top->ppc603e_icache__02Ebus_rdata  = next_ic_rdata;
        top->bus_ack                       = next_dc_ack;
        top->ppc603e_dcache__02Ebus_rvalid = next_dc_rvalid;
        top->ppc603e_dcache__02Ebus_rdata  = next_dc_rdata;
        step_mmu_clk(top, 0, rst, 0);
        top->eval();
    }
};

static inline uint16_t ea_didx(uint32_t addr) {
    return static_cast<uint16_t>((addr >> 3) & 0x1FFU);
}

// Optional MMU verification suite (compiled automatically when ppc603e_mmu.sv is included)
template <typename T>
static auto run_mmu_tests(T *top, BusSim &sim, int)
    -> decltype((void)top->cfg_is_603e, void()) {
    printf("  8. MPC603/603e MMU (cfg_is_603e KEY, SR[T]=1 DSI, 1-cycle MLAB bypass)... ");
    fflush(stdout);

    top->msr_ir          = 0;
    top->msr_dr          = 0;
    top->msr_pr          = 0;
    top->sdr1            = 0x00100000U;
    top->rpa_in          = 0;
    top->icmp_in         = 0;
    top->dcmp_in         = 0;
    top->srr1_way        = 0;
    top->sr_we           = 0;
    top->sr_idx          = 0;
    top->sr_wdata        = 0;
    top->tlbld_req       = 0;
    top->tlbli_req       = 0;
    top->tlbie_req       = 0;
    top->tlb_op_ea       = 0;
    top->snoop_tlbie_req = 0;
    top->snoop_tlbie_set = 0;
    top->ifetch_pre_en      = 0;
    top->ifetch_pre_ea      = 0;
    top->ifetch_pre_btb_ea  = 0;
    top->ifetch_pre_use_btb = 0;
    top->ifetch_req      = 0;
    top->ifetch_ea       = 0;
    top->data_pre_en     = 0;
    top->data_pre_ea     = 0;
    top->data_req        = 0;
    top->data_wr         = 0;
    top->data_ea         = 0;
    top->ifetch_commit   = 0;
    top->data_commit     = 0;
    top->cfg_is_603e     = 1;
    for (int i = 0; i < 4; i++) {
        top->ibatu[i] = 0;
        top->ibatl[i] = 0;
        top->dbatu[i] = 0;
        top->dbatl[i] = 0;
    }
    sim.tick(0);

    // Program SR[4] = Ks=1 (bit 30), Kp=1 (bit 29), VSID=0x111 (T=0) + pre-lookup 0x40001000
    top->sr_we         = 1;
    top->sr_idx        = 4;
    top->sr_wdata      = 0x60000111U;
    top->ifetch_pre_en = 1;
    top->ifetch_pre_ea = 0x40001000U;
    top->data_pre_en   = 1;
    top->data_pre_ea   = 0x40001000U;
    sim.tick(0);
    top->sr_we    = 0;

    // Immediately on the cycle after mtsr (while deferred MLAB write is pending!), verify bypass & KEY
    top->msr_ir     = 1;
    top->msr_dr     = 1;
    top->ifetch_req = 1;
    top->ifetch_ea  = 0x40001000U;
    top->data_req   = 1;
    top->data_wr    = 0;
    top->data_ea    = 0x40001000U;
    top->cfg_is_603e = 1;
    top->eval();
    CHECK(top->sr_rdata == 0x60000111U, "SR bypass readback mismatch: 0x%08x", top->sr_rdata);
    CHECK(top->ifetch_fault == 1, "Expected MMU_ITLB_MISS (1), got %u", top->ifetch_fault);
    CHECK(top->data_fault == 2,   "Expected MMU_DTLB_LMISS (2), got %u", top->data_fault);
    CHECK(top->ifetch_key == 1 && top->data_key == 1, "603e must report KEY=1 on TLB miss");

    // MPC603EUM/AD C.2: original 603 (cfg_is_603e=0) clears SRR1[12]/KEY=0 on TLB miss
    top->cfg_is_603e = 0;
    top->eval();
    CHECK(top->ifetch_key == 0 && top->data_key == 0, "603 must report KEY=0 on TLB miss");
    top->cfg_is_603e = 1;

    // Advance 1 cycle (testing sr_pend_we pre-lookup bypass) and 1 more cycle (steady-state MLAB read)
    sim.tick(0);
    CHECK(top->sr_rdata == 0x60000111U, "SR MLAB readback mismatch: 0x%08x", top->sr_rdata);
    CHECK(top->ifetch_key == 1 && top->data_key == 1, "Pend-bypass 603e KEY=1 mismatch");
    sim.tick(0);
    CHECK(top->ifetch_key == 1 && top->data_key == 1, "Steady-state 603e KEY=1 mismatch");

    // Test tlbld & tlbli same-cycle & 1-cycle deferred MLAB write bypass on VA 0x40001000 -> PA 0x00085000 (C=1, PP=10 RW)
    top->dcmp_in   = (1U << 31) | (0x111U << 7);
    top->icmp_in   = (1U << 31) | (0x111U << 7);
    top->rpa_in    = 0x00085000U | (1U << 7) | (0x2U << 3) | 0x2U;
    top->tlb_op_ea = 0x40001000U;
    top->srr1_way  = 1;
    top->tlbld_req = 1;
    top->tlbli_req = 1;
    sim.tick(0);
    top->tlbld_req = 0;
    top->tlbli_req = 0;
    top->eval();
    // Same cycle after tlbld/tlbli (served via bypass before MLAB write commits!)
    CHECK(top->ifetch_fault == 0 && top->ifetch_pa == 0x00085000U,
          "ITLB bypass failed: fault=%u pa=0x%08x", top->ifetch_fault, top->ifetch_pa);
    CHECK(top->data_fault == 0 && top->data_pa == 0x00085000U,
          "DTLB bypass failed: fault=%u pa=0x%08x", top->data_fault, top->data_pa);
    sim.tick(0);
    // Next cycle (pend bypass -> committed MLAB)
    CHECK(top->ifetch_fault == 0 && top->ifetch_pa == 0x00085000U, "ITLB pend bypass read failed");
    CHECK(top->data_fault == 0 && top->data_pa == 0x00085000U,     "DTLB pend bypass read failed");
    sim.tick(0);
    // Steady-state MLAB
    CHECK(top->ifetch_fault == 0 && top->ifetch_pa == 0x00085000U, "ITLB MLAB read failed");
    CHECK(top->data_fault == 0 && top->data_pa == 0x00085000U,     "DTLB MLAB read failed");

    // Verify asynchronous peer snoop_tlbie_req invalidates Stage B immediately even when pre_en == 0
    top->ifetch_pre_en   = 0;
    top->data_pre_en     = 0;
    top->snoop_tlbie_req = 1;
    top->snoop_tlbie_set = 1;
    sim.tick(0);
    top->snoop_tlbie_req = 0;
    top->eval();
    CHECK(top->ifetch_fault == 1 && top->data_fault == 2,
          "Peer snoop_tlbie_req must invalidate stalled Stage B immediately");

    // Program SR[5] = T=1 direct-store segment (bit 31 = 0x80000222):
    // MPC603EUM/AD Table 5-3: 603/603e has no direct-store interface -> MMU_DSI_PROT (6)
    top->sr_we       = 1;
    top->sr_idx      = 5;
    top->sr_wdata    = 0x80000222U;
    top->data_pre_en = 1;
    top->data_pre_ea = 0x50001000U;
    sim.tick(0);
    top->sr_we    = 0;

    top->data_ea  = 0x50001000U;
    top->data_req = 1;
    top->data_wr  = 0;
    top->eval();
    CHECK(top->data_fault == 6 && top->data_direct_store_dsi == 1,
          "SR[T]=1 load must raise MMU_DSI_PROT (6) + direct_store_dsi, got %u/%u",
          top->data_fault, top->data_direct_store_dsi);
    top->data_wr  = 1;
    top->eval();
    CHECK(top->data_fault == 6 && top->data_direct_store_dsi == 1,
          "SR[T]=1 store must raise MMU_DSI_PROT (6) + direct_store_dsi, got %u/%u",
          top->data_fault, top->data_direct_store_dsi);

    // DBAT match takes architectural priority over SR[T]=1
    top->dbatu[0] = 0x50000003U; // 128 KB @ 0x50000000, Vs=1, Vp=1
    top->dbatl[0] = 0x00040012U; // PA 0x00040000, WIMG=0010, PP=10
    sim.tick(0);
    CHECK(top->data_fault == 0 && top->data_pa == 0x00041000U && top->data_direct_store_dsi == 0,
          "DBAT0 must override SR[T]=1: fault=%u pa=0x%08x dsi=%u",
          top->data_fault, top->data_pa, top->data_direct_store_dsi);

    puts("OK");
}

template <typename T>
static void run_mmu_tests(T *, BusSim &, long) {}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    printf("[tb_vipt_caches] Starting Alias-Free VIPT + 4-Entry Coherent Store Buffer + SMP Snoop tests...\n");

    std::memset(g_ram, 0, sizeof(g_ram));
    for (uint32_t a = 0; a < RAM_SIZE; a += 4)
        ram_wr32(a, 0x38000000U ^ a);

    auto *top = new Vppc603e_caches;
    BusSim sim;
    sim.top = top;

    // Default all cache inputs
    top->ppc603e_icache__02Eclk        = 0;
    top->ppc603e_icache__02Erst        = 1;
    top->ppc603e_icache__02Ecache_en   = 1;
    top->ppc603e_icache__02Ecache_lock = 0;
    top->ppc603e_icache__02Eflash_inv  = 0;
    top->ppc603e_icache__02Ereq        = 0;
    top->ppc603e_icache__02Elookup_req = 0;
    top->ppc603e_icache__02Epaddr      = 0;
    top->ppc603e_icache__02Eci         = 0;
    top->inv_req                       = 0;
    top->inv_paddr                     = 0;
    top->ppc603e_icache__02Ebus_rvalid = 0;
    top->ppc603e_icache__02Ebus_rdata  = 0;
    top->ppc603e_icache__02Eidx_en     = 0;
    top->ppc603e_icache__02Eidx_ea     = 0;

    top->ppc603e_dcache__02Eclk        = 0;
    top->ppc603e_dcache__02Erst        = 1;
    top->ppc603e_dcache__02Ecache_en   = 1;
    top->ppc603e_dcache__02Ecache_lock = 0;
    top->ppc603e_dcache__02Eflash_inv  = 0;
    top->ppc603e_dcache__02Ereq        = 0;
    top->ppc603e_dcache__02Elookup_req = 0;
    top->m2_fast_rd_cand               = 0;
    top->m2_fast_wr_cand               = 0;
    top->m2_set                        = 0;
    top->we                            = 0;
    top->dcbz_op                       = 0;
    top->dcbi_op                       = 0;
    top->ppc603e_dcache__02Epaddr      = 0;
    top->be                            = 0xFF;
    top->wdata                         = 0;
    top->ppc603e_dcache__02Eci         = 0;
    top->is_lwarx                      = 0;
    top->is_stwcx                      = 0;
    top->snoop_inv_valid               = 0;
    top->snoop_inv_paddr               = 0;
    top->bus_ack                       = 0;
    top->ppc603e_dcache__02Ebus_rvalid = 0;
    top->ppc603e_dcache__02Ebus_rdata  = 0;
    top->ppc603e_dcache__02Eidx_en     = 0;
    top->ppc603e_dcache__02Eidx_ea     = 0;

    // Reset pulse + wait for 128-set M10K valid_ram initialization sweep
    for (int i = 0; i < 4; i++) sim.tick(1);
    for (int i = 0; i < 140; i++) sim.tick(0);
    CHECK(top->ppc603e_icache__02Eready == 1, "I$ not ready after reset clear");
    CHECK(top->ppc603e_dcache__02Eready == 1, "D$ not ready after reset clear");
    CHECK(top->sb_empty == 1, "D$ Store Buffer not empty after reset");

    // 1. VIPT I-cache: skip-lookup miss, 1-fetch/cycle sustained hits, stall hold
    printf("  1. VIPT I$ 1-cycle sustained hits, skip-lookup miss & idx_ea stall hold... ");
    fflush(stdout);

    // Warm 4 consecutive 32B lines (0x00001000 .. 0x0000107C = 32 instructions)
    for (uint32_t line = 0x00001000U; line < 0x00001080U; line += 32) {
        // Prime IF1 one cycle ahead
        top->ppc603e_icache__02Eidx_en = 1;
        top->ppc603e_icache__02Eidx_ea = ea_didx(line);
        sim.tick(0);

        // Present IF2 req: VIPT miss must skip IC_LOOKUP and assert bus_req immediately after 1 posedge
        top->ppc603e_icache__02Eidx_en = 0;
        top->ppc603e_icache__02Ereq    = 1;
        top->ppc603e_icache__02Epaddr  = line;
        top->eval();
        CHECK(top->valid == 0, "Unexpected VIPT I$ hit on cold line 0x%08x", line);
        sim.tick(0);
        CHECK(top->ppc603e_icache__02Ebus_req == 1 && top->ppc603e_icache__02Ebus_burst4 == 1,
              "VIPT I$ miss did not jump directly to IC_FILL on cycle 1");

        int guard = 0;
        while (!top->valid) {
            sim.tick(0);
            CHECK(++guard < 20, "Timeout waiting for I$ line fill");
        }
        CHECK(top->ppc603e_icache__02Erdata == ram_rd32(line), "I$ fill rdata mismatch");
        CHECK(top->rdata_odd == ram_rd32(line + 4), "I$ fill rdata_odd mismatch");
        CHECK(top->fill_was_snooped == 0, "Unsnooped I$ fill marked snooped");
        top->ppc603e_icache__02Ereq = 0;
        sim.tick(0); // IC_DONE -> IC_IDLE
    }

    // Prime PC = 0x00001000 in IF1
    top->ppc603e_icache__02Eidx_en = 1;
    top->ppc603e_icache__02Eidx_ea = ea_didx(0x00001000U);
    sim.tick(0);

    // Execute 32 consecutive instructions at TRUE 1.0 fetch/clock (0 stall cycles!)
    for (int i = 0; i < 32; i++) {
        uint32_t cur_pc  = 0x00001000U + static_cast<uint32_t>(i * 4);
        uint32_t next_pc = cur_pc + 4U;

        top->ppc603e_icache__02Ereq    = 1;
        top->ppc603e_icache__02Epaddr  = cur_pc;
        top->ppc603e_icache__02Eidx_en = (i < 31) ? 1 : 0;
        top->ppc603e_icache__02Eidx_ea = ea_didx(next_pc);
        top->eval();

        // Combinational 0-stall hit in IC_IDLE
        CHECK(top->valid == 1, "VIPT I$ failed 1-cycle hit at PC=0x%08x (iter %d)", cur_pc, i);
        CHECK(top->ppc603e_icache__02Erdata == ram_rd32(cur_pc),
              "VIPT I$ rdata mismatch at PC=0x%08x: got 0x%08x exp 0x%08x",
              cur_pc, top->ppc603e_icache__02Erdata, ram_rd32(cur_pc));
        CHECK(top->rdata_odd == ram_rd32((cur_pc & ~7U) + 4U), "VIPT I$ rdata_odd mismatch");
        CHECK(top->fill_was_snooped == 0, "VIPT I$ hit marked fill_was_snooped");

        sim.tick(0);
    }
    top->ppc603e_icache__02Ereq    = 0;
    top->ppc603e_icache__02Eidx_en = 0;

    // Test pipeline stall idx_ea hold: (a) holding idx_en=1 for 5 cycles, (b) dropping idx_en=0 for 5 cycles
    top->ppc603e_icache__02Eidx_en = 1;
    top->ppc603e_icache__02Eidx_ea = ea_didx(0x00001024U);
    for (int s = 0; s < 5; s++) sim.tick(0); // IF2 stalled while IF1 holds idx_ea
    top->ppc603e_icache__02Eidx_en = 0;
    for (int s = 0; s < 5; s++) sim.tick(0); // Stall continues even with idx_en=0
    top->ppc603e_icache__02Ereq    = 1;
    top->ppc603e_icache__02Epaddr  = 0x00001024U;
    top->eval();
    CHECK(top->valid == 1 && top->ppc603e_icache__02Erdata == ram_rd32(0x00001024U),
          "VIPT I$ lost primed state across multi-cycle pipeline stall");
    sim.tick(0);
    top->ppc603e_icache__02Ereq = 0;

    // Test classic backward-compatible unprimed fallback (paddr didx != primed didx)
    top->ppc603e_icache__02Ereq   = 1;
    top->ppc603e_icache__02Epaddr = 0x00001048U; // Unprimed set
    top->eval();
    CHECK(top->valid == 0, "Unprimed classic I$ request must transition through IC_LOOKUP");
    sim.tick(0);
    CHECK(top->valid == 1 && top->ppc603e_icache__02Erdata == ram_rd32(0x00001048U),
          "Classic IC_LOOKUP fallback hit failed");
    top->ppc603e_icache__02Ereq = 0;
    sim.tick(0);
    puts("OK");

    // 2. VIPT I-cache: same-cycle icbi + idx_en collision and multi-beat fill snoop
    printf("  2. VIPT I$ same-cycle icbi/idx_en collision & snooped IC_FILL... ");
    fflush(stdout);

    // Mutate RAM at cached address 0x00001000 and assert inv_req on the same cycle as idx_en
    ram_wr32(0x00001000U, 0x60000000U);
    top->ppc603e_icache__02Eidx_en = 1;
    top->ppc603e_icache__02Eidx_ea = ea_didx(0x00001000U);
    top->inv_req                   = 1;
    top->inv_paddr                 = 0x00001000U;
    sim.tick(0);

    // Next cycle: IF2 requests 0x00001000; idx_snoop_hit_r suppresses stale M10K valid_q hit
    top->ppc603e_icache__02Eidx_en = 0;
    top->inv_req                   = 0;
    top->ppc603e_icache__02Ereq    = 1;
    top->ppc603e_icache__02Epaddr  = 0x00001000U;
    top->eval();
    CHECK(top->valid == 0, "Stale M10K valid_q hit leaked after same-cycle icbi + idx_en!");
    while (!top->valid) sim.tick(0);
    CHECK(top->ppc603e_icache__02Erdata == 0x60000000U, "I$ did not refetch updated instruction after icbi");
    top->ppc603e_icache__02Ereq = 0;
    sim.tick(0);

    // Multi-beat IC_FILL snoop invalidation: slow I$ bus to 2 cycles/beat, miss on 0x00003000, snoop mid-burst
    sim.ic_rd_delay_cfg = 2;
    top->ppc603e_icache__02Eidx_en = 1;
    top->ppc603e_icache__02Eidx_ea = ea_didx(0x00003000U);
    sim.tick(0);
    top->ppc603e_icache__02Eidx_en = 0;
    top->ppc603e_icache__02Ereq    = 1;
    top->ppc603e_icache__02Epaddr  = 0x00003000U;
    sim.tick(0); // Enters IC_FILL
    sim.tick(0); // Beat 0 in flight
    // Inject snoop icbi on 0x00003000 mid-fill and rewrite 0x00003004 in RAM
    ram_wr32(0x00003004U, 0x4E800020U);
    top->inv_req   = 1;
    top->inv_paddr = 0x00003000U;
    sim.tick(0);
    top->inv_req   = 0;
    while (!top->valid) sim.tick(0);
    CHECK(top->fill_was_snooped == 1, "Snooped IC_FILL must assert fill_was_snooped=1 in IC_DONE");
    top->ppc603e_icache__02Ereq = 0;
    sim.tick(0);
    sim.ic_rd_delay_cfg = 1;

    // Verify snooped fill was not installed in valid_ram
    top->ppc603e_icache__02Eidx_en = 1;
    top->ppc603e_icache__02Eidx_ea = ea_didx(0x00003004U);
    sim.tick(0);
    top->ppc603e_icache__02Eidx_en = 0;
    top->ppc603e_icache__02Ereq    = 1;
    top->ppc603e_icache__02Epaddr  = 0x00003004U;
    top->eval();
    CHECK(top->valid == 0, "Snooped IC_FILL illegally allocated valid line in I$!");
    while (!top->valid) sim.tick(0);
    CHECK(top->ppc603e_icache__02Erdata == 0x4E800020U && top->fill_was_snooped == 0,
          "Refetch after snooped IC_FILL returned wrong instruction");
    top->ppc603e_icache__02Ereq = 0;
    sim.tick(0);
    puts("OK");

    // 3. VIPT D-cache: 1-cycle sustained load hits and pipeline stall idx_ea hold
    printf("  3. VIPT D$ 1-cycle sustained load hits & stall idx_ea hold... ");
    fflush(stdout);

    // Seed & warm 8 distinct 32B cache lines in D$ (0x00020000 .. 0x000200FF)
    for (int i = 0; i < 32; i++) {
        uint32_t pa = 0x00020000U + static_cast<uint32_t>(i * 8);
        ram_wr64(pa, 0xA500000000000000ULL | (static_cast<uint64_t>(i) << 32) | (0x1000U + i), 0xFF);
    }
    for (uint32_t line = 0x00020000U; line < 0x00020100U; line += 32) {
        top->ppc603e_dcache__02Eidx_en = 1;
        top->ppc603e_dcache__02Eidx_ea = ea_didx(line);
        sim.tick(0);
        top->ppc603e_dcache__02Eidx_en = 0;
        top->ppc603e_dcache__02Ereq    = 1;
        top->we                        = 0;
        top->ppc603e_dcache__02Epaddr  = line;
        top->eval();
        CHECK(top->done == 0, "Unexpected D$ hit on cold line");
        sim.tick(0);
        CHECK(top->ppc603e_dcache__02Ebus_req == 1 && top->ppc603e_dcache__02Ebus_burst4 == 1,
              "VIPT D$ load miss did not skip DC_LOOKUP straight to DC_FILL");
        while (!top->done) sim.tick(0);
        CHECK(top->ppc603e_dcache__02Erdata == ram_rd64(line), "D$ cold fill data mismatch");
        top->ppc603e_dcache__02Ereq = 0;
        sim.tick(0);
    }

    // Prime EX with 0x00020000 and run 16 consecutive VIPT loads at 1.0 load/cycle
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00020000U);
    sim.tick(0);
    for (int i = 0; i < 16; i++) {
        uint32_t cur_pa  = 0x00020000U + static_cast<uint32_t>(i * 8);
        uint32_t next_pa = cur_pa + 8U;
        top->ppc603e_dcache__02Ereq    = 1;
        top->we                        = 0;
        top->ppc603e_dcache__02Epaddr  = cur_pa;
        top->ppc603e_dcache__02Eidx_en = (i < 15) ? 1 : 0;
        top->ppc603e_dcache__02Eidx_ea = ea_didx(next_pa);
        top->eval();
        CHECK(top->done == 1, "VIPT D$ failed 1-cycle load hit at PA=0x%08x", cur_pa);
        CHECK(top->ppc603e_dcache__02Erdata == ram_rd64(cur_pa), "VIPT D$ load data mismatch");
        sim.tick(0);
    }
    top->ppc603e_dcache__02Ereq    = 0;
    top->ppc603e_dcache__02Eidx_en = 0;

    // Stall hold test on D$
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00020088U);
    for (int s = 0; s < 4; s++) sim.tick(0);
    top->ppc603e_dcache__02Eidx_en = 0;
    for (int s = 0; s < 4; s++) sim.tick(0);
    top->ppc603e_dcache__02Ereq   = 1;
    top->ppc603e_dcache__02Epaddr = 0x00020088U;
    top->eval();
    CHECK(top->done == 1 && top->ppc603e_dcache__02Erdata == ram_rd64(0x00020088U),
          "VIPT D$ lost primed index across stall");
    sim.tick(0);
    top->ppc603e_dcache__02Ereq = 0;
    puts("OK");

    // 4. 4-entry Store Buffer posting, concurrent 1-cycle VIPT loads, full stall
    printf("  4. 4-entry Store Buffer 0-stall posting + concurrent 1-cycle VIPT loads... ");
    fflush(stdout);

    // Slow 60x write bus to 5 cycles/write so SB stays populated during VIPT loads
    sim.dc_wr_delay_cfg = 5;
    const uint32_t st_addrs[4] = {
        0x00020000U, // Cached line 0 (write-hit, upper word)
        0x00020020U, // Cached line 1 (write-hit, lower word)
        0x00050000U, // Cold line (write-miss)
        0x00050020U  // Cold line (write-miss)
    };
    const uint8_t  st_bes[4]   = { 0xF0, 0x0F, 0xFF, 0xF0 };
    const uint64_t st_vals[4]  = {
        0xDEADBEEF00000000ULL,
        0x00000000CAFEBABEULL,
        0x0123456789ABCDEFULL,
        0xFEEDFACE00000000ULL
    };

    // Prime first store in EX
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(st_addrs[0]);
    sim.tick(0);

    // Post all 4 stores in 4 consecutive clock cycles (0 stall cycles each!), priming first load on cycle 3
    for (int i = 0; i < 4; i++) {
        uint32_t next_ea = (i < 3) ? st_addrs[i + 1] : 0x00020040U;
        top->ppc603e_dcache__02Ereq    = 1;
        top->we                        = 1;
        top->ppc603e_dcache__02Epaddr  = st_addrs[i];
        top->be                        = st_bes[i];
        top->wdata                     = st_vals[i];
        top->ppc603e_dcache__02Eidx_en = 1;
        top->ppc603e_dcache__02Eidx_ea = ea_didx(next_ea);
        top->eval();
        CHECK(top->done == 1, "VIPT store %d failed 0-stall post into Store Buffer", i);
        sim.tick(0);
    }
    CHECK(top->sb_empty == 0, "Store Buffer should be non-empty while draining 4 slow writes");

    // Execute 8 back-to-back 1-cycle VIPT loads while SB drains writes on the 60x bus
    top->we = 0;
    for (int i = 0; i < 8; i++) {
        uint32_t cur_pa  = 0x00020040U + static_cast<uint32_t>(i * 8);
        uint32_t next_pa = cur_pa + 8U;
        top->ppc603e_dcache__02Ereq    = 1;
        top->ppc603e_dcache__02Epaddr  = cur_pa;
        top->ppc603e_dcache__02Eidx_en = (i < 7) ? 1 : 0;
        top->ppc603e_dcache__02Eidx_ea = ea_didx(next_pa);
        top->eval();
        CHECK(top->done == 1, "Concurrent VIPT load %d stalled during background SB drain!", i);
        CHECK(top->ppc603e_dcache__02Erdata == ram_rd64(cur_pa), "Concurrent VIPT load data mismatch");
        sim.tick(0);
    }
    top->ppc603e_dcache__02Ereq    = 0;
    top->ppc603e_dcache__02Eidx_en = 0;

    // Wait for SB drain and verify RAM and local L1 D$ data_ram updates
    int drain_guard = 0;
    while (!top->sb_empty) {
        sim.tick(0);
        CHECK(++drain_guard < 40, "Timeout waiting for Store Buffer drain");
    }
    CHECK((ram_rd64(0x00020000U) >> 32) == 0xDEADBEEFU, "SB write 0 missing in RAM");
    CHECK((ram_rd64(0x00020020U) & 0xFFFFFFFFULL) == 0xCAFEBABEU, "SB write 1 missing in RAM");
    CHECK(ram_rd64(0x00050000U) == 0x0123456789ABCDEFULL, "SB write 2 missing in RAM");

    // Verify local L1 D$ hit on 0x00020000 and 0x00020020 returns merged bytes in 1 cycle
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00020000U);
    sim.tick(0);
    top->ppc603e_dcache__02Ereq    = 1;
    top->ppc603e_dcache__02Epaddr  = 0x00020000U;
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00020020U);
    top->eval();
    CHECK(top->done == 1 && top->ppc603e_dcache__02Erdata == ram_rd64(0x00020000U),
          "L1 D$ data_ram not updated by background SB write-through hit (line 0)!");
    sim.tick(0);
    top->ppc603e_dcache__02Epaddr  = 0x00020020U;
    top->ppc603e_dcache__02Eidx_en = 0;
    top->eval();
    CHECK(top->done == 1 && top->ppc603e_dcache__02Erdata == ram_rd64(0x00020020U),
          "L1 D$ data_ram not updated by background SB write-through hit (line 1)!");
    sim.tick(0);
    top->ppc603e_dcache__02Ereq = 0;

    // Test 5th store backpressure when SB is completely full (dc_stall_writes = true)
    sim.dc_stall_writes = true;
    for (int i = 0; i < 4; i++) {
        uint32_t pa = 0x00060000U + static_cast<uint32_t>(i * 8);
        top->ppc603e_dcache__02Eidx_en = 1;
        top->ppc603e_dcache__02Eidx_ea = ea_didx(pa);
        sim.tick(0);
        top->ppc603e_dcache__02Eidx_en = 0;
        top->ppc603e_dcache__02Ereq    = 1;
        top->we                        = 1;
        top->ppc603e_dcache__02Epaddr  = pa;
        top->be                        = 0xFF;
        top->wdata                     = 0x7700000000000000ULL + i;
        top->eval();
        CHECK(top->done == 1, "SB should accept entry %d/4", i + 1);
        sim.tick(0);
        top->ppc603e_dcache__02Ereq = 0;
    }
    // 5th store must stall (done == 0) while dc_stall_writes holds all 4 entries in SB
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00060020U);
    sim.tick(0);
    top->ppc603e_dcache__02Eidx_en = 0;
    top->ppc603e_dcache__02Ereq    = 1;
    top->we                        = 1;
    top->ppc603e_dcache__02Epaddr  = 0x00060020U;
    top->wdata                     = 0x7700000000000099ULL;
    top->eval();
    CHECK(top->done == 0, "5th store must stall when 4-entry SB is full!");
    sim.tick(0);
    CHECK(top->done == 0, "5th store must remain stalled in DC_WAIT_SB while SB is full!");
    sim.dc_stall_writes = false;
    sim.dc_wr_delay_cfg = 1;
    int fifth_guard = 0;
    while (!top->done) {
        sim.tick(0);
        CHECK(++fifth_guard < 15, "Timeout waiting for 5th store to post once SB freed a slot");
    }
    top->ppc603e_dcache__02Ereq = 0;
    top->we                     = 0;
    while (!top->sb_empty) sim.tick(0);
    CHECK(ram_rd64(0x00060020U) == 0x7700000000000099ULL, "5th store did not commit to RAM");
    puts("OK");

    // 5. Same-line RAW hazard (sb_hit_line), M10K RDW guard, and MMIO ordering
    printf("  5. Same-line RAW sb_hit_line stall, same-didx RDW guard & CI ordering... ");
    fflush(stdout);

    sim.dc_wr_delay_cfg = 4;
    // Prime store to cached 0x00020000 in EX
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00020000U);
    sim.tick(0);

    // Cycle T: Store 0x13579BDF to 0x00020000 in MEM while Load to 0x00020000 primes idx_ea in EX
    uint64_t prev_dw = ram_rd64(0x00020000U);
    uint64_t exp_dw  = (0x13579BDFULL << 32) | (prev_dw & 0xFFFFFFFFULL);
    top->ppc603e_dcache__02Ereq    = 1;
    top->we                        = 1;
    top->ppc603e_dcache__02Epaddr  = 0x00020000U;
    top->be                        = 0xF0;
    top->wdata                     = 0x13579BDF00000000ULL;
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00020000U);
    top->eval();
    CHECK(top->done == 1, "RAW test VIPT store should post in 0 stalls");
    sim.tick(0);

    // Cycle T+1: Load to 0x00020000 arrives in MEM and stalls on sb_hit_line
    top->ppc603e_dcache__02Eidx_en = 0;
    top->ppc603e_dcache__02Ereq    = 1;
    top->we                        = 0;
    top->ppc603e_dcache__02Epaddr  = 0x00020000U;
    top->be                        = 0xFF;
    top->eval();
    CHECK(top->done == 0, "Back-to-back same-line VIPT load illegally bypassed SB with stale data_ram!");

    int raw_guard = 0;
    while (!top->done) {
        sim.tick(0);
        CHECK(++raw_guard < 20, "Timeout waiting for same-line RAW load after SB drain");
    }
    CHECK(top->ppc603e_dcache__02Erdata == exp_dw,
          "Same-line RAW load returned stale bytes: got 0x%016llx exp 0x%016llx",
          static_cast<unsigned long long>(top->ppc603e_dcache__02Erdata),
          static_cast<unsigned long long>(exp_dw));
    top->ppc603e_dcache__02Ereq = 0;
    sim.tick(0);

    // Test exact-cycle M10K Simple-Dual-Port RDW collision (bus_ack writes didx D0 on exact posedge EX primes D0)
    sim.dc_wr_delay_cfg = 1;
    sim.dc_stall_writes = true;
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00020000U);
    sim.tick(0);
    top->ppc603e_dcache__02Eidx_en = 0;
    top->ppc603e_dcache__02Ereq    = 1;
    top->we                        = 1;
    top->ppc603e_dcache__02Epaddr  = 0x00020000U;
    top->be                        = 0x0F;
    top->wdata                     = 0x000000002468ACE0ULL;
    top->eval();
    CHECK(top->done == 1, "RDW test store failed to post");
    sim.tick(0); // Store in SB; next tick launches bus_req
    top->ppc603e_dcache__02Ereq = 0;
    top->we                     = 0;
    sim.tick(0); // bus_req is now 1, stalled
    sim.dc_stall_writes = false;
    sim.dc_wr_delay_cfg = 1;
    sim.tick(0); // Negedge sets top->bus_ack = 1 for upcoming posedge
    CHECK(top->bus_ack == 1, "Expected bus_ack==1 setup for exact-cycle RDW collision test");

    // Sub-test 5a: Load arriving 1 cycle after bus_ack==1 (while wt_wb_valid_r commits to data_ram)
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00020000U);
    sim.tick(0);

    top->ppc603e_dcache__02Eidx_en = 0;
    top->ppc603e_dcache__02Ereq    = 1;
    top->we                        = 0;
    top->ppc603e_dcache__02Epaddr  = 0x00020000U;
    top->eval();
    CHECK(top->done == 0, "Pending wt_wb_valid_r writeback must stall load instead of returning stale data");
    sim.tick(0); // DC_IDLE -> DC_WAIT_SB while wt_wb_valid_r writes data_ram
    CHECK(top->done == 0, "DC_WAIT_SB must wait 1 cycle for post-write M10K read");
    sim.tick(0); // DC_WAIT_SB -> DC_LOOKUP
    CHECK(top->done == 1 && top->ppc603e_dcache__02Erdata == 0x13579BDF2468ACE0ULL,
          "Post-writeback load returned wrong data: 0x%016llx",
          static_cast<unsigned long long>(top->ppc603e_dcache__02Erdata));
    top->ppc603e_dcache__02Ereq = 0;
    sim.tick(0);

    // Sub-test 5b: Exact-cycle M10K Simple-Dual-Port RDW collision (idx_en=1 on the wt_wb_valid_r write cycle)
    sim.dc_stall_writes = true;
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00020000U);
    sim.tick(0);
    top->ppc603e_dcache__02Eidx_en = 0;
    top->ppc603e_dcache__02Ereq    = 1;
    top->we                        = 1;
    top->ppc603e_dcache__02Epaddr  = 0x00020000U;
    top->be                        = 0xF0;
    top->wdata                     = 0xCAFEBABE00000000ULL;
    top->eval();
    CHECK(top->done == 1, "RDW 5b test store failed to post");
    sim.tick(0);
    top->ppc603e_dcache__02Ereq = 0;
    top->we                     = 0;
    sim.tick(0);
    sim.dc_stall_writes = false;
    sim.dc_wr_delay_cfg = 1;
    sim.tick(0);
    CHECK(top->bus_ack == 1, "Expected bus_ack==1 setup for 5b RDW test");
    sim.tick(0); // bus_ack pops SB into wt_wb_valid_r=1 for upcoming cycle

    // Now wt_wb_valid_r==1 writes data_ram[0x00020000] on the exact posedge EX drives idx_en=1
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00020000U);
    sim.tick(0);

    top->ppc603e_dcache__02Eidx_en = 0;
    top->ppc603e_dcache__02Ereq    = 1;
    top->we                        = 0;
    top->ppc603e_dcache__02Epaddr  = 0x00020000U;
    top->eval();
    CHECK(top->done == 0, "RDW collision must defer 1 cycle to DC_LOOKUP instead of returning M10K OLD_DATA");
    sim.tick(0);
    CHECK(top->done == 1 && top->ppc603e_dcache__02Erdata == 0xCAFEBABE2468ACE0ULL,
          "RDW collision load returned wrong data: 0x%016llx",
          static_cast<unsigned long long>(top->ppc603e_dcache__02Erdata));
    top->ppc603e_dcache__02Ereq = 0;
    sim.tick(0);

    // Test CI==1 MMIO ordering: 2 posted RAM stores drain before subsequent CI==1 load
    sim.clear_log();
    sim.dc_wr_delay_cfg = 3;
    for (int i = 0; i < 2; i++) {
        uint32_t pa = 0x00020040U + static_cast<uint32_t>(i * 8);
        top->ppc603e_dcache__02Eidx_en = 1;
        top->ppc603e_dcache__02Eidx_ea = ea_didx(pa);
        sim.tick(0);
        top->ppc603e_dcache__02Eidx_en = 0;
        top->ppc603e_dcache__02Ereq    = 1;
        top->we                        = 1;
        top->ppc603e_dcache__02Epaddr  = pa;
        top->be                        = 0xFF;
        top->wdata                     = 0x55AA000000000000ULL + i;
        sim.tick(0);
        top->ppc603e_dcache__02Ereq = 0;
    }
    // Issue CI==1 load from 0x00070000 immediately while 2 posted stores are still in SB
    top->ppc603e_dcache__02Ereq   = 1;
    top->we                       = 0;
    top->ppc603e_dcache__02Eci    = 1;
    top->ppc603e_dcache__02Epaddr = 0x00070000U;
    top->eval();
    while (!top->done) sim.tick(0);
    top->ppc603e_dcache__02Ereq = 0;
    top->ppc603e_dcache__02Eci  = 0;
    sim.tick(0);
    sim.dc_wr_delay_cfg = 1;
    CHECK(sim.dc_log_cnt == 3 &&
          sim.dc_log_we[0] == 1 && sim.dc_log_addr[0] == 0x00020040U &&
          sim.dc_log_we[1] == 1 && sim.dc_log_addr[1] == 0x00020048U &&
          sim.dc_log_we[2] == 0 && sim.dc_log_addr[2] == 0x00070000U,
          "CI==1 load violated bus ordering relative to prior posted stores!");
    puts("OK");

    // 6. Snoop invalidation mid-SB residency (clearing wt_hit) and snooped DC_FILL
    printf("  6. Snoop invalidation mid-SB residency (wt_hit clear) & snooped DC_FILL... ");
    fflush(stdout);

    // 0x00020060 is currently valid in L1 D$. Stall bus writes and post a store to upper 32b (wt_hit=1).
    sim.dc_stall_writes = true;
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00020060U);
    sim.tick(0);
    top->ppc603e_dcache__02Eidx_en = 0;
    top->ppc603e_dcache__02Ereq    = 1;
    top->we                        = 1;
    top->ppc603e_dcache__02Epaddr  = 0x00020060U;
    top->be                        = 0xF0;
    top->wdata                     = 0xBBBBCCCC00000000ULL;
    top->eval();
    CHECK(top->done == 1, "Mid-SB snoop test store failed to post");
    sim.tick(0);
    top->ppc603e_dcache__02Ereq = 0;
    top->we                     = 0;

    // Peer CPU writes lower 32b in RAM and broadcasts snoop_inv_valid before SB wins bus_ack
    ram_wr64(0x00020060U, 0x0000000099887766ULL, 0x0F);
    top->snoop_inv_valid = 1;
    top->snoop_inv_paddr = 0x00020060U;
    sim.tick(0);
    top->snoop_inv_valid = 0;

    // Unstall writes so local SB entry drains upper 32b to RAM
    sim.dc_stall_writes = false;
    while (!top->sb_empty) sim.tick(0);
    CHECK(ram_rd64(0x00020060U) == 0xBBBBCCCC99887766ULL, "Expected merged peer+SB value in RAM");

    // Subsequent VIPT load to 0x00020060 MUST miss L1 (set was invalidated!) and fetch 0xBBBBCCCC99887766
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00020060U);
    sim.tick(0);
    top->ppc603e_dcache__02Eidx_en = 0;
    top->ppc603e_dcache__02Ereq    = 1;
    top->we                        = 0;
    top->ppc603e_dcache__02Epaddr  = 0x00020060U;
    top->eval();
    CHECK(top->done == 0, "Snooped line must miss L1 D$ after mid-SB snoop invalidation");
    while (!top->done) sim.tick(0);
    CHECK(top->ppc603e_dcache__02Erdata == 0xBBBBCCCC99887766ULL,
          "Load after mid-SB snoop saw stale lower word: 0x%016llx",
          static_cast<unsigned long long>(top->ppc603e_dcache__02Erdata));
    top->ppc603e_dcache__02Ereq = 0;
    sim.tick(0);

    // Multi-beat DC_FILL snoop invalidation
    sim.dc_rd_delay_cfg = 2;
    ram_wr64(0x00080000U, 0x1111111111111111ULL, 0xFF);
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00080000U);
    sim.tick(0);
    top->ppc603e_dcache__02Eidx_en = 0;
    top->ppc603e_dcache__02Ereq    = 1;
    top->ppc603e_dcache__02Epaddr  = 0x00080000U;
    sim.tick(0); // Enters DC_FILL
    sim.tick(0); // Beat 0 in flight
    ram_wr64(0x00080000U, 0x2222222222222222ULL, 0xFF);
    top->snoop_inv_valid = 1;
    top->snoop_inv_paddr = 0x00080000U;
    sim.tick(0);
    top->snoop_inv_valid = 0;
    while (!top->done) sim.tick(0);
    top->ppc603e_dcache__02Ereq = 0;
    sim.tick(0);
    sim.dc_rd_delay_cfg = 1;

    // Verify snooped DC_FILL did NOT validate the line in valid_ram
    top->ppc603e_dcache__02Eidx_en = 1;
    top->ppc603e_dcache__02Eidx_ea = ea_didx(0x00080000U);
    sim.tick(0);
    top->ppc603e_dcache__02Eidx_en = 0;
    top->ppc603e_dcache__02Ereq    = 1;
    top->ppc603e_dcache__02Epaddr  = 0x00080000U;
    top->eval();
    CHECK(top->done == 0, "Snooped DC_FILL illegally marked line valid in D$!");
    while (!top->done) sim.tick(0);
    CHECK(top->ppc603e_dcache__02Erdata == 0x2222222222222222ULL,
          "Refetch after snooped DC_FILL returned stale data");
    top->ppc603e_dcache__02Ereq = 0;
    sim.tick(0);
    puts("OK");

    // 7. SMP lwarx / stwcx. reservation and in-flight bus race cancellation
    printf("  7. SMP lwarx / stwcx. atomic reservation & in-flight snoop race abort... ");
    fflush(stdout);

    ram_wr64(0x00090000U, 0x0000000000000000ULL, 0xFF);

    // 7a. Clean lwarx -> stwcx. succeeds
    top->ppc603e_dcache__02Ereq   = 1;
    top->we                       = 0;
    top->is_lwarx                 = 1;
    top->ppc603e_dcache__02Epaddr = 0x00090000U;
    top->be                       = 0xF0;
    top->eval();
    while (!top->done) sim.tick(0);
    top->ppc603e_dcache__02Ereq = 0;
    top->is_lwarx               = 0;
    sim.tick(0);

    top->ppc603e_dcache__02Ereq   = 1;
    top->we                       = 1;
    top->is_stwcx                 = 1;
    top->ppc603e_dcache__02Epaddr = 0x00090000U;
    top->be                       = 0xF0;
    top->wdata                    = 0x0000000100000000ULL;
    top->eval();
    while (!top->done) sim.tick(0);
    CHECK(top->stwcx_ok == 1, "Clean lwarx -> stwcx. should succeed");
    CHECK((ram_rd64(0x00090000U) >> 32) == 1U, "Clean stwcx. did not write RAM");
    top->ppc603e_dcache__02Ereq = 0;
    top->we                     = 0;
    top->is_stwcx               = 0;
    sim.tick(0);

    // 7b. lwarx -> stwcx. enters DC_WT_BUS while bus is busy; peer snoop arrives before bus_ack
    top->ppc603e_dcache__02Ereq   = 1;
    top->we                       = 0;
    top->is_lwarx                 = 1;
    top->ppc603e_dcache__02Epaddr = 0x00090000U;
    top->eval();
    while (!top->done) sim.tick(0);
    top->ppc603e_dcache__02Ereq = 0;
    top->is_lwarx               = 0;
    sim.tick(0);

    sim.dc_stall_writes = true;
    top->ppc603e_dcache__02Ereq   = 1;
    top->we                       = 1;
    top->is_stwcx                 = 1;
    top->ppc603e_dcache__02Epaddr = 0x00090000U;
    top->be                       = 0xF0;
    top->wdata                    = 0x0000000200000000ULL;
    sim.tick(0); // DC_IDLE -> DC_LOOKUP
    top->ppc603e_dcache__02Ereq = 0;
    sim.tick(0); // DC_LOOKUP -> DC_WT_BUS (bus_req=1, stalled waiting for bus_ack!)
    CHECK(top->ppc603e_dcache__02Ebus_req == 1 && top->done == 0,
          "Expected stwcx. waiting in DC_WT_BUS on bus_req");

    // Peer CPU wins 60x bus first, writes 0x00000099 to 0x00090000, and asserts snoop_inv_valid
    ram_wr64(0x00090000U, 0x0000009900000000ULL, 0xF0);
    top->snoop_inv_valid = 1;
    top->snoop_inv_paddr = 0x00090000U;
    sim.tick(0);
    top->snoop_inv_valid = 0;

    // stwcx. aborts bus_req immediately and completes with stwcx_ok == 0
    CHECK(top->done == 1 && top->stwcx_ok == 0 && top->ppc603e_dcache__02Ebus_req == 0,
          "In-flight stwcx. failed to abort on peer snoop in DC_WT_BUS!");
    top->we       = 0;
    top->is_stwcx = 0;
    sim.dc_stall_writes = false;
    sim.tick(0);
    CHECK((ram_rd64(0x00090000U) >> 32) == 0x99U, "Aborted stwcx. corrupted peer CPU lock value in RAM!");
    puts("OK");

    // 8. Optional MMU suite (runs when ppc603e_mmu.sv is compiled in)
    run_mmu_tests(top, sim, 0);

    printf("[tb_vipt_caches] *** ALL VIPT, STORE BUFFER, SNOOP & MMU TESTS PASSED ***\n");
    delete top;
    return 0;
}
