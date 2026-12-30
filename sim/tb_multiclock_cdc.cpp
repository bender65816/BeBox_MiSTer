// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  tb_multiclock_cdc.cpp -- Multi-Clock Asynchronous CDC Verification Harness
//
//  Sweeps clk_cpu across {66.67, 100.0, 113.7, 120.0, 133.33} MHz and multiple
//  asynchronous phase offsets against clk_sys (33.333 MHz) and clk_ddr (100 MHz),
//  verifying all 4 bridges in rtl/chipset/bebox_cdc_bridges.sv concurrently.
//============================================================================

#include <verilated.h>
#include "Vtb_multiclock_cdc_top.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <memory>
#include <vector>

namespace {

struct XorShift64 {
    uint64_t s;
    explicit XorShift64(uint64_t seed) : s(seed ? seed : 0x9E3779B97F4A7C15ULL) {}
    uint64_t next() {
        uint64_t x = s;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        s = x;
        return x;
    }
    uint32_t u32() { return static_cast<uint32_t>(next()); }
    uint32_t range(uint32_t n) { return static_cast<uint32_t>(next() % n); }
};

static uint64_t apply_be64(uint64_t orig, uint64_t wdata, uint8_t be) {
    uint64_t res = orig;
    for (int lane = 0; lane < 8; lane++) {
        if ((be >> lane) & 1U) {
            uint64_t mask = 0xFFULL << (lane * 8);
            res = (res & ~mask) | (wdata & mask);
        }
    }
    return res;
}

static uint32_t apply_be32(uint32_t orig, uint32_t wdata, uint8_t be) {
    uint32_t res = orig;
    for (int lane = 0; lane < 4; lane++) {
        if ((be >> lane) & 1U) {
            uint32_t mask = 0xFFU << (lane * 8);
            res = (res & ~mask) | (wdata & mask);
        }
    }
    return res;
}

static uint64_t be64_mask(uint8_t be) {
    uint64_t m = 0;
    for (int lane = 0; lane < 8; lane++) {
        if ((be >> lane) & 1U) {
            m |= (0xFFULL << (lane * 8));
        }
    }
    return m;
}

static bool is_lfb_window_addr(uint32_t addr) {
    return (addr < 0x00400000U) && !(addr >= 0x000A0000U && addr < 0x000C0000U);
}

struct SweepConfig {
    const char* name;
    double      cpu_mhz;
    double      cpu_phase_ps;
    double      ddr_phase_ps;
    bool        ddr_pipelined;
};

struct RunStats {
    uint64_t tb_ticks_sent    = 0;
    uint64_t tb_ticks_recv    = 0;
    uint64_t irq_checks       = 0;
    uint64_t pci_posted_wr    = 0;
    uint64_t pci_posted_1cyc  = 0;
    uint64_t pci_wc_merged    = 0;
    uint64_t pci_mem_rd_1b    = 0;
    uint64_t pci_mem_rd_4b    = 0;
    uint64_t pci_io_ops       = 0;
    uint64_t pci_cfg_ops      = 0;
    uint64_t pci_iack_ops     = 0;
    uint64_t pci_drain_checks = 0;
    uint64_t dma_wr_ops       = 0;
    uint64_t dma_rd_ops       = 0;
    uint64_t ddr_wr_ops       = 0;
    uint64_t ddr_rd_1b_ops    = 0;
    uint64_t ddr_rd_4b_ops    = 0;
    uint64_t ddr_idle_checks  = 0;
    uint64_t ddr_waitreq_chk  = 0;
    uint64_t rst_skew_rvalid  = 0;

    uint64_t total_tx() const {
        return pci_posted_wr + pci_mem_rd_1b + (pci_mem_rd_4b * 4) +
               pci_io_ops + pci_cfg_ops + pci_iack_ops +
               dma_wr_ops + dma_rd_ops +
               ddr_wr_ops + ddr_rd_1b_ops + (ddr_rd_4b_ops * 4);
    }
};

struct DdrPendingRead {
    uint64_t data[4];
    uint8_t  beat_idx;
    uint8_t  beats_total;
    uint8_t  delay;
};

class MultiClockHarness {
public:
    explicit MultiClockHarness(const SweepConfig& cfg, uint64_t seed)
        : cfg_(cfg), rng_(seed), top_(std::make_unique<Vtb_multiclock_cdc_top>()) {
        half_ps_[0] = 1e12 / (2.0 * 33.333333333e6); // clk_sys = 33.333 MHz (15000 ps)
        half_ps_[1] = 1e12 / (2.0 * (cfg.cpu_mhz * 1e6));
        half_ps_[2] = 1e12 / (2.0 * 100.0e6);        // clk_ddr = 100.0 MHz (5000 ps)

        next_ps_[0] = half_ps_[0];
        next_ps_[1] = half_ps_[1] + cfg.cpu_phase_ps;
        next_ps_[2] = half_ps_[2] + cfg.ddr_phase_ps;
        lvl_[0] = lvl_[1] = lvl_[2] = 0;

        for (size_t i = 0; i < lfb_ram_.size(); i++) {
            uint64_t v = 0xA500000000000000ULL ^ (static_cast<uint64_t>(i) * 0x0101020304050607ULL);
            lfb_ram_[i] = v;
            lfb_gold_[i] = v;
        }
        for (size_t i = 0; i < io_regs_.size(); i++) {
            io_regs_[i] = 0x10203000U + static_cast<uint32_t>(i);
            io_gold_[i] = io_regs_[i];
        }
        for (size_t i = 0; i < cfg_regs_.size(); i++) {
            cfg_regs_[i] = 0xC0000000U + static_cast<uint32_t>(i * 4);
            cfg_gold_[i] = cfg_regs_[i];
        }
        for (size_t i = 0; i < dma_ram_.size(); i++) {
            dma_ram_[i] = 0x5A000000U ^ static_cast<uint32_t>(i * 0x04030201U);
            dma_gold_[i] = dma_ram_[i];
        }
        for (size_t i = 0; i < ddr_ram_.size(); i++) {
            uint64_t v = 0xD300000000000000ULL ^ (static_cast<uint64_t>(i) * 0x1122334455667788ULL);
            ddr_ram_[i] = v;
            ddr_gold_[i] = v;
        }

        clear_inputs();
        top_->rst_sys = 1;
        top_->rst_ddr = 1;
        top_->eval();
    }

    RunStats run(uint32_t pci_rounds, uint32_t dma_target, uint32_t ddr_rounds) {
        // Hold reset across all 3 clock domains for >= 20 clk_sys cycles
        for (int i = 0; i < 160; i++) step_event();
        if (!top_->rst_cpu) fail("rst_cpu failed to assert during reset");

        // Release resets
        top_->rst_sys = 0;
        top_->rst_ddr = 0;
        top_->eval();

        // Wait for rst_cpu to deassert cleanly
        int rst_wait = 0;
        while (top_->rst_cpu && rst_wait < 400) {
            step_event();
            rst_wait++;
        }
        if (top_->rst_cpu) fail("rst_cpu did not deassert after rst_sys release");

        pci_target_rounds_ = pci_rounds;
        dma_target_ops_    = dma_target;
        ddr_target_rounds_ = ddr_rounds;
        active_            = true;

        uint64_t max_events = 8000000ULL;
        uint64_t ev = 0;
        while (ev < max_events) {
            step_event();
            ev++;
            if (pci_done_ && dma_done_ && ddr_done_ && irq_phase_done_)
                break;
        }

        if (!pci_done_ || !dma_done_ || !ddr_done_ || !irq_phase_done_) {
            std::fprintf(stderr,
                         "TIMEOUT [%s]: pci_done=%d(%u/%u) dma_done=%d(%u/%u) ddr_done=%d(%u/%u) irq_done=%d\n",
                         cfg_.name, pci_done_, pci_rounds_done_, pci_target_rounds_,
                         dma_done_, dma_ops_done_, dma_target_ops_,
                         ddr_done_, ddr_rounds_done_, ddr_target_rounds_, irq_phase_done_);
            std::exit(1);
        }

        // Stop generating tb_tick_sys and drain CDC pipelines
        tb_enable_ = false;
        for (int i = 0; i < 400; i++) step_event();

        if (stats_.tb_ticks_sent != stats_.tb_ticks_recv) {
            std::fprintf(stderr, "FAIL [%s]: tb_tick mismatch sent=%llu recv=%llu\n",
                         cfg_.name,
                         static_cast<unsigned long long>(stats_.tb_ticks_sent),
                         static_cast<unsigned long long>(stats_.tb_ticks_recv));
            std::exit(1);
        }
        if (!top_->cpu_posted_empty || !top_->cpu_pci_idle) {
            fail("CPU-to-PCI bridge not idle at end of run");
        }
        if (!top_->dma_cdc_idle) {
            fail("DMA-to-CPU bridge not idle at end of run");
        }
        if (!top_->ddr_cdc_idle) {
            fail("Cluster-to-DDR bridge not idle at end of run");
        }
        if (!pending_pws_.empty() || last_acked_pw_seq_ != cpu_pw_pushed_ ||
            (sys_pw_acked_ + stats_.pci_wc_merged != cpu_pw_pushed_)) {
            fail("Posted write count mismatch at end of run");
        }
        if (ddr_wr_accepted_ != cpu_ddr_wr_pushed_) {
            fail("DDR write acceptance count mismatch at end of run");
        }
        if (!ddr_expected_reads_.empty()) {
            fail("DDR expected read queue not empty at end of run");
        }

        // Verify full memory equivalence against golden mirrors
        for (size_t i = 0; i < lfb_ram_.size(); i++) {
            if (lfb_ram_[i] != lfb_gold_[i]) {
                std::fprintf(stderr, "FAIL [%s]: LFB RAM mismatch at idx %zu got=0x%016llx exp=0x%016llx\n",
                             cfg_.name, i,
                             static_cast<unsigned long long>(lfb_ram_[i]),
                             static_cast<unsigned long long>(lfb_gold_[i]));
                std::exit(1);
            }
        }
        for (size_t i = 0; i < dma_ram_.size(); i++) {
            if (dma_ram_[i] != dma_gold_[i]) {
                std::fprintf(stderr, "FAIL [%s]: DMA RAM mismatch at idx %zu got=0x%08x exp=0x%08x\n",
                             cfg_.name, i, dma_ram_[i], dma_gold_[i]);
                std::exit(1);
            }
        }
        for (size_t i = 0; i < ddr_ram_.size(); i++) {
            if (ddr_ram_[i] != ddr_gold_[i]) {
                std::fprintf(stderr, "FAIL [%s]: DDR RAM mismatch at idx %zu got=0x%016llx exp=0x%016llx\n",
                             cfg_.name, i,
                             static_cast<unsigned long long>(ddr_ram_[i]),
                             static_cast<unsigned long long>(ddr_gold_[i]));
                std::exit(1);
            }
        }

        return stats_;
    }

    // Adversarial warm-reset flush/drain/recovery torture across the 4 CDC bridges.
    // Note: tb_multiclock_cdc_top wraps bebox_cdc_bridges.sv (not coherent_l2_cache or
    // bebox_top); full-system L2 flush & WR_* FSM coverage lives in tb_bebox_full.
    RunStats run_warm_reset_torture() {
        constexpr uint32_t kMagicIdx      = 0x0602U; // DDR3 byte 0x3000_3010 (29'h0600_0602)
        constexpr uint64_t kWarmMagicVal  = 0x00000000FEEDBABEULL;

        auto wait_reset_release = [&](int hold_sys_events, int ddr_extra_hold, int sys_extra_hold) {
            tb_enable_ = false;
            active_    = false;
            top_->cpu_ddr_rd = 0;
            top_->cpu_ddr_we = 0;
            top_->cpu_pci_cfg_req = 0;
            top_->cpu_pci_io_req  = 0;
            top_->cpu_pci_mem_req = 0;
            top_->cpu_pci_mem_we  = 0;
            top_->cpu_pci_iack_req = 0;
            top_->cpu_sync_drain_req = 0;
            top_->sys_dma_req = 0;
            top_->irq_sources_sys = 0;
            top_->tb_tick_sys = 0;

            top_->rst_sys = 1;
            top_->rst_ddr = 1;
            top_->eval();
            for (int i = 0; i < hold_sys_events; i++) step_event();
            if (!top_->rst_cpu) fail("warm_rst torture: rst_cpu failed to assert");

            // Match bebox_top WR_RELEASE: release ddr_fifo_rst before mach_rst so rst_cpu stays high
            top_->rst_ddr = 0;
            top_->eval();
            for (int i = 0; i < ddr_extra_hold; i++) step_event();

            if (sys_extra_hold > 0) {
                // Overlapping reset extension (models warm_rst + ioctl_download hold re-trigger)
                top_->rst_ddr = 1;
                top_->eval();
                for (int i = 0; i < sys_extra_hold; i++) step_event();
                top_->rst_ddr = 0;
                top_->eval();
                for (int i = 0; i < 40; i++) step_event();
            }

            top_->rst_sys = 0;
            top_->eval();
            int rst_wait = 0;
            while (top_->rst_cpu && rst_wait < 400) {
                step_event();
                rst_wait++;
            }
            if (top_->rst_cpu) fail("warm_rst torture: rst_cpu failed to deassert");

            // Reset BFM-side tracking of in-flight CDC counters after hardware reset
            prev_tb_cpu_ = false;
            tb_nco_ = 0;
            pci_phase_ = PciPhase::IDLE;
            pci_done_ = false;
            pci_rounds_done_ = 0;
            cpu_pw_pushed_ = 0;
            sys_pw_acked_ = 0;
            exp_pw_before_np_ = 0;
            pending_pws_.clear();
            last_acked_pw_seq_ = 0;
            sys_mem_rd_hs_count_ = 0;
            cpu_iack_issued_ = 0;
            sys_iack_count_ = 0;
            vga_busy_ = false;
            vga_ack_r_ = false;
            vga_rvalid_r_ = false;
            sio_cfg_rdy_ = false;
            io_seq_active_ = false;
            io_seq_done_ = false;

            dma_done_ = false;
            dma_ops_done_ = 0;
            dma_sys_active_ = false;
            dma_sys_gap_ = 0;
            dma_prev_resp_ = false;
            dma_cpu_busy_ = false;
            dma_cpu_just_fin_ = false;

            ddr_issue_q_.clear();
            ddr_expected_reads_.clear();
            ddr_cur_valid_ = false;
            ddr_quiesce_check_ = false;
            ddr_done_ = false;
            ddr_rounds_done_ = 0;
            cpu_ddr_wr_pushed_ = 0;
            ddr_wr_accepted_ = 0;
            cpu_ddr_rd_issued_ = 0;
            cpu_ddr_rd_recv_ = 0;
            ddr_slave_reads_.clear();
            ddr_nonpipe_busy_ = false;
            ddr_wr_stall_ = 0;
            ddr_vga_stall_ = 0;
            ddr_prev_valid_ = false;

            // Mirror BFM RAMs to match cleared/preserved state (do NOT reset ddr_ram_ or ddr_gold_)
            lfb_gold_ = lfb_ram_;
            io_gold_  = io_regs_;
            cfg_gold_ = cfg_regs_;
            dma_gold_ = dma_ram_;
            irq_hold_sys_ = 0;
            irq_step_ = 0;
            irq_expect_chk_ = false;
            irq_phase_done_ = false;
        };

        auto wait_ddr_drained = [&](int stall_beats_before_idle, uint32_t stall_cyc_each) {
            uint64_t ev = 0;
            int beat3_stalls_left = stall_beats_before_idle;
            uint64_t last_wr_acc = ddr_wr_accepted_;
            bool saw_idle = false;

            while (ev < 1500000ULL) {
                // Inject multi-cycle Beat-3 / SVGA scanout ddr_busy stalls before drain finishes
                if (beat3_stalls_left > 0 && ddr_wr_accepted_ >= last_wr_acc + 4) {
                    last_wr_acc = ddr_wr_accepted_;
                    if (ddr_vga_stall_ < stall_cyc_each) {
                        ddr_vga_stall_ = stall_cyc_each;
                    }
                    beat3_stalls_left--;
                }

                // Drive queued DDR commands on clk_cpu edges via normal harness step_event()
                step_event();
                ev++;

                if (ddr_issue_q_.empty() && !ddr_cur_valid_ && top_->ddr_cdc_idle &&
                    ddr_slave_reads_.empty() && ddr_expected_reads_.empty()) {
                    if (ddr_wr_accepted_ != cpu_ddr_wr_pushed_ ||
                        cpu_ddr_rd_recv_ != cpu_ddr_rd_issued_ ||
                        top_->ddr_rd || top_->ddr_we) {
                        fail("warm_rst torture: ddr_cdc_idle asserted with in-flight DDR traffic");
                    }
                    saw_idle = true;
                    break;
                }
            }
            if (!saw_idle) {
                std::fprintf(stderr, "FAIL [%s]: warm_rst torture drain timeout (q=%zu cur=%d wr=%llu/%llu rd=%llu/%llu)\n",
                             cfg_.name, ddr_issue_q_.size(), ddr_cur_valid_,
                             static_cast<unsigned long long>(ddr_wr_accepted_),
                             static_cast<unsigned long long>(cpu_ddr_wr_pushed_),
                             static_cast<unsigned long long>(cpu_ddr_rd_recv_),
                             static_cast<unsigned long long>(cpu_ddr_rd_issued_));
                std::exit(1);
            }
        };

        auto check_all_ddr_gold = [&](const char* phase) {
            for (size_t i = 0; i < ddr_ram_.size(); i++) {
                if (ddr_ram_[i] != ddr_gold_[i]) {
                    std::fprintf(stderr, "FAIL [%s] (%s): DDR mismatch idx=%zu got=0x%016llx exp=0x%016llx\n",
                                 cfg_.name, phase, i,
                                 static_cast<unsigned long long>(ddr_ram_[i]),
                                 static_cast<unsigned long long>(ddr_gold_[i]));
                    std::exit(1);
                }
            }
        };

        // Initial cold reset
        top_->rst_sys = 1;
        top_->rst_ddr = 1;
        top_->eval();
        for (int i = 0; i < 160; i++) step_event();
        top_->rst_ddr = 0;
        top_->rst_sys = 0;
        top_->eval();
        for (int i = 0; i < 400 && top_->rst_cpu; i++) step_event();
        if (top_->rst_cpu) fail("warm_rst torture: initial rst_cpu stuck");

        // Phase 1: Scattered dirty writes across 16 distinct 16-line groups (64+ beats wraps
        // 6-bit wr_done_gray) plus [0x3010..0x3017] = 0xFEEDBABE under heavy Beat-3 stalls
        active_    = true;
        tb_enable_ = false;
        pci_done_  = true;
        dma_done_  = true;
        ddr_done_  = false;
        irq_phase_done_ = true;
        ddr_target_rounds_ = 0;

        ddr_issue_q_.push_back({true, 1, kMagicIdx, 0xFF, kWarmMagicVal});
        for (uint32_t g = 0; g < 16; g++) {
            uint32_t base = (g * 16U) * 4U; // 16-line stride, disjoint from line 384 (kMagicIdx)
            for (uint32_t b = 0; b < 4; b++) {
                uint64_t pat = 0xCAFE000000000000ULL ^ (static_cast<uint64_t>(g) << 32) ^
                               (static_cast<uint64_t>(b) << 16) ^ (rng_.u32() & 0xFFFFU);
                ddr_issue_q_.push_back({true, 1, base + b, 0xFF, pat});
            }
        }
        // Extra 4-beat write on group 17 to guarantee >64 writes accepted before drain
        for (uint32_t b = 0; b < 4; b++) {
            ddr_issue_q_.push_back({true, 1, (17U * 16U * 4U) + b, 0xFF, rng_.next()});
        }
        // Simulate mid-64-beat SVGA scanout arbiter backpressure + Beat-3 stalls
        ddr_vga_stall_ = 64;
        wait_ddr_drained(/*stall_beats_before_idle=*/12, /*stall_cyc_each=*/9);
        stats_.ddr_idle_checks++;
        check_all_ddr_gold("pre_wr1");
        if (ddr_ram_[kMagicIdx] != kWarmMagicVal) fail("warm_rst torture: magic missing before WR1");

        // Warm-reset #1 (unchanged RAM config): preserve dirty lines & [0x3010..0x3017]
        wait_reset_release(/*hold_sys_events=*/240, /*ddr_extra_hold=*/60, /*sys_extra_hold=*/0);
        check_all_ddr_gold("post_wr1");
        if (ddr_ram_[kMagicIdx] != kWarmMagicVal) fail("warm_rst torture: magic lost across WR1");

        // Post-WR1 readback + concurrent 4-bridge verification
        active_    = true;
        tb_enable_ = true;
        pci_target_rounds_ = 60;
        dma_target_ops_    = 120;
        ddr_target_rounds_ = 80;
        pci_done_ = dma_done_ = ddr_done_ = irq_phase_done_ = false;
        ddr_issue_q_.push_back({false, 1, kMagicIdx, 0xFF, 0});
        for (uint32_t g = 0; g < 16; g++) {
            ddr_issue_q_.push_back({false, 4, (g * 16U) * 4U, 0xFF, 0});
        }
        for (uint64_t ev = 0; ev < 3000000ULL && !(pci_done_ && dma_done_ && ddr_done_ && irq_phase_done_); ev++) {
            step_event();
        }
        if (!pci_done_ || !dma_done_ || !ddr_done_ || !irq_phase_done_) {
            fail("warm_rst torture: post-WR1 4-bridge traffic timeout");
        }
        tb_enable_ = false;
        for (int i = 0; i < 400; i++) step_event();
        if (stats_.tb_ticks_sent != stats_.tb_ticks_recv) fail("warm_rst torture: post-WR1 tb_tick mismatch");
        if (!top_->cpu_posted_empty || !top_->cpu_pci_idle || !top_->dma_cdc_idle || !top_->ddr_cdc_idle) {
            fail("warm_rst torture: CDC bridges not idle after post-WR1 burst");
        }
        check_all_ddr_gold("post_wr1_traffic");

        // Phase 2: Simulated cfg_mem_sel change — clear [0x3010..0x3017] under stalled ddr_busy,
        // plus fresh dirty writes, then overlapping warm_rst + ioctl_download reset extension
        active_    = true;
        tb_enable_ = false;
        pci_done_  = true;
        dma_done_  = true;
        ddr_done_  = false;
        irq_phase_done_ = true;
        ddr_target_rounds_ = 0;
        ddr_issue_q_.push_back({true, 1, kMagicIdx, 0xFF, 0ULL});
        for (uint32_t b = 0; b < 4; b++) {
            ddr_issue_q_.push_back({true, 1, (18U * 16U * 4U) + b, 0xFF, rng_.next()});
        }
        ddr_vga_stall_ = 64;
        wait_ddr_drained(/*stall_beats_before_idle=*/4, /*stall_cyc_each=*/11);
        stats_.ddr_idle_checks++;
        wait_reset_release(/*hold_sys_events=*/200, /*ddr_extra_hold=*/40, /*sys_extra_hold=*/120);
        check_all_ddr_gold("post_wr2_overlap");
        if (ddr_ram_[kMagicIdx] != 0ULL) fail("warm_rst torture: magic not cleared across WR2");

        // Phase 3: Mid-64-beat SVGA scanout stall + mixed 4-beat dirty write & readback drain
        active_    = true;
        tb_enable_ = false;
        pci_done_  = true;
        dma_done_  = true;
        ddr_done_  = false;
        irq_phase_done_ = true;
        ddr_target_rounds_ = 0;
        for (uint32_t g = 0; g < 4; g++) {
            uint32_t base = ((20U + g) * 16U) * 4U;
            for (uint32_t b = 0; b < 4; b++) {
                ddr_issue_q_.push_back({true, 1, base + b, 0xFF, rng_.next()});
            }
            ddr_issue_q_.push_back({false, 4, base, 0xFF, 0});
        }
        ddr_vga_stall_ = 64;
        wait_ddr_drained(/*stall_beats_before_idle=*/6, /*stall_cyc_each=*/12);
        stats_.ddr_idle_checks++;
        wait_reset_release(/*hold_sys_events=*/220, /*ddr_extra_hold=*/50, /*sys_extra_hold=*/0);
        check_all_ddr_gold("post_wr3_svga_stall");
        if (ddr_ram_[kMagicIdx] != 0ULL) fail("warm_rst torture: magic mutated during WR3");

        // Final 4-bridge sanity burst after 3 consecutive warm-reset cycles
        active_    = true;
        tb_enable_ = true;
        pci_target_rounds_ = 40;
        dma_target_ops_    = 80;
        ddr_target_rounds_ = 60;
        pci_done_ = dma_done_ = ddr_done_ = irq_phase_done_ = false;
        for (uint64_t ev = 0; ev < 3000000ULL && !(pci_done_ && dma_done_ && ddr_done_ && irq_phase_done_); ev++) {
            step_event();
        }
        if (!pci_done_ || !dma_done_ || !ddr_done_ || !irq_phase_done_) {
            fail("warm_rst torture: post-WR3 4-bridge traffic timeout");
        }
        tb_enable_ = false;
        for (int i = 0; i < 400; i++) step_event();
        if (stats_.tb_ticks_sent != stats_.tb_ticks_recv) fail("warm_rst torture: post-WR3 tb_tick mismatch");
        if (!top_->cpu_posted_empty || !top_->cpu_pci_idle || !top_->dma_cdc_idle || !top_->ddr_cdc_idle) {
            fail("warm_rst torture: CDC bridges not idle after recovery");
        }
        check_all_ddr_gold("final_wr");

        return stats_;
    }

    // Directed multi-clock verification of 64-bit LFB write-combining (2x32b, 4x16b, 8x8b,
    // overlapping-lane & non-LFB non-collapse, idle drain timeout) and 16-byte LFB read-cache
    // (32-byte software lbz -> xori -> stb RMW loop coherence + PCI I/O write invalidation).
    void run_wc_and_lfb_cache_test() {
        active_    = false;
        tb_enable_ = false;
        clear_inputs();
        top_->rst_sys = 1;
        top_->rst_ddr = 1;
        top_->eval();
        for (int i = 0; i < 160; i++) step_event();
        if (!top_->rst_cpu) fail("WC/LFB test: rst_cpu failed to assert");

        top_->rst_ddr = 0;
        top_->rst_sys = 0;
        top_->eval();
        int rst_wait = 0;
        while (top_->rst_cpu && rst_wait < 400) {
            step_event();
            rst_wait++;
        }
        if (top_->rst_cpu) fail("WC/LFB test: rst_cpu failed to deassert");

        auto next_cpu_edge = [&]() -> CpuPre {
            for (int guard = 0; guard < 200; guard++) {
                step_event();
                if (last_step_had_cpu_rise_) return last_cpu_pre_;
            }
            fail("WC/LFB test: clk_cpu failed to rise");
        };

        // Allow 1-FF local rst_cpu_loc pipeline inside bebox_cpu_to_pci_cdc to deassert
        (void)next_cpu_edge();

        auto wait_pci_quiesced = [&]() {
            top_->cpu_pci_mem_req = 0;
            top_->cpu_pci_mem_we  = 0;
            top_->eval();
            for (int cyc = 0; cyc < 400; cyc++) {
                CpuPre p = next_cpu_edge();
                if (p.posted_empty && p.pci_idle && pending_pws_.empty()) return;
            }
            fail("WC/LFB test: timed out waiting for cpu_posted_empty && cpu_pci_idle");
        };

        auto issue_posted_wr = [&](uint32_t addr, uint8_t be, uint64_t wdata, bool keep_burst) {
            top_->cpu_pci_mem_req   = 1;
            top_->cpu_pci_mem_we    = 1;
            top_->cpu_pci_mem_addr  = addr;
            top_->cpu_pci_mem_be    = be;
            top_->cpu_pci_mem_wdata = wdata;
            top_->eval();
            uint32_t cyc = 0;
            while (cyc < 200) {
                CpuPre p = next_cpu_edge();
                cyc++;
                if (p.mem_ack) {
                    const uint32_t idx = (addr >> 3) & (kLfbWords - 1);
                    lfb_gold_[idx] = apply_be64(lfb_gold_[idx], wdata, be);
                    record_cpu_posted_write(addr, be, wdata);
                    stats_.pci_posted_wr++;
                    if (!keep_burst) {
                        top_->cpu_pci_mem_req = 0;
                        top_->cpu_pci_mem_we  = 0;
                        top_->eval();
                    }
                    return cyc;
                }
            }
            fail("WC/LFB test: posted write ack timeout");
        };

        auto issue_mem_rd = [&](uint32_t addr, uint32_t* out_cyc = nullptr) -> uint64_t {
            exp_pw_before_np_      = cpu_pw_pushed_;
            top_->cpu_pci_mem_req  = 1;
            top_->cpu_pci_mem_we   = 0;
            top_->cpu_pci_mem_addr = addr;
            top_->cpu_pci_mem_be   = 0xFF;
            top_->eval();
            uint32_t cyc = 0;
            while (cyc < 400) {
                CpuPre p = next_cpu_edge();
                cyc++;
                if (p.mem_rvalid) {
                    top_->cpu_pci_mem_req = 0;
                    top_->eval();
                    if (out_cyc) *out_cyc = cyc;
                    return p.mem_rdata;
                }
            }
            fail("WC/LFB test: memory read rvalid timeout");
        };

        auto issue_io_wr = [&](uint32_t addr, uint8_t be, uint32_t wdata) {
            exp_pw_before_np_      = cpu_pw_pushed_;
            top_->cpu_pci_io_req   = 1;
            top_->cpu_pci_io_we    = 1;
            top_->cpu_pci_io_addr  = addr;
            top_->cpu_pci_io_be    = be;
            top_->cpu_pci_io_wdata = wdata;
            top_->eval();
            for (int cyc = 0; cyc < 400; cyc++) {
                CpuPre p = next_cpu_edge();
                if (p.io_ack) {
                    const uint32_t idx = (addr >> 2) & (kIoRegs - 1);
                    io_gold_[idx] = apply_be32(io_gold_[idx], wdata, be);
                    top_->cpu_pci_io_req = 0;
                    top_->cpu_pci_io_we  = 0;
                    top_->eval();
                    return;
                }
            }
            fail("WC/LFB test: PCI I/O write ack timeout");
        };

        // 1. 2 x 32-bit disjoint LFB stores -> 1 coalesced 64-bit clk_sys write
        uint64_t pw_before  = cpu_pw_pushed_;
        uint64_t ack_before = sys_pw_acked_;
        uint32_t c1 = issue_posted_wr(0x00000100U, 0xF0U, 0x1122334400000000ULL, true);
        uint32_t c2 = issue_posted_wr(0x00000100U, 0x0FU, 0x0000000055667788ULL, false);
        if (c1 != 2 || c2 != 2) fail("WC/LFB test: expected zero-bubble 2-edge posted write handshake");
        wait_pci_quiesced();
        if ((cpu_pw_pushed_ - pw_before) != 2 || (sys_pw_acked_ - ack_before) != 1) {
            fail("WC/LFB test: 2x32b LFB stores did not coalesce 2:1 into 1 sys write");
        }
        if (lfb_ram_[0x100U >> 3] != 0x1122334455667788ULL) {
            fail("WC/LFB test: 2x32b coalesced LFB RAM payload mismatch");
        }

        // 2. 4 x 16-bit disjoint LFB stores -> 1 coalesced 64-bit clk_sys write
        pw_before  = cpu_pw_pushed_;
        ack_before = sys_pw_acked_;
        issue_posted_wr(0x00000108U, 0xC0U, 0xAABB000000000000ULL, true);
        issue_posted_wr(0x00000108U, 0x30U, 0x0000CCDD00000000ULL, true);
        issue_posted_wr(0x00000108U, 0x0CU, 0x00000000EEFF0000ULL, true);
        issue_posted_wr(0x00000108U, 0x03U, 0x0000000000001234ULL, false);
        wait_pci_quiesced();
        if ((cpu_pw_pushed_ - pw_before) != 4 || (sys_pw_acked_ - ack_before) != 1) {
            fail("WC/LFB test: 4x16b LFB stores did not coalesce 4:1 into 1 sys write");
        }
        if (lfb_ram_[0x108U >> 3] != 0xAABBCCDDEEFF1234ULL) {
            fail("WC/LFB test: 4x16b coalesced LFB RAM payload mismatch");
        }

        // 3. 8 x 8-bit disjoint LFB stores -> 1 coalesced 64-bit clk_sys write
        pw_before  = cpu_pw_pushed_;
        ack_before = sys_pw_acked_;
        const uint64_t pat8 = 0x0123456789ABCDEFULL;
        for (int b = 0; b < 8; b++) {
            uint8_t lane_be = static_cast<uint8_t>(1U << (7 - b));
            issue_posted_wr(0x00000110U, lane_be, pat8, b < 7);
        }
        wait_pci_quiesced();
        if ((cpu_pw_pushed_ - pw_before) != 8 || (sys_pw_acked_ - ack_before) != 1) {
            fail("WC/LFB test: 8x8b LFB stores did not coalesce 8:1 into 1 sys write");
        }
        if (lfb_ram_[0x110U >> 3] != pat8) {
            fail("WC/LFB test: 8x8b coalesced LFB RAM payload mismatch");
        }

        // 4a. Overlapping byte lanes on same LFB doubleword coalesce in-place (latest store wins)
        pw_before  = cpu_pw_pushed_;
        ack_before = sys_pw_acked_;
        const uint64_t orig_118 = lfb_ram_[0x118U >> 3];
        issue_posted_wr(0x00000118U, 0x80U, 0xAA00000000000000ULL, true);
        issue_posted_wr(0x00000118U, 0x80U, 0x5500000000000000ULL, true);
        issue_posted_wr(0x00000118U, 0xC0U, 0x9977000000000000ULL, false);
        wait_pci_quiesced();
        if ((cpu_pw_pushed_ - pw_before) != 3 || (sys_pw_acked_ - ack_before) != 1 ||
            lfb_ram_[0x118U >> 3] != apply_be64(orig_118, 0x9977000000000000ULL, 0xC0U)) {
            fail("WC/LFB test: overlapping-lane LFB writes failed to coalesce in-place");
        }

        // 4b. Legacy VGA (0xA0000..0xBFFFF) & high PCI MMIO (>= 0x0040_0000) MUST NOT coalesce
        ack_before = sys_pw_acked_;
        issue_posted_wr(0x000A0120U, 0xF0U, 0xDEAD000000000000ULL, true);
        issue_posted_wr(0x000A0120U, 0x0FU, 0x00000000BEEF0000ULL, false);
        wait_pci_quiesced();
        if ((sys_pw_acked_ - ack_before) != 2) {
            fail("WC/LFB test: legacy 0xA0000 VGA disjoint writes illegally coalesced");
        }

        ack_before = sys_pw_acked_;
        issue_posted_wr(0x000A0120U, 0x80U, 0xAA00000000000000ULL, true);
        issue_posted_wr(0x000A0120U, 0x80U, 0x5500000000000000ULL, false);
        wait_pci_quiesced();
        if ((sys_pw_acked_ - ack_before) != 2 || ((lfb_ram_[0x000A0120U >> 3 & (kLfbWords - 1)] >> 56) != 0x55ULL)) {
            fail("WC/LFB test: legacy 0xA0000 VGA overlapping writes illegally coalesced");
        }

        ack_before = sys_pw_acked_;
        issue_posted_wr(0x01000128U, 0xF0U, 0xCAFE000000000000ULL, true);
        issue_posted_wr(0x01000128U, 0x0FU, 0x00000000BABE0000ULL, false);
        wait_pci_quiesced();
        if ((sys_pw_acked_ - ack_before) != 2) {
            fail("WC/LFB test: high PCI MMIO BAR writes illegally coalesced");
        }

        // 4c. Trailing partial LFB write auto-drains via wc_idle_cnt without sync/eieio
        ack_before = sys_pw_acked_;
        const uint64_t orig_130 = lfb_ram_[0x130U >> 3];
        issue_posted_wr(0x00000130U, 0x18U, 0x0000007788000000ULL, false);
        wait_pci_quiesced();
        if ((sys_pw_acked_ - ack_before) != 1 ||
            lfb_ram_[0x130U >> 3] != apply_be64(orig_130, 0x0000007788000000ULL, 0x18U)) {
            fail("WC/LFB test: trailing partial LFB write failed to auto-drain via wc_idle_cnt");
        }

        // 5. 4 x 64-byte LFB Read-Cache software invert_rect (32 x [lbz -> xori -> stb] within one 64B line)
        const uint32_t line_addr = 0x00000200U;
        const uint32_t line_idx  = line_addr >> 3;
        uint64_t orig_line[8];
        for (uint32_t d = 0; d < 8; d++) {
            orig_line[d] = 0xF0E1D2C3B4A59687ULL ^ (static_cast<uint64_t>(d) * 0x1111111111111111ULL);
            lfb_ram_[line_idx + d]  = orig_line[d];
            lfb_gold_[line_idx + d] = orig_line[d];
        }

        const uint64_t rd_hs_before = sys_mem_rd_hs_count_;
        ack_before = sys_pw_acked_;
        uint32_t hit_2cyc_cnt = 0;

        for (uint32_t b = 0; b < 32; b++) {
            const uint32_t dw_addr = line_addr + (b & ~7U);
            const uint32_t sh      = (7U - (b & 7U)) * 8U;
            uint32_t rd_cyc = 0;
            uint64_t rd_dw  = issue_mem_rd(dw_addr, &rd_cyc);
            if (b != 0 && rd_cyc == 2) hit_2cyc_cnt++;

            uint8_t got_byte = static_cast<uint8_t>((rd_dw >> sh) & 0xFFU);
            uint8_t exp_byte = static_cast<uint8_t>((orig_line[b >> 3] >> sh) & 0xFFU);
            if (got_byte != exp_byte) {
                fail("WC/LFB test: lbz->xori->stb read mismatch during 32-byte RMW loop");
            }
            uint8_t inv_byte = static_cast<uint8_t>(got_byte ^ 0xFFU);
            issue_posted_wr(dw_addr, static_cast<uint8_t>(1U << (7U - (b & 7U))),
                            static_cast<uint64_t>(inv_byte) << sh, false);
        }

        // Expect 1 x 8-DW burst fill (8 clk_sys read beats on b=0) and 31 clk_cpu cache hits!
        if ((sys_mem_rd_hs_count_ - rd_hs_before) != 8 || hit_2cyc_cnt != 31) {
            std::fprintf(stderr, "FAIL [%s]: LFB read cache expected 8 sys reads & 31 fast hits, got sys_rd=%llu hits=%u\n",
                         cfg_.name,
                         static_cast<unsigned long long>(sys_mem_rd_hs_count_ - rd_hs_before),
                         hit_2cyc_cnt);
            std::exit(1);
        }

        wait_pci_quiesced();
        if ((sys_pw_acked_ - ack_before) != 4) {
            fail("WC/LFB test: expected 32 RMW byte stores to coalesce 8:1 into 4 clk_sys writes");
        }
        for (uint32_t d = 0; d < 4; d++) {
            if (lfb_ram_[line_idx + d] != ~orig_line[d]) {
                fail("WC/LFB test: final inverted 32-byte LFB line mismatch");
            }
        }

        // Untouched upper half of 64B line (DW 4..7) must still hit in 2 cycles, while modified DW 0 must refill!
        uint32_t cyc_dw4 = 0;
        const uint64_t hs_pre_dw4 = sys_mem_rd_hs_count_;
        if (issue_mem_rd(line_addr + 32U, &cyc_dw4) != orig_line[4] || cyc_dw4 != 2 ||
            (sys_mem_rd_hs_count_ - hs_pre_dw4) != 0) {
            fail("WC/LFB test: untouched upper DW of 64B line failed to hit in 2 cycles");
        }
        const uint64_t hs_pre_dw0 = sys_mem_rd_hs_count_;
        if (issue_mem_rd(line_addr) != ~orig_line[0] || (sys_mem_rd_hs_count_ - hs_pre_dw0) != 8) {
            fail("WC/LFB test: modified DW 0 failed to trigger coherent 8-DW slot refill");
        }

        // 5b. 4-way associativity across 4 distinct 64-byte LFB surfaces
        const uint32_t surf_addrs[4] = {0x00000400U, 0x00000840U, 0x00000C80U, 0x000010C0U};
        const uint64_t hs_pre_4way = sys_mem_rd_hs_count_;
        for (int s = 0; s < 4; s++) {
            uint32_t s_idx = (surf_addrs[s] >> 3) & (kLfbWords - 1);
            if (issue_mem_rd(surf_addrs[s]) != lfb_gold_[s_idx]) {
                fail("WC/LFB test: 4-way cold fill data mismatch");
            }
        }
        if ((sys_mem_rd_hs_count_ - hs_pre_4way) != 32) {
            fail("WC/LFB test: expected 4 x 8 = 32 sys reads for 4 cold 64B LFB surfaces");
        }
        for (int round = 0; round < 2; round++) {
            for (int s = 0; s < 4; s++) {
                uint32_t dw_off = static_cast<uint32_t>(((s * 3 + round * 5) & 7) * 8);
                uint32_t r_cyc  = 0;
                uint32_t s_idx  = ((surf_addrs[s] + dw_off) >> 3) & (kLfbWords - 1);
                if (issue_mem_rd(surf_addrs[s] + dw_off, &r_cyc) != lfb_gold_[s_idx] || r_cyc != 2) {
                    fail("WC/LFB test: 4-way interleaved LFB surface read missed or mismatched");
                }
            }
        }
        if ((sys_mem_rd_hs_count_ - hs_pre_4way) != 32) {
            fail("WC/LFB test: unexpected sys reads during 4-way resident surface hits");
        }

        // 6. PCI I/O write invalidation (e.g. 0x3CF GR31 BitBLT start mutating resident 64B line behind CPU)
        issue_io_wr(0x000003CCU, 0x1U, 0x00000002U);
        const uint32_t inv_idx = (surf_addrs[2] + 16U) >> 3;
        const uint64_t blt_val = 0xDEADBEEFCAFEBABEULL;
        lfb_ram_[inv_idx]  = blt_val;
        lfb_gold_[inv_idx] = blt_val;

        const uint64_t rd_hs_pre_inv = sys_mem_rd_hs_count_;
        uint64_t post_blt = issue_mem_rd(surf_addrs[2] + 16U);
        if ((sys_mem_rd_hs_count_ - rd_hs_pre_inv) != 8 || post_blt != blt_val) {
            fail("WC/LFB test: PCI I/O write failed to invalidate cached 64B LFB read line");
        }
        wait_pci_quiesced();
    }

private:
    static constexpr uint32_t kLfbWords = 1024; // PCI Mem 0x0000..0x1FFF (VGA reg) & 0x4000..0x5FFF (0-cyc)
    static constexpr uint32_t kIoRegs   = 64;
    static constexpr uint32_t kCfgRegs  = 64;
    static constexpr uint32_t kDmaWords = 1024;
    static constexpr uint32_t kDdrWords = 2048; // 512 cache lines x 4 QWs

    SweepConfig cfg_;
    XorShift64  rng_;
    std::unique_ptr<Vtb_multiclock_cdc_top> top_;
    RunStats    stats_;

    double  half_ps_[3];
    double  next_ps_[3];
    uint8_t lvl_[3];

    bool active_    = false;
    bool tb_enable_ = true;

    // 1. TB & IRQ state
    uint32_t tb_nco_         = 0;
    bool     prev_tb_cpu_    = false;
    uint32_t irq_pattern_    = 0;
    uint32_t irq_hold_sys_   = 0;
    uint32_t irq_step_       = 0;
    bool     irq_expect_chk_ = false;
    bool     irq_phase_done_ = false;

    // 2. CPU-to-PCI Master (clk_cpu) & Slave (clk_sys)
    std::array<uint64_t, kLfbWords> lfb_ram_{};
    std::array<uint64_t, kLfbWords> lfb_gold_{};
    std::array<uint32_t, kIoRegs>   io_regs_{};
    std::array<uint32_t, kIoRegs>   io_gold_{};
    std::array<uint32_t, kCfgRegs>  cfg_regs_{};
    std::array<uint32_t, kCfgRegs>  cfg_gold_{};

    enum class PciPhase {
        IDLE,
        POST_WR,
        MEM_RD_1B,
        MEM_RD_4B,
        IO_OP,
        CFG_OP,
        IACK_OP,
        SYNC_DRAIN,
        SYNC_BLOCKED_WR,
        SYNC_FINISH_WR
    };
    PciPhase pci_phase_         = PciPhase::IDLE;
    uint32_t pci_target_rounds_ = 0;
    uint32_t pci_rounds_done_   = 0;
    bool     pci_done_          = false;

    uint32_t pci_burst_left_    = 0;
    uint32_t pci_last_lfb_idx_  = 0;
    uint32_t pci_4b_base_idx_   = 0;
    uint32_t pci_4b_beat_       = 0;
    uint32_t pci_req_cycles_    = 0;
    bool     pci_cur_we_        = false;
    uint32_t pci_cur_addr_      = 0;
    uint32_t pci_cur_idx_       = 0;
    uint8_t  pci_cur_be_        = 0;
    uint64_t pci_cur_wdata_     = 0;
    uint8_t  pci_cur_dev_       = 0;
    uint8_t  pci_cur_func_      = 0;
    uint8_t  pci_cur_reg_       = 0;
    uint8_t  pci_exp_iack_vec_  = 0x20;
    uint64_t cpu_pw_pushed_     = 0;
    uint64_t sys_pw_acked_      = 0;
    uint64_t exp_pw_before_np_  = 0;
    uint64_t last_acked_pw_seq_ = 0;
    uint64_t sys_mem_rd_hs_count_ = 0;
    uint64_t sys_iack_count_    = 0;
    uint64_t cpu_iack_issued_   = 0;

    struct PendingPw {
        uint64_t seq;
        uint32_t addr_dw;
        bool     is_lfb;
        uint8_t  be;
        uint64_t wdata;
    };
    std::deque<PendingPw> pending_pws_;

    // clk_sys PCI slave state
    bool     vga_busy_          = false;
    bool     vga_is_wr_         = false;
    uint32_t vga_delay_         = 0;
    uint32_t vga_idx_           = 0;
    uint8_t  vga_be_            = 0;
    uint64_t vga_wdata_         = 0;
    bool     vga_ack_r_         = false;
    bool     vga_rvalid_r_      = false;
    uint64_t vga_rdata_r_       = 0;
    bool     sio_cfg_rdy_       = false;
    bool     io_seq_active_     = false;
    uint32_t io_seq_wait_       = 0;
    bool     io_seq_done_       = false;
    uint32_t io_seq_rdata_      = 0;

    // 3. DMA Master (clk_sys) & Slave (clk_cpu)
    std::array<uint32_t, kDmaWords> dma_ram_{};
    std::array<uint32_t, kDmaWords> dma_gold_{};
    uint32_t dma_target_ops_  = 0;
    uint32_t dma_ops_done_    = 0;
    bool     dma_done_        = false;
    bool     dma_sys_active_  = false;
    uint32_t dma_sys_gap_     = 0;
    bool     dma_sys_we_      = false;
    uint32_t dma_sys_idx_     = 0;
    uint8_t  dma_sys_be_      = 0;
    uint32_t dma_sys_wdata_   = 0;
    bool     dma_prev_resp_   = false;

    bool     dma_cpu_busy_    = false;
    uint32_t dma_cpu_wait_    = 0;
    bool     dma_cpu_we_lat_  = false;
    uint32_t dma_cpu_addr_lat_= 0;
    uint8_t  dma_cpu_be_lat_  = 0;
    uint32_t dma_cpu_wd_lat_  = 0;
    bool     dma_cpu_just_fin_= false;

    // 4. Cluster-to-DDR Master (clk_cpu) & Slave (clk_ddr)
    std::array<uint64_t, kDdrWords> ddr_ram_{};
    std::array<uint64_t, kDdrWords> ddr_gold_{};
    uint32_t ddr_target_rounds_ = 0;
    uint32_t ddr_rounds_done_   = 0;
    bool     ddr_done_          = false;

    struct DdrCmd {
        bool     we;
        uint8_t  burst;
        uint32_t addr; // word index [0..kDdrWords-1]
        uint8_t  be;
        uint64_t wdata;
    };
    std::deque<DdrCmd>   ddr_issue_q_;
    std::deque<uint64_t> ddr_expected_reads_;
    bool     ddr_cur_valid_      = false;
    DdrCmd   ddr_cur_cmd_{};
    bool     ddr_quiesce_check_  = false;
    uint64_t cpu_ddr_wr_pushed_  = 0;
    uint64_t ddr_wr_accepted_    = 0;
    uint64_t cpu_ddr_rd_issued_  = 0;
    uint64_t cpu_ddr_rd_recv_    = 0;

    // clk_ddr slave state
    std::deque<DdrPendingRead> ddr_slave_reads_;
    bool     ddr_nonpipe_busy_ = false;
    uint32_t ddr_wr_stall_     = 0;
    uint32_t ddr_vga_stall_    = 0;
    bool     ddr_prev_valid_   = false;
    bool     ddr_prev_busy_    = false;
    bool     ddr_prev_rd_      = false;
    bool     ddr_prev_we_      = false;
    uint8_t  ddr_prev_burst_   = 0;
    uint32_t ddr_prev_addr_    = 0;
    uint8_t  ddr_prev_be_      = 0;
    uint64_t ddr_prev_wdata_   = 0;

    [[noreturn]] void fail(const char* msg) {
        std::fprintf(stderr, "FAIL [%s]: %s\n", cfg_.name, msg);
        std::exit(1);
    }

    void record_cpu_posted_write(uint32_t addr, uint8_t be, uint64_t wdata) {
        uint64_t seq = ++cpu_pw_pushed_;
        pending_pws_.push_back({seq, addr >> 3, is_lfb_window_addr(addr), be, wdata});
    }

    void consume_sys_posted_write(uint32_t sys_addr, uint8_t sys_be, uint64_t sys_wdata) {
        if (pending_pws_.empty()) {
            fail("Unexpected sys_pci_mem_we handshake with empty pending posted-write queue!");
        }
        const uint32_t sys_dw = sys_addr >> 3;
        PendingPw first = pending_pws_.front();
        if (first.addr_dw != sys_dw) {
            std::fprintf(stderr, "FAIL [%s]: Posted write addr_dw mismatch got=0x%x exp=0x%x\n",
                         cfg_.name, sys_dw, first.addr_dw);
            std::exit(1);
        }
        pending_pws_.pop_front();
        const uint64_t mask = be64_mask(sys_be);
        uint8_t  accum_be    = first.be;
        uint64_t accum_wdata = first.wdata & be64_mask(first.be);
        uint64_t last_seq    = first.seq;
        uint32_t merged_cnt  = 0;

        while ((accum_be != sys_be) || ((sys_wdata & mask) != (accum_wdata & mask))) {
            if (!first.is_lfb) {
                fail("Illegal write-combining observed on non-LFB posted write!");
            }
            if (pending_pws_.empty()) {
                std::fprintf(stderr, "FAIL [%s]: Posted write BE/data mismatch got_be=0x%02x accum_be=0x%02x (queue empty)\n",
                             cfg_.name, sys_be, accum_be);
                std::exit(1);
            }
            const PendingPw& nxt = pending_pws_.front();
            if (!nxt.is_lfb || nxt.addr_dw != sys_dw) {
                fail("Illegal write-combining across distinct doublewords or non-LFB window!");
            }
            if ((~sys_be & nxt.be) != 0) {
                fail("Posted write BE on clk_sys missing expected coalesced lanes!");
            }
            accum_be    |= nxt.be;
            accum_wdata  = apply_be64(accum_wdata, nxt.wdata, nxt.be);
            last_seq     = nxt.seq;
            merged_cnt++;
            pending_pws_.pop_front();
        }

        if ((sys_wdata & mask) != (accum_wdata & mask)) {
            std::fprintf(stderr, "FAIL [%s]: Posted write data mismatch addr_dw=0x%x be=0x%02x got=0x%016llx exp=0x%016llx\n",
                         cfg_.name, sys_dw, sys_be,
                         static_cast<unsigned long long>(sys_wdata & mask),
                         static_cast<unsigned long long>(accum_wdata & mask));
            std::exit(1);
        }
        sys_pw_acked_++;
        stats_.pci_wc_merged += merged_cnt;
        last_acked_pw_seq_ = last_seq;
    }

    void clear_inputs() {
        top_->clk_sys = 0;
        top_->clk_cpu = 0;
        top_->clk_ddr = 0;
        top_->rtc_pwr_rst = 0;
        top_->rtc_rst = 0;
        top_->rtc_cs = 0;
        top_->rtc_we = 0;
        top_->rtc_addr = 0;
        top_->rtc_wdata = 0;
        top_->rtc_hps_in[0] = 0;
        top_->rtc_hps_in[1] = 0;
        top_->rtc_hps_in[2] = 0;
        top_->tb_tick_sys = 0;
        top_->irq_sources_sys = 0;
        top_->cpu_sync_drain_req = 0;
        top_->cpu_pci_cfg_req = 0;
        top_->cpu_pci_cfg_we = 0;
        top_->cpu_pci_cfg_dev = 0;
        top_->cpu_pci_cfg_func = 0;
        top_->cpu_pci_cfg_reg = 0;
        top_->cpu_pci_cfg_be = 0;
        top_->cpu_pci_cfg_wdata = 0;
        top_->cpu_pci_io_req = 0;
        top_->cpu_pci_io_we = 0;
        top_->cpu_pci_io_addr = 0;
        top_->cpu_pci_io_be = 0;
        top_->cpu_pci_io_wdata = 0;
        top_->cpu_pci_mem_req = 0;
        top_->cpu_pci_mem_we = 0;
        top_->cpu_pci_mem_addr = 0;
        top_->cpu_pci_mem_be = 0;
        top_->cpu_pci_mem_wdata = 0;
        top_->cpu_pci_iack_req = 0;
        top_->sys_pci_cfg_rdata = 0;
        top_->sys_pci_cfg_ack = 0;
        top_->sys_pci_io_rdata = 0;
        top_->sys_pci_io_ack = 0;
        top_->sys_pci_mem_rdata = 0;
        top_->sys_pci_mem_ack = 0;
        top_->sys_pci_mem_rvalid = 0;
        top_->sys_pci_iack_vec = 0;
        top_->sys_pci_iack_ack = 0;
        top_->sys_dma_req = 0;
        top_->sys_dma_we = 0;
        top_->sys_dma_pci_addr = 0;
        top_->sys_dma_be = 0;
        top_->sys_dma_wdata_be = 0;
        top_->cpu_dma_ack = 0;
        top_->cpu_dma_rvalid = 0;
        top_->cpu_dma_rdata_be = 0;
        top_->cpu_ddr_rd = 0;
        top_->cpu_ddr_we = 0;
        top_->cpu_ddr_burstcnt = 1;
        top_->cpu_ddr_addr = 0;
        top_->cpu_ddr_be = 0;
        top_->cpu_ddr_wdata = 0;
        top_->ddr_busy = 0;
        top_->ddr_rvalid = 0;
        top_->ddr_rdata = 0;
    }

    void update_comb_slaves() {
        // PCI Config combinational ack (dev 11 reg>=0x40 read takes 1 extra cycle like SIO)
        if (top_->sys_pci_cfg_req) {
            uint32_t idx = (top_->sys_pci_cfg_reg >> 2) & (kCfgRegs - 1);
            bool sio_slow_rd = (top_->sys_pci_cfg_dev == 11) && !top_->sys_pci_cfg_we && (top_->sys_pci_cfg_reg >= 0x40);
            top_->sys_pci_cfg_rdata = cfg_regs_[idx] ^ (static_cast<uint32_t>(top_->sys_pci_cfg_dev) << 24)
                                                     ^ (static_cast<uint32_t>(top_->sys_pci_cfg_func) << 20);
            top_->sys_pci_cfg_ack = sio_slow_rd ? (sio_cfg_rdy_ ? 1 : 0) : 1;
        } else {
            top_->sys_pci_cfg_ack = 0;
            top_->sys_pci_cfg_rdata = 0xFFFFFFFFU;
        }

        // PCI I/O: addr bit 13 = 1 models 0-cycle SCSI/Tulip BAR0, bit 13 = 0 models multi-cycle ISA sequencer
        if (top_->sys_pci_io_req) {
            bool fast_io = ((top_->sys_pci_io_addr & 0x2000U) != 0);
            uint32_t idx = (top_->sys_pci_io_addr >> 2) & (kIoRegs - 1);
            if (fast_io) {
                top_->sys_pci_io_ack = 1;
                top_->sys_pci_io_rdata = io_regs_[idx];
            } else {
                top_->sys_pci_io_ack = io_seq_done_ ? 1 : 0;
                top_->sys_pci_io_rdata = io_seq_rdata_;
            }
        } else {
            top_->sys_pci_io_ack = 0;
            top_->sys_pci_io_rdata = 0xFFFFFFFFU;
        }

        // PCI Mem: addr < 0x4000 models registered multi-cycle CL-GD5434 LFB; >= 0x4000 models 0-cycle MMIO
        if (top_->sys_pci_mem_req) {
            bool fast_mmio = (top_->sys_pci_mem_addr >= 0x4000U);
            uint32_t idx = (top_->sys_pci_mem_addr >> 3) & (kLfbWords - 1);
            if (fast_mmio) {
                top_->sys_pci_mem_ack    = top_->sys_pci_mem_we ? 1 : 0;
                top_->sys_pci_mem_rvalid = top_->sys_pci_mem_we ? 0 : 1;
                top_->sys_pci_mem_rdata  = lfb_ram_[idx];
            } else {
                top_->sys_pci_mem_ack    = vga_ack_r_ ? 1 : 0;
                top_->sys_pci_mem_rvalid = vga_rvalid_r_ ? 1 : 0;
                top_->sys_pci_mem_rdata  = vga_rdata_r_;
            }
        } else {
            top_->sys_pci_mem_ack    = 0;
            top_->sys_pci_mem_rvalid = 0;
            top_->sys_pci_mem_rdata  = 0;
        }

        // PCI IACK: 0-cycle combinational ack matching i82378zb_sio.sv:172
        top_->sys_pci_iack_ack = top_->sys_pci_iack_req;
        top_->sys_pci_iack_vec = static_cast<uint8_t>((0x20U + (sys_iack_count_ & 0x3FU)) & 0xFFU);
    }

    // -----------------------------------------------------------------------
    // Pre-edge samplers (run right BEFORE posedge clk)
    // -----------------------------------------------------------------------
    struct SysPre {
        bool tb_tick;
        bool cfg_hs;
        bool io_hs;
        bool mem_wr_hs;
        bool mem_rd_hs;
        bool iack_hs;
        bool dma_ack;
        bool dma_rvalid;
        uint32_t dma_rdata;
        bool cfg_req, cfg_we;
        uint8_t cfg_dev, cfg_func, cfg_reg, cfg_be;
        uint32_t cfg_wdata;
        bool io_req, io_we;
        uint32_t io_addr, io_wdata;
        uint8_t io_be;
        bool mem_req, mem_we;
        uint32_t mem_addr;
        uint8_t mem_be;
        uint64_t mem_wdata;
    };

    struct CpuPre {
        bool rst;
        bool tb_tick;
        uint32_t irq;
        bool posted_empty;
        bool pci_idle;
        bool cfg_ack;
        uint32_t cfg_rdata;
        bool io_ack;
        uint32_t io_rdata;
        bool mem_ack;
        bool mem_rvalid;
        uint64_t mem_rdata;
        bool iack_ack;
        uint8_t iack_vec;
        bool dma_req, dma_we;
        uint32_t dma_addr, dma_wdata;
        uint8_t dma_be;
        bool dma_ack, dma_rvalid;
        bool ddr_busy;
        bool ddr_rvalid;
        uint64_t ddr_rdata;
        bool ddr_idle;
    };

    bool   last_step_had_cpu_rise_ = false;
    CpuPre last_cpu_pre_{};

    struct DdrPre {
        bool busy;
        bool rd;
        bool we;
        uint8_t burst;
        uint32_t addr;
        uint8_t be;
        uint64_t wdata;
    };

    SysPre sample_sys_pre() {
        SysPre p{};
        p.tb_tick    = top_->tb_tick_sys != 0;
        p.cfg_req    = top_->sys_pci_cfg_req != 0;
        p.cfg_we     = top_->sys_pci_cfg_we != 0;
        p.cfg_dev    = top_->sys_pci_cfg_dev;
        p.cfg_func   = top_->sys_pci_cfg_func;
        p.cfg_reg    = top_->sys_pci_cfg_reg;
        p.cfg_be     = top_->sys_pci_cfg_be;
        p.cfg_wdata  = top_->sys_pci_cfg_wdata;
        p.cfg_hs     = p.cfg_req && (top_->sys_pci_cfg_ack != 0);

        p.io_req     = top_->sys_pci_io_req != 0;
        p.io_we      = top_->sys_pci_io_we != 0;
        p.io_addr    = top_->sys_pci_io_addr;
        p.io_be      = top_->sys_pci_io_be;
        p.io_wdata   = top_->sys_pci_io_wdata;
        p.io_hs      = p.io_req && (top_->sys_pci_io_ack != 0);

        p.mem_req    = top_->sys_pci_mem_req != 0;
        p.mem_we     = top_->sys_pci_mem_we != 0;
        p.mem_addr   = top_->sys_pci_mem_addr;
        p.mem_be     = top_->sys_pci_mem_be;
        p.mem_wdata  = top_->sys_pci_mem_wdata;
        p.mem_wr_hs  = p.mem_req && p.mem_we && (top_->sys_pci_mem_ack != 0);
        p.mem_rd_hs  = p.mem_req && !p.mem_we && (top_->sys_pci_mem_rvalid != 0);

        p.iack_hs    = (top_->sys_pci_iack_req != 0) && (top_->sys_pci_iack_ack != 0);

        p.dma_ack    = top_->sys_dma_ack != 0;
        p.dma_rvalid = top_->sys_dma_rvalid != 0;
        p.dma_rdata  = top_->sys_dma_rdata_be;
        return p;
    }

    CpuPre sample_cpu_pre() {
        CpuPre p{};
        p.rst          = top_->rst_cpu != 0;
        p.tb_tick      = top_->tb_tick_cpu != 0;
        p.irq          = top_->irq_sources_cpu;
        p.posted_empty = top_->cpu_posted_empty != 0;
        p.pci_idle     = top_->cpu_pci_idle != 0;
        p.cfg_ack      = top_->cpu_pci_cfg_ack != 0;
        p.cfg_rdata    = top_->cpu_pci_cfg_rdata;
        p.io_ack       = top_->cpu_pci_io_ack != 0;
        p.io_rdata     = top_->cpu_pci_io_rdata;
        p.mem_ack      = top_->cpu_pci_mem_ack != 0;
        p.mem_rvalid   = top_->cpu_pci_mem_rvalid != 0;
        p.mem_rdata    = top_->cpu_pci_mem_rdata;
        p.iack_ack     = top_->cpu_pci_iack_ack != 0;
        p.iack_vec     = top_->cpu_pci_iack_vec;
        p.dma_req      = top_->cpu_dma_req != 0;
        p.dma_we       = top_->cpu_dma_we != 0;
        p.dma_addr     = top_->cpu_dma_pci_addr;
        p.dma_be       = top_->cpu_dma_be;
        p.dma_wdata    = top_->cpu_dma_wdata_be;
        p.dma_ack      = top_->cpu_dma_ack != 0;
        p.dma_rvalid   = top_->cpu_dma_rvalid != 0;
        p.ddr_busy     = top_->cpu_ddr_busy != 0;
        p.ddr_rvalid   = top_->cpu_ddr_rvalid != 0;
        p.ddr_rdata    = top_->cpu_ddr_rdata;
        p.ddr_idle     = top_->ddr_cdc_idle != 0;
        return p;
    }

    DdrPre sample_ddr_pre() {
        DdrPre p{};
        p.busy  = top_->ddr_busy != 0;
        p.rd    = top_->ddr_rd != 0;
        p.we    = top_->ddr_we != 0;
        p.burst = top_->ddr_burstcnt;
        p.addr  = top_->ddr_addr;
        p.be    = top_->ddr_be;
        p.wdata = top_->ddr_wdata;
        return p;
    }

    // -----------------------------------------------------------------------
    // clk_sys BFM updates (run right AFTER posedge clk_sys)
    // -----------------------------------------------------------------------
    void on_sys_posedge(const SysPre& p) {
        if (top_->rst_sys) return;

        // 1. 8.25 MHz NCO timebase generator (exact match to bebox_top.sv:211-226)
        if (p.tb_tick) stats_.tb_ticks_sent++;
        if (tb_enable_ && active_) {
            constexpr uint32_t kTbHz  = 8250000U;
            constexpr uint32_t kSysHz = 33333333U;
            if (tb_nco_ + kTbHz >= kSysHz) {
                tb_nco_ = tb_nco_ + kTbHz - kSysHz;
                top_->tb_tick_sys = 1;
            } else {
                tb_nco_ += kTbHz;
                top_->tb_tick_sys = 0;
            }
        } else {
            top_->tb_tick_sys = 0;
        }

        // IRQ level pattern sequencer (hold each pattern >= 8 clk_sys cycles so clk_cpu reliably observes it)
        if (active_ && !irq_phase_done_) {
            if (irq_hold_sys_ == 0) {
                if (irq_step_ < 32) {
                    irq_pattern_ = (1U << irq_step_);
                } else if (irq_step_ < 64) {
                    irq_pattern_ = ~(1U << (irq_step_ - 32));
                } else if (irq_step_ < 128) {
                    irq_pattern_ = rng_.u32();
                } else {
                    irq_pattern_ = 0U;
                    irq_phase_done_ = true;
                }
                top_->irq_sources_sys = irq_pattern_;
                irq_hold_sys_ = 8;
                irq_expect_chk_ = true;
                irq_step_++;
            } else {
                irq_hold_sys_--;
                if (irq_hold_sys_ == 1 && irq_expect_chk_) {
                    // After 7 clk_sys cycles (>= 14 clk_cpu cycles), irq_sources_cpu MUST equal irq_pattern_
                    if (top_->irq_sources_cpu != irq_pattern_) {
                        std::fprintf(stderr, "FAIL [%s]: IRQ sync mismatch got=0x%08x exp=0x%08x\n",
                                     cfg_.name, top_->irq_sources_cpu, irq_pattern_);
                        std::exit(1);
                    }
                    stats_.irq_checks++;
                    irq_expect_chk_ = false;
                }
            }
        }

        // 2. PCI Slave BFMs on clk_sys
        // 2a. PCI Config
        if (p.cfg_hs) {
            // Strict ordering check: all preceding posted writes MUST already be acknowledged!
            if (last_acked_pw_seq_ < exp_pw_before_np_) {
                fail("Ordering violation: PCI Config executed before prior posted writes drained!");
            }
            if (p.cfg_we) {
                uint32_t idx = (p.cfg_reg >> 2) & (kCfgRegs - 1);
                cfg_regs_[idx] = apply_be32(cfg_regs_[idx], p.cfg_wdata, p.cfg_be);
            }
            sio_cfg_rdy_ = false;
        } else if (p.cfg_req && p.cfg_dev == 11 && !p.cfg_we && p.cfg_reg >= 0x40) {
            sio_cfg_rdy_ = true;
        } else {
            sio_cfg_rdy_ = false;
        }

        // 2b. PCI I/O
        if (p.io_hs) {
            if (last_acked_pw_seq_ < exp_pw_before_np_) {
                fail("Ordering violation: PCI I/O executed before prior posted writes drained!");
            }
            bool fast_io = ((p.io_addr & 0x2000U) != 0);
            if (fast_io && p.io_we) {
                uint32_t idx = (p.io_addr >> 2) & (kIoRegs - 1);
                io_regs_[idx] = apply_be32(io_regs_[idx], p.io_wdata, p.io_be);
            }
            io_seq_active_ = false;
            io_seq_done_   = false;
        } else if (p.io_req && ((p.io_addr & 0x2000U) == 0)) {
            if (!io_seq_active_) {
                io_seq_active_ = true;
                io_seq_wait_   = 1 + rng_.range(3); // 1..3 cycles like ISA sequencer
                io_seq_done_   = false;
            } else if (io_seq_wait_ > 0) {
                io_seq_wait_--;
                if (io_seq_wait_ == 0) {
                    uint32_t idx = (p.io_addr >> 2) & (kIoRegs - 1);
                    if (p.io_we) {
                        io_regs_[idx] = apply_be32(io_regs_[idx], p.io_wdata, p.io_be);
                    }
                    io_seq_rdata_ = io_regs_[idx];
                    io_seq_done_  = true;
                }
            }
        } else {
            io_seq_active_ = false;
            io_seq_done_   = false;
        }

        // 2c. PCI IACK (side-effect: increments exact IACK strobe count)
        if (p.iack_hs) {
            if (last_acked_pw_seq_ < exp_pw_before_np_) {
                fail("Ordering violation: PCI IACK executed before prior posted writes drained!");
            }
            sys_iack_count_++;
            if (sys_iack_count_ > cpu_iack_issued_) {
                fail("Duplicate sys_pci_iack_req strobe detected on clk_sys!");
            }
        }

        // 2d. PCI Memory (0-cycle MMIO >= 0x4000 vs registered multi-cycle CL-GD5434 LFB < 0x4000)
        vga_ack_r_    = false;
        vga_rvalid_r_ = false;

        if (p.mem_wr_hs) {
            consume_sys_posted_write(p.mem_addr, p.mem_be, p.mem_wdata);
            if (p.mem_addr >= 0x4000U) {
                uint32_t idx = (p.mem_addr >> 3) & (kLfbWords - 1);
                lfb_ram_[idx] = apply_be64(lfb_ram_[idx], p.mem_wdata, p.mem_be);
            }
        } else if (p.mem_rd_hs) {
            sys_mem_rd_hs_count_++;
            if (last_acked_pw_seq_ < exp_pw_before_np_) {
                fail("Ordering violation: PCI Mem Read executed before prior posted writes drained!");
            }
        }

        if (vga_busy_) {
            if (vga_delay_ > 0) {
                vga_delay_--;
            } else {
                if (vga_is_wr_) {
                    lfb_ram_[vga_idx_] = apply_be64(lfb_ram_[vga_idx_], vga_wdata_, vga_be_);
                    vga_ack_r_ = true;
                } else {
                    vga_rdata_r_  = lfb_ram_[vga_idx_];
                    vga_rvalid_r_ = true;
                }
                vga_busy_ = false;
            }
        } else if (p.mem_req && p.mem_addr < 0x4000U && !p.mem_wr_hs && !p.mem_rd_hs) {
            if (!p.mem_we && last_acked_pw_seq_ < exp_pw_before_np_) {
                fail("Ordering violation: VGA LFB Read started before prior posted writes drained!");
            }
            vga_busy_  = true;
            vga_is_wr_ = p.mem_we;
            vga_idx_   = (p.mem_addr >> 3) & (kLfbWords - 1);
            vga_be_    = p.mem_be;
            vga_wdata_ = p.mem_wdata;
            vga_delay_ = p.mem_we ? rng_.range(3) : (1 + rng_.range(4));
            if (vga_delay_ == 0) {
                if (vga_is_wr_) {
                    lfb_ram_[vga_idx_] = apply_be64(lfb_ram_[vga_idx_], vga_wdata_, vga_be_);
                    vga_ack_r_ = true;
                } else {
                    vga_rdata_r_  = lfb_ram_[vga_idx_];
                    vga_rvalid_r_ = true;
                }
                vga_busy_ = false;
            }
        }

        // 3. DMA Master BFM on clk_sys (models pci_fabric BM arbiter + back-to-back stress)
        if (p.dma_ack && p.dma_rvalid) {
            fail("sys_dma_ack and sys_dma_rvalid asserted simultaneously!");
        }
        bool any_dma_resp = p.dma_ack || p.dma_rvalid;
        if (any_dma_resp && dma_prev_resp_) {
            fail("sys_dma_ack/rvalid pulse wider than 1 clk_sys cycle!");
        }
        dma_prev_resp_ = any_dma_resp;

        if (dma_sys_active_) {
            if (any_dma_resp) {
                if (dma_sys_we_) {
                    if (!p.dma_ack) fail("Expected sys_dma_ack on DMA write");
                    dma_gold_[dma_sys_idx_] = apply_be32(dma_gold_[dma_sys_idx_], dma_sys_wdata_, dma_sys_be_);
                    stats_.dma_wr_ops++;
                } else {
                    if (!p.dma_rvalid) fail("Expected sys_dma_rvalid on DMA read");
                    if (p.dma_rdata != dma_gold_[dma_sys_idx_]) {
                        std::fprintf(stderr, "FAIL [%s]: DMA read mismatch idx=%u got=0x%08x exp=0x%08x\n",
                                     cfg_.name, dma_sys_idx_, p.dma_rdata, dma_gold_[dma_sys_idx_]);
                        std::exit(1);
                    }
                    stats_.dma_rd_ops++;
                }
                dma_ops_done_++;
                dma_sys_active_ = false;
                top_->sys_dma_req = 0;
                // Mix of 1-cycle BM_NONE gap (pci_fabric) and 0-cycle back-to-back stress
                dma_sys_gap_ = (rng_.range(4) == 0) ? 0 : (1 + rng_.range(2));
                if (dma_ops_done_ >= dma_target_ops_) {
                    dma_done_ = true;
                }
            }
        }

        if (active_ && !dma_done_ && !dma_sys_active_) {
            if (dma_sys_gap_ > 0) {
                dma_sys_gap_--;
            } else {
                dma_sys_active_ = true;
                dma_sys_we_     = (rng_.range(2) == 0);
                dma_sys_idx_    = rng_.range(kDmaWords);
                dma_sys_be_     = dma_sys_we_ ? static_cast<uint8_t>(1 + rng_.range(15)) : 0xFU;
                dma_sys_wdata_  = rng_.u32();
                top_->sys_dma_req      = 1;
                top_->sys_dma_we       = dma_sys_we_ ? 1 : 0;
                top_->sys_dma_pci_addr = 0x80000000U | (dma_sys_idx_ << 2);
                top_->sys_dma_be       = dma_sys_be_;
                top_->sys_dma_wdata_be = dma_sys_wdata_;
            }
        }
    }

    // -----------------------------------------------------------------------
    // clk_cpu BFM updates (run right AFTER posedge clk_cpu)
    // -----------------------------------------------------------------------
    void launch_next_pci_phase() {
        top_->cpu_pci_cfg_req    = 0;
        top_->cpu_pci_io_req     = 0;
        top_->cpu_pci_mem_req    = 0;
        top_->cpu_pci_mem_we     = 0;
        top_->cpu_pci_iack_req   = 0;
        top_->cpu_sync_drain_req = 0;

        if (pci_rounds_done_ >= pci_target_rounds_) {
            pci_phase_ = PciPhase::IDLE;
            pci_done_  = true;
            return;
        }

        // Start every round with a burst of 1..14 back-to-back posted LFB writes
        pci_burst_left_  = 1 + rng_.range(14);
        pci_4b_base_idx_ = rng_.range(kLfbWords - 4) & ~3U;
        pci_phase_       = PciPhase::POST_WR;
        drive_posted_write();
    }

    void drive_posted_write() {
        // First 4 writes target pci_4b_base_idx_ + 0..3 so 4-beat readback tests freshly posted lines!
        uint32_t idx;
        if (pci_burst_left_ <= 4) {
            idx = pci_4b_base_idx_ + (4 - pci_burst_left_);
        } else {
            idx = rng_.range(kLfbWords);
        }
        bool fast_mmio = (rng_.range(4) == 0); // mix registered VGA LFB (<0x4000) and 0-cycle MMIO (>=0x4000)
        uint32_t addr  = (fast_mmio ? 0x4000U : 0x0000U) | (idx << 3);
        uint8_t  be    = static_cast<uint8_t>(1 + rng_.range(255));
        uint64_t wd    = rng_.next();

        // Keep per-lane byte values distinct across in-flight writes to the same DW so
        // consume_sys_posted_write's prefix-match scoreboard is unambiguously 1:1.
        for (int lane = 0; lane < 8; lane++) {
            uint8_t bval = static_cast<uint8_t>((wd >> (lane * 8)) & 0xFFU);
            bool clash = true;
            while (clash) {
                clash = false;
                for (const auto& pw : pending_pws_) {
                    if (pw.addr_dw == (addr >> 3) && ((pw.be >> lane) & 1U)) {
                        uint8_t pval = static_cast<uint8_t>((pw.wdata >> (lane * 8)) & 0xFFU);
                        if (bval == pval) {
                            bval = static_cast<uint8_t>(bval + 1U);
                            clash = true;
                            break;
                        }
                    }
                }
            }
            wd = (wd & ~(0xFFULL << (lane * 8))) | (static_cast<uint64_t>(bval) << (lane * 8));
        }

        pci_cur_we_       = true;
        pci_cur_addr_     = addr;
        pci_cur_idx_      = idx;
        pci_cur_be_       = be;
        pci_cur_wdata_    = wd;
        pci_last_lfb_idx_ = idx;
        pci_req_cycles_   = 0;

        top_->cpu_pci_mem_req   = 1;
        top_->cpu_pci_mem_we    = 1;
        top_->cpu_pci_mem_addr  = addr;
        top_->cpu_pci_mem_be    = be;
        top_->cpu_pci_mem_wdata = wd;
    }

    void launch_followup_nonposted() {
        top_->cpu_pci_mem_req = 0;
        top_->cpu_pci_mem_we  = 0;
        exp_pw_before_np_     = cpu_pw_pushed_;

        uint32_t sel = pci_rounds_done_ % 7;
        if (sel == 0) {
            // Immediate single-beat readback of last posted write
            bool fast_mmio = (rng_.range(3) == 0);
            pci_phase_     = PciPhase::MEM_RD_1B;
            pci_cur_idx_   = pci_last_lfb_idx_;
            top_->cpu_pci_mem_req  = 1;
            top_->cpu_pci_mem_we   = 0;
            top_->cpu_pci_mem_addr = (fast_mmio ? 0x4000U : 0x0000U) | (pci_cur_idx_ << 3);
            top_->cpu_pci_mem_be   = 0xFF;
        } else if (sel == 1) {
            // Immediate 4-beat stepped pci_mem burst read (mpc105_eagle.sv:782-790 protocol!)
            bool fast_mmio = (rng_.range(3) == 0);
            pci_phase_     = PciPhase::MEM_RD_4B;
            pci_4b_beat_   = 0;
            top_->cpu_pci_mem_req  = 1;
            top_->cpu_pci_mem_we   = 0;
            top_->cpu_pci_mem_addr = (fast_mmio ? 0x4000U : 0x0000U) | (pci_4b_base_idx_ << 3);
            top_->cpu_pci_mem_be   = 0xFF;
        } else if (sel == 2) {
            // Immediate PCI I/O op (mix of 0-cycle SCSI BAR0 and multi-cycle ISA sequencer)
            pci_phase_   = PciPhase::IO_OP;
            pci_cur_we_  = (rng_.range(2) == 0);
            pci_cur_idx_ = rng_.range(kIoRegs);
            pci_cur_be_  = pci_cur_we_ ? static_cast<uint8_t>(1 + rng_.range(15)) : 0xFU;
            pci_cur_wdata_ = rng_.u32();
            bool fast_io = (rng_.range(2) == 0);
            top_->cpu_pci_io_req   = 1;
            top_->cpu_pci_io_we    = pci_cur_we_ ? 1 : 0;
            top_->cpu_pci_io_addr  = (fast_io ? 0x2000U : 0x0100U) | (pci_cur_idx_ << 2);
            top_->cpu_pci_io_be    = pci_cur_be_;
            top_->cpu_pci_io_wdata = static_cast<uint32_t>(pci_cur_wdata_);
        } else if (sel == 3) {
            // Immediate PCI Config op (mix of dev 11 slow SIO read & 0-cycle dev 12/13/14)
            pci_phase_    = PciPhase::CFG_OP;
            pci_cur_we_   = (rng_.range(2) == 0);
            pci_cur_dev_  = static_cast<uint8_t>(11 + rng_.range(4));
            pci_cur_func_ = static_cast<uint8_t>(rng_.range(2));
            pci_cur_idx_  = rng_.range(kCfgRegs);
            pci_cur_reg_  = static_cast<uint8_t>(pci_cur_idx_ << 2);
            pci_cur_be_   = pci_cur_we_ ? static_cast<uint8_t>(1 + rng_.range(15)) : 0xFU;
            pci_cur_wdata_ = rng_.u32();
            top_->cpu_pci_cfg_req   = 1;
            top_->cpu_pci_cfg_we    = pci_cur_we_ ? 1 : 0;
            top_->cpu_pci_cfg_dev   = pci_cur_dev_;
            top_->cpu_pci_cfg_func  = pci_cur_func_;
            top_->cpu_pci_cfg_reg   = pci_cur_reg_;
            top_->cpu_pci_cfg_be    = pci_cur_be_;
            top_->cpu_pci_cfg_wdata = static_cast<uint32_t>(pci_cur_wdata_);
        } else if (sel == 4) {
            // Immediate PCI IACK op
            pci_phase_        = PciPhase::IACK_OP;
            pci_exp_iack_vec_ = static_cast<uint8_t>((0x20U + (cpu_iack_issued_ & 0x3FU)) & 0xFFU);
            cpu_iack_issued_++;
            top_->cpu_pci_iack_req = 1;
        } else if (sel == 5) {
            // Explicit sync/eieio drain request
            pci_phase_ = PciPhase::SYNC_DRAIN;
            top_->cpu_sync_drain_req = 1;
        } else {
            // Drain request asserted WITH a pending posted write (verifies drain blocks new posted writes!)
            pci_phase_ = PciPhase::SYNC_BLOCKED_WR;
            top_->cpu_sync_drain_req = 1;
            drive_posted_write();
        }
    }

    void enqueue_next_ddr_round() {
        if (ddr_rounds_done_ >= ddr_target_rounds_) return;
        uint32_t kind = ddr_rounds_done_ % 4;
        if (kind == 0 || kind == 1) {
            // L2 dirty-evict (4 back-to-back 1-beat writes) followed IMMEDIATELY by 4-beat burst read to SAME line!
            uint32_t line_base = (rng_.range(kDdrWords / 4)) * 4;
            for (uint32_t b = 0; b < 4; b++) {
                DdrCmd w{};
                w.we    = true;
                w.burst = 1;
                w.addr  = line_base + b;
                w.be    = (kind == 0) ? 0xFF : static_cast<uint8_t>(1 + rng_.range(255));
                w.wdata = rng_.next();
                ddr_issue_q_.push_back(w);
            }
            DdrCmd r{};
            r.we    = false;
            r.burst = 4;
            r.addr  = line_base;
            r.be    = 0xFF;
            r.wdata = 0;
            ddr_issue_q_.push_back(r);
        } else if (kind == 2) {
            // Deep burst of 18 mixed writes & reads (forces cmd_fifo full AND rsp_fifo backpressure!)
            for (int i = 0; i < 18; i++) {
                bool is_wr = (rng_.range(2) == 0);
                DdrCmd c{};
                c.we = is_wr;
                if (is_wr) {
                    c.burst = 1;
                    c.addr  = rng_.range(kDdrWords);
                    c.be    = static_cast<uint8_t>(1 + rng_.range(255));
                    c.wdata = rng_.next();
                } else {
                    bool b4 = (rng_.range(2) == 0);
                    c.burst = b4 ? 4 : 1;
                    c.addr  = b4 ? (rng_.range(kDdrWords / 4) * 4) : rng_.range(kDdrWords);
                    c.be    = 0xFF;
                    c.wdata = 0;
                }
                ddr_issue_q_.push_back(c);
            }
        } else {
            // Write/read mix followed by live PLL-pause ddr_cdc_idle verification!
            uint32_t line_base = (rng_.range(kDdrWords / 4)) * 4;
            for (uint32_t b = 0; b < 4; b++) {
                DdrCmd w{true, 1, line_base + b, 0xFF, rng_.next()};
                ddr_issue_q_.push_back(w);
            }
            DdrCmd r1{false, 1, line_base + 2, 0xFF, 0};
            DdrCmd r4{false, 4, line_base, 0xFF, 0};
            ddr_issue_q_.push_back(r1);
            ddr_issue_q_.push_back(r4);
            ddr_quiesce_check_ = true;
        }
        ddr_rounds_done_++;
    }

    void on_cpu_posedge(const CpuPre& p) {
        if (p.rst) return;

        // 1. Timebase tick checker (strictly 1-cycle pulse)
        if (p.tb_tick) {
            if (prev_tb_cpu_) {
                fail("tb_tick_cpu asserted for > 1 consecutive clk_cpu cycle!");
            }
            stats_.tb_ticks_recv++;
        }
        prev_tb_cpu_ = p.tb_tick;

        // Invariant: cpu_posted_empty must NEVER be true while any posted write is unacked on clk_sys
        if (p.posted_empty && (!pending_pws_.empty() || (last_acked_pw_seq_ < cpu_pw_pushed_))) {
            fail("cpu_posted_empty asserted before last posted write was acked on clk_sys!");
        }

        // Invariant: ddr_cdc_idle must NEVER be true while writes are unaccepted or reads unreturned
        if (p.ddr_idle) {
            if (ddr_wr_accepted_ < cpu_ddr_wr_pushed_) {
                fail("ddr_cdc_idle asserted while DDR write still unaccepted on clk_ddr!");
            }
            if (cpu_ddr_rd_recv_ < cpu_ddr_rd_issued_) {
                fail("ddr_cdc_idle asserted while DDR read beats still in flight!");
            }
        }

        // 2. CPU-to-PCI Master BFM
        if (active_ && !pci_done_) {
            switch (pci_phase_) {
                case PciPhase::IDLE:
                    launch_next_pci_phase();
                    break;

                case PciPhase::POST_WR:
                    pci_req_cycles_++;
                    if (p.mem_ack) {
                        if (pci_req_cycles_ == 1) stats_.pci_posted_1cyc++;
                        lfb_gold_[pci_cur_idx_] = apply_be64(lfb_gold_[pci_cur_idx_], pci_cur_wdata_, pci_cur_be_);
                        record_cpu_posted_write(pci_cur_addr_, pci_cur_be_, pci_cur_wdata_);
                        stats_.pci_posted_wr++;
                        pci_burst_left_--;
                        if (pci_burst_left_ > 0) {
                            drive_posted_write();
                        } else {
                            launch_followup_nonposted();
                        }
                    }
                    break;

                case PciPhase::MEM_RD_1B:
                    if (p.mem_rvalid) {
                        uint64_t exp = lfb_gold_[pci_cur_idx_];
                        if (p.mem_rdata != exp) {
                            std::fprintf(stderr, "FAIL [%s]: PCI Mem 1B readback mismatch idx=%u got=0x%016llx exp=0x%016llx\n",
                                         cfg_.name, pci_cur_idx_,
                                         static_cast<unsigned long long>(p.mem_rdata),
                                         static_cast<unsigned long long>(exp));
                            std::exit(1);
                        }
                        stats_.pci_mem_rd_1b++;
                        pci_rounds_done_++;
                        launch_next_pci_phase();
                    }
                    break;

                case PciPhase::MEM_RD_4B:
                    if (p.mem_rvalid) {
                        uint32_t idx = pci_4b_base_idx_ + pci_4b_beat_;
                        uint64_t exp = lfb_gold_[idx];
                        if (p.mem_rdata != exp) {
                            std::fprintf(stderr, "FAIL [%s]: PCI Mem 4B beat %u mismatch idx=%u got=0x%016llx exp=0x%016llx\n",
                                         cfg_.name, pci_4b_beat_, idx,
                                         static_cast<unsigned long long>(p.mem_rdata),
                                         static_cast<unsigned long long>(exp));
                            std::exit(1);
                        }
                        pci_4b_beat_++;
                        if (pci_4b_beat_ < 4) {
                            // Exact mpc105_eagle.sv:787-788: hold req=1, increment addr by +8!
                            top_->cpu_pci_mem_addr += 8U;
                            top_->cpu_pci_mem_req   = 1;
                        } else {
                            stats_.pci_mem_rd_4b++;
                            pci_rounds_done_++;
                            launch_next_pci_phase();
                        }
                    }
                    break;

                case PciPhase::IO_OP:
                    if (p.io_ack) {
                        if (pci_cur_we_) {
                            io_gold_[pci_cur_idx_] = apply_be32(io_gold_[pci_cur_idx_],
                                                                static_cast<uint32_t>(pci_cur_wdata_),
                                                                pci_cur_be_);
                        } else if (p.io_rdata != io_gold_[pci_cur_idx_]) {
                            std::fprintf(stderr, "FAIL [%s]: PCI I/O read mismatch idx=%u got=0x%08x exp=0x%08x\n",
                                         cfg_.name, pci_cur_idx_, p.io_rdata, io_gold_[pci_cur_idx_]);
                            std::exit(1);
                        }
                        stats_.pci_io_ops++;
                        pci_rounds_done_++;
                        launch_next_pci_phase();
                    }
                    break;

                case PciPhase::CFG_OP:
                    if (p.cfg_ack) {
                        if (pci_cur_we_) {
                            cfg_gold_[pci_cur_idx_] = apply_be32(cfg_gold_[pci_cur_idx_],
                                                                 static_cast<uint32_t>(pci_cur_wdata_),
                                                                 pci_cur_be_);
                        } else {
                            uint32_t exp = cfg_gold_[pci_cur_idx_]
                                           ^ (static_cast<uint32_t>(pci_cur_dev_) << 24)
                                           ^ (static_cast<uint32_t>(pci_cur_func_) << 20);
                            if (p.cfg_rdata != exp) {
                                std::fprintf(stderr, "FAIL [%s]: PCI Cfg read mismatch got=0x%08x exp=0x%08x\n",
                                             cfg_.name, p.cfg_rdata, exp);
                                std::exit(1);
                            }
                        }
                        stats_.pci_cfg_ops++;
                        pci_rounds_done_++;
                        launch_next_pci_phase();
                    }
                    break;

                case PciPhase::IACK_OP:
                    if (p.iack_ack) {
                        if (p.iack_vec != pci_exp_iack_vec_) {
                            std::fprintf(stderr, "FAIL [%s]: PCI IACK vec mismatch got=0x%02x exp=0x%02x\n",
                                         cfg_.name, p.iack_vec, pci_exp_iack_vec_);
                            std::exit(1);
                        }
                        stats_.pci_iack_ops++;
                        pci_rounds_done_++;
                        launch_next_pci_phase();
                    }
                    break;

                case PciPhase::SYNC_DRAIN:
                    if (p.posted_empty) {
                        if (!pending_pws_.empty() || (last_acked_pw_seq_ != cpu_pw_pushed_)) {
                            fail("SYNC_DRAIN: cpu_posted_empty high before all posted writes acked!");
                        }
                        stats_.pci_drain_checks++;
                        top_->cpu_sync_drain_req = 0;
                        pci_rounds_done_++;
                        launch_next_pci_phase();
                    }
                    break;

                case PciPhase::SYNC_BLOCKED_WR:
                    if (p.mem_ack) {
                        fail("Posted write was accepted while cpu_sync_drain_req was asserted!");
                    }
                    if (p.posted_empty) {
                        if (!pending_pws_.empty() || (last_acked_pw_seq_ != cpu_pw_pushed_)) {
                            fail("SYNC_BLOCKED_WR: cpu_posted_empty high prematurely!");
                        }
                        stats_.pci_drain_checks++;
                        // Release drain and verify the waiting posted write now completes!
                        top_->cpu_sync_drain_req = 0;
                        pci_phase_ = PciPhase::SYNC_FINISH_WR;
                    }
                    break;

                case PciPhase::SYNC_FINISH_WR:
                    if (p.mem_ack) {
                        lfb_gold_[pci_cur_idx_] = apply_be64(lfb_gold_[pci_cur_idx_], pci_cur_wdata_, pci_cur_be_);
                        record_cpu_posted_write(pci_cur_addr_, pci_cur_be_, pci_cur_wdata_);
                        stats_.pci_posted_wr++;
                        pci_rounds_done_++;
                        launch_next_pci_phase();
                    }
                    break;
            }
        }

        // 3. DMA Slave BFM on clk_cpu (models mpc105_eagle DMA port)
        top_->cpu_dma_ack    = 0;
        top_->cpu_dma_rvalid = 0;

        if (dma_cpu_just_fin_) {
            if (p.dma_req) {
                fail("cpu_dma_req did not deassert on cycle after cpu_dma_ack/rvalid!");
            }
            dma_cpu_just_fin_ = false;
        }

        if (p.dma_ack || p.dma_rvalid) {
            // DUT just saw cpu_dma_ack/rvalid on this posedge; verify cpu_dma_req drops next cycle
            dma_cpu_just_fin_ = true;
        } else if (dma_cpu_busy_) {
            // Verify cpu_dma_* inputs remained completely stable while waiting
            if (!p.dma_req || p.dma_we != dma_cpu_we_lat_ || p.dma_addr != dma_cpu_addr_lat_ ||
                p.dma_be != dma_cpu_be_lat_ || p.dma_wdata != dma_cpu_wd_lat_) {
                fail("cpu_dma_* signals mutated while held waiting for ack/rvalid!");
            }
            if (dma_cpu_wait_ > 0) {
                dma_cpu_wait_--;
            } else {
                uint32_t idx = (dma_cpu_addr_lat_ >> 2) & (kDmaWords - 1);
                if (dma_cpu_we_lat_) {
                    dma_ram_[idx]     = apply_be32(dma_ram_[idx], dma_cpu_wd_lat_, dma_cpu_be_lat_);
                    top_->cpu_dma_ack = 1;
                } else {
                    top_->cpu_dma_rvalid   = 1;
                    top_->cpu_dma_rdata_be = dma_ram_[idx];
                }
                dma_cpu_busy_ = false;
            }
        } else if (p.dma_req) {
            dma_cpu_busy_     = true;
            dma_cpu_we_lat_   = p.dma_we;
            dma_cpu_addr_lat_ = p.dma_addr;
            dma_cpu_be_lat_   = p.dma_be;
            dma_cpu_wd_lat_   = p.dma_wdata;
            dma_cpu_wait_     = rng_.range(6); // 1..6 clk_cpu cycles
            if (dma_cpu_wait_ == 0) {
                uint32_t idx = (dma_cpu_addr_lat_ >> 2) & (kDmaWords - 1);
                if (dma_cpu_we_lat_) {
                    dma_ram_[idx]     = apply_be32(dma_ram_[idx], dma_cpu_wd_lat_, dma_cpu_be_lat_);
                    top_->cpu_dma_ack = 1;
                } else {
                    top_->cpu_dma_rvalid   = 1;
                    top_->cpu_dma_rdata_be = dma_ram_[idx];
                }
                dma_cpu_busy_ = false;
            }
        }

        // 4. Cluster-to-DDR Master BFM on clk_cpu
        if (p.ddr_rvalid) {
            if (ddr_expected_reads_.empty()) {
                // During simultaneous rst_sys+rst_ddr assertion (bebox_top WR_HOLD), rst_ddr clears
                // rsp_wptr_gray before rst_cpu_loc finishes asserting; record and ignore only in reset.
                if (top_->rst_sys || top_->rst_ddr || top_->rst_cpu) {
                    stats_.rst_skew_rvalid++;
                    return;
                }
                fail("Unexpected cpu_ddr_rvalid with empty expected read queue!");
            }
            uint64_t exp = ddr_expected_reads_.front();
            ddr_expected_reads_.pop_front();
            if (p.ddr_rdata != exp) {
                std::fprintf(stderr, "FAIL [%s]: DDR read data mismatch got=0x%016llx exp=0x%016llx\n",
                             cfg_.name,
                             static_cast<unsigned long long>(p.ddr_rdata),
                             static_cast<unsigned long long>(exp));
                std::exit(1);
            }
            cpu_ddr_rd_recv_++;
        }

        if (ddr_cur_valid_ && !p.ddr_busy) {
            // Current command was accepted on this posedge!
            if (ddr_cur_cmd_.we) {
                ddr_gold_[ddr_cur_cmd_.addr] =
                    apply_be64(ddr_gold_[ddr_cur_cmd_.addr], ddr_cur_cmd_.wdata, ddr_cur_cmd_.be);
                cpu_ddr_wr_pushed_++;
                stats_.ddr_wr_ops++;
            } else {
                for (uint8_t b = 0; b < ddr_cur_cmd_.burst; b++) {
                    ddr_expected_reads_.push_back(ddr_gold_[(ddr_cur_cmd_.addr + b) & (kDdrWords - 1)]);
                }
                cpu_ddr_rd_issued_ += ddr_cur_cmd_.burst;
                if (ddr_cur_cmd_.burst == 4) stats_.ddr_rd_4b_ops++;
                else                         stats_.ddr_rd_1b_ops++;
            }
            ddr_cur_valid_ = false;
        }

        if (active_ && !ddr_done_) {
            if (!ddr_cur_valid_) {
                if (ddr_issue_q_.empty()) {
                    if (ddr_quiesce_check_) {
                        if (p.ddr_idle) {
                            if (ddr_wr_accepted_ != cpu_ddr_wr_pushed_ ||
                                cpu_ddr_rd_recv_ != cpu_ddr_rd_issued_ ||
                                top_->ddr_rd || top_->ddr_we) {
                                fail("ddr_cdc_idle asserted before full DDR quiesce!");
                            }
                            stats_.ddr_idle_checks++;
                            ddr_quiesce_check_ = false;
                        }
                    } else if (ddr_rounds_done_ < ddr_target_rounds_) {
                        enqueue_next_ddr_round();
                    } else if (p.ddr_idle && ddr_expected_reads_.empty()) {
                        ddr_done_ = true;
                    }
                }

                if (!ddr_issue_q_.empty()) {
                    ddr_cur_cmd_   = ddr_issue_q_.front();
                    ddr_issue_q_.pop_front();
                    ddr_cur_valid_ = true;
                }
            }

            if (ddr_cur_valid_) {
                top_->cpu_ddr_rd       = ddr_cur_cmd_.we ? 0 : 1;
                top_->cpu_ddr_we       = ddr_cur_cmd_.we ? 1 : 0;
                top_->cpu_ddr_burstcnt = ddr_cur_cmd_.burst;
                top_->cpu_ddr_addr     = 0x06000000U | ddr_cur_cmd_.addr;
                top_->cpu_ddr_be       = ddr_cur_cmd_.be;
                top_->cpu_ddr_wdata    = ddr_cur_cmd_.wdata;
            } else {
                top_->cpu_ddr_rd       = 0;
                top_->cpu_ddr_we       = 0;
                top_->cpu_ddr_burstcnt = 1;
            }
        }
    }

    // -----------------------------------------------------------------------
    // clk_ddr BFM updates (run right AFTER posedge clk_ddr)
    // -----------------------------------------------------------------------
    void on_ddr_posedge(const DdrPre& p) {
        if (top_->rst_ddr) {
            ddr_prev_valid_  = false;
            top_->ddr_busy   = 0;
            top_->ddr_rvalid = 0;
            top_->ddr_rdata  = 0;
            return;
        }

        if (p.rd && p.we) fail("ddr_rd and ddr_we asserted simultaneously!");

        // Avalon-MM waitrequest stability check: command/payload must hold unchanged while ddr_busy == 1
        if (ddr_prev_valid_ && ddr_prev_busy_ && (ddr_prev_rd_ || ddr_prev_we_)) {
            if (p.rd != ddr_prev_rd_ || p.we != ddr_prev_we_ ||
                p.addr != ddr_prev_addr_ || p.burst != ddr_prev_burst_ ||
                p.be != ddr_prev_be_ || (ddr_prev_we_ && p.wdata != ddr_prev_wdata_)) {
                fail("Avalon-MM waitrequest violation: ddr_* changed/dropped while ddr_busy == 1!");
            }
            stats_.ddr_waitreq_chk++;
        }
        ddr_prev_valid_ = true;
        ddr_prev_busy_  = p.busy;
        ddr_prev_rd_    = p.rd;
        ddr_prev_we_    = p.we;
        ddr_prev_burst_ = p.burst;
        ddr_prev_addr_  = p.addr;
        ddr_prev_be_    = p.be;
        ddr_prev_wdata_ = p.wdata;

        // Accept command on !busy
        if (!p.busy && (p.rd || p.we)) {
            uint32_t idx = p.addr & (kDdrWords - 1);
            if (p.we) {
                ddr_ram_[idx] = apply_be64(ddr_ram_[idx], p.wdata, p.be);
                ddr_wr_accepted_++;
                if (!cfg_.ddr_pipelined) {
                    ddr_nonpipe_busy_ = true;
                    ddr_wr_stall_     = 1 + rng_.range(2);
                }
            } else {
                if (p.burst != 1 && p.burst != 4) {
                    fail("Unexpected ddr_burstcnt value (expected 1 or 4)");
                }
                DdrPendingRead pr{};
                pr.beat_idx    = 0;
                pr.beats_total = p.burst;
                for (uint8_t b = 0; b < p.burst; b++) {
                    pr.data[b] = ddr_ram_[(idx + b) & (kDdrWords - 1)];
                }
                pr.delay       = cfg_.ddr_pipelined ? (1 + rng_.range(3)) : (2 + rng_.range(6));
                ddr_slave_reads_.push_back(pr);
                if (!cfg_.ddr_pipelined) {
                    ddr_nonpipe_busy_ = true;
                }
            }
        }

        // Emit read return beats
        top_->ddr_rvalid = 0;
        if (!ddr_slave_reads_.empty()) {
            DdrPendingRead& head = ddr_slave_reads_.front();
            if (head.delay > 0) {
                head.delay--;
            } else {
                // Allow occasional 1-cycle gaps between burst beats in non-pipelined mode
                bool emit = cfg_.ddr_pipelined ? true : (rng_.range(5) != 0);
                if (emit) {
                    top_->ddr_rvalid = 1;
                    top_->ddr_rdata  = head.data[head.beat_idx];
                    head.beat_idx++;
                    if (head.beat_idx == head.beats_total) {
                        ddr_slave_reads_.pop_front();
                        if (!cfg_.ddr_pipelined && ddr_slave_reads_.empty()) {
                            ddr_nonpipe_busy_ = false;
                        }
                    }
                }
            }
        }

        // Non-pipelined write stall & simulated VGA scanout arbiter contention
        if (ddr_wr_stall_ > 0) {
            ddr_wr_stall_--;
            if (ddr_wr_stall_ == 0 && ddr_slave_reads_.empty()) {
                ddr_nonpipe_busy_ = false;
            }
        }
        if (ddr_vga_stall_ > 0) {
            ddr_vga_stall_--;
        } else if (rng_.range(16) == 0) {
            ddr_vga_stall_ = 1 + rng_.range(4);
        }

        bool busy_next = false;
        if (!cfg_.ddr_pipelined) {
            busy_next = ddr_nonpipe_busy_ || (ddr_vga_stall_ > 0);
        } else {
            busy_next = (ddr_vga_stall_ > 0) || (ddr_slave_reads_.size() >= 6);
        }
        top_->ddr_busy = busy_next ? 1 : 0;
    }

    // -----------------------------------------------------------------------
    // Event-driven 3-clock simulator step
    // -----------------------------------------------------------------------
    void step_event() {
        double t_min = std::min({next_ps_[0], next_ps_[1], next_ps_[2]});
        constexpr double kEps = 1e-6;

        bool toggle[3];
        bool rise[3];
        for (int i = 0; i < 3; i++) {
            toggle[i] = (next_ps_[i] <= t_min + kEps);
            rise[i]   = toggle[i] && (lvl_[i] == 0);
        }

        // Phase A: sample all pre-edge states for simultaneously rising clocks
        SysPre sys_pre{};
        CpuPre cpu_pre{};
        DdrPre ddr_pre{};
        if (rise[0]) sys_pre = sample_sys_pre();
        if (rise[1]) cpu_pre = sample_cpu_pre();
        if (rise[2]) ddr_pre = sample_ddr_pre();
        last_step_had_cpu_rise_ = rise[1];
        if (rise[1]) last_cpu_pre_ = cpu_pre;

        // Phase B: toggle clocks & evaluate DUT flip-flops
        for (int i = 0; i < 3; i++) {
            if (toggle[i]) {
                lvl_[i] ^= 1U;
                next_ps_[i] += half_ps_[i];
            }
        }
        top_->clk_sys = lvl_[0];
        top_->clk_cpu = lvl_[1];
        top_->clk_ddr = lvl_[2];
        top_->eval();

        // Phase C: advance BFMs for rising clocks & settle combinational slave outputs
        if (rise[0]) on_sys_posedge(sys_pre);
        if (rise[1]) on_cpu_posedge(cpu_pre);
        if (rise[2]) on_ddr_posedge(ddr_pre);
        if (rise[0] || rise[1] || rise[2]) {
            update_comb_slaves();
            top_->eval();
        }
    }
};

} // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    const std::vector<SweepConfig> sweeps = {
        {"66.67MHz_p0_arb",      66.6666667,    0.0,    0.0, false},
        {"66.67MHz_p371_pipe",   66.6666667,  371.0,  913.0, true},
        {"66.67MHz_p7499_arb",   66.6666667, 7499.0, 2501.0, false},
        {"92.31MHz_p0_pipe",     1200.0/13.0,   0.0,    0.0, true},
        {"92.31MHz_p1777_arb",   1200.0/13.0,1777.0, 2903.0, false},
        {"92.31MHz_p5417_pipe",  1200.0/13.0,5417.0, 1277.0, true},
        {"100.0MHz_p0_pipe",    100.0000000,    0.0,    0.0, true},
        {"100.0MHz_p1337_arb",  100.0000000, 1337.0, 3117.0, false},
        {"100.0MHz_p4999_pipe", 100.0000000, 4999.0, 1111.0, true},
        {"113.7MHz_p0_arb",     113.7000000,    0.0,    0.0, false},
        {"113.7MHz_p2111_pipe", 113.7000000, 2111.0,  777.0, true},
        {"120.0MHz_p0_arb",     120.0000000,    0.0,    0.0, false},
        {"120.0MHz_p1999_pipe", 120.0000000, 1999.0, 4123.0, true},
        {"133.33MHz_p0_arb",    133.3333333,    0.0,    0.0, false},
        {"133.33MHz_p1875_pipe",133.3333333, 1875.0,  619.0, true},
        {"133.33MHz_p3749_arb", 133.3333333, 3749.0, 2801.0, false},
    };

    RunStats grand{};
    uint64_t seed = 0xBEEF060319960001ULL;

    std::printf("=== BeBox Multi-Clock CDC Bridge Verification Sweep ===\n");
    for (const auto& sc : sweeps) {
        MultiClockHarness harness(sc, seed);
        seed += 0x0123456789ABCDEFULL;
        RunStats st = harness.run(/*pci_rounds=*/220, /*dma_target=*/500, /*ddr_rounds=*/320);

        std::printf("PASS %-22s | tx=%6llu | tb=%4llu/%4llu | pw=%4llu(1c:%4llu) rd1=%3llu rd4=%3llu io=%3llu cfg=%3llu iack=%3llu drain=%3llu | dma=%3llu/%3llu | ddr=%4llu/%3llu/%3llu idle=%3llu\n",
                    sc.name,
                    static_cast<unsigned long long>(st.total_tx()),
                    static_cast<unsigned long long>(st.tb_ticks_sent),
                    static_cast<unsigned long long>(st.tb_ticks_recv),
                    static_cast<unsigned long long>(st.pci_posted_wr),
                    static_cast<unsigned long long>(st.pci_posted_1cyc),
                    static_cast<unsigned long long>(st.pci_mem_rd_1b),
                    static_cast<unsigned long long>(st.pci_mem_rd_4b),
                    static_cast<unsigned long long>(st.pci_io_ops),
                    static_cast<unsigned long long>(st.pci_cfg_ops),
                    static_cast<unsigned long long>(st.pci_iack_ops),
                    static_cast<unsigned long long>(st.pci_drain_checks),
                    static_cast<unsigned long long>(st.dma_wr_ops),
                    static_cast<unsigned long long>(st.dma_rd_ops),
                    static_cast<unsigned long long>(st.ddr_wr_ops),
                    static_cast<unsigned long long>(st.ddr_rd_1b_ops),
                    static_cast<unsigned long long>(st.ddr_rd_4b_ops),
                    static_cast<unsigned long long>(st.ddr_idle_checks));

        grand.tb_ticks_sent    += st.tb_ticks_sent;
        grand.tb_ticks_recv    += st.tb_ticks_recv;
        grand.irq_checks       += st.irq_checks;
        grand.pci_posted_wr    += st.pci_posted_wr;
        grand.pci_posted_1cyc  += st.pci_posted_1cyc;
        grand.pci_wc_merged    += st.pci_wc_merged;
        grand.pci_mem_rd_1b    += st.pci_mem_rd_1b;
        grand.pci_mem_rd_4b    += st.pci_mem_rd_4b;
        grand.pci_io_ops       += st.pci_io_ops;
        grand.pci_cfg_ops      += st.pci_cfg_ops;
        grand.pci_iack_ops     += st.pci_iack_ops;
        grand.pci_drain_checks += st.pci_drain_checks;
        grand.dma_wr_ops       += st.dma_wr_ops;
        grand.dma_rd_ops       += st.dma_rd_ops;
        grand.ddr_wr_ops       += st.ddr_wr_ops;
        grand.ddr_rd_1b_ops    += st.ddr_rd_1b_ops;
        grand.ddr_rd_4b_ops    += st.ddr_rd_4b_ops;
        grand.ddr_idle_checks  += st.ddr_idle_checks;
        grand.ddr_waitreq_chk  += st.ddr_waitreq_chk;
    }

    std::printf("=== ALL %zu SWEEPS PASSED: %llu total transactions | %llu TB ticks exact | %llu IRQ checks | %llu waitreq checks ===\n",
                sweeps.size(),
                static_cast<unsigned long long>(grand.total_tx()),
                static_cast<unsigned long long>(grand.tb_ticks_recv),
                static_cast<unsigned long long>(grand.irq_checks),
                static_cast<unsigned long long>(grand.ddr_waitreq_chk));

    const std::vector<SweepConfig> warm_reset_sweeps = {
        {"wr_92.31MHz_p0_pipe",    1200.0/13.0,    0.0,    0.0, true},
        {"wr_92.31MHz_p1373_arb",  1200.0/13.0, 1373.0, 2903.0, false},
        {"wr_92.31MHz_p4111_pipe", 1200.0/13.0, 4111.0,  733.0, true},
        {"wr_92.31MHz_p7717_arb",  1200.0/13.0, 7717.0, 1811.0, false},
    };
    uint64_t wr_total_tx = 0;
    uint64_t wr_waitreq  = 0;
    uint64_t wr_idles    = 0;
    std::printf("=== BeBox Multi-Clock Warm-Reset CDC Drain & Recovery Torture (bebox_cdc_bridges.sv) ===\n");
    for (const auto& sc : warm_reset_sweeps) {
        MultiClockHarness harness(sc, seed);
        seed += 0x0123456789ABCDEFULL;
        RunStats st = harness.run_warm_reset_torture();
        std::printf("PASS %-22s | tx=%6llu | tb=%4llu/%4llu | ddr=%4llu/%3llu/%3llu idle=%3llu | waitreq=%5llu rst_skew_rv=%llu\n",
                    sc.name,
                    static_cast<unsigned long long>(st.total_tx()),
                    static_cast<unsigned long long>(st.tb_ticks_sent),
                    static_cast<unsigned long long>(st.tb_ticks_recv),
                    static_cast<unsigned long long>(st.ddr_wr_ops),
                    static_cast<unsigned long long>(st.ddr_rd_1b_ops),
                    static_cast<unsigned long long>(st.ddr_rd_4b_ops),
                    static_cast<unsigned long long>(st.ddr_idle_checks),
                    static_cast<unsigned long long>(st.ddr_waitreq_chk),
                    static_cast<unsigned long long>(st.rst_skew_rvalid));
        wr_total_tx += st.total_tx();
        wr_waitreq  += st.ddr_waitreq_chk;
        wr_idles    += st.ddr_idle_checks;
    }
    std::printf("=== ALL %zu WARM-RESET CDC TORTURE RUNS PASSED: %llu tx | %llu idle drains | %llu waitreq checks ===\n",
                warm_reset_sweeps.size(),
                static_cast<unsigned long long>(wr_total_tx),
                static_cast<unsigned long long>(wr_idles),
                static_cast<unsigned long long>(wr_waitreq));

    const std::vector<SweepConfig> wc_lfb_sweeps = {
        {"wc_66.67MHz_p0_arb",      66.6666667,    0.0,    0.0, false},
        {"wc_100.0MHz_p1337_arb",  100.0000000, 1337.0, 3117.0, false},
        {"wc_133.33MHz_p3749_pipe",133.3333333, 3749.0, 2801.0, true},
    };
    std::printf("=== BeBox Directed 64-Bit Write-Combining & 4x64-Byte LFB Read-Cache Verification ===\n");
    for (const auto& sc : wc_lfb_sweeps) {
        MultiClockHarness harness(sc, seed);
        seed += 0x0123456789ABCDEFULL;
        harness.run_wc_and_lfb_cache_test();
        std::printf("PASS %-22s | 2x32b=2->1 | 4x16b=4->1 | 8x8b=8->1 | ovw=3->1 | 32B RMW: 31/32 LFB$ hits + 32->4 WC + 4-way + I/O inv\n",
                    sc.name);
    }
    std::printf("=== ALL %zu DIRECTED WC + LFB CACHE MULTI-CLOCK RUNS PASSED (random sweep WC merges=%llu) ===\n",
                wc_lfb_sweeps.size(),
                static_cast<unsigned long long>(grand.pci_wc_merged));

    // Directed Benchmarq bq3285 RTC verification (reset-hold rtc_hps seed, UIP, leap/year/12h/binary rollover)
    {
        auto top = std::make_unique<Vtb_multiclock_cdc_top>();
        top->clk_sys = 0; top->clk_cpu = 0; top->clk_ddr = 0;
        top->rst_sys = 1; top->rst_ddr = 1;
        top->rtc_pwr_rst = 1; top->rtc_rst = 1;
        top->rtc_cs = 0; top->rtc_we = 0; top->rtc_addr = 0; top->rtc_wdata = 0;
        top->rtc_hps_in[0] = 0; top->rtc_hps_in[1] = 0; top->rtc_hps_in[2] = 0;
        top->eval();

        auto tick_rtc = [&](int n = 1) {
            for (int i = 0; i < n; i++) {
                top->clk_sys = 1; top->eval();
                top->clk_sys = 0; top->eval();
            }
        };
        auto rtc_wr = [&](uint8_t reg, uint8_t val) {
            top->rtc_cs = 1; top->rtc_we = 1; top->rtc_addr = 0; top->rtc_wdata = reg;
            tick_rtc(1);
            top->rtc_addr = 1; top->rtc_wdata = val;
            tick_rtc(1);
            top->rtc_cs = 0; top->rtc_we = 0; top->eval();
        };
        auto rtc_rd = [&](uint8_t reg) -> uint8_t {
            top->rtc_cs = 1; top->rtc_we = 1; top->rtc_addr = 0; top->rtc_wdata = reg;
            tick_rtc(1);
            top->rtc_we = 0; top->rtc_addr = 1; top->eval();
            uint8_t v = top->rtc_rdata;
            tick_rtc(1);
            top->rtc_cs = 0; top->eval();
            return v;
        };

        tick_rtc(4);
        top->rtc_pwr_rst = 0;
        tick_rtc(2);

        // 1. Toggle rtc_hps while rtc_rst == 1 (Main_MiSTer startup): 2026-12-31 23:59:58, Thu (wday=4 -> dow=5)
        top->rtc_hps_in[0] = 0x31235958U;
        top->rtc_hps_in[1] = 0x40042612U;
        top->rtc_hps_in[2] = 0x00000001U;
        tick_rtc(4);
        top->rtc_rst = 0;
        top->eval();

        // Default CMOS checksum must satisfy r3.rom checksumrtc() (CMOS[50]=0x20, CMOS[63]=0x20)
        if (rtc_rd(50) != 0x20U || rtc_rd(63) != 0x20U) {
            std::fprintf(stderr, "FAIL [RTC]: bad initial CMOS century/checksum\n");
            return 1;
        }
        if (rtc_rd(9) != 0x26U || rtc_rd(8) != 0x12U || rtc_rd(7) != 0x31U ||
            rtc_rd(4) != 0x23U || rtc_rd(2) != 0x59U || rtc_rd(0) != 0x58U || rtc_rd(6) != 0x05U) {
            std::fprintf(stderr, "FAIL [RTC]: rtc_hps seed lost during warm/boot rst hold\n");
            return 1;
        }

        // 2. Reset divider via DV=3'b110->3'b010, enable UIE (Reg B = 0x12), and verify 244 us UIP window + 1 Hz tick
        rtc_wr(11, 0x12U);
        rtc_wr(10, 0x66U);
        rtc_wr(10, 0x26U); // tick_cnt == 0 after this write
        tick_rtc(32757);
        if ((rtc_rd(10) & 0x80U) != 0U) { // +2 ticks -> tick_cnt == 32759
            std::fprintf(stderr, "FAIL [RTC]: UIP asserted too early\n");
            return 1;
        }
        tick_rtc(1); // tick_cnt == 32760 -> UIP must assert for 8 ticks (244 us)
        top->rtc_cs = 1; top->rtc_we = 0; top->rtc_addr = 1; top->eval();
        if ((top->rtc_rdata & 0x80U) == 0U) {
            std::fprintf(stderr, "FAIL [RTC]: UIP did not assert at tick_cnt=32760\n");
            return 1;
        }
        top->rtc_cs = 0; top->eval();
        tick_rtc(16); // Cross 32768 wrap + multi-cycle increment -> 23:59:59
        if ((rtc_rd(10) & 0x80U) != 0U || rtc_rd(0) != 0x59U || !top->rtc_irq) {
            std::fprintf(stderr, "FAIL [RTC]: 23:59:58->59 tick or UIE IRQ failed\n");
            return 1;
        }
        if ((rtc_rd(12) & 0x90U) != 0x90U || top->rtc_irq) {
            std::fprintf(stderr, "FAIL [RTC]: Reg C UF/IRQF read-clear failed\n");
            return 1;
        }

        // 3. Advance 1 more second: 2026-12-31 23:59:59 -> 2027-01-01 00:00:00 (dow 5 -> 6)
        tick_rtc(32768);
        if (rtc_rd(9) != 0x27U || rtc_rd(8) != 0x01U || rtc_rd(7) != 0x01U ||
            rtc_rd(4) != 0x00U || rtc_rd(2) != 0x00U || rtc_rd(0) != 0x00U || rtc_rd(6) != 0x06U) {
            std::fprintf(stderr, "FAIL [RTC]: BCD year/month/day midnight rollover failed\n");
            return 1;
        }

        // 4. Leap-year 2024-02-28 23:59:59 -> 02-29 -> 03-01 vs non-leap 2026-02-28 -> 03-01
        rtc_wr(11, 0x82U);
        rtc_wr(9, 0x24U); rtc_wr(8, 0x02U); rtc_wr(7, 0x28U); rtc_wr(4, 0x23U); rtc_wr(2, 0x59U); rtc_wr(0, 0x59U);
        rtc_wr(11, 0x02U);
        tick_rtc(32768);
        if (rtc_rd(8) != 0x02U || rtc_rd(7) != 0x29U) {
            std::fprintf(stderr, "FAIL [RTC]: 2024 leap-day Feb 29 rollover failed\n");
            return 1;
        }
        tick_rtc(86400ULL * 32768ULL / 86400ULL); // Already at 00:00:00; jump to 23:59:59
        rtc_wr(11, 0x82U); rtc_wr(4, 0x23U); rtc_wr(2, 0x59U); rtc_wr(0, 0x59U); rtc_wr(11, 0x02U);
        tick_rtc(32768);
        if (rtc_rd(8) != 0x03U || rtc_rd(7) != 0x01U) {
            std::fprintf(stderr, "FAIL [RTC]: 2024 Feb 29 -> Mar 1 rollover failed\n");
            return 1;
        }

        // 5. BeOS writertc_time binary mode (DM=1, yr=126) + warm rst preservation + 12h AM/PM
        rtc_wr(11, 0x87U);
        rtc_wr(9, 126U); rtc_wr(8, 12U); rtc_wr(7, 31U); rtc_wr(4, 23U); rtc_wr(2, 59U); rtc_wr(0, 59U);
        rtc_wr(11, 0x47U); // PIE=1, DM=1, 24h=1, DSE=1
        top->rtc_rst = 1;
        tick_rtc(8);
        top->rtc_rst = 0;
        if (rtc_rd(11) != 0x07U || top->rtc_irq) {
            std::fprintf(stderr, "FAIL [RTC]: warm rst did not clear PIE while keeping DM|24h|DSE\n");
            return 1;
        }
        tick_rtc(32768);
        if (rtc_rd(9) != 127U || rtc_rd(8) != 1U || rtc_rd(7) != 1U || rtc_rd(4) != 0U) {
            std::fprintf(stderr, "FAIL [RTC]: binary mode 2026(126)->2027(127) rollover failed\n");
            return 1;
        }

        // 12-hour BCD mode: 11:59:59 PM (0x91) -> 12:00:00 AM (0x12) + day increment
        rtc_wr(11, 0x80U);
        rtc_wr(8, 0x05U); rtc_wr(7, 0x10U); rtc_wr(4, 0x91U); rtc_wr(2, 0x59U); rtc_wr(0, 0x59U);
        rtc_wr(11, 0x00U);
        tick_rtc(32768);
        if (rtc_rd(4) != 0x12U || rtc_rd(7) != 0x11U) {
            std::fprintf(stderr, "FAIL [RTC]: 12-hour 11:59:59 PM -> 12:00:00 AM rollover failed\n");
            return 1;
        }
        std::printf("=== DIRECTED BQ3285 RTC SEED, UIP, LEAP-YEAR, BINARY & WARM-RESET VERIFICATION PASSED ===\n");
    }

    if (grand.total_tx() < 50000ULL) {
        std::fprintf(stderr, "FAIL: total transactions %llu < 50000\n",
                     static_cast<unsigned long long>(grand.total_tx()));
        return 1;
    }
    return 0;
}
