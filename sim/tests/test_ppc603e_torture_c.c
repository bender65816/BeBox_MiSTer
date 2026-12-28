// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  test_ppc603e_torture_c.c -- Bare-Metal PowerPC 603e Torture Suite (C)
//============================================================================

#include <stdint.h>

extern uint32_t asm_test_pipeline_hazards(volatile uint32_t *buf);
extern uint32_t asm_test_cr_xer_ctrl_hazards(void);
extern uint32_t asm_test_btb_torture(uint32_t expected_jt_acc);
extern uint32_t asm_test_update_forms(volatile uint32_t *buf);
extern uint32_t asm_test_iabr_and_smc(void);
extern uint32_t asm_test_twi_srr1(void);
extern uint32_t asm_test_timebase_sprs(void);
extern void asm_enable_mmu(void);
extern uint32_t asm_test_update_fault_rollback(uint32_t va_page0, uint32_t va_page1);
extern uint32_t asm_test_mapped_dcbf_and_smc(uint32_t va_rw, uint32_t va_code);

#define UART_TX    (*(volatile uint8_t  *)0x80000388U)
#define TEST_CTRL  (*(volatile uint32_t *)0x7FFF0000U)

static void puts_uart(const char *s) {
    while (*s) {
        UART_TX = (uint8_t)(*s++);
    }
}

static void puthex32(uint32_t v) {
    static const char hex[] = "0123456789ABCDEF";
    for (int i = 28; i >= 0; i -= 4) {
        UART_TX = (uint8_t)hex[(v >> i) & 0xFU];
    }
}

static void fail(uint32_t code) {
    puts_uart("FAIL 0x");
    puthex32(code);
    puts_uart("\n");
    TEST_CTRL = code;
    while (1) {}
}

// Expected accumulator for asm_test_btb_torture indirect jump table
static uint32_t expected_btb_jtab_acc(void) {
    uint32_t acc = 0x1234U;
    for (uint32_t i = 0; i < 40U; i++) {
        switch (i & 3U) {
            case 0: acc += 11U; break;
            case 1: acc ^= 0x1357U; break;
            case 2: acc *= 3U; break;
            case 3: acc -= 5U; break;
        }
    }
    return acc;
}

// C-level store-to-load aliasing & adjacent-byte cache-line stress
static void test_c_forwarding_and_aliasing(void) {
    volatile uint8_t  *b = (volatile uint8_t  *)0x00052000U;
    volatile uint16_t *h = (volatile uint16_t *)0x00052000U;
    volatile uint32_t *w = (volatile uint32_t *)0x00052000U;

    for (uint32_t iter = 0; iter < 16U; iter++) {
        uint32_t pat = 0xA5005A00U ^ (iter * 0x01010101U);
        w[0] = pat;
        w[1] = ~pat;
        uint32_t r0 = w[0];
        uint32_t r1 = w[1];
        if (r0 != pat || r1 != ~pat) fail(0x2101U);

        // Overwrite inner halfword and byte, then read full word back-to-back
        h[1] = (uint16_t)(0x1200U + iter);
        b[0] = (uint8_t)(0xF0U ^ iter);
        uint32_t exp = (((uint32_t)(uint8_t)(0xF0U ^ iter)) << 24) |
                       (pat & 0x00FF0000U) |
                       ((uint32_t)(uint16_t)(0x1200U + iter));
        if (w[0] != exp) fail(0x2102U);

        // Unaligned 32-bit write across 8-byte boundary (+5) + immediate readback
        uint32_t uval = 0xCAFE0000U | (iter * 0x111U);
        __asm__ volatile ("stw %0, 5(%1)" :: "r"(uval), "b"(b) : "memory");
        uint32_t ugot = 0;
        __asm__ volatile ("lwz %0, 5(%1)" : "=r"(ugot) : "b"(b));
        if (ugot != uval) fail(0x2103U);
        if (b[5] != (uint8_t)(uval >> 24) || b[8] != (uint8_t)uval) fail(0x2104U);
    }
}

static void install_pte(uint32_t htab_base, uint32_t vsid, uint32_t ea, uint32_t pa,
                        int secondary_hash, int slot, uint32_t wimg_c_pp) {
    uint32_t page_idx = (ea >> 12) & 0xFFFFU;
    uint32_t hash = (vsid & 0x7FFFFU) ^ page_idx;
    if (secondary_hash) hash = ~hash & 0x7FFFFU;
    uint32_t pteg_off = (hash & 0x3FFU) << 6;
    volatile uint32_t *pte = (volatile uint32_t *)(htab_base + pteg_off + (uint32_t)(slot * 8));
    uint32_t api = (ea >> 22) & 0x3FU;
    pte[0] = 0x80000000U | (vsid << 7) | ((secondary_hash ? 1U : 0U) << 6) | api;
    pte[1] = (pa & 0xFFFFF000U) | wimg_c_pp;
}

void c_main(void) {
    uint32_t rc;
    puts_uart("[PPC603e TORTURE] Starting adversarial suite...\n");

    puts_uart("  1. Back-to-back GPR / LSU pipeline forwarding hazards... ");
    rc = asm_test_pipeline_hazards((volatile uint32_t *)0x00050000U);
    if (rc != 0U) fail(rc);
    test_c_forwarding_and_aliasing();
    puts_uart("OK\n");

    puts_uart("  2. CR / XER / LR / CTR forwarding hazards... ");
    rc = asm_test_cr_xer_ctrl_hazards();
    if (rc != 0U) fail(rc);
    puts_uart("OK\n");

    puts_uart("  3. BTB / branch mispredict / jump-table torture... ");
    rc = asm_test_btb_torture(expected_btb_jtab_acc());
    if (rc != 0U) fail(rc);
    puts_uart("OK\n");

    puts_uart("  4. Update-form load/store chains (GPR & FPR)... ");
    rc = asm_test_update_forms((volatile uint32_t *)0x00051000U);
    if (rc != 0U) fail(rc);
    puts_uart("OK\n");

    puts_uart("  5. IABR scratch pointer + breakpoint & SMC (real mode)... ");
    rc = asm_test_iabr_and_smc();
    if (rc != 0U) fail(rc);
    puts_uart("OK\n");

    puts_uart("  6. twi EXC_PROGRAM SRR1[18:16] & Timebase SPRs (268/269/284/285)... ");
    rc = asm_test_twi_srr1();
    if (rc != 0U) fail(rc);
    rc = asm_test_timebase_sprs();
    if (rc != 0U) fail(rc);
    puts_uart("OK\n");

    puts_uart("  7. MMU setup + page-crossing lwzu/stwu rollback + dcbf... ");
    volatile uint32_t *htab = (volatile uint32_t *)0x00100000U;
    for (int i = 0; i < (65536 / 4); i++) htab[i] = 0U;

    // Seed physical pages for page-crossing update-form fault rollback:
    //   VA 0x20010000 -> PA 0x00210000 (page 0)
    //   VA 0x20011000 -> PA 0x00211000 (page 1)
    volatile uint8_t *p0 = (volatile uint8_t *)0x00210000U;
    volatile uint8_t *p1 = (volatile uint8_t *)0x00211000U;
    p0[0xFFD] = 0x55U;
    p0[0xFFE] = 0xAAU;
    p0[0xFFF] = 0xBBU;
    p1[0x000] = 0xCCU;
    p1[0x001] = 0xDDU;
    p1[0x002] = 0x66U;

    // Seed code page at PA 0x00202000 (VA 0x30002000): li r3, 0x1234; blr
    volatile uint32_t *fn_page = (volatile uint32_t *)0x00202000U;
    fn_page[0] = 0x38601234U;
    fn_page[1] = 0x4E800020U;
    __asm__ volatile ("dcbst 0, %0; sync; icbi 0, %0; isync" :: "r"(fn_page));

    // Seed read-only page at PA 0x00220000 (VA 0x20020000)
    *(volatile uint32_t *)0x00220000U = 0x13572468U;

    // Map VA 0x20000000 (VSID 0x123) -> PA 0x00200000 (WIMG=0010, C=1, PP=10 RW -> 0x92)
    install_pte(0x00100000U, 0x123U, 0x20000000U, 0x00200000U, 0, 0, 0x92U);
    // Map VA 0x20010000 / 0x20011000 (VSID 0x123) -> PA 0x00210000 / 0x00211000 (C=0, PP=10 -> 0x12)
    install_pte(0x00100000U, 0x123U, 0x20010000U, 0x00210000U, 0, 1, 0x12U);
    install_pte(0x00100000U, 0x123U, 0x20011000U, 0x00211000U, 0, 2, 0x12U);
    // Map VA 0x20020000 (VSID 0x123) -> PA 0x00220000 (WIMG=0010, C=1, PP=11 RO -> 0x93)
    install_pte(0x00100000U, 0x123U, 0x20020000U, 0x00220000U, 0, 3, 0x93U);
    // Map VA 0x30002000 (VSID 0x456) -> PA 0x00202000 (WIMG=0010, C=1, PP=10 RW -> 0x92)
    install_pte(0x00100000U, 0x456U, 0x30002000U, 0x00202000U, 0, 0, 0x92U);

    asm_enable_mmu();

    rc = asm_test_update_fault_rollback(0x20010000U, 0x20011000U);
    if (rc != 0U) fail(rc);

    rc = asm_test_mapped_dcbf_and_smc(0x20000000U, 0x30002000U);
    if (rc != 0U) fail(rc);

    // Read-only mapped page load must succeed cleanly
    if (*(volatile uint32_t *)0x20020000U != 0x13572468U) fail(0x2201U);

#ifdef TEST_DCBF_RO_PAGE
    // Baseline 7fc10a6 encodes dcbf with lsu_is_dcbi=1 (d_mmu_wr=1), causing DSI on PP=11 RO pages;
    // fixed core treats dcbf as read for translation/protection (MPC603EUM/AD).
    __asm__ volatile ("dcbf 0, %0; sync" :: "r"((const void *)0x20020000U));
#endif

    volatile uint32_t *cnts = (volatile uint32_t *)0x00040000U;
    if (cnts[0] != 1U) fail(0x2300U); // syscall_count
    if (cnts[1] != 3U) fail(0x2301U); // program_trap_count (1 twi + 2 user mfspr 284/285)
    if (cnts[5] <  1U) fail(0x2302U); // itlb_miss_count
    if (cnts[6] <  2U) fail(0x2303U); // dtlb_lmiss_count
    if (cnts[7] <  2U) fail(0x2304U); // dtlb_smiss_count
    if (cnts[8] != 2U) fail(0x2305U); // iabr_count (1 real-mode + 1 translated)
    puts_uart("OK\n");

    puts_uart("[PPC603e TORTURE] ALL TORTURE TESTS PASSED!\n");
    TEST_CTRL = 0x50415353U;
}
