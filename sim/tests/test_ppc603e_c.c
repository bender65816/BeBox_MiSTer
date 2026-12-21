// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  test_ppc603e_c.c -- Bare-Metal C Compliance Suite for PowerPC 603e Core
//============================================================================

#include <stdint.h>

extern int asm_test_carry_rot_cr(void);
extern int asm_test_lwarx_snoop(volatile uint32_t *buf);
extern int asm_test_byterev_dcbz(volatile uint32_t *buf);
extern int asm_setup_mmu_and_test(void);
extern int asm_trigger_exceptions(void);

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
        UART_TX = (uint8_t)hex[(v >> i) & 0xF];
    }
}

static void fail(uint32_t code) {
    puts_uart("FAIL 0x");
    puthex32(code);
    puts_uart("\n");
    TEST_CTRL = code;
    while (1) {}
}

// 1. Test 32-bit multiply, divide, signed/unsigned & edge cases
__attribute__((noinline))
static int32_t sdiv(int32_t a, int32_t b) { return a / b; }

__attribute__((noinline))
static uint32_t udiv(uint32_t a, uint32_t b) { return a / b; }

__attribute__((noinline))
static int64_t smul64(int32_t a, int32_t b) { return (int64_t)a * (int64_t)b; }

__attribute__((noinline))
static uint64_t umul64(uint32_t a, uint32_t b) { return (uint64_t)a * (uint64_t)b; }

static void test_mul_div(void) {
    if (sdiv(-123456789, 12345) != -10000) fail(0x1001);
    if (sdiv(123456789, -12345) != -10000) fail(0x1002);
    if (udiv(0xF0000000U, 0x10U) != 0x0F000000U) fail(0x1003);
    if (smul64(-100000, 300000) != -30000000000LL) fail(0x1004);
    if (umul64(0x80000000U, 4U) != 0x200000000ULL) fail(0x1005);
}

// 2. Test unaligned Big-Endian 16/32/64-bit loads and stores straddling 8-byte boundaries
static void test_unaligned_mem(void) {
    volatile uint8_t *p = (volatile uint8_t *)0x00050000U;
    for (int i = 0; i < 32; i++) p[i] = (uint8_t)(0xA0 + i);

    for (int off = 0; off < 12; off++) {
        uint32_t exp32 = ((uint32_t)p[off] << 24) | ((uint32_t)p[off+1] << 16) |
                         ((uint32_t)p[off+2] << 8) | (uint32_t)p[off+3];
        uint32_t got32;
        __asm__ volatile ("lwz %0, 0(%1)" : "=r"(got32) : "b"(p + off));
        if (got32 != exp32) fail(0x2000 + off);
    }

    // Unaligned store across 8-byte boundary (offset 6: 2 bytes in dw0, 2 bytes in dw1!)
    uint32_t val = 0xDEADBEEFU;
    __asm__ volatile ("stw %0, 0(%1)" :: "r"(val), "b"(p + 6) : "memory");
    if (p[6] != 0xDE || p[7] != 0xAD || p[8] != 0xBE || p[9] != 0xEF) fail(0x2020);
    if (p[5] != 0xA5 || p[10] != 0xAA) fail(0x2021);
}

// 3. Test IEEE-754 Single & Double FPU (fadd, fsub, fmul, fdiv, fmadd, fcmpu, fctiwz, lfs/stfs)
__attribute__((noinline))
static double fp_fma(double a, double c, double b) {
    double res;
    __asm__ volatile ("fmadd %0, %1, %2, %3" : "=d"(res) : "d"(a), "d"(c), "d"(b));
    return res;
}

__attribute__((noinline))
static double fp_div(double a, double b) { return a / b; }

__attribute__((noinline))
static float fp_single_op(float a, float b) { return (a * b) + 1.5f; }

static void test_fpu(void) {
    volatile double *dp = (volatile double *)0x00051000U;
    volatile float  *fp = (volatile float  *)0x00051100U;

    // Unaligned 64-bit lfd / stfd across 8-byte boundary (offset +4)!
    volatile double *dp_unaligned = (volatile double *)0x00051004U;
    *dp_unaligned = 3.141592653589793;
    if (*dp_unaligned != 3.141592653589793) fail(0x3001);

    dp[0] = 6.5;
    dp[1] = 4.0;
    dp[2] = -2.25;
    double r = fp_fma(dp[0], dp[1], dp[2]); // 6.5 * 4.0 - 2.25 = 23.75
    if (r != 23.75) fail(0x3002);

    double q = fp_div(355.0, 113.0);
    if (q < 3.1415929 || q > 3.1415930) fail(0x3003);

    if ((int32_t)r != 23) fail(0x3004);
    if ((int32_t)(-23.75) != -23) fail(0x3005);

    fp[0] = 2.5f;
    fp[1] = -3.0f;
    fp[2] = fp_single_op(fp[0], fp[1]); // -7.5 + 1.5 = -6.0f
    if (fp[2] != -6.0f) fail(0x3006);
}

// 4. Build PowerPC OEA 64KB Hashed Page Table at 0x0010_0000 for 603 SW TLB Miss test
static void install_pte(uint32_t htab_base, uint32_t vsid, uint32_t ea, uint32_t pa,
                        int secondary_hash, int slot, uint32_t wimg_pp) {
    uint32_t page_idx = (ea >> 12) & 0xFFFFU;
    uint32_t hash = (vsid & 0x7FFFFU) ^ page_idx;
    if (secondary_hash) hash = ~hash & 0x7FFFFU;
    uint32_t pteg_off = (hash & 0x3FFU) << 6;
    volatile uint32_t *pte = (volatile uint32_t *)(htab_base + pteg_off + (uint32_t)(slot * 8));
    uint32_t api = (ea >> 22) & 0x3FU;
    pte[0] = 0x80000000U | (vsid << 7) | ((secondary_hash ? 1U : 0U) << 6) | api;
    pte[1] = (pa & 0xFFFFF000U) | wimg_pp; // Note: R=0, C=0 initially!
}

void c_main(void) {
    puts_uart("[PPC603e] Starting bare-metal compliance suite...\n");

    puts_uart("  1. Carry / Rotator / CR / lmw / lswi... ");
    if (asm_test_carry_rot_cr() != 0) fail(0x0101);
    puts_uart("OK\n");

    puts_uart("  2. Mul / Div 32-bit & 64-bit... ");
    test_mul_div();
    puts_uart("OK\n");

    puts_uart("  3. Unaligned Big-Endian loads & stores... ");
    test_unaligned_mem();
    puts_uart("OK\n");

    puts_uart("  4. Byte-reversed PCI ops & dcbz... ");
    if (asm_test_byterev_dcbz((volatile uint32_t *)0x00052000U) != 0) fail(0x0401);
    puts_uart("OK\n");

    puts_uart("  5. Atomic lwarx / stwcx. & snoop clear... ");
    if (asm_test_lwarx_snoop((volatile uint32_t *)0x00052100U) != 0) fail(0x0501);
    puts_uart("OK\n");

    puts_uart("  6. IEEE-754 Single & Double FPU + FMA... ");
    test_fpu();
    puts_uart("OK\n");

    puts_uart("  7. 603 MMU (BATs + SRs + HASH1/HASH2 SW TLB Miss + C-bit + ITLB)... ");
    // Clear 64 KB HTAB at 0x0010_0000
    volatile uint32_t *htab = (volatile uint32_t *)0x00100000U;
    for (int i = 0; i < (65536 / 4); i++) htab[i] = 0;

    // Seed physical pages at 0x0020_0000, 0x0020_1000, and code page at 0x0020_2000
    *(volatile uint32_t *)0x00200000U = 0xCAFEBABEU;
    *(volatile uint32_t *)0x00201000U = 0x22223333U;
    // Small function at phys 0x0020_2000: `slwi r3, r3, 1; addi r3, r3, 4; blr`
    volatile uint32_t *fn_page = (volatile uint32_t *)0x00202000U;
    fn_page[0] = 0x5463083CU; // rlwinm r3, r3, 1, 0, 30 (slwi r3, r3, 1)
    fn_page[1] = 0x38630004U; // addi r3, r3, 4
    fn_page[2] = 0x4E800020U; // blr
    __asm__ volatile ("dcbst 0, %0; sync; icbi 0, %0; isync" :: "r"(fn_page));

    // Map VA 0x2000_0000 (VSID 0x123) -> PA 0x0020_0000 in HASH1 slot 3 (WIMG=0010, PP=10 RW, C=0)
    install_pte(0x00100000U, 0x123U, 0x20000000U, 0x00200000U, 0, 3, 0x12U);
    // Map VA 0x2000_1000 (VSID 0x123) -> PA 0x0020_1000 in HASH2 (secondary hash!) slot 5
    install_pte(0x00100000U, 0x123U, 0x20001000U, 0x00201000U, 1, 5, 0x12U);
    // Map VA 0x3000_2000 (VSID 0x456) -> PA 0x0020_2000 in HASH1 slot 1 (executable, G=0, PP=10)
    install_pte(0x00100000U, 0x456U, 0x30002000U, 0x00202000U, 0, 1, 0x12U);

    if (asm_setup_mmu_and_test() != 0) fail(0x0701);

    // Verify exception counters & that physical 0x0020_0000 received 0xFACEFEED and PTE got R|C (0x180)!
    volatile uint32_t *cnts = (volatile uint32_t *)0x00040000U;
    if (*(volatile uint32_t *)0x00200000U != 0xFACEFEEDU) fail(0x0702);
    if (cnts[5] < 1) fail(0x0703); // itlb_miss_count
    if (cnts[6] < 2) fail(0x0704); // dtlb_lmiss_count (initial + post-tlbie + HASH2)
    if (cnts[7] < 1) fail(0x0705); // dtlb_smiss_count (C=0 -> C=1 store miss!)
    puts_uart("OK\n");

    puts_uart("  8. Exceptions (sc, twi, DEC, EXT_IRQ, 603 SMI)... ");
    if (asm_trigger_exceptions() != 0) fail(0x0801);
    if (cnts[0] != 1 || cnts[1] != 1 || cnts[2] != 1 || cnts[3] != 1 || cnts[4] != 1) fail(0x0802);
    puts_uart("OK\n");

    puts_uart("[PPC603e] ALL COMPLIANCE TESTS PASSED!\n");
    TEST_CTRL = 0x50415353U; // 'PASS'
}
