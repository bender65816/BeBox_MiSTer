/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (c) 2026 bender */
/* bench_start.S -- Bare-metal startup and assembly kernels for PPC603e bench
 * References: Motorola MPC603EUM/AD, MPEFPC32B/AD */

#define SPR_XER   1
#define SPR_DEC   22
#define SPR_HID0  1008

    .section .text.reset, "ax"
    .globl _reset_entry
_reset_entry:
    /* Disarm Decrementer */
    li      0, -1
    mtspr   SPR_DEC, 0

    /* Flash-invalidate and enable L1 I-Cache and D-Cache in HID0 */
    li      3, 0x0C00          /* ICFI | DCFI */
    mtspr   SPR_HID0, 3
    isync
    li      3, 0
    ori     3, 3, 0xC000       /* ICE | DCE */
    mtspr   SPR_HID0, 3
    sync
    isync

    /* Enable MSR[FP | RI] with IR=0, DR=0 (RAM 0x00000000..0x3FFFFFFF cacheable) */
    li      3, 0x2002
    mtmsr   3
    isync

    /* Stack in cacheable RAM at 0x00040000 (grows downward) */
    lis     1, 0x0004

    /* Zero 32 KB benchmark workspace (0x00040000..0x00047FFF) */
    lis     3, 0x0004
    li      4, (0x8000 / 4)
    mtctr   4
    li      0, 0
1:
    stw     0, 0(3)
    addi    3, 3, 4
    bdnz    1b

    bl      c_main
2:
    b       2b

/* Kernel 2: multi-word stmw/lmw prologue/epilogue loop across r14..r31 */
    .text
    .globl bench_lmw_stmw_loop
bench_lmw_stmw_loop:
    stwu    1, -96(1)
    stmw    14, 16(1)

    /* Seed r14..r31 with deterministic non-trivial patterns */
    lis     14, 0x1020
    ori     14, 14, 0x3040
    lis     5, 0x0101
    ori     5, 5, 0x0101
    add     15, 14, 5
    add     16, 15, 5
    add     17, 16, 5
    add     18, 17, 5
    add     19, 18, 5
    add     20, 19, 5
    add     21, 20, 5
    add     22, 21, 5
    add     23, 22, 5
    add     24, 23, 5
    add     25, 24, 5
    add     26, 25, 5
    add     27, 26, 5
    add     28, 27, 5
    add     29, 28, 5
    add     30, 29, 5
    add     31, 30, 5

    mtctr   4
1:
    stmw    14, 0(3)           /* Save 18 GPRs (72 bytes) */
    li      14, 0
    li      20, 0
    li      26, 0
    li      31, 0
    lmw     14, 0(3)           /* Restore 18 GPRs (72 bytes) */
    addi    14, 14, 1
    add     22, 22, 14
    xor     31, 31, 22
    bdnz    1b

    /* Fold all 18 restored registers into return checksum in r3 */
    mr      3, 14
    xor     3, 3, 15
    add     3, 3, 16
    xor     3, 3, 17
    add     3, 3, 18
    xor     3, 3, 19
    add     3, 3, 20
    xor     3, 3, 21
    add     3, 3, 22
    xor     3, 3, 23
    add     3, 3, 24
    xor     3, 3, 25
    add     3, 3, 26
    xor     3, 3, 27
    add     3, 3, 28
    xor     3, 3, 29
    add     3, 3, 30
    xor     3, 3, 31

    lmw     14, 16(1)
    addi    1, 1, 96
    blr

/* Strict ALU corner assertions: sraw/srawi XER[CA] and wrap-around rotates */
    .globl asm_test_sraw_rot_corners
asm_test_sraw_rot_corners:
    /* --- srawi negative sticky carry (MPEFPC32B/AD) --- */

    /* 1. -3 >> 1 = -2, shifted-out bit 1 -> CA=1 */
    li      3, -3
    srawi   4, 3, 1
    cmpwi   4, -2
    bne     fail_a001
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    beq     fail_a002

    /* 2. -4 >> 2 = -1, shifted-out bits 00 -> CA=0 (must clear prior CA=1) */
    li      3, -4
    srawi   4, 3, 2
    cmpwi   4, -1
    bne     fail_a003
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    bne     fail_a004

    /* 3. Set CA=1 then srawi -1 by SH=0 -> -1, CA=0 */
    li      3, -1
    srawi   4, 3, 1
    srawi   4, 3, 0
    cmpwi   4, -1
    bne     fail_a005
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    bne     fail_a006

    /* 4. Positive +7 >> 1 = 3 -> CA=0 */
    li      3, -1
    srawi   4, 3, 1            /* Prime CA=1 */
    li      3, 7
    srawi   4, 3, 1
    cmpwi   4, 3
    bne     fail_a007
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    bne     fail_a008

    /* 5. 0x80000000 >> 31 = -1, all 31 shifted-out bits are 0 -> CA=0 */
    lis     3, 0x8000
    srawi   4, 3, 31
    cmpwi   4, -1
    bne     fail_a009
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    bne     fail_a00a

    /* 6. 0x80000001 >> 31 = -1, shifted-out bit 0 is 1 -> CA=1 */
    lis     3, 0x8000
    ori     3, 3, 1
    srawi   4, 3, 31
    cmpwi   4, -1
    bne     fail_a00b
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    beq     fail_a00c

    /* --- sraw register shift negative sticky carry --- */

    /* 7. sraw(-3, 1) -> -2, CA=1 */
    li      3, -3
    li      6, 1
    sraw    4, 3, 6
    cmpwi   4, -2
    bne     fail_a00d
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    beq     fail_a00e

    /* 8. sraw(-4, 2) -> -1, CA=0 */
    li      3, -4
    li      6, 2
    sraw    4, 3, 6
    cmpwi   4, -1
    bne     fail_a00f
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    bne     fail_a010

    /* 9. sraw(0x80000000, 31) -> -1, CA=0 */
    lis     3, 0x8000
    li      6, 31
    sraw    4, 3, 6
    cmpwi   4, -1
    bne     fail_a011
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    bne     fail_a012

    /* 10. sraw(0x80000000, 32) -> -1, CA=1 (bit 5 of rB = 1 shifts sign out) */
    lis     3, 0x8000
    li      6, 32
    sraw    4, 3, 6
    cmpwi   4, -1
    bne     fail_a013
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    beq     fail_a014

    /* 11. sraw(0x7FFFFFFF, 32) -> 0, CA=0 */
    lis     3, 0x7FFF
    ori     3, 3, 0xFFFF
    li      6, 32
    sraw    4, 3, 6
    cmpwi   4, 0
    bne     fail_a015
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    bne     fail_a016

    /* 12. sraw(-1, 63) -> -1, CA=1; sraw(-1, 64) -> -1, CA=0 (uses rB[26:31]) */
    li      3, -1
    li      6, 63
    sraw    4, 3, 6
    cmpwi   4, -1
    bne     fail_a017
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    beq     fail_a018

    li      6, 64
    sraw    4, 3, 6
    cmpwi   4, -1
    bne     fail_a019
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    bne     fail_a01a

    /* --- rlwinm / rlwimi / rlwnm wrap-around masks (MB > ME) --- */

    /* 13. rlwinm SH=4, MB=28, ME=3 (mask=0xF000000F) */
    lis     3, 0x1234
    ori     3, 3, 0x5678
    rlwinm  4, 3, 4, 28, 3
    lis     5, 0x2000
    ori     5, 5, 0x0001
    cmplw   4, 5
    bne     fail_a020

    /* 14. rlwinm SH=16, MB=24, ME=7 (mask=0xFF0000FF) */
    lis     3, 0xAABB
    ori     3, 3, 0xCCDD
    rlwinm  4, 3, 16, 24, 7
    lis     5, 0xCC00
    ori     5, 5, 0x00BB
    cmplw   4, 5
    bne     fail_a021

    /* 15. rlwinm SH=1, MB=31, ME=0 (mask=0x80000001) */
    lis     3, 0xC000
    ori     3, 3, 0x0003
    rlwinm  4, 3, 1, 31, 0
    lis     5, 0x8000
    ori     5, 5, 0x0001
    cmplw   4, 5
    bne     fail_a022

    /* 16. rlwimi wrap-around MB=24, ME=7 (mask=0xFF0000FF, ~mask=0x00FFFF00) */
    lis     4, 0x0055
    ori     4, 4, 0xAA00
    lis     3, 0xDEAD
    ori     3, 3, 0xBEEF
    rlwimi  4, 3, 8, 24, 7     /* rotl=0xADBEEFDE -> 0xAD55AADE */
    lis     5, 0xAD55
    ori     5, 5, 0xAADE
    cmplw   4, 5
    bne     fail_a023

    /* 17. rlwimi wrap-around MB=28, ME=3 (mask=0xF000000F) */
    lis     4, 0x1234
    ori     4, 4, 0x5678
    lis     3, 0xF000
    ori     3, 3, 0x000A
    rlwimi  4, 3, 0, 28, 3     /* -> 0xF234567A */
    lis     5, 0xF234
    ori     5, 5, 0x567A
    cmplw   4, 5
    bne     fail_a024

    /* 18. rlwnm wrap-around rB=12, MB=24, ME=7 (mask=0xFF0000FF) */
    lis     3, 0x1234
    ori     3, 3, 0x5678
    li      6, 12
    rlwnm   4, 3, 6, 24, 7     /* rotl=0x45678123 -> 0x45000023 */
    lis     5, 0x4500
    ori     5, 5, 0x0023
    cmplw   4, 5
    bne     fail_a025

    /* 19. rlwnm. wrap-around rB=36 (mod 32 = 4), MB=28, ME=3 (mask=0xF000000F), check CR0[LT] */
    lis     3, 0x89AB
    ori     3, 3, 0xCDEF
    li      6, 36
    rlwnm.  4, 3, 6, 28, 3     /* rotl=0x9ABCDEF8 -> 0x90000008 (< 0 signed!) */
    bge     fail_a026
    lis     5, 0x9000
    ori     5, 5, 0x0008
    cmplw   4, 5
    bne     fail_a027

    li      3, 0
    blr

fail_a001: li 3, 0x4001; blr
fail_a002: li 3, 0x4002; blr
fail_a003: li 3, 0x4003; blr
fail_a004: li 3, 0x4004; blr
fail_a005: li 3, 0x4005; blr
fail_a006: li 3, 0x4006; blr
fail_a007: li 3, 0x4007; blr
fail_a008: li 3, 0x4008; blr
fail_a009: li 3, 0x4009; blr
fail_a00a: li 3, 0x400A; blr
fail_a00b: li 3, 0x400B; blr
fail_a00c: li 3, 0x400C; blr
fail_a00d: li 3, 0x400D; blr
fail_a00e: li 3, 0x400E; blr
fail_a00f: li 3, 0x400F; blr
fail_a010: li 3, 0x4010; blr
fail_a011: li 3, 0x4011; blr
fail_a012: li 3, 0x4012; blr
fail_a013: li 3, 0x4013; blr
fail_a014: li 3, 0x4014; blr
fail_a015: li 3, 0x4015; blr
fail_a016: li 3, 0x4016; blr
fail_a017: li 3, 0x4017; blr
fail_a018: li 3, 0x4018; blr
fail_a019: li 3, 0x4019; blr
fail_a01a: li 3, 0x401A; blr
fail_a020: li 3, 0x4020; blr
fail_a021: li 3, 0x4021; blr
fail_a022: li 3, 0x4022; blr
fail_a023: li 3, 0x4023; blr
fail_a024: li 3, 0x4024; blr
fail_a025: li 3, 0x4025; blr
fail_a026: li 3, 0x4026; blr
fail_a027: li 3, 0x4027; blr
