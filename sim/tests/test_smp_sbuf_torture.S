/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (c) 2026 bender */
/*
 * test_smp_sbuf_torture.S -- Dual-CPU SMP Store-Buffer, Snoop & I$ Broadcast Torture
 * References: MPC603EUM/AD, MPC105UM/AD, BeBox Hardware Reference
 */

#define SPR_DEC   22
#define SPR_HID0  1008

/* Shared coherent DRAM workspace at 0x00010000 (16 MB Bank 0 enabled) */
#define SHM_BASE      0x0001
/* Cache line 0 (0x00010000): shared atomic counter + same-line per-CPU words */
#define OFF_ATOM_CNT  0x0000
#define OFF_C0_LINE0  0x0004
#define OFF_C1_LINE0  0x0008
#define OFF_C0_DW1    0x000C
#define OFF_C1_DW2    0x0010
/* Cache line 1 (0x00010020): adjacent line vars + phase 1 barriers */
#define OFF_C0_ADJ    0x0020
#define OFF_C1_ADJ    0x0024
#define OFF_C0_P1DONE 0x0028
#define OFF_C1_P1DONE 0x002C
/* Cache line 2 (0x00010040): boot handshake & phase 3 patch barriers */
#define OFF_C1_READY  0x0040
#define OFF_PATCH_STG 0x0044
#define OFF_C0_P2DONE 0x0048
#define OFF_C1_P2DONE 0x004C

/*
 * Ring A (CPU0 -> CPU1):
 *   cons_tail @ +0x0120, 16 x 16B slots @ +0x0200
 * Ring B (CPU1 -> CPU0):
 *   cons_tail @ +0x0160, 16 x 16B slots @ +0x0300
 * Slot layout (16B, 2 slots share one 32B cache line):
 *   +0x00 payload0, +0x04 payload1, +0x08 payload2, +0x0C seq_flag
 * Consumer polls slot.seq_flag directly to exercise peer L1 D$ snoop invalidation.
 */
#define OFF_RA_TAIL   0x0120
#define OFF_RB_TAIL   0x0160
#define OFF_RA_SLOTS  0x0200
#define OFF_RB_SLOTS  0x0300

#define ATOMIC_ITERS  500
#define RING_MSGS     200
#define PATCH_ADDR_HI 0x0002
#define PATCH_ADDR_LO 0x0400

    .section .text.reset, "ax"
    .globl _reset_entry
_reset_entry:
    li      0, -1
    mtspr   SPR_DEC, 0

    /* Check MPC105 PICR1 (0xA8) bit 15 CF_MP_ID: 0 = CPU0, 1 = CPU1 */
    lis     10, 0x8000
    ori     11, 10, 0x0CF8
    ori     12, 10, 0x0CFC
    lis     3, 0x8000
    ori     3, 3, 0x00A8
    stwbrx  3, 0, 11
    sync
    lwbrx   4, 0, 12
    andi.   5, 4, 0x8000
    bne     _cpu1_entry

/*----------------------------------------------------------------------------
 * CPU 0 Initialization
 *--------------------------------------------------------------------------*/
_cpu0_entry:
    /* Verify BeBox Glue WHO_AM_I (0x7FFFF3F0 bit 25) == 0 */
    lis     6, 0x7FFF
    ori     6, 6, 0xF000
    lwz     7, 0x3F0(6)
    andis.  7, 7, 0x0200
    bne     _fail_c0_whoami

    /* Enable MPC105 DRAM Bank 0 (0..16 MB) + MCCR1[MEMGO] */
    lis     3, 0x8000
    ori     3, 3, 0x0080
    stwbrx  3, 0, 11
    li      4, 0x00
    stb     4, 0(12)

    lis     3, 0x8000
    ori     3, 3, 0x0090
    stwbrx  3, 0, 11
    li      4, 0x0F
    stb     4, 0(12)

    lis     3, 0x8000
    ori     3, 3, 0x00A0
    stwbrx  3, 0, 11
    li      4, 0x01
    stb     4, 0(12)

    lis     3, 0x8000
    ori     3, 3, 0x00F0
    stwbrx  3, 0, 11
    lwbrx   4, 0, 12
    oris    4, 4, 0x0008
    stwbrx  4, 0, 12
    sync

    /* Flash-invalidate and enable CPU 0 L1 I$ + D$ */
    li      3, 0x0C00
    mtspr   SPR_HID0, 3
    isync
    li      3, 0
    ori     3, 3, 0xC000
    mtspr   SPR_HID0, 3
    sync
    isync

    li      3, 0x2002          /* MSR[FP|RI], IP=0 */
    mtmsr   3
    isync

    /* Zero shared workspace 0x00010000..0x00010FFF */
    lis     20, SHM_BASE
    mr      3, 20
    li      4, (0x1000 / 4)
    mtctr   4
    li      0, 0
1:  stw     0, 0(3)
    addi    3, 3, 4
    bdnz    1b

    /* Seed initial code at 0x00020400: li r3, 0x1111; blr */
    lis     24, PATCH_ADDR_HI
    ori     24, 24, PATCH_ADDR_LO
    lis     3, 0x3860
    ori     3, 3, 0x1111
    lis     4, 0x4E80
    ori     4, 4, 0x0020
    stw     3, 0(24)
    stw     4, 4(24)
    dcbst   0, 24
    sync
    icbi    0, 24
    sync
    isync

    /* Release CPU 1 from HRESET (0x7FFFF4F0 = 0xA0000000) */
    lis     3, 0xA000
    stw     3, 0x4F0(6)
    sync

    /* Wait for CPU 1 ready */
2:  lwz     3, OFF_C1_READY(20)
    cmpwi   3, 1
    bne     2b

/*----------------------------------------------------------------------------
 * CPU 0 -- Test 1: Contended lwarx/stwcx. + Same-Line & Adj-Line Stores
 *--------------------------------------------------------------------------*/
    li      21, ATOMIC_ITERS
    li      22, 0
_c0_t1_loop:
1:  lwarx   4, 0, 20
    addi    4, 4, 1
    stwcx.  4, 0, 20
    bne-    1b

    /* Interleaved cacheable stores into same 32B cache line & adjacent line */
    addi    22, 22, 3
    stw     22, OFF_C0_LINE0(20)
    xori    5, 22, 0x5555
    stw     5, OFF_C0_DW1(20)
    addi    6, 22, 0x100
    stw     6, OFF_C0_ADJ(20)
    lwz     7, OFF_C0_LINE0(20)
    cmplw   7, 22
    bne     _fail_c0_t1_self

    addic.  21, 21, -1
    bne     _c0_t1_loop

    sync
    li      3, 1
    stw     3, OFF_C0_P1DONE(20)
    sync

    /* Wait for CPU 1 phase 1 completion */
2:  lwz     3, OFF_C1_P1DONE(20)
    cmpwi   3, 1
    bne     2b
    sync

    /* Verify exact atomic_counter == 1000 and all same/adj cache line words */
    lwz     4, OFF_ATOM_CNT(20)
    cmpwi   4, (ATOMIC_ITERS * 2)
    bne     _fail_c0_t1_cnt
    lwz     4, OFF_C0_LINE0(20)
    cmpwi   4, (ATOMIC_ITERS * 3)
    bne     _fail_c0_t1_line
    lwz     4, OFF_C1_LINE0(20)
    cmpwi   4, (ATOMIC_ITERS * 5)
    bne     _fail_c0_t1_line
    lwz     4, OFF_C0_DW1(20)
    cmplwi  4, ((ATOMIC_ITERS * 3) ^ 0x5555)
    bne     _fail_c0_t1_line
    lwz     4, OFF_C1_DW2(20)
    cmplwi  4, ((ATOMIC_ITERS * 5) ^ 0xAAAA)
    bne     _fail_c0_t1_line
    lwz     4, OFF_C0_ADJ(20)
    cmpwi   4, (ATOMIC_ITERS * 3 + 0x100)
    bne     _fail_c0_t1_adj
    lwz     4, OFF_C1_ADJ(20)
    cmpwi   4, (ATOMIC_ITERS * 5 + 0x200)
    bne     _fail_c0_t1_adj

/*----------------------------------------------------------------------------
 * CPU 0 -- Test 2: Full-Duplex Producer/Consumer Rings (200 msgs each way)
 *   CPU0 produces seq 1..200 on Ring A, simultaneously consumes Ring B.
 *   r21 = prod_seq (1..200), r22 = cons_seq (1..200)
 *--------------------------------------------------------------------------*/
    li      21, 1
    li      22, 1
_c0_t2_loop:
    cmpwi   21, RING_MSGS
    bgt     _c0_t2_try_cons
    addi    4, 21, -1
    lwz     5, OFF_RA_TAIL(20)
    subf    6, 5, 4
    cmpwi   6, 16
    bge     _c0_t2_try_cons

    rlwinm  7, 4, 4, 24, 27    /* (idx & 15) * 16 */
    addi    8, 20, OFF_RA_SLOTS
    add     8, 8, 7

    mulli   9, 21, 0x101
    lis     10, 0xA500
    xor     10, 10, 9
    not     11, 21
    mulli   12, 21, 0x1337
    stw     10, 0(8)
    stw     11, 4(8)
    stw     12, 8(8)
    andi.   0, 21, 1
    beq     1f
    sync
    b       2f
1:  eieio
2:  stw     21, 12(8)          /* Publish seq_flag in same cache line */
    addi    21, 21, 1

_c0_t2_try_cons:
    cmpwi   22, RING_MSGS
    bgt     _c0_t2_next
    addi    4, 22, -1
    rlwinm  7, 4, 4, 24, 27
    addi    8, 20, OFF_RB_SLOTS
    add     8, 8, 7
    lwz     6, 12(8)           /* Poll slot seq_flag directly */
    cmplw   6, 22
    bne     _c0_t2_next
    isync

    lwz     9, 0(8)
    lwz     10, 4(8)
    lwz     11, 8(8)

    mulli   12, 22, 0x203
    lis     3, 0x5A00
    xor     3, 3, 12
    cmplw   9, 3
    bne     _fail_c0_t2_pay0
    not     3, 22
    cmplw   10, 3
    bne     _fail_c0_t2_pay1
    mulli   3, 22, 0x2468
    cmplw   11, 3
    bne     _fail_c0_t2_pay2

    sync
    stw     22, OFF_RB_TAIL(20)
    addi    22, 22, 1

_c0_t2_next:
    cmpwi   21, RING_MSGS
    ble     _c0_t2_loop
    cmpwi   22, RING_MSGS
    ble     _c0_t2_loop

    sync
    li      3, 1
    stw     3, OFF_C0_P2DONE(20)
    sync
3:  lwz     3, OFF_C1_P2DONE(20)
    cmpwi   3, 1
    bne     3b

/*----------------------------------------------------------------------------
 * CPU 0 -- Test 3: Cross-CPU Dynamic Code Patch
 *--------------------------------------------------------------------------*/
    li      3, 1
    stw     3, OFF_PATCH_STG(20)
    sync
4:  lwz     3, OFF_PATCH_STG(20)
    cmpwi   3, 2
    bne     4b

    /* CPU0 patches 0x00020400 -> lis r3, 0xBEEF; ori r3, r3, 0xCAFE; addi r3, r3, 1; blr */
    lis     3, 0x3C60
    ori     3, 3, 0xBEEF
    lis     4, 0x6063
    ori     4, 4, 0xCAFE
    lis     5, 0x3863
    ori     5, 5, 0x0001
    lis     6, 0x4E80
    ori     6, 6, 0x0020
    stw     3, 0(24)
    stw     4, 4(24)
    stw     5, 8(24)
    stw     6, 12(24)
    dcbst   0, 24
    sync
    icbi    0, 24
    sync

    li      3, 3
    stw     3, OFF_PATCH_STG(20)
    sync

5:  lwz     3, OFF_PATCH_STG(20)
    cmpwi   3, 4
    bne     5b
    isync
    mtctr   24
    bctrl
    lis     4, 0xDEAD
    ori     4, 4, 0xBEEF
    cmplw   3, 4
    bne     _fail_c0_t3

    /* Signal final pass */
    lis     10, 0x8000
    li      3, 0xFF
    stb     3, 0x0C00(10)

    lis     4, _msg_ok@h
    ori     4, 4, _msg_ok@l
6:  lbz     3, 0(4)
    cmpwi   3, 0
    beq     7f
    stb     3, 0x0388(10)
    addi    4, 4, 1
    b       6b
7:  lis     3, 0x5041
    ori     3, 3, 0x5353
    stw     3, 0x0F00(10)
8:  b       8b

/*----------------------------------------------------------------------------
 * CPU 1 Entry Point
 *--------------------------------------------------------------------------*/
_cpu1_entry:
    lis     6, 0x7FFF
    ori     6, 6, 0xF000
    lwz     7, 0x3F0(6)
    andis.  7, 7, 0x0200
    beq     _fail_c1_whoami

    li      3, 0x0C00
    mtspr   SPR_HID0, 3
    isync
    li      3, 0
    ori     3, 3, 0xC000
    mtspr   SPR_HID0, 3
    sync
    isync

    li      3, 0x2002
    mtmsr   3
    isync

    lis     20, SHM_BASE
    lis     24, PATCH_ADDR_HI
    ori     24, 24, PATCH_ADDR_LO

    li      3, 1
    stw     3, OFF_C1_READY(20)
    sync

    /* CPU1 -- Test 1 */
    li      21, ATOMIC_ITERS
    li      22, 0
_c1_t1_loop:
1:  lwarx   4, 0, 20
    addi    4, 4, 1
    stwcx.  4, 0, 20
    bne-    1b

    addi    22, 22, 5
    stw     22, OFF_C1_LINE0(20)
    xori    5, 22, 0xAAAA
    stw     5, OFF_C1_DW2(20)
    addi    6, 22, 0x200
    stw     6, OFF_C1_ADJ(20)
    lwz     7, OFF_C1_LINE0(20)
    cmplw   7, 22
    bne     _fail_c1_t1_self

    addic.  21, 21, -1
    bne     _c1_t1_loop

    sync
    li      3, 1
    stw     3, OFF_C1_P1DONE(20)
    sync

2:  lwz     3, OFF_C0_P1DONE(20)
    cmpwi   3, 1
    bne     2b

    /* CPU1 -- Test 2: Full-duplex Ring B producer + Ring A consumer */
    li      21, 1
    li      22, 1
_c1_t2_loop:
    cmpwi   21, RING_MSGS
    bgt     _c1_t2_try_cons
    addi    4, 21, -1
    lwz     5, OFF_RB_TAIL(20)
    subf    6, 5, 4
    cmpwi   6, 16
    bge     _c1_t2_try_cons

    rlwinm  7, 4, 4, 24, 27
    addi    8, 20, OFF_RB_SLOTS
    add     8, 8, 7

    mulli   9, 21, 0x203
    lis     10, 0x5A00
    xor     10, 10, 9
    not     11, 21
    mulli   12, 21, 0x2468
    stw     10, 0(8)
    stw     11, 4(8)
    stw     12, 8(8)
    andi.   0, 21, 1
    beq     1f
    eieio
    b       2f
1:  sync
2:  stw     21, 12(8)
    addi    21, 21, 1

_c1_t2_try_cons:
    cmpwi   22, RING_MSGS
    bgt     _c1_t2_next
    addi    4, 22, -1
    rlwinm  7, 4, 4, 24, 27
    addi    8, 20, OFF_RA_SLOTS
    add     8, 8, 7
    lwz     6, 12(8)
    cmplw   6, 22
    bne     _c1_t2_next
    isync

    lwz     9, 0(8)
    lwz     10, 4(8)
    lwz     11, 8(8)

    mulli   12, 22, 0x101
    lis     3, 0xA500
    xor     3, 3, 12
    cmplw   9, 3
    bne     _fail_c1_t2_pay0
    not     3, 22
    cmplw   10, 3
    bne     _fail_c1_t2_pay1
    mulli   3, 22, 0x1337
    cmplw   11, 3
    bne     _fail_c1_t2_pay2

    sync
    stw     22, OFF_RA_TAIL(20)
    addi    22, 22, 1

_c1_t2_next:
    cmpwi   21, RING_MSGS
    ble     _c1_t2_loop
    cmpwi   22, RING_MSGS
    ble     _c1_t2_loop

    sync
    li      3, 1
    stw     3, OFF_C1_P2DONE(20)
    sync

    /* CPU1 -- Test 3: Warm I$, wait stage 3, verify patch, reverse-patch */
3:  lwz     3, OFF_PATCH_STG(20)
    cmpwi   3, 1
    bne     3b
    mtctr   24
    bctrl
    cmplwi  3, 0x1111
    bne     _fail_c1_t3_pre
    li      3, 2
    stw     3, OFF_PATCH_STG(20)
    sync

4:  lwz     3, OFF_PATCH_STG(20)
    cmpwi   3, 3
    bne     4b
    isync
    mtctr   24
    bctrl
    lis     4, 0xBEEF
    ori     4, 4, 0xCAFF
    cmplw   3, 4
    bne     _fail_c1_t3_post

    /* Reverse-patch CPU1 -> CPU0: lis r3, 0xDEAD; ori r3, r3, 0xBEEF; blr */
    lis     3, 0x3C60
    ori     3, 3, 0xDEAD
    lis     4, 0x6063
    ori     4, 4, 0xBEEF
    lis     5, 0x4E80
    ori     5, 5, 0x0020
    stw     3, 0(24)
    stw     4, 4(24)
    stw     5, 8(24)
    dcbst   0, 24
    sync
    icbi    0, 24
    sync

    li      3, 4
    stw     3, OFF_PATCH_STG(20)
    sync
5:  b       5b

_fail_c0_whoami:  li 3, 0x7801; b _do_fail
_fail_c1_whoami:  li 3, 0x7802; b _do_fail
_fail_c0_t1_self: li 3, 0x7901; b _do_fail
_fail_c0_t1_cnt:  li 3, 0x7902; b _do_fail
_fail_c0_t1_line: li 3, 0x7903; b _do_fail
_fail_c0_t1_adj:  li 3, 0x7904; b _do_fail
_fail_c1_t1_self: li 3, 0x7905; b _do_fail
_fail_c0_t2_pay0: li 3, 0x7A02; b _do_fail
_fail_c0_t2_pay1: li 3, 0x7A03; b _do_fail
_fail_c0_t2_pay2: li 3, 0x7A04; b _do_fail
_fail_c1_t2_pay0: li 3, 0x7A06; b _do_fail
_fail_c1_t2_pay1: li 3, 0x7A07; b _do_fail
_fail_c1_t2_pay2: li 3, 0x7A08; b _do_fail
_fail_c0_t3:      li 3, 0x7B01; b _do_fail
_fail_c1_t3_pre:  li 3, 0x7B02; b _do_fail
_fail_c1_t3_post: li 3, 0x7B03; b _do_fail
_do_fail:
    lis     10, 0x8000
    stw     3, 0x0F00(10)
1:  b       1b

    .p2align 2
_msg_ok:
    .asciz "[SMP SBUF TORTURE] 1000x atomic+line + 2x200 ring + cross-CPU icbi OK!\n"
