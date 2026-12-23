/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (c) 2026 bender */
/*============================================================================
 * test_smp_dual.S -- Dual-CPU PowerPC 603e SMP Coherency, MPC105 CF_MP_ID,
 *                    WHO_AM_I, Shared FPU Contention, Spinlock & SMI IPI Test
 *==========================================================================*/

#define SPR_DEC    22
#define SPR_SRR0   26
#define SPR_SRR1   27
#define SPR_SPRG0  272
#define SPR_SPRG1  273
#define SPR_HID0   1008

    .section .text.reset, "ax"
    .globl _reset_entry
_reset_entry:
    li      0, -1
    mtspr   SPR_DEC, 0

    /* Check MPC105 PICR1 (0xA8) bit 15 (CF_MP_ID: 0 = CPU0, 1 = CPU1) via 0x80000CF8/CFC */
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
    /* Also verify BeBox Glue WHO_AM_I (0x7FFFF3F0 bit 25) == 0 on CPU 0! */
    lis     6, 0x7FFF
    ori     6, 6, 0xF000
    lwz     7, 0x3F0(6)
    andis.  7, 7, 0x0200
    bne     _fail_whoami0

    /* Enable MPC105 DRAM Bank 0 (0..16MB: start=0x00, end=0x0F, bank_en=0x01) + MCCR1[MEMGO]! */
    lis     3, 0x8000
    ori     3, 3, 0x0080
    stwbrx  3, 0, 11
    li      4, 0x00
    stb     4, 0(12)           /* mem_start[0] = 0x00 */

    lis     3, 0x8000
    ori     3, 3, 0x0090
    stwbrx  3, 0, 11
    li      4, 0x0F
    stb     4, 0(12)           /* mem_end[0] = 0x0F (16 MB) */

    lis     3, 0x8000
    ori     3, 3, 0x00A0
    stwbrx  3, 0, 11
    li      4, 0x01
    stb     4, 0(12)           /* mem_bank_en = 0x01 */

    lis     3, 0x8000
    ori     3, 3, 0x00F0
    stwbrx  3, 0, 11
    lwbrx   4, 0, 12
    oris    4, 4, 0x0008       /* MCCR1[19] = MEMGO! */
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

    /* Copy 0x1400 SMI IPI handler to RAM 0x0000_1400 */
    lis     3, _smi_vec_code@h
    ori     3, 3, _smi_vec_code@l
    li      4, 0x1400
    li      5, 32
    mtctr   5
1:  lwz     7, 0(3)
    stw     7, 0(4)
    addi    3, 3, 4
    addi    4, 4, 4
    bdnz    1b
    li      4, 0x1400
    dcbst   0, 4
    sync
    icbi    0, 4
    isync

    /* Initialize shared SMP state at 0x0001_0000:
     *   +0x00 : spinlock (0 = unlocked, 1 = locked)
     *   +0x04 : shared_counter (both CPUs add 1 inside lock x 200 = 400)
     *   +0x08 : cpu1_ready
     *   +0x0C : cpu1_done
     *   +0x10 : cpu0_smi_cnt
     *   +0x14 : cpu1_smi_cnt
     *   +0x18 : fp_const_a (double 1.5 = 0x3FF80000_00000000)
     *   +0x20 : fp_const_c (double 2.0 = 0x40000000_00000000)
     *   +0x28 : cpu0_fp_out (double)
     *   +0x30 : cpu1_fp_out (double)
     *   +0x40 : benaphore_cnt (shared atomic_add target on dedicated 32B granule)
     *   +0x44 : cpu0_granule_wr (same 32B granule as benaphore_cnt)
     *   +0x48 : cpu1_granule_wr (same 32B granule as benaphore_cnt)
     *   +0x60 : phase2_go
     *   +0x64 : cpu1_p2_ready
     *   +0x68 : cpu1_p2_done
     */
    lis     20, 0x0001
    li      0, 0
    stw     0, 0x00(20)
    stw     0, 0x04(20)
    stw     0, 0x08(20)
    stw     0, 0x0C(20)
    stw     0, 0x10(20)
    stw     0, 0x14(20)
    stw     0, 0x40(20)
    stw     0, 0x44(20)
    stw     0, 0x48(20)
    stw     0, 0x60(20)
    stw     0, 0x64(20)
    stw     0, 0x68(20)
    lis     3, 0x3FF8
    stw     3, 0x18(20)
    stw     0, 0x1C(20)
    lis     3, 0x4000
    stw     3, 0x20(20)
    stw     0, 0x24(20)
    sync

    /* Light Blinkenlights at 0x8000_0C00 to 0x81 */
    lis     10, 0x8000
    li      3, 0x81
    stb     3, 0x0C00(10)

    /* Enable CPU0 SMI mask (bit 30 = 0x4000_0000 | SET 0x8000_0000 = 0xC000_0000) at 0x7FFFF0F0 */
    lis     6, 0x7FFF
    ori     6, 6, 0xF000
    lis     3, 0xC000
    stw     3, 0x0F0(6)
    /* Enable MSR[FP | EE | RI] (IP=0!) on CPU 0 */
    li      3, 0
    ori     3, 3, 0xA002
    mtmsr   3
    isync

    /* RELEASE CPU 1 FROM HRESET! Write 0xA000_0000 (SET | CPU1_HRESET) to 0x7FFFF4F0 */
    lis     3, 0xA000
    stw     3, 0x4F0(6)
    sync

    /* Wait for CPU 1 to signal cpu1_ready == 1 */
2:  lwz     3, 0x08(20)
    cmpwi   3, 1
    bne     2b

    /* Send an SMI IPI to CPU 1! Write 0xA000_0000 (SET | CPU1_SMI bit 29) to 0x7FFFF3F0 */
    lis     3, 0xA000
    stw     3, 0x3F0(6)

    /* Hammer shared spinlock + shared FPU 200 times concurrently with CPU 1! */
    lfd     1, 0x18(20)        /* f1 = 1.5 */
    lfd     2, 0x20(20)        /* f2 = 2.0 */
    fsub    3, 1, 1            /* f3 = 0.0 */
    li      21, 200
3:
    /* Acquire spinlock at 0(r20) using lwarx / stwcx. */
4:  lwarx   4, 0, 20
    cmpwi   4, 0
    bne     4b
    li      4, 1
    stwcx.  4, 0, 20
    bne-    4b
    isync

    /* Critical section: non-atomic load, increment, store of shared_counter +0x04 */
    lwz     5, 0x04(20)
    fmadd   3, 1, 2, 3         /* f3 += 1.5 * 2.0 (= +3.0 per iter -> 600.0 after 200 iters!) */
    addi    5, 5, 1
    stw     5, 0x04(20)
    sync

    /* Release spinlock */
    li      4, 0
    stw     4, 0x00(20)
    sync

    addic.  21, 21, -1
    bne     3b

    stfd    3, 0x28(20)

    /* Wait for CPU 1 to finish its 200 iterations & send SMI back to CPU 0 */
5:  lwz     3, 0x0C(20)
    cmpwi   3, 1
    bne     5b
6:  lwz     3, 0x10(20)
    cmpwi   3, 1
    bne     6b
    lwz     3, 0x14(20)
    cmpwi   3, 1
    bne     _fail_smi

    /* Verify shared_counter == 400! */
    lwz     5, 0x04(20)
    cmpwi   5, 400
    bne     _fail_cnt

    /* Verify CPU0 FPU result == 600.0 (0x4082C000_00000000) and CPU1 FPU result == 600.0! */
    lwz     7, 0x28(20)
    lwz     8, 0x30(20)
    lis     9, 0x4082
    ori     9, 9, 0xC000
    cmplw   7, 9
    bne     _fail_fpu0
    cmplw   8, 9
    bne     _fail_fpu1

    /*------------------------------------------------------------------------
     * Phase 2: BeOS R3 atomic_add (dcbf + isync + lwarx + add + stwcx.) +
     *          same-granule cacheable store contention (2,048 iters / CPU)
     *----------------------------------------------------------------------*/
20: lwz     3, 0x64(20)        /* Wait for CPU 1 Phase 2 ready */
    cmpwi   3, 1
    bne     20b

    li      3, 1
    stw     3, 0x60(20)        /* Release both CPUs simultaneously */
    sync

    addi    22, 20, 0x40       /* r22 = 0x0001_0040 (shared 32B granule) */
    li      21, 2048           /* CPU 0 executes 2,048 atomic_add(+1) */
    li      23, 0              /* Iteration index for phase jitter */
    li      24, 1              /* Increment delta (+1) */
_p2_c0_loop:
    /* 0..7 cycle NOP/CTR jitter (r23 & 7) to sweep snoop arrival across DC_MISS_REQ */
    andi.   8, 23, 7
    beq     22f
    mtctr   8
21: nop
    bdnz    21b
22:
    /* BeOS R3 atomic_add(r22, +1) */
23: dcbf    0, 22
    isync
    lwarx   4, 0, 22
    add     5, 4, 24
    stwcx.  5, 0, 22
    bne-    23b

    /* Interleaved normal cacheable store to same 32B granule (+0x04) */
    andi.   8, 23, 1
    bne     24f
    stw     23, 0x04(22)
24:
    addi    23, 23, 1
    addic.  21, 21, -1
    bne     _p2_c0_loop
    sync

    /* Wait for CPU 1 to complete its 2,048 atomic_add(+3) iterations */
25: lwz     3, 0x68(20)
    cmpwi   3, 1
    bne     25b
    isync

    /* Exact sum: 2048 * (+1) + 2048 * (+3) = 8192 (0x2000), zero lost updates */
    lwz     5, 0x00(22)
    cmpwi   5, 8192
    bne     _fail_atomic

    /* Light full Blinkenlights 0xFF and signal PASS (0x50415353) at ISA 0x0F00! */
    lis     10, 0x8000
    li      3, 0xFF
    stb     3, 0x0C00(10)

    /* Print "[SMP] Dual-CPU 400x lock + Shared FPU + SMI OK!\n" to COM4 0x0388 */
    lis     4, _msg_ok@h
    ori     4, 4, _msg_ok@l
7:  lbz     3, 0(4)
    cmpwi   3, 0
    beq     8f
    stb     3, 0x0388(10)
    addi    4, 4, 1
    b       7b
8:
    lis     3, 0x5041
    ori     3, 3, 0x5353
    stw     3, 0x0F00(10)
9:  b       9b

/*----------------------------------------------------------------------------
 * CPU 1 Entry Point (woken from HRESET by CPU 0!)
 *--------------------------------------------------------------------------*/
_cpu1_entry:
    /* Verify BeBox Glue WHO_AM_I (0x7FFFF3F0 bit 25) == 1 on CPU 1! */
    lis     6, 0x7FFF
    ori     6, 6, 0xF000
    lwz     7, 0x3F0(6)
    andis.  7, 7, 0x0200
    beq     _fail_whoami1

    /* Flash-invalidate and enable CPU 1 L1 I$ + D$ */
    li      3, 0x0C00
    mtspr   SPR_HID0, 3
    isync
    li      3, 0
    ori     3, 3, 0xC000
    mtspr   SPR_HID0, 3
    sync
    isync

    /* Enable CPU1 SMI mask (bit 29 = 0x2000_0000 | SET 0x8000_0000 = 0xA000_0000) at 0x7FFFF1F0 */
    lis     3, 0xA000
    stw     3, 0x1F0(6)

    /* Enable MSR[FP | EE | RI] (IP=0) on CPU 1 */
    li      3, 0
    ori     3, 3, 0xA002
    mtmsr   3
    isync

    /* Announce cpu1_ready = 1 */
    lis     20, 0x0001
    li      3, 1
    stw     3, 0x08(20)
    sync

    /* Hammer the exact same spinlock + shared FPU 200 times concurrently with CPU 0! */
    lfd     1, 0x18(20)
    lfd     2, 0x20(20)
    fsub    3, 1, 1
    li      21, 200
10:
11: lwarx   4, 0, 20
    cmpwi   4, 0
    bne     11b
    li      4, 1
    stwcx.  4, 0, 20
    bne-    11b
    isync

    lwz     5, 0x04(20)
    fmadd   3, 1, 2, 3
    addi    5, 5, 1
    stw     5, 0x04(20)
    sync

    li      4, 0
    stw     4, 0x00(20)
    sync

    addic.  21, 21, -1
    bne     10b

    stfd    3, 0x30(20)
    sync

    /* Send SMI IPI to CPU 0 (SET | CPU0_SMI bit 30 = 0xC000_0000 to 0x7FFFF3F0) */
    lis     3, 0xC000
    stw     3, 0x3F0(6)
    sync

    /* Signal cpu1_done = 1 */
    li      3, 1
    stw     3, 0x0C(20)
    sync

    /*------------------------------------------------------------------------
     * Phase 2 (CPU 1): 2,048x BeOS R3 atomic_add(+3) + same-granule stores
     *----------------------------------------------------------------------*/
    li      3, 1
    stw     3, 0x64(20)        /* cpu1_p2_ready = 1 */
    sync
30: lwz     3, 0x60(20)        /* Wait for phase2_go == 1 */
    cmpwi   3, 1
    bne     30b
    isync

    addi    22, 20, 0x40       /* r22 = 0x0001_0040 (shared 32B granule) */
    li      21, 2048           /* CPU 1 executes 2,048 atomic_add(+3) */
    li      23, 0
    li      24, 3              /* Increment delta (+3) */
_p2_c1_loop:
    /* Coprime 0..7 cycle jitter ((r23 >> 2) & 7) sweeps all 64 (c0, c1) phases */
    rlwinm. 8, 23, 30, 29, 31
    beq     32f
    mtctr   8
31: nop
    bdnz    31b
32:
    /* BeOS R3 atomic_add(r22, +3) */
33: dcbf    0, 22
    isync
    lwarx   4, 0, 22
    add     5, 4, 24
    stwcx.  5, 0, 22
    bne-    33b

    /* Interleaved normal cacheable store to same 32B granule (+0x08) */
    andi.   8, 23, 1
    beq     34f
    stw     23, 0x08(22)
34:
    addi    23, 23, 1
    addic.  21, 21, -1
    bne     _p2_c1_loop
    sync

    /* Signal cpu1_p2_done = 1 */
    li      3, 1
    stw     3, 0x68(20)
    sync
12: b       12b

/*----------------------------------------------------------------------------
 * Shared 0x1400 SMI IPI Vector (runs on both CPU 0 and CPU 1!)
 *--------------------------------------------------------------------------*/
    .p2align 2
_smi_vec_code:
    mtspr   SPR_SPRG0, 3
    mtspr   SPR_SPRG1, 4
    lis     3, 0x7FFF
    ori     3, 3, 0xF000
    lwz     4, 0x3F0(3)
    andis.  4, 4, 0x0200       /* WHO_AM_I: 0 = CPU0, nonzero = CPU1 */
    bne     1f
    /* Clear CPU0_SMI (CLEAR | 0x4000_0000) and increment cpu0_smi_cnt */
    lis     4, 0x4000
    stw     4, 0x3F0(3)
    lis     3, 0x0001
    lwz     4, 0x10(3)
    addi    4, 4, 1
    stw     4, 0x10(3)
    b       2f
1:  /* Clear CPU1_SMI (CLEAR | 0x2000_0000) and increment cpu1_smi_cnt */
    lis     4, 0x2000
    stw     4, 0x3F0(3)
    lis     3, 0x0001
    lwz     4, 0x14(3)
    addi    4, 4, 1
    stw     4, 0x14(3)
2:  mfspr   3, SPR_SPRG0
    mfspr   4, SPR_SPRG1
    rfi

_fail_whoami0: li 3, 0x7001; b _do_fail
_fail_whoami1: li 3, 0x7002; b _do_fail
_fail_smi:     li 3, 0x7003; b _do_fail
_fail_cnt:     mr 3, 5;      oris 3, 3, 0xE400; b _do_fail
_fail_fpu0:    li 3, 0x7005; b _do_fail
_fail_fpu1:    li 3, 0x7006; b _do_fail
_fail_atomic:  mr 3, 5;      oris 3, 3, 0xE500; b _do_fail
_do_fail:
    lis     10, 0x8000
    stw     3, 0x0F00(10)
1:  b       1b

    .p2align 2
_msg_ok:
    .asciz "[SMP] Dual-CPU 400x lock + 4096x atomic_add + Shared FPU + 603 SMI IPIs OK!\n"
