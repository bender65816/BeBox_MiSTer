/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (c) 2026 bender */
/*============================================================================
 * test_ppc603e.S -- PowerPC 603e Boot Vector, Authentic 603 SW-TLB-Miss
 *                   Handlers, Exception Vectors & Low-Level ISA Helpers
 *==========================================================================*/

#define SPR_XER    1
#define SPR_LR     8
#define SPR_CTR    9
#define SPR_DSISR  18
#define SPR_DAR    19
#define SPR_DEC    22
#define SPR_SDR1   25
#define SPR_SRR0   26
#define SPR_SRR1   27
#define SPR_SPRG0  272
#define SPR_SPRG1  273
#define SPR_IBAT0U 528
#define SPR_IBAT0L 529
#define SPR_DBAT0U 536
#define SPR_DBAT0L 537
#define SPR_DBAT1U 538
#define SPR_DBAT1L 539
#define SPR_DBAT2U 540
#define SPR_DBAT2L 541
#define SPR_DMISS  976
#define SPR_DCMP   977
#define SPR_HASH1  978
#define SPR_HASH2  979
#define SPR_IMISS  980
#define SPR_ICMP   981
#define SPR_RPA    982
#define SPR_HID0   1008

    .section .text.reset, "ax"
    .globl _reset_entry
_reset_entry:
    /* Disarm Decrementer just like BeBox bootnub.rom! */
    li      0, -1
    mtspr   SPR_DEC, 0

    /* Copy low-memory exception vectors (0x0000..0x15FF) from ROM to RAM 0x00000000 */
    lis     3, _low_vectors_start@h
    ori     3, 3, _low_vectors_start@l
    li      4, 0
    li      5, (0x1600 / 4)
    mtctr   5
1:
    lwz     6, 0(3)
    stw     6, 0(4)
    addi    3, 3, 4
    addi    4, 4, 4
    bdnz    1b

    /* Flash-invalidate and enable L1 I-Cache and D-Cache in HID0 */
    li      3, 0x0C00          /* ICFI | DCFI */
    mtspr   SPR_HID0, 3
    isync
    li      3, 0
    ori     3, 3, 0xC000       /* ICE | DCE */
    mtspr   SPR_HID0, 3
    sync
    isync

    /* Clear MSR[IP] so exceptions vector to 0x0000_xxxx, and enable MSR[FP | RI] */
    li      3, 0x2002          /* MSR_FP | MSR_RI (IP=0) */
    mtmsr   3
    isync

    /* Set up stack in RAM at 0x0008_0000 and clear BSS/globals area 0x0004_0000..0x0004_0FFF */
    lis     1, 0x0008
    lis     3, 0x0004
    li      4, (0x1000 / 4)
    mtctr   4
    li      0, 0
2:
    stw     0, 0(3)
    addi    3, 3, 4
    bdnz    2b

    bl      c_main
3:
    b       3b

/*============================================================================
 * Low-Memory Exception Vectors Image (copied to physical 0x0000_0000)
 * Counters stored at physical/BAT-mapped 0x0004_0000:
 *   0x00040000 : syscall_count
 *   0x00040004 : program_trap_count
 *   0x00040008 : dec_irq_count
 *   0x0004000C : ext_irq_count
 *   0x00040010 : smi_irq_count
 *   0x00040014 : itlb_miss_count
 *   0x00040018 : dtlb_lmiss_count
 *   0x0004001C : dtlb_smiss_count
 *==========================================================================*/
    .p2align 4
_low_vectors_start:
    .org _low_vectors_start + 0x0300
vec_dsi:
    /* Fail immediately with code 0xBAD00300 if unexpected DSI */
    lis     3, 0x7FFF
    lis     4, 0xBAD0
    ori     4, 4, 0x0300
    stw     4, 0(3)
1:  b       1b

    .org _low_vectors_start + 0x0400
vec_isi:
    lis     3, 0x7FFF
    lis     4, 0xBAD0
    ori     4, 4, 0x0400
    stw     4, 0(3)
1:  b       1b

    .org _low_vectors_start + 0x0500
vec_ext_irq:
    mtspr   SPR_SPRG0, 3
    mtspr   SPR_SPRG1, 4
    /* Deassert testbench ext_irq line at 0x7FFF0008 */
    lis     3, 0x7FFF
    li      4, 0
    stw     4, 8(3)
    lis     3, 0x0004
    lwz     4, 0x0C(3)
    addi    4, 4, 1
    stw     4, 0x0C(3)
    mfspr   3, SPR_SPRG0
    mfspr   4, SPR_SPRG1
    rfi

    .org _low_vectors_start + 0x0700
vec_program:
    mtspr   SPR_SPRG0, 3
    mtspr   SPR_SPRG1, 4
    lis     3, 0x0004
    lwz     4, 0x04(3)
    addi    4, 4, 1
    stw     4, 0x04(3)
    /* Advance SRR0 past trapping instruction */
    mfspr   3, SPR_SRR0
    addi    3, 3, 4
    mtspr   SPR_SRR0, 3
    mfspr   3, SPR_SPRG0
    mfspr   4, SPR_SPRG1
    rfi

    .org _low_vectors_start + 0x0900
vec_dec:
    mtspr   SPR_SPRG0, 3
    mtspr   SPR_SPRG1, 4
    li      3, -1
    mtspr   SPR_DEC, 3
    lis     3, 0x0004
    lwz     4, 0x08(3)
    addi    4, 4, 1
    stw     4, 0x08(3)
    mfspr   3, SPR_SPRG0
    mfspr   4, SPR_SPRG1
    rfi

    .org _low_vectors_start + 0x0C00
vec_syscall:
    mtspr   SPR_SPRG0, 3
    mtspr   SPR_SPRG1, 4
    lis     3, 0x0004
    lwz     4, 0x00(3)
    addi    4, 4, 1
    stw     4, 0x00(3)
    mfspr   3, SPR_SPRG0
    mfspr   4, SPR_SPRG1
    rfi

    /*------------------------------------------------------------------------
     * 0x1000: Authentic PowerPC 603 Software ITLB Miss Handler
     *         Uses TGPR shadow r0..r3 and saved CR0 in SRR1[31:28]!
     *----------------------------------------------------------------------*/
    .org _low_vectors_start + 0x1000
vec_itlb_miss:
    lis     2, 0x0004
    lwz     1, 0x14(2)
    addi    1, 1, 1
    stw     1, 0x14(2)

    mfspr   2, SPR_HASH1
    li      1, 8
    mfctr   0
    mfspr   3, SPR_ICMP
    addi    2, 2, -8
1:  mtctr   1
2:  lwzu    1, 8(2)
    cmplw   1, 3
    bdnzf   2, 2b
    bne     3f
    lwz     1, 4(2)
    mtctr   0
    mfspr   0, SPR_IMISS
    mfspr   3, SPR_SRR1
    mtcrf   0x80, 3
    ori     1, 1, 0x0100       /* Set PTE Reference bit */
    mtspr   SPR_RPA, 1
    tlbli   0
    stw     1, 4(2)
    rfi
3:  andi.   1, 3, 0x0040       /* Already searched HASH2 (H bit)? */
    bne     4f
    mfspr   2, SPR_HASH2
    ori     3, 3, 0x0040
    li      1, 8
    addi    2, 2, -8
    b       1b
4:  b       vec_isi

    /*------------------------------------------------------------------------
     * 0x1100: Authentic PowerPC 603 Software DTLB Load Miss Handler
     *----------------------------------------------------------------------*/
    .org _low_vectors_start + 0x1100
vec_dtlb_lmiss:
    lis     2, 0x0004
    lwz     1, 0x18(2)
    addi    1, 1, 1
    stw     1, 0x18(2)

    mfspr   2, SPR_HASH1
    li      1, 8
    mfctr   0
    mfspr   3, SPR_DCMP
    addi    2, 2, -8
1:  mtctr   1
2:  lwzu    1, 8(2)
    cmplw   1, 3
    bdnzf   2, 2b
    bne     3f
    lwz     1, 4(2)
    mtctr   0
    mfspr   0, SPR_DMISS
    mfspr   3, SPR_SRR1
    mtcrf   0x80, 3
    ori     1, 1, 0x0100       /* Set PTE Reference bit */
    mtspr   SPR_RPA, 1
    tlbld   0
    stw     1, 4(2)
    rfi
3:  andi.   1, 3, 0x0040
    bne     4f
    mfspr   2, SPR_HASH2
    ori     3, 3, 0x0040
    li      1, 8
    addi    2, 2, -8
    b       1b
4:  b       vec_dsi

    /*------------------------------------------------------------------------
     * 0x1200: Authentic PowerPC 603 Software DTLB Store Miss Handler
     *         Sets both Reference (0x100) and Changed (0x080) bits in PTE!
     *----------------------------------------------------------------------*/
    .org _low_vectors_start + 0x1200
vec_dtlb_smiss:
    lis     2, 0x0004
    lwz     1, 0x1C(2)
    addi    1, 1, 1
    stw     1, 0x1C(2)

    mfspr   2, SPR_HASH1
    li      1, 8
    mfctr   0
    mfspr   3, SPR_DCMP
    addi    2, 2, -8
1:  mtctr   1
2:  lwzu    1, 8(2)
    cmplw   1, 3
    bdnzf   2, 2b
    bne     3f
    lwz     1, 4(2)
    mtctr   0
    mfspr   0, SPR_DMISS
    mfspr   3, SPR_SRR1
    mtcrf   0x80, 3
    ori     1, 1, 0x0180       /* Set PTE Reference | Changed (C=1)! */
    mtspr   SPR_RPA, 1
    tlbld   0
    stw     1, 4(2)
    rfi
3:  andi.   1, 3, 0x0040
    bne     4f
    mfspr   2, SPR_HASH2
    ori     3, 3, 0x0040
    li      1, 8
    addi    2, 2, -8
    b       1b
4:  b       vec_dsi

    /*------------------------------------------------------------------------
     * 0x1400: PowerPC 603 System Management Interrupt (BeBox Cross-CPU IPI!)
     *----------------------------------------------------------------------*/
    .org _low_vectors_start + 0x1400
vec_smi:
    mtspr   SPR_SPRG0, 3
    mtspr   SPR_SPRG1, 4
    lis     3, 0x7FFF
    li      4, 0
    stw     4, 8(3)
    lis     3, 0x0004
    lwz     4, 0x10(3)
    addi    4, 4, 1
    stw     4, 0x10(3)
    mfspr   3, SPR_SPRG0
    mfspr   4, SPR_SPRG1
    rfi

    .org _low_vectors_start + 0x1600
_low_vectors_end:

/*============================================================================
 * Assembly Helpers Called from C Compliance Tests
 *==========================================================================*/
    .text
    .globl asm_test_carry_rot_cr
asm_test_carry_rot_cr:
    /* 1. subfic / subfe 64-bit subtraction: (0x00000002_00000001 - 0x00000000_00000005) = 0x00000001_FFFFFFFC */
    li      3, 1
    li      4, 2
    li      5, 5
    li      6, 0
    subfc   7, 5, 3            /* r3 - r5 = 1 - 5 = 0xFFFFFFFC, CA=0 (borrow) */
    subfe   8, 6, 4            /* r4 - r6 - !CA = 2 - 0 - 1 = 1 */
    cmplwi  7, 0xFFFC
    /* Check full 32b of r7 & r8 */
    lis     9, 0xFFFF
    ori     9, 9, 0xFFFC
    cmplw   7, 9
    bne     99f
    cmpwi   8, 1
    bne     99f

    /* 2. srawi carry rule: negative with shifted-out 1 sets CA=1; negative with shifted-out 0 sets CA=0; positive sets CA=0 */
    li      3, -3              /* 0xFFFFFFFD -> srawi by 1 shifts out a 1 -> CA=1, res=-2 */
    srawi   4, 3, 1
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000       /* XER_CA */
    beq     99f
    cmpwi   4, -2
    bne     99f

    li      3, -4              /* 0xFFFFFFFC -> srawi by 2 shifts out 00 -> CA=0, res=-1 */
    srawi   4, 3, 2
    mfspr   5, SPR_XER
    andis.  5, 5, 0x2000
    bne     99f
    cmpwi   4, -1
    bne     99f

    /* 3. Wraparound mask rlwinm (MB=28, ME=3 -> mask = 0xF000000F) */
    lis     3, 0x1234
    ori     3, 3, 0x5678
    rlwinm  4, 3, 4, 28, 3     /* rotl(0x12345678, 4) = 0x23456781; & 0xF000000F = 0x20000001 */
    lis     5, 0x2000
    ori     5, 5, 0x0001
    cmplw   4, 5
    bne     99f

    /* 4. rlwimi bitfield insert */
    lis     4, 0xAAAA
    ori     4, 4, 0xAAAA
    li      3, 0x55
    rlwimi  4, 3, 8, 16, 23    /* insert 0x55 into bits 16..23 ([15:8]) -> 0xAAAA55AA */
    lis     5, 0xAAAA
    ori     5, 5, 0x55AA
    cmplw   4, 5
    bne     99f

    /* 5. lmw / stmw + lswi / stswi */
    mflr    0
    stwu    1, -64(1)
    stw     0, 68(1)
    stmw    28, 16(1)

    lis     28, 0x1122
    ori     28, 28, 0x3344
    lis     29, 0x5566
    ori     29, 29, 0x7788
    lis     30, 0x99AA
    ori     30, 30, 0xBBCC
    lis     31, 0xDDEE
    ori     31, 31, 0xFF01
    addi    3, 1, 32
    stmw    28, 0(3)
    li      28, 0
    li      29, 0
    li      30, 0
    li      31, 0
    lmw     28, 0(3)
    lis     5, 0xDDEE
    ori     5, 5, 0xFF01
    cmplw   31, 5
    bne     98f

    /* String copy 7 bytes via lswi / stswi */
    lswi    6, 3, 7            /* r6 = 0x11223344, r7 = 0x55667700 */
    addi    4, 1, 48
    li      0, 0
    stw     0, 0(4)
    stw     0, 4(4)
    stswi   6, 4, 7
    lwz     8, 0(4)
    lwz     9, 4(4)
    lis     5, 0x1122
    ori     5, 5, 0x3344
    cmplw   8, 5
    bne     98f
    lis     5, 0x5566
    ori     5, 5, 0x7700
    cmplw   9, 5
    bne     98f

    lmw     28, 16(1)
    lwz     0, 68(1)
    addi    1, 1, 64
    mtlr    0
    li      3, 0
    blr
98:
    lmw     28, 16(1)
    lwz     0, 68(1)
    addi    1, 1, 64
    mtlr    0
99:
    li      3, 1
    blr

    .globl asm_test_lwarx_snoop
asm_test_lwarx_snoop:
    /* r3 = scratch RAM aligned ptr */
    li      4, 0x42
    stw     4, 0(3)
    /* 1. Uncontested lwarx -> stwcx. must succeed */
    lwarx   5, 0, 3
    cmpwi   5, 0x42
    bne     1f
    li      6, 0x99
    stwcx.  6, 0, 3
    bne     1f                 /* CR0[EQ] must be 1! */
    lwz     5, 0(3)
    cmpwi   5, 0x99
    bne     1f

    /* 2. Contested lwarx -> external snoop invalidate (0x7FFF0004) -> stwcx. must FAIL! */
    lwarx   5, 0, 3
    lis     7, 0x7FFF
    stw     3, 4(7)            /* Trigger external snoop invalidate on r3's 32B cache line */
    sync
    li      6, 0x77
    stwcx.  6, 0, 3
    beq     1f                 /* CR0[EQ] must be 0! */
    lwz     5, 0(3)
    cmpwi   5, 0x99            /* Memory must remain 0x99! */
    bne     1f
    li      3, 0
    blr
1:
    li      3, 1
    blr

    .globl asm_test_byterev_dcbz
asm_test_byterev_dcbz:
    /* r3 = 32-byte aligned RAM buffer */
    li      4, -1
    stw     4, 0(3)
    stw     4, 16(3)
    stw     4, 28(3)
    dcbz    0, 3
    lwz     5, 0(3)
    lwz     6, 16(3)
    lwz     7, 28(3)
    or      5, 5, 6
    or.     5, 5, 7
    bne     1f

    /* stwbrx / lwbrx */
    lis     4, 0x1234
    ori     4, 4, 0x5678
    stwbrx  4, 0, 3
    lwz     5, 0(3)            /* Big-endian load must see byte-swapped 0x78563412 */
    lis     6, 0x7856
    ori     6, 6, 0x3412
    cmplw   5, 6
    bne     1f
    lwbrx   7, 0, 3            /* Byte-reversed load must recover 0x12345678 */
    cmplw   7, 4
    bne     1f
    li      3, 0
    blr
1:
    li      3, 1
    blr

    .globl asm_setup_mmu_and_test
asm_setup_mmu_and_test:
    /* Configure IBAT0 & DBAT0: 0x00000000..0x003FFFFF (4 MB: BL=0x1F) -> 1:1 RW (PP=10, Vs=1, Vp=1) */
    li      3, (0x1F << 2) | 0x3
    li      4, 0x00000012      /* WIMG=0010 (M=1), PP=10 (RW) */
    mtspr   SPR_IBAT0L, 4
    mtspr   SPR_IBAT0U, 3
    mtspr   SPR_DBAT0L, 4
    mtspr   SPR_DBAT0U, 3

    /* Configure DBAT1: 0x7F800000..0x7FFFFFFF (8 MB: BL=0x3F) -> 1:1 Caching-Inhibited Guarded RW */
    lis     3, 0x7F80
    ori     3, 3, (0x3F << 2) | 0x3
    lis     4, 0x7F80
    ori     4, 4, 0x002A       /* WIMG=0101 (I=1, G=1), PP=10 */
    mtspr   SPR_DBAT1L, 4
    mtspr   SPR_DBAT1U, 3

    /* Configure DBAT2: 0x80000000..0x807FFFFF (8 MB: BL=0x3F) -> 1:1 Caching-Inhibited Guarded RW */
    lis     3, 0x8000
    ori     3, 3, (0x3F << 2) | 0x3
    lis     4, 0x8000
    ori     4, 4, 0x002A
    mtspr   SPR_DBAT2L, 4
    mtspr   SPR_DBAT2U, 3

    /* ConfigureIBAT1 for ROM 0xFFF00000..0xFFFFFFFF (1 MB: BL=0x07) so code running in ROM stays mapped! */
    lis     3, 0xFFF0
    ori     3, 3, (0x07 << 2) | 0x3
    lis     4, 0xFFF0
    ori     4, 4, 0x0002
    mtspr   530, 4             /* Preload IBAT1U (SPR 530), then program IBAT1L (531) and final IBAT1U (530) */
    mtspr   531, 4
    mtspr   530, 3
    /* Also map ROM in DBAT3 for rodata constants in ROM! */
    mtspr   543, 4             /* DBAT3L */
    mtspr   542, 3             /* DBAT3U */

    /* Set SDR1 = 0x00100000 (64 KB HTAB at 1 MB physical, HTABMASK = 0) */
    lis     3, 0x0010
    mtspr   SPR_SDR1, 3

    /* Set SR[2] (0x2000_0000) -> VSID = 0x000123 (Ks=0, Kp=0, N=0)
     * Set SR[3] (0x3000_0000) -> VSID = 0x000456 (Ks=0, Kp=0, N=0) */
    li      3, 0x0123
    mtsr    2, 3
    li      3, 0x0456
    mtsr    3, 3
    sync
    isync

    /* Enable MSR[IR | DR] ! */
    mfmsr   3
    ori     3, 3, 0x0030       /* MSR_IR | MSR_DR */
    mtmsr   3
    isync

    /* Set distinctive values in r0..r3 and CR0 BEFORE triggering DTLB miss to verify TGPR & SRR1[CR0]! */
    li      5, 10
    cmpwi   5, 10              /* Sets CR0[EQ] = 1 */
    lis     2, 0x2000          /* Virtual address 0x2000_0000 (mapped via HASH1 to phys 0x0020_0000) */
    lwz     6, 0(2)            /* Triggers 0x1100 DTLB Load Miss! */
    bne     99f                /* CR0[EQ] MUST still be 1 after 0x1100 handler! */
    lis     7, 0xCAFE
    ori     7, 7, 0xBABE
    cmplw   6, 7
    bne     99f

    /* Now store to 0x2000_0000: hits in DTLB with C=0 -> MUST trigger 0x1200 DTLB Store Miss to set C=1! */
    lis     7, 0xFACE
    ori     7, 7, 0xFEED
    stw     7, 0(2)

    /* Read secondary-hash mapped page 0x2000_1000 (placed in HASH2 PTEG!) */
    lis     2, 0x2000
    ori     2, 2, 0x1000
    lwz     6, 0(2)
    lis     8, 0x2222
    ori     8, 8, 0x3333
    cmplw   6, 8
    bne     99f

    /* Call function placed at physical 0x0020_2000 via virtual address 0x3000_2000 (triggers 0x1000 ITLB Miss!) */
    mflr    9
    lis     2, 0x3000
    ori     2, 2, 0x2000
    mtctr   2
    li      3, 19
    bctrl                      /* Virtual call: returns r3 * 2 + 4 = 42 */
    mtlr    9
    cmpwi   3, 42
    bne     99f

    /* Test tlbie on 0x2000_0000 and reload */
    lis     2, 0x2000
    tlbie   2
    sync
    tlbsync
    lwz     6, 0(2)
    cmplw   6, 7
    bne     99f

    li      3, 0
    blr
99:
    li      3, 1
    blr

    .globl asm_trigger_exceptions
asm_trigger_exceptions:
    /* 1. sc -> 0x0C00 */
    sc
    /* 2. twi -> 0x0700 */
    li      3, 5
    twi     4, 3, 5            /* Trap if equal */

    /* 3. Enable MSR[EE] and test DEC, EXT_IRQ, and SMI_IRQ */
    mfmsr   4
    ori     4, 4, 0x8000       /* MSR_EE */
    mtmsr   4
    isync

    /* Pause golden trace across cycle-dependent DEC/IRQ spin loops */
    lis     7, 0x7FFF
    li      3, 1
    stw     3, 0x20(7)
    sync

    /* Arm DEC to 6 ticks and spin until dec_irq_count (0x00040008) == 1 */
    li      3, 6
    mtspr   SPR_DEC, 3
    lis     5, 0x0004
1:  lwz     6, 0x08(5)
    cmpwi   6, 0
    beq     1b

    /* Trigger EXT_IRQ (bit 0 at 0x7FFF0008) */
    li      3, 1
    stw     3, 8(7)
2:  lwz     6, 0x0C(5)
    cmpwi   6, 0
    beq     2b

    /* Trigger 603 SMI_IRQ (bit 1 at 0x7FFF0008 -> vector 0x1400!) */
    li      3, 2
    stw     3, 8(7)
3:  lwz     6, 0x10(5)
    cmpwi   6, 0
    beq     3b

    /* Resume golden trace */
    li      3, 0
    stw     3, 0x20(7)
    sync

    li      3, 0
    blr
