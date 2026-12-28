/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (c) 2026 bender */
/*
 * test_ppc603e_torture.S -- PowerPC 603e Adversarial Torture Suite (Assembly)
 * References: MPC603EUM/AD, MPEFPC32B/AD
 */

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
#define SPR_IBAT1U 530
#define SPR_IBAT1L 531
#define SPR_DBAT0U 536
#define SPR_DBAT0L 537
#define SPR_DBAT1U 538
#define SPR_DBAT1L 539
#define SPR_DBAT2U 540
#define SPR_DBAT2L 541
#define SPR_DBAT3U 542
#define SPR_DBAT3L 543
#define SPR_DMISS  976
#define SPR_DCMP   977
#define SPR_HASH1  978
#define SPR_HASH2  979
#define SPR_IMISS  980
#define SPR_ICMP   981
#define SPR_RPA    982
#define SPR_HID0   1008
#define SPR_IABR   1010

    .section .text.reset, "ax"
    .globl _reset_entry
_reset_entry:
    /* Disarm Decrementer */
    li      0, -1
    mtspr   SPR_DEC, 0

    /* Copy low-memory exception vectors (0x0000..0x15FF) to RAM 0x00000000 */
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

    /* Flash-invalidate and enable L1 I$ and D$ */
    li      3, 0x0C00          /* ICFI | DCFI */
    mtspr   SPR_HID0, 3
    isync
    li      3, 0
    ori     3, 3, 0xC000       /* ICE | DCE */
    mtspr   SPR_HID0, 3
    sync
    isync

    /* MSR[IP]=0, MSR[ILE]=0, MSR[FP|RI]=1 */
    li      3, 0x2002
    mtmsr   3
    isync

    /* Stack at 0x00080000; zero workspace 0x00040000..0x00040FFF */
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

/*
 * Exception vectors copied to 0x00000000; counters at 0x00040000:
 *   +0x00 syscall_count     +0x14 itlb_miss_count   +0x40 prog_saved_srr1
 *   +0x04 program_trap_cnt  +0x18 dtlb_lmiss_count  +0x44 prog_saved_srr0
 *   +0x08 dec_irq_count     +0x1C dtlb_smiss_count  +0x50 iabr_saved_srr0
 *   +0x0C ext_irq_count     +0x20 iabr_count        +0x54 iabr_saved_srr1
 *   +0x10 smi_irq_count
 */
    .p2align 4
_low_vectors_start:
    .org _low_vectors_start + 0x0300
vec_dsi:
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

    .org _low_vectors_start + 0x0600
vec_align:
    lis     3, 0x7FFF
    lis     4, 0xBAD0
    ori     4, 4, 0x0600
    stw     4, 0(3)
1:  b       1b

    .org _low_vectors_start + 0x0700
vec_program:
    mtspr   SPR_SPRG0, 3
    mtspr   SPR_SPRG1, 4
    lis     3, 0x0004
    lwz     4, 0x04(3)
    addi    4, 4, 1
    stw     4, 0x04(3)
    mfspr   4, SPR_SRR1
    stw     4, 0x40(3)
    mfspr   4, SPR_SRR0
    stw     4, 0x44(3)
    addi    4, 4, 4
    mtspr   SPR_SRR0, 4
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
    mfspr   4, SPR_SRR1
    rlwinm  4, 4, 0, 18, 16    /* Return to supervisor mode (clear MSR[PR]) */
    mtspr   SPR_SRR1, 4
    mfspr   3, SPR_SPRG0
    mfspr   4, SPR_SPRG1
    rfi

    /* 0x1000: 603 SW ITLB Miss Handler (TGPR r0..r3 + SRR1[31:28] CR0) */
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
    ori     1, 1, 0x0100
    mtspr   SPR_RPA, 1
    tlbli   0
    stw     1, 4(2)
    rfi
3:  andi.   1, 3, 0x0040
    bne     4f
    mfspr   2, SPR_HASH2
    ori     3, 3, 0x0040
    li      1, 8
    addi    2, 2, -8
    b       1b
4:  b       vec_isi

    /* 0x1100: 603 SW DTLB Load Miss Handler */
    .org _low_vectors_start + 0x1100
vec_dtlb_lmiss:
    lis     2, 0x0004
    stw     4, 0x60(2)         /* Snapshot architectural r4 on DTLB load miss */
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
    ori     1, 1, 0x0100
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

    /* 0x1200: 603 SW DTLB Store Miss Handler (sets R|C) */
    .org _low_vectors_start + 0x1200
vec_dtlb_smiss:
    lis     2, 0x0004
    stw     4, 0x64(2)         /* Snapshot architectural r4 on DTLB store miss */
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
    ori     1, 1, 0x0180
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

    /* 0x1300: 603 Instruction Address Breakpoint Exception */
    .org _low_vectors_start + 0x1300
vec_iabr:
    mtspr   SPR_SPRG0, 3
    mtspr   SPR_SPRG1, 4
    lis     3, 0x0004
    lwz     4, 0x20(3)
    addi    4, 4, 1
    stw     4, 0x20(3)
    mfspr   4, SPR_SRR0
    stw     4, 0x50(3)
    mfspr   4, SPR_SRR1
    stw     4, 0x54(3)
    li      4, 0
    mtspr   SPR_IABR, 4        /* Disarm IABR before rfi replays instruction */
    mfspr   3, SPR_SPRG0
    mfspr   4, SPR_SPRG1
    rfi

    /* 0x1400: 603 System Management Interrupt */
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

/*
 * 1. Back-to-Back Pipeline Forwarding Hazards (EX->EX, MEM->EX, WB->ID)
 *    r3 = 32B-aligned cacheable RAM buffer (0x00050000)
 */
    .text
    .globl asm_test_pipeline_hazards
asm_test_pipeline_hazards:
    /* GPR RAW chain: addi -> add -> xor -> rlwinm -> lwzx -> add -> stw -> lwz */
    lis     4, 0x1111
    stw     4, 16(3)
    li      4, 0x100
    addi    4, 4, 0x23         /* r4 = 0x123 */
    add     5, 4, 4            /* r5 = 0x246 */
    xor     6, 5, 4            /* r6 = 0x365 */
    rlwinm  7, 6, 4, 0, 27     /* r7 = 0x3650 */
    stw     7, 0(3)
    lwz     8, 0(3)            /* Load-use hazard into rA and rB */
    add     9, 8, 7            /* r9 = 0x6CA0 */
    cmplwi  9, 0x6CA0
    bne     1f

    /* Load-use as rB and as base address for lwzx */
    li      10, 4
    stw     10, 4(3)
    lwz     11, 4(3)           /* r11 = 4 */
    lwzx    12, 3, 11          /* Loads buf[1] = 4 */
    add     12, 7, 12          /* r12 = 0x3654 */
    cmplwi  12, 0x3654
    bne     2f

    /* Continuous ALU -> AGU -> load-use -> store -> store-to-load hazard */
    li      4, 2
    addi    4, 4, 2            /* r4 = 4 */
    add     5, 4, 4            /* r5 = 8 */
    xor     6, 5, 4            /* r6 = 12 */
    rlwinm  7, 5, 1, 0, 29     /* r7 = 16 */
    lwzx    8, 3, 7            /* Load-use right after rlwinm: buf[4] = 0x11110000 */
    add     9, 8, 7            /* Load-use hazard right after lwzx: 0x11110010 */
    stw     9, 20(3)           /* Store-data hazard right after add */
    lwz     10, 20(3)          /* Store-to-load same-word hazard */
    lis     11, 0x1111
    ori     11, 11, 0x0010
    cmplw   10, 11
    bne     1f

    /* Explicit EX->EX (dist=1), MEM->EX (dist=2), WB->ID (dist=3) & dist=4 RAW */
    li      4, 0x31
    addi    5, 4, 1            /* dist 1 (EX->EX) = 0x32 */
    li      4, 0x32
    nop
    addi    6, 4, 2            /* dist 2 (MEM->EX) = 0x34 */
    li      4, 0x33
    nop
    nop
    addi    7, 4, 3            /* dist 3 (WB->ID) = 0x36 */
    li      4, 0x34
    nop
    nop
    nop
    addi    8, 4, 4            /* dist 4 = 0x38 */
    add     9, 5, 6
    add     9, 9, 7
    add     9, 9, 8            /* 0x32+0x34+0x36+0x38 = 0xD4 */
    cmplwi  9, 0x00D4
    bne     1f

    /* Load-use distances 1, 2, 3 (MEM->EX, WB->ID) */
    li      4, 0x55
    stw     4, 24(3)
    lwz     5, 24(3)
    addi    6, 5, 1            /* dist 1 after load */
    lwz     7, 24(3)
    nop
    addi    8, 7, 2            /* dist 2 after load */
    lwz     9, 24(3)
    nop
    nop
    addi    10, 9, 3           /* dist 3 after load (WB->ID) */
    add     11, 6, 8
    add     11, 11, 10         /* 0x56+0x57+0x58 = 0x105 */
    cmplwi  11, 0x0105
    bne     1f

    /* Multi-cycle mullw & divw RAW chains */
    li      4, -17
    li      5, 13
    mullw   6, 4, 5            /* -221 */
    addi    7, 6, 221          /* 0 */
    cmpwi   7, 0
    bne     3f

    lis     4, 0x0012
    ori     4, 4, 0x3456       /* 1193046 */
    li      5, 7
    divw    6, 4, 5            /* 170435 = 0x299C3 */
    subf    7, 5, 6            /* 170428 = 0x299BC */
    lis     8, 0x0002
    ori     8, 8, 0x99BC
    cmplw   7, 8
    bne     4f

    /* Store-to-load forwarding: same-word, sub-word, adjacent bytes in 8B DW */
    lis     4, 0xCAFE
    ori     4, 4, 0xBABE
    stw     4, 0(3)
    lwz     5, 0(3)
    cmplw   5, 4
    bne     5f
    lbz     6, 1(3)
    cmplwi  6, 0xFE
    bne     6f
    lhz     7, 2(3)
    cmplwi  7, 0xBABE
    bne     7f

    li      4, 0
    stw     4, 0(3)
    stw     4, 4(3)
    li      5, 0x11
    li      6, 0x22
    li      7, 0x33
    li      8, 0x44
    stb     5, 0(3)
    stb     6, 1(3)
    sth     7, 2(3)            /* DW0 lo = 0x11220033 */
    stb     8, 4(3)
    stb     5, 7(3)            /* DW1 = 0x44000011 */
    lwz     9, 0(3)
    lwz     10, 4(3)
    lis     11, 0x1122
    ori     11, 11, 0x0033
    cmplw   9, 11
    bne     8f
    lis     11, 0x4400
    ori     11, 11, 0x0011
    cmplw   10, 11
    bne     8f

    /* Same 32B cache line back-to-back stw/stb -> lwz across all 8 words */
    lis     4, 0x1020
    ori     4, 4, 0x3040
    addi    5, 4, 1
    addi    6, 4, 2
    addi    7, 4, 3
    stw     4, 0(3)
    stw     5, 4(3)
    stw     6, 8(3)
    stw     7, 12(3)
    stw     4, 16(3)
    stw     5, 20(3)
    stw     6, 24(3)
    stw     7, 28(3)
    li      8, 0x99
    stb     8, 17(3)           /* Byte 1 inside word at +16 -> 0x10993040 */
    lwz     9, 16(3)
    lwz     10, 28(3)
    lwz     11, 12(3)
    lwz     12, 0(3)
    lis     8, 0x1099
    ori     8, 8, 0x3040
    cmplw   9, 8
    bne     9f
    cmplw   10, 7
    bne     9f
    cmplw   11, 7
    bne     9f
    cmplw   12, 4
    bne     9f

    /* Unaligned store-to-load straddling 8B boundary (+6) */
    lis     4, 0xDE12
    ori     4, 4, 0x34AD
    stw     4, 6(3)
    lwz     5, 6(3)
    cmplw   5, 4
    bne     10f
    lbz     6, 8(3)
    cmplwi  6, 0x34
    bne     10f
    lhz     7, 7(3)
    cmplwi  7, 0x1234
    bne     10f

    li      3, 0
    blr
1:  li      3, 0x1101; blr
2:  li      3, 0x1102; blr
3:  li      3, 0x1103; blr
4:  li      3, 0x1104; blr
5:  li      3, 0x1105; blr
6:  li      3, 0x1106; blr
7:  li      3, 0x1107; blr
8:  li      3, 0x1108; blr
9:  li      3, 0x1109; blr
10: li      3, 0x110A; blr

/*
 * 2. CR, XER, LR & CTR Pipeline Hazards
 */
    .globl asm_test_cr_xer_ctrl_hazards
asm_test_cr_xer_ctrl_hazards:
    mflr    0
    stwu    1, -16(1)
    stw     0, 8(1)

    /* cmpw -> beq (not-taken then taken back-to-back) */
    li      4, 5
    li      5, 6
    cmpw    4, 5
    beq     fail_1201
    li      5, 5
    cmpw    4, 5
    beq     1f
    b       fail_1202
1:
    /* andi. -> bne */
    li      4, 0x55
    andi.   6, 4, 0xAA
    bne     fail_1203
    andi.   6, 4, 0x10
    bne     2f
    b       fail_1204
2:
    /* addic -> adde -> addze -> subfze */
    li      4, -1
    li      5, 10
    li      6, 20
    addic   7, 4, 5            /* r7 = 4, CA = 1 */
    adde    8, 5, 6            /* r8 = 10 + 20 + 1 = 31, CA = 0 */
    addze   9, 5               /* r9 = 10 + 0 = 10, CA = 0 */
    subfze  10, 5              /* r10 = ~10 + 0 = -11, CA = 0 */
    cmpwi   7, 4
    bne     fail_1205
    cmpwi   8, 31
    bne     fail_1205
    cmpwi   9, 10
    bne     fail_1205
    cmpwi   10, -11
    bne     fail_1205

    /* Continuous all-CA=1 chain: addic -> adde -> addze -> subfze -> addze */
    addic   7, 4, 1            /* 0xFFFFFFFF + 1 = 0, CA = 1 */
    adde    8, 4, 7            /* 0xFFFFFFFF + 0 + 1 = 0, CA = 1 */
    addze   9, 4               /* 0xFFFFFFFF + 0 + 1 = 0, CA = 1 */
    subfze  10, 8              /* ~0 + 0 + 1 = 0, CA = 1 */
    addze   11, 10             /* 0 + 0 + 1 = 1, CA = 0 */
    or      12, 8, 9
    or      12, 12, 10
    cmpwi   12, 0
    bne     fail_1206
    cmpwi   11, 1
    bne     fail_1206

    /* Back-to-back mfspr SPR_XER & mfcr reads */
    addic   7, 4, 2            /* CA = 1 */
    mfspr   8, SPR_XER
    andis.  8, 8, 0x2000
    beq     fail_1206
    mfcr    9
    andis.  9, 9, 0x4000       /* CR0[GT] set by andis. (0x2000 > 0) */
    beq     fail_1206

    /* sraw -> addze back-to-back */
    li      4, -3
    li      5, 1
    li      6, 100
    sraw    7, 4, 5            /* -2, CA = 1 */
    addze   8, 6               /* 101 */
    li      4, -4
    li      5, 2
    sraw    7, 4, 5            /* -1, CA = 0 */
    addze   9, 6               /* 100 */
    cmpwi   8, 101
    bne     fail_1207
    cmpwi   9, 100
    bne     fail_1207

    /* mtcrf -> crxor -> bc */
    lis     4, 0xA000          /* CR0 = 0b1010 (LT=1, GT=0, EQ=1, SO=0) */
    mtcrf   0x80, 4
    crxor   2, 0, 2            /* CR0[EQ] = 1 ^ 1 = 0 */
    bc      12, 2, fail_1208
    crxor   2, 0, 2            /* CR0[EQ] = 1 ^ 0 = 1 */
    bc      12, 2, 3f
    b       fail_1209
3:
    /* mcrxr -> bc */
    li      4, 0
    mtspr   SPR_XER, 4
    lis     4, 0x7FFF
    ori     4, 4, 0xFFFF
    li      5, 1
    addo    6, 4, 5            /* Sets XER[SO]=1, XER[OV]=1 */
    li      4, -1
    addic   6, 4, 1            /* Sets XER[CA]=1 while preserving SO=1 */
    .long   0x7C800400         /* mcrxr cr1: CR1={SO,OV,CA,0}, clears XER[31:28] */
    bc      12, 4, 4f          /* CR1[LT] = SO */
    b       fail_120A
4:  bc      12, 5, 5f          /* CR1[GT] = OV */
    b       fail_120A
5:  bc      12, 6, 6f          /* CR1[EQ] = CA */
    b       fail_120A
6:  .long   0x7D000400         /* mcrxr cr2: prior mcrxr must have cleared XER[31:28] */
    bc      4, 8, 7f           /* CR2[LT] == 0 */
    b       fail_120B
7:  bc      4, 10, 8f          /* CR2[EQ] == 0 */
    b       fail_120B
8:
    /* mtlr -> blr back-to-back */
    bl      9f
9:  mflr    4
    addi    4, 4, 20           /* +0:mflr +4:addi +8:mtlr +12:blr +16:b fail +20:li */
    mtlr    4
    blr
    b       fail_120C
    li      5, 0x5A
    cmpwi   5, 0x5A
    bne     fail_120C

    /* mtctr -> bdnz & mtctr -> bctr */
    li      4, 7
    li      5, 0
    mtctr   4
10: addi    5, 5, 3
    bdnz    10b
    cmpwi   5, 21
    bne     fail_120D

    lis     4, 11f@h
    ori     4, 4, 11f@l
    li      5, 0
    mtctr   4
    bctr
    li      5, 99
    b       fail_120E
11: cmpwi   5, 0
    bne     fail_120E

    li      3, 0
    b       99f
fail_1201: li 3, 0x1201; b 99f
fail_1202: li 3, 0x1202; b 99f
fail_1203: li 3, 0x1203; b 99f
fail_1204: li 3, 0x1204; b 99f
fail_1205: li 3, 0x1205; b 99f
fail_1206: li 3, 0x1206; b 99f
fail_1207: li 3, 0x1207; b 99f
fail_1208: li 3, 0x1208; b 99f
fail_1209: li 3, 0x1209; b 99f
fail_120A: li 3, 0x120A; b 99f
fail_120B: li 3, 0x120B; b 99f
fail_120C: li 3, 0x120C; b 99f
fail_120D: li 3, 0x120D; b 99f
fail_120E: li 3, 0x120E
99:
    lwz     0, 8(1)
    addi    1, 1, 16
    mtlr    0
    blr

/*
 * 3. BTB / Branch Mispredict Torture
 *    r3 = expected jump-table accumulator after 40 iterations
 */
    .globl asm_test_btb_torture
asm_test_btb_torture:
    mflr    0
    stwu    1, -16(1)
    stw     0, 8(1)

    /* Loop 1: alternating taken/not-taken every iteration (64 iters -> 32*3 + 32*7 = 320) */
    li      4, 0
    li      5, 0
    li      6, 64
1:  andi.   7, 4, 1
    beq     2f
    addi    5, 5, 7
    b       3f
2:  addi    5, 5, 3
3:  addi    4, 4, 1
    cmplw   4, 6
    blt     1b
    cmpwi   5, 320
    bne     fail_1301

    /* Loop 2: 2-taken, 1-not-taken period-3 loop (60 iters -> 20 * 21 = 420) */
    li      4, 0
    li      5, 0
    li      7, 60
    mtctr   7
4:  cmpwi   4, 2
    beq     5f
    addi    5, 5, 5
    addi    4, 4, 1
    b       6f
5:  addi    5, 5, 11
    li      4, 0
6:  bdnz    4b
    cmpwi   5, 420
    bne     fail_1302

    /* Loop 3: indirect bctr jump table switching target every iteration (40 iters) */
    lis     9, _btb_jtab@h
    ori     9, 9, _btb_jtab@l
    li      4, 0
    li      5, 0x1234
    li      6, 40
7:  rlwinm  7, 4, 2, 28, 29    /* (i & 3) * 4 */
    lwzx    8, 9, 7
    mtctr   8
    bctr
_btb_jt0:
    addi    5, 5, 11
    b       8f
_btb_jt1:
    xori    5, 5, 0x1357
    b       8f
_btb_jt2:
    mulli   5, 5, 3
    b       8f
_btb_jt3:
    addi    5, 5, -5
8:  addi    4, 4, 1
    cmplw   4, 6
    blt     7b
    cmplw   5, 3
    bne     fail_1303

    /* Nested bl & bctrl link-address verification (saved in r7/r8/r9, stack untouched) */
    li      5, 0
    bl      _btb_lvl1
_btb_ret0:
    cmpwi   5, 4
    bne     fail_1304

    lis     4, _btb_leaf_bctrl@h
    ori     4, 4, _btb_leaf_bctrl@l
    mtctr   4
    bctrl
_btb_ret_bctrl:
    cmpwi   5, 5
    bne     fail_1305

    li      3, 0
    b       99f

_btb_lvl1:
    mflr    7
    lis     11, _btb_ret0@h
    ori     11, 11, _btb_ret0@l
    cmplw   7, 11
    bne     fail_1304
    addi    5, 5, 1
    bl      _btb_lvl2
_btb_ret1:
    mtlr    7
    addi    5, 5, 1
    blr

_btb_lvl2:
    mflr    8
    lis     11, _btb_ret1@h
    ori     11, 11, _btb_ret1@l
    cmplw   8, 11
    bne     fail_1304
    addi    5, 5, 1
    bl      _btb_lvl3
_btb_ret2:
    mtlr    8
    blr

_btb_lvl3:
    mflr    9
    lis     11, _btb_ret2@h
    ori     11, 11, _btb_ret2@l
    cmplw   9, 11
    bne     fail_1304
    addi    5, 5, 1
    blr

_btb_leaf_bctrl:
    mflr    10
    lis     11, _btb_ret_bctrl@h
    ori     11, 11, _btb_ret_bctrl@l
    cmplw   10, 11
    bne     fail_1305
    addi    5, 5, 1
    blr

fail_1301: li 3, 0x1301; b 99f
fail_1302: li 3, 0x1302; b 99f
fail_1303: li 3, 0x1303; b 99f
fail_1304: li 3, 0x1304; b 99f
fail_1305: li 3, 0x1305
99:
    lwz     0, 8(1)
    addi    1, 1, 16
    mtlr    0
    blr

    .section .rodata
    .p2align 2
_btb_jtab:
    .long   _btb_jt0
    .long   _btb_jt1
    .long   _btb_jt2
    .long   _btb_jt3
_fp_const_vals:
    .long   0x40200000         /* +2.5f */
    .long   0xC0190000, 0x00000000 /* -6.25 */
    .text

/*
 * 4. Update-Form Load/Store Chains
 *    r3 = 32B-aligned RAM buffer (0x00051000)
 */
    .globl asm_test_update_forms
asm_test_update_forms:
    /* stwu / lwzu chains */
    mr      12, 3
    mr      4, 3
    lis     5, 0x1122
    ori     5, 5, 0x3344
    addi    6, 5, 1
    addi    7, 5, 2
    stwu    5, 4(4)            /* buf+4 */
    stwu    6, 4(4)            /* buf+8 */
    stwu    7, 4(4)            /* buf+12 */
    addi    8, 12, 12
    cmplw   4, 8
    bne     fail_1401
    lwz     9, 0(4)            /* buf+12 == r7 */
    cmplw   9, 7
    bne     fail_1401
    lwzu    9, -4(4)           /* buf+8 == r6 */
    cmplw   9, 6
    bne     fail_1402
    lwzu    9, -4(4)           /* buf+4 == r5 */
    cmplw   9, 5
    bne     fail_1402
    lwzu    9, -4(4)           /* buf+0 */
    cmplw   4, 12
    bne     fail_1402

    /* stbu / lbzu chains */
    mr      4, 12
    li      5, 0xA1
    li      6, 0xB2
    li      7, 0xC3
    stbu    5, 1(4)
    stbu    6, 1(4)
    stbu    7, 1(4)
    addi    8, 12, 3
    cmplw   4, 8
    bne     fail_1403
    mr      4, 12
    lbzu    9, 1(4)
    lbzu    10, 1(4)
    lbzu    11, 1(4)
    cmplwi  9, 0xA1
    bne     fail_1404
    cmplwi  10, 0xB2
    bne     fail_1404
    cmplwi  11, 0xC3
    bne     fail_1404
    cmplw   4, 8
    bne     fail_1404

    /* sthu / lhzu / lhau chains */
    addi    4, 12, 16
    li      5, -32767          /* 0xFFFF8001 -> low 16b 0x8001 */
    li      6, 0x7FFF
    sthu    5, 2(4)            /* buf+18 */
    sthu    6, 2(4)            /* buf+20 */
    addi    8, 12, 20
    cmplw   4, 8
    bne     fail_1405
    addi    4, 12, 16
    lhzu    9, 2(4)            /* 0x00008001 */
    lhau    10, 2(4)           /* 0x00007FFF */
    cmplwi  9, 0x8001
    bne     fail_1406
    cmplwi  10, 0x7FFF
    bne     fail_1406
    addi    4, 12, 16
    lhau    9, 2(4)            /* Sign-extended 0xFFFF8001 */
    lis     8, 0xFFFF
    ori     8, 8, 0x8001
    cmplw   9, 8
    bne     fail_1407

    /* stwux / lwzux chains (positive and negative index) */
    addi    4, 12, 32
    li      5, 8
    li      6, -4
    lis     7, 0x5566
    ori     7, 7, 0x7788
    lis     8, 0x99AA
    ori     8, 8, 0xBBCC
    stwux   7, 4, 5            /* buf+40 */
    stwux   8, 4, 6            /* buf+36 */
    addi    9, 12, 36
    cmplw   4, 9
    bne     fail_1408
    addi    4, 12, 32
    lwzux   10, 4, 5           /* buf+40 == r7 */
    lwzux   11, 4, 6           /* buf+36 == r8 */
    cmplw   10, 7
    bne     fail_1409
    cmplw   11, 8
    bne     fail_1409
    cmplw   4, 9
    bne     fail_1409

    /* stfsu / stfdu / lfsu / lfdu chains */
    lis     11, _fp_const_vals@h
    ori     11, 11, _fp_const_vals@l
    lfs     1, 0(11)           /* f1 = +2.5f */
    lfd     2, 4(11)           /* f2 = -6.25 */
    addi    4, 12, 48
    stfsu   1, 4(4)            /* buf+52 */
    stfdu   2, 8(4)            /* buf+60 */
    addi    8, 12, 60
    cmplw   4, 8
    bne     fail_140A
    addi    4, 12, 48
    lfsu    3, 4(4)
    lfdu    4, 8(4)
    cmplw   4, 8
    bne     fail_140B
    fcmpu   0, 3, 1
    bne     fail_140C
    fcmpu   0, 4, 2
    bne     fail_140D

    li      3, 0
    blr
fail_1401: li 3, 0x1401; blr
fail_1402: li 3, 0x1402; blr
fail_1403: li 3, 0x1403; blr
fail_1404: li 3, 0x1404; blr
fail_1405: li 3, 0x1405; blr
fail_1406: li 3, 0x1406; blr
fail_1407: li 3, 0x1407; blr
fail_1408: li 3, 0x1408; blr
fail_1409: li 3, 0x1409; blr
fail_140A: li 3, 0x140A; blr
fail_140B: li 3, 0x140B; blr
fail_140C: li 3, 0x140C; blr
fail_140D: li 3, 0x140D; blr

/*
 * 5. IABR Scratch Pointer & Active Breakpoint + Self-Modifying Code (real mode)
 */
    .globl asm_test_iabr_and_smc
asm_test_iabr_and_smc:
    mflr    0
    stwu    1, -16(1)
    stw     0, 8(1)

    /* Seed RAM function at aligned 0x00123450: li r3, 0x4242; blr */
    lis     10, 0x0012
    ori     10, 10, 0x3450
    lis     4, 0x3860
    ori     4, 4, 0x4242       /* li r3, 0x4242 */
    lis     5, 0x4E80
    ori     5, 5, 0x0020       /* blr */
    stw     4, 0(10)
    stw     5, 4(10)
    dcbst   0, 10
    sync
    icbi    0, 10
    sync
    isync

    /* Zero iabr_count (0x00040020) */
    lis     11, 0x0004
    li      4, 0
    stw     4, 0x20(11)
    stw     4, 0x50(11)

    /* Write aligned 0x00123450 (BE=0) to IABR as kernel scratch pointer */
    mtspr   SPR_IABR, 10
    isync
    mfspr   6, SPR_IABR
    cmplw   6, 10
    bne     fail_1501

    /* Execute at 0x00123450 with BE=0 -> must NOT take 0x1300 */
    li      3, 0
    mtctr   10
    bctrl
    cmplwi  3, 0x4242
    bne     fail_1502
    lwz     6, 0x20(11)
    cmpwi   6, 0
    bne     fail_1503

    /* Arm IABR = 0x00123450 | 2 (BE=1, TE=0 for MSR[IR]=0) -> must fire 0x1300 */
    ori     4, 10, 2
    mtspr   SPR_IABR, 4
    isync
    mfspr   6, SPR_IABR
    cmplw   6, 4
    bne     fail_1504

    li      3, 0
    mtctr   10
    bctrl
    cmplwi  3, 0x4242
    bne     fail_1505
    lwz     6, 0x20(11)
    cmpwi   6, 1
    bne     fail_1506
    lwz     6, 0x50(11)        /* SRR0 captured by 0x1300 */
    cmplw   6, 10
    bne     fail_1507
    mfspr   6, SPR_IABR        /* Disarmed inside vec_iabr */
    cmpwi   6, 0
    bne     fail_1508

    /* Self-modifying code on already-cached I$ line at 0x00230000 */
    lis     10, 0x0023
    lis     5, 0x4E80
    ori     5, 5, 0x0020       /* blr */

    /* Warm I$ with li r3, 0x1111; blr */
    lis     4, 0x3860
    ori     4, 4, 0x1111
    stw     4, 0(10)
    stw     5, 4(10)
    dcbst   0, 10
    sync
    icbi    0, 10
    sync
    isync
    mtctr   10
    bctrl
    cmplwi  3, 0x1111
    bne     fail_1509

    /* Patch hot I$ line -> li r3, 0x1234; blr via dcbst -> sync -> icbi -> sync -> isync */
    lis     4, 0x3860
    ori     4, 4, 0x1234
    stw     4, 0(10)
    dcbst   0, 10
    sync
    icbi    0, 10
    sync
    isync
    mtctr   10
    bctrl
    cmplwi  3, 0x1234
    bne     fail_150A

    /* Patch hot I$ line -> li r3, 0x5678; blr via dcbf -> sync -> icbi -> isync */
    lis     4, 0x3860
    ori     4, 4, 0x5678
    stw     4, 0(10)
    dcbf    0, 10
    sync
    icbi    0, 10
    isync
    mtctr   10
    bctrl
    cmplwi  3, 0x5678
    bne     fail_150B

    li      3, 0
    b       99f
fail_1501: li 3, 0x1501; b 99f
fail_1502: li 3, 0x1502; b 99f
fail_1503: li 3, 0x1503; b 99f
fail_1504: li 3, 0x1504; b 99f
fail_1505: li 3, 0x1505; b 99f
fail_1506: li 3, 0x1506; b 99f
fail_1507: li 3, 0x1507; b 99f
fail_1508: li 3, 0x1508; b 99f
fail_1509: li 3, 0x1509; b 99f
fail_150A: li 3, 0x150A; b 99f
fail_150B: li 3, 0x150B
99:
    lwz     0, 8(1)
    addi    1, 1, 16
    mtlr    0
    blr

/*
 * 6. twi EXC_PROGRAM SRR1[18:16] Check (MSR[ILE]=0)
 */
    .globl asm_test_twi_srr1
asm_test_twi_srr1:
    mfmsr   4
    andis.  5, 4, 0x0001       /* MSR[ILE] must be 0 */
    bne     fail_1601

    lis     6, 0x0004
    li      7, 0
    stw     7, 0x40(6)
    lwz     8, 0x04(6)         /* program_trap_count before */

    /* Non-trapping twi must not increment trap count */
    li      3, 5
    twi     4, 3, 6
    lwz     9, 0x04(6)
    cmplw   9, 8
    bne     fail_1602

    /* Trapping twi -> 0x0700 saves SRR1 with SRR1[18:16] == 3'b010 (0x00020000) */
    twi     4, 3, 5
    lwz     9, 0x04(6)
    addi    8, 8, 1
    cmplw   9, 8
    bne     fail_1603

    lwz     10, 0x40(6)        /* saved SRR1 */
    andis.  11, 10, 0x000F     /* bits [19:16] */
    lis     12, 0x0002
    cmplw   11, 12
    bne     fail_1604

    /* Lower 16 bits of SRR1 must match MSR[15:0] */
    andi.   11, 10, 0xFFFF
    andi.   12, 4, 0xFFFF
    cmplw   11, 12
    bne     fail_1605

    li      3, 0
    blr
fail_1601: li 3, 0x1601; blr
fail_1602: li 3, 0x1602; blr
fail_1603: li 3, 0x1603; blr
fail_1604: li 3, 0x1604; blr
fail_1605: li 3, 0x1605; blr

/*
 * 6b. Timebase SPR Readback (Supervisor mfspr 284/285 vs User-Mode Trap)
 */
    .globl asm_test_timebase_sprs
asm_test_timebase_sprs:
    lis     4, 0x1357
    ori     4, 4, 0x9BDF
    lis     5, 0x8765
    ori     5, 5, 0x4320
    mtspr   285, 4
    mtspr   284, 5
    isync

    mfspr   6, 285
    mfspr   7, 284
    mfspr   8, 269
    mfspr   9, 268
    mftbu   10
    mftb    11

    cmplw   6, 4
    bne     fail_1651
    cmplw   8, 4
    bne     fail_1652
    cmplw   10, 4
    bne     fail_1653
    subf    12, 5, 7
    cmplwi  12, 64
    bgt     fail_1654
    subf    12, 7, 9
    cmplwi  12, 64
    bgt     fail_1655
    subf    12, 7, 11
    cmplwi  12, 64
    bgt     fail_1656

    /* Enter user mode (MSR[PR]=1) in real mode and verify 268/269 work while 284/285 trap */
    lis     6, 0x0004
    lwz     8, 0x04(6)
    mfmsr   4
    ori     5, 4, 0x4000
    mtmsr   5
    isync

    mftbu   10
    mfspr   11, 268
    lis     7, 0x1357
    ori     7, 7, 0x9BDF
    cmplw   10, 7
    bne     user_tb_fail

    li      7, 0
    stw     7, 0x40(6)
    mfspr   10, 284            /* Must trap to 0x0700 (SRR1[18]=1) */
    lwz     9, 0x04(6)
    addi    8, 8, 1
    cmplw   9, 8
    bne     user_tb_fail
    lwz     10, 0x40(6)
    andis.  10, 10, 0x000F
    lis     11, 0x0004
    cmplw   10, 11
    bne     user_tb_fail

    li      7, 0
    stw     7, 0x40(6)
    mfspr   10, 285            /* Must trap to 0x0700 (SRR1[18]=1) */
    lwz     9, 0x04(6)
    addi    8, 8, 1
    cmplw   9, 8
    bne     user_tb_fail

    sc                         /* Return to supervisor mode */
    li      3, 0
    blr
user_tb_fail:
    sc
    li      3, 0x1657
    blr
fail_1651: li 3, 0x1651; blr
fail_1652: li 3, 0x1652; blr
fail_1653: li 3, 0x1653; blr
fail_1654: li 3, 0x1654; blr
fail_1655: li 3, 0x1655; blr
fail_1656: li 3, 0x1656; blr

/*
 * 7. Configure BATs + SDR1 + SRs and Enable MSR[IR|DR] (keeping MSR[ILE]=0)
 */
    .globl asm_enable_mmu
asm_enable_mmu:
    /* IBAT0/DBAT0: 0x00000000..0x003FFFFF (4 MB) -> 1:1 M=1 RW */
    li      3, (0x1F << 2) | 0x3
    li      4, 0x00000012
    mtspr   SPR_IBAT0L, 4
    mtspr   SPR_IBAT0U, 3
    mtspr   SPR_DBAT0L, 4
    mtspr   SPR_DBAT0U, 3

    /* DBAT1: 0x7F800000..0x7FFFFFFF (8 MB) -> 1:1 CI+G RW */
    lis     3, 0x7F80
    ori     3, 3, (0x3F << 2) | 0x3
    lis     4, 0x7F80
    ori     4, 4, 0x002A
    mtspr   SPR_DBAT1L, 4
    mtspr   SPR_DBAT1U, 3

    /* DBAT2: 0x80000000..0x807FFFFF (8 MB) -> 1:1 CI+G RW */
    lis     3, 0x8000
    ori     3, 3, (0x3F << 2) | 0x3
    lis     4, 0x8000
    ori     4, 4, 0x002A
    mtspr   SPR_DBAT2L, 4
    mtspr   SPR_DBAT2U, 3

    /* IBAT1 & DBAT3: ROM 0xFFF00000..0xFFFFFFFF (1 MB) */
    lis     3, 0xFFF0
    ori     3, 3, (0x07 << 2) | 0x3
    lis     4, 0xFFF0
    ori     4, 4, 0x0002
    mtspr   SPR_IBAT1U, 4
    mtspr   SPR_IBAT1L, 4
    mtspr   SPR_IBAT1U, 3
    mtspr   SPR_DBAT3L, 4
    mtspr   SPR_DBAT3U, 3

    /* SDR1 = 0x00100000 (64 KB HTAB at 1 MB) */
    lis     3, 0x0010
    mtspr   SPR_SDR1, 3

    li      3, 0x0123
    mtsr    2, 3
    li      3, 0x0456
    mtsr    3, 3
    sync
    isync

    mfmsr   3
    ori     3, 3, 0x0030       /* MSR_IR | MSR_DR */
    mtmsr   3
    isync
    blr

/*
 * 8. Page-Crossing Update-Form Fault Rollback Torture
 *    r3 = va_page0 (0x20010000), r4 = va_page1 (0x20011000)
 *    Tests lwzu r5, 4094(r4) across DTLB_LMISS and stwu r5, 4094(r4) across DTLB_SMISS
 */
    .globl asm_test_update_fault_rollback
asm_test_update_fault_rollback:
    mr      10, 3              /* va_page0 */
    mr      11, 4              /* va_page1 */

    /* Case A: lwzu r5, 4094(r4) */
    tlbie   10
    tlbie   11
    sync
    tlbsync

    /* Populate ONLY page 0 in DTLB; page 1 remains unmapped */
    lwz     6, 0(10)

    lis     12, 0x0004
    lwz     8, 0x18(12)        /* dtlb_lmiss_count before */

    mr      4, 10
    lwzu    5, 4094(4)         /* Beat 0 hits page 0, Beat 1 takes 0x1100 on page 1 */

    /* Replay must not double-increment r4, and fault handler must see un-incremented r4 */
    lwz     9, 0x60(12)        /* r4 captured inside 0x1100 handler */
    cmplw   9, 10
    bne     fail_1701
    addi    7, 10, 4094
    cmplw   4, 7
    bne     fail_1701
    lis     9, 0xAABB
    ori     9, 9, 0xCCDD
    cmplw   5, 9
    bne     fail_1702
    lwz     9, 0x18(12)
    addi    8, 8, 1
    cmplw   9, 8
    bne     fail_1703

    /* Case B: stwu r5, 4094(r4) */
    tlbie   10
    tlbie   11
    sync
    tlbsync

    /* Populate ONLY page 0 in DTLB with C=1; page 1 remains unmapped */
    li      6, 0
    stw     6, 0(10)

    lwz     8, 0x1C(12)        /* dtlb_smiss_count before */

    mr      4, 10
    lis     5, 0x1122
    ori     5, 5, 0x3344
    stwu    5, 4094(4)         /* Beat 0 hits page 0, Beat 1 takes 0x1200 on page 1 */

    lwz     9, 0x64(12)        /* r4 captured inside 0x1200 handler */
    cmplw   9, 10
    bne     fail_1704
    addi    7, 10, 4094
    cmplw   4, 7
    bne     fail_1704
    lwz     9, 0x1C(12)
    addi    8, 8, 1
    cmplw   9, 8
    bne     fail_1705

    lwz     6, 0(4)            /* Verify stored word at 0x20010FFE */
    cmplw   6, 5
    bne     fail_1706
    lbz     6, 4093(10)        /* Guard byte at +0xFFD == 0x55 */
    cmplwi  6, 0x55
    bne     fail_1707
    lbz     6, 2(11)           /* Guard byte at page1+2 == 0x66 */
    cmplwi  6, 0x66
    bne     fail_1708

    li      3, 0
    blr
fail_1701: li 3, 0x1701; blr
fail_1702: li 3, 0x1702; blr
fail_1703: li 3, 0x1703; blr
fail_1704: li 3, 0x1704; blr
fail_1705: li 3, 0x1705; blr
fail_1706: li 3, 0x1706; blr
fail_1707: li 3, 0x1707; blr
fail_1708: li 3, 0x1708; blr

/*
 * 9. Mapped-Page dcbf & SMC Helper
 *    r3 = VA 0x20000000 (RW mapped, C=1)
 *    r4 = VA 0x30002000 (RWX mapped, C=1)
 */
    .globl asm_test_mapped_dcbf_and_smc
asm_test_mapped_dcbf_and_smc:
    mflr    0
    stwu    1, -16(1)
    stw     0, 8(1)

    /* dcbf on valid mapped RW page must flush cleanly without faulting */
    lis     5, 0xA1B2
    ori     5, 5, 0xC3D4
    stw     5, 0(3)
    dcbf    0, 3
    sync
    lwz     6, 0(3)
    cmplw   6, 5
    bne     fail_1801

    /* Mapped SMC on VA 0x30002000: call -> patch -> dcbf/sync/icbi/isync -> call */
    mr      10, 4
    mtctr   10
    bctrl
    cmplwi  3, 0x1234
    bne     fail_1802

    /* Verify IABR TE=0 does NOT match when MSR[IR]=1, then TE=1 DOES match */
    lis     11, 0x0004
    ori     5, 10, 2           /* BE=1, TE=0 */
    mtspr   SPR_IABR, 5
    isync
    mtctr   10
    bctrl
    cmplwi  3, 0x1234
    bne     fail_1802
    lwz     6, 0x20(11)
    cmpwi   6, 1
    bne     fail_1802

    ori     5, 10, 3           /* BE=1, TE=1 for MSR[IR]=1 */
    mtspr   SPR_IABR, 5
    isync
    mtctr   10
    bctrl
    cmplwi  3, 0x1234
    bne     fail_1802
    lwz     6, 0x20(11)
    cmpwi   6, 2
    bne     fail_1802
    lwz     6, 0x50(11)
    cmplw   6, 10
    bne     fail_1802

    lis     5, 0x3860
    ori     5, 5, 0x5678       /* li r3, 0x5678 */
    stw     5, 0(10)
    dcbf    0, 10
    sync
    icbi    0, 10
    isync
    mtctr   10
    bctrl
    cmplwi  3, 0x5678
    bne     fail_1803

    li      3, 0
    b       99f
fail_1801: li 3, 0x1801; b 99f
fail_1802: li 3, 0x1802; b 99f
fail_1803: li 3, 0x1803
99:
    lwz     0, 8(1)
    addi    1, 1, 16
    mtlr    0
    blr
