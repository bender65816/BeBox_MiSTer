// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  test_bebox_io.c -- Bare-Metal Full-System BeBox I/O Regression ROM
//
//  Verifies through live CPU0 + L1/L2 caches + MPC105 + PCI/ISA fabric:
//    1. SCSI HDD Mode Sense (Pages 0x03, 0x04, 0x3F, DBD=1)
//    2. Multi-sector SCSI HDD WRITE(10) + VERIFY(10) + interleaved CD READ(10)
//       + HDD READ(10) across all 512 bytes/sector (0..511) & L1 D$ DMA snoop
//    3. SCSI LBA bounds check (SK=0x05, ASC=0x21) & CD START STOP UNIT eject/load
//    4. Empty FDC (LOCK/DUMPREG/RECAL), Secondary IDE fast-fail, GeekPort ADC
//       channel 6 board revision, and CS4231A DMA Ch 6 16-bit BE stereo audio
//============================================================================

#include <stdint.h>

__asm__(
    ".section .text.reset, \"ax\"\n"
    ".globl _reset_entry\n"
    "_reset_entry:\n"
    "    li      0, -1\n"
    "    mtspr   22, 0\n"
    "    lis     10, 0x8000\n"
    "    ori     11, 10, 0x0CF8\n"
    "    ori     12, 10, 0x0CFC\n"
    "    lis     3, 0x8000\n"
    "    ori     3, 3, 0x00A8\n"
    "    stwbrx  3, 0, 11\n"
    "    sync\n"
    "    lwbrx   4, 0, 12\n"
    "    andi.   5, 4, 0x8000\n"
    "    bne     1f\n"
    "    lis     3, 0x8000\n"
    "    ori     3, 3, 0x0080\n"
    "    stwbrx  3, 0, 11\n"
    "    li      4, 0x00\n"
    "    stb     4, 0(12)\n"
    "    lis     3, 0x8000\n"
    "    ori     3, 3, 0x0090\n"
    "    stwbrx  3, 0, 11\n"
    "    li      4, 0x0F\n"
    "    stb     4, 0(12)\n"
    "    lis     3, 0x8000\n"
    "    ori     3, 3, 0x00A0\n"
    "    stwbrx  3, 0, 11\n"
    "    li      4, 0x01\n"
    "    stb     4, 0(12)\n"
    "    lis     3, 0x8000\n"
    "    ori     3, 3, 0x00F0\n"
    "    stwbrx  3, 0, 11\n"
    "    lwbrx   4, 0, 12\n"
    "    oris    4, 4, 0x0008\n"
    "    stwbrx  4, 0, 12\n"
    "    sync\n"
    "    li      3, 0\n"
    "    ori     3, 3, 0xCC00\n"
    "    mtspr   1008, 3\n"
    "    isync\n"
    "    li      3, 0\n"
    "    ori     3, 3, 0xC000\n"
    "    mtspr   1008, 3\n"
    "    isync\n"
    "    lis     1, 0x000F\n"
    "    ori     1, 1, 0xE000\n"
    "    bl      c_io_main\n"
    "1:  b       1b\n"
);

#pragma clang attribute push (__attribute__((minsize)), apply_to=function)

static inline void eieio(void) { __asm__ volatile("eieio" ::: "memory"); }
static inline void sync_mem(void) { __asm__ volatile("sync" ::: "memory"); }

static __attribute__((noinline)) void out8(uint16_t port, uint8_t val) {
    *(volatile uint8_t *)(0x80000000U + port) = val;
    eieio();
}

static __attribute__((noinline)) uint8_t in8(uint16_t port) {
    uint8_t v = *(volatile uint8_t *)(0x80000000U + port);
    eieio();
    return v;
}

static inline void out16_be(uint16_t port, uint16_t val) {
    *(volatile uint16_t *)(0x80000000U + port) = val;
    eieio();
}

static inline uint16_t in16_be(uint16_t port) {
    uint16_t v = *(volatile uint16_t *)(0x80000000U + port);
    eieio();
    return v;
}

static __attribute__((noinline, minsize)) void stwbrx(volatile void *addr, uint32_t val) {
    __asm__ volatile("stwbrx %0, 0, %1; sync" :: "r"(val), "r"(addr) : "memory");
}

static __attribute__((noinline, minsize)) uint32_t lwbrx(const volatile void *addr) {
    uint32_t v;
    __asm__ volatile("lwbrx %0, 0, %1; sync" : "=r"(v) : "r"(addr) : "memory");
    return v;
}

static inline uint32_t tb_read(void) {
    uint32_t v;
    __asm__ volatile("mftb %0" : "=r"(v));
    return v;
}

static __attribute__((noinline, minsize)) void delay_tb(uint32_t ticks) {
    uint32_t start = tb_read();
    while ((uint32_t)(tb_read() - start) < ticks) {}
}

static __attribute__((noinline, minsize)) void vga_idx_wr(uint16_t port, uint8_t idx, uint8_t val) {
    out8(port, idx);
    out8((uint16_t)(port + 1U), val);
}

static __attribute__((noinline, minsize)) uint8_t vga_idx_rd(uint16_t port, uint8_t idx) {
    out8(port, idx);
    return in8((uint16_t)(port + 1U));
}

static inline void cmos_write(uint8_t idx, uint8_t val) { vga_idx_wr(0x0070, idx, val); }
static inline uint8_t cmos_read(uint8_t idx) { return vga_idx_rd(0x0070, idx); }

static __attribute__((noinline, minsize)) uint8_t cmos_expected_byte(uint8_t idx) {
    static const uint8_t hdr[4] = {0x42, 0x65, 0x42, 0x58};
    if (idx >= 14U && idx <= 17U) return hdr[idx - 14U];
    if (idx == 50U) return 0x42;
    return (uint8_t)(((uint32_t)idx * 37U + 0x13U) & 0xFFU);
}

static __attribute__((noinline, minsize)) void putc_com4(char c) {
    while ((in8(0x038D) & 0x20U) == 0) {}
    out8(0x0388, (uint8_t)c);
}

static __attribute__((noinline)) void puts_com4(const char *s) {
    while (*s) putc_com4(*s++);
}

static __attribute__((noinline, minsize)) void puthex(uint32_t v) {
    for (int i = 28; i >= 0; i -= 4) {
        uint32_t d = (v >> i) & 0xFU;
        putc_com4((char)(d < 10U ? ('0' + d) : ('A' - 10U + d)));
    }
}

static __attribute__((noinline, noreturn, minsize)) void fail_io(uint32_t code, uint32_t got) {
    putc_com4('F');
    puthex(code);
    putc_com4(':');
    puthex(got);
    out8(0x0C00, 0xEE);
    for (;;) {}
}

// Execute a single SCSI CDB via NCR 53C810 SCRIPTS at BAR0 I/O 0x1000
static __attribute__((noinline, minsize)) uint8_t scsi_exec(uint8_t target_id, const uint8_t *cdb, uint32_t cdb_len,
                                                   void *data_buf, uint32_t data_len, int is_write) {
    volatile uint32_t *prog   = (volatile uint32_t *)0x00010000U;
    volatile uint8_t  *msg_o  = (volatile uint8_t  *)0x00010100U;
    volatile uint8_t  *cdb_b  = (volatile uint8_t  *)0x00010110U;
    volatile uint8_t  *stat_b = (volatile uint8_t  *)0x00010120U;
    volatile uint8_t  *msg_i  = (volatile uint8_t  *)0x00010124U;

    msg_o[0]  = 0x80; // Identify LUN 0
    stat_b[0] = 0xFF;
    msg_i[0]  = 0xFF;
    for (uint32_t i = 0; i < cdb_len; i++) cdb_b[i] = cdb[i];

    uint32_t idx = 0;
    // 0: SELECT ATN target_id, fail -> int 0xDEAD
    stwbrx(&prog[idx++], 0x41000000U | ((uint32_t)target_id << 16));
    stwbrx(&prog[idx++], 0x80010080U);
    // 2: MOVE 1, msg_o, WHEN MSG_OUT
    stwbrx(&prog[idx++], 0x0E000001U);
    stwbrx(&prog[idx++], 0x80010100U);
    // 4: MOVE cdb_len, cdb_b, WHEN CMD
    stwbrx(&prog[idx++], 0x0A000000U | (cdb_len & 0xFFFFFFU));
    stwbrx(&prog[idx++], 0x80010110U);
    if (data_len != 0) {
        // Skip data move if target jumps straight to STATUS (CHECK CONDITION)
        stwbrx(&prog[idx++], 0x838B0000U);
        stwbrx(&prog[idx++], 0x00000008U);
        stwbrx(&prog[idx++], (is_write ? 0x08000000U : 0x09000000U) | (data_len & 0xFFFFFFU));
        stwbrx(&prog[idx++], 0x80000000U | (uint32_t)(uintptr_t)data_buf);
    }
    static const uint32_t __attribute__((section(".text.ro"))) tail[12] = {
        0x0B000001U, 0x80010120U, 0x0F000001U, 0x80010124U,
        0x7C027F00U, 0x00000000U, 0x60000040U, 0x00000000U,
        0x48000000U, 0x00000000U, 0x98080000U, 0x0000AA55U
    };
    for (uint32_t t = 0; t < 12U; t++) stwbrx(&prog[idx++], tail[t]);

    // Clear pending 53C810 DSTAT / SIST0 / SIST1
    (void)in8(0x100C);
    (void)in8(0x1042);
    (void)in8(0x1043);

    // Launch SCRIPTS via DSP (0x102C..0x102F little-endian)
    stwbrx((volatile void *)0x8000102CU, 0x80010000U);

    for (uint32_t spin = 0; spin < 500000U; spin++) {
        // Hammer ISTAT.SIGP concurrently with in-flight SCRIPTS PCI DMA!
        if ((spin & 7U) == 0U) out8(0x1014, 0x20U);
        uint8_t istat = in8(0x1014);
        if (istat & 0x03U) {
            uint8_t dstat = in8(0x100C);
            uint8_t sist0 = in8(0x1042);
            uint8_t sist1 = in8(0x1043);
            (void)sist0;
            if (sist1 & 0x04U) return 0xFE; // Selection timeout
            if (dstat & 0x04U) return stat_b[0];
            fail_io(0x100, ((uint32_t)dstat << 16) | ((uint32_t)sist0 << 8) | sist1);
        }
    }
    fail_io(0x101, in8(0x1014));
    return 0xFF;
}

static __attribute__((noinline, minsize)) void scsi_chk(
    uint8_t id, const uint8_t *cdb, uint32_t clen, void *buf, uint32_t dlen, int wr, uint8_t exp, uint32_t err)
{
    uint8_t st = scsi_exec(id, cdb, clen, buf, dlen, wr);
    if (st != exp) fail_io(err, st);
}

static __attribute__((noinline, minsize)) void scsi_nodata(
    uint8_t id, const uint8_t *cdb, uint32_t clen, uint8_t exp, uint32_t err)
{
    scsi_chk(id, cdb, clen, 0, 0, 0, exp, err);
}

static __attribute__((noinline, minsize)) void scsi_nd6(
    uint8_t id, const uint8_t *cdb, uint8_t exp, uint32_t err)
{
    scsi_nodata(id, cdb, 6, exp, err);
}

static __attribute__((noinline, minsize)) void scsi_rd_mbuf(
    uint8_t id, const uint8_t *cdb, uint32_t clen, uint32_t dlen, uint32_t err)
{
    scsi_chk(id, cdb, clen, (void *)0x00020000U, dlen, 0, 0x00, err);
}

static __attribute__((noinline, minsize)) void scsi0_rd6(const uint8_t *cdb, uint8_t dlen, uint32_t err) {
    scsi_rd_mbuf(0, cdb, 6, dlen, err);
}

static inline void wss_write(uint8_t reg, uint8_t val) { vga_idx_wr(0x0830, reg, val); }

static __attribute__((noinline, minsize)) void vga_wr_tbl(uint16_t port, const uint8_t *iv, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) vga_idx_wr(port, iv[i * 2U], iv[i * 2U + 1U]);
}

static inline void wss_write_tbl(const uint8_t *rv, uint32_t n) { vga_wr_tbl(0x0830, rv, n); }

static __attribute__((noinline, minsize)) void chk_byte(uint32_t code, uint32_t idx, uint8_t exp, uint8_t got) {
    if (got != exp) fail_io(code, (idx << 16) | ((uint32_t)exp << 8) | got);
}

static __attribute__((noinline, minsize)) void chk_cmos_tbl(const uint8_t *iv, uint32_t n, uint32_t err) {
    for (uint32_t i = 0; i < n; i++) chk_byte(err, iv[i * 2U], iv[i * 2U + 1U], cmos_read(iv[i * 2U]));
}

static __attribute__((noinline, minsize)) void chk_rtc_warm_bin(uint32_t err) {
    static const uint8_t exp_bin[] = {11U, 0x07U, 9U, 126U, 4U, 15U};
    chk_cmos_tbl(exp_bin, 3U, err);
}

static __attribute__((noinline, minsize)) void chk_toc_fmt1(const uint8_t *cdb, const uint8_t *exp12, uint32_t err) {
    volatile uint8_t *tbuf = (volatile uint8_t *)0x00020000U;
    scsi_rd_mbuf(3, cdb, 10, 12, err);
    for (uint32_t i = 0; i < 12U; i++) chk_byte(err + 1U, i, exp12[i], tbuf[i]);
}

static inline uint8_t wss_read(uint8_t reg) { return vga_idx_rd(0x0830, reg); }

static __attribute__((noinline, minsize)) void chk_cmos_extra(uint32_t err) {
    static const uint8_t exp_ex[] = {3U, 0x37U, 6U, 0x05U, 127U, 0xC9U};
    chk_cmos_tbl(exp_ex, 3U, err);
}

static __attribute__((noinline, minsize)) void verify_cmos_block(uint32_t err_base) {
    uint32_t sum = 0;
    for (uint8_t i = 14; i <= 62; i++) {
        uint8_t got = cmos_read(i);
        chk_byte(err_base + (i == 50U), i, cmos_expected_byte(i), got);
        sum += got;
    }
    chk_byte(err_base + 2U, 63U, (uint8_t)sum, cmos_read(63));
}

static __attribute__((noinline, minsize)) void svga_enable_640x480x32(void) {
    static const uint8_t sr_init[] = {0x06, 0x12, 0x07, 0x19, 0x0F, 0x38, 0x01, 0x01};
    static const uint8_t cr_init[] = {0x01, 79, 0x12, 0xDF, 0x07, 0x12, 0x0C, 0x00, 0x0D, 0x00, 0x1B, 0x02, 0x13, 0xA0};
    stwbrx((volatile void *)0x80000CF8U, 0x80006804U);
    stwbrx((volatile void *)0x80000CFCU, 0x00000003U);
    vga_wr_tbl(0x03C4, sr_init, 4U);
    (void)in8(0x03C8);
    for (int i = 0; i < 4; i++) (void)in8(0x03C6);
    out8(0x03C6, 0xC5);
    vga_wr_tbl(0x03D4, cr_init, 7U);
}

static __attribute__((noinline, minsize)) uint32_t blt_exec(
    uint32_t src_addr, uint32_t dst_addr, uint16_t w_bytes, uint16_t h_rows,
    uint16_t src_pitch, uint16_t dst_pitch, uint8_t mode, uint8_t rop, uint8_t clip)
{
    static const uint8_t regs[17] = {
        0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
        0x28, 0x29, 0x2A, 0x2C, 0x2D, 0x2E, 0x2F, 0x30, 0x32
    };
    uint16_t wm1 = (uint16_t)(w_bytes - 1U);
    uint16_t hm1 = (uint16_t)(h_rows - 1U);
    uint8_t vals[17] = {
        (uint8_t)wm1, (uint8_t)((wm1 >> 8) & 0x0FU),
        (uint8_t)hm1, (uint8_t)((hm1 >> 8) & 0x07U),
        (uint8_t)dst_pitch, (uint8_t)((dst_pitch >> 8) & 0x1FU),
        (uint8_t)src_pitch, (uint8_t)((src_pitch >> 8) & 0x1FU),
        (uint8_t)dst_addr,  (uint8_t)(dst_addr >> 8), (uint8_t)((dst_addr >> 16) & 0x3FU),
        (uint8_t)src_addr,  (uint8_t)(src_addr >> 8), (uint8_t)((src_addr >> 16) & 0x3FU),
        (uint8_t)(clip & 0x07U), mode, rop
    };
    sync_mem();
    (void)in8(0x03CE);
    for (uint32_t i = 0; i < 17U; i++) vga_idx_wr(0x03CE, regs[i], vals[i]);
    uint32_t t0 = tb_read();
    vga_idx_wr(0x03CE, 0x31, 0x02U);
    out8(0x03CE, 0x31U);
    for (uint32_t spin = 0; spin < 2000000U; spin++) {
        if ((in8(0x03CF) & 0x01U) == 0U)
            return tb_read() - t0;
    }
    fail_io(0x780, in8(0x03CF));
    return 0;
}

static __attribute__((noinline, minsize)) void blt_copy(
    uint32_t src_addr, uint32_t dst_addr, uint16_t w_bytes, uint16_t h_rows,
    uint16_t src_pitch, uint16_t dst_pitch, uint8_t mode)
{
    (void)blt_exec(src_addr, dst_addr, w_bytes, h_rows, src_pitch, dst_pitch, mode, 0x0DU, 0U);
}

static __attribute__((noinline, minsize)) uint8_t ov_pat_byte(uint32_t c) {
    return (uint8_t)(((c * 53U) + ((c >> 4) * 17U) + 0x29U) & 0xFFU);
}

static __attribute__((noinline, minsize)) void fill_vram(uint32_t off, uint32_t len, uint8_t val) {
    volatile uint8_t *v = (volatile uint8_t *)(0xC0000000U + off);
    for (uint32_t i = 0; i < len; i++) v[i] = val;
}

static inline void run_svga_bitblt_tests(void) {
    volatile uint8_t *vram = (volatile uint8_t *)0xC0000000U;

    // 1. Unaligned forward (GR30=0x00, src_x=3->dst_x=7, 73x4) & backward (GR30=0x01, src_x=5->dst_x=2, 73x4)
    fill_vram(0x101000U, 512U, 0xA5U);
    fill_vram(0x102000U, 512U, 0x3CU);
    for (uint32_t o = 0; o < 512U; o++) {
        uint8_t p = (uint8_t)((((o >> 7) * 97U) + ((o & 127U) * 31U) ^ 0x5CU) & 0xFFU);
        vram[0x100000U + o] = (p == 0xA5U || p == 0x3CU) ? (uint8_t)(p ^ 0x11U) : p;
    }
    blt_copy(0x100003U, 0x101007U, 73U, 4U, 128U, 128U, 0x00U);
    blt_copy(0x100000U + 3U * 128U + 77U, 0x102000U + 3U * 128U + 74U, 73U, 4U, 128U, 128U, 0x01U);

    for (uint32_t o = 0; o < 512U; o++) {
        uint32_t c = o & 127U;
        chk_byte(0x781, o, (c >= 7U && c < 80U) ? vram[0x100000U + o - 4U] : 0xA5U, vram[0x101000U + o]);
        chk_byte(0x782, o, (c >= 2U && c < 75U) ? vram[0x100000U + o + 3U] : 0x3CU, vram[0x102000U + o]);
    }

    // 2. Multi-chunk (>504B) same-row overlapping shifts (right GR30=0x01, left GR30=0x00) + wrong-way overlap
    for (uint32_t c = 0; c < 700U; c++) vram[0x104000U + c] = ov_pat_byte(c);
    for (uint32_t pass = 0; pass < 2U; pass++) {
        if (pass == 0U)
            blt_copy(0x104000U + 623U, 0x104000U + 636U, 620U, 1U, 700U, 700U, 0x01U);
        else
            blt_copy(0x104000U + 17U,  0x104000U + 6U,   620U, 1U, 700U, 700U, 0x00U);
        for (uint32_t c = 0; c < 700U; c++) {
            uint32_t sc = (pass == 0U)
                ? ((c >= 17U && c < 637U) ? (c - 13U) : c)
                : ((c >= 6U  && c < 626U) ? (c - 2U)  : ((c >= 626U && c < 637U) ? (c - 13U) : c));
            chk_byte(0x783U + pass, c, ov_pat_byte(sc), vram[0x104000U + c]);
        }
    }

    for (uint32_t c = 0; c < 48U; c++) vram[0x104400U + c] = (uint8_t)(0x10U + c);
    blt_copy(0x104400U, 0x104404U, 40U, 1U, 64U, 64U, 0x00U);
    for (uint32_t c = 0; c < 48U; c++)
        chk_byte(0x785, c, (c < 44U) ? (uint8_t)(0x10U + (c & 3U)) : (uint8_t)(0x10U + c), vram[0x104400U + c]);

    // 3. Destination Invert BitBLT (ROP=0x0B ~D, dst_x=5, 37B x 3 rows) + edge preservation
    for (uint32_t i = 0; i < 192U; i++)
        vram[0x103000U + i] = (uint8_t)((((i >> 6) * 43U) + ((i & 63U) * 19U) + 0x71U) & 0xFFU);
    (void)blt_exec(0U, 0x103005U, 37U, 3U, 64U, 64U, 0x00U, 0x0BU, 0U);
    for (uint32_t i = 0; i < 192U; i++) {
        uint32_t c = i & 63U;
        uint8_t orig = (uint8_t)((((i >> 6) * 43U) + (c * 19U) + 0x71U) & 0xFFU);
        chk_byte(0x786, i, (c >= 5U && c < 42U) ? (uint8_t)~orig : orig, vram[0x103000U + i]);
    }

    // 4. Monochrome Color-Expand: GR30=0x80 (8bpp opaque clip=2), 0x88 (8bpp transp), 0xB0 (32bpp opaque)
    static const uint8_t glyph[9] = {0xA5, 0x3C, 0xF0, 0x5A, 0xC3, 0x0F, 0x81, 0x42, 0xAA};
    static const uint8_t c32_iv[] = {
        0x00, 0x11, 0x10, 0x22, 0x12, 0x33, 0x14, 0x44,
        0x01, 0xAA, 0x11, 0xBB, 0x13, 0xCC, 0x15, 0xDD
    };
    volatile uint8_t *v5 = vram + 0x105000U;
    for (uint32_t i = 0; i < 9U; i++) v5[i] = glyph[i];
    fill_vram(0x105200U, 96U,  0x99U);
    fill_vram(0x105400U, 288U, 0x77U);
    for (uint32_t i = 0; i < 96U; i++) v5[0x600U + i] = (uint8_t)(0x40U + (i & 31U));

    vga_idx_wr(0x03CE, 0x00, 0x24U);
    vga_idx_wr(0x03CE, 0x01, 0xE7U);
    (void)blt_exec(0x105000U, 0x105203U, 20U, 3U, 3U, 32U, 0x80U, 0x0DU, 2U);
    vga_idx_wr(0x03CE, 0x01, 0x5EU);
    blt_copy(0x105000U, 0x105600U, 24U, 3U, 3U, 32U, 0x88U);
    vga_wr_tbl(0x03CE, c32_iv, 8U);
    blt_copy(0x105000U, 0x105400U, 76U, 3U, 3U, 96U, 0xB0U);

    for (uint32_t i = 0; i < 96U; i++) {
        uint32_t r = i >> 5, c = i & 31U;
        uint8_t exp80 = 0x99U;
        if (c >= 3U && c < 23U) {
            uint32_t b = c - 1U;
            exp80 = ((glyph[r * 3U + (b >> 3)] >> (7U - (b & 7U))) & 1U) ? 0xE7U : 0x24U;
        }
        chk_byte(0x787, i, exp80, v5[0x200U + i]);

        if (c < 24U) {
            uint8_t mb = (glyph[r * 3U + (c >> 3)] >> (7U - (c & 7U))) & 1U;
            chk_byte(0x788, i, mb ? 0x5EU : (uint8_t)(0x40U + c), v5[0x600U + i]);
            uint32_t exp32 = (c < 19U) ? (mb ? 0xAABBCCDDU : 0x11223344U) : 0x77777777U;
            uint32_t got32 = *(volatile uint32_t *)(v5 + 0x400U + r * 96U + c * 4U);
            if (got32 != exp32) fail_io(0x789, got32);
        }
    }

    // 4b. 8x8 mono transp pattern (0xC8), narrow unaligned glyph (0x88), binary RMW XOR (0x59) + LFB WC overwrite
    fill_vram(0x105800U, 304U, 0x33U);
    vga_idx_wr(0x03CE, 0x01, 0xB7U);
    blt_copy(0x105000U, 0x105803U, 13U, 4U, 8U, 32U, 0xC8U);
    blt_copy(0x105000U, 0x105905U, 5U, 3U, 3U, 16U, 0x88U);
    for (uint32_t i = 0; i < 64U; i++) v5[0xC00U + i] = (uint8_t)(0x20U + i);
    (void)blt_exec(0x100000U, 0x105C03U, 19U, 2U, 32U, 32U, 0x00U, 0x59U, 0U);
    if (v5[0xC00U] != 0x20U || v5[0xC03U] != (uint8_t)(0x23U ^ vram[0x100000U])) fail_io(0x78CU, v5[0xC03U]);
    v5[0xC00U] = 0x12U; v5[0xC00U] = 0xABU; v5[0xC01U] = 0xCDU;
    sync_mem();
    if ((*(volatile uint32_t *)(v5 + 0xC00U) >> 8) != 0xABCD22U) fail_io(0x78DU, *(volatile uint32_t *)(v5 + 0xC00U));

    // 5. Throughput benchmark during active 640x480x32 scanout (4KB copy, 2KB ~D, 2KB 32-bpp mono)
    while ((in8(0x03DA) & 0x08U) != 0U) {}
    uint32_t tbs[3];
    tbs[0] = blt_exec(0x100000U, 0x108000U, 504U, 8U, 512U, 512U, 0x00U, 0x0DU, 0U);
    tbs[1] = blt_exec(0U,        0x108000U, 504U, 4U, 512U, 512U, 0x00U, 0x0BU, 0U);
    tbs[2] = blt_exec(0x100000U, 0x10A000U, 512U, 4U, 16U,  512U, 0xB0U, 0x0DU, 0U);
    putc_com4('B');
    for (uint32_t k = 0; k < 3U; k++) { putc_com4(' '); puthex(tbs[k]); }
}

static __attribute__((noinline, minsize)) void setup_isa_dma2(uint8_t ch, uint8_t mode, uint32_t pci_addr, uint16_t len_bytes, int unmask) {
    uint16_t cnt = (uint16_t)(len_bytes - 1U);
    uint8_t c3 = ch & 3U, is7 = ch & 1U;
    uint16_t ap = (uint16_t)(0x00C8U + (is7 << 2));
    out8(0x00D4, (uint8_t)(0x04U | c3));
    out8(0x00D6, (uint8_t)(mode | c3));
    out8(0x04D6, (uint8_t)(0x30U | c3));
    out8(0x00D8, 0x00);
    out8(ap, (uint8_t)pci_addr);
    out8(ap, (uint8_t)(pci_addr >> 8));
    out8((uint16_t)(0x0089U + is7), (uint8_t)(pci_addr >> 16));
    out8((uint16_t)(0x0489U + is7), (uint8_t)(pci_addr >> 24));
    out8((uint16_t)(ap + 2U), (uint8_t)cnt);
    out8((uint16_t)(ap + 2U), (uint8_t)(cnt >> 8));
    if (unmask) out8(0x00D4, c3);
}

static __attribute__((noinline, minsize)) void start_isa_dma_ch6(uint32_t pci_addr, uint16_t len_bytes) {
    setup_isa_dma2(6U, 0x08U, pci_addr, len_bytes, 1);
}

static __attribute__((noinline, minsize)) void wait_int_src(uint32_t mask, int want_set, uint32_t spins, uint32_t err) {
    volatile uint32_t *int_src = (volatile uint32_t *)0x7FFFF2F0U;
    for (uint32_t s = 0; s < spins; s++) {
        int is_set = ((*int_src & mask) != 0U);
        if (is_set == want_set) return;
    }
    fail_io(err, *int_src);
}

// BeOS sound.c ordering: R0 = 0x29 (TRD | I9), PEN = 1 before DMA unmask, 2 buffers w/ PI reload
static __attribute__((noinline, minsize)) void run_sound_c_playback(uint8_t mark_start, uint8_t mark_end, uint32_t err_base) {
    static const uint8_t wss_pre[]  = {12, 0x40, 0x48, 0xDB, 0x49, 0x00};
    static const uint8_t wss_post[] = {16, 0x80, 2, 0x88, 3, 0x88, 6, 0x00, 7, 0x00, 24, 0x00, 15, 23, 14, 0, 10, 0x02};
    volatile int16_t *buf1 = (volatile int16_t *)0x00044000U;
    volatile int16_t *buf2 = (volatile int16_t *)0x00045000U;
    for (int f = 0; f < 24; f++) {
        buf1[f * 2 + 0] = (int16_t)24000;
        buf1[f * 2 + 1] = (int16_t)-20000;
        buf2[f * 2 + 0] = (int16_t)-24000;
        buf2[f * 2 + 1] = (int16_t)20000;
    }
    sync_mem();

    wss_write_tbl(wss_pre, 3U);
    out8(0x0830, 0x00);
    while (wss_read(11) & 0x20U) {}
    wss_write_tbl(wss_post, 9U);

    out8(0x0C00, mark_start);
    out8(0x00D4, 0x06);
    out8(0x0830, 0x29);
    out8(0x0831, 0x01);
    start_isa_dma_ch6(0x80044000U, 96);

    wait_int_src(0x00020000U, 1, 400000U, err_base + 0U);
    uint8_t i24_1 = wss_read(0x20 | 24);
    if ((i24_1 & 0x10U) == 0 || (i24_1 & 0x0FU) != 0)
        fail_io(err_base + 1U, i24_1);

    start_isa_dma_ch6(0x80045000U, 96);
    wss_write(0x20 | 24, i24_1 & (uint8_t)~0x10U);
    wait_int_src(0x00020000U, 0, 256U, err_base + 2U);

    wait_int_src(0x00020000U, 1, 400000U, err_base + 3U);
    uint8_t i24_2 = wss_read(0x20 | 24);
    if ((i24_2 & 0x10U) == 0 || (i24_2 & 0x0FU) != 0)
        fail_io(err_base + 4U, i24_2);

    wss_write(0x20 | 24, i24_2 & (uint8_t)~0x10U);
    wss_write(9, 0x00);
    if ((in8(0x00D0) & 0x04U) == 0) fail_io(err_base + 5U, 0);
    out8(0x0C00, mark_end);
}

static __attribute__((noinline, minsize)) void kbd_wait_ibf(void) {
    while (in8(0x0064) & 0x02U) {}
}

static __attribute__((noinline, minsize)) void kbd_cmd_data(uint8_t cmd, uint8_t data) {
    out8(0x0064, cmd); kbd_wait_ibf();
    out8(0x0060, data); kbd_wait_ibf();
}

static __attribute__((noinline, minsize)) void pic_init_8259(uint16_t base, uint8_t icw2, uint8_t icw3, uint8_t imr) {
    out8(base, 0x11);
    out8((uint16_t)(base + 1U), icw2);
    out8((uint16_t)(base + 1U), icw3);
    out8((uint16_t)(base + 1U), 0x03);
    out8((uint16_t)(base + 1U), imr);
}

static __attribute__((noinline, minsize)) void verify_set2_irq1_seq(uint32_t err_base) {
    static const uint8_t exp_set2[6] = {0xE0, 0x72, 0xE0, 0xF0, 0x72, 0x5A};
    for (uint32_t i = 0; i < 6U; i++) {
        wait_int_src(1U << 5, 1, 200000U, err_base);
        uint8_t vec = *(volatile uint8_t *)0xBFFFFFF0U;
        eieio();
        if (vec != 0x01U) fail_io(err_base + 1U, vec);
        uint8_t kst = in8(0x0064);
        if ((kst & 0x21U) != 0x01U) fail_io(err_base + 2U, kst);
        chk_byte(err_base + 3U, i, exp_set2[i], in8(0x0060));
    }
}

// r3.rom boot-menu 8042 raw Set-2 + 80/180 us delayed IBF poll + 8259A AEOI IRQ 1 (0xBFFFFFF0 IACK)
static inline void run_r3_kbd_pic_test(void) {
    static const uint16_t dlys[2] = {660U, 1480U};
    uint8_t sts[4];
    pic_init_8259(0x0020, 0x00, 0x04, 0xFD);
    out8(0x00A1, 0xFF);
    while (in8(0x0064) & 0x01U) (void)in8(0x0060);

    for (uint32_t p = 0; p < 2U; p++) {
        out8(0x0064, 0x60);
        delay_tb(dlys[p]);
        sts[p * 2U + 0U] = in8(0x0064);
        sts[p * 2U + 1U] = in8(0x0064);
        out8(0x0060, 0x05);
        kbd_wait_ibf();
    }

    out8(0x0C00, 0x61);
    verify_set2_irq1_seq(0x941);

    out8(0x0021, 0xFF);
    wait_int_src(1U << 5, 0, 256U, 0x945U);
    if (((sts[0] & 2U) == 0U) || ((sts[1] & 2U) != 0U)) fail_io(0x940, ((uint32_t)sts[0] << 8) | sts[1]);
    if (((sts[2] & 2U) == 0U) || ((sts[3] & 2U) != 0U)) fail_io(0x946, ((uint32_t)sts[2] << 8) | sts[3]);
}

static __attribute__((noinline, minsize)) uint32_t pci_cfg_read32(uint32_t cfg_addr) {
    stwbrx((volatile void *)0x80000CF8U, cfg_addr);
    return lwbrx((volatile void *)0x80000CFCU);
}

static __attribute__((noinline, minsize)) void pci_cfg_write32(uint32_t cfg_addr, uint32_t val) {
    stwbrx((volatile void *)0x80000CF8U, cfg_addr);
    stwbrx((volatile void *)0x80000CFCU, val);
}

static __attribute__((noinline, minsize)) void scsi_host_init(void) {
    pci_cfg_write32(0x80006004U, 0x00000007U);
    out8(0x1014, 0x40);
    out8(0x1014, 0x00);
    out8(0x1004, 0x47);
}

static __attribute__((noinline, minsize)) void arm_scsi_ptrs(uint32_t dsa, uint32_t tmp, uint32_t dsp, uint32_t err_base) {
    static const uint8_t regs[3] = {0x10U, 0x1CU, 0x2CU};
    uint32_t vals[3] = {dsa, tmp, dsp};
    pci_cfg_write32(0x80006004U, 0x00000007U);
    out8(0x1038, 0x01U);
    for (uint32_t i = 0; i < 3U; i++) {
        volatile void *a = (volatile void *)(0x80001000U + regs[i]);
        stwbrx(a, vals[i]);
        uint32_t got = lwbrx(a);
        if (got != vals[i]) fail_io(err_base + i, got);
    }
}

static __attribute__((noinline, minsize)) void verify_scsi_ptrs_zero(uint32_t err_base) {
    static const uint8_t regs[3] = {0x2CU, 0x10U, 0x1CU};
    for (uint32_t i = 0; i < 3U; i++) {
        uint32_t cv = pci_cfg_read32(0x80006080U | regs[i]);
        if (cv != 0U) fail_io(err_base + i, cv);
    }
    pci_cfg_write32(0x80006004U, 0x00000007U);
    for (uint32_t i = 0; i < 3U; i++) {
        uint32_t iv = lwbrx((volatile void *)(0x80001000U + regs[i]));
        if (iv != 0U) fail_io(err_base + 3U + i, iv);
    }
}

static const uint32_t k_l2_addrs[4] = {
    0x00050000U, 0x00051240U, 0x00054880U, 0x0005A3C0U
};
static const uint8_t  k_l2_widx[4] = {0U, 1U, 6U, 7U};
static const uint8_t  k_l2_mult[4] = {1U, 3U, 5U, 7U};
static const uint32_t k_l2_tags[4] = {0xCAFE0000U, 0xBEEF0010U, 0xDEAD0060U, 0xC0DE0070U};

static __attribute__((noinline, minsize)) void arm_l2_sentinels(uint32_t seed) {
    *(volatile uint32_t *)0x00003010U = 0x13572468U ^ seed;
    *(volatile uint32_t *)0x00003014U = 0xFEEDBABEU;
    for (uint32_t i = 0; i < 4U; i++) {
        volatile uint32_t *p = (volatile uint32_t *)k_l2_addrs[i];
        for (uint32_t w = 0; w < 4U; w++)
            p[k_l2_widx[w]] = (k_l2_tags[w] | (i << 8)) ^ (seed * k_l2_mult[w]);
    }
    sync_mem();
}

static __attribute__((noinline, minsize)) void verify_l2_sentinels(uint32_t seed, int expect_magic, uint32_t err_base) {
    uint32_t got_magic = *(volatile uint32_t *)0x00003014U;
    if (expect_magic) {
        if (got_magic != 0xFEEDBABEU) fail_io(err_base + 0U, got_magic);
        uint32_t got_3010 = *(volatile uint32_t *)0x00003010U;
        if (got_3010 != (0x13572468U ^ seed)) fail_io(err_base + 1U, got_3010);
    } else if (got_magic != 0x00000000U) {
        fail_io(err_base + 2U, got_magic);
    }
    for (uint32_t i = 0; i < 4U; i++) {
        volatile uint32_t *p = (volatile uint32_t *)k_l2_addrs[i];
        for (uint32_t w = 0; w < 4U; w++) {
            uint32_t exp = (k_l2_tags[w] | (i << 8)) ^ (seed * k_l2_mult[w]);
            uint32_t got = p[k_l2_widx[w]];
            if (got != exp) fail_io(err_base + 4U + w * 4U + i, got);
        }
    }
}

static __attribute__((noinline, minsize)) void chk_8042_cmd_no_irq1(uint8_t cmd, uint8_t exp_val, uint32_t err) {
    volatile uint32_t *int_src = (volatile uint32_t *)0x7FFFF2F0U;
    out8(0x0064, cmd);
    kbd_wait_ibf();
    for (int k = 0; k < 24; k++) (void)in8(0x0064);
    out8(0x0020, 0x0A);
    uint8_t irr = in8(0x0020);
    if ((irr & 0x02U) != 0U || (*int_src & ((1U << 5) | (1U << 16))) != 0U)
        fail_io(err, ((uint32_t)irr << 16) | (*int_src & 0xFFFFU));
    uint8_t st = in8(0x0064);
    uint8_t val = in8(0x0060);
    if ((st & 0x21U) != 0x01U || val != exp_val)
        fail_io(err + 1U, ((uint32_t)st << 8) | val);
}
static __attribute__((noinline, minsize)) void wait_aux_obf(uint32_t err) {
    for (uint32_t s = 0; s < 5000U; s++) {
        if ((in8(0x0064) & 0x21U) == 0x21U) return;
    }
    fail_io(err, in8(0x0064));
}

static __attribute__((noinline, minsize)) void chk_pic_icw1_clears_irr(
    uint16_t base, uint8_t mask, uint8_t icw2, uint8_t icw3, uint8_t imr, uint32_t err)
{
    out8(base, 0x0A);
    if ((in8(base) & mask) == 0U) fail_io(err, in8(base));
    out8(base, 0x0B);
    pic_init_8259(base, icw2, icw3, imr);
    uint8_t raw = in8(base);
    out8(base, 0x0A);
    uint8_t irr = in8(base);
    if (raw != 0U || irr != 0U) fail_io(err + 1U, ((uint32_t)raw << 8) | irr);
}

static inline void run_soft_reboot_8042_pic_test(void) {
    volatile uint32_t *cpu0_mask = (volatile uint32_t *)0x7FFFF0F0U;
    volatile uint32_t *int_src   = (volatile uint32_t *)0x7FFFF2F0U;

    out8(0x0043, 0x34); out8(0x0040, 0xFF); out8(0x0040, 0xFF);
    out8(0x0021, 0xFF); out8(0x00A1, 0xFF);
    out8(0x04D0, 0x00); out8(0x04D1, 0x00);
    while (in8(0x0064) & 0x01U) (void)in8(0x0060);

    kbd_cmd_data(0x60, 0x07);
    out8(0x0064, 0xA8); kbd_wait_ibf();
    kbd_cmd_data(0xD4, 0xF4);

    wait_aux_obf(0x9C0);
    if (in8(0x0060) != 0xFAU) fail_io(0x9C0, 0xFFU);

    out8(0x0C00, 0x65);
    wait_aux_obf(0x9C1);

    chk_pic_icw1_clears_irr(0x00A0, 0x10U, 0x08, 0x02, 0xFF, 0x9C2);

    kbd_cmd_data(0xD2, 0x77);
    chk_pic_icw1_clears_irr(0x0020, 0x02U, 0x00, 0x04, 0xF9, 0x9C4);
    *cpu0_mask = 0x80000020U;
    eieio();
    if ((*int_src & (1U << 5)) != 0U) fail_io(0x9C5, *int_src);

    // 8042 0xAA Self-Test: resets cmd_byte=0x34, flushes queues, returns 0x55 without IRQ 1
    chk_8042_cmd_no_irq1(0xAAU, 0x55U, 0x9C6U);

    // Inject mouse packet after 0xAA while dis_aux==1: old aux_q flushed & new packet suppressed
    out8(0x0C00, 0x66);
    delay_tb(1000U);
    if ((in8(0x0064) & 0x01U) != 0U) fail_io(0x9C8, in8(0x0064));

    // 0xAE + 0x20 Read Command Byte: must return 0x24 without firing IRQ 1
    out8(0x0064, 0xAE); kbd_wait_ibf();
    chk_8042_cmd_no_irq1(0x20U, 0x24U, 0x9C9U);

    // Inject another mouse packet while dis_aux==1: out_buf must stay clear
    out8(0x0C00, 0x67);
    delay_tb(1000U);
    uint8_t st_ms2 = in8(0x0064);
    if ((st_ms2 & 0x01U) != 0U) fail_io(0x9CB, st_ms2);

    // Write cmd_byte=0x25 (SYS=1, dis_aux=1, dis_kbd=0, EN_IRQ1=1) and verify Set-2 ArrowDown + Enter
    kbd_cmd_data(0x60, 0x25);
    out8(0x0C00, 0x61);
    verify_set2_irq1_seq(0x9CC);

    out8(0x0021, 0xFF);
    *cpu0_mask = 0x00000020U;
    eieio();
}

static __attribute__((noinline, noreturn, minsize)) void arm_warm_reboot_spin(
    uint8_t next_stage, uint32_t dsa, uint32_t tmp, uint32_t dsp, uint32_t seed, uint8_t mark, uint32_t err, uint32_t xmask)
{
    cmos_write(64, next_stage);
    svga_enable_640x480x32();
    while ((in8(0x03DA) & 0x08U) != 0) {}
    arm_scsi_ptrs(dsa, tmp, dsp, err);
    arm_l2_sentinels(seed);
    delay_tb(1200U); // Let 4096-cycle dirty CMOS autosave finish before pulsing warm_rst
    out8(0x0C00, mark);
    volatile uint32_t *scratch = (volatile uint32_t *)0x00068000U;
    for (uint32_t idx = 0;; idx += 8U) scratch[idx & 0xFFFU] = idx ^ xmask;
}

__attribute__((minsize)) void c_io_main(void) {
    int is_warm = (cmos_read(14) == 0x42 && cmos_read(15) == 0x65 &&
                   cmos_read(16) == 0x42 && cmos_read(17) == 0x58);
    uint8_t boot_stage = is_warm ? cmos_read(64) : 0U;

    if (boot_stage == 1U) {
        verify_cmos_block(0x900);
        chk_rtc_warm_bin(0x907);
        arm_warm_reboot_spin(2U, 0x80021122U, 0x80033344U, 0x80015566U, 0x11110001U, 0x72U, 0x908U, 0x5A5A0000U);
    }

    if (boot_stage == 2U) {
        verify_cmos_block(0x910);
        chk_rtc_warm_bin(0x917);
        verify_scsi_ptrs_zero(0x950);
        verify_l2_sentinels(0x11110001U, 1, 0x960);
        run_sound_c_playback(0x73, 0x74, 0x920);
        run_r3_kbd_pic_test();
        run_soft_reboot_8042_pic_test();
        putc_com4('.');
        arm_warm_reboot_spin(3U, 0x800299AAU, 0x8003BBCCU, 0x80017788U, 0x22220002U, 0x75U, 0x988U, 0xA5A50000U);
    }

    if (boot_stage == 3U) {
        verify_cmos_block(0x990);
        verify_scsi_ptrs_zero(0x9A0);
        verify_l2_sentinels(0x22220002U, 0, 0x9D0);
        static const uint8_t wr_b4[] = {3U, 0x37U, 6U, 0x05U, 127U, 0xC9U, 64U, 0x04U};
        vga_wr_tbl(0x0070, wr_b4, 4U);
        out8(0x0C00, 0x76);
        for (;;) {
            verify_cmos_block(0x9E0);
            chk_cmos_extra(0x9E4);
        }
    }

    if (boot_stage == 4U) {
        static const uint8_t cdb_ms_lba[10] = {0x43, 0x00, 0x01, 0, 0, 0, 0, 0, 12, 0x00};
        static const uint8_t cdb_ms_msf[10] = {0x43, 0x02, 0x00, 0, 0, 0, 0, 0, 12, 0x40};
        static const uint8_t exp_ms_lba[12] = {0, 10, 1, 3, 0, 0x14, 3, 0, 0, 0x00, 0x03, 0x21};
        static const uint8_t exp_ms_msf[12] = {0, 10, 1, 3, 0, 0x14, 3, 0, 0, 0, 12, 51};
        static const uint8_t cdb_cap10[10]  = {0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        static const uint8_t cdb_rd_t3[10]  = {0x28, 0, 0, 0, 0x03, 0x21, 0, 0, 2, 0};
        verify_cmos_block(0x9F0);
        chk_cmos_extra(0x9F4);
        static const uint8_t exp_b5[] = {1U, 0U, 5U, 0U, 64U, 4U, 11U, 2U, 9U, 0x26U};
        chk_cmos_tbl(exp_b5, 5U, 0x9F4U);
        delay_tb(8000U);
        scsi_host_init();
        chk_toc_fmt1(cdb_ms_lba, exp_ms_lba, 0x9F5);
        chk_toc_fmt1(cdb_ms_msf, exp_ms_msf, 0x9F7);
        scsi_rd_mbuf(3, cdb_cap10, 10, 8, 0x9F9);
        if (*(volatile uint32_t *)0x00020000U != 999U || *(volatile uint32_t *)0x00020004U != 2048U)
            fail_io(0x9FA, *(volatile uint32_t *)0x00020000U);
        scsi_rd_mbuf(3, cdb_rd_t3, 10, 4096, 0x9FB);
        volatile uint8_t *rb = (volatile uint8_t *)0x00020000U;
        static const char bfs_sig[4] = {'B', 'F', 'S', '1'};
        for (uint32_t i = 0; i < 4096U; i++) {
            uint8_t exp = (i >= 32U && i < 36U) ? (uint8_t)bfs_sig[i - 32U] : ov_pat_byte(i);
            chk_byte(0x9FC, i, exp, rb[i]);
        }
        puts_com4("PASS\n");
        out8(0x0C00, 0xA5);
        for (;;) {}
    }

    {
        static const uint8_t exp_b0[] = {
            50U, 0x20U, 14U, 0x00U, 63U, 0x20U, 6U, 0x02U,
            9U,  0x26U, 8U,  0x12U, 7U,  0x28U, 4U, 0x14U, 2U, 0x35U
        };
        chk_cmos_tbl(exp_b0, 9U, 0x1F0U);
        uint32_t tb_w;
        __asm__ volatile("mfspr %0, 284" : "=r"(tb_w));
        if ((uint32_t)(tb_read() - tb_w) > 64U) fail_io(0x1F1, tb_w);
    }

    puts_com4("[IO]0");
    scsi_host_init();


    volatile uint8_t *mbuf = (volatile uint8_t *)0x00020000U;
    for (int i = 0; i < 128; i++) mbuf[i] = 0xCC;

    static const uint8_t cdb_ms3[6] = {0x1A, 0x00, 0x03, 0x00, 36, 0x00};
    scsi0_rd6(cdb_ms3, 36, 0x201);
    if (mbuf[0] != 35 || mbuf[3] != 8 || mbuf[12] != 0x03 || mbuf[13] != 0x16) fail_io(0x202, mbuf[0]);
    if (mbuf[23] != 64 || mbuf[24] != 0x02 || mbuf[25] != 0x00) fail_io(0x203, mbuf[23]);

    static const uint8_t cdb_ms4[6] = {0x1A, 0x00, 0x04, 0x00, 36, 0x00};
    scsi0_rd6(cdb_ms4, 36, 0x204);
    uint32_t cyls = ((uint32_t)mbuf[14] << 16) | ((uint32_t)mbuf[15] << 8) | mbuf[16];
    if (cyls != 16 || mbuf[17] != 16 || mbuf[32] != 0x15 || mbuf[33] != 0x18) fail_io(0x205, cyls);

    static const uint8_t cdb_ms3f_hdr[6] = {0x1A, 0x00, 0x3F, 0x00, 4, 0x00};
    scsi0_rd6(cdb_ms3f_hdr, 4, 0x206);
    if (mbuf[0] != 83) fail_io(0x207, mbuf[0]);
    static const uint8_t cdb_ms3f_all[6] = {0x1A, 0x00, 0x3F, 0x00, 84, 0x00};
    scsi0_rd6(cdb_ms3f_all, 84, 0x208);
    if (mbuf[12] != 0x01 || mbuf[24] != 0x03 || mbuf[48] != 0x04 || mbuf[72] != 0x08 || mbuf[53] != 16)
        fail_io(0x209, mbuf[12]);

    static const uint8_t cdb_ms4_dbd[6] = {0x1A, 0x08, 0x04, 0x00, 28, 0x00};
    scsi0_rd6(cdb_ms4_dbd, 28, 0x20A);
    if (mbuf[0] != 27 || mbuf[3] != 0 || mbuf[4] != 0x04 || mbuf[9] != 16) fail_io(0x20B, mbuf[0]);

    static const uint8_t cdb_evpd[6] = {0x12, 0x01, 0x80, 0x00, 36, 0x00};
    scsi_chk(0, cdb_evpd, 6, (void *)mbuf, 36, 0, 0x02, 0x20C);
    static const uint8_t cdb_sense[6] = {0x03, 0x00, 0x00, 0x00, 18, 0x00};
    scsi0_rd6(cdb_sense, 18, 0x20D);
    if (mbuf[2] != 0x05 || mbuf[12] != 0x24) fail_io(0x20E, ((uint32_t)mbuf[2] << 8) | mbuf[12]);

    volatile uint8_t *wbuf  = (volatile uint8_t *)0x00030000U;
    volatile uint8_t *rbuf  = (volatile uint8_t *)0x00031000U;
    volatile uint8_t *cdbuf = (volatile uint8_t *)0x00032000U;

    for (uint32_t i = 0; i < 2048; i++) {
        wbuf[i] = (uint8_t)(((i * 73U) + (i >> 8) * 19U + 0x5AU) & 0xFFU);
        rbuf[i] = 0xAA;
    }
    sync_mem();

    static const uint8_t cdb_fmt[6] = {0x04, 0x00, 0x00, 0x00, 0x00, 0x00};
    static const uint8_t cdb_res[6] = {0x16, 0x00, 0x00, 0x00, 0x00, 0x00};
    static const uint8_t cdb_rel[6] = {0x17, 0x00, 0x00, 0x00, 0x00, 0x00};
    scsi_nd6(0, cdb_fmt, 0x00, 0x301);
    scsi_nd6(0, cdb_res, 0x00, 0x302);
    scsi_nd6(0, cdb_rel, 0x00, 0x303);

    static const uint8_t cdb_wr10[10] = {0x2A, 0x00, 0x00, 0x00, 0x00, 100, 0x00, 0x00, 4, 0x00};
    scsi_chk(0, cdb_wr10, 10, (void *)wbuf, 2048, 1, 0x00, 0x304);

    static const uint8_t cdb_vf0[10] = {0x2F, 0x00, 0x00, 0x00, 0x00, 100, 0x00, 0x00, 4, 0x00};
    static const uint8_t cdb_vf1[10] = {0x2F, 0x02, 0x00, 0x00, 0x00, 100, 0x00, 0x00, 4, 0x00};
    scsi_nodata(0, cdb_vf0, 10, 0x00, 0x305);
    scsi_chk(0, cdb_vf1, 10, (void *)wbuf, 2048, 1, 0x00, 0x306);

    static const uint8_t cdb_cd_rd[10] = {0x28, 0x00, 0x00, 0x00, 0x00, 0, 0x00, 0x00, 1, 0x00};
    scsi_chk(3, cdb_cd_rd, 10, (void *)cdbuf, 2048, 0, 0x00, 0x307);

    static const uint8_t cdb_rd10[10] = {0x28, 0x00, 0x00, 0x00, 0x00, 100, 0x00, 0x00, 4, 0x00};
    scsi_chk(0, cdb_rd10, 10, (void *)rbuf, 2048, 0, 0x00, 0x308);

    for (uint32_t i = 0; i < 2048; i++) chk_byte(0x309, i, wbuf[i], rbuf[i]);

    static const uint8_t cdb_oob[10] = {0x28, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 1, 0x00};
    scsi_chk(0, cdb_oob, 10, (void *)rbuf, 512, 0, 0x02, 0x30A);
    scsi0_rd6(cdb_sense, 18, 0x30B);
    if (mbuf[2] != 0x05 || mbuf[12] != 0x21) fail_io(0x30C, ((uint32_t)mbuf[2] << 8) | mbuf[12]);

    static const uint8_t cdb_tur[6]   = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    static const uint8_t cdb_inq[6]   = {0x12, 0x00, 0x00, 0x00, 36,   0x00};
    static const uint8_t cdb_eject[6] = {0x1B, 0x00, 0x00, 0x00, 0x02, 0x00};
    static const uint8_t cdb_spin[6]  = {0x1B, 0x00, 0x00, 0x00, 0x01, 0x00};
    static const uint8_t cdb_load[6]  = {0x1B, 0x00, 0x00, 0x00, 0x03, 0x00};

    scsi_nd6(3, cdb_tur,   0x00, 0x401);
    scsi_nd6(3, cdb_eject, 0x00, 0x402);
    scsi_rd_mbuf(3, cdb_inq, 6, 36, 0x403);
    if (mbuf[0] != 0x05) fail_io(0x403, mbuf[0]);
    // Unaligned (+2) non-multiple-of-4 (35B) 53C810 PH_DATA_IN partial-dword lead + tail flush
    {
        static const uint8_t cdb_i35[6] = {0x12, 0, 0, 0, 35, 0};
        volatile uint32_t *u32 = (volatile uint32_t *)0x00020100U;
        for (uint32_t i = 0; i < 10U; i++) u32[i] = 0xAAAAAAAAU;
        sync_mem();
        scsi_chk(3, cdb_i35, 6, (void *)0x00020102U, 35, 0, 0x00, 0x40A);
    }
    scsi_nd6(3, cdb_tur,   0x02, 0x404);
    scsi_rd_mbuf(3, cdb_sense, 6, 18, 0x405);
    if (mbuf[2] != 0x02 || mbuf[12] != 0x3A) fail_io(0x406, ((uint32_t)mbuf[2] << 8) | mbuf[12]);
    scsi_nd6(3, cdb_spin,  0x02, 0x407);
    scsi_nd6(3, cdb_load,  0x00, 0x408);
    scsi_nd6(3, cdb_tur,   0x00, 0x409);

    if ((in8(0x01F7) | in8(0x0177) | in8(0x0376)) != 0x00U) fail_io(0x501, in8(0x01F7));

    // FDC LOCK (0x94) -> 0x10 and DUMPREG (0x0E) -> 10 bytes with byte 7 bit 6 = 1
    out8(0x03F5, 0x94);
    if (in8(0x03F5) != 0x10) fail_io(0x502, in8(0x03F5));
    out8(0x03F5, 0x0E);
    uint8_t dr7 = 0;
    for (int i = 0; i < 10; i++) {
        if ((in8(0x03F4) & 0xD0U) != 0xD0U) fail_io(0x503, i);
        uint8_t b = in8(0x03F5);
        if (i == 7) dr7 = b;
    }
    if ((dr7 & 0x40U) == 0 || (in8(0x03F4) & 0xD0U) != 0x80U) fail_io(0x504, dr7);

    // GeekPort MAX186 CH6 io_card_version() 16-bit ISA probe (0x0360..0x0363)
    out16_be(0x0360, 0x3C00);
    for (int i = 0; i < 1000; i++) {
        uint16_t st = in16_be(0x0360);
        if (st & 0x0008U) break; // byte 0x361 bit 3
    }
    uint16_t raw_adc = in16_be(0x0362);
    uint16_t swapped = (uint16_t)((raw_adc >> 8) | (raw_adc << 8));
    if (swapped <= 256) fail_io(0x505, swapped);

    // MIDI 1 MSR[7:4] (ISA 0x03A6) motherboard_version() strap (0x80 -> Dual603-133 Rev 6) + loopback
    uint8_t midi1_msr = in8(0x03A6);
    if ((midi1_msr & 0xF0U) != 0x80U) fail_io(0x506, midi1_msr);
    out8(0x03A4, 0x1AU); // MCR: Loopback=1, OUT2=1, RTS=1 -> MSR[7:4] = {OUT2,OUT1,DTR,RTS} = 1001 = 0x90
    if ((in8(0x03A6) & 0xF0U) != 0x90U) fail_io(0x507, in8(0x03A6));
    out8(0x03A4, 0x00U); // Restore normal MCR -> MSR[7:4] = 0x80, clear delta read
    (void)in8(0x03A6);
    if (in8(0x03A6) != 0x80U) fail_io(0x508, in8(0x03A6));

    // CS4231A 16-bit Big-Endian Stereo 48 kHz Playback on 82378ZB DMA Channel 6!
    volatile uint16_t *pcm = (volatile uint16_t *)0x00040000U;
    for (int f = 0; f < 8; f++) {
        pcm[f * 2 + 0] = (uint16_t)(0x2000 + f * 0x0400); // Left BE16
        pcm[f * 2 + 1] = (uint16_t)(0xC000 + f * 0x0400); // Right BE16
    }
    sync_mem();

    // Program 82378ZB DMA Ch 6 exactly like kernel_joe start_isa_dma(6, 0x80040000, 32, 0x08, 0x30)
    static const uint8_t wss_s4[] = {12, 0x40, 8, 0xDC, 6, 0x00, 7, 0x00, 24, 0x00, 15, 0x03, 14, 0x00, 10, 0x02};
    setup_isa_dma2(6U, 0x08U, 0x80040000U, 32U, 0);
    wss_write_tbl(wss_s4, 8U);
    out8(0x0830, 0x29);  // TRD=1 | I9 (pause PDRQ on PI at half-buffer)
    out8(0x0831, 0x01);  // PEN=1
    out8(0x00D4, 0x02);  // Unmask Ch 6!

    // Wait for half-buffer PI #1 after 4 DMA sample transfers (16 of 32 bytes; Ch 6 TC not yet set)
    wait_int_src(0x00020000U, 1, 200000U, 0x506U);
    uint8_t i24 = wss_read(0x20 | 24);
    if ((i24 & 0x10U) == 0) fail_io(0x507, i24);
    if ((in8(0x00D0) & 0x04U) != 0) fail_io(0x50B, 0);
    wss_write(0x20 | 24, i24 & (uint8_t)~0x10U);
    wait_int_src(0x00020000U, 0, 1U, 0x508U);

    // Wait for full-buffer PI #2 after remaining 4 DMA sample transfers (32/32 bytes -> Ch 6 TC!)
    wait_int_src(0x00020000U, 1, 200000U, 0x50CU);
    i24 = wss_read(0x20 | 24);
    wss_write(0x20 | 24, i24 & (uint8_t)~0x10U);
    wss_write(9, 0x00); // Stop playback
    // Check 8237A DMA2 status register 0x00D0 latched Terminal Count on Ch 6 (bit 2 = 0x04) & auto-clears on read!
    uint8_t d2_st = in8(0x00D0);
    if ((d2_st & 0x04U) == 0) fail_io(0x509, d2_st);
    if ((in8(0x00D0) & 0x04U) != 0) fail_io(0x50A, 0);
    puts_com4("OK\n");

    // -----------------------------------------------------------------------
    // 5. Full-Duplex CS4231A Playback (DMA 6) + Post-Mix Capture (DMA 7)
    //    Under Concurrent NCR 53C810 SCSI DMA Contention
    // -----------------------------------------------------------------------

    volatile int16_t *play_fd = (volatile int16_t *)0x00041000U;
    volatile int16_t *cap_fd  = (volatile int16_t *)0x00042000U;
    for (int f = 0; f < 32; f++) {
        play_fd[f * 2 + 0] = (int16_t)(16000);
        play_fd[f * 2 + 1] = (int16_t)(-12000);
        cap_fd[f * 2 + 0]  = 0x1111; // Prime L1 D$ so DMA snoop invalidation is verified!
        cap_fd[f * 2 + 1]  = 0x2222;
    }
    sync_mem();

    static const uint8_t wss_s5[] = {
        0x4C, 0x40, 0x48, 0xDC, 0x5C, 0xD0, 16, 0x80,
        0, 0xC0, 1, 0xC0, 24, 0x00, 15, 11, 14, 0, 31, 15, 30, 0
    };
    setup_isa_dma2(6U, 0x18U, 0x80041000U, 128U, 0);
    setup_isa_dma2(7U, 0x14U, 0x80042000U, 64U,  0);
    wss_write_tbl(wss_s5, 11U);
    out8(0x0830, 0x09);         // Clear MCE
    out8(0x0831, 0x03);         // PEN=1, CEN=1!
    out8(0x00D4, 0x02);         // Unmask Ch 6
    out8(0x00D4, 0x03);         // Unmask Ch 7

    scsi_chk(0, cdb_rd10, 10, (void *)rbuf, 2048, 0, 0x00, 0x601);

    int saw_ci = 0;
    for (uint32_t spin = 0; spin < 400000U; spin++) {
        if (wss_read(24) & 0x20U) { saw_ci = 1; break; }
    }
    if (!saw_ci) fail_io(0x602, wss_read(24));
    uint8_t fd_i24 = wss_read(24);
    if (fd_i24 & 0x0FU) fail_io(0x603, fd_i24);
    wss_write(9, 0x00);
    wss_write(24, 0x00);
    if ((in8(0x00D0) & 0x08U) == 0) fail_io(0x604, 0);
    if (cap_fd[12] < 12000 || cap_fd[13] > -9000) fail_io(0x605, (uint16_t)cap_fd[12]);

    static const uint8_t cdb_toc_lba[10] = {0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 28, 0x00};
    scsi_rd_mbuf(3, cdb_toc_lba, 10, 28, 0x701);
    if (mbuf[1] != 26 || mbuf[2] != 1 || mbuf[3] != 2 || mbuf[13] != 0x10 || mbuf[14] != 2 || mbuf[18] != 0x08)
        fail_io(0x702, mbuf[1]);

    static const uint8_t cdb_toc_msf[10] = {0x43, 0x02, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 20, 0x00};
    scsi_rd_mbuf(3, cdb_toc_msf, 10, 20, 0x703);
    if (mbuf[9] != 0 || mbuf[10] != 29 || mbuf[11] != 23) fail_io(0x704, mbuf[10]);

    // READ TOC Format 1 (Multi-Session Info via SFF-8020i CDB[9][7:6]=01): mixed-mode CD has 1 data session (Track 1, LBA 0)
    static const uint8_t cdb_toc_sess[10] = {0x43, 0x00, 0x00, 0, 0, 0, 0, 0, 12, 0x40};
    static const uint8_t exp_toc_sess[12] = {0, 10, 1, 1, 0, 0x14, 1, 0, 0, 0, 0, 0};
    chk_toc_fmt1(cdb_toc_sess, exp_toc_sess, 0x718);

    volatile uint8_t *msel = (volatile uint8_t *)0x00020200U;
    for (int i = 0; i < 20; i++) msel[i] = 0;
    msel[4] = 0x0E; msel[5] = 0x0E; msel[6] = 0x04;
    msel[12] = 0x01; msel[13] = 0xC0; msel[14] = 0x02; msel[15] = 0xC0;
    sync_mem();
    static const uint8_t cdb_msel0e[6] = {0x15, 0x10, 0x00, 0x00, 20, 0x00};
    scsi_chk(3, cdb_msel0e, 6, (void *)msel, 20, 1, 0x00, 0x705);
    static const uint8_t cdb_msns0e[6] = {0x1A, 0x08, 0x0E, 0x00, 20, 0x00};
    scsi_rd_mbuf(3, cdb_msns0e, 6, 20, 0x706);
    if (mbuf[4 + 9] != 0xC0 || mbuf[4 + 11] != 0xC0) fail_io(0x707, mbuf[13]);

    static const uint8_t cdb_play_t2[10] = {0x48, 0x00, 0x00, 0x00, 2, 1, 0x00, 2, 1, 0x00};
    scsi_nodata(3, cdb_play_t2, 10, 0x00, 0x708);

    static const uint8_t cdb_subq[10] = {0x42, 0x02, 0x40, 0x01, 0x00, 0x00, 0x00, 0x00, 16, 0x00};
    scsi_rd_mbuf(3, cdb_subq, 10, 16, 0x709);
    if (mbuf[1] != 0x11 || mbuf[6] != 2) fail_io(0x70A, ((uint32_t)mbuf[1] << 8) | mbuf[6]);

    static const uint8_t cdb_pause[10]  = {0x4B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    static const uint8_t cdb_resume[10] = {0x4B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00};
    scsi_nodata(3, cdb_pause,  10, 0x00, 0x70B);
    scsi_rd_mbuf(3, cdb_subq,  10, 16, 0x70C);
    if (mbuf[1] != 0x12) fail_io(0x70C, mbuf[1]);
    scsi_nodata(3, cdb_resume, 10, 0x00, 0x70D);

    // Unmute CS4231A AUX1 (I2=0x08, I3=0x08 = 0 dB) with PEN=0 and capture AUX1 (I0/I1=0x40) via DMA Ch 7!
    static const uint8_t wss_aux[] = {2, 0x08, 3, 0x08, 0, 0x40, 1, 0x40, 24, 0x00, 31, 11, 30, 0, 9, 0x02};
    for (int f = 0; f < 16; f++) { cap_fd[f * 2 + 0] = 0; cap_fd[f * 2 + 1] = 0; }
    sync_mem();
    setup_isa_dma2(7U, 0x14U, 0x80042000U, 48U, 0);
    wss_write_tbl(wss_aux, 8U);
    out8(0x00D4, 0x03);
    saw_ci = 0;
    for (uint32_t spin = 0; spin < 400000U; spin++) {
        // Poll READ SUB-CHANNEL (0x42) concurrently while Redbook CD-DA frames stream over VD1!
        if (spin == 64U || spin == 512U || spin == 2048U) {
            if (scsi_exec(3, cdb_subq, 10, (void *)mbuf, 16, 0) != 0x00 || mbuf[1] != 0x11)
                fail_io(0x712, mbuf[1]);
        }
        if (wss_read(24) & 0x20U) { saw_ci = 1; break; }
    }
    if (!saw_ci) fail_io(0x70E, wss_read(24));
    wss_write(9, 0x00);
    if (cap_fd[20] < 7000 || cap_fd[21] > -6000) fail_io(0x70F, (uint16_t)cap_fd[20]);

    // READ CD (0xBE) & Toshiba XM-3701TA READ(12) (0xA8) BCD MSF DAE of Track 2 LBA 2048
    volatile uint8_t *dae = (volatile uint8_t *)0x00043000U;
    static const uint8_t cdb_daes[2][12] = {
        {0xBE, 0x04, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x01, 0x10, 0x00, 0x00},
        {0xA8, 0x00, 0x00, 0x29, 0x23, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x40}
    };
    for (uint32_t d = 0; d < 2U; d++) {
        for (int i = 0; i < 2352; i++) dae[i] = 0;
        sync_mem();
        scsi_chk(3, cdb_daes[d], 12, (void *)dae, 2352, 0, 0x00, d ? 0x716U : 0x710U);
        int16_t dae_l0 = (int16_t)((uint16_t)dae[0] | ((uint16_t)dae[1] << 8));
        int16_t dae_r0 = (int16_t)((uint16_t)dae[2] | ((uint16_t)dae[3] << 8));
        int16_t dae_last_r = (int16_t)((uint16_t)dae[2350] | ((uint16_t)dae[2351] << 8));
        if (dae_l0 != 12000 || dae_r0 != -10000 || dae_last_r >= -9000)
            fail_io(d ? 0x717U : 0x711U, (uint16_t)dae_l0);
    }

    {
        static const uint32_t __attribute__((section(".text.ro"))) ifly_hdr[8] = {
            0x50000000U, 0x80010010U, 0x98080000U, 0x0000DEADU,
            0x721A0000U, 0x00000000U, 0x98180000U, 0x00000000U
        };
        volatile uint32_t *sp = (volatile uint32_t *)0x00010000U;
        for (uint32_t round = 0; round < 64U; round++) {
            uint32_t si = 0;
            for (uint32_t h = 0; h < 8U; h++) stwbrx(&sp[si++], ifly_hdr[h]);
            for (uint32_t k = 0; k < (round & 7U); k++) {
                stwbrx(&sp[si++], 0x80000000U);
                stwbrx(&sp[si++], 0x00000000U);
            }
            stwbrx(&sp[si++], 0x98080000U);
            stwbrx(&sp[si++], 0x000055AAU);
            sync_mem();

            (void)in8(0x100C); (void)in8(0x1042); (void)in8(0x1043); (void)in8(0x101A);
            out8(0x1014, 0x04U);

            stwbrx((volatile void *)0x8000102CU, 0x80010000U);
            uint32_t saw_intf = 0, saw_sir = 0;
            for (uint32_t spin = 0; spin < 10000U; spin++) {
                out8(0x1014, 0x20U);
                uint8_t ist = in8(0x1014);
                if (ist & 0x04U) { saw_intf = 1; out8(0x1014, 0x04U); }
                if (ist & 0x01U) {
                    uint8_t dst = in8(0x100C);
                    if ((dst & 0x04U) && lwbrx((volatile void *)0x80001030U) == 0x000055AAU) saw_sir = 1;
                    else fail_io(0x713, dst);
                    break;
                }
            }
            if (!saw_intf || !saw_sir) fail_io(0x714, round);
            (void)in8(0x101A);
            if (in8(0x1014) & 0x20U) fail_io(0x715, in8(0x1014));
        }
    }
    puts_com4("OK\n");

    // -----------------------------------------------------------------------
    // 7. Cirrus CL-GD5434 32-bpp TrueColor Pitch (16B CR13) & 32x32 HW Cursor
    // -----------------------------------------------------------------------

    svga_enable_640x480x32();

    // Write distinct B,G,R,A pixels on row 0 (offset 0 & 1320), row 1 (offset 2560), and blue backdrop under cursor
    volatile uint32_t *lfb = (volatile uint32_t *)0xC0000000U;
    lfb[0 * 640 + 10]  = 0x11223300U; // (10, 0)  -> R=0x33, G=0x22, B=0x11
    lfb[0 * 640 + 330] = 0x44556600U; // (330, 0) -> R=0x66, G=0x55, B=0x44 (byte 1320)
    lfb[1 * 640 + 10]  = 0x77889900U; // (10, 1)  -> R=0x99, G=0x88, B=0x77 (byte 2600)
    for (int y = 28; y < 68; y++) {
        for (int x = 24; x < 64; x++) {
            lfb[y * 640 + x] = 0x98663300U; // Blue backdrop -> R=0x33, G=0x66, B=0x98
        }
    }

    // Program 32x32 I-beam cursor at 0xC01FFF00..0xC01FFFFF, positioned at (32, 32)
    fill_vram(0x1FFF00U, 256U, 0x00U);
    volatile uint8_t *cur_vram = (volatile uint8_t *)0xC01FFF00U;
    for (uint32_t r = 0; r < 16U; r++) {
        uint8_t v = (r == 0U || r == 15U) ? 0xEEU : 0x10U;
        cur_vram[r * 4U]        = v;
        cur_vram[128U + r * 4U] = v;
    }
    sync_mem();

    // Cursor extra palette: 0x00 = white BG, 0x0F = black FG
    static const uint8_t cur_sr[] = {0x10, 4, 0x11, 4, 0x13, 0x3F, 0x12, 0x01};
    vga_idx_wr(0x03C4, 0x12, 0x02);
    out8(0x03C8, 0x0F); for (int i = 0; i < 3; i++) out8(0x03C9, 0x00);
    out8(0x03C8, 0x00); for (int i = 0; i < 3; i++) out8(0x03C9, 0x3F);
    vga_wr_tbl(0x03C4, cur_sr, 4U);

    // Wait through three VBlank intervals so scanout captures the complete 32-bpp + cursor frame
    for (int f = 0; f < 3; f++) {
        while ((in8(0x03DA) & 0x08U) != 0) {}
        while ((in8(0x03DA) & 0x08U) == 0) {}
    }
    run_svga_bitblt_tests();

    // -----------------------------------------------------------------------
    // 8. Pre-Warm-Reset sound.c Multi-Buffer CS4231A Playback
    // -----------------------------------------------------------------------

    run_sound_c_playback(0x62, 0x63, 0x800);

    {
        uint32_t sum = 0;
        for (uint8_t i = 14; i <= 62; i++) {
            uint8_t v = cmos_expected_byte(i);
            cmos_write(i, v);
            sum += v;
        }
        static const uint8_t wr_bin[] = {64U, 0x01U, 11U, 0x87U, 9U, 126U, 4U, 15U, 11U, 0x47U};
        cmos_write(63, (uint8_t)(sum & 0xFFU));
        vga_wr_tbl(0x0070, wr_bin, 5U);
        verify_cmos_block(0x880);
    }

    // Signal host backpressure, then sync to scanline start (hx==0) so 8042 0xFE hits mid-64-beat VRAM burst
    out8(0x0C00, 0x71);
    while ((in8(0x03DA) & 0x08U) != 0) {}
    while ((in8(0x03DA) & 0x01U) == 0) {}
    while ((in8(0x03DA) & 0x09U) != 0) {}
    out8(0x0064, 0xFE);
    for (;;) {}
}

#pragma clang attribute pop
