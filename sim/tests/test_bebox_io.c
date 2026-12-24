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

static inline void stwbrx(volatile void *addr, uint32_t val) {
    __asm__ volatile("stwbrx %0, 0, %1; sync" :: "r"(val), "r"(addr) : "memory");
}

static inline uint32_t lwbrx(const volatile void *addr) {
    uint32_t v;
    __asm__ volatile("lwbrx %0, 0, %1; sync" : "=r"(v) : "r"(addr) : "memory");
    return v;
}

static inline uint32_t tb_read(void) {
    uint32_t v;
    __asm__ volatile("mftb %0" : "=r"(v));
    return v;
}

static void delay_tb(uint32_t ticks) {
    uint32_t start = tb_read();
    while ((uint32_t)(tb_read() - start) < ticks) {}
}

static __attribute__((noinline)) void cmos_write(uint8_t idx, uint8_t val) {
    out8(0x0070, idx);
    out8(0x0071, val);
}

static __attribute__((noinline)) uint8_t cmos_read(uint8_t idx) {
    out8(0x0070, idx);
    return in8(0x0071);
}

static uint8_t cmos_expected_byte(uint8_t idx) {
    if (idx == 14) return 0x42; // 'B'
    if (idx == 15) return 0x65; // 'e'
    if (idx == 16) return 0x42; // 'B'
    if (idx == 17) return 0x58; // 'X'
    if (idx == 50) return 0x42; // Non-0x19 century/boot byte
    return (uint8_t)(((uint32_t)idx * 37U + 0x13U) & 0xFFU);
}

static void putc_com4(char c) {
    while ((in8(0x038D) & 0x20U) == 0) {}
    out8(0x0388, (uint8_t)c);
}

static __attribute__((noinline)) void puts_com4(const char *s) {
    while (*s) putc_com4(*s++);
}

static void puthex(uint32_t v) {
    static const char hx[] = "0123456789ABCDEF";
    for (int i = 28; i >= 0; i -= 4) putc_com4(hx[(v >> i) & 0xF]);
}

static __attribute__((noinline, noreturn, minsize)) void fail_io(uint32_t code, uint32_t got) {
    puts_com4("\n[IO_TEST] FAIL code=0x");
    puthex(code);
    puts_com4(" got=0x");
    puthex(got);
    puts_com4("\n");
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
    // STATUS, MSG_IN, CLEAR ACK, WAIT DISCONNECT, INT 0xAA55
    stwbrx(&prog[idx++], 0x0B000001U);
    stwbrx(&prog[idx++], 0x80010120U);
    stwbrx(&prog[idx++], 0x0F000001U);
    stwbrx(&prog[idx++], 0x80010124U);
    // Clear SCNTL2[7] (expect disconnect), CLEAR ACK, WAIT DISCONNECT, INT 0xAA55
    stwbrx(&prog[idx++], 0x7C027F00U);
    stwbrx(&prog[idx++], 0x00000000U);
    stwbrx(&prog[idx++], 0x60000040U);
    stwbrx(&prog[idx++], 0x00000000U);
    stwbrx(&prog[idx++], 0x48000000U);
    stwbrx(&prog[idx++], 0x00000000U);
    stwbrx(&prog[idx++], 0x98080000U);
    stwbrx(&prog[idx++], 0x0000AA55U);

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

static __attribute__((noinline)) void wss_write(uint8_t reg, uint8_t val) {
    out8(0x0830, reg);
    out8(0x0831, val);
}

static __attribute__((noinline)) uint8_t wss_read(uint8_t reg) {
    out8(0x0830, reg);
    return in8(0x0831);
}

static __attribute__((noinline, minsize)) void verify_cmos_block(uint32_t err_base) {
    uint32_t sum = 0;
    for (uint8_t i = 14; i <= 62; i++) {
        uint8_t got = cmos_read(i);
        uint8_t exp = cmos_expected_byte(i);
        if (got != exp) {
            fail_io(err_base + ((i == 50) ? 1U : 0U),
                    ((uint32_t)i << 16) | ((uint32_t)exp << 8) | got);
        }
        sum += got;
    }
    uint8_t cksum = cmos_read(63);
    if (cksum != (uint8_t)(sum & 0xFFU)) {
        fail_io(err_base + 2U, ((sum & 0xFFU) << 8) | cksum);
    }
}

static __attribute__((noinline, minsize)) void svga_enable_640x480x32(void) {
    // Enable Cirrus SVGA (PCI Dev 13: 0x80006804) I/O + MMIO
    stwbrx((volatile void *)0x80000CF8U, 0x80006804U);
    stwbrx((volatile void *)0x80000CFCU, 0x00000003U);

    // Program 640x480x32-bpp (SR07=0x19, SR0F=0x38, Hidden DAC=0xC5, CR13=0xA0 -> 2560 B/row)
    out8(0x03C4, 0x06); out8(0x03C5, 0x12);
    out8(0x03C4, 0x07); out8(0x03C5, 0x19);
    out8(0x03C4, 0x0F); out8(0x03C5, 0x38);
    out8(0x03C4, 0x01); out8(0x03C5, 0x01);
    (void)in8(0x03C8);
    (void)in8(0x03C6); (void)in8(0x03C6); (void)in8(0x03C6); (void)in8(0x03C6);
    out8(0x03C6, 0xC5);

    out8(0x03D4, 0x01); out8(0x03D5, 79);
    out8(0x03D4, 0x12); out8(0x03D5, 0xDF);
    out8(0x03D4, 0x07); out8(0x03D5, 0x12);
    out8(0x03D4, 0x0C); out8(0x03D5, 0x00);
    out8(0x03D4, 0x0D); out8(0x03D5, 0x00);
    out8(0x03D4, 0x1B); out8(0x03D5, 0x02);
    out8(0x03D4, 0x13); out8(0x03D5, 0xA0);
}

static __attribute__((noinline, minsize)) void start_isa_dma_ch6(uint32_t pci_addr, uint16_t len_bytes) {
    uint16_t cnt = (uint16_t)(len_bytes - 1U);
    out8(0x00D4, 0x06); // Mask Ch 6
    out8(0x00D6, 0x0A); // Demand Read (Mem->Dev), single-cycle, Ch 6
    out8(0x04D6, 0x32); // 8-bit I/O count-by-bytes, Ch 6
    out8(0x00D8, 0x00); // Clear byte flip-flop
    out8(0x00C8, (uint8_t)(pci_addr & 0xFFU));
    out8(0x00C8, (uint8_t)((pci_addr >> 8) & 0xFFU));
    out8(0x0089, (uint8_t)((pci_addr >> 16) & 0xFFU));
    out8(0x0489, (uint8_t)((pci_addr >> 24) & 0xFFU));
    out8(0x00CA, (uint8_t)(cnt & 0xFFU));
    out8(0x00CA, (uint8_t)(cnt >> 8));
    out8(0x00D4, 0x02); // Unmask Ch 6
}

// BeOS sound.c ordering: R0 = 0x29 (TRD | I9), PEN = 1 before DMA unmask, 2 buffers w/ PI reload
static __attribute__((noinline, minsize)) void run_sound_c_playback(uint8_t mark_start, uint8_t mark_end, uint32_t err_base) {
    volatile int16_t *buf1 = (volatile int16_t *)0x00044000U;
    volatile int16_t *buf2 = (volatile int16_t *)0x00045000U;
    for (int f = 0; f < 24; f++) {
        buf1[f * 2 + 0] = (int16_t)24000;
        buf1[f * 2 + 1] = (int16_t)-20000;
        buf2[f * 2 + 0] = (int16_t)-24000;
        buf2[f * 2 + 1] = (int16_t)20000;
    }
    sync_mem();

    wss_write(12, 0x40);        // Mode 2
    wss_write(0x40 | 8, 0xDB);  // 16-bit BE stereo, 44.1 kHz
    wss_write(0x40 | 9, 0x00);  // CAL=00, PEN=0, CEN=0
    out8(0x0830, 0x00);         // Clear MCE
    while (wss_read(11) & 0x20U) {}
    wss_write(16, 0x80);        // OLB=1 (0 dB)
    wss_write(2,  0x88);        // Mute AUX1
    wss_write(3,  0x88);
    wss_write(6,  0x00);        // DAC L 0 dB
    wss_write(7,  0x00);        // DAC R 0 dB
    wss_write(24, 0x00);        // Clear PI/CI/TI
    wss_write(15, 23);          // 24 frames per PI
    wss_write(14, 0);
    wss_write(10, 0x02);        // IEN=1

    out8(0x0C00, mark_start);
    out8(0x00D4, 0x06);         // Keep Ch 6 masked while arming PEN=1
    out8(0x0830, 0x29);         // TRD=1 | I9
    out8(0x0831, 0x01);         // PEN=1 before start_isa_dma
    start_isa_dma_ch6(0x80044000U, 96);

    volatile uint32_t *int_src = (volatile uint32_t *)0x7FFFF2F0U;
    int saw_pi = 0;
    for (uint32_t spin = 0; spin < 400000U; spin++) {
        if (*int_src & 0x00020000U) { saw_pi = 1; break; }
    }
    if (!saw_pi) fail_io(err_base + 0U, *int_src);
    uint8_t i24_1 = wss_read(0x20 | 24);
    if ((i24_1 & 0x10U) == 0 || (i24_1 & 0x0FU) != 0)
        fail_io(err_base + 1U, i24_1);

    // Reload DMA Ch 6 with Buffer 2 without clearing PEN, then clear PI while keeping TRD=1
    start_isa_dma_ch6(0x80045000U, 96);
    wss_write(0x20 | 24, i24_1 & (uint8_t)~0x10U);
    for (uint32_t spin = 0; spin < 256U; spin++) {
        if ((*int_src & 0x00020000U) == 0) break;
    }
    if (*int_src & 0x00020000U) fail_io(err_base + 2U, *int_src);

    saw_pi = 0;
    for (uint32_t spin = 0; spin < 400000U; spin++) {
        if (*int_src & 0x00020000U) { saw_pi = 1; break; }
    }
    if (!saw_pi) fail_io(err_base + 3U, *int_src);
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
    volatile uint32_t *int_src = (volatile uint32_t *)0x7FFFF2F0U;
    for (int i = 0; i < 6; i++) {
        int saw_pic = 0;
        for (uint32_t spin = 0; spin < 200000U; spin++) {
            if (*int_src & (1U << 5)) { saw_pic = 1; break; }
        }
        if (!saw_pic) fail_io(err_base + 0U, (uint32_t)i);

        uint8_t vec = *(volatile uint8_t *)0xBFFFFFF0U;
        eieio();
        if (vec != 0x01U) fail_io(err_base + 1U, ((uint32_t)i << 8) | vec);

        uint8_t kst = in8(0x0064);
        if ((kst & 0x21U) != 0x01U) fail_io(err_base + 2U, ((uint32_t)i << 8) | kst);

        uint8_t sc = in8(0x0060);
        if (sc != exp_set2[i])
            fail_io(err_base + 3U, ((uint32_t)i << 16) | ((uint32_t)exp_set2[i] << 8) | sc);
    }
}

// r3.rom boot-menu 8042 raw Set-2 + 80 us delayed IBF poll + 8259A AEOI IRQ 1 (0xBFFFFFF0 IACK)
static __attribute__((noinline, minsize)) void run_r3_kbd_pic_test(void) {
    pic_init_8259(0x0020, 0x00, 0x04, 0xFD); // Master PIC: vec 0x00, AEOI=1, unmask IRQ 1
    out8(0x00A1, 0xFF);                      // Mask all Slave IRQs

    // Drain any stale output byte before sending 0x60 Write Command Byte
    while (in8(0x0064) & 0x01U) (void)in8(0x0060);

    out8(0x0064, 0x60);
    delay_tb(660U); // ~80 us @ 8.25 MHz TB (~2,667 clk_sys cycles: > 45 us, < 245 us)
    uint8_t st1 = in8(0x0064);
    uint8_t st2 = in8(0x0064);
    int ibf_ok = ((st1 & 0x02U) != 0) && ((st2 & 0x02U) == 0);

    out8(0x0060, 0x05); // cmd_byte = 0x05 (SYS=1, XLAT=0 raw Set-2, EN_IRQ1=1)
    kbd_wait_ibf();

    // Boundary check: ~180 us (1480 TB ticks @ 8.25 MHz) inside ~245 us timeout
    out8(0x0064, 0x60);
    delay_tb(1480U);
    uint8_t st3 = in8(0x0064);
    uint8_t st4 = in8(0x0064);
    int ibf_180_ok = ((st3 & 0x02U) != 0) && ((st4 & 0x02U) == 0);
    out8(0x0060, 0x05);
    kbd_wait_ibf();

    out8(0x0C00, 0x61); // Trigger host PS/2 Set-2 Down Arrow (make+break) + Return (make)
    verify_set2_irq1_seq(0x941);

    volatile uint32_t *int_src = (volatile uint32_t *)0x7FFFF2F0U;
    out8(0x0021, 0xFF); // Re-mask Master PIC
    for (uint32_t spin = 0; spin < 256U; spin++) {
        if ((*int_src & (1U << 5)) == 0) break;
    }
    if (*int_src & (1U << 5)) fail_io(0x945, *int_src);
    if (!ibf_ok) fail_io(0x940, ((uint32_t)st1 << 8) | st2);
    if (!ibf_180_ok) fail_io(0x946, ((uint32_t)st3 << 8) | st4);
}

static __attribute__((noinline, minsize)) uint32_t pci_cfg_read32(uint32_t cfg_addr) {
    stwbrx((volatile void *)0x80000CF8U, cfg_addr);
    return lwbrx((volatile void *)0x80000CFCU);
}

static __attribute__((noinline, minsize)) void pci_cfg_write32(uint32_t cfg_addr, uint32_t val) {
    stwbrx((volatile void *)0x80000CF8U, cfg_addr);
    stwbrx((volatile void *)0x80000CFCU, val);
}

static __attribute__((noinline, minsize)) void arm_scsi_ptrs(uint32_t dsa, uint32_t tmp, uint32_t dsp, uint32_t err_base) {
    pci_cfg_write32(0x80006004U, 0x00000007U); // Enable 53C810 I/O + MMIO + BM
    out8(0x1038, 0x01U);                        // DMODE.MAN=1 (prevent SCRIPTS launch on R_DSP write)
    stwbrx((volatile void *)0x80001010U, dsa);
    stwbrx((volatile void *)0x8000101CU, tmp);
    stwbrx((volatile void *)0x8000102CU, dsp);
    if (lwbrx((volatile void *)0x80001010U) != dsa) fail_io(err_base + 0U, lwbrx((volatile void *)0x80001010U));
    if (lwbrx((volatile void *)0x8000101CU) != tmp) fail_io(err_base + 1U, lwbrx((volatile void *)0x8000101CU));
    if (lwbrx((volatile void *)0x8000102CU) != dsp) fail_io(err_base + 2U, lwbrx((volatile void *)0x8000102CU));
}

static __attribute__((noinline, minsize)) void verify_scsi_ptrs_zero(uint32_t err_base) {
    uint32_t c_dsp = pci_cfg_read32(0x800060ACU);
    uint32_t c_dsa = pci_cfg_read32(0x80006090U);
    uint32_t c_tmp = pci_cfg_read32(0x8000609CU);
    if (c_dsp != 0U) fail_io(err_base + 0U, c_dsp);
    if (c_dsa != 0U) fail_io(err_base + 1U, c_dsa);
    if (c_tmp != 0U) fail_io(err_base + 2U, c_tmp);

    // Enable BAR0 I/O without issuing ISTAT.SRST and confirm zero readback
    pci_cfg_write32(0x80006004U, 0x00000007U);
    uint32_t i_dsp = lwbrx((volatile void *)0x8000102CU);
    uint32_t i_dsa = lwbrx((volatile void *)0x80001010U);
    uint32_t i_tmp = lwbrx((volatile void *)0x8000101CU);
    if (i_dsp != 0U) fail_io(err_base + 3U, i_dsp);
    if (i_dsa != 0U) fail_io(err_base + 4U, i_dsa);
    if (i_tmp != 0U) fail_io(err_base + 5U, i_tmp);
}

static const uint32_t k_l2_addrs[4] = {
    0x00050000U, 0x00051240U, 0x00054880U, 0x0005A3C0U
};

static __attribute__((noinline, minsize)) void arm_l2_sentinels(uint32_t seed) {
    *(volatile uint32_t *)0x00003010U = 0x13572468U ^ seed;
    *(volatile uint32_t *)0x00003014U = 0xFEEDBABEU;
    for (uint32_t i = 0; i < 4U; i++) {
        volatile uint32_t *p = (volatile uint32_t *)k_l2_addrs[i];
        p[0] = (0xCAFE0000U | (i << 8)) ^ seed;
        p[1] = (0xBEEF0010U | (i << 8)) ^ (seed * 3U);
        p[6] = (0xDEAD0060U | (i << 8)) ^ (seed * 5U);
        p[7] = (0xC0DE0070U | (i << 8)) ^ (seed * 7U);
    }
    sync_mem();
}

static __attribute__((noinline, minsize)) void verify_l2_sentinels(uint32_t seed, int expect_magic, uint32_t err_base) {
    uint32_t got_magic = *(volatile uint32_t *)0x00003014U;
    if (expect_magic) {
        if (got_magic != 0xFEEDBABEU) fail_io(err_base + 0U, got_magic);
        uint32_t got_3010 = *(volatile uint32_t *)0x00003010U;
        if (got_3010 != (0x13572468U ^ seed)) fail_io(err_base + 1U, got_3010);
    } else {
        if (got_magic != 0x00000000U) fail_io(err_base + 2U, got_magic);
    }
    for (uint32_t i = 0; i < 4U; i++) {
        volatile uint32_t *p = (volatile uint32_t *)k_l2_addrs[i];
        uint32_t e0 = (0xCAFE0000U | (i << 8)) ^ seed;
        uint32_t e1 = (0xBEEF0010U | (i << 8)) ^ (seed * 3U);
        uint32_t e6 = (0xDEAD0060U | (i << 8)) ^ (seed * 5U);
        uint32_t e7 = (0xC0DE0070U | (i << 8)) ^ (seed * 7U);
        if (p[0] != e0) fail_io(err_base + 4U + i, p[0]);
        if (p[1] != e1) fail_io(err_base + 8U + i, p[1]);
        if (p[6] != e6) fail_io(err_base + 12U + i, p[6]);
        if (p[7] != e7) fail_io(err_base + 16U + i, p[7]);
    }
}

// Post-soft-reboot (blr 0xFFF00100, mach_rst==0) 8042 + 8259A ICW1 regression
static __attribute__((noinline, minsize)) void run_soft_reboot_8042_pic_test(void) {
    volatile uint32_t *cpu0_mask = (volatile uint32_t *)0x7FFFF0F0U;
    volatile uint32_t *int_src   = (volatile uint32_t *)0x7FFFF2F0U;

    // Reload PIT Ch 0 (Mode 2, 0xFFFF) so IRQ 0 remains idle during PIC IRR checks
    out8(0x0043, 0x34); out8(0x0040, 0xFF); out8(0x0040, 0xFF);

    out8(0x0021, 0xFF); out8(0x00A1, 0xFF);
    out8(0x04D0, 0x00); out8(0x04D1, 0x00);
    while (in8(0x0064) & 0x01U) (void)in8(0x0060);

    // Arm active OS 8042 state: cmd_byte=0x07 (SYS|EN_IRQ12|EN_IRQ1), AUX enabled & streaming
    kbd_cmd_data(0x60, 0x07);
    out8(0x0064, 0xA8); kbd_wait_ibf();
    kbd_cmd_data(0xD4, 0xF4);

    int got_ack = 0;
    for (uint32_t s = 0; s < 5000U; s++) {
        if ((in8(0x0064) & 0x21U) == 0x21U) {
            if (in8(0x0060) == 0xFAU) got_ack = 1;
            break;
        }
    }
    if (!got_ack) fail_io(0x9C0, in8(0x0064));

    // Inject mouse packet: byte 0 lands in out_buf (IRQ 12 -> Slave IRR[4]), bytes 1..2 remain in aux_q
    out8(0x0C00, 0x65);
    int got_ms = 0;
    for (uint32_t s = 0; s < 5000U; s++) {
        if ((in8(0x0064) & 0x21U) == 0x21U) { got_ms = 1; break; }
    }
    if (!got_ms) fail_io(0x9C1, in8(0x0064));

    // Confirm Slave IRR[4] latched while masked, then verify Slave ICW1 clears IRR and pic_read_isr
    out8(0x00A0, 0x0A);
    if ((in8(0x00A0) & 0x10U) == 0U) fail_io(0x9C2, in8(0x00A0));
    out8(0x00A0, 0x0B);
    pic_init_8259(0x00A0, 0x08, 0x02, 0xFF);
    uint8_t sirr_raw = in8(0x00A0);
    out8(0x00A0, 0x0A);
    uint8_t sirr = in8(0x00A0);
    if (sirr_raw != 0x00U || sirr != 0x00U)
        fail_io(0x9C3, ((uint32_t)sirr_raw << 8) | sirr);

    // Latch stale Master IRR[1] while masked via 0xD2 (bytes 1..2 remain queued in aux_q)
    kbd_cmd_data(0xD2, 0x77);
    out8(0x0020, 0x0A);
    if ((in8(0x0020) & 0x02U) == 0U) fail_io(0x9C4, in8(0x0020));
    out8(0x0020, 0x0B);

    // Re-init Master 8259A via ICW1..4, unmask IRQ 1/2 (IMR=0xF9), enable BeBox CPU0_MASK PIC bit
    pic_init_8259(0x0020, 0x00, 0x04, 0xF9);
    *cpu0_mask = 0x80000020U; // MSR[EE] remains 0
    eieio();

    uint8_t mirr_raw = in8(0x0020);
    out8(0x0020, 0x0A);
    uint8_t mirr = in8(0x0020);
    if (mirr_raw != 0x00U || mirr != 0x00U || (*int_src & (1U << 5)) != 0U)
        fail_io(0x9C5, ((uint32_t)mirr_raw << 16) | ((uint32_t)mirr << 8) | ((*int_src >> 5) & 1U));

    // 8042 0xAA Self-Test: resets cmd_byte=0x34, flushes queues, returns 0x55 without IRQ 1
    out8(0x0064, 0xAA);
    kbd_wait_ibf();
    for (int k = 0; k < 16; k++) (void)in8(0x0064);
    out8(0x0020, 0x0A);
    uint8_t irr_aa = in8(0x0020);
    if ((irr_aa & 0x02U) != 0U || (*int_src & ((1U << 5) | (1U << 16))) != 0U)
        fail_io(0x9C6, ((uint32_t)irr_aa << 16) | (*int_src & 0xFFFFU));
    uint8_t st_aa = in8(0x0064);
    uint8_t val_aa = in8(0x0060);
    if ((st_aa & 0x21U) != 0x01U || val_aa != 0x55U)
        fail_io(0x9C7, ((uint32_t)st_aa << 8) | val_aa);

    // Inject mouse packet after 0xAA while dis_aux==1: old aux_q flushed & new packet suppressed
    out8(0x0C00, 0x66);
    delay_tb(1000U);
    uint8_t st_ms1 = in8(0x0064);
    if ((st_ms1 & 0x01U) != 0U) fail_io(0x9C8, st_ms1);

    // 0xAE + 0x20 Read Command Byte: must return 0x24 without firing IRQ 1
    out8(0x0064, 0xAE); kbd_wait_ibf();
    out8(0x0064, 0x20); kbd_wait_ibf();
    for (int k = 0; k < 32; k++) (void)in8(0x0064);
    out8(0x0020, 0x0A);
    uint8_t irr_20 = in8(0x0020);
    if ((irr_20 & 0x02U) != 0U || (*int_src & ((1U << 5) | (1U << 16))) != 0U)
        fail_io(0x9C9, ((uint32_t)irr_20 << 16) | (*int_src & 0xFFFFU));
    uint8_t st_20 = in8(0x0064);
    uint8_t cmd_rd = in8(0x0060);
    if ((st_20 & 0x21U) != 0x01U || cmd_rd != 0x24U)
        fail_io(0x9CA, ((uint32_t)st_20 << 8) | cmd_rd);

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

__attribute__((minsize)) void c_io_main(void) {
    // Detect warm-reboot stage via CMOS[14..17] magic signature ("BeBX") + CMOS[64]
    int is_warm = (cmos_read(14) == 0x42 && cmos_read(15) == 0x65 &&
                   cmos_read(16) == 0x42 && cmos_read(17) == 0x58);
    uint8_t boot_stage = is_warm ? cmos_read(64) : 0U;

    if (boot_stage == 1U) {
        puts_com4("[IO_TEST] Boot #2 (post-8042-0xFE): verifying CMOS [14..63]... ");
        verify_cmos_block(0x900);
        puts_com4("OK\n");

        cmos_write(64, 0x02U);
        svga_enable_640x480x32();
        while ((in8(0x03DA) & 0x08U) != 0) {}

        // Arm non-zero 53C810 R_DSA/R_TEMP/R_DSP and dirty L2 sentinel lines + [0x3014]=0xFEEDBABE
        arm_scsi_ptrs(0x80021122U, 0x80033344U, 0x80015566U, 0x908);
        arm_l2_sentinels(0x11110001U);

        puts_com4("  Boot #2: SVGA active, requesting OSD warm_rst #1 (same RAM)...\n");
        out8(0x0C00, 0x72);

        // Scratch region 0x00068000..0x0006BFFC avoids aliasing L2 sentinel lines & 0x3014
        volatile uint32_t *scratch = (volatile uint32_t *)0x00068000U;
        uint32_t idx = 0;
        for (;;) {
            scratch[idx & 0xFFFU] = idx ^ 0x5A5A0000U;
            idx += 8U;
        }
    }

    if (boot_stage == 2U) {
        puts_com4("[IO_TEST] Boot #3 (post-OSD warm_rst #1): verifying CMOS [14..63]... ");
        verify_cmos_block(0x910);
        puts_com4("OK\n");

        puts_com4("  Boot #3: 53C810 R_DSP/R_DSA/R_TEMP zeroed on warm_rst... ");
        verify_scsi_ptrs_zero(0x950);
        puts_com4("OK\n");

        puts_com4("  Boot #3: dirty L2 write-back flush + [0x3014] preserved... ");
        verify_l2_sentinels(0x11110001U, 1, 0x960);
        puts_com4("OK\n");

        puts_com4("  Boot #3: post-warm-reset sound.c CS4231A playback... ");
        run_sound_c_playback(0x73, 0x74, 0x920);
        puts_com4("OK\n");

        puts_com4("  Boot #3: r3.rom 8042 Set-2 + 80us IBF + 8259A AEOI IRQ1... ");
        run_r3_kbd_pic_test();
        puts_com4("OK\n");

        puts_com4("  Boot #3: soft-reboot 8042 0xAA/0x20 + 8259A ICW1 IRR clear... ");
        run_soft_reboot_8042_pic_test();
        puts_com4("OK\n");

        // Re-arm [0x3014]=0xFEEDBABE, new dirty L2 sentinels, & 53C810 ptrs; switch cfg_mem_sel & warm_rst #2
        cmos_write(64, 0x03U);
        svga_enable_640x480x32();
        while ((in8(0x03DA) & 0x08U) != 0) {}
        arm_scsi_ptrs(0x800299AAU, 0x8003BBCCU, 0x80017788U, 0x988);
        arm_l2_sentinels(0x22220002U);

        puts_com4("  Boot #3: requesting OSD warm_rst #2 (cfg_mem_sel 32M->64M)...\n");
        out8(0x0C00, 0x75);

        volatile uint32_t *scratch = (volatile uint32_t *)0x00068000U;
        uint32_t idx = 0;
        for (;;) {
            scratch[idx & 0xFFFU] = idx ^ 0xA5A50000U;
            idx += 8U;
        }
    }

    if (boot_stage == 3U) {
        puts_com4("[IO_TEST] Boot #4 (post-OSD warm_rst #2, RAM changed): verifying CMOS... ");
        verify_cmos_block(0x990);
        puts_com4("OK\n");

        puts_com4("  Boot #4: 53C810 ptrs zeroed + L2 flush + [0x3014] invalidated... ");
        verify_scsi_ptrs_zero(0x9A0);
        verify_l2_sentinels(0x22220002U, 0, 0x9D0);
        puts_com4("OK\n");

        puts_com4("  Boot #4: programming alarm + upper CMOS & triggering OSD Save RTC NVRAM...\n");
        cmos_write(3,   0x37U); // Minutes alarm (M10K + rtc_alrm_v[1])
        cmos_write(6,   0x05U); // Day-of-week   (M10K + rtc_alrm_v[3])
        cmos_write(127, 0xC9U); // Top byte of 128-byte bq3285 CMOS RAM
        cmos_write(64,  0x04U); // Stage 4 -> Boot #5 after cold power-cycle reload
        out8(0x0C00, 0x76);

        // Continuously read CMOS over ISA 0x70/0x71 while VD4 SD sector save streams in background
        for (;;) {
            verify_cmos_block(0x9E0);
            if (cmos_read(3) != 0x37U || cmos_read(6) != 0x05U || cmos_read(127) != 0xC9U)
                fail_io(0x9E4, ((uint32_t)cmos_read(3) << 16) | ((uint32_t)cmos_read(6) << 8) | cmos_read(127));
        }
    }

    if (boot_stage == 4U) {
        puts_com4("[IO_TEST] Boot #5 (post-cold power-off + SD /saves NVRAM reload): verifying CMOS... ");
        verify_cmos_block(0x9F0);
        if (cmos_read(3) != 0x37U || cmos_read(6) != 0x05U ||
            cmos_read(1) != 0x00U || cmos_read(5) != 0x00U ||
            cmos_read(64) != 0x04U || cmos_read(127) != 0xC9U) {
            fail_io(0x9F4, ((uint32_t)cmos_read(3) << 16) | ((uint32_t)cmos_read(6) << 8) | cmos_read(127));
        }
        puts_com4("OK\n");

        puts_com4("[IO_TEST] ALL FULL-SYSTEM BEBOX I/O TESTS PASSED!\n");
        out8(0x0C00, 0xA5);
        for (;;) {}
    }

    // Boot #1: Verify blank 0xFF (pre=1) VD4 mount restored factory default CMOS (0x00 + CMOS[50]=0x19)
    if (cmos_read(50) != 0x19U || cmos_read(14) != 0x00U || cmos_read(63) != 0x00U || cmos_read(6) != 0x02U) {
        fail_io(0x1F0, ((uint32_t)cmos_read(50) << 24) | ((uint32_t)cmos_read(14) << 16) |
                       ((uint32_t)cmos_read(63) << 8)  | cmos_read(6));
    }

    puts_com4("[IO_TEST] Starting full-system BeBox I/O regression...\n");

    // Enable NCR 53C810 (PCI Dev 12: 0x80006004) I/O + MMIO + Bus Master
    stwbrx((volatile void *)0x80000CF8U, 0x80006004U);
    stwbrx((volatile void *)0x80000CFCU, 0x00000007U);
    // Reset 53C810 ISTAT=SRST -> 0x00, set SCID=7
    out8(0x1014, 0x40);
    out8(0x1014, 0x00);
    out8(0x1004, 0x47);

    // -----------------------------------------------------------------------
    // 1. SCSI HDD Mode Sense (Pages 0x03, 0x04, 0x3F, and DBD=1)
    // -----------------------------------------------------------------------
    puts_com4("  1. SCSI-2 Mode Pages (0x03, 0x04, 0x3F, DBD)... ");
    volatile uint8_t *mbuf = (volatile uint8_t *)0x00020000U;
    for (int i = 0; i < 128; i++) mbuf[i] = 0xCC; // Prime L1 D-cache!

    uint8_t cdb_ms3[6] = {0x1A, 0x00, 0x03, 0x00, 36, 0x00};
    if (scsi_exec(0, cdb_ms3, 6, (void *)mbuf, 36, 0) != 0x00) fail_io(0x201, 0);
    if (mbuf[0] != 35 || mbuf[3] != 8 || mbuf[12] != 0x03 || mbuf[13] != 0x16)
        fail_io(0x202, ((uint32_t)mbuf[0] << 24) | ((uint32_t)mbuf[3] << 16) | ((uint32_t)mbuf[12] << 8) | mbuf[13]);
    if (mbuf[12 + 11] != 64 || mbuf[12 + 12] != 0x02 || mbuf[12 + 13] != 0x00)
        fail_io(0x203, ((uint32_t)mbuf[23] << 16) | ((uint32_t)mbuf[24] << 8) | mbuf[25]);

    uint8_t cdb_ms4[6] = {0x1A, 0x00, 0x04, 0x00, 36, 0x00};
    if (scsi_exec(0, cdb_ms4, 6, (void *)mbuf, 36, 0) != 0x00) fail_io(0x204, 0);
    // 8 MB virtual disk = 16384 sectors -> 16384 / 1024 = 16 cylinders, 16 heads at +5, 5400 RPM (0x1518) at +20..21
    uint32_t cyls = ((uint32_t)mbuf[14] << 16) | ((uint32_t)mbuf[15] << 8) | mbuf[16];
    if (cyls != 16 || mbuf[17] != 16 || mbuf[32] != 0x15 || mbuf[33] != 0x18)
        fail_io(0x205, (cyls << 16) | ((uint32_t)mbuf[17] << 8) | mbuf[32]);

    // 2-pass MODE SENSE(6) Page 0x3F (4-byte header probe -> full 84-byte read)
    uint8_t cdb_ms3f_hdr[6] = {0x1A, 0x00, 0x3F, 0x00, 4, 0x00};
    if (scsi_exec(0, cdb_ms3f_hdr, 6, (void *)mbuf, 4, 0) != 0x00) fail_io(0x206, 0);
    if (mbuf[0] != 83) fail_io(0x207, mbuf[0]);
    uint8_t cdb_ms3f_all[6] = {0x1A, 0x00, 0x3F, 0x00, 84, 0x00};
    if (scsi_exec(0, cdb_ms3f_all, 6, (void *)mbuf, 84, 0) != 0x00) fail_io(0x208, 0);
    if (mbuf[12] != 0x01 || mbuf[24] != 0x03 || mbuf[48] != 0x04 || mbuf[72] != 0x08 || mbuf[48 + 5] != 16)
        fail_io(0x209, ((uint32_t)mbuf[12] << 24) | ((uint32_t)mbuf[24] << 16) | ((uint32_t)mbuf[48] << 8) | mbuf[72]);

    // DBD=1 MODE SENSE(6) Page 0x04 (no 8-byte block descriptor -> total 28 bytes, heads at byte 4+5=9)
    uint8_t cdb_ms4_dbd[6] = {0x1A, 0x08, 0x04, 0x00, 28, 0x00};
    if (scsi_exec(0, cdb_ms4_dbd, 6, (void *)mbuf, 28, 0) != 0x00) fail_io(0x20A, 0);
    if (mbuf[0] != 27 || mbuf[3] != 0 || mbuf[4] != 0x04 || mbuf[9] != 16)
        fail_io(0x20B, ((uint32_t)mbuf[0] << 24) | ((uint32_t)mbuf[3] << 16) | ((uint32_t)mbuf[4] << 8) | mbuf[9]);

    // Unsupported EVPD INQUIRY -> CHECK CONDITION (SK=0x05, ASC=0x24)
    uint8_t cdb_evpd[6] = {0x12, 0x01, 0x80, 0x00, 36, 0x00};
    if (scsi_exec(0, cdb_evpd, 6, (void *)mbuf, 36, 0) != 0x02) fail_io(0x20C, 0);
    uint8_t cdb_sense[6] = {0x03, 0x00, 0x00, 0x00, 18, 0x00};
    if (scsi_exec(0, cdb_sense, 6, (void *)mbuf, 18, 0) != 0x00) fail_io(0x20D, 0);
    if (mbuf[2] != 0x05 || mbuf[12] != 0x24) fail_io(0x20E, ((uint32_t)mbuf[2] << 8) | mbuf[12]);
    puts_com4("OK\n");

    // -----------------------------------------------------------------------
    // 2. Multi-Sector SCSI HDD WRITE(10) + Interleaved CD READ(10) + HDD READ(10)
    // -----------------------------------------------------------------------
    puts_com4("  2. Multi-sector HDD WRITE(10)/VERIFY(10)/READ(10) (2048B bit-exact)... ");
    volatile uint8_t *wbuf  = (volatile uint8_t *)0x00030000U;
    volatile uint8_t *rbuf  = (volatile uint8_t *)0x00031000U;
    volatile uint8_t *cdbuf = (volatile uint8_t *)0x00032000U;

    for (uint32_t i = 0; i < 2048; i++) {
        wbuf[i] = (uint8_t)(((i * 73U) + (i >> 8) * 19U + 0x5AU) & 0xFFU);
        rbuf[i] = 0xAA; // Cached stale value in L1 D$ that PCI DMA snoop MUST invalidate!
    }
    sync_mem();

    // FORMAT UNIT (0x04), RESERVE(6) (0x16), RELEASE(6) (0x17)
    uint8_t cdb_fmt[6] = {0x04, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint8_t cdb_res[6] = {0x16, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint8_t cdb_rel[6] = {0x17, 0x00, 0x00, 0x00, 0x00, 0x00};
    if (scsi_exec(0, cdb_fmt, 6, 0, 0, 0) != 0x00) fail_io(0x301, 0);
    if (scsi_exec(0, cdb_res, 6, 0, 0, 0) != 0x00) fail_io(0x302, 0);
    if (scsi_exec(0, cdb_rel, 6, 0, 0, 0) != 0x00) fail_io(0x303, 0);

    // WRITE(10) 4 sectors at LBA 100..103
    uint8_t cdb_wr10[10] = {0x2A, 0x00, 0x00, 0x00, 0x00, 100, 0x00, 0x00, 4, 0x00};
    if (scsi_exec(0, cdb_wr10, 10, (void *)wbuf, 2048, 1) != 0x00) fail_io(0x304, 0);

    // VERIFY(10) BytChk=0 and BytChk=1
    uint8_t cdb_vf0[10] = {0x2F, 0x00, 0x00, 0x00, 0x00, 100, 0x00, 0x00, 4, 0x00};
    uint8_t cdb_vf1[10] = {0x2F, 0x02, 0x00, 0x00, 0x00, 100, 0x00, 0x00, 4, 0x00};
    if (scsi_exec(0, cdb_vf0, 10, 0, 0, 0) != 0x00) fail_io(0x305, 0);
    if (scsi_exec(0, cdb_vf1, 10, (void *)wbuf, 2048, 1) != 0x00) fail_io(0x306, 0);

    // Interleave a 2048-byte READ(10) from CD-ROM ID 3 (overwrites internal scsi_buf M10K!)
    uint8_t cdb_cd_rd[10] = {0x28, 0x00, 0x00, 0x00, 0x00, 0, 0x00, 0x00, 1, 0x00};
    if (scsi_exec(3, cdb_cd_rd, 10, (void *)cdbuf, 2048, 0) != 0x00) fail_io(0x307, 0);

    // READ(10) 4 sectors back from HDD LBA 100..103 into rbuf
    uint8_t cdb_rd10[10] = {0x28, 0x00, 0x00, 0x00, 0x00, 100, 0x00, 0x00, 4, 0x00};
    if (scsi_exec(0, cdb_rd10, 10, (void *)rbuf, 2048, 0) != 0x00) fail_io(0x308, 0);

    for (uint32_t i = 0; i < 2048; i++) {
        if (rbuf[i] != wbuf[i]) {
            fail_io(0x309, (i << 16) | ((uint32_t)wbuf[i] << 8) | rbuf[i]);
        }
    }

    // Out-of-range LBA check (8 MB = 16384 sectors -> LBA 16384 must return SK=0x05, ASC=0x21)
    uint8_t cdb_oob[10] = {0x28, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 1, 0x00};
    if (scsi_exec(0, cdb_oob, 10, (void *)rbuf, 512, 0) != 0x02) fail_io(0x30A, 0);
    if (scsi_exec(0, cdb_sense, 6, (void *)mbuf, 18, 0) != 0x00) fail_io(0x30B, 0);
    if (mbuf[2] != 0x05 || mbuf[12] != 0x21) fail_io(0x30C, ((uint32_t)mbuf[2] << 8) | mbuf[12]);
    puts_com4("OK\n");

    // -----------------------------------------------------------------------
    // 3. SCSI CD-ROM ID 3 Software Eject (START STOP UNIT 0x1B)
    // -----------------------------------------------------------------------
    puts_com4("  3. SCSI CD-ROM START STOP UNIT software eject & reload... ");
    uint8_t cdb_tur[6]   = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint8_t cdb_inq[6]   = {0x12, 0x00, 0x00, 0x00, 36,   0x00};
    uint8_t cdb_eject[6] = {0x1B, 0x00, 0x00, 0x00, 0x02, 0x00}; // LoEj=1, Start=0
    uint8_t cdb_spin[6]  = {0x1B, 0x00, 0x00, 0x00, 0x01, 0x00}; // LoEj=0, Start=1 (must NOT reload!)
    uint8_t cdb_load[6]  = {0x1B, 0x00, 0x00, 0x00, 0x03, 0x00}; // LoEj=1, Start=1

    if (scsi_exec(3, cdb_tur, 6, 0, 0, 0) != 0x00) fail_io(0x401, 0);
    if (scsi_exec(3, cdb_eject, 6, 0, 0, 0) != 0x00) fail_io(0x402, 0);
    // Drive remains visible on INQUIRY after eject
    if (scsi_exec(3, cdb_inq, 6, (void *)mbuf, 36, 0) != 0x00 || mbuf[0] != 0x05) fail_io(0x403, mbuf[0]);
    // TUR and spin-up (LoEj=0, Start=1) must report NOT READY / MEDIUM NOT PRESENT (SK=0x02, ASC=0x3A)
    if (scsi_exec(3, cdb_tur, 6, 0, 0, 0) != 0x02) fail_io(0x404, 0);
    if (scsi_exec(3, cdb_sense, 6, (void *)mbuf, 18, 0) != 0x00) fail_io(0x405, 0);
    if (mbuf[2] != 0x02 || mbuf[12] != 0x3A) fail_io(0x406, ((uint32_t)mbuf[2] << 8) | mbuf[12]);
    if (scsi_exec(3, cdb_spin, 6, 0, 0, 0) != 0x02) fail_io(0x407, 0);
    // Explicit LoEj=1, Start=1 reloads disc
    if (scsi_exec(3, cdb_load, 6, 0, 0, 0) != 0x00) fail_io(0x408, 0);
    if (scsi_exec(3, cdb_tur, 6, 0, 0, 0) != 0x00) fail_io(0x409, 0);
    puts_com4("OK\n");

    // -----------------------------------------------------------------------
    // 4. Empty FDC/IDE Fast-Fail, GeekPort Rev 5 ID, & CS4231A DMA Ch 6 Audio
    // -----------------------------------------------------------------------
    puts_com4("  4. FDC/IDE fast-fail, GeekPort Rev ID, & CS4231A DMA Ch 6 audio... ");
    if (in8(0x01F7) != 0x00 || in8(0x0177) != 0x00 || in8(0x0376) != 0x00)
        fail_io(0x501, ((uint32_t)in8(0x01F7) << 16) | ((uint32_t)in8(0x0177) << 8) | in8(0x0376));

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
    out8(0x00D4, 0x06); // Mask Ch 6
    out8(0x00D6, 0x0A); // Mode 0x08 | (6 & 3) = Demand, Read (Mem->Dev), Ch 6
    out8(0x04D6, 0x32); // e_mode 0x30 | (6 & 3) = 8-bit I/O count by bytes!
    out8(0x00D8, 0x00); // Clear byte flip-flop
    out8(0x00C8, 0x00); // Base addr low = 0x00
    out8(0x00C8, 0x00); // Base addr high = 0x00
    out8(0x0089, 0x04); // Low page Ch 6 = 0x04
    out8(0x0489, 0x80); // High page Ch 6 = 0x80 (PCI RAM 0x80040000)
    out8(0x00CA, 31);   // Byte count - 1 low = 31 (32 bytes = 8 stereo frames)
    out8(0x00CA, 0);    // Byte count - 1 high = 0

    wss_write(12, 0x40); // Mode 2 enable
    wss_write(8,  0xDC); // 16-bit Big-Endian Stereo, 48 kHz
    wss_write(6,  0x00); // Unmute Left DAC (0 dB)
    wss_write(7,  0x00); // Unmute Right DAC (0 dB)
    wss_write(24, 0x00); // Clear PI/CI
    wss_write(15, 0x03); // 4 DMA sample transfers (16 bytes) per PI
    wss_write(14, 0x00);
    wss_write(10, 0x02); // IEN=1
    out8(0x0830, 0x29);  // TRD=1 | I9 (pause PDRQ on PI at half-buffer)
    out8(0x0831, 0x01);  // PEN=1
    out8(0x00D4, 0x02);  // Unmask Ch 6!

    // Wait for half-buffer PI #1 after 4 DMA sample transfers (16 of 32 bytes; Ch 6 TC not yet set)
    volatile uint32_t *int_src = (volatile uint32_t *)0x7FFFF2F0U;
    int saw_sound_irq = 0;
    for (uint32_t spin = 0; spin < 200000U; spin++) {
        if (*int_src & 0x00020000U) {
            saw_sound_irq = 1;
            break;
        }
    }
    if (!saw_sound_irq) fail_io(0x506, *int_src);
    uint8_t i24 = wss_read(0x20 | 24);
    if ((i24 & 0x10U) == 0) fail_io(0x507, i24);
    if ((in8(0x00D0) & 0x04U) != 0) fail_io(0x50B, 0); // TRD=1 paused Ch 6 at 16/32 bytes before TC
    wss_write(0x20 | 24, i24 & (uint8_t)~0x10U);       // Clear PI #1 -> resumes Ch 6 for bytes 16..31
    if (*int_src & 0x00020000U) fail_io(0x508, *int_src);

    // Wait for full-buffer PI #2 after remaining 4 DMA sample transfers (32/32 bytes -> Ch 6 TC!)
    saw_sound_irq = 0;
    for (uint32_t spin = 0; spin < 200000U; spin++) {
        if (*int_src & 0x00020000U) {
            saw_sound_irq = 1;
            break;
        }
    }
    if (!saw_sound_irq) fail_io(0x50C, *int_src);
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
    puts_com4("  5. Full-duplex CS4231A DMA 6/7 Post-Mix capture + SCSI stress... ");
    volatile int16_t *play_fd = (volatile int16_t *)0x00041000U;
    volatile int16_t *cap_fd  = (volatile int16_t *)0x00042000U;
    for (int f = 0; f < 32; f++) {
        play_fd[f * 2 + 0] = (int16_t)(16000);
        play_fd[f * 2 + 1] = (int16_t)(-12000);
        cap_fd[f * 2 + 0]  = 0x1111; // Prime L1 D$ so DMA snoop invalidation is verified!
        cap_fd[f * 2 + 1]  = 0x2222;
    }
    sync_mem();

    // DMA Ch 6 = Playback (128 bytes = 32 stereo BE16 frames, auto-init from 0x80041000)
    out8(0x00D4, 0x06);
    out8(0x00D6, 0x1A); // Mode 0x18 (Auto-Init Read Mem->Dev) | (6 & 3)
    out8(0x04D6, 0x32);
    out8(0x00D8, 0x00);
    out8(0x00C8, 0x00); out8(0x00C8, 0x10);
    out8(0x0089, 0x04); out8(0x0489, 0x80);
    out8(0x00CA, 127);  out8(0x00CA, 0);

    // DMA Ch 7 = Capture (64 bytes = 16 stereo BE16 frames, auto-init into 0x80042000)
    out8(0x00D4, 0x07);
    out8(0x00D6, 0x17); // Mode 0x14 (Auto-Init Write Dev->Mem) | (7 & 3)
    out8(0x04D6, 0x33); // e_mode 0x30 (8b count-by-bytes) | (7 & 3)
    out8(0x00D8, 0x00);
    out8(0x00CC, 0x00); out8(0x00CC, 0x20);
    out8(0x008A, 0x04); out8(0x048A, 0x80);
    out8(0x00CE, 63);   out8(0x00CE, 0);

    wss_write(0x40 | 12, 0x40);
    wss_write(0x40 | 8,  0xDC); // 16b BE Stereo 48 kHz
    wss_write(0x40 | 28, 0xD0); // Capture 16b BE Stereo
    wss_write(16, 0x80);        // OLB=1 (0 dB)
    wss_write(0,  0xC0);        // Capture L = Post-Mix Output (src=3, 0 dB)
    wss_write(1,  0xC0);        // Capture R = Post-Mix Output (src=3, 0 dB)
    wss_write(24, 0x00);
    wss_write(15, 11); wss_write(14, 0);
    wss_write(31, 15); wss_write(30, 0);
    out8(0x0830, 0x09);         // Clear MCE
    out8(0x0831, 0x03);         // PEN=1, CEN=1!
    out8(0x00D4, 0x02);         // Unmask Ch 6
    out8(0x00D4, 0x03);         // Unmask Ch 7

    // Run a concurrent 2048B SCSI HDD READ(10) while full-duplex audio streams!
    if (scsi_exec(0, cdb_rd10, 10, (void *)rbuf, 2048, 0) != 0x00) fail_io(0x601, 0);

    int saw_ci = 0;
    for (uint32_t spin = 0; spin < 400000U; spin++) {
        if (wss_read(24) & 0x20U) { saw_ci = 1; break; }
    }
    if (!saw_ci) fail_io(0x602, wss_read(24));
    uint8_t fd_i24 = wss_read(24);
    if (fd_i24 & 0x0FU) fail_io(0x603, fd_i24); // Zero PU/PO/CO/CU errors under SCSI DMA load!
    wss_write(9, 0x00);
    wss_write(24, 0x00);
    if ((in8(0x00D0) & 0x08U) == 0) fail_io(0x604, 0); // Ch 7 TC must be latched
    if (cap_fd[6 * 2 + 0] < 12000 || cap_fd[6 * 2 + 1] > -9000)
        fail_io(0x605, ((uint32_t)(uint16_t)cap_fd[12] << 16) | (uint16_t)cap_fd[13]);
    puts_com4("OK\n");

    // -----------------------------------------------------------------------
    // 6. SCSI-2 / MMC Multi-Track CD-DA Playback -> CS4231A AUX1 & 2352B DAE
    // -----------------------------------------------------------------------
    puts_com4("  6. SCSI Multi-Track TOC, Redbook CD-DA -> CS4231A AUX1, & 2352B DAE... ");
    uint8_t cdb_toc_lba[10] = {0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 28, 0x00};
    if (scsi_exec(3, cdb_toc_lba, 10, (void *)mbuf, 28, 0) != 0x00) fail_io(0x701, 0);
    // 2 tracks + leadout = 2 + 3*8 = 26 data length, first=1, last=2, trk2 ctrl=0x10 LBA=2048 (0x00000800)
    if (mbuf[1] != 26 || mbuf[2] != 1 || mbuf[3] != 2 || mbuf[13] != 0x10 || mbuf[14] != 2 || mbuf[18] != 0x08)
        fail_io(0x702, ((uint32_t)mbuf[1] << 24) | ((uint32_t)mbuf[3] << 16) | ((uint32_t)mbuf[13] << 8) | mbuf[18]);

    // MSF TOC check: Track 2 LBA 2048 + 150 = 2198 frames = 00:29:23 (M=0, S=29, F=23)
    uint8_t cdb_toc_msf[10] = {0x43, 0x02, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 20, 0x00};
    if (scsi_exec(3, cdb_toc_msf, 10, (void *)mbuf, 20, 0) != 0x00) fail_io(0x703, 0);
    if (mbuf[9] != 0 || mbuf[10] != 29 || mbuf[11] != 23)
        fail_io(0x704, ((uint32_t)mbuf[9] << 16) | ((uint32_t)mbuf[10] << 8) | mbuf[11]);

    // MODE SELECT(6) Page 0x0E: set Port 0/1 volume to 0xC0 (75%) and read back via MODE SENSE(6)
    volatile uint8_t *msel = (volatile uint8_t *)0x00020200U;
    for (int i = 0; i < 20; i++) msel[i] = 0;
    msel[4] = 0x0E; msel[5] = 0x0E; msel[6] = 0x04;
    msel[12] = 0x01; msel[13] = 0xC0; msel[14] = 0x02; msel[15] = 0xC0;
    sync_mem();
    uint8_t cdb_msel0e[6] = {0x15, 0x10, 0x00, 0x00, 20, 0x00};
    if (scsi_exec(3, cdb_msel0e, 6, (void *)msel, 20, 1) != 0x00) fail_io(0x705, 0);
    uint8_t cdb_msns0e[6] = {0x1A, 0x08, 0x0E, 0x00, 20, 0x00};
    if (scsi_exec(3, cdb_msns0e, 6, (void *)mbuf, 20, 0) != 0x00) fail_io(0x706, 0);
    if (mbuf[4 + 9] != 0xC0 || mbuf[4 + 11] != 0xC0) fail_io(0x707, mbuf[13]);

    // PLAY AUDIO TRACK/INDEX (0x48): Play Track 2 -> feeds CS4231A AUX1!
    uint8_t cdb_play_t2[10] = {0x48, 0x00, 0x00, 0x00, 2, 1, 0x00, 2, 1, 0x00};
    if (scsi_exec(3, cdb_play_t2, 10, 0, 0, 0) != 0x00) fail_io(0x708, 0);

    // READ SUB-CHANNEL (0x42, SUBQ=1, Fmt=0x01): must report 0x11 (Playing) on Track 2!
    uint8_t cdb_subq[10] = {0x42, 0x02, 0x40, 0x01, 0x00, 0x00, 0x00, 0x00, 16, 0x00};
    if (scsi_exec(3, cdb_subq, 10, (void *)mbuf, 16, 0) != 0x00) fail_io(0x709, 0);
    if (mbuf[1] != 0x11 || mbuf[6] != 2) fail_io(0x70A, ((uint32_t)mbuf[1] << 8) | mbuf[6]);

    // PAUSE (0x4B, Resume=0) -> 0x12, then RESUME (0x4B, Resume=1) -> 0x11
    uint8_t cdb_pause[10]  = {0x4B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint8_t cdb_resume[10] = {0x4B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00};
    if (scsi_exec(3, cdb_pause, 10, 0, 0, 0) != 0x00) fail_io(0x70B, 0);
    if (scsi_exec(3, cdb_subq, 10, (void *)mbuf, 16, 0) != 0x00 || mbuf[1] != 0x12) fail_io(0x70C, mbuf[1]);
    if (scsi_exec(3, cdb_resume, 10, 0, 0, 0) != 0x00) fail_io(0x70D, 0);

    // Unmute CS4231A AUX1 (I2=0x08, I3=0x08 = 0 dB) with PEN=0 and capture AUX1 (I0/I1=0x40) via DMA Ch 7!
    for (int f = 0; f < 16; f++) { cap_fd[f * 2 + 0] = 0; cap_fd[f * 2 + 1] = 0; }
    sync_mem();
    wss_write(2, 0x08);
    wss_write(3, 0x08);
    wss_write(0, 0x40); // Capture L = AUX1 (CD-DA)
    wss_write(1, 0x40); // Capture R = AUX1 (CD-DA)
    wss_write(24, 0x00);
    wss_write(31, 11); wss_write(30, 0);
    out8(0x00D4, 0x07);
    out8(0x00D8, 0x00);
    out8(0x00CC, 0x00); out8(0x00CC, 0x20);
    out8(0x00CE, 47);   out8(0x00CE, 0);
    wss_write(9, 0x02); // CEN=1, PEN=0!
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
    if (cap_fd[10 * 2 + 0] < 7000 || cap_fd[10 * 2 + 1] > -6000)
        fail_io(0x70F, ((uint32_t)(uint16_t)cap_fd[20] << 16) | (uint16_t)cap_fd[21]);

    // READ CD (0xBE): 2352-byte Digital Audio Extraction of Track 2 LBA 2048
    volatile uint8_t *dae = (volatile uint8_t *)0x00043000U;
    for (int i = 0; i < 2352; i++) dae[i] = 0;
    sync_mem();
    uint8_t cdb_dae[12] = {0xBE, 0x04, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x01, 0x10, 0x00, 0x00};
    if (scsi_exec(3, cdb_dae, 12, (void *)dae, 2352, 0) != 0x00) fail_io(0x710, 0);
    int16_t dae_l0 = (int16_t)((uint16_t)dae[0] | ((uint16_t)dae[1] << 8));
    int16_t dae_r0 = (int16_t)((uint16_t)dae[2] | ((uint16_t)dae[3] << 8));
    int16_t dae_last_r = (int16_t)((uint16_t)dae[2350] | ((uint16_t)dae[2351] << 8));
    if (dae_l0 != 12000 || dae_r0 != -10000 || dae_last_r >= -9000)
        fail_io(0x711, ((uint32_t)(uint16_t)dae_l0 << 16) | (uint16_t)dae_last_r);

    // Toshiba XM-3701TA READ(12) (0xA8) BCD MSF DAE of LBA 2048 (00:29:23 BCD, len 00:00:01)
    for (int i = 0; i < 2352; i++) dae[i] = 0;
    sync_mem();
    uint8_t cdb_a8[12] = {0xA8, 0x00, 0x00, 0x29, 0x23, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x40};
    if (scsi_exec(3, cdb_a8, 12, (void *)dae, 2352, 0) != 0x00) fail_io(0x716, 0);
    dae_l0 = (int16_t)((uint16_t)dae[0] | ((uint16_t)dae[1] << 8));
    dae_r0 = (int16_t)((uint16_t)dae[2] | ((uint16_t)dae[3] << 8));
    dae_last_r = (int16_t)((uint16_t)dae[2350] | ((uint16_t)dae[2351] << 8));
    if (dae_l0 != 12000 || dae_r0 != -10000 || dae_last_r >= -9000)
        fail_io(0x717, ((uint32_t)(uint16_t)dae_l0 << 16) | (uint16_t)dae_last_r);

    // SCRIPTS INTFLY + MOVE CTEST2->SFBR SIGP clear under concurrent host ISTAT writes
    {
        volatile uint32_t *sp = (volatile uint32_t *)0x00010000U;
        for (uint32_t round = 0; round < 64U; round++) {
            uint32_t si = 0;
            // WAIT RESELECT (jumps to +16 when SIGP=1) -> MOVE CTEST2 | 0x00 TO SFBR -> INTFLY -> INT 0x55AA
            stwbrx(&sp[si++], 0x50000000U);
            stwbrx(&sp[si++], 0x80010010U);
            stwbrx(&sp[si++], 0x98080000U);
            stwbrx(&sp[si++], 0x0000DEADU);
            // 0x80010010: MOVE CTEST2 | 0x00 TO SFBR (must clear ISTAT.SIGP)
            stwbrx(&sp[si++], 0x721A0000U);
            stwbrx(&sp[si++], 0x00000000U);
            // INTFLY (0x98180000) followed by JUMP-not-taken padding then INT 0x55AA
            stwbrx(&sp[si++], 0x98180000U);
            stwbrx(&sp[si++], 0x00000000U);
            for (uint32_t k = 0; k < (round & 7U); k++) {
                stwbrx(&sp[si++], 0x80000000U); // NOP JUMP (wanted=0)
                stwbrx(&sp[si++], 0x00000000U);
            }
            stwbrx(&sp[si++], 0x98080000U);
            stwbrx(&sp[si++], 0x000055AAU);
            sync_mem();

            (void)in8(0x100C);
            (void)in8(0x1042);
            (void)in8(0x1043);
            (void)in8(0x101A);
            out8(0x1014, 0x04U); // Clear INTF

            stwbrx((volatile void *)0x8000102CU, 0x80010000U);
            uint32_t saw_intf = 0, saw_sir = 0;
            for (uint32_t spin = 0; spin < 10000U; spin++) {
                out8(0x1014, 0x20U); // Continually poke SIGP concurrently with INTFLY!
                uint8_t ist = in8(0x1014);
                if (ist & 0x04U) {
                    saw_intf = 1;
                    out8(0x1014, 0x04U);
                }
                if (ist & 0x01U) {
                    uint8_t dst = in8(0x100C);
                    if ((dst & 0x04U) && lwbrx((volatile void *)0x80001030U) == 0x000055AAU)
                        saw_sir = 1;
                    else
                        fail_io(0x713, dst);
                    break;
                }
            }
            if (!saw_intf || !saw_sir)
                fail_io(0x714, (round << 16) | (saw_intf << 8) | saw_sir);
            (void)in8(0x101A); // Clear trailing SIGP
            if (in8(0x1014) & 0x20U)
                fail_io(0x715, in8(0x1014));
        }
    }
    puts_com4("OK\n");

    // -----------------------------------------------------------------------
    // 7. Cirrus CL-GD5434 32-bpp TrueColor Pitch (16B CR13) & 32x32 HW Cursor
    // -----------------------------------------------------------------------
    puts_com4("  7. Cirrus CL-GD5434 32-bpp pitch & I-beam HW cursor scanout... ");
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
    volatile uint8_t *cur_vram = (volatile uint8_t *)0xC01FFF00U;
    for (int i = 0; i < 256; i++) cur_vram[i] = 0x00;
    cur_vram[0 * 4 + 0]     = 0xEE; // Row 0 top serif Plane 0
    cur_vram[128 + 0 * 4]   = 0xEE; // Row 0 top serif Plane 1 -> black FG (1,1)
    for (int r = 1; r < 15; r++) {
        cur_vram[r * 4 + 0]       = 0x10; // Vertical stem at dx=3
        cur_vram[128 + r * 4 + 0] = 0x10;
    }
    cur_vram[15 * 4 + 0]       = 0xEE; // Row 15 bottom serif
    cur_vram[128 + 15 * 4 + 0] = 0xEE;
    sync_mem();

    // Cursor extra palette: 0x00 = white BG, 0x0F = black FG
    out8(0x03C4, 0x12); out8(0x03C5, 0x02);
    out8(0x03C8, 0x0F); out8(0x03C9, 0x00); out8(0x03C9, 0x00); out8(0x03C9, 0x00);
    out8(0x03C8, 0x00); out8(0x03C9, 0x3F); out8(0x03C9, 0x3F); out8(0x03C9, 0x3F);
    out8(0x03C4, 0x10); out8(0x03C5, 4);    // X = 4 * 8 = 32
    out8(0x03C4, 0x11); out8(0x03C5, 4);    // Y = 4 * 8 = 32
    out8(0x03C4, 0x13); out8(0x03C5, 0x3F); // Bank 63 -> 0x1FFF00
    out8(0x03C4, 0x12); out8(0x03C5, 0x01); // Enable 32x32 HW cursor

    // Wait through three VBlank intervals so scanout captures the complete 32-bpp + cursor frame
    for (int f = 0; f < 3; f++) {
        while ((in8(0x03DA) & 0x08U) != 0) {}
        while ((in8(0x03DA) & 0x08U) == 0) {}
    }
    puts_com4("OK\n");

    // -----------------------------------------------------------------------
    // 8. Pre-Warm-Reset sound.c Multi-Buffer CS4231A Playback
    // -----------------------------------------------------------------------
    puts_com4("  8. Pre-warm-reset sound.c CS4231A (PEN before DMA + TRD + PI)... ");
    run_sound_c_playback(0x62, 0x63, 0x800);
    puts_com4("OK\n");

    // -----------------------------------------------------------------------
    // 9. Write BeBox CMOS [14..63] Checksum Block & Trigger 8042 0xFE Warm Reset
    // -----------------------------------------------------------------------
    puts_com4("  9. CMOS [14..63] boot-settings checksum + 8042 0xFE mid-SVGA reboot...\n");
    {
        uint32_t sum = 0;
        for (uint8_t i = 14; i <= 62; i++) {
            uint8_t v = cmos_expected_byte(i);
            cmos_write(i, v);
            sum += v;
        }
        cmos_write(63, (uint8_t)(sum & 0xFFU));
        cmos_write(64, 0x01U); // Stage 1 -> Boot #2 after 8042 0xFE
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
