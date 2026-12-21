// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  test_bebox_net.c -- Bare-Metal Full-System DEC 21040 Tulip + DDR3 Bridge
//                      + Bidirectional 16550A Serial/PPP Compliance ROM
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
    "    bl      c_net_main\n"
    "1:  b       1b\n"
);

static inline void eieio(void) { __asm__ volatile("eieio" ::: "memory"); }
static inline void sync_mem(void) { __asm__ volatile("sync" ::: "memory"); }

static inline uint32_t bswap32(uint32_t v) {
    return ((v & 0x000000FFU) << 24) |
           ((v & 0x0000FF00U) <<  8) |
           ((v & 0x00FF0000U) >>  8) |
           ((v & 0xFF000000U) >> 24);
}

static inline void out8(uint16_t port, uint8_t val) {
    *(volatile uint8_t *)(0x80000000U + port) = val;
    eieio();
}

static inline uint8_t in8(uint16_t port) {
    uint8_t v = *(volatile uint8_t *)(0x80000000U + port);
    eieio();
    return v;
}

static void putc_com4(char c) {
    while ((in8(0x038D) & 0x20U) == 0) {}
    out8(0x0388, (uint8_t)c);
}

static void puts_com4(const char *s) {
    while (*s) putc_com4(*s++);
}

static void puthex(uint32_t v) {
    static const char hx[] = "0123456789ABCDEF";
    for (int i = 28; i >= 0; i -= 4) putc_com4(hx[(v >> i) & 0xF]);
}

static void fail_net(uint32_t code, uint32_t got) {
    puts_com4("\n[NET_TEST] FAIL code=0x");
    puthex(code);
    puts_com4(" got=0x");
    puthex(got);
    puts_com4("\n");
    out8(0x0C00, 0xEE);
    for (;;) {}
}

// Direct Type-0 PCI config access on MPC105 (0x80800000 + (1 << dev) + reg)
static uint32_t pci_cfg_r32(uint32_t dev, uint32_t reg) {
    volatile uint32_t *p = (volatile uint32_t *)(0x80800000U + (1U << dev) + (reg & 0xFCU));
    uint32_t v;
    __asm__ volatile("lwbrx %0, 0, %1; sync" : "=r"(v) : "r"(p) : "memory");
    return v;
}

static void pci_cfg_w32(uint32_t dev, uint32_t reg, uint32_t val) {
    volatile uint32_t *p = (volatile uint32_t *)(0x80800000U + (1U << dev) + (reg & 0xFCU));
    __asm__ volatile("stwbrx %0, 0, %1; sync" :: "r"(val), "r"(p) : "memory");
}

// BeOS-style MMIO CSR access (big-endian load/store + software bswap32)
#define TULIP_IO_BASE   0x00001400U
#define TULIP_MEM_BASE  0x01000000U
#define TULIP_CPU_MMIO  (0xC0000000U + TULIP_MEM_BASE)
#define TULIP_CPU_IO    (0x80000000U + TULIP_IO_BASE)

static inline uint32_t csr_read(uint32_t csr_num) {
    uint32_t raw = *(volatile uint32_t *)(TULIP_CPU_MMIO + csr_num * 8U);
    eieio();
    return bswap32(raw);
}

static inline void csr_write(uint32_t csr_num, uint32_t val) {
    *(volatile uint32_t *)(TULIP_CPU_MMIO + csr_num * 8U) = bswap32(val);
    eieio();
}

static inline uint32_t csr_io_read(uint32_t csr_num) {
    uint32_t raw = *(volatile uint32_t *)(TULIP_CPU_IO + csr_num * 8U);
    eieio();
    return bswap32(raw);
}

static uint32_t crc32_le(const uint8_t *buf, uint32_t len) {
    uint32_t c = 0xFFFFFFFFU;
    for (uint32_t i = 0; i < len; i++) {
        c ^= buf[i];
        for (int b = 0; b < 8; b++) {
            c = (c & 1U) ? ((c >> 1) ^ 0xEDB88320U) : (c >> 1);
        }
    }
    return c;
}

struct tulip_desc {
    uint32_t des0;
    uint32_t des1;
    uint32_t des2;
    uint32_t des3;
};

// Coherent DRAM structures at physical 0x00040000+ (PCI 0x80040000+)
#define PA_TO_PCI(pa)   (0x80000000U + (uint32_t)(pa))
#define RX_RING_PA      0x00040000U
#define TX_RING_PA      0x00041000U
#define SETUP_BUF_PA    0x00042000U
#define TX_BUF_A_PA     0x00043000U
#define TX_BUF_B_PA     0x00044000U
#define RX_BUFS_PA      0x00050000U

void c_net_main(void) {
    puts_com4("[NET_TEST] Starting DEC 21040 Tulip + DDR3 Bridge + 16550A PPP compliance...\n");

    // -------------------------------------------------------------------
    // 1. PCI Slot 2 (00:0e.0) Enumeration & BAR Sizing (5-BAR heap check)
    // -------------------------------------------------------------------
    puts_com4("  1. PCI 00:0e.0 (1011:0002) config & BAR0/BAR1 decode... ");
    uint32_t id = pci_cfg_r32(14, 0x00);
    if (id != 0x00021011U) fail_net(0x101, id);
    uint32_t cls = pci_cfg_r32(14, 0x08);
    if ((cls >> 8) != 0x020000U) fail_net(0x102, cls);

    pci_cfg_w32(14, 0x10, 0xFFFFFFFFU);
    pci_cfg_w32(14, 0x14, 0xFFFFFFFFU);
    pci_cfg_w32(14, 0x18, 0xFFFFFFFFU);
    pci_cfg_w32(14, 0x30, 0xFFFFFFFFU);
    uint32_t sz0 = pci_cfg_r32(14, 0x10);
    uint32_t sz1 = pci_cfg_r32(14, 0x14);
    uint32_t sz2 = pci_cfg_r32(14, 0x18);
    uint32_t szr = pci_cfg_r32(14, 0x30);
    if (sz0 != 0xFFFFFF81U) fail_net(0x103, sz0);
    if (sz1 != 0xFFFFFF80U) fail_net(0x104, sz1);
    if (sz2 != 0U || szr != 0U) fail_net(0x105, sz2 | szr);

    pci_cfg_w32(14, 0x10, TULIP_IO_BASE);
    pci_cfg_w32(14, 0x14, TULIP_MEM_BASE);
    pci_cfg_w32(14, 0x3C, 0x0000001CU);
    pci_cfg_w32(14, 0x04, 0x00000007U); // IO | MEMORY | MASTER

    csr_write(0, 0x00000001U); // SWR
    csr_write(0, 0x00000000U);
    csr_write(13, 0x00001234U);
    if (csr_read(13) != 0x1234U) fail_net(0x106, csr_read(13));
    if (csr_io_read(13) != 0x1234U) fail_net(0x107, csr_io_read(13));
    puts_com4("OK\n");

    // -------------------------------------------------------------------
    // 2. Host-Seeded CSR9 32-Byte ID ROM & DEC Checksum Verification
    // -------------------------------------------------------------------
    puts_com4("  2. CSR9 32-byte ID ROM, host PMAC seed & DEC checksum... ");
    // Signal testbench via blinkenlights 0x11 that we are ready to read CSR9
    out8(0x0C00, 0x11);
    uint8_t rom[32];
    int waited = 0;
    for (;;) {
        csr_write(9, 1);
        for (int i = 0; i < 32; i++) {
            uint32_t v = csr_read(9);
            if (v & 0x80000000U) fail_net(0x201, v);
            rom[i] = (uint8_t)(v & 0xFFU);
        }
        if (rom[3] == 0x11 && rom[4] == 0x22 && rom[5] == 0x33) break;
        if (++waited > 2000) fail_net(0x202, ((uint32_t)rom[3] << 16) | ((uint32_t)rom[4] << 8) | rom[5]);
    }
    const uint8_t sig[8] = {0xFF, 0x00, 0x55, 0xAA, 0xFF, 0x00, 0x55, 0xAA};
    for (int i = 0; i < 8; i++) {
        if (rom[24 + i] != sig[i]) fail_net(0x203, rom[24 + i]);
        if (rom[i] != rom[15 - i]) fail_net(0x204, i);
    }
    uint32_t w0 = ((uint32_t)rom[1] << 8) | rom[0];
    uint32_t w1 = ((uint32_t)rom[3] << 8) | rom[2];
    uint32_t w2 = ((uint32_t)rom[5] << 8) | rom[4];
    uint32_t w3 = ((uint32_t)rom[7] << 8) | rom[6];
    uint32_t sum = w0 << 1;
    if (sum > 0xFFFFU) sum -= 0xFFFFU;
    sum = (sum + w1) << 1;
    if (sum > 0xFFFFU) sum -= 0xFFFFU;
    sum += w2;
    if (sum > 0xFFFFU) sum -= 0xFFFFU;
    if ((sum & 0xFFFFU) != w3) fail_net(0x205, (sum << 16) | w3);
    puts_com4("OK\n");

    // -------------------------------------------------------------------
    // 3. 192-Byte Perfect Setup Frame + BeOS 17B media_try + PCI Slot 2 IRQ
    // -------------------------------------------------------------------
    puts_com4("  3. 192B Perfect Setup Frame, Slot 2 IRQ & 17B media_try (TS=6)... ");
    volatile struct tulip_desc *rx_ring = (volatile struct tulip_desc *)RX_RING_PA;
    volatile struct tulip_desc *tx_ring = (volatile struct tulip_desc *)TX_RING_PA;
    for (int i = 0; i < 16; i++) {
        uint32_t rbuf = RX_BUFS_PA + (uint32_t)i * 2048U;
        rx_ring[i].des0 = bswap32(0x80000000U);
        rx_ring[i].des1 = bswap32(((i == 15) ? 0x02000000U : 0U) | 1536U);
        rx_ring[i].des2 = bswap32(PA_TO_PCI(rbuf));
        rx_ring[i].des3 = 0;

        tx_ring[i].des0 = 0;
        tx_ring[i].des1 = bswap32((i == 15) ? 0x02000000U : 0U);
        tx_ring[i].des2 = 0;
        tx_ring[i].des3 = 0;
    }

    static const uint8_t my_mac[6]    = {0x08, 0x00, 0x2B, 0xAA, 0xBB, 0xCC};
    static const uint8_t mcast_mac[6] = {0x01, 0x00, 0x5E, 0x00, 0x00, 0xFB};
    volatile uint8_t *setup = (volatile uint8_t *)SETUP_BUF_PA;
    for (int i = 0; i < 192; i++) setup[i] = 0;
    for (int e = 0; e < 16; e++) {
        const uint8_t *m = (e == 0) ? (const uint8_t *)"\xFF\xFF\xFF\xFF\xFF\xFF"
                         : (e == 1) ? mcast_mac : my_mac;
        setup[e * 12 + 0] = m[0]; setup[e * 12 + 1] = m[1];
        setup[e * 12 + 4] = m[2]; setup[e * 12 + 5] = m[3];
        setup[e * 12 + 8] = m[4]; setup[e * 12 + 9] = m[5];
    }

    csr_write(3, PA_TO_PCI(RX_RING_PA));
    csr_write(4, PA_TO_PCI(TX_RING_PA));
    csr_write(7, 0x00000001U); // TI enabled (exact BeOS setup_frame mask)
    csr_write(6, 0x00002002U); // ST | SR

    tx_ring[0].des2 = bswap32(PA_TO_PCI(SETUP_BUF_PA));
    tx_ring[0].des1 = bswap32(0x080000C0U); // SET=1, IC=0, FT=00, BS1=192
    sync_mem();
    tx_ring[0].des0 = bswap32(0x80000000U); // OWN=1
    sync_mem();
    csr_write(1, 0);

    for (int t = 0; t < 50000; t++) {
        if ((bswap32(tx_ring[0].des0) & 0x80000000U) == 0) break;
    }
    if (bswap32(tx_ring[0].des0) & 0x80000000U) fail_net(0x301, bswap32(tx_ring[0].des0));

    // Verify PCI Slot 2 IRQ bit 19 (0x00080000) in BeBox INT_SOURCE (0x7FFFF2F0)
    uint32_t int_src = *(volatile uint32_t *)0x7FFFF2F0U;
    if ((int_src & 0x00080000U) == 0) fail_net(0x302, int_src);

    uint32_t s5 = csr_read(5);
    if ((s5 & 0x00010001U) != 0x00010001U) fail_net(0x303, s5); // NIS | TI
    csr_write(5, s5 & 0x0001FFFFU);
    if ((csr_read(5) & 0x0001FFFFU) != 0) fail_net(0x304, csr_read(5));
    if (*(volatile uint32_t *)0x7FFFF2F0U & 0x00080000U) fail_net(0x305, *(volatile uint32_t *)0x7FFFF2F0U);

    // BeOS R3 17-byte self-addressed media_try probe
    volatile uint8_t *probe = (volatile uint8_t *)TX_BUF_A_PA;
    for (int i = 0; i < 6; i++) { probe[i] = my_mac[i]; probe[6 + i] = my_mac[i]; }
    for (int i = 12; i < 17; i++) probe[i] = (uint8_t)i;
    csr_write(7, 0x00000000U);
    tx_ring[1].des2 = bswap32(PA_TO_PCI(TX_BUF_A_PA));
    tx_ring[1].des1 = bswap32(0xE0000011U); // IC|LS|FS, 17 bytes
    sync_mem();
    tx_ring[1].des0 = bswap32(0x80000000U);
    sync_mem();
    csr_write(1, 0);

    for (int t = 0; t < 100000; t++) {
        if ((bswap32(tx_ring[1].des0) & 0x80000000U) == 0) break;
    }
    if (bswap32(tx_ring[1].des0) & 0x80000000U) fail_net(0x306, bswap32(tx_ring[1].des0));
    s5 = csr_read(5);
    csr_write(5, s5 & 0x0001FFFFU);
    s5 = csr_read(5);
    if (((s5 >> 20) & 7U) != 6U) fail_net(0x307, s5); // Must be TS == 6 (Suspended)!
    puts_com4("OK\n");

    // -------------------------------------------------------------------
    // 4. Internal Loopback (OM=01), Unaligned BS1+BS2 Split & L1 D$ Snoop
    // -------------------------------------------------------------------
    puts_com4("  4. Internal Loopback (OM=01), unaligned BS1+BS2 & L1 D$ snoop... ");
    csr_write(6, 0x00000000U); // Stop ST/SR to reconfigure cleanly
    csr_write(5, 0x0001FFFFU);

    // Dirty RX slot 0 split buffers in CPU0 L1 D-cache first
    uint32_t rx_seg1_pa = RX_BUFS_PA + 1U;       // unaligned +1!
    uint32_t rx_seg2_pa = RX_BUFS_PA + 512U + 3U;// unaligned +3!
    volatile uint8_t *rseg1 = (volatile uint8_t *)rx_seg1_pa;
    volatile uint8_t *rseg2 = (volatile uint8_t *)rx_seg2_pa;
    for (int i = 0; i < 200; i++) rseg1[i] = 0xDE;
    for (int i = 0; i < 400; i++) rseg2[i] = 0xAD;
    // Force L1 D-cache lines to allocate via reads
    volatile uint8_t sink = 0;
    for (int i = 0; i < 200; i += 32) sink ^= rseg1[i];
    for (int i = 0; i < 400; i += 32) sink ^= rseg2[i];
    (void)sink;

    rx_ring[0].des2 = bswap32(PA_TO_PCI(rx_seg1_pa));
    rx_ring[0].des3 = bswap32(PA_TO_PCI(rx_seg2_pa));
    rx_ring[0].des1 = bswap32((400U << 11) | 200U); // BS1=200, BS2=400
    rx_ring[0].des0 = bswap32(0x80000000U);

    // Build 517-byte packet split across unaligned TX BS1=123 (+1) and BS2=394 (+3)
    uint8_t ref_pkt[517];
    for (int i = 0; i < 6; i++) { ref_pkt[i] = my_mac[i]; ref_pkt[6 + i] = my_mac[i]; }
    ref_pkt[12] = 0x08; ref_pkt[13] = 0x00;
    for (int i = 14; i < 517; i++) ref_pkt[i] = (uint8_t)((i * 37 + 13) & 0xFF);

    volatile uint8_t *tseg1 = (volatile uint8_t *)(TX_BUF_A_PA + 1U);
    volatile uint8_t *tseg2 = (volatile uint8_t *)(TX_BUF_B_PA + 3U);
    for (int i = 0; i < 123; i++) tseg1[i] = ref_pkt[i];
    for (int i = 0; i < 394; i++) tseg2[i] = ref_pkt[123 + i];

    tx_ring[0].des2 = bswap32(PA_TO_PCI(TX_BUF_A_PA + 1U));
    tx_ring[0].des3 = bswap32(PA_TO_PCI(TX_BUF_B_PA + 3U));
    tx_ring[0].des1 = bswap32(0xE0000000U | (394U << 11) | 123U);
    tx_ring[0].des0 = bswap32(0x80000000U);
    tx_ring[1].des0 = 0;
    sync_mem();

    csr_write(3, PA_TO_PCI(RX_RING_PA));
    csr_write(4, PA_TO_PCI(TX_RING_PA));
    csr_write(7, 0xFFFFFFFFU);
    csr_write(6, 0x00002402U); // ST | SR | OM=01 (Internal Loopback)

    for (int t = 0; t < 100000; t++) {
        if ((bswap32(rx_ring[0].des0) & 0x80000000U) == 0) break;
    }
    uint32_t r0 = bswap32(rx_ring[0].des0);
    if (r0 & 0x80000000U) fail_net(0x401, r0);
    if (r0 & 0x00008000U) fail_net(0x402, r0); // ES must be 0
    uint32_t fl = (r0 >> 16) & 0x7FFFU;
    if (fl != 521U) fail_net(0x403, fl); // 517 + 4B FCS

    uint8_t got_pkt[521];
    for (int i = 0; i < 200; i++) got_pkt[i] = rseg1[i];
    for (int i = 0; i < 321; i++) got_pkt[200 + i] = rseg2[i];
    for (int i = 0; i < 517; i++) {
        if (got_pkt[i] != ref_pkt[i]) fail_net(0x404, ((uint32_t)i << 16) | ((uint32_t)got_pkt[i] << 8) | ref_pkt[i]);
    }
    uint32_t exp_fcs = ~crc32_le(ref_pkt, 517);
    uint32_t got_fcs = (uint32_t)got_pkt[517] | ((uint32_t)got_pkt[518] << 8) |
                       ((uint32_t)got_pkt[519] << 16) | ((uint32_t)got_pkt[520] << 24);
    if (got_fcs != exp_fcs) fail_net(0x405, got_fcs);
    csr_write(5, csr_read(5) & 0x0001FFFFU);
    puts_com4("OK\n");

    // -------------------------------------------------------------------
    // 5. External DDR3 Ring Bridge TX/RX, MAC/Multicast Filter & 8-Frame Burst
    // -------------------------------------------------------------------
    puts_com4("  5. External DDR3 ring TX/RX, Perfect/Hash filter & 8x1KB burst... ");
    csr_write(6, 0x00000000U);
    csr_write(5, 0x0001FFFFU);

    for (int i = 0; i < 16; i++) {
        uint32_t rbuf = RX_BUFS_PA + (uint32_t)i * 2048U;
        rx_ring[i].des0 = bswap32(0x80000000U);
        rx_ring[i].des1 = bswap32(((i == 15) ? 0x02000000U : 0U) | 1536U);
        rx_ring[i].des2 = bswap32(PA_TO_PCI(rbuf));
        rx_ring[i].des3 = 0;
        tx_ring[i].des0 = 0;
        tx_ring[i].des1 = bswap32((i == 15) ? 0x02000000U : 0U);
    }

    csr_write(3, PA_TO_PCI(RX_RING_PA));
    csr_write(4, PA_TO_PCI(TX_RING_PA));
    csr_write(6, 0x00002002U); // Normal wire mode (ST | SR)

    // Transmit a 1460-byte frame out to DDR3 TX ring (triggers tb_bebox_net response wave!)
    volatile uint8_t *tx_big = (volatile uint8_t *)TX_BUF_A_PA;
    for (int i = 0; i < 6; i++) { tx_big[i] = 0xFF; tx_big[6 + i] = my_mac[i]; }
    tx_big[12] = 0x08; tx_big[13] = 0x06; // ARP magic trigger for testbench
    tx_big[14] = 0xBE; tx_big[15] = 0xEF;
    for (int i = 16; i < 1460; i++) tx_big[i] = (uint8_t)(i ^ 0x5A);

    tx_ring[0].des2 = bswap32(PA_TO_PCI(TX_BUF_A_PA));
    tx_ring[0].des1 = bswap32(0xE0000000U | 1460U);
    sync_mem();
    tx_ring[0].des0 = bswap32(0x80000000U);
    sync_mem();
    out8(0x0C00, 0x22);
    csr_write(1, 0);

    // Expect 10 accepted frames (0: Unicast reply, 1: Multicast reply [MF=1], 2..9: 8x 1024B burst;
    // the wrong-MAC frame injected between 0 and 1 MUST be dropped in hardware!)
    for (int idx = 0; idx < 10; idx++) {
        int timeout = 0;
        while (bswap32(rx_ring[idx].des0) & 0x80000000U) {
            if (++timeout > 300000) fail_net(0x500 + (uint32_t)idx, bswap32(rx_ring[idx].des0));
        }
    }
    // Slot 10 must STILL be owned by NIC (proving wrong-MAC frame was rejected!)
    if ((bswap32(rx_ring[10].des0) & 0x80000000U) == 0) fail_net(0x520, bswap32(rx_ring[10].des0));

    // Check slot 0 (60B + 4B FCS = 64B unicast reply)
    uint32_t rd0 = bswap32(rx_ring[0].des0);
    if (((rd0 >> 16) & 0x7FFFU) != 64U || (rd0 & 0x400U) != 0) fail_net(0x521, rd0);
    volatile uint8_t *rb0 = (volatile uint8_t *)(RX_BUFS_PA + 0U * 2048U);
    if (rb0[14] != 0xCA || rb0[15] != 0xFE) fail_net(0x522, ((uint32_t)rb0[14] << 8) | rb0[15]);

    // Check slot 1 (70B + 4B FCS = 74B multicast reply, MF bit 10 == 1)
    uint32_t rd1 = bswap32(rx_ring[1].des0);
    if (((rd1 >> 16) & 0x7FFFU) != 74U || (rd1 & 0x400U) == 0) fail_net(0x523, rd1);

    // Check slots 2..9 (8x 1024B + 4B FCS = 1028B back-to-back burst)
    for (int b = 0; b < 8; b++) {
        uint32_t rdb = bswap32(rx_ring[2 + b].des0);
        if (((rdb >> 16) & 0x7FFFU) != 1028U) fail_net(0x530 + (uint32_t)b, rdb);
        volatile uint8_t *rbb = (volatile uint8_t *)(RX_BUFS_PA + (uint32_t)(2 + b) * 2048U);
        if (rbb[14] != (uint8_t)(0x80 + b)) fail_net(0x540 + (uint32_t)b, rbb[14]);
        for (int k = 16; k < 1024; k++) {
            uint8_t exp = (uint8_t)((k + b * 17) & 0xFF);
            if (rbb[k] != exp) fail_net(0x550 + (uint32_t)b, ((uint32_t)k << 16) | ((uint32_t)rbb[k] << 8) | exp);
        }
    }

    // Test 512-bit Hash Filtering Setup Frame (FT=01: TDES1[22]=1, TDES1[27]=1 -> 0x084000C0)
    static const uint8_t hash_mcast[6] = {0x01, 0x80, 0xC2, 0x00, 0x00, 0x0E};
    uint32_t h_idx = crc32_le(hash_mcast, 6) & 0x1FFU;
    for (int i = 0; i < 192; i++) setup[i] = 0;
    uint16_t h_word = (uint16_t)(1U << (h_idx & 15U));
    setup[(h_idx >> 4) * 4 + 0] = (uint8_t)(h_word & 0xFFU);
    setup[(h_idx >> 4) * 4 + 1] = (uint8_t)(h_word >> 8);
    // Perfect station MAC at dwords 39..41 (byte offset 156)
    setup[156] = my_mac[0]; setup[157] = my_mac[1];
    setup[160] = my_mac[2]; setup[161] = my_mac[3];
    setup[164] = my_mac[4]; setup[165] = my_mac[5];

    tx_ring[1].des2 = bswap32(PA_TO_PCI(SETUP_BUF_PA));
    tx_ring[1].des1 = bswap32(0x084000C0U); // SET=1, FT=01 (Hash + 1 Perfect)
    sync_mem();
    tx_ring[1].des0 = bswap32(0x80000000U);
    sync_mem();
    csr_write(1, 0);
    while (bswap32(tx_ring[1].des0) & 0x80000000U) {}

    // Signal testbench via blinkenlights 0x33 to send 1 unsubscribed multicast + 1 hash-matched multicast
    out8(0x0C00, 0x33);
    int h_wait = 0;
    while (bswap32(rx_ring[10].des0) & 0x80000000U) {
        if (++h_wait > 200000) fail_net(0x560, bswap32(rx_ring[10].des0));
    }
    if ((bswap32(rx_ring[11].des0) & 0x80000000U) == 0) fail_net(0x561, bswap32(rx_ring[11].des0));
    volatile uint8_t *rb10 = (volatile uint8_t *)(RX_BUFS_PA + 10U * 2048U);
    if (rb10[5] != 0x0E || rb10[14] != 0x77) fail_net(0x562, ((uint32_t)rb10[5] << 8) | rb10[14]);
    puts_com4("OK\n");

    // -------------------------------------------------------------------
    // 6. Bidirectional 16550A COM1 (0x3F8) PPP Wire TX/RX, CTI IRQ & RTS#
    // -------------------------------------------------------------------
    puts_com4("  6. 16550A COM1 wire TX/RX, FCR trigger=8, CTI IRQ & RTS# flow... ");
    // Configure COM1 (0x3F8): DLL=2, 8N1, FCR=0x87 (FIFO + 8-byte trigger), MCR=0x0B (DTR|RTS|OUT2), IER=0x01
    out8(0x03FB, 0x83); // DLAB=1
    out8(0x03F8, 0x02); // DLL=2 (32 clks/bit in fast-sim)
    out8(0x03F9, 0x00); // DLM=0
    out8(0x03FB, 0x03); // DLAB=0, 8N1
    out8(0x03FA, 0x87); // Enable & clear FIFOs, 8-byte RX trigger
    out8(0x03FC, 0x0B); // DTR | RTS | OUT2
    out8(0x03F9, 0x01); // Enable RDA/CTI interrupt

    // Signal testbench 0x44 to switch OSD UART routing to COM1 & attach PPP wire transactor
    out8(0x0C00, 0x44);
    for (volatile int d = 0; d < 200; d++) {}

    static const uint8_t ppp_tx[8] = {0x7E, 0xFF, 0x7D, 0x23, 0xC0, 0x21, 0x01, 0x7E};
    for (int i = 0; i < 8; i++) out8(0x03F8, ppp_tx[i]);

    // Wait for testbench to echo 5 bytes (< 8-byte trigger!) back on UART_RXD, firing CTI (IIR = 0xCC)!
    int u_wait = 0;
    uint8_t iir = 0x01;
    while (1) {
        iir = in8(0x03FA);
        if ((iir & 0x01U) == 0) break;
        if (++u_wait > 200000) fail_net(0x601, (in8(0x03FD) << 8) | iir);
    }
    if ((iir & 0x0FU) != 0x0CU) fail_net(0x602, iir); // Must be CTI (0x0C), NOT RDA (0x04)!

    static const uint8_t exp_rx5[5] = {0x7E, 0xC0, 0x21, 0x02, 0x7E};
    for (int i = 0; i < 5; i++) {
        if ((in8(0x03FD) & 0x01U) == 0) fail_net(0x603, (uint32_t)i);
        uint8_t b = in8(0x03F8);
        if (b != exp_rx5[i]) fail_net(0x604, ((uint32_t)i << 16) | ((uint32_t)b << 8) | exp_rx5[i]);
    }
    // Reading RBR must have cleared CTI!
    if ((in8(0x03FA) & 0x01U) == 0) fail_net(0x605, in8(0x03FA));

    // Signal testbench 0x55 to burst 15 bytes and check RTS# hardware backpressure!
    out8(0x0C00, 0x55);
    u_wait = 0;
    // Wait until testbench signals via DSR drop (MSR[5] == 0) that it observed RTS# backpressure == 1!
    while ((in8(0x03FE) & 0x20U) != 0) {
        if (++u_wait > 300000) fail_net(0x606, in8(0x03FE));
    }
    for (int i = 0; i < 15; i++) {
        int r_wait = 0;
        while ((in8(0x03FD) & 0x01U) == 0) {
            if (++r_wait > 50000) fail_net(0x607, (uint32_t)i);
        }
        uint8_t b = in8(0x03F8);
        if (b != (uint8_t)(0xA0 + i)) fail_net(0x608, ((uint32_t)i << 8) | b);
    }
    if (in8(0x03FD) & 0x02U) fail_net(0x609, in8(0x03FD)); // Zero overrun error!
    puts_com4("OK\n");

    puts_com4("[NET_TEST] ALL DEC 21040 TULIP, DDR3 BRIDGE & 16550A PPP TESTS PASSED!\n");
    out8(0x0C00, 0xA5);
    for (;;) {}
}
