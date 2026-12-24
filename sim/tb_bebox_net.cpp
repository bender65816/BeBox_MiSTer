// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  tb_bebox_net.cpp -- Verilator Testbench for DEC 21040 Tulip, 0x1FF00000
//                      DDR3 Ring Bridge, and 16550A Serial/PPP Flow Control
//============================================================================

#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <vector>
#include <deque>
#include "Vbebox_top.h"
#include "verilated.h"

static constexpr size_t DRAM_BYTES    = 16 * 1024 * 1024;
static constexpr size_t VRAM_BYTES    = 4 * 1024 * 1024;
static constexpr size_t FLASH_BYTES   = 2 * 1024 * 1024;
static constexpr size_t ENET_MB_BYTES = 64 * 1024;

static uint8_t g_dram[DRAM_BYTES];
static uint8_t g_vram[VRAM_BYTES];
static uint8_t g_flash[FLASH_BYTES];
static uint8_t g_enet_mb[ENET_MB_BYTES];

// Mailbox byte offsets inside 0x1FF00000 (word 0x03FE0000)
static constexpr uint32_t MB_MAGIC  = 0x0000;
static constexpr uint32_t MB_GEN    = 0x0008;
static constexpr uint32_t MB_TXWPTR = 0x0010;
static constexpr uint32_t MB_TXRPTR = 0x0018;
static constexpr uint32_t MB_RXWPTR = 0x0020;
static constexpr uint32_t MB_RXRPTR = 0x0028;
static constexpr uint32_t MB_MAC    = 0x0030;
static constexpr uint32_t MB_PMAC   = 0x0038;
static constexpr uint32_t MB_TX_OFF = 0x1000;
static constexpr uint32_t MB_RX_OFF = 0x5000;
static constexpr uint32_t MB_SLOT   = 0x0800;

static constexpr uint64_t MAGIC_BBX = 0x4242584554483031ULL;

static uint64_t read_be64(const uint8_t *buf, size_t off) {
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) v = (v << 8) | buf[off + i];
    return v;
}

static void write_be64(uint8_t *buf, size_t off, uint64_t val, uint8_t be) {
    for (int i = 0; i < 8; i++) {
        int lane = 7 - i;
        if (be & (1 << lane)) buf[off + i] = (val >> (lane * 8)) & 0xFF;
    }
}

static uint64_t read_le64(const uint8_t *buf, size_t off) {
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) v |= ((uint64_t)buf[off + i]) << (i * 8);
    return v;
}

static void write_le64(uint8_t *buf, size_t off, uint64_t val, uint8_t be = 0xFF) {
    for (int i = 0; i < 8; i++) {
        if (be & (1 << i)) buf[off + i] = (val >> (i * 8)) & 0xFF;
    }
}

static uint32_t crc32_le(const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFFU;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int b = 0; b < 8; b++) c = (c & 1U) ? ((c >> 1) ^ 0xEDB88320U) : (c >> 1);
    }
    return c;
}

static void push_rx_frame(const uint8_t *payload, size_t len) {
    uint8_t frame[2040];
    if (len > 2036) return;
    memcpy(frame, payload, len);
    if (len < 60) {
        memset(frame + len, 0, 60 - len);
        len = 60;
    }
    uint32_t fcs = ~crc32_le(frame, len);
    for (int k = 0; k < 4; k++) frame[len++] = (uint8_t)(fcs >> (8 * k));

    uint64_t rxw = read_le64(g_enet_mb, MB_RXWPTR);
    uint64_t rxr = read_le64(g_enet_mb, MB_RXRPTR);
    if (rxw - rxr >= 16) {
        fprintf(stderr, "[tb_bebox_net] ERROR: RX ring full!\n");
        exit(1);
    }
    uint32_t slot = MB_RX_OFF + MB_SLOT * (uint32_t)(rxw % 16);
    memcpy(g_enet_mb + slot + 8, frame, len);
    write_le64(g_enet_mb, slot, (uint64_t)len);
    write_le64(g_enet_mb, MB_RXWPTR, rxw + 1);
}

static void upload_rom_via_ioctl(Vbebox_top *top, uint16_t index, const char *path, auto &step_sys_fn) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(1); }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    std::vector<uint8_t> buf(sz);
    if (fread(buf.data(), 1, sz, f) != (size_t)sz) { perror("fread"); exit(1); }
    fclose(f);

    top->ioctl_download = 1;
    top->ioctl_index    = index;
    for (size_t a = 0; a < buf.size(); a++) {
        top->ioctl_addr = (uint32_t)a;
        top->ioctl_dout = buf[a];
        top->ioctl_wr   = 1;
        step_sys_fn();
        top->ioctl_wr = 0;
        while (top->ioctl_wait) {
            step_sys_fn();
        }
    }
    top->ioctl_download = 0;
    for (int drain = 0; drain < 16; drain++) {
        step_sys_fn();
    }
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <test_bebox_net.bin> [max_cycles]\n", argv[0]);
        return 1;
    }
    const char *rom_path = argv[1];
    uint64_t max_cycles  = (argc >= 3) ? strtoull(argv[2], nullptr, 0) : 6000000ULL;

    memset(g_dram, 0, sizeof(g_dram));
    memset(g_vram, 0, sizeof(g_vram));
    memset(g_flash, 0xFF, sizeof(g_flash));
    memset(g_enet_mb, 0, sizeof(g_enet_mb));

    auto *top = new Vbebox_top;
    top->clk_sys = 0; top->clk_cpu = 0; top->clk_ddr = 0; top->clk_vid = 0;
    top->pwr_rst = 1; top->rst = 1; top->warm_rst = 0;
    top->cfg_cpu_603e   = 1;
    top->cfg_cpu_speed  = 0;
    top->cpu_pause_req  = 0;
    top->cfg_mem_sel    = 4;
    top->cfg_hud_mode   = 3;
    top->cfg_uart_sel     = 0;
    top->cfg_enet_en      = 1;
    top->cfg_aud_out_mode = 0;
    top->cfg_cd_direct    = 0;
    top->cfg_nvram_save   = 0;
    top->ext_line_in_l    = 0; top->ext_line_in_r = 0;
    top->ext_mic_in_l     = 0; top->ext_mic_in_r  = 0;
    top->ioctl_download = 0; top->ioctl_index = 0; top->ioctl_wr = 0;
    top->ioctl_addr     = 0; top->ioctl_dout  = 0;
    top->img_mounted    = 0; top->img_readonly = 0; top->img_size = 0;
    top->sd_ack         = 0; top->sd_buff_addr = 0; top->sd_buff_dout = 0; top->sd_buff_wr = 0;
    top->ps2_key        = 0; top->ps2_mouse = 0; top->ps2_mouse_ext = 0;
    top->joystick_0     = 0; top->joystick_1 = 0; top->joystick_2 = 0; top->joystick_3 = 0;
    top->joy_analog_0   = 0; top->joy_analog_1 = 0; top->joy_analog_2 = 0; top->joy_analog_3 = 0;
    top->rtc_hps[0]     = 0; top->rtc_hps[1] = 0; top->rtc_hps[2] = 0;
    top->hps_uart_mode  = 0;
    top->hps_uart_speed = 0;
    top->uart_rxd       = 1; top->uart_cts = 0; top->uart_dsr = 0;
    top->ddram_busy     = 0; top->ddram_dout = 0; top->ddram_dout_ready = 0;

    struct DdrReadBurst {
        uint32_t waddr;
        int      rem;
    };
    std::deque<DdrReadBurst> ddr_rd_q;
    bool     prev_ddr_valid   = false;
    bool     prev_ddram_busy  = false;
    bool     prev_ddram_rd    = false;
    bool     prev_ddram_we    = false;
    uint32_t prev_ddram_addr  = 0;
    uint8_t  prev_ddram_burst = 0;
    uint8_t  prev_ddram_be    = 0;
    uint64_t prev_ddram_din   = 0;
    uint8_t  next_ddr_rvalid  = 0;
    uint64_t next_ddr_rdata   = 0;
    uint8_t  next_ddr_busy    = 0;
    uint64_t ddr_cyc          = 0;
    int      ddr_stall_rem    = 0;
    uint64_t ddr_busy_stalls  = 0;

    auto read_ddr = [&](uint32_t wa) -> uint64_t {
        if (wa >= 0x06000000U && wa < 0x06000000U + (DRAM_BYTES / 8))
            return read_be64(g_dram, (wa - 0x06000000U) * 8);
        if (wa >= 0x04800000U && wa < 0x04800000U + (VRAM_BYTES / 8))
            return read_be64(g_vram, (wa - 0x04800000U) * 8);
        if (wa >= 0x04880000U && wa < 0x04880000U + (FLASH_BYTES / 8))
            return read_be64(g_flash, (wa - 0x04880000U) * 8);
        if (wa >= 0x03FE0000U && wa < 0x03FE0000U + (ENET_MB_BYTES / 8))
            return read_le64(g_enet_mb, (wa - 0x03FE0000U) * 8);
        return 0xFFFFFFFFFFFFFFFFULL;
    };

    auto check_ddr_pre = [&](bool pre_busy, bool pre_rd, bool pre_we, uint32_t pre_addr,
                             uint8_t pre_burst, uint8_t pre_be, uint64_t pre_din) {
        if (top->rst) {
            prev_ddr_valid = false;
            return;
        }
        if (pre_rd && pre_we) {
            fprintf(stderr, "\n[tb_bebox_net] AVALON-MM FAIL: ddram_rd & ddram_we simultaneous!\n");
            exit(1);
        }
        if (prev_ddr_valid && prev_ddram_busy && (prev_ddram_rd || prev_ddram_we)) {
            if (pre_rd != prev_ddram_rd || pre_we != prev_ddram_we ||
                pre_addr != prev_ddram_addr || pre_burst != prev_ddram_burst ||
                pre_be != prev_ddram_be || (prev_ddram_we && pre_din != prev_ddram_din)) {
                fprintf(stderr, "\n[tb_bebox_net] AVALON-MM WAITREQUEST VIOLATION at ddr_cyc=%llu!\n",
                        (unsigned long long)ddr_cyc);
                exit(1);
            }
            ddr_busy_stalls++;
        }
        prev_ddr_valid   = true;
        prev_ddram_busy  = pre_busy;
        prev_ddram_rd    = pre_rd;
        prev_ddram_we    = pre_we;
        prev_ddram_addr  = pre_addr;
        prev_ddram_burst = pre_burst;
        prev_ddram_be    = pre_be;
        prev_ddram_din   = pre_din;
    };

    auto step_ddr_pre = [&](bool pre_busy, bool pre_rd, bool pre_we, uint32_t pre_addr,
                            uint8_t pre_burst, uint8_t pre_be, uint64_t pre_din) {
        if (!pre_busy && pre_rd) {
            ddr_rd_q.push_back({pre_addr, (pre_burst == 0) ? 1 : (int)pre_burst});
        } else if (!pre_busy && pre_we) {
            if (pre_addr >= 0x06000000U && pre_addr < 0x06000000U + (DRAM_BYTES / 8))
                write_be64(g_dram, (pre_addr - 0x06000000U) * 8, pre_din, pre_be);
            else if (pre_addr >= 0x04800000U && pre_addr < 0x04800000U + (VRAM_BYTES / 8))
                write_be64(g_vram, (pre_addr - 0x04800000U) * 8, pre_din, pre_be);
            else if (pre_addr >= 0x04880000U && pre_addr < 0x04880000U + (FLASH_BYTES / 8))
                write_be64(g_flash, (pre_addr - 0x04880000U) * 8, pre_din, pre_be);
            else if (pre_addr >= 0x03FE0000U && pre_addr < 0x03FE0000U + (ENET_MB_BYTES / 8))
                write_le64(g_enet_mb, (pre_addr - 0x03FE0000U) * 8, pre_din, pre_be);
        }

        next_ddr_rvalid = 0;
        next_ddr_rdata  = 0;
        if (!ddr_rd_q.empty()) {
            DdrReadBurst &front = ddr_rd_q.front();
            next_ddr_rvalid = 1;
            next_ddr_rdata  = read_ddr(front.waddr++);
            if (--front.rem == 0) ddr_rd_q.pop_front();
        }

        if (top->rst) {
            ddr_stall_rem = 0;
            next_ddr_busy = 0;
        } else {
            if (ddr_stall_rem == 0 && (ddr_cyc % 31ULL) == 0ULL) {
                ddr_stall_rem = 1 + (int)((ddr_cyc / 31ULL) & 3ULL);
            }
            if (ddr_stall_rem > 0) {
                ddr_stall_rem--;
                next_ddr_busy = 1;
            } else {
                next_ddr_busy = (ddr_rd_q.size() >= 2) ? 1 : 0;
            }
        }
        ddr_cyc++;
    };

    // 3:1 multi-clock stepper: clk_sys=33.333MHz, clk_cpu=100MHz, clk_ddr=100MHz, clk_vid=50MHz
    uint64_t g_sub = 0;
    auto step_sys_basic = [&]() {
        for (int s = 0; s < 3; s++) {
            bool sys_rise = (s == 0);
            bool vid_rise = ((g_sub & 1ULL) == 0);

            bool     pre_busy  = (top->ddram_busy != 0);
            bool     pre_rd    = (top->ddram_rd != 0);
            bool     pre_we    = (top->ddram_we != 0);
            uint32_t pre_addr  = top->ddram_addr;
            uint8_t  pre_burst = top->ddram_burstcnt;
            uint8_t  pre_be    = top->ddram_be;
            uint64_t pre_din   = top->ddram_din;
            check_ddr_pre(pre_busy, pre_rd, pre_we, pre_addr, pre_burst, pre_be, pre_din);

            top->clk_cpu = 1;
            top->clk_ddr = 1;
            if (sys_rise) top->clk_sys = 1;
            if (vid_rise) top->clk_vid = 1;
            top->eval();

            step_ddr_pre(pre_busy, pre_rd, pre_we, pre_addr, pre_burst, pre_be, pre_din);

            top->clk_cpu = 0;
            top->clk_ddr = 0;
            if (sys_rise) top->clk_sys = 0;
            if (vid_rise) top->clk_vid = 0;
            top->ddram_busy       = next_ddr_busy;
            top->ddram_dout_ready = next_ddr_rvalid;
            top->ddram_dout       = next_ddr_rdata;
            top->eval();
            g_sub++;
        }
    };

    for (int i = 0; i < 8; i++) step_sys_basic();
    top->pwr_rst = 0;
    for (int i = 0; i < 4; i++) step_sys_basic();
    upload_rom_via_ioctl(top, 2, rom_path, step_sys_basic);
    upload_rom_via_ioctl(top, 1, rom_path, step_sys_basic);
    for (int i = 0; i < 8; i++) step_sys_basic();
    top->rst = 0;

    bool     pmac_seeded    = false;
    bool     hash_wave_sent = false;
    bool     uart_active    = false;
    bool     burst15_queued = false;
    bool     saw_rts_backp  = false;
    uint8_t  prev_blink     = 0;
    int      tx_frames_seen = 0;

    // Bit-accurate 8N1 async UART wire transactor (DLL=2 -> 32 clk_sys cycles per bit)
    constexpr int BIT_CLKS = 32;
    int      urx_state = 0; // 0=idle, 1=start, 2=data, 3=stop
    int      urx_timer = 0;
    int      urx_bit   = 0;
    uint8_t  urx_shift = 0;
    uint8_t  prev_txd  = 1;
    std::vector<uint8_t> host_uart_rx;

    std::deque<uint8_t> host_uart_tx_q;
    int      utx_bit_rem = 0;
    int      utx_timer   = 0;
    uint16_t utx_shift   = 0x3FF;
    bool     respect_rts = false;

    for (uint64_t cyc = 0; cyc < max_cycles; cyc++) {
        for (int s = 0; s < 3; s++) {
            bool sys_rise = (s == 0);
            bool vid_rise = ((g_sub & 1ULL) == 0);

            bool     pre_busy  = (top->ddram_busy != 0);
            bool     pre_rd    = (top->ddram_rd != 0);
            bool     pre_we    = (top->ddram_we != 0);
            uint32_t pre_addr  = top->ddram_addr;
            uint8_t  pre_burst = top->ddram_burstcnt;
            uint8_t  pre_be    = top->ddram_be;
            uint64_t pre_din   = top->ddram_din;
            check_ddr_pre(pre_busy, pre_rd, pre_we, pre_addr, pre_burst, pre_be, pre_din);

            top->clk_cpu = 1;
            top->clk_ddr = 1;
            if (sys_rise) top->clk_sys = 1;
            if (vid_rise) top->clk_vid = 1;
            top->eval();

            step_ddr_pre(pre_busy, pre_rd, pre_we, pre_addr, pre_burst, pre_be, pre_din);

            if (sys_rise) {
                if (top->dbg_com4_tx_valid) {
                    fputc(top->dbg_com4_tx_byte, stdout);
                    fflush(stdout);
                }

                // Seed HOST_PMAC as soon as FPGA publishes MAGIC == "BBXETH01"
                if (!pmac_seeded && read_le64(g_enet_mb, MB_MAGIC) == MAGIC_BBX) {
                    if (read_le64(g_enet_mb, MB_GEN) != 1ULL) {
                        fprintf(stderr, "\n[tb_bebox_net] Unexpected initial GEN=%llu\n",
                                (unsigned long long)read_le64(g_enet_mb, MB_GEN));
                        return 1;
                    }
                    write_le64(g_enet_mb, MB_PMAC, (1ULL << 63) | (1ULL << 62) | 0x08002B112233ULL);
                    pmac_seeded = true;
                }

                // Host DDR3 TX ring consumer & test traffic generator
                if (pmac_seeded && read_le64(g_enet_mb, MB_MAGIC) == MAGIC_BBX) {
                    uint64_t txw = read_le64(g_enet_mb, MB_TXWPTR);
                    uint64_t txr = read_le64(g_enet_mb, MB_TXRPTR);
                    while (txr != txw) {
                        uint32_t slot = MB_TX_OFF + MB_SLOT * (uint32_t)(txr % 8);
                        uint64_t len  = read_le64(g_enet_mb, slot) & 0x7FFULL;
                        const uint8_t *frm = g_enet_mb + slot + 8;
                        tx_frames_seen++;

                        if (tx_frames_seen == 1) {
                            // Verify 17-byte media_try probe was padded to 60 bytes and GUEST_MAC published
                            uint64_t gmac = read_le64(g_enet_mb, MB_MAC);
                            if (len != 60 || (gmac & 0xFFFFFFFFFFFFULL) != 0x08002BAABBCCULL || ((gmac >> 56) & 3) != 1) {
                                fprintf(stderr, "\n[tb_bebox_net] Bad probe len=%llu or GUEST_MAC=0x%016llx\n",
                                        (unsigned long long)len, (unsigned long long)gmac);
                                return 1;
                            }
                        } else if (len == 1460 && frm[12] == 0x08 && frm[13] == 0x06 && frm[14] == 0xBE && frm[15] == 0xEF) {
                            for (int i = 16; i < 1460; i++) {
                                if (frm[i] != (uint8_t)(i ^ 0x5A)) {
                                    fprintf(stderr, "\n[tb_bebox_net] TX 1460B payload mismatch at %d\n", i);
                                    return 1;
                                }
                            }
                            // Inject Wave:
                            // 1) Unicast reply (60B) -> accepted into slot 0
                            uint8_t p_uni[60] = {};
                            const uint8_t guest_m[6] = {0x08, 0x00, 0x2B, 0xAA, 0xBB, 0xCC};
                            memcpy(p_uni, guest_m, 6);
                            p_uni[12] = 0x08; p_uni[13] = 0x06; p_uni[14] = 0xCA; p_uni[15] = 0xFE;
                            push_rx_frame(p_uni, 60);

                            // 2) Wrong-MAC unicast (60B) -> MUST be filtered out in hardware
                            uint8_t p_bad[60] = {};
                            const uint8_t wrong_m[6] = {0x08, 0x00, 0x2B, 0x99, 0x99, 0x99};
                            memcpy(p_bad, wrong_m, 6);
                            p_bad[14] = 0xBA; p_bad[15] = 0xAD;
                            push_rx_frame(p_bad, 60);

                            // 3) Subscribed multicast (70B) -> accepted into slot 1 with MF=1
                            uint8_t p_mc[70] = {};
                            const uint8_t mc_m[6] = {0x01, 0x00, 0x5E, 0x00, 0x00, 0xFB};
                            memcpy(p_mc, mc_m, 6);
                            p_mc[14] = 0x55;
                            push_rx_frame(p_mc, 70);

                            // 4) 8x 1024B back-to-back burst -> accepted into slots 2..9
                            for (int b = 0; b < 8; b++) {
                                uint8_t p_bst[1024] = {};
                                memcpy(p_bst, guest_m, 6);
                                p_bst[12] = 0x08; p_bst[13] = 0x00;
                                p_bst[14] = (uint8_t)(0x80 + b);
                                for (int k = 16; k < 1024; k++) p_bst[k] = (uint8_t)((k + b * 17) & 0xFF);
                                push_rx_frame(p_bst, 1024);
                            }
                        }
                        txr++;
                    }
                    write_le64(g_enet_mb, MB_TXRPTR, txr);
                }

                // React to guest phase markers on Blinkenlights (ISA 0x0C00)
                if (top->blinkenlights != prev_blink) {
                    prev_blink = top->blinkenlights;
                    if (prev_blink == 0xEE) {
                        fprintf(stderr, "\n[tb_bebox_net] Guest reported test failure (0xEE)!\n");
                        return 1;
                    } else if (prev_blink == 0xA5) {
                        printf("[tb_bebox_net] PASS in %llu sys cycles (%llu cpu cycles, DDR3 TX frames=%d, saw_rts_backpressure=%d, ddr_waitreq_stalls=%llu)\n",
                               (unsigned long long)cyc, (unsigned long long)(cyc * 3ULL), tx_frames_seen, (int)saw_rts_backp,
                               (unsigned long long)ddr_busy_stalls);
                        delete top;
                        return 0;
                    } else if (prev_blink == 0x33 && !hash_wave_sent) {
                        hash_wave_sent = true;
                        // Unsubscribed multicast (must be dropped by 512-bit hash table)
                        uint8_t p_unsub[60] = {0x01, 0x00, 0x5E, 0x7F, 0x7F, 0x7F};
                        push_rx_frame(p_unsub, 60);
                        // Hash-subscribed multicast (01:80:C2:00:00:0E -> must pass into slot 10)
                        uint8_t p_hsub[60] = {0x01, 0x80, 0xC2, 0x00, 0x00, 0x0E};
                        p_hsub[14] = 0x77;
                        push_rx_frame(p_hsub, 60);
                    } else if (prev_blink == 0x44 && !uart_active) {
                        uart_active         = true;
                        top->cfg_uart_sel   = 1; // Route HPS UART pins to COM1 (0x3F8)
                        top->hps_uart_mode  = 1; // PPP mode (enables hardware RTS/CTS flow control)
                        top->hps_uart_speed = 115200;
                        top->uart_cts       = 0; // CTS# asserted
                        top->uart_dsr       = 0; // DSR#/DCD# asserted
                        top->eval();
                        prev_txd            = top->uart_txd;
                    } else if (prev_blink == 0x55 && !burst15_queued) {
                        burst15_queued = true;
                        respect_rts    = false; // Blast 15 bytes into 16-byte RX FIFO to trigger RTS# @ 14 bytes
                        for (int i = 0; i < 15; i++) host_uart_tx_q.push_back((uint8_t)(0xA0 + i));
                    }
                }

                // Bit-accurate 8N1 UART Wire Transactor on top->uart_txd / top->uart_rxd
                if (uart_active) {
                    if (top->uart_dtr != 0) {
                        fprintf(stderr, "\n[tb_bebox_net] Expected COM1 DTR# == 0!\n");
                        return 1;
                    }
                    // Observe RTS# hardware backpressure during 15-byte burst
                    if (burst15_queued && !saw_rts_backp && top->uart_rts == 1) {
                        saw_rts_backp = true;
                    }
                    if (burst15_queued && saw_rts_backp && host_uart_tx_q.empty() && utx_bit_rem == 0) {
                        top->uart_dsr = 1; // Drop DSR# to tell guest RTS# backpressure was verified & all 15 bytes arrived
                    }

                    // Deserialize guest top->uart_txd
                    uint8_t txd = top->uart_txd;
                    if (urx_state == 0) {
                        if (prev_txd == 1 && txd == 0) {
                            urx_state = 1;
                            urx_timer = BIT_CLKS / 2;
                        }
                    } else if (--urx_timer <= 0) {
                        if (urx_state == 1) {
                            if (txd == 0) {
                                urx_state = 2;
                                urx_bit   = 0;
                                urx_shift = 0;
                                urx_timer = BIT_CLKS;
                            } else {
                                urx_state = 0;
                            }
                        } else if (urx_state == 2) {
                            urx_shift |= (txd & 1) << urx_bit;
                            if (++urx_bit == 8) urx_state = 3;
                            urx_timer = BIT_CLKS;
                        } else if (urx_state == 3) {
                            if (txd == 1) {
                                host_uart_rx.push_back(urx_shift);
                                if (host_uart_rx.size() == 8) {
                                    const uint8_t exp_ppp[8] = {0x7E, 0xFF, 0x7D, 0x23, 0xC0, 0x21, 0x01, 0x7E};
                                    if (memcmp(host_uart_rx.data(), exp_ppp, 8) != 0) {
                                        fprintf(stderr, "\n[tb_bebox_net] COM1 wire TX PPP frame mismatch!\n");
                                        return 1;
                                    }
                                    // Send 5-byte PPP reply (< 8-byte trigger -> tests CTI timeout)
                                    const uint8_t rep5[5] = {0x7E, 0xC0, 0x21, 0x02, 0x7E};
                                    respect_rts = true;
                                    for (int i = 0; i < 5; i++) host_uart_tx_q.push_back(rep5[i]);
                                }
                            }
                            urx_state = 0;
                        }
                    }
                    prev_txd = txd;

                    // Serialize host_uart_tx_q onto top->uart_rxd
                    if (utx_bit_rem == 0) {
                        top->uart_rxd = 1;
                        if (!host_uart_tx_q.empty() && (!respect_rts || top->uart_rts == 0)) {
                            uint8_t b = host_uart_tx_q.front();
                            host_uart_tx_q.pop_front();
                            utx_shift   = (uint16_t)((1U << 9) | ((uint32_t)b << 1) | 0U);
                            utx_bit_rem = 10;
                            utx_timer   = BIT_CLKS;
                            top->uart_rxd = 0;
                        }
                    } else if (--utx_timer <= 0) {
                        utx_shift >>= 1;
                        utx_bit_rem--;
                        top->uart_rxd = (utx_bit_rem > 0) ? (utx_shift & 1) : 1;
                        utx_timer     = BIT_CLKS;
                    }
                }
            }

            top->clk_cpu = 0;
            top->clk_ddr = 0;
            if (sys_rise) top->clk_sys = 0;
            if (vid_rise) top->clk_vid = 0;
            top->ddram_busy       = next_ddr_busy;
            top->ddram_dout_ready = next_ddr_rvalid;
            top->ddram_dout       = next_ddr_rdata;
            top->eval();
            g_sub++;
        }
    }

    fprintf(stderr, "\n[tb_bebox_net] TIMEOUT after %llu cycles!\n", (unsigned long long)max_cycles);
    delete top;
    return 1;
}
