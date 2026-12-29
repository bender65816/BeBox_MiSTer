// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  bebox_top.sv -- Complete BeBox Dual603-66 / Dual603-133 Workstation
//                  Motherboard + I/O Board Integration
//
//  References:
//    - BeBox Hardware Reference (Be, Inc., 1996)
//    - Be Newsletter Issue 1-27 ("Interrupts on the BeBox")
//    - MPC603e & EC603e RISC Microprocessor User's Manual (Motorola MPC603EUM/AD)
//    - MPC105 PCI Bridge/Memory Controller User's Manual (Motorola MPC105UM/AD)
//============================================================================

module bebox_top #(
    parameter int CLK_SYS_HZ    = 33_333_333,
    parameter int CACHE_WAYS    = 4,
    parameter int L2_LOG2       = 12,
    parameter bit SHARED_FPU         = 1'b1,
    parameter int VDNUM              = 5,
    parameter bit SIM_REAL_BAUD      = 1'b0,
    parameter int NVRAM_AUTOSAVE_CYC = 0
)(
    input  logic        clk_sys,
    input  logic        clk_cpu,
    input  logic        clk_ddr,
    input  logic        clk_vid,
    input  logic        pwr_rst,
    input  logic        rst,
    input  logic        warm_rst,
    output logic        mach_rst_out,

    // Configuration & Live CPU Clock Reconfiguration Handshake
    input  logic        cfg_cpu_603e,
    input  logic  [2:0] cfg_cpu_speed,
    input  logic        cpu_pause_req,
    output logic        cpu_pause_ack,
    input  logic  [2:0] cfg_mem_sel,
    input  logic  [1:0] cfg_hud_mode,
    input  logic  [1:0] cfg_uart_sel,
    input  logic        cfg_enet_en,
    input  logic  [1:0] cfg_aud_out_mode,
    input  logic        cfg_cd_direct,
    input  logic        cfg_nvram_save,

    // Optional External Analog Audio Inputs (clk_sys domain)
    input  logic signed [15:0] ext_line_in_l,
    input  logic signed [15:0] ext_line_in_r,
    input  logic signed [15:0] ext_mic_in_l,
    input  logic signed [15:0] ext_mic_in_r,

    // ROM / Firmware Loader (auto-detects 0xFF=Boot Nub vs 'Joy!'=Main Flash or combined!)
    input  logic        ioctl_download,
    input  logic [15:0] ioctl_index,
    input  logic        ioctl_wr,
    input  logic [26:0] ioctl_addr,
    input  logic  [7:0] ioctl_dout,
    output logic        ioctl_wait,

    // Block storage (VD0: SCSI ID0 HDD, VD1: SCSI ID3 CD, VD2: IDE Master HDD, VD3: 1.44M Floppy, VD4: 128B RTC NVRAM)
    input  logic [VDNUM-1:0] img_mounted,
    input  logic             img_readonly,
    input  logic      [63:0] img_size,
    output logic      [31:0] sd_lba[VDNUM],
    output logic       [5:0] sd_blk_cnt[VDNUM],
    output logic [VDNUM-1:0] sd_rd,
    output logic [VDNUM-1:0] sd_wr,
    input  logic [VDNUM-1:0] sd_ack,
    input  logic      [11:0] sd_buff_addr,
    input  logic       [7:0] sd_buff_dout,
    output logic       [7:0] sd_buff_din[VDNUM],
    input  logic             sd_buff_wr,

    // Keyboard, Mouse, Gamepads
    input  logic [10:0] ps2_key,
    input  logic [24:0] ps2_mouse,
    input  logic [15:0] ps2_mouse_ext,
    input  logic [31:0] joystick_0,
    input  logic [31:0] joystick_1,
    input  logic [31:0] joystick_2,
    input  logic [31:0] joystick_3,
    input  logic [15:0] joy_analog_0,
    input  logic [15:0] joy_analog_1,
    input  logic [15:0] joy_analog_2,
    input  logic [15:0] joy_analog_3,

    // Host RTC seed
    input  logic [64:0] rtc_hps,

    // External UART / MIDI + HPS Mode/Baud + Debug Byte Stream Hooks
    input  logic  [7:0] hps_uart_mode,
    input  logic [31:0] hps_uart_speed,
    input  logic        uart_rxd,
    output logic        uart_txd,
    input  logic        uart_cts,
    output logic        uart_rts,
    output logic        uart_dtr,
    input  logic        uart_dsr,

    output logic        dbg_com4_tx_valid,
    output logic  [7:0] dbg_com4_tx_byte,
    output logic [31:0] dbg_c0_pc,
    output logic        dbg_c0_retire,
    output logic [31:0] dbg_c1_pc,
    output logic        dbg_c1_retire,
    output logic        dbg_cpu1_reset,

    // 64-bit HPS DDR3 Port (clocked on clk_ddr = 100 MHz)
    input  logic        ddram_busy,
    output logic  [7:0] ddram_burstcnt,
    output logic [28:0] ddram_addr,
    input  logic [63:0] ddram_dout,
    input  logic        ddram_dout_ready,
    output logic        ddram_rd,
    output logic [63:0] ddram_din,
    output logic  [7:0] ddram_be,
    output logic        ddram_we,

    // Video output (clk_vid)
    output logic        ce_pixel,
    output logic  [7:0] vga_r,
    output logic  [7:0] vga_g,
    output logic  [7:0] vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_de,

    // Stereo 16-bit signed PCM output + CLK_AUDIO resampler hooks
    output logic [15:0] audio_l,
    output logic [15:0] audio_r,
    output logic [15:0] aud_wss_cur_l,
    output logic [15:0] aud_wss_cur_r,
    output logic  [3:0] aud_wss_rate_sel,
    output logic        aud_wss_sample_tog,
    output logic [15:0] aud_wss_spkr_mono,
    output logic [15:0] aud_spkr_pit_ext,
    output logic [15:0] aud_cdda_l,
    output logic [15:0] aud_cdda_r,

    // Front-panel status
    output logic        disk_activity,
    output logic  [7:0] blinkenlights
);

    wire _unused_ms_ext = |ps2_mouse_ext;

    typedef enum logic [2:0] {
        SDDR_IDLE    = 3'd0,
        SDDR_WRITE   = 3'd1,
        SDDR_VGA_RD  = 3'd2,
        SDDR_ENET_WR = 3'd3,
        SDDR_ENET_RD = 3'd4
    } sddr_owner_t;

    sddr_owner_t sddr_owner;
    logic  [7:0] sddr_beats_rem;
    logic        sys_ddr_cdc_idle;

    // -----------------------------------------------------------------------
    // 1. Smart ROM Download Router (Nub M10K via 4-Phase CDC vs 2 MB DDR3 Flash)
    // -----------------------------------------------------------------------
    logic        rom_starts_with_nub;
    logic        bootnub_req_tog;
    logic [13:0] bootnub_addr_hold;
    logic  [7:0] bootnub_din_hold;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic        bootnub_ack_meta;
    logic        bootnub_ack_sync;

    logic        bootnub_ack_tog;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic        bootnub_req_meta;
    logic        bootnub_req_sync;
    logic        bootnub_wr_cpu;
    logic [13:0] bootnub_addr_cpu;
    logic  [7:0] bootnub_din_cpu;

    logic        fl_dl_pend;
    logic [20:0] fl_dl_off;
    logic  [7:0] fl_dl_byte;
    logic        dl_draining;

    wire bootnub_cdc_busy = (bootnub_req_tog != bootnub_ack_sync);

    // Sync pwr_rst into clk_cpu for the bootnub CDC synchronizer (active during mach_rst)
    logic pwr_rst_sys_r;
    always_ff @(posedge clk_sys) begin
        pwr_rst_sys_r <= pwr_rst;
    end

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic pwr_rst_cpu_meta;
    logic pwr_rst_cpu_sync;
    always_ff @(posedge clk_cpu) begin
        pwr_rst_cpu_meta <= pwr_rst_sys_r;
        pwr_rst_cpu_sync <= pwr_rst_cpu_meta;
    end
    wire pwr_rst_cpu = pwr_rst_cpu_sync;

    always_ff @(posedge clk_cpu) begin
        bootnub_wr_cpu <= 1'b0;
        if (pwr_rst_cpu) begin
            bootnub_req_meta <= 1'b0;
            bootnub_req_sync <= 1'b0;
            bootnub_ack_tog  <= 1'b0;
            bootnub_addr_cpu <= 14'd0;
            bootnub_din_cpu  <= 8'd0;
        end else begin
            bootnub_req_meta <= bootnub_req_tog;
            bootnub_req_sync <= bootnub_req_meta;
            if (bootnub_req_sync != bootnub_ack_tog) begin
                bootnub_wr_cpu   <= 1'b1;
                bootnub_addr_cpu <= bootnub_addr_hold;
                bootnub_din_cpu  <= bootnub_din_hold;
                bootnub_ack_tog  <= bootnub_req_sync;
            end
        end
    end

    // Extend sd_ack by 2 cycles so final byte 511 sd_buff_wr (after ~io_enable clears sd_ack) is captured
    logic [VDNUM-1:0] sd_ack_d1, sd_ack_d2;
    always_ff @(posedge clk_sys) begin
        if (pwr_rst) begin
            sd_ack_d1 <= '0;
            sd_ack_d2 <= '0;
        end else begin
            sd_ack_d1 <= sd_ack;
            sd_ack_d2 <= sd_ack_d1;
        end
    end
    wire [VDNUM-1:0] sd_ack_eff = sd_ack | sd_ack_d1 | sd_ack_d2;

    // Warm-reset L2 dirty flush and live-download DDR3 drain sequencer
    typedef enum logic [2:0] {
        WR_IDLE    = 3'd0,
        WR_PAUSE   = 3'd1,
        WR_FLUSH   = 3'd2,
        WR_DRAIN   = 3'd3,
        WR_HOLD    = 3'd4,
        WR_RELEASE = 3'd5
    } wr_state_t;

    wr_state_t  wr_st;
    logic       wr_is_dl;
    logic       wr_warm_req;
    logic       wr_keep_mach_rst;
    logic [7:0] wr_cnt;
    logic       wr_pause_req;
    logic       wr_l2_flush_req;
    logic       wr_clr_magic;
    logic [2:0] booted_mem_sel;
    logic       ddr_freeze_req;
    logic       ddr_fifo_rst;
    logic       dl_hold_rst;
    logic       kbd_sys_reset;
    logic       darb_quiesced;

    typedef enum logic [1:0] {
        NV_IDLE    = 2'd0,
        NV_LOAD    = 2'd1,
        NV_DEFAULT = 2'd2,
        NV_SAVE    = 2'd3
    } nv_state_t;

    nv_state_t   nv_st;
    logic        nv_mounted;
    logic        nv_readonly;
    logic        nv_sd_rd;
    logic        nv_sd_wr;
    logic        nv_prev_mnt;
    logic        nv_prev_ack;
    logic        nv_prev_ack_eff;
    logic        nv_prev_save_btn;
    logic        nv_dirty;
    logic        nv_save_req;
    logic [25:0] nv_save_tmr;
    logic        nv_ld_all_ff;
    logic        nv_ld_all_00;
    logic        nv_ld_was_runtime;
    logic        nv_load_pend;
    logic        nv_pend_was_runtime;
    logic        nv_boot_hold;
    logic        nv_warm_rst_pulse;
    logic  [6:0] nv_def_idx;
    logic        nv_pad_zero_q;
    logic        rtc_cmos_dirty_stb;
    logic  [7:0] nv_rtc_rdata;

    wire nv_load_busy = (nv_st == NV_LOAD) || (nv_st == NV_DEFAULT);

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic       darb_quiesced_meta;
    logic       darb_quiesced_sys;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic       pause_quiesced_meta;
    logic       pause_quiesced_sys;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic       l2_flush_quiesced_meta;
    logic       l2_flush_quiesced_sys;
    logic       pause_quiesced_cpu;
    logic       l2_flush_quiesced_cpu;
    logic       cluster_l2_flush_done;

    wire cold_ddr_rst    = rst && !ioctl_download && !dl_draining;
    wire sys_ddr_rst     = cold_ddr_rst | ddr_fifo_rst;
    wire cpu_ddr_rst_src = rst | ddr_fifo_rst;
    wire fl_dl_can_issue = (wr_st == WR_IDLE) && (rst || dl_hold_rst) && !sys_ddr_rst;

    always_ff @(posedge clk_sys) begin
        if (pwr_rst) begin
            bootnub_req_tog   <= 1'b0;
            bootnub_ack_meta  <= 1'b0;
            bootnub_ack_sync  <= 1'b0;
            bootnub_addr_hold <= 14'd0;
            bootnub_din_hold  <= 8'd0;
            dl_draining       <= 1'b0;
        end else begin
            bootnub_ack_meta <= bootnub_ack_tog;
            bootnub_ack_sync <= bootnub_ack_meta;

            if (ioctl_download) begin
                dl_draining <= 1'b1;
            end else if (!fl_dl_pend && !bootnub_cdc_busy && (sddr_owner == SDDR_IDLE) && sys_ddr_cdc_idle) begin
                dl_draining <= 1'b0;
            end
        end

        if ((rst || ddr_fifo_rst) && !ioctl_download && !dl_draining) begin
            rom_starts_with_nub <= 1'b0;
            fl_dl_pend          <= 1'b0;
            fl_dl_off           <= 21'd0;
            fl_dl_byte          <= 8'h00;
        end else begin
            if (ioctl_download && ioctl_wr) begin
                logic is_nub_file;
                if (ioctl_addr == 27'd0) begin
                    is_nub_file = (ioctl_index == 16'd2) || (ioctl_dout == 8'hFF);
                    rom_starts_with_nub <= is_nub_file;
                end else begin
                    is_nub_file = (ioctl_index == 16'd2) || rom_starts_with_nub;
                end

                if (is_nub_file && ioctl_addr < 27'h000_4000) begin
                    bootnub_req_tog   <= ~bootnub_req_tog;
                    bootnub_addr_hold <= ioctl_addr[13:0];
                    bootnub_din_hold  <= ioctl_dout;
                end else begin
                    // Route to 2 MB DDR3 Main Flash (subtract 0x4000 if combined nub+main file)
                    fl_dl_pend <= 1'b1;
                    fl_dl_off  <= is_nub_file ? (ioctl_addr[20:0] - 21'h00_4000) : ioctl_addr[20:0];
                    fl_dl_byte <= ioctl_dout;
                end
            end else if (fl_dl_pend && (sddr_owner == SDDR_IDLE) && fl_dl_can_issue) begin
                fl_dl_pend <= 1'b0;
            end
        end
    end

    assign ioctl_wait = bootnub_cdc_busy || fl_dl_pend ||
                        (ioctl_download && ((sddr_owner != SDDR_IDLE) || (wr_st != WR_IDLE) || (!rst && !dl_hold_rst)));

    wire warm_trig = warm_rst | kbd_sys_reset | nv_warm_rst_pulse;
    wire mach_rst  = rst | dl_hold_rst | nv_boot_hold |
                     (wr_st == WR_HOLD) | (wr_st == WR_RELEASE) |
                     ((wr_st == WR_DRAIN) && wr_keep_mach_rst) |
                     (wr_keep_mach_rst && wr_warm_req);
    assign mach_rst_out = mach_rst;

    always_ff @(posedge clk_sys) begin
        if (pwr_rst) begin
            darb_quiesced_meta     <= 1'b0;
            darb_quiesced_sys      <= 1'b0;
            pause_quiesced_meta    <= 1'b0;
            pause_quiesced_sys     <= 1'b0;
            l2_flush_quiesced_meta <= 1'b0;
            l2_flush_quiesced_sys  <= 1'b0;
        end else begin
            darb_quiesced_meta     <= darb_quiesced;
            darb_quiesced_sys      <= darb_quiesced_meta;
            pause_quiesced_meta    <= pause_quiesced_cpu;
            pause_quiesced_sys     <= pause_quiesced_meta;
            l2_flush_quiesced_meta <= l2_flush_quiesced_cpu;
            l2_flush_quiesced_sys  <= l2_flush_quiesced_meta;
        end
    end

    always_ff @(posedge clk_sys) begin
        if (rst) begin
            wr_st            <= WR_IDLE;
            wr_is_dl         <= 1'b0;
            wr_warm_req      <= 1'b0;
            wr_keep_mach_rst <= 1'b0;
            wr_cnt           <= 8'd0;
            wr_pause_req     <= 1'b0;
            wr_l2_flush_req  <= 1'b0;
            wr_clr_magic     <= 1'b0;
            booted_mem_sel   <= cfg_mem_sel;
            ddr_freeze_req   <= 1'b0;
            ddr_fifo_rst     <= 1'b0;
            if (pwr_rst)
                dl_hold_rst  <= 1'b0;
            else if (ioctl_download || dl_draining)
                dl_hold_rst  <= 1'b1;
            else
                dl_hold_rst  <= 1'b0;
        end else begin
            unique case (wr_st)
                WR_IDLE: begin
                    ddr_freeze_req  <= 1'b0;
                    ddr_fifo_rst    <= 1'b0;
                    wr_pause_req    <= 1'b0;
                    wr_l2_flush_req <= 1'b0;
                    wr_cnt          <= 8'd0;

                    if (dl_hold_rst) begin
                        if (warm_trig)
                            wr_warm_req <= 1'b1;
                        if (!ioctl_download && !dl_draining) begin
                            dl_hold_rst <= 1'b0;
                            if (wr_warm_req || warm_trig) begin
                                wr_st            <= WR_DRAIN;
                                wr_is_dl         <= 1'b0;
                                wr_warm_req      <= 1'b1;
                                wr_keep_mach_rst <= 1'b1;
                                ddr_freeze_req   <= 1'b1;
                            end else begin
                                wr_keep_mach_rst <= 1'b0;
                            end
                        end
                    end else if (ioctl_download) begin
                        wr_st            <= WR_DRAIN;
                        wr_is_dl         <= 1'b1;
                        wr_keep_mach_rst <= mach_rst;
                        ddr_freeze_req   <= 1'b1;
                        if (warm_trig)
                            wr_warm_req <= 1'b1;
                    end else if (wr_warm_req || warm_trig) begin
                        wr_is_dl         <= 1'b0;
                        wr_warm_req      <= 1'b1;
                        wr_keep_mach_rst <= mach_rst;
                        if (mach_rst) begin
                            wr_st          <= WR_DRAIN;
                            ddr_freeze_req <= 1'b1;
                        end else begin
                            wr_st        <= WR_PAUSE;
                            wr_pause_req <= 1'b1;
                            wr_clr_magic <= (cfg_mem_sel != booted_mem_sel);
                        end
                    end else begin
                        wr_keep_mach_rst <= 1'b0;
                    end
                end

                WR_PAUSE: begin
                    if (warm_trig)
                        wr_warm_req <= 1'b1;
                    if (ioctl_download) begin
                        wr_is_dl       <= 1'b1;
                        wr_warm_req    <= 1'b1;
                        wr_pause_req   <= 1'b0;
                        wr_cnt         <= 8'd0;
                        ddr_freeze_req <= 1'b1;
                        wr_st          <= WR_DRAIN;
                    end else if ((pause_quiesced_sys || (wr_cnt == 8'd31)) && !l2_flush_quiesced_sys) begin
                        wr_cnt          <= 8'd0;
                        wr_l2_flush_req <= 1'b1;
                        wr_st           <= WR_FLUSH;
                    end else if (wr_cnt < 8'd31) begin
                        wr_cnt <= wr_cnt + 8'd1;
                    end
                end

                WR_FLUSH: begin
                    if (warm_trig)
                        wr_warm_req <= 1'b1;
                    if (!wr_is_dl && ioctl_download) begin
                        wr_is_dl    <= 1'b1;
                        wr_warm_req <= 1'b1;
                    end
                    if (l2_flush_quiesced_sys) begin
                        wr_l2_flush_req <= 1'b0;
                        wr_pause_req    <= 1'b0;
                        wr_clr_magic    <= 1'b0;
                        if (wr_clr_magic)
                            booted_mem_sel <= cfg_mem_sel;
                        ddr_freeze_req  <= 1'b1;
                        wr_st           <= WR_DRAIN;
                    end
                end

                WR_DRAIN: begin
                    if (warm_trig)
                        wr_warm_req <= 1'b1;
                    if (!wr_is_dl && ioctl_download) begin
                        wr_is_dl    <= 1'b1;
                        wr_warm_req <= 1'b1;
                    end
                    if (darb_quiesced_sys) begin
                        wr_st        <= WR_HOLD;
                        wr_cnt       <= 8'd0;
                        ddr_fifo_rst <= 1'b1;
                        if (wr_is_dl || ioctl_download)
                            dl_hold_rst <= 1'b1;
                    end
                end

                WR_HOLD: begin
                    if (warm_trig)
                        wr_warm_req <= 1'b1;

                    if (!wr_is_dl && ioctl_download) begin
                        dl_hold_rst <= 1'b1;
                        wr_is_dl    <= 1'b1;
                        wr_warm_req <= 1'b1;
                    end else if (wr_is_dl && !ioctl_download && !dl_draining) begin
                        wr_is_dl    <= 1'b0;
                        wr_warm_req <= 1'b1;
                    end

                    if (wr_is_dl && (ioctl_download || dl_draining)) begin
                        if (wr_cnt < 8'd7) begin
                            wr_cnt <= wr_cnt + 8'd1;
                        end else begin
                            wr_st          <= WR_RELEASE;
                            wr_cnt         <= 8'd0;
                            ddr_fifo_rst   <= 1'b0;
                            ddr_freeze_req <= 1'b0;
                        end
                    end else begin
                        if (wr_cnt < 8'd128)
                            wr_cnt <= wr_cnt + 8'd1;
                        if ((wr_cnt == 8'd128) && !warm_rst && !warm_trig &&
                            (|sd_ack_eff == 1'b0) && !nv_load_busy && !nv_load_pend && !ioctl_download) begin
                            wr_st          <= WR_RELEASE;
                            wr_warm_req    <= 1'b0;
                            wr_cnt         <= 8'd0;
                            ddr_fifo_rst   <= 1'b0;
                            ddr_freeze_req <= 1'b0;
                        end
                    end
                end

                WR_RELEASE: begin
                    if (warm_trig)
                        wr_warm_req <= 1'b1;
                    if (ioctl_download)
                        dl_hold_rst <= 1'b1;

                    if (darb_quiesced_sys) begin
                        wr_cnt <= 8'd0;
                    end else if (wr_cnt < 8'd6) begin
                        wr_cnt <= wr_cnt + 8'd1;
                    end else begin
                        wr_st    <= WR_IDLE;
                        wr_is_dl <= 1'b0;
                        wr_cnt   <= 8'd0;
                        if (!wr_warm_req && !warm_trig)
                            wr_keep_mach_rst <= 1'b0;
                        else
                            wr_keep_mach_rst <= 1'b1;
                    end
                end

                default: wr_st <= WR_IDLE;
            endcase
        end
    end

    // Synchronize DDR resets into clk_ddr (100 MHz)
    logic cold_ddr_rst_r;
    logic sys_ddr_rst_r;
    logic cpu_ddr_rst_r;
    always_ff @(posedge clk_sys) begin
        cold_ddr_rst_r <= cold_ddr_rst;
        sys_ddr_rst_r  <= sys_ddr_rst;
        cpu_ddr_rst_r  <= cpu_ddr_rst_src;
    end

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic cold_ddr_rst_meta;
    logic cold_ddr_rst_sync;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic rst_ddr_meta;
    logic rst_ddr_sync;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic rst_cpu_ddr_meta;
    logic rst_cpu_ddr_sync;
    always_ff @(posedge clk_ddr) begin
        cold_ddr_rst_meta <= cold_ddr_rst_r;
        cold_ddr_rst_sync <= cold_ddr_rst_meta;
        rst_ddr_meta      <= sys_ddr_rst_r;
        rst_ddr_sync      <= rst_ddr_meta;
        rst_cpu_ddr_meta  <= cpu_ddr_rst_r;
        rst_cpu_ddr_sync  <= rst_cpu_ddr_meta;
    end
    wire rst_ddr     = rst_ddr_sync;
    wire rst_cpu_ddr = rst_cpu_ddr_sync;

    // -----------------------------------------------------------------------
    // 2. Exact 8.25 MHz PowerPC 60x Timebase / Decrementer NCO Strobe (clk_sys)
    //    & clk_sys -> clk_cpu Timebase, IRQ & Reset Synchronizer
    // -----------------------------------------------------------------------
    localparam logic [31:0] TB_HZ = 32'd8_250_000;
    logic [31:0] tb_nco;
    logic        tb_tick_sys;

    always_ff @(posedge clk_sys) begin
        if (mach_rst) begin
            tb_nco      <= 32'd0;
            tb_tick_sys <= 1'b0;
        end else if (tb_nco + TB_HZ >= CLK_SYS_HZ) begin
            tb_nco      <= tb_nco + TB_HZ - CLK_SYS_HZ;
            tb_tick_sys <= 1'b1;
        end else begin
            tb_nco      <= tb_nco + TB_HZ;
            tb_tick_sys <= 1'b0;
        end
    end

    // -----------------------------------------------------------------------
    // 3. Interconnect Wires (clk_sys & clk_cpu domains)
    // -----------------------------------------------------------------------
    logic [31:0] irq_sources;
    logic [31:0] irq_sources_cpu;
    logic        rst_cpu;
    logic        tb_tick_cpu;
    logic        isa_blink_we;
    logic  [7:0] isa_blink_wdata;

    bebox_tb_irq_cdc u_tb_irq_cdc (
        .clk_sys         (clk_sys),
        .rst_sys         (mach_rst),
        .tb_tick_sys     (tb_tick_sys),
        .irq_sources_sys (irq_sources),
        .clk_cpu         (clk_cpu),
        .rst_cpu         (rst_cpu),
        .tb_tick_cpu     (tb_tick_cpu),
        .irq_sources_cpu (irq_sources_cpu)
    );

    // PCI Bus 0 & DMA Wires (clk_sys domain)
    logic        dma_req, dma_we, dma_ack, dma_rvalid;
    logic [31:0] dma_pci_addr, dma_wdata_be, dma_rdata_be;
    logic  [3:0] dma_be;

    logic        pci_cfg_req, pci_cfg_we, pci_cfg_ack;
    logic  [4:0] pci_cfg_dev;
    logic  [2:0] pci_cfg_func;
    logic  [7:0] pci_cfg_reg;
    logic  [3:0] pci_cfg_be;
    logic [31:0] pci_cfg_wdata, pci_cfg_rdata;

    logic        pci_io_req, pci_io_we, pci_io_ack;
    logic [31:0] pci_io_addr, pci_io_wdata, pci_io_rdata;
    logic  [3:0] pci_io_be;

    logic        pci_mem_req, pci_mem_we, pci_mem_ack, pci_mem_rvalid;
    logic [31:0] pci_mem_addr;
    logic  [7:0] pci_mem_be;
    logic [63:0] pci_mem_wdata, pci_mem_rdata;

    logic        pci_iack_req, pci_iack_ack;
    logic  [7:0] pci_iack_vec;

    // CPU Cluster <-> CDC Bridge Wires (clk_cpu domain)
    logic        cpu_dma_req, cpu_dma_we, cpu_dma_ack, cpu_dma_rvalid;
    logic [31:0] cpu_dma_pci_addr, cpu_dma_wdata_be, cpu_dma_rdata_be;
    logic  [3:0] cpu_dma_be;

    logic        cpu_pci_cfg_req, cpu_pci_cfg_we, cpu_pci_cfg_ack;
    logic  [4:0] cpu_pci_cfg_dev;
    logic  [2:0] cpu_pci_cfg_func;
    logic  [7:0] cpu_pci_cfg_reg;
    logic  [3:0] cpu_pci_cfg_be;
    logic [31:0] cpu_pci_cfg_wdata, cpu_pci_cfg_rdata;

    logic        cpu_pci_io_req, cpu_pci_io_we, cpu_pci_io_ack;
    logic [31:0] cpu_pci_io_addr, cpu_pci_io_wdata, cpu_pci_io_rdata;
    logic  [3:0] cpu_pci_io_be;

    logic        cpu_pci_mem_req, cpu_pci_mem_we, cpu_pci_mem_ack, cpu_pci_mem_rvalid;
    logic [31:0] cpu_pci_mem_addr;
    logic  [7:0] cpu_pci_mem_be;
    logic [63:0] cpu_pci_mem_wdata, cpu_pci_mem_rdata;

    logic        cpu_pci_iack_req, cpu_pci_iack_ack;
    logic  [7:0] cpu_pci_iack_vec;

    logic        cluster_pause_ack;
    logic        cluster_pci_sync_drain;
    logic        cdc_pci_posted_empty;
    logic        cdc_pci_idle;
    logic        cdc_dma_idle;
    logic        cdc_cpu_ddr_idle;

    assign cpu_pause_ack = cluster_pause_ack && cdc_pci_idle && cdc_dma_idle && cdc_cpu_ddr_idle;

    always_ff @(posedge clk_cpu) begin
        if (rst_cpu) begin
            pause_quiesced_cpu    <= 1'b0;
            l2_flush_quiesced_cpu <= 1'b0;
        end else begin
            pause_quiesced_cpu    <= cpu_pause_ack;
            l2_flush_quiesced_cpu <= cluster_l2_flush_done && cdc_cpu_ddr_idle;
        end
    end

    // DDR3 Client Wires: CPU Cluster (clk_cpu) vs SVGA/Flash-DL/Enet (clk_sys)
    logic        cpu_ddr_busy, cpu_ddr_rd, cpu_ddr_we, cpu_ddr_rvalid;
    logic  [7:0] cpu_ddr_burstcnt, cpu_ddr_be;
    logic [28:0] cpu_ddr_addr;
    logic [63:0] cpu_ddr_wdata, cpu_ddr_rdata;

    logic        sys_ddr_busy, sys_ddr_rd, sys_ddr_we, sys_ddr_rvalid;
    logic  [7:0] sys_ddr_burstcnt, sys_ddr_be;
    logic [28:0] sys_ddr_addr;
    logic [63:0] sys_ddr_wdata, sys_ddr_rdata;

    logic        vga_ddr_busy, vga_ddr_rd, vga_ddr_we, vga_ddr_rvalid;
    logic  [7:0] vga_ddr_burstcnt, vga_ddr_be;
    logic [18:0] vga_ddr_waddr;
    logic [63:0] vga_ddr_wdata, vga_ddr_rdata;

    logic        scan_ddr_busy, scan_ddr_rd, scan_ddr_rvalid;
    logic  [7:0] scan_ddr_burstcnt;
    logic [18:0] scan_ddr_waddr;
    logic [63:0] scan_ddr_rdata;

    logic [31:0] dbg_c0_msr_u, dbg_c0_insn_u, dbg_c1_msr_u, dbg_c1_insn_u;
    logic  [7:0] cluster_blink_u;

    // -----------------------------------------------------------------------
    // 4. Dual-CPU PowerPC 603e + MPC105 + 128KB Coherent L2 + Flash + Glue (clk_cpu)
    // -----------------------------------------------------------------------
    bebox_cpu_cluster #(
        .CACHE_WAYS (CACHE_WAYS),
        .L2_LOG2    (L2_LOG2),
        .SHARED_FPU (SHARED_FPU)
    ) u_cluster (
        .clk                (clk_cpu),
        .rst                (rst_cpu),
        .cfg_is_603e        (cfg_cpu_603e),
        .cfg_mem_sel        (cfg_mem_sel),
        .tb_tick            (tb_tick_cpu),
        .bootnub_wr         (bootnub_wr_cpu),
        .bootnub_addr       (bootnub_addr_cpu),
        .bootnub_din        (bootnub_din_cpu),
        .irq_sources        (irq_sources_cpu),
        .isa_blink_we       (1'b0),
        .isa_blink_wdata    (8'h00),
        .blinkenlights      (cluster_blink_u),
        .dma_req            (cpu_dma_req),
        .dma_we             (cpu_dma_we),
        .dma_pci_addr       (cpu_dma_pci_addr),
        .dma_be             (cpu_dma_be),
        .dma_wdata_be       (cpu_dma_wdata_be),
        .dma_ack            (cpu_dma_ack),
        .dma_rvalid         (cpu_dma_rvalid),
        .dma_rdata_be       (cpu_dma_rdata_be),
        .pci_cfg_req        (cpu_pci_cfg_req),
        .pci_cfg_we         (cpu_pci_cfg_we),
        .pci_cfg_dev        (cpu_pci_cfg_dev),
        .pci_cfg_func       (cpu_pci_cfg_func),
        .pci_cfg_reg        (cpu_pci_cfg_reg),
        .pci_cfg_be         (cpu_pci_cfg_be),
        .pci_cfg_wdata      (cpu_pci_cfg_wdata),
        .pci_cfg_rdata      (cpu_pci_cfg_rdata),
        .pci_cfg_ack        (cpu_pci_cfg_ack),
        .pci_io_req         (cpu_pci_io_req),
        .pci_io_we          (cpu_pci_io_we),
        .pci_io_addr        (cpu_pci_io_addr),
        .pci_io_be          (cpu_pci_io_be),
        .pci_io_wdata       (cpu_pci_io_wdata),
        .pci_io_rdata       (cpu_pci_io_rdata),
        .pci_io_ack         (cpu_pci_io_ack),
        .pci_mem_req        (cpu_pci_mem_req),
        .pci_mem_we         (cpu_pci_mem_we),
        .pci_mem_addr       (cpu_pci_mem_addr),
        .pci_mem_be         (cpu_pci_mem_be),
        .pci_mem_wdata      (cpu_pci_mem_wdata),
        .pci_mem_rdata      (cpu_pci_mem_rdata),
        .pci_mem_ack        (cpu_pci_mem_ack),
        .pci_mem_rvalid     (cpu_pci_mem_rvalid),
        .pci_iack_req       (cpu_pci_iack_req),
        .pci_iack_vec       (cpu_pci_iack_vec),
        .pci_iack_ack       (cpu_pci_iack_ack),
        .ddram_busy         (cpu_ddr_busy),
        .ddram_rd           (cpu_ddr_rd),
        .ddram_we           (cpu_ddr_we),
        .ddram_burstcnt     (cpu_ddr_burstcnt),
        .ddram_addr         (cpu_ddr_addr),
        .ddram_be           (cpu_ddr_be),
        .ddram_wdata        (cpu_ddr_wdata),
        .ddram_rvalid       (cpu_ddr_rvalid),
        .ddram_rdata        (cpu_ddr_rdata),
        .dbg_c0_pc          (dbg_c0_pc),
        .dbg_c0_msr         (dbg_c0_msr_u),
        .dbg_c0_retire      (dbg_c0_retire),
        .dbg_c0_insn        (dbg_c0_insn_u),
        .dbg_c1_pc          (dbg_c1_pc),
        .dbg_c1_msr         (dbg_c1_msr_u),
        .dbg_c1_retire      (dbg_c1_retire),
        .dbg_c1_insn        (dbg_c1_insn_u),
        .dbg_cpu1_reset     (dbg_cpu1_reset),
        .cfg_speed_sel            (cfg_cpu_speed),
        .pause_req_async          (cpu_pause_req | wr_pause_req),
        .pause_ack                (cluster_pause_ack),
        .pci_sync_drain_req       (cluster_pci_sync_drain),
        .pci_posted_empty         (cdc_pci_posted_empty),
        .l2_flush_req_async       (wr_l2_flush_req),
        .l2_flush_clr_magic_async (wr_clr_magic),
        .l2_flush_done            (cluster_l2_flush_done)
    );

    bebox_cpu_to_pci_cdc #(.POSTED_MEM_WR(1'b1)) u_cpu_to_pci_cdc (
        .clk_cpu            (clk_cpu),
        .rst_cpu            (rst_cpu),
        .clk_sys            (clk_sys),
        .rst_sys            (mach_rst),
        .cpu_sync_drain_req (cluster_pci_sync_drain),
        .cpu_posted_empty   (cdc_pci_posted_empty),
        .cpu_pci_idle       (cdc_pci_idle),
        .cpu_pci_cfg_req    (cpu_pci_cfg_req),
        .cpu_pci_cfg_we     (cpu_pci_cfg_we),
        .cpu_pci_cfg_dev    (cpu_pci_cfg_dev),
        .cpu_pci_cfg_func   (cpu_pci_cfg_func),
        .cpu_pci_cfg_reg    (cpu_pci_cfg_reg),
        .cpu_pci_cfg_be     (cpu_pci_cfg_be),
        .cpu_pci_cfg_wdata  (cpu_pci_cfg_wdata),
        .cpu_pci_cfg_rdata  (cpu_pci_cfg_rdata),
        .cpu_pci_cfg_ack    (cpu_pci_cfg_ack),
        .cpu_pci_io_req     (cpu_pci_io_req),
        .cpu_pci_io_we      (cpu_pci_io_we),
        .cpu_pci_io_addr    (cpu_pci_io_addr),
        .cpu_pci_io_be      (cpu_pci_io_be),
        .cpu_pci_io_wdata   (cpu_pci_io_wdata),
        .cpu_pci_io_rdata   (cpu_pci_io_rdata),
        .cpu_pci_io_ack     (cpu_pci_io_ack),
        .cpu_pci_mem_req    (cpu_pci_mem_req),
        .cpu_pci_mem_we     (cpu_pci_mem_we),
        .cpu_pci_mem_addr   (cpu_pci_mem_addr),
        .cpu_pci_mem_be     (cpu_pci_mem_be),
        .cpu_pci_mem_wdata  (cpu_pci_mem_wdata),
        .cpu_pci_mem_rdata  (cpu_pci_mem_rdata),
        .cpu_pci_mem_ack    (cpu_pci_mem_ack),
        .cpu_pci_mem_rvalid (cpu_pci_mem_rvalid),
        .cpu_pci_iack_req   (cpu_pci_iack_req),
        .cpu_pci_iack_vec   (cpu_pci_iack_vec),
        .cpu_pci_iack_ack   (cpu_pci_iack_ack),
        .sys_pci_cfg_req    (pci_cfg_req),
        .sys_pci_cfg_we     (pci_cfg_we),
        .sys_pci_cfg_dev    (pci_cfg_dev),
        .sys_pci_cfg_func   (pci_cfg_func),
        .sys_pci_cfg_reg    (pci_cfg_reg),
        .sys_pci_cfg_be     (pci_cfg_be),
        .sys_pci_cfg_wdata  (pci_cfg_wdata),
        .sys_pci_cfg_rdata  (pci_cfg_rdata),
        .sys_pci_cfg_ack    (pci_cfg_ack),
        .sys_pci_io_req     (pci_io_req),
        .sys_pci_io_we      (pci_io_we),
        .sys_pci_io_addr    (pci_io_addr),
        .sys_pci_io_be      (pci_io_be),
        .sys_pci_io_wdata   (pci_io_wdata),
        .sys_pci_io_rdata   (pci_io_rdata),
        .sys_pci_io_ack     (pci_io_ack),
        .sys_pci_mem_req    (pci_mem_req),
        .sys_pci_mem_we     (pci_mem_we),
        .sys_pci_mem_addr   (pci_mem_addr),
        .sys_pci_mem_be     (pci_mem_be),
        .sys_pci_mem_wdata  (pci_mem_wdata),
        .sys_pci_mem_rdata  (pci_mem_rdata),
        .sys_pci_mem_ack    (pci_mem_ack),
        .sys_pci_mem_rvalid (pci_mem_rvalid),
        .sys_pci_iack_req   (pci_iack_req),
        .sys_pci_iack_vec   (pci_iack_vec),
        .sys_pci_iack_ack   (pci_iack_ack)
    );

    bebox_dma_to_cpu_cdc u_dma_to_cpu_cdc (
        .clk_sys          (clk_sys),
        .rst_sys          (mach_rst),
        .clk_cpu          (clk_cpu),
        .rst_cpu          (rst_cpu),
        .dma_cdc_idle     (cdc_dma_idle),
        .sys_dma_req      (dma_req),
        .sys_dma_we       (dma_we),
        .sys_dma_pci_addr (dma_pci_addr),
        .sys_dma_be       (dma_be),
        .sys_dma_wdata_be (dma_wdata_be),
        .sys_dma_ack      (dma_ack),
        .sys_dma_rvalid   (dma_rvalid),
        .sys_dma_rdata_be (dma_rdata_be),
        .cpu_dma_req      (cpu_dma_req),
        .cpu_dma_we       (cpu_dma_we),
        .cpu_dma_pci_addr (cpu_dma_pci_addr),
        .cpu_dma_be       (cpu_dma_be),
        .cpu_dma_wdata_be (cpu_dma_wdata_be),
        .cpu_dma_ack      (cpu_dma_ack),
        .cpu_dma_rvalid   (cpu_dma_rvalid),
        .cpu_dma_rdata_be (cpu_dma_rdata_be)
    );

    // -----------------------------------------------------------------------
    // 5. PCI Bus 0 Fabric + Devices (82378ZB, NCR 53C810, CL-GD5434, DEC 21040)
    // -----------------------------------------------------------------------
    logic        sio_cfg_req, sio_cfg_ack, sio_bm_req, sio_bm_we, sio_bm_ack, sio_bm_rvalid;
    logic [31:0] sio_cfg_rdata, sio_bm_addr, sio_bm_wdata_be, sio_bm_rdata_be;
    logic  [3:0] sio_bm_be;

    logic        scsi_cfg_req, scsi_cfg_ack, scsi_io_en, scsi_mem_en;
    logic [31:0] scsi_cfg_rdata, scsi_reg_wdata, scsi_reg_rdata;
    logic [31:8] scsi_io_base, scsi_mem_base;
    logic        scsi_reg_cs, scsi_reg_we;
    logic  [6:0] scsi_reg_addr;
    logic  [3:0] scsi_reg_be;
    logic        scsi_bm_req, scsi_bm_we, scsi_bm_ack, scsi_bm_rvalid;
    logic [31:0] scsi_bm_addr, scsi_bm_wdata_be, scsi_bm_rdata_be;
    logic  [3:0] scsi_bm_be;

    logic        vga_cfg_req, vga_cfg_ack, vga_io_en, vga_mem_en;
    logic [31:0] vga_cfg_rdata;
    logic [31:22]vga_lfb_base_hi;
    logic        vga_mem_req, vga_mem_legacy, vga_mem_we, vga_mem_ack, vga_mem_rvalid;
    logic [21:0] vga_mem_offset;
    logic  [7:0] vga_mem_be;
    logic [63:0] vga_mem_wdata, vga_mem_rdata;

    logic        enet_cfg_req, enet_cfg_ack, enet_io_en, enet_mem_en;
    logic [31:0] enet_cfg_rdata, enet_reg_wdata, enet_reg_rdata;
    logic [31:7] enet_io_base, enet_mem_base;
    logic        enet_reg_cs, enet_reg_we;
    logic  [6:0] enet_reg_addr;
    logic  [3:0] enet_reg_be;
    logic        enet_bm_req, enet_bm_we, enet_bm_ack, enet_bm_rvalid;
    logic [31:0] enet_bm_addr, enet_bm_wdata_be, enet_bm_rdata_be;
    logic  [3:0] enet_bm_be;

    logic        isa_cs, isa_we, isa_is_16b;
    logic [15:0] isa_port, isa_wdata, isa_rdata;

    pci_fabric u_pci (
        .clk              (clk_sys),
        .rst              (mach_rst),
        .pci_cfg_req      (pci_cfg_req),
        .pci_cfg_we       (pci_cfg_we),
        .pci_cfg_dev      (pci_cfg_dev),
        .pci_cfg_func     (pci_cfg_func),
        .pci_cfg_reg      (pci_cfg_reg),
        .pci_cfg_be       (pci_cfg_be),
        .pci_cfg_wdata    (pci_cfg_wdata),
        .pci_cfg_rdata    (pci_cfg_rdata),
        .pci_cfg_ack      (pci_cfg_ack),
        .pci_io_req       (pci_io_req),
        .pci_io_we        (pci_io_we),
        .pci_io_addr      (pci_io_addr),
        .pci_io_be        (pci_io_be),
        .pci_io_wdata     (pci_io_wdata),
        .pci_io_rdata     (pci_io_rdata),
        .pci_io_ack       (pci_io_ack),
        .pci_mem_req      (pci_mem_req),
        .pci_mem_we       (pci_mem_we),
        .pci_mem_addr     (pci_mem_addr),
        .pci_mem_be       (pci_mem_be),
        .pci_mem_wdata    (pci_mem_wdata),
        .pci_mem_rdata    (pci_mem_rdata),
        .pci_mem_ack      (pci_mem_ack),
        .pci_mem_rvalid   (pci_mem_rvalid),
        .dma_req          (dma_req),
        .dma_we           (dma_we),
        .dma_pci_addr     (dma_pci_addr),
        .dma_be           (dma_be),
        .dma_wdata_be     (dma_wdata_be),
        .dma_ack          (dma_ack),
        .dma_rvalid       (dma_rvalid),
        .dma_rdata_be     (dma_rdata_be),
        .sio_cfg_req      (sio_cfg_req),
        .sio_cfg_rdata    (sio_cfg_rdata),
        .sio_cfg_ack      (sio_cfg_ack),
        .sio_bm_req       (sio_bm_req),
        .sio_bm_we        (sio_bm_we),
        .sio_bm_addr      (sio_bm_addr),
        .sio_bm_be        (sio_bm_be),
        .sio_bm_wdata_be  (sio_bm_wdata_be),
        .sio_bm_ack       (sio_bm_ack),
        .sio_bm_rvalid    (sio_bm_rvalid),
        .sio_bm_rdata_be  (sio_bm_rdata_be),
        .scsi_cfg_req     (scsi_cfg_req),
        .scsi_cfg_rdata   (scsi_cfg_rdata),
        .scsi_cfg_ack     (scsi_cfg_ack),
        .scsi_io_en       (scsi_io_en),
        .scsi_mem_en      (scsi_mem_en),
        .scsi_io_base     (scsi_io_base),
        .scsi_mem_base    (scsi_mem_base),
        .scsi_reg_cs      (scsi_reg_cs),
        .scsi_reg_we      (scsi_reg_we),
        .scsi_reg_addr    (scsi_reg_addr),
        .scsi_reg_be      (scsi_reg_be),
        .scsi_reg_wdata   (scsi_reg_wdata),
        .scsi_reg_rdata   (scsi_reg_rdata),
        .scsi_bm_req      (scsi_bm_req),
        .scsi_bm_we       (scsi_bm_we),
        .scsi_bm_addr     (scsi_bm_addr),
        .scsi_bm_be       (scsi_bm_be),
        .scsi_bm_wdata_be (scsi_bm_wdata_be),
        .scsi_bm_ack      (scsi_bm_ack),
        .scsi_bm_rvalid   (scsi_bm_rvalid),
        .scsi_bm_rdata_be (scsi_bm_rdata_be),
        .vga_cfg_req      (vga_cfg_req),
        .vga_cfg_rdata    (vga_cfg_rdata),
        .vga_cfg_ack      (vga_cfg_ack),
        .vga_io_en        (vga_io_en),
        .vga_mem_en       (vga_mem_en),
        .vga_lfb_base_hi  (vga_lfb_base_hi),
        .vga_mem_req      (vga_mem_req),
        .vga_mem_legacy   (vga_mem_legacy),
        .vga_mem_we       (vga_mem_we),
        .vga_mem_offset   (vga_mem_offset),
        .vga_mem_be       (vga_mem_be),
        .vga_mem_wdata    (vga_mem_wdata),
        .vga_mem_ack      (vga_mem_ack),
        .vga_mem_rvalid   (vga_mem_rvalid),
        .vga_mem_rdata    (vga_mem_rdata),
        .enet_en          (cfg_enet_en),
        .enet_cfg_req     (enet_cfg_req),
        .enet_cfg_rdata   (enet_cfg_rdata),
        .enet_cfg_ack     (enet_cfg_ack),
        .enet_io_en       (enet_io_en),
        .enet_mem_en      (enet_mem_en),
        .enet_io_base     (enet_io_base),
        .enet_mem_base    (enet_mem_base),
        .enet_reg_cs      (enet_reg_cs),
        .enet_reg_we      (enet_reg_we),
        .enet_reg_addr    (enet_reg_addr),
        .enet_reg_be      (enet_reg_be),
        .enet_reg_wdata   (enet_reg_wdata),
        .enet_reg_rdata   (enet_reg_rdata),
        .enet_bm_req      (enet_bm_req),
        .enet_bm_we       (enet_bm_we),
        .enet_bm_addr     (enet_bm_addr),
        .enet_bm_be       (enet_bm_be),
        .enet_bm_wdata_be (enet_bm_wdata_be),
        .enet_bm_ack      (enet_bm_ack),
        .enet_bm_rvalid   (enet_bm_rvalid),
        .enet_bm_rdata_be (enet_bm_rdata_be),
        .isa_cs           (isa_cs),
        .isa_we           (isa_we),
        .isa_port         (isa_port),
        .isa_is_16b       (isa_is_16b),
        .isa_wdata        (isa_wdata),
        .isa_rdata        (isa_rdata)
    );

    // -----------------------------------------------------------------------
    // 6. PCI & ISA Peripherals Instantiation
    // -----------------------------------------------------------------------
    logic        irq_com1, irq_com2, irq_com3, irq_com4, irq_midi1, irq_midi2;
    logic        irq_scsi, irq_vga, irq_enet, irq_sound, irq_kbd, irq_rtc;
    logic        irq_fdc, irq_lpt, irq_mouse, irq_ide, pic_intr_out;
    logic        irq_ir, irq_adc, irq_geekport;

    wire [15:0] isa_irqs_in = {
        1'b0,       // 15
        irq_ide,    // 14
        1'b0,       // 13
        irq_mouse,  // 12
        1'b0,       // 11
        1'b0,       // 10
        1'b0,       // 9
        irq_rtc,    // 8
        irq_lpt,    // 7
        irq_fdc,    // 6
        1'b0,       // 5
        irq_com1,   // 4
        irq_com2,   // 3
        1'b0,       // 2 (cascade)
        irq_kbd,    // 1
        1'b0        // 0 (internal PIT0)
    };

    assign irq_sources = {
        4'b0000,      // 31..28 (mask bit 31, SMI0/1 30..29, unused 28)
        irq_com1,     // 27 (PPC 4)
        irq_com2,     // 26 (PPC 5)
        irq_com3,     // 25 (PPC 6)
        irq_com4,     // 24 (PPC 7)
        irq_midi1,    // 23 (PPC 8)
        irq_midi2,    // 22 (PPC 9)
        irq_scsi,     // 21 (PPC 10)
        irq_vga,      // 20 (PPC 11: PCI Slot 1)
        irq_enet,     // 19 (PPC 12: PCI Slot 2)
        1'b0,         // 18 (PPC 13: PCI Slot 3)
        irq_sound,    // 17 (PPC 14)
        irq_kbd,      // 16 (PPC 15)
        irq_rtc,      // 15 (PPC 16)
        1'b0,         // 14 (PPC 17: ISA IRQ 5)
        irq_fdc,      // 13 (PPC 18)
        irq_lpt,      // 12 (PPC 19)
        3'b000,       // 11..9 (ISA IRQ 9..11)
        irq_mouse,    // 8  (PPC 23)
        irq_ide,      // 7  (PPC 24)
        1'b0,         // 6  (PPC 25: ISA IRQ 15)
        pic_intr_out, // 5  (PPC 26: 8259 PIC cascade)
        irq_ir,       // 4  (PPC 27)
        irq_adc,      // 3  (PPC 28)
        irq_geekport, // 2  (PPC 29)
        2'b00         // 1..0
    };

    // DMA Channel Wires (Ch 2=FDC, Ch 5=IDE, Ch 6=AudPlay, Ch 7=AudCap)
    logic        fdc_dreq, ide_dreq, aud_cap_dreq, aud_play_dreq;
    logic  [7:0] dma_dack;
    logic        dma_tc;
    logic        dma_ch6_is_16b, dma_ch7_is_16b;
    logic [15:0] dma_dev_wdata, dma_dev_rdata;
    logic  [7:0] fdc_dma_rdata;
    logic [15:0] ide_dma_rdata, aud_cap_dma_rdata;
    logic        pit_out2_u, spkr_out;

    wire [7:0] dma_dreq = {aud_cap_dreq, aud_play_dreq, ide_dreq, 1'b0, 1'b0, fdc_dreq, 2'b00};
    logic wss_sdc_cap;
    assign dma_dev_rdata = ide_dreq                                  ? ide_dma_rdata :
                           (aud_cap_dreq || (wss_sdc_cap && aud_play_dreq)) ? aud_cap_dma_rdata :
                                                                       {8'h00, fdc_dma_rdata};

    logic       sio_io_handled;
    logic [7:0] sio_io_rdata;

    i82378zb_sio #(.CLK_HZ(CLK_SYS_HZ)) u_sio (
        .clk           (clk_sys),
        .rst           (mach_rst),
        .cfg_req       (sio_cfg_req),
        .cfg_we        (pci_cfg_we),
        .cfg_reg       (pci_cfg_reg),
        .cfg_be        (pci_cfg_be),
        .cfg_wdata     (pci_cfg_wdata),
        .cfg_rdata     (sio_cfg_rdata),
        .cfg_ack       (sio_cfg_ack),
        .io_cs         (isa_cs),
        .io_we         (isa_we),
        .io_port       (isa_port),
        .io_wdata      (isa_wdata[7:0]),
        .io_rdata      (sio_io_rdata),
        .io_handled    (sio_io_handled),
        .isa_irqs_in   (isa_irqs_in),
        .pic_intr_out  (pic_intr_out),
        .pci_iack_req  (pci_iack_req),
        .pci_iack_vec  (pci_iack_vec),
        .pci_iack_ack  (pci_iack_ack),
        .pit_out2      (pit_out2_u),
        .speaker_out   (spkr_out),
        .dma_dreq      (dma_dreq),
        .dma_dack      (dma_dack),
        .dma_tc         (dma_tc),
        .dma_dev_wdata  (dma_dev_wdata),
        .dma_dev_rdata  (dma_dev_rdata),
        .dma_ch6_is_16b (dma_ch6_is_16b),
        .dma_ch7_is_16b (dma_ch7_is_16b),
        .bm_req         (sio_bm_req),
        .bm_we         (sio_bm_we),
        .bm_pci_addr   (sio_bm_addr),
        .bm_be         (sio_bm_be),
        .bm_wdata_be   (sio_bm_wdata_be),
        .bm_ack        (sio_bm_ack),
        .bm_rvalid     (sio_bm_rvalid),
        .bm_rdata_be   (sio_bm_rdata_be)
    );

    // Block device assignments:
    //   VD0: SCSI ID 0 Hard Disk
    //   VD1: SCSI ID 3 CD-ROM
    //   VD2: IDE Primary Master Hard Disk
    //   VD3: 1.44M Floppy Disk
    //   VD4: 128B Benchmarq bq3285 CMOS NVRAM (/media/fat/saves/BeBox/nvram.sav)
    logic [5:0] scsi_hdd_blk_cnt, scsi_cd_blk_cnt;
    assign sd_blk_cnt[0] = scsi_hdd_blk_cnt;
    assign sd_blk_cnt[1] = scsi_cd_blk_cnt;
    assign sd_blk_cnt[2] = 6'd0;
    assign sd_blk_cnt[3] = 6'd0;
    assign sd_blk_cnt[4] = 6'd0;
    assign sd_wr[1]      = 1'b0; // CD-ROM is read-only
    assign sd_buff_din[1]= 8'h00;
    assign sd_lba[4]     = 32'd0;
    assign sd_rd[4]      = nv_sd_rd;
    assign sd_wr[4]      = nv_sd_wr;
    assign sd_buff_din[4]= nv_pad_zero_q ? 8'h00 : nv_rtc_rdata;

    localparam logic [25:0] NV_AUTOSAVE_TICKS = (NVRAM_AUTOSAVE_CYC > 0) ? 26'(NVRAM_AUTOSAVE_CYC) :
                                                ((CLK_SYS_HZ > 2048)     ? 26'(CLK_SYS_HZ)         : 26'd2048);
    wire nv_size_ok      = (img_size >= 64'd128) && (img_size <= 64'd512);
    wire nv_load_byte_wr = (nv_st == NV_LOAD) && sd_ack_eff[4] && sd_buff_wr && (sd_buff_addr[11:7] == 5'b00000);
    wire nv_rtc_we       = nv_load_byte_wr || (nv_st == NV_DEFAULT);
    wire nv_rtc_clr_alrm = (nv_st == NV_DEFAULT) && (nv_def_idx == 7'd0);
    wire [6:0] nv_rtc_addr  = (nv_st == NV_DEFAULT) ? nv_def_idx : sd_buff_addr[6:0];
    wire       nv_def_c20   = (nv_def_idx == 7'd50) || (nv_def_idx == 7'd63);
    wire [7:0] nv_rtc_wdata = (nv_st == NV_DEFAULT) ? (nv_def_c20 ? 8'h20 : 8'h00) : sd_buff_dout;

    always_ff @(posedge clk_sys) begin
        if (pwr_rst) begin
            nv_st               <= NV_IDLE;
            nv_mounted          <= 1'b0;
            nv_readonly         <= 1'b0;
            nv_sd_rd            <= 1'b0;
            nv_sd_wr            <= 1'b0;
            nv_prev_mnt         <= 1'b0;
            nv_prev_ack         <= 1'b0;
            nv_prev_ack_eff     <= 1'b0;
            nv_prev_save_btn    <= 1'b0;
            nv_dirty            <= 1'b0;
            nv_save_req         <= 1'b0;
            nv_save_tmr         <= 26'd0;
            nv_ld_all_ff        <= 1'b1;
            nv_ld_all_00        <= 1'b1;
            nv_ld_was_runtime   <= 1'b0;
            nv_load_pend        <= 1'b0;
            nv_pend_was_runtime <= 1'b0;
            nv_boot_hold        <= 1'b0;
            nv_warm_rst_pulse   <= 1'b0;
            nv_def_idx          <= 7'd0;
            nv_pad_zero_q       <= 1'b0;
        end else begin
            nv_warm_rst_pulse <= 1'b0;
            nv_prev_mnt       <= img_mounted[4];
            nv_prev_ack       <= sd_ack[4];
            nv_prev_ack_eff   <= sd_ack_eff[4];
            nv_prev_save_btn  <= cfg_nvram_save;
            nv_pad_zero_q     <= (sd_buff_addr[11:7] != 5'b00000);

            if (sd_ack[4] && !nv_prev_ack) begin
                nv_sd_rd <= 1'b0;
                nv_sd_wr <= 1'b0;
            end

            if (img_mounted[4] && !nv_prev_mnt) begin
                nv_mounted  <= nv_size_ok;
                nv_readonly <= img_readonly;
                nv_dirty    <= 1'b0;
                nv_save_req <= 1'b0;
                nv_save_tmr <= 26'd0;
                if (nv_size_ok) begin
                    nv_load_pend        <= 1'b1;
                    nv_pend_was_runtime <= !mach_rst;
                    if (mach_rst)
                        nv_boot_hold <= 1'b1;
                end else begin
                    nv_load_pend <= 1'b0;
                end
            end else begin
                if (cfg_nvram_save && !nv_prev_save_btn && nv_mounted && !nv_readonly)
                    nv_save_req <= 1'b1;

                if (rtc_cmos_dirty_stb && nv_mounted && !nv_readonly) begin
                    nv_dirty    <= 1'b1;
                    nv_save_tmr <= NV_AUTOSAVE_TICKS;
                end else if (nv_dirty && (nv_save_tmr != 26'd0)) begin
                    nv_save_tmr <= nv_save_tmr - 26'd1;
                end
            end

            unique case (nv_st)
                NV_IDLE: begin
                    if (nv_load_pend && !sd_ack_eff[4]) begin
                        nv_st             <= NV_LOAD;
                        nv_sd_rd          <= 1'b1;
                        nv_load_pend      <= 1'b0;
                        nv_ld_all_ff      <= 1'b1;
                        nv_ld_all_00      <= 1'b1;
                        nv_ld_was_runtime <= nv_pend_was_runtime;
                    end else if (nv_mounted && !nv_readonly && !sd_ack_eff[4] &&
                                 (nv_save_req || (nv_dirty && (nv_save_tmr == 26'd0)))) begin
                        nv_st       <= NV_SAVE;
                        nv_sd_wr    <= 1'b1;
                        nv_save_req <= 1'b0;
                        nv_dirty    <= 1'b0;
                    end
                end

                NV_LOAD: begin
                    if (nv_load_byte_wr) begin
                        if (sd_buff_dout != 8'hFF) nv_ld_all_ff <= 1'b0;
                        if (sd_buff_dout != 8'h00) nv_ld_all_00 <= 1'b0;
                    end
                    if (nv_prev_ack_eff && !sd_ack_eff[4]) begin
                        if (nv_ld_all_ff || nv_ld_all_00) begin
                            nv_st      <= NV_DEFAULT;
                            nv_def_idx <= 7'd0;
                        end else begin
                            nv_st        <= NV_IDLE;
                            nv_boot_hold <= 1'b0;
                            if (nv_ld_was_runtime)
                                nv_warm_rst_pulse <= 1'b1;
                        end
                    end
                end

                NV_DEFAULT: begin
                    if (nv_def_idx == 7'd127) begin
                        nv_st        <= NV_IDLE;
                        nv_boot_hold <= 1'b0;
                        if (nv_ld_was_runtime)
                            nv_warm_rst_pulse <= 1'b1;
                    end else begin
                        nv_def_idx <= nv_def_idx + 7'd1;
                    end
                end

                NV_SAVE: begin
                    if (nv_prev_ack_eff && !sd_ack_eff[4])
                        nv_st <= NV_IDLE;
                end
            endcase
        end
    end

    logic scsi_disk_act, superio_disk_act;
    assign disk_activity = scsi_disk_act | superio_disk_act | nv_sd_rd | nv_sd_wr | sd_ack_eff[4];

    logic signed [15:0] scsi_cdda_l, scsi_cdda_r;

    ncr53c810_scsi #(.CLK_HZ(CLK_SYS_HZ)) u_scsi (
        .clk             (clk_sys),
        .pwr_rst         (pwr_rst),
        .rst             (mach_rst),
        .cfg_req         (scsi_cfg_req),
        .cfg_we          (pci_cfg_we),
        .cfg_reg         (pci_cfg_reg),
        .cfg_be          (pci_cfg_be),
        .cfg_wdata       (pci_cfg_wdata),
        .cfg_rdata       (scsi_cfg_rdata),
        .cfg_ack         (scsi_cfg_ack),
        .pci_io_en       (scsi_io_en),
        .pci_mem_en      (scsi_mem_en),
        .io_bar_base     (scsi_io_base),
        .mem_bar_base    (scsi_mem_base),
        .scsi_irq        (irq_scsi),
        .reg_cs          (scsi_reg_cs),
        .reg_we          (scsi_reg_we),
        .reg_addr        (scsi_reg_addr),
        .reg_be          (scsi_reg_be),
        .reg_wdata       (scsi_reg_wdata),
        .reg_rdata       (scsi_reg_rdata),
        .bm_req          (scsi_bm_req),
        .bm_we           (scsi_bm_we),
        .bm_addr         (scsi_bm_addr),
        .bm_be           (scsi_bm_be),
        .bm_wdata_be     (scsi_bm_wdata_be),
        .bm_ack          (scsi_bm_ack),
        .bm_rvalid       (scsi_bm_rvalid),
        .bm_rdata_be     (scsi_bm_rdata_be),
        .hdd_mounted     (img_mounted[0]),
        .hdd_readonly    (img_readonly),
        .hdd_img_size    (img_size),
        .hdd_sd_lba      (sd_lba[0]),
        .hdd_sd_blk_cnt  (scsi_hdd_blk_cnt),
        .hdd_sd_rd       (sd_rd[0]),
        .hdd_sd_wr       (sd_wr[0]),
        .hdd_sd_ack      (sd_ack_eff[0]),
        .hdd_sd_buff_din (sd_buff_din[0]),
        .cd_mounted      (img_mounted[1]),
        .cd_img_size     (img_size),
        .cd_sd_lba       (sd_lba[1]),
        .cd_sd_blk_cnt   (scsi_cd_blk_cnt),
        .cd_sd_rd        (sd_rd[1]),
        .cd_sd_ack       (sd_ack_eff[1]),
        .sd_buff_addr    (sd_buff_addr),
        .sd_buff_dout    (sd_buff_dout),
        .sd_buff_wr      (sd_buff_wr),
        .cdda_l          (scsi_cdda_l),
        .cdda_r          (scsi_cdda_r),
        .disk_act        (scsi_disk_act)
    );

    // Cirrus Logic CL-GD5434 PCI SVGA + Blinkenlights HUD
    wire        cs_vga_io = isa_cs && vga_io_en && (isa_port >= 16'h03B0 && isa_port <= 16'h03DF);
    logic [7:0] vga_io_rdata;
    logic       raw_ce_pix, raw_hs, raw_vs, raw_de;
    logic [7:0] raw_r, raw_g, raw_b;
    logic [10:0] act_w, act_h;

    clgd5434_pci_svga u_svga (
        .clk_sys           (clk_sys),
        .clk_ddr           (clk_ddr),
        .clk_vid           (clk_vid),
        .rst               (mach_rst),
        .rst_ddr           (rst_ddr),
        .cfg_req           (vga_cfg_req),
        .cfg_we            (pci_cfg_we),
        .cfg_reg           (pci_cfg_reg),
        .cfg_be            (pci_cfg_be),
        .cfg_wdata         (pci_cfg_wdata),
        .cfg_rdata         (vga_cfg_rdata),
        .cfg_ack           (vga_cfg_ack),
        .pci_io_en         (vga_io_en),
        .pci_mem_en        (vga_mem_en),
        .lfb_base_hi       (vga_lfb_base_hi),
        .vga_irq           (irq_vga),
        .io_cs             (cs_vga_io),
        .io_we             (isa_we),
        .io_port           (isa_port),
        .io_wdata          (isa_wdata[7:0]),
        .io_rdata          (vga_io_rdata),
        .mem_req           (vga_mem_req),
        .mem_is_legacy     (vga_mem_legacy),
        .mem_we            (vga_mem_we),
        .mem_offset        (vga_mem_offset),
        .mem_be            (vga_mem_be),
        .mem_wdata         (vga_mem_wdata),
        .mem_ack           (vga_mem_ack),
        .mem_rvalid        (vga_mem_rvalid),
        .mem_rdata         (vga_mem_rdata),
        .vram_busy         (vga_ddr_busy),
        .vram_rd           (vga_ddr_rd),
        .vram_we           (vga_ddr_we),
        .vram_burstcnt     (vga_ddr_burstcnt),
        .vram_word_addr    (vga_ddr_waddr),
        .vram_be           (vga_ddr_be),
        .vram_wdata        (vga_ddr_wdata),
        .vram_rvalid       (vga_ddr_rvalid),
        .vram_rdata        (vga_ddr_rdata),
        .scan_ddr_busy     (scan_ddr_busy),
        .scan_ddr_rd       (scan_ddr_rd),
        .scan_ddr_burstcnt (scan_ddr_burstcnt),
        .scan_ddr_waddr    (scan_ddr_waddr),
        .scan_ddr_rvalid   (scan_ddr_rvalid),
        .scan_ddr_rdata    (scan_ddr_rdata),
        .ce_pixel          (raw_ce_pix),
        .vga_r             (raw_r),
        .vga_g             (raw_g),
        .vga_b             (raw_b),
        .vga_hs            (raw_hs),
        .vga_vs            (raw_vs),
        .vga_de            (raw_de),
        .active_width      (act_w),
        .active_height     (act_h)
    );

    blinkenlights_hud u_hud (
        .clk_vid       (clk_vid),
        .rst           (rst),
        .hud_mode      (cfg_hud_mode),
        .blinkenlights (blinkenlights),
        .disk_activity (disk_activity),
        .screen_w      (act_w),
        .screen_h      (act_h),
        .ce_in         (raw_ce_pix),
        .r_in          (raw_r),
        .g_in          (raw_g),
        .b_in          (raw_b),
        .hs_in         (raw_hs),
        .vs_in         (raw_vs),
        .de_in         (raw_de),
        .ce_out        (ce_pixel),
        .r_out         (vga_r),
        .g_out         (vga_g),
        .b_out         (vga_b),
        .hs_out        (vga_hs),
        .vs_out        (vga_vs),
        .de_out        (vga_de)
    );

    // Super I/O 82091AA + Shared Physical Wire Serial PHY Signals
    logic        sio2_handled;
    logic [15:0] sio2_rdata;
    logic        com1_txv;
    logic  [7:0] com1_txb;
    logic        com1_rts_n, com1_dtr_n;
    logic [15:0] com1_phy_div, quad_phy_div;
    logic  [7:0] com1_phy_lcr, quad_phy_lcr;
    logic        com1_phy_lb,  quad_phy_lb;
    logic        com1_phy_txl, quad_phy_txl;
    logic  [7:0] com1_phy_txd, quad_phy_txd;
    logic        com1_phy_cti, quad_phy_cti;
    logic        quad_phy_rts_n, quad_phy_dtr_n;

    logic        uart_phy_cts_n, uart_phy_dsr_n;
    logic        uart_phy_tx_ready, uart_phy_tx_busy, uart_phy_pace_tick;
    logic        uart_phy_rx_push, uart_phy_cti_fire;
    logic [10:0] uart_phy_rx_val;

    wire hps_flow_mode = (hps_uart_mode == 8'd1) || (hps_uart_mode == 8'd4);
    wire sel_com4      = (cfg_uart_sel == 2'd0);
    wire sel_com1      = (cfg_uart_sel == 2'd1);
    wire sel_midi1     = (cfg_uart_sel == 2'd2);
    wire sel_midi2     = (cfg_uart_sel == 2'd3);

    i82091aa_superio u_superio (
        .clk                (clk_sys),
        .pwr_rst            (pwr_rst),
        .rst                (mach_rst),
        .io_cs              (isa_cs && !cs_vga_io),
        .io_we              (isa_we),
        .io_port            (isa_port),
        .io_is_16b          (isa_is_16b),
        .io_wdata           (isa_wdata),
        .io_rdata           (sio2_rdata),
        .io_handled         (sio2_handled),
        .irq_com1           (irq_com1),
        .irq_com2           (irq_com2),
        .irq_fdc            (irq_fdc),
        .irq_lpt            (irq_lpt),
        .irq_ide            (irq_ide),
        .fdc_dreq           (fdc_dreq),
        .fdc_dack           (dma_dack[2]),
        .dma_tc             (dma_tc),
        .fdc_dma_wdata      (dma_dev_wdata[7:0]),
        .fdc_dma_rdata      (fdc_dma_rdata),
        .ide_dreq           (ide_dreq),
        .ide_dack           (dma_dack[5]),
        .ide_dma_wdata      (dma_dev_wdata),
        .ide_dma_rdata      (ide_dma_rdata),
        .com1_flow_en       (sel_com1 && hps_flow_mode),
        .com1_phy_sel       (sel_com1),
        .com1_phy_cts_n     (uart_phy_cts_n),
        .com1_phy_dsr_n     (uart_phy_dsr_n),
        .com1_phy_tx_ready  (uart_phy_tx_ready),
        .com1_phy_tx_busy   (uart_phy_tx_busy),
        .com1_phy_pace_tick (uart_phy_pace_tick),
        .com1_phy_rx_push   (uart_phy_rx_push),
        .com1_phy_rx_val    (uart_phy_rx_val),
        .com1_phy_cti_fire  (uart_phy_cti_fire),
        .com1_phy_divisor   (com1_phy_div),
        .com1_phy_lcr       (com1_phy_lcr),
        .com1_phy_loopback  (com1_phy_lb),
        .com1_phy_tx_load   (com1_phy_txl),
        .com1_phy_tx_data   (com1_phy_txd),
        .com1_phy_cti_arm   (com1_phy_cti),
        .com1_rts_n         (com1_rts_n),
        .com1_dtr_n         (com1_dtr_n),
        .com1_tx_valid      (com1_txv),
        .com1_tx_byte       (com1_txb),
        .com1_rx_valid      (1'b0),
        .com1_rx_byte       (8'h00),
        .ide_mounted        (img_mounted[2]),
        .ide_img_size       (img_size),
        .ide_sd_lba         (sd_lba[2]),
        .ide_sd_rd          (sd_rd[2]),
        .ide_sd_wr          (sd_wr[2]),
        .ide_sd_ack         (sd_ack_eff[2]),
        .sd_buff_addr       (sd_buff_addr[8:0]),
        .sd_buff_dout       (sd_buff_dout),
        .ide_sd_buff_din    (sd_buff_din[2]),
        .sd_buff_wr         (sd_buff_wr),
        .fdd_mounted        (img_mounted[3]),
        .fdd_readonly       (img_readonly),
        .fdd_img_size       (img_size),
        .fdd_sd_lba         (sd_lba[3]),
        .fdd_sd_rd          (sd_rd[3]),
        .fdd_sd_wr          (sd_wr[3]),
        .fdd_sd_ack         (sd_ack_eff[3]),
        .fdd_sd_buff_din    (sd_buff_din[3]),
        .disk_act           (superio_disk_act)
    );

    // 8042 PS/2 Keyboard & Mouse (0x60 / 0x64)
    wire cs_8042 = isa_cs && (isa_port == 16'h0060 || isa_port == 16'h0064);
    logic [7:0] rdata_8042;
    kbdc_8042 u_8042 (
        .clk           (clk_sys),
        .rst           (mach_rst),
        .cs            (cs_8042),
        .we            (isa_we),
        .addr_64       (isa_port[2]),
        .wdata         (isa_wdata[7:0]),
        .rdata         (rdata_8042),
        .irq_kbd       (irq_kbd),
        .irq_mouse     (irq_mouse),
        .sys_reset_req (kbd_sys_reset),
        .ps2_key       (ps2_key),
        .ps2_mouse     (ps2_mouse)
    );

    // Benchmarq bq3285 Real-Time Clock + NVRAM (0x70..0x77)
    wire cs_rtc = isa_cs && (isa_port >= 16'h0070 && isa_port <= 16'h0077);
    logic [7:0] rdata_rtc;
    rtc_bq3285 #(.CLK_HZ(CLK_SYS_HZ)) u_rtc (
        .clk            (clk_sys),
        .pwr_rst        (pwr_rst),
        .rst            (mach_rst),
        .cs             (cs_rtc),
        .we             (isa_we),
        .addr           (isa_port[2:0]),
        .wdata          (isa_wdata[7:0]),
        .rdata          (rdata_rtc),
        .irq            (irq_rtc),
        .rtc_hps        (rtc_hps),
        .nv_rd_en       (nv_st == NV_SAVE),
        .nv_we          (nv_rtc_we),
        .nv_clr_alrm    (nv_rtc_clr_alrm),
        .nv_addr        (nv_rtc_addr),
        .nv_wdata       (nv_rtc_wdata),
        .nv_rdata       (nv_rtc_rdata),
        .cmos_dirty_stb (rtc_cmos_dirty_stb)
    );

    // Filtered 8254 PIT2 PC speaker
    logic signed [15:0] spkr_filt_pcm;

    bebox_spkr_filter u_spkr_flt (
        .clk       (clk_sys),
        .rst       (mach_rst),
        .spkr_gate (spkr_out),
        .pcm_out   (spkr_filt_pcm)
    );

    // Crystal CS4231A WSS 16-bit Stereo Audio (0x82C..0x833, DMA 6/7)
    wire cs_wss = isa_cs && (isa_port >= 16'h082C && isa_port <= 16'h0833);
    logic [7:0]  rdata_wss;
    logic [15:0] wss_l, wss_r, wss_mono;
    logic  [3:0] wss_rate;
    logic        wss_tog, wss_mim_muted;

    cs4231a_wss #(.CLK_HZ(CLK_SYS_HZ)) u_wss (
        .clk            (clk_sys),
        .rst            (mach_rst),
        .cs             (cs_wss),
        .we             (isa_we),
        .io_port        (isa_port),
        .wdata          (isa_wdata[7:0]),
        .rdata          (rdata_wss),
        .irq            (irq_sound),
        .play_dreq      (aud_play_dreq),
        .play_dack      (dma_dack[6]),
        .play_dma_data  (dma_dev_wdata),
        .play_is_16b    (dma_ch6_is_16b),
        .cap_dreq       (aud_cap_dreq),
        .cap_dack       (dma_dack[7]),
        .cap_dma_data   (aud_cap_dma_rdata),
        .cap_is_16b     (dma_ch7_is_16b),
        .sdc_cap_active (wss_sdc_cap),
        .aux1_in_l      (scsi_cdda_l),
        .aux1_in_r      (scsi_cdda_r),
        .aux2_in_l      (16'sd0),
        .aux2_in_r      (16'sd0),
        .line_in_l      (ext_line_in_l),
        .line_in_r      (ext_line_in_r),
        .mic_in_l       (ext_mic_in_l),
        .mic_in_r       (ext_mic_in_r),
        .mono_in        (spkr_filt_pcm),
        .audio_l        (wss_l),
        .audio_r        (wss_r),
        .sample_tog     (wss_tog),
        .rate_sel       (wss_rate),
        .mono_in_muted  (wss_mim_muted),
        .spkr_mono_out  (wss_mono)
    );

    wire signed [15:0] pit_ext_pcm = wss_mim_muted ? spkr_filt_pcm : 16'sd0;

    assign aud_wss_cur_l      = wss_l;
    assign aud_wss_cur_r      = wss_r;
    assign aud_wss_rate_sel   = wss_rate;
    assign aud_wss_sample_tog = wss_tog;
    assign aud_wss_spkr_mono  = wss_mono;
    assign aud_spkr_pit_ext   = pit_ext_pcm;
    assign aud_cdda_l         = scsi_cdda_l;
    assign aud_cdda_r         = scsi_cdda_r;

    // Direct clk_sys stereo PCM output (used by Verilator testbenches)
    always_comb begin
        logic signed [23:0] ml, mr;
        unique case (cfg_aud_out_mode)
            2'd1: begin
                ml = 24'($signed(wss_l)) + 24'($signed(wss_mono));
                mr = 24'($signed(wss_r)) + 24'($signed(wss_mono));
            end
            2'd2: begin
                ml = 24'($signed(wss_mono));
                mr = 24'($signed(wss_mono));
            end
            default: begin
                ml = 24'($signed(wss_l));
                mr = 24'($signed(wss_r));
            end
        endcase
        ml = ml + 24'(pit_ext_pcm) + (cfg_cd_direct ? 24'(scsi_cdda_l) : 24'sd0);
        mr = mr + 24'(pit_ext_pcm) + (cfg_cd_direct ? 24'(scsi_cdda_r) : 24'sd0);
        audio_l = cs4231a_pkg::sat16(ml);
        audio_r = cs4231a_pkg::sat16(mr);
    end

    // TI TL16C554 Quad UART (COM3 0x380, COM4 0x388, MIDI1 0x3A0, MIDI2 0x3A8)
    logic       quad_handled;
    logic [7:0] quad_rdata;
    logic       midi1_txv, midi2_txv;
    logic [7:0] midi1_txb, midi2_txb;

    tl16c554_quad_uart u_quad_uart (
        .clk             (clk_sys),
        .rst             (mach_rst),
        .io_cs           (isa_cs),
        .io_we           (isa_we),
        .io_port         (isa_port),
        .io_wdata        (isa_wdata[7:0]),
        .io_rdata        (quad_rdata),
        .io_handled      (quad_handled),
        .irq_com3        (irq_com3),
        .irq_com4        (irq_com4),
        .irq_midi1       (irq_midi1),
        .irq_midi2       (irq_midi2),
        .com4_tx_valid   (dbg_com4_tx_valid),
        .com4_tx_byte    (dbg_com4_tx_byte),
        .com4_rx_valid   (1'b0),
        .com4_rx_byte    (8'h00),
        .midi1_tx_valid  (midi1_txv),
        .midi1_tx_byte   (midi1_txb),
        .midi1_rx_valid  (1'b0),
        .midi1_rx_byte   (8'h00),
        .midi2_tx_valid  (midi2_txv),
        .midi2_tx_byte   (midi2_txb),
        .midi2_rx_valid  (1'b0),
        .midi2_rx_byte   (8'h00),
        .com4_flow_en    (sel_com4 && hps_flow_mode),
        .midi1_msr_strap (cfg_cpu_603e ? 4'h8 : 4'h4), // 0x8 = Dual603e-133 Rev 6, 0x4 = Dual603-66 Rev 10
        .phy_sel         ({sel_midi2, sel_midi1, sel_com4}),
        .phy_cts_n       (uart_phy_cts_n),
        .phy_dsr_n       (uart_phy_dsr_n),
        .phy_tx_ready    (uart_phy_tx_ready),
        .phy_tx_busy     (uart_phy_tx_busy),
        .phy_pace_tick   (uart_phy_pace_tick),
        .phy_rx_push     (uart_phy_rx_push),
        .phy_rx_val      (uart_phy_rx_val),
        .phy_cti_fire    (uart_phy_cti_fire),
        .phy_divisor     (quad_phy_div),
        .phy_lcr         (quad_phy_lcr),
        .phy_loopback    (quad_phy_lb),
        .phy_tx_load     (quad_phy_txl),
        .phy_tx_data     (quad_phy_txd),
        .phy_cti_arm     (quad_phy_cti),
        .phy_rts_n       (quad_phy_rts_n),
        .phy_dtr_n       (quad_phy_dtr_n)
    );

    wire _unused_uarts = com1_txv | (|com1_txb) | midi1_txv | (|midi1_txb) | midi2_txv | (|midi2_txb);

    // Single Shared Physical Wire Serial PHY (cfg_uart_sel: 0=COM4, 1=COM1, 2=MIDI1, 3=MIDI2)
    uart_wire_phy #(.CLK_HZ(CLK_SYS_HZ), .SIM_REAL_BAUD(SIM_REAL_BAUD)) u_uart_phy (
        .clk            (clk_sys),
        .rst            (mach_rst),
        .port_sel       (cfg_uart_sel),
        .ext_flow_en    ((sel_com4 || sel_com1) && hps_flow_mode),
        .ext_uart_speed (hps_uart_speed),
        .divisor        (sel_com1 ? com1_phy_div : quad_phy_div),
        .lcr            (sel_com1 ? com1_phy_lcr : quad_phy_lcr),
        .loopback       (sel_com1 ? com1_phy_lb  : quad_phy_lb),
        .tx_load        (sel_com1 ? com1_phy_txl : quad_phy_txl),
        .tx_data        (sel_com1 ? com1_phy_txd : quad_phy_txd),
        .cti_arm        (sel_com1 ? com1_phy_cti : quad_phy_cti),
        .tx_ready       (uart_phy_tx_ready),
        .tx_busy        (uart_phy_tx_busy),
        .pace_tick      (uart_phy_pace_tick),
        .rx_push        (uart_phy_rx_push),
        .rx_val         (uart_phy_rx_val),
        .cti_fire       (uart_phy_cti_fire),
        .cts_n_sync_out (uart_phy_cts_n),
        .dsr_n_sync_out (uart_phy_dsr_n),
        .rxd            (uart_rxd),
        .txd            (uart_txd),
        .cts_n          (uart_cts),
        .dsr_n          (uart_dsr)
    );

    assign uart_rts = sel_com1 ? com1_rts_n : quad_phy_rts_n;
    assign uart_dtr = sel_com1 ? com1_dtr_n : quad_phy_dtr_n;

    // BeBox GeekPort + MAX186 ADC + 4-Joystick Mux + MAX505 DAC
    logic       geek_handled;
    logic [7:0] geek_rdata;
    bebox_geekport u_geekport (
        .clk          (clk_sys),
        .rst          (mach_rst),
        .io_cs        (isa_cs),
        .io_we        (isa_we),
        .io_port      (isa_port),
        .io_wdata     (isa_wdata[7:0]),
        .io_rdata     (geek_rdata),
        .io_handled   (geek_handled),
        .irq_adc      (irq_adc),
        .irq_geekport (irq_geekport),
        .irq_ir       (irq_ir),
        .joystick_0   (joystick_0),
        .joystick_1   (joystick_1),
        .joystick_2   (joystick_2),
        .joystick_3   (joystick_3),
        .joy_analog_0 (joy_analog_0),
        .joy_analog_1 (joy_analog_1),
        .joy_analog_2 (joy_analog_2),
        .joy_analog_3 (joy_analog_3)
    );

    // DECchip 21040 ("Tulip") PCI Bus-Master Ethernet (PCI Slot 2, 00:0e.0)
    // + 64 KB Shared DDR3 Ring Bridge at 0x1FF0_0000 (word 29'h03FE_0000)
    logic [47:0] enet_host_mac, enet_guest_mac;
    logic  [1:0] enet_guest_rx_mode;
    logic        enet_host_mac_v, enet_link_up, enet_guest_mac_v, enet_guest_mac_stb;
    logic        enet_btx_req, enet_btx_done;
    logic [10:0] enet_btx_len, enet_btx_addr;
    logic  [7:0] enet_btx_q;
    logic        enet_brx_ready, enet_brx_start, enet_brx_valid;
    logic [10:0] enet_brx_len;
    logic  [7:0] enet_brx_data;
    logic        enet_ddr_req, enet_ddr_we, enet_ddr_ack;
    logic [28:0] enet_ddr_addr;
    logic [63:0] enet_ddr_wdata;

    dec21040_tulip #(.CLK_HZ(CLK_SYS_HZ)) u_enet (
        .clk             (clk_sys),
        .rst             (mach_rst),
        .enable          (cfg_enet_en),
        .cfg_req         (enet_cfg_req),
        .cfg_we          (pci_cfg_we),
        .cfg_reg         (pci_cfg_reg),
        .cfg_be          (pci_cfg_be),
        .cfg_wdata       (pci_cfg_wdata),
        .cfg_rdata       (enet_cfg_rdata),
        .cfg_ack         (enet_cfg_ack),
        .pci_io_en       (enet_io_en),
        .pci_mem_en      (enet_mem_en),
        .io_bar_base     (enet_io_base),
        .mem_bar_base    (enet_mem_base),
        .reg_cs          (enet_reg_cs),
        .reg_we          (enet_reg_we),
        .reg_addr        (enet_reg_addr),
        .reg_be          (enet_reg_be),
        .reg_wdata       (enet_reg_wdata),
        .reg_rdata       (enet_reg_rdata),
        .bm_req          (enet_bm_req),
        .bm_we           (enet_bm_we),
        .bm_addr         (enet_bm_addr),
        .bm_be           (enet_bm_be),
        .bm_wdata_be     (enet_bm_wdata_be),
        .bm_ack          (enet_bm_ack),
        .bm_rvalid       (enet_bm_rvalid),
        .bm_rdata_be     (enet_bm_rdata_be),
        .irq             (irq_enet),
        .host_mac        (enet_host_mac),
        .host_mac_valid  (enet_host_mac_v),
        .link_up         (enet_link_up),
        .guest_mac       (enet_guest_mac),
        .guest_rx_mode   (enet_guest_rx_mode),
        .guest_mac_valid (enet_guest_mac_v),
        .guest_mac_stb   (enet_guest_mac_stb),
        .btx_req         (enet_btx_req),
        .btx_len         (enet_btx_len),
        .btx_addr        (enet_btx_addr),
        .btx_q           (enet_btx_q),
        .btx_done        (enet_btx_done),
        .brx_ready       (enet_brx_ready),
        .brx_start       (enet_brx_start),
        .brx_len         (enet_brx_len),
        .brx_valid       (enet_brx_valid),
        .brx_data        (enet_brx_data)
    );

    bebox_enet_bridge #(.CLK_HZ(CLK_SYS_HZ)) u_enet_bridge (
        .clk             (clk_sys),
        .pwr_rst         (pwr_rst),
        .rst             (mach_rst),
        .enable          (cfg_enet_en),
        .btx_req         (enet_btx_req),
        .btx_len         (enet_btx_len),
        .btx_addr        (enet_btx_addr),
        .btx_q           (enet_btx_q),
        .btx_done        (enet_btx_done),
        .brx_ready       (enet_brx_ready),
        .brx_start       (enet_brx_start),
        .brx_len         (enet_brx_len),
        .brx_valid       (enet_brx_valid),
        .brx_data        (enet_brx_data),
        .guest_mac       (enet_guest_mac),
        .guest_rx_mode   (enet_guest_rx_mode),
        .guest_mac_valid (enet_guest_mac_v),
        .guest_mac_stb   (enet_guest_mac_stb),
        .host_mac        (enet_host_mac),
        .host_mac_valid  (enet_host_mac_v),
        .link_up         (enet_link_up),
        .m_req           (enet_ddr_req),
        .m_we            (enet_ddr_we),
        .m_addr          (enet_ddr_addr),
        .m_wdata         (enet_ddr_wdata),
        .m_rdata         (sys_ddr_rdata),
        .m_ack           (enet_ddr_ack)
    );

    // Blinkenlights ISA Port 0x0C00 (local in clk_sys; 0xFF on reset until nub clears)
    assign isa_blink_we    = isa_cs && isa_we && (isa_port == 16'h0C00);
    assign isa_blink_wdata = isa_wdata[7:0];

    always_ff @(posedge clk_sys) begin
        if (mach_rst)
            blinkenlights <= 8'hFF;
        else if (isa_blink_we)
            blinkenlights <= isa_blink_wdata;
    end

    // Combined ISA Bus Read Mux
    always_comb begin
        if (cs_vga_io)                    isa_rdata = {8'h00, vga_io_rdata};
        else if (cs_8042)                 isa_rdata = {8'h00, rdata_8042};
        else if (cs_rtc)                  isa_rdata = {8'h00, rdata_rtc};
        else if (cs_wss)                  isa_rdata = {8'h00, rdata_wss};
        else if (quad_handled)            isa_rdata = {8'h00, quad_rdata};
        else if (geek_handled)            isa_rdata = {8'h00, geek_rdata};
        else if (sio2_handled)            isa_rdata = sio2_rdata;
        else if (sio_io_handled)          isa_rdata = {8'h00, sio_io_rdata};
        else if (isa_port == 16'h0C00)    isa_rdata = {8'h00, blinkenlights};
        else                              isa_rdata = 16'hFFFF;
    end

    // -----------------------------------------------------------------------
    // 7. Dual-Path 100 MHz DDR3 Subsystem
    //    (Avoids MiSTer ascal HDMI framebuffer at DDR3 byte 0x2000_0000..0x207F_FFFF)
    //    - Ethernet 64 KB Ring   : word 29'h03FE_0000+ (DDR3 byte 0x1FF0_0000..0x1FF0_FFFF)
    //    - Cirrus SVGA 4 MB VRAM : word 29'h0480_0000+ (DDR3 byte 0x2400_0000..0x243F_FFFF)
    //    - 2 MB Main Flash ROM   : word 29'h0488_0000+ (DDR3 byte 0x2440_0000..0x245F_FFFF)
    //    - 256 MB Main DRAM (L2) : word 29'h0600_0000+ (DDR3 byte 0x3000_0000..0x3FFF_FFFF)
    // -----------------------------------------------------------------------
    // 7a. clk_sys Arbiter (Flash Download > SVGA VRAM > Ethernet Bridge) -> u_sys_ddr_cdc
    wire vga_req_any       = vga_ddr_rd | vga_ddr_we;
    wire sddr_vga_wr_ready = (sddr_owner == SDDR_WRITE) && !sys_ddr_busy &&
                             !fl_dl_pend && (wr_st == WR_IDLE) &&
                             !vga_ddr_rd && (!vga_ddr_we || (vga_ddr_burstcnt == 8'd1));

    assign vga_ddr_busy    = ((sddr_owner != SDDR_IDLE) && !sddr_vga_wr_ready) ||
                             fl_dl_pend || (wr_st != WR_IDLE);
    assign vga_ddr_rvalid  = (sddr_owner == SDDR_VGA_RD) && sys_ddr_rvalid;
    assign vga_ddr_rdata   = sys_ddr_rdata;
    assign enet_ddr_ack    = ((sddr_owner == SDDR_ENET_WR) && !sys_ddr_busy) ||
                             ((sddr_owner == SDDR_ENET_RD) && sys_ddr_rvalid);

    always_ff @(posedge clk_sys) begin
        if (sys_ddr_rst) begin
            sddr_owner       <= SDDR_IDLE;
            sddr_beats_rem   <= 8'd0;
            sys_ddr_rd       <= 1'b0;
            sys_ddr_we       <= 1'b0;
            sys_ddr_burstcnt <= 8'd1;
            sys_ddr_addr     <= 29'd0;
            sys_ddr_be       <= 8'hFF;
            sys_ddr_wdata    <= 64'd0;
        end else begin
            unique case (sddr_owner)
                SDDR_IDLE: begin
                    if (fl_dl_pend && fl_dl_can_issue) begin
                        sys_ddr_we       <= 1'b1;
                        sys_ddr_rd       <= 1'b0;
                        sys_ddr_burstcnt <= 8'd1;
                        sys_ddr_addr     <= 29'h0488_0000 | {11'd0, fl_dl_off[20:3]};
                        sys_ddr_be       <= (8'h80 >> fl_dl_off[2:0]);
                        sys_ddr_wdata    <= {8{fl_dl_byte}};
                        sddr_owner       <= SDDR_WRITE;
                    end else if (!fl_dl_pend && (wr_st == WR_IDLE) && vga_req_any) begin
                        sys_ddr_rd       <= vga_ddr_rd;
                        sys_ddr_we       <= vga_ddr_we;
                        sys_ddr_burstcnt <= vga_ddr_burstcnt;
                        sys_ddr_addr     <= 29'h0480_0000 | {10'd0, vga_ddr_waddr};
                        sys_ddr_be       <= vga_ddr_be;
                        sys_ddr_wdata    <= vga_ddr_wdata;
                        sddr_beats_rem   <= vga_ddr_burstcnt;
                        sddr_owner       <= vga_ddr_we ? SDDR_WRITE : SDDR_VGA_RD;
                    end else if (!fl_dl_pend && (wr_st == WR_IDLE) && enet_ddr_req) begin
                        sys_ddr_rd       <= !enet_ddr_we;
                        sys_ddr_we       <= enet_ddr_we;
                        sys_ddr_burstcnt <= 8'd1;
                        sys_ddr_addr     <= enet_ddr_addr;
                        sys_ddr_be       <= 8'hFF;
                        sys_ddr_wdata    <= enet_ddr_wdata;
                        sddr_beats_rem   <= 8'd1;
                        sddr_owner       <= enet_ddr_we ? SDDR_ENET_WR : SDDR_ENET_RD;
                    end
                end

                SDDR_WRITE: begin
                    if (!sys_ddr_busy) begin
                        if (!fl_dl_pend && (wr_st == WR_IDLE) && vga_ddr_we && !vga_ddr_rd &&
                            (vga_ddr_burstcnt == 8'd1)) begin
                            sys_ddr_rd       <= 1'b0;
                            sys_ddr_we       <= 1'b1;
                            sys_ddr_burstcnt <= 8'd1;
                            sys_ddr_addr     <= 29'h0480_0000 | {10'd0, vga_ddr_waddr};
                            sys_ddr_be       <= vga_ddr_be;
                            sys_ddr_wdata    <= vga_ddr_wdata;
                            sddr_beats_rem   <= 8'd1;
                        end else begin
                            sys_ddr_we <= 1'b0;
                            sddr_owner <= SDDR_IDLE;
                        end
                    end
                end

                SDDR_ENET_WR: begin
                    if (!sys_ddr_busy) begin
                        sys_ddr_we <= 1'b0;
                        sddr_owner <= SDDR_IDLE;
                    end
                end

                SDDR_VGA_RD, SDDR_ENET_RD: begin
                    if (!sys_ddr_busy)
                        sys_ddr_rd <= 1'b0;
                    if (sys_ddr_rvalid) begin
                        if (sddr_beats_rem <= 8'd1) begin
                            sys_ddr_rd <= 1'b0;
                            sddr_owner <= SDDR_IDLE;
                        end else begin
                            sddr_beats_rem <= sddr_beats_rem - 8'd1;
                        end
                    end
                end

                default: sddr_owner <= SDDR_IDLE;
            endcase
        end
    end

    // 7b. Dual-Clock CDC Bridges into 100 MHz clk_ddr
    logic        ddr_p0_busy, ddr_p0_rd, ddr_p0_we, ddr_p0_rvalid;
    logic  [7:0] ddr_p0_burstcnt, ddr_p0_be;
    logic [28:0] ddr_p0_addr;
    logic [63:0] ddr_p0_wdata, ddr_p0_rdata;

    logic        ddr_p1_busy, ddr_p1_rd, ddr_p1_we, ddr_p1_rvalid;
    logic  [7:0] ddr_p1_burstcnt, ddr_p1_be;
    logic [28:0] ddr_p1_addr;
    logic [63:0] ddr_p1_wdata, ddr_p1_rdata;

    bebox_cluster_ddr_cdc #(
        .RSP_LOG2     (6),
        .RSP_USE_M10K (1'b1)
    ) u_sys_ddr_cdc (
        .clk_cpu          (clk_sys),
        .rst_cpu          (sys_ddr_rst),
        .clk_ddr          (clk_ddr),
        .rst_ddr          (rst_ddr),
        .ddr_cdc_idle     (sys_ddr_cdc_idle),
        .cpu_ddr_busy     (sys_ddr_busy),
        .cpu_ddr_rd       (sys_ddr_rd),
        .cpu_ddr_we       (sys_ddr_we),
        .cpu_ddr_burstcnt (sys_ddr_burstcnt),
        .cpu_ddr_addr     (sys_ddr_addr),
        .cpu_ddr_be       (sys_ddr_be),
        .cpu_ddr_wdata    (sys_ddr_wdata),
        .cpu_ddr_rvalid   (sys_ddr_rvalid),
        .cpu_ddr_rdata    (sys_ddr_rdata),
        .ddr_busy         (ddr_p0_busy),
        .ddr_rd           (ddr_p0_rd),
        .ddr_we           (ddr_p0_we),
        .ddr_burstcnt     (ddr_p0_burstcnt),
        .ddr_addr         (ddr_p0_addr),
        .ddr_be           (ddr_p0_be),
        .ddr_wdata        (ddr_p0_wdata),
        .ddr_rvalid       (ddr_p0_rvalid),
        .ddr_rdata        (ddr_p0_rdata)
    );

    bebox_cluster_ddr_cdc #(
        .RSP_LOG2     (4),
        .RSP_USE_M10K (1'b1)
    ) u_cpu_ddr_cdc (
        .clk_cpu          (clk_cpu),
        .rst_cpu          (rst_cpu),
        .clk_ddr          (clk_ddr),
        .rst_ddr          (rst_cpu_ddr),
        .ddr_cdc_idle     (cdc_cpu_ddr_idle),
        .cpu_ddr_busy     (cpu_ddr_busy),
        .cpu_ddr_rd       (cpu_ddr_rd),
        .cpu_ddr_we       (cpu_ddr_we),
        .cpu_ddr_burstcnt (cpu_ddr_burstcnt),
        .cpu_ddr_addr     (cpu_ddr_addr),
        .cpu_ddr_be       (cpu_ddr_be),
        .cpu_ddr_wdata    (cpu_ddr_wdata),
        .cpu_ddr_rvalid   (cpu_ddr_rvalid),
        .cpu_ddr_rdata    (cpu_ddr_rdata),
        .ddr_busy         (ddr_p1_busy),
        .ddr_rd           (ddr_p1_rd),
        .ddr_we           (ddr_p1_we),
        .ddr_burstcnt     (ddr_p1_burstcnt),
        .ddr_addr         (ddr_p1_addr),
        .ddr_be           (ddr_p1_be),
        .ddr_wdata        (ddr_p1_wdata),
        .ddr_rvalid       (ddr_p1_rvalid),
        .ddr_rdata        (ddr_p1_rdata)
    );

    // 7c. Registered 3-Port 100 MHz clk_ddr Arbiter (SVGA Scanout > Port 0 = sys_ddr_cdc > Port 1 = cpu_ddr_cdc)
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic ddr_freeze_meta;
    logic ddr_freeze_sync;

    always_ff @(posedge clk_ddr) begin
        ddr_freeze_meta <= ddr_freeze_req;
        ddr_freeze_sync <= ddr_freeze_meta;
    end

    typedef enum logic [2:0] {
        DARB_IDLE    = 3'd0,
        DARB_WR      = 3'd1,
        DARB_SCAN_RD = 3'd2,
        DARB_P0RD    = 3'd3,
        DARB_P1RD    = 3'd4
    } ddr_arb_st_t;

    ddr_arb_st_t darb_st;
    logic  [7:0] darb_beats_rem;

    wire ddr_p0_req = ddr_p0_rd | ddr_p0_we;
    wire ddr_p1_req = ddr_p1_rd | ddr_p1_we;

    assign scan_ddr_busy   = (darb_st != DARB_IDLE) || ddr_freeze_sync;
    assign ddr_p0_busy     = (darb_st != DARB_IDLE) || scan_ddr_rd || ddr_freeze_sync;
    assign ddr_p1_busy     = (darb_st != DARB_IDLE) || scan_ddr_rd || ddr_p0_req || ddr_freeze_sync;
    assign scan_ddr_rvalid = (darb_st == DARB_SCAN_RD) && ddram_dout_ready;
    assign ddr_p0_rvalid   = (darb_st == DARB_P0RD)    && ddram_dout_ready;
    assign ddr_p1_rvalid   = (darb_st == DARB_P1RD)    && ddram_dout_ready;
    assign scan_ddr_rdata  = ddram_dout;
    assign ddr_p0_rdata    = ddram_dout;
    assign ddr_p1_rdata    = ddram_dout;

    always_ff @(posedge clk_ddr) begin
        if (cold_ddr_rst_sync) begin
            darb_st        <= DARB_IDLE;
            darb_beats_rem <= 8'd0;
            ddram_rd       <= 1'b0;
            ddram_we       <= 1'b0;
            ddram_burstcnt <= 8'd1;
            ddram_addr     <= 29'd0;
            ddram_be       <= 8'hFF;
            ddram_din      <= 64'd0;
            darb_quiesced  <= 1'b0;
        end else begin
            darb_quiesced <= ddr_freeze_sync && (darb_st == DARB_IDLE) && !ddram_rd && !ddram_we;

            unique case (darb_st)
                DARB_IDLE: begin
                    if (!ddr_freeze_sync) begin
                        if (scan_ddr_rd) begin
                            ddram_rd       <= 1'b1;
                            ddram_we       <= 1'b0;
                            ddram_burstcnt <= scan_ddr_burstcnt;
                            ddram_addr     <= 29'h0480_0000 | {10'd0, scan_ddr_waddr};
                            ddram_be       <= 8'hFF;
                            darb_beats_rem <= scan_ddr_burstcnt;
                            darb_st        <= DARB_SCAN_RD;
                        end else if (ddr_p0_req) begin
                            ddram_rd       <= ddr_p0_rd;
                            ddram_we       <= ddr_p0_we;
                            ddram_burstcnt <= ddr_p0_burstcnt;
                            ddram_addr     <= ddr_p0_addr;
                            ddram_be       <= ddr_p0_be;
                            ddram_din      <= ddr_p0_wdata;
                            darb_beats_rem <= ddr_p0_burstcnt;
                            darb_st        <= ddr_p0_we ? DARB_WR : DARB_P0RD;
                        end else if (ddr_p1_req) begin
                            ddram_rd       <= ddr_p1_rd;
                            ddram_we       <= ddr_p1_we;
                            ddram_burstcnt <= ddr_p1_burstcnt;
                            ddram_addr     <= ddr_p1_addr;
                            ddram_be       <= ddr_p1_be;
                            ddram_din      <= ddr_p1_wdata;
                            darb_beats_rem <= ddr_p1_burstcnt;
                            darb_st        <= ddr_p1_we ? DARB_WR : DARB_P1RD;
                        end
                    end
                end

                DARB_WR: begin
                    if (!ddram_busy) begin
                        ddram_we <= 1'b0;
                        darb_st  <= DARB_IDLE;
                    end
                end

                DARB_SCAN_RD, DARB_P0RD, DARB_P1RD: begin
                    if (!ddram_busy)
                        ddram_rd <= 1'b0;
                    if (ddram_dout_ready) begin
                        if (darb_beats_rem <= 8'd1) begin
                            ddram_rd <= 1'b0;
                            darb_st  <= DARB_IDLE;
                        end else begin
                            darb_beats_rem <= darb_beats_rem - 8'd1;
                        end
                    end
                end

                default: darb_st <= DARB_IDLE;
            endcase
        end
    end

endmodule
