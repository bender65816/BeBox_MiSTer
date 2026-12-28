// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  BeBox Dual603-66 / Dual603-133 for MiSTer FPGA
//
//  Dual PowerPC 603/603e SMP Workstation:
//    - 2x Motorola PowerPC 603/603e (32b IU, 64b IEEE-754 FPU, SW-TLB MMU, 16K/16K L1)
//    - Motorola MPC105 ("Eagle") Host Bridge & 128 KB Coherent On-Chip M10K L2
//    - BeBox Motherboard Glue (0x7FFFF0F0-4F0 SMP IRQ/SMI/Reset, 0x0C00 Blinkenlights)
//    - Intel 82378ZB SIO + Intel 82091AA Super I/O (FDC, IDE, COM1/2, LPT1)
//    - NCR 53C810 PCI Fast-SCSI-2 SCRIPTS Processor (ID 0 HDD, ID 3 CD-ROM)
//    - Cirrus Logic CL-GD5434 ("Alpine") PCI SVGA + 2D BitBLT + 64x64 HW Cursor
//    - Crystal CS4231A WSS 16-bit Stereo Audio + TI TL16C554 (COM3/4, MIDI1/2)
//    - GeekPort (MAX186 12b SPI ADC, 4-Joystick Mux, MAX505 Quad DAC) + DEC 21040 ENET
//============================================================================

module emu
(
    `include "sys/emu_ports.vh"
);

assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
assign {SDRAM_CLK, SDRAM_CKE, SDRAM_A, SDRAM_BA, SDRAM_DQML, SDRAM_DQMH,
        SDRAM_nCS, SDRAM_nCAS, SDRAM_nRAS, SDRAM_nWE} = '0;
assign SDRAM_DQ = 'Z;

assign VGA_SL         = 2'b00;
assign VGA_F1         = 1'b0;
assign VGA_SCALER     = 1'b0;
assign VGA_DISABLE    = 1'b0;
assign HDMI_FREEZE    = 1'b0;
assign HDMI_BLACKOUT  = 1'b0;
assign HDMI_BOB_DEINT = 1'b0;

assign AUDIO_S   = 1'b1;
assign AUDIO_MIX = status[20:19];
assign LED_POWER = 2'b00;
assign BUTTONS   = 2'b00;
assign USER_OUT  = 7'h7F;

`include "build_id.v"
localparam CONF_STR = {
    "BeBox;UART9600:19200:38400:57600:115200:230400:460800,MIDI;",
    "-;",
    "SC0,VHDIMG,SCSI Disk (ID 0);",
    "SC1,ISOCUEBINCHD,SCSI CD-ROM (ID 3);",
    "SC2,VHDIMG,IDE Master Disk;",
    "SC3,IMGIMAFLP,Floppy Disk (1.44M);",
    "-;",
    "F1,ROMIMAGEBIN,Load Boot Main ROM;",
    "F2,ROMBIN,Load Boot Nub (16K);",
    "SC4,SAV,RTC NVRAM;",
    "-;",
    "O[2:1],Model,Dual603e-133,Dual603-66;",
    "O[26:24],CPU Clock,92.3 MHz,66.7 MHz,100 MHz (Turbo),120 MHz (Turbo),133.3 MHz (Turbo);",
    "O[5:3],Memory,32MB,64MB,128MB,256MB,16MB;",
    "O[7:6],Blinkenlights HUD,Top-Right,Bottom-Right,Left,Off;",
    "-;",
    "O[9:8],Aspect Ratio,Original,Full Screen,[ARC1],[ARC2];",
    "O[15:14],Audio Out,Stereo Line-Out,Line + BeBox Spkr,BeBox Mono Spkr;",
    "O[17:16],Audio In,Internal Loopback,MiSTer ADC Line,MiSTer ADC Mic;",
    "O[18],CD Audio Mix,CS4231A AUX1,Direct Mix;",
    "O[20:19],Stereo Mix,None,25%,50%,100% (Mono);",
    "O[11:10],UART Routing,COM4 (Debug),COM1 (PPP/Modem),MIDI 1,MIDI 2;",
    "O[12],PCI Slot 2 NIC,DEC 21040,Disabled;",
    "O[23:21],Ethernet Link,Shared (eth0),Off,Dedicated (eth1),MACVLAN,TAP;",
    "-;",
    "T[0],Reset BeBox;",
    "R[13],Save RTC NVRAM;",
    "V,v",`BUILD_DATE
};

wire        clk_sys;
wire        clk_ddr;
wire        clk_cpu;
wire        clk_vid;
wire        pll_sys_locked;
wire        pll_cpu_locked;
wire        pll_vid_locked;
wire        cpu_pause_req;
wire        cpu_pause_ack;
wire  [2:0] active_speed_sel;
wire        pll_cpu_reconfig_busy;

pll_sys pll
(
    .refclk   (CLK_50M),
    .rst      (1'b0),
    .outclk_0 (clk_sys),
    .outclk_1 (clk_ddr),
    .locked   (pll_sys_locked)
);

pll_cpu_ctrl u_pll_cpu
(
    .clk_mgmt            (CLK_50M),
    .rst                 (RESET),
    .target_speed_sel    (status[26:24]),
    .cpu_pause_ack_async (cpu_pause_ack),
    .clk_cpu             (clk_cpu),
    .pll_cpu_locked      (pll_cpu_locked),
    .cpu_pause_req       (cpu_pause_req),
    .active_speed_sel    (active_speed_sel),
    .reconfig_busy       (pll_cpu_reconfig_busy)
);

pll_vid pllv
(
    .refclk   (CLK_50M),
    .rst      (1'b0),
    .outclk_0 (clk_vid),
    .locked   (pll_vid_locked)
);

localparam int VDNUM = 5;

wire [127:0] status;
wire   [1:0] buttons;
wire         forced_scandoubler;
wire         direct_video;
wire  [21:0] gamma_bus;

wire  [10:0] ps2_key;
wire  [24:0] ps2_mouse;
wire  [15:0] ps2_mouse_ext;

wire  [31:0] joystick_0, joystick_1, joystick_2, joystick_3;
wire  [15:0] joy_l_analog_0, joy_l_analog_1, joy_l_analog_2, joy_l_analog_3;

wire [VDNUM-1:0] img_mounted;
wire             img_readonly;
wire      [63:0] img_size;
wire      [31:0] sd_lba[VDNUM];
wire       [5:0] sd_blk_cnt[VDNUM];
wire [VDNUM-1:0] sd_rd;
wire [VDNUM-1:0] sd_wr;
wire [VDNUM-1:0] sd_ack;
wire      [13:0] sd_buff_addr;
wire       [7:0] sd_buff_dout;
wire       [7:0] sd_buff_din[VDNUM];
wire             sd_buff_wr;

wire        ioctl_download;
wire [15:0] ioctl_index;
wire        ioctl_wr;
wire [26:0] ioctl_addr;
wire  [7:0] ioctl_dout;
wire        ioctl_wait;

wire [64:0] rtc_hps;
wire [32:0] timestamp_hps;
wire  [7:0] hps_uart_mode;
wire [31:0] hps_uart_speed;

hps_io #(.CONF_STR(CONF_STR), .VDNUM(VDNUM), .BLKSZ(2)) hps_io
(
    .clk_sys             (clk_sys),
    .HPS_BUS             (HPS_BUS),

    .buttons             (buttons),
    .status              (status),
    .status_menumask     (16'h0000),
    .forced_scandoubler  (forced_scandoubler),
    .direct_video        (direct_video),
    .gamma_bus           (gamma_bus),
    .video_rotated       (1'b0),
    .new_vmode           (1'b0),

    .ps2_key             (ps2_key),
    .ps2_mouse           (ps2_mouse),
    .ps2_mouse_ext       (ps2_mouse_ext),

    .joystick_0          (joystick_0),
    .joystick_1          (joystick_1),
    .joystick_2          (joystick_2),
    .joystick_3          (joystick_3),
    .joystick_l_analog_0 (joy_l_analog_0),
    .joystick_l_analog_1 (joy_l_analog_1),
    .joystick_l_analog_2 (joy_l_analog_2),
    .joystick_l_analog_3 (joy_l_analog_3),

    .img_mounted         (img_mounted),
    .img_readonly        (img_readonly),
    .img_size            (img_size),
    .sd_lba              (sd_lba),
    .sd_blk_cnt          (sd_blk_cnt),
    .sd_rd               (sd_rd),
    .sd_wr               (sd_wr),
    .sd_ack              (sd_ack),
    .sd_buff_addr        (sd_buff_addr),
    .sd_buff_dout        (sd_buff_dout),
    .sd_buff_din         (sd_buff_din),
    .sd_buff_wr          (sd_buff_wr),

    .ioctl_download      (ioctl_download),
    .ioctl_index         (ioctl_index),
    .ioctl_wr            (ioctl_wr),
    .ioctl_addr          (ioctl_addr),
    .ioctl_dout          (ioctl_dout),
    .ioctl_wait          (ioctl_wait),

    .RTC                 (rtc_hps),
    .TIMESTAMP           (timestamp_hps),
    .uart_mode           (hps_uart_mode),
    .uart_speed          (hps_uart_speed)
);

// Hold initial boot reset until pll_cpu locks once; ignore brief relock pulses during live reconfig
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
reg pll_cpu_lock_meta;
reg pll_cpu_lock_sync;
reg cpu_pll_ever_locked;

always @(posedge clk_sys) begin
    if (RESET || ~pll_sys_locked) begin
        pll_cpu_lock_meta   <= 1'b0;
        pll_cpu_lock_sync   <= 1'b0;
        cpu_pll_ever_locked <= 1'b0;
    end else begin
        pll_cpu_lock_meta <= pll_cpu_locked;
        pll_cpu_lock_sync <= pll_cpu_lock_meta;
        if (pll_cpu_lock_sync)
            cpu_pll_ever_locked <= 1'b1;
    end
end

wire pwr_rst  = RESET | ~pll_sys_locked;
wire cold_rst = pwr_rst | ~cpu_pll_ever_locked;
wire warm_rst = status[0] | buttons[1];
wire bebox_mach_rst;

wire [1:0] ar = status[9:8];
assign VIDEO_ARX = (!ar) ? 13'd4 : (ar - 13'd1);
assign VIDEO_ARY = (!ar) ? 13'd3 : 13'd0;

assign CLK_VIDEO = clk_vid;
assign DDRAM_CLK = clk_ddr;

wire disk_act;
wire [7:0] blinken_leds;
wire dbg_com4_v;
wire [7:0] dbg_com4_b;
wire [31:0] dbg_c0_pc, dbg_c1_pc;
wire dbg_c0_ret, dbg_c1_ret, dbg_c1_rst;
assign LED_DISK = {1'b1, disk_act};
assign LED_USER = |blinken_leds;

wire [2:0] mem_sel_mapped = (status[5:4] == 2'b00) ? {2'b00, ~status[3]} : status[5:3];

wire        adc_sync;
wire [23:0] adc_raw;

ltc2308 #(.NUM_CH(2), .ADC_RATE(96000), .CLK_RATE(24576000)) u_adc
(
    .reset     (RESET),
    .clk       (CLK_AUDIO),
    .ADC_BUS   (ADC_BUS),
    .dout_sync (adc_sync),
    .dout      (adc_raw)
);

wire signed [15:0] ext_line_l, ext_line_r, ext_mic_l, ext_mic_r;
wire        [15:0] sys_aud_l_u, sys_aud_r_u;
wire        [15:0] wss_cur_l, wss_cur_r;
wire         [3:0] wss_rate_sel;
wire               wss_sample_tog;
wire        [15:0] wss_spkr_mono, spkr_pit_ext, cdda_l, cdda_r;

bebox_top #(.CLK_SYS_HZ(33_333_333), .VDNUM(VDNUM)) u_bebox
(
    .clk_sys          (clk_sys),
    .clk_cpu          (clk_cpu),
    .clk_ddr          (clk_ddr),
    .clk_vid          (clk_vid),
    .pwr_rst          (pwr_rst),
    .rst              (cold_rst),
    .warm_rst         (warm_rst),
    .mach_rst_out     (bebox_mach_rst),

    .cfg_cpu_603e     (status[2:1] == 2'd0),
    .cfg_cpu_speed    (active_speed_sel),
    .cpu_pause_req    (cpu_pause_req),
    .cpu_pause_ack    (cpu_pause_ack),
    .cfg_mem_sel      (mem_sel_mapped),
    .cfg_hud_mode     (status[7:6]),
    .cfg_uart_sel     (status[11:10]),
    .cfg_enet_en      (~status[12]),
    .cfg_aud_out_mode (status[15:14]),
    .cfg_cd_direct    (status[18]),
    .cfg_nvram_save   (status[13]),

    .ext_line_in_l    (ext_line_l),
    .ext_line_in_r    (ext_line_r),
    .ext_mic_in_l     (ext_mic_l),
    .ext_mic_in_r     (ext_mic_r),

    .ioctl_download (ioctl_download),
    .ioctl_index    (ioctl_index),
    .ioctl_wr       (ioctl_wr),
    .ioctl_addr     (ioctl_addr),
    .ioctl_dout     (ioctl_dout),
    .ioctl_wait     (ioctl_wait),

    .img_mounted    (img_mounted),
    .img_readonly   (img_readonly),
    .img_size       (img_size),
    .sd_lba         (sd_lba),
    .sd_blk_cnt     (sd_blk_cnt),
    .sd_rd          (sd_rd),
    .sd_wr          (sd_wr),
    .sd_ack         (sd_ack),
    .sd_buff_addr   (sd_buff_addr[10:0]),
    .sd_buff_dout   (sd_buff_dout),
    .sd_buff_din    (sd_buff_din),
    .sd_buff_wr     (sd_buff_wr),

    .ps2_key        (ps2_key),
    .ps2_mouse      (ps2_mouse),
    .ps2_mouse_ext  (ps2_mouse_ext),

    .joystick_0     (joystick_0),
    .joystick_1     (joystick_1),
    .joystick_2     (joystick_2),
    .joystick_3     (joystick_3),
    .joy_analog_0   (joy_l_analog_0),
    .joy_analog_1   (joy_l_analog_1),
    .joy_analog_2   (joy_l_analog_2),
    .joy_analog_3   (joy_l_analog_3),

    .rtc_hps        (rtc_hps),

    .hps_uart_mode  (hps_uart_mode),
    .hps_uart_speed (hps_uart_speed),
    .uart_rxd       (UART_RXD),
    .uart_txd       (UART_TXD),
    .uart_cts       (UART_CTS),
    .uart_rts       (UART_RTS),
    .uart_dtr       (UART_DTR),
    .uart_dsr       (UART_DSR),

    .dbg_com4_tx_valid (dbg_com4_v),
    .dbg_com4_tx_byte  (dbg_com4_b),
    .dbg_c0_pc         (dbg_c0_pc),
    .dbg_c0_retire     (dbg_c0_ret),
    .dbg_c1_pc         (dbg_c1_pc),
    .dbg_c1_retire     (dbg_c1_ret),
    .dbg_cpu1_reset    (dbg_c1_rst),

    .ddram_busy       (DDRAM_BUSY),
    .ddram_burstcnt   (DDRAM_BURSTCNT),
    .ddram_addr       (DDRAM_ADDR),
    .ddram_dout       (DDRAM_DOUT),
    .ddram_dout_ready (DDRAM_DOUT_READY),
    .ddram_rd         (DDRAM_RD),
    .ddram_din        (DDRAM_DIN),
    .ddram_be         (DDRAM_BE),
    .ddram_we         (DDRAM_WE),

    .ce_pixel       (CE_PIXEL),
    .vga_r          (VGA_R),
    .vga_g          (VGA_G),
    .vga_b          (VGA_B),
    .vga_hs         (VGA_HS),
    .vga_vs         (VGA_VS),
    .vga_de         (VGA_DE),

    .audio_l            (sys_aud_l_u),
    .audio_r            (sys_aud_r_u),
    .aud_wss_cur_l      (wss_cur_l),
    .aud_wss_cur_r      (wss_cur_r),
    .aud_wss_rate_sel   (wss_rate_sel),
    .aud_wss_sample_tog (wss_sample_tog),
    .aud_wss_spkr_mono  (wss_spkr_mono),
    .aud_spkr_pit_ext   (spkr_pit_ext),
    .aud_cdda_l         (cdda_l),
    .aud_cdda_r         (cdda_r),

    .disk_activity  (disk_act),
    .blinkenlights  (blinken_leds)
);

bebox_audio_resampler #(.CLK_AUD_HZ(24_576_000)) u_aud_resampler
(
    .clk_sys        (clk_sys),
    .rst_sys        (bebox_mach_rst),
    .cfg_out_mode   (status[15:14]),
    .cfg_in_mode    (status[17:16]),
    .cfg_cd_direct  (status[18]),

    .wss_rate_sel   (wss_rate_sel),
    .wss_cur_l      (wss_cur_l),
    .wss_cur_r      (wss_cur_r),
    .wss_sample_tog (wss_sample_tog),
    .wss_spkr_mono  (wss_spkr_mono),
    .spkr_pit_pcm   (spkr_pit_ext),
    .cdda_l         (cdda_l),
    .cdda_r         (cdda_r),

    .adc_line_l     (ext_line_l),
    .adc_line_r     (ext_line_r),
    .adc_mic_l      (ext_mic_l),
    .adc_mic_r      (ext_mic_r),

    .clk_audio      (CLK_AUDIO),
    .rst_audio      (RESET),
    .adc_sync_in    (adc_sync),
    .adc_raw_in     (adc_raw),

    .audio_out_l    (AUDIO_L),
    .audio_out_r    (AUDIO_R)
);

endmodule
