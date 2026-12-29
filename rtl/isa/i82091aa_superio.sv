// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  i82091aa_superio.sv -- Intel 82091AA Advanced Integrated Peripheral (AIP)
//                         Config 0x398/0x399, 82077AA FDC (0x3F0, IRQ6, DMA2),
//                         IDE/ATA-2 (0x1F0/0x3F6, IRQ14, DMA5),
//                         COM1 (0x3F8, IRQ4), COM2 (0x2F8, IRQ3), LPT1 (0x378)
//
//  References:
//    - Intel 82091AA Advanced Integrated Peripheral (AIP) Datasheet (Order No. 290486)
//    - Intel 82077AA CHMOS Single-Chip Floppy Disk Controller Datasheet (Order No. 290166)
//    - ANSI X3.221-1994 AT Attachment Interface for Disk Drives (ATA-2)
//    - BeBox Hardware Reference (Be, Inc., 1996 -- Straight DS1 Floppy Cable)
//============================================================================

module i82091aa_superio (
    input  logic        clk,
    input  logic        pwr_rst,
    input  logic        rst,

    // 16-bit / 8-bit ISA I/O Interface
    input  logic        io_cs,
    input  logic        io_we,
    input  logic [15:0] io_port,
    input  logic        io_is_16b,    // 1 on 16-bit data port access (IDE 0x1F0)
    input  logic [15:0] io_wdata,
    output logic [15:0] io_rdata,
    output logic        io_handled,

    // Interrupts & DMA Handshakes
    output logic        irq_com1,     // IRQ 4
    output logic        irq_com2,     // IRQ 3
    output logic        irq_fdc,      // IRQ 6
    output logic        irq_lpt,      // IRQ 7
    output logic        irq_ide,      // IRQ 14

    output logic        fdc_dreq,     // DMA Ch 2
    input  logic        fdc_dack,
    input  logic        dma_tc,
    input  logic  [7:0] fdc_dma_wdata,// Mem -> FDC
    output logic  [7:0] fdc_dma_rdata,// FDC -> Mem

    output logic        ide_dreq,     // DMA Ch 5
    input  logic        ide_dack,
    input  logic [15:0] ide_dma_wdata,// Mem -> IDE
    output logic [15:0] ide_dma_rdata,// IDE -> Mem

    // COM1 Shared Wire PHY Client, Handshake & Byte Streams
    input  logic        com1_flow_en,
    input  logic        com1_phy_sel,
    input  logic        com1_phy_cts_n,
    input  logic        com1_phy_dsr_n,
    input  logic        com1_phy_tx_ready,
    input  logic        com1_phy_tx_busy,
    input  logic        com1_phy_pace_tick,
    input  logic        com1_phy_rx_push,
    input  logic [10:0] com1_phy_rx_val,
    input  logic        com1_phy_cti_fire,
    output logic [15:0] com1_phy_divisor,
    output logic  [7:0] com1_phy_lcr,
    output logic        com1_phy_loopback,
    output logic        com1_phy_tx_load,
    output logic  [7:0] com1_phy_tx_data,
    output logic        com1_phy_cti_arm,
    output logic        com1_rts_n,
    output logic        com1_dtr_n,
    output logic        com1_tx_valid,
    output logic  [7:0] com1_tx_byte,
    input  logic        com1_rx_valid,
    input  logic  [7:0] com1_rx_byte,

    // MiSTer Block Storage: VD2 = Primary IDE Master HDD, VD3 = 1.44M Floppy
    input  logic        ide_mounted,
    input  logic [63:0] ide_img_size,
    output logic [31:0] ide_sd_lba,
    output logic        ide_sd_rd,
    output logic        ide_sd_wr,
    input  logic        ide_sd_ack,
    input  logic  [8:0] sd_buff_addr,
    input  logic  [7:0] sd_buff_dout,
    output logic  [7:0] ide_sd_buff_din,
    input  logic        sd_buff_wr,

    input  logic        fdd_mounted,
    input  logic        fdd_readonly,
    input  logic [63:0] fdd_img_size,
    output logic [31:0] fdd_sd_lba,
    output logic        fdd_sd_rd,
    output logic        fdd_sd_wr,
    input  logic        fdd_sd_ack,
    output logic  [7:0] fdd_sd_buff_din,

    output logic        disk_act
);

    // -----------------------------------------------------------------------
    // 1. Intel 82091AA AIP Configuration Space (0x398 / 0x399)
    // -----------------------------------------------------------------------
    logic [7:0] aip_idx;
    (* ramstyle = "M10K" *) logic [7:0] aip_ram [0:63];
    logic [7:0] aip_q;
    logic       aip_byp_v;
    logic [7:0] aip_byp_d;

    initial begin
        for (int i = 0; i < 64; i++) aip_ram[i] = 8'h00;
    end

    wire       aip_wr    = io_cs && io_we && (io_port == 16'h0399) && (aip_idx >= 8'd2) && (aip_idx < 8'd64);
    wire [5:0] aip_raddr = (io_cs && io_we && (io_port == 16'h0398)) ? io_wdata[5:0] : aip_idx[5:0];

    always_ff @(posedge clk) begin
        if (aip_wr)
            aip_ram[aip_idx[5:0]] <= io_wdata[7:0];
        aip_q <= aip_ram[aip_raddr];
    end

    // -----------------------------------------------------------------------
    // 2. COM1 (0x3F8) & COM2 (0x2F8)
    // -----------------------------------------------------------------------
    wire cs_com1 = io_cs && (io_port[15:3] == 13'h07F); // 0x03F8 >> 3
    wire cs_com2 = io_cs && (io_port[15:3] == 13'h05F); // 0x02F8 >> 3
    logic [7:0] rdata_com1, rdata_com2;
    logic com2_tx_unused_v;
    logic [7:0] com2_tx_unused_b;
    logic u2_rts, u2_dtr, u2_lb, u2_txl, u2_cti;
    logic [15:0] u2_div;
    logic [7:0] u2_lcr, u2_txd_b;
    wire _unused_u2 = &{1'b0, com2_tx_unused_v, com2_tx_unused_b, u2_rts, u2_dtr,
                        u2_div, u2_lcr, u2_lb, u2_txl, u2_txd_b, u2_cti};

    uart_16550 #(.ENABLE_EXT_PHY(1'b1)) u_com1 (
        .clk            (clk),
        .rst            (rst),
        .cs             (cs_com1),
        .we             (io_we),
        .addr           (io_port[2:0]),
        .wdata          (io_wdata[7:0]),
        .rdata          (rdata_com1),
        .irq            (irq_com1),
        .ext_flow_en    (com1_flow_en),
        .msr_strap      (4'h0),
        .rts_n          (com1_rts_n),
        .dtr_n          (com1_dtr_n),
        .phy_sel        (com1_phy_sel),
        .phy_cts_n      (com1_phy_cts_n),
        .phy_dsr_n      (com1_phy_dsr_n),
        .phy_tx_ready   (com1_phy_tx_ready),
        .phy_tx_busy    (com1_phy_tx_busy),
        .phy_pace_tick  (com1_phy_pace_tick),
        .phy_rx_push    (com1_phy_rx_push),
        .phy_rx_val     (com1_phy_rx_val),
        .phy_cti_fire   (com1_phy_cti_fire),
        .phy_divisor    (com1_phy_divisor),
        .phy_lcr        (com1_phy_lcr),
        .phy_loopback   (com1_phy_loopback),
        .phy_tx_load    (com1_phy_tx_load),
        .phy_tx_data    (com1_phy_tx_data),
        .phy_cti_arm    (com1_phy_cti_arm),
        .tx_byte_valid  (com1_tx_valid),
        .tx_byte_out    (com1_tx_byte),
        .rx_byte_valid  (com1_rx_valid),
        .rx_byte_in     (com1_rx_byte)
    );

    uart_16550 #(.ENABLE_EXT_PHY(1'b0)) u_com2 (
        .clk            (clk),
        .rst            (rst),
        .cs             (cs_com2),
        .we             (io_we),
        .addr           (io_port[2:0]),
        .wdata          (io_wdata[7:0]),
        .rdata          (rdata_com2),
        .irq            (irq_com2),
        .ext_flow_en    (1'b0),
        .msr_strap      (4'h0),
        .rts_n          (u2_rts),
        .dtr_n          (u2_dtr),
        .phy_sel        (1'b0),
        .phy_cts_n      (1'b0),
        .phy_dsr_n      (1'b0),
        .phy_tx_ready   (1'b0),
        .phy_tx_busy    (1'b0),
        .phy_pace_tick  (1'b0),
        .phy_rx_push    (1'b0),
        .phy_rx_val     (11'd0),
        .phy_cti_fire   (1'b0),
        .phy_divisor    (u2_div),
        .phy_lcr        (u2_lcr),
        .phy_loopback   (u2_lb),
        .phy_tx_load    (u2_txl),
        .phy_tx_data    (u2_txd_b),
        .phy_cti_arm    (u2_cti),
        .tx_byte_valid  (com2_tx_unused_v),
        .tx_byte_out    (com2_tx_unused_b),
        .rx_byte_valid  (1'b0),
        .rx_byte_in     (8'h00)
    );

    // -----------------------------------------------------------------------
    // 3. Parallel Port LPT1 (0x378..0x37A & 0x3BC..0x3BE)
    // -----------------------------------------------------------------------
    logic [7:0] lpt_data, lpt_ctrl;
    assign irq_lpt = 1'b0;
    wire cs_lpt = io_cs && ((io_port >= 16'h0378 && io_port <= 16'h037F) ||
                            (io_port >= 16'h03BC && io_port <= 16'h03BE));

    // -----------------------------------------------------------------------
    // 4. 82077AA Floppy Disk Controller (0x3F0..0x3F5, 0x3F7; note 0x3F6 is IDE!)
    // -----------------------------------------------------------------------
    wire cs_fdc = io_cs && (io_port >= 16'h03F0 && io_port <= 16'h03F7) && (io_port != 16'h03F6);

    logic        fdd_present;
    logic        fdd_ro;
    logic        fdd_is_9spt;

    // Persist mounted Floppy media across warm/OSD resets and ROM downloads
    always_ff @(posedge clk) begin
        if (pwr_rst) begin
            fdd_present <= 1'b0;
            fdd_ro      <= 1'b0;
            fdd_is_9spt <= 1'b0;
        end else if (fdd_mounted) begin
            fdd_present <= (fdd_img_size != 64'd0);
            fdd_ro      <= fdd_readonly;
            fdd_is_9spt <= (fdd_img_size[40:9] <= 32'd1440);
        end
    end
    logic  [7:0] fdc_dor;
    logic        fdc_locked;
    logic  [7:0] fdc_cmd [0:4];
    logic  [3:0] fdc_cmd_len, fdc_cmd_idx;
    logic  [7:0] fdc_res0, fdc_res1, fdc_res4, fdc_res5;
    logic        fdc_res_dumpreg;
    logic  [3:0] fdc_res_len, fdc_res_idx;
    logic  [7:0] fdc_cyl, fdc_head, fdc_sec;
    logic  [7:0] fdc_st0_pend;
    logic        fdc_sense_pend;
    logic  [2:0] fdc_rst_sense_cnt;
    logic        fdc_irq_r;
    logic [14:0] fdd_sd_lba_r;

    assign fdd_sd_lba = {17'd0, fdd_sd_lba_r};

    (* ramstyle = "M10K" *) logic [7:0] fdc_buf [0:511];
    logic  [8:0] fdc_buf_idx;

    typedef enum logic [2:0] {
        FDC_IDLE     = 3'd0,
        FDC_SD_WAIT  = 3'd1,
        FDC_DMA_XFER = 3'd2,
        FDC_SD_WRITE = 3'd3,
        FDC_RESULT   = 3'd4
    } fdc_st_t;

    fdc_st_t fdc_st;
    logic    fdc_is_write;

    assign irq_fdc  = fdc_irq_r && fdc_dor[3];
    assign fdc_dreq = (fdc_st == FDC_DMA_XFER) && fdc_dor[3];

    wire [7:0] fdc_msr = (fdc_st == FDC_RESULT)   ? 8'hD0 : // RQM=1, DIO=1(read), BSY=1
                         (fdc_st == FDC_IDLE)     ? ((fdc_cmd_idx != 4'd0) ? 8'h90 : 8'h80) :
                                                    8'h10;  // Command busy

    // Shared divider/multiplier-free floppy LBA helper (9 or 18 sectors/track)
    wire  [9:0] fdd_trk       = {1'b0, fdc_cmd[2], 1'b0} + {2'd0, fdc_cmd[3]};
    wire [13:0] fdd_trk_x9    = {1'b0, fdd_trk, 3'b000} + {4'd0, fdd_trk};
    wire [14:0] fdd_trk_x_spt = fdd_is_9spt ? {1'b0, fdd_trk_x9} : {fdd_trk_x9, 1'b0};
    wire [14:0] fdd_init_lba  = fdd_trk_x_spt + {7'd0, (fdc_cmd[4] - 8'd1)};

    wire        fdc_sd_wr_hit = sd_buff_wr && fdd_sd_ack;
    wire        fdc_buf_we    = fdc_sd_wr_hit || (fdc_st == FDC_DMA_XFER && fdc_is_write && fdc_dack);
    wire  [8:0] fdc_buf_waddr = fdc_sd_wr_hit ? sd_buff_addr : fdc_buf_idx;
    wire  [7:0] fdc_buf_wdata = fdc_sd_wr_hit ? sd_buff_dout : fdc_dma_wdata;
    logic [7:0] fdc_buf_q;

    wire  [8:0] fdc_buf_raddr = (fdc_st == FDC_SD_WRITE) ? sd_buff_addr :
                                (fdc_st == FDC_DMA_XFER) ? (fdc_dack ? (fdc_buf_idx + 9'd1) : fdc_buf_idx) :
                                                           9'd0;

    always_ff @(posedge clk) begin
        if (fdc_buf_we)
            fdc_buf[fdc_buf_waddr] <= fdc_buf_wdata;
        fdc_buf_q <= fdc_buf[fdc_buf_raddr];
    end
    assign fdd_sd_buff_din = fdc_buf_q;
    assign fdc_dma_rdata   = fdc_buf_q;

    function automatic logic [3:0] fdc_expected_len(input logic [7:0] op);
        unique case (op & 8'h1F)
            8'h03: return 4'd3; // SPECIFY
            8'h04: return 4'd2; // SENSE DRIVE STATUS
            8'h05, 8'h06, 8'h09, 8'h0C: return 4'd9; // READ/WRITE DATA
            8'h07: return 4'd2; // RECALIBRATE
            8'h08: return 4'd1; // SENSE INTERRUPT STATUS
            8'h0A: return 4'd2; // READ ID
            8'h0E: return 4'd1; // DUMP REG
            8'h0F: return 4'd3; // SEEK
            8'h10: return 4'd1; // VERSION
            8'h12: return 4'd2; // PERPENDICULAR
            8'h13: return 4'd4; // CONFIGURE
            8'h14: return 4'd1; // LOCK / UNLOCK
            default: return 4'd1;
        endcase
    endfunction

    logic [7:0] fdc_res_cur;
    always_comb begin
        unique case (fdc_res_idx)
            4'd0: fdc_res_cur = fdc_res0;
            4'd1: fdc_res_cur = fdc_res1;
            4'd3: fdc_res_cur = fdc_res_dumpreg ? 8'h00 : fdc_cyl;
            4'd4: fdc_res_cur = fdc_res4;
            4'd5: fdc_res_cur = fdc_res5;
            4'd6: fdc_res_cur = fdc_res_dumpreg ? 8'h00 : 8'h02;
            4'd7: fdc_res_cur = {1'b0, fdc_locked, 6'd0};
            default: fdc_res_cur = 8'h00;
        endcase
    end

    // -----------------------------------------------------------------------
    // 5. IDE / ATA-2 Primary Controller (0x1F0..0x1F7, 0x3F6, IRQ 14, DMA 5) & Empty Secondary Stub
    // -----------------------------------------------------------------------
    wire cs_ide_cmd  = io_cs && (io_port >= 16'h01F0 && io_port <= 16'h01F7);
    wire cs_ide_ctrl = io_cs && (io_port == 16'h03F6);
    wire cs_ide2     = io_cs && ((io_port >= 16'h0170 && io_port <= 16'h0177) || (io_port == 16'h0376));

    logic        ide_present;
    logic [31:0] ide_total_sectors;

    // Persist mounted IDE media across warm/OSD resets and ROM downloads
    always_ff @(posedge clk) begin
        if (pwr_rst) begin
            ide_present       <= 1'b0;
            ide_total_sectors <= 32'd0;
        end else if (ide_mounted) begin
            ide_present       <= (ide_img_size != 64'd0);
            ide_total_sectors <= ide_img_size[40:9];
        end
    end
    logic  [4:0] ide_heads; // 1..16
    logic  [7:0] ide_spt;   // 1..255

    logic  [7:0] ide_err, ide_feat, ide_scnt, ide_snum, ide_cyll, ide_cylh, ide_dh, ide_status, ide_devctrl;
    logic        ide_irq_r;
    logic        ide_pio_16b_hi;
    logic  [7:0] ide_pio_hi_latch;

    (* ramstyle = "M10K" *) logic [15:0] ide_buf [0:255]; // 256 x 16-bit words (big-endian byte order!)
    logic  [7:0] ide_word_idx;

    typedef enum logic [2:0] {
        IDE_IDLE     = 3'd0,
        IDE_SD_RD    = 3'd1,
        IDE_PIO_IN   = 3'd2,
        IDE_PIO_OUT  = 3'd3,
        IDE_SD_WR    = 3'd4,
        IDE_DMA_RD   = 3'd5,
        IDE_DMA_WR   = 3'd6,
        IDE_CHS_CALC = 3'd7
    } ide_st_t;

    ide_st_t ide_st;
    logic        ide_cur_is_dma;
    logic        ide_cur_is_wr;
    logic        ide_is_identify;
    logic  [3:0] chs_step;
    logic  [7:0] chs_mul_sr;
    logic [19:0] chs_trk;

    assign irq_ide  = ide_irq_r && !ide_devctrl[1];
    assign ide_dreq = (ide_st == IDE_DMA_RD) || (ide_st == IDE_DMA_WR);
    assign disk_act = ide_sd_rd | ide_sd_wr | fdd_sd_rd | fdd_sd_wr;

    // IDE Sector Buffer & IDENTIFY ROM Synchronous M10K Access
    wire        ide_sd_wr_hit  = sd_buff_wr && ide_sd_ack;
    wire        ide_pio_wr_hit = (ide_st == IDE_PIO_OUT) && cs_ide_cmd && io_we && (io_port[2:0] == 3'd0);
    wire        ide_dma_wr_hit = (ide_st == IDE_DMA_WR) && ide_dack;
    logic [1:0] ide_buf_be;
    wire  [7:0] ide_buf_waddr  = ide_sd_wr_hit ? sd_buff_addr[8:1] : ide_word_idx;
    logic [15:0] ide_buf_wdata, ide_buf_q;

    always_comb begin
        ide_buf_be    = 2'b00;
        ide_buf_wdata = ide_dma_wdata;
        if (ide_sd_wr_hit) begin
            ide_buf_be    = sd_buff_addr[0] ? 2'b01 : 2'b10;
            ide_buf_wdata = {sd_buff_dout, sd_buff_dout};
        end else if (ide_pio_wr_hit) begin
            ide_buf_be    = io_is_16b ? 2'b11 : (ide_pio_16b_hi ? 2'b01 : 2'b10);
            ide_buf_wdata = io_is_16b ? io_wdata : {io_wdata[7:0], io_wdata[7:0]};
        end else if (ide_dma_wr_hit) begin
            ide_buf_be    = 2'b11;
            ide_buf_wdata = ide_dma_wdata;
        end
    end

    wire ide_pio_rd_adv = (ide_st == IDE_PIO_IN) && cs_ide_cmd && !io_we && (io_port[2:0] == 3'd0) && (io_is_16b || ide_pio_16b_hi);
    wire ide_dma_rd_adv = (ide_st == IDE_DMA_RD) && ide_dack;

    wire [7:0] ide_word_idx_p1 = ide_word_idx + 8'd1;
    wire [7:0] ide_buf_raddr = (ide_st == IDE_SD_WR) ? sd_buff_addr[8:1] :
                               (ide_st == IDE_PIO_IN || ide_st == IDE_DMA_RD) ?
                                   ((ide_pio_rd_adv || ide_dma_rd_adv) ? ide_word_idx_p1 : ide_word_idx) :
                                   8'd0;

    // IDENTIFY DRIVE 256x16 synchronous M10K ROM (read directly in IDE_PIO_IN)
    (* ramstyle = "M10K" *) logic [15:0] ide_id_rom [0:255];
    logic [15:0] ide_id_rom_q;

    always_ff @(posedge clk) begin
        if (ide_buf_be[1]) ide_buf[ide_buf_waddr][15:8] <= ide_buf_wdata[15:8];
        if (ide_buf_be[0]) ide_buf[ide_buf_waddr][7:0]  <= ide_buf_wdata[7:0];
        ide_buf_q    <= ide_buf[ide_buf_raddr];
        ide_id_rom_q <= ide_id_rom[ide_buf_raddr];
    end

    logic [15:0] ide_id_word;
    always_comb begin
        unique case (ide_word_idx)
            8'd3,  8'd55: ide_id_word = {3'd0, ide_heads, 8'h00};
            8'd6,  8'd56: ide_id_word = {ide_spt, 8'h00};
            8'd57, 8'd60: ide_id_word = {ide_total_sectors[7:0],   ide_total_sectors[15:8]};
            8'd58, 8'd61: ide_id_word = {ide_total_sectors[23:16], ide_total_sectors[31:24]};
            default:      ide_id_word = ide_id_rom_q;
        endcase
    end

    wire [15:0] ide_cur_word = ide_is_identify ? ide_id_word : ide_buf_q;
    assign ide_sd_buff_din   = sd_buff_addr[0] ? ide_buf_q[7:0] : ide_buf_q[15:8];
    assign ide_dma_rdata     = ide_buf_q;

    // DSP-free shared LBA step & 15-cycle sequential CHS shift-add calculator
    wire        chs_shift_en    = (ide_st == IDE_CHS_CALC) && (chs_step != 4'd5) && (chs_step != 4'd14);
    wire [31:0] ide_lba_lhs     = chs_shift_en ? {ide_sd_lba[30:0], 1'b0} : ide_sd_lba;
    wire [31:0] ide_lba_rhs     = (ide_st != IDE_CHS_CALC) ? 32'd1 :
                                  (chs_step <= 4'd4)       ? (chs_mul_sr[7] ? {16'd0, ide_cylh, ide_cyll} : 32'd0) :
                                  (chs_step == 4'd5)       ? {28'd0, ide_dh[3:0]} :
                                  (chs_step <= 4'd13)      ? (chs_mul_sr[7] ? {12'd0, chs_trk} : 32'd0) :
                                                             {24'd0, (ide_snum == 8'd0) ? 8'd0 : (ide_snum - 8'd1)};
    wire [31:0] ide_sd_lba_sum  = ide_lba_lhs + ide_lba_rhs;
    wire  [7:0] ide_scnt_m1     = ide_scnt - 8'd1;

    // Pre-decoded IDE command class (breaks 256-way wdata muxes on ide_word_idx & ide_sd_lba)
    logic [2:0] ide_cmd_cls;
    logic       ide_cmd_is_wr, ide_cmd_is_dma;
    always_comb begin
        ide_cmd_cls    = 3'd0; // invalid/abort
        ide_cmd_is_wr  = (io_wdata[7:0] == 8'h30 || io_wdata[7:0] == 8'h31 ||
                          io_wdata[7:0] == 8'hC5 || io_wdata[7:0] == 8'hCA);
        ide_cmd_is_dma = (io_wdata[7:0] == 8'hC8 || io_wdata[7:0] == 8'hCA);
        unique case (io_wdata[7:0])
            8'h08, 8'h10, 8'h70, 8'h40, 8'h41, 8'hC6, 8'hE7, 8'hEF: ide_cmd_cls = 3'd1;
            8'h91: ide_cmd_cls = 3'd2;
            8'hE5: ide_cmd_cls = 3'd3;
            8'hEC: ide_cmd_cls = 3'd4;
            8'h20, 8'h21, 8'hC4, 8'hC8,
            8'h30, 8'h31, 8'hC5, 8'hCA: ide_cmd_cls = 3'd5;
            default: ;
        endcase
    end

    // -----------------------------------------------------------------------
    // Combinational ISA Read Mux
    // -----------------------------------------------------------------------
    always_comb begin
        io_handled = 1'b0;
        io_rdata   = 16'hFFFF;

        if (io_port == 16'h0398 || io_port == 16'h0399) begin
            logic [7:0] aip_val;
            if (aip_idx == 8'd0)      aip_val = 8'hA0;
            else if (aip_idx == 8'd1) aip_val = 8'h01;
            else if (aip_idx < 8'd64) aip_val = aip_byp_v ? aip_byp_d : aip_q;
            else                      aip_val = 8'h00;
            io_handled = 1'b1;
            io_rdata   = {8'h00, io_port[0] ? aip_val : aip_idx};
        end else if (cs_com1) begin
            io_handled = 1'b1;
            io_rdata   = {8'h00, rdata_com1};
        end else if (cs_com2) begin
            io_handled = 1'b1;
            io_rdata   = {8'h00, rdata_com2};
        end else if (cs_lpt) begin
            io_handled = 1'b1;
            unique case (io_port[1:0])
                2'd0: io_rdata = {8'h00, lpt_data};
                2'd1: io_rdata = {8'h00, 8'hDF};
                default: io_rdata = {8'h00, lpt_ctrl};
            endcase
        end else if (cs_fdc) begin
            io_handled = 1'b1;
            unique case (io_port[2:0])
                3'd0: io_rdata = {8'h00, irq_fdc ? 8'h80 : 8'h00};
                3'd1: io_rdata = 16'h0000;
                3'd2: io_rdata = {8'h00, fdc_dor};
                3'd4: io_rdata = {8'h00, fdc_msr};
                3'd5: io_rdata = {8'h00, (fdc_st == FDC_RESULT && fdc_res_idx < 4'd10) ? fdc_res_cur : 8'h00};
                3'd7: io_rdata = {8'h00, fdd_present ? 8'h00 : 8'h80};
                default: io_rdata = 16'h0000;
            endcase
        end else if (cs_ide2) begin
            io_handled = 1'b1;
            io_rdata   = 16'h0000;
        end else if (cs_ide_ctrl) begin
            io_handled = 1'b1;
            io_rdata   = {8'h00, (ide_present && ide_dh[4] == 1'b0) ? ide_status : 8'h00};
        end else if (cs_ide_cmd) begin
            io_handled = 1'b1;
            if (!ide_present || ide_dh[4] == 1'b1) begin
                io_rdata = 16'h0000;
            end else begin
                unique case (io_port[2:0])
                    3'd0: begin
                        if (io_is_16b)
                            io_rdata = ide_cur_word;
                        else
                            io_rdata = {8'h00, ide_pio_16b_hi ? ide_pio_hi_latch : ide_cur_word[15:8]};
                    end
                    3'd1: io_rdata = {8'h00, ide_err};
                    3'd2: io_rdata = {8'h00, ide_scnt};
                    3'd3: io_rdata = {8'h00, ide_snum};
                    3'd4: io_rdata = {8'h00, ide_cyll};
                    3'd5: io_rdata = {8'h00, ide_cylh};
                    3'd6: io_rdata = {8'h00, ide_dh};
                    3'd7: io_rdata = {8'h00, ide_status};
                endcase
            end
        end
    end

    // -----------------------------------------------------------------------
    // Sequential State Machine for AIP, FDC, and IDE
    // -----------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            aip_idx           <= 8'h00;
            aip_byp_v         <= 1'b0;
            lpt_data          <= 8'h00;
            lpt_ctrl          <= 8'h0C;

            fdc_dor           <= 8'h0C;
            fdc_locked        <= 1'b0;
            fdc_cmd_idx       <= 4'd0;
            fdc_res_idx       <= 4'd0;
            fdc_res_dumpreg   <= 1'b0;
            fdc_cyl           <= 8'd0;
            fdc_st0_pend      <= 8'hC0;
            fdc_sense_pend    <= 1'b0;
            fdc_rst_sense_cnt <= 3'd0;
            fdc_irq_r         <= 1'b0;
            fdc_st            <= FDC_IDLE;
            fdd_sd_rd         <= 1'b0;
            fdd_sd_wr         <= 1'b0;

            ide_heads         <= 5'd16;
            ide_spt           <= 8'd63;
            ide_err           <= 8'h01;
            ide_scnt          <= 8'h01;
            ide_snum          <= 8'h01;
            ide_cyll          <= 8'h00;
            ide_cylh          <= 8'h00;
            ide_dh            <= 8'hA0;
            ide_status        <= 8'h50; // DRDY | DSC
            ide_devctrl       <= 8'h00;
            ide_irq_r         <= 1'b0;
            ide_pio_16b_hi    <= 1'b0;
            ide_st            <= IDE_IDLE;
            ide_sd_rd         <= 1'b0;
            ide_sd_wr         <= 1'b0;
            ide_is_identify   <= 1'b0;
            ide_cur_is_wr     <= 1'b0;
            chs_step          <= 4'd0;
        end else begin
            logic fdc_done_ok;
            fdc_done_ok = 1'b0;

            // AIP Config Writes
            aip_byp_v <= aip_wr;
            if (aip_wr)
                aip_byp_d <= io_wdata[7:0];
            if (io_cs && io_we && io_port == 16'h0398)
                aip_idx <= io_wdata[7:0];

            // LPT1 Writes
            if (cs_lpt && io_we) begin
                if (io_port[1:0] == 2'd0) lpt_data <= io_wdata[7:0];
                if (io_port[1:0] == 2'd2) lpt_ctrl <= io_wdata[7:0];
            end

            // FDC State Machine
            if (cs_fdc && io_we && io_port[2:0] == 3'd2) begin
                if (!fdc_dor[2] && io_wdata[2]) begin
                    fdc_st            <= FDC_IDLE;
                    fdc_cmd_idx       <= 4'd0;
                    fdc_res_idx       <= 4'd0;
                    fdc_st0_pend      <= 8'hC0;
                    fdc_sense_pend    <= 1'b0;
                    fdc_rst_sense_cnt <= 3'd4;
                    fdc_irq_r         <= 1'b1;
                end else if (!io_wdata[2]) begin
                    fdc_irq_r         <= 1'b0;
                    fdc_rst_sense_cnt <= 3'd0;
                    fdc_sense_pend    <= 1'b0;
                    fdc_st            <= FDC_IDLE;
                    fdc_cmd_idx       <= 4'd0;
                end
                fdc_dor <= io_wdata[7:0];
            end

            unique case (fdc_st)
                FDC_IDLE: begin
                    if (cs_fdc && io_we && io_port[2:0] == 3'd5 && fdc_dor[2]) begin
                        logic [3:0] exp_l;
                        exp_l = (fdc_cmd_idx == 4'd0) ? fdc_expected_len(io_wdata[7:0]) : fdc_cmd_len;
                        if (fdc_cmd_idx < 4'd5)
                            fdc_cmd[fdc_cmd_idx[2:0]] <= io_wdata[7:0];
                        fdc_cmd_len <= exp_l;
                        if (fdc_cmd_idx + 4'd1 >= exp_l) begin
                            logic [7:0] op0;
                            op0 = (fdc_cmd_idx == 4'd0) ? io_wdata[7:0] : fdc_cmd[0];
                            fdc_cmd_idx     <= 4'd0;
                            fdc_res_idx     <= 4'd0;
                            fdc_res_dumpreg <= 1'b0;

                            unique case (op0 & 8'h1F)
                                8'h03, 8'h12, 8'h13: ;
                                8'h04: begin // SENSE DRIVE STATUS
                                    fdc_res0    <= {1'b0, fdd_ro, 1'b1, ((io_wdata[1:0] == 2'd1) && (fdc_cyl == 8'd0)), 1'b1, io_wdata[2:0]};
                                    fdc_res_len <= 4'd1;
                                    fdc_st      <= FDC_RESULT;
                                end
                                8'h07: begin // RECALIBRATE
                                    fdc_cyl        <= 8'd0;
                                    fdc_st0_pend   <= ((io_wdata[1:0] == 2'd1) ? 8'h20 : 8'h70) | {6'd0, io_wdata[1:0]};
                                    fdc_sense_pend <= 1'b1;
                                    fdc_irq_r      <= 1'b1;
                                end
                                8'h0E: begin // DUMPREG
                                    fdc_res_dumpreg <= 1'b1;
                                    fdc_res0        <= 8'h00;
                                    fdc_res1        <= fdc_cyl;
                                    fdc_res4        <= 8'h00;
                                    fdc_res5        <= 8'h00;
                                    fdc_res_len     <= 4'd10;
                                    fdc_st          <= FDC_RESULT;
                                end
                                8'h14: begin // LOCK / UNLOCK
                                    fdc_locked  <= op0[7];
                                    fdc_res0    <= {3'b000, op0[7], 4'b0000};
                                    fdc_res_len <= 4'd1;
                                    fdc_st      <= FDC_RESULT;
                                end
                                8'h0F: begin // SEEK
                                    fdc_cyl        <= io_wdata[7:0];
                                    fdc_st0_pend   <= 8'h20 | {5'd0, fdc_cmd[1][2:0]};
                                    fdc_sense_pend <= 1'b1;
                                    fdc_irq_r      <= 1'b1;
                                end
                                8'h08: begin // SENSE INTERRUPT STATUS
                                    fdc_irq_r <= 1'b0;
                                    if (fdc_rst_sense_cnt != 3'd0) begin
                                        logic [2:0] drv_idx;
                                        drv_idx            = 3'd4 - fdc_rst_sense_cnt;
                                        fdc_rst_sense_cnt <= fdc_rst_sense_cnt - 3'd1;
                                        fdc_res0          <= 8'hC0 | {6'd0, drv_idx[1:0]};
                                        fdc_res1          <= fdc_cyl;
                                        fdc_res_len       <= 4'd2;
                                    end else if (fdc_sense_pend) begin
                                        fdc_sense_pend <= 1'b0;
                                        fdc_res0       <= fdc_st0_pend;
                                        fdc_res1       <= fdc_cyl;
                                        fdc_res_len    <= 4'd2;
                                    end else begin
                                        fdc_res0    <= 8'h80;
                                        fdc_res_len <= 4'd1;
                                    end
                                    fdc_st <= FDC_RESULT;
                                end
                                8'h10: begin // VERSION -> 0x90 (82077AA)
                                    fdc_res0    <= 8'h90;
                                    fdc_res_len <= 4'd1;
                                    fdc_st      <= FDC_RESULT;
                                end
                                8'h0A: begin // READ ID
                                    if (!fdd_present || (io_wdata[1:0] != 2'd1)) begin
                                        fdc_res0 <= 8'h40 | {5'd0, io_wdata[2:0]};
                                        fdc_res1 <= 8'h05;
                                        fdc_res4 <= 8'h00;
                                    end else begin
                                        fdc_res0 <= {5'd0, io_wdata[2:0]};
                                        fdc_res1 <= 8'h00;
                                        fdc_res4 <= {7'd0, io_wdata[2]};
                                    end
                                    fdc_res5    <= 8'h01;
                                    fdc_res_len <= 4'd7;
                                    fdc_irq_r   <= 1'b1;
                                    fdc_st      <= FDC_RESULT;
                                end
                                8'h05, 8'h06, 8'h09, 8'h0C: begin // READ / WRITE DATA
                                    fdc_cyl      <= fdc_cmd[2];
                                    fdc_head     <= fdc_cmd[3];
                                    fdc_sec      <= fdc_cmd[4];
                                    fdc_is_write <= ((op0 & 8'h1F) == 8'h05) || ((op0 & 8'h1F) == 8'h09);
                                    if (!fdd_present || (fdc_cmd[1][1:0] != 2'd1)) begin
                                        fdc_res0    <= 8'h40 | {5'd0, fdc_cmd[1][2:0]};
                                        fdc_res1    <= 8'h05;
                                        fdc_res4    <= fdc_cmd[3];
                                        fdc_res5    <= fdc_cmd[4];
                                        fdc_res_len <= 4'd7;
                                        fdc_irq_r   <= 1'b1;
                                        fdc_st      <= FDC_RESULT;
                                    end else begin
                                        fdd_sd_lba_r <= fdd_init_lba;
                                        fdc_buf_idx  <= 9'd0;
                                        if (((op0 & 8'h1F) == 8'h05) || ((op0 & 8'h1F) == 8'h09)) begin
                                            fdc_st <= FDC_DMA_XFER;
                                        end else begin
                                            fdd_sd_rd <= 1'b1;
                                            fdc_st    <= FDC_SD_WAIT;
                                        end
                                    end
                                end
                                default: begin
                                    fdc_res0    <= 8'h80;
                                    fdc_res_len <= 4'd1;
                                    fdc_st      <= FDC_RESULT;
                                end
                            endcase
                        end else begin
                            fdc_cmd_idx <= fdc_cmd_idx + 4'd1;
                        end
                    end
                end

                FDC_SD_WAIT: begin
                    if (fdd_sd_ack) fdd_sd_rd <= 1'b0;
                    if (!fdd_sd_rd && !fdd_sd_ack) begin
                        fdc_buf_idx <= 9'd0;
                        fdc_st      <= FDC_DMA_XFER;
                    end
                end

                FDC_DMA_XFER: begin
                    if (fdc_dack) begin
                        if (dma_tc || fdc_buf_idx == 9'd511) begin
                            if (fdc_is_write) begin
                                fdd_sd_wr <= 1'b1;
                                fdc_st    <= FDC_SD_WRITE;
                            end else if (dma_tc) begin
                                fdc_done_ok = 1'b1;
                            end else begin
                                fdd_sd_lba_r <= fdd_sd_lba_r + 15'd1;
                                if (fdc_sec >= (fdd_is_9spt ? 8'd9 : 8'd18)) begin
                                    fdc_sec  <= 8'd1;
                                    fdc_head <= fdc_head ^ 8'd1;
                                    if (fdc_head[0]) fdc_cyl <= fdc_cyl + 8'd1;
                                end else begin
                                    fdc_sec <= fdc_sec + 8'd1;
                                end
                                fdd_sd_rd <= 1'b1;
                                fdc_st    <= FDC_SD_WAIT;
                            end
                        end else begin
                            fdc_buf_idx <= fdc_buf_idx + 9'd1;
                        end
                    end
                end

                FDC_SD_WRITE: begin
                    if (fdd_sd_ack) fdd_sd_wr <= 1'b0;
                    if (!fdd_sd_wr && !fdd_sd_ack)
                        fdc_done_ok = 1'b1;
                end

                FDC_RESULT: begin
                    if (cs_fdc && !io_we && io_port[2:0] == 3'd5) begin
                        fdc_irq_r <= 1'b0;
                        if (fdc_res_idx + 4'd1 >= fdc_res_len) begin
                            fdc_res_idx <= 4'd0;
                            fdc_st      <= FDC_IDLE;
                        end else begin
                            fdc_res_idx <= fdc_res_idx + 4'd1;
                        end
                    end
                end

                default: fdc_st <= FDC_IDLE;
            endcase

            if (fdc_done_ok) begin
                fdc_res_dumpreg <= 1'b0;
                fdc_res0        <= {5'd0, fdc_head[0], 2'b00};
                fdc_res1        <= 8'h00;
                fdc_res4        <= fdc_head;
                fdc_res5        <= fdc_sec + 8'd1;
                fdc_res_len     <= 4'd7;
                fdc_irq_r       <= 1'b1;
                fdc_st          <= FDC_RESULT;
            end

            // IDE / ATA-2 Controller State Machine
            if (cs_ide_cmd && !io_we && io_port[2:0] == 3'd7)
                ide_irq_r <= 1'b0;

            if (cs_ide_ctrl && io_we) begin
                if (!ide_devctrl[2] && io_wdata[2]) begin
                    ide_st          <= IDE_IDLE;
                    ide_is_identify <= 1'b0;
                    ide_status      <= 8'h50;
                    ide_err    <= 8'h01;
                    ide_scnt   <= 8'h01;
                    ide_snum   <= 8'h01;
                    ide_cyll   <= 8'h00;
                    ide_cylh   <= 8'h00;
                    ide_dh     <= 8'h00;
                    ide_irq_r  <= 1'b0;
                end
                ide_devctrl <= io_wdata[7:0];
            end

            begin
            logic       ide_widx_clr, ide_widx_inc;
            logic       ide_lba_ld;
            logic [1:0] ide_lba_sel; // 0=0, 1=LBA28, 2=ide_sd_lba_sum
            ide_widx_clr = 1'b0;
            ide_widx_inc = 1'b0;
            ide_lba_ld   = 1'b0;
            ide_lba_sel  = 2'd2;

            if (cs_ide_cmd && io_we && io_port[2:0] != 3'd0) begin
                unique case (io_port[2:0])
                    3'd1: ide_feat <= io_wdata[7:0];
                    3'd2: ide_scnt <= io_wdata[7:0];
                    3'd3: ide_snum <= io_wdata[7:0];
                    3'd4: ide_cyll <= io_wdata[7:0];
                    3'd5: ide_cylh <= io_wdata[7:0];
                    3'd6: ide_dh   <= io_wdata[7:0];
                    3'd7: begin
                        ide_irq_r <= 1'b0;
                        if (ide_present && ide_dh[4] == 1'b0) begin
                            unique case (ide_cmd_cls)
                                3'd1: begin
                                    ide_err    <= 8'h00;
                                    ide_status <= 8'h50;
                                    ide_irq_r  <= 1'b1;
                                end
                                3'd2: begin // INITIALIZE DEVICE PARAMETERS
                                    ide_heads  <= {1'b0, ide_dh[3:0]} + 5'd1;
                                    ide_spt    <= ide_scnt;
                                    ide_err    <= 8'h00;
                                    ide_status <= 8'h50;
                                    ide_irq_r  <= 1'b1;
                                end
                                3'd3: begin // CHECK POWER MODE
                                    ide_scnt   <= 8'hFF;
                                    ide_err    <= 8'h00;
                                    ide_status <= 8'h50;
                                    ide_irq_r  <= 1'b1;
                                end
                                3'd4: begin // IDENTIFY DRIVE (direct M10K ROM read)
                                    ide_err         <= 8'h00;
                                    ide_is_identify <= 1'b1;
                                    ide_widx_clr    = 1'b1;
                                    ide_pio_16b_hi  <= 1'b0;
                                    ide_status      <= 8'h58;
                                    ide_irq_r       <= 1'b1;
                                    ide_st          <= IDE_PIO_IN;
                                end
                                3'd5: begin // READ/WRITE SECTORS / MULTIPLE / DMA
                                    ide_err         <= 8'h00;
                                    ide_is_identify <= 1'b0;
                                    ide_cur_is_wr   <= ide_cmd_is_wr;
                                    ide_cur_is_dma  <= ide_cmd_is_dma;
                                    if (ide_dh[6]) begin
                                        ide_lba_ld  = 1'b1;
                                        ide_lba_sel = 2'd1;
                                        if (ide_cmd_is_wr) begin
                                            ide_widx_clr   = 1'b1;
                                            ide_pio_16b_hi <= 1'b0;
                                            ide_status     <= 8'h58;
                                            ide_st         <= ide_cmd_is_dma ? IDE_DMA_WR : IDE_PIO_OUT;
                                        end else begin
                                            ide_status <= 8'h80;
                                            ide_sd_rd  <= 1'b1;
                                            ide_st     <= IDE_SD_RD;
                                        end
                                    end else begin
                                        ide_status  <= 8'h80;
                                        ide_lba_ld  = 1'b1;
                                        ide_lba_sel = 2'd0;
                                        chs_step    <= 4'd0;
                                        chs_mul_sr  <= {ide_heads, 3'b000};
                                        ide_st      <= IDE_CHS_CALC;
                                    end
                                end
                                default: begin
                                    ide_err    <= 8'h04;
                                    ide_status <= 8'h51;
                                    ide_irq_r  <= 1'b1;
                                end
                            endcase
                        end
                    end
                    default: ;
                endcase
            end

            unique case (ide_st)
                IDE_CHS_CALC: begin
                    ide_lba_ld = 1'b1;
                    if (chs_step == 4'd5) begin
                        chs_trk     <= ide_sd_lba_sum[19:0];
                        ide_lba_sel = 2'd0;
                        chs_mul_sr  <= ide_spt;
                        chs_step    <= 4'd6;
                    end else if (chs_step == 4'd14) begin
                        if (ide_cur_is_wr) begin
                            ide_widx_clr   = 1'b1;
                            ide_pio_16b_hi <= 1'b0;
                            ide_status     <= 8'h58;
                            ide_st         <= ide_cur_is_dma ? IDE_DMA_WR : IDE_PIO_OUT;
                        end else begin
                            ide_sd_rd <= 1'b1;
                            ide_st    <= IDE_SD_RD;
                        end
                    end else begin
                        chs_mul_sr <= {chs_mul_sr[6:0], 1'b0};
                        chs_step   <= chs_step + 4'd1;
                    end
                end

                IDE_SD_RD: begin
                    if (ide_sd_ack) ide_sd_rd <= 1'b0;
                    if (!ide_sd_rd && !ide_sd_ack) begin
                        ide_widx_clr   = 1'b1;
                        ide_pio_16b_hi <= 1'b0;
                        ide_status     <= 8'h58;
                        if (ide_cur_is_dma) begin
                            ide_st <= IDE_DMA_RD;
                        end else begin
                            ide_irq_r <= 1'b1;
                            ide_st    <= IDE_PIO_IN;
                        end
                    end
                end

                IDE_PIO_IN: begin
                    if (cs_ide_cmd && !io_we && io_port[2:0] == 3'd0) begin
                        if (io_is_16b || ide_pio_16b_hi) begin
                            ide_pio_16b_hi <= 1'b0;
                            if (ide_word_idx == 8'd255) begin
                                if (ide_is_identify || ide_scnt == 8'd1) begin
                                    if (!ide_is_identify) ide_scnt <= 8'd0;
                                    ide_is_identify <= 1'b0;
                                    ide_status      <= 8'h50;
                                    ide_st          <= IDE_IDLE;
                                end else begin
                                    ide_scnt   <= ide_scnt_m1;
                                    ide_lba_ld = 1'b1;
                                    ide_status <= 8'h80;
                                    ide_sd_rd  <= 1'b1;
                                    ide_st     <= IDE_SD_RD;
                                end
                            end else begin
                                ide_widx_inc = 1'b1;
                            end
                        end else begin
                            ide_pio_hi_latch <= ide_cur_word[7:0];
                            ide_pio_16b_hi   <= 1'b1;
                        end
                    end
                end

                IDE_PIO_OUT: begin
                    if (cs_ide_cmd && io_we && io_port[2:0] == 3'd0) begin
                        if (io_is_16b || ide_pio_16b_hi) begin
                            ide_pio_16b_hi <= 1'b0;
                            if (ide_word_idx == 8'd255) begin
                                ide_status <= 8'h80;
                                ide_sd_wr  <= 1'b1;
                                ide_st     <= IDE_SD_WR;
                            end else begin
                                ide_widx_inc = 1'b1;
                            end
                        end else begin
                            ide_pio_16b_hi <= 1'b1;
                        end
                    end
                end

                IDE_DMA_RD: begin
                    if (ide_dack) begin
                        if (ide_word_idx == 8'd255) begin
                            if (ide_scnt == 8'd1 || dma_tc) begin
                                ide_scnt   <= 8'd0;
                                ide_status <= 8'h50;
                                ide_irq_r  <= 1'b1;
                                ide_st     <= IDE_IDLE;
                            end else begin
                                ide_scnt   <= ide_scnt_m1;
                                ide_lba_ld = 1'b1;
                                ide_status <= 8'h80;
                                ide_sd_rd  <= 1'b1;
                                ide_st     <= IDE_SD_RD;
                            end
                        end else begin
                            ide_widx_inc = 1'b1;
                        end
                    end
                end

                IDE_DMA_WR: begin
                    if (ide_dack) begin
                        if (ide_word_idx == 8'd255) begin
                            ide_status <= 8'h80;
                            ide_sd_wr  <= 1'b1;
                            ide_st     <= IDE_SD_WR;
                        end else begin
                            ide_widx_inc = 1'b1;
                        end
                    end
                end

                IDE_SD_WR: begin
                    if (ide_sd_ack) ide_sd_wr <= 1'b0;
                    if (!ide_sd_wr && !ide_sd_ack) begin
                        if (ide_scnt == 8'd1) begin
                            ide_scnt   <= 8'd0;
                            ide_status <= 8'h50;
                            ide_irq_r  <= 1'b1;
                            ide_st     <= IDE_IDLE;
                        end else begin
                            ide_scnt     <= ide_scnt_m1;
                            ide_lba_ld   = 1'b1;
                            ide_widx_clr = 1'b1;
                            ide_status   <= 8'h58;
                            if (ide_cur_is_dma) begin
                                ide_st <= IDE_DMA_WR;
                            end else begin
                                ide_irq_r <= 1'b1;
                                ide_st    <= IDE_PIO_OUT;
                            end
                        end
                    end
                end

                default: ;
            endcase

            if (ide_widx_clr)      ide_word_idx <= 8'd0;
            else if (ide_widx_inc) ide_word_idx <= ide_word_idx_p1;

            if (ide_lba_ld) begin
                unique case (ide_lba_sel)
                    2'd0:    ide_sd_lba <= 32'd0;
                    2'd1:    ide_sd_lba <= {4'h0, ide_dh[3:0], ide_cylh, ide_cyll, ide_snum};
                    default: ide_sd_lba <= ide_sd_lba_sum;
                endcase
            end
            end
        end
    end

    initial begin
        for (int i = 0; i < 5; i++) fdc_cmd[i] = 8'h00;
        for (int i = 0; i < 256; i++) ide_id_rom[i] = 16'h0000;
        ide_id_rom[0]  = 16'h4000;
        ide_id_rom[1]  = 16'h0004;
        for (int i = 10; i <= 13; i++) ide_id_rom[i] = 16'h3030;
        for (int i = 14; i <= 19; i++) ide_id_rom[i] = 16'h2020;
        for (int i = 23; i <= 26; i++) ide_id_rom[i] = 16'h312E;
        ide_id_rom[27] = 16'h4265; ide_id_rom[28] = 16'h426F;
        ide_id_rom[29] = 16'h7820; ide_id_rom[30] = 16'h4D69;
        ide_id_rom[31] = 16'h5354; ide_id_rom[32] = 16'h6572;
        ide_id_rom[33] = 16'h2049; ide_id_rom[34] = 16'h4445;
        for (int i = 35; i <= 46; i++) ide_id_rom[i] = 16'h2020;
        ide_id_rom[47] = 16'h1080;
        ide_id_rom[49] = 16'h0003;
        ide_id_rom[53] = 16'h0300;
        ide_id_rom[54] = 16'h0004;
        ide_id_rom[63] = 16'h0704;
    end

endmodule
