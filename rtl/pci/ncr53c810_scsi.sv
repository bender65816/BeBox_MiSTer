// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  ncr53c810_scsi.sv -- NCR / Symbios 53C810 PCI Fast-SCSI-2 SCRIPTS I/O
//                       Processor (PCI 00:0c.0, 1000:0001) + Integrated
//                       Virtual SCSI-2 Disk (ID 0) & Toshiba CD-ROM (ID 3)
//
//  References:
//    - NCR / Symbios Logic PCI-SCSI I/O Processor 53C810 Data Manual
//    - NCR SCRIPTS Processor Programming Guide
//    - ANSI X3.131-1994 Small Computer System Interface-2 (SCSI-2)
//============================================================================

module ncr53c810_scsi #(
    parameter int CLK_HZ = 33_333_333
)(
    input  logic        clk,
    input  logic        pwr_rst,
    input  logic        rst,

    // PCI Type 0 Configuration Space (Dev 12, Func 0; 0x80..0xFF mirrors regs!)
    input  logic        cfg_req,
    input  logic        cfg_we,
    input  logic  [7:0] cfg_reg,
    input  logic  [3:0] cfg_be,
    input  logic [31:0] cfg_wdata,    // Little-endian PCI dword
    output logic [31:0] cfg_rdata,    // Little-endian PCI dword
    output logic        cfg_ack,

    output logic        pci_io_en,
    output logic        pci_mem_en,
    output logic [31:8] io_bar_base,
    output logic [31:8] mem_bar_base,
    output logic        scsi_irq,     // Connects to Be Interrupt Source bit 21 (PPC bit 10)

    // Operating Register Window (0x00..0x7F via BAR0 I/O or BAR1 MMIO, Big-Endian lanes!)
    input  logic        reg_cs,
    input  logic        reg_we,
    input  logic  [6:0] reg_addr,     // Dword-aligned 0x00..0x7C
    input  logic  [3:0] reg_be,       // Big-endian [3]=+0, [2]=+1, [1]=+2, [0]=+3
    input  logic [31:0] reg_wdata,    // Big-endian {byte0, byte1, byte2, byte3}
    output logic [31:0] reg_rdata,    // Big-endian {byte0, byte1, byte2, byte3}

    // 32-bit PCI Bus-Master DMA Interface (Byte-Address Invariant Big-Endian Dword)
    output logic        bm_req,
    output logic        bm_we,
    output logic [31:0] bm_addr,
    output logic  [3:0] bm_be,        // [3]=addr+0 .. [0]=addr+3
    output logic [31:0] bm_wdata_be,
    input  logic        bm_ack,
    input  logic        bm_rvalid,
    input  logic [31:0] bm_rdata_be,

    // MiSTer Virtual Drives: VD0 = SCSI ID 0 Hard Disk, VD1 = SCSI ID 3 CD-ROM
    input  logic        hdd_mounted,
    input  logic        hdd_readonly,
    input  logic [63:0] hdd_img_size,
    output logic [31:0] hdd_sd_lba,
    output logic  [5:0] hdd_sd_blk_cnt,
    output logic        hdd_sd_rd,
    output logic        hdd_sd_wr,
    input  logic        hdd_sd_ack,
    output logic  [7:0] hdd_sd_buff_din,

    input  logic        cd_mounted,
    input  logic [63:0] cd_img_size,
    output logic [31:0] cd_sd_lba,
    output logic  [5:0] cd_sd_blk_cnt,
    output logic        cd_sd_rd,
    input  logic        cd_sd_ack,

    input  logic [11:0] sd_buff_addr,
    input  logic  [7:0] sd_buff_dout,
    input  logic        sd_buff_wr,

    output logic signed [15:0] cdda_l,
    output logic signed [15:0] cdda_r,
    output logic        disk_act
);

    // -----------------------------------------------------------------------
    // Register Offsets (NCR 53C810 Data Manual)
    // -----------------------------------------------------------------------
    localparam logic [6:0]
        R_SCNTL0   = 7'h00, R_SCNTL1   = 7'h01, R_SCNTL2   = 7'h02, R_SCNTL3   = 7'h03,
        R_SCID     = 7'h04, R_SXFER    = 7'h05, R_SDID     = 7'h06, R_GPREG    = 7'h07,
        R_SFBR     = 7'h08, R_SOCL     = 7'h09, R_SSID     = 7'h0A, R_SBCL     = 7'h0B,
        R_DSTAT    = 7'h0C, R_SSTAT0   = 7'h0D, R_SSTAT1   = 7'h0E, R_SSTAT2   = 7'h0F,
        R_DSA      = 7'h10, R_ISTAT    = 7'h14,
        R_CTEST0   = 7'h18, R_CTEST1   = 7'h19, R_CTEST2   = 7'h1A, R_CTEST3   = 7'h1B,
        R_TEMP     = 7'h1C, R_DFIFO    = 7'h20, R_CTEST4   = 7'h21, R_CTEST5   = 7'h22,
        R_CTEST6   = 7'h23, R_DBC      = 7'h24, R_DCMD     = 7'h27, R_DNAD     = 7'h28,
        R_DSP      = 7'h2C, R_DSPS     = 7'h30, R_SCRATCHA = 7'h34, R_DMODE    = 7'h38,
        R_DIEN     = 7'h39, R_DWT      = 7'h3A, R_DCNTL    = 7'h3B,
        R_SIEN0    = 7'h40, R_SIEN1    = 7'h41, R_SIST0    = 7'h42, R_SIST1    = 7'h43,
        R_SLPAR    = 7'h44, R_MACNTL   = 7'h46, R_GPCNTL   = 7'h47, R_STIME0   = 7'h48,
        R_STIME1   = 7'h49, R_RESPID   = 7'h4A, R_STEST0   = 7'h4C, R_STEST1   = 7'h4D,
        R_STEST2   = 7'h4E, R_STEST3   = 7'h4F, R_SIDL     = 7'h50, R_SODL     = 7'h54,
        R_SBDL     = 7'h58, R_SCRATCHB = 7'h5C;

    localparam logic [7:0]
        DSTAT_IID  = 8'h01, DSTAT_SIR  = 8'h04, DSTAT_SSI  = 8'h08, DSTAT_ABRT = 8'h10,
        SIST0_RST  = 8'h02, SIST0_UDC  = 8'h04, SIST0_RSL  = 8'h10, SIST0_CMP  = 8'h40,
        SIST0_MA   = 8'h80, SIST1_STO  = 8'h04;

    // SCSI Bus Phases ([2]=MSG, [1]=C/D, [0]=I/O)
    localparam logic [2:0]
        PH_DATA_OUT = 3'b000,
        PH_DATA_IN  = 3'b001,
        PH_CMD      = 3'b010,
        PH_STATUS   = 3'b011,
        PH_MSG_OUT  = 3'b110,
        PH_MSG_IN   = 3'b111;

    // -----------------------------------------------------------------------
    // PCI Config State
    // -----------------------------------------------------------------------
    logic [15:0] pci_cmd;
    logic [31:8] bar0_io;
    logic [31:8] bar1_mem;
    logic  [7:0] pci_lat, pci_iline;

    assign pci_io_en    = pci_cmd[0];
    assign pci_mem_en   = pci_cmd[1];
    wire   pci_bm_en    = pci_cmd[2];
    assign io_bar_base  = bar0_io;
    assign mem_bar_base = bar1_mem;
    logic  cfg_reg_rd_rdy;
    assign cfg_ack      = cfg_req && (cfg_we || !cfg_reg[7] || cfg_reg_rd_rdy);

    // -----------------------------------------------------------------------
    // 53C810 Operating Registers (Active HW Regs + Byte-Enabled 32x32 M10K Bank)
    // -----------------------------------------------------------------------
    // Passive read/write operating & scratchpad registers in 1 byte-enabled 32x32 M10K
    (* ramstyle = "M10K" *) logic [3:0][7:0] reg_ram [0:31];
    logic [3:0][7:0] reg_ram_q;
    wire [7:0] mlab_q0 = reg_ram_q[0];
    wire [7:0] mlab_q1 = reg_ram_q[1];
    wire [7:0] mlab_q2 = reg_ram_q[2];
    wire [7:0] mlab_q3 = reg_ram_q[3];
    logic       host_rd_rdy, sc_rd_rdy, sc_mm_rdy;
    logic [4:0] mlab_v0; // dw: [0]=0(scntl0), [1]=1(scid), [2]=6(ctest0), [3]=14(dmode), [4]=18(stime0)
    logic [3:0] mlab_v1; // dw: [0]=0(scntl1), [1]=2(socl), [2]=8(ctest4), [3]=18(stime1)
    logic [4:0] mlab_v2; // dw: [0]=8(ctest5), [1]=14(dwt), [2]=17(macntl), [3]=18(respid), [4]=19(stest2)
    logic [3:0] mlab_v3; // dw: [0]=1(gpreg),  [1]=6(ctest3), [2]=17(gpcntl), [3]=19(stest3)

    // Live architectural control & status registers (reset on rst and ISTAT.SRST)
    logic        r_scntl0_trg;
    logic        r_scntl1_con, r_scntl1_rst;
    logic        r_scntl2_sdu;
    logic  [7:0] r_scntl3, r_sxfer;
    logic  [2:0] r_sdid;
    logic  [7:0] r_sfbr;
    logic  [3:0] r_dstat_bits;  // {ABRT[4], SSI[3], SIR[2], IID[0]}
    logic        r_istat_abrt, r_istat_srst, r_istat_sigp, r_istat_sem, r_istat_intf;
    logic  [6:0] r_dfifo;
    logic        r_dmode_siom, r_dmode_diom, r_dmode_man;
    logic  [5:0] r_dien_bits;   // {[6:2], [0]}
    logic  [2:0] r_dcntl_bits;  // {[4], [3], [0]}
    logic  [7:0] r_sien0;
    logic  [2:0] r_sien1;
    logic  [3:0] r_sist0_bits;  // {MA[7], CMP[6], UDC[2], RST[1]}
    logic        r_sist1_sto;   // {STO[2]}
    logic  [3:0] stacked_dstat_bits;
    logic  [3:0] stacked_sist0_bits;
    logic        stacked_sist1_sto;

    // Datapath / SCRIPTS pointer registers (cleared to 0 on RST and ISTAT.SRST per 53C810 Data Manual Ch. 5)
    logic [31:0] r_dsa, r_temp, r_dnad, r_dsp, r_dsps;
    logic [23:0] r_dbc;
    logic  [7:0] r_dcmd, r_sidl, r_sodl;

    initial begin
        for (int i = 0; i < 32; i++)
            reg_ram[i] = 32'h0000_0000;
    end

    logic [3:0] m10k_we_w;
    logic [4:0] m10k_wa_w;
    logic [7:0] m10k_wd0_w, m10k_wd1_w, m10k_wd2_w, m10k_wd3_w;
    logic [4:0] mux_rd_dw;

    always_ff @(posedge clk) begin
        if (m10k_we_w[0]) reg_ram[m10k_wa_w][0] <= m10k_wd0_w;
        if (m10k_we_w[1]) reg_ram[m10k_wa_w][1] <= m10k_wd1_w;
        if (m10k_we_w[2]) reg_ram[m10k_wa_w][2] <= m10k_wd2_w;
        if (m10k_we_w[3]) reg_ram[m10k_wa_w][3] <= m10k_wd3_w;
        reg_ram_q <= reg_ram[mux_rd_dw];
    end

    logic       dma_irq;
    logic [1:0] scsi_irq_latch;
    logic       scripts_running;
    logic       scripts_carry;

    // Internal Virtual SCSI Bus Wires
    logic       s_bsy, s_sel, s_req, s_ack, s_atn, s_rst;
    logic [2:0] s_phase;
    logic [7:0] s_data_t2i; // Target -> Initiator data

    wire [7:0] r_dstat       = {3'b000, r_dstat_bits[3:1], 1'b0, r_dstat_bits[0]};
    wire [7:0] r_dien        = {1'b0, r_dien_bits[5:1], 1'b0, r_dien_bits[0]};
    wire [7:0] r_sist0       = {r_sist0_bits[3:2], 3'b000, r_sist0_bits[1:0], 1'b0};
    wire [7:0] r_sist1       = {5'd0, r_sist1_sto, 2'b00};
    wire [7:0] stacked_dstat = {3'b000, stacked_dstat_bits[3:1], 1'b0, stacked_dstat_bits[0]};
    wire [7:0] stacked_sist0 = {stacked_sist0_bits[3:2], 3'b000, stacked_sist0_bits[1:0], 1'b0};

    wire scsi_pend = (scsi_irq_latch != 2'b00) || (r_sist0_bits[3] || (r_sist0_bits[1:0] != 2'b00)) || r_sist1_sto;
    assign scsi_irq = dma_irq || (scsi_irq_latch != 2'b00) || r_istat_intf;

    function automatic logic [31:0] bswap32(input logic [31:0] v);
        return {v[7:0], v[15:8], v[23:16], v[31:24]};
    endfunction

    wire        host_reg_acc = (cfg_req && cfg_reg[7]) || reg_cs;
    wire        host_reg_we  = (cfg_req && cfg_reg[7]) ? cfg_we : reg_we;
    wire        host_reg_rd  = host_reg_acc && !host_reg_we;
    wire        host_reg_wr  = host_reg_acc &&  host_reg_we;
    wire  [4:0] h_dw         = (cfg_req && cfg_reg[7]) ? cfg_reg[6:2] : reg_addr[6:2];
    wire  [3:0] h_be_le      = (cfg_req && cfg_reg[7]) ? cfg_be : {reg_be[0], reg_be[1], reg_be[2], reg_be[3]};
    wire [31:0] h_wd_le      = (cfg_req && cfg_reg[7]) ? cfg_wdata : bswap32(reg_wdata);
    wire        srst_now     = host_reg_wr && h_be_le[0] && (h_dw == 5'd5) && h_wd_le[6];
    wire        core_rst     = rst || srst_now;
    wire  [6:0] sc_rreg_addr;
    assign      mux_rd_dw    = host_reg_rd ? h_dw : sc_rreg_addr[6:2];

    // Lane-partitioned combinational read muxes (active regs + MLAB passive bank)
    logic [7:0] host_rb0, host_rb1, host_rb2, host_rb3;
    always_comb begin
        logic m0_ok, m1_ok, m2_ok, m3_ok;
        // Constant-bit membership + reset-valid decode for MLAB passive registers
        unique case (mux_rd_dw)
            5'd0:  begin m0_ok = mlab_v0[0]; m1_ok = mlab_v1[0]; m2_ok = 1'b0;       m3_ok = 1'b0;       end
            5'd1:  begin m0_ok = mlab_v0[1]; m1_ok = 1'b0;       m2_ok = 1'b0;       m3_ok = mlab_v3[0]; end
            5'd2:  begin m0_ok = 1'b0;       m1_ok = mlab_v1[1]; m2_ok = 1'b0;       m3_ok = 1'b0;       end
            5'd6:  begin m0_ok = mlab_v0[2]; m1_ok = 1'b0;       m2_ok = 1'b0;       m3_ok = mlab_v3[1]; end
            5'd8:  begin m0_ok = 1'b0;       m1_ok = mlab_v1[2]; m2_ok = mlab_v2[0]; m3_ok = 1'b0;       end
            5'd13,
            5'd23: begin m0_ok = 1'b1;       m1_ok = 1'b1;       m2_ok = 1'b1;       m3_ok = 1'b1;       end
            5'd14: begin m0_ok = mlab_v0[3]; m1_ok = 1'b0;       m2_ok = mlab_v2[1]; m3_ok = 1'b0;       end
            5'd17: begin m0_ok = 1'b0;       m1_ok = 1'b0;       m2_ok = mlab_v2[2]; m3_ok = mlab_v3[2]; end
            5'd18: begin m0_ok = mlab_v0[4]; m1_ok = mlab_v1[3]; m2_ok = mlab_v2[3]; m3_ok = 1'b0;       end
            5'd19: begin m0_ok = 1'b0;       m1_ok = 1'b0;       m2_ok = mlab_v2[4]; m3_ok = mlab_v3[3]; end
            default: begin m0_ok = 1'b0;     m1_ok = 1'b0;       m2_ok = 1'b0;       m3_ok = 1'b0;       end
        endcase

        unique case (mux_rd_dw)
            5'd0:  host_rb0 = {m0_ok ? mlab_q0[7:1] : 7'd0, r_scntl0_trg};
            5'd2:  host_rb0 = r_sfbr;
            5'd3:  host_rb0 = r_dstat | 8'h80; // R_DSTAT: DFE=1
            5'd4:  host_rb0 = r_dsa[7:0];
            5'd5:  host_rb0 = {r_istat_abrt, r_istat_srst, r_istat_sigp, r_istat_sem,
                               r_scntl1_con, r_istat_intf, scsi_pend, (r_dstat_bits != 4'd0)};
            5'd7:  host_rb0 = r_temp[7:0];
            5'd8:  host_rb0 = {1'b0, r_dfifo};
            5'd9:  host_rb0 = r_dbc[7:0];
            5'd10: host_rb0 = r_dnad[7:0];
            5'd11: host_rb0 = r_dsp[7:0];
            5'd12: host_rb0 = r_dsps[7:0];
            5'd16: host_rb0 = r_sien0;
            5'd19: host_rb0 = 8'h02 | ((r_sxfer[3:0] != 4'd0) ? 8'h00 : 8'h01); // R_STEST0
            5'd20: host_rb0 = r_sidl;
            5'd21: host_rb0 = r_sodl;
            5'd22: host_rb0 = s_data_t2i; // R_SBDL
            default: host_rb0 = m0_ok ? mlab_q0 : 8'h00;
        endcase

        unique case (mux_rd_dw)
            5'd0:  host_rb1 = {m1_ok ? mlab_q1[7:5] : 3'd0, r_scntl1_con, m1_ok ? mlab_q1[3:0] : 4'd0};
            5'd1:  host_rb1 = r_sxfer;
            5'd3:  host_rb1 = s_rst ? 8'h02 : 8'h00; // R_SSTAT0
            5'd4:  host_rb1 = r_dsa[15:8];
            5'd6:  host_rb1 = 8'hF0; // R_CTEST1
            5'd7:  host_rb1 = r_temp[15:8];
            5'd9:  host_rb1 = r_dbc[15:8];
            5'd10: host_rb1 = r_dnad[15:8];
            5'd11: host_rb1 = r_dsp[15:8];
            5'd12: host_rb1 = r_dsps[15:8];
            5'd14: host_rb1 = r_dien;
            5'd16: host_rb1 = {5'd0, r_sien1};
            default: host_rb1 = m1_ok ? mlab_q1 : 8'h00;
        endcase

        unique case (mux_rd_dw)
            5'd0:  host_rb2 = {r_scntl2_sdu, 7'd0};
            5'd1:  host_rb2 = {5'd0, r_sdid};
            5'd3:  host_rb2 = {5'd0, s_phase}; // R_SSTAT1
            5'd4:  host_rb2 = r_dsa[23:16];
            5'd6:  host_rb2 = {1'b0, r_istat_sigp, pci_io_en, pci_mem_en, 4'b0001}; // R_CTEST2
            5'd7:  host_rb2 = r_temp[23:16];
            5'd9:  host_rb2 = r_dbc[23:16];
            5'd10: host_rb2 = r_dnad[23:16];
            5'd11: host_rb2 = r_dsp[23:16];
            5'd12: host_rb2 = r_dsps[23:16];
            5'd16: host_rb2 = r_sist0;
            default: host_rb2 = m2_ok ? mlab_q2 : 8'h00;
        endcase

        unique case (mux_rd_dw)
            5'd0:  host_rb3 = r_scntl3;
            5'd2:  host_rb3 = {s_req, s_ack, s_bsy, s_sel, s_atn, s_phase}; // R_SBCL
            5'd4:  host_rb3 = r_dsa[31:24];
            5'd6:  host_rb3 = 8'h10 | (m3_ok ? mlab_q3 : 8'h00); // R_CTEST3 (Rev 1)
            5'd7:  host_rb3 = r_temp[31:24];
            5'd9:  host_rb3 = r_dcmd;
            5'd10: host_rb3 = r_dnad[31:24];
            5'd11: host_rb3 = r_dsp[31:24];
            5'd12: host_rb3 = r_dsps[31:24];
            5'd14: host_rb3 = {3'b000, r_dcntl_bits[2:1], 2'b00, r_dcntl_bits[0]};
            5'd16: host_rb3 = r_sist1;
            5'd17: host_rb3 = m3_ok ? mlab_q3 : 8'h03; // R_GPCNTL resets to 0x03
            default: host_rb3 = m3_ok ? mlab_q3 : 8'h00;
        endcase

        reg_rdata = {host_rb0, host_rb1, host_rb2, host_rb3};
    end

    always_comb begin
        cfg_rdata = 32'h0000_0000;
        if (cfg_reg[7]) begin
            // 0x80..0xFF mirrors operating registers 0x00..0x7F in little-endian PCI order!
            cfg_rdata = {host_rb3, host_rb2, host_rb1, host_rb0};
        end else begin
            unique case (cfg_reg[6:2])
                5'h00: cfg_rdata = 32'h0001_1000; // Symbios/NCR 53C810
                5'h01: cfg_rdata = {16'h0200, pci_cmd};
                5'h02: cfg_rdata = 32'h0100_0001; // SCSI controller, rev 1
                5'h03: cfg_rdata = {16'h0000, pci_lat, 8'h00};
                5'h04: cfg_rdata = {bar0_io,  8'h01}; // 256B I/O BAR0
                5'h05: cfg_rdata = {bar1_mem, 8'h00}; // 256B MMIO BAR1
                5'h0F: cfg_rdata = {24'h00_0100, pci_iline}; // INTA#
                default: cfg_rdata = 32'h0000_0000;
            endcase
        end
    end

    // -----------------------------------------------------------------------
    // Virtual SCSI-2 Target Subsystem (ID 0 = Hard Disk, ID 3 = Toshiba CD-ROM)
    // -----------------------------------------------------------------------
    logic        hdd_present;
    logic        hdd_ro;
    logic [31:0] hdd_sectors;
    logic        cd_present;
    logic        cd_media_loaded;
    logic        cd_eject_req;
    logic        cd_load_val;
    logic [31:0] cd_sectors_512;
    logic  [1:0] cd_blk_mode;  // 0 = 2048, 1 = 512, 2 = 2352
    logic  [7:0] cd_med_type;
    logic  [7:0] cd_density;

    // Persist mounted disk presence & tray state across warm/OSD resets and ROM downloads
    always_ff @(posedge clk) begin
        if (pwr_rst) begin
            hdd_present     <= 1'b0;
            hdd_ro          <= 1'b0;
            hdd_sectors     <= 32'd0;
            cd_present      <= 1'b0;
            cd_media_loaded <= 1'b0;
            cd_sectors_512  <= 32'd0;
        end else begin
            if (hdd_mounted) begin
                hdd_present <= (hdd_img_size != 64'd0);
                hdd_ro      <= hdd_readonly;
                hdd_sectors <= hdd_img_size[40:9];
            end
            if (cd_mounted) begin
                cd_present      <= (cd_img_size != 64'd0);
                cd_media_loaded <= (cd_img_size != 64'd0);
                cd_sectors_512  <= cd_img_size[40:9];
            end else if (cd_eject_req) begin
                cd_media_loaded <= cd_load_val && cd_present;
            end
        end
    end

    (* syn_encoding = "user" *) typedef enum logic [3:0] {
        T_BUS_FREE   = 4'd0,
        T_MSG_OUT    = 4'd1,
        T_CMD        = 4'd2,
        T_EXEC_CDB   = 4'd3,
        T_SD_RD_WAIT = 4'd4,
        T_DATA_IN    = 4'd5,
        T_DATA_OUT   = 4'd6,
        T_SD_WR_WAIT = 4'd7,
        T_STATUS     = 4'd8,
        T_MSG_IN     = 4'd9,
        T_WAIT_REL   = 4'd10,
        T_CDDA_WAIT  = 4'd11
    } tgt_st_t;

    tgt_st_t     t_st;
    logic  [2:0] t_id;
    logic  [7:0] t_cdb [0:9];
    logic        t_cdb11_b6;
    logic  [3:0] t_cdb_idx, t_cdb_len;
    logic        t_status_chk;
    logic  [1:0] t_sense_key   [2]; // Encoded per-target sense key (0 = ID0, 1 = ID3)
    logic  [2:0] t_sense_asc   [2]; // Encoded per-target ASC

    localparam logic [1:0]
        SK_OK = 2'd0, SK_NRDY = 2'd1, SK_ILL = 2'd2, SK_WP = 2'd3;
    localparam logic [2:0]
        ASC_OK = 3'd0, ASC_INVOP = 3'd1, ASC_LBA = 3'd2, ASC_INVFLD = 3'd3,
        ASC_LUN = 3'd4, ASC_WP = 3'd5, ASC_NOMED = 3'd6, ASC_ILLTRK = 3'd7;

    function automatic logic [7:0] decode_sense_key(input logic [1:0] k);
        unique case (k)
            SK_OK:   return 8'h00;
            SK_NRDY: return 8'h02;
            SK_ILL:  return 8'h05;
            SK_WP:   return 8'h07;
        endcase
    endfunction

    function automatic logic [7:0] decode_sense_asc(input logic [2:0] a);
        unique case (a)
            ASC_OK:     return 8'h00;
            ASC_INVOP:  return 8'h20;
            ASC_LBA:    return 8'h21;
            ASC_INVFLD: return 8'h24;
            ASC_LUN:    return 8'h25;
            ASC_WP:     return 8'h27;
            ASC_NOMED:  return 8'h3A;
            ASC_ILLTRK: return 8'h64;
        endcase
    endfunction

    function automatic logic [1:0] encode_sense_key(input logic [7:0] k);
        case (k)
            8'h02:   return SK_NRDY;
            8'h05:   return SK_ILL;
            8'h07:   return SK_WP;
            default: return SK_OK;
        endcase
    endfunction

    function automatic logic [2:0] encode_sense_asc(input logic [7:0] a);
        case (a)
            8'h20:   return ASC_INVOP;
            8'h21:   return ASC_LBA;
            8'h24:   return ASC_INVFLD;
            8'h25:   return ASC_LUN;
            8'h27:   return ASC_WP;
            8'h3A:   return ASC_NOMED;
            8'h64:   return ASC_ILLTRK;
            default: return ASC_OK;
        endcase
    endfunction

    (* ramstyle = "M10K" *) logic [7:0] scsi_buf [0:4095];
    logic [12:0] t_buf_idx, t_buf_len;
    logic [31:0] t_sd_lba_cur;
    logic [23:0] t_sd_blks_rem;
    logic  [3:0] t_cur_burst;
    logic        t_from_disk;
    logic        t_verify_only;
    logic        t_dae_mode;
    logic        t_a8_step;
    logic  [2:0] t_a8_sub;
    logic [19:0] t_a8_acc;
    logic  [2:0] t_dae_part;
    logic  [7:0] msel_b2, msel_bdlen;
    logic        msel_b9_zero;
    logic  [1:0] msel_b10_code;
    logic  [5:0] msel_pcode;
    logic        mp0e_we_pulse, mp0e_sotc_lat;
    logic  [3:0] mp0e_p0_sel_lat, mp0e_p1_sel_lat;
    logic  [7:0] mp0e_p0_vol_lat, mp0e_p1_vol_lat;
    logic        mp0e_sotc;
    logic  [3:0] mp0e_p0_sel, mp0e_p1_sel;
    logic  [7:0] mp0e_p0_vol, mp0e_p1_vol;

    // Foreground vs Background (TOC / Redbook CD-DA) VD1 Arbitration
    logic [31:0] bg_cd_sd_lba;
    logic        fg_cd_sd_rd,  bg_cd_sd_rd, bg_cd_active;
    logic        cdda_cmd_req, cdda_stop_trig, cdda_cmd_done, cdda_cmd_err;
    logic  [7:0] cdda_sense_key, cdda_sense_asc;
    logic  [9:0] cdda_resp_len;
    logic        cdda_resp_we;
    logic  [8:0] cdda_resp_addr;
    logic  [7:0] cdda_resp_data;

    wire [3:0] t_burst_m1     = t_cur_burst - 4'd1;
    assign     hdd_sd_lba     = t_sd_lba_cur;
    assign     hdd_sd_blk_cnt = (hdd_sd_rd || (hdd_sd_ack && !hdd_sd_wr)) ? {2'd0, t_burst_m1} : 6'd0;
    assign     cd_sd_lba      = bg_cd_active ? bg_cd_sd_lba : t_sd_lba_cur;
    assign     cd_sd_blk_cnt  = bg_cd_active ? 6'd0 : {2'd0, t_burst_m1};
    assign     cd_sd_rd       = bg_cd_active ? bg_cd_sd_rd  : fg_cd_sd_rd;

    // Procedural buffer write from CDB response generator or SD card or SCSI DATA OUT
    logic        t_gen_we;
    logic  [8:0] t_gen_addr;
    logic  [7:0] t_gen_data;
    logic        t_dout_we;
    logic  [8:0] t_dout_addr;
    logic  [7:0] t_dout_data;

    logic        scsi_buf_we;
    logic [11:0] scsi_buf_waddr, scsi_buf_raddr;
    logic  [7:0] scsi_buf_wdata, scsi_buf_q;

    always_comb begin
        scsi_buf_we    = 1'b1;
        scsi_buf_waddr = {3'b000, t_dout_addr};
        scsi_buf_wdata = t_dout_data;
        if (sd_buff_wr && (hdd_sd_ack || (cd_sd_ack && !bg_cd_active))) begin
            scsi_buf_waddr = sd_buff_addr;
            scsi_buf_wdata = sd_buff_dout;
        end else if (cdda_resp_we) begin
            scsi_buf_waddr = {3'b000, cdda_resp_addr};
            scsi_buf_wdata = cdda_resp_data;
        end else if (t_gen_we) begin
            scsi_buf_waddr = {3'b000, t_gen_addr};
            scsi_buf_wdata = t_gen_data;
        end else if (!t_dout_we) begin
            scsi_buf_we = 1'b0;
        end
    end

    assign scsi_buf_raddr = (t_st == T_SD_WR_WAIT) ? sd_buff_addr :
                            (t_st == T_DATA_IN)    ? ((s_req && s_ack) ? (t_buf_idx[11:0] + 12'd1) : t_buf_idx[11:0]) :
                                                     12'd0;

    always_ff @(posedge clk) begin
        if (scsi_buf_we)
            scsi_buf[scsi_buf_waddr] <= scsi_buf_wdata;
        scsi_buf_q <= scsi_buf[scsi_buf_raddr];
    end

    assign hdd_sd_buff_din = scsi_buf_q;
    wire [7:0] scsi_buf_cur = scsi_buf_q;
    assign disk_act = hdd_sd_rd | hdd_sd_wr | cd_sd_rd;

    function automatic logic [3:0] cdb_expected_len(input logic [7:0] op);
        if (op[7:4] == 4'hC) return 4'd10;
        unique case (op[7:5])
            3'd0: return 4'd6;
            3'd1, 3'd2: return 4'd10;
            3'd5, 3'd6: return 4'd12;
            default: return 4'd6;
        endcase
    endfunction

    function automatic logic [7:0] bcd2bin8(input logic [7:0] b);
        return ({1'b0, b[7:4], 3'b000} + {3'b000, b[7:4], 1'b0}) + {4'd0, b[3:0]};
    endfunction

    // Pre-formatted INQUIRY / MODE SENSE / CAPACITY / TOC response generator FSM
    typedef enum logic [2:0] {
        GEN_NONE     = 3'd0,
        GEN_INQUIRY  = 3'd1,
        GEN_SENSE    = 3'd2,
        GEN_CAPACITY = 3'd3,
        GEN_MODESNS6 = 3'd4,
        GEN_MODESNS10= 3'd5
    } gen_kind_t;

    gen_kind_t  gen_kind;
    logic [8:0] gen_idx, gen_limit, gen_rom_ptr;

    wire is_cd = (t_id == 3'd3);
    wire [31:0] cd_logical_sectors = (cd_blk_mode == 2'd1) ? cd_sectors_512 : (cd_sectors_512 >> 2);
    wire        fg_cd_idle         = !fg_cd_sd_rd &&
                                     !(is_cd && (t_st == T_CMD || t_st == T_EXEC_CDB || t_st == T_CDDA_WAIT ||
                                                 t_st == T_SD_RD_WAIT || (t_st == T_DATA_IN && t_from_disk)));

    logic [31:0] sh_cdb_lba, sh_cdb_cnt;
    wire         sh_cdb_cnt_nz = (sh_cdb_cnt != 32'd0);

    scsi_cdda_engine #(.CLK_HZ(CLK_HZ)) u_cdda (
        .clk                 (clk),
        .pwr_rst             (pwr_rst),
        .rst                 (rst),
        .cd_mounted          (cd_mounted),
        .cd_media_loaded     (cd_media_loaded),
        .cd_fallback_sectors (cd_sectors_512 >> 2),
        .fg_cd_idle          (fg_cd_idle),
        .bg_cd_active        (bg_cd_active),
        .bg_cd_sd_lba        (bg_cd_sd_lba),
        .bg_cd_sd_rd         (bg_cd_sd_rd),
        .cd_sd_ack           (cd_sd_ack),
        .sd_buff_addr        (sd_buff_addr[8:0]),
        .sd_buff_dout        (sd_buff_dout),
        .sd_buff_wr          (sd_buff_wr),
        .mp0e_we             (mp0e_we_pulse),
        .mp0e_sotc_in        (mp0e_sotc_lat),
        .mp0e_p0_sel_in      (mp0e_p0_sel_lat),
        .mp0e_p0_vol_in      (mp0e_p0_vol_lat),
        .mp0e_p1_sel_in      (mp0e_p1_sel_lat),
        .mp0e_p1_vol_in      (mp0e_p1_vol_lat),
        .mp0e_sotc           (mp0e_sotc),
        .mp0e_p0_sel         (mp0e_p0_sel),
        .mp0e_p0_vol         (mp0e_p0_vol),
        .mp0e_p1_sel         (mp0e_p1_sel),
        .mp0e_p1_vol         (mp0e_p1_vol),
        .cmd_req             (cdda_cmd_req),
        .cmd_op              (t_cdb[0]),
        .cmd_cdb1_msf        (t_cdb[1][1]),
        .cmd_cdb1_rev        ((t_cdb[0] == 8'hCA) ? t_cdb[1][0] : t_cdb[1][4]),
        .cmd_cdb_lba         (sh_cdb_lba),
        .cmd_cdb6            (t_cdb[6]),
        .cmd_cdb_cnt         (sh_cdb_cnt),
        .cmd_cdb_cnt_nz      (sh_cdb_cnt_nz),
        .cmd_cdb9_hi         (t_cdb[9][7:6]),
        .stop_on_data_read   (cdda_stop_trig),
        .cmd_done            (cdda_cmd_done),
        .cmd_err             (cdda_cmd_err),
        .cmd_sense_key       (cdda_sense_key),
        .cmd_sense_asc       (cdda_sense_asc),
        .resp_len            (cdda_resp_len),
        .resp_we             (cdda_resp_we),
        .resp_addr           (cdda_resp_addr),
        .resp_data           (cdda_resp_data),
        .cdda_out_l          (cdda_l),
        .cdda_out_r          (cdda_r)
    );
    wire [31:0] cap_sectors        = is_cd ? cd_logical_sectors : hdd_sectors;
    wire [31:0] cap_blk_len        = is_cd ? ((cd_blk_mode == 2'd1) ? 32'd512 : 32'd2048) : 32'd512;
    wire [11:0] cd_blk_bytes       = (cd_blk_mode == 2'd1) ? 12'd512 :
                                     (cd_blk_mode == 2'd2) ? 12'd2352 : 12'd2048;
    wire [23:0] msns_blk_len       = is_cd ? {12'd0, cd_blk_bytes} : 24'd512;
    wire [23:0] cap_bd_blocks      = (is_cd && !cd_media_loaded) ? 24'd0 :
                                     (|cap_sectors[31:24]) ? 24'hFF_FFFF : cap_sectors[23:0];
    // Disk geometry: 16 heads x 64 sectors/track = 1024 sectors/cylinder
    wire [23:0] hdd_cyls           = (hdd_sectors[31:10] == 22'd0) ? 24'd1 : {2'b00, hdd_sectors[31:10]};

    function automatic logic [8:0] mode_page_len(input logic cd, input logic [5:0] pcode);
        unique case (pcode)
            6'h00: return 9'd0;
            6'h01: return cd ? 9'd8  : 9'd12;
            6'h03: return cd ? 9'h1FF : 9'd24;
            6'h04: return cd ? 9'h1FF : 9'd24;
            6'h08: return cd ? 9'h1FF : 9'd12;
            6'h0D: return cd ? 9'd8  : 9'h1FF;
            6'h0E: return cd ? 9'd16 : 9'h1FF;
            6'h2A: return cd ? 9'd20 : 9'h1FF;
            6'h3F: return cd ? 9'd52 : 9'd72;
            default: return 9'h1FF;
        endcase
    endfunction

    function automatic logic [7:0] mode_page_rom_base(input logic cd, input logic [5:0] pcode);
        unique case (pcode)
            6'h01:   return cd ? 8'h90 : 8'h48;
            6'h03:   return 8'h54;
            6'h04:   return 8'h6C;
            6'h08:   return 8'h84;
            6'h0D:   return 8'h98;
            6'h0E:   return 8'hA0;
            6'h2A:   return 8'hB0;
            6'h3F:   return cd ? 8'h90 : 8'h48;
            default: return 8'h48;
        endcase
    endfunction

    // 512x8 synchronous M10K ROM for static INQUIRY + MODE SENSE templates
    //   0x000..0x023: HDD INQUIRY (36B)        0x024..0x047: CD-ROM INQUIRY (36B)
    //   0x048..0x08F: HDD Mode Pages (72B)     0x090..0x0C3: CD-ROM Mode Pages (52B)
    //   0x148..0x18F: HDD Changeable (72B)     0x190..0x1C3: CD-ROM Changeable (52B)
    (* ramstyle = "M10K" *) logic [7:0] scsi_rom [0:511];
    logic [7:0] scsi_rom_q;

    initial begin
        for (int i = 0; i < 512; i++) scsi_rom[i] = 8'h00;

        // HDD INQUIRY (0x000..0x023): QUANTUM FIREBALL1080S 1.00
        scsi_rom[9'h002] = 8'h02; scsi_rom[9'h003] = 8'h02; scsi_rom[9'h004] = 8'd31; scsi_rom[9'h007] = 8'h10;
        scsi_rom[9'h008] = "Q"; scsi_rom[9'h009] = "U"; scsi_rom[9'h00A] = "A"; scsi_rom[9'h00B] = "N";
        scsi_rom[9'h00C] = "T"; scsi_rom[9'h00D] = "U"; scsi_rom[9'h00E] = "M"; scsi_rom[9'h00F] = " ";
        scsi_rom[9'h010] = "F"; scsi_rom[9'h011] = "I"; scsi_rom[9'h012] = "R"; scsi_rom[9'h013] = "E";
        scsi_rom[9'h014] = "B"; scsi_rom[9'h015] = "A"; scsi_rom[9'h016] = "L"; scsi_rom[9'h017] = "L";
        scsi_rom[9'h018] = "1"; scsi_rom[9'h019] = "0"; scsi_rom[9'h01A] = "8"; scsi_rom[9'h01B] = "0";
        scsi_rom[9'h01C] = "S"; scsi_rom[9'h01D] = " "; scsi_rom[9'h01E] = " "; scsi_rom[9'h01F] = " ";
        scsi_rom[9'h020] = "1"; scsi_rom[9'h021] = "."; scsi_rom[9'h022] = "0"; scsi_rom[9'h023] = "0";

        // CD-ROM INQUIRY (0x024..0x047): TOSHIBA CD-ROM XM-3701TA 1.00
        scsi_rom[9'h024] = 8'h05; scsi_rom[9'h025] = 8'h80;
        scsi_rom[9'h026] = 8'h02; scsi_rom[9'h027] = 8'h02; scsi_rom[9'h028] = 8'd31; scsi_rom[9'h02B] = 8'h10;
        scsi_rom[9'h02C] = "T"; scsi_rom[9'h02D] = "O"; scsi_rom[9'h02E] = "S"; scsi_rom[9'h02F] = "H";
        scsi_rom[9'h030] = "I"; scsi_rom[9'h031] = "B"; scsi_rom[9'h032] = "A"; scsi_rom[9'h033] = " ";
        scsi_rom[9'h034] = "C"; scsi_rom[9'h035] = "D"; scsi_rom[9'h036] = "-"; scsi_rom[9'h037] = "R";
        scsi_rom[9'h038] = "O"; scsi_rom[9'h039] = "M"; scsi_rom[9'h03A] = " "; scsi_rom[9'h03B] = "X";
        scsi_rom[9'h03C] = "M"; scsi_rom[9'h03D] = "-"; scsi_rom[9'h03E] = "3"; scsi_rom[9'h03F] = "7";
        scsi_rom[9'h040] = "0"; scsi_rom[9'h041] = "1"; scsi_rom[9'h042] = "T"; scsi_rom[9'h043] = "A";
        scsi_rom[9'h044] = "1"; scsi_rom[9'h045] = "."; scsi_rom[9'h046] = "0"; scsi_rom[9'h047] = "0";

        // HDD Mode Pages: 0x01 (+0, 12B), 0x03 (+12, 24B), 0x04 (+36, 24B), 0x08 (+60, 12B)
        scsi_rom[9'h048] = 8'h01; scsi_rom[9'h049] = 8'h0A; scsi_rom[9'h04A] = 8'h80;
        scsi_rom[9'h054] = 8'h03; scsi_rom[9'h055] = 8'h16;
        scsi_rom[9'h05F] = 8'd64; scsi_rom[9'h060] = 8'h02; scsi_rom[9'h063] = 8'h01; scsi_rom[9'h068] = 8'h80;
        scsi_rom[9'h06C] = 8'h04; scsi_rom[9'h06D] = 8'h16;
        scsi_rom[9'h071] = 8'd16; scsi_rom[9'h080] = 8'h15; scsi_rom[9'h081] = 8'h18;
        scsi_rom[9'h084] = 8'h08; scsi_rom[9'h085] = 8'h0A; scsi_rom[9'h086] = 8'h04;

        // CD-ROM Mode Pages: 0x01 (+0, 8B), 0x0D (+8, 8B), 0x0E (+16, 16B), 0x2A (+32, 20B)
        scsi_rom[9'h090] = 8'h01; scsi_rom[9'h091] = 8'h06;
        scsi_rom[9'h098] = 8'h0D; scsi_rom[9'h099] = 8'h06; scsi_rom[9'h09D] = 8'd60; scsi_rom[9'h09F] = 8'd75;
        scsi_rom[9'h0A0] = 8'h0E; scsi_rom[9'h0A1] = 8'h0E;
        scsi_rom[9'h0B0] = 8'h2A; scsi_rom[9'h0B1] = 8'h12;
        scsi_rom[9'h0B4] = 8'h71; scsi_rom[9'h0B5] = 8'h60; scsi_rom[9'h0B6] = 8'h29;
        scsi_rom[9'h0B8] = 8'h02; scsi_rom[9'h0B9] = 8'hC2; scsi_rom[9'h0BB] = 8'h02;
        scsi_rom[9'h0BD] = 8'h80; scsi_rom[9'h0BE] = 8'h02; scsi_rom[9'h0BF] = 8'hC2;

        // Changeable-values (PC=01) mode page headers + Page 0x0E volume masks
        scsi_rom[9'h148] = 8'h01; scsi_rom[9'h149] = 8'h0A;
        scsi_rom[9'h154] = 8'h03; scsi_rom[9'h155] = 8'h16;
        scsi_rom[9'h16C] = 8'h04; scsi_rom[9'h16D] = 8'h16;
        scsi_rom[9'h184] = 8'h08; scsi_rom[9'h185] = 8'h0A;
        scsi_rom[9'h190] = 8'h01; scsi_rom[9'h191] = 8'h06;
        scsi_rom[9'h198] = 8'h0D; scsi_rom[9'h199] = 8'h06;
        scsi_rom[9'h1A0] = 8'h0E; scsi_rom[9'h1A1] = 8'h0E; scsi_rom[9'h1A9] = 8'hFF; scsi_rom[9'h1AB] = 8'hFF;
        scsi_rom[9'h1B0] = 8'h2A; scsi_rom[9'h1B1] = 8'h12;
    end

    wire       msns_dbd       = t_cdb[1][3];
    wire       msns_chg       = (t_cdb[2][7:6] == 2'b01);
    wire [8:0] sh_mp_len      = mode_page_len(is_cd, t_cdb[2][5:0]);
    wire [7:0] sh_mp_rom_base = mode_page_rom_base(is_cd, t_cdb[2][5:0]);
    wire [8:0] sh_mp_len_safe = (sh_mp_len == 9'h1FF) ? 9'd0 : sh_mp_len;
    wire [8:0] sh_bd_len      = msns_dbd ? 9'd0 : 9'd8;
    wire [8:0] sh_msns6_tot   = 9'd4 + sh_bd_len + sh_mp_len_safe;
    wire [8:0] sh_msns10_tot  = sh_msns6_tot + 9'd4;
    wire [8:0] gen_hdr_len    = (gen_kind == GEN_MODESNS10) ? 9'd8 : 9'd4;
    wire [8:0] gen_pg_base    = gen_hdr_len + sh_bd_len;
    wire       gen_use_rom    = (gen_kind == GEN_INQUIRY) ||
                                ((gen_kind == GEN_MODESNS6 || gen_kind == GEN_MODESNS10) && (gen_idx >= gen_pg_base));

    wire [8:0] gen_rom_ptr_p1 = gen_rom_ptr + 9'd1;
    wire [8:0] scsi_rom_raddr = (gen_kind == GEN_NONE) ? (is_cd ? 9'h024 : 9'h000) :
                                (gen_use_rom           ? gen_rom_ptr_p1 : gen_rom_ptr);

    always_ff @(posedge clk) begin
        scsi_rom_q <= scsi_rom[scsi_rom_raddr];
    end

    // Shared CDB LBA/count pre-decoder, sequential BCD-MSF converter, capacity check, and DAE *5
    logic  [7:0] a8_bcd_in;
    logic [20:0] a8_alu_res;
    logic [19:0] sh_dae_lba_in;
    logic [20:0] sh_dae_cnt_in;

    always_comb begin
        logic [7:0] a8_bin;
        logic [20:0] a8_lhs, a8_rhs;

        if (t_cdb[0] == 8'h08 || t_cdb[0] == 8'h0A) begin
            sh_cdb_lba = {11'd0, t_cdb[1][4:0], t_cdb[2], t_cdb[3]};
            sh_cdb_cnt = (t_cdb[4] == 8'd0) ? 32'd256 : {24'd0, t_cdb[4]};
        end else begin
            sh_cdb_lba = {t_cdb[2], t_cdb[3], t_cdb[4], t_cdb[5]};
            if (t_cdb[0] == 8'hBE)
                sh_cdb_cnt = {8'd0, t_cdb[6], t_cdb[7], t_cdb[8]};
            else if (t_cdb[0] == 8'hA8 || t_cdb[0] == 8'hD8 || t_cdb[0] == 8'hA5)
                sh_cdb_cnt = {t_cdb[6], t_cdb[7], t_cdb[8], t_cdb[9]};
            else
                sh_cdb_cnt = {16'd0, t_cdb[7], t_cdb[8]};
        end

        unique case (t_a8_sub)
            3'd0:    a8_bcd_in = t_a8_step ? t_cdb[2] : t_cdb[6];
            3'd2:    a8_bcd_in = t_a8_step ? t_cdb[3] : t_cdb[7];
            default: a8_bcd_in = t_a8_step ? t_cdb[4] : t_cdb[8];
        endcase
        a8_bin = bcd2bin8(a8_bcd_in);

        // Single 21-bit add/sub computes BCD MSF -> frames -> LBA (-150) over 7 cycles
        unique case (t_a8_sub)
            3'd0:    begin a8_lhs = 21'd0;                    a8_rhs = {13'd0, a8_bin}; end
            3'd1,
            3'd3:    begin a8_lhs = {1'b0, t_a8_acc[15:0], 4'd0}; a8_rhs = {1'b0, t_a8_acc}; end
            3'd2:    begin a8_lhs = {1'b0, t_a8_acc[17:0], 2'd0}; a8_rhs = {13'd0, a8_bin}; end
            3'd4:    begin a8_lhs = {1'b0, t_a8_acc[17:0], 2'd0}; a8_rhs = {1'b0, t_a8_acc}; end
            3'd5:    begin a8_lhs = {1'b0, t_a8_acc};         a8_rhs = {13'd0, a8_bin}; end
            default: begin a8_lhs = {1'b0, t_a8_acc};         a8_rhs = 21'd150; end
        endcase
        if (t_a8_sub == 3'd1 || t_a8_sub == 3'd3 || t_a8_sub == 3'd6)
            a8_alu_res = a8_lhs - a8_rhs;
        else
            a8_alu_res = a8_lhs + a8_rhs;

        if (t_cdb[0] == 8'hA8 && t_cdb11_b6) begin
            sh_dae_lba_in = a8_alu_res[20] ? 20'd0 : a8_alu_res[19:0];
            sh_dae_cnt_in = t_sd_blks_rem[20:0];
        end else begin
            sh_dae_lba_in = sh_cdb_lba[19:0];
            sh_dae_cnt_in = sh_cdb_cnt[20:0];
        end
    end

    // Shared 33-bit capacity subtractor (borrow bit replaces separate sh_cdb_lba >= cap_sectors cmp!)
    wire [32:0] t_cap_sub33       = {1'b0, cap_sectors} - ((gen_kind == GEN_CAPACITY) ? 33'd1 : {1'b0, sh_cdb_lba});
    wire [31:0] cap_max_lba       = (cap_sectors == 32'd0) ? 32'd0 : t_cap_sub33[31:0];
    wire        sh_lba_oob        = t_cap_sub33[32] || (sh_cdb_cnt > t_cap_sub33[31:0]);
    wire [22:0] sh_dae_lba_x5     = {1'b0, sh_dae_lba_in, 2'b00} + {3'd0, sh_dae_lba_in};
    wire [22:0] sh_dae_cnt_x5     = {sh_dae_cnt_in[20:0], 2'b00} + {2'b00, sh_dae_cnt_in[20:0]};
    wire [31:0] sh_dae_sd_lba     = {2'b01, 7'd0, sh_dae_lba_x5};
    wire [23:0] sh_dae_sd_cnt     = {1'b0, sh_dae_cnt_x5};
    wire        sh_cd_2k_scale    = is_cd && (cd_blk_mode == 2'd0);
    wire [31:0] sh_cdb_lba_scaled = sh_cd_2k_scale ? (sh_cdb_lba << 2) : sh_cdb_lba;
    wire [23:0] sh_cdb_cnt_scaled = sh_cd_2k_scale ? {sh_cdb_cnt[21:0], 2'b00} : sh_cdb_cnt[23:0];
    wire [31:0] t_sd_lba_next     = t_sd_lba_cur + {28'd0, t_cur_burst};
    wire [23:0] t_sd_blks_dec     = t_sd_blks_rem - {20'd0, t_cur_burst};
    wire        t_more_blks       = (t_sd_blks_rem > {20'd0, t_cur_burst});
    wire  [3:0] t_init_burst      = (|sh_cdb_cnt_scaled[23:3]) ? 4'd8 : {1'b0, sh_cdb_cnt_scaled[2:0]};
    wire  [3:0] t_next_burst      = t_dae_mode ? 4'd1 :
                                    ((|t_sd_blks_dec[23:3]) ? 4'd8 : {1'b0, t_sd_blks_dec[2:0]});
    wire [12:0] t_buf_idx_inc     = t_buf_idx + 13'd1;

    // Precomputed CDB response/parameter lengths (avoids wide blocking-local selectors in T_EXEC_CDB)
    wire [15:0] sh_cdb_plen = (t_cdb[0] == 8'h1D) ? {t_cdb[3], t_cdb[4]} :
                              (t_cdb[0] == 8'h15 || t_cdb[0] == 8'h1A) ? {8'd0, t_cdb[4]} : {t_cdb[7], t_cdb[8]};
    wire        sh_plen_gt256 = (|sh_cdb_plen[15:9]) || (sh_cdb_plen[8] && (|sh_cdb_plen[7:0]));
    wire  [9:0] sh_dout_len = (t_cdb[0] == 8'h04) ? 10'd4 :
                              (t_cdb[0] == 8'h2F || t_cdb[0] == 8'h0A || t_cdb[0] == 8'h2A) ? 10'd512 :
                              (sh_plen_gt256 ? 10'd256 : sh_cdb_plen[9:0]);
    wire  [8:0] sh_msns_tot = (t_cdb[0] == 8'h1A) ? sh_msns6_tot : sh_msns10_tot;
    wire  [8:0] sh_gen_max  = (t_cdb[0] == 8'h03) ? 9'd18 :
                              (t_cdb[0] == 8'h12) ? 9'd36 :
                              (t_cdb[0] == 8'h25) ? 9'd8  : sh_msns_tot;
    wire [15:0] sh_gen_req  = (t_cdb[0] == 8'h25) ? 16'd8 :
                              (t_cdb[0] == 8'h03 || t_cdb[0] == 8'h12) ? {8'd0, t_cdb[4]} : sh_cdb_plen;
    wire  [8:0] sh_gen_limit = (sh_gen_req < {7'd0, sh_gen_max}) ? sh_gen_req[8:0] : sh_gen_max;
    // Pre-decoded SCSI CDB opcode class (eliminates 256-way opcode decode muxes in T_EXEC_CDB)
    logic [4:0] cdb_op_cls;
    always_comb begin
        unique case (t_cdb[0])
            8'h00, 8'h01, 8'h0B, 8'h2B: cdb_op_cls = 5'd1;
            8'h16, 8'h17, 8'h1E, 8'h35: cdb_op_cls = 5'd2;
            8'h1B:                      cdb_op_cls = 5'd3;
            8'h04:                      cdb_op_cls = 5'd4;
            8'h1D:                      cdb_op_cls = 5'd5;
            8'h2F:                      cdb_op_cls = 5'd6;
            8'h03:                      cdb_op_cls = 5'd7;
            8'h12:                      cdb_op_cls = 5'd8;
            8'h25:                      cdb_op_cls = 5'd9;
            8'h1A, 8'h5A:               cdb_op_cls = 5'd10;
            8'h15, 8'h55:               cdb_op_cls = 5'd11;
            8'h42, 8'h43, 8'h45, 8'hA5,
            8'h47, 8'h48, 8'h4B, 8'h4E,
            8'hBA, 8'hCA:               cdb_op_cls = 5'd12;
            8'hBE, 8'hD8:               cdb_op_cls = 5'd13;
            8'h08, 8'h28, 8'hA8:        cdb_op_cls = 5'd14;
            8'h0A, 8'h2A:               cdb_op_cls = 5'd15;
            default:                    cdb_op_cls = 5'd0;
        endcase
    end

    wire  [8:0] sh_gen_rom_ptr = (t_cdb[0] == 8'h12) ? (is_cd ? 9'h024 : 9'h000) : {msns_chg, sh_mp_rom_base};

    logic [7:0] rom_byte_eff;
    always_comb begin
        unique case (gen_rom_ptr)
            9'h06E:  rom_byte_eff = hdd_cyls[23:16];
            9'h06F:  rom_byte_eff = hdd_cyls[15:8];
            9'h070:  rom_byte_eff = hdd_cyls[7:0];
            9'h0A2:  rom_byte_eff = {5'b00000, 1'b1, mp0e_sotc, 1'b0};
            9'h0A8:  rom_byte_eff = {4'h0, mp0e_p0_sel};
            9'h0A9:  rom_byte_eff = mp0e_p0_vol;
            9'h0AA:  rom_byte_eff = {4'h0, mp0e_p1_sel};
            9'h0AB:  rom_byte_eff = mp0e_p1_vol;
            default: rom_byte_eff = scsi_rom_q;
        endcase
    end

    always_comb begin
        logic       is_ms10;
        logic [2:0] bd_idx;
        logic [7:0] msns_med, msns_dev, msns_bd_byte;

        is_ms10  = (gen_kind == GEN_MODESNS10);
        bd_idx   = {gen_idx[2] ^ (!is_ms10), gen_idx[1:0]};
        msns_med = is_cd ? (cd_media_loaded ? cd_med_type : 8'h70) : 8'h00;
        msns_dev = (is_cd || hdd_ro) ? 8'h80 : 8'h00;

        unique case (bd_idx)
            3'd0: msns_bd_byte = is_cd ? cd_density : 8'h00;
            3'd1: msns_bd_byte = cap_bd_blocks[23:16];
            3'd2: msns_bd_byte = cap_bd_blocks[15:8];
            3'd3: msns_bd_byte = cap_bd_blocks[7:0];
            3'd5: msns_bd_byte = msns_blk_len[23:16];
            3'd6: msns_bd_byte = msns_blk_len[15:8];
            3'd7: msns_bd_byte = msns_blk_len[7:0];
            default: msns_bd_byte = 8'h00;
        endcase

        t_gen_we   = (gen_kind != GEN_NONE) && (gen_idx < gen_limit);
        t_gen_addr = gen_idx;
        t_gen_data = 8'h00;

        unique case (gen_kind)
            GEN_INQUIRY: begin
                t_gen_data = rom_byte_eff;
            end

            GEN_SENSE: begin
                if (gen_idx[8:4] == 5'd0) begin
                    unique case (gen_idx[3:0])
                        4'd0:  t_gen_data = 8'h70;
                        4'd2:  t_gen_data = decode_sense_key(t_sense_key[is_cd]);
                        4'd7:  t_gen_data = 8'd10;
                        4'd12: t_gen_data = decode_sense_asc(t_sense_asc[is_cd]);
                        default: t_gen_data = 8'h00;
                    endcase
                end
            end

            GEN_CAPACITY: begin
                unique case (gen_idx[2:0])
                    3'd0: t_gen_data = cap_max_lba[31:24];
                    3'd1: t_gen_data = cap_max_lba[23:16];
                    3'd2: t_gen_data = cap_max_lba[15:8];
                    3'd3: t_gen_data = cap_max_lba[7:0];
                    3'd4: t_gen_data = cap_blk_len[31:24];
                    3'd5: t_gen_data = cap_blk_len[23:16];
                    3'd6: t_gen_data = cap_blk_len[15:8];
                    3'd7: t_gen_data = cap_blk_len[7:0];
                endcase
            end

            GEN_MODESNS6, GEN_MODESNS10: begin
                if (gen_idx < gen_hdr_len) begin
                    if (!is_ms10) begin
                        unique case (gen_idx[1:0])
                            2'd0: t_gen_data = sh_msns6_tot[7:0] - 8'd1;
                            2'd1: t_gen_data = msns_med;
                            2'd2: t_gen_data = msns_dev;
                            2'd3: t_gen_data = sh_bd_len[7:0];
                        endcase
                    end else begin
                        unique case (gen_idx[2:0])
                            3'd1: t_gen_data = sh_msns10_tot[7:0] - 8'd2;
                            3'd2: t_gen_data = msns_med;
                            3'd3: t_gen_data = msns_dev;
                            3'd7: t_gen_data = sh_bd_len[7:0];
                            default: t_gen_data = 8'h00;
                        endcase
                    end
                end else if (gen_idx < gen_pg_base) begin
                    t_gen_data = msns_bd_byte;
                end else begin
                    t_gen_data = rom_byte_eff;
                end
            end

            default: ;
        endcase
    end

    // -----------------------------------------------------------------------
    // 53C810 SCRIPTS Execution Engine FSM
    // -----------------------------------------------------------------------
    (* syn_encoding = "user" *) typedef enum logic [4:0] {
        SC_IDLE        = 5'd0,
        SC_FETCH_CMD   = 5'd1,
        SC_FETCH_DSPS  = 5'd2,
        SC_FETCH_MM3   = 5'd3,
        SC_DECODE      = 5'd4,
        SC_BM_TBL_CBC  = 5'd5,
        SC_BM_TBL_ADR  = 5'd6,
        SC_SEL_TBL     = 5'd7,
        SC_SELECTING   = 5'd8,
        SC_WAIT_DISC   = 5'd9,
        SC_WAIT_PHASE  = 5'd10,
        SC_XFER_CHECK  = 5'd11,
        SC_XFER_MEMRD  = 5'd12,
        SC_XFER_MEMWR  = 5'd13,
        SC_XFER_ACK    = 5'd14,
        SC_MMOVE_RD    = 5'd15,
        SC_MMOVE_WR    = 5'd16,
        SC_XFER_FLUSH  = 5'd17
    } sc_state_t;

    (* syn_encoding = "user" *) sc_state_t sc_st;
    logic [31:0] sc_insn;
    logic [31:0] mm_src, mm_dst;
    logic  [7:0] mm_byte_latch;
    logic        first_xfer_byte;

    // 32-bit aligned DMA write coalescer (PH_DATA_IN -> RAM) & read prefetcher (RAM -> PH_DATA_OUT/CMD)
    logic [31:0] bm_wc_data;
    logic  [3:0] bm_wc_be;
    logic [29:0] bm_wc_addr;
    logic        wc_pend_abrt, wc_pend_udc, wc_pend_rst;
    logic        bm_rd_valid;
    logic [29:0] bm_rd_tag;
    logic [31:0] bm_rd_data;

    wire [31:0]  bm_rdata_le     = bswap32(bm_rdata_be);
    wire [23:0]  r_dbc_dec       = r_dbc - 24'd1;
    wire         bm_wc_dirty     = (bm_wc_be != 4'b0000);
    wire         bm_wr_inflight  = (sc_st == SC_XFER_MEMWR) || (sc_st == SC_XFER_FLUSH);
    wire         wc_pend_any     = wc_pend_abrt || wc_pend_udc || wc_pend_rst;
    wire         bm_rd_hit       = bm_rd_valid && (r_dnad[31:2] == bm_rd_tag);
    wire         sc_wc_flush_now = (s_phase != PH_DATA_IN) || (r_dnad[1:0] == 2'd3) || (r_dbc_dec == 24'd0) || s_atn;
    logic  [3:0] wc_next_be;
    logic [31:0] wc_next_data;

    always_comb begin
        wc_next_be   = bm_wc_be | (4'b1000 >> r_dnad[1:0]);
        wc_next_data = bm_wc_data;
        unique case (r_dnad[1:0])
            2'd0: wc_next_data[31:24] = s_data_t2i;
            2'd1: wc_next_data[23:16] = s_data_t2i;
            2'd2: wc_next_data[15:8]  = s_data_t2i;
            2'd3: wc_next_data[7:0]   = s_data_t2i;
        endcase
    end

    assign sc_rreg_addr = (sc_st == SC_MMOVE_RD) ? mm_src[6:0] : sc_insn[22:16];
    wire  [7:0] sc_rreg_val = (sc_rreg_addr[1:0] == 2'd0) ? host_rb0 :
                              (sc_rreg_addr[1:0] == 2'd1) ? host_rb1 :
                              (sc_rreg_addr[1:0] == 2'd2) ? host_rb2 : host_rb3;

    // Shared SCRIPTS address adders, 8-bit REG ALU, and PCI read-lane mux
    wire [31:0] sc_sext_dsps  = {{8{r_dsps[23]}}, r_dsps[23:0]};
    wire [31:0] sc_sext_insn  = {{8{sc_insn[23]}}, sc_insn[23:0]};

    logic [31:0] sc_dsp_off, sc_ptr_a, sc_ptr_b;
    logic  [7:0] sc_bm_rd_byte;
    logic  [7:0] sc_alu_res8;
    logic        sc_alu_carry_en, sc_alu_carry_next;
    wire  [1:0] sc_rd_lane = (sc_st == SC_MMOVE_RD) ? mm_src[1:0] : r_dnad[1:0];
    // Single shared 24-bit MMOVE BAR1/IO comparator (replaces 4 copies across comb & seq)
    wire        mm_is_io   = ((sc_st == SC_MMOVE_RD) ? r_dmode_siom : r_dmode_diom) ||
                             (pci_mem_en && (((sc_st == SC_MMOVE_RD) ? mm_src[31:8] : mm_dst[31:8]) == bar1_mem));

    always_comb begin
        logic [7:0] opnd, imm8;
        logic [8:0] sum9;

        if (sc_st == SC_FETCH_DSPS)
            sc_dsp_off = 32'd8;
        else if (sc_st == SC_DECODE || sc_st == SC_WAIT_PHASE)
            sc_dsp_off = sc_sext_dsps;
        else
            sc_dsp_off = 32'd4;

        unique case (sc_st)
            SC_DECODE: begin
                sc_ptr_a = r_dsa;
                sc_ptr_b = (sc_insn[31:30] == 2'd0) ? sc_sext_dsps : sc_sext_insn;
            end
            SC_BM_TBL_CBC: begin
                sc_ptr_a = mm_src;
                sc_ptr_b = 32'd4;
            end
            SC_XFER_CHECK, SC_XFER_MEMRD, SC_XFER_MEMWR: begin
                sc_ptr_a = r_dnad;
                sc_ptr_b = 32'd1;
            end
            SC_MMOVE_RD: begin
                sc_ptr_a = mm_src;
                sc_ptr_b = (mm_is_io || bm_rvalid) ? 32'd1 : 32'd0;
            end
            default: begin // SC_MMOVE_WR
                sc_ptr_a = mm_dst;
                sc_ptr_b = (mm_is_io || bm_ack) ? 32'd1 : 32'd0;
            end
        endcase

        begin
            logic [31:0] sc_rd_src_dw;
            sc_rd_src_dw = (sc_st == SC_XFER_CHECK) ? bm_rd_data : bm_rdata_be;
            unique case (sc_rd_lane)
                2'd0: sc_bm_rd_byte = sc_rd_src_dw[31:24];
                2'd1: sc_bm_rd_byte = sc_rd_src_dw[23:16];
                2'd2: sc_bm_rd_byte = sc_rd_src_dw[15:8];
                2'd3: sc_bm_rd_byte = sc_rd_src_dw[7:0];
            endcase
        end

        imm8 = sc_insn[15:8];
        opnd = (sc_insn[29:27] == 3'd5) ? r_sfbr :
               ((sc_insn[26:24] != 3'd0) ? sc_rreg_val : 8'h00);
        sum9 = {1'b0, opnd} + {1'b0, imm8} + {8'd0, (sc_insn[24] & scripts_carry)};
        sc_alu_carry_en   = 1'b0;
        sc_alu_carry_next = scripts_carry;
        unique case (sc_insn[26:24])
            3'd0: sc_alu_res8 = imm8;
            3'd1: begin sc_alu_res8 = {opnd[6:0], scripts_carry}; sc_alu_carry_en = 1'b1; sc_alu_carry_next = opnd[7]; end
            3'd2: sc_alu_res8 = opnd | imm8;
            3'd3: sc_alu_res8 = opnd ^ imm8;
            3'd4: sc_alu_res8 = opnd & imm8;
            3'd5: begin sc_alu_res8 = {scripts_carry, opnd[7:1]}; sc_alu_carry_en = 1'b1; sc_alu_carry_next = opnd[0]; end
            default: begin sc_alu_res8 = sum9[7:0]; sc_alu_carry_en = 1'b1; sc_alu_carry_next = sum9[8]; end
        endcase
    end

    wire [31:0] sc_dsp_sum  = r_dsp + sc_dsp_off;
    wire [31:0] sc_ptr_sum  = sc_ptr_a + sc_ptr_b;
    wire  [7:0] sc_wl_byte  = (sc_st == SC_MMOVE_WR) ? mm_byte_latch : sc_alu_res8;
    wire  [6:0] sc_wl_addr  = (sc_st == SC_MMOVE_WR) ? mm_dst[6:0]   : sc_insn[22:16];
    wire  [4:0] wl_dw_comb  = host_reg_wr ? h_dw    : sc_wl_addr[6:2];
    wire [31:0] wl_data_cmb = host_reg_wr ? h_wd_le : {4{sc_wl_byte}};

    // Helper tasks for lane-partitioned active registers (passive slots defer into MLABs)
    task automatic write_lane0(input logic [4:0] dw, input logic [7:0] val, output logic abrt);
        abrt = 1'b0;
        if (dw == 5'd5) begin // R_ISTAT (non-SRST write; SRST handled at top)
            r_istat_abrt <= val[7];
            r_istat_srst <= 1'b0;
            r_istat_sigp <= val[5];
            r_istat_sem  <= val[4];
            r_istat_intf <= r_istat_intf & (~val[2]);
            if (val[7]) abrt = 1'b1;
        end else if (!r_istat_srst) begin
            unique case (dw)
                5'd0:  begin r_scntl0_trg <= val[0]; mlab_v0[0] <= 1'b1; end
                5'd1:  mlab_v0[1] <= 1'b1;
                5'd2:  r_sfbr        <= val;
                5'd4:  r_dsa[7:0]    <= val;
                5'd6:  mlab_v0[2] <= 1'b1;
                5'd7:  r_temp[7:0]   <= val;
                5'd8:  r_dfifo       <= val[6:0];
                5'd9:  r_dbc[7:0]    <= val;
                5'd10: r_dnad[7:0]   <= val;
                5'd11: r_dsp[7:0]    <= val;
                5'd12: r_dsps[7:0]   <= val;
                5'd14: begin
                    r_dmode_siom <= val[5];
                    r_dmode_diom <= val[4];
                    r_dmode_man  <= val[0];
                    mlab_v0[3]   <= 1'b1;
                end
                5'd16: begin // R_SIEN0
                    r_sien0 <= val;
                    if ((val & r_sist0) != 8'h00) scsi_irq_latch[0] <= 1'b1;
                end
                5'd18: mlab_v0[4] <= 1'b1;
                5'd21: r_sodl     <= val;
                default: ;
            endcase
        end
    endtask

    task automatic write_lane1(input logic [4:0] dw, input logic [7:0] val, output logic rst_irq);
        rst_irq = 1'b0;
        if (!r_istat_srst) begin
            unique case (dw)
                5'd0: begin // R_SCNTL1
                    logic rst_rise;
                    rst_rise     = !r_scntl1_rst && val[3];
                    r_scntl1_con <= val[4];
                    r_scntl1_rst <= val[3];
                    mlab_v1[0]   <= 1'b1;
                    s_rst        <= val[3];
                    if (rst_rise) begin
                        s_sel   <= 1'b0;
                        s_ack   <= 1'b0;
                        s_atn   <= 1'b0;
                        rst_irq  = 1'b1;
                    end
                end
                5'd1: r_sxfer <= val;
                5'd2: begin // R_SOCL
                    mlab_v1[1] <= 1'b1;
                    s_ack      <= val[6];
                    s_sel      <= val[4];
                    s_atn      <= val[3];
                end
                5'd4:  r_dsa[15:8]  <= val;
                5'd7:  r_temp[15:8] <= val;
                5'd8:  mlab_v1[2]   <= 1'b1;
                5'd9:  r_dbc[15:8]  <= val;
                5'd10: r_dnad[15:8] <= val;
                5'd11: r_dsp[15:8]  <= val;
                5'd12: r_dsps[15:8] <= val;
                5'd14: begin // R_DIEN
                    r_dien_bits <= {val[6:2], val[0]};
                    if ((r_dstat & (val & 8'h7D)) != 8'h00) dma_irq <= 1'b1;
                end
                5'd16: begin // R_SIEN1
                    r_sien1 <= val[2:0];
                    if (val[2] && r_sist1_sto) scsi_irq_latch[1] <= 1'b1;
                end
                5'd18: mlab_v1[3] <= 1'b1;
                default: ;
            endcase
        end
    endtask

    task automatic write_lane2(input logic [4:0] dw, input logic [7:0] val);
        if (!r_istat_srst) begin
            unique case (dw)
                5'd0:  r_scntl2_sdu <= val[7];
                5'd1:  r_sdid       <= val[2:0];
                5'd4:  r_dsa[23:16] <= val;
                5'd7:  r_temp[23:16]<= val;
                5'd8:  mlab_v2[0]   <= 1'b1;
                5'd9:  r_dbc[23:16] <= val;
                5'd10: r_dnad[23:16]<= val;
                5'd11: r_dsp[23:16] <= val;
                5'd12: r_dsps[23:16]<= val;
                5'd14: mlab_v2[1]   <= 1'b1;
                5'd17: mlab_v2[2]   <= 1'b1;
                5'd18: mlab_v2[3]   <= 1'b1;
                5'd19: mlab_v2[4]   <= 1'b1;
                default: ;
            endcase
        end
    endtask

    task automatic write_lane3(input logic [4:0] dw, input logic [7:0] val);
        if (!r_istat_srst) begin
            unique case (dw)
                5'd0:  r_scntl3     <= val;
                5'd1:  mlab_v3[0]   <= 1'b1;
                5'd4:  r_dsa[31:24] <= val;
                5'd6:  mlab_v3[1]   <= 1'b1;
                5'd7:  r_temp[31:24]<= val;
                5'd9:  r_dcmd       <= val;
                5'd10: r_dnad[31:24]<= val;
                5'd11: begin // R_DSP + 3
                    r_dsp[31:24] <= val;
                    if (!r_dmode_man && r_dstat_bits == 4'd0 && !scsi_pend &&
                        stacked_dstat_bits == 4'd0 && stacked_sist0_bits == 4'd0 && !stacked_sist1_sto) begin
                        scripts_running <= 1'b1;
                    end
                end
                5'd12: r_dsps[31:24]<= val;
                5'd14: begin // R_DCNTL
                    r_dcntl_bits <= {val[4], val[3], val[0]};
                    if (val[2] && r_dstat_bits == 4'd0 && !scsi_pend)
                        scripts_running <= 1'b1;
                end
                5'd17: mlab_v3[2]   <= 1'b1;
                5'd19: mlab_v3[3]   <= 1'b1;
                default: ;
            endcase
        end
    endtask

    // -----------------------------------------------------------------------
    // PCI Config & Virtual SCSI-2 Target Sequential Block (reset on rst)
    // -----------------------------------------------------------------------
    always_ff @(posedge clk) begin
        t_dout_we      <= 1'b0;
        cd_eject_req   <= 1'b0;
        cdda_stop_trig <= 1'b0;
        mp0e_we_pulse  <= 1'b0;

        if (rst) begin
            cdda_cmd_req   <= 1'b0;
            pci_cmd        <= 16'h0000;
            bar0_io        <= 24'h00_1000 >> 8;
            bar1_mem       <= 24'h00_0000;
            pci_lat        <= 8'h00;
            pci_iline      <= 8'h00;

            s_bsy          <= 1'b0;
            s_req          <= 1'b0;
            s_phase        <= PH_DATA_OUT;
            s_data_t2i     <= 8'h00;

            cd_blk_mode    <= 2'd0;
            cd_med_type    <= 8'h01;
            cd_density     <= 8'h00;

            t_st           <= T_BUS_FREE;
            t_sense_key[0] <= SK_OK; t_sense_key[1] <= SK_OK;
            t_sense_asc[0] <= ASC_OK; t_sense_asc[1] <= ASC_OK;
            t_cur_burst    <= 4'd1;
            t_dae_mode     <= 1'b0;
            hdd_sd_rd      <= 1'b0;
            hdd_sd_wr      <= 1'b0;
            fg_cd_sd_rd    <= 1'b0;
            gen_kind       <= GEN_NONE;
        end else begin
            if (cd_mounted) begin
                cd_blk_mode <= 2'd0;
                cd_med_type <= 8'h01;
                cd_density  <= 8'h00;
            end

            // 1. PCI Config Type 0 Header Writes (0x00..0x7F)
            if (cfg_req && cfg_we && !cfg_reg[7]) begin
                unique case (cfg_reg[6:2])
                    5'h01: begin
                        if (cfg_be[0]) pci_cmd[7:0]  <= cfg_wdata[7:0] & 8'h47;
                        if (cfg_be[1]) pci_cmd[15:8] <= cfg_wdata[15:8] & 8'h01;
                    end
                    5'h03: if (cfg_be[1]) pci_lat <= cfg_wdata[15:8];
                    5'h04: begin
                        if (cfg_be[1]) bar0_io[15:8]  <= cfg_wdata[15:8];
                        if (cfg_be[2]) bar0_io[23:16] <= cfg_wdata[23:16];
                        if (cfg_be[3]) bar0_io[31:24] <= cfg_wdata[31:24];
                    end
                    5'h05: begin
                        if (cfg_be[1]) bar1_mem[15:8]  <= cfg_wdata[15:8];
                        if (cfg_be[2]) bar1_mem[23:16] <= cfg_wdata[23:16];
                        if (cfg_be[3]) bar1_mem[31:24] <= cfg_wdata[31:24];
                    end
                    5'h0F: if (cfg_be[0]) pci_iline <= cfg_wdata[7:0];
                    default: ;
                endcase
            end

            // 2. Virtual SCSI-2 Target State Machine (ID 0 HDD & ID 3 CD-ROM)
            begin
            logic       t_bidx_clr, t_bidx_inc;
            logic       t_lba_ld;
            logic [1:0] t_lba_sel;   // 0=sh_cdb_lba_scaled, 1=sh_dae_sd_lba, 2=t_sd_lba_next
            logic       t_blks_ld;
            logic [1:0] t_blks_sel;  // 0=sh_cdb_cnt_scaled, 1=sh_dae_sd_cnt, 2=t_sd_blks_dec, 3=a8_alu_res

            t_bidx_clr = 1'b0;
            t_bidx_inc = 1'b0;
            t_lba_ld   = 1'b0;
            t_lba_sel  = 2'd0;
            t_blks_ld  = 1'b0;
            t_blks_sel = 2'd0;

            if (s_rst) begin
                t_st         <= T_BUS_FREE;
                s_bsy        <= 1'b0;
                s_req        <= 1'b0;
                gen_kind     <= GEN_NONE;
                hdd_sd_rd    <= 1'b0;
                hdd_sd_wr    <= 1'b0;
                fg_cd_sd_rd  <= 1'b0;
                cdda_cmd_req <= 1'b0;
                t_cur_burst  <= 4'd1;
                t_dae_mode   <= 1'b0;
            end else if (gen_kind != GEN_NONE) begin
                if (gen_idx >= gen_limit) begin
                    gen_kind    <= GEN_NONE;
                    t_bidx_clr  = 1'b1;
                    t_from_disk <= 1'b0;
                    s_phase     <= PH_DATA_IN;
                    t_st        <= T_DATA_IN;
                end else begin
                    gen_idx <= gen_idx + 9'd1;
                    if (gen_use_rom)
                        gen_rom_ptr <= gen_rom_ptr_p1;
                end
            end else begin
                unique case (t_st)
                    T_BUS_FREE: begin
                        s_bsy <= 1'b0;
                        s_req <= 1'b0;
                        if (s_sel) begin
                            if ((r_sdid == 3'd0 && hdd_present) || (r_sdid == 3'd3)) begin
                                t_id      <= r_sdid;
                                s_bsy     <= 1'b1;
                                t_cdb_idx <= 4'd0;
                                if (s_atn) begin
                                    s_phase <= PH_MSG_OUT;
                                    t_st    <= T_MSG_OUT;
                                end else begin
                                    s_phase <= PH_CMD;
                                    t_st    <= T_CMD;
                                end
                            end
                        end
                    end

                    T_MSG_OUT: begin
                        if (!s_sel) begin
                            if (!s_req && !s_ack) begin
                                s_req <= 1'b1;
                            end else if (s_req && s_ack) begin
                                s_req <= 1'b0;
                                if (r_sodl == 8'h06 || r_sodl == 8'h0C) begin
                                    gen_kind     <= GEN_NONE;
                                    hdd_sd_rd    <= 1'b0;
                                    hdd_sd_wr    <= 1'b0;
                                    fg_cd_sd_rd  <= 1'b0;
                                    cdda_cmd_req <= 1'b0;
                                    t_cur_burst  <= 4'd1;
                                    t_dae_mode   <= 1'b0;
                                    t_st         <= T_WAIT_REL;
                                end else if (!s_atn) begin
                                    s_phase <= PH_CMD;
                                    t_st    <= T_CMD;
                                end
                            end
                        end
                    end

                    T_CMD: begin
                        if (!s_sel) begin
                            if (!s_req && !s_ack) begin
                                if (s_atn) begin
                                    s_phase <= PH_MSG_OUT;
                                    t_st    <= T_MSG_OUT;
                                end else begin
                                    s_req <= 1'b1;
                                end
                            end else if (s_req && s_ack) begin
                                logic [3:0] exp_c;
                                s_req <= 1'b0;
                                exp_c = (t_cdb_idx == 4'd0) ? cdb_expected_len(r_sodl) : t_cdb_len;
                                if (t_cdb_idx < 4'd10)
                                    t_cdb[t_cdb_idx] <= r_sodl;
                                else if (t_cdb_idx == 4'd11)
                                    t_cdb11_b6 <= r_sodl[6];
                                t_cdb_len <= exp_c;
                                if (t_cdb_idx + 4'd1 >= exp_c) begin
                                    t_a8_step <= 1'b0;
                                    t_a8_sub  <= 3'd0;
                                    t_st      <= T_EXEC_CDB;
                                end else begin
                                    t_cdb_idx <= t_cdb_idx + 4'd1;
                                end
                            end
                        end
                    end

                    T_EXEC_CDB: begin
                        if (!s_ack && is_cd && bg_cd_active) begin
                            if (t_cdb[0] == 8'h01 || t_cdb[0] == 8'h0B || t_cdb[0] == 8'h2B ||
                                t_cdb[0] == 8'h08 || t_cdb[0] == 8'h28 || t_cdb[0] == 8'hA8 ||
                                t_cdb[0] == 8'hBE || t_cdb[0] == 8'hD8)
                                cdda_stop_trig <= 1'b1;
                        end else if (!s_ack) begin
                            logic       go_status, err_set, clr_sense, go_gen, go_dout, go_srd, n_from_disk, n_dae;
                            logic [1:0] err_key;
                            logic [2:0] err_asc;
                            gen_kind_t  n_gen_kind;
                            logic [7:0] op;
                            logic [2:0] lun;

                            go_status   = 1'b0;
                            err_set     = 1'b0;
                            clr_sense   = 1'b0;
                            go_gen      = 1'b0;
                            go_dout     = 1'b0;
                            go_srd      = 1'b0;
                            n_from_disk = 1'b0;
                            n_dae       = 1'b0;
                            err_key     = SK_OK;
                            err_asc     = ASC_OK;
                            n_gen_kind  = GEN_NONE;

                            op  = t_cdb[0];
                            lun = t_cdb[1][7:5];
                            t_status_chk  <= 1'b0;
                            t_verify_only <= 1'b0;
                            t_dae_mode    <= 1'b0;
                            t_dae_part    <= 3'd0;

                            if (lun != 3'd0 && op != 8'h12 && op != 8'h03) begin
                                err_set = 1'b1; err_key = SK_ILL; err_asc = ASC_LUN;
                            end else begin
                                unique case (cdb_op_cls)
                                    5'd1: begin // TEST UNIT READY / REZERO / SEEK
                                        if (is_cd && op != 8'h00)
                                            cdda_stop_trig <= 1'b1;
                                        if (is_cd && !cd_media_loaded) begin
                                            err_set = 1'b1; err_key = SK_NRDY; err_asc = ASC_NOMED;
                                        end else begin
                                            clr_sense = 1'b1; go_status = 1'b1;
                                        end
                                    end

                                    5'd2: begin // RESERVE / RELEASE / PREVENT ALLOW / SYNC CACHE
                                        clr_sense = 1'b1; go_status = 1'b1;
                                    end

                                    5'd3: begin // START STOP UNIT
                                        if (is_cd) begin
                                            if (!t_cdb[4][0]) cdda_stop_trig <= 1'b1;
                                            if (t_cdb[4][1:0] == 2'b10) begin
                                                cd_eject_req <= 1'b1; cd_load_val <= 1'b0;
                                                clr_sense = 1'b1; go_status = 1'b1;
                                            end else if (t_cdb[4][1:0] == 2'b11) begin
                                                if (cd_present) begin
                                                    cd_eject_req <= 1'b1; cd_load_val <= 1'b1;
                                                    clr_sense = 1'b1; go_status = 1'b1;
                                                end else begin
                                                    err_set = 1'b1; err_key = SK_NRDY; err_asc = ASC_NOMED;
                                                end
                                            end else if (!cd_media_loaded) begin
                                                err_set = 1'b1; err_key = SK_NRDY; err_asc = ASC_NOMED;
                                            end else begin
                                                clr_sense = 1'b1; go_status = 1'b1;
                                            end
                                        end else begin
                                            clr_sense = 1'b1; go_status = 1'b1;
                                        end
                                    end

                                    5'd4: begin // FORMAT UNIT
                                        if (is_cd || hdd_ro) begin
                                            err_set = 1'b1;
                                            err_key = is_cd ? SK_ILL : SK_WP;
                                            err_asc = is_cd ? ASC_INVOP : ASC_WP;
                                        end else if (t_cdb[1][4]) begin
                                            go_dout = 1'b1;
                                        end else begin
                                            clr_sense = 1'b1; go_status = 1'b1;
                                        end
                                    end

                                    5'd5: begin // SEND DIAGNOSTIC
                                        if (sh_cdb_plen == 16'd0) begin
                                            clr_sense = 1'b1; go_status = 1'b1;
                                        end else begin
                                            go_dout = 1'b1;
                                        end
                                    end

                                    5'd6: begin // VERIFY (10)
                                        if (is_cd && !cd_media_loaded) begin
                                            err_set = 1'b1; err_key = SK_NRDY; err_asc = ASC_NOMED;
                                        end else if (sh_cdb_cnt != 32'd0 && sh_lba_oob) begin
                                            err_set = 1'b1; err_key = SK_ILL; err_asc = ASC_LBA;
                                        end else if (t_cdb[1][1] && sh_cdb_cnt != 32'd0) begin
                                            go_dout       = 1'b1;
                                            n_from_disk   = 1'b1;
                                            t_verify_only <= 1'b1;
                                        end else begin
                                            clr_sense = 1'b1; go_status = 1'b1;
                                        end
                                    end

                                    5'd7: begin // REQUEST SENSE
                                        if (t_cdb[4] == 8'd0) begin
                                            clr_sense = 1'b1; go_status = 1'b1;
                                        end else begin
                                            go_gen     = 1'b1;
                                            n_gen_kind = GEN_SENSE;
                                        end
                                    end

                                    5'd8: begin // INQUIRY
                                        if (t_cdb[1][0]) begin
                                            err_set = 1'b1; err_key = SK_ILL; err_asc = ASC_INVFLD;
                                        end else if (t_cdb[4] == 8'd0) begin
                                            go_status = 1'b1;
                                        end else begin
                                            go_gen     = 1'b1;
                                            n_gen_kind = GEN_INQUIRY;
                                        end
                                    end

                                    5'd9: begin // READ CAPACITY (10)
                                        if (is_cd && !cd_media_loaded) begin
                                            err_set = 1'b1; err_key = SK_NRDY; err_asc = ASC_NOMED;
                                        end else begin
                                            go_gen     = 1'b1;
                                            n_gen_kind = GEN_CAPACITY;
                                        end
                                    end

                                    5'd10: begin // MODE SENSE (6) / (10)
                                        if (sh_mp_len == 9'h1FF || t_cdb[2][7:6] == 2'b11) begin
                                            err_set = 1'b1; err_key = SK_ILL; err_asc = ASC_INVFLD;
                                        end else if (sh_cdb_plen == 16'd0) begin
                                            go_status = 1'b1;
                                        end else begin
                                            go_gen     = 1'b1;
                                            n_gen_kind = (op == 8'h1A) ? GEN_MODESNS6 : GEN_MODESNS10;
                                        end
                                    end

                                    5'd11: begin // MODE SELECT (6) / (10)
                                        if (sh_cdb_plen == 16'd0) begin
                                            go_status = 1'b1;
                                        end else begin
                                            go_dout = 1'b1;
                                        end
                                    end

                                    5'd12: begin // CD-DA / TOC / Sub-Channel
                                        if (!is_cd) begin
                                            err_set = 1'b1; err_key = SK_ILL; err_asc = ASC_INVOP;
                                        end else if (!cd_media_loaded) begin
                                            err_set = 1'b1; err_key = SK_NRDY; err_asc = ASC_NOMED;
                                        end else begin
                                            cdda_cmd_req <= 1'b1;
                                            t_st         <= T_CDDA_WAIT;
                                        end
                                    end

                                    5'd13: begin // READ CD / READ CD-DA (2352B DAE)
                                        if (!is_cd) begin
                                            err_set = 1'b1; err_key = SK_ILL; err_asc = ASC_INVOP;
                                        end else if (!cd_media_loaded) begin
                                            err_set = 1'b1; err_key = SK_NRDY; err_asc = ASC_NOMED;
                                        end else if (sh_cdb_cnt == 32'd0) begin
                                            go_status = 1'b1;
                                        end else begin
                                            go_srd = 1'b1; n_dae = 1'b1;
                                        end
                                    end

                                    5'd14: begin // READ (6) / (10) / (12)
                                        if (is_cd && !cd_media_loaded) begin
                                            err_set = 1'b1; err_key = SK_NRDY; err_asc = ASC_NOMED;
                                        end else if (sh_cdb_cnt == 32'd0) begin
                                            go_status = 1'b1;
                                        end else if (is_cd && op == 8'hA8 && (cd_blk_mode == 2'd2 || t_cdb11_b6)) begin
                                            if (t_cdb11_b6) begin
                                                if (t_a8_sub < 3'd5) begin
                                                    t_a8_acc <= a8_alu_res[19:0];
                                                    t_a8_sub <= t_a8_sub + 3'd1;
                                                end else if (t_a8_sub == 3'd5) begin
                                                    if (!t_a8_step) begin
                                                        t_blks_ld  = 1'b1; t_blks_sel = 2'd3;
                                                        t_a8_step  <= 1'b1;
                                                        t_a8_sub   <= 3'd0;
                                                    end else begin
                                                        t_a8_acc <= a8_alu_res[19:0];
                                                        t_a8_sub <= 3'd6;
                                                    end
                                                end else begin
                                                    t_a8_step <= 1'b0;
                                                    t_a8_sub  <= 3'd0;
                                                    if (sh_dae_cnt_in == 21'd0) begin
                                                        go_status = 1'b1;
                                                    end else begin
                                                        go_srd = 1'b1; n_dae = 1'b1;
                                                    end
                                                end
                                            end else if (sh_dae_cnt_in == 21'd0) begin
                                                go_status = 1'b1;
                                            end else begin
                                                go_srd = 1'b1; n_dae = 1'b1;
                                            end
                                        end else if (sh_lba_oob) begin
                                            err_set = 1'b1; err_key = SK_ILL; err_asc = ASC_LBA;
                                        end else begin
                                            go_srd = 1'b1;
                                        end
                                    end

                                    5'd15: begin // WRITE (6) / WRITE (10)
                                        if (is_cd || hdd_ro) begin
                                            err_set = 1'b1; err_key = SK_WP; err_asc = ASC_WP;
                                        end else if (sh_cdb_cnt == 32'd0) begin
                                            go_status = 1'b1;
                                        end else if (sh_lba_oob) begin
                                            err_set = 1'b1; err_key = SK_ILL; err_asc = ASC_LBA;
                                        end else begin
                                            go_dout     = 1'b1;
                                            n_from_disk = 1'b1;
                                        end
                                    end

                                    default: begin
                                        err_set = 1'b1; err_key = SK_ILL; err_asc = ASC_INVOP;
                                    end
                                endcase
                            end

                            // Single shared CDB dispatch commit
                            if (err_set) begin
                                t_sense_key[is_cd] <= err_key;
                                t_sense_asc[is_cd] <= err_asc;
                                t_status_chk       <= 1'b1;
                                s_phase            <= PH_STATUS;
                                t_st               <= T_STATUS;
                            end else if (go_status) begin
                                if (clr_sense) begin
                                    t_sense_key[is_cd] <= SK_OK;
                                    t_sense_asc[is_cd] <= ASC_OK;
                                end
                                s_phase <= PH_STATUS;
                                t_st    <= T_STATUS;
                            end else if (go_gen) begin
                                gen_kind    <= n_gen_kind;
                                gen_idx     <= 9'd0;
                                gen_limit   <= sh_gen_limit;
                                gen_rom_ptr <= sh_gen_rom_ptr;
                                t_buf_len   <= {4'b0000, sh_gen_limit};
                            end else if (go_dout) begin
                                if (n_from_disk) begin
                                    t_lba_ld  = 1'b1; t_lba_sel  = 2'd0; // sh_cdb_lba_scaled
                                    t_blks_ld = 1'b1; t_blks_sel = 2'd0; // sh_cdb_cnt_scaled
                                end
                                t_cur_burst <= 4'd1;
                                t_bidx_clr  = 1'b1;
                                t_buf_len   <= {3'b000, sh_dout_len};
                                t_from_disk <= n_from_disk;
                                s_phase     <= PH_DATA_OUT;
                                t_st        <= T_DATA_OUT;
                            end else if (go_srd) begin
                                t_dae_mode    <= n_dae;
                                t_cur_burst   <= n_dae ? 4'd1 : t_init_burst;
                                t_lba_ld      = 1'b1; t_lba_sel  = n_dae ? 2'd1 : 2'd0;
                                t_blks_ld     = 1'b1; t_blks_sel = n_dae ? 2'd1 : 2'd0;
                                t_from_disk   <= 1'b1;
                                if (is_cd) begin
                                    cdda_stop_trig <= 1'b1;
                                    fg_cd_sd_rd    <= 1'b1;
                                end else begin
                                    hdd_sd_rd <= 1'b1;
                                end
                                t_st <= T_SD_RD_WAIT;
                            end
                        end
                    end

                    T_CDDA_WAIT: begin
                        if (cdda_cmd_done) begin
                            cdda_cmd_req <= 1'b0;
                            if (cdda_cmd_err) begin
                                t_sense_key[1] <= encode_sense_key(cdda_sense_key);
                                t_sense_asc[1] <= encode_sense_asc(cdda_sense_asc);
                                t_status_chk   <= 1'b1;
                                s_phase        <= PH_STATUS;
                                t_st           <= T_STATUS;
                            end else if (cdda_resp_len != 10'd0) begin
                                t_bidx_clr  = 1'b1;
                                t_buf_len   <= {3'b000, cdda_resp_len};
                                t_from_disk <= 1'b0;
                                s_phase     <= PH_DATA_IN;
                                t_st        <= T_DATA_IN;
                            end else begin
                                t_sense_key[1] <= SK_OK;
                                t_sense_asc[1] <= ASC_OK;
                                s_phase        <= PH_STATUS;
                                t_st           <= T_STATUS;
                            end
                        end
                    end

                    T_SD_RD_WAIT: begin
                        if (hdd_sd_ack) hdd_sd_rd   <= 1'b0;
                        if (cd_sd_ack)  fg_cd_sd_rd <= 1'b0;
                        if (!hdd_sd_rd && !fg_cd_sd_rd && !hdd_sd_ack && !cd_sd_ack) begin
                            t_bidx_clr = 1'b1;
                            t_buf_len  <= (t_dae_mode && t_dae_part == 3'd4) ? 13'd304 : {t_cur_burst, 9'd0};
                            s_phase    <= PH_DATA_IN;
                            t_st       <= T_DATA_IN;
                        end
                    end

                    T_DATA_IN: begin
                        if (!s_req && !s_ack) begin
                            if (s_atn) begin
                                s_phase <= PH_MSG_OUT;
                                t_st    <= T_MSG_OUT;
                            end else begin
                                if (!t_from_disk && t_cdb[0] == 8'h12 && t_cdb[1][7:5] != 3'd0 && t_buf_idx == 13'd0)
                                    s_data_t2i <= 8'h7F;
                                else
                                    s_data_t2i <= scsi_buf_cur;
                                s_req <= 1'b1;
                            end
                        end else if (s_req && s_ack) begin
                            s_req <= 1'b0;
                            if (t_buf_idx_inc >= t_buf_len) begin
                                if (t_from_disk && t_more_blks) begin
                                    t_cur_burst <= t_next_burst;
                                    t_blks_ld   = 1'b1; t_blks_sel = 2'd2;
                                    t_lba_ld    = 1'b1; t_lba_sel  = 2'd2;
                                    if (is_cd) begin
                                        if (t_dae_mode)
                                            t_dae_part <= (t_dae_part == 3'd4) ? 3'd0 : (t_dae_part + 3'd1);
                                        fg_cd_sd_rd <= 1'b1;
                                    end else begin
                                        hdd_sd_rd <= 1'b1;
                                    end
                                    t_st <= T_SD_RD_WAIT;
                                end else begin
                                    t_sense_key[is_cd] <= SK_OK;
                                    t_sense_asc[is_cd] <= ASC_OK;
                                    s_phase <= PH_STATUS;
                                    t_st    <= T_STATUS;
                                end
                            end else begin
                                t_bidx_inc = 1'b1;
                            end
                        end
                    end

                    T_DATA_OUT: begin
                        if (!s_req && !s_ack) begin
                            if (s_atn) begin
                                s_phase <= PH_MSG_OUT;
                                t_st    <= T_MSG_OUT;
                            end else begin
                                s_req <= 1'b1;
                            end
                        end else if (s_req && s_ack) begin
                            logic       is_msel6, is_msel10;
                            logic [9:0] msel_adj, msel_rel;
                            s_req       <= 1'b0;
                            t_dout_we   <= 1'b1;
                            t_dout_addr <= t_buf_idx[8:0];
                            t_dout_data <= r_sodl;

                            is_msel6  = (t_cdb[0] == 8'h15);
                            is_msel10 = (t_cdb[0] == 8'h55);
                            msel_adj  = is_msel10 ? (t_buf_idx[9:0] - 10'd4) : t_buf_idx[9:0];

                            if (t_buf_idx == 13'd2) msel_b2 <= r_sodl;
                            if (is_msel6 || is_msel10) begin
                                if (!t_from_disk && is_cd && (t_buf_idx == (is_msel10 ? 13'd2 : 13'd1)))
                                    cd_med_type <= r_sodl;
                                if (msel_adj == 10'd3)
                                    msel_bdlen <= r_sodl;
                                if (!t_from_disk && is_cd && (|msel_bdlen[7:3]) && msel_adj == 10'd4)
                                    cd_density <= r_sodl;
                                if (msel_adj == 10'd9)
                                    msel_b9_zero <= (r_sodl == 8'h00);
                                if (msel_adj == 10'd10)
                                    msel_b10_code <= (r_sodl == 8'h02) ? 2'd1 :
                                                     (r_sodl == 8'h08) ? 2'd2 :
                                                     (r_sodl == 8'h09) ? 2'd3 : 2'd0;
                                if (!t_from_disk && is_cd && (|msel_bdlen[7:3]) && msel_adj == 10'd11 && msel_b9_zero) begin
                                    if (msel_b10_code == 2'd1 && r_sodl == 8'h00)      cd_blk_mode <= 2'd1;
                                    else if (msel_b10_code == 2'd2 && r_sodl == 8'h00) cd_blk_mode <= 2'd0;
                                    else if (msel_b10_code == 2'd3 && r_sodl == 8'h30) cd_blk_mode <= 2'd2;
                                end
                                if (!t_from_disk && is_cd) begin
                                    msel_rel = msel_adj - (10'd4 + {2'b00, msel_bdlen});
                                    if (msel_rel == 10'd0)
                                        msel_pcode <= r_sodl[5:0];
                                    else if (msel_pcode == 6'h0E) begin
                                        unique case (msel_rel)
                                            10'd2:  mp0e_sotc_lat   <= r_sodl[1];
                                            10'd8:  mp0e_p0_sel_lat <= r_sodl[3:0];
                                            10'd9:  mp0e_p0_vol_lat <= r_sodl;
                                            10'd10: mp0e_p1_sel_lat <= r_sodl[3:0];
                                            10'd11: begin
                                                mp0e_p1_vol_lat <= r_sodl;
                                                mp0e_we_pulse   <= 1'b1;
                                            end
                                            default: ;
                                        endcase
                                    end
                                end
                            end

                            if (!t_from_disk && t_cdb[0] == 8'h04 && t_buf_idx == 13'd3 && {msel_b2, r_sodl} != 16'd0) begin
                                logic [15:0] def_rem;
                                def_rem    = {msel_b2, r_sodl};
                                t_buf_len  <= {3'b000, 10'd4 + ((def_rem > 16'd252) ? 10'd252 : def_rem[9:0])};
                                t_bidx_inc = 1'b1; // 3 + 1 == 4
                            end else if (t_buf_idx_inc >= t_buf_len) begin
                                if (t_from_disk && !t_verify_only) begin
                                    hdd_sd_wr <= 1'b1;
                                    t_st      <= T_SD_WR_WAIT;
                                end else if (t_from_disk && t_verify_only) begin
                                    if (t_more_blks) begin
                                        t_blks_ld  = 1'b1; t_blks_sel = 2'd2;
                                        t_bidx_clr = 1'b1;
                                    end else begin
                                        t_sense_key[is_cd] <= SK_OK;
                                        t_sense_asc[is_cd] <= ASC_OK;
                                        s_phase            <= PH_STATUS;
                                        t_st               <= T_STATUS;
                                    end
                                end else begin
                                    t_sense_key[is_cd] <= SK_OK;
                                    t_sense_asc[is_cd] <= ASC_OK;
                                    s_phase            <= PH_STATUS;
                                    t_st               <= T_STATUS;
                                end
                            end else begin
                                t_bidx_inc = 1'b1;
                            end
                        end
                    end

                    T_SD_WR_WAIT: begin
                        if (hdd_sd_ack) hdd_sd_wr <= 1'b0;
                        if (!hdd_sd_wr && !hdd_sd_ack) begin
                            if (t_more_blks) begin
                                t_blks_ld  = 1'b1; t_blks_sel = 2'd2;
                                t_lba_ld   = 1'b1; t_lba_sel  = 2'd2;
                                t_bidx_clr = 1'b1;
                                s_phase    <= PH_DATA_OUT;
                                t_st       <= T_DATA_OUT;
                            end else begin
                                s_phase <= PH_STATUS;
                                t_st    <= T_STATUS;
                            end
                        end
                    end

                    T_STATUS: begin
                        if (!s_req && !s_ack) begin
                            s_data_t2i <= t_status_chk ? 8'h02 : 8'h00;
                            s_req      <= 1'b1;
                        end else if (s_req && s_ack) begin
                            s_req   <= 1'b0;
                            s_phase <= PH_MSG_IN;
                            t_st    <= T_MSG_IN;
                        end
                    end

                    T_MSG_IN: begin
                        if (!s_req && !s_ack) begin
                            s_data_t2i <= 8'h00;
                            s_req      <= 1'b1;
                        end else if (s_req && s_ack) begin
                            s_req <= 1'b0;
                            t_st  <= T_WAIT_REL;
                        end
                    end

                    T_WAIT_REL: begin
                        if (!s_ack) begin
                            s_bsy <= 1'b0;
                            t_st  <= T_BUS_FREE;
                        end
                    end

                    default: t_st <= T_BUS_FREE;
                endcase
            end

            // Single-site target buffer index, LBA, and block-counter updates
            if (t_bidx_clr)      t_buf_idx <= 13'd0;
            else if (t_bidx_inc) t_buf_idx <= t_buf_idx_inc;

            if (t_lba_ld) begin
                unique case (t_lba_sel)
                    2'd0:    t_sd_lba_cur <= sh_cdb_lba_scaled;
                    2'd1:    t_sd_lba_cur <= sh_dae_sd_lba;
                    default: t_sd_lba_cur <= t_sd_lba_next;
                endcase
            end
            if (t_blks_ld) begin
                unique case (t_blks_sel)
                    2'd0: t_sd_blks_rem <= sh_cdb_cnt_scaled;
                    2'd1: t_sd_blks_rem <= sh_dae_sd_cnt;
                    2'd2: t_sd_blks_rem <= t_sd_blks_dec;
                    2'd3: t_sd_blks_rem <= {4'd0, a8_alu_res[19:0]};
                endcase
            end
            end
        end
    end

    // -----------------------------------------------------------------------
    // 53C810 Core Registers & SCRIPTS Engine (unified rst || SRST clear)
    // -----------------------------------------------------------------------
    wire sc_wl_fire = !core_rst && scripts_running && pci_bm_en && (
        ((sc_st == SC_DECODE) && (sc_insn[31:30] == 2'd1) && (sc_insn[29:27] >= 3'd5) &&
         !host_reg_acc && sc_rd_rdy && !sc_insn[23] && (sc_insn[7:0] == 8'h00) &&
         (r_dsps == 32'd0) && (sc_insn[29:27] != 3'd6) && (sc_insn[22:16] != R_SFBR)) ||
        ((sc_st == SC_MMOVE_WR) && mm_is_io && !host_reg_wr)
    );
    wire [3:0] m10k_raw_be = (!core_rst && !r_istat_srst)
                           ? (host_reg_wr ? h_be_le : (sc_wl_fire ? (4'b0001 << sc_wl_addr[1:0]) : 4'h0))
                           : 4'h0;
    assign m10k_we_w  = {m10k_raw_be[3:1], (m10k_raw_be[0] && (wl_dw_comb != 5'd5))};
    assign m10k_wa_w  = wl_dw_comb;
    assign m10k_wd0_w = wl_data_cmb[7:0];
    assign m10k_wd1_w = (wl_dw_comb == 5'd18) ? (wl_data_cmb[15:8]  & 8'h0F) : wl_data_cmb[15:8];
    assign m10k_wd2_w = (wl_dw_comb == 5'd8)  ? (wl_data_cmb[23:16] & 8'h18) :
                        (wl_dw_comb == 5'd17) ? (wl_data_cmb[23:16] & 8'h0F) :
                        (wl_dw_comb == 5'd19) ? (wl_data_cmb[23:16] & 8'h9B) : wl_data_cmb[23:16];
    assign m10k_wd3_w = (wl_dw_comb == 5'd6)  ? (wl_data_cmb[31:24] & 8'h0A) :
                        (wl_dw_comb == 5'd17) ? (wl_data_cmb[31:24] & 8'hC3) :
                        (wl_dw_comb == 5'd19) ? (wl_data_cmb[31:24] & 8'hF5) : wl_data_cmb[31:24];

    always_ff @(posedge clk) begin
        cfg_reg_rd_rdy <= !rst && cfg_req && !cfg_we && cfg_reg[7] && !cfg_reg_rd_rdy;
        host_rd_rdy    <= !rst && host_reg_rd && !host_rd_rdy;
        sc_rd_rdy      <= !core_rst && !host_reg_rd;
        sc_mm_rdy      <= !core_rst && (sc_st == SC_MMOVE_RD) && mm_is_io && !host_reg_acc && !sc_mm_rdy;

        if (core_rst) begin
            mlab_v0            <= 5'd0;
            mlab_v1            <= 4'd0;
            mlab_v2            <= 5'd0;
            mlab_v3            <= 4'd0;
            r_scntl0_trg       <= 1'b0;
            r_scntl1_con       <= 1'b0;
            r_scntl1_rst       <= 1'b0;
            r_scntl2_sdu       <= 1'b0;
            r_scntl3           <= 8'h00;
            r_sxfer            <= 8'h00;
            r_sdid             <= 3'd0;
            r_sfbr             <= 8'h00;
            r_dstat_bits       <= 4'd0;
            r_istat_abrt       <= 1'b0;
            r_istat_srst       <= srst_now && !rst;
            r_istat_sigp       <= 1'b0;
            r_istat_sem        <= 1'b0;
            r_istat_intf       <= 1'b0;
            r_dfifo            <= 7'd0;
            r_dmode_siom       <= 1'b0;
            r_dmode_diom       <= 1'b0;
            r_dmode_man        <= 1'b0;
            r_dien_bits        <= 6'd0;
            r_dcntl_bits       <= 3'd0;
            r_sien0            <= 8'h00;
            r_sien1            <= 3'd0;
            r_sist0_bits       <= 4'd0;
            r_sist1_sto        <= 1'b0;
            stacked_dstat_bits <= 4'd0;
            stacked_sist0_bits <= 4'd0;
            stacked_sist1_sto  <= 1'b0;
            dma_irq            <= 1'b0;
            scsi_irq_latch     <= 2'b00;
            scripts_running    <= 1'b0;
            if (rst) scripts_carry <= 1'b0;
            sc_st              <= SC_IDLE;
            s_sel              <= 1'b0;
            s_ack              <= 1'b0;
            s_atn              <= 1'b0;
            s_rst              <= 1'b0;
            bm_req             <= 1'b0;
            bm_we              <= 1'b0;
            r_dsa              <= 32'd0;
            r_temp             <= 32'd0;
            r_dnad             <= 32'd0;
            r_dsp              <= 32'd0;
            r_dsps             <= 32'd0;
            r_dbc              <= 24'd0;
            r_dcmd             <= 8'h00;
            r_sidl             <= 8'h00;
            r_sodl             <= 8'h00;
            bm_wc_be           <= 4'b0000;
            bm_wc_data         <= 32'd0;
            bm_wc_addr         <= 30'd0;
            wc_pend_abrt       <= 1'b0;
            wc_pend_udc        <= 1'b0;
            wc_pend_rst        <= 1'b0;
            bm_rd_valid        <= 1'b0;
            bm_rd_tag          <= 30'd0;
            bm_rd_data         <= 32'd0;
        end else begin
            logic        sc_wl_en;
            logic  [3:0] wl_be;
            logic        bm_addr_ld;
            logic  [1:0] bm_be_mode; // 0=4'hF, 1=byte lane, 2=wc_next_be, 3=bm_wc_be
            logic  [2:0] bm_addr_sel;
            logic        bm_wc_started_now, bm_wc_cleared_now;
            logic        mm_src_ld, mm_src_sum, mm_dst_ld, mm_dst_sum;
            logic        sc_dsp_we;
            logic  [1:0] sc_dsp_sel;
            logic        sc_dnad_we;
            logic  [1:0] sc_dnad_sel;
            logic        sc_dbc_we, sc_dbc_from_dec;
            logic        sc_dfifo_we;
            logic  [1:0] sc_dfifo_sel;
            logic        do_finish_sc, set_intfly, clr_sigp;
            logic        fire_dma_irq, fire_scsi_irq, fire_fin_insn;
            logic  [7:0] fire_dma_cause, fire_sist0, fire_sist1;

            sc_wl_en          = 1'b0;
            bm_addr_ld        = 1'b0;
            bm_be_mode        = 2'd0;
            bm_addr_sel       = 3'd0;
            bm_wc_started_now = 1'b0;
            bm_wc_cleared_now = 1'b0;
            mm_src_ld         = 1'b0;
            mm_src_sum        = 1'b0;
            mm_dst_ld         = 1'b0;
            mm_dst_sum        = 1'b0;
            sc_dsp_we         = 1'b0;
            sc_dsp_sel        = 2'd0;
            sc_dnad_we        = 1'b0;
            sc_dnad_sel       = 2'd0;
            sc_dbc_we         = 1'b0;
            sc_dbc_from_dec   = 1'b0;
            sc_dfifo_we       = 1'b0;
            sc_dfifo_sel      = 2'd0;
            do_finish_sc      = 1'b0;
            set_intfly        = 1'b0;
            clr_sigp          = 1'b0;
            fire_dma_irq      = 1'b0;
            fire_dma_cause    = 8'h00;
            fire_scsi_irq     = 1'b0;
            fire_sist0        = 8'h00;
            fire_sist1        = 8'h00;
            fire_fin_insn     = 1'b0;

            if (s_rst) bm_rd_valid <= 1'b0;

            // Promote stacked interrupts once active status is cleared
            if (r_dstat_bits == 4'd0 && !scsi_pend &&
                (stacked_dstat_bits != 4'd0 || stacked_sist0_bits != 4'd0 || stacked_sist1_sto)) begin
                r_dstat_bits <= stacked_dstat_bits;
                r_sist0_bits <= r_sist0_bits | stacked_sist0_bits;
                r_sist1_sto  <= r_sist1_sto  | stacked_sist1_sto;
                if ((stacked_dstat & r_dien) != 8'h00) dma_irq <= 1'b1;
                if ((stacked_sist0 & r_sien0) != 8'h00) scsi_irq_latch[0] <= 1'b1;
                if (stacked_sist1_sto && r_sien1[2]) scsi_irq_latch[1] <= 1'b1;
                stacked_dstat_bits <= 4'd0;
                stacked_sist0_bits <= 4'd0;
                stacked_sist1_sto  <= 1'b0;
            end

            // Host operating register read side effects (clear-on-read status & SIGP on M10K ack cycle)
            if (host_reg_rd && host_rd_rdy) begin
                if (h_be_le[0] && h_dw == 5'd3)  begin r_dstat_bits <= 4'd0; dma_irq <= 1'b0; end
                if (h_be_le[2] && h_dw == 5'd16) begin r_sist0_bits <= 4'd0; scsi_irq_latch[0] <= 1'b0; end
                if (h_be_le[3] && h_dw == 5'd16) begin r_sist1_sto  <= 1'b0; scsi_irq_latch[1] <= 1'b0; end
                if (h_be_le[2] && h_dw == 5'd6)  r_istat_sigp <= 1'b0;
            end

            // Track unexpected disconnect when target drops BSY while SCNTL1[4] connected
            if (!s_bsy && r_scntl1_con) begin
                r_scntl1_con <= 1'b0;
                if (r_scntl2_sdu && sc_st != SC_WAIT_DISC) begin
                    fire_scsi_irq = 1'b1;
                    fire_sist0    = fire_sist0 | SIST0_UDC;
                end
            end

            // NCR 53C810 SCRIPTS Processor State Machine
            if (scripts_running && pci_bm_en) begin
                if (wc_pend_any && bm_wc_dirty && !bm_wr_inflight) begin
                    bm_req      <= 1'b1;
                    bm_we       <= 1'b1;
                    bm_addr_ld   = 1'b1;
                    bm_addr_sel  = 3'd5; // bm_wc_addr
                    bm_be_mode   = 2'd3; // bm_wc_be
                    bm_wdata_be <= bm_wc_data;
                    bm_rd_valid <= 1'b0;
                    sc_st       <= SC_XFER_FLUSH;
                end else unique case (sc_st)
                    SC_IDLE: begin
                        if (r_dsp[1:0] != 2'b00) begin
                            fire_dma_irq   = 1'b1;
                            fire_dma_cause = fire_dma_cause | DSTAT_IID;
                        end else begin
                            bm_req      <= 1'b1;
                            bm_we       <= 1'b0;
                            bm_addr_ld  = 1'b1;
                            bm_addr_sel = 3'd2; // r_dsp directly
                            sc_st       <= SC_FETCH_CMD;
                        end
                    end

                    SC_FETCH_CMD: begin
                        bm_rd_valid <= 1'b0;
                        if (bm_rvalid) begin
                            sc_insn     <= bm_rdata_le;
                            sc_dbc_we   = 1'b1;
                            r_dcmd      <= bm_rdata_le[31:24];
                            bm_req      <= 1'b1;
                            bm_we       <= 1'b0;
                            bm_addr_ld  = 1'b1;
                            bm_addr_sel = 3'd0; // r_dsp + 4
                            sc_st       <= SC_FETCH_DSPS;
                        end
                    end

                    SC_FETCH_DSPS: begin
                        if (bm_rvalid) begin
                            bm_req     <= 1'b0;
                            r_dsps     <= bm_rdata_le;
                            sc_dsp_we  = 1'b1;
                            sc_dsp_sel = 2'd0; // r_dsp + 8

                            if (sc_insn[31:30] == 2'd3) begin
                                mm_src_ld   = 1'b1;
                                bm_req      <= 1'b1;
                                bm_we       <= 1'b0;
                                bm_addr_ld  = 1'b1;
                                bm_addr_sel = 3'd0; // r_dsp + 8
                                sc_st       <= SC_FETCH_MM3;
                            end else begin
                                sc_st <= SC_DECODE;
                            end
                        end
                    end

                    SC_FETCH_MM3: begin
                        if (bm_rvalid) begin
                            bm_req     <= 1'b0;
                            mm_dst_ld  = 1'b1;
                            sc_dsp_we  = 1'b1;
                            sc_dsp_sel = 2'd0; // r_dsp + 4
                            if (sc_insn[29:24] != 6'd0) begin
                                fire_dma_irq   = 1'b1;
                                fire_dma_cause = fire_dma_cause | DSTAT_IID;
                            end else if (sc_insn[23:0] != 24'd0) begin
                                sc_st <= SC_MMOVE_RD;
                            end else begin
                                fire_fin_insn = 1'b1;
                            end
                        end
                    end

                    SC_DECODE: begin
                        unique case (sc_insn[31:30])
                            2'd0: begin
                                if (!sc_insn[27] || r_scntl0_trg || sc_insn[29:28] == 2'b11) begin
                                    fire_dma_irq   = 1'b1;
                                    fire_dma_cause = fire_dma_cause | DSTAT_IID;
                                end else if (sc_insn[28]) begin
                                    bm_req      <= 1'b1;
                                    bm_we       <= 1'b0;
                                    bm_addr_ld  = 1'b1;
                                    bm_addr_sel = 3'd1; // sc_ptr_sum
                                    mm_src_ld   = 1'b1;
                                    mm_src_sum  = 1'b1;
                                    sc_st       <= SC_BM_TBL_CBC;
                                end else if (sc_insn[29]) begin
                                    bm_req      <= 1'b1;
                                    bm_we       <= 1'b0;
                                    bm_addr_ld  = 1'b1;
                                    bm_addr_sel = 3'd3; // r_dsps directly
                                    sc_st       <= SC_BM_TBL_ADR;
                                end else begin
                                    sc_dnad_we  = 1'b1;
                                    sc_dnad_sel = 2'd0; // r_dsps
                                    if (sc_insn[23:0] == 24'd0) begin
                                        fire_dma_irq   = 1'b1;
                                        fire_dma_cause = fire_dma_cause | DSTAT_IID;
                                    end else begin
                                        sc_dfifo_we     = 1'b1;
                                        sc_dfifo_sel    = 2'd0; // sc_insn[6:0]
                                        first_xfer_byte <= 1'b1;
                                        sc_st           <= SC_XFER_CHECK;
                                    end
                                end
                            end

                            2'd1: begin
                                logic [2:0] subop;
                                subop = sc_insn[29:27];
                                if (subop >= 3'd5) begin
                                    if (!host_reg_acc && sc_rd_rdy) begin
                                        if (sc_insn[23] || sc_insn[7:0] != 8'h00 || r_dsps != 32'd0) begin
                                            fire_dma_irq   = 1'b1;
                                            fire_dma_cause = fire_dma_cause | DSTAT_IID;
                                        end else begin
                                            if (subop != 3'd5 && sc_insn[26:24] != 3'd0 && sc_insn[22:16] == R_CTEST2)
                                                clr_sigp = 1'b1;
                                            if (sc_alu_carry_en)
                                                scripts_carry <= sc_alu_carry_next;
                                            if (subop == 3'd6 || sc_insn[22:16] == R_SFBR)
                                                r_sfbr <= sc_alu_res8;
                                            else
                                                sc_wl_en = 1'b1;
                                            do_finish_sc = 1'b1;
                                        end
                                    end
                                end else if (subop == 3'd3 || subop == 3'd4) begin
                                    logic is_set;
                                    is_set = (subop == 3'd3);
                                    if (sc_insn[10]) scripts_carry <= is_set;
                                    if (sc_insn[9])  r_scntl0_trg  <= is_set;
                                    if (sc_insn[6])  s_ack <= is_set;
                                    if (sc_insn[3])  s_atn <= is_set;
                                    fire_fin_insn = 1'b1;
                                end else begin
                                    sc_dnad_we  = 1'b1;
                                    sc_dnad_sel = sc_insn[26] ? 2'd1 : 2'd0; // sc_dsp_sum : r_dsps
                                    if (subop == 3'd0) begin
                                        if (sc_insn[25]) begin
                                            bm_req      <= 1'b1;
                                            bm_we       <= 1'b0;
                                            bm_addr_ld  = 1'b1;
                                            bm_addr_sel = 3'd1; // sc_ptr_sum
                                            sc_st       <= SC_SEL_TBL;
                                        end else begin
                                            r_sdid <= sc_insn[18:16];
                                            s_sel  <= 1'b1;
                                            if (sc_insn[24]) s_atn <= 1'b1;
                                            sc_st  <= SC_SELECTING;
                                        end
                                    end else if (subop == 3'd1) begin
                                        r_scntl2_sdu <= 1'b0;
                                        sc_st        <= SC_WAIT_DISC;
                                    end else begin
                                        if (r_istat_sigp) begin
                                            sc_dsp_we     = 1'b1;
                                            sc_dsp_sel    = sc_insn[26] ? 2'd0 : 2'd1;
                                            fire_fin_insn = 1'b1;
                                        end
                                    end
                                end
                            end

                            2'd2: sc_st <= SC_WAIT_PHASE;
                            default: ;
                        endcase
                    end

                    SC_BM_TBL_CBC: begin
                        if (bm_rvalid) begin
                            sc_dbc_we   = 1'b1;
                            r_dcmd      <= sc_insn[31:24];
                            bm_req      <= 1'b1;
                            bm_we       <= 1'b0;
                            bm_addr_ld  = 1'b1;
                            bm_addr_sel = 3'd1; // mm_src + 4
                            sc_st       <= SC_BM_TBL_ADR;
                        end
                    end

                    SC_BM_TBL_ADR: begin
                        if (bm_rvalid) begin
                            bm_req      <= 1'b0;
                            sc_dnad_we  = 1'b1;
                            sc_dnad_sel = 2'd3; // bm_rdata_le
                            if (r_dbc == 24'd0) begin
                                fire_dma_irq   = 1'b1;
                                fire_dma_cause = fire_dma_cause | DSTAT_IID;
                            end else begin
                                sc_dfifo_we     = 1'b1;
                                sc_dfifo_sel    = 2'd1; // r_dbc[6:0]
                                first_xfer_byte <= 1'b1;
                                sc_st           <= SC_XFER_CHECK;
                            end
                        end
                    end

                    SC_SEL_TBL: begin
                        if (bm_rvalid) begin
                            bm_req   <= 1'b0;
                            r_sxfer  <= bm_rdata_le[15:8];
                            r_sdid   <= bm_rdata_le[18:16];
                            r_scntl3 <= bm_rdata_le[31:24];
                            s_sel    <= 1'b1;
                            if (sc_insn[24]) s_atn <= 1'b1;
                            sc_st    <= SC_SELECTING;
                        end
                    end

                    SC_SELECTING: begin
                        if (s_bsy) begin
                            s_sel        <= 1'b0;
                            r_scntl1_con <= 1'b1;
                            r_scntl2_sdu <= 1'b1;
                            if (r_sien0[6]) begin
                                fire_scsi_irq = 1'b1;
                                fire_sist0    = fire_sist0 | SIST0_CMP;
                            end else begin
                                r_sist0_bits[2] <= 1'b1;
                                fire_fin_insn    = 1'b1;
                            end
                        end else if ((r_sdid != 3'd0 || !hdd_present) && (r_sdid != 3'd3)) begin
                            s_sel         <= 1'b0;
                            s_atn         <= 1'b0;
                            fire_scsi_irq  = 1'b1;
                            fire_sist1     = fire_sist1 | SIST1_STO;
                        end
                    end

                    SC_WAIT_DISC: begin
                        if (!s_bsy && !s_sel) begin
                            r_scntl1_con  <= 1'b0;
                            fire_fin_insn  = 1'b1;
                        end
                    end

                    SC_WAIT_PHASE: begin
                        if (!sc_insn[16] || (s_req && !s_ack)) begin
                            logic [2:0] tc_op;
                            logic       wanted, take;

                            tc_op  = sc_insn[29:27];
                            wanted = sc_insn[19];
                            take   = 1'b1;

                            if (tc_op > 3'd3 || sc_insn[22] || (sc_insn[21] && (sc_insn[18:17] != 2'b00))) begin
                                fire_dma_irq   = 1'b1;
                                fire_dma_cause = fire_dma_cause | DSTAT_IID;
                            end else begin
                                if (sc_insn[21]) begin
                                    take = (scripts_carry == wanted);
                                end else begin
                                    if (sc_insn[17])
                                        take = take && ((s_phase == sc_insn[26:24]) == wanted);
                                    if (sc_insn[18])
                                        take = take && ((((r_sfbr ^ sc_insn[7:0]) & (~sc_insn[15:8])) == 8'h00) == wanted);
                                    if (sc_insn[18:17] == 2'b00)
                                        take = wanted;
                                end

                                if (take) begin
                                    unique case (tc_op)
                                        3'd0: begin
                                            sc_dsp_we     = 1'b1;
                                            sc_dsp_sel    = sc_insn[23] ? 2'd0 : 2'd1;
                                            fire_fin_insn = 1'b1;
                                        end
                                        3'd1: begin
                                            r_temp        <= r_dsp;
                                            sc_dsp_we     = 1'b1;
                                            sc_dsp_sel    = sc_insn[23] ? 2'd0 : 2'd1;
                                            fire_fin_insn = 1'b1;
                                        end
                                        3'd2: begin
                                            sc_dsp_we     = 1'b1;
                                            sc_dsp_sel    = 2'd2; // r_temp
                                            fire_fin_insn = 1'b1;
                                        end
                                        3'd3: begin
                                            if (sc_insn[20]) begin
                                                set_intfly    = 1'b1;
                                                fire_fin_insn = 1'b1;
                                            end else begin
                                                fire_dma_irq   = 1'b1;
                                                fire_dma_cause = fire_dma_cause | DSTAT_SIR;
                                            end
                                        end
                                        default: fire_fin_insn = 1'b1;
                                    endcase
                                end else begin
                                    fire_fin_insn = 1'b1;
                                end
                            end
                        end
                    end

                    SC_XFER_CHECK: begin
                        if (s_req && !s_ack) begin
                            if (s_phase != r_dcmd[2:0]) begin
                                if (bm_wc_dirty) begin
                                    bm_req            <= 1'b1;
                                    bm_we             <= 1'b1;
                                    bm_addr_ld         = 1'b1;
                                    bm_addr_sel        = 3'd5; // bm_wc_addr
                                    bm_be_mode         = 2'd3; // bm_wc_be
                                    bm_wdata_be       <= bm_wc_data;
                                    bm_rd_valid       <= 1'b0;
                                    bm_wc_started_now  = 1'b1;
                                    sc_st             <= SC_XFER_FLUSH;
                                end else begin
                                    fire_scsi_irq = 1'b1;
                                    fire_sist0    = fire_sist0 | SIST0_MA;
                                end
                            end else begin
                                first_xfer_byte <= 1'b0;
                                if (s_phase[0]) begin
                                    r_sidl <= s_data_t2i;
                                    if (first_xfer_byte) r_sfbr <= s_data_t2i;
                                    bm_wc_data        <= wc_next_data;
                                    bm_wc_be          <= wc_next_be;
                                    bm_wc_addr        <= r_dnad[31:2];
                                    bm_wc_started_now  = 1'b1;
                                    bm_rd_valid       <= 1'b0;
                                    if (sc_wc_flush_now) begin
                                        bm_req      <= 1'b1;
                                        bm_we       <= 1'b1;
                                        bm_addr_ld   = 1'b1;
                                        bm_addr_sel  = 3'd4; // r_dnad[31:2]
                                        bm_be_mode   = 2'd2; // wc_next_be
                                        bm_wdata_be <= wc_next_data;
                                        sc_st       <= SC_XFER_MEMWR;
                                    end else begin
                                        sc_dnad_we      = 1'b1;
                                        sc_dnad_sel     = 2'd2; // r_dnad + 1
                                        sc_dbc_we       = 1'b1;
                                        sc_dbc_from_dec = 1'b1;
                                        sc_dfifo_we     = 1'b1;
                                        sc_dfifo_sel    = 2'd2; // r_dbc_dec[6:0]
                                        s_ack           <= 1'b1;
                                        sc_st           <= SC_XFER_ACK;
                                    end
                                end else if (bm_rd_hit) begin
                                    r_sodl <= sc_bm_rd_byte;
                                    if (r_dbc_dec == 24'd0 && s_phase == PH_MSG_OUT)
                                        s_atn <= 1'b0;
                                    sc_dnad_we      = 1'b1;
                                    sc_dnad_sel     = 2'd2; // r_dnad + 1
                                    sc_dbc_we       = 1'b1;
                                    sc_dbc_from_dec = 1'b1;
                                    sc_dfifo_we     = 1'b1;
                                    sc_dfifo_sel    = 2'd2; // r_dbc_dec[6:0]
                                    s_ack           <= 1'b1;
                                    sc_st           <= SC_XFER_ACK;
                                end else begin
                                    bm_req      <= 1'b1;
                                    bm_we       <= 1'b0;
                                    bm_addr_ld   = 1'b1;
                                    bm_addr_sel  = 3'd4; // r_dnad[31:2]
                                    sc_st       <= SC_XFER_MEMRD;
                                end
                            end
                        end
                    end

                    SC_XFER_MEMRD: begin
                        if (bm_rvalid) begin
                            bm_req          <= 1'b0;
                            bm_rd_valid     <= 1'b1;
                            bm_rd_tag       <= r_dnad[31:2];
                            bm_rd_data      <= bm_rdata_be;
                            r_sodl          <= sc_bm_rd_byte;
                            if (r_dbc_dec == 24'd0 && s_phase == PH_MSG_OUT)
                                s_atn <= 1'b0;
                            sc_dnad_we      = 1'b1;
                            sc_dnad_sel     = 2'd2; // r_dnad + 1
                            sc_dbc_we       = 1'b1;
                            sc_dbc_from_dec = 1'b1;
                            sc_dfifo_we     = 1'b1;
                            sc_dfifo_sel    = 2'd2; // r_dbc_dec[6:0]
                            s_ack           <= 1'b1;
                            sc_st           <= SC_XFER_ACK;
                        end
                    end

                    SC_XFER_MEMWR: begin
                        if (bm_ack) begin
                            bm_req            <= 1'b0;
                            bm_we             <= 1'b0;
                            bm_wc_be          <= 4'b0000;
                            bm_wc_cleared_now  = 1'b1;
                            sc_dnad_we         = 1'b1;
                            sc_dnad_sel        = 2'd2; // r_dnad + 1
                            sc_dbc_we          = 1'b1;
                            sc_dbc_from_dec    = 1'b1;
                            sc_dfifo_we        = 1'b1;
                            sc_dfifo_sel       = 2'd2; // r_dbc_dec[6:0]
                            if (wc_pend_any) begin
                                if (wc_pend_abrt) begin
                                    fire_dma_irq   = 1'b1;
                                    fire_dma_cause = fire_dma_cause | DSTAT_ABRT;
                                end
                                if (wc_pend_udc || wc_pend_rst) begin
                                    fire_scsi_irq = 1'b1;
                                    fire_sist0    = fire_sist0 | (wc_pend_udc ? SIST0_UDC : 8'h00) |
                                                    (wc_pend_rst ? SIST0_RST : 8'h00);
                                end
                                wc_pend_abrt <= 1'b0;
                                wc_pend_udc  <= 1'b0;
                                wc_pend_rst  <= 1'b0;
                            end else begin
                                s_ack <= 1'b1;
                                sc_st <= SC_XFER_ACK;
                            end
                        end
                    end

                    SC_XFER_FLUSH: begin
                        if (bm_ack) begin
                            bm_req            <= 1'b0;
                            bm_we             <= 1'b0;
                            bm_wc_be          <= 4'b0000;
                            bm_wc_cleared_now  = 1'b1;
                            if (wc_pend_any) begin
                                if (wc_pend_abrt) begin
                                    fire_dma_irq   = 1'b1;
                                    fire_dma_cause = fire_dma_cause | DSTAT_ABRT;
                                end
                                if (wc_pend_udc || wc_pend_rst) begin
                                    fire_scsi_irq = 1'b1;
                                    fire_sist0    = fire_sist0 | (wc_pend_udc ? SIST0_UDC : 8'h00) |
                                                    (wc_pend_rst ? SIST0_RST : 8'h00);
                                end
                                wc_pend_abrt <= 1'b0;
                                wc_pend_udc  <= 1'b0;
                                wc_pend_rst  <= 1'b0;
                            end else begin
                                sc_st <= SC_XFER_CHECK;
                            end
                        end
                    end

                    SC_XFER_ACK: begin
                        if (!s_req) begin
                            if (r_dbc == 24'd0) begin
                                if (r_dcmd[2:0] != PH_MSG_IN)
                                    s_ack <= 1'b0;
                                fire_fin_insn = 1'b1;
                            end else begin
                                s_ack <= 1'b0;
                                sc_st <= SC_XFER_CHECK;
                            end
                        end
                    end

                    SC_MMOVE_RD: begin
                        if (mm_is_io) begin
                            bm_req <= 1'b0;
                            if (!host_reg_acc && sc_mm_rdy) begin
                                if (mm_src[6:0] == R_CTEST2) clr_sigp = 1'b1;
                                mm_byte_latch <= sc_rreg_val;
                                mm_src_ld     = 1'b1;
                                mm_src_sum    = 1'b1;
                                sc_st         <= SC_MMOVE_WR;
                            end
                        end else begin
                            bm_req      <= 1'b1;
                            bm_we       <= 1'b0;
                            bm_addr_ld  = !bm_rvalid;
                            bm_addr_sel = 3'd1; // mm_src + 0
                            if (bm_rvalid) begin
                                bm_req        <= 1'b0;
                                mm_byte_latch <= sc_bm_rd_byte;
                                mm_src_ld     = 1'b1;
                                mm_src_sum    = 1'b1;
                                sc_st         <= SC_MMOVE_WR;
                            end
                        end
                    end

                    SC_MMOVE_WR: begin
                        if (mm_is_io) begin
                            bm_req <= 1'b0;
                            bm_we  <= 1'b0;
                            if (!host_reg_wr) begin
                                mm_dst_ld       = 1'b1;
                                mm_dst_sum      = 1'b1;
                                sc_dbc_we       = 1'b1;
                                sc_dbc_from_dec = 1'b1;
                                sc_wl_en        = 1'b1;
                                if (r_dbc_dec == 24'd0) do_finish_sc = 1'b1;
                                else                    sc_st <= SC_MMOVE_RD;
                            end
                        end else begin
                            bm_req      <= 1'b1;
                            bm_we       <= 1'b1;
                            bm_addr_ld  = !bm_ack;
                            bm_addr_sel = 3'd1; // mm_dst + 0
                            bm_be_mode  = 2'd1; // byte lane
                            bm_wdata_be <= {4{mm_byte_latch}};
                            if (bm_ack) begin
                                bm_req          <= 1'b0;
                                bm_we           <= 1'b0;
                                mm_dst_ld       = 1'b1;
                                mm_dst_sum      = 1'b1;
                                sc_dbc_we       = 1'b1;
                                sc_dbc_from_dec = 1'b1;
                                if (r_dbc_dec == 24'd0) fire_fin_insn = 1'b1;
                                else                    sc_st <= SC_MMOVE_RD;
                            end
                        end
                    end

                    default: sc_st <= SC_IDLE;
                endcase
            end

            // Shared single-site SCRIPTS pointer & counter register updates
            if (bm_addr_ld) begin
                unique case (bm_be_mode)
                    2'd0: bm_be <= 4'hF;
                    2'd1: bm_be <= (4'b1000 >> ((sc_st == SC_MMOVE_WR) ? mm_dst[1:0] : r_dnad[1:0]));
                    2'd2: bm_be <= wc_next_be;
                    2'd3: bm_be <= bm_wc_be;
                endcase
                unique case (bm_addr_sel)
                    3'd0:    bm_addr <= {sc_dsp_sum[31:2], 2'b00};
                    3'd1:    bm_addr <= {sc_ptr_sum[31:2], 2'b00};
                    3'd2:    bm_addr <= {r_dsp[31:2],      2'b00};
                    3'd3:    bm_addr <= {r_dsps[31:2],     2'b00};
                    3'd4:    bm_addr <= {r_dnad[31:2],     2'b00};
                    default: bm_addr <= {bm_wc_addr,       2'b00};
                endcase
            end
            if (mm_src_ld) mm_src <= mm_src_sum ? sc_ptr_sum : bm_rdata_le;
            if (mm_dst_ld) mm_dst <= mm_dst_sum ? sc_ptr_sum : bm_rdata_le;
            if (sc_dsp_we) begin
                unique case (sc_dsp_sel)
                    2'd0:    r_dsp <= sc_dsp_sum;
                    2'd1:    r_dsp <= r_dsps;
                    default: r_dsp <= r_temp;
                endcase
            end
            if (sc_dnad_we) begin
                unique case (sc_dnad_sel)
                    2'd0: r_dnad <= r_dsps;
                    2'd1: r_dnad <= sc_dsp_sum;
                    2'd2: r_dnad <= sc_ptr_sum;
                    2'd3: r_dnad <= bm_rdata_le;
                endcase
            end
            if (sc_dbc_we)
                r_dbc <= sc_dbc_from_dec ? r_dbc_dec : bm_rdata_le[23:0];
            if (sc_dfifo_we) begin
                unique case (sc_dfifo_sel)
                    2'd0:    r_dfifo <= sc_insn[6:0];
                    2'd1:    r_dfifo <= r_dbc[6:0];
                    default: r_dfifo <= r_dbc_dec[6:0];
                endcase
            end

            // Unified operating-register write port (Host BAR0/BAR1/Cfg80+ or SCRIPTS)
            wl_be = host_reg_wr ? h_be_le : (sc_wl_en ? (4'b0001 << sc_wl_addr[1:0]) : 4'h0);

            if (wl_be[0]) begin
                logic wl_abrt;
                write_lane0(wl_dw_comb, wl_data_cmb[7:0], wl_abrt);
                if (wl_abrt) begin
                    fire_dma_irq   = 1'b1;
                    fire_dma_cause = fire_dma_cause | DSTAT_ABRT;
                end
            end
            if (wl_be[1]) begin
                logic wl_rst_irq;
                write_lane1(wl_dw_comb, wl_data_cmb[15:8], wl_rst_irq);
                if (wl_rst_irq) begin
                    fire_scsi_irq = 1'b1;
                    fire_sist0    = fire_sist0 | SIST0_RST;
                end
            end
            if (wl_be[2]) write_lane2(wl_dw_comb, wl_data_cmb[23:16]);
            if (wl_be[3]) write_lane3(wl_dw_comb, wl_data_cmb[31:24]);
            if (set_intfly) r_istat_intf <= 1'b1;
            if (clr_sigp)   r_istat_sigp <= 1'b0;

            // Defer abort/disconnect/reset IRQs until any dirty coalesced write is bm_ack'd
            if ((bm_wc_dirty || bm_wr_inflight || bm_wc_started_now) && !bm_wc_cleared_now) begin
                if (fire_dma_irq) begin
                    if (fire_dma_cause[4]) wc_pend_abrt <= 1'b1;
                    fire_dma_irq = 1'b0;
                end
                if (fire_scsi_irq) begin
                    if (fire_sist0[2]) wc_pend_udc <= 1'b1;
                    if (fire_sist0[1]) wc_pend_rst <= 1'b1;
                    fire_scsi_irq = 1'b0;
                end
            end

            // Single shared SCRIPTS completion, SCSI IRQ, and DMA IRQ execution blocks
            if (fire_fin_insn || do_finish_sc) begin
                if ((do_finish_sc && wl_be[3] && wl_dw_comb == 5'd14) ? wl_data_cmb[28] : r_dcntl_bits[2]) begin
                    fire_dma_irq   = 1'b1;
                    fire_dma_cause = fire_dma_cause | DSTAT_SSI;
                end else begin
                    sc_st <= SC_IDLE;
                end
            end
            if (fire_scsi_irq) begin
                if (((fire_sist0 & (r_sien0 | 8'h8F)) != 8'h00) ||
                    ((fire_sist1 & ({5'd0, r_sien1} | 8'h04)) != 8'h00)) begin
                    scripts_running <= 1'b0;
                    sc_st           <= SC_IDLE;
                end
                if (r_dstat_bits != 4'd0 || scsi_pend) begin
                    stacked_sist0_bits <= stacked_sist0_bits | {fire_sist0[7:6], fire_sist0[2:1]};
                    stacked_sist1_sto  <= stacked_sist1_sto  | fire_sist1[2];
                end else begin
                    r_sist0_bits <= r_sist0_bits | {fire_sist0[7:6], fire_sist0[2:1]};
                    r_sist1_sto  <= r_sist1_sto  | fire_sist1[2];
                    if ((fire_sist0 & r_sien0) != 8'h00) scsi_irq_latch[0] <= 1'b1;
                    if (fire_sist1[2] && r_sien1[2]) scsi_irq_latch[1] <= 1'b1;
                end
            end
            if (fire_dma_irq) begin
                scripts_running <= 1'b0;
                bm_rd_valid     <= 1'b0;
                sc_st           <= SC_IDLE;
                if (r_dstat_bits != 4'd0 || scsi_pend) begin
                    stacked_dstat_bits <= stacked_dstat_bits | {fire_dma_cause[4:2], fire_dma_cause[0]};
                end else begin
                    r_dstat_bits <= {fire_dma_cause[4:2], fire_dma_cause[0]};
                    if ((fire_dma_cause & r_dien) != 8'h00) dma_irq <= 1'b1;
                end
            end
        end
    end
endmodule
