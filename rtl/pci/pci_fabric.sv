// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  pci_fabric.sv -- BeBox PCI Bus 0 Config/IO/MMIO Router, PCI DMA Arbiter,
//                   and 32-bit PCI -> 8/16-bit ISA Bus Byte Sequencer
//
//  References:
//    - PCI Local Bus Specification, Revision 2.1
//    - MPC105 PCI Bridge/Memory Controller User's Manual (Motorola MPC105UM/AD)
//    - BeBox Hardware Reference (Be, Inc., 1996 -- PCI IDSEL & Slot Routing)
//============================================================================

module pci_fabric (
    input  logic        clk,
    input  logic        rst,

    // Upstream from MPC105 ("Eagle")
    input  logic        pci_cfg_req,
    input  logic        pci_cfg_we,
    input  logic  [4:0] pci_cfg_dev,
    input  logic  [2:0] pci_cfg_func,
    input  logic  [7:0] pci_cfg_reg,
    input  logic  [3:0] pci_cfg_be,
    input  logic [31:0] pci_cfg_wdata,
    output logic [31:0] pci_cfg_rdata,
    output logic        pci_cfg_ack,

    input  logic        pci_io_req,
    input  logic        pci_io_we,
    input  logic [31:0] pci_io_addr,  // 4-byte aligned PCI I/O address
    input  logic  [3:0] pci_io_be,    // Big-endian [3]=+0 .. [0]=+3
    input  logic [31:0] pci_io_wdata,
    output logic [31:0] pci_io_rdata,
    output logic        pci_io_ack,

    input  logic        pci_mem_req,
    input  logic        pci_mem_we,
    input  logic [31:0] pci_mem_addr,
    input  logic  [7:0] pci_mem_be,
    input  logic [63:0] pci_mem_wdata,
    output logic [63:0] pci_mem_rdata,
    output logic        pci_mem_ack,
    output logic        pci_mem_rvalid,

    // Upstream DMA to MPC105 (82378ZB ISA DMA, NCR 53C810 SCSI, DEC 21040 Ethernet)
    output logic        dma_req,
    output logic        dma_we,
    output logic [31:0] dma_pci_addr,
    output logic  [3:0] dma_be,
    output logic [31:0] dma_wdata_be,
    input  logic        dma_ack,
    input  logic        dma_rvalid,
    input  logic [31:0] dma_rdata_be,

    // Device 11 (00:0b.0): Intel 82378ZB SIO
    output logic        sio_cfg_req,
    input  logic [31:0] sio_cfg_rdata,
    input  logic        sio_cfg_ack,
    input  logic        sio_bm_req,
    input  logic        sio_bm_we,
    input  logic [31:0] sio_bm_addr,
    input  logic  [3:0] sio_bm_be,
    input  logic [31:0] sio_bm_wdata_be,
    output logic        sio_bm_ack,
    output logic        sio_bm_rvalid,
    output logic [31:0] sio_bm_rdata_be,

    // Device 12 (00:0c.0): NCR 53C810 Fast-SCSI-2
    output logic        scsi_cfg_req,
    input  logic [31:0] scsi_cfg_rdata,
    input  logic        scsi_cfg_ack,
    input  logic        scsi_io_en,
    input  logic        scsi_mem_en,
    input  logic [31:8] scsi_io_base,
    input  logic [31:8] scsi_mem_base,
    output logic        scsi_reg_cs,
    output logic        scsi_reg_we,
    output logic  [6:0] scsi_reg_addr,
    output logic  [3:0] scsi_reg_be,
    output logic [31:0] scsi_reg_wdata,
    input  logic [31:0] scsi_reg_rdata,
    input  logic        scsi_bm_req,
    input  logic        scsi_bm_we,
    input  logic [31:0] scsi_bm_addr,
    input  logic  [3:0] scsi_bm_be,
    input  logic [31:0] scsi_bm_wdata_be,
    output logic        scsi_bm_ack,
    output logic        scsi_bm_rvalid,
    output logic [31:0] scsi_bm_rdata_be,

    // Device 13 (00:0d.0): Cirrus Logic CL-GD5434 SVGA
    output logic        vga_cfg_req,
    input  logic [31:0] vga_cfg_rdata,
    input  logic        vga_cfg_ack,
    input  logic        vga_io_en,
    input  logic        vga_mem_en,
    input  logic [31:22] vga_lfb_base_hi,
    output logic        vga_mem_req,
    output logic        vga_mem_legacy,
    output logic        vga_mem_we,
    output logic [21:0] vga_mem_offset,
    output logic  [7:0] vga_mem_be,
    output logic [63:0] vga_mem_wdata,
    input  logic        vga_mem_ack,
    input  logic        vga_mem_rvalid,
    input  logic [63:0] vga_mem_rdata,

    // Device 14 (00:0e.0): DECchip 21040 ("Tulip") PCI Bus-Master Ethernet
    input  logic        enet_en,
    output logic        enet_cfg_req,
    input  logic [31:0] enet_cfg_rdata,
    input  logic        enet_cfg_ack,
    input  logic        enet_io_en,
    input  logic        enet_mem_en,
    input  logic [31:7] enet_io_base,
    input  logic [31:7] enet_mem_base,
    output logic        enet_reg_cs,
    output logic        enet_reg_we,
    output logic  [6:0] enet_reg_addr,
    output logic  [3:0] enet_reg_be,
    output logic [31:0] enet_reg_wdata,
    input  logic [31:0] enet_reg_rdata,
    input  logic        enet_bm_req,
    input  logic        enet_bm_we,
    input  logic [31:0] enet_bm_addr,
    input  logic  [3:0] enet_bm_be,
    input  logic [31:0] enet_bm_wdata_be,
    output logic        enet_bm_ack,
    output logic        enet_bm_rvalid,
    output logic [31:0] enet_bm_rdata_be,

    // Downstream 8/16-bit ISA Bus Master (steps through enabled byte lanes of pci_io_*)
    output logic        isa_cs,
    output logic        isa_we,
    output logic [15:0] isa_port,
    output logic        isa_is_16b,
    output logic [15:0] isa_wdata,
    input  logic [15:0] isa_rdata
);

    wire _unused_vga_io_en = vga_io_en;

    // -----------------------------------------------------------------------
    // 1. PCI Type 0 Configuration Dispatch
    // -----------------------------------------------------------------------
    wire func0 = (pci_cfg_func == 3'd0);
    assign sio_cfg_req  = pci_cfg_req && func0 && (pci_cfg_dev == 5'd11);
    assign scsi_cfg_req = pci_cfg_req && func0 && (pci_cfg_dev == 5'd12);
    assign vga_cfg_req  = pci_cfg_req && func0 && (pci_cfg_dev == 5'd13);
    assign enet_cfg_req = pci_cfg_req && func0 && (pci_cfg_dev == 5'd14) && enet_en;

    always_comb begin
        if (sio_cfg_req)       begin pci_cfg_rdata = sio_cfg_rdata;  pci_cfg_ack = sio_cfg_ack;  end
        else if (scsi_cfg_req) begin pci_cfg_rdata = scsi_cfg_rdata; pci_cfg_ack = scsi_cfg_ack; end
        else if (vga_cfg_req)  begin pci_cfg_rdata = vga_cfg_rdata;  pci_cfg_ack = vga_cfg_ack;  end
        else if (enet_cfg_req) begin pci_cfg_rdata = enet_cfg_rdata; pci_cfg_ack = enet_cfg_ack; end
        else                   begin pci_cfg_rdata = 32'hFFFF_FFFF;  pci_cfg_ack = pci_cfg_req;  end
    end

    // -----------------------------------------------------------------------
    // 2. PCI Memory Space Dispatch (CL-GD5434 BAR0 + Legacy 0xA0000,
    //    NCR 53C810 BAR1, and DEC 21040 BAR1)
    // -----------------------------------------------------------------------
    wire hit_vga_lfb    = vga_mem_en && (pci_mem_addr[31:22] == vga_lfb_base_hi);
    wire hit_vga_legacy = vga_mem_en && !hit_vga_lfb && (pci_mem_addr >= 32'h000A_0000 && pci_mem_addr <= 32'h000B_FFFF);
    wire hit_scsi_mmio  = scsi_mem_en && !hit_vga_lfb && (pci_mem_addr[31:8] == scsi_mem_base);
    wire hit_enet_mmio  = enet_en && enet_mem_en && !hit_vga_lfb && !hit_scsi_mmio &&
                          (pci_mem_addr[31:7] == enet_mem_base);

    assign vga_mem_req    = pci_mem_req && (hit_vga_lfb || hit_vga_legacy);
    assign vga_mem_legacy = hit_vga_legacy;
    assign vga_mem_we     = pci_mem_we;
    assign vga_mem_offset = hit_vga_legacy ? {5'd0, pci_mem_addr[16:0]} : pci_mem_addr[21:0];
    assign vga_mem_be     = pci_mem_be;
    assign vga_mem_wdata  = pci_mem_wdata;

    // NCR 53C810 & DEC 21040 register hits (PCI I/O BAR0 or PCI Memory BAR1)
    wire hit_scsi_io = pci_io_req && scsi_io_en && (pci_io_addr[31:8] == scsi_io_base) && (scsi_io_base != 24'd0);
    wire hit_enet_io = pci_io_req && enet_en && enet_io_en &&
                       (pci_io_addr[31:7] == enet_io_base) && (enet_io_base != 25'd0);
    wire mem_upper   = (|pci_mem_be[7:4]) || (pci_mem_be == 8'h00);

    // Shared PCI I/O vs MMIO register payload bus for NCR 53C810 & DEC 21040
    wire        reg_is_io     = hit_scsi_io || hit_enet_io;
    wire        sh_reg_we     = reg_is_io ? pci_io_we : pci_mem_we;
    wire  [6:0] sh_reg_addr   = reg_is_io ? {pci_io_addr[6:2], 2'b00}
                                          : {pci_mem_addr[6:3], (mem_upper ? 1'b0 : 1'b1), 2'b00};
    wire  [3:0] sh_reg_be     = reg_is_io ? pci_io_be : (mem_upper ? pci_mem_be[7:4] : pci_mem_be[3:0]);
    wire [31:0] sh_reg_wdata  = reg_is_io ? pci_io_wdata : (mem_upper ? pci_mem_wdata[63:32] : pci_mem_wdata[31:0]);

    assign scsi_reg_cs    = hit_scsi_io || (pci_mem_req && hit_scsi_mmio);
    assign scsi_reg_we    = sh_reg_we;
    assign scsi_reg_addr  = sh_reg_addr;
    assign scsi_reg_be    = sh_reg_be;
    assign scsi_reg_wdata = sh_reg_wdata;

    assign enet_reg_cs    = hit_enet_io || (pci_mem_req && hit_enet_mmio);
    assign enet_reg_we    = sh_reg_we;
    assign enet_reg_addr  = sh_reg_addr;
    assign enet_reg_be    = sh_reg_be;
    assign enet_reg_wdata = sh_reg_wdata;

    logic scsi_rd_rdy;
    wire  scsi_rd_req = (hit_scsi_io && !pci_io_we) || (pci_mem_req && hit_scsi_mmio && !pci_mem_we);

    always_comb begin
        if (hit_vga_lfb || hit_vga_legacy) begin
            pci_mem_ack    = vga_mem_ack;
            pci_mem_rvalid = vga_mem_rvalid;
            pci_mem_rdata  = vga_mem_rdata;
        end else if (hit_scsi_mmio) begin
            pci_mem_ack    = pci_mem_req && pci_mem_we;
            pci_mem_rvalid = pci_mem_req && !pci_mem_we && scsi_rd_rdy;
            pci_mem_rdata  = {scsi_reg_rdata, scsi_reg_rdata};
        end else if (hit_enet_mmio) begin
            pci_mem_ack    = pci_mem_req && pci_mem_we;
            pci_mem_rvalid = pci_mem_req && !pci_mem_we;
            pci_mem_rdata  = {enet_reg_rdata, enet_reg_rdata};
        end else begin
            pci_mem_ack    = pci_mem_req && pci_mem_we;
            pci_mem_rvalid = pci_mem_req && !pci_mem_we;
            pci_mem_rdata  = 64'hFFFF_FFFF_FFFF_FFFF;
        end
    end

    // -----------------------------------------------------------------------
    // 3. PCI I/O -> 8/16-bit ISA Bus Byte/Word Sequencer
    // -----------------------------------------------------------------------
    typedef enum logic [1:0] {
        IO_IDLE = 2'd0,
        IO_STEP = 2'd1,
        IO_DONE = 2'd2
    } io_seq_t;

    io_seq_t     io_st;
    logic        io_step_rdy;
    logic  [1:0] io_idx;
    logic [31:0] io_rd_accum;

    wire [15:0] base_isa_port = pci_io_addr[15:0];

    // Fast-path 16-bit IDE Data Port (0x01F0 with 16-bit lane mask 4'b1100 or 4'b1111)
    wire is_ide_data_16b = (base_isa_port == 16'h01F0) &&
                           ((io_idx == 2'd0 && pci_io_be[3:2] == 2'b11) ||
                            (io_idx == 2'd2 && pci_io_be[1:0] == 2'b11));

    function automatic logic [1:0] first_io_idx(input logic [3:0] be);
        if      (be[3]) return 2'd0;
        else if (be[2]) return 2'd1;
        else if (be[1]) return 2'd2;
        else            return 2'd3;
    endfunction

    function automatic logic has_more_io_lanes(input logic [3:0] be, input logic [1:0] idx);
        unique case (idx)
            2'd0: return |be[2:0];
            2'd1: return |be[1:0];
            2'd2: return be[0];
            2'd3: return 1'b0;
        endcase
    endfunction

    function automatic logic [1:0] next_io_idx(input logic [3:0] be, input logic [1:0] idx);
        unique case (idx)
            2'd0: return be[2] ? 2'd1 : (be[1] ? 2'd2 : 2'd3);
            2'd1: return be[1] ? 2'd2 : 2'd3;
            default: return 2'd3;
        endcase
    endfunction

    always_comb begin
        isa_cs     = 1'b0;
        isa_we     = pci_io_we;
        isa_port   = 16'hFFFF;
        isa_is_16b = 1'b0;
        isa_wdata  = {8'h00, pci_io_wdata[{3'd0, (2'd3 - io_idx)}*8 +: 8]};

        if (io_st == IO_STEP && pci_io_be[2'd3 - io_idx]) begin
            isa_cs   = io_step_rdy;
            isa_port = base_isa_port + {14'd0, io_idx};
            if (is_ide_data_16b) begin
                isa_port   = 16'h01F0;
                isa_is_16b = 1'b1;
                isa_wdata  = (io_idx == 2'd0) ? pci_io_wdata[31:16] : pci_io_wdata[15:0];
            end
        end
    end

    always_comb begin
        if (hit_scsi_io) begin
            pci_io_ack   = pci_io_we || scsi_rd_rdy;
            pci_io_rdata = scsi_reg_rdata;
        end else if (hit_enet_io) begin
            pci_io_ack   = 1'b1;
            pci_io_rdata = enet_reg_rdata;
        end else begin
            pci_io_ack   = (io_st == IO_DONE);
            pci_io_rdata = io_rd_accum;
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            io_st       <= IO_IDLE;
            io_step_rdy <= 1'b0;
            scsi_rd_rdy <= 1'b0;
            io_idx      <= 2'd0;
            io_rd_accum <= 32'hFFFF_FFFF;
        end else begin
            scsi_rd_rdy <= scsi_rd_req && !scsi_rd_rdy;
            unique case (io_st)
                IO_IDLE: begin
                    io_step_rdy <= 1'b0;
                    if (pci_io_req && !hit_scsi_io && !hit_enet_io) begin
                        io_rd_accum <= 32'hFFFF_FFFF;
                        if ((pci_io_addr >= 32'h0001_0000) || (pci_io_be == 4'b0000)) begin
                            io_st <= IO_DONE;
                        end else begin
                            io_idx <= first_io_idx(pci_io_be);
                            io_st  <= IO_STEP;
                        end
                    end
                end

                IO_STEP: begin
                    if (pci_io_be[2'd3 - io_idx]) begin
                        if (!io_step_rdy) begin
                            io_step_rdy <= 1'b1;
                        end else begin
                            io_step_rdy <= 1'b0;
                            if (is_ide_data_16b) begin
                                if (io_idx == 2'd0) io_rd_accum[31:16] <= isa_rdata;
                                else                io_rd_accum[15:0]  <= isa_rdata;
                                if (io_idx == 2'd0 && pci_io_be[1:0] != 2'b00) begin
                                    io_idx <= 2'd2;
                                end else begin
                                    io_st <= IO_DONE;
                                end
                            end else begin
                                io_rd_accum[{3'd0, (2'd3 - io_idx)}*8 +: 8] <= isa_rdata[7:0];
                                if (!has_more_io_lanes(pci_io_be, io_idx))
                                    io_st  <= IO_DONE;
                                else
                                    io_idx <= next_io_idx(pci_io_be, io_idx);
                            end
                        end
                    end else begin
                        io_step_rdy <= 1'b0;
                        if (!has_more_io_lanes(pci_io_be, io_idx))
                            io_st  <= IO_DONE;
                        else
                            io_idx <= next_io_idx(pci_io_be, io_idx);
                    end
                end

                IO_DONE: begin
                    io_st <= IO_IDLE;
                end

                default: io_st <= IO_IDLE;
            endcase
        end
    end

    // -----------------------------------------------------------------------
    // 4. PCI Bus-Master DMA Arbiter (SIO real-time ISA DMA + RR SCSI/ENET)
    // -----------------------------------------------------------------------
    typedef enum logic [1:0] {
        BM_NONE = 2'd0,
        BM_SCSI = 2'd1,
        BM_SIO  = 2'd2,
        BM_ENET = 2'd3
    } bm_owner_t;

    bm_owner_t   bm_owner;
    logic        bm_rr_enet;
    logic        bm_we_r;
    logic [31:0] bm_addr_r;
    logic  [3:0] bm_be_r;
    logic [31:0] bm_wdata_r;

    // Reset-free DMA arbiter payload latches (only valid when bm_owner != BM_NONE)
    wire bm_grant_sio  = (bm_owner == BM_NONE) && sio_bm_req;
    wire bm_grant_scsi = (bm_owner == BM_NONE) && !sio_bm_req && scsi_bm_req && (!enet_bm_req || !bm_rr_enet);
    wire bm_grant_enet = (bm_owner == BM_NONE) && !sio_bm_req && !bm_grant_scsi && enet_bm_req;

    always_ff @(posedge clk) begin
        if (bm_grant_sio || bm_grant_scsi || bm_grant_enet) begin
            bm_we_r    <= bm_grant_sio ? sio_bm_we       : (bm_grant_scsi ? scsi_bm_we       : enet_bm_we);
            bm_addr_r  <= bm_grant_sio ? sio_bm_addr     : (bm_grant_scsi ? scsi_bm_addr     : enet_bm_addr);
            bm_be_r    <= bm_grant_sio ? sio_bm_be       : (bm_grant_scsi ? scsi_bm_be       : enet_bm_be);
            bm_wdata_r <= bm_grant_sio ? sio_bm_wdata_be : (bm_grant_scsi ? scsi_bm_wdata_be : enet_bm_wdata_be);
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            bm_owner   <= BM_NONE;
            bm_rr_enet <= 1'b0;
        end else begin
            unique case (bm_owner)
                BM_NONE: begin
                    if (bm_grant_sio) begin
                        bm_owner <= BM_SIO;
                    end else if (bm_grant_scsi) begin
                        bm_owner   <= BM_SCSI;
                        bm_rr_enet <= 1'b1;
                    end else if (bm_grant_enet) begin
                        bm_owner   <= BM_ENET;
                        bm_rr_enet <= 1'b0;
                    end
                end
                BM_SCSI, BM_SIO, BM_ENET: if (dma_ack || dma_rvalid) bm_owner <= BM_NONE;
                default: bm_owner <= BM_NONE;
            endcase
        end
    end

    always_comb begin
        dma_req          = (bm_owner != BM_NONE);
        dma_we           = bm_we_r;
        dma_pci_addr     = bm_addr_r;
        dma_be           = bm_be_r;
        dma_wdata_be     = bm_wdata_r;
        scsi_bm_ack      = (bm_owner == BM_SCSI) && scsi_bm_req && dma_ack;
        scsi_bm_rvalid   = (bm_owner == BM_SCSI) && scsi_bm_req && dma_rvalid;
        scsi_bm_rdata_be = dma_rdata_be;
        sio_bm_ack       = (bm_owner == BM_SIO)  && sio_bm_req  && dma_ack;
        sio_bm_rvalid    = (bm_owner == BM_SIO)  && sio_bm_req  && dma_rvalid;
        sio_bm_rdata_be  = dma_rdata_be;
        enet_bm_ack      = (bm_owner == BM_ENET) && enet_bm_req && dma_ack;
        enet_bm_rvalid   = (bm_owner == BM_ENET) && enet_bm_req && dma_rvalid;
        enet_bm_rdata_be = dma_rdata_be;
    end

endmodule
