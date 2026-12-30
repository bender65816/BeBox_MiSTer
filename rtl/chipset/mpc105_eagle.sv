// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  mpc105_eagle.sv -- Motorola MPC105 ("Eagle") Host Bridge, 60x Dual-CPU
//                     Snoop Arbiter, Address Map A Decoder & DRAM Bank Sizer
//
//  References:
//    - MPC105 PCI Bridge/Memory Controller User's Manual (Motorola MPC105UM/AD,
//      Ch. 3 Address Maps [Map A], Ch. 4 Configuration Registers, Ch. 6 60x Bus)
//    - PCI Local Bus Specification, Revision 2.1
//    - BeBox Hardware Reference (Be, Inc., 1996)
//============================================================================

module mpc105_eagle (
    input  logic        clk,
    input  logic        rst,

    // Configured total RAM size: 0=64MB, 1=32MB, 2=128MB, 3=256MB, 4=16MB
    input  logic  [2:0] cfg_mem_sel,

    // CPU 0 64-bit 60x Bus Master
    input  logic        c0_req,
    input  logic        c0_we,
    input  logic        c0_dcbz,
    input  logic [31:0] c0_paddr,
    input  logic        c0_burst4,
    input  logic  [7:0] c0_be,
    input  logic [63:0] c0_wdata,
    output logic        c0_ack,
    output logic        c0_rvalid,
    output logic [63:0] c0_rdata,
    output logic        c0_snoop_inv,
    output logic [31:0] c0_snoop_paddr,
    output logic        c0_snoop_icbi,

    // CPU 1 64-bit 60x Bus Master
    input  logic        c1_req,
    input  logic        c1_we,
    input  logic        c1_dcbz,
    input  logic [31:0] c1_paddr,
    input  logic        c1_burst4,
    input  logic  [7:0] c1_be,
    input  logic [63:0] c1_wdata,
    output logic        c1_ack,
    output logic        c1_rvalid,
    output logic [63:0] c1_rdata,
    output logic        c1_snoop_inv,
    output logic [31:0] c1_snoop_paddr,
    output logic        c1_snoop_icbi,

    // PCI / ISA Bus-Master DMA Slave Port (PCI addr 0x8000_0000..0xBFFF_FFFF -> RAM 0..0x3FFF_FFFF)
    input  logic        dma_req,
    input  logic        dma_we,
    input  logic [31:0] dma_pci_addr,
    input  logic  [3:0] dma_be,        // 32-bit PCI lane enables (byte-address invariant!)
    input  logic [31:0] dma_wdata_be,  // 32-bit big-endian byte-ordered data ({byte[A],byte[A+1],byte[A+2],byte[A+3]})
    output logic        dma_ack,
    output logic        dma_rvalid,
    output logic [31:0] dma_rdata_be,

    // Coherent L2 / Main DRAM Master Port
    output logic        ram_req,
    output logic        ram_early_req,
    output logic        ram_early_same_mb,
    output logic        ram_we,
    output logic        ram_dcbz,
    output logic [27:0] ram_addr,
    output logic        ram_burst4,
    output logic  [7:0] ram_be,
    output logic [63:0] ram_wdata,
    input  logic        ram_ack,
    input  logic        ram_rvalid,
    input  logic [63:0] ram_rdata,

    // BeBox Motherboard Glue Master Port (0x7FFFF000..0x7FFFFFFF)
    output logic        glue_req,
    output logic        glue_we,
    output logic        glue_cpu_id,
    output logic [11:0] glue_offset,
    output logic [31:0] glue_wdata,
    input  logic [31:0] glue_rdata,
    input  logic        glue_ack,

    // Boot Nub + Flash ROM Master Port (0xFF00_0000..0xFFFF_FFFF)
    output logic        rom_req,
    output logic        rom_we,
    output logic [31:0] rom_paddr,
    output logic        rom_burst4,
    output logic  [7:0] rom_be,
    output logic [63:0] rom_wdata,
    input  logic        rom_ack,
    input  logic        rom_rvalid,
    input  logic [63:0] rom_rdata,

    // Downstream PCI Bus 0 Master Port (Config, I/O, Memory, 8259 IACK)
    output logic        pci_cfg_req,
    output logic        pci_cfg_we,
    output logic  [4:0] pci_cfg_dev,
    output logic  [2:0] pci_cfg_func,
    output logic  [7:0] pci_cfg_reg,
    output logic  [3:0] pci_cfg_be,    // Little-endian PCI dword byte enables
    output logic [31:0] pci_cfg_wdata, // Little-endian PCI dword
    input  logic [31:0] pci_cfg_rdata,
    input  logic        pci_cfg_ack,

    output logic        pci_io_req,
    output logic        pci_io_we,
    output logic [31:0] pci_io_addr,   // Byte-exact PCI/ISA I/O address
    output logic  [3:0] pci_io_be,     // Big-endian 32-bit word byte enables ([3]=addr+0 .. [0]=addr+3)
    output logic [31:0] pci_io_wdata,  // Big-endian 32-bit word ({byte0,byte1,byte2,byte3})
    input  logic [31:0] pci_io_rdata,
    input  logic        pci_io_ack,

    output logic        pci_mem_req,
    output logic        pci_mem_we,
    output logic [31:0] pci_mem_addr,  // PCI Memory address (cpu_addr - 0xC000_0000)
    output logic  [7:0] pci_mem_be,    // Big-endian 64-bit doubleword byte enables
    output logic [63:0] pci_mem_wdata, // Big-endian 64-bit doubleword
    input  logic [63:0] pci_mem_rdata,
    input  logic        pci_mem_ack,
    input  logic        pci_mem_rvalid,

    output logic        pci_iack_req,
    input  logic  [7:0] pci_iack_vec,
    input  logic        pci_iack_ack
);

    // -----------------------------------------------------------------------
    // MPC105 PCI Configuration Registers (Bus 0, Dev 0, Func 0)
    // 64-dword readback image packed in 1 x 64x32 byte-enabled M10K; only live
    // decode fields (SIMM banks 0..3 bounds, MEMGO, XIO_MODE) use FFs.
    // -----------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [3:0][7:0] cfg_ram [0:63];
    logic [31:0] cfg_rd;
    logic        cfg_clr_busy;
    logic        cfg_rd_rdy;
    logic  [5:0] cfg_clr_idx;
    logic  [3:0] cfg_ram_we;
    logic  [5:0] cfg_ram_wa;
    logic [31:0] cfg_ram_wd;

    logic  [7:0] mem_start_0,     mem_start_1,     mem_start_2,     mem_start_3;     // 0x80..0x83: bits [27:20]
    logic  [1:0] mem_ext_start_0, mem_ext_start_1, mem_ext_start_2, mem_ext_start_3; // 0x88..0x8B: bits [29:28]
    logic  [7:0] mem_end_0,       mem_end_1,       mem_end_2,       mem_end_3;       // 0x90..0x93: bits [27:20]
    logic  [1:0] mem_ext_end_0,   mem_ext_end_1,   mem_ext_end_2,   mem_ext_end_3;   // 0x98..0x9B: bits [29:28]
    logic  [3:0] mem_bank_en_03;                                                     // 0xA0[3:0]
    logic        xio_mode_r;                       // 0xA8[19]
    logic        memgo_r;                          // 0xF0[19]
    logic [31:0] config_address;                   // Latched at 0x8000_0CF8 (little-endian PCI bit order)

    wire memgo    = memgo_r;
    wire xio_mode = xio_mode_r;

    function automatic logic [31:0] mpc105_reset_dword(input logic [5:0] dw_idx);
        unique case (dw_idx)
            6'h00:   return 32'h0001_1057; // Vendor 0x1057 (Motorola), Device 0x0001 (MPC105)
            6'h01:   return 32'h0080_0006; // Status 0x0080, Command 0x0006
            6'h02:   return 32'h0600_0001; // Host bridge, rev 1
            6'h2A:   return 32'hFF11_0010; // PICR1: RCS0=1, XATS=1 (Address Map A)
            6'h2B:   return 32'h000C_060C; // PICR2
            6'h3C:   return 32'hFF02_0000; // MCCR1: MEMGO=0 until bootnub enables it
            6'h3D:   return 32'h0000_0003; // MCCR2
            6'h3F:   return 32'h0010_0000; // MCCR4
            default: return 32'h0000_0000;
        endcase
    endfunction

    always_ff @(posedge clk) begin
        if (|cfg_ram_we) begin
            if (cfg_ram_we[0]) cfg_ram[cfg_ram_wa][0] <= cfg_ram_wd[7:0];
            if (cfg_ram_we[1]) cfg_ram[cfg_ram_wa][1] <= cfg_ram_wd[15:8];
            if (cfg_ram_we[2]) cfg_ram[cfg_ram_wa][2] <= cfg_ram_wd[23:16];
            if (cfg_ram_we[3]) cfg_ram[cfg_ram_wa][3] <= cfg_ram_wd[31:24];
        end
        cfg_rd <= cfg_ram[config_address[7:2]];
    end

    // Physical SIMM Socket Pair Capacities (BeBox 4 x 64-bit banks, MPC105UM/AD Table 3-3):
    //   0 = 64MB  -> Bank 0 = 64MB,  Banks 1..7 = empty
    //   1 = 32MB  -> Bank 0 = 32MB,  Banks 1..7 = empty
    //   2 = 128MB -> Bank 0 = 128MB, Banks 1..7 = empty
    //   3 = 256MB -> Banks 0..3 = 4 x 64MB, Banks 4..7 = empty
    //   4 = 16MB  -> Bank 0 = 16MB,  Banks 1..7 = empty
    logic [7:0] bank0_mask_mb;
    logic       banks123_present;
    always_comb begin
        banks123_present = 1'b0;
        unique case (cfg_mem_sel)
            3'd1:    bank0_mask_mb = 8'h1F; // 32 MB
            3'd2:    bank0_mask_mb = 8'h7F; // 128 MB
            3'd3: begin
                     bank0_mask_mb    = 8'h3F; // 64 MB in Bank 0
                     banks123_present = 1'b1;  // + 3 x 64 MB in Banks 1..3 = 256 MB
            end
            3'd4:    bank0_mask_mb = 8'h0F; // 16 MB
            default: bank0_mask_mb = 8'h3F; // 64 MB
        endcase
    end

    // 10-bit 1 MB bank bounds for populated SIMM sockets 0..3 (Motorola MPC105UM/AD Sec. 3.2, 4.4.2).
    // Unpopulated banks 4..7 follow 0..3 in priority order; paddr[19:0] never borrows into [27:20].
    wire [9:0] b0_start_mb = {mem_ext_start_0, mem_start_0};
    wire [9:0] b0_end_mb   = {mem_ext_end_0,   mem_end_0};
    wire [9:0] b1_start_mb = {mem_ext_start_1, mem_start_1};
    wire [9:0] b1_end_mb   = {mem_ext_end_1,   mem_end_1};
    wire [9:0] b2_start_mb = {mem_ext_start_2, mem_start_2};
    wire [9:0] b2_end_mb   = {mem_ext_end_2,   mem_end_2};
    wire [9:0] b3_start_mb = {mem_ext_start_3, mem_start_3};
    wire [9:0] b3_end_mb   = {mem_ext_end_3,   mem_end_3};
    wire       b0_en       = memgo & mem_bank_en_03[0];
    wire       b1_en       = memgo & mem_bank_en_03[1] & banks123_present;
    wire       b2_en       = memgo & mem_bank_en_03[2] & banks123_present;
    wire       b3_en       = memgo & mem_bank_en_03[3] & banks123_present;

    // Returns {hit_populated_simm, translated_dram_addr[27:20]} from paddr[29:20]
    function automatic logic [8:0] decode_dram_mb(input logic [9:0] addr_mb);
        logic       b0_hit, b1_hit, b2_hit, b3_hit;
        logic [7:0] rel0_mb;
        logic [5:0] rel1_mb, rel2_mb, rel3_mb;
        b0_hit  = b0_en && (addr_mb >= b0_start_mb) && (addr_mb <= b0_end_mb);
        b1_hit  = b1_en && (addr_mb >= b1_start_mb) && (addr_mb <= b1_end_mb);
        b2_hit  = b2_en && (addr_mb >= b2_start_mb) && (addr_mb <= b2_end_mb);
        b3_hit  = b3_en && (addr_mb >= b3_start_mb) && (addr_mb <= b3_end_mb);
        rel0_mb = addr_mb[7:0] - mem_start_0;
        rel1_mb = addr_mb[5:0] - mem_start_1[5:0];
        rel2_mb = addr_mb[5:0] - mem_start_2[5:0];
        rel3_mb = addr_mb[5:0] - mem_start_3[5:0];
        if (b0_hit)
            return {1'b1, (rel0_mb & bank0_mask_mb)};
        else if (b1_hit)
            return {1'b1, 2'd1, rel1_mb};
        else if (b2_hit)
            return {1'b1, 2'd2, rel2_mb};
        else if (b3_hit)
            return {1'b1, 2'd3, rel3_mb};
        else
            return 9'd0;
    endfunction

    function automatic logic [31:0] bswap32(input logic [31:0] v);
        return {v[7:0], v[15:8], v[23:16], v[31:24]};
    endfunction

    // -----------------------------------------------------------------------
    // 60x Bus + DMA Round-Robin Transaction FSM
    // -----------------------------------------------------------------------
    typedef enum logic [1:0] {
        M_CPU0 = 2'd0,
        M_CPU1 = 2'd1,
        M_DMA  = 2'd2
    } master_t;

    typedef enum logic [3:0] {
        B_IDLE      = 4'd0,
        B_RAM       = 4'd1,
        B_UNMAP_RD  = 4'd2,
        B_ROM       = 4'd3,
        B_GLUE      = 4'd4,
        B_PCI_CFG   = 4'd5,
        B_PCI_IO    = 4'd6,
        B_PCI_MEM   = 4'd7,
        B_PCI_IACK  = 4'd8,
        B_DONE_1CYC = 4'd9,
        B_DEC       = 4'd10,
        B_IO_LAUNCH = 4'd11
    } bridge_st_t;

    typedef enum logic [3:0] {
        IOK_UNMAP    = 4'd0,
        IOK_GLUE     = 4'd1,
        IOK_ROM      = 4'd2,
        IOK_PCI_IACK = 4'd3,
        IOK_PCI_MEM  = 4'd4,
        IOK_CFG_DIR  = 4'd5,
        IOK_CFG_ADDR = 4'd6,
        IOK_CFG_DATA = 4'd7,
        IOK_PCI_IO   = 4'd8
    } io_kind_t;

    bridge_st_t  st;
    master_t     owner;
    logic        rr_cpu;
    logic  [1:0] beats_rem;
    logic        resp_is_write;
    logic [31:0] io_paddr_r;
    logic  [7:0] io_be_r;
    logic [63:0] io_wdata_r;
    logic        io_burst4_r;
    logic        io_dcbz_r;
    logic        io_dma_oob_r;
    io_kind_t    io_reg_kind_r;
    logic        io_d_found_r;
    logic  [4:0] io_d_dev_r;
    logic        io_upper_r;
    logic  [3:0] io_be32_r;
    logic [31:0] io_wd32_r;
    logic [31:0] io_raw_addr_r;
    logic        nr_rvalid_r;
    logic [63:0] nr_rdata_r;
    logic        last_ram_mb_valid_r;
    logic  [9:0] last_ram_raw_mb_r;
    logic  [7:0] last_ram_xlat_mb_r;
    logic        ram_we_r;
    logic        ram_dcbz_r;
    logic [27:0] ram_addr_r;
    logic        ram_burst4_r;

    wire in_b_dec = (st == B_DEC);
    assign ram_early_req     = in_b_dec && memgo_r && !io_dma_oob_r && (io_paddr_r[31:30] == 2'b00);
    assign ram_early_same_mb = last_ram_mb_valid_r && (io_paddr_r[29:20] == last_ram_raw_mb_r);
    assign ram_we            = in_b_dec ? resp_is_write                                                                                         : ram_we_r;
    assign ram_dcbz          = in_b_dec ? (resp_is_write && io_dcbz_r)                                                                          : ram_dcbz_r;
    assign ram_burst4        = in_b_dec ? (io_burst4_r && !resp_is_write)                                                                       : ram_burst4_r;
    assign ram_addr          = in_b_dec ? {last_ram_xlat_mb_r, io_paddr_r[19:5], ((io_burst4_r || io_dcbz_r) ? 2'b00 : io_paddr_r[4:3]), 3'b000} : ram_addr_r;

    wire        cfg_host_wr_fire = !rst && !cfg_clr_busy && cfg_rd_rdy && (st == B_IO_LAUNCH) &&
                                   (io_reg_kind_r == IOK_CFG_DATA) && resp_is_write &&
                                   (config_address[23:8] == 16'd0);
    wire  [5:0] cfg_host_dw      = config_address[7:2];
    wire  [3:0] cfg_host_le_be   = {io_be32_r[0], io_be32_r[1], io_be32_r[2], io_be32_r[3]};
    wire [31:0] cfg_host_le_wd   = bswap32(io_wd32_r);

    always_comb begin
        cfg_ram_we = 4'b0000;
        cfg_ram_wa = cfg_clr_busy ? cfg_clr_idx : cfg_host_dw;
        cfg_ram_wd = mpc105_reset_dword(cfg_clr_idx);
        if (!rst) begin
            if (cfg_clr_busy) begin
                cfg_ram_we = 4'b1111;
            end else if (cfg_host_wr_fire) begin
                cfg_ram_wd = cfg_host_le_wd;
                unique case (cfg_host_dw)
                    6'h01,
                    6'h1C: cfg_ram_we = {2'b00, cfg_host_le_be[1:0]};
                    6'h20, 6'h21, 6'h24, 6'h25,
                    6'h2B,
                    6'h3C, 6'h3D, 6'h3E, 6'h3F: cfg_ram_we = cfg_host_le_be;
                    6'h22, 6'h23, 6'h26, 6'h27: begin
                        cfg_ram_we = cfg_host_le_be;
                        cfg_ram_wd = cfg_host_le_wd & 32'h0303_0303;
                    end
                    6'h28: cfg_ram_we = {3'b000, cfg_host_le_be[0]};
                    6'h2A: begin
                        cfg_ram_we = cfg_host_le_be;
                        cfg_ram_wd = (cfg_host_le_wd & ~32'h0011_C100) | 32'h0011_0000;
                    end
                    default: ;
                endcase
            end
        end
    end

    // Per-master RAM-write indicators precomputed in parallel with arbitration
    wire c0_is_ram_wr  = c0_req  && c0_we  && (c0_paddr[31:30]     == 2'b00);
    wire c1_is_ram_wr  = c1_req  && c1_we  && (c1_paddr[31:30]     == 2'b00);
    wire dma_is_ram_wr = dma_req && dma_we && (dma_pci_addr[31:30] == 2'b10);

    // Pick next master in B_IDLE (DMA > alternating CPU0 / CPU1)
    logic        start_tx;
    master_t     next_owner;
    always_comb begin
        start_tx   = 1'b0;
        next_owner = M_CPU0;
        if (dma_req) begin
            start_tx   = 1'b1;
            next_owner = M_DMA;
        end else if (c0_req && c1_req) begin
            start_tx   = 1'b1;
            next_owner = rr_cpu ? M_CPU1 : M_CPU0;
        end else if (c0_req) begin
            start_tx   = 1'b1;
            next_owner = M_CPU0;
        end else if (c1_req) begin
            start_tx   = 1'b1;
            next_owner = M_CPU1;
        end
    end

    // DRAM bank decode on registered io_paddr_r (used in B_DEC)
    wire [8:0] m_dram_dec = decode_dram_mb(io_paddr_r[29:20]);

    // Active master mux (replicated low-fanout sel_m_c1)
    (* keep = 1 *) wire sel_m_c1_pa = !dma_req && c1_req && (!c0_req || rr_cpu);
    (* keep = 1 *) wire sel_m_c1_wd = !dma_req && c1_req && (!c0_req || rr_cpu);
    wire        m_we     = dma_req ? dma_we                         : (sel_m_c1_wd ? c1_we     : c0_we);
    wire        m_dcbz   = dma_req ? 1'b0                           : (sel_m_c1_wd ? c1_dcbz   : c0_dcbz);
    wire [31:0] m_paddr  = dma_req ? {2'b00, dma_pci_addr[29:0]}    : (sel_m_c1_pa ? c1_paddr  : c0_paddr);
    wire        m_burst4 = dma_req ? 1'b0                           : (sel_m_c1_wd ? c1_burst4 : c0_burst4);
    wire  [7:0] m_be     = dma_req ? (dma_pci_addr[2] ? {4'b0000, dma_be}       : {dma_be, 4'b0000})       : (sel_m_c1_wd ? c1_be    : c0_be);
    wire [63:0] m_wdata  = dma_req ? (dma_pci_addr[2] ? {32'd0,   dma_wdata_be} : {dma_wdata_be, 32'd0})   : (sel_m_c1_wd ? c1_wdata : c0_wdata);

    // Decode exact byte-level PCI/ISA I/O or Config offset from 64-bit big-endian lane mask
    function automatic logic [2:0] first_be_lane(input logic [7:0] be8);
        for (int i = 0; i < 8; i++) begin
            if (be8[7 - i]) return 3'(i);
        end
        return 3'd0;
    endfunction

    // Response routing back to winning master
    wire         tx_ack    = (st == B_RAM) ? ram_ack :
                             (((st == B_PCI_MEM) && resp_is_write) ? pci_mem_ack : ((st == B_DONE_1CYC) && resp_is_write));
    wire         tx_rvalid = (st == B_RAM) ? ram_rvalid : nr_rvalid_r;
    wire  [63:0] tx_rdata  = (st == B_RAM) ? ram_rdata  : nr_rdata_r;

    assign c0_ack    = (owner == M_CPU0) && tx_ack;
    assign c0_rvalid = (owner == M_CPU0) && tx_rvalid;
    assign c0_rdata  = tx_rdata;

    assign c1_ack    = (owner == M_CPU1) && tx_ack;
    assign c1_rvalid = (owner == M_CPU1) && tx_rvalid;
    assign c1_rdata  = tx_rdata;

    assign dma_ack      = (owner == M_DMA) && tx_ack;
    assign dma_rvalid   = (owner == M_DMA) && tx_rvalid;
    assign dma_rdata_be = io_paddr_r[2] ? tx_rdata[31:0] : tx_rdata[63:32];

    // Main MPC105 State Machine
    assign c0_snoop_paddr = io_paddr_r;
    assign c1_snoop_paddr = io_paddr_r;
    assign ram_wdata      = io_wdata_r;
    assign ram_be         = (io_burst4_r && !resp_is_write) ? 8'hFF : io_be_r;
    assign glue_cpu_id    = (owner == M_CPU1);
    assign glue_offset    = io_paddr_r[11:0];
    assign glue_wdata     = io_wdata_r[63:32];
    assign rom_paddr      = io_paddr_r;
    assign rom_burst4     = io_burst4_r && !resp_is_write;
    assign rom_be         = io_be_r;
    assign rom_wdata      = io_wdata_r;
    assign pci_cfg_be     = {io_be32_r[0], io_be32_r[1], io_be32_r[2], io_be32_r[3]};
    assign pci_cfg_wdata  = bswap32(io_wd32_r);
    assign pci_io_addr    = io_raw_addr_r;
    assign pci_io_be      = io_be32_r;
    assign pci_io_wdata   = io_wd32_r;
    assign pci_mem_addr   = io_raw_addr_r;
    assign pci_mem_be     = (io_burst4_r && !resp_is_write) ? 8'hFF : io_be_r;
    assign pci_mem_wdata  = io_wdata_r;

    always_ff @(posedge clk) begin
        if (st == B_IDLE) begin
            io_paddr_r <= m_paddr;
            io_be_r    <= m_be;
            io_wdata_r <= m_wdata;
        end
    end

    always_ff @(posedge clk) begin
        c0_snoop_inv  <= 1'b0;
        c0_snoop_icbi <= 1'b0;
        c1_snoop_inv  <= 1'b0;
        c1_snoop_icbi <= 1'b0;
        nr_rvalid_r   <= 1'b0;

        if (rst) begin
            st             <= B_IDLE;
            owner          <= M_CPU0;
            rr_cpu         <= 1'b0;
            beats_rem      <= 2'd0;
            resp_is_write  <= 1'b0;
            io_burst4_r    <= 1'b0;
            io_dcbz_r      <= 1'b0;
            io_dma_oob_r   <= 1'b0;
            io_reg_kind_r  <= IOK_UNMAP;
            io_d_found_r   <= 1'b0;
            io_d_dev_r     <= 5'd0;
            io_upper_r     <= 1'b0;
            io_be32_r      <= 4'h0;

            cfg_clr_busy    <= 1'b1;
            cfg_rd_rdy      <= 1'b0;
            cfg_clr_idx     <= 6'd0;
            mem_start_0     <= 8'h00;
            mem_start_1     <= 8'h00;
            mem_start_2     <= 8'h00;
            mem_start_3     <= 8'h00;
            mem_ext_start_0 <= 2'b00;
            mem_ext_start_1 <= 2'b00;
            mem_ext_start_2 <= 2'b00;
            mem_ext_start_3 <= 2'b00;
            mem_end_0       <= 8'h00;
            mem_end_1       <= 8'h00;
            mem_end_2       <= 8'h00;
            mem_end_3       <= 8'h00;
            mem_ext_end_0   <= 2'b00;
            mem_ext_end_1   <= 2'b00;
            mem_ext_end_2   <= 2'b00;
            mem_ext_end_3   <= 2'b00;
            mem_bank_en_03  <= 4'b0000;
            xio_mode_r      <= 1'b0;
            memgo_r         <= 1'b0;
            config_address  <= 32'h0000_0000;

            ram_req             <= 1'b0;
            ram_we_r            <= 1'b0;
            ram_dcbz_r          <= 1'b0;
            ram_addr_r          <= 28'd0;
            ram_burst4_r        <= 1'b0;
            last_ram_mb_valid_r <= 1'b0;
            last_ram_raw_mb_r   <= 10'd0;
            last_ram_xlat_mb_r  <= 8'd0;
            glue_req       <= 1'b0;
            glue_we        <= 1'b0;
            rom_req        <= 1'b0;
            rom_we         <= 1'b0;
            pci_cfg_req    <= 1'b0;
            pci_cfg_we     <= 1'b0;
            pci_cfg_dev    <= 5'd0;
            pci_cfg_func   <= 3'd0;
            pci_cfg_reg    <= 8'd0;
            pci_io_req     <= 1'b0;
            pci_io_we      <= 1'b0;
            pci_mem_req    <= 1'b0;
            pci_mem_we     <= 1'b0;
            pci_iack_req   <= 1'b0;
        end else begin
            cfg_rd_rdy <= !cfg_clr_busy;
            if (cfg_clr_busy) begin
                if (cfg_clr_idx == 6'd63)
                    cfg_clr_busy <= 1'b0;
                else
                    cfg_clr_idx <= cfg_clr_idx + 6'd1;
            end

            if (cfg_host_wr_fire)
                last_ram_mb_valid_r <= 1'b0;

            unique case (st)
                B_IDLE: begin
                    c0_snoop_inv <= dma_req ? dma_is_ram_wr : ((!c0_req || rr_cpu)  && c1_is_ram_wr);
                    c1_snoop_inv <= dma_req ? dma_is_ram_wr : ((!c1_req || !rr_cpu) && c0_is_ram_wr);
                    if (start_tx) begin
                        logic next_dma_oob;
                        next_dma_oob  = (next_owner == M_DMA) && (dma_pci_addr[31:30] != 2'b10);
                        owner         <= next_owner;
                        resp_is_write <= m_we;
                        io_burst4_r   <= m_burst4;
                        io_dcbz_r     <= m_we && m_dcbz;
                        io_dma_oob_r  <= next_dma_oob;
                        if (next_owner == M_CPU0) rr_cpu <= 1'b1;
                        if (next_owner == M_CPU1) rr_cpu <= 1'b0;
                        st            <= B_DEC;
                    end
                end

                B_DEC: begin
                    beats_rem <= (io_burst4_r && !resp_is_write) ? 2'd3 : 2'd0;
                    // 0. Out-of-window PCI DMA Master-Abort (outside 0x8000_0000..0xBFFF_FFFF)
                    if (io_dma_oob_r) begin
                        st <= resp_is_write ? B_DONE_1CYC : B_UNMAP_RD;
                    end

                    // 1. Main Memory Region: 0x0000_0000 .. 0x3FFF_FFFF (MPC105UM/AD Ch. 3 Map A)
                    else if (io_paddr_r[31:30] == 2'b00) begin
                        // DMA RAM writes also invalidate peer I-caches (D-cache snoop launched in B_IDLE)
                        if (resp_is_write && (owner == M_DMA)) begin
                            c0_snoop_icbi <= 1'b1;
                            c1_snoop_icbi <= 1'b1;
                        end

                        if (m_dram_dec[8]) begin
                            ram_req             <= 1'b1;
                            ram_we_r            <= resp_is_write;
                            ram_dcbz_r          <= resp_is_write && io_dcbz_r;
                            ram_addr_r          <= {m_dram_dec[7:0], io_paddr_r[19:5], ((io_burst4_r || io_dcbz_r) ? 2'b00 : io_paddr_r[4:3]), 3'b000};
                            ram_burst4_r        <= io_burst4_r && !resp_is_write;
                            last_ram_mb_valid_r <= 1'b1;
                            last_ram_raw_mb_r   <= io_paddr_r[29:20];
                            last_ram_xlat_mb_r  <= m_dram_dec[7:0];
                            beats_rem           <= (io_burst4_r && !resp_is_write) ? 2'd3 : 2'd0;
                            st                  <= B_RAM;
                        end else if (resp_is_write) begin
                            // Write to unpopulated SIMM bank completes silently
                            st <= B_DONE_1CYC;
                        end else begin
                            beats_rem <= io_burst4_r ? 2'd3 : 2'd0;
                            st        <= B_UNMAP_RD;
                        end
                    end

                    // 2..7. Non-RAM Address Map A pre-decode -> launch on next cycle (B_IO_LAUNCH)
                    else begin
                        logic        hi_be, in_upper_word;
                        logic  [3:0] be32;
                        logic [31:0] wd32;
                        logic [31:0] cfg_win, pmem_a, raw_io;
                        logic  [4:0] d_dev;
                        logic        d_found;

                        hi_be         = |io_be_r[7:4];
                        in_upper_word = hi_be || (io_be_r == 8'h00);
                        be32          = in_upper_word ? io_be_r[7:4] : io_be_r[3:0];
                        wd32          = in_upper_word ? io_wdata_r[63:32] : io_wdata_r[31:0];
                        cfg_win       = xio_mode ? 32'h8006_7018 : 32'h8000_0CF8;
                        pmem_a        = (io_burst4_r && !resp_is_write) ? {io_paddr_r[31:5], 5'b00000} : {io_paddr_r[31:3], 3'b000};

                        d_found = |io_paddr_r[20:11];
                        if      (io_paddr_r[20]) d_dev = 5'd20;
                        else if (io_paddr_r[19]) d_dev = 5'd19;
                        else if (io_paddr_r[18]) d_dev = 5'd18;
                        else if (io_paddr_r[17]) d_dev = 5'd17;
                        else if (io_paddr_r[16]) d_dev = 5'd16;
                        else if (io_paddr_r[15]) d_dev = 5'd15;
                        else if (io_paddr_r[14]) d_dev = 5'd14;
                        else if (io_paddr_r[13]) d_dev = 5'd13;
                        else if (io_paddr_r[12]) d_dev = 5'd12;
                        else if (io_paddr_r[11]) d_dev = 5'd11;
                        else                     d_dev = 5'd31;

                        if (io_paddr_r < 32'h8080_0000) begin
                            if (xio_mode)
                                raw_io = {18'd0, io_paddr_r[20:10], (in_upper_word ? 1'b0 : 1'b1), 2'b00};
                            else
                                raw_io = {9'd0, io_paddr_r[22:3], (in_upper_word ? 1'b0 : 1'b1), 2'b00};
                        end else begin
                            raw_io = {io_paddr_r[31:3], (in_upper_word ? 1'b0 : 1'b1), 2'b00} - 32'h8000_0000;
                        end

                        io_d_found_r  <= d_found;
                        io_d_dev_r    <= d_dev;
                        io_be32_r     <= be32;
                        io_wd32_r     <= wd32;
                        io_upper_r    <= in_upper_word;
                        io_raw_addr_r <= raw_io;

                        if (io_paddr_r[31:30] == 2'b01) begin
                            // 0x7FFF_F000..0x7FFF_FFFF BeBox Glue (rest of 0x4000_0000..0x7FFF_EFFF unmapped)
                            io_reg_kind_r <= (io_paddr_r[31:12] == 20'h7FFFF) ? IOK_GLUE : IOK_UNMAP;
                        end else if (io_paddr_r[31:24] == 8'hFF) begin
                            // 0xFF00_0000..0xFFFF_FFFF Boot Nub + Flash ROM
                            io_reg_kind_r <= IOK_ROM;
                        end else if (io_paddr_r[31:4] == 28'hBFFF_FFF) begin
                            // 0xBFFF_FFF0..0xBFFF_FFFF PCI / 8259 Interrupt Acknowledge
                            io_reg_kind_r <= IOK_PCI_IACK;
                        end else if (io_paddr_r >= 32'hC000_0000) begin
                            // 0xC000_0000..0xFEFF_FFFF PCI Memory Space -> 0x0000_0000..0x3EFF_FFFF
                            io_reg_kind_r <= IOK_PCI_MEM;
                            io_raw_addr_r <= pmem_a - 32'hC000_0000;
                        end else if (io_paddr_r[31:23] == 9'b1000_0000_1) begin
                            // 0x8080_0000..0x80FF_FFFF Direct PCI Config Space (MPC105UM/AD Sec. 3.2.1 Type 0 IDSEL)
                            io_reg_kind_r <= IOK_CFG_DIR;
                            io_upper_r    <= hi_be;
                        end else if ({io_paddr_r[31:3], 3'b000} == cfg_win && in_upper_word && be32 == 4'hF) begin
                            // 0x8000_0CF8 (32-bit dword only): CONFIG_ADDR
                            io_reg_kind_r <= IOK_CFG_ADDR;
                        end else if ({io_paddr_r[31:3], 3'b000} == cfg_win && !in_upper_word && config_address[31]) begin
                            // 0x8000_0CFC: CONFIG_DATA (enabled when config_address[31] == 1)
                            io_reg_kind_r <= IOK_CFG_DATA;
                        end else begin
                            // Regular ISA / PCI I/O Space
                            io_reg_kind_r <= IOK_PCI_IO;
                        end
                        st <= B_IO_LAUNCH;
                    end
                end

                B_IO_LAUNCH: begin
                    unique case (io_reg_kind_r)
                        IOK_GLUE: begin
                            glue_req <= 1'b1;
                            glue_we  <= resp_is_write;
                            st       <= B_GLUE;
                        end

                        IOK_ROM: begin
                            rom_req <= 1'b1;
                            rom_we  <= resp_is_write;
                            st      <= B_ROM;
                        end

                        IOK_PCI_IACK: begin
                            if (!resp_is_write) begin
                                pci_iack_req <= 1'b1;
                                st           <= B_PCI_IACK;
                            end else begin
                                st <= B_DONE_1CYC;
                            end
                        end

                        IOK_PCI_MEM: begin
                            pci_mem_req <= 1'b1;
                            pci_mem_we  <= resp_is_write;
                            st          <= B_PCI_MEM;
                        end

                        IOK_CFG_DIR: begin
                            if (io_d_found_r) begin
                                pci_cfg_req  <= 1'b1;
                                pci_cfg_we   <= resp_is_write;
                                pci_cfg_dev  <= io_d_dev_r;
                                pci_cfg_func <= io_paddr_r[10:8];
                                pci_cfg_reg  <= {io_paddr_r[7:3], io_upper_r ? 1'b0 : 1'b1, 2'b00};
                                st           <= B_PCI_CFG;
                            end else begin
                                nr_rvalid_r <= !resp_is_write;
                                nr_rdata_r  <= 64'hFFFF_FFFF_FFFF_FFFF;
                                st          <= B_DONE_1CYC;
                            end
                        end

                        IOK_CFG_ADDR: begin
                            if (resp_is_write) begin
                                config_address <= bswap32(io_wd32_r);
                            end else begin
                                nr_rvalid_r <= 1'b1;
                                nr_rdata_r  <= {bswap32(config_address), 32'd0};
                            end
                            st <= B_DONE_1CYC;
                        end

                        IOK_CFG_DATA: begin
                            logic  [7:0] c_bus;
                            logic  [4:0] c_dev;
                            logic  [2:0] c_fn;
                            logic  [7:0] c_reg;
                            logic  [3:0] le_be;
                            logic [31:0] le_wd;

                            c_bus = config_address[23:16];
                            c_dev = config_address[15:11];
                            c_fn  = config_address[10:8];
                            c_reg = {config_address[7:2], 2'b00};
                            le_be = {io_be32_r[0], io_be32_r[1], io_be32_r[2], io_be32_r[3]};
                            le_wd = bswap32(io_wd32_r);

                            if (c_bus == 8'd0 && c_dev == 5'd0 && c_fn == 3'd0) begin
                                // Internal MPC105 configuration registers (wait if 64-cycle post-reset M10K init is active)
                                if (!cfg_clr_busy && cfg_rd_rdy) begin
                                    if (resp_is_write) begin
                                        unique case (c_reg[7:2])
                                            6'h20: begin
                                                if (le_be[0]) mem_start_0 <= le_wd[7:0];
                                                if (le_be[1]) mem_start_1 <= le_wd[15:8];
                                                if (le_be[2]) mem_start_2 <= le_wd[23:16];
                                                if (le_be[3]) mem_start_3 <= le_wd[31:24];
                                            end
                                            6'h22: begin
                                                if (le_be[0]) mem_ext_start_0 <= le_wd[1:0];
                                                if (le_be[1]) mem_ext_start_1 <= le_wd[9:8];
                                                if (le_be[2]) mem_ext_start_2 <= le_wd[17:16];
                                                if (le_be[3]) mem_ext_start_3 <= le_wd[25:24];
                                            end
                                            6'h24: begin
                                                if (le_be[0]) mem_end_0 <= le_wd[7:0];
                                                if (le_be[1]) mem_end_1 <= le_wd[15:8];
                                                if (le_be[2]) mem_end_2 <= le_wd[23:16];
                                                if (le_be[3]) mem_end_3 <= le_wd[31:24];
                                            end
                                            6'h26: begin
                                                if (le_be[0]) mem_ext_end_0 <= le_wd[1:0];
                                                if (le_be[1]) mem_ext_end_1 <= le_wd[9:8];
                                                if (le_be[2]) mem_ext_end_2 <= le_wd[17:16];
                                                if (le_be[3]) mem_ext_end_3 <= le_wd[25:24];
                                            end
                                            6'h28: if (le_be[0]) mem_bank_en_03 <= le_wd[3:0];
                                            6'h2A: if (le_be[2]) xio_mode_r     <= le_wd[19];
                                            6'h3C: if (le_be[2]) memgo_r        <= le_wd[19];
                                            default: ;
                                        endcase
                                    end else begin
                                        logic [31:0] rd_le, rd_be;
                                        rd_le = (c_reg[7:2] == 6'h2A)
                                              ? ((cfg_rd & ~32'h0000_8000) | ((owner == M_CPU1) ? 32'h0000_8000 : 32'd0))
                                              : cfg_rd;
                                        rd_be       = bswap32(rd_le);
                                        nr_rvalid_r <= 1'b1;
                                        nr_rdata_r  <= {rd_be, rd_be};
                                    end
                                    st <= B_DONE_1CYC;
                                end
                            end else if (c_bus == 8'd0) begin
                                pci_cfg_req  <= 1'b1;
                                pci_cfg_we   <= resp_is_write;
                                pci_cfg_dev  <= c_dev;
                                pci_cfg_func <= c_fn;
                                pci_cfg_reg  <= c_reg;
                                st           <= B_PCI_CFG;
                            end else begin
                                nr_rvalid_r <= !resp_is_write;
                                nr_rdata_r  <= 64'hFFFF_FFFF_FFFF_FFFF;
                                st          <= B_DONE_1CYC;
                            end
                        end

                        IOK_PCI_IO: begin
                            pci_io_req <= 1'b1;
                            pci_io_we  <= resp_is_write;
                            st         <= B_PCI_IO;
                        end

                        default: begin // IOK_UNMAP
                            nr_rvalid_r <= !resp_is_write;
                            nr_rdata_r  <= 64'hFFFF_FFFF_FFFF_FFFF;
                            st          <= B_DONE_1CYC;
                        end
                    endcase
                end

                B_RAM: begin
                    if (resp_is_write) begin
                        if (ram_ack) begin
                            ram_req    <= 1'b0;
                            ram_we_r   <= 1'b0;
                            ram_dcbz_r <= 1'b0;
                            st         <= B_IDLE;
                        end
                    end else if (ram_rvalid) begin
                        ram_req <= 1'b0;
                        if (beats_rem == 2'd0) st <= B_IDLE;
                        else beats_rem <= beats_rem - 2'd1;
                    end
                end

                B_UNMAP_RD: begin
                    nr_rvalid_r <= 1'b1;
                    nr_rdata_r  <= 64'hFFFF_FFFF_FFFF_FFFF;
                    if (beats_rem == 2'd0)
                        st <= B_DONE_1CYC;
                    else
                        beats_rem <= beats_rem - 2'd1;
                end

                B_ROM: begin
                    if (resp_is_write) begin
                        if (rom_ack) begin
                            rom_req <= 1'b0;
                            rom_we  <= 1'b0;
                            st      <= B_DONE_1CYC;
                        end
                    end else if (rom_rvalid) begin
                        rom_req     <= 1'b0;
                        nr_rvalid_r <= 1'b1;
                        nr_rdata_r  <= rom_rdata;
                        if (beats_rem == 2'd0)
                            st <= B_DONE_1CYC;
                        else
                            beats_rem <= beats_rem - 2'd1;
                    end
                end

                B_GLUE: begin
                    if (glue_ack) begin
                        glue_req    <= 1'b0;
                        glue_we     <= 1'b0;
                        nr_rvalid_r <= !resp_is_write;
                        nr_rdata_r  <= {glue_rdata, 32'd0};
                        st          <= B_DONE_1CYC;
                    end
                end

                B_PCI_CFG: begin
                    if (pci_cfg_ack) begin
                        pci_cfg_req <= 1'b0;
                        pci_cfg_we  <= 1'b0;
                        nr_rvalid_r <= !resp_is_write;
                        nr_rdata_r  <= {bswap32(pci_cfg_rdata), bswap32(pci_cfg_rdata)};
                        st          <= B_DONE_1CYC;
                    end
                end

                B_PCI_IO: begin
                    if (pci_io_ack) begin
                        pci_io_req  <= 1'b0;
                        pci_io_we   <= 1'b0;
                        nr_rvalid_r <= !resp_is_write;
                        nr_rdata_r  <= {pci_io_rdata, pci_io_rdata};
                        st          <= B_DONE_1CYC;
                    end
                end

                B_PCI_MEM: begin
                    if (resp_is_write) begin
                        if (pci_mem_ack) begin
                            pci_mem_req <= 1'b0;
                            pci_mem_we  <= 1'b0;
                            st          <= B_IDLE;
                        end
                    end else if (pci_mem_rvalid) begin
                        nr_rvalid_r <= 1'b1;
                        nr_rdata_r  <= pci_mem_rdata;
                        if (beats_rem == 2'd0) begin
                            pci_mem_req <= 1'b0;
                            st          <= B_DONE_1CYC;
                        end else begin
                            io_raw_addr_r <= io_raw_addr_r + 32'd8;
                            pci_mem_req   <= 1'b1;
                            beats_rem     <= beats_rem - 2'd1;
                        end
                    end
                end

                B_PCI_IACK: begin
                    if (pci_iack_ack) begin
                        pci_iack_req <= 1'b0;
                        nr_rvalid_r  <= !resp_is_write;
                        nr_rdata_r   <= {8{pci_iack_vec}};
                        st           <= B_DONE_1CYC;
                    end
                end

                B_DONE_1CYC: begin
                    if (!resp_is_write && beats_rem != 2'd0) begin
                        beats_rem <= beats_rem - 2'd1;
                        st        <= B_UNMAP_RD;
                    end else begin
                        st <= B_IDLE;
                    end
                end

                default: st <= B_IDLE;
            endcase
        end
    end

endmodule
