// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  clgd5434_pci_svga.sv -- Cirrus Logic CL-GD5434 ("Alpine") PCI SVGA Card
//                          PCI 00:0d.0 (1013:00a8), 4 MB Linear Framebuffer,
//                          Legacy VGA Planar/Banked Window (0xA0000..0xBFFFF),
//                          2D BitBLT Engine (GR20..GR35), 64x64x2 HW Cursor,
//                          8/15/16/24/32-bpp TrueColor Scanout + Palette DAC.
//
//  References:
//    - Cirrus Logic CL-GD543X ("Alpine") Technical Reference Manual (CL-GD5430/5434)
//    - PCI Local Bus Specification, Revision 2.1
//============================================================================

module clgd5434_pci_svga (
    input  logic        clk_sys,
    input  logic        clk_ddr,      // 100 MHz DDR3 clock for direct scanline prefetch
    input  logic        clk_vid,      // 75 MHz base video clock
    input  logic        rst,
    input  logic        rst_ddr,

    // PCI Type 0 Configuration Space (Dev 13, Func 0)
    input  logic        cfg_req,
    input  logic        cfg_we,
    input  logic  [7:0] cfg_reg,
    input  logic  [3:0] cfg_be,
    input  logic [31:0] cfg_wdata,
    output logic [31:0] cfg_rdata,
    output logic        cfg_ack,

    output logic        pci_io_en,
    output logic        pci_mem_en,
    output logic [31:22] lfb_base_hi, // BAR0[31:22] (4 MB aligned PCI Memory base)
    output logic        vga_irq,

    // Legacy VGA I/O Interface (0x03B0 .. 0x03DF)
    input  logic        io_cs,
    input  logic        io_we,
    input  logic [15:0] io_port,
    input  logic  [7:0] io_wdata,
    output logic  [7:0] io_rdata,

    // PCI Memory Slave Interface (4 MB LFB BAR0 + Legacy 0xA0000..0xBFFFF)
    input  logic        mem_req,
    input  logic        mem_is_legacy,// 1 = 0xA0000..0xBFFFF, 0 = BAR0 4MB LFB
    input  logic        mem_we,
    input  logic [21:0] mem_offset,   // Byte offset within 4MB LFB (or 0x00000..0x1FFFF for legacy)
    input  logic  [7:0] mem_be,       // Big-endian 64-bit byte enables
    input  logic [63:0] mem_wdata,    // Big-endian 64-bit data
    output logic        mem_ack,
    output logic        mem_rvalid,
    output logic [63:0] mem_rdata,

    // Backing 4 MB VRAM Master Port (clk_sys: CPU LFB + HW Cursor + 2D BitBLT)
    input  logic        vram_busy,
    output logic        vram_rd,
    output logic        vram_we,
    output logic  [7:0] vram_burstcnt,
    output logic [18:0] vram_word_addr, // 512K x 64-bit = 4 MB
    output logic  [7:0] vram_be,
    output logic [63:0] vram_wdata,
    input  logic        vram_rvalid,
    input  logic [63:0] vram_rdata,

    // Dedicated Read-Only Scanout Master Port (clk_ddr = 100 MHz @ DDR3 word 29'h0480_0000+)
    input  logic        scan_ddr_busy,
    output logic        scan_ddr_rd,
    output logic  [7:0] scan_ddr_burstcnt,
    output logic [18:0] scan_ddr_waddr,
    input  logic        scan_ddr_rvalid,
    input  logic [63:0] scan_ddr_rdata,

    // Video Output (clk_vid = 75 MHz)
    output logic        ce_pixel,
    output logic  [7:0] vga_r,
    output logic  [7:0] vga_g,
    output logic  [7:0] vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_de,
    output logic [10:0] active_width,
    output logic [10:0] active_height
);

    // -----------------------------------------------------------------------
    // 1. PCI Configuration Registers (1013:00a8)
    // -----------------------------------------------------------------------
    logic [15:0] pci_cmd;
    logic [31:22] bar0_hi;
    logic  [7:0] pci_iline;

    assign pci_io_en   = pci_cmd[0];
    assign pci_mem_en  = pci_cmd[1];
    assign lfb_base_hi = bar0_hi;
    assign cfg_ack     = cfg_req;

    always_comb begin
        unique case (cfg_reg[7:2])
            6'h00: cfg_rdata = 32'h00A8_1013; // Cirrus Logic CL-GD5434
            6'h01: cfg_rdata = {16'h0000, pci_cmd};
            6'h02: cfg_rdata = 32'h0300_0000; // VGA Display Controller
            6'h03: cfg_rdata = 32'h0000_0000;
            6'h04: cfg_rdata = {bar0_hi, 22'h00_0008}; // BAR0: 4 MB Prefetchable Memory
            6'h0F: cfg_rdata = {24'h00_0100, pci_iline}; // INTA#
            default: cfg_rdata = 32'h0000_0000;
        endcase
    end

    // -----------------------------------------------------------------------
    // 2. VGA + Cirrus Extended Register File (Active HW Regs + Shadow RAMs)
    // -----------------------------------------------------------------------
    logic  [7:0] misc_out;
    logic  [7:0] seq_idx, gc_idx, crtc_idx, attr_idx;
    logic        attr_ff; // 0 = index, 1 = data

    // Dedicated active hardware control registers (exact used bit widths; readback from M10Ks)
    logic        sr1_blank, sr6_unlocked;
    logic  [7:0] sr7_r;
    logic  [2:0] sr18_r;
    logic  [5:0] sr19_r;
    logic  [7:0] cr1_r, cr7_r, cr12_r, cr13_r, cr18_r, cr19_r;
    logic  [4:0] cr27_r;
    logic        cr29_b7;
    logic  [7:0] gr0_r, gr1_r, gr9_r, gr10_r;
    logic        gr11_dual, gr11_gran16k;
    logic  [7:0] gr16_r, gr17_r, gr18_r, gr19_r, gr20_r, gr21_r;
    logic  [7:0] gr32_r, gr34_r, gr36_r, gr38_r, gr40_r, gr41_r, gr44_r, gr45_r, gr48_r;
    logic  [3:0] blt_rop_tt;
    logic  [3:0] gr33_r;
    logic  [2:0] gr35_r, gr47_r;
    logic  [4:0] gr37_r, gr39_r;
    logic  [5:0] gr42_r, gr46_r;

    // Reset-free host-readback shadow RAMs (64-cycle clear sweep on rst; same-addr RDW masked by *_byp)
    (* ramstyle = "M10K" *) logic [7:0] sr_ram [0:31];
    (* ramstyle = "M10K" *) logic [7:0] ar_ram [0:31];
    (* ramstyle = "M10K" *) logic [7:0] gr_ram [0:63];
    (* ramstyle = "M10K" *) logic [7:0] cr_ram [0:63];
    logic  [7:0] sr_q, ar_q, gr_q, cr_q;
    logic        reg_clr_busy;
    logic  [5:0] reg_clr_idx;
    logic        sr_byp, ar_byp, gr_byp, cr_byp;
    logic  [7:0] vga_last_wdata;

    initial begin
        for (int i = 0; i < 32; i++) begin
            sr_ram[i] = 8'h00;
            ar_ram[i] = 8'h00;
        end
        for (int i = 0; i < 64; i++) begin
            gr_ram[i] = 8'h00;
            cr_ram[i] = 8'h00;
        end
    end

    wire       sr_ram_we = io_cs && io_we && (io_port == 16'h03C5) && (seq_idx < 8'd32);
    wire       ar_ram_we = io_cs && io_we && (io_port == 16'h03C0) && attr_ff;
    wire       gr_ram_we = io_cs && io_we && (io_port == 16'h03CF) && (gc_idx < 8'd64);
    wire       cr_ram_we = io_cs && io_we && (io_port == 16'h03B5 || io_port == 16'h03D5) && (crtc_idx < 8'd48);

    wire [4:0] sr_waddr  = reg_clr_busy ? reg_clr_idx[4:0] : seq_idx[4:0];
    wire [4:0] ar_waddr  = reg_clr_busy ? reg_clr_idx[4:0] : attr_idx[4:0];
    wire [5:0] gr_waddr  = reg_clr_busy ? reg_clr_idx      : gc_idx[5:0];
    wire [5:0] cr_waddr  = reg_clr_busy ? reg_clr_idx      : crtc_idx[5:0];
    wire [7:0] reg_wdata = reg_clr_busy ? 8'h00            : io_wdata;

    wire [4:0] sr_raddr = (io_cs && io_we && io_port == 16'h03C4) ? io_wdata[4:0] : seq_idx[4:0];
    wire [4:0] ar_raddr = (io_cs && io_we && io_port == 16'h03C0 && !attr_ff) ? io_wdata[4:0] : attr_idx[4:0];
    wire [5:0] gr_raddr = (io_cs && io_we && io_port == 16'h03CE) ? io_wdata[5:0] : gc_idx[5:0];
    wire [5:0] cr_raddr = (io_cs && io_we && (io_port == 16'h03B4 || io_port == 16'h03D4)) ? io_wdata[5:0] : crtc_idx[5:0];

    always_ff @(posedge clk_sys) begin
        if (reg_clr_busy || sr_ram_we) sr_ram[sr_waddr] <= reg_wdata;
        sr_q <= sr_ram[sr_raddr];

        if (reg_clr_busy || ar_ram_we) ar_ram[ar_waddr] <= reg_wdata;
        ar_q <= ar_ram[ar_raddr];

        if (reg_clr_busy || gr_ram_we) gr_ram[gr_waddr] <= reg_wdata;
        gr_q <= gr_ram[gr_raddr];

        if (reg_clr_busy || cr_ram_we) cr_ram[cr_waddr] <= reg_wdata;
        cr_q <= cr_ram[cr_raddr];
    end

    // RAMDAC & Hidden DAC + Cursor Extra Palette (native 18-bit 6:6:6 VGA DAC)
    logic  [7:0] dac_mask;
    logic  [7:0] hidden_dac;
    logic  [2:0] hdac_unlock_cnt;
    logic  [7:0] dac_widx, dac_ridx;
    logic  [1:0] dac_wcomp, dac_rcomp;
    logic  [5:0] dac_latch_r, dac_latch_g;

    (* ramstyle = "M10K" *) logic [17:0] pal_ram_sys [0:255];
    (* ramstyle = "M10K" *) logic [17:0] pal_ram_vid [0:255];
    logic [17:0] cur_pal_bg, cur_pal_fg; // Extra palette entries 0x00 & 0x0F when SR12[1]=1

    // Live Mode Extraction (active resolution, depth, stride, start address)
    //   Width  = (CR01 + 1) * 8
    //   Height = ({CR07[6], CR07[1], CR12} + 1)
    wire [10:0] disp_w = ({3'd0, cr1_r} + 11'd1) << 3;
    wire [10:0] disp_h = {1'b0, cr7_r[6], cr7_r[1], cr18_r} + 11'd1;
    assign active_width  = (cr1_r >= 8'd39 && cr1_r <= 8'd199) ? disp_w : 11'd640;
    assign active_height = (disp_h >= 11'd200 && disp_h <= 11'd1200) ? disp_h : 11'd480;

    // Color depth decode from SR07[3:1] & Hidden DAC:
    //   0 = 8bpp indexed, 1 = 15bpp (555), 2 = 16bpp (565), 3 = 24bpp, 4 = 32bpp (XRGB8888)
    logic [2:0] bpp_mode;
    always_comb begin
        bpp_mode = 3'd0; // Default 8bpp packed / paletted
        if (hidden_dac[7]) begin
            unique case (hidden_dac[3:0])
                4'h0: bpp_mode = 3'd1; // 15-bit 5-5-5
                4'h1: bpp_mode = 3'd2; // 16-bit 5-6-5
                4'h5: bpp_mode = (sr7_r[3:1] == 3'b100) ? 3'd4 : 3'd3; // 32bpp or 24bpp
                default: begin
                    if (sr7_r[3:1] == 3'b100)      bpp_mode = 3'd4;
                    else if (sr7_r[3:1] == 3'b010) bpp_mode = 3'd2;
                    else                           bpp_mode = 3'd0;
                end
            endcase
        end else if (sr7_r[0]) begin
            unique case (sr7_r[3:1])
                3'b010:  bpp_mode = 3'd2; // 16bpp
                3'b011:  bpp_mode = 3'd3; // 24bpp
                3'b100:  bpp_mode = 3'd4; // 32bpp
                default: bpp_mode = 3'd0; // 8bpp
            endcase
        end
    end

    // Byte stride per scanline: CL-GD5434 uses 16-byte row offset units in 32-bpp 64-bit fetch mode
    // (SR07[3:1] == 3'b100 / SR0F[3] == 1) and 8-byte units in 8/15/16/24-bpp modes.
    wire [12:0] raw_pitch_units  = {4'd0, cr27_r[4], cr19_r};
    wire [12:0] line_pitch_bytes = (raw_pitch_units == 13'd0) ?
                                   ((bpp_mode == 3'd4) ? {active_width, 2'b00} :
                                    (bpp_mode == 3'd1 || bpp_mode == 3'd2) ? {1'b0, active_width, 1'b0} :
                                    {2'd0, active_width}) :
                                   ((bpp_mode == 3'd4) ? (raw_pitch_units << 4) : (raw_pitch_units << 3));

    // Framebuffer start byte offset in 4 MB VRAM: ({CR1D[7], CR1B[3:2], CR1B[0], CR0C, CR0D} << 2)
    wire [21:0] fb_start_byte = {cr29_b7, cr27_r[3:2], cr27_r[0], cr12_r, cr13_r, 2'b00};

    // 64x64 / 32x32 Hardware Cursor Decode
    wire        hwc_en     = sr18_r[0];
    wire        hwc_64x64  = sr18_r[2];
    // Note: Cirrus stores Cursor X[10:3] in SR10 data and X[2:0] in SR10 index[7:5] when written!
    logic  [2:0] hwc_x_low, hwc_y_low;
    logic  [7:0] hwc_x_hi,  hwc_y_hi;
    wire  [10:0] cursor_x  = {hwc_x_hi, hwc_x_low};
    wire  [10:0] cursor_y  = {hwc_y_hi, hwc_y_low};
    // Per CL-GD543X Technical Reference Manual (SR12/SR13 Hardware Cursor): cursor patterns reside
    // in the upper 16 KB of configured DRAM (`0x1FC000..0x1FFFFF` when SR0F = 0x18 selects 2048 KB,
    // placing 32x32 bank SR13 = 0x3F at byte offset `0x1FFF00`).
    wire [21:0] hwc_vram_base = hwc_64x64 ? {1'b0, 7'h7F, sr19_r[5:2], 10'd0} : {1'b0, 7'h7F, sr19_r[5:0], 8'd0};

    // Vertical Retrace Status (synced from clk_vid to clk_sys)
    logic vblank_vid, de_vid;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic vblank_meta, de_meta;
    logic vblank_sys, de_sys;
    always_ff @(posedge clk_sys) begin
        vblank_meta <= vblank_vid;
        vblank_sys  <= vblank_meta;
        de_meta     <= de_vid;
        de_sys      <= de_meta;
    end

    assign vga_irq = 1'b0;

    // -----------------------------------------------------------------------
    // 3. 2D BitBLT Accelerator + CPU VRAM + Scanout Arbiter (clk_sys)
    // -----------------------------------------------------------------------
    wire [11:0] blt_w_m1      = {gr33_r[3:0], gr32_r};         // GR20/21 (width - 1)
    wire [10:0] blt_h_m1      = {gr35_r[2:0], gr34_r};         // GR22/23 (height - 1)
    wire [12:0] blt_dst_pitch = {gr37_r[4:0], gr36_r};         // GR24/25
    wire [12:0] blt_src_pitch = {gr39_r[4:0], gr38_r};         // GR26/27
    wire [21:0] blt_dst_start = {gr42_r[5:0], gr41_r, gr40_r}; // GR28..2A
    wire [21:0] blt_src_start = {gr46_r[5:0], gr45_r, gr44_r}; // GR2C..2E
    wire  [7:0] blt_mode      = gr48_r;                        // GR30

    wire        blt_rop_const  = (blt_rop_tt == 4'b0000) || (blt_rop_tt == 4'b1111); // 0x00 / 0x0E
    wire        blt_rop_d_only = (blt_rop_tt == 4'b0101) || (blt_rop_tt == 4'b1010); // 0x0B / 0x06
    wire        blt_rop_s_only = (blt_rop_tt == 4'b1100) || (blt_rop_tt == 4'b0011); // 0x0D / 0xD0
    wire        blt_rop_inv_s  = !blt_rop_tt[3];

    logic        blt_busy;
    logic [11:0] blt_x;
    logic [10:0] blt_y;
    logic [21:0] blt_row_dst, blt_row_src;
    logic  [7:0] blt_src_byte;
    logic  [3:0] blt_dwr_step;
    logic  [7:0] blt_dwr_be;
    logic        blt_dwr_fg_wide;
    logic        blt_eol_src;

    // Exact 16-entry Cirrus Logic CL-GD5434 GR32 ROP truth-table evaluator (decoded on GR32 write)
    function automatic logic [3:0] cirrus_rop_tt(input logic [7:0] rop);
        unique case (rop)
            8'h00: return 4'b0000; // 0
            8'h05: return 4'b1000; // S & D
            8'h06: return 4'b1010; // D
            8'h09: return 4'b0100; // S & ~D
            8'h0B: return 4'b0101; // ~D
            8'h0D: return 4'b1100; // S
            8'h0E: return 4'b1111; // 1
            8'h50: return 4'b0010; // ~S & D
            8'h59: return 4'b0110; // S ^ D
            8'h6D: return 4'b1110; // S | D
            8'h90: return 4'b0111; // ~S | ~D
            8'h95: return 4'b1001; // ~(S ^ D)
            8'hAD: return 4'b1101; // S | ~D
            8'hD0: return 4'b0011; // ~S
            8'hD6: return 4'b1011; // ~S | D
            8'hDA: return 4'b0001; // ~S & ~D
            default: return 4'b1010;
        endcase
    endfunction

    function automatic logic [7:0] eval_rop_tt(input logic [3:0] tt, input logic [7:0] s, input logic [7:0] d);
        logic [7:0] r;
        for (int i = 0; i < 8; i++)
            r[i] = tt[{s[i], d[i]}];
        return r;
    endfunction

    function automatic logic [63:0] eval_rop_dw(input logic [3:0] tt, input logic [63:0] s, input logic [63:0] d);
        logic [63:0] r;
        for (int i = 0; i < 64; i++)
            r[i] = tt[{s[i], d[i]}];
        return r;
    endfunction

    // Color-Expand FG / BG byte selectors for 8/16/32-bpp (GR01/11/13/15 & GR00/10/12/14)
    function automatic logic [7:0] blt_fg_byte(input logic [1:0] depth_sel, input logic [1:0] x_sub);
        unique case (depth_sel)
            2'b00: return gr1_r;
            2'b01: return x_sub[0] ? gr17_r : gr1_r;
            default: begin
                unique case (x_sub)
                    2'd0: return gr1_r;
                    2'd1: return gr17_r;
                    2'd2: return gr19_r;
                    2'd3: return gr21_r;
                endcase
            end
        endcase
    endfunction

    function automatic logic [7:0] blt_bg_byte(input logic [1:0] depth_sel, input logic [1:0] x_sub);
        unique case (depth_sel)
            2'b00: return gr0_r;
            2'b01: return x_sub[0] ? gr16_r : gr0_r;
            default: begin
                unique case (x_sub)
                    2'd0: return gr0_r;
                    2'd1: return gr16_r;
                    2'd2: return gr18_r;
                    2'd3: return gr20_r;
                endcase
            end
        endcase
    endfunction

    wire blt_fg_eq_bg = (blt_mode[5:4] == 2'b00) ? (gr1_r == gr0_r) :
                        (blt_mode[5:4] == 2'b01) ? ((gr1_r == gr0_r) && (gr17_r == gr16_r)) :
                                                   ((gr1_r == gr0_r) && (gr17_r == gr16_r) && (gr19_r == gr18_r) && (gr21_r == gr20_r));

    function automatic logic [11:0] blt_pix_x(input logic [1:0] depth_sel, input logic [11:0] bx);
        unique case (depth_sel)
            2'b00:   return bx;
            2'b01:   return {1'b0, bx[11:1]};
            default: return {2'b00, bx[11:2]};
        endcase
    endfunction

    wire [11:0] blt_px             = blt_pix_x(blt_mode[5:4], blt_x);
    wire [11:0] blt_cpx            = blt_px + {9'd0, gr47_r[2:0]};
    wire  [7:0] sh_blt_fg          = blt_fg_byte(blt_mode[5:4], blt_x[1:0]);
    wire  [7:0] sh_blt_bg          = blt_bg_byte(blt_mode[5:4], blt_x[1:0]);

    wire [12:0] blt_mono_row_bytes = ({1'b0, blt_pix_x(blt_mode[5:4], blt_w_m1)} + {10'd0, gr47_r[2:0]} + 13'd8) >> 3;
    // Shared 22-bit row-step adder (updates blt_row_dst on EOL, then blt_row_src 1 cycle later)
    wire        blt_row_sub        = blt_eol_src ? (blt_mode[0] && !(blt_mode[7] && !blt_mode[6])) : blt_mode[0];
    wire [21:0] blt_row_base       = blt_eol_src ? blt_row_src : blt_row_dst;
    wire [12:0] blt_row_step       = blt_eol_src ? ((blt_mode[7] && !blt_mode[6]) ? blt_mono_row_bytes : blt_src_pitch)
                                                 : blt_dst_pitch;
    wire [21:0] blt_row_next       = blt_row_sub ? (blt_row_base - {9'd0, blt_row_step})
                                                 : (blt_row_base + {9'd0, blt_row_step});

    // Dual-Clock Scanline Buffer (1024 x 64-bit = 8 KB in 8 M10Ks: clk_ddr write / clk_vid read)
    // Classic 2-line ping-pong for <= 512 DWs/line; 512-DW half-line ping-pong for > 512 DWs/line
    (* ramstyle = "M10K" *) logic [63:0] line_buf [0:1023];

    // 512-Byte (64 x 64-bit) Reset-Free Line-Buffered 2D BitBLT & LFB Read Prefetch RAM
    (* ramstyle = "M10K" *) logic [63:0] blt_buf [0:63];
    logic [63:0] blt_buf_q;
    logic  [5:0] blt_buf_cur_idx;
    logic  [6:0] blt_b_rd_cnt, blt_b_src_dws, blt_b_dst_dws, blt_b_dst_idx;
    logic [18:0] blt_b_dst_w0;
    logic [11:0] blt_b_chunk_bytes;
    logic  [7:0] blt_b_first_be, blt_b_last_be;
    logic  [2:0] blt_b_shift;
    logic        blt_b_s_ge_d, blt_b_inv;
    logic        blt_b_is_cpat, blt_b_is_rmw, blt_b_rmw_drd, blt_b_rmw_phase;
    logic  [5:0] blt_cpat_mask_r;
    logic        cpat_row_valid;
    logic [63:0] blt_b_prev_dw, blt_rmw_src_dw;

    // 64-Byte (8-DW) CPU LFB Read Prefetch Slice (reuses blt_buf[0:7] whenever !blt_busy)
    logic        cpu_pf_valid;
    logic [21:6] cpu_pf_tag;
    logic        cpu_pf_filling;
    logic  [2:0] cpu_pf_cnt;
    logic        cpu_pf_q_valid;
    logic  [2:0] cpu_pf_q_dw;

    // Cached 64-bit Monochrome Color-Expand / 8x8 Pattern Source Doubleword
    logic        mono_dw_valid;
    logic [18:0] mono_dw_addr;
    logic [63:0] mono_dw_data;
    logic        blt_dwr_mono_wide;
    logic [63:0] blt_mono_wide_r;

    // Hardware Cursor Pattern Cache (1 KB = 2 x 64 x 64-bit in 2 M10Ks)
    (* ramstyle = "M10K" *) logic [63:0] cur_buf_p0 [0:63];
    (* ramstyle = "M10K" *) logic [63:0] cur_buf_p1 [0:63];
    logic        cur_refreshed_this_vbl;
    logic        cur_dirty;
    logic  [6:0] cur_dw_cnt;

    // clk_sys VRAM Arbiter FSM (CPU Access > HW Cursor > 2D BitBLT; scanout runs directly on clk_ddr)
    (* syn_encoding = "user" *) typedef enum logic [3:0] {
        VR_IDLE       = 4'd0,
        VR_CPU_WAIT   = 4'd1,
        VR_CUR_WAIT   = 4'd2,
        VR_CUR_NEXT   = 4'd3,
        VR_BLT_SRD    = 4'd4,
        VR_BLT_DRD    = 4'd5,
        VR_BLT_DWR    = 4'd6,
        VR_WR_WAIT    = 4'd7,
        VR_BLT_BRD    = 4'd8,
        VR_BLT_BPREP1 = 4'd9,
        VR_BLT_BPREP2 = 4'd10,
        VR_BLT_BWR    = 4'd11
    } vr_st_t;

    vr_st_t      vr_st;
    logic        cpu_mem_ack_r;

    wire       cur_we_now    = !rst && (vr_st == VR_CUR_WAIT) && vram_rvalid;
    wire       cur_p0_we     = cur_we_now && (hwc_64x64 ? !cur_dw_cnt[0] : (cur_dw_cnt[6:4] == 3'b000));
    wire       cur_p1_we     = cur_we_now && (hwc_64x64 ?  cur_dw_cnt[0] : (cur_dw_cnt[6:4] == 3'b001));
    wire [5:0] cur_p_waddr   = hwc_64x64 ? cur_dw_cnt[6:1] : {2'b00, cur_dw_cnt[3:0]};

    wire       cpu_pf_tag_hit  = (vr_st == VR_IDLE) && mem_req && !mem_we && !mem_is_legacy &&
                                 !blt_busy && cpu_pf_valid && (mem_offset[21:6] == cpu_pf_tag);
    wire       cpu_pf_fast_hit = cpu_pf_tag_hit && cpu_pf_q_valid && (mem_offset[5:3] == cpu_pf_q_dw);
    wire       cpu_pf_fly_hit  = (vr_st == VR_CPU_WAIT) && cpu_pf_filling && vram_rvalid &&
                                 mem_req && !mem_we && !mem_is_legacy &&
                                 (mem_offset[21:6] == cpu_pf_tag) && (mem_offset[5:3] == cpu_pf_cnt);

    wire       cpu_pf_we       = !rst && (vr_st == VR_CPU_WAIT) && cpu_pf_filling && vram_rvalid;
    wire       blt_buf_we      = (!rst && (vr_st == VR_BLT_BRD) && vram_rvalid) || cpu_pf_we;
    wire [5:0] blt_buf_waddr   = cpu_pf_we ? {3'b000, cpu_pf_cnt} :
                                 (blt_b_is_rmw && blt_b_rmw_drd) ? {1'b1, blt_b_rd_cnt[4:0]} :
                                                                   blt_b_rd_cnt[5:0];

    wire       blt_bwr_fire    = (vr_st == VR_BLT_BWR) && (!vram_we || !vram_busy) &&
                                 (blt_b_dst_idx < blt_b_dst_dws) && (!blt_b_is_rmw || blt_b_rmw_phase);
    wire       blt_buf_adv     = (vr_st == VR_BLT_BPREP2) || (!blt_b_is_rmw && blt_bwr_fire);
    wire [5:0] blt_buf_next_i  = blt_b_is_cpat ? ((blt_buf_cur_idx + 6'd1) & blt_cpat_mask_r)
                                               : (blt_buf_cur_idx + 6'd1);

    logic [5:0] blt_buf_raddr;
    always_comb begin
        if (!blt_busy) begin
            if (cpu_pf_fast_hit)
                blt_buf_raddr = {3'b000, mem_offset[5:3] + 3'd1};
            else if (vr_st == VR_CPU_WAIT)
                blt_buf_raddr = 6'd0;
            else if (cpu_pf_tag_hit)
                blt_buf_raddr = {3'b000, mem_offset[5:3]};
            else
                blt_buf_raddr = {3'b000, cpu_pf_q_dw};
        end else if (blt_b_is_rmw && (vr_st == VR_BLT_BWR) && (blt_b_dst_idx < blt_b_dst_dws)) begin
            if (!blt_b_rmw_phase)
                blt_buf_raddr = {1'b1, blt_b_dst_idx[4:0]};
            else if (!vram_we || !vram_busy)
                blt_buf_raddr = {1'b0, blt_buf_cur_idx[4:0]};
            else
                blt_buf_raddr = {1'b1, blt_b_dst_idx[4:0]};
        end else begin
            blt_buf_raddr = blt_buf_adv ? blt_buf_next_i : blt_buf_cur_idx;
        end
    end

    always_ff @(posedge clk_sys) begin
        if (cur_p0_we)  cur_buf_p0[cur_p_waddr] <= vram_rdata;
        if (cur_p1_we)  cur_buf_p1[cur_p_waddr] <= vram_rdata;
        if (blt_buf_we) blt_buf[blt_buf_waddr]  <= vram_rdata;
        blt_buf_q <= blt_buf[blt_buf_raddr];
    end

    assign mem_ack    = cpu_mem_ack_r;
    assign mem_rvalid = cpu_pf_fast_hit ||
                        cpu_pf_fly_hit ||
                        ((vr_st == VR_CPU_WAIT) && !cpu_pf_filling && vram_rvalid);
    assign mem_rdata  = cpu_pf_fast_hit ? blt_buf_q : vram_rdata;

    // Legacy Banked Window Translation (10-bit page adder; low 12 bits pass through)
    function automatic logic [21:0] translate_vram_offset(input logic is_leg, input logic [21:0] off);
        if (!is_leg) begin
            return off;
        end else begin
            logic [7:0] bank_reg;
            logic [9:0] gran_hi, off_hi;
            bank_reg = (gr11_dual && off[15]) ? gr10_r : gr9_r;
            gran_hi  = gr11_gran16k ? {bank_reg, 2'b00} : {2'b00, bank_reg};
            off_hi   = gr11_dual ? {7'd0, off[14:12]} : {6'd0, off[15:12]};
            return {gran_hi + off_hi, off[11:0]};
        end
    endfunction

    // -----------------------------------------------------------------------
    // Legacy VGA I/O Read Mux (0x3B0..0x3DF)
    // -----------------------------------------------------------------------
    wire        pal_wr_now   = !rst && io_cs && io_we && (io_port == 16'h03C9) && (dac_wcomp == 2'd2) && !sr18_r[1];
    wire [17:0] pal_wr_rgb18 = {dac_latch_r, dac_latch_g, io_wdata[5:0]};
    logic [17:0] pal_rd_q;
    always_ff @(posedge clk_sys) begin
        if (pal_wr_now) begin
            pal_ram_sys[dac_widx] <= pal_wr_rgb18;
            pal_ram_vid[dac_widx] <= pal_wr_rgb18;
        end
        pal_rd_q <= pal_ram_sys[dac_ridx];
    end

    always_comb begin
        io_rdata = 8'hFF;
        unique case (io_port)
            16'h03C0: io_rdata = attr_idx;
            16'h03C1: io_rdata = ar_byp ? vga_last_wdata : ar_q;
            16'h03C2: io_rdata = 8'h10; // Input Status 0 (Switch sense = 1)
            16'h03C4: io_rdata = seq_idx;
            16'h03C5: begin
                if (seq_idx == 8'h06)      io_rdata = sr6_unlocked ? 8'h12 : 8'h0F;
                else if (seq_idx == 8'h07) io_rdata = sr7_r;
                else if (seq_idx == 8'h0F) io_rdata = 8'h18; // 2 MB 64-bit DRAM bus strapped!
                else if (seq_idx < 8'd32)  io_rdata = sr_byp ? vga_last_wdata : sr_q;
                else                       io_rdata = 8'h00;
            end
            16'h03C6: io_rdata = (hdac_unlock_cnt == 3'd4) ? hidden_dac : dac_mask;
            16'h03C8: io_rdata = dac_widx;
            16'h03C9: begin
                unique case (dac_rcomp)
                    2'd0: io_rdata = {2'b00, pal_rd_q[17:12]};
                    2'd1: io_rdata = {2'b00, pal_rd_q[11:6]};
                    default: io_rdata = {2'b00, pal_rd_q[5:0]};
                endcase
            end
            16'h03CC: io_rdata = misc_out;
            16'h03CE: io_rdata = gc_idx;
            16'h03CF: begin
                if (gc_idx == 8'h31)      io_rdata = {4'd0, blt_busy, 2'b00, blt_busy};
                else if (gc_idx < 8'd64)  io_rdata = gr_byp ? vga_last_wdata : gr_q;
                else                      io_rdata = 8'h00;
            end
            16'h03B4, 16'h03D4: io_rdata = crtc_idx;
            16'h03B5, 16'h03D5: begin
                if (crtc_idx == 8'h01)     io_rdata = cr1_r;
                else if (crtc_idx == 8'h07) io_rdata = cr7_r;
                else if (crtc_idx == 8'h12) io_rdata = cr18_r;
                else if (crtc_idx == 8'h13) io_rdata = cr19_r;
                else if (crtc_idx == 8'h27) io_rdata = 8'hA8; // CL-GD5434 Chip ID!
                else if (crtc_idx < 8'd48) io_rdata = cr_byp ? vga_last_wdata : cr_q;
                else                       io_rdata = 8'h00;
            end
            16'h03BA, 16'h03DA: io_rdata = {4'b0000, vblank_sys, 2'b00, (vblank_sys | ~de_sys)};
            default: io_rdata = 8'h00;
        endcase
    end

    // 64-bit Byte-Barrel Shifter for Unaligned Burst BitBLT Writes
    function automatic logic [63:0] barrel_shift_dw(
        input logic [63:0] hi_dw,
        input logic [63:0] lo_dw,
        input logic  [2:0] sh
    );
        unique case (sh)
            3'd0: return hi_dw;
            3'd1: return {hi_dw[55:0], lo_dw[63:56]};
            3'd2: return {hi_dw[47:0], lo_dw[63:48]};
            3'd3: return {hi_dw[39:0], lo_dw[63:40]};
            3'd4: return {hi_dw[31:0], lo_dw[63:32]};
            3'd5: return {hi_dw[23:0], lo_dw[63:24]};
            3'd6: return {hi_dw[15:0], lo_dw[63:16]};
            3'd7: return {hi_dw[7:0],  lo_dw[63:8]};
        endcase
    endfunction

    // BitBLT Source / Destination Address ALUs, Burst Range & Monochrome Color-Expand Logic
    logic [21:0] blt_pat_src_addr;
    always_comb begin
        if (blt_mode[7]) begin
            blt_pat_src_addr = {blt_src_start[21:3], blt_y[2:0]};
        end else begin
            unique case (blt_mode[5:4])
                2'b00:   blt_pat_src_addr = {blt_src_start[21:6], blt_y[2:0], blt_x[2:0]};
                2'b01:   blt_pat_src_addr = {blt_src_start[21:7], blt_y[2:0], blt_x[3:0]};
                default: blt_pat_src_addr = {blt_src_start[21:8], blt_y[2:0], blt_x[4:0]};
            endcase
        end
    end

    wire [21:0] blt_dst_cur     = blt_mode[0] ? (blt_row_dst - {10'd0, blt_x})
                                              : (blt_row_dst + {10'd0, blt_x});
    wire [11:0] blt_src_off     = blt_mode[7] ? {3'd0, blt_cpx[11:3]} : blt_x;
    wire        blt_src_sub     = blt_mode[0] && !blt_mode[7];
    wire [21:0] blt_src_alu     = blt_src_sub ? (blt_row_src - {10'd0, blt_src_off})
                                              : (blt_row_src + {10'd0, blt_src_off});
    wire [21:0] blt_src_cur     = blt_mode[6] ? blt_pat_src_addr : blt_src_alu;

    wire [22:0] blt_haz_diff    = blt_mode[0] ? ({1'b0, blt_src_cur} - {1'b0, blt_dst_cur})
                                              : ({1'b0, blt_dst_cur} - {1'b0, blt_src_cur});
    wire        blt_wrong_ovlap = !blt_haz_diff[22] && (blt_haz_diff[21:9] == 13'd0) && (|blt_haz_diff[8:0]);
    wire        blt_can_burst_d    = blt_rop_d_only && !(blt_mode[7] && blt_mode[3]);
    wire        blt_can_burst_s    = !blt_mode[7] && !blt_mode[6] && blt_rop_s_only && !blt_wrong_ovlap;
    wire        blt_can_burst_cpat = (blt_mode[7:6] == 2'b01) && !blt_mode[3] && (blt_mode[5:4] != 2'b10) &&
                                     blt_rop_s_only && !blt_mode[0];
    wire        blt_can_burst_rmw  = !blt_mode[7] && !blt_mode[6] && !blt_rop_const &&
                                     !blt_can_burst_d && !blt_can_burst_s && !blt_wrong_ovlap && !blt_mode[0];

    wire  [6:0] blt_cpat_dws       = (blt_mode[5:4] == 2'b00) ? 7'd1 :
                                     (blt_mode[5:4] == 2'b01) ? 7'd2 : 7'd4;
    wire  [5:0] blt_cpat_mask_comb = (blt_mode[5:4] == 2'b00) ? 6'h00 :
                                     (blt_mode[5:4] == 2'b01) ? 6'h01 : 6'h03;
    wire  [5:0] blt_cpat_start_dw  = (blt_mode[5:4] == 2'b00) ? 6'd0 :
                                     (blt_mode[5:4] == 2'b01) ? {5'd0, blt_x[3]} : {4'd0, blt_x[4:3]};
    wire [18:0] blt_cpat_waddr     = (blt_mode[5:4] == 2'b00) ? {blt_src_start[21:6], blt_y[2:0]} :
                                     (blt_mode[5:4] == 2'b01) ? {blt_src_start[21:7], blt_y[2:0], 1'b0} :
                                                                {blt_src_start[21:8], blt_y[2:0], 2'b00};

    wire [11:0] blt_rem_m1      = blt_w_m1 - blt_x;
    wire  [8:0] blt_max_chunk   = blt_can_burst_rmw ? 9'd247 : 9'd503;
    wire  [8:0] blt_chunk_m1    = (blt_rem_m1 > {3'd0, blt_max_chunk}) ? blt_max_chunk : blt_rem_m1[8:0];
    wire [21:0] blt_d_lo        = blt_mode[0] ? (blt_dst_cur - {13'd0, blt_chunk_m1}) : blt_dst_cur;
    wire [21:0] blt_s_lo_raw    = blt_mode[0] ? (blt_src_cur - {13'd0, blt_chunk_m1}) : blt_src_cur;
    wire [21:0] blt_s_lo        = blt_can_burst_d ? blt_d_lo : blt_s_lo_raw;
    wire  [2:0] blt_s_lo3_eff   = blt_can_burst_cpat ? blt_x[2:0] : blt_s_lo[2:0];
    wire  [2:0] blt_d_hi_lo3    = blt_d_lo[2:0] + blt_chunk_m1[2:0];
    wire  [9:0] blt_s_span      = {7'd0, blt_s_lo[2:0]} + {1'b0, blt_chunk_m1};
    wire  [9:0] blt_d_span      = {7'd0, blt_d_lo[2:0]} + {1'b0, blt_chunk_m1};
    wire  [6:0] blt_s_dws_calc  = blt_s_span[9:3] + 7'd1;
    wire  [6:0] blt_d_dws_calc  = blt_d_span[9:3] + 7'd1;

    wire  [7:0] blt_b_cur_be    = ((blt_b_dst_idx == 7'd0)                  ? blt_b_first_be : 8'hFF) &
                                  ((blt_b_dst_idx == (blt_b_dst_dws - 7'd1))? blt_b_last_be  : 8'hFF);
    wire [63:0] blt_b_shifted   = barrel_shift_dw(blt_b_prev_dw, blt_buf_q, blt_b_shift);
    wire [63:0] blt_b_wdata     = blt_b_is_rmw ? eval_rop_dw(blt_rop_tt, blt_rmw_src_dw, blt_buf_q)
                                               : (blt_b_inv ? (~blt_b_shifted) : blt_b_shifted);

    wire        blt_pix_aligned   = (blt_mode[5:4] == 2'b00) ||
                                    ((blt_mode[5:4] == 2'b01) && !blt_dst_cur[0] && !blt_x[0]) ||
                                    ((blt_mode[5:4] == 2'b11) && (blt_dst_cur[1:0] == 2'b00) && (blt_x[1:0] == 2'b00));
    wire  [2:0] dst_dw_rem_m1     = 3'd7 - blt_dst_cur[2:0];
    wire  [2:0] dst_span_m1_raw   = (blt_rem_m1 < {9'd0, dst_dw_rem_m1}) ? blt_rem_m1[2:0] : dst_dw_rem_m1;
    wire  [3:0] dst_span_bytes    = {1'b0, dst_span_m1_raw} + 4'd1;
    wire  [7:0] dst_span_be       = (8'hFF >> blt_dst_cur[2:0]) &
                                    (8'hFF << (3'd7 - (blt_dst_cur[2:0] + dst_span_m1_raw)));

    wire  [5:0] mono_bit_pos      = {blt_src_cur[2:0], blt_cpx[2:0]};
    wire  [5:0] mono_avail_px_m1  = 6'd63 - mono_bit_pos;
    wire  [2:0] mono_avail_b_m1   = blt_mode[6] ? 3'd7 :
                                    (blt_mode[5:4] == 2'b00) ? ((mono_avail_px_m1 >= 6'd7) ? 3'd7 : mono_avail_px_m1[2:0]) :
                                    (blt_mode[5:4] == 2'b01) ? ((mono_avail_px_m1 >= 6'd3) ? 3'd7 : {mono_avail_px_m1[1:0], 1'b1}) :
                                                               ((mono_avail_px_m1 >= 6'd1) ? 3'd7 : {mono_avail_px_m1[0], 2'b11});
    wire  [2:0] mono_span_m1      = (dst_span_m1_raw < mono_avail_b_m1) ? dst_span_m1_raw : mono_avail_b_m1;
    wire  [2:0] mono_end_lane     = blt_dst_cur[2:0] + mono_span_m1;
    wire  [3:0] mono_span_bytes   = {1'b0, mono_span_m1} + 4'd1;
    wire        mono_cache_hit    = mono_dw_valid && (mono_dw_addr == blt_src_cur[21:3]);
    wire [63:0] mono_shl          = mono_dw_data << mono_bit_pos;
    wire        _unused_mshl      = &{1'b0, mono_shl[55:0]};

    wire  [7:0] pat_mono_row      = mono_dw_data[{3'd0, (3'd7 - blt_y[2:0])}*8 +: 8];
    logic [7:0] pat_row_rot;
    always_comb begin
        for (int b = 0; b < 8; b++)
            pat_row_rot[7 - b] = pat_mono_row[~(blt_px[2:0] + b[2:0])];
    end
    wire  [7:0] mono_bits8        = blt_mode[6] ? pat_row_rot : mono_shl[63:56];

    logic [63:0] mono_wide_comb;
    logic  [7:0] mono_wide_be;
    always_comb begin
        for (int lane = 0; lane < 8; lane++) begin
            logic       in_sp;
            logic [2:0] rel_b;
            logic [2:0] p_off;
            logic       mb;
            logic [7:0] raw_b;
            in_sp = (lane[2:0] >= blt_dst_cur[2:0]) && (lane[2:0] <= mono_end_lane);
            rel_b = lane[2:0] - blt_dst_cur[2:0];
            unique case (blt_mode[5:4])
                2'b00:   p_off = rel_b;
                2'b01:   p_off = {1'b0, rel_b[2:1]};
                default: p_off = {2'b00, rel_b[2]};
            endcase
            mb    = mono_bits8[3'd7 - p_off];
            raw_b = mb ? blt_fg_byte(blt_mode[5:4], lane[1:0])
                       : blt_bg_byte(blt_mode[5:4], lane[1:0]);
            mono_wide_comb[(7 - lane)*8 +: 8] = blt_rop_inv_s ? (~raw_b) : raw_b;
            mono_wide_be[7 - lane]            = in_sp && (!blt_mode[3] || mb);
        end
    end

    wire  [2:0] blt_rd_lane     = (vr_st == VR_BLT_DRD) ? blt_dst_cur[2:0] : blt_src_cur[2:0];
    wire  [7:0] blt_vram_byte   = vram_rdata[{3'd0, (3'd7 - blt_rd_lane)}*8 +: 8];
    wire [31:0] blt_fg_lo32     = (blt_mode[5:4] == 2'b00) ? {4{gr1_r}} :
                                  (blt_mode[5:4] == 2'b01) ? {2{gr1_r, gr17_r}} :
                                                             {gr1_r, gr17_r, gr19_r, gr21_r};
    wire [31:0] blt_dwr_lo32    = blt_dwr_fg_wide ? (blt_fg_lo32 ^ {32{blt_rop_inv_s}}) : {4{blt_src_byte}};
    wire [63:0] blt_dwr_wdata   = blt_dwr_mono_wide ? blt_mono_wide_r : {2{blt_dwr_lo32}};
    wire [63:0] blt_wdata_mux   = (vr_st == VR_BLT_BWR) ? blt_b_wdata : blt_dwr_wdata;

    // Clean reset-free VRAM write-data register (CPU write vs BitBLT write)
    wire vram_wdata_cpu_ce = (vr_st == VR_IDLE) && mem_req && mem_we && !vram_busy;
    wire vram_wdata_blt_ce = ((vr_st == VR_BLT_DWR) && !vram_busy) || blt_bwr_fire;
    always_ff @(posedge clk_sys) begin
        if (vram_wdata_cpu_ce || vram_wdata_blt_ce)
            vram_wdata <= vram_wdata_blt_ce ? blt_wdata_mux : mem_wdata;
    end

    // -----------------------------------------------------------------------
    // Main Sequential Control (PCI Config, VGA I/O, BitBLT, VRAM Arbiter)
    // -----------------------------------------------------------------------
    always_ff @(posedge clk_sys) begin
        cpu_mem_ack_r    <= 1'b0;
        sr_byp           <= 1'b0;
        ar_byp           <= 1'b0;
        gr_byp           <= 1'b0;
        cr_byp           <= 1'b0;

        if (rst) begin
            pci_cmd         <= 16'h0000;
            bar0_hi         <= 10'h000; // Default PCI 0x0000_0000 (CPU 0xC000_0000)
            pci_iline       <= 8'h00;
            misc_out        <= 8'h67;
            seq_idx         <= 8'h00;
            gc_idx          <= 8'h00;
            crtc_idx        <= 8'h00;
            attr_idx        <= 8'h00;
            attr_ff         <= 1'b0;
            reg_clr_busy    <= 1'b1;
            reg_clr_idx     <= 6'd0;
            sr1_blank       <= 1'b0;
            sr6_unlocked    <= 1'b1;
            sr7_r           <= 8'h01;
            sr18_r          <= 3'd0;
            sr19_r          <= 6'd0;
            // 640x480x8bpp defaults for immediate sync generation
            cr1_r           <= 8'd79;   // 640 px wide
            cr7_r           <= 8'h12;   // bit 1 = 1 -> 0x1DF
            cr12_r          <= 8'h00;
            cr13_r          <= 8'h00;
            cr18_r          <= 8'hDF;   // 480 lines (0x1DF = 479)
            cr19_r          <= 8'd80;   // 640 bytes/line
            cr27_r          <= 5'd0;
            cr29_b7         <= 1'b0;
            gr9_r           <= 8'h00;
            gr10_r          <= 8'h00;
            gr11_dual       <= 1'b0;
            gr11_gran16k    <= 1'b0;
            dac_mask        <= 8'hFF;
            hidden_dac      <= 8'h00;
            hdac_unlock_cnt <= 3'd0;
            dac_widx        <= 8'h00;
            dac_ridx        <= 8'h00;
            dac_wcomp       <= 2'd0;
            dac_rcomp       <= 2'd0;
            cur_pal_bg      <= 18'h00000;
            cur_pal_fg      <= 18'h3FFFF;
            blt_rop_tt        <= 4'b0000;
            blt_busy          <= 1'b0;
            blt_dwr_step      <= 4'd1;
            blt_dwr_be        <= 8'h00;
            blt_dwr_fg_wide   <= 1'b0;
            blt_dwr_mono_wide <= 1'b0;
            blt_b_is_cpat     <= 1'b0;
            blt_b_is_rmw      <= 1'b0;
            blt_b_rmw_drd     <= 1'b0;
            blt_b_rmw_phase   <= 1'b0;
            blt_cpat_mask_r   <= 6'h00;
            cpat_row_valid    <= 1'b0;
            blt_eol_src       <= 1'b0;
            mono_dw_valid     <= 1'b0;
            cpu_pf_valid      <= 1'b0;
            cpu_pf_tag        <= 16'd0;
            cpu_pf_filling    <= 1'b0;
            cpu_pf_cnt        <= 3'd0;
            cpu_pf_q_valid    <= 1'b0;
            cpu_pf_q_dw       <= 3'd0;
            vr_st             <= VR_IDLE;
            vram_rd         <= 1'b0;
            vram_we         <= 1'b0;
            cur_refreshed_this_vbl <= 1'b0;
            cur_dirty       <= 1'b1;
        end else begin
            if (reg_clr_busy) begin
                if (reg_clr_idx == 6'd63) reg_clr_busy <= 1'b0;
                else                      reg_clr_idx  <= reg_clr_idx + 6'd1;
            end
            // 1. PCI Config Writes
            if (cfg_req && cfg_we) begin
                unique case (cfg_reg[7:2])
                    6'h01: begin
                        if (cfg_be[0]) pci_cmd[7:0]  <= cfg_wdata[7:0] & 8'h23;
                        if (cfg_be[1]) pci_cmd[15:8] <= 8'h00;
                    end
                    6'h04: begin
                        if (cfg_be[2]) bar0_hi[23:22] <= cfg_wdata[23:22];
                        if (cfg_be[3]) bar0_hi[31:24] <= cfg_wdata[31:24];
                    end
                    6'h0F: if (cfg_be[0]) pci_iline <= cfg_wdata[7:0];
                    default: ;
                endcase
            end

            // 2. Legacy VGA I/O Read Side Effects (0x3DA clears attr_ff; 0x3C6 x4 unlocks Hidden DAC; 0x3C9 advances DAC read)
            if (io_cs && !io_we) begin
                if (io_port == 16'h03BA || io_port == 16'h03DA) begin
                    attr_ff <= 1'b0;
                end
                if (io_port == 16'h03C6) begin
                    if (hdac_unlock_cnt < 3'd4) hdac_unlock_cnt <= hdac_unlock_cnt + 3'd1;
                    else                        hdac_unlock_cnt <= 3'd0;
                end else begin
                    hdac_unlock_cnt <= 3'd0;
                end
                if (io_port == 16'h03C9) begin
                    if (dac_rcomp == 2'd2) begin
                        dac_rcomp <= 2'd0;
                        dac_ridx  <= dac_ridx + 8'd1;
                    end else begin
                        dac_rcomp <= dac_rcomp + 2'd1;
                    end
                end
            end

            // 3. Legacy VGA I/O Writes
            if (io_cs && io_we) begin
                vga_last_wdata <= io_wdata;
                if (io_port != 16'h03C6) hdac_unlock_cnt <= 3'd0;

                unique case (io_port)
                    16'h03C0: begin
                        if (!attr_ff) attr_idx <= io_wdata;
                        else          ar_byp   <= 1'b1;
                        attr_ff <= ~attr_ff;
                    end
                    16'h03C2: misc_out <= io_wdata;
                    16'h03C4: seq_idx  <= io_wdata;
                    16'h03C5: begin
                        // Note Cirrus HW Cursor X/Y encoding: index[4:0] == 0x10 (X) or 0x11 (Y)
                        // carries the 3 LSBs in seq_idx[7:5]!
                        if (seq_idx[4:0] == 5'h10) begin
                            hwc_x_hi  <= io_wdata;
                            hwc_x_low <= seq_idx[7:5];
                        end else if (seq_idx[4:0] == 5'h11) begin
                            hwc_y_hi  <= io_wdata;
                            hwc_y_low <= seq_idx[7:5];
                        end else if (seq_idx[4:0] == 5'h12 || seq_idx[4:0] == 5'h13) begin
                            cur_dirty <= 1'b1;
                        end
                        if (seq_idx < 8'd32) begin
                            sr_byp <= 1'b1;
                            unique case (seq_idx[4:0])
                                5'd1:  sr1_blank    <= io_wdata[5];
                                5'd6:  sr6_unlocked <= (io_wdata == 8'h12);
                                5'd7:  sr7_r        <= io_wdata;
                                5'd18: sr18_r       <= io_wdata[2:0];
                                5'd19: sr19_r       <= io_wdata[5:0];
                                default: ;
                            endcase
                        end
                    end
                    16'h03C6: begin
                        if (hdac_unlock_cnt == 3'd4) begin
                            hidden_dac      <= io_wdata;
                            hdac_unlock_cnt <= 3'd0;
                        end else begin
                            dac_mask <= io_wdata;
                        end
                    end
                    16'h03C7: begin dac_ridx <= io_wdata; dac_rcomp <= 2'd0; end
                    16'h03C8: begin dac_widx <= io_wdata; dac_wcomp <= 2'd0; end
                    16'h03C9: begin
                        if (dac_wcomp == 2'd0) begin
                            dac_latch_r <= io_wdata[5:0];
                            dac_wcomp   <= 2'd1;
                        end else if (dac_wcomp == 2'd1) begin
                            dac_latch_g <= io_wdata[5:0];
                            dac_wcomp   <= 2'd2;
                        end else begin
                            dac_wcomp <= 2'd0;
                            dac_widx  <= dac_widx + 8'd1;
                            if (sr18_r[1]) begin
                                // Extra Hidden DAC palette for HW Cursor colors (0x00 = BG, 0x0F = FG)
                                if (dac_widx[3:0] == 4'h0) cur_pal_bg <= pal_wr_rgb18;
                                if (dac_widx[3:0] == 4'hF) cur_pal_fg <= pal_wr_rgb18;
                            end
                        end
                    end
                    16'h03CE: gc_idx <= io_wdata;
                    16'h03CF: begin
                        if (gc_idx < 8'd64) begin
                            gr_byp <= 1'b1;
                            unique case (gc_idx[5:0])
                                6'd0:  gr0_r  <= io_wdata;
                                6'd1:  gr1_r  <= io_wdata;
                                6'd9:  gr9_r  <= io_wdata;
                                6'd10: gr10_r <= io_wdata;
                                6'd11: begin gr11_dual <= io_wdata[0]; gr11_gran16k <= io_wdata[5]; end
                                6'd16: gr16_r <= io_wdata;
                                6'd17: gr17_r <= io_wdata;
                                6'd18: gr18_r <= io_wdata;
                                6'd19: gr19_r <= io_wdata;
                                6'd20: gr20_r <= io_wdata;
                                6'd21: gr21_r <= io_wdata;
                                6'd32: gr32_r <= io_wdata;
                                6'd33: gr33_r <= io_wdata[3:0];
                                6'd34: gr34_r <= io_wdata;
                                6'd35: gr35_r <= io_wdata[2:0];
                                6'd36: gr36_r <= io_wdata;
                                6'd37: gr37_r <= io_wdata[4:0];
                                6'd38: gr38_r <= io_wdata;
                                6'd39: gr39_r <= io_wdata[4:0];
                                6'd40: gr40_r <= io_wdata;
                                6'd41: gr41_r <= io_wdata;
                                6'd42: gr42_r <= io_wdata[5:0];
                                6'd44: gr44_r <= io_wdata;
                                6'd45: gr45_r <= io_wdata;
                                6'd46: gr46_r <= io_wdata[5:0];
                                6'd47: gr47_r <= io_wdata[2:0];
                                6'd48: gr48_r <= io_wdata;
                                6'd50: blt_rop_tt <= cirrus_rop_tt(io_wdata);
                                default: ;
                            endcase
                        end
                        if (gc_idx == 8'h31) begin
                            if (io_wdata[2] && vr_st == VR_IDLE) begin
                                blt_busy          <= 1'b0;
                                blt_dwr_step      <= 4'd1;
                                blt_dwr_be        <= 8'h00;
                                blt_dwr_fg_wide   <= 1'b0;
                                blt_dwr_mono_wide <= 1'b0;
                                blt_b_is_cpat     <= 1'b0;
                                blt_b_is_rmw      <= 1'b0;
                                cpat_row_valid    <= 1'b0;
                                blt_eol_src       <= 1'b0;
                                mono_dw_valid     <= 1'b0;
                            end else if (io_wdata[1] && !blt_busy) begin
                                blt_busy          <= 1'b1;
                                blt_dwr_step      <= 4'd1;
                                blt_dwr_be        <= 8'h00;
                                blt_dwr_fg_wide   <= 1'b0;
                                blt_dwr_mono_wide <= 1'b0;
                                blt_b_is_cpat     <= 1'b0;
                                blt_b_is_rmw      <= 1'b0;
                                cpat_row_valid    <= 1'b0;
                                blt_eol_src       <= 1'b0;
                                mono_dw_valid     <= 1'b0;
                                cpu_pf_valid      <= 1'b0;
                                cpu_pf_q_valid    <= 1'b0;
                                blt_x             <= 12'd0;
                                blt_y             <= 11'd0;
                                blt_row_dst       <= {gr42_r[5:0], gr41_r, gr40_r};
                                blt_row_src       <= {gr46_r[5:0], gr45_r, gr44_r};
                            end
                        end
                    end
                    16'h03B4, 16'h03D4: crtc_idx <= io_wdata;
                    16'h03B5, 16'h03D5: begin
                        if (crtc_idx < 8'd48) begin
                            cr_byp <= 1'b1;
                            unique case (crtc_idx[5:0])
                                6'd1:  cr1_r  <= io_wdata;
                                6'd7:  cr7_r  <= io_wdata;
                                6'd12: cr12_r <= io_wdata;
                                6'd13: cr13_r <= io_wdata;
                                6'd18: cr18_r <= io_wdata;
                                6'd19: cr19_r <= io_wdata;
                                6'd27: cr27_r  <= io_wdata[4:0];
                                6'd29: cr29_b7 <= io_wdata[7];
                                default: ;
                            endcase
                        end
                    end
                    default: ;
                endcase
            end

            // Track VBlank cursor pattern refresh
            if (!vblank_sys) begin
                cur_refreshed_this_vbl <= 1'b0;
            end

            // 4. VRAM Memory Arbiter FSM
            begin
            logic        blt_adv_en;
            logic [11:0] blt_adv_step;
            blt_adv_en   = 1'b0;
            blt_adv_step = 12'd1;

            unique case (vr_st)
                VR_IDLE: begin
                    vram_rd <= 1'b0;
                    vram_we <= 1'b0;

                    if (cpu_pf_fast_hit) begin
                        cpu_pf_q_dw <= mem_offset[5:3] + 3'd1;
                    end else if (cpu_pf_tag_hit) begin
                        cpu_pf_q_valid <= 1'b1;
                        cpu_pf_q_dw    <= mem_offset[5:3];
                    end else if (mem_req && !vram_busy) begin
                        logic [21:0] eff_off;
                        eff_off = translate_vram_offset(mem_is_legacy, mem_offset);
                        if (mem_we) begin
                            if (eff_off[21:14] == 8'h7F) cur_dirty <= 1'b1;
                            mono_dw_valid  <= 1'b0;
                            cpat_row_valid <= 1'b0;
                            cpu_pf_valid   <= 1'b0;
                            cpu_pf_q_valid <= 1'b0;
                            vram_burstcnt  <= 8'd1;
                            vram_word_addr <= eff_off[21:3];
                            vram_be        <= mem_be;
                            vram_we        <= 1'b1;
                            cpu_mem_ack_r  <= 1'b1;
                            vr_st          <= VR_WR_WAIT;
                        end else if (!mem_is_legacy && !blt_busy) begin
                            vram_rd        <= 1'b1;
                            vram_burstcnt  <= 8'd8;
                            vram_word_addr <= {eff_off[21:6], 3'b000};
                            vram_be        <= 8'hFF;
                            cpu_pf_filling <= 1'b1;
                            cpu_pf_valid   <= 1'b0;
                            cpu_pf_q_valid <= 1'b0;
                            cpu_pf_tag     <= eff_off[21:6];
                            cpu_pf_cnt     <= 3'd0;
                            vr_st          <= VR_CPU_WAIT;
                        end else begin
                            vram_rd        <= 1'b1;
                            vram_burstcnt  <= 8'd1;
                            vram_word_addr <= eff_off[21:3];
                            vram_be        <= mem_be;
                            cpu_pf_filling <= 1'b0;
                            cpu_pf_q_valid <= 1'b0;
                            vr_st          <= VR_CPU_WAIT;
                        end
                    end else if ((cur_dirty || (vblank_sys && !cur_refreshed_this_vbl)) && hwc_en && !vram_busy) begin
                        if (vblank_sys) cur_refreshed_this_vbl <= 1'b1;
                        cur_dirty  <= 1'b0;
                        cur_dw_cnt <= 7'd0;
                        vr_st      <= VR_CUR_NEXT;
                    end else if (blt_busy && !blt_mode[2] && !vram_busy) begin
                        logic can_span_solid;
                        can_span_solid = !blt_mode[0] && (blt_mode[5:4] != 2'b10) && blt_pix_aligned;
                        cpu_pf_valid      <= 1'b0;
                        cpu_pf_q_valid    <= 1'b0;
                        blt_dwr_step      <= 4'd1;
                        blt_dwr_be        <= (8'h80 >> blt_dst_cur[2:0]);
                        blt_dwr_fg_wide   <= 1'b0;
                        blt_dwr_mono_wide <= 1'b0;
                        blt_b_is_cpat     <= 1'b0;
                        blt_b_is_rmw      <= 1'b0;

                        if (blt_rop_const) begin
                            blt_src_byte <= blt_rop_tt[0] ? 8'hFF : 8'h00;
                            if (!blt_mode[0]) begin
                                blt_dwr_step <= dst_span_bytes;
                                blt_dwr_be   <= dst_span_be;
                            end
                            vr_st <= VR_BLT_DWR;
                        end else if (blt_can_burst_d || blt_can_burst_s || blt_can_burst_cpat || blt_can_burst_rmw) begin
                            blt_b_rd_cnt      <= 7'd0;
                            blt_b_src_dws     <= blt_can_burst_cpat ? blt_cpat_dws : blt_s_dws_calc;
                            blt_b_dst_dws     <= blt_d_dws_calc;
                            blt_b_dst_idx     <= 7'd0;
                            blt_b_dst_w0      <= blt_d_lo[21:3];
                            blt_b_chunk_bytes <= {3'd0, blt_chunk_m1} + 12'd1;
                            blt_b_first_be    <= 8'hFF >> blt_d_lo[2:0];
                            blt_b_last_be     <= 8'hFF << (3'd7 - blt_d_hi_lo3);
                            blt_b_shift       <= blt_s_lo3_eff - blt_d_lo[2:0];
                            blt_b_s_ge_d      <= (blt_s_lo3_eff >= blt_d_lo[2:0]);
                            blt_b_inv         <= blt_can_burst_d ? (blt_rop_tt == 4'b0101) : blt_rop_inv_s;
                            blt_b_is_cpat     <= blt_can_burst_cpat;
                            blt_cpat_mask_r   <= blt_cpat_mask_comb;
                            blt_b_is_rmw      <= blt_can_burst_rmw;
                            blt_b_rmw_drd     <= 1'b0;
                            blt_b_rmw_phase   <= 1'b0;
                            if (blt_can_burst_cpat && cpat_row_valid) begin
                                blt_buf_cur_idx <= blt_cpat_start_dw;
                                vr_st           <= VR_BLT_BPREP1;
                            end else begin
                                vram_rd        <= 1'b1;
                                vram_burstcnt  <= {1'b0, (blt_can_burst_cpat ? blt_cpat_dws : blt_s_dws_calc)};
                                vram_word_addr <= blt_can_burst_cpat ? blt_cpat_waddr : blt_s_lo[21:3];
                                vram_be        <= 8'hFF;
                                vr_st          <= VR_BLT_BRD;
                            end
                        end else if (blt_mode[7] && blt_fg_eq_bg && !blt_mode[3]) begin
                            if (blt_rop_s_only) begin
                                blt_src_byte <= blt_rop_inv_s ? (~sh_blt_fg) : sh_blt_fg;
                                if (can_span_solid) begin
                                    blt_dwr_step    <= dst_span_bytes;
                                    blt_dwr_be      <= dst_span_be;
                                    blt_dwr_fg_wide <= 1'b1;
                                end
                                vr_st <= VR_BLT_DWR;
                            end else begin
                                blt_src_byte   <= sh_blt_fg;
                                vram_rd        <= 1'b1;
                                vram_burstcnt  <= 8'd1;
                                vram_word_addr <= blt_dst_cur[21:3];
                                vram_be        <= 8'hFF;
                                vr_st          <= VR_BLT_DRD;
                            end
                        end else if (blt_mode[7] && mono_cache_hit) begin
                            logic       mbit, skip_px;
                            logic [7:0] exp_b;
                            mbit    = mono_bits8[7];
                            skip_px = blt_mode[3] && !mbit;
                            exp_b   = mbit ? sh_blt_fg : sh_blt_bg;

                            if (blt_rop_s_only && can_span_solid) begin
                                if (mono_wide_be == 8'h00) begin
                                    blt_adv_en   = 1'b1;
                                    blt_adv_step = {8'd0, mono_span_bytes};
                                    if (({1'b0, blt_x} + {9'd0, mono_span_bytes}) > {1'b0, blt_w_m1})
                                        vr_st <= VR_WR_WAIT;
                                end else begin
                                    blt_mono_wide_r   <= mono_wide_comb;
                                    blt_dwr_step      <= mono_span_bytes;
                                    blt_dwr_be        <= mono_wide_be;
                                    blt_dwr_mono_wide <= 1'b1;
                                    vr_st             <= VR_BLT_DWR;
                                end
                            end else if (skip_px) begin
                                blt_adv_en   = 1'b1;
                                blt_adv_step = 12'd1;
                                vr_st        <= VR_WR_WAIT;
                            end else if (blt_rop_s_only) begin
                                blt_src_byte <= blt_rop_inv_s ? (~exp_b) : exp_b;
                                vr_st        <= VR_BLT_DWR;
                            end else begin
                                blt_src_byte   <= exp_b;
                                vram_rd        <= 1'b1;
                                vram_burstcnt  <= 8'd1;
                                vram_word_addr <= blt_dst_cur[21:3];
                                vram_be        <= 8'hFF;
                                vr_st          <= VR_BLT_DRD;
                            end
                        end else begin
                            vram_rd        <= 1'b1;
                            vram_burstcnt  <= 8'd1;
                            vram_word_addr <= blt_src_cur[21:3];
                            vram_be        <= 8'hFF;
                            vr_st          <= VR_BLT_SRD;
                        end
                    end else if (blt_busy && blt_mode[2]) begin
                        blt_busy          <= 1'b0;
                        blt_dwr_step      <= 4'd1;
                        blt_dwr_be        <= 8'h00;
                        blt_dwr_fg_wide   <= 1'b0;
                        blt_dwr_mono_wide <= 1'b0;
                        blt_b_is_cpat     <= 1'b0;
                        blt_b_is_rmw      <= 1'b0;
                        cpat_row_valid    <= 1'b0;
                    end
                end

                VR_CPU_WAIT: begin
                    if (!vram_busy) vram_rd <= 1'b0;
                    if (vram_rvalid) begin
                        if (cpu_pf_filling) begin
                            if (cpu_pf_cnt == 3'd7) begin
                                vram_rd        <= 1'b0;
                                cpu_pf_filling <= 1'b0;
                                cpu_pf_valid   <= 1'b1;
                                cpu_pf_q_valid <= 1'b1;
                                cpu_pf_q_dw    <= 3'd0;
                                vr_st          <= VR_IDLE;
                            end else begin
                                cpu_pf_cnt <= cpu_pf_cnt + 3'd1;
                            end
                        end else begin
                            vram_rd <= 1'b0;
                            vr_st   <= VR_IDLE;
                        end
                    end
                end

                VR_CUR_WAIT: begin
                    if (!vram_busy) vram_rd <= 1'b0;
                    if (vram_rvalid) begin
                        if (cur_dw_cnt == (hwc_64x64 ? 7'd127 : 7'd31)) begin
                            vram_rd <= 1'b0;
                            vr_st   <= VR_IDLE;
                        end else if (cur_dw_cnt == 7'd63) begin
                            cur_dw_cnt <= 7'd64;
                            vram_rd    <= 1'b0;
                            vr_st      <= VR_CUR_NEXT;
                        end else begin
                            cur_dw_cnt <= cur_dw_cnt + 7'd1;
                        end
                    end
                end

                VR_CUR_NEXT: begin
                    if (!vram_busy) begin
                        vram_rd        <= 1'b1;
                        vram_burstcnt  <= (cur_dw_cnt[6] || hwc_64x64) ? 8'd64 : 8'd32;
                        vram_word_addr <= {hwc_vram_base[21:10], (hwc_vram_base[9] | cur_dw_cnt[6]), hwc_vram_base[8:3]};
                        vram_be        <= 8'hFF;
                        vr_st          <= VR_CUR_WAIT;
                    end
                end

                VR_BLT_SRD: begin
                    if (!vram_busy) vram_rd <= 1'b0;
                    if (vram_rvalid) begin
                        logic [7:0] exp_b;
                        logic       mono_bit, skip_px;
                        vram_rd <= 1'b0;
                        if (blt_mode[7]) begin
                            mono_dw_valid <= 1'b1;
                            mono_dw_addr  <= vram_word_addr;
                            mono_dw_data  <= vram_rdata;
                            mono_bit = blt_mode[6] ? blt_vram_byte[~blt_px[2:0]] : blt_vram_byte[~blt_cpx[2:0]];
                            skip_px  = blt_mode[3] && !mono_bit;
                            exp_b    = mono_bit ? sh_blt_fg : sh_blt_bg;
                        end else begin
                            skip_px  = 1'b0;
                            exp_b    = blt_vram_byte;
                        end

                        if (blt_mode[7] && blt_rop_s_only && !blt_mode[0] &&
                            (blt_mode[5:4] != 2'b10) && blt_pix_aligned) begin
                            vr_st <= VR_IDLE;
                        end else if (skip_px) begin
                            blt_adv_en   = 1'b1;
                            blt_adv_step = 12'd1;
                            vr_st        <= VR_WR_WAIT;
                        end else if (blt_rop_s_only) begin
                            blt_src_byte <= blt_rop_inv_s ? (~exp_b) : exp_b;
                            vr_st        <= VR_BLT_DWR;
                        end else begin
                            blt_src_byte   <= exp_b;
                            vram_rd        <= 1'b1;
                            vram_burstcnt  <= 8'd1;
                            vram_word_addr <= blt_dst_cur[21:3];
                            vram_be        <= 8'hFF;
                            vr_st          <= VR_BLT_DRD;
                        end
                    end
                end

                VR_BLT_DRD: begin
                    if (!vram_busy) vram_rd <= 1'b0;
                    if (vram_rvalid) begin
                        vram_rd      <= 1'b0;
                        blt_src_byte <= eval_rop_tt(blt_rop_tt, blt_src_byte, blt_vram_byte);
                        vr_st        <= VR_BLT_DWR;
                    end
                end

                VR_BLT_DWR: begin
                    if (!vram_busy) begin
                        if (blt_dst_cur[21:3] == mono_dw_addr)
                            mono_dw_valid <= 1'b0;
                        vram_we           <= 1'b1;
                        vram_burstcnt     <= 8'd1;
                        vram_word_addr    <= blt_dst_cur[21:3];
                        vram_be           <= blt_dwr_be;
                        blt_adv_step      = {8'd0, blt_dwr_step};
                        blt_dwr_step      <= 4'd1;
                        blt_dwr_fg_wide   <= 1'b0;
                        blt_dwr_mono_wide <= 1'b0;
                        blt_adv_en        = 1'b1;
                        vr_st             <= VR_WR_WAIT;
                    end
                end

                VR_BLT_BRD: begin
                    if (!vram_busy) vram_rd <= 1'b0;
                    if (vram_rvalid) begin
                        if ((blt_b_rd_cnt + 7'd1) >= (blt_b_rmw_drd ? blt_b_dst_dws : blt_b_src_dws)) begin
                            if (blt_b_is_rmw && !blt_b_rmw_drd) begin
                                blt_b_rmw_drd  <= 1'b1;
                                blt_b_rd_cnt   <= 7'd0;
                                vram_rd        <= 1'b1;
                                vram_burstcnt  <= {1'b0, blt_b_dst_dws};
                                vram_word_addr <= blt_b_dst_w0;
                                vram_be        <= 8'hFF;
                            end else begin
                                vram_rd         <= 1'b0;
                                blt_buf_cur_idx <= blt_b_is_cpat ? blt_cpat_start_dw : 6'd0;
                                blt_b_rmw_phase <= 1'b0;
                                if (blt_b_is_cpat)
                                    cpat_row_valid <= 1'b1;
                                vr_st           <= VR_BLT_BPREP1;
                            end
                        end else begin
                            blt_b_rd_cnt <= blt_b_rd_cnt + 7'd1;
                        end
                    end
                end

                VR_BLT_BPREP1: begin
                    if (blt_b_s_ge_d) begin
                        vr_st <= VR_BLT_BPREP2;
                    end else begin
                        blt_b_dst_idx   <= 7'd0;
                        blt_b_rmw_phase <= 1'b0;
                        vr_st           <= VR_BLT_BWR;
                    end
                end

                VR_BLT_BPREP2: begin
                    blt_b_prev_dw   <= blt_buf_q;
                    blt_buf_cur_idx <= blt_buf_next_i;
                    blt_b_dst_idx   <= 7'd0;
                    blt_b_rmw_phase <= 1'b0;
                    vr_st           <= VR_BLT_BWR;
                end

                VR_BLT_BWR: begin
                    if (blt_b_is_rmw && !blt_b_rmw_phase && (blt_b_dst_idx < blt_b_dst_dws)) begin
                        blt_rmw_src_dw  <= blt_b_shifted;
                        blt_b_prev_dw   <= blt_buf_q;
                        blt_buf_cur_idx <= blt_buf_cur_idx + 6'd1;
                        blt_b_rmw_phase <= 1'b1;
                    end else if (!vram_we || !vram_busy) begin
                        if (blt_b_dst_idx < blt_b_dst_dws) begin
                            vram_we         <= 1'b1;
                            vram_burstcnt   <= 8'd1;
                            vram_word_addr  <= blt_b_dst_w0 + {12'd0, blt_b_dst_idx};
                            vram_be         <= blt_b_cur_be;
                            if (!blt_b_is_rmw) begin
                                blt_b_prev_dw   <= blt_buf_q;
                                blt_buf_cur_idx <= blt_buf_next_i;
                            end
                            blt_b_rmw_phase <= 1'b0;
                            blt_b_dst_idx   <= blt_b_dst_idx + 7'd1;
                        end else begin
                            vram_we       <= 1'b0;
                            blt_b_is_cpat <= 1'b0;
                            blt_b_is_rmw  <= 1'b0;
                            blt_adv_en    = 1'b1;
                            blt_adv_step  = blt_b_chunk_bytes;
                            vr_st         <= VR_WR_WAIT;
                        end
                    end
                end

                VR_WR_WAIT: begin
                    if (blt_eol_src) begin
                        blt_row_src <= blt_row_next;
                        blt_eol_src <= 1'b0;
                    end
                    if (!vram_busy) begin
                        vram_we <= 1'b0;
                        if (!blt_eol_src) vr_st <= VR_IDLE;
                    end
                end

                default: vr_st <= VR_IDLE;
            endcase

            // Single shared BitBLT X/Y cursor advance (blt_row_src steps 1 cycle later in VR_WR_WAIT)
            if (blt_adv_en) begin
                logic [12:0] blt_x_next;
                blt_x_next = {1'b0, blt_x} + {1'b0, blt_adv_step};
                if (blt_x_next > {1'b0, blt_w_m1}) begin
                    blt_x          <= 12'd0;
                    cpat_row_valid <= 1'b0;
                    if (blt_y >= blt_h_m1) begin
                        blt_busy <= 1'b0;
                    end else begin
                        blt_y       <= blt_y + 11'd1;
                        blt_row_dst <= blt_row_next;
                        blt_eol_src <= 1'b1;
                    end
                end else begin
                    blt_x <= blt_x_next[11:0];
                end
            end
            end
        end
    end

    // -----------------------------------------------------------------------
    // 4b. Direct 100 MHz clk_ddr Scanline Prefetch DMA -> Dual-Clock line_buf
    // -----------------------------------------------------------------------
    logic        rst_sys_r, sys_blank_r;
    logic [10:0] sys_w_r, sys_h_r;
    (* syn_encoding = "user" *)
    logic  [2:0] sys_bpp_r;
    logic [21:0] sys_fb_start_r;
    logic [12:0] sys_pitch_r;
    always_ff @(posedge clk_sys) begin
        rst_sys_r <= rst;
        if (rst) begin
            sys_w_r        <= 11'd640;
            sys_h_r        <= 11'd480;
            sys_bpp_r      <= 3'd0;
            sys_blank_r    <= 1'b1;
            sys_fb_start_r <= 22'd0;
            sys_pitch_r    <= 13'd640;
        end else begin
            sys_w_r        <= active_width;
            sys_h_r        <= active_height;
            sys_bpp_r      <= bpp_mode;
            sys_blank_r    <= sr1_blank | ~pci_mem_en;
            sys_fb_start_r <= fb_start_byte;
            sys_pitch_r    <= line_pitch_bytes;
        end
    end

    logic [10:0] vid_req_y;
    logic        vid_req_half;
    logic        vid_req_tog;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [21:0] fb_ddr_meta;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [12:0] pitch_ddr_meta;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [10:0] w_ddr_meta;
    (* syn_encoding = "user", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic  [2:0] bpp_ddr_meta;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic        scan_tog_ddr_meta, scan_half_ddr_meta;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [10:0] scan_y_ddr_meta;

    logic [21:0] fb_ddr_sync, fb_ddr_prev, ddr_fb_start;
    logic [12:0] pitch_ddr_sync, pitch_ddr_prev, ddr_pitch;
    logic [10:0] w_ddr_sync, w_ddr_prev, ddr_w;
    (* syn_encoding = "user" *)
    logic  [2:0] bpp_ddr_sync, bpp_ddr_prev, ddr_bpp;

    logic        scan_tog_ddr_sync, scan_tog_ddr_d1, scan_tog_ddr_prev;
    logic        scan_half_ddr_sync;
    logic [10:0] scan_y_ddr_sync;

    typedef enum logic [1:0] {
        SCAN_IDLE = 2'd0,
        SCAN_NEXT = 2'd1,
        SCAN_WAIT = 2'd2
    } scan_st_t;

    scan_st_t    scan_st;
    logic        scan_pend_req, scan_pend_half;
    logic [10:0] scan_pend_y;
    logic        scan_buf_sel;
    logic  [8:0] scan_dw_cnt;
    logic  [9:0] scan_dw_total;
    logic [18:0] scan_next_waddr;
    logic  [7:0] scan_chunk_rem;

    wire  [9:0] scan_dw_cnt_p1  = {1'b0, scan_dw_cnt} + 10'd1;
    wire        scan_ddr_we_now = !rst_ddr && (scan_st == SCAN_WAIT) && scan_ddr_rvalid;

    always_ff @(posedge clk_ddr) begin
        if (scan_ddr_we_now)
            line_buf[{scan_buf_sel, scan_dw_cnt}] <= scan_ddr_rdata;
    end

    always_ff @(posedge clk_ddr) begin
        fb_ddr_meta        <= sys_fb_start_r;
        pitch_ddr_meta     <= sys_pitch_r;
        w_ddr_meta         <= sys_w_r;
        bpp_ddr_meta       <= sys_bpp_r;

        fb_ddr_sync        <= fb_ddr_meta;
        pitch_ddr_sync     <= pitch_ddr_meta;
        w_ddr_sync         <= w_ddr_meta;
        bpp_ddr_sync       <= bpp_ddr_meta;

        fb_ddr_prev        <= fb_ddr_sync;
        pitch_ddr_prev     <= pitch_ddr_sync;
        w_ddr_prev         <= w_ddr_sync;
        bpp_ddr_prev       <= bpp_ddr_sync;

        scan_tog_ddr_meta  <= vid_req_tog;
        scan_tog_ddr_sync  <= scan_tog_ddr_meta;
        scan_tog_ddr_d1    <= scan_tog_ddr_sync;

        scan_y_ddr_meta    <= vid_req_y;
        scan_y_ddr_sync    <= scan_y_ddr_meta;
        scan_half_ddr_meta <= vid_req_half;
        scan_half_ddr_sync <= scan_half_ddr_meta;

        if (rst_ddr) begin
            ddr_fb_start      <= 22'd0;
            ddr_pitch         <= 13'd640;
            ddr_w             <= 11'd640;
            ddr_bpp           <= 3'd0;
            scan_tog_ddr_prev <= scan_tog_ddr_d1;
            scan_pend_req     <= 1'b0;
            scan_pend_half    <= 1'b0;
            scan_pend_y       <= 11'd0;
            scan_st           <= SCAN_IDLE;
            scan_ddr_rd       <= 1'b0;
            scan_ddr_burstcnt <= 8'd1;
            scan_ddr_waddr    <= 19'd0;
            scan_buf_sel      <= 1'b0;
            scan_dw_cnt       <= 9'd0;
            scan_dw_total     <= 10'd80;
            scan_next_waddr   <= 19'd0;
            scan_chunk_rem    <= 8'd0;
        end else begin
            if ({fb_ddr_sync, pitch_ddr_sync, w_ddr_sync, bpp_ddr_sync} ==
                {fb_ddr_prev, pitch_ddr_prev, w_ddr_prev, bpp_ddr_prev}) begin
                ddr_fb_start <= fb_ddr_sync;
                ddr_pitch    <= pitch_ddr_sync;
                ddr_w        <= w_ddr_sync;
                ddr_bpp      <= bpp_ddr_sync;
            end

            if (scan_tog_ddr_d1 != scan_tog_ddr_prev) begin
                scan_tog_ddr_prev <= scan_tog_ddr_d1;
                scan_pend_req     <= 1'b1;
                scan_pend_y       <= scan_y_ddr_sync;
                scan_pend_half    <= scan_half_ddr_sync;
            end

            unique case (scan_st)
                SCAN_IDLE: begin
                    scan_ddr_rd <= 1'b0;
                    if (scan_pend_req) begin
                        logic [21:0] line_byte_addr;
                        logic  [7:0] w_dw;
                        logic  [9:0] tot_dw;
                        line_byte_addr = ddr_fb_start + (22'(scan_pend_y) * 22'(ddr_pitch));
                        w_dw = ddr_w[10:3];
                        unique case (ddr_bpp)
                            3'd1, 3'd2: tot_dw = {1'b0, w_dw, 1'b0};
                            3'd3:       tot_dw = {1'b0, w_dw, 1'b0} + {2'b00, w_dw};
                            3'd4:       tot_dw = {w_dw, 2'b00};
                            default:    tot_dw = {2'b00, w_dw};
                        endcase
                        if (scan_tog_ddr_d1 == scan_tog_ddr_prev)
                            scan_pend_req <= 1'b0;
                        scan_dw_cnt <= 9'd0;
                        if (tot_dw > 10'd512) begin
                            scan_buf_sel    <= scan_pend_half;
                            scan_dw_total   <= scan_pend_half ? (tot_dw - 10'd512) : 10'd512;
                            scan_next_waddr <= scan_pend_half ? (line_byte_addr[21:3] + 19'd512) : line_byte_addr[21:3];
                        end else begin
                            scan_buf_sel    <= scan_pend_y[0];
                            scan_dw_total   <= (tot_dw == 10'd0) ? 10'd80 : tot_dw;
                            scan_next_waddr <= line_byte_addr[21:3];
                        end
                        scan_st <= SCAN_NEXT;
                    end
                end

                SCAN_NEXT: begin
                    logic [9:0] rem_dw;
                    logic [7:0] chunk_dw;
                    rem_dw   = scan_dw_total - {1'b0, scan_dw_cnt};
                    chunk_dw = (rem_dw > 10'd64) ? 8'd64 : rem_dw[7:0];
                    scan_chunk_rem    <= chunk_dw;
                    scan_next_waddr   <= scan_next_waddr + {11'd0, chunk_dw};
                    scan_ddr_rd       <= 1'b1;
                    scan_ddr_burstcnt <= chunk_dw;
                    scan_ddr_waddr    <= scan_next_waddr;
                    scan_st           <= SCAN_WAIT;
                end

                SCAN_WAIT: begin
                    if (!scan_ddr_busy) scan_ddr_rd <= 1'b0;
                    if (scan_ddr_rvalid) begin
                        if (scan_dw_cnt_p1 >= scan_dw_total) begin
                            scan_ddr_rd <= 1'b0;
                            scan_st     <= SCAN_IDLE;
                        end else if (scan_chunk_rem <= 8'd1) begin
                            scan_dw_cnt <= scan_dw_cnt_p1[8:0];
                            scan_ddr_rd <= 1'b0;
                            scan_st     <= SCAN_NEXT;
                        end else begin
                            scan_dw_cnt    <= scan_dw_cnt_p1[8:0];
                            scan_chunk_rem <= scan_chunk_rem - 8'd1;
                        end
                    end
                end

                default: scan_st <= SCAN_IDLE;
            endcase
        end
    end

    // -----------------------------------------------------------------------
    // 5. Pixel Clock Scanout & Hardware Cursor Compositor (clk_vid = 75 MHz)
    // -----------------------------------------------------------------------
    // Adaptive CE_PIXEL divider & VESA blanking totals from 75 MHz clk_vid:
    //   <= 640px   -> /3 = 25.0 MHz (794 x 525   -> 640x480   @ 59.97 Hz)
    //   641..800   -> /2 = 37.5 MHz (960 x 651   -> 800x600   @ 60.00 Hz)
    //   801..1024  -> /1 = 75.0 MHz (1264 x 989  -> 1024x768  @ 60.00 Hz)
    //   >  1024px  -> /1 = 75.0 MHz (1400 x 1048 -> 1280x1024 @ 51.12 Hz)

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic        rst_vid_meta;
    logic        rst_vid_sync;
    always_ff @(posedge clk_vid) begin
        rst_vid_meta <= rst_sys_r;
        rst_vid_sync <= rst_vid_meta;
    end

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [10:0] w_vid_meta, h_vid_meta;
    (* syn_encoding = "user", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic  [2:0] bpp_vid_meta;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic        blank_vid_meta;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic        hwc_en_vid_meta, hwc_64_vid_meta;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [10:0] cur_x_vid_meta, cur_y_vid_meta;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [17:0] cur_bg_vid_meta, cur_fg_vid_meta;

    logic [10:0] w_vid_sync, h_vid_sync, w_vid_prev, h_vid_prev, w_vid_pend, h_vid_pend;
    (* syn_encoding = "user" *)
    logic  [2:0] bpp_vid_sync, bpp_vid_prev, bpp_vid_pend;
    logic [10:0] w_vid, h_vid;
    (* syn_encoding = "user" *)
    logic  [2:0] bpp_vid;
    logic        blank_screen_vid;
    logic        hwc_en_vid, hwc_64_vid;
    logic [10:0] cur_x_vid, cur_y_vid;
    logic [17:0] cur_bg_vid, cur_fg_vid;

    always_ff @(posedge clk_vid) begin
        w_vid_meta       <= sys_w_r;
        h_vid_meta       <= sys_h_r;
        bpp_vid_meta     <= sys_bpp_r;
        blank_vid_meta   <= sys_blank_r;

        w_vid_sync       <= w_vid_meta;
        h_vid_sync       <= h_vid_meta;
        bpp_vid_sync     <= bpp_vid_meta;
        blank_screen_vid <= blank_vid_meta;

        w_vid_prev       <= w_vid_sync;
        h_vid_prev       <= h_vid_sync;
        bpp_vid_prev     <= bpp_vid_sync;

        if (rst_vid_sync) begin
            w_vid_pend   <= 11'd640;
            h_vid_pend   <= 11'd480;
            bpp_vid_pend <= 3'd0;
        end else if ({w_vid_sync, h_vid_sync, bpp_vid_sync} == {w_vid_prev, h_vid_prev, bpp_vid_prev}) begin
            w_vid_pend   <= w_vid_sync;
            h_vid_pend   <= h_vid_sync;
            bpp_vid_pend <= bpp_vid_sync;
        end

        hwc_en_vid_meta  <= hwc_en;
        hwc_64_vid_meta  <= hwc_64x64;
        cur_x_vid_meta   <= cursor_x;
        cur_y_vid_meta   <= cursor_y;
        cur_bg_vid_meta  <= cur_pal_bg;
        cur_fg_vid_meta  <= cur_pal_fg;

        hwc_en_vid       <= hwc_en_vid_meta;
        hwc_64_vid       <= hwc_64_vid_meta;
        cur_x_vid        <= cur_x_vid_meta;
        cur_y_vid        <= cur_y_vid_meta;
        cur_bg_vid       <= cur_bg_vid_meta;
        cur_fg_vid       <= cur_fg_vid_meta;
    end

    logic [1:0]  pdiv;
    logic [11:0] hx, vy;
    wire         vid_is_640    = (w_vid <= 11'd640);
    wire         vid_is_800    = !vid_is_640 && (w_vid <= 11'd800);
    wire         vid_is_1024   = !vid_is_640 && !vid_is_800 && (w_vid <= 11'd1024);
    wire [1:0]   pix_div_max   = vid_is_640 ? 2'd2 : (vid_is_800 ? 2'd1 : 2'd0);
    wire         ce_step       = (pdiv >= pix_div_max);
    wire [7:0]   hx_blank_m1   = vid_is_640  ? 8'd153 :
                                 vid_is_800  ? 8'd159 :
                                 vid_is_1024 ? 8'd239 : 8'd119;
    wire [7:0]   vy_blank_m1   = vid_is_640  ? 8'd44  :
                                 vid_is_800  ? 8'd50  :
                                 vid_is_1024 ? 8'd220 : 8'd23;
    wire         vid_wide_line = (bpp_vid == 3'd4) && (w_vid > 11'd1024);

    // Relative-offset differences replace 6x12b adders & 10x12b comparators on clk_vid
    wire [12:0] hx_over     = {1'b0, hx} - {2'b00, w_vid};
    wire [12:0] vy_over     = {1'b0, vy} - {2'b00, h_vid};
    wire        hx_active   = hx_over[12];
    wire        vy_active   = vy_over[12];
    wire        hx_end_line = !hx_over[12] && ((|hx_over[11:8]) || (hx_over[7:0] >= hx_blank_m1));
    wire        vy_end_frm  = !vy_over[12] && ((|vy_over[11:8]) || (vy_over[7:0] >= vy_blank_m1));

    // Dual-port read of line_buf, pal_ram, and cur_buf on clk_vid (ce_step-locked 3-stage pipeline)
    logic [63:0] vid_dw_q;
    logic [17:0] vid_pal_q;
    logic [63:0] vid_cur_p0_q, vid_cur_p1_q;

    // Stage 0: Compute byte offset along current line `hx` (shift-only: 8/15/16/32bpp)
    wire [12:0] pix_byte_off = (bpp_vid == 3'd4) ? {hx[10:0], 2'b00} :
                               (bpp_vid == 3'd1 || bpp_vid == 3'd2) ? {1'b0, hx[10:0], 1'b0} :
                               {1'b0, hx};

    wire [11:0] cur_dx_full  = hx - {1'b0, cur_x_vid};
    wire [11:0] cur_dy_full  = vy - {1'b0, cur_y_vid};
    wire  [5:0] cur_dx_s0    = cur_dx_full[5:0];
    wire  [5:0] cur_dy_s0    = cur_dy_full[5:0];
    wire        cur_x_in_s0  = (cur_dx_full[11:6] == 6'd0) && (hwc_64_vid || !cur_dx_full[5]);
    wire        cur_y_in_s0  = (cur_dy_full[11:6] == 6'd0) && (hwc_64_vid || !cur_dy_full[5]);
    wire  [5:0] cur_raddr_s0 = hwc_64_vid ? cur_dy_s0 : {2'b00, cur_dy_s0[4:1]};

    wire        line_buf_hi  = vid_wide_line ? pix_byte_off[12] : vy[0];

    always_ff @(posedge clk_vid) begin
        if (ce_step) begin
            vid_dw_q     <= line_buf[{line_buf_hi, pix_byte_off[11:3]}];
            vid_cur_p0_q <= cur_buf_p0[cur_raddr_s0];
            vid_cur_p1_q <= cur_buf_p1[cur_raddr_s0];
        end
    end

    // Stage 1 pipeline registers (aligned with vid_dw_q / vid_cur_p*_q)
    logic [2:0] pix_off_s1;
    logic       de_s1, hs_s1, vs_s1;
    logic       cur_hit_s1, cur_dy0_s1;
    logic [5:0] cur_dx_s1;

    // Shared hierarchical 64b -> 32b -> 16b -> 8b pixel extractor (replaces 4 parallel muxes)
    wire [31:0] pix_w32  = pix_off_s1[2] ? vid_dw_q[31:0] : vid_dw_q[63:32];
    wire [15:0] pix_w16  = pix_off_s1[1] ? pix_w32[15:0]  : pix_w32[31:16];
    wire  [7:0] raw_idx8 = pix_off_s1[0] ? pix_w16[7:0]   : pix_w16[15:8];
    always_ff @(posedge clk_vid) begin
        if (ce_step) begin
            vid_pal_q <= pal_ram_vid[raw_idx8];
        end
    end

    // Stage 2 pipeline registers (aligned with vid_pal_q)
    logic [7:0] tc_r_s2, tc_g_s2, tc_b_s2;
    logic       use_pal_s2, de_s2, hs_s2, vs_s2;
    logic       cur_hit_s2, cur_p0_s2, cur_p1_s2;

    wire [23:0] pal_rgb24   = {vid_pal_q[17:12], vid_pal_q[17:16],
                               vid_pal_q[11:6],  vid_pal_q[11:10],
                               vid_pal_q[5:0],   vid_pal_q[5:4]};
    wire [23:0] cur_bg24    = {cur_bg_vid[17:12], cur_bg_vid[17:16],
                               cur_bg_vid[11:6],  cur_bg_vid[11:10],
                               cur_bg_vid[5:0],   cur_bg_vid[5:4]};
    wire [23:0] cur_fg24    = {cur_fg_vid[17:12], cur_fg_vid[17:16],
                               cur_fg_vid[11:6],  cur_fg_vid[11:10],
                               cur_fg_vid[5:0],   cur_fg_vid[5:4]};
    wire [23:0] base_rgb_s2 = use_pal_s2 ? pal_rgb24 : {tc_r_s2, tc_g_s2, tc_b_s2};
    wire  [1:0] cur_ovl_s2  = cur_hit_s2 ? {cur_p0_s2, cur_p1_s2} : 2'b00;
    wire [23:0] final_rgb   = cur_ovl_s2[0] ? (cur_ovl_s2[1] ? cur_fg24 : cur_bg24) :
                              cur_ovl_s2[1] ? (~base_rgb_s2) : base_rgb_s2;

    always_ff @(posedge clk_vid) begin
        if (rst_vid_sync) begin
            w_vid       <= 11'd640;
            h_vid       <= 11'd480;
            bpp_vid     <= 3'd0;
            pdiv        <= 2'd0;
            hx           <= 12'd0;
            vy           <= 12'd0;
            vid_req_y    <= 11'd0;
            vid_req_half <= 1'b0;
            vid_req_tog  <= 1'b0;
            ce_pixel    <= 1'b0;
            vga_r       <= 8'h00;
            vga_g       <= 8'h00;
            vga_b       <= 8'h00;
            vga_hs      <= 1'b0;
            vga_vs      <= 1'b0;
            vga_de      <= 1'b0;
            vblank_vid  <= 1'b0;
            de_vid      <= 1'b0;
            de_s1       <= 1'b0;
            hs_s1       <= 1'b0;
            vs_s1       <= 1'b0;
            cur_hit_s1  <= 1'b0;
            de_s2       <= 1'b0;
            hs_s2       <= 1'b0;
            vs_s2       <= 1'b0;
            cur_hit_s2  <= 1'b0;
        end else begin
            ce_pixel <= 1'b0;
            if (ce_step) begin
                logic [5:0]  cur_bit_idx;
                logic [11:0] hx_p1, vy_p1;
                hx_p1    = hx + 12'd1;
                vy_p1    = vy + 12'd1;
                pdiv     <= 2'd0;
                ce_pixel <= 1'b1;

                if (!vid_wide_line) begin
                    if (hx == 12'd0) begin
                        if (vy_active && (vy_over[11:0] != 12'hFFF)) begin
                            vid_req_y    <= vy_p1[10:0];
                            vid_req_half <= 1'b0;
                            vid_req_tog  <= ~vid_req_tog;
                        end else if (vy_end_frm) begin
                            vid_req_y    <= 11'd0;
                            vid_req_half <= 1'b0;
                            vid_req_tog  <= ~vid_req_tog;
                        end
                    end
                end else begin
                    if (hx == 12'd0) begin
                        if (vy_active) begin
                            vid_req_y    <= vy[10:0];
                            vid_req_half <= 1'b1;
                            vid_req_tog  <= ~vid_req_tog;
                        end else if (vy_end_frm) begin
                            vid_req_y    <= 11'd0;
                            vid_req_half <= 1'b0;
                            vid_req_tog  <= ~vid_req_tog;
                        end
                    end else if ((hx == 12'd1024) && vy_active && (vy_over[11:0] != 12'hFFF)) begin
                        vid_req_y    <= vy_p1[10:0];
                        vid_req_half <= 1'b0;
                        vid_req_tog  <= ~vid_req_tog;
                    end
                end

                // Stage 0 -> Stage 1 (aligned with vid_dw_q & vid_cur_p*_q)
                pix_off_s1 <= pix_byte_off[2:0];
                de_s1      <= hx_active && vy_active;
                hs_s1      <= (hx_over[12:7] == 6'd0) && (hx_over[6:3] >= 4'd3) && (hx_over[6:3] < 4'd14);
                vs_s1      <= (vy_over[12:1] == 12'd5);
                vblank_vid <= !vy_active;
                de_vid     <= hx_active && vy_active;
                cur_hit_s1 <= hwc_en_vid && cur_x_in_s0 && cur_y_in_s0;
                cur_dx_s1  <= cur_dx_s0;
                cur_dy0_s1 <= cur_dy_s0[0];

                // Stage 1 -> Stage 2 (aligned with vid_pal_q)
                de_s2      <= de_s1;
                hs_s2      <= hs_s1;
                vs_s2      <= vs_s1;
                use_pal_s2 <= (bpp_vid == 3'd0);
                // 32bpp (BeOS B_RGB32: B,G,R,A at +0..+3) vs 16bpp RGB565 vs 15bpp RGB555
                tc_b_s2 <= (bpp_vid == 3'd4) ? pix_w32[31:24] : {pix_w16[4:0], pix_w16[4:2]};
                tc_r_s2 <= (bpp_vid == 3'd4) ? pix_w32[15:8]  :
                           (bpp_vid == 3'd2) ? {pix_w16[15:11], pix_w16[15:13]} :
                                               {pix_w16[14:10], pix_w16[14:12]};
                tc_g_s2 <= (bpp_vid == 3'd4) ? pix_w32[23:16] :
                           (bpp_vid == 3'd2) ? {pix_w16[10:5],  pix_w16[10:9]} :
                                               {pix_w16[9:5],   pix_w16[9:7]};

                cur_bit_idx = {(hwc_64_vid ? ~cur_dx_s1[5] : ~cur_dy0_s1), ~cur_dx_s1[4:0]};
                cur_hit_s2 <= cur_hit_s1;
                cur_p0_s2  <= vid_cur_p0_q[cur_bit_idx];
                cur_p1_s2  <= vid_cur_p1_q[cur_bit_idx];

                // Stage 2 -> Output: Final RGB + Cirrus 2-plane Hardware Cursor Overlay
                vga_de <= de_s2;
                vga_hs <= hs_s2;
                vga_vs <= vs_s2;
                if (!de_s2 || blank_screen_vid) begin
                    vga_r <= 8'h00;
                    vga_g <= 8'h00;
                    vga_b <= 8'h00;
                end else begin
                    vga_r <= final_rgb[23:16];
                    vga_g <= final_rgb[15:8];
                    vga_b <= final_rgb[7:0];
                end

                if (hx_end_line) begin
                    hx <= 12'd0;
                    if (vy_end_frm) begin
                        vy      <= 12'd0;
                        w_vid   <= w_vid_pend;
                        h_vid   <= h_vid_pend;
                        bpp_vid <= bpp_vid_pend;
                    end else begin
                        vy <= vy_p1;
                    end
                end else begin
                    hx <= hx_p1;
                end
            end else begin
                pdiv <= pdiv + 2'd1;
            end
        end
    end

endmodule
