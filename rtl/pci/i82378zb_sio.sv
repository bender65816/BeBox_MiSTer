// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  i82378zb_sio.sv -- Intel 82378ZB System I/O (SIO) PCI-to-ISA Bridge
//                     PCI 00:0b.0 (8086:0484), Dual 8259A PICs, 8254 PIT,
//                     Port 0x61, & 7-Channel 32-bit High-Page 8237A DMA
//
//  References:
//    - Intel 82378 System I/O (SIO) Datasheet (Intel Order No. 290473)
//    - Intel 8259A Programmable Interrupt Controller / 8254 PIT / 8237A DMA Datasheets
//    - PCI Local Bus Specification, Revision 2.1
//============================================================================

module i82378zb_sio #(
    parameter int CLK_HZ = 33_333_333
)(
    input  logic        clk,
    input  logic        rst,

    // PCI Configuration Interface (Dev 11, Func 0)
    input  logic        cfg_req,
    input  logic        cfg_we,
    input  logic  [7:0] cfg_reg,
    input  logic  [3:0] cfg_be,
    input  logic [31:0] cfg_wdata,
    output logic [31:0] cfg_rdata,
    output logic        cfg_ack,

    // Internal SIO I/O Access (Ports 0x00..0xDF, 0x40B, 0x480..0x48F, 0x4D0..0x4D6)
    input  logic        io_cs,
    input  logic        io_we,
    input  logic [15:0] io_port,
    input  logic  [7:0] io_wdata,
    output logic  [7:0] io_rdata,
    output logic        io_handled,

    // 16-bit ISA Interrupt Lines (IRQ 0..15) & PIC Output
    input  logic [15:0] isa_irqs_in,  // Note: bit 0 generated internally by PIT Ch0!
    output logic        pic_intr_out, // Connects to Be Interrupt Source bit 5 (PPC bit 26)
    input  logic        pci_iack_req, // 0xBFFFFFF0 Interrupt Acknowledge
    output logic  [7:0] pci_iack_vec,
    output logic        pci_iack_ack,

    // Speaker / PIT2 Gate
    output logic        pit_out2,
    output logic        speaker_out,

    // 7-Channel ISA DMA Device Handshake (Ch 2=FDC, Ch 3=LPT, Ch 5=IDE, Ch 6=AudPlay, Ch 7=AudCap)
    input  logic  [7:0] dma_dreq,
    output logic  [7:0] dma_dack,
    output logic        dma_tc,       // Terminal Count (EOP) pulse on final transfer of active channel
    output logic [15:0] dma_dev_wdata,// Memory -> Device data (8b on Ch0..3, 16b on Ch5..7)
    input  logic [15:0] dma_dev_rdata,// Device -> Memory data
    output logic        dma_ch6_is_16b,
    output logic        dma_ch7_is_16b,

    // 32-bit PCI Bus-Master DMA Interface (addresses PCI 0x8000_0000+ via high-page 0x480!)
    output logic        bm_req,
    output logic        bm_we,
    output logic [31:0] bm_pci_addr,
    output logic  [3:0] bm_be,
    output logic [31:0] bm_wdata_be,
    input  logic        bm_ack,
    input  logic        bm_rvalid,
    input  logic [31:0] bm_rdata_be
);

    // -----------------------------------------------------------------------
    // 1. PCI Configuration Space (8086:0484, Rev 0x03)
    // -----------------------------------------------------------------------
    logic [2:0] pci_cmd_lo;
    logic [7:0] pci_lat_timer;
    logic       cfg_rd_rdy;
    logic [5:0] cfg_rst_idx;

    (* ramstyle = "M10K" *) logic [3:0][7:0] cfg_ram [0:63];
    logic [3:0][7:0] cfg_ram_q;

    initial begin
        for (int i = 0; i < 64; i++)
            cfg_ram[i] = 32'h0000_0000;
    end

    wire            pci_ext_hit = (cfg_reg[7:2] >= 6'd16) && (cfg_reg[7:2] <= 6'd35);
    wire            pci_ext_wr  = cfg_req && cfg_we && pci_ext_hit;
    wire      [5:0] pci_ram_wa  = rst ? ((cfg_rst_idx < 6'd16) ? 6'd16 : cfg_rst_idx) : cfg_reg[7:2];
    wire      [3:0] pci_ram_be  = rst ? 4'b1111 : (pci_ext_wr ? cfg_be : 4'b0000);
    wire [3:0][7:0] pci_ram_wd  = rst ? 32'h0000_0000 : cfg_wdata;

    always_ff @(posedge clk) begin
        if (pci_ram_be[0]) cfg_ram[pci_ram_wa][0] <= pci_ram_wd[0];
        if (pci_ram_be[1]) cfg_ram[pci_ram_wa][1] <= pci_ram_wd[1];
        if (pci_ram_be[2]) cfg_ram[pci_ram_wa][2] <= pci_ram_wd[2];
        if (pci_ram_be[3]) cfg_ram[pci_ram_wa][3] <= pci_ram_wd[3];
        cfg_ram_q <= cfg_ram[cfg_reg[7:2]];
    end

    assign cfg_ack = cfg_req && (cfg_we || !pci_ext_hit || cfg_rd_rdy);

    always_comb begin
        unique case (cfg_reg[7:2])
            6'd0: cfg_rdata = 32'h0484_8086;
            6'd1: cfg_rdata = {16'h0200, 13'd0, pci_cmd_lo};
            6'd2: cfg_rdata = 32'h0601_0003;
            6'd3: cfg_rdata = {16'h0000, pci_lat_timer, 8'h00};
            default: cfg_rdata = pci_ext_hit ? cfg_ram_q : 32'd0;
        endcase
    end

    // -----------------------------------------------------------------------
    // 2. 8254 Programmable Interval Timer (1.193182 MHz, 0-ppm fractional NCO + MLAB reload)
    // -----------------------------------------------------------------------
    localparam bit          PIT_FAST = (CLK_HZ <= 1_193_182);
    localparam logic [25:0] PIT_HZ   = 26'd1_193_182;
    localparam logic [25:0] PIT_THR  = PIT_FAST ? 26'd1 : (26'(CLK_HZ) - PIT_HZ);
    logic [25:0] pit_nco;
    (* ramstyle = "MLAB, no_rw_check" *) logic [15:0] pit_rld_ram [0:3];
    (* preserve, dont_merge *) logic [15:0] pit_rld_q;
    logic [15:0] pit_rld_byp_d;
    logic        pit_rld_byp_v;
    logic  [3:0] pit_rld_v;
    logic [15:0] pit_count  [3];
    logic [15:0] pit_latch_0, pit_latch_1, pit_latch_2;
    logic        pit_latched[3];
    logic  [1:0] pit_rw_mode[3];
    logic  [2:0] pit_mode   [3];
    logic        pit_rw_msb [3];
    logic        pit_wr_msb [3];
    logic  [7:0] pit_wr_low_0, pit_wr_low_1, pit_wr_low_2;
    logic        pit_out    [3];
    logic        pit_step_en;
    logic  [1:0] pit_step_c;
    logic  [7:0] port_61;

    assign pit_out2    = pit_out[2];
    assign speaker_out = pit_out[2] & port_61[1];

    // -----------------------------------------------------------------------
    // 3. Dual 8259A PICs (Master 0x20/0x21, Slave 0xA0/0xA1, ELCR 0x4D0/4D1)
    // -----------------------------------------------------------------------
    logic [7:0] pic_imr      [2];
    logic [7:0] pic_irr      [2];
    logic [7:0] pic_isr      [2];
    logic [7:0] pic_vec_base [2];
    logic [1:0] pic_icw_step [2];
    logic       pic_icw4_need[2];
    logic       pic_aeoi     [2];
    logic       pic_read_isr [2];
    logic [7:0] pic_elcr     [2];
    logic [7:0] pic_prev_in  [2];

    function automatic logic [3:0] highest_prio_bit(input logic [7:0] mask);
        for (int i = 0; i < 8; i++) begin
            if (mask[i]) return {1'b1, 3'(i)};
        end
        return 4'b0000;
    endfunction

    wire [7:0] slave_eff  = pic_irr[1] & ~pic_imr[1];
    wire [3:0] slave_top  = highest_prio_bit(slave_eff);
    wire [3:0] slave_isrt = highest_prio_bit(pic_isr[1]);
    wire       slave_int  = slave_top[3] && (!slave_isrt[3] || (slave_top[2:0] < slave_isrt[2:0]));

    wire [7:0] master_lines = {isa_irqs_in[7:3], slave_int, isa_irqs_in[1], pit_out[0]};
    wire [7:0] slave_lines  = isa_irqs_in[15:8];

    wire [7:0] master_eff  = pic_irr[0] & ~pic_imr[0];
    wire [3:0] master_top  = highest_prio_bit(master_eff);
    wire [3:0] master_isrt = highest_prio_bit(pic_isr[0]);
    assign pic_intr_out    = master_top[3] && (!master_isrt[3] || (master_top[2:0] < master_isrt[2:0]));
    assign pci_iack_ack    = pci_iack_req;

    always_comb begin
        if (!master_top[3]) begin
            pci_iack_vec = {pic_vec_base[0][7:3], 3'd7}; // Spurious IRQ 7
        end else if (master_top[2:0] == 3'd2 && slave_top[3]) begin
            pci_iack_vec = {pic_vec_base[1][7:3], slave_top[2:0]};
        end else begin
            pci_iack_vec = {pic_vec_base[0][7:3], master_top[2:0]};
        end
    end

    // -----------------------------------------------------------------------
    // 4. 7-Channel 32-bit Scatter-Gather / High-Page 8237A DMA Controller
    // -----------------------------------------------------------------------
    // Base addr/cnt live in 4 reset-free byte-lane MLABs (only read at DMA TC auto-init)
    (* ramstyle = "MLAB, no_rw_check" *) logic [7:0] base_addr_lo_ram [0:7];
    (* ramstyle = "MLAB, no_rw_check" *) logic [7:0] base_addr_hi_ram [0:7];
    (* ramstyle = "MLAB, no_rw_check" *) logic [7:0] base_cnt_lo_ram  [0:7];
    (* ramstyle = "MLAB, no_rw_check" *) logic [7:0] base_cnt_hi_ram  [0:7];
    (* preserve, dont_merge *) logic [7:0] base_addr_lo_q, base_addr_hi_q, base_cnt_lo_q, base_cnt_hi_q;
    logic [3:0] base_byp_v;
    logic [7:0] base_byp_d;

    // Current addr/cnt & page regs live in reset-free MLABs with 1-cycle registered read + RDW bypass
    (* ramstyle = "MLAB, no_rw_check" *) logic [15:0] dma_cur_addr_ram [0:7];
    (* ramstyle = "MLAB, no_rw_check" *) logic [15:0] dma_cur_cnt_ram  [0:7];
    (* ramstyle = "MLAB, no_rw_check" *) logic  [7:0] page_low_ram     [0:15];
    (* ramstyle = "MLAB, no_rw_check" *) logic  [7:0] dma_hi_page_ram  [0:7];
    (* preserve, dont_merge *) logic [15:0] dma_cur_addr_q, dma_cur_cnt_q;
    (* preserve, dont_merge *) logic  [7:0] page_low_q, dma_hi_page_q;
    logic        cur_addr_byp_v, cur_cnt_byp_v, pglo_byp_v, pghi_byp_v;
    logic [15:0] cur_addr_byp_d, cur_cnt_byp_d;
    logic  [7:0] pglo_byp_d, pghi_byp_d;
    logic [15:0] page_low_v;
    logic  [7:0] dma_hi_page_v;
    logic  [1:0] ch67_addr_lsb, ch67_cnt_nz;
    logic  [5:0] dma_mode      [8]; // [5:4]=mode, [3]=dec, [2]=autoinit, [1:0]=dir
    logic  [1:0] dma_ext_width [8]; // 0x40B/0x4D6 bits[3:2]: 00=8-bit byte, 01=16-bit word, 10=32-bit, 11=16-bit byte
    logic  [7:0] dma_mask;          // 1 = masked (disabled)
    logic  [7:0] dma_tc_stat;       // Latched Terminal Count status bits (cleared on 0x08/0xD0 read)
    logic        dma_ff        [2]; // Byte flip-flop for ctrl 0 (ch 0..3) and ctrl 1 (ch 4..7)

    function automatic logic ch_xfer_is_16b(
        input logic  [1:0] ext_w,
        input logic [15:0] cur_a,
        input logic [15:0] cur_c
    );
        return (ext_w == 2'b01) || ((ext_w == 2'b11) && !cur_a[0] && (cur_c != 16'd0));
    endfunction

    function automatic logic [31:0] ch_full_addr(
        input logic  [1:0] ext_w,
        input logic  [7:0] hi_p,
        input logic  [7:0] lo_p,
        input logic [15:0] cur_a
    );
        if (ext_w == 2'b01)
            return {hi_p, lo_p[7:1], cur_a, 1'b0};
        else
            return {hi_p, lo_p, cur_a};
    endfunction

    assign dma_ch6_is_16b = (dma_ext_width[6] == 2'b01) ||
                            ((dma_ext_width[6] == 2'b11) && !ch67_addr_lsb[0] && ch67_cnt_nz[0]);
    assign dma_ch7_is_16b = (dma_ext_width[7] == 2'b01) ||
                            ((dma_ext_width[7] == 2'b11) && !ch67_addr_lsb[1] && ch67_cnt_nz[1]);

    function automatic logic [3:0] page_port_decode(input logic [3:0] off);
        unique case (off)
            4'h7: return {1'b1, 3'd0};
            4'h3: return {1'b1, 3'd1};
            4'h1: return {1'b1, 3'd2}; // Floppy (0x81 & 0x481)
            4'h2: return {1'b1, 3'd3}; // Parallel (0x82 & 0x482)
            4'hB: return {1'b1, 3'd5}; // IDE (0x8B & 0x48B)
            4'h9: return {1'b1, 3'd6}; // CS4231A Playback (0x89 & 0x489)
            4'hA: return {1'b1, 3'd7}; // CS4231A Capture (0x8A & 0x48A)
            default: return 4'b0000;
        endcase
    endfunction

    function automatic logic [3:0] ch_to_page_off(input logic [2:0] ch);
        unique case (ch)
            3'd0: return 4'h7;
            3'd1: return 4'h3;
            3'd2: return 4'h1;
            3'd3: return 4'h2;
            3'd5: return 4'hB;
            3'd6: return 4'h9;
            3'd7: return 4'hA;
            default: return 4'h0;
        endcase
    endfunction

    // DMA Active Transfer Engine
    typedef enum logic [1:0] {
        DMA_IDLE   = 2'd0,
        DMA_PREP   = 2'd1,
        DMA_MEM_RD = 2'd2,
        DMA_MEM_WR = 2'd3
    } dma_st_t;

    dma_st_t     dma_st;
    logic  [2:0] dma_act_ch;
    logic [15:0] act_cur_addr, act_cur_cnt;
    logic  [5:0] act_mode;
    logic  [1:0] act_ext_w;
    logic        dma_wb_pend;

    // Shared ISA I/O Port Decode
    wire        io_hit_dma0 = (io_port[15:4] == 12'h000);                // 0x0000..0x000F
    wire        io_hit_dma1 = (io_port[15:5] == 11'h006);                // 0x00C0..0x00DF
    wire        io_hit_pic  = (io_port[15:1] == 15'h0010) || (io_port[15:1] == 15'h0050);
    wire        io_hit_pit  = (io_port[15:2] == 14'h0010);               // 0x0040..0x0043
    wire        io_hit_pglo = (io_port[15:4] == 12'h008);                // 0x0080..0x008F
    wire        io_hit_pghi = (io_port[15:4] == 12'h048);                // 0x0480..0x048F
    wire        io_hit_elcr = (io_port[15:1] == 15'h0268);               // 0x04D0..0x04D1

    wire  [2:0] io_dma_ch   = io_hit_dma1 ? {1'b1, io_port[3:2]} : {1'b0, io_port[2:1]};
    wire        io_dma_ff   = io_hit_dma1 ? dma_ff[1] : dma_ff[0];
    wire        io_dma_cnt  = io_hit_dma1 ? io_port[1] : io_port[0];
    wire  [3:0] io_dma_reg  = io_hit_dma1 ? io_port[4:1] : io_port[3:0];
    wire  [3:0] io_pghi_dec = page_port_decode(io_port[3:0]);

    wire        io_wr_en     = !rst && io_cs && io_we;
    wire        io_rd_en     = !rst && io_cs && !io_we;
    wire        io_dma_wr    = io_wr_en && (io_hit_dma0 || (io_hit_dma1 && !io_port[0]));
    wire        io_dma_cur_w = io_dma_wr && !io_dma_reg[3];

    // Shared DMA channel arbitration (Ch 4 is cascade)
    wire  [7:0] dma_pend_ch = dma_dreq & (~dma_mask) & 8'hEF;
    wire        dma_win_v   = (dma_pend_ch != 8'h00);
    logic [2:0] dma_win_ch;
    always_comb begin
        if      (dma_pend_ch[0]) dma_win_ch = 3'd0;
        else if (dma_pend_ch[1]) dma_win_ch = 3'd1;
        else if (dma_pend_ch[2]) dma_win_ch = 3'd2;
        else if (dma_pend_ch[3]) dma_win_ch = 3'd3;
        else if (dma_pend_ch[5]) dma_win_ch = 3'd5;
        else if (dma_pend_ch[6]) dma_win_ch = 3'd6;
        else                     dma_win_ch = 3'd7;
    end

    // Single shared synchronous MLAB read port (prefetched on pci_fabric IO_STEP prep cycle or DMA_IDLE)
    wire        io_sio_mem    = io_hit_dma0 || io_hit_dma1 || io_hit_pglo || io_hit_pghi;
    wire  [2:0] dma_sel_ch    = (dma_st == DMA_IDLE) ? dma_win_ch : dma_act_ch;
    wire  [2:0] dma_rd_ch     = io_sio_mem ? io_dma_ch        : dma_sel_ch;
    wire [15:0] rd_cur_addr   = cur_addr_byp_v ? cur_addr_byp_d : dma_cur_addr_q;
    wire [15:0] rd_cur_cnt    = cur_cnt_byp_v  ? cur_cnt_byp_d  : dma_cur_cnt_q;
    wire  [5:0] win_mode      = dma_mode[dma_win_ch];
    wire  [1:0] win_ext_w     = dma_ext_width[dma_win_ch];
    wire        prep_is_16b   = ch_xfer_is_16b(act_ext_w, rd_cur_addr, rd_cur_cnt);

    wire  [3:0] act_page_off  = ch_to_page_off(dma_act_ch);
    wire  [3:0] pglo_raddr    = io_sio_mem ? io_port[3:0]     : ch_to_page_off(dma_sel_ch);
    wire  [7:0] page_low_eff  = pglo_byp_v ? pglo_byp_d       : page_low_q;
    wire  [7:0] pglo_rdata    = page_low_v[io_port[3:0]]      ? page_low_eff  : 8'h00;
    wire  [7:0] pglo_dma_val  = page_low_v[act_page_off]      ? page_low_eff  : 8'h00;
    wire  [2:0] pghi_raddr    = io_sio_mem ? io_pghi_dec[2:0] : dma_sel_ch;
    wire  [7:0] dma_hi_pg_eff = pghi_byp_v ? pghi_byp_d       : dma_hi_page_q;
    wire  [7:0] pghi_rdata    = dma_hi_page_v[io_pghi_dec[2:0]] ? dma_hi_pg_eff : 8'h80;
    wire  [7:0] pghi_dma_val  = dma_hi_page_v[dma_act_ch]     ? dma_hi_pg_eff : 8'h80;

    wire [15:0] io_dma_word   = io_dma_cnt ? rd_cur_cnt : rd_cur_addr;
    wire  [7:0] io_dma_byte   = io_dma_ff  ? io_dma_word[15:8] : io_dma_word[7:0];

    wire [31:0] win_full_raw  = ch_full_addr(act_ext_w, pghi_dma_val, pglo_dma_val, rd_cur_addr);
    wire [31:0] win_full_addr = (win_full_raw[31:28] == 4'h0) ? {1'b1, win_full_raw[30:0]} : win_full_raw;

    wire        dma_idle_ok   = !rst && (dma_st == DMA_IDLE) && (dma_dack == 8'h00) && !dma_wb_pend && !io_sio_mem;
    wire        dma_can_prep  = dma_idle_ok && dma_win_v && ((win_mode[1:0] == 2'b01) || (win_mode[1:0] == 2'b10));
    wire        dma_act_live  = !rst && (dma_st == DMA_PREP) && dma_dreq[dma_act_ch] && !dma_mask[dma_act_ch];
    wire        dma_start_wr  = dma_act_live && (act_mode[1:0] == 2'b01);
    wire        dma_start_rd  = dma_act_live && (act_mode[1:0] == 2'b10);
    wire        dma_xfer_done = !rst && ((dma_st == DMA_MEM_WR && bm_ack) || (dma_st == DMA_MEM_RD && bm_rvalid));

    // Active DMA channel arithmetic (uses latched act_* regs -> zero 8:1 mux!)
    wire        act_is_16b    = ch_xfer_is_16b(act_ext_w, act_cur_addr, act_cur_cnt);
    wire  [1:0] act_addr_lo   = (act_ext_w == 2'b01) ? {act_cur_addr[0], 1'b0} : act_cur_addr[1:0];
    wire        act_step_is_2 = (act_ext_w == 2'b11) && act_is_16b;
    wire [15:0] act_step_u    = act_step_is_2 ? 16'd2 : 16'd1;
    wire        act_tc_hit    = (act_cur_cnt[15:1] == 15'd0) && (!act_cur_cnt[0] || act_step_is_2);
    wire [15:0] base_addr_q   = {base_byp_v[1] ? base_byp_d : base_addr_hi_q,
                                 base_byp_v[0] ? base_byp_d : base_addr_lo_q};
    wire [15:0] base_cnt_q    = {base_byp_v[3] ? base_byp_d : base_cnt_hi_q,
                                 base_byp_v[2] ? base_byp_d : base_cnt_lo_q};
    wire [15:0] next_cur_cnt  = act_tc_hit ? base_cnt_q  : (act_cur_cnt - act_step_u);
    wire [15:0] next_cur_addr = act_tc_hit ? base_addr_q :
                                (act_mode[3] ? (act_cur_addr - act_step_u) : (act_cur_addr + act_step_u));

    // Base address/count MLAB access (dedicated write-only MLAB blocks + preserved output FFs)
    wire [2:0] base_raddr   = (dma_st == DMA_IDLE) ? dma_win_ch : dma_act_ch;
    wire       base_alo_we  = io_dma_cur_w && !io_dma_cnt && !io_dma_ff;
    wire       base_ahi_we  = io_dma_cur_w && !io_dma_cnt &&  io_dma_ff;
    wire       base_clo_we  = io_dma_cur_w &&  io_dma_cnt && !io_dma_ff;
    wire       base_chi_we  = io_dma_cur_w &&  io_dma_cnt &&  io_dma_ff;

    always_ff @(posedge clk) begin
        if (base_alo_we) base_addr_lo_ram[io_dma_ch] <= io_wdata;
    end
    always_ff @(posedge clk) begin
        if (base_ahi_we) base_addr_hi_ram[io_dma_ch] <= io_wdata;
    end
    always_ff @(posedge clk) begin
        if (base_clo_we) base_cnt_lo_ram[io_dma_ch]  <= io_wdata;
    end
    always_ff @(posedge clk) begin
        if (base_chi_we) base_cnt_hi_ram[io_dma_ch]  <= io_wdata;
    end
    always_ff @(posedge clk) begin
        base_addr_lo_q <= base_addr_lo_ram[base_raddr];
        base_addr_hi_q <= base_addr_hi_ram[base_raddr];
        base_cnt_lo_q  <= base_cnt_lo_ram[base_raddr];
        base_cnt_hi_q  <= base_cnt_hi_ram[base_raddr];
    end

    // Combinational I/O Port Decode & Readback
    always_comb begin
        logic [1:0]  tmp_c;
        logic [15:0] tmp_v, tmp_l;
        logic        pic_sel;

        io_handled = 1'b0;
        io_rdata   = 8'hFF;
        tmp_c      = 2'd0;
        tmp_v      = 16'd0;
        tmp_l      = 16'd0;
        pic_sel    = io_port[7];

        if (io_hit_dma0 || io_hit_dma1) begin
            io_handled = 1'b1;
            if (io_hit_dma0 || !io_port[0]) begin
                if (!io_dma_reg[3])
                    io_rdata = io_dma_byte;
                else if (io_dma_reg == 4'h8)
                    io_rdata = io_hit_dma1 ? {dma_dreq[7:4], dma_tc_stat[7:4]} : {dma_dreq[3:0], dma_tc_stat[3:0]};
                else if (io_dma_reg == 4'hF)
                    io_rdata = io_hit_dma1 ? {4'h0, dma_mask[7:4]} : {4'h0, dma_mask[3:0]};
            end
        end else if (io_hit_pic) begin
            io_handled = 1'b1;
            io_rdata   = io_port[0] ? pic_imr[pic_sel] : (pic_read_isr[pic_sel] ? pic_isr[pic_sel] : pic_irr[pic_sel]);
        end else if (io_hit_pit) begin
            io_handled = 1'b1;
            if (io_port[1:0] != 2'd3) begin
                tmp_c = io_port[1:0];
                tmp_l = (tmp_c == 2'd0) ? pit_latch_0 : (tmp_c == 2'd1) ? pit_latch_1 : pit_latch_2;
                tmp_v = pit_latched[tmp_c] ? tmp_l : pit_count[tmp_c];
                if (pit_rw_mode[tmp_c] == 2'd1)      io_rdata = tmp_v[7:0];
                else if (pit_rw_mode[tmp_c] == 2'd2) io_rdata = tmp_v[15:8];
                else                                 io_rdata = pit_rw_msb[tmp_c] ? tmp_v[15:8] : tmp_v[7:0];
            end
        end else if (io_port == 16'h0061) begin
            io_handled = 1'b1;
            io_rdata   = {2'b00, pit_out[2], pit_out[1], port_61[3:0]};
        end else if (io_hit_pglo) begin
            io_handled = 1'b1;
            io_rdata   = pglo_rdata;
        end else if (io_hit_pghi) begin
            io_handled = 1'b1;
            io_rdata   = io_pghi_dec[3] ? pghi_rdata : 8'hFF;
        end else if (io_port == 16'h040B || io_port == 16'h04D6) begin
            io_handled = 1'b1;
            io_rdata   = 8'h00;
        end else if (io_hit_elcr) begin
            io_handled = 1'b1;
            io_rdata   = pic_elcr[io_port[0]];
        end
    end

    // Single shared write port for dma_cur_addr & dma_cur_cnt MLABs (IO RMW or DMA advance)
    wire        dma_adv_now   = dma_xfer_done && (!act_tc_hit || act_mode[2]) && (dma_act_ch != 3'd4);
    wire        cur_wr_is_dma = !io_dma_cur_w && (dma_adv_now || dma_wb_pend);
    wire  [2:0] cur_wr_ch     = io_dma_cur_w ? io_dma_ch : dma_act_ch;
    wire [15:0] cur_dma_aval  = dma_wb_pend ? act_cur_addr : next_cur_addr;
    wire [15:0] cur_dma_cval  = dma_wb_pend ? act_cur_cnt  : next_cur_cnt;
    wire        cur_addr_we   = (io_dma_cur_w && !io_dma_cnt) || cur_wr_is_dma;
    wire        cur_cnt_we    = (io_dma_cur_w &&  io_dma_cnt) || cur_wr_is_dma;
    wire [15:0] cur_addr_wd   = cur_wr_is_dma ? cur_dma_aval :
                                (io_dma_ff ? {io_wdata, rd_cur_addr[7:0]} : {rd_cur_addr[15:8], io_wdata});
    wire [15:0] cur_cnt_wd    = cur_wr_is_dma ? cur_dma_cval :
                                (io_dma_ff ? {io_wdata, rd_cur_cnt[7:0]}  : {rd_cur_cnt[15:8],  io_wdata});

    // PIT reload M10K write & 1-cycle-ahead prefetch address
    wire  [1:0] pit_io_c      = io_port[1:0];
    wire        pit_rld_we    = io_wr_en && io_hit_pit && (pit_io_c != 2'd3) &&
                                ((pit_rw_mode[pit_io_c] != 2'd3) || pit_wr_msb[pit_io_c]);
    wire  [7:0] pit_wr_low_cur = (pit_io_c == 2'd0) ? pit_wr_low_0 :
                                 (pit_io_c == 2'd1) ? pit_wr_low_1 : pit_wr_low_2;
    wire [15:0] pit_rld_wdata = (pit_rw_mode[pit_io_c] == 2'd1) ? {8'h00, io_wdata} :
                                (pit_rw_mode[pit_io_c] == 2'd2) ? {io_wdata, 8'h00} :
                                                                  {io_wdata, pit_wr_low_cur};
    wire  [1:0] pit_rld_raddr = pit_step_en ? ((pit_step_c == 2'd2) ? 2'd0 : (pit_step_c + 2'd1)) : 2'd0;

    // Reset-free DMA & PIT MLABs and Datapath Payload Registers (no SCLR)
`ifdef VERILATOR
    initial begin
        for (int c = 0; c < 4; c++)
            pit_rld_ram[c] = (c == 1) ? 16'd18 : 16'h0000;
        for (int i = 0; i < 16; i++)
            page_low_ram[i] = 8'h00;
        for (int ch = 0; ch < 8; ch++) begin
            base_addr_lo_ram[ch] = 8'h00;
            base_addr_hi_ram[ch] = 8'h00;
            base_cnt_lo_ram[ch]  = 8'h00;
            base_cnt_hi_ram[ch]  = 8'h00;
            dma_cur_addr_ram[ch] = 16'd0;
            dma_cur_cnt_ram[ch]  = 16'd0;
            dma_hi_page_ram[ch]  = 8'h80;
        end
    end
`endif

    wire pglo_we = io_wr_en && io_hit_pglo;
    wire pghi_we = io_wr_en && io_hit_pghi && io_pghi_dec[3];

    always_ff @(posedge clk) begin
        if (cur_addr_we) dma_cur_addr_ram[cur_wr_ch] <= cur_addr_wd;
    end
    always_ff @(posedge clk) begin
        if (cur_cnt_we) dma_cur_cnt_ram[cur_wr_ch] <= cur_cnt_wd;
    end
    always_ff @(posedge clk) begin
        if (pglo_we) page_low_ram[io_port[3:0]] <= io_wdata;
    end
    always_ff @(posedge clk) begin
        if (pghi_we) dma_hi_page_ram[io_pghi_dec[2:0]] <= io_wdata;
    end
    always_ff @(posedge clk) begin
        if (pit_rld_we) pit_rld_ram[pit_io_c] <= pit_rld_wdata;
    end

    always_ff @(posedge clk) begin
        dma_cur_addr_q <= dma_cur_addr_ram[dma_rd_ch];
        dma_cur_cnt_q  <= dma_cur_cnt_ram[dma_rd_ch];
        page_low_q     <= page_low_ram[pglo_raddr];
        dma_hi_page_q  <= dma_hi_page_ram[pghi_raddr];
        pit_rld_q      <= pit_rld_ram[pit_rld_raddr];
    end

    always_ff @(posedge clk) begin
        if (io_dma_cur_w) base_byp_d     <= io_wdata;
        if (cur_addr_we)  cur_addr_byp_d <= cur_addr_wd;
        if (cur_cnt_we)   cur_cnt_byp_d  <= cur_cnt_wd;
        if (pglo_we)      pglo_byp_d     <= io_wdata;
        if (pghi_we)      pghi_byp_d     <= io_wdata;
        if (pit_rld_we)   pit_rld_byp_d  <= pit_rld_wdata;

        if (io_wr_en && io_hit_pit) begin
            if (io_port[1:0] == 2'd3) begin
                if (io_wdata[5:4] == 2'd0) begin
                    if (io_wdata[7:6] == 2'd0)      pit_latch_0 <= pit_count[0];
                    else if (io_wdata[7:6] == 2'd1) pit_latch_1 <= pit_count[1];
                    else if (io_wdata[7:6] == 2'd2) pit_latch_2 <= pit_count[2];
                end
            end else if (pit_rw_mode[pit_io_c] == 2'd3 && !pit_wr_msb[pit_io_c]) begin
                if (pit_io_c == 2'd0)      pit_wr_low_0 <= io_wdata;
                else if (pit_io_c == 2'd1) pit_wr_low_1 <= io_wdata;
                else                       pit_wr_low_2 <= io_wdata;
            end
        end

        // PCI Bus-Master DMA Address / Byte-Enable / Data Payload
        if (dma_start_wr) begin
            bm_pci_addr <= {win_full_addr[31:2], 2'b00};
            if (prep_is_16b) begin
                bm_be       <= win_full_addr[1] ? 4'b0011 : 4'b1100;
                bm_wdata_be <= {2{dma_dev_rdata}};
            end else begin
                bm_be       <= 4'b1000 >> win_full_addr[1:0];
                bm_wdata_be <= {4{dma_dev_rdata[7:0]}};
            end
        end else if (dma_start_rd) begin
            bm_pci_addr <= {win_full_addr[31:2], 2'b00};
            bm_be       <= 4'hF;
        end

        if (!rst && dma_st == DMA_MEM_RD && bm_rvalid) begin
            if (act_is_16b)
                dma_dev_wdata <= act_addr_lo[1] ? bm_rdata_be[15:0] : bm_rdata_be[31:16];
            else
                dma_dev_wdata <= {8'h00, bm_rdata_be[{3'd0, (2'd3 - act_addr_lo)}*8 +: 8]};
        end

        // Active DMA channel parameter capture (also holds deferred writeback on rare IO write collision)
        if (dma_can_prep) begin
            act_mode  <= win_mode;
            act_ext_w <= win_ext_w;
        end
        if (dma_start_wr || dma_start_rd) begin
            act_cur_addr <= rd_cur_addr;
            act_cur_cnt  <= rd_cur_cnt;
        end else if (dma_adv_now && io_dma_cur_w && (dma_act_ch != io_dma_ch)) begin
            act_cur_addr <= next_cur_addr;
            act_cur_cnt  <= next_cur_cnt;
        end
    end

    // Shared 1-channel PIT tick arithmetic (steps ch 0 -> 1 -> 2 over 3 clk_sys cycles per 1.193 MHz tick)
    wire [15:0] pit_cur_cnt_v = (pit_step_c == 2'd0) ? pit_count[0]  : (pit_step_c == 2'd1) ? pit_count[1]  : pit_count[2];
    wire [15:0] pit_cur_rld_v = pit_rld_byp_v ? pit_rld_byp_d :
                                (pit_rld_v[pit_step_c] ? pit_rld_q : ((pit_step_c == 2'd1) ? 16'd18 : 16'h0000));
    wire  [2:0] pit_cur_mod_v = (pit_step_c == 2'd0) ? pit_mode[0]   : (pit_step_c == 2'd1) ? pit_mode[1]   : pit_mode[2];
    wire        pit_cnt_le1   = (pit_cur_cnt_v <= 16'd1);
    wire [15:0] pit_cnt_next  = pit_cnt_le1 ? ((pit_cur_rld_v == 16'd0) ? ((pit_step_c == 2'd1) ? 16'd18 : 16'hFFFF) : pit_cur_rld_v)
                                            : (pit_cur_cnt_v - 16'd1);
    wire        pit_out_gt_h  = (pit_cur_cnt_v > {1'b0, pit_cur_rld_v[15:1]});

    // Sequential Control & Architectural Status State Updates
    always_ff @(posedge clk) begin
        dma_tc <= 1'b0;

        if (rst) begin
            pci_cmd_lo    <= 3'h7;
            pci_lat_timer <= 8'h00;
            cfg_rd_rdy    <= 1'b0;
            cfg_rst_idx   <= (cfg_rst_idx < 6'd16) ? 6'd17 : (cfg_rst_idx + 6'd1);

            pit_nco       <= 26'd0;
            pit_rld_byp_v <= 1'b0;
            pit_rld_v     <= 4'd0;
            base_byp_v    <= 4'd0;
            cur_addr_byp_v <= 1'b0;
            cur_cnt_byp_v  <= 1'b0;
            pglo_byp_v    <= 1'b0;
            pghi_byp_v    <= 1'b0;
            pit_step_en   <= 1'b0;
            pit_step_c    <= 2'd0;
            for (int c = 0; c < 3; c++) begin
                pit_count[c]   <= 16'hFFFF;
                pit_latched[c] <= 1'b0;
                pit_rw_mode[c] <= 2'd3;
                pit_mode[c]    <= 3'd2;
                pit_rw_msb[c]  <= 1'b0;
                pit_wr_msb[c]  <= 1'b0;
                pit_out[c]     <= 1'b1;
            end
            port_61 <= 8'h00;

            for (int p = 0; p < 2; p++) begin
                pic_imr[p]       <= 8'hFF;
                pic_irr[p]       <= 8'h00;
                pic_isr[p]       <= 8'h00;
                pic_vec_base[p]  <= (p == 0) ? 8'h08 : 8'h70;
                pic_icw_step[p]  <= 2'd0;
                pic_icw4_need[p] <= 1'b0;
                pic_aeoi[p]      <= 1'b0;
                pic_read_isr[p]  <= 1'b0;
                pic_elcr[p]      <= 8'h00;
                pic_prev_in[p]   <= 8'h00;
            end

            page_low_v    <= 16'd0;
            dma_hi_page_v <= 8'd0;
            ch67_addr_lsb <= 2'b00;
            ch67_cnt_nz   <= 2'b00;
            for (int ch = 0; ch < 8; ch++) begin
                dma_mode[ch]      <= 6'd0;
                dma_ext_width[ch] <= (ch >= 5) ? 2'b01 : 2'b00;
            end
            dma_mask      <= 8'hFF;
            dma_tc_stat   <= 8'h00;
            dma_ff[0]     <= 1'b0;
            dma_ff[1]     <= 1'b0;
            dma_st        <= DMA_IDLE;
            dma_act_ch    <= 3'd0;
            dma_wb_pend   <= 1'b0;
            dma_dack      <= 8'h00;
            bm_req        <= 1'b0;
            bm_we         <= 1'b0;
        end else begin
            // 1. PCI Config Writes
            cfg_rd_rdy  <= cfg_req && !cfg_we && pci_ext_hit && !cfg_rd_rdy;
            cfg_rst_idx <= 6'd16;
            if (cfg_req && cfg_we) begin
                if (cfg_reg[7:2] == 6'd1) begin
                    if (cfg_be[0]) pci_cmd_lo <= cfg_wdata[2:0];
                end else if (cfg_reg[7:2] == 6'd3) begin
                    if (cfg_be[1]) pci_lat_timer <= cfg_wdata[15:8];
                end
            end

            // Ch 6/7 16-bit shadow flags & MLAB 1-cycle RDW bypass strobes
            pit_rld_byp_v  <= pit_rld_we && (pit_io_c == pit_rld_raddr);
            if (pit_rld_we) pit_rld_v[pit_io_c] <= 1'b1;
            base_byp_v     <= {base_chi_we, base_clo_we, base_ahi_we, base_alo_we} & {4{io_dma_ch == base_raddr}};
            cur_addr_byp_v <= cur_addr_we && (cur_wr_ch == dma_rd_ch);
            cur_cnt_byp_v  <= cur_cnt_we  && (cur_wr_ch == dma_rd_ch);
            pglo_byp_v     <= pglo_we     && (io_port[3:0] == pglo_raddr);
            pghi_byp_v     <= pghi_we     && (io_pghi_dec[2:0] == pghi_raddr);
            if (cur_addr_we && (cur_wr_ch[2:1] == 2'b11))
                ch67_addr_lsb[cur_wr_ch[0]] <= cur_addr_wd[0];
            if (cur_cnt_we && (cur_wr_ch[2:1] == 2'b11))
                ch67_cnt_nz[cur_wr_ch[0]] <= (cur_cnt_wd != 16'd0);

            // 2. 8254 PIT Tick (0-ppm fractional NCO -> 3-cycle time-multiplexed channel step)
            if (PIT_FAST || (pit_nco >= PIT_THR)) begin
                pit_nco     <= PIT_FAST ? 26'd0 : (pit_nco - PIT_THR);
                pit_step_en <= 1'b1;
                pit_step_c  <= 2'd0;
            end else begin
                pit_nco <= pit_nco + PIT_HZ;
            end

            if (pit_step_en) begin
                pit_count[pit_step_c] <= pit_cnt_next;
                if (pit_cnt_le1) begin
                    if (pit_step_c == 2'd1)
                        pit_out[1] <= ~pit_out[1];
                    else
                        pit_out[pit_step_c] <= 1'b1;
                end else if (pit_cur_mod_v == 3'd3) begin
                    pit_out[pit_step_c] <= pit_out_gt_h;
                end else if (pit_cur_mod_v == 3'd2) begin
                    pit_out[pit_step_c] <= (pit_cur_cnt_v != 16'd2);
                end

                if (pit_step_c == 2'd2) begin
                    pit_step_en <= 1'b0;
                    pit_step_c  <= 2'd0;
                end else begin
                    pit_step_c <= pit_step_c + 2'd1;
                end
            end

            // 3. 8259A PIC Edge/Level Latching & IACK
            pic_prev_in[0] <= master_lines;
            pic_prev_in[1] <= slave_lines;
            for (int b = 0; b < 8; b++) begin
                if (b == 2) pic_irr[0][2] <= slave_int;
                else if (pic_elcr[0][b]) pic_irr[0][b] <= master_lines[b];
                else if (master_lines[b] && !pic_prev_in[0][b]) pic_irr[0][b] <= 1'b1;
                else if (!master_lines[b]) pic_irr[0][b] <= 1'b0;

                if (pic_elcr[1][b]) pic_irr[1][b] <= slave_lines[b];
                else if (slave_lines[b] && !pic_prev_in[1][b]) pic_irr[1][b] <= 1'b1;
                else if (!slave_lines[b]) pic_irr[1][b] <= 1'b0;
            end

            if (pci_iack_req && master_top[3]) begin
                if (!pic_aeoi[0]) pic_isr[0][master_top[2:0]] <= 1'b1;
                if (master_top[2:0] != 3'd2) pic_irr[0][master_top[2:0]] <= 1'b0;
                if (master_top[2:0] == 3'd2 && slave_top[3]) begin
                    if (!pic_aeoi[1]) pic_isr[1][slave_top[2:0]] <= 1'b1;
                    pic_irr[1][slave_top[2:0]] <= 1'b0;
                end
            end

            // 4. I/O Read Side Effects
            if (io_cs && !io_we) begin
                if (io_hit_dma0 && !io_port[3])
                    dma_ff[0] <= ~dma_ff[0];
                else if (io_port == 16'h0008)
                    dma_tc_stat[3:0] <= 4'h0;
                else if (io_hit_dma1 && !io_port[4] && !io_port[0])
                    dma_ff[1] <= ~dma_ff[1];
                else if (io_port == 16'h00D0)
                    dma_tc_stat[7:4] <= 4'h0;
                else if (io_hit_pit && io_port[1:0] != 2'd3) begin
                    logic [1:0] c;
                    c = io_port[1:0];
                    if (pit_rw_mode[c] == 2'd3) begin
                        pit_rw_msb[c] <= ~pit_rw_msb[c];
                        if (pit_rw_msb[c]) pit_latched[c] <= 1'b0;
                    end else begin
                        pit_latched[c] <= 1'b0;
                    end
                end
            end

            // 5. I/O Control Register Writes
            if (io_cs && io_we) begin
                if (io_hit_dma0 || (io_hit_dma1 && !io_port[0])) begin
                    if (!io_dma_reg[3]) begin
                        dma_ff[io_hit_dma1] <= ~dma_ff[io_hit_dma1];
                    end else begin
                        unique case (io_dma_reg)
                            4'hA: dma_mask[{io_hit_dma1, io_wdata[1:0]}] <= io_wdata[2];
                            4'hB: dma_mode[{io_hit_dma1, io_wdata[1:0]}] <= io_wdata[7:2];
                            4'hC: dma_ff[io_hit_dma1] <= 1'b0;
                            4'hD: begin
                                dma_ff[io_hit_dma1] <= 1'b0;
                                if (io_hit_dma1) begin
                                    dma_mask[7:4]    <= 4'hF;
                                    dma_tc_stat[7:4] <= 4'h0;
                                end else begin
                                    dma_mask[3:0]    <= 4'hF;
                                    dma_tc_stat[3:0] <= 4'h0;
                                end
                            end
                            4'hE: begin
                                if (io_hit_dma1) dma_mask[7:4] <= 4'h0;
                                else             dma_mask[3:0] <= 4'h0;
                            end
                            4'hF: begin
                                if (io_hit_dma1) dma_mask[7:4] <= io_wdata[3:0];
                                else             dma_mask[3:0] <= io_wdata[3:0];
                            end
                            default: ;
                        endcase
                    end
                end else if (io_hit_pglo) begin
                    page_low_v[io_port[3:0]] <= 1'b1;
                end else if (io_hit_pghi) begin
                    if (io_pghi_dec[3]) dma_hi_page_v[io_pghi_dec[2:0]] <= 1'b1;
                end else if (io_hit_pic) begin
                    logic p;
                    p = io_port[7];
                    if (!io_port[0]) begin
                        if (io_wdata[4]) begin // ICW1
                            pic_icw_step[p]  <= 2'd1;
                            pic_icw4_need[p] <= io_wdata[0];
                            pic_aeoi[p]      <= 1'b0;
                            pic_imr[p]       <= 8'h00;
                            pic_irr[p]       <= 8'h00;
                            pic_isr[p]       <= 8'h00;
                            pic_read_isr[p]  <= 1'b0;
                        end else if (io_wdata[3]) begin // OCW3
                            if (io_wdata[1]) pic_read_isr[p] <= io_wdata[0];
                        end else begin // OCW2 (EOI)
                            if (io_wdata[7:5] == 3'b001) begin // Non-specific EOI (reuses precomputed isrt)
                                logic [3:0] top_i;
                                top_i = p ? slave_isrt : master_isrt;
                                if (top_i[3]) pic_isr[p][top_i[2:0]] <= 1'b0;
                            end else if (io_wdata[7:5] == 3'b011) begin // Specific EOI
                                pic_isr[p][io_wdata[2:0]] <= 1'b0;
                            end
                        end
                    end else begin
                        if (pic_icw_step[p] == 2'd1) begin
                            pic_vec_base[p] <= {io_wdata[7:3], 3'b000};
                            pic_icw_step[p] <= 2'd2;
                        end else if (pic_icw_step[p] == 2'd2) begin
                            pic_icw_step[p] <= pic_icw4_need[p] ? 2'd3 : 2'd0;
                        end else if (pic_icw_step[p] == 2'd3) begin
                            pic_aeoi[p]     <= io_wdata[1];
                            pic_icw_step[p] <= 2'd0;
                        end else begin
                            pic_imr[p] <= io_wdata;
                        end
                    end
                end else if (io_hit_pit) begin
                    if (io_port[1:0] == 2'd3) begin
                        logic [1:0] sc;
                        sc = io_wdata[7:6];
                        if (sc != 2'd3) begin
                            if (io_wdata[5:4] == 2'd0) begin
                                pit_latched[sc] <= 1'b1;
                            end else begin
                                pit_rw_mode[sc] <= io_wdata[5:4];
                                pit_mode[sc]    <= io_wdata[3:1];
                                pit_rw_msb[sc]  <= 1'b0;
                                pit_wr_msb[sc]  <= 1'b0;
                            end
                        end
                    end else begin
                        logic [1:0] c;
                        c = io_port[1:0];
                        if (pit_rw_mode[c] == 2'd1) begin
                            pit_count[c] <= {8'h00, io_wdata};
                        end else if (pit_rw_mode[c] == 2'd2) begin
                            pit_count[c] <= {io_wdata, 8'h00};
                        end else if (!pit_wr_msb[c]) begin
                            pit_wr_msb[c] <= 1'b1;
                        end else begin
                            pit_count[c]  <= {io_wdata, pit_wr_low_cur};
                            pit_wr_msb[c] <= 1'b0;
                        end
                    end
                end else if (io_port == 16'h0061) begin
                    port_61 <= io_wdata;
                end else if (io_port == 16'h040B) begin
                    dma_ext_width[{1'b0, io_wdata[1:0]}] <= io_wdata[3:2];
                end else if (io_port == 16'h04D6) begin
                    dma_ext_width[{1'b1, io_wdata[1:0]}] <= io_wdata[3:2];
                end else if (io_hit_elcr) begin
                    pic_elcr[io_port[0]] <= io_wdata;
                end
            end

            // Deferred DMA cur_addr/cur_cnt writeback resolution on rare same-cycle IO write collision
            if (dma_wb_pend && !io_dma_cur_w)
                dma_wb_pend <= 1'b0;
            else if (dma_adv_now && io_dma_cur_w && (dma_act_ch != io_dma_ch))
                dma_wb_pend <= 1'b1;

            // 6. 8237A -> PCI Bus-Master DMA Transfer Engine Control
            if (dma_st == DMA_IDLE) begin
                if (dma_dack != 8'h00) begin
                    dma_dack <= 8'h00;
                end else if (dma_can_prep) begin
                    dma_act_ch <= dma_win_ch;
                    dma_st     <= DMA_PREP;
                end
            end else if (dma_st == DMA_PREP) begin
                if (dma_start_wr) begin
                    bm_req <= 1'b1;
                    bm_we  <= 1'b1;
                    dma_st <= DMA_MEM_WR;
                end else if (dma_start_rd) begin
                    bm_req <= 1'b1;
                    bm_we  <= 1'b0;
                    dma_st <= DMA_MEM_RD;
                end else begin
                    dma_st <= DMA_IDLE;
                end
            end else if (dma_xfer_done) begin
                bm_req               <= 1'b0;
                bm_we                <= 1'b0;
                dma_dack[dma_act_ch] <= 1'b1;
                if (act_tc_hit) begin
                    dma_tc                  <= 1'b1;
                    dma_tc_stat[dma_act_ch] <= 1'b1;
                    if (!act_mode[2])
                        dma_mask[dma_act_ch] <= 1'b1;
                end
                dma_st <= DMA_IDLE;
            end
        end
    end

endmodule
