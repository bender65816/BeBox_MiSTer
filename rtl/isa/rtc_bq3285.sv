// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  rtc_bq3285.sv -- Benchmarq bq3285 / MC146818A Real-Time Clock + 114B NVRAM
//                   ISA Ports 0x70..0x77 (even=index, odd/0x71/0x74=data),
//                   IRQ 8 & Be Interrupt Source bit 15.
//
//  References:
//    - Benchmarq bq3285 / Motorola MC146818A Real-Time Clock Datasheet
//    - BeBox Hardware Reference (Be, Inc., 1996)
//============================================================================

module rtc_bq3285 #(
    parameter int CLK_HZ = 33_333_333
)(
    input  logic        clk,
    input  logic        pwr_rst,
    input  logic        rst,

    // ISA I/O Interface (0x70..0x77)
    input  logic        cs,
    input  logic        we,
    input  logic  [2:0] addr,
    input  logic  [7:0] wdata,
    output logic  [7:0] rdata,

    output logic        irq,

    // MiSTer HPS Real-Time Clock Seed (MSM6242B BCD format, bit 64 toggles on update)
    input  logic [64:0] rtc_hps,

    // Persistent 128-byte CMOS NVRAM backup interface
    input  logic        nv_rd_en,
    input  logic        nv_we,
    input  logic        nv_clr_alrm,
    input  logic  [6:0] nv_addr,
    input  logic  [7:0] nv_wdata,
    output logic  [7:0] nv_rdata,
    output logic        cmos_dirty_stb
);

    logic [6:0] idx;
    // Active timekeeping & control registers; non-ticked regs 1,3,5,6 live in cmos_ram M10K
    logic [7:0] rtc_sec, rtc_min, rtc_hr, rtc_dow, rtc_dom, rtc_mon, rtc_yr;
    logic [6:0] rtc_reg_a; // bit 7 UIP is asserted 244 us prior to 1 Hz update
    logic [7:0] rtc_reg_b;
    logic [3:0] rtc_reg_c; // {IRQF, PF, AF, UF} = bits [7:4]
    logic [3:0] rtc_alrm_v; // written flags for M10K-backed regs 1, 3, 5, 6
    logic [2:0] rtc_inc_st; // 0=idle, 1=sec, 2=min, 3=hr, 4=dom, 5=mon, 6=yr
    logic       prev_hps_tog;

    (* ramstyle = "M10K" *) logic [7:0] cmos_ram [0:127];
    logic [7:0] cmos_q;
    logic       cmos_byp_v;
    logic [7:0] cmos_byp_d;
    logic [7:0] isa_cmos_hold_q;
    logic       nv_pend_we;
    logic [6:0] nv_pend_addr;
    logic [7:0] nv_pend_data;
    logic [6:0] nv_addr_q;
    logic       nv_hold_v;
    logic [7:0] nv_hold_q;
    logic       nv_refetch_q;

    initial begin
        for (int i = 0; i < 128; i++) cmos_ram[i] = 8'h00;
        cmos_ram[50] = 8'h20;
        cmos_ram[63] = 8'h20;
    end

    function automatic logic [7:0] bcd_to_bin(input logic [7:0] v);
        return ({1'b0, v[7:4], 3'b000} + {3'b000, v[7:4], 1'b0}) + {4'd0, v[3:0]};
    endfunction

    function automatic logic [7:0] fmt_hps_field(input logic [7:0] bcd_v, input logic bin_mode);
        return bin_mode ? bcd_to_bin(bcd_v) : bcd_v;
    endfunction

    function automatic logic [7:0] fmt_hps_hr(
        input logic [7:0] bcd_hr,
        input logic       bin_mode,
        input logic       mode_24h
    );
        logic [7:0] h_bin, h12_bin, h12_bcd;
        h_bin = bcd_to_bin(bcd_hr);
        if (mode_24h) begin
            return bin_mode ? h_bin : bcd_hr;
        end else begin
            h12_bin = (h_bin == 8'd0) ? 8'd12 : ((h_bin > 8'd12) ? (h_bin - 8'd12) : h_bin);
            h12_bcd = (h12_bin >= 8'd10) ? (8'h10 | (h12_bin - 8'd10)) : h12_bin;
            return {(h_bin >= 8'd12), (bin_mode ? h12_bin[6:0] : h12_bcd[6:0])};
        end
    endfunction

    // 32.768 kHz 0-ppm fractional NCO for periodic interrupt & 1 Hz timekeeping
    localparam bit          RTC_FAST   = (CLK_HZ <= 32_768);
    localparam logic [25:0] RTC_32K_HZ = 26'd32_768;
    localparam logic [25:0] RTC_THR    = RTC_FAST ? 26'd1 : (26'(CLK_HZ) - RTC_32K_HZ);
    logic [25:0] nco_32k;
    logic [14:0] tick_cnt;

    wire is_index_port = (addr == 3'd0) || (addr == 3'd2) || (addr == 3'd6);
    wire idx_is_alrm   = (idx == 7'd1) || (idx == 7'd3) || (idx == 7'd5) || (idx == 7'd6);
    wire idx_in_cmos   = (idx >= 7'd14) || idx_is_alrm;
    wire [1:0] alrm_slot = (idx == 7'd1) ? 2'd0 : (idx == 7'd3) ? 2'd1 : (idx == 7'd5) ? 2'd2 : 2'd3;

    wire       isa_cmos_wr = !rst && cs && we && !is_index_port && idx_in_cmos;
    wire       isa_idx_wr  = !rst && cs && we && is_index_port;
    wire       do_nv_wr    = !isa_cmos_wr && (nv_we || nv_pend_we);
    wire [6:0] nv_wr_addr  = nv_we ? nv_addr  : nv_pend_addr;
    wire [7:0] nv_wr_data  = nv_we ? nv_wdata : nv_pend_data;

    wire       mem_wr    = isa_cmos_wr | do_nv_wr;
    wire [6:0] mem_waddr = isa_cmos_wr ? idx   : nv_wr_addr;
    wire [7:0] mem_wdata = isa_cmos_wr ? wdata : nv_wr_data;
    wire [6:0] isa_raddr = (cs && we && is_index_port) ? wdata[6:0] : idx;
    wire [6:0] mem_raddr = (nv_rd_en && !isa_idx_wr) ? nv_addr : isa_raddr;

    assign cmos_dirty_stb = isa_cmos_wr;

    always_ff @(posedge clk) begin
        if (mem_wr)
            cmos_ram[mem_waddr] <= mem_wdata;
        cmos_q <= cmos_ram[mem_raddr];
    end

    // Shared BCD/binary calendar incrementer stepped across states 1..6 at 1 Hz
    wire [7:0] mon_bin    = rtc_reg_b[2] ? rtc_mon : bcd_to_bin(rtc_mon);
    wire [7:0] yr_bin     = rtc_reg_b[2] ? rtc_yr  : bcd_to_bin(rtc_yr);
    wire       is_30d_mon = (mon_bin == 8'd4) || (mon_bin == 8'd6) || (mon_bin == 8'd9) || (mon_bin == 8'd11);
    wire [7:0] dom_max    = (mon_bin == 8'd2) ? ((yr_bin[1:0] == 2'b00) ? (rtc_reg_b[2] ? 8'd29 : 8'h29)
                                                                        : (rtc_reg_b[2] ? 8'd28 : 8'h28)) :
                            is_30d_mon        ? (rtc_reg_b[2] ? 8'd30 : 8'h30) :
                                                (rtc_reg_b[2] ? 8'd31 : 8'h31);

    logic [7:0] inc_cur, inc_max, inc_wrap_val;
    always_comb begin
        unique case (rtc_inc_st)
            3'd1: begin inc_cur = rtc_sec; inc_max = rtc_reg_b[2] ? 8'd59  : 8'h59; inc_wrap_val = 8'h00; end
            3'd2: begin inc_cur = rtc_min; inc_max = rtc_reg_b[2] ? 8'd59  : 8'h59; inc_wrap_val = 8'h00; end
            3'd3: begin inc_cur = rtc_hr;  inc_max = rtc_reg_b[2] ? 8'd23  : 8'h23; inc_wrap_val = 8'h00; end
            3'd4: begin inc_cur = rtc_dom; inc_max = dom_max;                       inc_wrap_val = 8'h01; end
            3'd5: begin inc_cur = rtc_mon; inc_max = rtc_reg_b[2] ? 8'd12  : 8'h12; inc_wrap_val = 8'h01; end
            default: begin
                  inc_cur = rtc_yr;  inc_max = rtc_reg_b[2] ? 8'hFF  : 8'h99; inc_wrap_val = 8'h00;
            end
        endcase
    end

    wire       inc_wrap = (inc_cur >= inc_max);
    wire [7:0] inc_next = inc_wrap ? inc_wrap_val :
                          (!rtc_reg_b[2] && (inc_cur[3:0] == 4'd9)) ? {inc_cur[7:4] + 4'd1, 4'd0} :
                                                                       (inc_cur + 8'd1);

    wire [6:0] hr12_11     = rtc_reg_b[2] ? 7'd11 : 7'h11;
    wire [6:0] hr12_12     = rtc_reg_b[2] ? 7'd12 : 7'h12;
    wire [6:0] hr12_inc    = (!rtc_reg_b[2] && (rtc_hr[3:0] == 4'd9)) ? {rtc_hr[6:4] + 3'd1, 4'd0}
                                                                       : (rtc_hr[6:0] + 7'd1);
    wire [7:0] hr_next_val = rtc_reg_b[1] ? inc_next :
                             (rtc_hr[6:0] == hr12_11) ? {~rtc_hr[7], hr12_12} :
                             (rtc_hr[6:0] >= hr12_12) ? { rtc_hr[7], 7'h01}   :
                                                        { rtc_hr[7], hr12_inc};
    wire       hr_wrap_day = rtc_reg_b[1] ? inc_wrap : ((rtc_hr[6:0] == hr12_11) && rtc_hr[7]);

    wire       osc_div_rst = (rtc_reg_a[6:5] == 2'b11);
    wire       rtc_uip     = !rtc_reg_b[7] && !osc_div_rst &&
                             ((tick_cnt >= 15'd32760) || (rtc_inc_st != 3'd0));

    assign irq = rtc_reg_c[3];

    wire [7:0] cmos_live = cmos_byp_v ? cmos_byp_d : cmos_q;
    wire [7:0] cmos_val  = nv_rd_en ? isa_cmos_hold_q : cmos_live;
    assign     nv_rdata  = (nv_addr_q == 7'd13) ? {4'hA, rtc_alrm_v} : (nv_hold_v ? nv_hold_q : cmos_q);

    always_comb begin
        if (is_index_port) begin
            rdata = {1'b0, idx};
        end else begin
            unique case (idx)
                7'd0:  rdata = rtc_sec;
                7'd2:  rdata = rtc_min;
                7'd4:  rdata = rtc_hr;
                7'd7:  rdata = rtc_dom;
                7'd8:  rdata = rtc_mon;
                7'd9:  rdata = rtc_yr;
                7'd10: rdata = {rtc_uip, rtc_reg_a};
                7'd11: rdata = rtc_reg_b;
                7'd12: rdata = {rtc_reg_c, 4'h0};
                7'd13: rdata = 8'h80; // Reg D: VRT=1
                7'd1, 7'd3, 7'd5, 7'd6:
                       rdata = rtc_alrm_v[alrm_slot] ? cmos_val : ((idx == 7'd6) ? rtc_dow : 8'h00);
                default: rdata = cmos_val;
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (pwr_rst) begin
            rtc_alrm_v   <= 4'b0000;
            nv_pend_we   <= 1'b0;
            nv_pend_addr <= 7'd0;
            nv_pend_data <= 8'h00;
            nv_addr_q    <= 7'd0;
            nv_hold_v    <= 1'b0;
            nv_hold_q    <= 8'h00;
            nv_refetch_q <= 1'b0;
        end else begin
            nv_addr_q <= nv_addr;

            if (isa_cmos_wr && nv_we) begin
                nv_pend_we   <= 1'b1;
                nv_pend_addr <= nv_addr;
                nv_pend_data <= nv_wdata;
            end else if (do_nv_wr) begin
                nv_pend_we <= 1'b0;
            end

            if (nv_clr_alrm) begin
                rtc_alrm_v <= 4'b0000;
            end else begin
                if (isa_cmos_wr && idx_is_alrm)
                    rtc_alrm_v[alrm_slot] <= 1'b1;
                if (do_nv_wr && (nv_wr_addr == 7'd13))
                    rtc_alrm_v <= (nv_wr_data[7:4] == 4'hA) ? nv_wr_data[3:0] : 4'b0000;
            end

            if (!nv_rd_en) begin
                nv_hold_v    <= 1'b0;
                nv_refetch_q <= 1'b0;
            end else if (isa_idx_wr) begin
                if (nv_addr == nv_addr_q && !nv_refetch_q) begin
                    nv_hold_q <= nv_hold_v ? nv_hold_q : cmos_q;
                    nv_hold_v <= 1'b1;
                end else begin
                    nv_refetch_q <= 1'b1;
                end
            end else if (nv_addr != nv_addr_q || nv_refetch_q) begin
                nv_hold_v    <= 1'b0;
                nv_refetch_q <= 1'b0;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (pwr_rst) begin
            idx             <= 7'd0;
            nco_32k         <= 26'd0;
            tick_cnt        <= 15'd0;
            prev_hps_tog    <= (rtc_hps[39:24] != 16'd0) ? ~rtc_hps[64] : rtc_hps[64];
            cmos_byp_v      <= 1'b0;
            cmos_byp_d      <= 8'h00;
            isa_cmos_hold_q <= 8'h00;
            rtc_inc_st      <= 3'd0;
            // Fallback date/time when unseeded: 1996-12-16 12:00:00 (Mon), 24h BCD mode
            rtc_sec         <= 8'h00;
            rtc_min         <= 8'h00;
            rtc_hr          <= 8'h12;
            rtc_dow         <= 8'h02;
            rtc_dom         <= 8'h16;
            rtc_mon         <= 8'h12;
            rtc_yr          <= 8'h96;
            rtc_reg_a       <= 7'h26; // 32.768 kHz osc, 1.024 kHz periodic default
            rtc_reg_b       <= 8'h02; // 24-hour BCD mode
            rtc_reg_c       <= 4'h0;
        end else begin
            // Multi-cycle 1 Hz shared BCD/binary calendar increment
            if (rtc_inc_st != 3'd0) begin
                unique case (rtc_inc_st)
                    3'd1: begin
                        rtc_sec    <= inc_next;
                        rtc_inc_st <= inc_wrap ? 3'd2 : 3'd0;
                    end
                    3'd2: begin
                        rtc_min    <= inc_next;
                        rtc_inc_st <= inc_wrap ? 3'd3 : 3'd0;
                    end
                    3'd3: begin
                        rtc_hr     <= hr_next_val;
                        if (hr_wrap_day)
                            rtc_dow <= (rtc_dow >= 8'd7) ? 8'd1 : (rtc_dow + 8'd1);
                        rtc_inc_st <= hr_wrap_day ? 3'd4 : 3'd0;
                    end
                    3'd4: begin
                        rtc_dom    <= inc_next;
                        rtc_inc_st <= inc_wrap ? 3'd5 : 3'd0;
                    end
                    3'd5: begin
                        rtc_mon    <= inc_next;
                        rtc_inc_st <= inc_wrap ? 3'd6 : 3'd0;
                    end
                    default: begin
                        rtc_yr     <= inc_next;
                        rtc_inc_st <= 3'd0;
                    end
                endcase
            end

            // 32.768 kHz Periodic & 1 Hz Calendar Tick (0-ppm fractional NCO, active across warm rst)
            if (osc_div_rst) begin
                nco_32k  <= 26'd0;
                tick_cnt <= 15'd0;
            end else if (RTC_FAST || (nco_32k >= RTC_THR)) begin
                logic [14:0] next_tc, edge_bits;
                logic        pf_hit;
                nco_32k   <= RTC_FAST ? 26'd0 : (nco_32k - RTC_THR);
                next_tc    = tick_cnt + 15'd1;
                tick_cnt  <= next_tc;
                edge_bits  = (~tick_cnt) & next_tc;

                unique case (rtc_reg_a[3:0])
                    4'd0:  pf_hit = 1'b0;
                    4'd1:  pf_hit = edge_bits[7];
                    4'd2:  pf_hit = edge_bits[8];
                    4'd3:  pf_hit = edge_bits[2];
                    4'd4:  pf_hit = edge_bits[3];
                    4'd5:  pf_hit = edge_bits[4];
                    4'd6:  pf_hit = edge_bits[5];
                    4'd7:  pf_hit = edge_bits[6];
                    4'd8:  pf_hit = edge_bits[7];
                    4'd9:  pf_hit = edge_bits[8];
                    4'd10: pf_hit = edge_bits[9];
                    4'd11: pf_hit = edge_bits[10];
                    4'd12: pf_hit = edge_bits[11];
                    4'd13: pf_hit = edge_bits[12];
                    4'd14: pf_hit = edge_bits[13];
                    4'd15: pf_hit = edge_bits[14];
                endcase

                if (!rst && pf_hit) begin
                    rtc_reg_c[2] <= 1'b1;
                    if (rtc_reg_b[6]) rtc_reg_c[3] <= 1'b1;
                end

                // 1 Hz update when 15-bit counter wraps (32768 ticks)
                if (next_tc == 15'd0 && !rtc_reg_b[7]) begin
                    if (!rst) begin
                        rtc_reg_c[0] <= 1'b1; // UF
                        if (rtc_reg_b[4]) rtc_reg_c[3] <= 1'b1;
                    end
                    rtc_inc_st <= 3'd1;
                end
            end else begin
                nco_32k <= nco_32k + RTC_32K_HZ;
            end

            // Seed from MiSTer HPS RTC when updated (captured even during warm/boot rst hold)
            if (rtc_hps[64] != prev_hps_tog) begin
                prev_hps_tog <= rtc_hps[64];
                tick_cnt     <= 15'd0;
                rtc_inc_st   <= 3'd0;
                rtc_sec      <= fmt_hps_field(rtc_hps[7:0],   rtc_reg_b[2]);
                rtc_min      <= fmt_hps_field(rtc_hps[15:8],  rtc_reg_b[2]);
                rtc_hr       <= fmt_hps_hr   (rtc_hps[23:16], rtc_reg_b[2], rtc_reg_b[1]);
                rtc_dom      <= fmt_hps_field(rtc_hps[31:24], rtc_reg_b[2]);
                rtc_mon      <= fmt_hps_field(rtc_hps[39:32], rtc_reg_b[2]);
                rtc_yr       <= fmt_hps_field(rtc_hps[47:40], rtc_reg_b[2]);
                rtc_dow      <= {5'd0, rtc_hps[50:48]} + 8'd1;
            end

            if (rst) begin
                // bq3285 RESET# clears interrupt enables/flags & SQWE while preserving timekeeping
                idx             <= 7'd0;
                cmos_byp_v      <= 1'b0;
                cmos_byp_d      <= 8'h00;
                isa_cmos_hold_q <= 8'h00;
                rtc_reg_b[7:3]  <= 5'b00000;
                rtc_reg_c       <= 4'h0;
            end else begin
                cmos_byp_v <= isa_cmos_wr || (!nv_rd_en && do_nv_wr && (nv_wr_addr == idx));
                if (isa_cmos_wr)
                    cmos_byp_d <= wdata;
                else if (do_nv_wr && (nv_wr_addr == idx))
                    cmos_byp_d <= nv_wr_data;

                if (isa_cmos_wr)
                    isa_cmos_hold_q <= wdata;
                else if (!nv_rd_en || nv_refetch_q)
                    isa_cmos_hold_q <= cmos_live;

                // Reading Reg C clears interrupt flags
                if (cs && !we && !is_index_port && idx == 7'd12) begin
                    rtc_reg_c <= 4'h0;
                end

                // ISA Writes
                if (cs && we) begin
                    if (is_index_port) begin
                        idx <= wdata[6:0];
                    end else begin
                        unique case (idx)
                            7'd0:  rtc_sec   <= wdata;
                            7'd2:  rtc_min   <= wdata;
                            7'd4:  rtc_hr    <= wdata;
                            7'd6:  rtc_dow   <= wdata;
                            7'd7:  rtc_dom   <= wdata;
                            7'd8:  rtc_mon   <= wdata;
                            7'd9:  rtc_yr    <= wdata;
                            7'd10: rtc_reg_a <= wdata[6:0];
                            7'd11: begin
                                rtc_reg_b    <= wdata;
                                if (wdata[7])
                                    rtc_inc_st <= 3'd0;
                                rtc_reg_c[3] <= (rtc_reg_c[2] & wdata[6]) | (rtc_reg_c[1] & wdata[5]) | (rtc_reg_c[0] & wdata[4]);
                            end
                            default: ;
                        endcase
                    end
                end
            end
        end
    end

endmodule
