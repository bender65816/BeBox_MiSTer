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
    input  logic        rst,

    // ISA I/O Interface (0x70..0x77)
    input  logic        cs,
    input  logic        we,
    input  logic  [2:0] addr,
    input  logic  [7:0] wdata,
    output logic  [7:0] rdata,

    output logic        irq,

    // MiSTer HPS Real-Time Clock Seed (MSM6242B BCD format, bit 64 toggles on update)
    input  logic [64:0] rtc_hps
);

    logic [6:0] idx;
    // Active timekeeping & control registers; non-ticked regs 1,3,5,6 live in cmos_ram M10K
    logic [7:0] rtc_sec, rtc_min, rtc_hr, rtc_dom, rtc_mon, rtc_yr;
    logic [6:0] rtc_reg_a; // bit 7 UIP is read-only 0
    logic [7:0] rtc_reg_b;
    logic [3:0] rtc_reg_c; // {IRQF, PF, AF, UF} = bits [7:4]
    logic [3:0] rtc_alrm_v; // written flags for M10K-backed regs 1, 3, 5, 6
    logic [1:0] rtc_inc_st; // 0=idle, 1=sec, 2=min, 3=hour (1 shared bcd_inc!)
    logic       prev_hps_tog;

    (* ramstyle = "M10K" *) logic [7:0] cmos_ram [0:127];
    logic [7:0] cmos_q;
    logic       cmos_byp_v;
    logic [7:0] cmos_byp_d;

    initial begin
        for (int i = 0; i < 128; i++) cmos_ram[i] = 8'h00;
        cmos_ram[50] = 8'h19;
    end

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

    wire       cmos_wr    = rst || (cs && we && !is_index_port && idx_in_cmos);
    wire [6:0] cmos_waddr = rst ? 7'd50 : idx;
    wire [7:0] cmos_wdata = rst ? 8'h19 : wdata;
    wire [6:0] cmos_raddr = (cs && we && is_index_port) ? wdata[6:0] : idx;

    always_ff @(posedge clk) begin
        if (cmos_wr)
            cmos_ram[cmos_waddr] <= cmos_wdata;
        cmos_q <= cmos_ram[cmos_raddr];
    end

    // Single shared BCD/binary incrementer stepped over 3 cycles at 1 Hz
    wire [7:0] inc_cur   = (rtc_inc_st == 2'd1) ? rtc_sec : (rtc_inc_st == 2'd2) ? rtc_min : rtc_hr;
    wire [7:0] inc_max   = (rtc_inc_st == 2'd3) ? (rtc_reg_b[2] ? 8'd23 : 8'h23)
                                                : (rtc_reg_b[2] ? 8'd59 : 8'h59);
    wire       inc_wrap  = (inc_cur >= inc_max);
    wire [7:0] inc_next  = inc_wrap ? 8'h00 :
                           (!rtc_reg_b[2] && (inc_cur[3:0] == 4'd9)) ? {inc_cur[7:4] + 4'd1, 4'd0} :
                                                                        (inc_cur + 8'd1);

    assign irq = rtc_reg_c[3];

    wire [7:0] cmos_val = cmos_byp_v ? cmos_byp_d : cmos_q;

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
                7'd10: rdata = {1'b0, rtc_reg_a};
                7'd11: rdata = rtc_reg_b;
                7'd12: rdata = {rtc_reg_c, 4'h0};
                7'd13: rdata = 8'h80; // Reg D: VRT=1
                7'd1, 7'd3, 7'd5, 7'd6:
                       rdata = rtc_alrm_v[alrm_slot] ? cmos_val : ((idx == 7'd6) ? 8'h02 : 8'h00);
                default: rdata = cmos_val;
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            idx          <= 7'd0;
            nco_32k      <= 26'd0;
            tick_cnt     <= 15'd0;
            prev_hps_tog <= rtc_hps[64];
            cmos_byp_v   <= 1'b0;
            cmos_byp_d   <= 8'h00;
            rtc_alrm_v   <= 4'b0000;
            rtc_inc_st   <= 2'd0;
            // Default date/time: 1996-12-16 12:00:00, 24h BCD mode
            rtc_sec      <= 8'h00;
            rtc_min      <= 8'h00;
            rtc_hr       <= 8'h12;
            rtc_dom      <= 8'h16;
            rtc_mon      <= 8'h12;
            rtc_yr       <= 8'h96;
            rtc_reg_a    <= 7'h26; // 32.768 kHz osc, 1.024 kHz periodic default
            rtc_reg_b    <= 8'h02; // 24-hour BCD mode
            rtc_reg_c    <= 4'h0;
        end else begin
            cmos_byp_v <= (cs && we && !is_index_port && idx_in_cmos);
            if (cs && we && !is_index_port && idx_in_cmos)
                cmos_byp_d <= wdata;

            // Seed from MiSTer HPS RTC when updated
            if (rtc_hps[64] != prev_hps_tog) begin
                prev_hps_tog <= rtc_hps[64];
                rtc_sec <= rtc_hps[7:0];
                rtc_min <= rtc_hps[15:8];
                rtc_hr  <= rtc_hps[23:16];
                rtc_dom <= rtc_hps[31:24];
                rtc_mon <= rtc_hps[39:32];
                rtc_yr  <= rtc_hps[47:40];
            end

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
                        7'd7:  rtc_dom   <= wdata;
                        7'd8:  rtc_mon   <= wdata;
                        7'd9:  rtc_yr    <= wdata;
                        7'd10: rtc_reg_a <= wdata[6:0];
                        7'd11: begin
                            rtc_reg_b    <= wdata;
                            rtc_reg_c[3] <= (rtc_reg_c[2] & wdata[6]) | (rtc_reg_c[1] & wdata[5]) | (rtc_reg_c[0] & wdata[4]);
                        end
                        7'd1, 7'd3, 7'd5, 7'd6: rtc_alrm_v[alrm_slot] <= 1'b1;
                        default: ;
                    endcase
                end
            end

            // Multi-cycle 1 Hz shared BCD/binary calendar increment
            if (rtc_inc_st != 2'd0) begin
                unique case (rtc_inc_st)
                    2'd1: begin
                        rtc_sec    <= inc_next;
                        rtc_inc_st <= inc_wrap ? 2'd2 : 2'd0;
                    end
                    2'd2: begin
                        rtc_min    <= inc_next;
                        rtc_inc_st <= inc_wrap ? 2'd3 : 2'd0;
                    end
                    default: begin
                        rtc_hr     <= inc_next;
                        rtc_inc_st <= 2'd0;
                    end
                endcase
            end

            // 32.768 kHz Periodic & 1 Hz Calendar Tick (0-ppm fractional NCO)
            if (RTC_FAST || (nco_32k >= RTC_THR)) begin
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

                if (pf_hit) begin
                    rtc_reg_c[2] <= 1'b1;
                    if (rtc_reg_b[6]) rtc_reg_c[3] <= 1'b1;
                end

                // 1 Hz update when 15-bit counter wraps (32768 ticks)
                if (next_tc == 15'd0 && !rtc_reg_b[7]) begin
                    rtc_reg_c[0] <= 1'b1; // UF
                    if (rtc_reg_b[4]) rtc_reg_c[3] <= 1'b1;
                    rtc_inc_st   <= 2'd1;
                end
            end else begin
                nco_32k <= nco_32k + RTC_32K_HZ;
            end
        end
    end

endmodule
