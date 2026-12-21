// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  blinkenlights_hud.sv -- Translucent On-Screen BeBox Dual-16-LED Vertical
//                          Bargraph ("Blinkenlights") + Disk LED HUD Overlay
//
//  Reference:
//    - BeBox Hardware Reference (Be, Inc., 1996 -- Dual 16-LED Front Panel
//      CPU Activity Bargraph at ISA I/O Port 0x0C00)
//============================================================================

module blinkenlights_hud (
    input  logic        clk_vid,
    input  logic        rst,

    // Mode: 0 = Top-Right, 1 = Bottom-Right, 2 = Top-Left, 3 = Off
    input  logic  [1:0] hud_mode,
    input  logic  [7:0] blinkenlights, // [7:4]=Left CPU0 0..15, [3:0]=Right CPU1 0..15
    input  logic        disk_activity,
    input  logic [10:0] screen_w,
    input  logic [10:0] screen_h,

    // Incoming Pixel Stream
    input  logic        ce_in,
    input  logic  [7:0] r_in,
    input  logic  [7:0] g_in,
    input  logic  [7:0] b_in,
    input  logic        hs_in,
    input  logic        vs_in,
    input  logic        de_in,

    // Outgoing Composited Pixel Stream
    output logic        ce_out,
    output logic  [7:0] r_out,
    output logic  [7:0] g_out,
    output logic  [7:0] b_out,
    output logic        hs_out,
    output logic        vs_out,
    output logic        de_out
);

    // Synchronize blinkenlights & disk_activity into clk_vid
    logic [7:0] bl_meta, bl_vid;
    logic       dk_meta, dk_vid;
    logic [1:0] mode_vid;
    logic [10:0] w_vid, h_vid;

    always_ff @(posedge clk_vid) begin
        bl_meta  <= blinkenlights;
        bl_vid   <= bl_meta;
        dk_meta  <= disk_activity;
        dk_vid   <= dk_meta;
        mode_vid <= hud_mode;
        w_vid    <= screen_w;
        h_vid    <= screen_h;
    end

    // Track active X, Y coordinates from DE/VS edges
    logic [10:0] px, py;
    logic        prev_de, prev_vs;

    // HUD Widget Dimensions: 28 px wide x 104 px tall (16 segments x 5px pitch + 12px bezel margins)
    localparam logic [10:0] BOX_W = 11'd28;
    localparam logic [10:0] BOX_H = 11'd104;

    logic [10:0] box_x0, box_y0;
    (* ramstyle = "M10K" *) logic [6:0] hud_y_rom [0:127];
    logic  [6:0] hud_y_q;

    initial begin
        for (int i = 0; i < 128; i++) begin
            if (i < 104) begin
                int ry_off, seg_top, rem6;
                logic bdr, seg;
                ry_off  = (i >= 8) ? (i - 8) : 0;
                seg_top = (ry_off * 43) >> 8;
                rem6    = ry_off - (seg_top * 6);
                bdr     = (i == 0) || (i == 103);
                seg     = (i >= 8 && i < 104) && (rem6 < 4);
                hud_y_rom[i] = {1'b1, bdr, seg, 4'(15 - seg_top)};
            end else begin
                hud_y_rom[i] = 7'd0;
            end
        end
    end

    wire [10:0] ry_diff = py - box_y0;
    wire  [6:0] ry_idx  = (py >= box_y0 && py < (box_y0 + BOX_H)) ? ry_diff[6:0] : 7'd127;
    wire        in_box_y    = hud_y_q[6];
    wire        is_border_y = hud_y_q[5];
    wire        in_seg_y    = hud_y_q[4];
    wire  [3:0] seg_level_y = hud_y_q[3:0];
    wire        _unused_ry  = &{1'b0, ry_diff[10:7]};

    always_ff @(posedge clk_vid) begin
        unique case (mode_vid)
            2'd0: begin // Top-Right
                box_x0 <= (w_vid > BOX_W + 11'd12) ? (w_vid - BOX_W - 11'd12) : 11'd8;
                box_y0 <= 11'd12;
            end
            2'd1: begin // Bottom-Right
                box_x0 <= (w_vid > BOX_W + 11'd12) ? (w_vid - BOX_W - 11'd12) : 11'd8;
                box_y0 <= (h_vid > BOX_H + 11'd12) ? (h_vid - BOX_H - 11'd12) : 11'd8;
            end
            default: begin // Top-Left
                box_x0 <= 11'd12;
                box_y0 <= 11'd12;
            end
        endcase
        hud_y_q <= hud_y_rom[ry_idx];
    end

    always_ff @(posedge clk_vid) begin
        if (rst) begin
            px      <= 11'd0;
            py      <= 11'd0;
            prev_de <= 1'b0;
            prev_vs <= 1'b0;
            ce_out  <= 1'b0;
            r_out   <= 8'h00;
            g_out   <= 8'h00;
            b_out   <= 8'h00;
            hs_out  <= 1'b0;
            vs_out  <= 1'b0;
            de_out  <= 1'b0;
        end else begin
            ce_out <= ce_in;
            if (ce_in) begin
                hs_out  <= hs_in;
                vs_out  <= vs_in;
                de_out  <= de_in;
                prev_de <= de_in;
                prev_vs <= vs_in;

                // Output pixel for current (px, py)
                if (de_in && mode_vid != 2'd3 && in_box_y &&
                    px >= box_x0 && px < (box_x0 + BOX_W)) begin
                    logic [10:0] rx;
                    logic        in_col_l, in_col_r;
                    logic        led_lit, is_disk_led, is_peak_yellow;

                    rx       = px - box_x0;
                    in_col_l = (rx >= 11'd5  && rx <= 11'd11);
                    in_col_r = (rx >= 11'd16 && rx <= 11'd22);

                    is_disk_led    = in_col_r && (seg_level_y == 4'd0);
                    is_peak_yellow = (seg_level_y >= 4'd12);
                    if (is_disk_led)
                        led_lit = dk_vid;
                    else if (in_col_l)
                        led_lit = (bl_vid[7:4] > seg_level_y) || (bl_vid[7:4] == 4'd15 && seg_level_y == 4'd15);
                    else
                        led_lit = (bl_vid[3:0] > seg_level_y) || (bl_vid[3:0] == 4'd15 && seg_level_y == 4'd15);

                    if ((in_col_l || in_col_r) && in_seg_y) begin
                        if (led_lit) begin
                            if (is_disk_led) begin
                                r_out <= 8'hFF; g_out <= 8'h90; b_out <= 8'h10; // Amber disk LED
                            end else if (is_peak_yellow) begin
                                r_out <= 8'hF0; g_out <= 8'hE8; b_out <= 8'h20; // Peak yellow LED
                            end else begin
                                r_out <= 8'h20; g_out <= 8'hE8; b_out <= 8'h38; // Classic BeBox green LED
                            end
                        end else begin
                            // Unlit dark LED segment (75% dark + 25% desktop)
                            r_out <= (r_in >> 2) + 8'h08;
                            g_out <= (g_in >> 2) + 8'h18;
                            b_out <= (b_in >> 2) + 8'h10;
                        end
                    end else if (rx == 11'd0 || rx == (BOX_W - 11'd1) || is_border_y) begin
                        // Subtle BeBox blue border
                        r_out <= (r_in >> 1) + 8'h18;
                        g_out <= (g_in >> 1) + 8'h30;
                        b_out <= (b_in >> 1) + 8'h58;
                    end else begin
                        // 50% translucent BeBox navy bezel background
                        r_out <= (r_in >> 1) + 8'h0A;
                        g_out <= (g_in >> 1) + 8'h16;
                        b_out <= (b_in >> 1) + 8'h2E;
                    end
                end else begin
                    r_out <= r_in;
                    g_out <= g_in;
                    b_out <= b_in;
                end

                // Update X/Y counters
                if (vs_in && !prev_vs) begin
                    px <= 11'd0;
                    py <= 11'd0;
                end else if (de_in) begin
                    px <= px + 11'd1;
                end else if (prev_de && !de_in) begin
                    px <= 11'd0;
                    py <= py + 11'd1;
                end
            end
        end
    end

endmodule
