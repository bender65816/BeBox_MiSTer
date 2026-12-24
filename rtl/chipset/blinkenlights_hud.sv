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

    // Synchronize reset, blinkenlights, disk_activity & screen geometry into clk_vid
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic        rst_meta;
    logic        rst_vid;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic  [7:0] bl_meta;
    logic  [7:0] bl_vid;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic        dk_meta;
    logic        dk_vid;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic  [1:0] mode_meta;
    logic  [1:0] mode_vid;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [10:0] w_meta, h_meta;
    logic [10:0] w_vid, h_vid;

    always_ff @(posedge clk_vid) begin
        rst_meta  <= rst;
        rst_vid   <= rst_meta;
        bl_meta   <= blinkenlights;
        bl_vid    <= bl_meta;
        dk_meta   <= disk_activity;
        dk_vid    <= dk_meta;
        mode_meta <= hud_mode;
        mode_vid  <= mode_meta;
        w_meta    <= screen_w;
        w_vid     <= w_meta;
        h_meta    <= screen_h;
        h_vid     <= h_meta;
    end

    // Track active X, Y coordinates from DE/VS edges
    logic [10:0] px, py;
    logic        prev_de, prev_vs;

    // Symmetrical HUD Widget: 23 px wide x 86 px tall
    //   X: 1px border + 3px margin + 6px CPU0 bar + 3px gap + 6px CPU1 bar + 3px margin + 1px border = 23px
    //   Y: 1px border + 3px margin + (16 x 3px LEDs + 15 x 2px gaps = 78px) + 3px margin + 1px border = 86px
    localparam logic [10:0] BOX_W   = 11'd23;
    localparam logic [10:0] BOX_H   = 11'd86;
    localparam logic [10:0] EDGE_PAD = 11'd8;

    logic [10:0] box_x0, box_y0;
    (* ramstyle = "M10K" *) logic [6:0] hud_y_rom [0:127];
    logic  [6:0] hud_y_q;

    initial begin
        for (int i = 0; i < 128; i++) begin
            if (i < 86) begin
                int ry_off, seg_top, rem5;
                logic bdr, in_area, seg;
                bdr     = (i == 0) || (i == 85);
                in_area = (i >= 4) && (i < 82);
                ry_off  = in_area ? (i - 4) : 0;
                seg_top = (ry_off * 205) >> 10;
                rem5    = ry_off - (seg_top * 5);
                seg     = in_area && (rem5 < 3);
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
                box_x0 <= (w_vid > BOX_W + EDGE_PAD) ? (w_vid - BOX_W - EDGE_PAD) : EDGE_PAD;
                box_y0 <= EDGE_PAD;
            end
            2'd1: begin // Bottom-Right
                box_x0 <= (w_vid > BOX_W + EDGE_PAD) ? (w_vid - BOX_W - EDGE_PAD) : EDGE_PAD;
                box_y0 <= (h_vid > BOX_H + EDGE_PAD) ? (h_vid - BOX_H - EDGE_PAD) : EDGE_PAD;
            end
            default: begin // Top-Left
                box_x0 <= EDGE_PAD;
                box_y0 <= EDGE_PAD;
            end
        endcase
        hud_y_q <= hud_y_rom[ry_idx];
    end

    always_ff @(posedge clk_vid) begin
        if (rst_vid) begin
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
                    in_col_l = (rx >= 11'd4  && rx <= 11'd9);
                    in_col_r = (rx >= 11'd13 && rx <= 11'd18);

                    is_disk_led    = in_col_r && (seg_level_y == 4'd0);
                    is_peak_yellow = (seg_level_y >= 4'd12);
                    if (is_disk_led)
                        led_lit = dk_vid;
                    else if (in_col_l)
                        led_lit = (bl_vid[7:4] > seg_level_y) || (bl_vid[7:4] == 4'd15 && seg_level_y == 4'd15);
                    else
                        led_lit = (bl_vid[3:0] >= seg_level_y);

                    if (rx == 11'd0 || rx == (BOX_W - 11'd1) || is_border_y) begin
                        // Subtle BeBox blue border
                        r_out <= (r_in >> 1) + 8'h18;
                        g_out <= (g_in >> 1) + 8'h30;
                        b_out <= (b_in >> 1) + 8'h58;
                    end else if ((in_col_l || in_col_r) && in_seg_y) begin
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
