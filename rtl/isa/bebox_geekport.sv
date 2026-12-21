// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  bebox_geekport.sv -- BeBox I/O Board GeekPort, MAX186 12-bit SPI ADC,
//                       4-Joystick Analog/Button Mux, MAX505 Quad DAC & IR
//
//  Note: Z86E08 infrared controller ports (ISA 0x368..0x36A) return an idle
//        0x00 register stub.
//
//  References:
//    - BeBox Hardware Reference (Be, Inc., 1996 -- GeekPort, A2D, D2A & Joystick)
//    - Maxim MAX186 Low-Power 8-Channel Serial 12-Bit ADC Datasheet
//    - Maxim MAX505 Quad 8-Bit Voltage-Output DAC Datasheet
//============================================================================

module bebox_geekport (
    input  logic        clk,
    input  logic        rst,

    input  logic        io_cs,
    input  logic        io_we,
    input  logic [15:0] io_port,
    input  logic  [7:0] io_wdata,
    output logic  [7:0] io_rdata,
    output logic        io_handled,

    output logic        irq_adc,      // Be IRQ bit 3
    output logic        irq_geekport, // Be IRQ bit 2
    output logic        irq_ir,       // Be IRQ bit 4

    // Up to 4 MiSTer Gamepads ([3:0] = R,L,D,U; [4]=Btn1, [5]=Btn2; analog=[15:8] Y, [7:0] X signed -127..+127)
    input  logic [31:0] joystick_0,
    input  logic [31:0] joystick_1,
    input  logic [31:0] joystick_2,
    input  logic [31:0] joystick_3,
    input  logic [15:0] joy_analog_0,
    input  logic [15:0] joy_analog_1,
    input  logic [15:0] joy_analog_2,
    input  logic [15:0] joy_analog_3
);

    logic [15:0] adc_ctrl;
    logic  [7:0] adc_res_hi;
    logic        adc_res_lo_f;
    logic  [5:0] adc_timer;
    logic        adc_done;
    logic  [7:0] adc_rate;
    logic [15:0] geek_oe;
    logic [15:0] joy_mux;
    logic  [7:0] dac_regs [0:3];
    logic  [7:0] geek_gpa, geek_gpb;

    assign irq_adc      = 1'b0;
    assign irq_geekport = 1'b0;
    assign irq_ir       = 1'b0;

    // Maxim MAX186 SEL[2:0] single-ended channel decode (MAX186 Datasheet Table 2)
    wire [2:0] adc_ch     = {adc_ctrl[5], adc_ctrl[4], adc_ctrl[6]};
    wire [2:0] joy_ax_sel = {adc_ch[0], joy_mux[9:8]};

    // Single shared joystick axis selector + 12-bit converter (replaces 8 parallel instances)
    logic signed [7:0] sel_ana;
    logic              sel_neg, sel_pos;
    always_comb begin
        unique case (joy_ax_sel)
            3'd0: begin sel_ana = joy_analog_0[7:0];  sel_neg = joystick_0[1]; sel_pos = joystick_0[0]; end
            3'd1: begin sel_ana = joy_analog_0[15:8]; sel_neg = joystick_0[3]; sel_pos = joystick_0[2]; end
            3'd2: begin sel_ana = joy_analog_1[7:0];  sel_neg = joystick_1[1]; sel_pos = joystick_1[0]; end
            3'd3: begin sel_ana = joy_analog_1[15:8]; sel_neg = joystick_1[3]; sel_pos = joystick_1[2]; end
            3'd4: begin sel_ana = joy_analog_2[7:0];  sel_neg = joystick_2[1]; sel_pos = joystick_2[0]; end
            3'd5: begin sel_ana = joy_analog_2[15:8]; sel_neg = joystick_2[3]; sel_pos = joystick_2[2]; end
            3'd6: begin sel_ana = joy_analog_3[7:0];  sel_neg = joystick_3[1]; sel_pos = joystick_3[0]; end
            3'd7: begin sel_ana = joy_analog_3[15:8]; sel_neg = joystick_3[3]; sel_pos = joystick_3[2]; end
        endcase
    end

    wire [7:0] sel_axis_hi = (sel_neg && !sel_pos) ? 8'h10 :
                             (sel_pos && !sel_neg) ? 8'hF0 :
                                                     {~sel_ana[7], sel_ana[6:0]};

    // Active-low GeekPort joystick button register at ISA 0x397 (BeBox Hardware Reference)
    wire [7:0] joy_buttons_n = ~{
        joystick_2[5], // bit 7: P3 B2
        joystick_3[5], // bit 6: P4 B2
        joystick_3[4], // bit 5: P4 B1
        joystick_2[4], // bit 4: P3 B1
        joystick_0[5], // bit 3: P1 B2
        joystick_1[5], // bit 2: P2 B2
        joystick_1[4], // bit 1: P2 B1
        joystick_0[4]  // bit 0: P1 B1
    };

    // Big-endian PowerPC 16-bit ISA GeekPort / A2D register decode (BeBox Hardware Reference:
    // 0x360 = ADC control low byte, 0x361 = ADC status/control high byte [bit 3 = conversion done]):
    always_comb begin
        io_handled = 1'b1;
        io_rdata   = 8'hFF;
        unique case (io_port)
            16'h0360: io_rdata = adc_ctrl[7:0];
            16'h0361: io_rdata = (adc_ctrl[15:8] & ~8'h08) | (adc_done ? 8'h08 : 8'h00);
            16'h0362: io_rdata = {adc_res_hi[3:0], {4{adc_res_lo_f}}};
            16'h0363: io_rdata = {4'h0, adc_res_hi[7:4]};
            16'h0364: io_rdata = adc_rate;
            16'h0366: io_rdata = geek_oe[7:0];
            16'h0367: io_rdata = geek_oe[15:8];
            16'h0368, 16'h0369, 16'h036A: io_rdata = 8'h00; // Z86E08 IR idle stub
            16'h036E: io_rdata = joy_mux[7:0];
            16'h036F: io_rdata = joy_mux[15:8];
            16'h0390, 16'h0391, 16'h0392, 16'h0393: io_rdata = dac_regs[io_port[1:0]];
            16'h0394: io_rdata = geek_gpa;
            16'h0395: io_rdata = geek_gpb;
            16'h0397: io_rdata = joy_buttons_n;
            default:  io_handled = 1'b0;
        endcase
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            adc_ctrl     <= 16'd0;
            adc_res_hi   <= 8'h00;
            adc_res_lo_f <= 1'b0;
            adc_timer    <= 6'd0;
            adc_done     <= 1'b0;
            adc_rate     <= 8'h00;
            geek_oe      <= 16'd0;
            joy_mux      <= 16'd0;
            dac_regs[0]<= 8'h00; dac_regs[1]<= 8'h00; dac_regs[2]<= 8'h00; dac_regs[3]<= 8'h00;
            geek_gpa     <= 8'h00;
            geek_gpb     <= 8'h00;
        end else begin
            if (adc_timer != 6'd0) begin
                if (adc_timer == 6'd1) begin
                    if (adc_ch[2:1] == 2'b10) begin
                        adc_res_hi   <= sel_axis_hi;
                        adc_res_lo_f <= 1'b0;
                    end else if (adc_ch == 3'd6) begin
                        adc_res_hi   <= 8'hFF; // Rev 5 I/O board ID pulled high
                        adc_res_lo_f <= 1'b1;
                    end else begin
                        adc_res_hi   <= 8'h00;
                        adc_res_lo_f <= 1'b0;
                    end
                    adc_done <= 1'b1;
                end
                adc_timer <= adc_timer - 6'd1;
            end

            if (io_cs && io_we) begin
                unique case (io_port)
                    16'h0360: begin
                        adc_ctrl[7:0] <= io_wdata;
                        adc_done      <= 1'b0;
                        adc_timer     <= 6'd24; // ~0.5 us SPI conversion delay
                    end
                    16'h0361: adc_ctrl[15:8] <= io_wdata;
                    16'h0364: adc_rate       <= io_wdata;
                    16'h0366: geek_oe[7:0]   <= io_wdata;
                    16'h0367: geek_oe[15:8]  <= io_wdata;
                    16'h036E: joy_mux[7:0]   <= io_wdata;
                    16'h036F: joy_mux[15:8]  <= io_wdata;
                    16'h0390, 16'h0391, 16'h0392, 16'h0393: dac_regs[io_port[1:0]] <= io_wdata;
                    16'h0394: geek_gpa <= io_wdata;
                    16'h0395: geek_gpb <= io_wdata;
                    default: ;
                endcase
            end
        end
    end

endmodule
