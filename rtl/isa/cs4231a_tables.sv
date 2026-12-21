// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  cs4231a_tables.sv -- ITU-T G.711 u-Law/A-Law & IMA ADPCM Helpers + Step ROM
//
//  References:
//    - Crystal Semiconductor CS4231A Parallel Interface Multimedia Audio Codec Datasheet
//    - ITU-T Recommendation G.711 (Pulse Code Modulation of Voice Frequencies)
//    - IMA Digital Audio Focus and Technical Working Groups, Recommended Practices
//      for Enhancing Digital Audio Compatibility in Multimedia Systems (Rev 3.00)
//============================================================================

package cs4231a_pkg;

    function automatic logic signed [15:0] sat16(input logic signed [23:0] val);
        if (val > 24'sd32767)       return 16'sd32767;
        else if (val < -24'sd32768) return $signed(16'h8000);
        else                        return val[15:0];
    endfunction

    // 4-entry 1.5 dB Q1.15 mantissa LUT:
    //   0:  0.0 dB = 32767
    //   1: -1.5 dB = 27571
    //   2: -3.0 dB = 23197
    //   3: -4.5 dB = 19519
    function automatic logic signed [17:0] db1p5_mantissa(input logic [1:0] rem);
        unique case (rem)
            2'd0: return 18'sd32767;
            2'd1: return 18'sd27571;
            2'd2: return 18'sd23197;
            2'd3: return 18'sd19519;
        endcase
    endfunction

    // ITU-T G.711 u-Law -> 16-bit signed linear PCM
    function automatic logic signed [15:0] ulaw_to_pcm16(input logic [7:0] u_in);
        logic [7:0]  u;
        logic [2:0]  exp;
        logic [15:0] mant_sh;
        logic signed [15:0] mag;
        u       = ~u_in;
        exp     = u[6:4];
        mant_sh = ({8'd0, 3'b001, u[3:0], 1'b1} << exp);
        mag     = $signed((mant_sh - 16'd33) << 2);
        return u[7] ? -mag : mag;
    endfunction

    // 16-bit signed linear PCM -> ITU-T G.711 u-Law (is_alaw=0) or A-Law (is_alaw=1)
    function automatic logic [7:0] pcm16_to_g711(
        input logic signed [15:0] pcm,
        input logic               is_alaw
    );
        logic        neg;
        logic [15:0] abs16;
        logic [13:0] u_sum;
        logic [12:0] mag;
        logic  [2:0] exp;
        logic  [3:0] mant;
        neg   = pcm[15];
        abs16 = neg ? ((pcm == $signed(16'h8000)) ? 16'd32767 : 16'(-pcm)) : 16'(pcm);
        u_sum = {1'b0, abs16[14:2]} + 14'd33;
        mag   = is_alaw ? {abs16[14:3], 1'b0} : (u_sum[13] ? 13'h1FFF : u_sum[12:0]);
        if      (mag[12]) exp = 3'd7;
        else if (mag[11]) exp = 3'd6;
        else if (mag[10]) exp = 3'd5;
        else if (mag[9])  exp = 3'd4;
        else if (mag[8])  exp = 3'd3;
        else if (mag[7])  exp = 3'd2;
        else if (mag[6])  exp = 3'd1;
        else              exp = 3'd0;
        unique case (exp)
            3'd0: mant = is_alaw ? mag[5:2] : mag[4:1];
            3'd1: mant = mag[5:2];
            3'd2: mant = mag[6:3];
            3'd3: mant = mag[7:4];
            3'd4: mant = mag[8:5];
            3'd5: mant = mag[9:6];
            3'd6: mant = mag[10:7];
            3'd7: mant = mag[11:8];
        endcase
        return is_alaw ? ({~neg, exp, mant} ^ 8'h55) : ~{neg, exp, mant};
    endfunction

    // ITU-T G.711 A-Law -> 16-bit signed linear PCM
    function automatic logic signed [15:0] alaw_to_pcm16(input logic [7:0] a_in);
        logic [7:0]  a;
        logic [2:0]  exp;
        logic [15:0] mag16;
        a   = a_in ^ 8'h55;
        exp = a[6:4];
        if (exp == 3'd0)
            mag16 = {8'd0, a[3:0], 4'b1000};
        else
            mag16 = ({7'd0, 1'b1, a[3:0], 4'b1000} << (exp - 3'd1));
        return a[7] ? $signed(mag16) : -$signed(mag16);
    endfunction

    // IMA ADPCM index update (clamped 0..88)
    function automatic logic [6:0] ima_next_index(input logic [6:0] idx, input logic [3:0] nib);
        logic signed [8:0] delta;
        logic signed [8:0] nxt;
        unique case (nib[2:0])
            3'd4:    delta = 9'sd2;
            3'd5:    delta = 9'sd4;
            3'd6:    delta = 9'sd6;
            3'd7:    delta = 9'sd8;
            default: delta = -9'sd1;
        endcase
        nxt = $signed({2'b00, idx}) + delta;
        if (nxt < 9'sd0)       return 7'd0;
        else if (nxt > 9'sd88) return 7'd88;
        else                   return nxt[6:0];
    endfunction

    // IMA ADPCM predictor update from 4-bit nibble and current step size
    function automatic logic signed [15:0] ima_decode_nibble(
        input logic signed [15:0] pred,
        input logic        [15:0] step,
        input logic         [3:0] nib
    );
        logic        [15:0] diff;
        logic signed [17:0] sum;
        diff = {3'd0, step[15:3]};
        if (nib[0]) diff = diff + {2'd0, step[15:2]};
        if (nib[1]) diff = diff + {1'b0, step[15:1]};
        if (nib[2]) diff = diff + step;
        if (nib[3])
            sum = 18'(pred) - $signed({2'b00, diff});
        else
            sum = 18'(pred) + $signed({2'b00, diff});
        if (sum > 18'sd32767)       return 16'sd32767;
        else if (sum < -18'sd32768) return $signed(16'h8000);
        else                        return sum[15:0];
    endfunction

    // IMA ADPCM 16-bit PCM -> 4-bit nibble quantizer (divider-free)
    function automatic logic [3:0] ima_encode_nibble(
        input logic signed [15:0] sample,
        input logic signed [15:0] pred,
        input logic        [15:0] step
    );
        logic signed [16:0] diff;
        logic        [15:0] adiff;
        logic         [3:0] nib;
        diff   = 17'(sample) - 17'(pred);
        nib[3] = diff[16];
        adiff  = diff[16] ? 16'(-diff) : 16'(diff);
        nib[2] = 1'b0;
        nib[1] = 1'b0;
        nib[0] = 1'b0;
        if (adiff >= step) begin
            nib[2] = 1'b1;
            adiff  = adiff - step;
        end
        if (adiff >= {1'b0, step[15:1]}) begin
            nib[1] = 1'b1;
            adiff  = adiff - {1'b0, step[15:1]};
        end
        if (adiff >= {2'd0, step[15:2]}) begin
            nib[0] = 1'b1;
        end
        return nib;
    endfunction

endpackage

// Dual-read synchronous M10K ROM holding the 89-entry IMA ADPCM step table
module cs4231a_ima_step_rom (
    input  logic        clk,
    input  logic  [6:0] addr_a,
    output logic [15:0] step_a,
    input  logic  [6:0] addr_b,
    output logic [15:0] step_b
);

    (* ramstyle = "M10K" *) logic [15:0] rom [0:127];

    initial begin
        for (int i = 0; i < 128; i++) rom[i] = 16'd7;
        rom[ 0] = 16'd7;     rom[ 1] = 16'd8;     rom[ 2] = 16'd9;     rom[ 3] = 16'd10;
        rom[ 4] = 16'd11;    rom[ 5] = 16'd12;    rom[ 6] = 16'd13;    rom[ 7] = 16'd14;
        rom[ 8] = 16'd16;    rom[ 9] = 16'd17;    rom[10] = 16'd19;    rom[11] = 16'd21;
        rom[12] = 16'd23;    rom[13] = 16'd25;    rom[14] = 16'd28;    rom[15] = 16'd31;
        rom[16] = 16'd34;    rom[17] = 16'd37;    rom[18] = 16'd41;    rom[19] = 16'd45;
        rom[20] = 16'd50;    rom[21] = 16'd55;    rom[22] = 16'd60;    rom[23] = 16'd66;
        rom[24] = 16'd73;    rom[25] = 16'd80;    rom[26] = 16'd88;    rom[27] = 16'd97;
        rom[28] = 16'd107;   rom[29] = 16'd118;   rom[30] = 16'd130;   rom[31] = 16'd143;
        rom[32] = 16'd157;   rom[33] = 16'd173;   rom[34] = 16'd190;   rom[35] = 16'd209;
        rom[36] = 16'd230;   rom[37] = 16'd253;   rom[38] = 16'd279;   rom[39] = 16'd307;
        rom[40] = 16'd337;   rom[41] = 16'd371;   rom[42] = 16'd408;   rom[43] = 16'd449;
        rom[44] = 16'd494;   rom[45] = 16'd544;   rom[46] = 16'd598;   rom[47] = 16'd658;
        rom[48] = 16'd724;   rom[49] = 16'd796;   rom[50] = 16'd876;   rom[51] = 16'd963;
        rom[52] = 16'd1060;  rom[53] = 16'd1166;  rom[54] = 16'd1282;  rom[55] = 16'd1411;
        rom[56] = 16'd1552;  rom[57] = 16'd1707;  rom[58] = 16'd1878;  rom[59] = 16'd2066;
        rom[60] = 16'd2272;  rom[61] = 16'd2499;  rom[62] = 16'd2749;  rom[63] = 16'd3024;
        rom[64] = 16'd3327;  rom[65] = 16'd3660;  rom[66] = 16'd4026;  rom[67] = 16'd4428;
        rom[68] = 16'd4871;  rom[69] = 16'd5358;  rom[70] = 16'd5894;  rom[71] = 16'd6484;
        rom[72] = 16'd7132;  rom[73] = 16'd7845;  rom[74] = 16'd8630;  rom[75] = 16'd9493;
        rom[76] = 16'd10442; rom[77] = 16'd11487; rom[78] = 16'd12635; rom[79] = 16'd13899;
        rom[80] = 16'd15289; rom[81] = 16'd16818; rom[82] = 16'd18500; rom[83] = 16'd20350;
        rom[84] = 16'd22385; rom[85] = 16'd24623; rom[86] = 16'd27086; rom[87] = 16'd29794;
        rom[88] = 16'd32767;
    end

    always_ff @(posedge clk) begin
        step_a <= rom[addr_a];
        step_b <= rom[addr_b];
    end

endmodule

// True dual-port 512x16 M10K ROM for ITU-T G.711 u-Law (0..255) & A-Law (256..511) expansion
module cs4231a_g711_expand_rom
    import cs4231a_pkg::*;
(
    input  logic               clk,
    input  logic         [8:0] addr_a, // {is_alaw, code[7:0]}
    output logic signed [15:0] pcm_a,
    input  logic         [8:0] addr_b,
    output logic signed [15:0] pcm_b
);

    (* ramstyle = "M10K" *) logic [15:0] rom [0:511];

    initial begin
        for (int i = 0; i < 256; i++) begin
            rom[i]       = ulaw_to_pcm16(8'(i));
            rom[256 + i] = alaw_to_pcm16(8'(i));
        end
    end

    always_ff @(posedge clk) begin
        pcm_a <= $signed(rom[addr_a]);
        pcm_b <= $signed(rom[addr_b]);
    end

endmodule

// Synchronous 16Kx8 M10K ROM for ITU-T G.711 u-Law & A-Law compression
module cs4231a_g711_compress_rom
    import cs4231a_pkg::*;
(
    input  logic               clk,
    input  logic               is_alaw,
    input  logic signed [15:0] pcm,
    output logic         [7:0] code_out
);

    (* ramstyle = "M10K" *) logic [7:0] rom [0:16383];
    logic [7:0] rom_q;
    logic       neg_q;

    initial begin
        for (int i = 0; i < 4096; i++) begin
            rom[i]         = pcm16_to_g711($signed({1'b0, 1'b0, 12'(i), 2'b00}), 1'b0);
            rom[4096 + i]  = pcm16_to_g711($signed({1'b0, 1'b1, 12'(i), 2'b00}), 1'b0);
            rom[8192 + i]  = pcm16_to_g711($signed({1'b0, 1'b0, 12'(i), 2'b00}), 1'b1);
            rom[12288 + i] = pcm16_to_g711($signed({1'b0, 1'b1, 12'(i), 2'b00}), 1'b1);
        end
    end

    wire        neg   = pcm[15];
    wire [14:0] mag15 = neg ? ((pcm == $signed(16'h8000)) ? 15'h7FFF : (15'd0 - pcm[14:0])) : pcm[14:0];
    wire        _unused_mag = &{1'b0, mag15[1:0]};

    always_ff @(posedge clk) begin
        rom_q <= rom[{is_alaw, mag15[14:2]}];
        neg_q <= neg;
    end

    assign code_out = rom_q ^ {neg_q, 7'd0};

endmodule
