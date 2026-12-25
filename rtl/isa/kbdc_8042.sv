// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  kbdc_8042.sv -- IBM AT / PS/2 8042 Keyboard & Auxiliary Mouse Controller
//                  Ports 0x60 (Data) & 0x64 (Status/Command), IRQ 1 & IRQ 12.
//
//  Hardware Notes:
//    Command byte resets to 0x00 on the BeBox 8042; Boot ROM initializes it.
//    Supports AT Scancode Set 2 -> Set 1 translation when cmd_byte[6] == 1,
//    and standard 3-byte PS/2 relative mouse streaming on Aux channel.
//
//  References:
//    - IBM Personal System/2 Hardware Interface Technical Reference --
//      Keyboard and Auxiliary Device Controller
//    - BeBox Hardware Reference (Be, Inc., 1996)
//============================================================================

module kbdc_8042 (
    input  logic        clk,
    input  logic        rst,

    // ISA I/O Interface (port 0x60 -> addr_64=0, port 0x64 -> addr_64=1)
    input  logic        cs,
    input  logic        we,
    input  logic        addr_64,
    input  logic  [7:0] wdata,
    output logic  [7:0] rdata,

    // Interrupts & System Reset
    output logic        irq_kbd,    // ISA IRQ 1 & Be IRQ bit 16
    output logic        irq_mouse,  // ISA IRQ 12 & Be IRQ bit 8
    output logic        sys_reset_req,

    // MiSTer HPS PS/2 Input Streams
    //   ps2_key:   [10]=toggle, [9]=pressed, [8]=extended(E0), [7:0]=Set 2 scancode
    //   ps2_mouse: [24]=toggle, [23:16]=dy, [15:8]=dx, [7:0]=flags
    input  logic [10:0] ps2_key,
    input  logic [24:0] ps2_mouse
);

    logic [7:0] cmd_byte;     // [6]=XLAT, [5]=dis_aux, [4]=dis_kbd, [1]=en_irq12, [0]=en_irq1
    logic [7:0] status_reg;   // [5]=MOBF(aux), [4]=INH(1), [3]=A2, [2]=SYS, [1]=IBF, [0]=OBF
    logic [7:0] out_buf;
    logic       out_is_aux;
    logic       out_is_ctrl;
    logic       out_full;

    logic [7:0] pend_ctrl_cmd;
    logic       kbd_arg_pend;
    logic       kbd_arg_is_f0;
    logic       aux_pend_arg;
    logic       kbd_scan_en;
    logic       aux_stream_en;
    logic [1:0] kbd_scset;

    // Reset-free show-ahead MLAB 16-byte queues + staging shifters
    (* ramstyle = "MLAB, no_rw_check" *) logic [7:0] kbd_q [0:15];
    logic [3:0]  kbd_wptr, kbd_rptr;
    logic [4:0]  kbd_cnt;
    (* preserve, dont_merge *) logic [7:0] kbd_q_rd;
    logic [7:0]  kbd_byp_d;
    logic        kbd_byp_v;
    logic [23:0] kbd_stg;
    logic [1:0]  kbd_stg_cnt;

    (* ramstyle = "MLAB, no_rw_check" *) logic [7:0] aux_q [0:15];
    logic [3:0]  aux_wptr, aux_rptr;
    logic [4:0]  aux_cnt;
    (* preserve, dont_merge *) logic [7:0] aux_q_rd;
    logic [7:0]  aux_byp_d;
    logic        aux_byp_v;
    logic [31:0] aux_stg;
    logic [2:0]  aux_stg_cnt;

`ifdef VERILATOR
    initial begin
        for (int i = 0; i < 16; i++) begin
            kbd_q[i] = 8'h00;
            aux_q[i] = 8'h00;
        end
    end
`endif

    logic        prev_key_tog;
    logic        prev_ms_tog;

    // Set 2 -> Set 1 Scancode Translation M10K ROM (1-cycle aligned with ps2_key_d)
    (* ramstyle = "M10K" *) logic [7:0] xlat_rom [0:255];
    logic  [7:0] xlat_q;
    logic [10:0] ps2_key_d;

    initial begin
        for (int i = 0; i < 256; i++)
            xlat_rom[i] = 8'(i);
        xlat_rom[8'h76] = 8'h01; // Esc
        xlat_rom[8'h16] = 8'h02; // 1
        xlat_rom[8'h1E] = 8'h03; // 2
        xlat_rom[8'h26] = 8'h04; // 3
        xlat_rom[8'h25] = 8'h05; // 4
        xlat_rom[8'h2E] = 8'h06; // 5
        xlat_rom[8'h36] = 8'h07; // 6
        xlat_rom[8'h3D] = 8'h08; // 7
        xlat_rom[8'h3E] = 8'h09; // 8
        xlat_rom[8'h46] = 8'h0A; // 9
        xlat_rom[8'h45] = 8'h0B; // 0
        xlat_rom[8'h4E] = 8'h0C; // -
        xlat_rom[8'h55] = 8'h0D; // =
        xlat_rom[8'h66] = 8'h0E; // Backspace
        xlat_rom[8'h0D] = 8'h0F; // Tab
        xlat_rom[8'h15] = 8'h10; // Q
        xlat_rom[8'h1D] = 8'h11; // W
        xlat_rom[8'h24] = 8'h12; // E
        xlat_rom[8'h2D] = 8'h13; // R
        xlat_rom[8'h2C] = 8'h14; // T
        xlat_rom[8'h35] = 8'h15; // Y
        xlat_rom[8'h3C] = 8'h16; // U
        xlat_rom[8'h43] = 8'h17; // I
        xlat_rom[8'h44] = 8'h18; // O
        xlat_rom[8'h4D] = 8'h19; // P
        xlat_rom[8'h54] = 8'h1A; // [
        xlat_rom[8'h5B] = 8'h1B; // ]
        xlat_rom[8'h5A] = 8'h1C; // Enter
        xlat_rom[8'h14] = 8'h1D; // LCtrl
        xlat_rom[8'h1C] = 8'h1E; // A
        xlat_rom[8'h1B] = 8'h1F; // S
        xlat_rom[8'h23] = 8'h20; // D
        xlat_rom[8'h2B] = 8'h21; // F
        xlat_rom[8'h34] = 8'h22; // G
        xlat_rom[8'h33] = 8'h23; // H
        xlat_rom[8'h3B] = 8'h24; // J
        xlat_rom[8'h42] = 8'h25; // K
        xlat_rom[8'h4B] = 8'h26; // L
        xlat_rom[8'h4C] = 8'h27; // ;
        xlat_rom[8'h52] = 8'h28; // '
        xlat_rom[8'h0E] = 8'h29; // `
        xlat_rom[8'h12] = 8'h2A; // LShift
        xlat_rom[8'h5D] = 8'h2B; // backslash
        xlat_rom[8'h1A] = 8'h2C; // Z
        xlat_rom[8'h22] = 8'h2D; // X
        xlat_rom[8'h21] = 8'h2E; // C
        xlat_rom[8'h2A] = 8'h2F; // V
        xlat_rom[8'h32] = 8'h30; // B
        xlat_rom[8'h31] = 8'h31; // N
        xlat_rom[8'h3A] = 8'h32; // M
        xlat_rom[8'h41] = 8'h33; // ,
        xlat_rom[8'h49] = 8'h34; // .
        xlat_rom[8'h4A] = 8'h35; // /
        xlat_rom[8'h59] = 8'h36; // RShift
        xlat_rom[8'h7C] = 8'h37; // KP *
        xlat_rom[8'h11] = 8'h38; // LAlt
        xlat_rom[8'h29] = 8'h39; // Space
        xlat_rom[8'h58] = 8'h3A; // CapsLock
        xlat_rom[8'h05] = 8'h3B; // F1
        xlat_rom[8'h06] = 8'h3C; // F2
        xlat_rom[8'h04] = 8'h3D; // F3
        xlat_rom[8'h0C] = 8'h3E; // F4
        xlat_rom[8'h03] = 8'h3F; // F5
        xlat_rom[8'h0B] = 8'h40; // F6
        xlat_rom[8'h83] = 8'h41; // F7
        xlat_rom[8'h0A] = 8'h42; // F8
        xlat_rom[8'h01] = 8'h43; // F9
        xlat_rom[8'h09] = 8'h44; // F10
        xlat_rom[8'h77] = 8'h45; // NumLock
        xlat_rom[8'h7E] = 8'h46; // ScrollLock
        xlat_rom[8'h6C] = 8'h47; // Home / KP7
        xlat_rom[8'h75] = 8'h48; // Up / KP8
        xlat_rom[8'h7D] = 8'h49; // PgUp / KP9
        xlat_rom[8'h7B] = 8'h4A; // KP -
        xlat_rom[8'h6B] = 8'h4B; // Left / KP4
        xlat_rom[8'h73] = 8'h4C; // KP 5
        xlat_rom[8'h74] = 8'h4D; // Right / KP6
        xlat_rom[8'h79] = 8'h4E; // KP +
        xlat_rom[8'h69] = 8'h4F; // End / KP1
        xlat_rom[8'h72] = 8'h50; // Down / KP2
        xlat_rom[8'h7A] = 8'h51; // PgDn / KP3
        xlat_rom[8'h70] = 8'h52; // Ins / KP0
        xlat_rom[8'h71] = 8'h53; // Del / KP.
        xlat_rom[8'h78] = 8'h57; // F11
        xlat_rom[8'h07] = 8'h58; // F12
    end

    always_ff @(posedge clk) begin
        xlat_q    <= xlat_rom[ps2_key[7:0]];
        ps2_key_d <= ps2_key;
    end

    logic        ibf_busy;
    logic [12:0] ibf_cnt;
    logic [11:0] byte_gap_cnt;
    logic [18:0] irq_retrig_cnt;
    wire         irq_pulse_mute = (irq_retrig_cnt[18:4] == 15'd18750);

    assign status_reg[7:6] = 2'b00;
    assign status_reg[5]   = out_full && !ibf_busy && out_is_aux;
    assign status_reg[4]   = 1'b1; // Keyboard unlocked
    assign status_reg[3]   = (pend_ctrl_cmd != 8'h00);
    assign status_reg[2]   = cmd_byte[2];
    assign status_reg[1]   = ibf_busy;
    assign status_reg[0]   = out_full && !ibf_busy;

    assign rdata     = addr_64 ? status_reg : out_buf;
    assign irq_kbd   = out_full && !ibf_busy && !irq_pulse_mute && !out_is_ctrl && !out_is_aux && cmd_byte[0];
    assign irq_mouse = out_full && !ibf_busy && !irq_pulse_mute && !out_is_ctrl &&  out_is_aux && cmd_byte[1];

    wire kbd_drain_step = !rst && !(cs && we) && (kbd_stg_cnt != 2'd0);
    wire aux_drain_step = !rst && !(cs && we) && (aux_stg_cnt != 3'd0);
    wire kbd_q_we       = kbd_drain_step && !kbd_cnt[4];
    wire aux_q_we       = aux_drain_step && !aux_cnt[4];

    wire out_can_feed   = !rst && !out_full && !ibf_busy && (byte_gap_cnt == 12'd0) &&
                          !(cs && !we && !addr_64) && !(cs && we);
    wire kbd_pop_c      = out_can_feed && (kbd_cnt != 5'd0) && (kbd_stg_cnt == 2'd0) && !cmd_byte[4];
    wire aux_pop_c      = out_can_feed && !kbd_pop_c && (aux_cnt != 5'd0) && (aux_stg_cnt == 3'd0) && !cmd_byte[5];

    wire [3:0] next_kbd_rptr = rst ? 4'd0 : (kbd_pop_c ? (kbd_rptr + 4'd1) : kbd_rptr);
    wire [3:0] next_aux_rptr = rst ? 4'd0 : (aux_pop_c ? (aux_rptr + 4'd1) : aux_rptr);
    wire [7:0] kbd_head_byte = kbd_byp_v ? kbd_byp_d : kbd_q_rd;
    wire [7:0] aux_head_byte = aux_byp_v ? aux_byp_d : aux_q_rd;

    always_ff @(posedge clk) begin
        if (kbd_q_we) kbd_q[kbd_wptr] <= kbd_stg[23:16];
    end

    always_ff @(posedge clk) begin
        if (aux_q_we) aux_q[aux_wptr] <= aux_stg[31:24];
    end

    always_ff @(posedge clk) begin
        kbd_q_rd <= kbd_q[next_kbd_rptr];
        aux_q_rd <= aux_q[next_aux_rptr];
    end

    always_ff @(posedge clk) begin
        sys_reset_req <= 1'b0;

        if (rst) begin
            cmd_byte       <= 8'h00; // Cleared on power-on reset; initialized by BeBox Boot ROM
            out_is_aux     <= 1'b0;
            out_is_ctrl    <= 1'b0;
            out_full       <= 1'b0;
            pend_ctrl_cmd  <= 8'h00;
            kbd_arg_pend   <= 1'b0;
            kbd_arg_is_f0  <= 1'b0;
            aux_pend_arg   <= 1'b0;
            kbd_scan_en    <= 1'b1;
            aux_stream_en  <= 1'b0;
            kbd_scset      <= 2'd2;
            kbd_wptr       <= 4'd0;
            kbd_rptr       <= 4'd0;
            kbd_cnt        <= 5'd0;
            kbd_byp_v      <= 1'b0;
            kbd_stg_cnt    <= 2'd0;
            aux_wptr       <= 4'd0;
            aux_rptr       <= 4'd0;
            aux_cnt        <= 5'd0;
            aux_byp_v      <= 1'b0;
            aux_stg_cnt    <= 3'd0;
            ibf_busy       <= 1'b0;
            ibf_cnt        <= 13'd0;
            byte_gap_cnt   <= 12'd0;
            irq_retrig_cnt <= 19'd0;
            prev_key_tog   <= ps2_key_d[10];
            prev_ms_tog    <= ps2_mouse[24];
        end else begin
            // Drain staging shift registers into single-write-port FIFOs (1 byte/clk)
            kbd_byp_v <= kbd_q_we && (kbd_wptr == next_kbd_rptr);
            if (kbd_q_we && (kbd_wptr == next_kbd_rptr))
                kbd_byp_d <= kbd_stg[23:16];
            aux_byp_v <= aux_q_we && (aux_wptr == next_aux_rptr);
            if (aux_q_we && (aux_wptr == next_aux_rptr))
                aux_byp_d <= aux_stg[31:24];

            if (kbd_drain_step) begin
                kbd_stg     <= {kbd_stg[15:0], 8'h00};
                kbd_stg_cnt <= kbd_stg_cnt - 2'd1;
                if (!kbd_cnt[4]) begin
                    kbd_wptr <= kbd_wptr + 4'd1;
                    kbd_cnt  <= kbd_cnt  + 5'd1;
                end
            end
            if (aux_drain_step) begin
                aux_stg     <= {aux_stg[23:0], 8'h00};
                aux_stg_cnt <= aux_stg_cnt - 3'd1;
                if (!aux_cnt[4]) begin
                    aux_wptr <= aux_wptr + 4'd1;
                    aux_cnt  <= aux_cnt  + 5'd1;
                end
            end

            // Clear IBF after one status poll of 0x64 or ~245 us service timeout
            if (ibf_busy) begin
                if ((cs && !we && addr_64) || ibf_cnt == 13'd0) begin
                    ibf_busy <= 1'b0;
                    ibf_cnt  <= 13'd0;
                end else begin
                    ibf_cnt <= ibf_cnt - 13'd1;
                end
            end

            if (byte_gap_cnt != 12'd0) begin
                byte_gap_cnt <= byte_gap_cnt - 12'd1;
            end

            if (out_full && !ibf_busy && !out_is_ctrl) begin
                if (irq_retrig_cnt == 19'd300015)
                    irq_retrig_cnt <= 19'd0;
                else
                    irq_retrig_cnt <= irq_retrig_cnt + 19'd1;
            end else begin
                irq_retrig_cnt <= 19'd0;
            end

            // 1. CPU read of port 0x60 pops output latch and starts 100 us inter-byte gap
            if (cs && !we && !addr_64) begin
                out_full       <= 1'b0;
                byte_gap_cnt   <= 12'd3000;
                irq_retrig_cnt <= 19'd0;
            end

            // 2. CPU write to port 0x64 (Controller Command) or port 0x60 (Data/Device)
            if (cs && we) begin
                ibf_busy <= 1'b1;
                ibf_cnt  <= 13'd8191;
                if (addr_64) begin
                    pend_ctrl_cmd <= 8'h00;
                    unique case (wdata)
                        8'h20: begin out_buf <= cmd_byte; out_is_aux <= 1'b0; out_is_ctrl <= 1'b1; out_full <= 1'b1; end
                        8'h60, 8'hD1, 8'hD2, 8'hD3, 8'hD4: pend_ctrl_cmd <= wdata;
                        8'hA7: cmd_byte[5] <= 1'b1;
                        8'hA8: cmd_byte[5] <= 1'b0;
                        8'hA9,
                        8'hAB: begin out_buf <= 8'h00; out_is_aux <= 1'b0; out_is_ctrl <= 1'b1; out_full <= 1'b1; end
                        8'hAA: begin
                            // IBM PS/2 8042 self-test: SYS=1, disable KBD/AUX & IRQs, flush queues
                            cmd_byte       <= 8'h34;
                            out_buf        <= 8'h55;
                            out_is_aux     <= 1'b0;
                            out_is_ctrl    <= 1'b1;
                            out_full       <= 1'b1;
                            kbd_scan_en    <= 1'b1;
                            kbd_scset      <= 2'd2;
                            aux_stream_en  <= 1'b0;
                            kbd_arg_pend   <= 1'b0;
                            kbd_arg_is_f0  <= 1'b0;
                            aux_pend_arg   <= 1'b0;
                            kbd_wptr       <= 4'd0;
                            kbd_rptr       <= 4'd0;
                            kbd_cnt        <= 5'd0;
                            kbd_byp_v      <= 1'b0;
                            kbd_stg_cnt    <= 2'd0;
                            aux_wptr       <= 4'd0;
                            aux_rptr       <= 4'd0;
                            aux_cnt        <= 5'd0;
                            aux_byp_v      <= 1'b0;
                            aux_stg_cnt    <= 3'd0;
                            byte_gap_cnt   <= 12'd0;
                            irq_retrig_cnt <= 19'd0;
                        end
                        8'hAD: cmd_byte[4] <= 1'b1;
                        8'hAE: cmd_byte[4] <= 1'b0;
                        8'hFE: sys_reset_req <= 1'b1;
                        default: ;
                    endcase
                end else begin
                    // Port 0x60 write
                    if (pend_ctrl_cmd != 8'h00) begin
                        pend_ctrl_cmd <= 8'h00;
                        unique case (pend_ctrl_cmd)
                            8'h60: cmd_byte <= wdata;
                            8'hD1: if (!wdata[0]) sys_reset_req <= 1'b1;
                            8'hD2: begin out_buf <= wdata; out_is_aux <= 1'b0; out_is_ctrl <= 1'b0; out_full <= 1'b1; end
                            8'hD3: begin out_buf <= wdata; out_is_aux <= 1'b1; out_is_ctrl <= 1'b0; out_full <= 1'b1; end
                            8'hD4: begin
                                // Command sent to PS/2 Mouse
                                cmd_byte[5] <= 1'b0;
                                if (aux_pend_arg) begin
                                    aux_pend_arg <= 1'b0;
                                    aux_stg      <= 32'hFA_00_00_00;
                                    aux_stg_cnt  <= 3'd1;
                                end else begin
                                    unique case (wdata)
                                        8'hE8, 8'hF3: begin aux_pend_arg <= 1'b1; aux_stg <= 32'hFA_00_00_00; aux_stg_cnt <= 3'd1; end
                                        8'hE9: begin aux_stg <= {8'hFA, 2'b00, aux_stream_en, 5'd0, 8'h02, 8'd100}; aux_stg_cnt <= 3'd4; end
                                        8'hF2: begin aux_stg <= 32'hFA_00_00_00; aux_stg_cnt <= 3'd2; end
                                        8'hF4: begin aux_stream_en <= 1'b1; aux_stg <= 32'hFA_00_00_00; aux_stg_cnt <= 3'd1; end
                                        8'hF5, 8'hF6: begin aux_stream_en <= 1'b0; aux_stg <= 32'hFA_00_00_00; aux_stg_cnt <= 3'd1; end
                                        8'hFF: begin aux_stream_en <= 1'b0; aux_stg <= 32'hFA_AA_00_00; aux_stg_cnt <= 3'd3; end
                                        default: begin aux_stg <= 32'hFA_00_00_00; aux_stg_cnt <= 3'd1; end
                                    endcase
                                end
                            end
                            default: ;
                        endcase
                    end else begin
                        // Command sent to AT Keyboard
                        cmd_byte[4] <= 1'b0;
                        if (kbd_arg_pend) begin
                            if (kbd_arg_is_f0 && wdata == 8'h00) begin
                                kbd_stg     <= {8'hFA, 6'd0, kbd_scset, 8'h00};
                                kbd_stg_cnt <= 2'd2;
                            end else begin
                                if (kbd_arg_is_f0) kbd_scset <= wdata[1:0];
                                kbd_stg     <= 24'hFA_00_00;
                                kbd_stg_cnt <= 2'd1;
                            end
                            kbd_arg_pend  <= 1'b0;
                            kbd_arg_is_f0 <= 1'b0;
                        end else begin
                            kbd_arg_pend  <= (wdata == 8'hF0 || wdata == 8'hED || wdata == 8'hF3);
                            kbd_arg_is_f0 <= (wdata == 8'hF0);
                            kbd_stg       <= 24'hFA_00_00;
                            kbd_stg_cnt   <= 2'd1;
                            unique case (wdata)
                                8'hEE: kbd_stg <= 24'hEE_00_00;
                                8'hF2: begin kbd_stg <= {8'hFA, 8'hAB, (cmd_byte[6] ? 8'h41 : 8'h83)}; kbd_stg_cnt <= 2'd3; end
                                8'hF4: kbd_scan_en <= 1'b1;
                                8'hF5: kbd_scan_en <= 1'b0;
                                8'hF6: begin kbd_scan_en <= 1'b1; kbd_scset <= 2'd2; end
                                8'hFF: begin kbd_scan_en <= 1'b1; kbd_scset <= 2'd2; kbd_stg <= 24'hFA_AA_00; kbd_stg_cnt <= 2'd2; end
                                default: ;
                            endcase
                        end
                    end
                end
            end

            // 3. Enqueue incoming MiSTer PS/2 Keyboard Events (1-cycle aligned with xlat_q)
            if ((ps2_key_d[10] != prev_key_tog) && (kbd_stg_cnt == 2'd0) && !(cs && we)) begin
                prev_key_tog <= ps2_key_d[10];
                if (kbd_scan_en && !cmd_byte[4] && !kbd_cnt[4] && (kbd_cnt[3:1] != 3'b111)) begin
                    if (cmd_byte[6]) begin
                        logic [7:0] s1_out;
                        s1_out = ps2_key_d[9] ? xlat_q : (xlat_q | 8'h80);
                        if (ps2_key_d[8]) begin kbd_stg_cnt <= 2'd2; kbd_stg <= {8'hE0, s1_out, 8'h00}; end
                        else              begin kbd_stg_cnt <= 2'd1; kbd_stg <= {s1_out, 16'h0000}; end
                    end else begin
                        if (ps2_key_d[8] && !ps2_key_d[9]) begin kbd_stg_cnt <= 2'd3; kbd_stg <= {8'hE0, 8'hF0, ps2_key_d[7:0]}; end
                        else if (ps2_key_d[8])             begin kbd_stg_cnt <= 2'd2; kbd_stg <= {8'hE0, ps2_key_d[7:0], 8'h00}; end
                        else if (!ps2_key_d[9])            begin kbd_stg_cnt <= 2'd2; kbd_stg <= {8'hF0, ps2_key_d[7:0], 8'h00}; end
                        else                               begin kbd_stg_cnt <= 2'd1; kbd_stg <= {ps2_key_d[7:0], 16'h0000}; end
                    end
                end
            end

            // 4. Enqueue incoming MiSTer PS/2 Relative Mouse Events
            if ((ps2_mouse[24] != prev_ms_tog) && (aux_stg_cnt == 3'd0) && !(cs && we)) begin
                prev_ms_tog <= ps2_mouse[24];
                if (aux_stream_en && !cmd_byte[5] && !aux_cnt[4] && (aux_cnt[3:1] != 3'b111)) begin
                    aux_stg_cnt <= 3'd3;
                    aux_stg     <= {ps2_mouse[7:0] | 8'h08, ps2_mouse[15:8], ps2_mouse[23:16], 8'h00};
                end
            end

            // 5. Feed out_buf when empty, staging idle, and inter-byte gap has elapsed
            if (kbd_pop_c) begin
                out_buf     <= kbd_head_byte;
                out_is_aux  <= 1'b0;
                out_is_ctrl <= 1'b0;
                out_full    <= 1'b1;
                kbd_rptr    <= kbd_rptr + 4'd1;
                kbd_cnt     <= kbd_cnt  - 5'd1;
            end else if (aux_pop_c) begin
                out_buf     <= aux_head_byte;
                out_is_aux  <= 1'b1;
                out_is_ctrl <= 1'b0;
                out_full    <= 1'b1;
                aux_rptr    <= aux_rptr + 4'd1;
                aux_cnt     <= aux_cnt  - 5'd1;
            end
        end
    end

endmodule
