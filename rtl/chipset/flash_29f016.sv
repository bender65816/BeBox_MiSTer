// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  flash_29f016.sv -- BeBox 16 KB Boot Nub (M10K) + Fujitsu MBM29F016A 2 MB
//                     Flash ROM Controller
//
//  Address decoding (within 0xFF00_0000 .. 0xFFFF_FFFF):
//    0xFFF0_0000 .. 0xFFF0_3FFF : 16 KB Write-Protected Boot Nub (16 M10Ks)
//    0xFFF0_4000 .. 0xFFFF_FFFF : Main Flash ROM (backed by DDR3 Flash region
//    0xFF00_0000 .. 0xFFEF_FFFF   at DDR3 byte 0x2440_0000 / word 29'h0488_0000,
//                                 where offset 0 of bootmain.rom/r3.rom maps at
//                                 physical 0xFFF0_4000 on BeBox)
//
//  References:
//    - Fujitsu MBM29F016A 16M (2M x 8) Flash Memory Datasheet (JEDEC ID 04h/ADh)
//    - BeBox Hardware Reference (Be, Inc., 1996 -- Boot Nub & Flash Memory Map)
//============================================================================

module flash_29f016 (
    input  logic        clk,
    input  logic        rst,

    // Firmware / OSD Loader (clk_sys):
    //   bootnub_wr : writes byte at bootnub_addr[13:0] into on-chip 16KB M10K
    input  logic        bootnub_wr,
    input  logic [13:0] bootnub_addr,
    input  logic  [7:0] bootnub_din,

    // 64-bit 60x Bus Slave Interface (0xFF00_0000 .. 0xFFFF_FFFF)
    input  logic        req,
    input  logic        we,
    input  logic [31:0] paddr,
    input  logic        burst4,
    input  logic  [7:0] be,
    input  logic [63:0] wdata,
    output logic        ack,
    output logic        rvalid,
    output logic [63:0] rdata,

    // Backing Store Interface to DDR3 Controller (for 2 MB Main Flash)
    output logic        ext_req,
    output logic        ext_we,
    output logic [20:0] ext_offset,   // 2 MB byte offset (8-byte aligned [20:3])
    output logic        ext_burst4,
    output logic  [7:0] ext_be,
    output logic [63:0] ext_wdata,
    input  logic        ext_ack,
    input  logic        ext_rvalid,
    input  logic [63:0] ext_rdata
);

    // -----------------------------------------------------------------------
    // 16 KB On-Chip M10K Boot Nub (2048 x 64-bit Big-Endian)
    // -----------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [63:0] nub_ram [0:2047];

    wire is_nub = (paddr[31:14] == 18'h3FFC0); // 0xFFF0_0000 .. 0xFFF0_3FFF

    // BeBox ROM / Flash physical memory map (BeBox Hardware Reference & Boot Nub):
    //   0xFFF0_0000 .. 0xFFF0_3FFF : 16 KB Boot Nub (on-chip M10K)
    //   0xFFF0_4000 .. 0xFFFF_FFFF : Fujitsu MBM29F016A main Flash window (offset 0x000000
    //                                of bootmain.rom / r3.rom maps at physical 0xFFF0_4000)
    wire [20:0] flash_off = (paddr >= 32'hFFF0_4000) ? (21'(paddr - 32'hFFF0_4000)) : paddr[20:0];

    // MBM29F016A JEDEC Command FSM
    typedef enum logic [2:0] {
        FL_READ    = 3'd0,
        FL_UNLOCK1 = 3'd1,
        FL_UNLOCK2 = 3'd2,
        FL_AUTOSEL = 3'd3,
        FL_ERASE1  = 3'd4,
        FL_ERASE2  = 3'd5,
        FL_PROG    = 3'd6
    } flash_cmd_t;

    flash_cmd_t cmd_state;

    // Nub synchronous read &burst FSM
    typedef enum logic [1:0] {
        NUB_IDLE  = 2'd0,
        NUB_READ  = 2'd1,
        NUB_EXT   = 2'd2
    } nub_st_t;

    nub_st_t     st;
    logic [10:0] nub_ridx;
    logic  [1:0] nub_beats_left;
    logic [63:0] nub_q;
    logic        nub_q_valid;

    wire [10:0] nub_rd_addr = (st == NUB_IDLE && req && is_nub && !we) ? paddr[13:3] : nub_ridx;

    always_ff @(posedge clk) begin
        for (int b = 0; b < 8; b++) begin
            if (bootnub_wr && (bootnub_addr[2:0] == 3'(7 - b)))
                nub_ram[bootnub_addr[13:3]][b*8 +: 8] <= bootnub_din;
        end
        nub_q <= nub_ram[nub_rd_addr];
    end

    // Extract active write byte & byte address from 64-bit big-endian write
    logic  [7:0] wr_byte;
    logic  [2:0] wr_lane_off;
    always_comb begin
        wr_byte     = 8'h00;
        wr_lane_off = 3'd0;
        for (int i = 7; i >= 0; i--) begin
            if (be[7 - i]) begin
                wr_lane_off = 3'(i);
                wr_byte     = wdata[(7 - i)*8 +: 8];
            end
        end
    end
    wire [20:0] wr_flash_byte_addr = {flash_off[20:3], wr_lane_off};

    // Auto-select readback word (0x04 = Fujitsu, 0xAD = MBM29F016A, 0x00 = unprotected sector)
    wire [63:0] autosel_dw = {4{8'h04, 8'hAD}};
    assign ext_wdata = wdata;
    assign ext_be    = ext_we ? be : 8'hFF;

    always_ff @(posedge clk) begin
        nub_q_valid <= 1'b0;
        ack         <= 1'b0;

        if (rst) begin
            st             <= NUB_IDLE;
            cmd_state      <= FL_READ;
            nub_ridx       <= 11'd0;
            nub_beats_left <= 2'd0;
            ext_req        <= 1'b0;
            ext_we         <= 1'b0;
            ext_offset     <= 21'd0;
            ext_burst4     <= 1'b0;
        end else begin
            unique case (st)
                NUB_IDLE: begin
                    if (req) begin
                        if (is_nub) begin
                            if (we) begin
                                ack <= 1'b1; // Boot Nub is hardware write-protected!
                            end else begin
                                nub_ridx       <= paddr[13:3] + 11'd1;
                                nub_beats_left <= burst4 ? 2'd3 : 2'd0;
                                nub_q_valid    <= 1'b1;
                                st             <= burst4 ? NUB_READ : NUB_IDLE;
                            end
                        end else if (we) begin
                            // MBM29F016A command sequence
                            if (cmd_state == FL_PROG) begin
                                cmd_state  <= FL_READ;
                                ext_req    <= 1'b1;
                                ext_we     <= 1'b1;
                                ext_offset <= {flash_off[20:3], 3'b000};
                                ext_burst4 <= 1'b0;
                                st         <= NUB_EXT;
                            end else begin
                                ack <= 1'b1;
                                if (wr_byte == 8'hF0) begin
                                    cmd_state <= FL_READ;
                                end else begin
                                    unique case (cmd_state)
                                        FL_READ, FL_AUTOSEL: begin
                                            if (wr_flash_byte_addr[14:0] == 15'h5555 && wr_byte == 8'hAA)
                                                cmd_state <= FL_UNLOCK1;
                                        end
                                        FL_UNLOCK1: begin
                                            if (wr_flash_byte_addr[14:0] == 15'h2AAA && wr_byte == 8'h55)
                                                cmd_state <= FL_UNLOCK2;
                                            else
                                                cmd_state <= FL_READ;
                                        end
                                        FL_UNLOCK2: begin
                                            if (wr_flash_byte_addr[14:0] == 15'h5555) begin
                                                unique case (wr_byte)
                                                    8'h90:   cmd_state <= FL_AUTOSEL;
                                                    8'hA0:   cmd_state <= FL_PROG;
                                                    8'h80:   cmd_state <= FL_ERASE1;
                                                    default: cmd_state <= FL_READ;
                                                endcase
                                            end else begin
                                                cmd_state <= FL_READ;
                                            end
                                        end
                                        FL_ERASE1: begin
                                            if (wr_flash_byte_addr[14:0] == 15'h5555 && wr_byte == 8'hAA)
                                                cmd_state <= FL_ERASE2;
                                            else
                                                cmd_state <= FL_READ;
                                        end
                                        FL_ERASE2: begin
                                            cmd_state <= FL_READ;
                                        end
                                        default: cmd_state <= FL_READ;
                                    endcase
                                end
                            end
                        end else begin
                            // Main Flash Read
                            ext_req        <= 1'b1;
                            ext_we         <= 1'b0;
                            ext_offset     <= burst4 ? {flash_off[20:5], 5'b00000} : {flash_off[20:3], 3'b000};
                            ext_burst4     <= burst4;
                            nub_beats_left <= burst4 ? 2'd3 : 2'd0;
                            st             <= NUB_EXT;
                        end
                    end
                end

                NUB_READ: begin
                    nub_ridx    <= nub_ridx + 11'd1;
                    nub_q_valid <= 1'b1;
                    if (nub_beats_left == 2'd1)
                        st <= NUB_IDLE;
                    nub_beats_left <= nub_beats_left - 2'd1;
                end

                NUB_EXT: begin
                    if (ext_we) begin
                        if (ext_ack) begin
                            ext_req <= 1'b0;
                            ext_we  <= 1'b0;
                            ack     <= 1'b1;
                            st      <= NUB_IDLE;
                        end
                    end else if (ext_rvalid) begin
                        ext_req <= 1'b0;
                        if (nub_beats_left == 2'd0)
                            st <= NUB_IDLE;
                        else
                            nub_beats_left <= nub_beats_left - 2'd1;
                    end
                end

                default: st <= NUB_IDLE;
            endcase
        end
    end

    assign rvalid = nub_q_valid | (st == NUB_EXT && !ext_we && ext_rvalid);
    assign rdata  = nub_q_valid ? nub_q : ((cmd_state == FL_AUTOSEL) ? autosel_dw : ext_rdata);

endmodule
