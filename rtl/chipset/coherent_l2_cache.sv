// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  coherent_l2_cache.sv -- 128 KB On-Chip M10K Unified Write-Back Coherent L2
//
//  Geometry (default LINES_LOG2 = 12 -> 4096 lines x 32 bytes = 128 KB):
//    - Direct-mapped 128 KB (4096 sets x 32B = 16,384 x 64-bit in 128 M10Ks +
//      4096 x 12-bit tag + dirty bit in 6 M10Ks + 4096 valid flip-flops).
//    - Direct-mapped 128 KB (8x larger than each CPU's 16 KB L1!) has zero
//      way-mux on the 64-bit data read path for maximum Fmax and minimum ALMs!
//    - Backs up to 256 MB Main DRAM (28-bit byte address paddr[27:0]) in DDR3.
//
//  References:
//    - MPC105 PCI Bridge/Memory Controller User's Manual (Motorola MPC105UM/AD,
//      Ch. 5/6 Secondary Cache & 60x Bus Coherency)
//    - MPC603e & EC603e RISC Microprocessor User's Manual (Motorola MPC603EUM/AD)
//============================================================================

module coherent_l2_cache #(
    parameter int LINES_LOG2 = 12 // 12 = 128 KB (4096 x 32B), 11 = 64 KB (2048 x 32B)
)(
    input  logic        clk,
    input  logic        rst,

    // 64-bit Coherent RAM Slave Port (from MPC105 60x/DMA Arbiter)
    input  logic        req,
    input  logic        we,
    input  logic [27:0] addr,       // 256 MB physical DRAM byte address
    input  logic        burst4,     // 1 = 4-beat 32B read burst, 0 = 1-beat 64b read/write
    input  logic  [7:0] be,
    input  logic [63:0] wdata,
    output logic        ack,        // Write accepted
    output logic        rvalid,     // Read beat valid
    output logic [63:0] rdata,

    // Backing 64-bit DDR3 Master Port (4-beat 32B bursts at DDR3 byte 0x3000_0000 = word 29'h0600_0000)
    input  logic        mem_busy,
    output logic        mem_rd,
    output logic        mem_we,
    output logic  [7:0] mem_burstcnt,
    output logic [28:0] mem_addr,   // 64-bit word address
    output logic  [7:0] mem_be,
    output logic [63:0] mem_wdata,
    input  logic        mem_rvalid,
    input  logic [63:0] mem_rdata,

    // Warm-reset dirty write-back flush & physical 0x3010..0x3017 magic clear
    input  logic        flush_req,
    input  logic        flush_clr_magic,
    output logic        flush_done
);

    localparam int NUM_LINES = 1 << LINES_LOG2;
    localparam int NUM_DW    = NUM_LINES * 4;
    localparam int TAG_BITS  = 28 - (LINES_LOG2 + 5); // 28 - 17 = 11 bits for 128 KB over 256 MB
    localparam int GRP_SHIFT = (LINES_LOG2 >= 4) ? 4 : 0;
    localparam int GRP_BITS  = LINES_LOG2 - GRP_SHIFT;
    localparam int NUM_GRPS  = 1 << GRP_BITS;
    localparam logic [LINES_LOG2-1:0] GRP_STEP = LINES_LOG2'(1) << GRP_SHIFT;
    localparam logic [LINES_LOG2-1:0] GRP_MASK = GRP_STEP - LINES_LOG2'(1);

    // Pure M10K arrays (no async reset; L2_INIT sweeps tag_ram valid bits on rst)
    (* ramstyle = "M10K" *) logic [TAG_BITS+1:0] tag_ram  [0:NUM_LINES-1]; // {valid, dirty, tag[TAG_BITS-1:0]}
    (* ramstyle = "M10K" *) logic [63:0]         data_ram [0:NUM_DW-1];

    typedef enum logic [3:0] {
        L2_IDLE        = 4'd0,
        L2_LOOKUP      = 4'd1,
        L2_HIT_BRST    = 4'd2,
        L2_WB_PREP     = 4'd3,
        L2_WB_SEND     = 4'd4,
        L2_FILL_REQ    = 4'd5,
        L2_FILL_WAIT   = 4'd6,
        L2_REPLAY      = 4'd7,
        L2_INIT        = 4'd8,
        L2_WR_HIT      = 4'd9,
        L2_FLUSH_SCAN  = 4'd10,
        L2_FLUSH_TAG   = 4'd11,
        L2_FLUSH_CHK   = 4'd12,
        L2_FLUSH_MAGIC = 4'd13
    } l2_state_t;

    l2_state_t            state;
    logic [LINES_LOG2-1:0] init_idx;
    logic                  init_done;
    logic [NUM_GRPS-1:0]   grp_dirty_bm;
    logic                  flush_active;
    logic                  flush_clr_lat;
    logic                  flush_at_end;
    logic                  flush_done_r;
    (* maxfan = 32 *) logic [27:0] req_addr_r;
    logic        req_we_r, req_burst4_r;
    logic  [7:0] req_be_r;
    logic [63:0] req_wdata_r;
    logic  [1:0] beat_cnt;
    logic [TAG_BITS-1:0] victim_tag_r;

    wire [LINES_LOG2-1:0] req_line = req_addr_r[5 +: LINES_LOG2];
    wire [TAG_BITS-1:0]   req_tag  = req_addr_r[27 -: TAG_BITS];
    wire [GRP_BITS-1:0]   req_grp  = req_line[LINES_LOG2-1 -: GRP_BITS];
    wire [GRP_BITS-1:0]   scan_grp = init_idx[LINES_LOG2-1 -: GRP_BITS];

    // Synchronous M10K read/write muxing
    logic [LINES_LOG2-1:0]   tag_raddr, tag_waddr;
    logic                    tag_we;
    logic [TAG_BITS+1:0]     tag_wd, tag_q;

    logic [LINES_LOG2+1:0]   data_raddr, data_waddr;
    logic  [7:0]             data_be_w;
    logic [63:0]             data_wd, data_q;
    logic [63:0]             rdata_r;
    logic                    rvalid_r, ack_r;

    // Gate L2_IDLE acceptance while registered ack_r/rvalid_r completes or warm-reset flush is active
    wire accept_req = (state == L2_IDLE) && init_done && req && !ack_r && !rvalid_r && !flush_req && !flush_done_r;

    always_comb begin
        tag_raddr = (state == L2_IDLE) ? addr[5 +: LINES_LOG2] : req_line;

        data_raddr = {req_line, req_addr_r[4:3]};
        if (state == L2_IDLE)
            data_raddr = {addr[5 +: LINES_LOG2], (burst4 ? 2'b00 : addr[4:3])};
        else if (state == L2_LOOKUP && !req_we_r && req_burst4_r)
            data_raddr = {req_line, 2'd1};
        else if (state == L2_HIT_BRST)
            data_raddr = {req_line, beat_cnt + 2'd1};
        else if (state == L2_WB_PREP || state == L2_WB_SEND)
            data_raddr = {req_line, beat_cnt};
        else if (state == L2_REPLAY)
            data_raddr = {req_line, (req_burst4_r ? 2'b00 : req_addr_r[4:3])};
    end

    wire hit          = tag_q[TAG_BITS+1] && (tag_q[TAG_BITS-1:0] == req_tag);
    wire victim_dirty = tag_q[TAG_BITS+1] && tag_q[TAG_BITS];

    always_comb begin
        tag_we     = 1'b0;
        tag_waddr  = req_line;
        tag_wd     = {2'b10, req_tag};
        data_be_w  = 8'h00;
        data_waddr = {req_line, req_addr_r[4:3]};
        data_wd    = req_wdata_r;

        if (state == L2_INIT) begin
            tag_we    = 1'b1;
            tag_waddr = init_idx;
            tag_wd    = '0;
        end else if (state == L2_FLUSH_CHK) begin
            tag_we    = 1'b1;
            tag_waddr = req_line;
            tag_wd    = '0;
        end else if (state == L2_WR_HIT) begin
            tag_we     = 1'b1;
            tag_wd     = {2'b11, req_tag}; // Mark line valid + dirty
            data_be_w  = req_be_r;
            data_waddr = {req_line, req_addr_r[4:3]};
            data_wd    = req_wdata_r;
        end else if (state == L2_FILL_WAIT) begin
            data_waddr = {req_line, beat_cnt};
            data_wd    = mem_rdata;
            if (mem_rvalid) begin
                data_be_w = 8'hFF;
                if (beat_cnt == 2'd3) begin
                    tag_we = 1'b1;
                    tag_wd = {2'b10, req_tag}; // Mark freshly filled line valid + clean
                end
            end
        end
    end

    always_ff @(posedge clk) begin
        if (tag_we)
            tag_ram[tag_waddr] <= tag_wd;
        tag_q <= tag_ram[tag_raddr];

        for (int b = 0; b < 8; b++) begin
            if (data_be_w[b])
                data_ram[data_waddr][b*8 +: 8] <= data_wd[b*8 +: 8];
        end
        data_q  <= data_ram[data_raddr];
        rdata_r <= data_q;
    end

    assign rdata      = rdata_r;
    assign rvalid     = rvalid_r;
    assign ack        = ack_r;
    assign flush_done = flush_done_r;

    always_ff @(posedge clk) begin
        if (rst) begin
            state         <= L2_INIT;
            init_idx      <= '0;
            init_done     <= 1'b0;
            grp_dirty_bm  <= '0;
            flush_active  <= 1'b0;
            flush_clr_lat <= 1'b0;
            flush_at_end  <= 1'b0;
            flush_done_r  <= 1'b0;
            req_addr_r    <= 28'd0;
            req_we_r      <= 1'b0;
            req_burst4_r  <= 1'b0;
            req_be_r      <= 8'h00;
            req_wdata_r   <= 64'd0;
            beat_cnt      <= 2'd0;
            victim_tag_r  <= '0;
            rvalid_r      <= 1'b0;
            ack_r         <= 1'b0;
            mem_rd        <= 1'b0;
            mem_we        <= 1'b0;
            mem_burstcnt  <= 8'd1;
            mem_addr      <= 29'd0;
            mem_be        <= 8'hFF;
            mem_wdata     <= 64'd0;
        end else begin
            rvalid_r <= ((state == L2_LOOKUP) && hit && !req_we_r) || (state == L2_HIT_BRST);
            ack_r    <= (state == L2_LOOKUP) && hit && req_we_r;

            unique case (state)
                L2_INIT: begin
                    mem_rd       <= 1'b0;
                    mem_we       <= 1'b0;
                    grp_dirty_bm <= '0;
                    if (!flush_req)
                        flush_done_r <= 1'b0;
                    if (flush_req && !flush_done_r) begin
                        flush_active  <= 1'b1;
                        flush_clr_lat <= flush_clr_magic;
                        state         <= L2_FLUSH_MAGIC;
                    end else if (&init_idx) begin
                        init_done <= 1'b1;
                        state     <= L2_IDLE;
                    end else begin
                        init_idx <= init_idx + 1'b1;
                    end
                end

                L2_IDLE: begin
                    mem_rd <= 1'b0;
                    mem_we <= 1'b0;
                    if (!flush_req)
                        flush_done_r <= 1'b0;
                    if (flush_req && !flush_done_r && !ack_r && !rvalid_r) begin
                        flush_active  <= 1'b1;
                        flush_clr_lat <= flush_clr_magic;
                        init_idx      <= '0;
                        flush_at_end  <= (grp_dirty_bm == '0);
                        req_addr_r    <= 28'd0;
                        state         <= (grp_dirty_bm == '0) ? L2_FLUSH_MAGIC : L2_FLUSH_SCAN;
                    end else if (accept_req) begin
                        req_addr_r   <= addr;
                        req_we_r     <= we;
                        req_burst4_r <= burst4 && !we;
                        req_be_r     <= be;
                        req_wdata_r  <= wdata;
                        state        <= L2_LOOKUP;
                    end
                end

                L2_LOOKUP: begin
                    if (hit) begin
                        if (req_we_r) begin
                            state <= L2_WR_HIT;
                        end else if (req_burst4_r) begin
                            beat_cnt <= 2'd1; // Beat 0 emitted now, beats 1..3 in L2_HIT_BRST
                            state    <= L2_HIT_BRST;
                        end else begin
                            state <= L2_IDLE;
                        end
                    end else if (victim_dirty) begin
                        victim_tag_r <= tag_q[TAG_BITS-1:0];
                        beat_cnt     <= 2'd0;
                        state        <= L2_WB_PREP;
                    end else begin
                        state <= L2_FILL_REQ;
                    end
                end

                L2_HIT_BRST: begin
                    if (beat_cnt == 2'd3)
                        state <= L2_IDLE;
                    else
                        beat_cnt <= beat_cnt + 2'd1;
                end

                L2_WB_PREP: begin
                    if (!mem_we || !mem_busy) begin
                        mem_we <= 1'b0;
                        state  <= L2_WB_SEND;
                    end
                end

                L2_WB_SEND: begin
                    if (!mem_busy) begin
                        mem_we       <= 1'b1;
                        mem_burstcnt <= 8'd1;
                        mem_addr     <= {4'b0011, victim_tag_r, req_line, beat_cnt}; // DDR3 byte 0x3000_0000 = word 29'h0600_0000
                        mem_be       <= 8'hFF;
                        mem_wdata    <= data_q;
                        if (beat_cnt == 2'd3) begin
                            if (flush_active) begin
                                if (&init_idx)
                                    flush_at_end <= 1'b1;
                                else
                                    init_idx <= init_idx + 1'b1;
                                state <= L2_FLUSH_SCAN;
                            end else begin
                                state <= L2_FILL_REQ;
                            end
                        end else begin
                            beat_cnt <= beat_cnt + 2'd1;
                            state    <= L2_WB_PREP;
                        end
                    end
                end

                L2_FILL_REQ: begin
                    if (!mem_busy) begin
                        mem_we <= 1'b0;
                        if (!mem_we) begin
                            mem_rd       <= 1'b1;
                            mem_burstcnt <= 8'd4;
                            mem_addr     <= {4'b0011, req_tag, req_line, 2'b00};
                            mem_be       <= 8'hFF;
                            beat_cnt     <= 2'd0;
                            state        <= L2_FILL_WAIT;
                        end
                    end
                end

                L2_FILL_WAIT: begin
                    if (!mem_busy) mem_rd <= 1'b0;
                    if (mem_rvalid) begin
                        if (beat_cnt == 2'd3) begin
                            state <= L2_REPLAY;
                        end
                        beat_cnt <= beat_cnt + 2'd1;
                    end
                end

                L2_REPLAY: begin
                    // Replay tag_q & data_q for req_line so L2_LOOKUP hits cleanly next cycle!
                    state <= L2_LOOKUP;
                end

                L2_WR_HIT: begin
                    grp_dirty_bm[req_grp] <= 1'b1;
                    state                 <= L2_IDLE;
                end

                L2_FLUSH_SCAN: begin
                    if (!mem_we || !mem_busy) begin
                        mem_we <= 1'b0;
                        if (flush_at_end) begin
                            state <= L2_FLUSH_MAGIC;
                        end else if (!grp_dirty_bm[scan_grp]) begin
                            if (&scan_grp) begin
                                flush_at_end <= 1'b1;
                                state        <= L2_FLUSH_MAGIC;
                            end else begin
                                init_idx <= (init_idx & ~GRP_MASK) + GRP_STEP;
                            end
                        end else begin
                            req_addr_r                   <= 28'd0;
                            req_addr_r[5 +: LINES_LOG2]  <= init_idx;
                            state                        <= L2_FLUSH_TAG;
                        end
                    end
                end

                L2_FLUSH_TAG: begin
                    state <= L2_FLUSH_CHK;
                end

                L2_FLUSH_CHK: begin
                    if (victim_dirty) begin
                        victim_tag_r <= tag_q[TAG_BITS-1:0];
                        beat_cnt     <= 2'd0;
                        state        <= L2_WB_PREP;
                    end else if (&init_idx) begin
                        flush_at_end <= 1'b1;
                        state        <= L2_FLUSH_MAGIC;
                    end else begin
                        init_idx                    <= init_idx + 1'b1;
                        req_addr_r[5 +: LINES_LOG2] <= init_idx + 1'b1;
                        if ((init_idx & GRP_MASK) == GRP_MASK)
                            state <= L2_FLUSH_SCAN;
                        else
                            state <= L2_FLUSH_TAG;
                    end
                end

                L2_FLUSH_MAGIC: begin
                    if (flush_clr_lat) begin
                        if (!mem_we && !mem_busy) begin
                            mem_we        <= 1'b1;
                            mem_burstcnt  <= 8'd1;
                            mem_addr      <= 29'h0600_0602; // DDR3 byte 0x3000_3010 (RAM 0x3010..0x3017)
                            mem_be        <= 8'hFF;
                            mem_wdata     <= 64'd0;
                            flush_clr_lat <= 1'b0;
                        end else if (mem_we && !mem_busy) begin
                            mem_we <= 1'b0;
                        end
                    end else if (!mem_we || !mem_busy) begin
                        mem_we       <= 1'b0;
                        grp_dirty_bm <= '0;
                        flush_active <= 1'b0;
                        flush_done_r <= 1'b1;
                        state        <= init_done ? L2_IDLE : L2_INIT;
                    end
                end

                default: state <= L2_IDLE;
            endcase
        end
    end

endmodule
