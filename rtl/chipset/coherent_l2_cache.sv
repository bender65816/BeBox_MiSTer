// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  coherent_l2_cache.sv -- 128 KB 2-Way Set-Associative On-Chip M10K Unified
//                          Write-Back Coherent L2 Cache
//
//  Geometry (default LINES_LOG2 = 12 -> 2048 sets x 2 ways x 32B = 128 KB):
//    - Four 16,384 x 16-bit M10K data quadrants (data_ram_q0..q3, 4 x 32 =
//      128 M10Ks) with dedicated per-quadrant address/way replicas, early
//      MPC105 B_DEC speculative MRU pre-read, and 1-cycle same-line write-hit
//      burst drain.
//    - Dual 2048 x 14-bit M10K tag arrays (2 x 3 = 6 M10Ks) with dedicated
//      tag address replica + 64 x 32-bit 1-bit/set MRU table in MLAB (0 M10Ks).
//    - End-to-end L2_DCBZ_ZERO (zero DDR3 read on dcbz), streaming read-fill
//      bypass + write-miss merge (no L2_REPLAY), and 4x64-bit dirty victim
//      writeback buffer (2 M10Ks) with read-before-write DDR3 fill priority.
//    - Backs up to 256 MB Main DRAM (28-bit byte address paddr[27:0]) in DDR3.
//
//  References:
//    - MPC105 PCI Bridge/Memory Controller User's Manual (Motorola MPC105UM/AD,
//      Ch. 5/6 Secondary Cache & 60x Bus Coherency)
//    - MPC603e & EC603e RISC Microprocessor User's Manual (Motorola MPC603EUM/AD)
//============================================================================

module coherent_l2_cache #(
    parameter int LINES_LOG2 = 12 // 12 = 128 KB (2048 sets x 2 ways x 32B), 11 = 64 KB
)(
    input  logic        clk,
    input  logic        rst,

    // 64-bit Coherent RAM Slave Port (from MPC105 60x/DMA Arbiter)
    input  logic        req,
    input  logic        early_req,      // Speculative B_DEC RAM lookup request (paddr[19:3] valid)
    input  logic        early_same_mb,  // 1 = B_DEC paddr[29:20] matches last translated DRAM 1 MB bank
    input  logic        we,
    input  logic        dcbz,           // 1 = 32-byte cache-block zero (skip DDR3 read)
    input  logic [27:0] addr,           // 256 MB physical DRAM byte address
    input  logic        burst4,         // 1 = 4-beat 32B read burst, 0 = 1-beat 64b read/write
    input  logic  [7:0] be,
    input  logic [63:0] wdata,
    output logic        ack,            // Write accepted
    output logic        rvalid,         // Read beat valid
    output logic [63:0] rdata,
    output logic        active,         // Non-idle background activity indicator (for pause_ack)

    // Backing 64-bit DDR3 Master Port (4-beat 32B bursts at DDR3 byte 0x3000_0000 = word 29'h0600_0000)
    input  logic        mem_busy,
    output logic        mem_rd,
    output logic        mem_we,
    output logic  [7:0] mem_burstcnt,
    output logic [28:0] mem_addr,       // 64-bit word address
    output logic  [7:0] mem_be,
    output logic [63:0] mem_wdata,
    input  logic        mem_rvalid,
    input  logic [63:0] mem_rdata,

    // Warm-reset dirty write-back flush & physical 0x3010..0x3017 magic clear
    input  logic        flush_req,
    input  logic        flush_clr_magic,
    output logic        flush_done
);

    localparam int NUM_LINES  = 1 << LINES_LOG2;
    localparam int SETS_LOG2  = LINES_LOG2 - 1;       // 11 -> 2048 sets
    localparam int NUM_SETS   = 1 << SETS_LOG2;
    localparam int NUM_DW     = NUM_LINES * 4;        // 16384 doublewords
    localparam int TAG_BITS   = 28 - (SETS_LOG2 + 5); // 28 - 16 = 12 bits over 256 MB
    localparam int GRP_SHIFT  = (LINES_LOG2 >= 5) ? 5 : 0; // 32 lines (16 sets x 2 ways) per dirty group
    localparam int GRP_BITS   = LINES_LOG2 - GRP_SHIFT;
    localparam int NUM_GRPS   = 1 << GRP_BITS;
    localparam logic [LINES_LOG2-1:0] GRP_STEP = LINES_LOG2'(1) << GRP_SHIFT;
    localparam logic [LINES_LOG2-1:0] GRP_MASK = GRP_STEP - LINES_LOG2'(1);
    localparam int MRU_HI_W   = (SETS_LOG2 > 6) ? (SETS_LOG2 - 6) : 1;
    localparam int MRU_W      = 1 << ((SETS_LOG2 > 6) ? (SETS_LOG2 - 6) : 0);
    localparam int MRU_DEPTH  = (NUM_SETS >= 64) ? 64 : NUM_SETS;
    localparam int MRU_IDX_W  = (SETS_LOG2 >= 6) ? 6 : SETS_LOG2;

    // Pure reset-free M10K arrays (6 tag + 4x32 data + 2 victim = 136 M10Ks)
    (* ramstyle = "M10K" *) logic [TAG_BITS+1:0] tag_ram_w0  [0:NUM_SETS-1]; // {valid, dirty, tag[TAG_BITS-1:0]}
    (* ramstyle = "M10K" *) logic [TAG_BITS+1:0] tag_ram_w1  [0:NUM_SETS-1];
    (* ramstyle = "M10K" *) logic [15:0]         data_ram_q0 [0:NUM_DW-1];   // Bytes [1:0] ({way, set, beat[1:0]})
    (* ramstyle = "M10K" *) logic [15:0]         data_ram_q1 [0:NUM_DW-1];   // Bytes [3:2]
    (* ramstyle = "M10K" *) logic [15:0]         data_ram_q2 [0:NUM_DW-1];   // Bytes [5:4]
    (* ramstyle = "M10K" *) logic [15:0]         data_ram_q3 [0:NUM_DW-1];   // Bytes [7:6]

    // 1-bit/set MRU predictor packed into 64-deep MLAB (0 M10Ks; read only in L2_IDLE, written outside L2_IDLE)
    (* ramstyle = "MLAB, no_rw_check" *) logic [MRU_W-1:0] mru_mlab [0:MRU_DEPTH-1];
`ifdef VERILATOR
    initial begin
        for (int i = 0; i < MRU_DEPTH; i++)
            mru_mlab[i] = '0;
    end
`endif

    (* syn_encoding = "user" *) typedef enum logic [3:0] {
        L2_IDLE           = 4'd0,
        L2_LOOKUP         = 4'd1,
        L2_HIT_BRST       = 4'd2,
        L2_HIT_OTHER_PREP = 4'd3,
        L2_HIT_OTHER      = 4'd4,
        L2_VIC_PREP       = 4'd5,
        L2_VIC_COPY       = 4'd6,
        L2_WB_DRAIN       = 4'd7,
        L2_FILL_REQ       = 4'd8,
        L2_FILL_WAIT      = 4'd9,
        L2_DCBZ_ZERO      = 4'd10,
        L2_WR_HIT         = 4'd11,
        L2_INIT           = 4'd12,
        L2_FLUSH_SCAN     = 4'd13,
        L2_FLUSH_TAG      = 4'd14,
        L2_FLUSH_CHK      = 4'd15
    } l2_state_t;

    (* syn_encoding = "user" *) l2_state_t state;
    logic                  flush_magic_st;
    logic [LINES_LOG2-1:0] init_idx;
    logic                  init_done;
    logic [NUM_GRPS-1:0]   grp_dirty_bm;
    logic                  flush_active;
    logic                  flush_clr_lat;
    logic                  flush_at_end;
    logic                  flush_done_r;
    logic [27:0]           req_addr_r;
    logic                  req_we_r, req_dcbz_r, req_burst4_r;
    logic  [7:0]           req_be_r;
    logic [63:0]           req_wdata_r;
    logic                  req_pred_way_r;
    logic                  target_way_r;
    logic                  spec_lookup_r;
    logic                  fast_wr_hit_r;
    logic                  vic_pend_r;
    logic [MRU_W-1:0]      mru_word_r;
    logic  [1:0]           beat_cnt;
    logic  [1:0]           vic_wr_cnt;
    logic [TAG_BITS-1:0]   victim_tag_r;

    // Same-line single-beat write-hit cache (invalidated on eviction, fill, or flush)
    logic                  last_hit_valid_r;
    logic [27:5]           last_hit_line_addr;
    logic                  last_hit_way_r;

    // Dedicated per-quadrant & tag-array M10K address/control replicas (caps fanout at 32 M10Ks/net)
    (* preserve, dont_merge *) logic                  in_idle_tag;
    (* preserve, dont_merge *) logic [SETS_LOG2-1:0]  req_set_tag;

    (* preserve, dont_merge *) logic                  in_idle_q0,      in_idle_q1,      in_idle_q2,      in_idle_q3;
    (* preserve, dont_merge *) logic                  in_lookup_q0,    in_lookup_q1,    in_lookup_q2,    in_lookup_q3;
    (* preserve, dont_merge *) logic [SETS_LOG2+4:3]  req_addr_q0,     req_addr_q1,     req_addr_q2,     req_addr_q3;
    (* preserve, dont_merge *) logic                  req_pred_way_q0, req_pred_way_q1, req_pred_way_q2, req_pred_way_q3;
    (* preserve, dont_merge *) logic                  target_way_q0,   target_way_q1,   target_way_q2,   target_way_q3;
    (* preserve, dont_merge *) logic            [1:0] rd_beat_q0,      rd_beat_q1,      rd_beat_q2,      rd_beat_q3;
    (* preserve, dont_merge *) logic            [1:0] wr_beat_q0,      wr_beat_q1,      wr_beat_q2,      wr_beat_q3;
    (* preserve, dont_merge *) logic                  last_hit_way_q0, last_hit_way_q1, last_hit_way_q2, last_hit_way_q3;
    (* preserve, dont_merge *) logic [SETS_LOG2-1:0]  last_hit_set_q0, last_hit_set_q1, last_hit_set_q2, last_hit_set_q3;

    (* ramstyle = "M10K, no_rw_check" *) logic [63:0] vic_buf [0:3];
    logic [63:0] vic_buf_q;

`ifdef VERILATOR
    initial begin
        for (int i = 0; i < 4; i++)
            vic_buf[i] = 64'd0;
    end
`endif

    wire [SETS_LOG2-1:0] addr_set    = addr[5 +: SETS_LOG2];
    wire [SETS_LOG2-1:0] req_set     = req_addr_r[5 +: SETS_LOG2];
    wire [27:0]          lookup_addr = {spec_lookup_r ? addr[27:20] : req_addr_r[27:20], req_addr_r[19:0]};
    wire [TAG_BITS-1:0]  lookup_tag  = lookup_addr[27 -: TAG_BITS];
    wire [TAG_BITS-1:0]  req_tag     = req_addr_r[27 -: TAG_BITS];
    wire [GRP_BITS-1:0]  req_grp     = req_set[SETS_LOG2-1 -: GRP_BITS];
    wire [GRP_BITS-1:0]  scan_grp    = init_idx[LINES_LOG2-1 -: GRP_BITS];
    wire                  _unused_addr_lo = &{1'b0, addr[2:0], req_addr_r[2:0]};

    wire [MRU_IDX_W-1:0] addr_mru_lo  = addr_set[MRU_IDX_W-1:0];
    wire [MRU_IDX_W-1:0] req_mru_lo   = req_set[MRU_IDX_W-1:0];
    wire [MRU_HI_W-1:0]  addr_mru_hi  = (SETS_LOG2 > 6) ? addr_set[SETS_LOG2-1 -: MRU_HI_W] : '0;
    wire [MRU_HI_W-1:0]  req_mru_hi   = (SETS_LOG2 > 6) ? req_set[SETS_LOG2-1 -: MRU_HI_W]  : '0;
    wire [MRU_W-1:0]     mru_idle_w   = mru_mlab[addr_mru_lo];
    wire                 mru_idle_bit = (SETS_LOG2 > 6) ? mru_idle_w[addr_mru_hi] : mru_idle_w[0];

    logic                  mru_we;
    logic [MRU_IDX_W-1:0]  mru_waddr;
    logic [MRU_W-1:0]      mru_wdata;

    // Synchronous M10K read/write muxing
    logic [SETS_LOG2-1:0]  tag_raddr, tag_waddr;
    logic                  tag_we_w0, tag_we_w1;
    logic [TAG_BITS+1:0]   tag_wd, tag_q0, tag_q1;

    logic [LINES_LOG2+1:0] data_raddr_q0, data_raddr_q1, data_raddr_q2, data_raddr_q3;
    logic [LINES_LOG2+1:0] data_waddr_q0, data_waddr_q1, data_waddr_q2, data_waddr_q3;
    logic  [7:0]           data_be_w;
    logic [63:0]           data_wd;
    logic [15:0]           data_q0, data_q1, data_q2, data_q3;
    wire  [63:0]           data_q = {data_q3, data_q2, data_q1, data_q0};
    logic [63:0]           rdata_r;
    logic                  rvalid_r, ack_r;
    logic                  stream_fill_rv;

    // Gate L2_IDLE acceptance while registered ack_r/rvalid_r completes or warm-reset flush is active
    wire ready_idle = (state == L2_IDLE) && !flush_magic_st && init_done &&
                      !ack_r && !rvalid_r && !flush_req && !flush_done_r;
    wire take_req   = ready_idle && req;
    wire take_early = ready_idle && !req && early_req;
    wire accept_any = take_req || take_early;
    wire fast_wr_ok = we && !dcbz && !burst4 && last_hit_valid_r &&
                      (addr[27:5] == last_hit_line_addr) && (req || early_same_mb);
    wire spec_abort = (state == L2_LOOKUP) && spec_lookup_r && !req;

    wire [1:0] idle_rd_beat = burst4 ? 2'b00 : addr[4:3];

    assign tag_raddr = in_idle_tag ? addr_set : req_set_tag;

    assign data_raddr_q0 = {
        in_idle_q0 ? mru_idle_bit : (in_lookup_q0 ? req_pred_way_q0 : target_way_q0),
        in_idle_q0 ? addr_set     : req_addr_q0[5 +: SETS_LOG2],
        in_idle_q0 ? idle_rd_beat : rd_beat_q0
    };
    assign data_raddr_q1 = {
        in_idle_q1 ? mru_idle_bit : (in_lookup_q1 ? req_pred_way_q1 : target_way_q1),
        in_idle_q1 ? addr_set     : req_addr_q1[5 +: SETS_LOG2],
        in_idle_q1 ? idle_rd_beat : rd_beat_q1
    };
    assign data_raddr_q2 = {
        in_idle_q2 ? mru_idle_bit : (in_lookup_q2 ? req_pred_way_q2 : target_way_q2),
        in_idle_q2 ? addr_set     : req_addr_q2[5 +: SETS_LOG2],
        in_idle_q2 ? idle_rd_beat : rd_beat_q2
    };
    assign data_raddr_q3 = {
        in_idle_q3 ? mru_idle_bit : (in_lookup_q3 ? req_pred_way_q3 : target_way_q3),
        in_idle_q3 ? addr_set     : req_addr_q3[5 +: SETS_LOG2],
        in_idle_q3 ? idle_rd_beat : rd_beat_q3
    };

    assign data_waddr_q0 = {target_way_q0, req_addr_q0[5 +: SETS_LOG2], wr_beat_q0};
    assign data_waddr_q1 = {target_way_q1, req_addr_q1[5 +: SETS_LOG2], wr_beat_q1};
    assign data_waddr_q2 = {target_way_q2, req_addr_q2[5 +: SETS_LOG2], wr_beat_q2};
    assign data_waddr_q3 = {target_way_q3, req_addr_q3[5 +: SETS_LOG2], wr_beat_q3};

    wire hit_w0       = tag_q0[TAG_BITS+1] && (tag_q0[TAG_BITS-1:0] == lookup_tag);
    wire hit_w1       = tag_q1[TAG_BITS+1] && (tag_q1[TAG_BITS-1:0] == lookup_tag);
    wire hit          = hit_w0 || hit_w1;
    wire hit_way      = hit_w1;
    wire victim_way   = !tag_q0[TAG_BITS+1] ? 1'b0 : (!tag_q1[TAG_BITS+1] ? 1'b1 : ~req_pred_way_r);
    wire [TAG_BITS+1:0] victim_tag_q = victim_way ? tag_q1 : tag_q0;
    wire victim_dirty = victim_tag_q[TAG_BITS+1] && victim_tag_q[TAG_BITS];
    wire [TAG_BITS+1:0] flush_tag_q  = init_idx[0] ? tag_q1 : tag_q0;
    wire flush_dirty  = flush_tag_q[TAG_BITS+1] && flush_tag_q[TAG_BITS];

    logic [63:0] fill_merge_wd;
    always_comb begin
        fill_merge_wd = mem_rdata;
        if (req_we_r && (beat_cnt == req_addr_r[4:3])) begin
            for (int b = 0; b < 8; b++) begin
                if (req_be_r[b])
                    fill_merge_wd[b*8 +: 8] = req_wdata_r[b*8 +: 8];
            end
        end
    end

    always_comb begin
        tag_we_w0 = 1'b0;
        tag_we_w1 = 1'b0;
        tag_waddr = req_set_tag;
        tag_wd    = {2'b10, req_tag};
        data_be_w = 8'h00;
        data_wd   = req_wdata_r;

        mru_we    = 1'b0;
        mru_waddr = req_mru_lo;
        if (SETS_LOG2 > 6)
            mru_wdata = (mru_word_r & ~(MRU_W'(1) << req_mru_hi)) | (MRU_W'(target_way_r) << req_mru_hi);
        else
            mru_wdata = MRU_W'(target_way_r);

        if ((state == L2_INIT) && !flush_magic_st) begin
            tag_we_w0 = 1'b1;
            tag_we_w1 = 1'b1;
            tag_waddr = init_idx[SETS_LOG2-1:0];
            tag_wd    = '0;
            if (init_idx < LINES_LOG2'(MRU_DEPTH)) begin
                mru_we    = 1'b1;
                mru_waddr = init_idx[MRU_IDX_W-1:0];
                mru_wdata = '0;
            end
        end else if (state == L2_FLUSH_CHK) begin
            tag_we_w0 = !init_idx[0];
            tag_we_w1 =  init_idx[0];
            tag_waddr = req_set_tag;
            tag_wd    = '0;
        end else if (state == L2_HIT_OTHER) begin
            mru_we    = 1'b1;
        end else if (state == L2_WR_HIT) begin
            if (!fast_wr_hit_r) begin
                tag_we_w0 = !target_way_r;
                tag_we_w1 =  target_way_r;
                tag_wd    = {2'b11, req_tag};
            end
            data_be_w = req_be_r;
            data_wd   = req_wdata_r;
            mru_we    = 1'b1;
        end else if (state == L2_DCBZ_ZERO) begin
            data_be_w = 8'hFF;
            data_wd   = 64'd0;
            if (beat_cnt == 2'd3) begin
                tag_we_w0 = !target_way_r;
                tag_we_w1 =  target_way_r;
                tag_wd    = {2'b11, req_tag};
                mru_we    = 1'b1;
            end
        end else if (state == L2_FILL_WAIT) begin
            data_wd = fill_merge_wd;
            if (mem_rvalid) begin
                data_be_w = 8'hFF;
                if (beat_cnt == 2'd3) begin
                    tag_we_w0 = !target_way_r;
                    tag_we_w1 =  target_way_r;
                    tag_wd    = {1'b1, req_we_r, req_tag};
                    mru_we    = 1'b1;
                end
            end
        end
    end

    always_ff @(posedge clk) begin
        if (mru_we)
            mru_mlab[mru_waddr] <= mru_wdata;
    end

    wire [1:0] vic_raddr = (state == L2_WB_DRAIN)
                         ? ((!mem_we || !mem_busy) ? (mem_we ? (beat_cnt + 2'd2) : 2'd1)
                                                   : (beat_cnt + 2'd1))
                         : 2'd0;

    // Reset-free M10K tag, 4-quadrant data, and victim-buffer blocks
    always_ff @(posedge clk) begin
        if (tag_we_w0)
            tag_ram_w0[tag_waddr] <= tag_wd;
        tag_q0 <= tag_ram_w0[tag_raddr];

        if (tag_we_w1)
            tag_ram_w1[tag_waddr] <= tag_wd;
        tag_q1 <= tag_ram_w1[tag_raddr];
    end

    always_ff @(posedge clk) begin
        if (data_be_w[0]) data_ram_q0[data_waddr_q0][7:0]  <= data_wd[7:0];
        if (data_be_w[1]) data_ram_q0[data_waddr_q0][15:8] <= data_wd[15:8];
        data_q0 <= data_ram_q0[data_raddr_q0];
    end

    always_ff @(posedge clk) begin
        if (data_be_w[2]) data_ram_q1[data_waddr_q1][7:0]  <= data_wd[23:16];
        if (data_be_w[3]) data_ram_q1[data_waddr_q1][15:8] <= data_wd[31:24];
        data_q1 <= data_ram_q1[data_raddr_q1];
    end

    always_ff @(posedge clk) begin
        if (data_be_w[4]) data_ram_q2[data_waddr_q2][7:0]  <= data_wd[39:32];
        if (data_be_w[5]) data_ram_q2[data_waddr_q2][15:8] <= data_wd[47:40];
        data_q2 <= data_ram_q2[data_raddr_q2];
    end

    always_ff @(posedge clk) begin
        if (data_be_w[6]) data_ram_q3[data_waddr_q3][7:0]  <= data_wd[55:48];
        if (data_be_w[7]) data_ram_q3[data_waddr_q3][15:8] <= data_wd[63:56];
        data_q3 <= data_ram_q3[data_raddr_q3];
    end

    always_ff @(posedge clk) begin
        rdata_r <= (state == L2_FILL_WAIT) ? mem_rdata : data_q;
        if (state == L2_VIC_COPY)
            vic_buf[vic_wr_cnt] <= data_q;
        vic_buf_q <= vic_buf[vic_raddr];
    end

    assign stream_fill_rv = (state == L2_FILL_WAIT) && mem_rvalid && !req_we_r &&
                            (req_burst4_r || (beat_cnt == req_addr_r[4:3]));

    assign rdata      = rdata_r;
    assign rvalid     = rvalid_r;
    assign ack        = ack_r;
    assign active     = (state != L2_IDLE) || flush_magic_st || ack_r || rvalid_r;
    assign flush_done = flush_done_r;

    always_ff @(posedge clk) begin
        l2_state_t next_state;
        logic      next_flush_magic;

        next_state       = state;
        next_flush_magic = flush_magic_st;

        if (rst) begin
            next_state         = L2_INIT;
            next_flush_magic   = 1'b0;
            init_idx           <= '0;
            init_done          <= 1'b0;
            grp_dirty_bm       <= '0;
            flush_active       <= 1'b0;
            flush_clr_lat      <= 1'b0;
            flush_at_end       <= 1'b0;
            flush_done_r       <= 1'b0;
            req_addr_r         <= 28'd0;
            req_we_r           <= 1'b0;
            req_dcbz_r         <= 1'b0;
            req_burst4_r       <= 1'b0;
            req_be_r           <= 8'h00;
            req_wdata_r        <= 64'd0;
            req_pred_way_r     <= 1'b0;
            target_way_r       <= 1'b0;
            spec_lookup_r      <= 1'b0;
            fast_wr_hit_r      <= 1'b0;
            vic_pend_r         <= 1'b0;
            mru_word_r         <= '0;
            beat_cnt           <= 2'd0;
            vic_wr_cnt         <= 2'd0;
            victim_tag_r       <= '0;
            last_hit_valid_r   <= 1'b0;
            last_hit_line_addr <= '0;
            last_hit_way_r     <= 1'b0;
            req_set_tag        <= '0;
            req_addr_q0        <= '0;
            req_addr_q1        <= '0;
            req_addr_q2        <= '0;
            req_addr_q3        <= '0;
            req_pred_way_q0    <= 1'b0;
            req_pred_way_q1    <= 1'b0;
            req_pred_way_q2    <= 1'b0;
            req_pred_way_q3    <= 1'b0;
            target_way_q0      <= 1'b0;
            target_way_q1      <= 1'b0;
            target_way_q2      <= 1'b0;
            target_way_q3      <= 1'b0;
            rd_beat_q0         <= 2'd0;
            rd_beat_q1         <= 2'd0;
            rd_beat_q2         <= 2'd0;
            rd_beat_q3         <= 2'd0;
            wr_beat_q0         <= 2'd0;
            wr_beat_q1         <= 2'd0;
            wr_beat_q2         <= 2'd0;
            wr_beat_q3         <= 2'd0;
            last_hit_way_q0    <= 1'b0;
            last_hit_way_q1    <= 1'b0;
            last_hit_way_q2    <= 1'b0;
            last_hit_way_q3    <= 1'b0;
            last_hit_set_q0    <= '0;
            last_hit_set_q1    <= '0;
            last_hit_set_q2    <= '0;
            last_hit_set_q3    <= '0;
            rvalid_r           <= 1'b0;
            ack_r              <= 1'b0;
            mem_rd             <= 1'b0;
            mem_we             <= 1'b0;
            mem_burstcnt       <= 8'd1;
            mem_addr           <= 29'd0;
            mem_be             <= 8'hFF;
            mem_wdata          <= 64'd0;
        end else begin
            rvalid_r <= ((state == L2_LOOKUP) && !spec_abort && hit && !req_we_r && (hit_way == req_pred_way_r)) ||
                        (state == L2_HIT_OTHER) ||
                        (state == L2_HIT_BRST) ||
                        stream_fill_rv;
            ack_r    <= (accept_any && fast_wr_ok && !(flush_req && !flush_done_r)) ||
                        ((state == L2_LOOKUP) && !spec_abort && req_we_r && (req_dcbz_r ? (hit || !victim_dirty) : hit)) ||
                        ((state == L2_WB_DRAIN) && !mem_busy && (beat_cnt == 2'd3) && !flush_active && req_dcbz_r) ||
                        ((state == L2_FILL_WAIT) && mem_rvalid && (beat_cnt == 2'd3) && req_we_r);

            if (flush_magic_st) begin
                last_hit_valid_r <= 1'b0;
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
                    mem_we           <= 1'b0;
                    grp_dirty_bm     <= '0;
                    flush_active     <= 1'b0;
                    flush_done_r     <= 1'b1;
                    next_flush_magic = 1'b0;
                    next_state       = init_done ? L2_IDLE : L2_INIT;
                end
            end else begin
                unique case (state)
                    L2_INIT: begin
                        mem_rd           <= 1'b0;
                        mem_we           <= 1'b0;
                        grp_dirty_bm     <= '0;
                        last_hit_valid_r <= 1'b0;
                        if (!flush_req)
                            flush_done_r <= 1'b0;
                        if (flush_req && !flush_done_r) begin
                            flush_active     <= 1'b1;
                            flush_clr_lat    <= flush_clr_magic;
                            next_flush_magic = 1'b1;
                        end else if (init_idx[SETS_LOG2-1:0] == {SETS_LOG2{1'b1}}) begin
                            init_done  <= 1'b1;
                            next_state = L2_IDLE;
                        end else begin
                            init_idx <= init_idx + 1'b1;
                        end
                    end

                    L2_IDLE: begin
                        mem_rd     <= 1'b0;
                        mem_we     <= 1'b0;
                        vic_pend_r <= 1'b0;
                        if (!flush_req)
                            flush_done_r <= 1'b0;
                        if (flush_req && !flush_done_r && !ack_r && !rvalid_r) begin
                            flush_active     <= 1'b1;
                            flush_clr_lat    <= flush_clr_magic;
                            init_idx         <= '0;
                            flush_at_end     <= (grp_dirty_bm == '0);
                            req_addr_r       <= 28'd0;
                            last_hit_valid_r <= 1'b0;
                            if (grp_dirty_bm == '0)
                                next_flush_magic = 1'b1;
                            else
                                next_state = L2_FLUSH_SCAN;
                        end else if (accept_any) begin
                            req_addr_r   <= addr;
                            req_we_r     <= we;
                            req_dcbz_r   <= dcbz && we;
                            req_burst4_r <= burst4 && !we;
                            req_be_r     <= be;
                            req_wdata_r  <= wdata;
                            mru_word_r   <= mru_idle_w;
                            if (fast_wr_ok) begin
                                spec_lookup_r <= 1'b0;
                                fast_wr_hit_r <= 1'b1;
                                target_way_r  <= last_hit_way_r;
                                target_way_q0 <= last_hit_way_q0;
                                target_way_q1 <= last_hit_way_q1;
                                target_way_q2 <= last_hit_way_q2;
                                target_way_q3 <= last_hit_way_q3;
                                req_addr_q0   <= {last_hit_set_q0, addr[4:3]};
                                req_addr_q1   <= {last_hit_set_q1, addr[4:3]};
                                req_addr_q2   <= {last_hit_set_q2, addr[4:3]};
                                req_addr_q3   <= {last_hit_set_q3, addr[4:3]};
                                wr_beat_q0    <= addr[4:3];
                                wr_beat_q1    <= addr[4:3];
                                wr_beat_q2    <= addr[4:3];
                                wr_beat_q3    <= addr[4:3];
                                next_state    = L2_WR_HIT;
                            end else begin
                                spec_lookup_r   <= take_early;
                                fast_wr_hit_r   <= 1'b0;
                                req_pred_way_r  <= mru_idle_bit;
                                req_pred_way_q0 <= mru_idle_bit;
                                req_pred_way_q1 <= mru_idle_bit;
                                req_pred_way_q2 <= mru_idle_bit;
                                req_pred_way_q3 <= mru_idle_bit;
                                req_set_tag     <= addr_set;
                                req_addr_q0     <= addr[SETS_LOG2+4:3];
                                req_addr_q1     <= addr[SETS_LOG2+4:3];
                                req_addr_q2     <= addr[SETS_LOG2+4:3];
                                req_addr_q3     <= addr[SETS_LOG2+4:3];
                                rd_beat_q0      <= 2'd1;
                                rd_beat_q1      <= 2'd1;
                                rd_beat_q2      <= 2'd1;
                                rd_beat_q3      <= 2'd1;
                                wr_beat_q0      <= addr[4:3];
                                wr_beat_q1      <= addr[4:3];
                                wr_beat_q2      <= addr[4:3];
                                wr_beat_q3      <= addr[4:3];
                                next_state      = L2_LOOKUP;
                            end
                        end
                    end

                    L2_LOOKUP: begin
                        spec_lookup_r <= 1'b0;
                        if (spec_abort) begin
                            next_state = L2_IDLE;
                        end else begin
                            req_addr_r[27:20] <= lookup_addr[27:20];
                            if (req_dcbz_r && (hit || !victim_dirty)) begin
                                logic dcbz_way;
                                dcbz_way         = hit ? hit_way : victim_way;
                                last_hit_valid_r <= 1'b0;
                                target_way_r     <= dcbz_way;
                                target_way_q0    <= dcbz_way;
                                target_way_q1    <= dcbz_way;
                                target_way_q2    <= dcbz_way;
                                target_way_q3    <= dcbz_way;
                                beat_cnt         <= 2'd0;
                                wr_beat_q0       <= 2'd0;
                                wr_beat_q1       <= 2'd0;
                                wr_beat_q2       <= 2'd0;
                                wr_beat_q3       <= 2'd0;
                                next_state       = L2_DCBZ_ZERO;
                            end else if (hit) begin
                                target_way_r  <= hit_way;
                                target_way_q0 <= hit_way;
                                target_way_q1 <= hit_way;
                                target_way_q2 <= hit_way;
                                target_way_q3 <= hit_way;
                                if (req_we_r) begin
                                    fast_wr_hit_r      <= 1'b0;
                                    last_hit_valid_r   <= 1'b1;
                                    last_hit_line_addr <= lookup_addr[27:5];
                                    last_hit_way_r     <= hit_way;
                                    last_hit_way_q0    <= hit_way;
                                    last_hit_way_q1    <= hit_way;
                                    last_hit_way_q2    <= hit_way;
                                    last_hit_way_q3    <= hit_way;
                                    last_hit_set_q0    <= req_addr_q0[5 +: SETS_LOG2];
                                    last_hit_set_q1    <= req_addr_q1[5 +: SETS_LOG2];
                                    last_hit_set_q2    <= req_addr_q2[5 +: SETS_LOG2];
                                    last_hit_set_q3    <= req_addr_q3[5 +: SETS_LOG2];
                                    wr_beat_q0         <= req_addr_q0[4:3];
                                    wr_beat_q1         <= req_addr_q1[4:3];
                                    wr_beat_q2         <= req_addr_q2[4:3];
                                    wr_beat_q3         <= req_addr_q3[4:3];
                                    next_state         = L2_WR_HIT;
                                end else if (hit_way != req_pred_way_r) begin
                                    rd_beat_q0 <= req_burst4_r ? 2'b00 : req_addr_q0[4:3];
                                    rd_beat_q1 <= req_burst4_r ? 2'b00 : req_addr_q1[4:3];
                                    rd_beat_q2 <= req_burst4_r ? 2'b00 : req_addr_q2[4:3];
                                    rd_beat_q3 <= req_burst4_r ? 2'b00 : req_addr_q3[4:3];
                                    next_state = L2_HIT_OTHER_PREP;
                                end else if (req_burst4_r) begin
                                    beat_cnt   <= 2'd1;
                                    rd_beat_q0 <= 2'd2;
                                    rd_beat_q1 <= 2'd2;
                                    rd_beat_q2 <= 2'd2;
                                    rd_beat_q3 <= 2'd2;
                                    next_state = L2_HIT_BRST;
                                end else begin
                                    next_state = L2_IDLE;
                                end
                            end else if (victim_dirty) begin
                                last_hit_valid_r <= 1'b0;
                                target_way_r     <= victim_way;
                                target_way_q0    <= victim_way;
                                target_way_q1    <= victim_way;
                                target_way_q2    <= victim_way;
                                target_way_q3    <= victim_way;
                                victim_tag_r     <= victim_tag_q[TAG_BITS-1:0];
                                vic_pend_r       <= 1'b1;
                                beat_cnt         <= 2'd0;
                                rd_beat_q0       <= 2'd0;
                                rd_beat_q1       <= 2'd0;
                                rd_beat_q2       <= 2'd0;
                                rd_beat_q3       <= 2'd0;
                                next_state       = L2_VIC_PREP;
                            end else begin
                                last_hit_valid_r <= 1'b0;
                                target_way_r     <= victim_way;
                                target_way_q0    <= victim_way;
                                target_way_q1    <= victim_way;
                                target_way_q2    <= victim_way;
                                target_way_q3    <= victim_way;
                                vic_pend_r       <= 1'b0;
                                next_state       = L2_FILL_REQ;
                            end
                        end
                    end

                    L2_HIT_OTHER_PREP: begin
                        rd_beat_q0 <= 2'd1;
                        rd_beat_q1 <= 2'd1;
                        rd_beat_q2 <= 2'd1;
                        rd_beat_q3 <= 2'd1;
                        next_state = L2_HIT_OTHER;
                    end

                    L2_HIT_OTHER: begin
                        if (req_burst4_r) begin
                            beat_cnt   <= 2'd1;
                            rd_beat_q0 <= 2'd2;
                            rd_beat_q1 <= 2'd2;
                            rd_beat_q2 <= 2'd2;
                            rd_beat_q3 <= 2'd2;
                            next_state = L2_HIT_BRST;
                        end else begin
                            next_state = L2_IDLE;
                        end
                    end

                    L2_HIT_BRST: begin
                        if (beat_cnt == 2'd3) begin
                            next_state = L2_IDLE;
                        end else begin
                            beat_cnt   <= beat_cnt + 2'd1;
                            rd_beat_q0 <= rd_beat_q0 + 2'd1;
                            rd_beat_q1 <= rd_beat_q1 + 2'd1;
                            rd_beat_q2 <= rd_beat_q2 + 2'd1;
                            rd_beat_q3 <= rd_beat_q3 + 2'd1;
                        end
                    end

                    L2_VIC_PREP: begin
                        beat_cnt   <= 2'd0;
                        vic_wr_cnt <= 2'd0;
                        rd_beat_q0 <= 2'd1;
                        rd_beat_q1 <= 2'd1;
                        rd_beat_q2 <= 2'd1;
                        rd_beat_q3 <= 2'd1;
                        next_state = L2_VIC_COPY;
                    end

                    L2_VIC_COPY: begin
                        vic_wr_cnt <= vic_wr_cnt + 2'd1;
                        if (vic_wr_cnt == 2'd3) begin
                            beat_cnt <= 2'd0;
                            if (flush_active || req_dcbz_r)
                                next_state = L2_WB_DRAIN;
                            else
                                next_state = L2_FILL_REQ;
                        end else begin
                            beat_cnt   <= beat_cnt + 2'd1;
                            rd_beat_q0 <= rd_beat_q0 + 2'd1;
                            rd_beat_q1 <= rd_beat_q1 + 2'd1;
                            rd_beat_q2 <= rd_beat_q2 + 2'd1;
                            rd_beat_q3 <= rd_beat_q3 + 2'd1;
                        end
                    end

                    L2_WB_DRAIN: begin
                        if (!mem_we || !mem_busy) begin
                            if (mem_we && (beat_cnt == 2'd3)) begin
                                mem_we     <= 1'b0;
                                vic_pend_r <= 1'b0;
                                if (flush_active) begin
                                    if (&init_idx)
                                        flush_at_end <= 1'b1;
                                    else
                                        init_idx <= init_idx + 1'b1;
                                    next_state = L2_FLUSH_SCAN;
                                end else if (req_dcbz_r) begin
                                    beat_cnt   <= 2'd0;
                                    wr_beat_q0 <= 2'd0;
                                    wr_beat_q1 <= 2'd0;
                                    wr_beat_q2 <= 2'd0;
                                    wr_beat_q3 <= 2'd0;
                                    next_state = L2_DCBZ_ZERO;
                                end else begin
                                    next_state = L2_IDLE;
                                end
                            end else begin
                                logic [1:0] wb_idx;
                                wb_idx       = mem_we ? (beat_cnt + 2'd1) : 2'd0;
                                mem_we       <= 1'b1;
                                mem_burstcnt <= 8'd1;
                                mem_addr     <= {4'b0011, victim_tag_r, req_set, wb_idx};
                                mem_be       <= 8'hFF;
                                mem_wdata    <= vic_buf_q;
                                beat_cnt     <= wb_idx;
                            end
                        end
                    end

                    L2_FILL_REQ: begin
                        if (!mem_busy) begin
                            mem_we <= 1'b0;
                            if (!mem_we) begin
                                mem_rd       <= 1'b1;
                                mem_burstcnt <= 8'd4;
                                mem_addr     <= {4'b0011, req_tag, req_set, 2'b00};
                                mem_be       <= 8'hFF;
                                beat_cnt     <= 2'd0;
                                wr_beat_q0   <= 2'd0;
                                wr_beat_q1   <= 2'd0;
                                wr_beat_q2   <= 2'd0;
                                wr_beat_q3   <= 2'd0;
                                next_state   = L2_FILL_WAIT;
                            end
                        end
                    end

                    L2_FILL_WAIT: begin
                        if (!mem_busy)
                            mem_rd <= 1'b0;
                        if (mem_rvalid) begin
                            if (beat_cnt == 2'd3) begin
                                mem_rd <= 1'b0;
                                if (req_we_r) begin
                                    grp_dirty_bm[req_grp] <= 1'b1;
                                    last_hit_valid_r      <= 1'b1;
                                    last_hit_line_addr    <= req_addr_r[27:5];
                                    last_hit_way_r        <= target_way_r;
                                    last_hit_way_q0       <= target_way_q0;
                                    last_hit_way_q1       <= target_way_q1;
                                    last_hit_way_q2       <= target_way_q2;
                                    last_hit_way_q3       <= target_way_q3;
                                    last_hit_set_q0       <= req_addr_q0[5 +: SETS_LOG2];
                                    last_hit_set_q1       <= req_addr_q1[5 +: SETS_LOG2];
                                    last_hit_set_q2       <= req_addr_q2[5 +: SETS_LOG2];
                                    last_hit_set_q3       <= req_addr_q3[5 +: SETS_LOG2];
                                end
                                beat_cnt   <= 2'd0;
                                next_state = vic_pend_r ? L2_WB_DRAIN : L2_IDLE;
                            end else begin
                                beat_cnt   <= beat_cnt + 2'd1;
                                wr_beat_q0 <= wr_beat_q0 + 2'd1;
                                wr_beat_q1 <= wr_beat_q1 + 2'd1;
                                wr_beat_q2 <= wr_beat_q2 + 2'd1;
                                wr_beat_q3 <= wr_beat_q3 + 2'd1;
                            end
                        end
                    end

                    L2_DCBZ_ZERO: begin
                        if (beat_cnt == 2'd3) begin
                            grp_dirty_bm[req_grp] <= 1'b1;
                            last_hit_valid_r      <= 1'b1;
                            last_hit_line_addr    <= req_addr_r[27:5];
                            last_hit_way_r        <= target_way_r;
                            last_hit_way_q0       <= target_way_q0;
                            last_hit_way_q1       <= target_way_q1;
                            last_hit_way_q2       <= target_way_q2;
                            last_hit_way_q3       <= target_way_q3;
                            last_hit_set_q0       <= req_addr_q0[5 +: SETS_LOG2];
                            last_hit_set_q1       <= req_addr_q1[5 +: SETS_LOG2];
                            last_hit_set_q2       <= req_addr_q2[5 +: SETS_LOG2];
                            last_hit_set_q3       <= req_addr_q3[5 +: SETS_LOG2];
                            next_state            = L2_IDLE;
                        end else begin
                            beat_cnt   <= beat_cnt + 2'd1;
                            wr_beat_q0 <= wr_beat_q0 + 2'd1;
                            wr_beat_q1 <= wr_beat_q1 + 2'd1;
                            wr_beat_q2 <= wr_beat_q2 + 2'd1;
                            wr_beat_q3 <= wr_beat_q3 + 2'd1;
                        end
                    end

                    L2_WR_HIT: begin
                        fast_wr_hit_r         <= 1'b0;
                        grp_dirty_bm[req_grp] <= 1'b1;
                        next_state            = L2_IDLE;
                    end

                    L2_FLUSH_SCAN: begin
                        if (!mem_we || !mem_busy) begin
                            mem_we <= 1'b0;
                            if (flush_at_end) begin
                                next_flush_magic = 1'b1;
                            end else if (!grp_dirty_bm[scan_grp]) begin
                                if (&scan_grp) begin
                                    flush_at_end     <= 1'b1;
                                    next_flush_magic = 1'b1;
                                end else begin
                                    init_idx <= (init_idx & ~GRP_MASK) + GRP_STEP;
                                end
                            end else begin
                                req_addr_r                 <= 28'd0;
                                req_addr_r[5 +: SETS_LOG2] <= init_idx[LINES_LOG2-1:1];
                                req_set_tag                <= init_idx[LINES_LOG2-1:1];
                                req_addr_q0                <= {init_idx[LINES_LOG2-1:1], 2'b00};
                                req_addr_q1                <= {init_idx[LINES_LOG2-1:1], 2'b00};
                                req_addr_q2                <= {init_idx[LINES_LOG2-1:1], 2'b00};
                                req_addr_q3                <= {init_idx[LINES_LOG2-1:1], 2'b00};
                                target_way_r               <= init_idx[0];
                                target_way_q0              <= init_idx[0];
                                target_way_q1              <= init_idx[0];
                                target_way_q2              <= init_idx[0];
                                target_way_q3              <= init_idx[0];
                                next_state                 = L2_FLUSH_TAG;
                            end
                        end
                    end

                    L2_FLUSH_TAG: begin
                        next_state = L2_FLUSH_CHK;
                    end

                    L2_FLUSH_CHK: begin
                        if (flush_dirty) begin
                            target_way_r  <= init_idx[0];
                            target_way_q0 <= init_idx[0];
                            target_way_q1 <= init_idx[0];
                            target_way_q2 <= init_idx[0];
                            target_way_q3 <= init_idx[0];
                            victim_tag_r  <= flush_tag_q[TAG_BITS-1:0];
                            vic_pend_r    <= 1'b1;
                            beat_cnt      <= 2'd0;
                            rd_beat_q0    <= 2'd0;
                            rd_beat_q1    <= 2'd0;
                            rd_beat_q2    <= 2'd0;
                            rd_beat_q3    <= 2'd0;
                            next_state    = L2_VIC_PREP;
                        end else if (&init_idx) begin
                            flush_at_end     <= 1'b1;
                            next_flush_magic = 1'b1;
                        end else begin
                            logic [LINES_LOG2-1:0] next_idx;
                            next_idx                   = init_idx + 1'b1;
                            init_idx                   <= next_idx;
                            req_addr_r[5 +: SETS_LOG2] <= next_idx[LINES_LOG2-1:1];
                            req_set_tag                <= next_idx[LINES_LOG2-1:1];
                            req_addr_q0                <= {next_idx[LINES_LOG2-1:1], 2'b00};
                            req_addr_q1                <= {next_idx[LINES_LOG2-1:1], 2'b00};
                            req_addr_q2                <= {next_idx[LINES_LOG2-1:1], 2'b00};
                            req_addr_q3                <= {next_idx[LINES_LOG2-1:1], 2'b00};
                            target_way_r               <= next_idx[0];
                            target_way_q0              <= next_idx[0];
                            target_way_q1              <= next_idx[0];
                            target_way_q2              <= next_idx[0];
                            target_way_q3              <= next_idx[0];
                            if ((init_idx & GRP_MASK) == GRP_MASK)
                                next_state = L2_FLUSH_SCAN;
                            else
                                next_state = L2_FLUSH_TAG;
                        end
                    end

                    default: next_state = L2_IDLE;
                endcase
            end
        end

        state          <= next_state;
        flush_magic_st <= next_flush_magic;
        in_idle_tag    <= (next_state == L2_IDLE) && !next_flush_magic;
        in_idle_q0     <= (next_state == L2_IDLE) && !next_flush_magic;
        in_idle_q1     <= (next_state == L2_IDLE) && !next_flush_magic;
        in_idle_q2     <= (next_state == L2_IDLE) && !next_flush_magic;
        in_idle_q3     <= (next_state == L2_IDLE) && !next_flush_magic;
        in_lookup_q0   <= (next_state == L2_LOOKUP) && !next_flush_magic;
        in_lookup_q1   <= (next_state == L2_LOOKUP) && !next_flush_magic;
        in_lookup_q2   <= (next_state == L2_LOOKUP) && !next_flush_magic;
        in_lookup_q3   <= (next_state == L2_LOOKUP) && !next_flush_magic;
    end

endmodule
