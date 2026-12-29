// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  scsi_cdda_engine.sv -- SCSI-2 / MMC Multi-Track TOC & Redbook CD-DA Engine
//
//  Implements:
//    - 1 KB M10K "MCDA" 99-track TOC cache (probed at VD1 LBA 0x7FFF_0000..1
//      on mount, with automatic fallback to 1-track data ISO on stock builds)
//    - Divider-free MSF <-> LBA conversion & sequential M10K track lookup
//    - READ TOC (0x43, LBA/MSF, Format 0/1) & READ SUB-CHANNEL (0x42, SubQ)
//    - PLAY AUDIO (10)/(12)/MSF/TRACK_INDEX (0x45/0xA5/0x47/0x48), SCAN (0xBA),
//      PAUSE/RESUME (0x4B), STOP PLAY/SCAN (0x4E), & Mode Page 0x0E Volume
//    - 4 KB M10K (1024-frame) 44.1 kHz Redbook stereo streamer -> CS4231A AUX1
//
//  References:
//    - ANSI X3.131-1994 Small Computer System Interface-2 (SCSI-2, Clause 14)
//    - SFF-8020i / ANSI NCITS 304-1997 (MMC-1 CD-ROM Audio Commands)
//============================================================================

module scsi_cdda_engine #(
    parameter int CLK_HZ = 33_333_333
)(
    input  logic        clk,
    input  logic        pwr_rst,
    input  logic        rst,

    // Disc Mount & Foreground Arbitration (VD1 = SCSI CD-ROM ID 3)
    input  logic        cd_mounted,
    input  logic        cd_media_loaded,
    input  logic [31:0] cd_fallback_sectors, // 2048B sector count when no MCDA blob
    input  logic        fg_cd_idle,          // 1 when foreground SCSI target is not using VD1

    output logic        bg_cd_active,        // 1 while TOC probe or CD-DA block read owns VD1
    output logic [31:0] bg_cd_sd_lba,
    output logic        bg_cd_sd_rd,
    input  logic        cd_sd_ack,
    input  logic  [8:0] sd_buff_addr,
    input  logic  [7:0] sd_buff_dout,
    input  logic        sd_buff_wr,

    // Mode Page 0x0E (CD-ROM Audio Control Page) State
    input  logic        mp0e_we,
    input  logic        mp0e_sotc_in,
    input  logic  [3:0] mp0e_p0_sel_in,
    input  logic  [7:0] mp0e_p0_vol_in,
    input  logic  [3:0] mp0e_p1_sel_in,
    input  logic  [7:0] mp0e_p1_vol_in,
    output logic        mp0e_sotc,
    output logic  [3:0] mp0e_p0_sel,
    output logic  [7:0] mp0e_p0_vol,
    output logic  [3:0] mp0e_p1_sel,
    output logic  [7:0] mp0e_p1_vol,

    // Foreground CDB Command Request Interface (shares pre-decoded LBA/count from ncr53c810_scsi)
    input  logic        cmd_req,
    input  logic  [7:0] cmd_op,
    input  logic        cmd_cdb1_msf,
    input  logic        cmd_cdb1_rev,
    input  logic [31:0] cmd_cdb_lba,         // {cdb[2], cdb[3], cdb[4], cdb[5]}
    input  logic  [7:0] cmd_cdb6,
    input  logic [31:0] cmd_cdb_cnt,         // {16'd0, cdb[7], cdb[8]} or {cdb[6..9]} for 0xA5
    input  logic        cmd_cdb_cnt_nz,
    input  logic  [1:0] cmd_cdb9_hi,         // cdb[9][7:6]
    input  logic        stop_on_data_read,   // Asserted when host issues data READ(6/10/12) or eject

    output logic        cmd_done,
    output logic        cmd_err,
    output logic  [7:0] cmd_sense_key,
    output logic  [7:0] cmd_sense_asc,
    output logic  [9:0] resp_len,
    output logic        resp_we,
    output logic  [8:0] resp_addr,
    output logic  [7:0] resp_data,

    // 44.1 kHz Stereo PCM Output -> CS4231A AUX1
    output logic signed [15:0] cdda_out_l,
    output logic signed [15:0] cdda_out_r
);

    localparam logic [31:0] MCDA_TOC_BLK   = 32'h7FFF_0000;
    localparam logic [31:0] MCDA_AUDIO_BLK = 32'h4000_0000;
    localparam logic [23:0] CDDA_44K1_INC  = 24'(((64'd44_100 << 24) + 64'(CLK_HZ / 2)) / 64'(CLK_HZ));

    // -----------------------------------------------------------------------
    // 1. 1 KB M10K "MCDA" TOC RAM & 4 KB M10K (1024 x 32b) CD-DA Sample Ring
    // -----------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic  [7:0] toc_ram   [0:1023];
    (* ramstyle = "M10K" *) logic [31:0] cdda_ring [0:1023];

    logic        toc_we;
    logic  [9:0] toc_waddr, toc_raddr;
    logic  [7:0] toc_wdata, toc_rdata;

    logic        ring_we;
    logic  [9:0] ring_waddr, ring_raddr;
    logic [31:0] ring_wdata, ring_rdata;

    always_ff @(posedge clk) begin
        if (toc_we)  toc_ram[toc_waddr]    <= toc_wdata;
        toc_rdata <= toc_ram[toc_raddr];

        if (ring_we) cdda_ring[ring_waddr] <= ring_wdata;
        ring_rdata <= cdda_ring[ring_raddr];
    end

    // TOC Metadata
    logic        cd_mounted_d1;
    logic        toc_probe_pend;
    logic        toc_mcda_valid;
    logic  [3:0] toc_hdr_magic;
    logic  [7:0] toc_num_trks;
    logic  [7:0] toc_num_sess;
    logic  [7:0] toc_last_sess_trk;
    logic [19:0] toc_leadout_lba;

    wire  [7:0]  eff_num_trks      = (toc_mcda_valid && toc_num_trks != 8'd0) ?
                                     ((toc_num_trks > 8'd62) ? 8'd62 : toc_num_trks) : 8'd1;
    wire  [7:0]  eff_num_sess      = (toc_mcda_valid && toc_num_sess != 8'd0) ? toc_num_sess : 8'd1;
    wire  [7:0]  eff_last_sess_trk = (toc_mcda_valid && toc_num_sess != 8'd0) ? toc_last_sess_trk : 8'd1;
    wire [19:0]  eff_leadout_lba   = toc_mcda_valid ? toc_leadout_lba : cd_fallback_sectors[19:0];

    // -----------------------------------------------------------------------
    // 2. Shared 21-bit Sequential LBA <-> MSF Converter (reuses ALU for +150/-150)
    // -----------------------------------------------------------------------
    logic        msf_busy, msf_to_lba, msf_use_end;
    logic  [2:0] msf_step;
    logic [19:0] msf_rem;
    logic  [7:0] msf_m, msf_s, msf_f;

    wire  [7:0] msf_in_s = msf_use_end ? cmd_cdb_cnt[15:8] : cmd_cdb_lba[15:8];
    wire  [7:0] msf_in_f = msf_use_end ? cmd_cdb_cnt[7:0]  : cmd_cdb_lba[7:0];

    wire msf_ge4500 = (msf_rem >= 20'd4500);
    wire msf_ge75   = (msf_rem >= 20'd75);

    logic [20:0] msf_alu_lhs, msf_alu_rhs, msf_alu_res;
    logic        msf_alu_sub;
    always_comb begin
        if (!msf_to_lba) begin
            msf_alu_lhs = {1'b0, msf_rem};
            if (msf_step == 3'd0) begin
                msf_alu_rhs = 21'd150;
                msf_alu_sub = 1'b0; // +150 pregap offset
            end else begin
                msf_alu_rhs = msf_ge4500 ? 21'd4500 : 21'd75;
                msf_alu_sub = 1'b1;
            end
        end else begin
            unique case (msf_step)
                3'd1,
                3'd3: begin msf_alu_lhs = {1'b0, msf_rem[15:0], 4'd0}; msf_alu_rhs = {1'b0, msf_rem};   msf_alu_sub = 1'b1; end
                3'd2: begin msf_alu_lhs = {1'b0, msf_rem[17:0], 2'd0}; msf_alu_rhs = {13'd0, msf_in_s}; msf_alu_sub = 1'b0; end
                3'd4: begin msf_alu_lhs = {1'b0, msf_rem[17:0], 2'd0}; msf_alu_rhs = {1'b0, msf_rem};   msf_alu_sub = 1'b0; end
                3'd5: begin msf_alu_lhs = {1'b0, msf_rem};             msf_alu_rhs = {13'd0, msf_in_f}; msf_alu_sub = 1'b0; end
                default: begin msf_alu_lhs = {1'b0, msf_rem};          msf_alu_rhs = 21'd150;           msf_alu_sub = 1'b1; end
            endcase
        end
        msf_alu_res = msf_alu_sub ? (msf_alu_lhs - msf_alu_rhs) : (msf_alu_lhs + msf_alu_rhs);
    end

    // -----------------------------------------------------------------------
    // 3. Playback State, Background Block Fetcher, & Command FSM
    // -----------------------------------------------------------------------
    typedef enum logic [1:0] {
        AST_NONE      = 2'd0, // 0x15
        AST_PLAYING   = 2'd1, // 0x11
        AST_PAUSED    = 2'd2, // 0x12
        AST_COMPLETED = 2'd3  // 0x13
    } astat_t;

    astat_t      play_state;
    logic        scan_active, scan_rev;
    logic [19:0] fetch_lba;
    logic [19:0] head_lba;
    logic [19:0] stop_lba;
    logic  [9:0] samples_in_sec;

    logic [10:0] ring_wr_ptr, ring_cmt_ptr, ring_rd_ptr;
    wire  [10:0] ring_count = ring_cmt_ptr - ring_rd_ptr;

    typedef enum logic [3:0] {
        BG_IDLE      = 4'd0,
        BG_TOC_BLK0  = 4'd1,
        BG_TOC_BLK1  = 4'd2,
        BG_HYB_PVD   = 4'd3,
        BG_HYB_PREP  = 4'd4,
        BG_HYB_PROBE = 4'd5,
        BG_HYB_WR    = 4'd6,
        BG_AUD_REQ   = 4'd7,
        BG_AUD_WAIT  = 4'd8
    } bg_st_t;

    bg_st_t      bg_st;
    logic  [2:0] bg_part;
    logic [11:0] bg_frame_bidx;
    logic  [7:0] bg_b0, bg_b1, bg_b2;

    // O(1) Hybrid-BFS multi-session chainer (ISO9660 PVD -> x86 "1SFB" -> PowerPC "BFS1")
    logic [19:0] hyb_cd_lba, hyb_next_base, hyb_nblks;
    logic        hyb_sub512, hyb_pvd_b84, hyb_go_prep;
    logic  [2:0] hyb_step;
    logic  [5:0] hyb_magic_ok;
    logic  [3:0] hyb_hit_x86, hyb_hit_ppc;
    logic  [4:0] hyb_bshift;
    logic  [2:0] hyb_wslot;
    logic  [1:0] hyb_wsub;

    wire [19:0] hyb_step_off  = (hyb_step == 3'd0) ? 20'd150 :
                                (hyb_step == 3'd1) ? 20'd151 :
                                (hyb_step == 3'd2) ? 20'd152 :
                                (hyb_step == 3'd3) ? 20'd0   :
                                (hyb_step == 3'd4) ? 20'd1   :
                                (hyb_step == 3'd5) ? 20'd2   :
                                (hyb_step == 3'd6) ? 20'd300 : 20'd302;
    wire [19:0] hyb_cand_lba  = hyb_next_base + hyb_step_off;
    wire [19:0] hyb_tlen_2k   = (hyb_bshift == 5'd10) ? {1'b0, hyb_nblks[19:1]} :
                                (hyb_bshift == 5'd12) ? {hyb_nblks[18:0], 1'b0} :
                                (hyb_bshift == 5'd13) ? {hyb_nblks[17:0], 2'b00} : hyb_nblks;

    assign bg_cd_active = (bg_st != BG_IDLE);
    wire [22:0] fetch_lba_x5  = {1'b0, fetch_lba, 2'b00} + {3'd0, fetch_lba};
    wire [31:0] bg_aud_lba    = {MCDA_AUDIO_BLK[31:23], fetch_lba_x5 + {20'd0, bg_part}};
    assign      bg_cd_sd_lba  = (bg_st == BG_TOC_BLK0) ? MCDA_TOC_BLK :
                                (bg_st == BG_TOC_BLK1) ? (MCDA_TOC_BLK + 32'd1) :
                                (bg_st == BG_HYB_PVD || bg_st == BG_HYB_PROBE) ? {10'd0, hyb_cd_lba, 1'b0, hyb_sub512} :
                                bg_aud_lba;

    (* syn_encoding = "user" *) typedef enum logic [3:0] {
        C_IDLE        = 4'd0,
        C_TOC_HDR     = 4'd1,
        C_TOC_PREP    = 4'd2,
        C_RD_ENT      = 4'd3,
        C_TOC_MSF     = 4'd4,
        C_TOC_EMIT    = 4'd5,
        C_SUB_ABS_MSF = 4'd6,
        C_SUB_REL_MSF = 4'd7,
        C_SUB_EMIT    = 4'd8,
        C_MSF_START   = 4'd9,
        C_MSF_END     = 4'd10,
        C_SCAN_MSF    = 4'd11,
        C_DONE        = 4'd12
    } cmd_st_t;

    cmd_st_t     c_st;
    logic  [1:0] c_rd_caller;
    logic  [7:0] c_trk_idx, c_trk_end, c_sub_trk, c_sub_ctrl;
    logic  [2:0] c_rd_sub;
    logic  [8:0] c_out_idx;
    logic  [9:0] c_alloc_len;
    logic        c_msf, c_leadout_phase;
    logic  [1:0] c_toc_fmt;
    logic  [7:0] c_cur_ctrl;
    logic [19:0] c_cur_lba, c_trk_start_lba, c_play_start;
    logic  [7:0] c_abs_m, c_abs_s, c_abs_f;
    logic  [7:0] c_ast_snap;

    assign cmd_sense_key = cmd_err ? 8'h05 : 8'h00;

    // Precomputed CDB / state-driven LBA & play range muxes (eliminates wide blocking-local selectors!)
    wire        fetch_at_stop   = (fetch_lba >= stop_lba);
    wire [19:0] head_rel_lba    = (head_lba >= c_trk_start_lba) ? (head_lba - c_trk_start_lba) : 20'd0;
    wire [19:0] lba_scan_step   = scan_active ? (scan_rev ? 20'hFFFF1 : 20'd15) : 20'd1;
    wire [19:0] fetch_lba_next  = fetch_lba + lba_scan_step;
    wire [19:0] head_lba_next   = head_lba  + lba_scan_step;
    wire  [9:0] cmd_alloc_clamp = (|cmd_cdb_cnt[15:9]) ? 10'd512 : {1'b0, cmd_cdb_cnt[8:0]};
    wire  [9:0] c_out_idx_p1    = {1'b0, c_out_idx} + 10'd1;
    wire  [7:0] trk_inc_in      = (c_st == C_IDLE) ? eff_num_trks :
                                  (c_st == C_RD_ENT && c_rd_caller == 2'd2) ? c_trk_end : c_trk_idx;
    wire  [7:0] trk_inc_p1      = trk_inc_in + 8'd1;
    wire  [9:0] toc_raddr_step  = toc_raddr + ((c_rd_sub == 3'd0) ? 10'd2 : 10'd1);
    wire  [6:0] toc_trk_base_in = (c_st == C_IDLE && cmd_op == 8'h42) ? 7'd1 :
                                  (c_st == C_IDLE) ? cmd_cdb_lba[14:8] :
                                  (c_st == C_RD_ENT && c_rd_caller == 2'd2) ? c_trk_end[6:0] : c_trk_idx[6:0];
    wire  [6:0] toc_trk_slot    = toc_trk_base_in + ((c_st == C_IDLE || c_st == C_TOC_HDR) ? 7'd1 : 7'd2);
    wire  [9:0] toc_trk_raddr   = {toc_trk_slot, 3'b000};
    wire [19:0] ent_tlba        = {toc_rdata[3:0], c_cur_lba[15:0]};

    wire [19:0] idle_s_lba   = (cmd_op == 8'hCA || (cmd_op != 8'hBA && cmd_cdb_lba == 32'hFFFF_FFFF)) ?
                               head_lba : cmd_cdb_lba[19:0];
    wire [20:0] idle_end_sum = {1'b0, idle_s_lba} + ((|cmd_cdb_cnt[31:20]) ? 21'h10_0000 : {1'b0, cmd_cdb_cnt[19:0]});
    wire        msf_start_ff = (cmd_cdb_lba[23:0] == 24'hFF_FFFF);

    // Pre-decoded CD-DA CDB opcode class (breaks 256-way cmd_op mux fan-in in C_IDLE)
    logic [3:0] cmd_op_cls;
    always_comb begin
        unique case (cmd_op)
            8'h43:        cmd_op_cls = 4'd1; // READ TOC
            8'h42:        cmd_op_cls = 4'd2; // READ SUB-CHANNEL
            8'h45, 8'hA5: cmd_op_cls = 4'd3; // PLAY AUDIO (10)/(12)
            8'h47:        cmd_op_cls = 4'd4; // PLAY AUDIO MSF
            8'h48:        cmd_op_cls = 4'd5; // PLAY AUDIO TRACK/INDEX
            8'h4B:        cmd_op_cls = 4'd6; // PAUSE / RESUME
            8'h4E:        cmd_op_cls = 4'd7; // STOP PLAY / SCAN
            8'hBA, 8'hCA: cmd_op_cls = 4'd8; // SCAN
            default:      cmd_op_cls = 4'd0;
        endcase
    end

    // Two shared foreground 20-bit LBA comparators (replaces 9 parallel comparators)
    logic [19:0] fg_cmp1_a, fg_cmp1_b, fg_cmp2_a, fg_cmp2_b;
    always_comb begin
        unique case (c_st)
            C_IDLE:     begin fg_cmp1_a = idle_s_lba;   fg_cmp1_b = eff_leadout_lba; end
            C_MSF_END:  begin fg_cmp1_a = c_play_start; fg_cmp1_b = eff_leadout_lba; end
            C_SCAN_MSF: begin fg_cmp1_a = msf_rem;      fg_cmp1_b = eff_leadout_lba; end
            default:    begin fg_cmp1_a = head_lba;     fg_cmp1_b = ent_tlba;        end
        endcase

        unique case (c_st)
            C_IDLE: begin
                if (cmd_op == 8'h45 || cmd_op == 8'hA5) begin
                    fg_cmp2_a = idle_end_sum[19:0]; fg_cmp2_b = eff_leadout_lba;
                end else begin
                    fg_cmp2_a = idle_s_lba;         fg_cmp2_b = stop_lba;
                end
            end
            C_MSF_END:  begin fg_cmp2_a = msf_rem;      fg_cmp2_b = eff_leadout_lba; end
            C_SCAN_MSF: begin fg_cmp2_a = msf_rem;      fg_cmp2_b = stop_lba;        end
            default:    begin fg_cmp2_a = c_play_start; fg_cmp2_b = ent_tlba;        end
        endcase
    end
    wire fg_cmp1_lt = (fg_cmp1_a < fg_cmp1_b);
    wire fg_cmp2_ge = (fg_cmp2_a >= fg_cmp2_b);

    logic [19:0] msf_init_val, play_s_val, play_e_val;
    always_comb begin
        unique case (c_st)
            C_TOC_PREP:    msf_init_val = c_leadout_phase ? eff_leadout_lba : 20'd0;
            C_RD_ENT:      msf_init_val = ent_tlba;
            C_SUB_ABS_MSF: msf_init_val = head_lba;
            C_SUB_REL_MSF: msf_init_val = head_rel_lba;
            C_MSF_START:   msf_init_val = {12'd0, cmd_cdb6};
            default:       msf_init_val = {12'd0, (cmd_op == 8'h47 && msf_start_ff) ? cmd_cdb6 : cmd_cdb_lba[23:16]};
        endcase

        unique case (c_st)
            C_IDLE:     play_s_val = idle_s_lba;
            C_MSF_END:  play_s_val = c_play_start;
            C_SCAN_MSF: play_s_val = msf_rem;
            default:    play_s_val = (c_trk_idx == cmd_cdb_lba[15:8]) ? ent_tlba : c_play_start;
        endcase

        unique case (c_st)
            C_IDLE:     play_e_val = (cmd_op == 8'h45 || cmd_op == 8'hA5) ? ((idle_end_sum[20] || fg_cmp2_ge) ? eff_leadout_lba : idle_end_sum[19:0]) :
                                     (fg_cmp2_ge ? eff_leadout_lba : stop_lba);
            C_MSF_END:  play_e_val = fg_cmp2_ge ? eff_leadout_lba : msf_rem;
            C_SCAN_MSF: play_e_val = fg_cmp2_ge ? eff_leadout_lba : stop_lba;
            default:    play_e_val = (c_trk_idx != cmd_cdb_lba[15:8] && !fg_cmp2_ge) ? ent_tlba : eff_leadout_lba;
        endcase
    end

    // Compact combinational response byte generator (shared 3-byte MSF/LBA field picker)
    logic  [7:0] resp_data_next;
    wire         is_mcn_isrc  = (cmd_cdb_lba[23:16] == 8'h02 || cmd_cdb_lba[23:16] == 8'h03);
    wire   [9:0] sub_full_len = !cmd_cdb_lba[30] ? 10'd4 : (is_mcn_isrc ? 10'd24 : 10'd16);

    wire        emit_is_sub_abs = (c_st != C_TOC_EMIT) && !c_out_idx[2];
    wire [19:0] emit_lba_src    = (c_st == C_TOC_EMIT) ? c_cur_lba : (emit_is_sub_abs ? head_lba : head_rel_lba);
    wire  [7:0] emit_m_src      = emit_is_sub_abs ? c_abs_m : msf_m;
    wire  [7:0] emit_s_src      = emit_is_sub_abs ? c_abs_s : msf_s;
    wire  [7:0] emit_f_src      = emit_is_sub_abs ? c_abs_f : msf_f;
    wire  [1:0] emit_addr_lane  = (c_st == C_TOC_EMIT) ? c_rd_sub[1:0] : c_out_idx[1:0];
    wire  [7:0] emit_addr_byte  = (emit_addr_lane == 2'd1) ? (c_msf ? emit_m_src : {4'h0, emit_lba_src[19:16]}) :
                                  (emit_addr_lane == 2'd2) ? (c_msf ? emit_s_src : emit_lba_src[15:8]) :
                                  (emit_addr_lane == 2'd3) ? (c_msf ? emit_f_src : emit_lba_src[7:0]) : 8'h00;

    always_comb begin
        logic [15:0] toc_dlen;
        logic  [7:0] sub_b;

        if (c_toc_fmt == 2'd1 || c_leadout_phase)
            toc_dlen = 16'd10;
        else
            toc_dlen = 16'd2 + ({8'd0, (c_trk_end - c_trk_idx + 8'd2)} << 3);

        if (c_out_idx[3]) begin
            sub_b = is_mcn_isrc ? 8'h00 : emit_addr_byte;
        end else begin
            unique case (c_out_idx[2:0])
                3'd1: sub_b = c_ast_snap;
                3'd3: sub_b = cmd_cdb_lba[30] ? (is_mcn_isrc ? 8'd20 : 8'd12) : 8'd0;
                3'd4: sub_b = is_mcn_isrc ? cmd_cdb_lba[23:16] : 8'h01;
                3'd5: sub_b = is_mcn_isrc ? 8'h00 : c_sub_ctrl;
                3'd6: sub_b = is_mcn_isrc ? ((cmd_cdb_lba[23:16] == 8'h03) ? cmd_cdb6 : 8'h00) : c_sub_trk;
                3'd7: sub_b = is_mcn_isrc ? 8'h00 : 8'h01;
                default: sub_b = 8'h00;
            endcase
        end

        if (c_st == C_TOC_HDR) begin
            unique case (c_out_idx[1:0])
                2'd0: resp_data_next = toc_dlen[15:8];
                2'd1: resp_data_next = toc_dlen[7:0];
                2'd2: resp_data_next = 8'd1;
                2'd3: resp_data_next = (c_toc_fmt == 2'd1) ? eff_num_sess : eff_num_trks;
            endcase
        end else if (c_st == C_TOC_EMIT) begin
            if (c_rd_sub[2])
                resp_data_next = emit_addr_byte;
            else if (c_rd_sub[1:0] == 2'd1)
                resp_data_next = c_cur_ctrl;
            else if (c_rd_sub[1:0] == 2'd2)
                resp_data_next = c_leadout_phase ? 8'hAA : c_trk_idx;
            else
                resp_data_next = 8'h00;
        end else begin
            resp_data_next = (c_out_idx[8:4] == 5'd0) ? sub_b : 8'h00;
        end
    end

    // 44.1 kHz Output Phase (24-bit NCO = 8 ppm) & Dedicated 18x18 DSP Volume Scaler
    logic [23:0] aud_nco;
    logic  [2:0] vol_st;
    logic signed [17:0] vol_dsp_a, vol_dsp_b;
    logic signed [35:0] vol_dsp_p;

    wire  [3:0] vol_psel_raw = (vol_st == 3'd2) ? mp0e_p0_sel : mp0e_p1_sel;
    wire  [1:0] vol_psel_eff = (|vol_psel_raw[3:2]) ? 2'b00 : vol_psel_raw[1:0];
    wire signed [16:0] vol_lr_avg = (17'($signed(ring_rdata[15:0])) + 17'($signed(ring_rdata[31:16]))) >>> 1;
    wire signed [17:0] vol_ch_sel = (vol_psel_eff == 2'b01) ? 18'($signed(ring_rdata[15:0])) :
                                    (vol_psel_eff == 2'b10) ? 18'($signed(ring_rdata[31:16])) :
                                    (vol_psel_eff == 2'b11) ? 18'(vol_lr_avg) : 18'sd0;

    always_ff @(posedge clk) begin
        if (vol_st == 3'd2 || vol_st == 3'd3) begin
            vol_dsp_a <= vol_ch_sel;
            vol_dsp_b <= $signed({10'd0, (vol_st == 3'd2) ? mp0e_p0_vol : mp0e_p1_vol});
        end
        vol_dsp_p <= vol_dsp_a * vol_dsp_b;
    end

    always_ff @(posedge clk) begin
        toc_we    <= 1'b0;
        ring_we   <= 1'b0;
        resp_we   <= 1'b0;
        resp_data <= resp_data_next;
        resp_addr <= c_out_idx;
        cmd_done  <= 1'b0;

        if (pwr_rst) begin
            cd_mounted_d1     <= 1'b0;
            toc_probe_pend    <= 1'b0;
            toc_mcda_valid    <= 1'b0;
            toc_hdr_magic     <= 4'b0000;
            toc_num_trks      <= 8'd1;
            toc_num_sess      <= 8'd0;
            toc_last_sess_trk <= 8'd1;
            toc_leadout_lba   <= 20'd0;
        end else begin
            cd_mounted_d1 <= cd_mounted;
            if (cd_mounted_d1) begin
                toc_probe_pend    <= (cd_fallback_sectors != 32'd0);
                toc_mcda_valid    <= 1'b0;
                toc_hdr_magic     <= 4'b0000;
                toc_num_trks      <= 8'd1;
                toc_num_sess      <= 8'd0;
                toc_last_sess_trk <= 8'd1;
                toc_leadout_lba   <= 20'd0;
            end
        end

        if (rst) begin
            msf_busy       <= 1'b0;
            msf_to_lba     <= 1'b0;
            msf_use_end    <= 1'b0;
            msf_step       <= 3'd0;

            bg_st          <= BG_IDLE;
            bg_cd_sd_rd    <= 1'b0;

            mp0e_sotc      <= 1'b0;
            mp0e_p0_sel    <= 4'h1;
            mp0e_p0_vol    <= 8'hFF;
            mp0e_p1_sel    <= 4'h2;
            mp0e_p1_vol    <= 8'hFF;

            play_state     <= AST_NONE;
            scan_active    <= 1'b0;
            scan_rev       <= 1'b0;
            head_lba       <= 20'd0;
            samples_in_sec <= 10'd0;
            ring_wr_ptr    <= 11'd0;
            ring_cmt_ptr   <= 11'd0;
            ring_rd_ptr    <= 11'd0;

            c_st           <= C_IDLE;
            c_cur_ctrl     <= 8'h14;

            cmd_err        <= 1'b0;
            cmd_sense_asc  <= 8'h00;
            resp_len       <= 10'd0;

            aud_nco        <= 24'd0;
            vol_st         <= 3'd0;
            cdda_out_l     <= 16'sd0;
            cdda_out_r     <= 16'sd0;
        end else begin
            logic       do_ring_flush, do_start_play, do_cmd_err;
            logic       do_start_scan, do_scan_rev;
            logic [7:0] cmd_err_asc_in;
            logic       msf_go_l2m, msf_go_m2l, msf_go_add150, msf_go_end;
            logic       out_idx_clr, out_idx_inc;
            logic       toc_raddr_ld_trk, toc_raddr_step_en;
            logic       trk_idx_ld;
            logic [1:0] trk_idx_sel;
            logic       cdda_out_clr;

            do_ring_flush     = 1'b0;
            do_start_play     = 1'b0;
            do_start_scan     = 1'b0;
            do_scan_rev       = 1'b0;
            do_cmd_err        = 1'b0;
            cmd_err_asc_in    = 8'h00;
            msf_go_l2m        = 1'b0;
            msf_go_m2l        = 1'b0;
            msf_go_add150     = 1'b0;
            msf_go_end        = 1'b0;
            out_idx_clr       = 1'b0;
            out_idx_inc       = 1'b0;
            toc_raddr_ld_trk  = 1'b0;
            toc_raddr_step_en = 1'b0;
            trk_idx_ld        = 1'b0;
            trk_idx_sel       = 2'd0;
            cdda_out_clr      = 1'b0;

            if (ring_we)
                ring_cmt_ptr <= ring_cmt_ptr + 11'd1;

            if (mp0e_we) begin
                mp0e_sotc   <= mp0e_sotc_in;
                mp0e_p0_sel <= mp0e_p0_sel_in;
                mp0e_p0_vol <= mp0e_p0_vol_in;
                mp0e_p1_sel <= mp0e_p1_sel_in;
                mp0e_p1_vol <= mp0e_p1_vol_in;
            end

            // Sequential MSF <-> LBA step
            if (msf_busy) begin
                if (!msf_to_lba) begin
                    if (msf_step == 3'd0) begin
                        msf_rem  <= msf_alu_res[19:0]; // +150 pregap
                        msf_step <= 3'd1;
                    end else if (msf_ge4500 || msf_ge75) begin
                        msf_rem <= msf_alu_res[19:0];
                        if (msf_ge4500) msf_m <= msf_m + 8'd1;
                        else            msf_s <= msf_s + 8'd1;
                    end else begin
                        msf_f    <= msf_rem[7:0];
                        msf_busy <= 1'b0;
                    end
                end else begin
                    if (msf_step == 3'd6) begin
                        msf_rem  <= msf_alu_res[20] ? 20'd0 : msf_alu_res[19:0];
                        msf_busy <= 1'b0;
                    end else begin
                        msf_rem  <= msf_alu_res[19:0];
                        msf_step <= msf_step + 3'd1;
                    end
                end
            end

            if (cd_mounted || !cd_media_loaded || stop_on_data_read) begin
                play_state     <= AST_NONE;
                scan_active    <= 1'b0;
                do_ring_flush  = 1'b1;
                ring_raddr     <= 10'd0;
                samples_in_sec <= 10'd0;
                cdda_out_clr   = 1'b1;
            end

            // A. Background VD1 TOC Probe & Redbook 5x512B Frame Streamer
            unique case (bg_st)
                BG_IDLE: begin
                    if (fg_cd_idle && c_st == C_IDLE && !cmd_req) begin
                        if (toc_probe_pend && cd_media_loaded) begin
                            toc_hdr_magic     <= 4'b0000;
                            toc_num_sess      <= 8'd0;
                            toc_last_sess_trk <= 8'd1;
                            bg_cd_sd_rd       <= 1'b1;
                            bg_st             <= BG_TOC_BLK0;
                        end else if (play_state == AST_PLAYING && cd_media_loaded &&
                                     !fetch_at_stop && ring_count <= 11'd436) begin
                            bg_part       <= 3'd0;
                            bg_frame_bidx <= 12'd0;
                            bg_cd_sd_rd   <= 1'b1;
                            bg_st         <= BG_AUD_WAIT;
                        end
                    end
                end

                BG_TOC_BLK0: begin
                    if (cd_sd_ack) begin
                        bg_cd_sd_rd <= 1'b0;
                        if (sd_buff_wr) begin
                            toc_we    <= 1'b1;
                            toc_waddr <= {1'b0, sd_buff_addr};
                            toc_wdata <= sd_buff_dout;
                            if (sd_buff_addr == 9'd0 && sd_buff_dout == "M") toc_hdr_magic[0] <= 1'b1;
                            if (sd_buff_addr == 9'd1 && sd_buff_dout == "C") toc_hdr_magic[1] <= 1'b1;
                            if (sd_buff_addr == 9'd2 && sd_buff_dout == "D") toc_hdr_magic[2] <= 1'b1;
                            if (sd_buff_addr == 9'd3 && sd_buff_dout == "A") toc_hdr_magic[3] <= 1'b1;
                            if (sd_buff_addr == 9'd6)  toc_num_trks           <= sd_buff_dout;
                            if (sd_buff_addr == 9'd8)  toc_leadout_lba[7:0]   <= sd_buff_dout;
                            if (sd_buff_addr == 9'd9)  toc_leadout_lba[15:8]  <= sd_buff_dout;
                            if (sd_buff_addr == 9'd10) toc_leadout_lba[19:16] <= sd_buff_dout[3:0];
                            if (sd_buff_addr >= 9'd16 && sd_buff_addr[2:0] == 3'd0) begin
                                logic [7:0] trk_n;
                                trk_n = {2'b00, sd_buff_addr[8:3]} - 8'd1;
                                if (trk_n <= ((toc_num_trks > 8'd62) ? 8'd62 : toc_num_trks) && sd_buff_dout[2]) begin
                                    toc_num_sess      <= toc_num_sess + 8'd1;
                                    toc_last_sess_trk <= trk_n;
                                end
                            end
                        end
                    end else if (!bg_cd_sd_rd) begin
                        bg_cd_sd_rd <= 1'b1;
                        bg_st       <= BG_TOC_BLK1;
                    end
                end

                BG_TOC_BLK1: begin
                    if (cd_sd_ack) begin
                        bg_cd_sd_rd <= 1'b0;
                        if (sd_buff_wr) begin
                            toc_we    <= 1'b1;
                            toc_waddr <= {1'b1, sd_buff_addr};
                            toc_wdata <= sd_buff_dout;
                        end
                    end else if (!bg_cd_sd_rd) begin
                        logic mcda_ok;
                        mcda_ok        = (toc_hdr_magic == 4'b1111) && (toc_num_trks != 8'd0);
                        toc_mcda_valid <= mcda_ok;
                        if (!mcda_ok)
                            toc_leadout_lba <= cd_fallback_sectors[19:0];
                        if (mcda_ok && (toc_num_trks > 8'd1)) begin
                            toc_probe_pend <= 1'b0;
                            bg_st          <= BG_IDLE;
                        end else if (mcda_ok ? (toc_leadout_lba > 20'd64) : (cd_fallback_sectors[31:6] != 26'd0)) begin
                            hyb_cd_lba    <= 20'd16;
                            hyb_sub512    <= 1'b0;
                            hyb_magic_ok  <= 6'd0;
                            hyb_pvd_b84   <= 1'b0;
                            hyb_next_base <= 20'd0;
                            bg_cd_sd_rd   <= 1'b1;
                            bg_st         <= BG_HYB_PVD;
                        end else begin
                            toc_probe_pend <= 1'b0;
                            bg_st          <= BG_IDLE;
                        end
                    end
                end

                BG_HYB_PVD: begin
                    if (cd_sd_ack) begin
                        bg_cd_sd_rd <= 1'b0;
                        if (sd_buff_wr) begin
                            if (sd_buff_addr == 9'd0  && sd_buff_dout == 8'h01) hyb_magic_ok[0] <= 1'b1;
                            if (sd_buff_addr == 9'd1  && sd_buff_dout == "C")   hyb_magic_ok[1] <= 1'b1;
                            if (sd_buff_addr == 9'd2  && sd_buff_dout == "D")   hyb_magic_ok[2] <= 1'b1;
                            if (sd_buff_addr == 9'd3  && sd_buff_dout == "0")   hyb_magic_ok[3] <= 1'b1;
                            if (sd_buff_addr == 9'd4  && sd_buff_dout == "0")   hyb_magic_ok[4] <= 1'b1;
                            if (sd_buff_addr == 9'd5  && sd_buff_dout == "1")   hyb_magic_ok[5] <= 1'b1;
                            if (sd_buff_addr == 9'd84) hyb_pvd_b84              <= (sd_buff_dout == 8'h00);
                            if (sd_buff_addr == 9'd85) hyb_next_base[19:16]     <= sd_buff_dout[3:0];
                            if (sd_buff_addr == 9'd86) hyb_next_base[15:8]      <= sd_buff_dout;
                            if (sd_buff_addr == 9'd87) hyb_next_base[7:0]       <= sd_buff_dout;
                        end
                    end else if (!bg_cd_sd_rd) begin
                        if (hyb_magic_ok == 6'b111111 && hyb_pvd_b84 &&
                            hyb_next_base != 20'd0 && ({1'b0, hyb_next_base} + 21'd16 < {1'b0, eff_leadout_lba})) begin
                            if (!toc_mcda_valid) begin
                                toc_mcda_valid    <= 1'b1;
                                toc_num_trks      <= 8'd1;
                                toc_num_sess      <= 8'd1;
                                toc_last_sess_trk <= 8'd1;
                                hyb_wslot         <= 3'd2;
                                hyb_cd_lba        <= 20'd0;
                                hyb_wsub          <= 2'd0;
                                hyb_go_prep       <= 1'b1;
                                bg_st             <= BG_HYB_WR;
                            end else begin
                                hyb_step   <= 3'd0;
                                hyb_sub512 <= 1'b1;
                                bg_st      <= BG_HYB_PREP;
                            end
                        end else begin
                            toc_probe_pend <= 1'b0;
                            bg_st          <= BG_IDLE;
                        end
                    end
                end

                BG_HYB_PREP: begin
                    if (hyb_cand_lba >= eff_leadout_lba) begin
                        if (hyb_step == 3'd7) begin
                            toc_probe_pend <= 1'b0;
                            bg_st          <= BG_IDLE;
                        end else begin
                            hyb_step   <= hyb_step + 3'd1;
                            hyb_sub512 <= 1'b1;
                        end
                    end else begin
                        hyb_cd_lba  <= hyb_cand_lba;
                        hyb_hit_x86 <= 4'd0;
                        hyb_hit_ppc <= 4'd0;
                        hyb_bshift  <= 5'd11;
                        hyb_nblks   <= 20'd0;
                        bg_cd_sd_rd <= 1'b1;
                        bg_st       <= BG_HYB_PROBE;
                    end
                end

                BG_HYB_PROBE: begin
                    if (cd_sd_ack) begin
                        bg_cd_sd_rd <= 1'b0;
                        if (sd_buff_wr) begin
                            if (sd_buff_addr == 9'd32 && sd_buff_dout == "1") hyb_hit_x86[0] <= 1'b1;
                            if (sd_buff_addr == 9'd33 && sd_buff_dout == "S") hyb_hit_x86[1] <= 1'b1;
                            if (sd_buff_addr == 9'd34 && sd_buff_dout == "F") hyb_hit_x86[2] <= 1'b1;
                            if (sd_buff_addr == 9'd35 && sd_buff_dout == "B") hyb_hit_x86[3] <= 1'b1;
                            if (sd_buff_addr == 9'd32 && sd_buff_dout == "B") hyb_hit_ppc[0] <= 1'b1;
                            if (sd_buff_addr == 9'd33 && sd_buff_dout == "F") hyb_hit_ppc[1] <= 1'b1;
                            if (sd_buff_addr == 9'd34 && sd_buff_dout == "S") hyb_hit_ppc[2] <= 1'b1;
                            if (sd_buff_addr == 9'd35 && sd_buff_dout == "1") hyb_hit_ppc[3] <= 1'b1;
                            if (sd_buff_addr == 9'd44) hyb_bshift             <= sd_buff_dout[4:0];
                            if (sd_buff_addr == 9'd48) hyb_nblks[7:0]         <= sd_buff_dout;
                            if (sd_buff_addr == 9'd49) hyb_nblks[15:8]        <= sd_buff_dout;
                            if (sd_buff_addr == 9'd50) hyb_nblks[19:16]       <= sd_buff_dout[3:0];
                        end
                    end else if (!bg_cd_sd_rd) begin
                        if (hyb_hit_ppc == 4'b1111 || hyb_hit_x86 == 4'b1111) begin
                            hyb_go_prep       <= (hyb_hit_ppc != 4'b1111) && (toc_num_trks < 8'd3);
                            hyb_wslot         <= toc_num_trks[2:0] + 3'd2;
                            hyb_wsub          <= 2'd0;
                            toc_num_trks      <= toc_num_trks + 8'd1;
                            toc_num_sess      <= toc_num_sess + 8'd1;
                            toc_last_sess_trk <= toc_num_trks + 8'd1;
                            if (hyb_hit_x86 == 4'b1111)
                                hyb_next_base <= hyb_cd_lba + hyb_tlen_2k;
                            bg_st             <= BG_HYB_WR;
                        end else if (hyb_sub512) begin
                            hyb_sub512  <= 1'b0;
                            hyb_hit_x86 <= 4'd0;
                            hyb_hit_ppc <= 4'd0;
                            bg_cd_sd_rd <= 1'b1;
                        end else if (hyb_step < 3'd7) begin
                            hyb_step   <= hyb_step + 3'd1;
                            hyb_sub512 <= 1'b1;
                            bg_st      <= BG_HYB_PREP;
                        end else begin
                            toc_probe_pend <= 1'b0;
                            bg_st          <= BG_IDLE;
                        end
                    end
                end

                BG_HYB_WR: begin
                    toc_we <= 1'b1;
                    unique case (hyb_wsub)
                        2'd0: begin toc_waddr <= {4'd0, hyb_wslot, 3'd0}; toc_wdata <= 8'h14; end
                        2'd1: begin toc_waddr <= {4'd0, hyb_wslot, 3'd2}; toc_wdata <= hyb_cd_lba[7:0]; end
                        2'd2: begin toc_waddr <= {4'd0, hyb_wslot, 3'd3}; toc_wdata <= hyb_cd_lba[15:8]; end
                        2'd3: begin toc_waddr <= {4'd0, hyb_wslot, 3'd4}; toc_wdata <= {4'd0, hyb_cd_lba[19:16]}; end
                    endcase
                    if (hyb_wsub == 2'd3) begin
                        if (hyb_go_prep) begin
                            hyb_step   <= 3'd0;
                            hyb_sub512 <= 1'b1;
                            bg_st      <= BG_HYB_PREP;
                        end else begin
                            toc_probe_pend <= 1'b0;
                            bg_st          <= BG_IDLE;
                        end
                    end else begin
                        hyb_wsub <= hyb_wsub + 2'd1;
                    end
                end

                BG_AUD_REQ: begin
                    if (play_state != AST_PLAYING || (!fg_cd_idle && bg_part == 3'd0)) begin
                        bg_st <= BG_IDLE;
                    end else begin
                        bg_cd_sd_rd <= 1'b1;
                        bg_st       <= BG_AUD_WAIT;
                    end
                end

                BG_AUD_WAIT: begin
                    if (cd_sd_ack) begin
                        bg_cd_sd_rd <= 1'b0;
                        if (sd_buff_wr && play_state == AST_PLAYING) begin
                            if (bg_frame_bidx < 12'd2352) begin
                                unique case (bg_frame_bidx[1:0])
                                    2'd0: bg_b0 <= sd_buff_dout;
                                    2'd1: bg_b1 <= sd_buff_dout;
                                    2'd2: bg_b2 <= sd_buff_dout;
                                    2'd3: begin
                                        ring_we     <= 1'b1;
                                        ring_waddr  <= ring_wr_ptr[9:0];
                                        ring_wdata  <= {sd_buff_dout, bg_b2, bg_b1, bg_b0};
                                        ring_wr_ptr <= ring_wr_ptr + 11'd1;
                                    end
                                endcase
                            end
                            bg_frame_bidx <= bg_frame_bidx + 12'd1;
                        end
                    end else if (!bg_cd_sd_rd) begin
                        if (play_state != AST_PLAYING) begin
                            bg_st <= BG_IDLE;
                        end else if (bg_part == 3'd4) begin
                            if (scan_active) begin
                                if (scan_rev)
                                    fetch_lba <= (|fetch_lba[19:4]) ? fetch_lba_next : 20'd0;
                                else
                                    fetch_lba <= (fetch_lba_next < stop_lba) ? fetch_lba_next : stop_lba;
                            end else begin
                                fetch_lba <= fetch_lba_next;
                            end
                            bg_st <= BG_IDLE;
                        end else begin
                            bg_part <= bg_part + 3'd1;
                            bg_st   <= BG_AUD_REQ;
                        end
                    end
                end

                default: bg_st <= BG_IDLE;
            endcase

            // B. 44.1 kHz Stereo Sample Output & Mode Page 0x0E Volume DSP
            begin
                logic [24:0] next_aud;
                next_aud = {1'b0, aud_nco} + {1'b0, CDDA_44K1_INC};
                aud_nco  <= next_aud[23:0];

                if (next_aud[24]) begin
                    if (play_state == AST_PLAYING) begin
                        if (ring_count != 11'd0) begin
                            ring_raddr  <= ring_rd_ptr[9:0];
                            ring_rd_ptr <= ring_rd_ptr + 11'd1;
                            vol_st      <= 3'd1;

                            if (samples_in_sec == 10'd587) begin
                                samples_in_sec <= 10'd0;
                                head_lba       <= (scan_active && scan_rev && ~(|head_lba[19:4])) ? 20'd0 : head_lba_next;
                            end else begin
                                samples_in_sec <= samples_in_sec + 10'd1;
                            end
                        end else if (fetch_at_stop) begin
                            play_state   <= AST_COMPLETED;
                            scan_active  <= 1'b0;
                            vol_st       <= 3'd0;
                            cdda_out_clr = 1'b1;
                        end
                    end else begin
                        vol_st       <= 3'd0;
                        cdda_out_clr = 1'b1;
                    end
                end else if (vol_st != 3'd0) begin
                    vol_st <= (vol_st == 3'd5) ? 3'd0 : (vol_st + 3'd1);
                end

                if (cdda_out_clr) begin
                    cdda_out_l <= 16'sd0;
                    cdda_out_r <= 16'sd0;
                end else if (!next_aud[24]) begin
                    if (vol_st == 3'd4) cdda_out_l <= 16'(vol_dsp_p >>> 8);
                    if (vol_st == 3'd5) cdda_out_r <= 16'(vol_dsp_p >>> 8);
                end
            end

            // C. Foreground SCSI CD Audio Command Processor
            unique case (c_st)
                C_IDLE: begin
                    if (cmd_req && !cmd_done && !bg_cd_active) begin
                        cmd_err       <= 1'b0;
                        cmd_sense_asc <= 8'h00;
                        resp_len      <= 10'd0;

                        unique case (cmd_op_cls)
                            4'd1: begin // READ TOC
                                logic [1:0] tfmt;
                                tfmt        = (cmd_cdb_lba[25:24] != 2'd0) ? cmd_cdb_lba[25:24] : cmd_cdb9_hi;
                                c_msf       <= cmd_cdb1_msf;
                                c_toc_fmt   <= tfmt;
                                c_alloc_len <= cmd_alloc_clamp;
                                if (!cmd_cdb_cnt_nz) begin
                                    c_st <= C_DONE;
                                end else if (tfmt == 2'd1) begin
                                    trk_idx_ld      = 1'b1; trk_idx_sel = 2'd0;
                                    c_trk_end       <= eff_last_sess_trk;
                                    c_leadout_phase <= 1'b0;
                                    out_idx_clr     = 1'b1;
                                    c_st            <= C_TOC_HDR;
                                end else if (cmd_cdb6 == 8'hAA) begin
                                    trk_idx_ld      = 1'b1; trk_idx_sel = 2'd3; // eff_num_trks + 1
                                    c_trk_end       <= eff_num_trks;
                                    c_leadout_phase <= 1'b1;
                                    out_idx_clr     = 1'b1;
                                    c_st            <= C_TOC_HDR;
                                end else if (cmd_cdb6 > eff_num_trks) begin
                                    do_cmd_err     = 1'b1;
                                    cmd_err_asc_in = 8'h24;
                                end else begin
                                    trk_idx_ld      = 1'b1; trk_idx_sel = (cmd_cdb6 == 8'd0) ? 2'd0 : 2'd1;
                                    c_trk_end       <= eff_num_trks;
                                    c_leadout_phase <= 1'b0;
                                    out_idx_clr     = 1'b1;
                                    c_st            <= C_TOC_HDR;
                                end
                            end

                            4'd2: begin // READ SUB-CHANNEL
                                c_msf       <= cmd_cdb1_msf;
                                c_alloc_len <= cmd_alloc_clamp;
                                unique case (play_state)
                                    AST_PLAYING:   c_ast_snap <= 8'h11;
                                    AST_PAUSED:    c_ast_snap <= 8'h12;
                                    AST_COMPLETED: begin
                                        c_ast_snap <= 8'h13;
                                        play_state <= AST_NONE;
                                    end
                                    default:       c_ast_snap <= 8'h15;
                                endcase
                                if (!cmd_cdb_cnt_nz) begin
                                    c_st <= C_DONE;
                                end else if (cmd_cdb_lba[23:16] > 8'h03) begin
                                    do_cmd_err     = 1'b1;
                                    cmd_err_asc_in = 8'h24;
                                end else if (is_mcn_isrc) begin
                                    out_idx_clr = 1'b1;
                                    c_st        <= C_SUB_EMIT;
                                end else begin
                                    trk_idx_ld       = 1'b1; trk_idx_sel = 2'd0; // 1
                                    c_sub_trk        <= 8'd1;
                                    c_sub_ctrl       <= 8'h14;
                                    c_trk_start_lba  <= 20'd0;
                                    c_rd_sub         <= 3'd0;
                                    c_rd_caller      <= 2'd1;
                                    toc_raddr_ld_trk = 1'b1; // 16
                                    c_st             <= toc_mcda_valid ? C_RD_ENT : C_SUB_ABS_MSF;
                                end
                            end

                            4'd3: begin // PLAY AUDIO (10) / (12)
                                if (cmd_cdb_cnt_nz) begin
                                    if ((cmd_cdb_lba != 32'hFFFF_FFFF && |cmd_cdb_lba[31:20]) || !fg_cmp1_lt) begin
                                        do_cmd_err     = 1'b1;
                                        cmd_err_asc_in = 8'h21;
                                    end else begin
                                        do_start_play = 1'b1;
                                    end
                                end
                                c_st <= C_DONE;
                            end

                            4'd4: begin // PLAY AUDIO MSF
                                msf_go_m2l = 1'b1;
                                if (msf_start_ff) begin
                                    c_play_start <= head_lba;
                                    msf_go_end   = 1'b1;
                                    c_st         <= C_MSF_END;
                                end else begin
                                    msf_go_end   = 1'b0;
                                    c_st         <= C_MSF_START;
                                end
                            end

                            4'd5: begin // PLAY AUDIO TRACK/INDEX
                                if (cmd_cdb_lba[15:8] == 8'd0 || cmd_cdb_lba[15:8] > eff_num_trks || cmd_cdb_cnt[15:8] < cmd_cdb_lba[15:8]) begin
                                    do_cmd_err     = 1'b1;
                                    cmd_err_asc_in = 8'h24;
                                end else if (!toc_mcda_valid) begin
                                    do_cmd_err     = 1'b1;
                                    cmd_err_asc_in = 8'h64;
                                end else begin
                                    trk_idx_ld       = 1'b1; trk_idx_sel = 2'd2; // cmd_cdb4
                                    c_trk_end        <= (cmd_cdb_cnt[15:8] > eff_num_trks) ? eff_num_trks : cmd_cdb_cnt[15:8];
                                    c_rd_sub         <= 3'd0;
                                    c_rd_caller      <= 2'd2;
                                    toc_raddr_ld_trk = 1'b1;
                                    c_st             <= C_RD_ENT;
                                end
                            end

                            4'd6: begin // PAUSE / RESUME
                                if (cmd_cdb_cnt[0]) begin
                                    if (play_state == AST_PAUSED || scan_active) begin
                                        scan_active   <= 1'b0;
                                        fetch_lba     <= head_lba;
                                        do_ring_flush = 1'b1;
                                        play_state    <= AST_PLAYING;
                                    end
                                end else if (play_state == AST_PLAYING) begin
                                    scan_active <= 1'b0;
                                    play_state  <= AST_PAUSED;
                                end
                                c_st <= C_DONE;
                            end

                            4'd7: begin // STOP PLAY / SCAN
                                play_state    <= AST_NONE;
                                scan_active   <= 1'b0;
                                do_ring_flush = 1'b1;
                                c_st          <= C_DONE;
                            end

                            4'd8: begin // SCAN
                                if (cmd_op == 8'hBA && cmd_cdb9_hi == 2'b01) begin
                                    msf_go_m2l = 1'b1;
                                    msf_go_end = 1'b0;
                                    c_st       <= C_SCAN_MSF;
                                end else begin
                                    if (fg_cmp1_lt) begin
                                        do_start_play = 1'b1;
                                        do_start_scan = 1'b1;
                                        do_scan_rev   = cmd_cdb1_rev;
                                    end
                                    c_st <= C_DONE;
                                end
                            end

                            default: c_st <= C_DONE;
                        endcase
                    end
                end

                C_MSF_START: begin
                    if (!msf_busy) begin
                        c_play_start <= msf_rem;
                        msf_go_m2l   = 1'b1;
                        msf_go_end   = 1'b1;
                        c_st         <= C_MSF_END;
                    end
                end

                C_MSF_END: begin
                    if (!msf_busy) begin
                        if (c_play_start < msf_rem) begin
                            if (!fg_cmp1_lt) begin
                                do_cmd_err     = 1'b1;
                                cmd_err_asc_in = 8'h21;
                            end else begin
                                do_start_play = 1'b1;
                            end
                        end
                        c_st <= C_DONE;
                    end
                end

                C_SCAN_MSF: begin
                    if (!msf_busy) begin
                        if (fg_cmp1_lt) begin
                            do_start_play = 1'b1;
                            do_start_scan = 1'b1;
                            do_scan_rev   = cmd_cdb1_rev;
                        end
                        c_st <= C_DONE;
                    end
                end

                C_TOC_HDR: begin
                    resp_we     <= (c_out_idx < c_alloc_len[8:0]);
                    out_idx_inc = 1'b1;
                    if (c_out_idx == 9'd3) begin
                        c_rd_sub         <= 3'd0;
                        c_rd_caller      <= 2'd0;
                        toc_raddr_ld_trk = 1'b1;
                        c_st             <= C_TOC_PREP;
                    end
                end

                C_TOC_PREP: begin
                    if (c_leadout_phase || !toc_mcda_valid) begin
                        c_cur_ctrl <= (c_leadout_phase && toc_mcda_valid) ? c_cur_ctrl : 8'h14;
                        c_cur_lba  <= c_leadout_phase ? eff_leadout_lba : 20'd0;
                        if (c_msf) begin
                            msf_go_l2m    = 1'b1;
                            msf_go_add150 = 1'b1;
                            c_st          <= C_TOC_MSF;
                        end else begin
                            c_rd_sub <= 3'd0;
                            c_st     <= C_TOC_EMIT;
                        end
                    end else begin
                        c_st <= C_RD_ENT;
                    end
                end

                C_RD_ENT: begin
                    unique case (c_rd_sub)
                        3'd0: begin toc_raddr_step_en = 1'b1; c_rd_sub <= 3'd1; end
                        3'd1: begin c_cur_ctrl <= toc_rdata; toc_raddr_step_en = 1'b1; c_rd_sub <= 3'd2; end
                        3'd2: begin c_cur_lba[7:0]  <= toc_rdata; toc_raddr_step_en = 1'b1; c_rd_sub <= 3'd3; end
                        3'd3: begin c_cur_lba[15:8] <= toc_rdata; c_rd_sub <= 3'd4; end
                        default: begin
                            c_cur_lba[19:16] <= toc_rdata[3:0];
                            unique case (c_rd_caller)
                                2'd0: begin
                                    if (c_msf) begin
                                        msf_go_l2m    = 1'b1;
                                        msf_go_add150 = 1'b1;
                                        c_st          <= C_TOC_MSF;
                                    end else begin
                                        c_rd_sub <= 3'd0;
                                        c_st     <= C_TOC_EMIT;
                                    end
                                end

                                2'd1: begin
                                    if (!fg_cmp1_lt) begin
                                        c_sub_trk       <= c_trk_idx;
                                        c_sub_ctrl      <= c_cur_ctrl;
                                        c_trk_start_lba <= ent_tlba;
                                    end
                                    if (c_trk_idx >= eff_num_trks) begin
                                        c_st <= C_SUB_ABS_MSF;
                                    end else begin
                                        trk_idx_ld       = 1'b1; trk_idx_sel = 2'd3;
                                        c_rd_sub         <= 3'd0;
                                        toc_raddr_ld_trk = 1'b1;
                                    end
                                end

                                default: begin
                                    if (c_trk_idx == cmd_cdb_lba[15:8]) begin
                                        if (c_cur_ctrl[2]) begin
                                            do_cmd_err     = 1'b1;
                                            cmd_err_asc_in = 8'h64;
                                        end else begin
                                            c_play_start <= ent_tlba;
                                            if (c_trk_end >= eff_num_trks) begin
                                                do_start_play = 1'b1;
                                                c_st          <= C_DONE;
                                            end else begin
                                                trk_idx_ld       = 1'b1; trk_idx_sel = 2'd3; // c_trk_end + 1
                                                c_rd_sub         <= 3'd0;
                                                toc_raddr_ld_trk = 1'b1;
                                            end
                                        end
                                    end else begin
                                        do_start_play = 1'b1;
                                        c_st          <= C_DONE;
                                    end
                                end
                            endcase
                        end
                    endcase
                end

                C_TOC_MSF: begin
                    if (!msf_busy) begin
                        c_rd_sub <= 3'd0;
                        c_st     <= C_TOC_EMIT;
                    end
                end

                C_TOC_EMIT: begin
                    resp_we <= ({1'b0, c_out_idx} < c_alloc_len);
                    if (c_out_idx != 9'd511)
                        out_idx_inc = 1'b1;

                    if (c_rd_sub == 3'd7) begin
                        if (c_toc_fmt == 2'd1 || c_leadout_phase) begin
                            resp_len <= (c_out_idx_p1 < c_alloc_len) ? c_out_idx_p1 : c_alloc_len;
                            c_st     <= C_DONE;
                        end else if (c_trk_idx >= c_trk_end) begin
                            c_leadout_phase <= 1'b1;
                            c_rd_sub        <= 3'd0;
                            c_st            <= C_TOC_PREP;
                        end else begin
                            trk_idx_ld       = 1'b1; trk_idx_sel = 2'd3;
                            c_rd_sub         <= 3'd0;
                            toc_raddr_ld_trk = 1'b1;
                            c_st             <= C_TOC_PREP;
                        end
                    end else begin
                        c_rd_sub <= c_rd_sub + 3'd1;
                    end
                end

                C_SUB_ABS_MSF: begin
                    if (c_msf) begin
                        msf_go_l2m    = 1'b1;
                        msf_go_add150 = 1'b1;
                        c_rd_sub      <= 3'd0;
                        c_st          <= C_SUB_REL_MSF;
                    end else begin
                        out_idx_clr = 1'b1;
                        c_st        <= C_SUB_EMIT;
                    end
                end

                C_SUB_REL_MSF: begin
                    if (!msf_busy) begin
                        if (c_rd_sub != 3'd7) begin
                            c_abs_m       <= msf_m;
                            c_abs_s       <= msf_s;
                            c_abs_f       <= msf_f;
                            msf_go_l2m    = 1'b1;
                            msf_go_add150 = 1'b0;
                            c_rd_sub      <= 3'd7;
                        end else begin
                            out_idx_clr = 1'b1;
                            c_st        <= C_SUB_EMIT;
                        end
                    end
                end

                C_SUB_EMIT: begin
                    resp_we <= ({1'b0, c_out_idx} < c_alloc_len) && ({1'b0, c_out_idx} < sub_full_len);
                    if (c_out_idx_p1 >= sub_full_len || c_out_idx_p1 >= c_alloc_len) begin
                        resp_len <= (sub_full_len < c_alloc_len) ? sub_full_len : c_alloc_len;
                        c_st     <= C_DONE;
                    end else begin
                        out_idx_inc = 1'b1;
                    end
                end

                C_DONE: begin
                    cmd_done <= 1'b1;
                    c_st     <= C_IDLE;
                end

                default: c_st <= C_IDLE;
            endcase

            // Single-site c_out_idx, toc_raddr, and c_trk_idx register updates
            if (out_idx_clr)           c_out_idx <= 9'd0;
            else if (out_idx_inc)      c_out_idx <= c_out_idx_p1[8:0];

            if (toc_raddr_ld_trk)      toc_raddr <= toc_trk_raddr;
            else if (toc_raddr_step_en) toc_raddr <= toc_raddr_step;

            if (trk_idx_ld) begin
                logic is_toc_fmt1;
                is_toc_fmt1 = (c_st == C_IDLE) && (cmd_op_cls == 4'd1) &&
                              (((cmd_cdb_lba[25:24] != 2'd0) ? cmd_cdb_lba[25:24] : cmd_cdb9_hi) == 2'd1);
                unique case (trk_idx_sel)
                    2'd0: c_trk_idx <= is_toc_fmt1 ? eff_last_sess_trk : 8'd1;
                    2'd1: c_trk_idx <= cmd_cdb6;
                    2'd2: c_trk_idx <= cmd_cdb_lba[15:8];
                    2'd3: c_trk_idx <= trk_inc_p1;
                endcase
            end

            // Single shared MSF converter launch
            if (msf_go_l2m || msf_go_m2l) begin
                msf_busy    <= 1'b1;
                msf_to_lba  <= msf_go_m2l;
                msf_use_end <= msf_go_end;
                msf_rem     <= msf_init_val;
                msf_step    <= msf_go_m2l ? 3'd1 : (msf_go_add150 ? 3'd0 : 3'd1);
                msf_m       <= 8'd0;
                msf_s       <= 8'd0;
                msf_f       <= 8'd0;
            end

            // Single shared playback start, ring flush, and command error commit
            if (do_start_play) begin
                fetch_lba      <= play_s_val;
                head_lba       <= play_s_val;
                stop_lba       <= play_e_val;
                do_ring_flush  = 1'b1;
                if (!do_start_scan) samples_in_sec <= 10'd0;
                scan_active    <= do_start_scan;
                if (do_start_scan) scan_rev <= do_scan_rev;
                play_state     <= AST_PLAYING;
            end
            if (do_ring_flush) begin
                ring_wr_ptr  <= 11'd0;
                ring_cmt_ptr <= 11'd0;
                ring_rd_ptr  <= 11'd0;
            end
            if (do_cmd_err) begin
                cmd_err       <= 1'b1;
                cmd_sense_asc <= cmd_err_asc_in;
                c_st          <= C_DONE;
            end
        end
    end

endmodule
