// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
// Live Cyclone V fPLL C0 Reconfiguration Controller (Intel CV-51002 & AN-661)
// Keeps 1200 MHz VCO fixed while switching C0 across 92.31 / 66.67 / 100 / 120 / 133.33 MHz
// under a quiescent CPU pause/ack handshake.
`timescale 1ns/10ps

module pll_cpu_ctrl #(
    parameter logic [15:0] PAUSE_TIMEOUT_CYCLES = 16'hFFFF,
    parameter logic  [6:0] LOCK_SETTLE_CYCLES   = 7'd64
) (
    input  logic       clk_mgmt,             // 50.0 MHz reference and pll_cfg clock
    input  logic       rst,                  // Active-high reset
    input  logic [2:0] target_speed_sel,     // 0=92.31, 1=66.67, 2=100, 3=120, 4=133.33 MHz (async)
    input  logic       cpu_pause_ack_async,  // From clk_cpu domain (2-FF synced)

    output logic       clk_cpu,              // Reconfigurable CPU cluster clock
    output logic       pll_cpu_locked,       // Raw lock output from pll_cpu
    output logic       cpu_pause_req,        // Level pause request to clk_cpu cluster
    output logic [2:0] active_speed_sel,     // Active preset (updates after lock settle)
    output logic       reconfig_busy         // High while speed switch is in progress
);

    // Intel AN-661 Avalon-MM register offsets (altera_pll_reconfig_core.v)
    localparam logic [5:0] REG_MODE       = 6'h00; // [0]: 0=waitrequest mode, 1=polling mode
    localparam logic [5:0] REG_START      = 6'h02; // Triggers DPRIO update sequence
    localparam logic [5:0] REG_C_COUNTERS = 6'h05; // [22:18]=cnt, [17]=odd, [16]=byp, [15:8]=hi, [7:0]=lo

    (* syn_encoding = "user" *) typedef enum logic [3:0] {
        ST_INIT_LOCK  = 4'd0,
        ST_IDLE       = 4'd1,
        ST_PAUSE_WAIT = 4'd2,
        ST_WR_MODE    = 4'd3,
        ST_MODE_GAP   = 4'd4,
        ST_WR_C0      = 4'd5,
        ST_C0_GAP     = 4'd6,
        ST_WR_START   = 4'd7,
        ST_WAIT_RECFG = 4'd8,
        ST_LOCK_WAIT  = 4'd9,
        ST_RESUME     = 4'd10
    } state_t;

    // Encode C0 counter word for fixed 1200.0 MHz VCO (Intel AN-661 Table 6)
    function automatic logic [31:0] c0_reg_word(input logic [2:0] spd);
        case (spd)
            3'd1:    return {9'd0, 5'd0, 1'b0, 1'b0, 8'd9, 8'd9}; // C0=18 ->  66.67 MHz
            3'd2:    return {9'd0, 5'd0, 1'b0, 1'b0, 8'd6, 8'd6}; // C0=12 -> 100.00 MHz
            3'd3:    return {9'd0, 5'd0, 1'b0, 1'b0, 8'd5, 8'd5}; // C0=10 -> 120.00 MHz
            3'd4:    return {9'd0, 5'd0, 1'b1, 1'b0, 8'd5, 8'd4}; // C0=9  -> 133.33 MHz (odd duty)
            default: return {9'd0, 5'd0, 1'b1, 1'b0, 8'd7, 8'd6}; // C0=13 ->  92.31 MHz (odd duty)
        endcase
    endfunction

    logic [63:0] reconfig_to_pll;
    logic [63:0] reconfig_from_pll;
    logic        mgmt_waitrequest;
    logic        mgmt_write;
    logic  [5:0] mgmt_address;
    logic [31:0] mgmt_writedata;

    pll_cpu u_pll_cpu (
        .refclk            (clk_mgmt),
        .rst               (rst),
        .outclk_0          (clk_cpu),
        .locked            (pll_cpu_locked),
        .reconfig_to_pll   (reconfig_to_pll),
        .reconfig_from_pll (reconfig_from_pll)
    );

`ifndef VERILATOR
    pll_cfg_c0 u_pll_cfg (
        .mgmt_clk          (clk_mgmt),
        .mgmt_reset        (rst),
        .mgmt_waitrequest  (mgmt_waitrequest),
        .mgmt_write        (mgmt_write),
        .mgmt_address      (mgmt_address),
        .mgmt_writedata    (mgmt_writedata),
        .reconfig_to_pll   (reconfig_to_pll),
        .reconfig_from_pll (reconfig_from_pll)
    );
`elsif PLL_CPU_CTRL_MOCK_CFG
    pll_cfg_mock u_pll_cfg_mock (
        .mgmt_clk          (clk_mgmt),
        .mgmt_reset        (rst),
        .mgmt_waitrequest  (mgmt_waitrequest),
        .mgmt_write        (mgmt_write),
        .mgmt_address      (mgmt_address),
        .mgmt_writedata    (mgmt_writedata),
        .reconfig_to_pll   (reconfig_to_pll),
        .reconfig_from_pll (reconfig_from_pll)
    );
`else
    assign mgmt_waitrequest = 1'b0;
    assign reconfig_to_pll  = 64'd0;
    wire _unused_reconfig   = &{1'b0, mgmt_write, mgmt_address, mgmt_writedata, reconfig_from_pll};
`endif

    // 2-FF CDC synchronizers (*_meta matches BeBox.sdc false-path constraint)
    logic [2:0] target_spd_meta, target_spd_sync, target_spd_prev, target_spd_clean;
    logic [1:0] target_spd_stable_cnt;
    logic       cpu_pause_ack_meta, cpu_pause_ack_sync;
    logic       pll_locked_meta, pll_locked_sync;

    (* syn_encoding = "user" *) state_t      state;
    logic  [2:0] cur_speed_sel;
    logic  [2:0] req_speed_sel;
    logic  [6:0] lock_cnt;
    logic [15:0] pause_tmo_cnt;

    always_ff @(posedge clk_mgmt) begin
        if (rst) begin
            target_spd_meta       <= 3'd0;
            target_spd_sync       <= 3'd0;
            target_spd_prev       <= 3'd0;
            target_spd_stable_cnt <= 2'd0;
            target_spd_clean      <= 3'd0;
            cpu_pause_ack_meta    <= 1'b0;
            cpu_pause_ack_sync    <= 1'b0;
            pll_locked_meta       <= 1'b0;
            pll_locked_sync       <= 1'b0;
        end else begin
            target_spd_meta    <= target_speed_sel;
            target_spd_sync    <= target_spd_meta;
            target_spd_prev    <= target_spd_sync;
            // Debounce 3-bit OSD bus for 4 cycles to reject multi-bit CDC skew
            if (target_spd_sync != target_spd_prev) begin
                target_spd_stable_cnt <= 2'd0;
            end else if (target_spd_stable_cnt == 2'd3) begin
                target_spd_clean <= target_spd_sync;
            end else begin
                target_spd_stable_cnt <= target_spd_stable_cnt + 2'd1;
            end

            cpu_pause_ack_meta <= cpu_pause_ack_async;
            cpu_pause_ack_sync <= cpu_pause_ack_meta;

            pll_locked_meta    <= pll_cpu_locked;
            pll_locked_sync    <= pll_locked_meta;
        end
    end

    always_ff @(posedge clk_mgmt) begin
        if (rst) begin
            state            <= ST_INIT_LOCK;
            cur_speed_sel    <= 3'd0;
            req_speed_sel    <= 3'd0;
            active_speed_sel <= 3'd0;
            cpu_pause_req    <= 1'b0;
            reconfig_busy    <= 1'b0;
            lock_cnt         <= 7'd0;
            pause_tmo_cnt    <= 16'd0;
            mgmt_write       <= 1'b0;
            mgmt_address     <= 6'd0;
            mgmt_writedata   <= 32'd0;
        end else begin
            case (state)
                ST_INIT_LOCK: begin
                    mgmt_write    <= 1'b0;
                    cpu_pause_req <= 1'b0;
                    reconfig_busy <= 1'b0;
                    if (pll_locked_sync) begin
                        if (lock_cnt >= (LOCK_SETTLE_CYCLES - 7'd1)) begin
                            lock_cnt <= 7'd0;
                            state    <= ST_IDLE;
                        end else begin
                            lock_cnt <= lock_cnt + 7'd1;
                        end
                    end else begin
                        lock_cnt <= 7'd0;
                    end
                end

                ST_IDLE: begin
                    mgmt_write    <= 1'b0;
                    cpu_pause_req <= 1'b0;
                    reconfig_busy <= 1'b0;
                    if (target_spd_clean != cur_speed_sel) begin
                        req_speed_sel <= target_spd_clean;
                        cpu_pause_req <= 1'b1;
                        reconfig_busy <= 1'b1;
                        pause_tmo_cnt <= 16'd0;
                        state         <= ST_PAUSE_WAIT;
                    end
                end

                ST_PAUSE_WAIT: begin
                    if (cpu_pause_ack_sync || (pause_tmo_cnt == PAUSE_TIMEOUT_CYCLES)) begin
                        mgmt_write     <= 1'b1;
                        mgmt_address   <= REG_MODE;
                        mgmt_writedata <= 32'd0;
                        state          <= ST_WR_MODE;
                    end else begin
                        pause_tmo_cnt <= pause_tmo_cnt + 16'd1;
                    end
                end

                ST_WR_MODE: begin
                    if (!mgmt_waitrequest) begin
                        mgmt_write <= 1'b0;
                        state      <= ST_MODE_GAP;
                    end
                end

                ST_MODE_GAP: begin
                    mgmt_write     <= 1'b1;
                    mgmt_address   <= REG_C_COUNTERS;
                    mgmt_writedata <= c0_reg_word(req_speed_sel);
                    state          <= ST_WR_C0;
                end

                ST_WR_C0: begin
                    if (!mgmt_waitrequest) begin
                        mgmt_write <= 1'b0;
                        state      <= ST_C0_GAP;
                    end
                end

                // 1-cycle gap for altera_pll_reconfig_core C0 staging into temp_c_cnt_*[0]
                ST_C0_GAP: begin
                    mgmt_write     <= 1'b1;
                    mgmt_address   <= REG_START;
                    mgmt_writedata <= 32'd0;
                    state          <= ST_WR_START;
                end

                ST_WR_START: begin
                    if (!mgmt_waitrequest) begin
                        mgmt_write <= 1'b0;
                        state      <= ST_WAIT_RECFG;
                    end
                end

                ST_WAIT_RECFG: begin
                    if (!mgmt_waitrequest) begin
                        lock_cnt <= 7'd0;
                        state    <= ST_LOCK_WAIT;
                    end
                end

                ST_LOCK_WAIT: begin
                    if (pll_locked_sync) begin
                        if (lock_cnt >= (LOCK_SETTLE_CYCLES - 7'd1)) begin
                            cur_speed_sel    <= req_speed_sel;
                            active_speed_sel <= req_speed_sel;
                            cpu_pause_req    <= 1'b0;
                            pause_tmo_cnt    <= 16'd0;
                            lock_cnt         <= 7'd0;
                            state            <= ST_RESUME;
                        end else begin
                            lock_cnt <= lock_cnt + 7'd1;
                        end
                    end else begin
                        lock_cnt <= 7'd0;
                    end
                end

                ST_RESUME: begin
                    if (!cpu_pause_ack_sync || (pause_tmo_cnt == PAUSE_TIMEOUT_CYCLES)) begin
                        reconfig_busy <= 1'b0;
                        state         <= ST_IDLE;
                    end else begin
                        pause_tmo_cnt <= pause_tmo_cnt + 16'd1;
                    end
                end

                default: begin
                    mgmt_write    <= 1'b0;
                    cpu_pause_req <= 1'b0;
                    reconfig_busy <= 1'b0;
                    lock_cnt      <= 7'd0;
                    state         <= ST_INIT_LOCK;
                end
            endcase
        end
    end

endmodule

`ifndef VERILATOR
// Compact single-C-counter Cyclone V fPLL DPRIO reconfigurer (adapted from pll_cfg_hdmi / AN-661)
module pll_cfg_c0 #(
    parameter int    reconf_width  = 64,
    parameter string device_family = "Cyclone V"
) (
    input  wire                    mgmt_clk,
    input  wire                    mgmt_reset,
    output wire                    mgmt_waitrequest,
    input  wire              [5:0] mgmt_address,
    input  wire                    mgmt_write,
    input  wire             [31:0] mgmt_writedata,
    output wire [reconf_width-1:0] reconfig_to_pll,
    input  wire [reconf_width-1:0] reconfig_from_pll
);
    localparam logic [5:0] MODE_REG                  = 6'b000000;
    localparam logic [5:0] START_REG                 = 6'b000010;
    localparam logic [5:0] C_COUNTERS_REG            = 6'b000101;
    localparam logic [5:0] C_CNT_0_3_BYPASS_EN_ADDR  = 6'h15;
    localparam logic [5:0] C_CNT_0_3_ODD_DIV_EN_ADDR = 6'h17;
    localparam logic [5:0] C_CNT_4_17_BYPASS_EN_ADDR = 6'h14;
    localparam logic [5:0] C_CNT_4_17_ODD_DIV_EN_ADDR= 6'h16;

    localparam logic [3:0] DPRIO_IDLE = 4'd0, ONE  = 4'd1, TWO   = 4'd2, THREE = 4'd3,
                           FOUR       = 4'd4, FIVE = 4'd5, SIX   = 4'd6, SEVEN = 4'd7,
                           DPRIO_DONE = 4'd8;
    localparam logic [1:0] IDLE = 2'b00, WAIT_ON_LOCK = 2'b01, LOCKED = 2'b10;

    wire        clk = mgmt_clk;
    wire        reset, dprio_init_reset;
    wire        locked_orig = reconfig_from_pll[16];
    wire        phase_done  = reconfig_from_pll[17];
    wire [15:0] dprio_readdata = reconfig_from_pll[15:0];
    wire        locked;
    wire        fpll_1;

    reg         slave_mode;
    reg   [1:0] current_state, next_state;
    reg   [3:0] dprio_cur_state, dprio_next_state;
    reg         dprio_start, dprio_write_done;
    reg         c_cnt_changed, c_cnt_done_q, c_cnt_done_d;
    reg   [7:0] usr_c_cnt_lo, usr_c_cnt_hi;
    reg         usr_c_cnt_bypass_en, usr_c_cnt_odd_duty_div_en;
    reg   [4:0] usr_cnt_sel /*synthesis preserve*/;
    reg  [15:0] rd1_q, rd2_q;
    reg         rd1_en, rd2_en;

    wire  [5:0] init_dprio_address;
    wire        init_dprio_read, init_dprio_write;
    wire  [1:0] init_dprio_byteen;
    wire [15:0] init_dprio_writedata;
    wire        init_atpgmode, init_mdio_dis, init_scanen, init_ser_shift_load, dprio_init_done;

    reg         avmm_dprio_write, avmm_dprio_read;
    reg   [5:0] avmm_dprio_address;
    reg  [15:0] avmm_dprio_writedata;
    reg   [1:0] avmm_dprio_byteen;

    wire  [5:0] dprio_address        /*synthesis keep*/;
    wire        dprio_read           /*synthesis keep*/;
    wire  [1:0] dprio_byteen         /*synthesis keep*/;
    wire        dprio_write          /*synthesis keep*/;
    wire [15:0] dprio_writedata      /*synthesis keep*/;
    wire        dprio_mdio_dis       /*synthesis keep*/;
    wire        dprio_ser_shift_load /*synthesis keep*/;
    wire        dprio_atpgmode       /*synthesis keep*/;
    wire        dprio_scanen         /*synthesis keep*/;
    wire        phase_en             /*synthesis keep*/;
    wire        up_dn                /*synthesis keep*/;
    wire  [4:0] cnt_sel;
    wire        dps_changed_valid, dps_done;

    wire slave_waitrequest = (slave_mode == 1'b0)
        ? ((locked === 1'b1)
            ? (((current_state == WAIT_ON_LOCK) & ~dprio_write_done) | ~dps_done | reset | ~dprio_init_done)
            : 1'b1)
        : 1'b0;
    assign mgmt_waitrequest = slave_waitrequest;

    wire pll_start       = mgmt_write & (mgmt_address == START_REG) & (current_state == IDLE);
    wire pll_start_valid = pll_start & (next_state == WAIT_ON_LOCK);

    altera_std_synchronizer #(.depth(3)) altera_std_synchronizer_inst (
        .clk     (mgmt_clk),
        .reset_n (~mgmt_reset),
        .din     (locked_orig),
        .dout    (locked)
    );

    always @(posedge clk) begin
        if (reset) begin
            current_state   <= IDLE;
            dprio_cur_state <= DPRIO_IDLE;
            slave_mode      <= 1'b0;
        end else begin
            current_state   <= next_state;
            dprio_cur_state <= dprio_next_state;
            if (mgmt_write & (mgmt_address == MODE_REG) & ~slave_waitrequest)
                slave_mode <= mgmt_writedata[0];
        end
    end

    always @(*) begin
        case (current_state)
            IDLE:         next_state = (pll_start & ~slave_waitrequest & c_cnt_changed) ? WAIT_ON_LOCK : IDLE;
            WAIT_ON_LOCK: next_state = (locked & dps_done & dprio_write_done) ? ((slave_mode == 1'b0) ? IDLE : LOCKED) : WAIT_ON_LOCK;
            LOCKED:       next_state = LOCKED;
            default:      next_state = IDLE;
        endcase
    end

    always @(posedge clk) begin
        if (reset) begin
            usr_c_cnt_lo              <= 8'd0;
            usr_c_cnt_hi              <= 8'd0;
            usr_c_cnt_bypass_en       <= 1'b0;
            usr_c_cnt_odd_duty_div_en <= 1'b0;
            usr_cnt_sel               <= 5'd0;
            c_cnt_changed             <= 1'b0;
            c_cnt_done_q              <= 1'b0;
            dprio_start               <= 1'b0;
            rd1_q                     <= 16'd0;
            rd2_q                     <= 16'd0;
        end else begin
            if (rd1_en) rd1_q <= dprio_readdata;
            if (rd2_en) rd2_q <= dprio_readdata;
            if (c_cnt_done_d) c_cnt_done_q <= 1'b1;
            if (dprio_next_state == ONE) dprio_start <= 1'b0;
            if (dprio_write_done) begin
                c_cnt_changed <= 1'b0;
                c_cnt_done_q  <= 1'b0;
            end
            if (mgmt_write & ~slave_waitrequest & (mgmt_address == C_COUNTERS_REG)) begin
                usr_c_cnt_lo              <= mgmt_writedata[7:0];
                usr_c_cnt_hi              <= mgmt_writedata[15:8];
                usr_c_cnt_bypass_en       <= mgmt_writedata[16];
                usr_c_cnt_odd_duty_div_en <= mgmt_writedata[17];
                usr_cnt_sel               <= mgmt_writedata[22:18];
                c_cnt_changed             <= 1'b1;
                c_cnt_done_q              <= 1'b0;
                dprio_start               <= 1'b1;
            end
        end
    end

    wire       use_0_3  = fpll_1 ? (cnt_sel > 5'd13) : (cnt_sel < 5'd4);
    wire [5:0] div_addr = fpll_1 ? (6'h11 - {1'b0, cnt_sel}) : {1'b0, cnt_sel};
    wire [5:0] byp_addr = use_0_3 ? C_CNT_0_3_BYPASS_EN_ADDR  : C_CNT_4_17_BYPASS_EN_ADDR;
    wire [5:0] odd_addr = use_0_3 ? C_CNT_0_3_ODD_DIV_EN_ADDR : C_CNT_4_17_ODD_DIV_EN_ADDR;
    wire [4:0] bit_idx5 = fpll_1
        ? (use_0_3 ? (cnt_sel - 5'd14) : cnt_sel)
        : (use_0_3 ? (5'd3 - cnt_sel)  : (5'd17 - cnt_sel));

    always @(*) begin
        rd1_en               = 1'b0;
        rd2_en               = 1'b0;
        dprio_next_state     = DPRIO_IDLE;
        avmm_dprio_write     = 1'b0;
        avmm_dprio_read      = 1'b0;
        avmm_dprio_address   = 6'd0;
        avmm_dprio_writedata = 16'd0;
        avmm_dprio_byteen    = 2'b00;
        dprio_write_done     = ~dprio_start;
        c_cnt_done_d         = 1'b0;

        if (current_state == WAIT_ON_LOCK) begin
            case (dprio_cur_state)
                ONE: begin
                    if (c_cnt_changed & ~c_cnt_done_q) begin
                        dprio_write_done     = 1'b0;
                        avmm_dprio_write     = 1'b1;
                        avmm_dprio_byteen    = 2'b11;
                        avmm_dprio_address   = div_addr;
                        avmm_dprio_writedata = {usr_c_cnt_hi, usr_c_cnt_lo};
                        dprio_next_state     = TWO;
                    end
                end
                TWO: begin
                    dprio_write_done   = 1'b0;
                    avmm_dprio_read    = 1'b1;
                    avmm_dprio_byteen  = 2'b11;
                    avmm_dprio_address = byp_addr;
                    dprio_next_state   = THREE;
                end
                THREE: begin
                    dprio_write_done   = 1'b0;
                    avmm_dprio_read    = 1'b1;
                    avmm_dprio_byteen  = 2'b11;
                    avmm_dprio_address = odd_addr;
                    dprio_next_state   = FOUR;
                end
                FOUR: begin
                    dprio_write_done = 1'b0;
                    rd1_en           = 1'b1;
                    dprio_next_state = FIVE;
                end
                FIVE: begin
                    dprio_write_done = 1'b0;
                    rd2_en           = 1'b1;
                    dprio_next_state = SIX;
                end
                SIX: begin
                    dprio_write_done               = 1'b0;
                    avmm_dprio_write               = 1'b1;
                    avmm_dprio_byteen              = 2'b11;
                    avmm_dprio_address             = byp_addr;
                    avmm_dprio_writedata           = rd1_q;
                    avmm_dprio_writedata[bit_idx5[3:0]] = usr_c_cnt_bypass_en;
                    dprio_next_state               = SEVEN;
                end
                SEVEN: begin
                    avmm_dprio_write               = 1'b1;
                    avmm_dprio_byteen              = 2'b11;
                    avmm_dprio_address             = odd_addr;
                    avmm_dprio_writedata           = rd2_q;
                    avmm_dprio_writedata[bit_idx5[3:0]] = usr_c_cnt_odd_duty_div_en;
                    c_cnt_done_d                   = 1'b1;
                    dprio_write_done               = 1'b1;
                    dprio_next_state               = DPRIO_DONE;
                end
                DPRIO_DONE: begin
                    dprio_write_done = 1'b1;
                    dprio_next_state = dprio_start ? DPRIO_IDLE : DPRIO_DONE;
                end
                default: begin
                    dprio_next_state = dprio_start ? ONE : DPRIO_IDLE;
                end
            endcase
        end
    end

    dyn_phase_shift #(.device_family(device_family)) dyn_phase_shift_inst (
        .clk               (clk),
        .reset             (reset),
        .phase_done        (phase_done),
        .pll_start_valid   (pll_start_valid),
        .dps_changed       (1'b0),
        .dps_changed_valid (dps_changed_valid),
        .dprio_write_done  (dprio_write_done),
        .usr_num_shifts    (16'd0),
        .usr_cnt_sel       (usr_cnt_sel),
        .usr_up_dn         (1'b0),
        .locked            (locked),
        .dps_done          (dps_done),
        .phase_en          (phase_en),
        .up_dn             (up_dn),
        .cnt_sel           (cnt_sel)
    );

    self_reset self_reset_inst (mgmt_reset, clk, reset, dprio_init_reset);

    dprio_mux dprio_mux_inst (
        .init_dprio_address   (init_dprio_address),
        .init_dprio_read      (init_dprio_read),
        .init_dprio_byteen    (init_dprio_byteen),
        .init_dprio_write     (init_dprio_write),
        .init_dprio_writedata (init_dprio_writedata),
        .init_atpgmode        (init_atpgmode),
        .init_mdio_dis        (init_mdio_dis),
        .init_scanen          (init_scanen),
        .init_ser_shift_load  (init_ser_shift_load),
        .dprio_init_done      (dprio_init_done),
        .avmm_dprio_address   (avmm_dprio_address),
        .avmm_dprio_read      (avmm_dprio_read),
        .avmm_dprio_byteen    (avmm_dprio_byteen),
        .avmm_dprio_write     (avmm_dprio_write),
        .avmm_dprio_writedata (avmm_dprio_writedata),
        .avmm_atpgmode        (1'b0),
        .avmm_mdio_dis        (1'b0),
        .avmm_scanen          (1'b0),
        .avmm_ser_shift_load  (1'b0),
        .dprio_address        (dprio_address),
        .dprio_read           (dprio_read),
        .dprio_byteen         (dprio_byteen),
        .dprio_write          (dprio_write),
        .dprio_writedata      (dprio_writedata),
        .atpgmode             (dprio_atpgmode),
        .mdio_dis             (dprio_mdio_dis),
        .scanen               (dprio_scanen),
        .ser_shift_load       (dprio_ser_shift_load)
    );

    fpll_dprio_init fpll_dprio_init_inst (
        .clk             (clk),
        .reset_n         (~reset),
        .locked          (locked),
        .dprio_address   (init_dprio_address),
        .dprio_read      (init_dprio_read),
        .dprio_byteen    (init_dprio_byteen),
        .dprio_write     (init_dprio_write),
        .dprio_writedata (init_dprio_writedata),
        .atpgmode        (init_atpgmode),
        .mdio_dis        (init_mdio_dis),
        .scanen          (init_scanen),
        .ser_shift_load  (init_ser_shift_load),
        .dprio_init_done (dprio_init_done)
    );

    generic_lcell_comb #(
        .family     (device_family),
        .lut_mask   (64'hAAAAAAAAAAAAAAAA),
        .dont_touch ("on")
    ) lcell_fpll_0_1 (
        .dataa   (1'b0),
        .datab   (1'b0),
        .datac   (1'b0),
        .datad   (1'b0),
        .datae   (1'b0),
        .dataf   (1'b0),
        .combout (fpll_1)
    );

    wire dprio_read_combout;
    generic_lcell_comb #(
        .family     (device_family),
        .lut_mask   (64'hCCCCCCCCCCCCCCCC),
        .dont_touch ("on")
    ) lcell_dprio_read (
        .dataa   (fpll_1),
        .datab   (dprio_read),
        .datac   (1'b0),
        .datad   (1'b0),
        .datae   (1'b0),
        .dataf   (1'b0),
        .combout (dprio_read_combout)
    );

    assign reconfig_to_pll[0]     = clk;
    assign reconfig_to_pll[1]     = ~dprio_init_reset;
    assign reconfig_to_pll[2]     = dprio_write;
    assign reconfig_to_pll[3]     = dprio_read_combout;
    assign reconfig_to_pll[9:4]   = dprio_address;
    assign reconfig_to_pll[25:10] = dprio_writedata;
    assign reconfig_to_pll[27:26] = dprio_byteen;
    assign reconfig_to_pll[28]    = dprio_ser_shift_load;
    assign reconfig_to_pll[29]    = dprio_mdio_dis;
    assign reconfig_to_pll[30]    = phase_en;
    assign reconfig_to_pll[31]    = up_dn;
    assign reconfig_to_pll[36:32] = cnt_sel;
    assign reconfig_to_pll[37]    = dprio_scanen;
    assign reconfig_to_pll[38]    = dprio_atpgmode;
    assign reconfig_to_pll[63:39] = 25'd0;
endmodule
`endif
