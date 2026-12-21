// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  ppc603e_pkg.sv -- PowerPC 603 / 603e Architecture Definitions & Helpers
//
//  References:
//    - PowerPC Microprocessor Family: The Programming Environments for 32-Bit
//      Microprocessors (Motorola MPEFPC32B/AD)
//    - MPC603e & EC603e RISC Microprocessor User's Manual (Motorola MPC603EUM/AD)
//
//  Bit-numbering note:
//    All SystemVerilog vectors use standard [31:0] (31 = MSB = PPC bit 0,
//    0 = LSB = PPC bit 31). Comments show PPC [0:31] equivalents where useful.
//============================================================================

package ppc603e_pkg;

    // Processor Version Register (PVR) values
    localparam logic [31:0] PVR_PPC603  = 32'h0003_0101; // Dual603-66
    localparam logic [31:0] PVR_PPC603E = 32'h0006_0103; // Dual603-133

    // Machine State Register (MSR) bits
    localparam logic [31:0] MSR_POW  = 32'h0004_0000; // PPC 13: Power management
    localparam logic [31:0] MSR_TGPR = 32'h0002_0000; // PPC 14: 603 Temporary GPR0..3 remap
    localparam logic [31:0] MSR_ILE  = 32'h0001_0000; // PPC 15: Exception little-endian
    localparam logic [31:0] MSR_EE   = 32'h0000_8000; // PPC 16: External/DEC/SMI interrupt enable
    localparam logic [31:0] MSR_PR   = 32'h0000_4000; // PPC 17: Problem (user) state
    localparam logic [31:0] MSR_FP   = 32'h0000_2000; // PPC 18: Floating-point available
    localparam logic [31:0] MSR_ME   = 32'h0000_1000; // PPC 19: Machine check enable
    localparam logic [31:0] MSR_FE0  = 32'h0000_0800; // PPC 20: FP exception mode 0
    localparam logic [31:0] MSR_SE   = 32'h0000_0400; // PPC 21: Single-step trace enable
    localparam logic [31:0] MSR_BE   = 32'h0000_0200; // PPC 22: Branch trace enable
    localparam logic [31:0] MSR_FE1  = 32'h0000_0100; // PPC 23: FP exception mode 1
    localparam logic [31:0] MSR_IP   = 32'h0000_0040; // PPC 25: Exception prefix (1 -> 0xFFF0_xxxx)
    localparam logic [31:0] MSR_IR   = 32'h0000_0020; // PPC 26: Instruction address translation
    localparam logic [31:0] MSR_DR   = 32'h0000_0010; // PPC 27: Data address translation
    localparam logic [31:0] MSR_RI   = 32'h0000_0002; // PPC 30: Recoverable exception
    localparam logic [31:0] MSR_LE   = 32'h0000_0001; // PPC 31: Little-endian mode

    localparam logic [31:0] MSR_VALID_MASK = 32'h0007_FF73;

    // XER bits
    localparam int XER_SO_BIT = 31;
    localparam int XER_OV_BIT = 30;
    localparam int XER_CA_BIT = 29;

    // HID0 bits (603/603e)
    localparam logic [31:0] HID0_ICE  = 32'h0000_8000; // Instruction cache enable
    localparam logic [31:0] HID0_DCE  = 32'h0000_4000; // Data cache enable
    localparam logic [31:0] HID0_ILOCK= 32'h0000_2000; // Instruction cache lock
    localparam logic [31:0] HID0_DLOCK= 32'h0000_1000; // Data cache lock
    localparam logic [31:0] HID0_ICFI = 32'h0000_0800; // Instruction cache flash invalidate
    localparam logic [31:0] HID0_DCFI = 32'h0000_0400; // Data cache flash invalidate
    localparam logic [31:0] HID0_ABE  = 32'h0000_0008; // Address broadcast enable (603e)

    // DSISR bits
    localparam logic [31:0] DSISR_NOT_FOUND = 32'h4000_0000; // PPC bit 1
    localparam logic [31:0] DSISR_PROTECTED = 32'h0800_0000; // PPC bit 4
    localparam logic [31:0] DSISR_STORE     = 32'h0200_0000; // PPC bit 6
    localparam logic [31:0] DSISR_DABR      = 32'h0040_0000; // PPC bit 9

    // SPR numbers (decoded as {insn[15:11], insn[20:16]})
    localparam logic [9:0] SPR_XER    = 10'd1;
    localparam logic [9:0] SPR_LR     = 10'd8;
    localparam logic [9:0] SPR_CTR    = 10'd9;
    localparam logic [9:0] SPR_DSISR  = 10'd18;
    localparam logic [9:0] SPR_DAR    = 10'd19;
    localparam logic [9:0] SPR_DEC    = 10'd22;
    localparam logic [9:0] SPR_SDR1   = 10'd25;
    localparam logic [9:0] SPR_SRR0   = 10'd26;
    localparam logic [9:0] SPR_SRR1   = 10'd27;
    localparam logic [9:0] SPR_TBL_R  = 10'd268;
    localparam logic [9:0] SPR_TBU_R  = 10'd269;
    localparam logic [9:0] SPR_SPRG0  = 10'd272;
    localparam logic [9:0] SPR_SPRG1  = 10'd273;
    localparam logic [9:0] SPR_SPRG2  = 10'd274;
    localparam logic [9:0] SPR_SPRG3  = 10'd275;
    localparam logic [9:0] SPR_EAR    = 10'd282;
    localparam logic [9:0] SPR_TBL_W  = 10'd284;
    localparam logic [9:0] SPR_TBU_W  = 10'd285;
    localparam logic [9:0] SPR_PVR    = 10'd287;
    localparam logic [9:0] SPR_IBAT0U = 10'd528;
    localparam logic [9:0] SPR_IBAT0L = 10'd529;
    localparam logic [9:0] SPR_IBAT1U = 10'd530;
    localparam logic [9:0] SPR_IBAT1L = 10'd531;
    localparam logic [9:0] SPR_IBAT2U = 10'd532;
    localparam logic [9:0] SPR_IBAT2L = 10'd533;
    localparam logic [9:0] SPR_IBAT3U = 10'd534;
    localparam logic [9:0] SPR_IBAT3L = 10'd535;
    localparam logic [9:0] SPR_DBAT0U = 10'd536;
    localparam logic [9:0] SPR_DBAT0L = 10'd537;
    localparam logic [9:0] SPR_DBAT1U = 10'd538;
    localparam logic [9:0] SPR_DBAT1L = 10'd539;
    localparam logic [9:0] SPR_DBAT2U = 10'd540;
    localparam logic [9:0] SPR_DBAT2L = 10'd541;
    localparam logic [9:0] SPR_DBAT3U = 10'd542;
    localparam logic [9:0] SPR_DBAT3L = 10'd543;
    // 603 / 603e specific SPRs
    localparam logic [9:0] SPR_DMISS  = 10'd976;
    localparam logic [9:0] SPR_DCMP   = 10'd977;
    localparam logic [9:0] SPR_HASH1  = 10'd978;
    localparam logic [9:0] SPR_HASH2  = 10'd979;
    localparam logic [9:0] SPR_IMISS  = 10'd980;
    localparam logic [9:0] SPR_ICMP   = 10'd981;
    localparam logic [9:0] SPR_RPA    = 10'd982;
    localparam logic [9:0] SPR_HID0   = 10'd1008;
    localparam logic [9:0] SPR_HID1   = 10'd1009;
    localparam logic [9:0] SPR_IABR   = 10'd1010;
    localparam logic [9:0] SPR_HID2   = 10'd1011;
    localparam logic [9:0] SPR_DABR   = 10'd1013;

    // Exception vectors (low 16 bits; prefix is 0xFFF0_0000 if MSR[IP]=1 else 0x0000_0000)
    localparam logic [15:0] EXC_RESET      = 16'h0100;
    localparam logic [15:0] EXC_MACHCHECK  = 16'h0200;
    localparam logic [15:0] EXC_DSI        = 16'h0300;
    localparam logic [15:0] EXC_ISI        = 16'h0400;
    localparam logic [15:0] EXC_EXT_INT    = 16'h0500;
    localparam logic [15:0] EXC_ALIGNMENT  = 16'h0600;
    localparam logic [15:0] EXC_PROGRAM    = 16'h0700;
    localparam logic [15:0] EXC_NO_FPU     = 16'h0800;
    localparam logic [15:0] EXC_DEC        = 16'h0900;
    localparam logic [15:0] EXC_SYSCALL    = 16'h0C00;
    localparam logic [15:0] EXC_TRACE      = 16'h0D00;
    localparam logic [15:0] EXC_ITLB_MISS  = 16'h1000; // 603 software ITLB reload
    localparam logic [15:0] EXC_DTLB_LMISS = 16'h1100; // 603 software DTLB load reload
    localparam logic [15:0] EXC_DTLB_SMISS = 16'h1200; // 603 software DTLB store reload
    localparam logic [15:0] EXC_IABR       = 16'h1300;
    localparam logic [15:0] EXC_SMI        = 16'h1400; // 603 System Management Interrupt (BeBox IPI!)

    // MMU fault classification
    typedef enum logic [2:0] {
        MMU_OK         = 3'd0,
        MMU_ITLB_MISS  = 3'd1,
        MMU_DTLB_LMISS = 3'd2,
        MMU_DTLB_SMISS = 3'd3,
        MMU_ISI_PROT   = 3'd4,
        MMU_ISI_NOEXEC = 3'd5,
        MMU_DSI_PROT   = 3'd6
    } mmu_fault_t;

    // 32-bit Rotate Left (3-stage subtractor-free logarithmic barrel rotator)
    function automatic logic [31:0] ppc_rotl32(input logic [31:0] val, input logic [4:0] sh);
        logic [31:0] s0, s1;
        unique case (sh[1:0])
            2'd0: s0 = val;
            2'd1: s0 = {val[30:0], val[31]};
            2'd2: s0 = {val[29:0], val[31:30]};
            2'd3: s0 = {val[28:0], val[31:29]};
        endcase
        unique case (sh[3:2])
            2'd0: s1 = s0;
            2'd1: s1 = {s0[27:0], s0[31:28]};
            2'd2: s1 = {s0[23:0], s0[31:24]};
            2'd3: s1 = {s0[19:0], s0[31:20]};
        endcase
        return sh[4] ? {s1[15:0], s1[31:16]} : s1;
    endfunction

    // Convert 32-bit IEEE-754 single in memory to 64-bit IEEE-754 double in FPR (for lfs*)
    function automatic logic [63:0] ppc_f32_to_f64(input logic [31:0] s);
        logic        sign;
        logic  [7:0] exp8;
        logic [22:0] frac23;
        logic  [4:0] lz23;
        logic [22:0] norm_f;
        logic [10:0] exp11;
        sign   = s[31];
        exp8   = s[30:23];
        frac23 = s[22:0];
        if (exp8 == 8'hFF) begin
            return {sign, 11'h7FF, frac23, 29'd0};
        end else if (exp8 == 8'h00) begin
            if (frac23 == 23'd0) begin
                return {sign, 63'd0};
            end else begin
                lz23 = 5'd0;
                for (int i = 0; i < 23; i++) begin
                    if (frac23[i]) lz23 = 5'(22 - i);
                end
                norm_f = frac23 << (lz23 + 5'd1);
                exp11  = 11'd896 - {6'd0, lz23}; // 1023 - 126 - (lz23 + 1) = 896 - lz23
                return {sign, exp11, norm_f, 29'd0};
            end
        end else begin
            exp11 = {3'd0, exp8} + 11'd896; // + (1023 - 127)
            return {sign, exp11, frac23, 29'd0};
        end
    endfunction

    // Convert 64-bit IEEE-754 double in FPR to 32-bit IEEE-754 single in memory (for stfs*, PowerPC PEM spec)
    function automatic logic [31:0] ppc_f64_to_f32(input logic [63:0] d);
        logic        sign;
        logic [10:0] exp11;
        logic [51:0] frac52;
        logic [23:0] sub_m;
        logic  [4:0] sh;
        sign   = d[63];
        exp11  = d[62:52];
        frac52 = d[51:0];
        if (exp11 > 11'd896 || d[62:0] == 63'd0) begin
            // Normal, Zero, Inf, NaN, or > max single: PowerPC bit-manipulation rule
            // s[31]=d[63], s[30]=d[62], s[29:23]=d[58:52], s[22:0]=d[51:29]
            if (exp11 >= 11'd1151 && exp11 != 11'h7FF)
                return {sign, 8'hFF, 23'd0};
            return {sign, d[62], d[58:52], frac52[51:29]};
        end else if (exp11 >= 11'd874) begin
            // Denormalize into 32-bit single subnormal (unbiased exp -127..-149 -> biased double 896..874)
            sh    = 5'(11'd897 - exp11);
            sub_m = {1'b1, frac52[51:29]} >> sh;
            return {sign, 8'h00, sub_m[22:0]};
        end else begin
            return {sign, 31'd0};
        end
    endfunction

    // PowerPC 32-bit Mask Generator: bits MB..ME inclusive (PPC bit 0 = MSB bit 31)
    function automatic logic [31:0] ppc_mask32(input logic [4:0] mb, input logic [4:0] me);
        logic [31:0] m_start, m_end;
        for (int b = 0; b < 32; b++) begin
            m_start[31 - b] = (b >= int'(mb));
            m_end[31 - b]   = (b <= int'(me));
        end
        return (mb > me) ? (m_start | m_end) : (m_start & m_end);
    endfunction

    // Left-shift & Right-shift 32-bit Masks for Unified Single-Rotator ALU/ID Precompute
    function automatic logic [31:0] ppc_shl_mask32(input logic [4:0] sh);
        logic [31:0] m;
        for (int b = 0; b < 32; b++) begin
            m[b] = (b >= int'(sh));
        end
        return m;
    endfunction

    function automatic logic [31:0] ppc_shr_mask32(input logic [4:0] sh);
        logic [31:0] m;
        for (int b = 0; b < 32; b++) begin
            m[31 - b] = (b >= int'(sh));
        end
        return m;
    endfunction

    // Runtime OSD CPU Clock Preset Encoding (33.3333 MHz 60x/PCI Bus Base)
    typedef enum logic [2:0] {
        CPU_SPD_92M  = 3'd0, //  92.31 MHz (1200/13, 4-corner STA signoff default)
        CPU_SPD_66M  = 3'd1, //  66.67 MHz (2.0x bus, BeBox Dual603-66)
        CPU_SPD_100M = 3'd2, // 100.00 MHz (3.0x bus, Turbo 1)
        CPU_SPD_120M = 3'd3, // 120.00 MHz (3.5x nominal ratio, Turbo 2)
        CPU_SPD_133M = 3'd4  // 133.33 MHz (4.0x bus, BeBox Dual603e-133 / Turbo 3)
    } cpu_speed_sel_t;

    // PowerPC 603e HID1 (SPR 1009) PLL_CFG[0:3] Readback (Motorola MPC603EEC Table 12; 0 on 603)
    function automatic logic [31:0] ppc_hid1_val(input logic [2:0] speed_sel, input logic is_603e);
        if (!is_603e)
            return 32'h0000_0000;
        case (speed_sel)
            3'd1:    return 32'h4000_0000; // PLL_CFG = 4'b0100 (2:1 @ 33.33 MHz = 66.67 MHz)
            3'd2:    return 32'h8000_0000; // PLL_CFG = 4'b1000 (3:1 @ 33.33 MHz = 100.00 MHz)
            3'd3:    return 32'hE000_0000; // PLL_CFG = 4'b1110 (3.5:1)
            3'd4:    return 32'hA000_0000; // PLL_CFG = 4'b1010 (4:1 @ 33.33 MHz = 133.33 MHz)
            default: return 32'h8000_0000; // PLL_CFG = 4'b1000 (3:1 nearest standard strapping for 92.31 MHz)
        endcase
    endfunction

    // PowerPC CR field formatting: {LT, GT, EQ, SO}
    function automatic logic [3:0] ppc_cr0(input logic [31:0] res, input logic xer_so);
        logic lt, gt, eq;
        lt = ($signed(res) < 0);
        gt = ($signed(res) > 0);
        eq = (res == 32'd0);
        return {lt, gt, eq, xer_so};
    endfunction

    // PowerPC OEA Page Protection Check (Key = Ks if supervisor else Kp; PP = PTE[1:0])
    function automatic logic ppc_page_perm_ok(
        input logic       is_write,
        input logic       key,
        input logic [1:0] pp
    );
        if (!key) begin
            // Key == 0: PP 00/01/10 = RW, PP 11 = RO
            return is_write ? (pp != 2'b11) : 1'b1;
        end else begin
            // Key == 1: PP 00 = No access, PP 01/11 = RO, PP 10 = RW
            if (is_write)
                return (pp == 2'b10);
            else
                return (pp != 2'b00);
        end
    endfunction

endpackage
