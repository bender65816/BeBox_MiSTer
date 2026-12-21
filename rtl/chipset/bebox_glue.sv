// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//============================================================================
//  bebox_glue.sv -- Custom BeBox Motherboard CPLD Registers & Blinkenlights
//
//  Physical addresses (on upper 32-bit 60x data lane DH[0:31] = data64[63:32]):
//    0x7FFFF0F0 : CPU0_INT_MASK  (R/W atomic set/clear via bit 31)
//    0x7FFFF1F0 : CPU1_INT_MASK  (R/W atomic set/clear via bit 31)
//    0x7FFFF2F0 : INT_SOURCE     (R   live 32-bit interrupt source status)
//    0x7FFFF3F0 : CPU_CONTROL    (R/W SMI0/1, TLBISYNC0/1; bit 25 = WHO_AM_I)
//    0x7FFFF4F0 : CPU_RESET      (W   bit 30 = CPU1_SRESET, bit 29 = CPU1_HRESET)
//
//  ISA I/O port:
//    0x0C00     : Blinkenlights  (W   [7:4]=Left bar 0..15, [3:0]=Right bar 0..15)
//
//  References:
//    - BeBox Hardware Reference (Be, Inc., 1996 -- CPU Control, Masks & LEDs)
//    - Be Newsletter Issue 1-27 ("Interrupts on the BeBox")
//============================================================================

module bebox_glue (
    input  logic        clk,
    input  logic        rst,

    // 60x Motherboard Register Bus (0x7FFFF000..0x7FFFFFFF)
    input  logic        reg_req,
    input  logic        reg_we,
    input  logic        reg_cpu_id,    // 0 = CPU0, 1 = CPU1
    input  logic [11:0] reg_offset,    // paddr[11:0]
    input  logic [31:0] reg_wdata,     // Upper 32-bit lane data64[63:32]
    output logic [31:0] reg_rdata,
    output logic        reg_ack,

    // ISA I/O Blinkenlights Port (0x0C00)
    input  logic        isa_blink_we,
    input  logic  [7:0] isa_blink_wdata,
    output logic  [7:0] blinkenlights,

    // 32-bit Hardware Interrupt Sources (see Be Newsletter Issue 1-27 / bebox.h)
    input  logic [31:0] irq_sources,

    // Outputs to CPU 0 and CPU 1
    output logic        cpu0_ext_irq,
    output logic        cpu1_ext_irq,
    output logic        cpu0_smi_irq,
    output logic        cpu1_smi_irq,
    output logic        cpu1_hard_reset,
    output logic        cpu1_soft_reset_pulse
);

    logic [31:0] cpu_imask [2];
    logic [31:0] cpu_control;
    logic        cpu1_hreset_released; // 0 at power-on (CPU1 held in reset)

    // Be atomic set/clear mask helper: bit 31 = 1 -> set masked bits; bit 31 = 0 -> clear masked bits
    function automatic logic [31:0] be_mask_update(input logic [31:0] cur, input logic [31:0] w);
        if (w[31])
            return cur | (w & 32'h7FFF_FFFF);
        else
            return cur & ~(w & 32'h7FFF_FFFF);
    endfunction

    // Masked interrupt sources (registered below; BeBox Hardware Reference 1996)
    wire [31:0] clean_sources = irq_sources & 32'h0FFF_FFFC;

    assign cpu1_hard_reset = ~cpu1_hreset_released;
    assign reg_ack         = reg_req;

    // Combinational readback
    always_comb begin
        unique case (reg_offset[11:4])
            8'h0F:   reg_rdata = cpu_imask[0];
            8'h1F:   reg_rdata = cpu_imask[1];
            8'h2F:   reg_rdata = clean_sources;
            8'h3F:   reg_rdata = (cpu_control & ~32'h0200_0000) | (reg_cpu_id ? 32'h0200_0000 : 32'h0000_0000);
            8'h4F:   reg_rdata = {1'b0, 1'b0, cpu1_hreset_released, 29'd0};
            default: reg_rdata = 32'd0;
        endcase
    end

    always_ff @(posedge clk) begin
        cpu1_soft_reset_pulse <= 1'b0;

        if (rst) begin
            cpu_imask[0]         <= 32'd0;
            cpu_imask[1]         <= 32'd0;
            cpu_control          <= 32'd0;
            cpu1_hreset_released <= 1'b0;
            blinkenlights        <= 8'hFF; // Real BeBox lights both LED bars on power-on until nub clears 0x0C00!
            cpu0_ext_irq         <= 1'b0;
            cpu1_ext_irq         <= 1'b0;
            cpu0_smi_irq         <= 1'b0;
            cpu1_smi_irq         <= 1'b0;
        end else begin
            cpu0_ext_irq <= |(clean_sources & cpu_imask[0]);
            cpu1_ext_irq <= |(clean_sources & cpu_imask[1]);
            // Cross-processor SMI interrupts (bit 30 = CPU0_SMI, bit 29 = CPU1_SMI)
            cpu0_smi_irq <= cpu_control[30] & cpu_imask[0][30];
            cpu1_smi_irq <= cpu_control[29] & cpu_imask[1][29];

            if (isa_blink_we) begin
                blinkenlights <= isa_blink_wdata;
            end

            if (reg_req && reg_we) begin
                unique case (reg_offset[11:4])
                    8'h0F: cpu_imask[0] <= be_mask_update(cpu_imask[0], reg_wdata);
                    8'h1F: cpu_imask[1] <= be_mask_update(cpu_imask[1], reg_wdata);
                    8'h3F: cpu_control  <= be_mask_update(cpu_control,  reg_wdata);
                    8'h4F: begin
                        // Bit 29 (0x2000_0000) = CPU1_HRESET: bit 31=1 releases reset, bit 31=0 asserts reset
                        if (reg_wdata[29])
                            cpu1_hreset_released <= reg_wdata[31];
                        // Bit 30 (0x4000_0000) = CPU1_SRESET
                        if (reg_wdata[30] && reg_wdata[31])
                            cpu1_soft_reset_pulse <= 1'b1;
                    end
                    default: ;
                endcase
            end
        end
    end

endmodule
