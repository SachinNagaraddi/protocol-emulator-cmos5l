// =============================================================================
// crc_engine.v -- Programmable serial CRC/LFSR (Phase 3)
//
// One accepted payload bit per step_en. The accumulator is right-aligned;
// width 0 or >32 selects 32, otherwise width 1..32. The polynomial excludes
// the implicit x^width term. For MSB-first operation use the normal polynomial;
// for LSB-first operation supply its width-bit reflection (e.g. EDB88320 for
// CRC-32). No automatic initial/final XOR: firmware seeds/reads via MOV CRC.
// residue is an externally configured raw accumulator comparison value.
// Static configuration must remain stable while executing a frame.
// =============================================================================
`timescale 1ns/1ps
module crc_engine (
    input wire clk, rst_n,
    input wire [31:0] polynomial,
    input wire [5:0] width,
    input wire reflected,
    input wire [31:0] residue,
    input wire seed_en,
    input wire [31:0] seed,
    input wire step_en,
    input wire bit_in,
    output reg [31:0] value,
    output wire match_ok
);
    wire [5:0] n = (width == 0 || width > 32) ? 6'd32 : width;
    wire [31:0] mask = 32'hffffffff >> (6'd32 - n);
    wire [4:0] msb_idx = n[4:0] - 5'd1;
    wire feedback = bit_in ^ (reflected ? value[0] : value[msb_idx]);
    wire [31:0] shifted = reflected ? (value >> 1) : (value << 1);
    wire [31:0] next_value = (shifted ^ (feedback ? polynomial : 32'd0)) & mask;

    assign match_ok = ((value & mask) == (residue & mask));
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            value <= 32'd0;
        else if (seed_en)
            value <= seed & mask; // Explicit seed wins a coincident step.
        else if (step_en)
            value <= next_value;
    end
endmodule
