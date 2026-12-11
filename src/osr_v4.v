// =============================================================================
// osr_v4.v -- Phase 3.10 output shift register
//
// Interface and architectural state match osr.v (Phase 3.9).
// A load has priority over a serial shift. External load data is right
// aligned; the valid field is left aligned internally for MSB-first output.
// The serial feedback is independent of the parallel-load alignment logic.
// =============================================================================
`timescale 1ns/1ps

module osr_v4 #(
    parameter WIDTH = 32
)(
    input  wire             clk,
    input  wire             rst_n,
    input  wire [WIDTH-1:0] load_data,
    input  wire             load_en,
    input  wire [5:0]       load_width,
    input  wire             shift_en,
    input  wire             shift_dir,
    output wire             bit_out,
    output wire [5:0]       bits_remaining,
    output wire             shift_empty,
    output wire [WIDTH-1:0] osr_value
);
    reg [WIDTH-1:0] osr_reg;
    reg [5:0] bits_left;

    localparam [5:0] WIDTH_COUNT = WIDTH[5:0];
    wire [5:0] valid_load_width = load_width > WIDTH_COUNT ?
                                  WIDTH_COUNT : load_width;
    wire [5:0] align_count = WIDTH_COUNT - valid_load_width;

    // Generate mask bits independently. This removes the shift-then-subtract
    // dependency of (1 << width)-1. Since the mask is monotonic, bit i is
    // valid iff the valid width exceeds i. It needs no variable subtractor.
    wire [WIDTH-1:0] load_mask;
    genvar i;
    generate
        for (i = 0; i < WIDTH; i = i + 1) begin : g_load_mask
            assign load_mask[i] = valid_load_width > i;
        end
    endgenerate

    wire [WIDTH-1:0] load_lsb = load_data & load_mask;
    // For MSB-first, the left shift itself discards invalid high bits.
    // Shifting by WIDTH also gives zero, so no special zero-width mux.
    wire [WIDTH-1:0] load_msb = load_data << align_count;

    assign bit_out = bits_left != 0 &&
                     (shift_dir ? osr_reg[0] : osr_reg[WIDTH-1]);
    assign bits_remaining = bits_left;
    assign shift_empty = bits_left == 0;
    assign osr_value = osr_reg;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            osr_reg <= {WIDTH{1'b0}};
            bits_left <= 6'd0;
        end else if (load_en) begin
            osr_reg <= shift_dir ? load_lsb : load_msb;
            bits_left <= valid_load_width;
        end else if (shift_en && bits_left != 0) begin
            osr_reg <= shift_dir ? (osr_reg >> 1) : (osr_reg << 1);
            bits_left <= bits_left - 6'd1;
        end
    end
endmodule
