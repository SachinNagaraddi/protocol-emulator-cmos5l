// =============================================================================
// isr_v4.v -- Phase 3.10 input shift register
//
// Interface, shift semantics, saturating count, and priority match isr.v.
// The single-bit path is just concatenations; a multi-bit right shift
// extracts a window of {new_bits, old_bits}, eliminating a second barrel
// shift, a variable subtraction and the right-side input mask.
// =============================================================================
`timescale 1ns/1ps

module isr_v4 #(
    parameter WIDTH = 32
)(
    input  wire             clk,
    input  wire             rst_n,
    input  wire             clear_en,
    input  wire             autopush_clear,
    input  wire             load_en,
    input  wire [WIDTH-1:0] load_data,
    input  wire [5:0]       load_width,
    input  wire             shift_en,
    input  wire             shift_dir,
    input  wire             bit_in,
    input  wire             multi_shift_en,
    input  wire [5:0]       multi_shift_cnt,
    input  wire [WIDTH-1:0] multi_shift_data,
    output wire [5:0]       bits_pushed,
    output wire             isr_full,
    output wire [WIDTH-1:0] isr_value,
    output wire [WIDTH-1:0] isr_next_value
);
    reg [WIDTH-1:0] isr_reg;
    reg [5:0] bit_count;
    localparam [5:0] WIDTH_COUNT = WIDTH[5:0];

    wire [WIDTH-1:0] cnt_mask;
    genvar i;
    generate
        for (i = 0; i < WIDTH; i = i + 1) begin : g_cnt_mask
            // The legacy ISR mask covers at most 32 bits.
            if (i < 32) begin : g_valid_count
                assign cnt_mask[i] = multi_shift_cnt > i;
            end else begin : g_invalid_count
                assign cnt_mask[i] = 1'b0;
            end
        end
    endgenerate

    wire [WIDTH-1:0] masked_multi = multi_shift_data & cnt_mask;
    wire [6:0] count_sum = {1'b0, bit_count} + {1'b0, multi_shift_cnt};

    // For 0 <= count <= WIDTH, right shifting this concatenation and
    // taking its low word is exactly the original pair of variable shifts.
    // The low count bits of multi_shift_data naturally fill the high end.
    wire [2*WIDTH-1:0] right_window =
                        {multi_shift_data, isr_reg} >> multi_shift_cnt;
    // Only the low word represents the ISR; the upper shifted-out window
    // is intentionally not consumed.
    wire [WIDTH-1:0] unused_window_high = right_window[2*WIDTH-1:WIDTH];
    wire [WIDTH-1:0] multi_right =
                        multi_shift_cnt > WIDTH_COUNT ?
                        {WIDTH{1'b0}} : right_window[WIDTH-1:0];
    wire [WIDTH-1:0] multi_left =
                        (isr_reg << multi_shift_cnt) | masked_multi;

    // Preserve the baseline's explicit >=32 rule (independent of WIDTH).
    wire [WIDTH-1:0] multi_next = multi_shift_cnt >= 6'd32 ?
                        masked_multi : (shift_dir ? multi_right : multi_left);
    wire [WIDTH-1:0] serial_next = shift_dir ?
                        {bit_in, isr_reg[WIDTH-1:1]} :
                        {isr_reg[WIDTH-2:0], bit_in};

    assign isr_next_value = multi_shift_en ? multi_next :
                            (shift_en ? serial_next : isr_reg);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            isr_reg <= {WIDTH{1'b0}};
            bit_count <= 6'd0;
        end else if (clear_en || autopush_clear) begin
            isr_reg <= {WIDTH{1'b0}};
            bit_count <= 6'd0;
        end else if (load_en) begin
            isr_reg <= load_data;
            bit_count <= load_width > WIDTH_COUNT ? WIDTH_COUNT : load_width;
        end else if (multi_shift_en) begin
            bit_count <= count_sum >= {1'b0, WIDTH_COUNT} ?
                         WIDTH_COUNT : count_sum[5:0];
            isr_reg <= multi_next;
        end else if (shift_en) begin
            if (bit_count < WIDTH_COUNT)
                bit_count <= bit_count + 6'd1;
            isr_reg <= serial_next;
        end
    end
    assign bits_pushed = bit_count;
    assign isr_full = bit_count == WIDTH_COUNT;
    assign isr_value = isr_reg;
endmodule
