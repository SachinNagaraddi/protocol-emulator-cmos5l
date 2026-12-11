// =============================================================================
// clk_divider.v
//
// Fractional-NCO clock divider for the protocol-emulator sequencer.
//
// Generates a one-system-clock-wide `tick` pulse at:
//
//     f_tick = f_clk / (div_int + div_frac / 2^FRAC_BITS)
//
// The divider uses a fixed-point phase accumulator. Every system-clock cycle,
// the accumulator advances by 1.0. When it reaches the programmed divisor,
// the divisor is subtracted and a tick is generated.
//
// The remainder is preserved, allowing fractional divisors.
//
// Downstream logic should use `tick` as a clock-enable:
//
//     always @(posedge clk) begin
//         if (tick) begin
//             ...
//         end
//     end
//
// No derived/generated clock is produced.
//
// =============================================================================

`timescale 1ns/1ps

module clk_divider #(
    parameter FRAC_BITS = 16
)(
    input  wire                     clk,
    input  wire                     rst_n,
    input  wire                     en,
    input  wire [15:0]              div_int,
    input  wire [FRAC_BITS-1:0]     div_frac,
    output reg                      tick
);

    // Accumulator width.
    localparam ACC_W = 17 + FRAC_BITS;

    // Accumulator register.
    // IMPORTANT: declared before any expression that references it.
    reg [ACC_W-1:0] acc;

    // Fixed-point representation of 1.0.
    //
    // For FRAC_BITS = 16:
    //     step = 1 << 16
    //
    // which represents 1.00000 in fixed-point.
    wire [ACC_W-1:0] step =
        {{(ACC_W-1-FRAC_BITS){1'b0}},
         1'b1,
         {FRAC_BITS{1'b0}}};

    // Fixed-point programmed divisor:
    //
    //     divisor = div_int + div_frac / 2^FRAC_BITS
    //
    wire [ACC_W-1:0] divisor =
        {{(ACC_W-16-FRAC_BITS){1'b0}},
         div_int,
         div_frac};

    // Advance accumulator by 1.0 every system-clock cycle.
    wire [ACC_W-1:0] acc_sum = acc + step;

    // Generate a tick whenever the accumulator reaches/exceeds
    // the programmed divisor.
    wire fire = (acc_sum >= divisor);

    // Preserve the remainder after the divisor is crossed.
    wire [ACC_W-1:0] acc_sub = acc_sum - divisor;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            acc  <= {ACC_W{1'b0}};
            tick <= 1'b0;
        end
        else if (!en || divisor < step) begin
            acc  <= {ACC_W{1'b0}};
            tick <= 1'b0;
        end
        else if (fire) begin
            acc  <= acc_sub;
            tick <= 1'b1;
        end
        else begin
            acc  <= acc_sum;
            tick <= 1'b0;
        end
    end

endmodule
