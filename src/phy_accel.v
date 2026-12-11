// =============================================================================
// phy_accel.v -- Serial wire symbol expansion/contraction (Phase 3)
//
// TX: logical bit -> optional stuff insertion -> line encoder -> GPIO.
// RX: GPIO -> line decoder -> optional destuff check -> logical bit.
// CRC sits on the logical/payload side in sequencer_phase3, not on the wire.
//
// A transfer is committed only after the entire data symbol and any immediately
// required stuff symbol have completed. While commit_ready=0 the sequencer
// holds PC, OSR, ISR and .RPT counters. TX may still update the physical pin.
// No queued payload is consumed early. In RX, the fifth (or configured Nth)
// data bit is held until the following stuff bit has been checked.
// Each physical symbol (Manchester half-bit) occupies 1+delay ticks.
// NRZI starts from HIGH; configurable transition polarity. Manchester default
// maps 0 -> HIGH,LOW and 1 -> LOW,HIGH. Encoding 11 is a reserved NRZ bypass.
// Stuffing: opposite bit after N equal bits; optional ones-only mode inserts
// zero after N ones. An inserted bit seeds the next run in equal-bit mode.
// Separate TX/RX histories support alternating directions, but this core has
// one instruction stream (no simultaneous independent TX/RX issue).
// =============================================================================
`timescale 1ns/1ps
module phy_accel (
    input wire clk, rst_n,
    input wire tick_ready,      // Eligible tick, before master stall
    input wire attempt,         // tick_ready and no external/FIFO stall
    input wire tx_req, rx_req,  // Mutually exclusive valid serial operations
    input wire tx_bit, rx_pin,
    input wire [2:0] delay_ticks,
    input wire stuff_en,
    input wire [3:0] stuff_limit, // 0/1 -> 5; 2..15 supported
    input wire stuff_ones_only,
    input wire [1:0] encoding,
    input wire nrzi_on_one,
    input wire manchester_invert,
    input wire reset_stuff, reset_encoding, // SET MODE transition strobes
    input wire error_clear,
    output wire commit_ready,
    output wire tx_write,
    output wire tx_level,
    output wire rx_bit,
    output reg error_sticky
);
    reg [3:0] tx_run, rx_run;
    reg tx_last, rx_last;
    reg tx_prev_level, rx_prev_level;
    reg half_pending, first_level;
    reg stuff_pending, expected_stuff, held_bit;
    reg [2:0] extra_delay;

    wire active = tx_req || rx_req;
    wire manchester = (encoding == 2'b10);
    wire nrzi = (encoding == 2'b01);
    wire symbol_step = active && attempt && (extra_delay == 0);
    wire symbol_done = !manchester || half_pending;

    // For Manchester, only the second half is a logical bit boundary.
    wire tx_logical = stuff_pending ? expected_stuff : tx_bit;
    wire rx_logical = nrzi ? ((rx_pin != rx_prev_level) == nrzi_on_one) :
                      manchester ? (rx_pin ^ manchester_invert) : rx_pin;
    wire logical_bit = tx_req ? tx_logical : rx_logical;
    assign tx_level = nrzi ? (tx_prev_level ^ (tx_logical == nrzi_on_one)) :
                      manchester ? ((half_pending ? tx_logical : ~tx_logical) ^ manchester_invert) :
                      tx_logical;
    assign tx_write = symbol_step && tx_req;

    wire [3:0] limit = (stuff_limit < 2) ? 4'd5 : stuff_limit;
    wire [3:0] old_run = tx_req ? tx_run : rx_run;
    wire old_last = tx_req ? tx_last : rx_last;
    // Counters never exceed limit; saturate defensively on a live config change.
    wire [3:0] next_run = stuff_ones_only && !logical_bit ? 4'd0 :
                          ((!stuff_ones_only && old_last != logical_bit) || old_run == 0) ? 4'd1 :
                          (old_run < limit ? old_run + 4'd1 : old_run);
    wire needs_stuff = stuff_en && !stuff_pending && (next_run >= limit);
    assign commit_ready = !active || (symbol_step && symbol_done && !needs_stuff);
    assign rx_bit = stuff_pending ? held_bit : rx_logical;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_run <= 0; rx_run <= 0;
            tx_last <= 0; rx_last <= 0;
            tx_prev_level <= 1; rx_prev_level <= 1;
            half_pending <= 0; first_level <= 0;
            stuff_pending <= 0; expected_stuff <= 0; held_bit <= 0;
            extra_delay <= 0; error_sticky <= 0;
        end else begin
            if (error_clear) error_sticky <= 0;
            // Firmware toggles modes only at instruction boundaries. Reset only
            // the affected histories; switching CRC alone must not break stuffing.
            if (reset_stuff) begin
                tx_run <= 0; rx_run <= 0;
                tx_last <= 0; rx_last <= 0;
                stuff_pending <= 0;
            end
            if (reset_encoding) begin
                tx_prev_level <= 1; rx_prev_level <= 1;
                half_pending <= 0;
            end
            if (tick_ready && extra_delay != 0)
                extra_delay <= extra_delay - 3'd1;

            if (symbol_step) begin
                if (!symbol_done) begin
                    half_pending <= 1;
                    first_level <= rx_pin;
                    extra_delay <= delay_ticks;
                end else begin
                    half_pending <= 0;
                    if (tx_req) tx_prev_level <= tx_level;
                    if (rx_req) rx_prev_level <= rx_pin;
                    if (rx_req && manchester && first_level == rx_pin)
                        error_sticky <= 1; // Invalid Manchester; deterministic second-half decode.

                    if (stuff_pending) begin
                        if (rx_req && logical_bit != expected_stuff)
                            error_sticky <= 1;
                        stuff_pending <= 0;
                        if (tx_req) begin
                            tx_run <= stuff_ones_only ? 4'd0 : 4'd1;
                            tx_last <= expected_stuff;
                        end else begin
                            rx_run <= stuff_ones_only ? 4'd0 : 4'd1;
                            rx_last <= expected_stuff;
                        end
                    end else if (stuff_en) begin
                        if (tx_req) begin
                            tx_run <= next_run;
                            tx_last <= logical_bit;
                        end else begin
                            rx_run <= next_run;
                            rx_last <= logical_bit;
                        end
                        if (needs_stuff) begin
                            held_bit <= logical_bit;
                            expected_stuff <= stuff_ones_only ? 1'b0 : ~logical_bit;
                            stuff_pending <= 1;
                            extra_delay <= delay_ticks;
                        end
                    end
                end
            end
        end
    end
endmodule
