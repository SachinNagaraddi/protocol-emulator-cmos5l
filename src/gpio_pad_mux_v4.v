// =============================================================================
// gpio_pad_mux_v4.v
//
// Bidirectional Multi-Pin GPIO Matrix, Open-Drain Controller, Concurrent
// Side-Set Router, 2-FF Input Synchronizer, and Edge Detector for the
// Protocol Emulator Sequencer ASIC.
//
// ARCHITECTURAL FEATURES
// ----------------------
// 1. Multi-Pin Routing (Default 4 Pins):
//    - Pin 0 : Primary Data Pin (UART TX, SPI MOSI, I2C SDA, CAN TX/RX)
//    - Pin 1 : Secondary / Side-Set Clock Pin (SPI SCK, I2C SCL, UART RX)
//    - Pin 2 : Tertiary Data/Control Pin (SPI MISO, JTAG TDO)
//    - Pin 3 : Auxiliary Control Pin (SPI CS_n, JTAG TMS)
//
// 2. Hardware Open-Drain Mode (`open_drain_en = MODE[4]`):
//    - Standard Push-Pull (`open_drain_en == 0`):
//        pad_out[i] = reg_out[i]
//        pad_oe[i]  = reg_oe[i]
//    - Open-Drain (`open_drain_en == 1`, for I2C and CAN bus):
//        Driving '0' pulls the pad LOW (`pad_oe = reg_oe`, `pad_out = 1'b0`).
//        Driving '1' releases the driver to High-Z (`pad_oe = 1'b0`), allowing
//        the external pull-up resistor to pull the wire HIGH and allowing
//        slaves to pull the wire LOW (ACK / arbitration / clock stretching)
//        without electrical short-circuits.
//
// 3. Mandatory 2-Flip-Flop Input Synchronizer & Tick-Qualified Edge Detector:
//    Every external input pad (`pad_in[i]`) passes through a 2-stage D-FF
//    synchronizer on `posedge clk` before reaching `IN`, `WAIT`, `JMP PIN`,
//    or `MOV PINS`, reducing the risk of propagating asynchronous metastability.
// =============================================================================

`timescale 1ns/1ps

module gpio_pad_mux_v4 #(
    parameter NUM_PINS = 4,
    parameter JTAG_TMS_ENABLE = 0
)(
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire                  tick,
    input  wire                  instr_execute_en,
    input  wire                  sideset_tick_en,  // Applies side-set immediately even if stalled

    // Runtime electrical mode from MODE[4]
    input  wire                  open_drain_en,

    // Pin index mapping configuration
    input  wire [1:0]            out_pin_idx,      // Pin driven by OUT / SET / MOV PINS
    input  wire [1:0]            in_pin_idx,       // Pin sampled by IN / JMP PIN
    input  wire [1:0]            sideset_pin_idx,  // Pin driven by Side-Set

    // Primary PINS / PINDIRS write controls from decoder & datapath
    input  wire                  pin_write_en,
    input  wire                  pin_write_val,
    input  wire                  pindir_write_en,
    input  wire                  pindir_write_val,

    // Concurrent Side-Set controls from instruction header [12:11]
    input  wire                  sideset_en,
    input  wire                  sideset_val,

    // Optional independently-addressable TMS (physical pad 3).
    // Top must qualify this strobe with actual instruction retirement; the
    // PHY symbol-write enable must never execute an auxiliary SET.
    input  wire                  aux_write_en,
    input  wire                  aux_write_val,

    // WAIT pin/event selection
    input  wire [2:0]            wait_event,       // 000:==0, 001:==1, 010:FALL, 011:RISE
    input  wire [1:0]            wait_pin_idx,
    output reg                   wait_pin_met,

    // Synchronized input outputs to Sequencer Datapath (IN, JMP PIN, MOV)
    output wire                  in_pin_sync,      // Synchronized bit from `in_pin_idx`
    output wire [NUM_PINS-1:0]   pins_in_sync,     // All synchronized input pins

    // Physical Pad Interface (connects to ASIC I/O pad cells)
    input  wire [NUM_PINS-1:0]   pad_in,
    output wire [NUM_PINS-1:0]   pad_out,
    output wire [NUM_PINS-1:0]   pad_oe
);

    // -------------------------------------------------------------------------
    // 1. Internal Logical Output Level & Direction Registers
    // -------------------------------------------------------------------------
    reg [NUM_PINS-1:0] reg_out;
    reg [NUM_PINS-1:0] reg_oe;
    localparam AUX_PIN = (NUM_PINS >= 4) ? 3 : NUM_PINS-1;
    wire aux_route_ok = (NUM_PINS >= 4) &&
                        (out_pin_idx != 2'd3) &&
                        (sideset_pin_idx != 2'd3) &&
                        (in_pin_idx != 2'd3);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // Default Pin 0 (TX/SDA) HIGH and Output enabled; Pin 1 (SCK/SCL) LOW and Output enabled
            reg_out <= { {(NUM_PINS-1){1'b0}}, 1'b1 };
            // TMS is high-impedance until its first retired SET. Legacy
            // mode retains the exact original reset behavior.
            reg_oe  <= {NUM_PINS{1'b1}};
            if (JTAG_TMS_ENABLE != 0 && NUM_PINS >= 4)
                reg_oe[AUX_PIN] <= 1'b0;
        end else begin
            if (instr_execute_en) begin
                // Primary pin write (SET PINS, OUT PINS, MOV PINS)
                if (pin_write_en) begin
                    reg_out[out_pin_idx] <= pin_write_val;
                end

                // Primary pin direction write (SET PINDIRS, OUT PINDIRS, MOV PINDIRS)
                if (pindir_write_en) begin
                    reg_oe[out_pin_idx] <= pindir_write_val;
                end
            end

            // No route collisions with primary output, side-set, or input
            // are allowed when using dedicated TMS. Board mask/output arm
            // are still applied externally by the enclosing sequencer.
            if (JTAG_TMS_ENABLE != 0 && aux_write_en && aux_route_ok) begin
                reg_out[AUX_PIN] <= aux_write_val;
                reg_oe[AUX_PIN]  <= 1'b1;
            end

            // Side-set pin write takes effect on the instruction tick even if stalled
            if ((instr_execute_en || sideset_tick_en) && sideset_en) begin
                reg_out[sideset_pin_idx] <= sideset_val;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 2. Physical Pad Drive with Hardware Open-Drain Support
    // -------------------------------------------------------------------------
    // In Open-Drain mode (`open_drain_en == 1`):
    //   - When reg_out[i] == 0 and reg_oe[i] == 1 -> Drive LOW (pad_out=0, pad_oe=1)
    //   - When reg_out[i] == 1 or  reg_oe[i] == 0 -> Release High-Z (pad_out=0, pad_oe=0)
    assign pad_out = open_drain_en ? {NUM_PINS{1'b0}} : reg_out;
    wire [NUM_PINS-1:0] electrical_oe =
        open_drain_en ? (reg_oe & ~reg_out) : reg_oe;
    // In a JTAG-enabled engine pad 3 is reserved for TMS. Disarm it
    // immediately if routes are subsequently changed into conflict.
    wire [NUM_PINS-1:0] aux_conflict_mask =
        {{(NUM_PINS-1){1'b0}}, 1'b1} << AUX_PIN;
    assign pad_oe = (JTAG_TMS_ENABLE != 0 && NUM_PINS >= 4 && !aux_route_ok) ?
                    (electrical_oe & ~aux_conflict_mask) : electrical_oe;

    // -------------------------------------------------------------------------
    // 3. Two-Flip-Flop Input Synchronizer & Tick-Qualified Edge Detector
    // -------------------------------------------------------------------------
    reg [NUM_PINS-1:0] sync_ff1;
    reg [NUM_PINS-1:0] sync_ff2;
    reg [NUM_PINS-1:0] prev_tick_in;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sync_ff1     <= {NUM_PINS{1'b1}};
            sync_ff2     <= {NUM_PINS{1'b1}};
            prev_tick_in <= {NUM_PINS{1'b1}};
        end else begin
            sync_ff1 <= pad_in;
            sync_ff2 <= sync_ff1;
            if (tick) begin
                prev_tick_in <= sync_ff2;
            end
        end
    end

    assign pins_in_sync = sync_ff2;
    assign in_pin_sync  = sync_ff2[in_pin_idx];

    // -------------------------------------------------------------------------
    // 4. Per-Pin WAIT Condition Evaluator (Level & Edge)
    // -------------------------------------------------------------------------
    wire sel_wait_curr = sync_ff2[wait_pin_idx];
    wire sel_wait_prev = prev_tick_in[wait_pin_idx];

    wire sel_fall_edge = (sel_wait_prev == 1'b1) && (sel_wait_curr == 1'b0);
    wire sel_rise_edge = (sel_wait_prev == 1'b0) && (sel_wait_curr == 1'b1);

    always @(*) begin
        case (wait_event)
            3'b000:  wait_pin_met = (sel_wait_curr == 1'b0); // WAIT PIN 0
            3'b001:  wait_pin_met = (sel_wait_curr == 1'b1); // WAIT PIN 1
            3'b010:  wait_pin_met = sel_fall_edge;           // WAIT FALL
            3'b011:  wait_pin_met = sel_rise_edge;           // WAIT RISE
            default: wait_pin_met = (sel_wait_curr == 1'b0);
        endcase
    end

endmodule
