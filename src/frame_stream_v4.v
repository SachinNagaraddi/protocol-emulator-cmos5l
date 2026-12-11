// =============================================================================
// frame_stream_v4.v -- Bounded, gapless serial stream (Phase 3.10)
//
// A single ordinary .RPT instruction can transfer up to 65535 logical bits
// when this feature is selected. This module counts *retired payload bits*,
// not physical symbols: stuffing and Manchester half-symbols are transparent.
// No protocol constants are present. All field boundaries are host-supplied,
// zero-based, half-open logical bit positions and stable throughout the stream.
// CRC can be sourced directly from the accumulator during a selected TX field;
// those bits do not consume OSR data or update the accumulator. The receiver
// can instead include that field in its CRC window for residue checking.
//
// Existing 1..32-bit .RPT behavior is unchanged unless the top enables the
// extension, stream_enable is asserted, and the encoded repeat count is 32.
// Firmware seeds CRC and resets MODE histories before starting each frame.
// =============================================================================
`timescale 1ns/1ps

module frame_stream_v4 (
    input wire clk, rst_n,
    input wire enable,
    input wire repeat_instr, tx_instr,
    input wire commit,
    input wire [15:0] length,
    input wire [15:0] crc_start, crc_end,
    input wire [15:0] stuff_end, encode_end,
    input wire append_en,
    input wire [15:0] append_start,
    input wire [5:0] crc_width,
    input wire shift_dir,
    input wire [31:0] crc_value, crc_xor,
    output wire active, hold_pc,
    output wire crc_window, stuff_window, encode_window,
    output wire append, append_bit,
    output reg [15:0] index
);
    wire [5:0] width = (crc_width == 0 || crc_width > 32) ? 6'd32 : crc_width;
    // A CRC append window is at most 32 bits. Split the logical index
    // and append_start into an 11-bit block and a 5-bit intra-block offset.
    // A valid displacement is either in the same block (no low borrow)
    // or the immediately following block (low borrow). Exclude wrap at
    // the end of the 16-bit index space. Thus only a 5-bit subtraction
    // is needed on the index-to-CRC selection path.
    wire [4:0] offset = index[4:0] - append_start[4:0];
    wire low_wrap = index[4:0] < append_start[4:0];
    wire high_equal = index[15:5] == append_start[15:5];
    wire high_next = index[15:5] == (append_start[15:5] + 11'd1);
    wire in_range = (!low_wrap && high_equal) ||
                    (low_wrap && high_next && append_start[15:5] != 11'h7ff);
    wire [4:0] msb_offset = width[4:0] - 5'd1 - offset;
    wire [4:0] select_bit = shift_dir ? offset : msb_offset;

    assign active = enable && repeat_instr && length != 0;
    // index is strictly less than length while active, so length-1 never
    // underflows in a legal stream. Zero length selects ordinary .RPT.
    assign hold_pc = active && (index != length - 16'd1);
    assign crc_window = !active || (index >= crc_start && index < crc_end);
    assign stuff_window = !active || index < stuff_end;
    assign encode_window = !active || index < encode_end;
    assign append = active && tx_instr && append_en &&
                    in_range && {1'b0,offset} < width;
    assign append_bit = crc_value[select_bit] ^ crc_xor[select_bit];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            index <= 16'd0;
        else if (!active)
            index <= 16'd0;
        else if (commit)
            index <= hold_pc ? index + 16'd1 : 16'd0;
    end
endmodule
