// Phase 3.10 -- Per-STREAM transaction lifecycle with shared bit progress.
// Retires the same transactions as Phase 3.9 without its duplicate 16-bit
// committed-bit counter. The owning stream supplies its current logical index:
// zero before the first bit, unchanged on stalls/overhead, incremented only on
// logical commit and zeroed between frames. last_bit indicates the final
// logical index (length - 1). Abort takes priority over completion.
// One descriptor is consumed when a STREAM instruction is waiting. A result
// is held until accepted, with no overwrite. CSRs and descriptors are separate:
// the descriptor contains logical boundaries, not CPU instructions or symbols.
// Invalid descriptors are reported without sending/receiving anything. A
// fixed-rate wire underrun/overflow aborts rather than silently stretching a
// bit; the enclosing engine parks until expressly restarted while disabled.
`timescale 1ns/1ps
module frame_lifecycle_v4 (
    input wire clk, rst_n, enabled, running, tick,
    input wire at_stream, tx, crc_on, append_en, autopull, autopush,
    input wire [5:0] crc_width,
    input wire [15:0] gap_ticks,
    input wire rx_gate, rx_start,
    input wire desc_valid,
    output wire desc_ready,
    input wire [15:0] desc_length, desc_crc_start, desc_crc_end,
    input wire [15:0] desc_stuff_end, desc_encode_end, desc_append_start,
    output reg [15:0] length, crc_start, crc_end, stuff_end, encode_end, append_start,
    output reg active,
    output wire accept, rx_start_ready, wait_rx,
    output reg [15:0] tx_unloaded,
    input wire load_word,
    input wire [5:0] load_bits,
    input wire symbol_attempt,
    input wire logical_commit, last_bit,
    input wire [15:0] stream_index, // already-committed logical bits during an active frame
    input wire tx_starve, rx_overflow,
    input wire [31:0] crc_value,
    input wire crc_match, phy_error,
    output wire abort_now,
    output reg fault,
    output reg result_valid,
    output wire result_pending,
    input wire result_ready,
    output reg [5:0] result_status, // [0] bad descriptor [1] TX underrun [2] RX overflow
                                    // [3] disabled [4] CRC mismatch [5] PHY error
    output reg [15:0] result_bits,
    output reg [31:0] result_crc,
    // Descriptor-mode fast controls. Valid only while active; updated on
    // logical commits, never on stuffed bits or Manchester half-symbols.
    output reg frame_crc_window, frame_stuff_window, frame_encode_window,
    output reg frame_append, frame_last
`ifdef FORMAL
    // Proof observability only; these ports do not exist in the synthesis RTL.
    , output wire formal_append_enabled
    , output wire [4:0] formal_append_last_low
`endif
);
    reg pending_result, wire_started, rx_released, frame_tx, frame_crc;
    reg [15:0] gap_left;
    // Append windows have at most 32 bits, so comparing only the low five
    // index bits while inside the window uniquely identifies its final bit.
    reg append_enabled;
    reg [4:0] append_last_low;
`ifdef FORMAL
    assign formal_append_enabled = append_enabled;
    assign formal_append_last_low = append_last_low;
`endif
    wire [15:0] next_index = stream_index + 16'd1;
    wire [5:0] width = crc_width==0 || crc_width>32 ? 6'd32 : crc_width;
    // FFFF means "to frame end" for coverage; for append it means CRC_END.
    wire [15:0] end_crc = desc_crc_end==16'hffff ? desc_length : desc_crc_end;
    wire [15:0] end_stuff = desc_stuff_end==16'hffff ? desc_length : desc_stuff_end;
    wire [15:0] end_encode = desc_encode_end==16'hffff ? desc_length : desc_encode_end;
    wire [15:0] start_append = desc_append_start==16'hffff ? end_crc : desc_append_start;
    wire append_tx = tx && append_en;
    wire [16:0] append_end = {1'b0,start_append}+{11'd0,width};
    wire invalid = desc_length==0 || (tx && !autopull) || (!tx && !autopush) ||
                   desc_crc_start>end_crc || end_crc>desc_length ||
                   end_stuff>desc_length || end_encode>desc_length ||
                   (append_tx && (!crc_on || end_crc>start_append ||
                    append_end>{1'b0,desc_length}));
    assign result_pending = pending_result;
    assign desc_ready = enabled && running && at_stream && !active &&
                        !pending_result && !result_valid && !fault && gap_left==0;
    wire take = desc_valid && desc_ready;
    assign accept = take && !invalid;
    assign rx_start_ready = active && !frame_tx && rx_gate && !rx_released;
    assign wait_rx = rx_start_ready;
    // Allow initial TX priming to wait for data; never pause a launched frame.
    assign abort_now = active && (!enabled ||
                       (wire_started && tx_starve) || (!wait_rx && rx_overflow));
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            length<=0; crc_start<=0; crc_end<=0; stuff_end<=0; encode_end<=0; append_start<=0;
            active<=0; tx_unloaded<=0; pending_result<=0; wire_started<=0;
            rx_released<=0; frame_tx<=0; frame_crc<=0; gap_left<=0;
            fault<=0; result_valid<=0; result_status<=0; result_bits<=0; result_crc<=0;
            frame_crc_window<=0; frame_stuff_window<=0; frame_encode_window<=0;
            frame_append<=0; frame_last<=0; append_enabled<=0; append_last_low<=0;
        end else begin
            if (tick && gap_left!=0) gap_left<=gap_left-1'b1;
            if (result_valid && result_ready) result_valid<=0;
            // Capture one clock AFTER final commit so CRC and PHY flags include
            // the last logical bit / last overhead symbol.
            if (pending_result) begin
                pending_result<=0; result_valid<=1; result_crc<=crc_value;
                result_status[4]<=!frame_tx && frame_crc && !crc_match;
                result_status[5]<=phy_error;
            end
            if (take) begin
                wire_started<=0; rx_released<=0;
                result_status<=0; result_bits<=0; result_crc<=0;
                if (invalid) begin
                    result_status<=6'b000001; result_valid<=1;
                end else begin
                    active<=1; length<=desc_length; crc_start<=desc_crc_start;
                    crc_end<=end_crc; stuff_end<=end_stuff; encode_end<=end_encode;
                    append_start<=start_append; frame_tx<=tx; frame_crc<=crc_on;
                    tx_unloaded<=tx ? (append_tx ? desc_length-{10'd0,width} : desc_length) : 16'd0;
                    // New descriptors are validated and normalized on this
                    // edge; flags become valid with the first active frame
                    // cycle, so no launch bubble is added.
                    frame_crc_window <= desc_crc_start==0 && end_crc!=0;
                    frame_stuff_window <= end_stuff!=0;
                    frame_encode_window <= end_encode!=0;
                    append_enabled <= append_tx;
                    append_last_low <= append_end[4:0]-5'd1;
                    frame_append <= append_tx && start_append==0;
                    frame_last <= desc_length==16'd1;
                end
            end
            if (active) begin
                // Half-open intervals [start,end): when advancing into a
                // boundary, equality is sufficient because valid descriptors
                // are monotonic and stream_index advances exactly one bit.
                // Testing the end first also handles empty CRC intervals.
                if (abort_now || (logical_commit && last_bit)) begin
                    frame_crc_window<=0; frame_stuff_window<=0; frame_encode_window<=0;
                    frame_append<=0; frame_last<=0;
                end else if (logical_commit) begin
                    frame_crc_window <= (frame_crc_window || next_index==crc_start)
                                         && next_index!=crc_end;
                    frame_stuff_window <= frame_stuff_window && next_index!=stuff_end;
                    frame_encode_window <= frame_encode_window && next_index!=encode_end;
                    if (frame_append) begin
                        if (stream_index[4:0]==append_last_low) frame_append<=0;
                    end else if (append_enabled && next_index==append_start) begin
                        frame_append<=1;
                    end
                    frame_last <= next_index==length-16'd1;
                end
                if (rx_start_ready && rx_start) rx_released<=1;
                if (symbol_attempt) wire_started<=1;
                if (load_word) tx_unloaded<=tx_unloaded-{10'd0,load_bits};
                if (abort_now) begin
                    active<=0; fault<=1; pending_result<=1;
                    result_bits<=stream_index;
                    result_status[1]<=wire_started && tx_starve;
                    result_status[2]<=!wait_rx && rx_overflow;
                    result_status[3]<=!enabled;
                end else if (logical_commit && last_bit) begin
                    // The stream's proven terminal condition is index==length-1.
                    // Latch length directly, avoiding a second 16-bit increment.
                    active<=0; pending_result<=1; result_bits<=length;
                    // Countdown starts on last symbol edge; gap_ticks
                    // counts full idle ticks AFTER the last symbol period.
                    gap_left<=gap_ticks;
                end
            end
        end
    end
endmodule
