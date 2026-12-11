// =============================================================================
// frame_lifecycle_v5.v -- Phase 4 Three-Stage Frame Lifecycle Controller
//
// Architecture: Prepare -> Launch -> Execute
//   1. PREPARE: Selects fixed CSRs vs. dynamic descriptor, normalizes 0xFFFF
//      sentinel bounds, validates constraints, and latches a registered
//      frame context while idle (breaks the fixed_frame critical path).
//   2. LAUNCH:  Activates the prepared context on stream entry and issues
//      localized, registered 1-cycle initialization strobes to OSR, ISR,
//      CRC, and PHY before the first wire symbol.
//   3. EXECUTE: Retires logical bits deterministically with zero added
//      intra-frame latency and tracks terminal status/gap timing.
// =============================================================================
`timescale 1ns/1ps

module frame_lifecycle_v5 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enabled,
    input  wire        running,
    input  wire        tick,

    // Sequencer & mode state
    input  wire        at_stream,
    input  wire        tx,
    input  wire        fixed_frame,       // frame_control[3]: 1=CSR profile, 0=dynamic desc
    input  wire        crc_on,
    input  wire        append_en,
    input  wire        autopull,
    input  wire        autopush,
    input  wire [5:0]  crc_width,
    input  wire [15:0] gap_ticks,
    input  wire        rx_gate,
    input  wire        rx_start,

    // Fixed CSR profile inputs (from frame_config_v3 regs 0..5)
    input  wire [15:0] cfg_length,
    input  wire [15:0] cfg_crc_start,
    input  wire [15:0] cfg_crc_end,
    input  wire [15:0] cfg_stuff_end,
    input  wire [15:0] cfg_encode_end,
    input  wire [15:0] cfg_append_start,

    // Dynamic descriptor handshake (external queue / host)
    input  wire        ext_desc_valid,
    output wire        ext_desc_ready,
    input  wire [15:0] ext_desc_length,
    input  wire [15:0] ext_desc_crc_start,
    input  wire [15:0] ext_desc_crc_end,
    input  wire [15:0] ext_desc_stuff_end,
    input  wire [15:0] ext_desc_encode_end,
    input  wire [15:0] ext_desc_append_start,

    // Active frame context outputs (to frame_stream_v4)
    output reg  [15:0] length,
    output reg  [15:0] crc_start,
    output reg  [15:0] crc_end,
    output reg  [15:0] stuff_end,
    output reg  [15:0] encode_end,
    output reg  [15:0] append_start,
    output reg         active,
    output wire        accept,
    output wire        rx_start_ready,
    output wire        wait_rx,

    // Localized, registered datapath launch controls (breaks fanout to OSR/ISR/CRC/PHY)
    output reg         osr_init_pulse,
    output reg         isr_init_pulse,
    output reg         crc_init_pulse,
    output reg         phy_init_pulse,

    // Payload budget & stream progress
    output reg  [15:0] tx_unloaded,
    input  wire        load_word,
    input  wire [5:0]  load_bits,
    input  wire        symbol_attempt,
    input  wire        logical_commit,
    input  wire        last_bit,
    input  wire [15:0] stream_index,
    input  wire        tx_starve,
    input  wire        rx_overflow,
    input  wire [31:0] crc_value,
    input  wire        crc_match,
    input  wire        phy_error,

    // Abort & completion result handshake
    output wire        abort_now,
    output reg         fault,
    output reg         result_valid,
    output wire        result_pending,
    input  wire        result_ready,
    output reg  [5:0]  result_status,     // [0] bad desc [1] TX underrun [2] RX overflow
                                          // [3] disabled [4] CRC mismatch [5] PHY error
    output reg  [15:0] result_bits,
    output reg  [31:0] result_crc,

    // Registered fast window flags for Execute stage
    output reg         frame_crc_window,
    output reg         frame_stuff_window,
    output reg         frame_encode_window,
    output reg         frame_append,
    output reg         frame_last
);

    // =========================================================================
    // STAGE 1: PREPARE (Select, Normalize, Validate -> Registered Frame Context)
    // =========================================================================
    wire [5:0] width = (crc_width == 6'd0 || crc_width > 6'd32) ? 6'd32 : crc_width;

    // Select raw source between fixed CSRs and dynamic descriptor
    wire        raw_avail        = fixed_frame ? (enabled && running) : ext_desc_valid;
    wire [15:0] raw_length       = fixed_frame ? cfg_length       : ext_desc_length;
    wire [15:0] raw_crc_start    = fixed_frame ? cfg_crc_start    : ext_desc_crc_start;
    wire [15:0] raw_crc_end      = fixed_frame ? cfg_crc_end      : ext_desc_crc_end;
    wire [15:0] raw_stuff_end    = fixed_frame ? cfg_stuff_end    : ext_desc_stuff_end;
    wire [15:0] raw_encode_end   = fixed_frame ? cfg_encode_end   : ext_desc_encode_end;
    wire [15:0] raw_append_start = fixed_frame ? cfg_append_start : ext_desc_append_start;

    // Normalize 16'hFFFF sentinel values
    wire [15:0] norm_crc_end      = (raw_crc_end == 16'hffff)      ? raw_length   : raw_crc_end;
    wire [15:0] norm_stuff_end    = (raw_stuff_end == 16'hffff)    ? raw_length   : raw_stuff_end;
    wire [15:0] norm_encode_end   = (raw_encode_end == 16'hffff)   ? raw_length   : raw_encode_end;
    wire [15:0] norm_append_start = (raw_append_start == 16'hffff) ? norm_crc_end : raw_append_start;

    wire        raw_append_tx  = tx && append_en;
    wire [16:0] raw_append_end = {1'b0, norm_append_start} + {11'd0, width};

    wire raw_invalid = (raw_length == 16'd0) ||
                       (tx && !autopull) ||
                       (!tx && !autopush) ||
                       (raw_crc_start > norm_crc_end) ||
                       (norm_crc_end > raw_length) ||
                       (norm_stuff_end > raw_length) ||
                       (norm_encode_end > raw_length) ||
                       (raw_append_tx && (!crc_on ||
                                          (norm_crc_end > norm_append_start) ||
                                          (raw_append_end > {1'b0, raw_length})));

    // Registered Frame Context (absorbs all validation & normalization delay)
    reg        prep_valid;
    reg        prep_invalid;
    reg        prep_append_tx;
    reg [15:0] prep_length;
    reg [15:0] prep_crc_start;
    reg [15:0] prep_crc_end;
    reg [15:0] prep_stuff_end;
    reg [15:0] prep_encode_end;
    reg [15:0] prep_append_start;
    reg [15:0] prep_tx_unloaded;
    reg [4:0]  prep_append_last_low;
    reg        prep_init_crc_win;
    reg        prep_init_stuff_win;
    reg        prep_init_encode_win;
    reg        prep_init_append;
    reg        prep_init_last;

    reg        pending_result;
    reg [15:0] gap_left;

    // Can stage a new descriptor whenever idle and no prepared context is waiting
    wire can_prepare = enabled && running && !active && !prep_valid &&
                       !pending_result && !result_valid && !fault;

    assign ext_desc_ready = !fixed_frame && can_prepare;
    wire   take_prepare   = raw_avail && can_prepare;

    // =========================================================================
    // STAGE 2: LAUNCH (Purely Registered -> Fast Launch & Localized Strobes)
    // =========================================================================
    wire launch_ready = enabled && running && at_stream && !active &&
                        prep_valid && !pending_result && !result_valid &&
                        !fault && (gap_left == 16'd0);

    assign accept = launch_ready && !prep_invalid;

    // =========================================================================
    // STAGE 3: EXECUTE (Deterministic Active Frame Control)
    // =========================================================================
    reg        wire_started;
    reg        rx_released;
    reg        frame_tx;
    reg        frame_crc;
    reg        append_enabled;
    reg [4:0]  append_last_low;

    wire [15:0] next_index = stream_index + 16'd1;

    assign result_pending = pending_result;
    assign rx_start_ready = active && !frame_tx && rx_gate && !rx_released;
    assign wait_rx        = rx_start_ready;
    assign abort_now      = active && (!enabled ||
                                       (wire_started && tx_starve) ||
                                       (!wait_rx && rx_overflow));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // Stage 1 reset
            prep_valid           <= 1'b0;
            prep_invalid         <= 1'b0;
            prep_append_tx       <= 1'b0;
            prep_length          <= 16'd0;
            prep_crc_start       <= 16'd0;
            prep_crc_end         <= 16'd0;
            prep_stuff_end       <= 16'd0;
            prep_encode_end      <= 16'd0;
            prep_append_start    <= 16'd0;
            prep_tx_unloaded     <= 16'd0;
            prep_append_last_low <= 5'd0;
            prep_init_crc_win    <= 1'b0;
            prep_init_stuff_win  <= 1'b0;
            prep_init_encode_win <= 1'b0;
            prep_init_append     <= 1'b0;
            prep_init_last       <= 1'b0;

            // Stage 2 localized pulses reset
            osr_init_pulse       <= 1'b0;
            isr_init_pulse       <= 1'b0;
            crc_init_pulse       <= 1'b0;
            phy_init_pulse       <= 1'b0;

            // Stage 3 active state reset
            length               <= 16'd0;
            crc_start            <= 16'd0;
            crc_end              <= 16'd0;
            stuff_end            <= 16'd0;
            encode_end           <= 16'd0;
            append_start         <= 16'd0;
            active               <= 1'b0;
            tx_unloaded          <= 16'd0;
            pending_result       <= 1'b0;
            wire_started         <= 1'b0;
            rx_released          <= 1'b0;
            frame_tx             <= 1'b0;
            frame_crc            <= 1'b0;
            gap_left             <= 16'd0;
            fault                <= 1'b0;
            result_valid         <= 1'b0;
            result_status        <= 6'd0;
            result_bits          <= 16'd0;
            result_crc           <= 32'd0;
            frame_crc_window     <= 1'b0;
            frame_stuff_window   <= 1'b0;
            frame_encode_window  <= 1'b0;
            frame_append         <= 1'b0;
            frame_last           <= 1'b0;
            append_enabled       <= 1'b0;
            append_last_low      <= 5'd0;
        end else begin
            // Default 1-cycle initialization strobes low
            osr_init_pulse <= 1'b0;
            isr_init_pulse <= 1'b0;
            crc_init_pulse <= 1'b0;
            phy_init_pulse <= 1'b0;

            if (tick && gap_left != 16'd0)
                gap_left <= gap_left - 16'd1;

            if (result_valid && result_ready)
                result_valid <= 1'b0;

            // Clear stale prepared context if engine is disabled while idle
            if (!enabled && !active)
                prep_valid <= 1'b0;

            // -----------------------------------------------------------------
            // STAGE 1: Latch & validate prepared frame context
            // -----------------------------------------------------------------
            if (take_prepare) begin
                prep_valid           <= 1'b1;
                prep_invalid         <= raw_invalid;
                prep_append_tx       <= raw_append_tx;
                prep_length          <= raw_length;
                prep_crc_start       <= raw_crc_start;
                prep_crc_end         <= norm_crc_end;
                prep_stuff_end       <= norm_stuff_end;
                prep_encode_end      <= norm_encode_end;
                prep_append_start    <= norm_append_start;
                prep_tx_unloaded     <= tx ? (raw_append_tx ? (raw_length - {10'd0, width}) : raw_length) : 16'd0;
                prep_append_last_low <= raw_append_end[4:0] - 5'd1;
                prep_init_crc_win    <= (raw_crc_start == 16'd0) && (norm_crc_end != 16'd0);
                prep_init_stuff_win  <= (norm_stuff_end != 16'd0);
                prep_init_encode_win <= (norm_encode_end != 16'd0);
                prep_init_append     <= raw_append_tx && (norm_append_start == 16'd0);
                prep_init_last       <= (raw_length == 16'd1);
            end

            // -----------------------------------------------------------------
            // STAGE 2: Launch prepared frame (fast path from registered context)
            // -----------------------------------------------------------------
            if (launch_ready) begin
                prep_valid    <= 1'b0;
                wire_started  <= 1'b0;
                rx_released   <= 1'b0;
                result_status <= 6'd0;
                result_bits   <= 16'd0;
                result_crc    <= 32'd0;

                if (prep_invalid) begin
                    result_status <= 6'b000001;
                    result_valid  <= 1'b1;
                end else begin
                    active              <= 1'b1;
                    length              <= prep_length;
                    crc_start           <= prep_crc_start;
                    crc_end             <= prep_crc_end;
                    stuff_end           <= prep_stuff_end;
                    encode_end          <= prep_encode_end;
                    append_start        <= prep_append_start;
                    frame_tx            <= tx;
                    frame_crc           <= crc_on;
                    tx_unloaded         <= prep_tx_unloaded;
                    frame_crc_window    <= prep_init_crc_win;
                    frame_stuff_window  <= prep_init_stuff_win;
                    frame_encode_window <= prep_init_encode_win;
                    append_enabled      <= prep_append_tx;
                    append_last_low     <= prep_append_last_low;
                    frame_append        <= prep_init_append;
                    frame_last          <= prep_init_last;

                    // Localized initialization strobes for OSR, ISR, CRC, PHY
                    osr_init_pulse      <= 1'b1;
                    isr_init_pulse      <= 1'b1;
                    crc_init_pulse      <= 1'b1;
                    phy_init_pulse      <= 1'b1;
                end
            end

            // -----------------------------------------------------------------
            // STAGE 3: Execute active stream & capture terminal result
            // -----------------------------------------------------------------
            if (pending_result) begin
                pending_result   <= 1'b0;
                result_valid     <= 1'b1;
                result_crc       <= crc_value;
                result_status[4] <= !frame_tx && frame_crc && !crc_match;
                result_status[5] <= phy_error;
            end

            if (active) begin
                if (abort_now || (logical_commit && last_bit)) begin
                    frame_crc_window    <= 1'b0;
                    frame_stuff_window  <= 1'b0;
                    frame_encode_window <= 1'b0;
                    frame_append        <= 1'b0;
                    frame_last          <= 1'b0;
                end else if (logical_commit) begin
                    frame_crc_window    <= (frame_crc_window || (next_index == crc_start)) &&
                                           (next_index != crc_end);
                    frame_stuff_window  <= frame_stuff_window && (next_index != stuff_end);
                    frame_encode_window <= frame_encode_window && (next_index != encode_end);

                    if (frame_append) begin
                        if (stream_index[4:0] == append_last_low)
                            frame_append <= 1'b0;
                    end else if (append_enabled && (next_index == append_start)) begin
                        frame_append <= 1'b1;
                    end

                    frame_last <= (next_index == (length - 16'd1));
                end

                if (rx_start_ready && rx_start)
                    rx_released <= 1'b1;
                if (symbol_attempt)
                    wire_started <= 1'b1;
                if (load_word)
                    tx_unloaded <= tx_unloaded - {10'd0, load_bits};

                if (abort_now) begin
                    active           <= 1'b0;
                    fault            <= 1'b1;
                    pending_result   <= 1'b1;
                    result_bits      <= stream_index;
                    result_status[1] <= wire_started && tx_starve;
                    result_status[2] <= !wait_rx && rx_overflow;
                    result_status[3] <= !enabled;
                end else if (logical_commit && last_bit) begin
                    active         <= 1'b0;
                    pending_result <= 1'b1;
                    result_bits    <= length;
                    gap_left       <= gap_ticks;
                end
            end
        end
    end

endmodule
