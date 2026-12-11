// =============================================================================
// pc_control_v3.v -- Phase 3.10 zero-bubble lookahead fetch
//
// Program Counter (PC), Post-Instruction Delay Timer, Auto-Repeat (.RPT)
// Controller, Stall Engine, and Hardware Loop Wrapper for the Sequencer ASIC.
//
// ARCHITECTURAL FEATURES
// ----------------------
// 1. All 8 JMP Conditions (000..111):
//      000 : ALWAYS (Unconditional)
//      001 : !X     (Jump if X == 0)
//      010 : X--    (Jump if X != 0, and decrement X)
//      011 : !Y     (Jump if Y == 0)
//      100 : Y--    (Jump if Y != 0, and decrement Y)
//      101 : X != Y (Jump if X != Y)
//      110 : PIN    (Jump if synchronized branch pin == 1)
//      111 : !OSRE  (Jump if OSR will not be empty after this cycle)
//
// 2. 1-Cycle Computed Jumps (JMP_INDEXED):
//    Supports `OUT PC, cnt` and `MOV PC, src` for table-driven state machines.
//
// 3. Auto-Repeat (.RPT) Engine (`OUT PINS.RPT, cnt` and `IN PINS.RPT, cnt`):
//    Holds `pc` on the current instruction while shifting 1 bit per
//    (1 + instr_delay) ticks until `cnt` bits have been transferred (or OSR
//    empties).
//
// 4. Dual-Mode Hardware Wrap (`wrap_bottom` / `wrap_top`):
//    - When `pc == wrap_top` on a single-instruction loop (`wrap_bottom == wrap_top`,
//      e.g. legacy 1-instruction `OUT` loop), exits to `wrap_top + 1` when the
//      OSR finishes its final bit.
//    - When `wrap_bottom < wrap_top` (standard PIO outer program loop), wraps
//      unconditionally from `wrap_top` to `wrap_bottom` in 0 extra cycles.
//
// 5. Master Stall Freeze (`instr_stall`):
//    Freezes `pc`, `delay_counter`, and suppresses `instr_execute_en` when
//    waiting on `WAIT`, blocking FIFO `PULL`/`PUSH`, `IRQ WAIT`, or bit-stuffer.
// =============================================================================

`timescale 1ns/1ps

module pc_control_v3 (
    input  wire        clk,
    input  wire        rst_n,

    // Global execution controls
    input  wire        tick,
    input  wire        seq_start,
    input  wire        instr_stall,      // Freezes execution when asserted

    // Instruction timing & loop bounds
    input  wire [2:0]  instr_delay,      // 3-bit post-instruction delay (0..7)
    input  wire [4:0]  wrap_bottom,
    input  wire [4:0]  wrap_top,

    // Phase 3.8: header consumes one tick, always fetches the next word.
    // Stream holds explicitly rather than synthesizing a fake wrap range.
    input wire literal_header,
    input wire stream_hold,
    // Decoded branch & repeat controls
    input  wire        jmp_en,
    input  wire [2:0]  jmp_cond,
    input  wire [4:0]  jmp_addr,
    input  wire        out_to_pc,
    input  wire [4:0]  osr_pc_target,
    input  wire        mov_to_pc,
    input  wire [4:0]  mov_pc_target,

    input  wire        out_is_rpt,
    input  wire        in_is_rpt,
    input  wire [5:0]  bit_count,        // 1..32 for .RPT instructions

    // Condition status inputs
    input  wire        x_is_zero,
    input  wire        y_is_zero,
    input  wire        x_neq_y,
    input  wire        pin_in_sync,
    input  wire        osr_empty,
    input  wire        osr_shift_en,
    input  wire        autopull_en,
    input  wire [5:0]  osr_bits_left,

    // Counter decrement strobes to scratch_xy
    output wire        x_dec_en,
    output wire        y_dec_en,

    // State outputs
    output reg  [4:0]  pc,
    output reg  [4:0]  next_pc,       // Lookahead instruction-memory address
    output wire        tick_ready,       // High when running, on a tick, with delay_counter == 0
    output wire        instr_execute_en
);

    reg [2:0] delay_counter;
    reg       running;

    // Auto-repeat (.RPT) tracking state
    reg       rpt_active;
    reg [5:0] rpt_remaining;

    assign tick_ready       = running && tick && (delay_counter == 3'd0);
    assign instr_execute_en = tick_ready && !instr_stall;

    // True when the OSR is currently empty OR is shifting out its final bit right now
    wire osr_done_now = osr_empty || (osr_shift_en && (osr_bits_left == 6'd1));

    // -------------------------------------------------------------------------
    // Evaluate the 8 JMP Conditions
    // -------------------------------------------------------------------------
    reg jmp_taken;
    always @(*) begin
        if (!jmp_en) begin
            jmp_taken = 1'b0;
        end else begin
            case (jmp_cond)
                3'b000: jmp_taken = 1'b1;          // ALWAYS
                3'b001: jmp_taken = x_is_zero;     // !X (X == 0)
                3'b010: jmp_taken = !x_is_zero;    // X-- (X != 0, then dec X)
                3'b011: jmp_taken = y_is_zero;     // !Y (Y == 0)
                3'b100: jmp_taken = !y_is_zero;    // Y-- (Y != 0, then dec Y)
                3'b101: jmp_taken = x_neq_y;       // X != Y
                3'b110: jmp_taken = pin_in_sync;   // PIN == 1
                3'b111: jmp_taken = !osr_empty; // Actual valid-data state, even with autopull
            endcase
        end
    end

    assign x_dec_en = jmp_en && (jmp_cond == 3'b010);
    assign y_dec_en = jmp_en && (jmp_cond == 3'b100);

    // -------------------------------------------------------------------------
    // Evaluate Auto-Repeat (.RPT) Continuation
    // -------------------------------------------------------------------------
    wire is_rpt_instr = out_is_rpt || in_is_rpt;
    wire [5:0] effective_rpt_rem = rpt_active ? rpt_remaining : bit_count;

    // Keep repeating on the current PC if `.RPT` has >1 bit left (and for OUT, OSR isn't finishing)
    wire rpt_hold_pc = is_rpt_instr && (effective_rpt_rem > 6'd1) && !(out_is_rpt && !autopull_en && osr_done_now);

    // -------------------------------------------------------------------------
    // Lookahead PC. The same resolved PC feeds both the state register and
    // the registered IMEM. No instruction bubble on branches or wrap.
    // This logic implements the Phase 3.9 PC priority exactly.
    // -------------------------------------------------------------------------
    always @(*) begin
        next_pc = pc;
        if (seq_start && !running)
            next_pc = 5'd0;
        else if (instr_execute_en) begin
            if (literal_header)
                next_pc = pc + 5'd1;
            else if (stream_hold || rpt_hold_pc)
                next_pc = pc;
            else if (out_to_pc)
                next_pc = osr_pc_target;
            else if (mov_to_pc)
                next_pc = mov_pc_target;
            else if (jmp_taken)
                next_pc = jmp_addr;
            else if (pc == wrap_top) begin
                if ((wrap_bottom == wrap_top) && osr_shift_en &&
                    !autopull_en && osr_done_now)
                    next_pc = wrap_top + 5'd1;
                else
                    next_pc = wrap_bottom;
            end else
                next_pc = pc + 5'd1;
        end
    end

    // -------------------------------------------------------------------------
    // Sequential PC, Delay & Repeat State Machine
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pc            <= 5'd0;
            delay_counter <= 3'd0;
            running       <= 1'b0;
            rpt_active    <= 1'b0;
            rpt_remaining <= 6'd0;
        end else begin
            pc <= next_pc;
            if (seq_start && !running) begin
                running       <= 1'b1;
                delay_counter <= 3'd0;
                rpt_active    <= 1'b0;
                rpt_remaining <= 6'd0;
            end else if (running && tick) begin
                if (delay_counter != 3'd0)
                    delay_counter <= delay_counter - 3'd1;
                else if (!instr_stall) begin
                    delay_counter <= instr_delay;

                    if (literal_header || stream_hold) begin
                        rpt_active    <= 1'b0;
                        rpt_remaining <= 6'd0;
                    end else if (rpt_hold_pc) begin
                        rpt_active    <= 1'b1;
                        rpt_remaining <= effective_rpt_rem - 6'd1;
                    end else begin
                        rpt_active    <= 1'b0;
                        rpt_remaining <= 6'd0;
                    end
                end
            end
        end
    end

endmodule
