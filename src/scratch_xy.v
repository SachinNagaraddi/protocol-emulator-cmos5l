// =============================================================================
// scratch_xy.v
//
// Scratch Registers (X, Y), Runtime Accelerator Mode Register (MODE[4:0]),
// and 32-Bit MOV Operator Datapath for the Protocol Emulator Sequencer ASIC.
//
// ARCHITECTURAL HIGHLIGHTS
// ------------------------
// 1. Registered Comparison Flags for High fmax:
//    `x_is_zero`, `y_is_zero`, and `x_neq_y` are computed from `next_x` and
//    `next_y` and registered on `posedge clk`. This keeps 32-bit comparators
//    completely off the Program Counter branch critical path.
//
// 2. 32-Bit Combinational MOV Operator Unit:
//    Supports all 8 MOV sources (PINS, X, Y, NULL, ISR, OSR, CRC, STATUS) and
//    all 4 inline bit-manipulation operators:
//      00 : NONE      (Direct 32-bit copy)
//      01 : INVERT    (~src, e.g. `MOV CRC, ~NULL` -> 32'hFFFFFFFF)
//      10 : REVERSE   (Bit-order reversal: out[i] = src[31-i])
//      11 : BYTE_SWAP (Endianness conversion)
//
// 3. Runtime Hardware Accelerator Control (`MODE[4:0]`):
//    Updated in 1 cycle by `SET MODE, imm5`:
//      MODE[0] : CRC_EN     (1 = auto-accumulate CRC on IN / OUT)
//      MODE[1] : STUFF_EN   (1 = enable 5-bit hardware bit-stuffer)
//      MODE[3:2] : ENCODE   (00 = NRZ, 01 = NRZI, 10 = Manchester)
//      MODE[4] : OPEN_DRAIN (1 = open-drain pad electrical mode)
// =============================================================================

`timescale 1ns/1ps

module scratch_xy (
    input  wire        clk,
    input  wire        rst_n,

    // Execution qualification strobe
    input  wire        instr_execute_en,

    // SET interface
    input  wire        set_to_x,
    input  wire        set_to_y,
    input  wire        set_to_mode,
    input  wire [4:0]  set_imm,

    // OUT to X/Y interface
    input  wire        out_to_x,
    input  wire        out_to_y,
    input  wire [31:0] osr_extracted_field,

    // Loop decrement triggers from pc_control (JMP X-- / JMP Y--)
    input  wire        x_dec_en,
    input  wire        y_dec_en,

    // MOV interface
    input  wire        mov_to_x,
    input  wire        mov_to_y,
    input  wire [1:0]  mov_op,
    input  wire [2:0]  mov_src,

    // MOV source inputs from across the sequencer
    input  wire [31:0] pins_in_padded,
    input  wire [31:0] isr_value,
    input  wire [31:0] osr_value,
    input  wire [31:0] crc_value,
    input  wire [31:0] status_value,

    // Computed MOV output bus (shared with OSR, ISR, CRC, PC, PINS, PINDIRS)
    output reg  [31:0] mov_result,

    // Register state outputs
    output reg  [31:0] reg_x,
    output reg  [31:0] reg_y,
    output reg  [4:0]  reg_mode,

    // Registered zero & inequality flags for high-fmax PC branching
    output reg         x_is_zero,
    output reg         y_is_zero,
    output reg         x_neq_y
);

    // -------------------------------------------------------------------------
    // 1. MOV Source Multiplexer
    // -------------------------------------------------------------------------
    reg [31:0] mov_src_val;

    always @(*) begin
        case (mov_src)
            3'b000: mov_src_val = pins_in_padded;
            3'b001: mov_src_val = reg_x;
            3'b010: mov_src_val = reg_y;
            3'b011: mov_src_val = 32'h0000_0000; // NULL
            3'b100: mov_src_val = isr_value;
            3'b101: mov_src_val = osr_value;
            3'b110: mov_src_val = crc_value;
            3'b111: mov_src_val = status_value;
        endcase
    end

    // -------------------------------------------------------------------------
    // 2. MOV Bit-Manipulation Operator Unit
    // -------------------------------------------------------------------------
    integer b;
    reg [31:0] bit_reversed;

    always @(*) begin
        for (b = 0; b < 32; b = b + 1) begin
            bit_reversed[b] = mov_src_val[31 - b];
        end

        case (mov_op)
            2'b00: mov_result = mov_src_val;                                                        // Direct Copy
            2'b01: mov_result = ~mov_src_val;                                                       // Bitwise Invert
            2'b10: mov_result = bit_reversed;                                                       // 32-Bit Reverse
            2'b11: mov_result = {mov_src_val[7:0], mov_src_val[15:8], mov_src_val[23:16], mov_src_val[31:24]}; // Byte Swap
        endcase
    end

    // -------------------------------------------------------------------------
    // 3. Next-State Logic for X and Y
    // -------------------------------------------------------------------------
    reg [31:0] next_x;
    reg [31:0] next_y;

    always @(*) begin
        next_x = reg_x;
        next_y = reg_y;

        if (instr_execute_en) begin
            // X priority updates
            if (set_to_x) begin
                next_x = {27'd0, set_imm};
            end else if (mov_to_x) begin
                next_x = mov_result;
            end else if (out_to_x) begin
                next_x = osr_extracted_field;
            end else if (x_dec_en && !x_is_zero) begin
                next_x = reg_x - 32'd1;
            end

            // Y priority updates
            if (set_to_y) begin
                next_y = {27'd0, set_imm};
            end else if (mov_to_y) begin
                next_y = mov_result;
            end else if (out_to_y) begin
                next_y = osr_extracted_field;
            end else if (y_dec_en && !y_is_zero) begin
                next_y = reg_y - 32'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4. Sequential Registers & Registered Branch Flags
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_x     <= 32'd0;
            reg_y     <= 32'd0;
            reg_mode  <= 5'd0;
            x_is_zero <= 1'b1;
            y_is_zero <= 1'b1;
            x_neq_y   <= 1'b0;
        end else begin
            reg_x     <= next_x;
            reg_y     <= next_y;
            x_is_zero <= (next_x == 32'd0);
            y_is_zero <= (next_y == 32'd0);
            x_neq_y   <= (next_x != next_y);

            if (instr_execute_en && set_to_mode) begin
                reg_mode <= set_imm;
            end
        end
    end

endmodule
