// Phase 3.10: native STREAM recognition; original Phase 3.9 ISA retained.
// =============================================================================
// decoder.v
//
// Complete 16-Bit Instruction Decoder for the Protocol Emulator Sequencer ASIC.
//
// Implements the frozen 8-opcode ISA specification (isa_reference_manual.pdf):
//
//   Bits [15:13] : DELAY[2:0]   (0..7 post-instruction delay ticks)
//   Bits [12:11] : SIDESET[1:0] ({sideset_en, sideset_val})
//   Bits [10:8]  : OPCODE[2:0]  (8 Core Instructions: 000..111)
//   Bits [7:5]   : SUB_OP[2:0]  (Condition, Event, Target, or FIFO Mode)
//   Bits [4:0]   : OPERAND[4:0] (Address, Count/Width, Immediate, or MOV Op+Src)
//
// Strictly combinational logic with explicit default assignments to guarantee
// zero inferred latches during ASIC synthesis.
// =============================================================================

`timescale 1ns/1ps

module decoder_v4 (
    input  wire [15:0] instr,
    input wire stream_instr,

    // Common header fields
    output wire [2:0]  instr_delay,
    output wire        sideset_en,
    output wire        sideset_val,
    output wire [2:0]  opcode,
    output wire [2:0]  sub_op,
    output wire [4:0]  operand,
    output wire [5:0]  bit_count,         // 1..32 (operand == 0 encodes 32)

    // 000: JMP controls
    output reg         jmp_en,
    output wire [2:0]  jmp_cond,
    output wire [4:0]  jmp_addr,

    // 001: WAIT controls
    output reg         wait_en,
    output wire [2:0]  wait_event,
    output wire [4:0]  wait_idx,

    // 010: IN controls
    output reg         in_en,
    output wire [2:0]  in_src,
    output reg         in_is_rpt,
    output reg         isr_shift_en,

    // 011: OUT controls
    output reg         out_en,
    output wire [2:0]  out_dst,
    output reg         out_is_rpt,
    output reg         osr_shift_en,      // 1-bit serial shift (PINS, PINDIRS, PINS.RPT)
    output reg         osr_consume_cnt,   // Multi-bit 1-cycle extract (X, Y, PC, NULL, ISR)
    output reg         out_to_x,
    output reg         out_to_y,
    output reg         out_to_pc,
    output reg         out_to_isr,

    // 100: PUSH / PULL controls
    output reg         pull_en,
    output reg         push_en,
    output wire        fifo_block,
    output wire        fifo_if_thresh,    // ifempty (PULL) or iffull (PUSH)
    output reg         tx_fifo_ren,
    output reg         rx_fifo_wen,
    output reg         osr_load,
    output reg         isr_clear,

    // 101: MOV controls
    output reg         mov_en,
    output wire [2:0]  mov_dst,
    output wire [1:0]  mov_op,
    output wire [2:0]  mov_src,
    output reg         mov_to_x,
    output reg         mov_to_y,
    output reg         mov_to_pc,
    output reg         mov_to_isr,
    output reg         mov_to_osr,
    output reg         mov_to_crc,

    // 110: IRQ controls
    output reg         irq_en,
    output wire [2:0]  irq_mode,
    output wire [4:0]  irq_id,

    // 111: SET controls
    output reg         set_en,
    output wire [2:0]  set_dst,
    output wire [4:0]  set_imm,
    output reg         set_to_x,
    output reg         set_to_y,
    output reg         set_to_mode,

    // Pin & Pin-Direction mux controls
    output reg         pin_write_en,
    output reg  [1:0]  pin_src_sel,       // 00: SET/Imm, 01: OSR bit_out, 10: MOV bit 0
    output reg         pindir_write_en,
    output reg  [1:0]  pindir_src_sel     // 00: SET/Imm, 01: OSR bit_out, 10: MOV bit 0
);

    // -------------------------------------------------------------------------
    // Opcode Definitions
    // -------------------------------------------------------------------------
    localparam [2:0] OP_JMP       = 3'b000;
    localparam [2:0] OP_WAIT      = 3'b001;
    localparam [2:0] OP_IN        = 3'b010;
    localparam [2:0] OP_OUT       = 3'b011;
    localparam [2:0] OP_PUSH_PULL = 3'b100;
    localparam [2:0] OP_MOV       = 3'b101;
    localparam [2:0] OP_IRQ       = 3'b110;
    localparam [2:0] OP_SET       = 3'b111;

    // -------------------------------------------------------------------------
    // Instruction Field Extraction
    // -------------------------------------------------------------------------
    assign instr_delay    = instr[15:13];
    assign sideset_en     = instr[12];
    assign sideset_val    = instr[11];
    assign opcode         = instr[10:8];
    assign sub_op         = instr[7:5];
    assign operand        = instr[4:0];

    // In IN, OUT, and PUSH/PULL, an operand of 5'd0 encodes a full 32-bit count/width
    assign bit_count      = (operand == 5'd0) ? 6'd32 : {1'b0, operand};

    // Sub-field aliases
    assign jmp_cond       = sub_op;
    assign jmp_addr       = operand;

    assign wait_event     = sub_op;
    assign wait_idx       = operand;

    assign in_src         = stream_instr ? 3'd7 : sub_op;
    assign out_dst        = stream_instr ? 3'd7 : sub_op;

    assign fifo_block     = sub_op[0];
    assign fifo_if_thresh = sub_op[1];

    assign mov_dst        = sub_op;
    assign mov_op         = operand[4:3];
    assign mov_src        = operand[2:0];

    assign irq_mode       = sub_op;
    assign irq_id         = operand;

    assign set_dst        = sub_op;
    assign set_imm        = operand;

    // -------------------------------------------------------------------------
    // Combinational Control Decode
    // -------------------------------------------------------------------------
    always @(*) begin
        // Default all control strobes to 0 to prevent latch inference
        jmp_en          = 1'b0;
        wait_en         = 1'b0;

        in_en           = 1'b0;
        in_is_rpt       = 1'b0;
        isr_shift_en    = 1'b0;

        out_en          = 1'b0;
        out_is_rpt      = 1'b0;
        osr_shift_en    = 1'b0;
        osr_consume_cnt = 1'b0;
        out_to_x        = 1'b0;
        out_to_y        = 1'b0;
        out_to_pc       = 1'b0;
        out_to_isr      = 1'b0;

        pull_en         = 1'b0;
        push_en         = 1'b0;
        tx_fifo_ren     = 1'b0;
        rx_fifo_wen     = 1'b0;
        osr_load        = 1'b0;
        isr_clear       = 1'b0;

        mov_en          = 1'b0;
        mov_to_x        = 1'b0;
        mov_to_y        = 1'b0;
        mov_to_pc       = 1'b0;
        mov_to_isr      = 1'b0;
        mov_to_osr      = 1'b0;
        mov_to_crc      = 1'b0;

        irq_en          = 1'b0;

        set_en          = 1'b0;
        set_to_x        = 1'b0;
        set_to_y        = 1'b0;
        set_to_mode     = 1'b0;

        pin_write_en    = 1'b0;
        pin_src_sel     = 2'b00;
        pindir_write_en = 1'b0;
        pindir_src_sel  = 2'b00;

        case (opcode)
            // -----------------------------------------------------------------
            // 000: JMP <cond>, <addr>
            // -----------------------------------------------------------------
            OP_JMP: begin
                jmp_en = 1'b1;
            end

            // -----------------------------------------------------------------
            // 001: WAIT <event>, <idx>
            // -----------------------------------------------------------------
            OP_WAIT: begin
                wait_en = (sub_op <= 3'd4) && ((sub_op == 3'd4) ? (operand < 5'd8) : (operand < 5'd4));
            end

            // -----------------------------------------------------------------
            // 010: IN <src>, <cnt>
            // -----------------------------------------------------------------
            OP_IN: begin
                in_en        = stream_instr || ((sub_op != 3'd0 && sub_op != 3'd6) || operand == 5'd1);
                isr_shift_en = in_en;
                in_is_rpt    = stream_instr || (sub_op == 3'b111);
            end

            // -----------------------------------------------------------------
            // 011: OUT <dst>, <cnt>
            // -----------------------------------------------------------------
            OP_OUT: begin
                out_en = 1'b1;
                if (stream_instr) begin
                    out_is_rpt = 1'b1; osr_shift_en = 1'b1; pin_write_en = 1'b1; pin_src_sel = 2'b01;
                end else case (sub_op)
                    3'b000: begin // OUT PINS, 1
                        osr_shift_en = (operand == 5'd1);
                        pin_write_en = osr_shift_en;
                        pin_src_sel  = 2'b01;
                    end
                    3'b001: begin // OUT PINDIRS, 1
                        osr_shift_en    = (operand == 5'd1);
                        pindir_write_en = osr_shift_en;
                        pindir_src_sel  = 2'b01;
                    end
                    3'b010: begin // OUT X, cnt
                        osr_consume_cnt = 1'b1;
                        out_to_x        = 1'b1;
                    end
                    3'b011: begin // OUT Y, cnt
                        osr_consume_cnt = 1'b1;
                        out_to_y        = 1'b1;
                    end
                    3'b100: begin // OUT PC, cnt (Computed Jump / JMP_INDEXED)
                        osr_consume_cnt = 1'b1;
                        out_to_pc       = 1'b1;
                    end
                    3'b101: begin // OUT NULL, cnt (Discard bits)
                        osr_consume_cnt = 1'b1;
                    end
                    3'b110: begin // OUT ISR, cnt
                        osr_consume_cnt = 1'b1;
                        out_to_isr      = 1'b1;
                    end
                    3'b111: begin // OUT PINS.RPT, cnt (Auto-repeating serial shift)
                        out_is_rpt   = 1'b1;
                        osr_shift_en = 1'b1;
                        pin_write_en = 1'b1;
                        pin_src_sel  = 2'b01;
                    end
                endcase
            end

            // -----------------------------------------------------------------
            // 100: PUSH / PULL
            // -----------------------------------------------------------------
            OP_PUSH_PULL: begin
                if (sub_op == 3'd0 || sub_op == 3'd1 || sub_op == 3'd3) begin
                    // PULL (TX FIFO -> OSR)
                    pull_en     = 1'b1;
                    tx_fifo_ren = 1'b1;
                    osr_load    = 1'b1;
                end else if (sub_op == 3'd4 || sub_op == 3'd5 || sub_op == 3'd7) begin
                    // PUSH (ISR -> RX FIFO)
                    push_en     = 1'b1;
                    rx_fifo_wen = 1'b1;
                    isr_clear   = 1'b1;
                end
            end

            // -----------------------------------------------------------------
            // 101: MOV <dst>, <op> <src>
            // -----------------------------------------------------------------
            OP_MOV: begin
                mov_en = 1'b1;
                case (sub_op)
                    3'b000: begin // MOV PINS, src
                        pin_write_en = 1'b1;
                        pin_src_sel  = 2'b10;
                    end
                    3'b001: mov_to_x   = 1'b1;
                    3'b010: mov_to_y   = 1'b1; // Note: MOV Y, Y is NOP
                    3'b011: mov_to_pc  = 1'b1; // Register JMP_INDEXED
                    3'b100: mov_to_isr = 1'b1;
                    3'b101: mov_to_osr = 1'b1;
                    3'b110: mov_to_crc = 1'b1;
                    3'b111: begin // MOV PINDIRS, src
                        pindir_write_en = 1'b1;
                        pindir_src_sel  = 2'b10;
                    end
                endcase
            end

            // -----------------------------------------------------------------
            // 110: IRQ <mode>, <id>
            // -----------------------------------------------------------------
            OP_IRQ: begin
                irq_en = (sub_op <= 3'd2) && (operand < 5'd8);
            end

            // -----------------------------------------------------------------
            // 111: SET <dst>, <imm5>
            // -----------------------------------------------------------------
            OP_SET: begin
                set_en = (sub_op <= 3'd4);
                case (sub_op)
                    3'b000: begin // SET PINS, imm
                        pin_write_en = (operand <= 5'd1);
                        pin_src_sel  = 2'b00;
                    end
                    3'b001: begin // SET PINDIRS, imm
                        pindir_write_en = (operand <= 5'd1);
                        pindir_src_sel  = 2'b00;
                    end
                    3'b010: set_to_x    = 1'b1;
                    3'b011: set_to_y    = 1'b1;
                    3'b100: set_to_mode = 1'b1;
                    default: begin end
                endcase
            end
        endcase
    end

endmodule
