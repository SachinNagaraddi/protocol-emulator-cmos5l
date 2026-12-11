// Phase 3.10: native STREAM recognition; original Phase 3.9 ISA retained.
// Phase 3.8 -- Instruction-word adapter. SET 101 uses an exclusive literal
// fetch cycle: the next full word is DATA, never decoded as an instruction.
// A single instruction-memory read port is sufficient. Header side-set and
// delay are applied only on successful literal retirement. SET 110/111 remain
// reserved. Dedicated IN/OUT PINS operand zero selects STREAM, never .RPT,32.
// A malformed extension parks the engine until reset and disarms the GPIO.
`timescale 1ns/1ps
module isa_extension_v4 #(parameter integer IMEM_DEPTH=5) (
    input wire clk, rst_n,
    input wire [15:0] raw_word,
    input wire [4:0] pc, wrap_bottom, wrap_top,
    input wire [15:0] stream_length,
    input wire tick_ready, commit,
    output wire [15:0] decode_word,
    output wire literal_header, stream_instr,
    output reg literal_pending,
    output wire config_write,
    output reg [4:0] config_address,
    output wire fault_request,
    output reg fault
);
    reg [4:0] modifiers;
    wire header = !literal_pending && raw_word[10:5] == 6'b111101;
    wire stream_opcode = !literal_pending &&
        (raw_word[10:0] == 11'h200 || raw_word[10:0] == 11'h300);
    // Never let a two-word instruction cross the physical ROM boundary or
    // split a hardware wrap pair. A literal may be the inclusive wrap top.
    wire bad_header = header && (pc==((5'd1 << IMEM_DEPTH)-5'd1) || pc==wrap_top ||
                                  (pc+5'd1)==wrap_bottom || raw_word[4]);
    wire bad_literal = literal_pending &&
        ((config_address==5'd12 && raw_word[15]) ||
         (config_address==5'd13 && |raw_word[15:10]) ||
         (config_address==5'd14 && raw_word==0));
    assign fault_request = bad_header || bad_literal ||
                           (stream_opcode && stream_length==0);
    assign literal_header = header && !fault_request && !fault;
    assign stream_instr = stream_opcode && !fault_request && !fault;
    assign config_write = literal_pending && commit && !fault && !fault_request;
    // 07C0 is a reserved legacy SET no-op. Header disables modifiers; on
    // literal consumption the saved modifiers belong to the original SET.
    assign decode_word = (fault || fault_request) ? 16'h07c0 :
        literal_pending ? {modifiers,11'h7c0} :
        header ? 16'h07c0 :
        raw_word;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            literal_pending <= 0; config_address <= 0;
            modifiers <= 0; fault <= 0;
        end else begin
            if (tick_ready && fault_request) fault <= 1;
            if (commit && !fault && !fault_request) begin
                if (literal_pending)
                    literal_pending <= 0;
                else if (literal_header) begin
                    literal_pending <= 1;
                    config_address <= raw_word[4:0];
                    modifiers <= raw_word[15:11];
                end
            end
        end
    end
endmodule
