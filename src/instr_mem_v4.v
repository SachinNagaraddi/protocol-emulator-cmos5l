// Phase 3.10 -- Local writable IMEM with registered lookahead fetch.
//
// By construction the host accesses IMEM only while the engine is stopped.
// Host readback and execution therefore share one address/read-mux tree.
// Instruction storage has no reset: load the complete program before start
// (INIT_FILE is a simulation convenience). Only the output/fault registers
// reset. Program counter addresses remain 5 bits irrespective of bank depth.
// A smaller bank does not alias an invalid PC into another instruction.
`timescale 1ns/1ps
module instr_mem_v4 #(
    parameter integer ADDR_WIDTH = 5, // 1..5; default 32 words
    parameter INIT_FILE = ""
)(
    input wire clk,
    input wire rst_n,
    input wire [4:0] addr, // next_pc, not current pc
    input wire fetch_en,
    output reg [15:0] instr_out,
    output reg addr_fault,
    input wire host_access,
    input wire load_en,
    input wire [ADDR_WIDTH-1:0] load_addr,
    input wire [15:0] load_data,
    output wire [15:0] readback
);
    reg [15:0] mem [0:(1<<ADDR_WIDTH)-1];
    initial if (INIT_FILE != "") $readmemh(INIT_FILE, mem);

    wire [ADDR_WIDTH-1:0] read_address =
        host_access ? load_addr : addr[ADDR_WIDTH-1:0];
    wire [15:0] read_data = mem[read_address];
    wire addr_in_range = (addr >> ADDR_WIDTH) == 0;

    // Same stopped-state host readback semantics as Phase 3.9, but the
    // port is intentionally unavailable while armed or running.
    assign readback = host_access ? read_data : 16'd0;

    always @(posedge clk) begin
        if (host_access && load_en)
            mem[load_addr] <= load_data;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // Reserved SET no-op; fetching PC 0 on start replaces this word
            // before an instruction can be executed.
            instr_out <= 16'h07c0;
            addr_fault <= 1'b0;
        end else if (fetch_en && !host_access) begin
            if (addr_in_range && !addr_fault)
                instr_out <= read_data;
            else begin
                instr_out <= 16'h07c0;
                addr_fault <= 1'b1;
            end
        end
    end
endmodule
