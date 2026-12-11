// Temporary pin adapter for a SINGLE complete Phase 3.10 engine.
// Not production SPI, SRAM, FIFO, interrupt aggregation or CPU logic.
// All engine input fields remain programmable and outputs observable.
`timescale 1ns/1ps
module tt_um_phase310_trial (
    input wire [7:0] ui_in,
    output reg [7:0] uo_out,
    input wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input wire ena, clk, rst_n
);
    // uio[4]: latch byte address, uio[5]: write byte,
    // uio[6]: issue selected event(s); uio[0:3]: engine GPIO.
    // The external tester holds inputs stable across clk's rising edge.
    reg [4:0] wr_addr;
    reg [7:0] cfg [0:29];
    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_addr <= 0;
            for (i=0;i<30;i=i+1) cfg[i] <= 0;
            cfg[29] <= 8'h02; // TX FIFO empty until explicitly provided.
        end else if (ena) begin
            if (uio_in[4]) wr_addr <= ui_in[4:0];
            else if (uio_in[5] && wr_addr < 30) cfg[wr_addr] <= ui_in;
        end
    end
    wire issue = ena && uio_in[6];
    wire csr_ready, csr_error, imem_ready, restart_ready, desc_ready;
    wire rx_start_ready, frame_busy, frame_fault, result_valid;
    wire [5:0] result_status, rx_valid_bits;
    wire [15:0] csr_data, imem_data, result_bits;
    wire [31:0] result_crc, rx_data;
    wire rx_last, phy_error, config_fault, tx_ren, rx_wen;
    wire [3:0] pads_out, pads_oe;
    wire [7:0] irq;
    wire [4:0] mode;
    wire legacy_gpio, legacy_oe, legacy_side;
    // 16 instructions per engine; optional JTAG operation included.
    sequencer_phase3_10 #(.IMEM_DEPTH(4), .JTAG_TMS_ENABLE(1)) engine (
        .clk(clk), .rst_n(rst_n),
        .csr_valid(issue & cfg[7][0]), .csr_ready(csr_ready), .csr_error(csr_error),
        .csr_address(cfg[0][4:0]), .csr_read_address(cfg[1][4:0]),
        .csr_wdata({cfg[3],cfg[2]}), .csr_rdata(csr_data),
        .imem_valid(issue & cfg[7][1]), .imem_ready(imem_ready),
        .imem_address(cfg[4][3:0]), .imem_wdata({cfg[6],cfg[5]}), .imem_rdata(imem_data),
        .engine_restart(issue & cfg[7][2]), .engine_restart_ready(restart_ready),
        .desc_valid(issue & cfg[7][3]), .desc_ready(desc_ready),
        .desc_length({cfg[9],cfg[8]}), .desc_crc_start({cfg[11],cfg[10]}),
        .desc_crc_end({cfg[13],cfg[12]}), .desc_stuff_end({cfg[15],cfg[14]}),
        .desc_encode_end({cfg[17],cfg[16]}), .desc_append_start({cfg[19],cfg[18]}),
        .rx_start(issue & cfg[7][4]), .rx_start_ready(rx_start_ready),
        .frame_busy(frame_busy), .frame_fault(frame_fault),
        .frame_result_valid(result_valid), .frame_result_ready(ena & cfg[7][5]),
        .frame_result_status(result_status), .frame_result_bits(result_bits),
        .frame_result_crc(result_crc), .rx_fifo_last(rx_last), .rx_fifo_valid_bits(rx_valid_bits),
        .seq_start(issue & cfg[7][6]), .seq_en(ena & cfg[7][7]),
        .wrap_bottom(cfg[20][4:0]), .wrap_top(cfg[21][4:0]),
        .out_pin_idx(cfg[22][1:0]), .in_pin_idx(cfg[22][3:2]),
        .sideset_pin_b0(cfg[22][4]), .sideset_pin_b1(cfg[22][5]),
        .gpio_output_mask(cfg[23][3:0]), .phy_error_clear(issue & cfg[29][0]),
        .phy_error(phy_error), .config_fault(config_fault),
        .tx_fifo_data(cfg[24]), .tx_fifo_data_hi({cfg[27], cfg[26], cfg[25]}),
        .tx_fifo_empty(cfg[29][1]), .tx_fifo_ren(tx_ren),
        .rx_fifo_data(rx_data), .rx_fifo_full(cfg[29][2]), .rx_fifo_wen(rx_wen),
        .gpio_pin_in(uio_in[0]), .gpio_pin(legacy_gpio),
        .gpio_pindir(legacy_oe), .sideset_pin(legacy_side),
        .gpio_pads_in_hi(uio_in[3:1]), .gpio_pads_out(pads_out), .gpio_pads_oe(pads_oe),
        .irq_ext_clear(issue ? cfg[28] : 8'b0), .irq_flags(irq), .mode_flags(mode)
    );
    assign uio_out = {4'b0,pads_out};
    assign uio_oe = {4'b0,(ena ? pads_oe : 4'b0)};
    // Asynchronous byte readback; no result/FIFO payload storage here.
    always @* begin
        case (ui_in[4:0])
            0: uo_out = {result_valid,frame_fault,frame_busy,rx_start_ready,desc_ready,restart_ready,imem_ready,csr_ready};
            1: uo_out = {legacy_side,legacy_oe,legacy_gpio,rx_last,rx_wen,tx_ren,config_fault,phy_error};
            2: uo_out = {2'b0,result_status};
            3: uo_out = {2'b0,rx_valid_bits};
            4: uo_out = csr_data[7:0];
            5: uo_out = csr_data[15:8];
            6: uo_out = imem_data[7:0];
            7: uo_out = imem_data[15:8];
            8: uo_out = result_bits[7:0];
            9: uo_out = result_bits[15:8];
            10: uo_out = result_crc[7:0];
            11: uo_out = result_crc[15:8];
            12: uo_out = result_crc[23:16];
            13: uo_out = result_crc[31:24];
            14: uo_out = rx_data[7:0];
            15: uo_out = rx_data[15:8];
            16: uo_out = rx_data[23:16];
            17: uo_out = rx_data[31:24];
            18: uo_out = irq;
            19: uo_out = {3'b0,mode};
            20: uo_out = {pads_oe,pads_out};
            21: uo_out = {7'b0,csr_error};
            default: uo_out = 0;
        endcase
    end
endmodule
