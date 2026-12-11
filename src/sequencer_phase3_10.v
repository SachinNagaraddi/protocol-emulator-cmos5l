// =============================================================================
// sequencer_phase3_10.v
//
// Phase 3.10 optimized single-engine candidate; Phase 3.9 remains immutable.
// Original Phase 3.8 top and ISA remain unchanged.
// Phase 3.6 top remains frozen for historical regression.
//
// Integrates:
//   1. `instr_mem_v3` : 32 x 16-bit writable instruction memory
//   2. `decoder`      : Full 16-bit, 8-opcode ISA combinational decoder
//   3. `scratch_xy`   : 32-bit X/Y counters, registered branch flags, MODE[4:0],
//                       and 32-bit MOV operator unit (Copy, ~Invert, Reverse, Swap)
//   4. `pc_control`   : Program counter, 3-bit post-instruction delay, all 8 JMP
//                       conditions, computed jumps (OUT PC / MOV PC), .RPT engine,
//                       stall freeze, and zero-overhead wrap loop
//   5. `osr`          : 32-bit Output Shift Register (PISO) with Autopull
//   6. `isr`          : 32-bit Input Shift Register (SIPO) with Autopush
//   7. `clk_divider`  : 16.16 Fractional-NCO clock-enable generator
//   8. `gpio_pad_mux` : 4-Pin Bidirectional GPIO Matrix, Open-Drain controller,
//                       Concurrent Side-Set router, 2-FF input synchronizers,
//                       and per-pin rising/falling edge detectors
//   9. crc_engine / phy_accel : Programmable CRC, bit stuffing and line coding
// Phase 2.2B is retained in sequencer_top.v for its immutable regression suite.
// This top reuses all original datapath/control modules and adds the wire engine.
// =============================================================================

`timescale 1ns/1ps

module sequencer_phase3_10 #(
    parameter OSR_WIDTH    = 32,
    parameter IMEM_DEPTH   = 5,
    parameter NUM_PINS     = 4,
    parameter INIT_FILE    = "",
    parameter JTAG_TMS_ENABLE = 0
)(
    input  wire                     clk,
    input  wire                     rst_n,

    // Synchronous internal CSR / frame transaction interfaces. These are
    // NOT a physical host bus or FIFO storage. Producer holds valid and data
    // until ready. All signals use clk. Engine restart requires seq_en=0.
    input wire csr_valid,
    output wire csr_ready, csr_error,
    input wire [4:0] csr_address, csr_read_address,
    input wire [15:0] csr_wdata,
    output wire [15:0] csr_rdata,
    input wire imem_valid,
    output wire imem_ready,
    input wire [IMEM_DEPTH-1:0] imem_address,
    input wire [15:0] imem_wdata,
    output wire [15:0] imem_rdata,
    input wire engine_restart,
    output wire engine_restart_ready,
    input wire desc_valid,
    output wire desc_ready,
    input wire [15:0] desc_length, desc_crc_start, desc_crc_end,
    input wire [15:0] desc_stuff_end, desc_encode_end, desc_append_start,
    input wire rx_start,
    output wire rx_start_ready,
    output wire frame_busy, frame_fault,
    output wire frame_result_valid,
    input wire frame_result_ready,
    output wire [5:0] frame_result_status,
    output wire [15:0] frame_result_bits,
    output wire [31:0] frame_result_crc,
    output wire rx_fifo_last,
    output wire [5:0] rx_fifo_valid_bits,

    // Host CPU configuration
    input  wire                     seq_start,
    input  wire                     seq_en,         // Enable signal for the clock divider
    input  wire [4:0]               wrap_bottom,    // Loop bottom address
    input  wire [4:0]               wrap_top,       // Loop top address

    // Phase 2 Datapath & Pin Mapping Configuration
    input  wire [1:0]               out_pin_idx,    // Pin index driven by OUT/SET/MOV (default Pin 0)
    input  wire [1:0]               in_pin_idx,     // Pin index sampled by IN/JMP PIN (default Pin 0)
    input  wire                     sideset_pin_b0, // Default sideset_pin_idx = 2'b01 (Pin 1)
    input  wire                     sideset_pin_b1,
    // Explicit ownership/arm mask; configure before enabling.
    input  wire [NUM_PINS-1:0]      gpio_output_mask,

    // Board routing / ownership remain external safety constraints. All
    // protocol-specific timing, FIFO and accelerator configuration uses CSRs or firmware.
    input wire phy_error_clear,
    output wire phy_error,
    output wire config_fault,

    // TX FIFO interface (8-bit legacy port + optional upper 24 bits for 32-bit words)
    input  wire [7:0]               tx_fifo_data,
    input  wire [23:0]              tx_fifo_data_hi,
    input  wire                     tx_fifo_empty,
    output wire                     tx_fifo_ren,

    // RX FIFO interface
    output wire [31:0]              rx_fifo_data,
    input  wire                     rx_fifo_full,
    output wire                     rx_fifo_wen,

    // Single-Pin Legacy I/O Ports (mapped to Pin 0 and Pin 1 of the GPIO Matrix)
    input  wire                     gpio_pin_in,    // External input pin 0 (defaults to idle HIGH)
    output wire                     gpio_pin,       // Primary output pin 0 (PINS)
    output wire                     gpio_pindir,    // Primary pin 0 Output Enable (PINDIRS: 1=Out, 0=In)
    output wire                     sideset_pin,    // Secondary clock/control pin 1 (SIDESET)

    // Multi-Pin Pad Vector Ports (Pins [3:1] input; full [3:0] output & OE vectors)
    input  wire [NUM_PINS-1:1]      gpio_pads_in_hi,
    output wire [NUM_PINS-1:0]      gpio_pads_out,
    output wire [NUM_PINS-1:0]      gpio_pads_oe,

    // IRQ & Status interface
    input  wire [7:0]               irq_ext_clear,  // Host/partner clear mask for IRQ flags
    output reg  [7:0]               irq_flags,      // Active IRQ flags (0..7)
    output wire [4:0]               mode_flags      // Active runtime MODE[4:0] flags
);

    // -------------------------------------------------------------------------
    // 1. Instruction Fetch & Decoding Wires
    // -------------------------------------------------------------------------
    wire [15:0] instr, raw_instr;
    wire literal_header, literal_pending, stream_instr, config_write, fault_request;
    wire [4:0] config_address;
    wire [15:0] stream_length, stream_crc_start, stream_crc_end, stream_stuff_end;
    wire [15:0] stream_encode_end, stream_append_start;
    wire [31:0] crc_poly, stream_crc_xor, crc_residue;
    wire [14:0] phy_config;
    wire [9:0] link_config;
    wire [15:0] clk_div_int, clk_div_frac;
    wire [15:0] cfg_length, cfg_crc_start, cfg_crc_end, cfg_stuff_end, cfg_encode_end, cfg_append_start;
    wire [15:0] frame_length, frame_crc_start, frame_crc_end, frame_stuff_end, frame_encode_end, frame_append_start;
    wire [15:0] frame_gap, frame_tx_unloaded;
    wire [31:0] frame_seed;
    wire [3:0] frame_control;
    wire [9:0] wrap_config, route_config;
    wire [4:0] effective_wrap_bottom = frame_control[2] ? wrap_config[4:0] : wrap_bottom;
    wire [4:0] effective_wrap_top = frame_control[2] ? wrap_config[9:5] : wrap_top;
    wire [1:0] effective_out_idx = frame_control[2] ? route_config[1:0] : out_pin_idx;
    wire [1:0] effective_in_idx = frame_control[2] ? route_config[3:2] : in_pin_idx;
    wire [NUM_PINS-1:0] effective_mask = frame_control[2] ? (gpio_output_mask & route_config[9:6]) : gpio_output_mask;
    wire descriptor_mode = frame_control[0];
    wire frame_active, frame_accept, frame_wait_rx, frame_abort, result_pending;
    wire frame_last, frame_tx_prime, frame_tx_reload;
    wire [5:0] frame_load_bits;
    reg run_armed, restart_pulse;
    wire local_rst_n = rst_n && !restart_pulse;
    wire effective_en = seq_en && !frame_fault && !restart_pulse;
    assign engine_restart_ready = !seq_en && !frame_active && !result_pending && !frame_result_valid && !restart_pulse;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin run_armed<=0; restart_pulse<=0; end
        else begin
            restart_pulse<=engine_restart && engine_restart_ready;
            if (engine_restart && engine_restart_ready) run_armed<=0;
            else if (seq_start && effective_en) run_armed<=1;
        end
    end
    assign csr_ready = rst_n && !run_armed && !seq_en && !restart_pulse && !engine_restart;
    assign imem_ready=csr_ready;
    wire csr_invalid = csr_address>21 ||
                       (csr_address==12 && csr_wdata[15]) ||
                       (csr_address==13 && |csr_wdata[15:10]) ||
                       (csr_address==14 && csr_wdata==0) ||
                       (csr_address==16 && (|csr_wdata[15:4] || (csr_wdata[3] && !csr_wdata[0]))) ||
                       (csr_address==20 && (|csr_wdata[15:10] || csr_wdata[4:0]>csr_wdata[9:5] || (csr_wdata[9:5] >> IMEM_DEPTH)!=0)) ||
                       (csr_address==21 && |csr_wdata[15:10]);
    assign csr_error = csr_valid && csr_ready && csr_invalid;
    wire csr_write = csr_valid && csr_ready && !csr_invalid;
    assign stream_length = descriptor_mode ? frame_length : cfg_length;
    assign stream_crc_start = descriptor_mode ? frame_crc_start : cfg_crc_start;
    assign stream_crc_end = descriptor_mode ? frame_crc_end : cfg_crc_end;
    assign stream_stuff_end = descriptor_mode ? frame_stuff_end : cfg_stuff_end;
    assign stream_encode_end = descriptor_mode ? frame_encode_end : cfg_encode_end;
    assign stream_append_start = descriptor_mode ? frame_append_start : cfg_append_start;
    assign frame_busy = frame_active || result_pending;
    wire [5:0] crc_width = phy_config[5:0];
    wire crc_reflected = phy_config[6];
    wire [3:0] stuff_limit = phy_config[10:7];
    wire stuff_ones_only = phy_config[11];
    wire nrzi_on_one = phy_config[12];
    wire manchester_invert = phy_config[13];
    wire stream_append_en = phy_config[14];
    wire shift_dir = link_config[0];
    wire autopull_en = link_config[1];
    wire autopush_en = link_config[2];
    wire [5:0] auto_thresh = link_config[8:3];
    wire output_arm = link_config[9];
    wire [4:0] pc, next_pc;
    wire imem_addr_fault, extension_fault;
    assign config_fault = imem_addr_fault || extension_fault;
    // Capture the stream direction and delay only at descriptor acceptance.
    // Configuration writes are prohibited while armed; the other live
    // configuration fields are already stable during a frame.
    reg active_frame_tx;
    reg [2:0] active_frame_delay;
    wire active_frame, stream_selected, stream_tx, stream_rx;
    wire [2:0] execution_delay;

    wire [2:0]  instr_delay;
    wire        sideset_en;
    wire        sideset_val;
    wire [2:0]  opcode;
    wire [2:0]  sub_op;
    wire [4:0]  operand;
    wire [5:0]  bit_count;

    wire        dec_jmp_en;
    wire [2:0]  dec_jmp_cond;
    wire [4:0]  dec_jmp_addr;

    wire        dec_wait_en;
    wire [2:0]  dec_wait_event;
    wire [4:0]  dec_wait_idx;

    wire        dec_in_en;
    wire [2:0]  dec_in_src;
    wire        dec_in_is_rpt;
    wire        dec_isr_shift_en;

    wire        dec_out_en;
    wire [2:0]  dec_out_dst;
    wire        dec_out_is_rpt;
    wire        dec_osr_shift_en;
    wire        dec_osr_consume_cnt;
    wire        dec_out_to_x;
    wire        dec_out_to_y;
    wire        dec_out_to_pc;
    wire        dec_out_to_isr;

    wire        dec_pull_en;
    wire        dec_push_en;
    wire        dec_fifo_block;
    wire        dec_fifo_if_thresh;
    wire        dec_tx_fifo_ren;
    wire        dec_rx_fifo_wen;
    wire        dec_osr_load;
    wire        dec_isr_clear;

    wire        dec_mov_en;
    wire [2:0]  dec_mov_dst;
    wire [1:0]  dec_mov_op;
    wire [2:0]  dec_mov_src;
    wire        dec_mov_to_x;
    wire        dec_mov_to_y;
    wire        dec_mov_to_pc;
    wire        dec_mov_to_isr;
    wire        dec_mov_to_osr;
    wire        dec_mov_to_crc;

    wire        dec_irq_en;
    wire [2:0]  dec_irq_mode;
    wire [4:0]  dec_irq_id;

    wire        dec_set_en;
    wire [2:0]  dec_set_dst;
    wire [4:0]  dec_set_imm;
    wire        dec_set_to_x;
    wire        dec_set_to_y;
    wire        dec_set_to_mode;

    wire        dec_pin_write_en;
    wire [1:0]  dec_pin_src_sel;
    wire        dec_pindir_write_en;
    wire [1:0]  dec_pindir_src_sel;

    assign active_frame = descriptor_mode && frame_active;
    assign stream_selected = active_frame || stream_instr;
    assign stream_tx = active_frame ? active_frame_tx : dec_out_is_rpt;
    assign stream_rx = active_frame ? !active_frame_tx : dec_in_is_rpt;
    assign execution_delay = active_frame ? active_frame_delay : instr_delay;
    always @(posedge clk or negedge local_rst_n) begin
        if (!local_rst_n) begin
            active_frame_tx <= 1'b0;
            active_frame_delay <= 3'd0;
        end else if (frame_accept) begin
            active_frame_tx <= dec_out_is_rpt;
            active_frame_delay <= instr_delay;
        end
    end

    // Timing & Execution qualification
    wire        tick;
    wire        instr_execute_en;
    wire        instr_stall;

    // Datapath buses
    wire [31:0] reg_x;
    wire [31:0] reg_y;
    wire [4:0]  reg_mode;
    wire        x_is_zero;
    wire        y_is_zero;
    wire        x_neq_y;
    wire        x_dec_en;
    wire        y_dec_en;
    wire [31:0] mov_result;

    // OSR & ISR wires
    wire        osr_bit_out;
    wire        osr_empty;
    wire [5:0]  osr_bits_left;
    wire [31:0] osr_value;

    wire [5:0]  isr_bits_pushed;
    wire        isr_full;
    wire [31:0] isr_value;
    wire [31:0] isr_next_value;

    // GPIO Matrix wires
    wire                  in_pin_sync;
    wire [NUM_PINS-1:0]   pins_in_sync;
    wire                  wait_pin_met;

    // CRC remains accessible through existing MOV and STATUS instructions.
    wire [31:0] crc_reg;
    wire        crc_match_ok;
    wire [31:0] status_word  = {31'd0, ~crc_match_ok};

    assign mode_flags = reg_mode;

    // Effective Autopull / Autopush threshold (0 -> 32 bits)
    wire [5:0] eff_auto_thresh = (auto_thresh == 6'd0 || auto_thresh > 6'd32) ? 6'd32 : auto_thresh;

    // -------------------------------------------------------------------------
    // 2. Autopull, Autopush & Master Stall Evaluation
    // -------------------------------------------------------------------------
    wire wait_met = (dec_wait_event == 3'b100) ? irq_flags[dec_wait_idx[2:0]] : wait_pin_met;

    // Autopull has two cases when autopull_en == 1:
    //  1. Initial prime (`autopull_prime`): OSR is already empty when OUT is reached.
    //     We stall the OUT bit-shift for 1 cycle while loading the first FIFO word into OSR.
    //  2. Zero-cycle reload (`autopull_reload`): OSR is shifting its final bit (`osr_bits_left == 1`).
    //     The current 8th/Nth bit goes out to the pin on this clock edge while OSR simultaneously
    //     reloads the next word from the TX FIFO in 0 extra cycles!
    wire running_tick_ready;
    // Literal header/data use the same instruction memory read port.
    isa_extension_v4 #(.IMEM_DEPTH(IMEM_DEPTH)) u_extension (
        .clk(clk), .rst_n(local_rst_n), .raw_word(raw_instr), .pc(pc),
        .wrap_bottom(effective_wrap_bottom), .wrap_top(effective_wrap_top), .stream_length(descriptor_mode ? 16'd1 : stream_length),
        .tick_ready(running_tick_ready), .commit(instr_execute_en),
        .decode_word(instr), .literal_header(literal_header), .stream_instr(stream_instr),
        .literal_pending(literal_pending), .config_write(config_write),
        .config_address(config_address), .fault_request(fault_request), .fault(extension_fault)
    );
    frame_config_v3 u_config (
        .clk(clk), .rst_n(rst_n), .write_en(config_write || csr_write),
        .address(csr_write ? csr_address : config_address),
        .data(csr_write ? csr_wdata : raw_instr), .read_address(csr_read_address),
        .read_data(csr_rdata), .length(cfg_length), .crc_start(cfg_crc_start), .crc_end(cfg_crc_end),
        .stuff_end(cfg_stuff_end), .encode_end(cfg_encode_end), .append_start(cfg_append_start),
        .crc_poly(crc_poly), .crc_xor(stream_crc_xor), .crc_residue(crc_residue),
        .phy_config(phy_config), .link_config(link_config), .div_int(clk_div_int), .div_frac(clk_div_frac),
        .frame_seed(frame_seed), .gap_ticks(frame_gap), .frame_control(frame_control),
        .wrap_config(wrap_config), .route_config(route_config)
    );
    wire stream_active, stream_hold, stream_crc_window, stream_stuff_window;
    wire stream_encode_window, stream_append, stream_append_bit;
    wire legacy_hold, legacy_crc_window, legacy_stuff_window, legacy_encode_window, legacy_append;
    wire cached_crc_window, cached_stuff_window, cached_encode_window, cached_append, cached_last;
    // The active descriptor owns registered timing flags. Firmware-owned
    // streams keep their original combinational window semantics.
    assign stream_hold = active_frame ? !cached_last : legacy_hold;
    assign stream_crc_window = active_frame ? cached_crc_window : legacy_crc_window;
    assign stream_stuff_window = active_frame ? cached_stuff_window : legacy_stuff_window;
    assign stream_encode_window = active_frame ? cached_encode_window : legacy_encode_window;
    assign stream_append = active_frame ? cached_append : legacy_append;
    wire [15:0] stream_index;
    frame_stream_v4 u_stream (
        .clk(clk), .rst_n(local_rst_n), .enable(!descriptor_mode || frame_active), .repeat_instr(stream_selected),
        .tx_instr(stream_tx), .commit(instr_execute_en),
        .length(stream_length), .crc_start(stream_crc_start), .crc_end(stream_crc_end),
        .stuff_end(stream_stuff_end), .encode_end(stream_encode_end),
        .append_en(stream_append_en), .append_start(stream_append_start),
        .crc_width(crc_width), .shift_dir(shift_dir), .crc_value(crc_reg),
        .crc_xor(stream_crc_xor), .active(stream_active), .hold_pc(legacy_hold),
        .crc_window(legacy_crc_window), .stuff_window(legacy_stuff_window),
        .encode_window(legacy_encode_window), .append(legacy_append), .append_bit(stream_append_bit),
        .index(stream_index)
    );
    // During hardware CRC insertion the OSR is held. If the preceding word
    // ended exactly at the CRC boundary, normal zero-cycle autopull has
    // already prefetched its successor for transparent post-CRC streaming.
    wire serial_osr_shift = (active_frame ? active_frame_tx : dec_osr_shift_en) && !stream_append;
    wire osr_finishing_now  = serial_osr_shift && (osr_bits_left == 6'd1);
    // In descriptor mode the final load is shortened to the actual source
    // bit count. No padding or next-frame data may leak across the boundary.
    wire frame_stream_wait = descriptor_mode && stream_selected && (!frame_active || frame_wait_rx);
    assign frame_load_bits = frame_tx_unloaded < {10'd0,eff_auto_thresh}
                           ? frame_tx_unloaded[5:0] : eff_auto_thresh;
    wire descriptor_tx = active_frame && active_frame_tx;
    // Prime as soon as a word is available (including during FCS insertion).
    // Reload the next word on the edge consuming a word's final bit.
    assign frame_tx_prime = descriptor_tx && effective_en && osr_empty && frame_tx_unloaded!=0 &&
                            !tx_fifo_empty && !frame_abort;
    assign frame_tx_reload = descriptor_tx && effective_en && osr_finishing_now && frame_tx_unloaded!=0 &&
                             !tx_fifo_empty && instr_execute_en;
    wire ordinary_fifo = !descriptor_mode || !stream_selected;
    wire autopull_prime = ordinary_fifo ? (autopull_en && serial_osr_shift && osr_empty && !tx_fifo_empty && running_tick_ready)
                                       : frame_tx_prime;
    wire autopull_reload = ordinary_fifo ? (autopull_en && osr_finishing_now && !tx_fifo_empty && instr_execute_en)
                                        : frame_tx_reload;
    wire autopull_stall = (autopull_en || (stream_active && stream_tx)) && serial_osr_shift && osr_empty;
    // RX words are committed only when the full threshold or the final
    // logical bit is reached; never emit a redundant empty flush word.
    wire isr_serial_in = active_frame ? !active_frame_tx : ((dec_in_src == 3'b000 || dec_in_src == 3'b111) && dec_in_en);
    assign frame_last = active_frame ? cached_last : (stream_active && !legacy_hold);
    wire isr_reaching_thr = isr_serial_in && (((isr_bits_pushed + 6'd1) >= eff_auto_thresh) ||
                            (descriptor_mode && frame_active && frame_last));
    wire autopush_fire = autopush_en && isr_reaching_thr && !rx_fifo_full;
    wire autopush_stall = autopush_en && isr_reaching_thr && rx_fifo_full;

    wire wait_stall = dec_wait_en && !wait_met;
    wire pull_stall = dec_pull_en && dec_fifo_block && tx_fifo_empty && (!dec_fifo_if_thresh || osr_empty);
    wire push_eligible = dec_push_en && (!dec_fifo_if_thresh || (isr_bits_pushed >= bit_count));
    wire push_stall = push_eligible && dec_fifo_block && rx_fifo_full;
    // IRQ WAIT is issued once, and retires only after external acknowledgement.
    reg irq_wait_pending;
    reg [2:0] irq_wait_id;
    wire irq_wait_instr = dec_irq_en && (dec_irq_mode == 3'b001);
    wire irq_wait_issue = irq_wait_instr && !irq_wait_pending && running_tick_ready;
    wire irq_stall = irq_wait_instr && (!irq_wait_pending || irq_flags[irq_wait_id]);

    // Active descriptor streams do not execute generic WAIT/PUSH/PULL/IRQ.
    // Retain the common no-starvation and PHY retirement conditions.
    wire generic_stall = fault_request || wait_stall || pull_stall || push_stall || irq_stall;
    wire base_stall = frame_stream_wait || frame_abort || frame_fault || config_fault ||
                      (!active_frame && generic_stall) || autopull_stall || autopush_stall;

    // Only valid wire data instructions enter the accelerators. OUT PINDIRS,
    // SET/MOV PINS, parallel shifts, WAIT/JMP and side-set remain raw operations.
    wire phy_tx_req = (active_frame ? active_frame_tx : (dec_osr_shift_en && dec_pin_write_en)) && (!osr_empty || stream_append);
    wire phy_tx_bit = stream_append ? stream_append_bit : osr_bit_out;
    wire phy_rx_req = isr_serial_in;
    wire phy_commit, phy_tx_write, phy_tx_level, phy_rx_bit;

    // Fixed-size protocols can reuse the CSR descriptor indefinitely. TX
    // launches on available FIFO data; RX arms for its hardware start event.
    // Variable-length protocols instead dequeue one descriptor per frame.
    wire fixed_frame = frame_control[3];
    wire lifecycle_ready;
    assign desc_ready = lifecycle_ready && !fixed_frame;
    // Instantiate Phase 4 Three-Stage Lifecycle Controller
    wire osr_init_pulse, isr_init_pulse, crc_init_pulse, phy_init_pulse;

    frame_lifecycle_v5 u_lifecycle (
        .clk                  (clk),
        .rst_n                (rst_n),
        .enabled              (enabled),
        .running              (running),
        .tick                 (tick),
        .at_stream            (at_stream),
        .tx                   (stream_is_tx),
        .fixed_frame          (frame_control[3]),
        .crc_on               (mode_reg[0]),
        .append_en            (phy_config[14]),
        .autopull             (autopull_en),
        .autopush             (autopush_en),
        .crc_width            (phy_config[5:0]),
        .gap_ticks            (gap_ticks),
        .rx_gate              (frame_control[1]),
        .rx_start             (rx_start_trigger),

        // Fixed CSR inputs (from frame_config_v3)
        .cfg_length           (cfg_length),
        .cfg_crc_start        (cfg_crc_start),
        .cfg_crc_end          (cfg_crc_end),
        .cfg_stuff_end        (cfg_stuff_end),
        .cfg_encode_end       (cfg_encode_end),
        .cfg_append_start     (cfg_append_start),

        // Dynamic descriptor inputs
        .ext_desc_valid       (desc_valid),
        .ext_desc_ready       (desc_ready),
        .ext_desc_length      (desc_length),
        .ext_desc_crc_start   (desc_crc_start),
        .ext_desc_crc_end     (desc_crc_end),
        .ext_desc_stuff_end   (desc_stuff_end),
        .ext_desc_encode_end  (desc_encode_end),
        .ext_desc_append_start(desc_append_start),

        // Active frame outputs
        .length               (active_length),
        .crc_start            (active_crc_start),
        .crc_end              (active_crc_end),
        .stuff_end            (active_stuff_end),
        .encode_end           (active_encode_end),
        .append_start         (active_append_start),
        .active               (frame_active),
        .accept               (frame_accept),
        .rx_start_ready       (rx_start_ready),
        .wait_rx              (wait_rx),

        // Localized datapath initialization strobes
        .osr_init_pulse       (osr_init_pulse),
        .isr_init_pulse       (isr_init_pulse),
        .crc_init_pulse       (crc_init_pulse),
        .phy_init_pulse       (phy_init_pulse),

        // Stream execution & status
        .tx_unloaded          (tx_unloaded),
        .load_word            (autopull_load_word),
        .load_bits            (autopull_load_bits),
        .symbol_attempt       (phy_symbol_attempt),
        .logical_commit       (logical_commit),
        .last_bit             (frame_last),
        .stream_index         (stream_index),
        .tx_starve            (tx_starve),
        .rx_overflow          (rx_overflow),
        .crc_value            (crc_value),
        .crc_match            (crc_match_ok),
        .phy_error            (phy_error_flag),
        .abort_now            (abort_now),
        .fault                (lifecycle_fault),
        .result_valid         (result_valid),
        .result_pending       (result_pending),
        .result_ready         (result_ready),
        .result_status        (result_status),
        .result_bits          (result_bits),
        .result_crc           (result_crc),
        .frame_crc_window     (frame_crc_window),
        .frame_stuff_window   (frame_stuff_window),
        .frame_encode_window  (frame_encode_window),
        .frame_append         (frame_append),
        .frame_last           (frame_last)
    );

    // Connect localized pulses to datapath modules instead of raw frame_accept:
    //   osr_v4:     .clear_en (osr_clear_instr || osr_init_pulse)
    //   isr_v4:     .clear_en (isr_clear_instr || isr_init_pulse)
    //   crc_engine: .seed_en  (crc_seed_instr  || crc_init_pulse)
    //   phy_accel:  .reset_history (phy_reset_instr || phy_init_pulse)

    assign instr_stall = base_stall || !phy_commit;

    phy_accel u_phy (
        .clk(clk), .rst_n(local_rst_n),
        .tick_ready(running_tick_ready),
        .attempt(running_tick_ready && !base_stall),
        .tx_req(phy_tx_req), .rx_req(phy_rx_req),
        .tx_bit(phy_tx_bit), .rx_pin(in_pin_sync),
        .delay_ticks(execution_delay), .stuff_en(reg_mode[1] && stream_stuff_window),
        .stuff_limit(stuff_limit), .stuff_ones_only(stuff_ones_only),
        .encoding(stream_encode_window ? reg_mode[3:2] : 2'b00), .nrzi_on_one(nrzi_on_one),
        .manchester_invert(manchester_invert),
        .reset_stuff(frame_accept || (instr_execute_en && dec_set_to_mode && (dec_set_imm[1] != reg_mode[1]))),
        .reset_encoding(frame_accept || (instr_execute_en && dec_set_to_mode && (dec_set_imm[3:2] != reg_mode[3:2]))),
        .error_clear((phy_error_clear && (!descriptor_mode || !frame_active)) || frame_accept), .commit_ready(phy_commit),
        .tx_write(phy_tx_write), .tx_level(phy_tx_level),
        .rx_bit(phy_rx_bit), .error_sticky(phy_error)
    );

    // One CRC step per committed logical bit, never on physical overhead.
    // A single accumulator intentionally serves the current instruction stream.
    crc_engine u_crc (
        .clk(clk), .rst_n(local_rst_n), .polynomial(crc_poly),
        .width(crc_width), .reflected(crc_reflected), .residue(crc_residue),
        .seed_en(frame_accept || (instr_execute_en && dec_mov_to_crc)), .seed(frame_accept ? frame_seed : mov_result),
        .step_en(instr_execute_en && reg_mode[0] && (phy_tx_req || phy_rx_req) && stream_crc_window && !stream_append),
        .bit_in(phy_tx_req ? phy_tx_bit : phy_rx_bit),
        .value(crc_reg), .match_ok(crc_match_ok)
    );

    // -------------------------------------------------------------------------
    // 3. Instruction Memory
    // -------------------------------------------------------------------------
    instr_mem_v4 #(
        .ADDR_WIDTH (IMEM_DEPTH),
        .INIT_FILE  (INIT_FILE)
    ) u_imem (
        .clk        (clk),
        .rst_n      (local_rst_n),
        .addr       (next_pc),
        .host_access(imem_ready),
        .fetch_en   ((next_pc != pc) || (seq_start && effective_en && !run_armed)),
        .addr_fault (imem_addr_fault),
        .instr_out  (raw_instr),
        .load_en(imem_valid && imem_ready), .load_addr(imem_address),
        .load_data(imem_wdata), .readback(imem_rdata)
    );

    // -------------------------------------------------------------------------
    // 4. Complete 16-Bit Instruction Decoder
    // -------------------------------------------------------------------------
    decoder_v4 u_dec (
        .instr           (instr),
        .stream_instr(stream_instr),

        .instr_delay     (instr_delay),
        .sideset_en      (sideset_en),
        .sideset_val     (sideset_val),
        .opcode          (opcode),
        .sub_op          (sub_op),
        .operand         (operand),
        .bit_count       (bit_count),

        .jmp_en          (dec_jmp_en),
        .jmp_cond        (dec_jmp_cond),
        .jmp_addr        (dec_jmp_addr),

        .wait_en         (dec_wait_en),
        .wait_event      (dec_wait_event),
        .wait_idx        (dec_wait_idx),

        .in_en           (dec_in_en),
        .in_src          (dec_in_src),
        .in_is_rpt       (dec_in_is_rpt),
        .isr_shift_en    (dec_isr_shift_en),

        .out_en          (dec_out_en),
        .out_dst         (dec_out_dst),
        .out_is_rpt      (dec_out_is_rpt),
        .osr_shift_en    (dec_osr_shift_en),
        .osr_consume_cnt (dec_osr_consume_cnt),
        .out_to_x        (dec_out_to_x),
        .out_to_y        (dec_out_to_y),
        .out_to_pc       (dec_out_to_pc),
        .out_to_isr      (dec_out_to_isr),

        .pull_en         (dec_pull_en),
        .push_en         (dec_push_en),
        .fifo_block      (dec_fifo_block),
        .fifo_if_thresh  (dec_fifo_if_thresh),
        .tx_fifo_ren     (dec_tx_fifo_ren),
        .rx_fifo_wen     (dec_rx_fifo_wen),
        .osr_load        (dec_osr_load),
        .isr_clear       (dec_isr_clear),

        .mov_en          (dec_mov_en),
        .mov_dst         (dec_mov_dst),
        .mov_op          (dec_mov_op),
        .mov_src         (dec_mov_src),
        .mov_to_x        (dec_mov_to_x),
        .mov_to_y        (dec_mov_to_y),
        .mov_to_pc       (dec_mov_to_pc),
        .mov_to_isr      (dec_mov_to_isr),
        .mov_to_osr      (dec_mov_to_osr),
        .mov_to_crc      (dec_mov_to_crc),

        .irq_en          (dec_irq_en),
        .irq_mode        (dec_irq_mode),
        .irq_id          (dec_irq_id),

        .set_en          (dec_set_en),
        .set_dst         (dec_set_dst),
        .set_imm         (dec_set_imm),
        .set_to_x        (dec_set_to_x),
        .set_to_y        (dec_set_to_y),
        .set_to_mode     (dec_set_to_mode),

        .pin_write_en    (dec_pin_write_en),
        .pin_src_sel     (dec_pin_src_sel),
        .pindir_write_en (dec_pindir_write_en),
        .pindir_src_sel  (dec_pindir_src_sel)
    );

    // Qualify FIFO read/write with explicit PULL/PUSH or zero-cycle Autopull/Autopush
    wire pull_qual = dec_pull_en && (!dec_fifo_if_thresh || osr_empty) && !tx_fifo_empty;
    wire push_qual = push_eligible && !rx_fifo_full;
    wire explicit_push_clear = push_eligible && instr_execute_en && (!rx_fifo_full || !dec_fifo_block);

    assign tx_fifo_ren  = (pull_qual & instr_execute_en) || autopull_prime || autopull_reload;
    assign rx_fifo_wen  = (push_qual || autopush_fire) & instr_execute_en;
    // The autopush word follows the fixed one-bit serial shift path.
    // The general-purpose ISR next-value logic is not on this output path.
    wire [31:0] serial_rx_next = shift_dir ? {phy_rx_bit,isr_value[31:1]} :
                                                       {isr_value[30:0],phy_rx_bit};
    assign rx_fifo_data = autopush_fire ? serial_rx_next : isr_value;
    assign rx_fifo_last = rx_fifo_wen && descriptor_mode && frame_active && frame_last;
    assign rx_fifo_valid_bits = rx_fifo_wen ? (autopush_fire ? isr_bits_pushed + 6'd1 : isr_bits_pushed) : 6'd0;

    // -------------------------------------------------------------------------
    // 5. Multi-Bit OSR Field Extraction (`OUT X/Y/PC/NULL/ISR, cnt`)
    // -------------------------------------------------------------------------
    wire [31:0] osr_extracted_field, osr_rem_data;
    wire [5:0] osr_rem_width;
    osr_field_v4 u_osr_field (
        .osr_value(osr_value), .bits_left(osr_bits_left), .bit_count(bit_count),
        .shift_dir(shift_dir), .extracted_field(osr_extracted_field),
        .rem_data(osr_rem_data), .rem_width(osr_rem_width)
    );

    // -------------------------------------------------------------------------
    // 6. Scratch Registers (X, Y), MODE[4:0], and 32-Bit MOV Datapath
    // -------------------------------------------------------------------------
    scratch_xy u_scratch_xy (
        .clk                 (clk),
        .rst_n               (local_rst_n),
        .instr_execute_en    (instr_execute_en),

        .set_to_x            (dec_set_to_x),
        .set_to_y            (dec_set_to_y),
        .set_to_mode         (dec_set_to_mode),
        .set_imm             (dec_set_imm),

        .out_to_x            (dec_out_to_x),
        .out_to_y            (dec_out_to_y),
        .osr_extracted_field (osr_extracted_field),

        .x_dec_en            (x_dec_en),
        .y_dec_en            (y_dec_en),

        .mov_to_x            (dec_mov_to_x),
        .mov_to_y            (dec_mov_to_y),
        .mov_op              (dec_mov_op),
        .mov_src             (dec_mov_src),

        .pins_in_padded      ({ {(32-NUM_PINS){1'b0}}, pins_in_sync }),
        .isr_value           (isr_value),
        .osr_value           (osr_value),
        .crc_value           (crc_reg),
        .status_value        (status_word),

        .mov_result          (mov_result),
        .reg_x               (reg_x),
        .reg_y               (reg_y),
        .reg_mode            (reg_mode),
        .x_is_zero           (x_is_zero),
        .y_is_zero           (y_is_zero),
        .x_neq_y             (x_neq_y)
    );

    // -------------------------------------------------------------------------
    // 7. Output Shift Register (OSR - 32b PISO)
    // -------------------------------------------------------------------------
    wire [31:0] fifo_word_in = {tx_fifo_data_hi, tx_fifo_data};

    wire osr_load_from_pull = dec_pull_en && (!dec_fifo_if_thresh || osr_empty);
    wire osr_load_any       = frame_accept || (instr_execute_en && (osr_load_from_pull || dec_mov_to_osr || dec_osr_consume_cnt))
                              || autopull_prime || autopull_reload;

    wire [31:0] osr_mux_data = dec_mov_to_osr      ? mov_result :
                               dec_osr_consume_cnt ? osr_rem_data :
                               (tx_fifo_empty      ? reg_x : fifo_word_in);

    wire [5:0]  osr_mux_width = frame_accept ? 6'd0 :
                                (frame_tx_prime || frame_tx_reload) ? frame_load_bits :
                                dec_mov_to_osr      ? eff_auto_thresh :
                                dec_osr_consume_cnt ? osr_rem_width :
                                (autopull_prime || autopull_reload) ? eff_auto_thresh :
                                bit_count;

    osr_v4 #(
        .WIDTH (OSR_WIDTH)
    ) u_osr (
        .clk            (clk),
        .rst_n          (local_rst_n),

        .load_data      (osr_mux_data),
        .load_en        (osr_load_any),
        .load_width     (osr_mux_width),

        .shift_en       (serial_osr_shift & instr_execute_en),
        .shift_dir      (shift_dir),

        .bit_out        (osr_bit_out),
        .bits_remaining (osr_bits_left),
        .shift_empty    (osr_empty),
        .osr_value      (osr_value)
    );

    // -------------------------------------------------------------------------
    // 8. Input Shift Register (ISR - 32b SIPO)
    // -------------------------------------------------------------------------
    wire isr_multi_in = (dec_in_en && !isr_serial_in) || dec_out_to_isr;

    reg [31:0] isr_multi_data;
    always @(*) begin
        if (dec_out_to_isr) begin
            isr_multi_data = osr_extracted_field;
        end else begin
            case (dec_in_src)
                3'b001:  isr_multi_data = reg_x;
                3'b010:  isr_multi_data = reg_y;
                3'b011:  isr_multi_data = 32'd0;       // NULL
                3'b100:  isr_multi_data = shift_dir || (bit_count == 6'd32)
                    ? isr_value : (isr_value >> (6'd32 - bit_count)); // Rotate ISR
                3'b101:  isr_multi_data = osr_extracted_field;
                3'b110:  isr_multi_data = {31'd0, crc_match_ok}; // IN STATUS uses positive match polarity
                default: isr_multi_data = {31'd0, in_pin_sync};
            endcase
        end
    end

    isr_v4 #(
        .WIDTH (OSR_WIDTH)
    ) u_isr (
        .clk              (clk),
        .rst_n            (local_rst_n),

        .clear_en         (explicit_push_clear || frame_accept),
        .autopush_clear   (autopush_fire & instr_execute_en),
        .load_en          (dec_mov_to_isr & instr_execute_en),
        .load_data        (mov_result),
        .load_width       (6'd32),

        .shift_en         (isr_serial_in & instr_execute_en),
        .shift_dir        (shift_dir),
        .bit_in           (phy_rx_bit),

        .multi_shift_en   (isr_multi_in & instr_execute_en),
        .multi_shift_cnt  (bit_count),
        .multi_shift_data (isr_multi_data),

        .bits_pushed      (isr_bits_pushed),
        .isr_full         (isr_full),
        .isr_value        (isr_value),
        .isr_next_value   (isr_next_value)
    );

    // -------------------------------------------------------------------------
    // 9. Clock Divider (16.16 Fractional-NCO)
    // -------------------------------------------------------------------------
    clk_divider #(
        .FRAC_BITS (16)
    ) u_clkdiv (
        .clk       (clk),
        .rst_n     (local_rst_n),
        .en        (effective_en),
        .div_int   (clk_div_int),
        .div_frac  (clk_div_frac),
        .tick      (tick)
    );

    // -------------------------------------------------------------------------
    // 10. Program Counter (PC), Delay, Repeat & Loop Controller
    // -------------------------------------------------------------------------
    pc_control_v3 u_pc (
        .clk              (clk),
        .rst_n            (local_rst_n),
        .tick             (tick && effective_en),
        .seq_start        (seq_start && effective_en),
        .instr_stall      (instr_stall),

        .instr_delay      (execution_delay),
        .wrap_bottom      (effective_wrap_bottom),
        .wrap_top         (effective_wrap_top),
        .literal_header (literal_header),
        .stream_hold (stream_hold),

        .jmp_en           (dec_jmp_en),
        .jmp_cond         (dec_jmp_cond),
        .jmp_addr         (dec_jmp_addr),
        .out_to_pc        (dec_out_to_pc),
        .osr_pc_target    (osr_extracted_field[4:0]),
        .mov_to_pc        (dec_mov_to_pc),
        .mov_pc_target    (mov_result[4:0]),

        .out_is_rpt       (dec_out_is_rpt && !stream_active),
        .in_is_rpt        (dec_in_is_rpt && !stream_active),
        .bit_count        (bit_count),

        .x_is_zero        (x_is_zero),
        .y_is_zero        (y_is_zero),
        .x_neq_y          (x_neq_y),
        .pin_in_sync      (in_pin_sync),
        .osr_empty        (osr_empty),
        .osr_shift_en     (dec_osr_shift_en),
        .autopull_en      (autopull_en || stream_active),
        .osr_bits_left    (osr_bits_left),

        .x_dec_en         (x_dec_en),
        .y_dec_en         (y_dec_en),

        .pc               (pc),
        .next_pc          (next_pc),
        .tick_ready       (running_tick_ready),
        .instr_execute_en (instr_execute_en)
    );

    // -------------------------------------------------------------------------
    // 11. IRQ Flags (CRC state lives in u_crc)
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge local_rst_n) begin
        if (!local_rst_n) begin
            irq_flags <= 8'd0;
            irq_wait_pending <= 1'b0;
            irq_wait_id <= 3'd0;
        end else begin
            irq_flags <= irq_flags & ~irq_ext_clear;
            if (irq_wait_issue) begin
                irq_flags[dec_irq_id[2:0]] <= 1'b1;
                irq_wait_pending <= 1'b1;
                irq_wait_id <= dec_irq_id[2:0];
            end else if (irq_wait_instr && instr_execute_en) begin
                irq_wait_pending <= 1'b0;
            end

            if (instr_execute_en) begin
                if (dec_wait_en && (dec_wait_event == 3'b100) && wait_met) begin
                    irq_flags[dec_wait_idx[2:0]] <= 1'b0;
                end

                if (dec_irq_en) begin
                    if (dec_irq_mode == 3'b010)
                        irq_flags[dec_irq_id[2:0]] <= 1'b0; // IRQ CLEAR
                    else if (dec_irq_mode == 3'b000)
                        irq_flags[dec_irq_id[2:0]] <= 1'b1; // IRQ SET only
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 12. Bidirectional Multi-Pin GPIO Matrix (`gpio_pad_mux.v`)
    // -------------------------------------------------------------------------
    reg pin_write_val;
    always @(*) begin
        if (active_frame) pin_write_val = phy_tx_level;
        else case (dec_pin_src_sel)
            2'b00:   pin_write_val = operand[0];
            2'b01:   pin_write_val = phy_tx_level;
            2'b10:   pin_write_val = mov_result[0];
            default: pin_write_val = operand[0];
        endcase
    end

    reg pindir_write_val;
    always @(*) begin
        case (dec_pindir_src_sel)
            2'b00:   pindir_write_val = operand[0];
            2'b01:   pindir_write_val = osr_bit_out;
            2'b10:   pindir_write_val = mov_result[0];
            default: pindir_write_val = operand[0];
        endcase
    end

    // Explicit 2-bit side-set index; all 4 pins selectable
    wire [1:0] eff_sideset_idx = frame_control[2] ? route_config[5:4] : {sideset_pin_b1, sideset_pin_b0};

    wire [NUM_PINS-1:0] raw_pad_oe;
    assign gpio_pads_oe = raw_pad_oe & effective_mask & {NUM_PINS{local_rst_n && effective_en && output_arm && !config_fault && !fault_request && !frame_abort}};
    wire [NUM_PINS-1:0] all_pads_in = {gpio_pads_in_hi, gpio_pin_in};

    gpio_pad_mux_v4 #(
        .NUM_PINS (NUM_PINS), .JTAG_TMS_ENABLE(JTAG_TMS_ENABLE)
    ) u_gpio_mux (
        .clk              (clk),
        .rst_n            (local_rst_n),
        .tick             (tick),
        .instr_execute_en (instr_execute_en || phy_tx_write),
        .sideset_tick_en  (running_tick_ready),

        .open_drain_en    (reg_mode[4]),

        .out_pin_idx      (effective_out_idx),
        .in_pin_idx       (effective_in_idx),
        .sideset_pin_idx  (eff_sideset_idx),

        .pin_write_en     (active_frame ? (active_frame_tx && phy_tx_write) : (dec_pin_write_en && (!dec_osr_shift_en || phy_tx_write))),
        .pin_write_val    (pin_write_val),
        .pindir_write_en  (dec_pindir_write_en && !(dec_osr_shift_en && osr_empty)),
        .pindir_write_val (pindir_write_val),

        .sideset_en       (sideset_en),
        .sideset_val      (sideset_val),
        .aux_write_en(JTAG_TMS_ENABLE != 0 && instr_execute_en && opcode==3'd7 && sub_op==3'd7 && operand<=5'd1 && !literal_pending && !literal_header && effective_out_idx!=2'd3 && eff_sideset_idx!=2'd3),
        .aux_write_val(operand[0]),

        .wait_event       (dec_wait_event),
        .wait_pin_idx     (dec_wait_idx[1:0]),
        .wait_pin_met     (wait_pin_met),

        .in_pin_sync      (in_pin_sync),
        .pins_in_sync     (pins_in_sync),

        .pad_in           (all_pads_in),
        .pad_out          (gpio_pads_out),
        .pad_oe           (raw_pad_oe)
    );

    // Map legacy single-pin outputs to Pin 0 (Data) and Pin 1 (Side-Set Clock)
    assign gpio_pin    = gpio_pads_out[0];
    assign gpio_pindir = gpio_pads_oe[0];
    assign sideset_pin = gpio_pads_out[1];

    // Tie off diagnostic decoder outputs for strict Verilator -Wall lint cleanliness
    wire _unused_ok = &{1'b0, opcode, sub_op, operand[4:1], dec_wait_idx[4:2],
                        dec_isr_shift_en, isr_full, isr_next_value, dec_isr_clear, dec_out_en, dec_out_dst, dec_tx_fifo_ren,
                        dec_rx_fifo_wen, dec_osr_load, dec_mov_en, dec_mov_dst,
                        dec_irq_id[4:3], dec_set_en, dec_set_dst, stream_index,
                        literal_pending, stream_length, stream_crc_start, stream_crc_end,
                        stream_stuff_end, stream_encode_end, stream_append_en,
                        stream_append_start, stream_crc_xor};

endmodule
