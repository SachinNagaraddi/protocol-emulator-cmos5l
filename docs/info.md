## How it works
One unmodified Phase 3.10 engine, 16 instruction words, 32-bit datapath, optional JTAG enabled. A temporary byte-addressed pin adapter exposes the full programming interface and results. No production SPI, FIFO storage, SRAM or CPU is included.

## How to test
With project enabled and reset released, clock rising edges latch an address (uio[4] high), write ui_in data (uio[5] high), or issue selected control bits (uio[6] high). The strobes are externally synchronous to clk. Outputs uo_out show the read byte indexed by ui_in[4:0]. GPIO uses uio[3:0]. The cocotb smoke test demonstrates CSR and IMEM accesses. Not a production host interface.
