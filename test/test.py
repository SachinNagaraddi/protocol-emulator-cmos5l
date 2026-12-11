"""Pin-level smoke test, usable in the template RTL and gate-level jobs."""
import cocotb
from cocotb.triggers import Timer

@cocotb.test()
async def test_trial(dut):
    dut.clk.value = 0
    dut.ena.value = 1
    dut.rst_n.value = 0
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    async def tick():
        await Timer(50, unit="ns")
        dut.clk.value = 1
        await Timer(50, unit="ns")
        dut.clk.value = 0
        await Timer(50, unit="ns")
    for _ in range(4):
        await tick()
    dut.rst_n.value = 1
    await tick()
    async def put(addr, value):
        dut.ui_in.value = addr
        dut.uio_in.value = 0x10
        await tick()
        dut.ui_in.value = value
        dut.uio_in.value = 0x20
        await tick()
        dut.uio_in.value = 0
    async def issue():
        dut.uio_in.value = 0x40
        await tick()
        dut.uio_in.value = 0
        await tick()
    async def get(addr):
        dut.ui_in.value = addr
        await Timer(50, unit="ns")
        return int(dut.uo_out.value)
    assert (await get(0)) & 3 == 3  # CSR and IMEM ready.
    await put(0, 18)  # Frame seed low half (writable arbitrary 16 bits).
    await put(1, 18)
    await put(2, 0x5A)
    await put(3, 0xA6)
    await put(7, 1)
    await issue()
    assert await get(4) == 0x5A
    assert await get(5) == 0xA6
    await put(4, 15)
    await put(5, 0xA5)
    await put(6, 0x5A)
    await put(7, 2)
    await issue()
    assert await get(6) == 0xA5
    assert await get(7) == 0x5A
    assert int(dut.uio_oe.value) == 0
