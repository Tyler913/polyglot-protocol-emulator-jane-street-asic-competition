# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""The demo board's host library (tools/polyglot_host.py, the file that runs
in MicroPython on the board's RP2350) drives the chip's host port in
simulation, unchanged: its blocking pin calls run in a cocotb bridge thread
and each one changes or reads a pin of the RTL. It loads uart_echo with
read-back, starts it, reads the status and the shared-memory counters, halts
the CPU and loads a second program; an independent UART model judges the
echo.
"""

import sys
from pathlib import Path

import cocotb
from cocotb.triggers import ClockCycles

try:
    from cocotb import bridge, resume
except ImportError:  # cocotb 2.0.x exports them from here
    from cocotb._bridge import bridge, resume

from lib.pins import bit, ui_pins
from lib.soc import build_firmware, start, wait_irq
from lib.uart import UartDriver, UartMonitor, bit_cycles

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from polyglot_host import Polyglot  # noqa: E402

HALF = 4  # host SCK half period in system clock cycles (the port needs >= 4: SCK <= clk/8)


class SimPins:
    """The pin object polyglot_host.Polyglot expects (TTPins on the board)."""

    def __init__(self, dut):
        self.dut = dut
        self.ui = ui_pins(dut)

    @resume
    async def _set(self, b, v):
        self.ui.set(b, v)

    def set_sck(self, v):
        self._set(5, v)

    def set_mosi(self, v):
        self._set(6, v)

    def set_cs(self, v):
        self._set(7, v)

    def miso(self):
        return bit(self.dut.uo_out, 7)

    def irq(self):
        return bit(self.dut.uo_out, 6)

    @resume
    async def delay(self):
        await ClockCycles(self.dut.clk, HALF)


@cocotb.test()
async def test_host_library_loads_and_runs(dut):
    await start(dut)
    pins = SimPins(dut)
    baud = 1_000_000
    bitc = bit_cycles(baud)
    mon = UartMonitor(dut, lambda: (int(dut.uo_out.value) >> 1) & 1, bitc)
    drv = UartDriver(dut, 0, bitc)
    echo = build_firmware("uart_echo")
    blink = build_firmware("blink")

    @bridge
    def session_load():
        chip = Polyglot(pins, delay=pins.delay)
        chip.run_program(echo, [baud])          # halt, write, write params, read back, run
        return chip

    chip = await session_load()
    mon.start()
    await wait_irq(dut, 1, timeout=int(200 * bitc))
    await drv.send(b"board")
    for _ in range(int(150 * bitc)):
        if len(mon.bytes) >= len(b"Polyglot\r\nBOARD"):
            break
        await ClockCycles(dut.clk, 1)
    await ClockCycles(dut.clk, int(3 * bitc))
    assert bytes(mon.bytes) == b"Polyglot\r\nBOARD", bytes(mon.bytes)
    assert not mon.errors, mon.errors

    @bridge
    def session_check():
        st = chip.status()
        irq = chip.irq()
        echoed, framing = chip.shared(1, 2)     # the CPU is blocked in uart_getc: bus idle
        chip.halt()
        st_halted = chip.status()
        chip.load(blink)                        # a second program, with read-back
        return st, irq, echoed, framing, st_halted

    st, irq, echoed, framing, st_halted = await session_check()
    assert st & 1 == 1 and st_halted & 1 == 0, (st, st_halted)
    assert irq == 1
    assert (echoed, framing) == (5, 0), (echoed, framing)
