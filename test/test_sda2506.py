# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Held-out protocol #18, Siemens SDA 2506-5 serial EEPROM (sw/examples/
sda2506), written after the RTL freeze and the draw: the chip as the
controller, judged by an independent device model from the Siemens data
sheet (lib/sda2506.py: LSB-first control words, erase/write chosen by D at
chip enable, start pulse, >= 10 ms programming, readout, all timings) and by
sigrok's sda2506 decoder."""

import cocotb

from lib import pinrec
from lib.i2c import OpenDrainBus
from lib.sda2506 import Sda2506
from lib.soc import CLK_NS, load, read_shared, start, wait_irq


@cocotb.test()
async def test_sda2506(dut):
    host = await start(dut)
    bus = OpenDrainBus(dut, pins={4})
    ee = bus.add(Sda2506(bus, d=4, f_uo=2, ce_uo=3, clk_ns=CLK_NS))
    old0 = ee.mem[0]
    rec = pinrec.record(dut, "sda2506")
    bus.start()
    await load(host, "sda2506")
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=3_000_000)
    bus.stop()

    # Outside judge: sigrok's sda2506 decoder reads every command and every
    # data byte. It waits int(2.5 * 1e6 / samplerate) samples after a falling
    # F edge before it reads D, which is the data sheet's tDD = 2.5 us only at
    # 1 MHz (at 100 MHz it reads at the edge itself), so the trace is judged
    # at 1 MHz (downsample 100; F is high 5 us and low 10 us).
    texts = ["Erase: 05", "Write to 05: 5A", "Erase: 7F", "Write to 7F: C3",
             "read", "read", "read", "Erase: 00", "read"]
    rec.save([{"id": "sda2506", "clk": "uo2", "d": "uio4", "ce": "uo3"}],
             [{"annotation": "sda2506=cmd", "texts": texts},
              {"annotation": "sda2506=data", "regex": r"^([0-9A-F]{2})$", "bytes": [0x5A, 0xC3, old0, 0xFF]},
              {"annotation": "sda2506=data", "regex": r"^(\w+: [0-9A-F]{2})$",
               "texts": ["addr: 05", "CB: 01", "addr: 05", "CB: 01", "data: 5A", "addr: 7F", "CB: 01",
                         "addr: 7F", "CB: 01", "data: C3", "addr: 05", "CB: 00", "read: 05",
                         "addr: 7F", "CB: 00", "read: 7F", "addr: 00", "CB: 00", "read: 00",
                         "addr: 00", "CB: 01", "addr: 00", "CB: 00", "read: 00"]}],
             downsample=100, extra={"neg_wire": "uio4"})

    assert not bus.errors, bus.errors[:5]
    assert not ee.errors, ee.errors[:5]
    r = await read_shared(host, 0, 5)
    assert r[4] == 0x600D0018, hex(r[4])
    assert r[:4] == [0x5A, 0xC3, old0, 0xFF], [hex(x) for x in r[:4]]
    assert ee.mem[5] == 0x5A and ee.mem[127] == 0xC3 and ee.mem[0] == 0xFF
