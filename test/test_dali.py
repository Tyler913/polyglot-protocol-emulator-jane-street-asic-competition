# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""DALI controller (sw/examples/dali): Manchester encode and decode on a full
Wire Engine at the real 1200 bit/s, against an independent control gear
(test/lib/dali.py): forward frames on the Te grid, direct arc power, a query
answered by a backward frame, and a query nobody answers."""

import cocotb

from lib.dali import DaliGear
from lib import pinrec
from lib.soc import load, read_shared, start, wait_irq


@cocotb.test()
async def test_dali(dut):
    host = await start(dut)
    gear = DaliGear(dut, tx_uo=4, rx_ui=2, address=3)
    gear.start()
    rec = pinrec.record(dut, "dali")
    await load(host, "dali")
    await host.ctrl(0x01)
    try:
        await wait_irq(dut, 1, timeout=7_000_000)
    finally:
        gear.stop()
        # Outside judge: sigrok's dali decoder reads the chip's forward frames
        # (uo[4]) and, on the bus (ui[2]), also the gear's backward frame
        fwd = ["Short address: 3", "Arc Power Level: 200", "Short address: 3", "Command: 160 (Query Level)",
               "Short address: 9", "Command: 160 (Query Level)"]
        rec.save([{"id": "dali", "dali": "uo4"}], [{"annotation": "dali=address:command", "texts": fwd}], downsample=100)
        rec.save([{"id": "dali", "dali": "ui2"}],
                 [{"annotation": "dali=address:command:reply", "texts": fwd[:4] + ["Reply: 200"] + fwd[4:]}],
                 downsample=100, name="dali_bus")
        dut._log.info(f"frames {gear.frames} errors {gear.errors[:3]}")
    assert not gear.errors, gear.errors[:5]
    assert gear.frames == [(6, 0xC8), (7, 0xA0), (19, 0xA0)], gear.frames
    r = await read_shared(host, 0, 3)
    assert r == [0xC8, 0x100, 0x600DDA11], [hex(x) for x in r]
