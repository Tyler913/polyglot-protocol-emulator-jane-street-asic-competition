# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Held-out protocol #3, Atmel ATxmega PDI (sw/examples/pdi), written after
the RTL freeze and the draw: the chip as the programmer, judged by an
independent ATxmega PDI device model (lib/pdi.py, XMEGA AU manual: frames,
enable, guard time, LDS/STS/LD/ST/LDCS/STCS/REPEAT/KEY, contention) and by
sigrok's avr_pdi decoder."""

import cocotb

from lib import pinrec
from lib.i2c import OpenDrainBus
from lib.pdi import PdiDevice
from lib.soc import load, read_shared, start, wait_irq


@cocotb.test()
async def test_pdi_programmer(dut):
    host = await start(dut)
    bus = OpenDrainBus(dut, pins={4})
    dev = bus.add(PdiDevice(bus, data=4, clk_uo=2, mem={0x01002101: 0x77}))
    rec = pinrec.record(dut, "avr_pdi")
    bus.start()
    await load(host, "pdi")
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=2_000_000)
    bus.stop()

    # Outside judge: sigrok's avr_pdi decoder reads every instruction with
    # its operands and the device's answers
    cmds = ["STCS ctrl 0x07", "STCS reset 0x59", "KEY 0x1289ab45cdd888ff", "LDCS status 0x02",
            "STS 0x01002000 0xa5", "LDS 0x01002000 0xa5", "ST ptr 0x01002100", "REPEAT 0x03",
            "ST *(ptr++) 0x10 0x20 0x30 0x40", "ST ptr 0x01002100", "REPEAT 0x03",
            "LD *(ptr++) 0x10 0x20 0x30 0x40", "LDS 0x01002101 0x3020"]
    rec.save([{"id": "avr_pdi", "reset": "uo2", "data": "uio4"}],
             [{"annotation": "avr_pdi=cmd-data", "texts": cmds}], extra={"neg_wire": "uio4"})

    assert not bus.errors, bus.errors[:5]
    assert not dev.errors, dev.errors[:5]
    r = await read_shared(host, 0, 6)
    assert r[5] == 0x600D0003 and r[4] == 0, [hex(x) for x in r]
    assert r[0] == 0x02, f"STATUS {r[0]:#x} (NVMEN after KEY)"
    assert r[1] == 0xA5 and r[2] == 0x40302010, [hex(x) for x in r[1:3]]
    assert r[3] == 0x3020, hex(r[3])                 # the ST overwrote 0x01002101 with 0x20
    assert dev.reset_reg == 0x59 and dev.ctrl == 0x07
