# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Held-out protocol #10, Commodore serial bus (sw/examples/iec), written
after the RTL freeze and the draw: the chip as the computer (controller)
talking to a disk drive model written from Butterfield's description of the
bus (lib/iec.py: ATN commands, LISTEN/TALK/SECOND/OPEN/CLOSE, EOI, frame
handshakes, turnaround, data set-up and CLK timing checked), and sigrok's
iec decoder reading every byte, its ATN/data meaning and EOI."""

import cocotb

from lib import pinrec
from lib.i2c import OpenDrainBus
from lib.iec import IecDrive
from lib.soc import CLK_NS, load, read_shared, start, wait_irq


@cocotb.test()
async def test_iec_controller(dut):
    host = await start(dut)
    bus = OpenDrainBus(dut, pins={0, 1, 2})
    drive = bus.add(IecDrive(bus, data=0, clk=1, atn=2, clk_ns=CLK_NS))
    rec = pinrec.record(dut, "iec")
    bus.start()
    drive.start()
    await load(host, "iec")
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=10_000_000)
    drive.stop()
    bus.stop()

    # Outside judge: sigrok's iec decoder reads every byte on the bus, its
    # meaning (commands under ATN: L8 = LISTEN 8, O2 = OPEN 2, R2 = SECOND 2,
    # T8 = TALK 8, C2 = CLOSE 2, UNL, UNT; data bytes as text) and EOI
    seq = [(0x28, "L8"), (0xF2, "O2")] + [(c, chr(c)) for c in b"DATA"] + [(0x3F, "UNL"),
           (0x28, "L8"), (0x62, "R2")] + [(c, chr(c)) for c in b"HELLO"] + [(0x3F, "UNL"),
           (0x48, "T8"), (0x62, "R2")] + [(c, chr(c)) for c in b"HELLO"] + [(0x5F, "UNT"),
           (0x28, "L8"), (0xE2, "C2"), (0x3F, "UNL")]
    eoi_at = {5, 13, 21}                       # last byte of each data transfer
    rec.save([{"id": "iec", "data": "uio0", "clk": "uio1", "atn": "uio2"}],
             [{"annotation": "iec=items", "bytes": [b for b, _ in seq]},
              {"annotation": "iec=gpib", "texts": [g for _, g in seq]},
              {"annotation": "iec=eoi", "texts": ["EOI" if i in eoi_at else " " for i in range(len(seq))]}],
             downsample=10, extra={"neg_wire": "uio0"})

    assert not bus.errors, bus.errors[:5]
    assert not drive.errors, drive.errors[:5]
    r = await read_shared(host, 0, 6)
    assert r[5] == 0x600D0010 and r[4] == 0, [hex(x) for x in r]
    got = (r[0] | r[1] << 32).to_bytes(8, "little")[:r[2]]
    assert got == b"HELLO" and r[3] == 1, (got, r[3])
    assert drive.names.get(2) == b"DATA" and bytes(drive.channels.get(2, b"")) == b"HELLO"
    assert ("close", 2, b"DATA") in drive.log
