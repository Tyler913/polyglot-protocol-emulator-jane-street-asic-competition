# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Held-out protocol #15, Microwire (sw/examples/microwire), written after
the RTL freeze and the draw: the chip as the controller of a 93C46 x16
EEPROM model written from the data sheet (lib/microwire.py: start bit,
opcodes, dummy bit, write enable, self-timed write with busy/ready status,
DI setup and CS low time checked). sigrok's microwire decoder, with its
eeprom93xx decoder on top, reads every instruction, address and word."""

import cocotb

from lib import pinrec
from lib.microwire import Eeprom93C46
from lib.soc import load, read_shared, start, wait_irq


@cocotb.test()
async def test_microwire_93c46(dut):
    host = await start(dut)
    ee = Eeprom93C46(dut, cs_uo=4, sk_uo=2, di_uo=3, do_ui=1)
    old7 = ee.mem[7]
    rec = pinrec.record(dut, "microwire_93c46")
    ee.start()
    await load(host, "microwire", [200])
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=1_000_000)
    ee.stop()

    # Outside judge: sigrok's microwire decoder with eeprom93xx on top reads
    # every instruction, address and data word (SI and SO), and the status
    # checks (busy while a write cycle runs, then ready)
    def a(x):
        return f"Address: {x:#06x}"

    def d(x):
        return f"Data: {x:#06x}"
    texts = ["Write enable",
             "Write word", a(5), d(0xBEEF), "Write word", a(6), d(0x1234),
             "Read word", a(5), d(0xBEEF), d(0x1234),
             "Erase word", a(6),
             "Read word", a(6), d(0xFFFF), "Read word", a(7), d(old7),
             "Write disable", "Write word", a(7), d(0x5555),
             "Read word", a(7), d(old7)]
    rec.save([{"id": "microwire", "cs": "uo4", "sk": "uo2", "si": "uo3", "so": "ui1"},
              {"id": "eeprom93xx", "addresssize": 6, "wordsize": 16}],
             [{"annotation": "eeprom93xx", "texts": texts},
              {"annotation": "microwire=status-check-ready:status-check-busy",
               "texts": ["Busy", "Ready"] * 3 + ["Ready"]}],
             extra={"neg_wire": "uo3"})

    assert not ee.errors, ee.errors[:5]
    r = await read_shared(host, 1, 7)
    assert r[6] == 0x600D0015, hex(r[6])
    assert r[:5] == [0xBEEF, 0x1234, 0xFFFF, old7, old7], [hex(x) for x in r[:5]]
    assert r[5] >= 3, f"busy polls {r[5]}"
    assert ee.mem[5] == 0xBEEF and ee.mem[6] == 0xFFFF and ee.mem[7] == old7
    assert ("ignored", 1, 7) in ee.log, ee.log
