# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Held-out protocol #7, EM4205/EM4305 RFID (sw/examples/em4305), written
after the RTL freeze and the draw: the chip as a 125 kHz reader that makes
its own carrier, writes and reads words of an EM4305 tag model written from
EM's AN604010 (lib/em4305.py: field stops, bit grid, parities, OK/ERR
answers in RF/64 Manchester), judged by that model and by sigrok's em4305
decoder (the reader-to-tag commands)."""

import cocotb

from lib import pinrec
from lib.em4305 import Em4305Tag, word_bits
from lib.soc import load, read_shared, start, wait_irq


@cocotb.test()
async def test_em4305_reader(dut):
    host = await start(dut)
    tag = Em4305Tag(dut, ant_uo=2, demod_ui=1, words={1: 0xCAFEF00D})
    rec = pinrec.record(dut, "em4305")
    tag.start()
    await load(host, "em4305")
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=6_000_000)
    tag.stop()

    # Outside judge: sigrok's em4305 decoder reads the reader-to-tag commands
    # from the carrier: four field stops (power-up and three commands), every
    # bit, and the Write Word fields (address, data rows shown with the first
    # sent bit as MSB, row and column parities, stop bit). It counts '1' bits
    # only when the next field stop comes, so the last command's final '1'
    # (the address parity of Read Word 1) is not shown.
    def par(v):
        return bin(v).count("1") & 1

    def cmd(op, addr, w=None):
        b = [0] + [(op >> i) & 1 for i in range(3)] + [par(op)] + [(addr >> i) & 1 for i in range(4)] + [0, 0, par(addr)]
        return b + (word_bits(w) if w is not None else [])

    def rev8(x):
        return int(f"{x:08b}"[::-1], 2)
    bits = cmd(2, 5, 0x12345678) + cmd(1, 5) + cmd(1, 1)
    fields = ["Logic zero", "Command", "Address", "Data", "Write word", "Row parity OK", "Addr: 5", "Zero bits",
              "Row parity OK"]
    for x in (0x78, 0x56, 0x34, 0x12):
        fields += [f"Data: {rev8(x):X}", "Row parity OK"]
    fields += ["Column parity OK", "Stop bit"]
    rec.save([{"id": "em4305", "data": "uo2", "em4100_decode": "off"}],
             [{"annotation": "em4305=bit_value", "texts": [str(b) for b in bits[:-1]]},
              {"annotation": "em4305=first_field_stop", "texts": ["First field stop"] * 4},
              {"annotation": "em4305=bit:opcode:lock:data:password:address", "texts": fields}],
             downsample=10, extra={"neg_wire": "uo2", "neg_pulses": 20})   # a carrier: drop 20 cycles

    assert not tag.errors, tag.errors[:5]
    r = await read_shared(host, 0, 5)
    assert r[4] == 0x600D0007 and r[3] == 0, [hex(x) for x in r]
    assert r[0] == 0x12345678 and r[1] == 0xCAFEF00D, [hex(x) for x in r[:2]]
    assert r[2] == 0x0A0A0A, hex(r[2])
    assert ("write", 5, 0x12345678, True) in tag.log
