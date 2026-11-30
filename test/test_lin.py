# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""LIN master (sw/examples/lin_master) on a UART-configured lite engine,
against an independent LIN slave on a wired-AND bus (test/lib/lin.py):
break length, sync, protected IDs, enhanced and classic checksums, a slave
response, and the master's read-back of its own bytes."""

import cocotb

from lib.lin import LinBus, pid, checksum
from lib import pinrec
from lib.soc import load, read_shared, start, wait_irq
from lib.uart import bit_cycles


@cocotb.test()
async def test_lin_master(dut):
    host = await start(dut)
    bit = bit_cycles(19200)
    bus = LinBus(dut, txd_uo=3, rxd_ui=1, bit_cycles=bit, responses={0x21: b"\xa5\x5a"},
                 lengths={0x10: 4, 0x3C: 8}, classic=(0x3C,))
    bus.start()
    rec = pinrec.record(dut, "lin_master")
    await load(host, "lin_master")
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=int(130 * bit) * 3)
    bus.stop()
    # Outside judge. The lin decoder of libsigrokdecode 0.5.3 raises a Python
    # error on every frame (handle_checksum is called with a wrong argument
    # count), so the bus (ui[1]) is judged by sigrok's uart decoder: each frame
    # is a BREAK (an all-zero byte with a frame error), SYNC 0x55, the protected
    # ID, the data and the checksum (classic for 0x3C, else enhanced), computed
    # here from the LIN 2.x rules in lib/lin.py.
    frames = [(0x10, b"\x11\x22\x33\x44"), (0x21, b"\xa5\x5a"),
              (0x3C, bytes([0x7F, 0x06, 0xB2, 0x00, 0xFF, 0x7F, 0xFF, 0xFF]))]
    stream = []
    for fid, data in frames:
        p = pid(fid)
        stream += [0x00, 0x55, p] + list(data) + [checksum(data, 0 if fid == 0x3C else p)]
    rec.save([{"id": "uart", "rx": "ui1", "baudrate": 19200}],
             [{"annotation": "uart=rx-data", "bytes": stream},
              {"annotation": "uart=rx-break", "texts": ["Break condition"] * 3},
              {"annotation": "uart=rx-warnings", "texts": ["Frame error"] * 3}],
             idle={"ui1": 1}, extra={"allow": ["uart=rx-warnings"]})
    assert not bus.errors, bus.errors
    assert bus.frames == [(0x10, b"\x11\x22\x33\x44", True), (0x21, b"\xa5\x5a", True),
                          (0x3C, bytes([0x7F, 0x06, 0xB2, 0x00, 0xFF, 0x7F, 0xFF, 0xFF]), True)], bus.frames
    r = await read_shared(host, 0, 4)
    assert r == [0x5AA5, 1, 0, 0x600D0011], [hex(x) for x in r]
