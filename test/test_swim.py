# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Held-out protocol #23, STM8 SWIM (sw/examples/swim), written after the RTL
freeze and the draw: the chip as the SWIM host (activation, WOTF, SRST,
ROTF), judged by an independent STM8 target model written from UM0470
(lib/swim.py) and by sigrok's swim decoder."""

import cocotb
from cocotb.triggers import ClockCycles

from lib import pinrec
from lib.i2c import OpenDrainBus
from lib.soc import CLK_NS, load, read_shared, start, wait_irq
from lib.swim import SwimTarget


@cocotb.test()
async def test_swim_host(dut):
    host = await start(dut)
    bus = OpenDrainBus(dut, pins={4})
    tgt = bus.add(SwimTarget(bus, pin=4, clk_ns=CLK_NS, mem={0x4800: 0x5A, 0x4801: 0xA5}))
    rec = pinrec.record(dut, "swim")
    bus.start()
    await load(host, "swim")
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=1_000_000)
    if pinrec.enabled():
        await ClockCycles(dut.clk, 2000)       # idle line after the last ACK, for the decoder
    bus.stop()

    # Outside judge: sigrok's swim decoder finds the 16 us activation low (a
    # synchronization-frame length), the enter sequence, the target's
    # synchronization frame, every command with its byte count and address,
    # and every byte written and read (only acknowledged bytes are passed on)
    w = ["write on-the-fly"]
    r = ["read on-the-fly"]
    texts = (["synchronization frame", "enter sequence", "synchronization frame"]
             + w + ["byte count 0x01", "address 0x007f80", "0xa0"] + ["system reset"]
             + w + ["byte count 0x04", "address 0x000100", "0xde", "0xad", "0xbe", "0xef"]
             + r + ["byte count 0x04", "address 0x000100", "0xde", "0xad", "0xbe", "0xef"]
             + r + ["byte count 0x02", "address 0x004800", "0x5a", "0xa5"])
    rec.save([{"id": "swim", "swim": "uio4"}],
             [{"annotation": "swim=enterseq:cmd:bytes:address:data-write:data-read", "texts": texts},
              {"annotation": "swim=nack:cmd-unknown", "texts": []}],
             extra={"neg_wire": "uio4", "via_sr": True})

    assert not bus.errors, bus.errors[:5]
    assert not tgt.errors, tgt.errors[:5]
    r = await read_shared(host, 0, 5)
    assert r[4] == 0x600D0023 and r[3] == 0, [hex(x) for x in r]
    assert abs(r[0] - 800) <= 2, f"sync frame {r[0]} cycles (128 SWIM clocks of 125 ns = 800)"
    assert r[1] == 0xEFBEADDE and r[2] == 0xA55A, [hex(x) for x in r[1:3]]
    assert tgt.mem[0x7F80] == 0xA0
    assert ("srst",) in tgt.log
