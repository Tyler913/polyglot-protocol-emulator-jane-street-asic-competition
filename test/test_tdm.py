# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Held-out protocol #25, TDM audio (sw/examples/tdm), written after the RTL
freeze and the draw: the chip as clock master and transmitter of 4 x 16-bit
slots at 48 kHz, judged by an independent receiver model (lib/tdm.py, DSP
mode A codec timing) and by sigrok's tdm_audio decoder."""

import cocotb

from lib import pinrec
from lib.soc import load, read_shared, start, wait_irq
from lib.tdm import TdmReceiver

FRAMES, SLOTS = 8, 4


def sample(f, c):
    return ((f * 0x1357) ^ (c * 0x2468)) & 0xFFFF


@cocotb.test()
async def test_tdm_transmit(dut):
    host = await start(dut)
    rx = TdmReceiver(dut, bclk_uo=2, fs_uo=4, sd_uo=3, slots=SLOTS, bits=16)
    rec = pinrec.record(dut, "tdm_audio")
    rx.start()
    await load(host, "tdm", [FRAMES])
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=200_000)
    rx.stop()

    want = [[sample(f, c) for c in range(SLOTS)] for f in range(FRAMES)]
    # Outside judge: sigrok's tdm_audio decoder (4 channels, 16 bits, rising edge)
    rec.save([{"id": "tdm_audio", "clock": "uo2", "frame": "uo4", "data": "uo3", "bps": 16, "channels": SLOTS}],
             [{"annotation": "tdm_audio", "texts": [f"Channel {c + 1}: {v:04x}" for fr in want for c, v in enumerate(fr)]}],
             extra={"neg_wire": "uo3"})

    assert not rx.errors, rx.errors[:5]
    assert rx.frames == want, (rx.frames[:2], want[:2])
    period = sum(rx.periods) / len(rx.periods)
    fs = 1e9 / (period * SLOTS * 16)
    assert abs(fs - 48000) < 5, f"frame rate {fs:.1f} Hz"
    assert (await read_shared(host, 1, 1))[0] == 0x600D0025
