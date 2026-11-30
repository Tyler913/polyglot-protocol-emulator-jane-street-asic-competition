# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Held-out protocol #22, step/dir stepper control (sw/examples/stepper),
written after the RTL freeze and the draw. An independent driver model
(lib/stepdir.py, A4988 logic timing) counts the steps and checks STEP
widths and DIR setup/hold; the test checks every step interval against the
requested trapezoidal profile, to the cycle; sigrok's stepper_motor decoder
reads the position after every step and the speed between steps."""

import cocotb

from lib import pinrec
from lib.soc import load, read_shared, start, wait_irq
from lib.stepdir import StepDirDriver

FWD, BACK, P0, PMIN, DP = 40, 25, 2500, 500, 100
CLK_NS = 20


def profile(n):
    """Step-to-step periods (cycles) of an n-step move: the motion the test asks for."""
    out = []
    for k in range(n - 1):
        r = min(k, n - 1 - k)
        out.append(max(PMIN, P0 - r * DP))
    return out


@cocotb.test()
async def test_stepper_profile(dut):
    host = await start(dut)
    drv = StepDirDriver(dut, step_uo=2, dir_uo=3)
    rec = pinrec.record(dut, "stepper_motor")
    drv.start()
    await load(host, "stepper", [FWD, BACK, P0, PMIN, DP])
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=2_000_000)
    drv.stop()

    # the gap between the two moves: STEP high 2 us, 100 us pause, DIR 1 us ahead
    gap = (2 + 100 + 1) * 1000 // CLK_NS
    want_iv = profile(FWD) + [gap] + profile(BACK)
    want_pos = list(range(1, FWD + 1)) + list(range(FWD - 1, FWD - BACK - 1, -1))

    # Outside judge: sigrok's stepper_motor decoder: position after each step
    # (shown until the next step) and the speed between steps (100 MHz samples)
    rec.save([{"id": "stepper_motor", "step": "uo2", "dir": "uo3"}],
             [{"annotation": "stepper_motor=position", "texts": [f"{p} steps" for p in want_pos[:-1]]},
              {"annotation": "stepper_motor=speed", "texts": ["%0.0f steps/s" % (1e8 / (2 * iv)) for iv in want_iv]}],
             extra={"neg_wire": "uo2"})

    assert not drv.errors, drv.errors[:5]
    assert drv.positions == want_pos, drv.positions
    times = [t for t, _ in drv.steps]
    got_iv = [round((b - a) / CLK_NS) for a, b in zip(times, times[1:])]
    assert got_iv == want_iv, [(i, g, w) for i, (g, w) in enumerate(zip(got_iv, want_iv)) if g != w][:5]
    pos, done = await read_shared(host, 5, 2)
    assert done == 0x600D0016, hex(done)
    assert pos == FWD - BACK, pos
