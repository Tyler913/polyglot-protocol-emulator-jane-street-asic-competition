# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Independent step/dir stepper driver model (held-out protocol #22), written
from the Allegro A4988 datasheet's logic timing (minimum STEP high 1 us,
minimum STEP low 1 us, DIR setup 200 ns before and hold 200 ns after the
rising STEP edge; a step is taken on each rising edge of STEP, in the
direction DIR selects: 1 = forward here), not from the chip or the firmware.

Event driven on the output pins: records the position after each step, the
time of every step (ns) and every timing violation.
"""

import cocotb
from cocotb.triggers import Edge, ReadOnly
from cocotb.utils import get_sim_time

from .pins import bit

T_HIGH_MIN_NS = 1000
T_LOW_MIN_NS = 1000
T_DIR_SETUP_NS = 200
T_DIR_HOLD_NS = 200


class StepDirDriver:
    def __init__(self, dut, step_uo, dir_uo):
        self.dut, self.step_bit, self.dir_bit = dut, step_uo, dir_uo
        self.pos = 0
        self.positions = []   # position after each step
        self.steps = []       # (time ns, direction) of each step
        self.errors = []
        self._task = None

    def start(self):
        self._task = cocotb.start_soon(self._run())

    def stop(self):
        if self._task:
            self._task.cancel()

    def _pins(self):
        return bit(self.dut.uo_out, self.step_bit), bit(self.dut.uo_out, self.dir_bit)

    async def _run(self):
        await ReadOnly()
        step, d = self._pins()
        t_step = t_dir = -1e18
        t_rise = None
        while True:
            await Edge(self.dut.uo_out)
            await ReadOnly()
            t = get_sim_time("ns")
            nstep, nd = self._pins()
            if nd != d:
                if t_rise is not None and t - t_rise < T_DIR_HOLD_NS:
                    self.errors.append(f"t={t}: DIR changed {t - t_rise:.0f} ns after a step (hold {T_DIR_HOLD_NS})")
                t_dir, d = t, nd
            if nstep != step:
                if nstep:                       # rising edge: a step
                    if t - t_step < T_LOW_MIN_NS:
                        self.errors.append(f"t={t}: STEP low for {t - t_step:.0f} ns")
                    if t - t_dir < T_DIR_SETUP_NS:
                        self.errors.append(f"t={t}: DIR set up {t - t_dir:.0f} ns before the step")
                    self.pos += 1 if d else -1
                    self.positions.append(self.pos)
                    self.steps.append((t, d))
                    t_rise = t
                else:                           # falling edge
                    if t_rise is not None and t - t_rise < T_HIGH_MIN_NS:
                        self.errors.append(f"t={t}: STEP high for {t - t_rise:.0f} ns")
                t_step, step = t, nstep
