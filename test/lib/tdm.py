# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Independent TDM audio receiver model (held-out protocol #25), written from
the usual "DSP mode A" TDM format of audio codecs (for example TI's
TLV320AIC3204 data sheet: data and frame sync sampled on the rising BCLK
edge, frame sync one BCLK wide, the MSB of slot 0 one BCLK after it), not
from the chip or the firmware:

- on every rising BCLK edge, FS and SD are sampled; FS = 1 marks the bit
  before slot 0, so the next SLOTS * BITS bits are slot 0, 1, ..., MSB first;
- frames must follow each other with FS exactly every SLOTS * BITS clocks;
- setup and hold of FS and SD around the rising edge >= 10 ns each, BCLK high
  and low >= 35 ns (checked).
"""

import cocotb
from cocotb.triggers import Edge, ReadOnly
from cocotb.utils import get_sim_time

from .pins import bit

T_SU_NS = 10
T_H_NS = 10
T_HL_MIN_NS = 35


class TdmReceiver:
    def __init__(self, dut, bclk_uo, fs_uo, sd_uo, slots, bits):
        self.dut, self.bclk, self.fs, self.sd = dut, bclk_uo, fs_uo, sd_uo
        self.slots, self.bits = slots, bits
        self.frames = []     # list of [slot values]
        self.errors = []
        self.periods = []    # BCLK rising-to-rising, ns
        self._task = None

    def start(self):
        self._task = cocotb.start_soon(self._run())

    def stop(self):
        if self._task:
            self._task.cancel()

    async def _run(self):
        o = self.dut.uo_out
        await ReadOnly()
        clk, fs, sd = bit(o, self.bclk), bit(o, self.fs), bit(o, self.sd)
        t_fs = t_sd = t_edge = -1e18
        t_rise = None
        last_rise = None
        frame_len = self.slots * self.bits
        cur, count, since_fs = None, 0, None
        while True:
            await Edge(o)
            await ReadOnly()
            t = get_sim_time("ns")
            nclk, nfs, nsd = bit(o, self.bclk), bit(o, self.fs), bit(o, self.sd)
            if nfs != fs:
                if t_rise is not None and t - t_rise < T_H_NS:
                    self.errors.append(f"t={t}: FS changed {t - t_rise:.0f} ns after BCLK rose")
                t_fs, fs = t, nfs
            if nsd != sd:
                if t_rise is not None and t - t_rise < T_H_NS:
                    self.errors.append(f"t={t}: SD changed {t - t_rise:.0f} ns after BCLK rose")
                t_sd, sd = t, nsd
            if nclk != clk:
                if t - t_edge < T_HL_MIN_NS:
                    self.errors.append(f"t={t}: BCLK {'low' if nclk else 'high'} for {t - t_edge:.0f} ns")
                t_edge, clk = t, nclk
                if not clk:
                    continue
                # rising edge: sample
                if t - t_fs < T_SU_NS or t - t_sd < T_SU_NS:
                    self.errors.append(f"t={t}: FS/SD set up less than {T_SU_NS} ns")
                if last_rise is not None:
                    self.periods.append(t - last_rise)
                last_rise = t_rise = t
                if cur is not None:
                    cur[count // self.bits] = cur[count // self.bits] << 1 | sd
                    count += 1
                    if count == frame_len:
                        self.frames.append(cur)
                        cur = None
                if since_fs is not None:
                    since_fs += 1
                if fs:
                    if since_fs is not None and since_fs != frame_len:
                        self.errors.append(f"t={t}: frame sync after {since_fs} clocks, not {frame_len}")
                    if cur is not None:
                        self.errors.append(f"t={t}: frame sync inside a frame (bit {count})")
                    since_fs = 0
                    cur, count = [0] * self.slots, 0
