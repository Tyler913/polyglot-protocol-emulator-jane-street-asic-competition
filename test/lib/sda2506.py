# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Independent Siemens SDA 2506-5 model (held-out protocol #18), a 128 x 8
EEPROM on three lines, written from the Siemens data sheet (Semiconductor
Group, 06.94), not from the chip or the firmware:

- CE = 1: control information is clocked in on D by the clock F, LSB first:
  read = A0..A6 then CB = 0 (8 bits); erase = A0..A6, CB = 1; write =
  D0..D7, A0..A6, CB = 1 (16 bits). Each bit is taken at the falling F edge;
  D must be stable 2.5 us before and after it (tHD).
- Read: with CB = 0, CE falling starts a readout. The first F pulse after
  CE = 0 loads the word into the shift register; at its trailing edge D goes
  low impedance and shows D0, and every further pulse shifts out the next bit
  (tDD <= 2.5 us after the falling edge; 1 us here). D is released when CE
  rises. D is an open-drain output.
- Reprogram: with CB = 1, the level of D while CE falls selects erase (1:
  word set to FF) or write (0: zeros written where the shift register has
  zeros). A start pulse on F follows; D must stay stable until its falling
  edge; programming runs from that edge until CE rises and needs at least
  tER = tWR = 10 ms. Erase followed by write needs no new data: the shift
  register keeps the control word.
- F high 2.5 .. 60 us, F low >= 5 us, CE edge to F edge >= 5 us (tCE),
  all checked.
"""

import cocotb
from cocotb.triggers import Timer

from .pins import bit

T_HIGH = (2500, 60000)
T_LOW_MIN = 5000
T_CE = 5000
T_HD = 2500
T_DD = 1000
T_PROG_MIN = 10_000_000


class Sda2506:
    """Device on OpenDrainBus pin `d` (uio), clock F and CE on uo pins."""

    def __init__(self, bus, d, f_uo, ce_uo, clk_ns, mem=None):
        self.bus, self.d, self.f, self.ce, self.ns = bus, d, f_uo, ce_uo, clk_ns
        self.name = "sda2506"
        self.mem = list(mem) if mem else [(37 * i + 11) & 0xFF for i in range(128)]
        self.sr = []            # bits shifted in while CE = 1 (oldest first)
        self.errors, self.log = [], []
        self.pce = self.pf = None
        self.t_ce = self.t_f = -1e18
        self.t_d = -1e18
        self.pd = 1
        self.mode = None        # None, 'read', 'prog'
        self.prog = None        # (kind, start time)
        self.pulses = 0
        self.out_bits = []
        self.f_rise = None

    def step(self, t):
        o = self.bus.dut.uo_out
        ce, f = bit(o, self.ce), bit(o, self.f)
        d = self.bus.level[self.d]
        tn = t * self.ns
        if self.pce is None:
            self.pce, self.pf, self.pd = ce, f, d
            return
        if d != self.pd:
            if self.f_low_since is not None and tn - self.f_low_since < T_HD and self.mode != "read":
                self.errors.append(f"t={tn}: D changed {tn - self.f_low_since:.0f} ns after F fell")
            self.t_d, self.pd = tn, d
        if f != self.pf:
            if tn - self.t_ce < T_CE:
                self.errors.append(f"t={tn}: F edge {tn - self.t_ce:.0f} ns after a CE edge")
            if f:
                if self.f_low_since is not None and tn - self.f_low_since < T_LOW_MIN:
                    self.errors.append(f"t={tn}: F low for {tn - self.f_low_since:.0f} ns")
                self.f_rise = tn
                if self.mode == "prog" and self.prog_pulse is None:
                    self.prog_pulse = "rise"
            else:
                hi = tn - self.f_rise
                if not T_HIGH[0] <= hi <= T_HIGH[1]:
                    self.errors.append(f"t={tn}: F high for {hi:.0f} ns")
                if tn - self.t_d < T_HD and self.mode != "read":
                    self.errors.append(f"t={tn}: D changed {tn - self.t_d:.0f} ns before F fell")
                self.f_low_since = tn
                self._fall(tn, ce, d)
            self.pf = f
        if ce != self.pce:
            if tn - self.t_f < T_CE:
                self.errors.append(f"t={tn}: CE edge {tn - self.t_f:.0f} ns after an F edge")
            self._ce(tn, ce, d)
            self.t_ce, self.pce = tn, ce

    f_low_since = None
    prog_pulse = None

    def _fall(self, tn, ce, d):
        self.t_f = tn
        if ce:                                  # control word entry
            self.sr.append(d)
            self.sr = self.sr[-16:]
        elif self.mode == "read":
            self.pulses += 1
            if self.pulses == 1:
                self.out_bits = [(self.word >> i) & 1 for i in range(8)]
            if self.out_bits:
                cocotb.start_soon(self._drive_later(self.out_bits.pop(0)))
            else:
                cocotb.start_soon(self._drive_later(1))
        elif self.mode == "prog" and self.prog_pulse == "rise":
            self.prog_pulse = "done"
            self.prog_start = tn

    async def _drive_later(self, v):
        await Timer(T_DD, unit="ns")
        if self.mode == "read":
            self.bus.set_low(self.name, self.d, v == 0)

    def _ce(self, tn, ce, d):
        if not ce:                              # CE falling: chip enable
            if not self.sr:
                return
            cb = self.sr[-1]
            addr = sum(b << i for i, b in enumerate(self.sr[-8:-1]))
            if cb == 0:
                self.mode, self.pulses = "read", 0
                self.word = self.mem[addr]
                self.addr = addr
                self.log.append(("read", addr, self.word))
            else:
                self.mode = "prog"
                self.kind = "erase" if d else "write"
                self.addr = addr
                self.data = sum(b << i for i, b in enumerate(self.sr[-16:-8])) if len(self.sr) >= 16 else None
                self.prog_pulse = None
        else:                                   # CE rising: reset, end of programming
            if self.mode == "read":
                self.bus.set_low(self.name, self.d, False)
            elif self.mode == "prog":
                if self.prog_pulse != "done":
                    self.errors.append(f"t={tn}: CE rose without a start pulse")
                elif tn - self.prog_start < T_PROG_MIN:
                    self.errors.append(f"t={tn}: programming for only {(tn - self.prog_start) / 1e6:.2f} ms")
                elif self.kind == "erase":
                    self.mem[self.addr] = 0xFF
                    self.log.append(("erase", self.addr))
                elif self.data is None:
                    self.errors.append(f"t={tn}: write without data in the shift register")
                else:
                    self.mem[self.addr] &= self.data
                    self.log.append(("write", self.addr, self.data))
            self.mode = None
