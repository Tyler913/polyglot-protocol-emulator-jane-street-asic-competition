# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Independent STM8 SWIM target model (held-out protocol #23), written from
ST's UM0470 "STM8 SWIM communication protocol and debug module", not from
the chip or the firmware. Low-speed mode only:

- SWIM is one open-drain line with a pull-up; the SWIM clock is HSI/2 =
  8 MHz (125 ns);
- activation: four pulses at 1 kHz then four at 2 kHz on the line (each a low
  half and a high half); the target then answers with a synchronization
  frame: the line low for 128 SWIM clocks (16 us);
- a bit is 22 SWIM clocks: '0' = low 20 clocks then high 2, '1' = low 2
  clocks then high 20; the receiver decides by the length of the low part
  (here: less than 11 clocks = 1);
- a frame is a header bit (0 from the host, 1 from the target), the payload
  MSB first (3 bits for a command, 8 for a byte), and a parity bit (XOR of
  the payload bits); the receiver answers with one bit: 1 = ACK, 0 = NACK;
- commands: SRST 000, ROTF 001 (read on the fly), WOTF 010 (write on the
  fly), followed by N (byte count) and the 24-bit address @E @H @L. For WOTF
  the host then sends N bytes; for ROTF the target sends N bytes, each
  acknowledged by the host.
- the target starts its own bits (ACK, data) one bit time after the falling
  edge of the last bit it received, and expects the host's ACK within 128
  SWIM clocks of the end of its frame.
"""

CLK_NS = 125            # SWIM clock (HSI/2)
BIT = 22


class SwimTarget:
    """Target on OpenDrainBus pin `pin` (uio)."""

    def __init__(self, bus, pin, clk_ns, mem=None):
        self.bus, self.pin, self.ns = bus, pin, clk_ns
        self.name = "swim"
        self.mem = dict(mem or {})
        self.errors, self.log = [], []
        self.plevel = 1
        self.t_fall = None
        self.state = "off"
        self.pulses = []          # (low ns, high ns) during activation
        self.t_rise = None
        self.actions = []         # (time ns, pull low?) scheduled line changes
        self.rx = None            # bits of the frame being received
        self.expect = "cmd"
        self.wait_ack = None      # time limit for the host ACK
        self.tx_queue = []        # frames to send (lists of bits)
        self.pulling = False      # the target pulls the line low now
        self.own = False          # the current low is the target's own
        self.t_low = 0

    # -- scheduled output ---------------------------------------------------
    def _schedule_bit(self, t0, b):
        low = (2 if b else 20) * CLK_NS
        self.actions += [(t0, True), (t0 + low, False)]

    def _schedule_frame(self, t0, bits):
        for i, b in enumerate(bits):
            self._schedule_bit(t0 + i * BIT * CLK_NS, b)
        return t0 + len(bits) * BIT * CLK_NS

    def step(self, t):
        tn = t * self.ns
        while self.actions and self.actions[0][0] <= tn:
            _, low = self.actions.pop(0)
            self.pulling = low
            self.bus.set_low(self.name, self.pin, low)
        if self.wait_ack is not None and tn > self.wait_ack:
            self.errors.append(f"t={tn}: no host ACK after a target frame")
            self.wait_ack = None
        lvl = self.bus.level[self.pin]
        if lvl == self.plevel:
            return
        self.plevel = lvl
        if lvl == 0:
            self.t_fall = tn
            self.own = self.pulling
            if self.t_rise is not None and self.state in ("off", "act"):
                self.pulses.append((self.t_low, tn - self.t_rise))
            return
        # rising edge: a low of this length just ended
        low = tn - self.t_fall
        self.t_low, self.t_rise = low, tn
        if self.own:
            return                         # our own pulse
        if self.state in ("off", "act"):
            self._activation(tn, low)
            return
        if self.state != "on":
            return
        b = 1 if low < 11 * CLK_NS else 0
        if low > 64 * CLK_NS:
            self.errors.append(f"t={tn}: low of {low:.0f} ns in a frame")
            return
        if self.wait_ack is not None:      # host ACK of our frame
            self.wait_ack = None
            if b != 1:
                self.errors.append(f"t={tn}: host NACK")
            self._send_next(self.t_fall + BIT * CLK_NS)
            return
        if self.rx is None:
            if b != 0:
                self.errors.append(f"t={tn}: frame header {b} from the host")
            self.rx = []
            return
        self.rx.append(b)
        n = 3 if self.expect == "cmd" else 8
        if len(self.rx) == n + 1:
            payload, par = self.rx[:n], self.rx[n]
            self.rx = None
            val = sum(v << (n - 1 - i) for i, v in enumerate(payload))
            ok = (sum(payload) & 1) == par
            if not ok:
                self.errors.append(f"t={tn}: parity error in {val:#x}")
            ack_t = self.t_fall + BIT * CLK_NS
            self._schedule_bit(ack_t, 1 if ok else 0)
            if ok:
                self._frame(val, ack_t + BIT * CLK_NS)

    def _activation(self, tn, low):
        ps = self.pulses + [(low, None)]
        # look for 4 lows of ~500 us followed by 4 of ~250 us
        lows = [p[0] for p in ps][-8:]
        if len(lows) == 8 and all(400e3 < x < 600e3 for x in lows[:4]) and all(200e3 < x < 300e3 for x in lows[4:]):
            self.state = "on"
            self.log.append(("activated", tn))
            sync = tn + 300 * CLK_NS
            self.actions += [(sync, True), (sync + 128 * CLK_NS, False)]
            self.pulses = []

    def _frame(self, val, t_next):
        e = self.expect
        if e == "cmd":
            self.cmd = val
            if val == 0:
                self.log.append(("srst",))
            elif val in (1, 2):
                self.expect, self.addr, self.n = "n", 0, 0
            else:
                self.errors.append(f"unknown command {val}")
        elif e == "n":
            self.n, self.expect, self.addr_bytes = val, "addr", []
        elif e == "addr":
            self.addr_bytes.append(val)
            if len(self.addr_bytes) == 3:
                self.addr = self.addr_bytes[0] << 16 | self.addr_bytes[1] << 8 | self.addr_bytes[2]
                if self.cmd == 2:
                    self.expect, self.k = "data", 0
                else:
                    data = [self.mem.get(self.addr + i, 0) for i in range(self.n)]
                    self.log.append(("rotf", self.addr, data))
                    self.tx_queue = [[1] + [(d >> (7 - i)) & 1 for i in range(8)] + [bin(d).count("1") & 1]
                                     for d in data]
                    self.expect = "cmd"
                    self._send_next(t_next)
        elif e == "data":
            self.mem[self.addr + self.k] = val
            self.k += 1
            if self.k == self.n:
                self.log.append(("wotf", self.addr, [self.mem[self.addr + i] for i in range(self.n)]))
                self.expect = "cmd"

    def _send_next(self, t0):
        if not self.tx_queue:
            return
        bits = self.tx_queue.pop(0)
        end = self._schedule_frame(t0, bits)
        self.wait_ack = end + 128 * CLK_NS
