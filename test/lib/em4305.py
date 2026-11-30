# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Independent EM4205/EM4305 tag model (held-out protocol #7), written from
EM Microelectronic's application note AN604010 ("EM4095 AFE communication
with EM4205/EM4305: basic principles", 2014), not from the chip or the
firmware.

Downlink (reader -> tag): 100 % AM of the 125 kHz field (RF clock fc = 8 us):
  - first field stop: field off for 32 to 100 RF cycles, then on for 17;
  - then the bits, each 32 RF cycles: '0' = field off 15 cycles then on 17,
    '1' = on 32;
  - a leading '0'; the 3 command bits with even parity (LSB first: Write
    Word is 0,1,0,1 and Read Word 1,0,0,1 in sending order, Login 0,0,1,1);
    the address A0..A3, two zeros and a parity bit; for Write Word and
    Login the data D0..D7 P0, D8..D15 P1, D16..D23 P2, D24..D31 P3, the
    column parities PC0..PC7 and a final '0'.
Uplink (tag -> reader), here on the reader's demodulator output: after a
Read Word, tPP (1 ms here) later, the tag sends the OK pattern 0000 1010
and the 45 bits of the word in the same structure (rows with parity,
column parity, final 0); after a Write Word, tWEE (2 ms here) later, the
OK pattern alone; ERR pattern 0000 0001 on a parity error. Encoding RF/64
Manchester; here a 0 is low then high and a 1 high then low, the line
idling high (the model's convention for the demodulator output).

The field is seen as the reader's antenna drive (one uo pin): a field stop
is an absence of carrier edges; the first carrier after reset, or after
more than 1000 RF cycles without one, powers the tag up and is no stop. The model checks the field-stop lengths,
the gap and bit timing on the 32-cycle grid, all parities, and that the
field stays on while the tag answers.
"""

import cocotb
from cocotb.triggers import Edge, First, ReadOnly, Timer
from cocotb.utils import get_sim_time

from .pins import bit, ui_pins

FC = 8000            # ns per RF cycle at 125 kHz
OK = [0, 0, 0, 0, 1, 0, 1, 0]
ERR = [0, 0, 0, 0, 0, 0, 0, 1]
T_PP = 1_000_000
T_WEE = 2_000_000


def word_bits(w):
    """Rows D0..D7 P0 ... D24..D31 P3, column parities, final 0."""
    out = []
    rows = [(w >> (8 * r)) & 0xFF for r in range(4)]
    for b in rows:
        bits = [(b >> i) & 1 for i in range(8)]
        out += bits + [sum(bits) & 1]
    for i in range(8):
        out.append(sum((b >> i) & 1 for b in rows) & 1)
    return out + [0]


def parse_word(bits):
    """45 bits -> (word, parity ok)."""
    ok, w, rows = True, 0, []
    for r in range(4):
        d = bits[9 * r: 9 * r + 8]
        if sum(d) & 1 != bits[9 * r + 8]:
            ok = False
        v = sum(b << i for i, b in enumerate(d))
        rows.append(v)
        w |= v << (8 * r)
    for i in range(8):
        if sum((v >> i) & 1 for v in rows) & 1 != bits[36 + i]:
            ok = False
    if bits[44] != 0:
        ok = False
    return w, ok


class Em4305Tag:
    def __init__(self, dut, ant_uo, demod_ui, words=None):
        self.dut, self.ant, self.demod = dut, ant_uo, demod_ui
        self.ui = ui_pins(dut)
        self.words = dict(words or {})
        self.errors, self.log = [], []
        self.answering = False
        self._task = None

    def start(self):
        self.ui.set(self.demod, 1)
        self._task = cocotb.start_soon(self._run())

    def stop(self):
        if self._task:
            self._task.cancel()

    def now(self):
        return get_sim_time("ns")

    async def _run(self):
        last = None                            # no carrier yet: the tag is unpowered
        cmd_t0, gaps = None, []
        while True:
            tmo = Timer(64 * FC, unit="ns")
            r = await First(Edge(self.dut.uo_out), tmo)
            t = self.now()
            if r is tmo:
                if cmd_t0 is not None and t - cmd_t0 > 6 * 32 * FC:
                    cmd_t0, gaps = self._maybe_end(cmd_t0, gaps, t)
                continue
            await ReadOnly()
            if not bit(self.dut.uo_out, self.ant):
                continue                       # count rising carrier edges only
            if last is None or t - last > 1000 * FC:
                last = t                       # field (re)appears: power-on, not a field stop
                cmd_t0 = None
                continue
            gap = t - last
            last = t
            if gap < 4 * FC:
                if cmd_t0 is not None:
                    cmd_t0, gaps = self._maybe_end(cmd_t0, gaps, t)
                continue
            # a field stop of about `gap` (from the last rising edge before it)
            off = gap - FC
            if self.answering:
                self.errors.append(f"t={t}: field stopped while the tag answers")
            if cmd_t0 is None:
                if off >= 32 * FC - FC // 2:
                    cmd_t0 = t + 17 * FC           # first bit starts 17 cycles after the FFS
                    gaps = []
                    if off > 100 * FC:
                        self.errors.append(f"t={t}: first field stop {off / FC:.1f} cycles (> 100)")
                continue
            if not 12 * FC <= off <= 18 * FC:
                self.errors.append(f"t={t}: gap of {off / FC:.1f} cycles (a '0' is 15)")
            start = t - off
            k = (start - cmd_t0) / (32 * FC)
            if abs(k - round(k)) > 0.1:
                self.errors.append(f"t={t}: gap at bit position {k:.2f}, not on the 32-cycle grid")
            gaps.append(round(k))

    def _maybe_end(self, t0, gaps, t):
        """Decide the command once enough bit times have passed."""
        n_done = int((t - t0) / (32 * FC))
        bits = lambda n: [0 if i in gaps else 1 for i in range(n)]
        if n_done < 5:
            return t0, gaps
        b = bits(5)
        op = b[1:4]
        if b[0] != 0 or sum(op) & 1 != b[4]:
            self.errors.append(f"command bits {b}")
            return None, []
        length = {(1, 0, 0): 12, (0, 1, 0): 57, (0, 0, 1): 50}.get(tuple(op))
        if length is None:
            self.errors.append(f"unknown command {op}")
            return None, []
        if n_done < length + 1:
            return t0, gaps
        bb = bits(length)
        if max(gaps, default=0) >= length:
            self.errors.append(f"gap after the end of the command ({gaps})")
        self._command(tuple(op), bb, t0 + length * 32 * FC)
        return None, []

    def _command(self, op, b, t_end):
        if op == (0, 0, 1):
            self.log.append(("login", parse_word(b[5:50])))
            return
        a = b[5:12]
        addr = sum(v << i for i, v in enumerate(a[:4]))
        if a[4:6] != [0, 0] or sum(a[:6]) & 1 != a[6]:
            self.errors.append(f"address bits {a}")
            cocotb.start_soon(self._answer(T_PP, ERR))
            return
        if op == (0, 1, 0):
            w, ok = parse_word(b[12:57])
            self.log.append(("write", addr, w, ok))
            if ok:
                self.words[addr] = w
            else:
                self.errors.append("write word: parity error")
            cocotb.start_soon(self._answer(T_WEE, OK if ok else ERR))
        else:
            w = self.words.get(addr, 0)
            self.log.append(("read", addr, w))
            cocotb.start_soon(self._answer(T_PP, OK + word_bits(w)))

    async def _answer(self, delay, bits):
        await Timer(delay, unit="ns")
        self.answering = True
        half = 32 * FC
        for b in bits:                         # Manchester: 0 = low, high; 1 = high, low
            self.ui.set(self.demod, b)
            await Timer(half, unit="ns")
            self.ui.set(self.demod, 1 - b)
            await Timer(half, unit="ns")
        self.ui.set(self.demod, 1)
        self.answering = False
        self.log.append(("answered", bits[:8]))
