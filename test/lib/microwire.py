# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Independent 93C46 Microwire EEPROM model, x16 organisation (held-out
protocol #15), written from the Microchip 93AA46/93LC46/93C46 data sheet, not
from the chip or the firmware:

- CS high selects the device; DI is latched on every rising SK edge (setup
  tDIS >= 100 ns, checked); an instruction starts with the first 1 on DI
  (start bit), then a 2-bit opcode and a 6-bit address (64 words of 16 bits);
- READ (10): after the rising edge that latches A0, DO drives a dummy 0, then
  each rising edge shifts out the next data bit, MSB first (tPD = 250 ns
  here, 400 ns max in the data sheet); the read continues with the next
  address while SK runs (sequential read);
- EWEN (00 11xxxx) / EWDS (00 00xxxx) enable or disable erase and write
  (disabled after power-up);
- WRITE (01) takes 16 data bits, ERASE (11) none; the self-timed cycle starts
  when CS falls (only if enabled) and lasts T_WC (1 ms here, at most 6 ms in
  the data sheet: the master polls, so the length does not change the test);
  ERAL (00 10xxxx) and WRAL (00 01xxxx) act on all words;
- status: while CS is high outside an instruction, DO shows busy (0) or
  ready (1); with CS low DO is high impedance (read here as 1, pull-up);
- CS must be low for at least tCSL = 250 ns between instructions (checked).
"""

import cocotb
from cocotb.triggers import Edge, ReadOnly, Timer
from cocotb.utils import get_sim_time

from .pins import bit, ui_pins

T_PD_NS = 250
T_DIS_NS = 100
T_CSL_NS = 250
T_WC_NS = 1_000_000


class Eeprom93C46:
    def __init__(self, dut, cs_uo, sk_uo, di_uo, do_ui, mem=None):
        self.dut, self.cs, self.sk, self.di = dut, cs_uo, sk_uo, di_uo
        self.do = do_ui
        self.ui = ui_pins(dut)
        self.mem = list(mem) if mem else [(0x1111 * (i % 15)) & 0xFFFF for i in range(64)]
        self.enabled = False
        self.busy_until = 0
        self.errors, self.log = [], []
        self._task = None

    def start(self):
        self._set_do(1)
        self._task = cocotb.start_soon(self._run())

    def stop(self):
        if self._task:
            self._task.cancel()

    def _set_do(self, v):
        self.ui.set(self.do, v)

    async def _do_later(self, v):
        await Timer(T_PD_NS, unit="ns")
        self._set_do(v)

    def _busy(self, t):
        return t < self.busy_until

    async def _run(self):
        await ReadOnly()
        o = self.dut.uo_out
        cs, sk, di = bit(o, self.cs), bit(o, self.sk), bit(o, self.di)
        t_di = t_cs_fall = -1e18
        state, bits, op, addr, word, out = "idle", [], None, 0, 0, []
        while True:
            await Edge(self.dut.uo_out)
            await ReadOnly()
            t = get_sim_time("ns")
            ncs, nsk, ndi = bit(o, self.cs), bit(o, self.sk), bit(o, self.di)
            if ndi != di:
                t_di, di = t, ndi
            if ncs != cs:
                cs = ncs
                if cs:                                         # selected
                    if t - t_cs_fall < T_CSL_NS:
                        self.errors.append(f"t={t}: CS low only {t - t_cs_fall:.0f} ns")
                    if nsk:
                        self.errors.append(f"t={t}: SK high when CS rose")
                    state, bits = "wait_start", []
                    cocotb.start_soon(self._do_later(0 if self._busy(t) else 1))   # status
                    self._status_watch(t)
                else:                                          # deselected
                    t_cs_fall = t
                    if state == "write_done" or state == "erase_done" or state == "all_done":
                        if self.enabled:
                            self._commit(op, addr, word)
                            self.busy_until = t + T_WC_NS
                        else:
                            self.log.append(("ignored", op, addr))
                    state = "idle"
                    cocotb.start_soon(self._do_later(1))   # DO released (high impedance)
                sk = nsk
                continue
            if nsk != sk:
                sk = nsk
                if not (cs and sk):
                    continue
                # rising SK with CS high: latch DI
                if t - t_di < T_DIS_NS:
                    self.errors.append(f"t={t}: DI set up only {t - t_di:.0f} ns before SK")
                if state == "wait_start":
                    if di == 1:
                        state, bits = "cmd", []
                        if self._busy(t):
                            self.errors.append(f"t={t}: instruction while busy")
                elif state == "cmd":
                    bits.append(di)
                    if len(bits) == 8:
                        op = bits[0] << 1 | bits[1]
                        addr = sum(b << (5 - i) for i, b in enumerate(bits[2:]))
                        self._decode(t, op, addr)
                        if op == 2:
                            state, out = "read", [0] + self._word_bits(addr)
                            cocotb.start_soon(self._do_later(out.pop(0)))   # dummy 0
                        elif op == 1 or (op == 0 and addr >> 4 == 1):
                            state, word, bits = "data", 0, []
                        elif op == 3 or (op == 0 and addr >> 4 == 2):
                            state = "erase_done" if op == 3 else "all_done"
                            word = 0xFFFF
                        else:
                            state = "done"
                elif state == "data":
                    bits.append(di)
                    if len(bits) == 16:
                        word = sum(b << (15 - i) for i, b in enumerate(bits))
                        state = "write_done" if op == 1 else "all_done"
                elif state == "read":
                    if not out:
                        addr = (addr + 1) & 63
                        out = self._word_bits(addr)
                        self.log.append(("read+", addr, self.mem[addr]))
                    cocotb.start_soon(self._do_later(out.pop(0)))

    def _status_watch(self, t):
        if self._busy(t):
            cocotb.start_soon(self._ready_later(self.busy_until - t))

    async def _ready_later(self, ns):
        await Timer(ns, unit="ns")
        self._set_do(1)                         # ready (or released, if CS fell meanwhile)

    def _word_bits(self, a):
        return [(self.mem[a] >> (15 - i)) & 1 for i in range(16)]

    def _decode(self, t, op, addr):
        if op == 0:
            sub = addr >> 4
            if sub == 3:
                self.enabled = True
                self.log.append(("ewen",))
            elif sub == 0:
                self.enabled = False
                self.log.append(("ewds",))
        elif op == 2:
            self.log.append(("read", addr, self.mem[addr]))

    def _commit(self, op, addr, word):
        if op == 1:
            self.mem[addr] = word
            self.log.append(("write", addr, word))
        elif op == 3:
            self.mem[addr] = 0xFFFF
            self.log.append(("erase", addr))
        else:                                       # ERAL / WRAL
            self.mem = [word] * 64
            self.log.append(("all", word))
