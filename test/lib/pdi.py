# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Independent Atmel ATxmega PDI device model (held-out protocol #3), written
from the Program and Debug Interface chapter of the Atmel AVR XMEGA AU
manual, not from the chip or the firmware:

- PDI_CLK comes from the programmer; both sides sample PDI_DATA on the rising
  edge and change it on the falling edge;
- frames: start 0, 8 data bits LSB first, even parity, two stop bits 1;
- the interface is enabled after PDI_DATA has been high for at least 16
  PDI_CLK cycles;
- instructions (opcode in bits 7:5): LDS 000 / STS 010 (address size bits
  3:2 + 1 bytes, data size bits 1:0 + 1 bytes), LD 001 / ST 011 (pointer
  mode bits 3:2: *(ptr), *(ptr++), ptr, ptr++; data size bits 1:0 + 1),
  LDCS 100 / STCS 110 (register bits 3:0: 0 STATUS, 1 RESET, 2 CTRL),
  REPEAT 101 (count, the next instruction runs count + 1 times), KEY 111
  (8 key bytes; the NVM key 0x1289AB45CDD888FF sets STATUS.NVMEN, bit 1);
- after an instruction that returns data, the device waits the guard time
  (CTRL.GTVAL: 0 = 128, 1 = 64, 2 = 32, 3 = 16, 4 = 8, 5 = 4, 6 and 7 = 2
  idle bits) and then sends its bytes; the programmer must not drive the
  line meanwhile (a low from the programmer while the device sends is
  reported as contention);
- multi-byte values are little endian.

Data memory: a dict (address -> byte) with a few preset values.
"""

from .pins import bit

NVM_KEY = 0x1289AB45CDD888FF
GT_BITS = [128, 64, 32, 16, 8, 4, 2, 2]


class PdiDevice:
    """Device on OpenDrainBus pin `data` (uio); PDI_CLK on uo pin `clk_uo`."""

    def __init__(self, bus, data, clk_uo, mem=None):
        self.bus, self.data, self.clk = bus, data, clk_uo
        self.name = "pdi"
        self.mem = dict(mem or {})
        self.status = 0
        self.reset_reg = 0
        self.ctrl = 0
        self.ptr = 0
        self.errors, self.log = [], []
        self.enabled = False
        self.ones = 0
        self.pclk = 0
        self.rx = None            # bits of the frame being received
        self.insn = None          # pending instruction state
        self.tx = []              # bits to send (LSB of each frame first)
        self.tx_wait = 0          # idle bits before sending
        self.driving = False
        self.repeat = 0

    # -- line ------------------------------------------------------------
    def _drive(self, v):
        self.driving = v is not None
        self.bus.set_low(self.name, self.data, v == 0)

    def step(self, t):
        clk = bit(self.bus.dut.uo_out, self.clk)
        if clk == self.pclk:
            return
        self.pclk = clk
        if clk:
            self._rise()
        else:
            self._fall()

    def _chip_pulls_low(self):
        cl = self.bus._chip_low
        return cl[self.data] if not isinstance(cl, dict) else cl.get(self.data, False)

    def _rise(self):
        lvl = self.bus.level[self.data]
        if self.driving or self.tx_wait or self.tx:
            if self._chip_pulls_low():
                self.errors.append("contention: the programmer pulls PDI_DATA low while the device has the line")
            return
        if not self.enabled:
            self.ones = self.ones + 1 if lvl else 0
            if self.ones >= 16:
                self.enabled = True
                self.log.append(("enabled",))
            return
        if self.rx is None:
            if lvl == 0:
                self.rx = []
            return
        self.rx.append(lvl)
        if len(self.rx) == 11:
            data = sum(b << i for i, b in enumerate(self.rx[:8]))
            par, s1, s2 = self.rx[8], self.rx[9], self.rx[10]
            self.rx = None
            if (bin(data).count("1") + par) % 2:
                self.errors.append(f"parity error in {data:#04x}")
            if not (s1 and s2):
                self.errors.append(f"stop bits {s1}{s2} after {data:#04x}")
            self._byte(data)

    def _fall(self):
        # the device changes PDI_DATA on the falling edge
        if self.tx_wait:
            self.tx_wait -= 1
            self._drive(1)
            return
        if self.tx:
            self._drive(self.tx.pop(0))
            return
        if self.driving:
            self._drive(None)

    def _send(self, values):
        frames = []
        for v in values:
            bits = [(v >> i) & 1 for i in range(8)]
            frames += [0] + bits + [sum(bits) & 1, 1, 1]
        self.tx_wait = GT_BITS[self.ctrl & 7]
        self.tx = frames
        self.log.append(("sent", list(values)))

    # -- instructions ------------------------------------------------------
    def _byte(self, b):
        if self.insn is None:
            op, a32, a10 = b >> 5, (b >> 2) & 3, b & 3
            self.insn = {"op": op, "a": a32, "d": a10, "bytes": [], "b": b}
            need = {0: a32 + 1, 2: a32 + 1 + a10 + 1, 1: 0, 3: a10 + 1, 4: 0, 6: 1, 5: a10 + 1, 7: 8}[op]
            if op == 3 and self.repeat:
                need = (a10 + 1) * (self.repeat + 1)
            self.insn["need"] = need
            if need == 0:
                self._exec()
            return
        self.insn["bytes"].append(b)
        if len(self.insn["bytes"]) == self.insn["need"]:
            self._exec()

    def _le(self, bs):
        return sum(v << (8 * i) for i, v in enumerate(bs))

    def _exec(self):
        i, self.insn = self.insn, None
        op, bs = i["op"], i["bytes"]
        reps = self.repeat + 1
        if op != 5:
            self.repeat = 0
        if op == 4:                                   # LDCS
            reg = i["b"] & 15
            v = {0: self.status, 1: self.reset_reg, 2: self.ctrl}.get(reg, 0)
            self.log.append(("ldcs", reg, v))
            self._send([v])
        elif op == 6:                                 # STCS
            reg = i["b"] & 15
            if reg == 1:
                self.reset_reg = bs[0]
            elif reg == 2:
                self.ctrl = bs[0]
            self.log.append(("stcs", reg, bs[0]))
        elif op == 7:                                 # KEY
            key = self._le(bs)
            if key == NVM_KEY:
                self.status |= 0x02
            self.log.append(("key", key))
        elif op == 5:                                 # REPEAT
            self.repeat = self._le(bs)
            self.log.append(("repeat", self.repeat))
        elif op == 0:                                 # LDS
            addr = self._le(bs)
            n = i["d"] + 1
            v = [self.mem.get(addr + k, 0) for k in range(n)]
            self.log.append(("lds", addr, v))
            self._send(v)
        elif op == 2:                                 # STS
            na = i["a"] + 1
            addr = self._le(bs[:na])
            for k, v in enumerate(bs[na:]):
                self.mem[addr + k] = v
            self.log.append(("sts", addr, bs[na:]))
        elif op in (1, 3):                            # LD / ST
            mode, n = i["a"], i["d"] + 1
            if op == 3 and mode in (2, 3):            # ST ptr: set the pointer
                self.ptr = self._le(bs[:n])
                self.log.append(("ptr", self.ptr))
                return
            if op == 3:
                for r in range(len(bs) // n):
                    for k in range(n):
                        self.mem[self.ptr + k] = bs[r * n + k]
                    if mode == 1:
                        self.ptr += n
                self.log.append(("st", list(bs)))
            else:
                out = []
                for r in range(reps):
                    out += [self.mem.get(self.ptr + k, 0) for k in range(n)]
                    if mode == 1:
                        self.ptr += n
                self.log.append(("ld", out))
                self._send(out)
