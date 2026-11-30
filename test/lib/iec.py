# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Independent Commodore serial bus (IEC) device model, a disk drive at
device number 8 (held-out protocol #10), written from Jim Butterfield, "How
the VIC/64 Serial Bus Works", Compute! July 1985, not from the chip or the
firmware.

ATN, CLK and DATA are open-collector lines; "true" is low. Byte transfer
(talker -> listeners), LSB first:
  1. the talker releases CLK: ready to send; listeners hold DATA true until
     they are ready, then release it;
  2. if the talker pulls CLK true within 200 us it is a normal byte; if it
     waits longer it signals EOI (last byte), which the listener acknowledges
     by pulling DATA true for at least 60 us;
  3. for each bit the talker sets DATA (released = 1) while CLK is true,
     then releases CLK for at least 20 us (Tv): the listener reads DATA while
     CLK is released; data set-up before CLK is released >= 20 us (Ts);
  4. after the 8th bit the talker holds CLK true and releases DATA; the
     listener acknowledges the frame by pulling DATA true within 1 ms.
ATN true (from the controller): every device pulls DATA true within 1 ms
and listens; the bytes are commands: LISTEN 0x20+n, UNLISTEN 0x3F, TALK
0x40+n, UNTALK 0x5F, SECOND 0x60+sa, CLOSE 0xE0+sa, OPEN 0xF0+sa.
Turnaround after TALK: the controller pulls DATA true, releases ATN and CLK;
the device pulls CLK true, releases DATA and becomes the talker.

The drive keeps one buffer per channel: bytes after OPEN are the channel's
name, bytes sent to a listening channel are stored, and a talking channel
sends its stored bytes (EOI on the last).
"""

import cocotb
from cocotb.triggers import ClockCycles

US = 1000  # ns


class IecDrive:
    def __init__(self, bus, data, clk, atn, clk_ns, device=8):
        self.bus, self.pd, self.pc, self.pa = bus, data, clk, atn
        self.ns, self.dev = clk_ns, device
        self.name = "iec"
        self.t = 0
        self.errors, self.log = [], []
        self.channels, self.names = {}, {}
        self._task = None
        self.poll = 10          # cycles between line samples (200 ns)

    def step(self, t):
        self.t = t

    def start(self):
        self._task = cocotb.start_soon(self._run())

    def stop(self):
        if self._task:
            self._task.cancel()

    # -- lines ---------------------------------------------------------------
    def now(self):
        return self.t * self.ns

    def lv(self, p):
        return self.bus.level[p]

    def pull(self, p, low):
        self.bus.set_low(self.name + str(p), p, low)

    async def wait_us(self, us):
        await ClockCycles(self.bus.dut.clk, int(us * US / self.ns))

    async def until(self, cond, timeout_us, what):
        t0 = self.now()
        while not cond():
            if self.now() - t0 > timeout_us * US:
                raise TimeoutError(what)
            await ClockCycles(self.bus.dut.clk, self.poll)
        return self.now() - t0

    # -- listener ------------------------------------------------------------
    async def receive_byte(self):
        """We hold DATA true. Returns (byte, eoi), or None if ATN changed."""
        atn0 = self.lv(self.pa)
        await self.until(lambda: self.lv(self.pc) == 1 or self.lv(self.pa) != atn0, 1e6, "talker ready")
        if self.lv(self.pa) != atn0:
            return None
        await self.wait_us(40)                       # listener hold-off
        self.pull(self.pd, False)                    # ready for data
        eoi = False
        try:
            await self.until(lambda: self.lv(self.pc) == 0, 200, "CLK true")
        except TimeoutError:
            eoi = True                               # talker waited: EOI
            self.pull(self.pd, True)
            await self.wait_us(80)
            self.pull(self.pd, False)
            await self.until(lambda: self.lv(self.pc) == 0, 1e5, "CLK true after EOI")
        b, last_d, t_d = 0, self.lv(self.pd), self.now()
        for i in range(8):
            while self.lv(self.pc) == 0:             # CLK true: data may change
                d = self.lv(self.pd)
                if d != last_d:
                    last_d, t_d = d, self.now()
                await ClockCycles(self.bus.dut.clk, self.poll)
            t_rel = self.now()
            if t_rel - t_d < 20 * US - 400:
                self.errors.append(f"t={t_rel}: data set-up {(t_rel - t_d) / US:.1f} us before CLK release")
            bit = self.lv(self.pd)
            await self.until(lambda: self.lv(self.pc) == 0, 1e4, "CLK true after a bit")
            if self.now() - t_rel < 20 * US - 400:
                self.errors.append(f"t={t_rel}: CLK released only {(self.now() - t_rel) / US:.1f} us")
            b |= bit << i
            last_d, t_d = self.lv(self.pd), self.now()
        await self.wait_us(30)
        self.pull(self.pd, True)                     # frame acknowledge
        return b, eoi

    # -- talker --------------------------------------------------------------
    async def send_byte(self, b, eoi):
        """We hold CLK true; the listener holds DATA true."""
        await self.wait_us(60)
        self.pull(self.pc, False)                    # ready to send
        await self.until(lambda: self.lv(self.pd) == 1, 1e5, "listener ready for data")
        if eoi:
            await self.until(lambda: self.lv(self.pd) == 0, 1e3, "EOI acknowledge")
            await self.until(lambda: self.lv(self.pd) == 1, 1e3, "EOI acknowledge end")
            await self.wait_us(30)
        else:
            await self.wait_us(60)
        self.pull(self.pc, True)
        for i in range(8):
            self.pull(self.pd, not (b >> i) & 1)
            await self.wait_us(60)                   # Ts
            self.pull(self.pc, False)
            await self.wait_us(60)                   # Tv
            self.pull(self.pc, True)
        self.pull(self.pd, False)
        await self.until(lambda: self.lv(self.pd) == 0, 1e3, "frame acknowledge")
        await self.wait_us(100)                      # Tbb

    # -- main loop -------------------------------------------------------------
    async def _run(self):
        listening = talking = False
        sa = None
        mode = None
        try:
            while True:
                if self.lv(self.pa) == 0:            # ATN: commands
                    await self.wait_us(100)
                    self.pull(self.pc, False)
                    self.pull(self.pd, True)
                    while self.lv(self.pa) == 0:
                        r = await self.receive_byte()
                        if r is None:
                            break
                        c, _ = r
                        self.log.append(("cmd", c))
                        if c == 0x20 + self.dev:
                            listening, talking = True, False
                        elif c == 0x3F:
                            listening = False
                        elif c == 0x40 + self.dev:
                            talking, listening = True, False
                        elif c == 0x5F:
                            talking = False
                        elif c & 0xF0 in (0x60, 0xE0, 0xF0) and (listening or talking):
                            sa, mode = c & 0x0F, c & 0xF0
                            if mode == 0xF0:
                                self.names[sa] = b""
                            elif mode == 0xE0:
                                self.log.append(("close", sa, self.names.get(sa)))
                    # ATN released
                    if listening and sa is not None:
                        await self.listen_data(sa, mode)
                    elif talking and sa is not None:
                        await self.turnaround()
                        await self.talk_data(sa)
                        talking = False
                    else:
                        self.pull(self.pd, False)
                        self.pull(self.pc, False)
                        await self.until(lambda: self.lv(self.pa) == 0, 1e6, "next ATN")
                else:
                    await ClockCycles(self.bus.dut.clk, self.poll)
        except TimeoutError as e:
            self.errors.append(f"t={self.now()}: timeout waiting for {e}")
            self.pull(self.pd, False)
            self.pull(self.pc, False)

    async def listen_data(self, sa, mode):
        while True:
            r = await self.receive_byte()
            if r is None:
                return                                # ATN again
            b, eoi = r
            if mode == 0xF0:
                self.names[sa] += bytes([b])
            else:
                self.channels.setdefault(sa, bytearray()).append(b)
            self.log.append(("data", sa, b, eoi))

    async def turnaround(self):
        await self.until(lambda: self.lv(self.pc) == 1, 1e4, "controller releases CLK (turnaround)")
        if self.lv(self.pd) != 0:
            self.errors.append("turnaround: the controller does not hold DATA true")
        self.pull(self.pc, True)
        await self.wait_us(80)
        self.pull(self.pd, False)
        self.log.append(("turnaround",))

    async def talk_data(self, sa):
        data = bytes(self.channels.get(sa, b""))
        for i, b in enumerate(data):
            if self.lv(self.pa) == 0:
                break
            await self.send_byte(b, eoi=(i == len(data) - 1))
            self.log.append(("sent", sa, b))
        self.pull(self.pc, False)
        await self.until(lambda: self.lv(self.pa) == 0, 1e6, "UNTALK")
