# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Unmodified OpenOCD drives a JTAG chain through the chip.

OpenOCD 0.12 (the stock Ubuntu binary) talks its remote_bitbang protocol over
TCP to tools/polyglot_rbb.py, which relays the characters through the host
port (tools/polyglot_host.py, unchanged) into the chip; the chip's firmware
(sw/examples/rbb, plain C) moves TCK/TMS/TDI and samples TDO. The chain is
the independent two-device model of test_jtag (lib/jtag.py: 16-state TAP
controllers, IDCODE, BYPASS, a USER register, setup/hold checks).

OpenOCD checks both IDCODEs against the declared ones and the IR capture
bits at init, then reads device 1's IDCODE by an IR scan and writes device
0's USER register twice (getting the old values back), with device 1 in
BYPASS. Skipped when no openocd binary is found ($OPENOCD, PATH, or
~/opt/openocd extracted from the Ubuntu package without installing it)."""

import os
import shutil
import subprocess
import sys
from pathlib import Path

import cocotb
from cocotb.triggers import ClockCycles

try:
    from cocotb import bridge, resume
except ImportError:  # cocotb 2.0.x exports them from here
    from cocotb._bridge import bridge, resume

from lib.jtag import JtagChain, TapDevice
from lib import pinrec
from lib.soc import build_firmware, start

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from polyglot_host import Polyglot  # noqa: E402
from polyglot_rbb import RbbRelay, listen  # noqa: E402

ID0 = 0x4BA00477   # nearest TDI, IR 4 bits, USER = 0xA
ID1 = 0x06413041   # nearest TDO, IR 5 bits


def find_openocd():
    """(binary, environment) or None."""
    env = dict(os.environ)
    cand = os.environ.get("OPENOCD") or shutil.which("openocd")
    local = Path.home() / "opt/openocd/usr"
    if not cand and (local / "bin/openocd").exists():
        cand = str(local / "bin/openocd")
        env["LD_LIBRARY_PATH"] = str(local / "lib/x86_64-linux-gnu") + ":" + env.get("LD_LIBRARY_PATH", "")
    return (cand, env) if cand else None


class SimPort:
    """Byte-level transport for polyglot_host.Polyglot: each transaction runs
    on the simulated host port (lib/host.HostSpi) from the bridge thread."""

    def __init__(self, host, dut):
        self.host, self.dut = host, dut

    @resume
    async def transfer(self, data):
        return await self.host._xfer(list(data))

    @resume
    async def irq(self):
        await ClockCycles(self.dut.clk, 1)
        return (int(self.dut.uo_out.value) >> 6) & 1


@cocotb.test(skip=find_openocd() is None)
async def test_openocd_jtag(dut):
    openocd, env = find_openocd()
    host = await start(dut)
    dev0 = TapDevice(ir_len=4, idcode=ID0, idcode_ir=0xE, user_ir=0xA, user=0x96)
    dev1 = TapDevice(ir_len=5, idcode=ID1, idcode_ir=0x01, user_ir=0x08)
    chain = JtagChain(dut, tck=2, tms=4, tdi=3, tdo=1, devices=[dev0, dev1])
    rec = pinrec.record(dut, "openocd_jtag")
    chain.start()
    image = build_firmware("rbb")
    port = SimPort(host, dut)

    @bridge
    def session():
        chip = Polyglot(port)
        chip.run_program(image)
        while not chip.irq():                 # firmware ready
            pass
        srv = listen(0)
        tcp = srv.getsockname()[1]
        cmds = [
            "adapter driver remote_bitbang",
            "remote_bitbang host 127.0.0.1",
            f"remote_bitbang port {tcp}",
            # declared nearest TDO first
            f"jtag newtap dev1 tap -irlen 5 -ircapture 0x01 -irmask 0x03 -expected-id {ID1:#010x}",
            f"jtag newtap dev0 tap -irlen 4 -ircapture 0x01 -irmask 0x03 -expected-id {ID0:#010x}",
            "init",
            "scan_chain",
            "irscan dev1.tap 0x01",
            "echo \"idcode1=[drscan dev1.tap 32 0]\"",
            "irscan dev0.tap 0xA",
            "echo \"user_old=[drscan dev0.tap 8 0x5a]\"",
            "echo \"user_back=[drscan dev0.tap 8 0xc3]\"",
            "shutdown",
        ]
        args = [openocd, "-d2"] + [a for c in cmds for a in ("-c", c)]
        proc = subprocess.Popen(args, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        relay = RbbRelay(chip)
        srv.settimeout(30)
        conn, _ = srv.accept()
        with conn:
            relay.serve_connection(conn)
        srv.close()
        out, _ = proc.communicate(timeout=60)
        return proc.returncode, out, relay.chars, relay.requests

    try:
        rc, out, chars, requests = await session()
    finally:
        chain.stop()
        hx = lambda v: f"{v:#x}"
        # Outside judge on the pins as well: sigrok's jtag decoder must read
        # OpenOCD's IR length checks, the IDCODE read and the USER writes.
        rec.save([{"id": "jtag", "tck": "uo2", "tms": "uo4", "tdi": "uo3", "tdo": "ui1"}],
                 [{"annotation": "jtag=bitstring-tdo", "regex": r"TDO: [01]+ \((0x[0-9a-f]+)\)",
                   "texts": ["0x621", "0x21", hx(ID1), "0x21", hx(0x96 << 1), hx(0x5A << 1)],
                   "match": "subseq"}],
                 extra={"neg_wire": "uo4"})   # a dropped TMS pulse derails the TAP state
    dut._log.info("OpenOCD exit %d, %d characters in %d requests, %d TCK cycles\n%s",
                  rc, chars, requests, chain.rises, out)
    assert rc == 0, out
    assert not chain.errors, chain.errors[:5]
    for want in (f"JTAG tap: dev1.tap tap/device found: {ID1:#010x}",
                 f"dev1.tap               Y     {ID1:#010x} {ID1:#010x}     5 0x01  0x03",
                 f"dev0.tap               Y     {ID0:#010x} {ID0:#010x}     4 0x01  0x03",
                 f"JTAG tap: dev0.tap tap/device found: {ID0:#010x}",
                 f"idcode1={ID1:08x}", "user_old=96", "user_back=5a"):
        assert want in out, f"{want!r} not in OpenOCD output:\n{out}"
    assert dev0.user == 0xC3 and dev0.ir == 0xA and dev1.ir == 0x1F
