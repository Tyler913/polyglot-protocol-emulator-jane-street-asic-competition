# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Pin recorder for outside judges (sigrok decoders).

With PINREC=<dir> in the environment, a test can record the 24 chip pins
and save them as a VCD file plus a JSON file that names the sigrok decoder,
its options and the content the decoder must find. `test/sigrok_check.py`
then runs sigrok-cli on each pair and compares. Without PINREC the recorder
does nothing, so the tests run as before.

Recorded levels (one VCD wire per pin, named like the Tiny Tapeout pins):
  ui0..ui7    what the testbench drives into the chip
  uo0..uo7    the chip's outputs
  uio0..uio7  the line level: uio_out where uio_oe is set, else uio_in (the
              level the peer model puts on the line, which for open-drain
              buses already includes the chip's own pull-down)

The expected content is taken from the test's own data (what the test asked
the chip or the peer model to send), never from the decoded trace, so sigrok
is an independent judge of the waveform.
"""

import json
import os
from pathlib import Path

import cocotb
from cocotb.triggers import First, ReadOnly
from cocotb.utils import get_sim_time

TIMESCALE_NS = 10  # VCD time unit: sigrok samples at 100 MHz


def enabled():
    return bool(os.environ.get("PINREC"))


def _bits(signal):
    """A bus as a list of 8 ints (LSB first); X/Z bits as None."""
    s = str(signal.value)
    out = []
    for c in reversed(s[-8:]):
        out.append(int(c) if c in "01" else None)
    return out


class PinRecorder:
    def __init__(self, dut, name):
        self.dut = dut
        self.name = name
        self.changes = []  # (time in TIMESCALE_NS units, pin name, level)
        self.state = {}
        self._task = None
        self.t0 = None

    def _sample(self):
        d = self.dut
        ui, uo = _bits(d.ui_in), _bits(d.uo_out)
        uio_out, uio_oe, uio_in = _bits(d.uio_out), _bits(d.uio_oe), _bits(d.uio_in)
        levels = {}
        for i in range(8):
            levels[f"ui{i}"] = ui[i]
            levels[f"uo{i}"] = uo[i]
            lvl = uio_out[i] if uio_oe[i] == 1 else uio_in[i]
            levels[f"uio{i}"] = lvl
        t = round(get_sim_time("ns") / TIMESCALE_NS)
        for k, v in levels.items():
            if v is None:
                continue  # keep the last known level through X
            if self.state.get(k) != v:
                self.state[k] = v
                self.changes.append((t, k, v))

    async def _run(self):
        d = self.dut
        await ReadOnly()
        self._sample()
        while True:
            await First(d.ui_in.value_change, d.uo_out.value_change, d.uio_out.value_change,
                        d.uio_oe.value_change, d.uio_in.value_change)
            await ReadOnly()
            self._sample()

    def start(self):
        if enabled() and self._task is None:
            self.t0 = round(get_sim_time("ns") / TIMESCALE_NS)
            self._task = cocotb.start_soon(self._run())
        return self

    def stop(self):
        if self._task is not None:
            self._task.cancel()
            self._task = None

    def save(self, decoders, expect, note="", downsample=1, extra=None, idle=None, name=None, lead=0):
        """Write <PINREC>/<name>.vcd and <name>.json.

        decoders: sigrok -P stack as a list of dicts, e.g.
            [{"id": "uart", "rx": "uo1", "baudrate": 115200}]  (pin options name VCD wires)
        expect: {"annotation": "<decoder>=<ann class>", "bytes": [...]} or {..., "texts": [...]}
            (or a list of them); see sigrok_check.py for the comparison rules.
        downsample: sigrok vcd input option, for traces of slow buses.
        idle: {wire: level}. The trace starts once every listed wire is at its
            idle level: before the firmware configures a pin it holds its reset
            level (outputs low), which belongs to the chip's reset, not to the
            protocol (e.g. a UART or DMX line that idles high).
        name: save under another name (several judges of one recording).
        lead: start this many VCD time units before that moment."""
        if not enabled():
            return
        self.stop()
        out = Path(os.environ["PINREC"])
        out.mkdir(parents=True, exist_ok=True)
        pins = [f"ui{i}" for i in range(8)] + [f"uo{i}" for i in range(8)] + [f"uio{i}" for i in range(8)]
        ids = {p: chr(33 + i) for i, p in enumerate(pins)}
        # Only the wires that carry the bus go into the VCD: sigrok's vcd input
        # then has few channels, and the decoder options name them.
        used = {v for dec in decoders for k, v in dec.items() if isinstance(v, str) and v in ids}
        used = [p for p in pins if p in used] or pins
        # Start time: the first change, or the moment the bus is idle
        start = self.changes[0][0] if self.changes else 0
        if idle:
            # the first change that brings the bus to its idle levels (the
            # recorder's initial sample is not a change: a line may read idle
            # for an instant before the chip's reset level reaches it)
            level = {}
            for i, (t, k, v) in enumerate(self.changes):
                level[k] = v
                if t > self.changes[0][0] and k in idle and all(level.get(w) == lv for w, lv in idle.items()):
                    start = t - lead
                    break
        state = {}
        for t, k, v in self.changes:
            if t > start or (lead and t == start + lead):
                break
            state[k] = v
        lines = [f"$timescale {TIMESCALE_NS} ns $end", "$scope module chip $end"]
        lines += [f"$var wire 1 {ids[p]} {p} $end" for p in used]
        lines += ["$upscope $end", "$enddefinitions $end", "#0", "$dumpvars"]
        lines += [f"{state.get(p, 0)}{ids[p]}" for p in used]
        lines.append("$end")
        last_t = None
        for t, k, v in self.changes:
            if t <= start or k not in used:
                continue
            if t - start != last_t:
                last_t = t - start
                lines.append(f"#{last_t}")
            lines.append(f"{v}{ids[k]}")
        end = round(get_sim_time("ns") / TIMESCALE_NS) - start
        lines.append(f"#{max(end, (last_t or 0) + 1)}")
        name = name or self.name
        (out / f"{name}.vcd").write_text("\n".join(lines) + "\n")
        spec = {
            "name": name,
            "test": os.environ.get("COCOTB_TEST_MODULES", ""),
            "decoders": decoders,
            "expect": expect if isinstance(expect, list) else [expect],
            "downsample": downsample,
            "idle": idle or {},
            "note": note,
        }
        if extra:
            spec.update(extra)
        (out / f"{name}.json").write_text(json.dumps(spec, indent=1) + "\n")


def record(dut, name):
    """Start a recorder (a no-op without PINREC)."""
    return PinRecorder(dut, name).start()
