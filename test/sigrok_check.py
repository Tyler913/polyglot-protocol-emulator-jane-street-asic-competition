#!/usr/bin/env python3
# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Outside judge: run sigrok's protocol decoders on the pin traces that the
cocotb tests recorded (PINREC=<dir>, see lib/pinrec.py) and compare what they
decode with what each test asked to be sent.

For every scenario <name>.vcd + <name>.json in the directory:
  1. content: each expected annotation class must decode to exactly the
     expected values (in order; "contains": as one run with other values
     around it; "subseq": in order with other values between them);
  2. no errors: no annotation in any error or warning class of the decoders
     used (classes whose id contains "err", "warn" or "fail"), unless the
     scenario lists the class in "allow"; an allowed class must then be
     compared exactly by an expectation, or carry no text that reports a
     problem (some decoders put ordinary annotations in such a class);
  3. negative control: the same check on a damaged copy of the trace (two
     edges of the bus's data line removed in the middle of the trace) must
     fail, so the judge is shown to be able to fail on this scenario.

Usage: python3 test/sigrok_check.py <dir> [--sigrok PATH] [--md table.md]
sigrok-cli comes from $SIGROK_CLI, --sigrok, or PATH.
"""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ERR_RE = re.compile(r"err|warn|fail", re.I)
FRACS = (0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9)  # where the damaged copies lose a pulse
PROBLEM_RE = re.compile(r"err|warn|fail|invalid|bad|wrong|not ok|missing|violat", re.I)


class Judge:
    def __init__(self, cli):
        self.cli = cli
        self._classes = {}

    def version(self):
        out = subprocess.run([self.cli, "--version"], capture_output=True, text=True).stdout
        m = re.search(r"libsigrokdecode (\S+)", out)
        return (out.splitlines()[0] if out else "?") + (f", libsigrokdecode {m.group(1)}" if m else "")

    def upstream(self):
        """True for the upstream decoder tree (libsigrokdecode git), which has
        decoders that the 0.5.3 release lacks."""
        if not hasattr(self, "_up"):
            out = subprocess.run([self.cli, "-L"], capture_output=True, text=True).stdout
            self._up = bool(re.search(r"^\s+pjdl\s", out, re.M))
        return self._up

    def classes(self, dec):
        if dec not in self._classes:
            out = subprocess.run([self.cli, "-P", dec, "--show"], capture_output=True, text=True).stdout
            sect = out.split("Annotation classes:")[1].split("Annotation rows:")[0] if "Annotation classes:" in out else ""
            self._classes[dec] = re.findall(r"^- ([\w-]+):", sect, re.M)
        return self._classes[dec]

    def run(self, vcd, spec, ann):
        stack = []
        for d in spec["decoders"]:
            opts = [d["id"]] + [f"{k}={v}" for k, v in d.items() if k != "id"]
            stack.append(":".join(opts))
        inp = "vcd" if spec.get("downsample", 1) == 1 else f"vcd:downsample={spec['downsample']}"
        if spec.get("via_sr"):
            # Some decoders (swim) read the sample rate in start(), which the
            # vcd input delivers only later: convert to a sigrok session file
            # first, which carries the sample rate up front.
            sr = Path(str(vcd) + ".sr")
            if not sr.exists() or sr.stat().st_mtime < Path(vcd).stat().st_mtime:
                subprocess.run([self.cli, "-I", inp, "-i", str(vcd), "-o", str(sr)], check=True,
                               capture_output=True)
            src = ["-i", str(sr)]
        else:
            src = ["-I", inp, "-i", str(vcd)]
        cmd = [self.cli] + src + ["-P", ",".join(stack), "-A", ann, "--protocol-decoder-samplenum"]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if "Traceback" in r.stderr:
            raise RuntimeError(f"decoder raised: {r.stderr.strip().splitlines()[-1]}")
        vals = []
        for line in r.stdout.splitlines():
            m = re.match(r"(\d+)-(\d+) ([\w-]+): (.*)$", line)
            if m:
                vals.append(m.group(4))
        return vals


def normalize(vals, exp):
    """Decoded annotation texts -> comparable values for one expectation."""
    if "bytes" in exp:
        rx = re.compile(exp.get("regex", r"(?:^|: )([0-9A-Fa-f]{1,2})$"))
        out = []
        for v in vals:
            m = rx.search(v)
            if m:
                out.append(int(m.group(1), 16))
        return out, list(exp["bytes"])
    if "texts" in exp:
        rx = re.compile(exp["regex"]) if "regex" in exp else None
        out = []
        for v in vals:
            if rx:
                m = rx.search(v)
                if m:
                    out.append(m.group(1))
            else:
                out.append(v)
        return out, list(exp["texts"])
    raise ValueError("expectation needs bytes or texts")


def subseq(seq, sub):
    it = iter(seq)
    return all(any(x == y for x in it) for y in sub)


def contains(seq, sub):
    n = len(sub)
    return any(seq[i:i + n] == sub for i in range(len(seq) - n + 1)) if n else True


def check(judge, vcd, spec):
    """Return a list of failure strings (empty = pass)."""
    fails = []
    for exp in spec["expect"]:
        vals = judge.run(vcd, spec, exp["annotation"])
        got, want = normalize(vals, exp)
        match = exp.get("match", "exact")
        ok = {"contains": contains, "subseq": subseq}.get(match, lambda a, b: a == b)(got, want)
        if not ok:
            fails.append(f"{exp['annotation']}: got {fmt(got)}, want {fmt(want)}")
    allow = set(spec.get("allow", []))
    covered = {e["annotation"] for e in spec["expect"]}
    for d in spec["decoders"]:
        errs = [c for c in judge.classes(d["id"]) if ERR_RE.search(c) and f"{d['id']}={c}" not in allow]
        if errs:
            vals = judge.run(vcd, spec, f"{d['id']}=" + ":".join(errs))
            if vals:
                fails.append(f"{d['id']} reported {len(vals)} error/warning annotations: {vals[:3]}")
        # An allowed error/warning class is either compared exactly by an
        # expectation, or may carry only texts that report no problem (some
        # decoders put ordinary annotations in such a class)
        for c in judge.classes(d["id"]):
            a = f"{d['id']}={c}"
            if ERR_RE.search(c) and a in allow and a not in covered:
                bad = [v for v in judge.run(vcd, spec, a) if PROBLEM_RE.search(v) and not v.startswith("No ")]
                if bad:
                    fails.append(f"{a} reported {len(bad)} problems: {bad[:3]}")
    return fails


def fmt(v):
    s = repr(v)
    return s if len(s) < 160 else s[:150] + " ...]"


def damage(vcd, out, wire, frac=0.5, pulses=1):
    """Copy of vcd with `pulses` consecutive pulses (2 * pulses edges) of `wire`
    removed at `frac` of its edges."""
    lines = Path(vcd).read_text().splitlines()
    ident = None
    for l in lines:
        m = re.match(r"\$var wire 1 (\S+) (\S+) \$end", l)
        if m and m.group(2) == wire:
            ident = m.group(1)
    body = lines.index("$end", lines.index("$dumpvars")) + 1
    idx = [i for i in range(body, len(lines)) if lines[i][1:] == ident and lines[i][0] in "01"]
    if len(idx) < 2 * pulses + 2:
        return False
    k = min(int(len(idx) * frac), len(idx) - 2 * pulses) & ~1  # even: drop whole pulses, keep the level after
    drop = set(idx[k:k + 2 * pulses])
    Path(out).write_text("\n".join(l for i, l in enumerate(lines) if i not in drop) + "\n")
    return True


def data_wire(spec):
    if "neg_wire" in spec:
        return spec["neg_wire"]
    for d in spec["decoders"]:
        for k, v in d.items():
            if k != "id" and isinstance(v, str) and re.fullmatch(r"u(i|o|io)\d", v):
                return v
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--sigrok", default=os.environ.get("SIGROK_CLI") or shutil.which("sigrok-cli") or "sigrok-cli")
    ap.add_argument("--md", help="write a Markdown table here")
    a = ap.parse_args()
    judge = Judge(a.sigrok)
    d = Path(a.dir)
    rows, bad = [], 0
    for js in sorted(d.glob("*.json")):
        spec = json.loads(js.read_text())
        vcd = js.with_suffix(".vcd")
        if spec.get("needs_upstream") and not judge.upstream():
            rows.append((spec["name"], "+".join(x["id"] for x in spec["decoders"]), 0, "SKIP", "-",
                         spec["needs_upstream"]))
            print(f"SKIP {spec['name']:28} {spec['needs_upstream']}")
            continue
        try:
            fails = check(judge, vcd, spec)
        except RuntimeError as e:
            fails = [str(e)]
        neg = "-"
        wire = data_wire(spec)
        dmg = d / f"{js.stem}.damaged.vcd.tmp"
        caught = tried = 0
        for frac in FRACS:
            if wire and damage(vcd, dmg, wire, frac, spec.get("neg_pulses", 1)):
                tried += 1
                try:
                    caught += bool(check(judge, dmg, spec))
                except RuntimeError:
                    caught += 1
                dmg.unlink()
                Path(str(dmg) + ".sr").unlink(missing_ok=True)
        if tried:
            neg = f"{caught}/{tried} fail" if caught else "PASSES (judge blind)"
        ok = not fails and neg != "PASSES (judge blind)"
        bad += not ok
        decs = "+".join(x["id"] for x in spec["decoders"])
        n = sum(len(e.get("bytes", e.get("texts", []))) for e in spec["expect"])
        rows.append((spec["name"], decs, n, "PASS" if not fails else "FAIL", neg, "; ".join(fails)))
        print(f"{'PASS' if ok else 'FAIL'} {spec['name']:28} {decs:24} values {n:5}  control: {neg}  {'; '.join(fails)}")
    skip = sum(r[3] == "SKIP" for r in rows)
    print(f"{len(rows) - bad - skip} of {len(rows) - skip} scenarios pass, {skip} skipped ({judge.version()}, "
          f"{'upstream' if judge.upstream() else 'release'} decoders)")
    if a.md:
        t = ["| Scenario | sigrok decoder(s) | Values checked | Content and no errors | Damaged trace |", "|---|---|---|---|---|"]
        t += [f"| {r[0]} | {r[1]} | {r[2]} | {r[3]} | {r[4]} |" for r in rows]
        t.append(f"\n{len(rows) - bad - skip} of {len(rows) - skip} scenarios pass, {skip} skipped; {judge.version()}.")
        Path(a.md).write_text("\n".join(t) + "\n")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
