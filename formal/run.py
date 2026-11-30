#!/usr/bin/env python3
# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Run the formal proofs, then show that each proof can fail.

For every proof (<name>.sby, SymbiYosys; see README.md) this runs
the proof on the RTL in src/ (it must PASS), then on each of its mutants: a
copy of one RTL file with one deliberate bug (it must FAIL). A proof that
passes on a mutant would be blind to that bug.

Usage: python3 formal/run.py [proof ...] [--jobs N] [--no-mutants]
Needs yosys, yosys-abc and sby on PATH (or yowasp-sby).
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE.parent / "src"

# proof -> list of (file, original text, mutated text, what the bug is)
MUTANTS = {
    "fifo": [
        ("pg_fifo.v", "if (pop && !empty) rp <= rp + 1'b1;", "if (pop) rp <= rp + 1'b1;",
         "a pop when empty still moves the read pointer"),
        ("pg_fifo.v", "assign full  = level[AW];", "assign full  = level == ((1 << AW) - 1);",
         "full one entry early"),
        ("pg_fifo.v", "if (push && !full) mem[wp[AW-1:0]] <= din;", "if (push) mem[wp[AW-1:0]] <= din;",
         "a push when full overwrites an entry"),
    ],
    "tgpio_bmc": [
        ("pg_sysio.v", "wire [31:0] tg_diff  = now_nx - h_time;", "wire [31:0] tg_diff  = now - h_time;",
         "events take effect one cycle late"),
        ("pg_sysio.v", "wire        tg_miss  = tg_fire && (tg_diff != 32'd0);", "wire        tg_miss  = 1'b0;",
         "LATE never set"),
        ("pg_sysio.v", "wire        tg_miss  = tg_fire && (tg_diff != 32'd0);",
         "wire        tg_miss  = tg_fire && (tg_diff[3:0] != 4'd0);", "LATE compared on 4 bits only"),
        ("pg_sysio.v", "else      gpio_out <= (gpio_out & ~h_mask) | (h_value & h_mask);",
         "else      gpio_out <= h_value;", "the event writes pins outside its mask"),
    ],
    "ahb": [
        ("pg_ahb.v", "wire alt_sel = dp_io || hold_v;", "wire alt_sel = dp_io;",
         "a CPU read stretched by a host access loses its word"),
        ("pg_ahb.v", "if (host_go) host_lane <= host_addr[1:0];", "if (host_go) host_lane <= 2'd0;",
         "host reads always return byte lane 0"),
        ("pg_ahb.v", "wire dma_go  = dma_req && !host_go && (cpu_halted || !wr_now);",
         "wire dma_go  = dma_req && (cpu_halted || !wr_now);", "DMA and host granted in the same cycle"),
        ("pg_ahb.v", "2'd1:    dp_strb = dp_addr[1] ? 4'b1100 : 4'b0011;", "2'd1:    dp_strb = dp_addr[1] ? 4'b0011 : 4'b1100;",
         "halfword stores into the wrong half"),
        ("pg_ahb.v", "wire host_go = host_req && !host_busy && (cpu_halted || !wr_now);",
         "wire host_go = host_req && !host_busy && (cpu_halted || !wr_now) && !ap_sram_read;",
         "the host also waits for CPU reads"),
    ],
    "dma_bmc": [
        ("pg_dma.v", "assign nxt[k]  = (head[k] + 12'd1 == rend[k]) ? start[k] : head[k] + 12'd1;",
         "assign nxt[k]  = (head[k] == rend[k]) ? start[k] : head[k] + 12'd1;", "wraps one word past END"),
        ("pg_dma.v", "wire        full  = (nxt[k] == tail[k]);", "wire        full  = (head[k] == tail[k]) && 1'b0;",
         "never full: overwrites unread words"),
        ("pg_dma.v", "assign sram_wdata = use0_sram ? buf_d[0] : buf_d[1];",
         "assign sram_wdata = use0_sram ? buf_d[1] : buf_d[1];", "channel 0 writes channel 1's word"),
        ("pg_dma.v", "assign want_sram[k] = en && (to_io ? (st[k] == 2'd0 && !empty) : (st[k] == 2'd1));",
         "assign want_sram[k] = en && (to_io ? (st[k] == 2'd0) : (st[k] == 2'd1));",
         "SRAM -> IO reads past TAIL"),
    ],
}


# proof -> number of reachability checks in its checker (`REACH_(k, ...)): each
# scenario the properties talk about must be reachable, or they could hold
# vacuously. With -DREACH=k the k-th scenario becomes an assertion "never",
# which a bounded run must break.
REACH = {"fifo": 3, "tgpio_bmc": 4, "dma_bmc": 3, "ahb": 4}
REACH_DEPTH = 30


def sby_cmd():
    return [shutil.which("sby") or shutil.which("yowasp-sby") or "sby"]


DEPTH = None  # --depth: shorter bounded runs (CI)


def run_sby(sby_file, workdir, src_dir, reach=None):
    """Run one proof with its RTL files taken from src_dir; return PASS/FAIL/ERROR."""
    text = Path(sby_file).read_text()
    if reach:
        text = re.sub(r"^mode \w+$", f"mode bmc\ndepth {REACH_DEPTH}", text, flags=re.M)
        text = re.sub(r"^depth \d+$\n(?=.*^depth)", "", text, flags=re.M | re.S)
        text = re.sub(r"^abc \w+$", "abc bmc3", text, flags=re.M)
        text = re.sub(r"^(read_verilog -formal)(.*_check\.v)$", rf"\1 -DREACH={reach}\2", text, flags=re.M)
    elif DEPTH:
        text = re.sub(r"^depth \d+$", f"depth {DEPTH}", text, flags=re.M)
    text = re.sub(r"^\.\./src/", str(src_dir) + "/", text, flags=re.M)
    text = re.sub(r"^(\w+_check\.v)$", str(HERE) + r"/\1", text, flags=re.M)
    job = Path(workdir) / (Path(sby_file).stem + (f"_reach{reach}" if reach else "") + ".sby")
    job.write_text(text)
    r = subprocess.run(sby_cmd() + ["-f", str(job)], cwd=workdir, capture_output=True, text=True)
    m = re.search(r"DONE \((\w+)", r.stdout)
    res = m.group(1) if m else "ERROR"
    if res == "ERROR":                   # show why (tool problem, not a proof result)
        print(f"--- {job.name}: " + "\n".join((r.stdout + r.stderr).splitlines()[-15:]), flush=True)
    return res


def mutant_dir(file, old, new):
    d = Path(tempfile.mkdtemp(prefix="mut_"))
    for f in SRC.glob("*.v"):
        shutil.copy(f, d / f.name)
    t = (d / file).read_text()
    if t.count(old) != 1:
        raise SystemExit(f"mutant anchor not found once in {file}: {old}")
    (d / file).write_text(t.replace(old, new))
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("proofs", nargs="*", default=sorted(MUTANTS))
    ap.add_argument("--jobs", type=int, default=os.cpu_count() // 2 or 1)
    ap.add_argument("--no-mutants", action="store_true")
    ap.add_argument("--depth", type=int, help="depth of the bounded proofs (default: as in the .sby files)")
    a = ap.parse_args()
    global DEPTH
    DEPTH = a.depth
    tasks = []
    for p in a.proofs:
        tasks.append((p, None))
        if not a.no_mutants:
            tasks += [(p, m) for m in MUTANTS.get(p, [])]
            tasks += [(p, k) for k in range(1, REACH.get(p, 0) + 1)]

    def one(t):
        p, m = t
        work = Path(tempfile.mkdtemp(prefix=f"sby_{p}_"))
        if isinstance(m, int):
            res = run_sby(HERE / f"{p}.sby", work, SRC, reach=m)
            return p, f"reachability check {m}", res, res == "FAIL"
        src = SRC if m is None else mutant_dir(*m[:3])
        res = run_sby(HERE / f"{p}.sby", work, src)
        want = "PASS" if m is None else "FAIL"
        return p, m, res, res == want

    bad = 0
    with ThreadPoolExecutor(a.jobs) as ex:
        for p, m, res, ok in ex.map(one, tasks):
            bad += not ok
            what = "RTL as built" if m is None else m if isinstance(m, str) else f"mutant: {m[3]}"
            print(f"{'ok ' if ok else 'BAD'} {p:6} {res:6} {what}")
    print(f"{len(tasks) - bad} of {len(tasks)} results as required")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
