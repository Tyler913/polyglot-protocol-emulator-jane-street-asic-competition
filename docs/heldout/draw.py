#!/usr/bin/env python3
# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Draw the held-out protocols from pool.txt with a drand beacon value.

Each pool number n gets the key SHA-256(randomness || ":" || n) (randomness
as the hex string drand publishes, n in decimal); the DRAW entries with the
smallest keys are drawn. Anyone can repeat it:

  python3 docs/heldout/draw.py <randomness hex>                # print the draw
  python3 docs/heldout/draw.py --fetch                         # fetch round ROUND from api.drand.sh
"""

import hashlib
import json
import sys
import urllib.request
from pathlib import Path

CHAIN = "52db9ba70e0cc0f6eaf7803dd07447a1f5477735fd3f661792ba94600c84e971"  # drand quicknet
ROUND = 34408612  # 2026-11-30 09:00:00 UTC (genesis 1692803367 + (ROUND - 1) * 3 s)
DRAW = 8


def pool():
    out = []
    for line in (Path(__file__).parent / "pool.txt").read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            n, dec, name = (x.strip() for x in line.split("|"))
            out.append((int(n), dec, name))
    return out


def draw(randomness):
    key = lambda e: hashlib.sha256(f"{randomness}:{e[0]}".encode()).hexdigest()
    return sorted(sorted(pool(), key=key)[:DRAW])


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--fetch":
        url = f"https://api.drand.sh/{CHAIN}/public/{ROUND}"
        beacon = json.load(urllib.request.urlopen(url, timeout=30))
        print(json.dumps(beacon))
        randomness = beacon["randomness"]
    else:
        randomness = sys.argv[1]
    for n, dec, name in draw(randomness):
        print(f"{n:2} {dec:14} {name}")


if __name__ == "__main__":
    main()
