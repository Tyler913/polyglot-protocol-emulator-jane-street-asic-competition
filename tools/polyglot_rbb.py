# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""OpenOCD remote_bitbang server for a Polyglot chip running sw/examples/rbb.

OpenOCD's remote_bitbang driver sends one ASCII character per JTAG pin
operation over TCP and expects one character back per 'R'. This relay copies
the characters into the chip's shared memory through the host port and the
chip's firmware moves the pins, so OpenOCD drives a JTAG chain through the
chip with no change to OpenOCD:

    OpenOCD --TCP--> this relay --host port (polyglot_host)--> chip --> TAPs

`chip` is a polyglot_host.Polyglot (UartBridge on the FPGA prototype, TTPins
on the demo board) or anything with the same write/read/shared methods; the
RTL test (test/test_openocd.py) passes one that drives the simulated host
port. The firmware must already run (Polyglot.run_program(rbb image)).

Command line (PC with the FPGA prototype on a serial port):
    python3 tools/polyglot_rbb.py /dev/ttyUSB0 --port 3335
    openocd -c 'adapter driver remote_bitbang; remote_bitbang port 3335' ...
"""

import socket

SHARED = 0x3700
REQ = SHARED + 0x40
REP = SHARED + 0xC0
MAX_REQ = 128
MAX_READS = 64


def chunks(data):
    """Split a run of characters into requests of at most MAX_REQ characters
    and MAX_READS reads ('R')."""
    start, reads = 0, 0
    for i, c in enumerate(data):
        if i - start == MAX_REQ or (c == ord("R") and reads == MAX_READS):
            yield data[start:i]
            start, reads = i, 0
        if c == ord("R"):
            reads += 1
    if start < len(data):
        yield data[start:]


class RbbRelay:
    def __init__(self, chip):
        self.chip = chip
        self.seq = 0
        self.chars = 0
        self.requests = 0

    def request(self, data):
        """Run one request on the chip; return its reply characters."""
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        self.chip.write(REQ, bytes(data))
        self.chip.write(SHARED + 4, len(data).to_bytes(4, "little"))
        self.chip.write(SHARED, self.seq.to_bytes(4, "little"))
        while True:
            done, nrep = self.chip.shared(2, 2)
            if done == self.seq:
                break
        self.chars += len(data)
        self.requests += 1
        return self.chip.read(REP, nrep) if nrep else b""

    def serve_connection(self, conn):
        """Relay one OpenOCD connection until it quits or closes."""
        while True:
            data = conn.recv(4096)
            if not data:
                return
            for part in chunks(data):
                reply = self.request(part)
                if reply:
                    conn.sendall(reply)
            if b"Q" in data:
                return


def listen(port, host="127.0.0.1"):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind((host, port))
    s.listen(1)
    return s


def main():
    import argparse
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from polyglot_host import Polyglot, UartBridge

    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("serial", help="serial port of the FPGA prototype's host bridge")
    ap.add_argument("--port", type=int, default=3335)
    ap.add_argument("--image", default=str(Path(__file__).resolve().parents[1] / "sw/build/rbb.bin"))
    a = ap.parse_args()
    chip = Polyglot(UartBridge(a.serial))
    chip.run_program(open(a.image, "rb").read())
    relay = RbbRelay(chip)
    srv = listen(a.port)
    print(f"remote_bitbang on 127.0.0.1:{a.port}")
    while True:
        conn, _ = srv.accept()
        with conn:
            relay.serve_connection(conn)
        print(f"{relay.chars} characters in {relay.requests} requests")


if __name__ == "__main__":
    main()
