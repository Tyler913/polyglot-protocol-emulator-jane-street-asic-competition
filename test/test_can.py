# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""CAN 2.0A at 500 kbit/s from a Wire Engine (sw/tests/can), judged by an
independent CAN bus model (test/lib/can.py): stuffing, CRC-15, ACK, and
arbitration against a second node with a lower (winning) identifier. The chip
also acknowledges other nodes' frames (receiver ACK, sw/tests/can_rx), and
not a frame with a bad CRC. CAN 2.0B (sw/tests/can_b): 29-bit identifiers
(SAE J1939 style) sent and received with ACK, mixed with standard frames, and
arbitration between a standard and an extended frame with the same base ID."""

import cocotb
from cocotb.triggers import ClockCycles

from lib.can import EFF, CanBus, CanNode, frame_bits
from lib import pinrec
from lib.soc import F_CPU, load, read_shared, start, wait_irq

BIT = F_CPU / 500_000


def save_can(rec, frames, bad=()):
    """Outside judge: sigrok's can decoder on the bus level (ui[2], the chip's
    RXD) must read every frame's identifier, data and CRC field, and see the
    ACK slot dominant, except for the frames in `bad` (a broken CRC), whose
    ACK slot must stay recessive. The can decoder of libsigrokdecode 0.5.3
    does not check the CRC itself (a TODO in its source), so the CRC field it
    reads is compared with the CRC-15 of lib/can.py (written from the CAN 2.0
    specification). It also warns about identifiers whose 7 MSBs are all
    recessive (0x7F0..0x7FF), which Bosch CAN 2.0 forbids and ISO 11898-1:2015
    allows; those warnings are expected where the tests use such identifiers."""
    def base(fid):
        return (fid >> 18) & 0x7FF if fid & EFF else fid
    ids = [f"{base(fid):#x}" for fid, _ in frames]
    full = [f"{fid & 0x1FFFFFFF:#x}" for fid, _ in frames if fid & EFF]
    data = [b for _, d in frames for b in d]
    crcs = []
    for i, (fid, d) in enumerate(frames):
        bits = frame_bits(fid, d, bad_crc=i in bad)
        crcs.append(f"{int(''.join(map(str, bits[-15:])), 2):#06x}")
    acks = ["NACK" if i in bad else "ACK" for i in range(len(frames))]
    warns = ["Identifier bits 10..4 must not be all recessive" for fid, _ in frames if base(fid) >> 4 == 0x7F]
    rec.save([{"id": "can", "can_rx": "ui2", "nominal_bitrate": 500000}],
             [{"annotation": "can=id", "texts": ids, "regex": r"\((0x[0-9a-f]+)\)"},
              {"annotation": "can=full-id", "texts": full, "regex": r"\((0x[0-9a-f]+)\)"},
              {"annotation": "can=data", "bytes": data, "regex": r"0x([0-9a-f]{2})$"},
              {"annotation": "can=crc-sequence", "texts": crcs, "regex": r"sequence: (0x[0-9a-f]+)$"},
              {"annotation": "can=ack-slot", "texts": acks, "regex": r": (N?ACK)$"},
              {"annotation": "can=warnings", "texts": warns}],
             extra={"allow": ["can=warnings"]})

async def run_case(dut, rival):
    host = await start(dut)
    bus = CanBus(dut, txd_uio=0, rxd_ui=2, bit_cycles=BIT)
    node = bus.add(CanNode(bus, "node"))
    rec = pinrec.record(dut, "can_arbitration" if rival else "can_send_ack")
    if rival:
        node.send(0x100, [0x11, 0x22, 0x33], join_sof=True)   # joins the chip's SOF and wins
    bus.start()
    await load(host, "can")
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=10_000)
    await wait_irq(dut, 0, timeout=200_000)
    await ClockCycles(dut.clk, 200)
    bus.stop()
    frames = [(0x100, [0x11, 0x22, 0x33]), (0x123, [0xDE, 0xAD, 0xBE, 0xEF])] if rival else [(0x123, [0xDE, 0xAD, 0xBE, 0xEF])]
    save_can(rec, frames)
    res = await read_shared(host, 0, 7)
    dut._log.info(f"node frames {node.frames}, chip results {[hex(x) for x in res]}")
    assert not node.errors, node.errors[:5]
    return res, node


@cocotb.test()
async def test_can_send_ack(dut):
    res, node = await run_case(dut, rival=False)
    assert res[0] == 0x600D0003 and res[1] == 1, f"done {res[0]:#x}, attempts {res[1]}"
    assert node.frames == [dict(id=0x123, data=[0xDE, 0xAD, 0xBE, 0xEF], crc_ok=True, acked=True, by="other")]
    assert res[2] == 1, "chip did not see its frame acknowledged"


@cocotb.test()
async def test_can_arbitration(dut):
    res, node = await run_case(dut, rival=True)
    ids = [(f["id"], f["by"]) for f in node.frames]
    assert ids == [(0x100, "node"), (0x123, "other")], f"bus order {ids}"
    assert node.frames[0]["acked"], "the chip did not acknowledge the winner's frame"
    assert all(f["crc_ok"] for f in node.frames), node.frames
    assert res[1] == 2, f"chip made {res[1]} attempts (expected: lose once, then send)"
    assert res[2] == 1, "retried frame not acknowledged"
    assert (res[3], res[4], res[5] & 0xFFFFFF, res[6]) == (1, 0x100, 0x332211, 1), f"chip received {res[3:]}"


@cocotb.test()
async def test_can_receiver_ack(dut):
    """The node sends five frames (DLC 0, 3, 8, one with a bad CRC, then a good
    one); the chip, a receiver only, must ACK exactly the good ones."""
    host = await start(dut)
    bus = CanBus(dut, txd_uio=0, rxd_ui=2, bit_cycles=BIT)
    node = bus.add(CanNode(bus, "node"))
    rec = pinrec.record(dut, "can_receiver_ack")
    bus.start()
    await load(host, "can_rx", [5])
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=10_000)
    sent = [(0x0F0, [], False), (0x2A5, [1, 2, 3], False),
            (0x7FF, [0xFF, 0x00, 0x55, 0xAA, 0x0F, 0xF0, 0x81, 0x7E], False),
            (0x321, [0xC4, 0x3B], True), (0x055, [0x99], False)]
    for fid, data, bad in sent:
        node.send(fid, data, join_sof=False, bad_crc=bad)
        for _ in range(200):
            await ClockCycles(dut.clk, 1000)
            if node.pending is None:
                break
        else:
            raise AssertionError(f"node never finished frame {fid:#x}")
    await wait_irq(dut, 0, timeout=50_000)
    bus.stop()
    save_can(rec, [(fid, d) for fid, d, _ in sent], bad=[i for i, s in enumerate(sent) if s[2]])
    assert not node.errors, node.errors[:5]
    got = [(f["id"], f["acked"], f["crc_ok"]) for f in node.frames]
    assert got == [(fid, not bad, not bad) for fid, _, bad in sent], f"node saw {got}"
    res = await read_shared(host, 0, 2 + 3 * 5)
    assert res[0] == 0x600D0004 and res[1] == 5, [hex(x) for x in res[:2]]
    chip = [(res[2 + 3 * k], res[3 + 3 * k] & 0xFF, res[3 + 3 * k] >> 8) for k in range(5)]
    want = [(fid, len(d), int(not bad)) for fid, d, bad in sent]
    assert chip == want, f"chip received {chip}"
    dut._log.info("receiver ACK: %s", got)
    # The chip's ACK pulses: one bit long, inside the ACK slot of the node's
    # timing (the node samples at 75 % of the bit)
    e = bus.chip_edges
    pulses = [(e[i][0], e[i + 1][0]) for i in range(len(e) - 1) if e[i][1] == 0 and e[i + 1][1] == 1]
    assert len(pulses) == 4, pulses
    widths = sorted({b - a for a, b in pulses})
    dut._log.info("ACK pulse widths %s cycles (bit %d)", widths, BIT)
    assert all(abs(w - BIT) <= 1 for w in widths), widths
    slots = [t for t, (fid, _, bad) in zip(node.ack_slots, sent) if not bad]
    offs = [p0 - t for (p0, _), t in zip(pulses, slots)]
    dut._log.info("ACK pulse start - ACK slot start: %s cycles", offs)
    assert all(0 <= o <= BIT // 4 for o in offs), offs


def ack_pulses(bus):
    e = bus.chip_edges
    return [(e[i][0], e[i + 1][0]) for i in range(len(e) - 1) if e[i][1] == 0 and e[i + 1][1] == 1]


@cocotb.test()
async def test_can_b_receive(dut):
    """CAN 2.0B receiver: standard and extended frames, including extended
    frames with DLC 0 and 1 (the DLC arrives only 16 bits before the ACK
    slot) and one with a bad CRC; the chip must ACK exactly the good ones."""
    host = await start(dut)
    bus = CanBus(dut, txd_uio=0, rxd_ui=2, bit_cycles=BIT)
    node = bus.add(CanNode(bus, "node"))
    rec = pinrec.record(dut, "can_b_receive")
    bus.start()
    sent = [(0x123, [1, 2, 3], False),
            (EFF | 0x18FEF100, [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88], False),
            (EFF | 0x0CF00400, [0xC4, 0x3B], True),
            (EFF | 0x1FFFFFFF, [], False),
            (EFF | 0x00000001, [0x5A], False),
            (0x7FF, [0xFF, 0x00, 0x55, 0xAA, 0x0F, 0xF0, 0x81, 0x7E], False)]
    await load(host, "can_b", [len(sent), 0])
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=10_000)
    for fid, data, bad in sent:
        node.send(fid, data, join_sof=False, bad_crc=bad)
        for _ in range(300):
            await ClockCycles(dut.clk, 1000)
            if node.pending is None:
                break
        else:
            raise AssertionError(f"node never finished frame {fid:#x}")
    await wait_irq(dut, 0, timeout=50_000)
    bus.stop()
    save_can(rec, [(fid, d) for fid, d, _ in sent], bad=[i for i, s in enumerate(sent) if s[2]])
    assert not node.errors, node.errors[:5]
    got = [(f["id"], f["acked"], f["crc_ok"]) for f in node.frames]
    assert got == [(fid, not bad, not bad) for fid, _, bad in sent], f"node saw {[(hex(a), b, c) for a, b, c in got]}"
    res = await read_shared(host, 0, 2 + 3 * len(sent))
    assert res[0] == 0x600D0006 and res[1] == len(sent), [hex(x) for x in res[:2]]
    def first4(word, dlc):  # bytes beyond the DLC are left over from earlier frames
        return word & ((1 << (8 * min(dlc, 4))) - 1)
    chip = [(res[2 + 3 * k], res[3 + 3 * k] & 0xFF, res[3 + 3 * k] >> 8, first4(res[4 + 3 * k], res[3 + 3 * k] & 0xFF))
            for k in range(len(sent))]
    want = [(fid, len(d), int(not bad), sum(b << (8 * i) for i, b in enumerate(d[:4]))) for fid, d, bad in sent]
    assert chip == want, f"chip received {[[hex(v) for v in c] for c in chip]}"
    pulses = ack_pulses(bus)
    assert len(pulses) == 5, pulses
    assert all(abs((b - a) - BIT) <= 1 for a, b in pulses), pulses
    slots = [t for t, (_, _, bad) in zip(node.ack_slots, sent) if not bad]
    offs = [p0 - t for (p0, _), t in zip(pulses, slots)]
    dut._log.info("2.0B ACK pulse start - ACK slot start: %s cycles", offs)
    assert all(0 <= o <= BIT // 4 for o in offs), offs


@cocotb.test()
async def test_can_b_arbitration(dut):
    """The chip sends an extended frame (J1939 EEC1, 0x0CF00400); the node
    joins its SOF with a standard frame whose ID equals the extended frame's
    base ID. Both match through the 11 ID bits; the standard frame's
    dominant RTR beats the extended frame's recessive SRR. The chip must
    lose there, receive and ACK the winner, then resend and be ACKed."""
    host = await start(dut)
    bus = CanBus(dut, txd_uio=0, rxd_ui=2, bit_cycles=BIT)
    node = bus.add(CanNode(bus, "node"))
    eid = EFF | 0x0CF00400
    base = (eid >> 18) & 0x7FF
    node.send(base, [0xAB, 0xCD], join_sof=True)
    rec = pinrec.record(dut, "can_b_arbitration")
    bus.start()
    await load(host, "can_b", [1, eid])
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=10_000)
    await wait_irq(dut, 0, timeout=300_000)
    await ClockCycles(dut.clk, 200)
    bus.stop()
    save_can(rec, [(base, [0xAB, 0xCD]), (eid, [0x10 + 0x11 * i for i in range(8)])])
    assert not node.errors, node.errors[:5]
    order = [(f["id"], f["by"], f["acked"], f["crc_ok"]) for f in node.frames]
    assert order == [(base, "node", True, True), (eid, "other", True, True)], f"bus order {order}"
    assert node.frames[1]["data"] == [0x10 + 0x11 * i for i in range(8)], node.frames[1]["data"]
    res = await read_shared(host, 0, 22)
    assert res[0] == 0x600D0006 and res[1] == 1, [hex(x) for x in res[:2]]
    assert (res[2], res[3], res[4] & 0xFFFF) == (base, 0x102, 0xCDAB), [hex(x) for x in res[2:5]]
    assert res[20] == 2 and res[21] == 1, f"attempts {res[20]}, acked {res[21]}"
