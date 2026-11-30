# Held-out protocols

The competition asks whether the chip can be reprogrammed for protocols it was
not designed for. This folder tests that on protocols we do not choose: the
RTL is frozen first, then a public random value picks eight protocols from a
fixed pool, and only then is any of them written, in C, on the frozen chip.
Every result is published here, including "cannot be done, because ...".

The method follows other entrants, credited here: a sealed draw from a fixed
pool after a freeze (parthDOOM's Escapement), a pool taken from the sigrok
decoder list and a public drand beacon (soundgod10's census, Sarkar22's
flexibility trial), and protocols written after the hardware was complete
(thomasgilbert481's Loom).

## Steps

1. **The pool is fixed first** ([pool.txt](pool.txt), 26 protocols), by the
   rules below, in the same commit as these rules and the predictions.
2. **The RTL freezes**: tag `rtl-freeze` on that commit. The RTL is the one
   signed off on 2026-11-24 (commit 5dab087: LVS/DRC clean, timing met at
   50 MHz, precheck and gate-level tests pass; official GitHub GDS run
   45401312970). After the tag, `src/` changes only to fix a bug, in its own
   commit listed in [RESULTS.md](RESULTS.md).
3. **A public random value makes the draw**: drand quicknet (chain
   `52db9ba7...e971`) round **34408612**, published at **2026-11-30
   09:00:00 UTC**, which nobody can know before then. [draw.py](draw.py) turns
   its randomness into eight pool numbers (the eight smallest
   SHA-256(randomness ":" number)); `python3 docs/heldout/draw.py --fetch` repeats it.
4. **Firmware comes last.** For each drawn protocol: first a peer model of
   the other side, written from the public specification or datasheet (not
   from the chip), committed before the firmware; then the C firmware with
   `protocol.h` on the frozen chip; then a cocotb test. Wall-clock hours from
   the first line of the model to the first passing run are logged.
5. **Every result is published** in [RESULTS.md](RESULTS.md) next to what
   [PREDICTIONS.md](PREDICTIONS.md) expected, written before the draw.

## Pool rules

A decoder of libsigrokdecode 0.5.3 is in the pool if all of these hold. No
rule asks whether the chip can do the protocol.

1. It reads pins directly (its input is `logic`). A decoder stacked on
   another decoder (a register map on I2C or SPI, a USB class) is out.
2. It is a protocol with framing, not a tool or a bare code: decoders tagged
   only `Util`, `Encoding` or `Util` + `Clock/timing` are out (counter,
   graycode, guess_bitrate, jitter, miller, morse, ook, parallel, pwm,
   signature, timing).
3. It is not already in the chip's catalogue ([docs/protocols.md](../protocols.md))
   before the freeze: am230x, can, cec, dali, dmx512, i2c, i2s, ir_nec,
   ir_rc5, jtag, mdio, onewire_link, ps2, rgb_led_ws281x, spdif, spi, swd,
   uart, usb_power_delivery, usb_signalling and wiegand are out.
4. Two decoders of the same bus count once: gpib is the same bus as ieee488
   (kept).

That leaves 26.

## How a result is judged

A drawn protocol **passes** when, in RTL simulation of the frozen RTL at
50 MHz (or a lower clock where the protocol's timing is in seconds, stated):

- C firmware takes a real role in the protocol (controller, device,
  transmitter or receiver, as the protocol has them), loaded over the host
  port like every other program;
- the pin trace is read by the pool's sigrok decoder (`test/sigrok_check.py`,
  libsigrokdecode 0.5.3): the decoded content equals what the chip was asked
  to send (or what the partner model sent, when the chip receives), with no
  error or warning annotation, and a damaged copy of the trace fails;
- where the role has a partner, the partner model is satisfied and the
  firmware reports what the partner sent.

A protocol whose decoder cannot read a correct trace (a decoder bug) is
judged by the partner model alone, and the decoder problem is reported. A
protocol that cannot be done on this chip is reported with the reason.
There is no time limit; the hours are logged.
