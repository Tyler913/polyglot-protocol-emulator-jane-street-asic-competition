# Results

## The draw

drand quicknet round 34408612 (2026-11-30 09:00:00 UTC), randomness
`838c34cba76a05050e61acd41fa91db2baa1beb81bbc49349e0b7cd23eb13f3c`
(the same value from api.drand.sh, api2.drand.sh and drand.cloudflare.com;
[beacon.json](beacon.json)). `python3 docs/heldout/draw.py 838c34cb...3f3c`
gives:

| # | Protocol | Decoder | Prediction | Result | Hours |
|---|---|---|---|---|---|
| 3 | Atmel ATxmega PDI | avr_pdi | likely | **pass**: programmer at 1 MHz (enable, STCS, KEY, LDCS, STS/LDS, ST ptr, REPEAT, ST/LD *(ptr++)); device model from the XMEGA AU manual and sigrok avr_pdi read all 13 instructions with their data | 0.03 |
| 7 | EM4205/EM4305 RFID | em4305 | likely | **pass**: 125 kHz reader making its own carrier: Write Word, two Read Words, RF/64 Manchester answers decoded with parity checks; tag model from EM's AN604010 and sigrok em4305 (commands: 80 bits, the field stops and the Write Word fields) | 0.25 |
| 10 | Commodore serial IEC bus | iec | likely | **pass**: the computer's side (ATN commands, LISTEN/OPEN/SECOND/TALK/CLOSE, EOI, turnaround, reading the drive's data); disk drive model after Butterfield and sigrok iec read all 26 bytes with their meaning and EOI | 0.07 |
| 15 | Microwire | microwire | likely | **pass**: controller of a 93C46 x16 EEPROM (EWEN, WRITE with busy/ready polling, sequential READ, ERASE, EWDS); every edge on the timed GPIO; sigrok microwire + eeprom93xx read all 26 fields and 7 status checks | 0.22 |
| 18 | Siemens SDA 2506-5 EEPROM | sda2506 | likely | **pass**: controller (erase + write, readout, erase only, 10 ms programming); device model from the Siemens data sheet and sigrok sda2506 read all 9 commands and 4 data bytes | 0.25 |
| 22 | Stepper motor step/dir | stepper_motor | likely | **pass**: controller, trapezoidal ramp on the timed GPIO; 65 steps exact to the cycle; driver model (A4988 timing) clean; sigrok reads 64 positions and 64 speeds | 0.03 |
| 23 | STM8 SWIM | swim | likely | **pass**: host (activation, sync, WOTF, SRST, ROTF) at low speed; target model from UM0470 and sigrok swim read the enter sequence, both sync frames and all 27 commands, counts, addresses and bytes | 0.06 |
| 25 | TDM audio | tdm_audio | likely | **pass**: clock master and transmitter, 4 x 16-bit slots at 48 kHz (DSP mode A); receiver model and sigrok tdm_audio read all 32 samples of 8 frames | 0.05 |

**All eight passed**, as predicted (all eight were "likely"). None needed a
change to the RTL. Work started after the draw commit (09:01 UTC) and the
last protocol passed at 09:52 UTC.

Hours: wall clock from the start of the model to the first passing run.
For each protocol the peer model, written from the cited public document,
was committed before any firmware (see the commit times in `git log`). The
models and the firmware were written by the same AI session, one after the
other, not by separated writers; the sigrok decoders are the judge nobody
here wrote.

## Bug fixes to the RTL after the freeze

None.

## Notes per protocol

**#22 Stepper step/dir** (`sw/examples/stepper`, 472 bytes; `test/test_stepper.py`;
model `test/lib/stepdir.py`). Every STEP and DIR edge is a timed-GPIO event, so
the step intervals are exact whatever the C code does; the profile ramps the
period from 50 us to 10 us and back. Nothing in the chip was missing.

**#15 Microwire** (`sw/examples/microwire`, 790 bytes; `test/test_microwire.py`;
model `test/lib/microwire.py`, 93C46 data sheet). The engines sample their RX
at most 7 cycles after a clock edge, but a 93C46 changes DO up to 400 ns
after the rising SK edge and is read before the falling one, so this
controller is written with the timed GPIO (CS, SK, DI) and a GPIO read of DO
500 ns after each rising edge. Two firmware mistakes on the way, both found
by the chip's LATE flag: two changes scheduled for the same cycle (the queue
applies one event per cycle; they belong in one `pins_out_at`), and too
little lead between reading DO and queueing the next bit. Nothing in the
chip was missing.

**#25 TDM audio** (`sw/examples/tdm`, 292 bytes; `test/test_tdm.py`; model
`test/lib/tdm.py`). Engine 0 makes BCLK (3.072 MHz with the fractional
divider) and the data; engine 2 makes the frame sync, clocked by the BCLK
pin read back inside the chip, so the two stay aligned bit for bit. Nothing
in the chip was missing.

**#18 SDA 2506-5** (`sw/examples/sda2506`, 714 bytes; `test/test_sda2506.py`;
model `test/lib/sda2506.py`, Siemens data sheet 06.94). Timed-GPIO controller
with D as an open-drain uio pin. sigrok's sda2506 decoder waits
`int(2.5 * 1e6 / samplerate)` samples after a falling clock edge before it
reads D, which equals the data sheet's 2.5 us only at a 1 MHz sample rate
(at 100 MHz it reads at the edge itself and shifts every byte by one bit),
so this trace is judged at 1 MHz. Nothing in the chip was missing.

**#3 Atmel PDI** (`sw/examples/pdi`, 731 bytes; `test/test_pdi.py`; model
`test/lib/pdi.py`). Engine 0 runs as a synchronous serial port (PDI_CLK out,
mode 0, LSB first, 12-bit frames with even parity and two stop bits) on an
open-drain data pin, so the device can answer on the same pin; C finds the
answer's start bit after the guard time by clocking single idle bits.
Nothing in the chip was missing.

**#23 STM8 SWIM** (`sw/examples/swim`, 941 bytes; `test/test_swim.py`;
model `test/lib/swim.py`, ST UM0470). The host's pulse-width bits are
timed-GPIO pulses on an open-drain pin (13 or 125 cycles low in a 138-cycle
slot); the target's bits are read with the edge capture unit (falling edge
stamped, line sampled 1 us later). The first try sent each activation pulse
low half first; UM0470's figure and the decoder have the high half first
(rising edges one period apart), fixed in the firmware. sigrok's swim
decoder reads the sample rate in `start()`, which the VCD input delivers
later, so the trace is converted to a sigrok session file before decoding.
Nothing in the chip was missing.

**#10 Commodore IEC** (`sw/examples/iec`, 1006 bytes; `test/test_iec.py`;
model `test/lib/iec.py`, after J. Butterfield, Compute! July 1985). Plain C
on three open-collector uio pins (output enables), with microsecond waits
on the cycle counter; the bus is slow enough that no engine is needed.
Nothing in the chip was missing.

**#7 EM4205/EM4305** (`sw/examples/em4305`, 1166 bytes; `test/test_em4305.py`;
model `test/lib/em4305.py`, EM Microelectronic AN604010; the full EM4305
data sheet was not available to us, the app note gives the downlink coding,
command structure and answer patterns). The chip makes the 125 kHz carrier:
engine 3 shifts one bit per half period, C builds the stream with the field
stops, and keeps the FIFO full while it samples the tag's Manchester answer
on the demodulator input. sigrok's em4305 decoder reads the carrier; it only
decodes 50- and 57-bit commands into fields (Read Word is 12 bits, so its
bits are compared one by one) and counts trailing '1' bits only at the next
field stop. Its damaged-copy control fails for 1 of 9 positions: most of
the trace is plain carrier while the tag answers, where a missing burst is
not part of a command. Nothing in the chip was missing.
