# Verification

## Approach

1. **The CPU is reused, not re-verified.** Hazard3 is silicon-proven (RP2350) and was verified with riscv-formal by its author. We test the integration: fetch from SRAM, byte/halfword/word accesses through our fabric, register accesses, blocking wait states.
2. **Protocols are tested end to end with real firmware.** Every test builds a C program with stock GCC, loads it over the host SPI port exactly as the board MCU would, runs it on the RTL, and watches the pins.
3. **Protocol correctness is judged by independent peer models**, and the pin traces again by sigrok's decoders ([sigrok.md](sigrok.md)). Each model is written from the protocol's specification or a device datasheet, not from our RTL: it decodes what the chip sends, checks timing rules, and answers as a real device or host would. A test passes only if the model is satisfied *and* the firmware reports success.
4. **Evidence levels.** Each claim says whether it comes from RTL simulation, gate-level simulation, P&R sign-off, or (later) FPGA.

## Test list (RTL simulation, `test/`, `make -C test`)

`make -C test` runs the default list with Icarus (also the CI simulator). `make -C test SIM=verilator EXTENDED=yes` adds the tests that need tens of milliseconds of bus time at the protocols' real speeds; Verilator runs them about 30 times faster (the whole set in about 11 minutes). Icarus stays the reference because it models X. Every protocol and its model are also listed in [protocols.md](protocols.md).

| Test | Firmware | Independent model / checks |
|---|---|---|
| `test_boot` | `memtest`, `blink`, `busy` | SPI load and read-back; all 14 KB across the three macros and address repeat (`test_memory_span`); byte/halfword/word stores and loads through the fabric (incl. store-then-load stalls); pin toggling without drift; host writes and reads while the CPU keeps the SRAM port fully busy |
| `test_host_lib` | `uart_echo`, `blink` | The demo board's host library (`tools/polyglot_host.py`, the file that runs in MicroPython on the RP2350) drives the host port unchanged, its pin calls bridged into the simulation: load with read-back, run, status, shared-memory counters, halt, second load; the UART model judges the echo |
| `test_tgpio` | `timed_gpio` | Every scheduled pin change lands on its exact cycle (incl. changes 1 cycle apart, multi-pin, output-enable); LATE flag; edge capture error 0 cycles; blocking timeout returns after the limit |
| `test_uart` | `uart_echo` | UART model (`lib/uart.py`): mid-bit decoding plus a check that every edge lies on the bit grid; 1 Mbaud back to back, 115200, 3 Mbaud at 16.67 cycles/bit with the sender 3 % fast; framing-error recovery |
| `test_spi` | `spi_ram`, `spi_target` | SPI RAM model (23x-style) in modes 0-3 at 1, 5 and 12.5 MHz (F/4 with RX sample delay); protocol checks (SCK idle at CS edges, whole bytes); SPI target driven by a controller model with CS framing and an aborted frame |
| `test_i2c` | `i2c_eeprom`, `i2c_target` | Open-drain bus model; 24C02-style EEPROM (page write, write cycle with ACK polling, random read with repeated START, clock stretching) that checks setup/hold against SCL; the chip as a target driven by a controller model, which flags any SDA change by the target while SCL is high; both roles again at 1 MHz (Fast-mode Plus), SCL low/high times checked against the Fm+ minimums |
| `test_usb` | `usb_phy` | USB low-speed line model (`lib/usb.py`): NRZI, stuffing, SYNC, PID check bits, CRC16 residual, EOP length, bit timing; host packet at -1 % rate; hardware handshake within the 2..7.5 bit-time window |
| `test_usb_hid` | `usb_hid` | A USB host model enumerates the C keyboard (reset, descriptors at address 0 and 5, SET_ADDRESS, SET_CONFIGURATION, SET_IDLE) and reads 4 reports ("Hi"); all 37 answers within the turnaround limit. Concurrency: a UART model sends text at 115200 baud while the host polls; every character comes out as a key press |
| `test_eth` | `eth_tx` | IEEE 802.3 transmit decoder (`lib/eth.py`): Manchester symbols, differential pair, preamble/SFD, FCS checked with zlib, TP_IDL; run at a 40 MHz clock |
| `test_ws2812` | `ws2812` | WS2812 datasheet timing model: high-pulse widths and bit periods |
| `test_onewire` | `onewire` | 1-Wire device model (DS18B20-style ROM): reset/presence, write and read slot timing; CRC-8 checked in C |
| `test_dmx512` | `dmx512` | DMX512 receiver model from ANSI E1.11 (`lib/dmx512.py`): BREAK >= 92 us, MARK AFTER BREAK >= 12 us, 4 us bits on the start edge's grid (+/- 2 %), two stop bits, start code and channel data; 16 channels x 3 packets and a full 512-channel universe. Broken variants (84 us BREAK, 8 us MAB, one stop bit) fail it |
| `test_ps2` | `ps2_host` | PS/2 keyboard model (`lib/ps2.py`, open-drain bus; the device makes the clock): frames to the host, then host-to-device commands with the inhibit (>= 100 us), request to send, data changed only while CLK is low, odd parity, stop bit, device ACK and 0xFA answers; a frame inhibited mid-way is resent. Broken variants (80 us inhibit, even parity, data launched on the rising edge) fail it. The model also caught two host bugs: an inhibit started while the keyboard still held CLK low, and an ACK wait that saw the host's own start bit |
| `test_ir_nec` | `ir_nec` | NEC infrared receiver model (`lib/ir_nec.py`): the 38 kHz carrier (period +/- 2 %, duty), 9 ms / 4.5 ms leader, 562.5 us marks, 562.5 / 1687.5 us spaces (+/- 10 %), address/command inverses, a repeat code 108 ms after the frame. 120 ms of simulated time (about 20 minutes), so not in the default list: `make -C test COCOTB_TEST_MODULES=test_ir_nec`. The model's self-test (`python -m lib.ir_nec`) shows it rejects a 40 kHz carrier, an 8 ms leader, a bad inverse, a 15 % duty and a 700 us bit mark |
| `test_swd` | `swd` | ARM SW-DP + MEM-AP target model written from the ADIv5 rules (`lib/swd.py`): JTAG-to-SWD selection, lockout until DPIDR is read, request parity, ACK, turnarounds, posted AP reads, FAULT before power-up and ABORT, WAIT retries; flags contention on SWDIO and data changes too close to the rising SWCLK edge. Run at 1 MHz (with WAIT answers) and 5 MHz. Checked against broken firmware: a missing turnaround, a wrong write parity and a host that keeps driving SWDIO through the ACK all fail the test |
| `test_jtag` | `jtag` | IEEE 1149.1 chain model (`lib/jtag.py`): two devices with 16-state TAP controllers, IR capture (...01), IDCODE after reset, BYPASS, an 8-bit user register; checks TMS/TDI setup and hold around the rising TCK edge. Reads both IDCODEs, the captured IRs, counts the devices in BYPASS, writes the user register twice and reads the old values; 1 and 5 MHz |
| `test_canfd` | `canfd`, `canfd_rx` | CAN FD node model (`lib/canfd.py`, ISO 11898-1:2015 frame format) with its own sample points (80/75 % and 75/70 %), hard sync and resync: dynamic and fixed stuff bits, Gray-coded stuff count with parity, CRC-17/21 with the ISO initial value, the bit rate switch at BRS and the CRC delimiter; 0 to 64 bytes, base and extended IDs, with and without BRS, classic frames on the same bus; a bad-CRC frame must not be ACKed; 500 kbit/s + 2 Mbit/s and 1 + 5 Mbit/s; 12 frames back to back (3-bit intermission) into a DMA ring |
| `test_i3c` | `i3c` | MIPI I3C target model (`lib/i3c.py`): the controller never drives SDA high in open-drain phases, data words are push-pull with odd-parity T bits, target-ended reads, RSTDAA, SETDASA, GETPID/BCR/DCR, private write and read |
| `test_spdif` | `spdif` | IEC 60958 model (`lib/spdif.py`): decodes the chip's line from edge intervals (preambles, a transition at every slot start, parity, samples, channel status); sends a stream that starts mid-subframe, with +/-1 cycle of edge jitter at 48 kHz; 48 and 96 kHz |
| `test_usb_pd` | `usb_pd_sink` | USB PD source model (`lib/usbpd.py`): BMC, 4b5b, CRC-32, SOP; Source_Capabilities, Request (object 2, 2 A), Accept, PS_RDY; every GoodCRC must start within tTransmit (195 us) |
| `test_ltc` | `ltc` | SMPTE LTC model (`lib/ltc.py`): BCD fields, polarity bit, sync word of the chip's output; reading a stream that starts mid-frame (extended list) |
| `test_dma` | `dma` | UART model at 1 Mbaud: 120 bytes into a DMA ring with the CPU away, 120 bytes from a ring with no gap between frames; pattern generator checked on the pins (every change exactly 25 cycles apart, table values) and the logic analyzer's samples against the same sequence |
| `test_eth_rx` | `eth_rx` | IEEE 802.3 transmitter model (`EthRxDriver`): preamble, SFD, Manchester with seeded independent jitter on every edge, FCS; at 50 MHz (+/-5 ns) and 60 MHz (+/-8 ns, sender 0.1 % slow); a frame with a bad FCS is reported |
| `test_eth_ping` | `eth_ping` | ARP request and ICMP echo built from RFC 826/791/792 in Python; replies decoded by the transmit decoder and checked field by field (checksums, addresses, payload); 60 MHz |
| `test_eth_nlp` | `eth_ping` | 52 ms of idle line: link pulses 100 ns wide, 8..24 ms apart (IEEE 802.3 clause 14) |
| `test_usb_host` | `usb_host`, `usb_host_fs` | USB keyboard model (`lib/usb_device.py`) enumerated by the chip as host: token CRC5, SETUP + DATA0, data toggles, NAKs on the interrupt endpoint, the host's ACK within 7.5 bit times (measured 3.1), bus reset length, keep-alives; at full speed (48 MHz) also a start-of-frame token every 1 ms (+/- 0.5 us allowed, 0.08 us seen) with CRC5 and counting frame numbers |
| `test_usb_hid` (full speed) | `usb_hid_fs` | the same host model at 12 Mbit/s and 48 MHz; all 37 answers at 4.5 bit times |
| `test_sd_spi` | `sd_spi` | SD card model (`lib/sdcard.py`): >= 74 clocks, CMD0/8/55/41/58/17, CRC7 of every command checked (the engine computes it), block read at 12.5 MHz with CRC16 |
| `test_i2c_sniff` | `i2c_sniff` | a model controller and EEPROM talk at 400 kHz; the chip's trace must list every START, repeated START, byte with ACK/NACK and STOP |
| `test_smbus` | `smbus` | the EEPROM model as device; PEC bytes checked with an independent CRC-8, one correct and one corrupted PEC to read |
| `test_mdio` | `mdio` | clause 22 PHY model (`lib/mdio.py`): preamble, ST/OP, turnaround with the PHY driving 0 in its second bit, write then read back, an absent PHY |
| `test_framing` | `hdlc`, `hdlc_rx`, `i2s`, `i2s_rx`, `midi` | HDLC encoder for the receiver (stuffed data, bad FCS, abort) and decoder (flags, zero deletion, FCS-16 with the reflected algorithm); I2S receiver sampling WS/SD on rising BCLK, 48 kHz frame rate; an I2S transmitter model for the chip's receiver; MIDI parser with running status |
| `test_pulse_codes` | `dshot`, `sent` | DShot600 duty/period/checksum; SENT pulse lengths, low time, sync, CRC-4 by the J2716 lookup table (the C code computes it by polynomial arithmetic) |
| `test_hd44780` | `hd44780` | HD44780 model: tAS, PWEH, tDSW, tH, tcycE, the 4-bit initialization sequence and its waits, execution times, DDRAM contents |
| `test_lin` | `lin_master` | LIN slave on a wired-AND bus (`lib/lin.py`): break length, sync, PID parity, classic and enhanced checksums, a slave response |
| `test_modbus` | `modbus_master` | Modbus RTU server (`lib/modbus.py`): CRC-16, 3.5-character silence before frames, gaps inside frames, write, read, exception |
| `test_dali` | `dali` | DALI control gear (`lib/dali.py`): forward frames on the Te grid (+/-10 %), direct arc power, a query answered by a backward frame the chip decodes, a query nobody answers |
| `test_ir_rx` | `ir_rx` | NEC and RC-5 receiver-module waveforms with the remote's timing 8 % fast and 8 % slow |
| `test_gpio_protocols` | `quadrature`, `wiegand`, `uart_autobaud` | Gray-code steps at 1 and 0.5 us; Wiegand 26-bit both ways with parity, pulse width and interval checks; autobaud at 57600, 460800 and 1 Mbaud with a strict bit-grid check of the echo |
| `test_cec` | `cec` | HDMI-CEC follower (`lib/cec.py`): start and data bit timing, EOM, ACK stretching read by the chip, no ACK from an absent address |
| `test_ps2_device` | `ps2_device` | PS/2 host model (`lib/ps2_host.py`): scan codes with clock-rate and data-change checks, then Set LEDs with inhibit, request to send, device clocking and ACK |
| `test_onewire_slave` | `onewire_slave` | 1-Wire master model: reset/presence timing, READ ROM, SEARCH ROM, SKIP ROM + READ SCRATCHPAD and MATCH ROM with CRC8 |
| `test_quad` | `quad_uart` | All four Wire Engines at once (two full, two lite) as UARTs at 1 Mbaud, each judged by its own UART model: banners, then all four receivers busy at the same time and every byte echoed |
| `test_can` | `can`, `can_rx`, `can_b` | CAN bus model (`lib/can.py`, wired-AND bus with transceiver delay; standard and extended frames) and a second controller node: stuffing, CRC-15, ACK; the node joins the chip's SOF with a lower identifier, the chip loses arbitration at identifier bit 5, receives and acknowledges the winner's frame and retries. As a receiver only, the chip acknowledges frames with 0, 3 and 8 data bytes and does not acknowledge a frame with a bad CRC; each ACK is one bit long, starts 7 cycles (7 % of a bit) after the slot start in the sending node's timing, and the ACK delimiter stays recessive; CAN 2.0B: extended frames received and acknowledged (including DLC 0 and 1), and a standard frame winning arbitration against an extended one with the same base ID |
| `test_mixed` | `mixed4` | Four different protocols at once, one per engine, as four cooperative C tasks (`pt.h`): CAN (frame acknowledged by the bus model's node), SPI RAM write/read at 5 MHz, UART echo at 1 Mbaud and I2C EEPROM page write, ACK polling and read at 400 kHz. All four bus models run in the same simulation; the test also checks that the four tasks overlap in time |
| `test_queue` | `queue` + `sw/jobs/*` | A resident kernel runs up to four protocol jobs, one per engine; the host model loads eight jobs in two waves (I2C EEPROM 100 kHz, CAN 500 kbit/s, SPI RAM, UART 115200; then CAN 250 kbit/s on other pins, WS2812, UART 1 Mbaud, a second EEPROM at 400 kHz), each into its slot while the other slots keep running. Seven bus models run in the same simulation; the test checks every result and that second-wave jobs ran while a first-wave job was still running |
| `test_sbus` | `sbus` | serial line model with any format (`lib/serial.py`) and S.BUS frame model (`lib/sbus.py`): 8E2 inverted at 100000 baud, 16 x 11-bit channels, flags; a parity error rejected, a 0x0F data byte that must not resync, encoded bytes back to back at a 7 ms frame period |
| `test_crsf` | `crsf` | CRSF model (`lib/crsf.py`): frames every 2 ms at 420000 baud, CRC-8 (0xD5), RC channels and link statistics decoded, a CRC error rejected, battery telemetry answered after each good RC frame |
| `test_modbus_server` | `modbus_server` | Modbus client model (`lib/modbus.py`, 19200 8E1): functions 03, 06, 16, exceptions 01 and 02, broadcast without reply; frames that must be dropped silently: other address, bad CRC, a parity error, a 2-character gap |
| `test_lin_slave` | `lin_slave` | LIN master model (`lib/lin.py`): published and subscribed frames, enhanced and classic checksums, diagnostic Read by Identifier (0x3C/0x3D); unknown ID, PID parity error and wrong sync ignored |
| `test_iolink` | `iolink_master` | IO-Link device model (`lib/iolink.py`, IEC 61131-9): wake-up pulse 75..85 us, COM3 attempt ignored, COM2 answers, checksum per spec A.1.6 both ways, Direct Parameter page 1, MasterCommands, TYPE_2 cycles 2.3 ms apart |
| `test_sdi12` | `sdi12` | SDI-12 sensor model (`lib/sdi12.py`): BREAK >= 12 ms, marking >= 8.33 ms, gaps <= 1.66 ms, the recorder releases the line before the sensor answers; ?!, aI!, aM! with service request, aD0! |
| `test_kline` | `kline` | K-line ECU model (`lib/kline.py`, ISO 14230-2/-4): W5, TiniL, TWuP, P1..P4, checksums, StartCommunication, service 01 PIDs 0C and 0D |
| `test_biss` | `biss` | BiSS-C encoder model (`lib/biss.py`): 26-bit positions, nE/nW, inverted CRC-6, a corrupted CRC found; cable delays of 0.7 and 3.7 clock periods; MA must not pause inside a frame |
| `test_dht22` | `dht22` | DHT22 sensor model (`lib/dht22.py`, AM2302 datasheet): start signal >= 800 us, 40 pulse-width bits, negative temperature, a checksum error |
| `test_qspi_flash` | `qspi_flash` | quad-SPI flash model (`lib/qspi_flash.py`, command 0x6B): command and address on IO0, 8 dummy clocks, a nibble per clock on IO0..IO3; bus contention on IO0 is an error |
| `test_pdm_mic` | `pdm_mic` | second-order sigma-delta microphone model (`lib/pdm.py`) playing a 1 kHz sine; a sine fitted to the chip's CIC output must match in amplitude (CIC droop included) and leave a residual far below full scale |
| `test_mil1553` | `mil1553` | MIL-STD-1553B remote terminal model (`lib/mil1553.py`): command/data syncs, Manchester, odd parity, TXA/TXB never driven together, BC-to-RT and RT-to-BC transfers, no response from an absent RT |
| `test_arinc429` | `arinc429` | ARINC 429 line model (`lib/arinc429.py`): bipolar return-to-zero half-bit and bit timing (+/- 2 %), word gaps, odd parity, label order; a received parity error reported |
| `test_iso7816` | `iso7816` | smart-card model timed in card clocks (`lib/smartcard.py`, ISO 7816-3 T=0): the clock must never pause, ATR after reset, GET CHALLENGE with procedure byte and status word, the reader's parity |
| `test_eth_autoneg` | `eth_autoneg` | clause 28 link partner (`lib/autoneg.py`): FLP pulse width, clock and data pulse spacing, burst interval 8..24 ms, Link Code Words, acknowledge, the resolved mode (full duplex, and half duplex with a partner without it) |
| `test_can_gateway` | `can_gateway` | CAN FD node model (`lib/canfd.py`) at 1 Mbit/s and UART models at 3 Mbaud: 200 classic frames back to back by default (`GATEWAY_FRAMES=3000` tested too) with 3-bit intermission forwarded as Lawicel/SLCAN text, 30 frames sent by `t`/`T` commands with arbitration retry while receiving 60 more, acceptance filter (`M`/`m`), zero RX overflow or dropped text |
| `test_logic_analyzer` | `logic_analyzer` | Burst capture of 3,099 samples at 25 and 16.7 MS/s (every sample exact, none late) and 50 MS/s limit (late flag asserted); change-log DMA stream of 30,000 samples at 1.67 MS/s rebuilt bit for bit, and 5 MS/s overrun flagged via `DMA_STREAM` |
| `test_bench` | `bench` | Compute benchmark on a 4 KB buffer (~11 KB SRAM): bitwise and table CRC-32, SHA-256, word copy and libgcc 32-bit multiply/divide; every output recomputed and checked in Python |
| `test_stress4` | `stress4` | Sustained concurrent load on all four engines (CAN, SPI RAM, UART echo with or without DMA, I2C EEPROM) at environment-selected rates; run manually (`make -C test COCOTB_TEST_MODULES=test_stress4`) |
| `test_rmii`, `test_eth100_ping` | `rmii_echo`, `eth100_ping` | Experimental 100 Mbit/s RMII port variant (`src/variants/rmii/`, frozen at the 4 KB / pre-DMA revision; `make -C test RMII=yes`) against an independent RMII PHY model (`lib/rmii.py`): 60..1514-byte echo, bad FCS dropped, ARP and ICMP ping |

The default list (37 modules, 79 cocotb tests) runs in GitHub Actions on every push; the 25 extended modules (35 tests: `test_lin`, `test_modbus`, `test_dali`, `test_ir_nec`, `test_ir_rx`, `test_gpio_protocols`, `test_cec`, `test_ps2_device`, `test_onewire_slave`, `test_eth_nlp`, `test_sbus`, `test_crsf`, `test_modbus_server`, `test_lin_slave`, `test_iolink`, `test_sdi12`, `test_kline`, `test_dht22`, `test_pdm_mic`, `test_iso7816`, `test_eth_autoneg`, `test_ltc`, `test_can_gateway`, `test_logic_analyzer`, `test_bench`) run locally with Verilator (`make -C test SIM=verilator EXTENDED=yes`, 62 modules / 114 tests total). `test_stress4` and the two experimental RMII variant tests (`test_rmii`, `test_eth100_ping`) are run manually.

## Do the models fail when they should?

Each new model was run against a deliberately broken copy of its firmware and had to reject it (`make SIM=verilator`, 2026-11-19): a 12-bit LIN BREAK; a SENT CRC with the wrong seed; HDLC without zero insertion; an MDIO write turnaround of 11; an SD CRC7 with the wrong polynomial; a Modbus CRC with the wrong polynomial; a 50 us 1-Wire presence pulse; even parity from the PS/2 device; DALI sent LSB first. All nine fail their tests. Older models were checked the same way earlier (see `ai_use.md`).

The models added later the same night were checked the same way (2026-11-19, `test/mutation.py`, Verilator): S.BUS with odd parity; CRSF with CRC polynomial 0xD7; a Modbus server without the 1.5-character gap check; a LIN slave answering with the classic checksum; IO-Link checksum seed 0x53; BiSS-C CRC read as not inverted; a DHT22 bit threshold of 130 us; quad-SPI driving IO0 during the dummy clocks (bus contention); MIL-STD-1553 and ARINC 429 with even parity; the smart-card clock not fed during a wait (the card model sees the clock stop); a CAN 2.0B ACK one bit late; a second-order CIC for the PDM microphone; HDLC receive keeping stuffed zeros; full-speed SOF every 1.001 ms; a 10.8 ms SDI-12 BREAK (the sensor ignores it, as allowed); K-line bytes 4 ms apart; auto-negotiation pulses 70 us apart (outside 55.5..69.5 us). All eighteen fail their tests. One more mutation, refilling the card-clock FIFO only when it is empty, passed: the engine is still shifting its last word while C refills it, so the clock does not stop, and the model rightly accepts it.

## What the models found

Independent models catch mistakes in both the RTL and the test itself. Examples from development:

- RTL: after a UART frame with a low stop bit, the receiver started a phantom frame because it reacted to the line *level*. Fixed: start on an *edge* from idle, and drop a frame whose start bit is gone at mid-bit (glitch filter).
- RTL design gaps found while writing the I2C and USB tests: an external-clock engine must change data only on the launch edge (otherwise an I2C target would make a false START/STOP); a pre-queued auto-reply must not fire on a packet that ended before it was queued; cancelling a queued answer must not reset the receiver.
- Board-level issue found by the CAN model: after reset all `uo` outputs are 0, which on a CAN TXD is *dominant* and would block the bus while the program loads. CAN TXD therefore goes on a `uio` pin, which is high-impedance until the program enables the engine.
- RTL, found by `test_queue`: the host port only used SRAM cycles the CPU left idle. With four jobs running, the CPU used the port nearly every cycle, the host waited longer than one SPI byte, and the next byte overwrote the pending one, so a freshly loaded job had three missing bytes and trapped. Fixed in `pg_ahb.v` (the host now has priority, one CPU wait cycle per host byte); `test_boot` has a regression test that keeps the port 100 % busy.
- Firmware structure, found by `test_mixed`: with four tasks sharing one CPU, every task step must be shorter than the tightest FIFO allows (four UART bytes at 1 Mbaud = 2000 cycles). The CAN frame parser took longer, bit by bit, and the UART lost a byte; it now works on whole words with shifts.
- RTL, found by the SD card model: with a delayed MISO sample point (`RX_DELAY`, needed above F/8) the sample of a word's last bit came after the next, shorter word had started, so it was counted with the wrong length and the words slipped; a command of 8 + 32 + 7 + 1 bits then never completed. The length is now latched at the nominal sample point.
- RTL, found by the USB tests after adding the SYNC hunt: the glitch filter treated "no bit counted yet" as "first sample of the frame". With the hunt, the first bit after SYNC is also uncounted, so an ACK (whose PID starts with a 0, the idle level after NRZI) was dropped as a glitch; SETUP, DATA and IN PIDs start with a 1, which hid it. The filter now uses its own first-sample flag.
- RTL, found by the DALI test: the Manchester frame-end window is 2 bit periods, which at 1200 bit/s (41,667 cycles per bit) overflowed the 16-bit timer; it is 17 bits now.
- Firmware, found by the LIN model: the first BREAK went out before the bus had been recessive for a bit after configuration, and a BREAK started in the middle of the slave's last stop bit.
- Firmware timing at USB full speed (12 Mbit/s, a byte every 32 cycles): reading the RX FIFO byte by byte inside the main event loop was too slow, so the engine now drops the SYNC and delivers 16-bit words and C reads a packet in a tight loop; computing a token CRC5 (about 250 cycles) inside the 400-cycle window between a SETUP and its DATA was too slow, so the expected token is computed once per address; the status-stage ACK is queued when the last IN data is acknowledged, because the OUT token and its empty DATA packet arrive within about 150 cycles. Found by the host model's turnaround and response checks.
- Firmware, found by the device model in `test_usb_host`: the receive timeout started while the host's own packet was still being sent, and a packet pushed while the previous one was finishing followed it without the EOP's J state.
- Measured limits, written down instead of hidden: 10BASE-T receive tolerates +/-5 ns of independent jitter per edge at 50 MHz and +/-8 ns at 60 MHz (IEEE 802.3 allows +/-13.5 ns at a receiver, most of it slow cable ISI); a first run at +/-13.5 ns failed, which is how the bound was found. One CPU serves both directions in `eth_ping`, so a frame that arrives while a reply is being sent overflows the RX FIFO.
- Test-side bugs (the RTL was right): a DALI model that updated the wired-AND bus only while it was not busy itself, a PS/2 host model that sent the next byte before the keyboard had answered the previous one, a CEC model that required EOM on a frame the initiator rightly abandoned after a missing ACK, an I2C controller model that released SDA for START, an EEPROM model that took a repeated START's SCL rise for a data bit, a 1-Wire model that took its own presence release for a reset.

## Formal checks (`formal/`)

SymbiYosys checks, each written from the block's specification with every
input free ([formal/README.md](../formal/README.md)):

- the FIFO (every FIFO of the chip) equals a reference queue *(formal, unbounded)*;
- the bus fabric gives the CPU, the host port and the DMA one coherent
  memory: every read returns what was written, every SRAM write is exactly
  one master's request *(formal, unbounded)*;
- the timed GPIO lands an event in the cycle NOW == T, only on its mask,
  without LATE, and a late event at once with LATE *(formal, every input
  sequence of 80 cycles from reset)*;
- a DMA ring stays in bounds, keeps order, never overruns, and moves each
  word unchanged *(formal, 24 cycles from reset)*.

Every proof fails on deliberately broken copies of the RTL (17 mutants),
and every scenario the properties depend on is shown reachable
(`python3 formal/run.py`; CI job `formal` at reduced depth). Findings: the
host port is held off by back-to-back CPU stores (one cycle each), not
"at most two cycles" as `pg_ahb.v`'s comment says; harmless, since a host
byte takes at least 64 cycles. An event must be pushed at least 2 cycles
before its time T to land exactly at T.

## Held-out protocols

After the RTL freeze, eight protocols were drawn by a public random beacon
from a pool of 26 fixed beforehand (Atmel PDI, EM4305 RFID, Commodore IEC,
Microwire, SDA 2506, step/dir, STM8 SWIM, TDM audio) and written in C on the
frozen chip, each judged by a model written first from its document and by
sigrok: 8 of 8 pass, none needed a change to the RTL
([heldout/RESULTS.md](heldout/RESULTS.md)) *(RTL simulation)*.

## Outside judges (sigrok)

The pin traces of 66 scenarios (UART, SPI, I2C, SMBus, SD over SPI, DMX512,
1-Wire master and device, WS2812, MDIO, CAN 2.0A/B, JTAG, SWD, USB low- and
full-speed device and host, USB PD, S/PDIF, I2S, MIDI, Wiegand, CEC, DALI, LIN,
Modbus RTU, DHT22, NEC infrared, S.BUS, CRSF, the eight held-out protocols and the OpenOCD session below) are also read by sigrok's protocol decoders,
which must find exactly what each test sent, with no error annotation, and
must fail on damaged copies of each trace. 67 of 67 pass; details, method and
what the decoders found in [sigrok.md](sigrok.md).

## Outside software: OpenOCD drives the chip

Unmodified OpenOCD 0.12 (the stock Ubuntu binary) uses the chip as its JTAG
adapter (`test/test_openocd.py`, *RTL simulation*). OpenOCD's remote_bitbang
driver sends one ASCII character per pin operation over TCP;
`tools/polyglot_rbb.py` relays them through the host port with the
unchanged host library into the chip's shared memory, and the firmware
(`sw/examples/rbb`, about 60 lines of C, 386 bytes) moves TCK, TMS and TDI
and samples TDO. The chain is the independent two-device model of
`test_jtag`. OpenOCD finds both TAPs and checks their IDCODEs and IR capture
bits against the declared ones, reads one IDCODE by an IR scan and writes the
first device's USER register twice, getting the old values back (about 2,400
characters in 29 host requests, 810 TCK cycles); the TAP model checks setup
and hold on every edge, and sigrok's `jtag` decoder reads the same scans from
the pin trace. This is the structure a board would use (OpenOCD on a PC, the
relay over the host link, the chip on the JTAG pins); on the board the relay
runs over the FPGA prototype's serial bridge (`python3 tools/polyglot_rbb.py
<port>`), not yet tried. The idea of letting unmodified outside software
drive the simulated chip comes from two other entries, Nuntius and TSE,
which run OpenOCD and Linux against theirs. CI: the `sigrok` job installs
`openocd`; without it the test is skipped.

## Gate level and sign-off

- P&R sign-off of the full design (four engines): LVS clean, KLayout DRC clean, antenna clean, setup/hold met at 50 MHz in all corners (+2.64 ns setup slack at the slow corner, +0.039 ns hold slack at the fast corner, with the CAN FD, I3C and biphase hardware, the DMA and the 14 KB SRAM in three macros; 86 % utilization), Tiny Tapeout precheck passes *(P&R, local LibreLane run and local precheck, 2026-11-23; the official Tiny Tapeout GDS workflow on GitHub passed GDS, precheck, gate-level tests and viewer on this layout, run 45401312970, 2026-11-25, and on the earlier revisions)*.
- Gate-level simulation of the routed netlist (`make -C test GATES=yes`, Icarus 13 with the IHP cell and SRAM models): SPI load and read-back, patterns across all 14 KB and all three macros (`test_memory_span`), `memtest`, `blink`, host access while the CPU keeps the SRAM busy, all three UART tests, the four-engine `test_quad`, all five CAN tests (CAN 2.0A send/arbitration/receiver ACK and CAN 2.0B extended receive/arbitration), the SWD host, 10BASE-T receive at 50 and 60 MHz (Manchester clock recovery on engine 1), the quad-SPI flash read (all four engines as one port), the MIL-STD-1553 bus controller, ARINC 429 both ways, the BiSS-C master, the three DMA tests, the USB PD sink, the I3C controller, S/PDIF receive and send at 48 kHz and CAN FD receive and send at 500 kbit/s + 2 Mbit/s pass *(gate-level simulation, local, on the current 14 KB layout, 2026-11-23: boot, DMA, USB PD, I3C, four-engine, UART, CAN, S/PDIF and CAN FD, 23/23; the same set on the 12 KB layout, 2026-11-22; SWD and 10BASE-T receive on the 4 KB layout, 2026-11-21; the other programs on the layout before, 2026-11-19; earlier layouts also in the Tiny Tapeout GDS workflow, 2026-11-14)*. `test_tgpio` reads the RTL's cycle counter by name and is skipped at gate level.
- What gate level found: registers that a program never writes are X in simulation; a speculative register read let that X spread through the pipeline and stopped the CPU (silicon would just hold a random, unused value). The startup code now clears every register (22 bytes), and the CPU clears x0's register-file entry in reset.
- Second gate-level batch on the frozen RTL (`rtl-freeze`, routed 14 KB layout): 26 more modules, 49 tests, all pass: the Python host library against the netlist (`test_host_lib`), SPI (7), I2C (5), SMBus, SD over SPI, MDIO, WS2812, DMX512 (2), 1-Wire, JTAG (2), SWD (2), PS/2, USB device, USB host (2), USB HID (3), 10BASE-T send and receive (3), I2S/MIDI framing (5), DShot600 and SENT, HD44780, mixed protocols, the timed-GPIO queue, BiSS-C (2), quad-SPI flash, MIL-STD-1553 and ARINC 429 *(gate-level simulation, local, 2026-11-30)*.
- What the second batch found: the pin mux (`pg_io`) is combinational, so when an engine takes over a pin the zero-delay netlist can toggle that pin twice within one time step. The DShot test recorded this as a zero-width pulse and failed until its edge recorder read the settled level (`test/lib/edges.py`). The RTL is frozen and unchanged. On silicon such a hazard lasts a few gate delays at most, at the moment a program configures an engine onto a pin; firmware configures engines before the bus is active (for example before chip select), so peers see no edge.

## FPGA

The same RTL builds for an AMD Zynq UltraScale+ board (ALIENTEK DFZU2EG, `fpga/`): the SRAM macros become one block RAM with the same read timing, the chip's 24 pins go to a 3.3 V header, and an FPGA-only UART bridge lets a PC be the host. On the 2026-11-14 four-engine / 4 KB revision (before DMA, CAN FD, I3C, biphase and 14 KB SRAM were added), the whole chip took 11 % of the FPGA's LUTs and met 50 MHz with 12 ns of setup slack *(FPGA place and route, Vivado 2025.2)*. The bridge is simulated with the chip RTL: a program is loaded, read back and run, and a counter is read while the CPU runs *(RTL simulation, 2026-11-14 revision)*. Running it on the board, against real devices, is still to do.
