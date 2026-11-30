# Predictions (written 2026-11-30, before the draw)

For each pool protocol: the role we would take, how we expect to build it on
the frozen chip, and whether we expect it to pass. Overall we expect 22 to
24 of the 26 to pass. These are predictions, not results.

| # | Protocol | Role | Expected building blocks | Prediction |
|---|---|---|---|---|
| 1 | AC'97 | controller (link side) | BIT_CLK 12.288 MHz from the codec as an external engine clock; 256-bit frames at 48 kHz | **uncertain**: 12.288 MHz is just under F/4 (12.5 MHz), the engines' limit for an external clock |
| 2 | Renesas AUD | trace capture (receiver of AUDCK/AUDSYNC/AUDATA) | DMA or engine capture of a 4-bit bus on AUDCK | likely, at a few MHz of AUDCK |
| 3 | Atmel PDI | programmer | engine with internal clock, bidirectional data, 8E2 frames | likely |
| 4 | DCF77 | transmitter of the demodulated time code | timed GPIO, 100/200 ms pulses each second; simulated at a reduced clock | likely |
| 5 | DSI lighting | controller | Manchester at 1200 bit/s (engine or timed GPIO) | likely |
| 6 | EM4100 | tag (card side, baseband) | Manchester at RF/64, 64-bit frames with row/column parity | likely |
| 7 | EM4205/EM4305 | reader or tag | reader: gaps for commands, tag: biphase/Manchester answers | likely |
| 8 | FlexRay | transmitter (and receiver if it works) | NRZ at 10 Mbit/s (5 cycles per bit), CRC-11 and CRC-24 in C | TX likely; RX **uncertain** (5 samples per bit) |
| 9 | IEEE-488 (GPIB) | controller-talker | DIO on the 8 bidirectional pins, DAV/EOI/ATN out, NRFD/NDAC in, 3-wire handshake in C | likely (talker); a listener needs no more pins |
| 10 | Commodore IEC | controller | open-drain ATN/CLK/DATA, slow handshake in C | likely |
| 11 | RC-6 | transmitter | 36 kHz carrier as an engine stream, Manchester with a double-width trailer bit | likely |
| 12 | LPC | host or peripheral | LCLK is 33 MHz | **fail expected**: a 33 MHz synchronous bus is beyond a 50 MHz chip that samples its pins through synchronizers |
| 13 | SEGA Maple | host | two lines alternating as clock and data, 2 Mbit/s | **uncertain**: tight for C between bits; may need an engine trick |
| 14 | Intel MCS-48 | external program memory (ROM emulator) | answer PSEN within the 8048's access time | **fail expected** at a standard 8048 clock (a reply within a few hundred ns from C); possible at a slow 8048 clock |
| 15 | Microwire | controller (93C46-style EEPROM) | SPI engine, odd frame lengths | likely |
| 16 | Qi | receiver (power receiver's packets) | 2 kbit/s biphase, preamble, checksum | likely |
| 17 | PT2262 remote | encoder | timed GPIO or engine stream of tri-state code words | likely |
| 18 | SDA 2506 | controller | 3-wire with CE, clocked in C or by an engine | likely |
| 19 | SD card, SD mode | host (1-bit bus) | engines with CRC-7 and CRC-16, response on CMD | likely |
| 20 | 7-segment display | driver | 7 or 8 GPIO outputs | likely |
| 21 | ST7735 | controller | SPI engine plus a D/C pin | likely |
| 22 | Stepper step/dir | controller | timed GPIO pulses with an acceleration ramp | likely |
| 23 | STM8 SWIM | host | open-drain pulse-width bits at 8 MHz-derived timing | likely |
| 24 | T55xx | reader or tag | gap-coded downlink, Manchester/biphase uplink | likely |
| 25 | TDM audio | controller | SPI-style engine words with a frame sync | likely |
| 26 | TLC5620 | controller | 11-bit serial words, LOAD and LDAC pulses | likely |
