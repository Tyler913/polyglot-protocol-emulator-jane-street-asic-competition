# Outside judges: sigrok protocol decoders

Every protocol test is judged by an independent peer model written for this
project ([verification.md](verification.md)). As a second judge that nobody
here wrote, the tests also record the chip's pins and let the decoders of
[sigrok](https://sigrok.org/) (libsigrokdecode, used by PulseView and many
logic analysers) read them.

## How a scenario is judged

1. A test records the 24 pins while it runs (`test/lib/pinrec.py`, enabled by
   `PINREC=<dir>`) and saves them as a VCD file with 10 ns resolution, next to
   a JSON file that names the decoder stack, its options, and the values the
   decoder must find. The expected values come from the test's own data (what
   it asked the chip or the peer model to send), never from the trace.
2. `test/sigrok_check.py` runs `sigrok-cli` on the trace and compares, for
   each expectation, the decoded annotations with the expected values, in
   order.
3. No annotation may appear in any error or warning class of the decoders
   used, unless the scenario expects exactly that annotation (for example the
   frame error that every DMX512 or LIN BREAK is to a UART decoder, or the CAN
   frame sent with a broken CRC on purpose).
4. Negative control: the same check runs on nine damaged copies of the trace,
   each with one pulse of a bus line removed (at 10 %, 20 %, ... 90 % of its
   edges). At least one copy must fail, so every scenario shows that the judge
   can fail; the table gives how many did. (A lost pulse can leave the
   content unchanged, for example on a Manchester bus that the decoder
   samples once per bit.)

Run it with `test/sigrok.sh` (the default suite under Icarus, as in CI) or
`EXTENDED=yes test/sigrok.sh` (also the slow buses, under Verilator). The
GitHub test workflow runs the default part on every push (job `sigrok`,
`sigrok-cli` 0.7.2 from Ubuntu 24.04) and attaches the traces.

## Results

Decoders of the libsigrokdecode 0.5.3 release, `sigrok-cli` 0.7.2 *(RTL
simulation)*. The eight held-out protocols (`avr_pdi`, `em4305`, `iec`,
`microwire_93c46`, `sda2506`, `stepper_motor`, `swim`, `tdm_audio`) are judged
here too ([heldout/RESULTS.md](heldout/RESULTS.md)).

| Scenario | sigrok decoder(s) | Values checked | Content and no errors | Damaged trace |
|---|---|---|---|---|
| avr_pdi | avr_pdi | 13 | PASS | 9/9 fail |
| can_arbitration | can | 13 | PASS | 9/9 fail |
| can_b_arbitration | can | 17 | PASS | 9/9 fail |
| can_b_receive | can | 46 | PASS | 9/9 fail |
| can_receiver_ack | can | 30 | PASS | 9/9 fail |
| can_send_ack | can | 7 | PASS | 9/9 fail |
| cec | cec | 17 | PASS | 9/9 fail |
| crsf_fc | uart | 168 | PASS | 9/9 fail |
| dali | dali | 6 | PASS | 2/9 fail |
| dali_bus | dali | 7 | PASS | 3/9 fail |
| dht22 | am230x | 9 | PASS | 9/9 fail |
| dmx512_16ch | uart | 60 | PASS | 9/9 fail |
| dmx512_512ch | uart | 516 | PASS | 9/9 fail |
| em4305 | em4305 | 103 | PASS | 1/9 fail |
| i2c_eeprom_1000k | i2c | 24 | PASS | 8/9 fail |
| i2c_eeprom_100k_stretch | i2c | 25 | PASS | 9/9 fail |
| i2c_eeprom_400k | i2c | 25 | PASS | 9/9 fail |
| i2c_target_1000k | i2c | 15 | PASS | 6/9 fail |
| i2c_target_400k | i2c | 15 | PASS | 6/9 fail |
| i2s_rx | i2s | 24 | PASS | 9/9 fail |
| i2s_tx | i2s | 24 | PASS | 9/9 fail |
| iec | iec | 78 | PASS | 6/9 fail |
| ir_nec | ir_nec | 3 | PASS | 8/9 fail |
| jtag_1000k | jtag | 12 | PASS | 9/9 fail |
| jtag_5000k | jtag | 12 | PASS | 9/9 fail |
| lin_master | uart | 32 | PASS | 9/9 fail |
| mdio | mdio | 6 | PASS | 9/9 fail |
| microwire_93c46 | microwire+eeprom93xx | 33 | PASS | 9/9 fail |
| midi | uart+midi | 10 | PASS | 9/9 fail |
| modbus_rtu | uart+modbus | 32 | PASS | 9/9 fail |
| onewire_read_rom | onewire_link+onewire_network | 4 | PASS | 9/9 fail |
| onewire_slave | onewire_link+onewire_network | 7 | PASS | 6/9 fail |
| ps2_host | ps2 | 0 | SKIP | - |
| openocd_jtag | jtag | 6 | PASS | 8/9 fail |
| sbus_encode | uart | 50 | PASS | 9/9 fail |
| sd_spi | spi+sdcard_spi | 10 | PASS | 1/9 fail |
| sda2506 | sda2506 | 37 | PASS | 7/9 fail |
| smbus_pec | i2c | 19 | PASS | 7/9 fail |
| spdif_receive_48k | spdif | 61 | PASS | 9/9 fail |
| spdif_receive_96k | spdif | 61 | PASS | 9/9 fail |
| spdif_send_48k | spdif | 46 | PASS | 9/9 fail |
| spdif_send_96k | spdif | 46 | PASS | 9/9 fail |
| spi_ram_mode0_1000k | spi | 36 | PASS | 9/9 fail |
| spi_ram_mode0_12500k | spi | 36 | PASS | 9/9 fail |
| spi_ram_mode1_1000k | spi | 36 | PASS | 9/9 fail |
| spi_ram_mode2_1000k | spi | 36 | PASS | 9/9 fail |
| spi_ram_mode3_5000k | spi | 36 | PASS | 9/9 fail |
| spi_target_mode0 | spi | 18 | PASS | 9/9 fail |
| spi_target_mode3 | spi | 18 | PASS | 9/9 fail |
| stepper_motor | stepper_motor | 128 | PASS | 9/9 fail |
| swd_1000k | swd | 34 | PASS | 6/9 fail |
| swd_5000k | swd | 31 | PASS | 3/9 fail |
| swim | swim | 27 | PASS | 9/9 fail |
| tdm_audio | tdm_audio | 32 | PASS | 9/9 fail |
| uart_1000000 | uart | 68 | PASS | 9/9 fail |
| uart_115200 | uart | 16 | PASS | 9/9 fail |
| uart_3000000 | uart | 90 | PASS | 9/9 fail |
| uart_autobaud_1000000 | uart | 7 | PASS | 9/9 fail |
| uart_autobaud_460800 | uart | 7 | PASS | 9/9 fail |
| uart_autobaud_57600 | uart | 7 | PASS | 9/9 fail |
| usb_fs_host | usb_signalling+usb_packet | 80 | PASS | 9/9 fail |
| usb_hid_enumeration | usb_signalling+usb_packet | 111 | PASS | 9/9 fail |
| usb_hid_full_speed | usb_signalling+usb_packet | 111 | PASS | 9/9 fail |
| usb_ls_host | usb_signalling+usb_packet | 76 | PASS | 9/9 fail |
| usb_pd_sink | usb_power_delivery | 12 | PASS | 5/9 fail |
| wiegand | wiegand | 26 | PASS | 9/9 fail |
| wiegand_in | wiegand | 26 | PASS | 9/9 fail |
| ws2812_chain | rgb_led_ws281x | 4 | PASS | 9/9 fail |

67 of 67 scenarios pass, 1 skipped; sigrok-cli 0.7.2, libsigrokdecode 0.5.3/6:1:2.

## What the decoders found

Nothing in the chip. Where a decoder disagreed with a test at first, the
cause was one of these, and each is handled as stated:

- **Test models with zero delay.** The MDIO PHY model changed MDIO in the
  same instant as the rising MDC edge, so a decoder that samples at the edge
  saw the next bit. IEEE 802.3 clause 22.3.4 allows a PHY 0 to 300 ns; the
  model now answers 100 ns after the edge (the chip still reads every
  register right). The 1-Wire master model started its first slot exactly at
  the end of the 480 us reset recovery; the `onewire_link` decoder ends its
  presence state in that sample and missed the slot. The model now waits
  10 us longer (both are legal).
- **Pins before the firmware runs.** Outputs reset low, so a line that idles
  high (UART, DMX512, LIN) is low from reset until the program configures it.
  Such traces start when the line first reaches its idle level (`idle=` in
  `pinrec.save`). On the board, the host loads the program before it enables
  a bus transceiver.
- **Limits of the 0.5.3 decoders**, worked around as noted in each test:
  `ps2` emits a word only at a twelfth falling clock edge (a device frame has
  eleven), so its scenario is skipped with these decoders; `lin` raises a
  Python error on every frame and `dmx512` loses the slot grid when slots
  follow each other without a mark, so both buses are judged by the `uart`
  decoder (a LIN or DMX512 byte is a UART frame); `can` does not check the CRC
  (a TODO in its source), so the CRC field it reads is compared with a CRC-15
  computed from the specification; `spdif` takes the time before the first
  edge as a pulse width and uses the first subframe to find the clock;
  `usb_power_delivery` ends a packet after 1 ms of idle line; `sdcard_spi`
  files ordinary command fields under its bit-warnings class (accepted only
  if no text in it reports a problem); `sda2506` waits
  int(2.5 * 1e6 / samplerate) samples before it reads data, 2.5 us only at
  1 MHz, so that trace is judged at 1 MHz; `swim` reads the sample rate in
  `start()`, before the vcd input provides it, so that trace is converted to
  a sigrok session file first; `em4305` decodes only 50- and 57-bit commands
  into fields and counts trailing 1 bits only at the next field stop.

The upstream decoders (libsigrokdecode git) fix several of these; running
them is a planned follow-up.
