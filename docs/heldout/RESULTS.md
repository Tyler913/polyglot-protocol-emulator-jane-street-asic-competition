# Results

## The draw

drand quicknet round 34408612 (2026-11-30 09:00:00 UTC), randomness
`838c34cba76a05050e61acd41fa91db2baa1beb81bbc49349e0b7cd23eb13f3c`
(the same value from api.drand.sh, api2.drand.sh and drand.cloudflare.com;
[beacon.json](beacon.json)). `python3 docs/heldout/draw.py 838c34cb...3f3c`
gives:

| # | Protocol | Decoder | Prediction | Result | Hours |
|---|---|---|---|---|---|
| 3 | Atmel ATxmega PDI | avr_pdi | likely | pending | |
| 7 | EM4205/EM4305 RFID | em4305 | likely | pending | |
| 10 | Commodore serial IEC bus | iec | likely | pending | |
| 15 | Microwire | microwire | likely | pending | |
| 18 | Siemens SDA 2506-5 EEPROM | sda2506 | likely | pending | |
| 22 | Stepper motor step/dir | stepper_motor | likely | pending | |
| 23 | STM8 SWIM | swim | likely | pending | |
| 25 | TDM audio | tdm_audio | likely | pending | |

Work starts after this commit. For each protocol: the peer model (from the
public specification) is committed first, then the firmware and the test.

## Bug fixes to the RTL after the freeze

None.
