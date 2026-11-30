#!/bin/sh
# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
#
# Outside judge: run the tests that record their pin traces (lib/pinrec.py),
# then let sigrok's decoders judge every trace (sigrok_check.py).
#
#   ./sigrok.sh [out_dir]          default suite, Icarus (as in CI)
#   EXTENDED=yes ./sigrok.sh       plus the slow buses, with Verilator
#
# Needs sigrok-cli (Ubuntu: apt install sigrok-cli) or SIGROK_CLI=<path>;
# test_openocd also needs openocd (apt install openocd), else it is skipped.
# Writes <out_dir>/sigrok.md (table) and exits non-zero if a scenario fails.
set -e
cd "$(dirname "$0")"
OUT=$(realpath -m "${1:-sigrok_out}")
rm -rf "$OUT"
mkdir -p "$OUT"

DEFAULT=test_uart,test_spi,test_i2c,test_smbus,test_sd_spi,test_dmx512,test_onewire,test_ws2812,test_mdio,\
test_can,test_jtag,test_swd,test_ps2,test_usb_hid,test_usb_host,test_usb_pd,test_spdif,test_framing,test_stepper,test_microwire,test_tdm,test_pdi,test_openocd
SLOW=test_sda2506,test_swim,test_iec,test_em4305,test_sbus,test_crsf,test_cec,test_dali,test_lin,test_modbus,test_dht22,test_gpio_protocols,test_ir_nec,test_onewire_slave

PINREC="$OUT" make -B COCOTB_TEST_MODULES=$DEFAULT
if [ "$EXTENDED" = yes ]; then
    PINREC="$OUT" make -B SIM=verilator COCOTB_TEST_MODULES=$SLOW
fi
python3 sigrok_check.py "$OUT" --md "$OUT/sigrok.md"
