/*
 * Copyright (c) 2026 Tyler Hong
 * SPDX-License-Identifier: Apache-2.0
 *
 * tdm: a TDM audio transmitter and clock master (held-out protocol #25,
 * drawn after the RTL freeze): 4 slots of 16 bits per frame at 48 kHz
 * (BCLK 3.072 MHz, 16.28 cycles per bit with the fractional divider), DSP
 * mode A: frame sync one BCLK wide, one bit before the MSB of slot 0; data
 * and frame sync change on the falling BCLK edge, the receiver samples on
 * the rising edge.
 *
 * Engine 0 makes BCLK and shifts the data (an SPI-style controller, mode 0,
 * 16-bit words). Engine 2 makes the frame sync: it is clocked by BCLK (its
 * clock pin is the BCLK output, read back inside the chip) and shifts a
 * 64-bit pattern per frame with a single 1 in the last bit, so frame sync and
 * data stay aligned bit for bit.
 *
 * Pins: BCLK uo[2] (P10), SD uo[3] (P11), FS uo[4] (P12).
 * Host parameter: [0] frames (0 = 8). Sample (frame f, slot c):
 * (f * 0x1357) ^ (c * 0x2468) (16 bits). Results: [1] 0x600D0025.
 */

#include "protocol.h"

#define BCLK PIN_UO(2)
#define SD   PIN_UO(3)
#define FS   PIN_UO(4)
#define SD_W W0
#define FS_W W2
#define SLOTS 4u

static void fs_frame(void)              /* 63 zeros, then the frame sync bit */
{
    wire_put(FS_W, 0u);
    wire_put(FS_W, 1u);
}

int main(void)
{
    uint32_t frames = PG_SHARED[0] ? PG_SHARED[0] : 8u;
    uint32_t fix8 = PG_BIT_FIX8_CONST(48000u * SLOTS * 16u);

    /* Frame sync engine: shifts on BCLK edges, mode 0, MSB first, 32-bit words */
    wire_config(FS_W, (wire_cfg_t){ WIRE_EN | WIRE_TX | WIRE_MSB_FIRST | WIRE_CLK_EXT | WIRE_LEN(32),
                                    2u, WIRE_PINS(FS, 0, BCLK), 0u });
    fs_frame();                         /* the pre-roll frame ends with the first frame sync */
    fs_frame();
    /* Data engine: makes BCLK, mode 0, MSB first, 16-bit words */
    wire_config(SD_W, (wire_cfg_t){ WIRE_EN | WIRE_TX | WIRE_MSB_FIRST | WIRE_CLK_OUT | WIRE_LEN(16),
                                    fix8 >> 8, WIRE_PINS(SD, 0, BCLK), WIRE_FRAC(fix8 & 0xFFu) });
    for (uint32_t c = 0; c < SLOTS; c++) wire_put(SD_W, 0u);   /* pre-roll: one silent frame */
    for (uint32_t f = 0; f < frames; f++) {
        for (uint32_t c = 0; c < SLOTS; c++)
            wire_put(SD_W, ((f * 0x1357u) ^ (c * 0x2468u)) & 0xFFFFu);
        if (f + 1 < frames) fs_frame();
    }
    wire_flush(SD_W);
    PG_SHARED[1] = 0x600D0025u;
    host_irq(1);
    pg_park();
}
