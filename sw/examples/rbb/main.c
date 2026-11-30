/*
 * Copyright (c) 2026 Tyler Hong
 * SPDX-License-Identifier: Apache-2.0
 *
 * rbb: a JTAG adapter for unmodified OpenOCD. The chip runs OpenOCD's
 * remote_bitbang protocol (one ASCII character per pin operation) in C; a
 * host relays the characters between OpenOCD's TCP socket and the chip's
 * shared memory (tools/polyglot_rbb.py, over the host port).
 *
 * Characters (OpenOCD doc/manual/jtag/drivers/remote_bitbang.txt):
 *   '0'..'7'  write TCK, TMS, TDI = bits 2, 1, 0 of (c - '0')
 *   'R'       read TDO: append '0' or '1' to the reply
 *   'B' 'b'   blink: LED on uo[0] on / off
 *   'r'..'u'  reset TRST, SRST = bits 1, 0 of (c - 'r'): SRST_N on uo[5]
 *             (active low, driven while asserted); no TRST pin
 *   'Q'       quit
 *
 * Pins: TCK uo[2], TDI uo[3], TMS uo[4], TDO ui[1] (as the jtag example),
 * LED uo[0], SRST_N uo[5].
 *
 * Shared memory (PG_SHARED, written by the host while the chip waits):
 *   [0] request sequence number (the host writes it last)
 *   [1] request length in bytes (at most 128)
 *   [2] last sequence number done (the chip writes it last)
 *   [3] reply length in bytes (at most 64 'R' per request)
 *   [4] characters processed in total, [5] unknown characters, [6] 1 after 'Q'
 *   bytes 0x40..0xBF: request characters, bytes 0xC0..0xFF: reply characters
 */

#include "protocol.h"

#define TCK    PIN_UO(2)
#define TDI    PIN_UO(3)
#define TMS    PIN_UO(4)
#define TDO    PIN_UI(1)
#define LED    PIN_UO(0)
#define SRST_N PIN_UO(5)

#define JMASK  ((1u << TCK) | (1u << TMS) | (1u << TDI))
#define TDO_SETTLE 8u                /* ticks from a TCK write to a TDO read: input synchronizer + peer */

int main(void)
{
    volatile uint32_t *sh = PG_SHARED;
    const volatile uint8_t *req = (const volatile uint8_t *)PG_SHARED + 0x40;
    volatile uint8_t *rep = (volatile uint8_t *)PG_SHARED + 0xC0;
    uint32_t done = 0, total = 0, unknown = 0;
    uint32_t out = (1u << SRST_N) | (1u << TMS);
    uint32_t t_write = now();

    PG_GPIO_OUT = out;
    sh[2] = 0;
    host_irq(1);                     /* ready */
    for (;;) {
        uint32_t seq;
        while ((seq = sh[0]) == done) { }
        uint32_t n = sh[1], r = 0;
        if (n > 128u) n = 128u;
        for (uint32_t i = 0; i < n; i++) {
            uint32_t c = req[i];
            if (c >= '0' && c <= '7') {
                uint32_t v = c - '0';
                out = (out & ~JMASK) | ((v >> 2 & 1u) << TCK) | ((v >> 1 & 1u) << TMS) | ((v & 1u) << TDI);
                PG_GPIO_OUT = out;
                t_write = now();
            } else if (c == 'R') {
                wait_until(t_write + TDO_SETTLE);
                if (r < 64u) rep[r++] = (uint8_t)('0' + pin_read(TDO));
            } else if (c == 'B' || c == 'b') {
                out = c == 'B' ? out | (1u << LED) : out & ~(1u << LED);
                PG_GPIO_OUT = out;
            } else if (c >= 'r' && c <= 'u') {
                out = ((c - 'r') & 1u) ? out & ~(1u << SRST_N) : out | (1u << SRST_N);
                PG_GPIO_OUT = out;
            } else if (c == 'Q') {
                sh[6] = 1;
            } else {
                unknown++;
            }
        }
        total += n;
        sh[3] = r;
        sh[4] = total;
        sh[5] = unknown;
        done = seq;
        sh[2] = done;
    }
}
