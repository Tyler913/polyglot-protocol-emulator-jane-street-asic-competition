/*
 * Copyright (c) 2026 Tyler Hong
 * SPDX-License-Identifier: Apache-2.0
 *
 * pdi: an Atmel ATxmega PDI programmer (held-out protocol #3, drawn after
 * the RTL freeze), from the PDI chapter of the XMEGA AU manual. Engine 0
 * makes PDI_CLK (1 MHz) and shifts PDI_DATA, LSB first, as 12-bit frames:
 * start 0, 8 data bits, even parity, two stop bits. Both sides change the
 * data on the falling edge and sample it on the rising edge (SPI mode 0).
 * PDI_DATA is open drain with a pull-up: a 1 releases the line, so the
 * device can answer on the same pin. To receive, C clocks single idle bits
 * until the device's start bit arrives (after its guard time), then the rest
 * of the frame; further bytes of the answer follow back to back.
 *
 * Sequence: 24 idle bits (enable); STCS CTRL = 7 (guard time 2 bits); STCS
 * RESET = 0x59; KEY (NVM key); LDCS STATUS; STS/LDS a byte at 0x01002000;
 * ST ptr, REPEAT 3, ST *(ptr++) four bytes; ST ptr, REPEAT 3, LD *(ptr++);
 * LDS two bytes at 0x01002101.
 * Pins: PDI_CLK uo[2] (P10), PDI_DATA uio[4] (P4, pull-up).
 * Results: [0] STATUS, [1] byte read by LDS, [2] the four bytes read by LD,
 * [3] the 16-bit LDS, [4] frame errors in answers, [5] 0x600D0003.
 */

#include "protocol.h"

#define CLK  PIN_UO(2)
#define DATA PIN_UIO(4)
#define PDI  W0

static uint32_t frame_errors;

static uint32_t clock_bits(int n, uint32_t v) { wire_putn(PDI, n, v); return wire_get(PDI); }

static void send(uint8_t b)
{
    uint32_t p = __builtin_parity(b);
    clock_bits(12, (3u << 10) | (p << 9) | ((uint32_t)b << 1));
}

static void send_n(const uint8_t *b, int n) { for (int i = 0; i < n; i++) send(b[i]); }

static void send32(uint32_t v) { for (int i = 0; i < 4; i++) send((uint8_t)(v >> (8 * i))); }

static uint8_t receive(int first)
{
    uint32_t r;
    if (first) {                          /* guard time: idle bits until the start bit */
        int n = 0;
        while (clock_bits(1, 1u) & 1u)
            if (++n > 200) { frame_errors++; return 0; }
        r = clock_bits(11, 0x7FFu) << 1;  /* data, parity, stop bits */
    } else {
        r = clock_bits(12, 0xFFFu);
        if (r & 1u) frame_errors++;       /* no start bit */
    }
    uint8_t b = (uint8_t)(r >> 1);
    if (((r >> 9) & 1u) != (uint32_t)__builtin_parity(b) || ((r >> 10) & 3u) != 3u) frame_errors++;
    return b;
}

int main(void)
{
    wire_config(PDI, (wire_cfg_t){ WIRE_EN | WIRE_TX | WIRE_RX | WIRE_CLK_OUT | WIRE_OE_OPEN_DRAIN |
                                   WIRE_IDLE_HIGH | WIRE_LEN(12),
                                   PG_BIT_TICKS(1000000), WIRE_PINS(DATA, DATA, CLK), 0u });
    clock_bits(12, 0xFFFu);               /* enable: PDI_DATA high for >= 16 clocks */
    clock_bits(12, 0xFFFu);

    send(0xC2); send(0x07);               /* STCS CTRL: guard time 2 bits */
    send(0xC1); send(0x59);               /* STCS RESET: hold the CPU in reset */
    static const uint8_t key[9] = { 0xE0, 0xFF, 0x88, 0xD8, 0xCD, 0x45, 0xAB, 0x89, 0x12 };
    send_n(key, 9);                       /* KEY: NVM programming key */
    send(0x80);                           /* LDCS STATUS */
    PG_SHARED[0] = receive(1);

    send(0x4C); send32(0x01002000u); send(0xA5);       /* STS a4, i1 */
    send(0x0C); send32(0x01002000u);                   /* LDS a4, m1 */
    PG_SHARED[1] = receive(1);

    send(0x6B); send32(0x01002100u);                   /* ST ptr, i4 */
    send(0xA0); send(3);                               /* REPEAT 3 */
    static const uint8_t four[5] = { 0x64, 0x10, 0x20, 0x30, 0x40 };
    send_n(four, 5);                                   /* ST *(ptr++), i1 x 4 */
    send(0x6B); send32(0x01002100u);
    send(0xA0); send(3);
    send(0x24);                                        /* LD *(ptr++), m1 x 4 */
    uint32_t w = receive(1);
    for (int i = 1; i < 4; i++) w |= (uint32_t)receive(0) << (8 * i);
    PG_SHARED[2] = w;

    send(0x0D); send32(0x01002101u);                   /* LDS a4, m2 */
    uint32_t h = receive(1);
    h |= (uint32_t)receive(0) << 8;
    PG_SHARED[3] = h;
    clock_bits(12, 0xFFFu);

    PG_SHARED[4] = frame_errors;
    PG_SHARED[5] = 0x600D0003u;
    host_irq(1);
    pg_park();
}
