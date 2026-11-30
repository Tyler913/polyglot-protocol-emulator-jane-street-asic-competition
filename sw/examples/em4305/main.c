/*
 * Copyright (c) 2026 Tyler Hong
 * SPDX-License-Identifier: Apache-2.0
 *
 * em4305: a 125 kHz reader for EM4205/EM4305 tags (held-out protocol #7,
 * drawn after the RTL freeze), after EM's application note AN604010. The
 * chip makes the carrier itself: engine 3 shifts one bit per half carrier
 * period (200 cycles, 4 us) on the antenna driver pin, and C builds the bit
 * stream: carrier on = 1,0,1,0..., field stop = 0s. Commands: a first field
 * stop of 50 RF cycles, 17 cycles on, then bits of 32 cycles ('0' = 15 off +
 * 17 on, '1' = 32 on): a leading 0, the command with parity, the address
 * A0..A3 0 0 with parity, and for Write Word the data rows D0..D7 P0 ...,
 * the column parities and a final 0. The tag answers on the demodulator
 * output in RF/64 Manchester (0 = low then high); C samples each half bit
 * while it keeps the carrier going.
 *
 * Sequence: Write Word 5 = 0x12345678 (expects OK), Read Word 5, Read Word 1.
 * Pins: antenna driver uo[2] (P10), demodulator output ui[1] (P17).
 * Results: [0] word 5, [1] word 1, [2] patterns seen (OK = 0x0A each, byte
 * per answer), [3] parity/decoding errors, [4] 0x600D0007.
 */

#include "protocol.h"

#define ANT   PIN_UO(2)
#define DEMOD PIN_UI(1)
#define RF    W3
#define HALF  200u                     /* cycles per half carrier period (125 kHz) */
#define BIT   (64u * 2u * HALF)        /* RF/64 uplink bit */

static uint32_t acc, nacc, phase = 1, errors;

static void half(uint32_t v)
{
    acc |= v << nacc;
    if (++nacc == 32) { wire_put(RF, acc); acc = 0; nacc = 0; }
}
static void on(uint32_t fc)  { for (uint32_t i = 0; i < 2 * fc; i++) { half(phase); phase ^= 1u; } }
static void off(uint32_t fc) { for (uint32_t i = 0; i < 2 * fc; i++) half(0); phase = 1; }
static void dbit(uint32_t b) { if (b) on(32); else { off(15); on(17); } }

static void send_bits(uint32_t v, int n) { for (int i = 0; i < n; i++) dbit((v >> i) & 1u); }

static void command(uint32_t op3, uint32_t addr, int with_data, uint32_t w)
{
    off(50);                           /* first field stop */
    on(17);
    dbit(0);
    send_bits(op3, 3);
    dbit(__builtin_parity(op3));
    send_bits(addr & 15u, 4);
    dbit(0); dbit(0);
    dbit(__builtin_parity(addr & 15u));
    if (with_data) {
        uint32_t pc = 0;
        for (int r = 0; r < 4; r++) {
            uint32_t b = (w >> (8 * r)) & 0xFFu;
            send_bits(b, 8);
            dbit(__builtin_parity(b));
            pc ^= b;
        }
        send_bits(pc, 8);
        dbit(0);
    }
    while (nacc) half(phase), phase ^= 1u;   /* carrier to the word boundary */
}

/* Keep the field on until time t (TX FIFO kept full of carrier words) */
static void carrier_until(uint32_t t)
{
    while (!time_reached(t))
        if (WIRE_TX_LEVEL(RF->STATUS) < 3u) wire_put(RF, phase ? 0x55555555u : 0xAAAAAAAAu);
}

/* Receive n Manchester bits; returns them LSB first in out[] */
static int receive(uint8_t *out, int n)
{
    capture_arm(DEMOD, EDGE_FALL);
    uint32_t t = now(), limit = t + 20u * BIT;
    while (!capture_ready()) {
        if (time_reached(limit)) { errors++; return -1; }
        carrier_until(now() + 400u);
    }
    uint32_t t0 = capture_wait();      /* start of the first bit (a 0 starts low) */
    for (int k = 0; k < n; k++) {
        uint32_t tb = t0 + (uint32_t)k * BIT;
        carrier_until(tb + BIT / 4);
        int h1 = pin_read(DEMOD);
        carrier_until(tb + 3 * BIT / 4);
        int h2 = pin_read(DEMOD);
        if (h1 == h2) errors++;
        out[k] = (uint8_t)h1;          /* 1 = high then low */
    }
    return 0;
}

static uint32_t pattern(const uint8_t *b)
{
    uint32_t p = 0;
    for (int i = 0; i < 8; i++) p = (p << 1) | b[i];
    return p;                          /* OK = 0000 1010 = 0x0A */
}

static uint32_t read_word(uint32_t addr, uint32_t *pats)
{
    uint8_t b[53];
    command(1u, addr, 0, 0);           /* Read Word: 1,0,0 then parity 1 */
    if (receive(b, 53)) return 0;
    *pats = (*pats << 8) | pattern(b);
    uint32_t w = 0, pc = 0;
    for (int r = 0; r < 4; r++) {
        uint32_t v = 0;
        for (int i = 0; i < 8; i++) v |= (uint32_t)b[8 + 9 * r + i] << i;
        if ((uint32_t)__builtin_parity(v) != b[8 + 9 * r + 8]) errors++;
        w |= v << (8 * r);
        pc ^= v;
    }
    for (int i = 0; i < 8; i++) if (((pc >> i) & 1u) != b[8 + 36 + i]) errors++;
    if (b[52]) errors++;
    return w;
}

int main(void)
{
    wire_config(RF, (wire_cfg_t){ WIRE_EN | WIRE_TX | WIRE_LEN(32), HALF, WIRE_PINS(ANT, 0, 0), 0u });
    on(16);
    carrier_until(now() + PG_US_TO_TICKS(2000));    /* power the tag up */

    uint32_t pats = 0;
    uint8_t b[8];
    command(2u, 5u, 1, 0x12345678u);   /* Write Word: 0,1,0 then parity 1 */
    if (receive(b, 8) == 0) pats = pattern(b);
    carrier_until(now() + PG_US_TO_TICKS(500));
    PG_SHARED[0] = read_word(5u, &pats);
    carrier_until(now() + PG_US_TO_TICKS(500));
    PG_SHARED[1] = read_word(1u, &pats);
    carrier_until(now() + PG_US_TO_TICKS(200));
    PG_SHARED[2] = pats;
    PG_SHARED[3] = errors;
    PG_SHARED[4] = 0x600D0007u;
    host_irq(1);
    for (;;) carrier_until(now() + 1000u);           /* keep the field on */
}
