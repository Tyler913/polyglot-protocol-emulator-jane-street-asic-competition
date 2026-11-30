/*
 * Copyright (c) 2026 Tyler Hong
 * SPDX-License-Identifier: Apache-2.0
 *
 * swim: an STM8 SWIM host (held-out protocol #23, drawn after the RTL
 * freeze), low speed, from ST's UM0470. SWIM is one open-drain line; a bit
 * is 22 SWIM clocks of 125 ns (138 cycles here): '1' low for 2 clocks, '0'
 * low for 20. The host's bits are timed-GPIO pulses (the driver is switched
 * on and off at exact cycles). The target's bits are read with the edge
 * capture unit: each falling edge is stamped, and the line is sampled 1 us
 * later (still low: 0).
 *
 * Sequence: activation (16 us low, 4 pulses at 1 kHz, 4 at 2 kHz), wait for
 * the target's synchronization frame; WOTF SWIM_CSR (0x7F80) = 0xA0; SRST;
 * WOTF 4 bytes at 0x000100; ROTF 4 bytes at 0x000100; ROTF 2 bytes at
 * 0x004800.
 * Pin: SWIM uio[4] (P4, pull-up).
 * Results: [0] sync length in cycles, [1] the 4 bytes read back, [2] the 2
 * bytes at 0x4800, [3] NACKs + timeouts, [4] 0x600D0023.
 */

#include "protocol.h"

#define SW    PIN_UIO(4)
#define SLOT  138u                      /* 22 SWIM clocks of 125 ns */
#define LOW1  13u                       /* 2 clocks */
#define LOW0  125u                      /* 20 clocks */
#define SAMPLE PG_US_TO_TICKS(1)

static uint32_t t, errors;

static void tx_bit(int b)
{
    pin_oe_at(SW, 1, t);
    pin_oe_at(SW, 0, t + (b ? LOW1 : LOW0));
    t += SLOT;
}

/* The next falling edge (capture armed), then the line 1 us later */
static int rx_bit(uint32_t *tf)
{
    *tf = capture_wait();
    if (block_timed_out()) { errors++; return 0; }
    wait_until(*tf + SAMPLE);
    return pin_read(SW);
}

/* A host frame: header 0, n payload bits MSB first, parity; then the ACK */
static void frame(uint32_t v, int n)
{
    int par = 0;
    tx_bit(0);
    for (int i = n - 1; i >= 0; i--) {
        int b = (v >> i) & 1;
        par ^= b;
        tx_bit(b);
    }
    tx_bit(par);
    wait_until(t - SLOT + 20);          /* after the parity bit's falling edge */
    capture_arm(SW, EDGE_FALL);
    uint32_t tf;
    if (rx_bit(&tf) != 1) errors++;     /* target ACK */
    t = tf + 2 * SLOT;
}

static void header(uint32_t cmd, uint32_t n, uint32_t addr)
{
    frame(cmd, 3);
    frame(n, 8);
    frame((addr >> 16) & 0xFFu, 8);
    frame((addr >> 8) & 0xFFu, 8);
    frame(addr & 0xFFu, 8);
}

static void wotf(uint32_t addr, const uint8_t *d, uint32_t n)
{
    header(2, n, addr);
    for (uint32_t i = 0; i < n; i++) frame(d[i], 8);
}

static uint32_t rotf(uint32_t addr, uint32_t n)
{
    header(1, n, addr);                 /* capture stays armed after the last ACK */
    uint32_t v = 0, tf = 0;
    for (uint32_t k = 0; k < n; k++) {
        uint32_t b = 0;
        int par = 0;
        if (rx_bit(&tf) != 1) errors++; /* header 1: from the target */
        for (int i = 0; i < 8; i++) {
            int x = rx_bit(&tf);
            b = (b << 1) | (uint32_t)x;
            par ^= x;
        }
        if (rx_bit(&tf) != par) errors++;
        t = tf + SLOT;
        tx_bit(1);                      /* host ACK */
        (void)capture_wait();           /* our own ACK's falling edge */
        v |= b << (8 * k);
    }
    t = tf + 3 * SLOT;
    return v;
}

int main(void)
{
    pin_write(SW, 0);
    pin_input(SW);
    block_timeout(PG_US_TO_TICKS(2000));
    t = now() + 200;

    /* activation: 16 us low, then 4 pulses at 1 kHz and 4 at 2 kHz, each a
     * high half followed by a low half (rising edges a whole period apart) */
    pin_oe_at(SW, 1, t);
    t += PG_US_TO_TICKS(16);
    pin_oe_at(SW, 0, t);
    for (int k = 0; k < 8; k++) {
        uint32_t half = PG_US_TO_TICKS(k < 4 ? 500 : 250);
        pin_oe_at(SW, 1, t + half);
        pin_oe_at(SW, 0, t + 2 * half);
        t += 2 * half;
    }
    timed_flush();
    capture_arm(SW, EDGE_BOTH);         /* the target's synchronization frame */
    uint32_t s0 = capture_wait(), s1 = capture_wait();
    PG_SHARED[0] = s1 - s0;
    if (block_timed_out()) errors++;
    t = now() + 4 * SLOT;

    static const uint8_t csr = 0xA0, data[4] = { 0xDE, 0xAD, 0xBE, 0xEF };
    wotf(0x7F80u, &csr, 1);             /* SWIM_CSR: SAFE_MASK, SWIM_DM */
    frame(0, 3);                        /* SRST */
    wotf(0x000100u, data, 4);
    PG_SHARED[1] = rotf(0x000100u, 4);
    PG_SHARED[2] = rotf(0x004800u, 2);
    timed_flush();
    PG_SHARED[3] = errors;
    PG_SHARED[4] = 0x600D0023u;
    host_irq(1);
    pg_park();
}
