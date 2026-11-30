/*
 * Copyright (c) 2026 Tyler Hong
 * SPDX-License-Identifier: Apache-2.0
 *
 * iec: a Commodore serial bus (IEC) controller, the computer's side of a
 * disk drive (held-out protocol #10, drawn after the RTL freeze), after Jim
 * Butterfield's "How the VIC/64 Serial Bus Works" (Compute!, July 1985).
 * ATN, CLK and DATA are open-collector lines ("true" = low), driven here by
 * switching the uio output enables (GPIO_OUT stays 0). Bytes go LSB first;
 * each bit is set while CLK is true, then CLK is released for 70 us. The
 * last byte of a transfer is marked by EOI: the talker waits more than
 * 200 us and the listener acknowledges with a 60+ us DATA pulse.
 *
 * Sequence with drive 8: LISTEN, OPEN 2, name "DATA", UNLISTEN; LISTEN,
 * SECOND 2, "HELLO", UNLISTEN; TALK, SECOND 2, turnaround, read until EOI,
 * UNTALK; LISTEN, CLOSE 2, UNLISTEN.
 * Pins: DATA uio[0] (P0), CLK uio[1] (P1), ATN uio[2] (P2), all pulled up.
 * Results: [0..1] bytes read back, [2] their count, [3] 1 if the last one
 * came with EOI, [4] timeouts, [5] 0x600D0010.
 */

#include "protocol.h"

#define DATA PIN_UIO(0)
#define CLK  PIN_UIO(1)
#define ATN  PIN_UIO(2)
#define US(x) PG_US_TO_TICKS(x)

static uint32_t timeouts;

static void tru(int p) { pin_output(p); }     /* pull low: "true" */
static void rel(int p) { pin_input(p); }      /* release: pull-up makes it high */

static int wait_level(int p, int v, uint32_t us)
{
    uint32_t t0 = now();
    while (pin_read(p) != v)
        if (now() - t0 > US(us)) { timeouts++; return -1; }
    return 0;
}

static void talk(uint8_t b, int eoi)          /* we are the talker, CLK true */
{
    delay_ticks(US(100));                     /* Tbb: between bytes */
    rel(CLK);                                 /* ready to send */
    wait_level(DATA, 1, 100000);              /* all listeners ready for data */
    if (eoi) {                                /* wait > 200 us: EOI, the listener answers */
        wait_level(DATA, 0, 1000);
        wait_level(DATA, 1, 1000);
        delay_ticks(US(30));
    } else {
        delay_ticks(US(40));                  /* Tne < 200 us */
    }
    tru(CLK);
    for (int i = 0; i < 8; i++) {
        if ((b >> i) & 1) rel(DATA); else tru(DATA);
        delay_ticks(US(70));                  /* Ts */
        rel(CLK);
        delay_ticks(US(70));                  /* Tv */
        tru(CLK);
    }
    rel(DATA);
    wait_level(DATA, 0, 1000);                /* frame handshake */
}

static int listen(uint8_t *b)                 /* we are the listener, DATA true */
{
    int eoi = 0;
    if (wait_level(CLK, 1, 100000)) return -1;   /* talker ready to send */
    delay_ticks(US(40));
    rel(DATA);                                /* ready for data */
    uint32_t t0 = now();
    while (pin_read(CLK))
        if (now() - t0 > US(250)) {           /* EOI: acknowledge it */
            tru(DATA);
            delay_ticks(US(80));
            rel(DATA);
            eoi = 1;
            wait_level(CLK, 0, 100000);
            break;
        }
    uint32_t v = 0;
    for (int i = 0; i < 8; i++) {
        wait_level(CLK, 1, 10000);
        v |= (uint32_t)pin_read(DATA) << i;
        wait_level(CLK, 0, 10000);
    }
    delay_ticks(US(30));
    tru(DATA);                                /* frame handshake */
    *b = (uint8_t)v;
    return eoi;
}

static void atn(const uint8_t *cmd, int n)    /* commands under ATN */
{
    tru(ATN);
    tru(CLK);
    rel(DATA);
    wait_level(DATA, 0, 1000);                /* a device is present */
    for (int i = 0; i < n; i++) talk(cmd[i], 0);
    delay_ticks(US(20));                      /* Tr */
}

static void send(const char *s, int n)
{
    for (int i = 0; i < n; i++) talk((uint8_t)s[i], i == n - 1);
}

static void idle(void) { rel(ATN); rel(CLK); rel(DATA); delay_ticks(US(200)); }

int main(void)
{
    pin_write(DATA, 0); pin_write(CLK, 0); pin_write(ATN, 0);
    rel(DATA); rel(CLK); rel(ATN);
    delay_ticks(US(100));

    static const uint8_t open2[2] = { 0x28, 0xF2 }, second2[2] = { 0x28, 0x62 };
    static const uint8_t talk2[2] = { 0x48, 0x62 }, close2[3] = { 0x28, 0xE2, 0x3F };
    static const uint8_t unlisten = 0x3F, untalk = 0x5F;

    atn(open2, 2); rel(ATN);                  /* LISTEN 8, OPEN 2: we stay the talker */
    send("DATA", 4);
    atn(&unlisten, 1); idle();

    atn(second2, 2); rel(ATN);                /* LISTEN 8, SECOND 2 */
    send("HELLO", 5);
    atn(&unlisten, 1); idle();

    atn(talk2, 2);                            /* TALK 8, SECOND 2, then turnaround */
    tru(DATA);
    rel(ATN);
    rel(CLK);
    wait_level(CLK, 0, 1000);                 /* the drive takes the clock */
    uint8_t buf[8];
    int n = 0, eoi = 0;
    while (n < 8 && !eoi) {
        int r = listen(&buf[n]);
        if (r < 0) break;
        eoi = r;
        n++;
    }
    atn(&untalk, 1); idle();

    atn(close2, 3); idle();                   /* LISTEN 8, CLOSE 2, UNLISTEN */

    uint32_t w0 = 0, w1 = 0;
    for (int i = 0; i < n; i++) {
        if (i < 4) w0 |= (uint32_t)buf[i] << (8 * i);
        else w1 |= (uint32_t)buf[i] << (8 * (i - 4));
    }
    PG_SHARED[0] = w0;
    PG_SHARED[1] = w1;
    PG_SHARED[2] = (uint32_t)n;
    PG_SHARED[3] = (uint32_t)eoi;
    PG_SHARED[4] = timeouts;
    PG_SHARED[5] = 0x600D0010u;
    host_irq(1);
    pg_park();
}
