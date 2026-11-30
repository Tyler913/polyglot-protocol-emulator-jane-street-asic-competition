/*
 * Copyright (c) 2026 Tyler Hong
 * SPDX-License-Identifier: Apache-2.0
 *
 * microwire: a Microwire controller for a 93C46 EEPROM in x16 organisation
 * (held-out protocol #15, drawn after the RTL freeze). The 93C46 latches DI
 * on the rising SK edge and changes DO after it, so DO is read just before
 * the falling edge. Every CS, SK and DI edge is a timed-GPIO event placed on
 * a fixed bit grid (DI at the bit start, SK high from 1/4 to 3/4 of the
 * bit); C reads DO with the GPIO input 500 ns after SK rises (DO changes
 * tPD <= 400 ns after the rising edge and holds until the next one), which
 * leaves the CPU time to queue the next bit's edges. Changes due in the same
 * cycle go into one timed-GPIO event.
 *
 * Sequence: EWEN; WRITE 5 = 0xBEEF and WRITE 6 = 0x1234, each followed by a
 * ready poll (CS high, DO goes from busy 0 to ready 1); READ 5 continued as a
 * sequential read of 6; ERASE 6, poll; READ 6; EWDS; WRITE 7 (ignored: write
 * disabled); READ 7.
 *
 * Pins: CS uo[4] (P12), SK uo[2] (P10), DI uo[3] (P11), DO ui[1] (P17).
 * Host parameter: [0] bit period in cycles (0 = 200, 250 kbit/s).
 * Results: [1] word 5, [2] word 6, [3] word 6 after the erase, [4] word 7
 * before, [5] after the disabled write, [6] busy polls seen, [7] 0x600D0015.
 */

#include "protocol.h"

#define CS PIN_UO(4)
#define SK PIN_UO(2)
#define DI PIN_UO(3)
#define DO PIN_UI(1)

static uint32_t bit_t, t;       /* bit period, next bit start */

/* Clock n bits of out (MSB first) on DI; return the n bits read on DO. */
static uint32_t xfer(uint32_t out, int n)
{
    uint32_t in = 0, q = bit_t / 4;
    for (int i = n - 1; i >= 0; i--) {
        pin_out_at(DI, (out >> i) & 1u, t);
        pin_out_at(SK, 1, t + q);
        pin_out_at(SK, 0, t + 3 * q);
        wait_until(t + q + PG_NS_TO_TICKS(500)); /* DO is valid tPD <= 400 ns after the rise */
        in = (in << 1) | (uint32_t)pin_read(DO);
        t += bit_t;
    }
    return in;
}

static void select(void)   { pin_out_at(CS, 1, t); t += bit_t / 2; }
/* CS and DI fall together: one event (the queue applies one event per cycle) */
static void deselect(void) { pins_out_at((1u << CS) | (1u << DI), 0, t); t += bit_t; }   /* then tCSL */

/* start bit, 2-bit opcode, 6-bit address */
static uint32_t instr(uint32_t op, uint32_t addr, uint32_t data, int ndata)
{
    select();
    xfer(0x100u | (op << 6) | (addr & 63u), 9);
    uint32_t r = ndata ? xfer(data, ndata) : 0;
    deselect();
    return r;
}

static uint32_t polls;
static void wait_ready(void)
{
    select();
    t += bit_t;
    for (;;) {                                  /* status check: no clock, DO = ready */
        wait_until(t);
        if (pin_read(DO)) break;
        polls++;
        t = now() + bit_t;
    }
    t = now() + bit_t;
    deselect();
}

int main(void)
{
    bit_t = PG_SHARED[0] ? PG_SHARED[0] : 200u;
    pin_write(CS, 0);
    pin_write(SK, 0);
    pin_write(DI, 0);
    t = now() + 200;

    instr(0, 0x30, 0, 0);                       /* EWEN */
    instr(1, 5, 0xBEEF, 16);                    /* WRITE 5 */
    wait_ready();
    instr(1, 6, 0x1234, 16);                    /* WRITE 6 */
    wait_ready();
    uint32_t w56 = instr(2, 5, 0, 32);          /* READ 5, then 6 (sequential) */
    instr(3, 6, 0, 0);                          /* ERASE 6 */
    wait_ready();
    uint32_t w6 = instr(2, 6, 0, 16);
    uint32_t w7a = instr(2, 7, 0, 16);
    instr(0, 0x00, 0, 0);                       /* EWDS */
    instr(1, 7, 0x5555, 16);                    /* WRITE 7: write disabled, ignored */
    wait_ready();
    uint32_t w7b = instr(2, 7, 0, 16);
    timed_flush();

    PG_SHARED[1] = w56 >> 16;
    PG_SHARED[2] = w56 & 0xFFFFu;
    PG_SHARED[3] = w6;
    PG_SHARED[4] = w7a;
    PG_SHARED[5] = w7b;
    PG_SHARED[6] = polls;
    PG_SHARED[7] = timed_late() ? 0xBAD00015u : 0x600D0015u;
    host_irq(1);
    pg_park();
}
