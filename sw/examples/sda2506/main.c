/*
 * Copyright (c) 2026 Tyler Hong
 * SPDX-License-Identifier: Apache-2.0
 *
 * sda2506: controller for a Siemens SDA 2506-5 serial EEPROM (128 x 8, held-
 * out protocol #18, drawn after the RTL freeze), from the Siemens data sheet.
 * Three lines: clock F, chip enable CE, and D (open drain, both directions).
 * With CE high the control word is clocked in LSB first (data D0..D7 for a
 * write, address A0..A6, control bit CB), each bit taken at the falling F
 * edge. CE falling then starts a readout (CB = 0) or, with a start pulse on
 * F, an erase (D = 1) or a write (D = 0) that runs until CE rises (>= 10 ms).
 * All edges are timed-GPIO events: F high 5 us, low 10 us; D changes 5 us
 * after a falling edge; read data is sampled 8 us after each falling edge.
 *
 * Sequence: erase+write 0x5A at 5, erase+write 0xC3 at 127, read 5, 127 and
 * 0, erase 0, read 0.
 * Pins: F uo[2] (P10), CE uo[3] (P11), D uio[4] (P4, with a pull-up).
 * Results: [0] word 5, [1] word 127, [2] word 0 before, [3] after the erase,
 * [4] 0x600D0018.
 */

#include "protocol.h"

#define F   PIN_UO(2)
#define CE  PIN_UO(3)
#define D   PIN_UIO(4)
#define US(x) PG_US_TO_TICKS(x)

static uint32_t t;

static void d_out(int v, uint32_t when) { pin_oe_at(D, !v, when); }   /* open drain */

static void pulse(void)                 /* F high 5 us at t, then low 10 us */
{
    pin_out_at(F, 1, t);
    pin_out_at(F, 0, t + US(5));
    t += US(15);
}

/* Clock in n bits of w, LSB first, with CE high */
static void control(uint32_t w, int n)
{
    pin_out_at(CE, 1, t);
    t += US(6);
    for (int i = 0; i < n; i++) {
        d_out((w >> i) & 1u, t);        /* 5 us after the previous falling edge */
        t += US(5);
        pulse();                        /* the bit is taken at the falling edge */
        t -= US(5);
    }
    t += US(5);
}

static uint8_t readout(uint32_t addr)
{
    control(addr & 0x7Fu, 8);           /* A0..A6, CB = 0 */
    d_out(1, t);                        /* release D */
    pin_out_at(CE, 0, t + US(3));
    t += US(9);
    uint32_t v = 0;
    for (int k = 0; k < 9; k++) {       /* load + 8 bits, the 9th pulse samples D7 */
        uint32_t fall = t + US(5);
        pulse();
        if (k < 8) {
            wait_until(fall + US(8));   /* tDD <= 2.5 us after the falling edge */
            v |= (uint32_t)pin_read(D) << k;
        }
    }
    pin_out_at(CE, 1, t);
    t += US(6);
    return (uint8_t)v;
}

/* CE falls with D = level (1 erase, 0 write), start pulse, >= 10 ms, CE rises */
static void program(int level)
{
    d_out(level, t);
    pin_out_at(CE, 0, t + US(3));
    t += US(9);
    pulse();
    timed_flush();
    t = now() + US(11000);              /* tER, tWR: 10 ms min */
    pin_out_at(CE, 1, t);
    t += US(6);
    d_out(1, t);
    t += US(6);
}

static void erase_write(uint32_t addr, uint8_t data)
{
    control((uint32_t)data | ((addr & 0x7Fu) << 8) | (1u << 15), 16);
    program(1);                         /* erase: the word becomes FF */
    program(0);                         /* write: zeros from the shift register */
}

int main(void)
{
    pin_write(F, 0);
    pin_write(CE, 0);
    pin_write(D, 0);                    /* D is driven only low (OE) */
    pin_input(D);                       /* released: the pull-up holds D high */
    t = now() + US(20);

    erase_write(5, 0x5A);
    erase_write(127, 0xC3);
    PG_SHARED[0] = readout(5);
    PG_SHARED[1] = readout(127);
    PG_SHARED[2] = readout(0);
    control(0u | (1u << 7), 8);         /* erase only: A = 0, CB = 1 */
    program(1);
    PG_SHARED[3] = readout(0);
    timed_flush();
    PG_SHARED[4] = timed_late() ? 0xBAD00018u : 0x600D0018u;
    host_irq(1);
    pg_park();
}
