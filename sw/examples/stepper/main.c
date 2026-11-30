/*
 * Copyright (c) 2026 Tyler Hong
 * SPDX-License-Identifier: Apache-2.0
 *
 * stepper: a step/dir stepper motor controller (held-out protocol #22, drawn
 * after the RTL freeze). Each move ramps the step period linearly from P0
 * down to PMIN cycles and back up (a trapezoidal speed profile); every edge
 * is scheduled on the timed GPIO, so the step times are exact to the cycle
 * whatever the C code is doing. DIR changes 1 us before the first step of a
 * move (A4988: 200 ns setup), STEP pulses are 2 us high (1 us minimum).
 *
 * Pins: STEP uo[2] (P10), DIR uo[3] (P11), to a step/dir driver.
 * Host parameters (PG_SHARED): [0] steps forward (0 = 40), [1] steps back
 * (0 = 25), [2] P0 (0 = 2500 cycles, 50 us), [3] PMIN (0 = 500, 10 us),
 * [4] period change per step (0 = 100 cycles).
 * Results: [5] position counted by the firmware, [6] 0x600D0016 when done.
 */

#include "protocol.h"

#define STEP PIN_UO(2)
#define DIR  PIN_UO(3)
#define HIGH PG_US_TO_TICKS(2)

static uint32_t p0, pmin, dp;
static int32_t pos;

/* Period before step k+1 of an n-step move: ramp up, cruise, ramp down. */
static uint32_t period(uint32_t k, uint32_t n)
{
    uint32_t r = k < n - 1 - k ? k : n - 1 - k;   /* steps from the nearer end */
    uint32_t cut = r * dp;
    return (cut >= p0 - pmin) ? pmin : p0 - cut;
}

static uint32_t move(uint32_t t, uint32_t n, int forward)
{
    pin_out_at(DIR, forward, t);                  /* DIR first ... */
    t += PG_US_TO_TICKS(1);                       /* ... 1 us before the first step */
    for (uint32_t k = 0; k < n; k++) {
        pin_out_at(STEP, 1, t);
        pin_out_at(STEP, 0, t + HIGH);
        pos += forward ? 1 : -1;
        if (k + 1 < n) t += period(k, n);
    }
    return t + HIGH;
}

int main(void)
{
    uint32_t fwd = PG_SHARED[0] ? PG_SHARED[0] : 40u;
    uint32_t back = PG_SHARED[1] ? PG_SHARED[1] : 25u;
    p0 = PG_SHARED[2] ? PG_SHARED[2] : 2500u;
    pmin = PG_SHARED[3] ? PG_SHARED[3] : 500u;
    dp = PG_SHARED[4] ? PG_SHARED[4] : 100u;

    pin_write(STEP, 0);
    pin_write(DIR, 0);
    uint32_t t = now() + PG_US_TO_TICKS(20);
    t = move(t, fwd, 1);
    t = move(t + PG_US_TO_TICKS(100), back, 0);   /* pause 100 us, then back */
    timed_flush();
    PG_SHARED[5] = (uint32_t)pos;
    PG_SHARED[6] = timed_late() ? 0xBAD00016u : 0x600D0016u;
    host_irq(1);
    pg_park();
}
