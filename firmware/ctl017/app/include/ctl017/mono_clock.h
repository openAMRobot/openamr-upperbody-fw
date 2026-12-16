/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * One monotonic 64-bit millisecond clock for the CTL-017 node. Portable.
 *
 * The board port keeps its 32-bit millisecond tick (HAL_GetTick on the
 * G474). The node extends it once, here, to 64 bits; every elapsed-time
 * check of the motion core and the permit transport uses the result.
 * There is no second clock.
 *
 * A step of the 32-bit tick larger than half its range is not taken as a
 * forward step: it is time going backwards. The extended value then does
 * not move, `backwards` is set for that update and the 32-bit base is
 * re-synchronised to the new tick, so later ticks advance again from the
 * held value. Callers treat that update as stale: the permit is withdrawn
 * and an active run stops with F07 (docs/safety/lift-motion.md, section 7).
 */
#ifndef CTL017_MONO_CLOCK_H
#define CTL017_MONO_CLOCK_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool started;
    bool backwards;   /* the last update saw time going backwards */
    uint32_t last;
    uint64_t now;
} ctl017_clock_t;

static inline uint64_t ctl017_clock_update(ctl017_clock_t *c, uint32_t tick)
{
    if (!c->started) {
        c->started = true;
        c->backwards = false;
        c->last = tick;
        c->now = tick;
        return c->now;
    }
    uint32_t d = tick - c->last;
    if (d > 0x80000000u) {
        c->backwards = true;
        c->last = tick; /* resync; time never goes back */
        return c->now;
    }
    c->backwards = false;
    c->last = tick;
    c->now += d;
    return c->now;
}

/* True if at least lim_ms passed since then. A `then` in the future (time
 * went backwards relative to it) also counts as expired. */
static inline bool ctl017_expired(uint64_t now, uint64_t then, uint32_t lim_ms)
{
    return now < then || (now - then) >= (uint64_t)lim_ms;
}

#endif /* CTL017_MONO_CLOCK_H */
