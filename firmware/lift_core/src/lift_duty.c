/* SPDX-License-Identifier: MIT */
#include "oamr/lift_duty.h"

void lift_duty_init(lift_duty_t *d, uint32_t on_max_ms, uint32_t off_min_ms)
{
    d->on_max_ms = on_max_ms;
    d->off_min_ms = off_min_ms;
    d->used_ms = on_max_ms;
    d->last_on_ms = 0u;
    d->last_ms = 0u;
    d->started = false;
}

void lift_duty_account(lift_duty_t *d, uint32_t now_ms, bool energized)
{
    uint32_t dt;

    if (!d->started) {
        d->started = true;
        d->last_on_ms = now_ms;
        d->last_ms = now_ms;
        return;
    }
    dt = now_ms - d->last_ms;
    d->last_ms = now_ms;
    if (energized) {
        d->used_ms = (d->used_ms > UINT32_MAX - dt) ? UINT32_MAX : d->used_ms + dt;
        d->last_on_ms = now_ms;
    } else if (now_ms - d->last_on_ms >= d->off_min_ms) {
        d->used_ms = 0u;
    }
}

bool lift_duty_allows(const lift_duty_t *d, uint32_t reserve_ms)
{
    return d->started && d->used_ms < d->on_max_ms && reserve_ms <= d->on_max_ms - d->used_ms;
}

bool lift_duty_exhausted(const lift_duty_t *d)
{
    return d->used_ms >= d->on_max_ms;
}
