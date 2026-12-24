/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_DUTY_H
#define OAMR_LIFT_DUTY_H

/*
 * Motor duty: at most on_max_ms of energized time (driving or braking) per cycle, and a new cycle
 * only after off_min_ms without any energized time. With 60 s / 540 s this keeps every 600 s window
 * at or below 60 s energized. The history is not kept over a reset: a start is treated as if the
 * budget had just been used up, so the first run after a reset waits the full rest. The rest is timed
 * from the first lift_duty_account() call: init takes no time, so the origin is always the clock
 * that the steps use.
 */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t on_max_ms;
    uint32_t off_min_ms;
    uint32_t used_ms;
    uint32_t last_on_ms;
    uint32_t last_ms;
    bool started;
} lift_duty_t;

void lift_duty_init(lift_duty_t *d, uint32_t on_max_ms, uint32_t off_min_ms);

/* Account the time since the last call; energized is the output that was applied over it. */
void lift_duty_account(lift_duty_t *d, uint32_t now_ms, bool energized);

/* A run that can stay energized for up to reserve_ms may start now. */
bool lift_duty_allows(const lift_duty_t *d, uint32_t reserve_ms);

/* The budget of the cycle is used up: the motor must not stay energized. */
bool lift_duty_exhausted(const lift_duty_t *d);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_DUTY_H */
