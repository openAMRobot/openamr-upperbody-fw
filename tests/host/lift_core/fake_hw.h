/* SPDX-License-Identifier: MIT */
#ifndef LIFT_FAKE_HW_H
#define LIFT_FAKE_HW_H

/* Scripted implementations of the four lift_hw interfaces for the core tests. */
#include "oamr/lift_core.h"

#include <string.h>

#define FAKE_LOG 64

typedef struct {
    lift_position_sample_t pos;
    lift_supply_sample_t sup;
    lift_end_verdict_t verdict;
    bool conducted;
    unsigned end_starts;
    lift_motor_cmd_t applied;
    unsigned applies;
    bool ever[4]; /* every command that was ever applied */
    char order[FAKE_LOG]; /* p = position read, s = supply read, e = drive started, m = motor applied */
    unsigned n_order;
} fake_hw_t;

static void fake_log(fake_hw_t *f, char c)
{
    if (f->n_order < FAKE_LOG - 1u) {
        f->order[f->n_order++] = c;
        f->order[f->n_order] = '\0';
    }
}

static void fake_pos_read(void *ctx, lift_position_sample_t *out)
{
    fake_hw_t *f = ctx;
    fake_log(f, 'p');
    *out = f->pos;
}

static void fake_sup_read(void *ctx, lift_supply_sample_t *out)
{
    fake_hw_t *f = ctx;
    fake_log(f, 's');
    *out = f->sup;
}

static void fake_motor_apply(void *ctx, lift_motor_cmd_t cmd)
{
    fake_hw_t *f = ctx;
    fake_log(f, 'm');
    f->applied = cmd;
    f->applies++;
    f->ever[cmd] = true;
}

static void fake_end_start(void *ctx, uint32_t now_ms)
{
    fake_hw_t *f = ctx;
    (void)now_ms;
    fake_log(f, 'e');
    f->end_starts++;
}

static lift_end_verdict_t fake_end_update(void *ctx, const lift_end_stop_in_t *in)
{
    fake_hw_t *f = ctx;
    (void)in;
    return f->verdict;
}

static bool fake_end_conducted(void *ctx)
{
    const fake_hw_t *f = ctx;
    return f->conducted;
}

static const lift_position_ops_t fake_pos_ops = {fake_pos_read};
static const lift_supply_ops_t fake_sup_ops = {fake_sup_read};
static const lift_motor_ops_t fake_motor_ops = {fake_motor_apply};
static const lift_end_stop_ops_t fake_end_ops = {fake_end_start, fake_end_update, fake_end_conducted};

static inline lift_hw_t fake_hw_bind(fake_hw_t *f)
{
    lift_hw_t hw;

    (void)memset(f, 0, sizeof(*f));
    f->pos.valid = true;
    f->sup.vs_valid = true;
    f->sup.vs_mv = 24000u;
    f->sup.current_valid = true;
    f->conducted = true;
    hw.motor.ops = &fake_motor_ops;
    hw.motor.ctx = f;
    hw.position.ops = &fake_pos_ops;
    hw.position.ctx = f;
    hw.supply.ops = &fake_sup_ops;
    hw.supply.ctx = f;
    hw.end_stop.ops = &fake_end_ops;
    hw.end_stop.ctx = f;
    return hw;
}

#endif
