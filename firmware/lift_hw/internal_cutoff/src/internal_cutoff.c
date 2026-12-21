/* SPDX-License-Identifier: MIT */
#include "oamr/internal_cutoff.h"

bool internal_cutoff_init(internal_cutoff_t *ic, const internal_cutoff_config_t *cfg)
{
    ic->cfg = *cfg;
    ic->low = false;
    ic->high = false;
    ic->low_since_ms = 0u;
    ic->high_since_ms = 0u;
    return cfg->silence_ms > 0u && cfg->jam_ms > 0u && cfg->cutoff_ma < cfg->jam_ma;
}

static void ic_start(void *ctx, uint32_t now_ms)
{
    internal_cutoff_t *ic = ctx;

    (void)now_ms;
    ic->low = false;
    ic->high = false;
}

static lift_end_verdict_t ic_update(void *ctx, const lift_end_stop_in_t *in)
{
    internal_cutoff_t *ic = ctx;
    const internal_cutoff_config_t *c = &ic->cfg;

    if (!in->current_valid) {
        ic->low = false;
        ic->high = false;
        return LIFT_END_NONE;
    }
    if (in->current_ma >= c->jam_ma) {
        if (!ic->high) {
            ic->high = true;
            ic->high_since_ms = in->now_ms;
        }
    } else {
        ic->high = false;
    }
    if (in->current_ma <= c->cutoff_ma) {
        if (!ic->low) {
            ic->low = true;
            ic->low_since_ms = in->now_ms;
        }
    } else {
        ic->low = false;
    }

    if (ic->high && in->now_ms - ic->high_since_ms >= c->jam_ms) {
        return LIFT_END_OVERCURRENT;
    }
    if (in->silent_ms < c->silence_ms) {
        return LIFT_END_NONE;
    }
    if (ic->low && in->now_ms - ic->low_since_ms >= c->silence_ms) {
        return LIFT_END_REACHED;
    }
    if (ic->low) {
        return LIFT_END_NONE; /* the current has only just fallen: wait for the full window */
    }
    return LIFT_END_STALL;
}

const lift_end_stop_ops_t internal_cutoff_ops = {ic_start, ic_update};
