/* SPDX-License-Identifier: MIT */
#include "oamr/hall2.h"

void hall2_init(hall2_t *h, const hall2_config_t *cfg)
{
    h->cfg = *cfg;
    h->started = false;
    h->last = 0u;
    h->count = 0;
}

static void hall2_read(void *ctx, lift_position_sample_t *out)
{
    hall2_t *h = ctx;
    const uint16_t raw = h->cfg.read_counter(h->cfg.ctx);
    const bool supply = h->cfg.supply_ok(h->cfg.ctx);
    int32_t step;

    if (!h->started) {
        h->last = raw;
        h->started = true;
    }
    step = (int32_t)(int16_t)(uint16_t)(raw - h->last);
    h->last = raw;
    out->valid = supply && step <= (int32_t)h->cfg.max_step && step >= -(int32_t)h->cfg.max_step;
    if (out->valid) {
        h->count += h->cfg.up_sign < 0 ? -step : step;
    }
    out->count = h->count;
}

const lift_position_ops_t hall2_ops = {hall2_read};
