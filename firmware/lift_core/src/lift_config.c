/* SPDX-License-Identifier: MIT */
#include "oamr/lift_config.h"

#include <stddef.h>

bool lift_config_valid(const lift_config_t *c)
{
    uint32_t i;

    if (c == NULL || c->stroke_um <= 2u * c->end_margin_um || c->nm_per_count == 0u || c->stop_tol_um == 0u ||
        c->backoff_um == 0u || c->speed_min_um_s == 0u || c->standstill_ms == 0u ||
        c->stop_timeout_ms <= c->standstill_ms || c->keepalive_ms == 0u || c->wrong_dir_counts == 0u ||
        c->duty_on_max_ms == 0u || c->duty_on_max_ms > LIFT_DUTY_ON_LIMIT_MS || c->duty_off_min_ms < LIFT_DUTY_OFF_LIMIT_MS) {
        return false;
    }
    for (i = 0u; i < LIFT_STOP_COUNT; ++i) {
        if (c->stop_um[i] < c->end_margin_um || c->stop_um[i] > c->stroke_um - c->end_margin_um) {
            return false;
        }
        if (i > 0u && c->stop_um[i] <= c->stop_um[i - 1u]) {
            return false;
        }
    }
    return true;
}
