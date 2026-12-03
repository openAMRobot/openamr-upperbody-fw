/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Head light and Getac enable. Not safety functions (see the header).
 */
#include "ctl017/aux_outputs.h"

#include <string.h>

static void defaults(ctl017_aux_out_t *o)
{
    o->light_on = false;
    o->light_duty_permille = 0;
    o->getac_on = true;
}

void ctl017_aux_outputs_init(ctl017_aux_outputs_t *o)
{
    memset(o, 0, sizeof(*o));
    defaults(&o->out);
}

void ctl017_aux_outputs_step(ctl017_aux_outputs_t *o, const ctl017_aux_cmd_rx_t *req, bool link_ok)
{
    if (!link_ok) {
        if (o->link_ok) {
            o->link_losses++;
        }
        o->link_ok = false;
        o->need_fresh = true;
        if (req != NULL) {
            o->seen_rx_count = req->rx_count;
        }
        defaults(&o->out);
        return;
    }
    o->link_ok = true;
    if (req == NULL || !req->valid) {
        defaults(&o->out);
        return;
    }
    if (o->need_fresh) {
        if (req->rx_count == o->seen_rx_count) {
            defaults(&o->out);
            return;
        }
        o->need_fresh = false;
    }
    o->seen_rx_count = req->rx_count;
    /* Values are range-checked by the application layer; check again so
     * this module never drives an out-of-range duty. */
    uint8_t dim = (req->head_light_dim_pct <= 100u) ? req->head_light_dim_pct : 0u;
    o->out.light_on = req->head_light_on == 1u && dim > 0u;
    o->out.light_duty_permille = o->out.light_on ? (uint16_t)(dim * 10u) : 0u;
    o->out.getac_on = req->getac_enable != 0u;
}

const ctl017_aux_out_t *ctl017_aux_outputs_get(const ctl017_aux_outputs_t *o)
{
    return &o->out;
}

uint8_t ctl017_aux_outputs_flags(const ctl017_aux_outputs_t *o)
{
    uint8_t f = 0;
    if (o->out.light_on) {
        f |= CTL017_AUX_LIGHT_ON;
    }
    if (o->out.getac_on) {
        f |= CTL017_AUX_GETAC_EN;
    }
    return f;
}
