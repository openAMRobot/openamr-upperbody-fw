/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 * See sim_plant.h. Test values only.
 */
#include "sim_plant.h"

#include <string.h>

void sim_plant_init(sim_plant_t *p, int64_t start_pos_nm)
{
    memset(p, 0, sizeof(*p));
    p->travel_nm = 360000000;  /* test value: 5 mm + 350 mm + 5 mm */
    p->under_nm = 2000000;
    p->over_nm = 2000000;
    p->speed_um_s = 100000;    /* test value, chosen to keep the vcan run short */
    p->um_per_count = 200;
    p->running_mv = 2000;
    p->pos_nm = start_pos_nm;
    p->motor_power = true;
}

void sim_plant_step(sim_plant_t *p, const ctl017_ifx007t_pins_t *pins)
{
    uint16_t duty = (uint16_t)(pins->in_u_permille + pins->in_v_permille);
    p->driving = pins->inh_u && pins->inh_v && duty != 0u && p->motor_power;
    if (!p->driving) {
        return; /* no coasting: the model stops at once (test simplification) */
    }
    int64_t v = (int64_t)p->speed_um_s * duty / 1000; /* um/s == nm/ms */
    p->pos_nm += pins->in_u_permille != 0u ? v : -v;
    if (p->pos_nm < -p->under_nm) {
        p->pos_nm = -p->under_nm;
    }
    if (p->pos_nm > p->travel_nm + p->over_nm) {
        p->pos_nm = p->travel_nm + p->over_nm;
    }
    p->drive_ms++;
}

void sim_plant_inputs(const sim_plant_t *p, ctl017_board_inputs_t *in)
{
    int64_t um = p->pos_nm / 1000;
    int64_t c = um >= 0 ? um / p->um_per_count : -((-um + p->um_per_count - 1) / p->um_per_count);
    in->hall_counter = (uint32_t)(int32_t)c;
    in->lower_limit_raw = p->force_lower || p->pos_nm <= 0;
    in->upper_limit_raw = p->force_upper || p->pos_nm >= p->travel_nm;
    in->motor_sense_known = true;
    in->motor_sense_ok = p->motor_power;
    in->isense_valid = true;
    in->isense_saturated = false;
    in->isense_mv = p->driving ? p->running_mv : 0u;
}
