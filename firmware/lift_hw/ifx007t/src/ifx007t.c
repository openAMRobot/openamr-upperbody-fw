/* SPDX-License-Identifier: MIT */
#include "oamr/ifx007t.h"

#include <stddef.h>

ifx007t_pins_t ifx007t_pins(lift_motor_cmd_t cmd)
{
    ifx007t_pins_t p = {false, false, false, false, false, false};

    switch (cmd) {
    case LIFT_MOTOR_UP:
        p.inh_u = p.inh_v = true;
        p.in_u = true;
        break;
    case LIFT_MOTOR_DOWN:
        p.inh_u = p.inh_v = true;
        p.in_v = true;
        break;
    case LIFT_MOTOR_BRAKE:
        p.inh_u = p.inh_v = true;
        break;
    case LIFT_MOTOR_OFF:
    default:
        break;
    }
    return p;
}

void ifx007t_motor_init(ifx007t_motor_t *m, const ifx007t_port_t *port)
{
    m->port = *port;
    m->last = LIFT_MOTOR_OFF;
    m->written = false;
}

static void motor_apply(void *ctx, lift_motor_cmd_t cmd)
{
    ifx007t_motor_t *m = ctx;
    const ifx007t_pins_t p = ifx007t_pins(cmd);

    if (m->written && cmd == m->last) {
        return;
    }
    m->port.write_inh(m->port.ctx, false, false, false);
    m->port.write_in(m->port.ctx, p.in_u, p.in_v, p.in_w);
    if (p.inh_u || p.inh_v || p.inh_w) {
        m->port.write_inh(m->port.ctx, p.inh_u, p.inh_v, p.inh_w);
    }
    m->last = cmd;
    m->written = true;
}

const lift_motor_ops_t ifx007t_motor_ops = {motor_apply};

void ifx007t_sense_init(ifx007t_sense_t *s, const ifx007t_sense_config_t *cfg)
{
    s->cfg = *cfg;
}

static uint32_t raw_to_mv(const ifx007t_sense_config_t *c, uint16_t raw)
{
    return (uint32_t)(((uint64_t)raw * c->adc_ref_mv) / c->adc_max);
}

static void sense_read(void *ctx, lift_supply_sample_t *out)
{
    const ifx007t_sense_t *s = ctx;
    const ifx007t_sense_config_t *c = &s->cfg;
    uint16_t vs_raw = 0u;
    uint16_t is_raw = 0u;
    uint32_t is_mv;

    out->vs_valid = false;
    out->vs_mv = 0u;
    out->current_valid = false;
    out->current_ma = 0u;
    out->drive_fault = false;
    if (c->adc_max == 0u || c->vs_ratio_ppm == 0u || c->is_ohm == 0u || !c->read_raw(c->ctx, &vs_raw, &is_raw)) {
        return;
    }
    out->vs_valid = vs_raw < c->adc_max;
    out->vs_mv = (uint32_t)(((uint64_t)raw_to_mv(c, vs_raw) * 1000000u) / c->vs_ratio_ppm);
    is_mv = raw_to_mv(c, is_raw);
    out->current_valid = true;
    out->current_ma = (uint32_t)(((uint64_t)is_mv * c->k_ilis) / c->is_ohm);
    out->drive_fault = is_mv >= c->is_fault_mv || is_raw >= c->adc_max;
}

const lift_supply_ops_t ifx007t_sense_ops = {sense_read};
