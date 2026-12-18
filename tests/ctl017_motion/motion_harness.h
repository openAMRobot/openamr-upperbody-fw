/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Host harness for the lift motion core: deterministic virtual time, a
 * simple column plant and a stand-in for the monitor's reference rules.
 * TEST VALUES ONLY. Every parameter below is a synthetic test value, not a
 * DOLD or IFX007T value (TODO(Evans) for the deploy profile).
 */
#ifndef CTL017_MOTION_HARNESS_H
#define CTL017_MOTION_HARNESS_H

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include "ctl017/ifx007t_drive.h"
#include "ctl017/lift_motion_core.h"
#include "ctl017/mono_clock.h"
#include "test_util.h"

/* Plant: 0.1 mm per Hall count, 50 mm/s at duty 1000, lower switch at
 * <= 0 um, upper switch at >= 360 mm, mechanical ends 2 mm beyond. */
#define H_UM_PER_COUNT 100
#define H_SWITCH_UM 360000
#define H_SPEED_UM_PER_MS_AT_FULL 50

typedef struct {
    ctl017_motion_core_t core;
    ctl017_motion_ops_t ops;
    ctl017_lift_params_t p;
    ctl017_monitor_view_t v;
    ctl017_iface_rx_t rx;
    ctl017_motion_in_t in;
    ctl017_motion_out_t out;
    ctl017_permit_view_t permit;
    bool link_ok;
    bool overrun;
    bool clock_backwards;
    bool keepalive_on;
    uint64_t now;
    int64_t pos_nm;           /* true column position */
    int64_t plant_hall_offset; /* Hall counter offset (simulated noise/jump) */
    bool hall_supply_bad;      /* monitor view: Hall supply out of range */
    bool driver_fault;         /* board: PWM driver not usable */
    bool referenced;
    int32_t ref_hall;
    int32_t ref_pos;
    bool stuck;               /* motor does not move (stall) */
    int8_t invert;            /* -1: motor wired the wrong way round */
    uint16_t current_ma;      /* current reported while driving */
    bool current_invalid;
    uint32_t ref_requests;
    uint32_t enable_ms;       /* ms with INH high and a direction */
    ctl017_drive_req_t prev_drive;
    bool reversal_without_neutral;
    uint32_t off_run;         /* consecutive ms with INH low */
    /* Monitor stand-in that ignores the core's requests and keeps
     * position_valid as it is, so a test sees what the core itself does
     * (review of #26, core-side invalidation). Counters record each request. */
    bool hold_valid;
    uint32_t invalidate_seen;
    uint32_t f02_seen;
} H;

static void h_params(ctl017_lift_params_t *p)
{
    memset(p, 0, sizeof(*p));
    p->stop_pos_um[0] = 5000;
    p->stop_pos_um[1] = 180000;
    p->stop_pos_um[2] = 355000;
    p->hall_nm_per_count = H_UM_PER_COUNT * 1000;
    p->stop_tol_um = 2000;
    p->xcheck_tol_um = 2000;
    p->stop_lead_um = 0;
    p->sensor_overrun_um = 1000;
    p->duty_move_permille = 1000;
    p->duty_homing_permille = 500;
    p->move_speed_um_s = 50000;
    p->homing_speed_um_s = 25000;
    p->hall_window_ms = 100;
    p->hall_start_grace_ms = 300;
    p->move_rate_min_cps = 200;
    p->move_rate_max_cps = 800;
    p->homing_rate_min_cps = 100;
    p->homing_rate_max_cps = 400;
    p->stall_ms = 200;
    p->wrong_dir_counts = 5;
    p->travel_timeout_factor_pct = 150;
    p->travel_timeout_margin_ms = 1000;
    p->overcurrent_ma = 5000;
    p->overcurrent_ms = 50;
    p->inrush_blank_ms = 100;
    p->sensor_debounce_ms = 10;
    p->standstill_quiet_ms = 50;
    p->standstill_timeout_ms = 500;
    p->end_switches_wired = true;
    p->stop_mode_brake = true;
    p->mon.hall_edge_mode = 1;
    p->mon.hall_direction = 1;
    p->mon.hall_jump_max_counts = 10;
    p->mon.isense_ma_per_v = 1000;
    p->mon.isense_max_ma = 10000;
    p->motion.switch_distance_um = H_SWITCH_UM;
    p->motion.backoff_um = 10000;
    p->motion.ramp_ms = 100;
    p->motion.neutral_ms = 20;
    p->motion.ref_min_run_counts = 3;
    p->motion.duty_supervisor = 2;
}

static int32_t h_hall(const H *h)
{
    int64_t um = h->pos_nm / 1000;
    int64_t c = (um >= 0) ? um / H_UM_PER_COUNT : -((-um + H_UM_PER_COUNT - 1) / H_UM_PER_COUNT);
    return (int32_t)(c + h->plant_hall_offset);
}

static void h_view(H *h)
{
    ctl017_monitor_view_t *v = &h->v;
    int32_t um = (int32_t)(h->pos_nm / 1000);
    v->inputs_settled = true;
    v->lower_limit = um <= 0;
    v->upper_limit = um >= H_SWITCH_UM;
    v->hall_supply_ok = !h->hall_supply_bad;
    v->hall_config_complete = true;
    int32_t hall = h_hall(h);
    if (hall != v->hall_count) {
        v->last_dir = (int8_t)((hall > v->hall_count) ? 1 : -1);
    }
    v->hall_count = hall;
    if ((v->faults & CTL017_MONITOR_FAULTS) != 0u) {
        h->referenced = false;
    }
    v->position_valid = h->referenced;
    v->position_um = h->referenced ? (hall - h->ref_hall) * H_UM_PER_COUNT + h->ref_pos : 0;
    v->at_stop_id = CTL017_STOP_NONE;
    v->motor_current_ma = h->current_invalid ? CTL017_CURRENT_INVALID
                          : (h->out.drive.enable && !h->out.drive.brake) ? h->current_ma
                                                                          : 0u;
}

static void h_init(H *h)
{
    memset(h, 0, sizeof(*h));
    h_params(&h->p);
    h->rx.link.rpdo1_event_timer_ms = 300;
    h->link_ok = true;
    h->keepalive_on = true;
    h->invert = 1;
    h->current_ma = 2000;
    h->v.motor_power_present = true;
    h->now = 1000;
    h->pos_nm = 100000LL * 1000; /* 100 mm, between the switches */
    h->permit.valid = true;
    h->permit.generation = 1;
    h->ops = ctl017_motion_core_ops(&h->core);
    h->ops.reset(h->ops.ctx, (uint32_t)h->now);
    h_view(h);
}

static ctl017_motion_in_t *h_in(H *h)
{
    ctl017_motion_in_t *in = &h->in;
    in->mon = &h->v;
    in->params = &h->p;
    in->rx = &h->rx;
    in->link_ok = h->link_ok;
    in->now_ms = (uint32_t)h->now;
    in->now64_ms = h->now;
    in->clock_backwards = h->clock_backwards;
    in->permit = h->permit;
    in->loop_overrun = h->overrun;
    in->driver_fault = h->driver_fault;
    return in;
}

static uint8_t h_cmd(H *h, uint8_t op, uint8_t stop)
{
    return h->ops.command(h->ops.ctx, op, stop, h_in(h));
}

/* One 1 ms tick: plant from the previous drive output, monitor stand-in,
 * motion step, monitor requests. */
static void h_tick(H *h)
{
    h->now++;
    const ctl017_drive_req_t *d = &h->out.drive;
    ctl017_ifx007t_pins_t pins = ctl017_ifx007t_map(d);
    if (!h->stuck && pins.inh_u && pins.inh_v && (pins.in_u_permille != 0u || pins.in_v_permille != 0u)) {
        int64_t v_nm = (int64_t)H_SPEED_UM_PER_MS_AT_FULL * 1000 * (pins.in_u_permille + pins.in_v_permille) / 1000;
        h->pos_nm += (pins.in_u_permille != 0u ? v_nm : -v_nm) * h->invert;
    }
    if (h->pos_nm < -2000000) {
        h->pos_nm = -2000000;
    }
    if (h->pos_nm > (int64_t)(H_SWITCH_UM + 2000) * 1000) {
        h->pos_nm = (int64_t)(H_SWITCH_UM + 2000) * 1000;
    }
    h_view(h);
    if (h->keepalive_on && h->now % 100u == 0u) {
        h->ops.keepalive(h->ops.ctx, h_in(h));
    }
    h->ops.step(h->ops.ctx, h_in(h), &h->out);
    h->overrun = false;
    h->clock_backwards = false;
    if (h->out.raise_f02) {
        h->f02_seen++;
        if (!h->hold_valid) {
            h->v.faults |= CTL017_FAULT_F02_HALL;
            h->referenced = false;
        }
    }
    if (h->out.invalidate_position) {
        h->invalidate_seen++;
        if (!h->hold_valid) {
            h->referenced = false;
        }
    }
    if (h->out.ref_request) {
        h->ref_requests++;
        if (h->v.lower_limit && h->v.last_dir == h->out.ref_dir) {
            h->referenced = true;
            h->ref_hall = h->v.hall_count;
            h->ref_pos = h->out.ref_pos_um;
        }
    }
    h->v.position_valid = h->referenced;
    /* Output-stage invariants checked on every tick. */
    ctl017_ifx007t_pins_t np = ctl017_ifx007t_map(&h->out.drive);
    bool driving = np.inh_u && (np.in_u_permille || np.in_v_permille);
    if (driving) {
        h->enable_ms++;
        if (h->prev_drive.dir != 0 && h->prev_drive.dir != h->out.drive.dir && h->off_run < h->p.motion.neutral_ms) {
            h->reversal_without_neutral = true;
        }
        h->prev_drive = h->out.drive;
        h->off_run = 0;
    } else if (!np.inh_u && !np.inh_v) {
        h->off_run++;
    } else {
        h->off_run = 0; /* braking is not neutral */
    }
    CHECK(!(np.in_u_permille && np.in_v_permille));
}

static void h_run(H *h, uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        h_tick(h);
    }
}

/* Runs until the core is idle (or max_ms). Returns elapsed ms. */
static uint32_t h_until_idle(H *h, uint32_t max_ms)
{
    uint32_t i = 0;
    do {
        h_tick(h);
        i++;
    } while (h->out.busy && i < max_ms);
    return i;
}

static bool h_drive_off(const H *h)
{
    ctl017_ifx007t_pins_t p = ctl017_ifx007t_map(&h->out.drive);
    return !p.inh_u && !p.inh_v && p.in_u_permille == 0u && p.in_v_permille == 0u;
}

static bool h_driving(const H *h)
{
    ctl017_ifx007t_pins_t p = ctl017_ifx007t_map(&h->out.drive);
    return p.inh_u && p.inh_v && (p.in_u_permille != 0u || p.in_v_permille != 0u);
}

static bool h_braking(const H *h)
{
    ctl017_ifx007t_pins_t p = ctl017_ifx007t_map(&h->out.drive);
    return p.inh_u && p.inh_v && p.in_u_permille == 0u && p.in_v_permille == 0u;
}

static int32_t h_pos_um(const H *h)
{
    return (int32_t)(h->pos_nm / 1000);
}

/* Home from the current plant position. Returns true if homed. */
static bool h_home(H *h)
{
    if (h_cmd(h, CTL017_OP_START_HOMING, 0) != 0u) {
        return false;
    }
    h_until_idle(h, 60000);
    h_run(h, 60);
    return h->out.homed && h->v.position_valid;
}

#endif
