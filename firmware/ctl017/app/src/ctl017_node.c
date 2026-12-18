/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * CTL-017 lift node without motion. See ctl017/ctl017_node.h.
 */
#include "ctl017/ctl017_node.h"

#include <string.h>

/* Result codes the node gives itself (docs/ctl017_object_dictionary.md
 * section 6). */
#define RES_ACCEPTED      0u
#define RES_INVALID_STOP  1u
#define RES_BUSY          5u
#define RES_CLEAR_REMAIN  7u
#define RES_UNKNOWN_OP    9u
#define RES_SEQ_CONFLICT  10u

bool ctl017_node_params_valid(void *ctx, const ctl017_lift_params_t *p)
{
    (void)ctx;
    return ctl017_monitor_params_valid(p);
}

static uint16_t permit_timeout_ms(const ctl017_node_t *n)
{
#ifdef CTL017_PERMIT_OD
    return n->app.rpdo_event_ms[2];
#else
    (void)n;
    return CTL017_PERMIT_TIMEOUT_DEFAULT_MS;
#endif
}

ctl017_app_result_t ctl017_node_init(ctl017_node_t *n, const ctl017_app_config_t *cfg, ctl017_send_fn send,
                                     void *send_ctx, const ctl017_motion_ops_t *motion, uint8_t counter_bits,
                                     uint32_t now_ms)
{
    memset(n, 0, sizeof(*n));
    n->now_ms = now_ms;
    n->counter_bits = counter_bits;
    n->motion = (motion != NULL) ? *motion : ctl017_motion_none;
    n->cmd_result = CTL017_RESULT_NONE;
    n->init_result = ctl017_app_init(&n->app, cfg, send, send_ctx, now_ms);
    ctl017_app_set_params_validator(&n->app, ctl017_node_params_valid, n);
    ctl017_monitor_init(&n->mon, ctl017_app_params(&n->app), counter_bits, now_ms);
    ctl017_aux_outputs_init(&n->aux);
    n->mout.state = CTL017_STATE_INIT;
    n->mout.target_stop_id = CTL017_STOP_NONE;
    n->mout.async_result = CTL017_RESULT_NONE;
    (void)ctl017_clock_update(&n->clock, now_ms);
    ctl017_permit_transport_init(&n->permit, permit_timeout_ms(n));
    n->last_nmt_epoch = ctl017_app_rx_view(&n->app)->link.nmt_epoch;
    n->motion.reset(n->motion.ctx, now_ms);
    ctl017_lift_status_unknown(&n->status);
    return n->init_result;
}

bool ctl017_node_link_ok(const ctl017_node_t *n)
{
    const ctl017_link_rx_t *l = &ctl017_app_rx_view(&n->app)->link;
    return !n->bus_off && l->hbc_state == (uint8_t)CO_HBC_ACTIVE;
}

static ctl017_motion_in_t motion_in(const ctl017_node_t *n)
{
    ctl017_motion_in_t in;
    in.mon = ctl017_monitor_view(&n->mon);
    in.params = ctl017_app_params(&n->app);
    in.rx = ctl017_app_rx_view(&n->app);
    in.link_ok = ctl017_node_link_ok(n);
    in.now_ms = n->now_ms;
    in.now64_ms = n->clock.now;
    in.clock_backwards = n->clock.backwards || n->clock_back_latched;
    in.driver_fault = n->driver_fault;
    in.permit = ctl017_permit_transport_view(&n->permit);
    in.loop_overrun = n->loop_overrun;
    return in;
}

static uint8_t clear_faults(ctl017_node_t *n, const ctl017_motion_in_t *in)
{
    if (n->mout.busy) {
        return RES_BUSY;
    }
    uint16_t before = (uint16_t)(ctl017_monitor_view(&n->mon)->faults | n->mout.faults);
    if (before == 0u) {
        return RES_ACCEPTED; /* D9: accepted no-op without a fault */
    }
    uint16_t remain = ctl017_monitor_clear_faults(&n->mon);
    remain |= n->motion.clear_faults(n->motion.ctx, in);
    return (remain != 0u) ? RES_CLEAR_REMAIN : RES_ACCEPTED;
}

static void handle_command(ctl017_node_t *n)
{
    const ctl017_lift_cmd_rx_t *c = &ctl017_app_rx_view(&n->app)->lift_cmd;
    if (!c->valid || c->rx_count == n->seen_cmd_rx) {
        return;
    }
    n->seen_cmd_rx = c->rx_count;
    ctl017_motion_in_t in = motion_in(n);

    bool is_run = n->run_valid && c->seq == n->run_seq && c->op == n->run_op && c->stop_id == n->run_stop_id;
    /* A STOP is never ignored as a stale repeat: it is always safe to act
     * on (self-review of item 5). */
    bool is_prev = c->op != CTL017_OP_STOP && n->prev_run_valid && c->seq == n->prev_run_seq &&
                   c->op == n->prev_run_op && c->stop_id == n->prev_run_stop_id;
    if (is_run) {
        /* Keep-alive of the accepted command: refreshes while it runs,
         * never executes again. The wire keeps the last received seq. */
        if (n->mout.busy) {
            n->motion.keepalive(n->motion.ctx, &in);
        }
        return;
    }
    if (is_prev) {
        return; /* late repeat of an earlier accepted command: ignored */
    }
    if (n->have_cmd && c->seq == n->last_seq) {
        if (c->op == n->last_op && c->stop_id == n->last_stop_id) {
            /* Repeat of a refused command (BUSY, no permit, ...): echoes
             * the earlier result, never refreshes a run (review item 5). */
            return;
        }
        /* Same seq, different content: rejected, nothing else changes. */
        n->seq_conflicts++;
        n->cmd_result = RES_SEQ_CONFLICT;
        return;
    }
    n->have_cmd = true;
    n->last_seq = c->seq;
    n->last_op = c->op;
    n->last_stop_id = c->stop_id;

    uint8_t r;
    switch (c->op) {
    case CTL017_OP_STOP:
        (void)n->motion.command(n->motion.ctx, c->op, c->stop_id, &in);
        r = RES_ACCEPTED; /* STOP is never rejected */
        break;
    case CTL017_OP_MOVE_TO_STOP:
        r = (c->stop_id >= CTL017_NUM_STOPS) ? RES_INVALID_STOP
                                             : n->motion.command(n->motion.ctx, c->op, c->stop_id, &in);
        break;
    case CTL017_OP_START_HOMING:
        r = n->motion.command(n->motion.ctx, c->op, c->stop_id, &in);
        break;
    case CTL017_OP_CLEAR_FAULT:
        r = clear_faults(n, &in);
        break;
    default:
        r = RES_UNKNOWN_OP;
        break;
    }
    n->cmd_result = r;
    if (r == RES_ACCEPTED && (c->op == CTL017_OP_STOP || c->op == CTL017_OP_MOVE_TO_STOP ||
                              c->op == CTL017_OP_START_HOMING)) {
        n->prev_run_valid = n->run_valid;
        n->prev_run_seq = n->run_seq;
        n->prev_run_op = n->run_op;
        n->prev_run_stop_id = n->run_stop_id;
        n->run_valid = true;
        n->run_seq = c->seq;
        n->run_op = c->op;
        n->run_stop_id = c->stop_id;
    }
}

/* NMT transitions withdraw the permit and its session (S4). */
static void track_nmt(ctl017_node_t *n)
{
    uint32_t e = ctl017_app_rx_view(&n->app)->link.nmt_epoch;
    if (e != n->last_nmt_epoch) {
        n->last_nmt_epoch = e;
        ctl017_permit_transport_nmt(&n->permit);
        n->permit.timeout_ms = permit_timeout_ms(n);
    }
}

/* One clock update. A backwards step is latched until the end of the next
 * motion step (review item 3): the board calls rx and step with the same
 * tick, and the second update alone would not see the discontinuity. The
 * permit is expired against the new time before anything else uses it. */
static void clock_tick(ctl017_node_t *n, uint32_t now_ms)
{
    n->now_ms = now_ms;
    (void)ctl017_clock_update(&n->clock, now_ms);
    if (n->clock.backwards) {
        n->clock_back_latched = true;
    }
    ctl017_permit_transport_step(&n->permit, n->clock.now, n->clock_back_latched);
}

void ctl017_node_rx(ctl017_node_t *n, const co_frame_t *f, uint32_t now_ms)
{
    clock_tick(n, now_ms);
    ctl017_app_rx(&n->app, f, now_ms);
    track_nmt(n);
#ifdef CTL017_PERMIT_COB_ID
    if (!f->ext && !f->rtr && f->id == (uint32_t)(CTL017_PERMIT_COB_ID)) {
        bool op = ctl017_app_rx_view(&n->app)->link.nmt_state == (uint8_t)CO_NMT_OPERATIONAL;
        ctl017_permit_transport_frame(&n->permit, f->data, f->dlc, op, n->clock.now);
    }
#endif
    handle_command(n);
}

static void build_status(ctl017_node_t *n)
{
    const ctl017_monitor_view_t *m = ctl017_monitor_view(&n->mon);
    ctl017_lift_status_t *s = &n->status;
    uint16_t faults = (uint16_t)((m->faults | n->mout.faults) & CTL017_FAULT_ALL);

    s->state = (faults != 0u && !n->mout.busy) ? CTL017_STATE_FAULT : n->mout.state;
    uint8_t fl = 0;
    if (m->position_valid) {
        fl |= CTL017_FLAG_POSITION_VALID;
    }
    if (m->at_stop_id != CTL017_STOP_NONE && !n->mout.drive.enable) {
        fl |= CTL017_FLAG_AT_STOP;
    }
    if (m->moving || n->mout.drive.enable) {
        fl |= CTL017_FLAG_MOVING;
    }
    if (m->lower_limit) {
        fl |= CTL017_FLAG_LOWER_LIMIT;
    }
    if (m->upper_limit) {
        fl |= CTL017_FLAG_UPPER_LIMIT;
    }
    if (faults != 0u) {
        fl |= CTL017_FLAG_FAULT_PRESENT;
    }
    if (m->motor_power_present) {
        fl |= CTL017_FLAG_MOTOR_POWER_PRESENT;
    }
    if (n->mout.recovery_required) {
        fl |= CTL017_FLAG_RECOVERY_REQUIRED;
    }
    s->flags = fl;
    if (m->position_valid) {
        int32_t p = m->position_um / 100;
        s->position_01mm = (p < 0) ? 0u : (p >= (int32_t)CTL017_POSITION_UNKNOWN) ? (uint16_t)0xFFFEu : (uint16_t)p;
    } else {
        s->position_01mm = CTL017_POSITION_UNKNOWN;
    }
    s->active_stop_id = ((fl & CTL017_FLAG_AT_STOP) != 0u) ? m->at_stop_id : CTL017_STOP_NONE;
    s->last_seq = n->have_cmd ? n->last_seq : 0u;
    s->cmd_result = n->cmd_result;
    s->target_stop_id = n->mout.target_stop_id;
    s->inputs = m->inputs;
    s->aux_flags = ctl017_aux_outputs_flags(&n->aux);
    s->motor_current_ma = m->motor_current_ma;
    s->velocity_01mm_s = m->velocity_01mm_s;
    s->faults = faults;
    s->hall_count_raw = m->hall_count;
    s->reset_cause = n->status.reset_cause;
}

void ctl017_node_report_overrun(ctl017_node_t *n)
{
    n->loop_overrun = true;
}

void ctl017_node_report_driver_fault(ctl017_node_t *n)
{
    n->driver_fault = true;
}

void ctl017_node_step(ctl017_node_t *n, const ctl017_board_inputs_t *in, bool bus_off, uint32_t now_ms)
{
    clock_tick(n, now_ms);
    track_nmt(n);
    if (bus_off && !n->bus_off) {
        n->bus_off_events++;
    }
    n->bus_off = bus_off;

    /* A new NMT epoch (reset communication, state change) forgets nothing
     * about seq here: the record says it is not current (valid = false),
     * and only new frames are handled. */
    handle_command(n);

    ctl017_monitor_set_driving(&n->mon, n->mout.drive.enable);
    ctl017_monitor_step(&n->mon, in, now_ms);

    ctl017_motion_in_t min = motion_in(n);
    n->motion.step(n->motion.ctx, &min, &n->mout);
    n->loop_overrun = false;
    n->clock_back_latched = false; /* seen by the transport and the motion step */
    if (n->mout.raise_f02) {
        ctl017_monitor_raise_f02(&n->mon);
    }
    if (n->mout.invalidate_position) {
        ctl017_monitor_invalidate(&n->mon);
    }
    if (n->mout.ref_request) {
        (void)ctl017_monitor_reference_at(&n->mon, n->mout.ref_pos_um, n->mout.ref_dir);
    }
    /* One-shot asynchronous result of the accepted run: applied only while
     * the run's own sequence is the last one received, so it never
     * overwrites the result of a later (refused) command. */
    if (n->mout.async_result != CTL017_RESULT_NONE && n->have_cmd && n->run_valid && n->run_seq == n->last_seq &&
        n->run_op == n->last_op && n->run_stop_id == n->last_stop_id) {
        n->cmd_result = n->mout.async_result;
    }

    ctl017_aux_outputs_step(&n->aux, &ctl017_app_rx_view(&n->app)->aux_cmd, ctl017_node_link_ok(n));

    build_status(n);
    ctl017_app_set_status(&n->app, &n->status);
    ctl017_app_step(&n->app, now_ms);
    /* The OD diagnostics object 0x2300:04..08 mirrors the monitor. */
    n->app.mon_diag = ctl017_monitor_view(&n->mon)->diag;
    n->app.mon_supply_mv = ctl017_monitor_view(&n->mon)->supply_mv;
    n->app.mon_hall_jumps = n->mon.hall_jumps;
    n->app.mon_seq_errors = n->mon.seq_errors;
    n->app.mon_xcheck_errors = n->mon.xcheck_errors;
    n->app.bus_off_events = n->bus_off_events;
#ifdef CTL017_LIFT_MOTION
    {
        const ctl017_permit_transport_t *t = &n->permit;
        n->app.lh_permit_valid = t->valid ? 1u : 0u;
        n->app.lh_permit_reason = t->reason;
        n->app.lh_permit_boot = t->boot;
        n->app.lh_permit_generation = t->generation;
        n->app.lh_permit_len_rejects = t->len_rejects;
        n->app.lh_permit_seq_rejects = t->repeats + t->backwards + t->boot_changes;
        n->app.lh_permit_timeouts = t->timeouts;
        n->app.lh_cfg_missing = n->mout.diag_cfg_missing;
        n->app.lh_hall_at_rest = n->mout.diag_hall_at_rest;
        n->app.lh_stops_permit_loss = n->mout.diag_stops_permit_loss;
    }
#endif
}

const ctl017_drive_req_t *ctl017_node_drive(const ctl017_node_t *n)
{
    return &n->mout.drive;
}

const ctl017_aux_out_t *ctl017_node_aux(const ctl017_node_t *n)
{
    return ctl017_aux_outputs_get(&n->aux);
}

const ctl017_lift_status_t *ctl017_node_status(const ctl017_node_t *n)
{
    return &n->status;
}

const ctl017_monitor_view_t *ctl017_node_monitor(const ctl017_node_t *n)
{
    return ctl017_monitor_view(&n->mon);
}
