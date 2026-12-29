/* SPDX-License-Identifier: MIT */
#include "oamr/lift_core.h"

#include <stddef.h>
#include <string.h>

static bool run_active(lift_phase_t p)
{
    return p == LIFT_PHASE_MOVE || p == LIFT_PHASE_HOME_DOWN || p == LIFT_PHASE_HOME_PAUSE || p == LIFT_PHASE_HOME_UP;
}

static bool driving(lift_motor_cmd_t out)
{
    return out == LIFT_MOTOR_UP || out == LIFT_MOTOR_DOWN;
}

static bool same_cmd(const lift_cmd_t *a, const lift_cmd_t *b)
{
    return a->seq == b->seq && a->op == b->op && a->stop_id == b->stop_id;
}

/* A sequence ahead of the last frame by 1..127 (modulo 256) is new; 128..255 behind is stale. */
static bool seq_forward(uint8_t seq, uint8_t last)
{
    const uint8_t d = (uint8_t)(seq - last);

    return d != 0u && d < 0x80u;
}

static int32_t position_um(const lift_core_t *c)
{
    return (int32_t)(((int64_t)c->count - c->home_count) * (int64_t)c->cfg.nm_per_count / 1000);
}

static int32_t um_to_counts(const lift_core_t *c, uint32_t um)
{
    return (int32_t)(((uint64_t)um * 1000u + c->cfg.nm_per_count - 1u) / c->cfg.nm_per_count);
}

static uint32_t travel_timeout_ms(const lift_core_t *c, uint32_t distance_um)
{
    return (uint32_t)(((uint64_t)distance_um * 1000u) / c->cfg.speed_min_um_s) + c->cfg.timeout_margin_ms;
}

static bool vs_present(const lift_core_t *c)
{
    return c->sup.vs_valid && c->sup.vs_mv >= c->cfg.vs_min_mv;
}

static bool standing_still(const lift_core_t *c)
{
    return c->now_ms - c->last_edge_ms >= c->cfg.standstill_ms;
}

static void drop_reference(lift_core_t *c)
{
    c->homed = false;
    c->home_pending = false;
}

static void fault(lift_core_t *c, uint16_t bit)
{
    c->faults = (uint16_t)(c->faults | bit);
    drop_reference(c);
}

static void publish(lift_core_t *c, uint8_t seq, uint8_t result)
{
    c->last_seq = seq;
    c->result = result;
}

/* The outcome of the accepted command, once, under its own sequence number. */
static void publish_run(lift_core_t *c, uint8_t result)
{
    if (c->run_open) {
        publish(c, c->run.seq, result);
        c->run_open = false;
    }
}

static void enter(lift_core_t *c, lift_phase_t phase, lift_motor_cmd_t out, uint32_t timeout_ms)
{
    c->phase = phase;
    c->out = out;
    c->phase_start_ms = c->now_ms;
    c->phase_timeout_ms = timeout_ms;
    c->phase_start_count = c->count;
    c->phase_best_travel = 0;
    if (driving(out)) {
        c->hw.end_stop.ops->start(c->hw.end_stop.ctx, c->now_ms);
    }
}

/* A loss or a fault: OFF at once, the target and any home candidate are discarded. */
static void abort_run(lift_core_t *c, uint8_t result)
{
    c->has_target = false;
    c->home_pending = false;
    publish_run(c, result);
    enter(c, LIFT_PHASE_STOPPING, LIFT_MOTOR_OFF, c->cfg.stop_timeout_ms);
}

/* A STOP command: brakes a healthy run, discards the target, never resumes anything. */
static void stop(lift_core_t *c)
{
    c->keepalive_ms = c->now_ms;
    if (!run_active(c->phase) && c->phase != LIFT_PHASE_STOPPING) {
        return;
    }
    c->has_target = false;
    c->home_pending = false;
    c->run_open = false;
    if (run_active(c->phase)) {
        enter(c, LIFT_PHASE_STOPPING, (driving(c->out) && vs_present(c) && c->faults == 0u) ? LIFT_MOTOR_BRAKE : LIFT_MOTOR_OFF,
              c->cfg.stop_timeout_ms);
    }
}

static void finish_stop(lift_core_t *c)
{
    c->out = LIFT_MOTOR_OFF;
    c->phase = LIFT_PHASE_IDLE;
    if (c->has_target) {
        const int32_t err = position_um(c) - c->target_um;

        publish_run(c, (err > (int32_t)c->cfg.stop_tol_um || err < -(int32_t)c->cfg.stop_tol_um) ? LIFT_RESULT_STOP_MISSED
                                                                                                  : LIFT_RESULT_OK);
    }
    if (c->home_pending) {
        c->homed = true;
        publish_run(c, LIFT_RESULT_OK);
    }
    c->has_target = false;
    c->home_pending = false;
}

static void sense(lift_core_t *c)
{
    if (c->sup.drive_fault || (c->out != LIFT_MOTOR_OFF && !c->sup.current_valid)) {
        fault(c, LIFT_FAULT_DRIVE);
    }
    if (!c->pos.valid) {
        if (c->out != LIFT_MOTOR_OFF || run_active(c->phase)) {
            fault(c, LIFT_FAULT_HALL);
        }
        drop_reference(c);
        c->have_count = false;
        c->last_edge_ms = c->now_ms; /* standstill needs a quiet interval of valid samples */
        return;
    }
    if (c->have_count && c->pos.count != c->count) {
        c->last_edge_ms = c->now_ms;
        if (c->out == LIFT_MOTOR_OFF) {
            drop_reference(c); /* moved while the drive was off: idle, coast or the homing pause */
            if (c->phase == LIFT_PHASE_HOME_PAUSE) {
                fault(c, LIFT_FAULT_STANDSTILL);
            }
        }
    }
    c->count = c->pos.count;
    c->have_count = true;
}

/* Why an energized phase must end now; *supervision is set for a link or keep-alive loss (F07). */
static uint8_t loss(const lift_core_t *c, const lift_link_view_t *link, bool *supervision)
{
    *supervision = false;
    if (c->faults != 0u) {
        return LIFT_RESULT_FAULT;
    }
    if (!link->clock_ok) {
        return LIFT_RESULT_LINK;
    }
    if (!link->permit_valid || link->permit_generation != c->run_generation) {
        return LIFT_RESULT_NO_PERMIT;
    }
    if (!link->link_ok || c->now_ms - c->keepalive_ms >= c->cfg.keepalive_ms) {
        *supervision = true;
        return LIFT_RESULT_LINK;
    }
    if (!vs_present(c)) {
        return LIFT_RESULT_NO_MOTOR_POWER;
    }
    if (lift_duty_exhausted(&c->duty)) {
        return LIFT_RESULT_NOT_AVAILABLE;
    }
    return LIFT_RESULT_OK;
}

static void run_drive(lift_core_t *c)
{
    const uint32_t since = c->now_ms - c->phase_start_ms;
    const uint32_t since_edge = c->now_ms - c->last_edge_ms;
    const int32_t travel = c->count - c->phase_start_count;
    const int32_t signed_travel = c->out == LIFT_MOTOR_UP ? travel : -travel;
    lift_end_stop_in_t in;
    lift_end_verdict_t v;

    if (signed_travel > c->phase_best_travel) {
        c->phase_best_travel = signed_travel;
    }
    if (signed_travel < c->phase_best_travel - (int32_t)c->cfg.wrong_dir_counts) {
        fault(c, LIFT_FAULT_HALL); /* moved back against the drive from its furthest point */
        abort_run(c, LIFT_RESULT_FAULT);
        return;
    }
    if (c->phase == LIFT_PHASE_HOME_DOWN &&
        signed_travel > um_to_counts(c, c->cfg.stroke_um) + (int32_t)c->cfg.wrong_dir_counts) {
        fault(c, LIFT_FAULT_TRAVEL); /* further down than the whole stroke without a cut-off */
        abort_run(c, LIFT_RESULT_FAULT);
        return;
    }
    in.now_ms = c->now_ms;
    in.silent_ms = since_edge < since ? since_edge : since;
    in.current_valid = c->sup.current_valid;
    in.current_ma = c->sup.current_ma;
    v = c->hw.end_stop.ops->update(c->hw.end_stop.ctx, &in);
    if (v == LIFT_END_REACHED && c->phase == LIFT_PHASE_HOME_DOWN) {
        c->cutoff_count = c->count;
        enter(c, LIFT_PHASE_HOME_PAUSE, LIFT_MOTOR_OFF, c->cfg.stop_timeout_ms);
        return;
    }
    if (v != LIFT_END_NONE) {
        fault(c, v == LIFT_END_OVERCURRENT ? LIFT_FAULT_OVERCURRENT : v == LIFT_END_STALL ? LIFT_FAULT_STALL : LIFT_FAULT_CUTOFF);
        abort_run(c, LIFT_RESULT_FAULT);
        return;
    }
    if (since >= c->phase_timeout_ms) {
        fault(c, LIFT_FAULT_TRAVEL);
        abort_run(c, LIFT_RESULT_FAULT);
        return;
    }
    if (c->phase == LIFT_PHASE_MOVE) {
        const int32_t p = position_um(c);
        const int32_t lead = (int32_t)c->cfg.brake_lead_um;

        if ((c->out == LIFT_MOTOR_UP && p >= c->target_um - lead) || (c->out == LIFT_MOTOR_DOWN && p <= c->target_um + lead)) {
            enter(c, LIFT_PHASE_STOPPING, LIFT_MOTOR_BRAKE, c->cfg.stop_timeout_ms);
            c->has_target = true;
        }
    } else if (c->phase == LIFT_PHASE_HOME_UP && travel >= um_to_counts(c, c->cfg.backoff_um)) {
        if (travel > um_to_counts(c, c->cfg.backoff_um) + (int32_t)c->cfg.wrong_dir_counts) {
            fault(c, LIFT_FAULT_TRAVEL); /* a step far beyond the back-off: not a measured distance */
            abort_run(c, LIFT_RESULT_FAULT);
            return;
        }
        if (!c->hw.end_stop.ops->conducted(c->hw.end_stop.ctx)) {
            fault(c, LIFT_FAULT_CUTOFF); /* Hall travel without current: not proof of a closed circuit */
            abort_run(c, LIFT_RESULT_FAULT);
            return;
        }
        c->home_count = c->cutoff_count;
        c->home_pending = true;
        enter(c, LIFT_PHASE_STOPPING, LIFT_MOTOR_BRAKE, c->cfg.stop_timeout_ms);
    }
}

static void supervise(lift_core_t *c, const lift_link_view_t *link)
{
    const uint32_t since = c->now_ms - c->phase_start_ms;
    bool supervision;
    bool still;
    uint8_t r;

    if (run_active(c->phase)) {
        r = loss(c, link, &supervision);
        if (r != LIFT_RESULT_OK) {
            if (supervision) {
                fault(c, LIFT_FAULT_LINK);
            }
            abort_run(c, r);
            return;
        }
        if (c->phase != LIFT_PHASE_HOME_PAUSE) {
            run_drive(c);
        } else if (standing_still(c) && since >= c->cfg.standstill_ms) {
            if (!c->sup.current_valid) {
                fault(c, LIFT_FAULT_DRIVE);
                abort_run(c, LIFT_RESULT_FAULT);
                return;
            }
            enter(c, LIFT_PHASE_HOME_UP, LIFT_MOTOR_UP, travel_timeout_ms(c, c->cfg.backoff_um));
        } else if (since >= c->phase_timeout_ms) {
            fault(c, LIFT_FAULT_STANDSTILL);
            abort_run(c, LIFT_RESULT_FAULT);
        }
        return;
    }
    if (c->phase != LIFT_PHASE_STOPPING) {
        return;
    }
    still = c->pos.valid && standing_still(c) && since >= c->cfg.standstill_ms;
    if (c->out == LIFT_MOTOR_BRAKE) {
        r = loss(c, link, &supervision);
        /* A loss wins over completion when the stop would commit a home or an arrival; a plain STOP
         * that reaches standstill completes. */
        if (r != LIFT_RESULT_OK && (!still || c->has_target || c->home_pending)) {
            if (supervision) {
                fault(c, LIFT_FAULT_LINK);
            }
            c->out = LIFT_MOTOR_OFF;
            c->has_target = false;
            c->home_pending = false;
            publish_run(c, r);
        }
    }
    if (still) {
        finish_stop(c);
        return;
    }
    if (since >= c->phase_timeout_ms) {
        fault(c, LIFT_FAULT_STANDSTILL);
        c->out = LIFT_MOTOR_OFF;
        c->phase = LIFT_PHASE_IDLE;
        c->has_target = false;
        publish_run(c, LIFT_RESULT_FAULT);
    }
}

static uint8_t start(lift_core_t *c, const lift_link_view_t *link, const lift_cmd_t *cmd)
{
    const bool move = cmd->op == LIFT_OP_MOVE_TO_STOP;
    const int32_t p = position_um(c);
    uint32_t reserve;
    uint32_t distance = 0u;
    int32_t target = 0;

    if (move && cmd->stop_id >= LIFT_STOP_COUNT) {
        return LIFT_RESULT_INVALID_STOP;
    }
    if (c->phase != LIFT_PHASE_IDLE) {
        return LIFT_RESULT_BUSY;
    }
    if (!move) {
        drop_reference(c); /* an attempted homing invalidates the old reference, whatever follows */
    }
    if (!c->cfg_ok) {
        return LIFT_RESULT_NOT_AVAILABLE;
    }
    if (c->faults != 0u || c->sup.drive_fault || !c->sup.current_valid) {
        return LIFT_RESULT_FAULT;
    }
    if (!link->permit_valid) {
        return LIFT_RESULT_NO_PERMIT;
    }
    if (!link->clock_ok || !link->link_ok) {
        return LIFT_RESULT_LINK;
    }
    if (move) {
        if (!c->homed) {
            return LIFT_RESULT_NOT_HOMED;
        }
        target = (int32_t)c->cfg.stop_um[cmd->stop_id];
        distance = (uint32_t)(target > p ? target - p : p - target);
        if (distance <= c->cfg.stop_tol_um) {
            return LIFT_RESULT_OK; /* already there: nothing moves */
        }
        reserve = travel_timeout_ms(c, distance) + c->cfg.stop_timeout_ms;
    } else {
        if (!c->pos.valid) {
            return LIFT_RESULT_HOME_PRECONDITION;
        }
        reserve = travel_timeout_ms(c, c->cfg.stroke_um) + travel_timeout_ms(c, c->cfg.backoff_um) + c->cfg.stop_timeout_ms;
    }
    if (!vs_present(c)) {
        return LIFT_RESULT_NO_MOTOR_POWER;
    }
    if (!lift_duty_allows(&c->duty, reserve)) {
        return LIFT_RESULT_NOT_AVAILABLE;
    }

    c->have_run = true;
    c->run = *cmd;
    c->run_open = true;
    c->run_generation = link->permit_generation;
    c->keepalive_ms = c->now_ms;
    c->has_target = false;
    if (move) {
        c->target_um = target;
        enter(c, LIFT_PHASE_MOVE, target > p ? LIFT_MOTOR_UP : LIFT_MOTOR_DOWN, travel_timeout_ms(c, distance));
    } else {
        enter(c, LIFT_PHASE_HOME_DOWN, LIFT_MOTOR_DOWN, travel_timeout_ms(c, c->cfg.stroke_um));
    }
    return LIFT_RESULT_OK;
}

static uint8_t execute(lift_core_t *c, const lift_link_view_t *link, const lift_cmd_t *cmd)
{
    switch (cmd->op) {
    case LIFT_OP_CLEAR_FAULT:
        if (c->phase != LIFT_PHASE_IDLE) {
            return LIFT_RESULT_BUSY;
        }
        if (c->sup.drive_fault || !c->sup.current_valid || !standing_still(c)) {
            return LIFT_RESULT_CLEAR_REFUSED;
        }
        c->faults = 0u;
        return LIFT_RESULT_OK;
    case LIFT_OP_MOVE_TO_STOP:
    case LIFT_OP_START_HOMING:
        return start(c, link, cmd);
    default:
        return LIFT_RESULT_UNKNOWN_OP;
    }
}

static void command(lift_core_t *c, const lift_link_view_t *link, const lift_cmd_t *cmd)
{
    if (cmd->op == LIFT_OP_STOP) {
        stop(c);
        if (!c->have_frame || seq_forward(cmd->seq, c->frame.seq)) {
            c->have_frame = true;
            c->frame = *cmd;
        }
        publish(c, cmd->seq, LIFT_RESULT_OK);
        return;
    }
    if (!c->have_frame) {
        c->have_frame = true;
        c->frame = *cmd;
        publish(c, cmd->seq, LIFT_RESULT_STALE_COMMAND);
        return;
    }
    if (c->have_run && same_cmd(cmd, &c->run) && (run_active(c->phase) || c->phase == LIFT_PHASE_STOPPING)) {
        c->keepalive_ms = c->now_ms; /* keep-alive of the running command only */
        return;
    }
    if (cmd->seq == c->frame.seq) {
        if (!same_cmd(cmd, &c->frame)) {
            publish(c, cmd->seq, LIFT_RESULT_SEQ_CONFLICT);
        }
        return;
    }
    if (!seq_forward(cmd->seq, c->frame.seq)) {
        publish(c, cmd->seq, LIFT_RESULT_STALE_COMMAND); /* behind the last frame: an old command */
        return;
    }
    c->frame = *cmd;
    publish(c, cmd->seq, execute(c, link, cmd));
}

void lift_core_init(lift_core_t *c, const lift_config_t *cfg, const lift_hw_t *hw)
{
    (void)memset(c, 0, sizeof(*c));
    c->cfg = *cfg;
    c->cfg_ok = cfg->commissioned && lift_config_valid(cfg);
    c->hw = *hw;
    c->phase = LIFT_PHASE_IDLE;
    c->out = LIFT_MOTOR_OFF;
    c->result = LIFT_RESULT_NONE;
    lift_duty_init(&c->duty, cfg->duty_on_max_ms, cfg->duty_off_min_ms);
    c->hw.motor.ops->apply(c->hw.motor.ctx, LIFT_MOTOR_OFF);
}

void lift_core_step(lift_core_t *c, uint32_t now_ms, const lift_link_view_t *link, const lift_cmd_t *cmd)
{
    c->now_ms = now_ms;
    if (!c->stepped) {
        c->last_edge_ms = now_ms;
    }
    c->hw.position.ops->read(c->hw.position.ctx, &c->pos);
    c->hw.supply.ops->read(c->hw.supply.ctx, &c->sup);
    lift_duty_account(&c->duty, now_ms, c->out != LIFT_MOTOR_OFF);
    sense(c);
    supervise(c, link);
    if (cmd != NULL) {
        command(c, link, cmd);
    }
    c->stepped = true;
    c->hw.motor.ops->apply(c->hw.motor.ctx, c->out);
}

void lift_core_status(const lift_core_t *c, lift_status_t *s)
{
    uint32_t i;

    (void)memset(s, 0, sizeof(*s));
    s->homed = c->homed;
    s->position_um = c->homed ? position_um(c) : 0;
    s->moving = driving(c->out) || !standing_still(c);
    s->stop_id = 0xFFu;
    if (c->homed && c->phase == LIFT_PHASE_IDLE && !s->moving) {
        for (i = 0u; i < LIFT_STOP_COUNT; ++i) {
            const int32_t err = s->position_um - (int32_t)c->cfg.stop_um[i];

            if (err <= (int32_t)c->cfg.stop_tol_um && err >= -(int32_t)c->cfg.stop_tol_um) {
                s->at_stop = true;
                s->stop_id = (uint8_t)i;
            }
        }
    }
    s->motor_power = vs_present(c);
    s->faults = c->faults;
    s->drive_fault_live = c->sup.drive_fault;
    s->duty_budget_left = lift_duty_allows(&c->duty, 1u);
    s->current_ma = c->sup.current_ma;
    s->last_seq = c->last_seq;
    s->cmd_result = c->result;
    s->output = c->out;
    if (!c->stepped) {
        s->state = LIFT_STATE_INIT;
    } else if (c->phase == LIFT_PHASE_MOVE) {
        s->state = LIFT_STATE_MOVING;
    } else if (run_active(c->phase)) {
        s->state = LIFT_STATE_HOMING;
    } else if (c->phase == LIFT_PHASE_STOPPING) {
        s->state = LIFT_STATE_STOPPING;
    } else if (c->faults != 0u) {
        s->state = LIFT_STATE_FAULT;
    } else {
        s->state = c->homed ? LIFT_STATE_IDLE : LIFT_STATE_UNHOMED;
    }
}
