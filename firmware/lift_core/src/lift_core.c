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

static int32_t position_um(const lift_core_t *c)
{
    return (int32_t)(((int64_t)c->count - c->home_count) * (int64_t)c->cfg.nm_per_count / 1000);
}

static uint32_t travel_timeout_ms(const lift_core_t *c, uint32_t distance_um)
{
    return (uint32_t)(((uint64_t)distance_um * 1000u) / c->cfg.speed_min_um_s) + c->cfg.timeout_margin_ms;
}

static int32_t backoff_counts(const lift_core_t *c)
{
    return (int32_t)(((uint64_t)c->cfg.backoff_um * 1000u + c->cfg.nm_per_count - 1u) / c->cfg.nm_per_count);
}

static bool vs_present(const lift_core_t *c)
{
    return c->sup.vs_valid && c->sup.vs_mv >= c->cfg.vs_min_mv;
}

static void fault(lift_core_t *c, uint16_t bit)
{
    c->faults = (uint16_t)(c->faults | bit);
    c->homed = false;
}

static void enter(lift_core_t *c, lift_phase_t phase, lift_motor_cmd_t out, uint32_t timeout_ms)
{
    c->phase = phase;
    c->out = out;
    c->phase_start_ms = c->now_ms;
    c->phase_timeout_ms = timeout_ms;
    c->phase_start_count = c->count;
    if (driving(out)) {
        c->hw.end_stop.ops->start(c->hw.end_stop.ctx, c->now_ms);
    }
}

static void set_run_result(lift_core_t *c, uint8_t result)
{
    if (c->last_seq == c->run_seq) {
        c->result = result;
    }
}

/* A loss or a fault: OFF at once, the run is discarded. */
static void abort_run(lift_core_t *c, uint8_t result)
{
    c->has_target = false;
    set_run_result(c, result);
    enter(c, LIFT_PHASE_STOPPING, LIFT_MOTOR_OFF, c->cfg.stop_timeout_ms);
}

static void stop(lift_core_t *c)
{
    if (!run_active(c->phase)) {
        return;
    }
    c->has_target = false;
    enter(c, LIFT_PHASE_STOPPING, (driving(c->out) && vs_present(c) && c->faults == 0u) ? LIFT_MOTOR_BRAKE : LIFT_MOTOR_OFF,
          c->cfg.stop_timeout_ms);
}

static void finish_stop(lift_core_t *c)
{
    c->out = LIFT_MOTOR_OFF;
    c->phase = LIFT_PHASE_IDLE;
    if (c->has_target) {
        const int32_t err = position_um(c) - c->target_um;

        if (err > (int32_t)c->cfg.stop_tol_um || err < -(int32_t)c->cfg.stop_tol_um) {
            set_run_result(c, LIFT_RESULT_STOP_MISSED);
        }
        c->has_target = false;
    }
}

static void sense(lift_core_t *c)
{
    if (c->sup.drive_fault || (driving(c->out) && !c->sup.current_valid)) {
        fault(c, LIFT_FAULT_DRIVE);
    }
    if (!c->pos.valid) {
        if (c->out != LIFT_MOTOR_OFF || run_active(c->phase)) {
            fault(c, LIFT_FAULT_HALL);
        }
        c->homed = false;
        c->have_count = false;
        return;
    }
    if (c->have_count && c->pos.count != c->count) {
        c->last_edge_ms = c->now_ms;
        if (c->phase == LIFT_PHASE_IDLE) {
            c->homed = false; /* moved while the drive was off */
        }
    }
    c->count = c->pos.count;
    c->have_count = true;
}

static uint8_t loss(const lift_core_t *c, const lift_link_view_t *link)
{
    if (c->faults != 0u) {
        return LIFT_RESULT_FAULT;
    }
    if (!link->clock_ok) {
        return LIFT_RESULT_LINK;
    }
    if (!link->permit_valid || link->permit_generation != c->run_generation) {
        return LIFT_RESULT_NO_PERMIT;
    }
    if (!link->link_ok) {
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

    if (signed_travel < -(int32_t)c->cfg.wrong_dir_counts) {
        fault(c, LIFT_FAULT_HALL);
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
        fault(c, LIFT_FAULT_TIMEOUT);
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
    } else if (c->phase == LIFT_PHASE_HOME_UP && travel >= backoff_counts(c)) {
        c->home_count = c->cutoff_count;
        c->homed = true;
        enter(c, LIFT_PHASE_STOPPING, LIFT_MOTOR_BRAKE, c->cfg.stop_timeout_ms);
    }
}

static void supervise(lift_core_t *c, const lift_link_view_t *link)
{
    const uint32_t since = c->now_ms - c->phase_start_ms;
    const uint32_t since_edge = c->now_ms - c->last_edge_ms;

    if (run_active(c->phase)) {
        uint8_t r = loss(c, link);

        if (r == LIFT_RESULT_OK && c->now_ms - c->keepalive_ms >= c->cfg.keepalive_ms) {
            r = LIFT_RESULT_LINK;
        }
        if (r != LIFT_RESULT_OK) {
            abort_run(c, r);
            return;
        }
        if (c->phase != LIFT_PHASE_HOME_PAUSE) {
            run_drive(c);
        } else if (since_edge >= c->cfg.standstill_ms && since >= c->cfg.standstill_ms) {
            enter(c, LIFT_PHASE_HOME_UP, LIFT_MOTOR_UP, travel_timeout_ms(c, c->cfg.backoff_um));
        } else if (since >= c->phase_timeout_ms) {
            fault(c, LIFT_FAULT_STANDSTILL);
            abort_run(c, LIFT_RESULT_FAULT);
        }
        return;
    }
    if (c->phase == LIFT_PHASE_STOPPING) {
        if (c->out == LIFT_MOTOR_BRAKE && loss(c, link) != LIFT_RESULT_OK) {
            c->out = LIFT_MOTOR_OFF;
        }
        if (c->pos.valid && since_edge >= c->cfg.standstill_ms && since >= c->cfg.standstill_ms) {
            finish_stop(c);
        } else if (since >= c->phase_timeout_ms) {
            fault(c, LIFT_FAULT_STANDSTILL);
            c->out = LIFT_MOTOR_OFF;
            c->phase = LIFT_PHASE_IDLE;
            c->has_target = false;
        }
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
    if (!c->cfg_ok) {
        return LIFT_RESULT_NOT_AVAILABLE;
    }
    if (c->faults != 0u || c->sup.drive_fault) {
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
        reserve = travel_timeout_ms(c, c->cfg.stroke_um) + travel_timeout_ms(c, c->cfg.backoff_um) + 2u * c->cfg.stop_timeout_ms;
    }
    if (!vs_present(c)) {
        return LIFT_RESULT_NO_MOTOR_POWER;
    }
    if (!lift_duty_allows(&c->duty, reserve)) {
        return LIFT_RESULT_NOT_AVAILABLE;
    }

    c->run_seq = cmd->seq;
    c->run_generation = link->permit_generation;
    c->keepalive_ms = c->now_ms;
    c->has_target = false;
    if (move) {
        c->target_um = target;
        enter(c, LIFT_PHASE_MOVE, target > p ? LIFT_MOTOR_UP : LIFT_MOTOR_DOWN, travel_timeout_ms(c, distance));
    } else {
        c->homed = false;
        enter(c, LIFT_PHASE_HOME_DOWN, LIFT_MOTOR_DOWN, travel_timeout_ms(c, c->cfg.stroke_um));
    }
    return LIFT_RESULT_OK;
}

static void command(lift_core_t *c, const lift_link_view_t *link, const lift_cmd_t *cmd)
{
    switch (cmd->kind) {
    case LIFT_CMD_REPEAT:
        if (run_active(c->phase) && cmd->seq == c->run_seq) {
            c->keepalive_ms = c->now_ms;
        }
        return;
    case LIFT_CMD_CONFLICT:
        c->last_seq = cmd->seq;
        c->result = LIFT_RESULT_SEQ_CONFLICT;
        return;
    case LIFT_CMD_BASELINE:
        c->last_seq = cmd->seq;
        if (cmd->op == LIFT_OP_STOP) {
            stop(c);
            c->result = LIFT_RESULT_OK;
        } else {
            c->result = LIFT_RESULT_STALE_COMMAND;
        }
        return;
    case LIFT_CMD_NEW:
    default:
        break;
    }
    c->last_seq = cmd->seq;
    switch (cmd->op) {
    case LIFT_OP_STOP:
        stop(c);
        c->result = LIFT_RESULT_OK;
        break;
    case LIFT_OP_CLEAR_FAULT:
        if (c->phase != LIFT_PHASE_IDLE) {
            c->result = LIFT_RESULT_BUSY;
        } else if (c->sup.drive_fault) {
            c->result = LIFT_RESULT_CLEAR_REFUSED;
        } else {
            c->faults = 0u;
            c->result = LIFT_RESULT_OK;
        }
        break;
    case LIFT_OP_MOVE_TO_STOP:
    case LIFT_OP_START_HOMING:
        c->result = start(c, link, cmd);
        break;
    default:
        c->result = LIFT_RESULT_UNKNOWN_OP;
        break;
    }
}

void lift_core_init(lift_core_t *c, const lift_config_t *cfg, const lift_hw_t *hw, uint32_t now_ms)
{
    (void)memset(c, 0, sizeof(*c));
    c->cfg = *cfg;
    c->cfg_ok = lift_config_valid(cfg);
    c->hw = *hw;
    c->now_ms = now_ms;
    c->last_edge_ms = now_ms;
    c->phase = LIFT_PHASE_IDLE;
    c->out = LIFT_MOTOR_OFF;
    c->result = LIFT_RESULT_NONE;
    lift_duty_init(&c->duty, cfg->duty_on_max_ms, cfg->duty_off_min_ms, now_ms);
    c->hw.motor.ops->apply(c->hw.motor.ctx, LIFT_MOTOR_OFF);
}

void lift_core_step(lift_core_t *c, uint32_t now_ms, const lift_link_view_t *link, const lift_cmd_t *cmd)
{
    c->now_ms = now_ms;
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
    s->moving = driving(c->out) || (c->now_ms - c->last_edge_ms < c->cfg.standstill_ms);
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
    s->duty_allows_start = lift_duty_allows(&c->duty, 1u);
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
