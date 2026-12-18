/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * CTL-017 lift motion core (lane H draft, owner Evans). See
 * ctl017/lift_motion_core.h and docs/safety/lift-motion.md. Section
 * numbers "Sx" below refer to that document.
 */
#include "ctl017/lift_motion_core.h"

#include <string.h>

#include "ctl017/mono_clock.h"

#define FAULTS_OWNED \
    (CTL017_FAULT_F03_OVERCURRENT | CTL017_FAULT_F04_TIMEOUT | CTL017_FAULT_F07_SUPERVISION | CTL017_FAULT_F08_STANDSTILL)

static ctl017_motion_core_t *core_of(void *ctx)
{
    return (ctl017_motion_core_t *)ctx;
}

static int32_t abs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

/* ---- S6 deploy configuration ------------------------------------------ */

static bool rate_pair_ok(uint16_t lo, uint16_t hi)
{
    return lo != 0u && hi != 0u && lo < hi;
}

ctl017_motion_cfg_t ctl017_motion_config_check(const ctl017_lift_params_t *p, uint16_t rpdo1_deadline_ms)
{
    return ctl017_motion_config_check_profile(p, rpdo1_deadline_ms, false);
}

ctl017_motion_cfg_t ctl017_motion_config_check_profile(const ctl017_lift_params_t *p, uint16_t rpdo1_deadline_ms,
                                                       bool deploy)
{
    const ctl017_motion_params_t *m = &p->motion;
    if (!ctl017_monitor_hall_config_complete(p)) {
        return CTL017_CFG_HALL;
    }
    /* Stops strictly ordered (checked above), stop 0 at least 5 mm above
     * the lower switch, stop 2 at least 5 mm below the upper switch. */
    if (m->switch_distance_um <= 0 || p->stop_pos_um[0] < CTL017_STOP_END_OFFSET_UM ||
        p->stop_pos_um[2] > m->switch_distance_um - CTL017_STOP_END_OFFSET_UM || p->stop_tol_um <= 0 ||
        p->stop_tol_um > CTL017_STROKE_TOL_UM || p->xcheck_tol_um <= 0 || p->stop_lead_um < 0) {
        return CTL017_CFG_GEOMETRY;
    }
    if (p->duty_move_permille == 0u || p->duty_move_permille > 1000u || p->duty_homing_permille == 0u ||
        p->duty_homing_permille > 1000u || m->ramp_ms == 0u || m->neutral_ms == 0u || p->move_speed_um_s <= 0 ||
        p->homing_speed_um_s <= 0 || !p->stop_mode_brake) {
        /* Review item 4: braking on a healthy commanded stop is required
         * (a coasting stop is not a deploy configuration). */
        return CTL017_CFG_DRIVE;
    }
    if (p->hall_window_ms == 0u || p->hall_start_grace_ms == 0u ||
        !rate_pair_ok(p->move_rate_min_cps, p->move_rate_max_cps) ||
        !rate_pair_ok(p->homing_rate_min_cps, p->homing_rate_max_cps) || p->stall_ms == 0u ||
        p->wrong_dir_counts == 0u || p->travel_timeout_factor_pct < 100u || p->travel_timeout_margin_ms == 0u) {
        return CTL017_CFG_SUPERVISION;
    }
    if (p->mon.isense_ma_per_v == 0u || p->mon.isense_max_ma == 0u || p->overcurrent_ma == 0u ||
        p->overcurrent_ma > p->mon.isense_max_ma || p->overcurrent_ms == 0u) {
        return CTL017_CFG_CURRENT;
    }
    if (p->standstill_quiet_ms == 0u || p->standstill_timeout_ms <= p->standstill_quiet_ms ||
        p->sensor_debounce_ms == 0u) {
        return CTL017_CFG_STANDSTILL;
    }
    if (!p->end_switches_wired || m->backoff_um <= 0 || m->backoff_um >= m->switch_distance_um) {
        return CTL017_CFG_SWITCHES;
    }
    if (m->ref_min_run_counts == 0u) {
        return CTL017_CFG_REF;
    }
    if (m->duty_supervisor == 1u) {
        if (m->duty_window_s == 0u || m->duty_on_max_s == 0u || m->duty_on_max_s > m->duty_window_s) {
            return CTL017_CFG_DUTY;
        }
        if (deploy && m->duty_on_max_s >= m->duty_window_s) {
            return CTL017_CFG_DUTY; /* review item 8: 100 % is no supervision */
        }
    } else if (m->duty_supervisor != 2u || deploy) {
        /* Review item 8: the deploy profile cannot turn supervision off. */
        return CTL017_CFG_DUTY;
    }
    if (rpdo1_deadline_ms == 0u) {
        return CTL017_CFG_KEEPALIVE;
    }
    return CTL017_CFG_OK;
}

bool ctl017_motion_params_valid(const ctl017_lift_params_t *p)
{
    const ctl017_motion_params_t *m = &p->motion;
    if (m->switch_distance_um < 0 || m->backoff_um < 0 || m->duty_supervisor > 2u) {
        return false;
    }
    if (p->duty_move_permille > 1000u || p->duty_homing_permille > 1000u) {
        return false;
    }
    if (m->duty_window_s != 0u && m->duty_on_max_s > m->duty_window_s) {
        return false;
    }
    if (m->switch_distance_um != 0 && p->stop_pos_um[2] != 0 &&
        p->stop_pos_um[2] > m->switch_distance_um - CTL017_STOP_END_OFFSET_UM) {
        return false;
    }
    if (p->stop_pos_um[0] != 0 && p->stop_pos_um[0] < CTL017_STOP_END_OFFSET_UM) {
        return false;
    }
    return true;
}

bool ctl017_motion_node_params_valid(void *ctx, const ctl017_lift_params_t *p)
{
    (void)ctx;
    return ctl017_monitor_params_valid(p) && ctl017_motion_params_valid(p);
}

/* ---- S8 operating-duty supervisor -------------------------------------- */

static uint32_t bucket_len_ms(const ctl017_lift_params_t *p)
{
    uint32_t w = (uint32_t)p->motion.duty_window_s * 1000u / CTL017_DUTY_BUCKETS;
    return (w == 0u) ? 1u : w;
}

static void duty_advance(ctl017_motion_core_t *c, const ctl017_lift_params_t *p, uint64_t now)
{
    uint32_t len = bucket_len_ms(p);
    if (!c->duty_primed) {
        /* Review item 8: the on-time history is lost at every reset (boot,
         * node reset, watchdog). Assume the whole budget was used just
         * before it: a full window of cooldown before the first motion. */
        c->duty_primed = true;
        memset(c->bucket_ms, 0, sizeof(c->bucket_ms));
        c->bucket_start = now;
        c->bucket_idx = 0u;
        c->bucket_ms[0] = (uint32_t)p->motion.duty_on_max_s * 1000u;
        c->duty_last_ms = now;
        return;
    }
    unsigned guard = 0;
    while (now >= c->bucket_start + len && guard < CTL017_DUTY_BUCKETS) {
        c->bucket_start += len;
        c->bucket_idx = (uint8_t)((c->bucket_idx + 1u) % CTL017_DUTY_BUCKETS);
        c->bucket_ms[c->bucket_idx] = 0u;
        guard++;
    }
    if (now >= c->bucket_start + len) {
        /* Idle for longer than the whole window: start over. */
        memset(c->bucket_ms, 0, sizeof(c->bucket_ms));
        c->bucket_start = now;
    }
}

/* Review item 8: charge the on-time conservatively. The output applied in
 * the previous step stayed on until now, however late this step is; the
 * whole elapsed time goes into the current bucket (the newest, so it ages
 * out last). Called before the new output is computed. */
static void duty_charge(ctl017_motion_core_t *c, uint64_t now)
{
    if (c->duty_drove && now > c->duty_last_ms) {
        uint64_t el = now - c->duty_last_ms;
        uint64_t v = (uint64_t)c->bucket_ms[c->bucket_idx] + el;
        c->bucket_ms[c->bucket_idx] = (v > 0xFFFFFFFFu) ? 0xFFFFFFFFu : (uint32_t)v;
    }
    c->duty_last_ms = now;
}

uint32_t ctl017_motion_duty_on_ms(const ctl017_motion_core_t *c)
{
    uint64_t s = 0;
    for (unsigned i = 0; i < CTL017_DUTY_BUCKETS; i++) {
        s += c->bucket_ms[i];
    }
    return (s > 0xFFFFFFFFu) ? 0xFFFFFFFFu : (uint32_t)s;
}

static bool duty_exhausted(const ctl017_motion_core_t *c, const ctl017_lift_params_t *p)
{
    return p->motion.duty_supervisor == 1u &&
           (!c->duty_primed || ctl017_motion_duty_on_ms(c) >= (uint32_t)p->motion.duty_on_max_s * 1000u);
}

/* ---- helpers ----------------------------------------------------------- */

static bool active_phase(const ctl017_motion_core_t *c)
{
    return c->phase == CTL017_PH_MOVE || c->phase == CTL017_PH_HOME_BACKOFF || c->phase == CTL017_PH_HOME_DOWN;
}

static bool homing_phase(ctl017_motion_phase_t ph)
{
    return ph == CTL017_PH_HOME_BACKOFF || ph == CTL017_PH_HOME_DOWN;
}

static uint16_t all_faults(const ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    return (uint16_t)(c->faults | in->mon->faults);
}

static uint16_t rpdo1_deadline(const ctl017_motion_in_t *in)
{
    return in->rx->link.rpdo1_event_timer_ms;
}

static int32_t um_to_counts(const ctl017_lift_params_t *p, int32_t um)
{
    if (p->hall_nm_per_count <= 0) {
        return 0;
    }
    return (int32_t)((int64_t)um * 1000 / p->hall_nm_per_count);
}

static int32_t counts_to_um(const ctl017_lift_params_t *p, int32_t counts)
{
    return (int32_t)((int64_t)counts * p->hall_nm_per_count / 1000);
}

static uint32_t travel_limit_ms(const ctl017_lift_params_t *p, int32_t dist_um, int32_t speed_um_s)
{
    uint64_t t = (uint64_t)(uint32_t)abs32(dist_um) * 1000u / (uint64_t)(uint32_t)speed_um_s;
    t = t * p->travel_timeout_factor_pct / 100u + p->travel_timeout_margin_ms;
    return (t > 0xFFFFFFFFu) ? 0xFFFFFFFFu : (uint32_t)t;
}

static void lose_position(ctl017_motion_core_t *c)
{
    c->homed = false;
    c->pending_invalidate = true;
}

/* Begin a stop. abnormal: INH low at once (S2 truth table, any fault or
 * loss); otherwise a commanded or arrival stop that brakes while motor
 * power is present and no fault is latched. The target is discarded. */
static void begin_stop(ctl017_motion_core_t *c, bool abnormal, bool arrival, uint64_t now)
{
    c->phase = CTL017_PH_STOPPING;
    c->after_stop = CTL017_PH_IDLE;
    c->abnormal = abnormal;
    c->arrival = arrival;
    c->target = CTL017_STOP_NONE;
    c->homing_ref_pending = false;
    c->dir = 0;
    c->phase_start = now;
}

/* Review item 5: an asynchronous result is an event. It is reported once
 * (one step output) and the node applies it to the sequence of the command
 * that started the run; it never overwrites the result of a later
 * command. */
static void set_async(ctl017_motion_core_t *c, uint8_t result)
{
    c->async_result = result;
    c->async_pending = true;
}

static void abnormal_stop(ctl017_motion_core_t *c, uint16_t fault, uint8_t result, uint64_t now)
{
    c->faults |= fault;
    if (result != CTL017_RESULT_NONE) {
        set_async(c, result);
    }
    begin_stop(c, true, false, now);
}

static void start_phase(ctl017_motion_core_t *c, ctl017_motion_phase_t ph, int8_t dir, uint16_t duty,
                        const ctl017_motion_in_t *in)
{
    c->phase = ph;
    c->dir = dir;
    c->set_duty = duty;
    c->phase_start = in->now64_ms;
    c->phase_hall0 = in->mon->hall_count;
    c->best_hall = in->mon->hall_count;
    c->lower_released = false;
    c->wrong_counts = 0;
    c->win_start = in->now64_ms;
    c->win_hall0 = in->mon->hall_count;
    c->last_hall_change = in->now64_ms;
    c->oc_active = false;
    c->standstill = false;
}

/* Stop the lift is at, from the Hall position only (no stop sensors are
 * assumed, S5.5): homed, position valid, within stop_tol_um. */
static uint8_t at_stop(const ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    const ctl017_monitor_view_t *m = in->mon;
    if (!c->homed || !m->position_valid || in->params->stop_tol_um <= 0) {
        return CTL017_STOP_NONE;
    }
    for (uint8_t k = 0; k < CTL017_NUM_STOPS; k++) {
        if (abs32(m->position_um - in->params->stop_pos_um[k]) <= in->params->stop_tol_um) {
            return k;
        }
    }
    return CTL017_STOP_NONE;
}

/* ---- S3 commands ------------------------------------------------------- */

static void core_reset(void *ctx, uint32_t now_ms)
{
    ctl017_motion_core_t *c = core_of(ctx);
    bool deploy = c->deploy;
    memset(c, 0, sizeof(*c));
    c->deploy = deploy; /* build property, not state */
    (void)now_ms;
    /* Boot, node reset and watchdog reset all start here: no target, not
     * homed (recovery required), outputs off (S2 row 1). */
    c->phase = CTL017_PH_IDLE;
    c->target = CTL017_STOP_NONE;
    c->async_result = CTL017_RESULT_NONE;
    c->standstill = true;
    c->out_off = true;
}

/* Hall change tracking (review item 6). The fresh Hall count is compared
 * with the last one seen, and an edge is judged against the output that was
 * applied while it happened (the previous step's drive request). Any edge
 * while that output was off (both INH low: idle, abnormal coast, neutral
 * before a reversal) means the column moved without us (S5.4, #177): the
 * position is invalid and re-homing is required. Edges under a driven or
 * braking output are expected. Called from the step and before admitting a
 * command, so a command never runs on a count older than its tick. */
static void track_hall(ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    const ctl017_monitor_view_t *m = in->mon;
    if (!c->hall_seen) {
        c->hall_seen = true;
        c->last_hall = m->hall_count;
        c->last_hall_change = in->now64_ms;
    } else if (m->hall_count != c->last_hall) {
        c->last_hall = m->hall_count;
        c->last_hall_change = in->now64_ms;
        c->standstill = false;
        if (!c->applied_enable) {
            c->hall_at_rest_events++;
            lose_position(c);
        }
    }
}

/* Common admission checks of MOVE_TO_STOP and START_HOMING, in the order
 * of S3.2. Returns CTL017_RESULT_NONE when the command may go on. */
static uint8_t admit_common(const ctl017_motion_core_t *c, const ctl017_motion_in_t *in, uint16_t blocking_faults)
{
    if (in->driver_fault ||
        ctl017_motion_config_check_profile(in->params, rpdo1_deadline(in), c->deploy) != CTL017_CFG_OK) {
        return CTL017_RESULT_NOT_AVAILABLE;
    }
    if (!in->mon->inputs_settled || (all_faults(c, in) & blocking_faults) != 0u ||
        in->mon->motor_current_ma == CTL017_CURRENT_INVALID) {
        return CTL017_RESULT_FAULT_ACTIVE;
    }
    if (c->phase != CTL017_PH_IDLE) {
        return CTL017_RESULT_BUSY;
    }
    /* F-2 (Evans, 17 Dec): no valid permit answers 0x80, also after a
     * communication reset that left the heartbeat consumer stale. 12 only
     * for a stale link or clock while the permit is valid. */
    if (!in->permit.valid) {
        return CTL017_RESULT_NO_PERMIT;
    }
    if (!in->link_ok || in->clock_backwards) {
        return CTL017_RESULT_HEARTBEAT_STALE;
    }
    if (duty_exhausted(c, in->params)) {
        return CTL017_RESULT_NOT_AVAILABLE;
    }
    return CTL017_RESULT_NONE;
}

static void accept(ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    c->accepted_gen = in->permit.generation;
    c->last_keepalive = in->now64_ms;
    c->mon_faults0 = in->mon->faults;
    c->async_result = CTL017_RESULT_NONE;
    c->async_pending = false;
    c->hall_seen = false;
}

static uint8_t cmd_move(ctl017_motion_core_t *c, uint8_t stop_id, const ctl017_motion_in_t *in)
{
    const ctl017_monitor_view_t *m = in->mon;
    const ctl017_lift_params_t *p = in->params;
    uint8_t r = admit_common(c, in, CTL017_FAULT_ALL);
    if (r != CTL017_RESULT_NONE) {
        return r;
    }
    if (!c->homed) {
        return CTL017_RESULT_RECOVERY;
    }
    if (!m->position_valid) {
        return CTL017_RESULT_POSITION_INVALID;
    }
    if (at_stop(c, in) == stop_id) {
        return 0u; /* S3.4: accepted no-op, nothing moves */
    }
    if (!m->motor_power_present) {
        return CTL017_RESULT_MOTOR_POWER;
    }
    int32_t dist = p->stop_pos_um[stop_id] - m->position_um;
    int8_t dir = (int8_t)((dist > 0) ? 1 : -1);
    if ((dir > 0 && m->upper_limit) || (dir < 0 && m->lower_limit)) {
        return CTL017_RESULT_LIMIT_ACTIVE;
    }
    accept(c, in);
    c->target = stop_id;
    c->travel_limit_ms = travel_limit_ms(p, dist, p->move_speed_um_s);
    start_phase(c, CTL017_PH_MOVE, dir, p->duty_move_permille, in);
    return 0u;
}

static uint8_t cmd_home(ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    const ctl017_monitor_view_t *m = in->mon;
    const ctl017_lift_params_t *p = in->params;
    /* Review item 7: Hall faults block homing too. HOME is refused (3)
     * while F02 or F05 is latched; with the Hall supply still bad it stays
     * refused after CLEAR_FAULT (F05 stays latched, or result 7). Recovery
     * is CLEAR_FAULT, then START_HOMING; clearing alone never restores the
     * position. */
    uint8_t r = admit_common(c, in, CTL017_FAULT_ALL);
    if (r != CTL017_RESULT_NONE) {
        return r;
    }
    if ((m->lower_limit && m->upper_limit) || !m->hall_supply_ok) {
        return CTL017_RESULT_HOMING_PRECOND;
    }
    if (!m->motor_power_present) {
        return CTL017_RESULT_MOTOR_POWER;
    }
    accept(c, in);
    c->homed = false;
    c->pending_invalidate = true; /* homing re-establishes the position from scratch */
    c->target = CTL017_STOP_NONE;
    c->upper_at_start = m->upper_limit;
    c->upper_released = false;
    c->prev_lower = m->lower_limit;
    if (m->lower_limit) {
        /* On the lower switch: move up off it, then home down (S5.2). */
        c->travel_limit_ms = travel_limit_ms(p, p->motion.backoff_um, p->homing_speed_um_s);
        start_phase(c, CTL017_PH_HOME_BACKOFF, 1, p->duty_homing_permille, in);
    } else {
        c->travel_limit_ms = travel_limit_ms(p, p->motion.switch_distance_um, p->homing_speed_um_s);
        start_phase(c, CTL017_PH_HOME_DOWN, -1, p->duty_homing_permille, in);
    }
    return 0u;
}

static uint8_t core_command(void *ctx, uint8_t op, uint8_t stop_id, const ctl017_motion_in_t *in)
{
    ctl017_motion_core_t *c = core_of(ctx);
    switch (op) {
    case CTL017_OP_STOP:
        /* Never rejected. A stop already running abnormally stays abnormal.
         * Review item 4: a STOP while already STOPPING cancels any homing
         * continuation but keeps phase_start, so repeating STOP never
         * postpones the standstill timeout (F08). */
        if (c->phase == CTL017_PH_STOPPING) {
            c->after_stop = CTL017_PH_IDLE;
            c->homing_ref_pending = false;
        } else if (c->phase != CTL017_PH_IDLE) {
            begin_stop(c, false, false, in->now64_ms);
        }
        /* The accepted STOP becomes the supervised command: its own
         * keep-alive repeats refresh the deadline until standstill. */
        c->last_keepalive = in->now64_ms;
        return 0u;
    case CTL017_OP_MOVE_TO_STOP:
        track_hall(c, in);
        return (stop_id < CTL017_NUM_STOPS) ? cmd_move(c, stop_id, in) : 1u;
    case CTL017_OP_START_HOMING:
        track_hall(c, in);
        return cmd_home(c, in);
    default:
        return 9u;
    }
}

static void core_keepalive(void *ctx, const ctl017_motion_in_t *in)
{
    core_of(ctx)->last_keepalive = in->now64_ms;
}

static uint16_t core_clear(void *ctx, const ctl017_motion_in_t *in)
{
    ctl017_motion_core_t *c = core_of(ctx);
    const ctl017_monitor_view_t *m = in->mon;
    const ctl017_lift_params_t *p = in->params;
    uint16_t f = c->faults;
    /* Clearing never moves, never re-homes and never restores the position
     * (the events that needed it already dropped homed). */
    if (m->motor_current_ma != CTL017_CURRENT_INVALID && (p->overcurrent_ma == 0u || m->motor_current_ma < p->overcurrent_ma)) {
        f = (uint16_t)(f & ~CTL017_FAULT_F03_OVERCURRENT);
    }
    f = (uint16_t)(f & ~CTL017_FAULT_F04_TIMEOUT);
    if (in->link_ok && !in->loop_overrun && !in->clock_backwards) {
        f = (uint16_t)(f & ~CTL017_FAULT_F07_SUPERVISION);
    }
    if (!m->moving) {
        f = (uint16_t)(f & ~CTL017_FAULT_F08_STANDSTILL);
    }
    c->faults = f;
    return f;
}

/* ---- S5 supervision while driving --------------------------------------- */

/* Hall supervision of an active phase. Returns true if it stopped. */
static bool supervise_hall(ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    const ctl017_lift_params_t *p = in->params;
    const ctl017_monitor_view_t *m = in->mon;
    uint64_t now = in->now64_ms;
    bool homing = homing_phase(c->phase);
    /* Wrong direction: counts back from the furthest point reached in the
     * commanded direction (catches a reversal in mid-run too). */
    if ((c->dir > 0 && m->hall_count > c->best_hall) || (c->dir < 0 && m->hall_count < c->best_hall)) {
        c->best_hall = m->hall_count;
    }
    int32_t against = (c->dir > 0) ? c->best_hall - m->hall_count : m->hall_count - c->best_hall;
    if (against >= (int32_t)p->wrong_dir_counts) {
        c->pending_f02 = true;
        lose_position(c);
        c->stops_on_supervision++;
        abnormal_stop(c, 0u, CTL017_RESULT_FAULT_ACTIVE, now);
        return true;
    }
    if (!ctl017_expired(now, c->phase_start, p->hall_start_grace_ms)) {
        c->win_start = now;
        c->win_hall0 = m->hall_count;
        return false;
    }
    /* Stall: no Hall change for stall_ms after the start grace. */
    if (ctl017_expired(now, c->last_hall_change, p->stall_ms)) {
        c->pending_f02 = true;
        lose_position(c);
        c->stops_on_supervision++;
        abnormal_stop(c, 0u, CTL017_RESULT_FAULT_ACTIVE, now);
        return true;
    }
    /* Rate window. */
    if (ctl017_expired(now, c->win_start, p->hall_window_ms)) {
        uint64_t dt = now - c->win_start;
        uint32_t cnt = (uint32_t)abs32(m->hall_count - c->win_hall0);
        uint64_t cps = (uint64_t)cnt * 1000u / (dt ? dt : 1u);
        uint16_t lo = homing ? p->homing_rate_min_cps : p->move_rate_min_cps;
        uint16_t hi = homing ? p->homing_rate_max_cps : p->move_rate_max_cps;
        bool ramping = !ctl017_expired(now, c->run_start, p->motion.ramp_ms);
        if (cps > hi || (!ramping && cps < lo)) {
            c->pending_f02 = true;
            lose_position(c);
            c->stops_on_supervision++;
            abnormal_stop(c, 0u, CTL017_RESULT_FAULT_ACTIVE, now);
            return true;
        }
        c->win_start = now;
        c->win_hall0 = m->hall_count;
    }
    return false;
}

static bool supervise_current(ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    const ctl017_lift_params_t *p = in->params;
    const ctl017_monitor_view_t *m = in->mon;
    uint64_t now = in->now64_ms;
    if (!ctl017_expired(now, c->run_start, p->inrush_blank_ms)) {
        c->oc_active = false;
        return false;
    }
    bool over = m->motor_current_ma == CTL017_CURRENT_INVALID || m->motor_current_ma >= p->overcurrent_ma;
    if (!over) {
        c->oc_active = false;
        return false;
    }
    if (!c->oc_active) {
        c->oc_active = true;
        c->oc_since = now;
    }
    if (ctl017_expired(now, c->oc_since, p->overcurrent_ms)) {
        lose_position(c); /* F03: position invalid, only START_HOMING recovers */
        abnormal_stop(c, CTL017_FAULT_F03_OVERCURRENT, CTL017_RESULT_FAULT_ACTIVE, now);
        return true;
    }
    return false;
}

/* Conditions that end any active phase, checked in priority order (S5.1).
 * Returns true if it stopped. */
static bool supervise_common(ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    const ctl017_monitor_view_t *m = in->mon;
    uint64_t now = in->now64_ms;
    if (in->clock_backwards || in->loop_overrun || !in->link_ok) {
        abnormal_stop(c, CTL017_FAULT_F07_SUPERVISION, CTL017_RESULT_HEARTBEAT_STALE, now);
        return true;
    }
    if (!in->permit.valid || in->permit.generation != c->accepted_gen) {
        /* Permit loss is not a fault: stop, the base controller decides. */
        c->stops_on_permit_loss++;
        abnormal_stop(c, 0u, CTL017_RESULT_NO_PERMIT, now);
        return true;
    }
    if (ctl017_expired(now, c->last_keepalive, rpdo1_deadline(in))) {
        /* Review item 5: keep-alive loss latches F07 (OD: command
         * keep-alive or core heartbeat missing during a move or homing). */
        abnormal_stop(c, CTL017_FAULT_F07_SUPERVISION, CTL017_RESULT_HEARTBEAT_STALE, now);
        return true;
    }
    if ((uint16_t)(m->faults & ~c->mon_faults0) != 0u || (c->faults & FAULTS_OWNED) != 0u) {
        abnormal_stop(c, 0u, CTL017_RESULT_FAULT_ACTIVE, now);
        return true;
    }
    if (!m->motor_power_present) {
        abnormal_stop(c, 0u, CTL017_RESULT_MOTOR_POWER, now);
        return true;
    }
    if (ctl017_expired(now, c->phase_start, c->travel_limit_ms)) {
        lose_position(c);
        abnormal_stop(c, CTL017_FAULT_F04_TIMEOUT, CTL017_RESULT_FAULT_ACTIVE, now);
        return true;
    }
    if (supervise_current(c, in)) {
        return true;
    }
    return supervise_hall(c, in);
}

/* ---- S5 phase logic ------------------------------------------------------ */

static void phase_move(ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    const ctl017_monitor_view_t *m = in->mon;
    const ctl017_lift_params_t *p = in->params;
    uint64_t now = in->now64_ms;
    /* An end switch in the direction of travel, or a lost position: the
     * Hall position does not match the column (F02, position invalid). */
    bool limit = (c->dir > 0) ? m->upper_limit : m->lower_limit;
    if (limit || !m->position_valid) {
        c->pending_f02 = true;
        lose_position(c);
        abnormal_stop(c, 0u, CTL017_RESULT_FAULT_ACTIVE, now);
        return;
    }
    /* Arrival: the remaining distance in the direction of travel is within
     * the stop lead (braking distance, TODO(Evans) bench value). */
    int32_t remaining = (c->dir > 0) ? p->stop_pos_um[c->target] - m->position_um
                                     : m->position_um - p->stop_pos_um[c->target];
    if (remaining <= p->stop_lead_um) {
        begin_stop(c, false, true, now);
    }
}

static void phase_backoff(ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    const ctl017_monitor_view_t *m = in->mon;
    const ctl017_lift_params_t *p = in->params;
    if (m->upper_limit) {
        c->pending_f02 = true;
        abnormal_stop(c, 0u, CTL017_RESULT_FAULT_ACTIVE, in->now64_ms);
        return;
    }
    if (!m->lower_limit && !c->lower_released) {
        c->lower_released = true;
        c->lower_edge_hall = m->hall_count;
    }
    if (c->lower_released && m->hall_count - c->lower_edge_hall >= um_to_counts(p, p->motion.backoff_um)) {
        /* Off the switch by the back-off distance: commanded stop, then the
         * down phase after confirmed standstill (neutral before reversal). */
        begin_stop(c, false, false, in->now64_ms);
        c->after_stop = CTL017_PH_HOME_DOWN;
    }
}

static void phase_home_down(ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    const ctl017_monitor_view_t *m = in->mon;
    const ctl017_lift_params_t *p = in->params;
    uint64_t now = in->now64_ms;
    if (c->upper_at_start && !c->upper_released && !m->upper_limit) {
        c->upper_released = true;
        c->upper_release_hall = m->hall_count;
    }
    if (m->upper_limit && !c->upper_at_start) {
        c->pending_f02 = true; /* moving down and the upper switch made: wiring or direction wrong */
        abnormal_stop(c, 0u, CTL017_RESULT_FAULT_ACTIVE, now);
        return;
    }
    if (m->lower_limit && !c->prev_lower) {
        c->lower_edge_hall = m->hall_count;
        /* D10 stroke cross-check: only when the run started on the upper
         * switch and saw it release. */
        if (c->upper_released) {
            int32_t stroke = counts_to_um(p, c->upper_release_hall - m->hall_count);
            if (abs32(stroke - p->motion.switch_distance_um) > CTL017_STROKE_TOL_UM) {
                c->pending_f02 = true;
                lose_position(c);
                abnormal_stop(c, 0u, CTL017_RESULT_FAULT_ACTIVE, now);
                c->prev_lower = m->lower_limit;
                return;
            }
        }
        c->pending_ref = true;
        c->ref_pos_um = 0;
        begin_stop(c, false, false, now);
        c->homing_ref_pending = true;
        c->after_stop = CTL017_PH_IDLE;
    }
    c->prev_lower = m->lower_limit;
}

/* Review item 4: losses win in STOPPING too. A permit loss (or a new
 * generation), link loss, keep-alive loss (of the run's command, or of a
 * STOP accepted during it) or motor supply loss
 * during a stop that is not already abnormal turns it abnormal: INH low at
 * once (no brake), any homing continuation cancelled, latched for the rest
 * of the stop. Link and keep-alive loss latch F07 (D12, OD 0x1400:05);
 * permit and supply loss are not faults. A new monitor fault cancels the
 * homing continuation. Clock backwards and overrun always latch F07. */
static void stopping_losses(ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    const ctl017_monitor_view_t *m = in->mon;
    uint64_t now = in->now64_ms;
    if (in->clock_backwards || in->loop_overrun) {
        c->faults |= CTL017_FAULT_F07_SUPERVISION;
        if (!c->abnormal) {
            set_async(c, CTL017_RESULT_HEARTBEAT_STALE);
        }
        c->abnormal = true;
        c->after_stop = CTL017_PH_IDLE;
        c->homing_ref_pending = false;
        return;
    }
    if (c->abnormal) {
        return;
    }
    bool homing_pause = c->after_stop == CTL017_PH_HOME_DOWN;
    uint8_t r = CTL017_RESULT_NONE;
    uint16_t f = 0u;
    if (!in->link_ok) {
        f = CTL017_FAULT_F07_SUPERVISION;
        r = CTL017_RESULT_HEARTBEAT_STALE;
    } else if (!in->permit.valid || in->permit.generation != c->accepted_gen) {
        c->stops_on_permit_loss++;
        r = CTL017_RESULT_NO_PERMIT;
    } else if (ctl017_expired(now, c->last_keepalive, rpdo1_deadline(in))) {
        f = CTL017_FAULT_F07_SUPERVISION;
        r = CTL017_RESULT_HEARTBEAT_STALE;
    } else if (!m->motor_power_present) {
        r = CTL017_RESULT_MOTOR_POWER;
    } else if (homing_pause && (uint16_t)(m->faults & ~c->mon_faults0) != 0u) {
        r = CTL017_RESULT_FAULT_ACTIVE;
    }
    if (r == CTL017_RESULT_NONE) {
        return;
    }
    c->faults |= f;
    set_async(c, r);
    c->abnormal = true;
    c->after_stop = CTL017_PH_IDLE;
    c->homing_ref_pending = false;
}

/* STOPPING: wait for confirmed standstill (no Hall change for the quiet
 * time). F08 if it does not come within standstill_timeout_ms. */
static void phase_stopping(ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    const ctl017_monitor_view_t *m = in->mon;
    const ctl017_lift_params_t *p = in->params;
    uint64_t now = in->now64_ms;
    bool quiet = ctl017_expired(now, c->last_hall_change, p->standstill_quiet_ms) &&
                 ctl017_expired(now, c->phase_start, p->standstill_quiet_ms);
    if (!quiet) {
        if (ctl017_expired(now, c->phase_start, p->standstill_timeout_ms)) {
            c->faults |= CTL017_FAULT_F08_STANDSTILL;
            lose_position(c);
            c->abnormal = true;
            c->after_stop = CTL017_PH_IDLE;
            c->phase_start = now; /* keep INH low, look again */
        }
        return;
    }
    c->standstill = true;
    if (c->homing_ref_pending) {
        c->homing_ref_pending = false;
        c->homed = m->position_valid;
        if (!c->homed) {
            c->pending_f02 = true;
            set_async(c, CTL017_RESULT_FAULT_ACTIVE);
        }
    }
    if (c->after_stop == CTL017_PH_HOME_DOWN && !c->abnormal) {
        c->travel_limit_ms = travel_limit_ms(p, p->motion.switch_distance_um, p->homing_speed_um_s);
        c->prev_lower = m->lower_limit;
        c->upper_at_start = false;
        c->upper_released = false;
        start_phase(c, CTL017_PH_HOME_DOWN, -1, p->duty_homing_permille, in);
        return;
    }
    c->phase = CTL017_PH_IDLE;
    c->after_stop = CTL017_PH_IDLE;
    c->abnormal = false;
    c->arrival = false;
}

/* ---- S2 output stage ----------------------------------------------------- */

static void drive_off(ctl017_motion_core_t *c, ctl017_drive_req_t *d, uint64_t now)
{
    d->enable = false;
    d->dir = 0;
    d->duty_permille = 0u;
    d->brake = false;
    if (!c->out_off) {
        c->out_off = true;
        c->off_since = now;
    }
}

static void compute_drive(ctl017_motion_core_t *c, const ctl017_motion_in_t *in, ctl017_drive_req_t *d)
{
    const ctl017_lift_params_t *p = in->params;
    const ctl017_monitor_view_t *m = in->mon;
    uint64_t now = in->now64_ms;
    if (c->phase == CTL017_PH_STOPPING) {
        /* Brake only on a normal stop with motor power present and no fault. */
        bool brake = !c->abnormal && p->stop_mode_brake && m->motor_power_present &&
                     (all_faults(c, in) & CTL017_FAULT_ALL) == 0u;
        drive_off(c, d, now);
        if (brake) {
            /* Both low sides on: INH high, both IN low. Not neutral: the
             * neutral time before a reversal starts after the brake ends. */
            d->enable = true;
            d->brake = true;
            c->out_off = false;
        }
        c->driving_out = false;
        return;
    }
    if (!active_phase(c)) {
        drive_off(c, d, now);
        c->driving_out = false;
        return;
    }
    /* Neutral before reversal: after a different last direction, both INH
     * low for neutral_ms (and standstill, which STOPPING already gave). */
    if (c->last_dir_out != 0 && c->last_dir_out != c->dir &&
        (!c->out_off || !ctl017_expired(now, c->off_since, p->motion.neutral_ms))) {
        drive_off(c, d, now);
        c->phase_start = now; /* the travel time starts once driving */
        c->last_hall_change = now;
        c->win_start = now;
        c->win_hall0 = m->hall_count;
        return;
    }
    if (!c->driving_out) {
        c->driving_out = true;
        c->run_start = now;
    }
    c->out_off = false;
    c->last_dir_out = c->dir;
    uint64_t el = now - c->run_start;
    uint32_t duty = c->set_duty;
    if (el < p->motion.ramp_ms) {
        /* (el + 1): the first driven tick already has a non-zero duty, so
         * INH high never comes with both IN low (that would brake). */
        duty = (uint32_t)((uint64_t)c->set_duty * (el + 1u) / p->motion.ramp_ms);
        if (duty == 0u) {
            duty = 1u;
        }
    }
    d->enable = true;
    d->dir = c->dir;
    d->duty_permille = (uint16_t)duty;
    d->brake = false;
}

/* ---- step ---------------------------------------------------------------- */

static uint8_t wire_state(const ctl017_motion_core_t *c, const ctl017_motion_in_t *in)
{
    const ctl017_monitor_view_t *m = in->mon;
    if (!m->inputs_settled) {
        return CTL017_STATE_INIT;
    }
    switch (c->phase) {
    case CTL017_PH_MOVE:
        return CTL017_STATE_MOVING;
    case CTL017_PH_HOME_BACKOFF:
    case CTL017_PH_HOME_DOWN:
        return CTL017_STATE_HOMING;
    case CTL017_PH_STOPPING:
        return (c->after_stop == CTL017_PH_HOME_DOWN) ? CTL017_STATE_HOMING : CTL017_STATE_STOPPING;
    default:
        break;
    }
    if ((all_faults(c, in) & CTL017_FAULT_ALL) != 0u) {
        return CTL017_STATE_FAULT;
    }
    return (c->homed && m->position_valid) ? CTL017_STATE_IDLE : CTL017_STATE_UNHOMED;
}

static void core_step(void *ctx, const ctl017_motion_in_t *in, ctl017_motion_out_t *out)
{
    ctl017_motion_core_t *c = core_of(ctx);
    const ctl017_monitor_view_t *m = in->mon;
    const ctl017_lift_params_t *p = in->params;
    uint64_t now = in->now64_ms;

    track_hall(c, in);
    if (c->phase == CTL017_PH_IDLE && !c->standstill && p->standstill_quiet_ms != 0u &&
        ctl017_expired(now, c->last_hall_change, p->standstill_quiet_ms)) {
        c->standstill = true;
    }
    /* The monitor dropped the reference (F02, F05, sensor cross-check): homed is gone too. */
    if (c->homed && !m->position_valid && c->phase != CTL017_PH_HOME_BACKOFF && c->phase != CTL017_PH_HOME_DOWN) {
        c->homed = false;
    }

    if (p->motion.duty_supervisor == 1u) {
        duty_advance(c, p, now);
        duty_charge(c, now);
    }

    if (active_phase(c)) {
        if (!supervise_common(c, in)) {
            if (c->phase == CTL017_PH_MOVE) {
                phase_move(c, in);
            } else if (c->phase == CTL017_PH_HOME_BACKOFF) {
                phase_backoff(c, in);
            } else if (c->phase == CTL017_PH_HOME_DOWN) {
                phase_home_down(c, in);
            }
        }
    } else if (c->phase == CTL017_PH_STOPPING) {
        stopping_losses(c, in);
        phase_stopping(c, in);
    }

    /* Review item 8: the budget is enforced before the output is applied.
     * Budget used up (or the next millisecond would use it up) mid-run:
     * commanded stop, not a fault; new moves get 13 until the window frees.
     * Homing is not exempt. */
    if (p->motion.duty_supervisor == 1u && active_phase(c) && duty_exhausted(c, p)) {
        begin_stop(c, false, false, now);
        set_async(c, CTL017_RESULT_NOT_AVAILABLE);
    }
    compute_drive(c, in, &out->drive);
    c->duty_drove = out->drive.enable; /* braking counts too: motor current flows */

    c->applied_enable = out->drive.enable; /* judged against the next Hall edge */
    out->state = wire_state(c, in);
    out->target_stop_id = c->target;
    out->faults = (uint16_t)(c->faults & FAULTS_OWNED);
    out->homed = c->homed;
    out->recovery_required = !c->homed;
    out->busy = c->phase != CTL017_PH_IDLE;
    out->async_result = c->async_pending ? c->async_result : CTL017_RESULT_NONE;
    c->async_pending = false;
    out->invalidate_position = c->pending_invalidate;
    out->raise_f02 = c->pending_f02;
    out->ref_request = c->pending_ref;
    out->ref_dir = -1;
    out->ref_pos_um = c->ref_pos_um;
    out->diag_cfg_missing = in->driver_fault ? (uint8_t)CTL017_CFG_DRIVER
                                             : (uint8_t)ctl017_motion_config_check_profile(p, rpdo1_deadline(in), c->deploy);
    out->diag_hall_at_rest = c->hall_at_rest_events;
    out->diag_stops_permit_loss = c->stops_on_permit_loss;
    c->pending_invalidate = false;
    c->pending_f02 = false;
    c->pending_ref = false;
}

void ctl017_motion_core_set_deploy(ctl017_motion_core_t *c, bool deploy)
{
    c->deploy = deploy;
}

ctl017_motion_ops_t ctl017_motion_core_ops(ctl017_motion_core_t *c)
{
    ctl017_motion_ops_t o;
    o.ctx = c;
    o.reset = core_reset;
    o.command = core_command;
    o.keepalive = core_keepalive;
    o.clear_faults = core_clear;
    o.step = core_step;
    return o;
}
