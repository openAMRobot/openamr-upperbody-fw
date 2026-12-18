/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Lift motion core tests (lane H draft): state transitions, commands,
 * homing, supervision, permit gate in the core, drive truth table rows.
 * Synthetic test values only (motion_harness.h). No physical claim.
 */
#include "motion_harness.h"

static void homed_at(H *h, int32_t stop)
{
    CHECK(h_home(h));
    if (stop >= 0) {
        CHECK_EQ(h_cmd(h, CTL017_OP_MOVE_TO_STOP, (uint8_t)stop), 0);
        h_until_idle(h, 30000);
        h_run(h, 60);
    }
}

/* ---- reset state and configuration ------------------------------------- */

static void test_reset_state(void)
{
    H h;
    h_init(&h);
    h_tick(&h);
    CHECK(h_drive_off(&h));
    CHECK(!h.out.homed);
    CHECK(h.out.recovery_required);
    CHECK_EQ(h.out.state, CTL017_STATE_UNHOMED);
    CHECK_EQ(h.out.target_stop_id, CTL017_STOP_NONE);
    CHECK_EQ(h.out.faults, 0);
}

static void test_config_incomplete_refuses(void)
{
    /* Every deploy-required parameter missing in turn: cmd_result 13. */
    static const size_t offs[] = {
        offsetof(ctl017_lift_params_t, hall_nm_per_count),
        offsetof(ctl017_lift_params_t, stop_tol_um),
        offsetof(ctl017_lift_params_t, duty_move_permille),
        offsetof(ctl017_lift_params_t, hall_window_ms),
        offsetof(ctl017_lift_params_t, stall_ms),
        offsetof(ctl017_lift_params_t, overcurrent_ma),
        offsetof(ctl017_lift_params_t, overcurrent_ms),
        offsetof(ctl017_lift_params_t, travel_timeout_margin_ms),
        offsetof(ctl017_lift_params_t, standstill_quiet_ms),
        offsetof(ctl017_lift_params_t, motion) + offsetof(ctl017_motion_params_t, switch_distance_um),
        offsetof(ctl017_lift_params_t, motion) + offsetof(ctl017_motion_params_t, backoff_um),
        offsetof(ctl017_lift_params_t, motion) + offsetof(ctl017_motion_params_t, ramp_ms),
        offsetof(ctl017_lift_params_t, motion) + offsetof(ctl017_motion_params_t, neutral_ms),
        offsetof(ctl017_lift_params_t, motion) + offsetof(ctl017_motion_params_t, ref_min_run_counts),
        offsetof(ctl017_lift_params_t, motion) + offsetof(ctl017_motion_params_t, duty_supervisor),
    };
    static const size_t sz[] = {4, 4, 2, 2, 2, 2, 2, 2, 2, 4, 4, 2, 2, 2, 1};
    for (unsigned i = 0; i < sizeof(offs) / sizeof(offs[0]); i++) {
        H h;
        h_init(&h);
        memset((uint8_t *)&h.p + offs[i], 0, sz[i]);
        h_tick(&h);
        CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_NOT_AVAILABLE);
        CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 1), CTL017_RESULT_NOT_AVAILABLE);
        h_run(&h, 10);
        CHECK(h_drive_off(&h));
    }
    /* RPDO1 deadline unset. */
    H h;
    h_init(&h);
    h.rx.link.rpdo1_event_timer_ms = 0;
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_NOT_AVAILABLE);
}

static void test_config_inconsistent(void)
{
    ctl017_lift_params_t p;
    h_params(&p);
    CHECK_EQ(ctl017_motion_config_check(&p, 300), CTL017_CFG_OK);
    /* stop 0 less than 5 mm above the lower switch */
    h_params(&p);
    p.stop_pos_um[0] = 4999;
    CHECK_EQ(ctl017_motion_config_check(&p, 300), CTL017_CFG_GEOMETRY);
    CHECK(!ctl017_motion_params_valid(&p));
    /* stop 2 less than 5 mm below the upper switch */
    h_params(&p);
    p.stop_pos_um[2] = H_SWITCH_UM - 4999;
    CHECK_EQ(ctl017_motion_config_check(&p, 300), CTL017_CFG_GEOMETRY);
    CHECK(!ctl017_motion_params_valid(&p));
    /* nominal 350 mm span needs 360 mm between switches (OD-2) */
    h_params(&p);
    p.motion.switch_distance_um = 359999;
    CHECK_EQ(ctl017_motion_config_check(&p, 300), CTL017_CFG_GEOMETRY);
    /* stops out of order */
    h_params(&p);
    p.stop_pos_um[1] = p.stop_pos_um[2];
    CHECK_EQ(ctl017_motion_config_check(&p, 300), CTL017_CFG_HALL);
    /* rate pair inverted */
    h_params(&p);
    p.move_rate_min_cps = p.move_rate_max_cps;
    CHECK_EQ(ctl017_motion_config_check(&p, 300), CTL017_CFG_SUPERVISION);
    /* overcurrent above the measurable range */
    h_params(&p);
    p.overcurrent_ma = 20000;
    CHECK_EQ(ctl017_motion_config_check(&p, 300), CTL017_CFG_CURRENT);
    /* standstill timeout not above the quiet time */
    h_params(&p);
    p.standstill_timeout_ms = p.standstill_quiet_ms;
    CHECK_EQ(ctl017_motion_config_check(&p, 300), CTL017_CFG_STANDSTILL);
    /* duty supervisor on without values, and on with on-time > window */
    h_params(&p);
    p.motion.duty_supervisor = 1;
    CHECK_EQ(ctl017_motion_config_check(&p, 300), CTL017_CFG_DUTY);
    p.motion.duty_window_s = 10;
    p.motion.duty_on_max_s = 11;
    CHECK_EQ(ctl017_motion_config_check(&p, 300), CTL017_CFG_DUTY);
    CHECK(!ctl017_motion_params_valid(&p));
    p.motion.duty_on_max_s = 1;
    CHECK_EQ(ctl017_motion_config_check(&p, 300), CTL017_CFG_OK);
    p.motion.duty_supervisor = 3;
    CHECK(!ctl017_motion_params_valid(&p));
    /* end switches not wired */
    h_params(&p);
    p.end_switches_wired = false;
    CHECK_EQ(ctl017_motion_config_check(&p, 300), CTL017_CFG_SWITCHES);
    /* no keep-alive deadline */
    h_params(&p);
    CHECK_EQ(ctl017_motion_config_check(&p, 0), CTL017_CFG_KEEPALIVE);
}

/* ---- homing (D10, D4, D9) ---------------------------------------------- */

static void test_home_between_switches(void)
{
    H h;
    h_init(&h);
    h_tick(&h);
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), 0);
    h_tick(&h);
    CHECK_EQ(h.out.state, CTL017_STATE_HOMING);
    CHECK(h.out.drive.dir < 0);
    h_until_idle(&h, 60000);
    h_run(&h, 60);
    CHECK(h.out.homed);
    CHECK(!h.out.recovery_required);
    CHECK(h.v.position_valid);
    CHECK_EQ(h.out.state, CTL017_STATE_IDLE);
    CHECK(h_pos_um(&h) <= 0);
    CHECK(h.v.position_um > -2000 && h.v.position_um <= 0);
    CHECK(h_drive_off(&h));
}

static void test_home_on_lower_switch(void)
{
    H h;
    h_init(&h);
    h.pos_nm = -500000; /* on the switch */
    h_tick(&h);
    CHECK(h.v.lower_limit);
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), 0);
    h_run(&h, 50);
    CHECK(h.out.drive.dir > 0); /* back-off up first */
    int32_t maxpos = 0;
    for (int i = 0; i < 60000 && h.out.busy; i++) {
        h_tick(&h);
        if (h_pos_um(&h) > maxpos) {
            maxpos = h_pos_um(&h);
        }
    }
    h_run(&h, 60);
    CHECK(maxpos >= h.p.motion.backoff_um);
    CHECK(h.out.homed);
    CHECK(h.v.position_valid);
    CHECK(!h.reversal_without_neutral);
}

static void test_home_on_upper_switch_stroke_check(void)
{
    H h;
    h_init(&h);
    h.pos_nm = (int64_t)(H_SWITCH_UM + 500) * 1000;
    h_tick(&h);
    CHECK(h.v.upper_limit);
    CHECK(h_home(&h));
    /* The first full traverse checked the stroke: a plant with a wrong
     * scale must fail the ±2 mm cross-check. */
    H w;
    h_init(&w);
    w.pos_nm = (int64_t)(H_SWITCH_UM + 500) * 1000;
    w.p.hall_nm_per_count = H_UM_PER_COUNT * 1000 * 102 / 100; /* 2 % scale error, ~7 mm */
    h_tick(&w);
    CHECK_EQ(h_cmd(&w, CTL017_OP_START_HOMING, 0), 0);
    h_until_idle(&w, 60000);
    h_run(&w, 60);
    CHECK(!w.out.homed);
    CHECK(!w.v.position_valid);
    CHECK((w.v.faults & CTL017_FAULT_F02_HALL) != 0u);
    CHECK(h_drive_off(&w));
}

static void test_home_both_switches(void)
{
    H h;
    h_init(&h);
    h_tick(&h);
    h.v.lower_limit = h.v.upper_limit = true;
    /* h_view overwrites the switches each tick; issue the command directly. */
    CHECK_EQ(h.ops.command(h.ops.ctx, CTL017_OP_START_HOMING, 0, h_in(&h)), CTL017_RESULT_HOMING_PRECOND);
    h_tick(&h);
    CHECK(h_drive_off(&h));
}

static void test_home_needs_permit_and_power(void)
{
    H h;
    h_init(&h);
    h_tick(&h);
    h.permit.valid = false;
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_NO_PERMIT);
    h.permit.valid = true;
    h.v.motor_power_present = false;
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_MOTOR_POWER);
    h.v.motor_power_present = true;
    h.link_ok = false;
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_HEARTBEAT_STALE);
    h_run(&h, 10);
    CHECK(h_drive_off(&h));
}

/* F-2 (Evans, 17 Dec): a command without a valid permit gets 0x80 even
 * when the link or the clock is also bad; 12 only with a valid permit. */
static void test_f2_no_permit_precedes_link(void)
{
    H h;
    h_init(&h);
    h_tick(&h);
    h.link_ok = false;
    h.permit.valid = false;
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_NO_PERMIT);
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 1), CTL017_RESULT_NO_PERMIT);
    h.link_ok = true;
    h.clock_backwards = true;
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_NO_PERMIT);
    h.permit.valid = true;
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_HEARTBEAT_STALE);
    h.clock_backwards = false;
    h.link_ok = false;
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_HEARTBEAT_STALE);
    h_run(&h, 10);
    CHECK(h_drive_off(&h));
}

/* ---- moves ------------------------------------------------------------- */

static void test_all_six_moves_and_noop(void)
{
    static const uint8_t seq[][2] = {{0, 1}, {1, 2}, {2, 0}, {0, 2}, {2, 1}, {1, 0}};
    H h;
    h_init(&h);
    homed_at(&h, 0);
    CHECK(abs(h_pos_um(&h) - h.p.stop_pos_um[0]) <= 2000);
    for (unsigned i = 0; i < 6; i++) {
        uint8_t to = seq[i][1];
        CHECK(abs(h.v.position_um - h.p.stop_pos_um[seq[i][0]]) <= 2000);
        CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, to), 0);
        h_tick(&h);
        CHECK_EQ(h.out.state, CTL017_STATE_MOVING);
        CHECK_EQ(h.out.target_stop_id, to);
        h_until_idle(&h, 30000);
        h_run(&h, 60);
        CHECK_EQ(h.out.state, CTL017_STATE_IDLE);
        CHECK_EQ(h.out.faults, 0);
        CHECK(abs(h_pos_um(&h) - h.p.stop_pos_um[to]) <= 2000);
        CHECK(abs(h.v.position_um - h_pos_um(&h)) <= H_UM_PER_COUNT);
        CHECK_EQ(h.out.target_stop_id, CTL017_STOP_NONE);
        CHECK(h_drive_off(&h));
    }
    /* no-op: already at stop 0 */
    uint32_t before = h.enable_ms;
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 0), 0);
    h_run(&h, 200);
    CHECK_EQ(h.enable_ms, before);
    CHECK(!h.out.busy);
    CHECK(!h.reversal_without_neutral);
}

static void test_move_refusals(void)
{
    H h;
    h_init(&h);
    h_tick(&h);
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 1), CTL017_RESULT_RECOVERY);
    homed_at(&h, 0);
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 3), 1);
    CHECK_EQ(h_cmd(&h, 7, 0), 9);
    h.permit.valid = false;
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 1), CTL017_RESULT_NO_PERMIT);
    h.permit.valid = true;
    h.v.motor_power_present = false;
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 1), CTL017_RESULT_MOTOR_POWER);
    h.v.motor_power_present = true;
    h.link_ok = false;
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 1), CTL017_RESULT_HEARTBEAT_STALE);
    h.link_ok = true;
    h.v.faults = CTL017_FAULT_F09_STOP_SENSORS;
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 1), CTL017_RESULT_FAULT_ACTIVE);
    h.v.faults = 0;
    h.v.inputs_settled = false;
    CHECK_EQ(h.ops.command(h.ops.ctx, CTL017_OP_MOVE_TO_STOP, 1, h_in(&h)), CTL017_RESULT_FAULT_ACTIVE);
    h_tick(&h);
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 1), 0);
    h_tick(&h);
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 2), CTL017_RESULT_BUSY);
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_BUSY);
}

/* ---- STOP and losses in every active state ------------------------------ */

typedef enum { ST_MOVE_UP, ST_MOVE_DOWN, ST_HOME_DOWN, ST_HOME_BACKOFF, ST_HOME_PAUSE, ST_N } active_t;

/* Brings h into the given active state. */
static void enter(H *h, active_t s)
{
    h_init(h);
    if (s == ST_MOVE_UP || s == ST_MOVE_DOWN) {
        homed_at(h, s == ST_MOVE_UP ? 0 : 2);
        CHECK_EQ(h_cmd(h, CTL017_OP_MOVE_TO_STOP, 1), 0);
        h_run(h, 400);
        CHECK_EQ(h->out.state, CTL017_STATE_MOVING);
    } else if (s == ST_HOME_DOWN) {
        h_tick(h);
        CHECK_EQ(h_cmd(h, CTL017_OP_START_HOMING, 0), 0);
        h_run(h, 400);
        CHECK(h->core.phase == CTL017_PH_HOME_DOWN);
    } else {
        h->pos_nm = -500000;
        h_tick(h);
        CHECK_EQ(h_cmd(h, CTL017_OP_START_HOMING, 0), 0);
        if (s == ST_HOME_BACKOFF) {
            h_run(h, 150);
            CHECK(h->core.phase == CTL017_PH_HOME_BACKOFF);
        } else {
            for (int i = 0; i < 20000 && !(h->core.phase == CTL017_PH_STOPPING && h->core.after_stop == CTL017_PH_HOME_DOWN); i++) {
                h_tick(h);
            }
            CHECK(h->core.phase == CTL017_PH_STOPPING && h->core.after_stop == CTL017_PH_HOME_DOWN);
        }
    }
    CHECK(h->out.busy);
}

static void expect_stopped_off(H *h, bool homed_expected)
{
    CHECK(h->out.busy == false || h->core.phase == CTL017_PH_STOPPING);
    CHECK(h_drive_off(h));
    h_until_idle(h, 2000);
    h_run(h, 60);
    CHECK(!h->out.busy);
    CHECK(h_drive_off(h));
    CHECK_EQ(h->out.target_stop_id, CTL017_STOP_NONE);
    if (!homed_expected) {
        CHECK(h->out.recovery_required);
    }
    /* No resume: nothing drives afterwards without a new command. */
    uint32_t before = h->enable_ms;
    h_run(h, 500);
    CHECK_EQ(h->enable_ms, before);
}

static void test_stop_in_every_state(void)
{
    for (int s = 0; s < ST_N; s++) {
        H h;
        enter(&h, (active_t)s);
        CHECK_EQ(h_cmd(&h, CTL017_OP_STOP, 0), 0);
        h_tick(&h);
        CHECK(!h_driving(&h));
        /* Commanded stop with motor power and no fault brakes (OD-1). */
        if (s != ST_HOME_PAUSE) {
            CHECK(h_braking(&h));
            CHECK_EQ(h.out.state, CTL017_STATE_STOPPING);
        }
        h_until_idle(&h, 2000);
        h_run(&h, 60);
        CHECK(h_drive_off(&h));
        CHECK_EQ(h.out.target_stop_id, CTL017_STOP_NONE);
        uint32_t before = h.enable_ms;
        h_run(&h, 500);
        CHECK_EQ(h.enable_ms, before);
        /* STOP is also accepted when idle. */
        CHECK_EQ(h_cmd(&h, CTL017_OP_STOP, 0), 0);
    }
    H h;
    h_init(&h);
    h.permit.valid = false;
    h.link_ok = false;
    h.v.motor_power_present = false;
    CHECK_EQ(h_cmd(&h, CTL017_OP_STOP, 0), 0);
}

static void test_permit_loss_in_every_state(void)
{
    for (int s = 0; s < ST_N; s++) {
        H h;
        enter(&h, (active_t)s);
        h.permit.valid = false;
        h_tick(&h);
        CHECK(h_drive_off(&h)); /* abnormal: INH low, no braking */
        CHECK_EQ(h.out.async_result, CTL017_RESULT_NO_PERMIT);
        CHECK_EQ(h.out.faults, 0); /* not a fault */
        expect_stopped_off(&h, s == ST_MOVE_UP || s == ST_MOVE_DOWN);
        /* A new permit alone does not resume (no replay). */
        h.permit.valid = true;
        h.permit.generation++;
        uint32_t before = h.enable_ms;
        h_run(&h, 500);
        CHECK_EQ(h.enable_ms, before);
    }
    /* Generation change (loss and regrant between two ticks) also stops. */
    H h;
    enter(&h, ST_MOVE_UP);
    h.permit.generation++;
    h_tick(&h);
    CHECK(h_drive_off(&h));
    CHECK_EQ(h.out.async_result, CTL017_RESULT_NO_PERMIT);
}

static void test_keepalive_missing(void)
{
    for (int s = 0; s < ST_HOME_PAUSE; s++) {
        H h;
        enter(&h, (active_t)s);
        h.keepalive_on = false;
        uint32_t t = 0;
        while (h_driving(&h) && t < 1000) {
            h_tick(&h);
            t++;
        }
        CHECK(t >= 200 && t <= 301);
        CHECK(h_drive_off(&h));
        CHECK_EQ(h.out.async_result, CTL017_RESULT_HEARTBEAT_STALE);
        expect_stopped_off(&h, s <= ST_MOVE_DOWN);
    }
    /* Not armed while idle: an idle node with no keep-alive starts fine. */
    H h;
    h_init(&h);
    h.keepalive_on = false;
    h_run(&h, 5000);
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), 0);
}

static void test_heartbeat_missing(void)
{
    for (int s = 0; s < ST_N; s++) {
        H h;
        enter(&h, (active_t)s);
        h.link_ok = false; /* heartbeat consumer timeout or bus-off */
        h_tick(&h);
        CHECK(h_drive_off(&h));
        CHECK((h.out.faults & CTL017_FAULT_F07_SUPERVISION) != 0u);
        expect_stopped_off(&h, s <= ST_MOVE_DOWN);
        CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_FAULT_ACTIVE);
        /* CLEAR_FAULT while the link is still down keeps F07. */
        CHECK(h.ops.clear_faults(h.ops.ctx, h_in(&h)) & CTL017_FAULT_F07_SUPERVISION);
        h.link_ok = true;
        CHECK_EQ(h.ops.clear_faults(h.ops.ctx, h_in(&h)), 0);
    }
}

static void test_motor_power_loss_and_return(void)
{
    for (int s = 0; s < ST_HOME_PAUSE; s++) {
        H h;
        enter(&h, (active_t)s);
        h.v.motor_power_present = false;
        h_tick(&h);
        CHECK(h_drive_off(&h));
        CHECK_EQ(h.out.async_result, CTL017_RESULT_MOTOR_POWER);
        expect_stopped_off(&h, true);
        CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 2), h.out.homed ? CTL017_RESULT_MOTOR_POWER : CTL017_RESULT_RECOVERY);
        h.v.motor_power_present = true; /* hardwired RESET: power back */
        uint32_t before = h.enable_ms;
        h_run(&h, 1000);
        CHECK_EQ(h.enable_ms, before); /* no automatic resume */
    }
}

/* ---- supervision faults ------------------------------------------------- */

static void test_stall_invalidates_position(void)
{
    H h;
    enter(&h, ST_MOVE_UP);
    h.p.hall_window_ms = 1000; /* rate window wider than stall_ms */
    h.core.win_start = h.now;
    uint32_t inv0 = h.invalidate_seen;
    h.stuck = true;
    uint64_t last_change = h.core.last_hall_change;
    uint32_t t = 0;
    while (h_driving(&h) && t < 2000) {
        h_tick(&h);
        t++;
    }
    /* Review item 12: trips at last_hall_change + stall_ms, not at the
     * looser stall_ms + hall_window_ms bound. */
    CHECK_EQ(h.now, last_change + h.p.stall_ms);
    CHECK(h.now < h.core.win_start + h.p.hall_window_ms);
    CHECK(h.invalidate_seen > inv0);
    CHECK(h_drive_off(&h));
    CHECK((h.v.faults & CTL017_FAULT_F02_HALL) != 0u);
    CHECK(!h.v.position_valid); /* unlike upperbody-sw #177 */
    CHECK(!h.out.homed);
    CHECK(h.out.recovery_required);
    h.stuck = false;
    h.v.faults = 0; /* monitor CLEAR_FAULT */
    (void)h.ops.clear_faults(h.ops.ctx, h_in(&h));
    h_run(&h, 100);
    CHECK(!h.v.position_valid);
    CHECK(!h.out.homed);
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 2), CTL017_RESULT_RECOVERY);
    CHECK(h_home(&h)); /* only START_HOMING recovers */
}

static void test_stall_at_start(void)
{
    H h;
    h_init(&h);
    h.stuck = true;
    h_tick(&h);
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), 0);
    h_until_idle(&h, 3000);
    CHECK((h.v.faults & CTL017_FAULT_F02_HALL) != 0u);
    CHECK(h_drive_off(&h));
}

static void test_wrong_direction(void)
{
    H h;
    enter(&h, ST_MOVE_UP);
    h.invert = -1;
    h_run(&h, 50);
    CHECK(h_drive_off(&h));
    CHECK((h.v.faults & CTL017_FAULT_F02_HALL) != 0u);
    CHECK(!h.out.homed);
    H g;
    h_init(&g);
    g.invert = -1;
    h_tick(&g);
    CHECK_EQ(h_cmd(&g, CTL017_OP_START_HOMING, 0), 0);
    h_run(&g, 300);
    CHECK((g.v.faults & CTL017_FAULT_F02_HALL) != 0u);
    CHECK(h_drive_off(&g));
}

static void test_implausible_rate(void)
{
    /* Too fast: the Hall counter runs at three times the expected rate. */
    H h;
    enter(&h, ST_MOVE_UP);
    h.p.hall_nm_per_count = H_UM_PER_COUNT * 1000;
    for (int i = 0; i < 200 && !h_drive_off(&h); i++) {
        h.plant_hall_offset += 1;
        h_tick(&h);
    }
    CHECK(h_drive_off(&h));
    CHECK((h.v.faults & CTL017_FAULT_F02_HALL) != 0u);
    /* Too slow: a half-speed plant after the ramp. */
    H s;
    enter(&s, ST_MOVE_UP);
    for (int i = 0; i < 300 && !h_drive_off(&s); i++) {
        if (i % 4 != 0) {
            s.pos_nm -= (int64_t)H_SPEED_UM_PER_MS_AT_FULL * 1000; /* ~125 cps, below the 200 cps minimum */
        }
        h_tick(&s);
    }
    CHECK(h_drive_off(&s));
    CHECK((s.v.faults & CTL017_FAULT_F02_HALL) != 0u);
}

static void test_travel_timeout(void)
{
    H h;
    enter(&h, ST_MOVE_UP);
    h.p.travel_timeout_factor_pct = 100;
    h.p.travel_timeout_margin_ms = 1;
    h.core.travel_limit_ms = 500;
    h_run(&h, 200);
    CHECK(h_drive_off(&h));
    CHECK((h.out.faults & CTL017_FAULT_F04_TIMEOUT) != 0u);
    CHECK(!h.out.homed);
    CHECK_EQ(h.ops.clear_faults(h.ops.ctx, h_in(&h)) & CTL017_FAULT_F04_TIMEOUT, 0);
    CHECK(!h.out.homed);
}

static void test_overcurrent(void)
{
    H h;
    enter(&h, ST_MOVE_UP);
    h.current_ma = 6000;
    uint32_t t = 0;
    while (h_driving(&h) && t < 500) {
        h_tick(&h);
        t++;
    }
    CHECK(t >= h.p.overcurrent_ms - 1u && t <= h.p.overcurrent_ms + 1u);
    CHECK((h.out.faults & CTL017_FAULT_F03_OVERCURRENT) != 0u);
    CHECK(h_drive_off(&h));
    h_until_idle(&h, 2000);
    h_run(&h, 60);
    CHECK(!h.v.position_valid);
    CHECK(h.out.recovery_required);
    /* CLEAR_FAULT clears F03 (current now low) but restores nothing. */
    CHECK_EQ(h.ops.clear_faults(h.ops.ctx, h_in(&h)), 0);
    h_tick(&h);
    CHECK(!h.v.position_valid);
    CHECK(!h.out.homed);
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 2), CTL017_RESULT_RECOVERY);
    h.current_ma = 2000;
    CHECK(h_home(&h));
    /* Inrush within the blanking time is no fault. */
    H b;
    h_init(&b);
    b.current_ma = 6000;
    h_tick(&b);
    CHECK_EQ(h_cmd(&b, CTL017_OP_START_HOMING, 0), 0);
    h_run(&b, (uint32_t)b.p.inrush_blank_ms - 1u);
    CHECK(h_driving(&b));
}

static void test_adc_invalid(void)
{
    H h;
    enter(&h, ST_MOVE_UP);
    h.current_invalid = true; /* implausible or saturated IS reading */
    h_run(&h, h.p.inrush_blank_ms + h.p.overcurrent_ms + 2u);
    CHECK(h_drive_off(&h));
    CHECK((h.out.faults & CTL017_FAULT_F03_OVERCURRENT) != 0u);
    h_until_idle(&h, 2000);
    CHECK(h.ops.clear_faults(h.ops.ctx, h_in(&h)) & CTL017_FAULT_F03_OVERCURRENT);
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_FAULT_ACTIVE);
}

static void test_monitor_fault_during_move(void)
{
    static const uint16_t f[] = {CTL017_FAULT_F01_END_SWITCHES, CTL017_FAULT_F02_HALL,
                                 CTL017_FAULT_F05_HALL_SUPPLY, CTL017_FAULT_F09_STOP_SENSORS};
    for (unsigned i = 0; i < 4; i++) {
        H h;
        enter(&h, ST_MOVE_DOWN);
        h.v.faults |= f[i];
        h_tick(&h);
        CHECK(h_drive_off(&h));
        CHECK_EQ(h.out.async_result, CTL017_RESULT_FAULT_ACTIVE);
        h_until_idle(&h, 2000);
        h_run(&h, 60);
        CHECK(!h.v.position_valid); /* every monitor fault drops the reference */
        CHECK(h.out.recovery_required);
        CHECK_EQ(h.out.state, CTL017_STATE_FAULT); /* latched until CLEAR_FAULT */
    }
}

static void test_f05_homing_recovers(void)
{
    H h;
    h_init(&h);
    homed_at(&h, 1);
    h.v.faults |= CTL017_FAULT_F05_HALL_SUPPLY;
    h_tick(&h);
    CHECK(!h.v.position_valid);
    CHECK(!h.out.homed);
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 0), CTL017_RESULT_FAULT_ACTIVE);
    h.v.faults = 0; /* CLEAR_FAULT in the monitor */
    h_run(&h, 10);
    CHECK(!h.v.position_valid);
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 0), CTL017_RESULT_RECOVERY);
    CHECK(h_home(&h));
}

/* Review item 7: F02 or F05 latched, or the Hall supply bad, blocks
 * homing. CLEAR_FAULT then START_HOMING is the recovery; clearing alone
 * never restores the position. */
static void test_hall_faults_block_homing(void)
{
    static const uint16_t f[2] = {CTL017_FAULT_F02_HALL, CTL017_FAULT_F05_HALL_SUPPLY};
    for (int i = 0; i < 2; i++) {
        H g;
        h_init(&g);
        homed_at(&g, 1);
        g.v.faults = f[i];
        g.hall_supply_bad = f[i] == CTL017_FAULT_F05_HALL_SUPPLY;
        h_tick(&g);
        CHECK(!g.out.homed);
        uint32_t on0 = g.enable_ms;
        CHECK_EQ(h_cmd(&g, CTL017_OP_START_HOMING, 0), CTL017_RESULT_FAULT_ACTIVE);
        h_run(&g, 100);
        CHECK(h_drive_off(&g));
        CHECK_EQ(g.enable_ms, on0);
        /* The fault cleared (monitor CLEAR_FAULT): position not restored. */
        g.v.faults = 0;
        h_tick(&g);
        CHECK(!g.out.homed);
        CHECK(!g.v.position_valid);
        CHECK_EQ(h_cmd(&g, CTL017_OP_MOVE_TO_STOP, 0), CTL017_RESULT_RECOVERY);
        if (f[i] == CTL017_FAULT_F05_HALL_SUPPLY) {
            /* Cause still present (Hall supply bad): still refused. */
            h_view(&g);
            CHECK_EQ(h_cmd(&g, CTL017_OP_START_HOMING, 0), CTL017_RESULT_HOMING_PRECOND);
            g.hall_supply_bad = false;
            h_tick(&g);
        }
        CHECK(h_home(&g));
    }
}

static void test_hall_edge_at_rest(void)
{
    H h;
    h_init(&h);
    homed_at(&h, 1);
    CHECK(h.out.homed);
    h.pos_nm += 300000; /* pushed by hand: 3 counts while the bridge is off */
    h_run(&h, 5);
    CHECK(!h.out.homed);
    CHECK(!h.v.position_valid);
    CHECK(h.out.recovery_required);
    CHECK_EQ(h.core.hall_at_rest_events, 1);
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 2), CTL017_RESULT_RECOVERY);
    /* Same while braking was over and the bridge is off after an E-stop:
     * the evidence rule is the same (D6). Hall noise of one count too. */
    H n;
    h_init(&n);
    homed_at(&n, 1);
    n.plant_hall_offset += 1;
    h_run(&n, 2);
    CHECK(!n.out.homed);
}

/* Review item 6: Hall movement while the output is off invalidates the
 * position, in all three off-drive intervals, and the check runs before a
 * command is admitted. */
static void test_off_drive_hall_edges(void)
{
    /* (a) idle: an edge between the last step and the command. */
    H a;
    h_init(&a);
    homed_at(&a, 0);
    CHECK(a.out.homed);
    a.plant_hall_offset += 1;
    h_view(&a); /* fresh count, no step yet */
    CHECK_EQ(h_cmd(&a, CTL017_OP_MOVE_TO_STOP, 2), CTL017_RESULT_RECOVERY);
    h_tick(&a);
    CHECK(h_drive_off(&a));
    CHECK(!a.out.homed);
    CHECK(a.invalidate_seen >= 1);

    /* (a') idle before the standstill quiet time is over. */
    H b;
    h_init(&b);
    homed_at(&b, 0);
    CHECK_EQ(h_cmd(&b, CTL017_OP_MOVE_TO_STOP, 1), 0);
    h_until_idle(&b, 60000);
    CHECK(b.out.homed);
    uint32_t inv0 = b.invalidate_seen;
    b.plant_hall_offset += 1;
    h_tick(&b);
    CHECK(!b.out.homed);
    CHECK(b.invalidate_seen > inv0);

    /* (b) abnormal coast: supply loss stops with INH low; edges while the
     * column coasts invalidate the position. */
    H c;
    enter(&c, ST_MOVE_UP);
    CHECK(c.out.homed);
    c.v.motor_power_present = false;
    h_tick(&c);
    CHECK(h_drive_off(&c));
    CHECK(c.core.abnormal);
    uint32_t inv1 = c.invalidate_seen;
    c.plant_hall_offset += 2;
    h_tick(&c);
    CHECK(!c.out.homed);
    CHECK(c.invalidate_seen > inv1);
    c.v.motor_power_present = true;
    h_run(&c, 3000);
    CHECK_EQ(h_cmd(&c, CTL017_OP_MOVE_TO_STOP, 0), CTL017_RESULT_RECOVERY);

    /* (c) neutral before a reversal: active phase, both INH low. */
    H d;
    h_init(&d);
    homed_at(&d, 0);
    CHECK_EQ(h_cmd(&d, CTL017_OP_MOVE_TO_STOP, 2), 0);
    h_run(&d, 400);
    CHECK_EQ(h_cmd(&d, CTL017_OP_STOP, 0), 0);
    h_until_idle(&d, 60000); /* braked stop over: neutral time starts now */
    CHECK(d.out.homed);
    CHECK_EQ(h_cmd(&d, CTL017_OP_MOVE_TO_STOP, 0), 0); /* reversal: down */
    h_tick(&d);
    CHECK(h_drive_off(&d)); /* in the neutral time */
    CHECK(d.core.phase == CTL017_PH_MOVE);
    uint32_t inv2 = d.invalidate_seen;
    d.plant_hall_offset -= 1;
    h_tick(&d);
    CHECK(!d.out.homed);
    CHECK(d.invalidate_seen > inv2);
    h_run(&d, 3000);
    CHECK(h_drive_off(&d));
    CHECK(!d.out.homed); /* the move ends with F02 (position invalid), not homed */
    uint8_t r = h_cmd(&d, CTL017_OP_MOVE_TO_STOP, 1);
    CHECK(r == CTL017_RESULT_FAULT_ACTIVE || r == CTL017_RESULT_RECOVERY);
}

static void test_hall_large_counts(void)
{
    /* The core works on the monitor's extended signed 32-bit count (the
     * 16/32-bit TIM5 counter rollover is extended in the monitor and tested
     * in tests/ctl017/test_monitor.c). Large absolute counts give the same
     * deltas. */
    H h;
    h_init(&h);
    h.plant_hall_offset = 0x7FFFF000LL - 5000;
    h.v.hall_count = h_hall(&h);
    h.core.hall_seen = false;
    CHECK(h_home(&h));
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 2), 0);
    h_until_idle(&h, 30000);
    CHECK_EQ(h.out.faults, 0);
    CHECK(abs(h_pos_um(&h) - h.p.stop_pos_um[2]) <= 2000);
}

static void test_overrun_and_clock(void)
{
    H h;
    enter(&h, ST_MOVE_UP);
    h.overrun = true;
    h_tick(&h);
    CHECK(h_drive_off(&h));
    CHECK((h.out.faults & CTL017_FAULT_F07_SUPERVISION) != 0u);
    H c;
    enter(&c, ST_HOME_DOWN);
    c.clock_backwards = true;
    h_tick(&c);
    CHECK(h_drive_off(&c));
    CHECK((c.out.faults & CTL017_FAULT_F07_SUPERVISION) != 0u);
    H s;
    h_init(&s);
    s.clock_backwards = true;
    CHECK_EQ(h_cmd(&s, CTL017_OP_START_HOMING, 0), CTL017_RESULT_HEARTBEAT_STALE);
}

static void test_standstill_timeout_f08(void)
{
    H h;
    enter(&h, ST_MOVE_UP);
    CHECK_EQ(h_cmd(&h, CTL017_OP_STOP, 0), 0);
    /* The column keeps moving (back-driven) after the stop. */
    for (int i = 0; i < 600; i++) {
        h.pos_nm += 20000;
        h_tick(&h);
    }
    CHECK((h.out.faults & CTL017_FAULT_F08_STANDSTILL) != 0u);
    CHECK(h_drive_off(&h)); /* F08 turns braking into INH low */
    CHECK(!h.out.homed);
}

/* ---- core-side position invalidation (review of #26) -------------------- */

/* The monitor stand-in keeps position_valid (hold_valid). The core must still
 * drop homed itself, request the invalidation, refuse moves with 10 and not
 * get homed back from CLEAR_FAULT or from the still-valid monitor flag. Only
 * START_HOMING restores it. */
static void expect_core_invalidated(H *h, uint16_t cleared_fault, uint32_t inv_before)
{
    CHECK(h_drive_off(h));
    /* Review item 12: compared with the count just before the injection. */
    CHECK(h->invalidate_seen > inv_before);
    CHECK(h->v.position_valid); /* the monitor did not drop it: the core did */
    CHECK(!h->core.homed);
    CHECK(!h->out.homed);
    CHECK(h->out.recovery_required);
    h_until_idle(h, 3000);
    h_run(h, 60);
    CHECK(h_drive_off(h));
    CHECK(!h->out.homed);
    /* A latched core fault (F03/F04/F08) answers 3 before 6 (admission order). */
    uint8_t pre = (cleared_fault != 0u) ? CTL017_RESULT_FAULT_ACTIVE : CTL017_RESULT_RECOVERY;
    CHECK_EQ(h_cmd(h, CTL017_OP_MOVE_TO_STOP, 2), pre);
    CHECK_EQ(h_cmd(h, CTL017_OP_MOVE_TO_STOP, 0), pre);
    h->v.faults = 0; /* monitor CLEAR_FAULT */
    CHECK_EQ(h->ops.clear_faults(h->ops.ctx, h_in(h)) & cleared_fault, 0);
    h_run(h, 200);
    CHECK(h->v.position_valid);
    CHECK(!h->out.homed);
    CHECK(h->out.recovery_required);
    CHECK_EQ(h_cmd(h, CTL017_OP_MOVE_TO_STOP, 2), CTL017_RESULT_RECOVERY);
    uint32_t before = h->enable_ms;
    h_run(h, 300);
    CHECK_EQ(h->enable_ms, before);
    h->hold_valid = false;
    CHECK(h_home(h)); /* only START_HOMING recovers */
    CHECK_EQ(h_cmd(h, CTL017_OP_MOVE_TO_STOP, 2), 0);
}

static void test_core_invalidates_without_monitor(void)
{
    /* F02 stall. With the default 100 ms rate window the rate check trips
     * before the 200 ms stall check; a wider window makes the stall branch
     * the one that fires (checked: stops_on_supervision and the timing). */
    H a;
    enter(&a, ST_MOVE_UP);
    a.hold_valid = true;
    a.p.hall_window_ms = 1000;
    a.core.win_start = a.now;
    uint32_t inv_a = a.invalidate_seen;
    a.stuck = true;
    uint64_t last_change = a.core.last_hall_change;
    uint64_t win_end = a.core.win_start + a.p.hall_window_ms;
    uint64_t trip = 0;
    for (int i = 0; i < 2000 && h_driving(&a); i++) {
        h_tick(&a);
        if (!h_driving(&a) && trip == 0u) {
            trip = a.now;
        }
    }
    /* Review item 12: the stall branch trips at last_hall_change + stall_ms
     * exactly, before the rate window closes. */
    CHECK_EQ(a.core.last_hall_change, last_change);
    CHECK_EQ(trip, last_change + a.p.stall_ms);
    CHECK(trip < win_end);
    CHECK(a.f02_seen > 0u);
    CHECK_EQ(a.core.stops_on_supervision, 1u);
    a.stuck = false;
    expect_core_invalidated(&a, 0u, inv_a);

    /* F02 wrong direction */
    H b;
    enter(&b, ST_MOVE_UP);
    b.hold_valid = true;
    uint32_t inv_b = b.invalidate_seen;
    b.invert = -1;
    for (int i = 0; i < 200 && h_driving(&b); i++) {
        h_tick(&b);
    }
    CHECK(b.f02_seen > 0u);
    b.invert = 1;
    expect_core_invalidated(&b, 0u, inv_b);

    /* F02 implausible rate (too fast) */
    H c;
    enter(&c, ST_MOVE_UP);
    c.hold_valid = true;
    uint32_t inv_c = c.invalidate_seen;
    c.p.hall_nm_per_count = H_UM_PER_COUNT * 1000;
    for (int i = 0; i < 200 && h_driving(&c); i++) {
        c.plant_hall_offset += 1;
        h_tick(&c);
    }
    CHECK(c.f02_seen > 0u);
    expect_core_invalidated(&c, 0u, inv_c);

    /* F03 overcurrent */
    H d;
    enter(&d, ST_MOVE_UP);
    d.hold_valid = true;
    uint32_t inv_d = d.invalidate_seen;
    d.current_ma = 6000;
    for (int i = 0; i < 500 && h_driving(&d); i++) {
        h_tick(&d);
    }
    CHECK((d.out.faults & CTL017_FAULT_F03_OVERCURRENT) != 0u);
    d.current_ma = 2000;
    expect_core_invalidated(&d, CTL017_FAULT_F03_OVERCURRENT, inv_d);

    /* F04 travel timeout */
    H e;
    enter(&e, ST_MOVE_UP);
    e.hold_valid = true;
    uint32_t inv_e = e.invalidate_seen;
    e.p.travel_timeout_factor_pct = 100;
    e.p.travel_timeout_margin_ms = 1;
    e.core.travel_limit_ms = 500;
    h_run(&e, 200);
    CHECK((e.out.faults & CTL017_FAULT_F04_TIMEOUT) != 0u);
    expect_core_invalidated(&e, CTL017_FAULT_F04_TIMEOUT, inv_e);

    /* F08 no standstill after a stop */
    H f;
    enter(&f, ST_MOVE_UP);
    f.hold_valid = true;
    uint32_t inv_f = f.invalidate_seen;
    CHECK_EQ(h_cmd(&f, CTL017_OP_STOP, 0), 0);
    for (int i = 0; i < 600; i++) {
        f.pos_nm += 20000;
        h_tick(&f);
    }
    CHECK((f.out.faults & CTL017_FAULT_F08_STANDSTILL) != 0u);
    expect_core_invalidated(&f, CTL017_FAULT_F08_STANDSTILL, inv_f);

    /* Hall edge at confirmed standstill with the bridge off */
    H g;
    h_init(&g);
    homed_at(&g, 1);
    g.hold_valid = true;
    uint32_t inv_g = g.invalidate_seen;
    g.pos_nm += 300000;
    h_run(&g, 5);
    CHECK_EQ(g.core.hall_at_rest_events, 1);
    expect_core_invalidated(&g, 0u, inv_g);
}

/* ---- drive truth table rows (S2) ---------------------------------------- */

static void test_truth_table_rows(void)
{
    ctl017_drive_req_t d;
    ctl017_ifx007t_pins_t p;
    /* row 1/2: reset, disabled, idle */
    memset(&d, 0, sizeof(d));
    p = ctl017_ifx007t_map(&d);
    CHECK(!p.inh_u && !p.inh_v && !p.in_u_permille && !p.in_v_permille);
    /* row 3: up */
    d.enable = true;
    d.dir = 1;
    d.duty_permille = 600;
    p = ctl017_ifx007t_map(&d);
    CHECK(p.inh_u && p.inh_v && p.in_u_permille == 600 && p.in_v_permille == 0);
    /* row 4: down */
    d.dir = -1;
    p = ctl017_ifx007t_map(&d);
    CHECK(p.inh_u && p.inh_v && p.in_u_permille == 0 && p.in_v_permille == 600);
    /* row 6: brake */
    d.brake = true;
    p = ctl017_ifx007t_map(&d);
    CHECK(p.inh_u && p.inh_v && !p.in_u_permille && !p.in_v_permille);
    /* invalid requests map to off */
    d.brake = false;
    d.duty_permille = 1001;
    p = ctl017_ifx007t_map(&d);
    CHECK(!p.inh_u && !p.inh_v);
    d.duty_permille = 500;
    d.dir = 0;
    p = ctl017_ifx007t_map(&d);
    CHECK(!p.inh_u && !p.inh_v);
    d.enable = false;
    d.dir = 1;
    p = ctl017_ifx007t_map(&d);
    CHECK(!p.inh_u && !p.inh_v && !p.in_u_permille);
}

static void test_ramp_and_neutral(void)
{
    H h;
    h_init(&h);
    h.pos_nm = -500000;
    h_tick(&h);
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), 0);
    h_tick(&h);
    CHECK(h.out.drive.duty_permille < 50u); /* ramp starts near 0 */
    h_run(&h, h.p.motion.ramp_ms);
    CHECK_EQ(h.out.drive.duty_permille, h.p.duty_homing_permille);
    /* back-off up, then down: at least neutral_ms of INH low between. */
    uint32_t off = 0, max_off = 0;
    int8_t last = 1;
    bool reversed = false;
    for (int i = 0; i < 20000 && h.out.busy; i++) {
        h_tick(&h);
        if (h_drive_off(&h)) {
            off++;
        } else if (h_driving(&h)) {
            if (h.out.drive.dir != last) {
                reversed = true;
                max_off = off;
                last = h.out.drive.dir;
            }
            off = 0;
        }
    }
    CHECK(reversed);
    CHECK(max_off >= h.p.motion.neutral_ms);
    CHECK(!h.reversal_without_neutral);
}

static void test_reversal_after_stop_waits_neutral(void)
{
    H h;
    enter(&h, ST_MOVE_UP);
    CHECK_EQ(h_cmd(&h, CTL017_OP_STOP, 0), 0);
    h_until_idle(&h, 2000);
    /* Immediately command a down move: neutral before the reversal. */
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 0), 0);
    uint32_t off = 0;
    while (!h_driving(&h) && off < 1000) {
        h_tick(&h);
        off++;
    }
    CHECK(off >= h.p.motion.neutral_ms);
    CHECK(h.out.drive.dir < 0);
    CHECK(!h.reversal_without_neutral);
}

static void test_brake_only_when_allowed(void)
{
    /* Arrival brakes; stop_mode_brake off coasts with INH low. */
    H h;
    enter(&h, ST_MOVE_UP);
    h.p.stop_mode_brake = false;
    CHECK_EQ(h_cmd(&h, CTL017_OP_STOP, 0), 0);
    h_tick(&h);
    CHECK(h_drive_off(&h));
    /* A latched monitor fault forbids braking on a later STOP. */
    H f;
    enter(&f, ST_MOVE_UP);
    f.v.faults = CTL017_FAULT_F09_STOP_SENSORS;
    h_tick(&f);
    CHECK(h_drive_off(&f));
    CHECK_EQ(h_cmd(&f, CTL017_OP_STOP, 0), 0);
    h_tick(&f);
    CHECK(h_drive_off(&f)); /* stays abnormal, no braking */
}

/* ---- review item 4: losses win in STOPPING and the homing pause --------- */

/* Keep the Hall count changing (column still coasting) so the stop does not
 * reach standstill by itself. */
static void h_jiggle(H *h, uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        h->plant_hall_offset += (h->now % 2u) ? 1 : -1;
        h_tick(h);
    }
}

typedef enum { L_PERMIT, L_GEN, L_LINK, L_KEEPALIVE, L_SUPPLY, L_N } loss_t;

static void apply_loss(H *h, loss_t l)
{
    switch (l) {
    case L_PERMIT: h->permit.valid = false; break;
    case L_GEN: h->permit.generation++; break;
    case L_LINK: h->link_ok = false; break;
    case L_KEEPALIVE: h->keepalive_on = false; break;
    case L_SUPPLY: h->v.motor_power_present = false; break;
    default: break;
    }
}

static void test_loss_wins_in_stopping(void)
{
    static const uint8_t want[L_N] = {CTL017_RESULT_NO_PERMIT, CTL017_RESULT_NO_PERMIT, CTL017_RESULT_HEARTBEAT_STALE,
                                      CTL017_RESULT_HEARTBEAT_STALE, CTL017_RESULT_MOTOR_POWER};
    for (int l = 0; l < L_N; l++) {
        for (int pause = 0; pause < 2; pause++) {
            H h;
            if (pause) {
                enter(&h, ST_HOME_PAUSE); /* STOPPING with the homing continuation */
            } else {
                enter(&h, ST_MOVE_UP);
                CHECK_EQ(h_cmd(&h, CTL017_OP_STOP, 0), 0);
                h_tick(&h);
                CHECK(h_braking(&h)); /* healthy commanded stop brakes */
            }
            CHECK(h.core.phase == CTL017_PH_STOPPING);
            apply_loss(&h, (loss_t)l);
            if (l == L_KEEPALIVE) {
                uint64_t ka = h.core.last_keepalive;
                while (h.now < ka + 299u) {
                    h_jiggle(&h, 1);
                }
                CHECK(h.core.phase == CTL017_PH_STOPPING);
                CHECK(!h.core.abnormal); /* +299 ms: still inside the deadline */
                h_jiggle(&h, 1);         /* +300 ms */
            } else {
                h_jiggle(&h, 1);
            }
            /* Loss wins: INH low at once (no brake), continuation gone. */
            CHECK(h_drive_off(&h));
            CHECK(h.core.abnormal);
            CHECK(h.core.after_stop == CTL017_PH_IDLE);
            CHECK_EQ(h.out.async_result, want[l]);
            bool f07 = (h.out.faults & CTL017_FAULT_F07_SUPERVISION) != 0u;
            CHECK_EQ(f07, l == L_LINK || l == L_KEEPALIVE);
            /* Latched: restoring the input does not bring the brake or the
             * homing back. */
            h.permit.valid = true;
            h.link_ok = true;
            h.keepalive_on = true;
            h.v.motor_power_present = true;
            uint32_t before = h.enable_ms;
            for (int i = 0; i < 3000; i++) {
                h_tick(&h);
                CHECK(h_drive_off(&h));
            }
            CHECK_EQ(h.enable_ms, before);
            CHECK(!h.out.busy);
            CHECK(h.core.phase == CTL017_PH_IDLE);
        }
    }
}

/* A repeated STOP never postpones the standstill timeout (F08). */
static void test_repeated_stop_keeps_deadline(void)
{
    H h;
    enter(&h, ST_MOVE_UP);
    CHECK_EQ(h_cmd(&h, CTL017_OP_STOP, 0), 0);
    uint64_t t0 = h.now;
    while (h.now < t0 + h.p.standstill_timeout_ms - 1u) {
        h_jiggle(&h, 1);
        if ((h.now - t0) % 100u == 0u) {
            CHECK_EQ(h_cmd(&h, CTL017_OP_STOP, 0), 0); /* new seq STOP, again */
        }
    }
    CHECK_EQ(h.out.faults & CTL017_FAULT_F08_STANDSTILL, 0);
    h_jiggle(&h, 2);
    CHECK((h.out.faults & CTL017_FAULT_F08_STANDSTILL) != 0u);
    CHECK(h_drive_off(&h));
    /* STOP during the homing pause cancels the continuation, same deadline. */
    H g;
    enter(&g, ST_HOME_PAUSE);
    uint64_t s0 = g.core.phase_start;
    h_jiggle(&g, 10);
    CHECK_EQ(h_cmd(&g, CTL017_OP_STOP, 0), 0);
    CHECK(g.core.after_stop == CTL017_PH_IDLE);
    CHECK_EQ(g.core.phase_start, s0);
    uint32_t before = g.enable_ms;
    h_run(&g, 3000);
    CHECK_EQ(g.enable_ms, before);
}

/* Review item 10: with the board's bridge driver unusable, every motion
 * command is refused with 13, the diagnostic names the driver, and the
 * output stays off. */
static void test_driver_fault_refuses(void)
{
    H h;
    h_init(&h);
    h.driver_fault = true;
    h_tick(&h);
    CHECK_EQ(h.out.diag_cfg_missing, CTL017_CFG_DRIVER);
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_NOT_AVAILABLE);
    CHECK_EQ(h_cmd(&h, CTL017_OP_MOVE_TO_STOP, 1), CTL017_RESULT_NOT_AVAILABLE);
    CHECK_EQ(h_cmd(&h, CTL017_OP_STOP, 0), 0);
    h_run(&h, 500);
    CHECK(h_drive_off(&h));
    CHECK_EQ(h.enable_ms, 0u);
}

/* Deploy configuration: braking on a healthy commanded stop is required. */
static void test_brake_required_by_config(void)
{
    H h;
    h_init(&h);
    h.p.stop_mode_brake = false;
    CHECK(ctl017_motion_config_check(&h.p, 300) == CTL017_CFG_DRIVE);
    h_tick(&h);
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_NOT_AVAILABLE);
    h.p.stop_mode_brake = true;
    CHECK(ctl017_motion_config_check(&h.p, 300) == CTL017_CFG_OK);
}

/* ---- operating-duty supervisor (S8, OD-4) ------------------------------- */

static void duty_on(H *h)
{
    h->p.motion.duty_supervisor = 1;
    h->p.motion.duty_window_s = 60;
    h->p.motion.duty_on_max_s = 6; /* 10 % of 60 s, test values (OD-4) */
}

static void test_duty_supervisor(void)
{
    H h;
    h_init(&h);
    duty_on(&h);
    /* Review item 8: after a reset the history is unknown, so a full
     * window of cooldown comes first. Homing is not exempt. */
    h_tick(&h);
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_NOT_AVAILABLE);
    h_run(&h, 59000);
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_NOT_AVAILABLE);
    h_run(&h, 1100);
    CHECK(h_home(&h));
    uint32_t moves = 0;
    uint8_t r = 0;
    for (int k = 0; k < 40; k++) {
        r = h_cmd(&h, CTL017_OP_MOVE_TO_STOP, (uint8_t)((k % 2) ? 0 : 2));
        if (r != 0u) {
            break;
        }
        moves++;
        h_until_idle(&h, 30000);
        h_run(&h, 60);
        if (!h.out.homed) {
            break;
        }
    }
    /* Driving never exceeds the budget; braking time is charged as well
     * (conservative), so only the final braked stop can go past it. */
    CHECK(h.enable_ms <= 6000u);
    CHECK(ctl017_motion_duty_on_ms(&h.core) >= h.enable_ms);
    CHECK(ctl017_motion_duty_on_ms(&h.core) <= 6000u + h.p.standstill_timeout_ms);
    CHECK(r == CTL017_RESULT_NOT_AVAILABLE || !h.out.homed);
    CHECK(moves < 40u);
    /* After the window frees up, moves are allowed again. */
    h_run(&h, 61000);
    if (!h.out.homed) {
        CHECK(h_home(&h));
    }
    CHECK(ctl017_motion_duty_on_ms(&h.core) < 6000u);

    /* A reset forgets the history: full cooldown again. */
    h.ops.reset(h.ops.ctx, (uint32_t)h.now);
    h_tick(&h);
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), CTL017_RESULT_NOT_AVAILABLE);
}

/* Review item 8: a late step charges the whole elapsed time, and the budget
 * is enforced before the output is applied. */
static void test_duty_conservative(void)
{
    H h;
    h_init(&h);
    duty_on(&h);
    h_tick(&h);
    h_run(&h, 60100); /* reset cooldown */
    CHECK_EQ(h_cmd(&h, CTL017_OP_START_HOMING, 0), 0);
    h_run(&h, 50);
    CHECK(h.out.drive.enable);
    uint32_t before = ctl017_motion_duty_on_ms(&h.core);
    h.now += 250; /* the loop was delayed by 250 ms (plant did not move) */
    h.keepalive_on = true;
    h.ops.keepalive(h.ops.ctx, h_in(&h));
    h_tick(&h);
    CHECK(ctl017_motion_duty_on_ms(&h.core) >= before + 251u);
    /* Budget almost gone: the step that exhausts it never drives. */
    H g;
    h_init(&g);
    duty_on(&g);
    h_tick(&g);
    h_run(&g, 60100);
    CHECK_EQ(h_cmd(&g, CTL017_OP_START_HOMING, 0), 0);
    uint32_t drive_ticks = 0;
    for (int i = 0; i < 20000 && g.core.phase != CTL017_PH_IDLE; i++) {
        h_tick(&g);
        if (g.out.drive.enable && !g.out.drive.brake) {
            drive_ticks++;
        }
        CHECK(!(g.out.drive.enable && ctl017_motion_duty_on_ms(&g.core) >= 6000u && !g.out.drive.brake));
    }
    CHECK(drive_ticks <= 6000u);
}

/* Review item 8: the deploy profile cannot turn supervision off or set it
 * to 100 %. */
static void test_duty_deploy_rules(void)
{
    H h;
    h_init(&h);
    CHECK(ctl017_motion_config_check(&h.p, 300) == CTL017_CFG_OK); /* off (2) is fine off-deploy */
    CHECK(ctl017_motion_config_check_profile(&h.p, 300, true) == CTL017_CFG_DUTY);
    duty_on(&h);
    CHECK(ctl017_motion_config_check_profile(&h.p, 300, true) == CTL017_CFG_OK);
    h.p.motion.duty_on_max_s = h.p.motion.duty_window_s; /* 100 % */
    CHECK(ctl017_motion_config_check(&h.p, 300) == CTL017_CFG_OK);
    CHECK(ctl017_motion_config_check_profile(&h.p, 300, true) == CTL017_CFG_DUTY);
    /* The core in deploy mode refuses with 13, and keeps the mode across a
     * reset. */
    H d;
    h_init(&d);
    ctl017_motion_core_set_deploy(&d.core, true);
    d.ops.reset(d.ops.ctx, (uint32_t)d.now);
    CHECK(d.core.deploy);
    h_tick(&d);
    CHECK_EQ(h_cmd(&d, CTL017_OP_START_HOMING, 0), CTL017_RESULT_NOT_AVAILABLE);
    CHECK_EQ(d.out.diag_cfg_missing, CTL017_CFG_DUTY);
}

int main(void)
{
    RUN(test_reset_state);
    RUN(test_config_incomplete_refuses);
    RUN(test_config_inconsistent);
    RUN(test_home_between_switches);
    RUN(test_home_on_lower_switch);
    RUN(test_home_on_upper_switch_stroke_check);
    RUN(test_home_both_switches);
    RUN(test_home_needs_permit_and_power);
    RUN(test_f2_no_permit_precedes_link);
    RUN(test_all_six_moves_and_noop);
    RUN(test_move_refusals);
    RUN(test_stop_in_every_state);
    RUN(test_permit_loss_in_every_state);
    RUN(test_keepalive_missing);
    RUN(test_heartbeat_missing);
    RUN(test_motor_power_loss_and_return);
    RUN(test_stall_invalidates_position);
    RUN(test_stall_at_start);
    RUN(test_wrong_direction);
    RUN(test_implausible_rate);
    RUN(test_travel_timeout);
    RUN(test_overcurrent);
    RUN(test_adc_invalid);
    RUN(test_monitor_fault_during_move);
    RUN(test_f05_homing_recovers);
    RUN(test_hall_faults_block_homing);
    RUN(test_hall_edge_at_rest);
    RUN(test_off_drive_hall_edges);
    RUN(test_hall_large_counts);
    RUN(test_overrun_and_clock);
    RUN(test_standstill_timeout_f08);
    RUN(test_core_invalidates_without_monitor);
    RUN(test_truth_table_rows);
    RUN(test_ramp_and_neutral);
    RUN(test_reversal_after_stop_waits_neutral);
    RUN(test_brake_only_when_allowed);
    RUN(test_loss_wins_in_stopping);
    RUN(test_repeated_stop_keeps_deadline);
    RUN(test_brake_required_by_config);
    RUN(test_driver_fault_refuses);
    RUN(test_duty_supervisor);
    RUN(test_duty_conservative);
    RUN(test_duty_deploy_rules);
    TEST_MAIN_END();
}
