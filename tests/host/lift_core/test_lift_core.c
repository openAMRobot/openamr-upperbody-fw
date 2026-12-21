/* SPDX-License-Identifier: MIT */
/* Host tests of the lift core against scripted hardware (fake_hw.h) and the shipped configuration. */
#include "test_harness.h"

#include "fake_hw.h"
#include "oamr_lift_config.h"

#include <stddef.h>

static fake_hw_t hw;
static lift_core_t core;
static lift_link_view_t link;
static uint32_t now;
static bool blocked;    /* the lift cannot move (end, jam) */
static uint8_t keep_seq; /* the run kept alive by run_ms(); 0 = none */
static uint8_t keep_op;
static uint8_t keep_stop;
static uint8_t next_seq;

#define COUNTS_PER_MM 5 /* 1 / 0.2092, rounded up: enough counts for 1 mm */

static void setup_at(uint32_t t)
{
    lift_hw_t h = fake_hw_bind(&hw);

    now = t;
    blocked = false;
    keep_seq = 0u;
    next_seq = 1u;
    link.clock_ok = true;
    link.link_ok = true;
    link.permit_valid = true;
    link.permit_generation = 1u;
    lift_core_init(&core, &oamr_lift_config, &h, now);
}

static lift_status_t status(void)
{
    lift_status_t s;
    lift_core_status(&core, &s);
    return s;
}

/* One millisecond: the scripted lift moves one count every 5 ms while driven, then the core steps. */
static void step_cmd(const lift_cmd_t *cmd)
{
    now++;
    if (!blocked && (now % 5u) == 0u) {
        if (hw.applied == LIFT_MOTOR_UP) {
            hw.pos.count++;
        } else if (hw.applied == LIFT_MOTOR_DOWN) {
            hw.pos.count--;
        }
    }
    lift_core_step(&core, now, &link, cmd);
}

static void run_ms(uint32_t ms)
{
    uint32_t i;

    for (i = 0u; i < ms; ++i) {
        if (keep_seq != 0u && (now % 100u) == 0u) {
            const lift_cmd_t rep = {LIFT_CMD_REPEAT, keep_seq, keep_op, keep_stop};
            step_cmd(&rep);
        } else {
            step_cmd(NULL);
        }
    }
}

/* The full rest after init (the duty has no history over a reset). */
static void rest(void)
{
    uint32_t i;

    for (i = 0u; i < 541u; ++i) {
        now += 1000u;
        lift_core_step(&core, now, &link, NULL);
    }
}

static uint8_t send(lift_cmd_kind_t kind, uint8_t seq, uint8_t op, uint8_t stop_id)
{
    const lift_cmd_t c = {kind, seq, op, stop_id};

    step_cmd(&c);
    return status().cmd_result;
}

static uint8_t command(uint8_t op, uint8_t stop_id)
{
    const uint8_t seq = next_seq++;
    const uint8_t r = send(LIFT_CMD_NEW, seq, op, stop_id);

    if (r == LIFT_RESULT_OK && (op == LIFT_OP_MOVE_TO_STOP || op == LIFT_OP_START_HOMING)) {
        keep_seq = seq;
        keep_op = op;
        keep_stop = stop_id;
    }
    return r;
}

static void wait_phase(lift_phase_t phase, uint32_t max_ms)
{
    uint32_t i;

    for (i = 0u; i < max_ms && core.phase != phase; ++i) {
        run_ms(1u);
    }
}

/* Homing from wherever the scripted lift is: down until blocked (the test sets the cut-off), back off, idle. */
static void home_at_cutoff(void)
{
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    CHECK(hw.applied == LIFT_MOTOR_DOWN);
    run_ms(50u);
    blocked = true;
    hw.verdict = LIFT_END_REACHED;
    run_ms(1u);
    CHECK(core.phase == LIFT_PHASE_HOME_PAUSE);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    hw.verdict = LIFT_END_NONE;
    blocked = false;
    wait_phase(LIFT_PHASE_HOME_UP, 1000u);
    CHECK(hw.applied == LIFT_MOTOR_UP);
    wait_phase(LIFT_PHASE_STOPPING, 2000u);
    CHECK(hw.applied == LIFT_MOTOR_BRAKE);
    wait_phase(LIFT_PHASE_IDLE, 2000u);
    keep_seq = 0u;
}

static void ready_homed(void)
{
    setup_at(1000u);
    hw.pos.count = 300;
    rest();
    home_at_cutoff();
}

/* ---- requirement 3: homing on the internal cut-off ---------------------------------------------- */

static void test_home_mid_stroke(void)
{
    int32_t cutoff;

    setup_at(1000u);
    hw.pos.count = 500;
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    CHECK(status().state == LIFT_STATE_HOMING);
    run_ms(200u);
    CHECK(!status().homed);
    blocked = true;
    hw.verdict = LIFT_END_REACHED;
    cutoff = hw.pos.count;
    run_ms(1u);
    CHECK(!status().homed); /* the cut-off alone is a candidate */
    hw.verdict = LIFT_END_NONE;
    blocked = false;
    wait_phase(LIFT_PHASE_IDLE, 5000u);
    CHECK(status().homed);
    CHECK(status().state == LIFT_STATE_IDLE);
    CHECK(core.home_count == cutoff);
    CHECK(status().position_um >= 5000 && status().position_um < 6000);
    CHECK(status().at_stop && status().stop_id == 0u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_home_bottom_start(void)
{
    setup_at(1000u);
    hw.pos.count = 7;
    rest();
    blocked = true;  /* already at the bottom: driving down does nothing */
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    run_ms(299u);
    hw.verdict = LIFT_END_REACHED; /* no edge ever: the end stop decides from silence and current */
    run_ms(1u);
    CHECK(core.phase == LIFT_PHASE_HOME_PAUSE);
    CHECK(core.cutoff_count == 7);
    hw.verdict = LIFT_END_NONE;
    blocked = false;
    wait_phase(LIFT_PHASE_IDLE, 5000u);
    CHECK(status().homed);
    CHECK(core.home_count == 7);
}

static void test_home_open_lead_no_home(void)
{
    /* An open lead looks like the cut-off going down; the back-off up does not conduct either. */
    setup_at(1000u);
    rest();
    blocked = true;
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    hw.verdict = LIFT_END_REACHED;
    run_ms(1u);
    wait_phase(LIFT_PHASE_HOME_UP, 1000u);
    CHECK(hw.applied == LIFT_MOTOR_UP);
    run_ms(300u);
    CHECK(core.phase == LIFT_PHASE_STOPPING || core.phase == LIFT_PHASE_IDLE);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK((status().faults & LIFT_FAULT_CUTOFF) != 0u);
    CHECK(!status().homed);
}

static void test_home_backoff_needs_upward_travel(void)
{
    /* Up driven, no verdict, but the Hall count does not rise: no reference, timeout fault. */
    setup_at(1000u);
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    blocked = true;
    hw.verdict = LIFT_END_REACHED;
    run_ms(1u);
    hw.verdict = LIFT_END_NONE;
    wait_phase(LIFT_PHASE_HOME_UP, 1000u);
    run_ms(5000u);
    CHECK(!status().homed);
    CHECK((status().faults & LIFT_FAULT_TIMEOUT) != 0u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_home_refused_leaves_unhomed(void)
{
    ready_homed();
    CHECK(status().homed);
    link.permit_valid = false;
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NO_PERMIT);
    CHECK(status().homed); /* refused: nothing happened */
    link.permit_valid = true;
    hw.sup.vs_mv = 0u;
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NO_MOTOR_POWER);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_home_aborted_leaves_unhomed(void)
{
    ready_homed();
    run_ms(600000u / 1000u);
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    CHECK(!status().homed); /* the old reference is gone as soon as homing starts */
    run_ms(100u);
    CHECK(command(LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    keep_seq = 0u;
    wait_phase(LIFT_PHASE_IDLE, 3000u);
    CHECK(!status().homed);
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_NOT_HOMED);
}

static void test_home_power_off_no_home(void)
{
    /* The switched supply goes in the same step as a cut-off verdict: power loss, not a home. */
    setup_at(1000u);
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    run_ms(100u);
    hw.sup.vs_mv = 0u;
    hw.verdict = LIFT_END_REACHED;
    run_ms(1u);
    CHECK(core.phase == LIFT_PHASE_STOPPING);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(status().cmd_result == LIFT_RESULT_NO_MOTOR_POWER);
    hw.sup.vs_mv = 24000u;
    hw.verdict = LIFT_END_NONE;
    run_ms(3000u);
    CHECK(!status().homed);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_home_stall_is_fault(void)
{
    setup_at(1000u);
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    run_ms(100u);
    hw.verdict = LIFT_END_STALL;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK((status().faults & LIFT_FAULT_STALL) != 0u);
    CHECK(!status().homed);
}

/* ---- requirement 4: Alex, 21 Dec ------------------------------------------------------------------ */

static void test_drive_fault_live_and_latched(void)
{
    ready_homed();
    hw.sup.drive_fault = true; /* live */
    run_ms(1u);
    CHECK(status().drive_fault_live);
    CHECK((status().faults & LIFT_FAULT_DRIVE) != 0u); /* latched */
    CHECK(command(LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_CLEAR_REFUSED);
    hw.sup.drive_fault = false;
    run_ms(1u);
    CHECK(!status().drive_fault_live);
    CHECK((status().faults & LIFT_FAULT_DRIVE) != 0u); /* stays until cleared */
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_FAULT);
    CHECK(command(LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_OK);
    CHECK(status().faults == 0u);
    CHECK(!status().homed);
}

static void test_no_move_after_stall_without_home(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(200u);
    hw.verdict = LIFT_END_STALL;
    run_ms(1u);
    hw.verdict = LIFT_END_NONE;
    keep_seq = 0u;
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    wait_phase(LIFT_PHASE_IDLE, 3000u);
    CHECK(command(LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_OK);
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_NOT_HOMED);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_every_fault_drops_reference(void)
{
    static const uint16_t bits[] = {LIFT_FAULT_STALL, LIFT_FAULT_OVERCURRENT, LIFT_FAULT_CUTOFF};
    static const lift_end_verdict_t verdicts[] = {LIFT_END_STALL, LIFT_END_OVERCURRENT, LIFT_END_REACHED};
    size_t i;

    for (i = 0u; i < 3u; ++i) {
        ready_homed();
        CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
        run_ms(50u);
        hw.verdict = verdicts[i];
        run_ms(1u);
        CHECK(hw.applied == LIFT_MOTOR_OFF);
        CHECK((status().faults & bits[i]) != 0u);
        CHECK(!status().homed);
    }
}

static void test_restored_link_never_restarts(void)
{
    ready_homed();
    (void)memset(hw.ever, 0, sizeof(hw.ever));
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(100u);
    link.link_ok = false;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(status().cmd_result == LIFT_RESULT_LINK);
    link.link_ok = true;
    run_ms(2000u); /* the keep-alive repeats of the old command go on */
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(!hw.ever[LIFT_MOTOR_DOWN]);
    CHECK(core.phase == LIFT_PHASE_IDLE);
    CHECK(status().homed); /* a loss is not a fault: the Hall count still holds */
}

static void test_after_reset_needs_fresh_command_and_guards(void)
{
    setup_at(5000u);
    run_ms(1u);
    CHECK(!status().homed);
    CHECK(status().faults == 0u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(send(LIFT_CMD_BASELINE, 9u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_STALE_COMMAND);
    CHECK(send(LIFT_CMD_REPEAT, 9u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_STALE_COMMAND);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(send(LIFT_CMD_NEW, 10u, LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_NOT_HOMED);
    CHECK(send(LIFT_CMD_NEW, 11u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NOT_AVAILABLE); /* duty rest */
    CHECK(!status().duty_allows_start);
    CHECK(!hw.ever[LIFT_MOTOR_UP] && !hw.ever[LIFT_MOTOR_DOWN] && !hw.ever[LIFT_MOTOR_BRAKE]);
}

static void test_baseline_stop_acts(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(50u);
    CHECK(send(LIFT_CMD_BASELINE, 77u, LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    CHECK(hw.applied == LIFT_MOTOR_BRAKE);
}

/* ---- requirement 5 (core side): generation, no replay --------------------------------------------- */

static void test_generation_change_stops_run(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(50u);
    link.permit_generation = 2u; /* withdrawn and granted again between two steps */
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(status().cmd_result == LIFT_RESULT_NO_PERMIT);
    run_ms(2000u); /* repeats of the old command under the new generation */
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(core.phase == LIFT_PHASE_IDLE);
    keep_seq = 0u;
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK); /* a new command does */
    CHECK(hw.applied == LIFT_MOTOR_UP);
}

static void test_refused_command_repeat_after_regrant(void)
{
    ready_homed();
    link.permit_valid = false;
    CHECK(send(LIFT_CMD_NEW, 50u, LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_NO_PERMIT);
    link.permit_valid = true;
    link.permit_generation = 2u;
    CHECK(send(LIFT_CMD_REPEAT, 50u, LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_NO_PERMIT);
    run_ms(10u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_permit_loss_in_every_active_phase(void)
{
    static const lift_phase_t phases[] = {LIFT_PHASE_MOVE, LIFT_PHASE_HOME_DOWN, LIFT_PHASE_HOME_PAUSE, LIFT_PHASE_HOME_UP};
    size_t i;

    for (i = 0u; i < 4u; ++i) {
        ready_homed();
        rest();
        if (phases[i] == LIFT_PHASE_MOVE) {
            CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
        } else {
            CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
            if (phases[i] != LIFT_PHASE_HOME_DOWN) {
                blocked = true;
                hw.verdict = LIFT_END_REACHED;
                run_ms(1u);
                hw.verdict = LIFT_END_NONE;
                blocked = false;
                wait_phase(phases[i], 1000u);
            }
        }
        CHECK(core.phase == phases[i]);
        link.permit_valid = false;
        run_ms(1u);
        CHECK(hw.applied == LIFT_MOTOR_OFF);
        CHECK(core.phase == LIFT_PHASE_STOPPING);
        link.permit_valid = true;
    }
}

/* ---- requirement 6: FW10 review fixes -------------------------------------------------------------- */

static void test_idle_hall_edge_same_step_as_move(void)
{
    ready_homed();
    run_ms(500u);
    hw.pos.count++; /* an edge while the drive is off, sampled in the step that carries the MOVE */
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_NOT_HOMED);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(!status().homed);
}

static void test_home_bad_hall_same_step(void)
{
    setup_at(1000u);
    rest();
    hw.pos.valid = false; /* the Hall supply fails in the very step that carries HOME */
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_HOME_PRECONDITION);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(!hw.ever[LIFT_MOTOR_DOWN]);
}

static void test_samples_before_command(void)
{
    ready_homed();
    hw.n_order = 0u;
    hw.order[0] = '\0';
    (void)command(LIFT_OP_MOVE_TO_STOP, 2u);
    CHECK(strcmp(hw.order, "psem") == 0); /* the run starts from this step's samples */
}

static void test_late_keepalive(void)
{
    /* A repeat at the deadline arrives after the run already expired: it must not refresh it. */
    ready_homed();
    keep_seq = 0u;
    CHECK(send(LIFT_CMD_NEW, 60u, LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(298u);
    CHECK(send(LIFT_CMD_REPEAT, 60u, LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK); /* +299: in time */
    CHECK(hw.applied == LIFT_MOTOR_UP);
    run_ms(299u);
    CHECK(send(LIFT_CMD_REPEAT, 60u, LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_LINK); /* +300 after the last */
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    run_ms(100u);
    CHECK(send(LIFT_CMD_REPEAT, 60u, LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_LINK);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_keepalive_of_other_command_does_not_feed_run(void)
{
    ready_homed();
    keep_seq = 0u;
    CHECK(send(LIFT_CMD_NEW, 70u, LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    CHECK(send(LIFT_CMD_NEW, 71u, LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_BUSY);
    run_ms(150u);
    CHECK(send(LIFT_CMD_REPEAT, 71u, LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_BUSY);
    run_ms(150u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_reset_rest_whatever_the_config(void)
{
    /* No runtime parameter writes exist; a different configuration only comes with a new init (a
     * reset), and every init starts with the full rest, whatever changed. */
    lift_config_t cfg;
    lift_hw_t h = fake_hw_bind(&hw);
    uint32_t field;

    for (field = 0u; field < 4u; ++field) {
        cfg = oamr_lift_config;
        if (field == 1u) {
            cfg.keepalive_ms = 250u;
        } else if (field == 2u) {
            cfg.duty_off_min_ms = 600000u;
        } else if (field == 3u) {
            cfg.stop_timeout_ms = 3000u;
        }
        now = 1000u;
        lift_core_init(&core, &cfg, &h, now);
        lift_core_step(&core, ++now, &link, NULL);
        CHECK(!status().duty_allows_start);
        CHECK(send(LIFT_CMD_NEW, 1u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NOT_AVAILABLE);
        now = 1000u + cfg.duty_off_min_ms - 2u;
        lift_core_step(&core, now, &link, NULL);
        CHECK(send(LIFT_CMD_NEW, 2u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NOT_AVAILABLE);
        CHECK(send(LIFT_CMD_NEW, 3u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    }
}

static void test_stop_position_reported_from_hall(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_OK);
    wait_phase(LIFT_PHASE_STOPPING, 60000u);
    CHECK(hw.applied == LIFT_MOTOR_BRAKE);
    keep_seq = 0u;
    wait_phase(LIFT_PHASE_IDLE, 3000u);
    CHECK(status().cmd_result == LIFT_RESULT_OK);
    CHECK(status().at_stop && status().stop_id == 1u);
    CHECK(status().position_um >= 175000 && status().position_um <= 177000);

    /* braking overshoots by more than the tolerance: reported as missed, with the Hall position */
    rest();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    wait_phase(LIFT_PHASE_STOPPING, 60000u);
    hw.pos.count += 3 * COUNTS_PER_MM;
    keep_seq = 0u;
    wait_phase(LIFT_PHASE_IDLE, 3000u);
    CHECK(status().cmd_result == LIFT_RESULT_STOP_MISSED);
    CHECK(!status().at_stop && status().stop_id == 0xFFu);
    CHECK(status().position_um > 347000);
    CHECK(status().homed);
}

static void test_duty_includes_braking(void)
{
    lift_duty_t d;
    uint32_t t = 0u;
    uint32_t i;

    lift_duty_init(&d, 60000u, 540000u, t);
    CHECK(!lift_duty_allows(&d, 1u));
    t += 539999u;
    lift_duty_account(&d, t, false);
    CHECK(!lift_duty_allows(&d, 1u));
    t += 1u;
    lift_duty_account(&d, t, false);
    CHECK(lift_duty_allows(&d, 60000u));
    for (i = 0u; i < 59999u; ++i) {
        lift_duty_account(&d, ++t, true); /* driving or braking: both energized */
    }
    CHECK(!lift_duty_exhausted(&d));
    CHECK(lift_duty_allows(&d, 1u) && !lift_duty_allows(&d, 2u));
    lift_duty_account(&d, ++t, true);
    CHECK(lift_duty_exhausted(&d));
    t += 539999u;
    lift_duty_account(&d, t, false);
    CHECK(!lift_duty_allows(&d, 1u));
    lift_duty_account(&d, ++t, false);
    CHECK(lift_duty_allows(&d, 60000u));
}

static void test_duty_window_never_over_60s(void)
{
    /* Short runs separated by short pauses: no 600 s window holds more than 60 s energized. */
    static uint8_t on[1800];
    lift_duty_t d;
    uint32_t t;
    uint32_t sum = 0u;
    uint32_t worst = 0u;

    lift_duty_init(&d, 60000u, 540000u, 0u);
    for (t = 1u; t <= 1800u * 1000u; ++t) {
        const bool want = ((t / 1000u) % 7u) < 3u; /* 3 s on, 4 s off, whenever allowed */
        const bool energized = on[(t - 1u) / 1000u] != 0u;

        lift_duty_account(&d, t, energized);
        if ((t % 1000u) == 0u && t / 1000u < 1800u) {
            on[t / 1000u] = (uint8_t)(want && lift_duty_allows(&d, 1000u));
        }
    }
    for (t = 0u; t < 1800u; ++t) {
        sum += on[t];
        if (t >= 600u) {
            sum -= on[t - 600u];
        }
        worst = sum > worst ? sum : worst;
    }
    CHECK(worst <= 60u);
    CHECK(worst >= 57u);
}

static void test_duty_budget_trips_brake_to_off(void)
{
    /* Braking is energized time: a brake that would use up the budget is cut to OFF. */
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(100u);
    CHECK(command(LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    keep_seq = 0u;
    CHECK(hw.applied == LIFT_MOTOR_BRAKE);
    core.duty.used_ms = oamr_lift_config.duty_on_max_ms - 5u;
    run_ms(4u);
    CHECK(hw.applied == LIFT_MOTOR_BRAKE);
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(core.duty.used_ms == oamr_lift_config.duty_on_max_ms);
}

/* ---- requirement 7: outputs ------------------------------------------------------------------------ */

static void test_init_applies_off(void)
{
    setup_at(0u);
    CHECK(hw.applies == 1u && hw.applied == LIFT_MOTOR_OFF);
    CHECK(status().state == LIFT_STATE_INIT);
}

static void test_fault_off_same_step_and_neutral(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(20u);
    hw.pos.valid = false;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK((status().faults & LIFT_FAULT_HALL) != 0u);
    CHECK(status().state == LIFT_STATE_STOPPING || status().state == LIFT_STATE_FAULT);
}

static void test_loss_while_braking_goes_off(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(50u);
    CHECK(command(LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    keep_seq = 0u;
    CHECK(hw.applied == LIFT_MOTOR_BRAKE);
    link.permit_valid = false;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_wrong_direction_is_hall_fault(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    blocked = true;
    hw.pos.count -= 6;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK((status().faults & LIFT_FAULT_HALL) != 0u);
}

static void test_command_codes(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 3u) == LIFT_RESULT_INVALID_STOP);
    CHECK(command(9u, 0u) == LIFT_RESULT_UNKNOWN_OP);
    CHECK(send(LIFT_CMD_CONFLICT, 99u, LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_SEQ_CONFLICT);
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 0u) == LIFT_RESULT_OK); /* already there: no motion */
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    link.clock_ok = false;
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_LINK);
    link.clock_ok = true;
    link.permit_valid = false;
    link.link_ok = false;
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_NO_PERMIT); /* F-2: permit before link */
    link.permit_valid = true;
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_LINK);
    link.link_ok = true;
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_OK);
    CHECK(command(LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_BUSY);
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_BUSY);
}

/* ---- requirement 8: geometry ----------------------------------------------------------------------- */

static void test_geometry(void)
{
    lift_config_t c = oamr_lift_config;

    CHECK(lift_config_valid(&oamr_lift_config));
    CHECK(oamr_lift_config.stop_um[2] - oamr_lift_config.stop_um[0] <= 340000u);
    c.stop_um[0] = 4999u;
    CHECK(!lift_config_valid(&c));
    c = oamr_lift_config;
    c.stop_um[2] = 345001u;
    CHECK(!lift_config_valid(&c));
    c = oamr_lift_config;
    c.stop_um[0] = 0u; /* L1000 / L1175 / L1350 as 0 / 175 / 350 mm */
    c.stop_um[2] = 350000u;
    CHECK(!lift_config_valid(&c));
    c = oamr_lift_config;
    c.stop_um[1] = c.stop_um[0];
    CHECK(!lift_config_valid(&c));
    c = oamr_lift_config;
    c.duty_off_min_ms = 539999u;
    CHECK(!lift_config_valid(&c));
}

static void test_invalid_config_refuses_motion(void)
{
    lift_config_t c = oamr_lift_config;
    lift_hw_t h = fake_hw_bind(&hw);

    c.stop_um[2] = 360000u;
    now = 0u;
    lift_core_init(&core, &c, &h, now);
    now += 600000u;
    lift_core_step(&core, now, &link, NULL);
    CHECK(send(LIFT_CMD_NEW, 1u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NOT_AVAILABLE);
    CHECK(send(LIFT_CMD_NEW, 2u, LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

int main(void)
{
    RUN(test_home_mid_stroke);
    RUN(test_home_bottom_start);
    RUN(test_home_open_lead_no_home);
    RUN(test_home_backoff_needs_upward_travel);
    RUN(test_home_refused_leaves_unhomed);
    RUN(test_home_aborted_leaves_unhomed);
    RUN(test_home_power_off_no_home);
    RUN(test_home_stall_is_fault);
    RUN(test_drive_fault_live_and_latched);
    RUN(test_no_move_after_stall_without_home);
    RUN(test_every_fault_drops_reference);
    RUN(test_restored_link_never_restarts);
    RUN(test_after_reset_needs_fresh_command_and_guards);
    RUN(test_baseline_stop_acts);
    RUN(test_generation_change_stops_run);
    RUN(test_refused_command_repeat_after_regrant);
    RUN(test_permit_loss_in_every_active_phase);
    RUN(test_idle_hall_edge_same_step_as_move);
    RUN(test_home_bad_hall_same_step);
    RUN(test_samples_before_command);
    RUN(test_late_keepalive);
    RUN(test_keepalive_of_other_command_does_not_feed_run);
    RUN(test_reset_rest_whatever_the_config);
    RUN(test_stop_position_reported_from_hall);
    RUN(test_duty_includes_braking);
    RUN(test_duty_window_never_over_60s);
    RUN(test_duty_budget_trips_brake_to_off);
    RUN(test_init_applies_off);
    RUN(test_fault_off_same_step_and_neutral);
    RUN(test_loss_while_braking_goes_off);
    RUN(test_wrong_direction_is_hall_fault);
    RUN(test_command_codes);
    RUN(test_geometry);
    RUN(test_invalid_config_refuses_motion);
    return TEST_END();
}
