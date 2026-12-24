/* SPDX-License-Identifier: MIT */
/* Host tests of the lift core against scripted hardware (fake_hw.h) and the test profile. */
#include "test_harness.h"

#include "fake_hw.h"
#include "lift_test_profile.h"

#include <stddef.h>

static fake_hw_t hw;
static lift_core_t core;
static lift_config_t profile;
static lift_link_view_t link;
static uint32_t now;
static bool blocked;     /* the lift cannot move (end, jam) */
static bool keeping;     /* run_ms() repeats the accepted command every 100 ms */
static lift_cmd_t keep;
static uint8_t next_seq;

#define COUNTS_PER_MM 5 /* 1 / 0.2092, rounded up: enough counts for 1 mm */

static void setup_cfg(const lift_config_t *cfg, uint32_t t)
{
    lift_hw_t h = fake_hw_bind(&hw);

    now = t;
    blocked = false;
    keeping = false;
    next_seq = 1u;
    link.clock_ok = true;
    link.link_ok = true;
    link.permit_valid = true;
    link.permit_generation = 1u;
    lift_core_init(&core, cfg, &h);
    lift_core_step(&core, now, &link, NULL); /* the time origin */
    {
        const lift_cmd_t baseline = {0u, LIFT_OP_STOP, 0u};
        lift_core_step(&core, now, &link, &baseline);
    }
}

static void setup_at(uint32_t t)
{
    profile = lift_test_profile();
    setup_cfg(&profile, t);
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
        step_cmd((keeping && (now % 100u) == 0u) ? &keep : NULL);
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

static uint8_t send(uint8_t seq, uint8_t op, uint8_t stop_id)
{
    const lift_cmd_t c = {seq, op, stop_id};

    step_cmd(&c);
    return status().cmd_result;
}

static uint8_t command(uint8_t op, uint8_t stop_id)
{
    const uint8_t seq = next_seq++;
    const uint8_t r = send(seq, op, stop_id);

    if (r == LIFT_RESULT_OK && (op == LIFT_OP_MOVE_TO_STOP || op == LIFT_OP_START_HOMING)) {
        keeping = true;
        keep.seq = seq;
        keep.op = op;
        keep.stop_id = stop_id;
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

/* Homing from wherever the scripted lift is: down until the cut-off, back off, idle. */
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
    CHECK(!status().homed); /* provisional until standstill */
    wait_phase(LIFT_PHASE_IDLE, 2000u);
    keeping = false;
}

static void ready_homed(void)
{
    setup_at(1000u);
    hw.pos.count = 300;
    run_ms(300u);
    rest();
    home_at_cutoff();
    CHECK(status().homed);
}

/* ---- requirement 3 and M2: homing on the internal cut-off ----------------------------------------- */

static void test_home_mid_stroke(void)
{
    int32_t cutoff;

    setup_at(1000u);
    hw.pos.count = 500;
    run_ms(300u);
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    CHECK(status().state == LIFT_STATE_HOMING);
    run_ms(200u);
    blocked = true;
    hw.verdict = LIFT_END_REACHED;
    cutoff = hw.pos.count;
    run_ms(1u);
    CHECK(!status().homed);
    hw.verdict = LIFT_END_NONE;
    blocked = false;
    wait_phase(LIFT_PHASE_STOPPING, 5000u);
    CHECK(hw.applied == LIFT_MOTOR_BRAKE && !status().homed); /* provisional through the brake */
    wait_phase(LIFT_PHASE_IDLE, 5000u);
    CHECK(status().homed);
    CHECK(status().cmd_result == LIFT_RESULT_OK && status().last_seq == keep.seq);
    CHECK(core.home_count == cutoff);
    CHECK(status().position_um >= 5000 && status().position_um < 6000);
    CHECK(status().at_stop && status().stop_id == 0u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_home_bottom_start(void)
{
    setup_at(1000u);
    hw.pos.count = 7;
    run_ms(300u);
    rest();
    blocked = true;
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    run_ms(299u);
    hw.verdict = LIFT_END_REACHED;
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
    setup_at(1000u);
    rest();
    blocked = true;
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    hw.verdict = LIFT_END_REACHED;
    run_ms(1u);
    wait_phase(LIFT_PHASE_HOME_UP, 1000u);
    CHECK(hw.applied == LIFT_MOTOR_UP);
    run_ms(300u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK((status().faults & LIFT_FAULT_CUTOFF) != 0u);
    CHECK(!status().homed);
}

static void test_home_zero_backoff_current_no_home(void)
{
    /* M2: the Hall advances on the back-off but the current never rises: no reference. */
    setup_at(1000u);
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    blocked = true;
    hw.verdict = LIFT_END_REACHED;
    run_ms(1u);
    hw.verdict = LIFT_END_NONE;
    blocked = false;
    hw.conducted = false;
    wait_phase(LIFT_PHASE_HOME_UP, 1000u);
    wait_phase(LIFT_PHASE_STOPPING, 2000u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK((status().faults & LIFT_FAULT_CUTOFF) != 0u);
    wait_phase(LIFT_PHASE_IDLE, 3000u);
    CHECK(!status().homed);
}

static void test_home_backoff_needs_upward_travel(void)
{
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
    CHECK((status().faults & LIFT_FAULT_TRAVEL) != 0u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_home_down_count_ceiling(void)
{
    /* M2: DOWN for more counts than the whole stroke without a cut-off is a fault, not a long seek. */
    const int32_t stroke_counts = (int32_t)(350000u * 1000u / 209200u) + 1;

    setup_at(1000u);
    rest();
    hw.pos.count = 5000;
    run_ms(300u);
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    while (hw.applied == LIFT_MOTOR_DOWN && 5000 - hw.pos.count <= stroke_counts + 10) {
        run_ms(1u);
    }
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(5000 - hw.pos.count <= stroke_counts + 6);
    CHECK((status().faults & LIFT_FAULT_TRAVEL) != 0u);
    CHECK(!status().homed);
}

static void test_wrong_way_after_progress(void)
{
    /* M2: reversal is measured from the furthest progress, not only from the start. */
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(500u); /* 100 counts up */
    blocked = true;
    hw.pos.count -= 6;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK((status().faults & LIFT_FAULT_HALL) != 0u);
}

static void test_motion_needs_valid_current(void)
{
    /* M2: no energizing without a readable current sample. */
    ready_homed();
    rest();
    hw.sup.current_valid = false;
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_FAULT);
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_FAULT);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(command(LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_CLEAR_REFUSED);
}

static void test_home_refused_leaves_unhomed(void)
{
    /* M3: an attempted HOME drops the reference, also when it is refused. */
    ready_homed();
    rest();
    link.permit_valid = false;
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NO_PERMIT);
    CHECK(!status().homed);
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_NO_PERMIT);
    link.permit_valid = true;
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_NOT_HOMED);

    ready_homed();
    rest();
    hw.sup.vs_mv = 0u;
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NO_MOTOR_POWER);
    CHECK(!status().homed);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_busy_home_keeps_the_move(void)
{
    /* M3: HOME refused BUSY changes nothing; the move goes on with its valid reference. */
    ready_homed();
    rest();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(50u);
    CHECK(send(next_seq++, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_BUSY);
    CHECK(status().homed);
    CHECK(hw.applied == LIFT_MOTOR_UP);
}

static void test_home_aborted_in_every_phase(void)
{
    /* M3: interrupted in any phase, the final brake included: no reference. */
    uint32_t phase;

    for (phase = 0u; phase < 4u; ++phase) {
        ready_homed();
        rest();
        CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
        if (phase > 0u) {
            blocked = true;
            hw.verdict = LIFT_END_REACHED;
            run_ms(1u);
            hw.verdict = LIFT_END_NONE;
            blocked = false;
            wait_phase(phase == 1u ? LIFT_PHASE_HOME_PAUSE : phase == 2u ? LIFT_PHASE_HOME_UP : LIFT_PHASE_STOPPING, 3000u);
        }
        if (phase == 3u) {
            CHECK(hw.applied == LIFT_MOTOR_BRAKE);
            blocked = false;
            hw.pos.count++; /* still moving under the brake */
        }
        hw.sup.vs_mv = 0u;
        run_ms(1u);
        CHECK(hw.applied == LIFT_MOTOR_OFF);
        hw.sup.vs_mv = 24000u;
        keeping = false;
        run_ms(3000u);
        CHECK(!status().homed);
        CHECK(core.phase == LIFT_PHASE_IDLE);
        CHECK(hw.applied == LIFT_MOTOR_OFF);
    }
}

static void test_home_power_off_no_home(void)
{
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

/* ---- M3: off-drive displacement and standstill ----------------------------------------------------- */

static void test_off_drive_edges_drop_reference(void)
{
    /* idle */
    ready_homed();
    run_ms(500u);
    hw.pos.count++;
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_NOT_HOMED);
    CHECK(hw.applied == LIFT_MOTOR_OFF);

    /* coast after an abort (OFF) */
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(50u);
    link.permit_valid = false;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    link.permit_valid = true;
    hw.pos.count += 2;
    run_ms(1u);
    CHECK(!status().homed);

    /* the homing pause: the candidate is discarded */
    setup_at(1000u);
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    blocked = true;
    hw.verdict = LIFT_END_REACHED;
    run_ms(1u);
    hw.verdict = LIFT_END_NONE;
    CHECK(core.phase == LIFT_PHASE_HOME_PAUSE);
    hw.pos.count += 15;
    run_ms(1u);
    CHECK((status().faults & LIFT_FAULT_STANDSTILL) != 0u);
    blocked = false;
    run_ms(5000u);
    CHECK(!status().homed);
    CHECK(!hw.ever[LIFT_MOTOR_UP]);
}

static void test_standstill_fault_needs_standstill(void)
{
    /* M3: the brake times out with the Hall still moving: no CLEAR, no HOME until it stands still. */
    uint32_t i;

    ready_homed();
    rest();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(100u);
    CHECK(command(LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    keeping = false;
    blocked = true;
    for (i = 0u; i < 2500u; ++i) {
        if (now % 50u == 0u) {
            hw.pos.count++;
        }
        step_cmd((now % 100u) == 0u ? &(lift_cmd_t){(uint8_t)(next_seq - 1u), LIFT_OP_STOP, 0u} : NULL);
    }
    CHECK((status().faults & LIFT_FAULT_STANDSTILL) != 0u);
    CHECK(command(LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_CLEAR_REFUSED);
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_FAULT);
    run_ms(300u);
    CHECK(command(LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_OK);
    CHECK(!status().homed);
}

/* ---- requirement 4: Alex, 21 Dec ------------------------------------------------------------------ */

static void test_drive_fault_live_and_latched(void)
{
    ready_homed();
    hw.sup.drive_fault = true;
    run_ms(1u);
    CHECK(status().drive_fault_live);
    CHECK((status().faults & LIFT_FAULT_DRIVE) != 0u);
    CHECK(command(LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_CLEAR_REFUSED);
    hw.sup.drive_fault = false;
    run_ms(1u);
    CHECK(!status().drive_fault_live);
    CHECK((status().faults & LIFT_FAULT_DRIVE) != 0u);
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
    keeping = false;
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
    CHECK((status().faults & LIFT_FAULT_LINK) != 0u); /* F07 */
    link.link_ok = true;
    run_ms(2000u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(!hw.ever[LIFT_MOTOR_DOWN]);
    CHECK(core.phase == LIFT_PHASE_IDLE);
}

static void test_after_reset_needs_fresh_command_and_guards(void)
{
    lift_hw_t h = fake_hw_bind(&hw);

    profile = lift_test_profile();
    lift_core_init(&core, &profile, &h);
    now = 5000u;
    lift_core_step(&core, now, &link, NULL);
    CHECK(!status().homed);
    CHECK(status().faults == 0u);
    CHECK(send(9u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_STALE_COMMAND);
    CHECK(send(9u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_STALE_COMMAND);
    CHECK(send(10u, LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_NOT_HOMED);
    CHECK(send(11u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NOT_AVAILABLE);
    CHECK(!status().duty_budget_left);
    CHECK(!hw.ever[LIFT_MOTOR_UP] && !hw.ever[LIFT_MOTOR_DOWN] && !hw.ever[LIFT_MOTOR_BRAKE]);
}

static void test_baseline_stop_acts(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(50u);
    CHECK(send(77u, LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    CHECK(hw.applied == LIFT_MOTOR_BRAKE);
}

/* ---- M4: accepted command identity --------------------------------------------------------------- */

static void test_accepted_command_never_restarts(void)
{
    /* A accepted, B refused BUSY, deny, standstill, regrant, A again: A does not start again. */
    lift_cmd_t a;

    ready_homed();
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    a = keep;
    keeping = false;
    CHECK(send(next_seq++, LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_BUSY);
    link.permit_valid = false;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    run_ms(500u);
    link.permit_valid = true;
    link.permit_generation = 2u;
    (void)memset(hw.ever, 0, sizeof(hw.ever));
    step_cmd(&a);
    run_ms(500u);
    step_cmd(&a);
    CHECK(!hw.ever[LIFT_MOTOR_DOWN]);
    CHECK(core.phase == LIFT_PHASE_IDLE);
}

static void test_accepted_repeat_after_other_frame(void)
{
    /* A, B (BUSY), A during motion: A's repeat keeps A alive, and A's async result names A even after B.
     * A frame reusing A's sequence with another payload does not keep A alive. */
    lift_cmd_t a;
    lift_cmd_t other;
    uint32_t i;

    ready_homed();
    rest();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    a = keep;
    keeping = false;
    CHECK(send(next_seq++, LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_BUSY);
    for (i = 0u; i < 10u; ++i) {
        run_ms(99u);
        step_cmd(&a);
    }
    CHECK(hw.applied == LIFT_MOTOR_UP); /* kept alive for 1 s by the accepted tuple */
    CHECK(send((uint8_t)(a.seq + 1u), LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_BUSY); /* B again */
    CHECK(status().last_seq == a.seq + 1u);
    run_ms(300u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(status().last_seq == a.seq && status().cmd_result == LIFT_RESULT_LINK);

    ready_homed();
    rest();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    a = keep;
    keeping = false;
    CHECK(send(next_seq++, LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_BUSY);
    other = a;
    other.op = LIFT_OP_START_HOMING;
    for (i = 0u; i < 4u; ++i) {
        run_ms(99u);
        step_cmd(&other);
    }
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_stop_frames(void)
{
    /* Every STOP acts: duplicate, conflicting sequence, or new. It does not extend the stop. */
    ready_homed();
    rest();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(50u);
    CHECK(send(keep.seq, LIFT_OP_STOP, 0u) == LIFT_RESULT_OK); /* same sequence as the move */
    CHECK(hw.applied == LIFT_MOTOR_BRAKE);
    keeping = false;
    CHECK(send(keep.seq, LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    CHECK(core.phase_timeout_ms == profile.stop_timeout_ms);
    wait_phase(LIFT_PHASE_IDLE, 1000u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_conflict_and_wrap(void)
{
    uint32_t i;

    uint8_t seq;

    ready_homed();
    seq = next_seq;
    CHECK(send(seq, LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_OK);
    CHECK(send(seq, LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_SEQ_CONFLICT);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    for (i = 1u; i <= 300u; ++i) { /* normal sequence wrap: every new frame is executed */
        CHECK(send((uint8_t)(seq + i), LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_OK);
    }
    CHECK(send((uint8_t)(seq + 300u - 5u), LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_STALE_COMMAND); /* behind */
}

/* ---- requirement 5 (core side): generation, no replay --------------------------------------------- */

static void test_generation_change_stops_run(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(50u);
    link.permit_generation = 2u;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(status().cmd_result == LIFT_RESULT_NO_PERMIT);
    CHECK(status().faults == 0u); /* a permit loss is not F07 */
    run_ms(2000u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(core.phase == LIFT_PHASE_IDLE);
    keeping = false;
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    CHECK(hw.applied == LIFT_MOTOR_UP);
}

static void test_refused_command_repeat_after_regrant(void)
{
    ready_homed();
    link.permit_valid = false;
    CHECK(send(50u, LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_NO_PERMIT);
    link.permit_valid = true;
    link.permit_generation = 2u;
    CHECK(send(50u, LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_NO_PERMIT);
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

/* ---- M5: supervision through the stop ------------------------------------------------------------ */

static void test_keepalive_expiry_is_f07(void)
{
    ready_homed();
    keeping = false;
    CHECK(send(60u, LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(298u);
    step_cmd(&(lift_cmd_t){60u, LIFT_OP_MOVE_TO_STOP, 2u}); /* +299: in time */
    CHECK(hw.applied == LIFT_MOTOR_UP);
    run_ms(299u);
    step_cmd(&(lift_cmd_t){60u, LIFT_OP_MOVE_TO_STOP, 2u}); /* +300 after the last: too late */
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(status().cmd_result == LIFT_RESULT_LINK);
    CHECK((status().faults & LIFT_FAULT_LINK) != 0u);
    run_ms(100u);
    step_cmd(&(lift_cmd_t){60u, LIFT_OP_MOVE_TO_STOP, 2u});
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_brake_needs_command_frames(void)
{
    /* After STOP the brake is supervised too: no frame for 300 ms and still moving -> OFF. */
    ready_homed();
    rest();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(100u);
    CHECK(command(LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    keeping = false;
    blocked = true;
    while (core.now_ms - core.keepalive_ms < 299u) {
        if (now % 50u == 0u) {
            hw.pos.count++;
        }
        run_ms(1u);
    }
    CHECK(hw.applied == LIFT_MOTOR_BRAKE);
    hw.pos.count++;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_loss_during_arrival_brake(void)
{
    /* Deny or VS loss while braking at the target: OFF, target discarded, the loss is the result. */
    uint32_t i;

    for (i = 0u; i < 2u; ++i) {
        ready_homed();
        rest();
        CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_OK);
        wait_phase(LIFT_PHASE_STOPPING, 60000u);
        CHECK(hw.applied == LIFT_MOTOR_BRAKE);
        if (i == 0u) {
            link.permit_valid = false;
        } else {
            hw.sup.vs_mv = 0u;
        }
        hw.pos.count++;
        run_ms(1u);
        CHECK(hw.applied == LIFT_MOTOR_OFF);
        CHECK(!core.has_target);
        CHECK(status().cmd_result == (i == 0u ? LIFT_RESULT_NO_PERMIT : LIFT_RESULT_NO_MOTOR_POWER));
        link.permit_valid = true;
        hw.sup.vs_mv = 24000u;
    }
}

static void test_loss_while_braking_goes_off(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(50u);
    CHECK(command(LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    keeping = false;
    CHECK(hw.applied == LIFT_MOTOR_BRAKE);
    link.permit_valid = false;
    blocked = true;
    hw.pos.count++;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

/* ---- requirement 6: FW10 review fixes -------------------------------------------------------------- */

static void test_home_bad_hall_same_step(void)
{
    setup_at(1000u);
    rest();
    hw.pos.valid = false;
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

static void test_keepalive_of_other_command_does_not_feed_run(void)
{
    ready_homed();
    keeping = false;
    CHECK(send(70u, LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    CHECK(send(71u, LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_BUSY);
    run_ms(150u);
    (void)send(71u, LIFT_OP_MOVE_TO_STOP, 1u);
    run_ms(150u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_reset_rest_from_first_step(void)
{
    /* M1: the rest is timed from the first step, whatever happened before it, also across the 32-bit
     * wrap of the millisecond clock. */
    static const uint32_t origins[] = {0u, 26u, 4000000000u, 0xFFFFFFFFu - 100000u};
    lift_hw_t h;
    size_t i;

    profile = lift_test_profile();
    for (i = 0u; i < 4u; ++i) {
        h = fake_hw_bind(&hw);
        lift_core_init(&core, &profile, &h);
        now = origins[i];
        lift_core_step(&core, now, &link, NULL);
        CHECK(send(1u, LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
        CHECK(send(2u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NOT_AVAILABLE);
        now = origins[i] + 539998u;
        lift_core_step(&core, now, &link, NULL);
        CHECK(send(3u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NOT_AVAILABLE); /* 539,999 ms */
        CHECK(send(4u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);            /* 540,000 ms */
        CHECK(hw.applied == LIFT_MOTOR_DOWN);
    }
}

static void test_stop_position_reported_from_hall(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_OK);
    wait_phase(LIFT_PHASE_STOPPING, 60000u);
    CHECK(hw.applied == LIFT_MOTOR_BRAKE);
    wait_phase(LIFT_PHASE_IDLE, 3000u); /* the host repeats until it sees the result */
    keeping = false;
    CHECK(status().cmd_result == LIFT_RESULT_OK);
    CHECK(status().at_stop && status().stop_id == 1u);
    CHECK(status().position_um >= 175000 && status().position_um <= 177000);

    rest();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    wait_phase(LIFT_PHASE_STOPPING, 60000u);
    hw.pos.count += 3 * COUNTS_PER_MM; /* braking overshoot: brake travel counts */
    wait_phase(LIFT_PHASE_IDLE, 3000u);
    keeping = false;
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

    lift_duty_init(&d, 60000u, 540000u);
    CHECK(!lift_duty_allows(&d, 1u));
    lift_duty_account(&d, t, false);
    t += 539999u;
    lift_duty_account(&d, t, false);
    CHECK(!lift_duty_allows(&d, 1u));
    t += 1u;
    lift_duty_account(&d, t, false);
    CHECK(lift_duty_allows(&d, 60000u));
    for (i = 0u; i < 59999u; ++i) {
        lift_duty_account(&d, ++t, true);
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
    static uint8_t on[1800];
    lift_duty_t d;
    uint32_t t;
    uint32_t sum = 0u;
    uint32_t worst = 0u;

    lift_duty_init(&d, 60000u, 540000u);
    lift_duty_account(&d, 0u, false);
    for (t = 1u; t <= 1800u * 1000u; ++t) {
        const bool want = ((t / 1000u) % 7u) < 3u;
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
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(100u);
    CHECK(command(LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    keeping = false;
    CHECK(hw.applied == LIFT_MOTOR_BRAKE);
    blocked = true;
    hw.pos.count++;
    core.duty.used_ms = profile.duty_on_max_ms - 5u;
    run_ms(4u);
    CHECK(hw.applied == LIFT_MOTOR_BRAKE);
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(core.duty.used_ms == profile.duty_on_max_ms);
}

static void test_home_reserve_is_drive_and_brake(void)
{
    /* Over-engineering removed: the unenergized pause needs no budget. */
    const uint32_t reserve = (350000u * 1000u / 8000u + 2000u) + (5000u * 1000u / 8000u + 2000u) + 2000u;

    ready_homed();
    rest();
    core.duty.used_ms = profile.duty_on_max_ms - reserve - 1u; /* the step charges nothing while OFF */
    core.duty.last_on_ms = now;
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    ready_homed();
    rest();
    core.duty.used_ms = profile.duty_on_max_ms - reserve + 1u;
    core.duty.last_on_ms = now;
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NOT_AVAILABLE);
}

/* ---- requirement 7: outputs ------------------------------------------------------------------------ */

static void test_init_applies_off(void)
{
    lift_hw_t h = fake_hw_bind(&hw);

    profile = lift_test_profile();
    lift_core_init(&core, &profile, &h);
    CHECK(hw.applies == 1u && hw.applied == LIFT_MOTOR_OFF);
    CHECK(status().state == LIFT_STATE_INIT);
}

static void test_fault_off_same_step(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(20u);
    hw.pos.valid = false;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK((status().faults & LIFT_FAULT_HALL) != 0u);
}

static void test_command_codes(void)
{
    ready_homed();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 3u) == LIFT_RESULT_INVALID_STOP);
    CHECK(command(9u, 0u) == LIFT_RESULT_UNKNOWN_OP);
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

/* ---- M6 and requirement 8: profile and geometry ---------------------------------------------------- */

static void test_shipped_profile_uncommissioned(void)
{
    /* M6: the shipped placeholder profile refuses HOME and MOVE with everything else healthy. */
    CHECK(!oamr_lift_config.commissioned);
    CHECK(lift_config_valid(&oamr_lift_config));
    setup_cfg(&oamr_lift_config, 1000u);
    rest();
    CHECK(send(1u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NOT_AVAILABLE);
    core.homed = true;
    CHECK(send(2u, LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_NOT_AVAILABLE);
    CHECK(send(3u, LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    run_ms(1000u);
    CHECK(!hw.ever[LIFT_MOTOR_UP] && !hw.ever[LIFT_MOTOR_DOWN] && !hw.ever[LIFT_MOTOR_BRAKE]);
}

static void test_geometry_and_duty_limits(void)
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
    c.stop_um[0] = 0u;
    c.stop_um[2] = 350000u;
    CHECK(!lift_config_valid(&c));
    c = oamr_lift_config;
    c.stop_um[1] = c.stop_um[0];
    CHECK(!lift_config_valid(&c));
    c = oamr_lift_config;
    c.duty_off_min_ms = 539999u;
    CHECK(!lift_config_valid(&c));
    c = oamr_lift_config;
    c.duty_on_max_ms = 120000u; /* the same 10 % ratio, but beyond the column's 60 s */
    c.duty_off_min_ms = 1080000u;
    CHECK(!lift_config_valid(&c));
    c = oamr_lift_config;
    c.duty_on_max_ms = 30000u;
    CHECK(lift_config_valid(&c));
}

static void test_invalid_config_refuses_motion(void)
{
    lift_config_t c = lift_test_profile();

    c.stop_um[2] = 360000u;
    setup_cfg(&c, 0u);
    rest();
    CHECK(send(1u, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NOT_AVAILABLE);
    CHECK(send(2u, LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}


/* ---- re-check of 21 Dec: the remaining partly-fixed cases ------------------------------------------ */

/* Run until the next step would complete the stop at standstill; the scripted lift stands still. */
static void until_last_brake_step(void)
{
    blocked = true;
    while (core.phase == LIFT_PHASE_STOPPING &&
           !(now + 1u - core.last_edge_ms >= profile.standstill_ms && now + 1u - core.phase_start_ms >= profile.standstill_ms)) {
        run_ms(1u);
    }
}

static void to_final_home_brake(void)
{
    setup_at(1000u);
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    blocked = true;
    hw.verdict = LIFT_END_REACHED;
    run_ms(1u);
    hw.verdict = LIFT_END_NONE;
    blocked = false;
    wait_phase(LIFT_PHASE_STOPPING, 3000u);
    CHECK(hw.applied == LIFT_MOTOR_BRAKE && core.home_pending);
}

static void test_recheck_backoff_distance_bounded(void)
{
    /* M2: a Hall step far beyond the back-off (within the 64-count sample limit) is not a home. */
    setup_at(1000u);
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    blocked = true;
    hw.verdict = LIFT_END_REACHED;
    run_ms(1u);
    hw.verdict = LIFT_END_NONE;
    wait_phase(LIFT_PHASE_HOME_UP, 1000u);
    hw.pos.count += 50;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK((status().faults & LIFT_FAULT_TRAVEL) != 0u);
    run_ms(3000u);
    CHECK(!status().homed);
}

static void test_recheck_backoff_start_needs_current(void)
{
    /* M2: the OFF to UP transition of the back-off needs a readable current sample. */
    setup_at(1000u);
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    blocked = true;
    hw.verdict = LIFT_END_REACHED;
    run_ms(1u);
    hw.verdict = LIFT_END_NONE;
    hw.sup.current_valid = false;
    run_ms(1000u);
    CHECK(!hw.ever[LIFT_MOTOR_UP]);
    CHECK(status().faults != 0u && !status().homed);
}

static void test_recheck_brake_current_unreadable(void)
{
    /* M2: an unreadable current while braking is a fault, and the home candidate is discarded. */
    to_final_home_brake();
    hw.sup.current_valid = false;
    run_ms(1u);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK((status().faults & LIFT_FAULT_DRIVE) != 0u);
    hw.sup.current_valid = true;
    run_ms(1000u);
    CHECK(!status().homed);
}

static void test_recheck_vs_lost_on_final_brake_sample(void)
{
    /* M3: the supply disappears on the very sample that would complete the brake: no home. */
    to_final_home_brake();
    until_last_brake_step();
    hw.sup.vs_mv = 0u;
    run_ms(1u);
    CHECK(!status().homed);
    CHECK(status().cmd_result == LIFT_RESULT_NO_MOTOR_POWER);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_recheck_link_lost_on_final_brake_sample(void)
{
    /* M5: link loss on the completing sample: no home, F07. */
    to_final_home_brake();
    until_last_brake_step();
    link.link_ok = false;
    run_ms(1u);
    CHECK(!status().homed);
    CHECK((status().faults & LIFT_FAULT_LINK) != 0u);
    link.link_ok = true;
}

static void test_recheck_vs_lost_at_move_arrival(void)
{
    /* M5: supply loss on the sample that completes a move's arrival brake: the loss is the result. */
    ready_homed();
    rest();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_OK);
    wait_phase(LIFT_PHASE_STOPPING, 60000u);
    until_last_brake_step();
    hw.sup.vs_mv = 0u;
    run_ms(1u);
    CHECK(status().cmd_result == LIFT_RESULT_NO_MOTOR_POWER);
    CHECK(!status().at_stop || status().cmd_result != LIFT_RESULT_OK);
}

static void test_recheck_standstill_needs_valid_samples(void)
{
    /* M3: after a stop timeout, a quiet interval of INVALID Hall samples does not allow CLEAR. */
    uint32_t i;

    ready_homed();
    rest();
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run_ms(100u);
    CHECK(command(LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    keeping = false;
    blocked = true;
    for (i = 0u; i < 2500u; ++i) {
        if (now % 50u == 0u) {
            hw.pos.count++;
        }
        step_cmd((now % 100u) == 0u ? &(lift_cmd_t){(uint8_t)(next_seq - 1u), LIFT_OP_STOP, 0u} : NULL);
    }
    CHECK((status().faults & LIFT_FAULT_STANDSTILL) != 0u);
    hw.pos.valid = false;
    run_ms(250u);
    hw.pos.valid = true;
    CHECK(command(LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_CLEAR_REFUSED);
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_FAULT);
    run_ms(250u);
    CHECK(command(LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_OK);
}

static void test_recheck_earlier_home_after_later_run(void)
{
    /* M4: HOME A ran and stopped, a later command took the drive, deny and regrant: A again does not run. */
    lift_cmd_t a;

    setup_at(1000u);
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    a = keep;
    run_ms(50u);
    CHECK(command(LIFT_OP_STOP, 0u) == LIFT_RESULT_OK);
    keeping = false;
    wait_phase(LIFT_PHASE_IDLE, 3000u);
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK); /* B owns the drive */
    keeping = false;
    link.permit_valid = false;
    run_ms(1u);
    wait_phase(LIFT_PHASE_IDLE, 3000u);
    link.permit_valid = true;
    link.permit_generation = 2u;
    (void)memset(hw.ever, 0, sizeof(hw.ever));
    step_cmd(&a);
    run_ms(500u);
    CHECK(!hw.ever[LIFT_MOTOR_DOWN]);
    CHECK(status().cmd_result == LIFT_RESULT_STALE_COMMAND);
}

static void test_recheck_new_home_after_wrap(void)
{
    /* M4: after an ordinary 8-bit wrap, a new HOME that happens to equal an earlier accepted tuple runs. */
    lift_cmd_t a;
    uint32_t i;

    setup_at(1000u);
    rest();
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    a = keep;
    run_ms(50u);
    keeping = false;
    for (i = 1u; i < 256u; ++i) {
        (void)send((uint8_t)(a.seq + i), (i % 2u) != 0u ? LIFT_OP_STOP : LIFT_OP_CLEAR_FAULT, 0u);
        run_ms(5u);
    }
    run_ms(300u);
    CHECK(core.phase == LIFT_PHASE_IDLE);
    (void)memset(hw.ever, 0, sizeof(hw.ever));
    CHECK(send(a.seq, LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    CHECK(hw.ever[LIFT_MOTOR_DOWN]);
}

int main(void)
{
    RUN(test_home_mid_stroke);
    RUN(test_home_bottom_start);
    RUN(test_home_open_lead_no_home);
    RUN(test_home_zero_backoff_current_no_home);
    RUN(test_home_backoff_needs_upward_travel);
    RUN(test_home_down_count_ceiling);
    RUN(test_wrong_way_after_progress);
    RUN(test_motion_needs_valid_current);
    RUN(test_home_refused_leaves_unhomed);
    RUN(test_busy_home_keeps_the_move);
    RUN(test_home_aborted_in_every_phase);
    RUN(test_home_power_off_no_home);
    RUN(test_home_stall_is_fault);
    RUN(test_off_drive_edges_drop_reference);
    RUN(test_standstill_fault_needs_standstill);
    RUN(test_drive_fault_live_and_latched);
    RUN(test_no_move_after_stall_without_home);
    RUN(test_every_fault_drops_reference);
    RUN(test_restored_link_never_restarts);
    RUN(test_after_reset_needs_fresh_command_and_guards);
    RUN(test_baseline_stop_acts);
    RUN(test_accepted_command_never_restarts);
    RUN(test_accepted_repeat_after_other_frame);
    RUN(test_stop_frames);
    RUN(test_conflict_and_wrap);
    RUN(test_generation_change_stops_run);
    RUN(test_refused_command_repeat_after_regrant);
    RUN(test_permit_loss_in_every_active_phase);
    RUN(test_keepalive_expiry_is_f07);
    RUN(test_brake_needs_command_frames);
    RUN(test_loss_during_arrival_brake);
    RUN(test_loss_while_braking_goes_off);
    RUN(test_home_bad_hall_same_step);
    RUN(test_samples_before_command);
    RUN(test_keepalive_of_other_command_does_not_feed_run);
    RUN(test_reset_rest_from_first_step);
    RUN(test_stop_position_reported_from_hall);
    RUN(test_duty_includes_braking);
    RUN(test_duty_window_never_over_60s);
    RUN(test_duty_budget_trips_brake_to_off);
    RUN(test_home_reserve_is_drive_and_brake);
    RUN(test_init_applies_off);
    RUN(test_fault_off_same_step);
    RUN(test_command_codes);
    RUN(test_shipped_profile_uncommissioned);
    RUN(test_geometry_and_duty_limits);
    RUN(test_invalid_config_refuses_motion);
    RUN(test_recheck_backoff_distance_bounded);
    RUN(test_recheck_backoff_start_needs_current);
    RUN(test_recheck_brake_current_unreadable);
    RUN(test_recheck_vs_lost_on_final_brake_sample);
    RUN(test_recheck_link_lost_on_final_brake_sample);
    RUN(test_recheck_vs_lost_at_move_arrival);
    RUN(test_recheck_standstill_needs_valid_samples);
    RUN(test_recheck_earlier_home_after_later_run);
    RUN(test_recheck_new_home_after_wrap);
    return TEST_END();
}
