/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Host tests for the debouncer and the lift monitor. All parameter values
 * here are test values, not proposals for the DOLD lift.
 */
#include <string.h>

#include "ctl017/debounce.h"
#include "ctl017/lift_monitor.h"
#include "test_util.h"

static ctl017_lift_params_t P;
static ctl017_monitor_t M;
static ctl017_board_inputs_t IN;
static uint32_t T;

/* Test geometry: 1 count = 100 um, stops at 100, 275, 450 mm. */
static void cfg_complete(void)
{
    memset(&P, 0, sizeof(P));
    P.stop_pos_um[0] = 100000;
    P.stop_pos_um[1] = 275000;
    P.stop_pos_um[2] = 450000;
    P.hall_nm_per_count = 100000;
    P.stop_tol_um = 2000;
    P.xcheck_tol_um = 3000;
    P.sensor_debounce_ms = 5;
    P.standstill_quiet_ms = 50;
    P.end_switches_wired = true;
    P.mon.hall_edge_mode = CTL017_HALL_EDGES_X4;
    P.mon.hall_direction = CTL017_HALL_DIR_UP_INC;
    P.mon.hall_jump_max_counts = 20;
    P.mon.isense_ma_per_v = 2000;
    P.mon.isense_offset_mv = 500;
    P.mon.isense_max_ma = 5000;
    P.mon.supply_divider_x1000 = 10000;
    P.mon.supply_min_mv = 18000;
    P.mon.supply_max_mv = 32000;
    P.mon.supply_present_mv = 20000;
}

static void start(void)
{
    T = 1000;
    memset(&IN, 0, sizeof(IN));
    IN.hall_supply_known = true;
    IN.hall_supply_ok = true;
    ctl017_monitor_init(&M, &P, 32, T);
}

static void run(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        T++;
        ctl017_monitor_step(&M, &IN, T);
    }
}

/* Moves the counter by counts, one count per ms (lift up if positive with
 * hall_direction UP_INC). */
static void move(int32_t counts)
{
    int32_t step = (counts > 0) ? 1 : -1;
    for (int32_t i = 0; i != counts; i += step) {
        IN.hall_counter = (uint32_t)((int32_t)IN.hall_counter + step);
        run(1);
    }
}

static const ctl017_monitor_view_t *V(void)
{
    return ctl017_monitor_view(&M);
}

/* ---- Reference contract (docs/ctl017-monitor.md section 1.2.1) ---------- */

/* Takes a qualifying reference at L1000 going up and checks it. */
static void qualify_at_l1000_up(void)
{
    IN.stop_raw[0] = false;
    run(20);
    move(30);
    IN.stop_raw[0] = true;
    move(10);
    CHECK(V()->position_valid);
    CHECK_EQ(V()->faults, 0);
}

static void test_debounce(void)
{
    ctl017_debounce_t d;
    ctl017_debounce_init(&d, false, 0);
    CHECK(!ctl017_debounce_step(&d, true, 5, 1));
    CHECK(!d.settled);
    CHECK(!ctl017_debounce_step(&d, true, 5, 5));
    CHECK(!d.out);
    CHECK(!ctl017_debounce_step(&d, true, 5, 6)); /* first settled level is not an edge */
    CHECK(d.settled && d.out);
    CHECK_EQ(d.edges, 0);
    /* Glitches shorter than the debounce time are ignored. */
    for (uint32_t t = 7; t < 40; t += 2) {
        CHECK(!ctl017_debounce_step(&d, false, 5, t));
        CHECK(!ctl017_debounce_step(&d, true, 5, t + 1));
    }
    CHECK(d.out);
    CHECK(!ctl017_debounce_step(&d, false, 5, 50));
    CHECK(ctl017_debounce_step(&d, false, 5, 55));
    CHECK(!d.out);
    CHECK_EQ(d.edges, 1);
    /* Not configured: never active. */
    ctl017_debounce_init(&d, true, 0);
    CHECK(!ctl017_debounce_step(&d, true, 0, 1000));
    CHECK(!d.out && !d.settled);
    /* Timer wrap. */
    ctl017_debounce_init(&d, false, 0xFFFFFFF0u);
    CHECK(!ctl017_debounce_step(&d, false, 5, 0xFFFFFFF6u));
    CHECK(d.settled);
    CHECK(!ctl017_debounce_step(&d, true, 5, 0xFFFFFFFEu));
    CHECK(ctl017_debounce_step(&d, true, 5, 3u));
    CHECK(d.out);
}

static void test_unconfigured_never_valid(void)
{
    memset(&P, 0, sizeof(P));
    start();
    IN.stop_raw[0] = true;
    run(100);
    move(50);
    CHECK(!V()->position_valid);
    CHECK(!V()->hall_config_complete);
    CHECK(V()->diag & CTL017_DIAG_HALL_CONFIG_INCOMPLETE);
    CHECK(V()->diag & CTL017_DIAG_ANALOG_CONFIG_INCOMPLETE);
    CHECK_EQ(V()->motor_current_ma, CTL017_CURRENT_INVALID);
    CHECK_EQ(V()->velocity_01mm_s, 0);
    CHECK(!V()->stop_active[0]); /* debounce 0 = not configured */
    CHECK(V()->diag & CTL017_DIAG_INPUTS_NOT_SETTLED);
    CHECK(!V()->motor_power_present);
    /* Each missing DOLD value alone keeps the config incomplete. */
    cfg_complete();
    CHECK(ctl017_monitor_hall_config_complete(&P));
    P.mon.hall_edge_mode = 0;
    CHECK(!ctl017_monitor_hall_config_complete(&P));
    cfg_complete();
    P.mon.hall_direction = 0;
    CHECK(!ctl017_monitor_hall_config_complete(&P));
    cfg_complete();
    P.hall_nm_per_count = 0;
    CHECK(!ctl017_monitor_hall_config_complete(&P));
    cfg_complete();
    P.mon.hall_jump_max_counts = 0;
    CHECK(!ctl017_monitor_hall_config_complete(&P));
    cfg_complete();
    P.stop_pos_um[1] = 0;
    CHECK(!ctl017_monitor_hall_config_complete(&P));
}

/* Was "static reference at start". Since the U21-3 reference contract a
 * sensor already active at start-up is no reference: the position needs a
 * qualifying mark (leave the sensor, come back onto it with Hall motion). */
static void test_static_reference_at_start(void)
{
    cfg_complete();
    start();
    IN.stop_raw[1] = true;
    run(3);
    CHECK(!V()->inputs_settled);
    CHECK(!V()->position_valid);
    run(10);
    CHECK(V()->inputs_settled);
    CHECK(!V()->position_valid);
    IN.stop_raw[1] = false;
    move(-20);
    IN.stop_raw[1] = true;
    move(20);
    run(200);
    CHECK(V()->position_valid);
    /* Mark at the debounced edge (6th count), then 14 more counts up. */
    CHECK_EQ(V()->position_um, 275000 + 14 * 100);
    CHECK_EQ(V()->at_stop_id, 1);
    CHECK_EQ(V()->inputs & 0x7, CTL017_IN_STOP1);
    CHECK(V()->inputs & CTL017_IN_HALL_SUPPLY);
}

static void test_no_sensor_at_start_unreferenced(void)
{
    cfg_complete();
    start();
    run(20);
    CHECK(V()->inputs_settled);
    CHECK(!V()->position_valid);
    CHECK_EQ(V()->at_stop_id, CTL017_STOP_NONE);
}

/* Lift goes up from below L1000 through L1000 and L1175. */
static void test_reference_on_edge_and_xcheck(void)
{
    cfg_complete();
    start();
    run(20);
    move(30);
    CHECK(!V()->position_valid);
    IN.stop_raw[0] = true;
    move(10); /* debounce passes during the move */
    CHECK(V()->position_valid);
    /* Reference taken at the debounced edge: 5 counts after the raw edge
     * are lost to the debounce, which is what the edge offset is for. */
    int32_t p0 = V()->position_um;
    CHECK(p0 >= 100000 && p0 <= 100000 + 6 * 100);
    IN.stop_raw[0] = false;
    move(1750 - 10);
    CHECK(V()->moving);
    IN.stop_raw[1] = true;
    move(10);
    CHECK(V()->position_valid);
    CHECK_EQ(V()->faults, 0);
    CHECK(V()->last_xcheck_err_um < 3000 && V()->last_xcheck_err_um > -3000);
    CHECK(V()->velocity_01mm_s > 0);
    /* 1 count/ms = 100 um/ms = 100 mm/s = 1000 x 0.1 mm/s */
    CHECK(V()->velocity_01mm_s >= 900 && V()->velocity_01mm_s <= 1100);
    run(200);
    CHECK(!V()->moving);
    CHECK_EQ(V()->velocity_01mm_s, 0);
    CHECK_EQ(V()->at_stop_id, 1);
}

static void test_xcheck_failure_raises_f02(void)
{
    cfg_complete();
    start();
    qualify_at_l1000_up(); /* U21-3: a reference needs a qualifying mark */
    CHECK(V()->position_valid);
    IN.stop_raw[0] = false;
    move(1000); /* 100 mm short of L1175 */
    IN.stop_raw[1] = true;
    move(10);
    CHECK(V()->faults & CTL017_FAULT_F02_HALL);
    CHECK(V()->diag & CTL017_DIAG_XCHECK);
    CHECK(!V()->position_valid);
    CHECK_EQ(M.xcheck_errors, 1);
    /* CLEAR_FAULT clears F02 but does not re-reference. */
    CHECK_EQ(ctl017_monitor_clear_faults(&M), 0);
    run(5);
    CHECK(!V()->position_valid);
    /* Next reference mark gives a valid position again. */
    IN.stop_raw[1] = false;
    move(-20);
    IN.stop_raw[1] = true;
    move(-10);
    CHECK(V()->position_valid);
}

static void test_rereference_option(void)
{
    cfg_complete();
    P.xcheck_tol_um = 5000;
    P.rereference_on_sensor = true;
    start();
    IN.stop_raw[0] = true;
    run(20);
    IN.stop_raw[0] = false;
    move(1720); /* 3 mm short of the 1750 counts from the edge */
    IN.stop_raw[1] = true;
    move(6);
    CHECK_EQ(V()->faults, 0);
    CHECK(V()->position_valid);
    /* Re-referenced to the mark at the edge. */
    CHECK(V()->position_um >= 275000 && V()->position_um <= 275000 + 200);
}

static void test_edge_offsets_applied(void)
{
    cfg_complete();
    P.sensor_edge_offset_up_um = -500;
    P.sensor_edge_offset_down_um = 700;
    start();
    run(20);
    move(5);
    IN.stop_raw[0] = true;
    move(6); /* debounced edge recognised on the 6th count */
    CHECK(V()->position_valid);
    CHECK_EQ(V()->position_um, 100000 - 500);
    IN.stop_raw[0] = false;
    move(20);
    /* Going down: unreferenced mark at down offset is tested from fresh. */
    start();
    run(20);
    move(-5);
    IN.stop_raw[2] = true;
    move(-6);
    CHECK_EQ(V()->position_um, 450000 + 700);
}

static void test_two_stops_active_f09(void)
{
    cfg_complete();
    start();
    qualify_at_l1000_up(); /* U21-3: a reference needs a qualifying mark */
    CHECK(V()->position_valid);
    IN.stop_raw[2] = true;
    run(3); /* shorter than debounce: nothing */
    CHECK_EQ(V()->faults, 0);
    run(5);
    CHECK(V()->faults & CTL017_FAULT_F09_STOP_SENSORS);
    CHECK(!V()->position_valid);
    CHECK_EQ(V()->n_stops_active, 2);
    /* Clearing with the condition present keeps it. */
    CHECK(ctl017_monitor_clear_faults(&M) & CTL017_FAULT_F09_STOP_SENSORS);
    IN.stop_raw[2] = false;
    run(10);
    CHECK(V()->faults & CTL017_FAULT_F09_STOP_SENSORS); /* latched */
    CHECK_EQ(ctl017_monitor_clear_faults(&M), 0);
    run(2);
    CHECK_EQ(V()->faults, 0);
}

static void test_two_stops_at_start(void)
{
    cfg_complete();
    start();
    IN.stop_raw[0] = true;
    IN.stop_raw[1] = true;
    run(20);
    CHECK(V()->faults & CTL017_FAULT_F09_STOP_SENSORS);
    CHECK(!V()->position_valid);
}

static void test_stop_sequence_impossible(void)
{
    cfg_complete();
    start();
    IN.stop_raw[0] = true;
    run(20);
    IN.stop_raw[0] = false;
    move(30);
    /* L1350 directly after L1000: skips L1175, impossible. */
    IN.stop_raw[2] = true;
    move(10);
    CHECK(V()->faults & CTL017_FAULT_F02_HALL);
    CHECK(V()->diag & CTL017_DIAG_STOP_SEQUENCE);
    CHECK_EQ(M.seq_errors, 1);
    CHECK(!V()->position_valid);
}

static void test_stop_sequence_wrong_direction(void)
{
    cfg_complete();
    start();
    IN.stop_raw[1] = true;
    run(20);
    IN.stop_raw[1] = false;
    move(-30); /* going down from L1175 */
    IN.stop_raw[2] = true; /* L1350 is above: impossible going down */
    move(-10);
    CHECK(V()->faults & CTL017_FAULT_F02_HALL);
    CHECK(V()->diag & CTL017_DIAG_STOP_SEQUENCE);
}

static void test_same_stop_twice_ok(void)
{
    cfg_complete();
    start();
    IN.stop_raw[1] = true;
    run(20);
    IN.stop_raw[1] = false;
    move(20);
    move(-20);
    IN.stop_raw[1] = true;
    move(-6);
    CHECK_EQ(V()->faults, 0);
    CHECK(V()->position_valid);
}

static void test_hall_jump(void)
{
    cfg_complete();
    start();
    qualify_at_l1000_up(); /* U21-3: a reference needs a qualifying mark */
    CHECK(V()->position_valid);
    IN.hall_counter += 21; /* above hall_jump_max_counts in one tick */
    run(1);
    CHECK(V()->faults & CTL017_FAULT_F02_HALL);
    CHECK(V()->diag & CTL017_DIAG_HALL_JUMP);
    CHECK_EQ(M.hall_jumps, 1);
    CHECK(!V()->position_valid);
    CHECK_EQ(V()->hall_count, 40 + 21); /* the count is kept for diagnostics */
    /* Exactly the limit is accepted. */
    CHECK_EQ(ctl017_monitor_clear_faults(&M), 0);
    IN.hall_counter += 20;
    run(1);
    CHECK_EQ(V()->faults, 0);
}

static void test_hall_noise_dither(void)
{
    cfg_complete();
    start();
    qualify_at_l1000_up(); /* U21-3: a reference needs a qualifying mark */
    run(200);
    int32_t p = V()->position_um;
    /* Back-and-forth single counts (vibration at an edge) never jump. */
    for (int i = 0; i < 500; i++) {
        IN.hall_counter += (i & 1) ? (uint32_t)-1 : 1u;
        run(1);
    }
    CHECK_EQ(V()->faults, 0);
    CHECK(V()->position_valid);
    CHECK_EQ(V()->position_um, p);
}

static void test_counter_wrap_16_and_32(void)
{
    cfg_complete();
    T = 0;
    memset(&IN, 0, sizeof(IN));
    IN.hall_supply_known = true;
    IN.hall_supply_ok = true;
    IN.hall_counter = 0xFFF0u;
    ctl017_monitor_init(&M, &P, 16, T);
    run(10);
    move(40); /* wraps 0xFFFF -> 0x0000 */
    CHECK_EQ(V()->hall_count, 40);
    CHECK_EQ(V()->faults, 0);
    IN.hall_counter = 0xFFFFFFF0u;
    ctl017_monitor_init(&M, &P, 32, T);
    run(10);
    move(40);
    CHECK_EQ(V()->hall_count, 40);
    move(-80);
    CHECK_EQ(V()->hall_count, -40);
}

static void test_direction_parameter(void)
{
    cfg_complete();
    P.mon.hall_direction = CTL017_HALL_DIR_UP_DEC;
    start();
    run(20);
    move(-30); /* counter decreases = lift goes up: qualifying mark at L1000 */
    IN.stop_raw[0] = true;
    move(-6);
    CHECK(V()->position_valid);
    CHECK_EQ(V()->position_um, 100000);
    move(-100);
    CHECK(V()->position_valid);
    CHECK_EQ(V()->hall_count, 136);
    CHECK_EQ(V()->position_um, 100000 + 100 * 100);
    CHECK_EQ(V()->last_dir, 1);
}

static void test_config_change_unreferences(void)
{
    cfg_complete();
    start();
    qualify_at_l1000_up(); /* U21-3: a reference needs a qualifying mark */
    CHECK(V()->position_valid);
    P.hall_nm_per_count = 50000;
    run(1);
    CHECK(!V()->position_valid);
}

static void test_hall_supply(void)
{
    cfg_complete();
    start();
    qualify_at_l1000_up(); /* U21-3: a reference needs a qualifying mark */
    run(200);             /* standstill */
    CHECK(V()->position_valid);
    /* Supply lost at standstill: no fault, but no position. */
    IN.hall_supply_ok = false;
    run(1);
    CHECK(!V()->position_valid);
    CHECK_EQ(V()->faults, 0);
    CHECK(!(V()->inputs & CTL017_IN_HALL_SUPPLY));
    /* Supply lost while driving: F05. */
    IN.hall_supply_ok = true;
    run(1);
    ctl017_monitor_set_driving(&M, true);
    IN.hall_supply_ok = false;
    run(1);
    CHECK(V()->faults & CTL017_FAULT_F05_HALL_SUPPLY);
    ctl017_monitor_set_driving(&M, false);
    CHECK(ctl017_monitor_clear_faults(&M) & CTL017_FAULT_F05_HALL_SUPPLY);
    IN.hall_supply_ok = true;
    run(1);
    CHECK_EQ(ctl017_monitor_clear_faults(&M), 0);
    /* Unknown supply pin: diag flag, never a position. */
    start();
    IN.hall_supply_known = false;
    IN.stop_raw[0] = true;
    run(20);
    CHECK(!V()->position_valid);
    CHECK(V()->diag & CTL017_DIAG_HALL_SUPPLY_UNKNOWN);
}

static void test_end_switches(void)
{
    cfg_complete();
    start();
    IN.lower_limit_raw = true;
    run(20);
    CHECK(V()->lower_limit);
    CHECK_EQ(V()->faults, 0);
    IN.upper_limit_raw = true;
    run(20);
    CHECK(V()->faults & CTL017_FAULT_F01_END_SWITCHES);
    IN.upper_limit_raw = false;
    run(20);
    CHECK_EQ(ctl017_monitor_clear_faults(&M), 0);
    /* Not wired: never reported. */
    P.end_switches_wired = false;
    IN.upper_limit_raw = true;
    run(20);
    CHECK(!V()->lower_limit && !V()->upper_limit);
    CHECK_EQ(V()->faults, 0);
}

static void test_analog(void)
{
    cfg_complete();
    start();
    IN.isense_valid = true;
    IN.isense_mv = 1500; /* 1000 mV over offset x 2000 mA/V */
    IN.supply_valid = true;
    IN.supply_mv = 2400; /* x 10 */
    run(1);
    CHECK_EQ(V()->motor_current_ma, 2000);
    CHECK_EQ(V()->supply_mv, 24000);
    CHECK(V()->motor_power_present);
    IN.isense_mv = 400; /* below offset: 0 */
    run(1);
    CHECK_EQ(V()->motor_current_ma, 0);
    IN.isense_mv = 3100; /* 5200 mA > max */
    run(1);
    CHECK_EQ(V()->motor_current_ma, CTL017_CURRENT_INVALID);
    CHECK(V()->diag & CTL017_DIAG_ISENSE_IMPLAUSIBLE);
    IN.isense_saturated = true;
    run(1);
    CHECK(V()->diag & CTL017_DIAG_ISENSE_SATURATED);
    CHECK_EQ(V()->motor_current_ma, CTL017_CURRENT_INVALID);
    IN.supply_mv = 1700; /* 17 V below min */
    run(1);
    CHECK(V()->diag & CTL017_DIAG_SUPPLY_IMPLAUSIBLE);
    CHECK(!V()->motor_power_present);
    CHECK_EQ(V()->supply_mv, 0);
    IN.supply_mv = 1900; /* 19 V plausible but below present threshold */
    run(1);
    CHECK_EQ(V()->supply_mv, 19000);
    CHECK(!V()->motor_power_present);
    IN.supply_saturated = true;
    run(1);
    CHECK(V()->diag & CTL017_DIAG_SUPPLY_SATURATED);
    /* A digital comparator wins over the analog threshold. */
    IN.supply_saturated = false;
    IN.motor_sense_known = true;
    IN.motor_sense_ok = true;
    run(1);
    CHECK(V()->motor_power_present);
    IN.motor_sense_ok = false;
    IN.supply_mv = 2400;
    run(1);
    CHECK(!V()->motor_power_present);
}

static void test_inputs_bits(void)
{
    cfg_complete();
    start();
    IN.estop2_raw = true;
    IN.spare_raw[0] = true;
    IN.spare_raw[2] = true;
    run(20);
    CHECK_EQ(V()->inputs, CTL017_IN_ESTOP2 | CTL017_IN_HALL_SUPPLY | CTL017_IN_SPARE1 | CTL017_IN_SPARE3);
}

static void test_params_valid(void)
{
    memset(&P, 0, sizeof(P));
    CHECK(ctl017_monitor_params_valid(&P)); /* all unset is acceptable */
    cfg_complete();
    CHECK(ctl017_monitor_params_valid(&P));
    P.mon.hall_edge_mode = 3;
    CHECK(!ctl017_monitor_params_valid(&P));
    cfg_complete();
    P.mon.hall_direction = 3;
    CHECK(!ctl017_monitor_params_valid(&P));
    cfg_complete();
    P.hall_nm_per_count = -1;
    CHECK(!ctl017_monitor_params_valid(&P));
    cfg_complete();
    P.stop_pos_um[1] = 50000; /* below stop 0 */
    CHECK(!ctl017_monitor_params_valid(&P));
    cfg_complete();
    P.stop_pos_um[0] = 0; /* unset ones are skipped */
    CHECK(ctl017_monitor_params_valid(&P));
    P.stop_pos_um[2] = -5;
    CHECK(!ctl017_monitor_params_valid(&P));
    cfg_complete();
    P.mon.supply_min_mv = 40000;
    CHECK(!ctl017_monitor_params_valid(&P));
    cfg_complete();
    P.mon.supply_present_mv = 33000;
    CHECK(!ctl017_monitor_params_valid(&P));
    cfg_complete();
    P.xcheck_tol_um = -1;
    CHECK(!ctl017_monitor_params_valid(&P));
}

static void test_ain_limits(void)
{
    /* DS12288 Rev 6 tables 14 and 20, VDD 3.3 V on the Nucleo. */
    CHECK(ctl017_ain_within_limits(3300, 3300));
    CHECK(ctl017_ain_within_limits(3600, 3300));
    CHECK(!ctl017_ain_within_limits(3601, 3300));
    CHECK(!ctl017_ain_within_limits(5120, 3300)); /* the 29.2 V pack on A0..A3 */
    CHECK(ctl017_ain_within_limits(4000, 3700));
    CHECK(!ctl017_ain_within_limits(4001, 3700)); /* absolute maximum caps it */
}

static void test_random_inputs_no_crash(void)
{
    cfg_complete();
    start();
    uint32_t s = 12345;
    for (int i = 0; i < 50000; i++) {
        s = s * 1103515245u + 12345u;
        IN.hall_counter += (s >> 28) - 8u;
        IN.stop_raw[(s >> 8) % 3u] = ((s >> 12) & 1u) != 0u;
        IN.hall_supply_ok = ((s >> 13) & 15u) != 0u;
        IN.isense_mv = (uint16_t)(s >> 16);
        IN.supply_mv = (uint16_t)(s >> 5);
        IN.isense_valid = (s & 1u) != 0u;
        IN.supply_valid = (s & 2u) != 0u;
        T += (s >> 30);
        ctl017_monitor_step(&M, &IN, T);
        if ((i % 997) == 0) {
            (void)ctl017_monitor_clear_faults(&M);
        }
        if (V()->position_valid) {
            CHECK(V()->hall_config_complete && V()->hall_supply_ok);
        }
    }
    CHECK(1);
}

static void test_stationary_edge_no_reference(void)
{
    cfg_complete();
    start();
    run(20);
    CHECK(V()->inputs_settled);
    IN.stop_raw[1] = true; /* contact change, no Hall count */
    run(50);
    CHECK(!V()->position_valid);
    CHECK_EQ(V()->at_stop_id, CTL017_STOP_NONE);
    /* Moving away and stopping, then a stationary edge: still nothing. */
    IN.stop_raw[1] = false;
    move(30);
    run(500);
    CHECK(!V()->moving);
    IN.stop_raw[1] = true;
    run(50);
    CHECK(!V()->position_valid);
}

static void test_stationary_chatter_no_reference(void)
{
    cfg_complete();
    start();
    run(20);
    for (int i = 0; i < 400; i++) {
        IN.stop_raw[i % 3 == 2 ? 2 : 0] = ((i / 7) & 1) != 0; /* slow and fast toggles */
        run(1 + (uint32_t)(i % 11));
        CHECK(!V()->position_valid);
    }
    /* Single-count dither (vibration) is no movement evidence either. */
    IN.stop_raw[0] = false;
    IN.stop_raw[2] = false;
    run(20);
    for (int i = 0; i < 60; i++) {
        IN.hall_counter += (i & 1) ? (uint32_t)-1 : 1u;
        IN.stop_raw[0] = (i >= 20);
        run(1);
    }
    CHECK(!V()->position_valid);
}

static void test_static_sensor_at_start_no_reference(void)
{
    cfg_complete();
    start();
    IN.stop_raw[1] = true;
    run(30);
    CHECK(V()->inputs_settled);
    CHECK(!V()->position_valid);
    CHECK_EQ(V()->at_stop_id, CTL017_STOP_NONE);
}

/* After clearing the fault the position stays invalid, a stationary edge
 * does not bring it back, and a fresh qualifying mark does. */
static void check_needs_fresh_mark(void)
{
    CHECK_EQ(ctl017_monitor_clear_faults(&M), 0);
    run(20);
    CHECK_EQ(V()->faults, 0);
    CHECK(!V()->position_valid);
    IN.stop_raw[0] = false;
    IN.stop_raw[1] = false;
    IN.stop_raw[2] = false;
    run(20);
    IN.stop_raw[1] = true; /* stationary */
    run(20);
    CHECK(!V()->position_valid);
    IN.stop_raw[1] = false;
    run(20);
    move(-30);
    IN.stop_raw[0] = true; /* going down onto L1000 */
    move(-10);
    CHECK(V()->position_valid);
    CHECK_EQ(V()->faults, 0);
    CHECK(V()->position_um < 100000 && V()->position_um > 100000 - 1000);
}

static void test_f09_clear_needs_fresh_mark(void)
{
    cfg_complete();
    start();
    qualify_at_l1000_up();
    IN.stop_raw[1] = true;
    run(10);
    CHECK(V()->faults & CTL017_FAULT_F09_STOP_SENSORS);
    CHECK(!V()->position_valid);
    IN.stop_raw[1] = false;
    run(10);
    check_needs_fresh_mark();
}

static void test_f01_clear_needs_fresh_mark(void)
{
    cfg_complete();
    start();
    qualify_at_l1000_up();
    IN.lower_limit_raw = true;
    IN.upper_limit_raw = true;
    run(10);
    CHECK(V()->faults & CTL017_FAULT_F01_END_SWITCHES);
    CHECK(!V()->position_valid);
    IN.lower_limit_raw = false;
    IN.upper_limit_raw = false;
    run(10);
    check_needs_fresh_mark();
}

/* Brief v3 scope item 4 (D6): a Hall supply loss clears the reference even
 * at confirmed standstill, where no F05 is raised. The position must not
 * come back when the supply returns: only a fresh qualifying mark (homing)
 * restores it. Added by fw9-lift-motion-fix: no test failed when the
 * unreference() on supply loss was removed (mutation M8). */
static void test_supply_blip_at_standstill_keeps_position_invalid(void)
{
    cfg_complete();
    start();
    qualify_at_l1000_up();
    run(200); /* standstill: moving false, no F05 on loss */
    CHECK(V()->position_valid);
    CHECK(!V()->moving);
    IN.hall_supply_ok = false;
    run(1);
    CHECK(!V()->position_valid);
    CHECK_EQ(V()->faults, 0);
    IN.hall_supply_ok = true;
    run(1);
    CHECK(!V()->position_valid);
    run(200);
    CHECK(!V()->position_valid);
    CHECK_EQ(V()->faults, 0);
}

static void test_f05_clear_needs_fresh_mark(void)
{
    cfg_complete();
    start();
    qualify_at_l1000_up();
    ctl017_monitor_set_driving(&M, true);
    IN.hall_supply_ok = false;
    run(10);
    CHECK(V()->faults & CTL017_FAULT_F05_HALL_SUPPLY);
    ctl017_monitor_set_driving(&M, false);
    IN.hall_supply_ok = true;
    run(10);
    check_needs_fresh_mark();
}

static void test_f02_paths_need_fresh_mark(void)
{
    /* Count jump. */
    cfg_complete();
    start();
    qualify_at_l1000_up();
    IN.hall_counter += 50u;
    run(1);
    CHECK(V()->faults & CTL017_FAULT_F02_HALL);
    run(200);
    check_needs_fresh_mark();
    /* Impossible stop sequence. */
    start();
    qualify_at_l1000_up();
    IN.stop_raw[0] = false;
    move(30);
    IN.stop_raw[2] = true;
    move(10);
    CHECK(V()->diag & CTL017_DIAG_STOP_SEQUENCE);
    IN.stop_raw[2] = false;
    run(200);
    check_needs_fresh_mark();
    /* Cross-check failure. */
    start();
    qualify_at_l1000_up();
    IN.stop_raw[0] = false;
    move(1000);
    IN.stop_raw[1] = true;
    move(10);
    CHECK(V()->diag & CTL017_DIAG_XCHECK);
    run(200);
    check_needs_fresh_mark();
}

static void test_supply_loss_and_config_change_need_fresh_mark(void)
{
    cfg_complete();
    start();
    qualify_at_l1000_up();
    IN.hall_supply_ok = false; /* at standstill: no fault, no position */
    run(200);
    CHECK(!V()->position_valid);
    IN.hall_supply_ok = true;
    run(10);
    check_needs_fresh_mark();
    start();
    qualify_at_l1000_up();
    P.mon.hall_edge_mode = CTL017_HALL_EDGES_X2;
    run(1);
    P.mon.hall_edge_mode = CTL017_HALL_EDGES_X4;
    run(200);
    check_needs_fresh_mark();
}

int main(void)
{
    RUN(test_debounce);
    RUN(test_unconfigured_never_valid);
    RUN(test_static_reference_at_start);
    RUN(test_no_sensor_at_start_unreferenced);
    RUN(test_reference_on_edge_and_xcheck);
    RUN(test_xcheck_failure_raises_f02);
    RUN(test_rereference_option);
    RUN(test_edge_offsets_applied);
    RUN(test_two_stops_active_f09);
    RUN(test_two_stops_at_start);
    RUN(test_stop_sequence_impossible);
    RUN(test_stop_sequence_wrong_direction);
    RUN(test_same_stop_twice_ok);
    RUN(test_hall_jump);
    RUN(test_hall_noise_dither);
    RUN(test_counter_wrap_16_and_32);
    RUN(test_direction_parameter);
    RUN(test_config_change_unreferences);
    RUN(test_hall_supply);
    RUN(test_supply_blip_at_standstill_keeps_position_invalid);
    RUN(test_end_switches);
    RUN(test_analog);
    RUN(test_inputs_bits);
    RUN(test_params_valid);
    RUN(test_ain_limits);
    RUN(test_random_inputs_no_crash);
    RUN(test_stationary_edge_no_reference);
    RUN(test_stationary_chatter_no_reference);
    RUN(test_static_sensor_at_start_no_reference);
    RUN(test_f09_clear_needs_fresh_mark);
    RUN(test_f01_clear_needs_fresh_mark);
    RUN(test_f05_clear_needs_fresh_mark);
    RUN(test_f02_paths_need_fresh_mark);
    RUN(test_supply_loss_and_config_change_need_fresh_mark);
    TEST_MAIN_END();
}
