/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Lane H build (CTL017_LIFT_MOTION, CTL017_PERMIT_OD): the motion core in
 * the node, end to end on the CAN frame level. RPDO1 commands, the RPDO3
 * permit frame, NMT, heartbeat, 0x2103 over SDO, and a simple column plant
 * behind the drive request. Synthetic test values only.
 */
#include <stdlib.h>
#include <string.h>

#include "ctl017/ctl017_node.h"
#include "ctl017/ifx007t_drive.h"
#include "ctl017/lift_motion_core.h"
#include "test_util.h"

#define BASE 0x01u
#define ID_TPDO1 (0x180u + CTL017_NODE_ID)
#define ID_RPDO1 (0x200u + CTL017_NODE_ID)
#define ID_SDO_RX (0x600u + CTL017_NODE_ID)
#define ID_SDO_TX (0x580u + CTL017_NODE_ID)
#define ID_PERMIT ((uint16_t)CTL017_PERMIT_COB_ID)
#define MAXF 512
#define UM_PER_COUNT 100
#define SWITCH_UM 360000

static ctl017_node_t N;
static ctl017_motion_core_t CORE;
static ctl017_board_inputs_t IN;
static co_frame_t TX[MAXF];
static unsigned NTX;
static uint32_t T, LAST_HB, LAST_PERMIT, LAST_KA;
static bool HB_ON, PERMIT_ON, KA_ON;
static uint16_t PBOOT, PSEQ;
static uint8_t SEQ, KA_OP, KA_STOP;
static bool BUS_OFF;
static int64_t POS_NM;
static uint32_t DRIVE_MS;
static uint32_t START_T = 1000;

static bool cap(void *ctx, const co_frame_t *f)
{
    (void)ctx;
    if (NTX >= MAXF) {
        NTX = 0;
    }
    TX[NTX++] = *f;
    return true;
}

static void rx(uint16_t id, uint8_t dlc, const uint8_t *d)
{
    co_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = id;
    f.dlc = dlc;
    if (d != NULL && dlc <= 8u) {
        memcpy(f.data, d, dlc);
    }
    ctl017_node_rx(&N, &f, T);
}

static void permit(uint8_t flag, uint8_t dlc)
{
    PSEQ++;
    uint8_t d[8] = {flag, (uint8_t)PBOOT, (uint8_t)(PBOOT >> 8), (uint8_t)PSEQ, (uint8_t)(PSEQ >> 8), 0, 0, 0};
    rx(ID_PERMIT, dlc, d);
}

static void cmd(uint8_t op, uint8_t stop)
{
    SEQ++;
    KA_OP = op;
    KA_STOP = stop;
    uint8_t d[3] = {SEQ, op, stop};
    rx(ID_RPDO1, 3, d);
    LAST_KA = T;
}

static const co_frame_t *last(uint32_t id)
{
    for (unsigned i = NTX; i > 0; i--) {
        if (TX[i - 1].id == id) {
            return &TX[i - 1];
        }
    }
    return NULL;
}

static bool sdo_w(uint16_t idx, uint8_t sub, uint32_t v, uint8_t size)
{
    uint8_t c = (uint8_t)(0x23u | ((uint8_t)(4u - size) << 2));
    uint8_t d[8] = {c, (uint8_t)idx, (uint8_t)(idx >> 8), sub, (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16),
                    (uint8_t)(v >> 24)};
    NTX = 0;
    rx(ID_SDO_RX, 8, d);
    const co_frame_t *r = last(ID_SDO_TX);
    return r != NULL && r->data[0] == 0x60u;
}

static bool sdo_r(uint16_t idx, uint8_t sub, uint32_t *v)
{
    uint8_t d[8] = {0x40, (uint8_t)idx, (uint8_t)(idx >> 8), sub, 0, 0, 0, 0};
    NTX = 0;
    rx(ID_SDO_RX, 8, d);
    const co_frame_t *r = last(ID_SDO_TX);
    if (r == NULL || (r->data[0] & 0xE0u) != 0x40u) {
        return false;
    }
    *v = (uint32_t)r->data[4] | ((uint32_t)r->data[5] << 8) | ((uint32_t)r->data[6] << 16) | ((uint32_t)r->data[7] << 24);
    return true;
}

static void nmt(uint8_t cs)
{
    uint8_t d[2] = {cs, CTL017_NODE_ID};
    rx(0x000, 2, d);
}

static void plant(void)
{
    ctl017_ifx007t_pins_t p = ctl017_ifx007t_map(ctl017_node_drive(&N));
    if (p.inh_u && p.inh_v && (p.in_u_permille || p.in_v_permille)) {
        int64_t v = 50000LL * (p.in_u_permille + p.in_v_permille) / 1000; /* nm per ms */
        POS_NM += p.in_u_permille ? v : -v;
        DRIVE_MS++;
    }
    CHECK(!(p.in_u_permille && p.in_v_permille));
    if (POS_NM < -2000000) {
        POS_NM = -2000000;
    }
    int32_t um = (int32_t)(POS_NM / 1000);
    IN.lower_limit_raw = um <= 0;
    IN.upper_limit_raw = um >= SWITCH_UM;
    int64_t c = (um >= 0) ? um / UM_PER_COUNT : -((-um + UM_PER_COUNT - 1) / UM_PER_COUNT);
    IN.hall_counter = (uint32_t)(int32_t)c;
    IN.isense_mv = (p.inh_u && (p.in_u_permille || p.in_v_permille)) ? 2000u : 0u;
}

static void run(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        T++;
        if (HB_ON && T - LAST_HB >= 100u) {
            uint8_t s = 0x05;
            rx(0x700u + BASE, 1, &s);
            LAST_HB = T;
        }
        if (PERMIT_ON && T - LAST_PERMIT >= 50u) {
            permit(1, 6);
            LAST_PERMIT = T;
        }
        if (KA_ON && SEQ != 0u && T - LAST_KA >= 100u) {
            uint8_t d[3] = {SEQ, KA_OP, KA_STOP};
            rx(ID_RPDO1, 3, d);
            LAST_KA = T;
        }
        plant();
        ctl017_node_step(&N, &IN, BUS_OFF, T);
    }
}

static ctl017_app_config_t config(void)
{
    ctl017_app_config_t c;
    memset(&c, 0, sizeof(c));
    c.base_node_id = BASE;
    c.hb_producer_ms = 100;
    c.hb_consumer_ms = 300;
    c.tpdo_inhibit_100us[0] = 100;
    c.tpdo_inhibit_100us[1] = 100;
    c.tpdo_event_ms[0] = 100;
    c.tpdo_event_ms[1] = 100;
    c.rpdo1_event_timer_ms = 300;
    c.permit_event_timer_ms = CTL017_PERMIT_TIMEOUT_DEFAULT_MS;
    c.product_code = 0x11;
    c.revision = 0x00010000u;
    return c;
}

/* Test values for every deploy-required parameter. */
static void write_params(void)
{
    CHECK(sdo_w(0x2100, 1, 5000, 4));
    CHECK(sdo_w(0x2100, 2, 180000, 4));
    CHECK(sdo_w(0x2100, 3, 355000, 4));
    CHECK(sdo_w(0x2101, 1, UM_PER_COUNT * 1000, 4));
    ctl017_lift_params_t *p = &N.app.params; /* the rest directly: 0x2101 layout is the base's */
    p->stop_tol_um = 2000;
    p->xcheck_tol_um = 2000;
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
    CHECK(sdo_w(0x2102, 1, CTL017_HALL_EDGES_X1, 1));
    CHECK(sdo_w(0x2102, 2, 1, 1));
    CHECK(sdo_w(0x2102, 3, 10, 2));
    CHECK(sdo_w(0x2102, 4, 1000, 2));  /* isense mA per V */
    CHECK(sdo_w(0x2102, 6, 10000, 2)); /* isense max mA */
    /* 0x2103 over SDO, the lane H object */
    CHECK(sdo_w(0x2103, 1, SWITCH_UM, 4));
    CHECK(sdo_w(0x2103, 2, 10000, 4));
    CHECK(sdo_w(0x2103, 3, 100, 2));
    CHECK(sdo_w(0x2103, 4, 20, 2));
    CHECK(sdo_w(0x2103, 5, 3, 2));
    CHECK(sdo_w(0x2103, 6, 2, 1));
}

static void setup(void)
{
    memset(&N, 0, sizeof(N));
    memset(&IN, 0, sizeof(IN));
    IN.hall_supply_known = true;
    IN.hall_supply_ok = true;
    IN.motor_sense_known = true;
    IN.motor_sense_ok = true;
    IN.isense_valid = true;
    NTX = 0;
    T = START_T;
    LAST_HB = LAST_PERMIT = LAST_KA = T - 200u;
    HB_ON = true;
    PERMIT_ON = false;
    KA_ON = true;
    PBOOT = 0x1234;
    PSEQ = 100;
    SEQ = 0;
    POS_NM = 100000LL * 1000;
    DRIVE_MS = 0;
    ctl017_app_config_t c = config();
    ctl017_motion_ops_t ops = ctl017_motion_core_ops(&CORE);
    CHECK_EQ(ctl017_node_init(&N, &c, cap, NULL, &ops, 32, T), CTL017_APP_OK);
    ctl017_app_set_params_validator(&N.app, ctl017_motion_node_params_valid, NULL);
    run(1);
    write_params();
    nmt(0x01);
    run(300);
}

static uint8_t result(void)
{
    return N.status.cmd_result;
}

static void test_permit_frames_gate_motion(void)
{
    setup();
    cmd(CTL017_OP_START_HOMING, 0);
    run(5);
    CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
    CHECK_EQ(DRIVE_MS, 0);
    PERMIT_ON = true;
    run(120); /* baseline + forward frames */
    cmd(CTL017_OP_START_HOMING, 0);
    run(5);
    CHECK_EQ(result(), 0);
    CHECK(DRIVE_MS > 0);
    run(20000);
    CHECK_EQ(N.status.state, CTL017_STATE_IDLE);
    cmd(CTL017_OP_MOVE_TO_STOP, 2);
    run(12000);
    CHECK_EQ(N.status.state, CTL017_STATE_IDLE);
    CHECK(abs((int)(POS_NM / 1000) - 355000) <= 2000);
}

static void test_permit_stops_on_frame_loss_and_deny(void)
{
    setup();
    PERMIT_ON = true;
    run(120);
    cmd(CTL017_OP_START_HOMING, 0);
    run(500);
    CHECK(ctl017_node_drive(&N)->enable);
    PERMIT_ON = false; /* frames stop */
    uint32_t t = 0;
    while (ctl017_node_drive(&N)->enable && t < 1000) {
        run(1);
        t++;
    }
    CHECK(t >= 150 && t <= 201); /* last frame up to 50 ms before, 200 ms timeout */
    CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
    /* deny frame */
    PERMIT_ON = true;
    run(120);
    cmd(CTL017_OP_START_HOMING, 0);
    run(300);
    CHECK(ctl017_node_drive(&N)->enable);
    permit(0, 6);
    run(1);
    CHECK(!ctl017_node_drive(&N)->enable);
    /* wrong length */
    run(120);
    cmd(CTL017_OP_START_HOMING, 0);
    run(300);
    CHECK(ctl017_node_drive(&N)->enable);
    permit(1, 5);
    run(1);
    CHECK(!ctl017_node_drive(&N)->enable);
}

static void test_nmt_withdraws(void)
{
    setup();
    PERMIT_ON = true;
    run(120);
    cmd(CTL017_OP_START_HOMING, 0);
    run(300);
    CHECK(ctl017_node_drive(&N)->enable);
    nmt(0x80); /* PRE-OPERATIONAL */
    run(1);
    CHECK(!ctl017_node_drive(&N)->enable);
    nmt(0x01);
    run(30);  /* one frame: baseline only */
    CHECK(!N.permit.valid);
    run(100);
    CHECK(N.permit.valid);
    uint32_t before = DRIVE_MS;
    run(500);
    CHECK_EQ(DRIVE_MS, before); /* no resume after the NMT round trip */
}

static void test_heartbeat_and_keepalive_stop(void)
{
    setup();
    PERMIT_ON = true;
    run(120);
    cmd(CTL017_OP_START_HOMING, 0);
    run(300);
    KA_ON = false;
    uint32_t t = 0;
    while (ctl017_node_drive(&N)->enable && t < 1000) {
        run(1);
        t++;
    }
    CHECK(t <= 301);
    /* Review item 5: keep-alive loss latches F07 (OD 0x2010 F07 row);
     * a new homing needs CLEAR_FAULT first. */
    CHECK((N.status.faults & CTL017_FAULT_F07_SUPERVISION) != 0u);
    CHECK_EQ(result(), CTL017_RESULT_HEARTBEAT_STALE);
    KA_ON = true;
    run(1000);
    cmd(CTL017_OP_START_HOMING, 0);
    run(5);
    CHECK_EQ(result(), CTL017_RESULT_FAULT_ACTIVE);
    cmd(CTL017_OP_CLEAR_FAULT, 0);
    run(5);
    CHECK_EQ(N.status.faults & CTL017_FAULT_F07_SUPERVISION, 0);
    cmd(CTL017_OP_START_HOMING, 0);
    run(300);
    CHECK(ctl017_node_drive(&N)->enable);
    HB_ON = false;
    t = 0;
    while (ctl017_node_drive(&N)->enable && t < 1000) {
        run(1);
        t++;
    }
    CHECK(t <= 301);
    CHECK((N.status.faults & CTL017_FAULT_F07_SUPERVISION) != 0u);
}

/* Review item 5: only the accepted command keeps a run alive. A command
 * refused BUSY during the run, repeated with its own seq, must not refresh
 * the keep-alive; the run stops at the accepted command's deadline with F07. */
static void test_keepalive_only_from_accepted(void)
{
    setup();
    PERMIT_ON = true;
    run(120);
    cmd(CTL017_OP_START_HOMING, 0); /* accepted, seq A */
    run(200);
    CHECK(ctl017_node_drive(&N)->enable);
    uint32_t last_a = LAST_KA;
    cmd(CTL017_OP_MOVE_TO_STOP, 1); /* seq B, refused BUSY */
    run(1);
    CHECK_EQ(result(), CTL017_RESULT_BUSY);
    /* The base controller now repeats B only (KA_OP/KA_STOP/SEQ are B). */
    while (T < last_a + 299u) {
        run(1);
    }
    CHECK(ctl017_node_drive(&N)->enable); /* +299 after the last A */
    CHECK_EQ(result(), CTL017_RESULT_BUSY);
    run(2);
    CHECK(!ctl017_node_drive(&N)->enable); /* stopped at the A deadline */
    CHECK((N.status.faults & CTL017_FAULT_F07_SUPERVISION) != 0u);
    /* The run's async 12 is not written over B's result. */
    CHECK_EQ(result(), CTL017_RESULT_BUSY);
    uint32_t before = DRIVE_MS;
    run(2000);
    CHECK_EQ(DRIVE_MS, before);
}

/* Review item 5: the asynchronous result is applied once, to the run's own
 * sequence; a late repeat of an earlier accepted command is never a new
 * request and never refreshes. */
static void test_async_result_once(void)
{
    setup();
    PERMIT_ON = true;
    run(120);
    cmd(CTL017_OP_START_HOMING, 0);
    run(300);
    CHECK(ctl017_node_drive(&N)->enable);
    PERMIT_ON = false;
    run(300);
    CHECK(!ctl017_node_drive(&N)->enable);
    CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
    uint8_t seq_home = SEQ;
    run(1000);
    CHECK(!N.mout.busy);
    /* CLEAR_FAULT is accepted (0) and stays 0: the stopped run's 0x80 was
     * reported once and is not applied again to a later command. */
    cmd(CTL017_OP_CLEAR_FAULT, 0);
    run(5);
    CHECK_EQ(result(), 0);
    run(500);
    CHECK_EQ(result(), 0);
    /* A late repeat of the earlier accepted homing frame is never a new
     * request: nothing moves, the wire result and seq do not change. */
    PERMIT_ON = true;
    run(200);
    uint8_t seq_clear = SEQ;
    uint8_t d[3] = {seq_home, CTL017_OP_START_HOMING, 0};
    rx(ID_RPDO1, 3, d);
    run(500);
    CHECK_EQ(N.status.last_seq, seq_clear);
    CHECK_EQ(result(), 0);
    CHECK(!N.mout.busy);
    CHECK(!ctl017_node_drive(&N)->enable);
}

/* Self-review of item 5: a repeat of an earlier accepted STOP (its seq and
 * content) that arrives during a later run still stops that run. */
static void test_stale_stop_repeat_still_stops(void)
{
    setup();
    PERMIT_ON = true;
    run(120);
    cmd(CTL017_OP_START_HOMING, 0); /* accepted */
    run(100);
    CHECK(ctl017_node_drive(&N)->enable);
    cmd(CTL017_OP_STOP, 0); /* accepted STOP, seq S */
    uint8_t seq_stop = SEQ;
    run(1000);
    CHECK(!N.mout.busy);
    cmd(CTL017_OP_START_HOMING, 0); /* new accepted run */
    run(100);
    CHECK(ctl017_node_drive(&N)->enable);
    uint8_t d[3] = {seq_stop, CTL017_OP_STOP, 0};
    rx(ID_RPDO1, 3, d); /* the old STOP again (seq S = previous accepted) */
    run(2);
    CHECK(!(ctl017_node_drive(&N)->enable && !ctl017_node_drive(&N)->brake));
    run(1000);
    CHECK(!ctl017_node_drive(&N)->enable);
}

static void test_0x2103_rules(void)
{
    setup();
    /* only in PRE-OPERATIONAL */
    CHECK(!sdo_w(0x2103, 3, 50, 2));
    nmt(0x80);
    run(5);
    CHECK(sdo_w(0x2103, 3, 50, 2));
    CHECK(!sdo_w(0x2103, 6, 3, 1));            /* duty supervisor 0, 1, 2 only */
    CHECK(!sdo_w(0x2103, 1, 352000, 4));       /* stop 2 would be < 5 mm below the switch */
    CHECK(sdo_w(0x2103, 7, 60, 2));
    CHECK(!sdo_w(0x2103, 8, 61, 2));           /* on-time > window */
}

static void test_reason_and_diagnostics(void)
{
    setup();
    uint32_t v = 0;
    CHECK(sdo_r(0x2104, 8, &v));
    CHECK_EQ(v & 0xFFu, 0); /* configuration complete */
    PERMIT_ON = true;
    run(120);
    CHECK(sdo_r(0x2104, 1, &v));
    CHECK_EQ(v & 0xFFu, 1);
    PSEQ++;
    uint8_t d[6] = {0, (uint8_t)PBOOT, (uint8_t)(PBOOT >> 8), (uint8_t)PSEQ, (uint8_t)(PSEQ >> 8), 0x5A};
    PERMIT_ON = false;
    rx(ID_PERMIT, 6, d);
    run(2);
    CHECK(sdo_r(0x2104, 2, &v));
    CHECK_EQ(v & 0xFFu, 0x5A); /* reason copied, not interpreted */
    CHECK(sdo_r(0x2104, 1, &v));
    CHECK_EQ(v & 0xFFu, 0);
    CHECK(sdo_r(0x2104, 3, &v));
    CHECK_EQ(v & 0xFFFFu, PBOOT);
    /* parameter missing: reported */
    N.app.params.motion.ramp_ms = 0;
    run(2);
    CHECK(sdo_r(0x2104, 8, &v));
    CHECK_EQ(v & 0xFFu, CTL017_CFG_DRIVE);
}

static void test_sdo_write_never_permits(void)
{
    setup();
    /* Writing the permit object over SDO is aborted (local control) and
     * never creates a permit; heartbeats alone never do either (P12). */
    CHECK(!sdo_w((uint16_t)CTL017_PERMIT_OD_INDEX, 1, 1, 1));
    CHECK(!sdo_w((uint16_t)CTL017_PERMIT_OD_INDEX, 3, PSEQ + 1u, 2));
    CHECK(!sdo_w((uint16_t)CTL017_PERMIT_OD_INDEX, 3, PSEQ + 2u, 2));
    run(50);
    CHECK(!N.permit.valid);
    cmd(CTL017_OP_START_HOMING, 0);
    run(5);
    CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
    run(500);
    CHECK_EQ(DRIVE_MS, 0);
}

static void test_no_replay_after_regrant(void)
{
    setup();
    PERMIT_ON = true;
    run(120);
    cmd(CTL017_OP_START_HOMING, 0);
    run(300);
    PERMIT_ON = false;
    run(300);
    CHECK(!ctl017_node_drive(&N)->enable);
    uint32_t before = DRIVE_MS;
    PERMIT_ON = true; /* the keep-alive keeps repeating the old command seq */
    run(1000);
    CHECK_EQ(DRIVE_MS, before);
}

static void test_clock_wrap_in_node(void)
{
    /* A full homing and move across the 32-bit tick wrap. */
    START_T = 0xFFFFFFFFu - 600u;
    setup();
    START_T = 1000;
    PERMIT_ON = true;
    run(120);
    cmd(CTL017_OP_START_HOMING, 0);
    run(20000);
    CHECK(N.clock.now > 0xFFFFFFFFull);
    CHECK(N.permit.valid);
    CHECK_EQ(N.status.state, CTL017_STATE_IDLE);
    cmd(CTL017_OP_MOVE_TO_STOP, 1);
    run(8000);
    CHECK_EQ(N.status.state, CTL017_STATE_IDLE);
    CHECK(abs((int)(POS_NM / 1000) - 180000) <= 2000);
}

static void test_clock_backwards_in_node(void)
{
    setup();
    PERMIT_ON = true;
    run(120);
    cmd(CTL017_OP_START_HOMING, 0);
    run(300);
    CHECK(ctl017_node_drive(&N)->enable);
    T -= 5000u; /* the board tick goes backwards */
    LAST_HB = LAST_PERMIT = LAST_KA = T;
    run(1);
    CHECK(!ctl017_node_drive(&N)->enable);
    CHECK(!N.permit.valid);
    CHECK((N.status.faults & CTL017_FAULT_F07_SUPERVISION) != 0u);
    run(200); /* time runs again from the held value */
    CHECK(N.permit.valid);
    uint32_t before = DRIVE_MS;
    run(500);
    CHECK_EQ(DRIVE_MS, before);
}

static void test_overrun_in_node(void)
{
    setup();
    PERMIT_ON = true;
    run(120);
    cmd(CTL017_OP_START_HOMING, 0);
    run(300);
    ctl017_node_report_overrun(&N);
    run(1);
    CHECK(!ctl017_node_drive(&N)->enable);
    CHECK((N.status.faults & CTL017_FAULT_F07_SUPERVISION) != 0u);
}

/* ---- platform-fw #84 consumer vectors (read only, at 7f470f15) ----------
 * permit_ctl_01_admission, _02_during_motion, _03_recovery, translated as
 * brief v3 scope item 7 says (fw9-lift-motion-fix Phase 2):
 *  - permit_timeout_s 0.3 (TEST VALUE) -> 200 ms (0x1402:05 default);
 *  - abstract wire -> the 6-byte RPDO3 frame, flag 1 / 0, reason 0 NONE;
 *  - producer_session Sx -> boot identity field Sx; establishing a session is
 *    the baseline frame of that boot (never a grant), so a vector's first
 *    "permit seq n" is the frame after the baseline;
 *  - every reject name (NO_PERMIT, PERMIT_FALSE, PERMIT_EXPIRED,
 *    PERMIT_DUPLICATE, PERMIT_OUT_OF_ORDER, PERMIT_WRONG_SESSION) -> cmd_result
 *    0x80; the cause is checked on the transport diagnostics counters;
 *  - local_ok false -> motor power absent (cmd_result 11);
 *  - vector times are scaled to the 200 ms timeout (see each case);
 *  - MOVE_TO_STOP vectors start homed: homing under boot S0 first, then the
 *    vector's session S1 is a producer boot change.
 * Differences, kept to the brief v3 rule: duplicate (same seq) does not
 * withdraw, it only does not refresh; tested as "a duplicate never keeps the
 * permit alive". producer_restart: seq 1 of S2 is the baseline, so S2 needs
 * one more forward frame before a grant. */
#define S0 0x5300u
#define S1 0x5301u
#define S2 0x5302u

static void pf(uint16_t boot, uint16_t seq, uint8_t flag)
{
    uint8_t d[8] = {flag, (uint8_t)boot, (uint8_t)(boot >> 8), (uint8_t)seq, (uint8_t)(seq >> 8), 0, 0, 0};
    rx(ID_PERMIT, 6, d);
}

static bool driving(void)
{
    const ctl017_drive_req_t *d = ctl017_node_drive(&N);
    return d->enable && !d->brake && d->dir != 0 && d->duty_permille > 0u;
}

static bool stopped(void)
{
    return !driving() && N.status.target_stop_id == CTL017_STOP_NONE && N.status.state != CTL017_STATE_MOVING &&
           N.status.state != CTL017_STATE_HOMING;
}

/* Vector start state: OPERATIONAL, idle; homed if want_homed (under S0). */
static void v_start(bool want_homed)
{
    setup();
    PERMIT_ON = false;
    if (want_homed) {
        PBOOT = S0;
        PERMIT_ON = true;
        run(120);
        cmd(CTL017_OP_START_HOMING, 0);
        uint32_t t = 0;
        while (!(N.status.state == CTL017_STATE_IDLE && (N.status.flags & CTL017_FLAG_POSITION_VALID)) &&
               t < 30000u) {
            run(10);
            t += 10;
        }
        CHECK_EQ(N.status.state, CTL017_STATE_IDLE);
        CHECK(N.status.flags & CTL017_FLAG_POSITION_VALID);
        PERMIT_ON = false;
        run(300); /* S0 permit expired */
        CHECK(!N.permit.valid);
    }
}

/* producer_session Sx: the baseline frame of boot Sx. */
static void session(uint16_t boot, uint16_t seq0)
{
    pf(boot, seq0, 1);
}

static void test_v84_admission(void)
{
    for (int k = 0; k < 2; k++) {
        bool mv = k == 0;
        uint8_t op = mv ? CTL017_OP_MOVE_TO_STOP : CTL017_OP_START_HOMING;
        uint8_t st = mv ? 1u : 0u; /* L1175 */
        uint8_t run_state = mv ? CTL017_STATE_MOVING : CTL017_STATE_HOMING;

        /* no_permit: session, no permit frame */
        v_start(mv);
        session(S1, 0);
        cmd(op, st);
        run(5);
        CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
        CHECK(!driving());
        /* false: permit value false */
        v_start(mv);
        session(S1, 0);
        uint32_t fr = N.permit.flag_rejects;
        pf(S1, 1, 0);
        cmd(op, st);
        run(5);
        CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
        CHECK(N.permit.flag_rejects > fr);
        CHECK(!driving());
        /* missing: no session at all */
        v_start(mv);
        cmd(op, st);
        run(5);
        CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
        /* stale: 0.4 s at 0.3 s timeout -> 201 ms at 200 ms */
        v_start(mv);
        session(S1, 0);
        pf(S1, 1, 1);
        run(1);
        CHECK(N.permit.valid);
        uint32_t to = N.permit.timeouts;
        run(200);
        cmd(op, st);
        run(5);
        CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
        CHECK(N.permit.timeouts > to);
        /* duplicate: a repeated seq never keeps the permit alive (brief v3:
         * no refresh, no withdraw). 0.1 s -> 150 ms; command at 250 ms. */
        v_start(mv);
        session(S1, 0);
        pf(S1, 1, 1);
        run(150);
        uint32_t rep = N.permit.repeats;
        pf(S1, 1, 1);
        CHECK(N.permit.repeats > rep);
        run(100);
        cmd(op, st);
        run(5);
        CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
        /* out_of_order: seq 5 then 3 withdraws at once */
        v_start(mv);
        session(S1, 4);
        pf(S1, 5, 1);
        run(100);
        CHECK(N.permit.valid);
        uint32_t bw = N.permit.backwards;
        pf(S1, 3, 1);
        CHECK(!N.permit.valid);
        CHECK(N.permit.backwards > bw);
        cmd(op, st);
        run(5);
        CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
        /* wrong_session: session S1, frame of S0 */
        v_start(mv);
        session(S1, 0);
        uint32_t bc = N.permit.boot_changes;
        pf(S0, 1, 1);
        CHECK(N.permit.boot_changes > bc);
        cmd(op, st);
        run(5);
        CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
        /* heartbeat_only (HB_ON stays true in every case) */
        v_start(mv);
        run(500);
        cmd(op, st);
        run(5);
        CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
        /* valid */
        v_start(mv);
        session(S1, 0);
        pf(S1, 1, 1);
        cmd(op, st);
        run(5);
        CHECK_EQ(result(), 0);
        CHECK_EQ(N.status.state, run_state);
        CHECK(driving());
        /* local_check: valid permit, motor power absent */
        v_start(mv);
        IN.motor_sense_ok = false;
        run(20);
        session(S1, 0);
        pf(S1, 1, 1);
        cmd(op, st);
        run(5);
        CHECK_EQ(result(), CTL017_RESULT_MOTOR_POWER);
        CHECK(!driving());
    }
}

/* Valid admission under S1 with frames 0 (baseline) and 1. */
static void v_running(bool mv)
{
    v_start(mv);
    session(S1, 0);
    pf(S1, 1, 1);
    cmd(mv ? CTL017_OP_MOVE_TO_STOP : CTL017_OP_START_HOMING, mv ? 2u : 0u); /* L1350 */
    run(5);
    CHECK_EQ(result(), 0);
    CHECK(driving());
}

static void test_v84_during_motion(void)
{
    for (int k = 0; k < 2; k++) {
        bool mv = k == 0;
        /* expiry: frames at 0 and 0.2 s (timeout 0.3) -> 0 and 100 ms
         * (timeout 200); moving at last+199 ms, stopped at last+200 ms. */
        v_running(mv);
        run(95);
        pf(S1, 2, 1);
        run(199);
        CHECK(driving());
        run(1);
        CHECK(stopped());
        CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
        /* withdrawal: flag 0 at 0.1 s */
        v_running(mv);
        run(95);
        pf(S1, 2, 0);
        run(1);
        CHECK(stopped());
        CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
        /* bad frame while moving: seq 5 then 4 */
        v_start(mv);
        session(S1, 4);
        pf(S1, 5, 1);
        cmd(mv ? CTL017_OP_MOVE_TO_STOP : CTL017_OP_START_HOMING, mv ? 2u : 0u);
        run(100);
        CHECK(driving());
        pf(S1, 4, 1);
        run(1);
        CHECK(stopped());
        /* STOP is accepted without a valid permit, at 0.1 s and at 0.5 s */
        v_running(mv);
        run(95);
        cmd(CTL017_OP_STOP, 0);
        run(1);
        CHECK_EQ(result(), 0);
        CHECK(!driving());
        run(400);
        CHECK(!N.permit.valid);
        cmd(CTL017_OP_STOP, 0);
        run(1);
        CHECK_EQ(result(), 0);
        CHECK(stopped());
    }
}

static void test_v84_recovery(void)
{
    /* no_resume */
    v_running(true);
    run(95);
    pf(S1, 2, 0);
    run(1);
    CHECK(stopped());
    run(99);
    pf(S1, 3, 1);
    run(1);
    CHECK(N.permit.valid);
    run(50);
    pf(S1, 4, 1);
    run(40);
    CHECK(stopped()); /* the old target is not resumed */
    cmd(CTL017_OP_MOVE_TO_STOP, 1);
    run(5);
    CHECK_EQ(result(), 0);
    CHECK_EQ(N.status.target_stop_id, 1);
    CHECK(driving());

    /* producer_restart */
    v_start(true);
    session(S1, 99);
    pf(S1, 100, 1);
    cmd(CTL017_OP_MOVE_TO_STOP, 2);
    run(5);
    CHECK(driving());
    run(95);
    pf(S2, 1, 1); /* first frame of the new boot */
    run(1);
    CHECK(stopped());
    CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
    run(49);
    /* Review item 5: a command while the stop is still settling is refused
     * BUSY (5) and keeps that result; the stopped run's 0x80 is reported
     * once and no longer overwrites a later command's result. */
    CHECK(N.mout.busy);
    cmd(CTL017_OP_MOVE_TO_STOP, 2);
    run(1);
    CHECK_EQ(result(), CTL017_RESULT_BUSY);
    run(100);
    CHECK_EQ(result(), CTL017_RESULT_BUSY);
    CHECK(!N.mout.busy);
    pf(S1, 101, 1); /* old boot again */
    cmd(CTL017_OP_MOVE_TO_STOP, 2);
    run(5);
    CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
    run(45);
    pf(S2, 1, 1); /* translation: S2 baseline ... */
    pf(S2, 2, 1); /* ... then a forward frame grants */
    cmd(CTL017_OP_MOVE_TO_STOP, 2);
    run(5);
    CHECK_EQ(result(), 0);
    CHECK(driving());

    /* ctl017_restart: own reset; the first frame after it is a baseline */
    v_start(false);
    session(S1, 0);
    pf(S1, 1, 1);
    run(5);
    CHECK(N.permit.valid);
    nmt(0x81); /* reset node: the board resets the MCU; model it with a fresh node */
    START_T = T + 1u;
    setup();
    START_T = 1000;
    PERMIT_ON = false;
    pf(S1, 2, 1);
    cmd(CTL017_OP_START_HOMING, 0);
    run(5);
    CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
    CHECK(!driving());
}

/* Brief v3 Tests: "delayed and replayed command after a producer or
 * consumer restart" (spec 4.4, platform-sw #159 on this side). A command
 * frame that arrives after the restart, before the new session has two
 * forward frames, is refused with 0x80; a keep-alive repeat of the old
 * seq never starts motion. The residual window (new boot already granted,
 * then the old frame arrives with a new seq) is accepted: LiftCommand has
 * no boot identity, OD-5. That case is pinned here so a change is visible;
 * it is not a claim that #159 is resolved. */
/* The last command frame again, same seq (a replay or a keep-alive). */
static void rx_last_cmd_again(void)
{
    uint8_t d[3] = {SEQ, KA_OP, KA_STOP};
    rx(ID_RPDO1, 3, d);
}

static void test_delayed_command_after_restart(void)
{
    /* consumer: NMT reset communication, delayed command right after */
    v_start(true);
    session(S1, 0);
    pf(S1, 1, 1);
    run(5);
    CHECK(N.permit.valid);
    nmt(0x82);
    run(1);
    CHECK(!N.permit.valid);
    nmt(0x01);
    run(1);
    cmd(CTL017_OP_MOVE_TO_STOP, 2); /* delayed frame */
    run(5);
    /* F-2 (Evans, 17 Dec): no valid permit answers 0x80 even though reset
     * communication also left the heartbeat consumer stale. */
    CHECK(!ctl017_node_link_ok(&N));
    CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
    CHECK(!driving());
    pf(S1, 2, 1); /* first frame after the transition: baseline only */
    rx_last_cmd_again();
    run(5);
    CHECK(!driving());
    pf(S1, 3, 1); /* session holds again; the keep-alive repeat is no command */
    rx_last_cmd_again();
    run(20);
    CHECK(!driving());

    /* producer: boot change, delayed command before the new grant */
    v_start(true);
    session(S1, 0);
    pf(S1, 1, 1);
    run(5);
    pf(S2, 1, 1);
    cmd(CTL017_OP_MOVE_TO_STOP, 1);
    run(5);
    CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
    CHECK(!driving());
    pf(S2, 2, 1);
    rx_last_cmd_again(); /* replayed with the same seq: keep-alive, ignored */
    run(20);
    CHECK(!driving());

    /* residual window, OD-5: the new boot has granted, a delayed frame with
     * a new seq is indistinguishable from a fresh command. */
    cmd(CTL017_OP_MOVE_TO_STOP, 1);
    run(5);
    CHECK_EQ(result(), 0);
    CHECK(driving());
}

/* Review item 3: the board polls CAN (ctl017_node_rx) before the step in
 * the same tick. A permit frame that arrives exactly timeout_ms after the
 * last refresh must not keep the old run alive: the old permit expires
 * first, the frame can only open a new generation, and the run accepted
 * under the old generation stops. Boundaries 199 / 200 / 201 ms. */
static void tick_rx_then_step(uint16_t boot, uint16_t seq)
{
    T++;
    pf(boot, seq, 1); /* RX first, as board_main.c can_poll() */
    plant();
    ctl017_node_step(&N, &IN, BUS_OFF, T);
}

static void test_permit_expiry_before_refresh(void)
{
    static const uint32_t gap[3] = {199u, 200u, 201u};
    for (int k = 0; k < 3; k++) {
        v_running(false); /* homing under S1 */
        tick_rx_then_step(S1, 2); /* last refresh at T */
        CHECK(driving());
        uint32_t gen = N.permit.generation;
        run(gap[k] - 1u);
        if (gap[k] == 201u) {
            CHECK(!driving()); /* stale at +200 already, before the frame */
            continue;
        }
        CHECK(driving());
        tick_rx_then_step(S1, 3);
        if (gap[k] == 199u) {
            CHECK(driving()); /* fresh: same generation, run continues */
            CHECK_EQ(N.permit.generation, gen);
        } else {
            CHECK(!driving()); /* +200: expired before the refresh */
            CHECK(N.permit.generation != gen);
            CHECK_EQ(result(), CTL017_RESULT_NO_PERMIT);
            run(500);
            CHECK(!driving()); /* the new generation never resumes the old run */
        }
    }
}

/* Review item 3: time going backwards seen first by an RX call in a tick
 * must still reach the motion step of that tick (latched), even though the
 * step's own clock update sees no discontinuity. */
static void test_clock_backwards_seen_in_rx(void)
{
    v_running(false);
    PERMIT_ON = true;
    LAST_PERMIT = T;
    run(20);
    CHECK(driving());
    T -= 5000u;
    LAST_HB = LAST_PERMIT = LAST_KA = T;
    uint8_t s = 0x05;
    rx(0x700u + BASE, 1, &s); /* RX on the backwards tick */
    plant();
    ctl017_node_step(&N, &IN, BUS_OFF, T); /* same tick: no new discontinuity */
    CHECK(!driving());
    CHECK(!N.permit.valid);
    CHECK((N.status.faults & CTL017_FAULT_F07_SUPERVISION) != 0u);
    run(1);
    CHECK(!driving());
}

/* Brief v3 Tests: CAN bus-off and recovery, and a saturated IS reading,
 * end to end in the lane H node (the core tests use a flag in the
 * harness). Periodic permit frames (50 ms) keep the permit valid.
 * Bus-off during a move: drive off at once, F07 latched, position kept, no
 * resume after recovery; CLEAR_FAULT then a new command moves again.
 * Saturated ADC during a move: drive off, F03, position invalid. */
static void v_running_fed(void)
{
    v_start(true);
    PBOOT = S2;
    PERMIT_ON = true;
    run(120);
    CHECK(N.permit.valid);
    cmd(CTL017_OP_MOVE_TO_STOP, 2);
    run(5);
    CHECK_EQ(result(), 0);
    CHECK(driving());
}

static void test_bus_off_and_adc_saturated_in_node(void)
{
    v_running_fed();
    run(50);
    CHECK(driving());
    BUS_OFF = true;
    run(1);
    CHECK(!driving());
    run(300);
    BUS_OFF = false;
    run(500);
    CHECK(!driving());
    CHECK_EQ(N.status.state, CTL017_STATE_FAULT);
    CHECK(N.status.faults & CTL017_FAULT_F07_SUPERVISION);
    CHECK(N.status.flags & CTL017_FLAG_POSITION_VALID);
    CHECK(ctl017_node_link_ok(&N));
    cmd(CTL017_OP_CLEAR_FAULT, 0);
    run(5);
    CHECK_EQ(N.status.faults & CTL017_FAULT_F07_SUPERVISION, 0);
    CHECK(!driving()); /* no resume */
    cmd(CTL017_OP_MOVE_TO_STOP, 2);
    run(5);
    CHECK_EQ(result(), 0);
    CHECK(driving());

    v_running_fed();
    run(150); /* past the inrush blanking */
    CHECK(driving());
    IN.isense_saturated = true;
    run(200);
    CHECK(!driving());
    CHECK(N.status.faults & CTL017_FAULT_F03_OVERCURRENT);
    CHECK(!(N.status.flags & CTL017_FLAG_POSITION_VALID));
    IN.isense_saturated = false;
    PERMIT_ON = false;
}

int main(void)
{
    RUN(test_permit_frames_gate_motion);
    RUN(test_permit_stops_on_frame_loss_and_deny);
    RUN(test_nmt_withdraws);
    RUN(test_heartbeat_and_keepalive_stop);
    RUN(test_0x2103_rules);
    RUN(test_reason_and_diagnostics);
    RUN(test_sdo_write_never_permits);
    RUN(test_no_replay_after_regrant);
    RUN(test_clock_wrap_in_node);
    RUN(test_clock_backwards_in_node);
    RUN(test_overrun_in_node);
    RUN(test_v84_admission);
    RUN(test_v84_during_motion);
    RUN(test_v84_recovery);
    RUN(test_delayed_command_after_restart);
    RUN(test_bus_off_and_adc_saturated_in_node);
    RUN(test_permit_expiry_before_refresh);
    RUN(test_keepalive_only_from_accepted);
    RUN(test_async_result_once);
    RUN(test_stale_stop_repeat_still_stops);
    RUN(test_clock_backwards_seen_in_rx);
    TEST_MAIN_END();
}
