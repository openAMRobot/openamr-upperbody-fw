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
        ctl017_node_step(&N, &IN, false, T);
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
    KA_ON = true;
    run(1000);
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
    TEST_MAIN_END();
}
