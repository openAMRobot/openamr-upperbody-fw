/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Host tests for the CTL-017 node (no motion module): command rules and
 * cmd_result, status assembly on the wire, aux outputs over CAN, monitor
 * parameters over SDO, malformed frames, CAN loss and bus-off.
 */
#include <string.h>

#include "ctl017/ctl017_node.h"
#include "test_util.h"

#define BASE 0x01u
#define ID_TPDO1 (0x180u + CTL017_NODE_ID)
#define ID_TPDO2 (0x280u + CTL017_NODE_ID)
#define ID_RPDO1 (0x200u + CTL017_NODE_ID)
#define ID_RPDO2 (0x300u + CTL017_NODE_ID)
#define ID_EMCY (0x080u + CTL017_NODE_ID)
#define ID_SDO_RX (0x600u + CTL017_NODE_ID)
#define ID_SDO_TX (0x580u + CTL017_NODE_ID)
#define MAXF 4096

static ctl017_node_t N;
static ctl017_board_inputs_t IN;
static co_frame_t TX[MAXF];
static unsigned NTX;
static uint32_t T, LAST_HB;
static bool HB_ON, BUS_OFF;

static bool cap(void *ctx, const co_frame_t *f)
{
    (void)ctx;
    if (NTX < MAXF) {
        TX[NTX++] = *f;
    }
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

static void run(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        T++;
        if (HB_ON && T - LAST_HB >= 100u) {
            uint8_t s = 0x05;
            rx(0x700u + BASE, 1, &s);
            LAST_HB = T;
        }
        ctl017_node_step(&N, &IN, BUS_OFF, T);
    }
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

static unsigned count_emcy(uint16_t code)
{
    unsigned n = 0;
    for (unsigned i = 0; i < NTX; i++) {
        if (TX[i].id == ID_EMCY && (TX[i].data[0] | (TX[i].data[1] << 8)) == code) {
            n++;
        }
    }
    return n;
}

static const co_frame_t *sdo_w(uint16_t idx, uint8_t sub, uint32_t v, uint8_t size)
{
    uint8_t cmd = (uint8_t)(0x23u | ((uint8_t)(4u - size) << 2));
    uint8_t d[8] = {cmd, (uint8_t)idx, (uint8_t)(idx >> 8), sub,
                    (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
    NTX = 0;
    rx(ID_SDO_RX, 8, d);
    return last(ID_SDO_TX);
}

static uint32_t sdo_r(uint16_t idx, uint8_t sub)
{
    uint8_t d[8] = {0x40, (uint8_t)idx, (uint8_t)(idx >> 8), sub, 0, 0, 0, 0};
    NTX = 0;
    rx(ID_SDO_RX, 8, d);
    const co_frame_t *r = last(ID_SDO_TX);
    if (r == NULL || r->data[0] == 0x80u) {
        return 0xDEADBEEFu;
    }
    return (uint32_t)r->data[4] | ((uint32_t)r->data[5] << 8) | ((uint32_t)r->data[6] << 16) |
           ((uint32_t)r->data[7] << 24);
}

static bool sdo_ok(const co_frame_t *r)
{
    return r != NULL && r->data[0] == 0x60u;
}

static void nmt(uint8_t cs)
{
    uint8_t d[2] = {cs, CTL017_NODE_ID};
    rx(0x000, 2, d);
}

static void cmd(uint8_t seq, uint8_t op, uint8_t stop)
{
    uint8_t d[3] = {seq, op, stop};
    rx(ID_RPDO1, 3, d);
}

static void aux(uint8_t on, uint8_t dim, uint8_t getac)
{
    uint8_t d[3] = {on, dim, getac};
    rx(ID_RPDO2, 3, d);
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
#ifdef CTL017_PERMIT_OD
    c.permit_event_timer_ms = 200; /* test value; the permit build requires it */
#endif
    c.product_code = 0x11;
    c.revision = 0x00010000u;
    return c;
}

/* Test values, not proposals. */
static void write_params(void)
{
    CHECK(sdo_ok(sdo_w(0x2100, 1, 100000, 4)));
    CHECK(sdo_ok(sdo_w(0x2100, 2, 275000, 4)));
    CHECK(sdo_ok(sdo_w(0x2100, 3, 450000, 4)));
    CHECK(sdo_ok(sdo_w(0x2101, 1, 100000, 4)));
    CHECK(sdo_ok(sdo_w(0x2101, 3, 2000, 4)));
    CHECK(sdo_ok(sdo_w(0x2101, 4, 3000, 4)));
    CHECK(sdo_ok(sdo_w(0x2101, 26, 5, 2)));
    CHECK(sdo_ok(sdo_w(0x2101, 27, 50, 2)));
    CHECK(sdo_ok(sdo_w(0x2101, 29, 1, 1)));
    CHECK(sdo_ok(sdo_w(0x2102, 1, 4, 1)));
    CHECK(sdo_ok(sdo_w(0x2102, 2, 1, 1)));
    CHECK(sdo_ok(sdo_w(0x2102, 3, 20, 2)));
    CHECK(sdo_ok(sdo_w(0x2102, 4, 2000, 2)));
    CHECK(sdo_ok(sdo_w(0x2102, 5, 500, 2)));
    CHECK(sdo_ok(sdo_w(0x2102, 6, 5000, 2)));
    CHECK(sdo_ok(sdo_w(0x2102, 7, 10000, 4)));
    CHECK(sdo_ok(sdo_w(0x2102, 8, 18000, 2)));
    CHECK(sdo_ok(sdo_w(0x2102, 9, 32000, 2)));
    CHECK(sdo_ok(sdo_w(0x2102, 10, 20000, 2)));
}

static void setup(bool params, bool operational)
{
    memset(&N, 0, sizeof(N));
    memset(&IN, 0, sizeof(IN));
    IN.hall_supply_known = true;
    IN.hall_supply_ok = true;
    IN.isense_valid = true;
    IN.isense_mv = 500;
    IN.supply_valid = true;
    IN.supply_mv = 2400;
    NTX = 0;
    T = 1000;
    LAST_HB = 0;
    HB_ON = true;
    BUS_OFF = false;
    ctl017_app_config_t c = config();
    CHECK_EQ(ctl017_node_init(&N, &c, cap, NULL, NULL, 32, T), CTL017_APP_OK);
    run(1);
    if (params) {
        write_params();
    }
    if (operational) {
        nmt(0x01);
    }
    run(300);
}

static void test_boot_status(void)
{
    setup(false, true);
    const co_frame_t *s1 = last(ID_TPDO1);
    CHECK(s1 != NULL);
    CHECK_EQ(s1->dlc, 8);
    /* Without sensor_debounce_ms the inputs never settle: INIT. */
    CHECK_EQ(s1->data[0], CTL017_STATE_INIT);
    CHECK_EQ(s1->data[2] | (s1->data[3] << 8), CTL017_POSITION_UNKNOWN);
    CHECK_EQ(s1->data[4], CTL017_STOP_NONE);
    CHECK_EQ(s1->data[5], 0);    /* last_seq */
    CHECK_EQ(s1->data[6], 0xFF); /* cmd_result: no command */
    CHECK(s1->data[1] & CTL017_FLAG_RECOVERY_REQUIRED);
    CHECK(!(s1->data[1] & CTL017_FLAG_POSITION_VALID));
    const co_frame_t *s2 = last(ID_TPDO2);
    CHECK(s2 != NULL);
    CHECK_EQ(s2->data[7], CTL017_AUX_GETAC_EN); /* light off, Getac on */
    CHECK_EQ(s2->data[2] | (s2->data[3] << 8), 0xFFFF); /* current: no config */
    const ctl017_drive_req_t *d = ctl017_node_drive(&N);
    CHECK(!d->enable && d->duty_permille == 0u);
}

static void test_move_not_available(void)
{
    setup(true, true);
    IN.stop_raw[1] = true;
    run(50);
    cmd(1, CTL017_OP_MOVE_TO_STOP, 2);
    run(150);
    const co_frame_t *s1 = last(ID_TPDO1);
    CHECK_EQ(s1->data[5], 1);
    CHECK_EQ(s1->data[6], CTL017_RESULT_NOT_AVAILABLE);
    cmd(2, CTL017_OP_START_HOMING, 0);
    run(150);
    CHECK_EQ(last(ID_TPDO1)->data[6], CTL017_RESULT_NOT_AVAILABLE);
    cmd(3, CTL017_OP_STOP, 0);
    run(150);
    CHECK_EQ(last(ID_TPDO1)->data[5], 3);
    CHECK_EQ(last(ID_TPDO1)->data[6], 0);
    CHECK(!ctl017_node_drive(&N)->enable);
}

static void test_invalid_stop_and_unknown_op(void)
{
    setup(true, true);
    cmd(5, CTL017_OP_MOVE_TO_STOP, 3);
    run(150);
    CHECK_EQ(last(ID_TPDO1)->data[6], 1);
    cmd(6, 9, 0);
    run(150);
    CHECK_EQ(last(ID_TPDO1)->data[6], 9);
    cmd(7, 0xFF, 0xFF);
    run(150);
    CHECK_EQ(last(ID_TPDO1)->data[5], 7);
    CHECK_EQ(last(ID_TPDO1)->data[6], 9);
}

static void test_seq_rules(void)
{
    setup(true, true);
    cmd(10, CTL017_OP_MOVE_TO_STOP, 0);
    run(10);
    CHECK_EQ(N.cmd_result, CTL017_RESULT_NOT_AVAILABLE);
    /* Keep-alive: identical, echoes, not executed again. */
    cmd(10, CTL017_OP_MOVE_TO_STOP, 0);
    run(10);
    CHECK_EQ(N.cmd_result, CTL017_RESULT_NOT_AVAILABLE);
    CHECK_EQ(N.seq_conflicts, 0);
    /* Same seq, other content: 10, nothing else. */
    cmd(10, CTL017_OP_MOVE_TO_STOP, 1);
    run(10);
    CHECK_EQ(N.cmd_result, 10);
    CHECK_EQ(N.seq_conflicts, 1);
    CHECK_EQ(N.last_stop_id, 0);
    cmd(11, CTL017_OP_STOP, 0);
    run(150);
    CHECK_EQ(last(ID_TPDO1)->data[5], 11);
    CHECK_EQ(last(ID_TPDO1)->data[6], 0);
    /* seq 0 is a normal seq after start-up. */
    setup(true, true);
    cmd(0, CTL017_OP_STOP, 0);
    run(150);
    CHECK_EQ(last(ID_TPDO1)->data[5], 0);
    CHECK_EQ(last(ID_TPDO1)->data[6], 0);
}

static void test_short_rpdo_ignored(void)
{
    setup(true, true);
    uint8_t d[2] = {1, 1};
    rx(ID_RPDO1, 2, d);
    run(150);
    CHECK_EQ(last(ID_TPDO1)->data[6], 0xFF);
    CHECK(sdo_r(0x2300, 3) >= 1u);
    /* Before OPERATIONAL a command is not processed. */
    setup(true, false);
    cmd(1, CTL017_OP_STOP, 0);
    run(10);
    CHECK_EQ(N.cmd_result, CTL017_RESULT_NONE);
}

/* Moves the Hall counter by counts, one count per ms. */
static void move(int32_t counts)
{
    int32_t step = (counts > 0) ? 1 : -1;
    for (int32_t i = 0; i != counts; i += step) {
        IN.hall_counter = (uint32_t)((int32_t)IN.hall_counter + step);
        run(1);
    }
}

/* U21-3: a stop-sensor edge without Hall movement never sets
 * POSITION_VALID on the wire. */
static void test_stationary_edge_no_position_on_the_wire(void)
{
    setup(true, true);
    IN.stop_raw[1] = true;
    run(150);
    const co_frame_t *s1 = last(ID_TPDO1);
    CHECK(!(s1->data[1] & CTL017_FLAG_POSITION_VALID));
    CHECK(!(s1->data[1] & CTL017_FLAG_AT_STOP));
    CHECK_EQ(s1->data[2] | (s1->data[3] << 8), 0xFFFF);
    CHECK_EQ(s1->data[4], CTL017_STOP_NONE);
}

static void test_position_on_the_wire(void)
{
    setup(true, true);
    /* Lift goes up onto L1175 (Hall movement), then stands: the debounced
     * edge is a qualifying reference mark. Mark at the 5th count. */
    move(30);
    IN.stop_raw[1] = true;
    move(5);
    run(150);
    const co_frame_t *s1 = last(ID_TPDO1);
    CHECK(s1->data[1] & CTL017_FLAG_POSITION_VALID);
    CHECK(s1->data[1] & CTL017_FLAG_AT_STOP);
    CHECK(s1->data[1] & CTL017_FLAG_MOTOR_POWER_PRESENT);
    CHECK_EQ(s1->data[2] | (s1->data[3] << 8), 2750);
    CHECK_EQ(s1->data[4], 1);
    CHECK_EQ(s1->data[0], CTL017_STATE_IDLE);
    const co_frame_t *s2 = last(ID_TPDO2);
    CHECK_EQ(s2->data[0] & 7, CTL017_IN_STOP1);
    CHECK(s2->data[0] & CTL017_IN_HALL_SUPPLY);
    CHECK_EQ(s2->data[2] | (s2->data[3] << 8), 0); /* 0 mA at the offset */
    CHECK_EQ(sdo_r(0x2300, 5), 24000);
}

static void test_fault_emcy_and_clear(void)
{
    setup(true, true);
    IN.stop_raw[0] = true;
    IN.stop_raw[2] = true;
    run(150);
    const co_frame_t *s1 = last(ID_TPDO1);
    CHECK_EQ(s1->data[0], CTL017_STATE_FAULT);
    CHECK(s1->data[1] & CTL017_FLAG_FAULT_PRESENT);
    CHECK(last(ID_TPDO2)->data[7] & CTL017_AUX_F09);
    CHECK_EQ(count_emcy(0xFF09), 1);
    CHECK_EQ(sdo_r(0x2002, 0) & CTL017_FAULT_F09_STOP_SENSORS, CTL017_FAULT_F09_STOP_SENSORS);
    CHECK_EQ(sdo_r(0x1001, 0) & 0x81u, 0x81u);
    cmd(1, CTL017_OP_CLEAR_FAULT, 0);
    run(150);
    CHECK_EQ(last(ID_TPDO1)->data[6], 7); /* condition still present */
    IN.stop_raw[2] = false;
    run(20);
    cmd(2, CTL017_OP_CLEAR_FAULT, 0);
    run(150);
    CHECK_EQ(last(ID_TPDO1)->data[6], 0);
    CHECK(!(last(ID_TPDO1)->data[1] & CTL017_FLAG_FAULT_PRESENT));
    /* No fault: accepted no-op (D9). */
    cmd(3, CTL017_OP_CLEAR_FAULT, 0);
    run(150);
    CHECK_EQ(last(ID_TPDO1)->data[6], 0);
}

static void test_aux_over_can(void)
{
    setup(true, true);
    aux(1, 60, 1);
    run(150);
    CHECK(ctl017_node_aux(&N)->light_on);
    CHECK_EQ(ctl017_node_aux(&N)->light_duty_permille, 600);
    CHECK_EQ(last(ID_TPDO2)->data[7], CTL017_AUX_LIGHT_ON | CTL017_AUX_GETAC_EN);
    aux(1, 60, 0);
    run(150);
    CHECK(!ctl017_node_aux(&N)->getac_on);
    /* Out of range: refused, last good kept. */
    aux(2, 60, 1);
    run(10);
    CHECK(ctl017_node_aux(&N)->light_on);
    CHECK(!ctl017_node_aux(&N)->getac_on);
    /* Heartbeat loss: light off, Getac on. */
    HB_ON = false;
    run(400);
    CHECK(!ctl017_node_link_ok(&N));
    CHECK(!ctl017_node_aux(&N)->light_on);
    CHECK(ctl017_node_aux(&N)->getac_on);
    HB_ON = true;
    run(200);
    CHECK(ctl017_node_link_ok(&N));
    CHECK(!ctl017_node_aux(&N)->light_on);
    aux(1, 30, 1);
    run(10);
    CHECK(ctl017_node_aux(&N)->light_on);
    /* SDO write of 0x2011 is a request too. */
    CHECK(sdo_ok(sdo_w(0x2011, 1, 0, 1)));
    run(10);
    CHECK(!ctl017_node_aux(&N)->light_on);
}

static void test_bus_off(void)
{
    setup(true, true);
    aux(1, 100, 1);
    run(10);
    CHECK(ctl017_node_aux(&N)->light_on);
    BUS_OFF = true;
    run(10);
    CHECK(!ctl017_node_aux(&N)->light_on);
    CHECK(ctl017_node_aux(&N)->getac_on);
    BUS_OFF = false;
    run(10);
    CHECK_EQ(sdo_r(0x2300, 9), 1);
}

static void test_monitor_params_sdo(void)
{
    setup(false, false);
    /* Out of range values are refused, in PRE-OPERATIONAL only. */
    const co_frame_t *r = sdo_w(0x2102, 1, 3, 1);
    CHECK(r != NULL && r->data[0] == 0x80u);
    CHECK(sdo_ok(sdo_w(0x2102, 1, 2, 1)));
    CHECK_EQ(sdo_r(0x2102, 1), 2);
    CHECK(sdo_ok(sdo_w(0x2100, 2, 275000, 4)));
    r = sdo_w(0x2100, 3, 200000, 4); /* below stop 1 */
    CHECK(r != NULL && r->data[0] == 0x80u);
    CHECK(sdo_ok(sdo_w(0x2102, 8, 18000, 2)));
    r = sdo_w(0x2102, 9, 10000, 2); /* max below min */
    CHECK(r != NULL && r->data[0] == 0x80u);
    nmt(0x01);
    run(1);
    r = sdo_w(0x2102, 1, 4, 1);
    CHECK(r != NULL && r->data[0] == 0x80u);
    CHECK_EQ(sdo_r(0x2102, 0), 10);
    CHECK_EQ(sdo_r(0x2300, 0), 9);
    /* Unconfigured monitor: diagnostic flags readable. */
    CHECK(sdo_r(0x2300, 4) & CTL017_DIAG_HALL_CONFIG_INCOMPLETE);
}

static void test_reset_node_restarts_clean(void)
{
    setup(true, true);
    cmd(4, CTL017_OP_STOP, 0);
    run(10);
    ctl017_app_config_t c = config();
    CHECK_EQ(ctl017_node_init(&N, &c, cap, NULL, NULL, 32, T), CTL017_APP_OK);
    nmt(0x01);
    run(150);
    CHECK_EQ(last(ID_TPDO1)->data[5], 0);
    CHECK_EQ(last(ID_TPDO1)->data[6], 0xFF);
}

static void test_garbage_frames(void)
{
    setup(true, true);
    uint32_t s = 99;
    for (int i = 0; i < 20000; i++) {
        s = s * 1103515245u + 12345u;
        co_frame_t f;
        memset(&f, 0, sizeof(f));
        static const uint16_t ids[] = {0x000, ID_RPDO1, ID_RPDO2, ID_SDO_RX, 0x701, 0x080, 0x7FF};
        f.id = ids[(s >> 8) % 7u];
        if (f.id == 0x000) {
            f.id = ID_RPDO1; /* keep the node OPERATIONAL */
        }
        f.dlc = (uint8_t)((s >> 16) % 10u);
        f.rtr = ((s >> 20) & 15u) == 0u;
        for (unsigned k = 0; k < 8; k++) {
            f.data[k] = (uint8_t)(s >> (k * 3));
        }
        ctl017_node_rx(&N, &f, T);
        if ((i & 7) == 0) {
            run(1);
        }
        CHECK(!ctl017_node_drive(&N)->enable);
    }
    CHECK(1);
}

int main(void)
{
    RUN(test_boot_status);
    RUN(test_move_not_available);
    RUN(test_invalid_stop_and_unknown_op);
    RUN(test_seq_rules);
    RUN(test_short_rpdo_ignored);
    RUN(test_stationary_edge_no_position_on_the_wire);
    RUN(test_position_on_the_wire);
    RUN(test_fault_emcy_and_clear);
    RUN(test_aux_over_can);
    RUN(test_bus_off);
    RUN(test_monitor_params_sdo);
    RUN(test_reset_node_restarts_clean);
    RUN(test_garbage_frames);
    TEST_MAIN_END();
}
