/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * No-motion equivalence trace (brief v3 Tests: "with every lane H option off
 * the image behaves exactly like the base branch; head light, Getac and TPDO
 * layout regression").
 *
 * Drives the CTL-017 node through a fixed, deterministic scenario using only
 * the public node API of the base branch (176d0e1, unchanged signatures) and
 * prints every transmitted frame plus every change of the drive request,
 * aux outputs and lift status, one line each, with the tick. The same file
 * compiled against the base sources gives golden/no_motion_176d0e1.trace;
 * test_no_motion_equiv runs it on this tree and compares byte for byte.
 *
 * The scenario covers: boot in PRE-OPERATIONAL, the full parameter set over
 * SDO, an SDO read of every index 0x1000..0x2FFF sub 0..40 (aborts too),
 * NMT start/stop/pre-op/reset-comm/reset-node, every RPDO1 op incl. unknown
 * ops and short frames, head light and Getac requests incl. dim and link
 * loss, the lane H COB-IDs 0x410 and 0x2103/0x2104 objects (must behave as
 * in the base), heartbeat loss, bus-off, Hall motion with end switches and
 * stop sensors, faults and CLEAR_FAULT, and 20000 ticks of seeded random
 * frames, then a second OD scan so end-state counters are compared too.
 * Fixed seed, virtual time: the trace is deterministic.
 */
#include <stdio.h>
#include <string.h>

#include "ctl017/ctl017_node.h"

#define BASE 0x01u
#define NID CTL017_NODE_ID

static ctl017_node_t N;
static ctl017_board_inputs_t IN;
static uint32_t T;
static bool HB_ON, BUS_OFF;
static uint32_t LAST_HB;
static ctl017_drive_req_t last_drive;
static ctl017_aux_out_t last_aux;
static ctl017_lift_status_t last_st;
static bool have_last;
static uint32_t rng = 0x12345678u;

static uint32_t rnd(void)
{
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}

static bool cap(void *ctx, const co_frame_t *f)
{
    (void)ctx;
    printf("%u TX %03X %u", T, (unsigned)f->id, (unsigned)f->dlc);
    for (unsigned i = 0; i < f->dlc && i < 8u; i++) {
        printf(" %02X", f->data[i]);
    }
    printf("\n");
    return true;
}

static void observe(void)
{
    const ctl017_drive_req_t *d = ctl017_node_drive(&N);
    const ctl017_aux_out_t *a = ctl017_node_aux(&N);
    const ctl017_lift_status_t *s = ctl017_node_status(&N);
    if (!have_last || d->enable != last_drive.enable || d->dir != last_drive.dir ||
        d->duty_permille != last_drive.duty_permille) {
        printf("%u DRIVE en=%d dir=%d duty=%u\n", T, d->enable, d->dir, d->duty_permille);
    }
    if (!have_last || a->light_on != last_aux.light_on || a->light_duty_permille != last_aux.light_duty_permille ||
        a->getac_on != last_aux.getac_on) {
        printf("%u AUX light=%d duty=%u getac=%d\n", T, a->light_on, a->light_duty_permille, a->getac_on);
    }
    if (!have_last || s->state != last_st.state || s->flags != last_st.flags ||
        s->position_01mm != last_st.position_01mm || s->active_stop_id != last_st.active_stop_id ||
        s->last_seq != last_st.last_seq || s->cmd_result != last_st.cmd_result ||
        s->target_stop_id != last_st.target_stop_id || s->inputs != last_st.inputs ||
        s->aux_flags != last_st.aux_flags || s->motor_current_ma != last_st.motor_current_ma ||
        s->velocity_01mm_s != last_st.velocity_01mm_s || s->faults != last_st.faults) {
        printf("%u ST %u %02X %u %u %u %u %u %02X %02X %u %d %04X link=%d\n", T, s->state, s->flags,
               s->position_01mm, s->active_stop_id, s->last_seq, s->cmd_result, s->target_stop_id, s->inputs,
               s->aux_flags, s->motor_current_ma, s->velocity_01mm_s, s->faults, ctl017_node_link_ok(&N));
    }
    last_drive = *d;
    last_aux = *a;
    last_st = *s;
    have_last = true;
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
        observe();
    }
}

static void sdo_w(uint16_t idx, uint8_t sub, uint32_t v, uint8_t size)
{
    uint8_t cmd = (uint8_t)(0x23u | ((uint8_t)(4u - size) << 2));
    uint8_t d[8] = {cmd, (uint8_t)idx, (uint8_t)(idx >> 8), sub,
                    (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
    rx(0x600u + NID, 8, d);
}

static void sdo_r(uint16_t idx, uint8_t sub)
{
    uint8_t d[8] = {0x40, (uint8_t)idx, (uint8_t)(idx >> 8), sub, 0, 0, 0, 0};
    rx(0x600u + NID, 8, d);
}

static void nmt(uint8_t cs)
{
    uint8_t d[2] = {cs, NID};
    rx(0x000, 2, d);
}

static void cmd(uint8_t seq, uint8_t op, uint8_t stop)
{
    uint8_t d[3] = {seq, op, stop};
    rx(0x200u + NID, 3, d);
}

static void aux(uint8_t on, uint8_t dim, uint8_t getac)
{
    uint8_t d[3] = {on, dim, getac};
    rx(0x300u + NID, 3, d);
}

/* Test values, the same as tests/ctl017/test_node.c write_params(). */
static void write_params(void)
{
    sdo_w(0x2100, 1, 100000, 4);
    sdo_w(0x2100, 2, 275000, 4);
    sdo_w(0x2100, 3, 450000, 4);
    sdo_w(0x2101, 1, 100000, 4);
    sdo_w(0x2101, 3, 2000, 4);
    sdo_w(0x2101, 4, 3000, 4);
    sdo_w(0x2101, 26, 5, 2);
    sdo_w(0x2101, 27, 50, 2);
    sdo_w(0x2101, 29, 1, 1);
    sdo_w(0x2102, 1, 4, 1);
    sdo_w(0x2102, 2, 1, 1);
    sdo_w(0x2102, 3, 20, 2);
    sdo_w(0x2102, 4, 2000, 2);
    sdo_w(0x2102, 5, 500, 2);
    sdo_w(0x2102, 6, 5000, 2);
    sdo_w(0x2102, 7, 10000, 4);
    sdo_w(0x2102, 8, 18000, 2);
    sdo_w(0x2102, 9, 32000, 2);
    sdo_w(0x2102, 10, 20000, 2);
}

static void init_node(void)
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
    c.product_code = 0x11;
    c.revision = 0x00010000u;
    memset(&N, 0, sizeof(N));
    printf("%u INIT %d\n", T, (int)ctl017_node_init(&N, &c, cap, NULL, NULL, 32, T));
    have_last = false;
}

static void hall(int32_t step, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        IN.hall_counter = (uint32_t)((int32_t)IN.hall_counter + step);
        run(1);
    }
}

int main(void)
{
    memset(&IN, 0, sizeof(IN));
    IN.hall_supply_known = true;
    IN.hall_supply_ok = true;
    IN.isense_valid = true;
    IN.isense_mv = 500;
    IN.supply_valid = true;
    IN.supply_mv = 2400;
    T = 1000;
    HB_ON = true;
    init_node();
    run(50);

    printf("== OD scan, PRE-OPERATIONAL, no parameters\n");
    for (uint32_t idx = 0x1000; idx <= 0x2FFF; idx++) {
        for (uint8_t sub = 0; sub <= 40; sub++) {
            sdo_r((uint16_t)idx, sub);
        }
    }
    run(10);
    printf("== lane H objects written in the no-motion image\n");
    sdo_w(0x2103, 1, 360000, 4);
    sdo_w(0x2104, 1, 1, 1);
    sdo_w(0x1402, 5, 200, 2);
    sdo_w(0x1402, 1, 0x410, 4);
    run(10);

    printf("== parameters, start\n");
    write_params();
    nmt(0x01);
    run(400);

    printf("== commands\n");
    uint8_t seq = 0;
    for (uint8_t op = 0; op < 8; op++) {
        for (uint8_t st = 0; st < 5; st++) {
            cmd(++seq, op, st);
            run(30);
        }
    }
    cmd(seq, 1, 1); /* same seq, different content */
    run(30);
    uint8_t s2[2] = {++seq, 1};
    rx(0x200u + NID, 2, s2); /* short RPDO1 */
    run(30);

    printf("== permit COB-ID in the no-motion image\n");
    for (uint16_t i = 0; i < 20; i++) {
        uint8_t p[6] = {1, 0x42, 0x42, (uint8_t)i, 0, 0};
        rx(0x410, 6, p);
        run(5);
    }
    cmd(++seq, 3, 0);
    run(100);

    printf("== head light and Getac\n");
    for (uint8_t on = 0; on < 3; on++) {
        for (uint8_t dim = 0; dim <= 110; dim += 11) {
            aux(on, dim, (uint8_t)(dim & 1u));
            run(20);
        }
    }
    aux(1, 50, 0);
    run(50);
    HB_ON = false; /* link loss: aux fallback */
    run(800);
    HB_ON = true;
    run(400);
    aux(1, 100, 1);
    run(50);

    printf("== Hall, switches, stop sensors\n");
    IN.lower_limit_raw = true;
    run(100);
    hall(1, 300);
    IN.lower_limit_raw = false;
    hall(1, 300);
    IN.stop_raw[0] = true;
    run(100);
    IN.stop_raw[0] = false;
    hall(1, 400);
    IN.stop_raw[1] = true;
    run(100);
    IN.stop_raw[2] = true; /* two stops: fault */
    run(100);
    IN.stop_raw[1] = IN.stop_raw[2] = false;
    IN.upper_limit_raw = true;
    IN.lower_limit_raw = true; /* both end switches */
    run(100);
    IN.upper_limit_raw = IN.lower_limit_raw = false;
    hall(-3, 200);
    IN.hall_counter += 5000u; /* jump */
    run(100);
    IN.hall_supply_ok = false;
    run(100);
    IN.hall_supply_ok = true;
    IN.isense_saturated = true;
    run(100);
    IN.isense_saturated = false;
    IN.isense_valid = false;
    run(100);
    IN.isense_valid = true;
    IN.motor_sense_known = true;
    IN.motor_sense_ok = true;
    run(100);
    IN.motor_sense_ok = false;
    run(100);
    cmd(++seq, 2, 0); /* CLEAR_FAULT */
    run(200);

    printf("== bus-off and NMT\n");
    BUS_OFF = true;
    run(300);
    BUS_OFF = false;
    run(300);
    nmt(0x02);
    run(200);
    nmt(0x80);
    run(200);
    nmt(0x01);
    run(200);
    nmt(0x82);
    run(200);
    nmt(0x01);
    run(200);
    nmt(0x81);
    run(5);
    if (ctl017_app_rx_view(&N.app)->link.reset_node_requested) {
        printf("%u RESET_NODE\n", T);
        init_node(); /* the board resets the MCU */
    }
    run(300);
    write_params();
    nmt(0x01);
    run(300);

    printf("== random frames\n");
    static const uint16_t ids[] = {0x000, 0x080, 0x180 + NID, 0x200 + NID, 0x300 + NID, 0x400 + NID, 0x410,
                                   0x600 + NID, 0x700 + BASE, 0x700 + NID, 0x123, 0x7FF};
    for (uint32_t i = 0; i < 20000; i++) {
        uint32_t r = rnd();
        if ((r & 7u) == 0u) {
            uint8_t d[8];
            for (unsigned k = 0; k < 8; k++) {
                d[k] = (uint8_t)rnd();
            }
            uint16_t id = ids[(r >> 3) % (sizeof(ids) / sizeof(ids[0]))];
            if (id == 0x600 + NID && (d[0] & 0xE0u) != 0x40u) {
                d[0] = 0x40; /* keep SDO traffic to reads: writes are covered above */
            }
            if (id == 0x000 && d[0] == 0x81u) {
                d[0] = 0x80;
            }
            rx(id, (uint8_t)((r >> 8) % 9u), d);
        }
        if ((r & 0x3FFu) == 1u) {
            BUS_OFF = !BUS_OFF;
        }
        if ((r & 0x7FFu) == 2u) {
            HB_ON = !HB_ON;
        }
        run(1);
    }
    printf("== final OD scan (diagnostics and counters)\n");
    BUS_OFF = false;
    HB_ON = true;
    run(500);
    for (uint32_t idx = 0x1000; idx <= 0x2FFF; idx++) {
        for (uint8_t sub = 0; sub <= 40; sub++) {
            sdo_r((uint16_t)idx, sub);
        }
    }
    run(10);
    printf("== end %u\n", T);
    return 0;
}
