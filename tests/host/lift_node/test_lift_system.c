/* SPDX-License-Identifier: MIT */
/*
 * System test on the host: the CTL-017 node and core with the real ifx007t, hall2 and internal_cutoff
 * implementations, against a model of the Hexalift column. The model has what the column has: the
 * internal end switches open the motor circuit at both ends (a bypass diode lets it drive away from
 * the end), there is no switch signal, the Hall supply and the driver supply are separate.
 *
 * Simulation only: speeds, currents and thresholds are placeholders, not measurements.
 */
#include "test_harness.h"

#include "oamr/hall2.h"
#include "oamr/ifx007t.h"
#include "oamr/internal_cutoff.h"
#include "oamr/lift_node.h"
#include "../lift_core/lift_test_profile.h"

#include <string.h>

typedef struct {
    double pos_um;
    ifx007t_pins_t pins;
    bool jam;
    bool open_lead;
    bool hall_lost;
    bool supply_lost;
    uint16_t hall_frozen;
    bool bad_pins;     /* W driven, or both IN high with INH high */
    bool inh_on_fault; /* INH high in a step where a fault is latched and not braking */
} plant_t;

#define SPEED_UM_PER_MS 20.0 /* 20 mm/s */

static plant_t plant;
static ifx007t_motor_t motor;
static ifx007t_sense_t sense;
static hall2_t hall;
static internal_cutoff_t cutoff;
static lift_core_t core;
static lift_node_t node;
static uint32_t now;
static uint16_t pseq;
static uint8_t cseq;
static bool granting;
static bool keeping;
static uint8_t keep_op;
static uint8_t keep_stop;
static lift_config_t profile;

static void port_inh(void *ctx, bool u, bool v, bool w)
{
    (void)ctx;
    plant.pins.inh_u = u;
    plant.pins.inh_v = v;
    plant.pins.inh_w = w;
}

static void port_in(void *ctx, bool u, bool v, bool w)
{
    (void)ctx;
    plant.pins.in_u = u;
    plant.pins.in_v = v;
    plant.pins.in_w = w;
}

static lift_motor_cmd_t plant_cmd(void)
{
    const ifx007t_pins_t *p = &plant.pins;

    if (p->inh_w || p->in_w || (p->in_u && p->in_v)) {
        plant.bad_pins = true;
    }
    if (!p->inh_u || !p->inh_v) {
        return LIFT_MOTOR_OFF;
    }
    if (p->in_u && !p->in_v) {
        return LIFT_MOTOR_UP;
    }
    if (!p->in_u && p->in_v) {
        return LIFT_MOTOR_DOWN;
    }
    return LIFT_MOTOR_BRAKE;
}

static bool conducts(lift_motor_cmd_t c)
{
    if (plant.open_lead || plant.supply_lost) {
        return false;
    }
    if (c == LIFT_MOTOR_DOWN) {
        return plant.pos_um > 0.0; /* lower switch open: the diode blocks downward current */
    }
    if (c == LIFT_MOTOR_UP) {
        return plant.pos_um < 350000.0;
    }
    return false;
}

static double plant_current_ma(void)
{
    const lift_motor_cmd_t c = plant_cmd();

    if ((c != LIFT_MOTOR_UP && c != LIFT_MOTOR_DOWN) || !conducts(c)) {
        return 0.0;
    }
    return plant.jam ? 9000.0 : 3000.0;
}

static void plant_ms(void)
{
    const lift_motor_cmd_t c = plant_cmd();

    if (conducts(c) && !plant.jam) {
        plant.pos_um += c == LIFT_MOTOR_UP ? SPEED_UM_PER_MS : -SPEED_UM_PER_MS;
        plant.pos_um = plant.pos_um < 0.0 ? 0.0 : plant.pos_um > 350000.0 ? 350000.0 : plant.pos_um;
    }
}

static uint16_t read_counter(void *ctx)
{
    (void)ctx;
    if (plant.hall_lost) {
        return plant.hall_frozen;
    }
    plant.hall_frozen = (uint16_t)(int32_t)(plant.pos_um / 209.2 + 1000.0);
    return plant.hall_frozen;
}

static bool hall_supply_ok(void *ctx)
{
    (void)ctx;
    return true;
}

static bool read_raw(void *ctx, uint16_t *vs, uint16_t *is)
{
    const double vs_mv = plant.supply_lost ? 0.0 : 24000.0 * OAMR_LIFT_VS_RATIO_PPM / 1e6;
    const double is_mv = plant_current_ma() / OAMR_LIFT_K_ILIS * OAMR_LIFT_IS_OHM;

    (void)ctx;
    *vs = (uint16_t)(vs_mv * OAMR_LIFT_ADC_MAX / OAMR_LIFT_ADC_REF_MV);
    *is = (uint16_t)(is_mv * OAMR_LIFT_ADC_MAX / OAMR_LIFT_ADC_REF_MV);
    return true;
}

static bool send_ok(void *ctx, const lift_frame_t *f, bool priority)
{
    (void)ctx;
    (void)f;
    (void)priority;
    return true;
}

static void rx(uint16_t id, uint8_t dlc, const uint8_t *d)
{
    lift_frame_t f;

    (void)memset(&f, 0, sizeof(f));
    f.id = id;
    f.dlc = dlc;
    (void)memcpy(f.data, d, dlc);
    lift_node_rx(&node, &f, now, true);
}

static void send_permit(uint8_t flag)
{
    uint8_t d[6] = {flag, 0x34u, 0x12u, 0u, 0u, flag == 1u ? 0u : 6u};

    pseq++;
    d[3] = (uint8_t)(pseq & 0xFFu);
    d[4] = (uint8_t)(pseq >> 8);
    rx(0x410u, 6u, d);
}

static void send_cmd(uint8_t seq, uint8_t op, uint8_t stop_id)
{
    const uint8_t d[3] = {seq, op, stop_id};
    rx(0x210u, 3u, d);
}

static uint8_t command(uint8_t op, uint8_t stop_id)
{
    keep_op = op;
    keep_stop = stop_id;
    send_cmd(++cseq, op, stop_id);
    keeping = true;
    return core.result;
}

/* One loop pass: frames of the base controller and the host, the node, the plant. */
static void pass(void)
{
    now++;
    if (now % 100u == 0u) {
        const uint8_t st = LIFT_NMT_OPERATIONAL;
        rx(0x701u, 1u, &st);
        if (keeping) {
            send_cmd(cseq, keep_op, keep_stop);
        }
    }
    if (granting && now % 50u == 0u) {
        send_permit(1u);
    }
    lift_node_step(&node, now, true);
    lift_node_tx(&node, now, send_ok, NULL);
    if ((core.faults != 0u) && plant_cmd() != LIFT_MOTOR_OFF) {
        plant.inh_on_fault = true;
    }
    plant_ms();
}

static void run(uint32_t ms)
{
    uint32_t i;

    for (i = 0u; i < ms; ++i) {
        pass();
    }
}

static void run_until_idle(uint32_t max_ms)
{
    uint32_t i;

    for (i = 0u; i < max_ms && !(core.phase == LIFT_PHASE_IDLE); ++i) {
        pass();
    }
    keeping = false;
    run(10u);
}

static void setup_profile(double pos_um, const lift_config_t *cfg)
{
    const ifx007t_port_t port = {port_inh, port_in, NULL};
    const ifx007t_sense_config_t sc = {read_raw, NULL, OAMR_LIFT_ADC_REF_MV, OAMR_LIFT_ADC_MAX, OAMR_LIFT_VS_RATIO_PPM,
                                       OAMR_LIFT_IS_OHM, OAMR_LIFT_K_ILIS, OAMR_LIFT_IS_FAULT_MV};
    const hall2_config_t hc = {read_counter, hall_supply_ok, NULL, OAMR_LIFT_HALL_UP_SIGN, OAMR_LIFT_HALL_MAX_STEP};
    lift_hw_t hw;
    uint32_t i;

    (void)memset(&plant, 0, sizeof(plant));
    plant.pos_um = pos_um;
    ifx007t_motor_init(&motor, &port);
    ifx007t_sense_init(&sense, &sc);
    hall2_init(&hall, &hc);
    CHECK(internal_cutoff_init(&cutoff, &oamr_lift_cutoff_config));
    hw.motor.ops = &ifx007t_motor_ops;
    hw.motor.ctx = &motor;
    hw.position.ops = &hall2_ops;
    hw.position.ctx = &hall;
    hw.supply.ops = &ifx007t_sense_ops;
    hw.supply.ctx = &sense;
    hw.end_stop.ops = &internal_cutoff_ops;
    hw.end_stop.ctx = &cutoff;
    now = 0u;
    pseq = 0u;
    cseq = 0u;
    granting = false;
    keeping = false;
    lift_core_init(&core, cfg, &hw);
    lift_node_init(&node, &oamr_lift_node_config, &core);
    lift_node_step(&node, now, true);
    for (i = 0u; i < 541u; ++i) { /* duty rest after the reset; the Hall is sampled every second */
        now += 1000u;
        lift_node_step(&node, now, true);
    }
    {
        const uint8_t start[2] = {0x01u, 0x10u};
        const uint8_t st = LIFT_NMT_OPERATIONAL;
        rx(0x000u, 2u, start);
        rx(0x701u, 1u, &st);
    }
    send_cmd(0u, LIFT_OP_STOP, 0u); /* baseline */
    granting = true;
    run(200u);
    CHECK(node.permit.valid);
}

static void setup(double pos_um)
{
    profile = lift_test_profile();
    setup_profile(pos_um, &profile);
}

static bool inh_low(void)
{
    return !plant.pins.inh_u && !plant.pins.inh_v && !plant.pins.inh_w;
}

static void test_bottom_start(void)
{
    lift_status_t s;

    setup(0.0);
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    run_until_idle(60000u);
    lift_core_status(&core, &s);
    CHECK(s.homed && s.faults == 0u);
    CHECK(s.at_stop && s.stop_id == 0u);
    CHECK(plant.pos_um >= 5000.0 && plant.pos_um < 6000.0);
    CHECK(inh_low());
    CHECK(!plant.bad_pins);
}

static void test_mid_stroke_home_and_moves(void)
{
    lift_status_t s;
    static const uint8_t order[] = {2u, 1u, 0u, 2u};
    static const double target[] = {5000.0, 175000.0, 345000.0};
    size_t i;

    setup(123456.0);
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    run_until_idle(60000u);
    lift_core_status(&core, &s);
    CHECK(s.homed);
    for (i = 0u; i < sizeof(order); ++i) {
        if (!lift_duty_allows(&core.duty, 50000u)) {
            run(540001u); /* S3: the rest of the cycle before the next long move */
        }
        CHECK(command(LIFT_OP_MOVE_TO_STOP, order[i]) == LIFT_RESULT_OK);
        run_until_idle(30000u);
        lift_core_status(&core, &s);
        CHECK(s.cmd_result == LIFT_RESULT_OK);
        CHECK(s.at_stop && s.stop_id == order[i]); /* the accurate stop reports its ID */
        CHECK(plant.pos_um > target[order[i]] - 2000.0 && plant.pos_um < target[order[i]] + 2000.0);
        CHECK(node.last_status[4] == order[i]);
        CHECK(inh_low());
    }
    CHECK(!plant.bad_pins);
}

static void test_jam(void)
{
    lift_status_t s;

    setup(200000.0);
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    run(1000u);
    plant.jam = true;
    run_until_idle(5000u);
    lift_core_status(&core, &s);
    CHECK((s.faults & (LIFT_FAULT_OVERCURRENT | LIFT_FAULT_STALL)) != 0u);
    CHECK(!s.homed);
    CHECK(inh_low());
    plant.jam = false;
    keeping = true; /* repeats of the old command, healthy permit */
    run(3000u);
    CHECK(inh_low());
    CHECK(!plant.inh_on_fault);
}

static void test_broken_lead(void)
{
    lift_status_t s;

    setup(200000.0);
    plant.open_lead = true;
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    run_until_idle(10000u);
    lift_core_status(&core, &s);
    CHECK(!s.homed); /* no false home: the back-off up does not conduct either */
    CHECK((s.faults & LIFT_FAULT_CUTOFF) != 0u);
    CHECK(inh_low());
    CHECK(!plant.inh_on_fault);
}

static void test_lost_hall(void)
{
    lift_status_t s;

    setup(200000.0);
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    run(1000u);
    plant.hall_lost = true;
    run_until_idle(5000u);
    lift_core_status(&core, &s);
    CHECK((s.faults & LIFT_FAULT_STALL) != 0u); /* current flows, no edges */
    CHECK(!s.homed);
    CHECK(inh_low());
}

static void test_lost_supply(void)
{
    lift_status_t s;

    setup(200000.0);
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    run(1000u);
    plant.supply_lost = true;
    run_until_idle(5000u);
    lift_core_status(&core, &s);
    CHECK(s.cmd_result == LIFT_RESULT_NO_MOTOR_POWER);
    CHECK(s.faults == 0u);
    CHECK(!s.homed); /* silence and no current, but the supply is gone: not a cut-off */
    plant.supply_lost = false;
    keeping = true;
    run(3000u);
    CHECK(inh_low());
    CHECK(core.phase == LIFT_PHASE_IDLE);
}

static void test_permit_withdraw_while_moving(void)
{
    lift_status_t s;
    double stopped_at;

    setup(0.0);
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    run_until_idle(60000u);
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 2u) == LIFT_RESULT_OK);
    run(2000u);
    granting = false;
    send_permit(0u);
    run(1u);
    CHECK(inh_low());
    stopped_at = plant.pos_um;
    granting = true;
    run(3000u); /* granted again, the old command still repeated */
    CHECK(inh_low());
    CHECK(plant.pos_um == stopped_at);
    lift_core_status(&core, &s);
    CHECK(s.homed && !s.at_stop && s.position_um > 30000);
    keeping = false;
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_OK);
    run_until_idle(30000u);
    lift_core_status(&core, &s);
    CHECK(s.at_stop && s.stop_id == 1u);
}

static void test_shipped_profile_refuses_motion(void)
{
    /* M6: the shipped placeholder profile with a healthy column, link and grant: no HOME, no MOVE. */
    uint32_t i;

    setup_profile(100000.0, &oamr_lift_config);
    CHECK(command(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NOT_AVAILABLE);
    core.homed = true;
    CHECK(command(LIFT_OP_MOVE_TO_STOP, 1u) == LIFT_RESULT_NOT_AVAILABLE);
    for (i = 0u; i < 2000u; ++i) {
        pass();
        CHECK(inh_low() && !plant.pins.in_u && !plant.pins.in_v && !plant.pins.in_w);
    }
    CHECK(plant.pos_um == 100000.0);
}

int main(void)
{
    RUN(test_bottom_start);
    RUN(test_mid_stroke_home_and_moves);
    RUN(test_jam);
    RUN(test_broken_lead);
    RUN(test_lost_hall);
    RUN(test_lost_supply);
    RUN(test_permit_withdraw_while_moving);
    RUN(test_shipped_profile_refuses_motion);
    return TEST_END();
}
