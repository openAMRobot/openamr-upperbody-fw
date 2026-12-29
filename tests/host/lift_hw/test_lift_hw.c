/* SPDX-License-Identifier: MIT */
/* Host tests of the lift_hw implementations: ifx007t (motor and sense), hall2, internal_cutoff. */
#include "test_harness.h"

#include "oamr/hall2.h"
#include "oamr/ifx007t.h"
#include "oamr/internal_cutoff.h"

#include <string.h>

/* ---- ifx007t motor ---------------------------------------------------------------------------- */

typedef struct {
    ifx007t_pins_t pins;
    char log[64];
    unsigned n;
    bool in_changed_while_enabled;
} pin_port_t;

static void port_inh(void *ctx, bool u, bool v, bool w)
{
    pin_port_t *p = ctx;

    p->pins.inh_u = u;
    p->pins.inh_v = v;
    p->pins.inh_w = w;
    p->log[p->n++] = (u || v || w) ? 'H' : 'h';
}

static void port_in(void *ctx, bool u, bool v, bool w)
{
    pin_port_t *p = ctx;

    if ((p->pins.inh_u && u != p->pins.in_u) || (p->pins.inh_v && v != p->pins.in_v) || (p->pins.inh_w && w != p->pins.in_w)) {
        p->in_changed_while_enabled = true;
    }
    p->pins.in_u = u;
    p->pins.in_v = v;
    p->pins.in_w = w;
    p->log[p->n++] = 'i';
}

static bool pins_eq(ifx007t_pins_t a, bool inh_u, bool inh_v, bool in_u, bool in_v)
{
    return a.inh_u == inh_u && a.inh_v == inh_v && !a.inh_w && a.in_u == in_u && a.in_v == in_v && !a.in_w;
}

static void test_truth_table(void)
{
    CHECK(pins_eq(ifx007t_pins(LIFT_MOTOR_OFF), false, false, false, false));
    CHECK(pins_eq(ifx007t_pins(LIFT_MOTOR_UP), true, true, true, false));
    CHECK(pins_eq(ifx007t_pins(LIFT_MOTOR_DOWN), true, true, false, true));
    CHECK(pins_eq(ifx007t_pins(LIFT_MOTOR_BRAKE), true, true, false, false));
    CHECK(pins_eq(ifx007t_pins((lift_motor_cmd_t)7), false, false, false, false));
}

static void test_write_order_and_no_toggle(void)
{
    static const lift_motor_cmd_t seq[] = {LIFT_MOTOR_OFF, LIFT_MOTOR_UP, LIFT_MOTOR_UP, LIFT_MOTOR_BRAKE, LIFT_MOTOR_DOWN,
                                           LIFT_MOTOR_OFF, LIFT_MOTOR_OFF, LIFT_MOTOR_DOWN, LIFT_MOTOR_UP};
    pin_port_t p;
    ifx007t_motor_t m;
    ifx007t_port_t port = {port_inh, port_in, &p};
    size_t i;

    (void)memset(&p, 0, sizeof(p));
    ifx007t_motor_init(&m, &port);
    for (i = 0u; i < sizeof(seq) / sizeof(seq[0]); ++i) {
        ifx007t_motor_ops.apply(&m, seq[i]);
        {
            const ifx007t_pins_t want = ifx007t_pins(seq[i]);
            CHECK(memcmp(&p.pins, &want, sizeof(want)) == 0);
        }
    }
    /* OFF, UP, (UP unchanged), BRAKE, DOWN, OFF, (OFF unchanged), DOWN, UP */
    CHECK(strcmp(p.log, "hihiHhiHhiHhihiHhiH") == 0);
    CHECK(!p.in_changed_while_enabled);
}

/* ---- ifx007t sense ---------------------------------------------------------------------------- */

static uint16_t raw_vs;
static uint16_t raw_is;
static bool raw_ok;

static bool read_raw(void *ctx, uint16_t *vs, uint16_t *is)
{
    (void)ctx;
    *vs = raw_vs;
    *is = raw_is;
    return raw_ok;
}

static void test_sense(void)
{
    const ifx007t_sense_config_t cfg = {read_raw, NULL, 3300u, 4095u, 77268u, 500u, 20500u, 1000u};
    ifx007t_sense_t s;
    lift_supply_sample_t out;

    ifx007t_sense_init(&s, &cfg);
    raw_ok = true;
    raw_vs = 2296u; /* 1.850 V: 24 V */
    raw_is = 242u;  /* 195 mV: 8 A */
    ifx007t_sense_ops.read(&s, &out);
    CHECK(out.vs_valid && out.vs_mv > 23900u && out.vs_mv < 24100u);
    CHECK(out.current_valid && out.current_ma > 7900u && out.current_ma < 8100u);
    CHECK(!out.drive_fault);
    raw_is = 1241u; /* 1.000 V: the fault level */
    ifx007t_sense_ops.read(&s, &out);
    CHECK(out.drive_fault);
    raw_is = 0u;
    raw_vs = 4095u; /* saturated: no VS reading */
    ifx007t_sense_ops.read(&s, &out);
    CHECK(!out.vs_valid && !out.drive_fault && out.current_ma == 0u);
    raw_ok = false;
    ifx007t_sense_ops.read(&s, &out);
    CHECK(!out.vs_valid && !out.current_valid && !out.drive_fault);
}

/* ---- hall2 ----------------------------------------------------------------------------------- */

static uint16_t counter;
static bool hall_supply;

static uint16_t read_counter(void *ctx)
{
    (void)ctx;
    return counter;
}

static bool supply_ok(void *ctx)
{
    (void)ctx;
    return hall_supply;
}

static void test_hall2(void)
{
    hall2_config_t cfg = {read_counter, supply_ok, NULL, 1, 64u};
    hall2_t h;
    lift_position_sample_t s;
    int i;

    counter = 65530u;
    hall_supply = true;
    hall2_init(&h, &cfg);
    hall2_ops.read(&h, &s);
    CHECK(s.valid && s.count == 0);
    for (i = 0; i < 20; ++i) {
        counter = (uint16_t)(counter + 1u); /* across the 16-bit wrap */
        hall2_ops.read(&h, &s);
    }
    CHECK(s.valid && s.count == 20);
    counter = (uint16_t)(counter - 30u);
    hall2_ops.read(&h, &s);
    CHECK(s.valid && s.count == -10);
    counter = (uint16_t)(counter + 65u); /* more than max_step in one read */
    hall2_ops.read(&h, &s);
    CHECK(!s.valid && s.count == -10);
    counter = (uint16_t)(counter + 1u);
    hall2_ops.read(&h, &s);
    CHECK(s.valid && s.count == -9);
    hall_supply = false;
    hall2_ops.read(&h, &s);
    CHECK(!s.valid);

    cfg.up_sign = -1;
    hall2_init(&h, &cfg);
    hall_supply = true;
    hall2_ops.read(&h, &s);
    counter = (uint16_t)(counter + 5u);
    hall2_ops.read(&h, &s);
    CHECK(s.valid && s.count == -5);
}

/* ---- internal_cutoff --------------------------------------------------------------------------- */

static lift_end_verdict_t feed(internal_cutoff_t *ic, uint32_t t, uint32_t silent, uint32_t ma)
{
    const lift_end_stop_in_t in = {t, silent, true, ma};
    return internal_cutoff_ops.update(ic, &in);
}

static void test_cutoff_verdicts(void)
{
    const internal_cutoff_config_t cfg = {300u, 150u, 7000u, 500u};
    internal_cutoff_t ic;
    uint32_t t;
    lift_end_verdict_t v = LIFT_END_NONE;

    CHECK(internal_cutoff_init(&ic, &cfg));

    /* arrival: edges stop and the current falls together */
    internal_cutoff_ops.start(&ic, 0u);
    for (t = 0u; t < 1000u; ++t) {
        v = feed(&ic, t, 10u, 3000u);
    }
    CHECK(v == LIFT_END_NONE);
    for (t = 1000u; t < 1299u; ++t) {
        v = feed(&ic, t, t - 1000u, 20u);
    }
    CHECK(v == LIFT_END_NONE);
    CHECK(feed(&ic, 1300u, 300u, 20u) == LIFT_END_REACHED);

    /* bottom start: no edge and no current from the start */
    internal_cutoff_ops.start(&ic, 0u);
    for (t = 0u; t < 300u; ++t) {
        v = feed(&ic, t, t, 0u);
    }
    CHECK(v == LIFT_END_NONE);
    CHECK(feed(&ic, 300u, 300u, 0u) == LIFT_END_REACHED);

    /* normal current flows, nothing moves: stall, never reached */
    internal_cutoff_ops.start(&ic, 0u);
    for (t = 0u; t <= 300u; ++t) {
        v = feed(&ic, t, t, 2000u);
    }
    CHECK(v == LIFT_END_STALL);

    /* the current has only just fallen: wait for its own window */
    internal_cutoff_ops.start(&ic, 0u);
    for (t = 0u; t < 400u; ++t) {
        (void)feed(&ic, t, t, 2000u);
    }
    CHECK(feed(&ic, 400u, 400u, 0u) == LIFT_END_NONE);
    CHECK(feed(&ic, 699u, 699u, 0u) == LIFT_END_NONE);
    CHECK(feed(&ic, 700u, 700u, 0u) == LIFT_END_REACHED);

    /* jam: over the limit for the jam time, whatever the Hall does */
    internal_cutoff_ops.start(&ic, 0u);
    for (t = 0u; t < 500u; ++t) {
        v = feed(&ic, t, 5u, 9000u);
    }
    CHECK(v == LIFT_END_NONE);
    CHECK(feed(&ic, 500u, 5u, 9000u) == LIFT_END_OVERCURRENT);

    /* frozen Hall: high current is a jam after the jam time, never STALL first; normal current is STALL */
    internal_cutoff_ops.start(&ic, 0u);
    for (t = 0u; t < 500u; ++t) {
        v = feed(&ic, t, t, 9000u);
        CHECK(v == LIFT_END_NONE);
    }
    CHECK(feed(&ic, 500u, 500u, 9000u) == LIFT_END_OVERCURRENT);
    internal_cutoff_ops.start(&ic, 0u);
    for (t = 0u; t < 300u; ++t) {
        v = feed(&ic, t, t, 3000u);
    }
    CHECK(v == LIFT_END_NONE);
    CHECK(feed(&ic, 300u, 300u, 3000u) == LIFT_END_STALL);

    /* conducted: only a valid sample above the open-circuit level counts */
    internal_cutoff_ops.start(&ic, 0u);
    (void)feed(&ic, 0u, 0u, 150u);
    CHECK(!internal_cutoff_ops.conducted(&ic));
    {
        const lift_end_stop_in_t bad = {1u, 0u, false, 5000u};
        (void)internal_cutoff_ops.update(&ic, &bad);
    }
    CHECK(!internal_cutoff_ops.conducted(&ic));
    (void)feed(&ic, 2u, 0u, 151u);
    CHECK(internal_cutoff_ops.conducted(&ic));
    internal_cutoff_ops.start(&ic, 3u);
    CHECK(!internal_cutoff_ops.conducted(&ic));

    /* an invalid current reading never gives a verdict */
    {
        const lift_end_stop_in_t in = {2000u, 2000u, false, 0u};
        internal_cutoff_ops.start(&ic, 0u);
        CHECK(internal_cutoff_ops.update(&ic, &in) == LIFT_END_NONE);
    }

    CHECK(!internal_cutoff_init(&ic, &(internal_cutoff_config_t){300u, 7000u, 7000u, 500u}));
    CHECK(!internal_cutoff_init(&ic, &(internal_cutoff_config_t){0u, 150u, 7000u, 500u}));
}

int main(void)
{
    RUN(test_truth_table);
    RUN(test_write_order_and_no_toggle);
    RUN(test_sense);
    RUN(test_hall2);
    RUN(test_cutoff_verdicts);
    return TEST_END();
}
