/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Permit transport and monotonic clock tests (lane H draft). Deterministic
 * virtual time. Contract values of 15 Dec 2026: 6-byte frame, 200 ms.
 */
#include <string.h>

#include "ctl017/mono_clock.h"
#include "ctl017/permit_transport.h"
#include "test_util.h"

static ctl017_permit_transport_t T;
static uint64_t now;

static void frame(uint8_t flag, uint16_t boot, uint16_t seq, uint8_t reason, uint8_t dlc, bool op)
{
    uint8_t d[8] = {flag, (uint8_t)boot, (uint8_t)(boot >> 8), (uint8_t)seq, (uint8_t)(seq >> 8), reason, 0xAA, 0xBB};
    ctl017_permit_transport_frame(&T, d, dlc, op, now);
}

static void ok(uint16_t boot, uint16_t seq)
{
    frame(1, boot, seq, 0, 6, true);
}

static bool valid(void)
{
    ctl017_permit_transport_step(&T, now, false);
    return ctl017_permit_transport_view(&T).valid;
}

static void start(void)
{
    ctl017_permit_transport_init(&T, CTL017_PERMIT_TIMEOUT_DEFAULT_MS);
    now = 10000;
}

/* Granted session: baseline + one forward frame. */
static void grant(uint16_t boot, uint16_t seq)
{
    ok(boot, seq);
    now += 50;
    ok(boot, (uint16_t)(seq + 1u));
}

static void test_no_permit_at_boot(void)
{
    start();
    CHECK(!valid());
    CHECK_EQ(ctl017_permit_transport_view(&T).generation, 0);
    ok(7, 1); /* baseline only */
    CHECK(!valid());
    now += 50;
    ok(7, 2);
    CHECK(valid());
    CHECK_EQ(ctl017_permit_transport_view(&T).generation, 1);
    CHECK_EQ(ctl017_permit_transport_view(&T).producer_boot, 7);
}

static void test_timeout_boundaries(void)
{
    static const struct {
        uint32_t dt;
        bool valid;
    } v[] = {{199, true}, {200, false}, {201, false}};
    for (unsigned i = 0; i < 3; i++) {
        start();
        grant(1, 10);
        uint64_t t0 = now;
        now = t0 + v[i].dt;
        CHECK_EQ(valid(), v[i].valid);
    }
    /* 0x1402:05 configurable: 300 ms. */
    ctl017_permit_transport_init(&T, 300);
    now = 0;
    grant(1, 1);
    now += 299;
    CHECK(valid());
    now += 1;
    CHECK(!valid());
    /* timeout 0 never grants */
    ctl017_permit_transport_init(&T, 0);
    grant(1, 1);
    CHECK(!valid());
}

static void test_length(void)
{
    static const uint8_t lens[] = {0, 5, 7, 8};
    for (unsigned i = 0; i < sizeof(lens); i++) {
        start();
        grant(1, 1);
        CHECK(valid());
        now += 10;
        frame(1, 1, 3, 0, lens[i], true);
        CHECK(!valid());
        CHECK_EQ(T.len_rejects, 1);
        /* A wrong-length frame never grants either. */
        start();
        frame(1, 1, 1, 0, lens[i], true);
        frame(1, 1, 2, 0, lens[i], true);
        CHECK(!valid());
    }
}

static void test_flag(void)
{
    static const uint8_t flags[] = {0, 2, 0xFF};
    for (unsigned i = 0; i < 3; i++) {
        start();
        grant(1, 1);
        now += 10;
        frame(flags[i], 1, 3, 4, 6, true);
        CHECK(!valid());
        CHECK_EQ(ctl017_permit_transport_view(&T).reason, 4);
        start();
        frame(flags[i], 1, 1, 0, 6, true);
        frame(flags[i], 1, 2, 0, 6, true);
        CHECK(!valid());
    }
}

static void test_repeat_and_backwards(void)
{
    start();
    grant(1, 100);
    uint64_t t0 = now;
    /* Repeated sequence: no refresh, expires on the original time. */
    now = t0 + 150;
    ok(1, 101);
    CHECK_EQ(T.repeats, 1);
    now = t0 + 200;
    CHECK(!valid());
    /* Backwards: withdrawn at once. */
    start();
    grant(1, 100);
    now += 10;
    ok(1, 50);
    CHECK(!valid());
    CHECK_EQ(T.backwards, 1);
    /* the backwards frame is the new baseline: the next forward one grants */
    now += 10;
    ok(1, 51);
    CHECK(valid());
    CHECK_EQ(ctl017_permit_transport_view(&T).generation, 2);
    /* 32767 forward is forward; 32768 is backwards */
    start();
    grant(1, 0);
    now += 10;
    ok(1, (uint16_t)(1u + 32767u));
    CHECK(valid());
    start();
    grant(1, 0);
    now += 10;
    ok(1, (uint16_t)(1u + 32768u));
    CHECK(!valid());
}

static void test_wrap(void)
{
    start();
    grant(1, 65534);
    now += 50;
    ok(1, 0); /* 65535 -> 0 is forward */
    CHECK(valid());
    now += 50;
    ok(1, 1);
    CHECK(valid());
    CHECK_EQ(ctl017_permit_transport_view(&T).generation, 1);
}

static void test_boot_change(void)
{
    start();
    grant(1, 10);
    now += 10;
    ok(2, 11); /* new boot: withdrawn, baseline only */
    CHECK(!valid());
    CHECK_EQ(T.boot_changes, 1);
    now += 50;
    ok(2, 12);
    CHECK(valid());
    CHECK_EQ(ctl017_permit_transport_view(&T).generation, 2);
    CHECK_EQ(ctl017_permit_transport_view(&T).producer_boot, 2);
    /* a delayed frame of the old boot withdraws again */
    now += 10;
    ok(1, 13);
    CHECK(!valid());
}

static void test_nmt(void)
{
    start();
    grant(1, 10);
    ctl017_permit_transport_nmt(&T);
    CHECK(!valid());
    now += 10;
    ok(1, 12); /* baseline again, even with the same boot */
    CHECK(!valid());
    now += 10;
    ok(1, 13);
    CHECK(valid());
    /* only OPERATIONAL frames count */
    start();
    frame(1, 1, 1, 0, 6, false);
    frame(1, 1, 2, 0, 6, false);
    CHECK(!valid());
    CHECK_EQ(T.frames, 0);
    grant(1, 1);
    now += 10;
    frame(0, 1, 3, 0, 6, false); /* a non-operational deny is ignored too */
    CHECK(valid());
}

static void test_clock_backwards(void)
{
    start();
    grant(1, 1);
    ctl017_permit_transport_step(&T, now, true);
    CHECK(!ctl017_permit_transport_view(&T).valid);
    /* refreshed time in the future counts as expired */
    start();
    grant(1, 1);
    ctl017_permit_transport_step(&T, now - 1u, false);
    CHECK(!ctl017_permit_transport_view(&T).valid);
}

static void test_generation_increments(void)
{
    start();
    grant(1, 1);
    uint32_t g = ctl017_permit_transport_view(&T).generation;
    now += 300;
    CHECK(!valid());
    ok(1, 3);
    CHECK(valid());
    CHECK_EQ(ctl017_permit_transport_view(&T).generation, g + 1u);
    now += 50;
    ok(1, 4); /* refresh, same generation */
    CHECK_EQ(ctl017_permit_transport_view(&T).generation, g + 1u);
}

/* ---- the one monotonic clock ------------------------------------------- */

static void test_clock(void)
{
    ctl017_clock_t c;
    memset(&c, 0, sizeof(c));
    CHECK_EQ(ctl017_clock_update(&c, 0xFFFFFF00u), 0xFFFFFF00u);
    CHECK_EQ(ctl017_clock_update(&c, 0xFFFFFFFFu), 0xFFFFFFFFu);
    CHECK_EQ(ctl017_clock_update(&c, 0x00000010u), 0x100000010ull); /* 32-bit wrap extends */
    CHECK(!c.backwards);
    CHECK_EQ(ctl017_clock_update(&c, 0x00000005u), 0x100000010ull); /* backwards: held */
    CHECK(c.backwards);
    CHECK_EQ(ctl017_clock_update(&c, 0x00000020u), 0x10000002Bull); /* resynced at 5: +27 */
    CHECK(!c.backwards);
    CHECK(ctl017_expired(1000, 800, 200));
    CHECK(!ctl017_expired(999, 800, 200));
    CHECK(ctl017_expired(799, 800, 200)); /* then in the future */
    /* permit freshness across the 32-bit tick wrap */
    memset(&c, 0, sizeof(c));
    (void)ctl017_clock_update(&c, 0xFFFFFF00u);
    ctl017_permit_transport_init(&T, 200);
    now = c.now;
    grant(1, 1);
    for (uint32_t t = 0xFFFFFF00u + 50u + 1u; t != 0xFFFFFF00u + 50u + 199u; t++) {
        now = ctl017_clock_update(&c, t);
    }
    CHECK(valid());
    now = ctl017_clock_update(&c, 0xFFFFFF00u + 50u + 200u);
    CHECK(!valid());
}

int main(void)
{
    RUN(test_no_permit_at_boot);
    RUN(test_timeout_boundaries);
    RUN(test_length);
    RUN(test_flag);
    RUN(test_repeat_and_backwards);
    RUN(test_wrap);
    RUN(test_boot_change);
    RUN(test_nmt);
    RUN(test_clock_backwards);
    RUN(test_generation_increments);
    RUN(test_clock);
    TEST_MAIN_END();
}
