/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * IWDG timing for the G474 motion image (pure arithmetic).
 */
#include "board_iwdg.h"
#include "test_util.h"

static void test_default_100ms(void)
{
    board_iwdg_cfg_t c;
    CHECK(board_iwdg_compute(CTL017_IWDG_TIMEOUT_MS, &c));
    CHECK_EQ(c.pr, 0);      /* prescaler 4 */
    CHECK_EQ(c.reload, 799); /* 800 ticks of 125 us */
    CHECK_EQ(c.t_nom_us, 100000);
    CHECK_EQ(c.t_min_us, 94117); /* LSI 34 kHz */
    CHECK_EQ(c.t_max_us, 108474); /* LSI 29.5 kHz */
}

static void test_range(void)
{
    board_iwdg_cfg_t c;
    CHECK(board_iwdg_compute(1, &c));
    CHECK(board_iwdg_compute(32000, &c));
    CHECK_EQ(c.pr, 6);
    CHECK(!board_iwdg_compute(40000, &c)); /* above 4096 * 256 / 32 kHz = 32.8 s */
    CHECK(!board_iwdg_compute(0, &c));
    for (uint32_t ms = 1; ms <= 30000; ms += 37) {
        CHECK(board_iwdg_compute(ms, &c));
        CHECK(c.reload <= 4095u);
        /* within one prescaler tick of the target at nominal LSI */
        uint32_t tick_us = (4u << c.pr) * 1000000u / BOARD_LSI_NOM_HZ;
        CHECK(c.t_nom_us + tick_us / 2u + 1u >= ms * 1000u && c.t_nom_us <= ms * 1000u + tick_us / 2u + 1u);
        CHECK(c.t_min_us <= c.t_nom_us && c.t_nom_us <= c.t_max_us);
    }
}

int main(void)
{
    RUN(test_default_100ms);
    RUN(test_range);
    TEST_MAIN_END();
}
