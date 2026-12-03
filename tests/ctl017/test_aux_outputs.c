/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Host tests for the head light and Getac outputs (not safety functions).
 */
#include <string.h>

#include "ctl017/aux_outputs.h"
#include "test_util.h"

static ctl017_aux_cmd_rx_t req(uint8_t on, uint8_t dim, uint8_t getac, uint32_t n)
{
    ctl017_aux_cmd_rx_t r;
    memset(&r, 0, sizeof(r));
    r.valid = true;
    r.head_light_on = on;
    r.head_light_dim_pct = dim;
    r.getac_enable = getac;
    r.rx_count = n;
    return r;
}

static void test_boot_defaults(void)
{
    ctl017_aux_outputs_t o;
    ctl017_aux_outputs_init(&o);
    CHECK(!o.out.light_on);
    CHECK_EQ(o.out.light_duty_permille, 0);
    CHECK(o.out.getac_on);
    CHECK_EQ(ctl017_aux_outputs_flags(&o), CTL017_AUX_GETAC_EN);
    ctl017_aux_outputs_step(&o, NULL, true);
    CHECK(!o.out.light_on && o.out.getac_on);
    ctl017_aux_cmd_rx_t r;
    memset(&r, 0, sizeof(r));
    ctl017_aux_outputs_step(&o, &r, true); /* no request yet */
    CHECK(!o.out.light_on && o.out.getac_on);
}

static void test_request_applied(void)
{
    ctl017_aux_outputs_t o;
    ctl017_aux_outputs_init(&o);
    ctl017_aux_cmd_rx_t r = req(1, 40, 0, 1);
    ctl017_aux_outputs_step(&o, &r, true);
    CHECK(o.out.light_on);
    CHECK_EQ(o.out.light_duty_permille, 400);
    CHECK(!o.out.getac_on);
    CHECK_EQ(ctl017_aux_outputs_flags(&o), CTL017_AUX_LIGHT_ON);
    r = req(1, 0, 1, 2); /* on with 0 % is off */
    ctl017_aux_outputs_step(&o, &r, true);
    CHECK(!o.out.light_on);
    r = req(1, 101, 1, 3); /* out of range never drives */
    ctl017_aux_outputs_step(&o, &r, true);
    CHECK(!o.out.light_on);
    CHECK_EQ(o.out.light_duty_permille, 0);
}

static void test_can_loss(void)
{
    ctl017_aux_outputs_t o;
    ctl017_aux_outputs_init(&o);
    ctl017_aux_cmd_rx_t r = req(1, 100, 0, 1);
    ctl017_aux_outputs_step(&o, &r, true);
    CHECK(o.out.light_on && !o.out.getac_on);
    ctl017_aux_outputs_step(&o, &r, false);
    CHECK(!o.out.light_on);
    CHECK(o.out.getac_on);
    CHECK_EQ(o.link_losses, 1);
    /* Link back, same old request: stays at the defaults. */
    ctl017_aux_outputs_step(&o, &r, true);
    CHECK(!o.out.light_on && o.out.getac_on);
    /* A fresh request is applied. */
    r = req(1, 50, 1, 2);
    ctl017_aux_outputs_step(&o, &r, true);
    CHECK(o.out.light_on);
    CHECK_EQ(o.out.light_duty_permille, 500);
    /* A request that arrives during the loss is not applied until it is
     * renewed after the link is back. */
    ctl017_aux_outputs_step(&o, &r, false);
    r = req(1, 70, 0, 3);
    ctl017_aux_outputs_step(&o, &r, false);
    CHECK(!o.out.light_on && o.out.getac_on);
    ctl017_aux_outputs_step(&o, &r, true);
    CHECK(!o.out.light_on && o.out.getac_on);
    CHECK_EQ(o.link_losses, 2);
}

int main(void)
{
    RUN(test_boot_defaults);
    RUN(test_request_applied);
    RUN(test_can_loss);
    TEST_MAIN_END();
}
