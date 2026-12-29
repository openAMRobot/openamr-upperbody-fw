/* SPDX-License-Identifier: MIT */
#ifndef LIFT_TEST_PROFILE_H
#define LIFT_TEST_PROFILE_H

/* Host tests only: the shipped placeholder values, marked commissioned so that homing and moves can
 * be exercised. This is not a release profile; the shipped one stays uncommissioned. */
#include "oamr_lift_config.h"

static inline lift_config_t lift_test_profile(void)
{
    lift_config_t c = oamr_lift_config;

    c.commissioned = true;
    return c;
}

#endif
