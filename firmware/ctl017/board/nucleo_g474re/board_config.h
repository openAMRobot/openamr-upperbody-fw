/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * CTL-017 board configuration: the one place for every value the G474
 * image needs that is not fixed by the board itself (review item U21-1).
 * Nothing here has a silent default.
 *
 * Exactly one profile must be selected (CMake: -DCTL017_BOARD_PROFILE=...):
 *
 *   BOARD_PROFILE_MONITOR_FIXTURE  "no-motion monitor fixture". A
 *       development and CI profile, NOT DEPLOYABLE. Every value is a named
 *       BOARD_FIXTURE_* constant below; all sensor and output pins are
 *       unassigned (read inactive, never driven). Its CANopen values are
 *       the proposals of docs/ctl017_object_dictionary.md, not rulings.
 *
 *   BOARD_PROFILE_DEPLOY  every value in the REQUIRED list must be given on
 *       the command line (CTL017_BOARD_DEFS). A missing value stops the
 *       build with "#error ... BOARD_xxx" naming it. All values are
 *       TODO(Evans). An optional pin is left out only by writing
 *       BOARD_PIN_NONE explicitly.
 *
 * Fixed values (not configurable, checked here):
 *   node ID 0x10 and 500 kbit/s on CAN3 (P-03 item 29, decision D-11).
 *
 * Not in this image (lane H, human-owned): the IFX007T half-bridge pins,
 * PWM, INH, homing motion and the independent watchdog. Defining a
 * half-bridge pin stops the build.
 */
#ifndef CTL017_BOARD_CONFIG_H
#define CTL017_BOARD_CONFIG_H

#ifdef BOARD_TEST_DEPLOY_HEADER
#include "board_test_deploy.h" /* host test values only (tests/ctl017_board) */
#endif

/* ---- Fixed by decision ---------------------------------------------------- */
#define BOARD_CO_NODE_ID        0x10u /* P-03 item 29, D-11; must equal CTL017_NODE_ID */
#define BOARD_CAN_BITRATE_KBPS  500u  /* P-03 item 29, D-11 */

#if defined(BOARD_HB_IN_A) || defined(BOARD_HB_IN_B) || defined(BOARD_HB_INH_A) || defined(BOARD_HB_INH_B)
#error "Half-bridge pins belong to the lift motion image (lane H); this no-motion image keeps them unassigned"
#endif

#if defined(BOARD_PROFILE_MONITOR_FIXTURE) && defined(BOARD_PROFILE_DEPLOY)
#error "Select exactly one board profile: BOARD_PROFILE_MONITOR_FIXTURE or BOARD_PROFILE_DEPLOY"
#endif
#if !defined(BOARD_PROFILE_MONITOR_FIXTURE) && !defined(BOARD_PROFILE_DEPLOY)
#error "No board profile: set CTL017_BOARD_PROFILE to monitor_fixture (CI, not deployable) or deploy (all values required)"
#endif

#ifdef BOARD_PROFILE_MONITOR_FIXTURE
/* ---- No-motion monitor fixture: NOT DEPLOYABLE ---------------------------
 * Named development values. CANopen: proposals of the object dictionary
 * document (section 3/4), awaiting Evans's ruling. */
#define BOARD_FIXTURE_BASE_NODE      0x01u  /* base controller node ID (proposal) */
#define BOARD_FIXTURE_HB_MS          100u   /* 0x1017 (proposal) */
#define BOARD_FIXTURE_HBC_MS         300u   /* 0x1016:01, D15 (proposal) */
#define BOARD_FIXTURE_INHIBIT_100US  100u   /* 0x1800:03, 0x1801:03 = 10 ms (proposal) */
#define BOARD_FIXTURE_EVENT_MS       100u   /* 0x1800:05, 0x1801:05 (proposal) */
#define BOARD_FIXTURE_RPDO1_MS       300u   /* 0x1400:05 (proposal) */
#define BOARD_FIXTURE_IFX_PWM_HZ     20000u /* TEST VALUE, TODO(Evans) IFX007T frequency */
#define BOARD_FIXTURE_PERMIT_MS      200u   /* 0x1402:05, permit build only (contract 15 Dec 2026) */
#define BOARD_FIXTURE_PRODUCT        0xF1C70017u /* 0x1018:02 fixture marker, not a product code */
#define BOARD_FIXTURE_REVISION       0x00000001u /* 0x1018:03 fixture marker */

#define BOARD_CO_BASE_NODE       BOARD_FIXTURE_BASE_NODE
#define BOARD_CO_HB_MS           BOARD_FIXTURE_HB_MS
#define BOARD_CO_HBC_MS          BOARD_FIXTURE_HBC_MS
#define BOARD_CO_INHIBIT_100US   BOARD_FIXTURE_INHIBIT_100US
#define BOARD_CO_EVENT_MS        BOARD_FIXTURE_EVENT_MS
#define BOARD_CO_RPDO1_MS        BOARD_FIXTURE_RPDO1_MS
#define BOARD_CO_PERMIT_MS       BOARD_FIXTURE_PERMIT_MS
#define BOARD_IFX_PWM_HZ         BOARD_FIXTURE_IFX_PWM_HZ
#define BOARD_CO_PRODUCT         BOARD_FIXTURE_PRODUCT
#define BOARD_CO_REVISION        BOARD_FIXTURE_REVISION

/* Inputs and outputs: all unassigned in the fixture. */
#define BOARD_STOP0              BOARD_PIN_NONE
#define BOARD_STOP1              BOARD_PIN_NONE
#define BOARD_STOP2              BOARD_PIN_NONE
#define BOARD_STOP_ACTIVE_LOW    1
#define BOARD_LOWER_LIMIT        BOARD_PIN_NONE
#define BOARD_UPPER_LIMIT        BOARD_PIN_NONE
#define BOARD_LIMIT_ACTIVE_LOW   1
#define BOARD_HALL_SUPPLY_OK     BOARD_PIN_NONE
#define BOARD_MOTOR_SENSE        BOARD_PIN_NONE
#define BOARD_ESTOP2_NO          BOARD_PIN_NONE
#define BOARD_SPARE1             BOARD_PIN_NONE
#define BOARD_SPARE2             BOARD_PIN_NONE
#define BOARD_SPARE3             BOARD_PIN_NONE
#define BOARD_HEAD_LIGHT         BOARD_PIN_NONE
#define BOARD_GETAC_EN           BOARD_PIN_NONE
#define BOARD_GETAC_ACTIVE_HIGH  1
#define BOARD_LIGHT_PWM_PERIOD_MS 0u
#define BOARD_HALL_PULL          GPIO_NOPULL
#define BOARD_HALL_FILTER        0u
/* No analog supply channel (BOARD_SUPPLY_ADC_CHANNEL left undefined). */
#endif /* BOARD_PROFILE_MONITOR_FIXTURE */

#ifdef BOARD_PROFILE_DEPLOY
/* ---- Deployable: REQUIRED, all TODO(Evans) -------------------------------- */
#ifndef BOARD_CO_BASE_NODE
#error "Deploy profile: BOARD_CO_BASE_NODE (base controller node ID observed by 0x1016:01) is required"
#endif
#ifndef BOARD_CO_HB_MS
#error "Deploy profile: BOARD_CO_HB_MS (0x1017 heartbeat producer period) is required"
#endif
#ifndef BOARD_CO_HBC_MS
#error "Deploy profile: BOARD_CO_HBC_MS (0x1016:01 heartbeat consumer time) is required"
#endif
#ifndef BOARD_CO_INHIBIT_100US
#error "Deploy profile: BOARD_CO_INHIBIT_100US (0x1800:03, 0x1801:03) is required"
#endif
#ifndef BOARD_CO_EVENT_MS
#error "Deploy profile: BOARD_CO_EVENT_MS (0x1800:05, 0x1801:05) is required"
#endif
#ifndef BOARD_CO_RPDO1_MS
#error "Deploy profile: BOARD_CO_RPDO1_MS (0x1400:05) is required"
#endif
#if defined(CTL017_LIFT_MOTION) && !defined(BOARD_IFX_PWM_HZ)
#error "Deploy profile with lift motion: BOARD_IFX_PWM_HZ (IFX007T PWM frequency) is required"
#endif
#if defined(CTL017_PERMIT_OD) && !defined(BOARD_CO_PERMIT_MS)
#error "Deploy profile with the permit object: BOARD_CO_PERMIT_MS (0x1402:05 permit freshness timeout) is required"
#endif
#ifndef BOARD_CO_PRODUCT
#error "Deploy profile: BOARD_CO_PRODUCT (0x1018:02) is required"
#endif
#ifndef BOARD_CO_REVISION
#error "Deploy profile: BOARD_CO_REVISION (0x1018:03) is required"
#endif
#if !defined(BOARD_STOP0) || !defined(BOARD_STOP1) || !defined(BOARD_STOP2)
#error "Deploy profile: BOARD_STOP0, BOARD_STOP1 and BOARD_STOP2 (stop sensors L1000, L1175, L1350) are required"
#endif
#ifndef BOARD_STOP_ACTIVE_LOW
#error "Deploy profile: BOARD_STOP_ACTIVE_LOW (level of 'target present' after the input stage) is required"
#endif
#if !defined(BOARD_LOWER_LIMIT) || !defined(BOARD_UPPER_LIMIT) || !defined(BOARD_LIMIT_ACTIVE_LOW)
#error "Deploy profile: BOARD_LOWER_LIMIT, BOARD_UPPER_LIMIT and BOARD_LIMIT_ACTIVE_LOW are required (BOARD_PIN_NONE if not wired)"
#endif
#if !defined(BOARD_HALL_SUPPLY_OK) || !defined(BOARD_MOTOR_SENSE)
#error "Deploy profile: BOARD_HALL_SUPPLY_OK and BOARD_MOTOR_SENSE are required (BOARD_PIN_NONE if not wired)"
#endif
#if !defined(BOARD_ESTOP2_NO) || !defined(BOARD_SPARE1) || !defined(BOARD_SPARE2) || !defined(BOARD_SPARE3)
#error "Deploy profile: BOARD_ESTOP2_NO and BOARD_SPARE1..3 are required (BOARD_PIN_NONE if not wired)"
#endif
#if !defined(BOARD_HEAD_LIGHT) || !defined(BOARD_GETAC_EN) || !defined(BOARD_GETAC_ACTIVE_HIGH)
#error "Deploy profile: BOARD_HEAD_LIGHT, BOARD_GETAC_EN and BOARD_GETAC_ACTIVE_HIGH are required"
#endif
#ifndef BOARD_LIGHT_PWM_PERIOD_MS
#error "Deploy profile: BOARD_LIGHT_PWM_PERIOD_MS is required (0 = on/off only)"
#endif
#if !defined(BOARD_HALL_PULL) || !defined(BOARD_HALL_FILTER)
#error "Deploy profile: BOARD_HALL_PULL and BOARD_HALL_FILTER (DOLD Hall output type, TIM input filter) are required"
#endif
#endif /* BOARD_PROFILE_DEPLOY */

/* ---- Optional analog supply channel (review items U21-5, U21-6) ----------
 * Two separate things:
 *
 * 1. Software channel. BOARD_SUPPLY_ADC_CHANNEL (ADC1 channel) together
 *    with BOARD_SUPPLY_PIN (its GPIO, configured analog, no pull, by
 *    HAL_ADC_MspInit). Unassigned by default: then no pin is touched and
 *    the supply reads "not valid".
 *
 * 2. Divider design. Set BOARD_SUPPLY_DIVIDER_DESIGN together with
 *    BOARD_SUPPLY_DIV_RATIO_PPM (nominal Vpin / Vpack in parts per million)
 *    and BOARD_SUPPLY_DIV_TOL_PPM (worst-case relative ratio error from
 *    resistor tolerance, in ppm). The build then checks that the pin
 *    voltage at the highest pack voltage, ratio x (1 + tolerance), stays
 *    below BOARD_SUPPLY_PIN_LIMIT_MV (3300 mV = nominal VDDA reference, also
 *    below the 3.6 V operating limit VDD + 0.3 V of DS12288 Rev 6 Table 20
 *    and the 4.0 V absolute maximum of Table 14). There is no default
 *    ratio: Evans sets it from the real divider. A channel cannot be
 *    assigned without a design.
 *
 * The BLDC-SHIELD_IFX007T as delivered puts about 5.12 V on A0 to A3 at a
 * 29.2 V pack: a calculation from the shield documentation, not a
 * measurement. No firmware value changes that voltage. The board stays
 * unpowered from the pack until the electrical correction is reviewed.
 */
#define BOARD_PACK_MAX_MV          29200u /* highest pack voltage of the review calculation (U21-5) */
#define BOARD_SUPPLY_PIN_LIMIT_MV  3300u

#ifdef BOARD_SUPPLY_ADC_CHANNEL
#ifndef BOARD_SUPPLY_PIN
#error "BOARD_SUPPLY_ADC_CHANNEL needs BOARD_SUPPLY_PIN (the GPIO of that channel, configured analog)"
#endif
#ifndef BOARD_SUPPLY_DIVIDER_DESIGN
#error "BOARD_SUPPLY_ADC_CHANNEL needs an explicit divider design (BOARD_SUPPLY_DIVIDER_DESIGN, _DIV_RATIO_PPM, _DIV_TOL_PPM)"
#endif
#endif

#ifdef BOARD_SUPPLY_DIVIDER_DESIGN
#if !defined(BOARD_SUPPLY_DIV_RATIO_PPM) || !defined(BOARD_SUPPLY_DIV_TOL_PPM)
#error "Divider design: BOARD_SUPPLY_DIV_RATIO_PPM and BOARD_SUPPLY_DIV_TOL_PPM are required (TODO(Evans), no default)"
#endif
#if (BOARD_SUPPLY_DIV_RATIO_PPM) <= 0 || (BOARD_SUPPLY_DIV_RATIO_PPM) >= 1000000 || (BOARD_SUPPLY_DIV_TOL_PPM) < 0
#error "Divider design: ratio must be between 0 and 1 (exclusive) and tolerance not negative"
#endif
/* Worst-case pin voltage in uV: pack mV x ratio ppm x (1e6 + tol) / 1e9. */
#define BOARD_SUPPLY_PIN_WORST_UV \
    ((BOARD_PACK_MAX_MV) * (BOARD_SUPPLY_DIV_RATIO_PPM) * (1000000ull + (BOARD_SUPPLY_DIV_TOL_PPM)) / 1000000000ull)
#if BOARD_SUPPLY_PIN_WORST_UV >= (BOARD_SUPPLY_PIN_LIMIT_MV * 1000ull)
#error "Divider design: pin voltage at 29.2 V pack is not below 3.3 V; fix the divider (U21-5)"
#endif
#endif

#endif /* CTL017_BOARD_CONFIG_H */
