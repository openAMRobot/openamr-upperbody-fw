/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * TEST VALUES ONLY for the host build of the deploy profile
 * (test_board_deploy). They let the board test cover the stop sensors, the
 * outputs and the optional analog channel through board_main.c. They are
 * not pin assignments, not CANopen values and not a divider design for any
 * real board; all real values are TODO(Evans).
 */
#ifndef BOARD_TEST_DEPLOY_H
#define BOARD_TEST_DEPLOY_H

#define BOARD_CO_BASE_NODE     0x01u
#define BOARD_CO_HB_MS         100u
#define BOARD_CO_HBC_MS        300u
#define BOARD_CO_INHIBIT_100US 100u
#define BOARD_CO_EVENT_MS      100u
#define BOARD_CO_RPDO1_MS      300u
#define BOARD_CO_PERMIT_MS       200u
#define BOARD_IFX_PWM_HZ         20000u
#define BOARD_CO_PRODUCT       0x7E570017u
#define BOARD_CO_REVISION      0x7E570001u

#define BOARD_TEST_STOP0_PORT GPIOC
#define BOARD_TEST_STOP0_PIN  GPIO_PIN_2
#define BOARD_TEST_STOP1_PORT GPIOC
#define BOARD_TEST_STOP1_PIN  GPIO_PIN_3
#define BOARD_TEST_STOP2_PORT GPIOC
#define BOARD_TEST_STOP2_PIN  GPIO_PIN_4
#define BOARD_TEST_HALLSUP_PORT GPIOC
#define BOARD_TEST_HALLSUP_PIN  GPIO_PIN_5
#define BOARD_TEST_LIGHT_PORT GPIOC
#define BOARD_TEST_LIGHT_PIN  GPIO_PIN_6
#define BOARD_TEST_GETAC_PORT GPIOB
#define BOARD_TEST_GETAC_PIN  GPIO_PIN_11
#define BOARD_TEST_SUPPLY_PORT GPIOA
#define BOARD_TEST_SUPPLY_PIN_BIT GPIO_PIN_1

#define BOARD_STOP0            {GPIOC, GPIO_PIN_2}
#define BOARD_STOP1            {GPIOC, GPIO_PIN_3}
#define BOARD_STOP2            {GPIOC, GPIO_PIN_4}
#define BOARD_STOP_ACTIVE_LOW  1
#define BOARD_LOWER_LIMIT      BOARD_PIN_NONE
#define BOARD_UPPER_LIMIT      BOARD_PIN_NONE
#define BOARD_LIMIT_ACTIVE_LOW 1
#define BOARD_HALL_SUPPLY_OK   {GPIOC, GPIO_PIN_5}
#define BOARD_MOTOR_SENSE      BOARD_PIN_NONE
#define BOARD_ESTOP2_NO        BOARD_PIN_NONE
#define BOARD_SPARE1           BOARD_PIN_NONE
#define BOARD_SPARE2           BOARD_PIN_NONE
#define BOARD_SPARE3           BOARD_PIN_NONE
/* Review item 9: the lamp was on PB10, the INH U pad of the motion image
 * (board_pins.h). PC6 is free in both images. */
#ifndef BOARD_HEAD_LIGHT
#define BOARD_HEAD_LIGHT       {GPIOC, GPIO_PIN_6}
#endif
#define BOARD_GETAC_EN         {GPIOB, GPIO_PIN_11}
#define BOARD_GETAC_ACTIVE_HIGH 1
#define BOARD_LIGHT_PWM_PERIOD_MS 0u
#define BOARD_HALL_PULL        GPIO_NOPULL
#define BOARD_HALL_FILTER      0u

/* Analog supply channel on PA1 (ADC1_IN2) with a test divider of
 * 0.1 +- 1 %: 29.2 V x 0.101 = 2.95 V < 3.3 V. Test numbers only. */
#define BOARD_SUPPLY_ADC_CHANNEL   ADC_CHANNEL_2
#define BOARD_SUPPLY_PIN           {GPIOA, GPIO_PIN_1}
#define BOARD_SUPPLY_DIVIDER_DESIGN 1
#define BOARD_SUPPLY_DIV_RATIO_PPM 100000
#define BOARD_SUPPLY_DIV_TOL_PPM   10000

#define fake_hall_supply_on() (BOARD_TEST_HALLSUP_PORT->idr |= BOARD_TEST_HALLSUP_PIN)

#endif
