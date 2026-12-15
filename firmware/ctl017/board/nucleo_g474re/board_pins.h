/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * CTL-017 pin map for the NUCLEO-G474RE with the Infineon
 * BLDC-SHIELD_IFX007T and an SN65HVD230 transceiver.
 *
 * Fixed (sources):
 *   FDCAN1 RX PA11, TX PA12, AF9                     work package, ST open pin data
 *   Hall A PB2 TIM5_CH1 AF2, Hall B PC12 TIM5_CH2 AF1 work package, ST open pin data
 *   (STM32_open_pin_data commit 45c04599, GPIO-STM32G47x_gpio_v1_0_Modes.xml)
 *   Current sense PC1 = ADC1_IN7 (TT_a pin)          DS12288 Rev 6 p.59
 *   PC1 is Arduino A4 through SB35                    UM2505 Rev 7 table 21
 *   User LED LD2 PA5, high = on                       UM2505 Rev 7 section 7.6
 *
 * Every other pin is BOARD_PIN_NONE until Evans fixes it: TODO(Evans).
 * An unassigned input reads inactive; an unassigned output is not driven.
 *
 * Analog limit (REPORT.md): A0 to A3 (PA0, PA1, PA4, PB0, all TT_a) see
 * about 5.12 V at a 29.2 V pack on this shield. DS12288 Rev 6 Table 14
 * gives 4.0 V absolute maximum on TT_xx pins and Table 20 VDD + 0.3 V
 * (3.6 V) in operation. 5.12 V exceeds both. No supply channel is
 * assigned here; one can only be assigned together with
 * BOARD_SUPPLY_PIN_MAX_MV <= 3600 (checked at build time).
 */
#ifndef CTL017_BOARD_PINS_H
#define CTL017_BOARD_PINS_H

#include "stm32g4xx_hal.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} board_pin_t;

#define BOARD_PIN_NONE {NULL, 0u}

#define BOARD_FDCAN1_RX   {GPIOA, GPIO_PIN_11}
#define BOARD_FDCAN1_TX   {GPIOA, GPIO_PIN_12}
#define BOARD_FDCAN1_AF   GPIO_AF9_FDCAN1
#define BOARD_HALL_A      {GPIOB, GPIO_PIN_2}
#define BOARD_HALL_A_AF   GPIO_AF2_TIM5
#define BOARD_HALL_B      {GPIOC, GPIO_PIN_12}
#define BOARD_HALL_B_AF   GPIO_AF1_TIM5
/* TODO(Evans): DOLD Hall output type (open collector needs a pull-up). */
#define BOARD_HALL_PULL   GPIO_NOPULL
/* TODO(Evans): TIM input filter for the DOLD Hall signals (0 = none). */
#define BOARD_HALL_FILTER 0u
#define BOARD_ISENSE      {GPIOC, GPIO_PIN_1}
#define BOARD_ISENSE_ADC_CHANNEL ADC_CHANNEL_7
#define BOARD_LED         {GPIOA, GPIO_PIN_5}

/* Stop sensors L1000, L1175, L1350 (NPN NO through a level shifter).
 * TODO(Evans): pins and the level of "target present". */
#define BOARD_STOP0       BOARD_PIN_NONE
#define BOARD_STOP1       BOARD_PIN_NONE
#define BOARD_STOP2       BOARD_PIN_NONE
#define BOARD_STOP_ACTIVE_LOW 1

/* End switches (0x2101:29 says whether they are wired). TODO(Evans). */
#define BOARD_LOWER_LIMIT BOARD_PIN_NONE
#define BOARD_UPPER_LIMIT BOARD_PIN_NONE
#define BOARD_LIMIT_ACTIVE_LOW 1

/* Hall supply good and motor supply comparator. TODO(Evans). */
#define BOARD_HALL_SUPPLY_OK BOARD_PIN_NONE
#define BOARD_MOTOR_SENSE    BOARD_PIN_NONE

/* Second E-stop spare NO (diagnostic only) and spare inputs. TODO(Evans). */
#define BOARD_ESTOP2_NO   BOARD_PIN_NONE
#define BOARD_SPARE1      BOARD_PIN_NONE
#define BOARD_SPARE2      BOARD_PIN_NONE
#define BOARD_SPARE3      BOARD_PIN_NONE

/* Head light low-side switch and Getac enable. Not safety functions.
 * TODO(Evans): pins, polarity and the light PWM period. With a period of
 * 0 the light is on/off only (dim level > 0 means on). */
#define BOARD_HEAD_LIGHT  BOARD_PIN_NONE
#define BOARD_GETAC_EN    BOARD_PIN_NONE
#define BOARD_GETAC_ACTIVE_HIGH 1
#define BOARD_LIGHT_PWM_PERIOD_MS 0u

/* IFX007T half-bridges. Lane H (PR 4) drives them; this image keeps them
 * off. TODO(Evans): pins. */
#define BOARD_HB_IN_A     BOARD_PIN_NONE
#define BOARD_HB_IN_B     BOARD_PIN_NONE
#define BOARD_HB_INH_A    BOARD_PIN_NONE
#define BOARD_HB_INH_B    BOARD_PIN_NONE

/* Analog motor supply: not assigned (see the analog limit above). To
 * assign one, define BOARD_SUPPLY_ADC_CHANNEL, BOARD_SUPPLY_PIN and
 * BOARD_SUPPLY_PIN_MAX_MV (pin voltage at the highest pack voltage). */
/* #define BOARD_SUPPLY_ADC_CHANNEL ... */

#endif /* CTL017_BOARD_PINS_H */
