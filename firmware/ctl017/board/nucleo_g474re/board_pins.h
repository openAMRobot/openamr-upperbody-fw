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
 * Every other pin is set in board_config.h (TODO(Evans)). An unassigned
 * input (BOARD_PIN_NONE) reads inactive; an unassigned output is not driven.
 *
 * Analog limit: A0 to A3 (PA0, PA1, PA4, PB0, all TT_a) see about 5.12 V
 * at a 29.2 V pack on this shield (calculation, not a measurement).
 * DS12288 Rev 6 Table 14 gives 4.0 V absolute maximum on TT_xx pins and
 * Table 20 VDD + 0.3 V (3.6 V) in operation. Keep the board unpowered from
 * the pack until the electrical correction is reviewed (U21-5). See the
 * divider check in board_config.h.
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
/* Hall pull and input filter: board_config.h (TODO(Evans)). */
#define BOARD_ISENSE      {GPIOC, GPIO_PIN_1}
#define BOARD_ISENSE_ADC_CHANNEL ADC_CHANNEL_7
#define BOARD_LED         {GPIOA, GPIO_PIN_5}

/* IFX007T half-bridges (lane H motion image only; owner pin map, checked
 * against ST open pin data GPIO-STM32G47x 16 Dec 2026): */
#define BOARD_IFX_IN_U    {GPIOA, GPIO_PIN_7}   /* TIM3_CH2 AF2 */
#define BOARD_IFX_IN_V    {GPIOB, GPIO_PIN_6}   /* TIM4_CH1 AF2 */
#define BOARD_IFX_INH_U   {GPIOB, GPIO_PIN_10}  /* GPIO output */
#define BOARD_IFX_INH_V   {GPIOB, GPIO_PIN_4}   /* GPIO output (NJTRST after reset) */

/* Every other assignment (stop sensors, end switches, Hall supply, motor
 * supply sense, second E-stop NO, spares, head light, Getac enable, the
 * optional analog supply channel) is in board_config.h, per profile.
 * The no-motion image does not use the IFX007T pins above. */

#endif /* CTL017_BOARD_PINS_H */
