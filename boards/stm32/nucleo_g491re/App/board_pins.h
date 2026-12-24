/* SPDX-License-Identifier: MIT */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

/*
 * NUCLEO-G491RE or NUCLEO-G474RE + DFRobot DFR0131 terminal interposer + IFX007T shield (Alex, solderless decision of 20 Dec 2026,
 * section 3). Hall pins: the candidate pair of the FW10 review (TIM20, the G491 has no TIM5), checked
 * against ST open pin data STM32G491R(C-E)Tx / GPIO STM32G49x_gpio_v1_0; the G474RE has the same pins
 * and functions (DS12288 tables 11 to 13).
 *
 *   function   Arduino  pin    use
 *   IN U       D11      PA7    GPIO, M1 (connector pin 1)
 *   IN V       D10      PB6    GPIO, M2 (connector pin 8)
 *   IN W       D9       PC7    GPIO, always low
 *   INH U      D6       PB10   GPIO
 *   INH V      D5       PB4    GPIO (NJTRST pull-up at reset: 4.7 kOhm pull-down fitted)
 *   INH W      D3       PB3    GPIO, always low (JTDO/SWO lost; SWD stays)
 *   Hall 1     -        PB2    TIM20_CH1 AF3 (CN10-22), no internal pull, TT_a: not 5 V tolerant
 *   Hall 2     -        PC2    TIM20_CH2 AF6 (CN7-35), no internal pull, FT_a
 *              (open-collector Hall outputs assumed, external pull-ups to 3.3 V)
 *   VS         A0       PA0    ADC1_IN1, shield divider
 *   IS         A4       PC1    ADC1_IN7 (shipped solder bridges: A4 on PC1, not PB9)
 *   CAN RX/TX  -        PA11/PA12  FDCAN1 AF9 (H723 FDCAN3 <-> G491 FDCAN1)
 *   kept high impedance (analog, no pull): PB9, PA15
 * All six bridge inputs have 4.7 kOhm pull-downs on the shield terminals.
 */
#include "stm32g4xx.h"

#define BOARD_IN_U_PORT GPIOA
#define BOARD_IN_U_PIN 7u
#define BOARD_IN_V_PORT GPIOB
#define BOARD_IN_V_PIN 6u
#define BOARD_IN_W_PORT GPIOC
#define BOARD_IN_W_PIN 7u
#define BOARD_INH_U_PORT GPIOB
#define BOARD_INH_U_PIN 10u
#define BOARD_INH_V_PORT GPIOB
#define BOARD_INH_V_PIN 4u
#define BOARD_INH_W_PORT GPIOB
#define BOARD_INH_W_PIN 3u

#define BOARD_HALL1_PORT GPIOB
#define BOARD_HALL1_PIN 2u
#define BOARD_HALL1_AF 3u
#define BOARD_HALL2_PORT GPIOC
#define BOARD_HALL2_PIN 2u
#define BOARD_HALL2_AF 6u

#define BOARD_VS_PORT GPIOA
#define BOARD_VS_PIN 0u
#define BOARD_VS_CHANNEL 1u
#define BOARD_IS_PORT GPIOC
#define BOARD_IS_PIN 1u
#define BOARD_IS_CHANNEL 7u

#define BOARD_CAN_PORT GPIOA
#define BOARD_CAN_RX_PIN 11u
#define BOARD_CAN_TX_PIN 12u
#define BOARD_CAN_AF 9u

#define BOARD_HSE_HZ 24000000u /* NUCLEO-G491RE (MB1367) X3; confirm on the delivered board */
#define BOARD_SYSCLK_HZ 170000000u

#endif /* BOARD_PINS_H */
