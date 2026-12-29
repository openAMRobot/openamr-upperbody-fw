/* SPDX-License-Identifier: MIT */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

/*
 * NUCLEO-G491RE + DFRobot DFR0060 screw shield + IFX007T shield (Alex, solderless decision of
 * 20 Dec 2026, section 3; the DFR0060 is the fallback there, chosen on 28 Dec 2026). Hall pins
 * (24 Dec 2026): D7/D8 screw terminals, CAN pins (28 Dec 2026): D15/D14 screw terminals (SCL/SDA).
 * The IFX007T shield uses none of the four; DS13122 tables 12 and 13, UM2505 table 15.
 *
 *   function   Arduino  pin    use
 *   IN U       D11      PA7    GPIO, M1 (connector pin 1)
 *   IN V       D10      PB6    GPIO, M2 (connector pin 8)
 *   IN W       D9       PC7    GPIO, always low
 *   INH U      D6       PB10   GPIO
 *   INH V      D5       PB4    GPIO (NJTRST pull-up at reset: 4.7 kOhm pull-down fitted)
 *   INH W      D3       PB3    GPIO, always low (JTDO/SWO lost; SWD stays)
 *   Hall 1     D7       PA8    TIM1_CH1 AF6, no internal pull, FT_f: 5 V tolerant while powered
 *   Hall 2     D8       PA9    TIM1_CH2 AF6, no internal pull, FT_fd: 5 V tolerant while powered
 *              (external 10 kOhm pull-ups to 3.3 V on every lift; levels: first approved lift run)
 *   VS         A0       PA0    ADC1_IN1, shield divider
 *   IS         A4       PC1    ADC1_IN7 (shipped solder bridges: A4 on PC1, not PB9)
 *   CAN RX/TX  D15/D14  PB8/PB9  FDCAN1 AF9 (H723 FDCAN3 <-> G491 FDCAN1)
 *              PB8 is also BOOT0: the option bytes must hold nSWBOOT0 = 0 and nBOOT0 = 1 (RM0440 2.6.1, 4.7.8)
 *   kept high impedance (analog, no pull): PA15; PB9 until board_can_init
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

#define BOARD_HALL1_PORT GPIOA
#define BOARD_HALL1_PIN 8u
#define BOARD_HALL1_AF 6u
#define BOARD_HALL2_PORT GPIOA
#define BOARD_HALL2_PIN 9u
#define BOARD_HALL2_AF 6u

#define BOARD_VS_PORT GPIOA
#define BOARD_VS_PIN 0u
#define BOARD_VS_CHANNEL 1u
#define BOARD_IS_PORT GPIOC
#define BOARD_IS_PIN 1u
#define BOARD_IS_CHANNEL 7u

#define BOARD_CAN_PORT GPIOB
#define BOARD_CAN_RX_PIN 8u
#define BOARD_CAN_TX_PIN 9u
#define BOARD_CAN_AF 9u

#define BOARD_HSE_HZ 24000000u /* NUCLEO-G491RE (MB1367) X3; confirm on the delivered board */
#define BOARD_SYSCLK_HZ 170000000u

#endif /* BOARD_PINS_H */
