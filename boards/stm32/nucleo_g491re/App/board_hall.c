/* SPDX-License-Identifier: MIT */
#include "board.h"
#include "board_pins.h"

/*
 * TIM1 in encoder mode 3 (both edges of both channels), 16 bit.
 * No internal pulls. PA8 and PA9 are 5 V tolerant (FT, DS13122) only while the MCU is powered: never
 * 5 V into an unpowered MCU. Every lift has external 10 kOhm pull-ups to 3.3 V. The Hall outputs are taken
 * as open collector (the maker's pin lists); the first approved lift run measures the levels
 * (docs/lift/ctl017-lift-controller.md, section 2).
 */

static void pin_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
    volatile uint32_t *afr = &port->AFR[pin / 8u];
    const uint32_t shift = (pin % 8u) * 4u;

    *afr = (*afr & ~(0xFu << shift)) | (af << shift);
    port->PUPDR &= ~(3u << (pin * 2u));
    port->MODER = (port->MODER & ~(3u << (pin * 2u))) | (2u << (pin * 2u));
}

void board_hall_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;
    pin_af(BOARD_HALL1_PORT, BOARD_HALL1_PIN, BOARD_HALL1_AF);
    pin_af(BOARD_HALL2_PORT, BOARD_HALL2_PIN, BOARD_HALL2_AF);

    TIM1->CR1 = TIM_CR1_CKD_1; /* fDTS = 170 / 4 MHz */
    TIM1->ARR = 0xFFFFu;
    /* CC1 on TI1, CC2 on TI2, filter fDTS/32 N=8 (about 6 us) */
    TIM1->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (0xFu << TIM_CCMR1_IC1F_Pos) | (0xFu << TIM_CCMR1_IC2F_Pos);
    TIM1->CCER = 0u;
    TIM1->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
    TIM1->CNT = 0u;
    TIM1->CR1 |= TIM_CR1_CEN;
}

uint16_t board_hall_counter(void *ctx)
{
    (void)ctx;
    return (uint16_t)TIM1->CNT;
}

bool board_hall_supply_ok(void *ctx)
{
    /* The solderless build has no sense of the Hall +5 V (Alex, 20 Dec, section 3), so this is not a
     * measured rail health. A lost supply at rest without an edge is invisible; while driven, a frozen
     * Hall with current flowing is STALL after the silence time. */
    (void)ctx;
    return true;
}
