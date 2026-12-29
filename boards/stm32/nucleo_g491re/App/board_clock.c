/* SPDX-License-Identifier: MIT */
#include "board.h"
#include "board_pins.h"

/* 170 MHz: HSE 24 MHz / 6 x 85 / 2, range 1 boost, 4 wait states (RM0440 6.1.5, 5.3.3). */

#define HSE_TIMEOUT 1000000u

uint32_t SystemCoreClock = 16000000u;
static volatile uint32_t ms_ticks;

void SysTick_Handler(void)
{
    ms_ticks++;
}

static bool wait_set(volatile uint32_t *reg, uint32_t mask)
{
    uint32_t n;

    for (n = 0u; n < HSE_TIMEOUT; ++n) {
        if ((*reg & mask) != 0u) {
            return true;
        }
    }
    return false;
}

bool board_clock_init(void)
{
    uint32_t n;

    RCC->CR |= RCC_CR_HSEON;
    if (!wait_set(&RCC->CR, RCC_CR_HSERDY)) {
        return false;
    }
    /* Range 1 normal to boost (RM0440 6.1.5, 7.2.7): AHB /2 first, then boost, wait states, switch
     * to the PLL, at least 1 us, AHB /1. */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE) | RCC_CFGR_HPRE_DIV2;
    PWR->CR5 &= ~PWR_CR5_R1MODE; /* range 1 boost, needed above 150 MHz */
    /* DBG_SWEN stays set, as after reset: 0 locks the debugger out (RM0440 4.7.1). */
    FLASH->ACR = FLASH_ACR_DBG_SWEN | FLASH_ACR_LATENCY_4WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    if ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_4WS) {
        return false;
    }
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSE | ((6u - 1u) << RCC_PLLCFGR_PLLM_Pos) | (85u << RCC_PLLCFGR_PLLN_Pos) |
                   (0u << RCC_PLLCFGR_PLLR_Pos) | RCC_PLLCFGR_PLLREN;
    RCC->CR |= RCC_CR_PLLON;
    if (!wait_set(&RCC->CR, RCC_CR_PLLRDY)) {
        return false;
    }
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    for (n = 0u; n < HSE_TIMEOUT && (RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL; ++n) {
    }
    if ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
        return false;
    }
    for (n = 0u; n < 200u; ++n) { /* >= 200 cycles at HCLK 85 MHz: > 2 us */
        __NOP();
    }
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
    SystemCoreClock = BOARD_SYSCLK_HZ;

    SysTick->LOAD = BOARD_SYSCLK_HZ / 1000u - 1u;
    SysTick->VAL = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;

    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
    (void)RCC->APB1ENR1;
    TIM2->PSC = BOARD_SYSCLK_HZ / 1000000u - 1u;
    TIM2->ARR = 0xFFFFFFFFu;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_CEN;
    return true;
}

uint32_t board_ms(void)
{
    return ms_ticks;
}

uint32_t board_us_counter(void)
{
    return TIM2->CNT;
}
