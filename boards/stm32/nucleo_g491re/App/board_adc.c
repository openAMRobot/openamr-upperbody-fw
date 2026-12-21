/* SPDX-License-Identifier: MIT */
#include "board.h"
#include "board_pins.h"

/* ADC1, software triggered, one conversion per channel, 47.5 cycles at HCLK/4 (RM0440 21.4). */

#define ADC_TIMEOUT 10000u

static bool wait_flag(volatile uint32_t *reg, uint32_t mask, bool set)
{
    uint32_t n;

    for (n = 0u; n < ADC_TIMEOUT; ++n) {
        if (((*reg & mask) != 0u) == set) {
            return true;
        }
    }
    return false;
}

bool board_adc_init(void)
{
    uint32_t n;

    RCC->AHB2ENR |= RCC_AHB2ENR_ADC12EN;
    (void)RCC->AHB2ENR;
    BOARD_VS_PORT->MODER |= 3u << (BOARD_VS_PIN * 2u);
    BOARD_IS_PORT->MODER |= 3u << (BOARD_IS_PIN * 2u);
    ADC12_COMMON->CCR = (ADC12_COMMON->CCR & ~ADC_CCR_CKMODE) | ADC_CCR_CKMODE_0 | ADC_CCR_CKMODE_1;

    ADC1->CR &= ~ADC_CR_DEEPPWD;
    ADC1->CR |= ADC_CR_ADVREGEN;
    for (n = 0u; n < 20u * (BOARD_SYSCLK_HZ / 1000000u); ++n) { /* t_ADCVREG_STUP 20 us */
        __NOP();
    }
    ADC1->CR &= ~ADC_CR_ADCALDIF;
    ADC1->CR |= ADC_CR_ADCAL;
    if (!wait_flag(&ADC1->CR, ADC_CR_ADCAL, false)) {
        return false;
    }
    for (n = 0u; n < 64u; ++n) { /* at least 4 ADC clocks between ADCAL = 0 and ADEN = 1 (RM0440 21.4.9) */
        __NOP();
    }
    ADC1->SMPR1 = (4u << ADC_SMPR1_SMP1_Pos) | (4u << ADC_SMPR1_SMP7_Pos);
    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    return wait_flag(&ADC1->ISR, ADC_ISR_ADRDY, true);
}

static bool convert(uint32_t channel, uint16_t *out)
{
    ADC1->SQR1 = channel << ADC_SQR1_SQ1_Pos;
    ADC1->ISR = ADC_ISR_EOC;
    ADC1->CR |= ADC_CR_ADSTART;
    if (!wait_flag(&ADC1->ISR, ADC_ISR_EOC, true)) {
        return false;
    }
    *out = (uint16_t)ADC1->DR;
    return true;
}

bool board_adc_read(void *ctx, uint16_t *vs_raw, uint16_t *is_raw)
{
    (void)ctx;
    return convert(BOARD_VS_CHANNEL, vs_raw) && convert(BOARD_IS_CHANNEL, is_raw);
}
