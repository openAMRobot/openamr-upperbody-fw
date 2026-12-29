/* SPDX-License-Identifier: MIT */
#include "board.h"
#include "board_id.h"
#include "board_pins.h"

/* Runs from the reset handler before .data and .bss exist: registers and the stack only. */

static void pin_low_output(GPIO_TypeDef *port, uint32_t pin)
{
    port->BSRR = 1u << (pin + 16u);                       /* output level low first */
    port->OTYPER &= ~(1u << pin);                         /* push-pull */
    port->PUPDR &= ~(3u << (pin * 2u));                   /* no pull (PB4 loses its NJTRST pull-up) */
    port->MODER = (port->MODER & ~(3u << (pin * 2u))) | (1u << (pin * 2u)); /* output */
}

static void pin_analog(GPIO_TypeDef *port, uint32_t pin)
{
    port->PUPDR &= ~(3u << (pin * 2u));
    port->MODER |= 3u << (pin * 2u);
}

void board_bridge_off(void)
{
    BOARD_INH_U_PORT->BSRR = 1u << (BOARD_INH_U_PIN + 16u);
    BOARD_INH_V_PORT->BSRR = 1u << (BOARD_INH_V_PIN + 16u);
    BOARD_INH_W_PORT->BSRR = 1u << (BOARD_INH_W_PIN + 16u);
    BOARD_IN_U_PORT->BSRR = 1u << (BOARD_IN_U_PIN + 16u);
    BOARD_IN_V_PORT->BSRR = 1u << (BOARD_IN_V_PIN + 16u);
    BOARD_IN_W_PORT->BSRR = 1u << (BOARD_IN_W_PIN + 16u);
}

/* The image links without the C start files (no crt0: the ST reset handler is the entry and there is
 * no exit). __libc_init_array still calls _init; there is nothing to run. */
void _init(void);
void _init(void)
{
}

/* Not an STM32G491 (board_id.h): the bridge inputs stay low; no clock, CAN or main, so
 * the node never boots on CAN3. A debugger halt shows this function. */
static void __attribute__((noreturn, noinline)) board_wrong_device(void)
{
    for (;;) {
    }
}

void SystemInit(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN;
    (void)RCC->AHB2ENR;

    /* INH first, then IN: no half-bridge is enabled while its input is undefined. */
    pin_low_output(BOARD_INH_U_PORT, BOARD_INH_U_PIN);
    pin_low_output(BOARD_INH_V_PORT, BOARD_INH_V_PIN);
    pin_low_output(BOARD_INH_W_PORT, BOARD_INH_W_PIN);
    pin_low_output(BOARD_IN_U_PORT, BOARD_IN_U_PIN);
    pin_low_output(BOARD_IN_V_PORT, BOARD_IN_V_PIN);
    pin_low_output(BOARD_IN_W_PORT, BOARD_IN_W_PIN);

    pin_analog(BOARD_CAN_PORT, BOARD_CAN_TX_PIN); /* until board_can_init */
    pin_analog(GPIOA, 15u);

    /* The UCPD1 dead-battery Rd on PB6/PB4 follows PA9 (Hall 2)/PA10; RM0440 recommends disabling it. */
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;
    PWR->CR3 |= PWR_CR3_UCPD_DBDIS;

    if (!board_id_matches(DBGMCU->IDCODE)) {
        board_wrong_device();
    }

    SCB->CPACR |= (3u << 20) | (3u << 22); /* FPU full access */
}
