/* SPDX-License-Identifier: MIT */
#include "board.h"
#include "board_pins.h"

static void level(GPIO_TypeDef *port, uint32_t pin, bool high)
{
    port->BSRR = high ? (1u << pin) : (1u << (pin + 16u));
}

void board_bridge_write_inh(void *ctx, bool u, bool v, bool w)
{
    (void)ctx;
    level(BOARD_INH_U_PORT, BOARD_INH_U_PIN, u);
    level(BOARD_INH_V_PORT, BOARD_INH_V_PIN, v);
    level(BOARD_INH_W_PORT, BOARD_INH_W_PIN, w);
}

void board_bridge_write_in(void *ctx, bool u, bool v, bool w)
{
    (void)ctx;
    level(BOARD_IN_U_PORT, BOARD_IN_U_PIN, u);
    level(BOARD_IN_V_PORT, BOARD_IN_V_PIN, v);
    level(BOARD_IN_W_PORT, BOARD_IN_W_PIN, w);
}
