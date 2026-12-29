/* SPDX-License-Identifier: MIT */
#include "board.h"
#include "board_pins.h"

/* Independent watchdog on LSI (32 kHz typ.): /32, reload 100, nominally 100 ms (94 to 108.5 ms over
 * the LSI range of DS13122 table 44). It is NOT frozen in debug: a halt longer than that resets the
 * MCU and the pull-downs hold all six bridge inputs low. */

#define RESET_POR 0x01u
#define RESET_PIN 0x02u
#define RESET_IWDG 0x04u
#define RESET_SOFTWARE 0x08u
#define RESET_OTHER 0x10u

uint8_t board_reset_cause(void)
{
    const uint32_t csr = RCC->CSR;
    uint8_t cause = 0u;

    cause |= (csr & RCC_CSR_BORRSTF) != 0u ? RESET_POR : 0u;
    cause |= (csr & RCC_CSR_PINRSTF) != 0u ? RESET_PIN : 0u;
    cause |= (csr & RCC_CSR_IWDGRSTF) != 0u ? RESET_IWDG : 0u;
    cause |= (csr & RCC_CSR_SFTRSTF) != 0u ? RESET_SOFTWARE : 0u;
    cause |= (csr & (RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF | RCC_CSR_OBLRSTF)) != 0u ? RESET_OTHER : 0u;
    RCC->CSR |= RCC_CSR_RMVF;
    return cause;
}

void board_iwdg_start(void)
{
    DBGMCU->APB1FZR1 &= ~DBGMCU_APB1FZR1_DBG_IWDG_STOP;
    IWDG->KR = 0xCCCCu;
    IWDG->KR = 0x5555u;
    IWDG->PR = 3u;   /* /32 */
    IWDG->RLR = 100u;
    while (IWDG->SR != 0u) {
    }
    IWDG->KR = 0xAAAAu;
}

void board_iwdg_refresh(void)
{
    IWDG->KR = 0xAAAAu;
}
