/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * IWDG prescaler and reload for the STM32G474 (lane H motion image).
 * Pure arithmetic, host-tested (tests/ctl017_motion/test_board_iwdg.c).
 *
 * The IWDG counts LSI/prescaler ticks from reload down to 0, prescaler
 * 4..256 (PR 0..6), reload 1..4095 (RM0440 section 41). LSI is 32 kHz
 * nominal; DS12288 Rev 6 Table 63 gives f_LSI 29.5 kHz min, 34 kHz max.
 * timeout = (reload + 1) * prescaler / f_LSI. The smallest prescaler that
 * reaches the target keeps the resolution best.
 */
#ifndef CTL017_BOARD_IWDG_H
#define CTL017_BOARD_IWDG_H

#include <stdbool.h>
#include <stdint.h>

#define BOARD_LSI_NOM_HZ 32000u
#define BOARD_LSI_MIN_HZ 29500u
#define BOARD_LSI_MAX_HZ 34000u

/* Default per Evans (brief fw9 item 8): 100 ms. */
#ifndef CTL017_IWDG_TIMEOUT_MS
#define CTL017_IWDG_TIMEOUT_MS 100u
#endif

typedef struct {
    uint8_t pr;        /* IWDG_PR value 0..6 (prescaler 4 << pr) */
    uint16_t reload;   /* IWDG_RLR 0..4095 */
    uint32_t t_nom_us, t_min_us, t_max_us; /* achieved timeout at LSI nominal, max, min */
} board_iwdg_cfg_t;

static inline bool board_iwdg_compute(uint32_t timeout_ms, board_iwdg_cfg_t *c)
{
    for (uint8_t pr = 0; pr <= 6u; pr++) {
        uint32_t div = 4u << pr;
        /* ticks at nominal LSI */
        uint32_t ticks = (uint32_t)(((uint64_t)timeout_ms * BOARD_LSI_NOM_HZ + (uint64_t)div * 500u) / ((uint64_t)div * 1000u));
        if (ticks >= 1u && ticks <= 4096u) {
            c->pr = pr;
            c->reload = (uint16_t)(ticks - 1u);
            c->t_nom_us = (uint32_t)((uint64_t)ticks * div * 1000000u / BOARD_LSI_NOM_HZ);
            c->t_min_us = (uint32_t)((uint64_t)ticks * div * 1000000u / BOARD_LSI_MAX_HZ);
            c->t_max_us = (uint32_t)((uint64_t)ticks * div * 1000000u / BOARD_LSI_MIN_HZ);
            return true;
        }
    }
    return false;
}

#endif /* CTL017_BOARD_IWDG_H */
