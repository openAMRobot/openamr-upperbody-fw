/* SPDX-License-Identifier: MIT */
#ifndef BOARD_ID_H
#define BOARD_ID_H

/* The image runs only on the STM32G491: DBGMCU_IDCODE DEV_ID[11:0] is 0x479 (RM0440 47.6.1,
 * category 4). REV_ID is ignored. */
#include <stdbool.h>
#include <stdint.h>

#define BOARD_DEV_ID 0x479u

static inline bool board_id_matches(uint32_t idcode)
{
    return (idcode & 0xFFFu) == BOARD_DEV_ID;
}

#endif /* BOARD_ID_H */
