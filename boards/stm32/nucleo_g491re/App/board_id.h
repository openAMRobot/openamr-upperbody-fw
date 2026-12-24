/* SPDX-License-Identifier: MIT */
#ifndef BOARD_ID_H
#define BOARD_ID_H

/* Image identity: each image runs only on the device it was built for. DBGMCU_IDCODE DEV_ID[11:0]
 * (RM0440 47.6.1): 0x469 category 3 (STM32G474), 0x479 category 4 (STM32G491). REV_ID is ignored.
 * The build defines exactly one device macro (CMakeLists.txt, CTL017_BOARD). */
#include <stdbool.h>
#include <stdint.h>

#if defined(STM32G474xx) && defined(STM32G491xx)
#error "board_id.h: define only one of STM32G474xx and STM32G491xx"
#elif defined(STM32G474xx)
#define BOARD_DEV_ID 0x469u
#elif defined(STM32G491xx)
#define BOARD_DEV_ID 0x479u
#else
#error "board_id.h: define STM32G474xx or STM32G491xx"
#endif

static inline bool board_id_matches(uint32_t idcode)
{
    return (idcode & 0xFFFu) == BOARD_DEV_ID;
}

#endif /* BOARD_ID_H */
