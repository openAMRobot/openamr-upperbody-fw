/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * CANopen configuration of the image. Every value waits for an Evans
 * ruling and is 0 (unset) unless given on the CMake command line:
 *
 *   -DCTL017_BOARD_DEFS="BOARD_CO_BASE_NODE=1;BOARD_CO_HB_MS=100;..."
 *
 * With any value unset the node stays silent on the bus (the application
 * layer refuses to start, CTL017_APP_NOT_CONFIGURED) and the LED blinks
 * the "not configured" pattern. Proposals from the object dictionary
 * document: base node 0x01, heartbeat 100 ms, consumer 300 ms (D15),
 * TPDO inhibit 10 ms, event 100 ms. None is compiled in.
 */
#ifndef CTL017_BOARD_CONFIG_H
#define CTL017_BOARD_CONFIG_H

#ifndef BOARD_CO_BASE_NODE
#define BOARD_CO_BASE_NODE 0u       /* TODO(Evans) */
#endif
#ifndef BOARD_CO_HB_MS
#define BOARD_CO_HB_MS 0u           /* 0x1017, TODO(Evans) */
#endif
#ifndef BOARD_CO_HBC_MS
#define BOARD_CO_HBC_MS 0u          /* 0x1016:01, TODO(Evans) */
#endif
#ifndef BOARD_CO_INHIBIT_100US
#define BOARD_CO_INHIBIT_100US 0u   /* 0x1800:03, 0x1801:03, TODO(Evans) */
#endif
#ifndef BOARD_CO_EVENT_MS
#define BOARD_CO_EVENT_MS 0u        /* 0x1800:05, 0x1801:05, TODO(Evans) */
#endif
#ifndef BOARD_CO_RPDO1_MS
#define BOARD_CO_RPDO1_MS 0u        /* 0x1400:05, TODO(Evans) */
#endif
#ifndef BOARD_CO_PRODUCT
#define BOARD_CO_PRODUCT 0u         /* 0x1018:02, TODO(Evans) */
#endif
#ifndef BOARD_CO_REVISION
#define BOARD_CO_REVISION 0u        /* 0x1018:03, TODO(Evans) */
#endif
#ifndef BOARD_IWDG_RELOAD_MS
#define BOARD_IWDG_RELOAD_MS 100u   /* TODO(Evans): watchdog timeout */
#endif

#endif /* CTL017_BOARD_CONFIG_H */
