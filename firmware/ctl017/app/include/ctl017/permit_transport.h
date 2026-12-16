/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Lift permit transport (adapter, lane H draft). Decodes the RPDO3 permit
 * frame of the STM32H723 base controller and does the session, sequence,
 * length and freshness checks at the transport boundary. It hands the
 * motion core a normalized ctl017_permit_view_t. Portable C11, no HAL.
 *
 * Frame (docs/safety/lift-motion.md section 4; defaults are the contract
 * values of 15 Dec 2026, named parameters, TODO(Evans) to freeze in I8):
 *   COB-ID CTL017_PERMIT_COB_ID (0x410), exactly 6 bytes, little-endian:
 *   byte 0 flag u8 (1 = permit), bytes 1..2 producer boot identity u16,
 *   bytes 3..4 sequence u16 (+1 per frame, modulo 2^16), byte 5 reason u8.
 *
 * Rules:
 *  - no permit at start-up, after any NMT transition and after a producer
 *    boot change;
 *  - only frames received in OPERATIONAL count;
 *  - a length other than 6 or a flag other than 1 withdraws the permit;
 *  - a session starts with a baseline frame; a grant needs a later frame
 *    that steps the sequence forward (difference 1..32767) with flag 1;
 *  - a repeated sequence (difference 0) never refreshes;
 *  - a backwards sequence (difference 32768..65535) withdraws at once and
 *    becomes the new baseline;
 *  - the permit is stale when timeout_ms or more passed since the last
 *    refresh, or when time went backwards.
 * Every grant after a loss increments `generation`; the motion core binds
 * an accepted command to the generation it was accepted under.
 */
#ifndef CTL017_PERMIT_TRANSPORT_H
#define CTL017_PERMIT_TRANSPORT_H

#include <stdbool.h>
#include <stdint.h>

#include "ctl017/lift_motion.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CTL017_PERMIT_FRAME_LEN     6u
#define CTL017_PERMIT_FLAG_GRANTED  1u
/* Default freshness timeout (0x1402:05), Evans 15 Dec 2026. Not the 300 ms
 * heartbeat consumer time. */
#define CTL017_PERMIT_TIMEOUT_DEFAULT_MS 200u

typedef struct {
    uint16_t timeout_ms;      /* 0 = not configured: never valid */
    bool have_baseline;
    bool have_boot;
    uint16_t boot;
    uint16_t last_seq;
    bool valid;
    uint32_t generation;
    uint64_t refreshed_ms;
    uint8_t reason;
    /* diagnostics */
    uint32_t frames, len_rejects, flag_rejects, repeats, backwards, boot_changes, nmt_resets, timeouts;
} ctl017_permit_transport_t;

void ctl017_permit_transport_init(ctl017_permit_transport_t *t, uint16_t timeout_ms);
/* A frame with the permit COB-ID. operational: the node is OPERATIONAL. */
void ctl017_permit_transport_frame(ctl017_permit_transport_t *t, const uint8_t *data, uint8_t dlc,
                                   bool operational, uint64_t now_ms);
/* Any NMT state change or reset communication. */
void ctl017_permit_transport_nmt(ctl017_permit_transport_t *t);
/* Freshness check, every tick. clock_backwards: the clock saw time going backwards. */
void ctl017_permit_transport_step(ctl017_permit_transport_t *t, uint64_t now_ms, bool clock_backwards);
ctl017_permit_view_t ctl017_permit_transport_view(const ctl017_permit_transport_t *t);

#ifdef __cplusplus
}
#endif

#endif /* CTL017_PERMIT_TRANSPORT_H */
