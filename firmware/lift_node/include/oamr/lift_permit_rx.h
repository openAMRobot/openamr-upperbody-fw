/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_PERMIT_RX_H
#define OAMR_LIFT_PERMIT_RX_H

/*
 * CTL-017 side of the H723 lift permit contract (openamr-upperbody-fw docs/ctl017_permit_contract.md,
 * decided 15 Dec 2026). The base controller (STM32H723) is the only producer; CTL-017 is the final gate.
 *
 * Frame: COB-ID 0x410, exactly 6 bytes, little endian: [flag, boot_lo, boot_hi, seq_lo, seq_hi, reason].
 * Only flag 1 grants. Rules, in the order they are applied to a received frame:
 *   1. expiry first: a permit is stale timeout_ms after the last valid grant received (200 ms);
 *   2. a length other than 6 withdraws;
 *   3. the first frame of a session, or a frame with a new boot identity, withdraws and is a
 *      baseline only;
 *   4. a repeated sequence never refreshes (a repeat without flag 1 still withdraws);
 *   5. a backwards sequence (modulo 2^16 difference >= 0x8000) withdraws and is the new baseline;
 *   6. a forward frame with flag 1 grants or refreshes; any other flag withdraws.
 * Every grant after a withdrawal or expiry starts a new generation. The core accepted its run under
 * one generation, so a run never continues into the next one: motion needs a new generation and a
 * new command. lift_permit_rx_reset() (any NMT transition, the base controller's boot-up) withdraws
 * and forgets the session.
 */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LIFT_PERMIT_LEN 6u

typedef struct {
    uint32_t timeout_ms;
    bool valid;
    bool session;
    uint16_t boot;
    uint16_t seq;
    uint8_t reason;
    uint32_t grant_ms;
    uint32_t generation;
} lift_permit_rx_t;

void lift_permit_rx_init(lift_permit_rx_t *p, uint32_t timeout_ms);
void lift_permit_rx_reset(lift_permit_rx_t *p);
void lift_permit_rx_expire(lift_permit_rx_t *p, uint32_t now_ms);
void lift_permit_rx_frame(lift_permit_rx_t *p, const uint8_t *data, uint8_t dlc, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_PERMIT_RX_H */
