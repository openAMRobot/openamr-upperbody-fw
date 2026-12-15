/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * CTL-017 non-safety outputs: head light bar (Falcon FLDL-i150x15, 24 V,
 * low-side switched) and Getac ZX80 power enable.
 *
 * NOT SAFETY FUNCTIONS. Neither output protects a person. The light is a
 * work light for arm operations; the Getac enable keeps the operator
 * tablet powered. Nothing in the robot's safety relies on either one, and
 * no safety function may be built on them.
 *
 * Defined states:
 *   boot:                 light off, Getac on
 *   CAN loss:             light off, Getac on (until a fresh request after
 *                         the link is back)
 *   link up, request:     as requested (light on only with on = 1 and a
 *                         dim level above 0)
 * "Link up" means the heartbeat consumer of the base controller is ACTIVE
 * and the board reports no bus-off. Requests come from RPDO2 or an SDO
 * write of 0x2011 (both decoded by the application layer).
 */
#ifndef CTL017_AUX_OUTPUTS_H
#define CTL017_AUX_OUTPUTS_H

#include <stdbool.h>
#include <stdint.h>

#include "ctl017/lift_iface.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool light_on;
    uint16_t light_duty_permille; /* 0..1000, low-side PWM duty */
    bool getac_on;
} ctl017_aux_out_t;

typedef struct {
    bool link_ok;
    bool need_fresh;         /* a link loss happened: wait for a new request */
    uint32_t seen_rx_count;  /* rx_count of the last request considered */
    uint32_t link_losses;
    ctl017_aux_out_t out;
} ctl017_aux_outputs_t;

void ctl017_aux_outputs_init(ctl017_aux_outputs_t *o);
/* Called every tick. req may be NULL (no request record). */
void ctl017_aux_outputs_step(ctl017_aux_outputs_t *o, const ctl017_aux_cmd_rx_t *req, bool link_ok);
const ctl017_aux_out_t *ctl017_aux_outputs_get(const ctl017_aux_outputs_t *o);
/* CTL017_AUX_LIGHT_ON | CTL017_AUX_GETAC_EN as reported in TPDO2 byte 7. */
uint8_t ctl017_aux_outputs_flags(const ctl017_aux_outputs_t *o);

#ifdef __cplusplus
}
#endif

#endif /* CTL017_AUX_OUTPUTS_H */
