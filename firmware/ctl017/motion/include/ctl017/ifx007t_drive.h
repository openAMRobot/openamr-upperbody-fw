/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Drive adapter: ctl017_drive_req_t -> IFX007T half-bridge pin states.
 * Portable; the board port writes the result to the pins (PA7 TIM3_CH2 =
 * IN U, PB6 TIM4_CH1 = IN V, PB10 = INH U, PB4 = INH V; owner pin map).
 *
 * Truth table (docs/safety/lift-motion.md section 2):
 *   off (default, any fault):  INH U = INH V = 0, IN U = IN V = 0
 *   up   (dir +1):  INH both 1, IN U = PWM duty, IN V = 0
 *   down (dir -1):  INH both 1, IN U = 0, IN V = PWM duty
 *   brake:          INH both 1, IN U = IN V = 0 (both low sides on)
 * Never both IN high (no high-side short through the motor); an invalid
 * request (both enable and dir 0 without brake, duty > 1000) maps to off.
 * "Up = IN U" is an assumption: TODO(Evans) motor polarity at bring-up.
 */
#ifndef CTL017_IFX007T_DRIVE_H
#define CTL017_IFX007T_DRIVE_H

#include <stdbool.h>
#include <stdint.h>

#include "ctl017/lift_motion.h"

typedef struct {
    bool inh_u, inh_v;
    uint16_t in_u_permille, in_v_permille;  /* PWM duty on IN; 0 = low */
} ctl017_ifx007t_pins_t;

static inline ctl017_ifx007t_pins_t ctl017_ifx007t_map(const ctl017_drive_req_t *d)
{
    ctl017_ifx007t_pins_t p = {false, false, 0u, 0u};
    if (!d->enable || d->duty_permille > 1000u) {
        return p;
    }
    if (d->brake) {
        p.inh_u = p.inh_v = true;
        return p;
    }
    if (d->dir > 0) {
        p.inh_u = p.inh_v = true;
        p.in_u_permille = d->duty_permille;
    } else if (d->dir < 0) {
        p.inh_u = p.inh_v = true;
        p.in_v_permille = d->duty_permille;
    }
    return p;
}

#endif /* CTL017_IFX007T_DRIVE_H */
