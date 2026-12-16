/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * "No motion" module. MOTION STUB: lift motion is lane H (PR 4). Until a
 * motion module is registered the drive request is always off and every
 * command that would move the lift is answered with
 * CTL017_RESULT_NOT_AVAILABLE.
 */
#include "ctl017/lift_motion.h"

#include <stddef.h>

static void none_reset(void *ctx, uint32_t now_ms)
{
    (void)ctx;
    (void)now_ms;
}

static uint8_t none_command(void *ctx, uint8_t op, uint8_t stop_id, const ctl017_motion_in_t *in)
{
    (void)ctx;
    (void)stop_id;
    (void)in;
    if (op == CTL017_OP_STOP) {
        return 0u; /* STOP is never rejected; nothing is driving. */
    }
    return CTL017_RESULT_NOT_AVAILABLE;
}

static void none_keepalive(void *ctx, const ctl017_motion_in_t *in)
{
    (void)ctx;
    (void)in;
}

static uint16_t none_clear(void *ctx, const ctl017_motion_in_t *in)
{
    (void)ctx;
    (void)in;
    return 0u;
}

static void none_step(void *ctx, const ctl017_motion_in_t *in, ctl017_motion_out_t *out)
{
    (void)ctx;
    const ctl017_monitor_view_t *m = in->mon;
    out->state = !m->inputs_settled ? CTL017_STATE_INIT
                 : m->position_valid ? CTL017_STATE_IDLE
                                     : CTL017_STATE_UNHOMED;
    out->target_stop_id = CTL017_STOP_NONE;
    out->faults = 0u;
    out->homed = false;
    out->recovery_required = !m->position_valid;
    out->busy = false;
    out->async_result = CTL017_RESULT_NONE;
    out->drive.enable = false;
    out->drive.dir = 0;
    out->drive.duty_permille = 0u;
    out->drive.brake = false;
    out->invalidate_position = false;
    out->raise_f02 = false;
    out->ref_request = false;
    out->ref_dir = 0;
    out->ref_pos_um = 0;
    out->diag_cfg_missing = 0;
    out->diag_hall_at_rest = 0;
    out->diag_stops_permit_loss = 0;
}

const ctl017_motion_ops_t ctl017_motion_none = {
    NULL, none_reset, none_command, none_keepalive, none_clear, none_step,
};
