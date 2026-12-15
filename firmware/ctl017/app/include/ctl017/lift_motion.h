/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Motion module slot of the CTL-017 node.
 *
 * The node (ctl017_node.c) owns everything except lift motion: CANopen,
 * the command sequence rules, the monitor, the auxiliary outputs and the
 * status assembly. Lift motion (H-bridge, PWM, INH, homing, the move
 * state machine, the drive gate, the permit check) is lane H and comes in
 * PR 4 as one implementation of ctl017_motion_ops_t.
 *
 * Without a registered module the node uses ctl017_motion_none: STOP is
 * accepted (there is nothing to stop), MOVE_TO_STOP and START_HOMING are
 * answered with CTL017_RESULT_NOT_AVAILABLE, the drive output request is
 * always off.
 *
 * Contract for an implementation:
 *  - command() is called once per new command (new seq) that passed the
 *    node checks (known op, valid stop_id for MOVE_TO_STOP). It returns a
 *    cmd_result code (docs/ctl017_object_dictionary.md section 6). STOP
 *    must never be rejected. CLEAR_FAULT reaches the module through
 *    clear_faults(), not through command().
 *  - keepalive() is called for a repeated command with identical content.
 *  - step() runs every 1 ms tick after the monitor and fills out. The
 *    board port drives the H-bridge only from out->drive.
 *  - The module reads the monitor through the view and the link through
 *    ctl017_motion_in_t; it never touches the CAN layer.
 */
#ifndef CTL017_LIFT_MOTION_H
#define CTL017_LIFT_MOTION_H

#include <stdbool.h>
#include <stdint.h>

#include "ctl017/lift_iface.h"
#include "ctl017/lift_monitor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* cmd_result 13: motion is not available in this build (no motion module).
 * Proposal, code number TODO(Evans) to confirm with D11. */
#define CTL017_RESULT_NOT_AVAILABLE 13u

/* Drive request to the board port. dir: +1 up, -1 down, 0 off. */
typedef struct {
    bool enable;               /* INH high on both half-bridges */
    int8_t dir;
    uint16_t duty_permille;
    bool brake;                /* both low sides on (stop_mode_brake) */
} ctl017_drive_req_t;

typedef struct {
    const ctl017_monitor_view_t *mon;
    const ctl017_lift_params_t *params;
    const ctl017_iface_rx_t *rx;   /* link state, raw lift command, permit record */
    bool link_ok;                  /* heartbeat consumer ACTIVE and no bus-off */
    uint32_t now_ms;
} ctl017_motion_in_t;

typedef struct {
    uint8_t state;             /* CTL017_STATE_* */
    uint8_t target_stop_id;    /* CTL017_STOP_NONE if none */
    uint16_t faults;           /* motion-owned latched faults (F03, F04, F06, F07, F08) */
    bool homed;
    bool recovery_required;
    bool busy;                 /* move, homing or stopping in progress */
    uint8_t async_result;      /* CTL017_RESULT_NONE, or a result to report for the current seq */
    ctl017_drive_req_t drive;
} ctl017_motion_out_t;

typedef struct {
    void *ctx;
    void (*reset)(void *ctx, uint32_t now_ms);
    uint8_t (*command)(void *ctx, uint8_t op, uint8_t stop_id, const ctl017_motion_in_t *in);
    void (*keepalive)(void *ctx, const ctl017_motion_in_t *in);
    /* CLEAR_FAULT: clear each motion fault whose condition is gone; returns
     * the motion faults that remain. */
    uint16_t (*clear_faults)(void *ctx, const ctl017_motion_in_t *in);
    void (*step)(void *ctx, const ctl017_motion_in_t *in, ctl017_motion_out_t *out);
} ctl017_motion_ops_t;

/* The "no motion" module used until PR 4 registers its own. */
extern const ctl017_motion_ops_t ctl017_motion_none;

#ifdef __cplusplus
}
#endif

#endif /* CTL017_LIFT_MOTION_H */
