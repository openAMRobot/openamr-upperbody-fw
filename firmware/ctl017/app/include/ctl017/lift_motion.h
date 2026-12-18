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
/* cmd_result codes of the motion module (D11, Evans 15 Dec 2026). */
#define CTL017_RESULT_POSITION_INVALID 2u
#define CTL017_RESULT_FAULT_ACTIVE     3u
#define CTL017_RESULT_LIMIT_ACTIVE     4u
#define CTL017_RESULT_BUSY             5u
#define CTL017_RESULT_RECOVERY         6u
#define CTL017_RESULT_HOMING_PRECOND   8u
#define CTL017_RESULT_MOTOR_POWER      11u
#define CTL017_RESULT_HEARTBEAT_STALE  12u
#define CTL017_RESULT_NO_PERMIT        0x80u

/* Drive request to the board port. dir: +1 up, -1 down, 0 off. */
typedef struct {
    bool enable;               /* INH high on both half-bridges */
    int8_t dir;
    uint16_t duty_permille;
    bool brake;                /* both low sides on (stop_mode_brake) */
} ctl017_drive_req_t;

/* Lift permit as the CANopen transport hands it to the motion core
 * (docs/safety/lift-motion.md section 4). The transport has already checked
 * length, flag, boot identity, sequence, NMT state and freshness; the core
 * only reads the result. Without a transport (CTL017_PERMIT_OD off) the
 * node passes an all-zero view: no permit (fail closed). */
typedef struct {
    bool valid;                /* fresh, in-session, flag == 1 */
    uint32_t generation;       /* +1 on every grant after a loss and every new session */
    uint16_t producer_boot;    /* boot identity of the current session */
    uint8_t reason;            /* copied from the last frame, never interpreted */
} ctl017_permit_view_t;

typedef struct {
    const ctl017_monitor_view_t *mon;
    const ctl017_lift_params_t *params;
    const ctl017_iface_rx_t *rx;   /* link state, raw lift command, permit record */
    bool link_ok;                  /* heartbeat consumer ACTIVE and no bus-off */
    uint32_t now_ms;
    uint64_t now64_ms;             /* the node's one monotonic clock (ctl017/mono_clock.h) */
    bool clock_backwards;          /* the clock saw time going backwards this tick */
    ctl017_permit_view_t permit;   /* normalized by the transport; all zero = no permit */
    bool loop_overrun;             /* the board port reports the previous 1 ms step overran */
    bool driver_fault;             /* review item 10: the board's bridge driver is not usable (PWM init failed) */
} ctl017_motion_in_t;

typedef struct {
    uint8_t state;             /* CTL017_STATE_* */
    uint8_t target_stop_id;    /* CTL017_STOP_NONE if none */
    uint16_t faults;           /* motion-owned latched faults (F03, F04, F06, F07, F08) */
    bool homed;
    bool recovery_required;
    bool busy;                 /* move, homing or stopping in progress */
    uint8_t async_result;      /* one-shot: CTL017_RESULT_NONE, or a result for the accepted run's seq (this step only) */
    ctl017_drive_req_t drive;
    /* Requests to the monitor, applied by the node after step(). */
    bool invalidate_position;  /* drop the monitor reference (Hall edge at rest, stall, ...) */
    bool raise_f02;            /* Hall inconsistent with the command (wrong direction, rate, stroke) */
    bool ref_request;          /* take a reference at ref_pos_um if the edge qualifies (homing) */
    int8_t ref_dir;            /* direction the mark must have been reached in */
    int32_t ref_pos_um;
    /* Diagnostics (lane H, 0x2104). */
    uint8_t diag_cfg_missing;          /* first missing configuration group, 0 = complete */
    uint32_t diag_hall_at_rest, diag_stops_permit_loss;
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
