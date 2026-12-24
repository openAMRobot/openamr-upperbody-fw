/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_CORE_H
#define OAMR_LIFT_CORE_H

/*
 * CTL-017 lift core: commands, homing, moves, stops, supervision and duty. Portable C11, no HAL:
 * hardware is reached only through the four interfaces of firmware/lift_hw, time is passed in.
 *
 * One step (lift_core_step):
 *   1. sample position and supply (before anything is decided);
 *   2. account the duty of the output applied since the last step (the first step is the time origin);
 *   3. apply what the samples show: an invalid position sensor, or any Hall edge while the applied
 *      output was OFF, drops the reference; a live driver fault latches DRIVE;
 *   4. supervise the active run and an energized stop against their deadlines as they stood before
 *      this step;
 *   5. handle the command, if any;
 *   6. apply the output.
 *
 * Rules:
 *   - every fault is latched, drives OFF and drops the reference; CLEAR_FAULT clears the latch only
 *     when nothing moves and the driver fault is gone (a readable IS sample), and never restores it;
 *   - MOVE_TO_STOP needs a homed lift; START_HOMING drops the reference unless it is refused BUSY;
 *   - every motion needs a commissioned, valid profile and a valid current sample before it energizes;
 *   - an active run, and every energized stop, needs every step: no fault, the clock, a valid permit
 *     of the generation the run was accepted under, the link, a command frame within keepalive_ms,
 *     the switched driver supply and duty budget. A loss drives OFF, discards the target or home
 *     candidate and publishes the loss once as the run's result; a link or keep-alive loss also
 *     latches LINK (F07). Nothing restarts a run: only a new command under a valid permit does;
 *   - commands: STOP always acts. The first frame after init is a baseline (14). While a run is
 *     active or stopping, a frame equal to its command (seq, op, stop) only keeps it alive. A frame
 *     with the sequence of the last frame is a duplicate (ignored) or a conflict (10). A sequence
 *     1..127 ahead of the last frame (modulo 256) is a new command; one behind it is stale (14), so
 *     an earlier command never runs again after a later one;
 *   - homing drives down until the end stop reports REACHED (at most the stroke in counts), waits
 *     for standstill with the drive off, drives up and must see backoff_um of upward Hall travel with
 *     conducting current, and at most backoff_um + wrong_dir_counts. The reference is committed only
 *     when the final brake has reached standstill with no loss on that sample. Standstill always
 *     means a quiet interval of valid Hall samples.
 *     A refused, aborted or failed homing leaves the lift unhomed;
 *   - after init (a reset) the lift is unhomed, no run is active, and the duty waits a full rest.
 */
#include "oamr/lift_config.h"
#include "oamr/lift_duty.h"
#include "oamr/lift_end_stop.h"
#include "oamr/lift_motor.h"
#include "oamr/lift_position.h"
#include "oamr/lift_supply.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    lift_motor_t motor;
    lift_position_t position;
    lift_supply_t supply;
    lift_end_stop_t end_stop;
} lift_hw_t;

/* Operation codes of LiftCommand. */
enum {
    LIFT_OP_STOP = 0,
    LIFT_OP_MOVE_TO_STOP = 1,
    LIFT_OP_CLEAR_FAULT = 2,
    LIFT_OP_START_HOMING = 3
};

/* cmd_result codes. */
enum {
    LIFT_RESULT_OK = 0,
    LIFT_RESULT_INVALID_STOP = 1,
    LIFT_RESULT_POSITION_INVALID = 2,
    LIFT_RESULT_FAULT = 3,
    LIFT_RESULT_BUSY = 5,
    LIFT_RESULT_NOT_HOMED = 6,
    LIFT_RESULT_CLEAR_REFUSED = 7,
    LIFT_RESULT_HOME_PRECONDITION = 8,
    LIFT_RESULT_UNKNOWN_OP = 9,
    LIFT_RESULT_SEQ_CONFLICT = 10,
    LIFT_RESULT_NO_MOTOR_POWER = 11,
    LIFT_RESULT_LINK = 12,
    LIFT_RESULT_NOT_AVAILABLE = 13,
    LIFT_RESULT_STALE_COMMAND = 14,
    LIFT_RESULT_STOP_MISSED = 15,
    LIFT_RESULT_NO_PERMIT = 0x80,
    LIFT_RESULT_NONE = 0xFF
};

/* Latched faults. Every one drops the reference. */
enum {
    LIFT_FAULT_HALL = 1u << 0,        /* position sensor invalid while driven, or travel against the drive */
    LIFT_FAULT_STALL = 1u << 1,       /* current flows, no Hall edges (jam or Hall failure) */
    LIFT_FAULT_OVERCURRENT = 1u << 2, /* current above the jam limit */
    LIFT_FAULT_TRAVEL = 1u << 3,      /* travel longer than its timeout, or homing further than the stroke */
    LIFT_FAULT_STANDSTILL = 1u << 4,  /* no standstill after the drive went off, or motion in the homing pause */
    LIFT_FAULT_CUTOFF = 1u << 5,      /* motor circuit open where it must conduct (a move, the homing back-off) */
    LIFT_FAULT_DRIVE = 1u << 6,       /* the driver reported a fault, or the current could not be read while driven */
    LIFT_FAULT_LINK = 1u << 7         /* F07: link or command keep-alive lost while energized */
};

/* Wire states (TPDO1 byte 0). */
typedef enum {
    LIFT_STATE_INIT = 0,
    LIFT_STATE_UNHOMED = 1,
    LIFT_STATE_HOMING = 2,
    LIFT_STATE_IDLE = 3,
    LIFT_STATE_MOVING = 4,
    LIFT_STATE_STOPPING = 5,
    LIFT_STATE_FAULT = 6
} lift_state_t;

typedef enum {
    LIFT_PHASE_IDLE = 0,
    LIFT_PHASE_MOVE,
    LIFT_PHASE_HOME_DOWN,
    LIFT_PHASE_HOME_PAUSE,
    LIFT_PHASE_HOME_UP,
    LIFT_PHASE_STOPPING
} lift_phase_t;

/* What the link layer knows, evaluated at the time of the step. */
typedef struct {
    bool clock_ok;               /* the time base is proven */
    bool link_ok;                /* NMT operational and the base controller's heartbeat fresh */
    bool permit_valid;
    uint32_t permit_generation;  /* +1 on every grant after a loss */
} lift_link_view_t;

/* One LiftCommand frame. */
typedef struct {
    uint8_t seq;
    uint8_t op;
    uint8_t stop_id;
} lift_cmd_t;

typedef struct {
    lift_state_t state;
    bool homed;
    bool moving;
    bool at_stop;
    uint8_t stop_id;      /* 0..2 when at_stop, else 0xFF */
    int32_t position_um;  /* Hall position above the cut-off; valid when homed */
    bool motor_power;
    uint16_t faults;
    bool drive_fault_live;
    bool duty_budget_left; /* some energized time is left in this cycle (not the reserve of a given run) */
    uint32_t current_ma;
    uint8_t last_seq;
    uint8_t cmd_result;
    lift_motor_cmd_t output;
} lift_status_t;

typedef struct {
    lift_config_t cfg;
    bool cfg_ok;
    lift_hw_t hw;
    lift_duty_t duty;
    uint32_t now_ms;
    bool stepped;
    /* samples of this step */
    lift_position_sample_t pos;
    lift_supply_sample_t sup;
    bool have_count;
    int32_t count;
    uint32_t last_edge_ms;
    /* state */
    lift_phase_t phase;
    lift_motor_cmd_t out;
    bool homed;
    bool home_pending; /* back-off verified, committed at standstill */
    int32_t home_count;
    int32_t cutoff_count;
    uint16_t faults;
    /* the accepted command and its run */
    bool have_run;
    lift_cmd_t run;
    bool run_open; /* its result is not published yet */
    uint32_t run_generation;
    uint32_t keepalive_ms;
    uint32_t phase_start_ms;
    uint32_t phase_timeout_ms;
    int32_t phase_start_count;
    int32_t phase_best_travel;
    bool has_target;
    int32_t target_um;
    /* the last frame received, and the published result */
    bool have_frame;
    lift_cmd_t frame;
    uint8_t last_seq;
    uint8_t result;
} lift_core_t;

/* cfg is copied. An invalid or uncommissioned configuration refuses HOME and MOVE with NOT_AVAILABLE.
 * Time starts at the first step. */
void lift_core_init(lift_core_t *c, const lift_config_t *cfg, const lift_hw_t *hw);

/* One step at now_ms. cmd is NULL when no command was received. */
void lift_core_step(lift_core_t *c, uint32_t now_ms, const lift_link_view_t *link, const lift_cmd_t *cmd);

void lift_core_status(const lift_core_t *c, lift_status_t *out);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_CORE_H */
