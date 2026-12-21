/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_CORE_H
#define OAMR_LIFT_CORE_H

/*
 * CTL-017 lift core: commands, homing, moves, stops, supervision and duty. Portable C11, no HAL:
 * hardware is reached only through the four interfaces of firmware/lift_hw, time is passed in.
 *
 * One step (lift_core_step):
 *   1. sample position and supply (before anything is decided);
 *   2. account the duty of the output applied since the last step;
 *   3. apply what the samples show: an invalid position sensor or a Hall edge while the drive is
 *      off (idle) drops the reference; a live driver fault latches DRIVE;
 *   4. supervise the active run against its deadlines as they stood before this step;
 *   5. handle the command, if any;
 *   6. apply the output.
 *
 * Rules:
 *   - every fault is latched, drops the reference and drives OFF; CLEAR_FAULT clears the latch only
 *     when the live driver fault is gone and never restores the reference;
 *   - MOVE_TO_STOP needs a valid reference (homed); only START_HOMING runs without one;
 *   - an active run (move or homing) needs, every step: a valid permit of the generation it was
 *     accepted under, the link, the clock, a command repeat within keepalive_ms, the switched driver
 *     supply and duty budget. A loss drives OFF and discards the run; nothing restarts it, only a
 *     new command under a valid permit;
 *   - STOP is never refused and brakes a healthy run; a loss while braking drives OFF;
 *   - homing drives down until the end stop reports REACHED, waits for standstill, then drives up
 *     and must see backoff_um of upward Hall travel (the circuit conducts, so the cut-off was the end
 *     switch and not an open lead). Only then is the cut-off point the reference (0). A refused,
 *     aborted or failed homing leaves the lift unhomed;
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
    LIFT_FAULT_TIMEOUT = 1u << 3,     /* travel took longer than its timeout */
    LIFT_FAULT_STANDSTILL = 1u << 4,  /* no standstill after the drive went off */
    LIFT_FAULT_CUTOFF = 1u << 5,      /* motor circuit open where it must conduct (a move, the homing back-off) */
    LIFT_FAULT_DRIVE = 1u << 6        /* the driver reported a fault, or the current could not be read while driven */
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

typedef enum {
    LIFT_CMD_NEW = 0,  /* a sequence number not seen before */
    LIFT_CMD_REPEAT,   /* the same sequence and content as the last frame: keep-alive only */
    LIFT_CMD_CONFLICT, /* the same sequence with different content */
    LIFT_CMD_BASELINE  /* the first frame after a reset: never starts motion */
} lift_cmd_kind_t;

typedef struct {
    lift_cmd_kind_t kind;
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
    bool duty_allows_start;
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
    int32_t home_count;
    int32_t cutoff_count;
    uint16_t faults;
    /* the active run */
    uint8_t run_seq;
    uint32_t run_generation;
    uint32_t keepalive_ms;
    uint32_t phase_start_ms;
    uint32_t phase_timeout_ms;
    int32_t phase_start_count;
    bool has_target;
    int32_t target_um;
    /* the last command */
    uint8_t last_seq;
    uint8_t result;
} lift_core_t;

/* cfg is copied; an invalid configuration refuses every motion command with NOT_AVAILABLE. */
void lift_core_init(lift_core_t *c, const lift_config_t *cfg, const lift_hw_t *hw, uint32_t now_ms);

/* One step at now_ms. cmd is NULL when no command was received. */
void lift_core_step(lift_core_t *c, uint32_t now_ms, const lift_link_view_t *link, const lift_cmd_t *cmd);

void lift_core_status(const lift_core_t *c, lift_status_t *out);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_CORE_H */
