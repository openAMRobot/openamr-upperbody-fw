/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * CTL-017 lift motion core (lane H draft, owner Evans). Portable C11.
 *
 * One implementation of ctl017_motion_ops_t (ctl017/lift_motion.h): the
 * move and homing state machine, the command checks, the permit gate,
 * fault latching and the deploy-parameter check. It reads only the
 * normalized inputs of ctl017_motion_in_t (monitor view, link state,
 * permit view, parameters, the monotonic clock) and writes only
 * ctl017_motion_out_t. It never calls HAL, registers, a tick function or
 * the CANopen stack. The board port turns out->drive into IFX007T pin
 * states through the drive adapter (ctl017/ifx007t_drive.h).
 *
 * Specification: docs/safety/lift-motion.md. Nothing here is a safety
 * function: the hardwired stop chain removes the motor stage supply
 * independently of this code (D6, D13).
 */
#ifndef CTL017_LIFT_MOTION_CORE_H
#define CTL017_LIFT_MOTION_CORE_H

#include <stdbool.h>
#include <stdint.h>

#include "ctl017/lift_motion.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Owner answer of 27 Oct 2026: stops 0 and 2 sit 5 mm inside the end
 * switches. */
#define CTL017_STOP_END_OFFSET_UM 5000
/* D3 stop tolerance and D10 stroke cross-check tolerance: plus or minus 2 mm. */
#define CTL017_STROKE_TOL_UM 2000
/* Buckets of the operating-duty supervisor's rolling window. */
#define CTL017_DUTY_BUCKETS 60u

/* Internal phase (the wire state is derived from it). */
typedef enum {
    CTL017_PH_IDLE = 0,
    CTL017_PH_MOVE,
    CTL017_PH_HOME_BACKOFF,
    CTL017_PH_HOME_DOWN,
    CTL017_PH_STOPPING,
} ctl017_motion_phase_t;

/* Why the deploy configuration is incomplete (first missing item). */
typedef enum {
    CTL017_CFG_OK = 0,
    CTL017_CFG_HALL,          /* monitor Hall config (scale, edges, direction, jump limit, stops) */
    CTL017_CFG_GEOMETRY,      /* stops, switch distance and the 5 mm offsets */
    CTL017_CFG_DRIVE,         /* duties, ramp, neutral, speeds, stop_mode_brake */
    CTL017_CFG_SUPERVISION,   /* Hall window, rates, stall, wrong direction, travel timeout */
    CTL017_CFG_CURRENT,       /* current sense scale, overcurrent limit and time */
    CTL017_CFG_STANDSTILL,    /* standstill quiet time and timeout, debounce */
    CTL017_CFG_SWITCHES,      /* end switches wired, back-off */
    CTL017_CFG_REF,           /* ref_min_run_counts */
    CTL017_CFG_DUTY,          /* operating-duty supervisor choice and values */
    CTL017_CFG_KEEPALIVE,     /* RPDO1 deadline (0x1400:05) */
    CTL017_CFG_DRIVER,        /* review item 10: the board's bridge driver (PWM) failed to start */
} ctl017_motion_cfg_t;

typedef struct {
    ctl017_motion_phase_t phase;
    ctl017_motion_phase_t after_stop;  /* phase after standstill (homing back-off -> down) */
    bool abnormal;            /* STOPPING with INH low (fault, loss) instead of braking */
    bool arrival;             /* STOPPING because the target was reached */
    bool homing_ref_pending;  /* reference requested at the lower switch edge */
    uint8_t target;           /* CTL017_STOP_NONE if none */
    int8_t dir;
    uint16_t set_duty;
    uint32_t accepted_gen;    /* permit generation the active command runs under */
    uint64_t phase_start;
    uint64_t last_keepalive;
    uint32_t travel_limit_ms;
    uint16_t faults;          /* F03, F04, F07, F08 latched here */
    bool homed;
    bool standstill;          /* standstill confirmed: a Hall edge now is unexpected */
    bool hall_seen;
    int32_t last_hall;
    uint64_t last_hall_change;
    int32_t phase_hall0;
    int32_t wrong_counts;
    uint64_t win_start;
    int32_t win_hall0;
    uint64_t oc_since;
    bool oc_active;
    bool prev_lower;
    bool upper_at_start;
    bool upper_released;
    int32_t upper_release_hall;
    uint16_t mon_faults0;     /* monitor faults latched when the command was accepted */
    int32_t lower_edge_hall;
    bool lower_released;      /* back-off: the lower switch opened */
    int32_t best_hall;        /* furthest Hall count reached in the commanded direction */
    /* output stage: neutral before reversal, ramp */
    int8_t last_dir_out;      /* last non-zero direction driven */
    bool out_off;             /* INH low on both half-bridges */
    bool applied_enable;      /* last step's output had INH high (drive or brake) */
    uint64_t off_since;
    uint64_t run_start;
    bool driving_out;
    uint8_t async_result;     /* last asynchronous result (diagnostic) */
    bool async_pending;       /* async_result not yet reported (one-shot event) */
    bool pending_invalidate, pending_f02, pending_ref;
    int32_t ref_pos_um;
    /* operating-duty supervisor */
    uint32_t bucket_ms[CTL017_DUTY_BUCKETS];
    uint8_t bucket_idx;
    uint64_t bucket_start;
    bool duty_primed;         /* full-budget cooldown charged after the reset */
    bool duty_drove;          /* the last applied output was driving */
    uint64_t duty_last_ms;    /* time of the last on-time charge */
    bool deploy;              /* deploy profile (kept across reset) */
    /* diagnostics */
    uint32_t hall_at_rest_events, stops_on_permit_loss, stops_on_supervision;
} ctl017_motion_core_t;

/* The ops table bound to one core instance. */
ctl017_motion_ops_t ctl017_motion_core_ops(ctl017_motion_core_t *c);

/* Deploy profile (review item 8): duty supervision on and below 100 %.
 * Set once by the board before the first step; survives core resets. */
void ctl017_motion_core_set_deploy(ctl017_motion_core_t *c, bool deploy);

/* Configuration check with the deploy-profile rules. */
ctl017_motion_cfg_t ctl017_motion_config_check_profile(const ctl017_lift_params_t *p, uint16_t rpdo1_deadline_ms,
                                                       bool deploy);

/* Deploy configuration check (docs/safety/lift-motion.md section 6). */
ctl017_motion_cfg_t ctl017_motion_config_check(const ctl017_lift_params_t *p, uint16_t rpdo1_deadline_ms);
/* Range check of set motion parameters for the SDO validator (0 = not set
 * is accepted). */
bool ctl017_motion_params_valid(const ctl017_lift_params_t *p);
/* SDO validator for the lane H build: monitor checks plus the motion
 * range checks. Register with ctl017_app_set_params_validator(). */
bool ctl017_motion_node_params_valid(void *ctx, const ctl017_lift_params_t *p);
/* On-time within the current rolling window (ms). */
uint32_t ctl017_motion_duty_on_ms(const ctl017_motion_core_t *c);

#ifdef __cplusplus
}
#endif

#endif /* CTL017_LIFT_MOTION_CORE_H */
