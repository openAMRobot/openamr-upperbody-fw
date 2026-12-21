/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_CONFIG_H
#define OAMR_LIFT_CONFIG_H

/*
 * Lift configuration. Values are measured or taken from the data sheet and live in the board's
 * configuration file (boards/.../Config/oamr_lift_config.h), not in code. The configuration is
 * fixed at build time; there is no runtime write path.
 *
 * Positions are in micrometres above the lower internal cut-off (home = 0).
 */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LIFT_STOP_COUNT 3u

typedef struct {
    /* geometry */
    uint32_t stroke_um;                 /* usable stroke between the two cut-offs */
    uint32_t end_margin_um;             /* kept free at each end */
    uint32_t nm_per_count;              /* travel per Hall count */
    uint32_t stop_um[LIFT_STOP_COUNT];  /* the named heights, increasing */
    uint32_t stop_tol_um;               /* "at a stop" tolerance */
    uint32_t brake_lead_um;             /* braking starts this far before the target */
    uint32_t backoff_um;                /* homing: verified travel up from the cut-off */
    /* supervision */
    uint32_t vs_min_mv;                 /* switched driver supply present */
    uint32_t speed_min_um_s;            /* slowest expected speed, for the travel timeouts */
    uint32_t timeout_margin_ms;         /* added to every travel timeout */
    uint32_t standstill_ms;             /* no Hall edge for this long = standing still */
    uint32_t stop_timeout_ms;           /* standstill must follow a drive-off within this */
    uint32_t keepalive_ms;              /* an active run needs a command repeat within this */
    uint32_t wrong_dir_counts;          /* travel against the drive direction that is a Hall fault */
    /* motor duty (energized time, braking included) */
    uint32_t duty_on_max_ms;            /* energized time allowed per cycle */
    uint32_t duty_off_min_ms;           /* rest after the last energized time that starts a new cycle */
} lift_config_t;

/*
 * true when the configuration is usable:
 *   - every stop lies within [end_margin_um, stroke_um - end_margin_um], strictly increasing;
 *   - non-zero scale, tolerance, back-off, speed and times; stop_timeout_ms > standstill_ms;
 *   - the duty is at most 10 % (off >= 9 x on), the S3 rating of the column.
 */
bool lift_config_valid(const lift_config_t *cfg);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_CONFIG_H */
