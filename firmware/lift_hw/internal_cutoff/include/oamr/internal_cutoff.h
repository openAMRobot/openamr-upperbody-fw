/* SPDX-License-Identifier: MIT */
#ifndef OAMR_INTERNAL_CUTOFF_H
#define OAMR_INTERNAL_CUTOFF_H

/*
 * End stop from the column's internal end switches. The switch opens the motor circuit: the Hall
 * edges stop and the current falls while the driver supply stays up. There is no switch signal.
 *
 * While driven:
 *   current >= jam_ma for jam_ms                           OVERCURRENT (jam)
 *   no Hall edge for silence_ms, and
 *     current <= cutoff_ma for the last silence_ms         REACHED (circuit open: the end switch)
 *     current between cutoff_ma and jam_ma                 STALL (current flows, nothing moves)
 *     current >= jam_ma                                    nothing yet: the jam time decides
 * conducted: a valid sample above cutoff_ma since start.
 *
 * The current must be sampled with the bridge continuously on (no PWM), so a low reading is not
 * an off-phase sample. A broken motor lead also reads as REACHED; the core tells the two apart by
 * the verified back-off (lift_core.h, homing).
 */
#include "oamr/lift_end_stop.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t silence_ms;
    uint32_t cutoff_ma;
    uint32_t jam_ma;
    uint32_t jam_ms;
} internal_cutoff_config_t;

typedef struct {
    internal_cutoff_config_t cfg;
    bool low;
    uint32_t low_since_ms;
    bool high;
    uint32_t high_since_ms;
    bool conducted;
} internal_cutoff_t;

/* false for an inconsistent configuration (zero times, cutoff_ma not below jam_ma). */
bool internal_cutoff_init(internal_cutoff_t *ic, const internal_cutoff_config_t *cfg);
extern const lift_end_stop_ops_t internal_cutoff_ops;

#ifdef __cplusplus
}
#endif

#endif /* OAMR_INTERNAL_CUTOFF_H */
