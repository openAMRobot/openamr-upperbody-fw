/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_END_STOP_H
#define OAMR_LIFT_END_STOP_H

/*
 * Lift end-stop interface: decides, while the motor is driven, whether the end of travel has been
 * reached, from what the core measures. One variant per build profile (OAMR_LIFT_END_STOP):
 *   internal_cutoff  the column's own end switches open the motor circuit (implemented)
 *   ref_sensor       a separate reference sensor (reserved, not implemented)
 *
 * Verdicts:
 *   REACHED      the end of travel: the motor circuit is open (no Hall edges, no current)
 *   STALL        no Hall edges although normal current flows (Hall failure or a stall below the jam limit)
 *   OVERCURRENT  current above the jam limit for the jam time (jam)
 * conducted() tells whether the motor circuit carried current during this drive.
 */
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LIFT_END_NONE = 0,
    LIFT_END_REACHED,
    LIFT_END_STALL,
    LIFT_END_OVERCURRENT
} lift_end_verdict_t;

typedef struct {
    uint32_t now_ms;
    uint32_t silent_ms; /* since the last Hall edge or the start of this drive, whichever is later */
    bool current_valid;
    uint32_t current_ma;
} lift_end_stop_in_t;

typedef struct {
    /* A new drive starts: forget the previous one. */
    void (*start)(void *ctx, uint32_t now_ms);
    /* Every core step while the motor is driven. */
    lift_end_verdict_t (*update)(void *ctx, const lift_end_stop_in_t *in);
    /* A valid current sample above the open-circuit level was seen since start(). */
    bool (*conducted)(void *ctx);
} lift_end_stop_ops_t;

typedef struct {
    const lift_end_stop_ops_t *ops;
    void *ctx;
} lift_end_stop_t;

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_END_STOP_H */
