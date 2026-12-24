/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_POSITION_H
#define OAMR_LIFT_POSITION_H

/*
 * Lift position sensor interface (first implementation: hall2). The count is signed, positive
 * upwards, and only meaningful while valid. valid is false while the sensor or its supply is not
 * healthy, or when the reading cannot be trusted (for example a counter jump).
 */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool valid;
    int32_t count;
} lift_position_sample_t;

typedef struct {
    /* Sample the sensor now. */
    void (*read)(void *ctx, lift_position_sample_t *out);
} lift_position_ops_t;

typedef struct {
    const lift_position_ops_t *ops;
    void *ctx;
} lift_position_t;

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_POSITION_H */
