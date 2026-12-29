/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_SUPPLY_H
#define OAMR_LIFT_SUPPLY_H

/*
 * Lift motor supply and current interface (first implementation: ifx007t sense).
 *   vs        the switched driver supply, measured after the contactors
 *   current   the motor current
 *   drive_fault  the driver reports a fault now (live). The core latches it.
 */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool vs_valid;
    uint32_t vs_mv;
    bool current_valid;
    uint32_t current_ma;
    bool drive_fault;
} lift_supply_sample_t;

typedef struct {
    /* Sample supply and current now. */
    void (*read)(void *ctx, lift_supply_sample_t *out);
} lift_supply_ops_t;

typedef struct {
    const lift_supply_ops_t *ops;
    void *ctx;
} lift_supply_t;

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_SUPPLY_H */
