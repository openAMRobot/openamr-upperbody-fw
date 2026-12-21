/* SPDX-License-Identifier: MIT */
#ifndef OAMR_HALL2_H
#define OAMR_HALL2_H

/*
 * Two Hall sensors at 90 degrees as the lift position sensor. The board counts the quadrature
 * edges in a hardware timer (encoder mode) and hands in the raw counter; this module extends it
 * to a signed 32-bit count. The counter must be read at least once per max_step edges; a larger
 * step between two reads is not trusted (valid false for that sample).
 */
#include "oamr/lift_position.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t (*read_counter)(void *ctx); /* the 16-bit timer counter */
    bool (*supply_ok)(void *ctx);        /* the Hall supply is good */
    void *ctx;
    int8_t up_sign;    /* +1 or -1: counter direction when the lift moves up */
    uint16_t max_step; /* largest plausible step between two reads, below 32768 */
} hall2_config_t;

typedef struct {
    hall2_config_t cfg;
    bool started;
    uint16_t last;
    int32_t count;
} hall2_t;

void hall2_init(hall2_t *h, const hall2_config_t *cfg);
extern const lift_position_ops_t hall2_ops;

#ifdef __cplusplus
}
#endif

#endif /* OAMR_HALL2_H */
