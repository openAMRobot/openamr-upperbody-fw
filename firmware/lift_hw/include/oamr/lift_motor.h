/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_MOTOR_H
#define OAMR_LIFT_MOTOR_H

/*
 * Lift motor interface. The core (firmware/lift_core) sees only this header for the motor; the
 * implementation is selected by the board (first implementation: ifx007t). OFF disables the
 * bridge (high impedance, motor coasts); BRAKE shorts the motor through both low sides.
 */

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LIFT_MOTOR_OFF = 0,
    LIFT_MOTOR_UP,
    LIFT_MOTOR_DOWN,
    LIFT_MOTOR_BRAKE
} lift_motor_cmd_t;

typedef struct {
    /* Set the bridge to cmd. Called every core step; an unchanged cmd changes no output. */
    void (*apply)(void *ctx, lift_motor_cmd_t cmd);
} lift_motor_ops_t;

typedef struct {
    const lift_motor_ops_t *ops;
    void *ctx;
} lift_motor_t;

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_MOTOR_H */
