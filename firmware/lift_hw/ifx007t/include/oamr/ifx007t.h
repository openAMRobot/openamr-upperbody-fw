/* SPDX-License-Identifier: MIT */
#ifndef OAMR_IFX007T_H
#define OAMR_IFX007T_H

/*
 * Infineon IFX007T motor shield as the lift motor and supply sense.
 *
 * Motor: the DC motor is between half-bridge U (M1, connector pin 1) and V (M2, pin 8); W is unused
 * and always off. UP makes M1 positive (measured 19 Dec). IN high = high side on, IN low = low side
 * on, only while INH is high; INH low = half-bridge off.
 *
 *   cmd    INH U V W   IN U V W
 *   OFF      0 0 0       0 0 0
 *   UP       1 1 0       1 0 0
 *   DOWN     1 1 0       0 1 0
 *   BRAKE    1 1 0       0 0 0
 *
 * A change is written as: every INH low, then the new IN levels, then the new INH levels, so that
 * no IN changes while its half-bridge is enabled. An unchanged command writes nothing.
 *
 * Sense: VS through the shield divider, motor current from the IS pin (current-sense ratio k_ILIS
 * into the effective IS resistor). An IS level at or above is_fault_mv is the driver's fault
 * signal (or a saturated reading): drive_fault.
 */
#include "oamr/lift_motor.h"
#include "oamr/lift_supply.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool inh_u, inh_v, inh_w;
    bool in_u, in_v, in_w;
} ifx007t_pins_t;

/* The truth table above; an unknown command is OFF. */
ifx007t_pins_t ifx007t_pins(lift_motor_cmd_t cmd);

typedef struct {
    void (*write_inh)(void *ctx, bool u, bool v, bool w);
    void (*write_in)(void *ctx, bool u, bool v, bool w);
    void *ctx;
} ifx007t_port_t;

typedef struct {
    ifx007t_port_t port;
    lift_motor_cmd_t last;
    bool written;
} ifx007t_motor_t;

void ifx007t_motor_init(ifx007t_motor_t *m, const ifx007t_port_t *port);
extern const lift_motor_ops_t ifx007t_motor_ops;

typedef struct {
    /* Raw ADC codes of VS and IS; false if the conversion failed. */
    bool (*read_raw)(void *ctx, uint16_t *vs_raw, uint16_t *is_raw);
    void *ctx;
    uint32_t adc_ref_mv;   /* ADC reference */
    uint16_t adc_max;      /* full-scale code */
    uint32_t vs_ratio_ppm; /* VS divider output / input */
    uint32_t is_ohm;       /* effective IS resistor */
    uint32_t k_ilis;       /* load current / IS current */
    uint32_t is_fault_mv;  /* IS at or above this is a driver fault */
} ifx007t_sense_config_t;

typedef struct {
    ifx007t_sense_config_t cfg;
} ifx007t_sense_t;

void ifx007t_sense_init(ifx007t_sense_t *s, const ifx007t_sense_config_t *cfg);
extern const lift_supply_ops_t ifx007t_sense_ops;

#ifdef __cplusplus
}
#endif

#endif /* OAMR_IFX007T_H */
