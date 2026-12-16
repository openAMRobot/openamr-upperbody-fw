/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Host-only kinematic plant of the lift column for the vcan simulator
 * (lane H test hook). Derived from the plant model of upperbody-fw #15
 * (firmware/ctl017/sim/lift_plant.c at 1a68c50) and adapted to the current
 * board interface: it reads the IFX007T pin levels and fills
 * ctl017_board_inputs_t. Only inputs that exist on the schematic are
 * modelled (Hall counter, two end switches, IS current sense, motor-power
 * sense); there are no stop sensors. All numbers are TEST VALUES, not
 * hardware facts; nothing here is a claim about the real column.
 */
#ifndef CTL017_SIM_PLANT_H
#define CTL017_SIM_PLANT_H

#include <stdbool.h>
#include <stdint.h>

#include "ctl017/ctl017_node.h"
#include "ctl017/ifx007t_drive.h"

typedef struct {
    /* Model parameters (test values) */
    int64_t travel_nm;      /* lower end switch at 0, upper at travel_nm */
    int64_t under_nm;       /* mechanical end below the lower switch */
    int64_t over_nm;        /* mechanical end above the upper switch */
    int32_t speed_um_s;     /* at duty 1000 */
    int32_t um_per_count;   /* Hall resolution */
    uint16_t running_mv;    /* IS pin voltage while driving */
    /* State */
    int64_t pos_nm;
    bool driving;
    uint32_t drive_ms;      /* ms with the column actually moving */
    /* Fault injection */
    bool motor_power;       /* motor supply present */
    bool force_lower;       /* end switch input forced active */
    bool force_upper;
} sim_plant_t;

void sim_plant_init(sim_plant_t *p, int64_t start_pos_nm);

/* Advance by one 1 ms tick under the given pin levels. */
void sim_plant_step(sim_plant_t *p, const ctl017_ifx007t_pins_t *pins);

/* Fill the board inputs the port would sample (other fields untouched). */
void sim_plant_inputs(const sim_plant_t *p, ctl017_board_inputs_t *in);

#endif
