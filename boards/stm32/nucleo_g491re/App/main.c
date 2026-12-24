/* SPDX-License-Identifier: MIT */
/*
 * CTL-017 lift controller on NUCLEO-G491RE or NUCLEO-G474RE (one image each, CTL017_BOARD).
 *
 * Loop, once per millisecond:
 *   time (platform-fw tick_clock: TIM2 1 MHz against the SysTick ms) -> CAN service (a lost frame
 *   or bus-off is reported to the node first) -> received frames to the node in order (a command
 *   steps the core at once) -> one core step -> status frames -> watchdog refresh only on measured
 *   clock progress. Core and node take all time from the tick clock; their first step is the origin.
 * The bridge inputs are low from SystemInit on (board_early.c) and change only through the core.
 */
#include "board.h"
#include "board_pins.h"

#include "oamr/hall2.h"
#include "oamr/ifx007t.h"
#include "oamr/internal_cutoff.h"
#include "oamr/lift_core.h"
#include "oamr/lift_node.h"
#include "oamr/tick_clock.h"
#include "oamr_lift_config.h"

#include <stddef.h>

#if !defined(OAMR_LIFT_END_STOP_INTERNAL_CUTOFF)
#error "OAMR_LIFT_END_STOP: internal_cutoff is the only end stop implemented"
#endif

#define RX_PER_PASS 3u /* the depth of RX FIFO 0 */

static board_can_t can;
static ifx007t_motor_t motor;
static ifx007t_sense_t sense;
static hall2_t hall;
static internal_cutoff_t cutoff;
static lift_core_t core;
static lift_node_t node;
static oamr_tick_clock_t clock;

static void halt_safe(void)
{
    board_bridge_off();
    for (;;) {
    }
}

int main(void)
{
    const uint8_t reset_cause = board_reset_cause();
    const ifx007t_port_t port = {board_bridge_write_inh, board_bridge_write_in, NULL};
    const ifx007t_sense_config_t sense_cfg = {board_adc_read, NULL, OAMR_LIFT_ADC_REF_MV, OAMR_LIFT_ADC_MAX,
                                              OAMR_LIFT_VS_RATIO_PPM, OAMR_LIFT_IS_OHM, OAMR_LIFT_K_ILIS,
                                              OAMR_LIFT_IS_FAULT_MV};
    const hall2_config_t hall_cfg = {board_hall_counter, board_hall_supply_ok, NULL, OAMR_LIFT_HALL_UP_SIGN,
                                     OAMR_LIFT_HALL_MAX_STEP};
    lift_node_config_t node_cfg = oamr_lift_node_config;
    lift_hw_t hw;
    lift_frame_t f;

    node_cfg.reset_cause = reset_cause;
    if (!board_clock_init()) {
        halt_safe();
    }
    board_hall_init();
    if (!board_adc_init() || !board_can_init(&can, &node_cfg) || !internal_cutoff_init(&cutoff, &oamr_lift_cutoff_config) ||
        !oamr_tick_clock_init_service(&clock, 32u, 1000000u, 2u)) {
        halt_safe();
    }
    ifx007t_motor_init(&motor, &port);
    ifx007t_sense_init(&sense, &sense_cfg);
    hall2_init(&hall, &hall_cfg);
    hw.motor.ops = &ifx007t_motor_ops;
    hw.motor.ctx = &motor;
    hw.position.ops = &hall2_ops;
    hw.position.ctx = &hall;
    hw.supply.ops = &ifx007t_sense_ops;
    hw.supply.ctx = &sense;
    hw.end_stop.ops = &internal_cutoff_ops;
    hw.end_stop.ctx = &cutoff;
    lift_core_init(&core, &oamr_lift_config, &hw);
    lift_node_init(&node, &node_cfg, &core);
    board_iwdg_start();

    for (;;) {
        const uint32_t ms = board_ms();
        uint64_t now_us = 0u;
        oamr_tick_status_t st;
        bool clock_ok;
        uint32_t now_ms;
        uint32_t i;

        while (board_ms() == ms) {
        }
        st = oamr_tick_clock_update(&clock, board_us_counter(), board_ms(), &now_us);
        clock_ok = oamr_tick_clock_usable(&clock, st);
        now_ms = (uint32_t)(now_us / 1000u);

        if (board_can_service(&can, now_us)) {
            lift_node_link_lost(&node);
        }
        for (i = 0u; i < RX_PER_PASS && board_can_receive(&can, &f); ++i) {
            lift_node_rx(&node, &f, now_ms, clock_ok);
        }
        lift_node_step(&node, now_ms, clock_ok);
        lift_node_tx(&node, now_ms, board_can_send, &can);

        if (lift_node_reset_requested(&node)) {
            board_bridge_off();
            NVIC_SystemReset();
        }
        if (oamr_tick_clock_take_progress(&clock)) {
            board_iwdg_refresh();
        }
    }
}
