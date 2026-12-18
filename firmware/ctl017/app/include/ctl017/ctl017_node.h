/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * CTL-017 lift node: ties the CANopen application layer, the lift monitor,
 * the auxiliary outputs and the motion slot together. Portable, no HAL.
 *
 * Per 1 ms tick the board port calls
 *     ctl017_node_rx() for every received frame, then
 *     ctl017_node_step() with the sampled board inputs,
 * and applies ctl017_node_drive() and ctl017_node_aux() to the pins.
 *
 * The node owns the command rules that do not depend on motion: the seq
 * rules (new command, keep-alive, conflict 10), unknown op 9, invalid
 * stop_id 1 and CLEAR_FAULT. Everything else goes to the motion module
 * (ctl017/lift_motion.h).
 */
#ifndef CTL017_NODE_H
#define CTL017_NODE_H

#include <stdbool.h>
#include <stdint.h>

#include "ctl017/aux_outputs.h"
#include "ctl017/ctl017_app.h"
#include "ctl017/lift_monitor.h"
#include "ctl017/lift_motion.h"
#include "ctl017/mono_clock.h"
#include "ctl017/permit_transport.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    ctl017_app_t app;
    ctl017_monitor_t mon;
    ctl017_aux_outputs_t aux;
    ctl017_motion_ops_t motion;
    ctl017_motion_out_t mout;
    ctl017_app_result_t init_result;
    uint8_t counter_bits;
    bool have_cmd;            /* a command was processed since start-up */
    uint8_t last_seq;
    uint8_t last_op;
    uint8_t last_stop_id;
    uint8_t cmd_result;
    /* Review item 5: the accepted command (MOVE, HOME or STOP with result
     * 0), kept apart from the last received one. Only frames identical to
     * the accepted command refresh the keep-alive; the previous accepted
     * command is kept too so a late repeat of it is never a new request. */
    bool run_valid;
    uint8_t run_seq, run_op, run_stop_id;
    bool prev_run_valid;
    uint8_t prev_run_seq, prev_run_op, prev_run_stop_id;
    uint32_t seen_cmd_rx;     /* rx_count of the last lift command handled */
    uint32_t seen_epoch;
    bool bus_off;
    uint32_t bus_off_events;
    uint32_t seq_conflicts;
    uint32_t now_ms;
    ctl017_clock_t clock;     /* the one monotonic clock (lane H) */
    ctl017_permit_transport_t permit;
    uint8_t last_nmt_state;
    uint32_t last_nmt_epoch;
    bool loop_overrun;        /* reported by the board port for the next step */
    bool driver_fault;        /* review item 10: PWM/bridge driver init failed (sticky) */
    bool clock_back_latched;  /* the clock went backwards since the last step (rx or step) */
    ctl017_lift_status_t status;
} ctl017_node_t;

/* Starts the node. motion may be NULL (ctl017_motion_none). The monitor
 * parameters are volatile and start unset (TODO(Evans) values). */
ctl017_app_result_t ctl017_node_init(ctl017_node_t *n, const ctl017_app_config_t *cfg, ctl017_send_fn send,
                                     void *send_ctx, const ctl017_motion_ops_t *motion, uint8_t counter_bits,
                                     uint32_t now_ms);
void ctl017_node_rx(ctl017_node_t *n, const co_frame_t *f, uint32_t now_ms);
/* bus_off: the board reports the controller in bus-off or recovering. */
void ctl017_node_step(ctl017_node_t *n, const ctl017_board_inputs_t *in, bool bus_off, uint32_t now_ms);

const ctl017_drive_req_t *ctl017_node_drive(const ctl017_node_t *n);
const ctl017_aux_out_t *ctl017_node_aux(const ctl017_node_t *n);
const ctl017_lift_status_t *ctl017_node_status(const ctl017_node_t *n);
const ctl017_monitor_view_t *ctl017_node_monitor(const ctl017_node_t *n);
/* The board port reports that the previous 1 ms step overran its budget
 * (lane H: the motion core stops and latches F07). */
void ctl017_node_report_overrun(ctl017_node_t *n);
/* Review item 10: the bridge driver could not be set up (PWM init failed).
 * Sticky until reset: motion commands are refused with 13 and 0x2104:08
 * reports CTL017_CFG_DRIVER. */
void ctl017_node_report_driver_fault(ctl017_node_t *n);
/* Heartbeat consumer of the base controller ACTIVE and no bus-off. */
bool ctl017_node_link_ok(const ctl017_node_t *n);
/* Parameter validator used for 0x2100, 0x2101 and 0x2102. */
bool ctl017_node_params_valid(void *ctx, const ctl017_lift_params_t *p);

#ifdef __cplusplus
}
#endif

#endif /* CTL017_NODE_H */
