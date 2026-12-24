/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_NODE_H
#define OAMR_LIFT_NODE_H

/*
 * CTL-017 CAN node (CAN3, classic CAN 500 kbit/s, the CANopen subset the base controller uses).
 * Portable C11, no HAL. Node 0x10, NMT master and heartbeat producer: the base controller (0x01).
 *
 *   rx 0x000  NMT, 2 bytes [cs, node]: 0x01 start, 0x02 stop, 0x80 pre-operational, 0x81 reset node,
 *             0x82 reset communication; node 0 or 0x10. A change of state withdraws the permit; a
 *             repeated START in OPERATIONAL changes nothing. Both resets withdraw it and restart the
 *             heartbeat consumer.
 *   rx 0x701  base controller heartbeat, 1 byte. Fresh = state 0x05 received within hb_timeout_ms.
 *             A heartbeat that arrives after the deadline, or a non-operational state, is a link loss
 *             that the next core step sees even if a good heartbeat follows in the same pass.
 *             A boot-up (0x00) also withdraws the permit and forgets its session.
 *   rx 0x410  lift permit (lift_permit_rx.h). OPERATIONAL only.
 *   rx 0x210  LiftCommand, 3 bytes [seq, op, stop_id], OPERATIONAL only, to the core as received
 *             (the core tells new, repeated, accepted and baseline frames apart).
 *   tx 0x710  heartbeat: boot-up 0x00 once, then the NMT state every hb_period_ms.
 *   tx 0x190  TPDO1 LiftStatus (v1 layout), 8 bytes, OPERATIONAL, on change (at most every
 *             status_inhibit_ms) and every status_period_ms:
 *               0 state, 1 flags, 2-3 position 0.1 mm (0xFFFF unhomed), 4 stop id (0xFF none),
 *               5 last seq, 6 cmd_result, 7 counter.
 *               flags: 0 position valid, 1 at stop, 2 moving, 3-4 end switches (none: always 0),
 *                      5 fault latched, 6 motor power, 7 recovery required (unhomed)
 *   tx 0x290  TPDO2 LiftDiag, layout version 2 (not the v1 LiftStatus2), 8 bytes, after every
 *             TPDO1; if no transmit slot is free it takes the next free slot, before any new TPDO1:
 *               0 layout version (2), 1 latched faults, 2-3 current mA, 4 permit generation (low
 *               byte), 5 last permit reason, 6 live: 0 drive fault, 1 clock ok, 2 duty budget left,
 *               3 permit valid, 4 link ok; 7 reset cause (board)
 *
 * The link view handed to the core: link_ok = OPERATIONAL, the heartbeat fresh, and no link loss
 * reported since the last core step (heartbeat deadline, bus-off or receive overrun).
 */
#include "oamr/lift_core.h"
#include "oamr/lift_permit_rx.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LIFT_NMT_BOOTUP 0x00u
#define LIFT_NMT_STOPPED 0x04u
#define LIFT_NMT_OPERATIONAL 0x05u
#define LIFT_NMT_PRE_OPERATIONAL 0x7Fu
#define LIFT_DIAG_LAYOUT 2u

typedef struct {
    uint16_t id;
    uint8_t dlc;
    uint8_t data[8];
} lift_frame_t;

/* Queue a frame; priority frames (heartbeat) may use the last transmit slot. false = not queued. */
typedef bool (*lift_send_fn)(void *ctx, const lift_frame_t *frame, bool priority);

typedef struct {
    uint8_t node_id;
    uint8_t master_id;
    uint32_t permit_timeout_ms;
    uint32_t hb_period_ms;
    uint32_t hb_timeout_ms;
    uint32_t status_period_ms;
    uint32_t status_inhibit_ms;
    uint8_t reset_cause;
} lift_node_config_t;

typedef struct {
    lift_node_config_t cfg;
    lift_core_t *core;
    lift_permit_rx_t permit;
    uint8_t nmt;
    bool bootup_pending;
    bool reset_requested;
    bool hb_seen;
    uint8_t hb_state;
    uint32_t hb_rx_ms;
    bool link_lost;
    bool bus_lost; /* after the core has seen it: the old heartbeat and grant are retired */
    uint32_t next_hb_ms;
    uint32_t last_status_ms;
    bool status_sent;
    uint8_t status_counter;
    uint8_t last_status[7];
    bool tpdo2_pending;
    bool clock_ok;
} lift_node_t;

void lift_node_init(lift_node_t *n, const lift_node_config_t *cfg, lift_core_t *core);

/* Every received frame, in the order received. A command frame steps the core at once. */
void lift_node_rx(lift_node_t *n, const lift_frame_t *f, uint32_t now_ms, bool clock_ok);

/* Once per loop pass after the received frames: steps the core without a command. */
void lift_node_step(lift_node_t *n, uint32_t now_ms, bool clock_ok);

/* Once per loop pass: heartbeat and status frames. */
void lift_node_tx(lift_node_t *n, uint32_t now_ms, lift_send_fn send, void *ctx);

/* The link view at now_ms (expires the permit first). */
lift_link_view_t lift_node_link(lift_node_t *n, uint32_t now_ms);

/* The board lost frames or the bus (bus-off, receive overrun): a link loss for the next step; then
 * the old heartbeat and grant are retired, so motion needs a fresh heartbeat and a fresh grant. */
void lift_node_link_lost(lift_node_t *n);

/* NMT reset node was received: the board drives OFF and resets. */
bool lift_node_reset_requested(const lift_node_t *n);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_NODE_H */
