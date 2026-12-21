/* SPDX-License-Identifier: MIT */
#include "oamr/lift_node.h"

#include <string.h>

#define COB_NMT 0x000u
#define COB_TPDO1 0x180u
#define COB_RPDO1 0x200u
#define COB_TPDO2 0x280u
#define COB_RPDO3 0x400u
#define COB_HEARTBEAT 0x700u

void lift_node_init(lift_node_t *n, const lift_node_config_t *cfg, lift_core_t *core, uint32_t now_ms)
{
    (void)memset(n, 0, sizeof(*n));
    n->cfg = *cfg;
    n->core = core;
    lift_permit_rx_init(&n->permit, cfg->permit_timeout_ms);
    n->nmt = LIFT_NMT_PRE_OPERATIONAL;
    n->bootup_pending = true;
    n->next_hb_ms = now_ms;
}

static void nmt_transition(lift_node_t *n, uint8_t state)
{
    n->nmt = state;
    lift_permit_rx_reset(&n->permit);
}

static void rx_nmt(lift_node_t *n, const lift_frame_t *f)
{
    if (f->dlc != 2u || (f->data[1] != 0u && f->data[1] != n->cfg.node_id)) {
        return;
    }
    switch (f->data[0]) {
    case 0x01u:
        nmt_transition(n, LIFT_NMT_OPERATIONAL);
        break;
    case 0x02u:
        nmt_transition(n, LIFT_NMT_STOPPED);
        break;
    case 0x80u:
        nmt_transition(n, LIFT_NMT_PRE_OPERATIONAL);
        break;
    case 0x81u:
        nmt_transition(n, LIFT_NMT_PRE_OPERATIONAL);
        n->reset_requested = true;
        break;
    case 0x82u:
        nmt_transition(n, LIFT_NMT_PRE_OPERATIONAL);
        n->bootup_pending = true;
        break;
    default:
        break;
    }
}

static void rx_command(lift_node_t *n, const lift_frame_t *f, uint32_t now_ms)
{
    lift_cmd_t cmd;
    lift_link_view_t link;

    if (n->nmt != LIFT_NMT_OPERATIONAL || f->dlc != 3u) {
        return;
    }
    cmd.seq = f->data[0];
    cmd.op = f->data[1];
    cmd.stop_id = f->data[2];
    if (!n->cmd_seen) {
        cmd.kind = LIFT_CMD_BASELINE;
    } else if (cmd.seq != n->cmd[0]) {
        cmd.kind = LIFT_CMD_NEW;
    } else if (memcmp(n->cmd, f->data, 3u) == 0) {
        cmd.kind = LIFT_CMD_REPEAT;
    } else {
        cmd.kind = LIFT_CMD_CONFLICT;
    }
    if (cmd.kind != LIFT_CMD_CONFLICT) {
        (void)memcpy(n->cmd, f->data, 3u);
        n->cmd_seen = true;
    }
    link = lift_node_link(n, now_ms);
    lift_core_step(n->core, now_ms, &link, &cmd);
}

void lift_node_rx(lift_node_t *n, const lift_frame_t *f, uint32_t now_ms, bool clock_ok)
{
    n->clock_ok = clock_ok;
    if (f->id == COB_NMT) {
        rx_nmt(n, f);
    } else if (f->id == COB_HEARTBEAT + n->cfg.master_id) {
        if (f->dlc == 1u) {
            if (f->data[0] == LIFT_NMT_BOOTUP) {
                lift_permit_rx_reset(&n->permit);
            }
            n->hb_seen = true;
            n->hb_state = f->data[0];
            n->hb_rx_ms = now_ms;
        }
    } else if (f->id == COB_RPDO3 + n->cfg.node_id) {
        if (n->nmt == LIFT_NMT_OPERATIONAL) {
            lift_permit_rx_frame(&n->permit, f->data, f->dlc, now_ms);
        }
    } else if (f->id == COB_RPDO1 + n->cfg.node_id) {
        rx_command(n, f, now_ms);
    }
}

static bool link_ok(const lift_node_t *n, uint32_t now_ms)
{
    return n->nmt == LIFT_NMT_OPERATIONAL && n->hb_seen && n->hb_state == LIFT_NMT_OPERATIONAL &&
           now_ms - n->hb_rx_ms < n->cfg.hb_timeout_ms;
}

lift_link_view_t lift_node_link(lift_node_t *n, uint32_t now_ms)
{
    lift_link_view_t v;

    lift_permit_rx_expire(&n->permit, now_ms);
    v.clock_ok = n->clock_ok;
    v.link_ok = link_ok(n, now_ms);
    v.permit_valid = n->permit.valid;
    v.permit_generation = n->permit.generation;
    return v;
}

void lift_node_step(lift_node_t *n, uint32_t now_ms, bool clock_ok)
{
    lift_link_view_t link;

    n->clock_ok = clock_ok;
    link = lift_node_link(n, now_ms);
    lift_core_step(n->core, now_ms, &link, NULL);
}

bool lift_node_reset_requested(const lift_node_t *n)
{
    return n->reset_requested;
}

static void put16(uint8_t *p, uint32_t v)
{
    const uint16_t s = v > 0xFFFFu ? 0xFFFFu : (uint16_t)v;

    p[0] = (uint8_t)(s & 0xFFu);
    p[1] = (uint8_t)(s >> 8);
}

static void status_bytes(const lift_node_t *n, const lift_status_t *s, uint32_t now_ms, uint8_t out[7])
{
    uint32_t pos = 0xFFFFu;
    uint8_t flags;
    if (s->homed) {
        pos = s->position_um <= 0 ? 0u : (uint32_t)s->position_um / 100u;
        pos = pos > 0xFFFEu ? 0xFFFEu : pos;
    }
    flags = (uint8_t)((s->homed ? 0x01u : 0u) | (s->at_stop ? 0x02u : 0u) | (s->moving ? 0x04u : 0u) |
                      (n->permit.valid ? 0x08u : 0u) | (link_ok(n, now_ms) ? 0x10u : 0u) | (s->faults != 0u ? 0x20u : 0u) |
                      (s->motor_power ? 0x40u : 0u) | (s->homed ? 0u : 0x80u));
    out[0] = (uint8_t)s->state;
    out[1] = flags;
    put16(&out[2], pos);
    out[4] = s->stop_id;
    out[5] = s->last_seq;
    out[6] = s->cmd_result;
}

static void frame(lift_frame_t *f, uint16_t id, uint8_t dlc)
{
    (void)memset(f, 0, sizeof(*f));
    f->id = id;
    f->dlc = dlc;
}

void lift_node_tx(lift_node_t *n, uint32_t now_ms, lift_send_fn send, void *ctx)
{
    lift_frame_t f;
    lift_status_t s;
    uint8_t bytes[7];
    bool changed;

    if (n->bootup_pending) {
        frame(&f, (uint16_t)(COB_HEARTBEAT + n->cfg.node_id), 1u);
        f.data[0] = LIFT_NMT_BOOTUP;
        if (send(ctx, &f, true)) {
            n->bootup_pending = false;
            n->next_hb_ms = now_ms + n->cfg.hb_period_ms;
        }
        return;
    }
    if ((int32_t)(now_ms - n->next_hb_ms) >= 0) {
        frame(&f, (uint16_t)(COB_HEARTBEAT + n->cfg.node_id), 1u);
        f.data[0] = n->nmt;
        if (send(ctx, &f, true)) {
            n->next_hb_ms = now_ms + n->cfg.hb_period_ms;
        }
    }
    if (n->nmt != LIFT_NMT_OPERATIONAL) {
        n->status_sent = false;
        return;
    }
    lift_core_status(n->core, &s);
    status_bytes(n, &s, now_ms, bytes);
    changed = memcmp(bytes, n->last_status, sizeof(bytes)) != 0;
    if (n->status_sent && now_ms - n->last_status_ms < n->cfg.status_period_ms &&
        !(changed && now_ms - n->last_status_ms >= n->cfg.status_inhibit_ms)) {
        return;
    }
    frame(&f, (uint16_t)(COB_TPDO1 + n->cfg.node_id), 8u);
    (void)memcpy(f.data, bytes, sizeof(bytes));
    f.data[7] = n->status_counter;
    if (!send(ctx, &f, false)) {
        return;
    }
    n->status_counter++;
    n->status_sent = true;
    n->last_status_ms = now_ms;
    (void)memcpy(n->last_status, bytes, sizeof(bytes));

    frame(&f, (uint16_t)(COB_TPDO2 + n->cfg.node_id), 8u);
    put16(&f.data[0], s.faults);
    put16(&f.data[2], s.current_ma);
    f.data[4] = (uint8_t)(n->permit.generation & 0xFFu);
    f.data[5] = n->permit.reason;
    f.data[6] = (uint8_t)((s.drive_fault_live ? 0x01u : 0u) | (n->clock_ok ? 0x02u : 0u) | (s.duty_allows_start ? 0x04u : 0u));
    f.data[7] = n->cfg.reset_cause;
    (void)send(ctx, &f, false);
}
