/* SPDX-License-Identifier: MIT */
#include "oamr/lift_permit_rx.h"

void lift_permit_rx_init(lift_permit_rx_t *p, uint32_t timeout_ms)
{
    p->timeout_ms = timeout_ms;
    p->valid = false;
    p->session = false;
    p->boot = 0u;
    p->seq = 0u;
    p->reason = 0u;
    p->grant_ms = 0u;
    p->generation = 0u;
}

void lift_permit_rx_reset(lift_permit_rx_t *p)
{
    p->valid = false;
    p->session = false;
}

void lift_permit_rx_expire(lift_permit_rx_t *p, uint32_t now_ms)
{
    if (p->valid && now_ms - p->grant_ms >= p->timeout_ms) {
        p->valid = false;
    }
}

void lift_permit_rx_frame(lift_permit_rx_t *p, const uint8_t *data, uint8_t dlc, uint32_t now_ms)
{
    uint16_t boot;
    uint16_t seq;
    uint16_t step;

    lift_permit_rx_expire(p, now_ms);
    if (dlc != LIFT_PERMIT_LEN) {
        p->valid = false;
        return;
    }
    boot = (uint16_t)(data[1] | (data[2] << 8));
    seq = (uint16_t)(data[3] | (data[4] << 8));
    p->reason = data[5];
    if (!p->session || boot != p->boot) {
        p->valid = false;
        p->session = true;
        p->boot = boot;
        p->seq = seq;
        return;
    }
    step = (uint16_t)(seq - p->seq);
    if (step == 0u) {
        if (data[0] != 1u) {
            p->valid = false;
        }
        return;
    }
    p->seq = seq;
    if (step >= 0x8000u || data[0] != 1u || p->timeout_ms == 0u) {
        p->valid = false;
        return;
    }
    if (!p->valid) {
        p->valid = true;
        p->generation++;
    }
    p->grant_ms = now_ms;
}
