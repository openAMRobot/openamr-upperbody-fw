/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Lift permit transport. See ctl017/permit_transport.h and
 * docs/safety/lift-motion.md section 4.
 */
#include "ctl017/permit_transport.h"

#include <string.h>

#include "ctl017/mono_clock.h"

void ctl017_permit_transport_init(ctl017_permit_transport_t *t, uint16_t timeout_ms)
{
    memset(t, 0, sizeof(*t));
    t->timeout_ms = timeout_ms;
}

static void withdraw(ctl017_permit_transport_t *t)
{
    t->valid = false;
}

void ctl017_permit_transport_nmt(ctl017_permit_transport_t *t)
{
    /* The last permit belongs to the old state: forget it and the session
     * baseline, so a delayed frame of before the transition never grants. */
    withdraw(t);
    t->have_baseline = false;
    t->nmt_resets++;
}

void ctl017_permit_transport_frame(ctl017_permit_transport_t *t, const uint8_t *data, uint8_t dlc,
                                   bool operational, uint64_t now_ms)
{
    /* Review item 3: expire the old permit before this frame can refresh
     * it. A frame at exactly refreshed + timeout finds the permit already
     * stale; a grant that follows is a new generation, so a run accepted
     * under the old one stops (S3.5). */
    ctl017_permit_transport_step(t, now_ms, false);
    if (!operational) {
        return; /* PDO rule: only OPERATIONAL frames count */
    }
    t->frames++;
    if (dlc != CTL017_PERMIT_FRAME_LEN) {
        /* Shorter and longer frames alike: no permit. */
        t->len_rejects++;
        withdraw(t);
        return;
    }
    uint8_t flag = data[0];
    uint16_t boot = (uint16_t)(data[1] | (data[2] << 8));
    uint16_t seq = (uint16_t)(data[3] | (data[4] << 8));
    t->reason = data[5];

    if (t->have_boot && boot != t->boot) {
        /* Producer restarted: the new boot is not trusted until it steps
         * its own sequence forward. */
        t->boot_changes++;
        withdraw(t);
        t->have_baseline = false;
    }
    t->have_boot = true;
    t->boot = boot;

    if (!t->have_baseline) {
        t->have_baseline = true;
        t->last_seq = seq;
        if (flag != CTL017_PERMIT_FLAG_GRANTED) {
            t->flag_rejects++;
        }
        return; /* baseline only, never a grant */
    }
    uint16_t diff = (uint16_t)(seq - t->last_seq);
    if (diff == 0u) {
        t->repeats++;
        if (flag != CTL017_PERMIT_FLAG_GRANTED) {
            t->flag_rejects++;
            withdraw(t);
        }
        return; /* a repeat never refreshes */
    }
    t->last_seq = seq;
    if (diff >= 0x8000u) {
        t->backwards++;
        withdraw(t);
        return;
    }
    if (flag != CTL017_PERMIT_FLAG_GRANTED) {
        t->flag_rejects++;
        withdraw(t);
        return;
    }
    if (t->timeout_ms == 0u) {
        withdraw(t);
        return;
    }
    if (!t->valid) {
        t->generation++;
        t->valid = true;
    }
    t->refreshed_ms = now_ms;
}

void ctl017_permit_transport_step(ctl017_permit_transport_t *t, uint64_t now_ms, bool clock_backwards)
{
    if (!t->valid) {
        return;
    }
    if (clock_backwards || ctl017_expired(now_ms, t->refreshed_ms, t->timeout_ms)) {
        t->timeouts++;
        withdraw(t);
    }
}

ctl017_permit_view_t ctl017_permit_transport_view(const ctl017_permit_transport_t *t)
{
    ctl017_permit_view_t v;
    v.valid = t->valid;
    v.generation = t->generation;
    v.producer_boot = t->boot;
    v.reason = t->reason;
    return v;
}

#if defined(CTL017_LIFT_MOTION)
/* The transport decodes the 6-byte contract frame itself; the RPDO3
 * mapping of the build must be exactly that frame (Evans, 15 Dec 2026). */
_Static_assert(CTL017_PERMIT_FLAG_BITS == 8 && CTL017_PERMIT_BOOT_BITS == 16 && CTL017_PERMIT_SEQ_BITS == 16 &&
                   CTL017_PERMIT_REASON_BITS == 8,
               "lift motion needs the 6-byte permit frame: flag u8, boot u16, sequence u16, reason u8");
#endif
