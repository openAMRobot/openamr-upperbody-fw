/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 */
#include "ctl017/debounce.h"

void ctl017_debounce_init(ctl017_debounce_t *d, bool raw, uint32_t now_ms)
{
    d->raw = raw;
    d->out = false;
    d->settled = false;
    d->since_ms = now_ms;
    d->edges = 0;
}

bool ctl017_debounce_step(ctl017_debounce_t *d, bool raw, uint16_t debounce_ms, uint32_t now_ms)
{
    if (raw != d->raw) {
        d->raw = raw;
        d->since_ms = now_ms;
    }
    if (debounce_ms == 0u) {
        d->out = false;
        d->settled = false;
        return false;
    }
    if ((uint32_t)(now_ms - d->since_ms) < debounce_ms) {
        return false;
    }
    bool first = !d->settled;
    d->settled = true;
    if (d->out != d->raw) {
        d->out = d->raw;
        if (!first) {
            d->edges++;
            return true;
        }
        /* The first settled level is the initial state, not an edge. */
    }
    return false;
}
