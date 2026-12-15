/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Time-based debouncer for one digital input (stop sensors, end switches,
 * spare inputs). The output follows the raw level only after it has been
 * stable for the debounce time. Until the first full debounce period has
 * passed the output is not settled and reads inactive.
 */
#ifndef CTL017_DEBOUNCE_H
#define CTL017_DEBOUNCE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool raw;          /* last raw sample */
    bool out;          /* debounced level */
    bool settled;      /* a full debounce period has passed since init */
    uint32_t since_ms; /* time the raw level last changed */
    uint32_t edges;    /* debounced level changes since init */
} ctl017_debounce_t;

void ctl017_debounce_init(ctl017_debounce_t *d, bool raw, uint32_t now_ms);
/* Feeds one sample. Returns true if the debounced level changed. A debounce
 * time of 0 means "not configured": the output stays inactive and unsettled. */
bool ctl017_debounce_step(ctl017_debounce_t *d, bool raw, uint16_t debounce_ms, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* CTL017_DEBOUNCE_H */
