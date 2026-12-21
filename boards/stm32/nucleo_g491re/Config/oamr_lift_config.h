/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_CONFIG_VALUES_H
#define OAMR_LIFT_CONFIG_VALUES_H

/*
 * CTL-017 on NUCLEO-G491RE with the IFX007T shield and the DOLD/B&S Hexalift V4 (HM240G FF24).
 * Every number is named with its source. "bench" = to be measured and set before powered motion;
 * the value here is a conservative placeholder.
 *
 * Sources:
 *   [M19] measurement of 19 Dec 2026: stroke 350 mm, pin 1 positive relative to pin 8 = up
 *   [DS]  B&S Hexalift data sheet SF00013EN-07: 0.2092 mm per Hall signal, 24 V, 7 A max, S3 10 %
 *   [D3]  lift decision D3: stop tolerance +/-2 mm; OD-2: 5 mm end margins
 *   [C15] permit contract, 15 Dec 2026: 200 ms; OD section 2 / D15: heartbeat 100 ms produced, 300 ms consumed
 *   [A20] Alex, solderless decision of 20 Dec 2026, section 3 (shield network)
 */
#include "oamr/ifx007t.h"
#include "oamr/internal_cutoff.h"
#include "oamr/lift_config.h"
#include "oamr/lift_node.h"

/* Named heights relative to the lower cut-off. L1000 / L1175 / L1350 do not fit the measured 350 mm
 * stroke with both 5 mm margins (340 mm between the outer stops at most); these three positions are
 * a PROPOSAL pending Evans's approval. */
#define OAMR_LIFT_STOP_L1000_UM 5000u
#define OAMR_LIFT_STOP_L1175_UM 175000u
#define OAMR_LIFT_STOP_L1350_UM 345000u

static const lift_config_t oamr_lift_config = {
    .stroke_um = 350000u,           /* [M19] */
    .end_margin_um = 5000u,         /* [D3] OD-2 */
    .nm_per_count = 209200u,        /* [DS] one count per Hall signal (encoder x4); bench: 1673 counts over the stroke */
    .stop_um = {OAMR_LIFT_STOP_L1000_UM, OAMR_LIFT_STOP_L1175_UM, OAMR_LIFT_STOP_L1350_UM},
    .stop_tol_um = 2000u,           /* [D3] */
    .brake_lead_um = 0u,            /* bench: braking distance */
    .backoff_um = 5000u,            /* the lower margin: homing ends near L1000 */
    .vs_min_mv = 20000u,            /* 24 V supply, motion below 20 V refused */
    .speed_min_um_s = 8000u,        /* bench: slowest speed at the lowest supply and full load */
    .timeout_margin_ms = 2000u,
    .standstill_ms = 200u,
    .stop_timeout_ms = 2000u,
    .keepalive_ms = 300u,           /* OD section 2: RPDO1 repeat every 100 ms, 300 ms deadline */
    .wrong_dir_counts = 5u,
    .duty_on_max_ms = 60000u,       /* [DS] S3 10 %: 60 s on */
    .duty_off_min_ms = 540000u,     /* [DS] 540 s off */
};

static const internal_cutoff_config_t oamr_lift_cutoff_config = {
    .silence_ms = 300u,  /* bench: longer than the motor start; at 8 mm/s a Hall edge comes every 26 ms */
    .cutoff_ma = 150u,   /* bench: current with the end switch open, from the IS offset */
    .jam_ma = 7000u,     /* [DS] 7 A maximum */
    .jam_ms = 500u,
};

#define OAMR_LIFT_HALL_UP_SIGN 1   /* bench: TIM20 counts up when the lift moves up */
#define OAMR_LIFT_HALL_MAX_STEP 64u

/* IFX007T IS and VS sense on the solderless shield network [A20]. */
#define OAMR_LIFT_ADC_REF_MV 3300u
#define OAMR_LIFT_ADC_MAX 4095u
#define OAMR_LIFT_VS_RATIO_PPM 77268u /* 10 k || 6.49 k below 47 k: 1.85 V at 24 V; bench: measured ratio */
#define OAMR_LIFT_IS_OHM 500u         /* R4 1 k || added 1 k */
#define OAMR_LIFT_K_ILIS 20500u       /* IFX007T typical; bench: calibrate against a known current */
#define OAMR_LIFT_IS_FAULT_MV 1000u   /* bench: IS fault level with the BAT85 clamp fitted */

static const lift_node_config_t oamr_lift_node_config = {
    .node_id = 0x10u,
    .master_id = 0x01u,
    .permit_timeout_ms = 200u,  /* [C15] */
    .hb_period_ms = 100u,       /* [C15] */
    .hb_timeout_ms = 300u,      /* [C15] D15 */
    .status_period_ms = 100u,
    .status_inhibit_ms = 10u,
    .reset_cause = 0u,          /* set by the board */
};

#endif /* OAMR_LIFT_CONFIG_VALUES_H */
