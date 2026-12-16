/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * CTL-017 lift monitor: everything the lift node measures, without moving
 * anything. Portable C11, no HAL, no registers, no allocation.
 *
 * It owns
 *   - the debounced stop sensors, end switches and functional inputs,
 *   - the Hall count (from the TIM5 counter of the board port), the
 *     position derived from it with the stop sensors as reference marks,
 *     and the velocity,
 *   - the sensor cross-check faults F01, F02, F05 and F09,
 *   - the current and supply measurements with their plausibility limits.
 *
 * It does not drive the H-bridge, does not home, does not decide whether
 * the lift may move (lane H, PR 4). The motion module reads the monitor
 * through ctl017_monitor_view_t (see ctl017/lift_motion.h).
 *
 * Every DOLD-dependent value (counts per mm, polarity, edge mapping) is a
 * named parameter with no default: until it is set, the position stays
 * invalid. See docs/ctl017-monitor.md.
 */
#ifndef CTL017_LIFT_MONITOR_H
#define CTL017_LIFT_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

#include "ctl017/debounce.h"
#include "ctl017/lift_iface.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Hall edge mapping (0x2102:01). Which edges of the two Hall channels the
 * board port counts. TODO(Evans): DOLD Hall data. */
#define CTL017_HALL_EDGES_UNSET 0u
#define CTL017_HALL_EDGES_X1    1u /* rising edges of channel A only, direction from B */
#define CTL017_HALL_EDGES_X2    2u /* both edges of channel A, direction from B */
#define CTL017_HALL_EDGES_X4    4u /* both edges of both channels (quadrature) */

/* Hall direction (0x2102:02). TODO(Evans): DOLD Hall data and wiring. */
#define CTL017_HALL_DIR_UNSET   0u
#define CTL017_HALL_DIR_UP_INC  1u /* the counter increases while the lift goes up */
#define CTL017_HALL_DIR_UP_DEC  2u /* the counter decreases while the lift goes up */

/* Reference contract (docs/ctl017-monitor.md 1.2.1): a stop-sensor edge
 * is a reference mark only if, at the debounced edge, the Hall count moved
 * at least this many counts in one direction since the last reversal and
 * the last count change lies within the standstill window. Firmware design
 * value that rejects single-count dither; TODO(Evans): confirm against the
 * DOLD Hall resolution and the debounce time. */
#define CTL017_REF_MIN_RUN_COUNTS 3u

/* Motor current value when no plausible measurement exists. */
#define CTL017_CURRENT_INVALID  0xFFFFu

/* Fault bits owned by the monitor (bit n-1 = Fn). */
#define CTL017_FAULT_F01_END_SWITCHES (1u << 0)
#define CTL017_FAULT_F02_HALL         (1u << 1)
#define CTL017_FAULT_F05_HALL_SUPPLY  (1u << 4)
#define CTL017_MONITOR_FAULTS \
    (CTL017_FAULT_F01_END_SWITCHES | CTL017_FAULT_F02_HALL | CTL017_FAULT_F05_HALL_SUPPLY | \
     CTL017_FAULT_F09_STOP_SENSORS)

/* Diagnostic flags (0x2300:04). Not faults: they describe measurement
 * quality and configuration. */
#define CTL017_DIAG_HALL_CONFIG_INCOMPLETE (1u << 0)
#define CTL017_DIAG_ISENSE_IMPLAUSIBLE     (1u << 1)
#define CTL017_DIAG_ISENSE_SATURATED       (1u << 2)
#define CTL017_DIAG_SUPPLY_IMPLAUSIBLE     (1u << 3)
#define CTL017_DIAG_SUPPLY_SATURATED       (1u << 4)
#define CTL017_DIAG_INPUTS_NOT_SETTLED     (1u << 5)
#define CTL017_DIAG_ANALOG_CONFIG_INCOMPLETE (1u << 6)
#define CTL017_DIAG_HALL_SUPPLY_UNKNOWN    (1u << 7)
#define CTL017_DIAG_STOP_SEQUENCE          (1u << 8)  /* last F02 came from the stop sequence */
#define CTL017_DIAG_HALL_JUMP              (1u << 9)  /* last F02 came from a count jump */
#define CTL017_DIAG_XCHECK                 (1u << 10) /* last F02 came from the sensor cross-check */


/* One sample of the board inputs, taken by the board port every tick. */
typedef struct {
    uint32_t hall_counter;     /* raw TIM5 counter */
    bool stop_raw[CTL017_NUM_STOPS]; /* true = target present (polarity applied by the board) */
    bool lower_limit_raw;
    bool upper_limit_raw;
    bool hall_supply_known;    /* false when the Hall supply monitor pin is not assigned */
    bool hall_supply_ok;
    bool motor_sense_known;    /* digital motor-supply comparator assigned */
    bool motor_sense_ok;
    bool estop2_raw;           /* second E-stop spare NO pressed (diagnostic only) */
    bool spare_raw[3];
    bool isense_valid;         /* conversion completed */
    bool isense_saturated;     /* raw value at the ADC rail */
    uint16_t isense_mv;        /* PC1 voltage */
    bool supply_valid;         /* an analog supply channel is assigned and converted */
    bool supply_saturated;
    uint16_t supply_mv;        /* voltage at the MCU pin */
} ctl017_board_inputs_t;

/* What the monitor gives the motion module and the status assembly. */
typedef struct {
    bool inputs_settled;
    uint8_t inputs;            /* CTL017_IN_* */
    bool stop_active[CTL017_NUM_STOPS];
    uint8_t n_stops_active;
    bool lower_limit, upper_limit;
    bool hall_supply_ok;       /* known and good */
    bool hall_config_complete;
    int32_t hall_count;        /* signed, extended, positive = up */
    bool position_valid;
    int32_t position_um;       /* above the lower end; only meaningful if position_valid */
    int16_t velocity_01mm_s;
    bool moving;               /* Hall count changed within the standstill quiet time */
    uint32_t last_hall_change_ms;
    int8_t last_dir;           /* +1 up, -1 down, 0 unknown, from the last count change */
    uint8_t at_stop_id;        /* CTL017_STOP_NONE if none */
    bool motor_power_present;
    uint16_t motor_current_ma; /* CTL017_CURRENT_INVALID if not plausible */
    uint16_t supply_mv;        /* motor supply in mV, 0 if unknown */
    uint16_t faults;           /* monitor-owned latched faults */
    uint16_t diag;             /* CTL017_DIAG_* */
    int32_t last_xcheck_err_um;
} ctl017_monitor_view_t;

typedef struct {
    const ctl017_lift_params_t *lp;   /* 0x2100, 0x2101, 0x2102 (owned by the app layer) */
    uint8_t counter_bits;             /* width of the hardware counter: 16 or 32 */
    bool started;
    uint32_t start_ms;
    uint32_t last_counter;
    int32_t raw_count;                /* extended counter, not direction corrected */
    ctl017_debounce_t stop_db[CTL017_NUM_STOPS];
    ctl017_debounce_t lower_db, upper_db, estop_db, spare_db[3];
    bool referenced;
    int32_t ref_count;
    int32_t ref_pos_um;
    uint8_t last_stop_edge;           /* stop of the last activation edge, CTL017_STOP_NONE */
    uint8_t cfg_edge_mode;            /* config seen at the last step: a change unreferences */
    uint8_t cfg_dir;
    int32_t cfg_nm;
    uint32_t win_start_ms;
    int32_t win_start_count;
    bool driving;                     /* set by the motion module */
    uint32_t hall_jumps, seq_errors, xcheck_errors;
    uint32_t run_counts;              /* Hall counts in last_dir since the last reversal */
    uint32_t unqualified_edges;       /* stop edges without movement evidence */
    uint32_t now_ms;                  /* time of the current step */
    ctl017_monitor_view_t v;
} ctl017_monitor_t;

/* counter_bits: width of the board's Hall counter (TIM5 on the G474 is 32
 * bits; 16 is accepted for other timers). */
void ctl017_monitor_init(ctl017_monitor_t *m, const ctl017_lift_params_t *lp, uint8_t counter_bits,
                         uint32_t now_ms);
void ctl017_monitor_step(ctl017_monitor_t *m, const ctl017_board_inputs_t *in, uint32_t now_ms);
const ctl017_monitor_view_t *ctl017_monitor_view(const ctl017_monitor_t *m);
/* CLEAR_FAULT for the monitor faults: clears each fault whose condition is
 * gone. Returns the monitor faults that remain. Never re-references: if any
 * monitor fault was latched the reference is dropped. */
uint16_t ctl017_monitor_clear_faults(ctl017_monitor_t *m);
/* True if a stop edge at this step would qualify as a reference mark. */
bool ctl017_monitor_edge_qualifies(const ctl017_monitor_t *m);
/* Motion module requests (lane H). Each is applied by the node right after
 * the motion step.
 *  - invalidate: drop the reference (position invalid until a new mark).
 *  - raise_f02: latch F02 (Hall count inconsistent with the commanded
 *    motion: wrong direction, implausible rate, stroke mismatch).
 *  - reference_at: take a reference at pos_um if the current step saw a
 *    Hall-moved edge in direction dir (reference contract 1.2.1, used by
 *    homing at the lower end switch). Returns true if the mark was taken. */
void ctl017_monitor_invalidate(ctl017_monitor_t *m);
void ctl017_monitor_raise_f02(ctl017_monitor_t *m);
bool ctl017_monitor_reference_at(ctl017_monitor_t *m, int32_t pos_um, int8_t dir);
/* Minimum Hall run for a reference mark: the motion parameter
 * ref_min_run_counts (0x2103:06) when set, else CTL017_REF_MIN_RUN_COUNTS
 * for the no-motion image. The motion module refuses to move while the
 * parameter is unset (cmd_result 13). */
uint32_t ctl017_monitor_ref_min_run(const ctl017_monitor_t *m);

/* Lets the motion module raise F05 while it drives (Hall supply lost while
 * moving is also detected from the Hall activity alone). */
void ctl017_monitor_set_driving(ctl017_monitor_t *m, bool driving);

/* Hall config complete: edge mode, direction, nm per count, jump limit and
 * three strictly increasing stop positions. */
bool ctl017_monitor_hall_config_complete(const ctl017_lift_params_t *lp);
/* Consistency rules of the monitor parameters (0x2100, the monitor fields
 * of 0x2101 and 0x2102) for the SDO validator. A value of 0 means "not
 * set" and is accepted; a set value must be in range and consistent with
 * the other set values. */
bool ctl017_monitor_params_valid(const ctl017_lift_params_t *lp);

/* Analog input limit check: true if a pin voltage of pin_mv stays within
 * the operating range of a TT_a pin at vdd_mv (VDD + 300 mV, DS12288 Rev 6
 * Table 20) and the absolute maximum of 4.0 V (Table 14). */
bool ctl017_ain_within_limits(uint32_t pin_mv, uint32_t vdd_mv);

#ifdef __cplusplus
}
#endif

#endif /* CTL017_LIFT_MONITOR_H */
