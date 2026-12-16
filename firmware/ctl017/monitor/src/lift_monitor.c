/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * CTL-017 lift monitor. Measures only; never drives an output.
 * Rules and parameters: docs/ctl017-monitor.md.
 */
#include "ctl017/lift_monitor.h"

#include <string.h>

/* Velocity window, fixed by the object dictionary (TPDO2 velocity "from the
 * Hall count over 100 ms"). */
#define VEL_WINDOW_MS 100u

static int32_t abs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

bool ctl017_monitor_hall_config_complete(const ctl017_lift_params_t *lp)
{
    const ctl017_monitor_params_t *mp = &lp->mon;
    if (mp->hall_edge_mode == CTL017_HALL_EDGES_UNSET || mp->hall_direction == CTL017_HALL_DIR_UNSET ||
        mp->hall_jump_max_counts == 0u || lp->hall_nm_per_count <= 0) {
        return false;
    }
    /* Three strictly increasing stop positions above the lower end. */
    return lp->stop_pos_um[0] > 0 && lp->stop_pos_um[1] > lp->stop_pos_um[0] &&
           lp->stop_pos_um[2] > lp->stop_pos_um[1];
}

bool ctl017_monitor_params_valid(const ctl017_lift_params_t *lp)
{
    const ctl017_monitor_params_t *mp = &lp->mon;
    if (mp->hall_edge_mode != CTL017_HALL_EDGES_UNSET && mp->hall_edge_mode != CTL017_HALL_EDGES_X1 &&
        mp->hall_edge_mode != CTL017_HALL_EDGES_X2 && mp->hall_edge_mode != CTL017_HALL_EDGES_X4) {
        return false;
    }
    if (mp->hall_direction > CTL017_HALL_DIR_UP_DEC) {
        return false;
    }
    if (lp->hall_nm_per_count < 0) {
        return false;
    }
    /* Stop positions: a set value is positive, and set values increase. */
    int32_t prev = 0;
    for (unsigned k = 0; k < CTL017_NUM_STOPS; k++) {
        int32_t s = lp->stop_pos_um[k];
        if (s < 0) {
            return false;
        }
        if (s != 0) {
            if (s <= prev) {
                return false;
            }
            prev = s;
        }
    }
    if (lp->stop_tol_um < 0 || lp->xcheck_tol_um < 0) {
        return false;
    }
    if (mp->supply_min_mv != 0u && mp->supply_max_mv != 0u && mp->supply_min_mv >= mp->supply_max_mv) {
        return false;
    }
    if (mp->supply_present_mv != 0u && mp->supply_max_mv != 0u && mp->supply_present_mv > mp->supply_max_mv) {
        return false;
    }
    return true;
}

bool ctl017_ain_within_limits(uint32_t pin_mv, uint32_t vdd_mv)
{
    /* DS12288 Rev 6: Table 14 absolute maximum 4.0 V on TT_xx pins,
     * Table 20 operating range VDD + 0.3 V on TT_xx pins. */
    uint32_t op = vdd_mv + 300u;
    uint32_t lim = (op < 4000u) ? op : 4000u;
    return pin_mv <= lim;
}

static void reset_view(ctl017_monitor_view_t *v)
{
    memset(v, 0, sizeof(*v));
    v->at_stop_id = CTL017_STOP_NONE;
    v->motor_current_ma = CTL017_CURRENT_INVALID;
}

void ctl017_monitor_init(ctl017_monitor_t *m, const ctl017_lift_params_t *lp, uint8_t counter_bits,
                         uint32_t now_ms)
{
    memset(m, 0, sizeof(*m));
    m->lp = lp;
    m->counter_bits = (counter_bits == 16u) ? 16u : 32u;
    m->start_ms = now_ms;
    m->last_stop_edge = CTL017_STOP_NONE;
    reset_view(&m->v);
    for (unsigned k = 0; k < CTL017_NUM_STOPS; k++) {
        ctl017_debounce_init(&m->stop_db[k], false, now_ms);
    }
    ctl017_debounce_init(&m->lower_db, false, now_ms);
    ctl017_debounce_init(&m->upper_db, false, now_ms);
    ctl017_debounce_init(&m->estop_db, false, now_ms);
    for (unsigned k = 0; k < 3u; k++) {
        ctl017_debounce_init(&m->spare_db[k], false, now_ms);
    }
}

void ctl017_monitor_set_driving(ctl017_monitor_t *m, bool driving)
{
    m->driving = driving;
}

const ctl017_monitor_view_t *ctl017_monitor_view(const ctl017_monitor_t *m)
{
    return &m->v;
}

bool ctl017_monitor_edge_qualifies(const ctl017_monitor_t *m)
{
    uint16_t quiet = m->lp->standstill_quiet_ms;
    uint32_t qwin = (quiet != 0u) ? quiet : VEL_WINDOW_MS;
    return m->v.last_dir != 0 && m->v.last_hall_change_ms != 0u &&
           (uint32_t)(m->now_ms - m->v.last_hall_change_ms) < qwin && m->run_counts >= ctl017_monitor_ref_min_run(m);
}

uint32_t ctl017_monitor_ref_min_run(const ctl017_monitor_t *m)
{
    uint16_t p = m->lp->motion.ref_min_run_counts;
    return (p != 0u) ? p : CTL017_REF_MIN_RUN_COUNTS;
}

static void unreference(ctl017_monitor_t *m)
{
    m->referenced = false;
    m->v.position_valid = false;
}

static void raise(ctl017_monitor_t *m, uint16_t fault, uint16_t diag)
{
    m->v.faults |= fault;
    m->v.diag = (uint16_t)(m->v.diag & (uint16_t) ~(CTL017_DIAG_STOP_SEQUENCE | CTL017_DIAG_HALL_JUMP |
                                                    CTL017_DIAG_XCHECK));
    m->v.diag |= diag;
    unreference(m);
}

/* Signed difference of two counter readings with wrap at counter_bits. */
static int32_t counter_delta(const ctl017_monitor_t *m, uint32_t now, uint32_t before)
{
    if (m->counter_bits == 16u) {
        return (int32_t)(int16_t)(uint16_t)(now - before);
    }
    return (int32_t)(now - before);
}

static int32_t directed(const ctl017_monitor_t *m, int32_t raw)
{
    return (m->lp->mon.hall_direction == CTL017_HALL_DIR_UP_DEC) ? -raw : raw;
}

static int32_t count_to_um(const ctl017_monitor_t *m, int32_t counts)
{
    int64_t nm = (int64_t)counts * m->lp->hall_nm_per_count;
    return (int32_t)(nm / 1000);
}

static int32_t position_um(const ctl017_monitor_t *m)
{
    return m->ref_pos_um + count_to_um(m, m->v.hall_count - m->ref_count);
}

static void step_hall(ctl017_monitor_t *m, uint32_t counter, uint32_t now_ms)
{
    const ctl017_monitor_params_t *mp = &m->lp->mon;
    if (!m->started) {
        m->last_counter = counter;
        m->win_start_ms = now_ms;
        m->win_start_count = 0;
        m->started = true;
        return;
    }
    int32_t d = counter_delta(m, counter, m->last_counter);
    m->last_counter = counter;
    if (d != 0) {
        if (mp->hall_jump_max_counts != 0u && abs32(d) > (int32_t)mp->hall_jump_max_counts) {
            /* More counts in one tick than the lift can make: noise or a
             * counter fault. The count is kept for diagnostics; the
             * position is no longer trusted. */
            m->hall_jumps++;
            raise(m, CTL017_FAULT_F02_HALL, CTL017_DIAG_HALL_JUMP);
        }
        m->raw_count += d;
        m->v.last_hall_change_ms = now_ms;
        int32_t dd = directed(m, d);
        int8_t dir = (int8_t)((dd > 0) ? 1 : -1);
        /* Counts in one direction since the last reversal: the movement
         * evidence a reference mark needs (vibration alternates). */
        if (dir != m->v.last_dir) {
            m->run_counts = 0;
        }
        uint32_t ad = (uint32_t)abs32(dd);
        m->run_counts = (m->run_counts > UINT32_MAX - ad) ? UINT32_MAX : m->run_counts + ad;
        m->v.last_dir = dir;
    }
    m->v.hall_count = directed(m, m->raw_count);

    uint32_t el = now_ms - m->win_start_ms;
    if (el >= VEL_WINDOW_MS) {
        int32_t dc = m->v.hall_count - m->win_start_count;
        int16_t vel = 0;
        if (m->v.hall_config_complete) {
            /* nm per window -> 0.1 mm/s */
            int64_t v = (int64_t)dc * m->lp->hall_nm_per_count * 1000 / (int64_t)el / 100000;
            if (v > INT16_MAX) {
                v = INT16_MAX;
            } else if (v < INT16_MIN) {
                v = INT16_MIN;
            }
            vel = (int16_t)v;
        }
        m->v.velocity_01mm_s = vel;
        m->win_start_ms = now_ms;
        m->win_start_count = m->v.hall_count;
    }
    uint16_t quiet = m->lp->standstill_quiet_ms;
    uint32_t qwin = (quiet != 0u) ? quiet : VEL_WINDOW_MS;
    m->v.moving = m->v.last_hall_change_ms != 0u && (uint32_t)(now_ms - m->v.last_hall_change_ms) < qwin;
}

/* Activation edge of stop sensor k. */
static void stop_edge(ctl017_monitor_t *m, uint8_t k)
{
    const ctl017_lift_params_t *lp = m->lp;
    /* Sequence: L1000, L1175, L1350 lie in this order along the column. The
     * next sensor reached after k can only be k-1, k or k+1, and it must
     * agree with the direction the Hall count says the lift went. */
    if (m->last_stop_edge != CTL017_STOP_NONE) {
        int d = (int)k - (int)m->last_stop_edge;
        bool impossible = d > 1 || d < -1;
        if (!impossible && m->v.hall_config_complete && m->v.last_dir != 0 && d != 0) {
            impossible = (d > 0) != (m->v.last_dir > 0);
        }
        if (impossible) {
            m->seq_errors++;
            m->last_stop_edge = k;
            raise(m, CTL017_FAULT_F02_HALL, CTL017_DIAG_STOP_SEQUENCE);
            return;
        }
    }
    m->last_stop_edge = k;
    if (!m->v.hall_config_complete || !m->v.hall_supply_ok || (m->v.faults & CTL017_MONITOR_FAULTS) != 0u) {
        return;
    }
    /* Reference contract (docs/ctl017-monitor.md 1.2.1): a mark counts only
     * with Hall movement in one direction within the standstill window. A
     * stationary or chattering contact is never movement evidence. */
    if (!ctl017_monitor_edge_qualifies(m)) {
        /* With a reference this is no cross-check either; the reference
         * stays as it is. */
        m->unqualified_edges++;
        return;
    }
    int32_t mark = lp->stop_pos_um[k];
    if (m->v.last_dir > 0) {
        mark += lp->sensor_edge_offset_up_um;
    } else if (m->v.last_dir < 0) {
        mark += lp->sensor_edge_offset_down_um;
    }
    if (m->referenced) {
        int32_t err = position_um(m) - mark;
        m->v.last_xcheck_err_um = err;
        if (lp->xcheck_tol_um > 0 && abs32(err) > lp->xcheck_tol_um) {
            m->xcheck_errors++;
            raise(m, CTL017_FAULT_F02_HALL, CTL017_DIAG_XCHECK);
            return;
        }
        if (!lp->rereference_on_sensor) {
            return;
        }
    }
    m->referenced = true;
    m->ref_count = m->v.hall_count;
    m->ref_pos_um = mark;
}

static void step_inputs(ctl017_monitor_t *m, const ctl017_board_inputs_t *in, uint32_t now_ms)
{
    const ctl017_lift_params_t *lp = m->lp;
    uint16_t db = lp->sensor_debounce_ms;
    bool rising[CTL017_NUM_STOPS] = {false, false, false};
    bool was_settled = m->v.inputs_settled;
    for (uint8_t k = 0; k < CTL017_NUM_STOPS; k++) {
        bool ch = ctl017_debounce_step(&m->stop_db[k], in->stop_raw[k], db, now_ms);
        rising[k] = ch && m->stop_db[k].out;
    }
    ctl017_debounce_step(&m->lower_db, in->lower_limit_raw, db, now_ms);
    ctl017_debounce_step(&m->upper_db, in->upper_limit_raw, db, now_ms);
    ctl017_debounce_step(&m->estop_db, in->estop2_raw, db, now_ms);
    for (unsigned k = 0; k < 3u; k++) {
        ctl017_debounce_step(&m->spare_db[k], in->spare_raw[k], db, now_ms);
    }
    bool settled = m->lower_db.settled && m->upper_db.settled && m->estop_db.settled;
    for (unsigned k = 0; k < CTL017_NUM_STOPS; k++) {
        settled = settled && m->stop_db[k].settled;
    }
    m->v.inputs_settled = settled;

    uint8_t bits = 0;
    uint8_t n = 0;
    for (uint8_t k = 0; k < CTL017_NUM_STOPS; k++) {
        m->v.stop_active[k] = m->stop_db[k].out;
        if (m->stop_db[k].out) {
            bits |= (uint8_t)(1u << k);
            n++;
        }
    }
    m->v.n_stops_active = n;
    m->v.lower_limit = lp->end_switches_wired && m->lower_db.out;
    m->v.upper_limit = lp->end_switches_wired && m->upper_db.out;
    m->v.hall_supply_ok = in->hall_supply_known && in->hall_supply_ok;
    if (m->estop_db.out) {
        bits |= CTL017_IN_ESTOP2;
    }
    if (m->v.hall_supply_ok) {
        bits |= CTL017_IN_HALL_SUPPLY;
    }
    for (unsigned k = 0; k < 3u; k++) {
        if (m->spare_db[k].out) {
            bits |= (uint8_t)(CTL017_IN_SPARE1 << k);
        }
    }
    m->v.inputs = bits;
    if (!settled) {
        return;
    }

    /* Cross-checks on the debounced inputs. */
    if (n >= 2u) {
        raise(m, CTL017_FAULT_F09_STOP_SENSORS, 0);
    }
    if (m->v.lower_limit && m->v.upper_limit) {
        raise(m, CTL017_FAULT_F01_END_SWITCHES, 0);
    }
    if (!m->v.hall_supply_ok) {
        if (in->hall_supply_known && (m->driving || m->v.moving)) {
            raise(m, CTL017_FAULT_F05_HALL_SUPPLY, 0);
        }
        /* No position without a good Hall supply (flag rule of bit 0). */
        unreference(m);
    }
    if (!was_settled) {
        /* Start-up: a stop sensor already active is not a reference (no
         * movement evidence); the position stays invalid until the first
         * qualifying mark. It still seeds the stop sequence check. */
        if (n == 1u) {
            for (uint8_t k = 0; k < CTL017_NUM_STOPS; k++) {
                if (m->v.stop_active[k]) {
                    m->last_stop_edge = k;
                }
            }
        }
        return;
    }
    if (n < 2u) {
        for (uint8_t k = 0; k < CTL017_NUM_STOPS; k++) {
            if (rising[k]) {
                stop_edge(m, k);
            }
        }
    }
}

static void step_analog(ctl017_monitor_t *m, const ctl017_board_inputs_t *in)
{
    const ctl017_monitor_params_t *mp = &m->lp->mon;
    uint16_t diag = (uint16_t)(m->v.diag & (CTL017_DIAG_STOP_SEQUENCE | CTL017_DIAG_HALL_JUMP | CTL017_DIAG_XCHECK));

    bool icfg = mp->isense_ma_per_v != 0u && mp->isense_max_ma != 0u;
    bool scfg = mp->supply_divider_x1000 != 0u && mp->supply_min_mv != 0u && mp->supply_max_mv != 0u;
    if (!icfg || !scfg) {
        diag |= CTL017_DIAG_ANALOG_CONFIG_INCOMPLETE;
    }
    uint16_t ima = CTL017_CURRENT_INVALID;
    if (in->isense_saturated) {
        diag |= CTL017_DIAG_ISENSE_SATURATED;
    } else if (in->isense_valid && icfg) {
        uint32_t mv = (in->isense_mv > mp->isense_offset_mv) ? (uint32_t)(in->isense_mv - mp->isense_offset_mv) : 0u;
        uint32_t ma = mv * mp->isense_ma_per_v / 1000u;
        if (ma > mp->isense_max_ma) {
            diag |= CTL017_DIAG_ISENSE_IMPLAUSIBLE;
        } else {
            ima = (uint16_t)ma;
        }
    }
    m->v.motor_current_ma = ima;

    uint16_t smv = 0;
    bool splaus = false;
    if (in->supply_saturated) {
        diag |= CTL017_DIAG_SUPPLY_SATURATED;
    } else if (in->supply_valid && scfg) {
        uint64_t v = (uint64_t)in->supply_mv * mp->supply_divider_x1000 / 1000u;
        if (v < mp->supply_min_mv || v > mp->supply_max_mv) {
            diag |= CTL017_DIAG_SUPPLY_IMPLAUSIBLE;
        } else {
            smv = (uint16_t)v;
            splaus = true;
        }
    }
    m->v.supply_mv = smv;
    if (in->motor_sense_known) {
        m->v.motor_power_present = in->motor_sense_ok;
    } else {
        m->v.motor_power_present = splaus && mp->supply_present_mv != 0u && smv >= mp->supply_present_mv;
    }
    if (!m->v.hall_config_complete) {
        diag |= CTL017_DIAG_HALL_CONFIG_INCOMPLETE;
    }
    if (!m->v.inputs_settled) {
        diag |= CTL017_DIAG_INPUTS_NOT_SETTLED;
    }
    if (!in->hall_supply_known) {
        diag |= CTL017_DIAG_HALL_SUPPLY_UNKNOWN;
    }
    m->v.diag = diag;
}

static void step_config(ctl017_monitor_t *m)
{
    const ctl017_lift_params_t *lp = m->lp;
    bool complete = ctl017_monitor_hall_config_complete(lp);
    /* A change of the Hall scale, direction or edge mode makes an existing
     * reference meaningless. */
    if (lp->mon.hall_edge_mode != m->cfg_edge_mode || lp->mon.hall_direction != m->cfg_dir ||
        lp->hall_nm_per_count != m->cfg_nm || !complete) {
        unreference(m);
        m->last_stop_edge = CTL017_STOP_NONE;
    }
    m->cfg_edge_mode = lp->mon.hall_edge_mode;
    m->cfg_dir = lp->mon.hall_direction;
    m->cfg_nm = lp->hall_nm_per_count;
    m->v.hall_config_complete = complete;
}

void ctl017_monitor_step(ctl017_monitor_t *m, const ctl017_board_inputs_t *in, uint32_t now_ms)
{
    m->now_ms = now_ms;
    step_config(m);
    step_hall(m, in->hall_counter, now_ms);
    step_inputs(m, in, now_ms);
    step_analog(m, in);

    m->v.position_valid = m->referenced && m->v.hall_config_complete && m->v.hall_supply_ok &&
                          (m->v.faults & CTL017_MONITOR_FAULTS) == 0u;
    m->v.position_um = m->v.position_valid ? position_um(m) : 0;

    uint8_t at = CTL017_STOP_NONE;
    if (m->v.position_valid && !m->v.moving && !m->driving && m->lp->stop_tol_um > 0) {
        for (uint8_t k = 0; k < CTL017_NUM_STOPS; k++) {
            if (m->v.stop_active[k] && abs32(m->v.position_um - m->lp->stop_pos_um[k]) <= m->lp->stop_tol_um) {
                at = k;
            }
        }
    }
    m->v.at_stop_id = at;
}

void ctl017_monitor_invalidate(ctl017_monitor_t *m)
{
    unreference(m);
    m->v.position_um = 0;
    m->v.at_stop_id = CTL017_STOP_NONE;
}

void ctl017_monitor_raise_f02(ctl017_monitor_t *m)
{
    raise(m, CTL017_FAULT_F02_HALL, 0);
}

bool ctl017_monitor_reference_at(ctl017_monitor_t *m, int32_t pos_um, int8_t dir)
{
    if (!m->v.hall_config_complete || !m->v.hall_supply_ok || (m->v.faults & CTL017_MONITOR_FAULTS) != 0u ||
        dir == 0 || m->v.last_dir != dir || !ctl017_monitor_edge_qualifies(m)) {
        return false;
    }
    m->referenced = true;
    m->ref_count = m->v.hall_count;
    m->ref_pos_um = pos_um;
    m->v.position_valid = true;
    m->v.position_um = pos_um;
    return true;
}

uint16_t ctl017_monitor_clear_faults(ctl017_monitor_t *m)
{
    uint16_t f = m->v.faults;
    if ((f & CTL017_FAULT_F09_STOP_SENSORS) != 0u && m->v.n_stops_active < 2u) {
        f = (uint16_t)(f & ~CTL017_FAULT_F09_STOP_SENSORS);
    }
    if ((f & CTL017_FAULT_F01_END_SWITCHES) != 0u && !(m->v.lower_limit && m->v.upper_limit)) {
        f = (uint16_t)(f & ~CTL017_FAULT_F01_END_SWITCHES);
    }
    if ((f & CTL017_FAULT_F05_HALL_SUPPLY) != 0u && m->v.hall_supply_ok) {
        f = (uint16_t)(f & ~CTL017_FAULT_F05_HALL_SUPPLY);
    }
    /* F02 is an event: its condition is gone once it is latched. The
     * position stays invalid until the next reference mark. */
    f = (uint16_t)(f & ~CTL017_FAULT_F02_HALL);
    if ((m->v.faults & CTL017_MONITOR_FAULTS) != 0u) {
        /* Every monitor fault invalidates the position: clearing it never
         * restores the old reference (docs/ctl017-monitor.md 1.2.1). */
        unreference(m);
    }
    m->v.faults = f;
    m->last_stop_edge = CTL017_STOP_NONE;
    return f;
}
