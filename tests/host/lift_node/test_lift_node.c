/* SPDX-License-Identifier: MIT */
/* Host tests of the CTL-017 node: NMT, heartbeat, LiftCommand classification, status frames and the
 * permit contract vectors P1 to P12 (docs/ctl017_permit_contract.md section 6), frame by frame. */
#include "test_harness.h"

#include "../lift_core/fake_hw.h"
#include "oamr/lift_node.h"
#include "../lift_core/lift_test_profile.h"

#include <string.h>

static fake_hw_t hw;
static lift_core_t core;
static lift_node_t node;
static uint32_t now;
static uint16_t pseq;
static uint8_t cseq;
static uint8_t last_op;
static uint8_t last_stop;
static lift_config_t profile;

#define BOOT 0x1234u

static lift_frame_t mk(uint16_t id, uint8_t dlc, const uint8_t *d)
{
    lift_frame_t f;

    (void)memset(&f, 0, sizeof(f));
    f.id = id;
    f.dlc = dlc;
    (void)memcpy(f.data, d, dlc);
    return f;
}

static void rx(const lift_frame_t *f)
{
    lift_node_rx(&node, f, now, true);
}

static void nmt(uint8_t cs)
{
    const uint8_t d[2] = {cs, 0x10u};
    const lift_frame_t f = mk(0x000u, 2u, d);
    rx(&f);
}

static void hb(uint8_t state)
{
    const lift_frame_t f = mk(0x701u, 1u, &state);
    rx(&f);
}

static void permit_raw(uint8_t flag, uint16_t boot, uint16_t seq, uint8_t dlc)
{
    const uint8_t d[8] = {flag, (uint8_t)boot, (uint8_t)(boot >> 8), (uint8_t)seq, (uint8_t)(seq >> 8), flag == 1u ? 0u : 2u, 0u, 0u};
    const lift_frame_t f = mk(0x410u, dlc, d);
    rx(&f);
}

static void permit(uint8_t flag)
{
    permit_raw(flag, BOOT, ++pseq, 6u);
}

static void cmd_frame(uint8_t seq, uint8_t op, uint8_t stop_id)
{
    const uint8_t d[3] = {seq, op, stop_id};
    const lift_frame_t f = mk(0x210u, 3u, d);
    rx(&f);
}

static uint8_t cmd(uint8_t op, uint8_t stop_id)
{
    last_op = op;
    last_stop = stop_id;
    cmd_frame(++cseq, op, stop_id);
    return core.result;
}

static void step(void)
{
    lift_node_step(&node, now, true);
}

/* ms of normal traffic: heartbeat every 100 ms, a grant every 50 ms when granting, a repeat of the
 * last command every 100 ms when keeping alive. */
static void traffic(uint32_t ms, bool granting, bool keepalive)
{
    uint32_t i;

    for (i = 0u; i < ms; ++i) {
        now++;
        if (now % 100u == 0u) {
            hb(LIFT_NMT_OPERATIONAL);
            if (keepalive) {
                cmd_frame(cseq, last_op, last_stop);
            }
        }
        if (granting && now % 50u == 0u) {
            permit(1u);
        }
        step();
    }
}

static void setup(void)
{
    lift_hw_t h = fake_hw_bind(&hw);
    uint32_t i;

    now = 1000u;
    pseq = 100u;
    cseq = 0u;
    profile = lift_test_profile();
    lift_core_init(&core, &profile, &h);
    lift_node_init(&node, &oamr_lift_node_config, &core);
    step();
    for (i = 0u; i < 541u; ++i) { /* the duty rest after a reset */
        now += 1000u;
        step();
    }
    nmt(0x01u);
    hb(LIFT_NMT_OPERATIONAL);
    cmd_frame(0u, LIFT_OP_STOP, 0u); /* the baseline frame after a reset */
    traffic(10u, false, false);
}

static void granted(void)
{
    permit(1u); /* baseline */
    permit(1u); /* grant */
    CHECK(node.permit.valid);
}

static bool driving(void)
{
    return hw.applied == LIFT_MOTOR_UP || hw.applied == LIFT_MOTOR_DOWN;
}

/* ---- permit contract vectors ------------------------------------------------------------------- */

static void test_p1_no_permit_since_boot(void)
{
    setup();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NO_PERMIT);
    CHECK(!driving());
}

static void test_p2_grant_then_command(void)
{
    setup();
    permit(1u);
    CHECK(!node.permit.valid); /* the first frame of a session is a baseline */
    permit(1u);
    CHECK(node.permit.valid);
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    CHECK(hw.applied == LIFT_MOTOR_DOWN);
}

static void test_p3_stale_at_200ms(void)
{
    setup();
    granted();
    traffic(199u, false, false);
    CHECK(lift_node_link(&node, now).permit_valid);
    traffic(1u, false, false);
    CHECK(!lift_node_link(&node, now).permit_valid);
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NO_PERMIT);
}

static void test_p4_withdraw_while_moving(void)
{
    setup();
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    traffic(120u, true, true);
    CHECK(driving());
    now++;
    permit(0u);
    CHECK(hw.applied == LIFT_MOTOR_DOWN); /* until the next step, in the same pass */
    step();
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(core.result == LIFT_RESULT_NO_PERMIT);
}

static void test_p5_expiry_while_moving_rx_before_step(void)
{
    uint32_t gen;

    /* The board receives before it steps. A grant that arrives exactly 200 ms after the last valid
     * one finds the permit expired: it opens a new generation and the run stops. At 199 ms it
     * refreshes the same generation. */
    setup();
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    gen = node.permit.generation;
    traffic(198u, false, true);
    now++; /* +199: receive, then step */
    permit(1u);
    step();
    CHECK(node.permit.generation == gen);
    CHECK(driving());
    traffic(199u, false, true);
    CHECK(driving());
    now++; /* +200 after that grant */
    permit(1u);
    CHECK(node.permit.valid);
    CHECK(node.permit.generation == gen + 1u);
    step();
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(core.result == LIFT_RESULT_NO_PERMIT);
    traffic(500u, true, true); /* healthy grants and repeats of the old command: nothing restarts */
    CHECK(!driving());
}

static void test_p5b_silence_stops_at_200ms(void)
{
    setup();
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    traffic(199u, false, true);
    CHECK(driving());
    traffic(1u, false, true);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_p6_boot_change(void)
{
    uint32_t gen;

    setup();
    granted();
    gen = node.permit.generation;
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    now++;
    permit_raw(1u, BOOT + 1u, 1u, 6u);
    step();
    CHECK(!node.permit.valid);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    permit_raw(1u, BOOT + 1u, 2u, 6u);
    CHECK(node.permit.valid && node.permit.generation == gen + 1u);
    permit_raw(1u, BOOT, 500u, 6u); /* a delayed frame of the old boot */
    CHECK(!node.permit.valid);
}

static void test_p7_nmt_transition(void)
{
    setup();
    granted();
    nmt(0x80u);
    nmt(0x01u);
    CHECK(!node.permit.valid);
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NO_PERMIT);
    permit(1u);
    CHECK(!node.permit.valid);
    permit(1u);
    CHECK(node.permit.valid);
}

static void test_p8_duplicate_does_not_refresh(void)
{
    uint32_t i;

    setup();
    granted();
    for (i = 0u; i < 4u; ++i) {
        traffic(50u, false, false);
        permit_raw(1u, BOOT, pseq, 6u);
    }
    CHECK(!lift_node_link(&node, now).permit_valid);
    permit_raw(0u, BOOT, pseq, 6u);
    CHECK(!node.permit.valid);
}

static void test_p9_backwards(void)
{
    setup();
    granted();
    permit_raw(1u, BOOT, (uint16_t)(pseq - 1u), 6u);
    CHECK(!node.permit.valid);
    permit_raw(1u, BOOT, pseq, 6u); /* forward of the new baseline */
    CHECK(node.permit.valid);
    /* 65535 -> 0 is forward */
    permit_raw(1u, BOOT, 65535u, 6u);
    CHECK(!node.permit.valid);
    permit_raw(1u, BOOT, 0u, 6u);
    CHECK(node.permit.valid);
}

static void test_p10_wrong_length(void)
{
    setup();
    granted();
    permit_raw(1u, BOOT, ++pseq, 5u);
    CHECK(!node.permit.valid);
    granted();
    permit_raw(1u, BOOT, ++pseq, 7u);
    CHECK(!node.permit.valid);
    granted();
    permit_raw(2u, BOOT, ++pseq, 6u); /* only flag 1 grants */
    CHECK(!node.permit.valid);
}

static void test_p11_no_replay_after_regrant(void)
{
    setup();
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    traffic(100u, true, true);
    permit(0u);
    traffic(100u, false, true);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    traffic(1000u, true, true);
    CHECK(node.permit.valid);
    CHECK(!driving());
    CHECK(core.phase == LIFT_PHASE_IDLE);
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK); /* a new command under the new generation */
    CHECK(driving());
}

static void test_p12_heartbeat_is_not_a_permit(void)
{
    setup();
    traffic(1000u, false, false);
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NO_PERMIT);
}

static void test_old_command_cannot_start_after_regrant(void)
{
    /* Refused while there is no permit; its repeat after the grant is still not a new command. */
    setup();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_NO_PERMIT);
    granted();
    cmd_frame(cseq, LIFT_OP_START_HOMING, 0u);
    step();
    CHECK(!driving());
    CHECK(core.result == LIFT_RESULT_NO_PERMIT);
}

/* ---- H723 restart and link ------------------------------------------------------------------- */

static void test_h723_bootup_withdraws(void)
{
    setup();
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    traffic(50u, true, true);
    now++;
    hb(LIFT_NMT_BOOTUP);
    CHECK(!node.permit.valid);
    step();
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    /* the restarted producer may repeat its boot identity: its first frame is a baseline again */
    hb(LIFT_NMT_OPERATIONAL);
    permit(1u);
    CHECK(!node.permit.valid);
    permit(1u);
    CHECK(node.permit.valid);
    traffic(500u, true, true);
    CHECK(!driving());
}

static void test_heartbeat_loss(void)
{
    setup();
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    traffic(99u, true, true);
    {
        uint32_t i;
        for (i = 0u; i < 300u && driving(); ++i) {
            now++;
            if (now % 50u == 0u) {
                permit(1u);
            }
            if (now % 100u == 0u) {
                cmd_frame(cseq, LIFT_OP_START_HOMING, 0u);
            }
            step();
        }
        CHECK(i <= 300u);
    }
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(core.result == LIFT_RESULT_LINK);
}

static void test_nmt_stop_and_reset(void)
{
    setup();
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    now++;
    nmt(0x02u);
    step();
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK(node.nmt == LIFT_NMT_STOPPED);
    cmd_frame(++cseq, LIFT_OP_START_HOMING, 0u); /* no PDO outside OPERATIONAL */
    CHECK(core.last_seq != cseq);
    CHECK(!lift_node_reset_requested(&node));
    nmt(0x81u);
    CHECK(lift_node_reset_requested(&node));
}

/* ---- LiftCommand classification -------------------------------------------------------------- */

static void test_first_frame_after_reset_is_baseline(void)
{
    lift_hw_t h = fake_hw_bind(&hw);

    now = 0u;
    profile = lift_test_profile();
    lift_core_init(&core, &profile, &h);
    lift_node_init(&node, &oamr_lift_node_config, &core);
    step();
    now = 600000u;
    step();
    nmt(0x01u);
    hb(LIFT_NMT_OPERATIONAL);
    granted();
    cmd_frame(42u, LIFT_OP_START_HOMING, 0u); /* e.g. the repeat of a homing interrupted by the reset */
    CHECK(core.result == LIFT_RESULT_STALE_COMMAND);
    cmd_frame(42u, LIFT_OP_START_HOMING, 0u);
    CHECK(!driving());
    cmd_frame(43u, LIFT_OP_START_HOMING, 0u);
    CHECK(core.result == LIFT_RESULT_OK && driving());
    cmd_frame(43u, LIFT_OP_MOVE_TO_STOP, 1u);
    CHECK(core.result == LIFT_RESULT_SEQ_CONFLICT);
    CHECK(driving());
    traffic(250u, true, false);
    cmd_frame(43u, LIFT_OP_START_HOMING, 0u); /* the original content still refreshes after a conflict */
    traffic(250u, true, false);
    CHECK(driving());
}


/* ---- M4: accepted command over frames -------------------------------------------------------- */

static void test_old_accepted_home_after_regrant(void)
{
    uint8_t a;

    setup();
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    a = cseq;
    CHECK(cmd(LIFT_OP_CLEAR_FAULT, 0u) == LIFT_RESULT_BUSY);
    now++;
    permit(0u);
    step();
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    traffic(500u, false, false);
    granted();
    hw.ever[LIFT_MOTOR_DOWN] = false;
    cmd_frame(a, LIFT_OP_START_HOMING, 0u);
    traffic(300u, true, false);
    cmd_frame(a, LIFT_OP_START_HOMING, 0u);
    CHECK(!hw.ever[LIFT_MOTOR_DOWN]);
    CHECK(core.phase == LIFT_PHASE_IDLE);
}

/* ---- M5: link losses that a later frame must not hide ---------------------------------------- */

static void hb_deadline_case(uint32_t offset_ms, bool expect_running)
{
    uint32_t i;

    setup();
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    hb(LIFT_NMT_OPERATIONAL); /* the last heartbeat: deadline +300 */
    for (i = 1u; i < offset_ms; ++i) {
        now++;
        if (now % 50u == 0u) {
            permit(1u);
        }
        if (now % 100u == 0u) {
            cmd_frame(cseq, last_op, last_stop);
        }
        step();
    }
    now++;
    hb(LIFT_NMT_OPERATIONAL); /* receive first, then the step */
    step();
    CHECK(driving() == expect_running);
}

static void test_heartbeat_deadline_receiver_order(void)
{
    hb_deadline_case(299u, true);
    hb_deadline_case(300u, false);
    CHECK((core.faults & LIFT_FAULT_LINK) != 0u);
    hb_deadline_case(301u, false);
}

static void test_non_operational_heartbeat_in_one_pass(void)
{
    setup();
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    now++;
    hb(LIFT_NMT_PRE_OPERATIONAL);
    hb(LIFT_NMT_OPERATIONAL);
    step();
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

static void test_reset_communication_needs_fresh_heartbeat(void)
{
    setup();
    hb(LIFT_NMT_OPERATIONAL);
    nmt(0x82u);
    nmt(0x01u);
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_LINK);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    hb(LIFT_NMT_OPERATIONAL);
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
}

static void test_bus_loss_stops_run(void)
{
    setup();
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    traffic(20u, true, true);
    now++;
    lift_node_link_lost(&node); /* bus-off or receive overrun, before the queued frames */
    hb(LIFT_NMT_OPERATIONAL);
    permit(1u);
    cmd_frame(cseq, last_op, last_stop);
    CHECK(hw.applied == LIFT_MOTOR_OFF);
    CHECK((core.faults & LIFT_FAULT_LINK) != 0u);
    traffic(500u, true, true);
    CHECK(!driving());
}

/* ---- NMT: only real changes withdraw --------------------------------------------------------- */

static void test_repeated_nmt_start(void)
{
    setup();
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
    nmt(0x01u); /* a retried START */
    step();
    CHECK(node.permit.valid && driving());
    nmt(0x80u);
    nmt(0x01u); /* a real leave and re-enter */
    CHECK(!node.permit.valid);
    step();
    CHECK(hw.applied == LIFT_MOTOR_OFF);
}

/* ---- M7: status on three transmit slots ------------------------------------------------------- */

static unsigned slots_free;
static unsigned n_tpdo1;
static unsigned n_tpdo2;
static lift_frame_t last_tpdo1;
static lift_frame_t last_tpdo2;

static bool three_slots(void *ctx, const lift_frame_t *f, bool priority)
{
    (void)ctx;
    if (slots_free == 0u || (!priority && slots_free <= 1u)) {
        return false; /* the tracker keeps the last slot for the heartbeat */
    }
    slots_free--;
    if (f->id == 0x190u) {
        n_tpdo1++;
        last_tpdo1 = *f;
    } else if (f->id == 0x290u) {
        n_tpdo2++;
        last_tpdo2 = *f;
    }
    return true;
}

static void test_tpdo2_on_three_slots(void)
{
    uint32_t i;

    setup();
    granted();
    n_tpdo1 = n_tpdo2 = 0u;
    for (i = 0u; i < 1000u; ++i) {
        now++;
        if (now % 50u == 0u) {
            permit(1u);
        }
        if (now % 100u == 0u) {
            hb(LIFT_NMT_OPERATIONAL);
        }
        step();
        slots_free = 3u; /* the previous pass's frames have gone out */
        lift_node_tx(&node, now, three_slots, NULL);
    }
    CHECK(n_tpdo1 >= 9u);
    CHECK(n_tpdo2 == n_tpdo1); /* every status has its diagnostic frame, none repeated */
    CHECK(last_tpdo2.data[0] == LIFT_DIAG_LAYOUT);
    CHECK((last_tpdo2.data[6] & 0x18u) == 0x18u); /* permit valid, link ok */
    CHECK((last_tpdo1.data[1] & 0x18u) == 0u);    /* no phantom end-switch bits */
    CHECK(last_tpdo1.data[2] == 0xFFu && last_tpdo1.data[3] == 0xFFu && (last_tpdo1.data[1] & 0x80u) != 0u);

    /* a latched fault on both frames */
    hw.sup.drive_fault = true;
    step();
    hw.sup.drive_fault = false;
    for (i = 0u; i < 20u; ++i) {
        now++;
        step();
        slots_free = 3u;
        lift_node_tx(&node, now, three_slots, NULL);
    }
    CHECK((last_tpdo1.data[1] & 0x20u) != 0u && last_tpdo1.data[0] == LIFT_STATE_FAULT);
    CHECK(last_tpdo2.data[1] == LIFT_FAULT_DRIVE);

    /* a named stop: homed, standing at stop 1 */
    core.faults = 0u;
    core.homed = true;
    core.home_count = hw.pos.count - (int32_t)(175000u * 1000u / 209200u);
    for (i = 0u; i < 300u; ++i) {
        now++;
        step();
        slots_free = 3u;
        lift_node_tx(&node, now, three_slots, NULL);
    }
    CHECK(last_tpdo1.data[0] == LIFT_STATE_IDLE);
    CHECK((last_tpdo1.data[1] & 0x03u) == 0x03u && last_tpdo1.data[4] == 1u);
    CHECK((last_tpdo1.data[2] | (last_tpdo1.data[3] << 8)) >= 1740 && (last_tpdo1.data[2] | (last_tpdo1.data[3] << 8)) <= 1760);
}

/* ---- transmitted frames ---------------------------------------------------------------------- */

static lift_frame_t sent[16];
static unsigned n_sent;

static bool capture(void *ctx, const lift_frame_t *f, bool priority)
{
    (void)ctx;
    (void)priority;
    if (n_sent < 16u) {
        sent[n_sent++] = *f;
    }
    return true;
}

static void test_tx_frames(void)
{
    lift_hw_t h = fake_hw_bind(&hw);

    now = 0u;
    profile = lift_test_profile();
    lift_core_init(&core, &profile, &h);
    lift_node_init(&node, &oamr_lift_node_config, &core);
    step();
    n_sent = 0u;
    lift_node_tx(&node, now, capture, NULL);
    CHECK(n_sent == 1u && sent[0].id == 0x710u && sent[0].dlc == 1u && sent[0].data[0] == 0x00u);
    n_sent = 0u;
    now += 99u;
    lift_node_tx(&node, now, capture, NULL);
    CHECK(n_sent == 0u); /* PRE-OPERATIONAL: no PDO; heartbeat not due */
    now += 1u;
    lift_node_tx(&node, now, capture, NULL);
    CHECK(n_sent == 1u && sent[0].id == 0x710u && sent[0].data[0] == LIFT_NMT_PRE_OPERATIONAL);
    now += 200u; /* past the standstill time after the reset: not "moving" */
    lift_node_tx(&node, now, capture, NULL); /* heartbeat */
    nmt(0x01u);
    hb(LIFT_NMT_OPERATIONAL);
    step();
    n_sent = 0u;
    now += 1u;
    lift_node_tx(&node, now, capture, NULL);
    CHECK(n_sent == 2u);
    CHECK(sent[0].id == 0x190u && sent[0].dlc == 8u);
    CHECK(sent[0].data[0] == LIFT_STATE_UNHOMED);
    CHECK(sent[0].data[1] == (0x40u | 0x80u)); /* motor power, recovery required; no end-switch bits */
    CHECK(sent[0].data[2] == 0xFFu && sent[0].data[3] == 0xFFu);
    CHECK(sent[0].data[4] == 0xFFu);
    CHECK(sent[0].data[6] == LIFT_RESULT_NONE);
    CHECK(sent[0].data[7] == 0u);
    CHECK(sent[1].id == 0x290u && sent[1].dlc == 8u);
    CHECK(sent[1].data[0] == LIFT_DIAG_LAYOUT);
    CHECK((sent[1].data[6] & 0x02u) != 0u); /* clock ok */
    CHECK((sent[1].data[6] & 0x04u) == 0u); /* duty rest after reset */
    CHECK((sent[1].data[6] & 0x10u) != 0u); /* link ok */
    n_sent = 0u;
    now += 50u;
    lift_node_tx(&node, now, capture, NULL);
    CHECK(n_sent == 0u); /* nothing changed, period not over */
    now += 50u;
    lift_node_tx(&node, now, capture, NULL);
    CHECK(n_sent == 3u && sent[1].id == 0x190u && sent[1].data[7] == 1u); /* heartbeat, then status */
    hw.sup.vs_mv = 0u;
    step();
    n_sent = 0u;
    now += 10u;
    lift_node_tx(&node, now, capture, NULL);
    CHECK(n_sent == 2u && (sent[0].data[1] & 0x40u) == 0u); /* a change goes out after the inhibit time */
}


/* ---- re-check of 21 Dec -------------------------------------------------------------------------- */

static void test_recheck_bus_loss_while_idle(void)
{
    /* M5: a bus loss reported while idle retires the old heartbeat and grant: HOME needs both fresh. */
    setup();
    granted();
    hb(LIFT_NMT_OPERATIONAL);
    lift_node_link_lost(&node);
    step(); /* an idle step */
    now++;
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) != LIFT_RESULT_OK);
    CHECK(!driving());
    hb(LIFT_NMT_OPERATIONAL);
    granted();
    CHECK(cmd(LIFT_OP_START_HOMING, 0u) == LIFT_RESULT_OK);
}

static void test_recheck_tpdo2_under_backpressure(void)
{
    /* M7: only one non-priority slot at each status deadline: the pending TPDO2 gets it, TPDO1 is not
     * repeated, and both keep flowing. */
    uint32_t i;
    uint8_t last_counter = 0xFFu;
    bool counter_ok = true;

    setup();
    granted();
    n_tpdo1 = n_tpdo2 = 0u;
    for (i = 0u; i < 2000u; ++i) {
        now++;
        if (now % 50u == 0u) {
            permit(1u);
        }
        if (now % 100u == 0u) {
            hb(LIFT_NMT_OPERATIONAL);
        }
        step();
        slots_free = (now % 100u == 0u) ? 3u : 0u; /* heartbeat plus one non-priority slot, only at the deadline */
        {
            const unsigned before = n_tpdo1;
            lift_node_tx(&node, now, three_slots, NULL);
            if (n_tpdo1 != before) {
                counter_ok = counter_ok && (uint8_t)(last_counter + 1u) == last_tpdo1.data[7];
                last_counter = last_tpdo1.data[7];
            }
        }
    }
    CHECK(n_tpdo1 >= 5u);
    CHECK(n_tpdo2 + 1u >= n_tpdo1);
    CHECK(counter_ok || n_tpdo1 == 0u);
}

int main(void)
{
    RUN(test_p1_no_permit_since_boot);
    RUN(test_p2_grant_then_command);
    RUN(test_p3_stale_at_200ms);
    RUN(test_p4_withdraw_while_moving);
    RUN(test_p5_expiry_while_moving_rx_before_step);
    RUN(test_p5b_silence_stops_at_200ms);
    RUN(test_p6_boot_change);
    RUN(test_p7_nmt_transition);
    RUN(test_p8_duplicate_does_not_refresh);
    RUN(test_p9_backwards);
    RUN(test_p10_wrong_length);
    RUN(test_p11_no_replay_after_regrant);
    RUN(test_p12_heartbeat_is_not_a_permit);
    RUN(test_old_command_cannot_start_after_regrant);
    RUN(test_h723_bootup_withdraws);
    RUN(test_heartbeat_loss);
    RUN(test_nmt_stop_and_reset);
    RUN(test_first_frame_after_reset_is_baseline);
    RUN(test_tx_frames);
    RUN(test_old_accepted_home_after_regrant);
    RUN(test_heartbeat_deadline_receiver_order);
    RUN(test_non_operational_heartbeat_in_one_pass);
    RUN(test_reset_communication_needs_fresh_heartbeat);
    RUN(test_bus_loss_stops_run);
    RUN(test_repeated_nmt_start);
    RUN(test_tpdo2_on_three_slots);
    RUN(test_recheck_bus_loss_while_idle);
    RUN(test_recheck_tpdo2_under_backpressure);
    return TEST_END();
}
