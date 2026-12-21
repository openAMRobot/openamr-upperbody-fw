/* SPDX-License-Identifier: MIT */
/* Host tests of the CTL-017 node: NMT, heartbeat, LiftCommand classification, status frames and the
 * permit contract vectors P1 to P12 (docs/ctl017_permit_contract.md section 6), frame by frame. */
#include "test_harness.h"

#include "../lift_core/fake_hw.h"
#include "oamr/lift_node.h"
#include "oamr_lift_config.h"

#include <string.h>

static fake_hw_t hw;
static lift_core_t core;
static lift_node_t node;
static uint32_t now;
static uint16_t pseq;
static uint8_t cseq;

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
                cmd_frame(cseq, node.cmd[1], node.cmd[2]);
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
    lift_core_init(&core, &oamr_lift_config, &h, now);
    lift_node_init(&node, &oamr_lift_node_config, &core, now);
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
    lift_core_init(&core, &oamr_lift_config, &h, now);
    lift_node_init(&node, &oamr_lift_node_config, &core, now);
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
    lift_core_init(&core, &oamr_lift_config, &h, now);
    lift_node_init(&node, &oamr_lift_node_config, &core, now);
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
    CHECK(sent[0].data[1] == (0x10u | 0x40u | 0x80u)); /* link ok, motor power, recovery required */
    CHECK(sent[0].data[2] == 0xFFu && sent[0].data[3] == 0xFFu);
    CHECK(sent[0].data[4] == 0xFFu);
    CHECK(sent[0].data[6] == LIFT_RESULT_NONE);
    CHECK(sent[0].data[7] == 0u);
    CHECK(sent[1].id == 0x290u && sent[1].dlc == 8u);
    CHECK((sent[1].data[6] & 0x02u) != 0u); /* clock ok */
    CHECK((sent[1].data[6] & 0x04u) == 0u); /* duty rest after reset */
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
    return TEST_END();
}
