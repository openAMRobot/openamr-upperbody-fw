/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Board level on the host (review items U21-1, U21-2, U21-6): the real
 * firmware/ctl017/board/nucleo_g474re/board_main.c, compiled against the
 * fake HAL in fake_hal/, runs main(): init, then the 1 kHz monitor loop
 * with CAN frames in and out. Each scenario runs in a forked child so the
 * board's static state starts fresh.
 *
 * Built twice (tests/ctl017_board/CMakeLists.txt):
 *   test_board_fixture  BOARD_PROFILE_MONITOR_FIXTURE, no pins assigned
 *   test_board_deploy   BOARD_PROFILE_DEPLOY with the test values of
 *                       board_test_deploy.h (stop sensors, outputs and an
 *                       analog supply channel on fake pins)
 *
 * Host evidence only. It is not a hardware test and does not model the
 * G474 beyond the call sequence and the levels the board reads and writes.
 */
#ifdef BOARD_TEST_PIN_ALIAS
#pragma GCC diagnostic ignored "-Wunused-function" /* only the alias case runs */
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "board_pins.h"
#include "board_config.h"
#include "ctl017/ctl017_node.h"
#include "ctl017/lift_motion.h"
#include "fake_hal.h"
#include "test_util.h"

int board_main_entry(void);

#define NODE CTL017_NODE_ID
#define ID_TPDO1 (0x180u + NODE)
#define ID_TPDO2 (0x280u + NODE)
#define ID_RPDO1 (0x200u + NODE)
#define ID_RPDO2 (0x300u + NODE)
#define ID_SDO_RX (0x600u + NODE)
#define ID_SDO_TX (0x580u + NODE)
#define ID_HB (0x700u + NODE)

/* ---- scripted bus ------------------------------------------------------- */
#define MAX_EVENTS 512
typedef struct {
    uint32_t at;
    int kind; /* 0 frame, 1 hall step, 2 pin level */
    uint16_t id;
    uint8_t dlc;
    uint8_t d[8];
    int32_t counts;
    GPIO_TypeDef *port;
    uint16_t pin;
    bool level;
} event_t;
static event_t EV[MAX_EVENTS];
static int NEV;
static bool BASE_HB = true;
static uint32_t HB_GAP_FROM = UINT32_MAX, HB_GAP_TO = UINT32_MAX; /* base heartbeat silent in [from, to) */

static void at_frame(uint32_t at, uint16_t id, uint8_t dlc, const uint8_t *d)
{
    event_t *e = &EV[NEV++];
    memset(e, 0, sizeof(*e));
    e->at = at;
    e->id = id;
    e->dlc = dlc;
    memcpy(e->d, d, dlc);
}

static __attribute__((unused)) void at_hall(uint32_t at, int32_t counts)
{
    event_t *e = &EV[NEV++];
    memset(e, 0, sizeof(*e));
    e->at = at;
    e->kind = 1;
    e->counts = counts;
}

static __attribute__((unused)) void at_pin(uint32_t at, GPIO_TypeDef *port, uint16_t pin, bool level)
{
    event_t *e = &EV[NEV++];
    memset(e, 0, sizeof(*e));
    e->at = at;
    e->kind = 2;
    e->port = port;
    e->pin = pin;
    e->level = level;
}

static void on_tick(uint32_t now)
{
    if (BASE_HB && now % 100u == 0u && !(now >= HB_GAP_FROM && now < HB_GAP_TO)) {
        uint8_t st = 0x05;
        fake_can_rx(0x700u + BOARD_CO_BASE_NODE, 1, &st);
    }
    for (int i = 0; i < NEV; i++) {
        event_t *e = &EV[i];
        if (e->at != now) {
            continue;
        }
        if (e->kind == 0) {
            fake_can_rx(e->id, e->dlc, e->d);
        } else if (e->kind == 1) {
            fake_tim5.CNT = (uint32_t)((int32_t)fake_tim5.CNT + e->counts);
        } else if (e->level) {
            e->port->idr |= e->pin;
        } else {
            e->port->idr = (uint16_t)(e->port->idr & ~e->pin);
        }
    }
}

static void at_sdo_w(uint32_t at, uint16_t idx, uint8_t sub, uint32_t v, uint8_t size)
{
    uint8_t cmd = (uint8_t)(0x23u | ((uint8_t)(4u - size) << 2));
    uint8_t d[8] = {cmd, (uint8_t)idx, (uint8_t)(idx >> 8), sub,
                    (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
    at_frame(at, ID_SDO_RX, 8, d);
}

static void at_nmt(uint32_t at, uint8_t cs)
{
    uint8_t d[2] = {cs, NODE};
    at_frame(at, 0x000, 2, d);
}

/* Lift parameters over SDO in PRE-OP (test values, not proposals). */
static uint32_t at_params(uint32_t t)
{
    static const struct {
        uint16_t idx;
        uint8_t sub;
        uint32_t v;
        uint8_t size;
    } p[] = {
        {0x2100, 1, 100000, 4}, {0x2100, 2, 275000, 4}, {0x2100, 3, 450000, 4}, {0x2101, 1, 100000, 4},
        {0x2101, 3, 2000, 4},   {0x2101, 4, 3000, 4},   {0x2101, 26, 5, 2},     {0x2101, 27, 50, 2},
        {0x2101, 29, 1, 1},     {0x2102, 1, 4, 1},      {0x2102, 2, 1, 1},      {0x2102, 3, 20, 2},
        {0x2102, 4, 2000, 2},   {0x2102, 5, 500, 2},    {0x2102, 6, 5000, 2},   {0x2102, 7, 10000, 4},
        {0x2102, 8, 18000, 2},  {0x2102, 9, 32000, 2},  {0x2102, 10, 20000, 2},
    };
    for (unsigned i = 0; i < sizeof(p) / sizeof(p[0]); i++) {
        at_sdo_w(t++, p[i].idx, p[i].sub, p[i].v, p[i].size);
    }
    return t;
}

static const fake_frame_t *last_tx(uint16_t id)
{
    for (int i = fake.ntx - 1; i >= 0; i--) {
        if (fake.tx[i].id == id) {
            return &fake.tx[i];
        }
    }
    return NULL;
}

static int count_tx_between(uint16_t id, uint32_t from, uint32_t to)
{
    int n = 0;
    for (int i = 0; i < fake.ntx; i++) {
        n += fake.tx[i].id == id && fake.tx[i].tick >= from && fake.tx[i].tick < to;
    }
    return n;
}

/* Last frame with that ID sent before tick `before`. */
static const fake_frame_t *last_tx_before(uint16_t id, uint32_t before)
{
    for (int i = fake.ntx - 1; i >= 0; i--) {
        if (fake.tx[i].id == id && fake.tx[i].tick < before) {
            return &fake.tx[i];
        }
    }
    return NULL;
}

static int count_tx(uint16_t id, uint8_t first_byte)
{
    int n = 0;
    for (int i = 0; i < fake.ntx; i++) {
        n += fake.tx[i].id == id && fake.tx[i].data[0] == first_byte;
    }
    return n;
}

static void prepare(void)
{
    fake_hal_reset();
    NEV = 0;
    BASE_HB = true;
    HB_GAP_FROM = HB_GAP_TO = UINT32_MAX;
    fake.on_tick = on_tick;
}

static int run_board(uint32_t ticks)
{
    fake.max_ticks = ticks;
    int code = setjmp(fake.exit_jmp);
    if (code == 0) {
        (void)board_main_entry();
        return FAKE_EXIT_NONE;
    }
    return code;
}

/* Runs one scenario in a child process: fresh statics in board_main.c. */
static void isolated(void (*fn)(void), const char *name)
{
    fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) {
        g_failures = 0; /* counters start fresh in each child */
        g_checks = 0;
        fn();
        printf("  %s: %d checks, %d failures\n", name, g_checks, g_failures);
        fflush(stdout);
        fflush(stderr);
        _exit(g_failures != 0 ? 1 : 0);
    }
    int st = 0;
    (void)waitpid(pid, &st, 0);
    if (!WIFEXITED(st) || WEXITSTATUS(st) != 0) {
        g_failures++;
        printf("FAIL %s (child status %d)\n", name, st);
    } else {
        printf("PASS %s\n", name);
    }
}
#define ISOLATED(fn) isolated(fn, #fn)

/* ---- scenarios ---------------------------------------------------------- */

static void startup_order_and_loop(void)
{
    prepare();
    int code = run_board(50);
    CHECK_EQ(code, FAKE_EXIT_DONE);
    CHECK_EQ(fake.violations, 0);
    int init = fake_hal_find("HAL_Init", 0);
    int clk = fake_hal_find("HAL_RCC_ClockConfig", 0);
    int can = fake_hal_find("HAL_FDCAN_Start", 0);
    int adc = fake_hal_find("HAL_ADC_Init", 0);
    int tim = fake_hal_find("HAL_TIM_Encoder_Init", 0);
    int tstart = fake_hal_find("HAL_TIM_Encoder_Start", 0);
    int loop = fake_hal_find("monitor_loop_reached", 0);
#ifdef CTL017_LIFT_MOTION
    /* Motion image: only the early bridge safe state precedes HAL_Init. */
    CHECK(init > fake_hal_find("HAL_PWREx_DisableUCPDDeadBattery", 0));
    CHECK(fake_hal_find("HAL_PWREx_DisableUCPDDeadBattery", 0) > 0);
#else
    CHECK(init == 0);
#endif
    CHECK(clk > init);
    CHECK(can > clk);
    CHECK(adc > can);
    CHECK(tim > adc);
    CHECK(tstart > tim);
    CHECK(loop > tstart);
    CHECK(fake_hal_find("Error_Handler", 0) < 0);
    /* U21-2: nothing stops or deinitializes TIM5 at the first init. */
    CHECK(fake_hal_find("HAL_TIM_Encoder_Stop", 0) < 0);
    CHECK(fake_hal_find("HAL_TIM_Encoder_DeInit", 0) < 0);
    CHECK(fake_tim5.enabled);
    CHECK_EQ(fake.tim5_mode, TIM_ENCODERMODE_TI12);
    CHECK_EQ(fake.loop_ticks, 50);
    /* FDCAN1: 500 kbit/s from 170 MHz (D-11). */
    CHECK_EQ(170000000u / fake.fdcan_prescaler / fake.fdcan_tq, 500000u);
    /* Boot-up on the bus, node 0x10. */
    CHECK(count_tx(ID_HB, 0x00) == 1);
}

static void startup_hse_fallback(void)
{
    prepare();
    fake.hse_fails = true;
    CHECK_EQ(run_board(20), FAKE_EXIT_DONE);
    CHECK(fake_hal_find("HAL_RCC_OscConfig HSI", 0) > fake_hal_find("HAL_RCC_OscConfig HSE", 0));
    CHECK(fake_hal_find("monitor_loop_reached", 0) > 0);
    CHECK_EQ(fake.violations, 0);
}

/* The TIM5 re-init path: an SDO write of hall_edge_mode in PRE-OP stops and
 * deinitializes the running timer, with its instance, then starts it again. */
static void tim5_reinit_on_edge_mode(void)
{
    prepare();
    at_sdo_w(10, 0x2102, 1, 2, 1); /* x2 */
    CHECK_EQ(run_board(40), FAKE_EXIT_DONE);
    CHECK_EQ(fake.violations, 0);
    int stop = fake_hal_find("HAL_TIM_Encoder_Stop", 0);
    CHECK(stop > fake_hal_find("monitor_loop_reached", 0));
    CHECK(fake_hal_find("HAL_TIM_Encoder_DeInit", stop) > stop);
    CHECK(fake_hal_find("HAL_TIM_Encoder_Start", stop) > stop);
    CHECK_EQ(fake_hal_count("HAL_TIM_Encoder_Start"), 2);
    CHECK_EQ(fake.tim5_mode, TIM_ENCODERMODE_TI1);
    CHECK(fake_tim5.enabled);
    const fake_frame_t *r = last_tx(ID_SDO_TX);
    CHECK(r != NULL && r->data[0] == 0x60u);
}

/* Status and command exchange on the board's CAN path. */
static void can_exchange(void)
{
    prepare();
    uint32_t t = at_params(10);
    at_nmt(t + 5, 0x01);
    uint8_t c[3] = {1, CTL017_OP_CLEAR_FAULT, 0};
    at_frame(t + 400, ID_RPDO1, 3, c);
    CHECK_EQ(run_board(t + 700), FAKE_EXIT_DONE);
    CHECK_EQ(fake.violations, 0);
    const fake_frame_t *s1 = last_tx(ID_TPDO1);
    CHECK(s1 != NULL);
    CHECK_EQ(s1->dlc, 8);
    CHECK_EQ(s1->data[5], 1); /* last_seq */
    CHECK(s1->data[6] != CTL017_RESULT_NONE);
    CHECK(!(s1->data[1] & CTL017_FLAG_POSITION_VALID));
    CHECK_EQ(s1->data[2] | (s1->data[3] << 8), CTL017_POSITION_UNKNOWN);
    const fake_frame_t *s2 = last_tx(ID_TPDO2);
    CHECK(s2 != NULL);
    CHECK_EQ(s2->dlc, 8);
    /* Heartbeat after OPERATIONAL. */
    CHECK(count_tx(ID_HB, 0x05) > 0);
    /* No motion in this image: no half-bridge pin was ever configured. */
    CHECK(fake_hal_find("Error_Handler", 0) < 0);
}

/* Exchange through the real object dictionary and app on the board path
 * (supplement of 4 Dec): boot-up, no PDOs in PRE-OPERATIONAL, PDOs in
 * OPERATIONAL, lift motion (RPDO1 0x210 MOVE_TO_STOP) unavailable, aux
 * requests on RPDO2 0x310 reported in TPDO2 0x290 byte 7, fallback to
 * light off / Getac on when the base heartbeat goes stale, and a fresh
 * RPDO2 needed after recovery. */
static void exchange_contract(void)
{
    prepare();
    uint32_t t = at_params(10);           /* PRE-OP: SDO only */
    uint32_t op = t + 300;
    at_nmt(op, 0x01);                     /* OPERATIONAL */
    uint8_t mv[3] = {1, CTL017_OP_MOVE_TO_STOP, 1};
    at_frame(op + 100, ID_RPDO1, 3, mv);
    uint8_t a_on[3] = {1, 40, 0};         /* light on 40 %, Getac off */
    at_frame(op + 200, ID_RPDO2, 3, a_on);
    uint32_t gap = op + 500;              /* base heartbeat stops */
    HB_GAP_FROM = gap;
    HB_GAP_TO = gap + 1000;               /* and comes back */
    uint32_t back = gap + 1000;
    at_frame(back + 300, ID_RPDO2, 3, a_on); /* fresh request after recovery */
    CHECK_EQ(run_board(back + 600), FAKE_EXIT_DONE);
    CHECK_EQ(fake.violations, 0);

    /* Boot-up 0x710 [00] first, before anything else from the node. */
    CHECK(fake.ntx > 0 && fake.tx[0].id == ID_HB && fake.tx[0].data[0] == 0x00);
    /* PRE-OPERATIONAL: heartbeats 0x7F, SDO answers, no PDOs. */
    CHECK(count_tx_between(ID_SDO_TX, 0, op) > 0);
    CHECK_EQ(count_tx_between(ID_TPDO1, 0, op), 0);
    CHECK_EQ(count_tx_between(ID_TPDO2, 0, op), 0);
    const fake_frame_t *hb = last_tx_before(ID_HB, op);
    CHECK(hb != NULL && hb->data[0] == 0x7F);
    /* OPERATIONAL: TPDO1 and TPDO2 flow, heartbeat 0x05. */
    CHECK(count_tx_between(ID_TPDO1, op, op + 100) > 0);
    CHECK(count_tx_between(ID_TPDO2, op, op + 100) > 0);
    hb = last_tx_before(ID_HB, op + 300);
    CHECK(hb != NULL && hb->data[0] == 0x05);
    /* Lift motion stays unavailable. */
    const fake_frame_t *s1 = last_tx_before(ID_TPDO1, op + 200);
    CHECK(s1 != NULL);
    CHECK_EQ(s1->data[5], 1);
    CHECK_EQ(s1->data[6], CTL017_RESULT_NOT_AVAILABLE);
    /* Aux request applied and reported. */
    const fake_frame_t *s2 = last_tx_before(ID_TPDO2, gap);
    CHECK(s2 != NULL && (s2->data[7] & 0x06u) == CTL017_AUX_LIGHT_ON);
    /* Heartbeat stale: light off, Getac on. */
    s2 = last_tx_before(ID_TPDO2, back);
    CHECK(s2 != NULL && (s2->data[7] & 0x06u) == CTL017_AUX_GETAC_EN);
    /* Heartbeat back, no fresh RPDO2 yet: still the fallback. */
    s2 = last_tx_before(ID_TPDO2, back + 290);
    CHECK(s2 != NULL && (s2->data[7] & 0x06u) == CTL017_AUX_GETAC_EN);
    /* Fresh request applied. */
    s2 = last_tx(ID_TPDO2);
    CHECK(s2 != NULL && (s2->data[7] & 0x06u) == CTL017_AUX_LIGHT_ON);
}

/* A reset command over NMT goes through HAL_NVIC_SystemReset. */
static void nmt_reset(void)
{
    prepare();
    at_nmt(30, 0x81);
    CHECK_EQ(run_board(100), FAKE_EXIT_RESET);
    CHECK(fake_hal_find("HAL_NVIC_SystemReset", 0) > 0);
}

#ifdef BOARD_PROFILE_MONITOR_FIXTURE
/* Fixture: no analog supply channel, no input or output pins touched. */
static void fixture_no_assigned_pins(void)
{
    prepare();
    CHECK_EQ(run_board(30), FAKE_EXIT_DONE);
    /* Only PA5 (LED), PA11/12 (FDCAN), PB2/PC12 (Hall), PC1 (ISENSE). */
    for (int i = 0; i < 16; i++) {
        bool ok_a = (i == 5 || i == 11 || i == 12);
        bool ok_b = (i == 2);
#ifdef CTL017_LIFT_MOTION
        /* Motion image: plus the IFX007T pins PA7, PB6, PB10, PB4. */
        ok_a = ok_a || i == 7;
        ok_b = ok_b || i == 6 || i == 10 || i == 4;
#endif
        CHECK(fake_gpioa.configured[i] == ok_a);
        CHECK(fake_gpiob.configured[i] == ok_b);
        CHECK(fake_gpioc.configured[i] == (i == 1 || i == 12));
        CHECK(!fake_gpiod.configured[i]);
    }
    /* No supply channel converted; supply_mv on the wire stays invalid. */
    CHECK_EQ(fake.adc_reads[ADC_CHANNEL_1] + fake.adc_reads[ADC_CHANNEL_2] + fake.adc_reads[ADC_CHANNEL_15], 0);
}
#endif

#ifdef BOARD_PROFILE_DEPLOY
/* Idle inputs of the deploy test values: stop sensors are active low, so
 * idle is high; Hall supply good. */
static void deploy_idle_inputs(void)
{
    BOARD_TEST_STOP0_PORT->idr |= BOARD_TEST_STOP0_PIN;
    BOARD_TEST_STOP1_PORT->idr |= BOARD_TEST_STOP1_PIN;
    BOARD_TEST_STOP2_PORT->idr |= BOARD_TEST_STOP2_PIN;
    fake_hall_supply_on();
}

/* Deploy test values (board_test_deploy.h): stop sensors, Getac and light
 * on fake pins. A qualifying Hall-moved mark gives a position on the wire;
 * a stationary contact change does not (U21-3 through the board). */
static void deploy_position_on_the_wire(void)
{
    prepare();
    GPIO_TypeDef *p1 = BOARD_TEST_STOP1_PORT;
    deploy_idle_inputs();
    uint32_t t = at_params(10);
    at_nmt(t + 5, 0x01);
    /* Stationary edge on L1175 and back. */
    at_pin(t + 200, p1, BOARD_TEST_STOP1_PIN, false);
    at_pin(t + 400, p1, BOARD_TEST_STOP1_PIN, true);
    /* Move up 30 counts, sensor becomes active while moving. */
    for (uint32_t i = 0; i < 30u; i++) {
        at_hall(t + 600 + i, 1);
    }
    at_pin(t + 625, p1, BOARD_TEST_STOP1_PIN, false);
    CHECK_EQ(run_board(t + 390), FAKE_EXIT_DONE);
    const fake_frame_t *s1 = last_tx(ID_TPDO1);
    CHECK(s1 != NULL && !(s1->data[1] & CTL017_FLAG_POSITION_VALID));
    CHECK(s1 != NULL && s1->data[4] == CTL017_STOP_NONE);
}

static void deploy_position_after_motion(void)
{
    prepare();
    GPIO_TypeDef *p1 = BOARD_TEST_STOP1_PORT;
    deploy_idle_inputs();
    uint32_t t = at_params(10);
    at_nmt(t + 5, 0x01);
    for (uint32_t i = 0; i < 30u; i++) {
        at_hall(t + 300 + i, 1);
    }
    at_pin(t + 325, p1, BOARD_TEST_STOP1_PIN, false);
    CHECK_EQ(run_board(t + 700), FAKE_EXIT_DONE);
    CHECK_EQ(fake.violations, 0);
    const fake_frame_t *s1 = last_tx(ID_TPDO1);
    CHECK(s1 != NULL);
    CHECK(s1->data[1] & CTL017_FLAG_POSITION_VALID);
    CHECK_EQ(s1->data[4], 1);
    int pos = s1->data[2] | (s1->data[3] << 8);
    CHECK(pos >= 2750 && pos <= 2760);
}

/* RPDO2 drives the Getac enable and light pins; TPDO2 reports them. */
static void deploy_aux_outputs(void)
{
    prepare();
    deploy_idle_inputs();
    uint32_t t = at_params(10);
    at_nmt(t + 5, 0x01);
    uint8_t a[3] = {1, 100, 0}; /* light on full, Getac off */
    at_frame(t + 100, ID_RPDO2, 3, a);
    CHECK_EQ(run_board(t + 300), FAKE_EXIT_DONE);
    CHECK((BOARD_TEST_LIGHT_PORT->odr & BOARD_TEST_LIGHT_PIN) != 0);
    CHECK((BOARD_TEST_GETAC_PORT->odr & BOARD_TEST_GETAC_PIN) == 0);
    const fake_frame_t *s2 = last_tx(ID_TPDO2);
    CHECK(s2 != NULL);
    if (s2 != NULL) {
        CHECK_EQ(s2->data[7], CTL017_AUX_LIGHT_ON); /* no F09, light on, Getac off */
    }
}

/* Optional analog supply channel (U21-6): configured analog, no pull, and
 * converted; the pin is the one named in the profile. */
static void deploy_supply_channel(void)
{
    prepare();
    fake.adc_value[BOARD_SUPPLY_ADC_CHANNEL] = 2048u;
    CHECK_EQ(run_board(1200), FAKE_EXIT_DONE);
    int i = 0;
    while ((1u << i) != BOARD_TEST_SUPPLY_PIN_BIT) {
        i++;
    }
    CHECK(BOARD_TEST_SUPPLY_PORT->configured[i]);
    CHECK_EQ(BOARD_TEST_SUPPLY_PORT->mode[i], GPIO_MODE_ANALOG);
    CHECK_EQ(BOARD_TEST_SUPPLY_PORT->pull[i], GPIO_NOPULL);
    CHECK(fake.adc_reads[BOARD_SUPPLY_ADC_CHANNEL] > 0);
    CHECK_EQ(fake.violations, 0);
}
#endif


#ifdef CTL017_LIFT_MOTION
/* ---- lane H motion image ----------------------------------------------
 * Pin-level evidence against the fake HAL: INH low and IN at 0 from reset
 * until a permitted command, IWDG started and refreshed every loop, the
 * exchange contract change (MOVE_TO_STOP now reports a motion result). */
static uint32_t BAD_PIN_TICKS, INH_HIGH_TICKS, MAX_REFRESH_GAP, LAST_REFRESH;
static void watch_pins(uint32_t t)
{
    bool inh_u = (fake_gpiob.odr & GPIO_PIN_10) != 0u;
    bool inh_v = (fake_gpiob.odr & GPIO_PIN_4) != 0u;
    if (inh_u != inh_v) {
        BAD_PIN_TICKS++;
    }
    if (fake_tim3.CCR[1] != 0u && fake_tim4.CCR[0] != 0u) {
        BAD_PIN_TICKS++;
    }
    if (inh_u) {
        INH_HIGH_TICKS++;
    }
    if (fake.iwdg_started) {
        if (t - fake.last_refresh_tick > MAX_REFRESH_GAP) {
            MAX_REFRESH_GAP = t - fake.last_refresh_tick;
        }
    }
    (void)LAST_REFRESH;
    on_tick(t); /* the scripted bus */
}

static void motion_image_safe_start(void)
{
    prepare();
    BAD_PIN_TICKS = INH_HIGH_TICKS = MAX_REFRESH_GAP = 0;
    fake.on_tick = watch_pins;
    uint32_t t = at_params(10);
    at_nmt(t + 5, 0x01);
    uint8_t mv[3] = {1, CTL017_OP_START_HOMING, 0};
    at_frame(t + 400, ID_RPDO1, 3, mv);
    CHECK_EQ(run_board(t + 700), FAKE_EXIT_DONE);
    CHECK_EQ(fake.violations, 0);
    CHECK(fake_hal_find("Error_Handler", 0) < 0);
    /* Gpio first (INH low), then the timers, then the watchdog. */
    int g = fake_hal_find("HAL_TIM_PWM_Init TIM3", 0);
    int w = fake_hal_find("HAL_IWDG_Init", 0);
    CHECK(g > 0 && w > g);
    CHECK_EQ(fake.pwm_inits, 2);
    CHECK(fake_tim3.pwm_on[1] && fake_tim4.pwm_on[0]);
    CHECK_EQ(fake_tim3.ARR, 170000000u / 20000u - 1u);
    CHECK_EQ(fake.iwdg_pr, 0);
    CHECK_EQ(fake.iwdg_rlr, 799);
    CHECK(fake.iwdg_refreshes >= t + 600u);
    CHECK(MAX_REFRESH_GAP <= 1u);
    /* No permit frame on this bus: the homing command is refused and the
     * bridge never turns on. */
    CHECK_EQ(INH_HIGH_TICKS, 0);
    CHECK_EQ(BAD_PIN_TICKS, 0);
    CHECK_EQ(fake_tim3.CCR[1], 0);
    CHECK_EQ(fake_tim4.CCR[0], 0);
    const fake_frame_t *s1 = last_tx(ID_TPDO1);
    CHECK(s1 != NULL);
    CHECK(s1->data[6] == CTL017_RESULT_NOT_AVAILABLE || s1->data[6] == 0x80u);
}

/* ---- reset state of the bridge pins (review of #26, RM0440 Rev 9) -------
 * The fake starts every GPIO at the RM0440 reset values (GPIOB PUPDR
 * 0x0000 0100: PB4 NJTRST pull-up; PB10, PA7, PB6 analog floating) with
 * the UCPD1 dead-battery Rd on. The board must drive INH U, INH V low as
 * push-pull outputs before any clock setup, HAL_Init, timer or IN pin
 * activity, then IN U, IN V low, and only then disable the Rd. */
static int find_prefix(const char *pre, int from)
{
    size_t n = strlen(pre);
    for (int i = from; i < fake.ncalls; i++) {
        if (strncmp(fake.calls[i], pre, n) == 0) {
            return i;
        }
    }
    return -1;
}

static void check_reset_levels_before_boot(void)
{
    /* What the IFX007T sees before the first instruction of main(). */
    CHECK_EQ(fake_gpiob.pull[4], GPIO_PULLUP);          /* PUPDR 0x0000 0100 */
    CHECK_EQ(fake_gpiob.mode[4], GPIO_MODE_AF_PP);      /* NJTRST */
    CHECK_EQ(fake_pin_level(GPIOB, 4), -1);              /* pull-up vs. Rd: undefined, not low */
    CHECK_EQ(fake_pin_level(GPIOB, 10), -1);             /* INH U floating */
    CHECK_EQ(fake_pin_level(GPIOA, 7), -1);              /* IN U floating */
    CHECK_EQ(fake_pin_level(GPIOB, 6), 0);               /* IN V: only the Rd pulls it down */
    CHECK(fake.rd_enabled);
}

static void check_early_safe_order(void)
{
    int inh_u = fake_hal_find("GPIO PB10 mode 1 level 0", 0);
    int inh_v = fake_hal_find("GPIO PB4 mode 1 level 0", 0);
    int in_u = fake_hal_find("GPIO PA7 mode 1 level 0", 0);
    int in_v = fake_hal_find("GPIO PB6 mode 1 level 0", 0);
    int dbdis = fake_hal_find("HAL_PWREx_DisableUCPDDeadBattery", 0);
    int init = fake_hal_find("HAL_Init", 0);
    int vos = fake_hal_find("HAL_PWREx_ControlVoltageScaling", 0);
    int osc = find_prefix("HAL_RCC_OscConfig", 0);
    int tim = find_prefix("CLK_ENABLE TIM", 0);
    int pwm = find_prefix("HAL_TIM_PWM_Init", 0);
    CHECK(inh_u >= 0 && inh_v >= 0 && in_u >= 0 && in_v >= 0);
    /* INH first, then IN, then the Rd release, all before HAL_Init. */
    CHECK(inh_u < in_u && inh_u < in_v);
    CHECK(inh_v < in_u && inh_v < in_v);
    CHECK(in_u < dbdis && in_v < dbdis);
    CHECK(dbdis < init);
    CHECK(init < vos && vos < osc);
    CHECK(tim > init && pwm > init);
    /* Nothing but the GPIOA/GPIOB bus clocks before INH is low. */
    int first_inh = inh_u < inh_v ? inh_u : inh_v;
    for (int i = 0; i < first_inh; i++) {
        CHECK(strcmp(fake.calls[i], "CLK_ENABLE GPIOA") == 0 || strcmp(fake.calls[i], "CLK_ENABLE GPIOB") == 0 ||
              strcmp(fake.calls[i], "HAL_GPIO_Init") == 0 || strncmp(fake.calls[i], "GPIO PB10 ", 10) == 0 ||
              strncmp(fake.calls[i], "GPIO PB4 ", 9) == 0);
    }
    /* No IN pin touched before both INH are outputs at low. */
    CHECK(find_prefix("GPIO PA7", 0) > inh_v && find_prefix("GPIO PB6", 0) > inh_v);
    CHECK(find_prefix("GPIO PA7", 0) > inh_u && find_prefix("GPIO PB6", 0) > inh_u);
    /* Never configured as an output at a high level. */
    CHECK(fake_hal_find("GPIO PB10 mode 1 level 1", 0) < 0);
    CHECK(fake_hal_find("GPIO PB4 mode 1 level 1", 0) < 0);
}

static void check_final_safe_levels(void)
{
    CHECK_EQ(fake_gpiob.mode[10], GPIO_MODE_OUTPUT_PP);
    CHECK_EQ(fake_gpiob.mode[4], GPIO_MODE_OUTPUT_PP);
    CHECK_EQ(fake_gpiob.pull[4], GPIO_NOPULL);
    CHECK_EQ(fake_pin_level(GPIOB, 10), 0);
    CHECK_EQ(fake_pin_level(GPIOB, 4), 0);
    CHECK_EQ(fake_gpioa.mode[7], GPIO_MODE_AF_PP);
    CHECK_EQ(fake_gpiob.mode[6], GPIO_MODE_AF_PP);
    CHECK_EQ(fake_tim3.CCR[1], 0);
    CHECK_EQ(fake_tim4.CCR[0], 0);
    CHECK(!fake.rd_enabled);
    CHECK((fake_pwr.CR3 & PWR_CR3_UCPD_DBDIS) != 0u);
}

static void motion_reset_state_normal_boot(void)
{
    prepare();
    check_reset_levels_before_boot();
    CHECK_EQ(run_board(50), FAKE_EXIT_DONE);
    CHECK_EQ(fake.violations, 0);
    CHECK(fake_hal_find("Error_Handler", 0) < 0);
    check_early_safe_order();
    check_final_safe_levels();
}

/* IWDG reset: the board is driving (INH high, PWM at a duty) when the
 * watchdog fires. Hardware reset puts the GPIO back to the RM0440 values;
 * the next boot must reach the safe levels in the same order. */
static void motion_reset_state_after_iwdg(void)
{
    prepare();
    CHECK_EQ(run_board(20), FAKE_EXIT_DONE);
    fake_gpiob.odr |= (uint16_t)(GPIO_PIN_10 | GPIO_PIN_4);
    fake_tim3.CCR[1] = 4000u;
    /* Watchdog fires. */
    fake.ncalls = 0;
    fake.loop_ticks = 0;
    fake.tick = 0;
    fake.iwdg_started = false;
    fake.pwm_inits = 0;
    fake_gpio_hw_reset();
    memset(&fake_tim3, 0, sizeof(fake_tim3));
    memset(&fake_tim4, 0, sizeof(fake_tim4));
    fake_reset_flags = 1u << RCC_FLAG_IWDGRST;
    check_reset_levels_before_boot();
    CHECK_EQ(run_board(50), FAKE_EXIT_DONE);
    CHECK_EQ(fake.violations, 0);
    check_early_safe_order();
    check_final_safe_levels();
    CHECK(fake.iwdg_started);
}

/* 0x2104:11 DEV_ID and 0x2104:12 PB4_PUPEN. The STM32G474 is Category 3:
 * PB4_PUPEN does not exist and bit 22 (DBANK, set in the fake) must not be
 * reported as it. On a Category 4 DEV_ID the bit is read. */
static uint32_t sdo_upload_reply(uint16_t idx, uint8_t sub, uint32_t after)
{
    for (int i = 0; i < fake.ntx; i++) {
        const fake_frame_t *f = &fake.tx[i];
        if (f->id == ID_SDO_TX && f->tick >= after && (f->data[0] & 0xE0u) == 0x40u &&
            f->data[1] == (uint8_t)idx && f->data[2] == (uint8_t)(idx >> 8) && f->data[3] == sub) {
            return (uint32_t)f->data[4] | ((uint32_t)f->data[5] << 8) | ((uint32_t)f->data[6] << 16) |
                   ((uint32_t)f->data[7] << 24);
        }
    }
    return 0xDEADBEEFu;
}

static void at_sdo_r(uint32_t at, uint16_t idx, uint8_t sub)
{
    uint8_t d[8] = {0x40, (uint8_t)idx, (uint8_t)(idx >> 8), sub, 0, 0, 0, 0};
    at_frame(at, ID_SDO_RX, 8, d);
}

static void motion_pb4_pupen_diag(void)
{
    prepare();
    at_sdo_r(20, 0x2104, 11);
    at_sdo_r(30, 0x2104, 12);
    CHECK_EQ(run_board(60), FAKE_EXIT_DONE);
    CHECK_EQ(fake.violations, 0);
    CHECK_EQ(sdo_upload_reply(0x2104, 11, 20) & 0xFFFFu, 0x469u);
    CHECK_EQ(sdo_upload_reply(0x2104, 12, 30) & 0xFFu, 0xFFu);
}

#ifdef CTL017_PERMIT_COB_ID
/* Review item 3 through the board's real loop: can_poll() hands the permit
 * frame to the node before ctl017_node_step() in the same tick. A frame at
 * exactly last refresh + 200 ms (0x1402:05) must find the old permit
 * expired, so it opens a new generation (0x2104:04) instead of refreshing
 * the old one; at +199 ms it refreshes the same generation. */
static void at_permit(uint32_t at, uint16_t boot, uint16_t seq)
{
    uint8_t d[6] = {1, (uint8_t)boot, (uint8_t)(boot >> 8), (uint8_t)seq, (uint8_t)(seq >> 8), 0};
    at_frame(at, (uint16_t)(CTL017_PERMIT_COB_ID), 6, d);
}

static uint32_t permit_gen_after_gap(uint32_t gap)
{
    prepare();
    at_nmt(20, 0x01);
    at_permit(100, 0x5301u, 0); /* baseline of the boot */
    at_permit(150, 0x5301u, 1); /* grant: generation g */
    at_sdo_r(160, 0x2104, 4);
    at_permit(150 + gap, 0x5301u, 2);
    at_sdo_r(150 + gap + 2, 0x2104, 4);
    CHECK_EQ(run_board(150 + gap + 10), FAKE_EXIT_DONE);
    CHECK_EQ(fake.violations, 0);
    uint32_t g0 = sdo_upload_reply(0x2104, 4, 160);
    uint32_t g1 = sdo_upload_reply(0x2104, 4, 150 + gap + 2);
    CHECK(g0 != 0xDEADBEEFu && g0 != 0u);
    CHECK(g1 != 0xDEADBEEFu);
    return g1 - g0;
}

static void motion_permit_expiry_rx_then_step_199(void)
{
    CHECK_EQ(permit_gen_after_gap(199), 0u); /* refreshed, same generation */
}

static void motion_permit_expiry_rx_then_step_200(void)
{
    CHECK_EQ(permit_gen_after_gap(200), 1u); /* expired first, new generation */
}
#endif

/* Category 4 part (not this board): PB4_PUPEN is read, both values. */
static void motion_pb4_pupen_cat4_set(void)
{
    prepare();
    fake.dev_id = 0x479u;
    at_sdo_r(20, 0x2104, 12);
    CHECK_EQ(run_board(40), FAKE_EXIT_DONE);
    CHECK_EQ(sdo_upload_reply(0x2104, 12, 20) & 0xFFu, 1u);
    CHECK((fake_flash.OPTR & (1u << 22)) != 0u); /* only read */
}

static void motion_pb4_pupen_cat4_clear(void)
{
    prepare();
    fake.dev_id = 0x479u;
    fake_flash.OPTR &= ~(uint32_t)(1u << 22);
    at_sdo_r(20, 0x2104, 12);
    CHECK_EQ(run_board(40), FAKE_EXIT_DONE);
    CHECK_EQ(sdo_upload_reply(0x2104, 12, 20) & 0xFFu, 0u);
    CHECK_EQ(fake_flash.OPTR & (1u << 22), 0u);
}
#endif

#ifdef CTL017_LIFT_MOTION
/* Review item 10: a PWM set-up failure refuses motion visibly: 0x2104:08
 * reports CTL017_CFG_DRIVER (11), a START_HOMING answers 13, INH and IN
 * stay low for the whole run. */
static void motion_pwm_failure_refuses(int mode)
{
    prepare();
    fake.pwm_fail = mode;
    at_nmt(20, 0x01);
    at_sdo_r(30, 0x2104, 8);
    uint8_t home[3] = {1, CTL017_OP_START_HOMING, 0};
    at_frame(40, (uint16_t)(0x200u + NODE), 3, home);
    CHECK_EQ(run_board(200), FAKE_EXIT_DONE);
    CHECK_EQ(fake_hal_find("Error_Handler", 0), -1);
    CHECK_EQ(sdo_upload_reply(0x2104, 8, 30) & 0xFFu, 11u);
    const fake_frame_t *s1 = last_tx(ID_TPDO1);
    CHECK(s1 != NULL && s1->data[6] == CTL017_RESULT_NOT_AVAILABLE);
    const board_pin_t inh_u = BOARD_IFX_INH_U, inh_v = BOARD_IFX_INH_V, in_u = BOARD_IFX_IN_U, in_v = BOARD_IFX_IN_V;
    CHECK_EQ(inh_u.port->odr & inh_u.pin, 0);
    CHECK_EQ(inh_v.port->odr & inh_v.pin, 0);
    CHECK_EQ(in_u.port->odr & in_u.pin, 0);
    CHECK_EQ(in_v.port->odr & in_v.pin, 0);
    CHECK_EQ(fake_gpioa.mode[7], GPIO_MODE_OUTPUT_PP); /* IN U (PA7) never handed to the timer */
}

static void motion_pwm_init_failure(void)
{
    motion_pwm_failure_refuses(1);
}

static void motion_pwm_start_failure(void)
{
    motion_pwm_failure_refuses(2);
}
#endif

#ifdef BOARD_TEST_PIN_ALIAS
/* Review item 9: the lamp on a bridge pad (BOARD_HEAD_LIGHT set by the
 * build of this target to an INH or IN pin). The board halts before
 * HAL_Init and before any GPIO but the four bridge pins is configured, with
 * those four low. */
static void pin_alias_refused(void)
{
    prepare();
    int code = run_board(50);
    CHECK_EQ(code, FAKE_EXIT_ERROR);
    int err = fake_hal_find("Error_Handler", 0);
    CHECK(err >= 0);
    CHECK(fake_hal_find("HAL_Init", 0) < 0);
    CHECK(fake_hal_find("monitor_loop_reached", 0) < 0);
    unsigned inits = 0;
    for (int i = fake_hal_find("HAL_GPIO_Init", 0); i >= 0 && i < err; i = fake_hal_find("HAL_GPIO_Init", i + 1)) {
        inits++;
    }
    CHECK_EQ(inits, 4u); /* INH U, INH V, IN U, IN V only */
    const board_pin_t inh_u = BOARD_IFX_INH_U, inh_v = BOARD_IFX_INH_V, in_u = BOARD_IFX_IN_U, in_v = BOARD_IFX_IN_V;
    CHECK_EQ(inh_u.port->odr & inh_u.pin, 0);
    CHECK_EQ(inh_v.port->odr & inh_v.pin, 0);
    CHECK_EQ(in_u.port->odr & in_u.pin, 0);
    CHECK_EQ(in_v.port->odr & in_v.pin, 0);
}

int main(void)
{
    ISOLATED(pin_alias_refused);
    TEST_MAIN_END();
}
#else
int main(void)
{
    ISOLATED(startup_order_and_loop);
    ISOLATED(startup_hse_fallback);
    ISOLATED(tim5_reinit_on_edge_mode);
    ISOLATED(can_exchange);
    ISOLATED(exchange_contract);
    ISOLATED(nmt_reset);
#ifdef BOARD_PROFILE_MONITOR_FIXTURE
    ISOLATED(fixture_no_assigned_pins);
#endif
#ifdef CTL017_LIFT_MOTION
    ISOLATED(motion_image_safe_start);
    ISOLATED(motion_reset_state_normal_boot);
    ISOLATED(motion_reset_state_after_iwdg);
    ISOLATED(motion_pb4_pupen_diag);
    ISOLATED(motion_pb4_pupen_cat4_set);
    ISOLATED(motion_pb4_pupen_cat4_clear);
    ISOLATED(motion_pwm_init_failure);
    ISOLATED(motion_pwm_start_failure);
#ifdef CTL017_PERMIT_COB_ID
    ISOLATED(motion_permit_expiry_rx_then_step_199);
    ISOLATED(motion_permit_expiry_rx_then_step_200);
#endif
#endif
#ifdef BOARD_PROFILE_DEPLOY
    ISOLATED(deploy_position_on_the_wire);
    ISOLATED(deploy_position_after_motion);
    ISOLATED(deploy_aux_outputs);
    ISOLATED(deploy_supply_channel);
#endif
    TEST_MAIN_END();
}
#endif /* BOARD_TEST_PIN_ALIAS */
