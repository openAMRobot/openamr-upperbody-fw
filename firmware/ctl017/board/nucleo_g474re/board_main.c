/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * CTL-017 board port for the NUCLEO-G474RE: clocks, FDCAN1 at 500 kbit/s
 * with bus-off recovery, the 1 kHz tick, TIM5 counting Hall edges, ADC1
 * on the current sense, GPIO inputs and the non-safety outputs. It feeds
 * the portable node (firmware/ctl017/app/ctl017_node.h).
 *
 * Build-verified and run on the host against a fake HAL only
 * (tests/ctl017_board); never run on hardware. The default image has NO
 * LIFT MOTION: no half-bridge pins, no PWM, no INH, no homing, no watchdog.
 * The lane H draft (CTL017_LIFT_MOTION, human-owned) adds them.
 * Configuration: board_config.h (one profile).
 */
#include <string.h>

#include "stm32g4xx_hal.h"
#include "board_pins.h"
#include "board_config.h"
#include "ctl017/ctl017_node.h"
#ifdef CTL017_LIFT_MOTION
#include "ctl017/lift_motion_core.h"
#endif

_Static_assert(BOARD_CO_NODE_ID == CTL017_NODE_ID, "board node ID must be 0x10 (D-11)");
_Static_assert(BOARD_CAN_BITRATE_KBPS == 500u, "CAN3 runs at 500 kbit/s (D-11)");
/* FDCAN1 bit timing below: 170 MHz / 10 / 34 tq = 500 kbit/s. */
#define BOARD_FDCAN_KERNEL_HZ 170000000u
#define BOARD_FDCAN_PRESCALER 10u
#define BOARD_FDCAN_TQ        34u
_Static_assert(BOARD_FDCAN_KERNEL_HZ / BOARD_FDCAN_PRESCALER / BOARD_FDCAN_TQ == BOARD_CAN_BITRATE_KBPS * 1000u,
               "FDCAN1 bit timing does not give BOARD_CAN_BITRATE_KBPS");

static FDCAN_HandleTypeDef hfdcan1;
static TIM_HandleTypeDef htim5;
static ADC_HandleTypeDef hadc1;
static ctl017_node_t node;
static ctl017_app_config_t cfg;
static ctl017_board_inputs_t inputs;
static uint32_t can_tx_dropped;
static uint32_t vdda_mv = 3300u;

static const board_pin_t pin_stop[CTL017_NUM_STOPS] = {BOARD_STOP0, BOARD_STOP1, BOARD_STOP2};
static const board_pin_t pin_lower = BOARD_LOWER_LIMIT;
static const board_pin_t pin_upper = BOARD_UPPER_LIMIT;
static const board_pin_t pin_motor_sense = BOARD_MOTOR_SENSE;
static const board_pin_t pin_hall_supply = BOARD_HALL_SUPPLY_OK;
static const board_pin_t pin_estop2 = BOARD_ESTOP2_NO;
static const board_pin_t pin_spare[3] = {BOARD_SPARE1, BOARD_SPARE2, BOARD_SPARE3};
static const board_pin_t pin_light = BOARD_HEAD_LIGHT;
static const board_pin_t pin_getac = BOARD_GETAC_EN;
#ifdef CTL017_LIFT_MOTION
/* IFX007T half-bridges (lane H draft, owner pin map): IN U PA7 TIM3_CH2,
 * IN V PB6 TIM4_CH1, INH U PB10, INH V PB4. IN pins start as GPIO low and
 * become timer outputs only after the timers exist with CCR 0.
 *
 * Reset levels (RM0440 Rev 9; review of #26). "INH low at reset" is NOT
 * guaranteed by the MCU:
 * - PB4 (INH V) is NJTRST after reset, AF with internal pull-up: GPIOB
 *   PUPDR resets to 0x0000 0100, MODER to 0xFFFF FEBF (p. 355, 356, 348,
 *   2092). PB4 is also UCPD1_CC2: the dead-battery Rd (5.1 kOhm pull-down)
 *   is controlled by the voltage on PA10 (UCPD1_DBCC2) and is enabled after
 *   reset until PWR_CR3.UCPD1_DBDIS is set (p. 255, 2063, 2092). So INH V
 *   rests pulled up, or undefined where the Rd fights the pull-up.
 * - PB10 (INH U) and PA7 (IN U) reset to analog mode, no pull: floating.
 * - PB6 (IN V) resets to analog, no pull, and is also UCPD1_CC1 with the
 *   dead-battery Rd controlled by PA9 (UCPD1_DBCC1): floating or pulled down.
 * board_bridge_safe_early() drives all four low as the first thing main()
 * does. The window from reset to that point is a hardware item. OD-7
 * selected solution (Evans, review of #27): four external pull-downs on
 * INH U, INH V, IN U and IN V, 2.2 to 4.7 kOhm each; values still to be
 * verified against the schematic and reset levels (PB4 pull-up). Firmware
 * cannot cover the window before main(); bench item B-RST stays open.
 * Configuring PB4 as an output ends JTAG use of the pin (SWD unaffected). */
static const board_pin_t pin_in_a = BOARD_IFX_IN_U;
static const board_pin_t pin_in_b = BOARD_IFX_IN_V;
static const board_pin_t pin_inh_a = BOARD_IFX_INH_U;
static const board_pin_t pin_inh_b = BOARD_IFX_INH_V;
#else
/* IFX007T half-bridges: never assigned in this no-motion image (lane H). */
static const board_pin_t pin_in_a = BOARD_PIN_NONE;
static const board_pin_t pin_in_b = BOARD_PIN_NONE;
static const board_pin_t pin_inh_a = BOARD_PIN_NONE;
static const board_pin_t pin_inh_b = BOARD_PIN_NONE;
#endif
static const board_pin_t pin_led = BOARD_LED;

void Error_Handler(void);
void SysTick_Handler(void);

/* ---- Clock: HSE 24 MHz (X3, UM2505 Rev 7 section 7.5.1), PLL to 170 MHz.
 * HSE because CAN needs better than the HSI16 drift of up to 1 % (DS12288
 * Rev 6, HSI16 table). If the crystal does not start, the HSI is used and
 * the node still runs (TODO(Evans): accept or refuse CAN on HSI). */
static bool clock_config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    RCC_PeriphCLKInitTypeDef per = {0};
    bool hse = true;

    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_LSI;
    osc.HSEState = RCC_HSE_ON;
    osc.LSIState = RCC_LSI_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = RCC_PLLM_DIV6; /* 4 MHz */
    osc.PLL.PLLN = 85;            /* 340 MHz VCO */
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = RCC_PLLQ_DIV2;
    osc.PLL.PLLR = RCC_PLLR_DIV2; /* 170 MHz */
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        hse = false;
        memset(&osc, 0, sizeof(osc));
        osc.OscillatorType = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_LSI;
        osc.HSIState = RCC_HSI_ON;
        osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        osc.LSIState = RCC_LSI_ON;
        osc.PLL.PLLState = RCC_PLL_ON;
        osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
        osc.PLL.PLLM = RCC_PLLM_DIV4;
        osc.PLL.PLLN = 85;
        osc.PLL.PLLP = RCC_PLLP_DIV2;
        osc.PLL.PLLQ = RCC_PLLQ_DIV2;
        osc.PLL.PLLR = RCC_PLLR_DIV2;
        if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
            Error_Handler();
        }
    }
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }
    per.PeriphClockSelection = RCC_PERIPHCLK_FDCAN | RCC_PERIPHCLK_ADC12;
    per.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
    per.Adc12ClockSelection = RCC_ADC12CLKSOURCE_SYSCLK;
    if (HAL_RCCEx_PeriphCLKConfig(&per) != HAL_OK) {
        Error_Handler();
    }
    return hse;
}

/* ---- GPIO ---------------------------------------------------------------- */
static void enable_port_clock(GPIO_TypeDef *p)
{
    if (p == GPIOA) {
        __HAL_RCC_GPIOA_CLK_ENABLE();
    } else if (p == GPIOB) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
    } else if (p == GPIOC) {
        __HAL_RCC_GPIOC_CLK_ENABLE();
    } else if (p == GPIOD) {
        __HAL_RCC_GPIOD_CLK_ENABLE();
    }
}

static void pin_input(const board_pin_t *p, uint32_t pull)
{
    if (p->port == NULL) {
        return;
    }
    GPIO_InitTypeDef g = {0};
    enable_port_clock(p->port);
    g.Pin = p->pin;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = pull;
    HAL_GPIO_Init(p->port, &g);
}

static void pin_output(const board_pin_t *p, bool initial)
{
    if (p->port == NULL) {
        return;
    }
    GPIO_InitTypeDef g = {0};
    enable_port_clock(p->port);
    HAL_GPIO_WritePin(p->port, p->pin, initial ? GPIO_PIN_SET : GPIO_PIN_RESET); /* before the driver */
    g.Pin = p->pin;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(p->port, &g);
}

static bool pin_read(const board_pin_t *p, bool active_low)
{
    if (p->port == NULL) {
        return false;
    }
    bool high = HAL_GPIO_ReadPin(p->port, p->pin) == GPIO_PIN_SET;
    return active_low ? !high : high;
}

static void pin_write(const board_pin_t *p, bool on)
{
    if (p->port != NULL) {
        HAL_GPIO_WritePin(p->port, p->pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

static void gpio_init(void)
{
    /* Half-bridges off first (INH low = both outputs high impedance). */
    pin_output(&pin_inh_a, false);
    pin_output(&pin_inh_b, false);
    pin_output(&pin_in_a, false);
    pin_output(&pin_in_b, false);
    /* Boot states: light off, Getac on (ctl017/aux_outputs.h). */
    pin_output(&pin_light, false);
    pin_output(&pin_getac, BOARD_GETAC_ACTIVE_HIGH != 0);
    pin_output(&pin_led, false);
    for (unsigned k = 0; k < CTL017_NUM_STOPS; k++) {
        pin_input(&pin_stop[k], GPIO_NOPULL);
    }
    pin_input(&pin_lower, GPIO_NOPULL);
    pin_input(&pin_upper, GPIO_NOPULL);
    pin_input(&pin_motor_sense, GPIO_NOPULL);
    pin_input(&pin_hall_supply, GPIO_NOPULL);
    pin_input(&pin_estop2, GPIO_PULLUP);
    for (unsigned i = 0; i < 3u; i++) {
        pin_input(&pin_spare[i], GPIO_PULLUP);
    }
}

/* ---- FDCAN1, classic CAN 500 kbit/s ---------------------------------------
 * PCLK1 170 MHz / 10 = 17 MHz, 1 + 29 + 4 = 34 tq = 500 kbit/s, sample
 * point 88.2 %. The base controller FDCAN3 (platform-fw OpenAMRobot.ioc)
 * runs 48 MHz / 6, 1 + 13 + 2 = 16 tq, sample point 87.5 %. */
static void fdcan_init(void)
{
    hfdcan1.Instance = FDCAN1;
    hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
    hfdcan1.Init.AutoRetransmission = ENABLE;
    hfdcan1.Init.TransmitPause = DISABLE;
    hfdcan1.Init.ProtocolException = DISABLE;
    hfdcan1.Init.NominalPrescaler = BOARD_FDCAN_PRESCALER;
    hfdcan1.Init.NominalSyncJumpWidth = 4;
    hfdcan1.Init.NominalTimeSeg1 = 29;
    hfdcan1.Init.NominalTimeSeg2 = 4;
    hfdcan1.Init.DataPrescaler = 1;
    hfdcan1.Init.DataSyncJumpWidth = 1;
    hfdcan1.Init.DataTimeSeg1 = 1;
    hfdcan1.Init.DataTimeSeg2 = 1;
    hfdcan1.Init.StdFiltersNbr = 0;
    hfdcan1.Init.ExtFiltersNbr = 0;
    hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) {
        Error_Handler();
    }
    /* All standard frames into FIFO 0, extended rejected; the CANopen layer
     * filters by ID and checks the length. */
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT, FDCAN_FILTER_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        Error_Handler();
    }
}

void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *h)
{
    if (h->Instance != FDCAN1) {
        return;
    }
    const board_pin_t rx = BOARD_FDCAN1_RX;
    const board_pin_t tx = BOARD_FDCAN1_TX;
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_FDCAN_CLK_ENABLE();
    enable_port_clock(rx.port);
    g.Pin = rx.pin | tx.pin;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = BOARD_FDCAN1_AF;
    HAL_GPIO_Init(rx.port, &g);
}

static const uint32_t dlc_code[9] = {
    FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2, FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4,
    FDCAN_DLC_BYTES_5, FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8,
};

/* Bus-off: the FDCAN sets CCCR.INIT on bus-off. Recovery clears INIT after
 * a pause so the controller waits for 128 x 11 recessive bits and rejoins.
 * While bus-off and during the pause the node reports bus_off, which puts
 * the auxiliary outputs to their CAN-loss states.
 * TODO(Evans): recovery pause and whether to give up after n events. */
#define BUSOFF_PAUSE_MS 100u
static bool bus_off_state;
static uint32_t bus_off_since;

static bool can_bus_off(uint32_t now)
{
    bool bo = (FDCAN1->PSR & FDCAN_PSR_BO) != 0u;
    if (bo && !bus_off_state) {
        bus_off_state = true;
        bus_off_since = now;
    }
    if (bus_off_state && (uint32_t)(now - bus_off_since) >= BUSOFF_PAUSE_MS) {
        if ((FDCAN1->CCCR & FDCAN_CCCR_INIT) != 0u) {
            FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
        }
        if (!bo) {
            bus_off_state = false;
        }
    }
    return bus_off_state;
}

static bool can_send(void *ctx, const co_frame_t *f)
{
    (void)ctx;
    if (bus_off_state) {
        can_tx_dropped++;
        return false;
    }
    FDCAN_TxHeaderTypeDef th = {0};
    th.Identifier = f->id;
    th.IdType = FDCAN_STANDARD_ID;
    th.TxFrameType = f->rtr ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
    th.DataLength = dlc_code[f->dlc > 8u ? 8u : f->dlc];
    th.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    th.BitRateSwitch = FDCAN_BRS_OFF;
    th.FDFormat = FDCAN_CLASSIC_CAN;
    th.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    th.MessageMarker = 0;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &th, (uint8_t *)f->data) != HAL_OK) {
        can_tx_dropped++;
        return false;
    }
    return true;
}

static void can_poll(uint32_t now)
{
    FDCAN_RxHeaderTypeDef rh;
    uint8_t data[8];
    unsigned budget = 16u; /* bounded work per tick */
    while (budget-- > 0u && HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0u) {
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rh, data) != HAL_OK) {
            break;
        }
        if (rh.IdType != FDCAN_STANDARD_ID) {
            continue;
        }
        co_frame_t f;
        memset(&f, 0, sizeof(f));
        f.id = (uint16_t)rh.Identifier;
        f.rtr = rh.RxFrameType == FDCAN_REMOTE_FRAME;
        for (uint8_t n = 0; n <= 8u; n++) {
            if (dlc_code[n] == rh.DataLength) {
                f.dlc = n;
            }
        }
        if (!f.rtr) {
            memcpy(f.data, data, f.dlc);
        }
        ctl017_node_rx(&node, &f, now);
    }
}

/* ---- TIM5 counts Hall edges ----------------------------------------------
 * The edge mode (0x2102:01) selects the counting mode. Until it is set the
 * timer runs in x4 so that the raw count in TPDO2 is visible for the
 * commissioning; the position stays invalid without the full config. */
static uint8_t tim5_mode;
static bool tim5_started;

static void tim5_init(uint8_t mode)
{
    TIM_Encoder_InitTypeDef enc = {0};
    /* The instance comes first: HAL_TIM_Encoder_Stop and _DeInit use
     * htim->Instance (review item U21-2). Stop and deinit only a timer that
     * this function started before. */
    htim5.Instance = TIM5;
    if (tim5_started) {
        (void)HAL_TIM_Encoder_Stop(&htim5, TIM_CHANNEL_ALL);
        (void)HAL_TIM_Encoder_DeInit(&htim5);
        tim5_started = false;
    }
    htim5.Init.Prescaler = 0;
    htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim5.Init.Period = 0xFFFFFFFFu;
    htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    switch (mode) {
    case CTL017_HALL_EDGES_X1:
        enc.EncoderMode = TIM_ENCODERMODE_X1_TI1;
        break;
    case CTL017_HALL_EDGES_X2:
        enc.EncoderMode = TIM_ENCODERMODE_TI1;
        break;
    default:
        enc.EncoderMode = TIM_ENCODERMODE_TI12;
        break;
    }
    enc.IC1Polarity = TIM_ICPOLARITY_RISING;
    enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler = TIM_ICPSC_DIV1;
    enc.IC1Filter = BOARD_HALL_FILTER;
    enc.IC2Polarity = TIM_ICPOLARITY_RISING;
    enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Prescaler = TIM_ICPSC_DIV1;
    enc.IC2Filter = BOARD_HALL_FILTER;
    if (HAL_TIM_Encoder_Init(&htim5, &enc) != HAL_OK) {
        Error_Handler();
    }
    /* The counter keeps its value across a mode change; the monitor drops
     * the reference on any change of the edge mode. */
    if (HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL) != HAL_OK) {
        Error_Handler();
    }
    tim5_started = true;
    tim5_mode = mode;
}

void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *h)
{
    if (h->Instance != TIM5) {
        return;
    }
    const board_pin_t a = BOARD_HALL_A;
    const board_pin_t b = BOARD_HALL_B;
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_TIM5_CLK_ENABLE();
    enable_port_clock(a.port);
    enable_port_clock(b.port);
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = BOARD_HALL_PULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = a.pin;
    g.Alternate = BOARD_HALL_A_AF;
    HAL_GPIO_Init(a.port, &g);
    g.Pin = b.pin;
    g.Alternate = BOARD_HALL_B_AF;
    HAL_GPIO_Init(b.port, &g);
}

/* ---- ADC1: current sense PC1 (IN7) and VREFINT ---------------------------- */
#define ADC_FULL 4095u

static void adc_init(void)
{
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        Error_Handler();
    }
    (void)HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
}

void HAL_ADC_MspInit(ADC_HandleTypeDef *h)
{
    if (h->Instance != ADC1) {
        return;
    }
    const board_pin_t is = BOARD_ISENSE;
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_ADC12_CLK_ENABLE();
    enable_port_clock(is.port);
    g.Pin = is.pin;
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(is.port, &g);
#ifdef BOARD_SUPPLY_ADC_CHANNEL
    /* Optional analog supply channel (U21-6): its GPIO analog, no pull. */
    const board_pin_t sp = BOARD_SUPPLY_PIN;
    GPIO_InitTypeDef gs = {0};
    enable_port_clock(sp.port);
    gs.Pin = sp.pin;
    gs.Mode = GPIO_MODE_ANALOG;
    gs.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(sp.port, &gs);
#endif
}

static bool adc_read(uint32_t channel, uint32_t *raw)
{
    ADC_ChannelConfTypeDef ch = {0};
    ch.Channel = channel;
    ch.Rank = ADC_REGULAR_RANK_1;
    ch.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
    ch.SingleDiff = ADC_SINGLE_ENDED;
    ch.OffsetNumber = ADC_OFFSET_NONE;
    if (HAL_ADC_ConfigChannel(&hadc1, &ch) != HAL_OK || HAL_ADC_Start(&hadc1) != HAL_OK ||
        HAL_ADC_PollForConversion(&hadc1, 1) != HAL_OK) {
        return false;
    }
    *raw = HAL_ADC_GetValue(&hadc1);
    return true;
}

/* VDDA from VREFINT and its factory calibration, refreshed slowly. */
static void vdda_update(void)
{
    uint32_t raw;
    if (adc_read(ADC_CHANNEL_VREFINT, &raw) && raw != 0u) {
        vdda_mv = __LL_ADC_CALC_VREFANALOG_VOLTAGE(raw, LL_ADC_RESOLUTION_12B);
    }
}

static void analog_sample(ctl017_board_inputs_t *in)
{
    uint32_t raw;
    in->isense_valid = adc_read(BOARD_ISENSE_ADC_CHANNEL, &raw);
    in->isense_saturated = in->isense_valid && raw >= ADC_FULL;
    in->isense_mv = in->isense_valid ? (uint16_t)(raw * vdda_mv / ADC_FULL) : 0u;
#ifdef BOARD_SUPPLY_ADC_CHANNEL
    in->supply_valid = adc_read(BOARD_SUPPLY_ADC_CHANNEL, &raw);
    in->supply_saturated = in->supply_valid && raw >= ADC_FULL;
    in->supply_mv = in->supply_valid ? (uint16_t)(raw * vdda_mv / ADC_FULL) : 0u;
#else
    in->supply_valid = false;
    in->supply_saturated = false;
    in->supply_mv = 0u;
#endif
}

/* ---- Independent watchdog: only in the lane H motion image (iwdg_init,
 * human-owned, Evans); the default image has none. ---- */

/* Reset cause bits for 0x2300:02 (proposal, TODO(Evans) encoding):
 * bit 0 pin, 1 brown-out, 2 software, 3 IWDG, 4 WWDG, 5 low power, 6 option byte. */
static uint8_t read_reset_cause(void)
{
    uint8_t r = 0;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)) {
        r |= 1u << 0;
    }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST)) {
        r |= 1u << 1;
    }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)) {
        r |= 1u << 2;
    }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) {
        r |= 1u << 3;
    }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) {
        r |= 1u << 4;
    }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST)) {
        r |= 1u << 5;
    }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_OBLRST)) {
        r |= 1u << 6;
    }
    __HAL_RCC_CLEAR_RESET_FLAGS();
    return r;
}

/* ---- Inputs and outputs ---------------------------------------------------- */
static void sample_inputs(ctl017_board_inputs_t *in)
{
    in->hall_counter = __HAL_TIM_GET_COUNTER(&htim5);
    for (unsigned k = 0; k < CTL017_NUM_STOPS; k++) {
        in->stop_raw[k] = pin_read(&pin_stop[k], BOARD_STOP_ACTIVE_LOW != 0);
    }
    in->lower_limit_raw = pin_read(&pin_lower, BOARD_LIMIT_ACTIVE_LOW != 0);
    in->upper_limit_raw = pin_read(&pin_upper, BOARD_LIMIT_ACTIVE_LOW != 0);
    in->hall_supply_known = pin_hall_supply.port != NULL;
    in->hall_supply_ok = pin_read(&pin_hall_supply, false);
    in->motor_sense_known = pin_motor_sense.port != NULL;
    in->motor_sense_ok = pin_read(&pin_motor_sense, false);
    in->estop2_raw = pin_read(&pin_estop2, true);
    for (unsigned i = 0; i < 3u; i++) {
        in->spare_raw[i] = pin_read(&pin_spare[i], true);
    }
    analog_sample(in);
}

#ifdef CTL017_LIFT_MOTION
/* ---- IFX007T PWM and watchdog (lane H draft) ------------------------------
 * TIM3 and TIM4 on the 170 MHz timer clock, edge-aligned PWM1 at
 * BOARD_IFX_PWM_HZ (TODO(Evans): IFX007T switching frequency). CCR is in
 * timer ticks; duty_permille scales into it. Both channels start at 0. */
#include "ctl017/ifx007t_drive.h"
#include "board_iwdg.h"
#define BOARD_TIM_CLK_HZ 170000000u
#define BOARD_IFX_ARR    (BOARD_TIM_CLK_HZ / BOARD_IFX_PWM_HZ - 1u)
_Static_assert(BOARD_IFX_ARR >= 999u && BOARD_IFX_ARR <= 0xFFFFu, "BOARD_IFX_PWM_HZ out of the TIM3/TIM4 range");

static TIM_HandleTypeDef htim3, htim4;
static IWDG_HandleTypeDef hiwdg;
static bool pwm_ready;

static void pin_af(const board_pin_t *p, uint32_t af)
{
    GPIO_InitTypeDef g;
    memset(&g, 0, sizeof(g));
    g.Pin = p->pin;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLDOWN;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = af;
    HAL_GPIO_Init(p->port, &g);
}

/* The prototype is fixed by the ST HAL (weak callback in stm32g4xx_hal_tim.h). */
/* cppcheck-suppress constParameterPointer */
void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *h)
{
    if (h->Instance == TIM3) {
        __HAL_RCC_TIM3_CLK_ENABLE();
    } else {
        __HAL_RCC_TIM4_CLK_ENABLE();
    }
}

static bool pwm_timer(TIM_HandleTypeDef *h, TIM_TypeDef *inst, uint32_t ch)
{
    TIM_OC_InitTypeDef oc;
    memset(h, 0, sizeof(*h));
    h->Instance = inst;
    h->Init.Prescaler = 0u;
    h->Init.CounterMode = TIM_COUNTERMODE_UP;
    h->Init.Period = BOARD_IFX_ARR;
    h->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (HAL_TIM_PWM_Init(h) != HAL_OK) {
        return false;
    }
    memset(&oc, 0, sizeof(oc));
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0u;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    return HAL_TIM_PWM_ConfigChannel(h, &oc, ch) == HAL_OK && HAL_TIM_PWM_Start(h, ch) == HAL_OK;
}

/* ---- Early safe state (lane H, review of #26) ------------------------------
 * First code in main(), before HAL_Init, clock setup and any other
 * peripheral: only the GPIOA/GPIOB bus clocks are enabled (needed to write
 * the pins; the core still runs on the 16 MHz HSI reset clock). Order:
 * INH U low, INH V low (ODR written low before the pin becomes an output,
 * pull-up removed), then IN U low, IN V low. Only then the PWR bus clock and
 * UCPD1_DBDIS.
 *
 * Why UCPD1_DBDIS: the dead-battery Rd on PB4 (UCPD1_CC2) and PB6
 * (UCPD1_CC1) depends on the voltage on PA10/PA9, which this board does not
 * define, so it is not a dependable pull-down. RM0440 p. 255 recommends
 * disabling it in all cases. With it off, INH V and IN V are set only by
 * the push-pull output and a high INH V is not loaded by 5.1 kOhm. Set
 * after INH V is driven, so removing the Rd never leaves PB4 to the pull-up.
 *
 * PB4_PUPEN (FLASH_OPTR bit 22) exists only on Category 4 devices (DEV_ID
 * 0x479; RM0440 p. 162, 2095). The STM32G474 is Category 3 (Table 1,
 * p. 75), where bit 22 is DBANK (p. 112). So the bit is read and reported
 * (0x2104:12) only when DEV_ID is 0x479, else 0xFF = not present. Option
 * bytes are never programmed here. */
#define BOARD_DEV_ID_CAT4 0x479u
#define BOARD_OPTR_BIT22  (1UL << 22)
static uint16_t boot_dev_id;
static uint8_t boot_pb4_pupen = 0xFFu;

/* Review item 9: no pad may serve two functions. A lamp (or any other
 * output or input) on an INH or IN pad would let the auxiliary output code
 * switch the bridge. Every assigned pin of the map is compared with every
 * other right after the early bridge safe state (INH and IN driven low)
 * and before any other GPIO is configured; a conflict halts there
 * (Error_Handler: bridge pins low, nothing else set up). Pure computation,
 * no HAL call. Motion image only; the no-motion image assigns no bridge
 * pins. */
static bool pin_same(const board_pin_t *a, const board_pin_t *b)
{
    return a->port != NULL && a->port == b->port && (a->pin & b->pin) != 0u;
}

static bool board_pin_map_ok(void)
{
    static const board_pin_t fixed[] = {BOARD_FDCAN1_RX, BOARD_FDCAN1_TX, BOARD_HALL_A, BOARD_HALL_B,
                                        BOARD_ISENSE, BOARD_LED
#ifdef BOARD_SUPPLY_ADC_CHANNEL
                                        , BOARD_SUPPLY_PIN
#endif
    };
    const board_pin_t *all[32];
    unsigned n = 0;
    all[n++] = &pin_inh_a;
    all[n++] = &pin_inh_b;
    all[n++] = &pin_in_a;
    all[n++] = &pin_in_b;
    all[n++] = &pin_light;
    all[n++] = &pin_getac;
    for (unsigned k = 0; k < CTL017_NUM_STOPS; k++) {
        all[n++] = &pin_stop[k];
    }
    all[n++] = &pin_lower;
    all[n++] = &pin_upper;
    all[n++] = &pin_motor_sense;
    all[n++] = &pin_hall_supply;
    all[n++] = &pin_estop2;
    for (unsigned i = 0; i < 3u; i++) {
        all[n++] = &pin_spare[i];
    }
    for (unsigned i = 0; i < sizeof(fixed) / sizeof(fixed[0]); i++) {
        all[n++] = &fixed[i];
    }
    for (unsigned i = 0; i < n; i++) {
        for (unsigned j = i + 1u; j < n; j++) {
            if (pin_same(all[i], all[j])) {
                return false;
            }
        }
    }
    return true;
}

static void board_bridge_safe_early(void)
{
    pin_output(&pin_inh_a, false);
    pin_output(&pin_inh_b, false);
    pin_output(&pin_in_a, false);
    pin_output(&pin_in_b, false);
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWREx_DisableUCPDDeadBattery();
    boot_dev_id = (uint16_t)HAL_GetDEVID();
    if (boot_dev_id == BOARD_DEV_ID_CAT4) {
        boot_pb4_pupen = (READ_BIT(FLASH->OPTR, BOARD_OPTR_BIT22) != 0u) ? 1u : 0u;
    }
}

/* Called after gpio_init(): INH and IN are already GPIO low. On failure
 * the IN pins stay GPIO low and hbridge_apply() never enables INH. */
static void pwm_init(void)
{
    if (!pwm_timer(&htim3, TIM3, TIM_CHANNEL_2) || !pwm_timer(&htim4, TIM4, TIM_CHANNEL_1)) {
        pwm_ready = false;
        return;
    }
    pin_af(&pin_in_a, GPIO_AF2_TIM3);
    pin_af(&pin_in_b, GPIO_AF2_TIM4);
    pwm_ready = true;
}

static void iwdg_init(void)
{
    board_iwdg_cfg_t c;
    if (!board_iwdg_compute(CTL017_IWDG_TIMEOUT_MS, &c)) {
        Error_Handler();
    }
    hiwdg.Instance = IWDG;
    hiwdg.Init.Prescaler = c.pr;
    hiwdg.Init.Reload = c.reload;
    hiwdg.Init.Window = IWDG_WINDOW_DISABLE;
    if (HAL_IWDG_Init(&hiwdg) != HAL_OK) {
        Error_Handler();
    }
}

static uint32_t duty_ccr(uint16_t permille)
{
    return (uint32_t)(((uint64_t)permille * (BOARD_IFX_ARR + 1u)) / 1000u);
}

/* Order on every update: when turning off, INH low first, then IN; when
 * turning on, IN set first, then INH. Never both IN at a duty. */
static void hbridge_apply(const ctl017_drive_req_t *d)
{
    ctl017_ifx007t_pins_t p = ctl017_ifx007t_map(d);
    if (!pwm_ready) {
        p.inh_u = p.inh_v = false;
        p.in_u_permille = p.in_v_permille = 0u;
    }
    if (!p.inh_u || !p.inh_v) {
        pin_write(&pin_inh_a, false);
        pin_write(&pin_inh_b, false);
    }
    if (pwm_ready) {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, duty_ccr(p.in_u_permille));
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, duty_ccr(p.in_v_permille));
    }
    if (p.inh_u && p.inh_v) {
        pin_write(&pin_inh_a, true);
        pin_write(&pin_inh_b, true);
    }
}
#else
/* H-bridge: this image has no motion module and no half-bridge pins, so
 * nothing is driven (no PWM, no INH). The motion image (lane H) replaces
 * this function. The request is read only to keep the interface. */
static void hbridge_apply(const ctl017_drive_req_t *d)
{
    (void)d;
    pin_write(&pin_inh_a, false);
    pin_write(&pin_inh_b, false);
    pin_write(&pin_in_a, false);
    pin_write(&pin_in_b, false);
}
#endif

static void aux_apply(const ctl017_aux_out_t *a, uint32_t now)
{
    bool light = a->light_on;
#if BOARD_LIGHT_PWM_PERIOD_MS > 0u
    /* Software PWM at the tick rate, coarse but enough for a work light. */
    uint32_t ph = now % BOARD_LIGHT_PWM_PERIOD_MS;
    light = light && (ph * 1000u / BOARD_LIGHT_PWM_PERIOD_MS) < a->light_duty_permille;
#else
    (void)now;
#endif
    pin_write(&pin_light, light);
    pin_write(&pin_getac, a->getac_on == (BOARD_GETAC_ACTIVE_HIGH != 0));
}

/* LED: 1 Hz blink when the node runs, fast blink when it refused to start
 * (configuration missing), 3 flashes when the HSE did not start. */
static void led_apply(uint32_t now, bool hse)
{
    bool on;
    if (node.init_result != CTL017_APP_OK) {
        on = (now / 100u) % 2u == 0u;
    } else if (!hse) {
        uint32_t p = now % 2000u;
        on = p < 600u && (p / 100u) % 2u == 0u;
    } else {
        on = (now / 500u) % 2u == 0u;
    }
    pin_write(&pin_led, on);
}

/* ---- 1 kHz tick ---------------------------------------------------------- */
static volatile uint32_t tick_flag;

void SysTick_Handler(void)
{
    HAL_IncTick();
    tick_flag++; /* > 1 at the loop: a tick was missed */
}

void Error_Handler(void)
{
    __disable_irq();
    /* Outputs to their defined states, then halt (no watchdog in this image). */
    pin_write(&pin_inh_a, false);
    pin_write(&pin_inh_b, false);
    pin_write(&pin_in_a, false);
    pin_write(&pin_in_b, false);
    pin_write(&pin_light, false);
    for (;;) {
    }
}

int main(void)
{
#ifdef CTL017_LIFT_MOTION
    board_bridge_safe_early(); /* before HAL_Init and the clock setup */
    if (!board_pin_map_ok()) {
        Error_Handler(); /* review item 9: shared pad, before any other GPIO setup */
    }
#endif
    HAL_Init();
    bool hse = clock_config();
    gpio_init();
    uint8_t cause = read_reset_cause();
    fdcan_init();
    adc_init();
    vdda_update();

    memset(&cfg, 0, sizeof(cfg));
    cfg.base_node_id = (uint8_t)BOARD_CO_BASE_NODE;
    cfg.hb_producer_ms = (uint16_t)BOARD_CO_HB_MS;
    cfg.hb_consumer_ms = (uint16_t)BOARD_CO_HBC_MS;
    cfg.tpdo_inhibit_100us[0] = cfg.tpdo_inhibit_100us[1] = (uint16_t)BOARD_CO_INHIBIT_100US;
    cfg.tpdo_event_ms[0] = cfg.tpdo_event_ms[1] = (uint16_t)BOARD_CO_EVENT_MS;
    cfg.rpdo1_event_timer_ms = (uint16_t)BOARD_CO_RPDO1_MS;
#ifdef CTL017_PERMIT_OD
    cfg.permit_event_timer_ms = (uint16_t)BOARD_CO_PERMIT_MS;
#endif
    cfg.product_code = BOARD_CO_PRODUCT;
    cfg.revision = BOARD_CO_REVISION;
#ifdef CTL017_LIFT_MOTION
    static ctl017_motion_core_t motion_core;
    ctl017_motion_ops_t motion_ops = ctl017_motion_core_ops(&motion_core);
#ifdef BOARD_PROFILE_DEPLOY
    /* Review item 8: duty supervision cannot be off or 100 % here. */
    ctl017_motion_core_set_deploy(&motion_core, true);
#endif
    (void)ctl017_node_init(&node, &cfg, can_send, NULL, &motion_ops, 32, HAL_GetTick());
    ctl017_app_set_params_validator(&node.app, ctl017_motion_node_params_valid, NULL);
#else
    (void)ctl017_node_init(&node, &cfg, can_send, NULL, NULL, 32, HAL_GetTick());
#endif
    node.status.reset_cause = cause;
#ifdef CTL017_LIFT_MOTION
    node.app.lh_dev_id = boot_dev_id;
    node.app.lh_pb4_pupen = boot_pb4_pupen;
#endif
    tim5_init(CTL017_HALL_EDGES_X4);
#ifdef CTL017_LIFT_MOTION
    pwm_init();
    if (!pwm_ready) {
        /* Review item 10: no usable bridge driver. The outputs stay off
         * (hbridge_apply) and the node refuses motion with 13 and reports
         * CTL017_CFG_DRIVER in 0x2104:08, so the failure is visible. */
        ctl017_node_report_driver_fault(&node);
    }
    iwdg_init();
    uint32_t last_step = HAL_GetTick();
#endif

    for (;;) {
        while (tick_flag == 0u) {
            __WFI();
        }
#ifdef CTL017_LIFT_MOTION
        if (tick_flag > 1u) {
            ctl017_node_report_overrun(&node); /* a 1 ms step was missed */
        }
#endif
        tick_flag = 0u;
        uint32_t now = HAL_GetTick();
#ifdef CTL017_LIFT_MOTION
        if ((uint32_t)(now - last_step) > 1u) {
            ctl017_node_report_overrun(&node);
        }
        last_step = now;
#endif
        bool bo = can_bus_off(now);
        can_poll(now);
        uint8_t want = ctl017_app_params(&node.app)->mon.hall_edge_mode;
        if (want != CTL017_HALL_EDGES_UNSET && want != tim5_mode) {
            tim5_init(want);
        }
        if (now % 1000u == 0u) {
            vdda_update();
        }
        sample_inputs(&inputs);
        ctl017_node_step(&node, &inputs, bo, now);
        hbridge_apply(ctl017_node_drive(&node));
        aux_apply(ctl017_node_aux(&node), now);
        led_apply(now, hse);
#ifdef CTL017_LIFT_MOTION
        /* Refreshed once per completed loop: a stuck loop resets the MCU
         * within the IWDG time. After the reset INH is NOT held low by the
         * MCU (INH V PB4 pulled up, INH U PB10 floating) until
         * board_bridge_safe_early() runs; see the pin comment and OD-7. */
        (void)HAL_IWDG_Refresh(&hiwdg);
#endif
        if (ctl017_app_rx_view(&node.app)->link.reset_node_requested) {
            HAL_NVIC_SystemReset();
        }
    }
}
