/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Host fake of the STM32G4 HAL for the board startup test. Records the
 * call sequence, models GPIO levels, a CAN RX queue and TX capture, the
 * TIM5 counter and fixed ADC samples. The board's endless loop is left
 * through fake_hal_stop() (longjmp) after the number of ticks the test
 * asks for.
 */
#include "fake_hal.h"

#include <stdio.h>
#include <string.h>

GPIO_TypeDef fake_gpioa = {.name = 'A'}, fake_gpiob = {.name = 'B'}, fake_gpioc = {.name = 'C'},
             fake_gpiod = {.name = 'D'};
FDCAN_GlobalTypeDef fake_fdcan1;
TIM_TypeDef fake_tim5, fake_tim3, fake_tim4;
IWDG_TypeDef fake_iwdg;
ADC_TypeDef fake_adc1;
uint32_t fake_reset_flags;
PWR_TypeDef fake_pwr;
FLASH_TypeDef fake_flash;

fake_hal_t fake;

/* A hardware reset (power-on, pin, IWDG): GPIO, PWR_CR3 and the bus clocks
 * go back to their RM0440 reset values. ODR resets to 0 (p. 357). */
void fake_gpio_hw_reset(void)
{
    GPIO_TypeDef *ports[4] = {GPIOA, GPIOB, GPIOC, GPIOD};
    const char names[4] = {'A', 'B', 'C', 'D'};
    const uint32_t moder[4] = {FAKE_MODER_RESET_A, FAKE_MODER_RESET_B, FAKE_MODER_RESET_X, FAKE_MODER_RESET_X};
    const uint32_t pupdr[4] = {FAKE_PUPDR_RESET_A, FAKE_PUPDR_RESET_B, FAKE_PUPDR_RESET_X, FAKE_PUPDR_RESET_X};
    for (unsigned i = 0; i < 4u; i++) {
        memset(ports[i], 0, sizeof(*ports[i]));
        ports[i]->name = names[i];
        for (int k = 0; k < 16; k++) {
            ports[i]->mode[k] = (moder[i] >> (2 * k)) & 3u;
            ports[i]->pull[k] = (pupdr[i] >> (2 * k)) & 3u;
        }
    }
    fake_pwr.CR3 = 0x00008000u; /* RM0440 p. 254: UCPD1_DBDIS clear */
    fake.rd_enabled = true;
}

/* Electrical level seen by the IFX007T input: 1 high, 0 low, -1 floating
 * or undefined. Output: the ODR. AF: the ODR stands in for the timer
 * output, which the tests check through CCR. Input/analog: the pull,
 * with the UCPD1 dead-battery Rd on PB4 (CC2) and PB6 (CC1) while it is
 * enabled; pull-up against Rd counts as undefined. */
int fake_pin_level(GPIO_TypeDef *port, int pin)
{
    uint32_t m = port->mode[pin];
    if (m == GPIO_MODE_OUTPUT_PP || m == GPIO_MODE_AF_PP) {
        if (m == GPIO_MODE_AF_PP && port == GPIOB && pin == 4) {
            /* NJTRST AF at reset: input with pull-up, not an output. */
            if (!port->configured[pin]) {
                return (fake.rd_enabled) ? -1 : 1;
            }
        }
        return (port->odr >> pin) & 1u;
    }
    bool rd = fake.rd_enabled && port == GPIOB && (pin == 4 || pin == 6);
    if (port->pull[pin] == GPIO_PULLUP) {
        return rd ? -1 : 1;
    }
    if (port->pull[pin] == GPIO_PULLDOWN || rd) {
        return 0;
    }
    return -1;
}

void fake_hal_reset(void)
{
    memset(&fake, 0, sizeof(fake));
    fake_gpio_hw_reset();
    /* Test value, not a factory value: bit 22 set. On Category 3 that bit is
     * DBANK (RM0440 p. 112, 139), so a board port that read it as PB4_PUPEN
     * would report 1 and the test catches it. */
    fake_flash.OPTR = 0xFF4FF8AAu;
    fake.dev_id = 0x469u;           /* STM32G474: Category 3 (RM0440 p. 2095) */
    memset(&fake_fdcan1, 0, sizeof(fake_fdcan1));
    memset(&fake_tim5, 0, sizeof(fake_tim5));
    memset(&fake_tim3, 0, sizeof(fake_tim3));
    memset(&fake_tim4, 0, sizeof(fake_tim4));
    memset(&fake_adc1, 0, sizeof(fake_adc1));
    fake_reset_flags = 1u; /* pin reset */
    fake.adc_value[ADC_CHANNEL_VREFINT] = 1500u; /* 3000 mV with the fake formula */
}

static void rec(const char *what)
{
    if (fake.ncalls < FAKE_MAX_CALLS) {
        snprintf(fake.calls[fake.ncalls], sizeof(fake.calls[0]), "%s", what);
        fake.ncalls++;
    }
}

int fake_hal_find(const char *what, int from)
{
    for (int i = from; i < fake.ncalls; i++) {
        if (strcmp(fake.calls[i], what) == 0) {
            return i;
        }
    }
    return -1;
}

int fake_hal_count(const char *what)
{
    int n = 0;
    for (int i = 0; i < fake.ncalls; i++) {
        n += strcmp(fake.calls[i], what) == 0;
    }
    return n;
}

static void violation(const char *what)
{
    fake.violations++;
    fprintf(stderr, "fake HAL violation: %s\n", what);
    rec(what);
}

void fake_hal_stop(int code)
{
    longjmp(fake.exit_jmp, code);
}

/* ---- GPIO ---- */
static int pin_index(uint16_t pin)
{
    for (int i = 0; i < 16; i++) {
        if (pin == (uint16_t)(1u << i)) {
            return i;
        }
    }
    return -1;
}

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init)
{
    rec("HAL_GPIO_Init");
    for (int i = 0; i < 16; i++) {
        if ((init->Pin & (1u << i)) != 0u) {
            char b[48];
            snprintf(b, sizeof(b), "GPIO P%c%d mode %u level %u", port->name, i, (unsigned)init->Mode,
                     (unsigned)((port->odr >> i) & 1u));
            rec(b);
            port->mode[i] = init->Mode;
            port->pull[i] = init->Pull;
            port->configured[i] = true;
        }
    }
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState s)
{
    if (pin_index(pin) < 0) {
        violation("HAL_GPIO_WritePin bad pin");
        return;
    }
    if (s == GPIO_PIN_SET) {
        port->odr |= pin;
    } else {
        port->odr = (uint16_t)(port->odr & ~pin);
    }
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    return (port->idr & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

/* ---- PWR, DBGMCU ---- */
void HAL_PWREx_DisableUCPDDeadBattery(void)
{
    rec("HAL_PWREx_DisableUCPDDeadBattery");
    fake_pwr.CR3 |= PWR_CR3_UCPD_DBDIS;
    fake.rd_enabled = false;
}

uint32_t HAL_GetDEVID(void)
{
    rec("HAL_GetDEVID");
    return fake.dev_id;
}

/* ---- Core ---- */
void HAL_Init(void)
{
    rec("HAL_Init");
}

uint32_t HAL_GetTick(void)
{
    return fake.tick;
}

void HAL_IncTick(void)
{
    fake.tick++;
}

void HAL_NVIC_SystemReset(void)
{
    rec("HAL_NVIC_SystemReset");
    fake_hal_stop(FAKE_EXIT_RESET);
}

void SysTick_Handler(void);

/* The board sleeps until the next SysTick: one call is one 1 ms tick. */
void __WFI(void)
{
    if (fake.loop_ticks == 0u) {
        rec("monitor_loop_reached");
    }
    if (fake.loop_ticks >= fake.max_ticks) {
        fake_hal_stop(FAKE_EXIT_DONE);
    }
    fake.loop_ticks++;
    if (fake.on_tick != NULL) {
        fake.on_tick(fake.tick + 1u);
    }
    SysTick_Handler();
}

void __disable_irq(void)
{
    rec("Error_Handler");
    fake_hal_stop(FAKE_EXIT_ERROR);
}

HAL_StatusTypeDef HAL_PWREx_ControlVoltageScaling(uint32_t s)
{
    (void)s;
    rec("HAL_PWREx_ControlVoltageScaling");
    return HAL_OK;
}

HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *o)
{
    rec((o->OscillatorType & RCC_OSCILLATORTYPE_HSE) ? "HAL_RCC_OscConfig HSE" : "HAL_RCC_OscConfig HSI");
    if ((o->OscillatorType & RCC_OSCILLATORTYPE_HSE) && fake.hse_fails) {
        return HAL_TIMEOUT;
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef *c, uint32_t latency)
{
    (void)c;
    (void)latency;
    rec("HAL_RCC_ClockConfig");
    return HAL_OK;
}

HAL_StatusTypeDef HAL_RCCEx_PeriphCLKConfig(RCC_PeriphCLKInitTypeDef *p)
{
    (void)p;
    rec("HAL_RCCEx_PeriphCLKConfig");
    return HAL_OK;
}

void fake_clk_enable(const char *what)
{
    char b[48];
    snprintf(b, sizeof(b), "CLK_ENABLE %s", what);
    rec(b);
}

/* ---- FDCAN ---- */
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *h)
{
    rec("HAL_FDCAN_Init");
    if (h->Instance != FDCAN1) {
        violation("HAL_FDCAN_Init without instance");
        return HAL_ERROR;
    }
    fake.fdcan_prescaler = h->Init.NominalPrescaler;
    fake.fdcan_tq = 1u + h->Init.NominalTimeSeg1 + h->Init.NominalTimeSeg2;
    HAL_FDCAN_MspInit(h);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b, uint32_t c,
                                               uint32_t d)
{
    (void)h;
    (void)a;
    (void)b;
    (void)c;
    (void)d;
    rec("HAL_FDCAN_ConfigGlobalFilter");
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h)
{
    (void)h;
    rec("HAL_FDCAN_Start");
    fake.fdcan_started = true;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, FDCAN_TxHeaderTypeDef *th,
                                                uint8_t *data)
{
    (void)h;
    if (!fake.fdcan_started) {
        violation("CAN TX before HAL_FDCAN_Start");
        return HAL_ERROR;
    }
    if (fake.ntx >= FAKE_MAX_FRAMES) {
        return HAL_ERROR;
    }
    fake_frame_t *f = &fake.tx[fake.ntx++];
    f->id = (uint16_t)th->Identifier;
    f->dlc = (uint8_t)th->DataLength;
    f->tick = fake.tick;
    memcpy(f->data, data, f->dlc > 8u ? 8u : f->dlc);
    return HAL_OK;
}

void fake_can_rx(uint16_t id, uint8_t dlc, const uint8_t *data)
{
    if (fake.nrx_q >= FAKE_MAX_FRAMES) {
        return;
    }
    fake_frame_t *f = &fake.rxq[fake.nrx_q++];
    memset(f, 0, sizeof(*f));
    f->id = id;
    f->dlc = dlc;
    if (data != NULL) {
        memcpy(f->data, data, dlc);
    }
}

uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h, uint32_t fifo)
{
    (void)h;
    (void)fifo;
    return (uint32_t)(fake.nrx_q - fake.rx_head);
}

HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo, FDCAN_RxHeaderTypeDef *rh,
                                         uint8_t *data)
{
    (void)h;
    (void)fifo;
    if (fake.rx_head >= fake.nrx_q) {
        return HAL_ERROR;
    }
    const fake_frame_t *f = &fake.rxq[fake.rx_head++];
    if (fake.rx_head == fake.nrx_q) {
        fake.rx_head = fake.nrx_q = 0;
    }
    rh->Identifier = f->id;
    rh->IdType = FDCAN_STANDARD_ID;
    rh->RxFrameType = FDCAN_DATA_FRAME;
    rh->DataLength = f->dlc;
    memcpy(data, f->data, 8);
    return HAL_OK;
}

/* ---- TIM5 (behaviour of HAL_TIM_Encoder_* in stm32g4xx_hal_tim.c f5929f4:
 * Stop and DeInit dereference htim->Instance) ---- */
static bool tim_handle_ok(TIM_HandleTypeDef *h, const char *what)
{
    if (h->Instance == NULL) {
        char b[64];
        snprintf(b, sizeof(b), "%s with NULL instance", what);
        violation(b);
        return false;
    }
    return true;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Init(TIM_HandleTypeDef *h, TIM_Encoder_InitTypeDef *e)
{
    rec("HAL_TIM_Encoder_Init");
    if (!tim_handle_ok(h, "HAL_TIM_Encoder_Init")) {
        return HAL_ERROR;
    }
    if (!fake.tim5_msp_done) {
        HAL_TIM_Encoder_MspInit(h);
        fake.tim5_msp_done = true;
    }
    fake.tim5_mode = e->EncoderMode;
    fake.tim5_inits++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_DeInit(TIM_HandleTypeDef *h)
{
    rec("HAL_TIM_Encoder_DeInit");
    if (!tim_handle_ok(h, "HAL_TIM_Encoder_DeInit")) {
        return HAL_ERROR;
    }
    if (fake.tim5_inits == 0u) {
        violation("HAL_TIM_Encoder_DeInit before init");
    }
    h->Instance->enabled = false;
    fake.tim5_msp_done = false;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *h, uint32_t ch)
{
    (void)ch;
    rec("HAL_TIM_Encoder_Start");
    if (!tim_handle_ok(h, "HAL_TIM_Encoder_Start")) {
        return HAL_ERROR;
    }
    h->Instance->enabled = true;
    fake.tim5_started = true;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Stop(TIM_HandleTypeDef *h, uint32_t ch)
{
    (void)ch;
    rec("HAL_TIM_Encoder_Stop");
    if (!tim_handle_ok(h, "HAL_TIM_Encoder_Stop")) {
        return HAL_ERROR;
    }
    if (!fake.tim5_started) {
        violation("HAL_TIM_Encoder_Stop before start");
    }
    h->Instance->enabled = false;
    fake.tim5_started = false;
    return HAL_OK;
}

/* ---- ADC ---- */
HAL_StatusTypeDef HAL_ADC_Init(ADC_HandleTypeDef *h)
{
    rec("HAL_ADC_Init");
    if (h->Instance != ADC1) {
        violation("HAL_ADC_Init without instance");
        return HAL_ERROR;
    }
    HAL_ADC_MspInit(h);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h, uint32_t mode)
{
    (void)h;
    (void)mode;
    rec("HAL_ADCEx_Calibration_Start");
    return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *h, ADC_ChannelConfTypeDef *c)
{
    h->Instance->channel = c->Channel;
    if (c->Channel < FAKE_ADC_CHANNELS) {
        fake.adc_reads[c->Channel]++;
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *h)
{
    (void)h;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *h, uint32_t timeout)
{
    (void)h;
    (void)timeout;
    return HAL_OK;
}

uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *h)
{
    uint32_t ch = h->Instance->channel;
    return ch < FAKE_ADC_CHANNELS ? fake.adc_value[ch] : 0u;
}

/* ---- TIM PWM and IWDG (lane H motion image) ---- */
/* The no-motion image has no PWM MSP; the motion image overrides this. */
__attribute__((weak)) void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *h)
{
    (void)h;
}

HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *h)
{
    if (h->Instance == NULL) {
        violation("HAL_TIM_PWM_Init without instance");
        return HAL_ERROR;
    }
    rec(h->Instance == TIM3 ? "HAL_TIM_PWM_Init TIM3" : "HAL_TIM_PWM_Init TIM4");
    if (fake.pwm_fail == 1) {
        return HAL_ERROR;
    }
    HAL_TIM_PWM_MspInit(h);
    h->Instance->ARR = h->Init.Period;
    h->Instance->PSC = h->Init.Prescaler;
    fake.pwm_inits++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *h, TIM_OC_InitTypeDef *oc, uint32_t ch)
{
    if (oc->Pulse != 0u) {
        violation("PWM channel configured with a non-zero initial pulse");
    }
    h->Instance->CCR[ch / 4u] = oc->Pulse;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t ch)
{
    if (fake.pwm_fail == 2 && h->Instance == TIM4) {
        return HAL_ERROR;
    }
    h->Instance->pwm_on[ch / 4u] = true;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *h, uint32_t ch)
{
    h->Instance->pwm_on[ch / 4u] = false;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef *h)
{
    rec("HAL_IWDG_Init");
    fake.iwdg_started = true;
    fake.iwdg_pr = h->Init.Prescaler;
    fake.iwdg_rlr = h->Init.Reload;
    fake.last_refresh_tick = fake.tick;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *h)
{
    (void)h;
    if (!fake.iwdg_started) {
        violation("IWDG refresh before init");
    }
    fake.iwdg_refreshes++;
    fake.last_refresh_tick = fake.tick;
    if (fake.on_refresh != NULL) {
        fake.on_refresh();
    }
    return HAL_OK;
}
