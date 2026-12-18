/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Test-side view of the fake HAL (see stm32g4xx_hal.h in this folder).
 */
#ifndef FAKE_HAL_H
#define FAKE_HAL_H

#include <setjmp.h>

#include "stm32g4xx_hal.h"

#define FAKE_MAX_CALLS 512
#define FAKE_MAX_FRAMES 4096
#define FAKE_ADC_CHANNELS 32u

enum { FAKE_EXIT_NONE = 0, FAKE_EXIT_DONE = 1, FAKE_EXIT_ERROR = 2, FAKE_EXIT_RESET = 3 };

typedef struct {
    uint16_t id;
    uint8_t dlc;
    uint8_t data[8];
    uint32_t tick;
} fake_frame_t;

typedef struct {
    char calls[FAKE_MAX_CALLS][48];
    int ncalls;
    int violations;
    jmp_buf exit_jmp;
    uint32_t tick;
    uint32_t loop_ticks;
    uint32_t max_ticks;
    void (*on_tick)(uint32_t now);
    bool hse_fails;
    bool fdcan_started;
    uint32_t fdcan_prescaler, fdcan_tq;
    bool tim5_started, tim5_msp_done;
    /* lane H motion image */
    bool iwdg_started;
    uint32_t iwdg_pr, iwdg_rlr, iwdg_refreshes;
    uint32_t last_refresh_tick;
    int pwm_inits;
    int pwm_fail;              /* 1: HAL_TIM_PWM_Init fails, 2: HAL_TIM_PWM_Start fails (TIM4) */
    void (*on_refresh)(void);
    uint32_t tim5_inits, tim5_mode;
    uint32_t adc_value[FAKE_ADC_CHANNELS];
    uint32_t adc_reads[FAKE_ADC_CHANNELS];
    fake_frame_t tx[FAKE_MAX_FRAMES];
    int ntx;
    uint32_t dev_id;           /* DBGMCU DEV_ID returned by HAL_GetDEVID */
    bool rd_enabled;           /* UCPD1 dead-battery Rd (PWR_CR3.UCPD1_DBDIS clear) */
    fake_frame_t rxq[FAKE_MAX_FRAMES];
    int nrx_q, rx_head;
} fake_hal_t;

extern fake_hal_t fake;

void fake_hal_reset(void);
void fake_gpio_hw_reset(void);
int fake_pin_level(GPIO_TypeDef *port, int pin);
int fake_hal_find(const char *what, int from);
int fake_hal_count(const char *what);
void fake_hal_stop(int code);
void fake_can_rx(uint16_t id, uint8_t dlc, const uint8_t *data);

#endif
