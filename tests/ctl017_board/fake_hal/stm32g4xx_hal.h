/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * Minimal host fake of the STM32G4 HAL, only what
 * firmware/ctl017/board/nucleo_g474re/board_main.c uses. It records every
 * call in order (fake_hal.c) so the board startup test can check the
 * sequence. Behaviour that matters for review item U21-2 is modelled after
 * the pinned ST HAL (stm32g4xx_hal_driver f5929f4): HAL_TIM_Encoder_Stop
 * and HAL_TIM_Encoder_DeInit dereference htim->Instance; the fake records
 * a violation instead of crashing when the instance is NULL or the timer
 * was never started. Not a model of the hardware.
 */
#ifndef FAKE_STM32G4XX_HAL_H
#define FAKE_STM32G4XX_HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
#define ENABLE  1u
#define DISABLE 0u

/* ---- GPIO ---- */
typedef struct {
    char name;
    uint16_t odr;
    uint16_t idr;
    uint32_t mode[16];       /* GPIO_MODE_* (2-bit MODER field) */
    uint32_t pull[16];       /* GPIO_* pull (2-bit PUPDR field) */
    bool configured[16];     /* touched by HAL_GPIO_Init since reset */
} GPIO_TypeDef;
/* RM0440 Rev 9 reset values (p. 355, 356): MODER port A 0xABFF FFFF,
 * port B 0xFFFF FEBF, others 0xFFFF FFFF; PUPDR port A 0x6400 0000, port B
 * 0x0000 0100, others 0. fake_gpio_hw_reset() loads them into mode/pull. */
#define FAKE_MODER_RESET_A 0xABFFFFFFu
#define FAKE_MODER_RESET_B 0xFFFFFEBFu
#define FAKE_MODER_RESET_X 0xFFFFFFFFu
#define FAKE_PUPDR_RESET_A 0x64000000u
#define FAKE_PUPDR_RESET_B 0x00000100u
#define FAKE_PUPDR_RESET_X 0x00000000u
extern GPIO_TypeDef fake_gpioa, fake_gpiob, fake_gpioc, fake_gpiod;
#define GPIOA (&fake_gpioa)
#define GPIOB (&fake_gpiob)
#define GPIOC (&fake_gpioc)
#define GPIOD (&fake_gpiod)
#define GPIO_PIN_0  ((uint16_t)0x0001)
#define GPIO_PIN_1  ((uint16_t)0x0002)
#define GPIO_PIN_2  ((uint16_t)0x0004)
#define GPIO_PIN_3  ((uint16_t)0x0008)
#define GPIO_PIN_4  ((uint16_t)0x0010)
#define GPIO_PIN_5  ((uint16_t)0x0020)
#define GPIO_PIN_6  ((uint16_t)0x0040)
#define GPIO_PIN_7  ((uint16_t)0x0080)
#define GPIO_PIN_8  ((uint16_t)0x0100)
#define GPIO_PIN_9  ((uint16_t)0x0200)
#define GPIO_PIN_10 ((uint16_t)0x0400)
#define GPIO_PIN_11 ((uint16_t)0x0800)
#define GPIO_PIN_12 ((uint16_t)0x1000)
#define GPIO_PIN_13 ((uint16_t)0x2000)
#define GPIO_PIN_14 ((uint16_t)0x4000)
#define GPIO_PIN_15 ((uint16_t)0x8000)
#define GPIO_MODE_INPUT     0x0u
#define GPIO_MODE_OUTPUT_PP 0x1u
#define GPIO_MODE_AF_PP     0x2u
#define GPIO_MODE_ANALOG    0x3u
#define GPIO_NOPULL   0x0u
#define GPIO_PULLUP   0x1u
#define GPIO_PULLDOWN 0x2u
#define GPIO_SPEED_FREQ_LOW 0x0u
#define GPIO_AF1_TIM5   1u
#define GPIO_AF2_TIM5   2u
#define GPIO_AF9_FDCAN1 9u
typedef struct {
    uint32_t Pin;
    uint32_t Mode;
    uint32_t Pull;
    uint32_t Speed;
    uint32_t Alternate;
} GPIO_InitTypeDef;
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState s);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);

/* ---- Core, RCC, PWR ---- */
void HAL_Init(void);
uint32_t HAL_GetTick(void);
void HAL_IncTick(void);
void HAL_NVIC_SystemReset(void);
#define READ_BIT(reg, bit) ((reg) & (bit))
typedef struct {
    uint32_t CR3;
} PWR_TypeDef;
extern PWR_TypeDef fake_pwr;
#define PWR (&fake_pwr)
#define PWR_CR3_UCPD_DBDIS (1UL << 14)   /* RM0440 p. 255 */
typedef struct {
    uint32_t OPTR;
} FLASH_TypeDef;
extern FLASH_TypeDef fake_flash;
#define FLASH (&fake_flash)
void HAL_PWREx_DisableUCPDDeadBattery(void);
uint32_t HAL_GetDEVID(void);
#define __HAL_RCC_PWR_CLK_ENABLE() fake_clk_enable("PWR")
void __WFI(void);
void __disable_irq(void);

typedef struct {
    uint32_t PLLState, PLLSource, PLLM, PLLN, PLLP, PLLQ, PLLR;
} RCC_PLLInitTypeDef;
typedef struct {
    uint32_t OscillatorType, HSEState, HSIState, HSICalibrationValue, LSIState;
    RCC_PLLInitTypeDef PLL;
} RCC_OscInitTypeDef;
typedef struct {
    uint32_t ClockType, SYSCLKSource, AHBCLKDivider, APB1CLKDivider, APB2CLKDivider;
} RCC_ClkInitTypeDef;
typedef struct {
    uint32_t PeriphClockSelection, FdcanClockSelection, Adc12ClockSelection;
} RCC_PeriphCLKInitTypeDef;
#define PWR_REGULATOR_VOLTAGE_SCALE1_BOOST 0u
#define RCC_OSCILLATORTYPE_HSE 0x1u
#define RCC_OSCILLATORTYPE_HSI 0x2u
#define RCC_OSCILLATORTYPE_LSI 0x8u
#define RCC_HSE_ON 1u
#define RCC_HSI_ON 1u
#define RCC_LSI_ON 1u
#define RCC_HSICALIBRATION_DEFAULT 0x40u
#define RCC_PLL_ON 2u
#define RCC_PLLSOURCE_HSE 3u
#define RCC_PLLSOURCE_HSI 2u
#define RCC_PLLM_DIV4 4u
#define RCC_PLLM_DIV6 6u
#define RCC_PLLP_DIV2 2u
#define RCC_PLLQ_DIV2 2u
#define RCC_PLLR_DIV2 2u
#define RCC_CLOCKTYPE_SYSCLK 0x1u
#define RCC_CLOCKTYPE_HCLK   0x2u
#define RCC_CLOCKTYPE_PCLK1  0x4u
#define RCC_CLOCKTYPE_PCLK2  0x8u
#define RCC_SYSCLKSOURCE_PLLCLK 3u
#define RCC_SYSCLK_DIV1 0u
#define RCC_HCLK_DIV1 0u
#define FLASH_LATENCY_4 4u
#define RCC_PERIPHCLK_FDCAN 0x1000u
#define RCC_PERIPHCLK_ADC12 0x4000u
#define RCC_FDCANCLKSOURCE_PCLK1 2u
#define RCC_ADC12CLKSOURCE_SYSCLK 2u
HAL_StatusTypeDef HAL_PWREx_ControlVoltageScaling(uint32_t s);
HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *o);
HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef *c, uint32_t latency);
HAL_StatusTypeDef HAL_RCCEx_PeriphCLKConfig(RCC_PeriphCLKInitTypeDef *p);

#define RCC_FLAG_PINRST  0u
#define RCC_FLAG_BORRST  1u
#define RCC_FLAG_SFTRST  2u
#define RCC_FLAG_IWDGRST 3u
#define RCC_FLAG_WWDGRST 4u
#define RCC_FLAG_LPWRRST 5u
#define RCC_FLAG_OBLRST  6u
extern uint32_t fake_reset_flags;
#define __HAL_RCC_GET_FLAG(f) ((fake_reset_flags >> (f)) & 1u)
#define __HAL_RCC_CLEAR_RESET_FLAGS() (fake_reset_flags = 0u)
void fake_clk_enable(const char *what);
#define __HAL_RCC_GPIOA_CLK_ENABLE() fake_clk_enable("GPIOA")
#define __HAL_RCC_GPIOB_CLK_ENABLE() fake_clk_enable("GPIOB")
#define __HAL_RCC_GPIOC_CLK_ENABLE() fake_clk_enable("GPIOC")
#define __HAL_RCC_GPIOD_CLK_ENABLE() fake_clk_enable("GPIOD")
#define __HAL_RCC_FDCAN_CLK_ENABLE() fake_clk_enable("FDCAN")
#define __HAL_RCC_TIM5_CLK_ENABLE()  fake_clk_enable("TIM5")
#define __HAL_RCC_ADC12_CLK_ENABLE() fake_clk_enable("ADC12")

/* ---- FDCAN ---- */
typedef struct {
    uint32_t CCCR;
    uint32_t PSR;
} FDCAN_GlobalTypeDef;
extern FDCAN_GlobalTypeDef fake_fdcan1;
#define FDCAN1 (&fake_fdcan1)
#define FDCAN_CCCR_INIT 0x1u
#define FDCAN_PSR_BO    0x80u
typedef struct {
    uint32_t ClockDivider, FrameFormat, Mode, AutoRetransmission, TransmitPause, ProtocolException;
    uint32_t NominalPrescaler, NominalSyncJumpWidth, NominalTimeSeg1, NominalTimeSeg2;
    uint32_t DataPrescaler, DataSyncJumpWidth, DataTimeSeg1, DataTimeSeg2;
    uint32_t StdFiltersNbr, ExtFiltersNbr, TxFifoQueueMode;
} FDCAN_InitTypeDef;
typedef struct {
    FDCAN_GlobalTypeDef *Instance;
    FDCAN_InitTypeDef Init;
} FDCAN_HandleTypeDef;
typedef struct {
    uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator, BitRateSwitch, FDFormat,
        TxEventFifoControl, MessageMarker;
} FDCAN_TxHeaderTypeDef;
typedef struct {
    uint32_t Identifier, IdType, RxFrameType, DataLength;
} FDCAN_RxHeaderTypeDef;
#define FDCAN_CLOCK_DIV1 0u
#define FDCAN_FRAME_CLASSIC 0u
#define FDCAN_MODE_NORMAL 0u
#define FDCAN_TX_FIFO_OPERATION 0u
#define FDCAN_ACCEPT_IN_RX_FIFO0 0u
#define FDCAN_REJECT 2u
#define FDCAN_FILTER_REMOTE 0u
#define FDCAN_REJECT_REMOTE 1u
#define FDCAN_RX_FIFO0 0x40u
#define FDCAN_STANDARD_ID 0u
#define FDCAN_EXTENDED_ID 0x40000000u
#define FDCAN_DATA_FRAME 0u
#define FDCAN_REMOTE_FRAME 0x20000000u
#define FDCAN_ESI_ACTIVE 0u
#define FDCAN_BRS_OFF 0u
#define FDCAN_CLASSIC_CAN 0u
#define FDCAN_NO_TX_EVENTS 0u
#define FDCAN_DLC_BYTES_0 0x0u
#define FDCAN_DLC_BYTES_1 0x1u
#define FDCAN_DLC_BYTES_2 0x2u
#define FDCAN_DLC_BYTES_3 0x3u
#define FDCAN_DLC_BYTES_4 0x4u
#define FDCAN_DLC_BYTES_5 0x5u
#define FDCAN_DLC_BYTES_6 0x6u
#define FDCAN_DLC_BYTES_7 0x7u
#define FDCAN_DLC_BYTES_8 0x8u
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b, uint32_t c,
                                               uint32_t d);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, FDCAN_TxHeaderTypeDef *th,
                                                uint8_t *data);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h, uint32_t fifo);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo, FDCAN_RxHeaderTypeDef *rh,
                                         uint8_t *data);
void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *h);

/* ---- TIM ---- */
typedef struct {
    uint32_t CNT;
    bool enabled;
    uint32_t ARR, PSC, CCR[4];
    bool pwm_on[4];
} TIM_TypeDef;
extern TIM_TypeDef fake_tim5, fake_tim3, fake_tim4;
#define TIM5 (&fake_tim5)
#define TIM3 (&fake_tim3)
#define TIM4 (&fake_tim4)
typedef struct {
    uint32_t Prescaler, CounterMode, Period, ClockDivision, AutoReloadPreload;
} TIM_Base_InitTypeDef;
typedef struct {
    TIM_TypeDef *Instance;
    TIM_Base_InitTypeDef Init;
} TIM_HandleTypeDef;
typedef struct {
    uint32_t EncoderMode;
    uint32_t IC1Polarity, IC1Selection, IC1Prescaler, IC1Filter;
    uint32_t IC2Polarity, IC2Selection, IC2Prescaler, IC2Filter;
} TIM_Encoder_InitTypeDef;
#define TIM_COUNTERMODE_UP 0u
#define TIM_CLOCKDIVISION_DIV1 0u
#define TIM_AUTORELOAD_PRELOAD_DISABLE 0u
#define TIM_ENCODERMODE_TI1 1u
#define TIM_ENCODERMODE_TI12 3u
#define TIM_ENCODERMODE_X1_TI1 0x10000u
#define TIM_ICPOLARITY_RISING 0u
#define TIM_ICSELECTION_DIRECTTI 1u
#define TIM_ICPSC_DIV1 0u
#define TIM_CHANNEL_ALL 0x3Cu
#define __HAL_TIM_GET_COUNTER(h) ((h)->Instance->CNT)
/* PWM (lane H motion image) */
typedef struct {
    uint32_t OCMode, Pulse, OCPolarity, OCNPolarity, OCFastMode, OCIdleState, OCNIdleState;
} TIM_OC_InitTypeDef;
#define TIM_OCMODE_PWM1 0x60u
#define TIM_OCPOLARITY_HIGH 0u
#define TIM_OCNPOLARITY_HIGH 0u
#define TIM_OCFAST_DISABLE 0u
#define TIM_OCIDLESTATE_RESET 0u
#define TIM_OCNIDLESTATE_RESET 0u
#define TIM_CHANNEL_1 0x0u
#define TIM_CHANNEL_2 0x4u
#define __HAL_TIM_SET_COMPARE(h, ch, v) ((h)->Instance->CCR[(ch) / 4u] = (v))
#define __HAL_TIM_GET_COMPARE(h, ch) ((h)->Instance->CCR[(ch) / 4u])
HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *h);
HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *h, TIM_OC_InitTypeDef *oc, uint32_t ch);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t ch);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *h, uint32_t ch);
void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *h);
#define __HAL_RCC_TIM3_CLK_ENABLE() fake_clk_enable("TIM3")
#define __HAL_RCC_TIM4_CLK_ENABLE() fake_clk_enable("TIM4")
#define GPIO_AF2_TIM3 2u
#define GPIO_AF2_TIM4 2u

/* ---- IWDG ---- */
typedef struct {
    uint32_t dummy;
} IWDG_TypeDef;
extern IWDG_TypeDef fake_iwdg;
#define IWDG (&fake_iwdg)
typedef struct {
    uint32_t Prescaler, Reload, Window;
} IWDG_InitTypeDef;
typedef struct {
    IWDG_TypeDef *Instance;
    IWDG_InitTypeDef Init;
} IWDG_HandleTypeDef;
#define IWDG_PRESCALER_4 0u
#define IWDG_WINDOW_DISABLE 0x0FFFu
HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef *h);
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *h);
HAL_StatusTypeDef HAL_TIM_Encoder_Init(TIM_HandleTypeDef *h, TIM_Encoder_InitTypeDef *e);
HAL_StatusTypeDef HAL_TIM_Encoder_DeInit(TIM_HandleTypeDef *h);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *h, uint32_t ch);
HAL_StatusTypeDef HAL_TIM_Encoder_Stop(TIM_HandleTypeDef *h, uint32_t ch);
void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *h);

/* ---- ADC ---- */
typedef struct {
    uint32_t channel;
} ADC_TypeDef;
extern ADC_TypeDef fake_adc1;
#define ADC1 (&fake_adc1)
typedef struct {
    uint32_t ClockPrescaler, Resolution, DataAlign, ScanConvMode, EOCSelection, ContinuousConvMode,
        NbrOfConversion, ExternalTrigConv, Overrun;
} ADC_InitTypeDef;
typedef struct {
    ADC_TypeDef *Instance;
    ADC_InitTypeDef Init;
} ADC_HandleTypeDef;
typedef struct {
    uint32_t Channel, Rank, SamplingTime, SingleDiff, OffsetNumber;
} ADC_ChannelConfTypeDef;
#define ADC_CLOCK_ASYNC_DIV4 0u
#define ADC_RESOLUTION_12B 0u
#define LL_ADC_RESOLUTION_12B 0u
#define ADC_DATAALIGN_RIGHT 0u
#define ADC_SCAN_DISABLE 0u
#define ADC_EOC_SINGLE_CONV 0u
#define ADC_SOFTWARE_START 0u
#define ADC_OVR_DATA_OVERWRITTEN 0u
#define ADC_SINGLE_ENDED 0u
#define ADC_REGULAR_RANK_1 1u
#define ADC_SAMPLETIME_47CYCLES_5 4u
#define ADC_OFFSET_NONE 0u
/* Channel numbers: distinct values only (the fake keys its samples on them). */
#define ADC_CHANNEL_1 1u
#define ADC_CHANNEL_2 2u
#define ADC_CHANNEL_7 7u
#define ADC_CHANNEL_15 15u
#define ADC_CHANNEL_17 17u
#define ADC_CHANNEL_VREFINT 18u
#define __LL_ADC_CALC_VREFANALOG_VOLTAGE(raw, res) ((uint32_t)(3000u * 1500u / (raw)))
HAL_StatusTypeDef HAL_ADC_Init(ADC_HandleTypeDef *h);
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h, uint32_t mode);
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *h, ADC_ChannelConfTypeDef *c);
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *h);
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *h, uint32_t timeout);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *h);
void HAL_ADC_MspInit(ADC_HandleTypeDef *h);

#endif
