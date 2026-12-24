/* SPDX-License-Identifier: MIT */
#ifndef BOARD_H
#define BOARD_H

/* NUCLEO-G491RE and NUCLEO-G474RE board layer of CTL-017: registers only (CMSIS), no HAL. */
#include "oamr/can_tx_tracker.h"
#include "oamr/lift_node.h"

#include <stdbool.h>
#include <stdint.h>

/* board_early.c: SystemInit, the first code after reset (before .data and .bss): every bridge
 * input low, PB9/PA15 high impedance, UCPD dead-battery pull-downs off, then the device check
 * (board_id.h: on the wrong device it stops there, outputs low), FPU on. */
void SystemInit(void);
void board_bridge_off(void);

/* board_clock.c */
bool board_clock_init(void);      /* 170 MHz from HSE; false if HSE or the PLL does not start */
uint32_t board_ms(void);          /* SysTick milliseconds */
uint32_t board_us_counter(void);  /* TIM2, 1 MHz, 32 bit */

/* board_bridge.c: the IFX007T port (INH and IN levels) */
void board_bridge_write_inh(void *ctx, bool u, bool v, bool w);
void board_bridge_write_in(void *ctx, bool u, bool v, bool w);

/* board_hall.c: TIM20 quadrature counter */
void board_hall_init(void);
uint16_t board_hall_counter(void *ctx);
bool board_hall_supply_ok(void *ctx);

/* board_adc.c: ADC1, VS on IN1, IS on IN7 */
bool board_adc_init(void);
bool board_adc_read(void *ctx, uint16_t *vs_raw, uint16_t *is_raw);

/* board_can.c: FDCAN1, classic CAN 500 kbit/s, transmit through the platform-fw tracker */
typedef struct {
    oamr_can_tx_t tx;
    uint64_t now_us;
    uint32_t rx_lost;
    uint32_t bus_off;
} board_can_t;

bool board_can_init(board_can_t *can, const lift_node_config_t *cfg);
bool board_can_receive(board_can_t *can, lift_frame_t *f);
bool board_can_send(void *ctx, const lift_frame_t *f, bool priority); /* ctx: board_can_t */
/* Once per pass before receiving: true if frames or the bus were lost (receive overrun, bus-off)
 * since the last call; bus-off recovery is started after that is reported. */
bool board_can_service(board_can_t *can, uint64_t now_us);

/* board_iwdg.c */
uint8_t board_reset_cause(void); /* read and clear the reset flags */
void board_iwdg_start(void);
void board_iwdg_refresh(void);

#endif /* BOARD_H */
