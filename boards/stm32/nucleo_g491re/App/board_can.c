/* SPDX-License-Identifier: MIT */
#include "board.h"
#include "board_pins.h"

#include <string.h>

/*
 * FDCAN1, classic CAN, 500 kbit/s from PCLK1 = 170 MHz: prescaler 10, 1 + 29 + 4 tq, SJW 4, sample
 * point 88.2 %. Message RAM layout of the STM32G4 (RM0440 44.3.3): 28 standard filters, 8 extended,
 * RX FIFO 0 and 1 with 3 elements, TX event FIFO 3, 3 TX buffers in FIFO mode; element size 18 words.
 * Two dual-ID filters pass the four identifiers CTL-017 receives into RX FIFO 0; everything else,
 * extended and remote frames are rejected in hardware.
 */

#define RAM_FILTERS (SRAMCAN_BASE + 0x000u)
#define RAM_RXFIFO0 (SRAMCAN_BASE + 0x0B0u)
#define RAM_TXBUF (SRAMCAN_BASE + 0x278u)
#define RAM_SIZE 0x350u
#define ELEMENT_BYTES 72u
#define INIT_TIMEOUT 1000000u

static volatile uint32_t *ram(uint32_t addr)
{
    return (volatile uint32_t *)addr;
}

static uint32_t filter_dual(uint32_t id1, uint32_t id2)
{
    return (1u << 30) | (1u << 27) | (id1 << 16) | id2; /* SFT dual ID, SFEC store in FIFO 0 */
}

static uint32_t hw_free_level(void *ctx)
{
    (void)ctx;
    return FDCAN1->TXFQS & FDCAN_TXFQS_TFFL;
}

static bool hw_add(void *ctx, const void *frame, uint32_t *element_index)
{
    const lift_frame_t *f = frame;
    uint32_t idx;
    volatile uint32_t *e;
    uint32_t w[2] = {0u, 0u};

    (void)ctx;
    if ((FDCAN1->TXFQS & FDCAN_TXFQS_TFQF) != 0u) {
        return false;
    }
    idx = (FDCAN1->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
    e = ram(RAM_TXBUF + idx * ELEMENT_BYTES);
    (void)memcpy(w, f->data, f->dlc > 8u ? 8u : f->dlc);
    e[0] = ((uint32_t)f->id & 0x7FFu) << 18;
    e[1] = ((uint32_t)f->dlc & 0xFu) << 16;
    e[2] = w[0];
    e[3] = w[1];
    FDCAN1->TXBAR = 1u << idx;
    *element_index = idx;
    return true;
}

static uint32_t hw_pending(void *ctx)
{
    (void)ctx;
    return FDCAN1->TXBRP;
}

static uint32_t hw_occurred(void *ctx)
{
    (void)ctx;
    return FDCAN1->TXBTO;
}

static uint32_t hw_cancelled(void *ctx)
{
    (void)ctx;
    return FDCAN1->TXBCF;
}

static void hw_cancel(void *ctx, uint32_t mask)
{
    (void)ctx;
    FDCAN1->TXBCR = mask;
}

static const oamr_can_tx_hw_t tx_hw = {hw_free_level, hw_add, hw_pending, hw_occurred, hw_cancelled, hw_cancel};

static void pin_af(uint32_t pin)
{
    volatile uint32_t *afr = &BOARD_CAN_PORT->AFR[pin / 8u];
    const uint32_t shift = (pin % 8u) * 4u;

    *afr = (*afr & ~(0xFu << shift)) | (BOARD_CAN_AF << shift);
    BOARD_CAN_PORT->OSPEEDR |= 2u << (pin * 2u);
    BOARD_CAN_PORT->MODER = (BOARD_CAN_PORT->MODER & ~(3u << (pin * 2u))) | (2u << (pin * 2u));
}

static bool wait_init(bool set)
{
    uint32_t n;

    for (n = 0u; n < INIT_TIMEOUT; ++n) {
        if (((FDCAN1->CCCR & FDCAN_CCCR_INIT) != 0u) == set) {
            return true;
        }
    }
    return false;
}

bool board_can_init(board_can_t *can, const lift_node_config_t *cfg)
{
    uint32_t a;

    (void)memset(can, 0, sizeof(*can));
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_FDCANSEL) | RCC_CCIPR_FDCANSEL_1; /* PCLK1 */
    RCC->APB1ENR1 |= RCC_APB1ENR1_FDCANEN;
    (void)RCC->APB1ENR1;
    pin_af(BOARD_CAN_RX_PIN);
    pin_af(BOARD_CAN_TX_PIN);

    FDCAN1->CCCR |= FDCAN_CCCR_INIT;
    if (!wait_init(true)) {
        return false;
    }
    FDCAN1->CCCR |= FDCAN_CCCR_CCE;
    FDCAN1->CCCR &= ~(FDCAN_CCCR_FDOE | FDCAN_CCCR_BRSE | FDCAN_CCCR_DAR | FDCAN_CCCR_TEST | FDCAN_CCCR_MON | FDCAN_CCCR_ASM);
    FDCAN_CONFIG->CKDIV = 0u;
    FDCAN1->NBTP = ((4u - 1u) << FDCAN_NBTP_NSJW_Pos) | ((10u - 1u) << FDCAN_NBTP_NBRP_Pos) |
                   ((29u - 1u) << FDCAN_NBTP_NTSEG1_Pos) | ((4u - 1u) << FDCAN_NBTP_NTSEG2_Pos);
    for (a = 0u; a < RAM_SIZE; a += 4u) {
        *ram(SRAMCAN_BASE + a) = 0u;
    }
    *ram(RAM_FILTERS + 0u) = filter_dual(0x000u, 0x700u + cfg->master_id);
    *ram(RAM_FILTERS + 4u) = filter_dual(0x200u + cfg->node_id, 0x400u + cfg->node_id);
    FDCAN1->RXGFC = (2u << FDCAN_RXGFC_LSS_Pos) | (2u << FDCAN_RXGFC_ANFS_Pos) | (2u << FDCAN_RXGFC_ANFE_Pos) |
                    FDCAN_RXGFC_RRFS | FDCAN_RXGFC_RRFE;
    FDCAN1->TXBC = 0u;
    FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
    if (!wait_init(false)) {
        return false;
    }
    return oamr_can_tx_init(&can->tx, &tx_hw, NULL, 1u, 1u);
}

bool board_can_receive(board_can_t *can, lift_frame_t *f)
{
    const uint32_t status = FDCAN1->RXF0S;
    uint32_t idx;
    volatile uint32_t *e;
    uint32_t w[2];

    (void)can;
    if ((status & FDCAN_RXF0S_F0FL) == 0u) {
        return false;
    }
    idx = (status & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
    e = ram(RAM_RXFIFO0 + idx * ELEMENT_BYTES);
    f->id = (uint16_t)((e[0] >> 18) & 0x7FFu);
    f->dlc = (uint8_t)((e[1] >> 16) & 0xFu);
    if (f->dlc > 8u) {
        f->dlc = 8u; /* classic CAN: DLC 9 to 15 carry 8 bytes */
    }
    w[0] = e[2];
    w[1] = e[3];
    (void)memcpy(f->data, w, 8u);
    FDCAN1->RXF0A = idx;
    return true;
}

bool board_can_send(void *ctx, const lift_frame_t *f, bool priority)
{
    board_can_t *can = ctx;
    const oamr_can_tx_result_t r =
        oamr_can_tx_send(&can->tx, f, f->id, priority ? OAMR_CAN_TX_CLASS_CONTROL : OAMR_CAN_TX_CLASS_OTHER, can->now_us);

    return r == OAMR_CAN_TX_SENT;
}

bool board_can_service(board_can_t *can, uint64_t now_us)
{
    bool lost = false;

    can->now_us = now_us;
    oamr_can_tx_poll(&can->tx, now_us);
    if ((FDCAN1->IR & FDCAN_IR_RF0L) != 0u) {
        FDCAN1->IR = FDCAN_IR_RF0L;
        can->rx_lost++;
        lost = true;
    }
    if ((FDCAN1->PSR & FDCAN_PSR_BO) != 0u && (FDCAN1->CCCR & FDCAN_CCCR_INIT) != 0u) {
        can->bus_off++;
        lost = true;
        FDCAN1->CCCR &= ~FDCAN_CCCR_INIT; /* recovery after 129 x 11 recessive bits */
    }
    return lost;
}
