/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#include <string.h>
#include "board.h"
#include "hpm_clock_drv.h"
#include "hpm_uart_drv.h"
#include "hpm_dmav2_drv.h"
#include "hpm_dmamux_drv.h"
#include "hpm_common.h"

#ifndef HPMSOC_HAS_HPMSDK_DMAV2
#error "This example requires DMAv2 (circular RX with infinite loop mode)"
#endif

#define TEST_UART                   BOARD_CONSOLE_UART_BASE
#define TEST_UART_CLK_NAME          BOARD_CONSOLE_UART_CLK_NAME
#define TEST_UART_TX_DMA_REQ        BOARD_CONSOLE_UART_TX_DMA_REQ
#define TEST_UART_RX_DMA_REQ        BOARD_CONSOLE_UART_RX_DMA_REQ

#define TEST_UART_DMA_CONTROLLER    BOARD_APP_DMA0
#define TEST_UART_DMAMUX_CONTROLLER BOARD_APP_DMAMUX
#define TEST_UART_TX_DMA_CHN        (0U)
#define TEST_UART_RX_DMA_CHN        (1U)
#define TEST_UART_TX_DMAMUX_CHN     DMA_SOC_CHN_TO_DMAMUX_CHN(TEST_UART_DMA_CONTROLLER, TEST_UART_TX_DMA_CHN)
#define TEST_UART_RX_DMAMUX_CHN     DMA_SOC_CHN_TO_DMAMUX_CHN(TEST_UART_DMA_CONTROLLER, TEST_UART_RX_DMA_CHN)
#define TEST_UART_DMA_IRQ           BOARD_APP_DMA0_IRQ

#define RX_DMA_BUF_SIZE  (256U)                      /* power of two, DMA circular buffer */
#define RING_BUF_SIZE    (1024U)                     /* power of two, software RX/TX ring */
#define RING_MASK        (RING_BUF_SIZE - 1U)

typedef struct {
    uint8_t buf[RING_BUF_SIZE];
    volatile uint32_t head;
    volatile uint32_t tail;
    volatile uint32_t dropped;
} ring_buf_t;

ATTR_PLACE_AT_NONCACHEABLE_BSS_WITH_ALIGNMENT(4) static uint8_t rx_dma_buf[RX_DMA_BUF_SIZE];
ATTR_PLACE_AT_NONCACHEABLE_BSS_WITH_ALIGNMENT(4) static ring_buf_t rx_ring;
ATTR_PLACE_AT_NONCACHEABLE_BSS_WITH_ALIGNMENT(4) static ring_buf_t tx_ring;

static uint32_t rx_dma_read_idx;
static volatile uint32_t tx_dma_bytes;
static volatile bool tx_dma_done = true;

static inline uint32_t ring_count(const ring_buf_t *r)
{
    return (r->head - r->tail) & RING_MASK;
}

/* Overwrite the oldest bytes when the ring is full, so streaming never stalls. */
static void ring_push(ring_buf_t *r, const uint8_t *data, uint32_t len)
{
    uint32_t space = (RING_BUF_SIZE - 1U) - ring_count(r);
    if (len > space) {
        uint32_t lost = len - space;
        r->tail = (r->tail + lost) & RING_MASK;
        r->dropped += lost;
    }

    uint32_t first = RING_BUF_SIZE - r->head;
    if (first > len) {
        first = len;
    }
    memcpy(&r->buf[r->head], data, first);
    if (len > first) {
        memcpy(&r->buf[0], data + first, len - first);
    }
    r->head = (r->head + len) & RING_MASK;
}

SDK_DECLARE_EXT_ISR_M(TEST_UART_DMA_IRQ, dma_isr)
void dma_isr(void)
{
    if (dma_check_transfer_status(TEST_UART_DMA_CONTROLLER, TEST_UART_TX_DMA_CHN) & DMA_CHANNEL_STATUS_TC) {
        tx_dma_done = true;
    }
}

static void uart_dma_init(void)
{
    hpm_stat_t stat;
    uart_config_t config = {0};
    dma_handshake_config_t dma_config;

    /* If TEST_UART is same as BOARD_CONSOLE_UART_BASE, it has been initialized in board_init(). */
    board_init_uart(TEST_UART);
    uart_default_config(TEST_UART, &config);
    config.fifo_enable = true;
    config.dma_enable = true;
    config.src_freq_in_hz = clock_get_frequency(TEST_UART_CLK_NAME);
    config.tx_fifo_level = uart_tx_fifo_trg_not_full;
    config.rx_fifo_level = uart_rx_fifo_trg_not_empty;
    stat = uart_init(TEST_UART, &config);
    if (stat != status_success) {
        printf("failed to initialize uart\n");
        while (1) {
        }
    }

    intc_m_enable_irq_with_priority(TEST_UART_DMA_IRQ, 1);
    dmamux_config(TEST_UART_DMAMUX_CONTROLLER, TEST_UART_RX_DMAMUX_CHN, TEST_UART_RX_DMA_REQ, true);
    dmamux_config(TEST_UART_DMAMUX_CONTROLLER, TEST_UART_TX_DMAMUX_CHN, TEST_UART_TX_DMA_REQ, true);

    /* RX: continuous circular DMA, no interrupt; the main loop polls the remaining size. */
    dma_default_handshake_config(TEST_UART_DMA_CONTROLLER, &dma_config);
    dma_config.ch_index = TEST_UART_RX_DMA_CHN;
    dma_config.src = (uint32_t)&TEST_UART->RBR;
    dma_config.src_fixed = true;
    dma_config.dst = core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)rx_dma_buf);
    dma_config.dst_fixed = false;
    dma_config.data_width = DMA_TRANSFER_WIDTH_BYTE;
    dma_config.size_in_byte = RX_DMA_BUF_SIZE;
    dma_config.en_infiniteloop = true;
    dma_config.interrupt_mask = DMA_INTERRUPT_MASK_ALL;
    stat = dma_setup_handshake(TEST_UART_DMA_CONTROLLER, &dma_config, true);
    if (stat != status_success) {
        printf("uart rx trigger dma failed\n");
        while (1) {
        }
    }

    /* TX: normal handshake DMA, terminal count interrupt enabled. */
    dma_default_handshake_config(TEST_UART_DMA_CONTROLLER, &dma_config);
    dma_config.ch_index = TEST_UART_TX_DMA_CHN;
    dma_config.src = core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)tx_ring.buf);
    dma_config.src_fixed = false;
    dma_config.dst = (uint32_t)&TEST_UART->THR;
    dma_config.dst_fixed = true;
    dma_config.data_width = DMA_TRANSFER_WIDTH_BYTE;
    dma_config.size_in_byte = 1U;
    dma_config.en_infiniteloop = false;
    dma_config.interrupt_mask = (uint16_t)(DMA_INTERRUPT_MASK_ALL & ~DMA_INTERRUPT_MASK_TERMINAL_COUNT);
    stat = dma_setup_handshake(TEST_UART_DMA_CONTROLLER, &dma_config, false);
    if (stat != status_success) {
        printf("uart tx trigger dma failed\n");
        while (1) {
        }
    }
}

static void uart_rx_dma_poll(void)
{
    uint32_t remaining = dma_get_remaining_transfer_size(TEST_UART_DMA_CONTROLLER, TEST_UART_RX_DMA_CHN);
    uint32_t write_idx = (RX_DMA_BUF_SIZE - remaining) & (RX_DMA_BUF_SIZE - 1U);
    uint32_t count = (write_idx - rx_dma_read_idx) & (RX_DMA_BUF_SIZE - 1U);

    while (count > 0) {
        uint32_t first = RX_DMA_BUF_SIZE - rx_dma_read_idx;
        if (first > count) {
            first = count;
        }
        ring_push(&rx_ring, &rx_dma_buf[rx_dma_read_idx], first);
        rx_dma_read_idx = (rx_dma_read_idx + first) & (RX_DMA_BUF_SIZE - 1U);
        count -= first;
    }
}

static void echo_rx_to_tx(void)
{
    uint32_t count = ring_count(&rx_ring);

    while (count > 0) {
        uint32_t first = RING_BUF_SIZE - rx_ring.tail;
        if (first > count) {
            first = count;
        }
        ring_push(&tx_ring, &rx_ring.buf[rx_ring.tail], first);
        rx_ring.tail = (rx_ring.tail + first) & RING_MASK;
        count -= first;
    }
}

static void uart_tx_dma_kick(void)
{
    uint32_t count = ring_count(&tx_ring);
    uint32_t first;

    if (!tx_dma_done || (count == 0)) {
        return;
    }

    first = RING_BUF_SIZE - tx_ring.tail;
    if (first > count) {
        first = count;
    }

    tx_dma_bytes = first;
    dma_set_transfer_size(TEST_UART_DMA_CONTROLLER, TEST_UART_TX_DMA_CHN, first);
    dma_set_source_address(TEST_UART_DMA_CONTROLLER, TEST_UART_TX_DMA_CHN,
                           core_local_mem_to_sys_address(BOARD_RUNNING_CORE,
                                                         (uint32_t)&tx_ring.buf[tx_ring.tail]));
    tx_dma_done = false;
    dma_enable_channel(TEST_UART_DMA_CONTROLLER, TEST_UART_TX_DMA_CHN);
}

int main(void)
{
    board_init();
    printf("UART DMA ring buffer example\n");
    printf("RX/TX ring: %d bytes, DMA circular RX: %d bytes, echo any length\n",
           RING_BUF_SIZE, RX_DMA_BUF_SIZE);

    uart_dma_init();

    while (1) {
        uart_rx_dma_poll();
        echo_rx_to_tx();

        if (tx_dma_done) {
            tx_ring.tail = (tx_ring.tail + tx_dma_bytes) & RING_MASK;
            tx_dma_bytes = 0;
            uart_tx_dma_kick();
        }
    }
}
