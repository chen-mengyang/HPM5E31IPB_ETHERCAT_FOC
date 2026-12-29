/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#include "board.h"
#include "hpm_clock_drv.h"
#include "hpm_dmav2_drv.h"
#include "hpm_dmamux_drv.h"
#include "hpm_gpio_drv.h"
#include "hpm_gptmr_drv.h"
#include "console.h"

#define TX_CH 0U
#define TX_MUX DMA_SOC_CHN_TO_DMAMUX_CHN(BOARD_APP_DMA0, TX_CH)
#define BAUD 115200U

static volatile bool tx_done = true;

/* One DMA write per bit. Only PC09 can change, all other GPIOs are untouched. */
#define TX_PIN 9U
#define BITS_PER_BYTE 10U
ATTR_PLACE_AT_NONCACHEABLE_BSS_WITH_ALIGNMENT(4)
static uint32_t transitions[CONSOLE_LINE_SIZE * BITS_PER_BYTE];

static void encode_8n1(const char *line, unsigned len)
{
    uint32_t *out = transitions;
    unsigned previous = 1U;  /* idle high */
    for (unsigned i = 0; i < len; ++i) {
        /* Start low, eight bits LSB first, then a high stop bit. */
        unsigned frame = ((uint8_t)line[i] << 1) | (1U << 9);
        for (unsigned j = 0; j < BITS_PER_BYTE; ++j) {
            unsigned level = frame & 1U;
            *out++ = (level ^ previous) << TX_PIN;
            previous = level;
            frame >>= 1;
        }
    }
}

SDK_DECLARE_EXT_ISR_M(BOARD_APP_DMA0_IRQ, dma_isr)
void dma_isr(void)
{
    if (dma_check_transfer_status(BOARD_APP_DMA0, TX_CH) & DMA_CHANNEL_STATUS_TC) {
        gptmr_stop_counter(BOARD_GPTMR, BOARD_GPTMR_CHANNEL);
        tx_done = true;
    }
}

static bool tx_init(void)
{
    dma_handshake_config_t dma;
    dma_default_handshake_config(BOARD_APP_DMA0, &dma);
    dma.ch_index = TX_CH;
    dma.dst_fixed = true;
    dma.interrupt_mask = (uint16_t)(DMA_INTERRUPT_MASK_ALL & ~DMA_INTERRUPT_MASK_TERMINAL_COUNT);

    /* Do not enable the PC08 UART output when the adapter drives that line. */
    gpio_set_pin_input(HPM_GPIO0, GPIO_OE_GPIOC, 8U);
    HPM_IOC->PAD[IOC_PAD_PC08].FUNC_CTL = IOC_PC08_FUNC_CTL_GPIO_C_08;
    HPM_IOC->PAD[IOC_PAD_PC09].FUNC_CTL = IOC_PC09_FUNC_CTL_GPIO_C_09;
    gpio_set_pin_output_with_initial(HPM_GPIO0, GPIO_DO_GPIOC, TX_PIN, 1);
    uint32_t hz = board_init_gptmr_clock(BOARD_GPTMR);
    gptmr_channel_config_t timer;
    gptmr_channel_get_default_config(BOARD_GPTMR, &timer);
    timer.enable_cmp_output = false;
    timer.dma_request_event = gptmr_dma_request_on_reload;
    timer.reload = (hz + BAUD / 2U) / BAUD;
    if (!timer.reload || gptmr_channel_config(BOARD_GPTMR, BOARD_GPTMR_CHANNEL, &timer, false) != status_success) {
        return false;
    }
    dmamux_config(BOARD_APP_DMAMUX, TX_MUX, BOARD_GPTMR_DMA_SRC, true);
    dma.src = core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)transitions);
    dma.dst = (uint32_t)&HPM_GPIO0->DO[GPIO_DO_GPIOC].TOGGLE;
    dma.data_width = DMA_TRANSFER_WIDTH_WORD;
    dma.size_in_byte = sizeof(uint32_t);
    intc_m_enable_irq_with_priority(BOARD_APP_DMA0_IRQ, 1);
    return dma_setup_handshake(BOARD_APP_DMA0, &dma, false) == status_success;
}

bool console_ready(void)
{
    return tx_done;
}

void console_send(const char *line, unsigned len)
{
    if (!tx_done || !len || len >= CONSOLE_LINE_SIZE) {
        return;
    }
    encode_8n1(line, len);
    gptmr_channel_reset_count(BOARD_GPTMR, BOARD_GPTMR_CHANNEL);
    uint32_t src = (uint32_t)transitions;
    unsigned count = len * BITS_PER_BYTE;
    dma_set_transfer_size(BOARD_APP_DMA0, TX_CH, count);
    dma_set_source_address(BOARD_APP_DMA0, TX_CH, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, src));
    tx_done = false;
    dma_enable_channel(BOARD_APP_DMA0, TX_CH);
    gptmr_start_counter(BOARD_GPTMR, BOARD_GPTMR_CHANNEL);
}

/* PC08 has no UART RX function. Sample it at 8x baud with timer-triggered DMA.
 * Decoding in foreground keeps the 20 kHz ADC interrupt independent of the console. */
#define RX_CH 1U
#define RX_TIMER_CH 3U
#define RX_SAMPLES 2048U
#define RX_MASK (RX_SAMPLES - 1U)
#define OVERSAMPLE 8U
ATTR_PLACE_AT_NONCACHEABLE_BSS_WITH_ALIGNMENT(4)
static volatile uint32_t samples[RX_SAMPLES];
static unsigned rd;

static unsigned writer(void)
{
    return (RX_SAMPLES - dma_get_remaining_transfer_size(BOARD_APP_DMA0, RX_CH)) & RX_MASK;
}

void console_flush(void)
{
    rd = writer();
}

bool console_init_pins(void)
{
    if (!tx_init()) {
        return false;
    }
    HPM_IOC->PAD[IOC_PAD_PC08].PAD_CTL |= IOC_PAD_PAD_CTL_PE_MASK | IOC_PAD_PAD_CTL_PS_MASK;
    gptmr_channel_config_t timer;
    gptmr_channel_get_default_config(BOARD_GPTMR, &timer);
    timer.enable_cmp_output = false;
    timer.dma_request_event = gptmr_dma_request_on_reload;
    uint32_t rate = BAUD * OVERSAMPLE;
    timer.reload = (clock_get_frequency(BOARD_GPTMR_CLK_NAME) + rate / 2U) / rate;
    if (gptmr_channel_config(BOARD_GPTMR, RX_TIMER_CH, &timer, false) != status_success) {
        return false;
    }

    dma_handshake_config_t dma;
    dma_default_handshake_config(BOARD_APP_DMA0, &dma);
    dma.ch_index = RX_CH;
    dma.src_fixed = true;
    dma.src = (uint32_t)&HPM_GPIO0->DI[GPIO_DI_GPIOC].VALUE;
    dma.dst = core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)samples);
    dma.data_width = DMA_TRANSFER_WIDTH_WORD;
    dma.size_in_byte = sizeof(samples);
    dma.en_infiniteloop = true;
    dma.interrupt_mask = DMA_INTERRUPT_MASK_ALL;
    dmamux_config(BOARD_APP_DMAMUX, DMA_SOC_CHN_TO_DMAMUX_CHN(BOARD_APP_DMA0, RX_CH),
                  HPM_DMA_SRC_GPTMR0_3, true);
    if (dma_setup_handshake(BOARD_APP_DMA0, &dma, true) != status_success) {
        return false;
    }
    gptmr_start_counter(BOARD_GPTMR, RX_TIMER_CH);
    return true;
}

static unsigned level_at(unsigned index)
{
    return (samples[index & RX_MASK] >> 8) & 1U;
}

int console_read_char(void)
{
    unsigned end = writer();
    while (((end - rd) & RX_MASK) >= BITS_PER_BYTE * OVERSAMPLE) {
        if (!level_at(rd - 1U) || level_at(rd) || level_at(rd + OVERSAMPLE / 2U)) {
            rd = (rd + 1U) & RX_MASK;
            continue;
        }
        unsigned byte = 0;
        unsigned center = rd + OVERSAMPLE + OVERSAMPLE / 2U;
        for (unsigned i = 0; i < 8U; ++i) {
            byte |= level_at(center) << i;
            center += OVERSAMPLE;
        }
        rd = (center + 1U) & RX_MASK;
        if (level_at(center)) {
            return (int)byte;
        }
    }
    return -1;
}
