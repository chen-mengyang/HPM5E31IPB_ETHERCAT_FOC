/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#include <stdio.h>
#include "board.h"
#include "hpm_clock_drv.h"
#include "hpm_dmav2_drv.h"
#include "hpm_dmamux_drv.h"
#include "hpm_gpio_drv.h"
#include "hpm_gptmr_drv.h"
#include "hpm_spi_drv.h"
#include "hpm_mchtmr_drv.h"

#define SENSOR BOARD_APP_SPI_BASE
#define REPORT_MS 100U
#define SPI_HZ 2000000U
#define TX_CH 0U
#define TX_MUX DMA_SOC_CHN_TO_DMAMUX_CHN(BOARD_APP_DMA0, TX_CH)
#define BAUD BOARD_CONSOLE_UART_BAUDRATE

static char line[128];
static volatile bool tx_done = true;

/* One DMA write per bit. Only PC09 can change, all other GPIOs are untouched. */
#define TX_PIN 9U
#define BITS_PER_BYTE 10U
ATTR_PLACE_AT_NONCACHEABLE_BSS_WITH_ALIGNMENT(4)
static uint32_t transitions[sizeof(line) * BITS_PER_BYTE];

static void encode_8n1(unsigned len)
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

static bool serial_init(void)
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

static void serial_send(unsigned len)
{
    encode_8n1(len);
    gptmr_channel_reset_count(BOARD_GPTMR, BOARD_GPTMR_CHANNEL);
    uint32_t src = (uint32_t)transitions;
    unsigned count = len * BITS_PER_BYTE;
    dma_set_transfer_size(BOARD_APP_DMA0, TX_CH, count);
    dma_set_source_address(BOARD_APP_DMA0, TX_CH, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, src));
    tx_done = false;
    dma_enable_channel(BOARD_APP_DMA0, TX_CH);
    gptmr_start_counter(BOARD_GPTMR, BOARD_GPTMR_CHANNEL);
}

static spi_control_config_t control;
static volatile bool frame_done;
static uint32_t ticks_per_ms;

SDK_DECLARE_EXT_ISR_M(BOARD_APP_SPI_IRQ, spi_isr)
void spi_isr(void)
{
    if (spi_get_interrupt_status(SENSOR) & spi_end_int) {
        spi_disable_interrupt(SENSOR, spi_end_int);
        spi_clear_interrupt_status(SENSOR, spi_end_int);
        frame_done = true;
    }
}

static bool encoder_init(void)
{
    spi_timing_config_t timing = {0};
    spi_format_config_t format = {0};
    spi_master_get_default_timing_config(&timing);
    board_init_spi_clock(SENSOR);
    clock_set_source_divider(BOARD_APP_SPI_CLK_NAME, clk_src_osc24m, 1);
    timing.master_config.clk_src_freq_in_hz = clock_get_frequency(BOARD_APP_SPI_CLK_NAME);
    timing.master_config.sclk_freq_in_hz = SPI_HZ;
    board_init_spi_pins(SENSOR);
    if (spi_master_timing_init(SENSOR, &timing) != status_success) {
        return false;
    }

    spi_master_get_default_format_config(&format);
    format.common_config.data_len_in_bits = 8;
    format.common_config.cpol = spi_sclk_high_idle;
    format.common_config.cpha = spi_sclk_sampling_even_clk_edges;
    spi_format_init(SENSOR, &format);

    /* Hardware CS encloses one command byte and eight read clocks. */
    spi_master_get_default_control_config(&control);
    control.master_config.cmd_enable = true;
    control.common_config.trans_mode = spi_trans_read_only;
    intc_m_enable_irq_with_priority(BOARD_APP_SPI_IRQ, 2);
    return true;
}

static bool read_reg(uint8_t cmd, uint8_t *value)
{
    /* Reinitializing the transfer also flushes FIFOs after a timeout. */
    if (spi_control_init(SENSOR, &control, 0, 1) != status_success) {
        return false;
    }
    spi_clear_interrupt_status(SENSOR, spi_end_int);
    frame_done = false;
    spi_enable_interrupt(SENSOR, spi_end_int);
    uint64_t start = mchtmr_get_count(HPM_MCHTMR);
    if (spi_write_command(SENSOR, spi_master_mode, &control, &cmd) != status_success) {
        spi_disable_interrupt(SENSOR, spi_end_int);
        return false;
    }
    while (!frame_done) {
        if (mchtmr_get_count(HPM_MCHTMR) - start >= ticks_per_ms) {
            spi_disable_interrupt(SENSOR, spi_end_int);
            spi_reset(SENSOR);
            return false;
        }
    }
    if (spi_get_rx_fifo_valid_data_size(SENSOR) != 1) {
        return false;
    }
    *value = (uint8_t)SENSOR->DATA;
    return true;
}

static int sample_line(void)
{
    uint8_t hi, lo;
    if (!read_reg(0x83, &hi) || !read_reg(0x84, &lo)) {
        return snprintf(line, sizeof(line), "MT6816 SPI transfer error\r\n");
    }
    unsigned raw = ((unsigned)hi << 8) | lo;
    unsigned count = raw >> 2;
    unsigned centideg = (count * 36000U + 8192U) >> 14;
    return snprintf(line, sizeof(line),
                    "raw=0x%04X count=%u angle=%u.%02u deg No_Mag=%u parity=%u\r\n",
                    raw, count, centideg / 100, centideg % 100, (raw >> 1) & 1U, raw & 1U);
}

int main(void)
{
    /* Set up only the pins in use. board_init() also enables TX on PC08. */
    board_init_clock();
    board_init_pmp();
    ticks_per_ms = clock_get_frequency(clock_mchtmr0) / 1000U;
    if (!ticks_per_ms || !encoder_init() || !serial_init()) {
        return 1;
    }

    const uint64_t period = (uint64_t)REPORT_MS * ticks_per_ms;
    uint64_t last = mchtmr_get_count(HPM_MCHTMR);
    while (1) {
        uint64_t now = mchtmr_get_count(HPM_MCHTMR);
        if (now - last < period) {
            continue;
        }
        last += period;
        if (now - last >= period) {
            last = now; /* Do not burst stale samples after a debug halt. */
        }
        /* DMA owns the transition buffer until its completion interrupt. */
        if (tx_done) {
            int len = sample_line();
            if (len > 0 && (size_t)len < sizeof(line)) {
                serial_send((unsigned)len);
            }
        }
    }
}
