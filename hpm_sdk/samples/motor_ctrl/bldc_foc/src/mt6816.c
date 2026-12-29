/* SPDX-License-Identifier: BSD-3-Clause */
#include "board.h"
#include "hpm_clock_drv.h"
#include "hpm_spi_drv.h"
#include "hpm_mchtmr_drv.h"
#include "mt6816.h"

/* Shaft-specific first harmonic. Regenerate using tests/encoder_calibration.py. */
#ifndef MT6816_COMPENSATE
#define MT6816_COMPENSATE 1
#endif
static uint32_t corrected_q8(uint32_t x)
{
#if MT6816_COMPENSATE
    static const int16_t lut[64] = {
#include "encoder_table.inc"
    };
    unsigned i = x >> 8;
    int32_t r = x & 255;
    int32_t delta = (lut[i] * (256 - r) + lut[(i + 1) & 63] * r) >> 8;
    return ((x << 8) + delta) & 0x3fffffu;
#else
    return x << 8;
#endif
}

#define SPI_PORT BOARD_APP_SPI_BASE
#define CMD_HIGH 0x83U
#define CMD_LOW  0x84U

mt_feedback_t feedback;
static spi_control_config_t control;
static volatile enum { reading_high, reading_low, ready, failed } phase;
static volatile uint16_t word;

static void issue(uint8_t command)
{
    spi_enable_interrupt(SPI_PORT, spi_end_int);
    if (spi_write_command(SPI_PORT, spi_master_mode, &control, &command) != status_success) {
        spi_disable_interrupt(SPI_PORT, spi_end_int);
        phase = failed;
    }
}

static void begin_pair(void)
{
    phase = reading_high;
    issue(CMD_HIGH);
}

SDK_DECLARE_EXT_ISR_M(BOARD_APP_SPI_IRQ, isr_spi_encoder)
void isr_spi_encoder(void)
{
    if (!(spi_get_interrupt_status(SPI_PORT) & spi_end_int)) {
        return;
    }
    spi_clear_interrupt_status(SPI_PORT, spi_end_int);
    if (spi_get_rx_fifo_valid_data_size(SPI_PORT) != 1) {
        spi_disable_interrupt(SPI_PORT, spi_end_int);
        phase = failed;
        return;
    }
    uint8_t data = (uint8_t)SPI_PORT->DATA;
    if (phase == reading_high) {
        word = (uint16_t)data << 8;
        phase = reading_low;
        issue(CMD_LOW);
    } else {
        spi_disable_interrupt(SPI_PORT, spi_end_int);
        word |= data;
        phase = (phase == reading_low) ? ready : failed;
    }
}

bool mt6816_init(void)
{
    spi_timing_config_t timing = {0};
    spi_format_config_t format = {0};
    board_init_spi_clock(SPI_PORT);
    clock_set_source_divider(BOARD_APP_SPI_CLK_NAME, clk_src_osc24m, 1);
    board_init_spi_pins(SPI_PORT);
    /* Prefer an observable 0xffff on a disconnected MISO. Zero is a valid angle. */
    HPM_IOC->PAD[IOC_PAD_PC12].PAD_CTL |= IOC_PAD_PAD_CTL_PE_MASK | IOC_PAD_PAD_CTL_PS_MASK;

    spi_master_get_default_timing_config(&timing);
    timing.master_config.clk_src_freq_in_hz = clock_get_frequency(BOARD_APP_SPI_CLK_NAME);
    timing.master_config.sclk_freq_in_hz = 2000000U;
    if (spi_master_timing_init(SPI_PORT, &timing) != status_success) {
        return false;
    }
    spi_master_get_default_format_config(&format);
    format.common_config.data_len_in_bits = 8;
    format.common_config.cpol = spi_sclk_high_idle;
    format.common_config.cpha = spi_sclk_sampling_even_clk_edges;
    spi_format_init(SPI_PORT, &format);
    spi_master_get_default_control_config(&control);
    control.master_config.cmd_enable = true;
    control.common_config.trans_mode = spi_trans_read_only;
    /* Both frames use the same format. No FIFO reset or busy wait in the control ISR. */
    if (spi_control_init(SPI_PORT, &control, 0, 1) != status_success) {
        return false;
    }
    spi_clear_interrupt_status(SPI_PORT, spi_end_int);
    intc_m_enable_irq_with_priority(BOARD_APP_SPI_IRQ, 3);
    return true;
}

/* Called by the ADC ISR. Publish one complete word, then launch the next pair. */
bool mt6816_next(void)
{
    if (phase != ready) {
        feedback.status = (phase == failed) ? mt_io : mt_timeout;
        feedback.errors++;
        return false;
    }
    uint16_t raw = word;
    begin_pair();
    feedback.raw = raw;
    feedback.status = mt6816_check(raw);
    if (feedback.status != mt_ok) {
        feedback.errors++;
        return false;
    }
    feedback.count_q8 = corrected_q8(raw >> 2);
    uint16_t count = ((feedback.count_q8 + 128U) >> 8) & 16383U;
    if (feedback.have_position) {
        feedback.position += mt6816_delta(count, feedback.count);
    }
    feedback.count = count;
    feedback.have_position = true;
    return true;
}

/* Only MCL initialization, in foreground, may wait for the first message. */
bool mt6816_prime(void)
{
    uint64_t start = mchtmr_get_count(HPM_MCHTMR);
    uint32_t timeout = clock_get_frequency(clock_mchtmr0) / 1000U;
    begin_pair();
    while (phase == reading_high || phase == reading_low) {
        if (mchtmr_get_count(HPM_MCHTMR) - start >= timeout) {
            feedback.status = mt_timeout;
            return false;
        }
    }
    return mt6816_next();
}
