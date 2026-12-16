/*
 * Copyright (c) 2026 HPMicro
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * hpm5e31mc pinmux API.
 *
 * The original prototype set of boards/hpm5e00evk/pinmux.h is kept intact so
 * that every hpm_sdk sample links unchanged. Functions for peripherals that
 * are not physically present on this board are implemented as documented
 * no-ops in pinmux.c. New board-specific functions are listed at the bottom.
 */

#ifndef HPM_PINMUX_H
#define HPM_PINMUX_H

#ifdef __cplusplus
extern "C" {
#endif

void init_uart0_pins(void);
void init_uart2_pins(void);
void init_uart4_pins(void);
void init_uart5_pin_as_gpio(void);
void init_i2c0_pins(void);
void init_i2c2_pins(void);
void init_i2c3_pins(void);
void init_ppi_pins(void);
void init_sdm_pins(void);
void init_pwm_pin_as_sdm_clock(void);
void init_gpio_pins(void);
void init_spi1_pins(void);
void init_spi1_pins_with_gpio_as_cs(void);
void init_gptmr0_pins(void);
void init_gptmr1_pins(void);
void init_butn_pins(void);
void init_acmp_pins(void);
void init_pwm_fault_pins(void);
void init_pwm0_pins(void);
void init_usb0_pins(void);
void init_clk_obs_pins(void);
void init_qeo1_pins(void);
void init_qeiv2_qei0_uvw_pins(void);
void init_qeiv2_qei0_ab_pins(void);
void init_qeiv2_qei0_abz_pins(void);
void init_qeiv2_qei1_uvw_pins(void);
void init_qeiv2_qei1_ab_pins(void);
void init_qeiv2_qei1_abz_pins(void);
void init_enet0_pins_rgmii(void);
void init_enet0_pins_rmii(void);
void init_enet0_pins_mii(void);
void init_enet_pps_pins(void);
void init_adc16_pins(void);
void init_adc16_diff_pins(void);
void init_owr_pins_without_param(void);
void init_adc_bldc_pins(void);
void init_adc_qeiv2_pins(void);
void init_mcan1_pins(void);
void init_mcan1_transceiver_phy_pin(void);
void init_mcan3_pins(void);
void init_mcan3_transceiver_phy_pin(void);
void init_led_pins(void);
void init_led_pins_as_gpio(void);
void init_led_pins_as_pwm(void);
void init_plb_ab_pins(void);
void init_plb_lin_pins(void);
void init_plb_pulse_pins(void);
void init_plb_filter_pins(void);
void init_esc_eeprom_pin(void);
void init_esc_eeprom_as_i2c_pin(void);
void init_esc_pins(void);
void init_esc_in_out_pin(void);
void init_uart_break_signal_pin(void);
void init_eui1_pins(void);
void init_gptmr0_channel2_pin_as_output(void);
void init_gptmr0_channel3_pin_as_output(void);
void init_gptmr0_channel2_pin_as_capture(void);
void init_gptmr0_channel3_pin_as_capture(void);
void init_gptmr1_channel2_pin_as_output(void);
void init_gptmr1_channel2_pin_as_capture(void);
void init_gptmr1_channel3_pin_as_capture(void);
void init_clk_ref_pins(void);
void init_brownout_indicate_pin(void);
void board_init_i2c_eeprom_pin(void);
void init_trgm_gptmr0_cap2_invert_pins(void);

/* Board-specific single entry point, called by board_init(). */
void init_board_pins(void);

#ifdef __cplusplus
}
#endif
#endif /* HPM_PINMUX_H */
