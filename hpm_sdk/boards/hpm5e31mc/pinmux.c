/*
 * Copyright (c) 2026 HPMicro
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * hpm5e31mc (B-HM-5E00-24V) pin mux, generated from:
 *   - HPM5E_FOC_ETHERCAT.tel  (嘉立创 EDA 网表, 2026-11-16 v1.2)
 *   - SCH_Schematic1v1_1-P1 / 2-P2 (原理图两页)
 *   - GitHub chen-mengyang/B-HM-5E00-24V (软件接口约定)
 *   - 金山文档《B-HM-5E00-24V · 设计文档 / 软硬件接口说明》
 *   - HPM5E31 hpm_iomux.h (逐脚核对复用宏)
 *
 * 与官方 hpm5e00evk 的差异：
 *   UART0=多摩川485(PA00/01/02)，UART2=console(PC08/09)，I2C3=OLED(PD06/07)，
 *   MCAN3(PC14/15)，QEI1(PB29/30/31)，PWM0(PD00~05)，SPI1(PC10~13)，
 *   ESC0 P0=PA16~29 / P1=PF02~14 / REFCK=PA09 / MDIO=PA30 / MDC=PA31，
 *   PHY 复位=PB26(GPIO)，Link0=PB27(CTR_7)，Link1=PB28(CTR_8)，
 *   ADC: PF27/24/19/23/21/22，按键 PF18/PF26，LED PA22/PF16/PF20。
 *
 * 注意：本板 USB 为纯 device，无 ID/OC/PWR；PF19/PF21/PF22/PF23 全部用作模拟
 * 采样，因此 init_usb0_pins() 必须保持为空，绝不能像官方 EVK 那样把它们配成
 * USB0_PWR/ID/OC。
 */

#include "pinmux.h"
#include "board.h"
#include "hpm_gpio_drv.h"
#include "hpm_gpiom_drv.h"
#include "hpm_gpiom_soc_drv.h"
#include "hpm_trgm_drv.h"

/* Peripherals not present on this board: provide link-compatible no-ops so
 * that every hpm_sdk sample still compiles. Do NOT add real pin assignments
 * here - see README.md "未实现/需硬件确认" section. */
#define PINMUX_STUB(fn) void fn(void) { /* not fitted on hpm5e31mc */ }

/* ===================================================================== *
 * Board-wide entry point, called once by board_init().
 * ===================================================================== */
void init_board_pins(void)
{
    init_esc_pins();            /* ESC0 P0/P1 + REFCK + MDIO/MDC + CTR + PHY reset */
    init_esc_in_out_pin();      /* KEY1/KEY2/SYS_LED/LED1 GPIO */
    init_uart0_pins();          /* Tamagawa RS485 */
    init_uart2_pins();          /* console / application serial */
    init_i2c3_pins();           /* OLED */
    init_mcan3_pins();          /* CAN */
    init_spi1_pins();           /* absolute encoder */
    init_pwm0_pins();           /* 3-phase gate driver */
    init_qeiv2_qei1_abz_pins(); /* hall / ABZ encoder */
    init_adc16_pins();          /* 6 analog inputs */
    init_gpio_pins();           /* buttons + PWM measurement input */
    init_led_pins();            /* SYS_LED */
}

/* ===================================================================== *
 * UART
 * ===================================================================== */
void init_uart0_pins(void)
{
    /* 多摩川编码器：SN65HVD75D，2.5Mbps 半双工 */
    HPM_IOC->PAD[IOC_PAD_PA00].FUNC_CTL = IOC_PA00_FUNC_CTL_UART0_TXD;
    HPM_IOC->PAD[IOC_PAD_PA01].FUNC_CTL = IOC_PA01_FUNC_CTL_UART0_RXD;
    /* PA02 同时是 BOOT0（10K 下拉，复位采样 [PA03:PA02]=00 → NOR flash 启动）。
     * 启动后由 UART0 硬件 DE 自动控制 485 方向，避免软件翻转延时。 */
    HPM_IOC->PAD[IOC_PAD_PA02].FUNC_CTL = IOC_PA02_FUNC_CTL_UART0_DE;
}

void init_uart2_pins(void)
{
    /* H2 座 6/8 脚 + H1 排针 9/7 脚 */
    HPM_IOC->PAD[IOC_PAD_PC08].FUNC_CTL = IOC_PC08_FUNC_CTL_UART2_TXD;
    HPM_IOC->PAD[IOC_PAD_PC09].FUNC_CTL = IOC_PC09_FUNC_CTL_UART2_RXD;
}

/* ===================================================================== *
 * I2C3 / SPI1 / MCAN3
 * ===================================================================== */
void init_i2c3_pins(void)
{
    /* U11 0.42" OLED: PD07=SCL, PD06=SDA, 板上 4.7K 上拉 */
    HPM_IOC->PAD[IOC_PAD_PD07].FUNC_CTL = IOC_PD07_FUNC_CTL_I2C3_SCL | IOC_PAD_FUNC_CTL_LOOP_BACK_MASK;
    HPM_IOC->PAD[IOC_PAD_PD07].PAD_CTL = IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(1) | IOC_PAD_PAD_CTL_OD_SET(1);

    HPM_IOC->PAD[IOC_PAD_PD06].FUNC_CTL = IOC_PD06_FUNC_CTL_I2C3_SDA | IOC_PAD_FUNC_CTL_LOOP_BACK_MASK;
    HPM_IOC->PAD[IOC_PAD_PD06].PAD_CTL = IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(1) | IOC_PAD_PAD_CTL_OD_SET(1);
}

void init_spi1_pins(void)
{
    /* CN47 8pin 绝对值编码器：PC10~PC13 */
    HPM_IOC->PAD[IOC_PAD_PC10].FUNC_CTL = IOC_PC10_FUNC_CTL_SPI1_SCLK | IOC_PAD_FUNC_CTL_LOOP_BACK_MASK;
    HPM_IOC->PAD[IOC_PAD_PC11].FUNC_CTL = IOC_PC11_FUNC_CTL_SPI1_CS_0;
    HPM_IOC->PAD[IOC_PAD_PC12].FUNC_CTL = IOC_PC12_FUNC_CTL_SPI1_MISO;
    HPM_IOC->PAD[IOC_PAD_PC13].FUNC_CTL = IOC_PC13_FUNC_CTL_SPI1_MOSI;
}

void init_spi1_pins_with_gpio_as_cs(void)
{
    init_spi1_pins();
    HPM_IOC->PAD[IOC_PAD_PC11].FUNC_CTL = IOC_PC11_FUNC_CTL_GPIO_C_11;
    gpiom_set_pin_controller(HPM_GPIOM, GPIOM_ASSIGN_GPIOC, 11, gpiom_soc_gpio0);
    gpio_set_pin_output(HPM_GPIO0, GPIO_OE_GPIOC, 11);
    gpio_write_pin(HPM_GPIO0, GPIO_DO_GPIOC, 11, 1);
}

void init_mcan3_pins(void)
{
    /* TJA1051TK/3 -> CN10 (CAN_H/CAN_L)，无 STBY 脚 */
    HPM_IOC->PAD[IOC_PAD_PC14].FUNC_CTL = IOC_PC14_FUNC_CTL_MCAN3_RXD;
    HPM_IOC->PAD[IOC_PAD_PC15].FUNC_CTL = IOC_PC15_FUNC_CTL_MCAN3_TXD;
}

void init_mcan3_transceiver_phy_pin(void)
{
    /* 本板无 STBY/使能脚，无需配置 */
}

/* ===================================================================== *
 * PWM0 六路（官方互补对 0-1 / 2-3 / 4-5 → FD6288Q）
 * ===================================================================== */
void init_pwm0_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PD00].FUNC_CTL = IOC_PD00_FUNC_CTL_PWM0_P_0;  /* HIN1 / UH */
    HPM_IOC->PAD[IOC_PAD_PD01].FUNC_CTL = IOC_PD01_FUNC_CTL_PWM0_P_1;  /* LIN1 / UL */
    HPM_IOC->PAD[IOC_PAD_PD02].FUNC_CTL = IOC_PD02_FUNC_CTL_PWM0_P_2;  /* HIN2 / VH */
    HPM_IOC->PAD[IOC_PAD_PD03].FUNC_CTL = IOC_PD03_FUNC_CTL_PWM0_P_3;  /* LIN2 / VL */
    HPM_IOC->PAD[IOC_PAD_PD04].FUNC_CTL = IOC_PD04_FUNC_CTL_PWM0_P_4;  /* HIN3 / WH */
    HPM_IOC->PAD[IOC_PAD_PD05].FUNC_CTL = IOC_PD05_FUNC_CTL_PWM0_P_5;  /* LIN3 / WL */
}

/* ===================================================================== *
 * QEI1（霍尔 / ABZ，CN5 口，1K 上拉 5V + 钳位 + 1nF 滤波）
 * ===================================================================== */
static void init_qeiv2_qei1_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PB30].FUNC_CTL = IOC_PB30_FUNC_CTL_QEI1_A;  /* HALL_A */
    HPM_IOC->PAD[IOC_PAD_PB31].FUNC_CTL = IOC_PB31_FUNC_CTL_QEI1_B;  /* HALL_B */
    HPM_IOC->PAD[IOC_PAD_PB29].FUNC_CTL = IOC_PB29_FUNC_CTL_QEI1_Z;  /* HALL_C / index */
}

void init_qeiv2_qei1_uvw_pins(void) { init_qeiv2_qei1_pins(); }
void init_qeiv2_qei1_ab_pins(void)  { init_qeiv2_qei1_pins(); }
void init_qeiv2_qei1_abz_pins(void) { init_qeiv2_qei1_pins(); }

/* ===================================================================== *
 * ADC 模拟输入（HPM5E31 每个 PF 模拟脚同时是 ADC0/ADC1 双通道）
 * 引脚 → 通道：PF27=IN00, PF24=IN10, PF19=IN13, PF23=IN15, PF21=IN02, PF22=IN14
 * ===================================================================== */
static void init_adc_analog_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PF27].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;  /* IA   IN00 */
    HPM_IOC->PAD[IOC_PAD_PF24].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;  /* IB   IN10 */
    HPM_IOC->PAD[IOC_PAD_PF19].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;  /* IC   IN13 */
    HPM_IOC->PAD[IOC_PAD_PF23].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;  /* IBUS IN15 */
    HPM_IOC->PAD[IOC_PAD_PF21].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;  /* VBUS IN02 */
    HPM_IOC->PAD[IOC_PAD_PF22].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;  /* NTC  IN14 */
}

void init_adc16_pins(void)       { init_adc_analog_pins(); }
void init_adc16_diff_pins(void)  { init_adc_analog_pins(); }
void init_adc_bldc_pins(void)    { init_adc_analog_pins(); }
void init_adc_qeiv2_pins(void)   { init_adc_analog_pins(); }

/* ===================================================================== *
 * ESC0：双口 EtherCAT（PHY = JL1111-NCG21 ×2）
 * ===================================================================== */
void init_esc_pins(void)
{
    /* 共享：参考时钟 / 管理总线 */
    HPM_IOC->PAD[IOC_PAD_PA09].FUNC_CTL = IOC_PA09_FUNC_CTL_ESC0_REFCK;
    HPM_IOC->PAD[IOC_PAD_PA30].FUNC_CTL = IOC_PA30_FUNC_CTL_ESC0_MDIO;
    HPM_IOC->PAD[IOC_PAD_PA31].FUNC_CTL = IOC_PA31_FUNC_CTL_ESC0_MDC;

    /* PHY 复位：PB26 用 GPIO（SDK 的 ecat_phy_reset() 会翻转该脚）。
     * 板上 ESC0_RESET 网络带 10K 上拉 + 100nF 到地，上电自动复位。 */
    HPM_IOC->PAD[IOC_PAD_PB26].FUNC_CTL = IOC_PB26_FUNC_CTL_GPIO_B_26;
    gpiom_set_pin_controller(HPM_GPIOM, GPIOM_ASSIGN_GPIOB, 26, gpiom_soc_gpio0);
    gpio_set_pin_output(HPM_GPIO0, GPIO_DO_GPIOB, 26);
    gpio_write_pin(HPM_GPIO0, GPIO_DO_GPIOB, 26, 1);  /* 先释放复位 */

    /* Link 状态：与 board.h 的 BOARD_ECAT_NMII_LINKx_CTRL_INDEX 必须一致。
     * 内部上拉避免悬空。 */
    HPM_IOC->PAD[IOC_PAD_PB27].FUNC_CTL = IOC_PB27_FUNC_CTL_ESC0_CTR_7;  /* P0 */
    HPM_IOC->PAD[IOC_PAD_PB27].PAD_CTL = IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(1);
    HPM_IOC->PAD[IOC_PAD_PB28].FUNC_CTL = IOC_PB28_FUNC_CTL_ESC0_CTR_8;  /* P1 */
    HPM_IOC->PAD[IOC_PAD_PB28].PAD_CTL = IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(1);

    /* ESC Port0 (IN) - PA16~PA29 */
    HPM_IOC->PAD[IOC_PAD_PA24].FUNC_CTL = IOC_PA24_FUNC_CTL_ESC0_P0_TXCK;
    HPM_IOC->PAD[IOC_PAD_PA29].FUNC_CTL = IOC_PA29_FUNC_CTL_ESC0_P0_TXEN;
    HPM_IOC->PAD[IOC_PAD_PA25].FUNC_CTL = IOC_PA25_FUNC_CTL_ESC0_P0_TXD_0;
    HPM_IOC->PAD[IOC_PAD_PA26].FUNC_CTL = IOC_PA26_FUNC_CTL_ESC0_P0_TXD_1;
    HPM_IOC->PAD[IOC_PAD_PA27].FUNC_CTL = IOC_PA27_FUNC_CTL_ESC0_P0_TXD_2;
    HPM_IOC->PAD[IOC_PAD_PA28].FUNC_CTL = IOC_PA28_FUNC_CTL_ESC0_P0_TXD_3;
    HPM_IOC->PAD[IOC_PAD_PA21].FUNC_CTL = IOC_PA21_FUNC_CTL_ESC0_P0_RXCK;
    HPM_IOC->PAD[IOC_PAD_PA16].FUNC_CTL = IOC_PA16_FUNC_CTL_ESC0_P0_RXDV;
    HPM_IOC->PAD[IOC_PAD_PA23].FUNC_CTL = IOC_PA23_FUNC_CTL_ESC0_P0_RXER;
    HPM_IOC->PAD[IOC_PAD_PA17].FUNC_CTL = IOC_PA17_FUNC_CTL_ESC0_P0_RXD_0;
    HPM_IOC->PAD[IOC_PAD_PA18].FUNC_CTL = IOC_PA18_FUNC_CTL_ESC0_P0_RXD_1;
    HPM_IOC->PAD[IOC_PAD_PA19].FUNC_CTL = IOC_PA19_FUNC_CTL_ESC0_P0_RXD_2;
    HPM_IOC->PAD[IOC_PAD_PA20].FUNC_CTL = IOC_PA20_FUNC_CTL_ESC0_P0_RXD_3;

    /* ESC Port1 (OUT) - PF02~PF14 */
    HPM_IOC->PAD[IOC_PAD_PF02].FUNC_CTL = IOC_PF02_FUNC_CTL_ESC0_P1_TXCK;
    HPM_IOC->PAD[IOC_PAD_PF07].FUNC_CTL = IOC_PF07_FUNC_CTL_ESC0_P1_TXEN;
    HPM_IOC->PAD[IOC_PAD_PF03].FUNC_CTL = IOC_PF03_FUNC_CTL_ESC0_P1_TXD_0;
    HPM_IOC->PAD[IOC_PAD_PF04].FUNC_CTL = IOC_PF04_FUNC_CTL_ESC0_P1_TXD_1;
    HPM_IOC->PAD[IOC_PAD_PF05].FUNC_CTL = IOC_PF05_FUNC_CTL_ESC0_P1_TXD_2;
    HPM_IOC->PAD[IOC_PAD_PF06].FUNC_CTL = IOC_PF06_FUNC_CTL_ESC0_P1_TXD_3;
    HPM_IOC->PAD[IOC_PAD_PF13].FUNC_CTL = IOC_PF13_FUNC_CTL_ESC0_P1_RXCK;
    HPM_IOC->PAD[IOC_PAD_PF08].FUNC_CTL = IOC_PF08_FUNC_CTL_ESC0_P1_RXDV;
    HPM_IOC->PAD[IOC_PAD_PF14].FUNC_CTL = IOC_PF14_FUNC_CTL_ESC0_P1_RXER;
    HPM_IOC->PAD[IOC_PAD_PF09].FUNC_CTL = IOC_PF09_FUNC_CTL_ESC0_P1_RXD_0;
    HPM_IOC->PAD[IOC_PAD_PF10].FUNC_CTL = IOC_PF10_FUNC_CTL_ESC0_P1_RXD_1;
    HPM_IOC->PAD[IOC_PAD_PF11].FUNC_CTL = IOC_PF11_FUNC_CTL_ESC0_P1_RXD_2;
    HPM_IOC->PAD[IOC_PAD_PF12].FUNC_CTL = IOC_PF12_FUNC_CTL_ESC0_P1_RXD_3;
    /* Port2 does not exist on this board (BOARD_ECAT_SUPPORT_PORT2 = 0). */
}

/* EtherCAT IO 测试用 GPIO：KEY1/KEY2 输入、SYS_LED/LED1 输出 */
void init_esc_in_out_pin(void)
{
    /* IN1 = PF18 (KEY1), IN2 = PF26 (KEY2): 10K 下拉，按下为高 */
    HPM_IOC->PAD[IOC_PAD_PF18].FUNC_CTL = IOC_PF18_FUNC_CTL_GPIO_F_18;
    gpiom_set_pin_controller(HPM_GPIOM, GPIOM_ASSIGN_GPIOF, 18, gpiom_soc_gpio0);
    gpio_set_pin_input(HPM_GPIO0, GPIO_DI_GPIOF, 18);
    gpio_disable_pin_interrupt(HPM_GPIO0, GPIO_IE_GPIOF, 18);

    HPM_IOC->PAD[IOC_PAD_PF26].FUNC_CTL = IOC_PF26_FUNC_CTL_GPIO_F_26;
    gpiom_set_pin_controller(HPM_GPIOM, GPIOM_ASSIGN_GPIOF, 26, gpiom_soc_gpio0);
    gpio_set_pin_input(HPM_GPIO0, GPIO_DI_GPIOF, 26);
    gpio_disable_pin_interrupt(HPM_GPIO0, GPIO_IE_GPIOF, 26);

    /* OUT1 = PA22 (SYS_LED), OUT2 = PF16 (LED1): 灌电流点亮，低有效 */
    HPM_IOC->PAD[IOC_PAD_PA22].FUNC_CTL = IOC_PA22_FUNC_CTL_GPIO_A_22;
    gpiom_set_pin_controller(HPM_GPIOM, GPIOM_ASSIGN_GPIOA, 22, gpiom_soc_gpio0);
    gpio_set_pin_output(HPM_GPIO0, GPIO_DO_GPIOA, 22);
    gpio_write_pin(HPM_GPIO0, GPIO_DO_GPIOA, 22, 1);  /* off */

    HPM_IOC->PAD[IOC_PAD_PF16].FUNC_CTL = IOC_PF16_FUNC_CTL_GPIO_F_16;
    gpiom_set_pin_controller(HPM_GPIOM, GPIOM_ASSIGN_GPIOF, 16, gpiom_soc_gpio0);
    gpio_set_pin_output(HPM_GPIO0, GPIO_DO_GPIOF, 16);
    gpio_write_pin(HPM_GPIO0, GPIO_DO_GPIOF, 16, 1);  /* off */
}

/* ===================================================================== *
 * GPIO / LED / 按键
 * ===================================================================== */
void init_gpio_pins(void)
{
    init_esc_in_out_pin();

    /* LED2 = PF20 (灌电流点亮) */
    HPM_IOC->PAD[IOC_PAD_PF20].FUNC_CTL = IOC_PF20_FUNC_CTL_GPIO_F_20;
    gpiom_set_pin_controller(HPM_GPIOM, GPIOM_ASSIGN_GPIOF, 20, gpiom_soc_gpio0);
    gpio_set_pin_output(HPM_GPIO0, GPIO_DO_GPIOF, 20);
    gpio_write_pin(HPM_GPIO0, GPIO_DO_GPIOF, 20, 1);  /* off */

    /* 外部 PWM 测量输入：CN5-5 → R103 1K → PC16（R105 1K 下拉 + C85 100nF）。
     * 仅配成 GPIO 输入。注意 HPM5E31 的 TRGM 只有 P00~P15，PC16 没有
     * TRGM_P_16 复用功能，因此"TRGM 路由 GPTMR 输入捕获"暂时无法实现，
     * 需要改板或改用软件定时采样。 */
    HPM_IOC->PAD[IOC_PAD_PC16].FUNC_CTL = IOC_PC16_FUNC_CTL_GPIO_C_16;
    HPM_IOC->PAD[IOC_PAD_PC16].PAD_CTL = IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_HYS_SET(1);
    gpiom_set_pin_controller(HPM_GPIOM, GPIOM_ASSIGN_GPIOC, 16, gpiom_soc_gpio0);
    gpio_set_pin_input(HPM_GPIO0, GPIO_DI_GPIOC, 16);
    gpio_disable_pin_interrupt(HPM_GPIO0, GPIO_IE_GPIOC, 16);
}

void init_butn_pins(void)       { init_esc_in_out_pin(); }
void init_led_pins(void)        { HPM_IOC->PAD[IOC_PAD_PA22].FUNC_CTL = IOC_PA22_FUNC_CTL_GPIO_A_22; }
void init_led_pins_as_gpio(void){ init_led_pins(); }

/* ===================================================================== *
 * USB：纯 device，DP/DN 是专用脚，无需 IOC 配置。
 * 必须保持为空！官方 EVK 会把 PF19/PF22/PF23 配成 USB0_PWR/ID/OC，
 * 而本板这三只脚是 IC / NTC / IBUS 模拟采样输入。
 * ===================================================================== */
void init_usb0_pins(void)
{
    /* intentionally empty */
}

/* ===================================================================== *
 * 本板未装配 / 不支持的外设：链接兼容的空实现
 * ===================================================================== */
PINMUX_STUB(init_uart4_pins)
PINMUX_STUB(init_uart5_pin_as_gpio)
PINMUX_STUB(init_i2c0_pins)
PINMUX_STUB(init_i2c2_pins)
PINMUX_STUB(init_ppi_pins)
PINMUX_STUB(init_sdm_pins)
PINMUX_STUB(init_pwm_pin_as_sdm_clock)
PINMUX_STUB(init_gptmr0_pins)
PINMUX_STUB(init_gptmr1_pins)
PINMUX_STUB(init_acmp_pins)
PINMUX_STUB(init_pwm_fault_pins)
PINMUX_STUB(init_clk_obs_pins)
PINMUX_STUB(init_qeo1_pins)
PINMUX_STUB(init_qeiv2_qei0_uvw_pins)
PINMUX_STUB(init_qeiv2_qei0_ab_pins)
PINMUX_STUB(init_qeiv2_qei0_abz_pins)
PINMUX_STUB(init_enet0_pins_rgmii)
PINMUX_STUB(init_enet0_pins_rmii)
PINMUX_STUB(init_enet0_pins_mii)
PINMUX_STUB(init_enet_pps_pins)
PINMUX_STUB(init_owr_pins_without_param)
PINMUX_STUB(init_mcan1_pins)
PINMUX_STUB(init_mcan1_transceiver_phy_pin)
PINMUX_STUB(init_led_pins_as_pwm)
PINMUX_STUB(init_plb_ab_pins)
PINMUX_STUB(init_plb_lin_pins)
PINMUX_STUB(init_plb_pulse_pins)
PINMUX_STUB(init_plb_filter_pins)
PINMUX_STUB(init_esc_eeprom_pin)          /* flash 模拟 EEPROM，无外挂芯片 */
PINMUX_STUB(init_esc_eeprom_as_i2c_pin)   /* 无外挂 EEPROM */
PINMUX_STUB(init_uart_break_signal_pin)   /* PA01 已被 UART0_RXD 占用 */
PINMUX_STUB(init_eui1_pins)
PINMUX_STUB(init_gptmr0_channel2_pin_as_output)
PINMUX_STUB(init_gptmr0_channel3_pin_as_output)
PINMUX_STUB(init_gptmr0_channel2_pin_as_capture)
PINMUX_STUB(init_gptmr0_channel3_pin_as_capture)
PINMUX_STUB(init_gptmr1_channel2_pin_as_output)
PINMUX_STUB(init_gptmr1_channel2_pin_as_capture)
PINMUX_STUB(init_gptmr1_channel3_pin_as_capture)
PINMUX_STUB(init_clk_ref_pins)
PINMUX_STUB(init_brownout_indicate_pin)
PINMUX_STUB(board_init_i2c_eeprom_pin)
PINMUX_STUB(init_trgm_gptmr0_cap2_invert_pins)
