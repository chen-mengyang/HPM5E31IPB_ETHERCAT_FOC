/*
 * Copyright (c) 2026 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Open-loop six-step commutation test for three-phase PMSM/BLDC on hpm5e31mc.
 * - PWM0 six pins (UH/UL/VH/VL/WH/WL -> PD00..PD05) step through a fixed six-step table.
 * - Commutation does NOT use Hall feedback; active high side is PWM chopped, active low side is forced ON.
 * - QEI1 in UVW mode (PB30/PB31/PB29 -> CN5 pin 2/3/4) reads Hall state and prints it on UART2.
 * - Motor outputs stay OFF after boot until a serial command starts them.
 */

#include <stdio.h>
#include "board.h"
#include "hpm_clock_drv.h"
#include "hpm_pwmv2_drv.h"
#include "hpm_qeiv2_drv.h"
#include "hpm_gpio_drv.h"
#include "hpm_debug_console.h"

#define MOTOR_PWM            BOARD_BLDCPWM
#define PWM_FREQUENCY        (20000U)
#define PWM_RELOAD           ((clock_get_frequency(clock_pwm0) / PWM_FREQUENCY) - 1U)

#define DUTY_MIN_PCT         (2U)
#define DUTY_MAX_PCT         (40U)
#define STEP_MS_MIN          (5U)
#define STEP_MS_MAX          (1000U)

/* Pin indices in PWM0 */
enum {
    PIN_UH = BOARD_BLDC_UH_PWM_OUTPIN,
    PIN_UL = BOARD_BLDC_UL_PWM_OUTPIN,
    PIN_VH = BOARD_BLDC_VH_PWM_OUTPIN,
    PIN_VL = BOARD_BLDC_VL_PWM_OUTPIN,
    PIN_WH = BOARD_BLDC_WH_PWM_OUTPIN,
    PIN_WL = BOARD_BLDC_WL_PWM_OUTPIN,
};

/* State of one switch: OFF = forced low, PWM = chopping with common duty, ON = forced high */
typedef enum {
    SW_OFF = 0,
    SW_PWM,
    SW_ON,
} sw_state_t;

typedef struct {
    sw_state_t uh, ul, vh, vl, wh, wl;
    const char *name;
} step_cfg_t;

/* Standard six-step sequence: U+V-, U+W-, V+W-, V+U-, W+U-, W+V- */
static const step_cfg_t s_steps[6] = {
    { SW_PWM, SW_OFF, SW_OFF, SW_ON,  SW_OFF, SW_OFF, "U+ V-" },
    { SW_PWM, SW_OFF, SW_OFF, SW_OFF, SW_OFF, SW_ON,  "U+ W-" },
    { SW_OFF, SW_OFF, SW_PWM, SW_OFF, SW_OFF, SW_ON,  "V+ W-" },
    { SW_OFF, SW_ON,  SW_PWM, SW_OFF, SW_OFF, SW_OFF, "V+ U-" },
    { SW_OFF, SW_ON,  SW_OFF, SW_OFF, SW_PWM, SW_OFF, "W+ U-" },
    { SW_OFF, SW_OFF, SW_OFF, SW_ON,  SW_PWM, SW_OFF, "W+ V-" },
};

static volatile bool s_running = false;
static volatile bool s_hold_step = false;
static volatile int8_t s_dir = 1;
static uint8_t s_step = 0;
static uint32_t s_duty_pct = 12U;
static uint32_t s_step_ms = 50U;

static uint32_t s_last_step_ms = 0U;
static uint32_t s_last_idle_print_ms = 0U;
static uint32_t s_uptime_ms = 0U;

/* Caller must hold shadow registers unlocked; FORCE_MODE transfers to FORCE_WORK on lock. */
static void pin_apply(uint8_t pin, sw_state_t st)
{
    switch (st) {
    case SW_PWM:
        pwmv2_force_output(MOTOR_PWM, pin, pwm_force_output_no_force, false);
        pwmv2_disable_software_force(MOTOR_PWM, pin);
        break;
    case SW_ON:
        pwmv2_force_output(MOTOR_PWM, pin, pwm_force_output_1, false);
        pwmv2_enable_force_by_software(MOTOR_PWM, pin);
        pwmv2_enable_software_force(MOTOR_PWM, pin);
        break;
    case SW_OFF:
    default:
        pwmv2_force_output(MOTOR_PWM, pin, pwm_force_output_0, false);
        pwmv2_enable_force_by_software(MOTOR_PWM, pin);
        pwmv2_enable_software_force(MOTOR_PWM, pin);
        break;
    }
}

static void motor_all_off(void)
{
    pwmv2_shadow_register_unlock(MOTOR_PWM);
    for (uint8_t i = 0; i < 6U; i++) {
        pin_apply(i, SW_OFF);
    }
    pwmv2_shadow_register_lock(MOTOR_PWM);
}

static void motor_apply_step(uint8_t idx)
{
    const step_cfg_t *s = &s_steps[idx];
    pwmv2_shadow_register_unlock(MOTOR_PWM);
    pin_apply(PIN_UH, s->uh);
    pin_apply(PIN_UL, s->ul);
    pin_apply(PIN_VH, s->vh);
    pin_apply(PIN_VL, s->vl);
    pin_apply(PIN_WH, s->wh);
    pin_apply(PIN_WL, s->wl);
    pwmv2_shadow_register_lock(MOTOR_PWM);
}

static void pwm_duty_set(float duty)
{
    uint32_t pwm_reload = PWM_RELOAD * 0.98f;
    uint32_t pwm_cmp_half = (uint32_t)(duty * pwm_reload) >> 1;
    uint32_t pwm_reload_half = PWM_RELOAD >> 1;

    pwmv2_shadow_register_unlock(MOTOR_PWM);
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), (pwm_reload_half - pwm_cmp_half), 0, false);
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), (pwm_reload_half + pwm_cmp_half), 0, false);
    pwmv2_shadow_register_lock(MOTOR_PWM);
}

static void pwm_init(void)
{
    pwmv2_cmp_config_t cmp_cfg[2] = {0};
    pwmv2_config_t pwm_cfg = {0};
    uint32_t init_val = PWM_RELOAD >> 1;

    pwmv2_get_default_config(&pwm_cfg);

    cmp_cfg[0].cmp = init_val;
    cmp_cfg[0].enable_half_cmp = false;
    cmp_cfg[0].enable_hrcmp = false;
    cmp_cfg[0].cmp_source = cmp_value_from_shadow_val;
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(1);
    cmp_cfg[0].update_trigger = pwm_shadow_register_update_on_reload;

    cmp_cfg[1].cmp = init_val;
    cmp_cfg[1].enable_half_cmp = false;
    cmp_cfg[1].enable_hrcmp = false;
    cmp_cfg[1].cmp_source = cmp_value_from_shadow_val;
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(2);
    cmp_cfg[1].update_trigger = pwm_shadow_register_update_on_reload;

    pwm_cfg.enable_output = true;
    pwm_cfg.enable_async_fault = false;
    pwm_cfg.enable_sync_fault = false;
    pwm_cfg.invert_output = false;
    pwm_cfg.enable_four_cmp = false;
    pwm_cfg.update_trigger = pwm_reload_update_on_reload;
    pwm_cfg.force_shadow_trigger = pwm_force_update_shadow_immediately;
    pwm_cfg.force_trigger = pwm_force_immediately;

    pwmv2_disable_counter(MOTOR_PWM, pwm_counter_0);
    pwmv2_reset_counter(MOTOR_PWM, pwm_counter_0);
    pwmv2_shadow_register_unlock(MOTOR_PWM);
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(0), PWM_RELOAD, 0, false);
    pwmv2_shadow_register_lock(MOTOR_PWM);

    for (uint8_t ch = 0; ch < 6U; ch++) {
        pwmv2_setup_waveform(MOTOR_PWM, (pwm_channel_t)ch, &pwm_cfg, (ch * 2U), &cmp_cfg[0], 2);
    }

    /* PWM channels 0..5 use compare groups across counters 0..2; all three must run. */
    for (uint32_t cnt = 0U; cnt < 3U; cnt++) {
        pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, (pwm_counter_t)cnt, PWMV2_SHADOW_INDEX(0));
        pwmv2_counter_burst_disable(MOTOR_PWM, (pwm_counter_t)cnt);
        pwmv2_set_reload_update_time(MOTOR_PWM, (pwm_counter_t)cnt, pwm_reload_update_on_reload);
        pwmv2_enable_counter(MOTOR_PWM, (pwm_counter_t)cnt);
        pwmv2_start_pwm_output(MOTOR_PWM, (pwm_counter_t)cnt);
    }

    pwmv2_shadow_register_unlock(MOTOR_PWM);
    for (uint8_t i = 0; i < 6U; i++) {
        pwmv2_set_force_update_time(MOTOR_PWM, i, pwm_force_immediately);
        pwmv2_force_update_time_by_shadow(MOTOR_PWM, i, pwm_force_update_shadow_immediately);
        pwmv2_enable_force_by_software(MOTOR_PWM, i);
        pwmv2_force_output(MOTOR_PWM, i, pwm_force_output_0, false);
        pwmv2_enable_software_force(MOTOR_PWM, i);
    }
    pwmv2_shadow_register_lock(MOTOR_PWM);

    pwm_duty_set((float)s_duty_pct / 100.0f);
}

static void hall_qei_init(void)
{
    qeiv2_uvw_config_t uvw_config;

    init_qeiv2_uvw_pins(BOARD_BLDC_QEIV2_BASE);
    qeiv2_reset_counter(BOARD_BLDC_QEIV2_BASE);
    qeiv2_set_work_mode(BOARD_BLDC_QEIV2_BASE, qeiv2_work_mode_uvw);
    qeiv2_config_abz_uvw_signal_edge(BOARD_BLDC_QEIV2_BASE, true, true, true, true, true);
    qeiv2_get_uvw_position_defconfig(&uvw_config);
    uvw_config.pos_opt = qeiv2_uvw_pos_opt_next;
    (void)qeiv2_config_uvw_position(BOARD_BLDC_QEIV2_BASE, &uvw_config);
    qeiv2_release_counter(BOARD_BLDC_QEIV2_BASE);
}

static void print_hall_status(const char *tag)
{
    /* Read real pad levels directly: PB30=HALL_U(QEI1_A), PB31=HALL_V(QEI1_B), PB29=HALL_W(QEI1_Z). */
    uint32_t u = gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 30U);
    uint32_t v = gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 31U);
    uint32_t w = gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 29U);
    uint8_t hall = (uint8_t)((u << 2) | (v << 1) | w);
    uint32_t qei_pos = qeiv2_get_postion(BOARD_BLDC_QEIV2_BASE);

    printf("%s | step=%u hall_uvw=%u%u%u(code=%u%s) qei_pos=0x%08x | duty=%u%% step_ms=%u dir=%s\r\n",
           tag, (s_running || s_hold_step) ? (unsigned)s_step : 99U,
           (unsigned)u, (unsigned)v, (unsigned)w,
           (unsigned)hall, (hall == 0U || hall == 7U) ? ",INVALID" : "",
           (unsigned)qei_pos,
           (unsigned)s_duty_pct, (unsigned)s_step_ms, (s_dir > 0) ? "FWD" : "REV");
}

static void print_help(void)
{
    printf("\r\nCommands (single key, no Enter needed):\r\n");
    printf("  r : start forward\r\n");
    printf("  b : start backward\r\n");
    printf("  1-6 : hold step 0-5 (no auto commutation)\r\n");
    printf("  s : stop, all switches OFF\r\n");
    printf("  + / = : duty +2%% (default 12%%, range 2-40%%)\r\n");
    printf("  - / _ : duty -2%%\r\n");
    printf("  f     : step faster, step_ms -10ms (default 50ms, min 5ms)\r\n");
    printf("  w     : step slower, step_ms +10ms (max 1000ms)\r\n");
    printf("  p     : print Hall value once now\r\n");
    printf("  h / ? : show this help\r\n");
}

static void handle_key(char c)
{
    switch (c) {
    case '1':
    case '2':
    case '3':
    case '4':
    case '5':
    case '6': {
        uint8_t idx = (uint8_t)(c - '1');
        motor_all_off();
        s_running = false;
        s_hold_step = true;
        s_step = idx;
        motor_apply_step(s_step);
        printf("HOLD step %u (%s)\r\n", (unsigned)idx, s_steps[idx].name);
        print_hall_status("HOLD");
        break;
    }
    case 'r':
        motor_all_off();
        s_dir = 1;
        s_hold_step = false;
        s_running = true;
        s_step = 0;
        motor_apply_step(s_step);
        s_last_step_ms = s_uptime_ms;
        printf("RUN forward\r\n");
        print_hall_status("RUN ");
        break;
    case 'b':
        motor_all_off();
        s_dir = -1;
        s_hold_step = false;
        s_running = true;
        s_step = 0;
        motor_apply_step(s_step);
        s_last_step_ms = s_uptime_ms;
        printf("RUN backward\r\n");
        print_hall_status("RUN ");
        break;
    case 's':
        s_running = false;
        s_hold_step = false;
        motor_all_off();
        printf("STOP, all PWM outputs forced OFF\r\n");
        print_hall_status("STOP");
        break;
    case '+':
    case '=':
        if (s_duty_pct + 2U <= DUTY_MAX_PCT) {
            s_duty_pct += 2U;
        }
        pwm_duty_set((float)s_duty_pct / 100.0f);
        printf("duty=%u%%\r\n", (unsigned)s_duty_pct);
        break;
    case '-':
    case '_':
        if (s_duty_pct >= DUTY_MIN_PCT + 2U) {
            s_duty_pct -= 2U;
        } else {
            s_duty_pct = DUTY_MIN_PCT;
        }
        pwm_duty_set((float)s_duty_pct / 100.0f);
        printf("duty=%u%%\r\n", (unsigned)s_duty_pct);
        break;
    case 'f':
        s_step_ms = (s_step_ms > STEP_MS_MIN + 10U) ? (s_step_ms - 10U) : STEP_MS_MIN;
        printf("step_ms=%u ms\r\n", (unsigned)s_step_ms);
        break;
    case 'w':
        s_step_ms = (s_step_ms + 10U <= STEP_MS_MAX) ? (s_step_ms + 10U) : STEP_MS_MAX;
        printf("step_ms=%u ms\r\n", (unsigned)s_step_ms);
        break;
    case 'p':
        print_hall_status("POLL");
        break;
    case 'h':
    case '?':
        print_help();
        break;
    default:
        break;
    }
}

int main(void)
{
    board_init();
    init_pwm_pins(MOTOR_PWM);
    hall_qei_init();
    pwm_init();
    motor_all_off();

    printf("\r\n============================================================\r\n");
    printf("BLDC/PMSM open-loop six-step test (hpm5e31mc)\r\n");
    printf("PWM0 UH/UL/VH/VL/WH/WL = PD00..PD05, PWM %u kHz\r\n", PWM_FREQUENCY / 1000U);
    printf("Hall UVW on QEI1 = PB30/PB31/PB29 (CN5 2/3/4)\r\n");
    printf("BOOT state: STOP (all outputs OFF). Type 'r' or 'b' to start.\r\n");
    printf("============================================================\r\n");
    print_help();
    print_hall_status("INIT");

    uint8_t last_hall = (uint8_t)((gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 30U) << 2) |
                                  (gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 31U) << 1) |
                                  (gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 29U)));

    while (1) {
        char c = (char)console_try_receive_byte();
        if (c != 0) {
            handle_key(c);
        }

        board_delay_ms(1);
        s_uptime_ms++;

        /* Poll Hall pins every ~1 ms and report every edge so no sector is missed. */
        uint8_t hall_now = (uint8_t)((gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 30U) << 2) |
                                     (gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 31U) << 1) |
                                     (gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 29U)));
        if (hall_now != last_hall) {
            last_hall = hall_now;
            print_hall_status("HALL");
        }

        if (s_running && ((uint32_t)(s_uptime_ms - s_last_step_ms) >= s_step_ms)) {
            s_last_step_ms = s_uptime_ms;
            if (s_dir > 0) {
                s_step = (uint8_t)((s_step + 1U) % 6U);
            } else {
                s_step = (uint8_t)((s_step + 5U) % 6U);
            }
            motor_apply_step(s_step);
        }

        if ((uint32_t)(s_uptime_ms - s_last_idle_print_ms) >= 500U) {
            s_last_idle_print_ms = s_uptime_ms;
            print_hall_status(s_running ? "RUN " : "IDLE");
        }
    }
}
