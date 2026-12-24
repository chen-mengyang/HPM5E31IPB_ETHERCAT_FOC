/*
 * Copyright (c) 2026 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Hall-commutated six-step BLDC/PMSM drive with fixed PWM duty (no speed loop).
 *
 * Two user parameters below control direction and torque after re-build & flash:
 *   MOTOR_DUTY_PCT : fixed duty cycle (%) -> phase voltage / current / torque
 *   MOTOR_DIR      : 1 = forward, -1 = reverse
 *
 * - Commutation is purely driven by Hall state edges (PB30/PB31/PB29 via GPIO read).
 * - PWM duty stays fixed during running (no speed PI loop).
 * - Auto-starts with the two macros after reset. Optional UART keys for testing.
 * - Non-blocking UART TX ring + mcycle timebase keep commutation loop responsive.
 */

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include "board.h"
#include "hpm_clock_drv.h"
#include "hpm_csr_drv.h"
#include "hpm_pwmv2_drv.h"
#include "hpm_qeiv2_drv.h"
#include "hpm_gpio_drv.h"
#include "hpm_uart_drv.h"
#include "hpm_debug_console.h"

/* ==================== USER PARAMETERS (edit & re-flash) ==================== */

/* Fixed PWM duty in percent, range 2..40.
 * Larger duty -> higher phase voltage/current -> higher torque (and speed under load). */
#define MOTOR_DUTY_PCT        (15U)

/* Initial motor direction at power-up: 1 = forward first, -1 = reverse first. */
#define MOTOR_DIR             (1)

/* Auto forward/reverse alternation period per direction in ms (default 10000 = 10 s). */
#define MOTOR_TOGGLE_MS       (10000U)

/* Hall input debounce (microseconds).
 * Power-bridge PWM switching couples spikes onto Hall lines (measured ~88% spurious edges
 * without filtering, incl. 3 us-wide 000 glitches that caused stepper-like jerking/noise).
 * - Valid Hall code must stay stable HALL_DEBOUNCE_US before commutation switches.
 * - Invalid 000/111 must persist HALL_INVALID_TIMEOUT_US before shutting bridge off. */
#define HALL_DEBOUNCE_US          (500U)
#define HALL_INVALID_TIMEOUT_US   (5000U)

/* =========================================================================== */

#if (MOTOR_DUTY_PCT < 2U) || (MOTOR_DUTY_PCT > 40U)
#error "MOTOR_DUTY_PCT must be in range 2..40 (percent)"
#endif

#if (MOTOR_DIR != 1) && (MOTOR_DIR != -1)
#error "MOTOR_DIR must be 1 (forward) or -1 (reverse)"
#endif

#if (MOTOR_TOGGLE_MS < 200U)
#error "MOTOR_TOGGLE_MS must be >= 200 (ms)"
#endif

#define MOTOR_PWM             BOARD_BLDCPWM
#define PWM_FREQUENCY         (20000U)
#define PWM_RELOAD            ((clock_get_frequency(clock_pwm0) / PWM_FREQUENCY) - 1U)

/* Optional runtime UART tuning limits */
#define DUTY_MIN_PCT          (2U)
#define DUTY_MAX_PCT          (40U)

/* TX ring size for non-blocking status output */
#define TX_RING_SIZE          (1024U)
#define TX_RING_MASK          (TX_RING_SIZE - 1U)

/* Pin indices in PWM0 */
enum {
    PIN_UH = BOARD_BLDC_UH_PWM_OUTPIN,
    PIN_UL = BOARD_BLDC_UL_PWM_OUTPIN,
    PIN_VH = BOARD_BLDC_VH_PWM_OUTPIN,
    PIN_VL = BOARD_BLDC_VL_PWM_OUTPIN,
    PIN_WH = BOARD_BLDC_WH_PWM_OUTPIN,
    PIN_WL = BOARD_BLDC_WL_PWM_OUTPIN,
};

/* State of one switch: OFF = forced low, PWM = chopping with fixed duty, ON = forced high */
typedef enum {
    SW_OFF = 0,
    SW_PWM,
    SW_ON,
} sw_state_t;

typedef struct {
    sw_state_t uh, ul, vh, vl, wh, wl;
    const char *name;
} step_cfg_t;

/* Verified bridge vectors on hpm5e31mc:
 * step 0: U+V- -> rotor aligns to Hall code 1 (001)
 * step 1: U+W- -> rotor aligns to Hall code 5 (101)
 * step 2: V+W- -> rotor aligns to Hall code 4 (100)
 * step 3: V+U- -> rotor aligns to Hall code 6 (110)
 * step 4: W+U- -> rotor aligns to Hall code 2 (010)
 * step 5: W+V- -> rotor aligns to Hall code 3 (011)
 */
static const step_cfg_t s_steps[6] = {
    { SW_PWM, SW_OFF, SW_OFF, SW_ON,  SW_OFF, SW_OFF, "U+V-" },
    { SW_PWM, SW_OFF, SW_OFF, SW_OFF, SW_OFF, SW_ON,  "U+W-" },
    { SW_OFF, SW_OFF, SW_PWM, SW_OFF, SW_OFF, SW_ON,  "V+W-" },
    { SW_OFF, SW_ON,  SW_PWM, SW_OFF, SW_OFF, SW_OFF, "V+U-" },
    { SW_OFF, SW_ON,  SW_OFF, SW_OFF, SW_PWM, SW_OFF, "W+U-" },
    { SW_OFF, SW_OFF, SW_OFF, SW_ON,  SW_PWM, SW_OFF, "W+V-" },
};

/* Hall-code-indexed commutation tables (index = (U<<2)|(V<<1)|W, values = step index).
 * Measured on hpm5e31mc with 3-phase sinusoidal vector scan: the static equilibrium
 * of step k (angle 330+60k deg) sits only ~5 deg above the lower boundary of its
 * Hall sector (beta ~ 5 deg, not 30 deg). With k+1 in Hall h_k forward torque angle
 * collapses to [5..65] deg (near-zero torque before each commutation -> stepper-like
 * noise). Energizing step k+2 in Hall h_k for forward gives [65..125] deg torque
 * angle, symmetric to reverse k-1 which gives [55..115] deg. */
static const int8_t s_hall_to_step_fwd[8] = { -1, 2, 0, 1, 4, 3, 5, -1 };
static const int8_t s_hall_to_step_rev[8] = { -1, 5, 3, 4, 1, 0, 2, -1 };

static volatile bool s_running = true;
static volatile bool s_auto_cycle = true;
static volatile int8_t s_dir = MOTOR_DIR;
static int8_t s_active_step = -1;
static uint32_t s_duty_pct = MOTOR_DUTY_PCT;

/* Hall debounce state */
static uint8_t s_hall_stable = 0;
static uint8_t s_hall_cand = 0;
static uint64_t s_hall_cand_since_us = 0;

/* Non-blocking UART TX ring buffer */
static char s_tx_ring[TX_RING_SIZE];
static volatile uint32_t s_tx_head = 0;
static volatile uint32_t s_tx_tail = 0;

static void tx_pump(void)
{
    while (s_tx_tail != s_tx_head) {
        if (!uart_check_status(BOARD_CONSOLE_UART_BASE, uart_stat_tx_slot_avail)) {
            break;
        }
        uart_write_byte(BOARD_CONSOLE_UART_BASE, (uint8_t)s_tx_ring[s_tx_tail]);
        s_tx_tail = (s_tx_tail + 1U) & TX_RING_MASK;
    }
}

static void tx_enqueue_str(const char *s)
{
    uint32_t len = (uint32_t)strlen(s);
    uint32_t used = (s_tx_head - s_tx_tail) & TX_RING_MASK;
    uint32_t free_space = (TX_RING_SIZE - 1U) - used;

    /* Drop whole message rather than emit partial lines; never block commutation */
    if (len > free_space) {
        return;
    }
    for (uint32_t i = 0; i < len; i++) {
        s_tx_ring[s_tx_head] = s[i];
        s_tx_head = (s_tx_head + 1U) & TX_RING_MASK;
    }
    tx_pump();
}

static void print_status_line(const char *tag)
{
    static char buf[160];
    uint8_t hall = s_hall_stable;
    uint8_t u = (uint8_t)((hall >> 2) & 1U);
    uint8_t v = (uint8_t)((hall >> 1) & 1U);
    uint8_t w = (uint8_t)(hall & 1U);
    const char *out_name = (s_active_step >= 0) ? s_steps[s_active_step].name : "OFF";

    (void)snprintf(buf, sizeof(buf),
                   "%s | hall_uvw=%u%u%u(code=%u%s) out=%s | duty=%u%% dir=%s\r\n",
                   tag, u, v, w, hall, (hall == 0U || hall == 7U) ? ",INVALID" : "",
                   out_name, (unsigned)s_duty_pct, (s_dir > 0) ? "FWD" : "REV");
    tx_enqueue_str(buf);
}

static void print_help(void)
{
    tx_enqueue_str("\r\n[bldc_hall_fixed_duty] auto FWD/REV cycle by MOTOR_DIR, MOTOR_TOGGLE_MS, MOTOR_DUTY_PCT.\r\n");
    tx_enqueue_str("Optional UART test keys (single key, no Enter):\r\n");
    tx_enqueue_str("  s : stop motor and pause auto direction cycle\r\n");
    tx_enqueue_str("  a : resume auto FWD/REV cycle from current direction\r\n");
    tx_enqueue_str("  r : run forward now,  b : run reverse now (restarts direction timer, auto cycle on)\r\n");
    tx_enqueue_str("  + / - : runtime duty +/-2% (2%..40%, does not change macro)\r\n");
    tx_enqueue_str("  p : print status now,  h / ? : help\r\n");
}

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
    s_active_step = -1;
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
    s_active_step = (int8_t)idx;
}

static uint8_t read_hall_code(void)
{
    uint32_t u = gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 30U);
    uint32_t v = gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 31U);
    uint32_t w = gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 29U);
    return (uint8_t)((u << 2) | (v << 1) | w);
}

static void hall_debounce_reset(uint64_t now_us)
{
    uint8_t raw = read_hall_code();
    s_hall_cand = raw;
    s_hall_stable = raw;
    s_hall_cand_since_us = now_us;
}

/* Returns true when a new debounced Hall state is confirmed. */
static bool hall_debounce_update(uint64_t now_us)
{
    uint8_t raw = read_hall_code();

    if (raw != s_hall_cand) {
        s_hall_cand = raw;
        s_hall_cand_since_us = now_us;
        return false;
    }
    if (raw != s_hall_stable) {
        uint32_t need_us = (raw == 0U || raw == 7U) ? HALL_INVALID_TIMEOUT_US : HALL_DEBOUNCE_US;
        if ((uint32_t)(now_us - s_hall_cand_since_us) >= need_us) {
            s_hall_stable = raw;
            return true;
        }
    }
    return false;
}

static void apply_commutation_for_hall(uint8_t hall)
{
    int8_t step_idx;

    if (!s_running) {
        return;
    }
    step_idx = (s_dir > 0) ? s_hall_to_step_fwd[hall] : s_hall_to_step_rev[hall];
    if (step_idx < 0) {
        /* Invalid Hall 000/111 (e.g. disconnected sensor): shut bridge off safely */
        motor_all_off();
        return;
    }
    if (s_active_step != step_idx) {
        motor_apply_step((uint8_t)step_idx);
    }
}

static void pwm_duty_set(float duty)
{
    uint32_t pwm_reload = (uint32_t)((float)PWM_RELOAD * 0.98f);
    uint32_t pwm_cmp_half = ((uint32_t)(duty * (float)pwm_reload)) >> 1;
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

    /* Compare groups for channels 0..5 span counters 0..2; enable all three. */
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

static uint64_t now_ms(void)
{
    return hpm_csr_get_core_mcycle() / (clock_get_frequency(clock_cpu0) / 1000ULL);
}

/* Switch running direction immediately using debounced Hall state and current duty. */
static void run_direction(int8_t dir)
{
    const uint64_t now_us = hpm_csr_get_core_mcycle() / (clock_get_frequency(clock_cpu0) / 1000000ULL);
    motor_all_off();
    s_dir = dir;
    s_running = true;
    s_active_step = -1;
    hall_debounce_reset(now_us);
    apply_commutation_for_hall(s_hall_stable);
}

static void handle_key(char c, uint64_t *dir_start_ms)
{
    switch (c) {
    case 's':
        s_auto_cycle = false;
        s_running = false;
        motor_all_off();
        tx_enqueue_str("STOP, all PWM outputs forced OFF (auto cycle paused)\r\n");
        print_status_line("STOP");
        break;
    case 'a':
        run_direction(s_dir);
        s_auto_cycle = true;
        *dir_start_ms = now_ms();
        tx_enqueue_str("RESUME auto FWD/REV cycle\r\n");
        print_status_line("RUN ");
        break;
    case 'r':
        run_direction(1);
        s_auto_cycle = true;
        *dir_start_ms = now_ms();
        tx_enqueue_str("RUN forward (auto cycle restarted)\r\n");
        print_status_line("RUN ");
        break;
    case 'b':
        run_direction(-1);
        s_auto_cycle = true;
        *dir_start_ms = now_ms();
        tx_enqueue_str("RUN backward (auto cycle restarted)\r\n");
        print_status_line("RUN ");
        break;
    case '+':
    case '=':
        if (s_duty_pct + 2U <= DUTY_MAX_PCT) {
            s_duty_pct += 2U;
        }
        pwm_duty_set((float)s_duty_pct / 100.0f);
        print_status_line("DUTY");
        break;
    case '-':
    case '_':
        s_duty_pct = (s_duty_pct >= DUTY_MIN_PCT + 2U) ? (s_duty_pct - 2U) : DUTY_MIN_PCT;
        pwm_duty_set((float)s_duty_pct / 100.0f);
        print_status_line("DUTY");
        break;
    case 'p':
        print_status_line("POLL");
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

    /* Auto-start with macro settings on power-up/reset */
    const uint64_t cycles_per_us = clock_get_frequency(clock_cpu0) / 1000000ULL;
    const uint64_t cycles_per_ms = clock_get_frequency(clock_cpu0) / 1000ULL;
    uint64_t now_us = hpm_csr_get_core_mcycle() / cycles_per_us;

    s_duty_pct = MOTOR_DUTY_PCT;
    s_dir = MOTOR_DIR;
    s_auto_cycle = true;
    s_running = true;
    hall_debounce_reset(now_us);
    pwm_duty_set((float)s_duty_pct / 100.0f);
    apply_commutation_for_hall(s_hall_stable);

    print_help();
    print_status_line("BOOT");

    uint64_t dir_start_ms = hpm_csr_get_core_mcycle() / cycles_per_ms;
    uint64_t win_start_ms = dir_start_ms;
    uint32_t edges_in_win = 0;

    while (1) {
        /* 1) Debounced Hall poll + immediate commutation on confirmed state change */
        now_us = hpm_csr_get_core_mcycle() / cycles_per_us;
        if (hall_debounce_update(now_us)) {
            edges_in_win++;
            apply_commutation_for_hall(s_hall_stable);
        }

        /* 2) Periodic auto forward/reverse alternation (default 10 s per direction) */
        uint64_t now_ms_val = hpm_csr_get_core_mcycle() / cycles_per_ms;
        if (s_auto_cycle && s_running && ((now_ms_val - dir_start_ms) >= (uint64_t)MOTOR_TOGGLE_MS)) {
            run_direction((int8_t)(-s_dir));
            dir_start_ms = now_ms_val;
            edges_in_win = 0;
            win_start_ms = now_ms_val;
            tx_enqueue_str(s_dir > 0 ? "AUTO -> FWD\r\n" : "AUTO -> REV\r\n");
            print_status_line("SWT ");
        }

        /* 3) Non-blocking serial test commands */
        char c = (char)console_try_receive_byte();
        if (c != 0) {
            handle_key(c, &dir_start_ms);
        }

        /* 4) Periodic status every 200 ms with measured debounced Hall transition rate */
        uint64_t now_ms_loop = hpm_csr_get_core_mcycle() / cycles_per_ms;
        uint32_t elapsed_ms = (uint32_t)(now_ms_loop - win_start_ms);
        if (elapsed_ms >= 200U) {
            char buf[64];
            uint32_t edge_rate = (uint32_t)(((uint64_t)edges_in_win * 1000ULL) / elapsed_ms);
            uint32_t elec_hz = edge_rate / 6U;
            (void)snprintf(buf, sizeof(buf), "SPEED hall_edge/s=%u eHz~=%u\r\n",
                           (unsigned)edge_rate, (unsigned)elec_hz);
            tx_enqueue_str(buf);
            print_status_line(s_running ? "RUN " : "IDLE");
            edges_in_win = 0;
            win_start_ms = now_ms_loop;
        }

        /* 5) Drain pending UART TX bytes into hardware FIFO without blocking */
        tx_pump();
    }
}
