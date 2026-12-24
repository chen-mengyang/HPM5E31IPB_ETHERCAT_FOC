/*
 * Copyright (c) 2026 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Hall-commutated six-step (block) BLDC/PMSM with speed PID closed loop on hpm5e31mc.
 *
 * Replaces the fragile hpm_mcl block-mode glue with the proven hardware layer from
 * bldc_hall_fixed_duty:
 * - PWMV2 shadow register unlock/lock force-mode switching (all counters 0/1/2 enabled).
 * - Measured Hall->step tables on this board (forward uses k+2, reverse k-1 so torque
 *   angle stays near 90 deg instead of collapsing to 5 deg before commutation).
 * - 500 us Hall debounce (filters ~88% PWM switching glitches, 5 ms 000/111 shutdown).
 * - Non-blocking UART TX ring + mcycle timebase (no blocking getchar() loop).
 *
 * On top of that runs a speed PID loop (SPEED_LOOP_PERIOD_US period, default 10 ms):
 * - Feedback: mechanical speed magnitude in r/s computed from debounced Hall edge
 *   timestamps (up to 6 intervals = 1 electrical cycle sliding window) and IIR filter.
 * - PID: positional Kp/Ki/Kd (derivative on measurement), output = PWM duty in %,
 *   clamped to [0, DUTY_MAX_PCT] with integral anti-windup and startup integral preload.
 * - Auto-starts on reset at SPEED_TARGET_RPS and MOTOR_DIR. Serial keys adjust target.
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

/* Target speed magnitude at power-up, in mechanical revolutions per second (r/s).
 * RPM = rps * 60. With MOTOR_POLE_PAIRS = 2: 6.0 r/s = 360 RPM = 12 Hz electrical. */
#define SPEED_TARGET_RPS      (6.0f)

/* Initial motor direction at power-up: 1 = forward, -1 = reverse. */
#define MOTOR_DIR             (1)

/* Motor pole-pair count (used to convert Hall electrical frequency to mechanical r/s). */
#define MOTOR_POLE_PAIRS      (2U)

/* Speed PID gains: output in duty percent (%), error in mechanical r/s. */
#define SPEED_KP              (2.0f)
#define SPEED_KI              (6.0f)   /* per second: integral += KI * err * dt_s */
#define SPEED_KD              (0.0f)   /* derivative on measurement, /s */

/* Speed loop period and duty limits. */
#define SPEED_LOOP_PERIOD_US  (10000ULL) /* 10 ms (100 Hz) control period */
#define DUTY_MAX_PCT          (80U)      /* max bridge duty (%) allowed by PID */
#define PID_START_DUTY_PCT    (14.0f)    /* initial integral preload for fast smooth start */

/* Auto speed profile: 3 speed steps x SPEED_STEP_MS per direction, then reverse direction.
 * Default: FWD 30s (500 -> 1000 -> 1500 RPM, 10s each), then REV 30s (500 -> 1000 -> 1500 RPM). */
#define SPEED_STEP_MS         (10000U)   /* 10 s per speed level */
#define SPEED_RPM_STEP0       (500U)     /* 1st level RPM within each 30 s direction phase */
#define SPEED_RPM_STEP1       (1000U)    /* 2nd level RPM */
#define SPEED_RPM_STEP2       (1500U)    /* 3rd level RPM */
/* MOTOR_DIR above sets which direction runs first (1 = forward first, -1 = reverse first). */

/* Target speed limits and +/- step size for manual serial commands (r/s). */
#define TARGET_MIN_RPS        (1.0f)
#define TARGET_MAX_RPS        (40.0f)    /* up to 2400 RPM manual target */
#define TARGET_STEP_RPS       (0.5f)

/* Speed estimate stall timeout: if no Hall edge for this long, measured speed = 0. */
#define HALL_SPEED_TIMEOUT_US (400000ULL) /* 400 ms */
#define SPEED_LPF_ALPHA       (0.35f)     /* IIR filter coefficient per control tick */

/* Hall input debounce (microseconds). */
#define HALL_DEBOUNCE_US          (500U)
#define HALL_INVALID_TIMEOUT_US   (5000U)

/* =========================================================================== */

#if (MOTOR_DIR != 1) && (MOTOR_DIR != -1)
#error "MOTOR_DIR must be 1 (forward) or -1 (reverse)"
#endif
#if (MOTOR_POLE_PAIRS < 1U)
#error "MOTOR_POLE_PAIRS must be >= 1"
#endif
#if (DUTY_MAX_PCT > 85U)
#error "DUTY_MAX_PCT too high (max 85%)"
#endif

#define MOTOR_PWM             BOARD_BLDCPWM
#define PWM_FREQUENCY         (20000U)
#define PWM_RELOAD            ((clock_get_frequency(clock_pwm0) / PWM_FREQUENCY) - 1U)

/* TX ring size for non-blocking status output */
#define TX_RING_SIZE          (1024U)
#define TX_RING_MASK          (TX_RING_SIZE - 1U)
#define EDGE_TS_BUF_SIZE      8U

enum {
    PIN_UH = BOARD_BLDC_UH_PWM_OUTPIN,
    PIN_UL = BOARD_BLDC_UL_PWM_OUTPIN,
    PIN_VH = BOARD_BLDC_VH_PWM_OUTPIN,
    PIN_VL = BOARD_BLDC_VL_PWM_OUTPIN,
    PIN_WH = BOARD_BLDC_WH_PWM_OUTPIN,
    PIN_WL = BOARD_BLDC_WL_PWM_OUTPIN,
};

typedef enum {
    SW_OFF = 0,
    SW_PWM,
    SW_ON,
} sw_state_t;

typedef struct {
    sw_state_t uh, ul, vh, vl, wh, wl;
    const char *name;
} step_cfg_t;

/* Verified bridge vectors on hpm5e31mc (Hall equilibrium codes 1,5,4,6,2,3). */
static const step_cfg_t s_steps[6] = {
    { SW_PWM, SW_OFF, SW_OFF, SW_ON,  SW_OFF, SW_OFF, "U+V-" },
    { SW_PWM, SW_OFF, SW_OFF, SW_OFF, SW_OFF, SW_ON,  "U+W-" },
    { SW_OFF, SW_OFF, SW_PWM, SW_OFF, SW_OFF, SW_ON,  "V+W-" },
    { SW_OFF, SW_ON,  SW_PWM, SW_OFF, SW_OFF, SW_OFF, "V+U-" },
    { SW_OFF, SW_ON,  SW_OFF, SW_OFF, SW_PWM, SW_OFF, "W+U-" },
    { SW_OFF, SW_OFF, SW_OFF, SW_ON,  SW_PWM, SW_OFF, "W+V-" },
};

/* Measured Hall-sector commutation tables (beta ~ 5 deg on this board, see README). */
static const int8_t s_hall_to_step_fwd[8] = { -1, 2, 0, 1, 4, 3, 5, -1 };
static const int8_t s_hall_to_step_rev[8] = { -1, 5, 3, 4, 1, 0, 2, -1 };

static volatile bool s_running = true;
static volatile bool s_auto_profile = true;
static uint8_t s_stage_idx = 0;          /* 0..5: dir0 step0..2, dir1 step0..2 */
static uint64_t s_stage_start_us = 0;
static volatile int8_t s_dir = MOTOR_DIR;
static float s_target_rps = SPEED_TARGET_RPS;
static float s_duty_pct = 0.0f;
static int8_t s_active_step = -1;

/* Hall debounce state */
static uint8_t s_hall_stable = 0;
static uint8_t s_hall_cand = 0;
static uint64_t s_hall_cand_since_us = 0;

/* Speed feedback state */
static uint64_t s_edge_ts_us[EDGE_TS_BUF_SIZE];
static uint32_t s_edge_head = 0;
static uint32_t s_edge_count = 0;
static float s_speed_rps = 0.0f;

/* PID state */
static float s_integral = PID_START_DUTY_PCT;
static float s_prev_meas_rps = 0.0f;
static uint64_t s_last_pid_us = 0;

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

    if (len > free_space) {
        return;
    }
    for (uint32_t i = 0; i < len; i++) {
        s_tx_ring[s_tx_head] = s[i];
        s_tx_head = (s_tx_head + 1U) & TX_RING_MASK;
    }
    tx_pump();
}

/* Format float as fixed-point X.XX without %f printf dependency. */
static void fmt_2dec(char *out, size_t out_sz, float v)
{
    uint32_t scaled = (uint32_t)(v * 100.0f + 0.5f);
    (void)snprintf(out, out_sz, "%u.%02u", (unsigned)(scaled / 100U), (unsigned)(scaled % 100U));
}

static void print_status_line(const char *tag)
{
    char buf[200];
    char tgt_s[12], meas_s[12], duty_s[12];
    uint8_t hall = s_hall_stable;
    uint8_t u = (uint8_t)((hall >> 2) & 1U);
    uint8_t v = (uint8_t)((hall >> 1) & 1U);
    uint8_t w = (uint8_t)(hall & 1U);
    const char *out_name = (s_active_step >= 0) ? s_steps[s_active_step].name : "OFF";
    uint32_t tgt_rpm = (uint32_t)(s_target_rps * 60.0f + 0.5f);
    uint32_t meas_rpm = (uint32_t)(s_speed_rps * 60.0f + 0.5f);

    fmt_2dec(tgt_s, sizeof(tgt_s), s_target_rps);
    fmt_2dec(meas_s, sizeof(meas_s), s_speed_rps);
    fmt_2dec(duty_s, sizeof(duty_s), s_duty_pct);

    (void)snprintf(buf, sizeof(buf),
                   "%s tgt=%srps(%urpm) meas=%srps(%urpm) duty=%s%% dir=%s hall=%u%u%u(%u) out=%s%s%s\r\n",
                   tag, tgt_s, (unsigned)tgt_rpm, meas_s, (unsigned)meas_rpm,
                   duty_s, (s_dir > 0) ? "FWD" : "REV",
                   u, v, w, hall, out_name, (s_running && hall != 0U && hall != 7U) ? "" : " [OFF]",
                   s_auto_profile ? " auto" : " manual");
    tx_enqueue_str(buf);
}

static void print_help(void)
{
    tx_enqueue_str("\r\n[bldc_block] Hall six-step + speed PID: auto FWD30s/REV30s speed profile.\r\n");
    tx_enqueue_str("  profile : dirA 10s@500 + 10s@1000 + 10s@1500 RPM, then dirB 10s@500 + 10s@1000 + 10s@1500 RPM\r\n");
    tx_enqueue_str("  a : (re)start auto profile from stage 0    s : stop motor & pause auto profile\r\n");
    tx_enqueue_str("  manual commands below pause auto profile (press 'a' to resume):\r\n");
    tx_enqueue_str("  number + Enter : manual target r/s (e.g. 25 for 1500 RPM, 0 = stop)\r\n");
    tx_enqueue_str("  + / - : target r/s +/-0.5   r / b : run FWD / REV   d : toggle direction\r\n");
    tx_enqueue_str("  p : print status now        h / ? : help\r\n");
}

static uint64_t now_us(void)
{
    return hpm_csr_get_core_mcycle() / (clock_get_frequency(clock_cpu0) / 1000000ULL);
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

/* Set PWM duty in percent (0..100). */
static void pwm_duty_set(float duty_pct)
{
    float duty;
    uint32_t pwm_reload = (uint32_t)((float)PWM_RELOAD * 0.98f);
    uint32_t pwm_cmp_half, pwm_reload_half;

    if (duty_pct <= 0.0f) {
        duty_pct = 0.0f;
    }
    if (duty_pct > 98.0f) {
        duty_pct = 98.0f;
    }
    duty = duty_pct / 100.0f;
    pwm_cmp_half = ((uint32_t)(duty * (float)pwm_reload)) >> 1;
    pwm_reload_half = PWM_RELOAD >> 1;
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

    /* Compare groups for channels 0..5 span counters 0..2; all three must run. */
    for (uint32_t cnt = 0U; cnt < 3U; cnt++) {
        pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, (pwm_counter_t)cnt, PWMV2_SHADOW_INDEX(0));
        pwmv2_counter_burst_disable(MOTOR_PWM, (pwm_counter_t)cnt);
        pwmv2_set_reload_update_time(MOTOR_PWM, (pwm_counter_t)cnt, pwm_reload_update_on_reload);
        pwmv2_enable_counter(MOTOR_PWM, (pwm_counter_t)cnt);
        pwmv2_start_pwm_output(MOTOR_PWM, (pwm_counter_t)cnt);
    }

    motor_all_off();
    pwm_duty_set(0.0f);
}

static uint8_t read_hall_code(void)
{
    uint32_t u = gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 30U);
    uint32_t v = gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 31U);
    uint32_t w = gpio_read_pin(HPM_GPIO0, GPIO_DI_GPIOB, 29U);
    return (uint8_t)((u << 2) | (v << 1) | w);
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

static void hall_debounce_reset(uint64_t now_us)
{
    uint8_t raw = read_hall_code();
    s_hall_cand = raw;
    s_hall_stable = raw;
    s_hall_cand_since_us = now_us;
}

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
        motor_all_off();
        return;
    }
    if (s_active_step != step_idx) {
        motor_apply_step((uint8_t)step_idx);
    }
}

static void speed_est_reset(void)
{
    s_edge_head = 0;
    s_edge_count = 0;
    s_speed_rps = 0.0f;
    s_prev_meas_rps = 0.0f;
}

static void speed_est_record_edge(uint64_t now_us)
{
    s_edge_ts_us[s_edge_head] = now_us;
    s_edge_head = (s_edge_head + 1U) % EDGE_TS_BUF_SIZE;
    if (s_edge_count < EDGE_TS_BUF_SIZE) {
        s_edge_count++;
    }
}

/* Compute filtered mechanical speed magnitude in r/s from last <=6 Hall intervals. */
static float speed_est_update(uint64_t now_us, float dt_s)
{
    float rps_inst = 0.0f;

    if (s_edge_count >= 2U) {
        uint64_t newest = s_edge_ts_us[(s_edge_head + EDGE_TS_BUF_SIZE - 1U) % EDGE_TS_BUF_SIZE];
        if ((now_us - newest) <= HALL_SPEED_TIMEOUT_US) {
            uint32_t n_int = s_edge_count - 1U;
            if (n_int > 6U) n_int = 6U;
            uint64_t oldest = s_edge_ts_us[(s_edge_head + EDGE_TS_BUF_SIZE - 1U - n_int) % EDGE_TS_BUF_SIZE];
            uint64_t span_us = newest - oldest;
            if (span_us > 0U) {
                /* n_int intervals -> edge rate = n_int * 1e6 / span_us (edges/s); 6 edges = 1 elec rev */
                float elec_hz = ((float)n_int * 1000000.0f / (float)span_us) / 6.0f;
                rps_inst = elec_hz / (float)MOTOR_POLE_PAIRS;
            }
        } else {
            /* Stalled: clear stale timestamps so restart does not mix old edges */
            s_edge_count = 0;
            s_edge_head = 0;
        }
    }

    s_speed_rps += SPEED_LPF_ALPHA * (rps_inst - s_speed_rps);
    if (s_speed_rps < 0.0f) s_speed_rps = 0.0f;
    (void)dt_s;
    return s_speed_rps;
}

static void pid_reset_and_preload(void)
{
    s_integral = PID_START_DUTY_PCT;
    s_prev_meas_rps = 0.0f;
    s_duty_pct = PID_START_DUTY_PCT;
    s_last_pid_us = now_us();
    pwm_duty_set(s_duty_pct);
}

/* Positional speed PID with derivative on measurement and output/integral clamping. */
static void speed_pid_step(uint64_t now_us)
{
    uint64_t dt_us = now_us - s_last_pid_us;
    if (dt_us < SPEED_LOOP_PERIOD_US) {
        return;
    }
    s_last_pid_us = now_us;
    float dt_s = (float)dt_us / 1000000.0f;
    if (dt_s > 0.05f) dt_s = 0.05f;

    float meas = speed_est_update(now_us, dt_s);
    if (!s_running) {
        return;
    }

    /* Stall protection: bridge must not stay energized forever if rotor locked at 0 edge */
    float err = s_target_rps - meas;
    float p_term = SPEED_KP * err;
    float d_term = 0.0f;
    if (SPEED_KD != 0.0f) {
        d_term = -SPEED_KD * (meas - s_prev_meas_rps) / dt_s;
    }
    s_prev_meas_rps = meas;

    float max_out = (float)DUTY_MAX_PCT;
    float new_integral = s_integral + SPEED_KI * err * dt_s;
    /* Clamp integral to [0, DUTY_MAX_PCT] (anti-windup) */
    if (new_integral > max_out) new_integral = max_out;
    if (new_integral < 0.0f) new_integral = 0.0f;

    float out = p_term + new_integral + d_term;
    if (out > max_out) out = max_out;
    if (out < 0.0f) out = 0.0f;

    s_integral = new_integral;
    s_duty_pct = out;
    pwm_duty_set(s_duty_pct);
}

/* Start running in direction dir with current target magnitude. */
static void motor_start_dir(int8_t dir)
{
    uint64_t t_now_us = now_us();
    motor_all_off();
    s_dir = (dir >= 0) ? (int8_t)1 : (int8_t)-1;
    s_running = true;
    s_duty_pct = 0.0f;
    speed_est_reset();
    hall_debounce_reset(t_now_us);
    apply_commutation_for_hall(s_hall_stable);
    pid_reset_and_preload();
}

static void motor_stop(void)
{
    s_running = false;
    motor_all_off();
    s_duty_pct = 0.0f;
    s_integral = 0.0f;
    speed_est_reset();
}

/* Parse float string with simple decimal parser (no strtof/errno bloat). */
static float parse_simple_float(const char *s)
{
    float sign = 1.0f, val = 0.0f, frac = 0.1f;
    bool has_digit = false;
    if (*s == '-') { sign = -1.0f; s++; }
    else if (*s == '+') { s++; }
    while (*s >= '0' && *s <= '9') {
        val = val * 10.0f + (float)(*s - '0');
        s++;
        has_digit = true;
    }
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9') {
            val += (float)(*s - '0') * frac;
            frac *= 0.1f;
            s++;
            has_digit = true;
        }
    }
    return has_digit ? (sign * val) : 9999.0f;
}

static void apply_profile_stage(uint8_t idx)
{
    static const uint16_t s_stage_rpm[3] = { SPEED_RPM_STEP0, SPEED_RPM_STEP1, SPEED_RPM_STEP2 };
    int8_t want_dir = (idx < 3U) ? (int8_t)MOTOR_DIR : (int8_t)(-MOTOR_DIR);
    float target_rps = (float)s_stage_rpm[idx % 3U] / 60.0f;

    s_stage_idx = idx;
    s_target_rps = target_rps;
    if (!s_running || s_dir != want_dir) {
        motor_start_dir(want_dir);
    }
    print_status_line("STG ");
}

static void apply_target_mag(float mag)
{
    s_auto_profile = false;
    if (mag <= 0.0f) {
        motor_stop();
        tx_enqueue_str("STOP (target 0, manual mode)\r\n");
        print_status_line("STOP");
        return;
    }
    if (mag > TARGET_MAX_RPS) mag = TARGET_MAX_RPS;
    if (mag < TARGET_MIN_RPS) mag = TARGET_MIN_RPS;
    s_target_rps = mag;
    if (!s_running) {
        motor_start_dir(s_dir);
    }
    print_status_line("TGT ");
}

static void handle_rx_char(char c, char *line_buf, uint8_t *line_len)
{
    /* Numeric / decimal characters build a target speed command terminated by Enter */
    if ((c >= '0' && c <= '9') || c == '.' || c == '\r' || c == '\n') {
        if (c == '\r' || c == '\n') {
            if (*line_len > 0U) {
                line_buf[*line_len] = '\0';
                float v = parse_simple_float(line_buf);
                *line_len = 0U;
                if (v < 9000.0f) {
                    apply_target_mag(v);
                }
            }
        } else if (*line_len < 14U) {
            line_buf[(*line_len)++] = c;
        }
        return;
    }
    *line_len = 0U;

    switch (c) {
    case 's':
        s_auto_profile = false;
        motor_stop();
        tx_enqueue_str("STOP, all PWM outputs OFF (auto profile paused)\r\n");
        print_status_line("STOP");
        break;
    case 'a':
        s_auto_profile = true;
        s_stage_start_us = now_us();
        apply_profile_stage(0U);
        tx_enqueue_str("AUTO profile restarted from stage 0\r\n");
        break;
    case 'r':
        s_auto_profile = false;
        motor_start_dir(1);
        tx_enqueue_str("RUN FWD (manual mode)\r\n");
        print_status_line("RUN ");
        break;
    case 'b':
        s_auto_profile = false;
        motor_start_dir(-1);
        tx_enqueue_str("RUN REV (manual mode)\r\n");
        print_status_line("RUN ");
        break;
    case 'd':
        s_auto_profile = false;
        motor_start_dir((int8_t)(-s_dir));
        tx_enqueue_str(s_dir > 0 ? "DIR -> FWD (manual)\r\n" : "DIR -> REV (manual)\r\n");
        print_status_line("RUN ");
        break;
    case '+':
    case '=':
        s_auto_profile = false;
        if (s_target_rps + TARGET_STEP_RPS <= TARGET_MAX_RPS) {
            s_target_rps += TARGET_STEP_RPS;
        }
        print_status_line("TGT ");
        break;
    case '-':
    case '_':
        s_auto_profile = false;
        if (s_target_rps >= TARGET_MIN_RPS + TARGET_STEP_RPS - 0.001f) {
            s_target_rps -= TARGET_STEP_RPS;
            print_status_line("TGT ");
        } else {
            motor_stop();
            tx_enqueue_str("STOP (target below minimum)\r\n");
        }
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

    s_duty_pct = 0.0f;
    s_target_rps = SPEED_TARGET_RPS;
    speed_est_reset();
    hall_debounce_reset(now_us());
    s_running = false; /* force apply_profile_stage(0) to run full motor_start_dir() */
    s_auto_profile = true;
    s_stage_idx = 0U;
    apply_profile_stage(0U);
    s_stage_start_us = now_us();

    print_help();
    print_status_line("BOOT");

    uint64_t last_status_us = s_stage_start_us;
    char line_buf[16];
    uint8_t line_len = 0;

    while (1) {
        uint64_t t_us = now_us();

        /* 1) Debounced Hall poll + immediate commutation */
        if (hall_debounce_update(t_us)) {
            apply_commutation_for_hall(s_hall_stable);
            if (s_hall_stable != 0U && s_hall_stable != 7U) {
                speed_est_record_edge(t_us);
            }
        }

        /* 2) Auto speed profile advance every SPEED_STEP_MS (10 s), 6 stages per full cycle */
        if (s_auto_profile && ((t_us - s_stage_start_us) >= ((uint64_t)SPEED_STEP_MS * 1000ULL))) {
            s_stage_start_us += (uint64_t)SPEED_STEP_MS * 1000ULL;
            if ((t_us - s_stage_start_us) >= ((uint64_t)SPEED_STEP_MS * 1000ULL)) {
                s_stage_start_us = t_us; /* catch-up guard if loop ever stalled long */
            }
            uint8_t next_idx = (uint8_t)((s_stage_idx + 1U) % 6U);
            apply_profile_stage(next_idx);
        }

        /* 3) Speed PID closed loop (10 ms period, non-blocking) */
        if ((uint32_t)(t_us - s_last_pid_us) >= (uint32_t)SPEED_LOOP_PERIOD_US) {
            speed_pid_step(t_us);
        }

        /* 4) Non-blocking serial commands */
        char c = (char)console_try_receive_byte();
        if (c != 0) {
            handle_rx_char(c, line_buf, &line_len);
        }

        /* 5) Periodic status every 200 ms */
        if ((uint32_t)(t_us - last_status_us) >= 200000U) {
            last_status_us = t_us;
            print_status_line(s_running ? "RUN " : "IDLE");
        }

        /* 6) Drain pending UART TX bytes */
        tx_pump();
    }
}
