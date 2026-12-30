/*
 * Copyright (c) 2021-2026 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */
#include "board.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#if defined(HPMSOC_HAS_HPMSDK_PWMV2)
#include "hpm_pwmv2_drv.h"
#endif
#include "hpm_trgm_drv.h"
#ifdef HPMSOC_HAS_HPMSDK_GPTMRV2
#include "hpm_gptmrv2_drv.h"
#else
#include "hpm_gptmr_drv.h"
#endif
#include "hpm_clock_drv.h"
#include "hpm_gpio_drv.h"
#include "hpm_adc_v2.h"
#include "hpm_adc16_drv.h"
#include "hpm_mcl_loop.h"
#include "mt6816.h"
#include "speed_loop.h"
#include "position_loop.h"
#include "console.h"
#include "hpm_mchtmr_drv.h"
#include <string.h>
#include "hpm_mcl_detect.h"

#define ADC_SETTLE_FRAMES (PWM_FREQUENCY * 300U / 1000U)
#define ADC_ZERO_FRAMES   (PWM_FREQUENCY * 200U / 1000U)
#define ADC_BOOT_FRAMES   (ADC_SETTLE_FRAMES + ADC_ZERO_FRAMES)
static volatile bool adc_zero_done;
static volatile uint32_t adc_zero_sum[4], adc_zero_count;
#ifndef ADC_DIAGNOSTIC_ONLY
#define ADC_DIAGNOSTIC_ONLY 0
#endif
#if ADC_DIAGNOSTIC_ONLY
static volatile unsigned pair_count, changed_u, changed_v;
static volatile unsigned phase_min = UINT32_MAX, phase_max;
static volatile int min_u, max_u, min_v, max_v;
#endif
#define PWM_RELOAD                  ((motor_clock_hz/PWM_FREQUENCY) - 1)
#define MOTOR0_BLDCPWM              BOARD_BLDCPWM
#define PWM_DEAD_AREA_TICK   (100)
#define MOTOR0_CURRENT_LOOP_BANDWIDTH (500)
#define ADCU_INDEX 0
#define ADCV_INDEX 1
#define ADC_IBUS_SLOT 1U
#define ADC_W_SLOT 1U
#define ADC_VBUS_SLOT 2U
#define ADC_NTC_SLOT 2U
/* Second ADC trigger: active-vector DC-link current sample. */
#define ADC_BUS_TRG        ADC16_CONFIG_TRG0B
#define ADC_BUS_TRG_SLOT   (ADC_BUS_TRG * 4U)
#define PWM_BUS_TRGO_CHN   (BOARD_BLDC_PWM_TRIG_OUT_CHN + 1U)
#define PWM_BUS_TRIG_CMP   (BOARD_BLDCPWM_CMP_TRIG_CMP + 1U)
#define PWM_BUS_TRIG_SHADOW PWMV2_SHADOW_INDEX(10)
static unsigned adc_w_midpoint, adc_bus_midpoint;
static volatile unsigned incomplete_pairs;
static volatile int last_w, last_bus;
static volatile uint16_t adc_bus_active_frame;
static volatile unsigned bus_tag_ok, bus_tag_err;
static volatile int ibus_avg_counts;

#ifndef BOARD_BLDC_SW_FOC_SPEED_LOOP_SPEED_KP
#define BOARD_BLDC_SW_FOC_SPEED_LOOP_SPEED_KP (0.0074f)
#define BOARD_BLDC_SW_FOC_SPEED_LOOP_SPEED_KI (0.0001f)
#define BOARD_BLDC_SW_FOC_POSITION_LOOP_SPEED_KP (0.05f)
#define BOARD_BLDC_SW_FOC_POSITION_LOOP_SPEED_KI (0.001f)
#define BOARD_BLDC_SW_FOC_POSITION_KP (154.7f)
#define BOARD_BLDC_SW_FOC_POSITION_KI (0.113f)
#endif

/* ADC writes packed 32-bit PMT words. Consumers only see validated frames. */
ATTR_PLACE_AT_NONCACHEABLE_BSS_WITH_ALIGNMENT(ADC_SOC_DMA_ADDR_ALIGNMENT)
static volatile uint32_t adc_buff[2][BOARD_BLDC_ADC_PMT_DMA_SIZE_IN_4BYTES];
static volatile uint16_t adc_frame[2][3];
static volatile uint32_t consecutive_ok;
static volatile uint32_t adc_late, adc_tags, adc_conflicts, adc_gaps;
static const uint8_t adc_channels[2][3] = {
    {BOARD_BLDC_ADC_CH_U, BOARD_BLDC_ADC_CH_W, BOARD_BLDC_ADC_CH_VBUS},
    {BOARD_BLDC_ADC_CH_V, BOARD_BLDC_ADC_CH_IBUS, BOARD_BLDC_ADC_CH_NTC},
};
int32_t motor_clock_hz;
static int64_t position_origin;
typedef struct {
    mcl_encoder_t encoder;
    mcl_filter_iir_df1_t encoder_iir;
    mcl_filter_iir_df1_memory_t encoder_iir_mem[2];
    mcl_analog_t analog;
    mcl_drivers_t drivers;
    mcl_control_t control;
    mcl_loop_t loop;
    mcl_detect_t detect;
    struct {
        mcl_cfg_t mcl;
        mcl_encoer_cfg_t encoder;
        mcl_filter_iir_df1_cfg_t encoder_iir;
        mcl_filter_iir_df1_matrix_t encoder_iir_mat[2];
        mcl_analog_cfg_t analog;
        mcl_drivers_cfg_t drivers;
        mcl_control_cfg_t control;
        mcl_loop_cfg_t loop;
        mcl_detect_cfg_t detect;
    } cfg;
} motor0_t;

ATTR_PLACE_AT_FAST_RAM_INIT motor0_t motor0;
ATTR_PLACE_AT_FAST_RAM_INIT uint32_t adc_u_midpoint, adc_v_midpoint;

hpm_mcl_stat_t enable_all_pwm_output(void);
hpm_mcl_stat_t disable_all_pwm_output(void);
hpm_mcl_stat_t pwm_duty_set(mcl_drivers_channel_t chn, float duty);
void pwm_init(void);
hpm_mcl_stat_t adc_init(void);
hpm_mcl_stat_t adc_value_get(mcl_analog_chn_t chn, int32_t *value);
hpm_mcl_stat_t encoder_get_theta(float *theta);
hpm_mcl_stat_t encoder_get_abs_theta(float *theta);
enum motor_fault_code {
    fault_none, fault_sensor, fault_adc, fault_current, fault_mcl, fault_deadline, fault_stall
};

static volatile bool running;
static volatile bool bridge_pending;
static unsigned start_attempts;
static volatile enum motor_fault_code fault;
static volatile int fault_sub;
static volatile uint32_t adc_ticks;
static volatile unsigned adc_trigger_counter;
static uint32_t ticks_per_ms;
static uint64_t deadline;
static uint32_t run_ticks;
static volatile uint32_t peak_adc;
static volatile uint32_t quiet_ticks;
static volatile unsigned idle_max;
static volatile int idle_u, idle_v;
static volatile int trip_u, trip_v;
static volatile uint32_t trip_tick;
/* Electrical zero in radians; recalibrated at runtime by the 'align' command. */
volatile float electrical_offset_rad = ELECTRICAL_OFFSET_DEG * MCL_PI / 180.0f;
#if !USE_SDK_LOOP
static volatile unsigned still_ms;
/* Slot 14: disconnected baseline; 15/16: startup settling window. */
typedef struct {
    uint32_t n;
    uint32_t sum[4];
    uint64_t ss[4];
} adc_window_t;
static adc_window_t adc_windows[17];

static void record_adc_window(unsigned index)
{
    adc_window_t *win = &adc_windows[index];
    uint32_t x[4] = {adc_frame[0][0], adc_frame[1][0], adc_frame[0][ADC_W_SLOT],
                     adc_frame[1][ADC_IBUS_SLOT]};
    for (unsigned i = 0; i < 4; ++i) {
        win->sum[i] += x[i];
        win->ss[i] += x[i] * x[i];
    }
    ++win->n;
}
static volatile float current_id_ref, current_iq_ref;
static volatile bool speed_mode;
static volatile float speed_ref_rpm;
static speed_loop_t speed_loop;
static volatile position_mode_t position_mode;
static volatile float position_target_deg;
static volatile int position_zero_count;
static volatile float position_extent_deg;
static position_loop_t position_loop;
static volatile int md_milli, mq_milli;
static volatile int iavg_ma;
static volatile int trace[8];
static volatile int align_mode;
static volatile uint32_t align_ticks, align_still_ticks, align_kick_ticks, align_kicks;
static volatile int align_ref_count;
#endif

static void stop_motor(enum motor_fault_code reason)
{
    uint32_t irq = disable_global_irq(CSR_MSTATUS_MIE_MASK);
    disable_all_pwm_output();
    bridge_pending = false;
    align_mode = 0;
    speed_mode = false;
    position_mode = position_off;
    ibus_avg_counts = 0;
    if (running) {
        running = false;
        /* Load a neutral vector while disconnected, before a subsequent start. */
        pwm_duty_set(mcl_drivers_chn_a, 0.5f);
        pwm_duty_set(mcl_drivers_chn_b, 0.5f);
        pwm_duty_set(mcl_drivers_chn_c, 0.5f);
    }
    pwmv2_shadow_register_unlock(MOTOR0_BLDCPWM);
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, PWMV2_SHADOW_INDEX(9), 1, 0, false);
    pwmv2_shadow_register_lock(MOTOR0_BLDCPWM);
    pwmv2_issue_shadow_register_lock_event(MOTOR0_BLDCPWM);
    hpm_mcl_loop_disable(&motor0.loop);
    if (fault == fault_none) {
        fault = reason;
    }
    restore_global_irq(irq);
}

static void finish_align(int count)
{
    uint32_t phase = (uint32_t)(ENCODER_DIRECTION * count * MOTOR_POLE_PAIRS) & (ENCODER_CPR - 1U);
    float elec = (float)phase * (360.0f / ENCODER_CPR);
    /* With this wiring/sense polarity, positive id holds the rotor at the
     * anti-aligned (180 deg electrical) equilibrium, hence +180 deg here. */
    float offset = fmodf(540.0f - elec, 360.0f);
    electrical_offset_rad = offset * MCL_PI / 180.0f;
    current_id_ref = 0.0f;
    current_iq_ref = 0.0f;
    align_mode = 0;
    char line[96];
    int n = snprintf(line, sizeof(line),
                     "ALIGN cnt=%d elec=%.2f offset=%.2f\r\n", count, elec, offset);
    if (n > 0 && n < (int)sizeof(line)) console_send(line, (unsigned)n);
}

static void motor_fault(mcl_detect_status status)
{
    (void)status;
    stop_motor(fault_mcl);
}

static void motor0_control_init(void)
{
    /* Required by the MCL control interface. */
}
static void control_tick(void);
static void check_watchdog(void);

hpm_mcl_stat_t analog_update_sample_location(mcl_analog_chn_t chn, uint32_t tick)
{
    (void)chn;
    (void)tick;
    return mcl_success;
}

hpm_mcl_stat_t encoder_start_sample(void)
{
    return mt6816_prime() ? mcl_success : mcl_fail;
}

static bool motor_init(void)
{
    motor0.cfg.mcl.physical.board.analog[analog_a_current].adc_reference_vol = 3.3;
    motor0.cfg.mcl.physical.board.analog[analog_a_current].opamp_gain = CURRENT_GAIN;
    motor0.cfg.mcl.physical.board.analog[analog_a_current].sample_precision = 4095;
    motor0.cfg.mcl.physical.board.analog[analog_a_current].sample_res = CURRENT_SHUNT_OHM;

    motor0.cfg.mcl.physical.board.analog[analog_b_current].adc_reference_vol = 3.3;
    motor0.cfg.mcl.physical.board.analog[analog_b_current].opamp_gain = CURRENT_GAIN;
    motor0.cfg.mcl.physical.board.analog[analog_b_current].sample_precision = 4095;
    motor0.cfg.mcl.physical.board.analog[analog_b_current].sample_res = CURRENT_SHUNT_OHM;

    motor0.cfg.mcl.physical.board.num_current_sample_res = 2;
    motor0.cfg.mcl.physical.board.pwm_dead_time_tick = PWM_DEAD_AREA_TICK;
    motor0.cfg.mcl.physical.board.pwm_frequency = PWM_FREQUENCY;
    motor0.cfg.mcl.physical.board.pwm_reload = PWM_RELOAD;
    motor0.cfg.mcl.physical.motor.i_max = 9;
    motor0.cfg.mcl.physical.motor.inertia = 0.075;
    motor0.cfg.mcl.physical.motor.ls = 0.00263;
    motor0.cfg.mcl.physical.motor.pole_num = MOTOR_POLE_PAIRS;
    motor0.cfg.mcl.physical.motor.power = 50;
    motor0.cfg.mcl.physical.motor.res = 0.0011;
    motor0.cfg.mcl.physical.motor.rpm_max = 3500;
    motor0.cfg.mcl.physical.motor.vbus = 1; /* Unused by modulation_ab; kept only for MCL init. */
    motor0.cfg.mcl.physical.motor.flux = 0.0015;
    motor0.cfg.mcl.physical.motor.ld = 0.0026;
    motor0.cfg.mcl.physical.motor.lq = 0.0026;
    motor0.cfg.mcl.physical.time.adc_sample_ts = MCL_FREQUENCY_TO_PERIOD(PWM_FREQUENCY);
    motor0.cfg.mcl.physical.time.current_loop_ts = MCL_FREQUENCY_TO_PERIOD(PWM_FREQUENCY);
    motor0.cfg.mcl.physical.time.encoder_process_ts = MCL_FREQUENCY_TO_PERIOD(PWM_FREQUENCY);
    motor0.cfg.mcl.physical.time.speed_loop_ts = (MCL_FREQUENCY_TO_PERIOD(PWM_FREQUENCY)) * 5;
    motor0.cfg.mcl.physical.time.position_loop_ts = (MCL_FREQUENCY_TO_PERIOD(PWM_FREQUENCY)) * 20;
    motor0.cfg.mcl.physical.time.mcu_clock_tick = clock_get_frequency(clock_cpu0);
    motor0.cfg.mcl.physical.time.pwm_clock_tick = clock_get_frequency(clock_pwm0);

    motor0.cfg.analog.enable_a_current = true;
    motor0.cfg.analog.enable_b_current = true;
    memset(motor0.cfg.analog.enable_filter, false, MCL_ANALOG_CHN_NUM);
    motor0.cfg.analog.enable_vbus = false; /* Use the configured 24 V bus. */

    motor0.cfg.encoder.communication_interval_us = 0;
    motor0.cfg.encoder.disable_start_sample_interrupt = true;
    motor0.cfg.encoder.period_call_time_s = MCL_FREQUENCY_TO_PERIOD(PWM_FREQUENCY);
    motor0.cfg.encoder.precision = ENCODER_CPR;
    motor0.cfg.encoder.speed_abs_switch_m_t = 5;
    motor0.cfg.encoder.speed_cal_method = encoder_method_m;
    motor0.cfg.encoder.timeout_s = 0.5;

    /**
     * @brief loop pass fpass 100 fstop 2000
     *
     */
    motor0.cfg.encoder_iir.section = 2;
    motor0.cfg.encoder_iir.matrix = motor0.cfg.encoder_iir_mat;
    motor0.cfg.encoder_iir_mat[0].a1 = -1.947404031871316831825424742419272661209f;
    motor0.cfg.encoder_iir_mat[0].a2 = 0.95152023575172306468772376319975592196f;
    motor0.cfg.encoder_iir_mat[0].b0 = 1;
    motor0.cfg.encoder_iir_mat[0].b1 = 2;
    motor0.cfg.encoder_iir_mat[0].b2 = 1;
    motor0.cfg.encoder_iir_mat[0].scale = 0.001029050970101526990552187612593115773f;

    motor0.cfg.encoder_iir_mat[1].a1 = -1.88285893096534651114382086234400048852f;
    motor0.cfg.encoder_iir_mat[1].a2 = 0.886838706662149367510039610351668670774f;
    motor0.cfg.encoder_iir_mat[1].b0 = 1;
    motor0.cfg.encoder_iir_mat[1].b1 = 2;
    motor0.cfg.encoder_iir_mat[1].b2 = 1;
    motor0.cfg.encoder_iir_mat[1].scale = 0.000994943924200649039424337871651005116f;

    motor0.cfg.control.callback.init = motor0_control_init;
    motor0.cfg.control.currentd_pid_cfg.cfg.integral_max = 100;
    motor0.cfg.control.currentd_pid_cfg.cfg.integral_min = -100;
    motor0.cfg.control.currentd_pid_cfg.cfg.output_max = 15;
    motor0.cfg.control.currentd_pid_cfg.cfg.output_min = -15;
    motor0.cfg.control.currentd_pid_cfg.cfg.kp = motor0.cfg.mcl.physical.motor.ls *
                                                (powf(MOTOR0_CURRENT_LOOP_BANDWIDTH * 2 * MCL_PI, 2)) *
                                                motor0.cfg.mcl.physical.time.current_loop_ts * 1.5f;
    motor0.cfg.control.currentd_pid_cfg.cfg.ki = motor0.cfg.mcl.physical.motor.res *
                                                (powf(MOTOR0_CURRENT_LOOP_BANDWIDTH * 2 * MCL_PI, 2)) *
                                                motor0.cfg.mcl.physical.time.current_loop_ts * 1.5f;
    motor0.cfg.control.currentq_pid_cfg.cfg.integral_max = 100;
    motor0.cfg.control.currentq_pid_cfg.cfg.integral_min = -100;
    motor0.cfg.control.currentq_pid_cfg.cfg.output_max = 15;
    motor0.cfg.control.currentq_pid_cfg.cfg.output_min = -15;
    motor0.cfg.control.currentq_pid_cfg.cfg.kp = motor0.cfg.mcl.physical.motor.ls *
                                                (powf(MOTOR0_CURRENT_LOOP_BANDWIDTH * 2 * MCL_PI, 2)) *
                                                motor0.cfg.mcl.physical.time.current_loop_ts * 1.5f;
    motor0.cfg.control.currentq_pid_cfg.cfg.ki = motor0.cfg.mcl.physical.motor.res *
                                                (powf(MOTOR0_CURRENT_LOOP_BANDWIDTH * 2 * MCL_PI, 2)) *
                                                motor0.cfg.mcl.physical.time.current_loop_ts * 1.5f;

    motor0.cfg.control.dead_area_compensation_cfg.cfg.lowpass_k = 0.1;

    motor0.cfg.control.speed_pid_cfg.cfg.integral_max = 100;
    motor0.cfg.control.speed_pid_cfg.cfg.integral_min = -100;
    motor0.cfg.control.speed_pid_cfg.cfg.output_max = 5;
    motor0.cfg.control.speed_pid_cfg.cfg.output_min = -5;
    motor0.cfg.control.speed_pid_cfg.cfg.kp = BOARD_BLDC_SW_FOC_SPEED_LOOP_SPEED_KP;
    motor0.cfg.control.speed_pid_cfg.cfg.ki = BOARD_BLDC_SW_FOC_SPEED_LOOP_SPEED_KI;

    motor0.cfg.control.position_pid_cfg.cfg.integral_max = 10;
    motor0.cfg.control.position_pid_cfg.cfg.integral_min = -10;
    motor0.cfg.control.position_pid_cfg.cfg.output_max = 50;
    motor0.cfg.control.position_pid_cfg.cfg.output_min = -50;
    motor0.cfg.control.position_pid_cfg.cfg.kp = BOARD_BLDC_SW_FOC_POSITION_KP;
    motor0.cfg.control.position_pid_cfg.cfg.ki = BOARD_BLDC_SW_FOC_POSITION_KI;

    motor0.cfg.drivers.callback.init = pwm_init;
    motor0.cfg.drivers.callback.enable_all_drivers = enable_all_pwm_output;
    motor0.cfg.drivers.callback.disable_all_drivers = disable_all_pwm_output;
    motor0.cfg.drivers.callback.update_duty_cycle = pwm_duty_set;
    motor0.cfg.analog.callback.init = adc_init;
    motor0.cfg.analog.callback.update_sample_location = analog_update_sample_location;
    motor0.cfg.analog.callback.get_value = adc_value_get;
    motor0.cfg.encoder.callback.init = NULL;
    motor0.cfg.encoder.callback.start_sample = encoder_start_sample;
    motor0.cfg.encoder.callback.get_theta = encoder_get_theta;
    motor0.cfg.encoder.callback.get_absolute_theta = encoder_get_abs_theta;

    motor0.cfg.loop.mode = mcl_mode_foc;
    motor0.cfg.loop.enable_speed_loop = false;

    motor0.cfg.detect.enable_detect = true;
    motor0.cfg.detect.en_submodule_detect.analog = true;
    motor0.cfg.detect.en_submodule_detect.drivers = true;
    motor0.cfg.detect.en_submodule_detect.encoder = true;
    motor0.cfg.detect.en_submodule_detect.loop = true;
    motor0.cfg.detect.callback.disable_output = disable_all_pwm_output;
    motor0.cfg.detect.callback.user_process = motor_fault;

    if (hpm_mcl_analog_init(&motor0.analog, &motor0.cfg.analog, &motor0.cfg.mcl) != mcl_success) {
        fault = fault_adc;
        return false;
    }
    hpm_mcl_filter_iir_df1_init(&motor0.encoder_iir, &motor0.cfg.encoder_iir, &motor0.encoder_iir_mem[0]);
    if (hpm_mcl_encoder_init(&motor0.encoder, &motor0.cfg.mcl, &motor0.cfg.encoder, &motor0.encoder_iir) != mcl_success) {
        return false;
    }
    if (hpm_mcl_drivers_init(&motor0.drivers, &motor0.cfg.drivers) != mcl_success || fault ||
        hpm_mcl_control_init(&motor0.control, &motor0.cfg.control) != mcl_success) {
        stop_motor(fault_mcl);
        return false;
    }
    /* MCL v2 checks loop.cfg before assigning it in loop_init_v2. */
    motor0.loop.cfg = &motor0.cfg.loop;
    if (hpm_mcl_loop_init(&motor0.loop, &motor0.cfg.loop, &motor0.cfg.mcl,
                    &motor0.encoder, &motor0.analog, &motor0.control, &motor0.drivers, NULL, NULL) != mcl_success) {
        stop_motor(fault_mcl);
        return false;
    }
    motor0.loop.const_time.position_ts = &motor0.cfg.mcl.physical.time.position_loop_ts;
    hpm_mcl_detect_init(&motor0.detect, &motor0.cfg.detect, &motor0.loop, &motor0.encoder, &motor0.analog, &motor0.drivers);
    hpm_mcl_enable_dq_axis_decoupling(&motor0.loop);
    hpm_mcl_enable_dead_area_compensation(&motor0.loop);
    return true;
}

void motor0_speed_loop_para_init(void)
{

    motor0.cfg.control.speed_pid_cfg.cfg.integral_max = 100;
    motor0.cfg.control.speed_pid_cfg.cfg.integral_min = -100;
    motor0.cfg.control.speed_pid_cfg.cfg.output_max = 5;
    motor0.cfg.control.speed_pid_cfg.cfg.output_min = -5;
    motor0.cfg.control.speed_pid_cfg.cfg.kp = BOARD_BLDC_SW_FOC_SPEED_LOOP_SPEED_KP;
    motor0.cfg.control.speed_pid_cfg.cfg.ki = BOARD_BLDC_SW_FOC_SPEED_LOOP_SPEED_KI;

    hpm_mcl_disable_dead_area_compensation(&motor0.loop);

    motor0.cfg.control.currentd_pid_cfg.cfg.kp = motor0.cfg.mcl.physical.motor.ls *
                                                (powf(MOTOR0_CURRENT_LOOP_BANDWIDTH * 2 * MCL_PI, 2)) *
                                                motor0.cfg.mcl.physical.time.current_loop_ts * 1.5f;
    motor0.cfg.control.currentd_pid_cfg.cfg.ki = motor0.cfg.mcl.physical.motor.res *
                                                (powf(MOTOR0_CURRENT_LOOP_BANDWIDTH * 2 * MCL_PI, 2)) *
                                                motor0.cfg.mcl.physical.time.current_loop_ts * 1.5f;
    motor0.cfg.control.currentq_pid_cfg.cfg.kp = motor0.cfg.mcl.physical.motor.ls *
                                                (powf(MOTOR0_CURRENT_LOOP_BANDWIDTH * 2 * MCL_PI, 2)) *
                                                motor0.cfg.mcl.physical.time.current_loop_ts * 1.5f;
    motor0.cfg.control.currentq_pid_cfg.cfg.ki = motor0.cfg.mcl.physical.motor.res *
                                                (powf(MOTOR0_CURRENT_LOOP_BANDWIDTH * 2 * MCL_PI, 2)) *
                                                motor0.cfg.mcl.physical.time.current_loop_ts * 1.5f;
}

void motor0_position_loop_para_init(void)
{

    motor0.cfg.control.speed_pid_cfg.cfg.integral_max = 100;
    motor0.cfg.control.speed_pid_cfg.cfg.integral_min = -100;
    motor0.cfg.control.speed_pid_cfg.cfg.output_max = 5;
    motor0.cfg.control.speed_pid_cfg.cfg.output_min = -5;
    motor0.cfg.control.speed_pid_cfg.cfg.kp = BOARD_BLDC_SW_FOC_POSITION_LOOP_SPEED_KP;
    motor0.cfg.control.speed_pid_cfg.cfg.ki = BOARD_BLDC_SW_FOC_POSITION_LOOP_SPEED_KI;

    hpm_mcl_enable_dead_area_compensation(&motor0.loop);

    motor0.cfg.control.currentd_pid_cfg.cfg.kp = motor0.cfg.mcl.physical.motor.ls *
                                                (powf(MOTOR0_CURRENT_LOOP_BANDWIDTH * 2 * MCL_PI, 2)) *
                                                motor0.cfg.mcl.physical.time.current_loop_ts * 1.5f;
    motor0.cfg.control.currentd_pid_cfg.cfg.ki = motor0.cfg.mcl.physical.motor.res *
                                                (powf(MOTOR0_CURRENT_LOOP_BANDWIDTH * 2 * MCL_PI, 2)) *
                                                motor0.cfg.mcl.physical.time.current_loop_ts * 1.5f;
    motor0.cfg.control.currentq_pid_cfg.cfg.kp = motor0.cfg.mcl.physical.motor.ls *
                                                (powf(MOTOR0_CURRENT_LOOP_BANDWIDTH * 2 * MCL_PI, 2)) *
                                                motor0.cfg.mcl.physical.time.current_loop_ts * 1.5f;
    motor0.cfg.control.currentq_pid_cfg.cfg.ki = motor0.cfg.mcl.physical.motor.res *
                                                (powf(MOTOR0_CURRENT_LOOP_BANDWIDTH * 2 * MCL_PI, 2)) *
                                                motor0.cfg.mcl.physical.time.current_loop_ts * 1.5f;
}

hpm_mcl_stat_t pwm_duty_set(mcl_drivers_channel_t chn, float duty)
{
    uint32_t pwm_reload;
    uint32_t pwm_cmp_half, pwm_reload_half;
    uint32_t index0, index1;

    pwm_reload = (int32_t)(PWM_RELOAD * 0.98f);
    pwm_cmp_half = (uint32_t)(duty * pwm_reload) >> 1;
    pwm_reload_half =  PWM_RELOAD >> 1;
    switch (chn) {
    case mcl_drivers_chn_a:
            index0 = BOARD_BLDCPWM_CMP_INDEX_0;
            index1 = BOARD_BLDCPWM_CMP_INDEX_1;
        break;
    case mcl_drivers_chn_b:
            index0 = BOARD_BLDCPWM_CMP_INDEX_2;
            index1 = BOARD_BLDCPWM_CMP_INDEX_3;
        break;
    case mcl_drivers_chn_c:
            index0 = BOARD_BLDCPWM_CMP_INDEX_4;
            index1 = BOARD_BLDCPWM_CMP_INDEX_5;
        break;
    default:
        return mcl_fail;
    }
#if defined(HPMSOC_HAS_HPMSDK_PWMV2)
    pwmv2_shadow_register_unlock(MOTOR0_BLDCPWM);
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, (index0 + 1), (pwm_reload_half - pwm_cmp_half), 0, false);
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, (index1 + 1), (pwm_reload_half + pwm_cmp_half), 0, false);
    pwmv2_shadow_register_lock(MOTOR0_BLDCPWM);
#endif
    return mcl_success;
}

/* MCL subtracts its alignment offset and applies the pole-pair multiplier. */
hpm_mcl_stat_t encoder_get_theta(float *theta)
{
    *theta = (float)ENCODER_DIRECTION * feedback.count_q8 * (MCL_2PI / (ENCODER_CPR * 256.0f));
    return mcl_success;
}

hpm_mcl_stat_t encoder_get_abs_theta(float *theta)
{
    *theta = (float)(feedback.position - position_origin) * (MCL_2PI / ENCODER_CPR);
    return mcl_success;
}

hpm_mcl_stat_t adc_value_get(mcl_analog_chn_t chn, int32_t *value)
{
    int32_t sens_value;

    switch (chn) {
    case analog_a_current:
        sens_value = adc_frame[ADCU_INDEX][0] >> 4;
        *value = sens_value - (int32_t)adc_u_midpoint;
        break;
    case analog_b_current:
        sens_value = adc_frame[ADCV_INDEX][0] >> 4;
        *value = sens_value - (int32_t)adc_v_midpoint;
        break;
    default:
        return mcl_fail;
    }

    return mcl_success;
}

static unsigned sample12(unsigned adc, unsigned slot)
{
    return adc_frame[adc][slot] >> 4;
}

/* R82 via U10 pins 5/6/7; sample12() returns 12-bit ADC codes. */
static int ibus_hw_counts(void)
{
    return (int)(IBUS_HW_SIGN * ((float)(adc_bus_active_frame >> 4) - (float)adc_bus_midpoint));
}

/* Period-average DC-link current while running; hardware active-vector sample when idle. */
static int ibus_counts(void)
{
    return running ? ibus_avg_counts : ibus_hw_counts();
}

static unsigned vbus_counts(void)
{
    return sample12(ADCU_INDEX, ADC_VBUS_SLOT);
}

/* Keep all six FD6288 inputs low, even while the PWM time base triggers ADC. */
hpm_mcl_stat_t disable_all_pwm_output(void)
{
    HPM_GPIO0->DO[GPIO_DO_GPIOD].CLEAR = 0x3fU;
    HPM_GPIO0->OE[GPIO_OE_GPIOD].SET = 0x3fU;
    for (unsigned i = 0; i < 6; ++i) {
        HPM_IOC->PAD[IOC_PAD_PD00 + i].FUNC_CTL = IOC_PD00_FUNC_CTL_GPIO_D_00;
    }
    return mcl_success;
}

hpm_mcl_stat_t enable_all_pwm_output(void)
{
    /* MCL calls this at initialization as well as at an explicit start. */
    if (!ADC_DIAGNOSTIC_ONLY && running && !bridge_pending && !fault) {
        init_pwm_pins(MOTOR0_BLDCPWM);
    }
    return mcl_success;
}

#if defined(HPMSOC_HAS_HPMSDK_PWMV2)

/* Place TRG0B halfway between the narrowest and widest high-side pulse, i.e.
 * inside an active switching vector where the DC-link shunt carries current and
 * away from both commutation edges. */
static void set_bus_trigger(float da, float db, float dc)
{
    float half = (float)(PWM_RELOAD * 0.98f) * 0.5f;
    float wmin = MIN(da, MIN(db, dc)) * half;
    float wmax = MAX(da, MAX(db, dc)) * half;
    float delta = (wmin + wmax) * 0.5f - (float)PWM_DEAD_AREA_TICK;
    uint32_t center = (uint32_t)PWM_RELOAD / 2U;
    uint32_t pos = center + (uint32_t)(delta + 0.5f);
    if (pos < 2U) pos = 2U;
    if (pos > (uint32_t)PWM_RELOAD - 2U) pos = (uint32_t)PWM_RELOAD - 2U;
    pwmv2_shadow_register_unlock(MOTOR0_BLDCPWM);
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, PWM_BUS_TRIG_SHADOW, pos, 0, false);
    pwmv2_shadow_register_lock(MOTOR0_BLDCPWM);
}

void pwm_init(void)
{
    pwmv2_cmp_config_t cmp_cfg[2] = {0};
    pwmv2_pair_config_t pwm_cfg = {0};

    cmp_cfg[0].cmp = PWM_RELOAD / 4U;
    cmp_cfg[0].enable_half_cmp = false;
    cmp_cfg[0].enable_hrcmp = false;
    cmp_cfg[0].cmp_source = cmp_value_from_shadow_val;
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(1);
    cmp_cfg[0].update_trigger = pwm_shadow_register_update_on_reload;
    cmp_cfg[1].cmp = 3U * PWM_RELOAD / 4U;
    cmp_cfg[1].enable_half_cmp = false;
    cmp_cfg[1].enable_hrcmp = false;
    cmp_cfg[1].cmp_source = cmp_value_from_shadow_val;
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(2);
    cmp_cfg[1].update_trigger = pwm_shadow_register_update_on_reload;

    pwmv2_get_default_config(&pwm_cfg.pwm[0]);
    pwmv2_get_default_config(&pwm_cfg.pwm[1]);
    pwm_cfg.pwm[0].enable_output = true;
    pwm_cfg.pwm[0].enable_async_fault = false;
    pwm_cfg.pwm[0].enable_sync_fault = false;
    pwm_cfg.pwm[0].invert_output = false;
    pwm_cfg.pwm[0].enable_four_cmp = false;
    pwm_cfg.pwm[0].update_trigger = pwm_reload_update_on_reload;
    pwm_cfg.pwm[0].dead_zone_in_half_cycle = PWM_DEAD_AREA_TICK;
    pwm_cfg.pwm[1].enable_output = true;
    pwm_cfg.pwm[1].enable_async_fault = false;
    pwm_cfg.pwm[1].enable_sync_fault = false;
    pwm_cfg.pwm[1].invert_output = false;
    pwm_cfg.pwm[1].enable_four_cmp = false;
    pwm_cfg.pwm[1].update_trigger = pwm_reload_update_on_reload;
    pwm_cfg.pwm[1].dead_zone_in_half_cycle = PWM_DEAD_AREA_TICK;

    pwmv2_disable_counter(MOTOR0_BLDCPWM, pwm_counter_0);
    pwmv2_reset_counter(MOTOR0_BLDCPWM, pwm_counter_0);

    pwmv2_shadow_register_unlock(MOTOR0_BLDCPWM);
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, PWMV2_SHADOW_INDEX(0), PWM_RELOAD, 0, false);
    /* Trigger ADC at the period boundary (counter = 1) while all three
     * low-side switches conduct (zero vector V000), so the phase shunts see
     * the true phase currents. Keep this in sync with stop/start below. */
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, PWMV2_SHADOW_INDEX(9), 1, 0, false);
    /* Second trigger near the pulse center for active-vector IBUS sampling. */
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, PWM_BUS_TRIG_SHADOW, (uint32_t)PWM_RELOAD / 2U + (uint32_t)PWM_RELOAD / 8U, 0, false);
    /* Neutral 50% duty for all six compare registers before the bridge is connected. */
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, PWMV2_SHADOW_INDEX(1), PWM_RELOAD / 4U, 0, false);
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, PWMV2_SHADOW_INDEX(2), 3U * PWM_RELOAD / 4U, 0, false);
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, PWMV2_SHADOW_INDEX(3), PWM_RELOAD / 4U, 0, false);
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, PWMV2_SHADOW_INDEX(4), 3U * PWM_RELOAD / 4U, 0, false);
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, PWMV2_SHADOW_INDEX(5), PWM_RELOAD / 4U, 0, false);
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, PWMV2_SHADOW_INDEX(6), 3U * PWM_RELOAD / 4U, 0, false);
    pwmv2_shadow_register_lock(MOTOR0_BLDCPWM);

    pwmv2_setup_waveform_in_pair(MOTOR0_BLDCPWM, pwm_channel_0, &pwm_cfg, PWMV2_CMP_INDEX(0), &cmp_cfg[0], 2);
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(3);
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(4);
    pwmv2_setup_waveform_in_pair(MOTOR0_BLDCPWM, pwm_channel_2, &pwm_cfg, PWMV2_CMP_INDEX(4), &cmp_cfg[0], 2);
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(5);
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(6);
    pwmv2_setup_waveform_in_pair(MOTOR0_BLDCPWM, pwm_channel_4, &pwm_cfg, PWMV2_CMP_INDEX(8), &cmp_cfg[0], 2);

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR0_BLDCPWM, pwm_counter_0, PWMV2_SHADOW_INDEX(0));
    pwmv2_counter_burst_disable(MOTOR0_BLDCPWM, pwm_counter_0);
    pwmv2_set_reload_update_time(MOTOR0_BLDCPWM, pwm_counter_0, pwm_reload_update_on_reload);

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR0_BLDCPWM, pwm_counter_1, PWMV2_SHADOW_INDEX(0));
    pwmv2_counter_burst_disable(MOTOR0_BLDCPWM, pwm_counter_1);
    pwmv2_set_reload_update_time(MOTOR0_BLDCPWM, pwm_counter_1, pwm_reload_update_on_reload);

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR0_BLDCPWM, pwm_counter_2, PWMV2_SHADOW_INDEX(0));
    pwmv2_counter_burst_disable(MOTOR0_BLDCPWM, pwm_counter_2);
    pwmv2_set_reload_update_time(MOTOR0_BLDCPWM, pwm_counter_2, pwm_reload_update_on_reload);

    pwmv2_select_cmp_source(MOTOR0_BLDCPWM, BOARD_BLDCPWM_CMP_TRIG_CMP, cmp_value_from_shadow_val, PWMV2_SHADOW_INDEX(9));
    pwmv2_select_cmp_source(MOTOR0_BLDCPWM, PWM_BUS_TRIG_CMP, cmp_value_from_shadow_val, PWM_BUS_TRIG_SHADOW);
    if (status_success != pwmv2_set_trigout_cmp_index(MOTOR0_BLDCPWM, BOARD_BLDC_PWM_TRIG_OUT_CHN, BOARD_BLDCPWM_CMP_TRIG_CMP) ||
        status_success != pwmv2_set_trigout_cmp_index(MOTOR0_BLDCPWM, PWM_BUS_TRGO_CHN, PWM_BUS_TRIG_CMP)) {
        fault = fault_adc;
        return;
    }
    pwmv2_cmp_select_counter(MOTOR0_BLDCPWM, BOARD_BLDCPWM_CMP_TRIG_CMP, pwm_counter_0);
    pwmv2_cmp_select_counter(MOTOR0_BLDCPWM, PWM_BUS_TRIG_CMP, pwm_counter_0);
    pwmv2_issue_shadow_register_lock_event(MOTOR0_BLDCPWM);

    /* start counter0,counter1,counter2 */
    pwmv2_enable_multi_counter_sync(MOTOR0_BLDCPWM, 0x07);
    pwmv2_start_pwm_output_sync(MOTOR0_BLDCPWM, 0x07);
}
#endif

SDK_DECLARE_EXT_ISR_M(BOARD_BLDC_TMR_IRQ, isr_gptmr)
void isr_gptmr(void)
{
    if (gptmr_check_status(BOARD_BLDC_TMR_1MS, GPTMR_CH_CMP_IRQ_MASK(BOARD_BLDC_TMR_CH, BOARD_BLDC_TMR_CMP))) {
        gptmr_clear_status(BOARD_BLDC_TMR_1MS, GPTMR_CH_CMP_IRQ_MASK(BOARD_BLDC_TMR_CH, BOARD_BLDC_TMR_CMP));
        check_watchdog();
        hpm_mcl_detect_loop(&motor0.detect);
    }
}

static void timer_init(void)
{
    gptmr_channel_config_t config;

    clock_add_to_group(BOARD_BLDC_TMR_CLOCK, 0);
    gptmr_channel_get_default_config(BOARD_BLDC_TMR_1MS, &config);
    config.debug_mode = 0;
    config.reload = clock_get_frequency(BOARD_BLDC_TMR_CLOCK) / 1000U;
    config.cmp[0] = config.reload - 1U;
    config.cmp[1] = config.reload;
    gptmr_enable_irq(BOARD_BLDC_TMR_1MS, GPTMR_CH_CMP_IRQ_MASK(BOARD_BLDC_TMR_CH, BOARD_BLDC_TMR_CMP));
    gptmr_channel_config(BOARD_BLDC_TMR_1MS, BOARD_BLDC_TMR_CH, &config, true);
    intc_m_enable_irq_with_priority(BOARD_BLDC_TMR_IRQ, 1);
}

void init_trigger_mux(TRGM_Type * ptr)
{
    trgm_output_t trgm_output_cfg;

    trgm_output_cfg.invert = false;
    trgm_output_cfg.type   = trgm_output_same_as_input;
    trgm_output_cfg.input  = BOARD_BLDC_PWM_TRG_ADC;
    trgm_output_config(ptr, BOARD_BLDC_TRG_ADC, &trgm_output_cfg);
    /* Second trigger: PWM0_TRGO_1 -> ADCX_PTRGI0B for active-vector IBUS. */
    trgm_output_cfg.input  = HPM_TRGM0_INPUT_SRC_PWM0_TRGO_1;
    trgm_output_config(ptr, HPM_TRGM0_OUTPUT_SRC_ADCX_PTRGI0B, &trgm_output_cfg);
}

SDK_DECLARE_EXT_ISR_M(BOARD_BLDC_ADC_IRQn, isr_adc)
void isr_adc(void)
{
    static uint32_t previous_time;
    static bool have_time;
    uint32_t now = (uint32_t)mchtmr_get_count(HPM_MCHTMR);
    adc_trigger_counter = (unsigned)(pwmv2_get_counter_value(MOTOR0_BLDCPWM, pwm_counter_0) >> 8);
    adc_v2_handle_t adc_u = HPM_ADC_V2_HANDLE(BOARD_BLDC_ADC_U_BASE);
    adc_v2_handle_t adc_v = HPM_ADC_V2_HANDLE(BOARD_BLDC_ADC_V_BASE);
    uint32_t status = hpm_adc_v2_get_status_flags(adc_u);
    if (status & HPM_ADC_V2_EVENT_TRIG_COMPLETE) {
        hpm_adc_v2_clear_status_flags(adc_u, status);
        uint32_t other = hpm_adc_v2_get_status_flags(adc_v);
        hpm_adc_v2_clear_status_flags(adc_v, other);
        bool complete = (other & HPM_ADC_V2_EVENT_TRIG_COMPLETE) != 0;
        bool conflict = ((status | other) & ~HPM_ADC_V2_EVENT_TRIG_COMPLETE) != 0;
        uint32_t dt = now - previous_time;
        uint32_t period = ticks_per_ms / (PWM_FREQUENCY / 1000U);
        bool gap = have_time && (dt < period/2U || dt > 3U*period/2U);
        previous_time = now;
        have_time = true;
        uint16_t frame[2][3];
        bool tagged = true;
        for (unsigned bank = 0; bank < 2; ++bank) {
            for (unsigned j = 0; j < 3; ++j) {
                union { uint32_t raw; adc16_pmt_dma_data_t pmt; } word;
                unsigned slot = BOARD_BLDC_ADC_TRG * 4U + j;
                word.raw = adc_buff[bank][slot];
                /* Clear the consumed word as in adc16 preemption mode.
                 * Even a completely stationary signal must be rewritten. */
                adc_buff[bank][slot] = 0;
                if (!word.pmt.cycle_bit || word.pmt.seq_num != j ||
                    word.pmt.trig_ch != BOARD_BLDC_ADC_TRG ||
                    word.pmt.adc_ch != adc_channels[bank][j]) tagged = false;
                frame[bank][j] = word.pmt.result;
            }
        }
        union { uint32_t raw; adc16_pmt_dma_data_t pmt; } bus_word;
        bus_word.raw = adc_buff[ADCV_INDEX][ADC_BUS_TRG_SLOT];
        adc_buff[ADCV_INDEX][ADC_BUS_TRG_SLOT] = 0;
        bool bus_ok = bus_word.pmt.cycle_bit && bus_word.pmt.seq_num == 0U &&
                      bus_word.pmt.trig_ch == ADC_BUS_TRG &&
                      bus_word.pmt.adc_ch == BOARD_BLDC_ADC_CH_IBUS;
        if (bus_ok) {
            adc_bus_active_frame = bus_word.pmt.result;
            ++bus_tag_ok;
        } else {
            ++bus_tag_err;
        }
        __asm volatile ("fence rw,rw" ::: "memory");
        if (!complete || conflict || !tagged || gap) {
            ++incomplete_pairs;
            adc_late += !complete;
            adc_tags += !tagged;
            adc_conflicts += conflict;
            adc_gaps += gap;
            quiet_ticks = consecutive_ok = 0;
            return;
        }
        for (unsigned bank = 0; bank < 2; ++bank)
            for (unsigned j = 0; j < 3; ++j) adc_frame[bank][j] = frame[bank][j];

#if ADC_DIAGNOSTIC_ONLY
        int32_t u0, v0, u1, v1;
        adc_value_get(analog_a_current, &u0);
        adc_value_get(analog_b_current, &v0);
#endif
        control_tick();
#if ADC_DIAGNOSTIC_ONLY
        adc_value_get(analog_a_current, &u1);
        adc_value_get(analog_b_current, &v1);
        if (adc_ticks > PWM_FREQUENCY / 2) {
            pair_count++;
            changed_u += u0 != u1;
            changed_v += v0 != v1;
            min_u = MIN(min_u, u1);
            max_u = MAX(max_u, u1);
            min_v = MIN(min_v, v1);
            max_v = MAX(max_v, v1);
        }
#endif
    }
}

static bool init_trigger_cfg(uint8_t trig_ch, bool inten)
{
    adc_v2_preempt_config_t pmt_cfg = {0};
    adc_v2_handle_t adc_handle;

    pmt_cfg.trig_ch = trig_ch;
    /* Matched queues, both phase channels first. Interrupt only at the end. */
    pmt_cfg.trig_len = 3U;
    pmt_cfg.inten[2] = inten;
    memcpy(pmt_cfg.adc_ch, adc_channels[ADCV_INDEX], 3);
    adc_handle = HPM_ADC_V2_HANDLE(BOARD_BLDC_ADC_V_BASE);
    if (hpm_adc_v2_set_preempt_config(adc_handle, &pmt_cfg) != status_success) return false;
    memcpy(pmt_cfg.adc_ch, adc_channels[ADCU_INDEX], 3);
    adc_handle = HPM_ADC_V2_HANDLE(BOARD_BLDC_ADC_U_BASE);
    return hpm_adc_v2_set_preempt_config(adc_handle, &pmt_cfg) == status_success;
}

/* Dedicated single-channel queue on ADC1 for the active-vector IBUS sample. */
static bool init_bus_trigger_cfg(void)
{
    adc_v2_preempt_config_t pmt_cfg = {0};
    pmt_cfg.trig_ch = ADC_BUS_TRG;
    pmt_cfg.trig_len = 1U;
    pmt_cfg.inten[0] = false;
    pmt_cfg.adc_ch[0] = BOARD_BLDC_ADC_CH_IBUS;
    return hpm_adc_v2_set_preempt_config(HPM_ADC_V2_HANDLE(BOARD_BLDC_ADC_V_BASE), &pmt_cfg) == status_success;
}

hpm_mcl_stat_t adc_init(void)
{
    adc_v2_config_t cfg;
    adc_v2_channel_config_t ch_cfg;
    adc_v2_handle_t adc_u = HPM_ADC_V2_HANDLE(BOARD_BLDC_ADC_U_BASE);
    adc_v2_handle_t adc_v = HPM_ADC_V2_HANDLE(BOARD_BLDC_ADC_V_BASE);

    hpm_adc_v2_get_default_config(adc_u, &cfg);
    board_init_adc_clock(BOARD_BLDC_ADC_U_BASE, true);
    board_init_adc_clock(BOARD_BLDC_ADC_V_BASE, true);
    cfg.resolution_bits = BOARD_BLDC_ADC_RES_BITS;
    cfg.conv_mode = adc_v2_conv_mode_preemption;
    cfg.signal_mode = adc_v2_signal_mode_single_ended;
    cfg.clock_div = BOARD_BLDC_ADC_CLOCK_DIV;
    cfg.sel_sync_ahb = false;
    if (hpm_adc_v2_init(adc_u, &cfg) != status_success) {
        return mcl_fail;
    }
    if (hpm_adc_v2_init(adc_v, &cfg) != status_success) {
        return mcl_fail;
    }

    hpm_adc_v2_get_channel_default_config(adc_u, &ch_cfg);
    ch_cfg.signal_mode = adc_v2_signal_mode_single_ended;
    ch_cfg.sample_cycle = BOARD_BLDC_ADC_CHANNEL_SAMPLE_CYCLE;
    ch_cfg.ch = BOARD_BLDC_ADC_CH_U;
    if (hpm_adc_v2_init_channel(adc_u, &ch_cfg) != status_success) {
        return mcl_fail;
    }
    ch_cfg.ch = BOARD_BLDC_ADC_CH_V;
    if (hpm_adc_v2_init_channel(adc_v, &ch_cfg) != status_success) {
        return mcl_fail;
    }
    ch_cfg.ch = BOARD_BLDC_ADC_CH_IBUS;
    if (hpm_adc_v2_init_channel(adc_v, &ch_cfg) != status_success) {
        return mcl_fail;
    }
    ch_cfg.ch = BOARD_BLDC_ADC_CH_NTC;
    if (hpm_adc_v2_init_channel(adc_v, &ch_cfg) != status_success) return mcl_fail;
    ch_cfg.ch = BOARD_BLDC_ADC_CH_W;
    if (hpm_adc_v2_init_channel(adc_u, &ch_cfg) != status_success) return mcl_fail;
    ch_cfg.ch = BOARD_BLDC_ADC_CH_VBUS;
    if (hpm_adc_v2_init_channel(adc_u, &ch_cfg) != status_success) {
        return mcl_fail;
    }

    init_trigger_mux(BOARD_BLDCPWM_TRGM);
    if (!init_trigger_cfg(BOARD_BLDC_ADC_TRG, true) || !init_bus_trigger_cfg() ||
        hpm_adc_v2_enable_pmt_queue(adc_u, BOARD_BLDC_ADC_TRG) != status_success ||
        hpm_adc_v2_enable_pmt_queue(adc_v, BOARD_BLDC_ADC_TRG) != status_success ||
        hpm_adc_v2_enable_pmt_queue(adc_v, ADC_BUS_TRG) != status_success) {
        return mcl_fail;
    }
    hpm_adc_v2_init_pmt_dma(adc_u, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCU_INDEX]));
    hpm_adc_v2_init_pmt_dma(adc_v, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCV_INDEX]));

    return mcl_success;
}

void adc_isr_enable(void)
{
    adc_v2_handle_t adc_u = HPM_ADC_V2_HANDLE(BOARD_BLDC_ADC_U_BASE);

    /* Drop any conversion pending from PWM setup before starting the 50 us pipeline. */
    board_delay_us(100);
    hpm_adc_v2_clear_status_flags(HPM_ADC_V2_HANDLE(BOARD_BLDC_ADC_V_BASE), HPM_ADC_V2_EVENT_TRIG_COMPLETE);
    hpm_adc_v2_clear_status_flags(adc_u, HPM_ADC_V2_EVENT_TRIG_COMPLETE);
    hpm_adc_v2_enable_interrupts(adc_u, HPM_ADC_V2_EVENT_TRIG_COMPLETE);
    intc_m_enable_irq_with_priority(BOARD_BLDC_ADC_IRQn, 2);
}

void motor_angle_align(void)
{
    mcl_motor_alignment_cfg_t alignment_cfg;

    /* Select three-stage alignment algorithm */
    alignment_cfg.algorithm = mcl_alignment_algorithm_three_stage;

    /* Low-current alignment for the optional closed-loop build only. */
    alignment_cfg.config.three_stage.stage1.d_current = 0.6f;    /* High current for stage 1 */
    alignment_cfg.config.three_stage.stage1.q_current = 0.05f;    /* Q-axis disturbance for stage 1 */
    alignment_cfg.config.three_stage.stage1.delay_ms = 500;      /* Stage 1 delay time */

    alignment_cfg.config.three_stage.stage2.d_current = 0.4f;    /* Moderate current for stage 2 */
    alignment_cfg.config.three_stage.stage2.delay_ms = 800;      /* Stage 2 delay time */

    alignment_cfg.config.three_stage.stage3.d_current = 0.3f;    /* Low current for stage 3 */
    alignment_cfg.config.three_stage.stage3.delay_ms = 400;      /* Stage 3 delay time */

    alignment_cfg.config.three_stage.final_delay_ms = 100;       /* Final delay */

    if (hpm_mcl_motor_angle_alignment(&motor0.loop, &alignment_cfg) != mcl_success) {
        stop_motor(fault_mcl);
    }
}

/* Collect every complete PWM frame, not a 1 kHz foreground subsample.
 * Only the startup sequence can change the zero offsets. Never learn a load. */
static bool motor_adc_midpoint(void)
{
    uint64_t begin = mchtmr_get_count(HPM_MCHTMR);
    uint64_t end = begin + (uint64_t)ticks_per_ms * 550U;
    while (adc_ticks < ADC_BOOT_FRAMES && mchtmr_get_count(HPM_MCHTMR) < end) {}
    uint32_t irq = disable_global_irq(CSR_MSTATUS_MIE_MASK);
    adc_zero_done = true;
    bool ok = adc_zero_count == ADC_ZERO_FRAMES && !running && !fault &&
              mchtmr_get_count(HPM_MCHTMR) - begin >= (uint64_t)ticks_per_ms * 450U;
#if !USE_SDK_LOOP
    ok = ok && still_ms >= 200U;
#endif
    if (ok) {
        adc_u_midpoint = (adc_zero_sum[0] + ADC_ZERO_FRAMES/2U) / ADC_ZERO_FRAMES;
        adc_v_midpoint = (adc_zero_sum[1] + ADC_ZERO_FRAMES/2U) / ADC_ZERO_FRAMES;
        adc_w_midpoint = (adc_zero_sum[2] + ADC_ZERO_FRAMES/2U) / ADC_ZERO_FRAMES;
        adc_bus_midpoint = (adc_zero_sum[3] + ADC_ZERO_FRAMES/2U) / ADC_ZERO_FRAMES;
    }
    restore_global_irq(irq);
    return ok;
}

void mcl_user_delay_us(uint64_t tick)
{
#if USE_SDK_LOOP
    /* MCL runs its alignment delays in foreground. Do not mask a stop command. */
    while (running && tick) {
        uint32_t step = tick > 250U ? 250U : (uint32_t)tick;
        board_delay_us(step);
        tick -= step;
        int ch;
        while ((ch = console_read_char()) >= 0) {
            if (ch == '!' || ch == 's') {
                stop_motor(fault_none);
                return;
            }
        }
    }
#else
    board_delay_us(tick);
#endif
}

/* Timer 2 supervises the ADC tick independently of the foreground and SPI. */
static void check_watchdog(void)
{
    static uint32_t last_adc;
    if (running) {
        if (last_adc == adc_ticks) {
            fault_sub = 41;
            stop_motor(fault_adc);
        } else if (mchtmr_get_count(HPM_MCHTMR) >= deadline) {
            stop_motor(fault_deadline);
        }
    }
    last_adc = adc_ticks;
}

#if !USE_SDK_LOOP
#include "servo.h"
#endif

static volatile unsigned bad_frames;

static void control_tick(void)
{
    if (!adc_zero_done && !running) {
#if !USE_SDK_LOOP
        if (adc_ticks < ADC_ZERO_FRAMES) record_adc_window(15);
#endif
        if (adc_ticks >= ADC_SETTLE_FRAMES && adc_ticks < ADC_BOOT_FRAMES) {
            adc_zero_sum[0] += sample12(ADCU_INDEX, 0);
            adc_zero_sum[1] += sample12(ADCV_INDEX, 0);
            adc_zero_sum[2] += sample12(ADCU_INDEX, ADC_W_SLOT);
            adc_zero_sum[3] += sample12(ADCV_INDEX, ADC_IBUS_SLOT);
            ++adc_zero_count;
#if !USE_SDK_LOOP
            record_adc_window(16);
#endif
        }
    }
    ++adc_ticks;
    bool fresh = mt6816_next();
    if (!fresh) {
        consecutive_ok = 0;
        if (++bad_frames >= 3 || feedback.status != mt_parity) {
            stop_motor(fault_sensor);
            return;
        }
    } else {
        if (consecutive_ok < PWM_FREQUENCY) {
            ++consecutive_ok;
        }
        /* A rejected parity word must not create a double-speed impulse. */
        uint32_t elapsed = (bad_frames + 1U) * (motor0.cfg.mcl.physical.time.mcu_clock_tick / PWM_FREQUENCY);
        bad_frames = 0;
        if (hpm_mcl_encoder_process(&motor0.encoder, elapsed) != mcl_success) {
            stop_motor(fault_sensor);
            return;
        }
    }
#if !USE_SDK_LOOP
    if (adc_ticks % 20U == 0) {
        static int64_t prev;
        int64_t travel = feedback.position - prev;
        prev = feedback.position;
        if (running || !fresh || travel > 2 || travel < -2) {
            still_ms = 0;
        } else if (still_ms < 1000U) {
            still_ms++;
        }
    }
#endif
    int32_t u, v;
    adc_value_get(analog_a_current, &u);
    adc_value_get(analog_b_current, &v);
    int w = (int)sample12(ADCU_INDEX, ADC_W_SLOT) - (int)adc_w_midpoint;
    last_w = w;
    last_bus = ibus_counts();
    unsigned peak = MAX(MAX(abs(u), abs(v)), MAX(abs(w), abs(u + v)));

#if ADC_DIAGNOSTIC_ONLY
    if (adc_ticks > PWM_FREQUENCY / 2) {
        unsigned phase = pwmv2_get_counter_value(MOTOR0_BLDCPWM, pwm_counter_0) >> 8;
        phase_min = MIN(phase_min, phase);
        phase_max = MAX(phase_max, phase);
    }
#endif
    if (!running) {
        /* Require both ADC paths to settle before reconnecting the bridge. */
        if (quiet_ticks >= PWM_FREQUENCY / 2U && adc_windows[14].n < 2000U && fresh && peak <= 80U)
            record_adc_window(14);
        idle_u = u;
        idle_v = v;
        if (adc_u_midpoint && adc_v_midpoint && peak > idle_max) idle_max = peak;
        if (peak > 80 || !fresh) {
            quiet_ticks = 0;
        } else {
            /* Decay the noise floor so one past spike cannot block every future start. */
            if (idle_max > peak) {
                idle_max--;
            }
            if (quiet_ticks < PWM_FREQUENCY) {
                ++quiet_ticks;
            }
        }
        return;
    }
    if (bridge_pending) {
        /* The PWM outputs are initialized to a 50% neutral vector, so the bridge
         * can be connected as soon as fresh ADC/encoder frames are quiet. */
        if (!fresh || peak > 80U || ++start_attempts > 20U) {
            fault_sub = !fresh ? 21 : (peak > 80U ? 22 : 23);
            stop_motor(fault_adc);
            return;
        }
        bridge_pending = false;
        if (speed_mode) speed_reset(&speed_loop, feedback.position);
        if (position_mode != position_off) {
            int delta = position_zero_count < 0 ? 0 : mt6816_delta(feedback.count, position_zero_count);
            float start = (float)delta * (360.0f / ENCODER_CPR);
            if (fabsf(start) > position_extent_deg) {
                stop_motor(fault_none);
                return;
            }
            position_loop = (position_loop_t){
                .origin = feedback.position - delta, .start_deg = start, .extent_deg = position_extent_deg,
                .phase_zero = mt6816_delta(feedback.count, POSITION_PHASE_ZERO) - delta
            };
        }
        enable_all_pwm_output();
        return;
    }
    quiet_ticks = 0;
    if (peak > peak_adc) {
        peak_adc = peak;
    }
    // if (peak >= ADC_TRIP_COUNTS) {
    //     trip_u = u;
    //     trip_v = v;
    //     trip_tick = run_ticks;
    //     stop_motor(fault_current);
    //     return;
    // }
    ++run_ticks;
#if !USE_SDK_LOOP
    if (align_mode) {
        ++align_ticks;
        int cnt = (int)feedback.count;
        if (align_kick_ticks) {
            --align_kick_ticks;
            if (!align_kick_ticks) current_iq_ref = 0.0f;
        }
        if (abs(cnt - align_ref_count) <= 4) {
            ++align_still_ticks;
        } else {
            align_ref_count = cnt;
            align_still_ticks = 0;
        }
        if (align_ticks == PWM_FREQUENCY / 5U &&
            align_still_ticks < PWM_FREQUENCY / 20U && align_kicks < 3U) {
            /* Break a possible anti-aligned (180 deg) equilibrium. */
            current_iq_ref = 0.08f;
            align_kick_ticks = PWM_FREQUENCY / 10U;
            ++align_kicks;
        }
        if (align_ticks >= PWM_FREQUENCY / 2U &&
            align_still_ticks >= PWM_FREQUENCY / 5U) {
            finish_align(align_ref_count);
            stop_motor(fault_none);
            return;
        }
    } else if (speed_mode && run_ticks % SPEED_DIVIDER == 0U) {
        if (position_mode != position_off) {
            speed_ref_rpm = position_update(&position_loop, feedback.position,
                                            position_mode, position_target_deg, speed_loop.rpm);
            if (position_mode == position_swing) {
                /* Abort this profile on excessive travel or tracking loss. */
                if (fabsf(position_loop.actual_deg) > position_loop.extent_deg + 2.0f ||
                    fabsf(position_loop.ref_deg - position_loop.actual_deg) > 12.0f) {
                    stop_motor(fault_stall);
                    return;
                }
                if (position_loop.ms >= POSITION_END_MS) {
                    stop_motor(fault_none);
                    return;
                }
            }
        }
        float iq = speed_update(&speed_loop, speed_ref_rpm, feedback.position, run_ticks - bad_frames);
        current_iq_ref = position_mode == position_swing ?
            position_iq_command(iq, position_loop.iq_ff) : iq;
    }
#endif
    servo_tick(u, v);
}

static void start_motor(void)
{
    uint32_t irq = disable_global_irq(CSR_MSTATUS_MIE_MASK);
    if (running || fault || consecutive_ok < PWM_FREQUENCY / 20U) {
        restore_global_irq(irq);
        return;
    }
    if (quiet_ticks < PWM_FREQUENCY / 20U) {
        fault_sub = 11;
        restore_global_irq(irq);
        stop_motor(fault_adc);
        return;
    }
    run_ticks = 0;
    peak_adc = 0;
    /* Current loop runs until 'stop', a fault, or the 10-minute safety deadline. */
    deadline = mchtmr_get_count(HPM_MCHTMR) + (uint64_t)ticks_per_ms * 600000ULL;
    start_attempts = 0;
    pwmv2_shadow_register_unlock(MOTOR0_BLDCPWM);
    pwmv2_set_shadow_val(MOTOR0_BLDCPWM, PWMV2_SHADOW_INDEX(9), 1, 0, false);
    pwmv2_shadow_register_lock(MOTOR0_BLDCPWM);
    pwmv2_issue_shadow_register_lock_event(MOTOR0_BLDCPWM);
    bridge_pending = true;
    running = true;
    restore_global_irq(irq);
}

static void manual_stop(void)
{
    stop_motor(fault_none);
}

static void report(void)
{
    char line[CONSOLE_LINE_SIZE];
    uint32_t irq = disable_global_irq(CSR_MSTATUS_MIE_MASK);
    mt_feedback_t enc = feedback;
    uint32_t tick = adc_ticks;
    unsigned state = running;
    bool speed_active = speed_mode;
    bool position_active = position_mode != position_off;
    uint32_t ms = bridge_pending ? 0U : position_loop.ms;
    float ref_deg = position_loop.ref_deg, actual_deg = position_loop.actual_deg;
    float target_rpm = speed_ref_rpm, rpm = speed_loop.rpm;
    unsigned reason = fault;
    unsigned peak = peak_adc;
    int t[8];
    for (unsigned i = 0; i < 8; ++i) t[i] = trace[i];
    int avg_ma = iavg_ma;
    int ibus_ma = (int)((float)ibus_counts() * (1000.0f / CURRENT_COUNTS_PER_AMP));
    int ibus_hw_ma = (int)((float)ibus_hw_counts() * (1000.0f / CURRENT_COUNTS_PER_AMP));
    restore_global_irq(irq);
    if (position_active) {
        if (ms == 0U) return;
        int n = snprintf(line, sizeof(line),
            "RUN ms=%u ref_deg=%.3f deg=%.3f rpm_ref=%.2f rpm=%.2f iq_ref=%d iq=%d peak=%u err=%u mt=%u fault=%u\r\n",
            (unsigned)ms, ref_deg, actual_deg, target_rpm, rpm, t[2], t[3],
            peak, (unsigned)enc.errors, (unsigned)enc.status, reason);
        if (n > 0 && n < (int)sizeof(line)) console_send(line, (unsigned)n);
        return;
    }
    if (speed_active) {
        /* Keep the speed-mode report within the console DMA line limit. */
        int n = snprintf(line, sizeof(line),
            "RUN tick=%u rpm_ref=%.2f rpm=%.2f pos=%ld id_ref=%d id=%d iq_ref=%d iq=%d peak=%u err=%u mt=%u fault=%u\r\n",
            (unsigned)tick, target_rpm, rpm, (long)enc.position, t[0], t[1], t[2], t[3],
            peak, (unsigned)enc.errors, (unsigned)enc.status, reason);
        if (n > 0 && n < (int)sizeof(line)) console_send(line, (unsigned)n);
        return;
    }
    unsigned centideg = (enc.count * 36000U + ENCODER_CPR / 2) / ENCODER_CPR;
    if (reason == fault_current) {
        int n = snprintf(line, sizeof(line),
            "OFF fault=3 peak=%u u=%d v=%d w=%d tick=%u mid=%u/%u err=%u mt=%u\r\n",
            peak, trip_u, trip_v, -trip_u - trip_v, (unsigned)trip_tick,
            (unsigned)adc_u_midpoint, (unsigned)adc_v_midpoint, (unsigned)enc.errors, enc.status);
        if (n > 0) console_send(line, (unsigned)n);
        return;
    }
    int n = snprintf(line, sizeof(line),
        "%s tick=%u raw=%04X cnt=%u deg=%u.%02u pos=%ld id_ref=%d id=%d iq_ref=%d iq=%d md=%d mq=%d ia=%d ib=%d iavg=%d peak=%u ibus=%d ibushw=%d vb_mv=%u err=%u mt=%u fault=%u\r\n",
        state ? "RUN" : "OFF", (unsigned)tick, (unsigned)enc.raw, (unsigned)enc.count,
        centideg / 100, centideg % 100, (long)enc.position,
        t[0], t[1], t[2], t[3], t[4], t[5], t[6], t[7], avg_ma,
        peak, ibus_ma, ibus_hw_ma, vbus_counts() * 52800U / 4095U,
        (unsigned)enc.errors, (unsigned)enc.status, reason);
    if (n > 0) console_send(line, (unsigned)n);
}

static void handle_command(const char *cmd)
{
    if (ADC_DIAGNOSTIC_ONLY) {
        return;
    }
    if (!strcmp(cmd, "stop")) {
        manual_stop();
    } else if (!strcmp(cmd, "ping")) {
        console_send("PONG\r\n", 6);
    } else if (!strcmp(cmd, "clear") && !running) {
        uint32_t irq = disable_global_irq(CSR_MSTATUS_MIE_MASK);
        fault = fault_none;
        idle_max = 0;
        quiet_ticks = 0;
        peak_adc = 0;
        trip_u = trip_v = 0;
        trip_tick = 0;
        consecutive_ok = 0;
        bad_frames = 0;
        restore_global_irq(irq);
        console_send("CLEAR\r\n", 7);
    } else if (!strncmp(cmd, "adcstat ", 8) && !running) {
        char *end;
        unsigned long index = strtoul(cmd + 8, &end, 10);
        if (end == cmd + 8 || *end || index >= sizeof(adc_windows) / sizeof(adc_windows[0])) return;
        uint32_t irq = disable_global_irq(CSR_MSTATUS_MIE_MASK);
        adc_window_t win = adc_windows[index];
        restore_global_irq(irq);
        if (!win.n) return;
        unsigned mean[4], sd[4];
        for (unsigned i = 0; i < 4; ++i) {
            uint64_t num = win.ss[i] * win.n - (uint64_t)win.sum[i] * win.sum[i];
            mean[i] = (unsigned)(((uint64_t)win.sum[i] * 100U + win.n / 2U) / win.n);
            sd[i] = (unsigned)(100.0f * sqrtf((float)num) / win.n + 0.5f);
        }
        char msg[CONSOLE_LINE_SIZE];
        int n = snprintf(msg, sizeof(msg),
            "STAT row=%lu n=%u mean16x100=%u/%u/%u/%u sd16x100=%u/%u/%u/%u\r\n",
            index, win.n, mean[0], mean[1], mean[2], mean[3], sd[0], sd[1], sd[2], sd[3]);
        if (n > 0 && n < (int)sizeof(msg)) console_send(msg, (unsigned)n);
    } else if (!strcmp(cmd, "adcraw") && !running) {
        char msg[CONSOLE_LINE_SIZE];
        uint32_t irq = disable_global_irq(CSR_MSTATUS_MIE_MASK);
        unsigned u = adc_frame[0][0], w = adc_frame[0][1], vb = adc_frame[0][2];
        unsigned v = adc_frame[1][0], bus = adc_frame[1][1], ntc = adc_frame[1][2];
        unsigned ok = adc_ticks, late = adc_late, tag = adc_tags;
        unsigned conflict = adc_conflicts, gap = adc_gaps;
        unsigned bok = bus_tag_ok, berr = bus_tag_err;
        unsigned btrig = MOTOR0_BLDCPWM->SHADOW_VAL[PWM_BUS_TRIG_SHADOW] >> 8;
        restore_global_irq(irq);
        int n = snprintf(msg, sizeof(msg),
            "RAW16 u=%u v=%u w=%u bus=%u vb=%u ntc=%u ok=%u late=%u tag=%u conflict=%u gap=%u bok=%u berr=%u btrig=%u sub=%d\r\n",
            u, v, w, bus, vb, ntc, ok, late, tag, conflict, gap, bok, berr, btrig, fault_sub);
        if (n > 0 && n < (int)sizeof(msg)) console_send(msg, (unsigned)n);
    } else if (!strcmp(cmd, "idle") && !running) {
        char line[CONSOLE_LINE_SIZE];
        int n = snprintf(line, sizeof(line),
             "ADC u=%d v=%d w=%d bus=%d mid=%u/%u/%u/%u ntc=%u vb_mv=%u miss=%u ctr=%u quiet=%u still=%u\r\n",
             idle_u, idle_v, last_w, last_bus, (unsigned)adc_u_midpoint, (unsigned)adc_v_midpoint,
             adc_w_midpoint, adc_bus_midpoint, sample12(ADCV_INDEX, ADC_NTC_SLOT),
             vbus_counts()*52800U/4095U, incomplete_pairs, adc_trigger_counter, (unsigned)quiet_ticks, still_ms);
        if (n > 0 && n < (int)sizeof(line)) console_send(line, (unsigned)n);
    } else if (!strcmp(cmd, "offset") && !running) {
        char line[128];
        float off = electrical_offset_rad * (180.0f / MCL_PI);
        int n = snprintf(line, sizeof(line),
                         "OFFSET deg=%ld.%02ld poles=%u cpa=%u trip=%u\r\n",
                         (long)off, (long)(fabsf(off) * 100.0f) % 100,
                         (unsigned)MOTOR_POLE_PAIRS, (unsigned)(CURRENT_COUNTS_PER_AMP + 0.5f),
                         ADC_TRIP_COUNTS);
        if (n > 0 && n < (int)sizeof(line)) console_send(line, (unsigned)n);
    } else if (!strncmp(cmd, "setoff ", 7) && !running) {
        float deg = strtof(cmd + 7, NULL);
        if (isfinite(deg) && fabsf(deg) <= 720.0f) {
            electrical_offset_rad = deg * MCL_PI / 180.0f;
            char line[64];
            int n = snprintf(line, sizeof(line), "SETOFF deg=%.2f\r\n", deg);
            if (n > 0 && n < (int)sizeof(line)) console_send(line, (unsigned)n);
        }
    } else if (!strcmp(cmd, "align") && !running && !fault &&
               still_ms >= 100U && quiet_ticks >= PWM_FREQUENCY / 20U) {
        align_mode = 1;
        align_ticks = 0;
        align_still_ticks = 0;
        align_kick_ticks = 0;
        align_kicks = 0;
        align_ref_count = (int)feedback.count;
        current_id_ref = 1.0f;
        current_iq_ref = 0.0f;
        start_motor();
        static const char msg[] = "ALIGN start id=1.0 iq=0 theta=0\r\n";
        console_send(msg, sizeof(msg) - 1);
    } else if (!strncmp(cmd, "pos ", 4) || !strcmp(cmd, "swing10") || !strncmp(cmd, "swing10 ", 8) ||
               !strncmp(cmd, "swing90 ", 8)) {
        bool swing = cmd[0] == 's';
        int zero_count = -1;
        float target = 0.0f;
        if (swing && cmd[7] == ' ') {
            /* Reuse the same physical center after a stop or a firmware reset. */
            char *end;
            long count = strtol(cmd + 8, &end, 10);
            if (end == cmd + 8 || *end || count < 0 || count >= ENCODER_CPR) return;
            zero_count = (int)count;
        } else if (!swing) {
            char *end;
            target = strtof(cmd + 4, &end);
            if (end == cmd + 4 || *end || !isfinite(target) || fabsf(target) > POSITION_EXTENT_DEG) {
                static const char msg[] = "USAGE pos [-45..45] deg\r\n";
                console_send(msg, sizeof(msg) - 1);
                return;
            }
        }
        if (running) {
            if (!swing && position_mode == position_hold && !fault) {
                position_target_deg = target;
            }
        } else if (!fault && still_ms >= 100U && quiet_ticks >= PWM_FREQUENCY / 20U) {
            position_target_deg = target;
            position_zero_count = zero_count;
            position_extent_deg = swing && cmd[5] == '9' ? POSITION_WIDE_DEG : POSITION_EXTENT_DEG;
            position_mode = swing ? position_swing : position_hold;
            speed_ref_rpm = 0.0f;
            current_id_ref = current_iq_ref = 0.0f;
            speed_mode = true;
            start_motor();
            if (!running) {
                position_mode = position_off;
                speed_mode = false;
            }
        }
    } else if (position_mode != position_off) {
        /* Require a stop before switching away from position control. */
        return;
    } else if (!strncmp(cmd, "speed ", 6)) {
        char *end;
        float rpm = strtof(cmd + 6, &end);
        if (end == cmd + 6 || *end || !isfinite(rpm) ||
            fabsf(rpm) > motor0.cfg.mcl.physical.motor.rpm_max) {
            static const char msg[] = "USAGE speed <signed rpm>\r\n";
            console_send(msg, sizeof(msg) - 1);
        } else if (running && speed_mode && !fault) {
            speed_ref_rpm = rpm;
        } else if (running) {
            static const char msg[] = "STOP before speed mode\r\n";
            console_send(msg, sizeof(msg) - 1);
        } else if (!fault && still_ms >= 100U && quiet_ticks >= PWM_FREQUENCY / 20U) {
            speed_ref_rpm = rpm;
            current_id_ref = current_iq_ref = 0.0f;
            speed_mode = true;
            start_motor();
            if (!running) speed_mode = false;
        }
    } else if (!strncmp(cmd, "iq ", 3) || !strncmp(cmd, "current ", 8)) {
        /* q-axis current reference in Amperes; d-axis reference is zero. */
        const char *arg = cmd[0] == 'i' ? cmd + 3 : cmd + 8;
        float a = strtof(arg, NULL);
        if (!isfinite(a) || fabsf(a) > CURRENT_COMMAND_MAX_AMPS) {
            static const char msg[] = "USAGE iq|current [-1.45..1.45] A\r\n";
            console_send(msg, sizeof(msg) - 1);
        } else if (running && !fault) {
            speed_mode = false;
            current_id_ref = 0;
            current_iq_ref = a;
            console_send("REF updated\r\n", 13);
        } else if (!running && !fault && still_ms >= 100 &&
                   quiet_ticks >= PWM_FREQUENCY / 20U) {
            current_id_ref = 0;
            current_iq_ref = a;
            start_motor();
        }
    } else if (!strncmp(cmd, "id ", 3)) {
        /* d-axis current reference in Amperes; q-axis reference is zero. */
        float a = strtof(cmd + 3, NULL);
        if (!isfinite(a) || fabsf(a) > CURRENT_COMMAND_MAX_AMPS) {
            static const char msg[] = "USAGE id [-1.45..1.45] A\r\n";
            console_send(msg, sizeof(msg) - 1);
        } else if (running && !fault) {
            speed_mode = false;
            current_id_ref = a;
            current_iq_ref = 0;
            console_send("REF updated\r\n", 13);
        } else if (!running && !fault && still_ms >= 100 &&
                   quiet_ticks >= PWM_FREQUENCY / 20U) {
            current_id_ref = a;
            current_iq_ref = 0;
            start_motor();
        }
    } else if (!strncmp(cmd, "dq ", 3)) {
        char *end;
        float d = strtof(cmd + 3, &end);
        float q = strtof(end, NULL);
        if (end == cmd + 3 || !isfinite(d) || !isfinite(q) ||
            fabsf(d) > CURRENT_COMMAND_MAX_AMPS || fabsf(q) > CURRENT_COMMAND_MAX_AMPS) {
            static const char msg[] = "USAGE dq <id> <iq> [-1.45..1.45] A\r\n";
            console_send(msg, sizeof(msg) - 1);
        } else if (running && !fault) {
            speed_mode = false;
            current_id_ref = d;
            current_iq_ref = q;
            console_send("REF updated\r\n", 13);
        } else if (!running && !fault && still_ms >= 100 &&
                   quiet_ticks >= PWM_FREQUENCY / 20U) {
            current_id_ref = d;
            current_iq_ref = q;
            start_motor();
        }
    }
}

static void poll_commands(void)
{
    static char input[32];
    static unsigned used;
    int ch;
    while ((ch = console_read_char()) >= 0) {
        if (ch == '!') {
            manual_stop();
            used = sizeof(input);
        } else if (ch == '\r' || ch == '\n') {
            if (used && used < sizeof(input)) {
                input[used] = 0;
                handle_command(input);
            }
            used = 0;
        } else if (used < sizeof(input)) {
            input[used++] = (char)ch;
        }
    }
}

int main(void)
{
    /* Select only the peripherals in use. Do not route PWM during startup. */
    board_init_clock();
    disable_all_pwm_output();
    board_init_pmp();
    ticks_per_ms = clock_get_frequency(clock_mchtmr0) / 1000U;
    if (!ticks_per_ms || !console_init_pins()) {
        return 1;
    }
    init_adc_bldc_pins();
    motor_clock_hz = clock_get_frequency(clock_pwm0);
    if (!mt6816_init() || !motor_init()) {
        stop_motor(fault_sensor);
    } else {
        adc_isr_enable();
        timer_init();
        if (!motor_adc_midpoint() ||
            adc_bus_midpoint < 1024 || adc_bus_midpoint > 3072 ||
            adc_u_midpoint < 1024 || adc_u_midpoint > 3072 ||
            adc_v_midpoint < 1024 || adc_v_midpoint > 3072 ||
            adc_w_midpoint < 1024 || adc_w_midpoint > 3072) {
            stop_motor(fault_adc);
        }
    }
    console_flush();
    uint64_t last = mchtmr_get_count(HPM_MCHTMR);
    for (;;) {
        poll_commands();
        uint64_t now = mchtmr_get_count(HPM_MCHTMR);
        uint32_t report_ms = position_mode != position_off ? 20U : 100U;
        if (now - last >= report_ms * ticks_per_ms) {
            last = now;
            report();
        }
    }
}
