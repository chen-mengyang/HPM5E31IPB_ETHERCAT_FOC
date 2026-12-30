/* SPDX-License-Identifier: BSD-3-Clause */
#if PWM_FREQUENCY != 20000U
#error "Recalculate servo timing and discrete gains before changing the PWM frequency"
#endif

/* Runtime electrical angle offset in radians; 'setoff <deg>' overrides it. */
extern volatile float electrical_offset_rad;
extern volatile float current_id_ref, current_iq_ref;
extern volatile int align_mode;
extern volatile int trace[8];
extern volatile int md_milli, mq_milli;
extern volatile int iavg_ma;
extern volatile int ibus_avg_counts;

static inline float encoder_electrical_rad(void)
{
    uint32_t phase = ENCODER_DIRECTION * feedback.count_q8 * MOTOR_POLE_PAIRS;
    return (float)(phase & ((ENCODER_CPR << 8) - 1U)) * (MCL_2PI / (ENCODER_CPR * 256.0f));
}

/* alpha/beta are normalized SVPWM modulation values; 1.0f removes any bus-voltage term. */
static mcl_control_svpwm_duty_t servo_duty;

static void modulation_ab(float alpha, float beta)
{
    if (motor0.control.method.svpwm(alpha, beta, 1.0f, &servo_duty) != mcl_success ||
        hpm_mcl_drivers_update_bldc_duty(&motor0.drivers, servo_duty.a, servo_duty.b, servo_duty.c) != mcl_success) {
        stop_motor(fault_mcl);
    }
}

static float clamp_axis(float x, float bound)
{
    return MIN(MAX(x, -bound), bound);
}

/* 20 kHz d/q current PI only: no speed loop and no position loop. */
static void servo_tick(int u, int v)
{
    float ia = (float)u / CURRENT_COUNTS_PER_AMP;
    float ib = (float)v / CURRENT_COUNTS_PER_AMP;
    float beta = (ia + 2.0f * ib) * 0.57735027f;

    float theta = align_mode ? 0.0f : encoder_electrical_rad() + electrical_offset_rad;
    if (theta < 0) theta += MCL_2PI;
    float c = cosf(theta), s = sinf(theta);
    float id = c * ia + s * beta;
    float iq = c * beta - s * ia;

    float id_ref = current_id_ref;
    float iq_ref = current_iq_ref;
    float ed = id_ref - id, eq = iq_ref - iq;

    static float md_sum, mq_sum;
    if (run_ticks <= 1U) md_sum = mq_sum = 0;
    md_sum = clamp_axis(md_sum + ed * SERVO_CURRENT_KI_TICK, MODULATION_MAX);
    mq_sum = clamp_axis(mq_sum + eq * SERVO_CURRENT_KI_TICK, MODULATION_MAX);

    float md = md_sum + ed * SERVO_CURRENT_KP;
    float mq = mq_sum + eq * SERVO_CURRENT_KP;
    float norm = md * md + mq * mq;
    if (norm > MODULATION_MAX * MODULATION_MAX) {
        float factor = MODULATION_MAX / sqrtf(norm);
        md *= factor;
        mq *= factor;
        md_sum = clamp_axis(md - ed * SERVO_CURRENT_KP, MODULATION_MAX);
        mq_sum = clamp_axis(mq - eq * SERVO_CURRENT_KP, MODULATION_MAX);
    }

    if (run_ticks % 20U == 0U) {
        trace[0] = (int)(id_ref * 1000.0f);
        trace[1] = (int)(id * 1000.0f);
        trace[2] = (int)(iq_ref * 1000.0f);
        trace[3] = (int)(iq * 1000.0f);
        trace[4] = (int)(md * 1000.0f);
        trace[5] = (int)(mq * 1000.0f);
        trace[6] = (int)(ia * 1000.0f);
        trace[7] = (int)(ib * 1000.0f);
        md_milli = trace[4];
        mq_milli = trace[5];
    }
    static float isum;
    static unsigned inum;
    isum += sqrtf(id * id + iq * iq);
    if (++inum >= PWM_FREQUENCY) {
        iavg_ma = (int)(isum / (float)inum * 1000.0f);
        isum = 0;
        inum = 0;
    }
    modulation_ab(c * md - s * mq, s * md + c * mq);

    /* True period-average DC-link current: average of Sa*ia + Sb*ib + Sc*ic,
     * where Sa/Sb/Sc are the high-side duty ratios just applied. */
    int w = -u - v;
    ibus_avg_counts = (int)(IBUS_AVG_SIGN * (servo_duty.a * (float)u +
                                             servo_duty.b * (float)v +
                                             servo_duty.c * (float)w));
    set_bus_trigger(servo_duty.a, servo_duty.b, servo_duty.c);
}
