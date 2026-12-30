/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef FOC_POSITION_LOOP_H
#define FOC_POSITION_LOOP_H

#include "speed_loop.h"

#if SPEED_LOOP_HZ != 1000U
#error "Position trajectory uses a 1 ms update period"
#endif

#define POSITION_KP          70.0f  /* 1/s while moving */
#define POSITION_HOLD_KP     140.0f /* 1/s at rest */
#define POSITION_KD          1.2f   /* RPM correction per RPM of tracking error */
#define POSITION_RPM_LIMIT   30.0f
#define POSITION_EXTENT_DEG  45.0f
#define POSITION_WIDE_DEG    90.0f
#define POSITION_RAMP_MS     350U
#define POSITION_MOVE_MS     2000U
#define POSITION_DWELL_MS    500U
#define POSITION_CYCLES      10U
#define POSITION_LEG_MS      (POSITION_MOVE_MS + POSITION_DWELL_MS)
#define POSITION_PREP_MS     POSITION_LEG_MS
#define POSITION_END_MS      (POSITION_PREP_MS + 2U * POSITION_CYCLES * POSITION_LEG_MS)

typedef enum { position_off, position_hold, position_swing } position_mode_t;

typedef struct {
    int64_t origin;
    uint32_t ms;
    float start_deg;
    float extent_deg;
    float iq_ff;
    int32_t phase_zero;
    float ref_deg;
    float actual_deg;
} position_loop_t;

/* Integrate cubic speed ramps around a constant-speed middle section.
 * Both velocity and acceleration vanish at the endpoints. */
static inline float position_profile(uint32_t ms, float start, float extent, float *ref_deg)
{
    float end = -extent;
    if (ms >= POSITION_END_MS) {
        *ref_deg = end;
        return 0.0f;
    }
    if (ms >= POSITION_PREP_MS) {
        ms -= POSITION_PREP_MS;
        uint32_t leg = ms / POSITION_LEG_MS;
        ms %= POSITION_LEG_MS;
        start = (leg & 1U) ? extent : -extent;
        end = -start;
    }
    if (ms >= POSITION_MOVE_MS) {
        *ref_deg = end;
        return 0.0f;
    }
    float v = (end - start) / (POSITION_MOVE_MS - POSITION_RAMP_MS); /* deg/ms */
    uint32_t edge = ms < POSITION_MOVE_MS / 2U ? ms : POSITION_MOVE_MS - ms;
    if (edge < POSITION_RAMP_MS) {
        float x = (float)edge / POSITION_RAMP_MS;
        float distance = v * POSITION_RAMP_MS * x * x * x * (1.0f - 0.5f * x);
        *ref_deg = ms < POSITION_MOVE_MS / 2U ? start + distance : end - distance;
        v *= x * x * (3.0f - 2.0f * x);
    } else {
        *ref_deg = start + v * (ms - 0.5f * POSITION_RAMP_MS);
    }
    return v * (1000.0f / 6.0f);
}

/* Motor-specific torque feedforward, expressed as equivalent current.
 * Two harmonics fitted to the +/-45 deg run, reduced to 75% amplitude.
 * One period is 1024 mechanical counts, phase zero is MT6816 count 11453.
 * Positive torque corresponds to negative Iq on this motor. */
#define POSITION_PHASE_ZERO 11453
static inline float position_feedforward(int32_t counts, float ff_rpm)
{
    static const int16_t ripple_ma[32] = {
        -72, -15, 41, 91, 130, 155, 163, 156, 137, 110, 79, 50, 27, 12, 7, 10,
        19, 31, 41, 44, 38, 21, -7, -44, -85, -126, -161, -185, -195, -187, -163, -123
    };
    /* Advance the phase by 15 ms at the planned speed. Fade both terms at rest. */
    unsigned phase = (unsigned)(counts + (int32_t)(ff_rpm * (ENCODER_CPR * 0.015f / 60.0f))) & 1023U;
    unsigned i = phase >> 5;
    float ripple = ripple_ma[i] + (ripple_ma[(i + 1U) & 31U] - ripple_ma[i]) * ((phase & 31U) / 32.0f);
    float magnitude = ff_rpm < 0 ? -ff_rpm : ff_rpm;
    float x = magnitude >= 3.0f ? 1.0f : magnitude / 3.0f;
    float fade = x * x * (3.0f - 2.0f * x);
    return SPEED_IQ_SIGN * fade * ((ff_rpm < 0 ? -0.22f : 0.22f) + ripple * 0.001f);
}

static inline float position_iq_command(float feedback_iq, float feedforward_iq)
{
    float iq = feedback_iq + feedforward_iq;
    if (iq > CURRENT_COMMAND_MAX_AMPS) return CURRENT_COMMAND_MAX_AMPS;
    if (iq < -CURRENT_COMMAND_MAX_AMPS) return -CURRENT_COMMAND_MAX_AMPS;
    return iq;
}

/* Use unwrapped mechanical counts. Subtract before converting to float. */
static inline float position_update(position_loop_t *loop, int64_t position,
                                    position_mode_t mode, float target_deg, float measured_rpm)
{
    ++loop->ms;
    int32_t counts = (int32_t)(position - loop->origin);
    loop->actual_deg = (float)counts * (360.0f / ENCODER_CPR);
    loop->ref_deg = target_deg;
    float ff = mode == position_swing ?
        position_profile(loop->ms, loop->start_deg, loop->extent_deg, &loop->ref_deg) : 0.0f;
    loop->iq_ff = position_feedforward(counts + loop->phase_zero, ff);
    /* Derivative of position error, using last tick's filtered speed. */
    float magnitude = ff < 0 ? -ff : ff;
    float blend = magnitude < 4.0f ? 1.0f - magnitude / 4.0f : 0.0f;
    float kp = POSITION_KP + (POSITION_HOLD_KP - POSITION_KP) * blend;
    float rpm = ff + (kp / 6.0f) * (loop->ref_deg - loop->actual_deg)
                   + POSITION_KD * (ff - measured_rpm);
    if (rpm > POSITION_RPM_LIMIT) rpm = POSITION_RPM_LIMIT;
    if (rpm < -POSITION_RPM_LIMIT) rpm = -POSITION_RPM_LIMIT;
    return rpm;
}
#endif
