/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef SERVO_CYCLE_H
#define SERVO_CYCLE_H
#include "foc_config.h"

/* Each powered leg ends at zero command. Direction changes require standstill. */
enum cycle_leg { torque_plus, torque_minus, speed_plus, speed_minus, turns_pair, leg_count };
static inline unsigned leg_duration_ms(unsigned leg)
{
    if (leg < speed_plus) return 5500U;
    if (leg < turns_pair) return 31000U;
    return 16000U;
}

static inline int leg_sign(unsigned leg)
{
    return (leg == torque_minus || leg == speed_minus) ? -1 : 1;
}

/* 250 ms ramps outside the 5 s torque plateau. */
static inline float torque_amps(unsigned ms, int sign)
{
    unsigned ramp = ms < 250U ? ms : (ms < 5250U ? 250U : 5500U - ms);
    return sign * 0.26f * ((float)ramp / 250.0f);
}

/* q-axis current loop check: +0.3 A for 3 s, -0.3 A for 3 s, then 1 s release. */
static inline float current_amps(unsigned ms)
{
    if (ms < 3000U) {
        return 0.3f * MIN(MIN(ms, 3000U - ms), 250U) / 250.0f;
    }
    if (ms < 6000U) {
        unsigned t = ms - 3000U;
        return -0.3f * MIN(MIN(t, 6000U - ms), 250U) / 250.0f;
    }
    return 0.0f;
}

/* One second between setpoints, five full seconds at each setpoint. */
static inline float stair_rpm(unsigned ms, int sign)
{
    static const int rpm[] = {0, 25, 50, 100, 50, 25, 0};
    unsigned i = ms / 6000U;
    unsigned t = ms % 6000U;
    if (i >= 6) return 0;
    float scale = t < 1000U ? t * 0.001f : 1.0f;
    return sign * (rpm[i] + scale * (rpm[i + 1] - rpm[i]));
}

/* 1 s acceleration, 5 s cruise at 30 rpm, 1 s braking, 1 s settle.
 * Keep a single unwrapped origin through both halves of the move. */
static inline int turns_target(unsigned ms, float *feed)
{
    unsigned t = ms % 8000U;
    float seconds = t * 0.001f;
    float area, rpm;
    if (t < 1000U) {
        area = seconds * seconds * 0.5f;
        rpm = 30 * seconds;
    } else if (t < 6000U) {
        area = seconds - 0.5f;
        rpm = 30;
    } else if (t < 7000U) {
        float left = 7.0f - seconds;
        area = 6.0f - left * left * 0.5f;
        rpm = 30 * left;
    } else {
        area = 6.0f;
        rpm = 0;
    }
    int count = (int)(area * (ENCODER_CPR / 2) + 0.5f);
    *feed = ms < 8000U ? rpm : -rpm;
    return ms < 8000U ? count : 3 * ENCODER_CPR - count;
}
#endif
