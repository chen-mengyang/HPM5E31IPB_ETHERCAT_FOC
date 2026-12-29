/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef FOC_SWING_H
#define FOC_SWING_H

#include <stdbool.h>
#include "foc_config.h"

#define SWING_SETTLE_MS  500U
#define SWING_HALF_MS    2500U
#define SWING_FIRST_MS   (SWING_SETTLE_MS + SWING_HALF_MS / 2U)
#define SWING_END_MS     (SWING_FIRST_MS + 2U * SWING_HALF_MS)
#define SWING_EXTENT     (ENCODER_CPR / 4)

/* Limited travel check: stay on the positive side of the stopped shaft.
 * 250 ms settle, then two out-and-back strokes with a short dwell. */
#define ROCK_EXTENT ((ENCODER_CPR + 18) / 36)
#define ROCK_SETTLE_MS 250U
#define ROCK_MOVE_MS 500U
#define ROCK_LEG_MS 700U
#define ROCK_DURATION_MS (ROCK_SETTLE_MS + 4U * ROCK_LEG_MS)

static inline int rock_target(unsigned ms, float *rpm)
{
    *rpm = 0.0f;
    if (ms < ROCK_SETTLE_MS || ms >= ROCK_DURATION_MS) return 0;
    unsigned t = ms - ROCK_SETTLE_MS;
    unsigned leg = t / ROCK_LEG_MS;
    unsigned elapsed = t % ROCK_LEG_MS;
    if (elapsed >= ROCK_MOVE_MS) return (leg & 1U) ? 0 : ROCK_EXTENT;
    int span = (leg & 1U) ? -ROCK_EXTENT : ROCK_EXTENT;
    float r = (float)elapsed / ROCK_MOVE_MS;
    *rpm = (360000.0f / ENCODER_CPR) * span * r * (1.0f - r) / ROCK_MOVE_MS;
    return ((leg & 1U) ? ROCK_EXTENT : 0) + (int)(span * r * r * (3.0f - 2.0f * r));
}

static inline bool rock_outside_limits(unsigned ms, int x, int error, float speed)
{
    bool settled = ms >= ROCK_SETTLE_MS &&
                   (ms - ROCK_SETTLE_MS) % ROCK_LEG_MS >= ROCK_MOVE_MS + 150U;
    int tolerance = settled ? 90 : 180;
    return x < -128 || x > ROCK_EXTENT + 128 || error < -tolerance ||
           error > tolerance || speed < -25.0f || speed > 25.0f;
}

/* Smallest measurable signed excursion across all three phase channels. */
static inline unsigned swing_room(unsigned mid)
{
    if (mid > 4095U) return 0;
    return mid < 4095U - mid ? mid : 4095U - mid;
}

static inline bool swing_limits_ok(float requested_counts, unsigned room, bool verified)
{
    return verified && requested_counts > 0 && requested_counts < ADC_FOLDBACK_COUNTS &&
           ADC_FOLDBACK_COUNTS < ADC_SUSTAINED_COUNTS &&
           ADC_SUSTAINED_COUNTS < ADC_TRIP_COUNTS && ADC_TRIP_COUNTS < room;
}

/* Rewind time only, never the encoder origin or PI state. */
static inline unsigned swing_tick(unsigned k)
{
    const unsigned period = 2U * SWING_HALF_MS * (PWM_FREQUENCY / 1000U);
    return k >= SWING_END_MS * (PWM_FREQUENCY / 1000U) ? k - period : k;
}

/* Cubic interpolation in mechanical counts. The first leg starts at rest.
 * At each following extremum velocity passes through zero without a dwell. */
static inline int swing_target(unsigned ms, float *rpm)
{
    int from, span;
    unsigned elapsed, duration;
    if (ms < SWING_FIRST_MS) {
        from = 0;
        span = SWING_EXTENT;
        duration = SWING_HALF_MS / 2U;
        elapsed = ms < SWING_SETTLE_MS ? 0U : ms - SWING_SETTLE_MS;
    } else {
        unsigned t = ms - SWING_FIRST_MS;
        from = t < SWING_HALF_MS ? SWING_EXTENT : -SWING_EXTENT;
        span = -2 * from;
        duration = SWING_HALF_MS;
        elapsed = t % duration;
    }
    float r = (float)elapsed / duration;
    *rpm = (360000.0f / ENCODER_CPR) * span * r * (1.0f - r) / duration;
    return from + (int)(span * r * r * (3.0f - 2.0f * r));
}

/* Conditional integration prevents winding up against the current limit. */
static inline float swing_speed_pi(float error, float *sum, bool foldback)
{
    const float limit = SWING_IQ_LIMIT_AMPS;
    float delta = error * SERVO_SPEED_KI_TICK;
    float candidate = *sum + delta;
    float p = error * SERVO_SPEED_KP;
    if (!foldback && ((delta > 0 && p + candidate <= limit) ||
                      (delta < 0 && p + candidate >= -limit))) {
        *sum = candidate;
    }
    float iq = p + *sum;
    return iq > limit ? limit : (iq < -limit ? -limit : iq);
}
#endif
