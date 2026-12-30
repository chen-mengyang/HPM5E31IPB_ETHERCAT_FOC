/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef FOC_SPEED_LOOP_H
#define FOC_SPEED_LOOP_H

#include <stdint.h>
#include "foc_config.h"

#define SPEED_LOOP_HZ      1000U
#define SPEED_DIVIDER      (PWM_FREQUENCY / SPEED_LOOP_HZ)
#if PWM_FREQUENCY % SPEED_LOOP_HZ != 0
#error "Speed loop must divide the PWM rate exactly"
#endif

/* Initial gains for mechanical RPM. Positive Iq decreases MT6816 position
 * on this assembly. Keep the polarity local to the outer loop. */
#define SPEED_IQ_SIGN      (-1.0f)
#define SPEED_KP           0.022f       /* A / rpm */
#define SPEED_KI           0.20f        /* A / (rpm s) */
#define SPEED_KD           0.000003f    /* A s / rpm */
#define SPEED_FILTER_ALPHA 0.30f

typedef struct {
    int64_t position;
    uint32_t sample_tick;
    float rpm;
    float error_1, error_2;
    float iq;
} speed_loop_t;

/* Seed from the fresh encoder frame at bridge enable, before run tick 1. */
static inline void speed_reset(speed_loop_t *loop, int64_t position)
{
    *loop = (speed_loop_t){ .position = position };
}

/* Called at 1 kHz. sample_tick dates the last valid position, which can
 * precede the scheduled tick by one or two rejected parity frames. */
static inline float speed_update(speed_loop_t *loop, float target_rpm,
                                 int64_t position, uint32_t sample_tick)
{
    uint32_t elapsed = sample_tick - loop->sample_tick;
    int32_t counts = (int32_t)(position - loop->position);
    loop->position = position;
    loop->sample_tick = sample_tick;
    float rpm = (float)counts * (60.0f * PWM_FREQUENCY / ENCODER_CPR) / (float)elapsed;
    loop->rpm += SPEED_FILTER_ALPHA * (rpm - loop->rpm);

    /* Incremental PID. Retain only the saturated Iq for the next step. */
    float error = target_rpm - loop->rpm;
    float delta = SPEED_KP * (error - loop->error_1)
                + (SPEED_KI / SPEED_LOOP_HZ) * error
                + (SPEED_KD * SPEED_LOOP_HZ) * (error - 2.0f * loop->error_1 + loop->error_2);
    loop->error_2 = loop->error_1;
    loop->error_1 = error;
    float iq = loop->iq + SPEED_IQ_SIGN * delta;
    if (iq > CURRENT_COMMAND_MAX_AMPS) iq = CURRENT_COMMAND_MAX_AMPS;
    if (iq < -CURRENT_COMMAND_MAX_AMPS) iq = -CURRENT_COMMAND_MAX_AMPS;
    loop->iq = iq;
    return iq;
}
#endif
