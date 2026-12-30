/* SPDX-License-Identifier: BSD-3-Clause */
/* Offline RV32 or native test. Return the failing line number. */
#include "speed_loop.h"

#define CHECK(cond) do { if (!(cond)) return __LINE__; } while (0)

static int near_float(float a, float b)
{
    return a - b < 0.00001f && b - a < 0.00001f;
}

int main(void)
{
    speed_loop_t loop;
    CHECK(SPEED_DIVIDER == 20U && SPEED_LOOP_HZ == 1000U);

    /* Compare against positional PID away from the current rails. */
    speed_reset(&loop, 0);
    float sum = 0, previous = 0;
    const float targets[] = { 100, 100, 50, 0, -100, -100 };
    for (unsigned i = 0; i < sizeof(targets) / sizeof(targets[0]); ++i) {
        float e = targets[i];
        sum += e / SPEED_LOOP_HZ;
        float expected = SPEED_KP * e + SPEED_KI * sum + SPEED_KD * SPEED_LOOP_HZ * (e - previous);
        float iq = speed_update(&loop, e, 0, (i + 1) * SPEED_DIVIDER);
        CHECK(near_float(iq, -expected));
        previous = e;
    }

    /* Position is cumulative, including across turns. One count per PWM
     * tick gives the same speed with one rejected frame then a fresh one. */
    int64_t start = (1LL << 34) + ENCODER_CPR - 2;
    speed_reset(&loop, start);
    CHECK(loop.iq == 0 && loop.error_1 == 0 && loop.error_2 == 0 && loop.rpm == 0);
    CHECK(speed_update(&loop, 0, start + 19, 19) > 0);
    float raw = 60.0f * PWM_FREQUENCY / ENCODER_CPR;
    CHECK(near_float(loop.rpm, SPEED_FILTER_ALPHA * raw));
    float first = loop.rpm;
    speed_update(&loop, 0, start + 40, 40);
    CHECK(near_float(loop.rpm, first + SPEED_FILTER_ALPHA * (raw - first)));
    speed_reset(&loop, start);
    CHECK(speed_update(&loop, 0, start - 20, 20) < 0);
    CHECK(near_float(loop.rpm, -first));

    /* A sustained error must not wind up behind the command limit. */
    speed_reset(&loop, 0);
    for (unsigned k = 1; k <= 1000; ++k) {
        float iq = speed_update(&loop, 100, 0, k * SPEED_DIVIDER);
        CHECK(iq >= -CURRENT_COMMAND_MAX_AMPS && iq < 0);
    }
    CHECK(loop.iq == -CURRENT_COMMAND_MAX_AMPS);
    CHECK(speed_update(&loop, 0, 0, 1001 * SPEED_DIVIDER) > -CURRENT_COMMAND_MAX_AMPS);
    CHECK(speed_update(&loop, -3500, 0, 1002 * SPEED_DIVIDER) == CURRENT_COMMAND_MAX_AMPS);
    return 0;
}
