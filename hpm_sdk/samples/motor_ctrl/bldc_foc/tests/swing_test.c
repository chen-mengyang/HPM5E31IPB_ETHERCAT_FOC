/* SPDX-License-Identifier: BSD-3-Clause */
/* Offline only. Run with a native C compiler or on a simulated RV32 core. */
#include "swing.h"
#define CHECK(cond) do { if (!(cond)) return __LINE__; } while (0)
volatile unsigned cycles;
volatile float max_speed;

int main(void)
{
    /* The existing gain and ADC thresholds cannot accommodate 2 A. */
    CHECK(SWING_IQ_LIMIT_AMPS == 2.0f);
    CHECK(swing_room(2083) == 2012 && swing_room(2033) == 2033);
    CHECK(!swing_limits_ok(2.0f * CURRENT_COUNTS_PER_AMP, 2012, true));
    CHECK(!swing_limits_ok(500.0f, 2012, false));
    CHECK(!swing_limits_ok(500.0f, ADC_TRIP_COUNTS, true));
    CHECK(!swing_limits_ok(ADC_FOLDBACK_COUNTS, 2012, true));
    CHECK(swing_limits_ok(500.0f, 2012, true));

    /* Two short positive strokes return to zero. A locked rotor must trip. */
    int previous = 0;
    unsigned blocked_at = 0;
    for (unsigned ms = 0; ms <= ROCK_DURATION_MS; ++ms) {
        float v;
        int pos = rock_target(ms, &v);
        CHECK(pos >= 0 && pos <= 455 && v >= -5.0f && v <= 5.0f);
        CHECK(pos - previous <= 2 && previous - pos <= 2);
        CHECK(!rock_outside_limits(ms, pos, 0, v));
        if (ms == 750 || ms == 2150) CHECK(pos == 455 && v == 0);
        if (ms == 1450 || ms == 2850 || ms == ROCK_DURATION_MS) CHECK(!pos && v == 0);
        if (!blocked_at && rock_outside_limits(ms, 0, pos, 0)) blocked_at = ms;
        previous = pos;
    }
    CHECK(blocked_at > 250 && blocked_at < 500);
    CHECK(rock_outside_limits(900, 350, 105, 0));
    CHECK(rock_outside_limits(100, 0, 0, 26));
    CHECK(rock_outside_limits(700, 584, -129, 0));

    float sum = 0;
    CHECK(swing_speed_pi(50.0f, &sum, false) == 2.0f && sum == 0);
    CHECK(swing_speed_pi(-50.0f, &sum, false) == -2.0f && sum == 0);
    CHECK(swing_speed_pi(10.0f, &sum, true) == 0.5f && sum == 0);
    CHECK(swing_speed_pi(10.0f, &sum, false) > 0.5f && sum > 0);

    unsigned k = 0;
    int last = 0;
    float peak = 0;
    for (unsigned time = 0; time <= 1750U + 100U * 5000U; ++time) {
        k = swing_tick(k);
        unsigned ms = k / 20U;
        CHECK(ms < 8000U);
        float rpm;
        int x = swing_target(ms, &rpm);
        CHECK(x >= -4096 && x <= 4096);
        CHECK(x - last <= 5 && x - last >= -5);
        CHECK(rpm >= -18.001f && rpm <= 18.001f);
        float magnitude = rpm < 0 ? -rpm : rpm;
        if (magnitude > peak) peak = magnitude;
        if (time <= 500U) CHECK(x == 0 && rpm == 0);
        if (time >= 1750U) {
            unsigned phase = (time - 1750U) % 5000U;
            if (!phase) {
                CHECK(x == 4096 && rpm == 0);
                if (time > 1750U) ++cycles;
            }
            if (phase == 2500U) CHECK(x == -4096 && rpm == 0);
            if (phase == 1250U) CHECK(x == 0 && rpm < -17.99f);
            if (phase == 3750U) CHECK(x == 0 && rpm > 17.99f);
            if (phase > 0 && phase <= 2500U) CHECK(x <= last);
            if (phase > 2500U) CHECK(x >= last);
        }
        last = x;
        k += 20U;
    }
    max_speed = peak;
    CHECK(cycles == 100U);
    return 0;
}
