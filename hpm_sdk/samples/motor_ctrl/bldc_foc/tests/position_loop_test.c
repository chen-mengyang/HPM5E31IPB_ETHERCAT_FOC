/* SPDX-License-Identifier: BSD-3-Clause */
/* Offline only. Return the failing line number. */
#include <math.h>
#include "position_loop.h"

#define CHECK(cond) do { if (!(cond)) return __LINE__; } while (0)

int main(void)
{
    const int64_t zero = (1LL << 35) - 2;
    position_loop_t loop = { .origin = zero };
    CHECK(POSITION_END_MS == 52500U && SPEED_DIVIDER == 20U);
    CHECK(position_update(&loop, zero, position_hold, 45, 0) == POSITION_RPM_LIMIT);
    CHECK(position_update(&loop, zero, position_hold, -45, 0) == -POSITION_RPM_LIMIT);
    CHECK(position_update(&loop, zero + ENCODER_CPR / 8, position_hold, 45, 0) == 0);
    CHECK(position_update(&loop, zero - ENCODER_CPR / 8, position_hold, 0, 0) > 0);
    CHECK(position_update(&loop, zero + 1, position_hold, 0, 0) < 0);
    CHECK(position_update(&loop, zero, position_hold, 0, 10) < 0);
    CHECK(position_update(&loop, zero, position_hold, 0, -10) > 0);

    CHECK(position_update(&loop, zero, position_hold, 1, 0) == POSITION_HOLD_KP / 6.0f);
    CHECK(position_iq_command(1.4f, 0.2f) == CURRENT_COMMAND_MAX_AMPS);
    CHECK(position_iq_command(-1.4f, -0.2f) == -CURRENT_COMMAND_MAX_AMPS);
    for (int count = 0; count < 1024; ++count) {
        float torque = position_feedforward(count, 18);
        CHECK(torque == position_feedforward(count - 1024, 18));
        CHECK(torque < 0.45f && torque > -0.45f);
        CHECK(position_feedforward(count, 0) == 0);
    }
    float ref = 0;
    CHECK(position_profile(0, 32.15f, 45, &ref) == 0 && ref == 32.15f);
    CHECK(position_profile(3500, 0, 45, &ref) > 9.0f && fabsf(ref) < 0.001f);
    ref = 0;
    unsigned positive = 0, negative = 0;
    for (uint32_t ms = 0; ms <= POSITION_END_MS; ++ms) {
        float previous = ref;
        float ff = position_profile(ms, 0, 90, &ref);
        CHECK(ref >= -90.001f && ref <= 90.001f);
        CHECK(ref - previous < 0.110f && previous - ref < 0.110f);
        CHECK(ff >= -18.183f && ff <= 18.183f);
        if (ms < 2000U) CHECK(ff <= 0);
        else if (ms < 2500U || ms == POSITION_END_MS) CHECK(ref == -90 && ff == 0);
        else {
            unsigned leg = (ms - 2500U) / 2500U;
            unsigned t = (ms - 2500U) % 2500U;
            float sign = (leg & 1U) ? -1.0f : 1.0f;
            CHECK(sign * ff >= 0);
            if (t == 1000U) CHECK(fabsf(ref) < 0.001f && sign * ff > 18.18f);
            if (t >= 2000U) CHECK(sign * ref == 90 && ff == 0);
            if (t == 2000U) {
                if (ref > 0) ++positive;
                else ++negative;
            }
        }
    }
    CHECK(positive == 10 && negative == 10);
    return 0;
}
