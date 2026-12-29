/* SPDX-License-Identifier: BSD-3-Clause */
#include "cycle.h"
int main(void)
{
    const int rpm[] = {50,200,600,200,50};
    int total = 0;
    for (unsigned leg = 0; leg < leg_count; ++leg) {
        int sign = leg_sign(leg);
        if (sign != (leg % 2 ? -1 : 1)) return 1;
        total += leg_duration_ms(leg);
        if (leg < 2) {
            for (unsigned t = 250; t < 5250; ++t)
                if (torque_amps(t, sign) != sign * 0.3f) return 2;
        } else if (leg < 4) {
            for (unsigned i = 0; i < 5; ++i)
                for (unsigned t = 1000; t < 6000; ++t)
                    if (stair_rpm(6000*i+t, sign) != sign * rpm[i]) return 3;
        } else {
            int last = 0;
            for (unsigned t = 0; t < 16000; ++t) {
                float feed;
                int x = turns_target(t, &feed);
                if (t < 8000 ? x < last : x > last) return 4;
                if (t == 7999 && x != 49152) return 5;
                last = x;
            }
            if (last != 0) return 6;
        }
    }
    return total == 89000 ? 0 : 7;
}
