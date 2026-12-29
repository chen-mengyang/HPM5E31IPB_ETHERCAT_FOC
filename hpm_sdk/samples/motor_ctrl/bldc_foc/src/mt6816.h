/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef MT6816_H
#define MT6816_H
#include <stdint.h>
#include <stdbool.h>
#include "foc_config.h"

typedef enum {
    mt_ok, mt_no_magnet, mt_parity, mt_timeout, mt_io
} mt_status_t;

typedef struct {
    uint16_t raw;
    uint16_t count;
    uint32_t count_q8;
    int64_t position;
    bool have_position;
    uint32_t errors;
    mt_status_t status;
} mt_feedback_t;

extern mt_feedback_t feedback;

bool mt6816_init(void);
bool mt6816_prime(void);
bool mt6816_next(void);

/* Signed mechanical displacement, including a wrap in either direction. */
static inline int32_t mt6816_delta(int32_t now, int32_t last)
{
    int32_t delta = now - last;
    if (delta > ENCODER_CPR / 2) {
        delta -= ENCODER_CPR;
    } else if (delta < -ENCODER_CPR / 2) {
        delta += ENCODER_CPR;
    }
    return delta * ENCODER_DIRECTION;
}

static inline mt_status_t mt6816_check(uint16_t raw)
{
    if (raw & 2U) {
        return mt_no_magnet;
    }
    /* The parity bit is included in the even-parity word. */
    raw ^= raw >> 8;
    raw ^= raw >> 4;
    raw ^= raw >> 2;
    raw ^= raw >> 1;
    return (raw & 1U) ? mt_parity : mt_ok;
}
#endif
