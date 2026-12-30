/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef FOC_CONFIG_H
#define FOC_CONFIG_H

/* Motor / encoder geometry. */
#define MOTOR_POLE_PAIRS        8
#ifndef ENCODER_DIRECTION
#define ENCODER_DIRECTION       1   /* +1 for increasing MT6816 counts, -1 to reverse */
#endif
#define ENCODER_CPR             16384

/* Explicit SI-unit 20 kHz d/q current loop in servo.h. */
#define USE_SDK_LOOP 0

/* Electrical zero in degrees, aligned by d-axis current hold and written here.
 * The 'setoff <deg>' command overrides it at runtime. */
#define ELECTRICAL_OFFSET_DEG (15.64f)

/* Nominal board conversion. ADC16 data are shifted right four bits.
 * R56/58/81 = 40 mOhm, U10 differential gain = 20k / 1k. */
#define ADC_REFERENCE_VOLTS 3.3f
#define CURRENT_GAIN 20.0f
#define CURRENT_SHUNT_OHM 0.040f
#define CURRENT_COUNTS_PER_AMP (4095.0f * CURRENT_GAIN * CURRENT_SHUNT_OHM / ADC_REFERENCE_VOLTS)
#define CURRENT_SCALE_VERIFIED 1

/* IBUS uses the same 40 mOhm shunt and gain 20 (R82 below the phase shunts).
 * 'ibus' is the duty-weighted period average reconstructed from the phase
 * shunts; 'ibushw' is the direct hardware IBUS sample from the active vector
 * window. Signs map shunt polarity to positive DC-link current from supply. */
#define IBUS_AVG_SIGN   (-1.0f)
#define IBUS_HW_SIGN    (1.0f)

/* Single overcurrent trip: any phase current above 1.5 A disconnects the bridge. */
#define ADC_TRIP_AMPS           1.50f
#define ADC_TRIP_COUNTS         ((unsigned)(CURRENT_COUNTS_PER_AMP * ADC_TRIP_AMPS + 0.5f))
#define CURRENT_COMMAND_MAX_AMPS 1.45f

/* Current loop output is normalized SVPWM modulation directly (duty scale 0..1).
 * No volt unit, no bus voltage, no motor impedance in the control path. */
#define SERVO_CURRENT_KP        0.002f   /* modulation per A */
#define SERVO_CURRENT_KI        1.00f    /* modulation per (A*s) */
#define SERVO_CURRENT_KI_TICK  (SERVO_CURRENT_KI / PWM_FREQUENCY)
#define MODULATION_MAX          0.577f    /* max d/q vector magnitude in duty units */

#define PWM_FREQUENCY           20000U

#if MOTOR_POLE_PAIRS < 1 || MOTOR_POLE_PAIRS > 255 || (ENCODER_DIRECTION != 1 && ENCODER_DIRECTION != -1)
#error "Invalid pole-pair count or encoder direction"
#endif
#endif
