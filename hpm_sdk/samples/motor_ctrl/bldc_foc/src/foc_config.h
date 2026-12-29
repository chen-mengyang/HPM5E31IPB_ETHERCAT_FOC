/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef FOC_CONFIG_H
#define FOC_CONFIG_H

/* Motor / encoder geometry (verify pole pairs with the 'poles' command). */
#define MOTOR_POLE_PAIRS        8   /* Estimate from 2 electrical Hz and ~15 mechanical rpm */
#ifndef ENCODER_DIRECTION
#define ENCODER_DIRECTION       1   /* +1 for increasing MT6816 counts, -1 to reverse */
#endif
#define ENCODER_CPR             16384

/* The default uses the explicit SI-unit servo loop in servo.h, not the MCL loop. */
#ifndef USE_SDK_LOOP
#ifdef FOC_CLOSED_LOOP
#define USE_SDK_LOOP FOC_CLOSED_LOOP
#else
#define USE_SDK_LOOP 0
#endif
#endif

/* Electrical offset estimated from opposite-direction current vectors.
 * The 'align' command recalibrates it at runtime; 'setoff <deg>' overrides it. */
#define ELECTRICAL_OFFSET_DEG (200.65f) /* Bidirectional current-vector estimate, this shaft only */

/* Nominal board conversion. ADC16 data are shifted right four bits.
 * R56/58/81 = 40 mOhm, U10 differential gain = 20k / 1k.
 * A supply-side power fit cannot calibrate the phase shunts. */
#define ADC_REFERENCE_VOLTS 3.3f
#define CURRENT_GAIN 20.0f
#define CURRENT_SHUNT_OHM 0.040f
#define CURRENT_COUNTS_PER_AMP (4095.0f * CURRENT_GAIN * CURRENT_SHUNT_OHM / ADC_REFERENCE_VOLTS)
#define CURRENT_SCALE_VERIFIED 0

/* Current loop in true Amperes and Volts (20 kHz ISR, 50 us). */
#define SERVO_CURRENT_KP        0.30f    /* V/A */
#define SERVO_CURRENT_KI        800.0f    /* V/(A*s) */
#define SERVO_CURRENT_KI_TICK  (SERVO_CURRENT_KI / PWM_FREQUENCY)

/* Speed loop: mechanical RPM -> q-axis current in Amperes, 1 kHz tick. */
#define SERVO_SPEED_KP          0.05f    /* A/RPM */
#define SERVO_SPEED_KI          0.8f     /* A/(RPM*s) */
#define SERVO_SPEED_KI_TICK    (SERVO_SPEED_KI / 1000.0f)
#define SERVO_SPEED_LIMIT_AMPS  0.50f    /* q-axis current limit, nominal A */
#define SERVO_SPEED_INT_AMPS    0.44f    /* speed integrator clamp */

/* Position loop: encoder counts -> speed reference in RPM. */
#define SERVO_POSITION_KP       0.09f
#define SERVO_POSITION_KI       0.0008f  /* RPM per count per 1 ms tick */
#define SERVO_POSITION_KD       0.45f    /* derivative damping: RPM per RPM of speed */

/* Bench limits apply to unfiltered samples, including calibration modes. */
#define VDQ_MAX_VOLTS           0.55f
#define OPEN_LOOP_VOLTS         0.55f
#define OPEN_LOOP_ELECTRICAL_HZ 2.0f
#define OPEN_LOOP_DURATION_MS   3000U
#define QUARTER_LIMIT_AMPS      0.60f    /* Short quarter-turn test only */
#define CURRENT_MAX_AMPS        0.50f
/* Requested q-axis ceiling for the continuous swing only. The current
 * acquisition and protection envelope must pass swing_limits_ok first. */
#define SWING_IQ_LIMIT_AMPS     2.00f
#define ADC_FOLDBACK_COUNTS     550U
#define ADC_SUSTAINED_COUNTS    650U
#define ADC_TRIP_COUNTS         1300U
#define ADC_TEST_TRIP_COUNTS    240U
#define POSITION_AUTOSTART      0

#define DEMO_LOW_RPM            25.0f
#define DEMO_HIGH_RPM           50.0f
#define SERVO_TRIP_RPM          120
#define SERVO_MAX_DELTA         60
#define PWM_FREQUENCY           20000U

#ifndef ENABLE_STALL_TRIP
#define ENABLE_STALL_TRIP 1
#endif

#if MOTOR_POLE_PAIRS < 1 || MOTOR_POLE_PAIRS > 255 || (ENCODER_DIRECTION != 1 && ENCODER_DIRECTION != -1)
#error "Invalid pole-pair count or encoder direction"
#endif
#if OPEN_LOOP_DURATION_MS < 1500 || OPEN_LOOP_DURATION_MS > 5000
#error "Open-loop test must be between 1.5 and 5 seconds"
#endif
#endif
