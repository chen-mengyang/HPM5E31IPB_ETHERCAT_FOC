.. _bldc_block:

BLDC trapezoidal six-step control with speed PID loop
=====================================================

Overview
--------

This sample is derived from ``bldc_block`` and implements **Hall-commutated six-step (trapezoidal) BLDC/PMSM speed control with a closed-loop PID** on **hpm5e31mc**, reusing the verified low-level layer from ``bldc_hall_fixed_duty``:

- **Automatic speed-stage profile**: runs an infinite 60 s cycle out of the box — forward for 30 s (10 s per stage: 500 → 1000 → 1500 RPM), then reverse for 30 s (10 s per stage: 500 → 1000 → 1500 RPM).
- Proven PWMV2 shadow-register force commit (unlock/lock, counters 0/1/2 all enabled) and measured Hall-to-step tables (forward step k+2, reverse k-1) for symmetric ~90 deg torque angle.
- 500 us Hall debounce on PB30/PB31/PB29 to reject PWM switching spikes; bridge shutdown if 000/111 persists > 5 ms.
- Speed feedback from debounced Hall edge timestamps (sliding window of up to 6 intervals = 1 electrical cycle) with IIR filtering, reported in mechanical r/s (``MOTOR_POLE_PAIRS = 2`` default, 1 r/s = 60 RPM).
- Positional speed PID at 10 ms period (Kp/Ki/Kd macros), derivative on measurement, integral startup preload ``PID_START_DUTY_PCT`` on start/reversal (integral kept on same-direction stage changes for smooth transitions), integral clamping and output duty limit (``0..DUTY_MAX_PCT``, default 80%).
- Non-blocking UART TX ring buffer (no blocking ``getchar()`` in the control loop).

Configuration macros
--------------------

Edit ``src/bldc_block.c`` top ``USER PARAMETERS`` block and rebuild:

.. code-block:: c

   #define SPEED_TARGET_RPS      (6.0f)    /* Fallback manual target; boot enters stage 0 of auto profile */
   #define MOTOR_DIR             (1)       /* First direction of auto profile: 1 = FWD first, -1 = REV first */
   #define MOTOR_POLE_PAIRS      (2U)      /* Pole pairs (2 for Leadshine BLM57050-1000) */

   #define SPEED_KP              (2.0f)    /* Proportional gain (% duty per r/s) */
   #define SPEED_KI              (6.0f)    /* Integral gain (per second) */
   #define SPEED_KD              (0.0f)    /* Derivative gain (on measurement) */

   #define SPEED_LOOP_PERIOD_US  (10000ULL)/* Speed loop period: 10 ms */
   #define DUTY_MAX_PCT          (80U)     /* Maximum PWM duty limit (%) (1500 RPM needs ~56%) */
   #define PID_START_DUTY_PCT    (14.0f)   /* Integral preload duty (%) on start / direction reversal */

   #define SPEED_STEP_MS         (10000U)  /* Duration per stage (ms); 3 stages = 30 s per direction */
   #define SPEED_RPM_STEP0       (500U)    /* Stage speed 0 (RPM) */
   #define SPEED_RPM_STEP1       (1000U)   /* Stage speed 1 (RPM) */
   #define SPEED_RPM_STEP2       (1500U)   /* Stage speed 2 (RPM) */

.. warning::

   **Motor runs immediately after flashing/reset** (stage 0, 500 RPM in ``MOTOR_DIR`` direction) and switches speed every 10 s and direction every 30 s. Secure the motor unloaded before downloading. Send ``s`` over UART or remove 24 V bus power for emergency stop.

Serial commands (UART2, 115200-8-N-1)
------------------------------------

- **Type a number + Enter**: enter ``manual`` mode and set target speed magnitude in r/s (default range 1~40 r/s, e.g. ``10`` for 10 r/s = 600 RPM, ``0`` to stop).
- Single-key commands (no Enter needed; all except ``p``/``h``/``?`` switch to ``manual`` mode and pause the auto profile):
  - ``+`` / ``-``: manual target speed +/-0.5 r/s
  - ``r`` / ``b``: run forward / reverse manually with current target
  - ``d``: toggle direction manually (keeps speed PID closed loop)
  - ``s``: stop all PWM outputs and pause the auto profile
  - ``a``: re-enable ``auto`` mode and restart immediately from stage 0 (500 RPM) with fresh 10 s timer
  - ``p``: print status now; ``h`` or ``?``: help (does not change mode)

Status line printed every 200 ms (plus an extra ``STG`` line on each stage entry); trailing ``auto``/``manual`` shows the current mode::

   STG  tgt=16.67rps(1000rpm) meas=8.33rps(500rpm) duty=20.90% dir=FWD hall=110(6) out=W+V- auto
   RUN  tgt=16.67rps(1000rpm) meas=16.66rps(999rpm) duty=38.71% dir=FWD hall=101(5) out=V+U- auto

Measured results (unloaded, 24 V bus, full 60 s cycle):

- FWD 500 / 1000 / 1500 RPM: mean 499.82 / 999.51 / 1499.74 RPM, std <= 1.13 RPM, steady duty 20.89% / 38.71% / 56.11%.
- REV 500 / 1000 / 1500 RPM: mean 500.00 / 999.54 / 1500.97 RPM, std <= 1.20 RPM, steady duty 20.76% / 38.13% / 55.00%.
- All stages settle within +/-2% of target in about 1.37~1.80 s (including 1500 RPM forward-to-reverse transitions); stage intervals measured at 10.0 s (+/-25 ms).
