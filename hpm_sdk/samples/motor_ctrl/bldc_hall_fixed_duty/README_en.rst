.. _bldc_hall_fixed_duty:

Hall-commutated fixed-duty BLDC/PMSM sample (no speed loop)
===========================================================

Overview
--------

Derived from the verified phase/Hall mapping of ``bldc_open_loop`` for **hpm5e31mc**.
It uses **Hall-sensor six-step commutation, fixed PWM duty cycle, automatic forward/reverse alternation every 10 seconds, and no speed PI loop**.

- Commutation switches immediately on Hall edges read from PB30 (HALL_U), PB31 (HALL_V) and PB29 (HALL_W).
- Duty stays fixed while running, so duty directly sets phase voltage/current and therefore torque; speed rises or falls with load.
- **The motor starts automatically right after reset/flash**: runs in the ``MOTOR_DIR`` direction for ``MOTOR_TOGGLE_MS`` (default 10 s), then reverses for another 10 s, repeating indefinitely.

User macros
-----------

Edit the top of ``src/bldc_hall_fixed_duty.c`` (``USER PARAMETERS`` block), then rebuild and flash:

.. code-block:: c

   #define MOTOR_DUTY_PCT        (15U)   /* Fixed duty in percent, 2..40 (larger = more torque/current) */
   #define MOTOR_DIR             (1)     /* Initial direction: 1 = forward first, -1 = reverse first */
   #define MOTOR_TOGGLE_MS       (10000U) /* Duration of each direction in ms, default 10000 = 10 s */

Both macros are range-checked at compile time.

Hardware and serial port
------------------------

- PWM0: UH/UL = PD00/PD01, VH/VL = PD02/PD03, WH/WL = PD04/PD05 (20 kHz PWM to CN41 U/V/W, 24 V DC bus).
- Hall: PB30/PB31/PB29 (CN5 pins 2/3/4). QEI1 UVW is also initialized.
- Debug UART: UART2 at 115200-8-N-1.

Hall commutation table (measured on hpm5e31mc)
---------------------------------------------

Holding steps 0..5 (``U+V- / U+W- / V+W- / V+U- / W+U- / W+V-``) settles the rotor at Hall codes ``1 / 5 / 4 / 6 / 2 / 3``.
A separate 5-degree 3-phase sinusoidal field scan measured all six Hall sectors to be 60 deg wide with forward Hall order ``1 -> 5 -> 4 -> 6 -> 2 -> 3 -> 1``, and found that the equilibrium vector angle of step k sits only ~5 deg above the lower edge of its Hall sector (beta ~ 5 deg, not the idealized 30 deg).

Hall-indexed commutation tables (index 0..7 = Hall code, value = step index):

.. code-block:: c

   static const int8_t s_hall_to_step_fwd[8] = { -1, 2, 0, 1, 4, 3, 5, -1 }; /* Hall h_k -> step k+2 */
   static const int8_t s_hall_to_step_rev[8] = { -1, 5, 3, 4, 1, 0, 2, -1 }; /* Hall h_k -> step k-1 */

- Forward direction: Hall sequence ``1 -> 5 -> 4 -> 6 -> 2 -> 3 -> 1``; Hall ``1 / 5 / 4 / 6 / 2 / 3`` energizes step ``2 / 3 / 4 / 5 / 0 / 1`` (``V+W- / V+U- / W+U- / W+V- / U+V- / U+W-``). Torque angle stays in **65..125 deg** across each sector. Using step k+1 here would drop torque angle to **5..65 deg** because of beta ~ 5 deg, causing near-zero torque right before each commutation and a stepper-like jerking sound.
- Reverse direction: Hall sequence ``1 -> 3 -> 2 -> 6 -> 4 -> 5 -> 1``; Hall ``1 / 5 / 4 / 6 / 2 / 3`` energizes step ``5 / 3 / 4 / 1 / 0 / 2``, giving torque angle **55..115 deg**.
- If invalid Hall ``000`` or ``111`` persists longer than ``HALL_INVALID_TIMEOUT_US`` (default 5 ms), all bridge switches are forced OFF until a valid Hall code stabilizes.

Hall debounce (filters PWM switching glitches)
----------------------------------------------

PWM switching noise couples onto the pulled-up Hall lines (measured ~88% spurious pin transitions and 3 us ``000`` glitches). Without filtering, those spikes trigger false commutations and rapid off/on bridge cycling that also sound jerky.
The sample applies debounce macros in ``src/bldc_hall_fixed_duty.c``:

- ``HALL_DEBOUNCE_US`` (default 500 us): valid Hall must be stable this long before commutating.
- ``HALL_INVALID_TIMEOUT_US`` (default 5000 us): invalid 000/111 must persist this long before bridge shutdown.

With debounce, ``hall_edge/s`` and ``hall_uvw`` reflect true Hall transitions. Measured on the board at 15% duty after the forward table fix, forward and reverse give matching Hall edge rates (~66.8 vs ~67.2 edges per 200 ms window with equal standard deviation).

.. warning::

   **Motor runs immediately after flashing or reset.** Secure the motor and keep it unloaded before downloading. Fixed duty is open-loop speed control: excessive duty may overspeed or overheat the motor. Start low and raise ``MOTOR_DUTY_PCT`` gradually.

Optional serial test keys (single key, no Enter; do not overwrite macros)
-------------------------------------------------------------------------

- ``s``: stop motor and pause the auto direction cycle (all switches OFF)
- ``a``: resume auto forward/reverse cycle from current direction
- ``r`` / ``b``: run forward / reverse immediately and restart direction timer (auto cycle stays enabled)
- ``+`` / ``-``: runtime duty +/-2% (2..40%)
- ``p``: print status once now
- ``h`` / ``?``: print help

Output format (non-blocking TX, every 200 ms)
---------------------------------------------

.. code-block:: console

   BOOT | hall_uvw=011(code=3) out=V+W- | duty=15% dir=FWD
   SPEED hall_edge/s=246 eHz~=41
   RUN  | hall_uvw=101(code=5) out=V+W- | duty=15% dir=FWD

``eHz`` is an approximate electrical frequency (Hall transitions per second divided by 6). Mechanical RPM is roughly ``eHz * 60 / pole_pairs``.

Project files
-------------

Only the SEGGER Embedded Studio (SES) project and source files are included: ``hpm5e31mc_flash_xip_release/segger_embedded_studio/bldc_hall_fixed_duty_example.emProject`` (no IAR project or build artifacts). Rebuild and download after editing ``MOTOR_DUTY_PCT`` or ``MOTOR_DIR``.
