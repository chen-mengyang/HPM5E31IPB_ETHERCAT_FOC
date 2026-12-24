.. _bldc_open_loop:

Open-loop six-step PMSM/BLDC test with Hall monitoring
=====================================================

Overview
--------

Derived from ``bldc_block`` for the **hpm5e31mc** board. It forces the motor through a fixed six-step commutation sequence (no Hall feedback in the commutation path) and simultaneously prints the QEI1 UVW Hall position on UART2 (115200-8-N-1) to check Hall phase wiring and sequence.

- PWM0 six pins: UH/UL = PD00/PD01, VH/VL = PD02/PD03, WH/WL = PD04/PD05, 20 kHz center-aligned PWM.
- Each step: active high side chops at the configured duty, active low side is forced ON, the third phase is forced OFF.
- Hall input: QEI1 UVW mode on PB30/PB31/PB29 (CN5 pins 2/3/4).
- Outputs are all OFF after boot until ``r`` or ``b`` is typed.
- ``hall_uvw`` shows the real HALL_U/V/W levels read from PB30/PB31/PB29 via the GPIO input register; ``code=0`` or ``code=7`` is flagged ``INVALID``. ``qei_pos`` is the QEI hardware position register (updated on Hall edges).

Serial commands (single key, no Enter needed)
---------------------------------------------

- ``r``: run forward
- ``b``: run backward
- ``s``: stop (all switches forced OFF)
- ``1``~``6``: hold step 0..5 without auto commutation (static rotor alignment test)
- ``+`` / ``=``: duty +2% (default 12%, range 2-40%)
- ``-`` / ``_``: duty -2%
- ``f``: step faster (-10 ms, default 50 ms, min 5 ms)
- ``w``: step slower (+10 ms, max 1000 ms)
- ``p``: print Hall position once now
- ``h`` or ``?``: show help

Output behavior: Hall pins PB30/PB31/PB29 are polled every ~1 ms and every ``hall_uvw`` change is printed immediately (``HALL`` tag) so no sector is missed; a periodic status line (``RUN`` or ``IDLE``) is printed every 500 ms. Verified Hall sequence on hpm5e31mc: steps 0..5 align the rotor to codes ``1 -> 5 -> 4 -> 6 -> 2 -> 3``.

.. warning::

   Open-loop driving can draw large current if the rotor loses step or stalls. Run with no load first, keep duty low, watch current and be ready to cut the 24 V supply.
