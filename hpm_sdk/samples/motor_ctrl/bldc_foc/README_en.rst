.. _bldc_foc_control:

HPM5E31MC cascaded motor control with MT6816 feedback
===================================================

The MT6816 on SPI1 supplies mechanical angle and position to the software FOC
controller, replacing the ABZ/QEI input. The default build boots in ``OFF``
with all six driver inputs low. PWM0 keeps the ADC and encoder sampling active.
Only an explicit command connects the bridge. All six PWM compare shadow
registers are initialized to a neutral 50% duty to avoid a current glitch on
the first bridge connection.

Connections and acquisition
---------------------------

- SPI1 uses PC10 for SCLK, PC11 for CS, PC12 for MISO and PC13 for MOSI.
  At 2 MHz in mode 3, chained interrupts read ``0x83`` and ``0x84``.
  Every 50 microseconds the controller consumes the previous complete pair.
  Only words with a valid magnet flag and even parity update the angle.
  Position accumulates signed, wrap-corrected increments at 16384 counts per turn.
- The tested FT2232 connection uses PC09 as board TX and PC08 as board RX
  with a common ground. Timer-triggered GPIO DMA implements the console.
  Use 115200 baud, 8N1, no flow control. This setup uses COM6.
  The board reports status every 100 ms.

Low-speed calibration build
---------------------------

The board boots OFF. Check idle and offset on COM6 (115200 8N1) after one second at rest.
Terminate commands with CR. A single ! stops the drive. Use a secured unloaded motor and a
current-limited supply. Keep CURRENT_SCALE_VERIFIED=0 until independently calibrated.

- The nominal scale is 992.7 counts/A (40 milliohm, gain 20, 12 bits, 3.3 V).
  Supply input current and commanded voltage cannot establish phase current.
  Each channel has its own zero. bus_sample is synchronous with PWM and p_cmd_mW estimates command power.
- neutral applies a zero vector for 100 ms. pair checks nominal d-axis steps up to +/-180 mA.
  plus19 and minus19 run for 3 s at +/-18.75 rpm with a nominal 0.50 A reference limit.
  Current PI runs at 20 kHz with Kp=0.30, Ki=800 and a 0.55 V vector limit.
- scan15/back15 and encscan/encback acquire two turns per command at 15 and 18.75 rpm.
  After stopping, SCAN reports 513 raw samples and VECTOR reports integrated d/q per electrical cycle.
  The midpoint of the two current-vector angles shifted from +14.65 degrees at 186 degrees
  to -0.11 degrees at 200.65 degrees at the other speed. This assumes symmetric drag.
  Recalibrate after changing the magnet or wiring. The align command overrides the runtime offset.
- Run tests/encoder_calibration.py to replay tests/measurements and check wrap and monotonicity.
  Use --generate to regenerate src/encoder_table.inc before rebuilding. MT6816_COMPENSATE=0 disables it.
  The commanded field provides a relative reference only. The 16th harmonic remains uncompensated.
  A low-speed pause occurred in plus19_test. The final plus19_final and minus19_test runs completed
  with residual speed ripple.

Continuous position swing
-------------------------

- ``swing?`` reports the interlock state without starting motion. ``swing`` requests a 2.00 A
  q-axis ceiling. Only a calibrated and compatible sensing and protection configuration can start
  from rest. BLOCKED leaves outputs off. The separate ``quarter`` command still runs once at 0.60 A.
- After 0.5 s at the initial position the reference reaches +90 degrees in 1.25 s, then swings
  between +/-90 degrees every 5 s with no dwell. Each tracked half-cycle renews the watchdog
  deadline. The origin remains fixed. Use ! or stop to disconnect drive outputs.
- On this board the 1986 counts required exceed the 1300-count trip threshold. See
  ``tests/measurements/swing_preflight.txt``. Only the stationary preflight ran on the board.
  Check linear sensing range, phase-current calibration and continuous thermal ratings before load tests.
- Build ``cc -Isrc tests/swing_test.c -o swing_test`` for a standalone 100-cycle trajectory,
  limiter and interlock test. Exit code zero indicates success. The test has no motor or load model.

Short friction-load check
-------------------------

``rock`` requests two strokes from 0 to +10 degrees relative to the start in at most 3.05 s.
It uses the 0.60 A quarter-test reference ceiling and stops on travel, tracking or speed faults
without retrying. Both loaded tests stopped with fault=6. See tests/measurements/friction_*.txt.
ADC conversion is configured for 16 bits. FOC shifts by four and uses 12-bit counts for offsets,
current conversion and protection thresholds.

See ``tests/pwm_adc/README.md`` for the standalone PWM/ADC tests, startup calibration and read-only diagnostics.
