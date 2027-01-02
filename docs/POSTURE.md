# MPU-6050 Posture Evaluation Plan

For Issue #7 (M4). An MPU-6050 module is in stock. This plan fixes
the evaluation method and the go/no-go criteria **before** any
measurement, per CONTRIBUTING (criteria are not loosened after
seeing results). Stabilisation is optional: the robot must first
walk acceptably without it (Issues #5, #6).

## Electrical

- The MPU-6050 shares the I2C bus with the PCA9685. Addresses do
  not conflict: PCA9685 at 0x40, MPU-6050 at 0x68 (AD0 low).
- Most MPU-6050 breakout modules regulate to 3.3 V and tolerate a
  5 V I2C pull-up rail, but confirm the actual module before wiring:
  if it is a bare 3.3 V part, add level shifting or pull the bus up
  to 3.3 V (the PCA9685 accepts 3.3 V logic). Record the module
  variant here when wired.
- Servo leads are a noise source: keep the I2C run short and away
  from the PCA9685 output bundle.

## Mounting

- On the top deck, as close to the body centre as the wiring
  allows, axes aligned with the body (module x forward). Note the
  exact position/orientation in this file when mounted; the filter
  assumes the sensor frame matches the body frame.
- Rigid mount (no foam tape): soft mounting phase-shifts the very
  vibration we need to observe.

## Phases

1. **Sense and log only.** Firmware reads accel/gyro at the gait
   update rate (every 20 ms), runs a complementary filter for
   pitch/roll, and streams the estimates over serial on request.
   No control changes. Verify on the bench: static tilt table
   checks at 0 / +/-15 / +/-30 deg must read within +/-3 deg.
2. **Baseline comparison.** With the robot trotting on the floor
   (the tuned gait from Issue #6), log pitch/roll for 10 runs of
   about 1 m. Record RMS and peak pitch/roll, plus falls/veers
   (shared with the Issue #6 tuning log).
3. **Compensation trial (only if Phase 2 shows a problem worth
   fixing).** Open-loop body-levelling: offset each leg's
   hip_height target by the measured pitch/roll (small gains,
   capped at +/-8 mm). Same 10-run protocol.

## Go / no-go criteria (fixed in advance)

- **Adopt sensing permanently** if Phase 1 passes the tilt checks:
  the logs are useful for tuning regardless of stabilisation.
- **Adopt compensation** only if, versus the Phase 2 baseline, it
  reduces pitch+roll RMS by at least 30% **and** does not increase
  falls/veers over the 10 runs. Otherwise keep sensing for logging
  only and close Issue #7 as evaluated/no-adopt.
- **Stop condition:** if I2C traffic to the MPU-6050 measurably
  disturbs servo updates (jitter or missed steps on the bench),
  drop to logging at 5 Hz; if it still disturbs, abandon the shared
  bus and close as no-adopt with the reason recorded.

## Resource budget

See [BRINGUP.md](BRINGUP.md#nano-compile-size) for the measured Flash and
static SRAM use of the Nano sketch with MPU-6050 support. The MPU-6050
driver and filter must fit in roughly +15% flash; if not, logging moves
to a build-time option rather than growing the default firmware.

## Simulation-only comparison

`docs/POSTURE_RESPONSE_EVAL.md` describes a host-side comparison of open-loop
trot against a simple tilt compensation on synthetic disturbances. It is an
approximation with no pass/fail criteria and does not change the go/no-go
criteria above; firmware changes wait for real posture data.

## Posture log statistics

`software/tools/posture_log_stats.py` summarises posture samples from serial logs. For each log file it counts the valid posture lines and reports pitch and roll statistics derived from those lines.

**Usage**

```sh
python3 software/tools/posture_log_stats.py software/tools/sample_posture_log.txt
```

To compare a baseline log with an optional second file (a trial log):

```sh
python3 software/tools/posture_log_stats.py software/tools/sample_posture_log.txt software/tools/sample_posture_log.txt
```

**Input format**

Each posture line has four whitespace-separated fields:

```
P <pitch_deg> R <roll_deg>
```

For example, `P 1.00 R -2.00`. A line is counted only if it has exactly four fields, the first field is `P`, the third field is `R`, and the second and fourth fields parse as finite numbers. All other lines are skipped.

**Output**

For one file the tool prints five lines:

```
Sample count: 12
Pitch RMS: 2.160 deg
Roll RMS: 4.320 deg
Peak |pitch|: 3.000 deg
Peak |roll|: 6.000 deg
```

- `Sample count:` is the number of counted posture lines.
- `Pitch RMS:` is the square root of the sum of the squared pitch values divided by the sample count, printed to three decimal places.
- `Roll RMS:` is the square root of the sum of the squared roll values divided by the sample count, printed to three decimal places.
- `Peak |pitch|:` is the largest absolute pitch value among the counted lines, printed to three decimal places.
- `Peak |roll|:` is the largest absolute roll value among the counted lines, printed to three decimal places.

For two files (baseline and trial) the tool prints the baseline block prefixed with `Baseline (<baseline>)`, a blank line and the trial block prefixed with `Trial (<trial>)`, and a blank line followed by two comparison lines:

```
Baseline (software/tools/sample_posture_log.txt)
Sample count: 12
Pitch RMS: 2.160 deg
Roll RMS: 4.320 deg
Peak |pitch|: 3.000 deg
Peak |roll|: 6.000 deg

Trial (software/tools/sample_posture_log.txt)
Sample count: 12
Pitch RMS: 2.160 deg
Roll RMS: 4.320 deg
Peak |pitch|: 3.000 deg
Peak |roll|: 6.000 deg

Pitch RMS change: +0.00%
Roll RMS change: +0.00%
```

- `Pitch RMS change:` and `Roll RMS change:` each report `(trial_rms - baseline_rms) / baseline_rms * 100` computed from the unrounded RMS values for that axis, printed with a leading `+` or `-` sign to two decimal places followed by `%`.
- When a baseline axis RMS is zero, that axis reports `undefined (baseline RMS is zero)` (the other axis still reports its percentage change if its baseline RMS is non-zero).

If an input file cannot be read or contains no counted posture lines (in either single-file or two-file mode), the tool exits with an error and prints no statistics.
