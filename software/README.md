# Mini Quadruped Robot — Software

Gait computation for a mini quadruped robot (8 micro servos, 2 per leg),
plus the on-robot firmware sketch. The same gait math is used on the PC side
(this C++ code) and on the robot side (Arduino), so behavior verified here
carries over to the hardware.

## Layout

| File | Contents |
|---|---|
| `leg_ik.hpp` / `leg_ik.cpp` | Two-link leg inverse/forward kinematics (hip pitch + knee). Link lengths are parameters (`LegGeometry`). Unreachable targets throw `std::invalid_argument`. |
| `gait.hpp` / `gait.cpp` | Trot gait generator: diagonal leg pairs with 0.5 phase offset, elliptical swing trajectory. Produces one cycle of target angles for 8 servos, with per-leg direction/offset calibration parameters (`GaitConfig`). |
| `tests/test_main.cpp` | Verification binary: FK/IK roundtrips, foot-trajectory continuity, servo angle range and continuity, periodicity, diagonal-pair consistency. |
| `firmware/quadruped_nano/quadruped_nano.ino` | Firmware for Arduino Nano + PCA9685. Compile-verified with arduino-cli (arduino:avr:nano); flashing and on-hardware checks are in `docs/BRINGUP.md`. |
| `Makefile` | Build and test entry points. |

Coordinate conventions are documented in `leg_ik.hpp`: x = forward,
z = downward, angles measured from the straight-down direction, and the
default configuration has the knee pointing backward.

## Build and verify

Requires a C++17 compiler (g++) and make. No external dependencies.

```sh
cd software
make test          # runs C++ checks and the Nano gait trace
make check-params  # verifies firmware constants match the C++ reference
```

`make test` exits with code 0 when every check passes. Tolerances match the
original numeric verification: foot travel per step <= 8 mm, servo change
per step <= 12 deg, all servo commands within [0, 180] deg.

The Nano gait trace runs the sketch with a simulated clock, serial input, and
recorded PWM command values. It checks blend endpoints and intermediate frames,
queued updates, stop and restart, manual commands, and clock rollover.
The [serial mock](../tools/nano_serial_mock.py) can model queued updates and
blend timing when constructed with `track_gait_blend=True` and driven with
`gait_tick(now_ms)`. It also tracks the gait phase clock (`gait_cycle_ms`,
`gait_phase`) and `blend_weight`, adding the 896 ms `2^32 % 1600` offset per
`uint32` wrap as the sketch does, including wraps seen while stopped. Tests can supply a frame with `commanded_angles` to
exercise held-pose snapshots.

## Parameters

Link lengths, stride, step height, hip height, steps per cycle, and the
servo calibration values (center, per-leg direction and offset — the knee
offset defaults to -25 deg) all live in `LegGeometry` (`leg_ik.hpp`) and
`GaitConfig` (`gait.hpp`). After changing parameters, re-run `make test`.
On the real robot, the per-leg direction/offset values are tuned by
measurement; the firmware sketch mirrors the same parameter set.

From the repository root, run `python3 tools/test_gait_boundaries.py` to
exercise the [bring-up guide's `u` limits](../docs/BRINGUP.md).
The serial mock checks acceptance at each endpoint and all eight corners,
and checks that values just outside either end leave the stored parameters
intact. The C++ host model samples a full cycle for the same inputs using
default geometry and calibration, checking foot reachability and finite
servo commands at 400 phases. The bring-up guide covers hardware clearance
and calibrated servo-range checks.

## Servo command rates

Run `make -C software servo-command-rates` from the repository root. The
report gives the sampled minimum and maximum command angle, largest absolute
step between adjacent commands, and that step divided by the nominal update
interval, for each hip and knee on all four legs.

The host C++ gait and IK sample 80 phases from phase zero at the
[Nano sketch's](firmware/quadruped_nano/quadruped_nano.ino) nominal timing
(1,600 ms per cycle, 20 ms per update), including the last-to-first step.
The cases use default geometry and calibration with the default gait
(36 mm stride, 0.5 duty, zero turn) and all eight combinations of the
[documented runtime endpoints](../docs/BRINGUP.md) (10 or 60 mm stride,
0.4 or 0.75 duty, −0.6 or +0.6 turn).

| Joint (all legs at defaults) | Default range (deg) | Default max step (deg) | Default max rate (deg/s) |
| --- | ---: | ---: | ---: |
| Hip | 38.271–69.283 | 1.468 | 73.396 |
| Knee | 122.214–150.593 | 2.349 | 117.459 |

The largest sampled corner step is 8.115 deg (405.747 deg/s) for the
knees on the longer-stride side at 60 mm stride, 0.75 duty, and either
turn endpoint.

These are discrete, steady-gait kinematic command estimates before firmware
angle clamping and PWM conversion. The fixed phase grid omits loop jitter,
other update phase alignments, startup and stop transitions, and mid-cycle
parameter changes. The reported extrema apply to the sampled cases.
Physical speed, tracking under load, and mechanical clearance require
separate measurements.

## Gait command transitions

Run `make -C software gait-transition-jumps` for the maximum absolute
command jump in degrees for each hip and knee. Each row includes the
commands or gait configuration IDs and the cycle times in milliseconds
that produced its maximum. Configurations list stride in mm, duty, and turn.

- Starting with `g` from neutral (`n` or boot) or raw 90° center (`c`) uses
  the phase from `millis() % CYCLE_MS`. The report scans every 1 ms phase
  over a cycle using defaults and all eight documented `u` corners.
- Toggling `g` off holds the last commanded angles, with a zero command
  jump. Sending `n` or `c` while walking stops gait and writes that pose.
  These jumps are measured from the last gait frame.
- A valid `u` stores parameters immediately and uses them on the next gait
  update. While stopped, `u` alone leaves the pose held. While walking,
  the report compares all 72 ordered changes between distinct default or
  corner configurations. `u-same` isolates the parameter change at one
  phase. `u-next` advances 20 ms to model one nominal update, including wrap.

The host model uses stock geometry and calibration, double-precision gait
and IK, and the sketch's 0–180° command clamp. The maxima cover the listed
configurations and timing model. They omit intermediate `u` values, loop
jitter, PWM quantization, and hardware motion under load.

## Gait blend evaluation (prototype)

Run `make -C software gait-blend-eval` to compare a few explicit host-side
blends between two command trajectories: a linear and a smoothstep weight at
200, 500, and 1000 ms, against the unblended `step` baseline. Cases are
neutral to the default gait (`n>d`), neutral to a large-stride gait (`n>L`),
and parameter changes between the default, large (`L`), and small (`S`)
configurations. Blends interpolate clamped servo commands at the 20 ms update
tick, with both trajectories read at the same absolute millisecond phase.

Each row lists the worst per-update command step in degrees over every 1 ms
start phase, plus start and end gaps: the largest difference between the
first blended command and the source trajectory, and between the first
fully-weighted command and the target trajectory. The gaps are zero by
construction for a blend and show the baseline's jump for `step`. `ref` rows
give each gait's own largest one-update step as a reference scale.

A second block of rows starts from held poses other than neutral that the
sketch's serial commands can leave in place, blending to `d` or `L`: `c` (all
servos raw 90), `s0` and `s180` (neutral with channel 1 set to 0 or 180 by
`s 1 <deg>`), and `h0` and `h800` (the frame of gait `d` at 0 or 800 ms, as left
by `g` off). Case names read `<held>><target>`, for example `c>d`. The earlier
rows and model are unchanged. Other `s` combinations and held frames at other
phases are not covered.

This is a kinematic comparison only. It changes no firmware, sets no
acceptance limit, and says nothing about safety, servo tracking, or whether to
adopt a blend.

## Gait tick host probe

Run `make -C software gait-tick-timing` for host-only operation counts and
elapsed time for one gait tick. The tool compiles the actual Nano sketch
against `tests/nano_stubs` and counts calls to `sqrt`, `floor`, `sin`, `cos`,
`acos`, and `atan2`, plus PWM writes, for three modes: `steady`, `pose-blend`
(`g` start from a held pose), and `gait-blend` (`u` change while walking). It
also reports the mean host `loop()` wall time per tick over repeated cycles.

With the default 500 ms blend, a steady tick and a `pose-blend` tick each make
32 counted math calls, while a `gait-blend` tick makes 64 because it evaluates
both the source and target gait. Each mode writes 8 PWM commands per tick.
These counts follow the sketch code and its float leg/IK path; they are not
measurements of AVR instruction counts.

The reported wall time depends on the host compiler, CPU, floating-point
hardware, and measurement noise. It is not Nano/AVR timing, models no I2C,
IMU, servo, or loop-jitter cost, and defines no acceptance limit or pass
criteria. A `micros()` bracket on a real Nano is still required.
