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
make test          # builds tests/test_main and runs all checks
make check-params  # verifies firmware constants match the C++ reference
```

`make test` exits with code 0 when every check passes. Tolerances match the
original numeric verification: foot travel per step <= 8 mm, servo change
per step <= 12 deg, all servo commands within [0, 180] deg.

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
