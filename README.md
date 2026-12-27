# mini-quadruped

Japanese: [docs/README.ja.md](docs/README.ja.md)

A mini quadruped walking robot: 8 metal-gear micro servos (MG90S class),
two per leg, driven by an Arduino Nano (clone) through a PCA9685 PWM
driver. A trot gait comes first. It is a miniature nod to a transformable
hexapod robot from the author's graduate research.

## Documentation

- [docs/PRINT_PACKAGE.md](docs/PRINT_PACKAGE.md) - print list and FlashPrint settings (Japanese).
- [docs/PRINT_PACKAGE_EN.md](docs/PRINT_PACKAGE_EN.md) - holiday print package English summary.
- [docs/ASSEMBLY_STEPS.md](docs/ASSEMBLY_STEPS.md) - holiday assembly steps (Japanese).
- [docs/ASSEMBLY.md](docs/ASSEMBLY.md) - frame print and assembly guide.
- [docs/BRINGUP.md](docs/BRINGUP.md) - power rules, bring-up, calibration, and bench test procedures.
- [docs/CAD_V1_MEASUREMENTS.md](docs/CAD_V1_MEASUREMENTS.md) - MG90S measurement checklist for CAD v1 (Japanese).
- [docs/MIXED_SERVO_REHEARSAL.md](docs/MIXED_SERVO_REHEARSAL.md) - mixed-servo rehearsal record template (Japanese).
- [docs/SESSION1.md](docs/SESSION1.md) - Session 1 hardware runbook (arrival inspection to first stand).
- [docs/POSTURE.md](docs/POSTURE.md) - MPU-6050 posture evaluation plan.
- [docs/LARGE_QUADRUPED.md](docs/LARGE_QUADRUPED.md) - dog-scale large quadruped concept and rough design.

## Hardware

| Role | Part |
|---|---|
| Legs | MG90S-class servos x8 (hip pitch + knee per leg) |
| PWM driver | PCA9685 16ch (I2C) |
| Controller | Arduino Nano (clone) |
| Frame | 3D printed (FLASHFORGE Adventurer 3, 150 x 150 x 150 mm) |

## Repository layout

- `software/leg_ik.*` - two-link leg inverse/forward kinematics (C++17).
- `software/gait.*` - trot gait generator (diagonal pairs, elliptical
  swing trajectory, straight stance phase).
- `software/tests/` - verification binary: IK round-trip, foot trajectory
  continuity, servo angle ranges, cycle continuity. Run with `make test`.
- `software/firmware/` - Arduino Nano firmware skeleton sharing the gait
  parameters with the C++ reference.
- `profile/mini_quadruped_profile.json` - versioned individual robot
  profile v1 (measured geometry, per-leg servo calibration, mass, power,
  and board inventory with provenance; validated by `tools/check_profile.py`,
  documented in `docs/INDIVIDUAL_PROFILE.md`).
- `tools/session_runner.py` - one-command session runner (R5) for dry-run
  rehearsal against `tools/nano_serial_mock.py` + `tools/hils_log.py` and
  guarded real serial sessions (sample plan: `session_plans/sample_session1.json`,
  operator flow: `docs/SESSION_RUNNER.md`).
- `docs/PLAN.md` - design plan. `ROADMAP.md` - development roadmap.
- `CONTRIBUTING.md` - development process (roadmap -> issues -> TDD ->
  small PRs -> review -> merge).

## Status

Kinematics and gait are implemented and verified numerically off-hardware
(all checks pass, matching the reference values). Waiting for servos;
frame design and firmware bring-up are next on the roadmap.
