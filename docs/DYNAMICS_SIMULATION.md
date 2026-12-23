# Dynamics simulation foundation (M1)

This is the input contract for a future dynamics simulation of the mini
quadruped. It defines what is recorded and validated. It does not run a
simulation.

## Current limits

- `mini_quadruped.urdf` is a **kinematics-only** model. `tools/check_urdf.py`
  checks neutral-stance geometry against the C++ IK; nothing checks motion,
  loads or contact.
- Link masses are estimates (midpoints of the budget in
  `docs/FRAME_DESIGN.md`). Inertias are derived from uniform boxes, not CAD
  mass properties or measurement.
- Joint damping and friction, foot friction, restitution and stiffness, servo
  lag and IMU noise are **unmeasured**. They are recorded as `null` and are
  deliberately absent from the URDF, because a zero would claim a measurement.
- The servo effort and velocity limits are assumptions from typical MG90S
  data. Clone servos may differ.
- There are **no pass criteria**. Nothing here says a gait is stable, fast or
  within torque limits, and the validators must not be read that way.

## Parameter records

`simulation/dynamics_params.json` holds one record per parameter with
`value`, `unit`, `status` and `provenance`.

| status | meaning |
|---|---|
| `estimate` | from a documented budget or estimate |
| `derived` | computed from other recorded values by a stated model |
| `assumption` | taken from typical data, not checked on this hardware |
| `unmeasured` | unknown; `value` must be `null` |

`measured` is not accepted yet. Add it, with a measurement record as
provenance, together with the first real measurement.

## Scenario schema

Each file in `simulation/scenarios/` is one scenario (`schema_version` 1,
`name` equal to the file name stem). Sections:

- `gait`: `stride_mm`, `step_height_mm`, `duty`, `steps_per_cycle`,
  `direction` (±1), `turn` (-1..1, as `GaitConfig::turn`), `cycle_period_s`.
  Defaults mirror `software/gait.hpp` and `CYCLE_MS` in the Nano firmware.
- `surface.friction_coefficient`, `servo.lag_time_constant_s`,
  `supply.voltage_v`, `imu.gyro_noise_rad_s`, `imu.accel_noise_m_s2`.
  Each section carries a `status` of `placeholder`, `assumption` or
  `estimate`.

The sample scenarios (`gait_straight`, `gait_turn_left`, `friction_low`,
`servo_lag`, `voltage_low`, `imu_noise`) change one axis from the
`gait_straight` baseline. Their non-gait numbers are arbitrary sweep points
for exercising a future simulator, not measurements. A scenario may not
contain pass criteria; unknown keys are rejected.

## Checks

```sh
python3 tools/make_urdf.py
python3 tools/check_dynamics_inputs.py
python3 tools/test_check_dynamics_inputs.py
```

The validator checks record structure and status/value consistency, URDF
masses and inertias against the records (positive, triangle inequality, total
within the 300-360 g budget), that unmeasured dynamics are absent from the
URDF, scenario ranges, and that the samples cover turn, friction, servo lag,
voltage and IMU noise. CI runs both commands.

## Scenario runner (R4)

`tools/dynamics_scenario_runner.py` builds a deterministic
**kinematic-plus-effects approximation (NOT a physics engine)** on top of
`simulation/dynamics_params.json`, `simulation/scenarios/`, and the host gait
model in `software/leg_ik.hpp` / `software/gait.hpp`. It applies each
scenario's first-order servo lag, supply voltage scaling, and friction-limited
foot slip approximation while keeping unmeasured parameters as `null` with
explicit `not modelled` notes and no pass criteria. See
[docs/DYNAMICS_SCENARIO_RUNNER.md](DYNAMICS_SCENARIO_RUNNER.md).

```sh
python3 tools/dynamics_scenario_runner.py
python3 tools/test_dynamics_scenario_runner.py
```
