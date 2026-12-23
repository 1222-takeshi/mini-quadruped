# Dynamics scenario runner (R4)

`tools/dynamics_scenario_runner.py` evaluates the scenarios in
`simulation/scenarios/` against `simulation/dynamics_params.json` and the host
gait model parameters from `software/leg_ik.hpp` and `software/gait.hpp`.

> **Important: NOT a physics engine.**
> This tool is a deterministic **kinematic-plus-effects approximation**. It
> does not integrate rigid-body dynamics, contact impulse equations, ground
> compliance, or closed-loop balance control. It defines **no pass/fail
> criteria** and must not be interpreted as proof of hardware stability,
> traction, or torque safety.

## Inputs

- `simulation/dynamics_params.json` — parameter records with `status` and
  `provenance`. Structure and `unmeasured` (`null`) invariants are validated
  before running.
- `simulation/scenarios/` — scenario JSON files validated with the M1 contract
  in `tools/check_dynamics_inputs.py` (pass-criteria keys and `measured` status
  are rejected).
- Host gait defaults loaded directly from `software/leg_ik.hpp` (`l1`, `l2`)
  and `software/gait.hpp` (`hip_height`, `elbow_sign`, `phase_offset`,
  `servo_center`, `hip_dir`, `knee_dir`, `hip_offset`, `knee_offset`).

## Approximation model

Every scenario is stepped deterministically on the grid
`dt = cycle_period_s / steps_per_cycle` for
`N = floor(duration_s / dt)` intervals (`N + 1` samples, `t_k = k * dt`).
When `duration_s < dt`, `N = 0` (`1` initial sample at `t = 0`) and zero motion
beyond the requested duration is reported.

### 1. Commanded foot trajectories and servo commands

At each sample `k`, `base_phase = (k % steps_per_cycle) / steps_per_cycle`
(matching host per-cycle indexing so duty-boundary samples stay consistent
across repeated cycles). For each leg
`j` (`FL`, `FR`, `RL`, `RR`), the runner reproduces `quadruped::foot_position`,
`quadruped::inverse_kinematics`, and `quadruped::to_servo_angles` from
`software/gait.cpp` and `software/leg_ik.cpp`:

- Left legs (`FL`, `RL`) scale stride by `(1 - turn)`; right legs (`FR`, `RR`)
  scale stride by `(1 + turn)`.
- Stance (`u < duty`) sweeps linearly from `+stride/2` to `-stride/2` at
  `z = hip_height`; swing (`u >= duty`) follows the upper half-ellipse of
  height `step_height`.
- IK converts `(x_cmd, z_cmd)` to joint angles `(a1, a2)`, then calibration
  parameters convert joint angles to 8 servo command angles in degrees.

### 2. Voltage scaling

Using the scenario supply voltage `V = supply.voltage_v` and the documented
references (`V_nom = 6.0 V` from `simulation/scenarios/gait_straight.json`,
`V_ref_effort = 4.8 V` from `simulation/dynamics_params.json` and
`docs/FRAME_DESIGN.md`):

- `voltage_scale = V / 6.0`
- Effective servo velocity limit (when `servo_velocity_limit` is not `null`):
  `v_max_eff = servo_velocity_limit * voltage_scale`
- Effective servo effort limit (when `servo_effort_limit` is not `null`):
  `effort_max_eff = servo_effort_limit * (V / 4.8)`
- Effective first-order servo lag time constant:
  `tau_eff = lag_time_constant_s / voltage_scale` when `lag_time_constant_s > 0`,
  else `0`.

### 3. First-order servo lag and slew-rate limit

Starting from `theta_actual[0] = theta_cmd[0]`, each step applies an exact
discrete first-order exponential lag followed by the voltage-scaled velocity
clamp (when `servo_velocity_limit` is modelled):

- `alpha = 1 - exp(-dt / tau_eff)` for `tau_eff > 0` (else `alpha = 1`)
- `theta_filtered = theta_actual[k - 1] + alpha * (theta_cmd[k] - theta_actual[k - 1])`
- `delta = clamp(theta_filtered - theta_actual[k - 1], -v_max_eff * dt, +v_max_eff * dt)`
- `theta_actual[k] = theta_actual[k - 1] + delta`

Lag error per servo is `|theta_cmd - theta_actual|` (summarised as peak and RMS
degrees). Actual foot positions `(x_act, z_act)` are recovered from
`theta_actual` via the inverse calibration map and forward kinematics.

### 4. Friction-limited foot slip estimate

Each step interval `[t_{k-1}, t_k]` is split at any stance/swing phase
boundaries (`0` and `duty` mod `1`) crossed by leg `j`, so only stance
sub-intervals contribute to slip accounting (the final stance segment ending at
liftoff is included, and the final swing segment ending at touchdown is
excluded). For each stance sub-interval `[a, b]` of duration `dt_sub`, horizontal
foot velocity and grid-scale acceleration are:

- `v_x = (x_act(b) - x_act(a)) / dt_sub`
- `a_x = (v_x - v_x_prev) / dt`

The conservative dimensionless traction ratio combining geometric leg thrust
and stance horizontal acceleration demand is:

- `mu_req = |x_act(b)| / z_act(b) + |a_x| / g` (with `g = 9.80665 m/s^2`)

Against the scenario surface friction coefficient `mu = surface.friction_coefficient`:

- If `mu = 0`: `slip_fraction = 1` whenever `|x_act(b) - x_act(a)| > 0`.
- Otherwise, if `mu_req <= mu`: estimated sub-interval slip is `0`.
- Otherwise (`mu_req > mu`): `slip_fraction = 1 - mu / mu_req` and
  `ds_slip = slip_fraction * |x_act(b) - x_act(a)|`.

This bounds slip between `0` (within the friction cone) and `100%` of stance
foot travel (`mu = 0`, frictionless surface — exactly `stride_mm` per leg over
one zero-lag cycle) and increases monotonically as `mu` decreases.

### 5. Quasi-static stance torque estimate

When `link_mass` is not `null`, total mass `m_total = base_link + 4 * (leg_upper + leg_lower)`
is divided equally across the `n_stance` stance legs (`F_n = m_total * g / n_stance`)
to report peak quasi-static hip/knee torque (`F_n * |x_act|`,
`F_n * L2 * |sin(a1_act + a2_act)|`) and its ratio to `effort_max_eff`.

## Handling unmeasured parameters

Parameters with `status: "unmeasured"` and `value: null` in
`simulation/dynamics_params.json` are **never** replaced with invented numbers.
They remain `null` in structured outputs and emit explicit `not modelled` notes:

| Parameter | Handling when `null` (`unmeasured`) |
|---|---|
| `joint_damping`, `joint_friction`, `foot_restitution`, `foot_contact_stiffness` | Kept `null`; explicitly listed as `not modelled`. |
| `imu_noise_density` | Kept `null`; explicitly listed as `not modelled` (open-loop gait has no IMU feedback; scenario IMU values are recorded for provenance only). |
| `servo_lag_time_constant`, `foot_friction_coefficient` | Kept `null` as hardware parameters (`not modelled from hardware`); the scenario's tagged sweep value (`placeholder`/`assumption`/`estimate`) is applied instead. |
| `link_mass`, `servo_effort_limit`, `servo_velocity_limit` | If set to `null` in a custom parameter file, dependent torque, effort-utilization, and rate-limit metrics degrade to `null` / `not modelled`. |
| `link_inertia` | Always noted as `not modelled in rigid-body rotational dynamics` because this runner is not a physics engine. |

## Usage

From the repository root:

```sh
python3 tools/dynamics_scenario_runner.py
python3 tools/dynamics_scenario_runner.py --format json
python3 tools/dynamics_scenario_runner.py --scenario gait_straight --scenario servo_lag
python3 tools/dynamics_scenario_runner.py --output-dir /tmp/dynamics_out
```

When `--output-dir` is given, the runner writes deterministic UTF-8 (LF) files:

- `<scenario>.summary.json` and `<scenario>.summary.md` for each scenario
  (max commanded and actual servo steps, lag error, estimated slip distance,
  voltage-scaled limits, per-leg/per-servo breakdowns, and `not modelled` notes)
- `comparison.md` and `comparison.json` combining all scenarios into one table

## Tests

```sh
python3 tools/test_dynamics_scenario_runner.py
```

The test suite verifies host gait header parity and FK/IK round-trips,
determinism, per-effect sensitivity (lag, voltage scaling, rate saturation,
friction slip including `mu = 0`, turning, reverse/non-0.5 duty), unmeasured
parameter degradation to `null` / `not modelled`, and CLI error handling.
