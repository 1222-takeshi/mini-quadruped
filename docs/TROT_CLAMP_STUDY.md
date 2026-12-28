# MuJoCo Trot Target-Clamping Sensitivity Study

This document records a comparison-only sensitivity study of clamping
out-of-range commanded joint targets to the MuJoCo model's joint range via the
opt-in `--clamp-targets` flag in
[mujoco_feasibility.py](../tools/mujoco_feasibility.py).

> **Scope and disclaimers:** All figures below are **comparison numbers from an
> assumed-limits simulation model** (unmeasured actuator gains `kp = 1.0`
> N m/rad, `kv = 0.03` N m s/rad, assumed force limit `0.177` N m, assumed
> contact parameters, estimated masses, and uniform-box inertias, as documented
> in [PHYSICS_SIM_FEASIBILITY.md](PHYSICS_SIM_FEASIBILITY.md) and
> [TROT_DIAGNOSIS.md](TROT_DIAGNOSIS.md)). They are **not a walking success
> claim** and **not pass/fail criteria**. **The firmware gait itself
> ([gait.cpp](../software/gait.cpp) and the Arduino Nano sketch) is completely
> unchanged.**

## Background

The recorded baseline run in
[mujoco_feasibility_result.json](../simulation/mujoco_feasibility_result.json)
(documented in [PHYSICS_SIM_FEASIBILITY.md](PHYSICS_SIM_FEASIBILITY.md) and
[TROT_DIAGNOSIS.md](TROT_DIAGNOSIS.md)) reports both
`targets_outside_joint_range: true` and
`fraction_steps_with_saturated_actuator: 0.939706` (93.97% of steps), with the
model ending inverted (`final_tilt_deg: 179.83 deg`).

In [mini_quadruped.xml](../simulation/mini_quadruped.xml), the four hip joints
have range `[-0.902335223, -0.361283155]` rad and the four knee joints have
range `[0.998328332, 1.49400184]` rad (the URDF servo range rounded to 0.1 deg).
In the unmodified C++ trot trajectory, each hip reaches `-0.902841046` rad on
one sample per cycle, exceeding the lower hip limit by `5.058e-4` rad
(`~0.029 deg`), while all four knees and row 0 stay within range.

To test whether those out-of-range joint targets drive the saturation or fall
in this MuJoCo setup, [mujoco_feasibility.py](../tools/mujoco_feasibility.py)
now provides an opt-in `--clamp-targets` flag that clamps each commanded joint
target to `[jnt_range[:, 0], jnt_range[:, 1]]` immediately before writing
`data.ctrl[:]`. Without `--clamp-targets`, runner behaviour and the summary JSON
are byte-identical to the baseline, and the result JSON schema gains no new
required fields (clamp counts are printed to stdout only when `--clamp-targets`
is enabled).

## Run Setup

Both variants were executed against the same committed model
[mini_quadruped.xml](../simulation/mini_quadruped.xml) and unmodified host gait
[gait.cpp](../software/gait.cpp) (`hip_height_mm = 95.0`, `stride_mm = 36.0`,
`duty = 0.5`, `knee_offset_deg = -25.0`, `steps_per_cycle = 40`,
`settle_s = 0.5`, `cycle_s = 1.6`, `cycles = 5`, `timestep_s = 0.0005`,
17,000 steps) in MuJoCo `4.2.0` (`numpy 2.5.5`), with `--timeseries` enabled
for both runs:

- **Default variant:** `python3 tools/mujoco_feasibility.py --timeseries default.jsonl`
  (summary JSON matched the committed
  [mujoco_feasibility_result.json](../simulation/mujoco_feasibility_result.json)
  byte-for-byte; committed baseline file was left unchanged).
- **Clamped variant:** `python3 tools/mujoco_feasibility.py --clamp-targets --timeseries clamped.jsonl`
  (reported `clamped_steps=170/17000`, `clamped_joint_commands=340`,
  `max_clamp_delta_rad=0.000505822547`).

## Comparison Results (Default vs Clamped)

All steps completed (`17,000 / 17,000`) with `step_error: null` and
`nan_or_inf_state: false` in both variants.

| Metric | Default (unclamped) | Clamped (`--clamp-targets`) | Delta (clamped - default) |
|---|---:|---:|---:|
| Final tilt (`final_tilt_deg`) | 179.83 deg (`179.826945`) | 179.93 deg (`179.930988`) | +0.10 deg (`+0.104044`) |
| Final base height (`final_base_height_m`) | 0.0501 m (`0.050073`) | 0.0501 m (`0.050128`) | +0.0001 m (`+0.000055`) |
| Saturation fraction (`fraction_steps_with_saturated_actuator`) | 93.97% (`0.939706`, 15,975 / 17,000) | 93.98% (`0.939765`, 15,976 / 17,000) | +0.01 pp (`+1` step) |
| Max joint tracking error (`max_joint_tracking_error_rad`) | 0.2470 rad (`0.247033`) | 0.2530 rad (`0.252992`) | +0.0060 rad (`+0.005959`) |
| First step with `tilt_deg > 45` (time series) | step `2063` (`time_s = 1.0320 s`, tilt `45.02 deg`) | step `2120` (`time_s = 1.0605 s`, tilt `45.01 deg`) | +57 steps (`+0.0285 s`) |
| First step with `tilt_deg > 90` (time series) | step `2245` (`time_s = 1.1230 s`, tilt `90.08 deg`) | step `2311` (`time_s = 1.1560 s`, tilt `90.16 deg`) | +66 steps (`+0.0330 s`) |

Additional time-series context from the same two runs:

- **Clamping activity (`--clamp-targets` only):** Clamping engaged on `170` of
  `17,000` steps (`1.00%`), affecting `340` individual joint commands (`85`
  steps on each of `FL_hip`, `FR_hip`, `RL_hip`, and `RR_hip`; `0` steps on all
  four knees), with a maximum adjustment of `0.000505822547` rad
  (`~0.0290 deg`).
- **First divergence between runs:** Both time series are identical through step
  `1472`. The first clamped command occurs at step `1473` (post-step
  `time_s = 0.7370 s`, `0.237 s` into gait cycle 1) when `FR_hip` and `RL_hip`
  first dip below `-0.902335223` rad.
- **Event order relative to saturation and foot contact:** In both variants,
  actuator saturation first appears during the hold phase at step `139`
  (`4` saturated hold steps) and resumes in the gait phase at step `1025`
  (`time_s = 0.5130 s`)—`448` steps (`0.224 s`) **before** any commanded target
  first goes out of range at step `1473`. In both variants, all `29` steps with
  at least one foot in floor contact occur during the hold phase (`0` foot-floor
  contact steps during the gait phase; `foot_contact_count_mean = 0.005294`).

## Interpretation and Limitations

1. **Out-of-range targets are not the primary driver of the simulated fall or
   saturation.** Clamping the `~5.06e-4` rad (`~0.029 deg`) hip lower-bound
   excursions slightly delays the `> 45 deg` and `> 90 deg` tilt crossings by
   `57` and `66` steps (`0.0285 s` and `0.0330 s`), respectively, but leaves
   the qualitative outcome unchanged: the model still saturates in `93.98%` of
   steps (beginning `448` steps before the first clamped command), reaches a
   slightly larger peak tracking error (`0.2530` vs `0.2470` rad), and ends
   inverted (`179.93 deg`) at `0.0501 m` base height.
2. **Assumed-limits simulation only:** Because actuator gains, force limit
   (`0.177` N m), contact geometry/friction, and link inertias are unmeasured
   assumptions (and servo lag, velocity limits, joint damping, and joint
   friction are unmodeled), these comparison numbers apply only to this MuJoCo
   configuration and make no claim about physical hardware behaviour.
3. **No firmware change and no pass/fail verdict:** The firmware gait
   ([gait.cpp](../software/gait.cpp)) is unmodified, and no metric in this
   comparison is used as a pass/fail criterion.

## Reproduce

```
python3 -m venv .venv && .venv/bin/pip install mujoco numpy
.venv/bin/python tools/mujoco_feasibility.py --timeseries PATH_DEFAULT
.venv/bin/python tools/mujoco_feasibility.py --clamp-targets --timeseries PATH_CLAMPED
python3 tools/test_mujoco_feasibility.py
```
