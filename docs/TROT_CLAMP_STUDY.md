# MuJoCo Trot Target-Clamping Sensitivity Study

The host trot trajectory contains hip targets outside the
[MuJoCo model's joint range](../simulation/mini_quadruped.xml). The
[feasibility runner](../tools/mujoco_feasibility.py) can clamp commanded
targets to that range before writing the actuator controls. This study
compares the default run with a run using `--clamp-targets`.

## Run Setup

Both runs used MuJoCo 4.2.0, NumPy 2.5.5, the same
[model](../simulation/mini_quadruped.xml), and the host
[gait](../software/gait.cpp). The summaries record a hip height of 95.0 mm,
a stride of 36.0 mm, a duty factor of 0.5, a knee offset of −25.0 degrees,
and 40 samples per cycle. Each run used a 0.5 s hold and five 1.6 s gait
cycles at a 0.0005 s simulation timestep.

| Variant | Summary JSON | Per-step JSONL |
|---|---|---|
| Default | [default.json](../simulation/clamp_study/default.json) | [default.jsonl](../simulation/clamp_study/default.jsonl) |
| Clamped | [clamped.json](../simulation/clamp_study/clamped.json) | [clamped.jsonl](../simulation/clamp_study/clamped.jsonl) |

Both runs completed all 17,000 requested steps with `step_error: null`
and `nan_or_inf_state: false`.

## Comparison Results

| Metric | Default | Clamped |
|---|---:|---:|
| Final tilt (degrees) | 179.82694478279092 | 179.93098840759734 |
| Final base height (m) | 0.050073249040564254 | 0.05012796637049786 |
| Fraction of steps with a saturated actuator | 0.9397058823529412 | 0.939764705882353 |
| Steps with a saturated actuator | 15,975 | 15,976 |
| Maximum joint tracking error (rad) | 0.24703269733041244 | 0.25299190106859193 |

The crossing rows are the first JSONL records whose `tilt_deg` strictly
exceeds each threshold. The zero-based `step` and post-step `time_s` are
shown as recorded.

| Threshold | Default step | Default time (s) | Default tilt (degrees) | Clamped step | Clamped time (s) | Clamped tilt (degrees) | Delay (steps) |
|---|---:|---:|---:|---:|---:|---:|---:|
| > 45 degrees | 2063 | 1.0319999999999419 | 45.01779984327806 | 2120 | 1.0604999999999387 | 45.01443086591525 | 57 |
| > 90 degrees | 2245 | 1.1229999999999318 | 90.07885028359479 | 2311 | 1.1559999999999282 | 90.16074820392309 | 66 |

The time series first differ at step 1473. In both runs, saturation first
appears at step 139, occurs on four hold steps, and resumes during the gait
phase at step 1025, 448 steps before the first difference between the records.
All 29 steps with foot-floor contact occur during the hold in both runs.
The summaries give a mean foot contact count of `0.005294117647058823`.

## Interpretation and Limitations

Clamping delayed both tilt crossings and increased the peak tracking error.
The model ended inverted in both runs, and the number of saturated steps
increased by one. Saturation was already present before the recorded
trajectories diverged.

These are comparative results for a simulation with assumed actuator gains,
force limits, contact properties, and inertias. See
[PHYSICS_SIM_FEASIBILITY.md](PHYSICS_SIM_FEASIBILITY.md) and
[TROT_DIAGNOSIS.md](TROT_DIAGNOSIS.md) for the model assumptions and their
implications for interpreting the results.

## Reproduce

Run from a clean checkout. The runner writes each summary to
`simulation/mujoco_feasibility_result.json`, so copy it after each run and
restore the tracked baseline at the end.

```sh
python3 -m venv .venv
.venv/bin/python -m pip install mujoco==4.2.0 numpy==2.5.5
out=simulation/clamp_study
.venv/bin/python tools/mujoco_feasibility.py --timeseries "$out/default.jsonl"
cp simulation/mujoco_feasibility_result.json "$out/default.json"
.venv/bin/python tools/mujoco_feasibility.py --clamp-targets --timeseries "$out/clamped.jsonl"
cp simulation/mujoco_feasibility_result.json "$out/clamped.json"
git restore -- simulation/mujoco_feasibility_result.json
```
