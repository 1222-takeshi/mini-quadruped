# MuJoCo Servo Force Limit Sensitivity Study

The servo effort limit of 0.177 N·m and the velocity limit of 10 rad/s in
[dynamics_params.json](../simulation/dynamics_params.json) are model assumptions.
This comparison varies only the actuator force limit. The velocity assumption
is outside the scope of the sweep. These are sensitivity numbers only. The
study makes no claim about walking success and assigns no pass/fail judgement.

## Runs

The baseline is the committed default from the [target-clamping study](TROT_CLAMP_STUDY.md).
The variant uses `--servo-limit-scale 2.0` to set the force bounds of each
actuator to ±0.354 N·m for the run. Both runs use unclamped targets, MuJoCo 4.2.0,
NumPy 2.5.5, a 0.0005 s timestep, a 0.5 s hold, and five 1.6 s gait cycles.
Both completed all 17,000 steps without a recorded step error or non-finite state.

| Scale | Summary | Time series |
|---|---|---|
| 1.0 (recorded default) | [JSON](../simulation/clamp_study/default.json) | [JSONL](../simulation/clamp_study/default.jsonl) |
| 2.0 | [JSON](../simulation/servo_limit_study/scaled_2x.json) | [JSONL](../simulation/servo_limit_study/scaled_2x.jsonl) |

## Comparison

Saturation is the fraction of all completed steps, including the hold, with at
least one actuator at its force limit. Crossings use the first zero-based JSONL
step with `tilt_deg` strictly greater than the threshold, as in the baseline study.

| Metric | Recorded default (1.0×) | Scaled (2.0×) |
|---|---:|---:|
| Final tilt (degrees) | 179.8269 | 179.4351 |
| Final base height (m) | 0.050073 | 0.050942 |
| Fraction of steps with a saturated actuator | 0.939706 (15,975 / 17,000) | 0.991412 (16,854 / 17,000) |
| Maximum joint tracking error (rad) | 0.247033 | 0.431151 |
| First step above 45° | 2063 | 1974 |
| First step above 90° | 2245 | 2135 |

Doubling the force limit moved the two crossings 89 and 110 steps earlier,
respectively. Saturation increased by 879 steps and peak tracking error increased
by 0.1841 rad. Both runs ended with the base nearly inverted.

## Reproduce the 2.0× Run

Run from a clean checkout. The harness writes the summary to its usual tracked
path. Copy the summary to the study directory, then restore the tracked file.

```sh
python3 -m venv .venv
.venv/bin/python -m pip install mujoco==4.2.0 numpy==2.5.5
out=simulation/servo_limit_study
.venv/bin/python tools/mujoco_feasibility.py --servo-limit-scale 2.0 --timeseries "$out/scaled_2x.jsonl"
cp simulation/mujoco_feasibility_result.json "$out/scaled_2x.json"
git restore -- simulation/mujoco_feasibility_result.json
```
