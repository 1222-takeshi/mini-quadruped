# MuJoCo Gait Duty Factor Sensitivity

These figures compare runs in a model with assumed actuator limits, gains,
contact properties, and inertias. The study makes no claim of walking success
and sets no pass/fail criteria.

Duty factor is the fraction of each gait cycle spent in commanded stance.
In the host kinematic sweep, mean stability margin rose from 5.62 mm at
duty 0.50 to 10.20 mm at 0.60 and 12.92 mm at 0.65. The
[target-clamping study](TROT_CLAMP_STUDY.md) and
[servo force limit study](SERVO_LIMIT_STUDY.md) found that their respective
interventions did not prevent the recorded trot from falling.

## Runs

The two variants use `--duty` to change the stance fraction in the host gait
generator. The runner holds the first target during settling, so changing duty
also changes the initial pose and hold target. All runs use MuJoCo 4.2.0,
NumPy 2.5.5, the same [model](../simulation/mini_quadruped.xml) with a
0.177 N·m actuator effort limit, unclamped targets, a 0.0005 s timestep, a
0.5 s hold, and five 1.6 s gait cycles. Each completed all 17,000 steps without
a recorded step error or non-finite state. A fresh default run reproduced the
recorded summary and time series byte-for-byte.

| Duty | Summary JSON | Per-step JSONL |
|---|---|---|
| 0.50 (recorded default) | [default.json](../simulation/clamp_study/default.json) | [default.jsonl](../simulation/clamp_study/default.jsonl) |
| 0.60 | [duty_0.60.json](../simulation/duty_study/duty_0.60.json) | [duty_0.60.jsonl](../simulation/duty_study/duty_0.60.jsonl) |
| 0.65 | [duty_0.65.json](../simulation/duty_study/duty_0.65.json) | [duty_0.65.jsonl](../simulation/duty_study/duty_0.65.jsonl) |

## Comparison

Saturation counts steps with at least one actuator at its force limit. Each
foot-contact fraction counts steps when that foot touched the floor. Both use
all 17,000 steps, including the hold. Tilt crossings show the first zero-based
JSONL step strictly above each threshold.

| Metric | Duty 0.50 | Duty 0.60 | Duty 0.65 |
|---|---:|---:|---:|
| Final tilt (°) | 179.8269 | 93.3317 | 179.6956 |
| Final base height (m) | 0.050073 | 0.042188 | 0.050167 |
| Actuator saturation fraction | 0.939706 | 0.920471 | 0.911412 |
| Maximum joint tracking error (rad) | 0.247033 | 0.321782 | 0.267821 |
| First step above 45° | 2063 | 2140 | 2865 |
| First step above 90° | 2245 | 2346 | 3065 |
| FL foot-contact fraction | 0.001706 | 0.001706 | 0.001706 |
| FR foot-contact fraction | 0.001000 | 0.001118 | 0.001176 |
| RL foot-contact fraction | 0.000941 | 0.001059 | 0.001118 |
| RR foot-contact fraction | 0.001647 | 0.001647 | 0.001647 |

Both variants crossed 90° later than the recorded default, by 101 steps
(50.5 ms) at duty 0.60 and 820 steps (410 ms) at 0.65. The 0.60 run ended
roughly on its side, while the default and 0.65 runs ended nearly inverted.
Both variants spent fewer steps at the actuator limit and had larger peak
tracking errors. Every recorded foot-floor contact occurred during the hold
in all three runs.

## Reproduce

Run from a clean checkout. The runner writes each summary to
`simulation/mujoco_feasibility_result.json`. Copy it after each run and restore
the tracked file at the end.

```sh
python3 -m venv .venv
.venv/bin/python -m pip install mujoco==4.2.0 numpy==2.5.5
out=simulation/duty_study
for duty in 0.60 0.65; do
    .venv/bin/python tools/mujoco_feasibility.py --duty "$duty" --timeseries "$out/duty_$duty.jsonl" || exit
    cp simulation/mujoco_feasibility_result.json "$out/duty_$duty.json" || exit
done
git restore -- simulation/mujoco_feasibility_result.json
```
