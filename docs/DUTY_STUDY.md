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

## Addendum (2027-01-02): Re-run Under implicitfast

As recorded in the
[2027-01-02 integrator addendum](TROT_DIAGNOSIS.md#addendum-2027-01-02-integrator-switch-from-euler-to-implicitfast),
the generated MJCF now defaults to `integrator="implicitfast"` rather than
MuJoCo's explicit Euler integrator. The Euler-era runs above (recorded before
the lower-link collision-box shortening, row-0 spawn-height offset, and
integrator switch) were dominated by explicit-Euler velocity chatter at the
knees; they are preserved unchanged in `simulation/duty_study/` as historical
records.

### Runs (implicitfast)

Duty 0.60 and 0.65 were re-run on the current default
[model](../simulation/mini_quadruped.xml) (`integrator="implicitfast"`,
shortened lower-link boxes, +0.588354 mm row-0 spawn offset, ±0.177 N·m force
limit, `kp = 1.0 N·m/rad`, `kv = 0.03 N·m·s/rad`, unclamped targets, 0.0005 s
timestep, 0.5 s hold, five 1.6 s gait cycles) in MuJoCo 4.2.0 / NumPy 2.5.5.
All runs completed 17,000 finite steps with `step_error: null`.

| Duty | Summary JSON | Per-step JSONL |
|---|---|---|
| 0.50 (current default) | [implicitfast.json](../simulation/integrator_study/implicitfast.json) | [implicitfast.jsonl](../simulation/integrator_study/implicitfast.jsonl) |
| 0.60 | [duty_060.json](../simulation/duty_study_implicitfast/duty_060.json) | [duty_060.jsonl](../simulation/duty_study_implicitfast/duty_060.jsonl) |
| 0.65 | [duty_065.json](../simulation/duty_study_implicitfast/duty_065.json) | [duty_065.jsonl](../simulation/duty_study_implicitfast/duty_065.jsonl) |

### Side-by-side comparison (Euler-era vs implicitfast)

Displacement is base XY motion from gait start (step 1000) to step 16999. Peak
tilt is the maximum over all 17,000 recorded steps. Mean feet touching and
saturated-step fraction cover all 17,000 steps (hold and gait).

| Metric | Euler 0.50 | Euler 0.60 | Euler 0.65 | `implicitfast` 0.50 | `implicitfast` 0.60 | `implicitfast` 0.65 |
|---|---:|---:|---:|---:|---:|---:|
| Final tilt (°) | 179.83 | 93.33 | 179.70 | 1.38 | 0.86 | 2.90 |
| Peak tilt (°) | 180.00 | 97.48 | 180.00 | 10.53 | 12.35 | 13.60 |
| Time of peak tilt (s) | 6.9330 | 1.2670 | 2.2285 | 0.9535 | 1.0005 | 7.4965 |
| Forward displacement, +x (cm) | −7.55 | +2.85 | −13.16 | +21.34 | +15.78 | +7.51 |
| Lateral displacement, +y (cm) | −16.07 | −7.38 | −19.82 | +1.12 | +0.70 | −0.10 |
| Saturated-step fraction | 0.9397 | 0.9205 | 0.9114 | 0.0000 | 0.0000 | 0.0000 |
| Mean feet touching per step (min–max) | 0.005 (0–4) | 0.006 (0–4) | 0.006 (0–4) | 2.666 (2–4) | 2.579 (0–4) | 2.484 (0–4) |
| Final base height (mm) | 50.07 | 42.19 | 50.17 | 93.50 | 93.21 | 93.99 |
| Max joint tracking error (rad) | 0.2470 | 0.3218 | 0.2678 | 0.0942 | 0.1049 | 0.1194 |
| Gait steps with zero feet touching (of 16,000) | 16,000 | 16,000 | 16,000 | 0 | 33 | 1,327 |
| Non-foot floor contact points (summed) | 23,916 | 23,205 | 30,145 | 51,371 | 51,382 | 54,429 |

Per-leg foot-contact fractions under `implicitfast` (all 17,000 steps):

- Duty 0.50: FL 0.5514, FR 0.5556, RL 0.7778, RR 0.7814
- Duty 0.60: FL 0.6142, FR 0.6224, RL 0.6650, RR 0.6774
- Duty 0.65: FL 0.5926, FR 0.5976, RL 0.6431, RR 0.6505

### What changes in interpretation

Under explicit Euler, all three duty values tipped past 90° with over 91%
actuator saturation and zero gait-phase foot contact; higher duty only delayed
the fall and left duty 0.60 on its side instead of inverted. That comparison
measured a chattering explicit-Euler controller rather than the open-loop trot.

With the integrator artefact removed under `implicitfast`, all three duty
values stay upright (never exceeding 13.60° tilt), advance forward, and record
0 / 17,000 saturated steps. Comparing duty 0.50, 0.60, and 0.65 in this model,
**higher duty hurts this open-loop trot on balance rather than helping it**:

- Forward displacement falls monotonically as duty rises: +21.34 cm at 0.50,
  +15.78 cm at 0.60 (−26%), and +7.51 cm at 0.65 (−65%).
- Peak tilt rises monotonically (10.53° → 12.35° → 13.60°) and maximum joint
  tracking error increases (0.0942 → 0.1049 → 0.1194 rad).
- Despite the larger commanded stance fraction, mean feet touching decreases
  slightly (2.666 → 2.579 → 2.484), and gait steps with zero foot spheres in
  floor contact appear at higher duty (0 at 0.50, 33 at 0.60, 1,327 at 0.65)
  alongside slightly more summed lower-link floor contact points
  (51,371 → 51,382 → 54,429).
- The only metrics that move favorably with higher duty are smaller lateral
  drift (+1.12 cm → +0.70 cm → −0.10 cm) and slightly lower mean gait-phase
  tilt (6.22° → 5.28° → 5.11°), with final tilt lowest at 0.60 (0.86° vs 1.38°
  at 0.50 and 2.90° at 0.65).

In short, the higher host kinematic stability margin at duty 0.60 and 0.65
(10.20 mm and 12.92 mm vs 5.62 mm at 0.50) does not yield a net improvement in
this simulated open-loop trot: default duty 0.50 travels farthest with the
lowest peak tilt, smallest tracking error, highest mean foot contact, and zero
foot-free gait steps.

### Caveats and scope

- **Mixed foot and lower-link contact.** Under `implicitfast`, at least one of
  the four lower-link collision boxes (`FL_lower/geom#4`, `FR_lower/geom#7`,
  `RL_lower/geom#10`, `RR_lower/geom#13`) contacts the floor on 16,750 / 17,000
  steps at duty 0.50 (98.53%), 16,920 at 0.60 (99.53%), and 16,979 at 0.65
  (99.88%). None of the three runs represents clean foot-only support.
- **Assumed model parameters, no pass/fail criteria.** These are comparison
  values from a simulator with assumed actuator limits (±0.177 N·m), PD gains
  (`kp = 1.0`, `kv = 0.03`), no servo velocity or lag model, assumed contact
  properties, and uniform-box inertias. They set no pass/fail criteria and are
  not evidence about the real machine.

### Reproduce (implicitfast)

```sh
out=simulation/duty_study_implicitfast
mkdir -p "$out"
.venv/bin/python tools/mujoco_feasibility.py --duty 0.60 --timeseries "$out/duty_060.jsonl"
cp simulation/mujoco_feasibility_result.json "$out/duty_060.json"
.venv/bin/python tools/mujoco_feasibility.py --duty 0.65 --timeseries "$out/duty_065.jsonl"
cp simulation/mujoco_feasibility_result.json "$out/duty_065.json"
git restore -- simulation/mujoco_feasibility_result.json
```
