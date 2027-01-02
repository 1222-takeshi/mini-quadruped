# MuJoCo Gait Candidate Comparison

These figures compare two open-loop gait configurations in a MuJoCo model with
assumed actuator limits, PD gains, contact properties, and inertias. They are
comparison values only: this document sets no pass/fail criteria and is not
evidence about the real machine.

## Background

An external contributor's parameter search on the pre-geometry-fix model under
`implicitfast` identified a candidate trot configuration — stride 30 mm, step
height 8 mm, duty 0.70, and cycle duration 0.8 s — that recorded 29.0 cm
forward displacement and 3.2° peak tilt on that earlier model, compared with
20.9 cm and 10.6° for the defaults.

This note tests that candidate against the current host defaults on the
current default [MJCF model](../simulation/mini_quadruped.xml)
(`integrator="implicitfast"`, shortened lower-link collision boxes, row-0
spawn-height offset, ±0.177 N·m effort limit, `kp = 1.0 N·m/rad`,
`kv = 0.03 N·m·s/rad`, unclamped targets, 0.0005 s timestep, 0.5 s hold, and
five gait cycles) in MuJoCo 4.2.0 / NumPy 2.5.5.

## Configurations

| Configuration | Stride (mm) | Step height (mm) | Duty | Cycle (s) | Gait duration (5 cycles) | Total steps | Summary JSON | Per-step JSONL |
|---|---:|---:|---:|---:|---:|---:|---|---|
| Current defaults | 36.0 | 14.0 | 0.50 | 1.6 | 8.0 s | 17,000 | [implicitfast.json](../simulation/integrator_study/implicitfast.json) | [implicitfast.jsonl](../simulation/integrator_study/implicitfast.jsonl) |
| External candidate | 30.0 | 8.0 | 0.70 | 0.8 | 4.0 s | 9,000 | [candidate_stride30_step8_duty070_cycle08.json](../simulation/gait_candidate_study/candidate_stride30_step8_duty070_cycle08.json) | [candidate_stride30_step8_duty070_cycle08.jsonl](../simulation/gait_candidate_study/candidate_stride30_step8_duty070_cycle08.jsonl) |

A fresh plain-default run reproduced both
[implicitfast.json](../simulation/integrator_study/implicitfast.json) and
[implicitfast.jsonl](../simulation/integrator_study/implicitfast.jsonl)
byte-for-byte, so the existing integrator-study default files are reused here.
Both runs completed all requested steps with `step_error: null` and
`nan_or_inf_state: false`. Because [mujoco_feasibility.py](../tools/mujoco_feasibility.py)
fixes `CYCLES = 5`, the 0.8 s candidate covers 4.0 s of gait (8,000 gait steps
plus 1,000 hold steps), whereas the 1.6 s default covers 8.0 s of gait (16,000
gait steps plus 1,000 hold steps).

## Comparison

Displacement is base XY motion from gait start (step 1,000) to the final step.
Peak tilt, saturated-step fraction, mean feet touching, and non-foot floor
contact counts cover all recorded steps (hold and gait).

| Metric | Current defaults (5 cycles, 8.0 s gait) | External candidate (5 cycles, 4.0 s gait) |
|---|---:|---:|
| Final tilt (°) | 1.38 | 2.75 |
| Peak tilt (°) | 10.53 (at 0.9535 s) | 3.52 (at 0.8780 s) |
| Mean gait-phase tilt (°) | 6.22 | 1.00 |
| Forward displacement, +x (cm) | +21.34 | +13.52 |
| Mean forward speed, +x (cm/s) | +2.67 | +3.38 |
| Lateral displacement, +y (cm) | +1.12 | −0.28 |
| Saturated-step fraction | 0.0000 (0 / 17,000) | 0.0000 (0 / 9,000) |
| Mean feet touching per step (min–max) | 2.666 (2–4) | 3.089 (2–4) |
| Steps with any non-foot floor contact | 16,750 / 17,000 (98.53%) | 8,974 / 9,000 (99.71%) |
| Non-foot floor contact points (summed) | 51,371 | 34,057 |
| Targets outside joint range | true | false |
| Max joint tracking error (rad) | 0.0942 | 0.1291 |
| Final base height (mm) | 93.50 | 93.55 |

Per-leg foot-contact fractions over all recorded steps:

- Current defaults: FL 0.5514, FR 0.5556, RL 0.7778, RR 0.7814
- External candidate: FL 0.7512, FR 0.7374, RL 0.8102, RR 0.7898

Neither run recorded any gait step with zero foot spheres touching the floor.

## Conclusion

In this model, **the external candidate beats the current defaults on tilt,
lateral drift, average forward speed, mean foot contact, and joint-range
margin, but it is not a clean overall win because lower-link floor contact
persists on nearly every step and peak joint tracking error increases**:

- **Improvements over defaults:** Peak tilt drops from 10.53° to 3.52° (−67%)
  and mean gait-phase tilt drops from 6.22° to 1.00°, closely matching the
  external search's pre-fix observation (3.2° peak). Lateral drift shrinks from
  +1.12 cm to −0.28 cm, mean feet touching rises from 2.666 to 3.089, and
  commanded joint targets stay inside the model's joint limits
  (`targets_outside_joint_range: false` vs `true`). Both runs record zero
  saturated steps. Although raw 5-cycle forward travel is shorter (+13.52 cm vs
  +21.34 cm) because 5 cycles at 0.8 s is half the gait duration (4.0 s vs
  8.0 s), mean forward speed is 27% higher (+3.38 cm/s vs +2.67 cm/s).
- **Trade-offs and unresolved issues:** All four lower-link collision boxes
  (`FL_lower/geom#4`, `FR_lower/geom#7`, `RL_lower/geom#10`,
  `RR_lower/geom#13`) still touch the floor on 8,974 / 9,000 steps (99.71%,
  including 100.0% of gait steps), a slightly higher step share than the
  default's 16,750 / 17,000 (98.53%). Peak joint tracking error also rises
  (0.1291 rad vs 0.0942 rad) at the faster 0.8 s cycle, and the candidate ends
  at a slightly larger final tilt (2.75° vs 1.38°).

## Caveats

- **Assumed-limits model:** Actuator effort limits (±0.177 N·m), PD gains
  (`kp = 1.0`, `kv = 0.03`), contact parameters, and uniform-box link inertias
  are unmeasured simulation assumptions, with no servo velocity limit or lag
  model.
- **Comparison values only:** These figures establish no pass/fail criteria and
  are not evidence about how either gait behaves on the real machine.
- **Provenance and cycle accounting:** The candidate came from an external
  parameter search on the pre-geometry-fix model under `implicitfast`, likely
  evaluated over a fixed wall-clock window rather than five cycles. Under the
  runner's fixed 5-cycle accounting, raw displacement compares 4.0 s against
  8.0 s of gait; speed in cm/s normalises for duration.
- **Mixed foot and lower-link contact:** Neither configuration achieves clean
  foot-only floor support in the current MJCF geometry.

## Reproduce

Run from a clean checkout. Copy `simulation/mujoco_feasibility_result.json`
after the candidate run and restore the tracked file afterwards.

```sh
out=simulation/gait_candidate_study
mkdir -p "$out"
.venv/bin/python tools/mujoco_feasibility.py \
    --stride-mm 30 --step-height-mm 8 --duty 0.70 --cycle-s 0.8 \
    --timeseries "$out/candidate_stride30_step8_duty070_cycle08.jsonl"
cp simulation/mujoco_feasibility_result.json \
    "$out/candidate_stride30_step8_duty070_cycle08.json"
git restore -- simulation/mujoco_feasibility_result.json
```
