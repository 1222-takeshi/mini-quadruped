# MuJoCo Trot Fall — Offline Diagnosis Design

**Status: Section 3 offline JSON analyser implemented
([trot_result_analyser.py](../tools/trot_result_analyser.py)) and Section 4
opt-in per-step time-series output implemented
([mujoco_feasibility.py](../tools/mujoco_feasibility.py) `--timeseries PATH`).**
This document designs an offline
diagnosis workflow for why the recorded MuJoCo trot run ends inverted, based
solely on the recorded facts in
[PHYSICS_SIM_FEASIBILITY.md](PHYSICS_SIM_FEASIBILITY.md) and
[mujoco_feasibility_result.json](../simulation/mujoco_feasibility_result.json).
It defines no pass/fail criteria, runs no new simulations, and does not merge
data across runs.

## Recorded Basis and Assumptions

### Single recorded run

All numerical values below come from the single committed MuJoCo 4.2.0 run in
[mujoco_feasibility_result.json](../simulation/mujoco_feasibility_result.json)
and its description in
[PHYSICS_SIM_FEASIBILITY.md](PHYSICS_SIM_FEASIBILITY.md):

| item | recorded value |
|---|---|
| MuJoCo version | 4.2.0 |
| model bodies / actuators (`nbody` / `nu`) | 10 / 8 |
| model loads (`loads`) | `true` |
| total mass (`total_mass_kg`) | 0.3172 kg (`0.31720000000000004`) |
| FK error vs C++ `foot_position` at row 0 (`fk_max_error_mm_row0`) | ~1.4e-14 mm (`1.4210854715202004e-14`) |
| gait configuration (`gait_params`) | `steps_per_cycle`: 40, `hip_height_mm`: 95.0, `stride_mm`: 36.0, `duty`: 0.5, `knee_offset_deg`: -25.0 |
| timing (`settle_s`, `cycle_s`, `cycles`, `timestep_s`) | 0.5 s hold, 1.6 s per cycle, 5 cycles, 0.0005 s (0.5 ms) timestep |
| steps (`steps_completed` / `steps_requested`) | 17,000 / 17,000; `step_error`: `null`; `nan_or_inf_state`: `false` |
| base position at gait start (`position_at_gait_start_m`) | `[-0.003255, -0.000138, 0.096723]` m |
| base position at end (`position_at_end_m`) | `[-0.078739, -0.160866, 0.050073]` m |
| XY displacement over gait (`displacement_xy_m`) | `[-0.075484, -0.160729]` m (-0.075 m, -0.161 m) |
| final base height (`final_base_height_m`) | 0.050 m (`0.050073` m vs 0.095 m nominal hip height) |
| final tilt from vertical (`final_tilt_deg`) | 179.83 deg (`179.826945` deg, flipped / upside down) |
| mean feet in floor contact (`foot_contact_count_mean`, min / max) | 0.005294 (min 0, max 4) |
| per-leg floor-contact fraction (`foot_contact_fraction_per_leg`) | FL `0.001706`, FR `0.001000`, RL `0.000941`, RR `0.001647` (0.001–0.002) |
| non-foot floor contact points summed over steps | 23,916 (accumulated contact points across all steps; multiple points can occur in one step) |
| gait targets outside joint range (`targets_outside_joint_range`) | `true` (flagged at 1e-9 rad tolerance against URDF servo range rounded to 0.1 deg; excess magnitude not measured) |
| max joint tracking error (`max_joint_tracking_error_rad`) | 0.247 rad (`0.247033` rad) |
| steps with at least one saturated actuator (`fraction_steps_with_saturated_actuator`) | 93.97% (`0.939706`) at 0.177 N m force limit |

### Modeling assumptions (not measurements)

As recorded in [PHYSICS_SIM_FEASIBILITY.md](PHYSICS_SIM_FEASIBILITY.md), the
run relies on unmeasured assumptions:

- **Actuators and servo limits:** Force limit 0.177 N m (from
  `servo_effort_limit` in `simulation/dynamics_params.json`), PD gains
  `kp = 1.0` N m/rad and `kv = 0.03` N m s/rad chosen for integration
  stability, servo lag unmeasured, and no servo model (including velocity
  limits) beyond a force-limited PD position actuator. Servo force and velocity
  limits are assumptions, not hardware measurements.
- **Contacts and joints:** Foot sphere radius 3 mm, floor friction 1.0, and no
  joint damping, joint friction, or foot restitution.
- **Inertial properties:** Masses are estimates and link inertias are
  uniform-box estimates matching the URDF.

### Single-run boundary

[PHYSICS_SIM_FEASIBILITY.md](PHYSICS_SIM_FEASIBILITY.md) briefly mentions two
other runs that have no committed JSON outputs (an earlier 1 ms timestep run
that saturated continuously, and a run with the force limit removed that went
numerically unstable). This design operates strictly on one result file at a
time and does not merge data across runs.

---

## 1. What the Existing Aggregate Result Can and Cannot Distinguish

### What the existing aggregate result establishes

1. **No loader failure, numerical blow-up, or static FK mismatch at row 0.**
   The model loads (`loads: true`), completes all 17,000/17,000 steps with
   `step_error: null` and `nan_or_inf_state: false`, matches the dynamics total
   mass (`0.3172` kg), and matches the C++ `foot_position` reference at row 0
   to ~1.4e-14 mm.
2. **Upright start height followed by inversion.** Immediately after the first
   gait step following the 0.5 s hold (`position_at_gait_start_m`, captured at
   `s == settle_steps` after `mj_step` in `tools/mujoco_feasibility.py`), base
   height is 0.0967 m (close to the 0.095 m nominal hip height). By the end of
   the 5 gait cycles, base height is 0.050 m and `final_tilt_deg` is 179.83 deg,
   confirming the model flipped upside down and translated by (-0.075 m,
   -0.161 m) in XY.
3. **All four aggregate anomaly indicators are nonzero or true.** Across the
   run as a whole: `targets_outside_joint_range` is `true`, actuators are
   saturated in 93.97% of steps, `max_joint_tracking_error_rad` reaches
   0.247 rad, per-leg foot floor-contact fractions are 0.001–0.002, and
   23,916 non-foot floor contact points accumulate.
4. **Foot contact was already scarce even relative to the hold phase.** Exact
   arithmetic from the recorded timing gives `0.5 / 0.0005 = 1,000` hold steps
   (5.88% of 17,000) and `5 * 1.6 / 0.0005 = 16,000` gait steps (94.12% of
   17,000). Multiplying each leg's recorded contact fraction by 17,000 yields
   29 (FL), 17 (FR), 16 (RL), and 28 (RR) contact steps across the entire run
   (90 foot-contact-steps summed over 4 legs, matching
   `90 / 17000 = 0.005294117647058823`). Because 16–29 steps per leg is far
   below the 1,000-step hold phase, post-inversion airtime alone cannot account
   for all missing foot contact: continuous 4-foot floor contact did not persist
   through the hold phase either, even though `foot_contact_count_max` reached
   4 at least once.

### What the existing aggregate result cannot distinguish (cause vs after-effect)

Every behavioral metric in
[mujoco_feasibility_result.json](../simulation/mujoco_feasibility_result.json)
is either a whole-run aggregate over 17,000 steps or an endpoint snapshot. As a
result, it cannot establish **temporal order** and therefore cannot separate
the **cause** of the fall from **after-effects** of lying inverted on the floor:

- **Actuator saturation (93.97% of steps):** Converting `0.9397058823529412`
  over 17,000 steps gives 15,975 saturated steps and 1,025 unsaturated steps.
  While 1,025 is numerically close to the 1,000 hold steps, the aggregate JSON
  does not record *which* steps were saturated or *which* actuator(s) hit
  0.177 N m. It cannot distinguish saturation that preceded and caused tipping
  from saturation caused afterward by limbs pressing into the floor or chassis
  while the open-loop gait continued for 5 cycles.
- **Joint tracking error (0.247 rad max):** This is a single maximum over all
  8 joints and all 17,000 steps. It cannot separate pre-fall tracking lag
  (e.g. insufficient actuator authority or abrupt command change) from post-fall
  obstruction when the inverted robot's legs are blocked by the floor.
- **Foot-floor contact shortage (0.001–0.002 per leg) and non-foot contacts
  (23,916 points):** A plausible hypothesis is that after inversion, foot
  contact ceases and non-foot links accumulate floor contact points on every
  remaining step (with multiple points possible per step); however, this is a
  hypothesis rather than a recorded fact, because the whole-run aggregates do
  not record per-step contacts and cannot confirm whether foot contact ceased
  after inversion or whether non-foot contact occurred on every remaining step.
  Although the aggregate shows contact was also far below 1,000 steps during
  the hold, it cannot separate hold-phase contact chatter/bouncing,
  micro-clearance (note gait-start height 0.0967 m vs 0.095 m nominal), early
  gait slip/liftoff, and post-inversion non-foot contact.
- **Out-of-range gait targets (`targets_outside_joint_range: true`):** Only a
  boolean flag (at 1e-9 rad tolerance against the URDF servo range rounded to
  0.1 deg) is recorded. The file does not record which joints exceed range, the
  exceedance size, whether joint stops are struck before tipping, or whether
  the excess is negligible rounding noise.
- **Phase, timing, and tipping direction:** Only gait-start and end base
  positions plus final tilt are recorded. The file cannot show at which step
  or gait phase tilt first diverged, whether the disturbance began at the
  hold-to-gait transition (`t = 0.5 s`) or at a diagonal stance/swing
  switch (`duty = 0.5`), or which axis (roll, pitch, or diagonal) tipped first.
- **Simulation assumptions vs hardware gait:** Because gains, force/velocity
  limits, contact parameters, and inertias are unmeasured assumptions, even
  resolving the MuJoCo causal chain does not determine whether the gait works
  on physical hardware.

---

## 2. Diagnostic Hypotheses and Separating Observables

| Hypothesis | Relevant recorded facts | Observable that separates cause from after-effect | Availability in current artifacts |
|---|---|---|---|
| **Out-of-range gait targets** — Commanded angles exceed model joint limits, triggering hard joint-stop impulses or sustained clamping error. | `targets_outside_joint_range: true` (1e-9 rad tolerance against URDF range rounded to 0.1 deg; magnitude not measured). | Per-joint target exceedance beyond `[q_min, q_max]`, joint-limit constraint force, and step index of first exceedance / stop impact compared against the step index of first tilt divergence and first non-foot floor contact. | **Partially recorded (boolean only); needs new time-series output** to measure magnitude, identify joints, and order stop contact relative to tipping. |
| **Actuator saturation** — One or more joints hit the 0.177 N m limit (or lack authority under assumed `kp`/`kv` and unmeasured servo force/velocity limits) *before* tipping, causing leg collapse or unrecoverable lag. | `fraction_steps_with_saturated_actuator: 0.9397` (15,975 / 17,000 steps); `max_joint_tracking_error_rad: 0.247` rad; force limit 0.177 N m, `kp = 1.0`, `kv = 0.03`, velocity limit and lag unmeasured. | Per-actuator force `actuator_force[j](t)`, per-actuator saturation flag, and per-joint tracking error `q_cmd[j](t) - q[j](t)` evaluated strictly *before* tilt diverges from its hold baseline and *before* first non-foot floor contact. | **Aggregate only; needs new time-series output** to separate pre-fall saturation/lag from post-inversion saturation and identify which joints saturate first. |
| **Foot-floor contact shortage** — Feet fail to maintain continuous support (chatter/bounce from non-compliant stance targeting or contact parameters, clearance, or slip) *before* inversion. | `foot_contact_fraction_per_leg`: 0.00094–0.00171 (16–29 steps/leg vs 1,000 hold steps); `foot_contact_count_mean`: 0.00529 (min 0, max 4); `non_foot_floor_contact_points_summed_over_steps`: 23,916; `position_at_gait_start_m[2]`: 0.0967 m; 3 mm foot sphere, friction 1.0, no restitution assumed. | Per-leg floor-contact boolean, foot vertical gap/height relative to floor (`z_foot`), foot ground-reaction normal force (and tangential force/slip), and per-step `non_foot_floor_contact_count` across the hold (`t <= 0.5 s`) and early gait *before* tilt diverges. | **Aggregate hints at hold-phase shortage (16–29 steps < 1,000 hold steps), but cause vs after-effect is unresolved; needs new time-series output** to distinguish chatter, clearance, slip, and post-fall absence of contact. |
| **Gait phase / timing** — Instability is triggered by the hold-to-gait transition (`t = 0.5 s`), a diagonal stance/swing handover (`duty = 0.5`), or open-loop timing (`cycle_s = 1.6 s`, 40 samples/cycle linearly interpolated) without posture feedback. | `settle_s`: 0.5 s, `cycle_s`: 1.6 s, `cycles`: 5, `duty`: 0.5, `steps_per_cycle`: 40; `position_at_gait_start_m` z = 0.0967 m; `final_base_height_m` = 0.050 m; `final_tilt_deg` = 179.83 deg; `displacement_xy_m` = (-0.075, -0.161) m. | Base attitude (roll, pitch, yaw, tilt from vertical), angular velocity, and base position `(x, y, z)` aligned to gait phase (`hold` vs `gait`, cycle phase `0..1`, and commanded stance/swing per leg) to identify the exact phase and axis of initial divergence. | **Not recorded (endpoints only); needs new time-series output** to locate divergence onset in phase and identify the tipping axis. |

**Cross-cutting note:** All four hypotheses are evaluated *within this MuJoCo
configuration*. Separating them establishes the causal sequence inside the
simulator (earliest occurrence of target exceedance, saturation, contact loss,
tilt departure, and non-foot contact); it does not replace measuring hardware
servo force/velocity limits, lag, contact properties, or inertias.

---

## 3. Offline Analyser for the Existing Result JSON (Implemented)

> **Implemented** in [trot_result_analyser.py](../tools/trot_result_analyser.py)
> (tests in [test_trot_result_analyser.py](../tools/test_trot_result_analyser.py)).
> This section describes analysis of the existing result JSON. Section 4 covers
> the optional time-series input. The analyser reads recorded data offline.

### Scope and constraints

- **Single-run, read-only input:** Reads one result JSON matching the
  schema of
  [mujoco_feasibility_result.json](../simulation/mujoco_feasibility_result.json).
  The optional time series must come from the same run.
- **No simulation execution:** Performs only schema validation, arithmetic
  cross-checks, and structured reporting on already-recorded numbers.
- **No pass/fail criteria:** Emits descriptive facts, explicitly labeled
  approximate counts derived from stored fractions, and explicit indeterminacy
  statements—never a pass/fail verdict or invented threshold.

### Inputs

- **Required input:** Path to one JSON file containing the recorded schema:
  - Run metadata and configuration: `mujoco_version`, `gait_params`
    (`steps_per_cycle`, `hip_height_mm`, `stride_mm`, `duty`,
    `knee_offset_deg`), `cycle_s`, `cycles`, `settle_s`, `timestep_s`, `nbody`,
    `nu`.
  - Execution and model checks: `loads`, `total_mass_kg`,
    `fk_max_error_mm_row0`, `steps_requested`, `steps_completed`, `step_error`,
    `nan_or_inf_state`.
  - Aggregate outcomes: `targets_outside_joint_range`,
    `foot_contact_count_mean`, `foot_contact_count_min`,
    `foot_contact_count_max`, `foot_contact_fraction_per_leg`
    (`FL`, `FR`, `RL`, `RR`),
    `non_foot_floor_contact_points_summed_over_steps`,
    `position_at_gait_start_m`, `position_at_end_m`, `displacement_xy_m`,
    `final_base_height_m`, `final_tilt_deg`, `max_joint_tracking_error_rad`,
    `fraction_steps_with_saturated_actuator`.
- **Missing or malformed fields:** Report missing keys or unexpected types
  explicitly and exit with an error rather than substituting default numbers.

### Processing steps (existing JSON only)

1. **Run accounting and integrity cross-checks:**
   - Compute `hold_steps = settle_s / timestep_s`,
     `gait_steps = cycles * cycle_s / timestep_s`, and
     `expected_steps = hold_steps + gait_steps`; compare against
     `steps_requested` and `steps_completed`.
   - Echo `loads`, `step_error`, `nan_or_inf_state`, `total_mass_kg`, and
     `fk_max_error_mm_row0`.
2. **Endpoint geometry consistency:**
   - Compare `displacement_xy_m` against
     `position_at_end_m[0:2] - position_at_gait_start_m[0:2]`.
   - Compare `final_base_height_m` against `position_at_end_m[2]`, and report
     height change `final_base_height_m - position_at_gait_start_m[2]` plus
     start-height offset `position_at_gait_start_m[2] - hip_height_mm / 1000`.
   - Echo `final_tilt_deg`.
3. **Approximate count estimates from stored fractions over `steps_completed`:**
   - Estimate approximate step counts from `foot_contact_fraction_per_leg`
     (`fraction * steps_completed`, explicitly labeled as approximations rather
     than recorded integers) for `FL`, `FR`, `RL`, `RR`, verify the sum of
     leg fractions matches `foot_contact_count_mean`, and report approximate
     diagonal (`FL + RR` vs `FR + RL`), front/rear (`FL + FR` vs `RL + RR`),
     and left/right (`FL + RL` vs `FR + RR`) contact-step sums.
   - Compare each leg's contact fraction against the hold-phase share
     `hold_steps / steps_completed` to flag whether total contact steps are
     smaller than the hold phase alone.
   - Compute mean non-foot contact points per step
     `non_foot_floor_contact_points_summed_over_steps / steps_completed`,
     explicitly labeling the result as contact points per step (not a fraction
     of steps, since multiple contact points can occur in one step).
   - Estimate approximate saturated step count and unsaturated step count
     (`steps_completed - saturated_steps`, explicitly labeled as
     approximations) from `fraction_steps_with_saturated_actuator`, printing
     them alongside `hold_steps` and `gait_steps` with an explicit note that
     the JSON does not identify *which* steps were saturated.
4. **Descriptive hypothesis summary:**
   - Map each of the four hypotheses in Section 2 to its recorded fields from
     this JSON, state what is observed, and mark causal attribution as
     `indeterminate_from_aggregate` with the exact missing time-series
     observable.

### Outputs

The analyser emits a deterministic report (plain text / Markdown to stdout and
optionally a structured JSON summary without modifying the input file)
containing five sections:

1. `run_metadata`: echoed config, MuJoCo version, and input file path.
2. `accounting`: step-budget breakdown (`hold_steps`, `gait_steps`,
   `steps_requested`, `steps_completed`) and model/numerical integrity fields.
3. `endpoints`: start/end positions, verified XY displacement, height deltas,
   and final tilt.
4. `derived_counts`: per-leg contact step counts and pair sums, contact
   fraction vs hold-phase share, non-foot contact points per step, and
   saturated vs unsaturated step counts.
5. `hypothesis_status_and_limitations`: descriptive evidence per hypothesis
   (no pass/fail labels), explicit list of cause-vs-after-effect ambiguities
   that require time-series logging, and reminder that actuator gains,
   servo force/velocity limits, contact properties, and inertias are unmeasured
   assumptions.

### Expected summary on the recorded run (arithmetic illustration)

Applying the computations above to the single recorded file
[mujoco_feasibility_result.json](../simulation/mujoco_feasibility_result.json)
yields the recorded values and derived quantities below. Shortened display
numbers are explicitly labeled as rounded, and step counts obtained by
multiplying stored floating-point fractions by `steps_completed` (17,000) are
approximations rather than recorded integers. Exact integer counts cannot be
guaranteed from stored fractions alone (due to floating-point rounding, and
because an aborted run with `nan_or_inf_state: true` can have fewer recorded
samples than `steps_completed`); the analyser should therefore treat exact
integer recovery as unavailable from fractions alone unless raw integer counts
are added to the JSON, and when estimating counts from fractions it should
compute `fraction * steps_completed`, verify `nan_or_inf_state` is `false` and
`step_error` is `null`, check that the product lies within a tight
floating-point tolerance of an integer before applying `round(...)`, and label
the result as an approximate reconstructed count (or report only the unrounded
float if outside tolerance):

- **Step accounting:** `hold_steps = 1,000` (5.88% of 17,000, rounded),
  `gait_steps = 16,000` (94.12% of 17,000, rounded), total
  `17,000 == steps_requested == steps_completed` (exact).
- **Endpoints:** `position_at_gait_start_m[2] - 0.095 = +0.001723 m`
  (`+1.72 mm`, both rounded from `+0.0017230029529566177 m`); height change
  from gait start to end `-0.046650 m` (rounded from `-0.046649753912392365 m`);
  `displacement_xy_m` matches `end_xy - start_xy` (`-0.075484 m`, `-0.160729 m`,
  rounded from `-0.07548378620550683 m`, `-0.16072859160770647 m`);
  `final_tilt_deg = 179.82694478279092 deg` (`179.83 deg`, rounded).
- **Foot contacts (approximate counts reconstructed from stored fractions via
  `round(fraction * 17000)`):** FL ~29 steps, FR ~17 steps, RL ~16 steps,
  RR ~28 steps (sum ~90 foot-contact-steps; `90 / 17000 = 0.005294`, rounded
  from `0.005294117647058823`, matching `foot_contact_count_mean`); approximate
  diagonal sums FL+RR = 57 vs FR+RL = 33; front FL+FR = 46 vs rear RL+RR = 44;
  left FL+RL = 45 vs right FR+RR = 45; every leg's approximate total contact
  count (16–29) is far below `hold_steps` (1,000).
- **Non-foot contacts:** `23,916` total contact points (exact recorded integer;
  `1.41` contact points per step averaged over 17,000 steps, rounded from
  `1.4068235294117648`; step count unknown).
- **Actuator saturation (approximate counts reconstructed from stored fraction
  via `round(fraction * 17000)`):** ~`15,975` saturated steps and ~`1,025`
  unsaturated steps (step indices and joint identities unknown).
- **Causal attribution:** All four hypotheses remain
  `indeterminate_from_aggregate` because no per-step time ordering is recorded.

### Implementation and Usage

The offline analyser designed in this section is implemented in
[trot_result_analyser.py](../tools/trot_result_analyser.py) with tests in
[test_trot_result_analyser.py](../tools/test_trot_result_analyser.py):

```sh
python3 tools/trot_result_analyser.py simulation/mujoco_feasibility_result.json
```

Pass `--format json` to print the structured JSON report to stdout instead of
plain text. The tool reads one result file without modifying it, runs no
simulation, does not merge across runs, and emits no pass/fail verdict.

---

## 4. Follow-Up: Time-Series Output (Implemented)

> **Implemented** as an opt-in `--timeseries PATH` flag in
> [mujoco_feasibility.py](../tools/mujoco_feasibility.py) (tests in
> [test_mujoco_feasibility.py](../tools/test_mujoco_feasibility.py)). Default
> behaviour without the flag and the format of
> [mujoco_feasibility_result.json](../simulation/mujoco_feasibility_result.json)
> are unchanged. No pass/fail criteria are defined.

To separate cause from after-effect in an instrumented simulation run, the
runner can now emit a per-step JSONL time-series file alongside the summary JSON
of that same run. Each time-series file belongs to a single run and should be
paired with that run's summary JSON rather than merged across runs.

### Implemented CLI flag and JSONL record fields

```sh
python3 tools/mujoco_feasibility.py --timeseries PATH
```

When `--timeseries PATH` is provided, the runner writes one JSON object per
completed finite simulation step (JSONL) to `PATH` while keeping stdout and
`simulation/mujoco_feasibility_result.json` unchanged:

| field | type | meaning |
|---|---|---|
| `step` | integer | 0-based simulation step index (`0` to `steps_requested - 1`) |
| `time_s` | number | post-step simulation time (`data.time`) in seconds |
| `base_height_m` | number | post-step base Z position (`data.qpos[2]`) in meters |
| `tilt_deg` | number | post-step angle between the base +Z axis and world +Z axis in degrees (`0` upright, `180` inverted) |
| `foot_contact` | object | per-leg floor-contact booleans (`FL`, `FR`, `RL`, `RR`), `true` when that foot geom is in contact with `floor` on that step |
| `actuator_saturated` | boolean | `true` if any actuator satisfies `abs(actuator_force) >= force_limit - 1e-9` on that step |
| `foot_clearance_m` | object | per-leg foot geom centre Z minus floor plane Z, in metres. Negative values mean the centre is below the plane |
| `foot_contact_force_n` | object | per-leg magnitude of the net linear force from foot-floor contacts, in newtons. Zero when there is no foot-floor contact or the solver applies zero net force |
| `non_foot_floor_contact` | boolean | `true` when any non-foot geom contacts the floor on that step |
| `non_foot_floor_contact_geoms` | array of strings | Sorted, unique labels for non-foot geoms contacting the floor on that step. Unnamed geoms use `body_name/geom#ID`, with the compiled MuJoCo geom ID. |

Notes on runtime behaviour:

- **Opt-in only:** Omitting `--timeseries` produces byte-identical behaviour and
  outputs to the runner before this change.
- **No file on load failure / finite records only:** If model loading fails, no
  time-series file is created. If a step produces a non-finite `qpos` state,
  recording stops before writing that step so every emitted JSONL line contains
  finite values matching the aggregated step counts.
- **Full-rate recording:** Every finite simulation step is emitted without
  decimation, matching `timestep_s = 0.0005 s` so brief foot-contact events are
  not skipped.
- **Sample timing:** Clearance uses the geom positions evaluated for collision
  detection on the same step as the contact flags and forces. In this model
  those positions are evaluated before integration. `time_s`, `base_height_m`,
  and `tilt_deg` are still sampled after integration.
  [MuJoCo simulation pipeline](https://mujoco.readthedocs.io/en/3.8.0/computation/#simulation-pipeline)

### Potential further per-step signals (not yet emitted)

The following signals could support finer attribution in a future extension.

| Signal group | Per-step fields | Diagnostic separation enabled |
|---|---|---|
| **Step & phase** | `phase` (`hold` or `gait`), `cycle_index`, `cycle_phase` (0 to 1), commanded stance/swing flag per leg (`FL`, `FR`, `RL`, `RR`) | Aligns every event to the hold phase, the `t = 0.5 s` transition, and the diagonal `duty = 0.5` gait cycle. |
| **Base state** | Full base position `(x, y, z)` (m), orientation (quaternion plus roll, pitch, yaw), linear velocity `(vx, vy, vz)` (m/s), angular velocity `(wx, wy, wz)` (rad/s) | Identifies the tipping axis (roll, pitch, or diagonal) and translational drift alongside the implemented `base_height_m` and `tilt_deg`. |
| **Joints & limits** (all 8 joints, named by leg and hip/knee) | Commanded angle `q_cmd` (rad), measured angle `q` (rad), joint velocity `qd` (rad/s), tracking error `q_cmd - q` (rad), signed exceedance outside `[q_min, q_max]` (rad), joint-limit constraint force | Quantifies `targets_outside_joint_range`, identifies affected joints, and separates pre-fall joint-stop impact or tracking lag from post-fall floor obstruction. |
| **Actuators** (all 8 actuators) | Applied force/torque `actuator_force` (N m), per-actuator force-limit saturation boolean | Identifies which specific joint(s) saturate first, complementing the implemented any-actuator `actuator_saturated` boolean. |
| **Contacts** (4 feet + non-foot bodies) | Separate normal and tangential foot forces (N), per-step non-foot contact count and geom IDs | Shows the direction of foot loading and which non-foot geoms touch down. |

### Offline time-series observations (Implemented)

```sh
python3 tools/trot_result_analyser.py summary.json --timeseries steps.jsonl
```

The analyser reports that it assumes the caller recorded both files from the
same run. It reads the gait start step from the summary using the runner's
`round(settle_s / timestep_s)` calculation. The first step under gait control
counts toward the first observation of zero foot contacts. The report also gives
the first zero-based step with tilt strictly above 45° and 90°, and the longest
streak of consecutive recorded step indices with any actuator saturated, across
hold and gait. It reports `never` for events absent from the recorded steps.
With `--format json`, absent events appear as `null` in `timeseries_observations`.
The saturation streak is zero if no recorded step has a saturated actuator.
These observations carry no pass/fail verdict.

## 5. Foot–Floor Contact Onset

The offline analyser reads heights, times, and foot-contact flags from the
[default JSONL](../simulation/clamp_study/default.jsonl) and
[duty 0.65 JSONL](../simulation/duty_study/duty_0.65.jsonl). The paired summary
JSON files supply the hold duration, cycle duration, and timestep. Steps are
zero-based and times are post-step. Gait start is the first sample under gait
control. The first-cycle range includes that sample through the final step of
the cycle, inclusive. Tilt crossings use the first sample strictly above each
listed angle. Heights and times below are rounded.

| Observation | Default | Duty 0.65 |
|---|---:|---:|
| Last step with any foot-floor contact (step, s) | 28, 0.0145 | 28, 0.0145 |
| Gait steps with any foot-floor contact | 0 | 0 |
| Base height at gait start (step 1000, 0.5005 s), m | 0.096723 | 0.097066 |
| Base height at first tilt above 45° (step, s, m) | 2063, 1.0320, 0.094297 | 2865, 1.4330, 0.096389 |
| Base height at first tilt above 90° (step, s, m) | 2245, 1.1230, 0.044941 | 3065, 1.5330, 0.047085 |
| First-cycle minimum / maximum base height, m | 0.038505 / 0.099533 | 0.041928 / 0.105579 |
| Base height at first-cycle end (step 4199, 2.1000 s), m | 0.050467 | 0.049877 |
| Hold height change from first to last recorded hold sample, m | +0.001725 | +0.002068 |
| Height change between the final two hold samples, m | −8.82 × 10⁻⁸ | −6.52 × 10⁻⁸ |

In both runs, recorded foot-floor contact ended early in the hold, before gait
control and before either tilt crossing. Base height was already decreasing
between the final two hold samples. The net rise during the hold and the peak
above the gait-start height in the first cycle rule out a continuous descent
through that interval. The large height loss visible by the 90° crossing came
after the last recorded foot contact.

The logs record foot-floor contact flags on every completed step. Any gait
contact flagged on even one step would appear here, so brief contact lost
through aggregation or downsampling cannot explain the zero recorded gait
contacts. The flags cannot resolve events between samples. Base height and
tilt alone also cannot distinguish insufficient foot reach at the commanded
stance geometry from the feet following a different trajectory because of
joint tracking or body motion. These files lack per-foot floor clearance,
contact forces, and commanded and measured joint trajectories.

To reproduce the figures from the repository root:

```sh
for run in simulation/clamp_study/default simulation/duty_study/duty_0.65; do
    python3 tools/trot_result_analyser.py "$run.json" --timeseries "$run.jsonl"
done
```

## 6. Default Run With Foot Clearance and Contact Force

This is one diagnostic run on an assumed-limits model, with no pass/fail
criteria. MuJoCo 4.2.0 completed all 17,000 steps using the default
configuration. The [summary](../simulation/clearance_study/default.json) and
[time series](../simulation/clearance_study/default.jsonl) come from the same run.

Gait control starts at zero-based step 1000 (`time_s = 0.5005 s` in the JSONL).
Clearance is measured from each foot sphere's centre to the floor. The sphere
radius is 3 mm, so surface clearance is the reported clearance minus 3 mm.

| Foot | Centre clearance at gait start (mm) | Last step with centre clearance ≤ 0 |
|---|---:|---|
| FL | 6.015 | Never |
| FR | 4.746 | Never |
| RL | 4.288 | Never |
| RR | 5.887 | Never |

The last recorded foot-floor contact was at step 28. Throughout the sampled
gait, the smallest centre clearance of any foot was 4.288 mm (RL), leaving
1.288 mm between that sphere's surface and the plane. The solver reported
0 N for every foot-floor contact, including the contacts recorded during the
hold.

Non-foot floor contact was recorded from step 0 (`time_s = 0.0005 s`). It
preceded the first tilt above 45° at step 2063 (`1.0320 s`) and the first tilt
above 90° at step 2245 (`1.1230 s`). The contact flag records timing without
establishing what caused the tilt.

## 7. Non-Foot Geoms in Contact at Step 0

The default rerun completed 17,000 steps in MuJoCo 4.2.0. The same four
lower-link boxes appeared in `non_foot_floor_contact_geoms` at step 0
(`time_s = 0.0005 s`) and on every step through step 99. No other non-foot
geom appeared in that interval. These boxes have no geom names in the MJCF,
so the table uses their body names and compiled geom IDs.

The [static check](../tools/check_mjcf_foot_plane.py) loads the generated
[MJCF](../simulation/mini_quadruped.xml) and uses forward kinematics without
stepping physics. Both poses use a level base at 95 mm. In the centered neutral
stance, the four foot sphere bottoms are at world Z = −0.336 mm. The default
run starts from the trajectory's row-0 angles, which put the feet at two
different heights. The horizontal foot plane for that pose is at the lowest
sphere bottom, shared by FL and RR at world Z = −0.588 mm. The floor is at
world Z = 0 in both checks.

| Non-foot geom | Neutral bottom Z (mm) | Below neutral foot plane (mm) | Row-0 bottom Z (mm) | Below row-0 foot plane (mm) |
|---|---:|---:|---:|---:|
| `FL_lower/geom#4` | −3.217 | 2.881 | −4.164 | 3.575 |
| `FR_lower/geom#7` | −3.217 | 2.881 | −1.816 | 1.228 |
| `RL_lower/geom#10` | −3.217 | 2.881 | −1.816 | 1.228 |
| `RR_lower/geom#13` | −3.217 | 2.881 | −4.164 | 3.575 |

These are the only geoms below the foot plane in either pose, and the default
run records all four in floor contact from step 0. At that step the foot sphere centres are
2.412–2.897 mm above the floor. Subtracting the 3 mm radius puts their surfaces
0.103–0.588 mm below the floor, and the solver reports 0 N for each foot.
The positive surface clearance reported in section 6 applies later, during gait.

From the repository root, with MuJoCo, NumPy, and g++ installed:

```sh
python3 tools/check_mjcf_foot_plane.py
python3 tools/check_mjcf_foot_plane.py --pose initial-hold
python3 tools/mujoco_feasibility.py --timeseries /tmp/nonfoot-default.jsonl
```

The static checks print the bottom height of every geom and exit with status 1
for both poses in the current model. The simulation command also writes its
usual summary JSON.

## 8. Lower-Link Collision Box Shortened Above the Foot Sphere

Section 7 found the four lower-link collision boxes 2.881 mm below the foot
sphere bottoms in the neutral pose. [make_mjcf.py](../tools/make_mjcf.py) now
shortens that collision box along the link axis. It ends at the foot sphere
centre (`l2 − 3 mm`) and is then shortened by a further 1.96 mm
(`lower_collision_length`). That extra amount keeps the box's lower corner
(half-width 7 mm across the pitch plane) above the sphere bottom with the link
pitched up to 40° from vertical. A box that stops at the sphere centre fails
the static check once the link is tilted, because the 27° neutral and 36°
row-0 poses lower the corner below the sphere bottom. The collision box is now
55.04 mm long, from 60 mm. The 40° figure is a design margin chosen here, not
a measurement.

**Mass and inertia.** The collision box and the inertial are now split
explicitly. Each lower link keeps its 5 g mass, its centre of mass at
`z = −30 mm`, and the uniform-box inertia of the full 14 × 12 × 60 mm link box,
as in `make_urdf.py`. The generated MJCF's total mass is 0.3172 kg before and
after (MuJoCo `body_mass.sum()`), so the change is 0 %. The approximation is
that the lower-link mass distribution no longer matches its collision shape.

**Static check** ([check_mjcf_foot_plane.py](../tools/check_mjcf_foot_plane.py)).
Both poses now exit 0. The lower boxes' bottoms are 1.522 mm above the foot
plane in the neutral pose. In the row-0 hold pose the two lowest boxes (FL, RR)
are 0.410 mm above the foot plane and the other two are 3.560 mm above.
Relative to the floor, the FL and RR boxes' bottoms in the row-0 pose are
still 0.178 mm below world Z = 0, because that pose puts the feet at
−0.588 mm.

**Rerun.** `python3 tools/mujoco_feasibility.py --timeseries
simulation/foot_plane_fix/default.jsonl` with the default configuration
completed all 17,000 steps in MuJoCo 4.2.0. The
[summary](../simulation/foot_plane_fix/default.json) and
[time series](../simulation/foot_plane_fix/default.jsonl) come from the same
run. Figures are compared with the section 6 run
([clearance_study](../simulation/clearance_study/default.json)).

| Quantity | Section 6 run | This run |
|---|---:|---:|
| Foot contact fraction FL / FR / RL / RR, all steps | 0.0017 / 0.0010 / 0.0009 / 0.0016 | 0.0896 / 0.0879 / 0.0760 / 0.0992 |
| Foot contact fraction FL / FR / RL / RR, hold (steps 0–999) | not tabulated | 1.0 / 1.0 / 1.0 / 1.0 |
| Foot contact fraction FL / FR / RL / RR, gait (steps 1000+) | not tabulated | 0.033 / 0.031 / 0.018 / 0.043 |
| Sum of foot contact forces, mean of steps 900–999 | 0 N | 2.23 N (weight 3.11 N) |
| First tilt above 45° | step 2063 (1.032 s) | step 3682 (1.841 s) |
| First tilt above 90° | step 2245 (1.123 s) | step 3850 (1.926 s) |
| Final tilt | 179.83° | 179.98° |
| Fraction of steps with a saturated actuator | 0.940 | 0.934 (gait only: 0.992) |
| Final base height | not recorded here | 50.0 mm |
| Displacement at end (x, y) | not recorded here | 15.8 mm, 758.1 mm |

During the hold the feet bear load in every step. The recorded foot forces
carry about 72 % of the weight, and the remainder is not accounted for by
them. Non-foot floor contact is still recorded from step 0, now only for
`FL_lower/geom#4` and `RR_lower/geom#13`, and continuously for the first 1181
steps, so the model still touches the floor with those two boxes during the
hold. The rest of the run was not examined for non-foot contact beyond its
overall fraction (0.657 of steps). In the gait phase the model falls over
(final tilt about 180°) with the actuators saturated for nearly all of it.
This section records the geometry fix and the figures above, and makes no claim
about the cause of the fall or about walking.

## 9. Initial Base Height From the Row-0 Foot Plane

The runner now evaluates the four sphere bottoms at the trajectory's row-0
joint angles. It translates the base vertically by the difference between the
floor and the lowest sphere bottom. The target gap is zero. The summary field
`initial_height_offset_m` records the translation from the MJCF's default base
height.

MuJoCo 4.2.0 completed all 17,000 steps with the default configuration and
`--timeseries`. The [summary](../simulation/spawn_height_fix/default.json) and
[time series](../simulation/spawn_height_fix/default.jsonl) are from that run.
The applied offset was **+0.588354 mm**, giving a base spawn height of
95.588354 mm. At spawn, FL and RR were flush with the floor to floating-point
precision (the computed gap was about −4 × 10⁻¹⁸ m). FR and RL were each
0.485590 mm above the floor. No foot started with measurable penetration.

Non-foot floor contact first appeared at step 38 and occurred on **354 of
1,000 hold steps**, including the last hold step. `FL_lower/geom#4` appeared on
239 steps and `RR_lower/geom#13` on 128 steps, with both present on 13 steps.
These were the only non-foot geoms recorded in contact during the hold.

| Foot | Hold contact fraction (steps 0–999) | Gait contact fraction (steps 1000–16999) |
|---|---:|---:|
| FL | 0.263 | 0.004250 |
| FR | 0.327 | 0.022250 |
| RL | 0.199 | 0.002375 |
| RR | 0.350 | 0.002375 |

The sum of the four recorded foot-force magnitudes averaged **2.743 N** over
the hold, or **88.1%** of the model's 3.112 N weight. Over steps 900–999, the
same window used in section 8, it averaged 3.011 N (96.8% of weight). The
logged force magnitudes include tangential forces, so these ratios are
estimates of the feet's share of weight support.

Tilt first exceeded 45° at step **1773** (0.8870 s) and 90° at step **1930**
(0.9655 s). Steps are zero-based and times are post-step. The model tipped
past horizontal during gait and ended at **93.83°** from upright.

## 10. Gait-Phase Analysis After the Geometry Fixes

**Scope and caveat.** This section re-reads two committed runs. It adds no
simulation. The runs are the [foot-plane fix](../simulation/foot_plane_fix/default.json)
(sections 7–8) and the [spawn-height fix](../simulation/spawn_height_fix/default.json)
(section 9). In the gait phase (steps 1000–16999) at least one actuator was
saturated on **99.23%** of steps in the first run and **100%** in the second.
Whole-run fractions are lower or equal (93.39% and 99.96%) because the first
run's hold was not saturated. With saturation that high, the recorded motion
reflects the saturated controller more than the commanded gait. The phase
conclusions below describe the model as configured, with the assumed 0.177 N·m
cap and PD controller. They are not conclusions about the gait design.

**Method.** `tools/trot_result_analyser.py` gained `--phase-bins N` (needs
`--timeseries`), implemented by `analyse_gait_phase`. With N = 40 (the
trajectory's `steps_per_cycle`), a 1.6 s cycle is 3,200 simulation steps, so
one phase bin is 80 steps (0.04 s). Phase is counted from the first
gait-controlled step (1000), which is where the runner starts the trajectory.
The leg phase offsets (FL 0.0, FR 0.5, RL 0.5, RR 0.0) are supplied to the
analyser as configuration. The result files do not record them. Contact
fractions are the share of steps in a bin with that foot in contact. They are
indexed by body phase (the bin) and by each leg's own phase (the bin shifted
by its offset), and both are in the JSON output. The tables below use body
phase and only the **first cycle** (80 steps per bin). The tilt onset is the start of the final run of non-decreasing
per-bin mean tilt that ends in the bin holding the first step above 45°.

```sh
python3 tools/trot_result_analyser.py --format json simulation/spawn_height_fix/default.json \
  --timeseries simulation/spawn_height_fix/default.jsonl --phase-bins 40
```

### Spawn-height fix run

Tilt first exceeded 45° at step 1773, in bin 9 of cycle 0 (phase 0.225). The
monotone run of bin means starts in **bin 0, phase 0.000**, the first gait bin,
and covers 10 bins. The run reaches back to the gait start, so the analysis
window limits where it begins. Bin 0's mean tilt is 0.69° and the tilt at the
last hold step is 0.75°. The tilt was already not at zero during the hold,
when 99.4% of hold steps had a saturated actuator. The analysis cannot say
that growth began at the transition to gait.

Bins 13–39 of cycle 0 (the model is already past 100°) have no foot contact.

| Bin | Phase | Mean tilt (°) | FL | FR | RL | RR |
|---:|---:|---:|---:|---:|---:|---:|
| 0 | 0.000 | 0.69 | 0.163 | 0.312 | 0.138 | 0.463 |
| 1 | 0.025 | 1.00 | 0.000 | 0.400 | 0.338 | 0.013 |
| 2 | 0.050 | 4.41 | 0.000 | 0.575 | 0.000 | 0.000 |
| 3 | 0.075 | 7.41 | 0.212 | 0.575 | 0.000 | 0.000 |
| 4 | 0.100 | 8.49 | 0.300 | 0.650 | 0.000 | 0.000 |
| 5 | 0.125 | 10.89 | 0.175 | 0.812 | 0.000 | 0.000 |
| 6 | 0.150 | 15.31 | 0.000 | 0.275 | 0.000 | 0.000 |
| 7 | 0.175 | 19.68 | 0.000 | 0.450 | 0.000 | 0.000 |
| 8 | 0.200 | 28.01 | 0.000 | 0.225 | 0.000 | 0.000 |
| 9 | 0.225 | 42.37 | 0.000 | 0.163 | 0.000 | 0.000 |
| 10 | 0.250 | 63.52 | 0.000 | 0.013 | 0.000 | 0.000 |
| 11 | 0.275 | 86.78 | 0.000 | 0.000 | 0.000 | 0.000 |
| 12 | 0.300 | 102.63 | 0.000 | 0.000 | 0.000 | 0.000 |

Over the whole 40-bin first cycle the mean contact fraction per leg is
FL 0.0212, FR 0.1113, RL 0.0119 and RR 0.0119. Over all five cycles it is
FL 0.0043, FR 0.0222, RL 0.0024 and RR 0.0024, matching the summary's
gait fractions. Later cycles carry no contact because the model has tipped.

### Foot-plane fix run

Tilt first exceeded 45° at step 3682, in bin 33 of cycle 0 (phase 0.825). Tilt
is not monotone early. It rose to a bin mean of 14.4° at bin 9, fell back to
0.6° by bin 22, and rose again. The final monotone run begins in **bin 22,
phase 0.550** (step 2760, mean tilt 0.61°) and covers 12 bins. Bin means then
pass 5.65° (bin 28), 29.3° (bin 32) and 44.6° (bin 33). Between bins 23 and 27
no foot has more than 0.075 contact fraction, and from bin 32 on there is none.
The early excursion coincides with FR and RR carrying the contact in bins 8–11,
with RL lifted throughout and FL touching only in bin 10.

| Bin | Phase | Mean tilt (°) | FL | FR | RL | RR |
|---:|---:|---:|---:|---:|---:|---:|
| 0 | 0.000 | 0.12 | 1.000 | 1.000 | 1.000 | 1.000 |
| 1 | 0.025 | 0.41 | 1.000 | 0.475 | 1.000 | 1.000 |
| 2 | 0.050 | 2.08 | 0.100 | 0.000 | 0.200 | 0.512 |
| 3 | 0.075 | 4.38 | 0.025 | 0.000 | 0.175 | 0.163 |
| 4 | 0.100 | 3.34 | 0.000 | 0.000 | 0.212 | 0.000 |
| 5 | 0.125 | 0.90 | 0.000 | 0.000 | 0.000 | 0.000 |
| 6 | 0.150 | 4.14 | 0.438 | 0.000 | 0.000 | 0.000 |
| 7 | 0.175 | 8.69 | 0.312 | 0.300 | 0.000 | 0.000 |
| 8 | 0.200 | 13.30 | 0.000 | 0.725 | 0.000 | 0.275 |
| 9 | 0.225 | 14.39 | 0.000 | 0.650 | 0.000 | 0.562 |
| 10 | 0.250 | 13.72 | 0.487 | 0.575 | 0.000 | 0.388 |
| 11 | 0.275 | 13.07 | 0.113 | 0.537 | 0.000 | 0.287 |
| 12 | 0.300 | 11.69 | 0.000 | 0.000 | 0.000 | 0.487 |
| 13 | 0.325 | 8.51 | 0.163 | 0.000 | 0.000 | 0.600 |
| 14 | 0.350 | 6.03 | 0.613 | 0.000 | 0.000 | 0.588 |
| 15 | 0.375 | 6.35 | 0.388 | 0.000 | 0.000 | 0.575 |
| 16 | 0.400 | 8.99 | 0.000 | 0.000 | 0.000 | 0.588 |
| 17 | 0.425 | 7.33 | 0.000 | 0.000 | 0.000 | 0.263 |
| 18 | 0.450 | 4.36 | 0.237 | 0.000 | 0.013 | 0.388 |
| 19 | 0.475 | 2.73 | 0.087 | 0.225 | 0.050 | 0.312 |
| 20 | 0.500 | 0.88 | 0.050 | 0.550 | 0.000 | 0.188 |
| 21 | 0.525 | 1.91 | 0.613 | 0.188 | 0.000 | 0.325 |
| 22 | 0.550 | 0.61 | 0.175 | 0.200 | 0.087 | 0.075 |
| 23 | 0.575 | 0.79 | 0.000 | 0.000 | 0.075 | 0.000 |
| 24 | 0.600 | 1.39 | 0.000 | 0.000 | 0.000 | 0.000 |
| 25 | 0.625 | 1.51 | 0.000 | 0.000 | 0.000 | 0.000 |
| 26 | 0.650 | 1.61 | 0.000 | 0.000 | 0.000 | 0.000 |
| 27 | 0.675 | 2.77 | 0.000 | 0.000 | 0.000 | 0.000 |
| 28 | 0.700 | 5.65 | 0.425 | 0.225 | 0.000 | 0.000 |
| 29 | 0.725 | 9.99 | 0.325 | 0.525 | 0.013 | 0.000 |
| 30 | 0.750 | 14.27 | 0.000 | 0.000 | 0.500 | 0.000 |
| 31 | 0.775 | 19.96 | 0.000 | 0.000 | 0.325 | 0.000 |
| 32 | 0.800 | 29.26 | 0.000 | 0.000 | 0.000 | 0.000 |
| 33 | 0.825 | 44.62 | 0.000 | 0.000 | 0.000 | 0.000 |
| 34 | 0.850 | 63.86 | 0.000 | 0.000 | 0.000 | 0.000 |
| 35 | 0.875 | 86.80 | 0.000 | 0.000 | 0.000 | 0.000 |
| 36 | 0.900 | 107.06 | 0.000 | 0.000 | 0.000 | 0.000 |
| 37 | 0.925 | 121.05 | 0.000 | 0.000 | 0.000 | 0.000 |
| 38 | 0.950 | 132.52 | 0.000 | 0.000 | 0.000 | 0.000 |
| 39 | 0.975 | 139.37 | 0.000 | 0.000 | 0.000 | 0.000 |

Mean first-cycle contact fraction per leg over all 40 bins is FL 0.1638,
FR 0.1544, RL 0.0912 and RR 0.2144. Over all five cycles it is FL 0.0328,
FR 0.0309, RL 0.0183 and RR 0.0429.

### What these results support

- In both runs the first-cycle contact pattern does not follow the configured
  diagonal pairing, in which FL and RR (offset 0.0) share phase and FR and RL
  (offset 0.5) are in antiphase with them. In the spawn-height run RL and RR
  are off the floor from bin 2 and FL from bin 6 onward, with only brief FL
  contact in bins 3–5. FR carries the most contact (0.575–0.812 of steps in
  bins 2–5) and no leg of the other diagonal pair is down in the same bins.
- Foot contact is sparse after the first two bins. Outside bins 0–1 the highest
  per-bin fraction in the first cycle is 0.812 (spawn-height) and 0.725
  (foot-plane), and most bins have none.
- The spawn-height tilt rises monotonically over 10 bins (0.4 s) before the
  45° crossing. During that window only FR has substantial contact. The
  foot-plane tilt rises over 12 bins (0.48 s) from phase 0.550. Its bins 23–27
  have almost no contact, and bins 28–31 have single legs touching
  (0.3–0.5 of steps) before contact stops from bin 32.
- Because the actuators are saturated on over 99% of gait steps, these are
  statements about this saturated model. They do not show that the commanded
  trot, with its 0.5 duty and the configured phase offsets, would produce the
  same contact pattern or tilt growth with an actuator that is not saturated.
  They also do not identify a gait-design fault. Telling the two apart needs
  a run where saturation is not near-total, or the measurements listed in the
  synthesis below.

## 11. Hold-Phase Saturation: Which PD Term Reaches the Cap

> **Scope.** This is analysis of the MuJoCo model as configured, with
> **assumed** actuator parameters (`kp`, `kv`, the 0.177 N·m cap, the 0.5 ms
> timestep and the integrator). None of them has been measured on the real
> servos. Nothing here is a property of the MG90S or of the robot.

**Answer.** In this model the hold-phase saturation comes from the **velocity
term** `kv·qd`, not from position error. Position error alone never reaches the
cap during the hold. Gravity and stance loads are far below it. The velocity
term exceeds it several times over because the joints chatter with alternating
velocity sign.

**Data used.** The thresholds come from the MJCF (`tools/make_mjcf.py`,
`simulation/mini_quadruped.xml`). The recorded runs are
`simulation/foot_plane_fix/`, `simulation/spawn_height_fix/`,
`simulation/gain_study/`, `simulation/lag_model/` and
`simulation/mujoco_feasibility_result.json`. `tools/hold_saturation.py` computes
the thresholds and the hold counts. The hold is steps 0–999.

### Thresholds at which one actuator reaches the cap

Every actuator is `position` with `kp = 1.0 N·m/rad`, `kv = 0.03 N·m·s/rad`
and force range ±0.177 N·m (`KP`, `KV` in `tools/make_mjcf.py`; cap from
`dynamics_params.json`). MuJoCo's command is `kp·(ctrl − q) − kv·qd`, clipped
to the cap. Setting the command equal to the cap gives:

- position error alone: `0.177 / 1.0 = 0.177 rad` (10.14°);
- velocity alone: `0.177 / 0.03 = 5.90 rad/s`;
- in general `1.0·e − 0.03·qd = 0.177`, so a combination of a smaller error and
  a smaller opposing-sign velocity also reaches it (error positive, `qd`
  negative, or the mirror image).

### What the hold commands and loads rule out

- The hold command is constant (`targets[0]`, the row-0 pose). The row-0
  targets are inside the joint ranges, and the largest exceedance anywhere in
  the commanded cycle is 0.0005 rad. A joint-limit offset cannot produce a
  0.177 rad error. This agrees with the clamp study.
- Gravity-only torque is at most 2.7% of the cap
  ([`required_torque.py`](../tools/required_torque.py)), which is about
  0.005 rad of position error. That estimate leaves out stance reactions. At
  the row-0 pose, with a quarter of the 3.112 N weight (0.778 N) pushing up on
  each foot, the joint torques are 0.0140 N·m at each hip (7.9% of the cap) and
  0.0278 N·m at the FL and RR knees (15.7%), 0.0121 N·m at the FR and RL knees
  (6.8%). With the whole weight on one foot they scale by four, to at most
  about 63% of the cap. A static load therefore cannot saturate an actuator.

### Recorded runs

| Run | Hold steps saturated | First saturated step | Gait steps saturated |
|---|---:|---:|---:|
| `foot_plane_fix` | 0 / 1000 | none | 15,877 / 16,000 (99.23%) |
| `spawn_height_fix` | 994 / 1000 (99.4%) | 6 | 16,000 / 16,000 |
| `gain_study` `kp` ×5 | 994 / 1000 | 6 | |
| `gain_study` `kp` ×20 | 994 / 1000 | 5 | |
| `gain_study` `kp` ×5, `kv` ×10 | 998 / 1000 | 2 | |
| `lag_model` (velocity-feedback actuator) | 997 / 1000 | 3 | |

- **Correction to earlier wording.** The statement that every post-fix variant
  saturated on over 99% of hold steps holds for the spawn-height run and the
  variants derived from it. It does not hold for `foot_plane_fix`, whose hold
  had no saturated step. The pre-fix clamp and clearance runs had 4 / 1000. The
  over-99% figure for that run applies to the gait phase only.
- **Recorded tracking error cannot settle it.** `max_joint_tracking_error_rad`
  is a maximum over the whole run, not the hold: 0.2374 (`foot_plane_fix`),
  0.2895 (`spawn_height_fix`). Both exceed 0.177 rad, but the run includes the
  gait and the fall. The committed
  `mujoco_feasibility_result.json` (0.2470 rad, 93.97% of steps saturated) is
  an older run from before the foot-plane fix. The 93.97% is the whole run
  (hold and gait), not the hold. Its hold fraction **can** be recovered: the
  file is byte-identical (same SHA-256, `dbced309...09cec9`) to
  `simulation/clamp_study/default.json` and
  `simulation/clearance_study/default.json`, whose committed per-step series
  (`default.jsonl` in each) give **4 / 1000 saturated hold steps** (first at
  step 139) and 15,971 / 16,000 gait steps. The hold was essentially
  unsaturated in that run, and the whole-run figure comes from the gait phase.
- **Gain variants point away from position.** Raising `kp` by 5 or 20 times
  moves the position threshold to 0.0354 and 0.0089 rad. The hold count stays at
  994 and the first saturated step stays at 5–6. Raising `kv` by 10 times
  moves the first saturated step to 2 and the count to 998. Onset follows `kv`,
  not `kp`.

### New hold-only replay (the committed data cannot attribute the term)

The time series record only an any-actuator boolean. They hold no per-joint
position, velocity or force. The attribution therefore needs one new
simulation: `python3 tools/hold_saturation.py --probe` replays the 1000 hold
steps of the spawn-height configuration (same row-0 pose, spawn offset,
constant command, MuJoCo 4.2.0) and logs per-joint error and velocity. It
reproduces the recorded count exactly, **994 / 1000 saturated steps**, which
shows that it matches the runner's hold. It does not replay the gait.

| Joint | max abs error (rad) | max abs velocity (rad/s) | max `kp·e` (N·m) | max `kv·qd` (N·m) |
|---|---:|---:|---:|---:|
| FL hip | 0.0165 | 8.32 | 0.0165 | 0.250 |
| FL knee | 0.1651 | 23.90 | 0.1651 | 0.717 |
| FR hip | 0.0445 | 7.79 | 0.0445 | 0.234 |
| FR knee | 0.1201 | 24.65 | 0.1201 | 0.740 |
| RL hip | 0.0295 | 11.53 | 0.0295 | 0.346 |
| RL knee | 0.1468 | 26.51 | 0.1468 | 0.795 |
| RR hip | 0.0102 | 9.20 | 0.0102 | 0.276 |
| RR knee | 0.0992 | 24.46 | 0.0992 | 0.734 |

- Position error stays below the 0.177 rad threshold on every joint (largest
  0.165 rad, FL knee). Its term never reaches the cap on its own.
- Every joint's velocity passes the 5.90 rad/s threshold. Hips reach 7.8 to
  11.5 rad/s and knees 23.9 to 26.5 rad/s. The velocity term reaches 0.23 to
  0.80 N·m, up to 4.5 times the cap.
- Of the 4,244 saturated actuator-steps in the hold, **4,100 (96.6%)** have the
  velocity term alone at or above the cap. **None** has the position term alone
  at or above the cap. The other 144 (3.4%) are combinations: neither term
  reaches the cap alone, but together they do. (An earlier version of this
  section gave 3,702 and 542. It sampled error and velocity after `mj_step`
  but classified the force computed from the pre-step state. The probe now
  samples before the step and checks that the sampled state reproduces the
  force to within 1e-9 N·m. The maxima in the table above are unchanged to the
  digits shown.)
- Joint velocity changes sign on 621 to 920 of the 1000 steps per joint, which
  is a chatter, not a drift or a slow oscillation.

### Why the velocity term is large (consistent with the data, not isolated)

The MJCF sets no integrator, so MuJoCo uses its default explicit Euler step. For
a joint with reflected inertia `I`, an explicit velocity-feedback step has the
factor `1 − kv·dt/I`, which diverges when `kv·dt/I > 2`. With `kv = 0.03` and
`dt = 0.0005 s` at the row-0 pose:

| Joint | `I` base locked (kg·m²) | `kv·dt/I` base locked | `I` base free | `kv·dt/I` base free |
|---|---:|---:|---:|---:|
| hip | 4.24e-5 | 0.35 | 1.8e-5 to 2.3e-5 | 0.67 to 0.85 |
| knee | 6.08e-6 | **2.47** | about 3.4e-6 to 3.5e-6 | **4.3 to 4.4** |

The knee ratio is above 2 even with the base locked, so the knee's velocity
loop is unstable in time until the force clip stops the growth. A saturated
chattering limit cycle fits the sign flips above, the onset within a few steps
(faster with 10 times `kv`), the insensitivity to `kp`, and the saturation of
the rate-limited lag model, whose velocity gain (0.1) is larger. It also fits
the loaded case: `foot_plane_fix` kept its feet pressed on the floor through the
hold and was not saturated, while legs that leave the floor are light. The hips
have ratios below 1 and their velocity excursions are not explained by this
calculation alone. They probably follow from coupling through the base.

**Not tested.** I did not run the model with an implicit integrator or a smaller
timestep, which would confirm that the chatter is numerical. I also did not
isolate the hips. The loaded-leg explanation for `foot_plane_fix` is inference.

### Lag-model hold compared with the PD runs (analysis of assumed models)

> **Scope.** Both columns are simulations with assumed actuator parameters. The
> lag model's constants (10.47 rad/s request limit, 0.1 s time constant,
> 0.1 N·m per rad/s velocity gain) are modelling choices, not servo
> measurements. No new run was made. Every number below was counted from the
> committed per-step series (`simulation/*/*.jsonl`), hold = steps 0–999, gait
> start = step 1000. The per-step fields used are `actuator_saturated`,
> `foot_contact` and `tilt_deg`; the lag run has all three, so the comparison
> is like for like.

| Run | Hold steps saturated | First saturated step | Hold steps with any foot down | Mean feet down per hold step | Tilt at step 1000 (deg) | Max tilt in hold (deg) |
|---|---:|---:|---:|---:|---:|---:|
| `foot_plane_fix` (PD) | 0 / 1000 | none | 1000 | 4.00 | 0.10 | 0.19 |
| `spawn_height_fix` (PD) | 994 | 6 | 751 | 1.14 | 0.75 | 3.02 |
| `gain_study` `kp` ×5 (PD) | 994 | 6 | 610 | 1.03 | 0.55 | 2.14 |
| `gain_study` `kp` ×20 (PD) | 994 | 5 | 720 | 1.09 | 0.45 | 1.47 |
| `gain_study` `kp` ×5, `kv` ×10 (PD) | 998 | 2 | 467 | 0.55 | 2.02 | 5.02 |
| `lag_model` | 997 | 3 | 469 | 0.56 | 0.37 | 9.68 |

All four feet were down on at most 14 hold steps in any saturated run and on
none in the lag run. Gait-phase saturation is 16,000 / 16,000 in the lag run.

**What the comparison shows.**

- The lag run's hold looks like the saturated PD runs, not like
  `foot_plane_fix`: 997 / 1000 saturated steps, first at step 3, and feet down
  on fewer than half of the hold steps (469). The one run with no hold
  saturation is the one whose four feet stayed on the floor throughout.
- The rate limit did not remove hold saturation. The recorded series show
  saturation in this run essentially as often as in the PD runs.
- The lag run's base tilt during the hold is the largest of the table (max
  9.68°), although the tilt at gait start (0.37°) is the lowest of the saturated runs. Tilt at step
  1000 alone understates how disturbed the hold was.

**What it does not show.**

- **The premise needs correcting.** The lag model does not limit joint
  velocity. `docs/ACTUATOR_MODEL.md` applies the 10.47 rad/s limit to the
  velocity *request*; the applied torque is `K_v·(v_ref − qd)`, clipped at the
  cap. The actual joint velocity is set by the dynamics and can exceed the
  limit. This run does not record joint velocity, so it cannot show whether it
  did.
- **Which term saturates is not attributed for the lag run.** The series hold
  only an any-actuator boolean. The velocity-term attribution above comes from
  the PD replay, which was not repeated for the lag model. Saturation in the
  lag run is not shown to be chatter, or to have the same cause as the PD
  runs. Its velocity gain (0.1) is larger than the PD `kv` (0.03), which is the
  parameter the PD saturation onset follows (first saturated step 2 with
  `kv` ×10).
- The foot-contact and tilt columns are outcomes of the whole coupled system;
  they do not identify a cause. Fewer feet down is consistent with saturation
  but the series cannot say which leads.
- Needed to attribute the lag hold: per-joint velocity and applied torque per
  step, or a hold-only replay of the lag model like `--probe`. Neither is
  committed, and none was run here.

### What this does and does not show

- It shows that, with these assumed gains and this integrator, hold saturation
  is a velocity-term effect and the 0.177 N·m cap is not being approached by
  any load.
- It does not show that the real servos saturate or chatter. The real servo's
  control law, internal gains, deadband and dynamics are unknown, and `kp`,
  `kv` and the cap are assumptions (`dynamics_params.json`).
- The gait-phase saturation in section 10 may have a different mix of terms.
  This analysis covers the hold only.
- Next step if it matters: rerun the hold with the implicit integrator or
  half the timestep. If saturation disappears, the saturation reported
  throughout sections 6 to 10 is a simulation artefact and those
  trot results need redoing.

## Synthesis: what the diagnosis established and what remains open

- **Two geometry faults were fixed.** The lower-link collision boxes extended
  2.881 mm below the foot plane at neutral. Shortening the boxes cleared the
  foot plane in the neutral and row-0 checks while preserving link mass and
  inertia. The runner also replaced the fixed 95 mm nominal spawn height with
  the height computed from the lowest row-0 foot sphere, which lifted the
  default spawn by about 0.588 mm and removed initial foot penetration.
  Non-foot contacts still appeared during the hold and the model tipped during
  the gait. [Sections 7](#7-non-foot-geoms-in-contact-at-step-0),
  [8](#8-lower-link-collision-box-shortened-above-the-foot-sphere) and
  [9](#9-initial-base-height-from-the-row-0-foot-plane).
- **The sensitivity studies ruled out three primary explanations within the
  configurations tested.** Clamping out-of-range targets left saturation
  almost unchanged and both runs ended inverted. Doubling the force limit
  from 0.177 to 0.354 N·m moved the tilt crossings earlier. Changing duty
  from 0.50 to 0.60 or 0.65 delayed the tip, but both variants still tipped
  past horizontal. These changes affected timing or tracking without
  removing the failure in the recorded comparisons.
  [Target clamping](TROT_CLAMP_STUDY.md#interpretation-and-limitations),
  [force-limit doubling](SERVO_LIMIT_STUDY.md#comparison) and
  [duty changes](DUTY_STUDY.md#comparison).
- **Saturation exposes a limit of the actuator model.** In every
  post-geometry-fix controller variant (default PD, all three gain variants,
  and rate-limited lag), at least one actuator hit the assumed 0.177 N·m cap
  on over 99% of hold steps. The gravity-only estimates at neutral are
  0.003165 N·m per hip and 0.000676 N·m per knee in magnitude (1.79% and
  0.38% of the cap). The largest magnitudes over the commanded trot are
  0.004797 N·m per hip and 0.001005 N·m per knee (2.71% and 0.57%).
  Gravity on the suspended legs alone is therefore too small to explain
  saturation. [Section 11](#11-hold-phase-saturation-which-pd-term-reaches-the-cap)
  traces the hold saturation to the velocity term of the assumed PD gains. The calculation leaves stance ground reactions and
  acceleration loads open, and the observed saturation depends on the
  assumed controller and contact dynamics. Hardware torque margin and
  tracking under load remain unverified.
  [Gain study](GAIN_STUDY.md#standing-hold),
  [lag comparison](ACTUATOR_MODEL.md#recorded-comparison) and
  [per-joint gravity estimates](../simulation/required_torque/gravity.md).
- **Session 1 needs measurements from the assembled robot.** During the
  existing unloaded checks and transition to loaded neutral, optional
  traces of commanded and observed hip and knee angles can help quantify
  response lag, settling time and residual angle error. During the
  existing first-stand observation, optional diagnostic notes can capture
  which feet stay planted or lift, body tilt and sag over time, and any
  jitter, buzz or resets. The Session 1 pass/fail criteria still apply as
  written. Record assembled mass and minimum
  loaded servo-rail voltage in `mass.total_measured` and
  `power.servo_rail_min_voltage_under_load`. Record each leg's measured
  hip and knee neutral offset, direction and safe range with provenance in
  `servos.legs` under FL, FR, RL and RR. Any tracking traces or additional
  hold observations can go in the session record.
  [Session 1 calibration](SESSION1.md#section-2---calibration),
  [first stand](SESSION1.md#section-3---first-stand),
  [profile measurement map](INDIVIDUAL_PROFILE.md#how-session-1-measurements-fill-the-profile)
  and [individual profile](../profile/mini_quadruped_profile.json).

## Addendum (2027-01-02): Integrator Switch From Euler to implicitfast

Testing the follow-up noted at the end of
[Section 11](#11-hold-phase-saturation-which-pd-term-reaches-the-cap) on the
current post-geometry-fix model isolates the integrator as the dominant driver
of hold saturation, gait saturation, and the simulated fall. Changing only
`<option>` in [make_mjcf.py](../tools/make_mjcf.py) from MuJoCo's default
explicit Euler (`mjINT_EULER`) to `integrator="implicitfast"`
(`mjINT_IMPLICITFAST`) keeps the model upright and walking forward across all
five trot cycles with zero saturated steps. The RL environment
([quadruped_env.py](../rl/quadruped_env.py)) already uses `implicitfast` for
the same numerical-stability reason.

### Euler vs implicitfast on the current model

Both runs use MuJoCo 4.2.0, the same default PD gains (`kp = 1.0 N·m/rad`,
`kv = 0.03 N·m·s/rad`), force limit (±0.177 N·m), 0.5 ms timestep, 0.5 s hold,
five 1.6 s gait cycles (17,000 steps, all finite), and +0.588354 mm row-0
spawn offset. The Euler column is the recorded run in
[spawn_height_fix/default.json](../simulation/spawn_height_fix/default.json)
and
[spawn_height_fix/default.jsonl](../simulation/spawn_height_fix/default.jsonl);
the `implicitfast` column is the new default run in
[integrator_study/implicitfast.json](../simulation/integrator_study/implicitfast.json)
and
[integrator_study/implicitfast.jsonl](../simulation/integrator_study/implicitfast.jsonl)
(copied from the regenerated
[mujoco_feasibility_result.json](../simulation/mujoco_feasibility_result.json)).

| Metric | Euler (`spawn_height_fix`) | `implicitfast` (`integrator_study`) |
|---|---:|---:|
| Final tilt | 93.83° | 1.38° |
| Peak tilt (time since start) | 111.02° at 1.3065 s | 10.53° at 0.9535 s |
| Final base height | 42.28 mm | 93.50 mm |
| Forward displacement (+x) | −16.65 cm | +21.34 cm |
| Lateral displacement (+y) | +43.30 cm | +1.12 cm |
| Max joint tracking error | 0.2895 rad | 0.0942 rad |
| Saturated steps, full run | 16,994 / 17,000 (99.96%) | 0 / 17,000 (0%) |
| Saturated steps, hold / gait | 994 / 1,000 and 16,000 / 16,000 | 0 / 1,000 and 0 / 16,000 |
| Feet touching floor per step, mean (min–max) | 0.096 (0–4) | 2.666 (2–4) |
| Foot contact FL / FR / RL / RR (% of all steps) | 1.95 / 4.02 / 1.39 / 2.28 | 55.14 / 55.56 / 77.78 / 78.14 |
| Gait steps with zero feet touching | 15,566 / 16,000 (97.29%) | 0 / 16,000 (0%) |
| Steps with any non-foot floor contact | 8,844 / 17,000 (52.02%) | 16,750 / 17,000 (98.53%) |
| Non-foot floor contact points, summed across steps | 13,116 | 51,371 |

Repeating the Section 11 hold probe ([hold_saturation.py](../tools/hold_saturation.py))
confirms the scalar stability check `kv·dt/I > 2` (2.47 locked-base and
4.3–4.4 free-base at the knees): Euler produced 994 / 1,000 saturated hold
steps (4,100 / 4,244 saturated actuator-steps from the velocity term alone),
621–920 velocity sign flips per joint, and up to 26.51 rad/s knee speed;
`implicitfast` produces 0 / 1,000 saturated hold steps, 3–6 velocity sign
flips per joint, and at most 0.855 rad/s knee speed.

### Revised interpretation

- **The earlier sensitivity studies were measured under explicit Euler, and
  their interpretation changes.** Target clamping, doubling the actuator
  force limit, changing duty factor, scaling PD gains, and the rate-limited
  lag check all ran under Euler, where explicitly stepping the damping term
  produced a chattering velocity-feedback instability at the light knees.
- **Saturation and the simulated fall were dominated by the integrator's
  explicit damping treatment.** Because the cap clipped the unstable velocity
  chatter on nearly every step under Euler, the earlier runs measured a
  numerically chattering controller rather than the open-loop trot under the
  assumed PD law. Switching to `implicitfast` eliminates saturation across the
  entire hold and five-cycle trot and removes the fall.

### Remaining caveats

- **Lower-link floor contact is still frequent.** In the `implicitfast` run,
  at least one non-foot geom touches the floor on 16,750 / 17,000 steps
  (98.53%; 51,371 summed contact points), and every non-foot contact involves
  one of the four lower-link boxes (`FL_lower/geom#4`, `FR_lower/geom#7`,
  `RL_lower/geom#10`, `RR_lower/geom#13`). The run therefore shows forward
  locomotion with mixed foot and lower-link contact, not clean foot-only
  support.
- **Actuator and contact parameters remain unmeasured assumptions.** The PD
  gains (`kp = 1.0`, `kv = 0.03`), force limit (±0.177 N·m), absence of servo
  velocity/lag limits, foot radius, floor friction, and uniform-box inertias
  are modelling assumptions, not hardware measurements.
- **Not evidence about the real machine.** Staying upright and advancing
  +21.34 cm in MuJoCo under `implicitfast` removes a simulator artefact; it
  does not verify hardware torque margin, servo lag, power-rail voltage under
  load, or physical walking. Session 1 measurements remain required.

### Default model and preserved study records

- [make_mjcf.py](../tools/make_mjcf.py) now writes `integrator="implicitfast"`
  on `<option>` by default, and [mini_quadruped.xml](../simulation/mini_quadruped.xml)
  has been regenerated from it.
- The current-default feasibility summary
  [mujoco_feasibility_result.json](../simulation/mujoco_feasibility_result.json)
  has been regenerated under `implicitfast` and copied with its per-step time
  series into `simulation/integrator_study/` (`implicitfast.json` and
  `implicitfast.jsonl`).
- All previously recorded Euler study folders (`simulation/clamp_study/`,
  `simulation/clearance_study/`, `simulation/duty_study/`,
  `simulation/foot_plane_fix/`, `simulation/gain_study/`,
  `simulation/lag_model/`, `simulation/servo_limit_study/`, and
  `simulation/spawn_height_fix/`) are left unchanged as the historical Euler
  records for sections 5–11.

## Addendum (2027-01-02): Target Clamping Under implicitfast

The earlier target-clamping study ([TROT_CLAMP_STUDY.md](TROT_CLAMP_STUDY.md),
`simulation/clamp_study/`) ran under explicit Euler before the lower-link
collision-box shortening and row-0 spawn-height offset. Re-running
`--clamp-targets` on the current default model (`integrator="implicitfast"`,
shortened lower-link boxes, +0.588354 mm row-0 spawn offset) and default host
gait (`duty = 0.5`, `stride_mm = 36.0`, `hip_height_mm = 95.0`,
`knee_offset_deg = -25.0`, 40 samples/cycle, 0.5 s hold, five 1.6 s cycles,
0.5 ms timestep, MuJoCo 4.2.0 / NumPy 2.5.5) tests what clamping commanded
targets to the model's joint range changes once the explicit-Euler artefact is
removed.

The new clamped run completed all 17,000 finite steps (`step_error: null`,
`nan_or_inf_state: false`), recorded in
[clamp_study_implicitfast/clamped.json](../simulation/clamp_study_implicitfast/clamped.json)
and
[clamp_study_implicitfast/clamped.jsonl](../simulation/clamp_study_implicitfast/clamped.jsonl).
The runner logged `clamped_steps=170/17000` (1.0%),
`clamped_joint_commands=340`, and `max_clamp_delta_rad=0.000505823` (~0.029°).
The existing `simulation/clamp_study/` files and the default
[mujoco_feasibility_result.json](../simulation/mujoco_feasibility_result.json)
(byte-identical to
[integrator_study/implicitfast.json](../simulation/integrator_study/implicitfast.json))
are unchanged.

### Clamped vs unclamped (`implicitfast`) and Euler-era clamp

The Euler-era clamp column is
[clamp_study/clamped.json](../simulation/clamp_study/clamped.json) /
[clamp_study/clamped.jsonl](../simulation/clamp_study/clamped.jsonl) (pre-fix
model; per-step `non_foot_floor_contact` was not logged in that JSONL format).
The unclamped `implicitfast` column is the current default in
[integrator_study/implicitfast.json](../simulation/integrator_study/implicitfast.json) /
[integrator_study/implicitfast.jsonl](../simulation/integrator_study/implicitfast.jsonl).

| Metric | Euler-era clamped (`clamp_study`) | `implicitfast` default (unclamped) | `implicitfast` clamped (`clamp_study_implicitfast`) |
|---|---:|---:|---:|
| Final tilt | 179.93° | 1.38° (1.376763°) | 1.38° (1.376760°) |
| Peak tilt (time since start) | 180.00° at 6.8580 s | 10.53° (10.525861°) at 0.9535 s | 10.53° (10.525941°) at 0.9535 s |
| Mean gait-phase tilt (steps 1000–16999) | 164.78° | 6.22° (6.220112°) | 6.22° (6.220096°) |
| Final base height | 50.13 mm | 93.50 mm (93.500812 mm) | 93.50 mm (93.500811 mm) |
| Forward displacement (+x) | +24.01 cm | +21.34 cm (+21.336113 cm) | +21.34 cm (+21.336186 cm) |
| Lateral displacement (+y) | +28.50 cm | +1.12 cm (+1.116819 cm) | +1.12 cm (+1.116736 cm) |
| Max joint tracking error | 0.2530 rad | 0.0942 rad (0.0941613 rad) | 0.0942 rad (0.0941614 rad) |
| Saturated steps, full run | 15,976 / 17,000 (93.98%) | 0 / 17,000 (0%) | 0 / 17,000 (0%) |
| Feet touching floor per step, mean (min–max) | 0.005 (0–4) | 2.666 (2–4) | 2.666 (2–4) |
| Foot contact FL / FR / RL / RR (% of all steps) | 0.17 / 0.10 / 0.09 / 0.16 | 55.14 / 55.56 / 77.78 / 78.14 | 55.14 / 55.56 / 77.78 / 78.14 |
| Gait steps with zero feet touching (of 16,000) | 16,000 (100%) | 0 (0%) | 0 (0%) |
| Steps with any non-foot floor contact | not logged per step | 16,750 / 17,000 (98.53%) | 16,750 / 17,000 (98.53%) |
| Non-foot floor contact points, summed across steps | 21,690 | 51,371 | 51,373 |

### What clamping changes now

Under `implicitfast`, clamping the commanded targets to the joint range changes
**practically nothing** in locomotion at the default gait:

- **Forward and lateral motion:** Forward displacement changes by +0.73 µm
  (+7.28 × 10⁻⁷ m) and lateral displacement by −0.83 µm (−8.34 × 10⁻⁷ m).
- **Tilt and height:** Final tilt differs by −2.9 × 10⁻⁶°, peak tilt by
  +7.9 × 10⁻⁵° (at the same step, 1906 / 0.9535 s), mean gait tilt by
  −1.6 × 10⁻⁵°, and final base height by −1.7 nm. Across all 17,000 steps
  (first diverging at step 1473, 0.7370 s), the largest step-by-step
  differences are 0.000343° in tilt (step 9514) and 0.11 µm in base height
  (step 4695).
- **Contact and saturation:** Per-leg foot-floor contact flags, per-step
  non-foot floor-contact flags, and contacting non-foot geom sets are
  identical on every single step (0 / 17,000 steps differ). Only the summed
  non-foot floor contact point count increases by 2 (51,371 to 51,373,
  +0.004%). Actuator saturation remains 0 / 17,000 in both runs, and max joint
  tracking error shifts by +1.1 × 10⁻⁷ rad.

In the Euler-era study, clamping shifted the 45°/90° tilt crossings by 57–66
steps and changed the inverted tumbling endpoint because the chattering
explicit-Euler instability amplified a 0.000506 rad (~0.029°) perturbation.
With `implicitfast`, where the integrator artefact is absent and the joint
limits already bound joint motion, clamping those 170 steps has a negligible
effect on forward progress, body attitude, or floor contact.

### Scope and caveats

- **No pass/fail criteria.** These numbers compare two configurations of the
  same simulator run without defining a pass/fail threshold.
- **Assumed-limits model.** Actuator limits (±0.177 N·m), PD gains
  (`kp = 1.0 N·m/rad`, `kv = 0.03 N·m·s/rad`), absence of servo velocity/lag
  limits, contact parameters, and uniform-box inertias are unmeasured
  modelling assumptions. Both `implicitfast` runs still have mixed foot and
  lower-link floor contact on 98.53% of steps.
- **Not evidence about the real machine.** Insensitivity to 0.029° target
  clamping in MuJoCo does not establish physical servo range margin, load
  tracking, or walking on hardware.

To reproduce from the repository root (with MuJoCo 4.2.0 and NumPy 2.5.5):

```sh
out=simulation/clamp_study_implicitfast
mkdir -p "$out"
.venv/bin/python tools/mujoco_feasibility.py --clamp-targets --timeseries "$out/clamped.jsonl"
cp simulation/mujoco_feasibility_result.json "$out/clamped.json"
git restore -- simulation/mujoco_feasibility_result.json
```
