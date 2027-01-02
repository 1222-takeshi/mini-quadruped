# Lower-Link Floor Contact Characterisation

> **Scope and caveats:** Every figure in this note describes an assumed-limits
> MuJoCo model ([mini_quadruped.xml](../simulation/mini_quadruped.xml)) with
> unmeasured actuator limits (±0.177 N·m), assumed PD gains (`kp = 1.0 N·m/rad`,
> `kv = 0.03 N·m·s/rad`), MuJoCo default contact solver parameters
> (`solref = [0.02, 1.0]`, `solimp = [0.9, 0.95, 0.001, 0.5, 2.0]`), assumed
> 3 mm foot spheres, floor friction 1.0, and uniform-box inertias. These are
> **comparison values only**: this document sets **no pass/fail criteria**,
> makes **no changes to geometry, model, or gait code**, and is **not evidence
> about the real machine**.

## Headline Answer

In both recorded `implicitfast` runs on the current model, lower-link floor
contact involves **only** the four lower-link collision boxes
(`FL_lower/geom#4`, `FR_lower/geom#7`, `RL_lower/geom#10`,
`RR_lower/geom#13`), and every contact point lies on the **rear-bottom edge**
of those boxes (`x = -7.0 mm`, `z = -55.04 mm` in `{leg}_lower`, 4.96 mm above
the kinematic foot tip). The upper shin, mid-link, and knee never approach the
floor (knee ≥ 43.4 mm, mid-link ≥ 16.8 mm, rear edge 10 mm above the tip
≥ 1.97 mm).

Evaluating the three candidate explanations against the recorded runs and an
exact read-only replay:

- **Default gait** (stride 36 mm, step 14 mm, duty 0.50, cycle 1.6 s) is
  **predominantly (c) load-bearing contact the simulated gait leans on,
  initiated by (a) collision-box overhang beyond the 40° pitch-only margin plus
  soft-contact compliance (and compounded by genuine rear-hip drop during
  diagonal swing)**:
  - Lower-link boxes carry **59.9%** of total vertical ground reaction force
    during gait (`1.864 N` vs `1.249 N` on feet; weight `3.112 N`; median
    **66.4%**, exceeding 50% on **12,121 / 16,000 = 75.8%** of gait steps) and
    **29.0%** during hold (`0.901 N` vs `2.210 N`).
  - During stance, lower-link boxes supply **51.4%** of forward (`+x`)
    propulsive force (`+0.544 N` vs `+0.514 N` from feet). During rear swing,
    `RL` and `RR` lower-link boxes drag along the floor and act as a
    third-point crutch on **6,785** rear-swing leg-steps where the same leg's
    foot sphere is still clear of the floor (`Fz ≈ 1.01 N` mean, up to
    `1.16 N`).
  - Geometrically, **69.3%** of touching geom-steps put the box corner strictly
    below the foot sphere bottom (**42.8%** from lower-link world pitch
    exceeding the 40° static design limit up to `48.72°`, and **26.5%** from
    unmodelled lateral roll up to `±8.34°` across the box's 12 mm width), while
    **30.7%** (including 100% of hold contacts) touch only because soft-floor
    foot penetration (`0.4–2.63 mm`) exceeds the box's positive static
    clearance.
- **External candidate** (stride 30 mm, step 8 mm, duty 0.70, cycle 0.8 s) is
  **predominantly (a) a collision-box + contact-compliance artefact that still
  absorbs a ~20% secondary load (c)**:
  - Lower-link world pitch never exceeds the 40° design margin (max
    `39.82°`, **0.0%** from pitch alone). Only **4.4%** of touching geom-steps
    (`797 / 17,972`, all on `RL`/`RR`) drop below the foot sphere bottom via
    small roll (`±2.93°`, by at most `0.223 mm`).
  - The remaining **95.6%** (`17,175 / 17,972`) — including **100%** of `FL`,
    `FR`, and hold contacts — occur while the box corner is geometrically
    **above** the foot sphere bottom (by `+0.29` to `+1.44 mm`). Contact happens
    only because MuJoCo's default compliant contact allows the 3 mm foot
    spheres to penetrate `0.95–2.51 mm` into the floor plane under load.
  - Feet remain the primary vertical support (**80.4%** of weight in gait,
    `2.503 N`; **78.2%** in hold), while lower-link boxes carry a secondary
    **19.6%** of gait vertical force (`0.612 N`; median **19.9%**, max
    **40.6%**, `0 / 8,000` steps above 50%; **21.8%** in hold) and exert net
    horizontal drag (`-0.091 N`) rather than forward thrust.
- **Genuine link-to-floor proximity (b)** applies **only locally to the distal
  5–6 mm heel region** of an untapered 14 mm-wide lower link pitched at
  `35°–46°` (and, in the default gait, to genuine dynamic rear-hip drop to
  `81.3–83.6 mm` during `duty = 0.50` swing). In the provisional CAD v0 part
  ([cad/make_parts.py](../cad/make_parts.py)), the lower link is an untapered
  `14 × 5 mm` plate extending past `z = -60 mm` (`extra_bot = 14 mm`), which
  would graze even earlier than the shortened MJCF box; by contrast, a link
  tapered to the 6 mm foot tip (as described in
  [FRAME_DESIGN.md](FRAME_DESIGN.md)) would not hang below the foot sphere
  plane at these angles.

---

## 1. Method and Data Boundaries

### Inputs

This study examines the two `implicitfast` runs recorded on the current
post-geometry-fix model (`simulation/mini_quadruped.xml`, MuJoCo 4.2.0 / NumPy
2.5.5, 0.5 ms timestep, 0.5 s hold = 1,000 steps, 5 gait cycles):

| Configuration | Stride / step / duty / cycle | Hold / gait / total steps | Recorded summary | Recorded time series |
|---|---|---:|---|---|
| Current defaults | 36 mm / 14 mm / 0.50 / 1.6 s | 1,000 / 16,000 / 17,000 | [implicitfast.json](../simulation/integrator_study/implicitfast.json) | [implicitfast.jsonl](../simulation/integrator_study/implicitfast.jsonl) |
| External candidate | 30 mm / 8 mm / 0.70 / 0.8 s | 1,000 / 8,000 / 9,000 | [candidate_stride30_step8_duty070_cycle08.json](../simulation/gait_candidate_study/candidate_stride30_step8_duty070_cycle08.json) | [candidate_stride30_step8_duty070_cycle08.jsonl](../simulation/gait_candidate_study/candidate_stride30_step8_duty070_cycle08.jsonl) |

Total model mass is `0.3172 kg` (weight `mg = 3.111732 N`). In
[make_mjcf.py](../tools/make_mjcf.py), each lower-link collision box is
`14 × 12 × 55.0425 mm` (`x ∈ [-7, +7] mm`, `y ∈ [-6, +6] mm`,
`z ∈ [-55.0425, 0] mm` in `{leg}_lower`), shortened so its rear-bottom corner
clears the 3 mm foot sphere bottom (sphere centre at `z = -57 mm`) for pure
pitch up to `COLLISION_DESIGN_TILT_DEG = 40°` on a level, rigid plane
([TROT_DIAGNOSIS.md](TROT_DIAGNOSIS.md#8-lower-link-collision-box-shortened-above-the-foot-sphere)).

### What the recorded files provide vs what required a read-only replay

1. **Directly from the committed recordings** (saved in
   [recorded_analysis.json](../simulation/lower_link_contact_study/recorded_analysis.json),
   cross-checked with
   [trot_result_analyser.py](../tools/trot_result_analyser.py) `--phase-bins 40`
   in [trot_analyser_default.json](../simulation/lower_link_contact_study/trot_analyser_default.json)
   and
   [trot_analyser_candidate.json](../simulation/lower_link_contact_study/trot_analyser_candidate.json)):
   - Exact per-geom step counts, first-contact step, simultaneous touching-geom
     counts, hold vs gait split, commanded leg-phase split (stance `u < duty`
     vs swing `u ≥ duty`, using `phase_offset = {FL: 0.0, FR: 0.5, RL: 0.5, RR: 0.0}`),
     and co-occurrence with same-leg `foot_contact`.
   - Foot sphere surface clearance (`foot_clearance_m - 0.003 m`) at contact
     steps, commanded joint angles over the 40-row host trajectory, and the
     mean number of non-foot contact points per touching geom-step (summary
     `non_foot_floor_contact_points_summed_over_steps` divided by summed
     geom-steps from the JSONL).
   - Sum of per-foot Euclidean force magnitudes `foot_contact_force_n` vs
     `mg` (an upper bound on vertical foot support, already showing 28–56% of
     weight missing from foot magnitudes in defaults and 17–22% in candidate).
2. **Not recorded in the committed JSONL schema**:
   - Per-geom contact point count per step (1 corner vs 2-corner edge).
   - Contact penetration depth (`-contact.dist`) for lower-link boxes.
   - Lower-link contact force vectors (`Fz`, `Fx`) and the pure vertical
     component `Fz` of foot forces.
   - Local coordinates of contact points on each lower-link box.
   - Actual joint angles (`qpos`), joint tracking errors, base roll and pitch,
     and lower-link world pitch at contact steps (the JSONL logs only
     `base_height_m` and scalar `tilt_deg`).
3. **Read-only instrumented replay**
   ([analyse.py](../simulation/lower_link_contact_study/analyse.py), outputs in
   [instrumented_replay.json](../simulation/lower_link_contact_study/instrumented_replay.json)):
   - Replays the exact unmodified [mini_quadruped.xml](../simulation/mini_quadruped.xml)
     and [mujoco_feasibility.py](../tools/mujoco_feasibility.py) trajectory,
     row-0 spawn height offset, and PD control loop in MuJoCo 4.2.0 / NumPy
     2.5.5 without altering any geometry, model, or gait code.
   - Verified step-by-step against both committed JSONL files: **exact match**
     on both runs (`max |Δbase_height| = 0.0`, `max |Δtilt| = 0.0`,
     `max |Δfoot_force_mag| = 0.0`, `0` geom-set mismatches across all
     17,000 + 9,000 steps, and exact summed non-foot contact points: `51,371`
     and `34,057`).

---

## 2. Contact Characterisation (Task 1)

### 2.1 Overview: geoms, hold vs gait, and contact point counts

Only the four lower-link collision boxes ever touch the floor in either run;
upper links and chassis decks record zero floor contacts.

| Quantity | Default (`implicitfast`) | Candidate (`stride30/step8/duty070/cycle08`) |
|---|---:|---:|
| Steps with any lower-link contact (all) | 16,750 / 17,000 (98.53%) | 8,974 / 9,000 (99.71%) |
| Hold steps with any lower-link contact (first step) | 979 / 1,000 (97.90%, step 21) | 974 / 1,000 (97.40%, step 26) |
| Gait steps with any lower-link contact | 15,771 / 16,000 (98.57%) | 8,000 / 8,000 (100.00%) |
| Summed touching geom-steps (all) | 40,038 | 17,972 |
| Summed contact points (summary exact) | 51,371 | 34,057 |
| Mean contact points per touching geom-step | 1.283 | 1.895 |
| Simultaneous touching boxes in hold (0 / 1 / 2) | 21 / 3 / 976 | 26 / 21 / 953 |
| Simultaneous touching boxes in gait (0 / 1 / 2 / 3) | 229 / 2,481 / 4,268 / 9,022 | 0 / 563 / 6,829 / 608 |

**Contact location on the box:** Across all 51,371 (default) and 34,057
(candidate) contact points, every contact lies on the **rear-bottom edge** of
the `{leg}_lower` collision box:

- Default local coordinates in `{leg}_lower`: `x ∈ [-7.00, -6.38] mm`,
  `y ∈ [-6.03, +6.03] mm`, `z ∈ [-55.04, -54.15] mm`.
- Candidate local coordinates in `{leg}_lower`: `x ∈ [-7.00, -6.43] mm`,
  `y ∈ [-6.02, +6.02] mm`, `z ∈ [-55.04, -54.23] mm`.

Because the knee points backward (`elbow_sign = +1`), the lower link slopes
forward and downward (`a1 + a2 > 0`), placing the rear face (`x = -7 mm`) on
the underside. A 2-point contact means both rear-bottom corners (`y = ±6 mm`)
penetrate the floor; a 1-point contact means body roll lowers one corner into
the floor before the other. Candidate has low roll (`[-2.93°, +2.50°]`), so
89.5% of touching geom-steps have 2 points; default rolls up to `±8.34°`, so
71.7% of touching geom-steps have 1 point.

### 2.2 Per-geom and per-phase breakdown

#### Default (`implicitfast`, 1,000 hold + 16,000 gait steps; 8,000 stance + 8,000 swing per leg)

| Geom | First step | Hold (of 1,000) | Gait total (of 16,000) | Stance box / with foot / no foot | Swing box / with foot / no foot | 1-pt / 2-pt steps | Box pen. mean / p95 / max (mm) | Foot pen. gait mean / max (mm) |
|---|---:|---:|---:|---|---|---|---:|---:|
| `FL_lower/geom#4` | 21 | 979 (97.9%) | 7,244 (45.3%) | 7,053 (88.2%) / 7,053 / 0 | 191 (2.4%) / 191 / 0 | 4,828 / 3,395 | 0.860 / 1.919 / 2.177 | 0.758 / 2.629 |
| `FR_lower/geom#7` | 2,563 | 0 (0.0%) | 7,230 (45.2%) | 7,044 (88.1%) / 7,044 / 0 | 186 (2.3%) / 186 / 0 | 4,825 / 2,405 | 0.948 / 2.040 / 2.179 | 0.799 / 2.623 |
| `RL_lower/geom#10` | 1,535 | 0 (0.0%) | 11,726 (73.3%) | 6,420 (80.3%) / 6,420 / 0 | 5,306 (66.3%) / 1,936 / **3,370** | 9,496 / 2,230 | 0.742 / 1.249 / 1.407 | 0.588 / 1.448 |
| `RR_lower/geom#13` | 24 | 976 (97.6%) | 11,883 (74.3%) | 6,514 (81.4%) / 6,514 / 0 | 5,369 (67.1%) / 1,954 / **3,415** | 9,556 / 3,303 | 0.720 / 1.245 / 1.408 | 0.599 / 1.461 |

#### Candidate (`stride 30, step 8, duty 0.70, cycle 0.8 s`, 1,000 hold + 8,000 gait steps; ~5,600 stance + ~2,400 swing per leg)

| Geom | First step | Hold (of 1,000) | Gait total (of 8,000) | Stance box / with foot / no foot | Swing box / with foot / no foot | 1-pt / 2-pt steps | Box pen. mean / p95 / max (mm) | Foot pen. gait mean / max (mm) |
|---|---:|---:|---:|---|---|---|---:|---:|
| `FL_lower/geom#4` | 26 | 956 (95.6%) | 3,856 (48.2%) | 3,856 (68.8%) / 3,856 / 0 | 0 (0.0%) / 0 / 0 | 779 / 4,033 | 0.344 / 0.845 / 0.994 | 1.010 / 1.631 |
| `FR_lower/geom#7` | 1,893 | 0 (0.0%) | 3,758 (47.0%) | 3,758 (67.1%) / 3,758 / 0 | 0 (0.0%) / 0 / 0 | 658 / 3,100 | 0.380 / 0.955 / 1.051 | 1.072 / 1.681 |
| `RL_lower/geom#10` | 1,717 | 0 (0.0%) | 4,256 (53.2%) | 3,884 (69.4%) / 3,884 / 0 | 372 (15.5%) / 357 / 15 | 246 / 4,010 | 0.645 / 1.812 / 1.983 | 1.266 / 2.495 |
| `RR_lower/geom#13` | 29 | 971 (97.1%) | 4,175 (52.2%) | 3,848 (68.7%) / 3,848 / 0 | 327 (13.6%) / 314 / 13 | 204 / 4,942 | 0.585 / 1.663 / 1.930 | 1.265 / 2.514 |

**Why only `FL` and `RR` touch during hold:** Both runs hold the row-0 gait
pose (`base_phase = 0`). At row 0, `FL` and `RR` are at the forward end of
stance (`x = +stride/2`), giving a steep lower-link pitch (`a1 + a2 = 36.50°`
default, `35.23°` candidate) and only `+0.410 mm` (default) or `+0.560 mm`
(candidate) static vertical clearance between the box corner and the foot
sphere bottom. `FR` and `RL` sit at leg phase `0.5` (`a1 + a2 = 15.04°`
default, `23.29°` candidate), giving `+3.074 mm` / `+2.031 mm` clearance, so
they never touch during hold. Under gravity, `FL` and `RR` settle downward on
the compliant floor (`base_height` drops by `1.67–1.68 mm` over the hold),
and `FL`'s foot penetration exceeds `+0.406 mm` at step 21 (default) and
`+0.553 mm` at step 26 (candidate), bringing the box corner into contact while
it is still geometrically above the foot sphere bottom.

### 2.3 Hip, knee, and lower-link configuration at contact steps

Commanded 40-row cycle angle ranges (all angles in degrees; `a1 + a2` is the
lower-link pitch from straight down in the base frame):

- **Default commanded cycle:** hip `[-51.73°, -20.72°]`, knee
  `[+57.21°, +85.59°]`, `a1 + a2` `[+15.04°, +43.06°]` (stance
  `[16.40°, 36.50°]`, swing `[15.04°, 43.06°]`). Level-base static box-to-foot
  margin is `[+0.410, +2.902] mm` in stance and `[-0.349, +3.074] mm` in swing
  (already negative during late swing when `a1 + a2 > 40°`).
- **Candidate commanded cycle:** hip `[-45.74°, -23.10°]`, knee
  `[+58.33°, +75.83°]`, `a1 + a2` `[+17.29°, +38.38°]` (stance
  `[18.07°, 35.23°]`, swing `[17.29°, 38.38°]`). Level-base static box-to-foot
  margin stays positive throughout (`[+0.560, +2.689] mm` stance,
  `[+0.188, +2.789] mm` swing).

Actual pre-step joint angles and lower-link world pitch (`link_pitch`, from
`-Z_world` toward `+X_world`) across all steps where each box touches the floor
(from the verified replay):

| Run / Geom | Hip `a1` min..max (mean), ° | Knee `a2` min..max (mean), ° | `a1 + a2` min..max (mean), ° | `link_pitch` min..max (mean), ° | `box_z_min − foot_z_min` min..max (mean), mm |
|---|---:|---:|---:|---:|---:|
| Default `FL` | −37.40..−20.16 (−27.84) | 57.39..63.72 (61.85) | 24.75..39.48 (34.01) | 27.68..41.66 (37.88) | −0.861..+1.137 (−0.178) |
| Default `FR` | −37.38..−23.23 (−29.00) | 59.54..63.60 (62.27) | 24.78..38.96 (33.28) | 27.54..40.89 (37.27) | −0.795..+1.124 (−0.211) |
| Default `RL` | −53.61..−22.16 (−35.82) | 58.28..85.22 (70.39) | 23.92..40.82 (34.57) | 27.18..45.67 (39.44) | −1.333..+1.104 (−0.510) |
| Default `RR` | −53.62..−20.27 (−34.65) | 57.41..85.19 (69.45) | 23.82..40.83 (34.80) | 27.39..45.28 (39.32) | −1.323..+1.103 (−0.442) |
| Candidate `FL` | −35.70..−22.28 (−28.65) | 58.59..63.17 (61.52) | 27.43..37.13 (32.86) | 27.63..37.43 (33.31) | +0.293..+1.398 (+0.732) |
| Candidate `FR` | −35.95..−24.77 (−30.43) | 59.82..63.15 (62.11) | 26.94..35.20 (31.69) | 27.17..35.57 (32.12) | +0.388..+1.439 (+0.860) |
| Candidate `RL` | −35.47..−26.33 (−30.25) | 59.76..71.07 (62.58) | 27.47..37.51 (32.34) | 28.90..39.58 (32.89) | −0.223..+1.106 (+0.748) |
| Candidate `RR` | −35.29..−22.38 (−28.54) | 58.59..70.04 (61.97) | 27.71..37.62 (33.42) | 29.43..39.32 (33.92) | −0.147..+1.030 (+0.650) |

Base attitude (pitch positive = nose down, negative = nose up):

- **Default:** hold pitch `−0.11°` (`[-0.30°, +0.18°]`), hold roll `0.00°`
  (`[-0.07°, +0.06°]`); gait pitch **`−3.85°`** (`[-6.50°, +0.85°]`, nose-up),
  gait roll `0.00°` (`[-8.34°, +8.30°]`). Nose-up base pitch adds directly to
  `a1 + a2`, pushing `link_pitch` up to `45.67°` at contact (`48.72°` overall
  max).
- **Candidate:** hold pitch `−0.21°` (`[-0.31°, +0.18°]`), hold roll `−0.03°`
  (`[-0.13°, +0.04°]`); gait pitch **`−0.49°`** (`[-2.18°, +0.22°]`), gait roll
  `−0.06°` (`[-2.93°, +2.50°]`). Peak `link_pitch` across the entire run is
  `39.82°`.

---

## 3. Evidence on (a) Artefact vs (b) Genuine Proximity vs (c) Load-Bearing Support (Task 2)

### 3.1 (a) Collision-box and contact-compliance artefact

For every lower-link touching geom-step, the exact vertical offset between the
box's lowest corner and the foot sphere's lowest point splits into two terms:

```text
box_z_min − foot_z_min = [(0.057 − L_b)·R_zz + R_foot − h_x·|R_zx|] − h_y·|R_zy|
                         \____________ pure_pitch_margin __________/   \_ roll _/
```

where `L_b = 55.0425 mm`, `R_foot = 3 mm`, `h_x = 7 mm`, `h_y = 6 mm`. This
partitions every touching geom-step into three mutually exclusive geometric
triggers:

1. **`pitch_over_40deg`** (`pure_pitch_margin ≤ 0`): lower-link world pitch
   alone puts the rear-bottom box corner below the foot sphere bottom, even
   with zero roll and a rigid floor.
2. **`roll_plus_pitch`** (`pure_pitch_margin > 0`, `box_z_min ≤ foot_z_min`):
   pitch is under 40°, but lateral roll across the box's 12 mm width
   (`h_y = 6 mm`, omitted from `make_mjcf.py`'s pitch-only formula) lowers a
   corner below the foot sphere bottom.
3. **`foot_penetration_only`** (`box_z_min > foot_z_min`): the box corner is
   strictly **above** the foot sphere bottom, and touches the floor only
   because MuJoCo's compliant contact (`solref = [0.02, 1.0]`) allows the foot
   sphere to sink deeper than `box_z_min − foot_z_min`.

| Trigger category | Default geom-steps (of 40,038) | Default share | Candidate geom-steps (of 17,972) | Candidate share |
|---|---:|---:|---:|---:|
| `pitch_over_40deg` (box below foot from pitch alone) | 17,134 | 42.8% | 0 | 0.0% |
| `roll_plus_pitch` (box below foot once 12 mm Y-width rolls) | 10,610 | 26.5% | 797 | 4.4% |
| `foot_penetration_only` (box above foot; floor penetration bridges gap) | 12,294 | 30.7% | 17,175 | 95.6% |

In **hold**, 100% of lower-link contacts in both runs (`1,955 / 1,955` default,
`1,927 / 1,927` candidate) are `foot_penetration_only`. For example, at step
999 of the default hold, `FL`'s box corner is `+0.192 mm` above `FL_foot`'s
bottom, yet `FL_foot` sits at `-0.623 mm` into the floor, putting the box
corner at `-0.431 mm` and carrying `0.403 N` alongside `0.382 N` on the foot.
In **candidate**, 100% of `FL` (`4,812`) and `FR` (`3,758`) contacts are
`foot_penetration_only`.

**Comparison against the physical link outline:**

- **Lateral width (`Y`):** The MJCF box is 12 mm wide (`h_y = 6 mm`, inherited
  from [make_urdf.py](../tools/make_urdf.py)), whereas the CAD v0 plate in
  [cad/make_parts.py](../cad/make_parts.py) is 5 mm thick (`h_y = 2.5 mm`).
  Re-evaluating all recorded poses with `h_y = 2.5 mm` at the same `L_b` and
  `h_x = 7 mm` shows that **85.4%–95.5%** of default touching steps and
  **95.2%–99.0%** of candidate touching steps would still intersect the floor:
  lateral box thickness contributes to roll-induced drops in defaults, but the
  primary geometric overhang is fore-aft (`h_x = 7 mm`) plus foot penetration.
- **Fore-aft profile (`X`) and tip shape:** [FRAME_DESIGN.md](FRAME_DESIGN.md)
  describes the lower link as *"Tapered, flat foot pad"* with axis-to-tip
  60 mm. An untapered 14 mm-wide collision box ending 5 mm above the tip
  creates a sharp rear heel corner at `x = -7 mm` that would not exist on a
  link tapered smoothly into a 6 mm-diameter rounded tip (a 3 mm-radius capsule
  along the axis ending at `z = -57 mm` never extends below the foot sphere at
  any angle). Conversely, the current provisional CAD v0 solid in
  [cad/make_parts.py](../cad/make_parts.py) is itself an untapered `14 × 5 mm`
  plate with `extra_bot = 14 mm` (extending to `z = -74 mm`, with a
  `14 × 14 × 4 mm` pad at `z = -66 mm`), so the v0 CAD solid has *more* distal
  overhang than the shortened MJCF box.

### 3.2 (b) Genuine link-to-floor proximity in the knee-bent posture

The upper and middle regions of the lower link never come near the floor in
either run:

| Minimum world Z across entire run (mm) | Default (min across legs) | Candidate (min across legs) |
|---|---:|---:|
| Knee joint (`z_local = 0`) | 43.44 (`RL`) – 45.45 (`FR`) | 46.09 (`RL`) – 48.21 (`FR`) |
| Mid-link rear corner (`z_local = -30 mm`) | 16.81 (`RL`) – 17.76 (`FR`) | 18.17 (`RL`) – 19.57 (`FL`) |
| Rear corner 10 mm above tip (`z_local = -50 mm`) | 1.97 (`FR`) – 2.45 (`RR`) | 2.15 (`RL`) – 3.16 (`FL`) |

Two real geometric proximities do exist:

1. **Distal ankle/heel proximity:** Within 5–6 mm of the tip (`z_local ≈ -55 mm`),
   an untapered 14 mm-wide link pitched `35°–46°` places its rear face within
   `< 1 mm` of (or below) a 3 mm-radius foot tip's support plane.
2. **Dynamic rear-hip drop during default `duty = 0.50` swing:** During the
   **3,370** (`RL`) and **3,415** (`RR`) default rear-swing steps where the
   lower-link box touches without same-leg foot contact, only the two opposite
   diagonal feet touch the floor. Nose-up body pitch (`−5.0°` mean) and roll
   (`±8.3°`) drop the swinging rear hip to a mean of **`83.6 mm`** (min
   **`81.3 mm`** vs 95 mm nominal, a `11.4–13.7 mm` hip drop), consuming nearly
   the entire `14 mm` commanded step height. Even the rear **foot sphere**
   comes within `0.00–0.65 mm` (mean `0.39 mm`) of the floor during that swing
   window, while the protruding rear box corner hits first at `−0.66 mm`. In
   the candidate (`duty = 0.70`), this rear-swing box-only event shrinks to
   just **15** (`RL`) and **13** (`RR`) steps (hip Z mean `89.9–90.2 mm`).

### 3.3 (c) Load-bearing contact the simulated gait leans on

#### Vertical ground reaction force (`Fz`, weight `mg = 3.1117 N`)

| Phase / Metric | Default (`implicitfast`) | Candidate (`stride30/step8/duty070/cycle08`) |
|---|---:|---:|
| **Hold (steps 0–999):** `Fz` feet / lower links (N) | 2.2105 / 0.9012 | 2.4320 / 0.6797 |
| **Hold:** lower-link share of total `Fz` (steps 900–999 steady) | **29.0%** (28.5%) | **21.8%** (21.5%) |
| **Gait:** `Fz` feet / lower links (N) | 1.2495 / 1.8639 | 2.5034 / 0.6118 |
| **Gait:** `Fz` feet / lower links (% of weight `mg`) | 40.2% / **59.9%** | 80.4% / **19.7%** |
| **Gait:** lower-link share of total `Fz` (mean / p50 / p90 / max) | **59.9%** / 66.4% / 86.6% / 89.1% | **19.6%** / 19.9% / 31.2% / 40.6% |
| **Gait steps where lower-link `Fz` > 50% of total `Fz`** | **12,121 / 16,000 (75.8%)** | **0 / 8,000 (0.0%)** |

Per-leg mean gait vertical force (`Fz`, averaged over all gait steps) and
horizontal force (`Fx`, `+x` forward, averaged over stance or swing steps):

| Run / Leg | Gait `Fz` foot / box (N) | Stance `Fz` box mean (touching) / max (N) | Swing `Fz` box mean (touching) / max (N) | Stance `Fx` foot / box (N) | Swing `Fx` foot / box (N) |
|---|---:|---:|---:|---:|---:|
| Default `FL` | 0.263 / 0.325 | 0.712 / 1.512 | 0.899 / 1.378 | +0.150 / +0.134 | −0.004 / −0.010 |
| Default `FR` | 0.270 / 0.325 | 0.715 / 1.504 | 0.904 / 1.385 | +0.132 / +0.104 | −0.006 / −0.010 |
| Default `RL` | 0.357 / 0.605 | 0.852 / 1.902 | 0.793 / 1.154 | +0.119 / +0.160 | −0.148 / −0.367 |
| Default `RR` | 0.359 / 0.609 | 0.849 / 1.901 | 0.784 / 1.155 | +0.113 / +0.147 | −0.137 / −0.367 |
| Candidate `FL` | 0.564 / 0.106 | 0.220 / 0.718 | 0.000 / 0.000 | +0.102 / −0.003 | +0.002 / 0.000 |
| Candidate `FR` | 0.572 / 0.108 | 0.230 / 0.679 | 0.000 / 0.000 | +0.079 / −0.006 | −0.003 / 0.000 |
| Candidate `RL` | 0.690 / 0.201 | 0.322 / 1.096 | 0.952 / 1.219 | −0.014 / −0.043 | −0.030 / −0.051 |
| Candidate `RR` | 0.677 / 0.197 | 0.334 / 1.126 | 0.891 / 1.191 | −0.011 / −0.037 | −0.023 / −0.044 |

Key load-bearing observations:

- **In the default gait, every leg's lower-link box carries more vertical
  weight than its own foot sphere.** In stance, the four lower-link boxes
  generate **`+0.544 N`** of forward (`+x`) push — **51.4%** of total stance
  forward thrust (feet: `+0.514 N`). Across the full gait, however, rear-swing
  lower-link dragging (`-0.367 N` each on `RL` and `RR`) produces a net
  horizontal braking impulse of **`-0.837 N·s`** opposing the feet's
  `+0.872 N·s`. During rear swing without foot contact, the swinging
  lower-link box carries **`1.01 N`** on average (`0.69–1.16 N`), actively
  supporting the dropping rear corner.
- **In the candidate gait, the feet carry the bulk of vertical load (80.4%)
  and all net forward propulsion (`+0.374 N·s` net impulse vs `-0.364 N·s`
  braking from the lower-link boxes).** Still, the ~20% vertical share borne by
  the lower-link boxes (peaking at `40.6%`) is not negligible grazing: it
  shares stance support on ~68% of stance steps and briefly catches `RL`/`RR`
  in late swing (372 / 327 steps, mostly alongside foot contact).

---

## 4. Options to Reach Foot-Only Support

The following options list what would have to change in the simulation model or
the gait to achieve foot-only floor support, without choosing among them. Note
that because the default simulated gait currently leans on lower-link contact
for 59.9% of vertical load and rear-swing support, removing lower-link floor
contact may change the simulated tilt, speed, or stability and would need to be
re-measured afterwards.

### Model-side options (geometry and contact)

1. **Reshape or further shorten the lower-link collision geom** (in
   [make_mjcf.py](../tools/make_mjcf.py)):
   - Keeping the current `14 × 12 mm` rectangular cross-section, the replay's
     recorded poses require box length `L_b ≤ 52.50 mm` (default) or
     `≤ 54.70 mm` (candidate) merely to stay above the foot sphere plane under
     observed pitch and roll, and `L_b ≤ 52.40 mm` (default) or `≤ 52.63 mm`
     (candidate) — a further `2.4–2.6 mm` shortening beyond the current
     `55.04 mm` — to stay above the floor plane given current foot penetration.
   - Replacing the untapered box near the tip with a tapered collision shape
     (e.g., a capsule of radius `≤ 3 mm` or convex hull narrowing to the foot
     sphere, or narrowing the lower section to match a tapered physical link)
     eliminates the rear-heel corner that drops below the sphere under pitch
     and roll.
   - Alternatively, setting `contype`/`conaffinity` on the lower-link box so
     only the foot spheres collide with the floor isolates pure foot-support
     dynamics, at the cost of no longer detecting genuine shin-floor impacts
     during a fall.
2. **Stiffen foot–floor contact compliance** (in
   [make_mjcf.py](../tools/make_mjcf.py)):
   - MuJoCo's default `solref = [0.02, 1.0]` lets a 3 mm foot sphere penetrate
     `0.6–2.6 mm` under `0.4–1.9 N`, which is the sole cause of **95.6%** of
     candidate lower-link contacts and **100%** of hold contacts in both runs.
   - Reducing `solref` time constant (or adjusting `solimp`) would shrink
     foot penetration well below the static box-to-foot clearance, though
     stiffer contacts can require a smaller timestep or solver tuning, and real
     hardware foot compliance remains unmeasured.
3. **Reconcile MJCF foot geometry with physical CAD v1**
   ([cad/make_parts.py](../cad/make_parts.py) and
   [FRAME_DESIGN.md](FRAME_DESIGN.md)):
   - Once hardware measurements are recorded for CAD v1, aligning the simulated
     foot primitive (currently a 3 mm sphere) and lower-link outline (currently
     a `14 × 12 mm` box) with the actual printed tapered link and foot pad
     avoids optimising for a collision-box artefact that does not match the
     printed part.

### Gait- and control-side options

4. **Reduce peak lower-link pitch angle `a1 + a2`:**
   - Smaller stride, smaller step height, or a straighter nominal leg posture
     keeps `a1 + a2` well below 40° throughout stance and swing (the candidate's
     30 mm stride / 8 mm step height already reduced commanded max `a1 + a2`
     from `43.06°` to `38.38°`, eliminating `pitch_over_40deg` contacts).
5. **Reduce dynamic pitch, roll, and hold asymmetry:**
   - Higher duty factor (e.g. `0.70` vs `0.50`) increases multi-foot support
     overlap, cutting peak nose-up pitch from `6.50°` to `2.18°` and peak roll
     from `8.34°` to `2.93°`, which nearly eliminated rear-swing hip drop and
     crutching.
   - Starting the hold from the symmetric neutral pose (`a1 + a2 = 27.3°`,
     static box margin `+1.522 mm`) rather than row 0 (`FL`/`RR` at
     `35.2°–36.5°`, margin `+0.41–0.56 mm`) would remove the hold's asymmetric
     two-leg pre-loading, while stiffer joint tracking or closed-loop posture
     control would reduce static knee deflection (`+1.1°` to `+1.6°` in hold)
     and dynamic body tilt during swing.

---

## 5. Caveats

- **Assumed model:** Actuator effort limit (±0.177 N·m), PD gains
  (`kp = 1.0`, `kv = 0.03`), absence of servo velocity/lag limits, contact
  parameters (`solref`, `solimp`, friction 1.0, 3 mm foot sphere), and
  uniform-box link inertias are simulation assumptions, not hardware
  measurements.
- **Comparison values only:** Every number in this document describes the two
  recorded MuJoCo configurations on the current model. No pass/fail criteria
  are defined.
- **Not evidence about the real machine:** Lower-link load sharing or contact
  clearance in MuJoCo does not establish whether the physical printed links
  graze or whether either gait walks on real hardware. Physical verification
  depends on CAD v1 hardware dimensions and Session 1 measurements.

---

## 6. Recorded Outputs and Reproduction

All analysis outputs are stored under
`simulation/lower_link_contact_study/`:

- [analyse.py](../simulation/lower_link_contact_study/analyse.py) — read-only
  analysis and exact-verification replay script.
- [recorded_analysis.json](../simulation/lower_link_contact_study/recorded_analysis.json) —
  metrics derived solely from the committed JSON/JSONL recordings and static
  model/trajectory geometry.
- [instrumented_replay.json](../simulation/lower_link_contact_study/instrumented_replay.json) —
  verified read-only MuJoCo replay outputs (per-geom contact point counts,
  penetrations, `Fz`/`Fx` force shares, joint/attitude kinematics, and
  clearance bounds).
- [trot_analyser_default.json](../simulation/lower_link_contact_study/trot_analyser_default.json)
  and
  [trot_analyser_candidate.json](../simulation/lower_link_contact_study/trot_analyser_candidate.json) —
  outputs from `tools/trot_result_analyser.py --phase-bins 40`.

To reproduce from the repository root (with MuJoCo 4.2.0, NumPy, and `g++`
available):

```sh
python3 simulation/lower_link_contact_study/analyse.py
python3 tools/trot_result_analyser.py --format json \
    simulation/integrator_study/implicitfast.json \
    --timeseries simulation/integrator_study/implicitfast.jsonl \
    --phase-bins 40 > simulation/lower_link_contact_study/trot_analyser_default.json
python3 tools/trot_result_analyser.py --format json \
    simulation/gait_candidate_study/candidate_stride30_step8_duty070_cycle08.json \
    --timeseries simulation/gait_candidate_study/candidate_stride30_step8_duty070_cycle08.jsonl \
    --phase-bins 40 > simulation/lower_link_contact_study/trot_analyser_candidate.json
```
