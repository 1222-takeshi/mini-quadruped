# Posture response evaluation (R6)

`tools/posture_response_eval.py` compares two strategies over synthetic
disturbance cases using the deterministic approximation in
`tools/dynamics_scenario_runner.py`.

> **Important: comparison numbers only.** This is NOT a physics engine and
> defines **no pass/fail criteria**. The results are not evidence about the
> real robot. **Firmware changes wait for real posture data** (the
> `docs/POSTURE.md` Phase 1-2 logs); nothing here justifies changing
> `software/firmware/`.

```sh
python3 tools/posture_response_eval.py                  # markdown table
python3 tools/posture_response_eval.py --format json
python3 tools/posture_response_eval.py --case tilt_pitch --case lag_FR
python3 -m unittest tools.test_posture_response_eval
```

## Strategies

- **open_loop** — the current firmware behaviour: the gait ignores tilt.
- **compensated** — body-tilt proportional foot-height adjustment, following
  `docs/POSTURE.md` Phase 3: each leg's `hip_height` target is offset by
  `Kp * tilt estimate`, capped at +/-8 mm. Signs follow `software/posture.hpp`
  (pitch > 0 nose down, roll > 0 left side up): nose down extends the front
  legs and shortens the rear; left side up shortens the left legs and extends
  the right. `Kp = 0.2 mm/deg` is a small documented choice, not tuned. The
  estimate is the model's own tilt from the previous gait step (one-step
  delay); the complementary filter and sensor noise are not modelled.

## Cases (synthetic)

`zero` (reference), `tilt_pitch` (+5 deg), `tilt_roll` (+5 deg), `slip_FL` and
`slip_RR` (one foot's friction x0.25), `lag_FR` (one leg's servo lag 0.15 s),
and `combined`. They run on the `gait_straight` scenario by default.

## Model

Per gait step the tool reuses the runner's cycle phase indexing, foot / IK /
FK / servo mapping and per-leg servo lag stepping. Slip uses the runner's
phase-split friction accounting, now exposed as `leg_step_slip()` (the runner
output is unchanged; its tests still pass), called with a per-leg friction
coefficient. Added here:

- **Tilt** = initial tilt + a kinematic term from the stance feet: the body is
  assumed to ride on its stance feet, so left/right and front/rear stance-foot
  height differences over the hip spans (track 72 mm, wheelbase 90 mm, the
  `stability_check.cpp` hip defaults) give roll and pitch. Open loop has no
  restoring term, so an initial tilt simply persists; this is a deliberate
  toy assumption, not a claim about real passive stability.
- **Tilt does not feed back into slip or friction.** Friction loss changes
  slip only; tilt and slip are coupled only through the foot-height offsets.

## Reported per case and strategy

- final pitch / roll / tilt magnitude: mean over the last full gait cycle;
- total foot slip (mm) from the runner's accounting;
- cycles to settle: first cycle after which the per-cycle mean tilt magnitude
  changes by less than 0.05 deg in every later cycle (`not settled` if never).
  "Settled" means "stopped changing", not "reached zero";
- divergence flag: tilt beyond 45 deg, non-finite, last-cycle peak more than
  2x the first-cycle peak and more than 1 deg higher, or a compensated foot
  target that leaves the leg's reach (the run stops there).

These thresholds are reporting conventions, not acceptance criteria.

## Limits

- Not a physics engine: no rigid-body dynamics, contact, or ground compliance.
- One diagonal pair is on the ground during a trot, so one stance-foot
  deviation is attributed to both pitch and roll (aliasing); the
  compensation therefore cannot independently level both axes.
- Friction and servo lag come from scenario sweep placeholders, not
  measurements; the IMU, filter latency and noise are not modelled.
- Compensation is proportional only, with no integral term, so a residual
  tilt remains by construction.
- Results from this tool must not be used to tune or adopt firmware gains;
  that decision follows the fixed go/no-go criteria in `docs/POSTURE.md`.
