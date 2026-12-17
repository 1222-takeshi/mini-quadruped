# Numeric Calibration Offset Record: Design Note

**Status: read-only prototype for synthetic v2 records.** Run
`python3 tools/servo_calibration_v2_preview.py --dir DIR` with a synthetic
`calibration.json`. Exit 0 means the offset preview is complete, 2 means
validation found a problem or missing input, and 1 means the file could
not be loaded as a synthetic v2 record. For v1 records, use the existing
recorder and preview.

`python3 tools/servo_calibration_v2_recorder.py --dir DIR` writes such a
record from the bundled Nano mock only: same channel order and commands as
the v1 recorder, `neutral_cmd_deg` stored as typed (blank or `unknown`
stays `null`), save after every step, resume, and `--check` for missing
steps. It computes nothing; the preview above does the derivation. The v1
recorder and its records are unchanged.

Everything below is derived from the current sources: `tools/servo_calibration_recorder.py`,
`tools/servo_calibration_preview.py`, `software/gait.hpp` / `gait.cpp`,
`software/firmware/quadruped_nano/quadruped_nano.ino`,
`software/check_params.py`, [BRINGUP.md](BRINGUP.md#stage-b---per-servo-calibration-issue-4)
Stage B and [SESSION1.md](SESSION1.md) Section 2. Nothing was measured or
flashed. All numbers in examples are arithmetic on documented constants, not
measurements.

## 1. Problem

The recorder stores `offset` as free text (or the string `"unknown"`), because
no source defines its unit, sign, or reference. The preview therefore prints
the note verbatim and refuses to propose `hip_offset` / `knee_offset`. The
operator still has to turn prose into numbers by hand and type them into two
places (`GaitConfig` and the sketch). This note defines a numeric record that
removes that ambiguity without computing, validating against, or accepting
anything the repo has not already defined.

## 2. What the sources fix today

| Fact | Source |
|---|---|
| `servo_deg = servo_center + dir * joint_deg + offset`; offset is added after `dir`, so `dir` does not flip it. | `gait.hpp` header, `to_servo_angles()`, sketch lines 123-124, 215-216 |
| Unit of the command is servo degrees: 0..180 maps linearly to 500..2500 us. | `setServoAngle()` |
| `setServoAngle()` silently clamps to [0, 180]. `make test` requires every generated command within [0, 180]. | sketch, `test_main.cpp` |
| Defaults: `hip_offset = {0,0,0,0}`, `knee_offset = {-25,-25,-25,-25}`. | `gait.hpp`, BRINGUP |
| Reference neutral: joint hip -33.5 deg, knee +60.8 deg, so default commands 56.5 / 125.8 (both assume `dir = +1`). | BRINGUP, SESSION1 |
| C++ has per-leg `hip_offset` and `knee_offset`. The sketch has per-leg `HIP_OFFSET[4]` but one scalar `KNEE_OFFSET`. | `gait.hpp`, sketch line 50 |
| `check_params.py` passes the knee check only if all four C++ knee offsets equal the scalar. | `check_params.py` |
| The recorder sends `n` and `neutral +/- 20` using the default neutral commands (56.5 / 125.8) regardless of any recorded `dir`. | recorder `JOINTS`, `_steps()` |
| Recorder `offset` is a prompt answer of any text; loader validates only `commands`. Preview prints strings and flags non-strings. | recorder `_prompt`, `Record.__init__`, preview |

Pre-existing gaps this note touches but does not fix:

- `_done()` treats any non-null `offset` as recorded, so the string
  `"unknown"` counts as done in `--check`.
- The loader accepts `direction: 5` and `offset: [1]` (an existing test pins
  this), and Python's `json` also accepts `NaN` / `Infinity` literals.
- `direction` is stored as the strings `"+1"` / `"-1"`.

## 3. Options for what the number means

| # | Stored quantity | Pros | Cons |
|---|---|---|---|
| 1 | Final absolute `offset` (servo deg), as in the BRINGUP table column | Pastes straight into `gait.hpp` and the sketch | Operator must do the arithmetic with `dir` and the knee default of -25. A typo of 25 for -25 passes any type check. |
| 2 | Delta from the compiled default | Zero-centered | Silently wrong if the default ever changes. Hides which absolute value is meant. |
| 3 | Signed residual error at the default neutral | Matches the words "measure the remaining error" | Sign of "error" (pose minus model, or correction to apply) is exactly what is ambiguous today. Depends on `dir`. |
| 4 | **Measured neutral command**: the servo command (servo deg) at which the joint sits at the reference neutral pose | A directly observable absolute number, found with the existing `s <ch> <deg>`. No sign convention to get wrong. The offset is derived, never typed. | Needs one documented derivation step, and the reference joint angles. |

## 4. Proposed format (schema `servo-calibration-record/2`)

Per channel entry (`FL_hip` .. `RR_knee`, same keys and order as today):

```json
{
  "channel": 1, "leg": "FL", "joint": "knee",
  "direction": "+1",
  "neutral_cmd_deg": 125.8,
  "offset_note": "free text, optional",
  "safe_range": "free text, unchanged"
}
```

and one top-level block that makes the numbers self-describing:

```json
"reference": {
  "formula": "servo_deg = servo_center + dir * joint_deg + offset",
  "unit": "servo_deg",
  "servo_center": 90.0,
  "neutral_joint_deg": {"hip": -33.5, "knee": 60.8}
}
```

Rules:

- `neutral_cmd_deg`: JSON number or `null` (not yet measured). Servo degrees,
  the value passed to `s <ch> <deg>` when the joint was observed at the
  reference neutral pose. It is an observation, so it is stored as typed and
  never rounded or clamped by the tool.
- `direction` keeps today's `"+1"` / `"-1"` strings. The number is only valid
  together with the `direction` recorded in the same entry, because the
  derivation uses `dir`. If `direction` is changed later, `neutral_cmd_deg`
  must be re-measured (the recorder already asks `direction` before the
  numeric step, so the prompt order is correct).
- `reference` is copied from BRINGUP at record creation. It pins the
  constants the derivation used, so a later change to the model or docs makes
  an old record detectably stale instead of silently reinterpreted.
- `offset_note` is the legacy free-text field, kept for observations that do
  not fit a number. It never feeds computation.

### Sign, unit and reference, stated once

- **Unit:** servo degrees (commanded angle). Not joint degrees, not us. The
  model assumes servo and joint degrees move 1:1; this note does not
  re-verify that for the knee linkage.
- **Reference:** the BRINGUP reference neutral pose (foot `x = 0`, `z = 95 mm`).
- **Sign:** `offset` is the additive term in the formula above. A positive
  offset raises the commanded servo angle, independent of `dir`. Which way
  the leg then moves is a function of mounting and `dir` and is not claimed.

### Derivation (done by the preview, not by the recorder)

```text
offset = neutral_cmd_deg - servo_center - dir * neutral_joint_deg
```

Illustrative arithmetic on documented constants (not measurements):

- Knee, `dir +1`, `neutral_cmd_deg 125.8`: `125.8 - 90 - 60.8 = -25.0`,
  the compiled default.
- Hip, `dir +1`, `56.5`: `56.5 - 90 - (-33.5) = 0.0`, the compiled default.
- Hip, `dir -1`, `123.5`: `123.5 - 90 - (-1)(-33.5) = 0.0`. With `dir -1`
  the same zero offset needs command 123.5, not 56.5. This is why `dir` must
  accompany the number. It also means the recorder's `n` and sweep commands
  (which assume `dir +1`) are mirrored for a reversed servo until the sketch
  is edited.

Reference angles are documented to 0.1 deg, so a derived offset carries up to
about 0.05 deg of rounding from them. The preview should print the derivation
inputs next to the result. Taking the angles from the IK instead of the
rounded docs is an open item (section 9).

The recorder keeps its current promise: it computes nothing. Only the
read-only preview gains the arithmetic above, and it prints, never writes.

## 5. The per-leg knee issue

The record is per channel, so it can always hold four distinct knee values.
The constraint is downstream:

| Target | Per-leg knee offsets |
|---|---|
| `GaitConfig.knee_offset` | supported |
| Sketch `KNEE_OFFSET` (scalar, used at lines 124 and 216) | **not supported** |
| `check_params.py` knee check | passes only if C++ values all equal the scalar |

Design:

1. Recording is never blocked by the firmware limitation. Four values are
   recorded as measured.
2. The preview prints `knee_offset = {a, b, c, d}` for `gait.hpp`. For the
   sketch it prints a scalar only when all four derived knee offsets are
   exactly equal. Otherwise it states that a firmware change is required and
   proposes no scalar. It must not average or pick one.
3. The firmware change (`KNEE_OFFSET[4]` at both use sites) is a separate
   behavior-change PR. It must update `check_params.py` (array regex) and
   its tests in the same PR, because the current check would otherwise fail
   by design. SESSION1 Section 2 already anticipates the conversion.
4. Order everywhere is FL, FR, RL, RR, matching `JOINTS`, `Leg` indices, and
   `CH_KNEE = {1,3,5,7}`.

## 6. Legacy free-text migration

Today's records are all `"transport": "mock"`, so they hold no hardware
measurement. The offset text has no unit, sign, or reference, and may be an
observed error, a correction, or a final value.

- **No automatic parsing.** `"about +3 deg (note)"` is never turned into a
  number. Any guess would be an invented value.
- Version `/1` files stay readable. The recorder and preview keep today's
  behavior for them (verbatim notes, offsets unavailable).
- An explicit, opt-in migration writes a new `/2` file next to the old one
  and never edits in place. Per channel: `offset` is copied verbatim to
  `offset_note`; `neutral_cmd_deg` is `null`; `direction`, `commands`,
  `horn_fit`, `safe_range` and unknown fields are preserved; `transport` is
  preserved.
- The migrated record is incomplete by construction until a person measures
  and enters the numbers. Since `/1` data is mock-only, re-recording is an
  equally valid path and the migration is optional convenience.
- Schema string is the guard: a `/1` tool given a `/2` file already refuses
  it (`schema != SCHEMA`), so an old reader cannot misread the new meaning.
  A `/2` reader must refuse unknown future schema strings the same way.

Why a bump rather than additive fields in `/1`: the `/1` loader preserves
unknown fields, so extra keys would load, but old tools would then report a
"complete" record whose numeric fields they ignore, and `reference` would be
unchecked. A bump makes the semantic change explicit.

## 7. Validation without invented limits

Allowed checks are those the repo already defines or that are pure type and
arithmetic facts:

| Check | Basis |
|---|---|
| `neutral_cmd_deg` is a JSON number or null; not bool, string, list | type |
| Finite: reject `NaN`, `Infinity`, `-Infinity` (accepted by Python `json` by default, so the loader needs `parse_constant`) | type |
| `direction` is exactly `"+1"` or `"-1"` before any offset is derived | existing preview rule |
| `reference` equals the constants the tool was built with, else "stale record" | self-consistency |
| Channel identity (leg, joint, channel number) | existing preview rule |
| Duplicate JSON keys rejected | existing loader |
| Derived command at the neutral and at `neutral +/- 20` (the recorder's `SWEEP_DEG`) lies in [0, 180]. Otherwise report "would be silently clamped by `setServoAngle()`". | existing firmware clamp and `make test` range |
| Derived values for emission, once all four knee values are known, round-trip through `to_servo_angles` to the recorded `neutral_cmd_deg` | formula identity |
| Print `derived - compiled default` as information | no pass/fail |

Explicitly **not** decided here, and not to be added by an implementation
without a separate decision backed by data:

- a maximum `|offset|` or "typical" offset range;
- a tolerance between `neutral_cmd_deg` and the model neutral;
- a resolution or number of decimals the operator must use;
- a pass/fail on how far an offset is from the default;
- any change to Stage B acceptance ("commanded neutral pose matches the
  reference pose on all four legs").

The [0, 180] check is a representability check against limits that already
exist, not a calibration acceptance. It tells the operator a recorded value
cannot be commanded as written; it does not say the calibration is good.

Completeness: `null` means not recorded and keeps `--check` at "incomplete".
An operator who answers "unknown" leaves the field `null` and can say why in
`offset_note`. This differs from `/1`, where `"unknown"` counts as done
(section 2). It is listed as a decision in section 9.

## 8. Test plan (host only, no hardware, no firmware flash)

Add with the implementation PR, following the existing `unittest` and mock
pattern in `tools/`:

1. **Recorder:** numeric prompt accepts `125.8`, `-25`, `1e1`; rejects `abc`,
   `nan`, `inf`, empty (stays `null`); `skip` / `quit` / resume keep saved
   numbers; the byte-for-byte command sequence is unchanged (no new command,
   still no `g`); atomic save and unknown-field preservation still hold.
2. **Loader:** `/2` rejects bool, string, list, `NaN`, `Infinity`; rejects
   `/1`-shaped `offset` text under `/2`; rejects duplicate keys; refuses unknown
   schema strings; `/1` files still load in the legacy path.
3. **Preview derivation:** table of (`dir`, joint, `neutral_cmd_deg`) to
   offset using the section 4 examples, including the `dir -1` case; exit
   code stays 2 until every field is present and valid; output never claims
   hardware verification; no file is written.
4. **Per-leg knee:** four equal knees print a sketch scalar; unequal knees
   print the `gait.hpp` array and the firmware-change notice, with no scalar.
5. **Clamp report:** a value whose neutral or `+/- 20` point leaves [0, 180]
   is reported as clamped; a value inside is silent. No other threshold exists.
6. **Round-trip:** a derived offset fed through the formula reproduces
   `neutral_cmd_deg`; ideally against `to_servo_angles` via a small host tool
   rather than a Python copy, so the formula is not duplicated.
7. **Migration:** `/1` input leaves the source byte-identical; output has
   `offset_note` equal to the old text, `neutral_cmd_deg` null, preserved
   `transport: mock`; a free-text offset never produces a number.
8. **Consistency:** after the firmware array change (separate PR), extend
   `check_params.py` tests for per-leg `KNEE_OFFSET[4]`; keep `make test` and
   `python3 software/check_params.py` green.
9. **Docs:** `SESSION1.md` and `BRINGUP.md` wording is updated with the
   implementation and covered by the existing doc-consistency tests.

## 9. Recommendation and open items

Adopt **option 4 with schema `/2`**, in three small steps:

1. **Step 1 (format and preview):** `/2` loader with strict numeric
   validation, `neutral_cmd_deg` prompt in the recorder, derivation and
   per-leg printing in the preview, optional migration. Recorder still never
   computes. No firmware or `gait.hpp` change.
2. **Step 2 (firmware):** per-leg `KNEE_OFFSET[4]` with `check_params.py` and
   tests in one PR. Only needed if the measured knee values actually differ.
3. **Step 3 (docs):** update the BRINGUP recording table and SESSION1 text to
   say what the recorded number is.

Rationale: it stores the one thing a person can observe with the existing
`s` command, leaves the sign-sensitive arithmetic to code that prints its
inputs, needs no hardware-derived limit, and keeps the recorder's "computes
nothing" rule intact.

Open items:

- Decide whether `null` (not `"unknown"`) is the only incomplete marker, and
  whether to also tighten the `/1` `_done()` behavior (a separate change).
- Decide whether reference joint angles come from the rounded docs (0.1 deg)
  or from the IK at `z = 95 mm`.
- A numeric `safe_range` (servo-degree min/max) would let the cross-check in
  BRINGUP step 6 be automated. It follows the same pattern but is not
  designed here, and any range values must come from measurement.
- Decide the exact prompt wording and the migration command name in the
  implementation PR.
- Real servos, horn spline steps, and linkage ratio are unmeasured. The
  1:1 servo-to-joint assumption is inherited from the model, not verified.
