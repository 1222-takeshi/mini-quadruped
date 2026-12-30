# One-Command Session Runner (R5)

`tools/session_runner.py` executes a versioned session plan JSON end to end.
In `--dry-run` mode it exercises the full flow offline against the Nano serial
mock (`tools/nano_serial_mock.py`) and records a canonical HILS log
(`tools/hils_log.py`). Real serial mode is implemented behind an explicit
two-flag safety gate and has not been tested against hardware.

## Session kit

Use `session_plans/session1_arrival_inspection.json` to rehearse or run the
arrival inspection end to end.

Dry-run rehearsal (no hardware):

```sh
python3 tools/session_runner.py session_plans/session1_arrival_inspection.json --dry-run --output-dir session1_arrival_rehearsal
```

Real run on arrival day (replace `<port>`, for example `/dev/ttyUSB0`):

```sh
python3 tools/session_runner.py session_plans/session1_arrival_inspection.json --port <port> --i-understand-real-hardware --output-dir session1_arrival
```

Have on the desk (from [SESSION1.md](SESSION1.md)):

- **Parts:** 10x MG90S servos (8 active + 2 spares) with horns and screws,
  Arduino Nano (clone) + USB cable (mini-B), PCA9685 16ch board, 2S Li-Ion
  (7.4 V) pack + UBEC (5–6 V) + jumper leads.
- **Tools:** servo tester, digital calipers/ruler, small Phillips screwdriver,
  stand or block (tall enough to hold the robot with feet clear of the desk),
  printed CAD v1 frame + M3 fasteners per [ASSEMBLY.md](ASSEMBLY.md) (for
  Sections 2–3).
- **Host:** PC with `arduino-cli`, a 9600 bps serial terminal, and this repo
  checked out.
- **Power rules:** follow [BRINGUP.md](BRINGUP.md#power-and-safety-rules-all-stages)
  throughout — never power servos from the Nano 5 V pin or USB; tie Nano,
  PCA9685 logic, and UBEC grounds together; keep the battery disconnected while
  wiring.

## Operator Flow and Responsibility Split

The runner is designed around a strict separation of duties so a bench session
can be launched with one command and minimal manual transcription:

| Actor | Responsibilities |
|---|---|
| **Session runner (`tools/session_runner.py`)** | Runs mandatory preflight checks, opens the mock or guarded serial transport, reads the boot banner, sends each serial command in plan order, matches replies against regex patterns, captures named fields, writes the HILS JSONL log, records a step-by-step transcript, builds the missing-data checklist, and generates the session summary. |
| **Human operator** | **Only** performs physical bench actions (unloading the robot, checking wiring/common ground, powering rails, taking multimeter readings, observing motion/heat) and explicit safety confirmations (`yes` to proceed or anything else to abort). |

```text
  One command launched
          │
          ▼
  1. Mode safety gate
     ├── --dry-run  ────────────────────────────► MockNano (no hardware)
     └── real mode  ── requires BOTH --port AND --i-understand-real-hardware
                       (refuses with exit code 2 if either is missing)
          │
          ▼
  2. Mandatory preflight checks (PASS / FAIL lines, never silently skipped)
     • profile_validity             (tools/check_profile.py logic)
     • dynamics_inputs_validity     (tools/check_dynamics_inputs.py logic)
     • firmware_compile_size_record (quadruped_nano.ino + docs/BRINGUP.md)
     └── Any FAIL halts immediately before serial stages
          │
          ▼
  3. Ordered plan stages
     • physical_pause  ──► Dry-run: auto-acknowledged (captures stay missing)
                       ──► Real mode: human performs physical action, confirms
                           safety, and enters optional bench observations
     • serial_commands ──► Sends commands, checks regex reply patterns,
                           extracts captures, logs every exchange to HILS JSONL
          │
          ▼
  4. Artifacts written to output directory
     • transcript.jsonl   (step-by-step execution record)
     • hils_log.jsonl     (canonical HILS JSONL, replayable)
     • missing_data.md / missing_data.json  (uncaptured plan-required fields)
     • summary.md / summary.json            (preflight, counts, status)
```

## Dry-Run Usage (No Hardware)

Run the sample Session 1 unloaded bench plan against the Nano serial mock:

```sh
python3 tools/session_runner.py session_plans/sample_session1.json --dry-run --output-dir session_output
```

What happens during `--dry-run`:

1. **Preflight checks always run first** and emit explicit `PASS` or `FAIL`
   lines for every mandatory check:
   - `profile_validity`: runs the `tools/check_profile.py` schema, provenance,
     and CAD/firmware/URDF consistency checks on
     `profile/mini_quadruped_profile.json`.
   - `dynamics_inputs_validity`: runs `tools/check_dynamics_inputs.py` against
     `simulation/dynamics_params.json`, `mini_quadruped.urdf`, and
     `simulation/scenarios/`.
   - `firmware_compile_size_record`: verifies that the Nano compile-size record
     (Flash and static SRAM bytes) is present in
     `software/firmware/quadruped_nano/quadruped_nano.ino` and matches
     [BRINGUP.md](BRINGUP.md#nano-compile-size).
   - If any preflight check fails, all three checks are still reported (none is
     silently skipped), remaining stages are marked `skipped`, no serial
     transport is opened, and the runner exits with code `1`.
2. **Physical-action pauses** are printed and recorded as
   `dry_run_auto_acknowledged`. Physical measurements are **never invented** in
   dry-run, so physical fields declared in `required_fields` intentionally
   appear in the missing-data checklist (even if a plan sets a `dry_run_value`
   placeholder, simulated values and serial captures are tracked by provenance
   and never satisfy `physical_action` requirements).
3. **Serial stages** run against `MockNano` (`tools/nano_serial_mock.py`) with
   deterministic synthetic timestamps in `hils_log.jsonl`. Any reply mismatch
   or timeout stops further serial commands immediately and exits with code `1`.
4. **Outputs** written into `--output-dir` (default: `session_output`):
   - `transcript.jsonl` — one JSON record per preflight check, physical pause,
     boot banner check, and serial command step.
   - `hils_log.jsonl` — canonical versioned HILS log (`schema: "hils-log"`,
     `schema_version: 1`) verifiable with `tools/hils_log_replay.py`:
     ```sh
     python3 tools/hils_log_replay.py session_output/hils_log.jsonl --check
     ```
     Any prior `hils_log.jsonl` in `--output-dir` is removed at session start so
     a failed or aborted rerun cannot leave a stale log behind.
   - `missing_data.md` and `missing_data.json` — checklist of every
     `required_fields` entry in the plan, putting missing `physical_action`
     fields first (with reason) ahead of other missing fields and captured
     fields (with value, stage, and step).
   - `summary.md` and `summary.json` — overall status, mode, single next
     action, preflight table, step counts (including physical fields still
     needed), captured values, and artifact filenames.

Pass `--strict-required-fields` to exit with code `1` if any `required_fields`
entry remains uncaptured at the end of a run.

## Real Serial Mode Safety Gate

Real serial execution is **refused by default**. Calling the runner without
`--dry-run` fails immediately with exit code `2` (creating no output directory
and touching no serial device) unless **both** full flags are explicitly
supplied (long-option abbreviations are disabled):

- `--port <device>` (for example `/dev/ttyUSB0`)
- `--i-understand-real-hardware`

Combining `--dry-run` with `--port` or `--i-understand-real-hardware` is also
refused with exit code `2`.

Before running against a real Nano on the bench (when hardware is ready):

1. Follow all power, common-ground, and unloading safety rules in
   [BRINGUP.md](BRINGUP.md#power-and-safety-rules-all-stages).
2. Rehearse the exact plan in `--dry-run` first to verify preflight checks and
   command reply patterns.
3. Launch real mode with both flags:
   ```sh
   python3 tools/session_runner.py session_plans/sample_session1.json --port /dev/ttyUSB0 --i-understand-real-hardware --output-dir session_output
   ```
4. At each `physical_pause` stage, perform the listed physical check on the
   bench, type `yes` only when safe (any other response aborts cleanly before
   the next serial stage), and enter any requested physical measurement (or
   leave blank to record it in the missing-data checklist).

Real serial mode imports `pyserial` on demand; `--dry-run` uses the Python
standard library only.

## Session Plan JSON Structure

See `session_plans/sample_session1.json` for a complete example (`schema:
"session-plan"`, `schema_version: 1`):

- `serial` — optional serial settings (`baud_rate`, `timeout_s`,
  `read_boot_banner`, `boot_banner_pattern`).
- `required_fields` — list of `{key, description, source}` entries tracked by
  the missing-data checklist (`source` is one of `serial_capture`,
  `physical_action`, `preflight`, or `operator_note`).
- `stages` — ordered list of stage objects:
  - `type: "preflight"` — optional explicit first stage listing checks from
    `profile_validity`, `dynamics_inputs_validity`,
    `firmware_compile_size_record`. Even if omitted, all three mandatory checks
    run first and report explicit pass/fail lines.
  - `type: "physical_pause"` — human `instruction`, `safety_confirmation`, and
    optional `captures` (`{key, prompt, dry_run_value}`).
  - `type: "serial_commands"` — ordered `steps`, each with `id`, `command`,
    `expected_pattern` (Python regex; named groups `(?P<key>...)` capture
    values automatically), optional `description`, and optional `capture_as`
    (captures the full stripped reply under that key).

## Arrival-Day Flow (`session1_arrival_inspection.json`)

`session_plans/session1_arrival_inspection.json` turns SESSION1 Section 0
(arrival inspection) into a runnable plan. Rehearse it first, then run it for
real on arrival day:

```sh
# Rehearsal: no hardware, nothing is measured.
python3 tools/session_runner.py session_plans/session1_arrival_inspection.json \
  --dry-run --output-dir session1_arrival_rehearsal

# Arrival day: physical stages prompt for each value; serial stage needs the Nano.
python3 tools/session_runner.py session_plans/session1_arrival_inspection.json \
  --port <port> --i-understand-real-hardware --output-dir session1_arrival
```

Stages, in order:

1. **preflight** - the three mandatory checks.
2. **servo_count_health** - MG90S count (10) and tester sweep health. Recorded
   as `operator_note` fields (`servo_count_ok`, `servo_health_ok`), not profile
   slots.
3. **servo_body_dimensions** - worst (largest) of three samples for
   `servo_body_l/w/h`.
4. **servo_flange_horn_spline** - `flange_hole_spacing`, `flange_hole_diameter`,
   `horn_hole_pitch_diameter`, `servo_plug_height`.
5. **battery_dimensions** - `battery_l/w/h` of the 2S Li-Ion pack.
6. **pca9685_nano_dimensions** - `pca9685_l/w`, `nano_l/w`.
7. **serial_arrival_checks** - `?` (help banner) and `i` (PCA9685 status),
   captured as `pca9685_boot_status` and `pca9685_write_failures`.

The 14 `physical_action` required fields use exactly the keys of the unmeasured
slots in `geometry.measured` of `profile/mini_quadruped_profile.json`. No
capture carries a `dry_run_value`, and the runner never lets simulated values
satisfy a physical field, so the dry-run rehearsal reports all 14 as missing
(`physical_missing_count: 14`). That is the expected honest state; only values
typed by the operator in real mode count. Afterwards, transcribe the recorded
values into the profile and FRAME_DESIGN.md per SESSION1.md Section 0.
`tools/test_session1_arrival_plan.py` guards the key match and the rehearsal
state.

## Applying Captures to the Profile (`profile_apply_captures.py`)

After a real-hardware run, write the physical measurements into
`profile/mini_quadruped_profile.json`:

```sh
python3 tools/profile_apply_captures.py session1_arrival/missing_data.json --date 2026-01-31
python3 tools/profile_apply_captures.py measurements.txt   # simple key=value lines
python3 tools/profile_apply_captures.py captures.json --dry-run   # report only
```

Input is either the runner's `missing_data.json` (only `captured` items are
used) or a `key=value` text file (`#` comments allowed; treated as
operator-typed physical values). A key maps to `geometry.measured.<key>`, or
is a full dotted profile path; keys with no matching slot (for example
`pca9685_boot_status`) are ignored and listed.

Each applied slot gets the value, `status: measured`, `provenance.source`
`physical_action/operator_input`, a note naming the capture origin, and
`recorded_at` (`--date`, default today). Safety rules:

- An already-measured slot is refused unless `--force`.
- Simulated or serial-sourced values (`dry_run_value`, `mock_serial`,
  `real_serial`, `simulated: true`) are refused for physical slots.
- Any refusal aborts the whole run. The result is checked with
  `profile_loader.validate_profile`; on failure nothing is written. Writes go
  to a temp file in the same directory and are renamed over the profile.

The tool then prints the slots that remain `unmeasured` and the
`export_cad_measurements` diff (before -> after), i.e. what
`cad/apply_measurements.py` will now receive. Exit codes: 0 ok, 1 refused or
invalid, 2 usage/IO error.

## Servo Bench Characterisation (`servo_bench.json`)

`session_plans/servo_bench.json` prepares the single-channel bench
characterisation called for in the [TROT_DIAGNOSIS.md](TROT_DIAGNOSIS.md#synthesis-what-the-diagnosis-established-and-what-remains-open)
synthesis (loaded servo tracking, actual neutral hold behaviour, and per-leg
offsets). It uses only existing Nano firmware serial commands (`?`, `i`, `n`,
`s 0 <deg>`) without enabling gait (`g`) and records `leg_joint_label`,
`neutral_offset_note`, `observed_direction`, `visible_lag_or_overshoot`, and
`hold_drift` as free-text `operator_note` captures (observation only, no
numeric pass/fail criteria).

Run a dry-run rehearsal against the mock or a guarded real-hardware bench
session with one command:

```sh
# Dry-run rehearsal against MockNano (operator observations stay missing):
python3 tools/session_runner.py session_plans/servo_bench.json \
  --dry-run --output-dir session_output

# Real bench session (requires both --port and --i-understand-real-hardware):
python3 tools/session_runner.py session_plans/servo_bench.json \
  --port <port> --i-understand-real-hardware --output-dir session_output
```

Summarise the resulting HILS log (per-channel command counts, command timing
gaps, and remaining missing capture fields) with `tools/servo_bench_summary.py`:

```sh
python3 tools/servo_bench_summary.py session_output/hils_log.jsonl
```

When `session_output/missing_data.json` sits beside `session_output/hils_log.jsonl`,
the summary tool loads it automatically; pass `--missing-data` or `--plan` to
override, or `--format json` for machine-readable output.

Reading a dry-run summary: the mock log is simulated data with no operator
pauses, so timing gaps and serial-captured values are rehearsal artefacts. The
`Notes:` section derives its clock and PCA9685 statements from the log itself
(observed command gaps and recorded `pca9685` snapshots), so a fault-injected
or differently-paced mock log is described as such. The summary
labels them in its `Notes:` section and marks mock-captured values
`[simulated]`. Known limitation: the step stage sends all 7 `s 0 <deg>`
commands back-to-back (the plan has no dwell), so on hardware the servo may not
settle between steps; the real log's command gaps show how fast they went.

## First Gait Tuning (`gait_tuning.json`)

`session_plans/gait_tuning.json` is the first gait-tuning session. It assumes
the robot already stands, so it comes **after** the earlier sessions:

1. preflight (the three mandatory checks, also run first by every plan),
2. arrival inspection (`session1_arrival_inspection.json`),
3. bench (`servo_bench.json`),
4. this plan (`gait_tuning.json`).

It uses only existing firmware commands (`?`, `i`, `n`, `u`, `g`) and no
firmware changes. Each stage sets `u 36 <duty> 0` (firmware-default stride,
no turn; cycle stays at the default 1600 ms), starts gait with `g`, pauses for
the operator to observe, then stops with `g` and returns to `n`:

1. legs-in-air trot at duty 0.60,
2. legs-in-air trot at duty 0.65,
3. short floor trot at duty 0.60 with the operator supporting the frame by hand.

Duties 0.60 and 0.65 are the values with recorded results in
[DUTY_STUDY.md](DUTY_STUDY.md) and the stability tool (host kinematic margin
and simulation only). Those results do not show that either duty walks, so the
plan records observations only, with no numeric pass/fail criteria. Each stage
captures three free-text `operator_note` fields: visible stability, veer
direction, and any fall and its direction. The runner cannot send commands
while a pause is open, so the pause text tells the operator to disconnect
servo power on a stall, continuous buzz, Nano reset, or hot UBEC/battery.

```sh
# Rehearsal against MockNano (operator observations stay missing):
python3 tools/session_runner.py session_plans/gait_tuning.json --dry-run --output-dir gait_tuning_rehearsal

# Real session: the one command (both flags are required):
python3 tools/session_runner.py session_plans/gait_tuning.json --port <port> --i-understand-real-hardware --output-dir gait_tuning
```

## Tests

Run the session runner test suite (dry-run end-to-end, real-hardware refusal
without flags, preflight failures, missing-data detection, and plan schema
validation):

```sh
python3 tools/test_session_runner.py
python3 tools/test_session1_arrival_plan.py
python3 tools/test_servo_bench_summary.py
python3 tools/test_gait_tuning_plan.py
python3 tools/test_profile_apply_captures.py
```
