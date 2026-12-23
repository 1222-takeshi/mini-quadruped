# Session 1 Hardware Runbook

First hands-on hardware session runbook (Issue #38). Brings newly arrived parts from unboxing through firmware bring-up, per-servo calibration, and the first static stand, tying together [FRAME_DESIGN.md](FRAME_DESIGN.md), [ASSEMBLY.md](ASSEMBLY.md), and [BRINGUP.md](BRINGUP.md) in execution order.

**Done looks like:** Nano flashed with `quadruped_nano.ino`, PCA9685 verified on I2C (`0x40`) with clean 50 Hz PWM on channels 0–7, all 4 legs calibrated and synced in firmware + C++ config, and the assembled robot standing level at the neutral pose on a flat surface (no walking yet — gait testing is Stage C / Issue #5; the optional MPU-6050 in [POSTURE.md](POSTURE.md) is deferred to Issue #7 and the firmware runs without it).

**Actor tags:** `[user]` = physical bench action; `[pm]` = host commands, code edits, and issue logging.

**Inventory premise (user decision, 2026-12-02):** parts listed in the inventory ledger are treated as ownership-confirmed. The PCA9685 (2 units in the ledger) and the Nano clone (10 units) are therefore on hand by premise - this runbook does not verify their existence. Pick one unit of each, note which units were used on the session issue, and spend the session on the wiring and assembly checks below.

**Before starting — have on the desk:**
- Parts: 10x MG90S servos (8 active + 2 spares) with horns and screws, Arduino Nano (clone) + USB cable (mini-B, per the user's confirmation 2026-12-05), PCA9685 16ch board, 2S Li-Ion (7.4 V) pack + UBEC (5–6 V) + jumper leads.
- Tools: servo tester, digital calipers/ruler, small Phillips screwdriver, stand or block (tall enough to hold the robot with feet clear of the desk), printed CAD v1 frame + M3 fasteners per [ASSEMBLY.md](ASSEMBLY.md) (for Sections 2–3).
- Host: PC with `arduino-cli`, a 9600 bps serial terminal, and this repo checked out.
- Power rules: follow [BRINGUP.md](BRINGUP.md#power-and-safety-rules-all-stages) throughout — **never** power servos from the Nano 5 V pin or USB; tie Nano, PCA9685 logic, and UBEC grounds together; keep the battery disconnected while wiring.

## Section 0 - Arrival inspection

Verify parts and take measurements before printing CAD v1 or wiring power.

- [ ] `[user]` Count servos: confirm **10** MG90S units arrived (8 for legs + 2 spares) and check that horns and mounting/horn screws are included for all units.
- [ ] `[user]` Sweep every MG90S one by one on the servo tester across its full range; confirm smooth motion, no dead units, no grinding, and no continuous stall buzz. Label verified units `1–8` plus `S1–S2` spares.
- [ ] `[user]` Inspect the USB-to-serial IC on the underside of the Nano clone and identify its variant (`CH340`, `CP2102`, or `FTDI` — this determines the required host driver).
- [ ] `[pm]` Record the servo count/pass-fail notes and Nano USB chip variant on Issue #38 (and install the matching USB driver on the host if needed).
- [ ] `[user]` Inspect the PCA9685 board: confirm headers, V+ screw terminal, clean solder joints, and address pads `A0–A5` left open (default I2C address `0x40`).
- [ ] `[user]` Take all physical measurements listed in the [Measurements on arrival checklist](FRAME_DESIGN.md#measurements-on-arrival-before-cad-v1) (servo body worst-case of 3 samples, flange, horn/spline, lead, 2S battery, PCA9685, Nano).
- [ ] `[pm]` Log the measured values in [FRAME_DESIGN.md](FRAME_DESIGN.md#measurements-on-arrival-before-cad-v1) and [`profile/mini_quadruped_profile.json`](../profile/mini_quadruped_profile.json) (see [INDIVIDUAL_PROFILE.md](INDIVIDUAL_PROFILE.md#how-session-1-measurements-fill-the-profile)) so CAD v1 can be regenerated and printed per [ASSEMBLY.md](ASSEMBLY.md) before Section 2.

**Optional recorder:** `python3 tools/session1_recorder.py` walks through the checks and measurements above, writes `session1_record/measurements.json` (compatible with `cad/apply_measurements.py`) and a separate `session_notes.json`, and can be re-run to resume after an interruption. `--check` reports missing items without prompting. It only reads stdin and writes those files.

**Optional review:** Run `python3 tools/session1_review_summary.py` (override the record directory with `--dir`).
It reports the recorder's missing items and flags, lists recorded numeric dimensions, and shows measured minus current CAD default for the servo body dimensions mapped by `cad/apply_measurements.py`.
It leaves the records and CAD files untouched. Exit codes are 0 for a complete record, 2 for an incomplete record, and 1 for unreadable or invalid input. Flags are reported regardless of completeness.

**Stop conditions (Section 0):**
- Smell, heat, or a damaged/swollen battery pack — stop, disconnect power immediately, and record on the issue.
- Fewer than 8 healthy servos, missing horns/screws, or servo buzz that does not stop during unloaded tester sweeps — stop, set aside faulty units, and log on the issue before assembly.
- Brown-out resets on the servo tester supply — stop, disconnect supply, and check the power source before continuing.

## Section 1 - Flash and bus checks

Ordered checklist for [BRINGUP.md Stage A](BRINGUP.md#stage-a---nano-firmware-bring-up-issue-3) (Issue #3), with servos **unloaded** (no legs attached).

- [ ] `[user]` Connect the Nano alone to the host via USB (battery disconnected, no PCA9685 or servos wired yet).
- [ ] `[pm]` Install toolchain dependencies (if not already present), compile, and upload [`software/firmware/quadruped_nano/quadruped_nano.ino`](../software/firmware/quadruped_nano/quadruped_nano.ino):
  ```sh
  arduino-cli core install arduino:avr
  arduino-cli lib install "Adafruit PWM Servo Driver Library"
  arduino-cli compile --fqbn arduino:avr:nano software/firmware/quadruped_nano
  arduino-cli upload -p <port> --fqbn arduino:avr:nano software/firmware/quadruped_nano
  ```
  If upload fails with sync errors on a Nano clone, retry with `--fqbn arduino:avr:nano:cpu=atmega328old`.
- [ ] `[pm]` Record the working port and bootloader variant in [BRINGUP.md Stage A](BRINGUP.md#stage-a---nano-firmware-bring-up-issue-3).
- [ ] `[user]` Disconnect USB. Wire I2C (`A4` SDA, `A5` SCL), logic power (`5V` -> PCA9685 `VCC`), and common `GND` between Nano, PCA9685, and UBEC output. Wire UBEC output (5–6 V) to PCA9685 `V+` terminal. Keep the 2S Li-Ion disconnected until wiring is double-checked.
- [ ] `[user]` Reconnect Nano USB (battery still disconnected) for logic-only I2C verification.
- [ ] `[pm]` Confirm the PCA9685 responds at `0x40` on I2C (I2C scanner sketch, then re-flash `quadruped_nano`).
- [ ] `[user]` Plug **one** test MG90S into channel 0, verify polarity, then connect the 2S Li-Ion to the UBEC.
- [ ] `[pm]` Open serial monitor at **9600 bps, newline-terminated** (`\n` or `\r`) and verify startup + commands from `quadruped_nano.ino`:
  - On power-up/reset: robot holds neutral pose (does not walk) and prints the help line.
  - `?` -> prints `cmds: n=neutral, c=center90, s <ch> <deg>, g=gait on/off, p=posture log on/off, u <stride> <duty> <turn>=gait params, i=PCA9685 status, ?=help`.
  - For diagnostics, use read-only `i` before `c` and after the final all-channel `n` to record the boot probe and latched servo write failures.
  - `c` -> prints `center`; servo moves to 90 deg (~1500 us).
  - `s 0 0`, `s 0 90`, `s 0 180` -> each prints `set`; servo moves cleanly across ~500 / 1500 / 2500 us at 50 Hz.
  - `n` -> prints `neutral`; servo moves to channel 0 neutral angle (~56.5 deg).
  - Do **not** send `g` in Session 1 (`p` prints `no imu` when MPU-6050 is omitted).
- [ ] `[user]` Disconnect the battery between swaps and move the single test servo across channels `1–7` one by one.
- [ ] `[pm]` For each channel `0–7`, send `s <ch> 90`, `s <ch> 60`, and `s <ch> 120` to confirm 50 Hz PWM output and smooth sweep on every channel.
- [ ] `[user]` Disconnect the battery, connect all 8 unloaded servos to channels `0–7` (`FL` 0/1, `FR` 2/3, `RL` 4/5, `RR` 6/7; hip even, knee odd), then reconnect the battery.
- [ ] `[pm]` Send `c` and `n` over serial and verify all 8 channels respond with no Nano reset.
- [ ] `[user]` Observe all 8 unloaded servos during `c` and `n`; confirm no jitter and no continuous buzz.
- [ ] `[pm]` Tick off the completed items in [BRINGUP.md Stage A](BRINGUP.md#stage-a---nano-firmware-bring-up-issue-3) and log results on Issue #3.

**Optional mock serial check:** Run `python3 tools/session1_serial_check.py` to check the startup banner and serial replies in order with the Nano mock (IMU omitted).
Each run saves a new `section1_mock_*.jsonl` transcript under `session1_record/` (override with `--dir`).
It queries `i` after help and after the final `n`. It never sends `g`.
Each successful query prints the mock status and stores its raw reply and parsed `pca_status` fields
(`boot`, `write_failures`, and `last_channel`) on the corresponding transcript row.
`boot=absent` means the startup probe reported no board. The failure count includes writes made
before the first query, including boot neutral. A positive count and the last failed channel
are diagnostic observations. Either boot result and any representable failure count can pass the serial check.

The script stops at the first malformed or unexpected reply, missing or incomplete line, or transport error.
The failed row keeps the raw reply and serial outcome, with parsed fields present only for a valid status line.
The mock timeout is a host wait for a serial line. Rerun from startup after an interruption.
Prior transcripts, including those without `i` rows, and the arrival records are preserved.
A matching reply confirms serial behavior only.
Use the bench procedure above for flash, the `0x40` scan, PWM, servo motion and power checks.
See [I2C failures and serial replies](BRINGUP.md#i2c-failures-and-serial-replies) for what the sketch reports when I2C fails.

**Stop conditions (Section 1):**
- Smell, heat, or reversed polarity on UBEC/PCA9685 — stop, disconnect battery and USB immediately, inspect wiring, and record on Issue #3.
- Nano resets when servos move (servo-rail brown-out) — stop, disconnect battery, check UBEC rating and common ground (see [BRINGUP.md troubleshooting](BRINGUP.md#troubleshooting-quick-reference)), and record on Issue #3.
- Continuous servo buzz or erratic jitter across channels — stop, disconnect battery, verify common ground and `VCC` vs `V+` separation, and log on Issue #3.

## Section 2 - Calibration

Ordered checklist for [BRINGUP.md Stage B](BRINGUP.md#stage-b---per-servo-calibration-issue-4) (Issue #4). Prerequisite: servos mounted in the printed CAD v1 frame per [ASSEMBLY.md](ASSEMBLY.md#assembly-order), robot suspended on a stand/block with feet free, horns **not** attached yet.

**Reference neutral pose** (from [BRINGUP.md](BRINGUP.md#stage-b---per-servo-calibration-issue-4), foot at `x = 0`, `z = 95 mm`):
- Joint angles: hip `-33.5 deg`, knee `+60.8 deg`.
- Default servo commands on each leg are hip `56.5 deg` and knee `125.8 deg`, with direction `+1`, hip offset `0 deg`, and knee offset `-25 deg`.

Repeat the following in session order for each leg — **FL** (hip ch 0, knee ch 1), **FR** (hip ch 2, knee ch 3), **RL** (hip ch 4, knee ch 5), **RR** (hip ch 6, knee ch 7) — doing **hip first, then knee**:

- [ ] `[user]` Confirm horns are detached from the leg links and power the robot on the stand/block.
- [ ] `[pm]` Send `c` (all channels raw 90 deg / 1500 us) or `s <ch> 90` for the current joint.
- [ ] `[user]` Fit the horn and link on the spline so the joint sits as close as possible to the reference neutral geometry (minimising software offset).
- [ ] `[pm]` Send `n` to command the reference neutral pose, then test direction and travel with `s <ch> <deg>` across `+/-20 deg` around neutral.
- [ ] `[user]` Measure angular error against the reference neutral pose and verify motion direction matches the model (hip forward/back, knee bending backward) with smooth, binding-free travel.
- [ ] `[pm]` Record `dir` (`+1` or `-1` if reversed), `offset`, and safe angle range for that joint in the [BRINGUP.md Stage B recording table](BRINGUP.md#stage-b---per-servo-calibration-issue-4) and [`profile/mini_quadruped_profile.json`](../profile/mini_quadruped_profile.json) (see [INDIVIDUAL_PROFILE.md](INDIVIDUAL_PROFILE.md#how-session-1-measurements-fill-the-profile)).
- [ ] `[pm]` After all 4 legs are measured, enter the final values in **both** [`software/gait.hpp`](../software/gait.hpp) (`GaitConfig`) and [`software/firmware/quadruped_nano/quadruped_nano.ino`](../software/firmware/quadruped_nano/quadruped_nano.ino) in FL, FR, RL, RR order. Run `make -C software test check-params`, re-compile, and re-flash the Nano.
- [ ] `[pm]` Send `n` over serial after re-flashing.
- [ ] `[user]` Verify all four legs now match the reference neutral pose (`x = 0`, `z = 95 mm`, hip `-33.5 deg`, knee `+60.8 deg`) with no binding or continuous buzz.

**Optional hardware-free recorder:** `python3 tools/servo_calibration_recorder.py` walks channels 0–7 in the checklist order, sends only the documented `s <ch> <deg>` / `n` commands to the bundled Nano mock (it does not open a serial port, flash, or send `g`), and records replies plus your observed direction, offset, and safe min/max range notes in `calibration_record/calibration.json`. The record is marked `"transport": "mock"`; mock replies are not hardware confirmation. It saves after every step, can be resumed after a skipped step, `quit`, or interruption, and `--check` reports missing steps without prompting. It does not compute offsets, safe-range limits, or acceptance; enter final values in the firmware and C++ config per the checklist.

**Read-only preview:** `python3 tools/servo_calibration_preview.py [--dir calibration_record]` reads `calibration.json` and prints the recorded offset notes verbatim plus a proposed `hip_dir`/`knee_dir` (`HIP_DIR`/`KNEE_DIR`) in FL, FR, RL, RR order when every direction is `+1` or `-1`. It never writes files, sends commands, or edits `software/gait.hpp` or the firmware. Offsets are not previewed because the free-text notes have no defined units and cannot distinguish an observed error from a final offset. It exits 2 (preview incomplete) on valid records and 1 on a missing or invalid record; mock data only, so hardware values stay unverified.

For synthetic numeric records, use [the v2 preview](CALIBRATION_OFFSET_FORMAT.md). It derives offsets from recorded neutral commands and prints four values for each joint for the host and sketch.

**Stop conditions (Section 2):**
- Servo buzz that does not stop (horn pushing a mechanical stop or link binding) — immediately send `c` or disconnect battery, refit the horn one spline tooth over, and log on Issue #4.
- Smell, heat on any servo/UBEC, or brown-out Nano resets during sweeps — stop, disconnect battery, and record on Issue #4.
- Link or bracket collision/cracking during `+/-20 deg` sweep — stop, disconnect battery, measure the interference, and log on Issue #2 / #4.

## Section 3 - First stand

Static standing check with all legs attached and calibrated (end of Session 1; walking begins in [BRINGUP.md Stage C](BRINGUP.md#stage-c---bench-gait-test-and-first-steps-issue-5)).

- [ ] `[user]` Complete final dry-fit check per [ASSEMBLY.md](ASSEMBLY.md#dry-fit-acceptance-issue-2): decks closed without pressing the 2S Li-Ion, all servo/UBEC leads routed clear of leg sweeps.
- [ ] `[user]` Place the assembled robot on the stand/block (feet clear of the desk) and connect the 2S Li-Ion to the UBEC (plus USB if monitoring serial).
- [ ] `[pm]` Confirm boot holds neutral pose (send `n` to re-verify; do **not** send `g`).
- [ ] `[user]` Inspect all four legs in the air: symmetric neutral pose, no jitter, no continuous buzz.
- [ ] `[user]` Slowly lower the robot off the stand/block onto a flat surface while keeping hands ready to catch it.
- [ ] `[user]` Observe for 30–60 s at neutral stand:
  - Body stands level without legs splaying, sagging, or collapsing.
  - No continuous servo buzz under load and no Nano resets.
  - Battery, UBEC, and servos stay cool to the touch; no leads pinched.
- [ ] `[user]` Take top/side/front photos of the standing robot for the build record, then disconnect the 2S Li-Ion battery and USB cable.
- [ ] `[pm]` Confirm end-of-session state (battery disconnected and stored safely), validate the updated [`profile/mini_quadruped_profile.json`](../profile/mini_quadruped_profile.json) with `python3 tools/check_profile.py`, and post calibration tables, USB/bootloader notes, photos, and pass/fail results to Issues #2, #3, #4, and #38.

**Stop conditions (Section 3):**
- Smell, heat (battery, UBEC, or servo warm/hot to the touch) — immediately lift robot, disconnect battery, and record on the issue.
- Servo buzz that does not stop under standing load — lift robot, disconnect battery, re-check weight/offset per Stage B, and log on Issue #4.
- Brown-out Nano resets, leg collapse/splay, or frame crack — lift robot, disconnect battery, and log findings with measurements on the relevant issue before retrying.
