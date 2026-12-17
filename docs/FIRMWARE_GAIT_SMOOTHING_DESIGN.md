# Firmware Gait Smoothing: Design Note

**Status: 500 ms smoothstep implemented and covered by a host sketch trace.** The design below predates implementation. This note changes no firmware behavior, adds no
serial command or reply, defines no acceptance criteria, and does not decide
whether to adopt smoothing. It makes no claim about real hardware. Everything
below comes from reading `quadruped_nano.ino` and from the host-only
`make -C software gait-blend-eval` output (run at `origin/main` 3b64f5a). That
tool is a kinematic comparison; it models no servo tracking, load, I2C timing,
or firmware. Nothing here was compiled for AVR, flashed, or measured.

## 1. Problem

The sketch starts and changes gaits with a step. `g` begins the trajectory at
whatever phase `millis() % CYCLE_MS` happens to be, and `u` replaces
`gaitStride`/`gaitDuty`/`gaitTurn` between two ticks. Host numbers for the
unblended baseline (largest one-update command step over all 1 ms start
phases, degrees):

| Case | `step` baseline | Own-gait reference step |
|---|---|---|
| n>d (neutral to default) | 24.770 | d: 2.349 |
| n>L (neutral to large stride) | 44.224 | L: 5.045 |
| d>L / L>d | 32.699 / 32.200 | L: 5.045 |
| d>S | 25.386 | S: 4.452 |

The host evaluation shows that blending two command trajectories over 200 to
1000 ms brings the worst step to roughly the reference scale (for example n>d
linear 500 ms: 2.400, smoothstep 500 ms: 2.355; n>L linear 500 ms: 6.101,
smoothstep: 5.634). This note asks only what a firmware version of that blend
would need. It does not say these values are acceptable.

## 2. What the sketch does today (relevant facts)

- `loop()` runs `pollSerial()`, `updatePosture()`, `logPosture()`, then, only if
  `gaitRunning`, one gait tick when `now - last >= UPDATE_MS` (20 ms,
  `last = now`, so tick spacing is at least 20 ms and drifts with loop jitter).
- Phase is absolute: `basePhase = (now % CYCLE_MS) / CYCLE_MS`. No phase
  accumulator exists. A host-side "same absolute millisecond phase" read of
  both trajectories (what `gait_blend_eval` does) is therefore already how the
  sketch computes phase.
- `updateLeg()` reads the globals `gaitStride`, `gaitTurn` and (via
  `footPosition()`) `gaitDuty` directly. Servo writes go through
  `setServoAngle()`, which clamps to 0..180 then calls `pwm.setPWM()`. It is
  the only `setPWM` call site.
- `g` off only clears `gaitRunning`: servos hold the last gait frame, and the
  sketch keeps no record of what was last commanded. `n`, `c`, and `s` clear
  `gaitRunning` and write immediately. `u` while stopped only stores values.
- `gaitRunning` is false at boot, and `setup()` writes the neutral pose.

## 3. Options

| | Shape | Evidence |
|---|---|---|
| **B. Command-space blend** | Compute the source and target joint commands at the same absolute phase, clamp each to 0..180, mix by weight `w(t)`. | The shape `gait_blend_eval` evaluates. |
| A. Parameter interpolation | Ramp `stride`/`duty`/`turn` between old and new values; one IK per leg. | Not evaluated. Also has no source for a start from a held pose. |
| C. Output slew limit | Cap the per-tick change of each servo command. | Not evaluated. Phase lag and tracking of the gait are not modeled. |

Only B has host evidence, so the rest of this note designs B. A and C would
each need their own host evaluation first.

## 4. State (option B)

The host model has two sources, `from` and `to`, each either a gait
(stride, duty, turn) or a held pose (n). The firmware equivalent:

```
float servoCmd[8];            // last clamped command per channel (setServoAngle)
struct GaitParams { float stride, duty, turn; };
GaitParams blendFrom;         // source params; valid when fromIsGait
bool       fromIsGait;        // false: source is the held pose in blendFromPose
float      blendFromPose[8];  // snapshot of servoCmd at blend start
unsigned long blendStartMs;   // set on the first tick after the blend begins
bool       blending;
bool       pendingValid;      // latest-wins u received during a blend
GaitParams pending;
const unsigned long BLEND_MS; // compile-time; value not chosen here
```

- `servoCmd[]` is written inside `setServoAngle()` after the clamp, so `n`,
  `c`, `s`, and gait ticks all feed it. That keeps one write path and lets
  `g` start from the pose the servos were really commanded to, not from an
  assumed neutral. It records commands, not achieved positions, and not I2C
  success (see PCA9685_PRESENCE_DESIGN.md).
- `blendFromPose` is a snapshot, not a pointer, because `servoCmd` keeps
  changing during the blend.
- The target is always the live `gaitStride/gaitDuty/gaitTurn`, so
  `footPosition()`/`updateLeg()` need a parameter argument instead of reading
  globals. `GaitParams` is a small refactor, and the constants block that
  `check_params.py` reads does not change.
- Weight: `s = min(1, (now - blendStartMs) / BLEND_MS)`, then linear `w = s` or
  smoothstep `w = s*s*(3-2*s)`. The unsigned subtraction survives `millis()`
  rollover. Choice of shape and duration is left open (section 10). When
  `s >= 1`, set `w = 1`, clear `blending`, and stop computing the source, so
  steady state costs exactly what it does today.
- Host fidelity: the host steps ticks at exactly `k * 20` ms. The sketch's
  elapsed time is `now - blendStartMs`, which includes loop jitter. Weights are
  time-based, so the ramp length is preserved, but individual steps can be
  larger than the host's when a tick is late. That difference is not modeled.

## 5. Phase anchoring

- Both trajectories are evaluated at the same `basePhase` from the same `now`,
  as in the host tool. No phase is stored, so there is no drift to correct.
- First blended tick: `blendStartMs` is taken from the first tick after the
  triggering command, giving `w = 0` there. Output equals the source with zero
  start gap (the host's `StartGap` is 0 for every blended row).
- At `w = 1` the output is exactly the target at that phase (host `EndGap` 0).
- For a held-pose source the "source command" is `blendFromPose`, constant in
  phase, as in the host's `n` source. The host only evaluates the held pose
  being neutral. Starting from `c` (all raw 90), from an `s` pose, or from the
  last frame of a stopped gait is the same math with a larger or different
  distance. The host tool now has rows for `c`, two single-servo `s` poses
  (channel 1 at 0 and 180), and gait `d` frames held at 0 and 800 ms, each
  blended to `d` and `L` (case names such as `c>d`). The rows are kinematic
  only and cover no other `s` combination or stop phase.
- Existing issue, out of scope: `2^32 mod 1600 = 896`, so `now % CYCLE_MS` has a
  phase discontinuity when `millis()` wraps (about 49.7 days of uptime). A blend
  does not hide it.

## 6. Command interactions

| Event | Today | With blend (option B) |
|---|---|---|
| `g` (stopped to running) | Immediate gait at current phase. | `blendFromPose = servoCmd`, `fromIsGait = false`, `blending = true`; reply `gait on` unchanged and sent immediately. |
| `g` (running to stopped) | Stop ticking; servos hold the last frame. | Same. Clear `blending`; the held output is whatever was last written (a mid-blend mix is held as is). Apply `pending` params to live params with no motion. |
| `u` while stopped | Store values. | Same. No blend; the next `g` blends from `servoCmd` to the new params. |
| `u` while running, not blending | New params next tick (step). | `blendFrom = old params`, `fromIsGait = true`, apply new params, start blend. Reply `ok` unchanged. |
| `u` during a blend | n/a | See below. |
| `n` | Stop, write neutral at once. | Same. Clear `blending` and `pending`; apply pending to live params. A gait-to-neutral blend is not evaluated and is out of scope. |
| `c` | Stop, write all 90 at once. | Same as `n`. |
| `s <ch> <deg>` | Stop, write one servo. | Same as `n`. It updates `servoCmd[ch]`. |
| Truncated or invalid `u` | Usage reply, nothing stored. | Unchanged. Validation and all-or-nothing store stay before any blend state is touched. |

`u` during a blend is the one case the host evaluation does not cover: it has
two sources, and a third mid-blend would need either a three-way mix or a
discontinuity. The least invasive choice is a latest-wins `pending` slot:
reply `ok` as today, hold the params in `pending`, and when the running blend
reaches `w = 1` apply `pending` and start a new blend from the old target. That
preserves the reply protocol (no new "busy" reply) at the cost of delaying the
effect by up to `BLEND_MS`. Alternatives (restart from a snapshot of the
current output, or reject) are listed in section 10.

## 7. Memory and timing

Added RAM by `sizeof` arithmetic, not by compiling: `servoCmd` 32 B,
`blendFromPose` 32 B, two `GaitParams` 24 B, `blendStartMs` 4 B, flags about 3 B,
about 95 B in total. See the measured baseline in
[BRINGUP.md](BRINGUP.md#nano-compile-size) for the sketch before the proposed
blend. Record the figures from `arduino-cli compile` in the sketch header
when implementing the blend.

CPU: a blended tick computes the source and the target for each of four legs
(two `footPosition` + IK evaluations per leg instead of one), only while
`blending`. The AVR has no FPU, so `sin`, `cos`, `acos`, and `atan2` in
software are the expected cost, but no AVR timing has been measured, and no
loop-time budget is defined here. Steady state is unchanged. A held-pose source
costs less than a gait source. Two things interact with the time budget:

- `updatePosture()` can do a 14-byte I2C read in the same loop, and 8
  `setPWM()` writes per tick are I2C too. A longer blended tick delays the next
  tick and the posture read.
- If a tick overruns, `last = now` resets the schedule rather than catching up,
  so overruns lengthen effective spacing.

A host test cannot measure this. The host-only `make -C software gait-tick-timing`
probe counts math calls and host wall time for steady, held-pose blend, and
gait-to-gait blend ticks; its timing is not Nano/AVR timing and it sets no pass
criteria. A one-off `micros()` bracket around the update on a real Nano is the
measurement, and it is not done or claimed here. The procedure is designed in
[NANO_TICK_MEASUREMENT.md](NANO_TICK_MEASUREMENT.md).

## 8. Protocol preservation

- No new command, no changed reply string, no changed help line. `?`, the
  `u` usage text, and every limit (`10-60`, `0.4-0.75`, `-0.6..0.6`) stay.
- `gait on` and `ok` still reply at command time. They now mean "accepted",
  not "full amplitude". Any tool that measures arrival from the reply (the
  Session 1 recorder and `session1_serial_check.py` read these replies) should
  be reviewed for an assumption of immediacy. This note did not verify what
  they assume.
- `u` effect delay (pending slot) is the only protocol-visible timing change.
  There is no params query command today, so no reply can reveal pending state.
- `BLEND_MS` would be a constant in the parameter block, not a runtime value.
  A runtime setting would add a command and is excluded by this design.

## 9. Mock and test plan (host only)

1. **Reply regression.** Run the existing `test_gait_boundaries.py` and mock
   suites unchanged; every reply string must be identical.
2. **State-machine mock.** Add an optional blend state (`blending`, `pending`,
   `servoCmd`) to `MockNano`, documented as modeling firmware state, not
   motion. Drive the interaction table in section 6 as sequences: `g u g`,
   `g u u n`, `g c g`, `u g`, `s 3 120 g`, invalid and truncated `u` during a
   blend. Assert the state after each step. Expected states come from the
   implementation PR, not from this note.
3. **Pure blend invariants** (C++ host test or the mock, on a mirrored weight
   function with an injected clock): `w = 0` at the first tick; `w = 1` at
   `s >= 1` exactly; monotone non-decreasing; correct across a simulated
   `millis()` wrap; held-pose source equals `servoCmd`; cancel by `n`/`c`/`s`/
   `g` leaves `blending` false. A mirror can be checked against the real
   `gait.cpp`: compare mirrored output with the
   `command()` in `gait_blend_eval.cpp` over the start-phase grid. The
   sketch cannot link PC modules, so a mirror needs the same sync discipline
   as `check_params.py`.
4. **Source-consistency tests** in `test_firmware_doc_consistency.py`:
   `setServoAngle()` stays the only `setPWM` site and is where `servoCmd` is
   written; `n`/`c`/`s`/`g`-off handlers clear blend state; the help string and
   constants block are unchanged.
5. **Compile.** `.github/workflows/firmware-compile.yml` already runs a
   compile-only `arduino-cli compile --fqbn arduino:avr:nano` of
   `software/firmware/quadruped_nano` on pull requests and pushes to `main`
   that touch `software/firmware/**` (and on manual dispatch). An
   implementation PR would therefore get a Nano compile check. That job only
   shows the sketch builds; it does not gate on Flash/RAM and does not run
   anything. Flash/RAM figures still go into the sketch header, and
   `ci.yml` has no `arduino-cli` step of its own.
6. **Not testable on the host:** servo tracking, supply sag, I2C and loop
   timing, tick jitter, and whether any blend feels or behaves better.

## 10. Risks and open items

- **Evidence is kinematic.** No servo, load, or timing effect is included, so
  the table in section 1 does not say a blend is needed, safe, or sufficient.
- **Partly evaluated starts.** Host rows now exist for `c`, two single-servo
  `s` poses, and two stopped-gait frames (see section 5). Other `s` poses and
  stop phases have none. Stopping and gait-to-neutral have none either.
  The unblended jump from `c` to `d` is 60.593 degrees and from the `s` poses
  up to 150.593, so a held-pose start is farther than the neutral start
  (24.770). These are host numbers, not a limit or an acceptance criterion.
- **`u` during a blend** has three candidates: pending slot (preferred above,
  delays the effect), restart from a snapshot of the live output (continuous,
  but the source is then a held pose and not the moving gait the host
  evaluated), or reject (needs a new reply). Needs an owner decision.
- **Duration and shape** (linear vs smoothstep; 200, 500, or 1000 ms) are
  unchosen. The host table shows small differences at 500 ms and larger ones
  at 200 ms, with no criterion for "enough".
- **Timing is unmeasured.** The two-source tick may or may not stay within the
  loop's I2C and IMU budget on AVR.
- **Commanded is not achieved.** `servoCmd` is what was written. After a failed
  write or a servo that lags, the blend source can differ from the real pose.
- **Dependent tools.** Recorders and checks that assume `gait on` means full
  motion need a review. Docs (BRINGUP, SESSION1) would need wording after any
  adoption.
- **Risk of the change itself.** It touches the only motion path of the
  sketch. The refactor to a `GaitParams` argument must keep default-parameter
  output bit-identical to today's, which a host test can check.

## 11. Recommendation

This note does not recommend adopting smoothing. It recommends, if a later
decision does adopt it, the following shape: option B (the one with host
evidence), a single `setServoAngle()` write path that records `servoCmd`,
blend only at `g` start and `u` while running, immediate `n`/`c`/`s`/`g`-off
as today, a latest-wins `pending` slot for `u` during a blend, a compile-time
duration, and no protocol change. Before any implementation PR: review the
held-pose host rows (extend them if other poses matter), measure compiled size, measure tick
time on a Nano, and have the owner choose duration, shape, and the acceptance
criteria this note deliberately leaves undefined.
