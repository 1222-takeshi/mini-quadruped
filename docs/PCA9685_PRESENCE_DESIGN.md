# PCA9685 Presence and Write-Failure Detection: Design Note

**Status: design only.** This note changes no firmware behavior, adds no
serial reply, defines no acceptance criteria, and makes no claim about real
hardware. Everything below is derived from the sketch source, the pinned
library sources, and the existing I2C notes in
[BRINGUP.md](BRINGUP.md#i2c-failures-and-serial-replies). Nothing was flashed
or measured. Behavior on a real bus is untested.

## 1. Problem

Per the BRINGUP I2C audit, `quadruped_nano.ino` ignores the result of
`pwm.begin()` and of every `setPWM()` call. A missing PCA9685 or a NACKed
write is therefore invisible: `neutral`, `center`, `set`, and `gait on` still
reply normally, and gait updates keep issuing writes. The operator has only
the Stage A scan and a per-channel PWM check to find out. This note compares
ways to surface that, without choosing a hardware-validated threshold.

## 2. What the pinned sources provide

Sources: Adafruit PWM Servo Driver Library 3.0.3 (the version in the sketch
header), Adafruit BusIO 1.17.4 (the copy present in a local build cache. The
repo does not pin BusIO, see Open items), and `arduino:avr` 1.8.8 Wire.

| Call | Status it can report | Source |
|---|---|---|
| `pwm.begin()` | `bool`. `false` only if the address probe (`Wire.beginTransmission` + `endTransmission`) is not ACKed. It then returns early, before `reset()` and `setPWMFreq()`. | `Adafruit_PWMServoDriver.cpp` `begin`, BusIO `detected()` |
| `pwm.setPWM(ch,on,off)` | `uint8_t`: `0` ok, `1` if the 5-byte write's `endTransmission()` was non-zero. | `setPWM` |
| `pwm.setPWMFreq()`, `reset()`, `sleep()`, `wakeup()` | `void`. Internal `write8` drops the BusIO result. | `write8` |
| `pwm.read8()` | Returns `uint8_t` with no status. On a failed read the buffer still holds the register address that was sent, so a failure can look like data. | `read8` |
| `Wire.endTransmission()` | `0` ok, `2`/`3` NACK on address/data, `4` other (`5` timeout on cores that report it; not verified for 1.8.8 here). | `Wire` |

Consequences:

- Presence at boot is cheaply available (`begin()` already returns it).
- Per-write status is available only for `setPWM()`, which is the only call
  the runtime path uses.
- Boot configuration (`reset`, `setPWMFreq`) failure cannot be seen from the
  library return values. It would need a read-back by a path that reports
  status (direct `Wire`, not `read8`).
- On `begin()` failure the library object still holds an allocated
  `i2c_dev`, so later `setPWM()` calls do not dereference null. They just fail.

Stall limits (`avr` 1.8.8): `Wire.h` declares `setWireTimeout()` and
`getWireTimeoutFlag()`, but does not define `WIRE_HAS_TIMEOUT`. The sketch's
`#if defined(WIRE_HAS_TIMEOUT)` guard therefore compiles the call out on the
stock core, and `twi_timeout_us` defaults to 0 (disabled). Status codes cover
NACKs. They do not cover a bus held low, which can block inside Wire. This
matches the BRINGUP "Stalled bus" note.

## 3. Options

All options are host-describable. None is selected by this note alone (see
section 8 for the recommendation).

### A. Boot probe only

Capture `bool pcaOk = pwm.begin();` and print one boot line.

- Cost: about one line of firmware, no new state besides one flag.
- Catches: absent device, wrong address, SDA/SCL open or shorted to a level
  that fails the probe.
- Misses: a device that ACKs the probe but fails later, any runtime fault,
  failed `setPWMFreq`.

### B. Boot probe + latched write-failure flag

A: plus a wrapper in `setServoAngle()` that records `setPWM()`'s return
value: a sticky `pcaWriteFailed` bit and a small saturating failure counter.

- Catches: any NACKed servo write at runtime.
- Misses: stalls with no return; configuration-register failures; a
  device that ACKs but ignores writes.
- Cost: one flag, one counter, one branch per write. The flag is reported only
  when asked (see section 4), so the existing replies are unchanged.

### C. B + read-back verification

Add a status-reporting read of `MODE1` and `PRESCALE` after `setPWMFreq()`
at boot, and optionally of one channel's `LEDn_OFF` after a write.

- Catches: configuration that did not land; write that ACKed but did not
  take effect (as far as the registers report it).
- Cost: extra bus traffic, a bespoke read helper (the library's `read8`
  cannot be used for the reason in section 2), and decisions about which
  register values are acceptable. Those values need hardware data this note
  does not have.
- Runtime read-back on every write would roughly double bus traffic.
  Not proposed for the gait path.

### D. Active recovery (retry / re-init)

On failure, retry the write, re-probe, and re-run `begin()`/`setPWMFreq()`.

- Changes behavior, not just observability: pose and timing change on a
  fault. Also interacts with servo power rules (an MCU-side re-init of a
  brown-out PCA9685 can restart outputs).
- Out of scope for the first step. Section 5 lists the minimum review points
  needed to make it reviewable later.

## 4. Protocol impact

The serial protocol is fixed today (`n c s g p u ?`, 9600 bps), and
[tools/nano_serial_mock.py](../tools/nano_serial_mock.py), the Session 1
runner, and `test_firmware_doc_consistency.py` mirror it. Any addition
touches all of them, so the options below are ordered by blast radius.

| Choice | Existing replies | New surface | Mock / checker impact |
|---|---|---|---|
| P0: boot line only (e.g. one extra line after the help line) | Unchanged | One unsolicited boot line | Mock boot output and Session 1 boot parsing must tolerate it. Any "help printed once" assumption changes. |
| P1: new query command (e.g. `i`) answering one status line | Unchanged | One new command and reply | Mock gains one command. `?` help text changes, so the help-matches-firmware test and docs update together. |
| P2: append status to existing replies (`set`, `neutral`, ...) | **Changed** | None | Every reply consumer (runner, doc checks) changes. Not recommended. |
| P3: unsolicited runtime error line | Interleaves with `P`/`R` posture log | One async line type | Log parsers must skip it. Serial output at 9600 bps competes with logging. |

Notes:

- P1 keeps all existing reply strings byte-identical, so scripts that match
  them are unaffected. Only the help line changes, and the help line is
  covered by a test that compares firmware, mock, and docs.
- Latching (option B) plus a query (P1) avoids any async output, and avoids
  printing from inside the 20 ms gait loop.
- Reply wording is not fixed here. A later implementation PR decides it.

## 5. Boot, runtime, recovery

**Boot.** `setup()` order today: `Serial.begin`, `Wire.begin`, optional
timeout, `pwm.begin`, `setPWMFreq`, `setNeutralPose`, `initImu`, help. A
presence flag from `begin()` is available before the first pose write. Open
question for the implementer: after a failed probe, should `setPWMFreq` and
`setNeutralPose` still run? Skipping avoids pointless NACK traffic.
Running keeps today's behavior. The design does not decide this. It only
requires that whichever choice is made is explicit and documented.

**Runtime.** `setServoAngle()` is the single funnel for every write
(`s`, `n`, `c`, gait via `updateLeg`). Checking there covers all paths. Gait
issues 8 writes per `UPDATE_MS` = 20 ms, so a dead bus produces a failure
burst per update. A saturating counter avoids overflow, and any message
output is rate-limited or query-only (P1). `gaitRunning` is not changed by
this design. Whether a failure should stop the gait is a behavior decision
for a separate note.

**Recovery.** Without D, recovery stays "reset the Nano after fixing the
fault", as BRINGUP says now, with the presence/fail flag making the need
visible. If D is later wanted, review separately: bounded retry count, no
re-init while servos are loaded without a defined safe pose, and an
operator-visible record that a re-init happened.

## 6. Timeout limits

- Status codes (A to C) work with the stock core. They do not need
  `WIRE_HAS_TIMEOUT`.
- Detection of a held-low bus needs the Wire timeout, which the stock 1.8.8
  build does not enable via the sketch's guard. Enabling it is a separate
  change (e.g. a different guard or an unconditional call). The 1.8.8 header
  exposes `setWireTimeout(timeout, reset_with_timeout)` and
  `getWireTimeoutFlag()`, so a later change could poll the flag. This note
  does not claim that call works on every Nano clone's core build.
- If enabled, the BRINGUP value is 25 ms (the SMBus clock-stretch maximum
  cited in the core's own comment). With 8 writes per 20 ms update, a
  worst-case stalled bus could exceed the update period by a large factor
  per cycle. That is arithmetic from the constants, not a measurement.
- A peripheral reset on timeout does not release a line held low by a
  device (BRINGUP). A timeout flag therefore reports the stall. It does
  not repair it.
- At the default 100 kHz, one 5-byte `setPWM` frame is about 56 bit-times
  (about 0.6 ms), computed, not measured.

## 7. Mock and test plan (host only)

No hardware is needed for any item below.

1. **Mock extension.** Give `nano_serial_mock.py` an optional
   `pca_present` / `pca_write_ok` model, parallel to the existing
   `imu_present`. Per its docstring today it has no I2C or PCA state, and
   its replies are no evidence of I2C activity. The new flags must be
   documented the same way (they model the firmware's reporting, not a bus).
2. **Source-consistency tests** in `test_firmware_doc_consistency.py`, in
   the same style as `test_pwm_commands_reply_after_writes_with_unchecked_status`:
   assert the sketch captures `pwm.begin()`'s result, that `setServoAngle()`
   is the only `setPWM` call site, and that any new command appears in the
   help line, mock, and docs together.
3. **Protocol regression.** With P1, assert every existing reply string is
   unchanged for all failure-flag states. With P0, assert the Session 1
   boot parsing tolerates the extra line.
4. **Failure-state matrix** in the mock: presence {ok, absent} x write
   {ok, failing} x query. Expected output is defined by the implementation
   PR, not here.
5. **Compile check.** The existing CI compile job for `arduino:avr:nano`
   covers any new sketch code. Flash and RAM growth should be recorded in
   the sketch header as is done today.
6. **Not testable on the host:** real NACK timing, stall behavior, device
   ACK-but-ignore, and the Wire timeout on real silicon. These stay
   manual Stage A checks and are not claimed here.

### Opt-in host prototype

`MockNano(pca_fault=PcaFaultPrototype(...))` accepts injected boot probe and
write outcomes via `pca_present` and `pca_write_ok`. The mock records the
boot result and latches a failed write in Python state. Each test supplies
its own `counter_max` to exercise saturation. Constructing a new mock
samples the next boot result and clears the latch before the boot writes.
The prototype follows the current sketch's boot write sequence for either
probe result. Call `gait_tick()` to model one scheduled update while gait is
running.

Run `python3 tools/test_pca_fault_mock.py` to exercise the transitions and
compare serial output against the default mock. Status wording, acceptance
criteria, and firmware decisions remain open. The prototype simulates
returned outcomes only. Bus timing, stalls, and PWM output need hardware.

## 8. Recommendation

Adopt **B with P1**, in two small steps, A first:

1. **Step 1 (A):** capture `pwm.begin()` into a presence flag. Report it
   through a new read-only status command (P1). Existing replies stay
   byte-identical.
2. **Step 2 (B):** latch `setPWM()` failures in `setServoAngle()` and add
   them to the same status reply. Keep `gaitRunning` and pose behavior
   unchanged.

Defer C until register-level hardware data exists to define acceptable
read-back values. Defer D (recovery) and any gait-stop-on-fault policy to a
separate behavior-change note. Treat timeout enablement (section 6) as an
independent decision, since it needs core-level verification.

Rationale: it uses only return values the pinned libraries already expose,
needs no hardware-derived thresholds, keeps the current serial contract
intact, and fits the existing mock/consistency-test pattern.

## 9. Open items

- Pin or record the BusIO version (the audit saw 1.17.4 locally. The
  repo docs only name PWM Servo Driver 3.0.3).
- Decide boot behavior after a failed probe (section 5).
- Decide status command name and reply wording in the implementation PR.
- Update BRINGUP "I2C failures and serial replies" and the consistency
  tests together with any implementation, since they currently assert the
  statuses are unchecked.
