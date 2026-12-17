# Nano gait tick `micros()` measurement design

Pre-hardware design for measuring how long one gait tick of
`software/firmware/quadruped_nano/quadruped_nano.ino` takes on a real Nano. It is a
procedure and a log format only. It changes no firmware behavior, defines no
pass line, and nothing here has been measured. The host probe
(`make -C software gait-tick-timing`) counts math calls and host time; it is
not Nano/AVR timing. See
[FIRMWARE_GAIT_SMOOTHING_DESIGN.md](FIRMWARE_GAIT_SMOOTHING_DESIGN.md) section 7.

## 1. Question

How many microseconds does the body of one gait tick take (leg math, blend
weight, 8 PCA9685 `setPWM()` I2C writes), and how much does it vary across
steady ticks and blend ticks? The measurement reports numbers. Whether they are
acceptable is an owner decision made later (section 8).

## 2. Exact boundaries

All in `loop()`, after the `if (now - last < UPDATE_MS) return; last = now;`
gate and only for ticks that pass it:

- `t0 = micros();` immediately after `last = now;`.
- `t1 = micros();` after the `if (blending && weight == 1.0f) { ... }` block, as
  the last statement of `loop()`.
- `dur_us = t1 - t0` (unsigned subtraction, safe across the 32-bit wrap).

Inside the bracket: `blendWeight()`, 4 x `updateLeg()` (footPosition, IK,
8 x `setServoAngle()` incl. 8 x `pwm.setPWM()`), and the blend-completion
`changeGait()` when it fires. Outside: `pollSerial()`, `updatePosture()`
(IMU I2C read), `logPosture()`, `gaitClockMs()`, and the early-return checks.
So `dur_us` is tick work only; IMU and serial cost show up in spacing
(`t_start_us` differences), not in `dur_us`.

## 3. Overhead and resolution

- `micros()` on a 16 MHz AVR advances in 4 us steps; the resolution is +-4 us per
  read, so a single `dur_us` is quantised to multiples of 4.
- Each `micros()` call costs a few us and the bracket also stores a record.
  Measure it: an `empty` run brackets two back-to-back `micros()` calls and
  stores records the same way. Report its median beside every log
  (`--empty`); the analyzer does not subtract it from rows.
- Timer0 overflow interrupts (about every 1 ms) can land inside a bracket and
  add a small constant. Treat the max as including that.
- Store `dur_us` as `uint16_t` (clamped at 65535) and `t_start_us` as
  `uint32_t`: 6 bytes per record. Check free RAM first; the Nano has 2 KB and the
  sketch's use is in [BRINGUP.md](BRINGUP.md#nano-compile-size). 40 records is
  240 bytes.

## 4. Serial and I2C effects

- No `Serial` output inside the bracket. Records go to a RAM array; the dump
  happens after the run with gait off. A `Serial.print` at 9600 baud costs about
  1.04 ms per byte once the 64-byte TX buffer is full, which would swamp the tick.
- `Wire` defaults to 100 kHz. Arithmetic only, unmeasured: a PCA9685 `setPWM()` is
  address + register + 4 data bytes, about 54 bit times, roughly 0.55 ms at 100 kHz,
  so 8 writes are expected near 4.4 ms. The 14-byte IMU read is expected near
  1.6 ms. Compare these with the measurement; do not trust them.
- Separate I2C from math by running the same build twice: `writes=on`, and
  `writes=off` where the throwaway build skips only the `pwm.setPWM()` call in
  `setServoAngle()`. The medians' difference is the write cost (descriptive).
- Vary the neighbours that shift spacing but not `dur_us`: IMU present/absent
  (`imu`), and posture logging `p` on/off (`posture_log`). `p` prints "P ... R ..."
  lines from `logPosture()` outside the bracket, delaying the next tick.
- Do not type commands during a capture: `pollSerial()` runs before the gate and
  a long line also delays the next tick.

## 5. Safe no-servo procedure

1. Nano on USB power only. Servo supply (PCA9685 V+) off and disconnected, and
   **no servo plugged into any PCA9685 channel**. The PCA9685 logic runs from the
   Nano 5 V, so I2C writes still ACK with nothing to move.
2. Flash a throwaway copy of the sketch with the bracket from section 2, a
   record array, and a dump command. Keep it out of the repository, or remove
   the changes before committing. Do not edit
   `software/firmware/quadruped_nano/quadruped_nano.ino` for this.
3. Open the serial monitor at 9600, send `i` and confirm `pca9685 boot=present`
   (otherwise writes fail fast and the run is invalid).
4. `empty` run first. Then, for each condition in section 6: set the state with
   `u` and `g`, wait for the record array to fill (blend ticks are the first
   `BLEND_MS / UPDATE_MS` = 25 ticks after `g`; steady ticks come after 500 ms),
   send `g` to stop, then dump. Stopped gait holds the last frame; with no servo
   attached nothing moves.
5. Save the dump as `CSV` per section 7, one file per condition.
6. If anything smells, sparks, or resets, unplug USB.

## 6. Conditions

| name | phase | writes | imu | posture_log |
|---|---|---|---|---|
| empty | empty | on | n/a | off |
| steady | steady | on | on | off |
| steady_nowrite | steady | off | on | off |
| steady_noimu | steady | on | off | off |
| steady_log | steady | on | on | on |
| blend | blend | on | on | off |

Capture at least 40 ticks each; repeat each condition on a second day or power
cycle, since one run cannot show run-to-run drift.

## 7. Data format

CSV with metadata lines first, then the exact header `seq,t_start_us,dur_us`:

```
# phase: steady
# writes: on
# imu: on
# posture_log: off
# build: <git commit of the throwaway copy>
seq,t_start_us,dur_us
0,1234567,3996
```

`seq` counts ticks from 0 within a run (gaps mean dropped records). Analyze with:

```
python3 tools/nano_tick_timing.py steady.csv blend.csv --empty empty.csv
```

It prints `dur_us` and spacing statistics (n, min, median, mean, p95, max,
stdev), clamped records, sequence faults, and the empty overhead. Spacing
handles `micros()` wrap. `python3 tools/test_nano_tick_timing.py` checks it
on synthetic logs only; no real log exists in the repository.

## 8. Not decided here

No pass line, tick budget, or acceptable jitter is defined, and the analyzer
prints none. Tick time stays UNKNOWN until measured, and a criterion has to be
chosen by the owner against the measured spread. This document does not say
whether blend ticks are acceptable, whether smoothing should be adopted, or
whether the 20 ms update interval is right.
