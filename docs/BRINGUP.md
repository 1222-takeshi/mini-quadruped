# Bring-up, Calibration, and Bench Test Procedures

Step-by-step procedures and checklists for Issues #3 (firmware
bring-up), #4 (per-servo calibration), and #5 (bench gait test and
first steps). Written so the work can start the day the parts arrive,
with no design decisions left open. Record results in the tables in
this file (or copy them into the issue) as each step is done.

## Power and safety rules (all stages)

- Servo power comes from the UBEC (2S Li-Ion 7.4 V input, 5-6 V output) into
  the PCA9685 V+ terminal. **Never** power servos from the Nano's
  5 V pin or from USB.
- Nano (USB or its own regulated input), PCA9685 logic VCC, and the
  UBEC output share a common ground. A missing common ground is the
  most common cause of random servo motion.
- First power-up of any new wiring: bench supply or UBEC with the
  robot unloaded (no legs fitted, or robot suspended), one servo
  connected at a time.
- If the Nano resets when servos move, stop: that is servo-rail
  brownout, not a software bug. Check UBEC current rating and wiring
  before continuing.
- Keep the battery disconnected while wiring. Li-Ion handling per the
  pack maker's instructions; never leave a charging pack unattended.

### Wiring diagram

```text
POWER - SERVO RAIL (separate from Nano power)
  [2S Li-Ion +]        --(7.4 V nom)--------------> [UBEC IN+]
  [2S Li-Ion -]        --(battery negative)-------> [UBEC IN-] -> COMMON GND
  [UBEC OUT+]        --(5-6 V servo rail)-------> [PCA9685 V+ screw terminal]
  [UBEC OUT-]        --(servo rail return)------> [PCA9685 GND] -> COMMON GND
  [PCA9685 ch 0..7]  --(SIG / V+ / GND)---------> 8x MG90S servos
    ch0/1: FL hip/knee  ch2/3: FR hip/knee  ch4/5: RL hip/knee  ch6/7: RR hip/knee

POWER - LOGIC (Nano NEVER from servo rail V+; servos NEVER from Nano 5V)
  [USB (bring-up) OR own regulated feed] -------> [Nano USB / VIN]
  [Nano 5V]          --(5 V logic only)---------> [PCA9685 VCC] (do not bridge V+)
  [Nano 5V*]         --(IMU logic, if fitted)---> [MPU-6050 VCC]

COMMON GROUND (one ground joining battery, UBEC, PCA9685, and Nano)
  [2S Li-Ion -] ---+--- [UBEC IN- / OUT- (GND)]
                 +--- [PCA9685 GND]
                 +--- [Nano GND]
                 +--- [MPU-6050 GND]  (if fitted)

I2C BUS (keep leads short and clear of the servo bundle)
  [Nano A4 (SDA)]    --(I2C SDA)---+------------> [PCA9685 SDA]  (0x40, A0-A5 open)
                                   +------------> [MPU-6050 SDA] (0x68, if fitted)
  [Nano A5 (SCL)]    --(I2C SCL)---+------------> [PCA9685 SCL]  (0x40)
                                   +------------> [MPU-6050 SCL] (0x68, if fitted)
  [MPU-6050 AD0]     --(addr select)------------> COMMON GND     (0x68, if fitted)

* MPU-6050: verify the breakout has an onboard 3.3 V regulator before feeding 5 V;
  bare 3.3 V parts need 3.3 V power and level shifting (see docs/POSTURE.md).
```

### Record at build time

| Item | Value |
|---|---|
| UBEC model and rated current | |
| PCA9685 board revision | |
| Servo-rail connector type | |
| Servo-rail wire gauge / length | |

## Stage A - Nano firmware bring-up (Issue #3)

Toolchain (command line, no IDE required). Use Arduino CLI 1.6.0 to
match the [firmware compile workflow](../.github/workflows/firmware-compile.yml).

```sh
arduino-cli core update-index
arduino-cli core install arduino:avr@1.8.8
arduino-cli lib install "Adafruit BusIO@1.17.4"
arduino-cli lib install "Adafruit PWM Servo Driver Library@3.0.3"
arduino-cli compile --fqbn arduino:avr:nano software/firmware/quadruped_nano
arduino-cli upload -p <port> --fqbn arduino:avr:nano software/firmware/quadruped_nano
```

Clone Nano boards often use the old bootloader; if upload fails with
sync errors, retry with `--fqbn arduino:avr:nano:cpu=atmega328old`
and record which variant this board needs below.

Checklist - acceptance is "PWM output on all 8 channels":

- [x] Sketch compiles with no errors. See [Nano compile size](#nano-compile-size).
      Re-check after edits.
- [ ] Board flashes; note bootloader variant that worked: ________
- [ ] I2C scan finds the PCA9685 at 0x40
- [ ] With a single test servo (or servo tester / oscilloscope if
      available), channels 0-7 each produce a 50 Hz pulse that
      sweeps when the commanded angle changes
- [ ] Pulse width at 0 / 90 / 180 deg is approx. 500 / 1500 / 2500 us
- [ ] No Nano reset or servo jitter with all 8 channels driven
      (servos unloaded is fine at this stage)
- [ ] Serial control (9600 bps, newline-terminated): on power-up the
      robot holds the neutral pose and does not walk until `g` is
      sent. Check `?` prints help, `n` re-commands neutral, and
      `s <ch> <deg>` moves one channel

### Nano compile size

Nano compile on 2026-12-17 for arduino:avr:nano, with gait smoothing, IMU
sample buffer initialization, and millis() wrap handling, used 15,934 of
30,720 bytes of Flash (51%) and 841 of 2,048 bytes of static SRAM (41%).
Built with Arduino CLI 1.6.0, arduino:avr 1.8.8, Adafruit BusIO 1.17.4,
and Adafruit PWM Servo Driver Library 3.0.3.

The AVR core supplies AVR GCC `7.3.0-atmel3.6.1-arduino7`, Wire 1.0, and
SPI 1.0. Static allocation leaves 1,207 bytes of SRAM for stack and heap.
The millis() wrap fix adds 134 bytes of Flash and 8 bytes of static SRAM
compared with the preceding build (15,800 bytes of Flash, 833 bytes of
static SRAM).
The build ran on a host with no board attached.

### I2C failures and serial replies

These are source-level observations for the Nano sketch.

- **PCA9685 status.** Send `i` for one read-only reply, for example
  `pca9685 boot=present write_failures=0 last_channel=-1`.
  `boot` records the startup probe as `present` or `absent`. The setup
  still calls `setPWMFreq()` and commands neutral after either result.
  `write_failures` counts failed `setPWM()` calls since reset, including
  boot pose, manual commands and gait. It saturates at 65,535.
  `last_channel` is -1 until the first failure and tracks the most recent
  failed channel (0–7), even at saturation. Successful writes and queries
  leave the latch intact. Replies such as `center`, `set`, `neutral`,
  and `gait on` still report command handling when the calls return.
  The status covers returned probe and servo-write results. Use the Stage A
  scan for bus discovery and the output checks to verify PWM.
- **MPU-6050 missing or startup probe failing.** Startup requires
  `WHO_AM_I` to read `0x68` and the wake write to succeed. Otherwise
  `p` replies `no imu` for that boot. When the shared bus is usable,
  the optional sensor can be omitted and servo commands still run.
- **Stalled bus.** The sketch requests a 25 ms Wire timeout with I2C
  peripheral reset only when `WIRE_HAS_TIMEOUT` is defined. The
  [AVR core 1.8.8 Wire header][avr-wire] used by compile CI exposes the
  API without defining that macro, so the stock Nano build leaves the
  [default timeout disabled][avr-twi]. A stuck shared bus can block
  setup or the main loop, including serial handling. On a core that
  enables the guarded call, the timeout applies to Wire waits.
  A peripheral reset alone cannot clear a line held low by a device.
- **Recovery.** PCA9685 initialization and IMU probe/wake run at
  startup. Later servo commands or gait updates can issue new writes,
  but the sketch neither retries the failed write nor reinitializes the
  PCA9685. After a successful IMU startup, failed or short reads and
  all-zero accelerometer samples are skipped. Polling continues if the
  calls return, so valid samples can resume without a reset. `log on`
  still reports the logging toggle, and one previously accepted sample
  may still be pending. If the IMU failed startup or needs waking again,
  reset the Nano after correcting the fault. For a bus or PCA9685 fault,
  follow the power rules above, restore wiring and logic power, then
  restart and repeat the existing scan and PWM checks.

[avr-wire]: https://github.com/arduino/ArduinoCore-avr/blob/1.8.8/libraries/Wire/src/Wire.h
[avr-twi]: https://github.com/arduino/ArduinoCore-avr/blob/1.8.8/libraries/Wire/src/utility/twi.c

## Stage B - Per-servo calibration (Issue #4)

Reference neutral pose (from the C++ model, foot at x=0, z=95 mm):
hip joint -33.5 deg, knee joint +60.8 deg, i.e. servo commands of
hip 56.5 deg and knee 125.8 deg with direction +1, hip offset 0 deg,
and knee offset -25 deg on every leg.

Procedure, repeated per leg (FL, FR, RL, RR), servos fitted to the
frame but the robot suspended:

1. Disconnect the horn from the link. Command the servo to its
   centre (90 deg) with the firmware's serial commands (`c` for all
   channels, or `s <ch> 90` for one; 9600 bps) or a servo tester
   set to 1500 us.
2. Fit the horn/link so the leg points as close as possible to the
   reference neutral pose; this minimises the offset to record.
3. Command the reference neutral pose (`n` over serial). Measure
   the remaining error:
   if the leg moves opposite to the model when the phase advances,
   set that joint's direction to -1; then set the offset so the
   commanded pose matches the model pose.
4. Sweep the joint +/-20 deg around neutral and confirm the motion
   direction and smoothness, then record the values and observed
   safe min/max angle range in the table.
5. Enter the final values in BOTH places that must stay in sync:
   `software/gait.hpp` (`GaitConfig`) and
   `software/firmware/quadruped_nano/quadruped_nano.ino`. Use FL, FR, RL, RR
   order for both offset arrays. Run `make -C software test check-params`
   after editing the values.
6. Post-calibration cross-check (robot still on the stand, feet free):
   after flashing the calibrated values, command the boot neutral pose
   (`n` or reset), then start gait (`g`) and sweep `u <stride> <duty> <turn>`
   across the firmware's allowed ranges (`stride` 10-60, `duty` 0.4-0.75,
   `turn` -0.6..0.6). Confirm every servo command stays inside that
   servo's calibrated safe range recorded in the table below (no stop
   hit, binding, or continuous buzz). Only after this passes, proceed to
   the Stage C floor test.

Recording table (initial values: dir +1, hip offset 0, knee -25):

| Leg | Hip dir | Hip offset | Knee dir | Knee offset | Hip safe (deg) | Knee safe (deg) | Checked |
|---|---|---|---|---|---|---|---|
| FL | | | | | | | |
| FR | | | | | | | |
| RL | | | | | | | |
| RR | | | | | | | |

Tuning log line format (`u` parameters reset to compiled defaults on
reboot, so always note whether a check was before or after a reboot):

```text
YYYY-MM-DD | u <stride> <duty> <turn> | <pose or check> | <before-reboot|after-reboot> | <notes>
```

Example:
`2026-12-02 | u 36 0.50 0.00 | boot neutral + u sweep on stand | after-reboot | all 8 joints inside safe range`

Acceptance (Issue #4): with legs attached, the commanded neutral
pose matches the reference pose on all four legs.

## Stage C - Bench gait test and first steps (Issue #5)

`gait on` and `ok` acknowledge commands immediately. Each smoothstep blend
takes 500 ms from its first gait tick. A start blends from the last commanded
pose. A running `u` blends the old and new gaits at the same phase. During a
blend, the latest valid `u` queues for the next transition. Stopping with `g` holds
the last commanded frame. An accepted `n`, `c`, or `s` stops gait and writes
the requested pose or channel immediately. Each stop saves queued parameters
for the next start.

Keep the firmware's slow default cycle (1600 ms) for all first runs.

1. Legs in the air (robot suspended, feet free):
   - [ ] Diagonal pairs move together (FL+RR, FR+RL), pairs alternate
   - [ ] No servo stalls, buzzes continuously, or runs hot for
         10 s of continuous trot (the Issue #5 acceptance run)
   - [ ] No link or bracket interferes at any point of the cycle
2. Standing on the floor, power on, gait paused at neutral:
   - [ ] Robot stands level without legs splaying or collapsing
   - [ ] Battery/UBEC wiring is not pinched by any leg sweep
   - [ ] Record the first-stand servo-rail check in the table below
3. First steps on the floor:
   - [ ] Continuous trot for at least 10 s (acceptance), record
         distance and any veer for Issue #6
   - [ ] Stop conditions: servo stall, frame crack, repeated Nano
         reset, battery or UBEC hot to the touch

First-stand power check (recorded here because the unloaded Stage A
check cannot show the stand-up current margin):

| Item | Value |
|---|---|
| Servo-rail (V+) minimum voltage measured during first stand | |
| Reset or jitter observed under load (yes/no + note) | |

Observation log (one row per run):

| Date | Stage | Cycle (ms) | Result | Notes |
|---|---|---|---|---|
| | | | | |

## Troubleshooting quick reference

| Symptom | First check |
|---|---|
| Nano resets when servos move | Servo rail: UBEC rating, separate servo supply, common ground |
| All servos jitter | Common ground; PCA9685 VCC from Nano 5 V (logic) not from V+ |
| One leg moves in reverse | That leg's dir sign (Stage B), not the gait code |
| One joint never reaches pose | Horn fitted one spline tooth off; re-centre per Stage B step 1-2 |
| Upload fails with sync errors | Clone old-bootloader variant (Stage A) |
| Servo buzzes at neutral | Load too high or offset pushing past a mechanical stop; re-check Stage B |
