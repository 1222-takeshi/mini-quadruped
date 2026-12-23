# Individual Profile v1 (R3)

`profile/mini_quadruped_profile.json` is the single versioned hardware profile for this specific mini-quadruped unit (`schema_version: "1.0"`, `profile_version: 1`). It separates **known defaults / confirmed hardware facts** from **unmeasured physical slots** so downstream tools (CAD generation, URDF/dynamics checks, and calibration sync) never mistake placeholder guesses for real bench measurements.

## Field format

Every leaf field uses the same four-key envelope:

```json
{
  "value": null,
  "unit": "mm",
  "status": "unmeasured",
  "provenance": {
    "source": null,
    "note": "Measure worst-case of 3 MG90S samples in Session 1 Section 0.",
    "recorded_at": "2026-12-24"
  }
}
```

(`provenance.recorded_at` is optional and uses `YYYY-MM-DD` when present.)

### Allowed `status` values and anti-invention rules

| Status | `value` rule | `provenance` rule | Meaning |
|---|---|---|---|
| `unmeasured` | Must be `null` | `source` may be `null`; `note` describes how to measure | Real measurement not taken yet |
| `measured` | Must be non-`null` | Both `source` and `note` must be non-empty real measurement notes (placeholder/assumed wording such as `TBD`, `assumed`, `estimated`, `placeholder`, `typical`, `N/A`, or `measurements_sample.json` is rejected) | Physically measured on this robot unit |
| `default` | Must be non-`null` | Non-empty `source` and `note` | Design/firmware constant mirrored from repo source of truth |
| `estimated` | Must be non-`null` | Non-empty `source` and `note` | Engineering estimate (mass budget) |
| `confirmed` | Must be non-`null` | Non-empty `source` and `note` | Confirmed hardware identity (2S Li-Ion, Nano clone, PCA9685) |

The validator (`tools/profile_loader.py`) enforces these rules per field:

- Every field enforces its expected `unit` (for example, all `geometry.defaults` and `geometry.measured` entries must use `"mm"`, servo angles `"deg"`, and mass `"g"`).
- Every field enforces its allowed `status` values:
  - Required design/firmware defaults (`geometry.defaults.*`, `servos.defaults.*`) only accept `default`.
  - Knee offsets (`servos.legs.*.knee.offset`) use `default` before calibration and `measured` after calibration (never `unmeasured` or `estimated`).
  - Physical measurement and arrival-inspection slots (`geometry.measured.*`, `servos.legs.*.*.direction`, `servos.legs.*.hip.offset`, `servos.legs.*.*.range_min/max`, `mass.total_measured`, `power.ubec_model`, `power.servo_rail_min_voltage_under_load`, and unmeasured board fields) only accept `unmeasured` (with `value: null`) or `measured` (never `estimated`, `default`, or `confirmed`).
- Any field marked `measured` without a real `provenance.source` and `provenance.note` is rejected.

## Profile sections

- **`geometry.defaults`**: Fixed design geometry (`upper_link_l1`, `lower_link_l2`, `hip_x`, `hip_y`, `hip_z`, `link_y_offset`, `hip_height`, `deck_l`, `deck_w`, `deck_t`, `deck_gap`) kept in sync with `cad/make_parts.py`, `cad/assembly_check.py`, `software/leg_ik.hpp`, and `software/gait.hpp`.
- **`geometry.measured`**: 14 physical part dimensions matching the keys of `cad/apply_measurements.py` (MG90S body/flange/horn/plug, 2S Li-Ion pack, PCA9685, and Nano clone). All start `null` / `unmeasured`.
- **`servos`**:
  - `servos.defaults`: Firmware PWM and center defaults (`servo_center = 90 deg`, `pwm_freq = 50 Hz`, `pulse_min = 500 us`, `pulse_max = 2500 us`).
  - `servos.legs.<FL|FR|RL|RR>.<hip|knee>`: PCA9685 channel (`default`) plus `direction`, `offset`, `range_min`, and `range_max`. Initially only knee `offset` carries the firmware default (`-25.0 deg`, `status: "default"`); all other direction, offset, and safe-range slots start `null` / `unmeasured`.
- **`mass`**: Component and total mass estimates (`status: "estimated"`, matching `docs/FRAME_DESIGN.md` and `tools/make_urdf.py`) plus `total_measured` (`null` / `unmeasured`).
- **`power`**: Confirmed `2S Li-Ion` battery type (`7.4 V` nominal) and `UBEC (5-6 V)` servo rail regulator, plus `unmeasured` slots for `ubec_model` and `servo_rail_min_voltage_under_load`.
- **`boards`**: Confirmed `Arduino Nano (clone)` (`mini-B` USB) and `PCA9685 16ch I2C` (`0x40` default), plus `unmeasured` slots for `usb_serial_ic`, `bootloader_fqbn`, `board_revision`, and optional `imu.model`.

## How Session 1 measurements fill the profile

Follow [SESSION1.md](SESSION1.md) in order and update `profile/mini_quadruped_profile.json` at the end of each section, setting `"status": "measured"` along with `provenance.source`, `provenance.recorded_at`, and a brief `provenance.note` describing the measurement method:

| Session 1 section | Bench action | Profile fields filled |
|---|---|---|
| **Section 0 — Arrival inspection** | Measure worst-case of 3 MG90S servos, flange, horn pitch circle, plug height, 2S battery pack, PCA9685, and Nano with calipers ([FRAME_DESIGN.md](FRAME_DESIGN.md#measurements-on-arrival-before-cad-v1)); inspect Nano USB chip and PCA9685 silkscreen | `geometry.measured.*` (14 fields), `boards.controller.usb_serial_ic`, `boards.pwm_driver.board_revision`, `power.ubec_model` |
| **Section 1 — Flash and bus checks** | Flash Nano and record working `arduino-cli` FQBN; run I2C scan confirming PCA9685 at `0x40` ([BRINGUP.md Stage A](BRINGUP.md#stage-a---nano-firmware-bring-up-issue-3)) | `boards.controller.bootloader_fqbn`, update `boards.pwm_driver.i2c_address` status from `default` to `measured` (if verified on bus) |
| **Section 2 — Calibration** | Fit horns and sweep each hip/knee joint on stand; record per-leg direction (`+1`/`-1`), offset (`deg`), and safe min/max limits ([BRINGUP.md Stage B](BRINGUP.md#stage-b---per-servo-calibration-issue-4)) | `servos.legs.<FL\|FR\|RL\|RR>.<hip\|knee>.{direction,offset,range_min,range_max}` |
| **Section 3 — First stand** | Weigh assembled robot with battery on scale; measure minimum PCA9685 `V+` voltage during static stand ([BRINGUP.md Stage C](BRINGUP.md#stage-c---bench-gait-test-and-first-steps-issue-5)) | `mass.total_measured`, `power.servo_rail_min_voltage_under_load` |

### Synthetic example update after Section 0

The snippet below uses synthetic, illustrative numbers to show the target JSON format (not a real bench measurement):

```json
"servo_body_l": {
  "value": 22.4,
  "unit": "mm",
  "status": "measured",
  "provenance": {
    "source": "Session 1 Section 0 bench log",
    "recorded_at": "2026-12-24",
    "note": "Digital caliper max across 3 MG90S units (22.3, 22.4, 22.3 mm)."
  }
}
```

Once `geometry.measured` entries are populated, `profile_loader.export_cad_measurements(profile)` produces a plain `dict[str, float]` using the exact keys expected by `cad/apply_measurements.py`.

## Validation and consistency checks

Run from the repository root:

```sh
python3 tools/check_profile.py
python3 -m unittest discover -s tools -p 'test_profile.py' -v
```

Or via `software/Makefile`:

```sh
make -C software check-profile
```

`tools/check_profile.py` validates the JSON schema and provenance rules via `tools/profile_loader.py`, then verifies that:

1. `geometry.defaults` match `cad/make_parts.py`, `cad/assembly_check.py`, `software/leg_ik.hpp`, and `software/gait.hpp`.
2. `servos.defaults`, per-leg PCA9685 channels, I2C address, and default knee offsets (`-25.0 deg`) match `software/firmware/quadruped_nano/quadruped_nano.ino` and `software/gait.hpp`.
3. `mass` component estimates match `tools/make_urdf.py`.

### Python reader API

Downstream scripts (such as dynamics or CAD input checkers) can import `tools/profile_loader.py` directly:

```python
from tools import profile_loader

profile = profile_loader.load_profile()  # validates automatically
geo_defaults = profile_loader.get_geometry_defaults(profile)
measured_geo = profile_loader.export_cad_measurements(profile)
servos = profile_loader.get_servo_calibration(profile)
mass = profile_loader.get_mass_summary(profile)
inventory = profile_loader.get_inventory_summary(profile)
```
