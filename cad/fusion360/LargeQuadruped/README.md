# Large quadruped: Fusion 360 rough-design script and mass budget

**Status: concept-stage rough design (issue #65).** `LargeQuadruped.py`
generates geometry envelopes only, using dimensions from
[docs/LARGE_QUADRUPED.md](../../../docs/LARGE_QUADRUPED.md) and rough
placeholder estimates. **Not for fabrication** — no part has been
selected or measured, and the script has not yet been run on a real
Fusion 360 install (if it fails, record the error message).

## How to run

1. In Fusion 360 open **Utilities -> Scripts and Add-Ins**.
2. Add the `cad/fusion360/LargeQuadruped` folder as a script.
3. Run it. Each envelope is created as its own component from sketches
   and extrudes so the timeline stays editable.

Unlike `MiniQuadruped.py` (where parts stack at the origin), components
are placed in a rough assembled front-left layout so clearances between
the body plates, internal `_ref` volumes, and one 3DOF leg can be
inspected directly. Mirror or pattern the three leg components to the
remaining three corners when mocking up the full quadruped.

## Components

| Component | Qty (full robot) | Notes |
|---|---|---|
| `body_plate_bottom` | 1 | Bottom body plate envelope (`z` inner face `-40 mm`), with placeholder standoff, shoulder, and PC holes |
| `body_plate_top` | 1 | Top body plate envelope (`z` inner face `+40 mm`) |
| `abduction_block` | 4 | Front-left shoulder abduction block envelope (mirror 2 for right side); X-axis abduction bore + Y-axis hip-pitch bore |
| `hip_pitch_link` | 4 | Upper link (`L1 = 180 mm`) simple plate envelope in XZ plane |
| `knee_pitch_link` | 4 | Lower link (`L2 = 200 mm`) simple plate envelope in XZ plane with foot pad envelope |
| `servo_ref` | 12 (1 shown) | `_ref` placement envelope for one 45–65 kg-cm class serial servo (not fabricated) |
| `pc_ref` | 1 | `_ref` reserved onboard PC volume near CoM (not fabricated) |
| `battery_ref` | 1 | `_ref` battery pack volume estimate aft of PC (not fabricated) |

## Parameter correspondence to `docs/LARGE_QUADRUPED.md`

All parameters at the top of `LargeQuadruped.py` are in **mm** (converted
internally to cm for the Fusion 360 API).

| Script parameter(s) | Value (mm) | Basis / status | `LARGE_QUADRUPED.md` section |
|---|---|---|---|
| `BODY_L` | `500.0` | Concept midpoint of 450–550 mm target | §2 Target specification |
| `BODY_W`, `BODY_GAP`, `PLATE_T` | `240.0`, `80.0`, `4.0` | Rough body-box envelope (**estimate**); clears 120×60 mm PC and shoulder bays | §2 Target specification (body height check) |
| `L1`, `L2` | `180.0`, `200.0` | Nominal upper (170–190) and lower (190–210) link lengths | §2 Target specification |
| `HIP_H_NOMINAL` | `300.0` | Nominal stance hip-axis height (reference only; leg drawn straight at full reach 380 mm) | §2 Target specification |
| `HIP_X`, `ABD_Y` | `190.0`, `100.0` | Shoulder centre fore/aft and abduction axis Y (**estimate**; 380 mm wheelbase) | §2–§3 layout envelope |
| `HIP_LAT_OFF` (`HIP_Y = 180.0`) | `80.0` | Lateral offset from abduction axis to hip-pitch / foot plane | §3 Servo sizing (hip abduction assumption) |
| `ABD_BLOCK_X`, `ABD_BLOCK_Z`, `LINK_T`, `UPPER_W`, `LOWER_W`, `LINK_END`, `PIVOT_R`, `LINK_CLEAR` | `48.0`, `56.0`, `10.0`, `36.0`, `30.0`, `18.0`, `6.0`, `2.0` | Simple block/plate envelope dimensions (**estimate**) | §2–§3 3DOF leg concept |
| `SERVO_L`, `SERVO_W`, `SERVO_H` | `56.0`, `29.0`, `50.0` | 45–65 kg-cm serial-bus servo class envelope (**estimate**; no model selected) | §3 Servo sizing |
| `PC_L`, `PC_W`, `PC_H` (`PC_X = 40.0`) | `160.0`, `120.0`, `60.0` | Reserved onboard PC mounting volume (`PC_X` is an **estimate** near CoM) | §4 Onboard PC requirements |
| `BAT_L`, `BAT_W`, `BAT_H` (`BAT_X = -130.0`) | `140.0`, `48.0`, `42.0` | 3S/4S 5,000 mAh LiPo pack class volume (**estimate**) | §3 Bus voltage, battery, regulation |

Standing height note: with `HIP_H_NOMINAL = 300.0 mm`, `BODY_GAP = 80.0 mm`,
and `PLATE_T = 4.0 mm` centred at `z = 0`, the top plate sits at
`z = +44.0 mm` (`344 mm` above ground, before any top cover or sensors).
This sits near the lower end of the 350–450 mm target and matches the
open height check in `docs/LARGE_QUADRUPED.md` §2.

## Mass budget (all figures are estimates)

Working design goal from `docs/LARGE_QUADRUPED.md` §3: **7.00 kg or less**
(with 9 kg treated as a hard ceiling that forces knee torque revisions).
Every figure in the table below is an **estimate** with no measured parts
and excludes any carried payload.

| Block | Nominal (estimate) | Range (estimate) | Basis (`LARGE_QUADRUPED.md`) |
|---|---|---|---|
| 12 servos | 2.00 kg (estimate) | 1.80–2.10 kg (estimate) | 12 × ~167 g (estimate) for 45–65 kg-cm serial class (§3, §5) |
| Frame plates / links | 2.00 kg (estimate) | 1.50–2.50 kg (estimate) | Lightened top/bottom plates (~0.70 kg) + 4 × 3DOF leg envelopes, brackets, bearings, standoffs (~1.30 kg) (§5; see note below) |
| Battery + power | 0.75 kg (estimate) | 0.55–1.00 kg (estimate) | 3S/4S 5,000 mAh LiPo (~0.40–0.52 kg) + PC regulator, optional 4S bus buck, fuse, cut-off switch (§3, §5) |
| PC (standard class) | 0.70 kg (estimate) | 0.50–0.80 kg (estimate) | Jetson Orin Nano Super class + carrier, heatsink/fan, mount; capped at the 0.80 kg assumption (§4, §5) |
| Wiring / misc | 0.45 kg (estimate) | 0.30–0.60 kg (estimate) | Bus-servo controller board, IMU, 12-servo power/signal harness, fasteners, inserts, foot pads (§4, §5) |
| **Total (sum of blocks)** | **5.90 kg (estimate)** | **4.65–7.00 kg (estimate)** | Sum of all 5 blocks above, no payload |
| **Design goal** | **7.00 kg** | **7.00 kg** | Working assumption ceiling (§3) |
| **Margin vs. 7.00 kg goal** | **+1.10 kg / +15.7% (estimate)** | **+2.35 to 0.00 kg (estimate)** | Positive = under goal |

### Mass budget notes

- **Frame mass is the primary swing item.** `docs/LARGE_QUADRUPED.md` §5
  gives a rough frame range of 1.5–3.0 kg (estimate). The high column
  above caps the frame at 2.50 kg (estimate); if solid unlightened stock
  pushes the frame to 3.00 kg (estimate), the worst-case sum reaches
  **7.50 kg (estimate)** (`-0.50 kg` over the 7.00 kg goal) and moves
  into the 7–9 kg risk band where direct knee-servo torque becomes
  marginal (§3).
- **PC class trade-off.** Moving from the standard class (0.70 kg
  estimate) to the high-performance class (AGX Orin / Thor) breaks the
  0.80 kg PC mass and 25 W power assumptions (§4) and would reopen both
  the battery sizing and this mass budget.
- **No payload allowance.** Any carried load consumes the +1.10 kg
  (estimate) nominal margin directly and adds to the knee and hip
  torque requirements in §3.
