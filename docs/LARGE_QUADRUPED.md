# Large Quadruped: Concept and Rough Design

**Status: concept draft, not a decision record.** (Issue #51.) All
numbers are targets, assumptions, or estimates. No part has been
selected, measured, or checked against a datasheet, and this document
proposes no purchases.

## 1. Concept and role

An indoor, dog-scale quadruped: the goal form of the line whose study
form is the mini quadruped in this repository.

- The wider family vision is carrying and patrol-type tasks around the
  home. This machine is the legged platform of that pair.
- It will be developed alongside the planned quadruped simulation base:
  individual-difference parameters (link lengths, masses, joint zero
  offsets and directions, servo limits) are externalised, and the
  simulation and the real machine use the same parameter structure.
- The mini remains the small testbed for control-law ideas.

## 2. Target specification (rough targets)

| Item | Target | Study version, for scale |
|---|---|---|
| Body length | 450-550 mm | 116 mm deck |
| Standing height | 350-450 mm | 95 mm hip height |
| Total mass, everything on board | 6-9 kg | about 0.35 kg |
| Leg DOF | 3: hip abduction, hip pitch, knee pitch | 2 |
| Actuators | 12 | 8 |
| Upper link L1 | 170-190 mm | 50 mm |
| Lower link L2 | 190-210 mm | 60 mm |

Nominal geometry used below: L1 = 180 mm, L2 = 200 mm, hip-pitch axis
height h = 300 mm.

Height check: the leg's full reach is 360-400 mm, so "standing height"
cannot mean hip-axis height at the upper end. It is read here as ground
to top of body. With h = 300 mm plus 50-100 mm of body above the hip
axis this gives 350-400 mm; reaching 450 mm needs longer or straighter
legs or a superstructure. The upper end is to be revisited.

## 3. Servo sizing

### Assumptions

- Trot: 2 diagonal legs support the body and share the load equally.
- Sizing mass m = 9 kg (top of the target), so the vertical force per
  supporting leg is F = 9 / 2 = 4.5 kgf.
- Stride scales from the study version (36 mm at 95 mm hip height) to
  about 114 mm at 300 mm, so the foot is up to 60 mm (rounded up) fore
  or aft of the hip-pitch axis.
- Knee points backward, as on the mini.
- Quasi-static, vertical ground force only. Leg mass, friction forces,
  body shift, and impacts are left to the margin factor.

### Static torque (torque = F x horizontal lever arm)

**Hip pitch**, lever arm = foot offset from the hip axis:

    T_hip = 4.5 kgf x 6.0 cm = 27 kg-cm

**Knee pitch**, lever arm = horizontal distance from knee to foot. From
two-link IK at h = 300 mm:

| Foot x from hip | Knee x from hip | Lever arm | Knee torque at 4.5 kgf |
|---|---|---|---|
| -60 mm | -138 mm | 7.8 cm | 35 kg-cm |
| 0 mm | -116 mm | 11.6 cm | 52 kg-cm |
| +60 mm | -83 mm | **14.3 cm** | **64 kg-cm** |

**Hip abduction**, assuming the foot is 80 mm lateral of the abduction
axis (a layout assumption, no CAD yet):

    T_abd = 4.5 kgf x 8.0 cm = 36 kg-cm

### Dynamic margin and required class

A margin factor of 2.0 (assumed) covers touchdown impact, acceleration,
uneven load sharing, and the neglected leg mass.

| Joint | Static at 9 kg | Required at 9 kg (x2) | Required at 7 kg (x2) |
|---|---|---|---|
| Hip abduction | 36 kg-cm | 72 kg-cm | 56 kg-cm |
| Hip pitch | 27 kg-cm | 54 kg-cm | 42 kg-cm |
| Knee pitch | 64 kg-cm | **128 kg-cm** | **100 kg-cm** |

The comparison figure is stall torque at the actual bus voltage.

### Conclusion

- **The large version uses serial-bus servos with position, torque (load),
  and current feedback.** This is the project's standing rule: servos
  without feedback cannot support learning or fault analysis. MG90S-class
  PWM servos (about 2 kg-cm, no feedback) are out on both counts.
- Required class: roughly **100-130 kg-cm at the knee** and 60-75 kg-cm
  at the hip joints. The knee drives the choice.
- **The knee at 9 kg is a real risk.** 128 kg-cm is at or beyond the top
  of the 12 V serial servo classes assumed here. Working assumption:
  design toward **7 kg or less** and treat 9 kg as a ceiling that needs a
  knee reduction or linkage, a straighter stance, or a shorter stride.
- **Thermal check still open.** Stall torque is not a continuous rating.
  The 64 kg-cm static knee load is half of a 128 kg-cm stall figure and
  may overheat a servo if held. Continuous torque, current draw, and a
  rest (lie-down) posture must be checked before any selection.

### Example families (class references only)

| Family (class reference) | Rough unit price (estimate) | Note |
|---|---|---|
| Feetech high-torque serial series | JPY 15,000-35,000 (estimate) | Lower cost; torque and feedback quality to be verified per model |
| Dynamixel X class (540 size) | JPY 60,000-90,000 (estimate) | About 100 kg-cm stall class; marginal for the 9 kg knee |
| Dynamixel P class | JPY 150,000 or more each (estimate) | Torque headroom, but heavier and typically a 24 V class, which breaks the 12 V premise |

### Bus voltage, battery, regulation

The working premise is a **12 V servo bus**.

- 3S LiPo (11.1 V nominal, 12.6 V full): can feed the bus directly if the
  servo rating allows, but sags below 12 V, so torque must be derated.
- 4S LiPo (14.8 V nominal, 16.8 V full): above the maximum of many 12 V
  class servos, so it needs a high-current step-down regulator. This
  holds the bus steady at the cost of mass, heat, and money.
- Current assumption: 5-10 A average and 20-30 A peaks on the servo bus.
- The onboard PC gets its own regulator, so servo surges cannot brown it
  out. A main fuse and a servo-power cut-off switch are required.
- Runtime illustration: 3S 5,000 mAh is about 55 Wh; at 80% usable and
  100 W average draw that is about 25 minutes (estimate).

## 4. Compute and sensing

    onboard PC (ROS 2) --USB/serial--> bus-servo controller board
        --TTL or RS-485 bus--> 12 servos (commands out, feedback back)

- Gait, kinematics, and estimation run on the PC as software. The
  controller board bridges PC and servos. Design goal: command and
  feedback for all 12 servos at 100 Hz or better (to be verified).
- IMU: the owned MPU-6050 can serve early bring-up. Limits: no
  magnetometer (yaw drifts), noise and bias drift that make it a weak
  base for state estimation, and an I2C link that needs a short run or a
  small bridge to the PC. The final IMU is open.
- Foot contact sensing is optional. Servo load and current may give a
  coarse contact signal first.

### Onboard PC: requirements as design assumptions

| Requirement | Assumption |
|---|---|
| Processing content | ROS 2 plus the gait-control and servo-telemetry loop (section 4, 100 Hz class), state estimation from the IMU and servo feedback, and camera processing with headroom. Learning-model inference (VLA class) is NOT a base requirement - it belongs to the high-performance PC class below, as a future option. |
| Power | 25 W average or less (about a quarter of the 100 W illustration above) |
| Mass | 0.8 kg or less, including its mount and cooling |
| Size | Within 160 x 120 x 60 mm |

These assumptions fit the light and standard PC classes in section 5.
The high-performance class (AGX Orin / Thor class) breaks both the
25 W power assumption and, with carrier board and cooling, likely the
0.8 kg / size envelope as well: choosing it reopens the mount design,
the cooling path, and the battery and runtime figures in section 3.
That is a recorded design trade-off, not an oversight.

The body reserves a **parameterised mounting area** (length, width,
height, hole pattern, mass) near the centre of mass. This document does
not define PC classes: the common-base track owns the PC class framework
(light/standard/high-performance), and PC-inclusive totals are added
once it lands.

## 5. Rough cost

Presented in the common format for the large versions: the parts side
(excluding the onboard PC) plus the onboard PC by class, so totals can
be compared across robots and classes. The PC classes are the
common-base track's framework (principal report, 2026-12-04); this
document references them and does not define its own.

| Block | Range, JPY (estimate) | Assumption |
|---|---|---|
| Servos x12 | 180,000-420,000 (estimate) | Lower-cost serial family at 15,000-35,000 each, if it meets section 3 |
| Controller board | 3,000-15,000 (estimate) | One bus adapter or controller |
| Frame material / print | 15,000-60,000 (estimate) | Filament, or cut sheet plus printed brackets; includes reprints |
| Battery + power | 15,000-40,000 (estimate) | Packs, charger, regulators, fuse, switch |
| IMU / sensors | 0-20,000 (estimate) | 0 = owned MPU-6050 only; upper end adds a better IMU and foot contacts |
| Fasteners / cables | 5,000-20,000 (estimate) | Screws, inserts, bearings, wiring, connectors |
| **Total** | **218,000-575,000 (estimate)** | Excludes onboard PC, camera, tools, spare servos, labour |

With Dynamixel X-class servos instead, the servo block becomes about
720,000-1,080,000 and the parts side about 758,000-1,235,000 (both
estimates). Servos dominate either way.

### PC-inclusive totals by class

PC prices are the common-base framework's estimates (principal report
section 26, 2026-12-04; memory-market prices move, re-check at
selection time). Parts side: 218,000-575,000 from the table above.

| PC class | PC price (estimate) | PC-inclusive total (estimate) | What the class buys |
|---|---|---|---|
| Light (Pi class) | 20,000-35,000 (0 if a unit on hand is reused) | **238,000-610,000** (218,000-575,000 if reused) | Control, telemetry and basic camera processing; estimation kept light |
| Standard (Jetson Orin Nano Super class) | 45,000-90,000 | **263,000-665,000** | Camera recognition and visual state estimation on board |
| High-performance (AGX Orin / Thor class) | 300,000-550,000 | **518,000-1,125,000** | Learning-model (VLA class) inference on board; reopens power, mass and cooling per section 4 |

Rough mass check (estimate): servos 2.0 kg, frame 1.5-3.0 kg, battery
and power 0.5-1.0 kg, PC 0.8 kg or less, wiring and electronics
0.3-0.6 kg: about 4.5-7.4 kg before any carried load. A payload counts
against the same torque budget and is not yet allowed for.

## 6. Correspondence: study version to goal version

| Subsystem | Study (mini) | Goal (large) |
|---|---|---|
| Actuation | MG90S PWM, no feedback | Serial-bus servos with feedback |
| Leg DOF | 2, sagittal only | 3, adds hip abduction for lateral stability and foot placement |
| Compute | Nano bare metal, gait in firmware | Onboard PC with ROS 2, gait as software |
| Power | 2S + UBEC, 5-6 V rail | 3S/4S + 12 V bus |
| Sensing | Optional MPU-6050 logging | IMU in the control loop + servo telemetry |
| Gait / control | Fixed trot, 2D IK, stability-margin tooling | 3D IK; the same stability and sweep tooling concepts scale up |
| Structure | Printed plates, 140 mm part limit | Larger printed parts, possibly split, or laser-cut sheet + printed brackets |

## 7. Inventory position

**Carries over**

- MPU-6050 modules (5 in the inventory ledger) for early IMU work.
- Tools.
- Gait and stability software concepts (`software/`, including
  `software/tools/`). The code is 2D and per-leg sagittal, so the ideas
  carry over more than the source does.
- The mini itself, as the control-law testbed. It cannot validate
  abduction, torque feedback, or large-scale dynamics.

**Not covered by inventory**

- The 12 large servos.
- The bus-servo controller board.
- Battery (and the matching power parts).
- Frame stock.

These are handled under the cheap outsourcing/procurement premise: they
are assumed obtainable at low cost when the design is firm enough. This
is a statement of the gap, not a purchase proposal. The onboard PC is
outside this section (see section 4).

## Open questions

1. Mass design point (7 kg or 9 kg) and whether any payload is required.
2. Knee drive: direct servo, reduction, or linkage.
3. Continuous torque of candidate servo classes at the bus voltage.
4. Standing-height definition and the upper end of the target.
5. 3S direct versus 4S regulated.
