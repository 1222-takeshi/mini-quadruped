# Large Quadruped: Continuous Torque and Thermal Evidence

**Status: bounded desk feasibility (issue #74).** This is not a concept
approval, a detailed design, a part selection or a purchase proposal. It
selects and recommends no part. All loads are quasi-static estimates from
the geometry in [LARGE_QUADRUPED.md](LARGE_QUADRUPED.md); no servo was
measured.

Reproduce every number here with:

    python3 tools/large_torque_profile.py --check

## 1. Model and assumptions

Geometry (from LARGE_QUADRUPED.md sections 2-3 and the #70 gait
comparison): L1 180 mm, L2 200 mm, hip-pitch axis height 300 mm, stride
120 mm (foot from +60 mm to -60 mm of the hip axis during stance), knee
pointing backward, foot 80 mm lateral of the abduction axis.

- Vertical ground force only. Leg mass, friction, impacts, body shift and
  payload are not modelled. Swing-phase torque is taken as **zero**, which
  is optimistic for the cycle RMS (leg weight and acceleration are real
  loads in swing).
- The abduction lever is a parallel offset (80 mm), so the leg plane is not
  tilted and the abduction torque is constant `F x 80 mm`.
- Trot: diagonal pairs in phase, pairs half a cycle apart. The foot moves
  at constant speed through stance; torque follows the foot position.
- Centre of mass at the body centre, so all four legs are identical. In
  the #70 comparison the support line passes through the body centre during
  two-leg support, so equal sharing is the idealisation at zero margin.
- **Load sharing, two bounds** at duty 0.50 / 0.60 / 0.65:
  - *equal*: body weight is split equally among the legs on the ground.
    Duty 0.50 has no overlap (each stance leg carries m/2). At 0.60 and 0.65
    all four legs share during the overlap (m/4 each, `duty - 0.5` of the
    cycle at the start and again at the middle). Mean leg force over a
    cycle is m/4 by construction (checked).
  - *conservative*: each stance leg carries m/2 for the whole stance at
    every duty, as if the other pair never takes any load. This is the
    planning bound for peak and RMS; it is not physical load transfer. Real
    sharing during overlap is not determined by this model.
- Two different factors are kept apart. **Quasi-static load** is `F x lever`
  above. The **x2 sizing margin** (assumed in LARGE_QUADRUPED.md for impact,
  acceleration, uneven sharing and leg mass) is applied only in the "x2"
  column of section 2; it is a peak-strength margin and is **not** a thermal
  factor and is not applied to any RMS or hold figure.

Torque definitions: **peak** = max over the cycle; **hold** = standing, four
legs, F = m/4, foot under the hip (x = 0); **stance RMS** = RMS over the
stance phase; **cycle RMS** = RMS over the whole cycle with zero torque in
swing (= stance RMS x sqrt(duty)). Units are kg-cm (N-m = kg-cm x 0.0981).

## 2. Check against the existing static table

F = m/2, hip foot offset 60 mm, knee lever at foot +60 mm (143 mm from IK;
knee x of -138 / -116 / -83 mm at foot -60 / 0 / +60 mm reproduced).

| Joint | 9 kg static | 9 kg x2 | 7 kg static | 7 kg x2 | Existing table (9 kg static / x2 9 kg / x2 7 kg) |
|---|---|---|---|---|---|
| Hip abduction | 36.0 | 72.0 | 28.0 | 56.0 | 36 / 72 / 56 |
| Hip pitch | 27.0 | 54.0 | 21.0 | 42.0 | 27 / 54 / 42 |
| Knee pitch | 64.2 | 128.4 | 49.9 | 99.9 | 64 / 128 / 100 |

The tool asserts these (rounded). The reproduction confirms the arithmetic
only; it does not validate the geometry or the force model.

## 3. Torque profile (kg-cm, quasi-static, no x2)

"Conservative" sharing, which sets the planning peak. Peak and hold are the
same at every duty under this bound; stance RMS is the same too, and only
the cycle RMS grows with duty.

| Mass | Joint | Peak | Hold (x=0) | Stance RMS | Cycle RMS d=0.50 | d=0.60 | d=0.65 |
|---|---|---|---|---|---|---|---|
| 7 kg | Abduction | 28.0 | 14.0 | 28.0 | 19.8 | 21.7 | 22.6 |
| 7 kg | Hip pitch | 21.0 | 0.0 | 12.1 | 8.6 | 9.4 | 9.8 |
| 7 kg | Knee pitch | 49.9 | 20.4 | 40.6 | 28.7 | 31.4 | 32.7 |
| 9 kg | Abduction | 36.0 | 18.0 | 36.0 | 25.5 | 27.9 | 29.0 |
| 9 kg | Hip pitch | 27.0 | 0.0 | 15.6 | 11.0 | 12.1 | 12.6 |
| 9 kg | Knee pitch | 64.2 | 26.2 | 52.1 | 36.9 | 40.4 | 42.0 |

"Equal" sharing (ideal overlap relief), duty 0.50 identical to the above.
Values at 9 kg; 7 kg scales by 7/9.

| Joint | d | Peak | Stance RMS | Cycle RMS |
|---|---|---|---|---|
| Abduction | 0.60 | 36.0 | 31.2 | 24.1 |
| Abduction | 0.65 | 36.0 | 29.1 | 23.5 |
| Hip pitch | 0.60 | 18.0 | 10.7 | 8.3 |
| Hip pitch | 0.65 | 14.5 | 9.4 | 7.6 |
| Knee pitch | 0.60 | 60.9 | 45.2 | 35.0 |
| Knee pitch | 0.65 | 59.4 | 42.2 | 34.1 |

Standing hold with four legs at 9 kg, by foot x (-60 / 0 / +60 mm): knee
17.5 / 26.2 / 32.1, abduction 18.0 (constant), hip pitch 13.5 / 0 / 13.5.
At 7 kg: knee 13.6 / 20.4 / 25.0, abduction 14.0, hip 10.5 / 0 / 10.5.

Observations (about the model only):

- The hip-pitch hold is 0 at x = 0 because only vertical force is modelled.
  It is not a statement that the hip joint is unloaded; leg weight and
  foot-force direction will make it non-zero.
- The abduction joint is a constant `F x 80 mm` through stance; duty barely
  relieves it under the conservative bound. Its hold is the lowest-risk
  number only if the stance really is symmetric.
- LARGE_QUADRUPED.md suggested "64 kg-cm static knee load is half of a
  128 kg-cm stall figure". The knee quasi-static torque is 64 peak, 52
  stance RMS and 37-42 cycle RMS at 9 kg (conservative); the 128 kg-cm
  figure is the x2 margin, not the thermal duty.
- Duty 0.60-0.65 lowers hip-pitch and knee peak only if overlap load relief
  is real. The conservative bound shows no peak benefit and a higher cycle
  RMS (more time in stance). A justified duty is a gait-tuning decision,
  not made here.

## 4. Manufacturer evidence (accessed 2026-12-12)

Servo classes already named in LARGE_QUADRUPED.md section 3: Feetech
high-torque serial series, Dynamixel X class (540 size) and Dynamixel P
class. One representative model per class was read on the manufacturer
site; these are class references, not selections. The page texts were read
through a fetch-and-summarise step. Items marked **(s)** came through a
summary rather than verbatim and should be re-checked against the live page
before they are relied on.

| Item | Feetech STS3215 (12 V, ST-3215-C018) | ROBOTIS XM540-W270 | ROBOTIS PH42-020-S300-R |
|---|---|---|---|
| URL | https://www.feetechrc.com/525603.html | https://emanual.robotis.com/docs/en/dxl/x/xm540-w270/ | https://emanual.robotis.com/docs/en/dxl/p/ph42-020-s300-r/ |
| Stall torque | "Peak stall torque: 30kg.cm@12V" (about 2.94 N-m) | 10.0 N-m @ 11.1 V, 10.6 N-m @ 12.0 V (about 108 kg-cm), 12.9 N-m @ 14.8 V **(s)** | Not published on the page; refers to a performance-graph image |
| Stall current | "Stall current: 2.7A@12V" | 4.2 / 4.4 / 5.5 A at the three voltages **(s)** | Not published on the page |
| Continuous torque | **Not published.** "Rated torque: 10kg.cm@12V" is labelled *rated*, with no definition of duty or temperature | **Not published** | "Continuous Torque 5.1 N-m" (about 52 kg-cm) **(s)**, at 24.0 V |
| Continuous current | **Not published** (only "Runnig current(at no load): 180 mA@12V") | **Not published** | 1.5 A **(s)** |
| Voltage | Operating range 4-14 V | 10.0-14.8 V, 12.0 V recommended **(s)** | 24.0 V input **(s)**, i.e. outside the 12 V bus premise |
| Thermal | Operating -20 to 60 C; temperature feedback and overload/over-current protection mentioned, **no threshold published** | Operating -5 to +80 C **(s)**; Temperature Limit(31) default 80 C, range 0-100 C, sets the Overheating Error bit; wait 20 min or more after overheating **(s)** | Operating -5 to +55 C **(s)**; Temperature Limit(31) default 80 C; 20 min cool-down advice **(s)** |
| Mass | 55 g | 165 g **(s)** | 340 g **(s)** |

Both ROBOTIS pages state (via summary **(s)**) that the stall torque rating
"is different from its continuous output rating", that stall is the maximum
momentary torque, and that the performance graph is a closer guide to real
use. The PH42 page also says to consult ROBOTIS for long-term use. The
Feetech page has no sentence relating stall to rated or continuous torque.

The Feetech spec sheet linked from the product page
(https://www.feetechrc.com/Data/feetechrc/upload/file/20260622/6391772519923113075854851.pdf)
could not be read (the text layer did not extract), so nothing is taken
from it.

### What this evidence does and does not say

- **Published continuous torque exists for only one of the three classes
  here (PH42, at 24 V).** For the Feetech and XM540 pages, continuous torque
  is **not published** and is **not inferred from stall torque**. The
  Feetech "rated" figure is not treated as continuous because the page does
  not define it.
- Voltage matters: the PH42 figure is for 24 V and the 12 V premise does not
  apply to it; the XM540 stall figure changes by about 29% between 11.1 V and
  14.8 V. No torque at the other voltage is derived here.
- A published temperature *limit* is a protection trip point (a ROBOTIS
  parameter, default 80 C), not a continuous rating and not a statement of
  how long a given load can be held below it.
- Side by side, for context only: the 9 kg computed knee loads (peak 64,
  stance RMS 52, cycle RMS 37-42, hold 26-32 kg-cm) are of the same order
  as the one published continuous figure (about 52 kg-cm, at 24 V). The
  9 kg knee x2 figure (128 kg-cm) is above the published XM540 stall at
  11.1 V and 12.0 V (about 102 and 108 kg-cm), about equal to it at 14.8 V
  (about 132 kg-cm), and well above the Feetech 12 V stall (30 kg-cm). This
  compares numbers only; it is not a pass/fail or a ranking of parts, and
  the classes without a continuous figure have nothing to compare to.

## 5. Limits of this analysis

- Quasi-static vertical force only; real RMS will be higher with leg
  inertia, swing loads, impacts and friction. The size of that gap is
  unknown.
- Equal fore-aft and left-right load sharing; no payload (any payload
  raises every figure, see the 5.90 kg nominal and 7.00 kg ceiling mass
  budget in cad/fusion360/LargeQuadruped/README.md).
- A single stride (120 mm) and stance height (300 mm); no sweep.
- The model treats the joint torque as the servo output torque; a knee
  reduction or linkage would change both the torque and the speed seen by
  the servo and is not analysed.
- The fetch step summarised two of the three pages (marked **(s)**).

## 6. Evidence that would close the feasibility question

1. Per candidate class, a manufacturer-stated or measured continuous (or
   thermally limited) torque at the planned bus voltage and ambient
   temperature, with the duty or case-temperature definition. Where
   unpublished, ask the manufacturer or measure it.
2. Bench measurement on one servo: hold and cycle the 9 kg and 7 kg knee
   torques (hold 26 and 20 kg-cm; stance profile 52 and 41 kg-cm RMS)
   using a torque arm and weight, record servo case/driver temperature,
   current, and the time to the temperature limit or to a steady state.
   The servo's own load, current and temperature feedback is the measurement
   path. Draft log format and procedure:
   [LARGE_CONTINUOUS_TORQUE_BENCH.md](LARGE_CONTINUOUS_TORQUE_BENCH.md).
3. Re-check of the **(s)** items against the live manufacturer pages, and a
   read of the Feetech spec sheet PDF.
4. A load model that includes leg inertia and swing torque, plus a fixed
   duty and payload decision (open questions 1-2 in LARGE_QUADRUPED.md), so
   the RMS targets above stop being a range.
5. A knee-drive decision (direct, reduction or linkage), since it changes
   the torque the servo must supply.

Until 1 and 2 exist for at least one class at the planned bus voltage, the
continuous-torque feasibility of the knee remains open.
