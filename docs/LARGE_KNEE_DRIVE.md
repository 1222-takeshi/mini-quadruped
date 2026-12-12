# Large quadruped knee drive feasibility

Desk comparison for [#75](https://github.com/1222-takeshi/mini-quadruped/issues/75)
within the scope of the [#72 decision memo](LARGE_QUADRUPED_DECISION_JA.md).
Carry **2.5:1 external reduction** into simulation at 7 kg, with 9 kg
as a ceiling sensitivity and direct drive as the baseline. Include 3:1 as
a sensitivity if the torque screen tightens. The linkage result warrants
revisiting if fixed reduction cannot meet the swing speed or packaging
constraints.

## Load and motion assumptions

- From the [concept torque budget](LARGE_QUADRUPED.md#3-servo-sizing), use
  180/200 mm links, a 300 mm hip height, a backward knee, and foot travel
  from +60 to −60 mm during stance. Two legs share vertical load equally.
  With robot mass `m` in kg and horizontal knee-to-foot distance `a` in
  cm, static knee torque in kgf·cm is `(m/2) × |a|`. The concept uses a
  factor of 2 for the peak sizing screen. The largest arm is 14.3 cm at
  touchdown, giving 49.9/64.2 kgf·cm static and 99.9/128.4 kgf·cm with
  the margin at 7/9 kg. Here kgf·cm is the unit written as kg-cm in the
  concept.
- Use 0.60 stance duty, one of the cases reported in the decision memo.
  Added trajectory assumptions are cosine interpolation in horizontal
  position for each phase and 40 mm of sine-squared swing lift. One Hz is
  one full stance–swing cycle per leg per second. Flexion is measured
  from straight. Stance covers 72.9–75.9° and peaks at 15.6°/s per Hz.
  The full cycle covers 72.9–93.8° and peaks at 164.0°/s per Hz during
  swing. Limits for recovery, rest and transitions are open.
- This screen uses planar IK and vertical quasi-static forces. Simulation
  needs horizontal and asymmetric forces, swing inertia, touchdown and
  leg mass distribution. The modeled torque and speed peaks occur at
  different phases. Evaluate the combined torque–speed trajectory
  against the loaded limits at actual bus voltage, including sag.

## Input torque, travel and speed

The [CAD placeholder](../cad/fusion360/LargeQuadruped/README.md) assumes
a 45–65 kgf·cm stall class in an estimated 56 × 29 × 50 mm envelope.
At 7–9 kg the knee sizing requirement exceeds the entire range for
direct drive. Even the static 9 kg load approaches its 65 kgf·cm upper
end. At 85% transmission efficiency, the minimum fixed ratio to put the
peak within 65 kgf·cm is 1.81:1 at 7 kg and 2.33:1 at 9 kg. For the
45 kgf·cm end, those ratios rise to 2.61:1 and 3.36:1.

Let `r = |d(input angle)/d(knee angle)|`. Input torque for forward
drive is knee torque divided by `r × efficiency`, and input speed is
knee speed times `r`. The 85–95% efficiency range is a sensitivity
assumption for the added mechanism. Direct drive uses unity for the
external path. The numbers describe servo output requirements. The
same forward efficiency is used to show the static load scale, while
actual zero-speed holding and backdrive behavior depend on friction
and the actuator.

| Drive | Peak input at 7 kg (kgf·cm) | Peak input at 9 kg (kgf·cm) | Static input at 7 / 9 kg (kgf·cm) | Input travel | Peak input speed (°/s per Hz) |
|---|---:|---:|---:|---:|---:|
| Direct | 99.9 | 128.4 | 49.9 / 64.2 | 20.9° | 164 |
| 2:1 | 52.6–58.8 | 67.6–75.5 | 26.3–29.4 / 33.8–37.8 | 41.9° | 328 |
| 2.5:1 | 42.1–47.0 | 54.1–60.4 | 21.0–23.5 / 27.0–30.2 | 52.4° | 410 |
| 3:1 | 35.1–39.2 | 45.1–50.4 | 17.5–19.6 / 22.5–25.2 | 62.8° | 492 |
| Variable-ratio linkage illustration | 37.6–42.0 | 48.3–54.0 | 18.8–21.0 / 24.1–27.0 | 45.0° | 372 |

The linkage illustration assumes a smooth ratio declining linearly from
2.8 at minimum flexion to 1.5 at maximum flexion. It illustrates the
benefit of leverage in stance and less speed multiplication in swing.
A physical linkage needs to achieve that relationship across the
required range while avoiding dead center, interference, and excessive
pin loads. Actuator relocation might reduce distal inertia, with a
trade-off in pivot play, link deflection and swept volume.

At 0.5, 1 and 2 Hz the 2.5:1 case needs peak input speeds of 205, 410
and 820°/s respectively. These are kinematic demands. Stall ratings
serve only as the first torque screen. Continuous torque, current,
temperature, holding duration and recovery from a rest posture need
separate evidence at the working bus voltage. A 15% transmission energy
loss corresponds to 15% of input mechanical power dissipated during
forward drive at 85% efficiency. Use a separate friction and thermal
model for low speed and holding.

## Output position and packaging sensitivities

Express total reversal backlash and effective torsional stiffness at
the knee. An input-side lash contribution maps to the knee as
`input lash / r`. An input-side torsional stiffness reflects as
`r² × input stiffness` for an ideal rigid transmission. Include the
added transmission and support flexibility at the knee as well.
Servo position feedback upstream of the mechanism cannot directly
measure the resulting output error. The estimates below add full
reversal lash to elastic deflection `torque / stiffness` at the 9 kg
peak (12.6 N·m). The last column holds the hip fixed and uses the
200 mm lower link to project the small angular error to foot motion.

| Assumed backlash | Assumed stiffness | Elastic deflection | Combined error | Foot displacement |
|---:|---:|---:|---:|---:|
| 0.5° | 1,000 N·m/rad | 0.72° | 1.22° | 4.3 mm |
| 1.0° | 500 N·m/rad | 1.44° | 2.44° | 8.5 mm |
| 2.0° | 250 N·m/rad | 2.89° | 4.89° | 17.1 mm |

The CAD budget estimates 5.90 kg nominal, with an upper estimate of
7.00 kg before payload. The following are illustrative net changes
relative to that budget, applicable to any architecture after including
the servo, mechanism and mounts. Lateral growth assumes a local
outboard addition on both sides at the widest point. Costs are budget
deltas in JPY, excluding labor and any power-system changes. These
cases are sensitivity inputs with no architecture-specific quotes.

| Assumed change per knee | Nominal / upper robot mass | Added peak knee torque from mass | Added lateral span | Four-knee cost delta |
|---|---:|---:|---:|---:|
| +100 g, +5 mm, +JPY 5,000 | 6.30 / 7.40 kg | +5.7 kgf·cm | +10 mm | +JPY 20,000 |
| +200 g, +10 mm, +JPY 15,000 | 6.70 / 7.80 kg | +11.4 kgf·cm | +20 mm | +JPY 60,000 |

The nominal estimate has 275 g per knee of headroom to 7 kg if the
other blocks hold. The upper estimate has zero headroom. Direct drive
would need a new torque-capable servo envelope. External reduction
adds transmission and shaft support near the knee unless the layout
moves them upstream. A linkage adds a moving clearance requirement
along the leg and potentially a body or hip mounting load. Actual
mass, clearances and cost for each arrangement remain open.

## Simulation decision

Run the 2.5:1 case with the cited geometry and 7 kg target. Sweep 9 kg,
efficiency, backlash and stiffness, and track knee torque and speed
together through the gait and standing hold. Keep 3:1 only if its extra
travel and speed fit. Reject the fixed-reduction case if the required
trajectory falls outside a credible loaded torque–speed or continuous
thermal envelope at the actual bus voltage, if required motion exceeds
usable actuator travel, or if the mechanism cannot package within the
7 kg target. Use the 9 kg sensitivity to quantify how those margins
change.

For an initial simulation screen, flag combined foot error above
**5 mm** (assumed screening value, pending a control requirement).
At the 9 kg sizing peak that corresponds to 1.43° at the knee. With
0.5° backlash it requires roughly 780 N·m/rad or more. Reject a linkage
case if it fails to realize its local ratio through loaded stance and
swing without approaching a singularity or losing clearance. The
direct configuration remains a comparison case unless the load demand
or actuator envelope is revised.

## Reproduce

From the repository root with Python 3.9 or later:

```sh
python3 tools/large_knee_drive.py
python3 tools/large_knee_drive.py --check
make -C software test
```

The calculator samples 2,000 intervals per phase and uses analytical
joint velocity. The checks cover the concept lever arms, direct and
reduced torque, and the convergence of peak speed with sample count.
