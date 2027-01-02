# Physics-simulation feasibility (R9)

Part 1 records one MuJoCo run. Part 2 is a desk check of Isaac Lab. Neither
part defines pass/fail criteria, and nothing here claims the robot walks.

## Part 1: MuJoCo run

### What ran

- `tools/make_mjcf.py` generates `simulation/mini_quadruped.xml` from the
  geometry defaults in `profile/mini_quadruped_profile.json` and the masses in
  `simulation/dynamics_params.json`. The layout mirrors `tools/make_urdf.py`
  (box links, hip/knee axes about -Y, URDF servo-range joint limits). Total mass
  is 0.3172 kg. Inertias are the same uniform-box estimates as the URDF.
- `tools/mujoco_feasibility.py` compiles the C++ gait (`software/gait.cpp`,
  default `GaitConfig`: hip height 95 mm, stride 36 mm, duty 0.5, knee offset
  -25 deg, 40 samples per cycle), converts servo angles to joint angles
  (hip - 90 deg, knee - 65 deg), and feeds them, linearly interpolated, to 8
  position actuators. One cycle is 1.6 s (`CYCLE_MS` in the firmware). The run
  is 0.5 s of holding the first pose, then 5 cycles, at a 0.5 ms timestep
  (17000 steps).
- MuJoCo 4.2.0 in a local virtualenv (not committed). Result file:
  `simulation/mujoco_feasibility_result.json`.
- `tools/test_make_mjcf.py` regenerates the MJCF, checks it parses, that the
  committed file is current, that masses sum to the dynamics total, and (when
  `mujoco` is installed) that MuJoCo loads and steps it. The MuJoCo test is
  skipped where the package is absent.

### Recorded numbers

| item | value |
|---|---|
| model loads | yes |
| steps completed | 17000 of 17000, no error, no NaN/Inf state |
| foot-tip position vs C++ `foot_position` at row 0 | max difference about 1e-14 mm |
| mean feet in contact with floor | 0.005 (min 0, max 4) |
| per-leg floor-contact fraction of steps | 0.001 to 0.002 |
| non-foot floor contact points, summed over steps (`non_foot_floor_contact_points_summed_over_steps`) | 23916 (a count of contact points accumulated over all steps, not a number of steps; several points can occur in one step) |
| base displacement over the gait phase (x, y) | -0.075 m, -0.161 m |
| final base height | 0.050 m (0.095 m nominal) |
| final tilt from vertical | 179.8 deg (upside down) |
| gait targets outside the model joint range | yes, flagged by a 1e-9 rad tolerance; the range is the URDF servo range rounded to 0.1 deg, so the excess is expected to be under that rounding (not measured) |
| max joint tracking error | 0.25 rad |
| steps with at least one actuator at its force limit (0.177 N m, read from `servo_effort_limit` in `simulation/dynamics_params.json`) | 94 % |

These are the recorded outputs of one run. In this configuration the model
settled at nominal height during the hold, then left the nominal pose shortly
after the trajectory started and ended inverted on the floor. The cause was
**not diagnosed**. Candidates, none tested: the actuator gains, the foot and
floor contact parameters, the stance feet being commanded exactly onto the
floor with no compliance, and the 0.177 N m limit. A run with the force limit
removed went numerically unstable, so no comparison is available. The data does
not show whether the gait would work on hardware.

> **Update (2027-01-02):** The open question of why the recorded run ended
> upside down is answered in the
> [2027-01-02 addendum to TROT_DIAGNOSIS.md](TROT_DIAGNOSIS.md#addendum-2027-01-02-integrator-switch-from-euler-to-implicitfast):
> MuJoCo's default explicit Euler integrator was numerically unstable on the
> assumed velocity damping term at the light knees, driving velocity chatter
> and actuator saturation. `tools/make_mjcf.py` now defaults to
> `integrator="implicitfast"`, and `simulation/mujoco_feasibility_result.json`
> has been regenerated for that default (archived with its time series in
> `simulation/integrator_study/`). The original Euler summary tabulated above
> remains unchanged in `simulation/clamp_study/default.json` and
> `simulation/clearance_study/default.json`.

### What is assumed, not measured

- Actuator gains (kp 1.0 N m/rad, kv 0.03 N m s/rad) were chosen to keep the
  integration stable at the first attempt's timestep; they are not servo
  measurements (servo lag is unmeasured in `simulation/dynamics_params.json`).
  The timestep was reduced from 1 ms to 0.5 ms after an earlier run saturated
  continuously. The foot sphere radius (3 mm) and floor friction (1.0) are
  also assumptions.
- No joint damping, friction or foot restitution, as those are unmeasured.
- Masses are estimates; inertias are derived boxes.

### What did not run

- No parameter sweep, no gain tuning beyond the one change above, no
  repeat runs (MuJoCo is deterministic, but only one configuration ran).
- No comparison against the real robot.
- No servo model beyond a PD position actuator with a force limit.

### Optional per-step time-series output

`tools/mujoco_feasibility.py` accepts an opt-in `--timeseries PATH` flag. When
omitted, behaviour and `simulation/mujoco_feasibility_result.json` are
unchanged. When given, the summary JSON format and contents remain unchanged
and the runner additionally writes one JSON object per completed finite
simulation step (JSONL) to `PATH`. No pass/fail criteria are defined.

Each JSONL line contains:

| field | type | meaning |
|---|---|---|
| `step` | integer | 0-based simulation step index (`0` to `steps_requested - 1`) |
| `time_s` | number | post-step simulation time (`data.time`) in seconds |
| `base_height_m` | number | post-step base Z position (`data.qpos[2]`) in meters |
| `tilt_deg` | number | post-step angle between the base +Z axis and world +Z axis in degrees (`0` upright, `180` inverted) |
| `foot_contact` | object | per-leg floor-contact booleans for `FL`, `FR`, `RL`, and `RR` (`true` when that foot geom contacts `floor` on that step) |
| `actuator_saturated` | boolean | `true` if at least one actuator satisfies `abs(actuator_force) >= force_limit - 1e-9` on that step |

If the model fails to load, no time-series file is created. If a step produces
a non-finite `qpos` state, the loop stops before emitting a record for that
step. The committed `simulation/mujoco_feasibility_result.json` above predates
this flag, so no time-series file is committed. `tools/test_mujoco_feasibility.py`
verifies the CLI flag, byte-identical default behaviour, and JSONL output using
a short stubbed run without requiring `mujoco` or `numpy`.

See [TROT_DIAGNOSIS.md](TROT_DIAGNOSIS.md) for the offline diagnosis design for
why the trot falls (the Section 3 offline JSON analyser and Section 4 opt-in
per-step time-series output are implemented).

### Reproduce

```
python3 -m venv .venv && .venv/bin/pip install mujoco numpy
.venv/bin/python tools/make_mjcf.py
.venv/bin/python tools/mujoco_feasibility.py
.venv/bin/python tools/mujoco_feasibility.py --timeseries PATH
.venv/bin/python tools/test_make_mjcf.py
python3 tools/test_mujoco_feasibility.py
```

## Part 2: Isaac Lab desk check (not an install test)

Isaac Sim / Isaac Lab was **not installed or run**. The requirement values
below are from the author's recollection of NVIDIA's published requirements and
may be out of date; re-check them against the current NVIDIA documentation
before buying or installing anything.

### This machine

| item | value |
|---|---|
| CPU | aarch64, 20 cores (10x Cortex-X925, 10x Cortex-A725) |
| GPU | NVIDIA GB10, compute capability 12.1, driver 580.178.04, CUDA 13.0 |
| GPU memory | `nvidia-smi` reports N/A (unified memory shared with the CPU) |
| RAM | 121 GiB total (4.5 GiB free at the time; the machine was in use) |
| disk free | 621 GB of 3.7 TB on `/` |
| OS | Ubuntu 24.04.5 LTS, kernel 7.0.0-1019-nvidia |

At the time of the check another process was using the GPU (96 % utilisation,
about 11 GB), so any free-memory figure is not representative.

### Requirements comparison (Isaac Sim / Lab, from memory)

| requirement | typical published value | this machine | status |
|---|---|---|---|
| CPU architecture | x86_64 (recent releases also list aarch64 for DGX Spark / Jetson-class) | aarch64 | unverified: depends on release and install path |
| OS | Ubuntu 22.04/24.04 or Windows 10/11 | Ubuntu 24.04 | met |
| NVIDIA driver | recent branch (about 535 or newer, newer for Isaac Sim 5.x) | 580 | met (unverified against an exact minimum) |
| GPU with RT cores | RTX-class required for the full renderer | GB10 has RT cores per NVIDIA, not checked here | unverified |
| GPU VRAM | 16 GB minimum, 24 GB or more recommended | unified memory, no dedicated figure | unverified |
| system RAM | 32 GB minimum, 64 GB recommended | 121 GiB | met |
| disk | about 50 GB or more | 621 GB free | met |
| CPU | 8+ cores recommended | 20 cores | met |
| Python / pip packages | version pinned per release | not checked | unverified |

### Practical conclusion (desk assessment, not an install test)

- **DGX Spark (GB10, aarch64, unified memory):** on paper it covers RAM, disk,
  OS and driver. Whether a given Isaac Sim / Lab release ships working aarch64
  builds with full rendering for GB10 is the open question and cannot be
  settled from this desk check. Headless physics-only training is the likelier
  fit than rendered runs. Verify against the current release notes first.
- **RTX 4070 SUPER Windows PC (x86_64, 12 GB VRAM):** the 12 GB VRAM is below
  the commonly cited 16 GB minimum, so it likely runs only small scenes or
  headless, low-environment-count work, with out-of-memory risk. Windows is a
  supported Isaac Sim platform, but Isaac Lab on Windows has had more rough
  edges than Linux. This is an expectation, not a measurement.
- For this project's scale (8 joints, one robot), MuJoCo already loads and
  steps the model (Part 1); Isaac is only worth the cost if GPU-parallel
  training or photoreal rendering is needed.
