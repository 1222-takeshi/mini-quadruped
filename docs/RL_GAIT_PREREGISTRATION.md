# RL gait study 1: preregistration

Status: **registered before any training run.** The sections down to
[Scope of claims](#scope-of-claims) are fixed. The acceptance criteria are not
to be edited after results exist; if they turn out to be badly chosen, record
that in a new dated section and say so, rather than changing them here. A
separate "Smoke check" section is added at the end after the smoke run, and
holds no criteria.

## Purpose

First reinforcement-learning study for gait learning on the MuJoCo model of the
mini quadruped (`rl/` package). The question is narrow: can PPO, given joint
position targets as actions, learn to walk forward for 10 simulated seconds
without falling **in this simulator, with these assumed actuator parameters**.

## Scope of claims

All results of this study describe the simulation only. They say nothing about
real-servo gait quality, real servo torque, lag, saturation, tracking,
transfer to hardware, or the robot's behaviour. The actuator parameters and
contact parameters below are unmeasured assumptions
(`simulation/dynamics_params.json`), and the diagnosis synthesis
([Synthesis](TROT_DIAGNOSIS.md#synthesis-what-the-diagnosis-established-and-what-remains-open))
states that hardware torque margin and tracking under load remain unverified.
A pass here is not evidence that a gait works on hardware, and a fail is not
evidence that it does not.

## Model

- Model: the MJCF produced by `python3 tools/make_mjcf.py` (committed copy
  `simulation/mini_quadruped.xml`). The environment loads that file and does
  not modify the generator. Checked on this branch: regenerating with the
  current `tools/make_mjcf.py` reproduces `simulation/mini_quadruped.xml`
  byte for byte.
- **Lower-link collision fix: present.** `lower_collision_length()` in
  `tools/make_mjcf.py` shortens the lower-link collision box so it ends above
  the foot-sphere bottom (docs/TROT_DIAGNOSIS.md section 8). Mass and inertia
  are unchanged by it.
- **Spawn-height initialisation: present, in `tools/mujoco_feasibility.py`**
  (`height_offset = floor_z - lowest_foot_bottom`, added to `qpos[2]`;
  section 9 of the diagnosis). The generated MJCF itself still has the
  nominal 95 mm base height, so the RL environment reimplements the same
  computation on every reset: after setting the reset joint pose and calling
  `mj_forward`, the base is raised by the floor height minus the lowest
  foot-sphere bottom, so no foot starts penetrating the floor.
- Timestep 0.0005 s, MuJoCo default (Euler) integrator, floor friction 1.0,
  foot sphere radius 3 mm, total mass 0.3172 kg. All as generated.
- No domain randomisation of masses, friction, gains or latency. No external
  pushes. No sensor noise.

## Actuator model (assumed, not measured)

Training uses the existing MJCF position actuators unchanged:
`force = kp*(ctrl - q) - kv*qdot`, `kp = 1.0 N m/rad`, `kv = 0.03 N m s/rad`,
force range clipped to **±0.177 N m** (the assumed cap, from a typical MG90S
stall torque; `servo_effort_limit` in `dynamics_params.json`, status
"assumption"). `kp`, `kv`, the cap, servo lag and rate limit, joint damping and
friction are all assumptions or unmeasured. The lag model of
`docs/ACTUATOR_MODEL.md` is **not** used. The diagnosis also left open
whether the saturation seen with this model is an artefact of the explicit
integrator at this timestep (section 11); a policy trained here may exploit
such artefacts. That is a known limitation of the study, not something it
tests.

## Environment

- Control rate 50 Hz (`dt_ctrl = 0.02 s`, 40 physics substeps per step).
- **Action space:** `Box(-1, 1, shape=(8,))`, order `FL_hip, FL_knee, FR_hip,
  FR_knee, RL_hip, RL_knee, RR_hip, RR_knee` (the actuator order in the MJCF).
  The action is a joint position target offset:
  `target = clip(q_neutral + 0.3 * a, joint_lo, joint_hi)` in radians, written
  to `ctrl`. `q_neutral` is the standing pose of the host gait with zero
  stride: hip -0.584097 rad (servo 56.53 deg) and knee +1.061572 rad (servo
  125.82 deg) on every leg. Action 0 is therefore "stand at neutral". There is
  no action filter.
- **Observation space:** `Box(-inf, inf, shape=(38,))`, float32:
  1. gravity direction in the body frame (3)
  2. base angular velocity, body frame (3)
  3. base linear velocity, body frame (3)
  4. base height above the floor, m (1)
  5. joint positions minus `q_neutral` (8)
  6. joint velocities (8)
  7. previous action (8)
  8. foot-floor contact flags, FL FR RL RR, 0/1 (4)

  Base linear velocity, base height and contact flags are simulator-privileged
  signals, not claimed to be measurable on the robot. Policy and value
  observations are normalised with SB3 `VecNormalize` (running mean/std,
  clip 10, no reward normalisation).
- **Reset:** neutral pose with uniform noise of ±0.05 rad on each joint
  (clipped to joint limits), zero velocities, base heading along +x, base
  raised by the spawn-height offset above. The noise is drawn from the
  episode seed.
- **Episode:** 500 control steps (10 s), truncated at that length.
- **Fall (termination):** base tilt from upright greater than 45 deg, or base
  height below 0.05 m (standing height is about 0.096 m; the lowest
  base-deck surface is 0.111 m above the base origin).

## Reward

Per control step, with `x` the base x position (forward is +x at spawn),
`vx = (x_t - x_{t-1}) / 0.02`, `vy`, `wz` the world-frame base lateral
velocity and yaw rate, `a` the action, `tau_j` the actuator force of joint j
after the last substep, and `n_feet` the number of feet in floor contact:

```
r = 5.0 * clip(vx, -0.2, 0.2)                       forward progress
  + 0.1                                             alive (not fallen)
  + 0.1 * [n_feet >= 2]                             foot-contact health (support)
  - 1.0 * [any non-foot geom in floor contact]      foot-contact health (belly/leg drag)
  - 1.0 * |vy|                                      lateral drift
  - 0.1 * |wz|                                      yaw rate
  - 0.01 * ||a_t - a_{t-1}||^2                      action rate
  - 0.05 * mean_j (tau_j / 0.177)^2                 actuator effort
  - 5.0 * [fell this step]                          fall penalty
```

`a_{-1} = 0`. A "foot" is the foot sphere geom; contact is any
floor-contact point involving it. "Non-foot geom" means any other geom in
contact with the floor. Per-step reward lies roughly in [-7, 1.2].

## Algorithm and hyperparameters

Stable-Baselines3 PPO, `MlpPolicy`, separate policy and value networks of two
64-unit tanh layers, CPU.

| Parameter | Value |
|---|---|
| parallel envs (`SubprocVecEnv`) | 16 |
| `n_steps` per env | 256 (4096 samples per update) |
| `batch_size` | 512 |
| `n_epochs` | 10 |
| `learning_rate` | 3e-4, constant |
| `gamma` / `gae_lambda` | 0.99 / 0.95 |
| `clip_range` | 0.2 |
| `ent_coef` / `vf_coef` | 0.0 / 0.5 |
| `max_grad_norm` | 0.5 |
| total timesteps (full study) | 3,000,000 |
| training seeds | 0, 1, 2 |
| checkpoints | every 100,000 timesteps, plus final |

Training environments use seeds below 1000. No hyperparameter is tuned between
seeds or after seeing evaluation results.

## Evaluation protocol

- Checkpoint evaluated: the **final** checkpoint of each training seed. No
  best-of-checkpoint selection and no selection using evaluation results.
- 20 episodes, environment seeds 1000 to 1019 (never used in training), 500
  control steps (10 s) each, deterministic policy (action = mean), the
  observation normalisation statistics saved with that checkpoint.
- Per episode the evaluator records: forward distance `x_end - x_start` (m),
  lateral displacement `|y_end - y_start|` (m), time upright (s, steps before
  a fall times 0.02, 10 s if no fall), whether it fell, whether any
  observation or reward was non-finite, and (reported only, not a criterion)
  the fraction of steps with a saturated actuator and the mean number of feet
  in contact.
- One MP4 of episode seed 1000 is rendered per evaluated checkpoint.
- Summary: means and minimums over the 20 episodes, written to JSON.

## Acceptance criteria (study 1, simulation-internal)

A training seed **passes** if its final checkpoint, over the 20 evaluation
episodes, satisfies all of:

1. **Finite:** no non-finite observation, reward or simulator state.
2. **Upright:** at least 18 of 20 episodes finish all 500 steps without a
   fall, and mean time upright is at least 9.0 s.
3. **Forward distance:** mean forward distance at least 0.15 m, and at least
   18 of 20 episodes with forward distance at least 0.05 m. (For scale: the
   host trot's nominal stride 36 mm per 1.6 s cycle is 22.5 mm/s, or 0.225 m
   in 10 s, as a kinematic figure only.)
4. **Heading:** mean lateral displacement at most 0.5 times the mean forward
   distance.

**Study 1 is accepted** if at least 2 of the 3 training seeds pass. Otherwise
it is reported as not accepted, with the per-criterion numbers, and the
criteria stay as written. The smoke run (below) is not evaluated against these
criteria and counts for nothing toward them.

## Not covered

Real servos, latency, lag, battery sag, sensor noise, friction or mass
variation, terrain, turning, speed commands, gait style (a policy that
shuffles or drags feet is not excluded by these criteria beyond the belly/leg
drag term), and sim-to-real transfer. Open-loop host-trot results in the
diagnosis are a separate study and are not used as a baseline here.
