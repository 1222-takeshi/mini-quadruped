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

## Smoke check (added after the smoke run)

This section was added after the preregistration commit and does not change
any registered item above. **These numbers are a smoke check that the pipeline
runs. They are not results of the study, were not evaluated against the
acceptance criteria, and count for nothing toward them.**

Setup, deliberately small and not the registered budget: training seed 0,
4 envs, 20,480 timesteps (20 PPO updates; registered: 16 envs, 3,000,000
timesteps), checkpoint every 8,192 steps, hard wall-clock limit 300 s, all
other PPO settings as registered, registered (Euler) model. Python 3.12.3,
mujoco 4.2.0, gymnasium 1.4.0, stable-baselines3 2.9.2, torch 2.16.0 (CPU),
numpy 2.6.0, imageio 2.39.0, in a local virtual environment created from
`rl/requirements.txt`. `PY` below is that environment's Python interpreter. Commands:

```
"$PY" rl/train_ppo.py train --out OUT/run --seed 0 --n-envs 4 \
    --total-timesteps 20480 --checkpoint-freq 8192 --max-wall-seconds 300
"$PY" rl/train_ppo.py eval --checkpoint OUT/run/final.zip --out OUT/eval
```

What ran:

- Training started and finished in 29 s of training wall time (about 34 s
  including start-up), all 20,480 timesteps. Checkpoints written:
  `ckpt_8192`, `ckpt_16384`, `final` (each with its normalisation file).
- Rollout reward values were finite at all 20 updates and changed from update
  to update. Mean per-step reward over each 1,024-step rollout, first to
  last: -1.443 (1,024 steps), -1.329, -1.198, ..., -0.783 (18,432), -1.288
  (19,456), -1.098 (20,480); range -1.443 to -0.783. Mean episodic return
  (SB3 monitor, last 100 episodes): -72.4 at the first update, -430.3 at the
  second, -391.9 at the last (mean episode length 354 steps at the end).
- Evaluation ran with the registered protocol (20 episodes, seeds 1000-1019,
  500 steps, deterministic) on the smoke `final` checkpoint: 19 of 20
  episodes fell, mean time upright 5.66 s (min 2.98 s), mean forward
  distance -1.54 m (min -11.15 m, max +5.89 m), mean lateral displacement
  3.76 m, actuator saturated on 100% of steps, mean 1.01 feet in contact. The
  evaluator also prints the registered acceptance check, which fails every
  criterion except "finite"; that is expected for a 20k-step policy and is not
  a result.
- An MP4 of episode seed 1000 rendered (EGL backend, 480x360, 409 frames at
  50 fps, 8.2 s before the fall).
- Tests: `rl/test_env.py` (6 tests: reset/step shapes, finite rewards, spawn
  height, seed determinism, standing stays up, truncation, neutral pose) pass,
  as do the existing `tools/`, `cad/` and `software` host test scripts run
  here.

### Finding: the registered model is numerically unstable under explicit integration

The magnitudes above are implausible for a 0.3 kg robot over 10 s (metres of
travel, saturation on every step, even from a near-random policy). A
diagnostic with the zero action ("stand at neutral"), 5 seeds, 5 s,
`rl/diag_stand.py`, found:

| integrator | max joint speed | steps with saturated actuator | mean |x| | mean tilt at end | fell |
|---|---|---|---|---|---|
| Euler (registered) | 23.3 rad/s | 100% | 5.26 m | 30.0 deg | 3 of 5 |
| implicitfast | 1.41 rad/s | 0% | 0.002 m | 0.2 deg | 0 of 5 |
| implicit | 1.41 rad/s | 0% | 0.002 m | 0.2 deg | 0 of 5 |

With the registered Euler integrator, a robot commanded to stand still
chatters between the force limits and skates across the floor; with the
implicit integrators the same model and gains stand still. This is consistent
with the open question in the diagnosis
([section 11](TROT_DIAGNOSIS.md#11-hold-phase-saturation-which-pd-term-reaches-the-cap)),
and is not specific to RL: the `kv = 0.03` velocity term acts on very small
link inertias at a 0.5 ms explicit step. The effect for this study is that a
policy trained in the registered setup can earn forward distance from
numerical chatter, so passing the registered criteria there would not mean a
gait. The registered setup was left unchanged (the environment's `integrator`
argument defaults to the MJCF's Euler and exists only for this diagnostic).
Whether to amend the registration (for example to `implicitfast`, recorded as
a dated amendment before any full run, with the acceptance criteria
untouched) is a decision for the study owner before the full 3M-step run; no
full run has been started.

## Amendment 1 (2026-12-30): integrator changes from Euler to implicitfast

Recorded before any full run; no full (3,000,000-step) training run has been
started.

**Change.** For all training and evaluation in study 1, the MuJoCo integrator
is `implicitfast` instead of the Euler integrator named in the Model section.
Timestep (0.0005 s), model, gains and everything else in that section are as
registered. The environment's `integrator` argument now defaults to
`"implicitfast"`; `QuadrupedEnv(integrator="euler")` selects Euler for
diagnostics, and `rl/diag_stand.py` still compares Euler, implicitfast and
implicit.

**Reason.** The stand-still diagnostic in the Smoke check section (zero
action, 5 seeds, 5 s): under Euler the robot chatters between the actuator force
limits on 100% of steps, reaches 23.3 rad/s joint speed and skates 5.26 m on
average (3 of 5 fell); under `implicitfast` it stands still with 0% saturated
steps, 1.41 rad/s peak joint speed and 0.002 m drift (0 of 5 fell). A policy
trained under Euler could earn forward distance from numerical chatter, so
passing the criteria there would not mean a gait.

**Not changed.** The acceptance criteria, the reward, the observation and
action spaces, the hyperparameters, the training budget and seeds, and the
evaluation protocol are NOT changed by this amendment. They stay exactly as
registered above.

### Confirmation (smoke check, not a study result)

These numbers only check that the amended setup runs and that the stand-still
fix carries through. They are descriptive only: they are not results of the
study and count for nothing toward the acceptance criteria. Acceptance scoring
is reserved for eligible study finals (the registered seeds trained at the
registered budget).

- `rl/diag_stand.py` rerun on the amended code: Euler 23.29 rad/s, 100%
  saturated, |x| 5.259 m, 30.0 deg tilt, 3/5 fell (unchanged from above);
  implicitfast 1.41 rad/s, 0% saturated, |x| 0.002 m, 0.2 deg, 0/5 fell. The
  default environment now stands still as expected.
- PPO smoke, same size as the earlier one: seed 0, 4 envs, 20,480 timesteps,
  checkpoint every 8,192, default (implicitfast) integrator, same package
  versions. Training finished in 17 s of wall time; all 20 rollout rewards
  finite; mean per-step reward went from -1.057 (first update) to -0.566
  (last), range -1.057 to -0.566; mean episodic return of the last 100 training
  episodes -352.5, mean length 446 steps (stochastic policy).
- Evaluation with the registered protocol (20 episodes, seeds 1000-1019, 500
  steps, deterministic) on the `final` checkpoint: **20 of 20 episodes fell**,
  mean time upright 0.57 s (min 0.52 s), mean forward distance +0.104 m (min
  0.092, max 0.116; this is a lunge before the fall, not walking), mean
  lateral displacement 0.007 m, actuator saturated on 5.9% of steps (was
  100%), mean 2.41 feet in contact. These are descriptive statistics of a
  20k-step smoke policy; no criterion is scored against them.
- Observation, not investigated: the deterministic evaluation policy falls
  within about 0.5 s, while stochastic training episodes last about 446 steps on
  average. Time upright is shorter than in the Euler smoke run (5.66 s),
  where chatter and saturation were present. Whether this is only an
  under-trained mean action is not known from a 20k-step run.
- MP4 of episode seed 1000 rendered (29 frames, 8 KB), saved as
  `rl/outputs/confirm_eval.mp4`.
- Tests: `rl/test_env.py` (7 tests, including the new integrator-default test)
  pass.

### Training support added alongside the amendment

`rl/train_ppo.py train` gains `--resume`: it continues from the newest
`checkpoints/ckpt_*` in the output directory (weights, optimiser state,
observation normalisation, timestep count), keeping the registered
hyperparameters and checkpoint cadence; environment and random-number state
are not restored, so a resumed run is not bit-identical to an uninterrupted
one. It is used by `rl/colab_rl_gait.ipynb` so a disconnected Colab session can
continue. Locally checked: a run stopped at 12,288 steps resumed from
`ckpt_8192` to 20,480.

## Amendment 2 (2026-12-30): add a non-registered stochastic-sampling diagnostic

Recorded before any registered-budget run; no full (3,000,000-step) training run has
been started.

**Change.** The registered deterministic evaluation (20 episodes, seeds 1000-1019, 500
steps, deterministic actions) and the acceptance criteria are kept exactly as
registered. In addition, every study-1 result write-up will report a
stochastic-sampling evaluation of the same final checkpoints: same episode setup (seeds
1000-1019, 500 steps, same saved normalisation), actions sampled from the policy, 5
sampling seeds, the mean over the sampling seeds reported (per-seed values are in the
output file). It is reported as a clearly labelled **non-registered diagnostic**.

**Reason.** `docs/RL_EVAL_GAP.md` found, on a reduced-budget probe run, that the
deterministic evaluation of a checkpoint can fall within about a second while the same
checkpoint with sampled actions mostly stays up; the two measure different policies
(the sampled policy and its mean). Reporting both makes that gap visible rather than
leaving it unexplained.

**The diagnostic does not count toward acceptance.** Acceptance is decided only by the
registered deterministic evaluation and the registered criteria. A good or bad
diagnostic result neither passes nor fails a seed and cannot be used to replace or
reinterpret the registered result.

**Not changed.** Nothing else changes: the acceptance criteria, the reward, the
observation and action spaces, the hyperparameters, the training budget and seeds, the
integrator (Amendment 1) and the registered evaluation protocol stay exactly as
registered.

**Implementation.** `rl/train_ppo.py eval --stochastic --sampling-seeds 5` runs only the
diagnostic and writes `stochastic_eval.json` next to the registered outputs; it does not
write or modify `eval.json` or the MP4. The registered path (`eval` without
`--stochastic`) is unchanged and guarded by `rl/test_train_ppo.py`. `rl/colab_rl_gait.ipynb`
runs both.
