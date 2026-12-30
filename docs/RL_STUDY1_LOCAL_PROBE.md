# RL gait study 1: reduced-budget local probe

**This is a reduced-budget probe, run inside the simulation only. It is not the
result of study 1.** It was not run under the registered budget, uses one
training seed, and counts for nothing toward the preregistered acceptance
(2 of 3 seeds, 3,000,000 steps each). It says nothing about real servos or the
robot. The preregistration, criteria and environment are unchanged
([RL_GAIT_PREREGISTRATION.md](RL_GAIT_PREREGISTRATION.md), including Amendment 1,
implicitfast integrator).

## Settings and differences from the registered budget

| Item | Registered | This probe |
|---|---|---|
| integrator | implicitfast (Amendment 1) | same (environment default) |
| training seeds | 0, 1, 2 | **0 only** |
| parallel envs | 16 | 16 (same) |
| total timesteps | 3,000,000 | **300,000** requested (10% of budget); 303,104 actually done, because training stops at the end of the 4,096-sample PPO update that crosses the limit |
| checkpoints | every 100,000, plus final | same (ckpt_100000, 200000, 300000, final) |
| PPO hyperparameters, reward, spaces | as registered | as registered |
| evaluation | final checkpoint, 20 episodes, seeds 1000-1019, 500 steps, deterministic, saved normalisation | same |

Environment: Python 3.12.3, mujoco 4.2.0, gymnasium 1.4.0, stable-baselines3
2.9.2, torch 2.16.0 (CPU), numpy 2.6.0, imageio 2.39.0, in a local virtual environment
created from `rl/requirements.txt`. `PY` below is that environment's Python
interpreter. Commands:

```
$PY rl/train_ppo.py train --out OUT/run --seed 0 --n-envs 16 \
    --total-timesteps 300000 --checkpoint-freq 100000
$PY rl/train_ppo.py eval --checkpoint OUT/run/final.zip --out OUT/eval
```

## Training

Wall time 177 s of training (3 min 3 s including start-up), 74 PPO updates,
about 1,700 timesteps/s on 16 CPU workers. All rollout rewards finite.

Reward progression (mean per-step reward over each 4,096-sample rollout; mean
episodic return and length from the SB3 monitor over the last 100 training
episodes, stochastic policy):

| timesteps | mean step reward | mean episodic return | mean episode length |
|---|---|---|---|
| 4,096 | -1.123 | -138.8 | 102 |
| ~100,000 | 0.216 | 21.7 | 155 |
| ~200,000 | 0.244 | 69.4 | 316 |
| 303,104 (final) | 0.314 | 140.4 | 415 |

Mean step reward ranged from -1.123 (first update) to a peak of 0.517; the
mean over the last five updates was 0.376. It rose steadily and had not
plateaued when the budget ended; episodic return was still rising.

## Evaluation (registered protocol, final checkpoint)

20 episodes, seeds 1000-1019, 500 steps, deterministic policy.

| Registered criterion | Measured | Result |
|---|---|---|
| 1. Finite | no non-finite observation, reward or state | **pass** |
| 2. Upright: at least 18/20 episodes complete 500 steps, and mean time upright at least 9.0 s | **0/20** completed (20 of 20 fell); mean time upright **0.905 s** (min 0.44 s, max 3.54 s) | **fail** |
| 3. Forward: mean at least 0.15 m, and at least 18/20 episodes at least 0.05 m | mean **0.134 m** (min 0.085, max 0.244); 20/20 at least 0.05 m | **fail** (mean below 0.15 m; the 18/20 part is met) |
| 4. Heading: mean lateral displacement at most 0.5 times mean forward distance | mean lateral 0.043 m vs 0.5 x 0.134 = 0.067 m | **pass** |

Seed 0 at this budget therefore **does not pass** (criteria 2 and 3 fail).
Not evaluated against criteria, reported only: actuators saturated on 37.9% of
steps; mean 2.30 feet in contact.

The forward distance is covered before falling within about a second, so it is
a lunge, not walking. Per-episode numbers: `eval.json` from the run (not
committed); the MP4 of episode seed 1000 is `rl/outputs/probe_eval.mp4` (40
frames, 0.8 s, ends at the fall).

## Observation, not investigated

Training reward and the length of stochastic training episodes (415 steps on
average at the end) improved clearly, yet the deterministic evaluation policy
falls within about a second in all 20 episodes. The same mismatch was seen in
the 20k-step smoke check in the preregistration. It was not investigated here,
and I do not know from this run whether it comes from the deterministic
(mean-action) policy being worse than the sampled one, from the policy relying
on action noise to stay up, or from something else. No change was made in
response, per the registration.

## Standing caveat

A single reduced-budget run (10% of the registered steps, 1 of 3 seeds) in the
simulation, with assumed unmeasured actuator parameters. A fail here does not
predict the outcome of the registered 3,000,000-step study (the reward was
still rising), and a pass would not have been the study result either. Nothing
here concerns real servo gait quality or hardware.
