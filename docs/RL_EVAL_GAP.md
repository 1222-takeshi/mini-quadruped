# RL study 1: why the deterministic evaluation falls when training episodes last

**Observation and recommendation only, simulation only.** This note investigates the
mismatch recorded in [RL_STUDY1_LOCAL_PROBE.md](RL_STUDY1_LOCAL_PROBE.md): stochastic
training episodes reached about 415 steps on average, yet the deterministic evaluation
fell in all 20 episodes. It changes nothing in the preregistration, the criteria or the
evaluation protocol ([RL_GAIT_PREREGISTRATION.md](RL_GAIT_PREREGISTRATION.md)), and no
code in the registered evaluator was edited. It is one reduced-budget run (seed 0,
303,104 steps), so it is not a study result and says nothing about real servos.

## What was run

The checkpoints of the probe run were still present (`/tmp/probe/run`: ckpt_100000,
200000, 300000, final, each with its `_vecnorm.pkl`), so nothing was retrained. All
variants use the registered episode setup: seeds 1000-1019, 500 steps, same environment.
Scripts: `rl/eval_gap_probe.py` (variants), `rl/eval_gap_mech.py` (clipping check);
raw numbers: `rl/outputs/eval_gap.json`. Both scripts are separate from the registered
evaluator and reimplement its episode loop (reset seed, `norm.normalize_obs`,
`model.predict`). The deterministic final-checkpoint variant reproduces the registered
numbers exactly (0/20 completed, 0.91 s upright, 0.134 m forward), which confirms the loop
matches.

## Numbers

20 episodes each. "Steps" is the mean episode length (500 = completed); time upright
counts 10 s for a completed episode.

| Variant (final checkpoint unless stated) | fell | mean steps | mean time upright | mean forward |
|---|---|---|---|---|
| (1) deterministic, saved normalisation (registered) | 20/20 | 45.2 | 0.91 s | 0.134 m |
| (2) stochastic sampling, saved normalisation, mean of 5 sampling seeds | 5.8/20 (3 to 8) | 422.5 | 8.45 s | 1.42 m |
| (3a) deterministic, no normalisation (raw obs) | 18/20 | 99.8 | 2.00 s | 0.089 m |
| (3b) deterministic, normalisation statistics from the 100k checkpoint (mismatched) | 20/20 | 40.6 | 0.81 s | 0.140 m |
| (3c) deterministic, identity statistics, clip at 10 | 17/20 | 109.9 | 2.20 s | 0.100 m |
| (3d) stochastic, no normalisation | 19/20 | 227.6 | 4.55 s | 0.578 m |
| (4) deterministic, ckpt 100k | 20/20 | 21.4 | 0.43 s | 0.111 m |
| (4) deterministic, ckpt 200k | 20/20 | 29.2 | 0.58 s | 0.141 m |
| (4) deterministic, ckpt 300k | 20/20 | 62.5 | 1.25 s | 0.161 m |
| (4) deterministic, final (303,104 steps) | 20/20 | 45.2 | 0.91 s | 0.134 m |
| extra: sampling with action noise std x0.5 | 8/20 | 420.9 | 8.42 s | 1.23 m |
| extra: sampling with action noise std x0.25 | 19/20 | 169.8 | 3.40 s | 0.364 m |

Per-seed stochastic results (falls out of 20): 8, 4, 3, 6, 8; mean steps 391 to 456.
Only 20 episodes per variant and one sampling seed for the extras, so differences of a
few steps or one or two falls are not meaningful.

## Which factor accounts for the gap

**Stochastic sampling is the factor.** Sampling alone, with everything else identical and
the saved normalisation, takes the final checkpoint from 20/20 falls at 45 steps to
about 6/20 falls at 422 steps. That also matches the 415-step training figure, so the
training log and the evaluation are consistent with each other: they measure two
different policies, the sampled policy and its mean.

**Normalisation is not the cause.**
- The evaluator loads the matching `_vecnorm.pkl` with `VecNormalize.load`, sets
  `training = False`, and calls `normalize_obs`. Training used `norm_obs=True`,
  `clip_obs=10`, `norm_reward=False`. The loaded statistics have the same clip (10) and
  epsilon (1e-8) and an observation count of 303,120 (the 303,104 training steps plus the
  16 initial resets), i.e. the final training statistics. The two paths agree; no
  evaluator defect was found.
- Disabling or mismatching normalisation (3a-3c) does not rescue the deterministic
  policy: at most 2 or 3 of 20 episodes complete, mean time upright 2 s. It does change
  behaviour somewhat, so the policy depends on the correct statistics, and (3d) shows
  the sampled policy degrades sharply without them (19/20 falls). That is evidence that
  normalisation is applied correctly in evaluation, not a competing explanation.

**The noise is not just a small perturbation of a working mean policy.** The learned
action standard deviation is large (mean 0.78 on actions bounded to [-1, 1], from 0.91
at 100k) and the policy leans on it: halving the noise already keeps most of the
survival (8/20 falls), quartering it loses it (19/20), and zero noise loses it
completely. The mean action is beyond +-1 on 28% of sampled steps, so clipping of the
sampled action is a candidate mechanism. `rl/eval_gap_mech.py` tests it: replacing the
deterministic action by the expected clipped sampled action, E[clip(mean + noise)], lifts
the mean episode length from 45 to 100 steps, with 20/20 falls. So clipping accounts for a
small part at most; most of the gap remains unexplained by it. I do not know the
remaining mechanism (for example the policy using the noise as dithering, or state
distributions the mean policy never visited). That would need more experiments, which
were not run.

**Trend over checkpoints.** Deterministic evaluation is poor and only weakly improving:
0.43 s, 0.58 s, 1.25 s (300k), 0.91 s (final) with no completed episode at any
checkpoint, while sampled training episodes grew from 155 to 316 to 415 steps. The 300k
and final checkpoints are at nearly the same step count, so their difference
(1.25 vs 0.91 s) is within the variation between nearby checkpoints. Forward distance by
the deterministic policy stays in 0.11-0.16 m, i.e. a lunge before falling at every
checkpoint, which agrees with the 20k smoke check reported in the preregistration.

## What it means for the registered protocol

Stated as observation, not a change:
- The registered evaluation (deterministic) measures the mean-action policy. In this run
  it is a very different, much worse controller than the one that produced the training
  reward, so the registered criteria 2 and 3 would fail for this checkpoint even though
  the training curve looks healthy. The protocol is working as written; the gap is a
  property of this policy, not of the loader.
- This probe was at 10% of the budget with the reward still rising and the action std
  still falling (0.91, 0.84, 0.78). A policy that reaches the registered budget may close
  the gap as the std shrinks, or may not; this run cannot say.
- The training-curve episode length should not be read as a prediction of the registered
  deterministic result.

## Recommendation (not applied)

1. Keep the registered deterministic protocol and criteria unchanged for study 1.
2. Report a stochastic-sampling evaluation alongside it, labelled as an additional,
   non-registered diagnostic, in any result write-up, so a reader can see the gap in the
   same numbers used here. Under the preregistration's own rules this would need to be
   recorded as a deviation or an amendment decided by the study owner before the study
   runs; I have not made that decision or edited any registered document.
3. If a deterministic-evaluation fix is ever wanted (for example a lower action noise
   floor, or training with a deterministic-evaluation callback), that is a change to the
   study design and belongs in an explicit, dated amendment decided before the registered
   run, not after seeing its result.
4. Code defect in the evaluator: none found, so no fix is proposed.

## Caveats

One training seed, one reduced budget, 20 episodes per variant, 5 sampling seeds for the
main stochastic row and one for the extras. Checkpoints live in `/tmp/probe` and are not
committed. Simulation only; actuator parameters are the assumed ones in the MJCF.
