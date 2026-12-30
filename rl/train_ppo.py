#!/usr/bin/env python3
"""Train / evaluate PPO on the mini-quadruped MuJoCo environment (simulation only).

Registered setup: docs/RL_GAIT_PREREGISTRATION.md. From the repository root:

    rl/.venv/bin/python rl/train_ppo.py train --out runs/seed0 --seed 0
    rl/.venv/bin/python rl/train_ppo.py eval --checkpoint runs/seed0/final.zip \
        --out runs/seed0/eval
    rl/.venv/bin/python rl/train_ppo.py eval --checkpoint runs/seed0/final.zip \
        --out runs/seed0/eval --stochastic --sampling-seeds 5   # diagnostic only

Video rendering needs an OpenGL backend; on a headless machine use MUJOCO_GL=egl.
Results describe the simulation only, not real servos.
"""

import argparse
import csv
import hashlib
import json
import os
import re
from pathlib import Path
import sys
import tempfile
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
os.environ.setdefault("MUJOCO_GL", "egl")  # headless; must precede the mujoco import

import numpy as np  # noqa: E402

from rl.completion import (ELIGIBILITY_RECORD as COMPLETION_FILE, discard_staged,
                           identity_problems, pair_identity, read_pair_meta, restore_artifacts,
                           seed_complete, sha256_file, stage_artifacts, write_pair_meta,
                           write_record)  # noqa: E402
from rl.quadruped_env import CONTROL_DT, QuadrupedEnv  # noqa: E402

# Registered hyperparameters (docs/RL_GAIT_PREREGISTRATION.md).
PPO_KWARGS = dict(n_steps=256, batch_size=512, n_epochs=10, learning_rate=3e-4,
                  gamma=0.99, gae_lambda=0.95, clip_range=0.2, ent_coef=0.0,
                  vf_coef=0.5, max_grad_norm=0.5)
REGISTERED = dict(total_timesteps=3_000_000, n_envs=16, checkpoint_freq=100_000,
                  eval_episodes=20, eval_seed0=1000)


REGISTERED_SEEDS = (0, 1, 2)


def write_completion(out, seed, n_envs, target, done, max_wall_seconds, optimised):
    """Record of a finished training run and the identity of its final checkpoint.

    done: env steps collected (includes a rollout discarded by a wall-clock stop).
    optimised: timesteps covered by the last completed optimisation update; only this
    counts toward target_reached, so a discarded rollout never completes a run."""
    out = Path(out)
    zsha, nsha = sha256_file(out / "final.zip"), sha256_file(out / "final_vecnorm.pkl")
    rec = dict(seed=seed, n_envs=n_envs, target_timesteps=target,
               pair_id=pair_identity(zsha, nsha, seed, n_envs),
               timesteps_done=done, target_reached=bool(optimised >= target and done >= target),
               timesteps_optimised=optimised,
               max_wall_seconds=max_wall_seconds,
               final_checkpoint="final.zip", final_sha256=zsha,
               final_vecnorm="final_vecnorm.pkl",
               final_vecnorm_sha256=nsha)
    (out / COMPLETION_FILE).write_text(json.dumps(rec, indent=2) + "\n")
    return rec


def eligibility(model_path, hashes=None):
    """(eligible, reasons): is this the final checkpoint of a completed registered run?

    The preregistration scores only the final checkpoint of a training seed; smoke,
    wall-clock-limited and intermediate checkpoints are not scored.
    hashes: (checkpoint sha256, normaliser sha256) of the pair that was actually loaded; the
    decision is made for exactly those artifacts, not for whatever is at the path now.
    """
    model_path = Path(model_path)
    seeds = REGISTERED_SEEDS
    m = re.fullmatch(r"seed(\d+)", model_path.parent.name)
    if m:  # a seed<N> folder must hold seed N's run (e.g. not seed 0's set copied under seed1)
        seeds = tuple(s for s in REGISTERED_SEEDS if s == int(m.group(1)))
    why = identity_problems(model_path, seeds, REGISTERED["n_envs"],
                            REGISTERED["total_timesteps"], hashes)
    return not why, why


def make_env(seed):
    def thunk():
        env = QuadrupedEnv()
        env.reset(seed=seed)
        return env
    return thunk


def checkpoint_candidates(ckpt_dir, below=None):
    """ckpt_<timesteps>.zip files that have a normalisation file, newest first.

    below: only consider checkpoints with fewer timesteps than this."""
    found = []
    for z in Path(ckpt_dir).glob("ckpt_*.zip"):
        n = z.stem.split("_")[1]
        if n.isdigit() and (below is None or int(n) < below) and z.with_name(z.stem + "_vecnorm.pkl").exists():
            found.append((int(n), z))
    return [z for _, z in sorted(found, reverse=True)]


def latest_checkpoint(ckpt_dir, below=None):
    """Newest ckpt_<timesteps>.zip that has its normalisation file, or None."""
    c = checkpoint_candidates(ckpt_dir, below)
    return c[0] if c else None


class ResumeError(RuntimeError):
    """Resume cannot proceed safely (seed provenance mismatch or no loadable pair)."""


def train(args):
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import BaseCallback
    from stable_baselines3.common.vec_env import (DummyVecEnv, SubprocVecEnv,
                                                  VecMonitor, VecNormalize)

    out = Path(args.out)
    (out / "checkpoints").mkdir(parents=True, exist_ok=True)
    vec_cls = DummyVecEnv if args.n_envs == 1 else SubprocVecEnv
    venv = vec_cls([make_env(args.seed * 100 + i) for i in range(args.n_envs)])
    venv = VecNormalize(VecMonitor(venv), norm_obs=True, norm_reward=False, clip_obs=10.0)
    kwargs = dict(PPO_KWARGS)
    kwargs["policy_kwargs"] = dict(net_arch=dict(pi=[64, 64], vf=[64, 64]),
                                   activation_fn=torch.nn.Tanh)
    resumed = None
    if args.resume:
        if seed_complete(out, args.total_timesteps, args.seed, args.n_envs):
            print(f"{out} already complete (final artifacts and complete.json); nothing to do")
            venv.close()
            return
        # A checkpoint pair is saved before that rollout's optimiser update, so one at or
        # above the target is never used as the final model: resume from the newest one
        # below the target and train to the target through the normal path.
        candidates = checkpoint_candidates(out / "checkpoints", below=args.total_timesteps)
        skipped = []
        overshoot = []  # verified, same-configuration pairs already at/over the target
        rollout = args.n_envs * PPO_KWARGS["n_steps"]
        for cand in candidates:
            norm_file = cand.with_name(cand.stem + "_vecnorm.pkl")
            name_steps = int(cand.stem.split("_")[1])
            meta, why = read_pair_meta(cand, norm_file)
            if meta is None:  # unpublished, mixed or altered pair: never trust its parts
                skipped.append(f"{cand.name}: " + "; ".join(why))
                print(f"WARNING: unusable checkpoint pair {cand.name} ({why[0]}); "
                      "trying an older one", flush=True)
                continue
            if meta["seed"] != args.seed or meta["n_envs"] != args.n_envs:
                venv.close()
                raise ResumeError(
                    f"run configuration mismatch (seed provenance): {cand} was published by seed {meta['seed']}, "
                    f"n_envs {meta['n_envs']} but this run is seed {args.seed}, n_envs "
                    f"{args.n_envs}. Resume with the original --seed/--n-envs, or point --out "
                    f"at a different directory.")
            try:
                # Weights, optimiser state, normalisation statistics and timestep count.
                # Env and RNG state are not restored.
                cand_venv = VecNormalize.load(str(norm_file), venv.venv)
                cand_model = PPO.load(cand, env=cand_venv, device="cpu")
            except Exception as exc:  # truncated/corrupt pickle or zip: try the next pair
                skipped.append(f"{cand.name}: {type(exc).__name__}: {exc}")
                print(f"WARNING: unusable checkpoint pair {cand.name} ({type(exc).__name__}); "
                      "trying an older one", flush=True)
                continue
            if cand_model.seed != args.seed:
                venv.close()
                raise ResumeError(
                    f"seed provenance mismatch: {cand} was trained with seed {cand_model.seed!r} "
                    f"but --seed {args.seed} was requested. Refusing to resume or publish finals "
                    f"for seed {args.seed} from another seed's weights. Use the matching --seed, "
                    f"or point --out at a different directory.")
            got = int(cand_model.num_timesteps)
            # The collected step count must agree with the filename cadence (the pair is saved
            # at the end of the first rollout reaching the cadence step), with the publication
            # record, and still leave something to train.
            span = max(meta["checkpoint_freq"], rollout)
            consistent = (got == meta["timesteps"] and name_steps <= got < name_steps + span
                          and got % rollout == 0)
            if consistent and got >= args.total_timesteps:
                # Not corrupt: the first rollout past the cadence step overshot the target.
                # Never the final model (saved before its update), so not resumable either.
                overshoot.append(cand.name)
                skipped.append(f"{cand.name}: verified but holds {got} >= target "
                               f"{args.total_timesteps} timesteps")
                print(f"WARNING: checkpoint {cand.name} holds {got} timesteps, at or over "
                      "the target; not resumable, trying an older one", flush=True)
                continue
            if not (consistent and got < args.total_timesteps):
                skipped.append(f"{cand.name}: loaded {got} timesteps, record says "
                               f"{meta['timesteps']}, target {args.total_timesteps}")
                print(f"WARNING: checkpoint {cand.name} holds {got} timesteps, inconsistent "
                      "with its name or the target; trying an older one", flush=True)
                continue
            venv, model, resumed = cand_venv, cand_model, cand
            venv.training = True
            break
        if resumed is None and candidates and len(overshoot) == len(skipped):
            # Only verified at-target/overshoot pairs: nothing corrupt to protect, so train
            # this seed from scratch (the new run rewrites those checkpoints) and publish.
            print(f"only verified checkpoints at or over the target ({', '.join(overshoot)}); "
                  "restarting from scratch", flush=True)
        elif resumed is None and candidates:
            venv.close()
            raise ResumeError(
                f"no usable checkpoint/normalizer pair in {out / 'checkpoints'}; tried:\n  "
                + "\n  ".join(skipped)
                + f"\nRecovery: delete the files listed above (or the whole "
                  f"{out / 'checkpoints'} directory to restart seed {args.seed} from scratch) "
                  "and rerun with --resume.")
    if resumed is not None:
        print(f"resuming from {resumed} at {model.num_timesteps} timesteps", flush=True)
    else:
        model = PPO("MlpPolicy", venv, seed=args.seed, device="cpu", verbose=0, **kwargs)
    done0 = int(model.num_timesteps)
    remaining = args.total_timesteps - done0
    if remaining <= 0 and resumed is not None:
        venv.close()
        raise ResumeError(f"{resumed} holds {done0} >= {args.total_timesteps} timesteps; "
                          "refusing to exit without publishing finals")
    if remaining <= 0:
        print(f"already at {done0} >= {args.total_timesteps} timesteps; nothing to train")
        venv.close()
        return

    start = time.time()
    # Timesteps covered by the last completed optimisation update. A wall-clock stop
    # abandons the rollout being collected before its update, so its steps never count.
    optimised = [done0]
    stopped = [False]
    staged = [None]
    next_ckpt = [(done0 // args.checkpoint_freq + 1) * args.checkpoint_freq]

    class Log(BaseCallback):
        def __init__(self):
            super().__init__()
            self.f = open(out / "progress.csv", "a" if resumed else "w", newline="")
            self.w = csv.writer(self.f)
            if not resumed:
                self.w.writerow(["timesteps", "wall_s", "mean_step_reward", "ep_rew_mean",
                                 "ep_len_mean", "finite"])

        def _on_step(self):
            if args.max_wall_seconds and time.time() - start > args.max_wall_seconds:
                print("wall-clock limit reached; stopping", flush=True)
                stopped[0] = True
                return False
            return True

        def _on_training_start(self):
            # learn() setup (env reset, logger, buffers) has succeeded: only now replace the
            # previous publication. It is restored if the run then fails before republishing.
            staged[0] = stage_artifacts(out)

        def _on_rollout_start(self):
            optimised[0] = int(self.num_timesteps)  # the previous rollout's update finished

        def _on_rollout_end(self):
            rew = self.model.rollout_buffer.rewards
            buf = self.model.ep_info_buffer
            er = float(np.mean([e["r"] for e in buf])) if buf else float("nan")
            el = float(np.mean([e["l"] for e in buf])) if buf else float("nan")
            self.w.writerow([self.num_timesteps, f"{time.time() - start:.1f}",
                             f"{float(rew.mean()):.6f}", f"{er:.4f}", f"{el:.1f}",
                             bool(np.isfinite(rew).all())])
            self.f.flush()
            while self.num_timesteps >= next_ckpt[0]:
                save(f"ckpt_{next_ckpt[0]}")
                next_ckpt[0] += args.checkpoint_freq

        def _on_training_end(self):
            if not stopped[0]:
                optimised[0] = int(self.num_timesteps)  # last update ran to completion
            self.f.close()

    def save(name):
        model.save(out / "checkpoints" / name)
        venv.save(str(out / "checkpoints" / f"{name}_vecnorm.pkl"))
        # Last: binds this zip, this normaliser and the run configuration to one publication.
        write_pair_meta(out / "checkpoints" / f"{name}.zip",
                        out / "checkpoints" / f"{name}_vecnorm.pkl", args.seed, args.n_envs,
                        model.num_timesteps, args.checkpoint_freq)

    callback = Log()  # logger initialised: nothing below can fail before training starts
    try:
        model.learn(total_timesteps=remaining, callback=callback,
                    reset_num_timesteps=False)
        model.save(out / "final")
        venv.save(str(out / "final_vecnorm.pkl"))
        (out / "train_config.json").write_text(json.dumps(
            dict(seed=args.seed, n_envs=args.n_envs, total_timesteps=args.total_timesteps,
                 timesteps_done=int(model.num_timesteps), checkpoint_freq=args.checkpoint_freq,
                 max_wall_seconds=args.max_wall_seconds,
                 registered_total_timesteps=REGISTERED["total_timesteps"],
                 ppo=dict(PPO_KWARGS, policy_kwargs="pi/vf [64,64] tanh")), indent=2) + "\n")
        rec = write_completion(out, args.seed, args.n_envs, args.total_timesteps,
                               int(model.num_timesteps), args.max_wall_seconds, optimised[0])
        if optimised[0] >= args.total_timesteps:
            write_record(out, model.num_timesteps, args.total_timesteps, rec["pair_id"])  # last
        else:
            print("target budget not reached: no completion record written")
    except BaseException:
        restore_artifacts(out, staged[0])  # a failed run never destroys a completed seed
        raise
    discard_staged(staged[0])
    print(f"saved {out / 'final.zip'} after {model.num_timesteps} timesteps")
    venv.close()


def acceptance(episodes):
    """Registered acceptance criteria (docs/RL_GAIT_PREREGISTRATION.md), one seed."""
    dist = np.array([e["forward_distance_m"] for e in episodes])
    lat = np.array([e["lateral_displacement_m"] for e in episodes])
    up = np.array([e["time_upright_s"] for e in episodes])
    clean = np.array([not e["fell"] for e in episodes])
    c = {
        "1_finite": all(e["finite"] for e in episodes),
        "2_upright": bool(clean.sum() >= 18 and up.mean() >= 9.0),
        "3_forward": bool(dist.mean() >= 0.15 and (dist >= 0.05).sum() >= 18),
        "4_heading": bool(lat.mean() <= 0.5 * dist.mean()),
    }
    c["pass"] = all(c.values())
    return c


def evaluate_stochastic(args):
    """Non-registered diagnostic (Amendment 2): sample actions from the policy.

    Same episode setup as the registered evaluation (seeds seed0.., 500 steps, saved
    normalisation); only the action choice differs. Repeated for several sampling
    seeds. Writes OUT/stochastic_eval.json only; never touches eval.json or videos.
    Does not count toward acceptance.
    """
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

    ckpt = Path(args.checkpoint)
    model_path = ckpt if ckpt.suffix == ".zip" else ckpt.with_suffix(".zip")
    norm_path = model_path.parent / (model_path.stem + "_vecnorm.pkl")
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    model = PPO.load(model_path, device="cpu")
    norm = VecNormalize.load(str(norm_path), DummyVecEnv([QuadrupedEnv]))
    norm.training = False

    env = QuadrupedEnv(episode_steps=args.steps)
    per_seed = []
    for sample_seed in range(args.sampling_seeds):
        torch.manual_seed(sample_seed)
        eps = []
        for k in range(args.episodes):
            obs, info = env.reset(seed=args.seed0 + k)
            x0 = info["x"]
            n, fell = 0, False
            while True:
                action, _ = model.predict(norm.normalize_obs(obs[None, :]),
                                          deterministic=False)
                obs, r, term, trunc, info = env.step(action[0])
                n += 1
                fell = fell or bool(term)
                if term or trunc:
                    break
            eps.append(dict(steps=n, fell=fell, forward_distance_m=info["x"] - x0,
                            time_upright_s=n * CONTROL_DT if fell
                            else args.steps * CONTROL_DT))
        per_seed.append(dict(
            sampling_seed=sample_seed, n_fell=sum(e["fell"] for e in eps),
            mean_steps=float(np.mean([e["steps"] for e in eps])),
            time_upright_s_mean=float(np.mean([e["time_upright_s"] for e in eps])),
            forward_distance_m_mean=float(np.mean([e["forward_distance_m"] for e in eps]))))
    env.close()

    keys = ["n_fell", "mean_steps", "time_upright_s_mean", "forward_distance_m_mean"]
    result = dict(
        label="NON-REGISTERED DIAGNOSTIC (Amendment 2): stochastic sampling; does not "
              "count toward acceptance",
        checkpoint=str(model_path), episodes_per_sampling_seed=args.episodes,
        episode_seeds=[args.seed0, args.seed0 + args.episodes - 1],
        episode_steps=args.steps, sampling_seeds=list(range(args.sampling_seeds)),
        mean_over_sampling_seeds={k: float(np.mean([s[k] for s in per_seed])) for k in keys},
        per_sampling_seed=per_seed,
        note="simulation only; says nothing about real servo gait quality")
    (out / "stochastic_eval.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


def evaluate(args):
    if args.stochastic:
        return evaluate_stochastic(args)
    import imageio.v2 as imageio
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

    ckpt = Path(args.checkpoint)
    model_path = ckpt if ckpt.suffix == ".zip" else ckpt.with_suffix(".zip")
    norm_path = model_path.parent / (model_path.stem + "_vecnorm.pkl")
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    # Read each artifact's bytes exactly once. The hashes are computed from, and the model and
    # normaliser are loaded from, that one snapshot, so a swap of the files at the original
    # paths during loading cannot make the evaluated pair differ from the hashed pair.
    model_bytes = model_path.read_bytes()
    norm_bytes = norm_path.read_bytes()
    artifacts = dict(checkpoint_sha256=hashlib.sha256(model_bytes).hexdigest(),
                     vecnorm_sha256=hashlib.sha256(norm_bytes).hexdigest())
    with tempfile.TemporaryDirectory() as snap:
        snap_model = Path(snap) / model_path.name
        snap_norm = Path(snap) / norm_path.name
        snap_model.write_bytes(model_bytes)
        snap_norm.write_bytes(norm_bytes)
        model = PPO.load(snap_model, device="cpu")
        norm = VecNormalize.load(str(snap_norm), DummyVecEnv([QuadrupedEnv]))
    norm.training = False

    registered = (args.episodes == REGISTERED["eval_episodes"]
                  and args.seed0 == REGISTERED["eval_seed0"] and args.steps == 500)
    env = QuadrupedEnv(episode_steps=args.steps)
    episodes = []
    frames = []
    for k in range(args.episodes):
        seed = args.seed0 + k
        obs, info = env.reset(seed=seed)
        x0, y0 = info["x"], info["y"]
        n, fell, finite, sat, feet = 0, False, True, 0, 0
        record = (k == 0 and not args.no_video)
        if record:
            frames.append(env.render())
        while True:
            action, _ = model.predict(norm.normalize_obs(obs[None, :]), deterministic=True)
            obs, r, term, trunc, info = env.step(action[0])
            n += 1
            finite &= info["finite"]
            sat += info["saturated"]
            feet += info["n_feet"]
            if record:
                frames.append(env.render())
            if term:
                fell = True
            if term or trunc:
                break
        episodes.append(dict(
            seed=seed, steps=n, fell=bool(fell), finite=bool(finite),
            forward_distance_m=info["x"] - x0,
            lateral_displacement_m=abs(info["y"] - y0),
            time_upright_s=n * CONTROL_DT if fell else args.steps * CONTROL_DT,
            frac_steps_saturated=sat / n, mean_feet_in_contact=feet / n))
    env.close()

    eligible, reasons = eligibility(
        model_path, (artifacts["checkpoint_sha256"], artifacts["vecnorm_sha256"]))
    dist = [e["forward_distance_m"] for e in episodes]
    up = [e["time_upright_s"] for e in episodes]
    summary = dict(
        checkpoint=str(model_path), normalizer=str(norm_path), artifacts=artifacts,
        registered_protocol=registered, episodes=len(episodes),
        seeds=[args.seed0, args.seed0 + args.episodes - 1], episode_steps=args.steps,
        n_fell=sum(e["fell"] for e in episodes),
        forward_distance_m=dict(mean=float(np.mean(dist)), min=float(np.min(dist)),
                                max=float(np.max(dist))),
        time_upright_s=dict(mean=float(np.mean(up)), min=float(np.min(up))),
        lateral_displacement_m_mean=float(np.mean([e["lateral_displacement_m"] for e in episodes])),
        frac_steps_saturated_mean=float(np.mean([e["frac_steps_saturated"] for e in episodes])),
        mean_feet_in_contact=float(np.mean([e["mean_feet_in_contact"] for e in episodes])),
        scoring_eligible=bool(eligible),
        eligibility_reasons=reasons,
        acceptance_if_registered=(acceptance(episodes) if registered and eligible
                                  else None),
        acceptance_note=None if registered and eligible else (
            "NOT ELIGIBLE FOR ACCEPTANCE SCORING: " + ("; ".join(reasons) if not eligible
            else "non-registered evaluation protocol") + ". Metrics are descriptive only."),
        note="simulation only; says nothing about real servo gait quality")
    (out / "eval.json").write_text(json.dumps(dict(summary=summary, episodes=episodes),
                                               indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    if frames:
        video = out / f"episode_seed{args.seed0}.mp4"
        imageio.mimsave(video, frames, fps=int(round(1 / CONTROL_DT)), macro_block_size=1)
        print(f"wrote {video} ({len(frames)} frames)")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    t = sub.add_parser("train")
    t.add_argument("--out", required=True)
    t.add_argument("--seed", type=int, default=0)
    t.add_argument("--n-envs", type=int, default=REGISTERED["n_envs"])
    t.add_argument("--total-timesteps", type=int, default=REGISTERED["total_timesteps"])
    t.add_argument("--checkpoint-freq", type=int, default=REGISTERED["checkpoint_freq"])
    t.add_argument("--max-wall-seconds", type=float, default=0.0)
    t.add_argument("--resume", action="store_true",
                   help="continue from the newest checkpoint in OUT/checkpoints, if any")
    e = sub.add_parser("eval")
    e.add_argument("--checkpoint", required=True)
    e.add_argument("--out", required=True)
    e.add_argument("--episodes", type=int, default=REGISTERED["eval_episodes"])
    e.add_argument("--seed0", type=int, default=REGISTERED["eval_seed0"])
    e.add_argument("--steps", type=int, default=500)
    e.add_argument("--no-video", action="store_true")
    e.add_argument("--stochastic", action="store_true",
                   help="run only the non-registered stochastic-sampling diagnostic and "
                        "write OUT/stochastic_eval.json (registered eval outputs untouched)")
    e.add_argument("--sampling-seeds", type=int, default=5)
    args = p.parse_args(argv)
    train(args) if args.cmd == "train" else evaluate(args)


if __name__ == "__main__":
    main()
