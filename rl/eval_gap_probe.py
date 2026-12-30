#!/usr/bin/env python3
"""Diagnostic for docs/RL_EVAL_GAP.md: evaluation variants on one run's checkpoints.

Does not touch the registered evaluator (rl/train_ppo.py eval). Same episode setup:
seeds 1000-1019, 500 steps. Simulation only.
"""
import argparse, json, os, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np
import torch
from rl.quadruped_env import CONTROL_DT, QuadrupedEnv


def run(model, norm_fn, deterministic, steps=500, seed0=1000, episodes=20, sample_seed=0):
    torch.manual_seed(sample_seed)
    env = QuadrupedEnv(episode_steps=steps)
    eps = []
    for k in range(episodes):
        obs, info = env.reset(seed=seed0 + k)
        x0, y0, n, fell = info["x"], info["y"], 0, False
        while True:
            a, _ = model.predict(norm_fn(obs[None, :]), deterministic=deterministic)
            obs, r, term, trunc, info = env.step(a[0])
            n += 1
            fell |= bool(term)
            if term or trunc:
                break
        eps.append(dict(steps=n, fell=fell, fwd=info["x"] - x0, lat=abs(info["y"] - y0)))
    env.close()
    st = np.array([e["steps"] for e in eps])
    return dict(n_fell=int(sum(e["fell"] for e in eps)), mean_steps=float(st.mean()),
                min_steps=int(st.min()), max_steps=int(st.max()),
                mean_time_upright_s=float(np.mean([e["steps"] * CONTROL_DT if e["fell"]
                                                   else steps * CONTROL_DT for e in eps])),
                mean_fwd_m=float(np.mean([e["fwd"] for e in eps])),
                mean_lat_m=float(np.mean([e["lat"] for e in eps])))


def main():
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    p = argparse.ArgumentParser()
    p.add_argument("--run", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--stoch-seeds", type=int, default=5)
    a = p.parse_args()
    run_dir = Path(a.run)
    ck = {"100k": run_dir / "checkpoints/ckpt_100000", "200k": run_dir / "checkpoints/ckpt_200000",
          "300k": run_dir / "checkpoints/ckpt_300000", "final": run_dir / "final"}

    def load(name):
        base = ck[name]
        m = PPO.load(base.with_suffix(".zip"), device="cpu")
        n = VecNormalize.load(str(base.parent / (base.name + "_vecnorm.pkl")),
                              DummyVecEnv([QuadrupedEnv]))
        n.training = False
        return m, n

    res, info = {}, {}
    for name in ck:
        m, n = load(name)
        info[name] = dict(obs_rms_count=float(n.obs_rms.count),
                          mean_log_std=float(m.policy.log_std.detach().mean()),
                          mean_std=float(m.policy.log_std.detach().exp().mean()),
                          clip_obs=float(n.clip_obs), epsilon=float(n.epsilon),
                          norm_obs=bool(n.norm_obs), training=bool(n.training))
        res[f"{name}/deterministic"] = run(m, n.normalize_obs, True)
    m, n = load("final")
    res["final/stochastic(mean of seeds)"] = None
    sto = [run(m, n.normalize_obs, False, sample_seed=s) for s in range(a.stoch_seeds)]
    res["final/stochastic(mean of seeds)"] = dict(
        per_seed=sto, **{k: float(np.mean([s[k] for s in sto])) for k in sto[0]})
    res["final/det_raw_obs(no normalisation)"] = run(m, lambda o: o, True)
    res["final/stochastic_raw_obs"] = run(m, lambda o: o, False)
    m1, n1 = load("100k")
    res["final/det_norm_stats_from_100k"] = run(m, n1.normalize_obs, True)
    # fresh (identity) statistics: mean 0, var 1 -> same as raw but clipped at 10
    res["final/det_identity_stats_clip10"] = run(m, lambda o: np.clip(o, -10, 10), True)
    # sampled policy but with std scaled down: how much noise is the policy leaning on
    for scale in (0.25, 0.5):
        orig = m.policy.log_std.data.clone()
        m.policy.log_std.data += float(np.log(scale))
        res[f"final/stochastic_std_x{scale}"] = run(m, n.normalize_obs, False)
        m.policy.log_std.data = orig
    Path(a.out).write_text(json.dumps(dict(info=info, results=res), indent=2) + "\n")
    for k, v in res.items():
        print(f"{k:42s} fell {v['n_fell']:4.1f}/20  steps {v['mean_steps']:6.1f} "
              f"[{v['min_steps']},{v['max_steps']}]  up {v['mean_time_upright_s']:.2f}s "
              f"fwd {v['mean_fwd_m']:.3f} lat {v['mean_lat_m']:.3f}")
    print(json.dumps(info, indent=1))


if __name__ == "__main__":
    main()
