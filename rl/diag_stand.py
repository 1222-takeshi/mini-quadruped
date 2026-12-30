#!/usr/bin/env python3
"""Diagnostic (not part of the registered study): zero-action stand under different
integrators (implicitfast is the registered one since the 2026-12-30 amendment). Prints joint-velocity / saturation / drift statistics.

    rl/.venv/bin/python rl/diag_stand.py
"""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402

from rl.quadruped_env import QuadrupedEnv  # noqa: E402

for name in ("euler", "implicitfast", "implicit"):
    res = []
    for seed in range(5):
        env = QuadrupedEnv(integrator=name)
        env.reset(seed=seed)
        vmax, sat, rew = 0.0, 0, []
        for _ in range(250):  # 5 s
            _, r, term, _, info = env.step(np.zeros(8))
            vmax = max(vmax, float(np.abs(env.data.qvel[6:]).max()))
            sat += info["saturated"]
            rew.append(r)
            if term:
                break
        res.append((vmax, sat / len(rew), info["x"], info["tilt_deg"], float(np.mean(rew)),
                    term))
    a = np.array(res, dtype=float)
    print(f"{name:20s} max|qd| {a[:,0].mean():7.2f} rad/s  "
          f"sat-steps {a[:,1].mean():.2f}  |x| {np.abs(a[:,2]).mean():.3f} m  "
          f"tilt {a[:,3].mean():5.1f} deg  mean r {a[:,4].mean():+.3f}  fell {int(a[:,5].sum())}/5")
