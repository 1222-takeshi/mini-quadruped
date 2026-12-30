#!/usr/bin/env python3
"""Basic tests for rl/quadruped_env.py (skipped if gymnasium/mujoco are missing).

    rl/.venv/bin/python rl/test_env.py
"""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

try:
    import numpy as np
    from rl import quadruped_env as qe
except ImportError:  # CI runners without the optional RL dependencies
    qe = None


@unittest.skipIf(qe is None, "gymnasium/mujoco/numpy not installed")
class QuadrupedEnvTest(unittest.TestCase):
    def setUp(self):
        self.env = qe.QuadrupedEnv()
        self.addCleanup(self.env.close)

    def test_reset_shapes_and_spawn(self):
        obs, _ = self.env.reset(seed=0)
        self.assertEqual(obs.shape, (qe.OBS_DIM,))
        self.assertEqual(obs.dtype, np.float32)
        self.assertTrue(self.env.observation_space.contains(obs))
        self.assertEqual(self.env.action_space.shape, (8,))
        # Spawn-height fix: lowest foot sphere bottom sits on the floor, no penetration.
        d, m = self.env.data, self.env.model
        bottoms = [d.geom_xpos[g, 2] - m.geom_size[g, 0] for g in self.env._feet]
        self.assertAlmostEqual(min(bottoms), d.geom_xpos[self.env._floor, 2], places=9)

    def test_step_finite_and_shapes(self):
        self.env.reset(seed=1)
        rng = np.random.default_rng(0)
        for _ in range(50):
            obs, r, term, trunc, info = self.env.step(rng.uniform(-1, 1, 8))
            self.assertEqual(obs.shape, (qe.OBS_DIM,))
            self.assertTrue(np.isfinite(obs).all())
            self.assertTrue(np.isfinite(r))
            self.assertIsInstance(term, bool)
            if term or trunc:
                break

    def test_same_seed_same_reset(self):
        a, _ = self.env.reset(seed=7)
        b, _ = self.env.reset(seed=7)
        np.testing.assert_array_equal(a, b)

    def test_standing_neutral_stays_up(self):
        self.env.reset(seed=3)
        for _ in range(100):
            _, r, term, _, info = self.env.step(np.zeros(8))
            self.assertFalse(term)
            self.assertTrue(np.isfinite(r))
        self.assertGreater(info["n_feet"], 1)

    def test_default_integrator_is_implicitfast_and_euler_selectable(self):
        import mujoco
        self.assertEqual(self.env.model.opt.integrator, mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
        eul = qe.QuadrupedEnv(integrator="euler")
        self.addCleanup(eul.close)
        self.assertEqual(eul.model.opt.integrator, mujoco.mjtIntegrator.mjINT_EULER)

    def test_truncates_at_episode_length(self):
        env = qe.QuadrupedEnv(episode_steps=5)
        self.addCleanup(env.close)
        env.reset(seed=0)
        for _ in range(5):
            _, _, term, trunc, _ = env.step(np.zeros(8))
        self.assertTrue(trunc and not term)

    def test_neutral_pose_matches_gait_zero_stride(self):
        # Feet below the hip at the nominal 95 mm hip height (host gait, stride 0).
        self.env.reset(seed=0)
        d, m = self.env.data, self.env.model
        d.qpos[self.env._qadr] = qe.Q_NEUTRAL
        qe.mujoco.mj_forward(m, d)
        for leg in qe.LEGS:
            hip, tip = d.body(f"{leg}_upper").xpos, d.site(f"{leg}_tip").xpos
            self.assertAlmostEqual(hip[2] - tip[2], 0.095, delta=2e-4)
            self.assertAlmostEqual(tip[0] - hip[0], 0.0, delta=2e-4)


if __name__ == "__main__":
    unittest.main()
