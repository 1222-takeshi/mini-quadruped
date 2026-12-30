#!/usr/bin/env python3
"""Basic tests for rl/quadruped_env.py (skipped if gymnasium/mujoco are missing, unless REQUIRE_RL_DEPS=1).

    rl/.venv/bin/python rl/test_env.py
"""

from pathlib import Path
import os
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

try:
    import numpy as np
    from rl import quadruped_env as qe
except ImportError:  # runners without the optional RL dependencies
    if os.environ.get("REQUIRE_RL_DEPS"):  # CI installs them: a skip would hide the tests
        raise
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

    def _one_step_reward(self, fall):
        env = qe.QuadrupedEnv()
        self.addCleanup(env.close)
        env.reset(seed=4)
        old = qe.FALL_TILT_DEG
        qe.FALL_TILT_DEG = -1.0 if fall else old   # any tilt counts as a fall
        try:
            _, r, term, _, _ = env.step(np.zeros(8))
        finally:
            qe.FALL_TILT_DEG = old
        return r, term

    def test_alive_bonus_not_awarded_on_fall_step(self):
        r_ok, term_ok = self._one_step_reward(False)
        r_fall, term_fall = self._one_step_reward(True)
        self.assertFalse(term_ok)
        self.assertTrue(term_fall)
        # Same physics and action: the fall step loses the alive bonus and takes the penalty.
        self.assertAlmostEqual(r_ok - r_fall, qe.W_ALIVE + qe.W_FALL, places=9)

    def test_finite_check_covers_simulator_state(self):
        self.env.reset(seed=5)
        _, _, _, _, info = self.env.step(np.zeros(8))
        self.assertTrue(info["finite"])
        real = qe.mujoco.mj_step

        def bad_step(model, data):
            real(model, data)
            data.qacc[0] = np.nan      # not part of the observation or the reward
        qe.mujoco.mj_step = bad_step
        try:
            obs, r, term, _, info = self.env.step(np.zeros(8))
        finally:
            qe.mujoco.mj_step = real
        self.assertFalse(info["finite"])
        self.assertTrue(term)
        self.assertTrue(np.isfinite(obs).all() and np.isfinite(r))

    def test_incoming_nonfinite_state_is_caught(self):
        # qacc, actuator_force and xmat are recomputed by mj_step without a warning, so only
        # a check of the state *before* the step can see NaN placed there.
        for field in ("qacc", "actuator_force", "xmat"):
            self.env.reset(seed=5)
            self.env.step(np.zeros(8))
            getattr(self.env.data, field).flat[0] = np.nan
            obs, r, term, _, info = self.env.step(np.zeros(8))
            self.assertFalse(info["finite"], field)
            self.assertTrue(term, field)
            self.assertTrue(np.isfinite(obs).all() and np.isfinite(r), field)

    def test_internal_reset_does_not_mask_nonfinite_step(self):
        self.env.reset(seed=5)
        for _ in range(3):
            self.env.step(np.zeros(8))
        real = qe.mujoco.mj_step

        def poisoned_step(model, data):
            data.qvel[0] = np.nan      # MuJoCo resets this inside mj_step: state ends finite
            real(model, data)
        qe.mujoco.mj_step = poisoned_step
        try:
            obs, r, term, _, info = self.env.step(np.zeros(8))
        finally:
            qe.mujoco.mj_step = real
        self.assertTrue(self.env._state_finite())   # the post-step state alone looks fine
        self.assertFalse(info["finite"])
        self.assertTrue(term)
        self.assertTrue(np.isfinite(obs).all() and np.isfinite(r))


if __name__ == "__main__":
    unittest.main()
