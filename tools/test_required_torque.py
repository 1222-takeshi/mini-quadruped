#!/usr/bin/env python3
"""Check the gravity load against the two-link moment-arm calculation."""

import math
import unittest

try:
    import mujoco
except ImportError:
    mujoco = None

if mujoco is not None:
    from required_torque import MJCF, gravity_torques


@unittest.skipIf(mujoco is None, "MuJoCo is not installed")
class RequiredTorqueTest(unittest.TestCase):
    def test_neutral_torque_matches_link_weight_moments(self):
        model = mujoco.MjModel.from_xml_path(str(MJCF))
        hip, knee = map(math.radians, (-33.5, 60.8))
        upper_com_x = 0.025 * math.sin(hip)
        knee_x = 0.050 * math.sin(hip)
        lower_com_from_knee_x = 0.030 * math.sin(hip + knee)
        expected_hip = 9.81 * (
            0.0184 * upper_com_x + 0.005 * (knee_x + lower_com_from_knee_x)
        )
        expected_knee = 9.81 * 0.005 * lower_com_from_knee_x

        # The neutral feet penetrate the floor. Only gravity belongs in the result.
        model.qpos0[2] = 0.090
        (torques,) = gravity_torques(model, [[hip, knee] * 4])
        for i in range(0, 8, 2):
            self.assertAlmostEqual(torques[i], expected_hip, places=12)
            self.assertAlmostEqual(torques[i + 1], expected_knee, places=12)


if __name__ == "__main__":
    unittest.main()
