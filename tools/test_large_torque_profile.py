#!/usr/bin/env python3
"""Regression tests for tools/large_torque_profile.py (desk calculations only)."""
import math
import subprocess
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import large_torque_profile as tp  # noqa: E402

TOOL = Path(__file__).resolve().parent / "large_torque_profile.py"


class CalculationTest(unittest.TestCase):
    def test_knee_kinematics_and_invalid_inputs(self):
        for x, expected in ((-60.0, -138), (0.0, -116), (60.0, -83)):
            kx = tp.knee_x(x)
            self.assertAlmostEqual(kx, expected, delta=0.5)
            self.assertLess(kx, x)  # knee points backward
            ky = math.sqrt(tp.L1 ** 2 - kx ** 2)
            self.assertAlmostEqual(math.hypot(kx, ky), tp.L1, places=9)
            self.assertAlmostEqual(math.hypot(x - kx, ky - tp.HIP_H), tp.L2, places=9)
        for args in ((300.0,), (0.0, 180.0, 200.0, 10.0)):
            with self.assertRaisesRegex(ValueError, "foot out of reach"):
                tp.knee_x(*args)
        with self.assertRaisesRegex(ValueError, "bogus"):
            tp.profile(9.0, 0.60, "bogus")

    def test_static_table_and_torque_formula(self):
        t9, t7 = tp.static_table(9.0), tp.static_table(7.0)
        self.assertAlmostEqual(t9["abduction"], 36.0, places=6)
        self.assertAlmostEqual(t9["hip_pitch"], 27.0, places=6)
        self.assertAlmostEqual(t9["knee_pitch"], 64.2, delta=0.1)
        self.assertAlmostEqual(t7["abduction"], 28.0, places=6)
        self.assertAlmostEqual(t7["hip_pitch"], 21.0, places=6)
        self.assertAlmostEqual(t7["knee_pitch"], 49.9, delta=0.1)
        self.assertEqual(tp.MARGIN, 2.0)
        self.assertEqual([round(tp.MARGIN * t9[j]) for j in tp.JOINTS], [72, 54, 128])
        self.assertEqual([round(tp.MARGIN * t7[j]) for j in tp.JOINTS], [56, 42, 100])
        t = tp.joint_torques(4.5, 60.0)
        self.assertAlmostEqual(t["abduction"], 36.0, places=9)
        self.assertAlmostEqual(t["hip_pitch"], 27.0, places=9)
        self.assertAlmostEqual(t["knee_pitch"], 4.5 * abs(60.0 - tp.knee_x(60.0)) / 10.0)

    def test_standing_hold_matches_document(self):
        self.assertEqual(tp.standing_hold(9.0)["hip_pitch"], 0.0)
        for mass, hold in ((9.0, 18.0), (7.0, 14.0)):
            for x, knee in ((-60.0, 17.5), (0.0, 26.2), (60.0, 32.1)):
                knee *= mass / 9.0
                t = tp.standing_hold(mass, x)
                self.assertAlmostEqual(t["abduction"], hold)
                self.assertAlmostEqual(t["hip_pitch"], 0.0 if x == 0 else 13.5 * mass / 9.0)
                self.assertAlmostEqual(t["knee_pitch"], knee, delta=0.1)

    def test_contacts_stance_path_and_profile(self):
        self.assertAlmostEqual(tp.stance_foot_x(0.0), 60.0)
        self.assertAlmostEqual(tp.stance_foot_x(0.5), 0.0)
        self.assertAlmostEqual(tp.stance_foot_x(1.0), -60.0)
        self.assertEqual([tp.contacts(u, d) for u, d in ((0.0, 0.50), (0.0, 0.60), (0.3, 0.60))], [2, 4, 2])
        p = tp.profile(9.0, 0.60, "equal")
        self.assertAlmostEqual(p["abduction"][0], 36.0, places=6)
        self.assertAlmostEqual(p["hip_pitch"][0], 18.0, delta=0.1)
        self.assertAlmostEqual(p["knee_pitch"][0], 60.9, delta=0.1)
        p7 = tp.profile(7.0, 0.60, "equal")
        equal65, cons65 = (tp.profile(9.0, 0.65, s) for s in ("equal", "conservative"))
        for j in tp.JOINTS:
            self.assertAlmostEqual(p7[j][1], p[j][1] * 7.0 / 9.0, places=6)
            self.assertLessEqual(equal65[j][1], cons65[j][1] + 1e-9)
            for d in tp.DUTIES:
                for sharing in ("equal", "conservative"):
                    prof = tp.profile(9.0, d, sharing)
                    self.assertAlmostEqual(prof[j][2], prof[j][1] * math.sqrt(d), places=6)


class CliTest(unittest.TestCase):
    def run_cli(self, *args):
        return subprocess.run([sys.executable, str(TOOL), *args],
                              capture_output=True, text=True, check=False)

    def test_check_and_default_tables(self):
        check = self.run_cli("--check")
        self.assertEqual((check.returncode, check.stderr), (0, ""))
        self.assertIn("ALL CHECKS PASSED", check.stdout)
        self.assertNotIn("CHECKS FAILED", check.stdout)
        tables = self.run_cli()
        self.assertEqual((tables.returncode, tables.stderr), (0, ""))
        for heading in ("Static table check", "Trot profile, sharing = equal",
                        "Trot profile, sharing = conservative", "Standing hold"):
            self.assertIn(heading, tables.stdout)
        self.assertNotIn("ALL CHECKS PASSED", tables.stdout)


if __name__ == "__main__":
    unittest.main()
