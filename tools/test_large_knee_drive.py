#!/usr/bin/env python3
"""Regression tests for tools/large_knee_drive.py (desk calculations only)."""
import math
import subprocess
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import large_knee_drive as kd  # noqa: E402

TOOL = Path(__file__).resolve().parent / "large_knee_drive.py"
DEG = 180.0 / math.pi


class KinematicsTest(unittest.TestCase):
    def test_straight_leg_lever_arms_and_invalid_pose(self):
        flexion, arm = kd.knee(0, kd.UPPER_MM + kd.LOWER_MM)
        self.assertAlmostEqual(flexion, 0.0)
        self.assertAlmostEqual(arm, 0.0)
        for x, expected in ((-60, 78), (0, 116), (60, 143)):
            flexion, arm = kd.knee(x, kd.HIP_MM)
            self.assertGreater(flexion, 0.0)
            self.assertAlmostEqual(arm, expected, delta=1.0)
        with self.assertRaises(ValueError):
            kd.knee(0, 0)  # cosine outside [-1, 1]

    def test_gait_samples_and_documented_ranges(self):
        cycle = list(kd.gait(2000))
        stance = [p for p in cycle if p[0]]
        swing = [p for p in cycle if not p[0]]
        self.assertEqual((len(stance), len(swing)), (2001, 2001))
        self.assertAlmostEqual(stance[0][3], kd.knee(60, kd.HIP_MM)[1], places=9)
        self.assertAlmostEqual(stance[-1][3], kd.knee(-60, kd.HIP_MM)[1], places=9)
        self.assertAlmostEqual(
            swing[len(swing) // 2][3], kd.knee(0, kd.HIP_MM - kd.LIFT_MM)[1], places=9
        )
        stance_deg = [p[1] * DEG for p in stance]
        cycle_deg = [p[1] * DEG for p in cycle]
        self.assertAlmostEqual(min(stance_deg), 72.9, delta=0.1)
        self.assertAlmostEqual(max(stance_deg), 75.9, delta=0.1)
        self.assertAlmostEqual(min(cycle_deg), 72.9, delta=0.1)
        self.assertAlmostEqual(max(cycle_deg), 93.8, delta=0.1)
        self.assertAlmostEqual(max(p[2] for p in stance), 15.6, delta=0.1)
        self.assertAlmostEqual(max(p[2] for p in cycle), 164.0, delta=0.2)


class TorqueAndDriveTest(unittest.TestCase):
    def test_peak_torque_formula_ignores_swing(self):
        cycle = [(True, 0.0, 0.0, 100.0), (False, 0.0, 0.0, 500.0)]
        self.assertAlmostEqual(kd.peak_torque(cycle, 9, lambda angle: 2, 0.9),
                               9 / 2 * 10 * 2 / (2 * 0.9))
        self.assertAlmostEqual(kd.peak_torque(cycle, 9, lambda angle: 1, 1, margin=1),
                               9 / 2 * 10)

    def test_documented_direct_and_reduced_torques(self):
        cycle = list(kd.gait(2000))
        direct9 = kd.peak_torque(cycle, 9, lambda angle: 1, 1)
        direct7 = kd.peak_torque(cycle, 7, lambda angle: 1, 1)
        self.assertAlmostEqual(direct9, 128.4, delta=0.1)
        self.assertAlmostEqual(direct7, 99.9, delta=0.1)
        self.assertAlmostEqual(kd.peak_torque(cycle, 9, lambda angle: 2, 0.9), direct9 / 1.8)
        self.assertAlmostEqual(kd.peak_torque(cycle, 9, lambda angle: 1, 1, margin=1),
                               direct9 / 2)
        # 2.5:1 at 9 kg spans 54.1-60.4 over 85-95% efficiency.
        self.assertAlmostEqual(kd.peak_torque(cycle, 9, lambda angle: 2.5, 0.95),
                               54.1, delta=0.1)
        self.assertAlmostEqual(kd.peak_torque(cycle, 9, lambda angle: 2.5, 0.85),
                               60.4, delta=0.1)

    def test_drive_cases_travel_ratio_and_peak_speed(self):
        cycle = list(kd.gait(2000))
        cases = list(kd.drive_cases(cycle))
        self.assertEqual(len(cases), 9)
        self.assertEqual(
            {(name, efficiency) for name, efficiency, _, _ in cases},
            {("1:1", 1.0), ("2:1", 0.85), ("2:1", 0.95),
             ("2.5:1", 0.85), ("2.5:1", 0.95), ("3:1", 0.85), ("3:1", 0.95),
             ("linkage", 0.85), ("linkage", 0.95)},
        )
        # 2.5:1 at 9 kg spans 54.1-60.4 over 85-95% efficiency.
        reduced = {efficiency: kd.peak_torque(cycle, 9, ratio, efficiency)
                   for name, efficiency, ratio, _ in cases if name == "2.5:1"}
        self.assertAlmostEqual(reduced[0.95], 54.1, delta=0.1)
        self.assertAlmostEqual(reduced[0.85], 60.4, delta=0.1)
        angles = [angle for _, angle, _, _ in cycle]
        travel = math.degrees(max(angles) - min(angles))
        self.assertAlmostEqual(travel, 20.9, delta=0.1)
        # Documented speeds are whole numbers; the linkage value is rounded
        # from the sampled peak, so it gets one whole unit of tolerance.
        speeds = {"1:1": 164.0, "2:1": 328.0, "2.5:1": 410.0, "3:1": 492.0,
                  "linkage": 372.0}
        for name, _, ratio, expected_travel in cases:
            if name == "linkage":
                self.assertAlmostEqual(ratio(min(angles)), 2.8)
                self.assertAlmostEqual(ratio(max(angles)), 1.5)
                self.assertAlmostEqual(expected_travel, 2.15 * travel)
            else:
                fixed = float(name.split(":")[0])
                self.assertAlmostEqual(ratio(0.0), fixed)
                self.assertAlmostEqual(expected_travel, fixed * travel)
            speed = max(ratio(angle) * rate for _, angle, rate, _ in cycle)
            delta = 1.0 if name == "linkage" else 0.5
            self.assertAlmostEqual(speed, speeds[name], delta=delta)


class CliTest(unittest.TestCase):
    def run_cli(self, *args):
        return subprocess.run([sys.executable, str(TOOL), *args],
                              capture_output=True, text=True, check=False)

    def test_check_and_default_output(self):
        check = self.run_cli("--check")
        self.assertEqual((check.returncode, check.stderr), (0, ""))
        self.assertIn("Knee drive checks passed", check.stdout)
        output = self.run_cli()
        self.assertEqual((output.returncode, output.stderr), (0, ""))
        for text in ("stance:", "full cycle:", "Input requirements", "1:1",
                     "2.5:1", "linkage", "deg lash", "lateral growth"):
            self.assertIn(text, output.stdout)

    def test_unknown_option_rejected(self):
        result = self.run_cli("--not-an-option")
        self.assertEqual(result.returncode, 2)
        self.assertIn("unrecognized arguments", result.stderr)


if __name__ == "__main__":
    unittest.main()
