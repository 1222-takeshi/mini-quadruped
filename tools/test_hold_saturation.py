#!/usr/bin/env python3
"""Tests for tools/hold_saturation.py."""

import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hold_saturation as hs

try:
    import mujoco  # noqa: F401
    import numpy  # noqa: F401
except ImportError:
    mujoco = None

ROOT = Path(__file__).resolve().parents[1]


class ThresholdTests(unittest.TestCase):
    def test_committed_mjcf_gains(self):
        gains = hs.actuator_gains()
        self.assertEqual(len(gains), 8)
        for _, kp, kv, cap in gains:
            self.assertEqual((kp, kv, cap), (1.0, 0.03, 0.177))

    def test_thresholds(self):
        t = hs.thresholds(1.0, 0.03, 0.177)
        self.assertAlmostEqual(t["position_error_rad"], 0.177)
        self.assertAlmostEqual(t["velocity_rad_s"], 5.9)

    def test_command_reaches_cap_at_thresholds(self):
        t = hs.thresholds(1.0, 0.03, 0.177)
        self.assertAlmostEqual(hs.command(1.0, 0.03, t["position_error_rad"], 0.0), 0.177)
        self.assertAlmostEqual(hs.command(1.0, 0.03, 0.0, -t["velocity_rad_s"]), 0.177)
        # Combination: half of each reaches the cap too.
        self.assertAlmostEqual(
            hs.command(1.0, 0.03, t["position_error_rad"] / 2, -t["velocity_rad_s"] / 2), 0.177)

    def test_rejects_nonpositive(self):
        with self.assertRaises(ValueError):
            hs.thresholds(0.0, 0.03, 0.177)

    def test_explicit_step_ratio(self):
        self.assertAlmostEqual(hs.explicit_step_ratio(0.03, 0.0005, 6.082e-06), 2.466, places=3)


class HoldStatsTests(unittest.TestCase):
    def test_synthetic(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "ts.jsonl"
            flags = [False, True, True] + [True, False]
            path.write_text("".join(
                json.dumps({"step": i, "actuator_saturated": f}) + "\n"
                for i, f in enumerate(flags)))
            s = hs.hold_stats(path, hold_steps=3)
        self.assertEqual(s, {"hold_steps": 3, "hold_saturated": 2,
                             "first_saturated_hold_step": 1,
                             "gait_steps": 2, "gait_saturated": 1})

    def test_committed_runs(self):
        plane = hs.hold_stats(ROOT / "simulation/foot_plane_fix/default.jsonl")
        spawn = hs.hold_stats(ROOT / "simulation/spawn_height_fix/default.jsonl")
        self.assertEqual((plane["hold_saturated"], plane["gait_saturated"]), (0, 15877))
        self.assertEqual((spawn["hold_saturated"], spawn["first_saturated_hold_step"]),
                         (994, 6))


@unittest.skipIf(mujoco is None or shutil.which("g++") is None, "MuJoCo or g++ missing")
class ProbeTests(unittest.TestCase):
    def test_probe_short_hold(self):
        r = hs.probe(steps=50)
        self.assertEqual(r["steps"], 50)
        self.assertEqual(len(r["names"]), 8)
        self.assertEqual(r["saturated_steps"], 44)  # steps 6..49 (first saturated step is 6)


if __name__ == "__main__":
    unittest.main()
