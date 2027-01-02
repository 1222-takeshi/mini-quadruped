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

    def test_older_default_summary_hold_fraction(self):
        # The pre-fix Euler default summary is preserved byte-identically in
        # clamp_study and clearance_study, whose traces give its hold fraction.
        clamp_res = (ROOT / "simulation/clamp_study/default.json").read_bytes()
        for study in ("clamp_study", "clearance_study"):
            self.assertEqual(clamp_res, (ROOT / "simulation" / study / "default.json").read_bytes())
            s = hs.hold_stats(ROOT / "simulation" / study / "default.jsonl")
            self.assertEqual((s["hold_saturated"], s["hold_steps"]), (4, 1000))

    def test_current_default_summary_matches_integrator_study(self):
        res = (ROOT / "simulation/mujoco_feasibility_result.json").read_bytes()
        self.assertEqual(res, (ROOT / "simulation/integrator_study/implicitfast.json").read_bytes())
        s = hs.hold_stats(ROOT / "simulation/integrator_study/implicitfast.jsonl")
        self.assertEqual((s["hold_saturated"], s["hold_steps"], s["gait_saturated"], s["gait_steps"]),
                         (0, 1000, 0, 16000))

    def test_committed_runs(self):
        plane = hs.hold_stats(ROOT / "simulation/foot_plane_fix/default.jsonl")
        spawn = hs.hold_stats(ROOT / "simulation/spawn_height_fix/default.jsonl")
        self.assertEqual((plane["hold_saturated"], plane["gait_saturated"]), (0, 15877))
        self.assertEqual((spawn["hold_saturated"], spawn["first_saturated_hold_step"]),
                         (994, 6))


@unittest.skipIf(mujoco is None or shutil.which("g++") is None, "MuJoCo or g++ missing")
class ProbeTests(unittest.TestCase):
    def test_probe_default_implicitfast_has_no_hold_saturation(self):
        r = hs.probe(steps=200)
        self.assertEqual(r["steps"], 200)
        self.assertEqual(len(r["names"]), 8)
        self.assertEqual(r["saturated_steps"], 0)
        self.assertEqual(r["saturated_actuator_steps"],
                         {"velocity_only": 0, "position_only": 0,
                          "both_alone": 0, "combination": 0})
        self.assertLess(r["max_force_mismatch_nm"], 1e-9)

    def test_probe_short_hold_euler(self):
        r = hs.probe(steps=50, integrator="euler")
        self.assertEqual(r["steps"], 50)
        self.assertEqual(len(r["names"]), 8)
        self.assertEqual(r["saturated_steps"], 44)  # steps 6..49 (first saturated step is 6)

    def test_sampled_state_produced_the_force(self):
        # Error and velocity must be the pre-step state that mj_step used to
        # compute the force; post-step sampling gives a mismatch of order 1e-2.
        r = hs.probe(steps=200, integrator="euler")
        self.assertLess(r["max_force_mismatch_nm"], 1e-9)

    def test_short_hold_classification_counts_euler(self):
        r = hs.probe(steps=50, integrator="euler")
        self.assertEqual(r["saturated_actuator_steps"],
                         {"velocity_only": 181, "position_only": 0,
                          "both_alone": 0, "combination": 0})

    def test_full_hold_classification_counts_euler(self):
        r = hs.probe(integrator="euler")
        self.assertEqual(r["saturated_steps"], 994)
        self.assertEqual(r["saturated_actuator_steps"],
                         {"velocity_only": 4100, "position_only": 0,
                          "both_alone": 0, "combination": 144})


if __name__ == "__main__":
    unittest.main()
