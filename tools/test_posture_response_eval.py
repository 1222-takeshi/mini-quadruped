#!/usr/bin/env python3
"""Tests for tools/posture_response_eval.py."""

import copy
import json
from pathlib import Path
import subprocess
import sys
import unittest

TOOLS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS_DIR))

import dynamics_scenario_runner as runner  # noqa: E402
import posture_response_eval as pre  # noqa: E402


class PostureResponseEvalTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.params = runner.load_dynamics_params()
        cls.host = runner.load_host_gait_model()
        cls.scenario = pre.load_scenario()

    def sim(self, case_name, strategy):
        return pre.simulate(self.scenario, self.params, self.host, pre.CASES[case_name], strategy)

    def test_zero_disturbance_matches_open_loop_baseline(self):
        open_loop = self.sim("zero", "open_loop")
        compensated = self.sim("zero", "compensated")
        self.assertEqual(open_loop, compensated)
        self.assertTrue(all(t == (0.0, 0.0) for t in open_loop["tilt_series"]))

    def test_zero_open_loop_slip_matches_runner(self):
        summary = runner.run_scenario(self.scenario, self.params, self.host)
        sim = self.sim("zero", "open_loop")
        self.assertAlmostEqual(
            sum(sim["leg_slip_mm"]),
            summary["metrics"]["estimated_slip_distance_total_mm"],
            places=3,
        )
        self.assertEqual(sim["slip_step_count"], summary["metrics"]["slip_step_count"])

    def test_per_leg_friction_loss_matches_runner_with_scaled_mu(self):
        scenario = copy.deepcopy(self.scenario)
        scenario["surface"]["friction_coefficient"] *= 0.25
        reference = runner.run_scenario(scenario, self.params, self.host)
        ref_leg = reference["per_leg"]["FL"]["estimated_slip_mm"]
        sim = self.sim("slip_FL", "open_loop")
        self.assertGreater(ref_leg, 0.0)
        self.assertAlmostEqual(sim["leg_slip_mm"][0], ref_leg, places=3)
        self.assertEqual(sim["leg_slip_mm"][1], 0.0)

    def test_uniform_servo_lag_matches_runner(self):
        scenario = copy.deepcopy(self.scenario)
        scenario["servo"]["lag_time_constant_s"] = 0.15
        reference = runner.run_scenario(scenario, self.params, self.host)
        case = {"lag_s": {j: 0.15 for j in range(4)}}
        sim = pre.simulate(self.scenario, self.params, self.host, case, "open_loop")
        self.assertAlmostEqual(
            sum(sim["leg_slip_mm"]),
            reference["metrics"]["estimated_slip_distance_total_mm"],
            places=3,
        )

    def test_open_loop_keeps_initial_tilt(self):
        s = pre.summarize(self.sim("tilt_pitch", "open_loop"))
        self.assertAlmostEqual(s["final_pitch_deg"], 5.0, places=6)
        self.assertAlmostEqual(s["final_roll_deg"], 0.0, places=6)

    def test_compensation_does_not_diverge_on_tilt_cases(self):
        for name in ("tilt_pitch", "tilt_roll", "combined"):
            s = pre.summarize(self.sim(name, "compensated"))
            self.assertFalse(s["diverged"], name)
            self.assertTrue(s["final_tilt_deg"] < 5.1, name)

    def test_compensation_direction_reduces_initial_tilt(self):
        for name in ("tilt_pitch", "tilt_roll"):
            open_loop = pre.summarize(self.sim(name, "open_loop"))
            comp = pre.summarize(self.sim(name, "compensated"))
            self.assertLess(comp["final_tilt_deg"], open_loop["final_tilt_deg"])

    def test_divergence_flag_can_trip_with_excessive_gain(self):
        series = pre.simulate(
            self.scenario, self.params, self.host, pre.CASES["tilt_pitch"],
            "compensated", kp=5.0, cap=100.0,
        )
        self.assertTrue(pre.summarize(series)["diverged"])

    def test_offsets_signs_and_cap(self):
        nose_down = pre.compensation_offsets_mm(5.0, 0.0)
        self.assertGreater(nose_down[0], 0.0)  # front extends
        self.assertLess(nose_down[2], 0.0)     # rear shortens
        left_up = pre.compensation_offsets_mm(0.0, 5.0)
        self.assertLess(left_up[0], 0.0)       # left shortens
        self.assertGreater(left_up[1], 0.0)    # right extends
        capped = pre.compensation_offsets_mm(1000.0, 1000.0)
        self.assertTrue(all(abs(v) <= pre.OFFSET_CAP_MM for v in capped))

    def test_deterministic(self):
        a = pre.run_eval()
        b = pre.run_eval()
        self.assertEqual(json.dumps(a, sort_keys=True), json.dumps(b, sort_keys=True))

    def test_report_has_no_pass_criteria(self):
        report = pre.run_eval(case_names=["zero"])
        self.assertIsNone(report["pass_criteria"])
        self.assertIn("NOT a physics engine", report["disclaimer"])

    def test_unknown_case_rejected(self):
        with self.assertRaises(ValueError):
            pre.run_eval(case_names=["nope"])

    def test_cli_json_and_error_exit(self):
        tool = TOOLS_DIR / "posture_response_eval.py"
        ok = subprocess.run([sys.executable, str(tool), "--format", "json", "--case", "zero"],
                            capture_output=True, text=True)
        self.assertEqual(ok.returncode, 0, ok.stderr)
        self.assertEqual(json.loads(ok.stdout)["cases"][0]["case"], "zero")
        bad = subprocess.run([sys.executable, str(tool), "--case", "nope"],
                             capture_output=True, text=True)
        self.assertEqual(bad.returncode, 1)


if __name__ == "__main__":
    unittest.main()
