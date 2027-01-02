#!/usr/bin/env python3
"""Tests for tools/trot_result_analyser.py."""

from __future__ import annotations

import ast
import copy
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

TOOLS_DIR = Path(__file__).resolve().parent
REPO_ROOT = TOOLS_DIR.parent
# Pre-fix Euler baseline analyzed in docs/TROT_DIAGNOSIS.md Section 3.
RECORDED_RESULT = REPO_ROOT / "simulation" / "clamp_study" / "default.json"
CURRENT_DEFAULT_RESULT = REPO_ROOT / "simulation" / "mujoco_feasibility_result.json"
TOOL_PATH = TOOLS_DIR / "trot_result_analyser.py"

sys.path.insert(0, str(TOOLS_DIR))
import trot_result_analyser as analyser  # noqa: E402


def _load_recorded_dict() -> dict:
    return json.loads(RECORDED_RESULT.read_text(encoding="utf-8"))


class RecordedResultTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.raw_bytes_before = RECORDED_RESULT.read_bytes()
        cls.report = analyser.analyse_result_file(RECORDED_RESULT)
        cls.text = analyser.format_text_report(cls.report)

    def test_input_file_not_modified(self):
        self.assertEqual(RECORDED_RESULT.read_bytes(), self.raw_bytes_before)

    def test_step_accounting_and_percentages(self):
        acc = self.report["accounting"]
        self.assertEqual(acc["hold_steps"], 1000)
        self.assertTrue(acc["hold_steps_exact_integer"])
        self.assertEqual(acc["gait_steps"], 16000)
        self.assertTrue(acc["gait_steps_exact_integer"])
        self.assertEqual(acc["expected_steps"], 17000)
        self.assertEqual(acc["steps_requested"], 17000)
        self.assertEqual(acc["steps_completed"], 17000)
        self.assertTrue(acc["expected_matches_requested"])
        self.assertTrue(acc["expected_matches_completed"])
        self.assertTrue(acc["completed_matches_requested"])
        self.assertAlmostEqual(acc["hold_steps_pct_of_completed"], 1000 / 17000 * 100.0, places=12)
        self.assertAlmostEqual(acc["gait_steps_pct_of_completed"], 16000 / 17000 * 100.0, places=12)
        self.assertTrue(acc["loads"])
        self.assertIsNone(acc["step_error"])
        self.assertFalse(acc["nan_or_inf_state"])

        self.assertIn("1,000 (5.88% (rounded", self.text)
        self.assertIn("16,000 (94.12% (rounded", self.text)

    def test_endpoint_geometry_consistency(self):
        ep = self.report["endpoints"]
        self.assertTrue(ep["displacement_xy_consistent"])
        self.assertEqual(ep["displacement_xy_max_diff_m"], 0.0)
        self.assertTrue(ep["final_base_height_consistent_with_end_z"])
        self.assertEqual(ep["final_base_height_diff_from_end_z_m"], 0.0)
        self.assertAlmostEqual(ep["start_height_offset_from_nominal_m"], 0.0017230029529566177, places=12)
        self.assertAlmostEqual(ep["start_height_offset_from_nominal_mm"], 1.7230029529566178, places=9)
        self.assertAlmostEqual(ep["height_change_from_gait_start_m"], -0.046649753912392365, places=12)
        self.assertAlmostEqual(ep["final_tilt_deg"], 179.82694478279092, places=12)
        self.assertIn("179.83 deg (rounded", self.text)

    def test_recorded_anomaly_indicators_and_approximate_counts(self):
        dc = self.report["derived_counts"]
        anom = dc["recorded_anomaly_indicators"]
        self.assertTrue(anom["targets_outside_joint_range"])
        self.assertAlmostEqual(anom["max_joint_tracking_error_rad"], 0.24703269733041244, places=12)
        self.assertAlmostEqual(anom["fraction_steps_with_saturated_actuator"], 0.9397058823529412, places=12)
        self.assertEqual(anom["non_foot_floor_contact_points_summed_over_steps"], 23916)

        fc = dc["foot_contacts"]
        expected_legs = {"FL": 29, "FR": 17, "RL": 16, "RR": 28}
        for leg, expected_count in expected_legs.items():
            est = fc["per_leg_approximate_step_counts"][leg]
            self.assertEqual(est["approximate_count"], expected_count)
            self.assertTrue(est["is_approximation"])
            self.assertTrue(est["within_integer_tolerance"])
            self.assertTrue(est["below_hold_phase_share"])

        self.assertEqual(fc["sum_across_legs_approximate_step_counts"]["approximate_count"], 90)
        self.assertTrue(fc["sum_across_legs_approximate_step_counts"]["is_approximation"])
        self.assertTrue(fc["foot_contact_count_mean_consistent"])
        self.assertTrue(fc["all_legs_below_hold_phase_share"])

        ps = fc["pair_sums_approximate_step_counts"]
        self.assertEqual(ps["diagonal_FL_RR"]["approximate_count"], 57)
        self.assertEqual(ps["diagonal_FR_RL"]["approximate_count"], 33)
        self.assertEqual(ps["front_FL_FR"]["approximate_count"], 46)
        self.assertEqual(ps["rear_RL_RR"]["approximate_count"], 44)
        self.assertEqual(ps["left_FL_RL"]["approximate_count"], 45)
        self.assertEqual(ps["right_FR_RR"]["approximate_count"], 45)
        for pair_est in ps.values():
            self.assertTrue(pair_est["is_approximation"])

        nfc = dc["non_foot_contacts"]
        self.assertEqual(nfc["total_contact_points_recorded"], 23916)
        self.assertAlmostEqual(nfc["mean_contact_points_per_step"], 23916 / 17000, places=12)
        self.assertIn("1.41 contact points/step (rounded", self.text)
        self.assertIn("NOT a fraction of steps", self.text)

        sat = dc["actuator_saturation"]
        self.assertEqual(sat["saturated_steps_approximate"]["approximate_count"], 15975)
        self.assertTrue(sat["saturated_steps_approximate"]["is_approximation"])
        self.assertEqual(sat["unsaturated_steps_approximate"]["approximate_count"], 1025)
        self.assertTrue(sat["unsaturated_steps_approximate"]["is_approximation"])

    def test_every_derived_count_labelled_approximation_and_rounded_labelled(self):
        # Every line reporting an approximate count (~N) must explicitly say "approximation".
        approx_lines = [line for line in self.text.splitlines() if "~" in line]
        self.assertGreaterEqual(len(approx_lines), 10)
        for line in approx_lines:
            self.assertIn("approximation", line.lower(), f"Missing approximation label: {line}")

        # Verify key rounded display values explicitly include the word "rounded".
        for snippet in (
            "5.88% (rounded",
            "94.12% (rounded",
            "179.83 deg (rounded",
            "0.247 rad (rounded",
            "93.97% (rounded",
            "1.41 contact points/step (rounded",
            "+1.72 mm (rounded",
            "-0.046650 m (rounded",
        ):
            self.assertIn(snippet, self.text)

    def test_no_pass_fail_verdict_emitted(self):
        hyp = self.report["hypothesis_status_and_limitations"]
        self.assertIsNone(hyp["verdict"])
        self.assertEqual(len(hyp["hypotheses"]), 4)
        for item in hyp["hypotheses"]:
            self.assertEqual(item["causal_attribution"], "indeterminate_from_aggregate")
        self.assertIn("no pass/fail verdict", self.text.lower())
        # Ensure no verdict labels such as PASS / FAIL appear in the report text.
        self.assertIsNone(re.search(r"\b(?:PASS|PASSED|FAIL|FAILED)\b", self.text))

    def test_cli_text_and_json_deterministic(self):
        run1 = subprocess.run(
            [sys.executable, str(TOOL_PATH), str(RECORDED_RESULT)],
            capture_output=True,
            text=True,
        )
        run2 = subprocess.run(
            [sys.executable, str(TOOL_PATH), str(RECORDED_RESULT)],
            capture_output=True,
            text=True,
        )
        self.assertEqual(run1.returncode, 0, run1.stderr)
        self.assertEqual(run1.stdout, run2.stdout)
        self.assertEqual(run1.stdout, self.text)

        run_json = subprocess.run(
            [sys.executable, str(TOOL_PATH), "--format", "json", str(RECORDED_RESULT)],
            capture_output=True,
            text=True,
        )
        self.assertEqual(run_json.returncode, 0, run_json.stderr)
        parsed = json.loads(run_json.stdout)
        self.assertEqual(parsed, self.report)

    def test_current_default_implicitfast_result_analyses_cleanly(self):
        report = analyser.analyse_result_file(CURRENT_DEFAULT_RESULT)
        self.assertTrue(report["accounting"]["completed_matches_requested"])
        self.assertEqual(
            report["derived_counts"]["actuator_saturation"]["saturated_steps_approximate"]["approximate_count"],
            0,
        )
        self.assertAlmostEqual(report["endpoints"]["final_tilt_deg"], 1.3767627066297288, places=6)
        self.assertGreater(report["endpoints"]["displacement_xy_m"][0], 0.21)


class SyntheticVariantsTest(unittest.TestCase):
    def _write_temp_json(self, tmpdir: str, name: str, payload: dict) -> Path:
        path = Path(tmpdir) / name
        path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        return path

    def test_synthetic_no_saturation_high_contact(self):
        data = _load_recorded_dict()
        data.update(
            {
                "targets_outside_joint_range": False,
                "fraction_steps_with_saturated_actuator": 0.0,
                "max_joint_tracking_error_rad": 0.0123456,
                "foot_contact_fraction_per_leg": {
                    "FL": 0.5,
                    "FR": 0.5,
                    "RL": 0.5,
                    "RR": 0.5,
                },
                "foot_contact_count_mean": 2.0,
                "foot_contact_count_min": 2,
                "foot_contact_count_max": 4,
                "non_foot_floor_contact_points_summed_over_steps": 0,
                "position_at_gait_start_m": [0.0, 0.0, 0.095],
                "position_at_end_m": [0.25, 0.0, 0.094],
                "displacement_xy_m": [0.25, 0.0],
                "final_base_height_m": 0.094,
                "final_tilt_deg": 0.75,
            }
        )
        with tempfile.TemporaryDirectory() as tmpdir:
            path = self._write_temp_json(tmpdir, "no_saturation.json", data)
            proc = subprocess.run(
                [sys.executable, str(TOOL_PATH), str(path)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            report = analyser.analyse_result_file(path)

        dc = report["derived_counts"]
        self.assertFalse(dc["recorded_anomaly_indicators"]["targets_outside_joint_range"])
        self.assertEqual(dc["actuator_saturation"]["saturated_steps_approximate"]["approximate_count"], 0)
        self.assertEqual(dc["actuator_saturation"]["unsaturated_steps_approximate"]["approximate_count"], 17000)
        self.assertEqual(dc["non_foot_contacts"]["total_contact_points_recorded"], 0)
        self.assertEqual(dc["non_foot_contacts"]["mean_contact_points_per_step"], 0.0)
        fc = dc["foot_contacts"]
        for leg in analyser.LEGS:
            est = fc["per_leg_approximate_step_counts"][leg]
            self.assertEqual(est["approximate_count"], 8500)
            self.assertTrue(est["is_approximation"])
            self.assertFalse(est["below_hold_phase_share"])
        self.assertEqual(fc["sum_across_legs_approximate_step_counts"]["approximate_count"], 34000)
        self.assertFalse(fc["all_legs_below_hold_phase_share"])
        self.assertEqual(fc["legs_below_hold_phase_share"], [])
        self.assertTrue(fc["foot_contact_count_mean_consistent"])

        # Even on a clean synthetic run, no pass/fail verdict is emitted.
        self.assertIsNone(report["hypothesis_status_and_limitations"]["verdict"])
        self.assertIsNone(re.search(r"\b(?:PASS|PASSED|FAIL|FAILED)\b", proc.stdout))
        self.assertIn("~0 steps (approximation", proc.stdout)
        self.assertIn("~17,000 steps (approximation", proc.stdout)
        self.assertIn("~8,500 steps (approximation", proc.stdout)

    def test_synthetic_zero_contact(self):
        data = _load_recorded_dict()
        data.update(
            {
                "foot_contact_fraction_per_leg": {
                    "FL": 0.0,
                    "FR": 0.0,
                    "RL": 0.0,
                    "RR": 0.0,
                },
                "foot_contact_count_mean": 0.0,
                "foot_contact_count_min": 0,
                "foot_contact_count_max": 0,
                "non_foot_floor_contact_points_summed_over_steps": 0,
                "fraction_steps_with_saturated_actuator": 0.25,
            }
        )
        with tempfile.TemporaryDirectory() as tmpdir:
            path = self._write_temp_json(tmpdir, "zero_contact.json", data)
            proc = subprocess.run(
                [sys.executable, str(TOOL_PATH), str(path)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            report = analyser.analyse_result_file(path)

        fc = report["derived_counts"]["foot_contacts"]
        for leg in analyser.LEGS:
            est = fc["per_leg_approximate_step_counts"][leg]
            self.assertEqual(est["approximate_count"], 0)
            self.assertTrue(est["is_approximation"])
            self.assertTrue(est["below_hold_phase_share"])
        self.assertEqual(fc["sum_across_legs_approximate_step_counts"]["approximate_count"], 0)
        for pair_est in fc["pair_sums_approximate_step_counts"].values():
            self.assertEqual(pair_est["approximate_count"], 0)
        self.assertTrue(fc["all_legs_below_hold_phase_share"])
        self.assertTrue(fc["foot_contact_count_mean_consistent"])
        self.assertEqual(report["derived_counts"]["actuator_saturation"]["saturated_steps_approximate"]["approximate_count"], 4250)
        self.assertEqual(report["derived_counts"]["actuator_saturation"]["unsaturated_steps_approximate"]["approximate_count"], 12750)
        self.assertIn("~0 foot-contact-steps (approximation", proc.stdout)

    def test_synthetic_aborted_nan_omits_integer_approximations(self):
        data = _load_recorded_dict()
        data.update(
            {
                "steps_completed": 500,
                "nan_or_inf_state": True,
                "position_at_gait_start_m": None,
                "displacement_xy_m": None,
            }
        )
        report = analyser.analyse_result(data, input_file="aborted.json")
        text = analyser.format_text_report(report)

        fc = report["derived_counts"]["foot_contacts"]
        for leg in analyser.LEGS:
            est = fc["per_leg_approximate_step_counts"][leg]
            self.assertIsNone(est["approximate_count"])
            self.assertIn("nan_or_inf_state is true", est["integer_approximation_unavailable_reason"])
        self.assertIsNone(fc["sum_across_legs_approximate_step_counts"]["approximate_count"])
        self.assertIsNone(report["derived_counts"]["actuator_saturation"]["saturated_steps_approximate"]["approximate_count"])
        self.assertIsNone(report["endpoints"]["height_change_from_gait_start_m"])
        self.assertTrue(report["endpoints"]["displacement_xy_consistent"])
        self.assertIn("integer approximation omitted", text)

    def test_synthetic_non_integer_fraction_reports_unrounded_float_only(self):
        data = _load_recorded_dict()
        data.update(
            {
                "steps_completed": 1000,
                "steps_requested": 1000,
                "cycles": 0,
                "foot_contact_fraction_per_leg": {
                    "FL": 0.123456,
                    "FR": 0.0,
                    "RL": 0.0,
                    "RR": 0.0,
                },
                "foot_contact_count_mean": 0.123456,
                "fraction_steps_with_saturated_actuator": 0.333333,
            }
        )
        report = analyser.analyse_result(data, input_file="non_int_fraction.json")
        text = analyser.format_text_report(report)

        fl_est = report["derived_counts"]["foot_contacts"]["per_leg_approximate_step_counts"]["FL"]
        self.assertIsNone(fl_est["approximate_count"])
        self.assertAlmostEqual(fl_est["raw_product"], 123.456, places=9)
        self.assertIn("outside integer tolerance", fl_est["integer_approximation_unavailable_reason"])

        sat_est = report["derived_counts"]["actuator_saturation"]["saturated_steps_approximate"]
        self.assertIsNone(sat_est["approximate_count"])
        self.assertAlmostEqual(sat_est["raw_product"], 333.333, places=9)
        self.assertIn("unrounded float approximation", text)

    def test_near_integer_settle_time_labeled_rounded_and_not_exact(self):
        data = _load_recorded_dict()
        data["settle_s"] = 0.50000000025
        report = analyser.analyse_result(data, input_file="near_int_settle.json")
        text = analyser.format_text_report(report)

        acc = report["accounting"]
        self.assertEqual(acc["hold_steps"], 1000)
        self.assertEqual(acc["hold_steps_raw"], 0.50000000025 / 0.0005)
        self.assertFalse(acc["hold_steps_exact_integer"])
        self.assertTrue(acc["hold_steps_rounded"])

        self.assertEqual(acc["gait_steps"], 16000)
        self.assertEqual(acc["gait_steps_raw"], 16000.0)
        self.assertTrue(acc["gait_steps_exact_integer"])
        self.assertFalse(acc["gait_steps_rounded"])

        self.assertEqual(acc["expected_steps"], 17000)
        self.assertEqual(acc["expected_steps_raw"], (0.50000000025 / 0.0005) + 16000.0)
        self.assertFalse(acc["expected_steps_exact_integer"])
        self.assertTrue(acc["expected_steps_rounded"])
        self.assertFalse(acc["expected_matches_requested"])
        self.assertFalse(acc["expected_matches_completed"])
        self.assertTrue(acc["completed_matches_requested"])

        sat = report["derived_counts"]["actuator_saturation"]
        self.assertEqual(sat["hold_steps_reference"], 1000)
        self.assertFalse(sat["hold_steps_reference_exact_integer"])
        self.assertTrue(sat["hold_steps_reference_rounded"])
        self.assertTrue(sat["gait_steps_reference_exact_integer"])
        self.assertFalse(sat["gait_steps_reference_rounded"])

        self.assertIn(
            "hold_steps (settle_s / timestep_s): 1,000 (rounded from 1000.0000005)",
            text,
        )
        self.assertIn(
            "gait_steps (cycles * cycle_s / timestep_s): 16,000 (",
            text,
        )
        self.assertIn(
            "expected_steps (hold + gait): 17,000 (rounded from 17000.0000005)",
            text,
        )
        self.assertIn(
            "phase_reference:   hold_steps=1,000 (rounded from 1000.0000005), gait_steps=16,000",
            text,
        )
        self.assertIn(
            "expected==requested=False, expected==completed=False, completed==requested=True",
            text,
        )


class GaitPhaseTest(unittest.TestCase):
    def phase(self, rows, cycle_steps=8, bins=4, gait_start=2, **kw):
        with tempfile.TemporaryDirectory() as tmpdir:
            path = Path(tmpdir) / "steps.jsonl"
            path.write_text("".join(json.dumps({
                "step": step, "time_s": 0.0, "base_height_m": 0.09, "tilt_deg": tilt,
                "foot_contact": {leg: leg in feet for leg in analyser.LEGS},
                "actuator_saturated": sat,
            }) + "\n" for step, tilt, feet, sat in rows), encoding="utf-8")
            return analyser.analyse_gait_phase(path, gait_start, cycle_steps, bins, **kw)

    def test_contact_fractions_by_phase_and_leg_offset(self):
        # Gait starts at step 2; 2 steps per bin. FL down in bin 0 only, FR in bin 2 only.
        rows = [(0, 0, (), False), (1, 0, (), False)]
        for k in range(16):
            bin_ = (k % 8) // 2
            feet = ("FL",) if bin_ == 0 else ("FR",) if bin_ == 2 else ()
            rows.append((2 + k, 0, feet, k % 2 == 0))
        out = self.phase(rows)
        self.assertEqual(out["steps_in_bin"], [4, 4, 4, 4])
        self.assertEqual(out["contact_fraction_by_body_phase_bin"]["FL"], [1, 0, 0, 0])
        self.assertEqual(out["contact_fraction_by_body_phase_bin"]["FR"], [0, 0, 1, 0])
        # FR has offset 0.5, so its own phase bin 0 is body bin 2.
        self.assertEqual(out["contact_fraction_by_leg_phase_bin"]["FR"], [1, 0, 0, 0])
        self.assertEqual(out["contact_fraction_by_leg_phase_bin"]["FL"], [1, 0, 0, 0])
        self.assertEqual(out["gait_saturated_fraction"], 0.5)

    def test_tilt_onset_is_start_of_final_nondecreasing_run(self):
        tilts = [5, 5, 3, 3, 2, 2, 4, 4, 6, 6, 50, 50]  # bin means 5,3,2,4,6,50
        rows = [(2 + k, t, (), True) for k, t in enumerate(tilts)]
        out = self.phase(rows, cycle_steps=8, bins=4)["tilt_monotone_onset"]
        self.assertEqual(out["first_step"], 6)  # bin of mean 2
        self.assertEqual(out["crossing_step"], 12)
        self.assertEqual(out["bins_in_monotone_run"], 4)
        self.assertEqual((out["cycle_index"], out["phase_bin"]), (0, 2))
        self.assertFalse(out["run_reaches_gait_start"])

    def test_no_crossing_gives_no_onset_and_bad_bins_rejected(self):
        rows = [(2 + k, 1, (), False) for k in range(8)]
        self.assertIsNone(self.phase(rows)["tilt_monotone_onset"])
        with self.assertRaises(ValueError):
            self.phase(rows, cycle_steps=8, bins=3)


class PhaseBinsCliTest(unittest.TestCase):
    def test_flag_requires_timeseries_and_emits_gait_phase(self):
        summary = REPO_ROOT / "simulation" / "spawn_height_fix" / "default.json"
        series = REPO_ROOT / "simulation" / "spawn_height_fix" / "default.jsonl"
        bad = subprocess.run([sys.executable, str(TOOL_PATH), str(summary), "--phase-bins", "40"],
                             capture_output=True, text=True)
        self.assertNotEqual(bad.returncode, 0)
        ok = subprocess.run([sys.executable, str(TOOL_PATH), str(summary), "--timeseries", str(series),
                             "--phase-bins", "40", "--format", "json"], capture_output=True, text=True)
        self.assertEqual(ok.returncode, 0, ok.stderr)
        phase = json.loads(ok.stdout)["gait_phase"]
        self.assertEqual(phase["steps_per_bin"], 80)
        self.assertEqual(phase["tilt_monotone_onset"]["crossing_step"], 1773)
        self.assertEqual(phase["gait_saturated_fraction"], 1.0)


class TimeseriesTest(unittest.TestCase):
    def run_analyser(self, samples, output_format="text"):
        summary = _load_recorded_dict()
        summary["settle_s"] = 0.00075  # 1.5 timesteps rounds to two hold steps.
        summary["cycle_s"] = 4 * summary["timestep_s"]
        with tempfile.TemporaryDirectory() as tmpdir:
            summary_path = Path(tmpdir) / "summary.json"
            summary_path.write_text(json.dumps(summary), encoding="utf-8")
            timeseries_path = Path(tmpdir) / "steps.jsonl"
            records = (
                {
                    "step": step,
                    "time_s": (step + 1) * summary["timestep_s"],
                    "base_height_m": height[0] if height else 0.09,
                    "tilt_deg": tilt,
                    "foot_contact": {leg: leg == contact for leg in analyser.LEGS},
                    "actuator_saturated": saturated,
                }
                for step, tilt, contact, saturated, *height in samples
            )
            timeseries_path.write_text(
                "".join(json.dumps(record) + "\n" for record in records), encoding="utf-8"
            )
            return subprocess.run(
                [sys.executable, str(TOOL_PATH), str(summary_path), "--timeseries",
                 str(timeseries_path), "--format", output_format],
                capture_output=True, text=True,
            )

    def test_first_events_and_longest_saturation_streak(self):
        proc = self.run_analyser([
            (0, 45, None, True),
            (1, 46, None, False),
            (2, 90, None, True),
            (3, 91, "RR", True),
            (4, 95, None, True),
            (6, 95, None, True),  # A missing step breaks the streak.
        ], "json")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        observations = json.loads(proc.stdout)["timeseries_observations"]
        self.assertEqual(observations["first_step_tilt_exceeds_45_deg"], 1)
        self.assertEqual(observations["first_step_tilt_exceeds_90_deg"], 3)
        self.assertEqual(observations["first_step_no_foot_contact_after_gait_start"], 2)
        self.assertEqual(observations["longest_actuator_saturation_streak_steps"], 3)
        self.assertIn("assumed to be from the same run, as recorded by the caller",
                      observations["run_assumption"])

    def test_absent_events_and_no_saturation(self):
        proc = self.run_analyser([
            (0, 45, None, False),
            (1, 30, None, False),
            (2, 45, "FR", False),
        ])
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("Tilt exceeds 45 degrees: never", proc.stdout)
        self.assertIn("Tilt exceeds 90 degrees: never", proc.stdout)
        self.assertIn("No foot contact after gait start: never", proc.stdout)
        self.assertIn("Longest actuator saturation streak: 0 steps", proc.stdout)
        self.assertIn("assumed to be from the same run, as recorded by the caller", proc.stdout)
        self.assertIsNone(re.search(r"\b(?:PASS|PASSED|FAIL|FAILED)\b", proc.stdout))

    def test_rejects_restarted_step_indices(self):
        proc = self.run_analyser([(0, 45, None, True), (0, 46, None, True)])
        self.assertEqual(proc.returncode, 1)
        self.assertIn("steps.jsonl:2", proc.stderr)
        self.assertIn("increasing", proc.stderr)

    def test_contact_onset_and_first_cycle_boundaries(self):
        proc = self.run_analyser([
            (0, 0, "FL", False, 0.12),
            (1, 0, "RL", False, 0.11),
            (2, 45, None, False, 0.10),  # First gait-controlled sample.
            (3, 46, None, False, 0.13),
            (4, 90, None, False, 0.07),
            (5, 91, None, False, 0.08),  # Final sample of first cycle.
            (6, 100, "RR", False, 0.01),  # Later contact and lower height.
        ], "json")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        onset = json.loads(proc.stdout)["timeseries_observations"]["contact_onset"]
        self.assertEqual(onset["gait_start"], {
            "step": 2, "time_s": 0.0015, "base_height_m": 0.10,
        })
        self.assertEqual(onset["first_tilt_crossings"]["45"]["base_height_m"], 0.13)
        self.assertEqual(onset["first_tilt_crossings"]["90"]["base_height_m"], 0.08)
        self.assertEqual(onset["first_gait_cycle"], {
            "steps_expected": 4,
            "steps_recorded": 4,
            "min_base_height_m": 0.07,
            "max_base_height_m": 0.13,
            "end": {"step": 5, "time_s": 0.003, "base_height_m": 0.08},
        })
        self.assertEqual(onset["last_foot_contact"]["step"], 6)
        self.assertEqual(onset["gait_steps_with_foot_contact"], 1)
        self.assertAlmostEqual(onset["hold"]["height_change_m"], -0.01)
        self.assertTrue(onset["hold"]["height_decreasing_at_end"])

    def test_contact_onset_with_partial_cycle_and_no_contact(self):
        proc = self.run_analyser([
            (0, 0, None, False, 0.09),
            (1, 0, None, False, 0.10),
            (3, 20, None, False, 0.11),  # Gait-start sample is missing.
        ], "json")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        onset = json.loads(proc.stdout)["timeseries_observations"]["contact_onset"]
        self.assertIsNone(onset["gait_start"])
        self.assertIsNone(onset["first_tilt_crossings"]["45"])
        self.assertIsNone(onset["first_tilt_crossings"]["90"])
        self.assertIsNone(onset["last_foot_contact"])
        self.assertEqual(onset["gait_steps_with_foot_contact"], 0)
        self.assertEqual(onset["first_gait_cycle"]["steps_recorded"], 1)
        self.assertIsNone(onset["first_gait_cycle"]["end"])
        self.assertFalse(onset["hold"]["height_decreasing_at_end"])

    def test_contact_onset_requires_finite_height(self):
        proc = self.run_analyser([(0, 0, None, False, float("nan"))])
        self.assertEqual(proc.returncode, 1)
        self.assertIn("steps.jsonl:1", proc.stderr)
        self.assertIn("base_height_m", proc.stderr)


class ValidationAndBoundariesTest(unittest.TestCase):
    def test_missing_required_field_fails_explicitly(self):
        data = _load_recorded_dict()
        del data["final_tilt_deg"]
        with tempfile.TemporaryDirectory() as tmpdir:
            path = Path(tmpdir) / "missing.json"
            path.write_text(json.dumps(data), encoding="utf-8")
            proc = subprocess.run(
                [sys.executable, str(TOOL_PATH), str(path)],
                capture_output=True,
                text=True,
            )
        self.assertEqual(proc.returncode, 1)
        self.assertIn("final_tilt_deg", proc.stderr)

    def test_wrong_field_type_fails_explicitly(self):
        data = _load_recorded_dict()
        data["steps_completed"] = True  # bool must not be accepted as int
        with self.assertRaisesRegex(ValueError, "steps_completed"):
            analyser.validate_result_schema(data)

    def test_nonexistent_file_exits_nonzero(self):
        proc = subprocess.run(
            [sys.executable, str(TOOL_PATH), "/nonexistent/path/result.json"],
            capture_output=True,
            text=True,
        )
        self.assertEqual(proc.returncode, 1)
        self.assertIn("ERROR:", proc.stderr)

    def test_rejects_multiple_input_files(self):
        proc = subprocess.run(
            [sys.executable, str(TOOL_PATH), str(RECORDED_RESULT), str(RECORDED_RESULT)],
            capture_output=True,
            text=True,
        )
        self.assertNotEqual(proc.returncode, 0)

    def test_analyser_imports_no_simulation_or_subprocess_modules(self):
        tree = ast.parse(TOOL_PATH.read_text(encoding="utf-8"))
        imported: set[str] = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    imported.add(alias.name.split(".")[0])
            elif isinstance(node, ast.ImportFrom) and node.module:
                imported.add(node.module.split(".")[0])
        for forbidden in ("mujoco", "subprocess", "ctypes"):
            self.assertNotIn(forbidden, imported)


if __name__ == "__main__":
    unittest.main()
