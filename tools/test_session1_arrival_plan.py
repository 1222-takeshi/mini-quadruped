#!/usr/bin/env python3
"""Validator tests for session_plans/session1_arrival_inspection.json."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import session_runner as sr  # noqa: E402

ROOT = TOOLS_DIR.parent
PLAN = ROOT / "session_plans" / "session1_arrival_inspection.json"
PROFILE = ROOT / "profile" / "mini_quadruped_profile.json"


def _unmeasured_measured_slots() -> set[str]:
    profile = json.loads(PROFILE.read_text(encoding="utf-8"))
    return {
        key
        for key, slot in profile["geometry"]["measured"].items()
        if slot["status"] == "unmeasured"
    }


class ArrivalPlanTest(unittest.TestCase):
    def test_plan_loads_and_validates(self):
        plan = sr.load_plan(PLAN)
        self.assertEqual(plan["name"], "session1_arrival_inspection")
        self.assertEqual(plan["stages"][0]["type"], "preflight")
        self.assertEqual(
            set(plan["stages"][0]["checks"]), set(sr.MANDATORY_PREFLIGHT_CHECKS)
        )

    def test_physical_keys_match_profile_unmeasured_slots(self):
        plan = sr.load_plan(PLAN)
        physical = {
            f["key"] for f in plan["required_fields"] if f["source"] == "physical_action"
        }
        self.assertEqual(physical, _unmeasured_measured_slots())

    def test_physical_captures_only_for_required_physical_fields(self):
        plan = sr.load_plan(PLAN)
        required = {f["key"]: f["source"] for f in plan["required_fields"]}
        for stage in plan["stages"]:
            for cap in stage.get("captures", []):
                self.assertIn(cap["key"], required)
                # Simulated values must never be offered as evidence.
                self.assertIsNone(cap.get("dry_run_value"))

    def test_serial_stage_uses_only_help_and_status(self):
        plan = sr.load_plan(PLAN)
        commands = [
            step["command"]
            for stage in plan["stages"]
            if stage["type"] == "serial_commands"
            for step in stage["steps"]
        ]
        self.assertEqual(commands, ["?", "i"])

    def test_dry_run_completes_with_all_physical_fields_missing(self):
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "run"
            res = subprocess.run(
                [
                    sys.executable,
                    str(TOOLS_DIR / "session_runner.py"),
                    str(PLAN),
                    "--dry-run",
                    "--output-dir",
                    str(out_dir),
                ],
                cwd=ROOT,
                capture_output=True,
                text=True,
            )
            self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
            missing = json.loads((out_dir / "missing_data.json").read_text(encoding="utf-8"))
        expected = _unmeasured_measured_slots()
        self.assertEqual(missing["physical_required_total"], len(expected))
        self.assertEqual(missing["physical_captured_count"], 0)
        self.assertEqual(missing["physical_missing_count"], len(expected))
        self.assertTrue(expected <= set(missing["missing_keys"]))
        # Serial captures from the mock are still recorded.
        self.assertIn("pca9685_boot_status", missing["captured_keys"])


if __name__ == "__main__":
    unittest.main()
