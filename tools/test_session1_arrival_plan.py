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
            missing_md = (out_dir / "missing_data.md").read_text(encoding="utf-8")
            summary = json.loads((out_dir / "summary.json").read_text(encoding="utf-8"))
            summary_md = (out_dir / "summary.md").read_text(encoding="utf-8")
        expected = _unmeasured_measured_slots()
        self.assertEqual(missing["physical_required_total"], len(expected))
        self.assertEqual(missing["physical_captured_count"], 0)
        self.assertEqual(missing["physical_missing_count"], len(expected))
        self.assertEqual(set(missing["physical_missing_keys"]), expected)
        self.assertTrue(expected <= set(missing["missing_keys"]))
        # Serial captures from the mock are still recorded.
        self.assertIn("pca9685_boot_status", missing["captured_keys"])

        # Physical fields are grouped first in missing_data.md, ahead of operator notes.
        self.assertIn(f"- Physical fields still needed: {len(expected)}/{len(expected)}", missing_md)
        self.assertLess(
            missing_md.index(f"### Physical fields still needed ({len(expected)})"),
            missing_md.index("### Other missing fields (2)"),
        )

        # Summary and stdout state the single next action and missing physical fields.
        self.assertEqual(set(summary["missing_physical_fields"]), expected)
        self.assertIn("--port <port> --i-understand-real-hardware", summary["next_action"])
        self.assertIn(f"{len(expected)} missing physical field(s)", summary["next_action"])
        self.assertIn("## Next Action", summary_md)
        self.assertIn(summary["next_action"], summary_md)
        self.assertIn(f"Physical fields still needed ({len(expected)}):", res.stdout)
        self.assertIn(f"Next action: {summary['next_action']}", res.stdout)

    def test_serial_stage_title_not_hardcoded_to_dry_run_only(self):
        plan = sr.load_plan(PLAN)
        serial_stages = [s for s in plan["stages"] if s["type"] == "serial_commands"]
        self.assertEqual(len(serial_stages), 1)
        self.assertNotIn("(dry-run against mock)", serial_stages[0]["title"])

    def test_session_runner_doc_has_session_kit_commands(self):
        doc = (ROOT / "docs" / "SESSION_RUNNER.md").read_text(encoding="utf-8")
        self.assertIn("## Session kit", doc)
        self.assertIn(
            "python3 tools/session_runner.py session_plans/session1_arrival_inspection.json "
            "--dry-run --output-dir session1_arrival_rehearsal",
            doc,
        )
        self.assertIn(
            "python3 tools/session_runner.py session_plans/session1_arrival_inspection.json "
            "--port <port> --i-understand-real-hardware --output-dir session1_arrival",
            doc,
        )


if __name__ == "__main__":
    unittest.main()
