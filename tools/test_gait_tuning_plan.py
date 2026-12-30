#!/usr/bin/env python3
"""Guards for session_plans/gait_tuning.json (observation-only gait plan)."""

from __future__ import annotations

import re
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
PLAN = ROOT / "session_plans" / "gait_tuning.json"
ALLOWED = {"n", "c", "s", "g", "p", "u", "i", "?"}


class GaitTuningPlanTest(unittest.TestCase):
    def setUp(self):
        self.plan = sr.load_plan(PLAN)

    def _steps(self):
        for stage in self.plan["stages"]:
            if stage["type"] == "serial_commands":
                yield from stage["steps"]

    def test_only_existing_firmware_commands(self):
        for step in self._steps():
            self.assertIn(step["command"].split()[0], ALLOWED, step["id"])

    def test_u_commands_within_firmware_ranges(self):
        duties = []
        for step in self._steps():
            if step["command"].startswith("u "):
                stride, duty, turn = map(float, step["command"].split()[1:])
                self.assertTrue(10 <= stride <= 60 and 0.4 <= duty <= 0.75)
                self.assertTrue(-0.6 <= turn <= 0.6)
                duties.append(duty)
        self.assertEqual(duties, [0.60, 0.65, 0.60])

    def test_every_gait_start_is_followed_by_stop(self):
        state = False
        for step in self._steps():
            if step["command"] == "g":
                state = not state
            elif step["command"] in ("n", "c") or step["command"].startswith("s "):
                state = False
        self.assertFalse(state)

    def test_observation_only(self):
        required = {f["key"]: f["source"] for f in self.plan["required_fields"]}
        for stage in self.plan["stages"]:
            for cap in stage.get("captures", []):
                self.assertEqual(required[cap["key"]], "operator_note")
                self.assertIsNone(cap["dry_run_value"])
        text = PLAN.read_text(encoding="utf-8").lower()
        self.assertIsNone(re.search(r"pass/fail criteria", text.replace("no numeric pass/fail criteria", "")))
        self.assertIn("already stands", text)

    def test_dry_run_rehearsal(self):
        with tempfile.TemporaryDirectory() as out:
            r = subprocess.run(
                [sys.executable, str(TOOLS_DIR / "session_runner.py"), str(PLAN),
                 "--dry-run", "--output-dir", out],
                capture_output=True, text=True,
            )
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)


if __name__ == "__main__":
    unittest.main()
