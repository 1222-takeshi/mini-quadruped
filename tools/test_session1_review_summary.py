#!/usr/bin/env python3
"""Synthetic CLI tests for the read-only Session 1 review."""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from session1_recorder import STEPS, OPTIONAL, apply_m

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = (
    "tools/session1_review_summary.py",
    "tools/session1_recorder.py",
    "cad/apply_measurements.py",
)


class ReviewSummaryTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        for name in SCRIPTS:
            path = self.root / name
            path.parent.mkdir(exist_ok=True)
            shutil.copyfile(ROOT / name, path)
        self.parts = self.root / "cad/make_parts.py"
        self.parts.write_text("raise RuntimeError('CAD executed')\n"
                              "SERVO_L, SERVO_W, SERVO_H = 23, 12, 31  # synthetic\n")
        self.record = self.root / "session1_record"

    def write(self, name, text):
        self.record.mkdir(exist_ok=True)
        (self.record / name).write_text(text, encoding="utf-8")

    def snapshot(self):
        return {p.relative_to(self.root): p.read_bytes() if p.is_file() else None
                for p in self.root.rglob("*")}

    def cli(self, *args):
        before = self.snapshot()
        env = os.environ.copy()
        env.pop("PYTHONDONTWRITEBYTECODE", None)
        result = subprocess.run([sys.executable, SCRIPTS[0], *args], cwd=self.root,
                                stdin=subprocess.DEVNULL, capture_output=True, text=True, env=env)
        self.assertEqual(before, self.snapshot())
        return result

    def test_partial_record_keeps_flags_and_reports_live_signed_deltas(self):
        self.write("measurements.json", '{"servo_body_l": 24, "servo_body_w": 11, '
                  '"servo_body_h": 31, "battery_l": 75}')
        self.write("session_notes.json", '{"answers": {"servos_healthy": 7, '
                  '"horns_screws_complete": false, "hazard_seen": true, "servo_lead_length_mm": 130}}')
        result = self.cli("--dir", str(self.record))
        self.assertEqual((result.returncode, result.stderr), (2, ""))
        missing = next(line for line in result.stdout.splitlines() if line.startswith("Missing: "))
        self.assertIn("servo_count", missing)
        self.assertNotIn("session_note", missing)
        self.assertNotIn("servo_body_l", missing)
        for line in ("FLAG: STOP: only 7 healthy servos", "FLAG: STOP: horns/screws missing",
                     "FLAG: STOP: smell/heat/damaged battery/brown-out",
                     "servo_body_l: 24 mm (CAD SERVO_L: 23 mm, delta +1 mm)",
                     "servo_body_w: 11 mm (CAD SERVO_W: 12 mm, delta -1 mm)",
                     "servo_body_h: 31 mm (CAD SERVO_H: 31 mm, delta +0 mm)",
                     "battery_l: 75 mm (no mapped CAD default)",
                     "servo_lead_length_mm: 130 mm (no mapped CAD default)"):
            self.assertIn(line, result.stdout)
        self.parts.write_text("SERVO_L = 24\nSERVO_W = 11\nSERVO_H = 31\n")
        self.assertIn("CAD SERVO_L: 24 mm, delta +0 mm", self.cli().stdout)

    def test_complete_record_reports_flags_without_an_apply_command(self):
        values = {"int": 7, "yn": True, "usb": "CH340", "text": "synthetic", "pos": 1}
        answers = {key: values[kind] for key, kind, _ in STEPS
                   if key not in OPTIONAL and kind not in ("mm", "mm3")}
        self.write("session_notes.json", json.dumps({"answers": answers}))
        self.write("measurements.json", json.dumps({k: sum(bounds) / 2
                                                    for k, bounds in apply_m.RANGES.items()}))
        result = self.cli()
        self.assertEqual((result.returncode, result.stderr), (0, ""))
        self.assertIn("Missing: none", result.stdout)
        self.assertIn("FLAG: STOP:", result.stdout)
        self.assertNotIn("Next (", result.stdout)

    def test_absent_record_is_incomplete_and_creates_nothing(self):
        result = self.cli()
        self.assertEqual((result.returncode, result.stderr), (2, ""))
        self.assertIn("Measured dimensions: none", result.stdout)
        self.assertFalse(self.record.exists())

    def test_malformed_records_have_file_and_reason(self):
        for name, contents, reason in (
            ("session_notes.json", '{"answers": {"hazard_seen": "yes"}}', "hazard_seen"),
            ("measurements.json", '{"servo_body_l": 22, "servo_body_l": 23}', "duplicate JSON key"),
            ("measurements.json", '{"servo_body_l": true}', "expected a finite number"),
            ("measurements.json", '{"servo_body_l": ' + "9" * 400 + "}", "expected a finite number"),
        ):
            with self.subTest(name=name, reason=reason):
                self.write(name, contents)
                result = self.cli()
                self.assertEqual((result.returncode, result.stdout), (1, ""))
                self.assertIn(name, result.stderr)
                self.assertIn(reason, result.stderr)
                self.assertNotIn("Traceback", result.stderr)
                (self.record / name).unlink()


if __name__ == "__main__":
    unittest.main()
