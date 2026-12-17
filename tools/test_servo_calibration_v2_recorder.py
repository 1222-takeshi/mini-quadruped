#!/usr/bin/env python3
"""Host tests for the synthetic calibration v2 recorder (mock transport; no hardware)."""

import contextlib
import io
import json
import subprocess
import sys
import tempfile
import unittest
from decimal import Decimal
from pathlib import Path
from unittest.mock import Mock

import servo_calibration_recorder as v1
import servo_calibration_v2_preview as preview
import servo_calibration_v2_recorder as rec

EXACT = "125.80000000000000000000000000000001"


class RecorderV2Test(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name) / "cal"
        self.path = self.dir / v1.RECORD_FILE
        self.lines = []

    def preview(self, status):
        result = subprocess.run([sys.executable, preview.__file__, "--dir", str(self.dir)],
                                capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, status, result.stdout + result.stderr)
        return result.stdout

    def check(self):
        out = []
        with contextlib.redirect_stderr(io.StringIO()):
            return rec.main(["--dir", str(self.dir), "--check"], out=out.append), out

    def test_saved_synthetic_record_is_exact_checked_and_previewed(self):
        self.dir.mkdir()
        self.assertEqual(self.check()[0], 2)
        data = rec.load(self.path)
        for leg, joint, ch, cmd in v1.JOINTS:
            ok = {"expected": "", "command": "", "reply": "", "status": "ok"}
            data["channels"][f"{leg}_{joint}"] = {
                "channel": ch, "leg": leg, "joint": joint, "horn_fit": True,
                "commands": {step: ok for step in v1.COMMAND_STEPS},
                "direction": "+1", "neutral_cmd_deg": Decimal(str(cmd)), "safe_range": "unknown"}
        data["channels"]["RR_knee"]["neutral_cmd_deg"] = None
        rec.save(self.path, data)
        code, out = self.check()
        self.assertEqual((code, out[1]), (2, "Missing: RR_knee:neutral_cmd_deg"))
        self.preview(2)
        data = rec.load(self.path)
        data["channels"]["RR_knee"]["neutral_cmd_deg"] = Decimal(EXACT)
        rec.save(self.path, data)
        self.assertIn(f'"neutral_cmd_deg": {EXACT}', self.path.read_text(encoding="utf-8"))
        self.assertEqual(rec.load(self.path), data)
        self.assertEqual(self.check()[0], 0)
        out = self.preview(0)
        self.assertIn("-24.99999999999999999999999999999999}", out)
        self.assertIn("require a firmware change", out)
        self.assertEqual(list(self.dir.iterdir()), [self.path])

    def test_invalid_records_are_refused_untouched(self):
        valid = {"schema": preview.SCHEMA, "transport": "mock", "channels": {},
                 "reference": {"formula": preview.REFERENCE["formula"], "unit": "servo_deg",
                               "servo_center": 90.0, "neutral_joint_deg": {"hip": -33.5, "knee": 60.8}}}
        row = {"channel": 0, "leg": "FL", "joint": "hip"}
        cases = [
            json.dumps(dict(valid, schema=v1.SCHEMA)),
            json.dumps(dict(valid, transport="serial")),
            json.dumps(valid).replace("60.8", "60.81"),
            json.dumps(dict(valid, channels={"FL_hip": dict(row, offset="+3")})),
            json.dumps(dict(valid, channels={"FL_hip": dict(row, neutral_cmd_deg=True)})),
            json.dumps(dict(valid, channels={"FL_hip": dict(row, neutral_cmd_deg="125")})),
            json.dumps(dict(valid, channels={"FL_hip": dict(row, neutral_cmd_deg=float("nan"))})),
            json.dumps(valid).replace('"unit"', '"unit": "x", "unit"'),
        ]
        self.dir.mkdir()
        for raw in cases:
            with self.subTest(raw=raw):
                self.path.write_text(raw, encoding="utf-8")
                stderr = io.StringIO()
                with contextlib.redirect_stderr(stderr):
                    code = rec.main(["--dir", str(self.dir), "--check"], out=Mock())
                self.assertEqual(code, 1)
                self.assertIn(str(self.path), stderr.getvalue())
                self.assertEqual(self.path.read_text(encoding="utf-8"), raw)
                self.assertEqual(list(self.dir.iterdir()), [self.path])

if __name__ == "__main__":
    unittest.main()
