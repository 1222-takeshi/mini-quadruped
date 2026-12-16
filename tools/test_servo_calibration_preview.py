#!/usr/bin/env python3
"""Tests for tools/servo_calibration_preview.py (read-only; mock records only)."""
import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import servo_calibration_preview as preview  # noqa: E402
import servo_calibration_recorder as rec  # noqa: E402


def make_record(directions=None, offsets=None):
    channels = {}
    for i, (leg, joint, ch, _) in enumerate(rec.JOINTS):
        channels[f"{leg}_{joint}"] = {
            "channel": ch, "leg": leg, "joint": joint, "commands": {},
            "horn_fit": True, "direction": (directions or ["+1"] * 8)[i],
            "offset": (offsets or ["unknown"] * 8)[i], "safe_range": "unknown"}
    return {"schema": rec.SCHEMA, "transport": "mock", "channels": channels}


class PreviewTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self._tmp.name)
        self.path = self.dir / rec.RECORD_FILE

    def tearDown(self):
        self._tmp.cleanup()

    def run_main(self, data=None):
        if data is not None:
            self.path.write_text(json.dumps(data), encoding="utf-8")
        before = self.path.read_bytes() if self.path.exists() else None
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = preview.main(["--dir", str(self.dir)])
        after = self.path.read_bytes() if self.path.exists() else None
        self.assertEqual(before, after, "preview must not modify the record")
        self.assertEqual([p.name for p in self.dir.iterdir()],
                         [rec.RECORD_FILE] if before is not None else [])
        return code, out.getvalue(), err.getvalue()

    def test_directions_proposed_and_offsets_not_invented(self):
        # JOINTS order: FL hip, FL knee, FR hip, FR knee, ...
        dirs = ["+1", "-1", "+1", "+1", "-1", "+1", "+1", "-1"]
        code, out, _ = self.run_main(make_record(dirs, ["2 deg low"] + ["unknown"] * 7))
        self.assertEqual(code, 2)
        self.assertIn("hip_dir = {+1, +1, -1, +1}", out)
        self.assertIn("KNEE_DIR[4] = {-1, +1, +1, -1}", out)
        self.assertIn("'2 deg low'", out)
        self.assertIn("Offset preview unavailable", out)
        self.assertNotIn("hip_offset =", out)
        self.assertIn("Mock data only", out)

    def test_unknown_direction_blocks_direction_preview(self):
        code, out, _ = self.run_main(make_record(["unknown"] + ["+1"] * 7))
        self.assertEqual(code, 2)
        self.assertIn("Direction preview unavailable", out)
        self.assertIn("FL_hip: direction must be +1 or -1", out)
        self.assertNotIn("hip_dir =", out)

    def test_missing_channel_and_identity_mismatch(self):
        data = make_record()
        del data["channels"]["RR_knee"]
        data["channels"]["FL_hip"]["channel"] = 5
        data["channels"]["extra"] = {}
        code, out, _ = self.run_main(data)
        self.assertEqual(code, 2)
        self.assertIn("RR_knee: missing channel", out)
        self.assertIn("FL_hip: channel identity mismatch", out)
        self.assertIn("Unexpected channel key 'extra'", out)
        self.assertNotIn("hip_dir =", out)

    def test_missing_and_invalid_offset_notes(self):
        data = make_record()
        data["channels"]["FL_hip"]["offset"] = None
        data["channels"]["FR_hip"]["offset"] = 3
        _, out, _ = self.run_main(data)
        self.assertIn("FL_hip: missing offset note.", out)
        self.assertIn("FR_hip: invalid offset note", out)

    def test_missing_record_is_error_and_not_created(self):
        code, out, err = self.run_main()
        self.assertEqual(code, 1)
        self.assertIn("calibration record not found", err)
        self.assertEqual(out, "")

    def test_malformed_record_is_error(self):
        self.path.write_text("{not json", encoding="utf-8")
        code, _, err = self.run_main()
        self.assertEqual(code, 1)
        self.assertIn("failed to load", err)


if __name__ == "__main__":
    unittest.main()
