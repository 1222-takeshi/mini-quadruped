#!/usr/bin/env python3
"""Host tests for the read-only synthetic calibration v2 preview."""

import json
import subprocess
import sys
import tempfile
import unittest
from fractions import Fraction
from pathlib import Path

import servo_calibration_recorder as recorder
import servo_calibration_v2_preview as preview


def record():
    channels = {
        f"{leg}_{joint}": {"channel": ch, "leg": leg, "joint": joint,
                           "direction": "+1", "neutral_cmd_deg": neutral}
        for leg, joint, ch, neutral in recorder.JOINTS
    }
    channels["FL_hip"].update(direction="-1", neutral_cmd_deg=123.5, offset_note="about +3 deg")
    return {"schema": preview.SCHEMA, "transport": "mock", "channels": channels, "reference": {
        "formula": "servo_deg = servo_center + dir * joint_deg + offset",
        "unit": "servo_deg", "servo_center": 90.0, "neutral_joint_deg": {"hip": -33.5, "knee": 60.8},
    }}


class PreviewTest(unittest.TestCase):
    def run_preview(self, data, status, tool=preview):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / recorder.RECORD_FILE
            raw = (data if isinstance(data, str) else json.dumps(data)).encode()
            path.write_bytes(raw)
            result = subprocess.run([sys.executable, tool.__file__, "--dir", directory],
                                    capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, status, result.stdout + result.stderr)
            self.assertEqual(path.read_bytes(), raw)
            self.assertEqual(list(path.parent.iterdir()), [path])
            return result.stdout, result.stderr

    def test_default_offsets_and_reversed_hip(self):
        out, _ = self.run_preview(record(), 0)
        self.assertIn("neutral 123.5 deg, center 90 deg, dir -1, joint -33.5 deg, offset 0.0 deg", out)
        self.assertIn("hip_offset = {0.0, 0.0, 0.0, 0.0}", out)
        self.assertIn("knee_offset = {-25.0, -25.0, -25.0, -25.0}", out)
        self.assertIn("KNEE_OFFSET[4] = {-25.0, -25.0, -25.0, -25.0}", out)
        self.assertIn("delta from default 0.0 deg", out)
        self.assertIn("Hardware calibration and safe ranges are unverified", out)

    def test_distinct_knees_preserve_order_and_precision(self):
        data = record()
        data["channels"]["FL_knee"]["neutral_cmd_deg"] = 126.8
        data["channels"]["FR_knee"]["neutral_cmd_deg"] = 124.8
        data["channels"]["RR_knee"]["neutral_cmd_deg"] = "PRECISE"
        raw = json.dumps(data).replace('"PRECISE"', "125.80000000000000000000000000000001")
        out, _ = self.run_preview(raw, 0)
        offsets = "{-24.0, -26.0, -25.0, -24.99999999999999999999999999999999}"
        self.assertIn(f"knee_offset = {offsets}", out)
        self.assertIn(f"KNEE_OFFSET[4] = {offsets}", out)

    def test_reversed_knee_round_trips(self):
        data = record()
        for leg in ("FL", "FR", "RL", "RR"):
            data["channels"][f"{leg}_knee"]["neutral_cmd_deg"] = 150.8
        data["channels"]["RR_knee"].update(direction="-1", neutral_cmd_deg=29.2)
        out, _ = self.run_preview(data, 0)
        self.assertIn("KNEE_OFFSET[4] = {0.0, 0.0, 0.0, 0.0}", out)
        knee_array = out.split("knee_offset = {")[1].split("}")[0]
        offsets = knee_array.split(", ")
        self.assertEqual(len(offsets), 4)
        for leg, offset in zip(("FL", "FR", "RL", "RR"), offsets):
            row = data["channels"][f"{leg}_knee"]
            command = 90 + int(row["direction"]) * Fraction("60.8") + Fraction(offset)
            self.assertEqual(command, Fraction(str(row["neutral_cmd_deg"])))

    def test_clamp_boundaries(self):
        for cmd, status in ((20, 0), (160, 0), (19.99, 2), (160.01, 2), (-1, 2), (181, 2)):
            with self.subTest(cmd=cmd):
                data = record()
                data["channels"]["FL_hip"]["neutral_cmd_deg"] = cmd
                out, _ = self.run_preview(data, status)
                self.assertEqual("would be silently clamped by setServoAngle()" in out, status == 2)
                self.assertEqual("hip_offset =" in out, status == 0)

    def test_invalid_or_incomplete_channels(self):
        for fields, message in (
            ({"neutral_cmd_deg": None}, "incomplete"),
            ({"neutral_cmd_deg": True}, "JSON number or null"),
            ({"neutral_cmd_deg": "123.5"}, "JSON number or null"),
            ({"neutral_cmd_deg": []}, "JSON number or null"),
            ({"direction": -1}, "direction must be"),
            ({"channel": False}, "channel identity mismatch"),
            ({"offset": "about +3 deg"}, "legacy offset field"),
        ):
            with self.subTest(fields=fields):
                data = record()
                data["channels"]["FL_hip"].update(fields)
                out, _ = self.run_preview(data, 2)
                self.assertIn(message, out)
                self.assertNotIn("hip_offset =", out)

    def test_reference_schema_and_strict_json(self):
        data = record()
        data["reference"]["neutral_joint_deg"]["knee"] = 60.81
        self.assertIn("Stale record", self.run_preview(data, 2)[0])
        for value in (float("nan"), float("inf"), -float("inf")):
            data["channels"]["FL_hip"]["neutral_cmd_deg"] = value
            self.assertIn("non-finite JSON number", self.run_preview(data, 1)[1])
        raw = json.dumps(record()).replace('"channel": 0', '"channel": 0, "channel": 1')
        self.assertIn("duplicate JSON key", self.run_preview(raw, 1)[1])
        for schema in (recorder.SCHEMA, "servo-calibration-record/3"):
            self.assertIn("expected schema", self.run_preview(dict(record(), schema=schema), 1)[1])
        self.assertIn("not a calibration record file", self.run_preview(record(), 1, recorder)[1])


if __name__ == "__main__":
    unittest.main()
