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
from nano_serial_mock import MockNano

EXACT = "125.80000000000000000000000000000001"


def answers(neutrals, directions=None):
    out = []
    for i, neutral in enumerate(neutrals):
        out += ["", (directions or ["+1"] * 8)[i], neutral, "", ""]
    return out


def defaults():
    return [str(cmd) for _, _, _, cmd in v1.JOINTS]


class Feed:
    def __init__(self, items):
        self.items, self.prompts = list(items), []

    def __call__(self, prompt):
        self.prompts.append(prompt)
        if not self.items:
            raise EOFError
        return self.items.pop(0)


class RecorderV2Test(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name) / "cal"
        self.path = self.dir / v1.RECORD_FILE
        self.lines = []

    def record(self, items):
        nano = MockNano(timeout=0, sleep=lambda _: None)
        nano.write = Mock(wraps=nano.write)
        feed = Feed(items)
        return rec.run(self.dir, nano, feed, self.lines.append), feed, nano

    def preview(self, status):
        result = subprocess.run([sys.executable, preview.__file__, "--dir", str(self.dir)],
                                capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, status, result.stdout + result.stderr)
        return result.stdout

    def check(self):
        out = []
        with contextlib.redirect_stderr(io.StringIO()):
            return rec.main(["--dir", str(self.dir), "--check"], out=out.append), out

    def test_complete_record_passes_preview_with_exact_numbers(self):
        neutrals = defaults()
        neutrals[0], neutrals[7] = "123.5", EXACT
        directions = ["-1"] + ["+1"] * 7
        code, feed, nano = self.record(answers(neutrals, directions))
        self.assertEqual(code, 0)
        self.assertEqual(len(feed.prompts), 8 * 5)
        sent = [c.args[0] for c in nano.write.call_args_list]
        expected = []
        for ch in range(8):
            lo, hi = ("36.5", "76.5") if ch % 2 == 0 else ("105.8", "145.8")
            expected.extend((f"s {ch} 90\n".encode("ascii"), b"n\n",
                             f"s {ch} {lo}\n".encode("ascii"), f"s {ch} {hi}\n".encode("ascii")))
        self.assertEqual(sent, expected)
        raw = self.path.read_text(encoding="utf-8")
        self.assertIn(f'"neutral_cmd_deg": {EXACT}', raw)
        data = json.loads(raw)
        self.assertEqual(data["schema"], preview.SCHEMA)
        self.assertEqual(data["transport"], "mock")
        for row in data["channels"].values():
            self.assertNotIn("offset", row)
            self.assertEqual(row["offset_note"], "unknown")
        self.assertEqual(self.check()[0], 0)
        out = self.preview(0)
        self.assertIn("dir -1, joint -33.5 deg, offset 0.0 deg", out)
        self.assertIn("-24.99999999999999999999999999999999}", out)
        self.assertIn("KNEE_OFFSET[4] = {", out)

    def test_numeric_prompt(self):
        for text, value in (("125.8", Decimal("125.8")), ("-25", Decimal("-25")),
                            ("1e1", Decimal("10")), ("", None), ("unknown", None)):
            with self.subTest(text=text):
                self.assertEqual(rec._prompt("neutral_cmd_deg", "FL_hip", 0, "hip",
                                             Feed([text]), self.lines.append), value)
        for text in ("abc", "nan", "inf", "-Infinity", "+5", ".5", "0x10", "1_000", "١٢٣"):
            with self.subTest(text=text):
                feed = Feed([text, "skip"])
                self.assertIs(rec._prompt("neutral_cmd_deg", "FL_hip", 0, "hip",
                                          feed, self.lines.append), v1._SKIP)
                self.assertEqual(len(feed.prompts), 2)

    def test_quit_resume_and_unknown_direction(self):
        first = ["", "unknown", "note", "", "", "+1", "quit"]
        code, feed, _ = self.record(first)
        self.assertEqual(code, 2)
        self.assertEqual(len(feed.prompts), 7)  # neutral is not asked without a direction
        code, out = self.check()
        self.assertEqual(code, 2)
        missing = out[1]
        for step in ("FL_hip:direction", "FL_hip:neutral_cmd_deg", "FL_knee:neutral_cmd_deg"):
            self.assertIn(step, missing)
        data = json.loads(self.path.read_text(encoding="utf-8"))
        data["channels"]["FL_hip"]["extra"] = {"keep": [1, 2]}
        self.path.write_text(json.dumps(data), encoding="utf-8")
        resume = ["-1", "123.5", EXACT, "", ""] + answers(defaults()[2:])
        code, feed, nano = self.record(resume)
        self.assertEqual(code, 0, self.lines)
        self.assertEqual(nano.write.call_count, 4 * 6)  # completed channels send nothing
        data = json.loads(self.path.read_text(encoding="utf-8"))
        self.assertEqual(data["channels"]["FL_hip"]["extra"], {"keep": [1, 2]})
        self.assertEqual(data["channels"]["FL_hip"]["offset_note"], "note")
        self.preview(0)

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
        self.assertIn("KNEE_OFFSET[4] = {", out)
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
            for flags in ([], ["--check"]):
                with self.subTest(raw=raw, flags=flags):
                    self.path.write_text(raw, encoding="utf-8")
                    stderr, prompt = io.StringIO(), Mock()
                    with contextlib.redirect_stderr(stderr):
                        code = rec.main(["--dir", str(self.dir), *flags], input_fn=prompt, out=Mock())
                    self.assertEqual(code, 1)
                    self.assertIn(str(self.path), stderr.getvalue())
                    prompt.assert_not_called()
                    self.assertEqual(self.path.read_text(encoding="utf-8"), raw)
                    self.assertEqual(list(self.dir.iterdir()), [self.path])

if __name__ == "__main__":
    unittest.main()
