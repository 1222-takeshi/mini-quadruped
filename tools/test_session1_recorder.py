#!/usr/bin/env python3
"""Non-interactive tests for tools/session1_recorder.py (stdin is mocked; no hardware)."""
import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import session1_recorder as rec  # noqa: E402

apply_m = rec.apply_m
SAMPLE = rec.REPO / "cad" / "measurements_sample.json"

NOTES_ANSWERS = {
    "servo_count": "10", "servos_healthy": "10", "horns_screws_complete": "y", "nano_usb_chip": "ch340",
    "nano_unit": "N3", "pca9685_unit": "P1", "pca9685_headers_ok": "y", "pca9685_vplus_terminal_ok": "y",
    "pca9685_solder_ok": "y", "pca9685_address_pads_open": "y", "hazard_seen": "n",
    "flange_ear_to_ear_mm": "32.5", "horn_type": "single arm", "horn_hole_diameter_mm": "1.5",
    "horn_spline": "25T", "servo_lead_length_mm": "250", "servo_connector_type": "JR 3-pin",
    "battery_connector_type": "JST-XH", "pca9685_hole_spacing": "56x19", "nano_hole_spacing": "38x13",
    "session_note": "",
}


def answers_for(measurements):
    """Answer for every step, in STEPS order. Servo body dims get three samples (max = sample value)."""
    out = []
    for step_id, kind, _ in rec.STEPS:
        if kind == "mm3":
            v = measurements[step_id]
            out.append(f"{v - 0.1:g} {v:g} {v - 0.2:g}")
        elif kind == "mm":
            out.append(f"{measurements[step_id]:g}")
        else:
            out.append(NOTES_ANSWERS[step_id])
    return out


class Feed:
    """Mock input(): replays answers, records prompts, raises EOFError when exhausted."""

    def __init__(self, answers):
        self.answers, self.prompts = list(answers), []

    def __call__(self, prompt):
        self.prompts.append(prompt)
        if not self.answers:
            raise EOFError
        return self.answers.pop(0)


class RecorderTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self._tmp.name) / "s1"
        self.sample = json.loads(SAMPLE.read_text())
        self.lines = []

    def tearDown(self):
        self._tmp.cleanup()

    def run_rec(self, answers, directory=None):
        feed = Feed(answers)
        code = rec.run(directory or self.dir, feed, self.lines.append)
        return code, feed

    def test_completed_session(self):
        code, feed = self.run_rec(answers_for(self.sample))
        self.assertEqual(code, 0)
        self.assertEqual(len(feed.prompts), len(rec.STEPS))
        meas = json.loads((self.dir / rec.MEAS_FILE).read_text())
        self.assertEqual(meas, self.sample)  # 3-sample worst case reproduces the sample values
        self.assertEqual(apply_m.load_and_validate(self.dir / rec.MEAS_FILE), self.sample)
        notes = json.loads((self.dir / rec.NOTES_FILE).read_text())
        self.assertEqual(notes["answers"]["nano_usb_chip"], "CH340")
        self.assertEqual(len(notes["answers"]["servo_body_l_samples"]), 3)
        self.assertFalse(set(meas) & set(notes["answers"]))  # notes stay separate
        self.assertEqual(rec.main(["--dir", str(self.dir), "--check"], out=self.lines.append), 0)

    def test_missing_detected(self):
        answers = answers_for(self.sample)
        for i, (step_id, _, _) in enumerate(rec.STEPS):
            if step_id in ("battery_h", "nano_usb_chip"):
                answers[i] = "skip"
        code, _ = self.run_rec(answers)
        self.assertEqual(code, 2)
        self.assertIn("Missing: nano_usb_chip, battery_h", self.lines)
        self.assertNotIn("battery_h", json.loads((self.dir / rec.MEAS_FILE).read_text()))
        self.assertEqual(rec.main(["--dir", str(self.dir), "--check"], out=self.lines.append), 2)

    def test_unrealistic_and_bad_input_rejected_then_reasked(self):
        answers = answers_for(self.sample)
        answers[rec.STEPS.index(next(s for s in rec.STEPS if s[0] == "servo_body_h"))] = "310 310 310"
        answers[0:1] = ["abc", "10"]  # not a number, then valid count
        i = [s[0] for s in rec.STEPS].index("servos_healthy") + 1
        answers[i:i] = ["11"]  # healthy > servo_count, rejected
        j = [s[0] for s in rec.STEPS].index("servo_body_h") + 2  # shifted by two inserted answers
        answers[j:j] = ["31 31.1 30.9"]
        code, _ = self.run_rec(answers)
        self.assertEqual(code, 0)
        rejected = [x for x in self.lines if "rejected" in x]
        self.assertEqual(len(rejected), 3)
        self.assertEqual(json.loads((self.dir / rec.MEAS_FILE).read_text())["servo_body_h"], 31.1)

    def test_stop_conditions_flagged_not_invented(self):
        a = answers_for(self.sample)
        ids = [s[0] for s in rec.STEPS]
        a[ids.index("servos_healthy")] = "7"
        a[ids.index("hazard_seen")] = "y"
        self.run_rec(a)
        flags = [x for x in self.lines if x.startswith("FLAG: STOP")]
        self.assertEqual(len(flags), 2)

    def test_resume_after_quit(self):
        answers = answers_for(self.sample)
        cut = 14  # mid-way, inside the measurement steps
        code, feed1 = self.run_rec(answers[:cut] + ["quit"])
        self.assertEqual(code, 2)
        self.assertTrue((self.dir / rec.NOTES_FILE).exists())
        before = (self.dir / rec.MEAS_FILE).read_text()
        self.assertEqual(json.loads(before), {k: v for k, v in self.sample.items() if k in json.loads(before)})
        code, feed2 = self.run_rec(answers[cut:])
        self.assertEqual(code, 0)
        self.assertEqual(len(feed2.prompts), len(rec.STEPS) - cut)  # nothing re-asked
        self.assertEqual(json.loads((self.dir / rec.MEAS_FILE).read_text()), self.sample)

    def test_eof_saves_progress(self):
        self.run_rec(answers_for(self.sample)[:3])  # stdin ends; Feed raises EOFError
        notes = json.loads((self.dir / rec.NOTES_FILE).read_text())
        self.assertEqual(notes["answers"]["servos_healthy"], 10)

    def test_existing_sample_is_reused(self):
        self.dir.mkdir()
        shutil.copy(SAMPLE, self.dir / rec.MEAS_FILE)
        notes_only = [a for (s, k, _), a in zip(rec.STEPS, answers_for(self.sample)) if k not in ("mm", "mm3")]
        code, feed = self.run_rec(notes_only)
        self.assertEqual(code, 0)
        self.assertEqual(len(feed.prompts), len(notes_only))

    def test_invalid_existing_measurements_not_overwritten(self):
        self.dir.mkdir()
        bad = '{"servo_body_l": 999}'
        (self.dir / rec.MEAS_FILE).write_text(bad)
        self.assertEqual(rec.main(["--dir", str(self.dir)], input_fn=Feed([])), 1)
        self.assertEqual((self.dir / rec.MEAS_FILE).read_text(), bad)

    def test_wrong_typed_notes_answers_error_without_modifying(self):
        bad_values = {
            "servos_healthy": "7", "servo_count": True, "horns_screws_complete": "yes",
            "nano_usb_chip": 5, "session_note": ["x"], "flange_ear_to_ear_mm": "32.5",
            "servo_lead_length_mm": None, "servo_body_l_samples": "22.1",
        }
        for key, value in bad_values.items():
            with self.subTest(key=key):
                self.dir.mkdir(exist_ok=True)
                text = json.dumps({"schema": rec.NOTES_SCHEMA, "answers": {key: value}})
                (self.dir / rec.NOTES_FILE).write_text(text)
                for argv in (["--dir", str(self.dir), "--check"], ["--dir", str(self.dir)]):
                    self.assertEqual(rec.main(argv, input_fn=Feed([])), 1)
                self.assertEqual((self.dir / rec.NOTES_FILE).read_text(), text)
                self.assertFalse((self.dir / rec.MEAS_FILE).exists())

    def test_output_works_with_apply_path(self):
        self.run_rec(answers_for(self.sample))
        self.assertEqual(set(json.loads((self.dir / rec.MEAS_FILE).read_text())), set(apply_m.RANGES))
        copy = Path(self._tmp.name) / "make_parts.py"
        shutil.copy(apply_m.MAKE_PARTS, copy)
        meas = apply_m.load_and_validate(self.dir / rec.MEAS_FILE)
        consts = {apply_m.CONSTANT_MAP[k]: v for k, v in meas.items() if k in apply_m.CONSTANT_MAP}
        apply_m.update_make_parts(copy, consts)  # rewrites the temp copy only
        text = copy.read_text()
        for name, val in consts.items():
            self.assertRegex(text, rf"(?m)^.*\b{name}\b.*{val:g}")

    def test_every_measurement_step_matches_apply_ranges(self):
        keys = [s for s, k, _ in rec.STEPS if k in ("mm", "mm3")]
        self.assertEqual(sorted(keys), sorted(apply_m.RANGES))


if __name__ == "__main__":
    unittest.main()
