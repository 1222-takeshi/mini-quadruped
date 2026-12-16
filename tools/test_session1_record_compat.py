#!/usr/bin/env python3
"""Compatibility tests: existing/legacy/partial/unknown-field/malformed Session 1 record files.

Pins how tools/session1_recorder.py treats record files it did not just write
(hand-edited, older, interrupted, or corrupt), and that a rejected file is never
modified. Complements test_session1_recorder.py (fresh sessions, resume, range
rejection) and test_session1_e2e.py (record -> apply). No migration is assumed:
nothing here defines a new schema, range, or criterion. Stdin is mocked; no hardware.
"""
import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import session1_recorder as rec  # noqa: E402
from test_session1_recorder import Feed  # noqa: E402

MM_IDS = [s for s, k, _ in rec.STEPS if k in ("mm", "mm3")]


class RecordCompatTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.meas, self.notes = self.dir / rec.MEAS_FILE, self.dir / rec.NOTES_FILE

    def snapshot(self):
        return {p.name: p.read_bytes() for p in sorted(self.dir.iterdir())}

    def cli(self, *args, answers=()):
        """Run main(); returns (exit code, stderr, prompts shown)."""
        feed, err = Feed(answers), io.StringIO()
        with contextlib.redirect_stderr(err):
            code = rec.main(["--dir", str(self.dir), *args], input_fn=feed, out=lambda *_: None)
        return code, err.getvalue(), feed.prompts

    # --- legacy / partial notes ----------------------------------------------
    def test_notes_without_schema_field_are_resumed_and_gain_it(self):
        self.notes.write_text('{"answers": {"servo_count": 10, "servos_healthy": 9}}')
        code, _, prompts = self.cli(answers=["y", "quit"])
        self.assertEqual(code, 2)
        self.assertTrue(prompts[0].startswith("[horns_screws_complete]"))  # earlier answers not re-asked
        saved = json.loads(self.notes.read_text())
        self.assertEqual(saved["schema"], rec.NOTES_SCHEMA)
        self.assertEqual(saved["answers"], {"servo_count": 10, "servos_healthy": 9, "horns_screws_complete": True})

    def test_unknown_answer_keys_survive_resume(self):
        self.notes.write_text(json.dumps({"schema": rec.NOTES_SCHEMA,
                                          "answers": {"servo_count": 10, "bench_tag": "B7", "extra": [1, 2]}}))
        self.cli(answers=["9", "quit"])
        answers = json.loads(self.notes.read_text())["answers"]
        self.assertEqual((answers["bench_tag"], answers["extra"]), ("B7", [1, 2]))
        self.assertEqual(answers["servos_healthy"], 9)
        self.assertNotIn("bench_tag", rec.Session(self.dir).missing())

    def test_check_does_not_write_or_create_files(self):
        self.notes.write_text('{"answers": {"servo_count": 10}}')
        before = self.snapshot()
        self.assertEqual(self.cli("--check")[0], 2)
        self.assertEqual(self.snapshot(), before)  # no measurements.json, no .tmp, notes untouched
        empty = self.dir / "fresh"
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(rec.main(["--dir", str(empty), "--check"], out=lambda *_: None), 2)
        self.assertFalse(empty.exists())

    # --- legacy / partial measurements ---------------------------------------
    def test_empty_and_partial_measurement_files_are_accepted(self):
        self.meas.write_text("{}")
        self.assertEqual(rec.Session(self.dir).meas, {})
        self.meas.write_text('{"nano_w": 18, "servo_body_l": 22}')  # ints, not in RANGES order
        session = rec.Session(self.dir)
        self.assertEqual(session.meas, {"nano_w": 18.0, "servo_body_l": 22.0})
        asked = [s[0] for s in rec.STEPS if not session.done(s[0], s[1])]
        self.assertNotIn("nano_w", asked)
        self.assertNotIn("servo_body_l", asked)
        self.assertIn("servo_body_w", asked)

    def test_resume_keeps_existing_values_and_rewrites_in_ranges_order(self):
        self.meas.write_text('{"nano_w": 18, "servo_body_l": 22}')
        session = rec.Session(self.dir)
        todo = [s[0] for s in rec.STEPS if not session.done(s[0], s[1])]  # recorded steps are not re-asked
        self.cli(answers=["skip"] * todo.index("flange_hole_spacing") + ["30", "quit"])
        saved = json.loads(self.meas.read_text())
        self.assertEqual(saved, {"servo_body_l": 22.0, "flange_hole_spacing": 30.0, "nano_w": 18.0})
        self.assertEqual(list(saved), [k for k in rec.apply_m.RANGES if k in saved])

    def test_notes_kept_when_measurements_file_is_missing(self):
        self.notes.write_text(json.dumps({"schema": rec.NOTES_SCHEMA, "answers": {"servo_count": 10}}))
        code, _, prompts = self.cli("--check")
        self.assertEqual(code, 2)
        self.assertEqual(rec.Session(self.dir).answers, {"servo_count": 10})
        code, _, prompts = self.cli(answers=[])  # EOF at the first prompt
        self.assertTrue(prompts[0].startswith("[servos_healthy]"))

    def test_stale_tmp_file_from_interrupted_write_is_ignored(self):
        stale = self.dir / (rec.MEAS_FILE + ".tmp")
        stale.write_text("{broken")
        self.assertEqual(self.cli("--check")[0], 2)
        self.cli(answers=["skip"] * [s[0] for s in rec.STEPS].index("flange_hole_spacing") + ["30", "quit"])
        self.assertEqual(json.loads(self.meas.read_text()), {"flange_hole_spacing": 30.0})
        self.assertFalse(stale.exists())  # replaced by the atomic write, never read as a record

    # --- malformed files are rejected and left untouched ---------------------
    def test_malformed_notes_rejected_without_modification(self):
        cases = {
            "invalid JSON": "{x",
            "empty file": "",
            "top-level list": "[1]",
            "flat legacy (no answers key)": '{"servo_count": 10}',
            "answers is a list": '{"answers": []}',
            "answers is null": '{"answers": null}',
        }
        for name, text in cases.items():
            for args in (["--check"], []):
                with self.subTest(name, args=args):
                    self.notes.write_text(text)
                    self.meas.write_text('{"servo_body_l": 22}')
                    before = self.snapshot()
                    code, err, prompts = self.cli(*args, answers=["10"])
                    self.assertEqual(code, 1)
                    self.assertTrue(err.startswith("ERROR: "), err)
                    self.assertIn(rec.NOTES_FILE, err)
                    self.assertEqual(prompts, [])  # nothing asked, so nothing can be saved
                    self.assertEqual(self.snapshot(), before)

    def test_malformed_measurements_rejected_without_modification(self):
        cases = {
            "unknown key": '{"servo_body_l": 22, "future_dim": 5}',
            "notes key leaked in": '{"servo_count": 10}',
            "string number": '{"servo_body_l": "22"}',
            "null value": '{"servo_body_l": null}',
            "out of range": '{"servo_body_l": 400}',
            "top-level list": "[]",
            "invalid JSON": '{"servo_body_l": ',
        }
        for name, text in cases.items():
            with self.subTest(name):
                self.meas.write_text(text)
                self.notes.write_text(json.dumps({"schema": rec.NOTES_SCHEMA, "answers": {"servo_count": 10}}))
                before = self.snapshot()
                for args in (["--check"], []):
                    code, err, prompts = self.cli(*args, answers=["9"])
                    self.assertEqual((code, prompts), (1, []))
                    self.assertTrue(err.startswith("ERROR: "), err)
                self.assertEqual(self.snapshot(), before)

    def test_rejected_record_does_not_reach_apply_validation(self):
        """The recorder and apply_measurements agree on which measurement files are unusable."""
        for text in ('{"future_dim": 5}', '{"servo_body_l": null}', "[]"):
            with self.subTest(text):
                self.meas.write_text(text)
                with self.assertRaises(ValueError):
                    rec.apply_m.load_and_validate(self.meas)
                self.assertEqual(self.cli("--check")[0], 1)

    def test_duplicate_keys_stop_check_and_resume_without_writes(self):
        cases = (
            (self.meas, '{"servo_body_l": 22, "servo_body_l": 23}', "servo_body_l"),
            (self.notes, '{"answers": {}, "answers": {}}', "answers"),
            (self.notes, '{"answers": {"servo_count": 8, "servo_count": 10}}', "servo_count"),
            (self.notes, '{"answers": {"extra": [{"tag": 1, "tag": 2}]}}', "tag"),
        )
        for path, text, key in cases:
            self.meas.write_text('{"servo_body_l": 22}', encoding="utf-8")
            self.notes.write_text('{"answers": {}}', encoding="utf-8")
            path.write_text(text, encoding="utf-8")
            before = self.snapshot()
            for args in ([], ["--check"]):
                with self.subTest(path=path.name, key=key, args=args):
                    code, err, prompts = self.cli(*args, answers=["10"])
                    self.assertEqual((code, prompts), (1, []))
                    self.assertIn(str(path), err)
                    self.assertIn(f"duplicate JSON key {key!r}", err)
                    self.assertEqual(self.snapshot(), before)


if __name__ == "__main__":
    unittest.main()
