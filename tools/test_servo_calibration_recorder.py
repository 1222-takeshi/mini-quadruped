#!/usr/bin/env python3
"""Non-interactive tests for tools/servo_calibration_recorder.py (mock transport; no hardware)."""
import contextlib
import io
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, call, patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import servo_calibration_recorder as rec  # noqa: E402
from nano_serial_mock import HELP, MockNano  # noqa: E402


class Feed:
    def __init__(self, answers):
        self.answers, self.prompts = list(answers), []

    def __call__(self, prompt):
        self.prompts.append(prompt)
        if not self.answers:
            raise EOFError
        return self.answers.pop(0)


def expected_commands():
    out = []
    # Session 1 Section 2 and BRINGUP Stage B.
    for ch in range(8):
        low, high = ("36.5", "76.5") if ch % 2 == 0 else ("105.8", "145.8")
        out += [f"s {ch} 90", "n", f"s {ch} {low}", f"s {ch} {high}"]
    return out


def prompt_answers(directions=None, offsets=None, ranges=None):
    out = []
    for i in range(8):
        out += ["", (directions or ["+1"] * 8)[i],
                (offsets or [""] * 8)[i], (ranges or [""] * 8)[i]]
    return out


class RecorderTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self._tmp.name) / "cal"
        self.lines = []
        self.nano = MockNano(timeout=0, sleep=lambda _: None)
        self.nano.write = Mock(wraps=self.nano.write)

    def tearDown(self):
        self._tmp.cleanup()

    def run_rec(self, answers, nano=None):
        feed = Feed(answers)
        code = rec.run(self.dir, nano or self.nano, feed, self.lines.append)
        return code, feed

    def transcripts(self):
        return sorted(self.dir.glob("calibration_mock_*.jsonl"))

    def test_normal_record_and_commands(self):
        directions = ["+1", "-1", "unknown", "+1", "-1", "unknown", "+1", "-1"]
        offsets = ["about +3 deg (note)", ""] * 4
        ranges = ["30-80 deg", "100-150 deg", "unknown", "",
                  "20-70 deg", "95-160 deg", "25-75 deg", "105-155 deg"]
        code, feed = self.run_rec(prompt_answers(directions, offsets, ranges))
        self.assertEqual(code, 0)
        self.assertEqual(len(feed.prompts), 8 * 4)
        commands = expected_commands()
        self.assertEqual(self.nano.write.call_args_list,
                         [call((c + "\n").encode()) for c in commands])
        self.assertTrue(all(c.split()[0] != "g" for c in commands))
        self.assertFalse(self.nano.gait_running)

        data = json.loads((self.dir / rec.RECORD_FILE).read_text(encoding="utf-8"))
        self.assertEqual(data["schema"], rec.SCHEMA)
        self.assertEqual(data["transport"], "mock")
        keys = [f"{leg}_{joint}" for leg in ("FL", "FR", "RL", "RR")
                for joint in ("hip", "knee")]
        self.assertEqual(list(data["channels"]), keys)
        for ch, key in enumerate(keys):
            leg, joint = key.split("_")
            row = data["channels"][key]
            self.assertEqual((row["channel"], row["leg"], row["joint"]), (ch, leg, joint))
            self.assertEqual(row["direction"], directions[ch])
            self.assertEqual(row["offset"], offsets[ch] or "unknown")
            self.assertEqual(row["safe_range"], ranges[ch] or "unknown")
            self.assertTrue(row["horn_fit"])
            self.assertEqual(list(row["commands"]), list(rec.COMMAND_STEPS))
            self.assertEqual(row["commands"]["center"]["command"], f"s {ch} 90")
            self.assertEqual(row["commands"]["center"]["reply"], "set\r\n")
            self.assertEqual(row["commands"]["neutral"]["expected"], "neutral")

        logs = self.transcripts()
        self.assertEqual(len(logs), 1)
        rows = [json.loads(x) for x in logs[0].read_text(encoding="utf-8").splitlines()]
        self.assertEqual(len(rows), 1 + len(commands))
        self.assertEqual(rows[0]["expected"], HELP)
        self.assertEqual(rows[0]["transport"], "mock")
        self.assertTrue(all(r["status"] == "ok" for r in rows))
        self.assertEqual(rec.main(["--dir", str(self.dir), "--check"], out=self.lines.append), 0)
        self.assertEqual(len(self.transcripts()), 1)  # --check writes nothing

    def test_mismatch_stops_and_records_transcript(self):
        keep = self.dir / "keep.txt"
        self.dir.mkdir(parents=True)
        keep.write_bytes(b"existing")
        self.nano.readline = Mock(side_effect=[HELP.encode() + b"\r\n", b"gait off\r\n"])
        code, _ = self.run_rec(prompt_answers())
        self.assertEqual(code, 1)
        self.assertEqual(self.nano.write.call_args_list, [call(b"s 0 90\n")])
        rows = [json.loads(x) for x in self.transcripts()[0].read_text().splitlines()]
        self.assertEqual((rows[-1]["status"], rows[-1]["reply"]),
                         ("unexpected", "gait off\r\n"))
        self.assertIn("FL_hip (s 0 90): unexpected", self.lines)
        self.assertEqual(keep.read_bytes(), b"existing")
        self.assertFalse((self.dir / rec.RECORD_FILE).exists())

    def test_timeout_banner_and_command_reply(self):
        silent = MockNano(responsive=False, timeout=0)
        silent.write = Mock(wraps=silent.write)
        code, _ = self.run_rec(prompt_answers(), silent)
        self.assertEqual(code, 1)
        silent.write.assert_not_called()
        rows = [json.loads(x) for x in self.transcripts()[0].read_text().splitlines()]
        self.assertEqual([(r["command"], r["reply"], r["status"]) for r in rows],
                         [(None, "", "timeout")])

        other = Path(self._tmp.name) / "cal2"
        self.nano.readline = Mock(side_effect=[HELP.encode() + b"\r\n", b""])
        feed = Feed(prompt_answers())
        self.assertEqual(rec.run(other, self.nano, feed, self.lines.append), 1)
        self.assertEqual(self.nano.write.call_args_list, [call(b"s 0 90\n")])
        rows = [json.loads(x) for x in next(other.glob("*.jsonl")).read_text().splitlines()]
        self.assertEqual([r["status"] for r in rows], ["ok", "timeout"])

    def test_skip_leaves_missing_steps_and_reports(self):
        code, _ = self.run_rec(["skip"] + prompt_answers())
        self.assertEqual(code, 2)
        self.assertIn("Skipped FL_hip; remaining steps left for later.", self.lines)
        missing = [x for x in self.lines if x.startswith("Missing:")]
        self.assertEqual(len(missing), 1)
        self.assertIn("FL_hip:neutral", missing[0])
        self.assertIn("FL_hip:horn_fit", missing[0])
        self.assertIn("FL_hip:safe_range", missing[0])
        self.assertNotIn("FL_knee:", missing[0])
        data = json.loads((self.dir / rec.RECORD_FILE).read_text(encoding="utf-8"))
        row = data["channels"]["FL_hip"]
        self.assertEqual(list(row["commands"]), ["center"])
        self.assertFalse(row["horn_fit"])
        self.assertIsNone(row["direction"])
        self.assertIsNone(row["offset"])
        self.assertIsNone(row["safe_range"])

    def test_resume_after_command_failure_retries_failed_step(self):
        self.nano.readline = Mock(side_effect=[
            HELP.encode() + b"\r\n", b"set\r\n", b"neutral\r\n", b"set\r\n",
            b"set\r\n", b"set\r\n", b"neutral\r\n", b"bad\r\n"])
        code, _ = self.run_rec(prompt_answers())
        self.assertEqual(code, 1)
        snap = json.loads((self.dir / rec.RECORD_FILE).read_text(encoding="utf-8"))
        self.assertEqual(list(snap["channels"]["FL_hip"]["commands"]),
                         list(rec.COMMAND_STEPS))
        self.assertEqual(list(snap["channels"]["FL_knee"]["commands"]),
                         ["center", "neutral"])
        first_log = self.transcripts()[0]
        first_log_bytes = first_log.read_bytes()

        second = MockNano(timeout=0, sleep=lambda _: None)
        second.write = Mock(wraps=second.write)
        code, _ = self.run_rec(prompt_answers(), second)
        self.assertEqual(code, 0)
        written = [c.args[0].decode().strip() for c in second.write.call_args_list]
        self.assertEqual(written[:2], ["s 1 105.8", "s 1 145.8"])
        self.assertEqual(len(written), 26)
        self.assertNotIn("s 0 90", written)
        self.assertNotIn("s 1 90", written)
        self.assertIn(first_log, self.transcripts())
        self.assertEqual(first_log.read_bytes(), first_log_bytes)
        self.assertEqual(len(self.transcripts()), 2)
        final = json.loads((self.dir / rec.RECORD_FILE).read_text(encoding="utf-8"))
        self.assertEqual(final["channels"]["FL_hip"]["offset"], "unknown")
        self.assertEqual(list(final["channels"]["FL_knee"]["commands"]),
                         list(rec.COMMAND_STEPS))
        self.assertEqual(rec.main(["--dir", str(self.dir), "--check"], out=lambda _: None), 0)

    def test_interruption_resume_preserves_records(self):
        self.dir.mkdir(parents=True)
        keep = self.dir / "keep.bin"
        keep.write_bytes(b"\x00keep")
        first_answers = ["", "+1", "offset note", "", "quit"]
        code, _ = self.run_rec(first_answers)
        self.assertEqual(code, 2)
        snap = json.loads((self.dir / rec.RECORD_FILE).read_text(encoding="utf-8"))
        self.assertEqual(snap["channels"]["FL_hip"]["offset"], "offset note")
        self.assertEqual(snap["channels"]["FL_hip"]["safe_range"], "unknown")
        self.assertEqual(list(snap["channels"]["FL_knee"]["commands"]), ["center"])
        self.assertEqual(self.nano.write.call_count, 5)
        first_log = self.transcripts()[0]
        first_log_bytes = first_log.read_bytes()

        second = MockNano(timeout=0, sleep=lambda _: None)
        second.write = Mock(wraps=second.write)
        # FL knee needs fit/dir/offset/range; channels 2..7 need 4 prompts each
        resume_answers = ["", "-1", "second", "20-80"] + ["", "+1", "x", "range"] * 6
        code, feed = self.run_rec(resume_answers, second)
        self.assertEqual(code, 0)
        self.assertEqual(len(feed.prompts), 28)
        written = [c.args[0].decode().strip() for c in second.write.call_args_list]
        self.assertNotIn("s 0 90", written)
        self.assertNotIn("s 1 90", written)  # saved before interruption
        self.assertEqual(len(written), 27)
        self.assertEqual(keep.read_bytes(), b"\x00keep")
        self.assertIn(first_log, self.transcripts())
        self.assertEqual(first_log.read_bytes(), first_log_bytes)
        self.assertEqual(len(self.transcripts()), 2)
        final = json.loads((self.dir / rec.RECORD_FILE).read_text(encoding="utf-8"))
        self.assertEqual(final["channels"]["FL_hip"]["offset"], "offset note")
        self.assertEqual(final["channels"]["FL_knee"]["direction"], "-1")
        self.assertEqual(final["channels"]["FL_knee"]["safe_range"], "20-80")
        self.assertEqual(rec.main(["--dir", str(self.dir), "--check"], out=lambda _: None), 0)

    def test_transport_interrupt_returns_130(self):
        self.nano.readline = Mock(side_effect=[HELP.encode() + b"\r\n", KeyboardInterrupt()])
        code, _ = self.run_rec(prompt_answers())
        self.assertEqual(code, 130)
        rows = [json.loads(x) for x in self.transcripts()[0].read_text().splitlines()]
        self.assertEqual(rows[-1]["status"], "interrupted")
        self.assertFalse((self.dir / rec.RECORD_FILE).exists())

    def test_send_rejects_non_calibration_commands(self):
        for command in ("g", "c", "?", "s 0 90\ng", "s 0 90\r\ng", "n\ng",
                        "s 0", "s 8 90", "s 0 105.8", "s 0 90 extra", "s 0 90 "):
            with self.subTest(command=command):
                with self.assertRaises(ValueError):
                    rec._send(self.nano, command, "unused")
        self.nano.write.assert_not_called()

    def test_invalid_prompt_input_rejected_and_unknown_kept(self):
        answers = ["maybe", "", "sideways", "unknown", "", "", "quit"]
        code, _ = self.run_rec(answers)
        self.assertEqual(code, 2)
        rejected = [x for x in self.lines if "rejected" in x]
        self.assertEqual(len(rejected), 2)
        data = json.loads((self.dir / rec.RECORD_FILE).read_text(encoding="utf-8"))
        row = data["channels"]["FL_hip"]
        self.assertEqual((row["direction"], row["offset"], row["safe_range"]),
                         ("unknown", "unknown", "unknown"))
        self.assertEqual(rec.main(["--dir", str(self.dir), "--check"], out=lambda _: None), 2)

    def test_invalid_existing_record_not_overwritten(self):
        self.dir.mkdir()
        path = self.dir / rec.RECORD_FILE
        for bad in ("{not json", '{"schema": "wrong"}', '{"schema": "servo-calibration-record/1", "channels": []}'):
            path.write_text(bad, encoding="utf-8")
            err = io.StringIO()
            with contextlib.redirect_stderr(err):
                code = rec.main(["--dir", str(self.dir)], input_fn=Feed([]), out=self.lines.append)
            self.assertEqual(code, 1)
            self.assertEqual(path.read_text(encoding="utf-8"), bad)
            self.assertIn("ERROR:", err.getvalue())

    def test_unsafe_or_malformed_record_is_rejected_before_io(self):
        self.dir.mkdir()
        path = self.dir / rec.RECORD_FILE
        base = {"schema": rec.SCHEMA, "channels": {}}
        cases = (
            ({**base, "transport": "hardware"}, "non-mock transport"),
            ({**base, "transport": None}, "non-mock transport"),
            ({**base, "channels": {"FL_hip": {"commands": {"center": None}}}},
             "invalid command entry: FL_hip:center"),
            ({**base, "channels": {"FL_hip": {"commands": {"center": {"status": "ok"}}}}},
             "invalid command entry: FL_hip:center"),
        )
        self.nano.readline = Mock(wraps=self.nano.readline)
        for data, error in cases:
            contents = json.dumps(data).encode()
            path.write_bytes(contents)
            for flags in ([], ["--check"]):
                with self.subTest(data=data, flags=flags):
                    err = io.StringIO()
                    feed = Feed([])
                    with contextlib.redirect_stderr(err), patch.object(rec, "MockNano", return_value=self.nano):
                        code = rec.main(["--dir", str(self.dir), *flags], input_fn=feed, out=self.lines.append)
                    self.assertEqual(code, 1)
                    self.assertIn(error, err.getvalue())
                    self.assertEqual(path.read_bytes(), contents)
                    self.assertEqual(list(self.dir.iterdir()), [path])
                    self.assertEqual(feed.prompts, [])
        self.nano.readline.assert_not_called()
        self.nano.write.assert_not_called()

    def test_duplicate_keys_stop_check_and_resume_without_writes_or_commands(self):
        self.dir.mkdir()
        path = self.dir / rec.RECORD_FILE
        prefix = '{"schema": ' + json.dumps(rec.SCHEMA) + ', "channels": '
        cases = (
            ('{}, "channels": {}}', "channels"),
            ('{"FL_hip": {}, "FL_hip": {}}}', "FL_hip"),
            ('{"FL_hip": {"commands": {"center": {"command": "s 0 90", '
             '"expected": "set", "reply": "set", "status": "ok", "status": "ok"}}}}}', "status"),
        )
        self.nano.readline = Mock(wraps=self.nano.readline)
        for suffix, key in cases:
            contents = (prefix + suffix).encode("utf-8")
            path.write_bytes(contents)
            for flags in ([], ["--check"]):
                with self.subTest(key=key, flags=flags):
                    err, feed = io.StringIO(), Feed([])
                    with contextlib.redirect_stderr(err), patch.object(rec, "MockNano", return_value=self.nano):
                        code = rec.main(["--dir", str(self.dir), *flags], input_fn=feed, out=self.lines.append)
                    self.assertEqual((code, feed.prompts), (1, []))
                    self.assertIn(str(path), err.getvalue())
                    self.assertIn(f"duplicate JSON key {key!r}", err.getvalue())
                    self.assertEqual(path.read_bytes(), contents)
                    self.assertEqual(list(self.dir.iterdir()), [path])
        self.nano.readline.assert_not_called()
        self.nano.write.assert_not_called()

    def test_unlabeled_legacy_record_can_resume(self):
        self.assertEqual(self.run_rec(["quit"])[0], 2)
        path = self.dir / rec.RECORD_FILE
        data = json.loads(path.read_text(encoding="utf-8"))
        del data["transport"]
        path.write_text(json.dumps(data), encoding="utf-8")
        legacy = path.read_bytes()
        self.assertEqual(rec.main(["--dir", str(self.dir), "--check"], out=self.lines.append), 2)
        self.assertEqual(path.read_bytes(), legacy)

        second = MockNano(timeout=0, sleep=lambda _: None)
        second.write = Mock(wraps=second.write)
        self.assertEqual(self.run_rec(prompt_answers(), second)[0], 0)
        self.assertEqual(second.write.call_args_list,
                         [call((c + "\n").encode()) for c in expected_commands()[1:]])
        self.assertEqual(json.loads(path.read_text(encoding="utf-8"))["transport"], "mock")

    def test_legacy_partial_unknown_and_wrong_typed_records_are_rejected_untouched(self):
        self.dir.mkdir()
        path = self.dir / rec.RECORD_FILE
        entry = {"command": "s 0 90", "expected": "set", "reply": "set\r\n", "status": "ok"}

        def chan(**fields):
            return json.dumps({"schema": rec.SCHEMA, "channels": {"FL_hip": fields}}).encode()

        def top(**fields):
            return json.dumps({"schema": rec.SCHEMA, "channels": {}, **fields}).encode()

        cases = {
            "empty file": b"",
            "invalid utf-8": b"\xff\xfe",
            "deeply nested": b"[" * 100000,
            "top-level list": b"[]",
            "top-level null": b"null",
            "schema list": json.dumps({"schema": [rec.SCHEMA], "channels": {}}).encode(),
            "schema missing": json.dumps({"channels": {}}).encode(),
            "channels missing": json.dumps({"schema": rec.SCHEMA}).encode(),
            "channels null": json.dumps({"schema": rec.SCHEMA, "channels": None}).encode(),
            "channel record list": json.dumps({"schema": rec.SCHEMA,
                                               "channels": {"FL_hip": []}}).encode(),
            "commands null": chan(commands=None),
            "commands list": chan(commands=[entry]),
            "unknown step": chan(commands={"warmup": entry}),
            "entry field int": chan(commands={"center": {**entry, "command": 1}}),
            "entry field null": chan(commands={"center": {**entry, "reply": None}}),
            "transport list": top(transport=["mock"]),
        }
        self.nano.readline = Mock(wraps=self.nano.readline)
        for name, contents in cases.items():
            path.write_bytes(contents)
            for flags in ([], ["--check"]):
                with self.subTest(case=name, flags=flags):
                    err, feed = io.StringIO(), Feed([])
                    with contextlib.redirect_stderr(err), patch.object(rec, "MockNano", return_value=self.nano):
                        code = rec.main(["--dir", str(self.dir), *flags], input_fn=feed, out=self.lines.append)
                    self.assertEqual(code, 1)
                    self.assertIn("ERROR:", err.getvalue())
                    self.assertEqual(path.read_bytes(), contents)
                    self.assertEqual(list(self.dir.iterdir()), [path])
                    self.assertEqual(feed.prompts, [])
        self.nano.readline.assert_not_called()
        self.nano.write.assert_not_called()

    def test_partial_unknown_and_wrong_typed_fields_resume_without_loss(self):
        self.dir.mkdir()
        path = self.dir / rec.RECORD_FILE
        legacy = {"schema": rec.SCHEMA, "note": "keep", "extra": {"x": 1},
                  "channels": {"ZZ_other": {"foo": [1]},
                               "FL_hip": {"horn_fit": "yes", "direction": 5, "offset": [1],
                                          "future_field": True}}}
        path.write_text(json.dumps(legacy), encoding="utf-8")
        self.assertEqual(rec.main(["--dir", str(self.dir), "--check"], out=self.lines.append), 2)
        missing = next(x for x in self.lines if x.startswith("Missing:"))
        self.assertIn("FL_hip:horn_fit", missing)
        self.assertIn("FL_hip:safe_range", missing)
        self.assertNotIn("FL_hip:direction", missing)  # any non-null value counts as recorded

        # Only horn_fit (wrong type) and safe_range (missing) are asked again for FL_hip.
        code, feed = self.run_rec(["", ""] + prompt_answers()[4:])
        self.assertEqual(code, 0)
        self.assertEqual(len(feed.prompts), 2 + 7 * 4)
        self.assertEqual(self.nano.write.call_args_list,
                         [call((c + "\n").encode()) for c in expected_commands()])
        data = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual((data["note"], data["extra"]), ("keep", {"x": 1}))
        self.assertEqual(data["channels"]["ZZ_other"], {"foo": [1]})
        row = data["channels"]["FL_hip"]
        self.assertEqual((row["direction"], row["offset"], row["future_field"]), (5, [1], True))
        self.assertIs(row["horn_fit"], True)
        self.assertEqual(row["safe_range"], "unknown")
        self.assertEqual(data["transport"], "mock")

    def test_each_save_uses_a_unique_temporary_file(self):
        record = rec.Record(self.dir)
        self.dir.mkdir()
        existing_tmp = self.dir / "calibration.json.tmp"
        existing_tmp.write_bytes(b"keep")
        with patch.object(rec.os, "replace", wraps=os.replace) as replace:
            record.save()
            record.save()
        sources = [args[0] for args, _ in replace.call_args_list]
        self.assertEqual(len(set(sources)), 2)
        self.assertTrue(all(source.parent == self.dir for source in sources))
        self.assertEqual(existing_tmp.read_bytes(), b"keep")
        self.assertEqual(set(self.dir.iterdir()), {record.path, existing_tmp})

        saved = record.path.read_bytes()
        with patch.object(rec.os, "replace", side_effect=OSError("replace failed")):
            with self.assertRaisesRegex(OSError, "replace failed"):
                record.save()
        self.assertEqual(record.path.read_bytes(), saved)
        self.assertEqual(set(self.dir.iterdir()), {record.path, existing_tmp})

    def test_main_default_dir_uses_mock_transport(self):
        old = os.getcwd()
        with tempfile.TemporaryDirectory() as tmp:
            os.chdir(tmp)
            try:
                code = rec.main([], input_fn=Feed(prompt_answers()), out=self.lines.append)
            finally:
                os.chdir(old)
            self.assertEqual(code, 0)
            path = Path(tmp) / "calibration_record" / rec.RECORD_FILE
            data = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(data["transport"], "mock")
            self.assertEqual(len(data["channels"]), 8)


if __name__ == "__main__":
    unittest.main()
