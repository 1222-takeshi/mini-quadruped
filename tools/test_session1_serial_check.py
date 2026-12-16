#!/usr/bin/env python3
"""Tests for the mock-only Session 1 Section 1 runner."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, call

from nano_serial_mock import HELP, MockNano
from session1_serial_check import run


class SerialCheckTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory = Path(tmp.name)
        self.sleeps = []

    def nano(self, **kwargs):
        nano = MockNano(sleep=self.sleeps.append, **kwargs)
        nano.write = Mock(wraps=nano.write)
        return nano

    def check(self, nano, expected_code):
        before = set(self.directory.glob("section1_mock_*.jsonl"))
        self.assertEqual(run(self.directory, nano, out=lambda _: None), expected_code)
        transcript, = set(self.directory.glob("section1_mock_*.jsonl")) - before
        rows = [json.loads(line) for line in transcript.read_text(encoding="utf-8").splitlines()]
        return transcript, rows

    def test_documented_sequence(self):
        nano = self.nano()
        _, rows = self.check(nano, 0)
        commands = ["?", "c", "s 0 0", "s 0 90", "s 0 180", "n", "p"]
        commands += [f"s {ch} {deg}" for ch in range(8) for deg in (90, 60, 120)]
        commands += ["c", "n"]
        replies = [HELP, HELP, "center", "set", "set", "set", "neutral", "no imu"]
        replies += ["set"] * 24 + ["center", "neutral"]
        self.assertEqual(nano.write.call_args_list, [call((cmd + "\n").encode()) for cmd in commands])
        self.assertEqual([row["command"] for row in rows], [None] + commands)
        self.assertEqual([row["expected"] for row in rows], replies)
        self.assertEqual([row["reply"] for row in rows], [reply + "\r\n" for reply in replies])
        self.assertEqual([row["status"] for row in rows], ["ok"] * len(replies))
        self.assertEqual(rows[0]["phase"], "startup")
        self.assertEqual([row["phase"] for row in rows[-2:]], ["all_channels"] * 2)
        self.assertFalse(nano.gait_running)
        self.assertEqual(self.sleeps, [])

    def test_unexpected_reply_stops_before_sweeps(self):
        nano = self.nano(imu_present=True)
        _, rows = self.check(nano, 1)
        self.assertEqual(rows[-1]["command"], "p")
        self.assertEqual(rows[-1]["expected"], "no imu")
        self.assertEqual(rows[-1]["reply"], "log on\r\n")
        self.assertEqual(rows[-1]["status"], "unexpected")
        self.assertEqual(nano.write.call_count, 7)

    def test_silent_startup_sends_no_commands(self):
        nano = self.nano(responsive=False, timeout=2.5)
        _, rows = self.check(nano, 1)
        self.assertEqual([(row["command"], row["reply"], row["status"]) for row in rows],
                         [(None, "", "timeout")])
        self.assertEqual(self.sleeps, [2.5])
        nano.write.assert_not_called()

    def test_missing_command_reply_stops_run(self):
        nano = self.nano()
        nano.responsive = False  # Keep the already queued boot banner.
        timed_out, rows = self.check(nano, 1)
        self.assertEqual([row["status"] for row in rows], ["ok", "timeout"])
        self.assertEqual(rows[-1]["reply"], "")
        nano.write.assert_called_once_with(b"?\n")
        self.assertEqual(self.sleeps, [1.0])

        original = timed_out.read_bytes()
        _, fresh_rows = self.check(self.nano(), 0)
        self.assertIsNone(fresh_rows[0]["command"])
        self.assertEqual(timed_out.read_bytes(), original)

    def test_unterminated_reply_does_not_pass(self):
        nano = self.nano()
        nano.readline = Mock(side_effect=[nano.readline(), HELP.encode("ascii")])
        _, rows = self.check(nano, 1)
        self.assertEqual(rows[-1]["status"], "timeout")
        self.assertEqual(rows[-1]["reply"], HELP)
        nano.write.assert_called_once_with(b"?\n")

    def test_interruption_and_rerun_preserve_existing_records(self):
        original = {}
        for name in ("measurements.json", "session_notes.json"):
            path = self.directory / name
            original[path] = b'{"existing": true}\n'
            path.write_bytes(original[path])
        successful, _ = self.check(self.nano(), 0)
        original[successful] = successful.read_bytes()

        nano = self.nano()
        nano.readline = Mock(side_effect=[nano.readline(), KeyboardInterrupt()])
        interrupted, rows = self.check(nano, 130)
        self.assertEqual([row["status"] for row in rows], ["ok", "interrupted"])
        self.assertEqual(rows[-1]["command"], "?")
        nano.write.assert_called_once_with(b"?\n")
        original[interrupted] = interrupted.read_bytes()

        _, rows = self.check(self.nano(), 0)
        self.assertIsNone(rows[0]["command"])
        self.assertEqual({path: path.read_bytes() for path in original}, original)


if __name__ == "__main__":
    unittest.main()
