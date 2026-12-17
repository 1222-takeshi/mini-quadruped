#!/usr/bin/env python3
"""Tests for the mock-only Session 1 Section 1 runner."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, call

from nano_serial_mock import HELP, MockNano, PcaFaultPrototype
from session1_serial_check import run


PCA_REPLY = "pca9685 boot=present write_failures=0 last_channel=-1"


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
        self.output = []
        self.assertEqual(run(self.directory, nano, out=self.output.append), expected_code)
        transcript, = set(self.directory.glob("section1_mock_*.jsonl")) - before
        rows = [json.loads(line) for line in transcript.read_text(encoding="utf-8").splitlines()]
        return transcript, rows

    def test_documented_sequence(self):
        nano = self.nano()
        _, rows = self.check(nano, 0)
        commands = ["?", "i", "c", "s 0 0", "s 0 90", "s 0 180", "n", "p"]
        commands += [f"s {ch} {deg}" for ch in range(8) for deg in (90, 60, 120)]
        commands += ["c", "n", "i"]
        replies = [HELP, HELP, PCA_REPLY, "center", "set", "set", "set", "neutral", "no imu"]
        replies += ["set"] * 24 + ["center", "neutral", PCA_REPLY]
        self.assertEqual(nano.write.call_args_list, [call((cmd + "\n").encode()) for cmd in commands])
        self.assertEqual([row["command"] for row in rows], [None] + commands)
        self.assertEqual([row["expected"] for row in rows if row["command"] != "i"],
                         [reply for reply in replies if reply != PCA_REPLY])
        self.assertEqual([row["reply"] for row in rows], [reply + "\r\n" for reply in replies])
        self.assertEqual([row["status"] for row in rows], ["ok"] * len(replies))
        self.assertEqual(rows[0]["phase"], "startup")
        self.assertEqual([row["phase"] for row in rows[-3:-1]], ["all_channels"] * 2)
        status_rows = [row for row in rows if "pca_status" in row]
        self.assertEqual([row["phase"] for row in status_rows], ["before_motion", "after_motion"])
        self.assertEqual([row["pca_status"] for row in status_rows],
                         [{"boot": "present", "write_failures": 0, "last_channel": -1}] * 2)
        self.assertFalse(nano.gait_running)
        self.assertEqual(self.sleeps, [])

    def test_unexpected_reply_stops_before_sweeps(self):
        nano = self.nano(imu_present=True)
        _, rows = self.check(nano, 1)
        self.assertEqual(rows[-1]["command"], "p")
        self.assertEqual(rows[-1]["expected"], "no imu")
        self.assertEqual(rows[-1]["reply"], "log on\r\n")
        self.assertEqual(rows[-1]["status"], "unexpected")
        self.assertEqual(nano.write.call_count, 8)

    def test_absent_board_and_write_failures_are_reported_without_failing(self):
        for writes_ok, before, after, last in ((True, 0, 0, -1), (False, 8, 67, 7)):
            with self.subTest(writes_ok=writes_ok):
                fault = PcaFaultPrototype(pca_present=False, pca_write_ok=writes_ok)
                nano = self.nano(pca_fault=fault)
                _, rows = self.check(nano, 0)
                status_rows = [row for row in rows if row["command"] == "i"]
                self.assertEqual([row["status"] for row in status_rows], ["ok", "ok"])
                self.assertEqual([row["pca_status"] for row in status_rows], [
                    {"boot": "absent", "write_failures": before, "last_channel": last},
                    {"boot": "absent", "write_failures": after, "last_channel": last},
                ])
                for count in (before, after):
                    self.assertTrue(any(f"boot=absent write_failures={count} last_channel={last}"
                                        in line for line in self.output))
                self.assertFalse(nano.gait_running)

    def test_status_accepts_lf_and_saturated_count(self):
        nano = self.nano()
        readline = nano.readline
        saturated = b"pca9685 boot=present write_failures=65535 last_channel=4\n"

        def read():
            reply = readline()
            return saturated if reply.startswith(b"pca9685 ") else reply

        nano.readline = read
        _, rows = self.check(nano, 0)
        self.assertEqual(rows[-1]["reply"], saturated.decode("ascii"))
        self.assertEqual(rows[-1]["pca_status"],
                         {"boot": "present", "write_failures": 65535, "last_channel": 4})

    def test_status_reply_errors_are_recorded(self):
        for reply, status in (
            (b"", "timeout"),
            (b"pca9685 boot=present", "timeout"),
            (b"pca9685 boot=unknown write_failures=0 last_channel=-1\r\n", "unexpected"),
            (b"pca9685 boot=present write_failures=65536 last_channel=0\n", "unexpected"),
            (b"pca9685 boot=present write_failures=1 last_channel=8\n", "unexpected"),
            (OSError("port disconnected"), "transport_error"),
            (KeyboardInterrupt(), "interrupted"),
        ):
            with self.subTest(reply=reply):
                nano = self.nano()
                banner = nano.readline()
                nano.readline = Mock(side_effect=[banner, banner, reply])
                _, rows = self.check(nano, 130 if status == "interrupted" else 1)
                row = rows[-1]
                self.assertEqual([row["command"] for row in rows], [None, "?", "i"])
                self.assertEqual(row["status"], status)
                self.assertEqual(row["reply"], reply.decode("ascii") if isinstance(reply, bytes) else "")
                self.assertNotIn("pca_status", row)
                self.assertIn(f"before_motion (i): {status}", self.output[-1])

    def test_missing_final_status_keeps_initial_status_and_servo_replies(self):
        nano = self.nano()
        readline = nano.readline

        def read():
            reply = readline()
            return b"" if nano.write.call_args == call(b"i\n") and nano.servo else reply

        nano.readline = read
        _, rows = self.check(nano, 1)
        first, last = [row for row in rows if row["command"] == "i"]
        self.assertEqual(first["pca_status"]["boot"], "present")
        self.assertEqual((last["status"], last["reply"]), ("timeout", ""))
        self.assertNotIn("pca_status", last)
        self.assertEqual((rows[-2]["command"], rows[-2]["status"]), ("n", "ok"))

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
        legacy = self.directory / "section1_mock_legacy.jsonl"
        original[legacy] = (json.dumps({"phase": "startup", "command": None, "expected": HELP,
                                        "reply": HELP + "\r\n", "status": "ok"}) + "\n").encode()
        legacy.write_bytes(original[legacy])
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
