#!/usr/bin/env python3
"""Regression tests for filesystem errors at the record tools' CLI entry points."""

import contextlib
import errno
import io
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, Mock, patch

import servo_calibration_recorder as calibration
import session1_recorder as arrival
import session1_serial_check as serial_check


RECORDERS = (arrival, calibration)
TOOLS = (*RECORDERS, serial_check)


class RecordToolErrorsTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def cli(self, tool, directory, *flags):
        return subprocess.run(
            [sys.executable, tool.__file__, "--dir", str(directory), *flags],
            input="10\n", capture_output=True, text=True, timeout=10,
        )

    def assert_file_error(self, code, stderr, path):
        self.assertEqual(code, 1, stderr)
        self.assertTrue(stderr.startswith("ERROR: "), stderr)
        self.assertIn(str(path), stderr)
        self.assertNotIn("Traceback", stderr)

    def test_record_directory_is_a_file(self):
        blocked = self.root / "blocked"
        blocked.write_bytes(b"keep")
        for tool in TOOLS:
            modes = ((), ("--check",)) if tool in RECORDERS else ((),)
            for flags in modes:
                for directory in (blocked, blocked / "nested"):
                    with self.subTest(tool=tool.__name__, flags=flags, directory=directory):
                        result = self.cli(tool, directory, *flags)
                        self.assert_file_error(result.returncode, result.stderr, blocked)
                        self.assertEqual(result.stdout, "")
                        self.assertEqual(blocked.read_bytes(), b"keep")
                        self.assertEqual(list(self.root.iterdir()), [blocked])

    def test_record_file_is_a_directory(self):
        records = (
            (arrival, arrival.MEAS_FILE),
            (arrival, arrival.NOTES_FILE),
            (calibration, calibration.RECORD_FILE),
        )
        for tool, name in records:
            record = self.root / name
            record.mkdir()
            sentinel = record / "keep"
            sentinel.write_bytes(b"untouched")
            for flags in ((), ("--check",)):
                with self.subTest(file=name, flags=flags):
                    result = self.cli(tool, self.root, *flags)
                    self.assert_file_error(result.returncode, result.stderr, record)
                    self.assertEqual(result.stdout, "")
                    self.assertEqual(sentinel.read_bytes(), b"untouched")
                    self.assertEqual(list(record.iterdir()), [sentinel])
                    self.assertEqual(list(self.root.iterdir()), [record])
            sentinel.unlink()
            record.rmdir()

    def test_arrival_invalid_utf8_identifies_the_record(self):
        for name in (arrival.MEAS_FILE, arrival.NOTES_FILE):
            directory = self.root / name
            directory.mkdir()
            record = directory / name
            record.write_bytes(b"\xff\xfe")
            for flags in ((), ("--check",)):
                with self.subTest(file=name, flags=flags):
                    result = self.cli(arrival, directory, *flags)
                    self.assert_file_error(result.returncode, result.stderr, record)
                    self.assertIn("utf-8", result.stderr)
                    self.assertEqual(result.stdout, "")
                    self.assertEqual(record.read_bytes(), b"\xff\xfe")
                    self.assertEqual(list(directory.iterdir()), [record])

    def test_arrival_temporary_path_is_a_directory(self):
        record = self.root / arrival.NOTES_FILE
        contents = b'{"answers": {"servos_healthy": 10}}'
        record.write_bytes(contents)
        blocked = record.with_suffix(".json.tmp")
        blocked.mkdir()
        sentinel = blocked / "keep"
        sentinel.write_bytes(b"untouched")

        result = self.cli(arrival, self.root)

        self.assert_file_error(result.returncode, result.stderr, blocked)
        self.assertEqual(record.read_bytes(), contents)
        self.assertEqual(list(blocked.iterdir()), [sentinel])
        self.assertEqual(sentinel.read_bytes(), b"untouched")
        self.assertEqual(set(self.root.iterdir()), {record, blocked})

    def test_stat_permission_error_stops_before_output(self):
        for tool, name in ((arrival, arrival.MEAS_FILE), (calibration, calibration.RECORD_FILE)):
            record = self.root / name
            denied = PermissionError(errno.EACCES, "permission denied", str(record))
            for flags in ([], ["--check"]):
                with self.subTest(tool=tool.__name__, flags=flags):
                    stderr, output, prompt = io.StringIO(), Mock(), Mock()
                    with patch.object(Path, "stat", side_effect=denied), contextlib.redirect_stderr(stderr):
                        code = tool.main(["--dir", str(self.root), *flags], input_fn=prompt, out=output)
                    self.assert_file_error(code, stderr.getvalue(), record)
                    output.assert_not_called()
                    prompt.assert_not_called()
                    self.assertEqual(list(self.root.iterdir()), [])

    def test_transcript_creation_denied_before_mock_io(self):
        for tool in (calibration, serial_check):
            with self.subTest(tool=tool.__name__):
                stderr, nano = io.StringIO(), Mock()
                denied = PermissionError(errno.EACCES, "permission denied", str(self.root))
                with patch.object(tool, "MockNano", return_value=nano), \
                        patch.object(tool, "NamedTemporaryFile", side_effect=denied), \
                        contextlib.redirect_stderr(stderr):
                    code = tool.main(["--dir", str(self.root)])
                self.assert_file_error(code, stderr.getvalue(), self.root)
                self.assertEqual(nano.mock_calls, [])
                self.assertEqual(list(self.root.iterdir()), [])

    def test_transcript_write_failure_stops_before_first_command(self):
        for tool in (calibration, serial_check):
            with self.subTest(tool=tool.__name__):
                transcript = self.root / "mock.jsonl"
                stderr = io.StringIO()
                nano = Mock()
                nano.readline.return_value = (tool.HELP + "\r\n").encode("ascii")
                temporary = MagicMock()
                log = temporary.__enter__.return_value
                log.name = str(transcript)
                log.write.side_effect = OSError(errno.ENOSPC, "no space left", str(transcript))
                with patch.object(tool, "MockNano", return_value=nano), \
                        patch.object(tool, "NamedTemporaryFile", return_value=temporary), \
                        contextlib.redirect_stderr(stderr), contextlib.redirect_stdout(io.StringIO()):
                    code = tool.main(["--dir", str(self.root)])
                self.assert_file_error(code, stderr.getvalue(), transcript)
                nano.readline.assert_called_once_with()
                nano.write.assert_not_called()
                temporary.__exit__.assert_called_once()
                self.assertEqual(list(self.root.iterdir()), [])

    def test_calibration_replace_denied_preserves_record_and_transcript(self):
        record = self.root / calibration.RECORD_FILE
        contents = b'{"schema": "servo-calibration-record/1", "channels": {}}'
        record.write_bytes(contents)
        stderr, prompt = io.StringIO(), Mock()
        denied = PermissionError(errno.EACCES, "permission denied", str(record))
        with patch.object(calibration.os, "replace", side_effect=denied), contextlib.redirect_stderr(stderr):
            code = calibration.main(["--dir", str(self.root)], input_fn=prompt, out=Mock())

        self.assert_file_error(code, stderr.getvalue(), record)
        self.assertEqual(record.read_bytes(), contents)
        prompt.assert_not_called()
        transcript, = self.root.glob("calibration_mock_*.jsonl")
        self.assertEqual(len(transcript.read_text(encoding="utf-8").splitlines()), 2)
        self.assertEqual(set(self.root.iterdir()), {record, transcript})


if __name__ == "__main__":
    unittest.main()
