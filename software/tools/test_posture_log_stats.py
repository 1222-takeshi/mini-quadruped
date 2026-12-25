#!/usr/bin/env python3
"""Tests for software/tools/posture_log_stats.py using synthetic logs (no hardware).

These pin the current behaviour of the tool. They do not encode the POSTURE.md
adoption criterion (30% RMS reduction); they only check the numbers and text the
tool prints.
"""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import posture_log_stats as pls  # noqa: E402

TOOL = HERE / "posture_log_stats.py"
SAMPLE = HERE / "sample_posture_log.txt"
SAMPLE_STATS = (
    "Sample count: 12\n"
    "Pitch RMS: 2.160 deg\n"
    "Roll RMS: 4.320 deg\n"
    "Peak |pitch|: 3.000 deg\n"
    "Peak |roll|: 6.000 deg\n"
)
VALID = b"P 1.00 R -2.00\nP -3.00 R 4.00\nP 2.00 R 0.00\nP 0.00 R -1.00\nP -1.00 R 2.00\nP 1.00 R 1.00\n"


def run_tool(*args):
    return subprocess.run([sys.executable, str(TOOL), *map(str, args)],
                          capture_output=True, text=True)


class PostureLogStatsTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.tmp = Path(self._tmp.name)

    def tearDown(self):
        self._tmp.cleanup()

    def log(self, name, data):
        path = self.tmp / name
        path.write_bytes(data if isinstance(data, bytes) else data.encode())
        return path

    def assertStats(self, stats, count, pitch_rms, roll_rms, peak_pitch, peak_roll):
        self.assertEqual(stats[0], count)
        for got, want in zip(stats[1:], (pitch_rms, roll_rms, peak_pitch, peak_roll)):
            self.assertAlmostEqual(got, want, places=9)

    # Statistics
    def test_sample_log_matches_documented_values(self):
        self.assertStats(pls.read_stats(SAMPLE), 12, (56 / 12) ** 0.5, (224 / 12) ** 0.5, 3.0, 6.0)
        result = run_tool(SAMPLE)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout, SAMPLE_STATS)

    def test_same_file_comparison_is_zero_change(self):
        result = run_tool(SAMPLE, SAMPLE)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout, f"Baseline ({SAMPLE})\n{SAMPLE_STATS}\nTrial ({SAMPLE})\n{SAMPLE_STATS}"
                         "\nPitch RMS change: +0.00%\nRoll RMS change: +0.00%\n")

    def test_known_rms_change_per_axis(self):
        base = self.log("base.txt", "P 2 R 4\n" * 4)
        trial = self.log("trial.txt", "P 1 R 2\n" * 4)
        result = run_tool(base, trial)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(result.stdout.endswith("Pitch RMS change: -50.00%\nRoll RMS change: -50.00%\n"))
        self.assertEqual(pls.rms_change(2.0, 3.0), "+50.00%")

    def test_zero_baseline_rms_is_undefined(self):
        base = self.log("zero.txt", "P 0 R 0\n" * 3)
        trial = self.log("trial.txt", "P 1 R 1\n")
        result = run_tool(base, trial)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Pitch RMS change: undefined (baseline RMS is zero)\n", result.stdout)
        self.assertIn("Roll RMS change: undefined (baseline RMS is zero)\n", result.stdout)

    def test_zero_baseline_pitch_rms_computes_roll_change(self):
        base = self.log("zero_pitch.txt", "P 0 R 4\n" * 3)
        trial = self.log("trial.txt", "P 1 R 2\n" * 3)
        result = run_tool(base, trial)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(
            result.stdout.endswith(
                "Pitch RMS change: undefined (baseline RMS is zero)\n"
                "Roll RMS change: -50.00%\n"
            ),
            result.stdout,
        )

    def test_zero_baseline_roll_rms_computes_pitch_change(self):
        base = self.log("zero_roll.txt", "P 4 R 0\n" * 3)
        trial = self.log("trial.txt", "P 2 R 1\n" * 3)
        result = run_tool(base, trial)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(
            result.stdout.endswith(
                "Pitch RMS change: -50.00%\n"
                "Roll RMS change: undefined (baseline RMS is zero)\n"
            ),
            result.stdout,
        )

    def test_peaks_use_absolute_values(self):
        self.assertStats(pls.read_stats(self.log("neg.txt", "P -5 R 1\nP 3 R -7\n")),
                         2, (34 / 2) ** 0.5, (50 / 2) ** 0.5, 5.0, 7.0)

    def test_exponent_notation_is_accepted(self):
        self.assertStats(pls.read_stats(self.log("exp.txt", "P 1e0 R 2e0\n")), 1, 1.0, 2.0, 1.0, 2.0)

    # Missing and malformed lines are skipped silently
    def test_header_and_status_lines_are_not_counted(self):
        noise = ("cmds: n=neutral, c=center90, s <ch> <deg>, g=gait on/off, p=posture log on/off, ?=help\n"
                 "log on\ngait on\nno imu\nlog off\n")
        self.assertStats(pls.read_stats(self.log("noise.txt", noise.encode() + VALID)),
                         *pls.read_stats(self.log("clean.txt", VALID)))

    def test_misshapen_lines_are_not_counted(self):
        bad = "P 1 R\nP 1 X 2\np 1 r 2\nP 1 R 2 extra\n"
        self.assertEqual(pls.read_stats(self.log("shape.txt", bad + "P 3 R 4\n"))[0], 1)

    def test_invalid_numbers_are_not_counted(self):
        bad = "P abc R 1\nP nan R 1\nP 1 R inf\nP ovf R 0\nP 1 R -inf\n"
        self.assertStats(pls.read_stats(self.log("num.txt", bad + "P 3 R 4\n")), 1, 3.0, 4.0, 3.0, 4.0)

    def test_valid_lines_alone_decide_stats_when_mixed_with_broken_ones(self):
        mixed = b"P 1 R\n" + VALID[:30] + b"P nan R 1\n\n" + VALID[30:] + b"garbage\nP 1 R 2 3\n"
        self.assertStats(pls.read_stats(self.log("mixed.txt", mixed)), *pls.read_stats(self.log("clean.txt", VALID)))

    def test_crlf_line_endings_match_lf(self):
        crlf = self.log("crlf.txt", VALID.replace(b"\n", b"\r\n"))
        self.assertStats(pls.read_stats(crlf), *pls.read_stats(self.log("lf.txt", VALID)))

    def test_invalid_bytes_do_not_stop_parsing(self):
        data = b"\xff\xfe\n" + VALID + b"P 9 R 9\xff\n"
        # The line with a trailing invalid byte no longer parses as a number and is skipped.
        self.assertStats(pls.read_stats(self.log("bytes.txt", data)), *pls.read_stats(self.log("clean.txt", VALID)))

    # Inputs that give no statistics
    def test_no_posture_lines_exits_with_error(self):
        for name, data in (("empty.txt", ""), ("header.txt", "log on\nlog off\n")):
            with self.subTest(name=name):
                path = self.log(name, data)
                with self.assertRaises(ValueError):
                    pls.read_stats(path)
                result = run_tool(path)
                self.assertEqual(result.returncode, 1)
                self.assertEqual(result.stdout, "")
                self.assertIn("no posture lines found", result.stderr)

    def test_trial_without_posture_lines_exits_with_error(self):
        result = run_tool(SAMPLE, self.log("empty.txt", ""))
        self.assertEqual(result.returncode, 1)
        self.assertEqual(result.stdout, "")
        self.assertIn("no posture lines found", result.stderr)

    def test_missing_file_exits_with_error(self):
        missing = self.tmp / "missing.txt"
        result = run_tool(missing)
        self.assertEqual(result.returncode, 1)
        self.assertEqual(result.stdout, "")
        self.assertIn(str(missing), result.stderr)


if __name__ == "__main__":
    unittest.main()
