#!/usr/bin/env python3
"""Exercise the posture analyzer CLI with temporary synthetic serial captures.

MockNano supplies command replies. Scripted angles use the firmware's
"P <pitch_deg> R <roll_deg>" format and represent synthetic data only.
"""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from nano_serial_mock import MockNano

ANALYZER = Path(__file__).resolve().parents[1] / "software" / "tools" / "posture_log_stats.py"

BASELINE = ((3, -2.5), (-3, 2.5), (1, -0.5), (-1, 0.5))
TRIAL = ((1.5, -5), (-1.5, 5), (0.5, -1), (-0.5, 1), (-1, -3), (1, 3))


def write_capture(path, samples):
    nano = MockNano(imu_present=True, timeout=0)
    with path.open("wb") as capture:
        capture.write(nano.readline())
        for command in (b"g\n", b"p\n"):
            nano.write(command)
            capture.write(nano.readline())

        # The mock supplies status lines only. Supply the sample rows as
        # logPosture() would print them, including Serial.println's CRLF.
        for pitch, roll in samples:
            capture.write(f"P {pitch:.2f} R {roll:.2f}\r\n".encode("ascii"))

        for command in (b"p\n", b"g\n"):
            nano.write(command)
            capture.write(nano.readline())
    nano.close()


class PostureSyntheticE2ETest(unittest.TestCase):
    def setUp(self):
        captures = tempfile.TemporaryDirectory()
        self.addCleanup(captures.cleanup)
        self.directory = Path(captures.name)
        self.baseline = self.directory / "baseline.log"
        self.trial = self.directory / "trial.log"
        write_capture(self.baseline, BASELINE)
        write_capture(self.trial, TRIAL)

    def analyze(self, trial):
        return subprocess.run(
            [sys.executable, str(ANALYZER), self.baseline.name, trial.name],
            cwd=self.directory,
            capture_output=True,
            text=True,
            timeout=10,
        )

    def test_comparison_reports_known_statistics(self):
        result = self.analyze(self.trial)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stderr, "")
        # Baseline sums of squares: 20 (pitch), 13 (roll), over 4 rows.
        # Trial sums of squares: 7 (pitch), 70 (roll), over 6 rows.
        # Percent changes use the unrounded RMS values.
        self.assertEqual(
            result.stdout,
            "Baseline (baseline.log)\n"
            "Sample count: 4\n"
            "Pitch RMS: 2.236 deg\n"
            "Roll RMS: 1.803 deg\n"
            "Peak |pitch|: 3.000 deg\n"
            "Peak |roll|: 2.500 deg\n"
            "\nTrial (trial.log)\n"
            "Sample count: 6\n"
            "Pitch RMS: 1.080 deg\n"
            "Roll RMS: 3.416 deg\n"
            "Peak |pitch|: 1.500 deg\n"
            "Peak |roll|: 5.000 deg\n"
            "\nPitch RMS change: -51.70%\n"
            "Roll RMS change: +89.47%\n",
        )

    def test_capture_cut_mid_first_sample_stops_comparison(self):
        capture = self.trial.read_bytes()
        cut = capture.index(b" R ") + len(b" R ")
        truncated = self.directory / "truncated-trial.log"
        truncated.write_bytes(capture[:cut])

        result = self.analyze(truncated)
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertEqual(result.stdout, "")
        self.assertIn(
            "truncated-trial.log: no posture lines found (expected P <pitch_deg> R <roll_deg>)",
            result.stderr,
        )


if __name__ == "__main__":
    unittest.main()
