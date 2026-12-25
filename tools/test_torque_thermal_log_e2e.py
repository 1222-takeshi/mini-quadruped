#!/usr/bin/env python3
"""Exercise the thermal log CLI with temporary, synthetic CSV captures."""
import csv
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


ANALYZER = Path(__file__).resolve().with_name("torque_thermal_log.py")
BASE_COLUMNS = ("time_s", "temp_c", "current_a")
HOLD_ROWS = (
    (0, 25, 1, 18),
    (10, 29, 2, 20),
    (20, 33, 2, 22),
    (50, 34, 2, 20),
    (60, 35, 3, 20),
)
CYCLE_ROWS = (
    (0, 25, 0, 30),
    (10, 26, 3, -40),
    (20, 28, 4, 0),
    (30, 27, 0, 40),
    (40, 26, 0, -30),
)


class ThermalLogSyntheticE2ETest(unittest.TestCase):
    def setUp(self):
        captures = tempfile.TemporaryDirectory()
        self.addCleanup(captures.cleanup)
        self.directory = Path(captures.name)

    def write_capture(self, mode, load_column, rows, filename=None):
        path = self.directory / (filename or f"{mode}.csv")
        with path.open("w", encoding="utf-8", newline="") as capture:
            capture.write(f"# source: synthetic\n# mode: {mode}\n")
            writer = csv.writer(capture, lineterminator="\n")
            writer.writerow((*BASE_COLUMNS, load_column))
            writer.writerows(rows)
        return path

    def analyze(self, path, *options):
        return subprocess.run(
            [sys.executable, str(ANALYZER), path.name, *options],
            cwd=self.directory,
            capture_output=True,
            text=True,
            timeout=10,
        )

    def assert_summary(self, result, mode, expected):
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stderr, "")
        lines = result.stdout.splitlines()
        self.assertIn("source: synthetic", lines)
        self.assertIn(
            f"Mode: {mode}; statistics are per sample, not time weighted", lines
        )
        for line in expected:
            self.assertIn(line, lines)
        self.assertEqual(
            lines[-2:],
            [
                "Continuous torque: UNKNOWN (no acceptance criterion is defined; "
                "see docs/LARGE_CONTINUOUS_TORQUE.md section 6)",
                "Thermal feasibility: unresolved (this tool summarises data only)",
            ],
        )
        self.assertNotRegex(result.stdout, r"(?i)\b(pass|fail|ok)\b")

    def test_hold_capture_reports_gap_and_tail_slope(self):
        hold = self.write_capture("hold", "torque_kgcm", HOLD_ROWS)
        result = self.analyze(hold, "--tail", "0.5", "--gap-factor", "2.5")

        # The tail contains 50 s and 60 s, with a one-degree increase.
        self.assert_summary(result, "hold", [
            "Rows: 5 data, 5 in time order",
            "Duration 60.000 s, step median 10.000 s, max 30.000 s",
            "Gaps over 2.5 x median step: after 20.000 s (30.000 s)",
            "temp_c: start 25.000, end 35.000, max 35.000, rise 10.000; "
            "slope 6.000 C/min over last 10.000 s (no steady-state judgement)",
            "current_a: n 5, mean 2.000, rms 2.098, max 3.000",
            "torque_kgcm hold: n 5, mean 20.000, min 18.000, max 22.000",
        ])
        self.assertNotIn("torque_kgcm cycle:", result.stdout)

    def test_cycle_capture_reports_signed_load_feedback(self):
        cycle = self.write_capture("cycle", "load_raw", CYCLE_ROWS)
        result = self.analyze(cycle)

        # Load feedback squares sum to 5000 across five samples.
        self.assert_summary(result, "cycle", [
            "Rows: 5 data, 5 in time order",
            "temp_c: start 25.000, end 26.000, max 28.000, rise 1.000; "
            "slope n/a (no steady-state judgement)",
            "current_a: n 5, mean 1.400, rms 2.236, max 4.000",
            "load_raw cycle: n 5, rms 31.623, peak |x| 40.000",
        ])
        self.assertNotIn("load_raw hold:", result.stdout)
        self.assertNotIn("torque_kgcm", result.stdout)

    def test_cut_during_final_row_reports_missing_readings(self):
        path = self.write_capture("hold", "torque_kgcm", HOLD_ROWS)
        capture = path.read_bytes()
        cut = capture.index(b"60,35,") + len(b"60,35,")
        path.write_bytes(capture[:cut])

        result = self.analyze(path)
        self.assert_summary(result, "hold", [
            "Rows: 5 data, 5 in time order",
            "Cells current_a: 1 missing, 0 invalid",
            "Cells torque_kgcm: 1 missing, 0 invalid",
            "current_a: n 4, mean 1.750, rms 1.803, max 2.000",
            "torque_kgcm hold: n 4, mean 20.000, min 18.000, max 22.000",
        ])

    def test_missing_all_temperatures_reports_no_valid_samples(self):
        path = self.write_capture(
            "hold",
            "torque_kgcm",
            (
                (0, "", 1, 20),
                (10, "", 2, 20),
                (20, "", 3, 20),
            ),
        )
        result = self.analyze(path)
        self.assert_summary(result, "hold", [
            "Rows: 3 data, 3 in time order",
            "Cells temp_c: 3 missing, 0 invalid",
            "temp_c: no valid samples",
            "current_a: n 3, mean 2.000, rms 2.160, max 3.000",
            "torque_kgcm hold: n 3, mean 20.000, min 20.000, max 20.000",
        ])

    def test_malformed_or_truncated_capture_stops_without_summary(self):
        malformed = self.write_capture("hold", "torque_nm", HOLD_ROWS)
        truncated = self.write_capture("cycle", "load_raw", CYCLE_ROWS)
        capture = truncated.read_bytes()
        truncated.write_bytes(capture[:capture.index(b"0,25,0,30")])
        no_valid_times = self.write_capture(
            "hold",
            "torque_kgcm",
            (
                ("", 25, 1, 20),
                ("bad", 26, 2, 20),
            ),
            filename="no_valid_times.csv",
        )

        for path, diagnostic in (
            (malformed, "error: bad header"),
            (truncated, "error: cannot aggregate log: no valid timestamps"),
            (no_valid_times, "error: cannot aggregate log: no valid timestamps"),
        ):
            with self.subTest(path=path.name):
                result = self.analyze(path)
                self.assertEqual(result.returncode, 1, result.stderr)
                self.assertEqual(result.stdout, "")
                self.assertTrue(result.stderr.startswith(diagnostic), result.stderr)


if __name__ == "__main__":
    unittest.main()
