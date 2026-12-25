#!/usr/bin/env python3
"""Tests for tools/torque_thermal_log.py. Synthetic logs only; no servo was measured."""
import contextlib
import io
import re
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import torque_thermal_log as tl  # noqa: E402

HEAD = "time_s,temp_c,current_a,torque_kgcm"
HOLD = ["0,25,1.0,26", "1,26,1.0,26", "2,27,1.0,26", "3,28,1.0,26", "4,29,1.0,26"]


def log(rows, head=HEAD, mode="hold"):
    meta = ["# source: synthetic"] + ([f"# mode: {mode}"] if mode else [])
    return "\n".join(meta + [head] + rows) + "\n"


class SummaryTest(unittest.TestCase):
    def test_complete_hold_log(self):
        out = tl.summarise(log(HOLD), tail=0.5)
        for line in [
            "mode: hold", "source: synthetic", "Rows: 5 data, 5 in time order",
            "Time not increasing: backwards at lines [], duplicate at lines []",
            "Duration 4.000 s, step median 1.000 s, max 1.000 s",
            "Gaps over 2 x median step: none",
            "temp_c: start 25.000, end 29.000, max 29.000, rise 4.000; "
            "slope 60.000 C/min over last 2.000 s (no steady-state judgement)",
            "current_a: n 5, mean 1.000, rms 1.000, max 1.000",
            "torque_kgcm hold: n 5, mean 26.000, min 26.000, max 26.000",
        ]:
            self.assertIn(line, out)
        self.assertFalse(any("cycle:" in line or line.startswith("Cells") for line in out))
        self.assertEqual(out[-2:], list(tl.FOOTER))

    def test_cycle_log_with_load_feedback(self):
        rows = ["0,25,1,30,100", "1,25,2,-40,200", "2,25,1,30,100", "3,25,2,-40,200"]
        out = tl.summarise(log(rows, HEAD + ",load_raw", "cycle"))
        self.assertIn("torque_kgcm cycle: n 4, rms 35.355, peak |x| 40.000", out)
        self.assertIn("load_raw cycle: n 4, rms 158.114, peak |x| 200.000", out)
        self.assertIn("current_a: n 4, mean 1.500, rms 1.581, max 2.000", out)
        self.assertIn("temp_c: start 25.000, end 25.000, max 25.000, rise 0.000; "
                      "slope n/a (no steady-state judgement)", out)
        self.assertFalse(any(" hold:" in line for line in out))

    def test_load_raw_only_and_no_mode_shows_both(self):
        out = tl.summarise(log(["0,25,1,7", "1,25,1,-9"], "time_s,temp_c,current_a,load_raw", ""))
        self.assertIn("load_raw hold: n 2, mean -1.000, min -9.000, max 7.000", out)
        self.assertIn("load_raw cycle: n 2, rms 8.062, peak |x| 9.000", out)
        self.assertIn("Mode: not given (hold and cycle shown); "
                      "statistics are per sample, not time weighted", out)

    def test_missing_and_invalid_cells(self):
        rows = list(HOLD)
        rows[1] = "1,,1.0,abc"
        rows[2] = "2,27,1.0,nan"
        rows[3] = "3,28,,inf"
        out = tl.summarise(log(rows))
        self.assertIn("Cells temp_c: 1 missing, 0 invalid", out)
        self.assertIn("Cells current_a: 1 missing, 0 invalid", out)
        self.assertIn("Cells torque_kgcm: 0 missing, 3 invalid", out)
        self.assertIn("torque_kgcm hold: n 2, mean 26.000, min 26.000, max 26.000", out)
        self.assertIn("current_a: n 4, mean 1.000, rms 1.000, max 1.000", out)

    def test_short_row_counts_as_missing(self):
        out = tl.summarise(log(HOLD[:4] + ["4,29"]))
        self.assertIn("Cells current_a: 1 missing, 0 invalid", out)
        self.assertIn("Cells torque_kgcm: 1 missing, 0 invalid", out)

    def test_mixed_log_valid_times_all_temps_missing(self):
        rows = ["0,,1.0,26", "1,,1.0,26", "2,,1.0,26"]
        out = tl.summarise(log(rows))
        self.assertIn("Rows: 3 data, 3 in time order", out)
        self.assertIn("Cells temp_c: 3 missing, 0 invalid", out)
        self.assertIn("temp_c: no valid samples", out)
        self.assertIn("current_a: n 3, mean 1.000, rms 1.000, max 1.000", out)
        self.assertIn("torque_kgcm hold: n 3, mean 26.000, min 26.000, max 26.000", out)
        self.assertEqual(out[-2:], list(tl.FOOTER))
        self.assertIsNone(re.search(r"\b(PASS|FAIL|OK)\b", "\n".join(out), re.I))

    def test_no_valid_temp_c_with_invalid_and_unusable_time_rows(self):
        rows = ["0,nan,1.0,26", "1,bad,2.0,26", ",25,1.0,26", "2,,3.0,26"]
        out = tl.summarise(log(rows))
        self.assertIn("Rows: 4 data, 3 in time order", out)
        self.assertIn("Cells time_s: 1 missing, 0 invalid", out)
        self.assertIn("Cells temp_c: 1 missing, 2 invalid", out)
        self.assertIn("temp_c: no valid samples", out)
        self.assertIn("current_a: n 3, mean 2.000, rms 2.160, max 3.000", out)
        self.assertEqual(out[-2:], list(tl.FOOTER))

    def test_no_valid_timestamps_explains_aggregation_impossible(self):
        cases = [
            log([]),
            log([",25,1,26", "x,26,1,26", "nan,27,1,26", "inf,28,1,26"]),
        ]
        for text in cases:
            with self.subTest(text=text):
                with self.assertRaises(tl.LogError) as ctx:
                    tl.summarise(text)
                msg = str(ctx.exception)
                self.assertIn("cannot aggregate", msg)
                self.assertIn("no valid timestamps", msg)
                self.assertIn("time_s", msg)

    def test_time_backwards_duplicate_and_missing(self):
        rows = ["0,25,1,26", "1,26,1,26", "1,26,1,26", "0.5,26,1,26", ",27,1,26", "2,27,1,26"]
        out = tl.summarise(log(rows))  # data rows start on line 4
        self.assertIn("Time not increasing: backwards at lines [7], duplicate at lines [6]", out)
        self.assertIn("Cells time_s: 1 missing, 0 invalid", out)
        self.assertIn("Rows: 6 data, 3 in time order", out)

    def test_gap_is_listed(self):
        rows = ["0,25,1,26", "1,25,1,26", "2,25,1,26", "12,25,1,26", "13,25,1,26"]
        out = tl.summarise(log(rows))
        self.assertIn("Gaps over 2 x median step: after 2.000 s (10.000 s)", out)
        self.assertIn("Duration 13.000 s, step median 1.000 s, max 10.000 s", out)

    def test_bom_and_crlf_match_plain(self):
        plain = log(HOLD)
        self.assertEqual(tl.summarise("﻿" + plain.replace("\n", "\r\n")), tl.summarise(plain))

    def test_rejected_files(self):
        bad = [
            "",
            "# source: synthetic\n",
            log([], "time_s,temp_c,current_a"),
            log(HOLD, "time_s,temp_c,current_a,torque_nm"),
            log(HOLD, "time_s,temp_c,torque_kgcm"),
            log(HOLD, HEAD + ",torque_kgcm"),
            log(HOLD, mode="walk"),
            log([",25,1,26", "x,25,1,26"]),
            log([]),
        ]
        for text in bad:
            with self.subTest(text=text):
                with self.assertRaises(tl.LogError):
                    tl.summarise(text)

    def test_footer_fixed_and_no_verdict_words(self):
        cases = [log(HOLD), log(HOLD, mode="cycle"), log(HOLD, mode=""),
                 log(["0,25,0,0", "1,25,0,0"])]
        for text in cases:
            out = tl.summarise(text)
            self.assertEqual(out, tl.summarise(text))
            self.assertEqual(out[-2:], list(tl.FOOTER))
            self.assertIsNone(re.search(r"\b(PASS|FAIL|OK)\b", "\n".join(out), re.I))


class CliTest(unittest.TestCase):
    def test_exit_codes(self):
        with tempfile.TemporaryDirectory() as d:
            good, bad = Path(d) / "good.csv", Path(d) / "bad.csv"
            good.write_text(log(HOLD), encoding="utf-8")
            bad.write_text(log(HOLD, "time_s,temp_c"), encoding="utf-8")
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(tl.main([str(good)]), 0)
                self.assertEqual(tl.main([str(bad)]), 1)
                self.assertEqual(tl.main([str(Path(d) / "absent.csv")]), 1)

    def test_cli_missing_temp_and_no_valid_timestamps(self):
        with tempfile.TemporaryDirectory() as d:
            no_temp = Path(d) / "no_temp.csv"
            no_time = Path(d) / "no_time.csv"
            no_temp.write_text(log(["0,,1.0,26", "1,,1.0,26"]), encoding="utf-8")
            no_time.write_text(log([",25,1.0,26", "bad,26,1.0,26"]), encoding="utf-8")

            stdout, stderr = io.StringIO(), io.StringIO()
            with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
                code = tl.main([str(no_temp)])
            self.assertEqual(code, 0)
            self.assertEqual(stderr.getvalue(), "")
            lines = stdout.getvalue().splitlines()
            self.assertIn("temp_c: no valid samples", lines)
            self.assertEqual(lines[-2:], list(tl.FOOTER))

            stdout, stderr = io.StringIO(), io.StringIO()
            with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
                code = tl.main([str(no_time)])
            self.assertEqual(code, 1)
            self.assertEqual(stdout.getvalue(), "")
            self.assertIn("cannot aggregate", stderr.getvalue())
            self.assertIn("no valid timestamps", stderr.getvalue())


if __name__ == "__main__":
    unittest.main()
