#!/usr/bin/env python3
"""Check the Nano gait-tick log analyzer with synthetic logs only."""
import contextlib
import io
import tempfile
import unittest
from pathlib import Path

import nano_tick_timing as tool


def write(directory, name, rows, meta="# phase: steady\n", header="seq,t_start_us,dur_us\n"):
    path = Path(directory) / name
    path.write_text(meta + header + "".join(f"{s},{t},{d}\n" for s, t, d in rows))
    return str(path)


def run(*argv):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        code = tool.main(list(argv))
    return code, out.getvalue(), err.getvalue()


class NanoTickTimingTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)

    def test_summary_and_footer_without_pass_line(self):
        rows = [(i, 1000 + 20000 * i, 3000 + 4 * (i % 3)) for i in range(10)]
        code, out, _ = run(write(self.dir.name, "a.csv", rows))
        self.assertEqual(code, 0)
        self.assertIn("phase=steady", out)
        self.assertIn("dur_us    n=10 min=3000 median=3004 ", out)
        self.assertIn("spacing_us n=9 min=20000 median=20000 ", out)
        self.assertIn("UNKNOWN", out)
        self.assertNotIn("PASSED", out.upper())
        self.assertNotIn("FAIL", out.upper())

    def test_empty_overhead_is_reported_not_subtracted(self):
        empty = write(self.dir.name, "e.csv", [(i, 100 * i, 4) for i in range(5)])
        log = write(self.dir.name, "a.csv", [(i, 20000 * i, 3004) for i in range(5)])
        _, out, _ = run(log, "--empty", empty)
        self.assertIn("dur_us    n=5 min=3004 median=3004 ", out)
        self.assertIn("overhead (empty median) = 4 us; median dur minus overhead = 3000 us", out)

    def test_micros_wrap_and_sequence_faults(self):
        rows = [(0, tool.WRAP - 10000, 3000), (1, 10000, 3000), (3, 30000, 65535), (3, 50000, 3000)]
        _, out, _ = run(write(self.dir.name, "w.csv", rows))
        self.assertIn("spacing_us n=3 min=20000 median=20000 ", out)
        self.assertIn("clamped=1 missing_seq=1 non_monotonic_seq=1", out)

    def test_bad_files_are_errors(self):
        good = write(self.dir.name, "g.csv", [(0, 0, 5)])
        cases = {
            "header": write(self.dir.name, "h.csv", [(0, 0, 5)], header="seq,t_us,dur\n"),
            "cells": Path(self.dir.name, "c.csv"),
            "range": write(self.dir.name, "r.csv", [(0, 0, 70000)]),
            "none": write(self.dir.name, "n.csv", []),
            "missing": str(Path(self.dir.name, "absent.csv")),
        }
        cases["cells"].write_text("seq,t_start_us,dur_us\n0,1,x\n")
        for name, path in cases.items():
            with self.subTest(name):
                code, out, err = run(str(path), good)
                self.assertEqual(code, 1)
                self.assertIn(str(path), err)
                self.assertIn("g.csv", out)  # other files still summarised


if __name__ == "__main__":
    unittest.main()
