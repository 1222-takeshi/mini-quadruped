#!/usr/bin/env python3
"""Check the host-only gait tick operation-count and timing probe."""

import math
import os
import shlex
import subprocess
import tempfile
import unittest
from pathlib import Path

SOFTWARE = Path(__file__).resolve().parents[1]


class GaitTickTimingTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as temp:
            binary = Path(temp) / "timing"
            flags = shlex.split(os.environ.get("CXXFLAGS", "-std=c++17 -Wall -Wextra -O2"))
            subprocess.run(["g++", *flags, "-I", "tests/nano_stubs", "tools/gait_tick_timing.cpp",
                            "-o", binary], cwd=SOFTWARE, check=True)
            lines = subprocess.check_output([binary], text=True).splitlines()
        cls.header = lines[:3]
        cls.rows = {}
        for line in lines[3:]:
            words = line.split()
            if words and words[0] != "Mode":
                cls.rows[words[0]] = {
                    "ticks": int(words[1]),
                    "calls": tuple(map(int, words[2:9])),
                    "pwm": int(words[9]),
                    "ns": float(words[10]),
                }

    def test_header_states_scope_and_models(self):
        self.assertIn("CYCLE_MS=1600, UPDATE_MS=20, BLEND_MS=500", self.header[0])
        self.assertIn("Host-only", self.header[1])
        self.assertIn("Not Nano/AVR timing", self.header[2])
        self.assertIn("no pass criteria", self.header[2])

    def test_operation_counts(self):
        self.assertEqual(set(self.rows), {"steady", "pose-blend", "gait-blend"})
        # sqrt, floor, sin, cos, acos, atan2, total.
        self.assertEqual(self.rows["steady"]["calls"], (4, 4, 6, 6, 4, 8, 32))
        self.assertEqual(self.rows["pose-blend"]["calls"], self.rows["steady"]["calls"])
        self.assertEqual(self.rows["gait-blend"]["calls"], (8, 8, 12, 12, 8, 16, 64))
        for row in self.rows.values():
            self.assertEqual(row["pwm"], 8)
            self.assertGreater(row["ticks"], 0)

    def test_host_time_is_reported_without_a_limit(self):
        for mode, row in self.rows.items():
            with self.subTest(mode=mode):
                self.assertTrue(math.isfinite(row["ns"]))
                self.assertGreater(row["ns"], 0.0)


if __name__ == "__main__":
    unittest.main()
