#!/usr/bin/env python3
"""Check the host command-rate report against the Nano settings and test cycles."""

import itertools
import math
import os
import re
import shlex
import subprocess
import tempfile
import unittest
from pathlib import Path

SOFTWARE = Path(__file__).resolve().parents[1]
SKETCH = SOFTWARE / "firmware/quadruped_nano/quadruped_nano.ino"
JOINTS = tuple(itertools.product(("FL", "FR", "RL", "RR"), ("hip", "knee")))

WRAP_CYCLE = r"""
#include "gait.hpp"
namespace quadruped {
const char* leg_name(Leg) { return "FL"; }
std::vector<std::array<double, kServoCount>> generate_cycle(const GaitConfig&) {
    return {{0.0}, {3.0}, {8.0}};
}
}
"""


def run_report(binary, *sources):
    flags = shlex.split(os.environ.get("CXXFLAGS", "-std=c++17 -Wall -Wextra -O2"))
    subprocess.run(
        ["g++", *flags, "-I", SOFTWARE, SOFTWARE / "tools/servo_command_rates.cpp",
         *sources, "-o", binary],
        check=True,
    )
    timing, _, *rows = subprocess.check_output([binary], text=True).splitlines()
    return timing, [row.split() for row in rows]


class ServoCommandRatesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        cls.build = Path(temp.name)
        cls.timing, cls.rows = run_report(
            cls.build / "report", SOFTWARE / "gait.cpp", SOFTWARE / "leg_ik.cpp"
        )
        cls.sketch = SKETCH.read_text(encoding="utf-8")

    def test_nominal_timing_and_all_runtime_corners(self):
        cycle_ms, update_ms = [
            int(re.search(rf"\b{name}\s*=\s*(\d+)\s*;", self.sketch)[1])
            for name in ("CYCLE_MS", "UPDATE_MS")
        ]
        self.assertIn(
            f"CYCLE_MS={cycle_ms}, UPDATE_MS={update_ms}, samples={cycle_ms // update_ms}",
            self.timing,
        )
        bounds = re.findall(r"parseInRange\(args, (-?[\d.]+)f, (-?[\d.]+)f, \w+\)", self.sketch)
        cases = [("default", 36, 0.5, 0), *(
            ("corner", *params) for params in itertools.product(
                *(tuple(map(float, pair)) for pair in bounds)
            )
        )]
        self.assertEqual(len(cases), 9)
        expected = [(*case, *joint) for case in cases for joint in JOINTS]
        actual = [(r[0], *map(float, r[1:4]), *r[4:6]) for r in self.rows]
        self.assertCountEqual(actual, expected)
        for row in self.rows:
            lo, hi, step, rate = map(float, row[6:])
            self.assertTrue(all(map(math.isfinite, (lo, hi, step, rate))), row)
            self.assertLessEqual(lo, hi, row)
            self.assertAlmostEqual(rate, step * 1000 / update_ms, delta=0.026)

    def test_default_and_corner_statistics(self):
        rows = {(r[0], *map(float, r[1:4]), *r[4:6]): tuple(map(float, r[6:]))
                for r in self.rows}
        self.assertEqual(rows["default", 36, 0.5, 0, "FL", "hip"],
                         (38.271, 69.283, 1.468, 73.396))
        self.assertEqual(rows["default", 36, 0.5, 0, "FL", "knee"],
                         (122.214, 150.593, 2.349, 117.459))
        self.assertEqual(rows["corner", 60, 0.75, 0.6, "FR", "knee"],
                         (94.367, 150.593, 8.115, 405.747))
        self.assertEqual(rows["corner", 60, 0.75, -0.6, "FL", "knee"],
                         rows["corner", 60, 0.75, 0.6, "FR", "knee"])

    def test_largest_step_can_cross_cycle_wrap(self):
        source = self.build / "wrap.cpp"
        source.write_text(WRAP_CYCLE, encoding="utf-8")
        _, rows = run_report(self.build / "wrap", source)
        self.assertEqual(tuple(map(float, rows[0][6:])), (0.0, 8.0, 8.0, 400.0))


if __name__ == "__main__":
    unittest.main()
