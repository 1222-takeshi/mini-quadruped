#!/usr/bin/env python3
"""Regression checks for the Nano gait transition report."""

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
JOINTS = set(itertools.product(("FL", "FR", "RL", "RR"), ("hip", "knee")))


class GaitTransitionJumpsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sketch = (SOFTWARE / "firmware/quadruped_nano/quadruped_nano.ino").read_text(
            encoding="utf-8"
        )
        cls.cycle_ms, cls.update_ms = (
            int(re.search(rf"\b{name}\s*=\s*(\d+)\s*;", sketch)[1])
            for name in ("CYCLE_MS", "UPDATE_MS")
        )
        bounds = re.findall(r"parseInRange\(args, (-?[\d.]+)f, (-?[\d.]+)f, \w+\)", sketch)
        default = tuple(float(re.search(rf"\b{name}\s*=\s*([\d.]+);", sketch)[1])
                        for name in ("STRIDE", "DUTY", "TURN"))
        cls.configs = [default, *itertools.product(*(map(float, pair) for pair in bounds))]

        with tempfile.TemporaryDirectory() as temp:
            binary = Path(temp) / "report"
            flags = shlex.split(os.environ.get("CXXFLAGS", "-std=c++17 -Wall -Wextra -O2"))
            subprocess.run(["g++", *flags, "tools/gait_transition_jumps.cpp", "gait.cpp",
                            "leg_ik.cpp", "-o", binary], cwd=SOFTWARE, check=True)
            cls.timing, *lines = subprocess.check_output([binary], text=True).splitlines()
        cls.cases = {int(index): tuple(map(float, params)) for _, index, *params in
                     (line.split() for line in lines if line.startswith("config "))}
        cls.rows = {}
        for line in lines[len(cls.cases) + 1:]:
            case, leg, joint, before, after, old_ms, new_ms, jump = line.split()
            key = (case, leg, joint)
            if key in cls.rows:
                raise AssertionError(f"Duplicate row {key}")
            cls.rows[key] = (before, after, int(old_ms), int(new_ms), float(jump))

    def test_configs_and_transition_witnesses(self):
        self.assertIn(f"CYCLE_MS={self.cycle_ms}, UPDATE_MS={self.update_ms}", self.timing)
        self.assertEqual(len(self.configs), 9)
        self.assertEqual(self.cases, dict(enumerate(self.configs)))
        scenarios = ("n->g", "c->g", "g->n", "g->c", "g-off", "u-same", "u-next")
        self.assertEqual(set(self.rows), {(case, *joint) for case in scenarios for joint in JOINTS})
        for (case, *joint), (before, after, old_ms, new_ms, jump) in self.rows.items():
            with self.subTest(case=case, joint=joint):
                self.assertTrue(math.isfinite(jump) and jump >= 0)
                self.assertIn(old_ms, range(self.cycle_ms))
                step = self.update_ms if case == "u-next" else 0
                self.assertEqual(new_ms, (old_ms + step) % self.cycle_ms)
                if case.startswith("u-"):
                    self.assertIn(int(before), self.cases)
                    self.assertIn(int(after), self.cases)
                    self.assertNotEqual(before, after)
                elif case == "g-off":
                    self.assertEqual(before, after)
                    self.assertEqual(jump, 0)
                else:
                    reverse = "->".join(reversed(case.split("->")))
                    self.assertEqual(self.rows[(reverse, *joint)],
                                     (after, before, new_ms, old_ms, jump))

    def test_maxima(self):
        for case, hip, knee in (("n->g", 44.224, 31.457), ("c->g", 59.340, 60.593),
                                ("u-same", 44.597, 56.227), ("u-next", 46.530, 56.141)):
            for leg, joint in JOINTS:
                with self.subTest(case=case, leg=leg, joint=joint):
                    self.assertEqual(self.rows[case, leg, joint][-1],
                                     hip if joint == "hip" else knee)


if __name__ == "__main__":
    unittest.main()
