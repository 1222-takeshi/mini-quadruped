#!/usr/bin/env python3
"""Regression checks for the host-only gait blend evaluation."""

import os
import shlex
import subprocess
import tempfile
import unittest
from pathlib import Path

SOFTWARE = Path(__file__).resolve().parents[1]
CASES = ("n>d", "n>L", "d>L", "L>d", "d>S")
HELD = ("c", "s0", "s180", "h0", "h800")
HELD_CASES = tuple(f"{h}>{t}" for h in HELD for t in ("d", "L"))
VARIANTS = [("step", 0)] + [(shape, ms) for shape in ("linear", "smooth")
                            for ms in (200, 500, 1000)]


class GaitBlendEvalTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as temp:
            binary = Path(temp) / "report"
            flags = shlex.split(os.environ.get("CXXFLAGS", "-std=c++17 -Wall -Wextra -O2"))
            subprocess.run(["g++", *flags, "tools/gait_blend_eval.cpp", "gait.cpp",
                            "leg_ik.cpp", "-o", binary], cwd=SOFTWARE, check=True)
            lines = subprocess.check_output([binary], text=True).splitlines()
        cls.rows, cls.refs = {}, {}
        for line in lines:
            words = line.split()
            if words[:1] == ["row"] and words[1] != "Case":
                _, case, shape, dur, joint, start, step, gap0, gap1 = words
                key = (case, shape, int(dur))
                assert key not in cls.rows, key
                cls.rows[key] = (joint, int(start), float(step), float(gap0), float(gap1))
            elif words[:1] == ["ref"] and words[1] != "Cfg":
                cls.refs[words[1]] = float(words[3])

    def test_row_set(self):
        self.assertEqual(set(self.rows),
                         {(c, s, d) for c in CASES + HELD_CASES for s, d in VARIANTS})
        self.assertEqual(set(self.refs), {"d", "L", "S"})

    def test_step_baseline_matches_transition_report(self):
        # gait_transition_jumps reports 44.224 deg for neutral to a corner gait.
        self.assertEqual(self.rows["n>L", "step", 0][2], 44.224)
        for case in CASES + HELD_CASES:
            with self.subTest(case=case):
                self.assertEqual(self.rows[case, "step", 0][4], 0.0)

    def test_blend_endpoints_are_continuous(self):
        for (case, shape, dur), (_, _, _, start_gap, end_gap) in self.rows.items():
            with self.subTest(case=case, shape=shape, dur=dur):
                if shape == "step":
                    self.assertGreater(start_gap, 20.0 if case.startswith("n") else 25.0
                                       if case in CASES else 30.0)
                else:
                    self.assertLess(start_gap, 1e-9)
                    self.assertLess(end_gap, 1e-9)

    def test_blends_reduce_max_step(self):
        for case in CASES:
            baseline = self.rows[case, "step", 0][2]
            for shape in ("linear", "smooth"):
                steps = [self.rows[case, shape, ms][2] for ms in (200, 500, 1000)]
                with self.subTest(case=case, shape=shape):
                    self.assertTrue(all(step < baseline / 3 for step in steps))
                    self.assertGreaterEqual(steps[0], steps[1])
                    self.assertGreaterEqual(steps[1], steps[2] - 1e-9)

    def test_long_blend_approaches_gait_reference(self):
        # Once the blend is slow, the gait's own motion dominates the step.
        for case, cfg in (("n>d", "d"), ("n>L", "L"), ("d>L", "L"), ("L>d", "L")):
            with self.subTest(case=case):
                step = self.rows[case, "smooth", 1000][2]
                self.assertGreaterEqual(step, self.refs[cfg] - 1e-3)
                self.assertLess(step, self.refs[cfg] * 1.2)

    def test_existing_rows_unchanged(self):
        # Spot values from before held-pose starts were added.
        self.assertEqual(self.rows["n>d", "linear", 500][2], 2.400)
        self.assertEqual(self.rows["n>d", "smooth", 500][2], 2.355)
        self.assertEqual(self.rows["n>L", "linear", 500][2], 6.101)
        self.assertEqual(self.rows["n>L", "smooth", 500][2], 5.634)

    def test_held_starts_reduce_max_step(self):
        for case in HELD_CASES:
            baseline = self.rows[case, "step", 0][2]
            for shape in ("linear", "smooth"):
                for ms in (200, 500, 1000):
                    with self.subTest(case=case, shape=shape, dur=ms):
                        self.assertLess(self.rows[case, shape, ms][2], baseline / 3)

    def test_held_pose_distance_ordering(self):
        # The unblended jump follows how far the held pose is from the gait.
        step = lambda case: self.rows[case, "step", 0][2]
        self.assertGreater(step("s0>d"), step("c>d"))
        self.assertGreater(step("c>d"), step("n>d"))
        self.assertGreater(step("c>d"), step("h0>d"))
        self.assertEqual(step("h0>d"), step("h800>d"))


if __name__ == "__main__":
    unittest.main()
