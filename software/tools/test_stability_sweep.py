#!/usr/bin/env python3
"""Regression tests for stability_check.cpp and gait_sweep.cpp (host only).

Builds both tools against the real gait sources, plus gait_sweep against a
tiny gait stub to reach the servo-range REJECT paths. Margins are checked
against an independent Python model of the stance support region.
"""
import math
import os
import shlex
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SOFTWARE = Path(__file__).resolve().parent.parent
LIB_SRC = [str(SOFTWARE / n) for n in ("leg_ik.cpp", "gait.cpp", "posture.cpp")]
FLAGS = shlex.split(os.environ.get("CXXFLAGS", "-std=c++17 -Wall -Wextra -O2"))
HIPS = [(45.0, 36.0), (45.0, -36.0), (-45.0, 36.0), (-45.0, -36.0)]  # FL FR RL RR
PHASE = [0.0, 0.5, 0.5, 0.0]
SAMPLES = 400
# stability_check default output on main dc163e7 (label: min, mean, share).
DEFAULT_ROWS = {
    "default (stride36 duty.50)": ("0.00", "5.62", "26"),
    "duty 0.60": ("0.00", "10.20", "32"),
    "duty 0.65": ("0.00", "12.92", "34"),
    "stride 24": ("0.00", "3.75", "40"),
    "stride 24 + duty 0.60": ("0.00", "9.20", "48"),
}
GRID = [(s, d, h, hh) for s in (24, 30, 36, 42) for d in (0.50, 0.55, 0.60, 0.65)
        for h in (10, 14, 18) for hh in (85, 90, 95, 100)]
STUB = r'''
#include <cmath>
#include "gait.hpp"
namespace quadruped {
std::pair<double, double> foot_position(double, Leg, const GaitConfig& c) {
    return {0.0, c.hip_height};
}
std::vector<std::array<double, kServoCount>> generate_cycle(const GaitConfig& c) {
    double a = c.stride == 24.0 ? 0.0 : c.stride == 30.0 ? 180.0
             : c.stride == 36.0 ? -1e-9 : std::nan("");
#ifdef ALL_REJECT
    a = 180.000001;
#endif
    std::array<double, kServoCount> row{};
    row.fill(a);
    return {row};
}
}  // namespace quadruped
'''


def run(cmd):
    return subprocess.run([str(c) for c in cmd], capture_output=True, text=True)


def seg_dist(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 == 0 else max(0.0, min(1.0, -(a[0] * dx + a[1] * dy) / l2))
    return math.hypot(a[0] + t * dx, a[1] + t * dy)


def ref_margin(feet):
    if len(feet) == 2:
        return seg_dist(*feet)
    pts = sorted(set(feet))
    hull = []
    for seq in (pts, pts[::-1]):
        part = []
        for p in seq:
            while len(part) >= 2 and ((part[-1][0] - part[-2][0]) * (p[1] - part[-2][1])
                                      - (part[-1][1] - part[-2][1]) * (p[0] - part[-2][0])) <= 0:
                part.pop()
            part.append(p)
        hull += part[:-1]
    edges = list(zip(hull, hull[1:] + hull[:1]))
    best = min(seg_dist(a, b) for a, b in edges)
    inside = all(a[0] * b[1] - a[1] * b[0] >= 0 for a, b in edges)
    return best if inside else -best


def ref_stats(stride, duty, small=3.0):
    margins = []
    for s in range(SAMPLES):
        feet = []
        for j in range(4):
            u = math.fmod(s / SAMPLES + PHASE[j], 1.0)
            if u < duty:
                feet.append((HIPS[j][0] + stride / 2 - stride * u / duty, HIPS[j][1]))
        margins.append(ref_margin(feet))
    share = 100.0 * sum(m < small for m in margins) / SAMPLES
    return min(margins), sum(margins) / SAMPLES, share


def custom_row(stdout):
    f = stdout.splitlines()[-1].split()
    return float(f[5]), float(f[8]), float(f[12].rstrip("%")), f[11]


class StabilitySweepTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        t = Path(cls.tmp.name)
        (t / "stub.cpp").write_text(STUB)
        cls.stab, cls.sweep = t / "stability_check", t / "gait_sweep"
        builds = [(cls.stab, [SOFTWARE / "tools/stability_check.cpp", *LIB_SRC]),
                  (cls.sweep, [SOFTWARE / "tools/gait_sweep.cpp", *LIB_SRC]),
                  (t / "sweep_stub", [SOFTWARE / "tools/gait_sweep.cpp", t / "stub.cpp"]),
                  (t / "sweep_none", ["-DALL_REJECT", SOFTWARE / "tools/gait_sweep.cpp",
                                      t / "stub.cpp"])]
        for out, srcs in builds:
            r = run(["g++", *FLAGS, f"-I{SOFTWARE}", *srcs, "-o", out])
            assert r.returncode == 0, r.stderr
        sweep = run([cls.sweep])
        assert sweep.returncode == 0, sweep.stderr
        cls.sweep_out = sweep.stdout

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def sweep_rows(self, text):
        return [l.split() for l in text.splitlines() if l[:10].strip().isdigit()]

    def test_default_table_is_unchanged_and_deterministic(self):
        first, second = run([self.stab]), run([self.stab])
        self.assertEqual(first.returncode, 0, first.stderr)
        self.assertEqual(second.returncode, 0, second.stderr)
        self.assertEqual(first.stdout, second.stdout)
        lines = first.stdout.splitlines()
        self.assertEqual(lines[0], "Trot stability margin (body-centre projection, mm)")
        self.assertEqual(len(lines), 1 + len(DEFAULT_ROWS))
        for line, (label, want) in zip(lines[1:], DEFAULT_ROWS.items()):
            self.assertTrue(line.startswith(label), line)
            f = line[28:].split()
            self.assertEqual((f[1], f[4], f[8].rstrip("%")), want)
            self.assertEqual(f[7], "<3mm:")

    def test_custom_runs_match_reference_model(self):
        for stride, duty in ((36, 0.5), (36, 0.6), (24, 0.65), (42, 0.55), (36, 1.0), (0, 0.6)):
            r = run([self.stab, "--stride", stride, "--duty", duty])
            self.assertEqual(r.returncode, 0, r.stderr)
            got_min, got_mean, got_share, _ = custom_row(r.stdout)
            want = ref_stats(stride, duty)
            self.assertAlmostEqual(got_min, want[0], delta=0.006)
            self.assertAlmostEqual(got_mean, want[1], delta=0.006)
            self.assertAlmostEqual(got_share, want[2], delta=0.006)

    def test_default_rows_round_the_custom_share(self):
        for args, label in ((["--duty", "0.5"], "default (stride36 duty.50)"),
                            (["--stride", "24"], "stride 24")):
            r = run([self.stab, *args])
            self.assertEqual(r.returncode, 0, r.stderr)
            share = custom_row(r.stdout)[2]
            self.assertEqual(f"{share:.0f}", DEFAULT_ROWS[label][2])

    def test_small_margin_threshold_follows_hip_height(self):
        for height, label, small in (("95", "<3mm:", 3.0), ("90", "<2.7mm:", 2.7)):
            r = run([self.stab, "--hip-height", height])
            self.assertEqual(r.returncode, 0, r.stderr)
            _, _, share, got = custom_row(r.stdout)
            self.assertEqual(got, label)
            self.assertAlmostEqual(share, ref_stats(36, 0.5, small)[2], delta=0.006)

    def test_help_and_invalid_inputs(self):
        r = run([self.stab, "--help"])
        self.assertEqual(r.returncode, 0)
        self.assertTrue(r.stdout.startswith("Usage:"))
        bad = [["--bogus", "1"], ["--stride"], ["--stride", "abc"], ["--stride", "1x"],
               ["--stride", ""], ["--stride", "-1"], ["--stride", "nan"],
               ["--stride", "inf"], ["--duty", "0"], ["--duty", "1.01"], ["--l1", "0"],
               ["--l2", "0"], ["--hip-height", "0"], ["--help", "x"]]
        for args in bad:
            r = run([self.stab, *args])
            self.assertEqual((r.returncode, r.stdout), (1, ""), (args, r.stderr))
            self.assertTrue(r.stderr, args)
        r = run([self.stab, "--l1", "20", "--l2", "20"])
        self.assertEqual(r.returncode, 1, r.stderr)
        self.assertIn("Stance foot target:", r.stderr)

    def test_sweep_covers_grid_in_stable_mean_order(self):
        rows = self.sweep_rows(self.sweep_out)
        keys = [(int(r[0]), float(r[1]), int(r[2]), int(r[3])) for r in rows]
        self.assertEqual(sorted(keys), sorted(GRID))
        self.assertTrue(all(r[4] == "OK" for r in rows))
        means = [float(r[6]) for r in rows]
        self.assertEqual(means, sorted(means, reverse=True))
        for i in range(len(keys) - 1):  # ties keep the sweep loop order
            if means[i] == means[i + 1]:
                self.assertLess(GRID.index(keys[i]), GRID.index(keys[i + 1]))
        r = run([self.sweep])
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(self.sweep_out, r.stdout)

    def test_sweep_margins_match_stability_check(self):
        rows = self.sweep_rows(self.sweep_out)
        for stride in (24, 30, 36, 42):
            for duty in (0.50, 0.55, 0.60, 0.65):
                same = {tuple(r[5:8]) for r in rows
                        if int(r[0]) == stride and float(r[1]) == duty}
                self.assertEqual(len(same), 1)  # step/hip height do not matter
                r = run([self.stab, "--stride", stride, "--duty", duty])
                self.assertEqual(r.returncode, 0, r.stderr)
                got = custom_row(r.stdout)
                want = same.pop()
                self.assertEqual((f"{got[0]:.2f}", f"{got[1]:.2f}", f"{got[2]:.2f}%"), want)

    def test_top5_lists_first_feasible_rows(self):
        rows = self.sweep_rows(self.sweep_out)
        top = self.sweep_out.split("Top 5 candidates\n")[1].splitlines()
        self.assertEqual(len(top), 5)
        for i, (line, r) in enumerate(zip(top, rows), 1):
            self.assertTrue(line.startswith(f"{i}. Stride {r[0]} mm, duty {r[1]},"))
            self.assertTrue(line.endswith(f"mean margin {r[6]} mm"))

    def test_servo_range_rejects_and_boundaries(self):
        result = run([Path(self.tmp.name) / "sweep_stub"])
        self.assertEqual(result.returncode, 0, result.stderr)
        out = result.stdout
        for r in self.sweep_rows(out):
            want = "OK" if r[0] in ("24", "30") else "REJECT"  # 0 and 180 deg pass
            self.assertEqual(r[4], want, r)
            self.assertEqual(len(r) > 8, want == "REJECT")
        top = out.split("Top 5 candidates\n")[1].splitlines()
        self.assertTrue(all(" 24 mm" in l or " 30 mm" in l for l in top))
        none = run([Path(self.tmp.name) / "sweep_none"])
        self.assertEqual(none.returncode, 0, none.stderr)
        self.assertTrue(none.stdout.endswith("Top 5 candidates\nNo feasible configurations\n"))


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1] + ["-v"])
