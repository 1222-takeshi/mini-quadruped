#!/usr/bin/env python3
"""Regression tests for turn_check.cpp (host only).

Builds the tool against the real gait sources and checks the table against
the per-side stride scaling documented in gait.hpp and against a probe that
calls the same gait functions. A second build links the tool to a small gait
stub so the yaw and servo-range branches can be driven with chosen values.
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
TURNS = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5]
STRIDE, TREAD = 36.0, 72.0  # GaitConfig default stride, turn_check tread
HEADER = ("Turn   FL (mm)   RL (mm)   FR (mm)   RR (mm)   Yaw (deg/cycle)"
          "   Cycles/360 deg   Servo [0, 180]")
# turn_check output on main dc163e7, one row per turn.
GOLDEN = [
    " 0.0     36.00     36.00     36.00     36.00              0.00              inf   OK",
    " 0.1     32.40     32.40     39.60     39.60              5.73            62.83   OK",
    " 0.2     28.80     28.80     43.20     43.20             11.46            31.42   OK",
    " 0.3     25.20     25.20     46.80     46.80             17.19            20.94   OK",
    " 0.4     21.60     21.60     50.40     50.40             22.92            15.71   OK",
    " 0.5     18.00     18.00     54.00     54.00             28.65            12.57   OK",
]
PROBE = r'''
#include <algorithm>
#include <cstdio>
#include "gait.hpp"
int main() {
    for (double t : {0.0, 0.1, 0.2, 0.3, 0.4, 0.5}) {
        quadruped::GaitConfig cfg; cfg.turn = t;
        const auto pos = quadruped::generate_foot_positions(cfg);
        std::printf("%.1f", t);
        for (int j : {0, 2, 1, 3}) {  // FL RL FR RR
            double lo = pos[0][j].first, hi = lo;
            for (const auto& r : pos) { lo = std::min(lo, r[j].first); hi = std::max(hi, r[j].first); }
            std::printf(" %.9f", hi - lo);
        }
        double lo = 1e9, hi = -1e9;
        for (const auto& r : quadruped::generate_cycle(cfg))
            for (double a : r) { lo = std::min(lo, a); hi = std::max(hi, a); }
        std::printf(" %.9f %.9f\n", lo, hi);
    }
}
'''
# Stub: turn index k = 10 * turn picks the left/right travel and the
# smallest/largest servo command reported for that row.
STUB = r'''
#include <cmath>
#include "gait.hpp"
namespace quadruped {
namespace {
const double kLeft[] = {10, 20, 10, 10, 10, 10};
const double kRight[] = {10, 10, 10 + 72.0 * 3.14159265358979323846 / 180.0, 10, 10, 10};
const double kLo[] = {0.0, 90, 90, 90, -1e-6, std::nan("")};
const double kHi[] = {180.0, 90, 90, 180.000001, 90, 90};
int k(const GaitConfig& c) { return static_cast<int>(std::lround(c.turn * 10)); }
}  // namespace
std::vector<std::array<std::pair<double, double>, kLegCount>>
generate_foot_positions(const GaitConfig& c) {
    std::array<std::pair<double, double>, kLegCount> start{}, end{};
    for (int j = 0; j < kLegCount; ++j) {
        const bool left = j == 0 || j == 2;
        end[j] = {left ? kLeft[k(c)] : kRight[k(c)], c.hip_height};
    }
    return {start, end};
}
std::vector<std::array<double, kServoCount>> generate_cycle(const GaitConfig& c) {
    std::array<double, kServoCount> row{};
    row.fill(90.0);
    row[0] = kLo[k(c)];
    row[7] = kHi[k(c)];
    return {row};
}
}  // namespace quadruped
'''


def run(cmd):
    return subprocess.run([str(c) for c in cmd], capture_output=True, text=True)


class TurnCheckTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        t = Path(cls.tmp.name)
        (t / "probe.cpp").write_text(PROBE)
        (t / "stub.cpp").write_text(STUB)
        cls.tool, cls.stub_tool = t / "turn_check", t / "turn_stub"
        tool_src = SOFTWARE / "tools/turn_check.cpp"
        for out, srcs in ((cls.tool, [tool_src, *LIB_SRC]),
                          (t / "probe", [t / "probe.cpp", *LIB_SRC]),
                          (cls.stub_tool, [tool_src, t / "stub.cpp"])):
            r = run(["g++", *FLAGS, f"-I{SOFTWARE}", *srcs, "-o", out])
            assert r.returncode == 0, r.stderr
        cls.out = run([cls.tool])
        probe = run([t / "probe"])
        assert probe.returncode == 0, probe.stderr
        cls.probe = [list(map(float, line.split())) for line in probe.stdout.splitlines()]

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def rows(self, text):
        return [l.split() for l in text.splitlines()[2:]]

    def test_table_is_unchanged_and_deterministic(self):
        self.assertEqual(self.out.returncode, 0, self.out.stderr)
        self.assertEqual(self.out.stderr, "")
        lines = self.out.stdout.splitlines()
        self.assertEqual(lines[0], "Turning analysis with default gait settings (tread 72 mm)")
        self.assertEqual(lines[1], HEADER)
        self.assertEqual(lines[2:], GOLDEN)
        r = run([self.tool])
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout, self.out.stdout)

    def test_travel_follows_per_side_stride_scaling(self):
        for turn, row, probe in zip(TURNS, self.rows(self.out.stdout), self.probe):
            self.assertEqual(float(row[0]), turn)
            left, right = STRIDE * (1 - turn), STRIDE * (1 + turn)
            for got, want, real in zip(row[1:5], (left, left, right, right), probe[1:5]):
                self.assertAlmostEqual(float(got), want, delta=0.005)
                self.assertAlmostEqual(float(got), real, delta=0.005)

    def test_yaw_and_cycles_formula(self):
        for turn, row in zip(TURNS, self.rows(self.out.stdout)):
            yaw = math.degrees(2 * STRIDE * turn / TREAD)
            self.assertAlmostEqual(float(row[5]), yaw, delta=0.005)
            if turn == 0.0:
                self.assertEqual(row[6], "inf")
            else:
                self.assertAlmostEqual(float(row[6]), 360.0 / yaw, delta=0.005)

    def test_servo_verdict_matches_generated_cycle(self):
        for row, probe in zip(self.rows(self.out.stdout), self.probe):
            inside = 0.0 <= probe[5] and probe[6] <= 180.0
            self.assertEqual(" ".join(row[7:]), "OK" if inside else "OUT OF RANGE")

    def test_branches_with_stub_values(self):
        r = run([self.stub_tool])
        self.assertEqual(r.returncode, 0, r.stderr)
        rows = self.rows(r.stdout)
        self.assertEqual(len(rows), len(TURNS))
        verdicts = [" ".join(row[7:]) for row in rows]
        # 0 and 180 deg are inside; past either end or NaN is out of range.
        self.assertEqual(verdicts, ["OK", "OK", "OK"] + ["OUT OF RANGE"] * 3)
        self.assertEqual(rows[0][5:7], ["0.00", "inf"])    # equal travel
        self.assertEqual(rows[1][5:7], ["-7.96", "inf"])   # right < left
        self.assertEqual(rows[2][5:7], ["1.00", "360.00"])  # 1 deg per cycle
        self.assertEqual(rows[1][1:5], ["20.00", "20.00", "10.00", "10.00"])


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1] + ["-v"])
