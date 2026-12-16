#!/usr/bin/env python3
"""Regression tests for gait_plot.cpp (SVG structure and consistency).

Builds the tool and a tiny probe linked against the same gait sources, then
checks the generated SVG against gait.cpp's own foot_position(). No golden
SVG is stored; all output goes to a temporary directory.
"""
import os
import shlex
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

SOFTWARE = Path(__file__).resolve().parent.parent
LIB_SRC = [str(SOFTWARE / n) for n in ("leg_ik.cpp", "gait.cpp", "posture.cpp")]
NS = "{http://www.w3.org/2000/svg}"
# Layout constants mirrored from gait_plot.cpp (hips and pixel mapping).
HIP_X = [45.0, 45.0, -45.0, -45.0]
HIP_Y = [36.0, -36.0, 36.0, -36.0]
SCALE, CX, CY, GROUND = 4.0, 320.0, 230.0, 550.0
SAMPLES = 400
PHASES = [0.00, 0.08, 0.50, 0.58]
PERIMETER = [0, 2, 3, 1]  # FL, RL, RR, FR
TOL = 1.5e-3  # SVG prints 3 decimals

PROBE = r'''
#include <cstdio>
#include "gait.hpp"
int main() {
    quadruped::GaitConfig cfg; cfg.duty = 0.60;
    for (int j = 0; j < 4; ++j)
        for (int s = 0; s <= 400; ++s) {
            auto f = quadruped::foot_position(double(s) / 400 + cfg.phase_offset[j],
                                              static_cast<quadruped::Leg>(j), cfg);
            std::printf("T %d %d %.9f %.9f\n", j, s, f.first, f.second);
        }
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            const double p[] = {0.00, 0.08, 0.50, 0.58};
            auto f = quadruped::foot_position(p[i] + cfg.phase_offset[j],
                                              static_cast<quadruped::Leg>(j), cfg);
            std::printf("P %d %d %.9f %.9f\n", i, j, f.first, f.second);
        }
    std::printf("H %.9f\n", cfg.hip_height);
}
'''


def run(cmd, **kw):
    return subprocess.run(cmd, capture_output=True, text=True, **kw)


def points(el):
    return [tuple(map(float, p.split(","))) for p in el.get("points").split()]


class GaitPlotTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        t = Path(cls.tmp.name)
        probe_src = t / "probe.cpp"
        probe_src.write_text(PROBE)
        flags = shlex.split(os.environ.get("CXXFLAGS", "-std=c++17 -Wall -Wextra"))
        cls.tool = t / "gait_plot"
        for out, srcs in ((cls.tool, [SOFTWARE / "tools/gait_plot.cpp"]),
                          (t / "probe", [probe_src])):
            r = run(["g++", *flags, f"-I{SOFTWARE}", *map(str, srcs), *LIB_SRC,
                     "-o", str(out)])
            assert r.returncode == 0, r.stderr
        cls.svg_path = t / "a.svg"
        plot = run([str(cls.tool), str(cls.svg_path)])
        assert plot.returncode == 0, plot.stderr
        cls.root = ET.parse(cls.svg_path).getroot()
        cls.probe = {"T": {}, "P": {}}
        probe = run([str(t / "probe")])
        assert probe.returncode == 0, probe.stderr
        for line in probe.stdout.splitlines():
            k, *rest = line.split()
            if k == "H":
                cls.hip_height = float(rest[0])
            else:
                cls.probe[k][(int(rest[0]), int(rest[1]))] = (float(rest[2]), float(rest[3]))
        cls.lines = cls.root.findall(f".//{NS}polyline")
        cls.polys = cls.root.findall(f".//{NS}polygon")

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_structure(self):
        self.assertEqual(self.root.tag, NS + "svg")
        self.assertEqual(self.root.get("viewBox"), "0 0 640 610")
        self.assertEqual(len(self.lines), 5)  # 4 top-view tracks + side view
        self.assertEqual(len(self.polys), 4)
        for line in self.lines:
            self.assertEqual(len(points(line)), SAMPLES + 1)
        for poly in self.polys:
            self.assertEqual(len(points(poly)), 4)
        self.assertIn("duty 0.60", "".join(self.root.itertext()))

    def test_deterministic_output(self):
        second = Path(self.tmp.name) / "b.svg"
        r = run([str(self.tool), str(second)])
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(second.read_bytes(), self.svg_path.read_bytes())

    def test_tracks_match_foot_position(self):
        for j in range(4):
            pts = points(self.lines[j])
            for s, (px, py) in enumerate(pts):
                x, _ = self.probe["T"][(j, s)]
                self.assertAlmostEqual(px, CX + SCALE * (HIP_X[j] + x), delta=TOL)
                self.assertAlmostEqual(py, CY - SCALE * HIP_Y[j], delta=TOL)

    def test_side_view_matches_fl_height(self):
        for s, (px, py) in enumerate(points(self.lines[4])):
            x, z = self.probe["T"][(0, s)]
            self.assertAlmostEqual(px, CX + SCALE * (HIP_X[0] + x), delta=TOL)
            self.assertAlmostEqual(py, GROUND + SCALE * (z - self.hip_height), delta=TOL)

    def test_support_polygons_match_foot_positions(self):
        for i, poly in enumerate(self.polys):
            self.assertIn(f"Support at phase {PHASES[i]:.2f}",
                          "".join(poly.itertext()))
            for (px, py), j in zip(points(poly), PERIMETER):
                x, z = self.probe["P"][(i, j)]
                self.assertEqual(z, self.hip_height)  # all four feet on ground
                self.assertAlmostEqual(px, CX + SCALE * (HIP_X[j] + x), delta=TOL)
                self.assertAlmostEqual(py, CY - SCALE * HIP_Y[j], delta=TOL)

    def test_tracks_are_periodic(self):
        for line in self.lines:
            pts = points(line)
            self.assertAlmostEqual(pts[0][0], pts[-1][0], delta=TOL)
            self.assertAlmostEqual(pts[0][1], pts[-1][1], delta=TOL)

    def test_default_output_path(self):
        with tempfile.TemporaryDirectory() as d:
            r = run([str(self.tool)], cwd=d)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertTrue((Path(d) / "gait.svg").is_file())

    def test_unwritable_path_fails(self):
        missing = Path(self.tmp.name) / "no_such_dir" / "x.svg"
        r = run([str(self.tool), str(missing)])
        self.assertEqual(r.returncode, 1, r.stderr)
        self.assertTrue(r.stderr)
        self.assertFalse(missing.exists())


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1] + ["-v"])
