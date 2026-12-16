#!/usr/bin/env python3
"""Test reproducible URDF generation against the committed model and sources."""

import ast
import math
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import make_urdf


ROOT = Path(__file__).resolve().parents[1]
URDF_NAME = "mini_quadruped.urdf"
LEG_SIGNS = {"FL": (1, 1), "FR": (1, -1), "RL": (-1, 1), "RR": (-1, -1)}

# Query the same default gait used by the host tests. The generator records
# servo extrema at the one-decimal precision reported by those tests.
GAIT_PROBE = r"""
#include <algorithm>
#include <cstdio>
#include "gait.hpp"

int main() {
    const quadruped::GaitConfig cfg;
    const auto cycle = quadruped::generate_cycle(cfg);
    std::printf("%.17g %.17g\n", cfg.geo.l1, cfg.geo.l2);
    for (int i = 0; i < quadruped::kLegCount; ++i) {
        const auto leg = static_cast<quadruped::Leg>(i);
        const auto [hip_zero, knee_zero] = quadruped::to_servo_angles(leg, 0, 0, cfg);
        const double zeros[] = {hip_zero, knee_zero};
        for (int joint = 0; joint < 2; ++joint) {
            const int column = 2 * i + joint;
            const auto [low, high] = std::minmax_element(
                cycle.begin(), cycle.end(),
                [column](const auto& a, const auto& b) { return a[column] < b[column]; });
            std::printf("%s %s %.17g %.1f %.1f\n", quadruped::leg_name(leg),
                        joint == 0 ? "hip" : "knee", zeros[joint],
                        (*low)[column], (*high)[column]);
        }
    }
}
"""


def cad_parameters(filename, *names):
    """Read top-level numeric literals without importing the CAD scripts."""
    source = ast.parse((ROOT / "cad" / filename).read_text(encoding="utf-8"))
    values = {}
    for statement in source.body:
        if not isinstance(statement, ast.Assign):
            continue
        for target in statement.targets:
            if isinstance(target, ast.Name) and target.id in names:
                values[target.id] = ast.literal_eval(statement.value)
            if isinstance(target, ast.Tuple) and isinstance(statement.value, ast.Tuple):
                for name, value in zip(target.elts, statement.value.elts):
                    if isinstance(name, ast.Name) and name.id in names:
                        values[name.id] = ast.literal_eval(value)
    return tuple(values[name] for name in names)


def vector(element, path, attribute):
    return tuple(map(float, element.find(path).attrib[attribute].split()))


class MakeUrdfTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.fixture = Path(directory.name)
        self.generator = self.fixture / "tools" / "make_urdf.py"
        self.generator.parent.mkdir()
        shutil.copyfile(ROOT / "tools" / self.generator.name, self.generator)
        self.output = self.fixture / URDF_NAME

    def run_command(self, command, cwd, env=None):
        result = subprocess.run(
            command, cwd=cwd, env=env, capture_output=True, text=True, timeout=60,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return result

    def generate(self, cwd=None, seed="1"):
        result = self.run_command(
            [sys.executable, str(self.generator)],
            cwd=self.fixture if cwd is None else cwd,
            env={**os.environ, "PYTHONHASHSEED": seed},
        )
        self.assertEqual(result.stdout.splitlines(), [f"Wrote {URDF_NAME}"])
        self.assertEqual(result.stderr, "")

    def test_cli_creates_and_overwrites_identical_bytes_from_other_directory(self):
        outside = self.fixture / "other-directory"
        outside.mkdir()
        self.generate()
        original = self.output.read_bytes()
        self.output.write_bytes(b"stale URDF")
        self.generate(cwd=outside, seed="2")
        self.assertEqual(self.output.read_bytes(), original)
        self.assertFalse((outside / URDF_NAME).exists())

    def test_cli_fails_when_output_path_is_a_directory(self):
        self.output.mkdir()
        result = subprocess.run(
            [sys.executable, str(self.generator)], cwd=self.fixture,
            capture_output=True, text=True, timeout=60,
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(result.stdout, "")
        self.assertIn(URDF_NAME, result.stderr)
        self.assertTrue(self.output.is_dir())

    def test_generated_bytes_match_committed_urdf(self):
        self.generate()
        self.assertEqual(
            self.output.read_bytes(), (ROOT / URDF_NAME).read_bytes(),
            "Generated URDF differs from the committed model",
        )

    def test_leg_lengths_and_limits_match_cpp_defaults(self):
        self.generate()
        robot = ET.parse(self.output).getroot()
        software = ROOT / "software"
        source = self.fixture / "gait_probe.cpp"
        source.write_text(GAIT_PROBE, encoding="utf-8")
        probe = self.fixture / "gait_probe"
        compiler = shlex.split(os.environ.get("CXX", "c++"))
        self.run_command(
            [*compiler, "-std=c++17", "-I", str(software), str(source),
             str(software / "gait.cpp"), str(software / "leg_ik.cpp"), "-o", str(probe)],
            cwd=self.fixture,
        )
        lengths, *limits = self.run_command([str(probe)], cwd=self.fixture).stdout.splitlines()
        l1, l2 = (float(length) / 1000 for length in lengths.split())
        for leg in LEG_SIGNS:
            for segment, joint, length in (("upper", "knee", l1), ("lower", "foot_fixed", l2)):
                with self.subTest(leg=leg, segment=segment):
                    link = robot.find(f"link[@name='{leg}_{segment}']")
                    for kind in ("visual", "collision"):
                        self.assertEqual(vector(link, f"{kind}/geometry/box", "size")[2], length)
                        self.assertEqual(vector(link, f"{kind}/origin", "xyz")[2], -length / 2)
                    self.assertEqual(vector(link, "inertial/origin", "xyz")[2], -length / 2)
                    origin = f"joint[@name='{leg}_{joint}']/origin"
                    self.assertEqual(vector(robot, origin, "xyz"), (0, 0, -length))

        self.assertEqual(len(limits), 2 * len(LEG_SIGNS))
        servo_defaults = {
            "hip": (make_urdf.HIP_SERVO_ZERO, make_urdf.HIP_SERVO_RANGE),
            "knee": (make_urdf.KNEE_SERVO_ZERO, make_urdf.KNEE_SERVO_RANGE),
        }
        for line in limits:
            leg, joint, *angles = line.split()
            zero, low, high = map(float, angles)
            with self.subTest(leg=leg, joint=joint):
                self.assertEqual(servo_defaults[joint], (zero, (low, high)))
                limit = robot.find(f"joint[@name='{leg}_{joint}']/limit")
                for attribute, angle in (("lower", low), ("upper", high)):
                    # The URDF serializes radians to nine significant digits.
                    self.assertAlmostEqual(
                        float(limit.attrib[attribute]), math.radians(angle - zero), delta=1e-8,
                    )

    def test_deck_and_hip_placement_match_cad(self):
        self.generate()
        robot = ET.parse(self.output).getroot()
        length, width, thickness, gap, hip_x, hip_y = cad_parameters(
            "make_parts.py", "DECK_L", "DECK_W", "DECK_T", "DECK_GAP", "HIP_X", "HIP_Y",
        )
        hip_z, = cad_parameters("assembly_check.py", "HIP_Z")
        size = tuple(mm / 1000 for mm in (length, width, thickness))
        top_z = -hip_z - thickness / 2
        deck_z = (top_z / 1000, (top_z - gap - thickness) / 1000)
        base = robot.find("link[@name='base_link']")
        for kind in ("visual", "collision"):
            with self.subTest(kind=kind):
                decks = base.findall(kind)
                self.assertEqual(
                    [vector(deck, "origin", "xyz") for deck in decks],
                    [(0, 0, z) for z in deck_z],
                )
                self.assertEqual([vector(deck, "geometry/box", "size") for deck in decks], [size, size])
        for leg, (x_sign, y_sign) in LEG_SIGNS.items():
            with self.subTest(leg=leg):
                origin = f"joint[@name='{leg}_hip']/origin"
                self.assertEqual(vector(robot, origin, "xyz"),
                                 (x_sign * hip_x / 1000, y_sign * hip_y / 1000, 0))


if __name__ == "__main__":
    unittest.main()
