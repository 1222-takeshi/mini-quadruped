#!/usr/bin/env python3
"""Exercise check_urdf.py with mutated temporary copies of its inputs.

Only inconsistencies the checker really detects are asserted. The tracked
URDF, headers and generator are never modified.
"""
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HEADERS = ("leg_ik.hpp", "gait.hpp")


class CheckUrdfNegativeTest(unittest.TestCase):
    def run_checker(self, edit_urdf=None, edit_header=None, skip=None):
        """Run a copied checker on a copied tree; return (code, stdout, stderr)."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "tools").mkdir()
            (root / "software").mkdir()
            for name in ("check_urdf.py", "make_urdf.py"):
                shutil.copyfile(ROOT / "tools" / name, root / "tools" / name)
            for name in HEADERS:
                if name != skip:
                    shutil.copyfile(ROOT / "software" / name, root / "software" / name)
            if skip != "urdf":
                shutil.copyfile(ROOT / "mini_quadruped.urdf", root / "mini_quadruped.urdf")

            if edit_urdf:
                tree = ET.parse(root / "mini_quadruped.urdf")
                edit_urdf(tree.getroot())
                tree.write(root / "mini_quadruped.urdf")
            if edit_header:
                name, edit = edit_header
                path = root / "software" / name
                path.write_text(edit(path.read_text()))

            result = subprocess.run(
                [sys.executable, str(root / "tools" / "check_urdf.py")],
                cwd=root, capture_output=True, text=True, timeout=60)
            return result.returncode, result.stdout, result.stderr

    def assert_rejected(self, result, message=None):
        code, stdout, stderr = result
        self.assertNotEqual(code, 0, stdout + stderr)
        if message:
            self.assertRegex(stdout + stderr, "(?m)" + message)

    @staticmethod
    def joint(robot, name):
        return next(j for j in robot.findall("joint") if j.get("name") == name)

    def test_unmodified_copy_passes(self):
        code, stdout, stderr = self.run_checker()
        self.assertEqual(code, 0, stdout + stderr)
        self.assertEqual(stdout.count("OK   "), 4)
        self.assertNotIn("FAIL", stdout)

    # Geometry that no longer reaches the neutral stance.
    def test_foot_offset_changed(self):
        def edit(robot):
            self.joint(robot, "RL_foot_fixed").find("origin").set("xyz", "0 0 -0.065")
        self.assert_rejected(self.run_checker(edit), r"FAIL RL foot")

    def test_hip_offset_changed(self):
        def edit(robot):
            self.joint(robot, "FR_hip").find("origin").set("xyz", "0.05 -0.036 0")
        self.assert_rejected(self.run_checker(edit), r"FAIL FR foot")

    def test_flipped_axis_direction(self):
        def edit(robot):
            self.joint(robot, "RR_knee").find("axis").set("xyz", "0 1 0")
        self.assert_rejected(self.run_checker(edit), r"FAIL RR foot")

    # Structurally wrong values.
    def test_neutral_angle_outside_limit(self):
        def edit(robot):
            self.joint(robot, "FL_knee").find("limit").set("upper", "0.1")
        self.assert_rejected(self.run_checker(edit), r"FL_knee: neutral angle outside")

    def test_rotated_origin(self):
        def edit(robot):
            self.joint(robot, "FL_hip").find("origin").set("rpy", "0 0.1 0")
        self.assert_rejected(self.run_checker(edit), r"FL_hip: expected an unrotated")

    def test_non_lateral_axis(self):
        def edit(robot):
            self.joint(robot, "FR_hip").find("axis").set("xyz", "1 0 0")
        self.assert_rejected(self.run_checker(edit), r"FR_hip: expected a lateral")

    def test_non_unit_axis(self):
        def edit(robot):
            self.joint(robot, "FR_knee").find("axis").set("xyz", "0 -2 0")
        self.assert_rejected(self.run_checker(edit), r"FR_knee: expected a lateral")

    def test_foot_joint_not_fixed(self):
        def edit(robot):
            self.joint(robot, "RL_foot_fixed").set("type", "continuous")
        self.assert_rejected(self.run_checker(edit), r"RL_foot_fixed: unexpected joint")

    def test_hip_joint_made_fixed(self):
        def edit(robot):
            self.joint(robot, "RR_hip").set("type", "fixed")
        self.assert_rejected(self.run_checker(edit), r"RR_hip: unexpected joint")

    def test_joint_cycle(self):
        def edit(robot):
            self.joint(robot, "FL_hip").find("parent").set("link", "FL_foot")
        self.assert_rejected(self.run_checker(edit), r"FL_foot: cycle")

    # Missing elements and attributes.
    def test_missing_joint(self):
        def edit(robot):
            robot.remove(self.joint(robot, "FL_knee"))
        self.assert_rejected(self.run_checker(edit), r"^FAIL: ")

    def test_missing_origin_coordinates(self):
        def edit(robot):
            del self.joint(robot, "FR_knee").find("origin").attrib["xyz"]
        self.assert_rejected(self.run_checker(edit), r"^FAIL: ")

    def test_missing_limit(self):
        def edit(robot):
            joint = self.joint(robot, "RL_hip")
            joint.remove(joint.find("limit"))
        self.assert_rejected(self.run_checker(edit), r"^FAIL: ")

    def test_missing_axis(self):
        def edit(robot):
            joint = self.joint(robot, "RR_knee")
            joint.remove(joint.find("axis"))
        self.assert_rejected(self.run_checker(edit), r"^FAIL: ")

    def test_unparseable_coordinates(self):
        def edit(robot):
            self.joint(robot, "FL_foot_fixed").find("origin").set("xyz", "0 0 abc")
        self.assert_rejected(self.run_checker(edit), r"^FAIL: ")

    # Malformed or absent files.
    def test_malformed_xml(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "tools").mkdir()
            shutil.copytree(ROOT / "software", root / "software",
                            ignore=shutil.ignore_patterns("*.o", "tests", "firmware"))
            for name in ("check_urdf.py", "make_urdf.py"):
                shutil.copyfile(ROOT / "tools" / name, root / "tools" / name)
            (root / "mini_quadruped.urdf").write_text("<robot><link></robot>")
            result = subprocess.run(
                [sys.executable, str(root / "tools" / "check_urdf.py")],
                cwd=root, capture_output=True, text=True, timeout=60)
        self.assert_rejected((result.returncode, result.stdout, result.stderr), r"^FAIL: ")

    def test_missing_urdf_file(self):
        self.assert_rejected(self.run_checker(skip="urdf"), r"^FAIL: ")

    # C++ default drift and missing sources.
    def test_leg_length_drift(self):
        edit = lambda text: re.sub(r"(double\s+l1\s*=\s*)[\d.]+", r"\g<1>51", text, count=1)
        self.assert_rejected(self.run_checker(edit_header=("leg_ik.hpp", edit)),
                             r"Generator geometry differs")

    def test_hip_height_drift(self):
        edit = lambda text: re.sub(r"(double\s+hip_height\s*=\s*)[\d.]+", r"\g<1>96", text, count=1)
        self.assert_rejected(self.run_checker(edit_header=("gait.hpp", edit)),
                             r"Generator geometry differs")

    def test_default_declaration_removed(self):
        edit = lambda text: re.sub(r"double\s+l2\s*=", "double l2_renamed =", text, count=1)
        self.assert_rejected(self.run_checker(edit_header=("leg_ik.hpp", edit)),
                             r"leg_ik.hpp: default for l2 not found")

    def test_missing_header(self):
        self.assert_rejected(self.run_checker(skip="gait.hpp"), r"^FAIL: ")


if __name__ == "__main__":
    unittest.main()
