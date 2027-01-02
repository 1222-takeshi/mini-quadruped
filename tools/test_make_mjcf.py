#!/usr/bin/env python3
"""Regenerate the MJCF and check it parses and its masses match dynamics_params."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import make_mjcf  # noqa: E402

try:
    import mujoco
except ImportError:  # CI runners without the optional package
    mujoco = None


class MakeMjcfTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.out = Path(tmp.name) / "model.xml"
        result = subprocess.run(
            [sys.executable, str(ROOT / "tools" / "make_mjcf.py"), str(self.out)],
            capture_output=True, text=True, timeout=60)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.root = ET.parse(self.out).getroot()

    def test_masses_match_dynamics_total(self):
        dyn = json.loads((ROOT / "simulation" / "dynamics_params.json").read_text())
        mass = dyn["link_mass"]["value"]
        expected = mass["base_link"] + 4 * (mass["leg_upper"] + mass["leg_lower"])
        total = sum(float(i.get("mass")) for i in self.root.iter("inertial"))
        self.assertAlmostEqual(total, expected, places=9)

    def test_structure(self):
        self.assertEqual(len(list(self.root.iter("joint"))), 8)
        self.assertEqual(len(list(self.root.iter("freejoint"))), 1)
        self.assertEqual(len(list(self.root.find("actuator"))), 8)
        self.assertEqual(self.root.find("option").get("integrator"), "implicitfast")

    def test_committed_model_is_up_to_date(self):
        committed = ROOT / "simulation" / "mini_quadruped.xml"
        self.assertEqual(committed.read_bytes(), self.out.read_bytes())

    def test_lower_collision_box_ends_above_foot_sphere_centre(self):
        radius = make_mjcf.FOOT_RADIUS
        for body in self.root.iter("body"):
            if not body.get("name", "").endswith("_lower"):
                continue
            box = body.find("geom[@type='box']")
            foot = body.find("geom[@type='sphere']")
            box_bottom = float(box.get("pos").split()[2]) - float(box.get("size").split()[2])
            centre_z = float(foot.get("pos").split()[2])
            self.assertAlmostEqual(centre_z, -0.06 + radius, places=9)
            self.assertGreaterEqual(box_bottom, centre_z)

    def test_lower_inertial_keeps_full_link_box(self):
        dyn = json.loads((ROOT / "simulation" / "dynamics_params.json").read_text())
        full = make_mjcf.box_inertia(dyn["link_mass"]["value"]["leg_lower"],
                                     (0.014, 0.012, 0.06))
        for body in self.root.iter("body"):
            if body.get("name", "").endswith("_lower"):
                inertial = body.find("inertial")
                self.assertEqual(inertial.get("pos"), make_mjcf.m(0, 0, -0.03))
                got = [float(v) for v in inertial.get("diaginertia").split()]
                for a, b in zip(got, full):
                    self.assertAlmostEqual(a, b, places=12)

    @unittest.skipIf(mujoco is None, "mujoco package not installed")
    def test_foot_plane_check_passes_both_poses(self):
        for pose in ("neutral", "initial-hold"):
            result = subprocess.run(
                [sys.executable, str(ROOT / "tools" / "check_mjcf_foot_plane.py"),
                 str(self.out), "--pose", pose],
                capture_output=True, text=True, timeout=300)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    @unittest.skipIf(mujoco is None, "mujoco package not installed")
    def test_loads_in_mujoco_with_matching_mass(self):
        model = mujoco.MjModel.from_xml_path(str(self.out))
        data = mujoco.MjData(model)
        mujoco.mj_step(model, data)
        dyn = json.loads((ROOT / "simulation" / "dynamics_params.json").read_text())
        self.assertAlmostEqual(float(model.body_mass.sum()),
                               make_mjcf.total_mass(dyn["link_mass"]["value"]), places=9)
        self.assertEqual(model.nu, 8)


if __name__ == "__main__":
    unittest.main()
