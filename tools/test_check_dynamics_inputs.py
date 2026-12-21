#!/usr/bin/env python3
"""Tests for tools/check_dynamics_inputs.py, including negative cases."""
import json
import shutil
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_dynamics_inputs as chk  # noqa: E402
import make_urdf  # noqa: E402


def fresh_urdf():
    return ET.parse(make_urdf.URDF_PATH).getroot()


class ParamsTest(unittest.TestCase):
    def setUp(self):
        self.data = chk.load(chk.PARAMS)

    def fails(self, text):
        with self.assertRaisesRegex(ValueError, text):
            chk.check_params(self.data, fresh_urdf())

    def test_committed_params_pass(self):
        chk.check_params(self.data, fresh_urdf())

    def test_unmeasured_needs_null(self):
        self.data["joint_damping"]["value"] = 0.0
        self.fails("null if and only if")

    def test_invented_value_without_status_change(self):
        self.data["foot_friction_coefficient"]["status"] = "estimate"
        self.fails("null if and only if")

    def test_measured_status_rejected(self):
        self.data["link_mass"]["status"] = "measured"
        self.fails("status must be one of")

    def test_missing_provenance(self):
        self.data["servo_effort_limit"]["provenance"] = " "
        self.fails("missing provenance")

    def test_unknown_key(self):
        self.data["extra"] = 1
        self.fails("unexpected keys")

    def test_scope_must_state_limits(self):
        self.data["scope"] = "Dynamics inputs."
        self.fails("kinematics-only")

    def test_mass_mismatch(self):
        self.data["link_mass"]["value"]["leg_lower"] = 0.006
        self.fails("URDF mass")

    def test_total_mass_budget(self):
        root = fresh_urdf()
        for mass in root.iter("mass"):
            mass.set("value", str(float(mass.get("value")) * 2))
        for role in self.data["link_mass"]["value"]:
            self.data["link_mass"]["value"][role] *= 2
        with self.assertRaisesRegex(ValueError, "budget"):
            chk.check_params(self.data, root)

    def test_invalid_inertia(self):
        root = fresh_urdf()
        root.find("link/inertial/inertia").set("izz", "1")
        with self.assertRaisesRegex(ValueError, "not physically valid"):
            chk.check_params(self.data, root)

    def test_unmeasured_dynamics_must_not_be_in_urdf(self):
        root = fresh_urdf()
        ET.SubElement(root.find("joint"), "dynamics", damping="0", friction="0")
        with self.assertRaisesRegex(ValueError, "unmeasured"):
            chk.check_params(self.data, root)

    def test_effort_limit_mismatch(self):
        self.data["servo_effort_limit"]["value"] = 0.2
        self.fails("effort")


class ScenarioTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp)
        shutil.copytree(chk.SCENARIOS, self.tmp / "s")
        self.dir = self.tmp / "s"

    def edit(self, name, mutate):
        path = self.dir / f"{name}.json"
        data = json.loads(path.read_text())
        mutate(data)
        path.write_text(json.dumps(data))

    def fails(self, text):
        with self.assertRaisesRegex(ValueError, text):
            chk.check_scenarios(self.dir)

    def test_committed_scenarios_pass(self):
        self.assertEqual(chk.check_scenarios(chk.SCENARIOS), 6)

    def test_pass_criteria_rejected(self):
        self.edit("gait_straight", lambda d: d.update(pass_criteria={"min_speed": 1}))
        self.fails("unexpected keys")

    def test_measured_status_rejected(self):
        self.edit("friction_low", lambda d: d["surface"].update(status="measured"))
        self.fails("status must be one of")

    def test_turn_range(self):
        self.edit("gait_turn_left", lambda d: d["gait"].update(turn=1.5))
        self.fails("turn")

    def test_negative_lag(self):
        self.edit("servo_lag", lambda d: d["servo"].update(lag_time_constant_s=-1))
        self.fails("out of range")

    def test_zero_voltage(self):
        self.edit("voltage_low", lambda d: d["supply"].update(voltage_v=0))
        self.fails("out of range")

    def test_nan_rejected(self):
        path = self.dir / "imu_noise.json"
        path.write_text(path.read_text().replace("0.01", "NaN"))
        self.fails("out of range")

    def test_name_must_match_file(self):
        self.edit("imu_noise", lambda d: d.update(name="other"))
        self.fails("file name stem")

    def test_missing_baseline(self):
        (self.dir / "gait_straight.json").unlink()
        self.fails("baseline")

    def test_axis_coverage(self):
        (self.dir / "servo_lag.json").unlink()
        self.fails("servo lag")

    def test_bad_json(self):
        (self.dir / "imu_noise.json").write_text("{")
        self.fails("invalid JSON")


if __name__ == "__main__":
    unittest.main()
