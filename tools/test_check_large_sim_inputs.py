#!/usr/bin/env python3
"""Negative tests for tools/check_large_sim_inputs.py.

Every case mutates a synthetic copy of simulation/large_quadruped.json (in
memory, or in a temporary directory for the CLI). The repository inputs, the
CAD script and the validator are never modified.
"""
import copy
import json
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_large_sim_inputs as chk  # noqa: E402

INPUTS = chk.ROOT / "simulation/large_quadruped.json"
BASE = json.loads(INPUTS.read_text(encoding="utf-8"))


def variant(path, value):
    """Return a deep copy of the inputs with one nested value replaced.

    path[0] is the record name; "value" and the later keys are walked from there.
    """
    data = copy.deepcopy(BASE)
    node = data
    for key in path[:-1]:
        node = node[key]
    node[path[-1]] = value
    return data


def field(name, key, value):
    return variant([name, key], value)


def entry(name, key, value):
    return variant([name, "value", key], value)


def item(name, index, value, key=None):
    data = copy.deepcopy(BASE)
    target = data[name]["value"]
    if key is not None:
        target = target[key]
    target[index] = value
    return data


class Base(unittest.TestCase):
    def rejects(self, data, pattern):
        with self.assertRaisesRegex(ValueError, pattern):
            chk.validate(data)


class AcceptTest(Base):
    def test_repository_inputs_are_valid(self):
        chk.validate(copy.deepcopy(BASE))

    def test_validation_does_not_mutate_input(self):
        data = copy.deepcopy(BASE)
        chk.validate(data)
        self.assertEqual(data, BASE)


class StructureTest(Base):
    def test_root_not_object(self):
        self.rejects([], "root: expected an object")

    def test_missing_record(self):
        data = copy.deepcopy(BASE)
        del data["gait"]
        self.rejects(data, "gait: expected an object")

    def test_unexpected_root_key(self):
        data = copy.deepcopy(BASE)
        data["extra_record"] = data["gait"]
        self.rejects(data, r"root: .*unexpected keys \['extra_record'\]")

    def test_record_extra_key(self):
        data = copy.deepcopy(BASE)
        data["gait"]["note"] = "x"
        self.rejects(data, r"gait: .*unexpected keys \['note'\]")

    def test_record_missing_key(self):
        data = copy.deepcopy(BASE)
        del data["gait"]["provenance"]
        self.rejects(data, r"gait: missing keys \['provenance'\]")

    def test_nominal_missing_and_extra_key(self):
        data = copy.deepcopy(BASE)
        del data["cad_nominal"]["value"]["L1"]
        self.rejects(data, r"cad_nominal: missing keys \['L1'\]")
        self.rejects(entry("cad_nominal", "EXTRA", 1), r"cad_nominal: .*unexpected keys \['EXTRA'\]")

    def test_envelope_missing_cad_parameter(self):
        data = copy.deepcopy(BASE)
        del data["cad_envelopes"]["value"]["BODY_W"]
        self.rejects(data, r"cad_envelopes: missing keys \['BODY_W'\]")

    def test_bad_series(self):
        for value in ([100, 50], [10, 0], [1], [1, "2"], [True, 2], "1,2"):
            with self.subTest(value=value):
                self.rejects(field("servo_bus_peak_current", "value", value),
                             "servo_bus_peak_current: expected 2 positive numbers|ascending")

    def test_non_finite_and_boolean_numbers(self):
        self.rejects(field("stride", "value", float("nan")), "stride: expected a positive number")
        self.rejects(field("stride", "value", True), "stride: expected a positive number")

    def test_torque_requirement_joint_keys(self):
        data = copy.deepcopy(BASE)
        del data["torque_requirements"]["value"]["knee_pitch"]
        self.rejects(data, r"torque_requirements: missing keys \['knee_pitch'\]")

    def test_empty_name_lists(self):
        self.rejects(field("sensing", "value", []), "sensing: expected a nonempty list")
        self.rejects(field("compute_workloads", "value", ["ROS 2", " "]),
                     "compute_workloads: expected a nonempty list")


class RecordMetadataTest(Base):
    def test_wrong_unit(self):
        self.rejects(field("stride", "unit", "m"), "stride: expected unit mm")

    def test_wrong_status(self):
        self.rejects(field("stride", "status", "target"), "stride: expected status assumption")

    def test_unknown_record_with_value(self):
        self.rejects(field("joint_limits", "value", [0, 90]), "joint_limits: value/status mismatch")

    def test_unknown_record_with_changed_status(self):
        self.rejects(field("joint_limits", "status", "estimate"), "joint_limits: expected status unknown")

    def test_known_record_without_value(self):
        self.rejects(field("stride", "value", None), "stride: value/status mismatch")

    def test_provenance_problems(self):
        for source in (None, "", "docs/NOT_A_FILE.md", "../README.md", "docs/LARGE_QUADRUPED.md#  "):
            with self.subTest(source=source):
                self.rejects(field("stride", "provenance", source),
                             "stride: (invalid provenance|expected a provenance string)")


class ReachabilityTest(Base):
    def test_stride_beyond_planar_workspace(self):
        self.rejects(field("stride", "value", 2000), "stance reachability")

    def test_hip_height_beyond_link_reach(self):
        # Needs HIP_H_NOMINAL to stay equal to the CAD constant, so patch the CAD table too.
        with CadCopy() as cad:
            cad.replace(r"(HIP_H_NOMINAL\s*=\s*)300(\.0)?", r"\g<1>500.0")
            data = entry("cad_nominal", "HIP_H_NOMINAL", 500)
            data["small_margin_threshold"]["value"] = 15  # keep the 3% rule satisfied
            self.rejects(data, "stance reachability")

    def test_stance_lateral_offset_nonzero(self):
        self.rejects(field("stance_foot_y_offset_from_hip_pitch", "value", 10),
                     "stance foot lateral offset: expected zero")

    def test_small_margin_threshold_not_three_percent(self):
        self.rejects(field("small_margin_threshold", "value", 12), "expected 3% of hip height")


class MassTest(Base):
    def test_total_not_sum_of_blocks(self):
        for column in range(3):
            with self.subTest(column=column):
                data = copy.deepcopy(BASE)
                data["mass_budget"]["value"]["total_unloaded"][column] += 0.5
                self.rejects(data, rf"total_unloaded\[{column}\]: expected")

    def test_block_change_breaks_total(self):
        self.rejects(item("mass_budget", 1, 2.5, "frame"), r"total_unloaded\[1\]")

    def test_total_above_goal(self):
        data = copy.deepcopy(BASE)
        budget = data["mass_budget"]["value"]
        budget["servos"][2] += 1.0
        budget["total_unloaded"][2] += 1.0
        self.rejects(data, "maximum <= goal <= ceiling")

    def test_goal_above_ceiling(self):
        self.rejects(field("mass_goal", "value", 10), "concept_mass_target: expected goal within range")

    def test_concept_target_upper_bound_not_ceiling(self):
        self.rejects(item("concept_mass_target", 1, 10), "upper bound at ceiling")

    def test_torque_sizing_masses_not_goal_and_ceiling(self):
        self.rejects(item("torque_sizing_masses", 0, 6), "torque_sizing_masses: expected goal and ceiling")

    def test_pc_over_mass_limit(self):
        self.rejects(field("pc_mass_max", "value", 0.6), "PC exceeds mass envelope")


class CadConsistencyTest(Base):
    def test_json_value_differs_from_cad(self):
        self.rejects(entry("cad_nominal", "BODY_L", 520), "BODY_L: expected .* from LargeQuadruped.py")
        self.rejects(entry("cad_envelopes", "BODY_W", 250), "BODY_W: expected .* from LargeQuadruped.py")

    def test_nominal_outside_target_range(self):
        self.rejects(item("geometry_targets", 1, 480, "body_length"), "body_length: CAD nominal outside")

    def test_inconsistent_lateral_hip_offset(self):
        self.rejects(entry("cad_envelopes", "HIP_Y", 190), "HIP_Y: expected 180.0 mm from LargeQuadruped.py")

    def test_non_positive_dimension(self):
        with CadCopy() as cad:
            cad.replace(r"(PLATE_T\s*=\s*)4(\.0)?", r"\g<1>0.0")
            self.rejects(entry("cad_envelopes", "PLATE_T", 0), "PLATE_T: expected a positive dimension")

    def test_cad_table_drift_detected(self):
        # CAD copy changes, JSON copy does not: the mismatch must be reported.
        with CadCopy() as cad:
            cad.replace(r"(BODY_L\s*=\s*)500(\.0)?", r"\g<1>510.0")
            self.rejects(copy.deepcopy(BASE), "BODY_L: expected 510")

    def test_cad_parameter_added_without_json(self):
        with CadCopy() as cad:
            cad.append_before_first_function("NEW_PARAM = 12.0\n")
            self.rejects(copy.deepcopy(BASE), r"cad_envelopes: missing keys \['NEW_PARAM'\]")


class LayoutTest(Base):
    def test_joint_layout(self):
        self.rejects(field("leg_count", "value", 6), "joint layout: expected four legs")
        self.rejects(field("actuator_count", "value", 8), "joint layout: expected four legs")
        self.rejects(field("leg_count", "value", 4.0), "joint layout: expected four legs")

    def test_joint_axes(self):
        self.rejects(entry("joint_axes", "knee_pitch", "x"), "joint_axes: expected X abduction")

    def test_gait_and_duty(self):
        self.rejects(field("gait", "value", "walk"), "gait: expected diagonal trot")
        self.rejects(field("duty_cases", "value", [0.5, 0.5, 0.65]), "duty_cases: expected distinct")
        self.rejects(field("duty_cases", "value", [0.5, 0.6, 1.2]), "duty_cases: expected distinct")

    def test_foot_contact_sensor(self):
        self.rejects(field("foot_contact_sensor", "value", "required"), "foot_contact_sensor: expected optional")


class CadCopy:
    """Temporary ROOT holding a copy of the CAD script and provenance sources."""

    def __enter__(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        for name in chk.SOURCES:
            target = self.root / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(chk.ROOT / name, target)
        self.saved = chk.ROOT
        chk.ROOT = self.root
        return self

    def __exit__(self, *exc):
        chk.ROOT = self.saved
        self.tmp.cleanup()

    @property
    def path(self):
        return self.root / chk.CAD

    def replace(self, pattern, replacement):
        text = self.path.read_text(encoding="utf-8")
        text, count = re.subn(pattern, replacement, text, count=1)
        assert count == 1, f"pattern not found in CAD copy: {pattern}"
        self.path.write_text(text, encoding="utf-8")

    def append_before_first_function(self, line):
        text = self.path.read_text(encoding="utf-8")
        index = text.index("\ndef ") + 1
        self.path.write_text(text[:index] + line + text[index:], encoding="utf-8")


class CommandLineTest(unittest.TestCase):
    def run_cli(self, data=None, raw=None):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "copy.json"
            path.write_text(raw if raw is not None else json.dumps(data), encoding="utf-8")
            return subprocess.run([sys.executable, "-I", str(Path(chk.__file__)), str(path)],
                                  capture_output=True, text=True)

    def test_valid_copy(self):
        result = self.run_cli(BASE)
        self.assertEqual((result.returncode, result.stderr), (0, ""))
        self.assertIn("valid large quadruped desk feasibility inputs", result.stdout)

    def test_invalid_copy_exits_nonzero(self):
        result = self.run_cli(field("stride", "unit", "m"))
        self.assertEqual(result.returncode, 1)
        self.assertIn("stride: expected unit mm", result.stderr)

    def test_malformed_json_exits_nonzero(self):
        # JSONDecodeError is a ValueError subclass, so it must be reported, not crash.
        result = self.run_cli(raw="{not json")
        self.assertEqual(result.returncode, 1)
        self.assertNotIn("Traceback", result.stderr)

    def test_missing_file_exits_nonzero(self):
        result = subprocess.run([sys.executable, "-I", str(Path(chk.__file__)), "/nonexistent/x.json"],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 1)


if __name__ == "__main__":
    unittest.main()
