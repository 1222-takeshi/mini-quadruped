#!/usr/bin/env python3
"""Exercise check_params.py with copies of the C++ and firmware sources."""
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SOFTWARE = Path(__file__).resolve().parents[1]
CHECKER = "check_params.py"
GEOMETRY = "leg_ik.hpp"
GAIT = "gait.hpp"
FIRMWARE = "firmware/quadruped_nano/quadruped_nano.ino"


def different_number(value):
    return "0" if float(value) else "1"


def change_last_element(value):
    elements = value[1:-1].split(",")
    elements[-1] = " " + different_number(elements[-1])
    return "{" + ",".join(elements) + "}"


class CheckParamsTest(unittest.TestCase):
    def edit_declaration(self, path, name, edit_value):
        declaration = re.compile(
            rf"^(?P<prefix>[ \t]*(?:const )?(?:double|float|int|std::array<[^>\n]+>) "
            rf"{re.escape(name)}(?:\[\d+\])? = )(?P<value>[^;\n]+);",
            re.MULTILINE,
        )

        def replace(match):
            if edit_value is None:
                return ""
            return match["prefix"] + edit_value(match["value"]) + ";"

        source = path.read_text(encoding="utf-8")
        updated, count = declaration.subn(replace, source)
        self.assertEqual(count, 1, f"Expected one declaration of {name} in {path.name}")
        self.assertNotEqual(updated, source, f"Declaration of {name} was unchanged")
        path.write_text(updated, encoding="utf-8")

    def run_checker(self, *edits, missing_file=None):
        with tempfile.TemporaryDirectory() as directory:
            fixture = Path(directory)
            for filename in (CHECKER, GEOMETRY, GAIT, FIRMWARE):
                if filename == missing_file:
                    continue
                target = fixture / filename
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(SOFTWARE / filename, target)

            for filename, name, edit_value in edits:
                self.edit_declaration(fixture / filename, name, edit_value)

            return subprocess.run(
                [sys.executable, CHECKER],
                cwd=fixture,
                capture_output=True,
                text=True,
                encoding="utf-8",
                timeout=10,
            )

    def assert_pass(self, result):
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("Result: ALL PASS", result.stdout.splitlines())

    def assert_mismatch(self, result, label):
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        mismatches = re.findall(r"^[ \t]*NG[ \t]+([^:\n]+):", result.stdout, re.MULTILINE)
        self.assertEqual(mismatches, [label], result.stdout)
        self.assertIn("Result: 1 MISMATCHES", result.stdout.splitlines())

    def test_repository_sources_match(self):
        self.assert_pass(self.run_checker())

    def test_matching_negative_turn_passes(self):
        def negative_turn(value):
            return "-0.25" if float(value) != -0.25 else "-0.5"

        self.assert_pass(self.run_checker(
            (GAIT, "turn", negative_turn),
            (FIRMWARE, "TURN", negative_turn),
        ))

    def test_firmware_scalar_drift(self):
        for name, label in (
            ("L1", "L1 [mm]"),
            ("L2", "L2 [mm]"),
            ("HIP_HEIGHT", "hip_height"),
            ("STRIDE", "stride"),
            ("STEP_HEIGHT", "step_height"),
            ("DUTY", "duty"),
            ("SERVO_CENTER", "servo_center"),
            ("TURN", "turn"),
        ):
            with self.subTest(parameter=name):
                result = self.run_checker((FIRMWARE, name, different_number))
                self.assert_mismatch(result, label)

    def test_firmware_array_element_drift(self):
        for label in ("phase_offset", "hip_dir", "knee_dir", "hip_offset", "knee_offset"):
            with self.subTest(parameter=label):
                result = self.run_checker((FIRMWARE, label.upper(), change_last_element))
                self.assert_mismatch(result, label)

    def test_single_cpp_knee_offset_drift(self):
        result = self.run_checker((GAIT, "knee_offset", change_last_element))
        self.assert_mismatch(result, "knee_offset")

    def test_knee_offsets_are_compared_in_leg_order(self):
        offsets = "{-24.0, -25.0, -26.0, -27.0}"
        cpp = (GAIT, "knee_offset", lambda _: offsets)
        self.assert_pass(self.run_checker(cpp, (FIRMWARE, "KNEE_OFFSET", lambda _: offsets)))
        self.assert_mismatch(self.run_checker(
            cpp, (FIRMWARE, "KNEE_OFFSET", lambda _: "{-25.0, -24.0, -26.0, -27.0}"),
        ), "knee_offset")

    def test_knee_offsets_require_four_entries(self):
        for offsets in ("{-25.0, -25.0, -25.0}", "{-25.0, -25.0, -25.0, -25.0, -25.0}"):
            with self.subTest(offsets=offsets):
                self.assert_mismatch(self.run_checker(
                    (GAIT, "knee_offset", lambda _: offsets),
                    (FIRMWARE, "KNEE_OFFSET", lambda _: offsets),
                ), "knee_offset")

    def test_missing_firmware_array_element(self):
        result = self.run_checker((
            FIRMWARE, "PHASE_OFFSET", lambda value: value.rsplit(",", 1)[0] + "}",
        ))
        self.assert_mismatch(result, "phase_offset")

    def test_missing_declaration(self):
        for filename, name, label in (
            (GEOMETRY, "l1", "L1 [mm]"),
            (FIRMWARE, "PHASE_OFFSET", "phase_offset"),
        ):
            with self.subTest(parameter=name):
                result = self.run_checker((filename, name, None))
                self.assert_mismatch(result, label)

    def test_missing_source_file(self):
        for filename in (GEOMETRY, GAIT, FIRMWARE):
            with self.subTest(filename=filename):
                result = self.run_checker(missing_file=filename)
                self.assertNotEqual(result.returncode, 0, result.stdout)
                self.assertIn("FileNotFoundError", result.stderr)
                self.assertIn(filename, result.stderr)

    def test_non_numeric_scalar_reports_mismatch(self):
        result = self.run_checker((FIRMWARE, "STRIDE", lambda _: "invalid_number"))
        self.assert_mismatch(result, "stride")

    def test_malformed_number_fails_conversion(self):
        def invalid_array_value(value):
            return value.rsplit(",", 1)[0] + ", invalid_number}"

        for filename, name, edit_value, token in (
            (FIRMWARE, "STRIDE", lambda _: "1.2.3", "1.2.3"),
            (GAIT, "phase_offset", invalid_array_value, "invalid_number"),
        ):
            with self.subTest(parameter=name):
                result = self.run_checker((filename, name, edit_value))
                self.assertNotEqual(result.returncode, 0, result.stdout)
                self.assertIn("ValueError", result.stderr)
                self.assertIn(token, result.stderr)


if __name__ == "__main__":
    unittest.main()
