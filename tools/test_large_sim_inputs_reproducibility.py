#!/usr/bin/env python3
"""Reproducibility tests for tools/check_large_sim_inputs.py.

Complements test_check_large_sim_inputs.py (negative cases): these check that
the validator output is deterministic and independent of JSON formatting or key
order, and that hostile JSON ends in a reported error rather than a traceback.
Only temporary copies are written; repository inputs are never modified.
"""
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_large_sim_inputs as chk  # noqa: E402

INPUTS = chk.ROOT / "simulation/large_quadruped.json"
TEXT = INPUTS.read_text(encoding="utf-8")
BASE = json.loads(TEXT)


def reorder(value):
    """Recursively reverse object key order, keeping list order."""
    if isinstance(value, dict):
        return {key: reorder(value[key]) for key in reversed(list(value))}
    if isinstance(value, list):
        return [reorder(item) for item in value]
    return value


def run_cli(text=None, path=None):
    with tempfile.TemporaryDirectory() as tmp:
        if path is None:
            path = Path(tmp) / "copy.json"
            path.write_text(text, encoding="utf-8")
        result = subprocess.run([sys.executable, "-I", str(Path(chk.__file__)), str(path)],
                                capture_output=True, text=True)
    return result.returncode, result.stdout.replace(str(path), "<path>"), \
        result.stderr.replace(str(path), "<path>")


class DeterminismTest(unittest.TestCase):
    def test_repeated_runs_give_identical_output(self):
        runs = {run_cli(path=INPUTS) for _ in range(3)}
        self.assertEqual(len(runs), 1)
        self.assertEqual(runs.pop()[0], 0)

    def test_repeated_failure_message_is_identical(self):
        data = json.loads(TEXT)
        data["stride"]["unit"] = "m"
        data["gait"]["value"] = "walk"
        text = json.dumps(data)
        runs = {run_cli(text) for _ in range(3)}
        self.assertEqual(len(runs), 1)
        self.assertEqual(runs.pop()[0], 1)


class CanonicalFormTest(unittest.TestCase):
    def test_formatting_variants_are_equivalent(self):
        expected = run_cli(TEXT)
        self.assertEqual(expected[0], 0)
        for name, text in {
            "compact": json.dumps(BASE, separators=(",", ":")),
            "indent4_sorted": json.dumps(BASE, indent=4, sort_keys=True),
            "ascii_escaped": json.dumps(BASE, ensure_ascii=True),
            "crlf": TEXT.replace("\n", "\r\n"),
        }.items():
            with self.subTest(name=name):
                self.assertEqual(run_cli(text), expected)

    def test_key_order_independence(self):
        for data in (reorder(BASE), json.loads(json.dumps(BASE, sort_keys=True))):
            chk.validate(data)
        self.assertEqual(run_cli(json.dumps(reorder(BASE)))[0], 0)

    def test_round_trip_preserves_data(self):
        self.assertEqual(json.loads(json.dumps(BASE, sort_keys=True)), BASE)

    def test_failure_is_independent_of_key_order(self):
        data = json.loads(TEXT)
        data["mass_budget"]["value"]["frame"][1] += 1.0
        original = run_cli(json.dumps(data))
        self.assertEqual(original[0], 1)
        self.assertEqual(run_cli(json.dumps(reorder(data))), original)


class HostileJsonTest(unittest.TestCase):
    def assert_reported(self, text, expected_text=None):
        code, _, stderr = run_cli(text)
        self.assertEqual(code, 1)
        self.assertNotIn("Traceback", stderr)
        if expected_text:
            self.assertIn(expected_text, stderr)

    def test_duplicate_keys_at_root_and_in_nested_objects_are_reported(self):
        cases = (
            ('{"stride": null, ' + TEXT.lstrip()[1:], "stride"),
            (TEXT.replace('"stride": {', '"stride": {"value": null,', 1), "value"),
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "inputs.json"
            for text, key in cases:
                with self.subTest(key=key):
                    contents = text.encode("utf-8")
                    path.write_bytes(contents)
                    code, out, err = run_cli(path=path)
                    self.assertEqual((code, out), (1, ""))
                    self.assertEqual(err, f"<path>: duplicate JSON key {key!r}\n")
                    self.assertEqual(path.read_bytes(), contents)
                    self.assertEqual(list(Path(tmp).iterdir()), [path])

    def test_non_finite_literals_are_rejected(self):
        for literal in ("NaN", "Infinity", "-Infinity", "1e999"):
            with self.subTest(literal=literal):
                self.assert_reported(self.stride_with(literal),
                                     "stride: expected a positive number")

    @staticmethod
    def stride_with(literal):
        marker = '"__LITERAL__"'
        data = json.loads(TEXT)
        data["stride"]["value"] = "__LITERAL__"
        return json.dumps(data).replace(marker, literal)

    def test_huge_integer_is_a_validation_error(self):
        data = json.loads(TEXT)
        data["stride"]["value"] = 10 ** 400
        with self.assertRaisesRegex(ValueError, "stride: expected a positive number"):
            chk.validate(data)
        self.assert_reported(json.dumps(data), "stride: expected a positive number")

    def test_deeply_nested_json_is_reported(self):
        self.assert_reported("[" * 100000)

    def test_non_object_roots_are_reported(self):
        for text in ("null", "[]", "1", '"x"', ""):
            with self.subTest(text=text):
                self.assert_reported(text)


if __name__ == "__main__":
    unittest.main()
