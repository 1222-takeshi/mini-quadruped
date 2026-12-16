#!/usr/bin/env python3
"""Synthetic regression tests for cad/apply_measurements.py (no CadQuery, no hardware).

Records are written the way tools/session1_recorder.py writes measurements.json
(flat JSON object, key -> mm). Values are derived from apply_measurements.RANGES,
and make_parts.py is replaced by a synthetic temporary file, so the tests add no
dimensions or limits of their own. The CAD checks are replaced by a stub.
"""
import contextlib
import hashlib
import importlib.util
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

CAD = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location("apply_measurements", CAD / "apply_measurements.py")
am = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(am)

PARTS = (
    "# synthetic make_parts.py\n"
    "SERVO_L, SERVO_W, SERVO_H = 1.0, 2.0, 3.0   # tuple line\n"
    "OTHER = 4.0\n"
    "SERVO_LIKE_NAME = 5.0  # not a mapped constant\n"
)


def mid(key):
    lo, hi = am.RANGES[key]
    return (lo + hi) / 2


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class ApplyMeasurementsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.real_parts = digest(am.MAKE_PARTS)

    @classmethod
    def tearDownClass(cls):
        assert digest(am.MAKE_PARTS) == cls.real_parts, "real make_parts.py was modified"

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self._tmp.name)
        self.parts = self.dir / "make_parts.py"
        self.parts.write_text(PARTS, encoding="utf-8")
        self.checks = []

    def tearDown(self):
        self._tmp.cleanup()

    def record(self, data, text=None):
        path = self.dir / "measurements.json"
        path.write_text(text if text is not None else json.dumps(data, indent=2) + "\n", encoding="utf-8")
        return path

    def run_main(self, path, checks_ok=True):
        def fake_check(python_bin, script):
            self.checks.append(script.name)
            return checks_ok

        out, err = io.StringIO(), io.StringIO()
        with mock.patch.object(am, "MAKE_PARTS", self.parts), mock.patch.object(am, "run_check", fake_check), \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = am.main([str(path)])
        return code, out.getvalue(), err.getvalue()

    # --- normal -------------------------------------------------------------
    def test_full_record_at_midpoints_is_accepted(self):
        data = {k: mid(k) for k in am.RANGES}
        got = am.load_and_validate(self.record(data))
        self.assertEqual(got, data)
        self.assertTrue(all(type(v) is float for v in got.values()))

    def test_bounds_are_inclusive_and_ints_become_float(self):
        for side in (0, 1):
            data = {k: am.RANGES[k][side] for k in am.RANGES}
            self.assertEqual(am.load_and_validate(self.record(data)), data)
        key = "servo_body_l"
        whole = int(am.RANGES[key][1])
        self.assertIs(type(am.load_and_validate(self.record({key: whole}))[key]), float)

    def test_constant_map_targets_known_keys(self):
        self.assertTrue(set(am.CONSTANT_MAP) <= set(am.RANGES))

    def test_rewrite_changes_only_mapped_values(self):
        changes = am.update_make_parts(self.parts, {"SERVO_L": 7.5, "SERVO_H": 9.0})
        self.assertEqual(changes, [("SERVO_L", 1.0, 7.5), ("SERVO_H", 3.0, 9.0)])
        self.assertEqual(self.parts.read_text(encoding="utf-8"),
                         PARTS.replace("= 1.0, 2.0, 3.0", "= 7.5, 2.0, 9.0"))

    def test_same_values_leave_file_untouched(self):
        before = self.parts.read_bytes()
        self.assertEqual(am.update_make_parts(self.parts, {"SERVO_L": 1.0, "SERVO_W": 2.0}), [])
        self.assertEqual(self.parts.read_bytes(), before)

    def test_real_make_parts_has_every_mapped_constant(self):
        copy = self.dir / "copy.py"
        copy.write_bytes(am.MAKE_PARTS.read_bytes())
        am.update_make_parts(copy, {c: mid(k) for k, c in am.CONSTANT_MAP.items()})  # raises if one is missing

    def test_main_full_record(self):
        data = {k: mid(k) for k in am.RANGES}
        code, out, err = self.run_main(self.record(data))
        self.assertEqual((code, err), (0, ""))
        for key, const in am.CONSTANT_MAP.items():
            self.assertIn(f"Updated {const}: ", out)
            self.assertIn(f"-> {data[key]} mm", out)
        for key in set(am.RANGES) - set(am.CONSTANT_MAP):
            self.assertIn(f"{key} = {data[key]:g} mm (recorded, apply manually in v1)", out)
        self.assertEqual(self.checks, ["check_dimensions.py", "assembly_check.py"])
        self.assertTrue(out.rstrip().endswith("Overall CAD checks: PASS"))

    def test_main_reports_failing_checks(self):
        code, out, _ = self.run_main(self.record({}), checks_ok=False)
        self.assertEqual(code, 1)
        self.assertTrue(out.rstrip().endswith("Overall CAD checks: FAIL"))

    # --- missing ------------------------------------------------------------
    def test_partial_record_applies_only_present_keys(self):
        data = {k: mid(k) for k in am.RANGES if k not in ("servo_body_h", "battery_h")}
        self.assertEqual(am.load_and_validate(self.record(data)), data)
        code, out, _ = self.run_main(self.record(data))
        self.assertEqual(code, 0)
        self.assertNotIn("SERVO_H", out)
        self.assertNotIn("battery_h", out)
        kept_h = f"= {data['servo_body_l']}, {data['servo_body_w']}, 3.0   # tuple line\n"
        self.assertIn(f"SERVO_L, SERVO_W, SERVO_H {kept_h}", self.parts.read_text(encoding="utf-8"))

    def test_empty_record_changes_nothing(self):
        before = self.parts.read_bytes()
        code, out, _ = self.run_main(self.record({}))
        self.assertEqual(code, 0)
        self.assertIn("No constant values changed in cad/make_parts.py.", out)
        self.assertNotIn("apply manually", out)
        self.assertEqual(self.parts.read_bytes(), before)

    def test_null_value_is_rejected(self):
        with self.assertRaisesRegex(ValueError, r"^servo_body_w: expected a finite number, got None$"):
            am.load_and_validate(self.record({"servo_body_w": None}))

    def test_unreadable_records_are_rejected(self):
        cases = {"missing file": None, "empty file": "", "broken JSON": "{\"nano_l\": ",
                 "not an object": "[1, 2]"}
        for name, text in cases.items():
            with self.subTest(name):
                path = self.dir / "absent.json" if text is None else self.record(None, text)
                with self.assertRaises(ValueError) as ctx:
                    am.load_and_validate(path)
                self.assertRegex(str(ctx.exception), r"^(failed to load|expected a JSON object)")

    def test_missing_constant_in_make_parts(self):
        self.parts.write_text("SERVO_L, SERVO_W = 1.0, 2.0\n", encoding="utf-8")
        before = self.parts.read_bytes()
        with self.assertRaisesRegex(ValueError, r"^constants not found in make_parts\.py: SERVO_H$"):
            am.update_make_parts(self.parts, {"SERVO_L": 7.0, "SERVO_H": 8.0})
        self.assertEqual(self.parts.read_bytes(), before)
        code, _, err = self.run_main(self.record({"servo_body_h": mid("servo_body_h")}))
        self.assertEqual((code, self.checks), (1, []))
        self.assertIn("ERROR: constants not found", err)

    def test_mismatched_assignment_is_rejected(self):
        self.parts.write_text("SERVO_L, SERVO_W = 1.0\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, r"^cannot parse constant assignment"):
            am.update_make_parts(self.parts, {"SERVO_L": 7.0})

    # --- out of range -------------------------------------------------------
    def test_each_key_rejects_values_just_outside_its_range(self):
        for key, (lo, hi) in am.RANGES.items():
            for val in (lo - 0.01, hi + 0.01):
                with self.subTest(key=key, val=val):
                    with self.assertRaisesRegex(ValueError, rf"^{key}: .* mm is out of range \[{lo:g}, {hi:g}\]$"):
                        am.load_and_validate(self.record({key: val}))

    def test_bad_values_and_unknown_keys_are_all_reported(self):
        text = ('{"servo_body_l": NaN, "servo_body_w": Infinity, "servo_body_h": true, '
                '"battery_l": "20", "extra_key": 1.0}')
        with self.assertRaises(ValueError) as ctx:
            am.load_and_validate(self.record(None, text))
        self.assertEqual(str(ctx.exception), "; ".join([
            "servo_body_l: expected a finite number, got nan",
            "servo_body_w: expected a finite number, got inf",
            "servo_body_h: expected a finite number, got True",
            "battery_l: expected a finite number, got '20'",
            "unknown key 'extra_key'",
        ]))

    def test_main_out_of_range_writes_nothing(self):
        lo, _ = am.RANGES["servo_body_l"]
        data = {k: mid(k) for k in am.RANGES}
        data["servo_body_l"] = lo - 1.0
        before = self.parts.read_bytes()
        code, out, err = self.run_main(self.record(data))
        self.assertEqual((code, out, self.checks), (1, "", []))
        self.assertTrue(err.startswith("ERROR: servo_body_l: "))
        self.assertEqual(self.parts.read_bytes(), before)

    def test_duplicate_measurements_rejected_before_applying(self):
        path = self.record(None, r'{"servo_body_l": 22, "\u0073ervo_body_l": 23}')
        before = {p: p.read_bytes() for p in (path, self.parts)}
        code, out, err = self.run_main(path)
        self.assertEqual((code, out, self.checks), (1, "", []))
        self.assertIn(str(path), err)
        self.assertIn("duplicate JSON key 'servo_body_l'", err)
        self.assertEqual({p: p.read_bytes() for p in before}, before)


if __name__ == "__main__":
    unittest.main()
