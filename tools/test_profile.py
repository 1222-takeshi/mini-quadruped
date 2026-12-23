#!/usr/bin/env python3
"""Unit tests for individual profile v1 loader, validator, and consistency check."""

from __future__ import annotations

import contextlib
import copy
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import check_profile as cp
import profile_loader as pl


class TestIndividualProfileV1(unittest.TestCase):
    def setUp(self) -> None:
        self.profile = pl.load_profile(pl.DEFAULT_PROFILE_PATH)

    def test_default_profile_loads_and_validates(self) -> None:
        self.assertEqual(self.profile["schema_version"], "1.0")
        self.assertEqual(self.profile["profile_version"], 1)
        self.assertEqual(self.profile["robot_id"], "mini_quadruped")
        self.assertEqual(pl.validate_profile(self.profile), [])

    def test_measured_geometry_slots_start_unmeasured_and_null(self) -> None:
        measured = self.profile["geometry"]["measured"]
        for key in ("servo_body_l", "servo_body_w", "servo_body_h", "battery_l", "battery_w", "battery_h"):
            self.assertIn(key, measured)
        for key, field in measured.items():
            with self.subTest(key=key):
                self.assertIsNone(field["value"])
                self.assertEqual(field["status"], "unmeasured")
                self.assertEqual(field["unit"], "mm")
        self.assertEqual(pl.export_cad_measurements(self.profile), {})

    def test_servo_calibration_initial_defaults_and_unmeasured_slots(self) -> None:
        for leg in pl.LEGS:
            hip = self.profile["servos"]["legs"][leg]["hip"]
            knee = self.profile["servos"]["legs"][leg]["knee"]
            with self.subTest(leg=leg):
                # Knee offsets default to -25 deg from firmware
                self.assertEqual(knee["offset"]["value"], -25.0)
                self.assertEqual(knee["offset"]["unit"], "deg")
                self.assertEqual(knee["offset"]["status"], "default")

                # All other direction / offset / range slots start null/unmeasured
                for slot in ("direction", "offset", "range_min", "range_max"):
                    self.assertIsNone(hip[slot]["value"])
                    self.assertEqual(hip[slot]["status"], "unmeasured")
                for slot in ("direction", "range_min", "range_max"):
                    self.assertIsNone(knee[slot]["value"])
                    self.assertEqual(knee[slot]["status"], "unmeasured")

    def test_confirmed_battery_and_board_inventory(self) -> None:
        battery = self.profile["power"]["battery_type"]
        self.assertEqual(battery["value"], "2S Li-Ion")
        self.assertEqual(battery["status"], "confirmed")

        controller = self.profile["boards"]["controller"]["model"]
        self.assertEqual(controller["value"], "Arduino Nano (clone)")
        self.assertEqual(controller["status"], "confirmed")

        pwm_driver = self.profile["boards"]["pwm_driver"]["model"]
        self.assertEqual(pwm_driver["value"], "PCA9685 16ch I2C")
        self.assertEqual(pwm_driver["status"], "confirmed")

        inv = pl.get_inventory_summary(self.profile)
        self.assertEqual(inv["battery_type"], "2S Li-Ion")
        self.assertEqual(inv["pwm_i2c_address"], "0x40")

    def test_mass_estimates_present_and_measured_slot_unmeasured(self) -> None:
        mass = self.profile["mass"]
        self.assertEqual(mass["total_estimated"]["status"], "estimated")
        self.assertEqual(mass["total_estimated"]["unit"], "g")
        self.assertGreaterEqual(
            mass["total_estimated"]["value"], mass["budget_min"]["value"]
        )
        self.assertLessEqual(
            mass["total_estimated"]["value"], mass["budget_max"]["value"]
        )
        self.assertIsNone(mass["total_measured"]["value"])
        self.assertEqual(mass["total_measured"]["status"], "unmeasured")

    def test_every_leaf_field_has_value_unit_status_provenance(self) -> None:
        fields = list(pl.iter_fields(self.profile))
        self.assertGreater(len(fields), 50)
        for path, field in fields:
            with self.subTest(path=path):
                self.assertEqual(set(field.keys()), pl.FIELD_KEYS)

    # ---- Validator anti-invention tests ----

    def test_rejects_measured_status_without_source_note(self) -> None:
        cases = [
            ("null_source_and_note", {"source": None, "note": None}),
            ("null_source", {"source": None, "note": "Measured with calipers"}),
            ("empty_source", {"source": "   ", "note": "Measured with calipers"}),
            ("null_note", {"source": "Session 1 Section 0", "note": None}),
            ("empty_note", {"source": "Session 1 Section 0", "note": "  "}),
        ]
        for name, prov in cases:
            with self.subTest(case=name):
                p = copy.deepcopy(self.profile)
                p["geometry"]["measured"]["servo_body_l"] = {
                    "value": 22.4,
                    "unit": "mm",
                    "status": "measured",
                    "provenance": prov,
                }
                errors = pl.validate_profile(p)
                self.assertTrue(errors, f"expected validation error for {name}")
                self.assertTrue(
                    any("source note" in e or "provenance" in e for e in errors),
                    errors,
                )

    def test_rejects_invented_or_placeholder_measured_provenance(self) -> None:
        bad_notes = [
            ("Session 1", "TBD after arrival"),
            ("Session 1", "Assumed from datasheet"),
            ("Session 1", "Placeholder value until measured"),
            ("cad/measurements_sample.json", "Copied from sample file"),
            ("N/A", "22.2 mm"),
            ("Session 1", "Estimated with ruler guess"),
            ("Session 1", "Typical MG90S body length"),
        ]
        for source, note in bad_notes:
            with self.subTest(source=source, note=note):
                p = copy.deepcopy(self.profile)
                p["geometry"]["measured"]["servo_body_l"] = {
                    "value": 22.2,
                    "unit": "mm",
                    "status": "measured",
                    "provenance": {"source": source, "note": note},
                }
                errors = pl.validate_profile(p)
                self.assertTrue(errors, f"expected rejection for {source!r} / {note!r}")

    def test_rejects_unmeasured_status_with_non_null_value(self) -> None:
        p = copy.deepcopy(self.profile)
        p["geometry"]["measured"]["battery_l"]["value"] = 75.0
        errors = pl.validate_profile(p)
        self.assertTrue(errors)
        self.assertTrue(any("unmeasured" in e and "null" in e for e in errors), errors)

    def test_rejects_measured_geometry_with_default_or_estimated_status(self) -> None:
        p = copy.deepcopy(self.profile)
        p["geometry"]["measured"]["battery_l"] = {
            "value": 75.0,
            "unit": "mm",
            "status": "estimated",
            "provenance": {
                "source": "docs/FRAME_DESIGN.md",
                "note": "Approximate class dimension.",
            },
        }
        errors = pl.validate_profile(p)
        self.assertTrue(errors)
        self.assertTrue(any("measured geometry slot" in e for e in errors), errors)

    def test_accepts_valid_measured_entries_and_exports_cad_dict(self) -> None:
        p = copy.deepcopy(self.profile)
        p["geometry"]["measured"]["servo_body_l"] = {
            "value": 22.4,
            "unit": "mm",
            "status": "measured",
            "provenance": {
                "source": "Issue #38 Session 1 Section 0",
                "recorded_at": "2026-12-24",
                "note": "Digital caliper max of 3 MG90S samples (22.3, 22.4, 22.3 mm).",
            },
        }
        p["servos"]["legs"]["FL"]["hip"]["direction"] = {
            "value": 1,
            "unit": "sign",
            "status": "measured",
            "provenance": {
                "source": "Issue #4 Session 1 Section 2",
                "recorded_at": "2026-12-24",
                "note": "Verified +20 deg sweep moves leg forward.",
            },
        }
        p["servos"]["legs"]["FL"]["hip"]["range_min"] = {
            "value": 25.0,
            "unit": "deg",
            "status": "measured",
            "provenance": {
                "source": "Issue #4 Session 1 Section 2",
                "note": "Observed binding-free lower stop.",
            },
        }
        p["servos"]["legs"]["FL"]["hip"]["range_max"] = {
            "value": 145.0,
            "unit": "deg",
            "status": "measured",
            "provenance": {
                "source": "Issue #4 Session 1 Section 2",
                "note": "Observed binding-free upper stop.",
            },
        }
        self.assertEqual(pl.validate_profile(p), [])
        self.assertEqual(pl.export_cad_measurements(p), {"servo_body_l": 22.4})

    def test_domain_validation_errors(self) -> None:
        # Invalid servo direction
        p = copy.deepcopy(self.profile)
        p["servos"]["legs"]["FR"]["hip"]["direction"] = {
            "value": 2,
            "unit": "sign",
            "status": "measured",
            "provenance": {"source": "Session 1", "note": "Bench test."},
        }
        self.assertTrue(any("direction" in e for e in pl.validate_profile(p)))

        # Inverted range_min >= range_max
        p2 = copy.deepcopy(self.profile)
        p2["servos"]["legs"]["RL"]["knee"]["range_min"] = {
            "value": 150.0,
            "unit": "deg",
            "status": "measured",
            "provenance": {"source": "Session 1", "note": "Bench test."},
        }
        p2["servos"]["legs"]["RL"]["knee"]["range_max"] = {
            "value": 120.0,
            "unit": "deg",
            "status": "measured",
            "provenance": {"source": "Session 1", "note": "Bench test."},
        }
        self.assertTrue(any("range_min" in e for e in pl.validate_profile(p2)))

        # Duplicate PCA9685 channel
        p3 = copy.deepcopy(self.profile)
        p3["servos"]["legs"]["FR"]["hip"]["channel"]["value"] = 0
        self.assertTrue(any("duplicate channel" in e for e in pl.validate_profile(p3)))

        # Out-of-bounds measured battery dimension
        p4 = copy.deepcopy(self.profile)
        p4["geometry"]["measured"]["battery_l"] = {
            "value": 500.0,
            "unit": "mm",
            "status": "measured",
            "provenance": {"source": "Session 1", "note": "Caliper reading."},
        }
        self.assertTrue(any("outside plausible range" in e for e in pl.validate_profile(p4)))

        # Bad recorded_at date format
        p5 = copy.deepcopy(self.profile)
        p5["power"]["battery_type"]["provenance"]["recorded_at"] = "12/05/2026"
        self.assertTrue(any("recorded_at" in e for e in pl.validate_profile(p5)))

    def test_load_profile_raises_on_invalid_file(self) -> None:
        bad = copy.deepcopy(self.profile)
        bad["geometry"]["measured"]["battery_h"] = {
            "value": 20.0,
            "unit": "mm",
            "status": "measured",
            "provenance": {"source": None, "note": None},
        }
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "bad_profile.json"
            path.write_text(json.dumps(bad), encoding="utf-8")
            with self.assertRaises(pl.ProfileValidationError):
                pl.load_profile(path)

    def test_reader_helpers(self) -> None:
        geo = pl.get_geometry_defaults(self.profile)
        self.assertEqual(geo["upper_link_l1"], 50.0)
        self.assertEqual(geo["lower_link_l2"], 60.0)
        self.assertEqual(geo["hip_x"], 45.0)
        self.assertEqual(geo["hip_y"], 36.0)
        self.assertEqual(geo["hip_z"], -50.0)
        self.assertEqual(geo["hip_height"], 95.0)

        cal = pl.get_servo_calibration(self.profile)
        self.assertEqual(cal["FL"]["hip"]["channel"], 0)
        self.assertEqual(cal["RR"]["knee"]["offset"], -25.0)
        self.assertIsNone(cal["RR"]["hip"]["offset"])

        field = pl.get_field(self.profile, "power.battery_type")
        self.assertEqual(field["value"], "2S Li-Ion")
        with self.assertRaises(KeyError):
            pl.get_field(self.profile, "power.nonexistent")

    # ---- Standalone consistency checker tests ----

    def test_rejects_measured_status_with_null_value(self) -> None:
        p = copy.deepcopy(self.profile)
        p["mass"]["total_measured"] = {
            "value": None,
            "unit": "g",
            "status": "measured",
            "provenance": {
                "source": "Session 1 Section 3",
                "note": "Weighed on kitchen scale.",
            },
        }
        errors = pl.validate_profile(p)
        self.assertTrue(any("non-null" in e for e in errors), errors)

    def test_consistency_check_passes_on_repo(self) -> None:
        results = cp.check_profile_consistency(self.profile)
        failures = [msg for ok, msg in results if not ok]
        self.assertEqual(failures, [], f"unexpected failures: {failures}")
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = cp.main([])
        self.assertEqual(rc, 0)
        self.assertIn("ALL PASS", buf.getvalue())

    def test_consistency_check_detects_cad_geometry_drift(self) -> None:
        drifted = copy.deepcopy(self.profile)
        drifted["geometry"]["defaults"]["hip_x"]["value"] = 48.0
        results = cp.check_profile_consistency(drifted)
        failures = [msg for ok, msg in results if not ok]
        self.assertTrue(
            any("hip_x" in msg and "HIP_X" in msg for msg in failures), failures
        )

    def test_consistency_check_detects_assembly_geometry_drift(self) -> None:
        drifted = copy.deepcopy(self.profile)
        drifted["geometry"]["defaults"]["hip_z"]["value"] = -45.0
        results = cp.check_profile_consistency(drifted)
        failures = [msg for ok, msg in results if not ok]
        self.assertTrue(
            any("hip_z" in msg and "HIP_Z" in msg for msg in failures), failures
        )

    def test_consistency_check_detects_firmware_knee_offset_drift(self) -> None:
        drifted = copy.deepcopy(self.profile)
        drifted["servos"]["legs"]["RL"]["knee"]["offset"]["value"] = -20.0
        results = cp.check_profile_consistency(drifted)
        failures = [msg for ok, msg in results if not ok]
        self.assertTrue(
            any("RL.knee.offset" in msg and "KNEE_OFFSET" in msg for msg in failures),
            failures,
        )

    def test_consistency_check_allows_measured_knee_offset_override(self) -> None:
        calibrated = copy.deepcopy(self.profile)
        calibrated["servos"]["legs"]["FR"]["knee"]["offset"] = {
            "value": -22.5,
            "unit": "deg",
            "status": "measured",
            "provenance": {
                "source": "Issue #4 Session 1 Section 2",
                "recorded_at": "2026-12-24",
                "note": "Measured neutral knee alignment after horn fit.",
            },
        }
        results = cp.check_profile_consistency(calibrated)
        failures = [msg for ok, msg in results if not ok]
        self.assertEqual(failures, [], f"unexpected failures: {failures}")

    def test_cli_returns_nonzero_on_invalid_profile(self) -> None:
        bad = copy.deepcopy(self.profile)
        bad["geometry"]["measured"]["servo_body_w"] = {
            "value": 11.8,
            "unit": "mm",
            "status": "measured",
            "provenance": {"source": "docs/FRAME_DESIGN.md", "note": "Assumed typical width"},
        }
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "bad.json"
            path.write_text(json.dumps(bad), encoding="utf-8")
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = cp.main(["--profile", str(path)])
            self.assertEqual(rc, 1)
            self.assertIn("FAILURES", buf.getvalue())


if __name__ == "__main__":
    unittest.main()
