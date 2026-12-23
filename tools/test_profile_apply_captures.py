#!/usr/bin/env python3
"""Tests for tools/profile_apply_captures.py using synthetic captures."""

from __future__ import annotations

import contextlib
import io
import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import profile_apply_captures as pac
import profile_loader as pl


def _item(key, value, source="physical_action", provenance="operator_input", simulated=False):
    return {
        "key": key,
        "status": "captured",
        "value": value,
        "captured_in_stage": "s1",
        "captured_in_step": f"capture:{key}",
        "capture_source": source,
        "provenance": provenance,
        "simulated": simulated,
    }


class ApplyCapturesTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.profile = self.tmp / "profile.json"
        shutil.copy(pl.DEFAULT_PROFILE_PATH, self.profile)
        self.original = self.profile.read_text(encoding="utf-8")

    def _captures(self, items):
        p = self.tmp / "missing_data.json"
        p.write_text(json.dumps({"plan_name": "synthetic", "items": items}), encoding="utf-8")
        return p

    def _run(self, path, **kw):
        out, err = io.StringIO(), io.StringIO()
        kw.setdefault("force", False)
        kw.setdefault("dry_run", False)
        with contextlib.redirect_stderr(err):
            rc = pac.run(path, self.profile, recorded_at="2026-01-31", out=out, **kw)
        return rc, out.getvalue(), err.getvalue()

    def test_apply_json_captures(self):
        caps = self._captures(
            [
                _item("servo_body_l", "22.7"),
                _item("battery_l", "71.5"),
                _item("pca9685_boot_status", "present", "serial_capture", "real_serial"),
            ]
        )
        rc, out, _ = self._run(caps)
        self.assertEqual(rc, 0)
        prof = pl.load_profile(self.profile)  # validates
        f = prof["geometry"]["measured"]["servo_body_l"]
        self.assertEqual(f["value"], 22.7)
        self.assertEqual(f["status"], "measured")
        self.assertEqual(f["provenance"]["source"], "physical_action/operator_input")
        self.assertEqual(f["provenance"]["recorded_at"], "2026-01-31")
        self.assertEqual(
            pl.export_cad_measurements(prof), {"servo_body_l": 22.7, "battery_l": 71.5}
        )
        self.assertIn("+ servo_body_l: 22.7", out)
        self.assertIn("Ignored (no matching profile slot): pca9685_boot_status", out)
        self.assertIn("geometry.measured.nano_w", out)  # still unmeasured
        self.assertNotIn("geometry.measured.battery_l\n", out.split("Remaining")[1])

    def test_apply_keyvalue_file(self):
        kv = self.tmp / "m.txt"
        kv.write_text("# comment\nnano_l = 43.1\n", encoding="utf-8")
        rc, _, _ = self._run(kv)
        self.assertEqual(rc, 0)
        self.assertEqual(pl.export_cad_measurements(pl.load_profile(self.profile)), {"nano_l": 43.1})

    def test_refuse_overwrite_unless_force(self):
        self.assertEqual(self._run(self._captures([_item("servo_body_l", "22.7")]))[0], 0)
        after_first = self.profile.read_text(encoding="utf-8")
        caps = self._captures([_item("servo_body_l", "23.0")])
        rc, _, err = self._run(caps)
        self.assertEqual(rc, 1)
        self.assertIn("already measured", err)
        self.assertEqual(self.profile.read_text(encoding="utf-8"), after_first)
        rc, _, _ = self._run(caps, force=True)
        self.assertEqual(rc, 0)
        self.assertEqual(pl.load_profile(self.profile)["geometry"]["measured"]["servo_body_l"]["value"], 23.0)

    def test_refuse_simulated_and_serial_provenance(self):
        bad = [
            _item("servo_body_l", "22.7", "physical_action", "operator_input", True),
            _item("servo_body_w", "9", "serial_capture", "real_serial", False),
            _item("servo_body_h", "9", "physical_action", "dry_run_value", False),
            _item("battery_l", "70", "dry_run_placeholder", "dry_run_value", True),
            _item("battery_w", "70", "serial_capture", "mock_serial", True),
        ]
        for item in bad:
            with self.subTest(item=item["key"]):
                rc, _, err = self._run(self._captures([item]))
                self.assertEqual(rc, 1)
                self.assertIn("refused capture", err)
                self.assertEqual(self.profile.read_text(encoding="utf-8"), self.original)

    def test_mixed_refusal_is_all_or_nothing(self):
        caps = self._captures(
            [_item("servo_body_l", "22.7"), _item("servo_body_w", "9", "serial_capture", "real_serial")]
        )
        self.assertEqual(self._run(caps)[0], 1)
        self.assertEqual(self.profile.read_text(encoding="utf-8"), self.original)

    def test_validation_failure_leaves_file_unchanged(self):
        # Negative/NaN-style out-of-range value should fail the profile validator.
        for bad in ("-5", "nan", "1e9", "abc"):
            with self.subTest(value=bad):
                rc, _, err = self._run(self._captures([_item("servo_body_l", bad)]))
                self.assertEqual(rc, 1)
                self.assertTrue(err)
                self.assertEqual(self.profile.read_text(encoding="utf-8"), self.original)
        self.assertEqual([p.name for p in self.tmp.glob("*.tmp")], [])

    def test_validator_rejection_of_note_leaves_file_unchanged(self):
        # A file name containing an invented-provenance marker is caught by the validator.
        kv = self.tmp / "placeholder.txt"
        kv.write_text("nano_l=43.1\n", encoding="utf-8")
        rc, _, err = self._run(kv)
        self.assertEqual(rc, 1)
        self.assertIn("VALIDATION FAILED", err)
        self.assertEqual(self.profile.read_text(encoding="utf-8"), self.original)
        self.assertEqual([p.name for p in self.tmp.glob("*.tmp")], [])

    def test_dry_run_does_not_write(self):
        rc, out, _ = self._run(self._captures([_item("servo_body_l", "22.7")]), dry_run=True)
        self.assertEqual(rc, 0)
        self.assertIn("Would apply 1", out)
        self.assertEqual(self.profile.read_text(encoding="utf-8"), self.original)


    def test_concurrent_applies_to_same_slot_exactly_one_succeeds(self):
        # Each child sleeps right after loading the profile, so without the lock
        # both would pass the "already measured" check on the same stale read.
        child = (
            "import sys, time; sys.path.insert(0, %r)\n"
            "import profile_apply_captures as pac, profile_loader as pl\n"
            "orig = pl.load_profile\n"
            "def slow(*a, **k):\n"
            "    r = orig(*a, **k); time.sleep(0.7); return r\n"
            "pl.load_profile = slow\n"
            "sys.exit(pac.main(sys.argv[1:]))\n"
        ) % str(TOOLS_DIR)
        procs = []
        for value in ("22.7", "33.3"):
            caps = self.tmp / f"caps_{value}.txt"
            caps.write_text(f"servo_body_l={value}\n", encoding="utf-8")
            procs.append(
                subprocess.Popen(
                    [sys.executable, "-c", child, str(caps), "--profile", str(self.profile),
                     "--date", "2026-01-31"],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                )
            )
        results = []
        for p in procs:
            _, err = p.communicate(timeout=30)
            results.append((p.returncode, err))
        codes = sorted(rc for rc, _ in results)
        self.assertEqual(codes, [0, 1], results)
        loser_err = next(err for rc, err in results if rc == 1)
        self.assertIn("already measured", loser_err)
        winner = pl.load_profile(self.profile)
        field = pl.get_field(winner, "geometry.measured.servo_body_l")
        self.assertEqual(field["status"], "measured")
        self.assertIn(field["value"], (22.7, 33.3))
        self.assertTrue((self.tmp / "profile.json.lock").exists())


if __name__ == "__main__":
    unittest.main()
