"""Exercise the pre-print CLI without a CAD environment."""
import json
import shlex
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).with_name("cad_preprint_summary.py").resolve()


class PreprintSummaryTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)

    def run_summary(self, *args):
        # -S excludes installed dependencies, including any local CadQuery.
        return subprocess.run([sys.executable, "-S", str(SCRIPT), *args], cwd=self.root,
                              capture_output=True, text=True)

    def test_missing_records_show_inventory_limits_and_pending_work(self):
        result = self.run_summary()
        self.assertEqual(result.returncode, 0, result.stderr)
        for expected in ("deck x2", "servo_bracket x8", "upper_link x4",
                         "lower_link x4", "spacer x4", "22 pieces",
                         "150 x 150 x 150 mm", "140 mm per side",
                         "SERVO_L = 22.2 mm", "servo_body_l (missing)",
                         "horn_spline", "deck separation", "battery bay",
                         "cad/apply_measurements.py", "cad/check_dimensions.py",
                         "cad/assembly_check.py", "cad/make_parts.py"):
            self.assertIn(expected, result.stdout)
        self.assertEqual(list(self.root.iterdir()), [])

    def test_partial_record_separates_matching_and_unapplied_inputs(self):
        record = self.root / "custom record"
        record.mkdir()
        measurements = record / "measurements.json"
        notes = record / "session_notes.json"
        measurements.write_text(json.dumps({"servo_body_l": 22.2, "servo_body_w": 12.1,
                                           "battery_h": 24}), encoding="utf-8")
        notes.write_text(json.dumps({"answers": {"horn_spline": "sample", "hazard_seen": True}}),
                         encoding="utf-8")
        before = {p: p.read_bytes() for p in record.iterdir()}
        result = self.run_summary("--dir", record.name)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("servo_body_l (recorded, matches current CAD)", result.stdout)
        self.assertIn("servo_body_w (recorded, differs from current CAD)", result.stdout)
        self.assertIn("Recorded numeric fields for manual CAD review: battery_h", result.stdout)
        self.assertIn(shlex.quote(str(measurements.resolve())), result.stdout)
        self.assertNotIn("horn_spline", result.stdout)
        self.assertNotIn("hazard_seen", result.stdout)
        self.assertEqual({p: p.read_bytes() for p in record.iterdir()}, before)

    def test_invalid_record_fails_with_diagnostic(self):
        record = self.root / "session1_record"
        record.mkdir()
        (record / "measurements.json").write_text('{"servo_body_l": true}', encoding="utf-8")
        result = self.run_summary()
        self.assertEqual(result.returncode, 1)
        self.assertIn("servo_body_l", result.stderr)
        self.assertNotIn("Traceback", result.stderr)


if __name__ == "__main__":
    unittest.main()
