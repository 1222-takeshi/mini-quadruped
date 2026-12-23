#!/usr/bin/env python3
"""Tests for tools/session_runner.py (R5 dry-run session runner)."""

from __future__ import annotations

import copy
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import hils_log as hlog  # noqa: E402
import nano_serial_mock as mock  # noqa: E402
import session_runner as sr  # noqa: E402

ROOT = TOOLS_DIR.parent
RUNNER = TOOLS_DIR / "session_runner.py"
REPLAY = TOOLS_DIR / "hils_log_replay.py"
SAMPLE_PLAN = ROOT / "session_plans" / "sample_session1.json"


def _run_cli(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(RUNNER), *args],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )


def _read_jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


class DryRunEndToEndTest(unittest.TestCase):
    def test_sample_plan_dry_run_end_to_end(self):
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "run1"
            res = _run_cli(str(SAMPLE_PLAN), "--dry-run", "--output-dir", str(out_dir))
            self.assertEqual(res.returncode, 0, res.stderr + "\n" + res.stdout)

            # Preflight PASS lines are explicitly printed.
            for check_name in sr.MANDATORY_PREFLIGHT_CHECKS:
                self.assertRegex(res.stdout, rf"(?m)^PASS {check_name}: ")

            # All expected artifacts exist.
            transcript_path = out_dir / "transcript.jsonl"
            hils_path = out_dir / "hils_log.jsonl"
            missing_json_path = out_dir / "missing_data.json"
            missing_md_path = out_dir / "missing_data.md"
            summary_json_path = out_dir / "summary.json"
            summary_md_path = out_dir / "summary.md"
            for path in (
                transcript_path,
                hils_path,
                missing_json_path,
                missing_md_path,
                summary_json_path,
                summary_md_path,
            ):
                self.assertTrue(path.is_file(), f"Missing artifact: {path.name}")

            # Transcript records preflight, pauses, boot banner, and all serial steps.
            transcript = _read_jsonl(transcript_path)
            statuses = {(row["stage_id"], row["step_id"]): row["status"] for row in transcript}
            self.assertEqual(statuses[("preflight", "profile_validity")], "pass")
            self.assertEqual(statuses[("preflight", "dynamics_inputs_validity")], "pass")
            self.assertEqual(statuses[("preflight", "firmware_compile_size_record")], "pass")
            self.assertEqual(statuses[("bench_safety_setup", "pause")], "dry_run_auto_acknowledged")
            self.assertEqual(statuses[("serial_bringup_checks", "boot_banner")], "pass")
            self.assertEqual(statuses[("serial_bringup_checks", "pca_status_before")], "pass")
            self.assertEqual(statuses[("serial_bringup_checks", "pca_status_after")], "pass")
            self.assertEqual(statuses[("post_motion_inspection", "pause")], "dry_run_auto_acknowledged")

            # HILS log validates strictly and replays identically via hils_log_replay.py.
            records = hlog.load_log(hils_path)
            self.assertEqual(
                hlog.replay_commands(records),
                ["?", "i", "c", "s 0 0", "s 0 90", "s 0 180", "n", "p", "i"],
            )
            self.assertTrue(all(rec["source"] == "nano_serial_mock" for rec in records))
            replay_res = subprocess.run(
                [sys.executable, str(REPLAY), str(hils_path), "--check"],
                cwd=ROOT,
                capture_output=True,
                text=True,
            )
            self.assertEqual(replay_res.returncode, 0, replay_res.stderr)

            # Missing-data checklist captures serial fields and flags physical fields.
            checklist = json.loads(missing_json_path.read_text(encoding="utf-8"))
            self.assertEqual(checklist["required_total"], 5)
            self.assertEqual(checklist["captured_count"], 3)
            self.assertEqual(checklist["missing_count"], 2)
            self.assertEqual(
                set(checklist["captured_keys"]),
                {"pca9685_boot_status", "pca9685_write_failures_after", "imu_status"},
            )
            self.assertEqual(
                set(checklist["missing_keys"]),
                {"ubec_rail_voltage_v", "servo_sweep_visual_ok"},
            )
            missing_md = missing_md_path.read_text(encoding="utf-8")
            self.assertIn("- [ ] `ubec_rail_voltage_v`", missing_md)
            self.assertIn("- [ ] `servo_sweep_visual_ok`", missing_md)
            self.assertIn("- [x] `pca9685_boot_status` (`serial_capture`) = `present`", missing_md)

            # Summary reflects PASS status, counts, and captured fields.
            summary = json.loads(summary_json_path.read_text(encoding="utf-8"))
            self.assertEqual(summary["status"], "PASS")
            self.assertEqual(summary["mode"], "dry-run")
            self.assertEqual(summary["counts"]["serial_passed"], 10)
            self.assertEqual(summary["counts"]["serial_failed"], 0)
            self.assertEqual(summary["counts"]["physical_pauses"], 2)
            self.assertEqual(summary["captured_fields"]["pca9685_boot_status"], "present")
            self.assertEqual(summary["captured_fields"]["pca9685_write_failures_after"], "0")
            self.assertEqual(summary["captured_fields"]["imu_status"], "no imu")

            summary_md = summary_md_path.read_text(encoding="utf-8")
            self.assertIn("| `profile_validity` | PASS |", summary_md)
            self.assertIn("| `dynamics_inputs_validity` | PASS |", summary_md)
            self.assertIn("| `firmware_compile_size_record` | PASS |", summary_md)


class RealHardwareSafetyGateTest(unittest.TestCase):
    def test_cli_refuses_without_explicit_flags(self):
        cases = (
            ("no_flags", []),
            ("port_only", ["--port", "/dev/ttyUSB0"]),
            ("ack_only", ["--i-understand-real-hardware"]),
            ("blank_port_and_ack", ["--port", "   ", "--i-understand-real-hardware"]),
            ("dry_run_with_port", ["--dry-run", "--port", "/dev/ttyUSB0"]),
            ("dry_run_with_ack", ["--dry-run", "--i-understand-real-hardware"]),
            (
                "dry_run_with_both",
                ["--dry-run", "--port", "/dev/ttyUSB0", "--i-understand-real-hardware"],
            ),
        )
        for label, extra_args in cases:
            with self.subTest(case=label), tempfile.TemporaryDirectory() as tmp:
                out_dir = Path(tmp) / "should_not_exist"
                res = _run_cli(str(SAMPLE_PLAN), "--output-dir", str(out_dir), *extra_args)
                self.assertEqual(res.returncode, 2, f"{label}: stdout={res.stdout} stderr={res.stderr}")
                self.assertIn("REFUSED:", res.stderr)
                self.assertFalse(out_dir.exists(), f"{label}: output dir must not be created on refusal")

    def test_api_refuses_and_never_calls_serial_opener(self):
        plan = sr.load_plan(SAMPLE_PLAN)
        called = False

        def fail_if_called(*_args):
            nonlocal called
            called = True
            raise AssertionError("serial_opener must not be called on refusal")

        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "refused"
            for kwargs in (
                {"dry_run": False, "port": None, "i_understand_real_hardware": False},
                {"dry_run": False, "port": "/dev/ttyUSB0", "i_understand_real_hardware": False},
                {"dry_run": False, "port": None, "i_understand_real_hardware": True},
                {"dry_run": True, "port": "/dev/ttyUSB0", "i_understand_real_hardware": False},
            ):
                with self.assertRaises(sr.SafetyRefusalError):
                    sr.run_session(
                        plan,
                        output_dir=out_dir,
                        serial_opener=fail_if_called,
                        **kwargs,
                    )
            self.assertFalse(called)
            self.assertFalse(out_dir.exists())


class MissingDataDetectionTest(unittest.TestCase):
    def test_strict_required_fields_fails_when_physical_fields_uncaptured(self):
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "strict"
            res = _run_cli(
                str(SAMPLE_PLAN),
                "--dry-run",
                "--strict-required-fields",
                "--output-dir",
                str(out_dir),
            )
            self.assertEqual(res.returncode, 1)
            summary = json.loads((out_dir / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(summary["status"], "FAIL")
            self.assertIn("Missing 2 required field(s)", summary["failure_reason"])

    def test_detects_unbound_and_skipped_serial_required_fields(self):
        plan = sr.load_plan(SAMPLE_PLAN)
        plan["required_fields"].append(
            {
                "key": "never_captured_metric",
                "description": "Metric with no capture step in the plan.",
                "source": "serial_capture",
            }
        )
        # Force a mismatch midway through serial_bringup_checks so pca_status_after is skipped.
        serial_stage = next(s for s in plan["stages"] if s["type"] == "serial_commands")
        center_step = next(st for st in serial_stage["steps"] if st["id"] == "center_all")
        center_step["expected_pattern"] = "^unexpected_literal$"

        with tempfile.TemporaryDirectory() as tmp:
            result = sr.run_session(
                plan,
                output_dir=Path(tmp) / "mismatch",
                dry_run=True,
                out=lambda _msg: None,
            )
            self.assertEqual(result["exit_code"], 1)
            checklist = result["checklist"]
            items = {item["key"]: item for item in checklist["items"]}

            self.assertEqual(items["pca9685_boot_status"]["status"], "captured")
            self.assertEqual(items["pca9685_write_failures_after"]["status"], "missing")
            self.assertIn("skipped", items["pca9685_write_failures_after"]["reason"])
            self.assertEqual(items["imu_status"]["status"], "missing")
            self.assertEqual(items["never_captured_metric"]["status"], "missing")
            self.assertIn("not captured", items["never_captured_metric"]["reason"])

    def test_capture_as_and_all_required_fields_captured_passes_strict(self):
        plan = {
            "schema": "session-plan",
            "schema_version": 1,
            "name": "serial_only_complete",
            "description": "Serial-only plan where all required fields are captured.",
            "required_fields": [
                {
                    "key": "center_reply",
                    "description": "Reply from center command",
                    "source": "serial_capture",
                },
                {
                    "key": "pca_boot",
                    "description": "PCA boot status",
                    "source": "serial_capture",
                },
            ],
            "stages": [
                {
                    "id": "preflight",
                    "type": "preflight",
                    "title": "Preflight",
                    "checks": list(sr.MANDATORY_PREFLIGHT_CHECKS),
                },
                {
                    "id": "serial",
                    "type": "serial_commands",
                    "title": "Serial",
                    "steps": [
                        {
                            "id": "center",
                            "command": "c",
                            "expected_pattern": "^center$",
                            "capture_as": "center_reply",
                        },
                        {
                            "id": "pca",
                            "command": "i",
                            "expected_pattern": r"^pca9685 boot=(?P<pca_boot>present|absent)\b",
                        },
                    ],
                },
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            result = sr.run_session(
                plan,
                output_dir=Path(tmp) / "complete",
                dry_run=True,
                strict_required_fields=True,
                out=lambda _msg: None,
            )
            self.assertEqual(result["exit_code"], 0)
            self.assertEqual(result["checklist"]["missing_count"], 0)
            self.assertEqual(result["summary"]["captured_fields"]["center_reply"], "center")
            self.assertEqual(result["summary"]["captured_fields"]["pca_boot"], "present")


class PreflightChecksTest(unittest.TestCase):
    def test_preflight_never_silently_skipped_even_when_omitted_from_plan(self):
        plan = sr.load_plan(SAMPLE_PLAN)
        plan["stages"] = [s for s in plan["stages"] if s["type"] != "preflight"]
        lines: list[str] = []
        with tempfile.TemporaryDirectory() as tmp:
            result = sr.run_session(
                plan,
                output_dir=Path(tmp) / "no_preflight_stage",
                dry_run=True,
                out=lines.append,
            )
            self.assertEqual(result["exit_code"], 0)
            ran = [pf["check"] for pf in result["summary"]["preflight"]]
            self.assertEqual(tuple(ran), sr.MANDATORY_PREFLIGHT_CHECKS)
            for name in sr.MANDATORY_PREFLIGHT_CHECKS:
                self.assertTrue(any(line.startswith(f"PASS {name}: ") for line in lines))

    def test_profile_preflight_failure_reports_all_checks_and_halts_before_serial(self):
        plan = sr.load_plan(SAMPLE_PLAN)
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            bad_profile = tmp_path / "bad_profile.json"
            bad_profile.write_text('{"schema_version": "bad"}\n', encoding="utf-8")
            paths = sr.PreflightPaths(profile=bad_profile)
            lines: list[str] = []
            out_dir = tmp_path / "pf_fail"
            result = sr.run_session(
                plan,
                output_dir=out_dir,
                dry_run=True,
                preflight_paths=paths,
                out=lines.append,
            )
            self.assertEqual(result["exit_code"], 1)
            pf_map = {pf["check"]: pf["status"] for pf in result["summary"]["preflight"]}
            self.assertEqual(
                pf_map,
                {
                    "profile_validity": "fail",
                    "dynamics_inputs_validity": "pass",
                    "firmware_compile_size_record": "pass",
                },
            )
            self.assertTrue(any(line.startswith("FAIL profile_validity: ") for line in lines))
            self.assertTrue(any(line.startswith("PASS dynamics_inputs_validity: ") for line in lines))
            self.assertTrue(any(line.startswith("PASS firmware_compile_size_record: ") for line in lines))
            self.assertEqual(result["summary"]["counts"]["serial_passed"], 0)
            self.assertIsNone(result["summary"]["artifacts"]["hils_log"])
            self.assertFalse((out_dir / "hils_log.jsonl").exists())

    def test_dynamics_preflight_failure_reports_fail_line(self):
        plan = sr.load_plan(SAMPLE_PLAN)
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            bad_params = tmp_path / "bad_dynamics.json"
            bad_params.write_text("{}\n", encoding="utf-8")
            paths = sr.PreflightPaths(dynamics_params=bad_params)
            result = sr.run_session(
                plan,
                output_dir=tmp_path / "dyn_fail",
                dry_run=True,
                preflight_paths=paths,
                out=lambda _msg: None,
            )
            self.assertEqual(result["exit_code"], 1)
            pf_map = {pf["check"]: pf["status"] for pf in result["summary"]["preflight"]}
            self.assertEqual(pf_map["profile_validity"], "pass")
            self.assertEqual(pf_map["dynamics_inputs_validity"], "fail")
            self.assertEqual(pf_map["firmware_compile_size_record"], "pass")

    def test_firmware_compile_size_missing_or_mismatch_reports_fail_line(self):
        plan = sr.load_plan(SAMPLE_PLAN)
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            bad_bringup = tmp_path / "BRINGUP.md"
            bad_bringup.write_text("# Bringup\n\nNo compile size section here.\n", encoding="utf-8")
            paths = sr.PreflightPaths(bringup_doc=bad_bringup)
            result = sr.run_session(
                plan,
                output_dir=tmp_path / "fw_fail",
                dry_run=True,
                preflight_paths=paths,
                out=lambda _msg: None,
            )
            self.assertEqual(result["exit_code"], 1)
            pf_map = {pf["check"]: pf["status"] for pf in result["summary"]["preflight"]}
            self.assertEqual(pf_map["profile_validity"], "pass")
            self.assertEqual(pf_map["dynamics_inputs_validity"], "pass")
            self.assertEqual(pf_map["firmware_compile_size_record"], "fail")


class SerialErrorAndGuardedRealPathTest(unittest.TestCase):
    def test_boot_banner_timeout_fails_cleanly(self):
        plan = sr.load_plan(SAMPLE_PLAN)
        with tempfile.TemporaryDirectory() as tmp:
            result = sr.run_session(
                plan,
                output_dir=Path(tmp) / "timeout",
                dry_run=True,
                mock_factory=lambda **kw: mock.MockNano(responsive=False, **kw),
                out=lambda _msg: None,
            )
            self.assertEqual(result["exit_code"], 1)
            self.assertEqual(result["summary"]["status"], "FAIL")
            self.assertIn("boot banner", result["summary"]["failure_reason"].lower())

    def test_real_mode_operator_decline_aborts_before_opening_serial(self):
        plan = sr.load_plan(SAMPLE_PLAN)
        opened = False

        def opener(*_args):
            nonlocal opened
            opened = True
            raise AssertionError("Serial port must not be opened after safety refusal")

        with tempfile.TemporaryDirectory() as tmp:
            result = sr.run_session(
                plan,
                output_dir=Path(tmp) / "aborted",
                dry_run=False,
                port="/dev/ttyFAKE_IN_MEMORY",
                i_understand_real_hardware=True,
                serial_opener=opener,
                input_fn=lambda _prompt: "no",
                out=lambda _msg: None,
            )
            self.assertFalse(opened)
            self.assertEqual(result["exit_code"], 1)
            self.assertEqual(result["summary"]["status"], "ABORTED")
            self.assertIsNone(result["summary"]["artifacts"]["hils_log"])

    def test_real_mode_code_path_with_in_memory_transport_captures_all_fields(self):
        """Exercise the real-mode transport wrapper using an in-memory MockNano (no hardware)."""
        plan = sr.load_plan(SAMPLE_PLAN)
        answers = iter(["yes", "5.12", "yes", "yes"])

        def in_memory_opener(port_name, baud_rate, timeout_s):
            self.assertEqual(port_name, "/dev/ttyFAKE_IN_MEMORY")
            self.assertEqual(baud_rate, 9600)
            self.assertEqual(timeout_s, 1.0)
            return mock.MockNano(timeout=0)

        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "in_mem_real"
            result = sr.run_session(
                plan,
                output_dir=out_dir,
                dry_run=False,
                port="/dev/ttyFAKE_IN_MEMORY",
                i_understand_real_hardware=True,
                strict_required_fields=True,
                serial_opener=in_memory_opener,
                input_fn=lambda _prompt: next(answers),
                out=lambda _msg: None,
            )
            self.assertEqual(result["exit_code"], 0)
            self.assertEqual(result["summary"]["mode"], "real-hardware")
            self.assertEqual(result["checklist"]["missing_count"], 0)
            self.assertEqual(result["summary"]["captured_fields"]["ubec_rail_voltage_v"], "5.12")
            self.assertEqual(result["summary"]["captured_fields"]["servo_sweep_visual_ok"], "yes")

            records = hlog.load_log(out_dir / "hils_log.jsonl")
            self.assertTrue(all(rec["source"] == "hardware" for rec in records))
            self.assertEqual(
                hlog.replay_commands(records),
                ["?", "i", "c", "s 0 0", "s 0 90", "s 0 180", "n", "p", "i"],
            )


class PlanValidationTest(unittest.TestCase):
    def test_rejects_invalid_plan_variants(self):
        base = sr.load_plan(SAMPLE_PLAN)
        bad_plans = []

        p = copy.deepcopy(base)
        p["schema"] = "wrong"
        bad_plans.append(("bad_schema", p))

        p = copy.deepcopy(base)
        p["schema_version"] = 2
        bad_plans.append(("bad_version", p))

        p = copy.deepcopy(base)
        p["stages"][0]["checks"] = ["unknown_check"]
        bad_plans.append(("unknown_preflight_check", p))

        p = copy.deepcopy(base)
        p["stages"][0], p["stages"][1] = p["stages"][1], p["stages"][0]
        bad_plans.append(("preflight_not_first", p))

        p = copy.deepcopy(base)
        serial_stage = next(s for s in p["stages"] if s["type"] == "serial_commands")
        serial_stage["steps"][0]["expected_pattern"] = "[unclosed"
        bad_plans.append(("bad_regex", p))

        p = copy.deepcopy(base)
        serial_stage = next(s for s in p["stages"] if s["type"] == "serial_commands")
        serial_stage["steps"][0]["command"] = "c\nn"
        bad_plans.append(("multiline_command", p))

        for label, bad in bad_plans:
            with self.subTest(case=label), self.assertRaises(sr.PlanError):
                sr.validate_plan(bad)

    def test_load_plan_rejects_duplicate_keys_and_nan(self):
        with tempfile.TemporaryDirectory() as tmp:
            dup = Path(tmp) / "dup.json"
            dup.write_text('{"schema": "session-plan", "schema": "session-plan"}\n', encoding="utf-8")
            with self.assertRaises(sr.PlanError):
                sr.load_plan(dup)

            nan_file = Path(tmp) / "nan.json"
            nan_file.write_text('{"schema": "session-plan", "serial": {"timeout_s": NaN}}\n', encoding="utf-8")
            with self.assertRaises(sr.PlanError):
                sr.load_plan(nan_file)


if __name__ == "__main__":
    unittest.main()
