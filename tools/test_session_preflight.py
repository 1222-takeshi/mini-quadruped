#!/usr/bin/env python3
"""Synthetic tests for tools/session_preflight.py."""

from __future__ import annotations

import copy
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import session_preflight as sp  # noqa: E402

ROOT = TOOLS_DIR.parent
SCRIPT = TOOLS_DIR / "session_preflight.py"
EXPECTED_CHECKS = (
    "profile",
    "session_plans",
    "firmware_size_record",
    "dynamics_inputs",
    "hils_log",
)


def _run_cli(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(SCRIPT), *args],
        cwd=ROOT,
        capture_output=True,
        text=True,
        timeout=30,
    )


def _parse_text_report(stdout: str) -> dict[str, tuple[str, str]]:
    parsed: dict[str, tuple[str, str]] = {}
    for line in stdout.splitlines():
        if line.startswith("Summary:"):
            continue
        status, rest = line.split(None, 1)
        name, reason = rest.split(": ", 1)
        parsed[name] = (status, reason)
    return parsed


def _copy_firmware_and_bringup(tmp: Path) -> tuple[Path, Path, Path]:
    fw_dir = tmp / "quadruped_nano"
    fw_dir.mkdir(parents=True, exist_ok=True)
    fw_path = fw_dir / "quadruped_nano.ino"
    bringup_path = tmp / "BRINGUP.md"
    shutil.copyfile(sp.DEFAULT_FIRMWARE_PATH, fw_path)
    shutil.copyfile(sp.DEFAULT_BRINGUP_DOC_PATH, bringup_path)
    return fw_dir, fw_path, bringup_path


class RepoPreflightTest(unittest.TestCase):
    def test_repo_defaults_pass_and_do_not_modify_artefacts(self) -> None:
        tracked_targets = (
            sp.pl.DEFAULT_PROFILE_PATH,
            sp.DEFAULT_FIRMWARE_PATH,
            sp.DEFAULT_BRINGUP_DOC_PATH,
            sp.cdi.PARAMS,
            sp.make_urdf.URDF_PATH,
            *sorted(sp.DEFAULT_SESSION_PLANS_DIR.glob("*.json")),
            *sorted(sp.DEFAULT_HILS_LOGS_DIR.glob("*.jsonl")),
        )
        before = {
            path: (path.read_bytes(), path.stat().st_mtime_ns)
            for path in tracked_targets
        }

        res = _run_cli()
        self.assertEqual(res.returncode, 0, res.stderr + "\n" + res.stdout)
        self.assertEqual(res.stderr, "")

        lines = res.stdout.splitlines()
        self.assertEqual(len(lines), len(EXPECTED_CHECKS) + 1)
        report = _parse_text_report(res.stdout)
        self.assertEqual(tuple(report.keys()), EXPECTED_CHECKS)
        for name, (status, reason) in report.items():
            with self.subTest(check=name):
                self.assertEqual(status, "ok")
                self.assertTrue(reason)
                self.assertNotIn("\n", reason)
        self.assertIn("Summary: ok (5/5 checks passed)", lines[-1])

        for path, (old_bytes, old_mtime_ns) in before.items():
            self.assertEqual(path.read_bytes(), old_bytes, f"modified: {path}")
            self.assertEqual(path.stat().st_mtime_ns, old_mtime_ns, f"touched: {path}")

    def test_json_output_matches_checks(self) -> None:
        res = _run_cli("--json")
        self.assertEqual(res.returncode, 0, res.stderr)
        payload = json.loads(res.stdout)
        self.assertEqual(payload["status"], "ok")
        self.assertTrue(payload["ok"])
        self.assertEqual(
            [row["check"] for row in payload["checks"]],
            list(EXPECTED_CHECKS),
        )
        self.assertTrue(all(row["status"] == "ok" and row["ok"] for row in payload["checks"]))


class FirmwareSizeRecordFreshnessTest(unittest.TestCase):
    def test_stale_size_record_detected_with_temporary_files(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            tmp = Path(tmp_str)
            fw_dir, fw_path, bringup_path = _copy_firmware_and_bringup(tmp)

            # Set size record older than firmware source by 120 seconds.
            base_t = 1_750_000_000.0
            os.utime(bringup_path, (base_t - 120.0, base_t - 120.0))
            os.utime(fw_path, (base_t, base_t))

            res = _run_cli(
                "--firmware",
                str(fw_path),
                "--firmware-dir",
                str(fw_dir),
                "--bringup-doc",
                str(bringup_path),
            )
            self.assertEqual(res.returncode, 1, res.stdout + "\n" + res.stderr)
            report = _parse_text_report(res.stdout)
            self.assertEqual(report["profile"][0], "ok")
            self.assertEqual(report["session_plans"][0], "ok")
            self.assertEqual(report["dynamics_inputs"][0], "ok")
            self.assertEqual(report["hils_log"][0], "ok")
            self.assertEqual(report["firmware_size_record"][0], "problem")
            self.assertIn("older than newest firmware source", report["firmware_size_record"][1])
            self.assertIn("quadruped_nano.ino", report["firmware_size_record"][1])

    def test_stale_against_additional_newer_firmware_header_file(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            tmp = Path(tmp_str)
            fw_dir, fw_path, bringup_path = _copy_firmware_and_bringup(tmp)
            helper_h = fw_dir / "helper.h"
            helper_h.write_text("// synthetic helper header\n", encoding="utf-8")

            base_t = 1_750_000_000.0
            os.utime(fw_path, (base_t - 60.0, base_t - 60.0))
            os.utime(bringup_path, (base_t - 10.0, base_t - 10.0))
            os.utime(helper_h, (base_t, base_t))

            result = sp.check_firmware_size_record(
                sp.PreflightConfig(
                    firmware=fw_path,
                    firmware_dir=fw_dir,
                    bringup_doc=bringup_path,
                )
            )
            self.assertFalse(result.ok)
            self.assertEqual(result.status, "problem")
            self.assertIn("helper.h", result.reason)
            self.assertIn("older", result.reason)

    def test_fresh_size_record_passes_with_temporary_files(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            tmp = Path(tmp_str)
            fw_dir, fw_path, bringup_path = _copy_firmware_and_bringup(tmp)

            base_t = 1_750_000_000.0
            os.utime(fw_path, (base_t - 30.0, base_t - 30.0))
            os.utime(bringup_path, (base_t, base_t))

            result = sp.check_firmware_size_record(
                sp.PreflightConfig(
                    firmware=fw_path,
                    firmware_dir=fw_dir,
                    bringup_doc=bringup_path,
                )
            )
            self.assertTrue(result.ok, result.reason)
            self.assertIn("newer than quadruped_nano.ino", result.reason)

    def test_equal_mtimes_reports_ok_and_states_cannot_tell_order(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            tmp = Path(tmp_str)
            fw_dir, fw_path, bringup_path = _copy_firmware_and_bringup(tmp)

            same_t = 1_750_000_000.0
            os.utime(fw_path, (same_t, same_t))
            os.utime(bringup_path, (same_t, same_t))

            result = sp.check_firmware_size_record(
                sp.PreflightConfig(
                    firmware=fw_path,
                    firmware_dir=fw_dir,
                    bringup_doc=bringup_path,
                )
            )
            self.assertTrue(result.ok, result.reason)
            self.assertIn("mtimes are equal", result.reason)
            self.assertIn("cannot tell", result.reason)

    def test_missing_or_mismatched_size_record_reports_problem(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            tmp = Path(tmp_str)
            fw_dir, fw_path, bringup_path = _copy_firmware_and_bringup(tmp)
            bringup_path.write_text("# Bringup\n\nNo size record here.\n", encoding="utf-8")

            base_t = 1_750_000_000.0
            os.utime(fw_path, (base_t - 30.0, base_t - 30.0))
            os.utime(bringup_path, (base_t, base_t))

            result = sp.check_firmware_size_record(
                sp.PreflightConfig(
                    firmware=fw_path,
                    firmware_dir=fw_dir,
                    bringup_doc=bringup_path,
                )
            )
            self.assertFalse(result.ok)
            self.assertEqual(result.status, "problem")
            self.assertIn("Nano compile size", result.reason)

    def test_git_repo_checkout_order_vs_stale_commit_and_dirty_edit(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            repo = Path(tmp_str)
            fw_dir, fw_path, bringup_path = _copy_firmware_and_bringup(repo)

            def git(*args: str, env: dict[str, str] | None = None) -> None:
                proc = subprocess.run(
                    ["git", "-C", str(repo), *args],
                    capture_output=True,
                    text=True,
                    env=env,
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)

            base_env = {
                **os.environ,
                "GIT_AUTHOR_NAME": "Test",
                "GIT_AUTHOR_EMAIL": "test@example.com",
                "GIT_COMMITTER_NAME": "Test",
                "GIT_COMMITTER_EMAIL": "test@example.com",
            }
            git("init")
            git("add", ".")
            git(
                "commit",
                "-m",
                "Initial commit",
                env={
                    **base_env,
                    "GIT_AUTHOR_DATE": "2026-12-17T06:00:00Z",
                    "GIT_COMMITTER_DATE": "2026-12-17T06:00:00Z",
                },
            )

            # Simulate git checkout order where BRINGUP.md has a slightly older mtime.
            t0 = 1_750_000_000.0
            os.utime(bringup_path, (t0, t0))
            os.utime(fw_path, (t0 + 0.15, t0 + 0.15))

            cfg = sp.PreflightConfig(
                firmware=fw_path,
                firmware_dir=fw_dir,
                bringup_doc=bringup_path,
            )
            clean_res = sp.check_firmware_size_record(cfg)
            self.assertTrue(clean_res.ok, clean_res.reason)
            self.assertIn("git checkout", clean_res.reason)

            # Uncommitted edit to firmware makes mtime authoritative -> problem.
            fw_path.write_text(
                fw_path.read_text(encoding="utf-8") + "\n// local edit\n",
                encoding="utf-8",
            )
            os.utime(fw_path, (t0 + 10.0, t0 + 10.0))
            dirty_res = sp.check_firmware_size_record(cfg)
            self.assertFalse(dirty_res.ok)
            self.assertIn("older than newest firmware source", dirty_res.reason)

            # Committing the firmware edit without updating BRINGUP.md -> problem.
            git("add", str(fw_path.relative_to(repo)))
            git(
                "commit",
                "-m",
                "Edit firmware without updating size record",
                env={
                    **base_env,
                    "GIT_AUTHOR_DATE": "2026-12-20T06:00:00Z",
                    "GIT_COMMITTER_DATE": "2026-12-20T06:00:00Z",
                },
            )
            os.utime(bringup_path, (t0, t0))
            os.utime(fw_path, (t0 + 0.15, t0 + 0.15))
            stale_commit_res = sp.check_firmware_size_record(cfg)
            self.assertFalse(stale_commit_res.ok)
            self.assertIn("2026-12-17", stale_commit_res.reason)
            self.assertIn("2026-12-20", stale_commit_res.reason)

            # Shallow clone cannot tell commit order when mtimes reflect checkout.
            shallow_dir = Path(tmp_str) / "shallow"
            proc = subprocess.run(
                ["git", "clone", "--depth=1", f"file://{repo}", str(shallow_dir)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            sh_fw_dir = shallow_dir / "quadruped_nano"
            sh_fw = sh_fw_dir / "quadruped_nano.ino"
            sh_bringup = shallow_dir / "BRINGUP.md"
            os.utime(sh_bringup, (t0, t0))
            os.utime(sh_fw, (t0 + 0.15, t0 + 0.15))
            shallow_res = sp.check_firmware_size_record(
                sp.PreflightConfig(
                    firmware=sh_fw,
                    firmware_dir=sh_fw_dir,
                    bringup_doc=sh_bringup,
                )
            )
            self.assertTrue(shallow_res.ok, shallow_res.reason)
            self.assertIn("cannot tell", shallow_res.reason)
            self.assertIn("shallow", shallow_res.reason)

    def test_unusable_mtime_reports_cannot_tell_problem(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            tmp = Path(tmp_str)
            fw_dir, fw_path, bringup_path = _copy_firmware_and_bringup(tmp)
            os.utime(bringup_path, (0, 0))
            os.utime(fw_path, (1_750_000_000.0, 1_750_000_000.0))

            result = sp.check_firmware_size_record(
                sp.PreflightConfig(
                    firmware=fw_path,
                    firmware_dir=fw_dir,
                    bringup_doc=bringup_path,
                )
            )
            self.assertFalse(result.ok)
            self.assertEqual(result.status, "problem")
            self.assertIn("cannot tell", result.reason)


class IndividualCheckFailureTest(unittest.TestCase):
    def test_invalid_profile_reports_problem_and_exits_nonzero(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            bad_profile = Path(tmp_str) / "bad_profile.json"
            profile = json.loads(sp.pl.DEFAULT_PROFILE_PATH.read_text(encoding="utf-8"))
            profile["geometry"]["defaults"]["hip_x"]["value"] = 999.0
            bad_profile.write_text(json.dumps(profile), encoding="utf-8")

            res = _run_cli("--profile", str(bad_profile))
            self.assertEqual(res.returncode, 1)
            report = _parse_text_report(res.stdout)
            self.assertEqual(report["profile"][0], "problem")
            self.assertEqual(report["session_plans"][0], "ok")
            self.assertEqual(report["firmware_size_record"][0], "ok")
            self.assertEqual(report["dynamics_inputs"][0], "ok")
            self.assertEqual(report["hils_log"][0], "ok")

    def test_invalid_session_plan_reports_problem_and_exits_nonzero(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            plans_dir = Path(tmp_str) / "session_plans"
            plans_dir.mkdir()
            # Copy one valid plan and add one invalid plan.
            sample = sp.DEFAULT_SESSION_PLANS_DIR / "sample_session1.json"
            shutil.copyfile(sample, plans_dir / "valid.json")
            bad = json.loads(sample.read_text(encoding="utf-8"))
            bad["schema_version"] = 99
            (plans_dir / "broken.json").write_text(json.dumps(bad), encoding="utf-8")

            res = _run_cli("--session-plans-dir", str(plans_dir))
            self.assertEqual(res.returncode, 1)
            report = _parse_text_report(res.stdout)
            self.assertEqual(report["session_plans"][0], "problem")
            self.assertIn("broken.json", report["session_plans"][1])

    def test_empty_session_plans_dir_reports_problem(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            empty_dir = Path(tmp_str) / "empty_plans"
            empty_dir.mkdir()
            result = sp.check_session_plans(
                sp.PreflightConfig(session_plans_dir=empty_dir)
            )
            self.assertFalse(result.ok)
            self.assertIn("no session plan", result.reason)

    def test_invalid_dynamics_inputs_reports_problem_and_exits_nonzero(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            bad_params = Path(tmp_str) / "bad_dynamics_params.json"
            params = json.loads(sp.cdi.PARAMS.read_text(encoding="utf-8"))
            params = copy.deepcopy(params)
            params["schema_version"] = 999
            bad_params.write_text(json.dumps(params), encoding="utf-8")

            res = _run_cli("--dynamics-params", str(bad_params))
            self.assertEqual(res.returncode, 1)
            report = _parse_text_report(res.stdout)
            self.assertEqual(report["dynamics_inputs"][0], "problem")
            self.assertEqual(report["profile"][0], "ok")
            self.assertEqual(report["hils_log"][0], "ok")

    def test_corrupt_hils_log_reports_problem_and_exits_nonzero(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            logs_dir = Path(tmp_str) / "logs"
            logs_dir.mkdir()
            shutil.copyfile(
                sp.DEFAULT_HILS_LOGS_DIR / "sample_basic.jsonl",
                logs_dir / "sample_basic.jsonl",
            )
            # Write a broken log with a non-contiguous seq.
            (logs_dir / "corrupt.jsonl").write_text(
                '{"schema":"hils-log","schema_version":1,"seq":2,'
                '"timestamp_ms":0,"source":"synthetic","command":"n"}\n',
                encoding="utf-8",
            )

            res = _run_cli("--hils-logs-dir", str(logs_dir))
            self.assertEqual(res.returncode, 1)
            report = _parse_text_report(res.stdout)
            self.assertEqual(report["hils_log"][0], "problem")
            self.assertIn("corrupt.jsonl", report["hils_log"][1])

    def test_all_checks_run_even_when_multiple_fail(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            tmp = Path(tmp_str)
            missing_dir = tmp / "does_not_exist"
            res = _run_cli(
                "--profile",
                str(tmp / "missing_profile.json"),
                "--session-plans-dir",
                str(missing_dir),
                "--dynamics-params",
                str(tmp / "missing_dynamics.json"),
                "--hils-logs-dir",
                str(missing_dir),
            )
            self.assertEqual(res.returncode, 1)
            report = _parse_text_report(res.stdout)
            self.assertEqual(tuple(report.keys()), EXPECTED_CHECKS)
            self.assertEqual(report["profile"][0], "problem")
            self.assertEqual(report["session_plans"][0], "problem")
            self.assertEqual(report["firmware_size_record"][0], "ok")
            self.assertEqual(report["dynamics_inputs"][0], "problem")
            self.assertEqual(report["hils_log"][0], "problem")
            self.assertIn("4 problems", res.stdout)


if __name__ == "__main__":
    unittest.main()
