#!/usr/bin/env python3
"""Synthetic and end-to-end tests for session_plans/servo_bench.json and tools/servo_bench_summary.py."""

from __future__ import annotations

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
import servo_bench_summary as sbs  # noqa: E402
import session_runner as sr  # noqa: E402

ROOT = TOOLS_DIR.parent
BENCH_PLAN = ROOT / "session_plans" / "servo_bench.json"
RUNNER = TOOLS_DIR / "session_runner.py"
SUMMARY_CLI = TOOLS_DIR / "servo_bench_summary.py"
REPLAY_CLI = TOOLS_DIR / "hils_log_replay.py"

FIRMWARE_VERBS = frozenset({"n", "c", "s", "g", "p", "u", "i", "?"})


def _write_hils(path: Path, entries: list[dict], *, source: str = "synthetic") -> Path:
    with open(path, "w", encoding="utf-8", newline="\n") as handle:
        writer = hlog.HilsLogWriter(handle, source=source)
        for entry in entries:
            writer.record(**entry)
    return path


def _run_summary_cli(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(SUMMARY_CLI), *args],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )


class BenchPlanValidationTest(unittest.TestCase):
    def test_plan_loads_and_uses_only_firmware_commands(self):
        plan = sr.load_plan(BENCH_PLAN)
        self.assertEqual(plan["name"], "servo_bench")
        self.assertEqual(plan["stages"][0]["type"], "preflight")
        self.assertEqual(
            set(plan["stages"][0]["checks"]), set(sr.MANDATORY_PREFLIGHT_CHECKS)
        )

        commands = [
            step["command"]
            for stage in plan["stages"]
            if stage["type"] == "serial_commands"
            for step in stage["steps"]
        ]
        self.assertTrue(commands)

        s_channels: set[int] = set()
        for cmd in commands:
            verb = "i" if cmd == "i" else cmd[0]
            self.assertIn(verb, FIRMWARE_VERBS, f"Non-firmware command: {cmd!r}")
            self.assertNotEqual(verb, "g", "Bench plan must not enable gait")
            if verb == "s":
                parsed = sbs._parse_servo_command(cmd, "set")
                self.assertIsNotNone(parsed, f"Invalid s command: {cmd!r}")
                s_channels.add(parsed[0])

        # Walks one connected servo channel through neutral, steps, and a hold.
        self.assertEqual(s_channels, {0})
        self.assertGreaterEqual(commands.count("n"), 2)
        self.assertGreaterEqual(sum(1 for c in commands if c.startswith("s ")), 3)

    def test_plan_capture_fields_and_no_simulated_dry_run_values(self):
        plan = sr.load_plan(BENCH_PLAN)
        required = {f["key"]: f["source"] for f in plan["required_fields"]}
        for key in (
            "observed_direction",
            "visible_lag_or_overshoot",
            "hold_drift",
            "neutral_offset_note",
            "leg_joint_label",
        ):
            self.assertIn(key, required)
            self.assertEqual(required[key], "operator_note")

        for stage in plan["stages"]:
            for cap in stage.get("captures", []):
                self.assertIn(cap["key"], required)
                self.assertIsNone(cap.get("dry_run_value"))

    def test_plan_respects_real_hardware_safety_gate(self):
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "refused"
            res = subprocess.run(
                [
                    sys.executable,
                    str(RUNNER),
                    str(BENCH_PLAN),
                    "--port",
                    "/dev/ttyUSB0",
                    "--output-dir",
                    str(out_dir),
                ],
                cwd=ROOT,
                capture_output=True,
                text=True,
            )
            self.assertEqual(res.returncode, 2)
            self.assertIn("REFUSED:", res.stderr)
            self.assertFalse(out_dir.exists())


class BenchDryRunAndSummaryE2ETest(unittest.TestCase):
    def test_dry_run_and_summary_end_to_end(self):
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "bench_run"
            run_res = subprocess.run(
                [
                    sys.executable,
                    str(RUNNER),
                    str(BENCH_PLAN),
                    "--dry-run",
                    "--output-dir",
                    str(out_dir),
                ],
                cwd=ROOT,
                capture_output=True,
                text=True,
            )
            self.assertEqual(run_res.returncode, 0, run_res.stdout + run_res.stderr)

            hils_path = out_dir / "hils_log.jsonl"
            replay_res = subprocess.run(
                [sys.executable, str(REPLAY_CLI), str(hils_path), "--check"],
                cwd=ROOT,
                capture_output=True,
                text=True,
            )
            self.assertEqual(replay_res.returncode, 0, replay_res.stderr)

            json_res = _run_summary_cli(str(hils_path), "--format", "json")
            self.assertEqual(json_res.returncode, 0, json_res.stderr)
            data = json.loads(json_res.stdout)

            self.assertEqual(data["schema"], "servo-bench-summary")
            self.assertEqual(data["schema_version"], 1)
            self.assertEqual(data["log_sources"], ["nano_serial_mock"])

            counts = data["counts"]
            self.assertEqual(counts["command_record_count"], 12)
            self.assertEqual(counts["non_command_record_count"], 1)
            self.assertEqual(counts["active_single_channels"], [0])
            self.assertEqual(counts["per_channel"]["0"]["single_channel_s"], 7)
            self.assertEqual(counts["per_channel"]["0"]["all_channel_neutral_n"], 2)
            self.assertEqual(counts["per_channel"]["0"]["total_servo_writes"], 9)
            self.assertEqual(
                counts["per_channel"]["0"]["angles_deg"],
                [56.5, 66.5, 76.5, 56.5, 46.5, 36.5, 56.5],
            )
            for ch in range(1, 8):
                self.assertEqual(counts["per_channel"][str(ch)]["single_channel_s"], 0)
                self.assertEqual(counts["per_channel"][str(ch)]["total_servo_writes"], 2)

            timing = data["timing_gaps"]
            self.assertEqual(timing["command_count"], 12)
            self.assertEqual(timing["gap_count"], 11)
            self.assertEqual(timing["total_command_span_ms"], 110.0)
            self.assertEqual(timing["min_ms"], 10.0)
            self.assertEqual(timing["max_ms"], 10.0)
            self.assertEqual(timing["mean_ms"], 10.0)
            self.assertEqual(timing["median_ms"], 10.0)

            captures = data["captures"]
            self.assertEqual(captures["source_kind"], "missing_data_json")
            self.assertEqual(
                set(captures["captured_keys"]),
                {"pca9685_boot_status", "pca9685_write_failures_after"},
            )
            self.assertEqual(
                set(captures["missing_keys"]),
                {
                    "leg_joint_label",
                    "neutral_offset_note",
                    "observed_direction",
                    "visible_lag_or_overshoot",
                    "hold_drift",
                },
            )

            text_res = _run_summary_cli(str(hils_path))
            self.assertEqual(text_res.returncode, 0, text_res.stderr)
            self.assertIn("ch 0: s=7, n=2, c=0, total_writes=9", text_res.stdout)
            self.assertIn("observed_direction (operator_note)", text_res.stdout)
            self.assertIn("visible_lag_or_overshoot (operator_note)", text_res.stdout)
            self.assertIn("hold_drift (operator_note)", text_res.stdout)
            # Dry-run artefacts must be labelled, not presented as bench data.
            self.assertIn("DRY-RUN LOG", text_res.stdout)
            self.assertIn("uniform at 10 ms", text_res.stdout)
            self.assertIn("'present' [simulated]", text_res.stdout)
            self.assertTrue(any("DRY-RUN LOG" in n for n in data["notes"]))

    def test_simulated_real_mode_with_partial_operator_captures(self):
        """Real-mode HILS logs omit servo_cmd/pca9685; summary must still work cleanly."""
        plan = sr.load_plan(BENCH_PLAN)
        responses = iter(
            [
                "yes",
                "FL hip, loaded on stand",
                "yes",
                "approx +2 deg clockwise at neutral",
                "yes",
                "+1 matches model",
                "slight lag on +20 step, no overshoot",
                "yes",
                "",  # leave hold_drift blank so it stays missing
            ]
        )

        def fake_opener(_port: str, _baud: int, _timeout: float) -> mock.MockNano:
            return mock.MockNano(imu_present=False, boot_banner=True, timeout=0)

        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "real_sim"
            res = sr.run_session(
                plan,
                output_dir=out_dir,
                dry_run=False,
                port="/dev/ttyFAKE0",
                i_understand_real_hardware=True,
                serial_opener=fake_opener,
                input_fn=lambda _prompt: next(responses),
                out=lambda _msg: None,
            )
            self.assertEqual(res["exit_code"], 0)
            summary = sbs.summarise_hils_log(out_dir / "hils_log.jsonl")
            self.assertEqual(summary["log_sources"], ["hardware"])
            self.assertEqual(summary["counts"]["per_channel"]["0"]["single_channel_s"], 7)
            self.assertEqual(summary["captures"]["source_kind"], "missing_data_json")
            self.assertEqual(summary["captures"]["missing_keys"], ["hold_drift"])
            captured_map = {
                item["key"]: item["value"]
                for item in summary["captures"]["captured_fields"]
            }
            self.assertEqual(captured_map["observed_direction"], "+1 matches model")
            # Hardware logs carry no dry-run notes.
            self.assertFalse(any("DRY-RUN" in n for n in summary["notes"]))
            self.assertEqual(
                captured_map["visible_lag_or_overshoot"],
                "slight lag on +20 step, no overshoot",
            )


class SyntheticSummaryUnitTest(unittest.TestCase):
    def test_mock_notes_reflect_injected_fault_and_observed_gaps(self):
        healthy = {"boot": "present", "write_failures": 0, "last_channel": -1}
        faulty = {"boot": "present", "write_failures": 8, "last_channel": 7}
        with tempfile.TemporaryDirectory() as tmp:
            log_path = _write_hils(
                Path(tmp) / "fault_mock.jsonl",
                [
                    {"timestamp_ms": 0, "command": "n", "reply": "neutral", "pca9685": healthy},
                    {"timestamp_ms": 60, "command": "s 0 56.5", "reply": "set", "pca9685": faulty},
                    {"timestamp_ms": 120, "command": "i", "pca9685": faulty,
                     "reply": "pca9685 boot=present write_failures=8 last_channel=7"},
                ],
                source=sbs.MOCK_SOURCE,
            )
            notes = "\n".join(sbs.summarise_hils_log(log_path)["notes"])
        self.assertIn("simulated", notes)
        self.assertIn("uniform at 60 ms", notes)
        self.assertIn("max write_failures=8", notes)
        self.assertIn("last_channel=7", notes)
        self.assertNotIn("10 ms", notes)
        self.assertNotIn("healthy", notes)
        self.assertNotIn("write_failures=0", notes)

    def test_unequal_gaps_with_interleaved_fault_marker_make_no_clock_claim(self):
        # Fixed 10 ms clock: the fault-marker record consumes a tick, so the
        # gaps between commands are 10 and 20 ms.
        with tempfile.TemporaryDirectory() as tmp:
            log_path = _write_hils(
                Path(tmp) / "interleaved.jsonl",
                [
                    {"timestamp_ms": 0, "command": "n", "reply": "neutral"},
                    {"timestamp_ms": 10, "command": "i", "reply": "ok"},
                    {"timestamp_ms": 20, "faults": [hlog.fault_marker("tick_delay", delay_ms=25)]},
                    {"timestamp_ms": 30, "command": "n", "reply": "neutral"},
                ],
                source=sbs.MOCK_SOURCE,
            )
            notes = "\n".join(sbs.summarise_hils_log(log_path)["notes"])
        self.assertIn("vary from 10 to 20 ms", notes)
        self.assertNotIn("not a uniform", notes)
        self.assertNotIn("clock is not", notes)

    def test_multichannel_counts_invalid_s_faults_and_timing_gaps(self):
        with tempfile.TemporaryDirectory() as tmp:
            log_path = _write_hils(
                Path(tmp) / "synthetic.jsonl",
                [
                    {"timestamp_ms": 0, "command": None, "reply": mock.HELP},
                    {"timestamp_ms": 100, "command": "?", "reply": mock.HELP},
                    {
                        "timestamp_ms": 120,
                        "command": "i",
                        "reply": "pca9685 boot=present write_failures=0 last_channel=-1",
                    },
                    {"timestamp_ms": 145, "command": "n", "reply": "neutral"},
                    {"timestamp_ms": 200, "command": "s 0 56.5", "reply": "set"},
                    {"timestamp_ms": 450, "command": "s 0 66.5", "reply": "set"},
                    {"timestamp_ms": 700, "command": "s 3 120", "reply": "set"},
                    {"timestamp_ms": 710, "command": "s 9 90", "reply": mock.SERVO_USAGE},
                    {"timestamp_ms": 720, "command": "s 0 nan", "reply": mock.SERVO_USAGE},
                    {"timestamp_ms": 750, "command": "c", "reply": "center"},
                    {
                        "timestamp_ms": 760,
                        "command": None,
                        "faults": [hlog.fault_marker("tick_delay", delay_ms=25)],
                    },
                    {"timestamp_ms": 31250, "command": "n", "reply": "neutral"},
                    {
                        "timestamp_ms": 31300,
                        "command": "i",
                        "reply": "pca9685 boot=present write_failures=1 last_channel=0",
                    },
                ],
            )
            summary = sbs.summarise_hils_log(log_path)

            counts = summary["counts"]
            self.assertEqual(counts["record_count"], 13)
            self.assertEqual(counts["command_record_count"], 11)
            self.assertEqual(counts["non_command_record_count"], 2)
            self.assertEqual(counts["fault_marker_count"], 1)
            self.assertEqual(counts["invalid_s_commands"], 2)
            self.assertEqual(counts["active_single_channels"], [0, 3])

            ch0 = counts["per_channel"]["0"]
            self.assertEqual(ch0["single_channel_s"], 2)
            self.assertEqual(ch0["all_channel_neutral_n"], 2)
            self.assertEqual(ch0["all_channel_center_c"], 1)
            self.assertEqual(ch0["total_servo_writes"], 5)
            self.assertEqual(ch0["angles_deg"], [56.5, 66.5])

            ch3 = counts["per_channel"]["3"]
            self.assertEqual(ch3["single_channel_s"], 1)
            self.assertEqual(ch3["total_servo_writes"], 4)
            self.assertEqual(ch3["angles_deg"], [120.0])

            ch7 = counts["per_channel"]["7"]
            self.assertEqual(ch7["single_channel_s"], 0)
            self.assertEqual(ch7["total_servo_writes"], 3)

            # Command timestamps: 100, 120, 145, 200, 450, 700, 710, 720, 750, 31250, 31300
            # Gaps: 20, 25, 55, 250, 250, 10, 10, 30, 30500, 50 -> sum = 31200
            timing = summary["timing_gaps"]
            self.assertEqual(timing["command_count"], 11)
            self.assertEqual(timing["gap_count"], 10)
            self.assertEqual(timing["total_command_span_ms"], 31200.0)
            self.assertEqual(timing["min_ms"], 10.0)
            self.assertEqual(timing["max_ms"], 30500.0)
            self.assertAlmostEqual(timing["mean_ms"], 3120.0)
            self.assertEqual(timing["median_ms"], 40.0)
            self.assertEqual(timing["max_gap"]["from_command"], "c")
            self.assertEqual(timing["max_gap"]["to_command"], "n")
            self.assertEqual(timing["max_gap"]["gap_ms"], 30500.0)

            # Without sibling missing_data.json, falls back to bench plan + HILS replies.
            captures = summary["captures"]
            self.assertEqual(captures["source_kind"], "plan_hils_only")
            captured_map = {c["key"]: c["value"] for c in captures["captured_fields"]}
            self.assertEqual(captured_map["pca9685_boot_status"], "present")
            self.assertEqual(captured_map["pca9685_write_failures_after"], "1")
            self.assertEqual(
                set(captures["missing_keys"]),
                {
                    "leg_joint_label",
                    "neutral_offset_note",
                    "observed_direction",
                    "visible_lag_or_overshoot",
                    "hold_drift",
                },
            )

    def test_partial_log_flags_missing_post_hold_serial_capture(self):
        with tempfile.TemporaryDirectory() as tmp:
            log_path = _write_hils(
                Path(tmp) / "partial.jsonl",
                [
                    {"timestamp_ms": 0, "command": None, "reply": mock.HELP},
                    {
                        "timestamp_ms": 10,
                        "command": "i",
                        "reply": "pca9685 boot=absent write_failures=8 last_channel=7",
                    },
                    {"timestamp_ms": 20, "command": "n", "reply": "neutral"},
                ],
            )
            summary = sbs.summarise_hils_log(log_path, plan_path=BENCH_PLAN)
            captures = summary["captures"]
            self.assertEqual(captures["captured_keys"], ["pca9685_boot_status"])
            self.assertIn("pca9685_write_failures_after", captures["missing_keys"])
            self.assertIn("hold_drift", captures["missing_keys"])

    def test_zero_and_single_command_logs(self):
        with tempfile.TemporaryDirectory() as tmp:
            boot_only = _write_hils(
                Path(tmp) / "boot_only.jsonl",
                [{"timestamp_ms": 0, "command": None, "reply": mock.HELP}],
            )
            s0 = sbs.summarise_hils_log(boot_only)
            self.assertEqual(s0["timing_gaps"]["command_count"], 0)
            self.assertEqual(s0["timing_gaps"]["gap_count"], 0)
            self.assertIsNone(s0["timing_gaps"]["min_ms"])
            self.assertIn("fewer than 2 commands", sbs.format_text(s0))

            one_cmd = _write_hils(
                Path(tmp) / "one_cmd.jsonl",
                [
                    {"timestamp_ms": 0, "command": None, "reply": mock.HELP},
                    {"timestamp_ms": 50, "command": "n", "reply": "neutral"},
                ],
            )
            s1 = sbs.summarise_hils_log(one_cmd)
            self.assertEqual(s1["timing_gaps"]["command_count"], 1)
            self.assertEqual(s1["timing_gaps"]["gap_count"], 0)
            self.assertEqual(s1["timing_gaps"]["total_command_span_ms"], 0.0)
            self.assertIsNone(s1["timing_gaps"]["max_gap"])

    def test_cli_errors_and_mutually_exclusive_flags(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            bad_log = tmp_path / "bad.jsonl"
            bad_log.write_text("not-json\n", encoding="utf-8")
            res = _run_summary_cli(str(bad_log))
            self.assertEqual(res.returncode, 1)
            self.assertIn("ERROR:", res.stderr)

            good_log = _write_hils(
                tmp_path / "good.jsonl",
                [{"timestamp_ms": 0, "command": "n", "reply": "neutral"}],
            )
            bad_missing = tmp_path / "bad_missing.json"
            bad_missing.write_text('{"items": "not-a-list"}\n', encoding="utf-8")
            res_bad_missing = _run_summary_cli(
                str(good_log), "--missing-data", str(bad_missing)
            )
            self.assertEqual(res_bad_missing.returncode, 1)
            self.assertIn("ERROR:", res_bad_missing.stderr)

            res_both = _run_summary_cli(
                str(good_log),
                "--missing-data",
                str(bad_missing),
                "--plan",
                str(BENCH_PLAN),
            )
            self.assertEqual(res_both.returncode, 2)
            self.assertIn("ERROR:", res_both.stderr)


if __name__ == "__main__":
    unittest.main()
