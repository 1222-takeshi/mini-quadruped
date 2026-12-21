#!/usr/bin/env python3
"""Tests for the versioned HILS JSONL log contract and deterministic replay."""
import copy
import io
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hils_log as hlog  # noqa: E402
import nano_serial_mock as mock  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
REPLAY = ROOT / "tools" / "hils_log_replay.py"
SAMPLES = ROOT / "simulation" / "logs"


def base_record(**overrides):
    record = {
        "schema": "hils-log",
        "schema_version": 1,
        "seq": 0,
        "timestamp_ms": 0,
        "source": "test",
        "command": "n",
    }
    record.update(overrides)
    return record


def jsonl(*records):
    return "".join(json.dumps(record, separators=(",", ":")) + "\n" for record in records)


class SchemaTest(unittest.TestCase):
    def test_samples_validate_and_cover_contract_fields(self):
        basic = hlog.load_log(SAMPLES / "sample_basic.jsonl")
        faults = hlog.load_log(SAMPLES / "sample_faults.jsonl")
        self.assertEqual(hlog.replay_commands(basic),
                         ["?", "n", "s 0 90", "c", "u 20 0.6 0", "g", "g", "i"])
        self.assertEqual(hlog.replay_commands(faults), ["n", "i", "p", "c"])
        for records in (basic, faults):
            for record in records:
                for field in ("schema", "schema_version", "seq", "timestamp_ms", "source"):
                    self.assertIn(field, record)
        self.assertTrue(any("reply" in row for row in basic))
        self.assertTrue(any("servo_cmd" in row for row in basic))
        self.assertTrue(any("pca9685" in row for row in basic))
        self.assertTrue(any(row.get("command") is None for row in faults))
        markers = {fault["type"] for row in faults for fault in row.get("faults", [])}
        self.assertEqual(markers, {"i2c_failure", "tick_delay", "sensor_loss"})

    def test_replay_is_independent_of_timestamps_and_fault_markers(self):
        records = hlog.load_log(SAMPLES / "sample_faults.jsonl")
        changed = copy.deepcopy(records)
        for index, record in enumerate(changed):
            record["timestamp_ms"] += 1000 * index
            record["faults"] = [{"type": "sensor_loss", "sensor": "imu"}]
        first, second = io.StringIO(), io.StringIO()
        self.assertEqual(hlog.replay_to_stream(records, first), 4)
        self.assertEqual(hlog.replay_to_stream(changed, second), 4)
        self.assertEqual(first.getvalue(), second.getvalue())
        self.assertEqual(first.getvalue(), "n\ni\np\nc\n")

    def test_valid_fault_marker_variants(self):
        markers = [
            hlog.fault_marker("i2c_failure"),
            hlog.fault_marker("i2c_failure", channel=0),
            hlog.fault_marker("tick_delay"),
            hlog.fault_marker("tick_delay", delay_ms=12.5),
            hlog.fault_marker("sensor_loss"),
            hlog.fault_marker("sensor_loss", sensor="imu"),
        ]
        for marker in markers:
            record = base_record(faults=[marker])
            hlog.validate_record(record)
        bad_markers = (
            ("bad", {}),
            ("i2c_failure", {"channel": 8}),
            ("i2c_failure", {"channel": True}),
            ("tick_delay", {"delay_ms": 0}),
            ("tick_delay", {"delay_ms": -1}),
            ("sensor_loss", {"sensor": ""}),
            ("sensor_loss", {"sensor": "a\nb"}),
            ("sensor_loss", {"extra": 1}),
        )
        for marker_type, params in bad_markers:
            with self.subTest(type=marker_type, params=params), self.assertRaises(hlog.LogError):
                hlog.fault_marker(marker_type, **params)

    def test_record_validation_rejects_bad_contract(self):
        bad = [
            base_record(extra=1),
            base_record(schema="other"),
            base_record(schema_version=2),
            base_record(schema_version=True),
            base_record(seq=-1),
            base_record(seq=True),
            base_record(seq=1.0),
            base_record(timestamp_ms=-1),
            base_record(timestamp_ms="1"),
            base_record(timestamp_ms=True),
            base_record(source=""),
            base_record(source="a\nb"),
            base_record(command=""),
            base_record(command="a\nb"),
            base_record(command=3),
            base_record(reply=3),
            base_record(servo_cmd=[0] * 7),
            base_record(servo_cmd=[0] * 7 + [181]),
            base_record(servo_cmd=[0] * 7 + [True]),
            base_record(servo_cmd=[0] * 7 + ["90"]),
            base_record(pca9685={"boot": "present", "write_failures": 0}),
            base_record(pca9685={"boot": "maybe", "write_failures": 0, "last_channel": -1}),
            base_record(pca9685={"boot": "present", "write_failures": -1, "last_channel": -1}),
            base_record(pca9685={"boot": "present", "write_failures": 65536, "last_channel": 0}),
            base_record(pca9685={"boot": "present", "write_failures": 0, "last_channel": 0}),
            base_record(pca9685={"boot": "present", "write_failures": 1, "last_channel": -1}),
            base_record(pca9685={"boot": "present", "write_failures": 1, "last_channel": 8}),
            base_record(faults={}),
            base_record(faults=[{"type": "other"}]),
            base_record(faults=["i2c_failure"]),
            base_record(faults=[{"type": "tick_delay", "delay_ms": 0}]),
            base_record(faults=[{"type": "i2c_failure", "channel": 8}]),
            base_record(faults=[{"type": "sensor_loss", "sensor": ""}]),
        ]
        for record in bad:
            with self.subTest(record=record), self.assertRaises(hlog.LogError):
                hlog.validate_record(record)
        for missing in hlog._REQUIRED:
            record = base_record()
            del record[missing]
            with self.subTest(missing=missing), self.assertRaises(hlog.LogError):
                hlog.validate_record(record)
        for value in (None, [], "text"):
            with self.subTest(value=value), self.assertRaises(hlog.LogError):
                hlog.validate_record(value)

    def test_log_validation_checks_sequence_and_time(self):
        valid = [base_record(seq=0, timestamp_ms=0),
                 base_record(seq=1, timestamp_ms=0),
                 base_record(seq=2, timestamp_ms=5.5)]
        self.assertEqual(hlog.validate_log(valid), valid)
        for records in (
            [],
            [base_record(seq=1)],
            [base_record(seq=0), base_record(seq=2)],
            [base_record(seq=0, timestamp_ms=5), base_record(seq=1, timestamp_ms=4)],
        ):
            with self.subTest(records=records), self.assertRaises(hlog.LogError):
                hlog.validate_log(records)

    def test_parse_jsonl_rejects_malformed_text_and_duplicate_keys(self):
        good = jsonl(base_record())
        self.assertEqual(hlog.parse_jsonl(good), [base_record()])
        self.assertEqual(hlog.parse_jsonl("\ufeff" + good), [base_record()])
        bad = [
            "",
            "\n",
            good + "\n",
            "{}\n",
            "not json\n",
            "[]\n",
            '{"schema":"hils-log","schema":"hils-log",'
            '"schema_version":1,"seq":0,"timestamp_ms":0,"source":"test"}\n',
            '{"schema":"hils-log","schema_version":1,"seq":0,'
            '"timestamp_ms":NaN,"source":"test"}\n',
            jsonl(base_record(seq=1)),
            jsonl(base_record(seq=0), base_record(seq=2)),
            jsonl(base_record(seq=0, timestamp_ms=2),
                  base_record(seq=1, timestamp_ms=1)),
        ]
        for text in bad:
            with self.subTest(text=text), self.assertRaises(hlog.LogError):
                hlog.parse_jsonl(text)
        with self.assertRaisesRegex(hlog.LogError, "duplicate JSON key 'seq'"):
            hlog.parse_jsonl('{"schema":"hils-log","schema_version":1,'
                             '"seq":0,"seq":1,"timestamp_ms":0,"source":"test"}\n')

    def test_writer_emits_canonical_records_and_checks_order(self):
        stream = io.StringIO()
        times = iter([0, 25])
        writer = hlog.HilsLogWriter(stream, source="unit", clock=lambda: next(times))
        servo = [90.0] * 8
        writer.record(command="c", reply="center", servo_cmd=servo,
                      pca9685={"boot": "present", "write_failures": 0,
                               "last_channel": -1})
        servo[0] = 0.0  # writer takes a snapshot copy
        writer.record(timestamp_ms=20, command="x")
        writer.record(faults=[{"type": "tick_delay", "delay_ms": 25}])
        records = hlog.parse_jsonl(stream.getvalue())
        self.assertEqual([row["seq"] for row in records], [0, 1, 2])
        self.assertEqual([row["timestamp_ms"] for row in records], [0, 20, 25])
        self.assertEqual(records[0]["source"], "unit")
        self.assertEqual(records[0]["servo_cmd"], [90.0] * 8)
        self.assertEqual(records[0]["reply"], "center")
        self.assertIsNone(records[2]["command"])
        self.assertEqual(records[2]["faults"], [{"type": "tick_delay", "delay_ms": 25}])

        before = stream.getvalue()
        writer.clock = lambda: 0
        with self.assertRaises(hlog.LogError):
            writer.record(command="n")
        self.assertEqual(stream.getvalue(), before)
        self.assertEqual(writer.seq, 3)
        with self.assertRaises(hlog.LogError):
            writer.record(command="")
        self.assertEqual(stream.getvalue(), before)


class MockIntegrationTest(unittest.TestCase):
    def test_mock_logs_commands_and_replies_without_changing_serial_bytes(self):
        commands = [b"?\n", b"c\n", b"s 3 45\n", b"n\n", b"p\n", b"g\n",
                    b"u 20 0.6 0\n", b"g\n", b"i\n", b"s 9 90\n", b"x\n"]
        sent = [command.decode().rstrip("\n") for command in commands]

        baseline = mock.MockNano(timeout=0)
        baseline_replies = [baseline.readline()]
        for command in commands:
            baseline.write(command)
            baseline_replies.append(baseline.readline())

        stream = io.StringIO()
        ticks = iter(range(0, 10000, 10))
        logged = mock.MockNano(timeout=0, hils_log=stream, clock=lambda: next(ticks))
        logged_replies = [logged.readline()]
        for command in commands:
            logged.write(command)
            logged_replies.append(logged.readline())
        self.assertEqual(logged_replies, baseline_replies)
        self.assertEqual(logged.servo, baseline.servo)
        self.assertEqual(logged.gait, baseline.gait)

        records = hlog.parse_jsonl(stream.getvalue())
        self.assertEqual(hlog.replay_commands(records), sent)
        self.assertEqual(records[0]["command"], None)
        self.assertEqual(records[0]["source"], "nano_serial_mock")
        self.assertEqual(records[0]["reply"], mock.HELP)
        set_row = next(row for row in records if row["command"] == "s 3 45")
        self.assertEqual(set_row["reply"], "set")
        self.assertEqual(set_row["servo_cmd"][3], 45.0)
        self.assertEqual(set_row["pca9685"]["boot"], "present")
        unknown = records[-1]
        self.assertEqual(unknown["command"], "x")
        self.assertNotIn("reply", unknown)

    def test_mock_logs_pca_fault_snapshot_and_markers(self):
        fault = mock.PcaFaultPrototype(pca_present=False, pca_write_ok=False,
                                       counter_max=20)
        stream = io.StringIO()
        nano = mock.MockNano(timeout=0, boot_banner=False, pca_fault=fault,
                             hils_log=stream, clock=lambda: 7)
        nano.write(b"i\n")
        self.assertEqual(nano.readline(),
                         b"pca9685 boot=absent write_failures=8 last_channel=7\r\n")
        self.assertEqual(nano.log_fault("i2c_failure", channel=7),
                         {"type": "i2c_failure", "channel": 7})
        self.assertEqual(nano.log_fault("tick_delay", delay_ms=25),
                         {"type": "tick_delay", "delay_ms": 25})
        self.assertEqual(nano.log_fault("sensor_loss", sensor="imu"),
                         {"type": "sensor_loss", "sensor": "imu"})
        with self.assertRaises(hlog.LogError):
            nano.log_fault("bogus")
        records = hlog.parse_jsonl(stream.getvalue())
        self.assertEqual(records[0]["pca9685"],
                         {"boot": "absent", "write_failures": 8, "last_channel": 7})
        self.assertEqual(hlog.replay_commands(records), ["i"])
        self.assertEqual([row["faults"][0]["type"] for row in records if "faults" in row],
                         ["i2c_failure", "tick_delay", "sensor_loss"])

    def test_mock_accepts_external_writer_with_mock_clock(self):
        stream = io.StringIO()
        writer = hlog.HilsLogWriter(stream, source="custom")
        ticks = iter([100, 200])
        nano = mock.MockNano(timeout=0, boot_banner=False, hils_log=writer,
                             clock=lambda: next(ticks))
        nano.write(b"n\n")
        nano.readline()
        records = hlog.parse_jsonl(stream.getvalue())
        self.assertEqual([row["timestamp_ms"] for row in records], [100, 200])
        self.assertEqual(records[1]["source"], "custom")


class ReplayCliTest(unittest.TestCase):
    def run_cli(self, *args, input_text=None):
        return subprocess.run(
            [sys.executable, str(REPLAY), *args], cwd=ROOT, input=input_text,
            capture_output=True, text=True, timeout=10,
        )

    def test_replays_samples_deterministically(self):
        basic = self.run_cli(str(SAMPLES / "sample_basic.jsonl"))
        faults = self.run_cli(str(SAMPLES / "sample_faults.jsonl"))
        self.assertEqual(basic.returncode, 0, basic.stderr)
        self.assertEqual(faults.returncode, 0, faults.stderr)
        self.assertEqual(basic.stdout,
                         "?\nn\ns 0 90\nc\nu 20 0.6 0\ng\ng\ni\n")
        self.assertEqual(faults.stdout, "n\ni\np\nc\n")
        self.assertEqual(basic.stdout, self.run_cli(
            str(SAMPLES / "sample_basic.jsonl")).stdout)

    def test_check_stdin_and_output_modes(self):
        sample = SAMPLES / "sample_basic.jsonl"
        checked = self.run_cli(str(sample), "--check")
        self.assertEqual((checked.returncode, checked.stdout, checked.stderr), (0, "", ""))
        piped = self.run_cli("-", input_text=sample.read_text(encoding="utf-8"))
        self.assertEqual(piped.returncode, 0, piped.stderr)
        self.assertEqual(piped.stdout, self.run_cli(str(sample)).stdout)
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "commands.txt"
            written = self.run_cli(str(sample), "--output", str(output))
            self.assertEqual((written.returncode, written.stdout, written.stderr),
                             (0, "", ""))
            self.assertEqual(output.read_text(encoding="utf-8"),
                             self.run_cli(str(sample)).stdout)

    def test_invalid_missing_and_duplicate_key_logs_fail_cleanly(self):
        with tempfile.TemporaryDirectory() as directory:
            bad = Path(directory) / "bad.jsonl"
            bad.write_text(
                '{"schema":"hils-log","schema_version":1,"seq":0,'
                '"timestamp_ms":0,"source":"test","command":"n",'
                '"command":"c"}\n', encoding="utf-8")
            for result in (self.run_cli(str(bad)),
                           self.run_cli(str(Path(directory) / "missing.jsonl"))):
                self.assertEqual(result.returncode, 1)
                self.assertEqual(result.stdout, "")
                self.assertTrue(result.stderr.startswith(("ERROR: ", str(bad))))
                self.assertNotIn("Traceback", result.stderr)


if __name__ == "__main__":
    unittest.main()
