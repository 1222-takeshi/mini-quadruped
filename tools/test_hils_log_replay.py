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
CONVERTER = ROOT / "tools" / "timeseries_to_hils.py"
MOCK_CLI = ROOT / "tools" / "nano_serial_mock.py"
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


class TimeseriesConversionTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.source = Path(directory.name) / "timeseries.jsonl"
        self.output = Path(directory.name) / "hils.jsonl"
        self.rows = [
            {"step": 7, "time_s": 0.0005, "base_height_m": 0.09, "tilt_deg": 0.5,
             "foot_contact": {"FL": True, "FR": False, "RL": True, "RR": False},
             "actuator_saturated": False},
            {"step": 8, "time_s": 0.00125, "base_height_m": 0.08, "tilt_deg": 32.0,
             "foot_contact": {"FL": False, "FR": True, "RL": False, "RR": True},
             "actuator_saturated": True},
        ]
        self.source.write_text(jsonl(*self.rows), encoding="utf-8")

    def convert(self):
        return subprocess.run([sys.executable, str(CONVERTER), str(self.source),
                               "--output", str(self.output)], capture_output=True, text=True)

    def test_conversion_shape_and_replayed_observations_in_order(self):
        conversion = self.convert()
        self.assertEqual(conversion.returncode, 0, conversion.stderr)
        records = hlog.load_log(self.output)
        self.assertEqual(len(records), len(self.rows))
        for seq, (record, timestamp) in enumerate(zip(records, (0.5, 1.25))):
            self.assertEqual(record, base_record(seq=seq, timestamp_ms=timestamp,
                                                 source="mujoco_feasibility",
                                                 command=record["command"]))

        replay = subprocess.run([sys.executable, str(REPLAY), str(self.output)],
                                capture_output=True, text=True)
        self.assertEqual(replay.returncode, 0, replay.stderr)
        commands = replay.stdout.splitlines()
        self.assertEqual(commands, [record["command"] for record in records])
        for command, row in zip(commands, self.rows):
            event, payload = command.split(" ", 1)
            self.assertEqual(event, "observe")
            self.assertEqual(json.loads(payload), row)

    def test_malformed_second_row_leaves_output_untouched(self):
        self.output.write_text("existing\n", encoding="utf-8")
        self.rows[1]["actuator_saturated"] = 1
        self.source.write_text(jsonl(*self.rows), encoding="utf-8")
        conversion = self.convert()
        self.assertEqual(conversion.returncode, 1)
        self.assertIn("line 2", conversion.stderr)
        self.assertIn("actuator_saturated", conversion.stderr)
        self.assertEqual(self.output.read_text(encoding="utf-8"), "existing\n")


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
        line_sep = (
            '{"schema":"hils-log","schema_version":1,"seq":0,"timestamp_ms":0,'
            '"source":"test","command":"?","reply":"a\u2028b"}\n'
        )
        self.assertEqual(hlog.parse_jsonl(line_sep)[0]["reply"], "a\u2028b")
        bad = [
            "",
            "\n",
            good + "\n",
            good.replace("\n", "\r\n"),
            good.replace("\n", "\r"),
            jsonl(base_record(seq=0), base_record(seq=1)).replace("\n", "\r"),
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
        with tempfile.TemporaryDirectory() as directory:
            for name, raw in (("crlf.jsonl", good.replace("\n", "\r\n")),
                              ("cr.jsonl", good.replace("\n", "\r"))):
                path = Path(directory) / name
                path.write_bytes(raw.encode("utf-8"))
                with self.subTest(file=name), self.assertRaisesRegex(
                        hlog.LogError, "CR line endings are not allowed"):
                    hlog.load_log(path)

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

    def test_mock_logs_truncated_commands_as_firmware_buffer(self):
        long_u_digits = "u" + "1" * 200
        long_u_spaces = "u 20 0.6 0" + " " * 30
        long_center = "c" + "x" * 40
        commands = [long_u_digits, long_u_spaces, long_center]

        baseline = mock.MockNano(timeout=0, boot_banner=False)
        baseline_replies = []
        for command in commands:
            baseline.write((command + "\n").encode("latin-1"))
            baseline_replies.append(baseline.readline())

        stream = io.StringIO()
        ticks = iter(range(0, 1000, 10))
        logged = mock.MockNano(timeout=0, boot_banner=False, hils_log=stream,
                               clock=lambda: next(ticks))
        logged_replies = []
        for command in commands:
            logged.write((command + "\n").encode("latin-1"))
            logged_replies.append(logged.readline())

        self.assertEqual(logged_replies, baseline_replies)
        self.assertEqual(logged.gait, list(mock.GAIT_DEFAULTS))
        self.assertEqual(logged.servo_cmd, [90.0] * mock.SERVO_COUNT)

        records = hlog.parse_jsonl(stream.getvalue())
        self.assertEqual(len(records), 4)  # boot + 3 truncated commands
        self.assertEqual(
            [(row["command"], row.get("reply")) for row in records[1:]],
            [
                (long_u_digits[:mock.CMD_BUF - 1], mock.GAIT_USAGE),
                (long_u_spaces[:mock.CMD_BUF - 1], mock.GAIT_USAGE),
                (long_center[:mock.CMD_BUF - 1], "center"),
            ],
        )

    def test_mock_unresponsive_omits_replies_for_boot_commands_and_truncated_u(self):
        stream = io.StringIO()
        ticks = iter(range(0, 1000, 10))
        nano = mock.MockNano(timeout=0, responsive=False, boot_banner=True,
                             hils_log=stream, clock=lambda: next(ticks))
        self.assertEqual(nano.readline(), b"")
        long_u = "u" + "1" * 200
        for line in ("c", "i", long_u):
            nano.write((line + "\n").encode("latin-1"))
            self.assertEqual(nano.readline(), b"")

        records = hlog.parse_jsonl(stream.getvalue())
        self.assertEqual([row["command"] for row in records],
                         [None, "c", "i", long_u[:mock.CMD_BUF - 1]])
        for row in records:
            self.assertNotIn("reply", row)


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
            missing = Path(directory) / "missing.jsonl"

            bad_res = self.run_cli(str(bad))
            self.assertEqual(bad_res.returncode, 1)
            self.assertEqual(bad_res.stdout, "")
            self.assertEqual(
                bad_res.stderr,
                f"ERROR: {bad}: line 1: duplicate JSON key 'command'\n",
            )

            missing_res = self.run_cli(str(missing))
            self.assertEqual(missing_res.returncode, 1)
            self.assertEqual(missing_res.stdout, "")
            self.assertTrue(missing_res.stderr.startswith(f"ERROR: {missing}: "),
                            missing_res.stderr)
            self.assertNotIn("Traceback", missing_res.stderr)

    def test_invalid_log_and_check_do_not_modify_output_file(self):
        sample = SAMPLES / "sample_basic.jsonl"
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "out.txt"
            out.write_text("precious", encoding="utf-8")
            bad = Path(directory) / "bad.jsonl"
            bad.write_text("not json\n", encoding="utf-8")
            missing = Path(directory) / "missing.jsonl"

            for args, expected_prefix in (
                ((str(bad), "-o", str(out)), f"ERROR: {bad}: "),
                ((str(missing), "-o", str(out)), f"ERROR: {missing}: "),
            ):
                with self.subTest(args=args):
                    res = self.run_cli(*args)
                    self.assertEqual(res.returncode, 1)
                    self.assertEqual(res.stdout, "")
                    self.assertTrue(res.stderr.startswith(expected_prefix), res.stderr)
                    self.assertEqual(out.read_text(encoding="utf-8"), "precious")

            crlf_stdin = self.run_cli("-", "-o", str(out),
                                      input_text=jsonl(base_record()).replace("\n", "\r\n"))
            self.assertEqual(crlf_stdin.returncode, 1)
            self.assertEqual(crlf_stdin.stdout, "")
            self.assertTrue(crlf_stdin.stderr.startswith("ERROR: -: "), crlf_stdin.stderr)
            self.assertEqual(out.read_text(encoding="utf-8"), "precious")

            checked = self.run_cli(str(sample), "--check", "-o", str(out))
            self.assertEqual((checked.returncode, checked.stdout, checked.stderr), (0, "", ""))
            self.assertEqual(out.read_text(encoding="utf-8"), "precious")

            uncreated = Path(directory) / "not_created.txt"
            checked_new = self.run_cli(str(sample), "--check", "-o", str(uncreated))
            self.assertEqual((checked_new.returncode, checked_new.stdout, checked_new.stderr),
                             (0, "", ""))
            self.assertFalse(uncreated.exists())

    def test_replayed_commands_pipe_into_nano_serial_mock_stdin(self):
        sample = SAMPLES / "sample_basic.jsonl"
        replayed = self.run_cli(str(sample))
        self.assertEqual(replayed.returncode, 0, replayed.stderr)
        mock_run = subprocess.run(
            [sys.executable, str(MOCK_CLI)], cwd=ROOT, input=replayed.stdout,
            capture_output=True, text=True, timeout=10,
        )
        self.assertEqual(mock_run.returncode, 0, mock_run.stderr)
        self.assertEqual(mock_run.stderr, "")
        expected_replies = [
            row["reply"] for row in hlog.load_log(sample) if "reply" in row
        ]
        self.assertEqual(mock_run.stdout.splitlines(), expected_replies)


if __name__ == "__main__":
    unittest.main()
