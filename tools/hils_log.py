#!/usr/bin/env python3
"""Versioned HILS/log-replay JSONL contract shared by host tools and mocks.

Each line is one UTF-8 JSON object. The common fields are `schema`,
`schema_version`, `seq`, `timestamp_ms` and `source`; a record may also carry a
serial/simulator `command`, its `reply`, the eight-channel `servo_cmd` snapshot,
a `pca9685` status snapshot and fault-injection `faults` markers.

The schema validates structure only. Recording a marker does not inject a fault
into hardware or firmware, and replaying a log re-emits commands without
sleeping or changing firmware behavior. See docs/HILS_LOG_REPLAY.md.
"""
import json
import math
import time

SCHEMA = "hils-log"
SCHEMA_VERSION = 1
SERVO_COUNT = 8
PCA_WRITE_FAILURE_MAX = 65535
FAULT_MARKERS = ("i2c_failure", "tick_delay", "sensor_loss")

_REQUIRED = ("schema", "schema_version", "seq", "timestamp_ms", "source")
_FIELDS = set(_REQUIRED) | {"command", "reply", "servo_cmd", "pca9685", "faults"}
_PCA_FIELDS = {"boot", "write_failures", "last_channel"}
_PCA_BOOT = ("present", "absent", "unknown")


class LogError(ValueError):
    """Invalid HILS log data."""


def _is_int(value):
    return isinstance(value, int) and not isinstance(value, bool)


def _is_number(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def _fail(where, message):
    raise LogError(f"{where}: {message}" if where else message)


def unique_object(pairs):
    """json object_pairs_hook that rejects duplicate keys."""
    result = {}
    for key, value in pairs:
        if key in result:
            raise LogError(f"duplicate JSON key {key!r}")
        result[key] = value
    return result


def reject_constant(name):
    """json parse_constant hook that rejects NaN and Infinity."""
    raise LogError(f"non-finite JSON constant {name}")


def _validate_servo_cmd(servo_cmd, where):
    if not isinstance(servo_cmd, list) or len(servo_cmd) != SERVO_COUNT:
        _fail(where, f"servo_cmd must be a list of {SERVO_COUNT} entries")
    for channel, value in enumerate(servo_cmd):
        if value is None:
            continue
        if not _is_number(value) or not 0 <= value <= 180:
            _fail(where, f"servo_cmd[{channel}] must be null or a number in 0..180")


def _validate_pca9685(status, where):
    if not isinstance(status, dict):
        _fail(where, "pca9685 must be an object")
    if set(status) != _PCA_FIELDS:
        _fail(where, f"pca9685 must have exactly {sorted(_PCA_FIELDS)}")
    if status["boot"] not in _PCA_BOOT:
        _fail(where, f"pca9685.boot must be one of {list(_PCA_BOOT)}")
    failures = status["write_failures"]
    if not _is_int(failures) or not 0 <= failures <= PCA_WRITE_FAILURE_MAX:
        _fail(where, f"pca9685.write_failures must be an integer in 0..{PCA_WRITE_FAILURE_MAX}")
    channel = status["last_channel"]
    if not _is_int(channel) or not -1 <= channel < SERVO_COUNT:
        _fail(where, f"pca9685.last_channel must be an integer in -1..{SERVO_COUNT - 1}")
    if failures == 0 and channel != -1:
        _fail(where, "pca9685.last_channel must be -1 when write_failures is 0")
    if failures > 0 and channel == -1:
        _fail(where, "pca9685.last_channel must be 0..7 when write_failures is positive")


def fault_marker(fault_type, **params):
    """Return a validated fault-injection marker object."""
    if fault_type not in FAULT_MARKERS:
        raise LogError(f"unknown fault marker {fault_type!r}; expected one of {list(FAULT_MARKERS)}")
    allowed = {
        "i2c_failure": {"channel"},
        "tick_delay": {"delay_ms"},
        "sensor_loss": {"sensor"},
    }[fault_type]
    unknown = set(params) - allowed
    if unknown:
        raise LogError(f"{fault_type} has unknown fields {sorted(unknown)}")
    marker = {"type": fault_type, **params}
    if fault_type == "i2c_failure" and "channel" in params:
        channel = params["channel"]
        if not _is_int(channel) or not 0 <= channel < SERVO_COUNT:
            raise LogError(f"i2c_failure.channel must be an integer in 0..{SERVO_COUNT - 1}")
    elif fault_type == "tick_delay" and "delay_ms" in params:
        delay = params["delay_ms"]
        if not _is_number(delay) or delay <= 0:
            raise LogError("tick_delay.delay_ms must be a positive finite number")
    elif fault_type == "sensor_loss" and "sensor" in params:
        sensor = params["sensor"]
        if not isinstance(sensor, str) or not sensor or "\n" in sensor or "\r" in sensor:
            raise LogError("sensor_loss.sensor must be a non-empty single-line string")
    return marker


def _validate_faults(faults, where):
    if not isinstance(faults, list):
        _fail(where, "faults must be a list")
    for index, marker in enumerate(faults):
        marker_where = f"{where} faults[{index}]"
        if not isinstance(marker, dict):
            _fail(marker_where, "marker must be an object")
        fault_type = marker.get("type")
        if fault_type not in FAULT_MARKERS:
            _fail(marker_where, f"type must be one of {list(FAULT_MARKERS)}")
        try:
            checked = fault_marker(fault_type, **{k: v for k, v in marker.items() if k != "type"})
        except LogError as exc:
            _fail(marker_where, str(exc))
        if checked != marker:
            _fail(marker_where, "marker has duplicate or unexpected fields")


def validate_record(record, where=None):
    """Validate one record's type and field constraints (not sequence order)."""
    if not isinstance(record, dict):
        _fail(where, "record must be a JSON object")
    missing = [name for name in _REQUIRED if name not in record]
    if missing:
        _fail(where, f"missing required field(s) {missing}")
    unknown = set(record) - _FIELDS
    if unknown:
        _fail(where, f"unknown field(s) {sorted(unknown)}")
    if record["schema"] != SCHEMA:
        _fail(where, f"schema must be {SCHEMA!r}")
    if not _is_int(record["schema_version"]) or record["schema_version"] != SCHEMA_VERSION:
        _fail(where, f"schema_version must be {SCHEMA_VERSION}")
    if not _is_int(record["seq"]) or record["seq"] < 0:
        _fail(where, "seq must be a non-negative integer")
    timestamp = record["timestamp_ms"]
    if not _is_number(timestamp) or timestamp < 0:
        _fail(where, "timestamp_ms must be a non-negative finite number")
    source = record["source"]
    if not isinstance(source, str) or not source or "\n" in source or "\r" in source:
        _fail(where, "source must be a non-empty single-line string")
    if "command" in record:
        command = record["command"]
        if command is not None and (
                not isinstance(command, str) or not command
                or "\n" in command or "\r" in command):
            _fail(where, "command must be null or a non-empty single-line string")
    if "reply" in record:
        reply = record["reply"]
        if reply is not None and not isinstance(reply, str):
            _fail(where, "reply must be null or a string")
    if "servo_cmd" in record:
        _validate_servo_cmd(record["servo_cmd"], where)
    if "pca9685" in record:
        _validate_pca9685(record["pca9685"], where)
    if "faults" in record:
        _validate_faults(record["faults"], where)


def _validate_sequence_step(record, expected_seq, previous_timestamp, where):
    validate_record(record, where)
    if record["seq"] != expected_seq:
        _fail(where, f"seq must be {expected_seq}, got {record['seq']}")
    timestamp = record["timestamp_ms"]
    if previous_timestamp is not None and timestamp < previous_timestamp:
        _fail(where, "timestamp_ms must be non-decreasing")
    return timestamp


def validate_log(records):
    """Validate a full log in order (continuous seq, non-decreasing timestamp)."""
    if not isinstance(records, (list, tuple)):
        raise LogError("log must be a sequence of records")
    if not records:
        raise LogError("log has no records")
    previous_timestamp = None
    for index, record in enumerate(records):
        previous_timestamp = _validate_sequence_step(
            record, index, previous_timestamp, f"record {index}",
        )
    return records


def parse_jsonl(text):
    """Parse and validate JSONL text into a list of records."""
    if text.startswith("\ufeff"):
        text = text[1:]
    if not text:
        raise LogError("log has no records")
    if text.endswith("\n"):
        text = text[:-1]
    records = []
    previous_timestamp = None
    for number, line in enumerate(text.split("\n"), 1):
        where = f"line {number}"
        if "\r" in line:
            _fail(where, "CR line endings are not allowed; use LF only")
        if not line.strip():
            _fail(where, "empty line")
        try:
            record = json.loads(line, object_pairs_hook=unique_object,
                                 parse_constant=reject_constant)
        except json.JSONDecodeError as exc:
            _fail(where, f"invalid JSON: {exc.msg}")
        except LogError as exc:
            _fail(where, str(exc))
        previous_timestamp = _validate_sequence_step(
            record, len(records), previous_timestamp, where,
        )
        records.append(record)
    return records


def load_log(path):
    """Read, parse and validate a JSONL log file."""
    with open(path, encoding="utf-8-sig", newline="") as handle:
        return parse_jsonl(handle.read())


class HilsLogWriter:
    """Write canonical HILS JSONL records to a text stream."""

    def __init__(self, stream, source="host", clock=None):
        validate_record({
            "schema": SCHEMA, "schema_version": SCHEMA_VERSION, "seq": 0,
            "timestamp_ms": 0, "source": source,
        }, "source")
        self.stream = stream
        self.source = source
        self.clock = clock
        self.seq = 0
        self.last_timestamp = None

    def _timestamp(self, timestamp_ms):
        if timestamp_ms is None:
            timestamp_ms = (self.clock() if self.clock is not None
                            else time.monotonic_ns() // 1_000_000)
        if self.last_timestamp is not None and timestamp_ms < self.last_timestamp:
            raise LogError("timestamp_ms must be non-decreasing")
        return timestamp_ms

    def record(self, *, timestamp_ms=None, command=None, reply=None, servo_cmd=None,
               pca9685=None, faults=None):
        timestamp = self._timestamp(timestamp_ms)
        record = {
            "schema": SCHEMA,
            "schema_version": SCHEMA_VERSION,
            "seq": self.seq,
            "timestamp_ms": timestamp,
            "source": self.source,
            "command": command,
        }
        if reply is not None:
            record["reply"] = reply
        if servo_cmd is not None:
            record["servo_cmd"] = list(servo_cmd)
        if pca9685 is not None:
            record["pca9685"] = dict(pca9685)
        if faults is not None:
            record["faults"] = list(faults)
        validate_record(record, f"record {self.seq}")
        self.stream.write(json.dumps(record, ensure_ascii=True, allow_nan=False,
                                     separators=(",", ":")) + "\n")
        if hasattr(self.stream, "flush"):
            self.stream.flush()
        self.seq += 1
        self.last_timestamp = timestamp
        return record


def replay_commands(records):
    """Return the logged command strings in log order after validation."""
    validate_log(records)
    return [record["command"] for record in records if record.get("command") is not None]


def replay_to_stream(records, stream):
    """Write one command per line deterministically; return the command count."""
    commands = replay_commands(records)
    for command in commands:
        stream.write(command + "\n")
    if hasattr(stream, "flush"):
        stream.flush()
    return len(commands)
