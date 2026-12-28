# HILS / Log-Replay Contract

This document defines the versioned JSONL log format shared by the Nano serial
mock, host tools, and a future simulator or hardware capture rig. It records a
serial/simulator command exchange together with the observable state needed to
replay it. Recording is observational: it does not change firmware behavior or
any serial protocol reply.

## Format

A log is UTF-8 JSON Lines: one JSON object per line, with LF line endings, no
comments, and no trailing text after an object. Blank lines, duplicate JSON
keys, and `NaN`/`Infinity` constants are rejected. Every record carries the
same schema identifier and version:

| Field | Required | Meaning |
|---|---|---|
| `schema` | yes | Constant string `"hils-log"`. |
| `schema_version` | yes | Integer `1`. |
| `seq` | yes | Zero-based record index; contiguous and increasing by one. |
| `timestamp_ms` | yes | Non-negative finite timestamp in milliseconds; non-decreasing across the log. It is a log clock, not a playback delay. |
| `source` | yes | Non-empty single-line producer name, for example `nano_serial_mock`, `synthetic`, `simulator`, or `hardware`. |
| `command` | optional | Non-empty single-line command string, or `null` for a record without a command (boot or marker-only rows). Canonical writers include `command` on every row. |
| `reply` | optional | String reply associated with the command, or `null`. Line terminators are not stored. |
| `servo_cmd` | optional | Array of exactly 8 entries for PCA9685 channels 0-7. Each entry is a finite number in 0-180 degrees after clamping, or `null` when the pose is neutral/not specified. |
| `pca9685` | optional | PCA9685 status snapshot object (below). |
| `faults` | optional | Array of fault-injection marker objects (below). An empty array is allowed. |

All records reject unknown fields. Optional fields may be omitted; replay only
depends on `command`.

### PCA9685 status

`pca9685` has exactly three fields, matching the read-only `i` serial status:

| Field | Meaning |
|---|---|
| `boot` | `"present"`, `"absent"`, or `"unknown"`. |
| `write_failures` | Integer in 0-65535 (the firmware's saturating counter). |
| `last_channel` | Integer in -1-7. It is `-1` when `write_failures` is 0 and a channel 0-7 when `write_failures` is positive. |

### Fault-injection markers

Each object in `faults` has a required `type` and only the optional fields
listed for that type:

| Marker | Optional fields | Meaning |
|---|---|---|
| `i2c_failure` | `channel` (integer 0-7) | Manual annotation for a PCA9685 I2C failure event. |
| `tick_delay` | `delay_ms` (positive finite number) | Manual annotation for a tick delay event. |
| `sensor_loss` | `sensor` (non-empty single-line string, e.g. `imu`) | Manual annotation for a sensor-loss event. |

Markers are purely manual annotations. They are not emitted automatically by
`PcaFaultPrototype` or tied to `pca9685` status fields. Recording
`i2c_failure`, `tick_delay`, or `sensor_loss` does not inject a fault into the
Nano sketch or alter the mock's state or replies, and the replay tool does not
simulate or apply them.

## Replay

`tools/hils_log_replay.py` validates the whole log first, then emits the
non-null `command` values in log order, one line per command. It never sleeps
on `timestamp_ms` and does not act on fault markers, so the same log always
produces identical bytes. A command-less record contributes no output.

```sh
python3 tools/hils_log_replay.py simulation/logs/sample_basic.jsonl
python3 tools/hils_log_replay.py simulation/logs/sample_faults.jsonl --check
python3 tools/hils_log_replay.py simulation/logs/sample_basic.jsonl --output commands.txt
```

`--check` validates only, emits no commands, and does not create or modify any
`--output` file. Pass `-` as the log path to read stdin. The exit code is 0 on
success and 1 for an unreadable or invalid log (leaving any existing `--output`
file untouched). Replayed commands can be piped to `tools/nano_serial_mock.py`
on stdin.

The Python API in `tools/hils_log.py` exposes `load_log`, `parse_jsonl`,
`validate_record`, `validate_log`, `replay_commands`, `replay_to_stream`, and
`HilsLogWriter`. `HilsLogWriter` assigns `seq`, validates each record, and
writes compact canonical JSONL.

### MuJoCo time-series replay

`tools/timeseries_to_hils.py` converts each row from
`tools/mujoco_feasibility.py --timeseries` to one HILS v1 record in input order.
The writer assigns contiguous `seq` values, sets `timestamp_ms` to `time_s`
multiplied by 1,000, and uses `mujoco_feasibility` as the source.

HILS v1 omits dedicated fields for `step`, `time_s`, `tilt_deg`,
`base_height_m`, `foot_contact`, and `actuator_saturated`. All six are preserved
in `command` as an offline event string in the form `observe <JSON object>`.
These events are for offline replay only. The converter omits `reply`,
`servo_cmd`, `pca9685`, and `faults` because the input has no corresponding
observations.

```sh
python3 tools/timeseries_to_hils.py simulation/clamp_study/default.jsonl -o /tmp/mujoco-hils.jsonl
python3 tools/hils_log_replay.py /tmp/mujoco-hils.jsonl --check
python3 tools/hils_log_replay.py /tmp/mujoco-hils.jsonl -o /tmp/mujoco-events.txt
```

The reference input produced **17,000 HILS records from 17,000 input rows**.
Replay accepted the log and emitted **17,000 events** in the original step
order (0 through 16,999). Decoding each event reproduced the corresponding
input row, and two replay runs produced identical bytes.

## Nano serial mock integration

Pass a text stream (or an existing `HilsLogWriter`) as `hils_log` to
`MockNano` to record the boot banner and every parsed command. The optional
`clock` callable supplies deterministic millisecond timestamps; without it the
writer uses a monotonic host clock.

```python
import io
import sys
sys.path.insert(0, "tools")
from nano_serial_mock import MockNano
from hils_log import parse_jsonl, replay_commands

stream = io.StringIO()
tick = iter(range(0, 1000, 10))
nano = MockNano(hils_log=stream, clock=lambda: next(tick))
nano.write(b"c\n")
nano.log_fault("tick_delay", delay_ms=25)
records = parse_jsonl(stream.getvalue())
assert replay_commands(records) == ["c"]
```

`MockNano.log_fault(...)` appends a standalone manual annotation record (not
coupled to `PcaFaultPrototype`) and leaves mock state and serial replies
unchanged. Lines longer than the firmware's 31-character command buffer
(`cmdBuf[32]`) are logged as the truncated 31-character buffer that the
firmware receives, including truncated `u` lines that receive the gait usage
reply. When `responsive=False`, no serial replies are emitted and logged boot
and command records omit `reply`. The default `MockNano` behavior is unchanged
when `hils_log` is not supplied.

## Samples and tests

`simulation/logs/sample_basic.jsonl` is a synthetic command session (help,
neutral, servo, center, gait parameters, gait toggle, status query).
`simulation/logs/sample_faults.jsonl` is a synthetic session covering all three
fault markers plus a PCA9685 failure snapshot and absent IMU reply. Neither is
a hardware measurement.

`python3 tools/test_hils_log_replay.py` validates both samples, checks replay
determinism and CLI behavior, exercises the mock's optional log recording, and
verifies rejection of malformed logs. CI runs it with the other Python tests.
