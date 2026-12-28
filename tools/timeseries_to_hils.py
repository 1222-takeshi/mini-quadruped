#!/usr/bin/env python3
"""Convert MuJoCo feasibility time-series JSONL to HILS v1 JSONL.

    python3 tools/timeseries_to_hils.py INPUT.jsonl --output HILS.jsonl

Each input row becomes one offline simulator event, encoded in `command` as
`observe <JSON object>` for deterministic replay. HILS v1 omits dedicated
fields for the simulator step, seconds, tilt, height, foot contact, and
saturation. All six values are preserved in the event payload. HILS `seq`
indexes the records and `timestamp_ms` uses simulation time in milliseconds.
The input provides no serial reply, servo angles, PCA9685 status, or injected
fault markers, so those optional HILS fields are omitted.
"""
import argparse
import io
import json
import math
from pathlib import Path
import sys

from hils_log import HilsLogWriter, LogError, reject_constant, unique_object


NUMERIC_FIELDS = ("time_s", "base_height_m", "tilt_deg")
FIELDS = {"step", "foot_contact", "actuator_saturated", *NUMERIC_FIELDS}
LEGS = {"FL", "FR", "RL", "RR"}


def validate_observation(row):
    if not isinstance(row, dict) or row.keys() != FIELDS:
        raise LogError(f"expected a JSON object with fields {sorted(FIELDS)}")
    if type(row["step"]) is not int or row["step"] < 0:
        raise LogError("step must be a non-negative integer")
    for field in NUMERIC_FIELDS:
        value = row[field]
        if type(value) not in (int, float) or not math.isfinite(value):
            raise LogError(f"{field} must be a finite number")
    if row["time_s"] < 0:
        raise LogError("time_s must be non-negative")
    contact = row["foot_contact"]
    if (not isinstance(contact, dict) or contact.keys() != LEGS
            or any(not isinstance(value, bool) for value in contact.values())):
        raise LogError("foot_contact must contain booleans for FL, FR, RL, and RR")
    if not isinstance(row["actuator_saturated"], bool):
        raise LogError("actuator_saturated must be a boolean")


def convert(lines):
    """Return a validated HILS JSONL log from an iterable of input lines."""
    stream = io.StringIO()
    writer = HilsLogWriter(stream, source="mujoco_feasibility")
    for number, line in enumerate(lines, 1):
        try:
            row = json.loads(line, object_pairs_hook=unique_object,
                             parse_constant=reject_constant)
            validate_observation(row)
            payload = json.dumps(row, allow_nan=False, separators=(",", ":"), sort_keys=True)
            writer.record(timestamp_ms=row["time_s"] * 1000.0, command="observe " + payload)
        except (ValueError, OverflowError) as exc:
            raise LogError(f"line {number}: {exc}") from exc
    if writer.seq == 0:
        raise LogError("time series has no records")
    return stream.getvalue()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("timeseries", type=Path, help="MuJoCo per-step JSONL input")
    parser.add_argument("-o", "--output", type=Path, help="write HILS JSONL instead of stdout")
    args = parser.parse_args(argv)
    target = args.timeseries
    try:
        with target.open(encoding="utf-8") as source:
            converted = convert(source)
        if args.output is None:
            sys.stdout.write(converted)
        else:
            target = args.output
            if target.exists() and target.samefile(args.timeseries):
                raise LogError("output must differ from the time-series input")
            target.write_text(converted, encoding="utf-8", newline="\n")
    except (LogError, OSError, UnicodeError) as exc:
        print(f"ERROR: {target}: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
