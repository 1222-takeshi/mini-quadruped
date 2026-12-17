#!/usr/bin/env python3
"""Storage and completeness check for servo-calibration-record/2 (synthetic).

Loads, validates and atomically saves the numeric record defined in
docs/CALIBRATION_OFFSET_FORMAT.md, keeping `neutral_cmd_deg` exactly as
stored, and reports missing steps. Interactive mock recording follows in a
separate change. Computes no offsets, limits or acceptance: run
servo_calibration_v2_preview.py on the record. The v1 recorder and its
records are unchanged.

Usage:
    python3 tools/servo_calibration_v2_recorder.py [--dir DIR] --check  # report only
"""
import argparse
import json
import os
import sys
import uuid
from decimal import Decimal
from pathlib import Path
from tempfile import NamedTemporaryFile

import servo_calibration_recorder as v1
from servo_calibration_v2_preview import REFERENCE, SCHEMA, reject_constant, unique_object

PROMPT_STEPS = ("horn_fit", "direction", "neutral_cmd_deg", "safe_range")


def _done(rec, step):
    if step in v1.COMMAND_STEPS or step == "horn_fit":
        return v1._done(rec, step)
    return rec.get(step) is not None


def load(path):
    try:
        data = json.loads(path.read_text(encoding="utf-8"), parse_float=Decimal,
                          parse_constant=reject_constant, object_pairs_hook=unique_object)
    except FileNotFoundError:
        return {"schema": SCHEMA, "transport": v1.TRANSPORT, "reference": REFERENCE, "channels": {}}
    except (ValueError, RecursionError) as exc:
        raise ValueError(f"failed to load {path}: {exc}") from exc
    if (not isinstance(data, dict) or data.get("schema") != SCHEMA
            or not isinstance(data.get("channels"), dict)):
        raise ValueError(f"{path} is not a v2 calibration record file")
    if data.get("transport", v1.TRANSPORT) != v1.TRANSPORT:
        raise ValueError(f"{path} has a non-mock transport label")
    if data.get("reference") != REFERENCE:
        raise ValueError(f"{path} has a stale reference block")
    for key, rec in data["channels"].items():
        if (not isinstance(rec, dict) or "offset" in rec
                or type(rec.get("neutral_cmd_deg")) not in (type(None), int, Decimal)
                or not isinstance(rec.get("commands", {}), dict)):
            raise ValueError(f"{path} has an invalid channel record: {key}")
        for step, entry in rec.get("commands", {}).items():
            if (step not in v1.COMMAND_STEPS or not isinstance(entry, dict)
                    or not all(isinstance(entry.get(field), str)
                               for field in ("command", "expected", "reply", "status"))):
                raise ValueError(f"{path} has an invalid command entry: {key}:{step}")
    data.setdefault("transport", v1.TRANSPORT)
    return data


def save(path, data):
    """Atomically write JSON, emitting Decimal values as the numbers they hold."""
    token, numbers = uuid.uuid4().hex, []

    def number(value):
        if not isinstance(value, Decimal):
            raise TypeError(f"cannot store {type(value).__name__}")
        numbers.append(str(value))
        return f"{token}:{len(numbers) - 1}"

    text = json.dumps(data, indent=2, default=number) + "\n"
    for index, value in enumerate(numbers):
        text = text.replace(f'"{token}:{index}"', value, 1)
    tmp = None
    try:
        with NamedTemporaryFile(mode="w", encoding="utf-8", delete=False, dir=path.parent,
                                prefix=path.name + ".", suffix=".tmp") as file:
            tmp = Path(file.name)
            file.write(text)
        os.replace(tmp, path)
        tmp = None
    finally:
        if tmp is not None:
            tmp.unlink(missing_ok=True)


def report(path, data, out):
    miss = [f"{leg}_{joint}:{step}" for leg, joint, _, _ in v1.JOINTS
            for step in v1.COMMAND_STEPS + PROMPT_STEPS
            if not _done(data["channels"].get(f"{leg}_{joint}", {}), step)]
    out(f"Calibration v2 record: {path}")
    out("Missing: " + (", ".join(miss) if miss else "none"))
    out("No offsets, limits or acceptance were computed; use servo_calibration_v2_preview.py.")
    return not miss


def main(argv=None, out=print):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--dir", default="calibration_record_v2", help="record directory")
    ap.add_argument("--check", action="store_true", required=True,
                    help="report missing steps without prompting")
    args = ap.parse_args(argv)
    path = Path(args.dir) / v1.RECORD_FILE
    try:
        return 0 if report(path, load(path), out) else 2
    except (OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

if __name__ == "__main__":
    sys.exit(main())
