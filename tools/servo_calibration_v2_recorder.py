#!/usr/bin/env python3
"""Synthetic per-servo calibration recorder for servo-calibration-record/2.

Uses the channel order, documented commands and mock transport of
servo_calibration_recorder.py, but records `neutral_cmd_deg` (the servo command
at which the joint sits at the reference neutral pose) as defined in
docs/CALIBRATION_OFFSET_FORMAT.md. The number is stored exactly as typed.
Blank or `unknown` leaves it null (incomplete). It is asked only after a +1/-1
direction, because it is valid only together with that direction.

Computes no offsets, limits or acceptance: run servo_calibration_v2_preview.py
on the result. The CLI always uses nano_serial_mock.MockNano, so every value
is synthetic. The v1 recorder and its records are unchanged.

Usage:
    python3 tools/servo_calibration_v2_recorder.py [--dir DIR]          # run / resume
    python3 tools/servo_calibration_v2_recorder.py [--dir DIR] --check  # report only
"""
import argparse
import json
import os
import re
import sys
import uuid
from decimal import Decimal
from pathlib import Path
from tempfile import NamedTemporaryFile

import servo_calibration_recorder as v1
from nano_serial_mock import HELP, MockNano
from servo_calibration_v2_preview import REFERENCE, SCHEMA, reject_constant, unique_object

PROMPT_STEPS = ("horn_fit", "direction", "neutral_cmd_deg", "safe_range")
NUMBER = re.compile(r"-?(?:0|[1-9][0-9]*)(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?")


def _steps(ch, neutral):
    for step in v1._steps(ch, neutral):
        if step[0] == "offset":
            yield ("neutral_cmd_deg", None, None)
            yield ("offset_note", None, None)  # optional free text, never computed
        else:
            yield step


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
    except OSError as exc:
        if exc.filename is None and exc.errno is not None:
            raise OSError(exc.errno, exc.strerror, str(path)) from exc
        raise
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


def _prompt(step, key, ch, joint, input_fn, out):
    if step != "neutral_cmd_deg":
        value = v1._prompt("offset" if step == "offset_note" else step, key, ch, joint, input_fn, out)
        return None if step == "direction" and value == "unknown" else value
    text = (f"[{key} ch{ch}] Servo command (deg) with the joint at reference neutral "
            "(number; blank = unknown): ")
    while True:
        try:
            answer = input_fn(text).strip()
        except (EOFError, KeyboardInterrupt):
            raise v1.Quit from None
        low = answer.lower()
        if low in ("q", "quit"):
            raise v1.Quit
        if low == "skip":
            return v1._SKIP
        if low in ("", "unknown", "?"):
            return None
        if NUMBER.fullmatch(answer):
            return Decimal(answer)
        out("  rejected: enter a number such as 125.8 (blank = unknown, or skip/quit)")


def _exchange(transport, command, expected):
    try:
        return (*v1._send(transport, command, expected), "")
    except KeyboardInterrupt:
        return "interrupted", b"", ""
    except TimeoutError:
        return "timeout", b"", ""
    except OSError as exc:
        return "transport_error", b"", str(exc)


def _write_transcript_row(log, row):
    try:
        log.write(json.dumps(row) + "\n")
    except OSError as exc:
        if exc.filename is None and exc.errno is not None:
            raise OSError(exc.errno, exc.strerror, log.name) from exc
        raise


def run(directory, transport, input_fn=input, out=print):
    """Return 0 complete, 2 incomplete, 1 error and 130 on transport interrupt."""
    directory = Path(directory)
    path = directory / v1.RECORD_FILE
    data = load(path)
    directory.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(mode="w", encoding="utf-8", buffering=1, delete=False,
                            dir=directory, prefix="calibration_mock_", suffix=".jsonl") as log:
        out(f"Transcript: {log.name}")
        try:
            reply = transport.readline()
            status = "ok" if reply in (HELP.encode() + b"\r\n", HELP.encode() + b"\n") else (
                "unexpected" if reply.endswith(b"\n") else "timeout")
        except KeyboardInterrupt:
            reply, status = b"", "interrupted"
        except OSError:
            reply, status = b"", "transport_error"
        _write_transcript_row(log, {
            "channel": None, "step": "startup", "command": None, "expected": HELP,
            "transport": v1.TRANSPORT, "reply": reply.decode("latin-1"), "status": status,
        })
        if status != "ok":
            out(f"startup (boot banner): {status}")
            return 130 if status == "interrupted" else 1
        for leg, joint, ch, neutral in v1.JOINTS:
            key = f"{leg}_{joint}"
            chan = data["channels"].setdefault(key, {
                "channel": ch, "leg": leg, "joint": joint, "commands": {}, "horn_fit": False,
                "direction": None, "neutral_cmd_deg": None, "safe_range": None})
            for step, command, expected in _steps(ch, neutral):
                if _done(chan, step):
                    continue
                if command is not None:
                    status, reply, error = _exchange(transport, command, expected)
                    row = {"channel": key, "channel_number": ch, "step": step, "command": command,
                           "expected": expected, "reply": reply.decode("latin-1"), "status": status}
                    _write_transcript_row(log, dict(row, error=error) if error else row)
                    if status != "ok":
                        out(f"{key} ({command}): {status}")
                        return 130 if status == "interrupted" else 1
                    chan.setdefault("commands", {})[step] = {
                        "command": command, "expected": expected, "reply": row["reply"], "status": "ok"}
                elif step == "neutral_cmd_deg" and chan.get("direction") not in ("+1", "-1"):
                    continue
                else:
                    try:
                        value = _prompt(step, key, ch, joint, input_fn, out)
                    except v1.Quit:
                        out("Stopped; progress saved. Run the same command to resume.")
                        return 2
                    if value is v1._SKIP:
                        out(f"Skipped {key}; remaining steps left for later.")
                        break
                    chan[step] = value
                save(path, data)
    return 0 if report(path, data, out) else 2


def main(argv=None, input_fn=input, out=print):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--dir", default="calibration_record_v2", help="record directory")
    ap.add_argument("--check", action="store_true", help="report missing steps without prompting")
    args = ap.parse_args(argv)
    try:
        if args.check:
            path = Path(args.dir) / v1.RECORD_FILE
            return 0 if report(path, load(path), out) else 2
        return run(args.dir, MockNano(), input_fn, out)
    except (OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
