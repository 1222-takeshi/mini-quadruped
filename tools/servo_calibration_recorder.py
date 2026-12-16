#!/usr/bin/env python3
"""Hardware-free script-led per-servo calibration recorder (BRINGUP Stage B / SESSION1 Section 2).

Walks the 8 channels in Session 1 order and sends only documented calibration
commands (`s <ch> 90`, `n`, `s <ch> <neutral - 20>`, `s <ch> <neutral + 20>`)
to an injected transport, or to nano_serial_mock.MockNano from the CLI. It
records the channel, commands/replies and user-observed direction, offset and
safe min/max range notes in calibration.json, saving after each step so a run
can be resumed.

Never sends `g`, opens a serial port, flashes, moves servos, or computes
offsets, safe-range limits or acceptance. Direction uses the documented +1/-1
(or unknown); offset and range notes stay free text or unknown because
BRINGUP/SESSION1 do not specify an offset calculation or numeric range.

The CLI always uses nano_serial_mock.MockNano, and records carry
`"transport": "mock"`. Replies such as `set`, `neutral` and `ok` come from the
mock and are not hardware confirmation. A wrong direction, offset or range can
only be corrected by hand-editing calibration.json.

Usage:
    python3 tools/servo_calibration_recorder.py [--dir DIR]          # run / resume
    python3 tools/servo_calibration_recorder.py [--dir DIR] --check  # report only
"""
import argparse
import json
import os
import sys
from pathlib import Path
from tempfile import NamedTemporaryFile

from nano_serial_mock import HELP, MockNano

SCHEMA = "servo-calibration-record/1"
TRANSPORT = "mock"
RECORD_FILE = "calibration.json"
# Session 1 Section 2 order: leg, joint, PCA9685 channel, documented neutral command.
JOINTS = (
    ("FL", "hip", 0, 56.5), ("FL", "knee", 1, 125.8),
    ("FR", "hip", 2, 56.5), ("FR", "knee", 3, 125.8),
    ("RL", "hip", 4, 56.5), ("RL", "knee", 5, 125.8),
    ("RR", "hip", 6, 56.5), ("RR", "knee", 7, 125.8),
)
SWEEP_DEG = 20.0  # BRINGUP Stage B step 4 / SESSION1 Section 2
COMMAND_STEPS = ("center", "neutral", "sweep_low", "sweep_high")
PROMPT_STEPS = ("horn_fit", "direction", "offset", "safe_range")
_SKIP = object()


class Quit(Exception):
    pass


def _deg(value):
    return f"{value:g}"


def _steps(ch, neutral):
    return (
        ("center", f"s {ch} 90", "set"),
        ("horn_fit", None, None),
        ("neutral", "n", "neutral"),
        ("sweep_low", f"s {ch} {_deg(neutral - SWEEP_DEG)}", "set"),
        ("sweep_high", f"s {ch} {_deg(neutral + SWEEP_DEG)}", "set"),
        ("direction", None, None),
        ("offset", None, None),
        ("safe_range", None, None),
    )


CALIBRATION_COMMANDS = frozenset(
    command for _, _, ch, neutral in JOINTS
    for _, command, _ in _steps(ch, neutral) if command is not None
)


def _send(transport, command, expected):
    """Send one documented command; return (status, reply_bytes)."""
    if command not in CALIBRATION_COMMANDS:
        raise ValueError(f"refusing non-calibration command: {command!r}")
    data = (command + "\n").encode("ascii")
    if transport.write(data) != len(data):
        raise OSError("short command write")
    reply = transport.readline()
    expected_bytes = expected.encode("ascii")
    if reply in (expected_bytes + b"\r\n", expected_bytes + b"\n"):
        return "ok", reply
    return ("unexpected" if reply.endswith(b"\n") else "timeout"), reply


def _done(rec, step):
    if step in COMMAND_STEPS:
        return rec.get("commands", {}).get(step, {}).get("status") == "ok"
    if step == "horn_fit":
        return rec.get("horn_fit") is True
    return rec.get(step) is not None


def _write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = None
    try:
        with NamedTemporaryFile(mode="w", encoding="utf-8", delete=False,
                                dir=path.parent, prefix=path.name + ".", suffix=".tmp") as file:
            tmp = Path(file.name)
            json.dump(data, file, indent=2)
            file.write("\n")
        os.replace(tmp, path)
        tmp = None
    finally:
        if tmp is not None:
            tmp.unlink(missing_ok=True)


class Record:
    def __init__(self, directory):
        self.dir = Path(directory)
        self.path = self.dir / RECORD_FILE
        self.data = {"schema": SCHEMA, "transport": TRANSPORT, "channels": {}}
        try:
            self.path.stat()
        except FileNotFoundError:
            pass
        else:
            def unique_object(pairs):
                result = {}
                for key, value in pairs:
                    if key in result:
                        raise ValueError(f"failed to load {self.path}: duplicate JSON key {key!r}")
                    result[key] = value
                return result

            try:
                data = json.loads(self.path.read_text(encoding="utf-8"), object_pairs_hook=unique_object)
            except (OSError, UnicodeDecodeError, json.JSONDecodeError, RecursionError) as exc:
                raise ValueError(f"failed to load {self.path}: {exc}") from exc
            if (not isinstance(data, dict) or data.get("schema") != SCHEMA
                    or not isinstance(data.get("channels"), dict)):
                raise ValueError(f"{self.path} is not a calibration record file")
            if data.get("transport", TRANSPORT) != TRANSPORT:
                raise ValueError(f"{self.path} has a non-mock transport label")
            for key, rec in data["channels"].items():
                if not isinstance(rec, dict) or not isinstance(rec.get("commands", {}), dict):
                    raise ValueError(f"{self.path} has an invalid channel record: {key}")
                for step, entry in rec.get("commands", {}).items():
                    if (step not in COMMAND_STEPS or not isinstance(entry, dict)
                            or not all(isinstance(entry.get(field), str)
                                       for field in ("command", "expected", "reply", "status"))):
                        raise ValueError(f"{self.path} has an invalid command entry: {key}:{step}")
            data.setdefault("transport", TRANSPORT)
            self.data = data

    def ensure(self, key, ch, leg, joint):
        channels = self.data["channels"]
        if key not in channels:
            channels[key] = {"channel": ch, "leg": leg, "joint": joint, "commands": {},
                             "horn_fit": False, "direction": None, "offset": None,
                             "safe_range": None}
        return channels[key]

    def save(self):
        _write_json(self.path, self.data)

    def missing(self):
        out = []
        for leg, joint, _, _ in JOINTS:
            key = f"{leg}_{joint}"
            rec = self.data["channels"].get(key)
            out += [f"{key}:{step}" for step in COMMAND_STEPS + PROMPT_STEPS
                    if rec is None or not _done(rec, step)]
        return out

    def report(self, out):
        miss = self.missing()
        out(f"Calibration record: {self.path}")
        out("Missing: " + (", ".join(miss) if miss else "none"))
        out("No offsets, safe-range limits or acceptance were computed by this tool.")
        return not miss


def _prompt(label, key, ch, joint, input_fn, out):
    if label == "horn_fit":
        text = f"[{key} ch{ch}] Fit horn/link on the spline near reference neutral; press Enter when ready: "
    elif label == "direction":
        text = f"[{key} ch{ch}] Observed direction vs model (+1, -1, or unknown): "
    elif label == "offset":
        text = f"[{key} ch{ch}] Observed offset note/error (free text; blank = unknown): "
    else:
        text = f"[{key} ch{ch}] Observed safe min/max angle range (free text; blank = unknown): "
    while True:
        try:
            answer = input_fn(text).strip()
        except (EOFError, KeyboardInterrupt):
            raise Quit from None
        low = answer.lower()
        if low in ("q", "quit"):
            raise Quit
        if low == "skip":
            return _SKIP
        if label == "horn_fit":
            if answer == "" or low in ("y", "yes", "ready", "ok", "done"):
                return True
            out("  rejected: press Enter when horn/link is fitted (or skip/quit)")
        elif label == "direction":
            if low in ("", "unknown", "?"):
                return "unknown"
            if low in ("+1", "1"):
                return "+1"
            if low == "-1":
                return "-1"
            out("  rejected: enter +1, -1, or unknown")
        else:
            return answer or "unknown"


def run(directory, transport, input_fn=input, out=print):
    """Prompt/send through one run.

    Returns 0 complete, 2 incomplete (skip/quit/EOF), 1 error, and 130 when the
    transport raises KeyboardInterrupt.
    """
    rec = Record(directory)
    rec.dir.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(mode="w", encoding="utf-8", buffering=1, delete=False,
                            dir=rec.dir, prefix="calibration_mock_", suffix=".jsonl") as log:
        out(f"Transcript: {log.name}")
        reply, out_error = b"", ""
        try:
            reply = transport.readline()
            status = "ok" if reply in (HELP.encode() + b"\r\n", HELP.encode() + b"\n") else (
                "unexpected" if reply.endswith(b"\n") else "timeout")
        except TimeoutError:
            status = "timeout"
        except KeyboardInterrupt:
            status = "interrupted"
        except OSError as exc:
            status, out_error = "transport_error", str(exc)
        row = {"channel": None, "step": "startup", "command": None, "expected": HELP,
               "transport": TRANSPORT, "reply": reply.decode("latin-1"), "status": status}
        if out_error:
            row["error"] = out_error
        log.write(json.dumps(row) + "\n")
        if status != "ok":
            out(f"startup (boot banner): {status}")
            return 130 if status == "interrupted" else 1

        for leg, joint, ch, neutral in JOINTS:
            key = f"{leg}_{joint}"
            chan = rec.data["channels"].get(key)
            for step, command, expected in _steps(ch, neutral):
                if chan is not None and _done(chan, step):
                    continue
                if chan is None:
                    chan = rec.ensure(key, ch, leg, joint)
                if command is not None:
                    try:
                        status, reply = _send(transport, command, expected)
                        error = ""
                    except KeyboardInterrupt:
                        status, reply, error = "interrupted", b"", ""
                    except TimeoutError:
                        status, reply, error = "timeout", b"", ""
                    except OSError as exc:
                        status, reply, error = "transport_error", b"", str(exc)
                    row = {"channel": key, "channel_number": ch, "step": step,
                           "command": command, "expected": expected,
                           "reply": reply.decode("latin-1"), "status": status}
                    if error:
                        row["error"] = error
                    log.write(json.dumps(row) + "\n")
                    if status != "ok":
                        out(f"{key} ({command}): {status}")
                        return 130 if status == "interrupted" else 1
                    chan.setdefault("commands", {})[step] = {
                        "command": command, "expected": expected,
                        "reply": reply.decode("latin-1"), "status": "ok"}
                    rec.save()
                else:
                    try:
                        value = _prompt(step, key, ch, joint, input_fn, out)
                    except Quit:
                        out("Stopped; progress saved. Run the same command to resume.")
                        return 2
                    if value is _SKIP:
                        out(f"Skipped {key}; remaining steps left for later.")
                        break
                    chan[step] = value
                    rec.save()
    return 0 if rec.report(out) else 2


def main(argv=None, input_fn=input, out=print):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--dir", default="calibration_record", help="record directory")
    ap.add_argument("--check", action="store_true", help="report missing steps without prompting")
    args = ap.parse_args(argv)
    try:
        if args.check:
            return 0 if Record(args.dir).report(out) else 2
        return run(args.dir, MockNano(), input_fn, out)
    except (OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
