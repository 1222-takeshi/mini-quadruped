#!/usr/bin/env python3
"""Run the Session 1 Section 1 serial checks against a Nano mock."""
import argparse
import json
import sys
from pathlib import Path
from tempfile import NamedTemporaryFile

from nano_serial_mock import HELP, MockNano


# In runbook order, with the optional IMU omitted.
CHECKS = (
    ("startup", None, HELP),
    ("single_servo", "?", HELP),
    ("single_servo", "c", "center"),
    ("single_servo", "s 0 0", "set"),
    ("single_servo", "s 0 90", "set"),
    ("single_servo", "s 0 180", "set"),
    ("single_servo", "n", "neutral"),
    ("single_servo", "p", "no imu"),
    *(("channel_sweep", f"s {ch} {deg}", "set")
      for ch in range(8) for deg in (90, 60, 120)),
    ("all_channels", "c", "center"),
    ("all_channels", "n", "neutral"),
)


def run(directory, transport, out=print):
    """Record one run using write(bytes) and a bounded readline() on a fresh mock.

    The caller supplies the transport, with its startup banner still unread.
    Return 0 for matching replies, 1 on failure, or 130 on interruption.
    """
    Path(directory).mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(mode="w", encoding="utf-8", buffering=1, delete=False,
                            dir=directory, prefix="section1_mock_", suffix=".jsonl") as log:
        out(f"Mock transcript: {log.name}")
        for phase, command, expected in CHECKS:
            row = {"phase": phase, "command": command, "expected": expected}
            reply = b""
            expected_bytes = expected.encode("ascii")
            try:
                if command is not None:
                    data = (command + "\n").encode("ascii")
                    if transport.write(data) != len(data):
                        raise OSError("short command write")
                reply = transport.readline()
                if reply in (expected_bytes + b"\r\n", expected_bytes + b"\n"):
                    status = "ok"
                elif reply.endswith(b"\n"):
                    status = "unexpected"
                else:
                    status = "timeout"
            except TimeoutError:
                status = "timeout"
            except KeyboardInterrupt:
                status = "interrupted"
            except OSError as exc:
                status = "transport_error"
                row["error"] = str(exc)

            row.update(reply=reply.decode("latin-1"), status=status)
            log.write(json.dumps(row) + "\n")
            if status != "ok":
                out(f"{phase} ({command or 'boot banner'}): {status}")
                return 130 if status == "interrupted" else 1

    out(f"Mock serial checks passed ({len(CHECKS)} replies).")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", default="session1_record", help="transcript directory")
    args = parser.parse_args(argv)
    try:
        return run(args.dir, MockNano())
    except OSError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
