#!/usr/bin/env python3
"""Re-emit the command sequence from a versioned HILS JSONL log deterministically.

The log is validated before anything is written. Commands are emitted in log
order, one per line, without sleeping on timestamps and without applying or
simulating recorded fault markers. Use `--check` to validate without output.

    python3 tools/hils_log_replay.py LOG.jsonl [--output FILE] [--check]

`LOG.jsonl` may be `-` to read standard input. Exit code is 0 on success and 1
on an unreadable or invalid log. See docs/HILS_LOG_REPLAY.md.
"""
import argparse
from pathlib import Path
import sys

from hils_log import LogError, load_log, parse_jsonl, replay_to_stream


def run(source, out=None, *, check=False, text=None):
    records = parse_jsonl(text) if text is not None else load_log(source)
    if check:
        return 0
    if isinstance(out, (str, Path)):
        with open(out, "w", encoding="utf-8", newline="\n") as handle:
            replay_to_stream(records, handle)
    else:
        replay_to_stream(records, sys.stdout if out is None else out)
    return 0


def _read_stdin():
    if hasattr(sys.stdin, "buffer"):
        return sys.stdin.buffer.read().decode("utf-8")
    return sys.stdin.read()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("log", help="HILS JSONL log path, or - for stdin")
    parser.add_argument("-o", "--output", help="write commands to FILE instead of stdout")
    parser.add_argument("--check", action="store_true",
                        help="validate the log only; emit no commands")
    args = parser.parse_args(argv)
    target = args.log
    try:
        if args.log == "-":
            records = parse_jsonl(_read_stdin())
        else:
            records = load_log(args.log)
        if args.check:
            return 0
        if args.output:
            target = args.output
            with open(args.output, "w", encoding="utf-8", newline="\n") as handle:
                replay_to_stream(records, handle)
        else:
            replay_to_stream(records, sys.stdout)
        return 0
    except (LogError, OSError, UnicodeDecodeError) as exc:
        print(f"ERROR: {target}: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
