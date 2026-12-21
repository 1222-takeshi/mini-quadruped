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
import sys

from hils_log import LogError, load_log, parse_jsonl, replay_to_stream


def run(source, out, *, check=False, text=None):
    records = parse_jsonl(text) if text is not None else load_log(source)
    if not check:
        replay_to_stream(records, out)
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("log", help="HILS JSONL log path, or - for stdin")
    parser.add_argument("-o", "--output", help="write commands to FILE instead of stdout")
    parser.add_argument("--check", action="store_true",
                        help="validate the log only; emit no commands")
    args = parser.parse_args(argv)
    try:
        if args.log == "-":
            text = sys.stdin.read()
            source = "<stdin>"
        else:
            text, source = None, args.log
        if args.output:
            with open(args.output, "w", encoding="utf-8", newline="\n") as handle:
                return run(source, handle, check=args.check, text=text)
        return run(source, sys.stdout, check=args.check, text=text)
    except LogError as exc:
        print(f"{args.log}: {exc}", file=sys.stderr)
        return 1
    except (OSError, UnicodeDecodeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
