#!/usr/bin/env python3
"""Summarise Nano gait-tick micros() logs (docs/NANO_TICK_MEASUREMENT.md).

Pre-hardware measurement aid. It checks data quality and prints descriptive
statistics only. It applies no pass line, so Nano tick time stays UNKNOWN until
someone measures it and chooses a criterion.

CSV with one header row: seq,t_start_us,dur_us. Lines starting with '#' are
metadata ('# key: value'). Unknown columns are an error; no unit conversion.

    python3 tools/nano_tick_timing.py LOG.csv [LOG.csv ...] [--empty EMPTY.csv]

--empty is a log of back-to-back micros() calls; its median is reported next to
each log's median as the bracket overhead (not subtracted from the raw rows).
Exit code 0 when every file was summarised; 1 otherwise.
"""
import argparse
import csv
import statistics
import sys

COLUMNS = ["seq", "t_start_us", "dur_us"]
WRAP = 1 << 32
DUR_CLAMP = 65535  # the sketch stores dur as uint16
FOOTER = (
    "Nano tick time: UNKNOWN (no pass line is defined; "
    "see docs/NANO_TICK_MEASUREMENT.md section 8)"
)


class LogError(ValueError):
    pass


def load(path):
    meta, rows = {}, []
    with open(path, newline="", encoding="utf-8") as handle:
        lines = []
        for line in handle:
            if line.startswith("#"):
                key, _, value = line[1:].partition(":")
                meta[key.strip()] = value.strip()
            elif line.strip():
                lines.append(line)
    reader = csv.reader(lines)
    if next(reader, None) != COLUMNS:
        raise LogError("header must be exactly " + ",".join(COLUMNS))
    for number, row in enumerate(reader, 2):
        try:
            seq, start, dur = (int(cell) for cell in row)
        except ValueError:
            raise LogError(f"row {number}: expected three integers") from None
        if not (0 <= start < WRAP and 0 <= dur <= DUR_CLAMP):
            raise LogError(f"row {number}: value out of range")
        rows.append((seq, start, dur))
    if not rows:
        raise LogError("no data rows")
    return meta, rows


def percentile(values, q):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(q * len(ordered)))]


def describe(values):
    return (f"n={len(values)} min={min(values)} median={statistics.median(values):g} "
            f"mean={statistics.fmean(values):.1f} p95={percentile(values, 0.95)} "
            f"max={max(values)} stdev={statistics.pstdev(values):.1f}")


def summarise(path, empty_median=None):
    meta, rows = load(path)
    durs = [dur for _, _, dur in rows]
    # Start times are uint32 micros(); take differences modulo 2^32.
    spacing = [(b[1] - a[1]) % WRAP for a, b in zip(rows, rows[1:])]
    missing = sum(b[0] - a[0] - 1 for a, b in zip(rows, rows[1:]) if b[0] > a[0] + 1)
    out = [f"{path}: " + ", ".join(f"{k}={v}" for k, v in sorted(meta.items()))]
    out.append("  dur_us    " + describe(durs))
    if spacing:
        out.append("  spacing_us " + describe(spacing))
    out.append(f"  clamped={durs.count(DUR_CLAMP)} missing_seq={missing} "
               f"non_monotonic_seq={sum(b[0] <= a[0] for a, b in zip(rows, rows[1:]))}")
    if empty_median is not None:
        out.append(f"  bracket overhead (empty median) = {empty_median:g} us; "
                   f"median dur minus overhead = {statistics.median(durs) - empty_median:g} us")
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("logs", nargs="+")
    parser.add_argument("--empty")
    args = parser.parse_args(argv)
    status, empty_median, report = 0, None, []
    try:
        if args.empty:
            empty_median = statistics.median(d for _, _, d in load(args.empty)[1])
    except (OSError, LogError) as error:
        print(f"{args.empty}: {error}", file=sys.stderr)
        return 1
    for path in args.logs:
        try:
            report += summarise(path, empty_median)
        except (OSError, LogError) as error:
            print(f"{path}: {error}", file=sys.stderr)
            status = 1
    print("\n".join(report + [FOOTER]) if report else FOOTER)
    return status


if __name__ == "__main__":
    sys.exit(main())
