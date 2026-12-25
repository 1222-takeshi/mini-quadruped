#!/usr/bin/env python3
"""Summarise a continuous-torque bench log (issue #86).

Measurement aid for use before any servo is selected. It checks data
quality and prints descriptive statistics only. It applies no acceptance
criterion, so continuous torque stays UNKNOWN
(docs/LARGE_CONTINUOUS_TORQUE.md section 6).

CSV with one header row. Required columns: time_s, temp_c, current_a, and
at least one of torque_kgcm (applied torque) or load_raw (the servo's own
load feedback, unit depends on the servo). No unit conversion is done, so
any other column name is an error. Lines starting with '#' are metadata
('# key: value'); '# mode: hold' or '# mode: cycle' picks the summary.

    python3 tools/torque_thermal_log.py LOG.csv [--gap-factor 2] [--tail 0.1]

Exit code 0 when a summary was printed (missing or invalid cells and time
faults are reported, not fatal); 1 when the file cannot be summarised.
"""
import argparse
import csv
import math
import statistics
import sys

REQUIRED = ("time_s", "temp_c", "current_a")
LOADS = ("torque_kgcm", "load_raw")
MODES = ("hold", "cycle")
FOOTER = (
    "Continuous torque: UNKNOWN (no acceptance criterion is defined; "
    "see docs/LARGE_CONTINUOUS_TORQUE.md section 6)",
    "Thermal feasibility: unresolved (this tool summarises data only)",
)


class LogError(ValueError):
    pass


def _cell(text):
    """(value, problem) where problem is None, 'missing' or 'invalid'."""
    text = text.strip()
    if not text:
        return None, "missing"
    try:
        value = float(text)
    except ValueError:
        return None, "invalid"
    return (value, None) if math.isfinite(value) else (None, "invalid")


def parse(text):
    """Return meta, header, rows [(line_no, {col: float|None})], problems."""
    meta, body = {}, []
    for no, line in enumerate(text.lstrip("﻿").splitlines(), 1):
        if line.startswith("#"):
            key, sep, value = line[1:].partition(":")
            if sep:
                meta[key.strip()] = value.strip()
        elif line.strip():
            body.append((no, line))
    if not body:
        raise LogError("no header row")
    header = [h.strip() for h in next(csv.reader([body[0][1]]))]
    unknown = [h for h in header if h not in REQUIRED + LOADS]
    missing = [c for c in REQUIRED if c not in header]
    if unknown or missing or len(set(header)) != len(header):
        raise LogError(f"bad header {header}: required {list(REQUIRED)} plus "
                       f"{' and/or '.join(LOADS)}; no other or repeated columns")
    if not any(c in header for c in LOADS):
        raise LogError(f"need a load column: {' or '.join(LOADS)}")
    problems = {c: {"missing": 0, "invalid": 0} for c in header}
    rows = []
    for no, line in body[1:]:
        fields = next(csv.reader([line]))
        row = {}
        for i, name in enumerate(header):
            value, problem = _cell(fields[i] if i < len(fields) else "")
            if problem:
                problems[name][problem] += 1
            row[name] = value
        rows.append((no, row))
    return meta, header, rows, problems


def _stats(values):
    n = len(values)
    return {"n": n, "mean": sum(values) / n, "min": min(values), "max": max(values),
            "rms": math.sqrt(sum(v * v for v in values) / n),
            "peak": max(abs(v) for v in values)}


def summarise(text, gap_factor=2.0, tail=0.1):
    meta, header, rows, problems = parse(text)
    mode = meta.get("mode", "")
    if mode and mode not in MODES:
        raise LogError(f"mode must be one of {MODES}, got {mode!r}")
    kept, backwards, duplicate, last = [], [], [], None
    for no, row in rows:
        t = row["time_s"]
        if t is None:
            continue
        if last is not None and t < last:
            backwards.append(no)
        elif last is not None and t == last:
            duplicate.append(no)
        else:
            kept.append(row)
            last = t
    if not kept:
        raise LogError(
            "cannot aggregate log: no valid timestamps (no row with a valid time_s)"
        )
    times = [r["time_s"] for r in kept]
    steps = [b - a for a, b in zip(times, times[1:])]
    out = [f"{k}: {v}" for k, v in sorted(meta.items())]
    out.append(f"Rows: {len(rows)} data, {len(kept)} in time order")
    for name in header:
        if any(problems[name].values()):
            p = problems[name]
            out.append(f"Cells {name}: {p['missing']} missing, {p['invalid']} invalid")
    out.append(f"Time not increasing: backwards at lines {backwards}, duplicate at lines {duplicate}")
    if steps:
        med = statistics.median(steps)
        gaps = [(a, b - a) for a, b in zip(times, times[1:]) if b - a > gap_factor * med]
        out.append(f"Duration {times[-1] - times[0]:.3f} s, step median {med:.3f} s, max {max(steps):.3f} s")
        out.append(f"Gaps over {gap_factor:g} x median step: "
                   + (", ".join(f"after {a:.3f} s ({d:.3f} s)" for a, d in gaps) or "none"))
    temps = [(r["time_s"], r["temp_c"]) for r in kept if r["temp_c"] is not None]
    if temps:
        t0, t1 = temps[0][0], temps[-1][0]
        win = [(t, c) for t, c in temps if t >= t1 - tail * (t1 - t0)]
        rate = "n/a"
        if len(win) > 1 and win[-1][0] > win[0][0]:
            mt = sum(t for t, _ in win) / len(win)
            mc = sum(c for _, c in win) / len(win)
            slope = (sum((t - mt) * (c - mc) for t, c in win)
                     / sum((t - mt) ** 2 for t, _ in win))
            rate = f"{slope * 60:.3f} C/min over last {win[-1][0] - win[0][0]:.3f} s"
        out.append(f"temp_c: start {temps[0][1]:.3f}, end {temps[-1][1]:.3f}, max "
                   f"{max(c for _, c in temps):.3f}, rise {temps[-1][1] - temps[0][1]:.3f}; "
                   f"slope {rate} (no steady-state judgement)")
    else:
        out.append("temp_c: no valid samples")
    for name in ["current_a"] + [c for c in LOADS if c in header]:
        values = [r[name] for r in kept if r[name] is not None]
        if not values:
            out.append(f"{name}: no valid samples")
            continue
        s = _stats(values)
        if name == "current_a":
            out.append(f"current_a: n {s['n']}, mean {s['mean']:.3f}, rms {s['rms']:.3f}, max {s['max']:.3f}")
            continue
        if mode != "cycle":
            out.append(f"{name} hold: n {s['n']}, mean {s['mean']:.3f}, "
                       f"min {s['min']:.3f}, max {s['max']:.3f}")
        if mode != "hold":
            out.append(f"{name} cycle: n {s['n']}, rms {s['rms']:.3f}, peak |x| {s['peak']:.3f}")
    out.append(f"Mode: {mode or 'not given (hold and cycle shown)'}; statistics are per sample, not time weighted")
    return out + list(FOOTER)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("log")
    ap.add_argument("--gap-factor", type=float, default=2.0)
    ap.add_argument("--tail", type=float, default=0.1, help="fraction of duration for the temperature slope")
    args = ap.parse_args(argv)
    try:
        with open(args.log, encoding="utf-8", newline="") as f:
            lines = summarise(f.read(), args.gap_factor, args.tail)
    except (OSError, UnicodeDecodeError, LogError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
