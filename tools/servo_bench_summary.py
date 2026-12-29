#!/usr/bin/env python3
"""Summarise a HILS JSONL log from a bench servo characterisation session.

Reads one canonical HILS JSONL log (tools/hils_log.py) and reports:
  - Per-channel command counts (single-channel `s <ch> <deg>` commands,
    all-channel `n`/`c` pose commands, total writes per channel, and commanded
    single-channel angles).
  - Command timing gaps between consecutive logged commands (min, max, mean,
    median, total span, largest gap, and per-step gap list).
  - Which plan capture fields are still missing (read from a companion
    `missing_data.json` from tools/session_runner.py, or evaluated against a
    session plan JSON using the HILS log's serial replies when no checklist is
    present).

Read-only and observational: modifies no files, runs no hardware commands, and
applies no numeric pass/fail thresholds.

Usage:
    python3 tools/servo_bench_summary.py session_output/hils_log.jsonl
    python3 tools/servo_bench_summary.py session_output/hils_log.jsonl --format json
    python3 tools/servo_bench_summary.py path/to/log.jsonl --plan session_plans/servo_bench.json
    python3 tools/servo_bench_summary.py path/to/log.jsonl --missing-data path/to/missing_data.json
"""

from __future__ import annotations

import argparse
import json
import math
import re
import statistics
import struct
import sys
from pathlib import Path
from typing import Any

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import hils_log as hlog  # noqa: E402
import session_runner as sr  # noqa: E402

REPO_ROOT = TOOLS_DIR.parent
DEFAULT_BENCH_PLAN = REPO_ROOT / "session_plans" / "servo_bench.json"

SERVO_COUNT = hlog.SERVO_COUNT
SERVO_USAGE_PREFIX = "usage: s "
_INT_RE = re.compile(r"[ \t\n\v\f\r]*([+-]?\d+)")
_FLOAT_RE = re.compile(
    r"[ \t\n\v\f\r]*([+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?|[+-]?(?:inf(?:inity)?|nan))",
    re.IGNORECASE,
)


class SummaryError(ValueError):
    """Invalid input to servo_bench_summary."""


def _finite_as_float(value: float) -> bool:
    try:
        return math.isfinite(struct.unpack("<f", struct.pack("<f", value))[0])
    except OverflowError:
        return False


def _parse_servo_command(line: str, reply: str | None) -> tuple[int, float] | None:
    """Parse a valid `s <ch> <deg>` firmware command; return (ch, deg) or None."""
    if not line.startswith("s"):
        return None
    if reply is not None and reply.startswith(SERVO_USAGE_PREFIX):
        return None
    args = line[1:]
    m_int = _INT_RE.match(args)
    if m_int is None:
        return None
    ch = int(m_int.group(1))
    if not 0 <= ch < SERVO_COUNT:
        return None
    m_flt = _FLOAT_RE.match(args[m_int.end() :])
    if m_flt is None:
        return None
    deg = float(m_flt.group(1))
    if not _finite_as_float(deg):
        return None
    return ch, deg


def _classify_command(line: str) -> str:
    """Classify a logged serial command line by firmware command verb."""
    if line == "i":
        return "i"
    first = line[0]
    if first in {"n", "c", "s", "g", "p", "u", "?"}:
        return first
    return "other"


def _compute_channel_and_command_counts(records: list[dict[str, Any]]) -> dict[str, Any]:
    command_counts: dict[str, int] = {
        "n": 0,
        "c": 0,
        "s": 0,
        "g": 0,
        "p": 0,
        "u": 0,
        "i": 0,
        "?": 0,
        "other": 0,
    }
    channels: dict[str, dict[str, Any]] = {
        str(ch): {
            "channel": ch,
            "single_channel_s": 0,
            "all_channel_neutral_n": 0,
            "all_channel_center_c": 0,
            "total_servo_writes": 0,
            "angles_deg": [],
        }
        for ch in range(SERVO_COUNT)
    }
    invalid_s_commands = 0
    command_records = 0
    non_command_records = 0
    fault_marker_count = 0

    for rec in records:
        faults = rec.get("faults")
        if isinstance(faults, list):
            fault_marker_count += len(faults)
        cmd = rec.get("command")
        if cmd is None:
            non_command_records += 1
            continue
        command_records += 1
        verb = _classify_command(cmd)
        command_counts[verb] += 1

        if verb == "s":
            parsed = _parse_servo_command(cmd, rec.get("reply"))
            if parsed is None:
                invalid_s_commands += 1
            else:
                ch, deg = parsed
                entry = channels[str(ch)]
                entry["single_channel_s"] += 1
                entry["total_servo_writes"] += 1
                entry["angles_deg"].append(deg)
        elif verb == "n":
            for ch in range(SERVO_COUNT):
                entry = channels[str(ch)]
                entry["all_channel_neutral_n"] += 1
                entry["total_servo_writes"] += 1
        elif verb == "c":
            for ch in range(SERVO_COUNT):
                entry = channels[str(ch)]
                entry["all_channel_center_c"] += 1
                entry["total_servo_writes"] += 1

    active_single_channels = [
        ch for ch in range(SERVO_COUNT) if channels[str(ch)]["single_channel_s"] > 0
    ]

    return {
        "record_count": len(records),
        "command_record_count": command_records,
        "non_command_record_count": non_command_records,
        "fault_marker_count": fault_marker_count,
        "command_counts": command_counts,
        "invalid_s_commands": invalid_s_commands,
        "active_single_channels": active_single_channels,
        "per_channel": channels,
    }


def _compute_timing_gaps(records: list[dict[str, Any]]) -> dict[str, Any]:
    cmd_records = [rec for rec in records if rec.get("command") is not None]
    if not cmd_records:
        return {
            "command_count": 0,
            "gap_count": 0,
            "total_command_span_ms": None,
            "min_ms": None,
            "max_ms": None,
            "mean_ms": None,
            "median_ms": None,
            "max_gap": None,
            "gaps": [],
        }

    if len(cmd_records) == 1:
        return {
            "command_count": 1,
            "gap_count": 0,
            "total_command_span_ms": 0.0,
            "min_ms": None,
            "max_ms": None,
            "mean_ms": None,
            "median_ms": None,
            "max_gap": None,
            "gaps": [],
        }

    gaps: list[dict[str, Any]] = []
    gap_values: list[float] = []
    for prev, curr in zip(cmd_records, cmd_records[1:]):
        delta = float(curr["timestamp_ms"] - prev["timestamp_ms"])
        gap_values.append(delta)
        gaps.append(
            {
                "from_seq": prev["seq"],
                "to_seq": curr["seq"],
                "from_command": prev["command"],
                "to_command": curr["command"],
                "from_timestamp_ms": prev["timestamp_ms"],
                "to_timestamp_ms": curr["timestamp_ms"],
                "gap_ms": delta,
            }
        )

    max_gap = max(gaps, key=lambda g: g["gap_ms"])
    total_span = float(cmd_records[-1]["timestamp_ms"] - cmd_records[0]["timestamp_ms"])
    return {
        "command_count": len(cmd_records),
        "gap_count": len(gaps),
        "total_command_span_ms": total_span,
        "min_ms": min(gap_values),
        "max_ms": max(gap_values),
        "mean_ms": statistics.fmean(gap_values),
        "median_ms": float(statistics.median(gap_values)),
        "max_gap": dict(max_gap),
        "gaps": gaps,
    }


def _load_missing_data_checklist(path: Path) -> dict[str, Any]:
    try:
        raw = path.read_text(encoding="utf-8")
    except (OSError, UnicodeError) as exc:
        raise SummaryError(f"{path}: unable to read missing_data.json ({exc})") from exc
    try:
        data = json.loads(
            raw,
            object_pairs_hook=hlog.unique_object,
            parse_constant=hlog.reject_constant,
        )
    except (json.JSONDecodeError, hlog.LogError) as exc:
        raise SummaryError(f"{path}: invalid missing_data.json ({exc})") from exc

    if not isinstance(data, dict):
        raise SummaryError(f"{path}: missing_data.json root must be a JSON object")
    items = data.get("items")
    if not isinstance(items, list):
        raise SummaryError(f"{path}: missing_data.json must contain an 'items' list")

    captured_fields: list[dict[str, Any]] = []
    missing_fields: list[dict[str, Any]] = []
    for idx, item in enumerate(items):
        if not isinstance(item, dict):
            raise SummaryError(f"{path}: items[{idx}] must be an object")
        key = item.get("key")
        status = item.get("status")
        if not isinstance(key, str) or not key.strip():
            raise SummaryError(f"{path}: items[{idx}].key must be a non-empty string")
        if status not in {"captured", "missing"}:
            raise SummaryError(
                f"{path}: items[{idx}].status must be 'captured' or 'missing'"
            )
        if status == "captured":
            captured_fields.append(
                {
                    "key": key,
                    "source": item.get("source"),
                    "value": item.get("value"),
                    "provenance": item.get("provenance"),
                    "simulated": item.get("simulated"),
                }
            )
        else:
            missing_fields.append(
                {
                    "key": key,
                    "source": item.get("source"),
                    "description": item.get("description", ""),
                    "reason": item.get("reason", "not captured"),
                }
            )

    return {
        "source_kind": "missing_data_json",
        "source_path": str(path),
        "plan_name": data.get("plan_name"),
        "required_total": len(items),
        "captured_count": len(captured_fields),
        "missing_count": len(missing_fields),
        "captured_keys": [entry["key"] for entry in captured_fields],
        "missing_keys": [entry["key"] for entry in missing_fields],
        "captured_fields": captured_fields,
        "missing_fields": missing_fields,
    }


def _evaluate_captures_from_plan(
    records: list[dict[str, Any]],
    plan_path: Path,
) -> dict[str, Any]:
    try:
        plan = sr.load_plan(plan_path)
    except sr.PlanError as exc:
        raise SummaryError(f"invalid session plan {plan_path}: {exc}") from exc

    cmd_records = [rec for rec in records if rec.get("command") is not None]
    serial_captures: dict[str, dict[str, Any]] = {}
    cursor = 0

    for stage in plan.get("stages", []):
        if stage.get("type") != "serial_commands":
            continue
        stage_id = stage["id"]
        for step in stage.get("steps", []):
            expected_cmd = step["command"]
            pattern = re.compile(step["expected_pattern"])
            matched_idx: int | None = None
            matched_re: re.Match[str] | None = None
            for idx in range(cursor, len(cmd_records)):
                rec = cmd_records[idx]
                if rec["command"] != expected_cmd:
                    continue
                reply = rec.get("reply")
                if reply is None:
                    continue
                m = pattern.search(reply)
                if m is not None:
                    matched_idx = idx
                    matched_re = m
                    break
            if matched_idx is None or matched_re is None:
                continue
            rec = cmd_records[matched_idx]
            cursor = matched_idx + 1
            for group_key, group_val in matched_re.groupdict().items():
                if group_val is not None and group_val != "":
                    serial_captures[group_key] = {
                        "value": group_val,
                        "stage_id": stage_id,
                        "step_id": step["id"],
                        "seq": rec["seq"],
                    }
            if step.get("capture_as"):
                serial_captures[step["capture_as"]] = {
                    "value": rec["reply"],
                    "stage_id": stage_id,
                    "step_id": step["id"],
                    "seq": rec["seq"],
                }

    captured_fields: list[dict[str, Any]] = []
    missing_fields: list[dict[str, Any]] = []
    for req in plan.get("required_fields", []):
        key = req["key"]
        req_source = req["source"]
        if req_source == "serial_capture" and key in serial_captures:
            info = serial_captures[key]
            captured_fields.append(
                {
                    "key": key,
                    "source": req_source,
                    "value": info["value"],
                    "provenance": "hils_log_reply",
                    "simulated": None,
                }
            )
        else:
            if req_source == "serial_capture":
                reason = "matching command/reply not found in HILS log"
            else:
                reason = (
                    "not recorded in HILS log alone "
                    "(provide session_runner missing_data.json for operator observations)"
                )
            missing_fields.append(
                {
                    "key": key,
                    "source": req_source,
                    "description": req["description"],
                    "reason": reason,
                }
            )

    return {
        "source_kind": "plan_hils_only",
        "source_path": str(plan_path),
        "plan_name": plan["name"],
        "required_total": len(plan.get("required_fields", [])),
        "captured_count": len(captured_fields),
        "missing_count": len(missing_fields),
        "captured_keys": [entry["key"] for entry in captured_fields],
        "missing_keys": [entry["key"] for entry in missing_fields],
        "captured_fields": captured_fields,
        "missing_fields": missing_fields,
    }


def summarise_hils_log(
    log_path: Path | str,
    *,
    missing_data_path: Path | str | None = None,
    plan_path: Path | str | None = None,
) -> dict[str, Any]:
    """Load and summarise a HILS JSONL log and its capture field status."""
    resolved_log = Path(log_path)
    try:
        records = hlog.load_log(resolved_log)
    except (OSError, UnicodeDecodeError, hlog.LogError) as exc:
        raise SummaryError(f"{resolved_log}: {exc}") from exc

    sources = sorted({rec["source"] for rec in records})
    counts = _compute_channel_and_command_counts(records)
    timing = _compute_timing_gaps(records)

    if missing_data_path is not None:
        captures = _load_missing_data_checklist(Path(missing_data_path))
    elif plan_path is not None:
        captures = _evaluate_captures_from_plan(records, Path(plan_path))
    else:
        sibling_checklist = resolved_log.parent / "missing_data.json"
        if sibling_checklist.is_file():
            captures = _load_missing_data_checklist(sibling_checklist)
        else:
            captures = _evaluate_captures_from_plan(records, DEFAULT_BENCH_PLAN)

    return {
        "schema": "servo-bench-summary",
        "schema_version": 1,
        "log_path": str(resolved_log),
        "log_sources": sources,
        "counts": counts,
        "timing_gaps": timing,
        "captures": captures,
        "notes": _build_notes(sources, captures, records, timing),
    }


MOCK_SOURCE = "nano_serial_mock"


def _fmt_gap(value: float) -> str:
    return f"{int(value)}" if value == int(value) else f"{value:g}"


def _clock_note(timing: dict[str, Any]) -> str:
    if not timing["gap_count"]:
        return "no command gaps are present, so the log carries no clock evidence."
    lo, hi = timing["min_ms"], timing["max_ms"]
    if lo == hi:
        return (
            f"observed command gaps are uniform at {_fmt_gap(lo)} ms "
            f"({timing['gap_count']} gaps), consistent with a fixed synthetic clock step."
        )
    return (
        f"observed command gaps vary from {_fmt_gap(lo)} to {_fmt_gap(hi)} ms "
        f"({timing['gap_count']} gaps), so the clock is not a uniform step."
    )


def _pca_note(records: list[dict[str, Any]]) -> str:
    snaps = [rec["pca9685"] for rec in records if rec.get("pca9685") is not None]
    if not snaps:
        return "no pca9685 status snapshots are recorded, so controller health is unknown."
    boots = sorted({snap["boot"] for snap in snaps})
    worst = max(snaps, key=lambda snap: snap["write_failures"])
    max_failures = worst["write_failures"]
    if max_failures > 0 or boots != ["present"]:
        return (
            f"recorded PCA9685 status shows a fault or unverified controller: "
            f"boot={'/'.join(boots)}, max write_failures={max_failures}"
            + (f" (last_channel={worst['last_channel']})" if max_failures > 0 else "")
            + f" across {len(snaps)} snapshots."
        )
    return (
        f"all {len(snaps)} recorded PCA9685 snapshots report boot=present "
        "write_failures=0."
    )


def _build_notes(
    sources: list[str],
    captures: dict[str, Any],
    records: list[dict[str, Any]],
    timing: dict[str, Any],
) -> list[str]:
    """Interpretation notes so dry-run artefacts are not read as bench results."""
    notes: list[str] = []
    if MOCK_SOURCE in sources:
        notes.append(
            "DRY-RUN LOG (source nano_serial_mock): all data is simulated, not bench "
            "evidence; command gaps say nothing about real timing or servo settling, "
            "and operator pauses are not represented."
        )
        notes.append("DRY-RUN LOG: clock: " + _clock_note(timing))
        notes.append(
            "DRY-RUN LOG: PCA9685 (mock replies, not hardware): " + _pca_note(records)
        )
    notes.append(
        "`n`/`c` command all 8 channels, so every channel's total_writes includes "
        "them; only channels with `s` commands were individually targeted."
    )
    if any(f.get("simulated") for f in captures["captured_fields"]):
        notes.append("Captured values marked [simulated] came from the mock, not hardware.")
    return notes


def _fmt_ms(value: float | None) -> str:
    if value is None:
        return "n/a"
    return f"{value:.2f} ms" if value != int(value) else f"{int(value)} ms"


def format_text(summary: dict[str, Any]) -> str:
    """Render a deterministic plain-text summary (observational, no pass/fail)."""
    counts = summary["counts"]
    timing = summary["timing_gaps"]
    captures = summary["captures"]

    lines: list[str] = [
        f"Servo Bench HILS Summary: {summary['log_path']}",
        f"Log sources: {', '.join(summary['log_sources'])}",
        (
            f"Records: {counts['record_count']} total "
            f"({counts['command_record_count']} command, "
            f"{counts['non_command_record_count']} non-command, "
            f"{counts['fault_marker_count']} fault markers)"
        ),
        "",
        "Command counts by verb:",
    ]
    cmd_parts = [
        f"{verb}={count}"
        for verb, count in counts["command_counts"].items()
        if count > 0
    ]
    lines.append("  " + (", ".join(cmd_parts) if cmd_parts else "none"))
    if counts["invalid_s_commands"]:
        lines.append(f"  invalid/rejected `s` commands: {counts['invalid_s_commands']}")

    lines.extend(["", "Per-channel command counts (ch 0-7):"])
    for ch in range(SERVO_COUNT):
        entry = counts["per_channel"][str(ch)]
        angle_note = ""
        if entry["angles_deg"]:
            angles_str = ", ".join(f"{deg:g}" for deg in entry["angles_deg"])
            angle_note = f" | s angles (deg): [{angles_str}]"
        lines.append(
            f"  ch {ch}: s={entry['single_channel_s']}, "
            f"n={entry['all_channel_neutral_n']}, "
            f"c={entry['all_channel_center_c']}, "
            f"total_writes={entry['total_servo_writes']}{angle_note}"
        )
    active = counts["active_single_channels"]
    lines.append(
        "  active single-channel targets (`s`): "
        + (", ".join(f"ch {ch}" for ch in active) if active else "none")
    )

    lines.extend(["", "Command timing gaps:"])
    if timing["gap_count"] == 0:
        lines.append(
            f"  commands={timing['command_count']} (fewer than 2 commands; no inter-command gaps)"
        )
    else:
        max_gap = timing["max_gap"]
        lines.extend(
            [
                f"  commands={timing['command_count']}, gaps={timing['gap_count']}, "
                f"span={_fmt_ms(timing['total_command_span_ms'])}",
                f"  min={_fmt_ms(timing['min_ms'])}, "
                f"median={_fmt_ms(timing['median_ms'])}, "
                f"mean={_fmt_ms(timing['mean_ms'])}, "
                f"max={_fmt_ms(timing['max_ms'])}",
                f"  largest gap: {_fmt_ms(max_gap['gap_ms'])} "
                f"(seq {max_gap['from_seq']} `{max_gap['from_command']}` -> "
                f"seq {max_gap['to_seq']} `{max_gap['to_command']}`)",
            ]
        )

    lines.extend(
        [
            "",
            f"Capture fields ({captures['captured_count']}/{captures['required_total']} captured, "
            f"{captures['missing_count']} missing; source={captures['source_kind']} "
            f"from {captures['source_path']}):",
        ]
    )
    if captures["missing_fields"]:
        lines.append("  Missing:")
        for item in captures["missing_fields"]:
            src = item.get("source") or "unknown"
            lines.append(f"    - {item['key']} ({src}): {item['reason']}")
    else:
        lines.append("  Missing: none")

    if captures["captured_fields"]:
        lines.append("  Captured:")
        for item in captures["captured_fields"]:
            src = item.get("source") or "unknown"
            tag = " [simulated]" if item.get("simulated") else ""
            lines.append(f"    - {item['key']} ({src}) = {item['value']!r}{tag}")

    if summary.get("notes"):
        lines.extend(["", "Notes:"])
        lines.extend(f"  - {note}" for note in summary["notes"])

    return "\n".join(lines) + "\n"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Summarise a bench servo characterisation HILS JSONL log: "
            "per-channel command counts, command timing gaps, and missing capture fields."
        ),
        allow_abbrev=False,
    )
    parser.add_argument("log", type=Path, help="Path to HILS JSONL log file.")
    parser.add_argument(
        "--missing-data",
        type=Path,
        default=None,
        help="Optional path to session_runner missing_data.json checklist.",
    )
    parser.add_argument(
        "--plan",
        type=Path,
        default=None,
        help=(
            "Optional path to session plan JSON (used when --missing-data is omitted; "
            "defaults to sibling missing_data.json if present, else session_plans/servo_bench.json)."
        ),
    )
    parser.add_argument(
        "--format",
        choices=("text", "json"),
        default="text",
        help="Output format (default: text).",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.missing_data is not None and args.plan is not None:
        print(
            "ERROR: pass at most one of --missing-data or --plan",
            file=sys.stderr,
        )
        return 2
    try:
        summary = summarise_hils_log(
            args.log,
            missing_data_path=args.missing_data,
            plan_path=args.plan,
        )
    except SummaryError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    if args.format == "json":
        print(json.dumps(summary, indent=2, ensure_ascii=True, allow_nan=False))
    else:
        sys.stdout.write(format_text(summary))
    return 0


if __name__ == "__main__":
    sys.exit(main())
