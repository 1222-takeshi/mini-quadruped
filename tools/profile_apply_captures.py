#!/usr/bin/env python3
"""Apply physical captures to unmeasured slots of the individual profile (R8).

From the repository root, run:
    python3 tools/profile_apply_captures.py session_out/missing_data.json
    python3 tools/profile_apply_captures.py measurements.txt --date 2026-01-31
    python3 tools/profile_apply_captures.py captures.json --profile my.json --dry-run

Inputs (auto-detected by content):
  * session runner ``missing_data.json`` -- only items with status "captured"
    are considered.
  * a simple ``key=value`` text file (one per line, ``#`` comments allowed);
    values are treated as operator-typed physical measurements.

Rules:
  * A key maps to ``geometry.measured.<key>``, or is a full dotted profile path.
    Keys with no matching profile slot (e.g. serial/operator-note fields such as
    ``pca9685_boot_status``) are ignored and reported.
  * A slot is set to the value, status ``measured``, provenance from the capture
    source, and ``recorded_at`` date (--date, default today).
  * Already-measured slots are refused unless --force.
  * Simulated or serial-sourced values are refused for physical slots. Only
    source ``physical_action`` / provenance ``operator_input`` / simulated=false
    (or a plain key=value file) is accepted.
  * Any refusal or validation failure aborts the whole run; the profile file is
    written only after validation passes (temp file + atomic rename).
  * The whole load -> check -> write sequence runs under an exclusive advisory
    lock (``<profile>.lock``), so concurrent runs are serialized and the later
    one re-reads the profile the earlier one wrote.

Exit codes: 0 applied (or nothing to apply), 1 refused/invalid, 2 usage/IO.
"""

from __future__ import annotations

import argparse
import contextlib
import copy
import datetime as dt
import fcntl
import json
import os
import sys
import tempfile
from pathlib import Path
from typing import Any

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import profile_loader as pl  # noqa: E402

ACCEPTED_CAPTURE_SOURCE = "physical_action"
ACCEPTED_CAPTURE_PROVENANCE = "operator_input"


class ApplyError(Exception):
    """Raised when captures cannot be applied; carries a list of messages."""

    def __init__(self, messages: list[str]):
        super().__init__("; ".join(messages))
        self.messages = messages


def parse_keyvalue(text: str) -> dict[str, str]:
    out: dict[str, str] = {}
    for lineno, raw in enumerate(text.splitlines(), 1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if "=" not in line:
            raise ApplyError([f"line {lineno}: expected key=value, got {raw!r}"])
        key, _, val = line.partition("=")
        key, val = key.strip(), val.strip()
        if not key or not val:
            raise ApplyError([f"line {lineno}: empty key or value in {raw!r}"])
        if key in out:
            raise ApplyError([f"line {lineno}: duplicate key {key!r}"])
        out[key] = val
    return out


def load_captures(path: Path) -> list[dict[str, Any]]:
    """Return normalised capture entries: key, value, source, provenance, simulated, origin."""
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as exc:
        raise ApplyError([f"cannot read {path}: {exc}"]) from exc

    if text.lstrip().startswith("{"):
        try:
            data = json.loads(text)
        except json.JSONDecodeError as exc:
            raise ApplyError([f"{path}: invalid JSON: {exc}"]) from exc
        items = data.get("items") if isinstance(data, dict) else None
        if not isinstance(items, list):
            raise ApplyError([f"{path}: expected session runner missing_data JSON with 'items'"])
        plan = data.get("plan_name", "unknown_plan")
        entries = []
        for item in items:
            if not isinstance(item, dict) or item.get("status") != "captured":
                continue
            stage = item.get("captured_in_stage")
            step = item.get("captured_in_step")
            entries.append(
                {
                    "key": item.get("key"),
                    "value": item.get("value"),
                    "source": item.get("capture_source"),
                    "provenance": item.get("provenance"),
                    "simulated": item.get("simulated"),
                    "origin": f"session_runner plan {plan} stage {stage} step {step}",
                }
            )
        return entries

    return [
        {
            "key": k,
            "value": v,
            "source": ACCEPTED_CAPTURE_SOURCE,
            "provenance": ACCEPTED_CAPTURE_PROVENANCE,
            "simulated": False,
            "origin": f"operator key=value file {path.name}",
        }
        for k, v in parse_keyvalue(text).items()
    ]


def _slot_path(key: str) -> str:
    return key if "." in key else f"geometry.measured.{key}"


def _coerce(raw: Any, unit: str) -> Any:
    if unit == "text":
        return str(raw).strip()
    if isinstance(raw, bool):
        raise ValueError(f"boolean {raw!r} is not a numeric measurement")
    num = float(raw)  # ValueError on garbage
    if unit == "sign":
        if num not in (-1.0, 1.0):
            raise ValueError(f"sign must be -1 or 1, got {raw!r}")
        return int(num)
    return num


def apply_captures(
    profile: dict[str, Any],
    captures: list[dict[str, Any]],
    *,
    recorded_at: str,
    force: bool = False,
) -> tuple[dict[str, Any], list[dict[str, Any]], list[str]]:
    """Return (new_profile, applied, ignored_keys). Raises ApplyError on any refusal."""
    new = copy.deepcopy(profile)
    errors: list[str] = []
    applied: list[dict[str, Any]] = []
    ignored: list[str] = []
    seen: set[str] = set()

    for cap in captures:
        key = cap["key"]
        if not isinstance(key, str) or not key:
            errors.append(f"capture has invalid key {key!r}")
            continue
        path = _slot_path(key)
        try:
            field = pl.get_field(new, path)
        except KeyError:
            ignored.append(key)
            continue
        if key in seen:
            errors.append(f"{path}: multiple captures supplied")
            continue
        seen.add(key)

        status = field["status"]
        if status not in ("unmeasured", "measured"):
            errors.append(f"{path}: status {status!r} is not a measurable slot")
            continue
        if status == "measured" and not force:
            errors.append(
                f"{path}: already measured (value {field['value']!r}); use --force to overwrite"
            )
            continue

        if (
            cap["simulated"] is not False
            or cap["source"] != ACCEPTED_CAPTURE_SOURCE
            or cap["provenance"] != ACCEPTED_CAPTURE_PROVENANCE
        ):
            errors.append(
                f"{path}: refused capture from source={cap['source']!r} "
                f"provenance={cap['provenance']!r} simulated={cap['simulated']!r}; "
                f"physical slots require source={ACCEPTED_CAPTURE_SOURCE!r}, "
                f"provenance={ACCEPTED_CAPTURE_PROVENANCE!r}, simulated=false"
            )
            continue

        try:
            value = _coerce(cap["value"], field["unit"])
        except (TypeError, ValueError) as exc:
            errors.append(f"{path}: bad value {cap['value']!r}: {exc}")
            continue

        before = copy.deepcopy(field)
        prior_note = before["provenance"].get("note")
        field["value"] = value
        field["status"] = "measured"
        field["provenance"] = {
            "source": f"{cap['source']}/{cap['provenance']}",
            "note": f"Applied from {cap['origin']}.",
            "recorded_at": recorded_at,
        }
        applied.append(
            {"path": path, "old": before["value"], "new": value, "prior_note": prior_note}
        )

    if errors:
        raise ApplyError(errors)
    return new, applied, ignored


def remaining_unmeasured(profile: dict[str, Any]) -> list[str]:
    return [p for p, f in pl.iter_fields(profile) if f.get("status") == "unmeasured"]


def atomic_write_profile(path: Path, profile: dict[str, Any]) -> None:
    text = json.dumps(profile, indent=2, ensure_ascii=False) + "\n"
    fd, tmp = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(text)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def cad_diff(before: dict[str, float], after: dict[str, float]) -> list[str]:
    lines = []
    for key in sorted(set(before) | set(after)):
        b, a = before.get(key), after.get(key)
        if b == a:
            continue
        if b is None:
            lines.append(f"  + {key}: {a}")
        elif a is None:
            lines.append(f"  - {key}: {b}")
        else:
            lines.append(f"  ~ {key}: {b} -> {a}")
    return lines


@contextlib.contextmanager
def profile_lock(profile_path: Path):
    """Hold an exclusive flock on a sibling ``.lock`` file (blocks until acquired).

    The lock file is deliberately never deleted: removing it would let a waiter
    lock a stale inode while a new run locks a fresh one.
    """
    lock_path = profile_path.with_name(profile_path.name + ".lock")
    with open(lock_path, "a+") as lock_fh:
        fcntl.flock(lock_fh.fileno(), fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(lock_fh.fileno(), fcntl.LOCK_UN)


def run(
    captures_path: Path,
    profile_path: Path,
    *,
    recorded_at: str,
    force: bool,
    dry_run: bool,
    out=sys.stdout,
) -> int:
    try:
        lock = profile_lock(profile_path)
        lock.__enter__()
    except OSError as exc:
        print(f"ERROR: cannot lock {profile_path}: {exc}", file=sys.stderr)
        return 2
    try:
        return _run_locked(
            captures_path,
            profile_path,
            recorded_at=recorded_at,
            force=force,
            dry_run=dry_run,
            out=out,
        )
    finally:
        lock.__exit__(None, None, None)


def _run_locked(
    captures_path: Path,
    profile_path: Path,
    *,
    recorded_at: str,
    force: bool,
    dry_run: bool,
    out=sys.stdout,
) -> int:
    try:
        profile = pl.load_profile(profile_path)  # must start valid
    except (ValueError, pl.ProfileValidationError) as exc:
        print(f"ERROR: input profile invalid: {exc}", file=sys.stderr)
        return 2
    try:
        captures = load_captures(captures_path)
        new, applied, ignored = apply_captures(
            profile, captures, recorded_at=recorded_at, force=force
        )
    except ApplyError as exc:
        for msg in exc.messages:
            print(f"REFUSED: {msg}", file=sys.stderr)
        print(f"Profile {profile_path} not modified.", file=sys.stderr)
        return 1

    errors = pl.validate_profile(new)
    if errors:
        for msg in errors:
            print(f"VALIDATION FAILED: {msg}", file=sys.stderr)
        print(f"Profile {profile_path} not modified.", file=sys.stderr)
        return 1

    if applied and not dry_run:
        atomic_write_profile(profile_path, new)

    verb = "Would apply" if dry_run else "Applied"
    print(f"{verb} {len(applied)} capture(s) to {profile_path}:", file=out)
    for a in applied:
        print(f"  {a['path']}: {a['old']!r} -> {a['new']!r}", file=out)
    if ignored:
        print(f"Ignored (no matching profile slot): {', '.join(ignored)}", file=out)

    left = remaining_unmeasured(new)
    print(f"Remaining unmeasured slots ({len(left)}):", file=out)
    for p in left:
        print(f"  {p}", file=out)

    diff = cad_diff(pl.export_cad_measurements(profile), pl.export_cad_measurements(new))
    print("CAD export diff (export_cad_measurements before -> after):", file=out)
    print("\n".join(diff) if diff else "  (no change)", file=out)
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("captures", type=Path, help="missing_data.json or key=value file")
    ap.add_argument("--profile", type=Path, default=pl.DEFAULT_PROFILE_PATH)
    ap.add_argument("--date", default=dt.date.today().isoformat(), help="recorded_at YYYY-MM-DD")
    ap.add_argument("--force", action="store_true", help="overwrite already-measured slots")
    ap.add_argument("--dry-run", action="store_true", help="validate and report; do not write")
    args = ap.parse_args(argv)
    if not pl.DATE_RE.match(args.date):
        print("ERROR: --date must be YYYY-MM-DD", file=sys.stderr)
        return 2
    return run(
        args.captures,
        args.profile,
        recorded_at=args.date,
        force=args.force,
        dry_run=args.dry_run,
    )


if __name__ == "__main__":
    sys.exit(main())
