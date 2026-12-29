#!/usr/bin/env python3
"""One-command pre-session readiness check before a real hardware session.

Verifies offline (no hardware access, no serial ports, no modifications to
checked artefacts):
  1. Individual robot profile validates (reusing tools/check_profile.py).
  2. Every session plan in session_plans/ parses and validates against the
     session runner schema (reusing tools/session_runner.py).
  3. Firmware compile-size record exists, matches docs/BRINGUP.md, and is not
     older than the newest firmware source file (comparing file mtimes, and
     stating plainly when mtimes alone cannot tell).
  4. Dynamics parameters and simulation scenarios validate (reusing
     tools/check_dynamics_inputs.py).
  5. HILS log self-check passes (sample logs validate with deterministic replay
     and in-memory MockNano + HilsLogWriter round-trip succeeds).

Reports each check as `ok` or `problem` with a one-line reason and exits
non-zero if any check reports a problem.

Usage:
    python3 tools/session_preflight.py
    python3 tools/session_preflight.py --json
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime, timezone
import io
import json
import math
from pathlib import Path
import subprocess
import sys
from typing import Any, Callable
import xml.etree.ElementTree as ET

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import check_dynamics_inputs as cdi  # noqa: E402
import check_profile as cp  # noqa: E402
import hils_log as hlog  # noqa: E402
import make_urdf  # noqa: E402
import nano_serial_mock as mock  # noqa: E402
import profile_loader as pl  # noqa: E402
import session_runner as sr  # noqa: E402

REPO_ROOT = TOOLS_DIR.parent
DEFAULT_SESSION_PLANS_DIR = REPO_ROOT / "session_plans"
DEFAULT_FIRMWARE_PATH = cp.FIRMWARE_PATH
DEFAULT_BRINGUP_DOC_PATH = REPO_ROOT / "docs" / "BRINGUP.md"
DEFAULT_HILS_LOGS_DIR = REPO_ROOT / "simulation" / "logs"

FIRMWARE_SOURCE_EXTS = frozenset(
    {".ino", ".c", ".cc", ".cpp", ".cxx", ".h", ".hpp", ".hh", ".s", ".S"}
)
_SHALLOW_CHECKOUT_MTIME_TOLERANCE_S = 60.0


def _single_line(text: str) -> str:
    return " ".join(str(text).splitlines()).strip()


def _format_delta(seconds: float) -> str:
    if seconds < 1.0:
        return f"{seconds * 1000:.0f}ms"
    if seconds < 120.0:
        return f"{seconds:.1f}s"
    if seconds < 7200.0:
        return f"{seconds / 60.0:.1f}m"
    if seconds < 172800.0:
        return f"{seconds / 3600.0:.1f}h"
    return f"{seconds / 86400.0:.1f}d"


def _format_utc_date(timestamp: int) -> str:
    return datetime.fromtimestamp(timestamp, tz=timezone.utc).strftime("%Y-%m-%d")


@dataclass(frozen=True)
class CheckResult:
    name: str
    ok: bool
    reason: str

    @property
    def status(self) -> str:
        return "ok" if self.ok else "problem"

    def to_dict(self) -> dict[str, Any]:
        return {
            "check": self.name,
            "status": self.status,
            "ok": self.ok,
            "reason": _single_line(self.reason),
        }


@dataclass(frozen=True)
class PreflightConfig:
    profile: Path = pl.DEFAULT_PROFILE_PATH
    session_plans_dir: Path = DEFAULT_SESSION_PLANS_DIR
    firmware: Path = DEFAULT_FIRMWARE_PATH
    firmware_dir: Path | None = None
    bringup_doc: Path = DEFAULT_BRINGUP_DOC_PATH
    dynamics_params: Path = cdi.PARAMS
    dynamics_scenarios: Path = cdi.SCENARIOS
    urdf: Path = make_urdf.URDF_PATH
    hils_logs_dir: Path = DEFAULT_HILS_LOGS_DIR
    make_parts: Path = cp.MAKE_PARTS_PATH
    assembly_check: Path = cp.ASSEMBLY_CHECK_PATH
    leg_ik: Path = cp.LEG_IK_PATH
    gait_hpp: Path = cp.GAIT_HPP_PATH
    make_urdf_script: Path = cp.MAKE_URDF_PATH


def check_profile(config: PreflightConfig) -> CheckResult:
    """Validate individual robot profile and CAD/C++/firmware/URDF defaults."""
    try:
        profile = pl.load_profile(config.profile, validate=False)
    except (OSError, UnicodeError, ValueError) as exc:
        return CheckResult(
            "profile",
            False,
            f"unable to load profile {config.profile}: {exc}",
        )

    try:
        results = cp.check_profile_consistency(
            profile,
            make_parts_path=config.make_parts,
            assembly_check_path=config.assembly_check,
            leg_ik_path=config.leg_ik,
            gait_hpp_path=config.gait_hpp,
            firmware_path=config.firmware,
            make_urdf_path=config.make_urdf_script,
        )
    except (OSError, UnicodeError, ValueError, KeyError, TypeError, SyntaxError) as exc:
        return CheckResult("profile", False, f"profile check error: {exc}")

    failed = [msg for ok, msg in results if not ok]
    total = len(results)
    if failed:
        preview = "; ".join(failed[:2])
        suffix = f" (+{len(failed) - 2} more)" if len(failed) > 2 else ""
        return CheckResult(
            "profile",
            False,
            f"{len(failed)}/{total} profile checks failed: {preview}{suffix}",
        )
    return CheckResult(
        "profile",
        True,
        f"{total}/{total} profile checks passed ({config.profile.name})",
    )


def check_session_plans(config: PreflightConfig) -> CheckResult:
    """Parse and validate every session plan in session_plans/ against runner schema."""
    plans_dir = config.session_plans_dir
    if not plans_dir.exists() or not plans_dir.is_dir():
        return CheckResult(
            "session_plans",
            False,
            f"session plans directory not found: {plans_dir}",
        )

    try:
        plan_paths = sorted(plans_dir.glob("*.json"))
    except OSError as exc:
        return CheckResult(
            "session_plans",
            False,
            f"cannot list session plans in {plans_dir}: {exc}",
        )

    if not plan_paths:
        return CheckResult(
            "session_plans",
            False,
            f"no session plan JSON files found in {plans_dir}",
        )

    failures: list[str] = []
    for path in plan_paths:
        try:
            sr.load_plan(path)
        except (sr.PlanError, OSError, UnicodeError, ValueError) as exc:
            failures.append(f"{path.name}: {exc}")

    if failures:
        preview = "; ".join(failures[:2])
        suffix = f" (+{len(failures) - 2} more)" if len(failures) > 2 else ""
        return CheckResult(
            "session_plans",
            False,
            f"{len(failures)}/{len(plan_paths)} session plan(s) invalid: {preview}{suffix}",
        )

    names = ", ".join(path.name for path in plan_paths)
    return CheckResult(
        "session_plans",
        True,
        f"{len(plan_paths)}/{len(plan_paths)} session plan(s) valid ({names})",
    )


def _run_git(cwd: Path, *args: str) -> subprocess.CompletedProcess[str] | None:
    try:
        return subprocess.run(
            ["git", "-C", str(cwd), *args],
            capture_output=True,
            text=True,
            timeout=5,
        )
    except (OSError, subprocess.SubprocessError):
        return None


def _git_freshness_for_clean_checkout(
    record_path: Path,
    source_path: Path,
    delta_s: float,
) -> tuple[str, str] | None:
    """Resolve checkout-order mtime inversion when both files are clean in git.

    Returns None whenever filesystem mtime is authoritative (untracked files,
    temporary files outside git, or locally modified working-tree files).
    """
    rec_resolved = record_path.resolve()
    src_resolved = source_path.resolve()

    top_proc = _run_git(rec_resolved.parent, "rev-parse", "--show-toplevel")
    if top_proc is None or top_proc.returncode != 0:
        return None
    toplevel = Path(top_proc.stdout.strip()).resolve()
    try:
        rel_rec = rec_resolved.relative_to(toplevel).as_posix()
        rel_src = src_resolved.relative_to(toplevel).as_posix()
    except ValueError:
        return None

    tracked = _run_git(toplevel, "ls-files", "--error-unmatch", "--", rel_rec, rel_src)
    if tracked is None or tracked.returncode != 0:
        return None

    status = _run_git(toplevel, "status", "--porcelain", "--", rel_rec, rel_src)
    if status is None or status.returncode != 0 or status.stdout.strip():
        return None

    shallow = _run_git(toplevel, "rev-parse", "--is-shallow-repository")
    if shallow is not None and shallow.returncode == 0 and shallow.stdout.strip() == "true":
        if delta_s <= _SHALLOW_CHECKOUT_MTIME_TOLERANCE_S:
            return (
                "unknown_shallow",
                "cannot tell freshness from mtimes in a clean shallow git checkout "
                "(git checkout does not preserve mtimes)",
            )
        return None

    rec_log = _run_git(toplevel, "log", "-1", "--format=%ct", "--", rel_rec)
    src_log = _run_git(toplevel, "log", "-1", "--format=%ct", "--", rel_src)
    if (
        rec_log is None
        or src_log is None
        or rec_log.returncode != 0
        or src_log.returncode != 0
    ):
        return None

    try:
        rec_ct = int(rec_log.stdout.strip())
        src_ct = int(src_log.stdout.strip())
    except ValueError:
        return None

    if rec_ct < src_ct:
        return (
            "stale_git",
            f"size record ({record_path.name}, commit {_format_utc_date(rec_ct)}) "
            f"is older than newest firmware source "
            f"({source_path.name}, commit {_format_utc_date(src_ct)})",
        )
    return (
        "ok_git",
        f"file mtimes reflect git checkout ({record_path.name} {_format_delta(delta_s)} earlier); "
        f"git commit time is not older than {source_path.name}",
    )


def _collect_firmware_sources(firmware_path: Path, firmware_dir: Path) -> list[Path]:
    sources: list[Path] = []
    seen: set[Path] = set()
    if firmware_dir.is_dir():
        for candidate in sorted(firmware_dir.rglob("*")):
            if candidate.is_file() and candidate.suffix in FIRMWARE_SOURCE_EXTS:
                resolved = candidate.resolve()
                if resolved not in seen:
                    seen.add(resolved)
                    sources.append(candidate)
    if firmware_path.is_file():
        resolved = firmware_path.resolve()
        if resolved not in seen:
            seen.add(resolved)
            sources.append(firmware_path)
    return sources


def check_firmware_size_record(config: PreflightConfig) -> CheckResult:
    """Verify firmware compile-size record exists and is not older than firmware sources."""
    ok, detail = sr.check_preflight_firmware_compile_size(
        sr.PreflightPaths(
            firmware=config.firmware,
            bringup_doc=config.bringup_doc,
        )
    )
    if not ok:
        return CheckResult("firmware_size_record", False, detail)

    fw_dir = (
        config.firmware_dir
        if config.firmware_dir is not None
        else config.firmware.parent
    )
    if not fw_dir.exists() or not fw_dir.is_dir():
        return CheckResult(
            "firmware_size_record",
            False,
            f"firmware source directory not found: {fw_dir}",
        )

    try:
        sources = _collect_firmware_sources(config.firmware, fw_dir)
    except OSError as exc:
        return CheckResult(
            "firmware_size_record",
            False,
            f"cannot scan firmware sources in {fw_dir}: {exc}",
        )
    if not sources:
        return CheckResult(
            "firmware_size_record",
            False,
            f"no firmware source files found in {fw_dir}",
        )

    try:
        record_mtime = config.bringup_doc.stat().st_mtime
        newest_src: Path | None = None
        newest_src_mtime = -math.inf
        for src in sources:
            src_mtime = src.stat().st_mtime
            if src_mtime > newest_src_mtime:
                newest_src = src
                newest_src_mtime = src_mtime
    except OSError as exc:
        return CheckResult(
            "firmware_size_record",
            False,
            f"cannot tell freshness from file mtimes: {exc}",
        )

    if newest_src is None or not (
        math.isfinite(record_mtime)
        and math.isfinite(newest_src_mtime)
        and record_mtime > 0
        and newest_src_mtime > 0
    ):
        return CheckResult(
            "firmware_size_record",
            False,
            "cannot tell freshness: unreadable or non-positive file mtimes",
        )

    if config.bringup_doc.resolve() == newest_src.resolve():
        return CheckResult(
            "firmware_size_record",
            False,
            f"cannot tell freshness from mtime: {config.bringup_doc.name} "
            f"and {newest_src.name} are the same file",
        )

    if record_mtime > newest_src_mtime:
        return CheckResult(
            "firmware_size_record",
            True,
            f"{detail}; {config.bringup_doc.name} mtime is newer than {newest_src.name}",
        )

    if record_mtime == newest_src_mtime:
        return CheckResult(
            "firmware_size_record",
            True,
            f"{detail}; mtimes are equal ({config.bringup_doc.name} == {newest_src.name}), "
            "cannot tell edit order from mtime alone",
        )

    delta_s = newest_src_mtime - record_mtime
    git_info = _git_freshness_for_clean_checkout(
        config.bringup_doc,
        newest_src,
        delta_s,
    )
    if git_info is not None:
        kind, msg = git_info
        if kind == "stale_git":
            return CheckResult("firmware_size_record", False, msg)
        return CheckResult("firmware_size_record", True, f"{detail}; {msg}")

    return CheckResult(
        "firmware_size_record",
        False,
        f"size record ({config.bringup_doc.name}) mtime is {_format_delta(delta_s)} "
        f"older than newest firmware source ({newest_src.name})",
    )


def check_dynamics_inputs(config: PreflightConfig) -> CheckResult:
    """Validate dynamics parameters against URDF and check simulation scenarios."""
    try:
        urdf_root = ET.parse(config.urdf).getroot()
        params_data = cdi.load(config.dynamics_params)
        cdi.check_params(params_data, urdf_root)
        scenario_count = cdi.check_scenarios(config.dynamics_scenarios)
    except (
        AttributeError,
        KeyError,
        OSError,
        TypeError,
        UnicodeError,
        ValueError,
        ET.ParseError,
    ) as exc:
        return CheckResult("dynamics_inputs", False, f"dynamics inputs invalid: {exc}")

    return CheckResult(
        "dynamics_inputs",
        True,
        f"{config.dynamics_params.name} matches {config.urdf.name}; "
        f"{scenario_count} scenarios valid",
    )


def check_hils_log_self_check(config: PreflightConfig) -> CheckResult:
    """Validate sample HILS logs and run an in-memory MockNano + HilsLogWriter round-trip."""
    logs_dir = config.hils_logs_dir
    if not logs_dir.exists() or not logs_dir.is_dir():
        return CheckResult(
            "hils_log",
            False,
            f"HILS logs directory not found: {logs_dir}",
        )

    try:
        log_paths = sorted(logs_dir.glob("*.jsonl"))
    except OSError as exc:
        return CheckResult(
            "hils_log",
            False,
            f"cannot list HILS logs in {logs_dir}: {exc}",
        )

    if not log_paths:
        return CheckResult(
            "hils_log",
            False,
            f"no HILS log files (*.jsonl) found in {logs_dir}",
        )

    total_records = 0
    failures: list[str] = []
    for path in log_paths:
        try:
            records = hlog.load_log(path)
            first, second = io.StringIO(), io.StringIO()
            hlog.replay_to_stream(records, first)
            hlog.replay_to_stream(records, second)
            if first.getvalue() != second.getvalue():
                failures.append(f"{path.name}: replay output was not deterministic")
            else:
                total_records += len(records)
        except (hlog.LogError, OSError, UnicodeError, ValueError) as exc:
            failures.append(f"{path.name}: {exc}")

    if failures:
        preview = "; ".join(failures[:2])
        suffix = f" (+{len(failures) - 2} more)" if len(failures) > 2 else ""
        return CheckResult(
            "hils_log",
            False,
            f"{len(failures)}/{len(log_paths)} sample log(s) failed: {preview}{suffix}",
        )

    # In-memory round-trip with MockNano + HilsLogWriter (no disk writes, no serial ports).
    try:
        stream = io.StringIO()
        ticks = iter(range(0, 1000, 10))
        expected_cmds = ["?", "i", "n"]
        nano = mock.MockNano(timeout=0, hils_log=stream, clock=lambda: next(ticks))
        try:
            boot = nano.readline()
            if not boot.endswith(b"\n"):
                return CheckResult(
                    "hils_log",
                    False,
                    "in-memory mock self-check did not emit boot banner",
                )
            for cmd in expected_cmds:
                nano.write((cmd + "\n").encode("ascii"))
                reply = nano.readline()
                if not reply.endswith(b"\n"):
                    return CheckResult(
                        "hils_log",
                        False,
                        f"in-memory mock self-check received no reply for {cmd!r}",
                    )
        finally:
            nano.close()

        roundtrip_records = hlog.parse_jsonl(stream.getvalue())
        replayed = hlog.replay_commands(roundtrip_records)
        if replayed != expected_cmds:
            return CheckResult(
                "hils_log",
                False,
                f"in-memory round-trip replayed {replayed!r}, expected {expected_cmds!r}",
            )
        buf_a, buf_b = io.StringIO(), io.StringIO()
        hlog.replay_to_stream(roundtrip_records, buf_a)
        hlog.replay_to_stream(roundtrip_records, buf_b)
        if buf_a.getvalue() != buf_b.getvalue():
            return CheckResult(
                "hils_log",
                False,
                "in-memory round-trip replay was not deterministic",
            )
    except (hlog.LogError, OSError, UnicodeError, ValueError, RuntimeError) as exc:
        return CheckResult(
            "hils_log",
            False,
            f"in-memory HILS log round-trip failed: {exc}",
        )

    return CheckResult(
        "hils_log",
        True,
        f"{len(log_paths)} sample log(s) valid ({total_records} records) "
        "and in-memory mock round-trip passed",
    )


def run_preflight(config: PreflightConfig | None = None) -> list[CheckResult]:
    """Run all pre-session readiness checks without stopping on the first problem."""
    cfg = config or PreflightConfig()
    checks: tuple[Callable[[PreflightConfig], CheckResult], ...] = (
        check_profile,
        check_session_plans,
        check_firmware_size_record,
        check_dynamics_inputs,
        check_hils_log_self_check,
    )
    return [fn(cfg) for fn in checks]


def format_report(results: list[CheckResult]) -> str:
    """Format check results as one line per check plus a summary line."""
    lines = [
        f"{result.status:8} {result.name}: {_single_line(result.reason)}"
        for result in results
    ]
    passed = sum(1 for r in results if r.ok)
    problems = len(results) - passed
    if problems == 0:
        lines.append(f"Summary: ok ({passed}/{len(results)} checks passed)")
    else:
        noun = "problem" if problems == 1 else "problems"
        lines.append(
            f"Summary: problem ({passed}/{len(results)} checks passed, {problems} {noun})"
        )
    return "\n".join(lines)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run offline pre-session readiness checks before a real hardware session.",
    )
    parser.add_argument(
        "--profile",
        type=Path,
        default=pl.DEFAULT_PROFILE_PATH,
        help="Path to individual robot profile JSON.",
    )
    parser.add_argument(
        "--session-plans-dir",
        type=Path,
        default=DEFAULT_SESSION_PLANS_DIR,
        help="Directory containing session plan JSON files.",
    )
    parser.add_argument(
        "--firmware",
        type=Path,
        default=DEFAULT_FIRMWARE_PATH,
        help="Path to Nano firmware .ino sketch.",
    )
    parser.add_argument(
        "--firmware-dir",
        type=Path,
        default=None,
        help="Directory of firmware source files for mtime comparison (defaults to --firmware parent).",
    )
    parser.add_argument(
        "--bringup-doc",
        type=Path,
        default=DEFAULT_BRINGUP_DOC_PATH,
        help="Path to docs/BRINGUP.md containing the Nano compile-size record.",
    )
    parser.add_argument(
        "--dynamics-params",
        type=Path,
        default=cdi.PARAMS,
        help="Path to dynamics_params.json.",
    )
    parser.add_argument(
        "--dynamics-scenarios",
        type=Path,
        default=cdi.SCENARIOS,
        help="Directory containing simulation scenario JSON files.",
    )
    parser.add_argument(
        "--urdf",
        type=Path,
        default=make_urdf.URDF_PATH,
        help="Path to mini_quadruped.urdf.",
    )
    parser.add_argument(
        "--hils-logs-dir",
        type=Path,
        default=DEFAULT_HILS_LOGS_DIR,
        help="Directory containing sample HILS JSONL logs.",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        dest="as_json",
        help="Emit machine-readable JSON output.",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    config = PreflightConfig(
        profile=args.profile,
        session_plans_dir=args.session_plans_dir,
        firmware=args.firmware,
        firmware_dir=args.firmware_dir,
        bringup_doc=args.bringup_doc,
        dynamics_params=args.dynamics_params,
        dynamics_scenarios=args.dynamics_scenarios,
        urdf=args.urdf,
        hils_logs_dir=args.hils_logs_dir,
    )
    results = run_preflight(config)
    all_ok = all(r.ok for r in results)

    if args.as_json:
        payload = {
            "status": "ok" if all_ok else "problem",
            "ok": all_ok,
            "checks": [r.to_dict() for r in results],
        }
        print(json.dumps(payload, indent=2, ensure_ascii=True))
    else:
        print(format_report(results))

    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
