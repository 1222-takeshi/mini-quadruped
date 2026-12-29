#!/usr/bin/env python3
"""One-command session runner (R5) for dry-run rehearsal and guarded real sessions.

Executes a structured session plan JSON containing preflight checks, serial
command steps with expected reply patterns, and pauses for human physical
actions / safety confirmations.

In --dry-run mode (no hardware):
  - Runs all mandatory preflight checks (profile validity, dynamics inputs
    validity, firmware compile-size record presence) and reports each as a
    PASS/FAIL line (never silently skipped).
  - Runs serial stages against the existing Nano serial mock (tools/nano_serial_mock.py)
    recording a canonical HILS log (tools/hils_log.py).
  - Auto-acknowledges physical-action pauses without inventing real measurements.
  - Writes step-by-step transcript, HILS log, missing-data checklist, and summary.

In real serial mode:
  - Refuses to run unless BOTH --port <device> AND --i-understand-real-hardware
    are explicitly supplied.
  - Prompts the human operator only for physical actions and safety confirmations.

Usage:
    python3 tools/session_runner.py session_plans/sample_session1.json --dry-run --output-dir session_output
    python3 tools/session_runner.py session_plans/sample_session1.json --port /dev/ttyUSB0 --i-understand-real-hardware --output-dir session_output
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, TextIO

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import check_dynamics_inputs as cdi  # noqa: E402
import check_profile as cp  # noqa: E402
import hils_log as hlog  # noqa: E402
import make_urdf  # noqa: E402
import nano_serial_mock as mock  # noqa: E402
import profile_loader as pl  # noqa: E402

REPO_ROOT = TOOLS_DIR.parent
DEFAULT_OUTPUT_DIR = Path("session_output")
DEFAULT_FIRMWARE_PATH = cp.FIRMWARE_PATH
DEFAULT_BRINGUP_DOC_PATH = REPO_ROOT / "docs" / "BRINGUP.md"

PLAN_SCHEMA = "session-plan"
PLAN_SCHEMA_VERSION = 1

MANDATORY_PREFLIGHT_CHECKS = (
    "profile_validity",
    "dynamics_inputs_validity",
    "firmware_compile_size_record",
)
KNOWN_PREFLIGHT_CHECKS = frozenset(MANDATORY_PREFLIGHT_CHECKS)
ALLOWED_STAGE_TYPES = frozenset({"preflight", "serial_commands", "physical_pause"})
ALLOWED_REQUIRED_SOURCES = frozenset(
    {"serial_capture", "physical_action", "preflight", "operator_note"}
)

_PLAN_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")
_COMPILE_RECORD_RE = re.compile(r"^\* Nano compile on .+(?:\n\* .+)*", re.MULTILINE)
_FLASH_RE = re.compile(
    r"used\s+([\d,]+)\s+of\s+([\d,]+)\s+bytes\s+of\s+Flash\s*\([^)]+\)"
)
_SRAM_RE = re.compile(
    r"and\s+([\d,]+)\s+of\s+([\d,]+)\s+bytes\s+of\s+static\s+SRAM\s*\([^)]+\)"
)
_DATE_IN_RECORD_RE = re.compile(r"^Nano compile on (\d{4}-\d{2}-\d{2})\b")


class PlanError(ValueError):
    """Invalid session plan JSON."""


class SafetyRefusalError(ValueError):
    """Refusal to access real hardware without explicit safety flags."""


@dataclass(frozen=True)
class PreflightPaths:
    profile: Path = pl.DEFAULT_PROFILE_PATH
    dynamics_params: Path = cdi.PARAMS
    dynamics_scenarios: Path = cdi.SCENARIOS
    urdf: Path = make_urdf.URDF_PATH
    firmware: Path = DEFAULT_FIRMWARE_PATH
    bringup_doc: Path = DEFAULT_BRINGUP_DOC_PATH


def _unique_object(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    obj: dict[str, Any] = {}
    for key, value in pairs:
        if key in obj:
            raise PlanError(f"duplicate JSON key {key!r}")
        obj[key] = value
    return obj


def _reject_constant(name: str) -> Any:
    raise PlanError(f"non-finite JSON constant {name}")


def _is_nonempty_str(value: Any) -> bool:
    return isinstance(value, str) and bool(value.strip())


def _is_single_line_str(value: Any) -> bool:
    return isinstance(value, str) and bool(value) and "\n" not in value and "\r" not in value


def _is_finite_number(value: Any) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise PlanError(message)


def _validate_regex(pattern: Any, label: str) -> None:
    _require(isinstance(pattern, str) and bool(pattern), f"{label}: must be a non-empty regex string")
    try:
        re.compile(pattern)
    except re.error as exc:
        raise PlanError(f"{label}: invalid regex ({exc})") from exc


def load_plan(path: Path | str) -> dict[str, Any]:
    """Load and strictly validate a session plan JSON file."""
    plan_path = Path(path)
    try:
        raw = plan_path.read_text(encoding="utf-8")
    except (OSError, UnicodeError) as exc:
        raise PlanError(f"{plan_path}: unable to read plan ({exc})") from exc
    try:
        data = json.loads(
            raw,
            object_pairs_hook=_unique_object,
            parse_constant=_reject_constant,
        )
    except json.JSONDecodeError as exc:
        raise PlanError(f"{plan_path}: invalid JSON ({exc.msg})") from exc
    validate_plan(data)
    return data


def validate_plan(plan: Any) -> None:
    """Validate session plan schema, stages, patterns, and required fields."""
    _require(isinstance(plan, dict), "plan root must be a JSON object")
    allowed_root = {
        "schema",
        "schema_version",
        "name",
        "description",
        "serial",
        "required_fields",
        "stages",
    }
    unknown_root = set(plan) - allowed_root
    _require(not unknown_root, f"unknown top-level keys: {sorted(unknown_root)}")
    _require(plan.get("schema") == PLAN_SCHEMA, f"schema must be {PLAN_SCHEMA!r}")
    sv = plan.get("schema_version")
    _require(
        isinstance(sv, int) and not isinstance(sv, bool) and sv == PLAN_SCHEMA_VERSION,
        f"schema_version must be {PLAN_SCHEMA_VERSION}",
    )
    name = plan.get("name")
    _require(
        isinstance(name, str) and bool(_PLAN_NAME_RE.fullmatch(name)),
        "name must be a non-empty identifier (letters, digits, _, -, .)",
    )
    _require(_is_nonempty_str(plan.get("description")), "description must be a non-empty string")

    serial_cfg = plan.get("serial")
    if serial_cfg is not None:
        _require(isinstance(serial_cfg, dict), "serial must be an object")
        allowed_serial = {"baud_rate", "timeout_s", "read_boot_banner", "boot_banner_pattern"}
        extra_serial = set(serial_cfg) - allowed_serial
        _require(not extra_serial, f"serial has unknown keys: {sorted(extra_serial)}")
        if "baud_rate" in serial_cfg:
            br = serial_cfg["baud_rate"]
            _require(
                isinstance(br, int) and not isinstance(br, bool) and br > 0,
                "serial.baud_rate must be a positive integer",
            )
        if "timeout_s" in serial_cfg:
            to = serial_cfg["timeout_s"]
            _require(
                _is_finite_number(to) and to >= 0,
                "serial.timeout_s must be a non-negative finite number",
            )
        if "read_boot_banner" in serial_cfg:
            _require(
                isinstance(serial_cfg["read_boot_banner"], bool),
                "serial.read_boot_banner must be a boolean",
            )
        if "boot_banner_pattern" in serial_cfg and serial_cfg["boot_banner_pattern"] is not None:
            _validate_regex(serial_cfg["boot_banner_pattern"], "serial.boot_banner_pattern")

    req_fields = plan.get("required_fields", [])
    _require(isinstance(req_fields, list), "required_fields must be a list")
    seen_req: set[str] = set()
    for idx, item in enumerate(req_fields):
        label = f"required_fields[{idx}]"
        _require(isinstance(item, dict), f"{label} must be an object")
        extra = set(item) - {"key", "description", "source"}
        _require(not extra, f"{label} has unknown keys: {sorted(extra)}")
        key = item.get("key")
        _require(_is_nonempty_str(key), f"{label}.key must be a non-empty string")
        _require(key not in seen_req, f"duplicate required_fields key {key!r}")
        seen_req.add(key)
        _require(
            _is_nonempty_str(item.get("description")),
            f"{label}.description must be a non-empty string",
        )
        source = item.get("source")
        _require(
            source in ALLOWED_REQUIRED_SOURCES,
            f"{label}.source must be one of {sorted(ALLOWED_REQUIRED_SOURCES)}",
        )

    stages = plan.get("stages")
    _require(isinstance(stages, list) and bool(stages), "stages must be a non-empty list")
    seen_stage_ids: set[str] = set()
    preflight_indices: list[int] = []
    for s_idx, stage in enumerate(stages):
        s_label = f"stages[{s_idx}]"
        _require(isinstance(stage, dict), f"{s_label} must be an object")
        stage_id = stage.get("id")
        _require(_is_nonempty_str(stage_id), f"{s_label}.id must be a non-empty string")
        _require(stage_id not in seen_stage_ids, f"duplicate stage id {stage_id!r}")
        seen_stage_ids.add(stage_id)
        _require(_is_nonempty_str(stage.get("title")), f"{s_label}.title must be a non-empty string")
        stage_type = stage.get("type")
        _require(
            stage_type in ALLOWED_STAGE_TYPES,
            f"{s_label}.type must be one of {sorted(ALLOWED_STAGE_TYPES)}",
        )

        if stage_type == "preflight":
            preflight_indices.append(s_idx)
            _require(s_idx == 0, f"{s_label}: preflight stage must be the first stage")
            _require(len(preflight_indices) == 1, f"{s_label}: duplicate preflight stage")
            extra = set(stage) - {"id", "type", "title", "checks"}
            _require(not extra, f"{s_label} has unknown keys: {sorted(extra)}")
            if "checks" in stage:
                checks = stage["checks"]
                _require(isinstance(checks, list), f"{s_label}.checks must be a list")
                for c_idx, check_name in enumerate(checks):
                    _require(
                        isinstance(check_name, str) and check_name in KNOWN_PREFLIGHT_CHECKS,
                        f"{s_label}.checks[{c_idx}]: unknown preflight check {check_name!r}; "
                        f"expected one of {sorted(KNOWN_PREFLIGHT_CHECKS)}",
                    )

        elif stage_type == "serial_commands":
            extra = set(stage) - {"id", "type", "title", "steps"}
            _require(not extra, f"{s_label} has unknown keys: {sorted(extra)}")
            steps = stage.get("steps")
            _require(isinstance(steps, list) and bool(steps), f"{s_label}.steps must be a non-empty list")
            seen_step_ids: set[str] = set()
            for st_idx, step in enumerate(steps):
                st_label = f"{s_label}.steps[{st_idx}]"
                _require(isinstance(step, dict), f"{st_label} must be an object")
                st_extra = set(step) - {
                    "id",
                    "command",
                    "expected_pattern",
                    "description",
                    "capture_as",
                }
                _require(not st_extra, f"{st_label} has unknown keys: {sorted(st_extra)}")
                st_id = step.get("id")
                _require(_is_nonempty_str(st_id), f"{st_label}.id must be a non-empty string")
                _require(st_id not in seen_step_ids, f"{s_label}: duplicate step id {st_id!r}")
                seen_step_ids.add(st_id)
                _require(
                    _is_single_line_str(step.get("command")),
                    f"{st_label}.command must be a non-empty single-line string",
                )
                _validate_regex(step.get("expected_pattern"), f"{st_label}.expected_pattern")
                if "description" in step:
                    _require(
                        isinstance(step["description"], str),
                        f"{st_label}.description must be a string",
                    )
                if "capture_as" in step and step["capture_as"] is not None:
                    _require(
                        _is_nonempty_str(step["capture_as"]),
                        f"{st_label}.capture_as must be a non-empty string",
                    )

        elif stage_type == "physical_pause":
            extra = set(stage) - {
                "id",
                "type",
                "title",
                "instruction",
                "safety_confirmation",
                "captures",
            }
            _require(not extra, f"{s_label} has unknown keys: {sorted(extra)}")
            _require(
                _is_nonempty_str(stage.get("instruction")),
                f"{s_label}.instruction must be a non-empty string",
            )
            _require(
                _is_nonempty_str(stage.get("safety_confirmation")),
                f"{s_label}.safety_confirmation must be a non-empty string",
            )
            captures = stage.get("captures", [])
            _require(isinstance(captures, list), f"{s_label}.captures must be a list")
            seen_cap_keys: set[str] = set()
            for cap_idx, cap in enumerate(captures):
                cap_label = f"{s_label}.captures[{cap_idx}]"
                _require(isinstance(cap, dict), f"{cap_label} must be an object")
                cap_extra = set(cap) - {"key", "prompt", "dry_run_value"}
                _require(not cap_extra, f"{cap_label} has unknown keys: {sorted(cap_extra)}")
                cap_key = cap.get("key")
                _require(_is_nonempty_str(cap_key), f"{cap_label}.key must be a non-empty string")
                _require(cap_key not in seen_cap_keys, f"{s_label}: duplicate capture key {cap_key!r}")
                seen_cap_keys.add(cap_key)
                _require(
                    _is_nonempty_str(cap.get("prompt")),
                    f"{cap_label}.prompt must be a non-empty string",
                )
                if "dry_run_value" in cap and cap["dry_run_value"] is not None:
                    drv = cap["dry_run_value"]
                    _require(
                        isinstance(drv, (str, bool)) or _is_finite_number(drv),
                        f"{cap_label}.dry_run_value must be null, string, bool, or finite number",
                    )


def validate_execution_mode(
    *,
    dry_run: bool,
    port: str | None,
    i_understand_real_hardware: bool,
) -> str:
    """Enforce hard safety gate between --dry-run and real serial hardware.

    Returns 'dry-run' or 'real-hardware', or raises SafetyRefusalError.
    """
    has_port = isinstance(port, str) and bool(port.strip())
    if dry_run:
        if port is not None or i_understand_real_hardware:
            raise SafetyRefusalError(
                "REFUSED: --dry-run cannot be combined with --port or "
                "--i-understand-real-hardware."
            )
        return "dry-run"

    missing: list[str] = []
    if not has_port:
        missing.append("--port <serial-device>")
    if not i_understand_real_hardware:
        missing.append("--i-understand-real-hardware")
    if missing:
        raise SafetyRefusalError(
            "REFUSED: real serial mode requires explicit "
            + " and ".join(missing)
            + " (or pass --dry-run to rehearse against the Nano serial mock)."
        )
    return "real-hardware"


# --------------------- Preflight checks ---------------------


def check_preflight_profile(paths: PreflightPaths) -> tuple[bool, str]:
    """Run tools/check_profile.py validation and CAD/firmware consistency logic."""
    try:
        profile = pl.load_profile(paths.profile, validate=False)
    except (OSError, UnicodeError, ValueError) as exc:
        return False, f"unable to load profile {paths.profile}: {exc}"

    try:
        results = cp.check_profile_consistency(
            profile,
            firmware_path=paths.firmware,
        )
    except (OSError, UnicodeError, ValueError, KeyError, TypeError) as exc:
        return False, f"profile consistency error: {exc}"

    failed = [msg for ok, msg in results if not ok]
    total = len(results)
    if failed:
        preview = "; ".join(failed[:2])
        suffix = f" (+{len(failed) - 2} more)" if len(failed) > 2 else ""
        return False, f"{len(failed)}/{total} profile checks failed: {preview}{suffix}"
    return True, f"{total}/{total} profile checks passed ({paths.profile.name})"


def check_preflight_dynamics_inputs(paths: PreflightPaths) -> tuple[bool, str]:
    """Run tools/check_dynamics_inputs.py parameter and scenario validation."""
    try:
        urdf_root = ET.parse(paths.urdf).getroot()
        params_data = cdi.load(paths.dynamics_params)
        cdi.check_params(params_data, urdf_root)
        scenario_count = cdi.check_scenarios(paths.dynamics_scenarios)
    except (
        AttributeError,
        KeyError,
        OSError,
        TypeError,
        UnicodeError,
        ValueError,
        ET.ParseError,
    ) as exc:
        return False, f"dynamics inputs check failed: {exc}"
    return (
        True,
        f"{paths.dynamics_params.name} matches {paths.urdf.name}; "
        f"{scenario_count} scenarios valid",
    )


def check_preflight_firmware_compile_size(paths: PreflightPaths) -> tuple[bool, str]:
    """Verify firmware compile-size record exists in sketch header and docs/BRINGUP.md."""
    try:
        sketch_text = paths.firmware.read_text(encoding="utf-8")
    except (OSError, UnicodeError) as exc:
        return False, f"cannot read firmware sketch {paths.firmware}: {exc}"

    if "*/" not in sketch_text:
        return False, f"missing header comment block in {paths.firmware}"
    header = sketch_text.split("*/", 1)[0]
    match = _COMPILE_RECORD_RE.search(header)
    if match is None:
        return False, f"missing 'Nano compile on ...' record in {paths.firmware} header"

    sketch_record = " ".join(
        line.removeprefix("* ").strip() for line in match.group(0).splitlines()
    )
    flash_match = _FLASH_RE.search(sketch_record)
    sram_match = _SRAM_RE.search(sketch_record)
    if flash_match is None or sram_match is None:
        return (
            False,
            f"firmware compile-size record in {paths.firmware} is missing Flash or static SRAM counts",
        )

    try:
        bringup_text = paths.bringup_doc.read_text(encoding="utf-8")
    except (OSError, UnicodeError) as exc:
        return False, f"cannot read bring-up doc {paths.bringup_doc}: {exc}"

    _, heading, section = bringup_text.partition("\n### Nano compile size\n\n")
    if not heading:
        if bringup_text.startswith("### Nano compile size\n\n"):
            section = bringup_text.removeprefix("### Nano compile size\n\n")
        else:
            return False, f"missing '### Nano compile size' section in {paths.bringup_doc}"

    doc_record = " ".join(section.split("\n\n", 1)[0].split())
    if doc_record != sketch_record:
        return (
            False,
            f"compile-size record in {paths.firmware.name} does not match {paths.bringup_doc.name}",
        )

    date_match = _DATE_IN_RECORD_RE.match(sketch_record)
    date_label = date_match.group(1) if date_match else "recorded"
    return (
        True,
        f"Nano compile on {date_label} "
        f"(Flash {flash_match.group(1)}/{flash_match.group(2)} B, "
        f"SRAM {sram_match.group(1)}/{sram_match.group(2)} B) matches {paths.bringup_doc.name}",
    )


def run_preflight_checks(
    requested_checks: list[str] | None,
    paths: PreflightPaths,
) -> list[dict[str, Any]]:
    """Run all mandatory preflight checks; every check reports pass/fail, never skipped."""
    ordered: list[str] = []
    for name in MANDATORY_PREFLIGHT_CHECKS:
        if name not in ordered:
            ordered.append(name)
    for name in requested_checks or ():
        if name not in ordered:
            ordered.append(name)

    runners: dict[str, Callable[[PreflightPaths], tuple[bool, str]]] = {
        "profile_validity": check_preflight_profile,
        "dynamics_inputs_validity": check_preflight_dynamics_inputs,
        "firmware_compile_size_record": check_preflight_firmware_compile_size,
    }

    results: list[dict[str, Any]] = []
    for name in ordered:
        try:
            ok, detail = runners[name](paths)
        except (OSError, UnicodeError, ValueError) as exc:
            ok, detail = False, f"{name} error: {exc}"
        results.append(
            {
                "check": name,
                "status": "pass" if ok else "fail",
                "passed": ok,
                "detail": detail,
            }
        )
    return results


# --------------------- Serial transports ---------------------


class RecordedSerialTransport:
    """Wrap a real pyserial-like port to record canonical HILS JSONL entries."""

    def __init__(self, port_obj: Any, writer: hlog.HilsLogWriter) -> None:
        self._port = port_obj
        self._writer = writer

    def read_boot_banner(self) -> bytes:
        raw = self._port.readline()
        reply = raw.decode("latin-1").rstrip("\r\n") if raw.endswith(b"\n") else None
        self._writer.record(command=None, reply=reply)
        return raw

    def send_and_read(self, command: str) -> bytes:
        payload = (command + "\n").encode("ascii")
        written = self._port.write(payload)
        if written is not None and written != len(payload):
            raise OSError(f"short serial write ({written}/{len(payload)} bytes)")
        reply: str | None = None
        try:
            if hasattr(self._port, "flush"):
                self._port.flush()
            raw = self._port.readline()
            reply = raw.decode("latin-1").rstrip("\r\n") if raw.endswith(b"\n") else None
            return raw
        finally:
            self._writer.record(command=command, reply=reply)

    def close(self) -> None:
        if hasattr(self._port, "close"):
            self._port.close()


class MockTransportAdapter:
    """Wrap MockNano (already wired to HilsLogWriter) behind the runner transport API."""

    def __init__(self, nano: mock.MockNano) -> None:
        self._nano = nano

    def read_boot_banner(self) -> bytes:
        return self._nano.readline()

    def send_and_read(self, command: str) -> bytes:
        payload = (command + "\n").encode("ascii")
        written = self._nano.write(payload)
        if written != len(payload):
            raise OSError(f"short mock write ({written}/{len(payload)} bytes)")
        return self._nano.readline()

    def close(self) -> None:
        self._nano.close()


def open_real_serial_port(port: str, baud_rate: int, timeout_s: float) -> Any:
    """Open a real serial port via pyserial on demand (never called in dry-run)."""
    try:
        import serial  # type: ignore[import-not-found]
    except ImportError as exc:
        raise RuntimeError(
            "pyserial is required for real serial mode (install with `pip install pyserial`)."
        ) from exc
    return serial.Serial(port=port, baudrate=baud_rate, timeout=timeout_s)


# --------------------- Core session execution ---------------------


class _DeterministicClock:
    def __init__(self, start_ms: int = 0, step_ms: int = 10) -> None:
        self._current = start_ms
        self._step = step_ms

    def __call__(self) -> int:
        value = self._current
        self._current += self._step
        return value


def _capture_satisfies_required_source(
    capture: dict[str, Any],
    required_source: str,
) -> bool:
    """Return True only when a capture's provenance satisfies the required source."""
    cap_source = capture["source"]
    simulated = bool(capture["simulated"])
    if required_source == "serial_capture":
        return cap_source == "serial_capture"
    if required_source == "physical_action":
        return cap_source == "physical_action" and not simulated
    if required_source == "operator_note":
        return cap_source in {"physical_action", "operator_note"} and not simulated
    if required_source == "preflight":
        return cap_source == "preflight" and not simulated
    return False


def _build_missing_data_checklist(
    plan: dict[str, Any],
    captures_by_key: dict[str, list[dict[str, Any]]],
    capture_notes: dict[str, str],
) -> dict[str, Any]:
    items: list[dict[str, Any]] = []
    missing_keys: list[str] = []
    physical_missing_keys: list[str] = []
    captured_keys: list[str] = []
    physical_required_total = 0
    physical_captured_count = 0
    physical_missing_count = 0

    for req in plan.get("required_fields", []):
        key = req["key"]
        req_source = req["source"]
        is_physical = req_source == "physical_action"
        if is_physical:
            physical_required_total += 1

        candidates = captures_by_key.get(key, [])
        matching = [
            cap
            for cap in candidates
            if _capture_satisfies_required_source(cap, req_source)
        ]
        if matching:
            info = matching[-1]
            captured_keys.append(key)
            if is_physical:
                physical_captured_count += 1
            items.append(
                {
                    "key": key,
                    "source": req_source,
                    "description": req["description"],
                    "status": "captured",
                    "value": info["value"],
                    "captured_in_stage": info["stage_id"],
                    "captured_in_step": info["step_id"],
                    "capture_source": info["source"],
                    "provenance": info["provenance"],
                    "simulated": info["simulated"],
                }
            )
        else:
            missing_keys.append(key)
            if is_physical:
                physical_missing_count += 1
                physical_missing_keys.append(key)
            if candidates:
                rejected = candidates[-1]
                if rejected["provenance"] == "dry_run_value":
                    reason = "dry_run_value is simulated and cannot satisfy required field"
                else:
                    reason = (
                        f"captured from {rejected['source']} ({rejected['provenance']}), "
                        f"which does not satisfy required source '{req_source}'"
                    )
            else:
                reason = capture_notes.get(key, "not captured by any executed step")
            item: dict[str, Any] = {
                "key": key,
                "source": req_source,
                "description": req["description"],
                "status": "missing",
                "value": None,
                "reason": reason,
            }
            if candidates:
                item["rejected_captures"] = [
                    {
                        "value": cap["value"],
                        "capture_source": cap["source"],
                        "provenance": cap["provenance"],
                        "simulated": cap["simulated"],
                        "stage_id": cap["stage_id"],
                        "step_id": cap["step_id"],
                    }
                    for cap in candidates
                ]
            items.append(item)

    return {
        "plan_name": plan["name"],
        "required_total": len(items),
        "captured_count": len(captured_keys),
        "missing_count": len(missing_keys),
        "physical_required_total": physical_required_total,
        "physical_captured_count": physical_captured_count,
        "physical_missing_count": physical_missing_count,
        "physical_missing_keys": physical_missing_keys,
        "captured_keys": captured_keys,
        "missing_keys": missing_keys,
        "items": items,
    }


def _render_missing_data_md(checklist: dict[str, Any], mode: str) -> str:
    lines = [
        f"# Missing-Data Checklist: {checklist['plan_name']}",
        "",
        f"- Mode: `{mode}`",
        f"- Required fields: {checklist['required_total']}",
        f"- Captured: {checklist['captured_count']}",
        f"- Missing: {checklist['missing_count']}",
    ]
    if checklist["physical_required_total"] > 0:
        lines.append(
            f"- Physical fields still needed: "
            f"{checklist['physical_missing_count']}/{checklist['physical_required_total']}"
        )
    lines.append("")
    if checklist["required_total"] == 0:
        lines.append("No required fields declared in the session plan.")
        return "\n".join(lines) + "\n"

    missing_items = [item for item in checklist["items"] if item["status"] == "missing"]
    captured_items = [item for item in checklist["items"] if item["status"] == "captured"]

    lines.append("## Missing (not captured)")
    lines.append("")
    if not missing_items:
        lines.append("None — all plan-required fields were captured.")
    else:
        physical_missing = [
            item for item in missing_items if item["source"] == "physical_action"
        ]
        other_missing = [
            item for item in missing_items if item["source"] != "physical_action"
        ]
        if physical_missing:
            lines.append(f"### Physical fields still needed ({len(physical_missing)})")
            lines.append("")
            for item in physical_missing:
                lines.append(
                    f"- [ ] `{item['key']}` (`{item['source']}`): "
                    f"{item['description']} — *reason: {item['reason']}*"
                )
        if other_missing:
            if physical_missing:
                lines.append("")
            lines.append(f"### Other missing fields ({len(other_missing)})")
            lines.append("")
            for item in other_missing:
                lines.append(
                    f"- [ ] `{item['key']}` (`{item['source']}`): "
                    f"{item['description']} — *reason: {item['reason']}*"
                )

    lines.extend(["", "## Captured", ""])
    if not captured_items:
        lines.append("None.")
    else:
        for item in captured_items:
            lines.append(
                f"- [x] `{item['key']}` (`{item['source']}`) = `{item['value']}` "
                f"(stage `{item['captured_in_stage']}`, step `{item['captured_in_step']}`, "
                f"provenance `{item['provenance']}`)"
            )
    return "\n".join(lines) + "\n"


def _determine_next_action(
    *,
    mode: str,
    status: str,
    preflight_results: list[dict[str, Any]],
    checklist: dict[str, Any],
    out_dir: Path,
    hils_log_written: bool,
    strict_required_fields: bool,
    halted: bool,
) -> str:
    failed_preflight = [pf["check"] for pf in preflight_results if not pf["passed"]]
    if failed_preflight:
        return (
            "Fix failed preflight check(s) ("
            + ", ".join(failed_preflight)
            + ") and re-run the session plan."
        )
    if status == "ABORTED":
        return "Resolve the safety issue at the aborted pause stage, then re-run when safe."
    if status == "FAIL":
        if not halted and strict_required_fields and checklist["missing_count"] > 0:
            if mode == "dry-run" and checklist["physical_missing_count"] > 0:
                return (
                    "Run on real hardware with --port <port> --i-understand-real-hardware "
                    f"to capture the {checklist['physical_missing_count']} missing physical "
                    "field(s) listed in missing_data.md."
                )
            return (
                f"Capture the {checklist['missing_count']} missing required field(s) "
                "listed in missing_data.md and re-run."
            )
        return (
            "Inspect the failed serial step in transcript.jsonl "
            "(check USB connection, port, and firmware reply) and re-run."
        )

    if mode == "dry-run":
        if checklist["physical_missing_count"] > 0:
            return (
                "Run on real hardware with --port <port> --i-understand-real-hardware "
                f"to capture the {checklist['physical_missing_count']} missing physical "
                "field(s) listed in missing_data.md."
            )
        if checklist["missing_count"] > 0:
            return (
                "Run on real hardware with --port <port> --i-understand-real-hardware "
                f"to capture the {checklist['missing_count']} missing required "
                "field(s) listed in missing_data.md."
            )
        return (
            "Run on real hardware with --port <port> --i-understand-real-hardware "
            "when the bench is ready."
        )

    if checklist["physical_missing_count"] > 0:
        return (
            f"Measure and record the {checklist['physical_missing_count']} remaining "
            "physical field(s) listed in missing_data.md before applying captures."
        )
    if checklist["missing_count"] > 0:
        return (
            f"Record the {checklist['missing_count']} remaining missing field(s) "
            "listed in missing_data.md before applying captures."
        )
    if checklist["physical_captured_count"] > 0:
        return (
            "Apply captured physical measurements to the profile with: "
            f"python3 tools/profile_apply_captures.py {out_dir / 'missing_data.json'}"
        )
    if hils_log_written:
        return (
            "Verify the recorded HILS log with: "
            f"python3 tools/hils_log_replay.py {out_dir / 'hils_log.jsonl'} --check"
        )
    return "Review summary.md and transcript.jsonl for this session."


def _render_summary_md(summary: dict[str, Any]) -> str:
    lines = [
        f"# Session Summary: {summary['plan_name']}",
        "",
        f"- Mode: `{summary['mode']}`",
        f"- Status: **{summary['status']}** (exit code `{summary['exit_code']}`)",
    ]
    if summary.get("port"):
        lines.append(f"- Serial port: `{summary['port']}`")
    if summary["mode"] == "dry-run":
        lines.append(
            "- Hardware note: Dry-run executed against `MockNano` only. "
            "No real serial port was opened and no physical actions were performed."
        )

    if summary.get("next_action"):
        lines.extend(["", "## Next Action", "", summary["next_action"]])

    lines.extend(
        [
            "",
            "## Preflight Checks",
            "",
            "| Check | Result | Detail |",
            "|---|---|---|",
        ]
    )
    for pf in summary["preflight"]:
        tag = "PASS" if pf["passed"] else "FAIL"
        detail = str(pf["detail"]).replace("|", "\\|")
        lines.append(f"| `{pf['check']}` | {tag} | {detail} |")

    counts = summary["counts"]
    lines.extend(
        [
            "",
            "## Execution Counts",
            "",
            f"- Serial steps passed: {counts['serial_passed']}",
            f"- Serial steps failed: {counts['serial_failed']}",
            f"- Physical pauses recorded: {counts['physical_pauses']}",
            f"- Stages skipped after failure/abort: {counts['stages_skipped']}",
            f"- Required fields captured: {counts['required_captured']}/{counts['required_total']}",
            f"- Required fields missing: {counts['required_missing']}",
        ]
    )
    if counts.get("physical_required_total", 0) > 0:
        lines.append(
            f"- Physical fields captured: "
            f"{counts['physical_captured']}/{counts['physical_required_total']}"
        )
        missing_phys = summary.get("missing_physical_fields", [])
        if missing_phys:
            keys_fmt = ", ".join(f"`{key}`" for key in missing_phys)
            lines.append(
                f"- Physical fields still needed: {counts['physical_missing']} ({keys_fmt})"
            )
        else:
            lines.append("- Physical fields still needed: 0")

    lines.extend(
        [
            "",
            "## Artifacts",
            "",
            f"- Transcript: `{summary['artifacts']['transcript']}`",
            f"- HILS log: `{summary['artifacts']['hils_log'] or 'not created (serial not started)'}`",
            f"- Missing-data checklist (Markdown): `{summary['artifacts']['missing_data_md']}`",
            f"- Missing-data checklist (JSON): `{summary['artifacts']['missing_data_json']}`",
            f"- Summary (JSON): `{summary['artifacts']['summary_json']}`",
        ]
    )
    if summary.get("failure_reason"):
        lines.extend(["", "## Failure / Abort Reason", "", summary["failure_reason"]])
    return "\n".join(lines) + "\n"


def run_session(
    plan: dict[str, Any],
    *,
    output_dir: Path | str,
    dry_run: bool = False,
    port: str | None = None,
    i_understand_real_hardware: bool = False,
    preflight_paths: PreflightPaths | None = None,
    strict_required_fields: bool = False,
    mock_imu_present: bool = False,
    mock_factory: Callable[..., mock.MockNano] | None = None,
    serial_opener: Callable[[str, int, float], Any] | None = None,
    input_fn: Callable[[str], str] = input,
    out: Callable[[str], None] = print,
) -> dict[str, Any]:
    """Execute a validated session plan and write transcript, HILS log, checklist, and summary."""
    validate_plan(plan)
    mode = validate_execution_mode(
        dry_run=dry_run,
        port=port,
        i_understand_real_hardware=i_understand_real_hardware,
    )
    paths = preflight_paths or PreflightPaths()
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    transcript_path = out_dir / "transcript.jsonl"
    hils_log_path = out_dir / "hils_log.jsonl"
    missing_json_path = out_dir / "missing_data.json"
    missing_md_path = out_dir / "missing_data.md"
    summary_json_path = out_dir / "summary.json"
    summary_md_path = out_dir / "summary.md"

    # Clear any previous run's HILS log before execution so a failed or aborted
    # rerun cannot leave a stale hils_log.jsonl alongside the new summary.
    hils_log_path.unlink(missing_ok=True)

    serial_cfg = {
        "baud_rate": 9600,
        "timeout_s": 1.0,
        "read_boot_banner": True,
        "boot_banner_pattern": "^cmds:",
        **(plan.get("serial") or {}),
    }

    transcript: list[dict[str, Any]] = []
    captures_by_key: dict[str, list[dict[str, Any]]] = {}
    capture_notes: dict[str, str] = {}
    preflight_results: list[dict[str, Any]] = []
    counts = {
        "serial_passed": 0,
        "serial_failed": 0,
        "physical_pauses": 0,
        "stages_skipped": 0,
    }
    halted = False
    aborted_by_operator = False
    failure_reason: str | None = None
    hils_log_written = False

    def record_capture(
        *,
        key: str,
        value: Any,
        source: str,
        provenance: str,
        simulated: bool,
        stage_id: str,
        step_id: str,
    ) -> dict[str, Any]:
        entry = {
            "value": value,
            "source": source,
            "provenance": provenance,
            "simulated": simulated,
            "stage_id": stage_id,
            "step_id": step_id,
        }
        captures_by_key.setdefault(key, []).append(entry)
        return entry

    def add_entry(
        *,
        stage_id: str,
        stage_type: str,
        step_id: str,
        status: str,
        detail: str,
        **extra: Any,
    ) -> None:
        entry: dict[str, Any] = {
            "index": len(transcript),
            "mode": mode,
            "stage_id": stage_id,
            "stage_type": stage_type,
            "step_id": step_id,
            "status": status,
            "detail": detail,
        }
        entry.update(extra)
        transcript.append(entry)

    out(f"=== Session Runner ({mode}): {plan['name']} ===")

    # Ensure preflight always runs even if a plan omitted an explicit preflight stage.
    stages_to_run = list(plan["stages"])
    if not any(stage["type"] == "preflight" for stage in stages_to_run):
        stages_to_run.insert(
            0,
            {
                "id": "preflight",
                "type": "preflight",
                "title": "Mandatory pre-session validation",
                "checks": list(MANDATORY_PREFLIGHT_CHECKS),
            },
        )

    transport: MockTransportAdapter | RecordedSerialTransport | None = None
    hils_stream: TextIO | None = None
    boot_banner_read = False

    def ensure_transport() -> MockTransportAdapter | RecordedSerialTransport:
        nonlocal transport, hils_stream, hils_log_written, boot_banner_read
        if transport is not None:
            return transport
        if mode == "dry-run":
            clock = _DeterministicClock(start_ms=0, step_ms=10)
            factory = mock_factory or mock.MockNano
            stream = open(hils_log_path, "w", encoding="utf-8", newline="\n")
            try:
                nano = factory(
                    imu_present=mock_imu_present,
                    boot_banner=serial_cfg["read_boot_banner"],
                    timeout=0,
                    hils_log=stream,
                    clock=clock,
                )
            except Exception:
                stream.close()
                hils_log_path.unlink(missing_ok=True)
                raise
            hils_stream = stream
            hils_log_written = True
            transport = MockTransportAdapter(nano)
        else:
            opener = serial_opener or open_real_serial_port
            raw_port = opener(
                str(port),
                int(serial_cfg["baud_rate"]),
                float(serial_cfg["timeout_s"]),
            )
            if not serial_cfg["read_boot_banner"] and hasattr(raw_port, "reset_input_buffer"):
                raw_port.reset_input_buffer()
            try:
                stream = open(hils_log_path, "w", encoding="utf-8", newline="\n")
            except Exception:
                if hasattr(raw_port, "close"):
                    raw_port.close()
                raise
            hils_stream = stream
            hils_log_written = True
            writer = hlog.HilsLogWriter(stream, source="hardware")
            transport = RecordedSerialTransport(raw_port, writer)
        return transport

    try:
        for stage in stages_to_run:
            stage_id = stage["id"]
            stage_type = stage["type"]

            if halted:
                counts["stages_skipped"] += 1
                skip_reason = "skipped after earlier failure or abort"
                add_entry(
                    stage_id=stage_id,
                    stage_type=stage_type,
                    step_id="stage_skipped",
                    status="skipped",
                    detail=skip_reason,
                )
                for cap in stage.get("captures", []):
                    capture_notes.setdefault(cap["key"], f"stage '{stage_id}' skipped")
                continue

            if stage_type == "preflight":
                out(f"\n[Stage: {stage['title']}]")
                results = run_preflight_checks(stage.get("checks"), paths)
                preflight_results.extend(results)
                stage_failed = False
                for pf in results:
                    tag = "PASS" if pf["passed"] else "FAIL"
                    out(f"{tag} {pf['check']}: {pf['detail']}")
                    add_entry(
                        stage_id=stage_id,
                        stage_type=stage_type,
                        step_id=pf["check"],
                        status=pf["status"],
                        detail=pf["detail"],
                    )
                    if not pf["passed"]:
                        stage_failed = True
                if stage_failed:
                    halted = True
                    failed_names = [pf["check"] for pf in results if not pf["passed"]]
                    failure_reason = (
                        "Preflight failed (" + ", ".join(failed_names) + "); "
                        "remaining stages were not executed."
                    )

            elif stage_type == "physical_pause":
                out(f"\n[Physical Pause: {stage['title']}]")
                out(f"  Action: {stage['instruction']}")
                out(f"  Safety: {stage['safety_confirmation']}")
                counts["physical_pauses"] += 1

                if mode == "dry-run":
                    stage_simulated_captures: dict[str, Any] = {}
                    for cap in stage.get("captures", []):
                        key = cap["key"]
                        drv = cap.get("dry_run_value")
                        if drv is not None and drv != "":
                            record_capture(
                                key=key,
                                value=drv,
                                source="dry_run_placeholder",
                                provenance="dry_run_value",
                                simulated=True,
                                stage_id=stage_id,
                                step_id=f"capture:{key}",
                            )
                            stage_simulated_captures[key] = drv
                            capture_notes[key] = (
                                "dry_run_value is simulated and cannot satisfy required field"
                            )
                        else:
                            capture_notes[key] = "physical action not performed in dry-run"
                    capture_keys = [cap["key"] for cap in stage.get("captures", [])]
                    if capture_keys:
                        out(
                            "  Captures (not collected in dry-run): "
                            + ", ".join(capture_keys)
                        )
                    out("  DRY-RUN PAUSE: auto-acknowledged (no hardware action performed)")
                    add_entry(
                        stage_id=stage_id,
                        stage_type=stage_type,
                        step_id="pause",
                        status="dry_run_auto_acknowledged",
                        detail="Auto-acknowledged in --dry-run (physical action not performed)",
                        instruction=stage["instruction"],
                        safety_confirmation=stage["safety_confirmation"],
                        captures={},
                        simulated_captures=stage_simulated_captures,
                    )
                else:
                    try:
                        reply = input_fn(
                            f"SAFETY CONFIRMATION — {stage['safety_confirmation']} "
                            "[type 'yes' to continue, anything else to abort]: "
                        ).strip().lower()
                    except (EOFError, KeyboardInterrupt):
                        reply = ""
                    if reply not in {"y", "yes"}:
                        aborted_by_operator = True
                        halted = True
                        failure_reason = f"Operator declined safety confirmation at stage '{stage_id}'."
                        out(f"  ABORT: {failure_reason}")
                        for cap in stage.get("captures", []):
                            capture_notes[cap["key"]] = "aborted before capture"
                        add_entry(
                            stage_id=stage_id,
                            stage_type=stage_type,
                            step_id="pause",
                            status="aborted",
                            detail=failure_reason,
                            instruction=stage["instruction"],
                            safety_confirmation=stage["safety_confirmation"],
                        )
                        continue

                    stage_captures: dict[str, Any] = {}
                    for cap in stage.get("captures", []):
                        key = cap["key"]
                        try:
                            val = input_fn(f"  {cap['prompt']}: ").strip()
                        except (EOFError, KeyboardInterrupt):
                            val = ""
                        if val:
                            record_capture(
                                key=key,
                                value=val,
                                source="physical_action",
                                provenance="operator_input",
                                simulated=False,
                                stage_id=stage_id,
                                step_id=f"capture:{key}",
                            )
                            stage_captures[key] = val
                        else:
                            capture_notes[key] = "left blank by operator"
                    add_entry(
                        stage_id=stage_id,
                        stage_type=stage_type,
                        step_id="pause",
                        status="confirmed",
                        detail="Operator confirmed physical action and safety check",
                        instruction=stage["instruction"],
                        safety_confirmation=stage["safety_confirmation"],
                        captures=stage_captures,
                    )

            elif stage_type == "serial_commands":
                out(f"\n[Serial Stage: {stage['title']}]")
                try:
                    tx = ensure_transport()
                except (OSError, RuntimeError) as exc:
                    halted = True
                    failure_reason = f"Unable to open serial transport: {exc}"
                    out(f"FAIL transport_open: {failure_reason}")
                    add_entry(
                        stage_id=stage_id,
                        stage_type=stage_type,
                        step_id="transport_open",
                        status="fail",
                        detail=failure_reason,
                    )
                    continue

                if serial_cfg["read_boot_banner"] and not boot_banner_read:
                    boot_banner_read = True
                    try:
                        raw_boot = tx.read_boot_banner()
                    except OSError as exc:
                        halted = True
                        counts["serial_failed"] += 1
                        failure_reason = f"Transport error reading boot banner: {exc}"
                        out(f"FAIL boot_banner: {failure_reason}")
                        add_entry(
                            stage_id=stage_id,
                            stage_type=stage_type,
                            step_id="boot_banner",
                            status="fail",
                            detail=failure_reason,
                        )
                        continue
                    if not raw_boot.endswith(b"\n"):
                        halted = True
                        counts["serial_failed"] += 1
                        failure_reason = "Timed out waiting for Nano boot banner."
                        out(f"FAIL boot_banner: {failure_reason}")
                        add_entry(
                            stage_id=stage_id,
                            stage_type=stage_type,
                            step_id="boot_banner",
                            status="timeout",
                            detail=failure_reason,
                            reply=raw_boot.decode("latin-1"),
                        )
                        continue
                    boot_text = raw_boot.decode("latin-1").rstrip("\r\n")
                    boot_pattern = serial_cfg.get("boot_banner_pattern")
                    if boot_pattern and re.search(boot_pattern, boot_text) is None:
                        halted = True
                        counts["serial_failed"] += 1
                        failure_reason = (
                            f"Boot banner {boot_text!r} did not match {boot_pattern!r}"
                        )
                        out(f"FAIL boot_banner: {failure_reason}")
                        add_entry(
                            stage_id=stage_id,
                            stage_type=stage_type,
                            step_id="boot_banner",
                            status="fail",
                            detail=failure_reason,
                            expected_pattern=boot_pattern,
                            reply=boot_text,
                        )
                        continue
                    counts["serial_passed"] += 1
                    out(f"PASS boot_banner -> {boot_text}")
                    add_entry(
                        stage_id=stage_id,
                        stage_type=stage_type,
                        step_id="boot_banner",
                        status="pass",
                        detail="Boot banner matched expected pattern",
                        expected_pattern=boot_pattern,
                        reply=boot_text,
                    )

                for step_idx, step in enumerate(stage["steps"]):
                    step_id = step["id"]
                    command = step["command"]
                    pattern = step["expected_pattern"]
                    try:
                        raw_reply = tx.send_and_read(command)
                    except OSError as exc:
                        halted = True
                        counts["serial_failed"] += 1
                        failure_reason = f"Step '{step_id}' ({command!r}) transport error: {exc}"
                        out(f"FAIL {step_id} ({command}): {failure_reason}")
                        add_entry(
                            stage_id=stage_id,
                            stage_type=stage_type,
                            step_id=step_id,
                            status="fail",
                            detail=failure_reason,
                            command=command,
                            expected_pattern=pattern,
                        )
                    else:
                        if not raw_reply.endswith(b"\n"):
                            halted = True
                            counts["serial_failed"] += 1
                            failure_reason = (
                                f"Step '{step_id}' ({command!r}) timed out waiting for reply."
                            )
                            out(f"FAIL {step_id} ({command}): timeout")
                            add_entry(
                                stage_id=stage_id,
                                stage_type=stage_type,
                                step_id=step_id,
                                status="timeout",
                                detail=failure_reason,
                                command=command,
                                expected_pattern=pattern,
                                reply=raw_reply.decode("latin-1"),
                            )
                        else:
                            reply_text = raw_reply.decode("latin-1").rstrip("\r\n")
                            match = re.search(pattern, reply_text)
                            if match is None:
                                halted = True
                                counts["serial_failed"] += 1
                                failure_reason = (
                                    f"Step '{step_id}' ({command!r}): reply {reply_text!r} "
                                    f"did not match {pattern!r}"
                                )
                                out(f"FAIL {step_id} ({command}): unexpected reply {reply_text!r}")
                                add_entry(
                                    stage_id=stage_id,
                                    stage_type=stage_type,
                                    step_id=step_id,
                                    status="fail",
                                    detail=failure_reason,
                                    command=command,
                                    expected_pattern=pattern,
                                    reply=reply_text,
                                )
                            else:
                                serial_provenance = (
                                    "mock_serial" if mode == "dry-run" else "real_serial"
                                )
                                serial_simulated = mode == "dry-run"
                                step_captures: dict[str, Any] = {}
                                for group_key, group_val in match.groupdict().items():
                                    if group_val is not None and group_val != "":
                                        record_capture(
                                            key=group_key,
                                            value=group_val,
                                            source="serial_capture",
                                            provenance=serial_provenance,
                                            simulated=serial_simulated,
                                            stage_id=stage_id,
                                            step_id=step_id,
                                        )
                                        step_captures[group_key] = group_val
                                if step.get("capture_as"):
                                    cap_key = step["capture_as"]
                                    record_capture(
                                        key=cap_key,
                                        value=reply_text,
                                        source="serial_capture",
                                        provenance=serial_provenance,
                                        simulated=serial_simulated,
                                        stage_id=stage_id,
                                        step_id=step_id,
                                    )
                                    step_captures[cap_key] = reply_text

                                counts["serial_passed"] += 1
                                out(f"PASS {step_id} ({command}) -> {reply_text}")
                                add_entry(
                                    stage_id=stage_id,
                                    stage_type=stage_type,
                                    step_id=step_id,
                                    status="pass",
                                    detail=step.get("description", "Reply matched expected pattern"),
                                    command=command,
                                    expected_pattern=pattern,
                                    reply=reply_text,
                                    captures=step_captures,
                                )

                    if halted:
                        for skipped_step in stage["steps"][step_idx + 1 :]:
                            s_id = skipped_step["id"]
                            add_entry(
                                stage_id=stage_id,
                                stage_type=stage_type,
                                step_id=s_id,
                                status="skipped",
                                detail=f"skipped after failure at step '{step_id}'",
                                command=skipped_step["command"],
                                expected_pattern=skipped_step["expected_pattern"],
                            )
                            compiled = re.compile(skipped_step["expected_pattern"])
                            for group_name in compiled.groupindex:
                                capture_notes.setdefault(
                                    group_name, f"step '{s_id}' skipped after earlier failure"
                                )
                            if skipped_step.get("capture_as"):
                                capture_notes.setdefault(
                                    skipped_step["capture_as"],
                                    f"step '{s_id}' skipped after earlier failure",
                                )
                        break
    finally:
        if transport is not None:
            transport.close()
        if hils_stream is not None:
            hils_stream.close()
        if hils_log_written and hils_log_path.exists() and hils_log_path.stat().st_size == 0:
            hils_log_path.unlink()
            hils_log_written = False

    # Build missing-data checklist
    checklist = _build_missing_data_checklist(plan, captures_by_key, capture_notes)
    counts["required_total"] = checklist["required_total"]
    counts["required_captured"] = checklist["captured_count"]
    counts["required_missing"] = checklist["missing_count"]
    counts["physical_required_total"] = checklist["physical_required_total"]
    counts["physical_captured"] = checklist["physical_captured_count"]
    counts["physical_missing"] = checklist["physical_missing_count"]

    required_by_key = {req["key"]: req["source"] for req in plan.get("required_fields", [])}
    captured_fields_summary: dict[str, Any] = {}
    capture_provenance_summary: dict[str, dict[str, Any]] = {}
    for key, cap_list in captures_by_key.items():
        if key in required_by_key:
            req_source = required_by_key[key]
            valid = [
                cap
                for cap in cap_list
                if _capture_satisfies_required_source(cap, req_source)
            ]
            if not valid:
                continue
            chosen = valid[-1]
        else:
            non_placeholder = [
                cap for cap in cap_list if cap["source"] != "dry_run_placeholder"
            ]
            if not non_placeholder:
                continue
            chosen = non_placeholder[-1]
        captured_fields_summary[key] = chosen["value"]
        capture_provenance_summary[key] = {
            "source": chosen["source"],
            "provenance": chosen["provenance"],
            "simulated": chosen["simulated"],
            "stage_id": chosen["stage_id"],
            "step_id": chosen["step_id"],
        }

    if halted:
        status = "ABORTED" if aborted_by_operator else "FAIL"
        exit_code = 1
    elif strict_required_fields and checklist["missing_count"] > 0:
        status = "FAIL"
        exit_code = 1
        failure_reason = (
            f"Missing {checklist['missing_count']} required field(s): "
            + ", ".join(checklist["missing_keys"])
        )
    else:
        status = "PASS"
        exit_code = 0

    next_action = _determine_next_action(
        mode=mode,
        status=status,
        preflight_results=preflight_results,
        checklist=checklist,
        out_dir=out_dir,
        hils_log_written=hils_log_written,
        strict_required_fields=strict_required_fields,
        halted=halted,
    )

    summary: dict[str, Any] = {
        "schema": "session-summary",
        "schema_version": 1,
        "plan_name": plan["name"],
        "mode": mode,
        "port": port if mode == "real-hardware" else None,
        "status": status,
        "exit_code": exit_code,
        "failure_reason": failure_reason,
        "next_action": next_action,
        "preflight": preflight_results,
        "counts": counts,
        "captured_fields": captured_fields_summary,
        "capture_provenance": capture_provenance_summary,
        "missing_required_fields": checklist["missing_keys"],
        "missing_physical_fields": checklist["physical_missing_keys"],
        "artifacts": {
            "transcript": transcript_path.name,
            "hils_log": hils_log_path.name if hils_log_written else None,
            "missing_data_json": missing_json_path.name,
            "missing_data_md": missing_md_path.name,
            "summary_json": summary_json_path.name,
            "summary_md": summary_md_path.name,
        },
    }

    # Write all output artifacts
    with open(transcript_path, "w", encoding="utf-8", newline="\n") as handle:
        for row in transcript:
            handle.write(json.dumps(row, ensure_ascii=True, allow_nan=False) + "\n")

    missing_json_path.write_text(
        json.dumps(checklist, indent=2, ensure_ascii=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    missing_md_path.write_text(_render_missing_data_md(checklist, mode), encoding="utf-8")

    summary_json_path.write_text(
        json.dumps(summary, indent=2, ensure_ascii=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    summary_md_path.write_text(_render_summary_md(summary), encoding="utf-8")

    phys_suffix = (
        f" (physical={checklist['physical_missing_count']}/{checklist['physical_required_total']})"
        if checklist["physical_required_total"] > 0
        else ""
    )
    out(
        f"\n=== Summary: {status} | preflight="
        f"{sum(1 for pf in preflight_results if pf['passed'])}/{len(preflight_results)} "
        f"| serial={counts['serial_passed']} pass, {counts['serial_failed']} fail "
        f"| missing_data={checklist['missing_count']}/{checklist['required_total']}{phys_suffix} ==="
    )
    if checklist["physical_missing_keys"]:
        out(
            f"Physical fields still needed ({checklist['physical_missing_count']}): "
            + ", ".join(checklist["physical_missing_keys"])
        )
    out(f"Next action: {next_action}")
    out(f"Artifacts written to: {out_dir}")

    return {
        "summary": summary,
        "checklist": checklist,
        "transcript": transcript,
        "output_dir": out_dir,
        "exit_code": exit_code,
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run a mini-quadruped session plan in --dry-run (mock) or guarded real-serial mode.",
        allow_abbrev=False,
    )
    parser.add_argument("plan", type=Path, help="Path to session plan JSON file.")
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Execute the plan against MockNano + HILS log without hardware.",
    )
    parser.add_argument(
        "--port",
        default=None,
        help="Serial port device for real hardware (must be paired with --i-understand-real-hardware).",
    )
    parser.add_argument(
        "--i-understand-real-hardware",
        action="store_true",
        help="Explicit acknowledgement required together with --port for real serial mode.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=DEFAULT_OUTPUT_DIR,
        help=f"Directory for transcript, HILS log, missing-data checklist, and summary (default: {DEFAULT_OUTPUT_DIR}).",
    )
    parser.add_argument(
        "--strict-required-fields",
        action="store_true",
        help="Exit non-zero if any plan-required field is not captured.",
    )
    parser.add_argument(
        "--mock-imu-present",
        action="store_true",
        help="In --dry-run mode, simulate an MPU-6050 present on the mock Nano.",
    )
    parser.add_argument(
        "--profile",
        type=Path,
        default=pl.DEFAULT_PROFILE_PATH,
        help="Override profile JSON path for preflight check.",
    )
    parser.add_argument(
        "--dynamics-params",
        type=Path,
        default=cdi.PARAMS,
        help="Override dynamics_params.json path for preflight check.",
    )
    parser.add_argument(
        "--dynamics-scenarios",
        type=Path,
        default=cdi.SCENARIOS,
        help="Override simulation scenarios directory for preflight check.",
    )
    parser.add_argument(
        "--urdf",
        type=Path,
        default=make_urdf.URDF_PATH,
        help="Override URDF path for preflight dynamics check.",
    )
    parser.add_argument(
        "--firmware",
        type=Path,
        default=DEFAULT_FIRMWARE_PATH,
        help="Override Nano firmware .ino path for preflight checks.",
    )
    parser.add_argument(
        "--bringup-doc",
        type=Path,
        default=DEFAULT_BRINGUP_DOC_PATH,
        help="Override docs/BRINGUP.md path for firmware compile-size record preflight check.",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    try:
        # Enforce mode safety gate BEFORE reading files or creating output directories.
        validate_execution_mode(
            dry_run=args.dry_run,
            port=args.port,
            i_understand_real_hardware=args.i_understand_real_hardware,
        )
    except SafetyRefusalError as exc:
        print(str(exc), file=sys.stderr)
        return 2

    try:
        plan = load_plan(args.plan)
    except PlanError as exc:
        print(f"PLAN ERROR: {exc}", file=sys.stderr)
        return 1

    paths = PreflightPaths(
        profile=args.profile,
        dynamics_params=args.dynamics_params,
        dynamics_scenarios=args.dynamics_scenarios,
        urdf=args.urdf,
        firmware=args.firmware,
        bringup_doc=args.bringup_doc,
    )
    result = run_session(
        plan,
        output_dir=args.output_dir,
        dry_run=args.dry_run,
        port=args.port,
        i_understand_real_hardware=args.i_understand_real_hardware,
        preflight_paths=paths,
        strict_required_fields=args.strict_required_fields,
        mock_imu_present=args.mock_imu_present,
    )
    return int(result["exit_code"])


if __name__ == "__main__":
    sys.exit(main())
