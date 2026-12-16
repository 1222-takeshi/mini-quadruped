# -*- coding: utf-8 -*-
"""Apply measured hardware dimensions to cad/make_parts.py and run CAD checks.

Usage:
    cad/.venv/bin/python cad/apply_measurements.py [measurements.json]
"""
import argparse
import json
import math
import re
import subprocess
import sys
from pathlib import Path

CAD_DIR = Path(__file__).resolve().parent
MAKE_PARTS = CAD_DIR / "make_parts.py"
DEFAULT_JSON = CAD_DIR / "measurements_sample.json"
VENV_PYTHON = CAD_DIR / ".venv" / "bin" / "python"

# Allowed keys and inclusive [min, max] bounds in mm.
RANGES = {
    "servo_body_l": (10.0, 40.0),
    "servo_body_w": (10.0, 40.0),
    "servo_body_h": (10.0, 40.0),
    "flange_hole_spacing": (20.0, 40.0),
    "flange_hole_diameter": (1.0, 5.0),
    "horn_hole_pitch_diameter": (5.0, 25.0),
    "servo_plug_height": (3.0, 15.0),
    "battery_l": (20.0, 120.0),
    "battery_w": (20.0, 120.0),
    "battery_h": (8.0, 60.0),
    "pca9685_l": (10.0, 120.0),
    "pca9685_w": (10.0, 120.0),
    "nano_l": (10.0, 120.0),
    "nano_w": (10.0, 120.0),
}

# JSON keys mapped to existing constants in cad/make_parts.py.
CONSTANT_MAP = {
    "servo_body_l": "SERVO_L",
    "servo_body_w": "SERVO_W",
    "servo_body_h": "SERVO_H",
}

ASSIGN_RE = re.compile(
    r"^([A-Z][A-Z0-9_]*(?:\s*,\s*[A-Z][A-Z0-9_]*)*)(\s*=\s*)([^#\r\n]*?)(\s*#[^\r\n]*)?(\r?\n?)$"
)


def load_json(path: Path):
    """Read JSON, rejecting duplicate keys before returning decoded objects."""
    def unique_object(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError(f"duplicate JSON key {key!r}")
            result[key] = value
        return result

    try:
        return json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=unique_object)
    except (OSError, ValueError, RecursionError) as exc:
        raise ValueError(f"failed to load {path}: {exc}") from exc


def is_finite_number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def load_and_validate(path: Path) -> dict:
    raw = load_json(path)
    if not isinstance(raw, dict):
        raise ValueError(f"expected a JSON object in {path}, got {type(raw).__name__}")

    errors, validated = [], {}
    for key, val in raw.items():
        if key not in RANGES:
            errors.append(f"unknown key '{key}'")
        elif not is_finite_number(val):
            errors.append(f"{key}: expected a finite number, got {val!r}")
        else:
            fval = float(val)
            lo, hi = RANGES[key]
            if not (lo <= fval <= hi):
                errors.append(f"{key}: {fval:g} mm is out of range [{lo:g}, {hi:g}]")
            else:
                validated[key] = fval

    if errors:
        raise ValueError("; ".join(errors))
    return validated


def _constant_assignment(line, constants):
    match = ASSIGN_RE.match(line)
    if match:
        names = [name.strip() for name in match[1].split(",")]
        if any(name in constants for name in names):
            values = [value.strip() for value in match[3].split(",")]
            if len(values) != len(names):
                raise ValueError(f"cannot parse constant assignment: {line.strip()}")
            return match, names, values
    return None


def read_constants(path: Path, constants) -> dict:
    """Read defaults using the same assignment syntax as the apply step."""
    defaults = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        assignment = _constant_assignment(line, constants)
        if assignment is None:
            continue
        _, names, values = assignment
        for name, value in zip(names, values):
            if name in constants:
                default = float(value)
                if not math.isfinite(default):
                    raise ValueError(f"{path}: {name} must be finite")
                defaults[name] = default
    missing = sorted(set(constants) - defaults.keys())
    if missing:
        raise ValueError(f"constants not found in {path.name}: {', '.join(missing)}")
    return defaults


def update_make_parts(path: Path, updates: dict) -> list:
    """Rewrite only matching constant assignments in make_parts.py."""
    lines = path.read_text(encoding="utf-8").splitlines(keepends=True)
    found, changes, new_lines = set(), [], []

    for line in lines:
        assignment = _constant_assignment(line, updates)
        if assignment is None:
            new_lines.append(line)
            continue
        match, names, vals = assignment
        lhs, eq, _, comment, eol = match.groups()

        new_vals, changed = [], False
        for name, cur_str in zip(names, vals):
            if name in updates:
                found.add(name)
                cur_val, new_val = float(cur_str), updates[name]
                if cur_val != new_val:
                    new_vals.append(str(new_val))
                    changes.append((name, cur_val, new_val))
                    changed = True
                    continue
            new_vals.append(cur_str)

        new_lines.append(f"{lhs}{eq}{', '.join(new_vals)}{comment or ''}{eol}" if changed else line)

    missing = sorted(set(updates) - found)
    if missing:
        raise ValueError(f"constants not found in {path.name}: {', '.join(missing)}")
    if changes:
        path.write_text("".join(new_lines), encoding="utf-8")
    return changes


def run_check(python_bin: str, script: Path) -> bool:
    print(f"\n--- Running {script.name} ---")
    proc = subprocess.run([python_bin, str(script)], cwd=CAD_DIR.parent)
    ok = proc.returncode == 0
    print(f"{script.name}: {'PASS' if ok else 'FAIL'}")
    return ok


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description="Apply measured dimensions JSON to cad/make_parts.py and verify CAD."
    )
    parser.add_argument(
        "json_path",
        nargs="?",
        default=str(DEFAULT_JSON),
        help="Path to measurements JSON (default: cad/measurements_sample.json)",
    )
    args = parser.parse_args(argv)

    try:
        measurements = load_and_validate(Path(args.json_path))
    except ValueError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    const_updates = {CONSTANT_MAP[k]: v for k, v in measurements.items() if k in CONSTANT_MAP}
    manual_items = [(k, v) for k, v in measurements.items() if k not in CONSTANT_MAP]

    try:
        changes = update_make_parts(MAKE_PARTS, const_updates) if const_updates else []
    except ValueError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    if changes:
        for name, old_val, new_val in changes:
            print(f"Updated {name}: {old_val} -> {new_val} mm")
    else:
        print("No constant values changed in cad/make_parts.py.")
    for key, val in manual_items:
        print(f"{key} = {val:g} mm (recorded, apply manually in v1)")

    python_bin = str(VENV_PYTHON) if VENV_PYTHON.exists() else sys.executable
    dim_ok = run_check(python_bin, CAD_DIR / "check_dimensions.py")
    asm_ok = run_check(python_bin, CAD_DIR / "assembly_check.py")
    overall = dim_ok and asm_ok
    print(f"\nOverall CAD checks: {'PASS' if overall else 'FAIL'}")
    return 0 if overall else 1


if __name__ == "__main__":
    sys.exit(main())
