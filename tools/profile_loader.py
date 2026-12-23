#!/usr/bin/env python3
"""Reader and validator for individual robot profile v1 JSON files.

Validates schema structure, per-field allowed statuses and units, value bounds,
and provenance rules, including rejecting invented measured values (any field
with status="measured" must carry a real source note rather than empty or
placeholder provenance).
"""

from __future__ import annotations

import importlib.util
import json
import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterator

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PROFILE_PATH = REPO_ROOT / "profile" / "mini_quadruped_profile.json"

SCHEMA_VERSION = "1.0"
PROFILE_VERSION = 1

VALID_STATUSES = frozenset(
    {"unmeasured", "measured", "default", "estimated", "confirmed"}
)
FIELD_KEYS = frozenset({"value", "unit", "status", "provenance"})
PROVENANCE_REQUIRED_KEYS = frozenset({"source", "note"})
PROVENANCE_ALLOWED_KEYS = frozenset({"source", "note", "recorded_at"})

LEGS = ("FL", "FR", "RL", "RR")
JOINTS = ("hip", "knee")
JOINT_FIELDS = ("channel", "direction", "offset", "range_min", "range_max")

_S_DEFAULT = frozenset({"default"})
_S_ESTIMATED = frozenset({"estimated"})
_S_CONFIRMED = frozenset({"confirmed"})
_S_MEASURABLE = frozenset({"unmeasured", "measured"})
_S_DEFAULT_OR_MEASURED = frozenset({"default", "measured"})

DATE_RE = re.compile(r"^\d{4}-\d{2}-\d{2}$")
HEX_ADDR_RE = re.compile(r"^0x[0-9a-fA-F]{2}$")

# Markers indicating assumed, placeholder, or non-measured provenance on a
# field marked status="measured".
_INVENTED_PROVENANCE_RE = re.compile(
    r"(?:"
    r"\b(?:tbd|todo|unknown|assumed|estimated|estimate|placeholder|dummy|"
    r"invented|guessed|guess|unmeasured|pending|fake|mock|typical)\b"
    r"|(?<![A-Za-z0-9])n/a(?![A-Za-z0-9])"
    r"|\bnot\s+measured\b"
    r"|measurements_sample\.json"
    r")",
    re.IGNORECASE,
)


def _load_cad_ranges() -> dict[str, tuple[float, float]]:
    path = REPO_ROOT / "cad" / "apply_measurements.py"
    spec = importlib.util.spec_from_file_location("_cad_apply_measurements", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"failed to load CAD measurement bounds from {path}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return dict(mod.RANGES)


MEASURED_GEOMETRY_BOUNDS: dict[str, tuple[float, float]] = _load_cad_ranges()


@dataclass(frozen=True)
class FieldSpec:
    unit: str
    statuses: frozenset[str]
    kind: str  # float | pos_float | range_float | int_channel | sign | str | hex_addr
    bounds: tuple[float, float] | None = None


GEOMETRY_DEFAULT_KEYS = (
    "upper_link_l1",
    "lower_link_l2",
    "hip_x",
    "hip_y",
    "hip_z",
    "link_y_offset",
    "hip_height",
    "deck_l",
    "deck_w",
    "deck_t",
    "deck_gap",
)

GEOMETRY_DEFAULT_SPECS: dict[str, FieldSpec] = {
    key: FieldSpec("mm", _S_DEFAULT, "float" if key == "hip_z" else "pos_float")
    for key in GEOMETRY_DEFAULT_KEYS
}

MEASURED_GEOMETRY_SPECS: dict[str, FieldSpec] = {
    key: FieldSpec("mm", _S_MEASURABLE, "range_float", bounds)
    for key, bounds in MEASURED_GEOMETRY_BOUNDS.items()
}

SERVO_DEFAULT_SPECS: dict[str, FieldSpec] = {
    "servo_center": FieldSpec("deg", _S_DEFAULT, "range_float", (0.0, 180.0)),
    "pwm_freq": FieldSpec("Hz", _S_DEFAULT, "pos_float"),
    "pulse_min": FieldSpec("us", _S_DEFAULT, "pos_float"),
    "pulse_max": FieldSpec("us", _S_DEFAULT, "pos_float"),
}
SERVO_DEFAULT_KEYS = tuple(SERVO_DEFAULT_SPECS.keys())


def _joint_field_specs(joint: str) -> dict[str, FieldSpec]:
    return {
        "channel": FieldSpec("channel", _S_DEFAULT_OR_MEASURED, "int_channel", (0, 7)),
        "direction": FieldSpec("sign", _S_MEASURABLE, "sign"),
        "offset": FieldSpec(
            "deg",
            _S_DEFAULT_OR_MEASURED if joint == "knee" else _S_MEASURABLE,
            "range_float",
            (-180.0, 180.0),
        ),
        "range_min": FieldSpec("deg", _S_MEASURABLE, "range_float", (0.0, 180.0)),
        "range_max": FieldSpec("deg", _S_MEASURABLE, "range_float", (0.0, 180.0)),
    }


MASS_SPECS: dict[str, FieldSpec] = {
    "total_estimated": FieldSpec("g", _S_ESTIMATED, "pos_float"),
    "budget_min": FieldSpec("g", _S_ESTIMATED, "pos_float"),
    "budget_max": FieldSpec("g", _S_ESTIMATED, "pos_float"),
    "servo_unit": FieldSpec("g", _S_ESTIMATED, "pos_float"),
    "electronics_and_wiring": FieldSpec("g", _S_ESTIMATED, "pos_float"),
    "battery_and_ubec": FieldSpec("g", _S_ESTIMATED, "pos_float"),
    "printed_frame": FieldSpec("g", _S_ESTIMATED, "pos_float"),
    "total_measured": FieldSpec("g", _S_MEASURABLE, "pos_float"),
}
MASS_KEYS = tuple(MASS_SPECS.keys())

POWER_SPECS: dict[str, FieldSpec] = {
    "battery_type": FieldSpec("text", _S_CONFIRMED, "str"),
    "battery_nominal_voltage": FieldSpec("V", _S_CONFIRMED, "pos_float"),
    "servo_rail_regulator": FieldSpec("text", _S_CONFIRMED, "str"),
    "ubec_model": FieldSpec("text", _S_MEASURABLE, "str"),
    "servo_rail_min_voltage_under_load": FieldSpec("V", _S_MEASURABLE, "pos_float"),
}
POWER_KEYS = tuple(POWER_SPECS.keys())

BOARD_SPECS: dict[str, dict[str, FieldSpec]] = {
    "controller": {
        "model": FieldSpec("text", _S_CONFIRMED, "str"),
        "usb_connector": FieldSpec("text", _S_CONFIRMED, "str"),
        "usb_serial_ic": FieldSpec("text", _S_MEASURABLE, "str"),
        "bootloader_fqbn": FieldSpec("text", _S_MEASURABLE, "str"),
    },
    "pwm_driver": {
        "model": FieldSpec("text", _S_CONFIRMED, "str"),
        "i2c_address": FieldSpec("hex", _S_DEFAULT_OR_MEASURED, "hex_addr"),
        "board_revision": FieldSpec("text", _S_MEASURABLE, "str"),
    },
    "imu": {
        "model": FieldSpec("text", _S_MEASURABLE, "str"),
    },
}
BOARD_SCHEMA: dict[str, tuple[str, ...]] = {
    group: tuple(specs.keys()) for group, specs in BOARD_SPECS.items()
}


class ProfileValidationError(ValueError):
    """Raised when an individual robot profile fails validation."""

    def __init__(self, errors: list[str]) -> None:
        self.errors = list(errors)
        summary = "\n".join(f"  - {err}" for err in self.errors)
        super().__init__(
            f"Profile validation failed ({len(self.errors)} errors):\n{summary}"
        )


def _safe_repr(value: Any) -> str:
    try:
        return repr(value)
    except ValueError:
        return f"<{type(value).__name__} too large to format>"


def _to_finite_float(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        num = float(value)
    except (OverflowError, ValueError):
        return None
    return num if math.isfinite(num) else None


def _is_finite_number(value: Any) -> bool:
    return _to_finite_float(value) is not None


def _is_nonempty_str(value: Any) -> bool:
    return isinstance(value, str) and bool(value.strip())


def _is_field_object(obj: Any) -> bool:
    return isinstance(obj, dict) and (
        set(obj.keys()) == FIELD_KEYS
        or bool(set(obj.keys()) & FIELD_KEYS)
        and all(not isinstance(v, dict) or k == "provenance" for k, v in obj.items())
    )


def iter_fields(profile: dict[str, Any]) -> Iterator[tuple[str, dict[str, Any]]]:
    """Yield (dotted_path, field_dict) for every field in the profile sections."""
    sections = ("geometry", "servos", "mass", "power", "boards")

    def _walk(node: Any, prefix: str) -> Iterator[tuple[str, dict[str, Any]]]:
        if not isinstance(node, dict):
            return
        if _is_field_object(node):
            yield prefix, node
            return
        for key, child in node.items():
            child_path = f"{prefix}.{key}" if prefix else key
            yield from _walk(child, child_path)

    for section in sections:
        if section in profile and isinstance(profile[section], dict):
            yield from _walk(profile[section], section)


def _validate_value(path: str, val: Any, spec: FieldSpec, errors: list[str]) -> bool:
    if spec.kind == "float":
        if _to_finite_float(val) is None:
            errors.append(f"{path}.value: expected finite number")
            return False
        return True
    if spec.kind == "pos_float":
        num = _to_finite_float(val)
        if num is None or num <= 0.0:
            errors.append(
                f"{path}.value: must be positive finite number (got {_safe_repr(val)})"
            )
            return False
        return True
    if spec.kind == "range_float":
        assert spec.bounds is not None
        lo, hi = spec.bounds
        num = _to_finite_float(val)
        if num is None:
            errors.append(f"{path}.value: expected finite number")
            return False
        if not (lo <= num <= hi):
            errors.append(
                f"{path}.value: {val} {spec.unit} outside plausible range "
                f"[{lo:g}, {hi:g}]"
            )
            return False
        return True
    if spec.kind == "int_channel":
        assert spec.bounds is not None
        lo, hi = int(spec.bounds[0]), int(spec.bounds[1])
        if isinstance(val, bool) or not isinstance(val, int) or not (lo <= val <= hi):
            errors.append(
                f"{path}.value: must be integer in {lo}..{hi} (got {_safe_repr(val)})"
            )
            return False
        return True
    if spec.kind == "sign":
        if isinstance(val, bool) or not isinstance(val, int) or val not in (-1, 1):
            errors.append(
                f"{path}.value: must be +1 or -1 (got {_safe_repr(val)})"
            )
            return False
        return True
    if spec.kind == "str":
        if not _is_nonempty_str(val):
            errors.append(f"{path}.value: must be a non-empty string")
            return False
        return True
    if spec.kind == "hex_addr":
        if not _is_nonempty_str(val) or not HEX_ADDR_RE.match(val):
            errors.append(
                f"{path}.value: expected hex I2C address like '0x40' (got {val!r})"
            )
            return False
        return True
    raise ValueError(f"unknown field kind: {spec.kind}")


def _validate_field(
    path: str, field: Any, spec: FieldSpec, errors: list[str]
) -> bool:
    if not isinstance(field, dict):
        errors.append(f"{path}: expected field object, got {type(field).__name__}")
        return False

    keys = set(field.keys())
    missing = sorted(FIELD_KEYS - keys)
    extra = sorted(keys - FIELD_KEYS)
    if missing:
        errors.append(f"{path}: missing required keys {missing}")
    if extra:
        errors.append(f"{path}: unexpected keys {extra}")
    if missing or extra:
        return False

    ok = True
    value = field["value"]
    unit = field["unit"]
    status = field["status"]
    prov = field["provenance"]

    if not isinstance(unit, str) or unit != spec.unit:
        errors.append(f"{path}.unit: expected {spec.unit!r}, got {unit!r}")
        ok = False

    if not isinstance(status, str):
        errors.append(f"{path}.status: expected string, got {type(status).__name__}")
        return False
    if status not in VALID_STATUSES:
        errors.append(
            f"{path}.status: invalid status {status!r} "
            f"(allowed: {sorted(VALID_STATUSES)})"
        )
        return False
    if status not in spec.statuses:
        errors.append(
            f"{path}.status: {status!r} is not allowed for this field "
            f"(allowed: {sorted(spec.statuses)})"
        )
        ok = False

    if not isinstance(prov, dict):
        errors.append(f"{path}.provenance: expected object, got {type(prov).__name__}")
        return False

    prov_keys = set(prov.keys())
    prov_missing = sorted(PROVENANCE_REQUIRED_KEYS - prov_keys)
    prov_extra = sorted(prov_keys - PROVENANCE_ALLOWED_KEYS)
    if prov_missing:
        errors.append(f"{path}.provenance: missing keys {prov_missing}")
    if prov_extra:
        errors.append(f"{path}.provenance: unexpected keys {prov_extra}")
    if prov_missing or prov_extra:
        return False

    source = prov["source"]
    note = prov["note"]
    recorded_at = prov.get("recorded_at")

    if source is not None and not isinstance(source, str):
        errors.append(f"{path}.provenance.source: must be string or null")
        ok = False
    if note is not None and not isinstance(note, str):
        errors.append(f"{path}.provenance.note: must be string or null")
        ok = False
    if recorded_at is not None:
        if not isinstance(recorded_at, str) or not DATE_RE.match(recorded_at):
            errors.append(
                f"{path}.provenance.recorded_at: must be YYYY-MM-DD string or null"
            )
            ok = False

    if status == "unmeasured":
        if value is not None:
            errors.append(
                f"{path}: status is 'unmeasured' so value must be null (got {value!r})"
            )
            ok = False
        if "unmeasured" not in spec.statuses and value is None:
            errors.append(f"{path}.value: required field cannot be null")
            ok = False
    elif status == "measured":
        if value is None or (isinstance(value, str) and not value.strip()):
            errors.append(f"{path}: status is 'measured' so value must be non-null")
            ok = False
        if not _is_nonempty_str(source) or not _is_nonempty_str(note):
            errors.append(
                f"{path}: status 'measured' requires non-empty provenance.source "
                f"and provenance.note (measured values without a source note are rejected)"
            )
            ok = False
        else:
            for prov_field, text in (("source", source), ("note", note)):
                match = _INVENTED_PROVENANCE_RE.search(text)
                if match:
                    errors.append(
                        f"{path}.provenance.{prov_field}: contains non-measurement "
                        f"placeholder/assumption marker {match.group(0)!r}"
                    )
                    ok = False
    else:
        if value is None or (isinstance(value, str) and not value.strip()):
            errors.append(f"{path}: status {status!r} requires a non-null value")
            ok = False
        if not _is_nonempty_str(source):
            errors.append(
                f"{path}.provenance.source: status {status!r} requires a non-empty source"
            )
            ok = False
        if not _is_nonempty_str(note):
            errors.append(
                f"{path}.provenance.note: status {status!r} requires a non-empty note"
            )
            ok = False

    if value is not None:
        if not _validate_value(path, value, spec, errors):
            ok = False

    return ok


def _require_dict(
    parent: dict[str, Any], key: str, path: str, errors: list[str]
) -> dict[str, Any] | None:
    obj = parent.get(key)
    if not isinstance(obj, dict):
        errors.append(f"{path}: expected object")
        return None
    return obj


def _check_keys_present(
    section: dict[str, Any],
    expected: tuple[str, ...],
    path: str,
    errors: list[str],
) -> None:
    actual = set(section.keys())
    expected_set = set(expected)
    missing = sorted(expected_set - actual)
    extra = sorted(actual - expected_set)
    if missing:
        errors.append(f"{path}: missing required keys {missing}")
    if extra:
        errors.append(f"{path}: unexpected keys {extra}")


def _validate_section_fields(
    section: dict[str, Any],
    specs: dict[str, FieldSpec],
    prefix: str,
    errors: list[str],
) -> dict[str, Any]:
    _check_keys_present(section, tuple(specs.keys()), prefix, errors)
    valid_values: dict[str, Any] = {}
    for key, spec in specs.items():
        if key not in section:
            continue
        if _validate_field(f"{prefix}.{key}", section[key], spec, errors):
            val = section[key]["value"]
            if val is not None:
                valid_values[key] = val
    return valid_values


def validate_profile(profile: Any) -> list[str]:
    """Validate an individual profile dict and return a list of error strings."""
    errors: list[str] = []
    if not isinstance(profile, dict):
        return [f"profile root: expected JSON object, got {type(profile).__name__}"]

    if profile.get("schema_version") != SCHEMA_VERSION:
        errors.append(
            f"schema_version: expected {SCHEMA_VERSION!r}, "
            f"got {profile.get('schema_version')!r}"
        )
    pv = profile.get("profile_version")
    if isinstance(pv, bool) or pv != PROFILE_VERSION:
        errors.append(
            f"profile_version: expected integer {PROFILE_VERSION}, got {pv!r}"
        )
    for meta_key in ("robot_id", "unit_id", "description"):
        if not _is_nonempty_str(profile.get(meta_key)):
            errors.append(f"{meta_key}: must be a non-empty string")

    # ---- geometry ----
    geometry = _require_dict(profile, "geometry", "geometry", errors)
    if geometry is not None:
        _check_keys_present(geometry, ("defaults", "measured"), "geometry", errors)
        g_defaults = _require_dict(geometry, "defaults", "geometry.defaults", errors)
        if g_defaults is not None:
            _validate_section_fields(
                g_defaults, GEOMETRY_DEFAULT_SPECS, "geometry.defaults", errors
            )
        g_measured = _require_dict(geometry, "measured", "geometry.measured", errors)
        if g_measured is not None:
            _validate_section_fields(
                g_measured, MEASURED_GEOMETRY_SPECS, "geometry.measured", errors
            )

    # ---- servos ----
    servos = _require_dict(profile, "servos", "servos", errors)
    if servos is not None:
        _check_keys_present(servos, ("defaults", "legs"), "servos", errors)
        s_defaults = _require_dict(servos, "defaults", "servos.defaults", errors)
        if s_defaults is not None:
            sd_vals = _validate_section_fields(
                s_defaults, SERVO_DEFAULT_SPECS, "servos.defaults", errors
            )
            if "pulse_min" in sd_vals and "pulse_max" in sd_vals:
                pmin = _to_finite_float(sd_vals["pulse_min"])
                pmax = _to_finite_float(sd_vals["pulse_max"])
                if pmin is not None and pmax is not None and pmin >= pmax:
                    errors.append(
                        f"servos.defaults: pulse_min ({sd_vals['pulse_min']}) must be "
                        f"< pulse_max ({sd_vals['pulse_max']})"
                    )

        legs = _require_dict(servos, "legs", "servos.legs", errors)
        if legs is not None:
            _check_keys_present(legs, LEGS, "servos.legs", errors)
            seen_channels: dict[int, str] = {}
            for leg in LEGS:
                leg_obj = _require_dict(legs, leg, f"servos.legs.{leg}", errors)
                if leg_obj is None:
                    continue
                _check_keys_present(leg_obj, JOINTS, f"servos.legs.{leg}", errors)
                for joint in JOINTS:
                    jpath = f"servos.legs.{leg}.{joint}"
                    jobj = _require_dict(leg_obj, joint, jpath, errors)
                    if jobj is None:
                        continue
                    jvals = _validate_section_fields(
                        jobj, _joint_field_specs(joint), jpath, errors
                    )
                    if "channel" in jvals:
                        ch = jvals["channel"]
                        if ch in seen_channels:
                            errors.append(
                                f"{jpath}.channel.value: duplicate channel {ch} "
                                f"(already used by {seen_channels[ch]})"
                            )
                        else:
                            seen_channels[ch] = jpath
                    if "range_min" in jvals and "range_max" in jvals:
                        rmin = _to_finite_float(jvals["range_min"])
                        rmax = _to_finite_float(jvals["range_max"])
                        if rmin is not None and rmax is not None and rmin >= rmax:
                            errors.append(
                                f"{jpath}: range_min ({jvals['range_min']}) must be "
                                f"< range_max ({jvals['range_max']})"
                            )

    # ---- mass ----
    mass = _require_dict(profile, "mass", "mass", errors)
    if mass is not None:
        mvals: dict[str, float] = {}
        for k, v in _validate_section_fields(mass, MASS_SPECS, "mass", errors).items():
            num = _to_finite_float(v)
            if num is not None:
                mvals[k] = num
        if {"budget_min", "budget_max", "total_estimated"} <= mvals.keys():
            if not (mvals["budget_min"] <= mvals["total_estimated"] <= mvals["budget_max"]):
                errors.append(
                    f"mass.total_estimated ({mvals['total_estimated']} g) outside "
                    f"budget [{mvals['budget_min']}, {mvals['budget_max']}] g"
                )
        component_keys = {
            "servo_unit",
            "electronics_and_wiring",
            "battery_and_ubec",
            "printed_frame",
            "total_estimated",
        }
        if component_keys <= mvals.keys():
            comp_sum = (
                8 * mvals["servo_unit"]
                + mvals["electronics_and_wiring"]
                + mvals["battery_and_ubec"]
                + mvals["printed_frame"]
            )
            if abs(comp_sum - mvals["total_estimated"]) > 0.5:
                errors.append(
                    f"mass.total_estimated ({mvals['total_estimated']} g) disagrees "
                    f"with component sum ({comp_sum:.1f} g)"
                )

    # ---- power ----
    power = _require_dict(profile, "power", "power", errors)
    if power is not None:
        _validate_section_fields(power, POWER_SPECS, "power", errors)

    # ---- boards ----
    boards = _require_dict(profile, "boards", "boards", errors)
    if boards is not None:
        _check_keys_present(boards, tuple(BOARD_SPECS.keys()), "boards", errors)
        for group, specs in BOARD_SPECS.items():
            gpath = f"boards.{group}"
            gobj = _require_dict(boards, group, gpath, errors)
            if gobj is not None:
                _validate_section_fields(gobj, specs, gpath, errors)

    return errors


def _unique_json_object(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key {key!r}")
        result[key] = value
    return result


def load_profile(
    path: Path | str | None = None, *, validate: bool = True
) -> dict[str, Any]:
    """Load an individual profile JSON file and optionally validate it."""
    profile_path = Path(path) if path is not None else DEFAULT_PROFILE_PATH
    try:
        data = json.loads(
            profile_path.read_text(encoding="utf-8"),
            object_pairs_hook=_unique_json_object,
        )
    except (OSError, json.JSONDecodeError, ValueError) as exc:
        raise ValueError(f"failed to load profile {profile_path}: {exc}") from exc

    if validate:
        errors = validate_profile(data)
        if errors:
            raise ProfileValidationError(errors)
    return data


def get_field(profile: dict[str, Any], dotted_path: str) -> dict[str, Any]:
    """Return the field object at a dotted path like 'geometry.defaults.hip_x'."""
    node: Any = profile
    for part in dotted_path.split("."):
        if not isinstance(node, dict) or part not in node:
            raise KeyError(f"profile path not found: {dotted_path}")
        node = node[part]
    if not isinstance(node, dict) or set(node.keys()) != FIELD_KEYS:
        raise KeyError(f"profile path is not a leaf field: {dotted_path}")
    return node


def get_geometry_defaults(profile: dict[str, Any]) -> dict[str, float]:
    """Return geometry default constants in mm keyed by profile field name."""
    out: dict[str, float] = {}
    for key, field in profile["geometry"]["defaults"].items():
        val = field.get("value")
        num = _to_finite_float(val)
        if num is None:
            raise ValueError(
                f"geometry.defaults.{key}.value must be a finite number (got {_safe_repr(val)})"
            )
        if field.get("unit") != "mm":
            raise ValueError(
                f"geometry.defaults.{key}.unit must be 'mm' (got {field.get('unit')!r})"
            )
        out[key] = num
    return out


def get_measured_geometry(profile: dict[str, Any]) -> dict[str, float | None]:
    """Return measured geometry slots (mm), with None for unmeasured entries."""
    out: dict[str, float | None] = {}
    for key, field in profile["geometry"]["measured"].items():
        if field.get("unit") != "mm":
            raise ValueError(
                f"geometry.measured.{key}.unit must be 'mm' (got {field.get('unit')!r})"
            )
        val = field.get("value")
        if val is None:
            out[key] = None
        else:
            num = _to_finite_float(val)
            if num is None:
                raise ValueError(
                    f"geometry.measured.{key}.value must be a finite number (got {_safe_repr(val)})"
                )
            out[key] = num
    return out


def export_cad_measurements(profile: dict[str, Any]) -> dict[str, float]:
    """Return only populated measured geometry fields (mm) for cad/apply_measurements.py."""
    out: dict[str, float] = {}
    for key, field in profile["geometry"]["measured"].items():
        if field.get("status") == "measured" and field.get("value") is not None:
            if field.get("unit") != "mm":
                raise ValueError(
                    f"geometry.measured.{key}.unit must be 'mm' (got {field.get('unit')!r})"
                )
            num = _to_finite_float(field["value"])
            if num is None:
                raise ValueError(
                    f"geometry.measured.{key}.value must be a finite number "
                    f"(got {_safe_repr(field['value'])})"
                )
            out[key] = num
    return out


def get_servo_calibration(
    profile: dict[str, Any],
) -> dict[str, dict[str, dict[str, float | int | None]]]:
    """Return per-leg hip/knee channel, direction, offset, and range values."""
    out: dict[str, dict[str, dict[str, float | int | None]]] = {}
    for leg in LEGS:
        out[leg] = {}
        for joint in JOINTS:
            jobj = profile["servos"]["legs"][leg][joint]
            out[leg][joint] = {key: jobj[key]["value"] for key in JOINT_FIELDS}
    return out


def get_mass_summary(profile: dict[str, Any]) -> dict[str, float | None]:
    """Return mass estimates and total_measured (grams)."""
    out: dict[str, float | None] = {}
    for key, field in profile["mass"].items():
        val = field["value"]
        if val is None:
            out[key] = None
        else:
            num = _to_finite_float(val)
            if num is None:
                raise ValueError(
                    f"mass.{key}.value must be a finite number (got {_safe_repr(val)})"
                )
            out[key] = num
    return out


def get_inventory_summary(profile: dict[str, Any]) -> dict[str, Any]:
    """Return confirmed power and board inventory summary."""
    return {
        "battery_type": profile["power"]["battery_type"]["value"],
        "battery_nominal_voltage_v": profile["power"]["battery_nominal_voltage"]["value"],
        "controller": profile["boards"]["controller"]["model"]["value"],
        "pwm_driver": profile["boards"]["pwm_driver"]["model"]["value"],
        "pwm_i2c_address": profile["boards"]["pwm_driver"]["i2c_address"]["value"],
        "imu": profile["boards"]["imu"]["model"]["value"],
    }
