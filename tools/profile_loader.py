#!/usr/bin/env python3
"""Reader and validator for individual robot profile v1 JSON files.

Validates schema structure, status/value consistency, and provenance rules,
including rejecting invented measured values (any field with status="measured"
must carry a real source note rather than empty or placeholder provenance).
"""

from __future__ import annotations

import json
import math
import re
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

# Physical bounds (mm) mirroring cad/apply_measurements.py RANGES.
MEASURED_GEOMETRY_BOUNDS: dict[str, tuple[float, float]] = {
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

SERVO_DEFAULT_KEYS = ("servo_center", "pwm_freq", "pulse_min", "pulse_max")

MASS_KEYS = (
    "total_estimated",
    "budget_min",
    "budget_max",
    "servo_unit",
    "electronics_and_wiring",
    "battery_and_ubec",
    "printed_frame",
    "total_measured",
)

POWER_KEYS = (
    "battery_type",
    "battery_nominal_voltage",
    "servo_rail_regulator",
    "ubec_model",
    "servo_rail_min_voltage_under_load",
)

BOARD_SCHEMA: dict[str, tuple[str, ...]] = {
    "controller": ("model", "usb_connector", "usb_serial_ic", "bootloader_fqbn"),
    "pwm_driver": ("model", "i2c_address", "board_revision"),
    "imu": ("model",),
}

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


class ProfileValidationError(ValueError):
    """Raised when an individual robot profile fails validation."""

    def __init__(self, errors: list[str]) -> None:
        self.errors = list(errors)
        summary = "\n".join(f"  - {err}" for err in self.errors)
        super().__init__(f"Profile validation failed ({len(self.errors)} errors):\n{summary}")


def _is_finite_number(value: Any) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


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


def _validate_field(path: str, field: Any, errors: list[str]) -> bool:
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

    value = field["value"]
    unit = field["unit"]
    status = field["status"]
    prov = field["provenance"]

    if not _is_nonempty_str(unit):
        errors.append(f"{path}.unit: must be a non-empty string")

    if status not in VALID_STATUSES:
        errors.append(
            f"{path}.status: invalid status {status!r} "
            f"(allowed: {sorted(VALID_STATUSES)})"
        )
        return False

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
    if note is not None and not isinstance(note, str):
        errors.append(f"{path}.provenance.note: must be string or null")
    if recorded_at is not None:
        if not isinstance(recorded_at, str) or not DATE_RE.match(recorded_at):
            errors.append(
                f"{path}.provenance.recorded_at: must be YYYY-MM-DD string or null"
            )

    if status == "unmeasured":
        if value is not None:
            errors.append(
                f"{path}: status is 'unmeasured' so value must be null (got {value!r})"
            )
    elif status == "measured":
        if value is None or (isinstance(value, str) and not value.strip()):
            errors.append(f"{path}: status is 'measured' so value must be non-null")
        if not _is_nonempty_str(source) or not _is_nonempty_str(note):
            errors.append(
                f"{path}: status 'measured' requires non-empty provenance.source "
                f"and provenance.note (measured values without a source note are rejected)"
            )
        else:
            for prov_field, text in (("source", source), ("note", note)):
                match = _INVENTED_PROVENANCE_RE.search(text)
                if match:
                    errors.append(
                        f"{path}.provenance.{prov_field}: contains non-measurement "
                        f"placeholder/assumption marker {match.group(0)!r}"
                    )
    else:
        # default, estimated, confirmed
        if value is None or (isinstance(value, str) and not value.strip()):
            errors.append(f"{path}: status {status!r} requires a non-null value")
        if not _is_nonempty_str(source):
            errors.append(
                f"{path}.provenance.source: status {status!r} requires a non-empty source"
            )
        if not _is_nonempty_str(note):
            errors.append(
                f"{path}.provenance.note: status {status!r} requires a non-empty note"
            )

    return True


def _require_dict(parent: dict[str, Any], key: str, path: str, errors: list[str]) -> dict[str, Any] | None:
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
            _check_keys_present(
                g_defaults, GEOMETRY_DEFAULT_KEYS, "geometry.defaults", errors
            )
            for key in GEOMETRY_DEFAULT_KEYS:
                if key not in g_defaults:
                    continue
                path = f"geometry.defaults.{key}"
                if _validate_field(path, g_defaults[key], errors):
                    val = g_defaults[key]["value"]
                    if val is not None:
                        if not _is_finite_number(val):
                            errors.append(f"{path}.value: expected finite number")
                        elif key != "hip_z" and val <= 0:
                            errors.append(f"{path}.value: must be > 0 (got {val})")

        g_measured = _require_dict(geometry, "measured", "geometry.measured", errors)
        if g_measured is not None:
            _check_keys_present(
                g_measured,
                tuple(MEASURED_GEOMETRY_BOUNDS.keys()),
                "geometry.measured",
                errors,
            )
            for key, (lo, hi) in MEASURED_GEOMETRY_BOUNDS.items():
                if key not in g_measured:
                    continue
                path = f"geometry.measured.{key}"
                if _validate_field(path, g_measured[key], errors):
                    status = g_measured[key]["status"]
                    if status not in ("unmeasured", "measured"):
                        errors.append(
                            f"{path}.status: measured geometry slot must be "
                            f"'unmeasured' or 'measured' (got {status!r})"
                        )
                    val = g_measured[key]["value"]
                    if val is not None:
                        if not _is_finite_number(val):
                            errors.append(f"{path}.value: expected finite number")
                        elif not (lo <= float(val) <= hi):
                            errors.append(
                                f"{path}.value: {val} mm outside plausible range "
                                f"[{lo:g}, {hi:g}]"
                            )

    # ---- servos ----
    servos = _require_dict(profile, "servos", "servos", errors)
    if servos is not None:
        _check_keys_present(servos, ("defaults", "legs"), "servos", errors)

        s_defaults = _require_dict(servos, "defaults", "servos.defaults", errors)
        if s_defaults is not None:
            _check_keys_present(
                s_defaults, SERVO_DEFAULT_KEYS, "servos.defaults", errors
            )
            for key in SERVO_DEFAULT_KEYS:
                if key not in s_defaults:
                    continue
                path = f"servos.defaults.{key}"
                if _validate_field(path, s_defaults[key], errors):
                    val = s_defaults[key]["value"]
                    if val is not None and not _is_finite_number(val):
                        errors.append(f"{path}.value: expected finite number")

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
                    _check_keys_present(jobj, JOINT_FIELDS, jpath, errors)

                    for jf in JOINT_FIELDS:
                        if jf not in jobj:
                            continue
                        _validate_field(f"{jpath}.{jf}", jobj[jf], errors)

                    # Domain validation on joint fields
                    if "channel" in jobj and isinstance(jobj["channel"], dict):
                        ch = jobj["channel"].get("value")
                        if ch is not None:
                            if isinstance(ch, bool) or not isinstance(ch, int) or not (0 <= ch <= 7):
                                errors.append(
                                    f"{jpath}.channel.value: must be integer in 0..7 (got {ch!r})"
                                )
                            elif ch in seen_channels:
                                errors.append(
                                    f"{jpath}.channel.value: duplicate channel {ch} "
                                    f"(already used by {seen_channels[ch]})"
                                )
                            else:
                                seen_channels[ch] = jpath

                    if "direction" in jobj and isinstance(jobj["direction"], dict):
                        d = jobj["direction"].get("value")
                        if d is not None:
                            if isinstance(d, bool) or not isinstance(d, int) or d not in (-1, 1):
                                errors.append(
                                    f"{jpath}.direction.value: must be +1 or -1 (got {d!r})"
                                )

                    if "offset" in jobj and isinstance(jobj["offset"], dict):
                        off = jobj["offset"].get("value")
                        if off is not None:
                            if not _is_finite_number(off) or not (-180.0 <= float(off) <= 180.0):
                                errors.append(
                                    f"{jpath}.offset.value: must be finite number in [-180, 180]"
                                )

                    rmin = (
                        jobj["range_min"].get("value")
                        if isinstance(jobj.get("range_min"), dict)
                        else None
                    )
                    rmax = (
                        jobj["range_max"].get("value")
                        if isinstance(jobj.get("range_max"), dict)
                        else None
                    )
                    for rname, rval in (("range_min", rmin), ("range_max", rmax)):
                        if rval is not None:
                            if not _is_finite_number(rval) or not (0.0 <= float(rval) <= 180.0):
                                errors.append(
                                    f"{jpath}.{rname}.value: must be finite number in [0, 180]"
                                )
                    if _is_finite_number(rmin) and _is_finite_number(rmax):
                        if float(rmin) >= float(rmax):
                            errors.append(
                                f"{jpath}: range_min ({rmin}) must be < range_max ({rmax})"
                            )

    # ---- mass ----
    mass = _require_dict(profile, "mass", "mass", errors)
    if mass is not None:
        _check_keys_present(mass, MASS_KEYS, "mass", errors)
        vals: dict[str, float] = {}
        for key in MASS_KEYS:
            if key not in mass:
                continue
            path = f"mass.{key}"
            if _validate_field(path, mass[key], errors):
                val = mass[key]["value"]
                if val is not None:
                    if not _is_finite_number(val) or float(val) <= 0.0:
                        errors.append(f"{path}.value: must be positive finite number")
                    else:
                        vals[key] = float(val)
        if {"budget_min", "budget_max", "total_estimated"} <= vals.keys():
            if not (vals["budget_min"] <= vals["total_estimated"] <= vals["budget_max"]):
                errors.append(
                    f"mass.total_estimated ({vals['total_estimated']} g) outside "
                    f"budget [{vals['budget_min']}, {vals['budget_max']}] g"
                )
        component_keys = {
            "servo_unit",
            "electronics_and_wiring",
            "battery_and_ubec",
            "printed_frame",
            "total_estimated",
        }
        if component_keys <= vals.keys():
            comp_sum = (
                8 * vals["servo_unit"]
                + vals["electronics_and_wiring"]
                + vals["battery_and_ubec"]
                + vals["printed_frame"]
            )
            if abs(comp_sum - vals["total_estimated"]) > 0.5:
                errors.append(
                    f"mass.total_estimated ({vals['total_estimated']} g) disagrees "
                    f"with component sum ({comp_sum:.1f} g)"
                )

    # ---- power ----
    power = _require_dict(profile, "power", "power", errors)
    if power is not None:
        _check_keys_present(power, POWER_KEYS, "power", errors)
        for key in POWER_KEYS:
            if key not in power:
                continue
            path = f"power.{key}"
            if _validate_field(path, power[key], errors):
                val = power[key]["value"]
                if val is not None:
                    if key in ("battery_nominal_voltage", "servo_rail_min_voltage_under_load"):
                        if not _is_finite_number(val) or float(val) <= 0.0:
                            errors.append(f"{path}.value: must be positive finite number")
                    elif not _is_nonempty_str(val):
                        errors.append(f"{path}.value: must be a non-empty string")

    # ---- boards ----
    boards = _require_dict(profile, "boards", "boards", errors)
    if boards is not None:
        _check_keys_present(boards, tuple(BOARD_SCHEMA.keys()), "boards", errors)
        for group, fields in BOARD_SCHEMA.items():
            gpath = f"boards.{group}"
            gobj = _require_dict(boards, group, gpath, errors)
            if gobj is None:
                continue
            _check_keys_present(gobj, fields, gpath, errors)
            for key in fields:
                if key not in gobj:
                    continue
                path = f"{gpath}.{key}"
                if _validate_field(path, gobj[key], errors):
                    val = gobj[key]["value"]
                    if val is not None:
                        if not _is_nonempty_str(val):
                            errors.append(f"{path}.value: must be a non-empty string")
                        elif key == "i2c_address" and not HEX_ADDR_RE.match(val):
                            errors.append(
                                f"{path}.value: expected hex I2C address like '0x40' "
                                f"(got {val!r})"
                            )

    return errors


def load_profile(
    path: Path | str | None = None, *, validate: bool = True
) -> dict[str, Any]:
    """Load an individual profile JSON file and optionally validate it."""
    profile_path = Path(path) if path is not None else DEFAULT_PROFILE_PATH
    try:
        data = json.loads(profile_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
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
    return {
        key: float(field["value"])
        for key, field in profile["geometry"]["defaults"].items()
    }


def get_measured_geometry(profile: dict[str, Any]) -> dict[str, float | None]:
    """Return measured geometry slots (mm), with None for unmeasured entries."""
    return {
        key: (None if field["value"] is None else float(field["value"]))
        for key, field in profile["geometry"]["measured"].items()
    }


def export_cad_measurements(profile: dict[str, Any]) -> dict[str, float]:
    """Return only populated measured geometry fields for cad/apply_measurements.py."""
    return {
        key: float(field["value"])
        for key, field in profile["geometry"]["measured"].items()
        if field["status"] == "measured" and field["value"] is not None
    }


def get_servo_calibration(
    profile: dict[str, Any],
) -> dict[str, dict[str, dict[str, float | int | None]]]:
    """Return per-leg hip/knee channel, direction, offset, and range values."""
    out: dict[str, dict[str, dict[str, float | int | None]]] = {}
    for leg in LEGS:
        out[leg] = {}
        for joint in JOINTS:
            jobj = profile["servos"]["legs"][leg][joint]
            out[leg][joint] = {
                key: jobj[key]["value"] for key in JOINT_FIELDS
            }
    return out


def get_mass_summary(profile: dict[str, Any]) -> dict[str, float | None]:
    """Return mass estimates and total_measured (grams)."""
    return {
        key: (None if field["value"] is None else float(field["value"]))
        for key, field in profile["mass"].items()
    }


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
