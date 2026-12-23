#!/usr/bin/env python3
"""Validate individual profile v1 and check defaults against CAD and firmware.

From the repository root, run:
    python3 tools/check_profile.py
    python3 tools/check_profile.py --profile path/to/profile.json

Checks:
  1. Profile JSON passes schema, status, and provenance validation (rejects
     invented measured values lacking a real source note).
  2. Profile geometry defaults match cad/make_parts.py, cad/assembly_check.py,
     software/leg_ik.hpp, and software/gait.hpp.
  3. Profile servo defaults, PCA9685 channels, I2C address, and default knee
     offsets match software/firmware/quadruped_nano/quadruped_nano.ino and
     software/gait.hpp.
  4. Profile mass estimates agree with tools/make_urdf.py.
"""

from __future__ import annotations

import argparse
import ast
import math
import re
import sys
from pathlib import Path
from typing import Any

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import profile_loader as pl

REPO_ROOT = pl.REPO_ROOT
MAKE_PARTS_PATH = REPO_ROOT / "cad" / "make_parts.py"
ASSEMBLY_CHECK_PATH = REPO_ROOT / "cad" / "assembly_check.py"
LEG_IK_PATH = REPO_ROOT / "software" / "leg_ik.hpp"
GAIT_HPP_PATH = REPO_ROOT / "software" / "gait.hpp"
FIRMWARE_PATH = (
    REPO_ROOT / "software" / "firmware" / "quadruped_nano" / "quadruped_nano.ino"
)
MAKE_URDF_PATH = REPO_ROOT / "tools" / "make_urdf.py"


def _eval_numeric_node(node: ast.AST) -> float | None:
    if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)) and not isinstance(node.value, bool):
        return float(node.value)
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.UAdd, ast.USub)):
        inner = _eval_numeric_node(node.operand)
        if inner is None:
            return None
        return inner if isinstance(node.op, ast.UAdd) else -inner
    return None


def parse_python_numeric_constants(path: Path) -> dict[str, float]:
    """Extract top-level numeric constant assignments from a Python file via AST."""
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    constants: dict[str, float] = {}
    for stmt in tree.body:
        if not isinstance(stmt, ast.Assign) or len(stmt.targets) != 1:
            continue
        target = stmt.targets[0]
        if isinstance(target, ast.Name):
            val = _eval_numeric_node(stmt.value)
            if val is not None:
                constants[target.id] = val
        elif isinstance(target, ast.Tuple) and isinstance(stmt.value, ast.Tuple):
            if len(target.elts) != len(stmt.value.elts):
                continue
            for lhs, rhs in zip(target.elts, stmt.value.elts):
                if isinstance(lhs, ast.Name):
                    val = _eval_numeric_node(rhs)
                    if val is not None:
                        constants[lhs.id] = val
    return constants


def _parse_regex_float(text: str, pattern: str, label: str) -> float:
    m = re.search(pattern, text)
    if not m:
        raise ValueError(f"could not find {label}")
    return float(m.group(1))


def _parse_regex_int_list(text: str, pattern: str, label: str) -> list[int]:
    m = re.search(pattern, text)
    if not m:
        raise ValueError(f"could not find {label}")
    return [int(v.strip()) for v in m.group(1).split(",")]


def _parse_regex_float_list(text: str, pattern: str, label: str) -> list[float]:
    m = re.search(pattern, text)
    if not m:
        raise ValueError(f"could not find {label}")
    return [float(v.strip()) for v in m.group(1).split(",")]


def check_profile_consistency(
    profile: dict[str, Any],
    *,
    make_parts_path: Path = MAKE_PARTS_PATH,
    assembly_check_path: Path = ASSEMBLY_CHECK_PATH,
    leg_ik_path: Path = LEG_IK_PATH,
    gait_hpp_path: Path = GAIT_HPP_PATH,
    firmware_path: Path = FIRMWARE_PATH,
    make_urdf_path: Path = MAKE_URDF_PATH,
) -> list[tuple[bool, str]]:
    """Compare profile defaults against CAD, assembly, C++, firmware, and URDF."""
    results: list[tuple[bool, str]] = []

    def record(ok: bool, message: str) -> None:
        results.append((ok, message))

    # 1. Profile schema + provenance validation
    val_errors = pl.validate_profile(profile)
    if val_errors:
        for err in val_errors:
            record(False, f"validation: {err}")
        return results
    record(True, "profile schema and provenance validation")

    # 2. CAD make_parts.py constants
    mp_consts = parse_python_numeric_constants(make_parts_path)
    geo_defaults = pl.get_geometry_defaults(profile)
    cad_map = {
        "upper_link_l1": "L1",
        "lower_link_l2": "L2",
        "hip_x": "HIP_X",
        "hip_y": "HIP_Y",
        "deck_l": "DECK_L",
        "deck_w": "DECK_W",
        "deck_t": "DECK_T",
        "deck_gap": "DECK_GAP",
    }
    for prof_key, cad_key in cad_map.items():
        cad_val = mp_consts.get(cad_key)
        prof_val = geo_defaults[prof_key]
        ok = cad_val is not None and math.isclose(prof_val, cad_val, abs_tol=1e-6)
        record(
            ok,
            f"geometry.defaults.{prof_key} ({prof_val:g}) == "
            f"cad/make_parts.py:{cad_key} ({cad_val})",
        )

    # 3. CAD assembly_check.py constants
    asm_consts = parse_python_numeric_constants(assembly_check_path)
    asm_map = {
        "hip_z": "HIP_Z",
        "link_y_offset": "LINK_Y_OFF",
        "hip_height": "HIP_H",
    }
    for prof_key, asm_key in asm_map.items():
        asm_val = asm_consts.get(asm_key)
        prof_val = geo_defaults[prof_key]
        ok = asm_val is not None and math.isclose(prof_val, asm_val, abs_tol=1e-6)
        record(
            ok,
            f"geometry.defaults.{prof_key} ({prof_val:g}) == "
            f"cad/assembly_check.py:{asm_key} ({asm_val})",
        )

    # 4. C++ headers (leg_ik.hpp / gait.hpp)
    leg_ik_text = leg_ik_path.read_text(encoding="utf-8")
    gait_text = gait_hpp_path.read_text(encoding="utf-8")
    cpp_l1 = _parse_regex_float(leg_ik_text, r"\bdouble\s+l1\s*=\s*(-?[\d.]+)", "leg_ik.hpp l1")
    cpp_l2 = _parse_regex_float(leg_ik_text, r"\bdouble\s+l2\s*=\s*(-?[\d.]+)", "leg_ik.hpp l2")
    cpp_hip_h = _parse_regex_float(gait_text, r"\bdouble\s+hip_height\s*=\s*(-?[\d.]+)", "gait.hpp hip_height")
    cpp_center = _parse_regex_float(gait_text, r"\bdouble\s+servo_center\s*=\s*(-?[\d.]+)", "gait.hpp servo_center")
    cpp_knee_off = _parse_regex_float_list(gait_text, r"knee_offset\s*=\s*\{([^}]+)\}", "gait.hpp knee_offset")

    record(
        math.isclose(geo_defaults["upper_link_l1"], cpp_l1, abs_tol=1e-6),
        f"geometry.defaults.upper_link_l1 ({geo_defaults['upper_link_l1']:g}) == software/leg_ik.hpp:l1 ({cpp_l1:g})",
    )
    record(
        math.isclose(geo_defaults["lower_link_l2"], cpp_l2, abs_tol=1e-6),
        f"geometry.defaults.lower_link_l2 ({geo_defaults['lower_link_l2']:g}) == software/leg_ik.hpp:l2 ({cpp_l2:g})",
    )
    record(
        math.isclose(geo_defaults["hip_height"], cpp_hip_h, abs_tol=1e-6),
        f"geometry.defaults.hip_height ({geo_defaults['hip_height']:g}) == software/gait.hpp:hip_height ({cpp_hip_h:g})",
    )

    # 5. Firmware (quadruped_nano.ino)
    fw_text = firmware_path.read_text(encoding="utf-8")
    fw_l1 = _parse_regex_float(fw_text, r"const\s+float\s+L1\s*=\s*(-?[\d.]+)", "firmware L1")
    fw_l2 = _parse_regex_float(fw_text, r"const\s+float\s+L2\s*=\s*(-?[\d.]+)", "firmware L2")
    fw_hip_h = _parse_regex_float(fw_text, r"const\s+float\s+HIP_HEIGHT\s*=\s*(-?[\d.]+)", "firmware HIP_HEIGHT")
    fw_center = _parse_regex_float(fw_text, r"const\s+float\s+SERVO_CENTER\s*=\s*(-?[\d.]+)", "firmware SERVO_CENTER")
    fw_pwm_freq = _parse_regex_float(fw_text, r"const\s+int\s+PWM_FREQ\s*=\s*(-?[\d.]+)", "firmware PWM_FREQ")
    fw_pulse_min = _parse_regex_float(fw_text, r"const\s+int\s+PULSE_MIN_US\s*=\s*(-?[\d.]+)", "firmware PULSE_MIN_US")
    fw_pulse_max = _parse_regex_float(fw_text, r"const\s+int\s+PULSE_MAX_US\s*=\s*(-?[\d.]+)", "firmware PULSE_MAX_US")
    fw_ch_hip = _parse_regex_int_list(fw_text, r"const\s+int\s+CH_HIP\[4\]\s*=\s*\{([^}]+)\}", "firmware CH_HIP")
    fw_ch_knee = _parse_regex_int_list(fw_text, r"const\s+int\s+CH_KNEE\[4\]\s*=\s*\{([^}]+)\}", "firmware CH_KNEE")

    # Support either scalar KNEE_OFFSET or a future 4-element KNEE_OFFSET[4] array
    m_arr = re.search(r"const\s+float\s+KNEE_OFFSET\[4\]\s*=\s*\{([^}]+)\}", fw_text)
    if m_arr:
        fw_knee_offsets = [float(v.strip()) for v in m_arr.group(1).split(",")]
    else:
        fw_knee_scalar = _parse_regex_float(fw_text, r"const\s+float\s+KNEE_OFFSET\s*=\s*(-?[\d.]+)", "firmware KNEE_OFFSET")
        fw_knee_offsets = [fw_knee_scalar] * 4

    m_i2c = re.search(r"Adafruit_PWMServoDriver\((0x[0-9a-fA-F]+)\)", fw_text)
    fw_i2c = m_i2c.group(1).lower() if m_i2c else None

    record(
        math.isclose(geo_defaults["upper_link_l1"], fw_l1, abs_tol=1e-6),
        f"geometry.defaults.upper_link_l1 ({geo_defaults['upper_link_l1']:g}) == firmware:L1 ({fw_l1:g})",
    )
    record(
        math.isclose(geo_defaults["lower_link_l2"], fw_l2, abs_tol=1e-6),
        f"geometry.defaults.lower_link_l2 ({geo_defaults['lower_link_l2']:g}) == firmware:L2 ({fw_l2:g})",
    )
    record(
        math.isclose(geo_defaults["hip_height"], fw_hip_h, abs_tol=1e-6),
        f"geometry.defaults.hip_height ({geo_defaults['hip_height']:g}) == firmware:HIP_HEIGHT ({fw_hip_h:g})",
    )

    s_def = profile["servos"]["defaults"]
    for prof_key, fw_val, fw_name in (
        ("servo_center", fw_center, "SERVO_CENTER"),
        ("pwm_freq", fw_pwm_freq, "PWM_FREQ"),
        ("pulse_min", fw_pulse_min, "PULSE_MIN_US"),
        ("pulse_max", fw_pulse_max, "PULSE_MAX_US"),
    ):
        pval = float(s_def[prof_key]["value"])
        record(
            math.isclose(pval, fw_val, abs_tol=1e-6),
            f"servos.defaults.{prof_key} ({pval:g}) == firmware:{fw_name} ({fw_val:g})",
        )
    record(
        math.isclose(float(s_def["servo_center"]["value"]), cpp_center, abs_tol=1e-6),
        f"servos.defaults.servo_center ({s_def['servo_center']['value']:g}) == software/gait.hpp:servo_center ({cpp_center:g})",
    )

    for idx, leg in enumerate(pl.LEGS):
        leg_data = profile["servos"]["legs"][leg]
        hip_ch = leg_data["hip"]["channel"]["value"]
        knee_ch = leg_data["knee"]["channel"]["value"]
        record(
            hip_ch == fw_ch_hip[idx],
            f"servos.legs.{leg}.hip.channel ({hip_ch}) == firmware:CH_HIP[{idx}] ({fw_ch_hip[idx]})",
        )
        record(
            knee_ch == fw_ch_knee[idx],
            f"servos.legs.{leg}.knee.channel ({knee_ch}) == firmware:CH_KNEE[{idx}] ({fw_ch_knee[idx]})",
        )

        knee_off_field = leg_data["knee"]["offset"]
        if knee_off_field["status"] == "default":
            pval = float(knee_off_field["value"])
            fw_val = fw_knee_offsets[idx]
            cpp_val = cpp_knee_off[idx]
            ok = math.isclose(pval, fw_val, abs_tol=1e-6) and math.isclose(pval, cpp_val, abs_tol=1e-6)
            record(
                ok,
                f"servos.legs.{leg}.knee.offset ({pval:g} deg, default) == "
                f"firmware:KNEE_OFFSET ({fw_val:g}) & gait.hpp ({cpp_val:g})",
            )
        elif knee_off_field["status"] == "measured":
            pval = float(knee_off_field["value"])
            record(
                True,
                f"servos.legs.{leg}.knee.offset ({pval:g} deg, measured; overrides firmware default {fw_knee_offsets[idx]:g})",
            )

    prof_i2c = str(profile["boards"]["pwm_driver"]["i2c_address"]["value"]).lower()
    record(
        fw_i2c is not None and prof_i2c == fw_i2c,
        f"boards.pwm_driver.i2c_address ({prof_i2c}) == firmware PCA9685 ({fw_i2c})",
    )

    # 6. URDF mass assumptions consistency
    urdf_consts = parse_python_numeric_constants(make_urdf_path)
    mass_summary = pl.get_mass_summary(profile)
    urdf_printed_g = urdf_consts.get("PRINTED_MASS", 0.0) * 1000.0
    urdf_servo_g = urdf_consts.get("SERVO_MASS", 0.0) * 1000.0
    record(
        math.isclose(mass_summary["printed_frame"], urdf_printed_g, abs_tol=1e-3),
        f"mass.printed_frame ({mass_summary['printed_frame']:g} g) == tools/make_urdf.py:PRINTED_MASS ({urdf_printed_g:g} g)",
    )
    record(
        math.isclose(mass_summary["servo_unit"], urdf_servo_g, abs_tol=1e-3),
        f"mass.servo_unit ({mass_summary['servo_unit']:g} g) == tools/make_urdf.py:SERVO_MASS ({urdf_servo_g:g} g)",
    )

    return results


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Validate individual robot profile and check CAD/firmware alignment."
    )
    parser.add_argument(
        "--profile",
        type=Path,
        default=pl.DEFAULT_PROFILE_PATH,
        help=f"Path to profile JSON (default: {pl.DEFAULT_PROFILE_PATH.relative_to(REPO_ROOT)})",
    )
    args = parser.parse_args(argv)

    try:
        profile = pl.load_profile(args.profile, validate=False)
    except ValueError as exc:
        print(f"NG  {exc}", file=sys.stderr)
        return 1

    checks = check_profile_consistency(profile)
    failures = 0
    for ok, label in checks:
        print(f"{'OK' if ok else 'NG':4} {label}")
        if not ok:
            failures += 1

    print(f"Result: {'ALL PASS' if failures == 0 else f'{failures} FAILURES'}")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
