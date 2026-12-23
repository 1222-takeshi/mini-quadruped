#!/usr/bin/env python3
"""Validate individual profile v1 and check defaults against CAD and firmware.

From the repository root, run:
    python3 tools/check_profile.py
    python3 tools/check_profile.py --profile path/to/profile.json

Checks:
  1. Profile JSON passes schema, status, unit, and provenance validation
     (rejects invented measured values lacking a real source note).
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

_C_COMMENT_RE = re.compile(
    r'"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'|//[^\n]*|/\*.*?\*/',
    re.DOTALL,
)
_CPP_LEX_RE = re.compile(
    r'(?:u8|u|U|L)?R"([^\s()\\]{0,16})\(.*?\)\1"'
    r'|(?:u8|u|U|L)?"(?:\\.|[^"\\])*"'
    r'|(?<![0-9A-Za-z_])(?:u8|u|U|L)?\'(?:\\.|[^\'\\\n])*\''
    r'|//[^\n]*'
    r'|/\*.*?\*/',
    re.DOTALL,
)
_PP_COND_RE = re.compile(
    r"^[ \t]*#[ \t]*(ifdef|ifndef|if|elif|else|endif)\b(.*)$"
)
_PP_ZERO_RE = re.compile(r"^(?:0+[uUlL]*|0[xX]0+[uUlL]*|false)$")
_FLOAT_LITERAL_RE = re.compile(
    r"^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?[fF]?$"
)
_INT_LITERAL_RE = re.compile(r"^[+-]?\d+[uUlL]*$")


def strip_c_comments(text: str) -> str:
    """Remove C/C++ // and /* */ comments while preserving string literals."""
    def _replace(match: re.Match[str]) -> str:
        tok = match.group(0)
        if tok[0] in ('"', "'"):
            return tok
        newlines = tok.count("\n")
        return "\n" * newlines if newlines else " "

    return _C_COMMENT_RE.sub(_replace, text)


def _is_pp_zero_expr(expr: str) -> bool:
    s = expr.strip()
    while s.startswith("(") and s.endswith(")"):
        depth = 0
        balanced = True
        for idx, ch in enumerate(s):
            if ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0 and idx != len(s) - 1:
                    balanced = False
                    break
        if not balanced or depth != 0:
            break
        s = s[1:-1].strip()
    return bool(_PP_ZERO_RE.match(s))


def _join_backslash_continued_lines(text: str) -> str:
    """Join backslash-continued physical lines into logical lines."""
    return re.sub(r"\\[ \t]*\n", "", text)


def strip_cpp_inactive_code(text: str) -> str:
    """Strip C/C++ comments, blank string/char literals, and remove #if 0 blocks."""
    normalized = text.replace("\r\n", "\n").replace("\r", "\n")
    spliced = _join_backslash_continued_lines(normalized)

    def _replace_lex(match: re.Match[str]) -> str:
        tok = match.group(0)
        newlines = tok.count("\n")
        if tok.startswith("//") or tok.startswith("/*"):
            return "\n" * newlines if newlines else " "
        quote = "'" if tok.endswith("'") else '"'
        return (quote + quote) + ("\n" * newlines)

    no_comments_or_strings = _CPP_LEX_RE.sub(_replace_lex, spliced)

    # Stack entries are (parent_active, branch_active) for open preprocessor
    # conditional blocks so nested #if 0 / #ifdef / #else / #endif stay balanced.
    stack: list[tuple[bool, bool]] = []
    active_lines: list[str] = []
    for line in no_comments_or_strings.split("\n"):
        m = _PP_COND_RE.match(line)
        if m:
            directive, rest = m.group(1), m.group(2)
            if directive == "if":
                parent_active = stack[-1][1] if stack else True
                branch_active = parent_active and not _is_pp_zero_expr(rest)
                stack.append((parent_active, branch_active))
            elif directive in ("ifdef", "ifndef"):
                parent_active = stack[-1][1] if stack else True
                stack.append((parent_active, parent_active))
            elif directive == "elif":
                if stack:
                    parent_active, _ = stack[-1]
                    branch_active = parent_active and not _is_pp_zero_expr(rest)
                    stack[-1] = (parent_active, branch_active)
            elif directive == "else":
                if stack:
                    parent_active, _ = stack[-1]
                    stack[-1] = (parent_active, parent_active)
            elif directive == "endif":
                if stack:
                    stack.pop()
            active_lines.append("")
            continue

        is_active = stack[-1][1] if stack else True
        active_lines.append(line if is_active else "")

    return "\n".join(active_lines)


def _parse_float_literal(raw: str) -> float | None:
    token = raw.strip()
    if not _FLOAT_LITERAL_RE.match(token):
        return None
    if token[-1] in ("f", "F"):
        token = token[:-1]
    try:
        val = float(token)
    except (OverflowError, ValueError):
        return None
    return val if math.isfinite(val) else None


def _parse_int_literal(raw: str) -> int | None:
    token = raw.strip()
    if not _INT_LITERAL_RE.match(token):
        return None
    return int(token.rstrip("uUlL"))


def _parse_braced_literals(
    rhs: str, expected_len: int, label: str, *, integer: bool = False
) -> tuple[list[Any] | None, str | None]:
    stripped = rhs.strip()
    if not (stripped.startswith("{") and stripped.endswith("}")):
        return None, f"unsupported {label} initializer (expected brace list): {stripped!r}"
    inner = stripped[1:-1]
    if "{" in inner or "}" in inner:
        return None, f"unsupported nested brace expression in {label}: {stripped!r}"
    parts = [p.strip() for p in inner.split(",")]
    if len(parts) != expected_len or any(not p for p in parts):
        return (
            None,
            f"incomplete {label} declaration: expected {expected_len} literal values, got {stripped!r}",
        )
    parser = _parse_int_literal if integer else _parse_float_literal
    parsed: list[Any] = []
    for part in parts:
        val = parser(part)
        if val is None:
            return None, f"unsupported non-literal value in {label}: {part!r}"
        parsed.append(val)
    return parsed, None


def _extract_scalar_decl(
    clean_text: str,
    decl_prefix: str,
    name: str,
    label: str,
    *,
    integer: bool = False,
) -> tuple[float | int | None, str | None]:
    pattern = rf"\b{decl_prefix}\s+{re.escape(name)}\s*=\s*([^;]*);"
    matches = list(re.finditer(pattern, clean_text))
    if not matches:
        return None, f"missing or incomplete active {label} declaration"
    if len(matches) > 1:
        return None, f"multiple active {label} declarations ({len(matches)} found)"
    rhs = matches[0].group(1).strip()
    val = _parse_int_literal(rhs) if integer else _parse_float_literal(rhs)
    if val is None:
        return None, f"unsupported non-literal {label} declaration: {rhs!r}"
    return val, None


def _extract_array_decl(
    clean_text: str,
    decl_prefix: str,
    name: str,
    expected_len: int,
    label: str,
    *,
    integer: bool = False,
    allow_brackets: bool = True,
) -> tuple[list[Any] | None, str | None]:
    bracket = r"(?:\s*\[\s*([^\]]*)\s*\])?" if allow_brackets else ""
    pattern = rf"\b{decl_prefix}\s+{re.escape(name)}{bracket}\s*=\s*([^;]*);"
    matches = list(re.finditer(pattern, clean_text))
    if not matches:
        return None, f"missing or incomplete active {label} declaration"
    if len(matches) > 1:
        return None, f"multiple active {label} declarations ({len(matches)} found)"
    if allow_brackets:
        arr_size = matches[0].group(1)
        rhs = matches[0].group(2)
        if arr_size is None:
            return None, f"unsupported non-array {label} declaration"
        size_str = arr_size.strip()
        if size_str and size_str != str(expected_len):
            return (
                None,
                f"unexpected array size for {label}: [{size_str}] (expected {expected_len})",
            )
    else:
        rhs = matches[0].group(1)
    return _parse_braced_literals(rhs, expected_len, label, integer=integer)


def parse_firmware_knee_offsets(
    fw_text: str,
) -> tuple[list[float] | None, str | None]:
    """Parse active, complete literal KNEE_OFFSET (scalar or 4-element array)."""
    clean = strip_cpp_inactive_code(fw_text)
    pattern = r"\bconst\s+float\s+KNEE_OFFSET\s*(?:\[\s*([^\]]*)\s*\])?\s*=\s*([^;]*);"
    matches = list(re.finditer(pattern, clean))
    if not matches:
        return None, "missing or incomplete active KNEE_OFFSET declaration"
    if len(matches) > 1:
        return None, f"multiple active KNEE_OFFSET declarations ({len(matches)} found)"

    arr_size, rhs = matches[0].group(1), matches[0].group(2)
    if arr_size is not None:
        size_str = arr_size.strip()
        if size_str and size_str != "4":
            return None, f"unexpected array size for KNEE_OFFSET: [{size_str}] (expected 4)"
        return _parse_braced_literals(rhs, 4, "firmware KNEE_OFFSET")

    scalar = _parse_float_literal(rhs)
    if scalar is None:
        return None, f"unsupported non-literal firmware KNEE_OFFSET declaration: {rhs.strip()!r}"
    return [scalar] * 4, None


def _eval_numeric_node(node: ast.AST) -> float | None:
    if (
        isinstance(node, ast.Constant)
        and isinstance(node.value, (int, float))
        and not isinstance(node.value, bool)
    ):
        try:
            val = float(node.value)
        except (OverflowError, ValueError):
            return None
        return val if math.isfinite(val) else None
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

    def compare_scalar(
        label: str,
        prof_val: Any,
        source_label: str,
        src_val: float | int | None,
        src_err: str | None,
        *,
        abs_tol: float = 1e-6,
    ) -> None:
        prof_num = pl._to_finite_float(prof_val)
        if prof_num is None:
            record(
                False,
                f"{label}: expected finite number (got {pl._safe_repr(prof_val)})",
            )
            return
        if src_err is not None or src_val is None:
            record(False, f"{label} ({prof_num:g}) vs {source_label}: {src_err or 'missing'}")
            return
        src_num = pl._to_finite_float(src_val)
        if src_num is None:
            record(
                False,
                f"{label} ({prof_num:g}) vs {source_label}: non-finite source value",
            )
            return
        record(
            math.isclose(prof_num, src_num, abs_tol=abs_tol),
            f"{label} ({prof_num:g}) == {source_label} ({src_num:g})",
        )

    # 1. Profile schema + unit + status + provenance validation
    val_errors = pl.validate_profile(profile)
    if val_errors:
        for err in val_errors:
            record(False, f"validation: {err}")
        return results
    record(True, "profile schema, unit, status, and provenance validation")

    # 2. CAD make_parts.py and assembly_check.py constants
    geo_defaults = pl.get_geometry_defaults(profile)
    mp_consts = parse_python_numeric_constants(make_parts_path)
    for prof_key, cad_key in (
        ("upper_link_l1", "L1"),
        ("lower_link_l2", "L2"),
        ("hip_x", "HIP_X"),
        ("hip_y", "HIP_Y"),
        ("deck_l", "DECK_L"),
        ("deck_w", "DECK_W"),
        ("deck_t", "DECK_T"),
        ("deck_gap", "DECK_GAP"),
    ):
        cad_val = mp_consts.get(cad_key)
        compare_scalar(
            f"geometry.defaults.{prof_key}",
            geo_defaults[prof_key],
            f"cad/make_parts.py:{cad_key}",
            cad_val,
            None if cad_val is not None else f"missing {cad_key}",
        )

    asm_consts = parse_python_numeric_constants(assembly_check_path)
    for prof_key, asm_key in (
        ("hip_z", "HIP_Z"),
        ("link_y_offset", "LINK_Y_OFF"),
        ("hip_height", "HIP_H"),
    ):
        asm_val = asm_consts.get(asm_key)
        compare_scalar(
            f"geometry.defaults.{prof_key}",
            geo_defaults[prof_key],
            f"cad/assembly_check.py:{asm_key}",
            asm_val,
            None if asm_val is not None else f"missing {asm_key}",
        )

    # 3. C++ headers (leg_ik.hpp / gait.hpp)
    leg_ik_clean = strip_cpp_inactive_code(leg_ik_path.read_text(encoding="utf-8"))
    gait_clean = strip_cpp_inactive_code(gait_hpp_path.read_text(encoding="utf-8"))

    cpp_l1, cpp_l1_err = _extract_scalar_decl(leg_ik_clean, r"double", "l1", "leg_ik.hpp l1")
    cpp_l2, cpp_l2_err = _extract_scalar_decl(leg_ik_clean, r"double", "l2", "leg_ik.hpp l2")
    cpp_hip_h, cpp_hip_h_err = _extract_scalar_decl(
        gait_clean, r"double", "hip_height", "gait.hpp hip_height"
    )
    cpp_center, cpp_center_err = _extract_scalar_decl(
        gait_clean, r"double", "servo_center", "gait.hpp servo_center"
    )
    cpp_knee_off, cpp_knee_err = _extract_array_decl(
        gait_clean,
        r"std::array<\s*double\s*,\s*(?:kLegCount|4)\s*>",
        "knee_offset",
        4,
        "gait.hpp knee_offset",
        allow_brackets=False,
    )

    compare_scalar(
        "geometry.defaults.upper_link_l1",
        geo_defaults["upper_link_l1"],
        "software/leg_ik.hpp:l1",
        cpp_l1,
        cpp_l1_err,
    )
    compare_scalar(
        "geometry.defaults.lower_link_l2",
        geo_defaults["lower_link_l2"],
        "software/leg_ik.hpp:l2",
        cpp_l2,
        cpp_l2_err,
    )
    compare_scalar(
        "geometry.defaults.hip_height",
        geo_defaults["hip_height"],
        "software/gait.hpp:hip_height",
        cpp_hip_h,
        cpp_hip_h_err,
    )

    # 4. Firmware (quadruped_nano.ino)
    fw_raw = firmware_path.read_text(encoding="utf-8")
    fw_clean = strip_cpp_inactive_code(fw_raw)

    fw_l1, fw_l1_err = _extract_scalar_decl(fw_clean, r"const\s+float", "L1", "firmware L1")
    fw_l2, fw_l2_err = _extract_scalar_decl(fw_clean, r"const\s+float", "L2", "firmware L2")
    fw_hip_h, fw_hip_h_err = _extract_scalar_decl(
        fw_clean, r"const\s+float", "HIP_HEIGHT", "firmware HIP_HEIGHT"
    )
    fw_center, fw_center_err = _extract_scalar_decl(
        fw_clean, r"const\s+float", "SERVO_CENTER", "firmware SERVO_CENTER"
    )
    fw_pwm_freq, fw_pwm_err = _extract_scalar_decl(
        fw_clean, r"const\s+int", "PWM_FREQ", "firmware PWM_FREQ", integer=True
    )
    fw_pulse_min, fw_pmin_err = _extract_scalar_decl(
        fw_clean, r"const\s+int", "PULSE_MIN_US", "firmware PULSE_MIN_US", integer=True
    )
    fw_pulse_max, fw_pmax_err = _extract_scalar_decl(
        fw_clean, r"const\s+int", "PULSE_MAX_US", "firmware PULSE_MAX_US", integer=True
    )
    fw_ch_hip, fw_ch_hip_err = _extract_array_decl(
        fw_clean, r"const\s+int", "CH_HIP", 4, "firmware CH_HIP", integer=True
    )
    fw_ch_knee, fw_ch_knee_err = _extract_array_decl(
        fw_clean, r"const\s+int", "CH_KNEE", 4, "firmware CH_KNEE", integer=True
    )
    fw_knee_offsets, fw_knee_err = parse_firmware_knee_offsets(fw_raw)

    i2c_matches = re.findall(r"\bAdafruit_PWMServoDriver\s*\(\s*([^)]*)\s*\)", fw_clean)
    fw_i2c: str | None = None
    fw_i2c_err: str | None = None
    if not i2c_matches:
        fw_i2c_err = "missing active Adafruit_PWMServoDriver(...) declaration"
    elif len(i2c_matches) > 1:
        fw_i2c_err = f"multiple active Adafruit_PWMServoDriver(...) declarations ({len(i2c_matches)})"
    else:
        arg = i2c_matches[0].strip()
        if not pl.HEX_ADDR_RE.match(arg):
            fw_i2c_err = f"unsupported non-literal PCA9685 I2C address: {arg!r}"
        else:
            fw_i2c = arg.lower()

    compare_scalar(
        "geometry.defaults.upper_link_l1",
        geo_defaults["upper_link_l1"],
        "firmware:L1",
        fw_l1,
        fw_l1_err,
    )
    compare_scalar(
        "geometry.defaults.lower_link_l2",
        geo_defaults["lower_link_l2"],
        "firmware:L2",
        fw_l2,
        fw_l2_err,
    )
    compare_scalar(
        "geometry.defaults.hip_height",
        geo_defaults["hip_height"],
        "firmware:HIP_HEIGHT",
        fw_hip_h,
        fw_hip_h_err,
    )

    s_def = profile["servos"]["defaults"]
    for prof_key, fw_val, fw_err, fw_name in (
        ("servo_center", fw_center, fw_center_err, "SERVO_CENTER"),
        ("pwm_freq", fw_pwm_freq, fw_pwm_err, "PWM_FREQ"),
        ("pulse_min", fw_pulse_min, fw_pmin_err, "PULSE_MIN_US"),
        ("pulse_max", fw_pulse_max, fw_pmax_err, "PULSE_MAX_US"),
    ):
        compare_scalar(
            f"servos.defaults.{prof_key}",
            s_def[prof_key]["value"],
            f"firmware:{fw_name}",
            fw_val,
            fw_err,
        )
    compare_scalar(
        "servos.defaults.servo_center",
        s_def["servo_center"]["value"],
        "software/gait.hpp:servo_center",
        cpp_center,
        cpp_center_err,
    )

    if fw_knee_err is not None:
        record(False, f"firmware:KNEE_OFFSET: {fw_knee_err}")
    if cpp_knee_err is not None:
        record(False, f"software/gait.hpp:knee_offset: {cpp_knee_err}")

    for idx, leg in enumerate(pl.LEGS):
        leg_data = profile["servos"]["legs"][leg]
        hip_ch = leg_data["hip"]["channel"]["value"]
        knee_ch = leg_data["knee"]["channel"]["value"]

        if fw_ch_hip is None:
            record(False, f"servos.legs.{leg}.hip.channel ({hip_ch}) vs firmware:CH_HIP: {fw_ch_hip_err}")
        else:
            record(
                hip_ch == fw_ch_hip[idx],
                f"servos.legs.{leg}.hip.channel ({hip_ch}) == firmware:CH_HIP[{idx}] ({fw_ch_hip[idx]})",
            )

        if fw_ch_knee is None:
            record(False, f"servos.legs.{leg}.knee.channel ({knee_ch}) vs firmware:CH_KNEE: {fw_ch_knee_err}")
        else:
            record(
                knee_ch == fw_ch_knee[idx],
                f"servos.legs.{leg}.knee.channel ({knee_ch}) == firmware:CH_KNEE[{idx}] ({fw_ch_knee[idx]})",
            )

        knee_off_field = leg_data["knee"]["offset"]
        k_status = knee_off_field.get("status")
        k_val = knee_off_field.get("value")
        k_num = pl._to_finite_float(k_val)
        if k_status == "default":
            if k_num is None:
                record(
                    False,
                    f"servos.legs.{leg}.knee.offset: default value must be non-null finite number "
                    f"(got {pl._safe_repr(k_val)})",
                )
            elif fw_knee_offsets is None or cpp_knee_off is None:
                record(
                    False,
                    f"servos.legs.{leg}.knee.offset ({k_num:g} deg, default): "
                    f"cannot verify against invalid/missing firmware or gait.hpp KNEE_OFFSET",
                )
            else:
                fw_val = fw_knee_offsets[idx]
                cpp_val = cpp_knee_off[idx]
                ok = math.isclose(k_num, fw_val, abs_tol=1e-6) and math.isclose(
                    k_num, cpp_val, abs_tol=1e-6
                )
                record(
                    ok,
                    f"servos.legs.{leg}.knee.offset ({k_num:g} deg, default) == "
                    f"firmware:KNEE_OFFSET[{idx}] ({fw_val:g}) & gait.hpp ({cpp_val:g})",
                )
        elif k_status == "measured":
            if k_num is None:
                record(
                    False,
                    f"servos.legs.{leg}.knee.offset: measured value must be non-null finite number "
                    f"(got {pl._safe_repr(k_val)})",
                )
            elif fw_knee_offsets is None:
                record(
                    False,
                    f"servos.legs.{leg}.knee.offset ({k_num:g} deg, measured): "
                    f"firmware KNEE_OFFSET declaration is invalid or missing",
                )
            else:
                record(
                    True,
                    f"servos.legs.{leg}.knee.offset ({k_num:g} deg, measured; "
                    f"overrides firmware default {fw_knee_offsets[idx]:g})",
                )
        else:
            record(
                False,
                f"servos.legs.{leg}.knee.offset: expected status 'default' or 'measured' "
                f"(got {k_status!r}, value={pl._safe_repr(k_val)})",
            )

    prof_i2c = str(profile["boards"]["pwm_driver"]["i2c_address"]["value"]).lower()
    if fw_i2c_err is not None or fw_i2c is None:
        record(False, f"boards.pwm_driver.i2c_address ({prof_i2c}) vs firmware PCA9685: {fw_i2c_err}")
    else:
        record(
            prof_i2c == fw_i2c,
            f"boards.pwm_driver.i2c_address ({prof_i2c}) == firmware PCA9685 ({fw_i2c})",
        )

    # 5. URDF mass assumptions consistency
    urdf_consts = parse_python_numeric_constants(make_urdf_path)
    mass_summary = pl.get_mass_summary(profile)
    urdf_printed = urdf_consts.get("PRINTED_MASS")
    urdf_servo = urdf_consts.get("SERVO_MASS")
    compare_scalar(
        "mass.printed_frame",
        mass_summary["printed_frame"],
        "tools/make_urdf.py:PRINTED_MASS (g)",
        None if urdf_printed is None else urdf_printed * 1000.0,
        None if urdf_printed is not None else "missing PRINTED_MASS",
        abs_tol=1e-3,
    )
    compare_scalar(
        "mass.servo_unit",
        mass_summary["servo_unit"],
        "tools/make_urdf.py:SERVO_MASS (g)",
        None if urdf_servo is None else urdf_servo * 1000.0,
        None if urdf_servo is not None else "missing SERVO_MASS",
        abs_tol=1e-3,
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
