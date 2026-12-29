#!/usr/bin/env python3
"""Offline read-only analyser for a single MuJoCo trot feasibility result JSON.

Implements the offline analyser specified in Section 3 of docs/TROT_DIAGNOSIS.md.
Reads one result JSON file and optionally its per-step JSONL time series.
Performs schema validation, arithmetic cross-checks, and structured reporting
on the already-recorded numbers in deterministic plain-text or JSON output.

Constraints:
- Single-run, read-only input: never modifies the input files and never merges
  data across runs.
- No simulation execution: never imports MuJoCo and never runs any simulation
  or gait binary.
- No pass/fail criteria: emits descriptive facts, explicit approximations for
  counts derived from stored fractions, explicit rounding labels for rounded
  display values, and explicit indeterminacy statements for causal attribution.

Usage:
    python3 tools/trot_result_analyser.py simulation/mujoco_feasibility_result.json
    python3 tools/trot_result_analyser.py --format json simulation/mujoco_feasibility_result.json
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
from typing import Any

LEGS = ("FL", "FR", "RL", "RR")
TILT_OBSERVATION_DEGREES = (45, 90)
# Per-leg phase offsets (fraction of a cycle) of the trot as configured.
LEG_PHASE_OFFSETS = {"FL": 0.0, "FR": 0.5, "RL": 0.5, "RR": 0.0}
INT_RECONSTRUCTION_TOL = 1e-6
FLOAT_CONSISTENCY_TOL = 1e-12

GAIT_PARAM_KEYS = (
    "steps_per_cycle",
    "hip_height_mm",
    "stride_mm",
    "duty",
    "knee_offset_deg",
)

REQUIRED_TOP_LEVEL_KEYS = (
    "mujoco_version",
    "gait_params",
    "cycle_s",
    "cycles",
    "settle_s",
    "timestep_s",
    "nbody",
    "nu",
    "loads",
    "total_mass_kg",
    "fk_max_error_mm_row0",
    "steps_requested",
    "steps_completed",
    "step_error",
    "nan_or_inf_state",
    "targets_outside_joint_range",
    "foot_contact_count_mean",
    "foot_contact_count_min",
    "foot_contact_count_max",
    "foot_contact_fraction_per_leg",
    "non_foot_floor_contact_points_summed_over_steps",
    "position_at_gait_start_m",
    "position_at_end_m",
    "displacement_xy_m",
    "final_base_height_m",
    "final_tilt_deg",
    "max_joint_tracking_error_rad",
    "fraction_steps_with_saturated_actuator",
)


def _is_bool(value: Any) -> bool:
    return isinstance(value, bool)


def _is_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _is_finite_number(value: Any) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


def _validate_vector(
    value: Any,
    name: str,
    length: int,
    *,
    allow_none: bool = False,
) -> list[float] | None:
    if value is None and allow_none:
        return None
    if not isinstance(value, list) or len(value) != length:
        expected = f"list of {length} finite numbers or null" if allow_none else f"list of {length} finite numbers"
        raise ValueError(f"Field '{name}' must be a {expected}")
    out: list[float] = []
    for idx, item in enumerate(value):
        if not _is_finite_number(item):
            raise ValueError(f"Field '{name}[{idx}]' must be a finite number")
        out.append(float(item))
    return out


def validate_result_schema(data: Any) -> dict[str, Any]:
    """Validate that data matches the recorded feasibility result schema."""
    if not isinstance(data, dict):
        raise ValueError("Top-level JSON value must be an object")

    missing = [key for key in REQUIRED_TOP_LEVEL_KEYS if key not in data]
    if missing:
        raise ValueError(f"Missing required field(s): {', '.join(missing)}")

    if not isinstance(data["mujoco_version"], str) or not data["mujoco_version"].strip():
        raise ValueError("Field 'mujoco_version' must be a non-empty string")

    gait_params = data["gait_params"]
    if not isinstance(gait_params, dict):
        raise ValueError("Field 'gait_params' must be an object")
    missing_gp = [key for key in GAIT_PARAM_KEYS if key not in gait_params]
    if missing_gp:
        raise ValueError(f"Missing required gait_params field(s): {', '.join(missing_gp)}")
    if not _is_int(gait_params["steps_per_cycle"]) or gait_params["steps_per_cycle"] <= 0:
        raise ValueError("Field 'gait_params.steps_per_cycle' must be a positive integer")
    if not _is_finite_number(gait_params["hip_height_mm"]) or gait_params["hip_height_mm"] <= 0:
        raise ValueError("Field 'gait_params.hip_height_mm' must be a positive finite number")
    if not _is_finite_number(gait_params["stride_mm"]):
        raise ValueError("Field 'gait_params.stride_mm' must be a finite number")
    if not _is_finite_number(gait_params["duty"]) or not (0.0 <= float(gait_params["duty"]) <= 1.0):
        raise ValueError("Field 'gait_params.duty' must be a finite number in [0, 1]")
    if not _is_finite_number(gait_params["knee_offset_deg"]):
        raise ValueError("Field 'gait_params.knee_offset_deg' must be a finite number")

    if not _is_finite_number(data["cycle_s"]) or float(data["cycle_s"]) <= 0.0:
        raise ValueError("Field 'cycle_s' must be a positive finite number")
    if not _is_int(data["cycles"]) or data["cycles"] < 0:
        raise ValueError("Field 'cycles' must be a non-negative integer")
    if not _is_finite_number(data["settle_s"]) or float(data["settle_s"]) < 0.0:
        raise ValueError("Field 'settle_s' must be a non-negative finite number")
    if not _is_finite_number(data["timestep_s"]) or float(data["timestep_s"]) <= 0.0:
        raise ValueError("Field 'timestep_s' must be a positive finite number")
    if not _is_int(data["nbody"]) or data["nbody"] < 0:
        raise ValueError("Field 'nbody' must be a non-negative integer")
    if not _is_int(data["nu"]) or data["nu"] < 0:
        raise ValueError("Field 'nu' must be a non-negative integer")

    for bool_field in ("loads", "nan_or_inf_state", "targets_outside_joint_range"):
        if not _is_bool(data[bool_field]):
            raise ValueError(f"Field '{bool_field}' must be a boolean")

    if not _is_finite_number(data["total_mass_kg"]) or float(data["total_mass_kg"]) <= 0.0:
        raise ValueError("Field 'total_mass_kg' must be a positive finite number")
    if not _is_finite_number(data["fk_max_error_mm_row0"]) or float(data["fk_max_error_mm_row0"]) < 0.0:
        raise ValueError("Field 'fk_max_error_mm_row0' must be a non-negative finite number")

    for int_field in (
        "steps_requested",
        "steps_completed",
        "foot_contact_count_min",
        "foot_contact_count_max",
        "non_foot_floor_contact_points_summed_over_steps",
    ):
        if not _is_int(data[int_field]) or data[int_field] < 0:
            raise ValueError(f"Field '{int_field}' must be a non-negative integer")

    if data["step_error"] is not None and not isinstance(data["step_error"], str):
        raise ValueError("Field 'step_error' must be null or a string")

    if not _is_finite_number(data["foot_contact_count_mean"]) or float(data["foot_contact_count_mean"]) < 0.0:
        raise ValueError("Field 'foot_contact_count_mean' must be a non-negative finite number")

    per_leg = data["foot_contact_fraction_per_leg"]
    if not isinstance(per_leg, dict):
        raise ValueError("Field 'foot_contact_fraction_per_leg' must be an object")
    missing_legs = [leg for leg in LEGS if leg not in per_leg]
    if missing_legs:
        raise ValueError(
            f"Missing required foot_contact_fraction_per_leg key(s): {', '.join(missing_legs)}"
        )
    for leg in LEGS:
        val = per_leg[leg]
        if not _is_finite_number(val) or not (0.0 <= float(val) <= 1.0):
            raise ValueError(
                f"Field 'foot_contact_fraction_per_leg.{leg}' must be a finite number in [0, 1]"
            )

    _validate_vector(data["position_at_gait_start_m"], "position_at_gait_start_m", 3, allow_none=True)
    _validate_vector(data["position_at_end_m"], "position_at_end_m", 3, allow_none=False)
    _validate_vector(data["displacement_xy_m"], "displacement_xy_m", 2, allow_none=True)

    for num_field in ("final_base_height_m", "final_tilt_deg"):
        if not _is_finite_number(data[num_field]):
            raise ValueError(f"Field '{num_field}' must be a finite number")

    if not _is_finite_number(data["max_joint_tracking_error_rad"]) or float(data["max_joint_tracking_error_rad"]) < 0.0:
        raise ValueError("Field 'max_joint_tracking_error_rad' must be a non-negative finite number")

    sat_frac = data["fraction_steps_with_saturated_actuator"]
    if not _is_finite_number(sat_frac) or not (0.0 <= float(sat_frac) <= 1.0):
        raise ValueError(
            "Field 'fraction_steps_with_saturated_actuator' must be a finite number in [0, 1]"
        )

    return data


def _maybe_exact_int(value: float, tol: float = INT_RECONSTRUCTION_TOL) -> tuple[int | None, bool]:
    nearest = round(value)
    within = abs(value - nearest) <= tol
    return (int(nearest) if within else None), within


def _classify_step_count(
    raw_value: float,
    tol: float = INT_RECONSTRUCTION_TOL,
) -> tuple[int | float, bool, bool]:
    """Classify a computed step count as exact integer, rounded near-integer, or raw float.

    Returns (display_value, is_exact_integer, is_rounded).
    """
    if not math.isfinite(raw_value):
        return raw_value, False, False
    if raw_value.is_integer():
        return int(raw_value), True, False
    nearest = int(round(raw_value))
    if abs(raw_value - nearest) <= tol:
        return nearest, False, True
    return raw_value, False, False


def estimate_count_from_fraction(
    fraction: float,
    steps_completed: int,
    *,
    nan_or_inf_state: bool,
    step_error: str | None,
    tol: float = INT_RECONSTRUCTION_TOL,
) -> dict[str, Any]:
    """Estimate an approximate step count from a stored fraction over steps_completed.

    Exact integer counts are not guaranteed from stored floating-point fractions
    alone. Integer rounding is only applied when nan_or_inf_state is False,
    step_error is None, steps_completed > 0, and fraction * steps_completed lies
    within tol of an integer; otherwise only the unrounded float product (or
    None if steps_completed == 0) is reported.
    """
    raw_product = float(fraction) * steps_completed
    reasons: list[str] = []
    if nan_or_inf_state:
        reasons.append("nan_or_inf_state is true (recorded sample count may differ from steps_completed)")
    if step_error is not None:
        reasons.append("step_error is non-null (recorded sample count may differ from steps_completed)")
    if steps_completed <= 0:
        reasons.append("steps_completed is 0")

    if reasons:
        return {
            "stored_fraction": float(fraction),
            "raw_product": raw_product if steps_completed > 0 else None,
            "approximate_count": None,
            "is_approximation": True,
            "within_integer_tolerance": False,
            "integer_approximation_unavailable_reason": "; ".join(reasons),
        }

    approx_int, within_tol = _maybe_exact_int(raw_product, tol=tol)
    if not within_tol:
        return {
            "stored_fraction": float(fraction),
            "raw_product": raw_product,
            "approximate_count": None,
            "is_approximation": True,
            "within_integer_tolerance": False,
            "integer_approximation_unavailable_reason": (
                f"fraction * steps_completed ({raw_product!r}) is outside integer tolerance ({tol:g})"
            ),
        }

    return {
        "stored_fraction": float(fraction),
        "raw_product": raw_product,
        "approximate_count": approx_int,
        "is_approximation": True,
        "within_integer_tolerance": True,
        "integer_approximation_unavailable_reason": None,
    }


def _sum_estimates(estimates: list[dict[str, Any]]) -> dict[str, Any]:
    if any(est["raw_product"] is None for est in estimates):
        raw_sum = None
    else:
        raw_sum = float(sum(est["raw_product"] for est in estimates))
    if all(est["approximate_count"] is not None for est in estimates):
        approx_sum: int | None = int(sum(est["approximate_count"] for est in estimates))
        reason = None
    else:
        approx_sum = None
        reasons = [
            est["integer_approximation_unavailable_reason"]
            for est in estimates
            if est["integer_approximation_unavailable_reason"]
        ]
        reason = "; ".join(dict.fromkeys(reasons)) if reasons else "component integer approximation unavailable"
    return {
        "raw_product_sum": raw_sum,
        "approximate_count": approx_sum,
        "is_approximation": True,
        "integer_approximation_unavailable_reason": reason,
    }


def analyse_result(data: dict[str, Any], *, input_file: str = "<in-memory>") -> dict[str, Any]:
    """Compute all Section 3 derived quantities and diagnostics for one result dict."""
    validated = validate_result_schema(data)

    gait_params = {
        "steps_per_cycle": int(validated["gait_params"]["steps_per_cycle"]),
        "hip_height_mm": float(validated["gait_params"]["hip_height_mm"]),
        "stride_mm": float(validated["gait_params"]["stride_mm"]),
        "duty": float(validated["gait_params"]["duty"]),
        "knee_offset_deg": float(validated["gait_params"]["knee_offset_deg"]),
    }

    settle_s = float(validated["settle_s"])
    cycle_s = float(validated["cycle_s"])
    cycles = int(validated["cycles"])
    timestep_s = float(validated["timestep_s"])
    steps_requested = int(validated["steps_requested"])
    steps_completed = int(validated["steps_completed"])
    nan_or_inf_state = bool(validated["nan_or_inf_state"])
    step_error = validated["step_error"]

    # 1. Run metadata
    run_metadata = {
        "input_file": input_file,
        "mujoco_version": validated["mujoco_version"],
        "gait_params": gait_params,
        "cycle_s": cycle_s,
        "cycles": cycles,
        "settle_s": settle_s,
        "timestep_s": timestep_s,
        "nbody": int(validated["nbody"]),
        "nu": int(validated["nu"]),
    }

    # 2. Step accounting and model/numerical integrity
    hold_steps_raw = settle_s / timestep_s
    gait_steps_raw = (cycles * cycle_s) / timestep_s
    expected_steps_raw = hold_steps_raw + gait_steps_raw

    hold_steps_value, hold_is_exact_int, hold_is_rounded = _classify_step_count(hold_steps_raw)
    gait_steps_value, gait_is_exact_int, gait_is_rounded = _classify_step_count(gait_steps_raw)
    expected_steps_value, expected_is_exact_int, expected_is_rounded = _classify_step_count(
        expected_steps_raw
    )

    if steps_completed > 0:
        hold_phase_share: float | None = hold_steps_raw / steps_completed
        gait_phase_share: float | None = gait_steps_raw / steps_completed
        hold_steps_pct: float | None = hold_phase_share * 100.0
        gait_steps_pct: float | None = gait_phase_share * 100.0
    else:
        hold_phase_share = None
        gait_phase_share = None
        hold_steps_pct = None
        gait_steps_pct = None

    accounting = {
        "hold_steps": hold_steps_value,
        "hold_steps_raw": hold_steps_raw,
        "hold_steps_exact_integer": hold_is_exact_int,
        "hold_steps_rounded": hold_is_rounded,
        "hold_phase_share_of_completed": hold_phase_share,
        "hold_steps_pct_of_completed": hold_steps_pct,
        "gait_steps": gait_steps_value,
        "gait_steps_raw": gait_steps_raw,
        "gait_steps_exact_integer": gait_is_exact_int,
        "gait_steps_rounded": gait_is_rounded,
        "gait_phase_share_of_completed": gait_phase_share,
        "gait_steps_pct_of_completed": gait_steps_pct,
        "expected_steps": expected_steps_value,
        "expected_steps_raw": expected_steps_raw,
        "expected_steps_exact_integer": expected_is_exact_int,
        "expected_steps_rounded": expected_is_rounded,
        "steps_requested": steps_requested,
        "steps_completed": steps_completed,
        "expected_matches_requested": (
            expected_is_exact_int and expected_steps_value == steps_requested
        ),
        "expected_matches_completed": (
            expected_is_exact_int and expected_steps_value == steps_completed
        ),
        "completed_matches_requested": steps_completed == steps_requested,
        "loads": bool(validated["loads"]),
        "step_error": step_error,
        "nan_or_inf_state": nan_or_inf_state,
        "total_mass_kg": float(validated["total_mass_kg"]),
        "fk_max_error_mm_row0": float(validated["fk_max_error_mm_row0"]),
    }

    # 3. Endpoint geometry consistency
    start_pos = (
        [float(v) for v in validated["position_at_gait_start_m"]]
        if validated["position_at_gait_start_m"] is not None
        else None
    )
    end_pos = [float(v) for v in validated["position_at_end_m"]]
    recorded_disp_xy = (
        [float(v) for v in validated["displacement_xy_m"]]
        if validated["displacement_xy_m"] is not None
        else None
    )
    final_base_height_m = float(validated["final_base_height_m"])
    final_tilt_deg = float(validated["final_tilt_deg"])
    nominal_hip_height_m = gait_params["hip_height_mm"] / 1000.0

    if start_pos is not None:
        computed_disp_xy: list[float] | None = [
            end_pos[0] - start_pos[0],
            end_pos[1] - start_pos[1],
        ]
        height_change_m: float | None = final_base_height_m - start_pos[2]
        start_height_offset_m: float | None = start_pos[2] - nominal_hip_height_m
        start_height_offset_mm: float | None = start_height_offset_m * 1000.0
    else:
        computed_disp_xy = None
        height_change_m = None
        start_height_offset_m = None
        start_height_offset_mm = None

    if recorded_disp_xy is not None and computed_disp_xy is not None:
        disp_xy_max_diff_m: float | None = max(
            abs(recorded_disp_xy[0] - computed_disp_xy[0]),
            abs(recorded_disp_xy[1] - computed_disp_xy[1]),
        )
        disp_xy_consistent: bool | None = disp_xy_max_diff_m <= FLOAT_CONSISTENCY_TOL
    elif recorded_disp_xy is None and computed_disp_xy is None:
        disp_xy_max_diff_m = None
        disp_xy_consistent = True
    else:
        disp_xy_max_diff_m = None
        disp_xy_consistent = False

    final_height_diff_m = abs(final_base_height_m - end_pos[2])
    final_height_consistent = final_height_diff_m <= FLOAT_CONSISTENCY_TOL

    endpoints = {
        "position_at_gait_start_m": start_pos,
        "position_at_end_m": end_pos,
        "displacement_xy_m": recorded_disp_xy,
        "computed_displacement_xy_m": computed_disp_xy,
        "displacement_xy_max_diff_m": disp_xy_max_diff_m,
        "displacement_xy_consistent": disp_xy_consistent,
        "final_base_height_m": final_base_height_m,
        "final_base_height_diff_from_end_z_m": final_height_diff_m,
        "final_base_height_consistent_with_end_z": final_height_consistent,
        "height_change_from_gait_start_m": height_change_m,
        "nominal_hip_height_m": nominal_hip_height_m,
        "start_height_offset_from_nominal_m": start_height_offset_m,
        "start_height_offset_from_nominal_mm": start_height_offset_mm,
        "final_tilt_deg": final_tilt_deg,
    }

    # 4. Recorded anomaly indicators & derived counts
    per_leg_recorded = {
        leg: float(validated["foot_contact_fraction_per_leg"][leg]) for leg in LEGS
    }
    foot_contact_count_mean = float(validated["foot_contact_count_mean"])
    foot_contact_count_min = int(validated["foot_contact_count_min"])
    foot_contact_count_max = int(validated["foot_contact_count_max"])
    non_foot_points = int(validated["non_foot_floor_contact_points_summed_over_steps"])
    targets_outside = bool(validated["targets_outside_joint_range"])
    max_tracking_err = float(validated["max_joint_tracking_error_rad"])
    sat_fraction = float(validated["fraction_steps_with_saturated_actuator"])

    per_leg_estimates: dict[str, dict[str, Any]] = {}
    for leg in LEGS:
        est = estimate_count_from_fraction(
            per_leg_recorded[leg],
            steps_completed,
            nan_or_inf_state=nan_or_inf_state,
            step_error=step_error,
        )
        est["below_hold_phase_share"] = (
            per_leg_recorded[leg] < hold_phase_share
            if hold_phase_share is not None
            else None
        )
        per_leg_estimates[leg] = est

    total_foot_contact_steps = _sum_estimates([per_leg_estimates[leg] for leg in LEGS])
    sum_of_leg_fractions = float(sum(per_leg_recorded.values()))
    foot_mean_diff = abs(sum_of_leg_fractions - foot_contact_count_mean)
    foot_mean_consistent = foot_mean_diff <= FLOAT_CONSISTENCY_TOL

    reconstructed_mean_from_approx = (
        total_foot_contact_steps["approximate_count"] / steps_completed
        if total_foot_contact_steps["approximate_count"] is not None and steps_completed > 0
        else None
    )

    pair_sums = {
        "diagonal_FL_RR": _sum_estimates([per_leg_estimates["FL"], per_leg_estimates["RR"]]),
        "diagonal_FR_RL": _sum_estimates([per_leg_estimates["FR"], per_leg_estimates["RL"]]),
        "front_FL_FR": _sum_estimates([per_leg_estimates["FL"], per_leg_estimates["FR"]]),
        "rear_RL_RR": _sum_estimates([per_leg_estimates["RL"], per_leg_estimates["RR"]]),
        "left_FL_RL": _sum_estimates([per_leg_estimates["FL"], per_leg_estimates["RL"]]),
        "right_FR_RR": _sum_estimates([per_leg_estimates["FR"], per_leg_estimates["RR"]]),
    }

    legs_below_hold_phase_share = (
        [leg for leg in LEGS if per_leg_estimates[leg]["below_hold_phase_share"]]
        if hold_phase_share is not None
        else None
    )
    all_legs_below_hold_phase_share = (
        len(legs_below_hold_phase_share) == len(LEGS)
        if legs_below_hold_phase_share is not None
        else None
    )

    non_foot_points_per_step = (
        non_foot_points / steps_completed if steps_completed > 0 else None
    )

    saturated_steps_est = estimate_count_from_fraction(
        sat_fraction,
        steps_completed,
        nan_or_inf_state=nan_or_inf_state,
        step_error=step_error,
    )
    if saturated_steps_est["approximate_count"] is not None:
        unsaturated_approx: int | None = steps_completed - saturated_steps_est["approximate_count"]
    else:
        unsaturated_approx = None
    unsaturated_raw = (
        steps_completed - saturated_steps_est["raw_product"]
        if saturated_steps_est["raw_product"] is not None
        else None
    )
    unsaturated_steps_est = {
        "stored_fraction": sat_fraction,
        "complement_fraction": 1.0 - sat_fraction,
        "raw_product": unsaturated_raw,
        "approximate_count": unsaturated_approx,
        "is_approximation": True,
        "within_integer_tolerance": saturated_steps_est["within_integer_tolerance"],
        "integer_approximation_unavailable_reason": saturated_steps_est[
            "integer_approximation_unavailable_reason"
        ],
    }

    derived_counts = {
        "recorded_anomaly_indicators": {
            "targets_outside_joint_range": targets_outside,
            "max_joint_tracking_error_rad": max_tracking_err,
            "fraction_steps_with_saturated_actuator": sat_fraction,
            "foot_contact_count_mean": foot_contact_count_mean,
            "foot_contact_count_min": foot_contact_count_min,
            "foot_contact_count_max": foot_contact_count_max,
            "foot_contact_fraction_per_leg": per_leg_recorded,
            "non_foot_floor_contact_points_summed_over_steps": non_foot_points,
        },
        "foot_contacts": {
            "per_leg_approximate_step_counts": per_leg_estimates,
            "sum_across_legs_approximate_step_counts": total_foot_contact_steps,
            "sum_of_leg_fractions": sum_of_leg_fractions,
            "foot_contact_count_mean_diff": foot_mean_diff,
            "foot_contact_count_mean_consistent": foot_mean_consistent,
            "reconstructed_mean_from_approximate_sum": reconstructed_mean_from_approx,
            "pair_sums_approximate_step_counts": pair_sums,
            "hold_phase_share": hold_phase_share,
            "legs_below_hold_phase_share": legs_below_hold_phase_share,
            "all_legs_below_hold_phase_share": all_legs_below_hold_phase_share,
            "note": (
                "Per-leg, summed, and pair foot-contact step counts are approximations "
                "reconstructed from stored floating-point fractions over steps_completed, "
                "not recorded integers."
            ),
        },
        "non_foot_contacts": {
            "total_contact_points_recorded": non_foot_points,
            "mean_contact_points_per_step": non_foot_points_per_step,
            "note": (
                "Mean value is contact points per step (not a fraction of steps, because "
                "multiple non-foot contact points can occur in one step; the number of "
                "steps with non-foot contact is unknown)."
            ),
        },
        "actuator_saturation": {
            "recorded_fraction_steps_with_saturated_actuator": sat_fraction,
            "recorded_pct_steps_with_saturated_actuator": sat_fraction * 100.0,
            "saturated_steps_approximate": saturated_steps_est,
            "unsaturated_steps_approximate": unsaturated_steps_est,
            "hold_steps_reference": hold_steps_value,
            "hold_steps_reference_raw": hold_steps_raw,
            "hold_steps_reference_exact_integer": hold_is_exact_int,
            "hold_steps_reference_rounded": hold_is_rounded,
            "gait_steps_reference": gait_steps_value,
            "gait_steps_reference_raw": gait_steps_raw,
            "gait_steps_reference_exact_integer": gait_is_exact_int,
            "gait_steps_reference_rounded": gait_is_rounded,
            "note": (
                "Saturated and unsaturated step counts are approximations reconstructed "
                "from the stored fraction over steps_completed, not recorded integers. "
                "The JSON does not identify which steps or which actuators were saturated."
            ),
        },
    }

    # 5. Hypothesis status and limitations (no pass/fail verdict)
    hypotheses = [
        {
            "id": "out_of_range_gait_targets",
            "title": "Out-of-range gait targets",
            "recorded_fields": {
                "targets_outside_joint_range": targets_outside,
            },
            "observation": (
                "Recorded flag targets_outside_joint_range is true (checked at 1e-9 rad "
                "tolerance against model joint limits; joint identities and excess "
                "magnitudes are not recorded)."
                if targets_outside
                else "Recorded flag targets_outside_joint_range is false."
            ),
            "causal_attribution": "indeterminate_from_aggregate",
            "missing_time_series_observable": (
                "Per-joint target exceedance beyond [q_min, q_max], joint-limit "
                "constraint force, and step index of first exceedance / stop impact "
                "compared against first tilt divergence and first non-foot floor contact."
            ),
        },
        {
            "id": "actuator_saturation",
            "title": "Actuator saturation",
            "recorded_fields": {
                "fraction_steps_with_saturated_actuator": sat_fraction,
                "max_joint_tracking_error_rad": max_tracking_err,
            },
            "observation": (
                f"Recorded fraction_steps_with_saturated_actuator is {sat_fraction!r} "
                f"and max_joint_tracking_error_rad is {max_tracking_err!r} rad; "
                "step indices and joint identities are not recorded."
            ),
            "causal_attribution": "indeterminate_from_aggregate",
            "missing_time_series_observable": (
                "Per-actuator force actuator_force[j](t), per-actuator saturation flag, "
                "and per-joint tracking error q_cmd[j](t) - q[j](t) evaluated before "
                "tilt diverges and before first non-foot floor contact."
            ),
        },
        {
            "id": "foot_floor_contact_shortage",
            "title": "Foot-floor contact shortage",
            "recorded_fields": {
                "foot_contact_fraction_per_leg": per_leg_recorded,
                "foot_contact_count_mean": foot_contact_count_mean,
                "foot_contact_count_min": foot_contact_count_min,
                "foot_contact_count_max": foot_contact_count_max,
                "non_foot_floor_contact_points_summed_over_steps": non_foot_points,
                "position_at_gait_start_z_m": start_pos[2] if start_pos is not None else None,
            },
            "observation": (
                "All four legs have recorded floor-contact fractions below the hold-phase "
                "share of steps_completed; per-step contact timing is not recorded."
                if all_legs_below_hold_phase_share
                else "Per-leg floor-contact fractions and summed non-foot contact points "
                "are whole-run aggregates; per-step contact timing is not recorded."
            ),
            "causal_attribution": "indeterminate_from_aggregate",
            "missing_time_series_observable": (
                "Per-leg floor-contact boolean, foot vertical height/gap relative to "
                "floor (z_foot), ground-reaction normal and tangential forces, and "
                "per-step non_foot_floor_contact_count across hold and early gait "
                "before tilt diverges."
            ),
        },
        {
            "id": "gait_phase_or_timing",
            "title": "Gait phase / timing",
            "recorded_fields": {
                "settle_s": settle_s,
                "cycle_s": cycle_s,
                "cycles": cycles,
                "duty": gait_params["duty"],
                "steps_per_cycle": gait_params["steps_per_cycle"],
                "position_at_gait_start_m": start_pos,
                "position_at_end_m": end_pos,
                "displacement_xy_m": recorded_disp_xy,
                "final_base_height_m": final_base_height_m,
                "final_tilt_deg": final_tilt_deg,
            },
            "observation": (
                f"Only gait-start and end base snapshots are recorded "
                f"(final_base_height_m={final_base_height_m!r} m, "
                f"final_tilt_deg={final_tilt_deg!r} deg); no intermediate phase or "
                "tipping-axis trajectory is recorded."
            ),
            "causal_attribution": "indeterminate_from_aggregate",
            "missing_time_series_observable": (
                "Per-step base attitude (roll, pitch, yaw, tilt from vertical), angular "
                "velocity, and base position (x, y, z) aligned to gait phase (hold vs "
                "gait, cycle phase 0..1, and commanded stance/swing per leg)."
            ),
        },
    ]

    hypothesis_status_and_limitations = {
        "verdict": None,
        "verdict_policy": "No pass/fail verdict is emitted by this tool.",
        "hypotheses": hypotheses,
        "limitations": [
            (
                "Cause vs after-effect ambiguity: all behavioral fields in this JSON are "
                "whole-run aggregates or endpoint snapshots without per-step time ordering; "
                "separating causes from after-effects requires per-step time-series output."
            ),
            (
                "Approximation notice: step counts obtained by multiplying stored "
                "floating-point fractions by steps_completed are approximations rather "
                "than recorded integer counts."
            ),
            (
                "Unmeasured modeling assumptions: actuator PD gains, servo force/velocity "
                "limits, servo lag, foot/floor contact parameters, and link masses and "
                "inertias are unmeasured simulation assumptions, not hardware measurements."
            ),
            (
                "Single-run offline scope: this report analyses one recorded JSON file "
                "without running any simulation or merging data across runs."
            ),
        ],
    }

    return {
        "run_metadata": run_metadata,
        "accounting": accounting,
        "endpoints": endpoints,
        "derived_counts": derived_counts,
        "hypothesis_status_and_limitations": hypothesis_status_and_limitations,
    }


def _fmt_rounded(value: float, spec: str, unit: str = "") -> str:
    """Format a float to a shortened display precision and explicitly label it rounded."""
    suffix = f" {unit}" if unit else ""
    rounded_str = format(value, spec)
    return f"{rounded_str}{suffix} (rounded from {value!r}{suffix})"


def _fmt_pct_rounded(value: float | None) -> str:
    if value is None:
        return "unavailable (steps_completed == 0)"
    return f"{value:.2f}% (rounded from {value!r}%)"


def _fmt_count_estimate(
    est: dict[str, Any],
    unit: str = "steps",
    *,
    complement: bool = False,
) -> str:
    expr = (
        f"(1 - stored fraction {est['stored_fraction']!r}) * steps_completed"
        if complement
        else f"stored fraction {est['stored_fraction']!r} * steps_completed"
    )
    if est["approximate_count"] is not None:
        return (
            f"~{est['approximate_count']:,} {unit} "
            f"(approximation from {expr} = {est['raw_product']!r})"
        )
    if est["raw_product"] is not None:
        return (
            f"{est['raw_product']!r} {unit} "
            f"(unrounded float approximation from {expr}; "
            f"integer approximation omitted: {est['integer_approximation_unavailable_reason']})"
        )
    return (
        f"unavailable (approximation from {expr}; "
        f"{est['integer_approximation_unavailable_reason']})"
    )


def _fmt_sum_estimate(est: dict[str, Any], unit: str = "steps") -> str:
    if est["approximate_count"] is not None:
        return (
            f"~{est['approximate_count']:,} {unit} "
            f"(approximation; unrounded sum {est['raw_product_sum']!r})"
        )
    if est["raw_product_sum"] is not None:
        return (
            f"{est['raw_product_sum']!r} {unit} "
            f"(unrounded float approximation; integer approximation omitted: "
            f"{est['integer_approximation_unavailable_reason']})"
        )
    return (
        f"unavailable (approximation omitted: "
        f"{est['integer_approximation_unavailable_reason']})"
    )


def _fmt_step_count(
    value: int | float,
    *,
    raw: float,
    exact_integer: bool,
    rounded: bool,
) -> str:
    if exact_integer:
        return f"{int(value):,}"
    if rounded:
        return f"{int(value):,} (rounded from {raw!r})"
    return repr(value)


def _fmt_vec_rounded(vec: list[float], spec: str = ".6f", unit: str = "m") -> str:
    rounded_parts = ", ".join(format(v, spec) for v in vec)
    exact_parts = ", ".join(repr(v) for v in vec)
    return f"[{rounded_parts}] {unit} (rounded from [{exact_parts}] {unit})"


def _fmt_timeseries_sample(sample: dict[str, Any] | None) -> str:
    if sample is None:
        return "unavailable"
    return f"step {sample['step']} at {sample['time_s']!r} s, height {sample['base_height_m']!r} m"


def format_text_report(report: dict[str, Any]) -> str:
    """Format the structured analysis report as deterministic plain text."""
    meta = report["run_metadata"]
    gp = meta["gait_params"]
    acc = report["accounting"]
    ep = report["endpoints"]
    dc = report["derived_counts"]
    anom = dc["recorded_anomaly_indicators"]
    fc = dc["foot_contacts"]
    nfc = dc["non_foot_contacts"]
    sat = dc["actuator_saturation"]
    hyp = report["hypothesis_status_and_limitations"]

    lines: list[str] = []
    lines.append("MuJoCo Trot Result — Offline Single-Run Analysis")
    lines.append("Policy: Read-only offline analysis; no simulation run; no cross-run merging; no pass/fail verdict.")
    lines.append("")

    # 1. Run metadata
    lines.append("1. Run Metadata")
    lines.append(f"  input_file: {meta['input_file']}")
    lines.append(f"  mujoco_version: {meta['mujoco_version']}")
    lines.append(f"  nbody / nu: {meta['nbody']} / {meta['nu']}")
    lines.append(
        "  gait_params: "
        f"steps_per_cycle={gp['steps_per_cycle']}, "
        f"hip_height_mm={gp['hip_height_mm']!r}, "
        f"stride_mm={gp['stride_mm']!r}, "
        f"duty={gp['duty']!r}, "
        f"knee_offset_deg={gp['knee_offset_deg']!r}"
    )
    lines.append(
        f"  timing: settle_s={meta['settle_s']!r}, cycle_s={meta['cycle_s']!r}, "
        f"cycles={meta['cycles']}, timestep_s={meta['timestep_s']!r}"
    )
    lines.append("")

    # 2. Accounting
    lines.append("2. Step Accounting and Integrity Cross-Checks")
    hold_label = _fmt_step_count(
        acc["hold_steps"],
        raw=acc["hold_steps_raw"],
        exact_integer=acc["hold_steps_exact_integer"],
        rounded=acc["hold_steps_rounded"],
    )
    gait_label = _fmt_step_count(
        acc["gait_steps"],
        raw=acc["gait_steps_raw"],
        exact_integer=acc["gait_steps_exact_integer"],
        rounded=acc["gait_steps_rounded"],
    )
    exp_label = _fmt_step_count(
        acc["expected_steps"],
        raw=acc["expected_steps_raw"],
        exact_integer=acc["expected_steps_exact_integer"],
        rounded=acc["expected_steps_rounded"],
    )
    lines.append(
        f"  hold_steps (settle_s / timestep_s): {hold_label} "
        f"({_fmt_pct_rounded(acc['hold_steps_pct_of_completed'])} of steps_completed)"
    )
    lines.append(
        f"  gait_steps (cycles * cycle_s / timestep_s): {gait_label} "
        f"({_fmt_pct_rounded(acc['gait_steps_pct_of_completed'])} of steps_completed)"
    )
    lines.append(
        f"  expected_steps (hold + gait): {exp_label} | "
        f"steps_requested: {acc['steps_requested']:,} | "
        f"steps_completed: {acc['steps_completed']:,}"
    )
    lines.append(
        "  step_count_checks: "
        f"expected==requested={acc['expected_matches_requested']}, "
        f"expected==completed={acc['expected_matches_completed']}, "
        f"completed==requested={acc['completed_matches_requested']}"
    )
    lines.append(
        f"  integrity: loads={acc['loads']}, step_error={acc['step_error']!r}, "
        f"nan_or_inf_state={acc['nan_or_inf_state']}"
    )
    lines.append(
        f"  model_checks: total_mass_kg={_fmt_rounded(acc['total_mass_kg'], '.4f', 'kg')}, "
        f"fk_max_error_mm_row0={_fmt_rounded(acc['fk_max_error_mm_row0'], '.3e', 'mm')}"
    )
    lines.append("")

    # 3. Endpoints
    lines.append("3. Endpoint Geometry Consistency")
    if ep["position_at_gait_start_m"] is not None:
        lines.append(f"  position_at_gait_start_m: {_fmt_vec_rounded(ep['position_at_gait_start_m'])}")
    else:
        lines.append("  position_at_gait_start_m: null (gait start not reached)")
    lines.append(f"  position_at_end_m: {_fmt_vec_rounded(ep['position_at_end_m'])}")
    if ep["displacement_xy_m"] is not None:
        lines.append(f"  displacement_xy_m (recorded): {_fmt_vec_rounded(ep['displacement_xy_m'])}")
    else:
        lines.append("  displacement_xy_m (recorded): null")
    if ep["computed_displacement_xy_m"] is not None:
        lines.append(
            f"  displacement_xy_m (end - start): {_fmt_vec_rounded(ep['computed_displacement_xy_m'])}"
        )
    disp_status = "consistent" if ep["displacement_xy_consistent"] else "mismatch"
    if ep["displacement_xy_max_diff_m"] is not None:
        lines.append(
            f"  displacement_xy_check: {disp_status} "
            f"(max abs diff = {ep['displacement_xy_max_diff_m']!r} m)"
        )
    else:
        lines.append(f"  displacement_xy_check: {disp_status}")
    height_status = "consistent" if ep["final_base_height_consistent_with_end_z"] else "mismatch"
    lines.append(
        f"  final_base_height_m: {_fmt_rounded(ep['final_base_height_m'], '.6f', 'm')} "
        f"vs position_at_end_m[2] ({height_status}, diff = {ep['final_base_height_diff_from_end_z_m']!r} m)"
    )
    if ep["start_height_offset_from_nominal_m"] is not None:
        lines.append(
            "  start_height_offset (gait_start_z - nominal_hip_height): "
            f"{_fmt_rounded(ep['start_height_offset_from_nominal_m'], '+.6f', 'm')} | "
            f"{_fmt_rounded(ep['start_height_offset_from_nominal_mm'], '+.2f', 'mm')}"
        )
    else:
        lines.append("  start_height_offset: unavailable (position_at_gait_start_m is null)")
    if ep["height_change_from_gait_start_m"] is not None:
        lines.append(
            "  height_change (final - gait_start): "
            f"{_fmt_rounded(ep['height_change_from_gait_start_m'], '+.6f', 'm')}"
        )
    else:
        lines.append("  height_change: unavailable (position_at_gait_start_m is null)")
    lines.append(f"  final_tilt_deg: {_fmt_rounded(ep['final_tilt_deg'], '.2f', 'deg')}")
    lines.append("")

    # 4. Recorded anomaly indicators and derived counts
    lines.append("4. Recorded Anomaly Indicators and Derived Counts")
    lines.append("  Recorded anomaly indicators:")
    lines.append(f"    targets_outside_joint_range: {anom['targets_outside_joint_range']}")
    lines.append(
        "    max_joint_tracking_error_rad: "
        f"{_fmt_rounded(anom['max_joint_tracking_error_rad'], '.3f', 'rad')}"
    )
    lines.append(
        "    fraction_steps_with_saturated_actuator: "
        f"{_fmt_rounded(anom['fraction_steps_with_saturated_actuator'], '.6f')} "
        f"({_fmt_pct_rounded(sat['recorded_pct_steps_with_saturated_actuator'])})"
    )
    lines.append(
        "    foot_contact_count_mean (min / max): "
        f"{_fmt_rounded(anom['foot_contact_count_mean'], '.6f')} "
        f"(min {anom['foot_contact_count_min']}, max {anom['foot_contact_count_max']})"
    )
    lines.append(
        "    non_foot_floor_contact_points_summed_over_steps: "
        f"{anom['non_foot_floor_contact_points_summed_over_steps']:,} (exact recorded integer)"
    )

    lines.append("  Foot-contact step-count approximations (derived from stored fractions, not recorded integers):")
    for leg in LEGS:
        est = fc["per_leg_approximate_step_counts"][leg]
        below = est["below_hold_phase_share"]
        below_note = (
            "below hold-phase share"
            if below is True
            else ("at/above hold-phase share" if below is False else "hold-phase comparison unavailable")
        )
        lines.append(
            f"    {leg}: fraction={_fmt_rounded(est['stored_fraction'], '.6f')} -> "
            f"{_fmt_count_estimate(est)} [{below_note}]"
        )
    lines.append(
        "    sum_across_4_legs: "
        f"{_fmt_sum_estimate(fc['sum_across_legs_approximate_step_counts'], unit='foot-contact-steps')}"
    )
    mean_status = "consistent" if fc["foot_contact_count_mean_consistent"] else "mismatch"
    lines.append(
        "    foot_contact_mean_cross_check: "
        f"sum(leg_fractions)={_fmt_rounded(fc['sum_of_leg_fractions'], '.6f')} vs "
        f"foot_contact_count_mean={_fmt_rounded(anom['foot_contact_count_mean'], '.6f')} "
        f"({mean_status}, diff={fc['foot_contact_count_mean_diff']!r})"
    )
    if fc["reconstructed_mean_from_approximate_sum"] is not None:
        lines.append(
            "    reconstructed_mean_from_approximate_sum: "
            f"{_fmt_rounded(fc['reconstructed_mean_from_approximate_sum'], '.6f')} "
            "(approximation from summed approximate counts / steps_completed)"
        )
    ps = fc["pair_sums_approximate_step_counts"]
    lines.append("  Foot-contact pair sums (approximations derived from stored fractions):")
    lines.append(
        f"    diagonal FL+RR: {_fmt_sum_estimate(ps['diagonal_FL_RR'])} | "
        f"FR+RL: {_fmt_sum_estimate(ps['diagonal_FR_RL'])}"
    )
    lines.append(
        f"    front    FL+FR: {_fmt_sum_estimate(ps['front_FL_FR'])} | "
        f"rear  RL+RR: {_fmt_sum_estimate(ps['rear_RL_RR'])}"
    )
    lines.append(
        f"    left     FL+RL: {_fmt_sum_estimate(ps['left_FL_RL'])} | "
        f"right FR+RR: {_fmt_sum_estimate(ps['right_FR_RR'])}"
    )
    if fc["hold_phase_share"] is not None:
        lines.append(
            f"    hold_phase_share_comparison: hold_phase_share="
            f"{_fmt_rounded(fc['hold_phase_share'], '.6f')}; "
            f"legs_below_hold_phase_share={fc['legs_below_hold_phase_share']}; "
            f"all_legs_below_hold_phase_share={fc['all_legs_below_hold_phase_share']}"
        )

    lines.append("  Non-foot floor contacts:")
    lines.append(
        f"    total_contact_points: {nfc['total_contact_points_recorded']:,} (exact recorded integer)"
    )
    if nfc["mean_contact_points_per_step"] is not None:
        lines.append(
            "    mean_contact_points_per_step: "
            f"{_fmt_rounded(nfc['mean_contact_points_per_step'], '.2f', 'contact points/step')} "
            "(contact points per step, NOT a fraction of steps; step count unknown)"
        )
    else:
        lines.append("    mean_contact_points_per_step: unavailable (steps_completed == 0)")

    lines.append("  Actuator saturation step-count approximations (derived from stored fraction, not recorded integers):")
    lines.append(
        f"    saturated_steps:   {_fmt_count_estimate(sat['saturated_steps_approximate'])}"
    )
    lines.append(
        f"    unsaturated_steps: {_fmt_count_estimate(sat['unsaturated_steps_approximate'], complement=True)}"
    )
    lines.append(
        f"    phase_reference:   hold_steps={hold_label}, gait_steps={gait_label} "
        "(NOTE: JSON does not identify which steps or which actuators were saturated)"
    )
    lines.append("")

    # 5. Hypothesis status and limitations
    lines.append("5. Hypothesis Status and Limitations")
    lines.append(f"  verdict: none ({hyp['verdict_policy']})")
    for item in hyp["hypotheses"]:
        lines.append(f"  - {item['title']} [{item['causal_attribution']}]:")
        lines.append(f"      observed: {item['observation']}")
        lines.append(f"      missing_observable: {item['missing_time_series_observable']}")
    lines.append("  Limitations:")
    for lim in hyp["limitations"]:
        lines.append(f"  - {lim}")

    if "timeseries_observations" in report:
        observations = report["timeseries_observations"]
        lines.extend(("", "6. Time-Series Observations (recorded steps)",
                      f"  Input: {observations['input_file']}",
                      f"  {observations['run_assumption']}"))
        onset = observations["contact_onset"]
        for degrees in TILT_OBSERVATION_DEGREES:
            sample = onset["first_tilt_crossings"][str(degrees)]
            event = "never" if sample is None else f"first at {_fmt_timeseries_sample(sample)}"
            lines.append(f"  Tilt exceeds {degrees} degrees: {event}")
        step = observations["first_step_no_foot_contact_after_gait_start"]
        event = "never" if step is None else f"first at step {step}"
        lines.append(f"  No foot contact after gait start: {event}")
        streak = observations["longest_actuator_saturation_streak_steps"]
        lines.append(f"  Longest actuator saturation streak: {streak} steps")
        cycle = onset["first_gait_cycle"]
        hold = onset["hold"]
        lines.extend((
            f"  Gait start: {_fmt_timeseries_sample(onset['gait_start'])}",
            f"  First gait cycle: {cycle['steps_recorded']} of {cycle['steps_expected']} steps recorded",
            f"  First gait cycle recorded min/max height (m): "
            f"{cycle['min_base_height_m']!r} / {cycle['max_base_height_m']!r}",
            f"  First gait cycle end: {_fmt_timeseries_sample(cycle['end'])}",
            f"  Last foot contact: {_fmt_timeseries_sample(onset['last_foot_contact'])}",
            f"  Recorded gait steps with foot contact: {onset['gait_steps_with_foot_contact']}",
            f"  Hold height change (last minus first recorded sample, m): {hold['height_change_m']!r}",
            f"  Height change over the final hold step (m): {hold['last_step_height_change_m']!r}",
        ))

    return "\n".join(lines) + "\n"


def analyse_result_file(path: Path | str) -> dict[str, Any]:
    """Read, validate, and analyse a single result JSON file without modifying it."""
    file_path = Path(path)
    try:
        raw_text = file_path.read_text(encoding="utf-8")
    except OSError as exc:
        raise OSError(f"Unable to read '{file_path}': {exc}") from exc

    def _reject_nonstandard_constant(token: str) -> Any:
        raise ValueError(f"Non-standard JSON constant {token!r} is not allowed")

    try:
        data = json.loads(raw_text, parse_constant=_reject_nonstandard_constant)
    except json.JSONDecodeError as exc:
        raise ValueError(f"Invalid JSON in '{file_path}': {exc}") from exc

    return analyse_result(data, input_file=str(file_path))


def analyse_timeseries(path: Path, gait_start_step: int, steps_per_cycle: int) -> dict[str, Any]:
    """Summarize events in one runner JSONL file in step order."""
    first_tilt_crossings: dict[str, dict[str, Any]] = {}
    first_no_contact = None
    gait_start = cycle_end = last_foot_contact = None
    first_hold = penultimate_hold = last_hold = None
    cycle_heights: list[float] = []
    cycle_end_step = gait_start_step + steps_per_cycle - 1
    gait_contact_steps = 0
    previous_step = -1
    streak = longest_streak = 0
    with path.open(encoding="utf-8") as rows:
        for line_number, line in enumerate(rows, start=1):
            location = f"{path}:{line_number}"
            try:
                record = json.loads(line)
            except json.JSONDecodeError as exc:
                raise ValueError(f"{location}: Invalid JSON: {exc.msg}") from exc
            if not isinstance(record, dict):
                raise ValueError(f"{location}: Expected a JSON object")
            step = record.get("step")
            time_s = record.get("time_s")
            height = record.get("base_height_m")
            tilt = record.get("tilt_deg")
            contacts = record.get("foot_contact")
            saturated = record.get("actuator_saturated")
            if not _is_int(step) or step <= previous_step:
                raise ValueError(f"{location}: 'step' must be a non-negative, strictly increasing integer")
            if not _is_finite_number(time_s):
                raise ValueError(f"{location}: 'time_s' must be a finite number")
            if not _is_finite_number(height):
                raise ValueError(f"{location}: 'base_height_m' must be a finite number")
            if not _is_finite_number(tilt):
                raise ValueError(f"{location}: 'tilt_deg' must be a finite number")
            if not isinstance(contacts, dict) or not all(_is_bool(contacts.get(leg)) for leg in LEGS):
                raise ValueError(f"{location}: 'foot_contact' must contain a boolean for each leg")
            if not _is_bool(saturated):
                raise ValueError(f"{location}: 'actuator_saturated' must be a boolean")

            sample = {"step": step, "time_s": time_s, "base_height_m": height}
            for degrees in TILT_OBSERVATION_DEGREES:
                if tilt > degrees:
                    first_tilt_crossings.setdefault(str(degrees), sample)
            touching = any(contacts[leg] for leg in LEGS)
            if touching:
                last_foot_contact = sample
            if step < gait_start_step:
                if first_hold is None:
                    first_hold = sample
                penultimate_hold, last_hold = last_hold, sample
            else:
                if touching:
                    gait_contact_steps += 1
                elif first_no_contact is None:
                    first_no_contact = step
                if step == gait_start_step:
                    gait_start = sample
                if step <= cycle_end_step:
                    cycle_heights.append(height)
                    if step == cycle_end_step:
                        cycle_end = sample
            if step != previous_step + 1 or not saturated:
                streak = 0
            if saturated:
                streak += 1
                longest_streak = max(longest_streak, streak)
            previous_step = step

    hold_height_change = None
    final_hold_step_change = None
    if penultimate_hold is not None:
        hold_height_change = last_hold["base_height_m"] - first_hold["base_height_m"]
        if (penultimate_hold["step"], last_hold["step"]) == (gait_start_step - 2, gait_start_step - 1):
            final_hold_step_change = last_hold["base_height_m"] - penultimate_hold["base_height_m"]

    return {
        "input_file": str(path),
        "run_assumption": "The summary and time series are assumed to be from the same run, as recorded by the caller.",
        **{f"first_step_tilt_exceeds_{degrees}_deg": first_tilt_crossings.get(str(degrees), {}).get("step")
           for degrees in TILT_OBSERVATION_DEGREES},
        "first_step_no_foot_contact_after_gait_start": first_no_contact,
        "longest_actuator_saturation_streak_steps": longest_streak,
        "contact_onset": {
            "gait_start": gait_start,
            "first_tilt_crossings": {
                str(degrees): first_tilt_crossings.get(str(degrees))
                for degrees in TILT_OBSERVATION_DEGREES
            },
            "first_gait_cycle": {
                "steps_expected": steps_per_cycle,
                "steps_recorded": len(cycle_heights),
                "min_base_height_m": min(cycle_heights, default=None),
                "max_base_height_m": max(cycle_heights, default=None),
                "end": cycle_end,
            },
            "last_foot_contact": last_foot_contact,
            "gait_steps_with_foot_contact": gait_contact_steps,
            "hold": {
                "height_change_m": hold_height_change,
                "last_step_height_change_m": final_hold_step_change,
                "height_decreasing_at_end": (
                    final_hold_step_change < 0 if final_hold_step_change is not None else None
                ),
            },
        },
    }


def analyse_gait_phase(
    path: Path,
    gait_start_step: int,
    cycle_steps: int,
    bins: int,
    *,
    offsets: dict[str, float] | None = None,
    tilt_deg: float = 45.0,
) -> dict[str, Any]:
    """Bin gait steps by trot-cycle phase; report contact fractions and tilt onset.

    Phase bin of a step is ((step - gait_start_step) % cycle_steps) * bins // cycle_steps.
    Per-leg contact fractions are indexed by body phase bin and, shifted by each
    leg's offset, by that leg's own phase bin. The tilt onset is the start of the
    final run of non-decreasing per-bin mean tilt (bins are consecutive
    (cycle, bin) groups) that ends in the group holding the first step above
    ``tilt_deg``; it is None if tilt never exceeds that value in the gait.
    """
    offsets = LEG_PHASE_OFFSETS if offsets is None else offsets
    if cycle_steps <= 0 or bins <= 0 or cycle_steps % bins:
        raise ValueError("cycle_steps must be a positive multiple of bins")
    width = cycle_steps // bins
    counts = [0] * bins
    touching = {leg: [0] * bins for leg in LEGS}
    first_touching = {leg: [0] * bins for leg in LEGS}
    first_counts = [0] * bins
    saturated_steps = gait_steps = 0
    groups: list[list[Any]] = []  # [group_index, tilt_sum, n, first_step]
    crossing_group = crossing_step = None
    previous_step = -1
    with path.open(encoding="utf-8") as rows:
        for line_number, line in enumerate(rows, start=1):
            location = f"{path}:{line_number}"
            try:
                record = json.loads(line)
            except json.JSONDecodeError as exc:
                raise ValueError(f"{location}: Invalid JSON: {exc.msg}") from exc
            if not isinstance(record, dict):
                raise ValueError(f"{location}: Expected a JSON object")
            step, tilt = record.get("step"), record.get("tilt_deg")
            contacts, saturated = record.get("foot_contact"), record.get("actuator_saturated")
            if not _is_int(step) or step <= previous_step:
                raise ValueError(f"{location}: 'step' must be a non-negative, strictly increasing integer")
            previous_step = step
            if step < gait_start_step:
                continue
            if not _is_finite_number(tilt):
                raise ValueError(f"{location}: 'tilt_deg' must be a finite number")
            if not isinstance(contacts, dict) or not all(_is_bool(contacts.get(leg)) for leg in LEGS):
                raise ValueError(f"{location}: 'foot_contact' must contain a boolean for each leg")
            if not _is_bool(saturated):
                raise ValueError(f"{location}: 'actuator_saturated' must be a boolean")
            group = (step - gait_start_step) // width
            b = group % bins
            counts[b] += 1
            gait_steps += 1
            saturated_steps += bool(saturated)
            for leg in LEGS:
                touching[leg][b] += bool(contacts[leg])
            if group < bins:
                first_counts[b] += 1
                for leg in LEGS:
                    first_touching[leg][b] += bool(contacts[leg])
            if not groups or groups[-1][0] != group:
                groups.append([group, 0.0, 0, step])
            groups[-1][1] += tilt
            groups[-1][2] += 1
            if crossing_step is None and tilt > tilt_deg:
                crossing_step, crossing_group = step, len(groups) - 1

    def _frac(hits: list[int], totals: list[int] = counts) -> list[float | None]:
        return [h / n if n else None for h, n in zip(hits, totals)]

    by_body = {leg: _frac(touching[leg]) for leg in LEGS}
    by_leg_phase = {}
    for leg in LEGS:
        shift = round(offsets[leg] * bins)
        by_leg_phase[leg] = [by_body[leg][(k + shift) % bins] for k in range(bins)]

    onset = None
    if crossing_group is not None:
        means = [g[1] / g[2] for g in groups]
        i = crossing_group
        while i > 0 and means[i - 1] <= means[i]:
            i -= 1
        g = groups[i]
        onset = {
            "first_step": g[3],
            "steps_after_gait_start": g[3] - gait_start_step,
            "cycle_index": g[0] // bins,
            "phase_bin": g[0] % bins,
            "phase_fraction": (g[0] % bins) / bins,
            "mean_tilt_deg_at_onset_bin": means[i],
            "crossing_step": crossing_step,
            "crossing_tilt_deg": tilt_deg,
            "bins_in_monotone_run": crossing_group - i + 1,
            "run_reaches_gait_start": i == 0,
        }
    return {
        "input_file": str(path),
        "gait_start_step": gait_start_step,
        "cycle_steps": cycle_steps,
        "bins": bins,
        "steps_per_bin": width,
        "leg_phase_offsets": {leg: offsets[leg] for leg in LEGS},
        "gait_steps": gait_steps,
        "gait_saturated_fraction": saturated_steps / gait_steps if gait_steps else None,
        "steps_in_bin": counts,
        "contact_fraction_by_body_phase_bin": by_body,
        "first_cycle_contact_fraction_by_body_phase_bin": {
            leg: _frac(first_touching[leg], first_counts) for leg in LEGS
        },
        "contact_fraction_by_leg_phase_bin": by_leg_phase,
        "tilt_monotone_onset": onset,
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Offline read-only analyser for a single MuJoCo trot feasibility result JSON "
            "(no simulation execution, no cross-run merging, no pass/fail verdict)."
        )
    )
    parser.add_argument(
        "--timeseries",
        metavar="PATH",
        type=Path,
        help="Path to the per-step JSONL from the same run as result_json.",
    )
    parser.add_argument(
        "--phase-bins",
        metavar="N",
        type=int,
        help="With --timeseries, add per-phase-bin contact fractions and tilt onset "
             "using N bins per gait cycle (e.g. gait_params.steps_per_cycle).",
    )
    parser.add_argument(
        "result_json",
        help="Path to one recorded MuJoCo feasibility result JSON file.",
    )
    parser.add_argument(
        "--format",
        choices=("text", "json"),
        default="text",
        help="Output format written to stdout (default: text).",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.phase_bins is not None and args.timeseries is None:
        parser.error("--phase-bins requires --timeseries")
    try:
        report = analyse_result_file(args.result_json)
        if args.timeseries is not None:
            # Match the runner's first gait-controlled step, including rounding.
            gait_start_step = round(report["accounting"]["hold_steps_raw"])
            metadata = report["run_metadata"]
            steps_per_cycle = round(metadata["cycle_s"] / metadata["timestep_s"])
            report["timeseries_observations"] = analyse_timeseries(
                args.timeseries, gait_start_step, steps_per_cycle
            )
            if args.phase_bins is not None:
                report["gait_phase"] = analyse_gait_phase(
                    args.timeseries, gait_start_step, steps_per_cycle, args.phase_bins
                )
    except (OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    if args.format == "json":
        print(json.dumps(report, indent=2))
    else:
        sys.stdout.write(format_text_report(report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
