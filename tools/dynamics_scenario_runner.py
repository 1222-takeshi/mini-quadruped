#!/usr/bin/env python3
"""Run deterministic kinematic-plus-effects approximations for dynamics scenarios (R4).

IMPORTANT: This tool is a deterministic kinematic-plus-effects approximation,
NOT a physics engine. It does not solve rigid-body dynamics, contact impulse
equations, or closed-loop feedback, and it defines no pass/fail criteria.

From the repository root, run:
    python3 tools/dynamics_scenario_runner.py
    python3 tools/dynamics_scenario_runner.py --output-dir /tmp/dynamics_out
    python3 tools/dynamics_scenario_runner.py --format json
    python3 tools/dynamics_scenario_runner.py --scenario gait_straight --scenario servo_lag

Inputs:
    - simulation/dynamics_params.json (validated for structure/status consistency;
      unmeasured parameters stay null and degrade to explicit 'not modelled' notes)
    - simulation/scenarios/*.json (validated with tools/check_dynamics_inputs.py)
    - Host gait model defaults from software/leg_ik.hpp and software/gait.hpp

See docs/DYNAMICS_SCENARIO_RUNNER.md for the exact model equations and limits.
"""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
import sys

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import check_dynamics_inputs as dyn_chk  # noqa: E402

ROOT = TOOLS_DIR.parent
SOFTWARE_DIR = ROOT / "software"
DEFAULT_PARAMS = dyn_chk.PARAMS
DEFAULT_SCENARIOS = dyn_chk.SCENARIOS

SCHEMA_VERSION = 1
MODEL_KIND = "kinematic-plus-effects approximation (NOT a physics engine)"
DISCLAIMER = (
    "Approximation notice: this output comes from a deterministic "
    "kinematic-plus-effects approximation, NOT a physics engine. "
    "Unmeasured parameters stay null and are explicitly marked 'not modelled'. "
    "No pass/fail criteria are evaluated."
)

# Voltage scaling references documented in docs/FRAME_DESIGN.md and
# simulation/scenarios/gait_straight.json.
NOMINAL_VOLTAGE_V = 6.0
EFFORT_REFERENCE_VOLTAGE_V = 4.8
GRAVITY_M_S2 = 9.80665

LEG_NAMES = ("FL", "FR", "RL", "RR")
SERVO_NAMES = (
    "FL_hip", "FL_knee",
    "FR_hip", "FR_knee",
    "RL_hip", "RL_knee",
    "RR_hip", "RR_knee",
)


@dataclass(frozen=True)
class HostGaitModel:
    """Host gait and leg geometry defaults read from software/leg_ik.hpp and gait.hpp."""

    l1_mm: float
    l2_mm: float
    hip_height_mm: float
    elbow_sign: int
    phase_offset: tuple
    servo_center_deg: float
    hip_dir: tuple
    knee_dir: tuple
    hip_offset_deg: tuple
    knee_offset_deg: tuple

    @property
    def max_reach_mm(self):
        return self.l1_mm + self.l2_mm

    @property
    def min_reach_mm(self):
        return abs(self.l1_mm - self.l2_mm)


def _read_scalar(text, pattern, label):
    match = re.search(pattern, text)
    if match is None:
        raise ValueError(f"host gait model: missing default for {label}")
    return float(match.group(1))


def _read_int(text, pattern, label):
    match = re.search(pattern, text)
    if match is None:
        raise ValueError(f"host gait model: missing default for {label}")
    return int(match.group(1))


def _read_array4(text, pattern, label):
    match = re.search(pattern, text)
    if match is None:
        raise ValueError(f"host gait model: missing default array for {label}")
    values = tuple(float(item.strip()) for item in match.group(1).split(","))
    if len(values) != 4:
        raise ValueError(f"host gait model: expected 4 entries for {label}, got {len(values)}")
    return values


def load_host_gait_model(software_dir=SOFTWARE_DIR):
    """Load the fixed host gait model defaults from software/leg_ik.hpp and gait.hpp."""
    software_path = Path(software_dir)
    leg_ik_text = (software_path / "leg_ik.hpp").read_text(encoding="utf-8")
    gait_text = (software_path / "gait.hpp").read_text(encoding="utf-8")

    elbow_sign = _read_int(gait_text, r"\bint\s+elbow_sign\s*=\s*([+-]?\d+)\s*;", "elbow_sign")
    if elbow_sign not in (-1, 1):
        raise ValueError(f"host gait model: elbow_sign must be -1 or +1, got {elbow_sign}")

    return HostGaitModel(
        l1_mm=_read_scalar(leg_ik_text, r"\bdouble\s+l1\s*=\s*([+-]?[\d.]+)\s*;", "l1"),
        l2_mm=_read_scalar(leg_ik_text, r"\bdouble\s+l2\s*=\s*([+-]?[\d.]+)\s*;", "l2"),
        hip_height_mm=_read_scalar(gait_text, r"\bdouble\s+hip_height\s*=\s*([+-]?[\d.]+)\s*;",
                                   "hip_height"),
        elbow_sign=elbow_sign,
        phase_offset=_read_array4(gait_text, r"phase_offset\s*=\s*\{([^}]+)\}", "phase_offset"),
        servo_center_deg=_read_scalar(
            gait_text, r"\bdouble\s+servo_center\s*=\s*([+-]?[\d.]+)\s*;", "servo_center"
        ),
        hip_dir=_read_array4(gait_text, r"hip_dir\s*=\s*\{([^}]+)\}", "hip_dir"),
        knee_dir=_read_array4(gait_text, r"knee_dir\s*=\s*\{([^}]+)\}", "knee_dir"),
        hip_offset_deg=_read_array4(gait_text, r"hip_offset\s*=\s*\{([^}]+)\}", "hip_offset"),
        knee_offset_deg=_read_array4(gait_text, r"knee_offset\s*=\s*\{([^}]+)\}", "knee_offset"),
    )


def validate_dynamics_params(data):
    """Validate dynamics_params.json structure and unmeasured/null invariants."""
    dyn_chk.keys(data, {"schema_version", "scope"} | dyn_chk.PARAM_NAMES, "dynamics params")
    dyn_chk.require(data["schema_version"] == 1, "schema_version: expected 1")
    dyn_chk.require(
        isinstance(data["scope"], str) and "kinematics-only" in data["scope"],
        "scope: must state that the model is kinematics-only",
    )
    for name in sorted(dyn_chk.PARAM_NAMES):
        record = data[name]
        dyn_chk.keys(record, dyn_chk.RECORD_KEYS, name)
        dyn_chk.require(
            record["status"] in dyn_chk.PARAM_STATUSES,
            f"{name}: status must be one of {sorted(dyn_chk.PARAM_STATUSES)}",
        )
        dyn_chk.require(isinstance(record["unit"], str) and record["unit"], f"{name}: missing unit")
        dyn_chk.require(
            isinstance(record["provenance"], str) and record["provenance"].strip(),
            f"{name}: missing provenance",
        )
        dyn_chk.require(
            (record["value"] is None) == (record["status"] == "unmeasured"),
            f"{name}: value is null if and only if status is 'unmeasured'",
        )

    masses = data["link_mass"]["value"]
    if masses is not None:
        dyn_chk.keys(masses, {"base_link", *dyn_chk.LINK_ROLES.values()}, "link_mass.value")
        dyn_chk.require(
            all(dyn_chk.number(m) and m > 0 for m in masses.values()),
            "link_mass: expected positive numbers",
        )
    inertia = data["link_inertia"]["value"]
    if inertia is not None:
        dyn_chk.keys(inertia, {"model", "applies_to"}, "link_inertia.value")

    for scalar_name in ("servo_effort_limit", "servo_velocity_limit"):
        value = data[scalar_name]["value"]
        if value is not None:
            dyn_chk.require(
                dyn_chk.number(value) and value > 0,
                f"{scalar_name}: expected a positive finite number",
            )
    for nonneg_name in ("servo_lag_time_constant", "foot_friction_coefficient"):
        value = data[nonneg_name]["value"]
        if value is not None:
            dyn_chk.require(
                dyn_chk.number(value) and value >= 0,
                f"{nonneg_name}: expected a non-negative finite number",
            )


def load_dynamics_params(path=DEFAULT_PARAMS):
    data = dyn_chk.load(path)
    validate_dynamics_params(data)
    return data


def load_scenarios(scenarios_path=DEFAULT_SCENARIOS, selected=None):
    """Load and validate scenarios from a directory or a single JSON file."""
    path = Path(scenarios_path)
    if path.is_file():
        paths = [path]
    elif path.is_dir():
        paths = sorted(path.glob("*.json"))
        dyn_chk.require(paths, f"{path}: no scenario files")
    else:
        raise FileNotFoundError(f"scenarios path does not exist: {path}")

    loaded = {}
    for item in paths:
        data = dyn_chk.load(item)
        dyn_chk.check_scenario(data, item.stem)
        loaded[data["name"]] = data

    if selected:
        unknown = [name for name in selected if name not in loaded]
        if unknown:
            raise ValueError(f"unknown scenario(s): {', '.join(sorted(set(unknown)))}")
        wanted = set(selected)
        loaded = {name: loaded[name] for name in loaded if name in wanted}

    ordered_names = sorted(loaded, key=lambda name: (name != "gait_straight", name))
    return [loaded[name] for name in ordered_names]


def _wrap_unit(phase):
    """Wrap phase into [0.0, 1.0)."""
    u = math.fmod(phase, 1.0)
    if u < 0.0:
        u += 1.0
    if u >= 1.0:
        u = 0.0
    return u


def cycle_phase(step_index, steps_per_cycle):
    """Compute per-cycle base phase matching host indexing (i / steps_per_cycle)."""
    return (step_index % steps_per_cycle) / steps_per_cycle


def _phase_subintervals(u_start, dphase, duty):
    """Split [u_start, u_start + dphase] at stance/swing boundaries (0 and duty mod 1).

    Returns a list of (p_start, p_end, in_stance) tuples covering the full step interval.
    """
    p0 = u_start
    p1 = u_start + dphase
    tol = 1e-12 * dphase
    cuts = [p0]
    for boundary in (duty, 1.0, 1.0 + duty):
        if p0 + tol < boundary < p1 - tol:
            cuts.append(boundary)
    cuts.append(p1)

    subintervals = []
    for a, b in zip(cuts, cuts[1:]):
        mid = _wrap_unit(0.5 * (a + b))
        subintervals.append((a, b, mid < duty))
    return subintervals


def _step_leg_servos(prev_leg_servo, cmd_leg_servo, dt_step, effective_lag_s, effective_vel_deg_s):
    """Advance one leg's (hip, knee) actual servo angles over dt_step."""
    alpha_sub = (1.0 - math.exp(-dt_step / effective_lag_s)) if effective_lag_s > 0.0 else 1.0
    max_delta_sub = (effective_vel_deg_s * dt_step) if effective_vel_deg_s is not None else None
    out = []
    for s in range(2):
        filtered = prev_leg_servo[s] + alpha_sub * (cmd_leg_servo[s] - prev_leg_servo[s])
        delta = filtered - prev_leg_servo[s]
        if max_delta_sub is not None and abs(delta) > max_delta_sub:
            delta = math.copysign(max_delta_sub, delta)
        out.append(prev_leg_servo[s] + delta)
    return tuple(out)


def foot_position(phase, leg_index, gait_cfg, host):
    """Compute hip-relative foot target (x_mm, z_mm, in_stance) matching software/gait.cpp."""
    u = _wrap_unit(phase)

    is_left = leg_index in (0, 2)
    stride = gait_cfg["stride_mm"] * ((1.0 - gait_cfg["turn"]) if is_left else (1.0 + gait_cfg["turn"]))
    half = stride / 2.0
    duty = gait_cfg["duty"]

    if u < duty:
        x = half - stride * (u / duty)
        lift = 0.0
        in_stance = True
    else:
        v = (u - duty) / (1.0 - duty)
        x = -half * math.cos(math.pi * v)
        lift = gait_cfg["step_height_mm"] * math.sin(math.pi * v)
        in_stance = False

    return gait_cfg["direction"] * x, host.hip_height_mm - lift, in_stance


def forward_kinematics(a1_rad, a2_rad, host):
    """Compute hip-relative foot position (x_mm, z_mm) matching software/leg_ik.cpp."""
    x = host.l1_mm * math.sin(a1_rad) + host.l2_mm * math.sin(a1_rad + a2_rad)
    z = host.l1_mm * math.cos(a1_rad) + host.l2_mm * math.cos(a1_rad + a2_rad)
    return x, z


def inverse_kinematics(x_mm, z_mm, host):
    """Compute joint angles (a1_rad, a2_rad) matching software/leg_ik.cpp."""
    r2 = x_mm * x_mm + z_mm * z_mm
    r = math.sqrt(r2)
    if r > host.max_reach_mm:
        raise ValueError(f"unreachable: target ({x_mm:.3f}, {z_mm:.3f}) mm beyond max reach")
    if r < host.min_reach_mm:
        raise ValueError(f"unreachable: target ({x_mm:.3f}, {z_mm:.3f}) mm inside min reach")
    if r < 1e-9:
        raise ValueError("unreachable: target at hip origin")

    cos_a2 = (r2 - host.l1_mm * host.l1_mm - host.l2_mm * host.l2_mm) / (
        2.0 * host.l1_mm * host.l2_mm
    )
    cos_a2 = max(-1.0, min(1.0, cos_a2))
    a2 = host.elbow_sign * math.acos(cos_a2)
    a1 = math.atan2(x_mm, z_mm) - math.atan2(
        host.l2_mm * math.sin(a2),
        host.l1_mm + host.l2_mm * math.cos(a2),
    )
    return a1, a2


def to_servo_angles(leg_index, a1_deg, a2_deg, host):
    """Map joint angles [deg] to servo command angles [deg] matching software/gait.cpp."""
    hip = host.servo_center_deg + host.hip_dir[leg_index] * a1_deg + host.hip_offset_deg[leg_index]
    knee = (
        host.servo_center_deg + host.knee_dir[leg_index] * a2_deg + host.knee_offset_deg[leg_index]
    )
    return hip, knee


def from_servo_angles(leg_index, hip_deg, knee_deg, host):
    """Inverse of to_servo_angles: servo angles [deg] -> joint angles [deg]."""
    a1_deg = (hip_deg - host.servo_center_deg - host.hip_offset_deg[leg_index]) / host.hip_dir[leg_index]
    a2_deg = (
        knee_deg - host.servo_center_deg - host.knee_offset_deg[leg_index]
    ) / host.knee_dir[leg_index]
    return a1_deg, a2_deg


def leg_step_slip(leg_index, prev_leg_phase, prev_foot, prev_servo, act_foot, act_servo,
                  prev_vx_m_s, gait, host, dt_s, mu, effective_lag_s, effective_vel_deg_s,
                  scenario_name="scenario"):
    """Phase-split slip accounting for one leg over one gait step.

    Splits the step at stance/swing boundaries, and for stance sub-intervals
    compares the required friction ratio |x|/z + |a_x|/g with ``mu``.

    ``prev_foot``/``act_foot`` are hip-relative (x_mm, z_mm) actual foot positions at the
    start/end of the step, ``prev_servo``/``act_servo`` the actual (hip, knee) servo
    angles. ``host`` may carry a per-leg ``hip_height_mm`` (e.g. a compensation offset);
    it is used for the interior sub-interval foot targets.

    Returns (slip_mm, slipped, max_required_friction, end_vx_m_s).
    """
    dphase = 1.0 / gait["steps_per_cycle"]
    subintervals = _phase_subintervals(prev_leg_phase, dphase, gait["duty"])
    slip_mm = 0.0
    slipped = False
    max_required_friction = 0.0
    vx_carry = prev_vx_m_s
    seg_start_foot = prev_foot
    seg_start_servo = prev_servo

    for idx_sub, (p_start, p_end, seg_in_stance) in enumerate(subintervals):
        dt_sub = ((p_end - p_start) / dphase) * dt_s
        if idx_sub == len(subintervals) - 1:
            seg_end_foot = act_foot
            seg_end_servo = act_servo
        else:
            x_b, z_b, _ = foot_position(p_end, leg_index, gait, host)
            a1_b, a2_b = inverse_kinematics(x_b, z_b, host)
            cmd_leg_b = to_servo_angles(
                leg_index, math.degrees(a1_b), math.degrees(a2_b), host
            )
            seg_end_servo = _step_leg_servos(
                seg_start_servo,
                cmd_leg_b,
                dt_sub,
                effective_lag_s,
                effective_vel_deg_s,
            )
            b1_deg, b2_deg = from_servo_angles(
                leg_index, seg_end_servo[0], seg_end_servo[1], host
            )
            seg_end_foot = forward_kinematics(
                math.radians(b1_deg), math.radians(b2_deg), host
            )

        dx_mm = seg_end_foot[0] - seg_start_foot[0]
        vx_m_s = (dx_mm / 1000.0) / dt_sub
        ax_m_s2 = (vx_m_s - vx_carry) / dt_s
        if seg_in_stance:
            z_act_mm = seg_end_foot[1]
            if z_act_mm <= 0.0:
                raise ValueError(
                    f"{scenario_name}: non-positive stance foot z ({z_act_mm:.3f} mm)"
                )
            mu_required = abs(seg_end_foot[0]) / z_act_mm + abs(ax_m_s2) / GRAVITY_M_S2
            max_required_friction = max(max_required_friction, mu_required)
            if mu == 0.0:
                if abs(dx_mm) > 0.0:
                    slip_mm += abs(dx_mm)
                    slipped = True
            elif mu_required > mu:
                slip_mm += (1.0 - (mu / mu_required)) * abs(dx_mm)
                slipped = True
        vx_carry = vx_m_s
        seg_start_foot = seg_end_foot
        seg_start_servo = seg_end_servo

    return slip_mm, slipped, max_required_friction, vx_carry


def _build_unmeasured_and_notes(scenario, params):
    """Collect explicit 'not modelled' notes for unmeasured params and approximation limits."""
    unmeasured = {}
    notes = []

    for name in sorted(dyn_chk.PARAM_NAMES):
        rec = params[name]
        if rec["status"] != "unmeasured":
            continue
        if name == "servo_lag_time_constant":
            note = (
                "not modelled from hardware (unmeasured; value is null in dynamics_params.json); "
                f"scenario {scenario['servo']['status']} sweep "
                f"lag_time_constant_s={scenario['servo']['lag_time_constant_s']:g} s applied"
            )
        elif name == "foot_friction_coefficient":
            note = (
                "not modelled from hardware (unmeasured; value is null in dynamics_params.json); "
                f"scenario {scenario['surface']['status']} sweep "
                f"friction_coefficient={scenario['surface']['friction_coefficient']:g} applied"
            )
        elif name == "imu_noise_density":
            gyro = scenario["imu"]["gyro_noise_rad_s"]
            accel = scenario["imu"]["accel_noise_m_s2"]
            note = (
                "not modelled (unmeasured; value is null in dynamics_params.json; "
                "open-loop gait approximation has no IMU feedback loop; "
                f"scenario {scenario['imu']['status']} values "
                f"gyro_noise_rad_s={gyro:g}, accel_noise_m_s2={accel:g} recorded only)"
            )
        else:
            note = "not modelled (unmeasured; value is null in dynamics_params.json)"

        unmeasured[name] = {
            "value": None,
            "unit": rec["unit"],
            "status": rec["status"],
            "note": note,
        }
        notes.append(f"{name}: {note}")

    if params["link_inertia"]["status"] != "unmeasured":
        notes.append(
            "link_inertia: not modelled in rigid-body rotational dynamics "
            f"({MODEL_KIND})"
        )
    if params["imu_noise_density"]["status"] != "unmeasured":
        notes.append(
            "imu_noise: not modelled in open-loop foot/servo tracking "
            f"({MODEL_KIND})"
        )

    return unmeasured, notes


def _round(value, digits=6):
    return None if value is None else round(float(value), digits)


def run_scenario(scenario, params, host):
    """Run one scenario through the kinematic-plus-effects approximation."""
    gait = scenario["gait"]
    duration_s = float(scenario["duration_s"])
    if not math.isfinite(duration_s) or duration_s <= 0.0:
        raise ValueError(f"{scenario['name']}: duration_s must be a positive finite number")
    steps_per_cycle = gait["steps_per_cycle"]
    dt_s = gait["cycle_period_s"] / steps_per_cycle
    dphase = 1.0 / steps_per_cycle
    if duration_s < dt_s:
        num_steps = 0
    else:
        num_steps = int(math.floor(duration_s / dt_s + 1e-9))
    sample_count = num_steps + 1

    voltage_v = float(scenario["supply"]["voltage_v"])
    voltage_scale = voltage_v / NOMINAL_VOLTAGE_V

    vel_val = params["servo_velocity_limit"]["value"]
    if vel_val is not None:
        effective_vel_rad_s = float(vel_val) * voltage_scale
        effective_vel_deg_s = math.degrees(effective_vel_rad_s)
        max_servo_delta_deg = effective_vel_deg_s * dt_s
    else:
        effective_vel_rad_s = None
        effective_vel_deg_s = None
        max_servo_delta_deg = None

    effort_val = params["servo_effort_limit"]["value"]
    if effort_val is not None:
        effective_effort_limit_nm = float(effort_val) * (voltage_v / EFFORT_REFERENCE_VOLTAGE_V)
    else:
        effective_effort_limit_nm = None

    masses = params["link_mass"]["value"]
    if masses is not None:
        total_mass_kg = (
            float(masses["base_link"])
            + 4.0 * (float(masses["leg_upper"]) + float(masses["leg_lower"]))
        )
    else:
        total_mass_kg = None

    raw_lag_s = float(scenario["servo"]["lag_time_constant_s"])
    effective_lag_s = (raw_lag_s / voltage_scale) if raw_lag_s > 0.0 else 0.0
    alpha = (1.0 - math.exp(-dt_s / effective_lag_s)) if effective_lag_s > 0.0 else 1.0
    mu = float(scenario["surface"]["friction_coefficient"])

    # Per-servo tracking accumulators
    servo_min_cmd = [math.inf] * 8
    servo_max_cmd = [-math.inf] * 8
    servo_max_cmd_step = [0.0] * 8
    servo_max_act_step = [0.0] * 8
    servo_max_lag_err = [0.0] * 8
    servo_lag_err_sq = [0.0] * 8

    # Per-leg tracking accumulators
    leg_min_x = [math.inf] * 4
    leg_max_x = [-math.inf] * 4
    leg_min_z = [math.inf] * 4
    leg_max_z = [-math.inf] * 4
    leg_max_foot_err = [0.0] * 4
    leg_slip_mm = [0.0] * 4

    prev_cmd = None
    prev_actual = None
    prev_act_feet = None
    prev_leg_phases = None
    prev_vx_m_s = [0.0] * 4

    rate_limited_steps = 0 if max_servo_delta_deg is not None else None
    slip_step_count = 0
    max_required_friction = 0.0
    peak_static_torque_nm = 0.0 if total_mass_kg is not None else None

    for k in range(sample_count):
        base_phase = cycle_phase(k, steps_per_cycle)
        cmd_servo = []
        cmd_feet = []
        stances = []
        leg_phases = []

        for j in range(4):
            leg_phase = _wrap_unit(base_phase + host.phase_offset[j])
            x_cmd, z_cmd, in_stance = foot_position(leg_phase, j, gait, host)
            a1_rad, a2_rad = inverse_kinematics(x_cmd, z_cmd, host)
            hip_cmd, knee_cmd = to_servo_angles(j, math.degrees(a1_rad), math.degrees(a2_rad), host)
            cmd_servo.extend((hip_cmd, knee_cmd))
            cmd_feet.append((x_cmd, z_cmd))
            stances.append(in_stance)
            leg_phases.append(leg_phase)

            leg_min_x[j] = min(leg_min_x[j], x_cmd)
            leg_max_x[j] = max(leg_max_x[j], x_cmd)
            leg_min_z[j] = min(leg_min_z[j], z_cmd)
            leg_max_z[j] = max(leg_max_z[j], z_cmd)

        # First-order servo lag + voltage-scaled velocity limiting.
        if prev_actual is None:
            actual_servo = list(cmd_servo)
        else:
            actual_servo = []
            step_was_rate_limited = False
            for s in range(8):
                filtered = prev_actual[s] + alpha * (cmd_servo[s] - prev_actual[s])
                delta = filtered - prev_actual[s]
                if max_servo_delta_deg is not None and abs(delta) > max_servo_delta_deg:
                    delta = math.copysign(max_servo_delta_deg, delta)
                    step_was_rate_limited = True
                actual_servo.append(prev_actual[s] + delta)
            if step_was_rate_limited and rate_limited_steps is not None:
                rate_limited_steps += 1

        # Servo step and lag error metrics.
        for s in range(8):
            c_val = cmd_servo[s]
            a_val = actual_servo[s]
            servo_min_cmd[s] = min(servo_min_cmd[s], c_val)
            servo_max_cmd[s] = max(servo_max_cmd[s], c_val)
            if prev_cmd is not None:
                servo_max_cmd_step[s] = max(servo_max_cmd_step[s], abs(c_val - prev_cmd[s]))
                servo_max_act_step[s] = max(servo_max_act_step[s], abs(a_val - prev_actual[s]))
            err = abs(c_val - a_val)
            servo_max_lag_err[s] = max(servo_max_lag_err[s], err)
            servo_lag_err_sq[s] += err * err

        # Actual foot positions via forward kinematics + static torque + friction-limited slip.
        act_feet = []
        act_joints_rad = []
        for j in range(4):
            a1_deg, a2_deg = from_servo_angles(j, actual_servo[2 * j], actual_servo[2 * j + 1], host)
            a1_rad = math.radians(a1_deg)
            a2_rad = math.radians(a2_deg)
            x_act, z_act = forward_kinematics(a1_rad, a2_rad, host)
            act_feet.append((x_act, z_act))
            act_joints_rad.append((a1_rad, a2_rad))
            foot_err = math.hypot(cmd_feet[j][0] - x_act, cmd_feet[j][1] - z_act)
            leg_max_foot_err[j] = max(leg_max_foot_err[j], foot_err)

        n_stance = sum(1 for st in stances if st)
        if total_mass_kg is not None and n_stance > 0:
            fn_n = total_mass_kg * GRAVITY_M_S2 / n_stance
            for j in range(4):
                if not stances[j]:
                    continue
                x_act_m = act_feet[j][0] / 1000.0
                a1_rad, a2_rad = act_joints_rad[j]
                tau_hip = fn_n * abs(x_act_m)
                tau_knee = fn_n * (host.l2_mm / 1000.0) * abs(math.sin(a1_rad + a2_rad))
                peak_static_torque_nm = max(peak_static_torque_nm, tau_hip, tau_knee)

        if prev_act_feet is not None:
            for j in range(4):
                slip_mm, leg_slipped, leg_mu_required, prev_vx_m_s[j] = leg_step_slip(
                    j,
                    prev_leg_phases[j],
                    prev_act_feet[j],
                    (prev_actual[2 * j], prev_actual[2 * j + 1]),
                    act_feet[j],
                    (actual_servo[2 * j], actual_servo[2 * j + 1]),
                    prev_vx_m_s[j],
                    gait,
                    host,
                    dt_s,
                    mu,
                    effective_lag_s,
                    effective_vel_deg_s,
                    scenario["name"],
                )
                leg_slip_mm[j] += slip_mm
                max_required_friction = max(max_required_friction, leg_mu_required)
                if leg_slipped:
                    slip_step_count += 1

        prev_cmd = cmd_servo
        prev_actual = actual_servo
        prev_act_feet = act_feet
        prev_leg_phases = leg_phases

    max_cmd_step_idx = max(range(8), key=lambda idx: servo_max_cmd_step[idx])
    max_act_step_idx = max(range(8), key=lambda idx: servo_max_act_step[idx])
    max_lag_idx = max(range(8), key=lambda idx: servo_max_lag_err[idx])

    max_cmd_step_deg = servo_max_cmd_step[max_cmd_step_idx]
    max_act_step_deg = servo_max_act_step[max_act_step_idx]
    max_cmd_step_servo = SERVO_NAMES[max_cmd_step_idx] if max_cmd_step_deg > 0.0 else None
    max_act_step_servo = SERVO_NAMES[max_act_step_idx] if max_act_step_deg > 0.0 else None
    max_cmd_rate_deg_s = max_cmd_step_deg / dt_s
    max_act_rate_deg_s = max_act_step_deg / dt_s
    max_lag_err_deg = servo_max_lag_err[max_lag_idx]
    max_lag_err_servo = SERVO_NAMES[max_lag_idx] if max_lag_err_deg > 0.0 else None
    rms_lag_err_deg = math.sqrt(sum(servo_lag_err_sq) / (8 * sample_count))
    total_slip_mm = sum(leg_slip_mm)

    if effective_vel_deg_s is not None:
        peak_velocity_utilization = max_cmd_rate_deg_s / effective_vel_deg_s
    else:
        peak_velocity_utilization = None

    if peak_static_torque_nm is not None and effective_effort_limit_nm is not None:
        peak_effort_utilization = peak_static_torque_nm / effective_effort_limit_nm
    else:
        peak_effort_utilization = None

    unmeasured_params, not_modelled_notes = _build_unmeasured_and_notes(scenario, params)

    per_servo = {}
    for s, servo_name in enumerate(SERVO_NAMES):
        per_servo[servo_name] = {
            "min_cmd_deg": _round(servo_min_cmd[s], 4),
            "max_cmd_deg": _round(servo_max_cmd[s], 4),
            "max_cmd_step_deg": _round(servo_max_cmd_step[s], 4),
            "max_actual_step_deg": _round(servo_max_act_step[s], 4),
            "max_lag_error_deg": _round(servo_max_lag_err[s], 4),
            "rms_lag_error_deg": _round(math.sqrt(servo_lag_err_sq[s] / sample_count), 4),
        }

    per_leg = {}
    for j, leg_name in enumerate(LEG_NAMES):
        is_left = j in (0, 2)
        leg_stride = gait["stride_mm"] * ((1.0 - gait["turn"]) if is_left else (1.0 + gait["turn"]))
        per_leg[leg_name] = {
            "stride_mm": _round(leg_stride, 4),
            "commanded_x_range_mm": [_round(leg_min_x[j], 4), _round(leg_max_x[j], 4)],
            "commanded_z_range_mm": [_round(leg_min_z[j], 4), _round(leg_max_z[j], 4)],
            "max_foot_tracking_error_mm": _round(leg_max_foot_err[j], 4),
            "estimated_slip_mm": _round(leg_slip_mm[j], 4),
        }

    return {
        "schema_version": SCHEMA_VERSION,
        "model_kind": MODEL_KIND,
        "disclaimer": DISCLAIMER,
        "pass_criteria": None,
        "scenario": {
            "name": scenario["name"],
            "description": scenario["description"],
            "duration_s": scenario["duration_s"],
            "dt_s": _round(dt_s, 6),
            "sample_count": sample_count,
            "gait": dict(gait),
            "surface": dict(scenario["surface"]),
            "servo": dict(scenario["servo"]),
            "supply": dict(scenario["supply"]),
            "imu": dict(scenario["imu"]),
            "notes": scenario["notes"],
        },
        "host_gait_model": {
            "l1_mm": host.l1_mm,
            "l2_mm": host.l2_mm,
            "hip_height_mm": host.hip_height_mm,
            "elbow_sign": host.elbow_sign,
            "servo_center_deg": host.servo_center_deg,
            "phase_offset": list(host.phase_offset),
            "knee_offset_deg": list(host.knee_offset_deg),
        },
        "effects": {
            "voltage_scale": _round(voltage_scale, 6),
            "effective_lag_time_constant_s": _round(effective_lag_s, 6),
            "effective_velocity_limit_rad_s": _round(effective_vel_rad_s, 6),
            "effective_velocity_limit_deg_s": _round(effective_vel_deg_s, 4),
            "effective_effort_limit_nm": _round(effective_effort_limit_nm, 6),
            "total_mass_kg": _round(total_mass_kg, 6),
        },
        "metrics": {
            "max_commanded_servo_step_deg": _round(max_cmd_step_deg, 4),
            "max_commanded_servo_step_servo": max_cmd_step_servo,
            "max_actual_servo_step_deg": _round(max_act_step_deg, 4),
            "max_actual_servo_step_servo": max_act_step_servo,
            "max_commanded_servo_rate_deg_s": _round(max_cmd_rate_deg_s, 3),
            "max_actual_servo_rate_deg_s": _round(max_act_rate_deg_s, 3),
            "max_lag_error_deg": _round(max_lag_err_deg, 4),
            "max_lag_error_servo": max_lag_err_servo,
            "rms_lag_error_deg": _round(rms_lag_err_deg, 4),
            "max_foot_tracking_error_mm": _round(max(leg_max_foot_err), 4),
            "rate_limited_step_count": rate_limited_steps,
            "peak_velocity_utilization": _round(peak_velocity_utilization, 4),
            "estimated_slip_distance_total_mm": _round(total_slip_mm, 4),
            "estimated_slip_distance_per_leg_mean_mm": _round(total_slip_mm / 4.0, 4),
            "estimated_slip_distance_per_leg_mm": {
                LEG_NAMES[j]: _round(leg_slip_mm[j], 4) for j in range(4)
            },
            "max_required_friction": _round(max_required_friction, 4),
            "slip_step_count": slip_step_count,
            "peak_static_torque_nm": _round(peak_static_torque_nm, 6),
            "peak_effort_utilization": _round(peak_effort_utilization, 4),
        },
        "per_servo": per_servo,
        "per_leg": per_leg,
        "unmeasured_parameters": unmeasured_params,
        "not_modelled_notes": not_modelled_notes,
    }


def _fmt_opt(value, fmt, suffix=""):
    if value is None:
        return "not modelled"
    return f"{format(value, fmt)}{suffix}"


def _fmt_pct(value):
    if value is None:
        return "not modelled"
    return f"{value * 100.0:.1f}%"


def _scenario_note_tag(summary, baseline_mu=None):
    sc = summary["scenario"]
    eff = summary["effects"]
    m = summary["metrics"]
    tags = []
    if sc["gait"]["turn"] != 0.0:
        tags.append(f"turn={sc['gait']['turn']:+g}")
    if sc["servo"]["lag_time_constant_s"] > 0.0:
        tags.append(f"lag_eff={eff['effective_lag_time_constant_s']:g}s")
    if sc["supply"]["voltage_v"] != NOMINAL_VOLTAGE_V:
        tags.append(f"V={sc['supply']['voltage_v']:g}V")
    ref_mu = 0.6 if baseline_mu is None else baseline_mu
    if sc["surface"]["friction_coefficient"] != ref_mu:
        tags.append(f"mu={sc['surface']['friction_coefficient']:g}")
    if sc["imu"]["gyro_noise_rad_s"] > 0.0 or sc["imu"]["accel_noise_m_s2"] > 0.0:
        tags.append("IMU noise not modelled")
    if m["rate_limited_step_count"]:
        tags.append(f"rate-limited({m['rate_limited_step_count']})")
    if not tags:
        tags.append("baseline")
    return "; ".join(tags)


def format_scenario_markdown(summary):
    """Render one per-scenario summary as deterministic Markdown."""
    sc = summary["scenario"]
    eff = summary["effects"]
    m = summary["metrics"]

    lines = [
        f"# Scenario summary: `{sc['name']}`",
        "",
        f"> **Model**: {summary['model_kind']}. No pass/fail criteria.",
        "",
        f"- Description: {sc['description']}",
        f"- Duration / step: `{sc['duration_s']:g} s` / `dt = {sc['dt_s']:g} s` ({sc['sample_count']} samples)",
        (
            f"- Gait: stride `{sc['gait']['stride_mm']:g} mm`, "
            f"step height `{sc['gait']['step_height_mm']:g} mm`, "
            f"duty `{sc['gait']['duty']:g}`, turn `{sc['gait']['turn']:g}`, "
            f"direction `{sc['gait']['direction']}`, period `{sc['gait']['cycle_period_s']:g} s`"
        ),
        (
            f"- Scenario sweep inputs: friction `mu={sc['surface']['friction_coefficient']:g}` "
            f"({sc['surface']['status']}), servo lag `{sc['servo']['lag_time_constant_s']:g} s` "
            f"({sc['servo']['status']}), supply `{sc['supply']['voltage_v']:g} V` "
            f"({sc['supply']['status']}), IMU gyro `{sc['imu']['gyro_noise_rad_s']:g} rad/s` / "
            f"accel `{sc['imu']['accel_noise_m_s2']:g} m/s^2` ({sc['imu']['status']})"
        ),
        "",
        "## Key metrics",
        "",
        "| Metric | Value |",
        "|---|---|",
        f"| Max commanded servo step | {m['max_commanded_servo_step_deg']:.4f} deg ({m['max_commanded_servo_step_servo'] or 'none'}) |",
        f"| Max actual servo step | {m['max_actual_servo_step_deg']:.4f} deg ({m['max_actual_servo_step_servo'] or 'none'}) |",
        f"| Max commanded servo rate | {m['max_commanded_servo_rate_deg_s']:.3f} deg/s |",
        f"| Max actual servo rate | {m['max_actual_servo_rate_deg_s']:.3f} deg/s |",
        f"| Max lag error | {m['max_lag_error_deg']:.4f} deg ({m['max_lag_error_servo'] or 'none'}) |",
        f"| RMS lag error | {m['rms_lag_error_deg']:.4f} deg |",
        f"| Max foot tracking error | {m['max_foot_tracking_error_mm']:.4f} mm |",
        f"| Estimated slip distance (total, 4 legs) | {m['estimated_slip_distance_total_mm']:.4f} mm |",
        f"| Estimated slip distance (mean per leg) | {m['estimated_slip_distance_per_leg_mean_mm']:.4f} mm |",
        f"| Max required friction ratio | {m['max_required_friction']:.4f} |",
        f"| Slip step count | {m['slip_step_count']} |",
        f"| Voltage scale (vs {NOMINAL_VOLTAGE_V:g} V) | {eff['voltage_scale']:.3f}x |",
        f"| Effective lag time constant | {eff['effective_lag_time_constant_s']:.4f} s |",
        f"| Effective servo velocity limit | {_fmt_opt(eff['effective_velocity_limit_deg_s'], '.2f', ' deg/s')} |",
        f"| Peak velocity utilization | {_fmt_pct(m['peak_velocity_utilization'])} |",
        f"| Rate-limited steps | {'not modelled' if m['rate_limited_step_count'] is None else m['rate_limited_step_count']} |",
        f"| Effective servo effort limit | {_fmt_opt(eff['effective_effort_limit_nm'], '.4f', ' N m')} |",
        f"| Peak quasi-static stance torque | {_fmt_opt(m['peak_static_torque_nm'], '.4f', ' N m')} |",
        f"| Peak effort utilization | {_fmt_pct(m['peak_effort_utilization'])} |",
        "",
        "## Per-leg summary",
        "",
        "| Leg | Stride (mm) | Foot X range (mm) | Foot Z range (mm) | Max foot err (mm) | Est. slip (mm) |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for leg_name in LEG_NAMES:
        leg = summary["per_leg"][leg_name]
        xr = leg["commanded_x_range_mm"]
        zr = leg["commanded_z_range_mm"]
        lines.append(
            f"| {leg_name} | {leg['stride_mm']:.2f} | [{xr[0]:.2f}, {xr[1]:.2f}] | "
            f"[{zr[0]:.2f}, {zr[1]:.2f}] | {leg['max_foot_tracking_error_mm']:.4f} | "
            f"{leg['estimated_slip_mm']:.4f} |"
        )

    lines.extend([
        "",
        "## Unmeasured parameters and not-modelled notes",
        "",
    ])
    for note in summary["not_modelled_notes"]:
        lines.append(f"- {note}")
    lines.append("")
    return "\n".join(lines)


def format_comparison_markdown(summaries):
    """Render the combined cross-scenario comparison table as deterministic Markdown."""
    lines = [
        "# Dynamics scenario comparison",
        "",
        f"> **Model**: {MODEL_KIND}.",
        f"> {DISCLAIMER}",
        "",
        "| Scenario | Max cmd step (deg) | Max act step (deg) | Max lag err (deg) | RMS lag err (deg) | Est. slip total (mm) | Max req. mu | Voltage scale | Peak effort util. | Notes |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    baseline_mu = next(
        (
            s["scenario"]["surface"]["friction_coefficient"]
            for s in summaries
            if s["scenario"]["name"] == "gait_straight"
        ),
        None,
    )
    for summary in summaries:
        sc = summary["scenario"]
        eff = summary["effects"]
        m = summary["metrics"]
        lines.append(
            f"| `{sc['name']}` | "
            f"{m['max_commanded_servo_step_deg']:.3f} | "
            f"{m['max_actual_servo_step_deg']:.3f} | "
            f"{m['max_lag_error_deg']:.3f} | "
            f"{m['rms_lag_error_deg']:.3f} | "
            f"{m['estimated_slip_distance_total_mm']:.2f} | "
            f"{m['max_required_friction']:.3f} | "
            f"{eff['voltage_scale']:.2f}x | "
            f"{_fmt_pct(m['peak_effort_utilization'])} | "
            f"{_scenario_note_tag(summary, baseline_mu=baseline_mu)} |"
        )

    if summaries:
        lines.extend([
            "",
            "## Unmeasured parameters (kept null, not modelled)",
            "",
        ])
        unmeasured = summaries[0]["unmeasured_parameters"]
        if unmeasured:
            for name in sorted(unmeasured):
                rec = unmeasured[name]
                lines.append(f"- `{name}` (`value: null`, status `{rec['status']}`): not modelled from hardware.")
        else:
            lines.append("- None.")
        lines.append(
            f"- Rigid-body rotational dynamics (`link_inertia`), contact restitution/stiffness, "
            f"and closed-loop IMU feedback are not modelled ({MODEL_KIND})."
        )
    lines.append("")
    return "\n".join(lines)


def build_comparison_report(summaries):
    """Build the structured JSON comparison payload."""
    unmeasured_names = sorted(summaries[0]["unmeasured_parameters"]) if summaries else []
    return {
        "schema_version": SCHEMA_VERSION,
        "model_kind": MODEL_KIND,
        "disclaimer": DISCLAIMER,
        "pass_criteria": None,
        "scenario_count": len(summaries),
        "unmeasured_parameter_names": unmeasured_names,
        "scenarios": summaries,
    }


def write_outputs(output_dir, summaries):
    """Write per-scenario summaries and combined comparison table/JSON into output_dir."""
    out_path = Path(output_dir)
    out_path.mkdir(parents=True, exist_ok=True)
    written = []

    for summary in summaries:
        name = summary["scenario"]["name"]
        json_path = out_path / f"{name}.summary.json"
        md_path = out_path / f"{name}.summary.md"
        json_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8", newline="\n")
        md_path.write_text(format_scenario_markdown(summary), encoding="utf-8", newline="\n")
        written.extend((json_path, md_path))

    comparison_md = out_path / "comparison.md"
    comparison_json = out_path / "comparison.json"
    comparison_md.write_text(format_comparison_markdown(summaries), encoding="utf-8", newline="\n")
    comparison_json.write_text(
        json.dumps(build_comparison_report(summaries), indent=2) + "\n",
        encoding="utf-8",
        newline="\n",
    )
    written.extend((comparison_md, comparison_json))
    return written


def run_all(
    params_path=DEFAULT_PARAMS,
    scenarios_path=DEFAULT_SCENARIOS,
    *,
    selected=None,
    software_dir=SOFTWARE_DIR,
):
    """Load inputs, run every selected scenario, and return the list of summaries."""
    host = load_host_gait_model(software_dir)
    params = load_dynamics_params(params_path)
    scenarios = load_scenarios(scenarios_path, selected=selected)
    return [run_scenario(scenario, params, host) for scenario in scenarios]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--params",
        default=DEFAULT_PARAMS,
        type=Path,
        help="path to dynamics_params.json (default: simulation/dynamics_params.json)",
    )
    parser.add_argument(
        "--scenarios",
        default=DEFAULT_SCENARIOS,
        type=Path,
        help="path to scenarios directory or single scenario JSON (default: simulation/scenarios)",
    )
    parser.add_argument(
        "--scenario",
        action="append",
        dest="selected",
        help="run only the named scenario (may be repeated)",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="write per-scenario summaries (.summary.json/.summary.md) and comparison files to DIR",
    )
    parser.add_argument(
        "--format",
        choices=("markdown", "json"),
        default="markdown",
        help="stdout output format (default: markdown)",
    )
    args = parser.parse_args(argv)

    try:
        summaries = run_all(args.params, args.scenarios, selected=args.selected)
        if args.output_dir is not None:
            write_outputs(args.output_dir, summaries)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    if args.format == "json":
        print(json.dumps(build_comparison_report(summaries), indent=2))
    else:
        print(format_comparison_markdown(summaries))
        for summary in summaries:
            print("---")
            print("")
            print(format_scenario_markdown(summary))
    return 0


if __name__ == "__main__":
    sys.exit(main())
