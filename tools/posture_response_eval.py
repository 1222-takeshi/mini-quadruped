#!/usr/bin/env python3
"""Compare open-loop trot against a simple tilt feedback compensation (R6).

IMPORTANT: This is a comparison aid built on the deterministic kinematic-plus-effects
approximation in tools/dynamics_scenario_runner.py. It is NOT a physics engine, it
models no rigid-body dynamics, and it defines NO pass/fail criteria. Numbers are for
side-by-side comparison of two strategies on synthetic disturbances only. They say
nothing about the real robot; firmware changes wait for real posture data
(docs/POSTURE.md phases 1-2).

From the repository root, run:
    python3 tools/posture_response_eval.py
    python3 tools/posture_response_eval.py --format json
    python3 tools/posture_response_eval.py --case tilt_pitch --case lag_FR

Strategies:
    open_loop      current firmware behaviour: no use of tilt.
    compensated    body-tilt proportional foot-height adjustment: each leg's
                   hip_height target is offset by Kp * tilt estimate (Phase 3 of
                   docs/POSTURE.md), capped at +/-8 mm. The estimate is the model's
                   own tilt from the previous gait step (one-step delay, no sensor noise).

Reuse: phase indexing, foot/IK/FK/servo mapping, servo lag stepping and the phase-split
friction-slip accounting all come from tools/dynamics_scenario_runner.py
(``leg_step_slip``). See docs/POSTURE_RESPONSE_EVAL.md for the model and limits.
"""

import argparse
import dataclasses
import json
import math
from pathlib import Path
import sys

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import dynamics_scenario_runner as runner  # noqa: E402

SCHEMA_VERSION = 1
MODEL_KIND = "kinematic-plus-effects approximation (NOT a physics engine)"
DISCLAIMER = (
    "Comparison numbers only: synthetic disturbances through a deterministic "
    "kinematic-plus-effects approximation, NOT a physics engine. No pass/fail "
    "criteria are evaluated, and nothing here is evidence about the real robot."
)

STRATEGIES = ("open_loop", "compensated")
DEFAULT_SCENARIO = "gait_straight"

# Hip layout (mm), the stability_check.cpp defaults (hip x 45, y 36), full spans.
WHEELBASE_MM = 90.0
TRACK_MM = 72.0
# Compensation parameters. The cap is from docs/POSTURE.md Phase 3; Kp is a small
# documented choice, not tuned (loop gain 2.865 * Kp stays below 1 per gait step).
KP_MM_PER_DEG = 0.2
OFFSET_CAP_MM = 8.0
# Reporting conventions (not criteria).
SETTLE_BAND_DEG = 0.05      # per-cycle mean tilt magnitude change counted as "settled"
DIVERGE_ABS_DEG = 45.0      # tilt magnitude beyond which the model is meaningless
DIVERGE_GROWTH = 2.0        # last-cycle peak vs first-cycle peak ...
DIVERGE_GROWTH_MIN_DEG = 1.0  # ... and at least this much absolute growth

# Leg order matches the runner: FL, FR, RL, RR.
FRONT = (0, 1)
REAR = (2, 3)
LEFT = (0, 2)
RIGHT = (1, 3)

# Synthetic cases. Tilt in deg (pitch>0 nose down, roll>0 left side up, per
# software/posture.hpp). mu_scale multiplies the scenario friction per leg; lag_s is
# the per-leg servo lag time constant replacing the scenario value on that leg.
CASES = {
    "zero": {"description": "No disturbance (reference)."},
    "tilt_pitch": {
        "description": "Initial body pitch +5 deg (nose down).",
        "pitch_deg": 5.0,
    },
    "tilt_roll": {
        "description": "Initial body roll +5 deg (left side up).",
        "roll_deg": 5.0,
    },
    "slip_FL": {
        "description": "Front-left foot friction x0.25 (slippery patch).",
        "mu_scale": {0: 0.25},
    },
    "slip_RR": {
        "description": "Rear-right foot friction x0.25 (slippery patch).",
        "mu_scale": {3: 0.25},
    },
    "lag_FR": {
        "description": "Front-right servo pair lag 0.15 s (others unchanged).",
        "lag_s": {1: 0.15},
    },
    "combined": {
        "description": "Pitch +4 / roll -3 deg, FL friction x0.25, FR servo lag 0.15 s.",
        "pitch_deg": 4.0,
        "roll_deg": -3.0,
        "mu_scale": {0: 0.25},
        "lag_s": {1: 0.15},
    },
}


def _stance_group_mean(deltas, stances, group):
    values = [deltas[j] for j in group if stances[j]]
    return sum(values) / len(values) if values else None


def stance_tilt_deg(deltas_mm, stances):
    """Kinematic tilt (pitch, roll) [deg] from stance-foot height deviations.

    deltas_mm[j] is hip-to-foot z minus nominal hip height; the body is assumed to ride
    on its stance feet. A larger z at the front means a higher front (nose up, pitch < 0);
    a larger z on the left means left side up (roll > 0). A side with no stance leg
    contributes 0. With only a diagonal pair on the ground one deviation feeds both axes.
    """
    front = _stance_group_mean(deltas_mm, stances, FRONT)
    rear = _stance_group_mean(deltas_mm, stances, REAR)
    left = _stance_group_mean(deltas_mm, stances, LEFT)
    right = _stance_group_mean(deltas_mm, stances, RIGHT)
    pitch = 0.0
    roll = 0.0
    if front is not None and rear is not None:
        pitch = -math.degrees(math.atan((front - rear) / WHEELBASE_MM))
    if left is not None and right is not None:
        roll = math.degrees(math.atan((left - right) / TRACK_MM))
    return pitch, roll


def compensation_offsets_mm(pitch_est_deg, roll_est_deg, kp=KP_MM_PER_DEG, cap=OFFSET_CAP_MM):
    """Per-leg hip_height offsets [mm]: extend the low side, shorten the high side.

    Nose down (pitch > 0) extends the front legs and shortens the rear; left side up
    (roll > 0) shortens the left legs and extends the right. Each offset is clamped to
    +/-cap.
    """
    offsets = []
    for j in range(4):
        dz = 0.0
        dz += kp * pitch_est_deg if j in FRONT else -kp * pitch_est_deg
        dz += -kp * roll_est_deg if j in LEFT else kp * roll_est_deg
        offsets.append(max(-cap, min(cap, dz)))
    return offsets


def simulate(scenario, params, host, case, strategy, kp=KP_MM_PER_DEG, cap=OFFSET_CAP_MM):
    """Step one (case, strategy) pair; return per-step tilt series and slip totals."""
    if strategy not in STRATEGIES:
        raise ValueError(f"unknown strategy: {strategy}")
    gait = scenario["gait"]
    steps_per_cycle = gait["steps_per_cycle"]
    dt_s = gait["cycle_period_s"] / steps_per_cycle
    duration_s = float(scenario["duration_s"])
    num_steps = int(math.floor(duration_s / dt_s + 1e-9)) if duration_s >= dt_s else 0

    voltage_scale = float(scenario["supply"]["voltage_v"]) / runner.NOMINAL_VOLTAGE_V
    vel_val = params["servo_velocity_limit"]["value"]
    vel_deg_s = math.degrees(float(vel_val) * voltage_scale) if vel_val is not None else None
    base_lag_s = float(scenario["servo"]["lag_time_constant_s"])
    lag_s = [
        (float(case.get("lag_s", {}).get(j, base_lag_s)) / voltage_scale) for j in range(4)
    ]
    mu_base = float(scenario["surface"]["friction_coefficient"])
    mu = [mu_base * float(case.get("mu_scale", {}).get(j, 1.0)) for j in range(4)]

    tilt0 = (float(case.get("pitch_deg", 0.0)), float(case.get("roll_deg", 0.0)))
    estimate = tilt0
    offsets = [0.0] * 4

    prev_actual = None
    prev_feet = None
    prev_phases = None
    prev_vx = [0.0] * 4
    leg_slip = [0.0] * 4
    slip_steps = 0
    tilt_series = []
    unreachable_step = None

    for k in range(num_steps + 1):
        if strategy == "compensated":
            offsets = compensation_offsets_mm(estimate[0], estimate[1], kp, cap)
        base_phase = runner.cycle_phase(k, steps_per_cycle)
        cmd_servo = []
        stances = []
        phases = []
        leg_hosts = []
        unreachable = False
        for j in range(4):
            leg_host = dataclasses.replace(host, hip_height_mm=host.hip_height_mm + offsets[j])
            phase = runner._wrap_unit(base_phase + host.phase_offset[j])
            x_cmd, z_cmd, in_stance = runner.foot_position(phase, j, gait, leg_host)
            try:
                a1, a2 = runner.inverse_kinematics(x_cmd, z_cmd, leg_host)
            except ValueError:
                # Compensated foot target left the leg's reach: stop, flag as divergence.
                unreachable = True
                break
            hip_cmd, knee_cmd = runner.to_servo_angles(j, math.degrees(a1), math.degrees(a2), host)
            cmd_servo.extend((hip_cmd, knee_cmd))
            stances.append(in_stance)
            phases.append(phase)
            leg_hosts.append(leg_host)
        if unreachable:
            unreachable_step = k
            break

        if prev_actual is None:
            actual = list(cmd_servo)
        else:
            actual = []
            for j in range(4):
                actual.extend(
                    runner._step_leg_servos(
                        (prev_actual[2 * j], prev_actual[2 * j + 1]),
                        (cmd_servo[2 * j], cmd_servo[2 * j + 1]),
                        dt_s,
                        lag_s[j],
                        vel_deg_s,
                    )
                )

        feet = []
        for j in range(4):
            a1_deg, a2_deg = runner.from_servo_angles(j, actual[2 * j], actual[2 * j + 1], host)
            feet.append(runner.forward_kinematics(math.radians(a1_deg), math.radians(a2_deg), host))

        if prev_feet is not None:
            for j in range(4):
                slip_mm, slipped, _, prev_vx[j] = runner.leg_step_slip(
                    j,
                    prev_phases[j],
                    prev_feet[j],
                    (prev_actual[2 * j], prev_actual[2 * j + 1]),
                    feet[j],
                    (actual[2 * j], actual[2 * j + 1]),
                    prev_vx[j],
                    gait,
                    leg_hosts[j],
                    dt_s,
                    mu[j],
                    lag_s[j],
                    vel_deg_s,
                    scenario["name"],
                )
                leg_slip[j] += slip_mm
                if slipped:
                    slip_steps += 1

        deltas = [feet[j][1] - host.hip_height_mm for j in range(4)]
        geom_pitch, geom_roll = stance_tilt_deg(deltas, stances)
        tilt = (tilt0[0] + geom_pitch, tilt0[1] + geom_roll)
        tilt_series.append(tilt)
        estimate = tilt

        prev_actual, prev_feet, prev_phases = actual, feet, phases

    return {
        "steps_per_cycle": steps_per_cycle,
        "tilt_series": tilt_series,
        "leg_slip_mm": leg_slip,
        "slip_step_count": slip_steps,
        "unreachable_step": unreachable_step,
    }


def _magnitude(tilt):
    return math.hypot(tilt[0], tilt[1])


def summarize(sim):
    """Reduce a simulation to the reported comparison numbers."""
    n = sim["steps_per_cycle"]
    series = sim["tilt_series"]
    cycles = len(series) // n
    result = {
        "full_cycles": cycles,
        "slip_total_mm": sum(sim["leg_slip_mm"]),
        "slip_per_leg_mm": list(sim["leg_slip_mm"]),
        "slip_step_count": sim["slip_step_count"],
    }
    if sim["unreachable_step"] is not None:
        result.update(
            final_pitch_deg=None, final_roll_deg=None, final_tilt_deg=None,
            peak_tilt_deg=None, cycles_to_settle=None, diverged=True,
            note=f"foot target unreachable at step {sim['unreachable_step']}: run stopped",
        )
        return result
    if cycles < 2:
        result.update(
            final_pitch_deg=None, final_roll_deg=None, final_tilt_deg=None,
            peak_tilt_deg=None, cycles_to_settle=None, diverged=None,
            note="fewer than 2 full gait cycles: tilt statistics not reported",
        )
        return result

    chunks = [series[c * n:(c + 1) * n] for c in range(cycles)]
    mean_mag = [sum(_magnitude(t) for t in ch) / n for ch in chunks]
    peak_mag = [max(_magnitude(t) for t in ch) for ch in chunks]
    last = chunks[-1]
    final_pitch = sum(t[0] for t in last) / n
    final_roll = sum(t[1] for t in last) / n

    settle = None
    for c in range(1, cycles):
        if all(abs(mean_mag[i] - mean_mag[i - 1]) < SETTLE_BAND_DEG for i in range(c, cycles)):
            settle = c
            break

    finite = all(math.isfinite(v) for t in series for v in t)
    all_peak = max(peak_mag) if finite else float("inf")
    diverged = (
        (not finite)
        or all_peak > DIVERGE_ABS_DEG
        or (
            peak_mag[-1] > DIVERGE_GROWTH * peak_mag[0]
            and peak_mag[-1] - peak_mag[0] > DIVERGE_GROWTH_MIN_DEG
        )
    )
    result.update(
        final_pitch_deg=final_pitch,
        final_roll_deg=final_roll,
        final_tilt_deg=math.hypot(final_pitch, final_roll),
        peak_tilt_deg=all_peak if finite else None,
        cycles_to_settle=settle,
        diverged=bool(diverged),
    )
    return result


def load_scenario(name=DEFAULT_SCENARIO, scenarios_path=None):
    scenarios = runner.load_scenarios(
        scenarios_path if scenarios_path is not None else runner.DEFAULT_SCENARIOS,
        selected=[name],
    )
    return scenarios[0]


def run_eval(scenario_name=DEFAULT_SCENARIO, case_names=None, params_path=None,
             scenarios_path=None, software_dir=None):
    """Run every selected case under both strategies. Deterministic."""
    params = runner.load_dynamics_params(params_path if params_path else runner.DEFAULT_PARAMS)
    host = runner.load_host_gait_model(software_dir if software_dir else runner.SOFTWARE_DIR)
    scenario = load_scenario(scenario_name, scenarios_path)
    names = list(case_names) if case_names else list(CASES)
    unknown = [n for n in names if n not in CASES]
    if unknown:
        raise ValueError(f"unknown case(s): {', '.join(sorted(set(unknown)))}")

    rows = []
    for name in names:
        case = CASES[name]
        row = {"case": name, "description": case["description"]}
        for strategy in STRATEGIES:
            row[strategy] = summarize(simulate(scenario, params, host, case, strategy))
        rows.append(row)

    return {
        "schema_version": SCHEMA_VERSION,
        "model_kind": MODEL_KIND,
        "disclaimer": DISCLAIMER,
        "pass_criteria": None,
        "scenario": scenario["name"],
        "compensation": {
            "kp_mm_per_deg": KP_MM_PER_DEG,
            "offset_cap_mm": OFFSET_CAP_MM,
            "wheelbase_mm": WHEELBASE_MM,
            "track_mm": TRACK_MM,
        },
        "reporting_conventions": {
            "settle_band_deg": SETTLE_BAND_DEG,
            "diverge_abs_deg": DIVERGE_ABS_DEG,
            "diverge_growth": DIVERGE_GROWTH,
            "diverge_growth_min_deg": DIVERGE_GROWTH_MIN_DEG,
        },
        "cases": rows,
    }


def _fmt(value, spec, none="n/a"):
    return none if value is None else format(value, spec)


def format_markdown(report):
    lines = [
        "# Posture response evaluation (comparison numbers only)",
        "",
        f"> **Model**: {report['model_kind']}. No pass/fail criteria. "
        "Synthetic cases; no statement about the real robot.",
        "",
        f"- Scenario: `{report['scenario']}`",
        f"- Compensation: Kp = {report['compensation']['kp_mm_per_deg']:g} mm/deg, "
        f"cap +/-{report['compensation']['offset_cap_mm']:g} mm",
        "",
        "| Case | Strategy | Final pitch (deg) | Final roll (deg) | Final tilt (deg) | "
        "Slip total (mm) | Cycles to settle | Diverged |",
        "|---|---|---:|---:|---:|---:|---:|---|",
    ]
    for row in report["cases"]:
        for strategy in STRATEGIES:
            s = row[strategy]
            settle = "not settled" if s["cycles_to_settle"] is None else s["cycles_to_settle"]
            if s["final_tilt_deg"] is None:
                settle = "n/a"
            diverged = "n/a" if s["diverged"] is None else ("YES" if s["diverged"] else "no")
            lines.append(
                f"| {row['case']} | {strategy} | {_fmt(s['final_pitch_deg'], '+.3f')} | "
                f"{_fmt(s['final_roll_deg'], '+.3f')} | {_fmt(s['final_tilt_deg'], '.3f')} | "
                f"{s['slip_total_mm']:.3f} | {settle} | {diverged} |"
            )
    lines.extend(["", "Case descriptions:", ""])
    for row in report["cases"]:
        lines.append(f"- `{row['case']}`: {row['description']}")
    lines.extend(["", report["disclaimer"], ""])
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--scenario", default=DEFAULT_SCENARIO,
                        help=f"base scenario name (default: {DEFAULT_SCENARIO})")
    parser.add_argument("--case", action="append", dest="cases",
                        help="case name; repeat to select several (default: all)")
    parser.add_argument("--format", choices=("markdown", "json"), default="markdown")
    args = parser.parse_args(argv)
    try:
        report = run_eval(args.scenario, args.cases)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    if args.format == "json":
        print(json.dumps(report, indent=2))
    else:
        print(format_markdown(report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
