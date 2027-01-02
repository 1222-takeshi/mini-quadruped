#!/usr/bin/env python3
"""Run the host trot trajectories on the MJCF model in MuJoCo and record numbers.

From the repository root (needs the `mujoco` and `numpy` packages and g++):
    python3 tools/make_mjcf.py
    python3 tools/mujoco_feasibility.py
    python3 tools/mujoco_feasibility.py --timeseries PATH
    python3 tools/mujoco_feasibility.py --clamp-targets --timeseries PATH
    python3 tools/mujoco_feasibility.py --servo-limit-scale 2.0 --timeseries PATH
    python3 tools/mujoco_feasibility.py --kp-scale 5 --kv-scale 10 --timeseries PATH
    python3 tools/mujoco_feasibility.py --duty 0.60 --timeseries PATH
    python3 tools/mujoco_feasibility.py --stride-mm 30 --step-height-mm 8 --duty 0.70 --cycle-s 0.8 --timeseries PATH
    python3 tools/mujoco_feasibility.py --actuator-model lag --timeseries PATH

Writes simulation/mujoco_feasibility_result.json in default (pd) mode or
simulation/lag_model/lag.json in lag mode. When --timeseries PATH is
given, also writes one JSON object per completed finite simulation step (JSONL)
to PATH. When --clamp-targets is given, clamps each commanded joint target to
the model's joint range before sending it to the actuators and prints a clamp
summary line to stdout (without adding fields to the result JSON).
--servo-limit-scale changes the assumed actuator force limit for this run.
--kp-scale and --kv-scale multiply the loaded position-actuator gains for this run.
--duty, --stride-mm, --step-height-mm, and --cycle-s override the host gait's
stance fraction, stride, swing step height, and cycle duration for this run.
The runner records what happened without defining a pass/fail criterion or
claiming that the gait works.
"""

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
RESULT = ROOT / "simulation" / "mujoco_feasibility_result.json"
LAG_RESULT = ROOT / "simulation" / "lag_model" / "lag.json"
MJCF = ROOT / "simulation" / "mini_quadruped.xml"
DYNAMICS = ROOT / "simulation" / "dynamics_params.json"

CYCLE_S = 1.6          # CYCLE_MS in software/firmware/quadruped_nano
SETTLE_S = 0.5
CYCLES = 5
HIP_ZERO, KNEE_ZERO = 90.0, 65.0   # servo degrees at joint angle 0 (make_urdf.py)
LEGS = ["FL", "FR", "RL", "RR"]

# Lag assumptions. See docs/ACTUATOR_MODEL.md for sources and derivation.
LAG_REFERENCE_STEP_RAD = math.radians(60.0)
LAG_RATE_LIMIT_RAD_S = LAG_REFERENCE_STEP_RAD / 0.10
LAG_TIME_CONSTANT_S = LAG_REFERENCE_STEP_RAD / LAG_RATE_LIMIT_RAD_S
LAG_VELOCITY_GAIN = 0.1  # N m per rad/s of velocity error (chosen)

PROBE = r"""
#include <cstdio>
#include <cstdlib>
#include <string_view>
#include "gait.hpp"
int main(int argc, char** argv) {
    quadruped::GaitConfig cfg;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--neutral") {
            // Keep all foot targets at (0, hip_height) for the static geometry check.
            cfg.stride = 0.0;
            cfg.step_height = 0.0;
        } else if (arg == "--duty" && i + 1 < argc) {
            cfg.duty = std::strtod(argv[++i], nullptr);
        } else if (arg == "--stride-mm" && i + 1 < argc) {
            cfg.stride = std::strtod(argv[++i], nullptr);
        } else if (arg == "--step-height-mm" && i + 1 < argc) {
            cfg.step_height = std::strtod(argv[++i], nullptr);
        } else {
            return 2;
        }
    }
    const auto cycle = quadruped::generate_cycle(cfg);
    const auto feet = quadruped::generate_foot_positions(cfg);
    std::printf("%d %.17g %.17g %.17g %.17g %.17g\n", cfg.steps_per_cycle, cfg.hip_height,
                cfg.stride, cfg.duty, cfg.knee_offset[0], cfg.step_height);
    for (size_t i = 0; i < cycle.size(); ++i) {
        for (double v : cycle[i]) std::printf("%.17g ", v);
        for (const auto& f : feet[i]) std::printf("%.17g %.17g ", f.first, f.second);
        std::printf("\n");
    }
}
"""


def host_trajectory(duty=None, stride_mm=None, step_height_mm=None, *, neutral=False):
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "probe.cpp"
        exe = Path(tmp) / "probe"
        src.write_text(PROBE)
        sw = ROOT / "software"
        subprocess.run(["g++", "-std=c++17", f"-I{sw}", str(src), str(sw / "gait.cpp"),
                        str(sw / "leg_ik.cpp"), "-o", str(exe)], check=True)
        command = [str(exe)]
        if neutral:
            command.append("--neutral")
        else:
            if duty is not None:
                command.extend(["--duty", str(duty)])
            if stride_mm is not None:
                command.extend(["--stride-mm", str(stride_mm)])
            if step_height_mm is not None:
                command.extend(["--step-height-mm", str(step_height_mm)])
        lines = subprocess.run(command, check=True, capture_output=True,
                               text=True).stdout.splitlines()
    head = lines[0].split()
    params = {"steps_per_cycle": int(head[0]), "hip_height_mm": float(head[1]),
              "stride_mm": float(head[2]), "duty": float(head[3]),
              "knee_offset_deg": float(head[4])}
    if step_height_mm is not None:
        params["step_height_mm"] = float(head[5])
    rows = [[float(v) for v in line.split()] for line in lines[1:]]
    return params, rows


def positive_finite_float(value):
    scale = float(value)
    if not math.isfinite(scale) or scale <= 0.0:
        raise argparse.ArgumentTypeError("expected a finite number greater than zero")
    return scale


def nonnegative_finite_float(value):
    number = float(value)
    if not math.isfinite(number) or number < 0.0:
        raise argparse.ArgumentTypeError("expected a finite number greater than or equal to zero")
    return number


def duty_factor(value):
    duty = float(value)
    if not 0.0 < duty <= 1.0:
        raise argparse.ArgumentTypeError("expected a stance fraction in (0, 1]")
    return duty


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=(
            "Run the host trot trajectories on the MJCF model in MuJoCo and "
            "record summary numbers (and optional per-step JSONL time series)."
        )
    )
    parser.add_argument(
        "--timeseries",
        type=Path,
        default=None,
        metavar="PATH",
        help="Optional path to write per-step simulation records as JSONL.",
    )
    parser.add_argument(
        "--clamp-targets",
        action="store_true",
        default=False,
        help=(
            "Clamp each commanded joint target to the model's joint range "
            "before sending it to the actuators."
        ),
    )
    parser.add_argument(
        "--actuator-model",
        choices=("pd", "lag"),
        default="pd",
        help="Use position PD (default) or a rate-limited lag with velocity feedback.",
    )
    parser.add_argument(
        "--servo-limit-scale",
        type=positive_finite_float,
        default=1.0,
        metavar="F",
        help="Scale the assumed actuator force limit for this run (default: 1.0).",
    )
    parser.add_argument(
        "--kp-scale",
        type=positive_finite_float,
        default=1.0,
        metavar="F",
        help="Scale the assumed actuator position gain for this run (default: 1.0).",
    )
    parser.add_argument(
        "--kv-scale",
        type=positive_finite_float,
        default=1.0,
        metavar="F",
        help="Scale the assumed actuator velocity gain for this run (default: 1.0).",
    )
    parser.add_argument(
        "--duty",
        type=duty_factor,
        metavar="F",
        help="Override the host gait stance fraction (0 < F <= 1, host default: 0.5).",
    )
    parser.add_argument(
        "--stride-mm",
        type=nonnegative_finite_float,
        metavar="MM",
        help="Override the host gait stride in mm (MM >= 0, host default: 36.0).",
    )
    parser.add_argument(
        "--step-height-mm",
        type=nonnegative_finite_float,
        metavar="MM",
        help="Override the host gait swing step height in mm (MM >= 0, host default: 14.0).",
    )
    parser.add_argument(
        "--cycle-s",
        type=positive_finite_float,
        metavar="S",
        help="Override the gait cycle duration in seconds (S > 0, default: 1.6).",
    )
    args = parser.parse_args(argv)
    if args.actuator_model == "lag" and (args.kp_scale != 1.0 or args.kv_scale != 1.0):
        parser.error("--kp-scale and --kv-scale apply only to the pd actuator model")
    return args


def clamp_joint_targets(np_mod, target, limits):
    return np_mod.clip(target, limits[:, 0], limits[:, 1])


def quat_tilt_deg(mujoco_mod, np_mod, quat):
    rot = np_mod.zeros(9)
    mujoco_mod.mju_quat2Mat(rot, quat)
    body_z_axis_z = float(rot.reshape(3, 3)[2, 2])
    return float(math.degrees(math.acos(max(-1.0, min(1.0, body_z_axis_z)))))


def geom_label(model, geom_id):
    geom = model.geom(geom_id)
    if geom.name:
        return geom.name
    body = model.body(int(geom.bodyid[0]))
    return f"{body.name}/geom#{geom_id}"


def build_timeseries_record(step, time_s, base_height_m, tilt_deg, touching,
                            actuator_saturated, foot_clearance_m, foot_contact_force_n,
                            non_foot_floor_contact_geoms):
    return {
        "step": int(step),
        "time_s": float(time_s),
        "base_height_m": float(base_height_m),
        "tilt_deg": float(tilt_deg),
        "foot_contact": {leg: (k in touching) for k, leg in enumerate(LEGS)},
        "actuator_saturated": bool(actuator_saturated),
        "foot_clearance_m": dict(zip(LEGS, foot_clearance_m)),
        "foot_contact_force_n": dict(zip(LEGS, foot_contact_force_n)),
        "non_foot_floor_contact": bool(non_foot_floor_contact_geoms),
        "non_foot_floor_contact_geoms": non_foot_floor_contact_geoms,
    }


def _same_output_path(path_a, path_b):
    path_a = Path(path_a)
    path_b = Path(path_b)
    try:
        if path_a.samefile(path_b):
            return True
    except OSError:
        pass
    try:
        return path_a.resolve() == path_b.resolve()
    except (OSError, RuntimeError):
        return False


def main(argv=None):
    args = parse_args(argv)
    lag = args.actuator_model == "lag"
    result_path = LAG_RESULT if lag else RESULT
    if args.timeseries is not None and _same_output_path(args.timeseries, result_path):
        print(
            f"error: --timeseries path {args.timeseries} must not refer to the "
            f"same file as summary output {result_path}",
            file=sys.stderr,
        )
        return 2
    import numpy as np
    import mujoco

    cycle_s = CYCLE_S if args.cycle_s is None else args.cycle_s
    params, rows = host_trajectory(args.duty, args.stride_mm, args.step_height_mm)
    servo = np.array([r[:8] for r in rows])
    feet_mm = np.array([r[8:16] for r in rows]).reshape(len(rows), 4, 2)
    zeros = np.array([HIP_ZERO, KNEE_ZERO] * 4)
    targets = np.radians(servo - zeros)          # joint angle targets [rad]
    n = len(targets)

    result = {"mujoco_version": mujoco.__version__, "gait_params": params,
              "cycle_s": cycle_s, "cycles": CYCLES, "settle_s": SETTLE_S}
    if lag:
        result_path.parent.mkdir(parents=True, exist_ok=True)
        result.update(actuator_model="lag", lag_assumptions={
            "rate_limit_rad_s": LAG_RATE_LIMIT_RAD_S,
            "time_constant_s": LAG_TIME_CONSTANT_S,
            "velocity_gain_nm_per_rad_s": LAG_VELOCITY_GAIN,
        })
    saturation_tolerance = 1e-9
    try:
        model = mujoco.MjModel.from_xml_path(str(MJCF))
        if lag:
            # Convert the existing fixed-gain, affine-bias actuators to velocity
            # feedback. MuJoCo still enforces their loaded force limits.
            model.actuator_gainprm[:, 0] = LAG_VELOCITY_GAIN
            model.actuator_biasprm[:, :3] = [0.0, 0.0, -LAG_VELOCITY_GAIN]
        if args.kp_scale != 1.0 or args.kv_scale != 1.0:
            result["gain_scales"] = {"kp": args.kp_scale, "kv": args.kv_scale}
            # MJCF position actuators use fixed gain and affine bias:
            # force = gain[0] * ctrl + bias[1] * length + bias[2] * velocity.
            for gain, bias in zip(model.actuator_gainprm, model.actuator_biasprm):
                control_gain = float(gain[0]) * args.kp_scale
                position_bias = float(bias[1]) * args.kp_scale
                velocity_bias = float(bias[2]) * args.kv_scale
                if not all(map(math.isfinite, (control_gain, position_bias, velocity_bias))):
                    raise ValueError("scaled actuator gains must be finite")
                gain[0] = control_gain
                bias[1] = position_bias
                bias[2] = velocity_bias
        if args.servo_limit_scale != 1.0:
            dynamics = json.loads(DYNAMICS.read_text(encoding="utf-8"))
            effort_limit = dynamics["servo_effort_limit"]["value"] * args.servo_limit_scale
            if not math.isfinite(effort_limit) or effort_limit <= 0.0:
                raise ValueError("scaled actuator force limit must be finite and positive")
            model.actuator_forcerange[:] = [[-effort_limit, effort_limit]] * model.nu
            saturation_tolerance = min(saturation_tolerance, effort_limit * 0.5)
        data = mujoco.MjData(model)
    except Exception as exc:  # record, do not hide
        result.update(loads=False, error=repr(exc))
        result_path.write_text(json.dumps(result, indent=2) + "\n")
        print("model failed to load:", exc)
        return 1
    result.update(loads=True, timestep_s=model.opt.timestep, nbody=int(model.nbody),
                  nu=int(model.nu), total_mass_kg=float(model.body_mass.sum()))

    def ctrl_at(t):
        u = (t / cycle_s) % 1.0 * n
        i0 = int(u) % n
        f = u - int(u)
        return targets[i0] * (1 - f) + targets[(i0 + 1) % n] * f

    # Kinematic cross-check at row 0: MuJoCo foot tips vs C++ foot_position,
    # in each leg's hip frame (x forward, z downward).
    jadr = [model.joint(f"{l}_{j}").qposadr[0] for l in LEGS for j in ("hip", "knee")]

    def set_control(cmd):
        if lag:
            velocity_request = (cmd - data.qpos[jadr]) / LAG_TIME_CONSTANT_S
            data.ctrl[:] = np.clip(velocity_request, -LAG_RATE_LIMIT_RAD_S,
                                   LAG_RATE_LIMIT_RAD_S)
        else:
            data.ctrl[:] = cmd

    data.qpos[jadr] = targets[0]
    mujoco.mj_forward(model, data)
    errs = []
    for k, leg in enumerate(LEGS):
        hip = data.body(f"{leg}_upper").xpos
        tip = data.site(f"{leg}_tip").xpos
        errs.append(max(abs((tip[0] - hip[0]) * 1000 - feet_mm[0, k, 0]),
                        abs(-(tip[2] - hip[2]) * 1000 - feet_mm[0, k, 1])))
    result["fk_max_error_mm_row0"] = float(max(errs))
    limits = model.jnt_range[[model.joint(f"{l}_{j}").id for l in LEGS
                              for j in ("hip", "knee")]]
    result["targets_outside_joint_range"] = bool(
        ((targets < limits[:, 0] - 1e-9) | (targets > limits[:, 1] + 1e-9)).any())

    # Use the row-0 geom positions at the model's default base height.
    foot_geom = [model.geom(f"{leg}_foot").id for leg in LEGS]
    floor = model.geom("floor").id
    floor_z = data.geom_xpos[floor, 2]
    lowest_foot_bottom = min(data.geom_xpos[g, 2] - model.geom(g).size[0] for g in foot_geom)
    height_offset = float(floor_z - lowest_foot_bottom)
    result["initial_height_offset_m"] = height_offset

    mujoco.mj_resetData(model, data)
    data.qpos[jadr] = targets[0]
    data.qpos[2] += height_offset
    set_control(
        clamp_joint_targets(np, targets[0], limits)
        if args.clamp_targets else targets[0]
    )
    mujoco.mj_forward(model, data)

    steps = int(round((SETTLE_S + CYCLES * cycle_s) / model.opt.timestep))
    settle_steps = int(round(SETTLE_S / model.opt.timestep))
    foot_counts, non_foot_contact_points, sat = [], 0, 0
    clamped_steps = 0
    clamped_joint_commands = 0
    max_clamp_delta_rad = 0.0
    force_limit = model.actuator_forcerange[:, 1]   # per-actuator, from loaded model
    per_foot_steps = np.zeros(4)
    start = None
    max_err = 0.0
    nan_seen = False
    error = None
    done = 0
    ts_file = None
    ts_error = None
    if args.timeseries is not None:
        try:
            args.timeseries.parent.mkdir(parents=True, exist_ok=True)
            ts_file = args.timeseries.open("w", encoding="utf-8")
        except OSError as exc:
            ts_error = exc
    if ts_file is not None:
        contact_wrench = np.zeros(6)
        geom_labels = [geom_label(model, g) for g in range(model.ngeom)]
    try:
        for s in range(steps):
            t = s * model.opt.timestep
            raw_cmd = ctrl_at(max(0.0, t - SETTLE_S)) if s >= settle_steps \
                else targets[0]
            step_clamp_delta = 0.0
            step_clamped_joints = 0
            if args.clamp_targets:
                cmd = clamp_joint_targets(np, raw_cmd, limits)
                delta = np.abs(cmd - raw_cmd)
                step_clamp_delta = float(delta.max())
                if step_clamp_delta > 0.0:
                    step_clamped_joints = int((delta > 0.0).sum())
            else:
                cmd = raw_cmd
            set_control(cmd)
            mujoco.mj_step(model, data)
            done += 1
            if not np.isfinite(data.qpos).all():
                nan_seen = True
                break
            if args.clamp_targets and step_clamp_delta > 0.0:
                clamped_steps += 1
                clamped_joint_commands += step_clamped_joints
                max_clamp_delta_rad = max(max_clamp_delta_rad, step_clamp_delta)
            if s == settle_steps:
                start = data.qpos[:3].copy()
            touching = set()
            step_non_foot_contacts = 0
            if ts_file is not None:
                foot_forces = np.zeros((len(LEGS), 3))
                step_non_foot_geom_ids = set()
            for contact_id, c in enumerate(data.contact[:data.ncon]):
                pair = {c.geom1, c.geom2}
                if floor in pair:
                    other = (pair - {floor}).pop()
                    if other in foot_geom:
                        k = foot_geom.index(other)
                        touching.add(k)
                        if ts_file is not None:
                            mujoco.mj_contactForce(model, data, contact_id, contact_wrench)
                            # Rotate the linear force into world axes and orient it onto the foot.
                            force = contact_wrench[:3] @ c.frame.reshape(3, 3)
                            if c.geom1 == floor:
                                foot_forces[k] += force
                            else:
                                foot_forces[k] -= force
                    else:
                        step_non_foot_contacts += 1
                        if ts_file is not None:
                            step_non_foot_geom_ids.add(other)
            non_foot_contact_points += step_non_foot_contacts
            foot_counts.append(len(touching))
            for k in touching:
                per_foot_steps[k] += 1
            angle_cmd = cmd if lag else data.ctrl
            max_err = max(max_err, float(np.abs(angle_cmd - data.qpos[jadr]).max()))
            saturated = bool(
                (np.abs(data.actuator_force) >= force_limit - saturation_tolerance).any()
            )
            sat += int(saturated)
            if ts_file is not None:
                # Geom positions and contacts both come from the collision stage of mj_step.
                floor_z = data.geom_xpos[floor, 2]
                record = build_timeseries_record(
                    step=s,
                    time_s=data.time,
                    base_height_m=data.qpos[2],
                    tilt_deg=quat_tilt_deg(mujoco, np, data.qpos[3:7]),
                    touching=touching,
                    actuator_saturated=saturated,
                    foot_clearance_m=[float(data.geom_xpos[g, 2] - floor_z) for g in foot_geom],
                    foot_contact_force_n=[math.hypot(*force) for force in foot_forces],
                    non_foot_floor_contact_geoms=sorted(
                        geom_labels[g] for g in step_non_foot_geom_ids
                    ),
                )
                try:
                    ts_file.write(json.dumps(record) + "\n")
                except OSError as exc:
                    ts_error = exc
                    try:
                        ts_file.close()
                    except OSError:
                        pass
                    ts_file = None
    except Exception as exc:
        error = repr(exc)
    finally:
        if ts_file is not None:
            try:
                ts_file.close()
            except OSError as exc:
                if ts_error is None:
                    ts_error = exc
            ts_file = None

    res_steps = len(foot_counts)
    counts = np.array(foot_counts) if foot_counts else np.zeros(1)
    end = data.qpos[:3].copy()
    result.update(
        steps_requested=steps, steps_completed=done, step_error=error,
        nan_or_inf_state=nan_seen,
        foot_contact_count_mean=float(counts.mean()),
        foot_contact_count_min=int(counts.min()), foot_contact_count_max=int(counts.max()),
        foot_contact_fraction_per_leg=dict(zip(
            LEGS, [float(v / max(res_steps, 1)) for v in per_foot_steps])),
        non_foot_floor_contact_points_summed_over_steps=int(non_foot_contact_points),
        position_at_gait_start_m=None if start is None else [float(v) for v in start],
        position_at_end_m=[float(v) for v in end],
        displacement_xy_m=None if start is None else [float(end[0] - start[0]),
                                                      float(end[1] - start[1])],
        final_base_height_m=float(end[2]),
        final_tilt_deg=quat_tilt_deg(mujoco, np, data.qpos[3:7]),
        max_joint_tracking_error_rad=max_err,
        fraction_steps_with_saturated_actuator=sat / max(res_steps, 1),
    )
    result_path.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    if args.clamp_targets:
        print(
            f"clamp_targets: enabled, clamped_steps={clamped_steps}/{res_steps}, "
            f"clamped_joint_commands={clamped_joint_commands}, "
            f"max_clamp_delta_rad={max_clamp_delta_rad:.9g}"
        )
    if ts_error is not None:
        print(
            f"error: failed to write timeseries {args.timeseries}: {ts_error}",
            file=sys.stderr,
        )
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
