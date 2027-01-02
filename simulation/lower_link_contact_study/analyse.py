#!/usr/bin/env python3
"""Read-only characterisation of lower-link floor contact in MuJoCo runs.

This script modifies no geometry, model, or gait code. It produces two JSON
artefacts under simulation/lower_link_contact_study/:

  1. recorded_analysis.json
     Derived strictly from the committed summaries and per-step JSONL time
     series (simulation/integrator_study/implicitfast.{json,jsonl} and
     simulation/gait_candidate_study/candidate_stride30_step8_duty070_cycle08.{json,jsonl}),
     the unmodified MJCF geometry (simulation/mini_quadruped.xml), and the
     commanded host gait cycle (tools/mujoco_feasibility.host_trajectory).

  2. instrumented_replay.json
     Obtained by replaying the exact unmodified simulation/mini_quadruped.xml
     and tools/mujoco_feasibility.py setup (row-0 spawn offset, PD control,
     0.5 ms timestep, implicitfast) while recording quantities absent from the
     committed JSONL schema: per-geom contact point counts, penetration depth,
     non-foot and foot vertical/horizontal contact forces, local contact
     coordinates, actual hip/knee angles, base roll/pitch, and lower-link world
     pitch. Every replayed step is cross-checked against the committed JSONL.

Usage (from repository root, with MuJoCo, NumPy, and g++ available):
    python3 simulation/lower_link_contact_study/analyse.py
"""

from __future__ import annotations

from collections import Counter
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = Path(__file__).resolve().parent
TOOLS_DIR = ROOT / "tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from mujoco_feasibility import (  # noqa: E402
    CYCLE_S,
    CYCLES,
    HIP_ZERO,
    KNEE_ZERO,
    LEGS,
    MJCF,
    SETTLE_S,
    geom_label,
    host_trajectory,
    quat_tilt_deg,
)

PHASE_OFFSET = {"FL": 0.0, "FR": 0.5, "RL": 0.5, "RR": 0.0}
GEOM_TO_LEG = {
    "FL_lower/geom#4": "FL",
    "FR_lower/geom#7": "FR",
    "RL_lower/geom#10": "RL",
    "RR_lower/geom#13": "RR",
}
LEG_TO_GEOM = {leg: geom for geom, leg in GEOM_TO_LEG.items()}

FOOT_RADIUS_M = 0.003
LOWER_LINK_L2_M = 0.060
LOWER_BOX_HALF_X_M = 0.007
LOWER_BOX_HALF_Y_M = 0.006
CAD_PLATE_HALF_Y_M = 0.0025

RUNS = [
    {
        "name": "default",
        "label": "Current defaults (stride 36 mm, step 14 mm, duty 0.50, cycle 1.6 s)",
        "summary_path": ROOT / "simulation/integrator_study/implicitfast.json",
        "timeseries_path": ROOT / "simulation/integrator_study/implicitfast.jsonl",
        "overrides": {
            "duty": None,
            "stride_mm": None,
            "step_height_mm": None,
            "cycle_s": None,
        },
    },
    {
        "name": "candidate",
        "label": "External candidate (stride 30 mm, step 8 mm, duty 0.70, cycle 0.8 s)",
        "summary_path": ROOT
        / "simulation/gait_candidate_study/candidate_stride30_step8_duty070_cycle08.json",
        "timeseries_path": ROOT
        / "simulation/gait_candidate_study/candidate_stride30_step8_duty070_cycle08.jsonl",
        "overrides": {
            "duty": 0.70,
            "stride_mm": 30.0,
            "step_height_mm": 8.0,
            "cycle_s": 0.8,
        },
    },
]


def stats(values):
    if not values:
        return None
    arr = np.asarray(values, dtype=float)
    return {
        "n": int(arr.size),
        "mean": float(arr.mean()),
        "p50": float(np.percentile(arr, 50)),
        "p90": float(np.percentile(arr, 90)),
        "p95": float(np.percentile(arr, 95)),
        "p99": float(np.percentile(arr, 99)),
        "min": float(arr.min()),
        "max": float(arr.max()),
    }


def rot_to_rpy_deg(rot):
    # Intrinsic ZYX (yaw about +Z, pitch about +Y, roll about +X):
    # positive pitch pitches +X nose downward; negative pitch pitches nose upward.
    pitch = math.asin(max(-1.0, min(1.0, -float(rot[2, 0]))))
    roll = math.atan2(float(rot[2, 1]), float(rot[2, 2]))
    yaw = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def load_trajectory(overrides):
    params, rows = host_trajectory(
        overrides["duty"], overrides["stride_mm"], overrides["step_height_mm"]
    )
    servo = np.array([r[:8] for r in rows], dtype=float)
    zeros = np.array([HIP_ZERO, KNEE_ZERO] * 4, dtype=float)
    targets = np.radians(servo - zeros)
    cycle_s = CYCLE_S if overrides["cycle_s"] is None else overrides["cycle_s"]
    return params, targets, cycle_s


def ctrl_at(targets, cycle_s, t):
    n = len(targets)
    u = (t / cycle_s) % 1.0 * n
    i0 = int(u) % n
    frac = u - int(u)
    return targets[i0] * (1.0 - frac) + targets[(i0 + 1) % n] * frac


def analyse_recorded(run_spec):
    summary = json.loads(run_spec["summary_path"].read_text(encoding="utf-8"))
    params, targets, cycle_s = load_trajectory(run_spec["overrides"])
    dt = float(summary["timestep_s"])
    settle_s = float(summary["settle_s"])
    settle_steps = int(round(settle_s / dt))
    total_steps = int(summary["steps_completed"])
    gait_steps = total_steps - settle_steps
    duty = float(summary["gait_params"]["duty"])
    mg = float(summary["total_mass_kg"]) * 9.81

    # Commanded static kinematics across the 40-row cycle (leg 0 = FL; all legs share the cycle)
    a1_deg = np.degrees(targets[:, 0])
    a2_deg = np.degrees(targets[:, 1])
    theta_deg = a1_deg + a2_deg
    # Exact level-base static clearance of box corner above foot sphere bottom
    box_len = 0.0550425244
    theta_rad = np.radians(theta_deg)
    static_margin_mm = (
        (LOWER_LINK_L2_M - FOOT_RADIUS_M - box_len) * np.cos(theta_rad)
        + FOOT_RADIUS_M
        - LOWER_BOX_HALF_X_M * np.abs(np.sin(theta_rad))
    ) * 1000.0
    row_phases = np.arange(len(targets)) / len(targets)
    stance_rows = row_phases < duty
    swing_rows = ~stance_rows

    all_geoms = Counter()
    hold_geoms = Counter()
    gait_geoms = Counter()
    first_step_geom = {}
    hold_any = 0
    gait_any = 0
    first_hold_any = None
    first_gait_any = None
    sim_geoms_hold = Counter()
    sim_geoms_gait = Counter()

    foot_fmag_hold = []
    foot_fmag_hold_tail = []
    foot_fmag_gait = []
    leg_phase_counts = {leg: Counter() for leg in LEGS}
    foot_surf_clr_box_touch = {leg: {"hold": [], "stance": [], "swing": []} for leg in LEGS}
    cmd_theta_box_touch = {leg: {"stance": [], "swing": []} for leg in LEGS}

    with run_spec["timeseries_path"].open(encoding="utf-8") as fh:
        for line in fh:
            rec = json.loads(line)
            s = int(rec["step"])
            is_hold = s < settle_steps
            geoms = rec["non_foot_floor_contact_geoms"]
            fsum = float(sum(rec["foot_contact_force_n"].values()))

            if is_hold:
                foot_fmag_hold.append(fsum)
                if s >= settle_steps - 100:
                    foot_fmag_hold_tail.append(fsum)
                sim_geoms_hold[len(geoms)] += 1
                if geoms:
                    hold_any += 1
                    if first_hold_any is None:
                        first_hold_any = s
            else:
                foot_fmag_gait.append(fsum)
                sim_geoms_gait[len(geoms)] += 1
                if geoms:
                    gait_any += 1
                    if first_gait_any is None:
                        first_gait_any = s

            for g in geoms:
                all_geoms[g] += 1
                if is_hold:
                    hold_geoms[g] += 1
                else:
                    gait_geoms[g] += 1
                if g not in first_step_geom:
                    first_step_geom[g] = s

            cmd = targets[0] if is_hold else ctrl_at(targets, cycle_s, max(0.0, s * dt - settle_s))
            touching_legs = {GEOM_TO_LEG[g] for g in geoms if g in GEOM_TO_LEG}
            for k, leg in enumerate(LEGS):
                in_box = leg in touching_legs
                in_foot = bool(rec["foot_contact"][leg])
                surf_clr_mm = (float(rec["foot_clearance_m"][leg]) - FOOT_RADIUS_M) * 1000.0
                if is_hold:
                    leg_phase_counts[leg][("hold", in_box, in_foot)] += 1
                    if in_box:
                        foot_surf_clr_box_touch[leg]["hold"].append(surf_clr_mm)
                else:
                    u = (((s * dt - settle_s) / cycle_s) + PHASE_OFFSET[leg]) % 1.0
                    ph = "stance" if u < duty else "swing"
                    leg_phase_counts[leg][(ph, in_box, in_foot)] += 1
                    if in_box:
                        foot_surf_clr_box_touch[leg][ph].append(surf_clr_mm)
                        cmd_theta_box_touch[leg][ph].append(math.degrees(cmd[2 * k] + cmd[2 * k + 1]))

    summed_geom_steps = int(sum(all_geoms.values()))
    summary_nf_pts = int(summary["non_foot_floor_contact_points_summed_over_steps"])

    per_leg = {}
    for leg in LEGS:
        c = leg_phase_counts[leg]
        hold_box = c[("hold", True, True)] + c[("hold", True, False)]
        st_box_f = c[("stance", True, True)]
        st_box_nf = c[("stance", True, False)]
        st_box = st_box_f + st_box_nf
        st_tot = st_box + c[("stance", False, True)] + c[("stance", False, False)]
        sw_box_f = c[("swing", True, True)]
        sw_box_nf = c[("swing", True, False)]
        sw_box = sw_box_f + sw_box_nf
        sw_tot = sw_box + c[("swing", False, True)] + c[("swing", False, False)]
        per_leg[leg] = {
            "geom": LEG_TO_GEOM[leg],
            "first_contact_step": first_step_geom.get(LEG_TO_GEOM[leg]),
            "total_steps": int(all_geoms[LEG_TO_GEOM[leg]]),
            "total_fraction": float(all_geoms[LEG_TO_GEOM[leg]] / total_steps),
            "hold_steps": int(hold_box),
            "hold_fraction": float(hold_box / settle_steps),
            "hold_with_foot": int(c[("hold", True, True)]),
            "hold_without_foot": int(c[("hold", True, False)]),
            "gait_steps": int(st_box + sw_box),
            "gait_fraction": float((st_box + sw_box) / gait_steps),
            "stance_total_steps": int(st_tot),
            "stance_box_steps": int(st_box),
            "stance_box_fraction": float(st_box / st_tot),
            "stance_with_foot": int(st_box_f),
            "stance_without_foot": int(st_box_nf),
            "swing_total_steps": int(sw_tot),
            "swing_box_steps": int(sw_box),
            "swing_box_fraction": float(sw_box / sw_tot),
            "swing_with_foot": int(sw_box_f),
            "swing_without_foot": int(sw_box_nf),
            "foot_surface_clearance_mm_when_box_touches": {
                ph: stats(foot_surf_clr_box_touch[leg][ph]) for ph in ("hold", "stance", "swing")
            },
            "commanded_a1_plus_a2_deg_when_box_touches": {
                ph: stats(cmd_theta_box_touch[leg][ph]) for ph in ("stance", "swing")
            },
        }

    return {
        "name": run_spec["name"],
        "label": run_spec["label"],
        "summary_file": str(run_spec["summary_path"].relative_to(ROOT)),
        "timeseries_file": str(run_spec["timeseries_path"].relative_to(ROOT)),
        "gait_params": summary["gait_params"],
        "cycle_s": cycle_s,
        "cycles": int(summary["cycles"]),
        "settle_s": settle_s,
        "timestep_s": dt,
        "total_steps": total_steps,
        "hold_steps": settle_steps,
        "gait_steps": gait_steps,
        "weight_n": mg,
        "initial_height_offset_mm": float(summary["initial_height_offset_m"]) * 1000.0,
        "commanded_cycle_kinematics": {
            "hip_deg_range": [float(a1_deg.min()), float(a1_deg.max())],
            "knee_deg_range": [float(a2_deg.min()), float(a2_deg.max())],
            "a1_plus_a2_deg_range": [float(theta_deg.min()), float(theta_deg.max())],
            "stance_a1_plus_a2_deg_range": [
                float(theta_deg[stance_rows].min()),
                float(theta_deg[stance_rows].max()),
            ],
            "swing_a1_plus_a2_deg_range": [
                float(theta_deg[swing_rows].min()),
                float(theta_deg[swing_rows].max()),
            ],
            "row0_FL_RR_deg": {
                "hip": float(a1_deg[0]),
                "knee": float(a2_deg[0]),
                "a1_plus_a2": float(theta_deg[0]),
                "static_level_box_to_foot_margin_mm": float(static_margin_mm[0]),
            },
            "row0_FR_RL_deg": {
                "hip": float(math.degrees(targets[0, 2])),
                "knee": float(math.degrees(targets[0, 3])),
                "a1_plus_a2": float(math.degrees(targets[0, 2] + targets[0, 3])),
                "static_level_box_to_foot_margin_mm": float(
                    (
                        (LOWER_LINK_L2_M - FOOT_RADIUS_M - box_len)
                        * math.cos(targets[0, 2] + targets[0, 3])
                        + FOOT_RADIUS_M
                        - LOWER_BOX_HALF_X_M * abs(math.sin(targets[0, 2] + targets[0, 3]))
                    )
                    * 1000.0
                ),
            },
            "static_level_box_to_foot_margin_mm_range": [
                float(static_margin_mm.min()),
                float(static_margin_mm.max()),
            ],
            "stance_static_margin_mm_range": [
                float(static_margin_mm[stance_rows].min()),
                float(static_margin_mm[stance_rows].max()),
            ],
            "swing_static_margin_mm_range": [
                float(static_margin_mm[swing_rows].min()),
                float(static_margin_mm[swing_rows].max()),
            ],
        },
        "non_foot_overview": {
            "unique_geoms": sorted(all_geoms.keys()),
            "any_contact_steps_total": int(hold_any + gait_any),
            "any_contact_fraction_total": float((hold_any + gait_any) / total_steps),
            "any_contact_steps_hold": int(hold_any),
            "any_contact_fraction_hold": float(hold_any / settle_steps),
            "first_contact_step_hold": first_hold_any,
            "any_contact_steps_gait": int(gait_any),
            "any_contact_fraction_gait": float(gait_any / gait_steps),
            "first_contact_step_gait": first_gait_any,
            "summed_geom_steps": summed_geom_steps,
            "summary_contact_points_summed": summary_nf_pts,
            "mean_contact_points_per_touching_geom_step": float(
                summary_nf_pts / summed_geom_steps
            ),
            "simultaneous_geoms_per_step_hold": {
                str(k): int(v) for k, v in sorted(sim_geoms_hold.items())
            },
            "simultaneous_geoms_per_step_gait": {
                str(k): int(v) for k, v in sorted(sim_geoms_gait.items())
            },
        },
        "recorded_foot_force_magnitude_sum_n": {
            "note": (
                "Sum of per-foot Euclidean force magnitudes (includes tangential "
                "components); upper bound on vertical foot support."
            ),
            "hold_mean_n": float(np.mean(foot_fmag_hold)),
            "hold_mean_pct_weight": float(np.mean(foot_fmag_hold) / mg * 100.0),
            "hold_tail_900_999_mean_n": float(np.mean(foot_fmag_hold_tail)),
            "hold_tail_900_999_pct_weight": float(np.mean(foot_fmag_hold_tail) / mg * 100.0),
            "gait_mean_n": float(np.mean(foot_fmag_gait)),
            "gait_mean_pct_weight": float(np.mean(foot_fmag_gait) / mg * 100.0),
        },
        "per_leg": per_leg,
    }


def run_instrumented_replay(run_spec):
    import mujoco

    rec_summary = json.loads(run_spec["summary_path"].read_text(encoding="utf-8"))
    params, targets, cycle_s = load_trajectory(run_spec["overrides"])
    duty = float(params["duty"])

    model = mujoco.MjModel.from_xml_path(str(MJCF))
    data = mujoco.MjData(model)
    mg = float(model.body_mass.sum()) * 9.81
    dt = float(model.opt.timestep)

    jadr = [model.joint(f"{leg}_{j}").qposadr[0] for leg in LEGS for j in ("hip", "knee")]
    foot_geom = [model.geom(f"{leg}_foot").id for leg in LEGS]
    lower_body = [model.body(f"{leg}_lower").id for leg in LEGS]
    upper_body = [model.body(f"{leg}_upper").id for leg in LEGS]
    lower_box_geom = {}
    for gid in range(model.ngeom):
        lbl = geom_label(model, gid)
        for k, leg in enumerate(LEGS):
            if lbl.startswith(f"{leg}_lower/"):
                lower_box_geom[k] = gid
    box_to_leg = {gid: k for k, gid in lower_box_geom.items()}
    floor = model.geom("floor").id

    # Reproduce exact runner spawn
    data.qpos[jadr] = targets[0]
    mujoco.mj_forward(model, data)
    floor_z = data.geom_xpos[floor, 2]
    lowest_foot_bottom = min(
        data.geom_xpos[g, 2] - model.geom(g).size[0] for g in foot_geom
    )
    height_offset = float(floor_z - lowest_foot_bottom)

    mujoco.mj_resetData(model, data)
    data.qpos[jadr] = targets[0]
    data.qpos[2] += height_offset
    data.ctrl[:] = targets[0]
    mujoco.mj_forward(model, data)

    steps = int(round((SETTLE_S + CYCLES * cycle_s) / dt))
    settle_steps = int(round(SETTLE_S / dt))
    wrench = np.zeros(6)

    # Verification accumulators
    max_h_diff = 0.0
    max_tilt_diff = 0.0
    max_f_diff = 0.0
    geom_mismatch = 0
    total_nf_pts = 0

    # Vertical and horizontal forces
    fz_feet_hold, fz_box_hold = [], []
    fz_feet_gait, fz_box_gait = [], []
    fx_feet_gait, fx_box_gait = [], []
    fx_pos_feet = fx_neg_feet = 0.0
    fx_pos_box = fx_neg_box = 0.0

    # Base attitude
    base_pitch_hold, base_roll_hold = [], []
    base_pitch_gait, base_roll_gait = [], []

    # Per-leg collectors
    pts_per_step = {leg: {"hold": Counter(), "gait": Counter()} for leg in LEGS}
    pen_box = {leg: {"hold": [], "gait": [], "stance": [], "swing": []} for leg in LEGS}
    pen_foot = {leg: {"hold": [], "gait": [], "stance": [], "swing": []} for leg in LEGS}
    fz_leg_box = {leg: {"hold": [], "gait": [], "stance": [], "swing": []} for leg in LEGS}
    fz_leg_foot = {leg: {"hold": [], "gait": [], "stance": [], "swing": []} for leg in LEGS}
    fx_leg_box = {leg: {"stance": [], "swing": []} for leg in LEGS}
    fx_leg_foot = {leg: {"stance": [], "swing": []} for leg in LEGS}
    local_pts = {leg: [] for leg in LEGS}
    causes = {leg: {"hold": Counter(), "stance": Counter(), "swing": Counter()} for leg in LEGS}
    kin = {
        leg: {
            ph: {
                "hip": [],
                "knee": [],
                "a12": [],
                "a12_err": [],
                "link_pitch": [],
                "link_roll": [],
                "base_pitch": [],
                "base_roll": [],
                "box_minus_foot_mm": [],
            }
            for ph in ("hold", "stance", "swing", "all_contact")
        }
        for leg in LEGS
    }
    min_part_z_mm = {
        leg: {"knee": 1e9, "midlink_z30": 1e9, "rear_z50": 1e9} for leg in LEGS
    }
    cad_5mm_touch = {leg: 0 for leg in LEGS}
    total_leg_touch = {leg: 0 for leg in LEGS}
    rear_swing_box_only = {
        leg: {"hip_z_mm": [], "base_z_mm": [], "foot_z_mm": [], "box_z_mm": [], "fz_box": [], "other_feet": []}
        for leg in ("RL", "RR")
    }
    hold_snapshots = {}

    # Clearance bounds across all recorded poses
    max_lb_above_foot = 1.0
    max_lb_above_foot_no_roll = 1.0
    max_lb_5mm_above_foot = 1.0
    max_lb_above_floor = 1.0
    max_link_pitch_deg = 0.0
    max_actual_a12_deg = 0.0

    with run_spec["timeseries_path"].open(encoding="utf-8") as fh:
        for s in range(steps):
            rec = json.loads(fh.readline())
            t = s * dt
            cmd = ctrl_at(targets, cycle_s, max(0.0, t - SETTLE_S)) if s >= settle_steps else targets[0]
            data.ctrl[:] = cmd

            q_pre = data.qpos[jadr].copy()
            quat_pre = data.qpos[3:7].copy()

            mujoco.mj_step(model, data)

            max_h_diff = max(max_h_diff, abs(float(data.qpos[2]) - float(rec["base_height_m"])))
            max_tilt_diff = max(
                max_tilt_diff,
                abs(quat_tilt_deg(mujoco, np, data.qpos[3:7]) - float(rec["tilt_deg"])),
            )

            rot_base = np.zeros(9)
            mujoco.mju_quat2Mat(rot_base, quat_pre)
            b_roll, b_pitch, _ = rot_to_rpy_deg(rot_base.reshape(3, 3))

            is_hold = s < settle_steps
            if is_hold:
                base_pitch_hold.append(b_pitch)
                base_roll_hold.append(b_roll)
            else:
                base_pitch_gait.append(b_pitch)
                base_roll_gait.append(b_roll)

            foot_fz = np.zeros(4)
            foot_fx = np.zeros(4)
            foot_fvec = np.zeros((4, 3))
            box_fz = np.zeros(4)
            box_fx = np.zeros(4)
            box_pts = np.zeros(4, dtype=int)
            box_pen = np.full(4, np.nan)
            foot_pen = np.full(4, np.nan)
            foot_touch = [False] * 4
            step_nf_labels = set()

            for cid in range(data.ncon):
                c = data.contact[cid]
                pair = {c.geom1, c.geom2}
                if floor not in pair:
                    continue
                other = (pair - {floor}).pop()
                mujoco.mj_contactForce(model, data, cid, wrench)
                f_world = wrench[:3] @ c.frame.reshape(3, 3)
                f_on_other = f_world if c.geom1 == floor else -f_world
                pen_mm = -float(c.dist) * 1000.0

                if other in foot_geom:
                    k = foot_geom.index(other)
                    foot_touch[k] = True
                    foot_fvec[k] += f_on_other
                    foot_fz[k] += f_on_other[2]
                    foot_fx[k] += f_on_other[0]
                    foot_pen[k] = pen_mm if math.isnan(foot_pen[k]) else max(foot_pen[k], pen_mm)
                else:
                    total_nf_pts += 1
                    step_nf_labels.add(geom_label(model, other))
                    if other in box_to_leg:
                        k = box_to_leg[other]
                        box_fz[k] += f_on_other[2]
                        box_fx[k] += f_on_other[0]
                        box_pts[k] += 1
                        box_pen[k] = pen_mm if math.isnan(box_pen[k]) else max(box_pen[k], pen_mm)
                        bid = lower_body[k]
                        p_local = data.xmat[bid].reshape(3, 3).T @ (c.pos - data.xpos[bid])
                        local_pts[LEGS[k]].append(p_local * 1000.0)

            if sorted(step_nf_labels) != rec["non_foot_floor_contact_geoms"]:
                geom_mismatch += 1
            for k, leg in enumerate(LEGS):
                max_f_diff = max(
                    max_f_diff,
                    abs(math.hypot(*foot_fvec[k]) - float(rec["foot_contact_force_n"][leg])),
                )

            if is_hold:
                fz_feet_hold.append(float(foot_fz.sum()))
                fz_box_hold.append(float(box_fz.sum()))
            else:
                fz_feet_gait.append(float(foot_fz.sum()))
                fz_box_gait.append(float(box_fz.sum()))
                fx_f = float(foot_fx.sum())
                fx_b = float(box_fx.sum())
                fx_feet_gait.append(fx_f)
                fx_box_gait.append(fx_b)
                if fx_f > 0:
                    fx_pos_feet += fx_f
                else:
                    fx_neg_feet += fx_f
                if fx_b > 0:
                    fx_pos_box += fx_b
                else:
                    fx_neg_box += fx_b

            for k, leg in enumerate(LEGS):
                bg = lower_box_geom[k]
                fg = foot_geom[k]
                bid = lower_body[k]
                rot = data.geom_xmat[bg].reshape(3, 3)
                sz = model.geom(bg).size

                link_down = -rot[:, 2]
                lp_deg = math.degrees(math.atan2(float(link_down[0]), float(-link_down[2])))
                lr_deg = math.degrees(math.asin(max(-1.0, min(1.0, float(rot[2, 1])))))
                hip_deg = math.degrees(float(q_pre[2 * k]))
                knee_deg = math.degrees(float(q_pre[2 * k + 1]))
                a12_deg = hip_deg + knee_deg
                a12_err_deg = a12_deg - math.degrees(float(cmd[2 * k] + cmd[2 * k + 1]))

                max_link_pitch_deg = max(max_link_pitch_deg, lp_deg)
                max_actual_a12_deg = max(max_actual_a12_deg, a12_deg)

                box_z_min = float(data.geom_xpos[bg, 2] - np.abs(rot[2, :]) @ sz)
                foot_z_min = float(data.geom_xpos[fg, 2] - model.geom(fg).size[0])
                pure_pitch_margin = (
                    (0.057 - 2.0 * float(sz[2])) * float(rot[2, 2])
                    + FOOT_RADIUS_M
                    - float(sz[0]) * abs(float(rot[2, 0]))
                )
                diff_m = box_z_min - foot_z_min

                # Clearance bounds
                rz = float(rot[2, 2])
                rx = abs(float(rot[2, 0]))
                ry = abs(float(rot[2, 1]))
                max_lb_above_foot = min(
                    max_lb_above_foot,
                    0.057 + (FOOT_RADIUS_M - LOWER_BOX_HALF_X_M * rx - LOWER_BOX_HALF_Y_M * ry) / rz,
                )
                max_lb_above_foot_no_roll = min(
                    max_lb_above_foot_no_roll,
                    0.057 + (FOOT_RADIUS_M - LOWER_BOX_HALF_X_M * rx) / rz,
                )
                max_lb_5mm_above_foot = min(
                    max_lb_5mm_above_foot,
                    0.057 + (FOOT_RADIUS_M - LOWER_BOX_HALF_X_M * rx - CAD_PLATE_HALF_Y_M * ry) / rz,
                )
                max_lb_above_floor = min(
                    max_lb_above_floor,
                    (float(data.xpos[bid, 2]) - LOWER_BOX_HALF_X_M * rx - LOWER_BOX_HALF_Y_M * ry) / rz,
                )

                # Upper/mid part heights
                knee_z_mm = float(data.xpos[bid, 2]) * 1000.0
                mid_z_mm = (
                    float(data.xpos[bid, 2])
                    - 0.030 * rz
                    - float(sz[0]) * rx
                    - float(sz[1]) * ry
                ) * 1000.0
                z50_mm = (
                    float(data.xpos[bid, 2])
                    - 0.050 * rz
                    - float(sz[0]) * rx
                    - float(sz[1]) * ry
                ) * 1000.0
                min_part_z_mm[leg]["knee"] = min(min_part_z_mm[leg]["knee"], knee_z_mm)
                min_part_z_mm[leg]["midlink_z30"] = min(min_part_z_mm[leg]["midlink_z30"], mid_z_mm)
                min_part_z_mm[leg]["rear_z50"] = min(min_part_z_mm[leg]["rear_z50"], z50_mm)

                cad_5mm_z = (
                    float(data.xpos[bid, 2])
                    - 2.0 * float(sz[2]) * rz
                    - LOWER_BOX_HALF_X_M * rx
                    - CAD_PLATE_HALF_Y_M * ry
                )

                if is_hold:
                    ph_key = "hold"
                else:
                    u = (((s * dt - SETTLE_S) / cycle_s) + PHASE_OFFSET[leg]) % 1.0
                    ph_key = "stance" if u < duty else "swing"
                    fx_leg_box[leg][ph_key].append(float(box_fx[k]))
                    fx_leg_foot[leg][ph_key].append(float(foot_fx[k]))

                fz_leg_foot[leg][ph_key].append(float(foot_fz[k]))
                if not is_hold:
                    fz_leg_foot[leg]["gait"].append(float(foot_fz[k]))
                if not math.isnan(foot_pen[k]):
                    pen_foot[leg][ph_key].append(float(foot_pen[k]))
                    if not is_hold:
                        pen_foot[leg]["gait"].append(float(foot_pen[k]))

                if box_pts[k] > 0:
                    total_leg_touch[leg] += 1
                    if cad_5mm_z <= 0.0:
                        cad_5mm_touch[leg] += 1
                    pts_per_step[leg]["hold" if is_hold else "gait"][int(box_pts[k])] += 1
                    pen_box[leg][ph_key].append(float(box_pen[k]))
                    if not is_hold:
                        pen_box[leg]["gait"].append(float(box_pen[k]))
                    fz_leg_box[leg][ph_key].append(float(box_fz[k]))
                    if not is_hold:
                        fz_leg_box[leg]["gait"].append(float(box_fz[k]))

                    if pure_pitch_margin <= 0.0:
                        cause = "pitch_over_40deg"
                    elif diff_m <= 0.0:
                        cause = "roll_plus_pitch"
                    else:
                        cause = "foot_penetration_only"
                    causes[leg][ph_key][cause] += 1

                    for target_key in (ph_key, "all_contact"):
                        bucket = kin[leg][target_key]
                        bucket["hip"].append(hip_deg)
                        bucket["knee"].append(knee_deg)
                        bucket["a12"].append(a12_deg)
                        bucket["a12_err"].append(a12_err_deg)
                        bucket["link_pitch"].append(lp_deg)
                        bucket["link_roll"].append(lr_deg)
                        bucket["base_pitch"].append(b_pitch)
                        bucket["base_roll"].append(b_roll)
                        bucket["box_minus_foot_mm"].append(diff_m * 1000.0)

                    if leg in ("RL", "RR") and ph_key == "swing" and not foot_touch[k]:
                        rb = rear_swing_box_only[leg]
                        rb["hip_z_mm"].append(float(data.xpos[upper_body[k], 2]) * 1000.0)
                        rb["base_z_mm"].append(float(data.qpos[2]) * 1000.0)
                        rb["foot_z_mm"].append(foot_z_min * 1000.0)
                        rb["box_z_mm"].append(box_z_min * 1000.0)
                        rb["fz_box"].append(float(box_fz[k]))
                        rb["other_feet"].append(int(sum(foot_touch)))
                else:
                    fz_leg_box[leg][ph_key].append(0.0)
                    if not is_hold:
                        fz_leg_box[leg]["gait"].append(0.0)

            if s in (0, 20, 21, 25, 26, 50, 100, 999):
                bg, fg = lower_box_geom[0], foot_geom[0]
                rot = data.geom_xmat[bg].reshape(3, 3)
                sz = model.geom(bg).size
                fl_box_z = float(data.geom_xpos[bg, 2] - np.abs(rot[2, :]) @ sz) * 1000.0
                fl_foot_z = float(data.geom_xpos[fg, 2] - model.geom(fg).size[0]) * 1000.0
                fl_a12 = math.degrees(float(q_pre[0] + q_pre[1]))
                fl_lp = math.degrees(math.atan2(float(-rot[0, 2]), float(rot[2, 2])))
                hold_snapshots[str(s)] = {
                    "FL_a1_plus_a2_deg": fl_a12,
                    "FL_link_world_pitch_deg": fl_lp,
                    "FL_foot_bottom_z_mm": fl_foot_z,
                    "FL_box_bottom_z_mm": fl_box_z,
                    "FL_box_minus_foot_mm": fl_box_z - fl_foot_z,
                    "FL_foot_fz_n": float(foot_fz[0]),
                    "FL_box_fz_n": float(box_fz[0]),
                }

    def summarize_fz(ff, fb):
        mf = float(np.mean(ff))
        mb = float(np.mean(fb))
        mtot = mf + mb
        shares = np.asarray(fb) / np.maximum(np.asarray(ff) + np.asarray(fb), 1e-12)
        return {
            "steps": len(ff),
            "fz_feet_mean_n": mf,
            "fz_feet_pct_weight": float(mf / mg * 100.0),
            "fz_lower_links_mean_n": mb,
            "fz_lower_links_pct_weight": float(mb / mg * 100.0),
            "fz_total_mean_n": mtot,
            "fz_total_pct_weight": float(mtot / mg * 100.0),
            "lower_link_share_of_total_fz_pct": float(mb / mtot * 100.0),
            "per_step_lower_link_fz_share_pct": {
                "mean": float(shares.mean() * 100.0),
                "p50": float(np.percentile(shares, 50) * 100.0),
                "p90": float(np.percentile(shares, 90) * 100.0),
                "p95": float(np.percentile(shares, 95) * 100.0),
                "max": float(shares.max() * 100.0),
                "steps_over_50pct": int((shares > 0.5).sum()),
            },
            "fz_lower_links_n_quantiles": stats(fb),
        }

    total_causes = Counter()
    per_leg_out = {}
    for leg in LEGS:
        lp = np.asarray(local_pts[leg], dtype=float)
        leg_causes_all = sum(causes[leg].values(), Counter())
        total_causes += leg_causes_all
        pts_all = pts_per_step[leg]["hold"] + pts_per_step[leg]["gait"]
        per_leg_out[leg] = {
            "geom": LEG_TO_GEOM[leg],
            "contact_points_per_touching_step": {
                "all": {str(k): int(v) for k, v in sorted(pts_all.items())},
                "hold": {str(k): int(v) for k, v in sorted(pts_per_step[leg]["hold"].items())},
                "gait": {str(k): int(v) for k, v in sorted(pts_per_step[leg]["gait"].items())},
            },
            "box_penetration_mm": {
                "all": stats(pen_box[leg]["hold"] + pen_box[leg]["gait"]),
                "hold": stats(pen_box[leg]["hold"]),
                "gait": stats(pen_box[leg]["gait"]),
                "stance": stats(pen_box[leg]["stance"]),
                "swing": stats(pen_box[leg]["swing"]),
            },
            "foot_penetration_mm": {
                "all": stats(pen_foot[leg]["hold"] + pen_foot[leg]["gait"]),
                "hold": stats(pen_foot[leg]["hold"]),
                "gait": stats(pen_foot[leg]["gait"]),
                "stance": stats(pen_foot[leg]["stance"]),
                "swing": stats(pen_foot[leg]["swing"]),
            },
            "local_contact_point_range_mm": {
                "x": [float(lp[:, 0].min()), float(lp[:, 0].max())],
                "y": [float(lp[:, 1].min()), float(lp[:, 1].max())],
                "z": [float(lp[:, 2].min()), float(lp[:, 2].max())],
            },
            "vertical_force_fz_n": {
                "hold_box_mean": float(np.mean(fz_leg_box[leg]["hold"])),
                "hold_foot_mean": float(np.mean(fz_leg_foot[leg]["hold"])),
                "gait_box_mean": float(np.mean(fz_leg_box[leg]["gait"])),
                "gait_foot_mean": float(np.mean(fz_leg_foot[leg]["gait"])),
                "stance_box_mean_all_stance_steps": float(np.mean(fz_leg_box[leg]["stance"])),
                "stance_box_mean_touching_steps": (
                    float(np.mean([v for v in fz_leg_box[leg]["stance"] if v > 0.0]))
                    if any(v > 0.0 for v in fz_leg_box[leg]["stance"])
                    else 0.0
                ),
                "stance_box_max": float(np.max(fz_leg_box[leg]["stance"])),
                "swing_box_mean_all_swing_steps": float(np.mean(fz_leg_box[leg]["swing"])),
                "swing_box_mean_touching_steps": (
                    float(np.mean([v for v in fz_leg_box[leg]["swing"] if v > 0.0]))
                    if any(v > 0.0 for v in fz_leg_box[leg]["swing"])
                    else 0.0
                ),
                "swing_box_max": float(np.max(fz_leg_box[leg]["swing"])),
            },
            "horizontal_force_fx_gait_mean_n": {
                "stance_foot": float(np.mean(fx_leg_foot[leg]["stance"])),
                "stance_box": float(np.mean(fx_leg_box[leg]["stance"])),
                "swing_foot": float(np.mean(fx_leg_foot[leg]["swing"])),
                "swing_box": float(np.mean(fx_leg_box[leg]["swing"])),
            },
            "geometric_cause_counts": {
                "all": dict(sorted(leg_causes_all.items())),
                "hold": dict(sorted(causes[leg]["hold"].items())),
                "stance": dict(sorted(causes[leg]["stance"].items())),
                "swing": dict(sorted(causes[leg]["swing"].items())),
            },
            "kinematics_at_box_contact": {
                ph: {k2: stats(v2) for k2, v2 in kin[leg][ph].items()}
                for ph in ("all_contact", "hold", "stance", "swing")
            },
            "upper_part_min_z_mm": min_part_z_mm[leg],
            "cad_5mm_thickness_would_still_touch": {
                "steps": int(cad_5mm_touch[leg]),
                "of_touching_steps": int(total_leg_touch[leg]),
                "fraction": float(cad_5mm_touch[leg] / max(total_leg_touch[leg], 1)),
            },
        }

    n_causes = int(sum(total_causes.values()))
    return {
        "name": run_spec["name"],
        "label": run_spec["label"],
        "mujoco_version": mujoco.__version__,
        "numpy_version": np.__version__,
        "mjcf_contact_solver_defaults": {
            "floor_solref": [float(v) for v in model.geom("floor").solref],
            "floor_solimp": [float(v) for v in model.geom("floor").solimp],
            "foot_solref": [float(v) for v in model.geom("FL_foot").solref],
            "foot_solimp": [float(v) for v in model.geom("FL_foot").solimp],
        },
        "verification_against_recorded_jsonl": {
            "max_base_height_diff_m": max_h_diff,
            "max_tilt_diff_deg": max_tilt_diff,
            "max_foot_force_mag_diff_n": max_f_diff,
            "non_foot_geom_set_mismatches": geom_mismatch,
            "replayed_non_foot_contact_points": total_nf_pts,
            "recorded_non_foot_contact_points": int(
                rec_summary["non_foot_floor_contact_points_summed_over_steps"]
            ),
            "exact_match": (
                max_h_diff == 0.0
                and max_tilt_diff == 0.0
                and max_f_diff == 0.0
                and geom_mismatch == 0
                and total_nf_pts == int(rec_summary["non_foot_floor_contact_points_summed_over_steps"])
            ),
        },
        "vertical_load_share": {
            "hold": summarize_fz(fz_feet_hold, fz_box_hold),
            "hold_tail_900_999": summarize_fz(fz_feet_hold[900:], fz_box_hold[900:]),
            "gait": summarize_fz(fz_feet_gait, fz_box_gait),
            "all": summarize_fz(fz_feet_hold + fz_feet_gait, fz_box_hold + fz_box_gait),
        },
        "horizontal_force_fx_gait": {
            "mean_fx_feet_n": float(np.mean(fx_feet_gait)),
            "mean_fx_lower_links_n": float(np.mean(fx_box_gait)),
            "mean_abs_fx_feet_n": float(np.mean(np.abs(fx_feet_gait))),
            "mean_abs_fx_lower_links_n": float(np.mean(np.abs(fx_box_gait))),
            "impulse_feet_pos_n_s": float(fx_pos_feet * dt),
            "impulse_feet_neg_n_s": float(fx_neg_feet * dt),
            "impulse_feet_net_n_s": float((fx_pos_feet + fx_neg_feet) * dt),
            "impulse_box_pos_n_s": float(fx_pos_box * dt),
            "impulse_box_neg_n_s": float(fx_neg_box * dt),
            "impulse_box_net_n_s": float((fx_pos_box + fx_neg_box) * dt),
        },
        "base_attitude_deg": {
            "pitch_note": "Positive = nose down (+X toward -Z), negative = nose up.",
            "hold_pitch": stats(base_pitch_hold),
            "hold_roll": stats(base_roll_hold),
            "gait_pitch": stats(base_pitch_gait),
            "gait_roll": stats(base_roll_gait),
        },
        "geometric_cause_totals": {
            "total_touching_geom_steps": n_causes,
            "counts": dict(sorted(total_causes.items())),
            "fractions_pct": {
                k: float(v / n_causes * 100.0) for k, v in sorted(total_causes.items())
            },
        },
        "kinematic_extremes_and_clearance_bounds": {
            "current_box_length_mm": float(2.0 * model.geom(lower_box_geom[0]).size[2] * 1000.0),
            "max_actual_a1_plus_a2_deg": max_actual_a12_deg,
            "max_link_world_pitch_deg": max_link_pitch_deg,
            "max_box_len_mm_above_foot_plane_14x12_with_roll": max_lb_above_foot * 1000.0,
            "max_box_len_mm_above_foot_plane_14x12_no_roll": max_lb_above_foot_no_roll * 1000.0,
            "max_box_len_mm_above_foot_plane_14x5_with_roll": max_lb_5mm_above_foot * 1000.0,
            "max_box_len_mm_above_floor_with_recorded_penetration": max_lb_above_floor * 1000.0,
        },
        "rear_swing_box_without_foot": {
            leg: {k2: stats(v2) for k2, v2 in rear_swing_box_only[leg].items()}
            for leg in ("RL", "RR")
        },
        "hold_onset_snapshots_FL": hold_snapshots,
        "per_leg": per_leg_out,
    }


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    recorded_out = {
        "caveat": (
            "Assumed-limits MuJoCo model; comparison values only, no pass/fail "
            "criteria, not evidence about the real machine."
        ),
        "unavailable_from_recorded_jsonl_alone": [
            "per-geom contact point count per step (summary has only whole-run total across all geoms)",
            "contact penetration depth (-contact.dist) for lower-link boxes",
            "lower-link contact force vectors (vertical Fz and horizontal Fx)",
            "vertical normal component Fz of foot forces (JSONL records Euclidean force magnitude)",
            "actual hip and knee joint angles qpos, joint tracking errors, and base roll/pitch (JSONL records base height and scalar tilt)",
            "local contact coordinates on the lower-link box",
        ],
        "runs": {spec["name"]: analyse_recorded(spec) for spec in RUNS},
    }
    (OUT_DIR / "recorded_analysis.json").write_text(
        json.dumps(recorded_out, indent=2) + "\n", encoding="utf-8"
    )
    print(f"Wrote {OUT_DIR / 'recorded_analysis.json'}")

    replay_out = {
        "caveat": (
            "Read-only instrumented replay on the unmodified simulation/mini_quadruped.xml "
            "with assumed actuator/contact/inertial parameters; comparison values only, "
            "no pass/fail criteria, not evidence about the real machine."
        ),
        "runs": {spec["name"]: run_instrumented_replay(spec) for spec in RUNS},
    }
    (OUT_DIR / "instrumented_replay.json").write_text(
        json.dumps(replay_out, indent=2) + "\n", encoding="utf-8"
    )
    print(f"Wrote {OUT_DIR / 'instrumented_replay.json'}")

    for name, data in replay_out["runs"].items():
        v = data["verification_against_recorded_jsonl"]
        print(f"  {name}: exact_match={v['exact_match']}, nf_pts={v['replayed_non_foot_contact_points']}")


if __name__ == "__main__":
    main()
