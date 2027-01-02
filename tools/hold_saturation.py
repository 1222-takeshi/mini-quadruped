#!/usr/bin/env python3
"""Hold-phase actuator saturation thresholds and recorded-run statistics.

Analysis of the MJCF as configured (assumed gains and force cap, not servo
measurements). Three parts:

  thresholds   PD command thresholds from simulation/mini_quadruped.xml
               (standard library only).
  hold-stats   Saturated-step counts in a committed time-series JSONL
               (standard library only).
  --probe      Optional: replay the hold phase with MuJoCo and print per-joint
               position error, velocity and actuator force. Needs MuJoCo, NumPy
               and g++, like tools/mujoco_feasibility.py. The committed time
               series do not record per-joint state, so this is the only way
               to attribute hold saturation to a PD term.

Usage from the repository root:
    python3 tools/hold_saturation.py
    python3 tools/hold_saturation.py --hold-stats simulation/spawn_height_fix/default.jsonl
    python3 tools/hold_saturation.py --probe
"""

import argparse
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
MJCF = ROOT / "simulation" / "mini_quadruped.xml"
HOLD_STEPS = 1000   # round(SETTLE_S / timestep_s) in tools/mujoco_feasibility.py


def actuator_gains(mjcf_path=MJCF):
    """Return [(name, kp, kv, force_cap)] for the position actuators."""
    out = []
    for act in ET.parse(mjcf_path).getroot().iter("position"):
        lo, hi = (float(v) for v in act.get("forcerange").split())
        if lo != -hi:
            raise ValueError(f"asymmetric forcerange on {act.get('name')}")
        out.append((act.get("name"), float(act.get("kp")), float(act.get("kv", "0")), hi))
    return out


def thresholds(kp, kv, cap):
    """Single-actuator command thresholds for force = kp*e - kv*qd.

    The command is kp*(ctrl - q) - kv*qd. It reaches the cap when
    kp*e - kv*qd = cap, so position alone needs e = cap/kp, velocity alone needs
    qd = cap/kv, and combinations lie on that line.
    """
    if kp <= 0 or kv <= 0 or cap <= 0:
        raise ValueError("kp, kv and cap must be positive")
    return {"position_error_rad": cap / kp, "velocity_rad_s": cap / kv}


def command(kp, kv, error, velocity):
    """Unclipped actuator command for position error ctrl-q and joint velocity."""
    return kp * error - kv * velocity


def explicit_step_ratio(kv, dt, inertia):
    """kv*dt/I. Above 2 an explicit velocity-feedback step diverges (|1-r| > 1)."""
    return kv * dt / inertia


def hold_stats(jsonl_path, hold_steps=HOLD_STEPS):
    """Saturated-step counts for the hold and gait phases of one time series."""
    hold = gait = hold_sat = gait_sat = 0
    first = None
    with open(jsonl_path, encoding="utf-8") as fh:
        for line in fh:
            rec = json.loads(line)
            if rec["step"] < hold_steps:
                hold += 1
                if rec["actuator_saturated"]:
                    hold_sat += 1
                    first = rec["step"] if first is None else first
            else:
                gait += 1
                gait_sat += bool(rec["actuator_saturated"])
    return {"hold_steps": hold, "hold_saturated": hold_sat,
            "first_saturated_hold_step": first,
            "gait_steps": gait, "gait_saturated": gait_sat}


def probe(steps=HOLD_STEPS, integrator=None):
    """Replay the hold with the runner's setup; return per-joint extremes.

    When ``integrator`` is given (e.g. ``"euler"`` or ``"implicitfast"``),
    overrides ``model.opt.integrator`` after loading the MJCF.
    """
    import mujoco
    import numpy as np
    from mujoco_feasibility import HIP_ZERO, KNEE_ZERO, LEGS, host_trajectory

    _, rows = host_trajectory()
    target = np.radians(np.array(rows[0][:8]) - np.array([HIP_ZERO, KNEE_ZERO] * 4))
    model = mujoco.MjModel.from_xml_path(str(MJCF))
    if integrator is not None:
        model.opt.integrator = getattr(mujoco.mjtIntegrator, f"mjINT_{integrator.upper()}")
    data = mujoco.MjData(model)
    names = [f"{leg}_{j}" for leg in LEGS for j in ("hip", "knee")]
    qadr = [model.joint(n).qposadr[0] for n in names]
    dadr = [model.joint(n).dofadr[0] for n in names]
    # Same spawn as the runner: row-0 pose, base lifted so the lowest foot sphere
    # bottom sits on the floor.
    data.qpos[qadr] = target
    mujoco.mj_forward(model, data)
    floor = model.geom("floor").id
    feet = [model.geom(f"{leg}_foot").id for leg in LEGS]
    offset = data.geom_xpos[floor, 2] - min(
        data.geom_xpos[g, 2] - model.geom(g).size[0] for g in feet)
    mujoco.mj_resetData(model, data)
    data.qpos[qadr] = target
    data.qpos[2] += offset
    data.ctrl[:] = target
    mujoco.mj_forward(model, data)
    cap = model.actuator_forcerange[:, 1]
    kp = model.actuator_gainprm[:, 0]
    kv = -model.actuator_biasprm[:, 2]
    sat = 0
    max_err = np.zeros(8)
    max_vel = np.zeros(8)
    max_unclipped_pos = np.zeros(8)
    max_unclipped_vel = np.zeros(8)
    # Per saturated actuator-step: which unclipped term alone reaches the cap.
    classes = {"velocity_only": 0, "position_only": 0, "both_alone": 0, "combination": 0}
    sign_flips = np.zeros(8, dtype=int)
    prev_vel = np.zeros(8)
    max_mismatch = 0.0
    for _ in range(steps):
        # mj_step computes actuator_force from the state at its start and then
        # integrates. Sample error and velocity before the step so they are the
        # state that produced the force read after it.
        err = data.ctrl - data.qpos[qadr]
        vel = data.qvel[dadr].copy()
        mujoco.mj_step(model, data)
        # Self-check of the alignment: the sampled state must reproduce the force.
        rebuilt = np.clip(kp * err - kv * vel, -cap, cap)
        max_mismatch = max(max_mismatch, float(np.abs(rebuilt - data.actuator_force).max()))
        sat += bool((np.abs(data.actuator_force) >= cap - 1e-9).any())
        max_err = np.maximum(max_err, np.abs(err))
        max_vel = np.maximum(max_vel, np.abs(vel))
        max_unclipped_pos = np.maximum(max_unclipped_pos, np.abs(kp * err))
        max_unclipped_vel = np.maximum(max_unclipped_vel, np.abs(kv * vel))
        sign_flips += (vel * prev_vel < 0)
        prev_vel = vel.copy()
        for i in np.flatnonzero(np.abs(data.actuator_force) >= cap - 1e-9):
            p_alone = abs(kp[i] * err[i]) >= cap[i]
            v_alone = abs(kv[i] * vel[i]) >= cap[i]
            key = ("both_alone" if p_alone and v_alone else "position_only" if p_alone
                   else "velocity_only" if v_alone else "combination")
            classes[key] += 1
    return {"names": names, "steps": steps, "saturated_steps": sat,
            "max_abs_error_rad": max_err, "max_abs_velocity_rad_s": max_vel,
            "max_abs_position_term_nm": max_unclipped_pos,
            "max_abs_velocity_term_nm": max_unclipped_vel, "cap_nm": float(cap[0]),
            "saturated_actuator_steps": classes, "max_force_mismatch_nm": max_mismatch, "velocity_sign_flips": sign_flips}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--hold-stats", type=Path, nargs="+", metavar="JSONL")
    ap.add_argument("--probe", action="store_true")
    ap.add_argument("--integrator", choices=("euler", "implicitfast"), default=None,
                    help="Override the MJCF integrator during --probe.")
    args = ap.parse_args(argv)

    for name, kp, kv, cap in actuator_gains()[:1]:
        t = thresholds(kp, kv, cap)
        print(f"kp={kp:g} N.m/rad  kv={kv:g} N.m.s/rad  cap={cap:g} N.m "
              f"(identical on all actuators; first is {name})")
        print(f"position error alone reaches the cap at {t['position_error_rad']:.4f} rad "
              f"({t['position_error_rad'] * 57.29578:.2f} deg)")
        print(f"velocity alone reaches the cap at {t['velocity_rad_s']:.3f} rad/s")
    for path in args.hold_stats or []:
        s = hold_stats(path)
        print(f"{path}: hold {s['hold_saturated']}/{s['hold_steps']} saturated "
              f"(first step {s['first_saturated_hold_step']}), "
              f"gait {s['gait_saturated']}/{s['gait_steps']}")
    if args.probe:
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        r = probe(integrator=args.integrator)
        print(f"probe: {r['saturated_steps']}/{r['steps']} hold steps saturated")
        print("joint        max|e| rad  max|qd| rad/s  max kp*e N.m  max kv*qd N.m  qd sign flips")
        for i, n in enumerate(r["names"]):
            print(f"{n:<10} {r['max_abs_error_rad'][i]:11.5f} {r['max_abs_velocity_rad_s'][i]:13.3f} "
                  f"{r['max_abs_position_term_nm'][i]:13.5f} {r['max_abs_velocity_term_nm'][i]:14.5f} "
                  f"{int(r['velocity_sign_flips'][i]):14d}")
        print(f"max |clip(kp*e - kv*qd) - actuator_force| over the hold: "
              f"{r['max_force_mismatch_nm']:.2e} N.m (sampled state matches the force)")
        print("saturated actuator-steps by which term alone reaches the cap:",
              r["saturated_actuator_steps"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
