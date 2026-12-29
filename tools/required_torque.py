#!/usr/bin/env python3
"""Print the MJCF gravity-only joint torque estimate as a Markdown table."""

import mujoco
import numpy as np

from mujoco_feasibility import CYCLE_S, HIP_ZERO, KNEE_ZERO, LEGS, MJCF, host_trajectory

JOINTS = [f"{leg}_{joint}" for leg in LEGS for joint in ("hip", "knee")]


def gravity_torques(model, poses):
    qpos_indices = [model.joint(name).qposadr[0] for name in JOINTS]
    dof_indices = [model.joint(name).dofadr[0] for name in JOINTS]
    data = mujoco.MjData(model)
    # Leave the base upright at qpos0, with all velocities and accelerations zero.
    torques = np.empty((len(poses), len(JOINTS)))
    for i, pose in enumerate(poses):
        data.qpos[qpos_indices] = pose
        mujoco.mj_fwdPosition(model, data)
        mujoco.mj_fwdVelocity(model, data)
        # The bias at rest is the generalized force that balances gravity.
        # Neither the actuator calculation nor the contact solver runs here.
        torques[i] = data.qfrc_bias[dof_indices]
    return torques


def main():
    model = mujoco.MjModel.from_xml_path(str(MJCF))
    params, gait_rows = host_trajectory()
    _, neutral_rows = host_trajectory(neutral=True)
    zeros = np.tile([HIP_ZERO, KNEE_ZERO], len(LEGS))
    neutral_pose = np.radians(neutral_rows[0][:8] - zeros)
    (neutral,) = gravity_torques(model, [neutral_pose])
    targets = np.radians(np.array(gait_rows)[:, :8] - zeros)

    # Sample the runner's periodic linear interpolation at every command tick.
    timestep = model.opt.timestep
    phases = np.arange(round(CYCLE_S / timestep)) * timestep / CYCLE_S
    u = phases * len(targets)
    lower = u.astype(int)
    fraction = (u - lower)[:, None]
    poses = targets[lower] * (1 - fraction) + targets[(lower + 1) % len(targets)] * fraction
    gait_peak = np.abs(gravity_torques(model, poses)).max(axis=0)
    caps = [model.actuator(name).forcerange[1] for name in JOINTS]

    print("# Gravity-only joint torque estimates\n")
    print("Regenerate from the repository root with MuJoCo, NumPy and `g++` available.\n")
    print("```sh\npython tools/required_torque.py > simulation/required_torque/gravity.md\n```\n")
    print(
        f"MuJoCo {mujoco.__version__} evaluates `qfrc_bias` with an upright base and zero\n"
        "velocity and acceleration in the committed `simulation/mini_quadruped.xml`.\n"
        "Values are estimates based on the MJCF masses and centers of mass. They cover\n"
        "gravity on the suspended legs. Floor reactions, joint-limit forces, and\n"
        "acceleration loads are outside this calculation.\n"
    )
    print(
        f"The C++ gait generator supplies the neutral pose (all feet at x = 0 and\n"
        f"z = {params['hip_height_mm']:g} mm below the hips) and the default unclamped\n"
        f"trot ({len(targets)} rows, {params['stride_mm']:g} mm stride, duty {params['duty']:g}).\n"
        f"The gait maximum includes row 0 (the runner's hold target) and all\n"
        f"{len(poses):,} command poses in one {CYCLE_S:g} s cycle at {timestep * 1000:g} ms\n"
        "intervals, with cyclic linear interpolation through the wrap to row 0.\n"
        f"Percentages use the assumed {caps[0]:.3f} N·m cap per joint and torque magnitudes.\n"
    )
    print("| Joint | Neutral (N·m, signed) | Neutral / cap | Gait max abs. (N·m) | Gait max / cap |")
    print("|---|---:|---:|---:|---:|")
    for name, hold, peak, cap in zip(JOINTS, neutral, gait_peak, caps):
        print(f"| {name} | {hold:+.6f} | {abs(hold) / cap:.2%} | {peak:.6f} | {peak / cap:.2%} |")


if __name__ == "__main__":
    main()
