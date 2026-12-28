#!/usr/bin/env python3
"""Check geom bottoms at a static pose using the generated MJCF."""

import argparse
from pathlib import Path
import sys

from mujoco_feasibility import (
    HIP_ZERO,
    KNEE_ZERO,
    LEGS,
    MJCF,
    geom_label,
    host_trajectory,
)

REFERENCE_BASE_HEIGHT_M = 0.095


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mjcf", type=Path, nargs="?", default=MJCF)
    parser.add_argument(
        "--pose", choices=("neutral", "initial-hold"), default="neutral",
        help="Check the centered neutral stance or the default runner's row-0 hold pose.",
    )
    args = parser.parse_args()

    import mujoco
    import numpy as np

    model = mujoco.MjModel.from_xml_path(str(args.mjcf.resolve()))
    data = mujoco.MjData(model)
    _, rows = host_trajectory(neutral=args.pose == "neutral")
    joint_addresses = [
        model.joint(f"{leg}_{joint}").qposadr[0]
        for leg in LEGS for joint in ("hip", "knee")
    ]
    data.qpos[joint_addresses] = np.radians(
        np.array(rows[0][:8]) - [HIP_ZERO, KNEE_ZERO] * len(LEGS)
    )
    data.qpos[2] = REFERENCE_BASE_HEIGHT_M
    mujoco.mj_kinematics(model, data)

    floor = model.geom("floor").id
    feet = {model.geom(f"{leg}_foot").id for leg in LEGS}
    types = mujoco.mjtGeom
    if model.geom(floor).type[0] != types.mjGEOM_PLANE:
        parser.error("expected the floor geom to be a plane")
    if any(model.geom(g).type[0] != types.mjGEOM_SPHERE for g in feet):
        parser.error("expected each foot geom to be a sphere")

    bottoms = {}
    labels = {}
    for geom_id in range(model.ngeom):
        geom = model.geom(geom_id)
        label = geom_label(model, geom_id)
        labels[geom_id] = label
        kind = geom.type[0]
        z = data.geom_xpos[geom_id, 2]
        vertical = data.geom_xmat[geom_id].reshape(3, 3)[2]
        if kind == types.mjGEOM_BOX:
            # A box's maximum extent along world Z is the sum of its projected half-sizes.
            z -= np.abs(vertical) @ geom.size
        elif kind == types.mjGEOM_SPHERE:
            z -= geom.size[0]
        elif kind != types.mjGEOM_PLANE or not np.allclose(vertical, [0, 0, 1]):
            parser.error(f"unsupported geom shape or plane orientation for {label}")
        bottoms[geom_id] = z

    foot_plane = min(bottoms[g] for g in feet)
    print(f"{args.pose} foot plane (lowest sphere bottom): {foot_plane * 1000:.6f} mm world Z")
    print(f"{'Geom':<24} {'Bottom Z (mm)':>14} {'From floor (mm)':>16} "
          f"{'From foot plane (mm)':>22}  Position vs foot plane")
    violations = []
    for geom_id, z in bottoms.items():
        offset = z - foot_plane
        if abs(offset) <= 1e-9:
            position = "at"
        elif offset < 0:
            position = "below"
            if geom_id != floor and geom_id not in feet:
                violations.append(f"{labels[geom_id]} ({-offset * 1000:.6f} mm)")
        else:
            position = "above"
        print(f"{labels[geom_id]:<24} {z * 1000:14.6f} "
              f"{(z - bottoms[floor]) * 1000:16.6f} {offset * 1000:+22.6f}  {position}")

    if violations:
        print("FAIL: non-foot geoms extend below the foot plane: " + ", ".join(violations),
              file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
