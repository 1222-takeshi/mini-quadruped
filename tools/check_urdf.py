#!/usr/bin/env python3
"""Check the generated URDF against C++ geometry and neutral stance.

From the repository root, run:
    python3 tools/make_urdf.py
    python3 tools/check_urdf.py
"""

import math
import re
import sys
import xml.etree.ElementTree as ET

import make_urdf

TOLERANCE_MM = 0.1
# Reference hip coordinates in the base frame (docs/FRAME_DESIGN.md).
HIP_POSITIONS_MM = {
    "FL": (45, 36), "FR": (45, -36), "RL": (-45, 36), "RR": (-45, -36),
}


def read_default(header, name):
    path = make_urdf.URDF_PATH.parent / "software" / header
    match = re.search(rf"\bdouble\s+{name}\s*=\s*([\d.]+)\s*;", path.read_text())
    if match is None:
        raise ValueError(f"{header}: default for {name} not found")
    return float(match[1])


def neutral_angles(l1, l2, height):
    # Use the exact C++ IK at (0, height), with elbow_sign = +1.
    knee = math.acos((height**2 - l1**2 - l2**2) / (2 * l1 * l2))
    hip = -math.atan2(l2 * math.sin(knee), l1 + l2 * math.cos(knee))
    return hip, knee


def foot_position(joints_by_child, foot, angles):
    chain = []
    link = foot
    visited = set()
    while link != "base_link":
        if link in visited:
            raise ValueError(f"{foot}: cycle in the joint chain")
        visited.add(link)
        joint = joints_by_child[link]
        chain.append(joint)
        link = joint.find("parent").attrib["link"]

    x = y = z = pitch = 0.0
    for joint in reversed(chain):
        name = joint.attrib["name"]
        origin = joint.find("origin")
        if tuple(map(float, origin.get("rpy", "0 0 0").split())) != (0, 0, 0):
            raise ValueError(f"{name}: expected an unrotated joint origin")
        dx, dy, dz = map(float, origin.attrib["xyz"].split())
        c, s = math.cos(pitch), math.sin(pitch)
        x += c * dx + s * dz
        y += dy
        z += -s * dx + c * dz

        if joint.attrib["type"] == "fixed" and name not in angles:
            continue
        if joint.attrib["type"] != "revolute" or name not in angles:
            raise ValueError(f"{name}: unexpected joint or joint type")
        ax, ay, az = map(float, joint.find("axis").attrib["xyz"].split())
        if ax != 0 or abs(ay) != 1 or az != 0:
            raise ValueError(f"{name}: expected a lateral unit axis")
        angle = angles[name]
        limit = joint.find("limit")
        if not float(limit.attrib["lower"]) <= angle <= float(limit.attrib["upper"]):
            raise ValueError(f"{name}: neutral angle outside joint limits")
        pitch += ay * angle
    return tuple(value * 1000 for value in (x, y, z))


def main():
    l1 = read_default("leg_ik.hpp", "l1")
    l2 = read_default("leg_ik.hpp", "l2")
    height = read_default("gait.hpp", "hip_height")
    if (make_urdf.L1, make_urdf.L2, make_urdf.HIP_HEIGHT) != (l1, l2, height):
        raise ValueError(
            f"Generator geometry differs from C++ defaults ({l1}, {l2}, {height} mm)"
        )
    print(f"OK  C++ geometry matches (L1={l1:g}, L2={l2:g}, hip height={height:g} mm)")

    robot = ET.parse(make_urdf.URDF_PATH).getroot()
    joints = {joint.find("child").attrib["link"]: joint for joint in robot.findall("joint")}
    hip, knee = neutral_angles(l1, l2, height)
    passed = True
    for leg, (x, y) in HIP_POSITIONS_MM.items():
        position = foot_position(joints, f"{leg}_foot",
                                 {f"{leg}_hip": hip, f"{leg}_knee": knee})
        error = math.dist(position, (x, y, -height))
        ok = error <= TOLERANCE_MM
        passed &= ok
        coordinates = ", ".join(f"{value:.3f}" for value in position)
        print(f"{'OK' if ok else 'FAIL':4} {leg} foot ({coordinates}) mm"
              f"  error {error:.6f} mm")
    return 0 if passed else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (AttributeError, KeyError, OSError, ValueError, ET.ParseError) as exc:
        sys.exit(f"FAIL: {exc}")
