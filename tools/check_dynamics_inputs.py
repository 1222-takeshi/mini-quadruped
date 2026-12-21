#!/usr/bin/env python3
"""Validate dynamics parameter records and simulation scenarios (M1 contract).

From the repository root, run:
    python3 tools/make_urdf.py
    python3 tools/check_dynamics_inputs.py
    python3 tools/check_dynamics_inputs.py --params copy.json --scenarios dir/

This checks structure, provenance and consistency only. It defines no pass
criteria for simulated behaviour: the model is kinematics-only today.
"""

import argparse
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import make_urdf

ROOT = Path(__file__).resolve().parents[1]
PARAMS = ROOT / "simulation" / "dynamics_params.json"
SCENARIOS = ROOT / "simulation" / "scenarios"

RECORD_KEYS = {"value", "unit", "status", "provenance"}
PARAM_STATUSES = {"estimate", "derived", "assumption", "unmeasured"}
PARAM_NAMES = {
    "link_mass", "link_inertia", "servo_effort_limit", "servo_velocity_limit",
    "joint_damping", "joint_friction", "servo_lag_time_constant",
    "foot_friction_coefficient", "foot_restitution", "foot_contact_stiffness",
    "imu_noise_density",
}
# Unmeasured parameters must stay out of the URDF rather than appear as zeros.
URDF_ABSENT = {"joint_damping": "dynamics", "joint_friction": "dynamics",
               "foot_friction_coefficient": "contact"}
LINK_ROLES = {"upper": "leg_upper", "lower": "leg_lower"}
TOTAL_MASS_KG = (0.300, 0.360)  # docs/FRAME_DESIGN.md total budget, 300-360 g

SCENARIO_STATUSES = {"placeholder", "assumption", "estimate"}
SCENARIO_KEYS = {"schema_version", "name", "description", "duration_s", "gait",
                 "surface", "servo", "supply", "imu", "notes"}
GAIT_KEYS = {"stride_mm", "step_height_mm", "duty", "steps_per_cycle",
             "direction", "turn", "cycle_period_s"}
SECTIONS = {  # section -> numeric fields and their (exclusive_min?, max) rules
    "surface": {"friction_coefficient": (0, None)},
    "servo": {"lag_time_constant_s": (0, None)},
    "supply": {"voltage_v": (0, 12)},
    "imu": {"gyro_noise_rad_s": (0, None), "accel_noise_m_s2": (0, None)},
}
EXCLUSIVE_MIN = {"voltage_v"}
AXES = {  # scenario axis -> (section, field) that a sample scenario must vary
    "friction": ("surface", "friction_coefficient"),
    "servo lag": ("servo", "lag_time_constant_s"),
    "voltage": ("supply", "voltage_v"),
    "imu noise": ("imu", "gyro_noise_rad_s"),
}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def keys(value, expected, label):
    require(isinstance(value, dict), f"{label}: expected an object")
    missing, extra = set(expected) - value.keys(), value.keys() - set(expected)
    require(not (missing or extra),
            f"{label}: missing keys {sorted(missing)}, unexpected keys {sorted(extra)}")


def load(path):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        raise ValueError(f"{path}: invalid JSON ({exc})") from exc


def check_params(data, urdf_root):
    keys(data, {"schema_version", "scope"} | PARAM_NAMES, "dynamics params")
    require(data["schema_version"] == 1, "schema_version: expected 1")
    require(isinstance(data["scope"], str) and "kinematics-only" in data["scope"],
            "scope: must state that the model is kinematics-only")
    for name in PARAM_NAMES:
        record = data[name]
        keys(record, RECORD_KEYS, name)
        require(record["status"] in PARAM_STATUSES,
                f"{name}: status must be one of {sorted(PARAM_STATUSES)}")
        require(isinstance(record["unit"], str) and record["unit"], f"{name}: missing unit")
        require(isinstance(record["provenance"], str) and record["provenance"].strip(),
                f"{name}: missing provenance")
        require((record["value"] is None) == (record["status"] == "unmeasured"),
                f"{name}: value is null if and only if status is 'unmeasured'")

    check_urdf_masses(data, urdf_root)
    for name, element in URDF_ABSENT.items():
        if data[name]["status"] == "unmeasured":
            require(urdf_root.find(f".//{element}") is None,
                    f"URDF has <{element}> but {name} is unmeasured")
    limits = urdf_root.findall(".//limit")
    for key, attribute in (("servo_effort_limit", "effort"),
                           ("servo_velocity_limit", "velocity")):
        for limit in limits:
            require(math.isclose(float(limit.attrib[attribute]), data[key]["value"],
                                 rel_tol=1e-9),
                    f"URDF joint {attribute} differs from {key}")


def check_urdf_masses(data, urdf_root):
    masses = data["link_mass"]["value"]
    keys(masses, {"base_link", *LINK_ROLES.values()}, "link_mass.value")
    require(all(number(m) and m > 0 for m in masses.values()),
            "link_mass: expected positive numbers")
    keys(data["link_inertia"]["value"], {"model", "applies_to"}, "link_inertia.value")
    total = 0.0
    seen = set()
    for link in urdf_root.findall("link"):
        name = link.attrib["name"]
        inertial = link.find("inertial")
        if inertial is None:
            require(name.endswith("_foot"), f"{name}: link without inertial")
            continue
        role = "base_link" if name == "base_link" else LINK_ROLES.get(name.split("_")[-1])
        require(role is not None, f"{name}: no mass record for this link")
        seen.add(role)
        mass = float(inertial.find("mass").attrib["value"])
        require(math.isclose(mass, masses[role], rel_tol=1e-9),
                f"{name}: URDF mass {mass} differs from {role} {masses[role]}")
        i = {k: float(v) for k, v in inertial.find("inertia").attrib.items()}
        require(all(i[k] == 0 for k in ("ixy", "ixz", "iyz")),
                f"{name}: expected a diagonal inertia")
        a, b, c = i["ixx"], i["iyy"], i["izz"]
        require(min(a, b, c) > 0 and a + b >= c and b + c >= a and a + c >= b,
                f"{name}: inertia is not physically valid")
        total += mass
    require(seen == set(masses), f"URDF links do not cover roles {sorted(set(masses) - seen)}")
    require(TOTAL_MASS_KG[0] <= total <= TOTAL_MASS_KG[1],
            f"total mass {total:.4f} kg outside the {TOTAL_MASS_KG} kg budget")


def check_scenario(data, stem):
    keys(data, SCENARIO_KEYS, stem)  # also rejects any pass-criteria field
    require(data["schema_version"] == 1, f"{stem}: schema_version: expected 1")
    require(re.fullmatch(r"[a-z0-9_]+", str(data["name"])) and data["name"] == stem,
            f"{stem}: name must equal the file name stem")
    for field in ("description", "notes"):
        require(isinstance(data[field], str) and data[field].strip(), f"{stem}: empty {field}")
    require(number(data["duration_s"]) and data["duration_s"] > 0,
            f"{stem}: duration_s must be positive")

    gait = data["gait"]
    keys(gait, GAIT_KEYS, f"{stem}.gait")
    for field in ("stride_mm", "step_height_mm", "cycle_period_s"):
        require(number(gait[field]) and gait[field] > 0, f"{stem}.gait.{field}: expected > 0")
    require(number(gait["duty"]) and 0 < gait["duty"] < 1, f"{stem}.gait.duty: expected (0, 1)")
    require(type(gait["steps_per_cycle"]) is int and gait["steps_per_cycle"] >= 4,
            f"{stem}.gait.steps_per_cycle: expected an integer >= 4")
    require(gait["direction"] in (-1, 1) and type(gait["direction"]) is int,
            f"{stem}.gait.direction: expected -1 or 1")
    require(number(gait["turn"]) and -1 <= gait["turn"] <= 1,
            f"{stem}.gait.turn: expected -1..1")

    for section, fields in SECTIONS.items():
        values = data[section]
        keys(values, {*fields, "status"}, f"{stem}.{section}")
        require(values["status"] in SCENARIO_STATUSES,
                f"{stem}.{section}: status must be one of {sorted(SCENARIO_STATUSES)}")
        for field, (low, high) in fields.items():
            v = values[field]
            ok = number(v) and (v > low if field in EXCLUSIVE_MIN else v >= low)
            require(ok and (high is None or v <= high),
                    f"{stem}.{section}.{field}: out of range")


def check_scenarios(directory):
    paths = sorted(Path(directory).glob("*.json"))
    require(paths, f"{directory}: no scenario files")
    scenarios = {}
    for path in paths:
        scenarios[path.stem] = load(path)
        check_scenario(scenarios[path.stem], path.stem)
    require("gait_straight" in scenarios, "baseline scenario gait_straight is missing")
    base = scenarios["gait_straight"]
    require(base["gait"]["turn"] == 0, "gait_straight: turn must be 0")
    varied = set()
    if any(s["gait"]["turn"] != 0 for s in scenarios.values()):
        varied.add("turn")
    for axis, (section, field) in AXES.items():
        if any(s[section][field] != base[section][field] for s in scenarios.values()):
            varied.add(axis)
    missing = {"turn", *AXES} - varied
    require(not missing, f"no scenario varies: {sorted(missing)}")
    return len(scenarios)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--params", default=PARAMS, type=Path)
    parser.add_argument("--scenarios", default=SCENARIOS, type=Path)
    args = parser.parse_args(argv)
    urdf_root = ET.parse(make_urdf.URDF_PATH).getroot()
    check_params(load(args.params), urdf_root)
    print(f"OK  dynamics parameters ({args.params.name}) match the URDF")
    count = check_scenarios(args.scenarios)
    print(f"OK  {count} scenarios valid; structure only, no pass criteria")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (AttributeError, KeyError, OSError, TypeError, ValueError, ET.ParseError) as exc:
        sys.exit(f"FAIL: {exc}")
