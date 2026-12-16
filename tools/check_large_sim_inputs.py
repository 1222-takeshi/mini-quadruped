#!/usr/bin/env python3
"""Validate the large quadruped desk feasibility inputs without Fusion 360."""

import argparse
import ast
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CAD = "cad/fusion360/LargeQuadruped/LargeQuadruped.py"
SOURCES = {CAD, str(Path(CAD).with_name("README.md")),
           "docs/LARGE_QUADRUPED.md", "docs/LARGE_QUADRUPED_DECISION_JA.md"}
JOINTS = {"hip_abduction": "x", "hip_pitch": "y", "knee_pitch": "y"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(value):
    if type(value) not in (int, float):
        return False
    try:  # integers beyond float range raise OverflowError here
        return math.isfinite(float(value))
    except OverflowError:
        return False


def keys(value, expected, label):
    require(isinstance(value, dict), f"{label}: expected an object")
    missing = set(expected) - value.keys()
    extra = value.keys() - set(expected)
    require(not (missing or extra),
            f"{label}: missing keys {sorted(missing)}, unexpected keys {sorted(extra)}")


def series(value, size, label, ordered=True):
    require(isinstance(value, list) and len(value) == size
            and all(number(item) and item > 0 for item in value),
            f"{label}: expected {size} positive numbers")
    require(not ordered or value == sorted(value), f"{label}: expected ascending values")


def cad_parameters():
    # Interpret only the literal assignments and named sum used by the CAD table.
    parameters = {}
    for node in ast.parse((ROOT / CAD).read_text(encoding="utf-8")).body:
        if isinstance(node, ast.FunctionDef):
            break
        if not isinstance(node, ast.Assign) or len(node.targets) != 1:
            continue
        target, value = node.targets[0], node.value
        if isinstance(value, ast.BinOp) and isinstance(value.op, ast.Add):
            if isinstance(value.left, ast.Name) and isinstance(value.right, ast.Name):
                value = ast.Constant(parameters[value.left.id] + parameters[value.right.id])
        if not isinstance(value, (ast.Constant, ast.UnaryOp, ast.Tuple)):
            continue
        literal = ast.literal_eval(value)
        if isinstance(target, ast.Tuple) and isinstance(literal, tuple):
            parameters.update((name.id, item) for name, item in zip(target.elts, literal)
                              if isinstance(name, ast.Name) and number(item))
        if isinstance(target, ast.Name) and number(literal):
            parameters[target.id] = literal
    return parameters


def validate(data):
    require(isinstance(data, dict), "root: expected an object")
    remaining = data.copy()

    def read(name, unit, status):
        record = remaining.pop(name, None)
        keys(record, {"value", "unit", "status", "provenance"}, name)
        require(record["unit"] == unit, f"{name}: expected unit {unit}")
        require(record["status"] == status, f"{name}: expected status {status}")
        source = record["provenance"]
        require(isinstance(source, str), f"{name}: expected a provenance string")
        path, separator, section = source.partition("#")
        require(path in SOURCES and (ROOT / path).is_file()
                and (not separator or section.strip()), f"{name}: invalid provenance {source!r}")
        value = record["value"]
        require((value is None) == (status == "unknown"), f"{name}: value/status mismatch")
        return value

    def positive(name, unit, status):
        value = read(name, unit, status)
        require(number(value) and value > 0, f"{name}: expected a positive number")
        return value

    nominal = read("cad_nominal", "mm", "assumption")
    envelopes = read("cad_envelopes", "mm", "estimate")
    keys(nominal, "BODY_L L1 L2 HIP_H_NOMINAL HIP_LAT_OFF PC_L PC_W PC_H".split(), "cad_nominal")
    cad = cad_parameters()
    keys(envelopes, cad.keys() - nominal.keys(), "cad_envelopes")
    geometry = {**nominal, **envelopes}
    keys(geometry, cad, "CAD parameters")
    for name, value in geometry.items():
        require(number(value) and value == cad[name],
                f"{name}: expected {cad[name]} mm from LargeQuadruped.py, got {value!r}")
        require(name in {"BAT_X", "PC_X"} or value > 0, f"{name}: expected a positive dimension")
    require(geometry["HIP_Y"] == geometry["ABD_Y"] + geometry["HIP_LAT_OFF"],
            "HIP_Y: inconsistent lateral hip offset")

    targets = read("geometry_targets", "mm", "target")
    dimensions = {"body_length": "BODY_L", "upper_link": "L1", "lower_link": "L2"}
    keys(targets, {*dimensions, "standing_height_to_body_top"}, "geometry_targets")
    for name, bounds in targets.items():
        series(bounds, 2, name)
        if name in dimensions:
            require(bounds[0] <= nominal[dimensions[name]] <= bounds[1],
                    f"{name}: CAD nominal outside target range")

    require(read("joint_axes", "dimensionless", "assumption") == JOINTS,
            "joint_axes: expected X abduction and Y pitch axes")
    legs = positive("leg_count", "count", "target")
    actuators = positive("actuator_count", "count", "target")
    require(type(legs) is int and legs == 4 and type(actuators) is int
            and actuators == legs * len(JOINTS), "joint layout: expected four legs and three joints per leg")

    require(read("gait", "dimensionless", "assumption") == "diagonal_trot", "gait: expected diagonal trot")
    stride = positive("stride", "mm", "assumption")
    duty = read("duty_cases", "ratio", "assumption")
    series(duty, 3, "duty_cases")
    require(len(set(duty)) == 3 and duty[-1] <= 1, "duty_cases: expected distinct ratios in (0, 1]")
    height = nominal["HIP_H_NOMINAL"]
    margin = positive("small_margin_threshold", "mm", "assumption")
    require(math.isclose(margin, 0.03 * height), "small_margin_threshold: expected 3% of hip height")
    lateral = read("stance_foot_y_offset_from_hip_pitch", "mm", "assumption")
    require(number(lateral) and lateral == 0, "stance foot lateral offset: expected zero")
    l1, l2 = nominal["L1"], nominal["L2"]
    require(abs(l1 - l2) <= height and math.hypot(height, stride / 2) <= l1 + l2,
            "stance reachability: centred stride exceeds the planar two-link workspace")

    budget = read("mass_budget", "kg", "estimate")
    blocks = ("servos", "frame", "battery_and_power", "pc_with_mount_and_cooling", "wiring_and_misc")
    keys(budget, (*blocks, "total_unloaded"), "mass_budget")
    for name, values in budget.items():
        series(values, 3, f"mass_budget.{name}")
    totals = budget["total_unloaded"]
    for column, actual in enumerate(totals):
        expected = math.fsum(budget[name][column] for name in blocks)
        require(math.isclose(actual, expected),
                f"mass_budget.total_unloaded[{column}]: expected {expected:g} kg, got {actual:g} kg")
    goal = positive("mass_goal", "kg", "target")
    ceiling = positive("mass_ceiling", "kg", "assumption")
    target_mass = read("concept_mass_target", "kg", "target")
    series(target_mass, 2, "concept_mass_target")
    require(target_mass[0] <= goal <= ceiling == target_mass[1],
            "concept_mass_target: expected goal within range and upper bound at ceiling")
    require(totals[-1] <= goal <= ceiling, "mass_budget: expected maximum <= goal <= ceiling")
    pc_limit = positive("pc_mass_max", "kg", "assumption")
    require(budget["pc_with_mount_and_cooling"][-1] <= pc_limit, "mass_budget: PC exceeds mass envelope")

    positive("pc_average_power_max", "W", "assumption")
    positive("telemetry_rate_min", "Hz", "target")
    positive("servo_bus_voltage", "V", "assumption")
    require(read("foot_contact_sensor", "dimensionless", "assumption") == "optional",
            "foot_contact_sensor: expected optional")
    for name in ("sensing", "compute_workloads"):
        values = read(name, "dimensionless", "assumption")
        require(isinstance(values, list) and values
                and all(isinstance(item, str) and item.strip() for item in values),
                f"{name}: expected a nonempty list of names")
    for name in ("servo_bus_average_current", "servo_bus_peak_current"):
        series(read(name, "A", "assumption"), 2, name)
    series(read("cad_servo_torque_class", "kgf*cm", "estimate"), 2, "cad_servo_torque_class")
    masses = read("torque_sizing_masses", "kg", "assumption")
    series(masses, 2, "torque_sizing_masses")
    require(masses == [goal, ceiling], "torque_sizing_masses: expected goal and ceiling")
    positive("torque_margin_factor", "ratio", "assumption")
    torques = read("torque_requirements", "kgf*cm", "provisional")
    keys(torques, JOINTS, "torque_requirements")
    for name, values in torques.items():
        series(values, len(masses), f"torque_requirements.{name}")

    for name, unit in (
        ("joint_limits", "deg"), ("joint_zero_offsets", "deg"), ("joint_directions", "dimensionless"),
        ("inertias", "kg*m^2"), ("compliance", "mixed"), ("friction", "dimensionless"),
        ("actuator_dynamics", "mixed"), ("continuous_torque", "kgf*cm"),
    ):
        read(name, unit, "unknown")
    keys(remaining, (), "root")


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key {key!r}")
        result[key] = value
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", nargs="?", type=Path, default=ROOT / "simulation/large_quadruped.json")
    args = parser.parse_args()
    try:
        validate(json.loads(args.inputs.read_text(encoding="utf-8"), object_pairs_hook=unique_object))
    except (OSError, ValueError, SyntaxError, KeyError, OverflowError, RecursionError) as error:
        parser.exit(1, f"{args.inputs}: {error}\n")
    print(f"{args.inputs}: valid large quadruped desk feasibility inputs")


if __name__ == "__main__":
    main()
