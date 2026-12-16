#!/usr/bin/env python3
"""Validate and preview a synthetic v2 calibration record without writing files."""

import argparse
import json
import sys
from decimal import Decimal, InvalidOperation, localcontext
from pathlib import Path

from servo_calibration_recorder import JOINTS, RECORD_FILE, SWEEP_DEG, TRANSPORT

SCHEMA = "servo-calibration-record/2"
# Pinned to the reference in docs/CALIBRATION_OFFSET_FORMAT.md.
REFERENCE = {
    "formula": "servo_deg = servo_center + dir * joint_deg + offset",
    "unit": "servo_deg",
    "servo_center": Decimal("90"),
    "neutral_joint_deg": {"hip": Decimal("-33.5"), "knee": Decimal("60.8")},
}
SWEEP = Decimal(str(SWEEP_DEG))


def unique_object(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError(f"duplicate JSON key {key!r}")
        obj[key] = value
    return obj


def reject_constant(value):
    raise ValueError(f"non-finite JSON number {value}")


def preview(data):
    print("Synthetic calibration preview. Hardware calibration and safe ranges are unverified.")
    if data.get("reference") != REFERENCE:
        print("Stale record: reference must match the documented v2 constants.")
        return 2

    channels = data["channels"]
    expected = {f"{leg}_{joint}" for leg, joint, _, _ in JOINTS}
    issues = [f"Unexpected channel key {key!r}." for key in sorted(channels.keys() - expected)]
    offsets = {"hip": [], "knee": []}
    center = REFERENCE["servo_center"]
    for leg, joint, channel, default_cmd in JOINTS:
        key = f"{leg}_{joint}"
        row = channels.get(key)
        if key not in channels:
            issues.append(f"{key}: missing channel.")
        elif (not isinstance(row, dict) or type(row.get("channel")) is not int
              or row["channel"] != channel or row.get("leg") != leg or row.get("joint") != joint):
            issues.append(f"{key}: channel identity mismatch (expected channel {channel}).")
        elif "offset" in row:
            issues.append(f"{key}: legacy offset field; use neutral_cmd_deg and optional offset_note.")
        elif row.get("direction") not in ("+1", "-1"):
            issues.append(f"{key}: direction must be +1 or -1.")
        elif row.get("neutral_cmd_deg") is None:
            issues.append(f"{key}: neutral_cmd_deg is incomplete.")
        elif type(cmd := row["neutral_cmd_deg"]) not in (int, Decimal):
            issues.append(f"{key}: neutral_cmd_deg must be a JSON number or null.")
        elif not SWEEP <= cmd <= 180 - SWEEP:
            issues.append(f"{key}: neutral or a sweep endpoint would be silently clamped by setServoAngle().")
        else:
            cmd = Decimal(cmd)
            direction = row["direction"]
            angle = REFERENCE["neutral_joint_deg"][joint]
            # For commands in [20, 160], this covers all input digits and the
            # integer digits needed for the offset and delta from the default.
            with localcontext() as ctx:
                ctx.prec = len(cmd.as_tuple().digits) + 4
                offset = cmd - center - int(direction) * angle
                default = Decimal(str(default_cmd)) - center - angle
                delta = offset - default
            offsets[joint].append(offset)
            print(f"  {key}: neutral {cmd} deg, center {center} deg, dir {direction}, "
                  f"joint {angle} deg, offset {offset} deg, delta from default {delta} deg")

    if issues:
        for issue in issues:
            print(issue)
        return 2

    hip, knee = ("{" + ", ".join(map(str, offsets[joint])) + "}" for joint in ("hip", "knee"))
    print("Proposed offsets in FL, FR, RL, RR order")
    print(f"  gait.hpp: hip_offset = {hip}, knee_offset = {knee}")
    print(f"  Nano sketch: HIP_OFFSET[4] = {hip}")
    if len(set(offsets["knee"])) == 1:
        print(f"  Nano sketch: KNEE_OFFSET = {offsets['knee'][0]}")
    else:
        print("  Distinct per-leg knee offsets require a firmware change.")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", default="calibration_record", help="directory containing calibration.json")
    path = Path(parser.parse_args(argv).dir) / RECORD_FILE
    try:
        data = json.loads(path.read_text(encoding="utf-8"), parse_float=Decimal,
                          parse_constant=reject_constant, object_pairs_hook=unique_object)
        if not isinstance(data, dict) or data.get("schema") != SCHEMA:
            raise ValueError(f"expected schema {SCHEMA}")
        if data.get("transport", TRANSPORT) != TRANSPORT:
            raise ValueError("expected mock transport for synthetic records")
        if not isinstance(data.get("channels"), dict):
            raise ValueError("expected a channels object")
    except (OSError, ValueError, RecursionError, InvalidOperation) as exc:
        print(f"ERROR: failed to load {path}: {exc}", file=sys.stderr)
        return 1
    return preview(data)


if __name__ == "__main__":
    sys.exit(main())
