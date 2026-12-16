#!/usr/bin/env python3
"""Preview calibration settings from a mock servo calibration record."""

import argparse
import sys

from servo_calibration_recorder import JOINTS, Record


def preview(record, out=print):
    out(f"Mock calibration record: {record.path}")
    channels = record.data["channels"]
    expected_keys = {f"{leg}_{joint}" for leg, joint, _, _ in JOINTS}
    direction_issues = [f"Unexpected channel key {key!r}."
                        for key in sorted(channels.keys() - expected_keys)]
    directions = {"hip": [], "knee": []}

    out("Recorded offset notes")
    for leg, joint, channel, _ in JOINTS:
        key = f"{leg}_{joint}"
        if key not in channels:
            direction_issues.append(f"{key}: missing channel.")
            out(f"  {key}: missing channel.")
            continue
        row = channels[key]
        if (type(row.get("channel")) is not int or row["channel"] != channel
                or row.get("leg") != leg or row.get("joint") != joint):
            direction_issues.append(f"{key}: expected leg {leg}, joint {joint}, channel {channel}.")
            out(f"  {key}: channel identity mismatch.")
            continue

        direction = row.get("direction")
        if direction in ("+1", "-1"):
            directions[joint].append(direction)
        else:
            direction_issues.append(f"{key}: direction must be +1 or -1, got {direction!r}.")

        offset = row.get("offset")
        if offset is None or (isinstance(offset, str) and offset.strip().lower() in ("", "unknown", "?")):
            out(f"  {key}: missing offset note.")
        elif not isinstance(offset, str):
            out(f"  {key}: invalid offset note; expected text.")
        else:
            out(f"  {key}: {offset!r}")

    if direction_issues:
        out("Direction preview unavailable")
        for issue in direction_issues:
            out(f"  {issue}")
    else:
        hip = "{" + ", ".join(directions["hip"]) + "}"
        knee = "{" + ", ".join(directions["knee"]) + "}"
        out("Proposed directions in FL, FR, RL, RR order")
        out("  software/gait.hpp (GaitConfig)")
        out(f"    hip_dir = {hip}")
        out(f"    knee_dir = {knee}")
        out("  software/firmware/quadruped_nano/quadruped_nano.ino")
        out(f"    HIP_DIR[4] = {hip}")
        out(f"    KNEE_DIR[4] = {knee}")

    out("Offset preview unavailable. servo-calibration-record/1 stores free-text notes "
        "without defined units or a way to distinguish observed error from final offset.")
    out("  software/gait.hpp supports per-leg hip_offset and knee_offset.")
    out("  Nano firmware supports per-leg HIP_OFFSET[4] and one shared KNEE_OFFSET.")
    out("  Distinct per-leg knee offsets would require a firmware change. "
        "The record cannot establish whether offsets differ.")
    out("Mock data only. Hardware calibration and safe ranges are unverified.")
    # This record format cannot supply a complete direction and offset proposal.
    return 2


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", default="calibration_record", help="directory containing calibration.json")
    args = parser.parse_args(argv)
    try:
        record = Record(args.dir)
        if not record.path.is_file():
            raise FileNotFoundError(f"calibration record not found: {record.path}")
    except (OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    return preview(record)


if __name__ == "__main__":
    sys.exit(main())
