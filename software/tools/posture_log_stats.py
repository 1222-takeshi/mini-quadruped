#!/usr/bin/env python3
# Expected for sample_posture_log.txt (angles in degrees):
# Sample count: 12
# Pitch RMS: 2.160 deg (sqrt(56 / 12))
# Roll RMS: 4.320 deg (sqrt(224 / 12))
# Peak |pitch|: 3.000 deg
# Peak |roll|: 6.000 deg
# Using the sample for both baseline and trial gives the same statistics
# for each file and +0.00% RMS change on both axes.

import argparse
import math


def read_stats(path):
    count = 0
    pitch_squares = roll_squares = 0.0
    peak_pitch = peak_roll = 0.0
    with open(path, encoding="utf-8", errors="replace") as log:
        for line in log:
            fields = line.split()
            if len(fields) != 4 or fields[0] != "P" or fields[2] != "R":
                continue
            try:
                pitch = float(fields[1])
                roll = float(fields[3])
            except ValueError:
                continue
            if not (math.isfinite(pitch) and math.isfinite(roll)):
                continue

            count += 1
            pitch_squares += pitch * pitch
            roll_squares += roll * roll
            peak_pitch = max(peak_pitch, abs(pitch))
            peak_roll = max(peak_roll, abs(roll))

    if count == 0:
        raise ValueError(f"{path}: no posture lines found (expected P <pitch_deg> R <roll_deg>)")

    pitch_rms = math.sqrt(pitch_squares / count)
    roll_rms = math.sqrt(roll_squares / count)
    return count, pitch_rms, roll_rms, peak_pitch, peak_roll


def print_stats(stats):
    count, pitch_rms, roll_rms, peak_pitch, peak_roll = stats
    print(f"Sample count: {count}")
    print(f"Pitch RMS: {pitch_rms:.3f} deg")
    print(f"Roll RMS: {roll_rms:.3f} deg")
    print(f"Peak |pitch|: {peak_pitch:.3f} deg")
    print(f"Peak |roll|: {peak_roll:.3f} deg")


def rms_change(baseline, trial):
    if baseline == 0:
        return "undefined (baseline RMS is zero)"
    return f"{(trial - baseline) / baseline * 100:+.2f}%"


def main():
    parser = argparse.ArgumentParser(description="Summarize posture samples from serial logs.")
    parser.add_argument("baseline", help="serial log or baseline log for comparison")
    parser.add_argument("trial", nargs="?", help="trial log to compare with the baseline")
    args = parser.parse_args()
    try:
        baseline = read_stats(args.baseline)
        trial = read_stats(args.trial) if args.trial is not None else None
    except (OSError, ValueError) as error:
        parser.exit(1, f"{parser.prog}: {error}\n")

    if trial is None:
        print_stats(baseline)
        return

    print(f"Baseline ({args.baseline})")
    print_stats(baseline)
    print(f"\nTrial ({args.trial})")
    print_stats(trial)
    print(f"\nPitch RMS change: {rms_change(baseline[1], trial[1])}")
    print(f"Roll RMS change: {rms_change(baseline[2], trial[2])}")


if __name__ == "__main__":
    main()
