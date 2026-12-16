#!/usr/bin/env python3
"""Summarize Session 1 arrival records and compare measured dimensions with CAD."""
import argparse
import sys

if __name__ == "__main__":
    sys.dont_write_bytecode = True  # Keep the CLI from creating a cache in cad/.

from session1_recorder import STEPS, Session, apply_m


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", default="session1_record",
                        help="session directory (default: session1_record)")
    args = parser.parse_args(argv)
    try:
        session = Session(args.dir)
        mapped = {key: name for key, name in apply_m.CONSTANT_MAP.items()
                  if key in session.meas}
        defaults = apply_m.read_constants(apply_m.MAKE_PARTS, mapped.values()) if mapped else {}
    except (OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    complete = session.report(print, show_next=False)
    dimensions = dict(session.meas)
    dimensions.update((key, session.answers[key]) for key, kind, _ in STEPS
                      if kind == "pos" and key in session.answers)
    print("Measured dimensions:" if dimensions else "Measured dimensions: none")
    for key, _, _ in STEPS:
        if key not in dimensions:
            continue
        measured = dimensions[key]
        if key in mapped:
            name = mapped[key]
            default = defaults[name]
            print(f"  {key}: {measured:g} mm (CAD {name}: {default:g} mm, delta {measured - default:+g} mm)")
        else:
            print(f"  {key}: {measured:g} mm (no mapped CAD default)")
    return 0 if complete else 2


if __name__ == "__main__":
    sys.exit(main())
