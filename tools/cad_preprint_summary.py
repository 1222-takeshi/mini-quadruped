#!/usr/bin/env python3
"""Summarize the mini quadruped CAD inputs and remaining pre-print work."""
import argparse
import shlex
import sys

if __name__ == "__main__":
    sys.dont_write_bytecode = True

from session1_recorder import REPO, STEPS, Session, apply_m

CAD_TEXT_FIELDS = {
    "horn_type", "horn_spline", "servo_connector_type", "battery_connector_type",
    "pca9685_hole_spacing", "nano_hole_spacing",
}


def table_rows(document, heading):
    _, _, section = document.partition(f"\n## {heading}\n")
    for line in section.partition("\n## ")[0].splitlines():
        if line.startswith("|") and line.endswith("|"):
            yield [cell.strip() for cell in line[1:-1].split("|")]


def print_plan():
    assembly = (REPO / "docs/ASSEMBLY.md").read_text(encoding="utf-8")
    design = (REPO / "docs/FRAME_DESIGN.md").read_text(encoding="utf-8")
    parts = [(name, int(qty)) for name, qty, _ in table_rows(assembly, "Print list")
             if qty.isdecimal()]
    inputs = {name: value for name, value, _ in table_rows(design, "Design inputs")}
    if not parts:
        raise ValueError("missing print inventory in docs/ASSEMBLY.md")
    return parts, inputs


def summarize(session, parts, inputs, constants):
    print("Planned inventory per frame (docs/ASSEMBLY.md)")
    for name, count in parts:
        print(f"  {name} x{count}")
    print(f"  {sum(count for _, count in parts)} pieces")
    print(f"\nPrinter build volume: {inputs['Printer build volume']}")
    print(f"CAD design limit: {constants['BUILD_MAX']:g} mm per side")
    print(f"Fixed link lengths: L1 {constants['L1']:g} mm, L2 {constants['L2']:g} mm")
    print("\nServo body inputs (assumed in v0)")
    for key, name in apply_m.CONSTANT_MAP.items():
        status = "missing"
        if key in session.meas:
            comparison = "matches" if session.meas[key] == constants[name] else "differs from"
            status = f"recorded, {comparison} current CAD"
        print(f"  {name} = {constants[name]:g} mm / {key} ({status})")

    print("\nOther assumptions and provisional dimensions")
    for name in ("Battery pack dimensions", "PCA9685 board", "Nano (clone) board"):
        print(f"  {name}: {inputs[name]} (design assumption)")
    print(f"  Servo shaft offset: {constants['SHAFT_OFF_X']:g} mm (assumed)")
    print(f"  Deck separation: {constants['DECK_GAP']:g} mm (provisional)")

    missing = [key for key, kind, _ in STEPS
               if (kind in {"mm", "mm3", "pos"} or key in CAD_TEXT_FIELDS)
               and not session.done(key, kind)]
    manual = [key for key in session.meas if key not in apply_m.CONSTANT_MAP]
    print("\nMissing CAD measurement fields: " + (", ".join(missing) or "none"))
    print("Recorded numeric fields for manual CAD review: " + (", ".join(manual) or "none"))
    print("""
Manual CAD v1 review (docs/FRAME_DESIGN.md)
  Check servo pockets, flange and horn/spline interfaces against actual hardware.
  Confirm board hole positions and spacing, plugged connector and lead clearance,
  deck separation and battery bay clearance.

CAD commands for the measured revision (setup in cad/README.md)
  Apply recorded servo body dimensions when available. This also runs both checks.""")
    print("  cad/.venv/bin/python cad/apply_measurements.py "
          + shlex.quote(str(session.meas_path.resolve())))
    print("""  Run the checks on the final geometry after any manual updates.
  cad/.venv/bin/python cad/check_dimensions.py
  cad/.venv/bin/python cad/assembly_check.py
  After review and checks, generate STEP/STL.
  cad/.venv/bin/python cad/make_parts.py""")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", default="session1_record",
                        help="Session 1 record directory (default: session1_record)")
    args = parser.parse_args()
    try:
        session = Session(args.dir)
        parts, inputs = print_plan()
        names = ["BUILD_MAX", "L1", "L2", "SHAFT_OFF_X", "DECK_GAP"]
        constants = apply_m.read_constants(apply_m.MAKE_PARTS,
                                           names + list(apply_m.CONSTANT_MAP.values()))
        summarize(session, parts, inputs, constants)
    except (OSError, ValueError, KeyError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
