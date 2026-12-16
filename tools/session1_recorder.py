#!/usr/bin/env python3
"""Script-led recorder for the Session 1 arrival inspection (docs/SESSION1.md Section 0).

Walks through the arrival checks and measurements one prompt at a time and saves
after every answer, so a session can be interrupted (answer `quit`, Ctrl-C, EOF)
and resumed by running the same command again.

Outputs in the session directory (default: session1_record/):
  measurements.json   only keys defined by cad/apply_measurements.py (mm); feed it
                      to that script. Ranges come from its RANGES table.
  session_notes.json  everything else (counts, pass/fail, USB chip, extra
                      measurements, free text). Never read by apply_measurements.py.

This script only reads stdin and writes those two files. It does not touch the
robot, serial ports, make_parts.py or any pass/fail threshold: the only limits
used are apply_measurements.RANGES and the stop conditions written in SESSION1.md.

Usage:
    python3 tools/session1_recorder.py [--dir DIR]          # run / resume
    python3 tools/session1_recorder.py [--dir DIR] --check  # report only, no prompts
"""
import argparse
import importlib.util
import json
import math
import os
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("apply_measurements", REPO / "cad" / "apply_measurements.py")
apply_m = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(apply_m)

MEAS_FILE, NOTES_FILE = "measurements.json", "session_notes.json"
NOTES_SCHEMA = "session1-arrival-notes/1"
USB_CHIPS = ("CH340", "CP2102", "FTDI")  # SESSION1.md Section 0
EXPECTED_SERVOS, MIN_HEALTHY = 10, 8  # SESSION1.md Section 0 stop conditions
SERVO_DIMS = ("servo_body_l", "servo_body_w", "servo_body_h")  # worst of 3 samples

# (id, kind, prompt). kinds: int, yn, usb, text, pos (positive mm, notes only),
# mm (key in apply_measurements.RANGES -> measurements.json), mm3 (3 samples, max kept).
STEPS = [
    ("servo_count", "int", "MG90S servos that arrived (expected 10)"),
    ("servos_healthy", "int", "Servos that passed the tester sweep (smooth, none dead/grinding/buzzing)"),
    ("horns_screws_complete", "yn", "Horns and mounting/horn screws present for every unit?"),
    ("nano_usb_chip", "usb", "Nano clone USB-serial chip (CH340/CP2102/FTDI)"),
    ("nano_unit", "text", "Nano unit used (label/note)"),
    ("pca9685_unit", "text", "PCA9685 unit used (label/note)"),
    ("pca9685_headers_ok", "yn", "PCA9685 headers OK?"),
    ("pca9685_vplus_terminal_ok", "yn", "PCA9685 V+ screw terminal OK?"),
    ("pca9685_solder_ok", "yn", "PCA9685 solder joints clean?"),
    ("pca9685_address_pads_open", "yn", "PCA9685 address pads A0-A5 left open (default 0x40)?"),
    ("hazard_seen", "yn", "Smell, heat, swollen/damaged battery or brown-out seen?"),
    ("servo_body_l", "mm3", "Servo body L, 3 samples in mm (e.g. 22.1 22.2 22.0)"),
    ("servo_body_w", "mm3", "Servo body W, 3 samples in mm"),
    ("servo_body_h", "mm3", "Servo body H, 3 samples in mm"),
    ("flange_ear_to_ear_mm", "pos", "Flange ear-to-ear length, mm"),
    ("flange_hole_spacing", "mm", "Flange hole spacing, mm"),
    ("flange_hole_diameter", "mm", "Flange hole diameter, mm"),
    ("horn_type", "text", "Horn type shipped"),
    ("horn_hole_pitch_diameter", "mm", "Horn hole pitch circle diameter, mm"),
    ("horn_hole_diameter_mm", "pos", "Horn hole diameter, mm"),
    ("horn_spline", "text", "Horn/output spline form"),
    ("servo_lead_length_mm", "pos", "Servo lead length, mm"),
    ("servo_connector_type", "text", "Servo connector type"),
    ("servo_plug_height", "mm", "Servo plug height fitted to PCA9685 header, mm"),
    ("battery_l", "mm", "2S battery pack L, mm"),
    ("battery_w", "mm", "2S battery pack W, mm"),
    ("battery_h", "mm", "2S battery pack H, mm"),
    ("battery_connector_type", "text", "Battery lead/connector type"),
    ("pca9685_l", "mm", "PCA9685 L, mm"),
    ("pca9685_w", "mm", "PCA9685 W, mm"),
    ("pca9685_hole_spacing", "text", "PCA9685 mounting-hole spacing (free text, mm)"),
    ("nano_l", "mm", "Nano L, mm"),
    ("nano_w", "mm", "Nano W, mm"),
    ("nano_hole_spacing", "text", "Nano mounting-hole spacing (free text, mm)"),
    ("session_note", "text", "Any other note for Issue #38 (optional text)"),
]
OPTIONAL = {"session_note"}


# Type-only checks for stored answers (ranges/criteria are enforced when answering).
_ANSWER_TYPES = {
    "int": (lambda v: isinstance(v, int) and not isinstance(v, bool), "a whole number"),
    "yn": (lambda v: isinstance(v, bool), "true or false"),
    "usb": (lambda v: isinstance(v, str), "a string"),
    "text": (lambda v: isinstance(v, str), "a string"),
    "pos": (apply_m.is_finite_number, "a finite number"),
}


def check_answer_types(answers, path):
    """Raise ValueError naming the first wrong-typed stored answer; never modifies anything."""
    for step_id, kind, _ in STEPS:
        if kind in ("mm", "mm3"):
            if kind == "mm3" and step_id + "_samples" in answers:
                v = answers[step_id + "_samples"]
                if not (isinstance(v, list) and all(map(apply_m.is_finite_number, v))):
                    raise ValueError(f"{path}: '{step_id}_samples' must be a list of numbers")
            continue
        if step_id in answers:
            ok, want = _ANSWER_TYPES[kind]
            if not ok(answers[step_id]):
                raise ValueError(f"{path}: answer '{step_id}' must be {want}, got {json.dumps(answers[step_id])}")


class Quit(Exception):
    pass


def _number(tok):
    try:
        val = float(tok)
    except ValueError:
        raise ValueError(f"'{tok}' is not a number") from None
    if not math.isfinite(val):
        raise ValueError(f"'{tok}' is not a finite number")
    return val


def _in_range(key, val):
    lo, hi = apply_m.RANGES[key]
    if not lo <= val <= hi:
        raise ValueError(f"{val:g} mm is outside the accepted range [{lo:g}, {hi:g}] mm (check units)")
    return val


def parse(step_id, kind, text, answers):
    """Return the value to store for `text`; raise ValueError with a message if unusable."""
    toks = text.replace(",", " ").split()
    if kind == "text":
        if not text and step_id not in OPTIONAL:
            raise ValueError("enter some text (or 'skip')")
        return text
    if kind == "yn":
        if text.lower() not in ("y", "n", "yes", "no"):
            raise ValueError("answer y or n")
        return text.lower().startswith("y")
    if kind == "usb":
        if text.upper() not in USB_CHIPS:
            raise ValueError("choose one of " + "/".join(USB_CHIPS))
        return text.upper()
    if kind == "int":
        if not text.isdigit():
            raise ValueError("enter a whole number >= 0")
        val = int(text)
        count = answers.get("servo_count")
        if step_id == "servos_healthy" and isinstance(count, int) and val > count:
            raise ValueError(f"cannot exceed servo_count ({count})")
        return val
    if kind in ("mm", "pos"):
        if len(toks) != 1:
            raise ValueError("enter exactly one number")
        val = _number(toks[0])
        if kind == "pos":
            if val <= 0:
                raise ValueError("must be > 0")
            return val
        return _in_range(step_id, val)
    if kind == "mm3":
        if len(toks) != 3:
            raise ValueError("enter exactly 3 samples")
        return [_in_range(step_id, _number(t)) for t in toks]
    raise AssertionError(kind)


def _write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    os.replace(tmp, path)


def _record_exists(path):
    """Treat a missing record as optional and propagate other path errors."""
    try:
        path.stat()
    except FileNotFoundError:
        return False
    return True


class Session:
    def __init__(self, directory):
        self.dir = Path(directory)
        self.meas_path, self.notes_path = self.dir / MEAS_FILE, self.dir / NOTES_FILE
        self.meas, self.answers = {}, {}
        if _record_exists(self.meas_path):
            try:
                self.meas = apply_m.load_and_validate(self.meas_path)
            except ValueError as exc:
                raise ValueError(f"{self.meas_path.name}: {exc}") from exc
        if _record_exists(self.notes_path):
            notes = apply_m.load_json(self.notes_path)
            if not isinstance(notes, dict) or not isinstance(notes.get("answers"), dict):
                raise ValueError(f"{self.notes_path} is not a session notes file")
            check_answer_types(notes["answers"], self.notes_path)
            self.answers = notes["answers"]

    def done(self, step_id, kind):
        return step_id in (self.meas if kind in ("mm", "mm3") else self.answers)

    def store(self, step_id, kind, value):
        if kind in ("mm", "mm3"):
            if kind == "mm3":
                self.answers[step_id + "_samples"] = value
            self.meas[step_id] = max(value) if kind == "mm3" else value
            ordered = {k: self.meas[k] for k in apply_m.RANGES if k in self.meas}
            _write_json(self.meas_path, ordered)
        else:
            self.answers[step_id] = value
        _write_json(self.notes_path, {"schema": NOTES_SCHEMA, "answers": self.answers})

    def missing(self):
        return [s for s, k, _ in STEPS if s not in OPTIONAL and not self.done(s, k)]

    def flags(self):
        a, out = self.answers, []
        if "servo_count" in a and a["servo_count"] != EXPECTED_SERVOS:
            out.append(f"servo_count is {a['servo_count']} (SESSION1.md expects {EXPECTED_SERVOS})")
        if "servos_healthy" in a and a["servos_healthy"] < MIN_HEALTHY:
            out.append(f"STOP: only {a['servos_healthy']} healthy servos (< {MIN_HEALTHY}); set aside faulty units, log on Issue #38")
        if a.get("horns_screws_complete") is False:
            out.append("STOP: horns/screws missing; log on Issue #38 before assembly")
        if a.get("hazard_seen") is True:
            out.append("STOP: smell/heat/damaged battery/brown-out; disconnect power and record on the issue")
        for k in ("pca9685_headers_ok", "pca9685_vplus_terminal_ok", "pca9685_solder_ok", "pca9685_address_pads_open"):
            if a.get(k) is False:
                out.append(f"PCA9685 check failed: {k}")
        return out

    def report(self, out, *, show_next=True):
        miss, flags = self.missing(), self.flags()
        out(f"Recorded {len(self.meas)}/{len(apply_m.RANGES)} apply_measurements fields in {self.meas_path}")
        out("Missing: " + (", ".join(miss) if miss else "none"))
        for f in flags:
            out("FLAG: " + f)
        if show_next and not miss:
            out(f"Next ([pm]): cad/.venv/bin/python cad/apply_measurements.py {self.meas_path}")
        return not miss


def run(directory, input_fn=input, out=print):
    """Prompt for every unanswered step. Returns 0 complete, 2 incomplete; ValueError on bad files."""
    session = Session(directory)
    todo = [s for s in STEPS if not session.done(s[0], s[1])]
    out(f"Session 1 arrival recorder: {len(STEPS) - len(todo)}/{len(STEPS)} steps already recorded in {session.dir}")
    out("Answer 'skip' to leave a step for later, 'quit' to stop and resume later.")
    try:
        for step_id, kind, prompt in todo:
            while True:
                try:
                    text = input_fn(f"[{step_id}] {prompt}: ").strip()
                except (EOFError, KeyboardInterrupt):
                    raise Quit from None
                if text.lower() in ("q", "quit"):
                    raise Quit
                if text.lower() == "skip":
                    break
                try:
                    session.store(step_id, kind, parse(step_id, kind, text, session.answers))
                    break
                except ValueError as exc:
                    out(f"  rejected: {exc}")
    except Quit:
        out("Stopped; progress saved. Run the same command to resume.")
    return 0 if session.report(out) else 2


def main(argv=None, input_fn=input, out=print):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--dir", default="session1_record", help="session directory (default: session1_record)")
    ap.add_argument("--check", action="store_true", help="report missing/flagged items without prompting")
    args = ap.parse_args(argv)
    try:
        if args.check:
            return 0 if Session(args.dir).report(out) else 2
        return run(args.dir, input_fn, out)
    except (OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
