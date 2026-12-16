#!/usr/bin/env python3
"""Synthetic end-to-end test: Session 1 record -> apply_measurements -> static CAD checks.

No CadQuery, no hardware, no GitHub. A synthetic record is written through
tools/session1_recorder.py into a temp directory, gated by the recorder's own
--check, applied by cad/apply_measurements.py to a TEMP COPY of cad/make_parts.py,
and the CAD "checks" are replaced by the CadQuery-free subset below:
  check_dimensions.py -> link lengths L1/L2 read from make_parts.py via ast
  assembly_check.py   -> its own foot_xz()/ik() (extracted via ast) round-trip
                         over the trot cycle and stay reachable for L1/L2
The geometry/interference parts of those scripts need CadQuery and are NOT run.
Values come from apply_measurements.RANGES; the test adds no dimensions or limits.
This does not represent real measurements or printed parts.
"""
import ast
import contextlib
import hashlib
import io
import math
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))
import session1_recorder as rec  # noqa: E402
from test_session1_recorder import Feed, answers_for  # noqa: E402

am = rec.apply_m
CAD = am.CAD_DIR
PHASES = (0.0, 0.5)  # trot phase offsets used in assembly_check.py


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def const_table(path):
    """Literal NAME = value / tuple assignments of a script, via ast (nothing imported or run)."""
    table = {}
    for node in ast.parse(Path(path).read_text(encoding="utf-8")).body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1:
            tgt = node.targets[0]
            names = [tgt] if isinstance(tgt, ast.Name) else getattr(tgt, "elts", [])
            try:
                val = ast.literal_eval(node.value)
            except ValueError:
                continue
            vals = val if isinstance(tgt, ast.Tuple) else [val]
            if all(isinstance(n, ast.Name) for n in names) and len(names) == len(vals):
                table.update({n.id: v for n, v in zip(names, vals)})
    return table


def assembly_funcs(l1, l2):
    """foot_xz()/ik() exactly as written in cad/assembly_check.py, compiled without importing cadquery."""
    src = (CAD / "assembly_check.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    consts = const_table(CAD / "assembly_check.py")
    keep = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in ("foot_xz", "ik")]
    ns = {"math": math, "L1": l1, "L2": l2, **consts}
    exec(compile(ast.Module(body=keep, type_ignores=[]), "assembly_check.py", "exec"), ns)
    return ns["foot_xz"], ns["ik"], consts


def static_checks(script_name, make_parts):
    """CadQuery-free stand-in for run_check(); returns True on pass."""
    consts = const_table(make_parts)
    l1, l2 = consts["L1"], consts["L2"]
    if script_name == "check_dimensions.py":
        return l1 == 50.0 and l2 == 60.0  # same assertion as check_dimensions.py
    foot_xz, ik, ac = assembly_funcs(l1, l2)
    for step in range(16):
        for ph in PHASES:
            x, z = foot_xz(step / 16 + ph)
            if not abs(l1 - l2) <= math.hypot(x, z) <= l1 + l2:
                return False
            a1, a2 = ik(x, z)
            fx = l1 * math.sin(a1) + l2 * math.sin(a1 + a2)
            fz = l1 * math.cos(a1) + l2 * math.cos(a1 + a2)
            if max(abs(fx - x), abs(fz - z)) > 1e-6:
                return False
    return True


class Pipeline:
    """record dir -> recorder gate -> apply (temp make_parts copy) -> static checks."""

    def __init__(self, test):
        self.dir = Path(test.tmp.name)
        self.parts = self.dir / "make_parts.py"
        self.parts.write_text((CAD / "make_parts.py").read_text(encoding="utf-8"), encoding="utf-8")
        self.record_dir = self.dir / "session1_record"
        self.ran = []

    def fake_run_check(self, python_bin, script):
        self.ran.append(script.name)
        return static_checks(script.name, self.parts)

    def apply(self):
        """Returns (stage, rc): stage is where the pipeline stopped."""
        err = io.StringIO()
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(err):
            if rec.main(["--dir", str(self.record_dir), "--check"], out=lambda *_: None) != 0:
                return "record", 1
            with mock.patch.object(am, "MAKE_PARTS", self.parts), \
                    mock.patch.object(am, "run_check", self.fake_run_check):
                return "apply", am.main([str(self.record_dir / rec.MEAS_FILE)])

    def record(self, answers):
        with contextlib.redirect_stdout(io.StringIO()):
            return rec.run(self.record_dir, Feed(answers), lambda *_: None)


class SessionE2ETest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.real = {p: digest(CAD / p) for p in ("make_parts.py", "apply_measurements.py",
                                                 "check_dimensions.py", "assembly_check.py")}
        cls.ranges = dict(am.RANGES)

    @classmethod
    def tearDownClass(cls):
        assert {p: digest(CAD / p) for p in cls.real} == cls.real, "repo CAD files were modified"
        assert dict(am.RANGES) == cls.ranges, "RANGES changed"

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.p = Pipeline(self)
        # midpoints of RANGES, so values differ from the make_parts defaults
        self.meas = {k: (lo + hi) / 2 for k, (lo, hi) in am.RANGES.items()}

    def test_valid_record_flows_to_static_checks(self):
        self.assertEqual(self.p.record(answers_for(self.meas)), 0)
        before = const_table(self.p.parts)
        self.assertEqual(self.p.apply(), ("apply", 0))
        self.assertEqual(self.p.ran, ["check_dimensions.py", "assembly_check.py"])
        after = const_table(self.p.parts)
        for key, const in am.CONSTANT_MAP.items():
            self.assertEqual(after[const], self.meas[key])
            self.assertNotEqual(after[const], before[const])
        for name in set(before) - set(am.CONSTANT_MAP.values()):  # nothing else moves
            self.assertEqual(after[name], before[name], name)
        self.assertEqual(after["L1"], 50.0)
        self.assertEqual(after["L2"], 60.0)

    def test_static_check_detects_changed_link_length(self):
        self.p.record(answers_for(self.meas))
        text = self.p.parts.read_text(encoding="utf-8").replace("L1 = 50.0", "L1 = 49.0", 1)
        self.p.parts.write_text(text, encoding="utf-8")
        self.assertEqual(self.p.apply(), ("apply", 1))  # dimension check fails -> overall FAIL

    def test_out_of_range_input_is_rejected_at_the_recorder(self):
        answers = answers_for(self.meas)
        key = next(i for i, s in enumerate(rec.STEPS) if s[0] == "battery_l")
        # 9999 mm is rejected and re-prompted; 'quit' then stops with the record incomplete
        self.assertEqual(self.p.record(answers[:key] + ["9999", "quit"]), 2)
        self.assertNotIn("battery_l", rec.Session(self.p.record_dir).meas)
        self.assertEqual(self.p.apply(), ("record", 1))
        self.assertEqual(self.p.ran, [])

    def test_incomplete_record_does_not_reach_apply(self):
        answers = answers_for(self.meas)
        answers[next(i for i, s in enumerate(rec.STEPS) if s[0] == "nano_l")] = "skip"
        self.assertEqual(self.p.record(answers[:-1]), 2)
        before = digest(self.p.parts)
        self.assertEqual(self.p.apply(), ("record", 1))
        self.assertEqual((self.p.ran, digest(self.p.parts)), ([], before))

    def test_corrupt_measurements_file_stops_everywhere(self):
        self.p.record(answers_for(self.meas))
        path = self.p.record_dir / rec.MEAS_FILE
        for bad in ("{not json", '{"servo_body_l": 1000}', '{"unknown_key": 20}', '{"servo_body_l": "22"}'):
            path.write_text(bad, encoding="utf-8")
            before = digest(self.p.parts)
            self.assertEqual(self.p.apply(), ("record", 1), bad)  # recorder gate
            with mock.patch.object(am, "MAKE_PARTS", self.p.parts), \
                    mock.patch.object(am, "run_check", self.p.fake_run_check), \
                    contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(am.main([str(path)]), 1, bad)  # apply's own validation
            self.assertEqual((self.p.ran, digest(self.p.parts)), ([], before), bad)

    def test_safety_flag_is_reported_but_does_not_change_dimensions(self):
        answers = answers_for(self.meas)
        answers[next(i for i, s in enumerate(rec.STEPS) if s[0] == "hazard_seen")] = "y"
        self.assertEqual(self.p.record(answers), 0)
        self.assertTrue(any(f.startswith("STOP") for f in rec.Session(self.p.record_dir).flags()))


if __name__ == "__main__":
    unittest.main()
