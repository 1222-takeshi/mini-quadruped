"""Check Fusion source geometry on the host using only Python's standard library."""

import ast
import math
import operator
import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / "cad"
FUSION = CAD / "fusion360"
ARITHMETIC = {
    ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
    ast.Div: operator.truediv, ast.Pow: operator.pow,
}
TRIG = {name: getattr(math, name) for name in ("acos", "atan2", "cos", "sin")}


def parse(path):
    source = path.read_bytes()
    filename = str(path.relative_to(ROOT))
    compile(source, filename, "exec")  # Also catches contextual syntax errors.
    return ast.parse(source, filename=filename)


def bindings(statements):
    """Index simple and unpacking assignments without importing the source."""
    result = {}
    for stmt in statements:
        if not isinstance(stmt, ast.Assign):
            continue
        for target in stmt.targets:
            if isinstance(target, ast.Name):
                result[target.id] = stmt.value
            elif isinstance(target, (ast.Tuple, ast.List)) and isinstance(
                stmt.value, (ast.Tuple, ast.List)
            ):
                if len(target.elts) != len(stmt.value.elts):
                    raise ValueError(f"Unpacking assignment length mismatch on line {stmt.lineno}")
                for name, value in zip(target.elts, stmt.value.elts):
                    if isinstance(name, ast.Name):
                        result[name.id] = value
    return result


def value(node, scope):
    """Read only the arithmetic, literals, and named math operations under test."""
    if isinstance(node, ast.Name):
        return value(scope[node.id], scope)
    if isinstance(node, (ast.Tuple, ast.List)):
        return tuple(value(item, scope) for item in node.elts)
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
        return -value(node.operand, scope)
    if isinstance(node, ast.BinOp) and type(node.op) in ARITHMETIC:
        return ARITHMETIC[type(node.op)](value(node.left, scope), value(node.right, scope))
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
            and isinstance(node.func.value, ast.Name) and node.func.value.id == "math"
            and node.func.attr in TRIG and not node.keywords):
        return TRIG[node.func.attr](*(value(arg, scope) for arg in node.args))
    return ast.literal_eval(node)


def function(tree, name):
    return next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                and node.name == name)


def calls(body, name):
    return [node for node in ast.walk(body) if isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name) and node.func.id == name]


def read_numbers(path, pattern):
    match = re.search(pattern, path.read_text(encoding="utf-8"))
    if match is None:
        raise AssertionError(f"{path.relative_to(ROOT)}: missing {pattern}")
    return tuple(float(group) for group in match.groups())


class BindingsTest(unittest.TestCase):
    def test_rejects_mismatched_unpacking_lengths(self):
        for assignment in ("a, b = (1,)", "[a, b] = [1, 2, 3]"):
            with self.subTest(assignment=assignment):
                with self.assertRaisesRegex(ValueError, "Unpacking assignment length mismatch"):
                    bindings(ast.parse(assignment).body)


class FusionStaticConsistencyTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mini = parse(FUSION / "MiniQuadruped" / "MiniQuadruped.py")
        cls.large = parse(FUSION / "LargeQuadruped" / "LargeQuadruped.py")
        cls.mini_params = bindings(cls.mini.body)
        cls.large_params = bindings(cls.large.body)
        cls.parts = parse(CAD / "make_parts.py")
        cls.cad_params = bindings(cls.parts.body)
        cls.assembly_params = bindings(parse(CAD / "assembly_check.py").body)

    def assert_parameters(self, scope, expected):
        for name, reference in expected.items():
            with self.subTest(parameter=name):
                self.assertIn(name, scope)
                self.assertEqual(value(scope[name], scope), reference)

    def test_mm_to_cm_conversion(self):
        for name, tree in (("MiniQuadruped", self.mini), ("LargeQuadruped", self.large)):
            with self.subTest(script=name):
                (stmt,) = (stmt for stmt in function(tree, "v").body
                           if isinstance(stmt, ast.Return))
                for mm in (0, 1, -25, 100):
                    self.assertAlmostEqual(value(stmt.value, {"mm": ast.Constant(mm)}), mm / 10)

    def test_mini_matches_cadquery_parameters(self):
        # Servo and pocket values may change after measurement. Check parity.
        names = ("L1 L2 SERVO_L SERVO_W SERVO_H POCKET_CLEAR SHAFT_OFF_X "
                 "DECK_L DECK_W DECK_T DECK_GAP HIP_X HIP_Y WALL").split()
        expected = {name: value(self.cad_params[name], self.cad_params) for name in names}
        self.assert_parameters(self.mini_params, expected)

    def test_mini_matches_assembly_layout(self):
        names = ("HIP_Z", "LINK_Y_OFF", "HIP_H", "LEGS")
        expected = {name: value(self.assembly_params[name], self.assembly_params) for name in names}
        self.assert_parameters(self.mini_params, expected)

    def test_mini_spacers_align_with_deck_mounts(self):
        deck = function(self.mini, "deck")
        assembly = function(self.mini, "assemble")
        placements = [call.args[1] for call in calls(assembly, "put")
                      if ast.literal_eval(call.args[0]) == "spacer"]
        (placement,) = placements
        self.assertEqual(placement.func.id, "placement")

        # Both deck hole patterns use sx, sy; only the frame pattern takes spacers.
        holes = calls(deck, "add_cyl")
        gap = value(self.mini_params["DECK_GAP"], self.mini_params)
        thickness = value(self.mini_params["DECK_T"], self.mini_params)
        for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            with self.subTest(sx=sx, sy=sy):
                scope = {**self.mini_params, "sx": ast.Constant(sx), "sy": ast.Constant(sy)}
                x, y, z = (value(arg, scope) for arg in placement.args)
                self.assertIn((x, y), [tuple(value(arg, scope) for arg in hole.args[1:3])
                                       for hole in holes])
                self.assertAlmostEqual(z, -thickness - gap)

    def test_mini_neutral_stance_matches_firmware(self):
        l1, l2 = (read_numbers(ROOT / "software/leg_ik.hpp", rf"\b{name}\s*=\s*([\d.]+)\s*;")[0]
                  for name in ("l1", "l2"))
        gait = ROOT / "software/gait.hpp"
        height, = read_numbers(gait, r"\bhip_height\s*=\s*([\d.]+)\s*;")
        knee_sign, = read_numbers(gait, r"\belbow_sign\s*=\s*([+-]?\d+)\s*;")
        self.assert_parameters(self.mini_params, {"L1": l1, "L2": l2, "HIP_H": height})

        body = function(self.mini, "neutral_angles").body
        self.assertIsInstance(body[-1], ast.Return)
        hip, knee = value(body[-1].value, {**self.mini_params, **bindings(body)})
        # Forward kinematics uses a positive-down z coordinate, as in leg_ik.hpp.
        self.assertAlmostEqual(l1 * math.sin(hip) + l2 * math.sin(hip + knee), 0)
        self.assertAlmostEqual(l1 * math.cos(hip) + l2 * math.cos(hip + knee), height)
        self.assertGreater(knee * knee_sign, 0)

    def test_mini_link_builders_match_cadquery(self):
        for name in ("upper_link", "lower_link"):
            with self.subTest(part=name):
                (reference,) = calls(function(self.parts, name), "_link")
                (actual,) = calls(function(self.mini, name), "_link")
                self.assertEqual(ast.literal_eval(actual.args[1]), name)
                self.assertEqual(
                    [value(arg, self.mini_params) for arg in actual.args[2:]],
                    [value(arg, self.cad_params) for arg in reference.args],
                )
                self.assertEqual(
                    {kw.arg: ast.literal_eval(kw.value) for kw in actual.keywords},
                    {kw.arg: ast.literal_eval(kw.value) for kw in reference.keywords},
                )

    def test_large_nominal_geometry_matches_concept(self):
        concept = ROOT / "docs/LARGE_QUADRUPED.md"
        lo, hi = read_numbers(concept, r"\| Body length \| (\d+)\s*[-–]\s*(\d+) mm \|")
        l1, l2, height = read_numbers(
            concept, r"Nominal geometry used below: L1 = (\d+) mm, L2 = (\d+) mm,\s*"
            r"hip-pitch axis\s+height h = (\d+) mm",
        )
        offset, = read_numbers(concept, r"assuming the foot is (\d+) mm lateral")
        pc = read_numbers(concept, r"\| Size \| Within (\d+) x (\d+) x (\d+) mm \|")
        expected = {"BODY_L": (lo + hi) / 2, "L1": l1, "L2": l2,
                    "HIP_H_NOMINAL": height, "HIP_LAT_OFF": offset}
        expected.update(zip(("PC_L", "PC_W", "PC_H"), pc))
        self.assert_parameters(self.large_params, expected)

    def test_large_hip_plane_and_link_reach(self):
        params = {name: value(self.large_params[name], self.large_params)
                  for name in ("HIP_Y", "ABD_Y", "HIP_LAT_OFF", "HIP_X", "L1", "L2")}
        self.assertAlmostEqual(params["HIP_Y"], params["ABD_Y"] + params["HIP_LAT_OFF"])
        upper = function(self.large, "hip_pitch_link")
        lower = function(self.large, "knee_pitch_link")
        upper_holes = next(stmt for stmt in upper.body if isinstance(stmt, ast.For))
        (upper_bore,) = calls(upper_holes, "cut_hole_y")
        pivots = []
        for z in value(upper_holes.iter, self.large_params):
            scope = {**self.large_params, upper_holes.target.id: ast.Constant(z)}
            pivots.append(tuple(value(arg, scope) for arg in upper_bore.args[1:3]))
        self.assertEqual(pivots, [(params["HIP_X"], 0), (params["HIP_X"], -params["L1"])])
        (lower_bore,) = calls(lower, "cut_hole_y")
        self.assertEqual(
            tuple(value(arg, self.large_params) for arg in lower_bore.args[1:3]),
            (params["HIP_X"], -params["L1"]),
        )
        boxes = calls(lower, "add_box")
        self.assertEqual(len(boxes), 2)  # Link plate and foot pad share the foot datum.
        for box in boxes:
            self.assertAlmostEqual(value(box.args[3], self.large_params),
                                   -(params["L1"] + params["L2"]))


if __name__ == "__main__":
    unittest.main()
