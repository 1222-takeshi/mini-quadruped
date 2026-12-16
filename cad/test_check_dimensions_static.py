"""Check the dimension contract from source using only the standard library.

The tests read parameters, primitive size expressions and checker control
flow. CAD modules are never imported and geometry is never evaluated.
"""

import ast
import re
import unittest
from pathlib import Path

CAD = Path(__file__).resolve().parent
ROOT = CAD.parent
PART_NAMES = ("deck", "servo_bracket", "upper_link", "lower_link", "spacer", "servo_dummy")
LINK_LENGTHS = {"upper_link": "L1", "lower_link": "L2"}


def read_tree(name):
    path = CAD / name
    return ast.parse(path.read_bytes(), filename=str(path))


def assignments(body, name):
    return (stmt.value for stmt in statements(body, ast.Assign)
            if any(isinstance(target, ast.Name) and target.id == name for target in stmt.targets))


def assigned(body, name):
    return single(assignments(body, name), f"assignment to {name}")


def single(nodes, description):
    matches = list(nodes)
    if len(matches) != 1:
        raise AssertionError(f"Expected one {description}, found {len(matches)}")
    return matches[0]


def statements(body, kind):
    return [stmt for stmt in body if isinstance(stmt, kind)]


def read_number(path, pattern):
    source = (ROOT / path).read_text(encoding="utf-8")
    return float(single(re.findall(pattern, source, re.MULTILINE), f"{pattern} in {path}"))


class DimensionContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.parts = read_tree("make_parts.py")
        cls.checker = read_tree("check_dimensions.py")
        cls.builders = {stmt.name: stmt.body for stmt in statements(cls.parts.body, ast.FunctionDef)}

    def assert_expression(self, node, expected):
        self.assertEqual(ast.unparse(node), ast.unparse(ast.parse(expected, mode="eval").body))

    def predicate(self, body):
        call = single(
            (stmt.value for stmt in statements(body, ast.Expr)
             if isinstance(stmt.value, ast.Call) and isinstance(stmt.value.func, ast.Name)
             and stmt.value.func.id == "check"),
            "direct check() call",
        )
        return call.args[0]

    def method_call(self, tree, method):
        return single(
            (node for node in ast.walk(tree) if isinstance(node, ast.Call)
             and isinstance(node.func, ast.Attribute) and node.func.attr == method),
            f"{method}() call",
        )

    def assert_method_args(self, tree, method, expected):
        call = self.method_call(tree, method)
        self.assertEqual(tuple(ast.unparse(arg) for arg in call.args), expected)

    def test_part_registry_contains_each_builder_once(self):
        registry = assigned(self.parts.body, "PARTS")
        self.assertIsInstance(registry, ast.Dict)
        self.assertCountEqual(
            [(ast.literal_eval(key), ast.unparse(value))
             for key, value in zip(registry.keys, registry.values)],
            [(name, name) for name in PART_NAMES],
        )
        self.assertTrue(set(PART_NAMES) <= self.builders.keys())

    def test_link_length_check_matches_cpp_defaults(self):
        expected = {}
        for name in LINK_LENGTHS.values():
            with self.subTest(constant=name):
                length = read_number("software/leg_ik.hpp",
                                     rf"^\s*double {name.lower()}\s*=\s*([\d.]+)\s*;")
                self.assertEqual(ast.literal_eval(assigned(self.parts.body, name)), length)
                expected[name] = length
        self.assert_expression(
            self.predicate(self.checker.body),
            " and ".join(f"mp.{name} == {length!r}" for name, length in expected.items()),
        )

    def test_build_limit_covers_all_parts_and_axes_inclusively(self):
        limit = read_number("docs/FRAME_DESIGN.md",
                            r"^\| CAD design limit per part \| ([\d.]+) mm per side\b")
        self.assertEqual(ast.literal_eval(assigned(self.parts.body, "BUILD_MAX")), limit)

        size_check, _ = statements(self.checker.body, ast.For)
        self.assert_expression(size_check.target, "(name, fn)")
        self.assert_expression(size_check.iter, "mp.PARTS.items()")
        self.assert_expression(assigned(size_check.body, "bb"), "fn().val().BoundingBox()")
        self.assert_expression(assigned(size_check.body, "m"), "max(bb.xlen, bb.ylen, bb.zlen)")
        self.assert_expression(self.predicate(size_check.body), "m <= mp.BUILD_MAX")

    def test_link_span_checks_use_each_links_own_axis_distance(self):
        _, span_check = statements(self.checker.body, ast.For)
        self.assert_expression(span_check.target, "(name, ln)")
        pairs = ", ".join(f"({name!r}, mp.{length})" for name, length in LINK_LENGTHS.items())
        self.assert_expression(span_check.iter, f"({pairs})")
        self.assert_expression(assigned(span_check.body, "bb"), "mp.PARTS[name]().val().BoundingBox()")
        self.assert_expression(self.predicate(span_check.body), "bb.zlen > ln")

    def test_deck_spacer_and_servo_body_use_named_dimensions(self):
        for part, binding, method, dimensions in (
            ("deck", "p", "box", ("DECK_L", "DECK_W", "DECK_T")),
            ("spacer", "p", "extrude", ("DECK_GAP",)),
            ("servo_dummy", "body", "box", ("SERVO_L", "SERVO_H", "SERVO_W")),
        ):
            with self.subTest(part=part):
                self.assert_method_args(assigned(self.builders[part], binding), method, dimensions)

    def test_bracket_stock_and_pocket_follow_servo_dimensions(self):
        body = self.builders["servo_bracket"]
        stock = next(assignments(body, "p"))
        self.assert_method_args(stock, "box", ("bw", "bd", "bh"))
        pocket = tuple(f"SERVO_{axis} + 2 * POCKET_CLEAR" for axis in ("L", "H", "W"))
        self.assert_method_args(assigned(body, "pocket"), "box", pocket)
        # The open back leaves one wall along y and two each along x and z.
        walls = ("2 * WALL", "WALL", "2 * WALL")
        for name, opening, thickness in zip(("bw", "bd", "bh"), pocket, walls):
            with self.subTest(dimension=name):
                self.assert_expression(assigned(body, name), f"{opening} + {thickness}")

    def test_link_plate_and_bores_use_axis_distance(self):
        for name, length in LINK_LENGTHS.items():
            with self.subTest(part=name):
                returned = single(statements(self.builders[name], ast.Return), f"return in {name}")
                self.assert_expression(returned.value.func, "_link")
                self.assert_expression(returned.value.args[0], length)
        body = self.builders["_link"]
        self.assert_expression(assigned(body, "total"), "length + extra_top + extra_bot")
        plate = assigned(body, "p")
        # Only the z dimension encodes the axis span here.
        self.assert_expression(self.method_call(plate, "box").args[2], "total")
        bores = single(statements(body, ast.For), "link bore loop")
        self.assert_expression(bores.target, "z")
        self.assert_expression(bores.iter, "(0.0, -length)")
        cut = assigned(bores.body, "p")
        offset, = self.method_call(cut, "translate").args
        self.assert_expression(offset.elts[2], "z")

    def test_failed_predicates_are_counted_and_set_exit_status(self):
        self.assert_expression(assigned(self.checker.body, "fail"), "0")
        reporter = single(
            (stmt for stmt in statements(self.checker.body, ast.FunctionDef) if stmt.name == "check"),
            "check() definition",
        )
        self.assertEqual([ast.unparse(stmt) for stmt in statements(reporter.body, ast.Global)],
                         ["global fail"])
        failure = single(statements(reporter.body, ast.If), "failure guard in check()")
        self.assert_expression(failure.test, "not ok")
        self.assertEqual([ast.unparse(stmt) for stmt in failure.body], ["fail += 1"])
        self.assertEqual(failure.orelse, [])
        self.assert_expression(self.checker.body[-1].value, "sys.exit(1 if fail else 0)")


if __name__ == "__main__":
    unittest.main()
