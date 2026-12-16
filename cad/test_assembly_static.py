"""Guard assembly sweep wiring from source with Python's standard library.

The tests parse CAD source and check placement expressions, pair selection,
and failure propagation. They do not import or run the assembly script.
"""

import ast
import unittest
from textwrap import dedent

from test_check_dimensions_static import single, statements
from test_fusion_static_consistency import CAD, ROOT, bindings, calls, function, parse, read_numbers


class AssemblyStaticTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tree = parse(CAD / "assembly_check.py")
        cls.params = bindings(cls.tree.body)
        cls.sweep = single(
            (loop for loop in statements(cls.tree.body, ast.For)
             if ast.unparse(loop.target) == "step"),
            "top-level pose sweep",
        )

    def assert_expression(self, node, source):
        self.assertEqual(ast.unparse(node), ast.unparse(ast.parse(source, mode="eval").body))

    def assert_block(self, body, source):
        actual = ast.unparse(ast.Module(body=body, type_ignores=[]))
        self.assertEqual(actual, ast.unparse(ast.parse(dedent(source))))

    def assert_bindings(self, actual, expected):
        for name, source in expected.items():
            with self.subTest(binding=name):
                self.assert_expression(actual[name], source)

    def test_sweep_samples_sixteen_poses_and_places_each_leg(self):
        self.assertEqual(ast.literal_eval(self.params["pose_count"]), 16)
        self.assert_expression(self.sweep.iter, "range(pose_count)")
        self.assert_bindings(bindings(self.sweep.body), {"base": "step / pose_count", "legs": "[]"})
        placement, _ = statements(self.sweep.body, ast.For)
        self.assert_expression(placement.target, "j")
        self.assert_expression(placement.iter, "range(4)")
        self.assert_block(placement.body[:4], """
            x, z = foot_xz(base + PHASE[j])
            a1, a2 = ik(x, z)
            parts, foot = build_leg(j, a1, a2)
            legs.append(parts)
        """)

    def test_trot_inputs_follow_cpp_defaults_in_leg_order(self):
        gait = ROOT / "software/gait.hpp"
        signs = {"FL": (1, 1), "FR": (1, -1), "RL": (-1, 1), "RR": (-1, -1)}
        indices = read_numbers(
            gait, r"enum class Leg\s*:\s*int\s*\{\s*FL\s*=\s*(\d+)\s*,\s*FR\s*=\s*(\d+)\s*,"
                  r"\s*RL\s*=\s*(\d+)\s*,\s*RR\s*=\s*(\d+)\s*\}",
        )
        self.assertCountEqual(indices, range(4))
        leg_signs = ast.literal_eval(self.params["LEGS"])
        self.assertEqual(len(leg_signs), len(signs))
        for (leg, expected), index in zip(signs.items(), indices):
            with self.subTest(leg=leg):
                self.assertEqual(leg_signs[int(index)], expected)

        offsets = read_numbers(
            gait, r"\bphase_offset\s*=\s*\{\s*([\d.]+)\s*,\s*([\d.]+)\s*,"
                  r"\s*([\d.]+)\s*,\s*([\d.]+)\s*\}",
        )
        self.assertEqual(tuple(ast.literal_eval(self.params["PHASE"])), offsets)
        for cad, cpp in (("HIP_H", "hip_height"), ("STRIDE", "stride"),
                         ("STEP_H", "step_height"), ("DUTY", "duty")):
            with self.subTest(parameter=cad):
                expected, = read_numbers(gait, rf"\bdouble\s+{cpp}\s*=\s*([\d.]+)\s*;")
                self.assertEqual(ast.literal_eval(self.params[cad]), expected)

    def test_leg_placement_derives_axes_and_tip_from_part_geometry(self):
        self.assert_bindings(self.params, {name: f"mp.{name}"
                                          for name in ("HIP_X", "HIP_Y", "L1", "L2")})
        builder = function(self.tree, "build_leg")
        self.assert_block(builder.body[:1], "xs, ys = LEGS[leg_idx]")
        self.assert_bindings(bindings(builder.body), {
            "hip": "(xs * HIP_X, ys * HIP_Y, HIP_Z)",
            "mirror": "ys < 0",
            "ly": "ys * (HIP_Y + LINK_Y_OFF)",
            "knee": "(hip[0] + L1 * math.sin(a1), ly, hip[2] - L1 * math.cos(a1))",
            "foot": "(knee[0] + L2 * math.sin(a1 + a2), ly, "
                    "knee[2] - L2 * math.cos(a1 + a2))",
        })
        part_placements = [
            (ast.literal_eval(target.slice), stmt.value)
            for stmt in statements(builder.body, ast.Assign)
            for target in stmt.targets
            if isinstance(target, ast.Subscript) and ast.unparse(target.value) == "parts"
        ]
        expected = {
            "hip_bracket": "place(mp.servo_bracket().val(), mirror, hip)",
            "hip_servo": "place(mp.servo_dummy().val(), mirror, hip)",
            "upper": "upper.translate(cq.Vector(hip[0], 0, hip[2]))",
            "knee_bracket": "kb.translate(cq.Vector(knee[0], ys * HIP_Y, knee[2]))",
            "knee_servo": "ks.translate(cq.Vector(knee[0], ys * HIP_Y, knee[2]))",
            "lower": "lower.translate(cq.Vector(knee[0], 0, knee[2]))",
        }
        self.assertCountEqual([name for name, _ in part_placements], expected.keys())
        self.assert_bindings(dict(part_placements), expected)
        for link, angle in (("upper", "a1"), ("lower", "a1 + a2")):
            with self.subTest(link=link):
                writes = [stmt for stmt in statements(builder.body, ast.Assign)
                          if any(isinstance(target, ast.Name) and target.id == link
                                 for target in stmt.targets)]
                self.assert_block(writes, f"""
                    {link} = mp.{link}_link().val().translate(cq.Vector(0, ly, 0))
                    {link} = rot_y({link}, (0, ly, 0), -math.degrees({angle}))
                """)
        self.assert_block(builder.body[-1:], "return parts, foot")

    def test_placement_check_uses_x_z_error_at_first_pose(self):
        placement, _ = statements(self.sweep.body, ast.For)
        self.assert_block(placement.body[4:5], "xs, ys = LEGS[j]")
        self.assert_bindings(bindings(placement.body), {
            "expect": "(xs * HIP_X + x, foot[1], HIP_Z - z)",
            "err": "max(abs(foot[0] - expect[0]), abs(foot[2] - expect[2]))",
        })
        first_pose = single(statements(placement.body, ast.If), "first-pose guard")
        self.assert_expression(first_pose.test, "step == 0")
        self.assertEqual(first_pose.orelse, [])
        self.assertEqual(len(calls(placement, "check")), 1)
        report = single(first_pose.body, "foot placement report").value
        self.assert_expression(report.func, "check")
        self.assert_expression(report.args[0], "err < 1.0")

    def test_checked_pairs_and_volume_threshold(self):
        decks = self.params["decks"]
        self.assertEqual({ast.literal_eval(key) for key in decks.keys}, {"deck_top", "deck_bottom"})
        _, pair_scan = statements(self.sweep.body, ast.For)
        self.assert_expression(pair_scan.target, "j")
        self.assert_expression(pair_scan.iter, "range(4)")
        outer_parts = single(pair_scan.body, "outer part loop")
        self.assert_expression(outer_parts.target, "(pname, part)")
        self.assert_expression(outer_parts.iter, "legs[j].items()")

        # Fixed hip parts can still appear as the other leg's second operand.
        skip_hip, deck_pairs, other_legs = outer_parts.body
        self.assert_block([skip_hip], """
            if pname in ("hip_bracket", "hip_servo"):
                continue
        """)
        self.assert_expression(deck_pairs.target, "(dname, deck)")
        self.assert_expression(deck_pairs.iter, "decks.items()")
        self.assert_expression(other_legs.target, "k")
        self.assert_expression(other_legs.iter, "range(4)")
        skip_self, leg_pairs = other_legs.body
        self.assert_block([skip_self], """
            if k == j:
                continue
        """)
        self.assert_expression(leg_pairs.target, "(pname2, part2)")
        self.assert_expression(leg_pairs.iter, "legs[k].items()")
        self.assertEqual(len(calls(self.tree, "volume_intersect")), 2)
        for loop, second in ((deck_pairs, "deck"), (leg_pairs, "part2")):
            with self.subTest(second_operand=second):
                volume, exceeds_limit = loop.body
                self.assert_block([volume], f"v = volume_intersect(part, {second})")
                self.assert_expression(exceeds_limit.test, "v > 1.0")
                self.assertEqual(exceeds_limit.orelse, [])
                self.assertTrue(any(
                    isinstance(target, ast.Subscript) and ast.unparse(target.value) == "worst"
                    for stmt in statements(exceeds_limit.body, ast.Assign) for target in stmt.targets
                ))

    def test_reported_failures_set_exit_status(self):
        self.assert_bindings(self.params, {"fail": "0", "worst": "{}"})
        reporter = function(self.tree, "check")
        self.assert_block(statements(reporter.body, ast.Global), "global fail")
        failure = single(statements(reporter.body, ast.If), "failure guard in check()")
        self.assert_block([failure], """
            if not ok:
                fail += 1
        """)
        _, interference_reports = statements(self.tree.body, ast.For)
        self.assert_expression(interference_reports.iter, "sorted(worst.items(), key=str)")
        report = single(interference_reports.body, "interference report").value
        self.assert_expression(report.func, "check")
        self.assert_expression(report.args[0], "False")
        summary = single(
            (stmt.value for stmt in statements(self.tree.body, ast.Expr)
             if stmt.value in calls(self.tree, "check")),
            "top-level summary check",
        )
        self.assert_expression(summary.args[0], "not worst")
        self.assert_block(self.tree.body[-1:], "sys.exit(1 if fail else 0)")


if __name__ == "__main__":
    unittest.main()
