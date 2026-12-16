#!/usr/bin/env python3
"""Regression tests for tools/make_large_concept_diagram.py.

Output is generated into a temporary directory and checked against values
read from the CAD parameter source and documented in docs/LARGE_QUADRUPED.md.
It is also compared with the tracked SVG. The tracked SVG, the generator, and
the CAD script are never modified.
"""
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools"
sys.path.insert(0, str(TOOLS))
import make_large_concept_diagram as gen  # noqa: E402

NS = "{http://www.w3.org/2000/svg}"
# Layout origins mirrored from side_view()/top_view(); they are drawing
# positions, not dimensions, so they stay fixed while the model changes.
SIDE_CX, SIDE_GROUND = 289.0, 458.0
TOP_CX, TOP_CY = 834.0, 318.0
SCALE_BAR_MM = 100
TOL = 1.1e-3  # SVG coordinates are printed with three decimals


def generate(path):
    """Run main() with OUTPUT redirected to path; restore the module global."""
    original = gen.OUTPUT
    gen.OUTPUT = Path(path)
    try:
        gen.main()
    finally:
        gen.OUTPUT = original


def texts(root):
    return [element.text or "" for element in root.iter(NS + "text")]


def of_class(root, tag, name):
    return root.findall(f".//{NS}{tag}[@class='{name}']")


def number(element, attribute):
    return float(element.get(attribute))


def points(element):
    return [tuple(map(float, pair.split(","))) for pair in element.get("points").split()]


def copy_inputs(destination):
    """Create the minimal tree the script expects when run as a command."""
    for relative in ("tools", "docs", "cad/fusion360/LargeQuadruped"):
        (destination / relative).mkdir(parents=True)
    shutil.copyfile(ROOT / "tools/make_large_concept_diagram.py",
                    destination / "tools/make_large_concept_diagram.py")
    shutil.copyfile(ROOT / "cad/fusion360/LargeQuadruped/LargeQuadruped.py",
                    destination / "cad/fusion360/LargeQuadruped/LargeQuadruped.py")


class ConceptDiagramTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._tmp = tempfile.TemporaryDirectory()
        cls.dir = Path(cls._tmp.name)
        cls.p = gen.read_parameters()
        cls.first = cls.dir / "first.svg"
        cls.second = cls.dir / "second.svg"
        generate(cls.first)
        generate(cls.second)
        cls.root = ET.parse(cls.first).getroot()

    @classmethod
    def tearDownClass(cls):
        cls._tmp.cleanup()

    def test_output_is_reproducible(self):
        self.assertEqual(self.first.read_bytes(), self.second.read_bytes())
        data = self.first.read_bytes()
        self.assertTrue(data.startswith(b"<?xml"))
        self.assertTrue(data.endswith(b"\n"))

    def test_committed_svg_matches_generator(self):
        committed = (ROOT / "docs/large_quadruped_concept.svg").read_bytes()
        self.assertEqual(
            committed, self.first.read_bytes(),
            "docs/large_quadruped_concept.svg is out of date; run "
            "python3 tools/make_large_concept_diagram.py")

    def test_valid_svg_structure(self):
        root = self.root
        self.assertEqual(root.tag, NS + "svg")
        self.assertEqual((root.get("width"), root.get("height")), ("1120", "580"))
        self.assertEqual(root.get("viewBox"), "0 0 1120 580")
        self.assertEqual(root.get("role"), "img")
        self.assertEqual(root.get("aria-labelledby"), "title description")
        self.assertEqual(root.find(NS + "title").get("id"), "title")
        self.assertEqual(root.find(NS + "desc").get("id"), "description")
        self.assertIn("大型四脚ロボット 構想図", root.find(NS + "title").text)
        self.assertTrue(root.find(NS + "desc").text)
        self.assertEqual(len(of_class(root, "rect", "panel")), 2)
        self.assertIn("側面図", texts(root))
        self.assertIn("上面図", texts(root))
        self.assertEqual(root.findall(".//" + NS + "script"), [])
        self.assertEqual(root.findall(".//" + NS + "image"), [])

    def test_documented_parameters_and_labels(self):
        p = self.p
        # Values documented in docs/LARGE_QUADRUPED.md sections 2 and 4.
        # Other parameter labels are built from p because the CAD source marks
        # the remaining dimensions as ESTIMATE.
        self.assertEqual(p["BODY_L"], 500.0)
        self.assertEqual(p["HIP_H_NOMINAL"], 300.0)
        self.assertEqual(p["L1"], 180.0)
        self.assertEqual(p["L2"], 200.0)
        self.assertEqual((p["PC_L"], p["PC_W"], p["PC_H"]), (160.0, 120.0, 60.0))

        labels = texts(self.root)
        expected = [
            f"胴体 {p['BODY_L']:g} mm 級",
            "股関節高",
            f"{p['HIP_H_NOMINAL']:g} mm",
            f"L1 {p['L1']:g} mm",
            f"L2 {p['L2']:g} mm",
            f"基準接地範囲 {2 * p['HIP_X']:g} × {2 * p['HIP_Y']:g} mm",
            f"胴体幅 {p['BODY_W']:g} mm",
            "搭載枠（長さ × 幅 × 高さ）  "
            f"PC {p['PC_L']:g} × {p['PC_W']:g} × {p['PC_H']:g} / "
            f"電池 {p['BAT_L']:g} × {p['BAT_W']:g} × {p['BAT_H']:g} mm",
            f"{SCALE_BAR_MM} mm（両図共通）",
        ]
        for text in expected:
            self.assertIn(text, labels)

    def test_side_view_geometry_from_parameters(self):
        p, scale = self.p, gen.SCALE
        hip = SIDE_GROUND - scale * p["HIP_H_NOMINAL"]
        left = SIDE_CX - scale * p["BODY_L"] / 2
        right = 2 * SIDE_CX - left
        half_gap = scale * p["BODY_GAP"] / 2
        plate = scale * p["PLATE_T"]

        body = of_class(self.root, "rect", "body")[0]
        self.assertAlmostEqual(number(body, "x"), left, delta=TOL)
        self.assertAlmostEqual(number(body, "width"), right - left, delta=TOL)
        self.assertAlmostEqual(number(body, "y"), hip - half_gap - plate, delta=TOL)
        self.assertAlmostEqual(number(body, "height"), 2 * (half_gap + plate), delta=TOL)

        hip_line = next((line for line in of_class(self.root, "line", "dim")
                         if number(line, "x1") == number(line, "x2") == 47.0),
                        None)
        self.assertIsNotNone(hip_line, "hip dimension line not found")
        self.assertAlmostEqual(number(hip_line, "y1"), hip, delta=TOL)
        self.assertAlmostEqual(number(hip_line, "y2"), SIDE_GROUND, delta=TOL)

        h, l1, l2 = p["HIP_H_NOMINAL"], p["L1"], p["L2"]
        knee_drop = (h * h + l1 * l1 - l2 * l2) / (2 * h)
        knee_back = (l1 * l1 - knee_drop * knee_drop) ** 0.5
        for key, style in (("PC", "pc"), ("BAT", "bat")):
            boxes = of_class(self.root, "rect", style)
            self.assertEqual(len(boxes), 2)
            box = boxes[0]
            width, height = scale * p[f"{key}_L"], scale * p[f"{key}_H"]
            x = SIDE_CX + scale * p[f"{key}_X"]
            self.assertAlmostEqual(number(box, "x"), x - width / 2, delta=TOL)
            self.assertAlmostEqual(number(box, "y"),
                                   hip + half_gap - height, delta=TOL)
            self.assertAlmostEqual(number(box, "width"), width, delta=TOL)
            self.assertAlmostEqual(number(box, "height"), height, delta=TOL)

        legs = of_class(self.root, "polyline", "leg")
        self.assertEqual(len(legs), 2)
        for leg, offset in zip(legs, (-p["HIP_X"], p["HIP_X"])):
            x = SIDE_CX + scale * offset
            expected = [(x, hip), (x - scale * knee_back, hip + scale * knee_drop),
                        (x, SIDE_GROUND)]
            for actual, wanted in zip(points(leg), expected):
                self.assertAlmostEqual(actual[0], wanted[0], delta=TOL)
                self.assertAlmostEqual(actual[1], wanted[1], delta=TOL)

    def test_top_view_geometry_from_parameters(self):
        p, scale = self.p, gen.SCALE
        half_x, half_y = scale * p["HIP_X"], scale * p["HIP_Y"]
        width, depth = scale * p["BODY_L"], scale * p["BODY_W"]

        footprint = of_class(self.root, "rect", "footprint")[0]
        self.assertAlmostEqual(number(footprint, "x"), TOP_CX - half_x, delta=TOL)
        self.assertAlmostEqual(number(footprint, "y"), TOP_CY - half_y, delta=TOL)
        self.assertAlmostEqual(number(footprint, "width"), 2 * half_x, delta=TOL)
        self.assertAlmostEqual(number(footprint, "height"), 2 * half_y, delta=TOL)

        body = of_class(self.root, "rect", "body")[1]
        self.assertAlmostEqual(number(body, "x"), TOP_CX - width / 2, delta=TOL)
        self.assertAlmostEqual(number(body, "y"), TOP_CY - depth / 2, delta=TOL)
        self.assertAlmostEqual(number(body, "width"), width, delta=TOL)
        self.assertAlmostEqual(number(body, "height"), depth, delta=TOL)

        for key, style in (("PC", "pc"), ("BAT", "bat")):
            boxes = of_class(self.root, "rect", style)
            self.assertEqual(len(boxes), 2)
            box = boxes[1]
            length, box_width = scale * p[f"{key}_L"], scale * p[f"{key}_W"]
            x = TOP_CX + scale * p[f"{key}_X"]
            self.assertAlmostEqual(number(box, "x"), x - length / 2, delta=TOL)
            self.assertAlmostEqual(number(box, "y"),
                                   TOP_CY - box_width / 2, delta=TOL)
            self.assertAlmostEqual(number(box, "width"), length, delta=TOL)
            self.assertAlmostEqual(number(box, "height"), box_width, delta=TOL)

        feet = {(number(circle, "cx"), number(circle, "cy"))
                for circle in of_class(self.root, "circle", "foot")}
        expected_feet = {(TOP_CX + sign_x * half_x, TOP_CY + sign_y * half_y)
                         for sign_x in (-1, 1) for sign_y in (-1, 1)}
        self.assertEqual(len(feet), 4)
        for actual, wanted in zip(sorted(feet), sorted(expected_feet)):
            self.assertAlmostEqual(actual[0], wanted[0], delta=TOL)
            self.assertAlmostEqual(actual[1], wanted[1], delta=TOL)

        axles = {(number(circle, "cx"), number(circle, "cy"))
                 for circle in of_class(self.root, "circle", "joint")}
        expected_axles = {(TOP_CX + sign_x * half_x,
                           TOP_CY + sign_y * scale * p["ABD_Y"])
                          for sign_x in (-1, 1) for sign_y in (-1, 1)}
        self.assertEqual(len(axles), 8)  # four side-view joints plus four axles
        for wanted in expected_axles:
            self.assertTrue(any(abs(actual[0] - wanted[0]) < TOL and
                                abs(actual[1] - wanted[1]) < TOL for actual in axles))

    def test_scale_bar_uses_common_scale(self):
        horizontal = [line for line in of_class(self.root, "line", "scale")
                      if line.get("y1") == line.get("y2")]
        self.assertEqual(len(horizontal), 1)
        bar = horizontal[0]
        self.assertAlmostEqual(number(bar, "x1"), 26.0, delta=TOL)
        self.assertAlmostEqual(number(bar, "x2"), 26.0 + SCALE_BAR_MM * gen.SCALE,
                               delta=TOL)

    def test_cli_writes_default_output(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            copy_inputs(root)
            result = subprocess.run(
                [sys.executable, str(root / "tools/make_large_concept_diagram.py")],
                cwd=root, capture_output=True, text=True, timeout=60)
            output = root / "docs/large_quadruped_concept.svg"
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertTrue(output.is_file())
            self.assertEqual(ET.parse(output).getroot().tag, NS + "svg")

    def test_unwritable_output_fails_without_clobbering(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            copy_inputs(root)
            blocked = root / "docs"
            blocked.rmdir()
            blocked.write_text("not a directory")
            result = subprocess.run(
                [sys.executable, str(root / "tools/make_large_concept_diagram.py")],
                cwd=root, capture_output=True, text=True, timeout=60)
            self.assertNotEqual(result.returncode, 0)
            self.assertTrue(result.stderr)
            self.assertEqual(blocked.read_text(), "not a directory")


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1] + ["-v"])
