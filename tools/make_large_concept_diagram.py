#!/usr/bin/env python3
"""Generate the large quadruped concept SVG with standard-library Python."""

import ast
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "cad/fusion360/LargeQuadruped/LargeQuadruped.py"
OUTPUT = ROOT / "docs/large_quadruped_concept.svg"
SCALE = 0.72  # SVG units per mm in both views


def read_parameters():
    """Read numeric assignments without importing the Fusion 360 API."""
    values = {}
    for assignment in ast.parse(SOURCE.read_text(encoding="utf-8")).body:
        if not isinstance(assignment, ast.Assign):
            continue
        (target,) = assignment.targets
        value = assignment.value
        if isinstance(value, ast.BinOp) and isinstance(value.op, ast.Add):
            value = ast.Constant(values[value.left.id] + values[value.right.id])
        if isinstance(target, ast.Tuple) and isinstance(value, ast.Tuple):
            if len(target.elts) != len(value.elts):
                raise ValueError("Parameter tuple assignment has mismatched lengths")
            for name, number in zip(target.elts, value.elts):
                values[name.id] = ast.literal_eval(number)
        elif isinstance(target, ast.Name) and isinstance(value, (ast.Constant, ast.UnaryOp)):
            number = ast.literal_eval(value)
            if type(number) in (float, int):
                values[target.id] = number
    return values


def add(parent, tag, **attributes):
    return ET.SubElement(parent, tag, {
        key.replace("_", "-"): f"{value:.3f}" if isinstance(value, float) else str(value)
        for key, value in attributes.items()
    })


def label(parent, x, y, text, style="label", anchor="start"):
    add(parent, "text", x=x, y=y, text_anchor=anchor, **{"class": style}).text = text


def line(parent, x1, y1, x2, y2, style):
    add(parent, "line", x1=x1, y1=y1, x2=x2, y2=y2, **{"class": style})


def rect(parent, x, y, width, height, style):
    add(parent, "rect", x=x, y=y, width=width, height=height, **{"class": style})


def diagram(p):
    svg = ET.Element("svg", {
        "xmlns": "http://www.w3.org/2000/svg",
        "width": "1120", "height": "580", "viewBox": "0 0 1120 580",
        "role": "img", "aria-labelledby": "title description",
    })
    add(svg, "title", id="title").text = "大型四脚ロボット 構想図"
    add(svg, "desc", id="description").text = (
        "膝を後方に曲げた側面図と、股関節軸と基準接地点を示す上面図。"
        "寸法と搭載枠は構想段階の概算。"
    )
    add(svg, "style").text = """
      svg { font-family: 'Noto Sans CJK JP', 'Yu Gothic', sans-serif; }
      text { fill: #12283a; font-size: 15px; }
      .title { font-size: 32px; font-weight: 700; }
      .note { fill: #843518; font-size: 16px; font-weight: 700; }
      .heading { font-size: 21px; font-weight: 700; }
      .small { font-size: 13px; }
      .panel { fill: #fff; }
      .body { fill: #e5edf2; stroke: #536b7b; stroke-width: 2; }
      .plate { fill: #536b7b; }
      .pc { fill: #bcdee9; stroke: #2a697d; }
      .bat { fill: #f5ddad; stroke: #89601f; }
      .leg { fill: none; stroke: #176783; stroke-width: 9; stroke-linecap: round; stroke-linejoin: round; }
      .joint { fill: white; stroke: #176783; stroke-width: 2.5; }
      .foot { fill: #176783; }
      .footprint { fill: #eff8fb; stroke: #176783; stroke-width: 1.5; stroke-dasharray: 6 4; }
      .axis { stroke: #7b909f; stroke-dasharray: 4 4; }
      .dim, .ground { stroke: #536b7b; }
      .ground { stroke-width: 2; }
      .scale { stroke: #12283a; stroke-width: 2; }
    """
    add(svg, "rect", x=0, y=0, width=svg.attrib["width"], height=svg.attrib["height"], fill="#eef3f6")
    rect(svg, 24, 107, 524, 407, "panel")
    rect(svg, 572, 107, 524, 407, "panel")
    label(svg, 24, 48, "大型四脚ロボット 構想図", "title")
    label(svg, 24, 81, "構想段階・寸法と搭載枠は概算・製作不可", "note")
    label(svg, 45, 141, "側面図", "heading")
    label(svg, 593, 141, "上面図", "heading")
    for x in (521, 1069):
        label(svg, x, 141, "前方 →", anchor="end")

    side_view(svg, p)
    top_view(svg, p)

    scale_length = 100
    start = 26
    end = start + scale_length * SCALE
    line(svg, start, 551, end, 551, "scale")
    for x in (start, end):
        line(svg, x, 546, x, 556, "scale")
    label(svg, end + 12, 556, f"{scale_length} mm（両図共通）", "small")
    return svg


def side_view(svg, p):
    cx, ground = 289, 458
    hip = ground - SCALE * p["HIP_H_NOMINAL"]
    left = cx - SCALE * p["BODY_L"] / 2
    right = 2 * cx - left
    half_gap = SCALE * p["BODY_GAP"] / 2
    plate = SCALE * p["PLATE_T"]
    line(svg, left, 171, right, 171, "dim")
    for x in (left, right):
        line(svg, x, 166, x, 177, "dim")
    label(svg, cx, 164, f"胴体 {p['BODY_L']:g} mm 級", anchor="middle")

    # Feet sit directly below the pitch axes. Intersect the two link radii
    # to place each knee behind its hip at the nominal standing height.
    h, l1, l2 = (p[key] for key in ("HIP_H_NOMINAL", "L1", "L2"))
    knee_drop = (h * h + l1 * l1 - l2 * l2) / (2 * h)
    knee_back = (l1 * l1 - knee_drop * knee_drop) ** 0.5
    line(svg, 99, ground, 516, ground, "ground")
    line(svg, 47, hip, 47, ground, "dim")
    for y in (hip, ground):
        line(svg, 42, y, 52, y, "dim")
    label(svg, 64, 388, "股関節高", "small", "middle")
    label(svg, 64, 407, f"{h:g} mm", "small", "middle")
    rect(svg, left, hip - half_gap - plate, right - left, 2 * (half_gap + plate), "body")
    for y in (hip - half_gap - plate, hip + half_gap):
        rect(svg, left, y, right - left, plate, "plate")
    for key, style, name in (("PC", "pc", "PC"), ("BAT", "bat", "電池")):
        x = cx + SCALE * p[f"{key}_X"]
        width = SCALE * p[f"{key}_L"]
        height = SCALE * p[f"{key}_H"]
        rect(svg, x - width / 2, hip + half_gap - height, width, height, style)
        label(svg, x, hip + half_gap - height / 2 + 5, name, "small", "middle")

    for offset in (-p["HIP_X"], p["HIP_X"]):
        x = cx + SCALE * offset
        kx, ky = x - SCALE * knee_back, hip + SCALE * knee_drop
        add(svg, "polyline", points=f"{x:.3f},{hip:.3f} {kx:.3f},{ky:.3f} {x:.3f},{ground}",
            **{"class": "leg"})
        for joint_x, joint_y in ((x, hip), (kx, ky)):
            add(svg, "circle", cx=joint_x, cy=joint_y, r=5, **{"class": "joint"})
    label(svg, 410, 296, f"L1 {l1:g} mm")
    label(svg, 410, 399, f"L2 {l2:g} mm")
    label(svg, 226, 356, "膝は後方へ", "small")
    label(svg, 105, 484, "基準立位（足先は股関節ピッチ軸の真下）", "small")


def top_view(svg, p):
    cx, cy = 834, 318
    half_x, half_y = (SCALE * p[key] for key in ("HIP_X", "HIP_Y"))
    width, depth = (SCALE * p[key] for key in ("BODY_L", "BODY_W"))
    rect(svg, cx - half_x, cy - half_y, 2 * half_x, 2 * half_y, "footprint")
    rect(svg, cx - width / 2, cy - depth / 2, width, depth, "body")
    line(svg, cx - width / 2, cy, cx + width / 2, cy, "axis")
    line(svg, cx, cy - half_y, cx, cy + half_y, "axis")
    for prefix, style, name in (("PC", "pc", "PC"), ("BAT", "bat", "電池")):
        x = cx + SCALE * p[f"{prefix}_X"]
        length, width = (SCALE * p[f"{prefix}_{axis}"] for axis in ("L", "W"))
        rect(svg, x - length / 2, cy - width / 2, length, width, style)
        label(svg, x, cy + 5, name, "small", "middle")
    for x in (cx - half_x, cx + half_x):
        for sign in (-1, 1):
            axle = cy + sign * SCALE * p["ABD_Y"]
            foot = cy + sign * half_y
            line(svg, x, axle, x, foot, "dim")
            add(svg, "circle", cx=x, cy=axle, r=4, **{"class": "joint"})
            add(svg, "circle", cx=x, cy=foot, r=5, **{"class": "foot"})

    label(svg, cx, 174, f"基準接地範囲 {2 * p['HIP_X']:g} × {2 * p['HIP_Y']:g} mm",
          anchor="middle")
    label(svg, cx, 220, f"胴体幅 {p['BODY_W']:g} mm", "small", "middle")
    label(svg, 593, 472, f"○ 外転軸  ● ピッチ軸・接地点  （中心から X ±{p['HIP_X']:g} / Y ±{p['HIP_Y']:g} mm）",
          "small")
    volumes = [" × ".join(f"{p[f'{prefix}_{axis}']:g}" for axis in ("L", "W", "H"))
               for prefix in ("PC", "BAT")]
    label(svg, 593, 495, f"搭載枠（長さ × 幅 × 高さ）  PC {volumes[0]} / 電池 {volumes[1]} mm", "small")


def main():
    svg = diagram(read_parameters())
    ET.indent(svg)
    data = ET.tostring(svg, encoding="utf-8", xml_declaration=True) + b"\n"
    ET.fromstring(data)
    OUTPUT.write_bytes(data)


if __name__ == "__main__":
    main()
