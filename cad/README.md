# CAD

Parametric frame parts (issue #1), generated with CadQuery.
Design inputs and the v0/v1 revision plan: `docs/FRAME_DESIGN.md`.

## Pre-print summary

From the repository root, run:

```sh
python3 tools/cad_preprint_summary.py
python3 tools/cad_preprint_summary.py --dir path/to/session1_record
```

The read-only summary uses the assembly print list, CAD constants and optional
Session 1 records. It shows which CAD inputs have measurements and which
reviews and commands are still needed. A match with a CAD constant only
compares the numbers. The summary needs no CadQuery and exit status 0 means
the report was generated. Use [Session 1](../docs/SESSION1.md) for the arrival
checks and full measurement review.

## Setup and use

```sh
uv venv --python 3.11 cad/.venv
uv pip install --python cad/.venv/bin/python cadquery   # 2.8.0 verified
cad/.venv/bin/python cad/check_dimensions.py   # dimension checks
cad/.venv/bin/python cad/assembly_check.py     # assembly + interference sweep
cad/.venv/bin/python cad/make_parts.py         # STEP/STL into cad/out/
```

`cad/out/`, `*.stl`, and `*.step` are git-ignored; the generator
script is the source of truth. v0 uses ASSUMED MG90S dimensions -
do not print v0 for final assembly; v1 follows the measurements
listed in `docs/FRAME_DESIGN.md`.

Note on holes: in the current CadQuery STL/STEP output from
`cad/make_parts.py`, the link pivot holes are absent, the deck holes
have a 0.5 mm bottom, and the servo bracket pivot hole keeps a 2 mm
front wall, so parts printed from the CadQuery output need those holes
opened by drilling.

The committed [Fusion 360 exports](fusion360/exports/) for `upper_link`
and `lower_link` lack pivot holes in both STEP and STL. Drill the pivot
holes after printing, just as with the CadQuery links. The deck, servo
bracket, and spacer exports have through-holes. The current
[Fusion 360 script](fusion360/MiniQuadruped/MiniQuadruped.py) cuts the link
pivot holes, so re-exporting from it would include them.
