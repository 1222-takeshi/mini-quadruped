# Fusion 360 frame script

`MiniQuadruped/MiniQuadruped.py` is a port of the CadQuery frame model
(`cad/make_parts.py`). It builds each part as its own component from
sketches and extrudes, so the timeline stays editable. It has **not yet
been run on a real Fusion 360 install**; if it fails, record the message.

## How to run

1. In Fusion 360 open Utilities -> Scripts and Add-Ins.
2. Add the `cad/fusion360/MiniQuadruped` folder as a script.
3. Run it. The robot appears assembled (see below). The original
   components sit around the origin, overlap and are hidden; toggle
   visibility to inspect them one at a time.

## Assembly view

After building the parts, the script adds occurrences placed as in
`cad/assembly_check.py`: 2 decks, 4 spacers, 8 servo brackets (hip and
knee), 4 upper and 4 lower links, in the neutral stance (foot 95 mm
directly below each hip axis; hip -33.5 deg, knee +60.8 deg). Servos and
board reference blocks are not placed. Right-side brackets are rotated
180 deg about X, which matches the mirrored shape because the bracket is
symmetric top to bottom. The hidden originals still exist, so do not
count occurrences as print quantities; use the table below.

## Components

| Component | Quantity to make | Notes |
|---|---|---|
| `deck` | 2 | Top and bottom share one design |
| `servo_bracket` | 8 | Left/right sides are mirrored in `cad/assembly_check.py`; mirror 4 when printing |
| `upper_link` | 4 | |
| `lower_link` | 4 | With foot pad |
| `spacer` | 4 | |
| `mg90s_ref`, `pca9685_ref`, `nano_ref` | - | Placement references, not printed |

## Parameters

Units are mm. These names and values mirror `cad/make_parts.py`:
`L1`, `L2`, `SERVO_L`, `SERVO_W`, `SERVO_H`, `POCKET_CLEAR`,
`SHAFT_OFF_X`, `DECK_L`, `DECK_W`, `DECK_T`, `DECK_GAP`, `HIP_X`,
`HIP_Y`, `WALL`. `BUILD_MAX` (140) appears only as a comment. Hole sizes
and link widths are literals in both files.

`PCA_L`, `PCA_W`, `NANO_L`, `NANO_W` (board outlines from
`docs/FRAME_DESIGN.md`) and `BOARD_T` are used only by the reference
blocks. The Nano position is a placeholder.

MG90S and board dimensions are **assumed** until measured on arrival.
Change both files together: `cad/apply_measurements.py` updates
`make_parts.py` only, so copy the new values into this script by hand.

## Differences from the current CadQuery solids

Hole positions and diameters match the code in `make_parts.py`, but the
solids it currently produces (measured with CadQuery 2.8.0) differ:

| Feature | CadQuery solid today | Committed Fusion 360 exports (STEP and STL) | This script |
|---|---|---|---|
| Link pivot holes (`upper_link` and `lower_link`) | Missing (cutters do not touch the plate) | Missing. Drill after printing, as with the CadQuery links. | Cuts through holes that a re-export would include. |
| Deck holes | Blind, 0.5 mm floor left | Through holes | Through holes |
| Bracket shaft hole | Blind, 2 mm front skin left | Through hole | Through hole |
| Spacer hole | Through hole | Through hole | Through hole |

Both versions share one open issue: the `servo_bracket` pocket reaches
x = -16.7 while the block ends at x = -14.8, so the -X wall is open.
Resolve these in `make_parts.py` before printing from its output.

## Owned parts basis

- MG90S x8 + 2 spares: pending group order.
- Arduino Nano (clone) and PCA9685: from the inventory ledger
  (ownership confirmed per user decision 2026-12-02).
- 2S Li-Ion + UBEC: already the fixed power design.

## Fabrication

- Print first: Adventurer 3 build volume is 150 mm per side; the design
  limit per part is 140 mm.
- If not printed, the flat decks suit low-cost laser cutting in 3 mm
  acrylic or similar. Links and brackets stay printed.

## STEP/STL exports

Files in `cad/fusion360/exports/` were generated from the CadQuery model
with identical parameters and added separately. See the table above for
the hole geometry in the committed files.
`*.step` and `*.stl` are git-ignored, so adding them needs `git add -f`.
