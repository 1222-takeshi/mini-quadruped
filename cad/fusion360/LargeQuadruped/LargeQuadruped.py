# -*- coding: utf-8 -*-
"""
Large quadruped rough-design envelope script (Fusion 360) — issue #65.

STATUS: Concept-stage rough design. Geometry envelopes only.
Dimensions are taken from docs/LARGE_QUADRUPED.md (concept draft; values
marked ESTIMATE are rough placeholders with no part selected or measured).
NOT FOR FABRICATION — do not print, cut, or order parts from this output.

How to run:
  In Fusion 360 open Utilities -> Scripts and Add-Ins, add this folder
  (LargeQuadruped) as a script, and run it. Each envelope is built as its
  own component from sketches and extrudes so the timeline stays editable.
  Components whose names end in _ref are placement/volume envelopes only.

Units:
  Parameters at the top are in mm (converted internally to cm for the
  Fusion 360 API). Components are placed in a rough front-left assembled
  layout (one 3DOF leg at +X/+Y plus top/bottom body plates and internal
  _ref blocks); mirror/pattern the leg envelopes for the other 3 corners.

Note:
  This script has not yet been run on a real Fusion 360 install; if it
  raises an error, record the message so it can be fixed.
"""
import traceback

import adsk.core
import adsk.fusion

# ---------------- Parameters (mm) : docs/LARGE_QUADRUPED.md ----------------
# Body envelope (section 2: 450-550 mm target; 500 mm is the concept midpoint)
BODY_L = 500.0             # body length, concept midpoint of 450-550 mm (§2)
BODY_W = 240.0             # body width (ESTIMATE, clears PC + shoulder bays)
BODY_GAP = 80.0            # inner cavity height between plates (ESTIMATE)
PLATE_T = 4.0              # top/bottom body plate thickness (ESTIMATE)

# Leg geometry (section 2 nominal; section 3 lateral offset assumption)
L1 = 180.0                 # hip pitch -> knee pitch, nominal of 170-190 (§2)
L2 = 200.0                 # knee pitch -> foot tip, nominal of 190-210 (§2)
HIP_H_NOMINAL = 300.0      # stance hip-axis height (§2; leg drawn straight)
HIP_X = 190.0              # shoulder fore/aft offset from body centre (ESTIMATE)
ABD_Y = 100.0              # shoulder abduction axis Y from centreline (ESTIMATE)
HIP_LAT_OFF = 80.0         # abduction axis -> hip-pitch plane (§3 assumption)
HIP_Y = ABD_Y + HIP_LAT_OFF  # hip-pitch plane Y = 180.0 mm

# Per-leg 3DOF envelope sizing (ESTIMATE, simple block/plate envelopes only)
ABD_BLOCK_X = 48.0         # shoulder abduction block fore/aft depth (ESTIMATE)
ABD_BLOCK_Z = 56.0         # shoulder abduction block height (ESTIMATE)
LINK_T = 10.0              # upper/lower link plate thickness (ESTIMATE)
UPPER_W = 36.0             # hip-pitch (upper) link plate width (ESTIMATE)
LOWER_W = 30.0             # knee-pitch (lower) link plate width (ESTIMATE)
LINK_END = 18.0            # material past pivot centre on links (ESTIMATE)
PIVOT_R = 6.0              # reference joint bore radius (ESTIMATE)
LINK_CLEAR = 2.0           # visual clearance between adjacent leg envelopes

# Serial servo envelope: 45-65 kg-cm class (ESTIMATE, no part selected; §3)
# Placed at the shoulder with output axis along +X (abduction axis)
SERVO_L, SERVO_W, SERVO_H = 56.0, 29.0, 50.0  # x, y, z (ESTIMATE)

# ---- _ref volume envelopes (placement checks only) ----
# Onboard PC reserved mounting volume (§4: within 160 x 120 x 60 mm)
PC_L, PC_W, PC_H = 160.0, 120.0, 60.0
PC_X = 40.0                # fore offset near CoM to pair with battery (ESTIMATE)

# Battery pack volume: 3S/4S 5,000 mAh LiPo class (ESTIMATE; §3)
BAT_L, BAT_W, BAT_H = 140.0, 48.0, 42.0       # x, y, z (ESTIMATE)
BAT_X = -130.0             # aft of PC along body centreline (ESTIMATE)

NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation


def v(mm):
    """mm -> cm (Fusion 360 API internal unit)."""
    return mm / 10.0


def new_component(design, name):
    root = design.rootComponent
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = name
    return comp


def _finish_extrude(comp, sketch, dist_mm, operation, start_mm=0.0):
    extrudes = comp.features.extrudeFeatures
    prof = sketch.profiles.item(0)
    ein = extrudes.createInput(prof, operation)
    if start_mm != 0.0:
        ein.startExtent = adsk.fusion.OffsetStartDefinition.create(
            adsk.core.ValueInput.createByReal(v(start_mm)))
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal(v(dist_mm)))
    if operation != NEW:
        # Restrict target bodies to this component so other parts stay untouched
        ein.participantBodies = [comp.bRepBodies.item(i)
                                 for i in range(comp.bRepBodies.count)]
    return extrudes.add(ein)


def add_box(comp, cx, cy, cz, sx, sy, sz, operation=NEW):
    """Box centred at (cx, cy) with bottom face at z=cz via XY sketch."""
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(
        adsk.core.Point3D.create(v(cx - sx / 2.0), v(cy - sy / 2.0), 0),
        adsk.core.Point3D.create(v(cx + sx / 2.0), v(cy + sy / 2.0), 0))
    return _finish_extrude(comp, sk, sz, operation, start_mm=cz)


def add_cyl(comp, cx, cy, cz, r, h, operation=NEW):
    """Z-axis cylinder with bottom face at z=cz."""
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(v(cx), v(cy), 0), v(r))
    return _finish_extrude(comp, sk, h, operation, start_mm=cz)


def cut_hole_y(comp, cx, cz, r, y_from, y_to):
    """Y-axis hole (XZ plane sketch). Coordinates are in model space."""
    sk = comp.sketches.add(comp.xZConstructionPlane)
    # Sketch axes and normal on XZ may not align with model axes, so convert
    centre = sk.modelToSketchSpace(adsk.core.Point3D.create(v(cx), 0, v(cz)))
    sk.sketchCurves.sketchCircles.addByCenterRadius(centre, v(r))
    normal_y = sk.xDirection.crossProduct(sk.yDirection).y
    start = y_from if normal_y > 0 else -y_to
    _finish_extrude(comp, sk, y_to - y_from, CUT, start_mm=start)


def cut_hole_x(comp, cy, cz, r, x_from, x_to):
    """X-axis hole (YZ plane sketch). Coordinates are in model space."""
    sk = comp.sketches.add(comp.yZConstructionPlane)
    centre = sk.modelToSketchSpace(adsk.core.Point3D.create(0, v(cy), v(cz)))
    sk.sketchCurves.sketchCircles.addByCenterRadius(centre, v(r))
    normal_x = sk.xDirection.crossProduct(sk.yDirection).x
    start = x_from if normal_x > 0 else -x_to
    _finish_extrude(comp, sk, x_to - x_from, CUT, start_mm=start)


# ---------------- Body plate envelopes ----------------
def _body_plate(design, name, z_bot, with_pc_holes=False):
    c = new_component(design, name)
    add_box(c, 0.0, 0.0, z_bot, BODY_L, BODY_W, PLATE_T)
    for x in (-BODY_L / 2.0 + 15.0, -90.0, 90.0, BODY_L / 2.0 - 15.0):
        for sy in (-1, 1):  # frame standoff reference holes (ESTIMATE, M5)
            add_cyl(c, x, sy * (BODY_W / 2.0 - 15.0), z_bot - 1.0,
                    2.75, PLATE_T + 2.0, CUT)
    for sx in (-1, 1):
        for sy in (-1, 1):
            for dx in (-32.0, 32.0):  # 4-corner shoulder mount refs (ESTIMATE)
                add_cyl(c, sx * HIP_X + dx, sy * ABD_Y, z_bot - 1.0,
                        2.25, PLATE_T + 2.0, CUT)
    if with_pc_holes:
        for sx in (-1, 1):
            for sy in (-1, 1):  # PC mounting area placeholder holes (§4)
                add_cyl(c, PC_X + sx * (PC_L / 2.0 - 10.0),
                        sy * (PC_W / 2.0 - 10.0), z_bot - 1.0,
                        2.25, PLATE_T + 2.0, CUT)


def body_plate_bottom(design):
    """Bottom body plate envelope (qty 1). Inner surface at z = -BODY_GAP/2."""
    _body_plate(design, "body_plate_bottom", -BODY_GAP / 2.0 - PLATE_T,
                with_pc_holes=True)


def body_plate_top(design):
    """Top body plate envelope (qty 1). Inner surface at z = +BODY_GAP/2."""
    _body_plate(design, "body_plate_top", BODY_GAP / 2.0)


# ---------------- Per-leg 3DOF envelope arrangement (front-left) ----------------
def abduction_block(design):
    """Shoulder abduction block envelope (qty 4; mirror for right side).
    Bridges the X-axis abduction pivot at y=ABD_Y to the Y-axis hip-pitch
    plane at y=HIP_Y (= ABD_Y + HIP_LAT_OFF)."""
    c = new_component(design, "abduction_block")
    y_in = ABD_Y - 18.0
    y_out = HIP_Y - LINK_T / 2.0 - LINK_CLEAR
    sy = y_out - y_in
    cy = (y_in + y_out) / 2.0
    add_box(c, HIP_X, cy, -ABD_BLOCK_Z / 2.0, ABD_BLOCK_X, sy, ABD_BLOCK_Z)
    # Abduction axis bore (X-axis)
    cut_hole_x(c, ABD_Y, 0.0, PIVOT_R,
               HIP_X - ABD_BLOCK_X / 2.0 - 1.0,
               HIP_X + ABD_BLOCK_X / 2.0 + 1.0)
    # Hip-pitch axis bore (Y-axis, outer side of block)
    cut_hole_y(c, HIP_X, 0.0, PIVOT_R, y_out - 35.0, y_out + 1.0)


def hip_pitch_link(design):
    """Upper link L1 plate envelope in XZ plane (qty 4).
    Pivots at z=0 (hip pitch) and z=-L1 (knee pitch)."""
    c = new_component(design, "hip_pitch_link")
    total = L1 + 2.0 * LINK_END
    add_box(c, HIP_X, HIP_Y, -L1 - LINK_END, UPPER_W, LINK_T, total)
    for z in (0.0, -L1):
        cut_hole_y(c, HIP_X, z, PIVOT_R,
                   HIP_Y - LINK_T / 2.0 - 1.0,
                   HIP_Y + LINK_T / 2.0 + 1.0)


def knee_pitch_link(design):
    """Lower link L2 plate envelope in XZ plane (qty 4).
    Knee pivot at z=-L1, foot tip at z=-(L1 + L2)."""
    c = new_component(design, "knee_pitch_link")
    knee_y = HIP_Y + LINK_T + LINK_CLEAR
    total = L2 + LINK_END
    add_box(c, HIP_X, knee_y, -(L1 + L2), LOWER_W, LINK_T, total)
    cut_hole_y(c, HIP_X, -L1, PIVOT_R,
               knee_y - LINK_T / 2.0 - 1.0,
               knee_y + LINK_T / 2.0 + 1.0)
    # Simple foot pad envelope at the ground-contact tip
    add_box(c, HIP_X, knee_y, -(L1 + L2),
            LOWER_W + 6.0, LINK_T + 10.0, 12.0, JOIN)


# ---------------- _ref volume blocks (placement checks only) ----------------
def servo_ref(design):
    """One 45-65 kg-cm serial servo envelope (ESTIMATE; 12 total on robot).
    Placed in the front-left shoulder bay with shaft along +X."""
    c = new_component(design, "servo_ref")
    sx_centre = HIP_X - ABD_BLOCK_X / 2.0 - LINK_CLEAR - SERVO_L / 2.0
    add_box(c, sx_centre, ABD_Y, -SERVO_H / 2.0, SERVO_L, SERVO_W, SERVO_H)


def pc_ref(design):
    """Reserved onboard PC mounting volume (160 x 120 x 60 mm, §4).
    Rested on bottom plate inner face near body centre of mass."""
    c = new_component(design, "pc_ref")
    add_box(c, PC_X, 0.0, -BODY_GAP / 2.0, PC_L, PC_W, PC_H)


def battery_ref(design):
    """Battery pack volume estimate (3S/4S 5,000 mAh LiPo class, §3).
    Rested on bottom plate inner face aft of the PC volume."""
    c = new_component(design, "battery_ref")
    add_box(c, BAT_X, 0.0, -BODY_GAP / 2.0, BAT_L, BAT_W, BAT_H)


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            design = adsk.fusion.Design.cast(app.documents.add(
                adsk.core.DocumentTypes.FusionDesignDocumentType).products.item(0))
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType

        parts = (body_plate_bottom, body_plate_top,
                 abduction_block, hip_pitch_link, knee_pitch_link,
                 servo_ref, pc_ref, battery_ref)
        for make in parts:
            make(design)

        ui.messageBox("LargeQuadruped: %d components created." % len(parts))
    except Exception:
        ui.messageBox("Failed:\n" + traceback.format_exc())
