# -*- coding: utf-8 -*-
"""
小型4足ロボット フレーム部品生成スクリプト (Fusion 360)
使い方: Fusion 360 で [ユーティリティ] -> [スクリプトとアドイン] ->
        このフォルダ (MiniQuadruped) を追加して実行する。
        各部品がコンポーネントとして生成され、タイムライン上で手直しできる。
        全部品は原点基準で重なって生成されるので、表示を切り替えて確認する。
        名前が _ref で終わるものは配置確認用の外形ブロック (印刷しない)。

単位: パラメータは mm で書く (API 内部は cm のため内部で変換)。
注意: MG90S と基板 (PCA9685, Nano) の寸法は実物到着前の仮定値 (ASSUMED)。
      到着後に実測し、下のパラメータ欄を直すこと。このパラメータ欄は
      cad/make_parts.py と同じ値に保つ (片方だけ変えない)。
      このスクリプトは Fusion 実機未検証のため、エラー時はメッセージ内容を
      控えて共有してもらえると修正版を出せる。

make_parts.py との既知の差 (同じ位置・径で、穴を貫通させている):
      現状の CadQuery 出力は、リンクの軸穴が無く、デッキの穴は底が 0.5mm、
      ブラケットの軸穴は前面が 2mm 残る。こちらは3種とも貫通穴にしている。
既知の課題 (make_parts.py のまま移植): servo_bracket のポケットは
      -X 側の壁を突き抜けて開口する。印刷前に確認すること。
"""
import traceback

import adsk.core
import adsk.fusion

# ---------------- パラメータ (mm) : cad/make_parts.py と同名・同値 ----------------
# BUILD_MAX = 140.0 : 部品1個の設計上限 (プリンタは 150)。超えないこと。
L1 = 50.0                  # hip axis -> knee axis (FIXED, leg_ik.hpp)
L2 = 60.0                  # knee axis -> foot tip (FIXED, leg_ik.hpp)
# MG90S (ASSUMED, typical published values)
SERVO_L, SERVO_W, SERVO_H = 22.2, 11.8, 31.0   # x, z, y-on-side
POCKET_CLEAR = 0.7
SHAFT_OFF_X = 4.9          # shaft offset from body centre (ASSUMED)
# Deck / layout
DECK_L, DECK_W, DECK_T = 116.0, 78.0, 3.0
DECK_GAP = 28.0            # spacer height (provisional)
HIP_X, HIP_Y = 45.0, 36.0  # hip axis positions (design targets)
WALL = 3.0

# ---- _ref ブロック専用 (make_parts.py には無い。外形は docs/FRAME_DESIGN.md) ----
PCA_L, PCA_W = 62.5, 25.4  # PCA9685 board (ASSUMED)
NANO_L, NANO_W = 43.0, 18.0  # Nano clone board (ASSUMED)
BOARD_T = 1.6              # 基板厚のみ。部品やコネクタの高さは含まない (ASSUMED)

NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation


def v(mm):
    """mm -> cm (Fusion API の内部単位)"""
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
        # 原点で重なる他部品を切ったり結合したりしないよう対象を限定する
        ein.participantBodies = [comp.bRepBodies.item(i)
                                 for i in range(comp.bRepBodies.count)]
    return extrudes.add(ein)


def add_box(comp, cx, cy, cz, sx, sy, sz, operation=NEW):
    """中心 (cx,cy) ・底面 z=cz の直方体を XY スケッチ+押し出しで作る"""
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(
        adsk.core.Point3D.create(v(cx - sx / 2.0), v(cy - sy / 2.0), 0),
        adsk.core.Point3D.create(v(cx + sx / 2.0), v(cy + sy / 2.0), 0))
    return _finish_extrude(comp, sk, sz, operation, start_mm=cz)


def add_cyl(comp, cx, cy, cz, r, h, operation=NEW):
    """底面 z=cz の円柱 (Z軸)"""
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(v(cx), v(cy), 0), v(r))
    return _finish_extrude(comp, sk, h, operation, start_mm=cz)


def cut_hole_y(comp, cx, cz, r, y_from, y_to):
    """Y軸方向の穴 (XZ 平面スケッチ)。座標はモデル座標で指定する"""
    sk = comp.sketches.add(comp.xZConstructionPlane)
    # XZ 平面はスケッチ軸と法線の向きがモデル軸と一致しないので変換・判定する
    centre = sk.modelToSketchSpace(adsk.core.Point3D.create(v(cx), 0, v(cz)))
    sk.sketchCurves.sketchCircles.addByCenterRadius(centre, v(r))
    normal_y = sk.xDirection.crossProduct(sk.yDirection).y
    start = y_from if normal_y > 0 else -y_to
    _finish_extrude(comp, sk, y_to - y_from, CUT, start_mm=start)


# ---------------- 部品 ----------------
def deck(design):
    """数量 2 (上下)"""
    c = new_component(design, "deck")
    add_box(c, 0, 0, -DECK_T / 2, DECK_L, DECK_W, DECK_T)
    for sx in (-1, 1):
        for sy in (-1, 1):  # spacer holes
            add_cyl(c, sx * (HIP_X + 7), sy * (HIP_Y - 4), -DECK_T / 2 - 1,
                    1.6, DECK_T + 2, CUT)
    for sx in (-1, 1):
        for sy in (-1, 1):  # PCA9685 holes (ASSUMED 56 x 19 pattern)
            add_cyl(c, sx * 28.0, sy * 9.5, -DECK_T / 2 - 1,
                    1.6, DECK_T + 2, CUT)


def servo_bracket(design):
    """サーボを横向きに収めるブロック。原点は軸中心、軸は +Y。数量 8"""
    c = new_component(design, "servo_bracket")
    bw = SERVO_L + 2 * POCKET_CLEAR + 2 * WALL   # x
    bd = SERVO_H + 2 * POCKET_CLEAR + WALL       # y (open at back)
    bh = SERVO_W + 2 * POCKET_CLEAR + 2 * WALL   # z
    add_box(c, 0, -bd / 2 + 6, -bh / 2, bw, bd, bh)
    pocket_h = SERVO_W + 2 * POCKET_CLEAR
    add_box(c, -SHAFT_OFF_X, -SERVO_H / 2, -pocket_h / 2,
            SERVO_L + 2 * POCKET_CLEAR, SERVO_H + 2 * POCKET_CLEAR,
            pocket_h, CUT)
    cut_hole_y(c, 0, 0, 5.0, -bd + 6, 6.0)       # shaft hole (前面まで貫通)
    for sx in (-1, 1):  # deck mounting holes (vertical, M3)
        add_cyl(c, sx * (bw / 2 - 5), 2.0, -bh / 2 - 1, 1.6, bh + 2, CUT)


def _link(design, name, length, width, tip_pad=False):
    """XZ 面内の板 (厚さ 5, Y方向)。穴は z=0 と z=-length (軸間距離)"""
    c = new_component(design, name)
    extra_top, extra_bot = 8.0, 14.0 if tip_pad else 8.0
    total = length + extra_top + extra_bot
    add_box(c, 0, 0, extra_top - total, width, 5.0, total)
    for z in (0.0, -length):
        cut_hole_y(c, 0, z, 2.6, -3.5, 3.5)
    if tip_pad:
        add_box(c, 0, 0, -length - 8.0, width, 14.0, 4.0, JOIN)


def upper_link(design):
    """数量 4"""
    _link(design, "upper_link", L1, 16.0)


def lower_link(design):
    """数量 4"""
    _link(design, "lower_link", L2, 14.0, tip_pad=True)


def spacer(design):
    """数量 4"""
    c = new_component(design, "spacer")
    add_cyl(c, 0, 0, 0, 5.0, DECK_GAP)
    add_cyl(c, 0, 0, -1, 1.6, DECK_GAP + 2, CUT)


# ---------------- 配置確認用ブロック (印刷しない) ----------------
def mg90s_ref(design):
    """servo_bracket と同じ原点。本体の外形のみ (フランジ・ホーン無し)"""
    c = new_component(design, "mg90s_ref")
    add_box(c, -SHAFT_OFF_X, -SERVO_H / 2, -SERVO_W / 2,
            SERVO_L, SERVO_H, SERVO_W)


def pca9685_ref(design):
    """deck の上面中央 (穴パターンに合わせた位置)"""
    c = new_component(design, "pca9685_ref")
    add_box(c, 0, 0, DECK_T / 2, PCA_L, PCA_W, BOARD_T)


def nano_ref(design):
    """deck の上面、PCA9685 の横。位置は仮置き (取付穴は未設計)"""
    c = new_component(design, "nano_ref")
    add_box(c, 0, 26.0, DECK_T / 2, NANO_L, NANO_W, BOARD_T)


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            design = adsk.fusion.Design.cast(app.documents.add(
                adsk.core.DocumentTypes.FusionDesignDocumentType).products.item(0))
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType

        parts = (deck, servo_bracket, upper_link, lower_link, spacer,
                 mg90s_ref, pca9685_ref, nano_ref)
        for make in parts:
            make(design)

        ui.messageBox("MiniQuadruped: %d components created." % len(parts))
    except Exception:
        ui.messageBox("Failed:\n" + traceback.format_exc())
