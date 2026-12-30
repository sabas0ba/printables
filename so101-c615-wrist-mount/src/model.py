"""SO-101 フォロワーの手先に C615 を付けるマウントの typedsolid モデル。

印刷部品はマウント 1 点で、帯 (band)・支柱 (strut)・ホルダ (holder) からなる。帯と支柱はグリッパ座標、
ホルダはカメラ座標で書き、to_gripper でグリッパ座標へ置く。

検査は 3 つのモデルで行う。
- fit_model: マウントとグリッパの胴体 (帯の高さで内側に収まる直方体と M3 穴・Ø10 穴)。帯の嵌合、
  背面の板ばね (snap fit) と付け外しの経路。
- print_model: マウント単体。造形の検査 (支持なし、肉厚、首の断面など)。
- camera_model: カメラ座標のホルダとカメラ。カメラの出し入れと爪の板ばね (snap fit)。
  snap fit の梁は回転していない直方体である必要があるため、ホルダを置く前の座標で検査する。
"""
from __future__ import annotations

import math

from typedsolid import (
    Assembly,
    Box,
    Chamfer,
    Cylinder,
    Fdm,
    Feature,
    ManufacturingPlan,
    Material,
    Model,
    Move,
    Orientation,
    Part,
    Policy,
    Rotation,
    SnapFit,
    Step,
    mirror_shape,
    rotate_feature,
    tilt_feature,
    translate_feature,
)

from params import *  # noqa: F403  寸法の一覧は params.py にある

FDM = Fdm(min_wall_mm=0.6, overhang_angle_deg=45.0, bridge_max_mm=5.0)
FDM_SOURCE = ("Bambu Lab A2L、0.4 mm ノズル、PLA。45° までの張り出しと 5 mm までのブリッジを支持なしで造形し、"
              "0.6 mm の壁は 1 本線で造形する")
PLA = Material("pla", "PLA (Bambu Lab PLA Basic)", PLA_SOURCE, allowable_strain=ALLOWABLE_STRAIN)
MIN_FEATURE = 1.0              # 切れ目の幅 1.0 mm を primitive の最小寸法として許す


def box(x, y, z):
    """x, y, z の範囲 (各 (下限, 上限)) の直方体。"""
    return Box((x[0], y[0], z[0]), (x[1], y[1], z[1]))


def add(id, shape, role="generic", rotation=None):
    return Feature(id, shape, role, "add", rotation)


def cut(id, shape, role="generic"):
    return Feature(id, shape, role, "cut")


def tri(id, axis, vertex, toward, legs, span, op="add"):
    """直角三角柱。vertex は直角の頂点 (軸に垂直な平面の 2 座標)、toward は 2 本の脚の向き。"""
    return Feature(id, Chamfer(axis, vertex, legs, span, toward), "generic", op)


# ---- 45° の V (カメラ座標、x-z 断面) ----
# 正面の輪郭の -x 側を、x - z = upper と x + z = lower の 2 直線で受ける。領域 {x >= max(z + upper,
# lower - z)} を、頂点の高さで上下に分け、それぞれ直方体と直角三角柱で表す。
def v_inside(prefix, upper, lower, z, x_right, y, op="add"):
    """x <= x_right、z の範囲で、V の 2 直線の +x 側の領域。"""
    zp = (lower - upper) / 2
    features = []
    lo, hi = z
    if hi > zp:
        z0 = max(lo, zp)
        left = hi + upper                      # 上の直線の z = hi での x
        features.append(Feature(f"{prefix}_upper", box((left, x_right), y, (z0, hi)), "generic", op))
        features.append(tri(f"{prefix}_upper_slope", "y", (left, z0), ("minus_x", "plus_z"),
                            (hi - z0, hi - z0), y, op))
    if lo < zp:
        z1 = min(hi, zp)
        left = lower - lo                      # 下の直線の z = lo での x
        features.append(Feature(f"{prefix}_lower", box((left, x_right), y, (lo, z1)), "generic", op))
        features.append(tri(f"{prefix}_lower_slope", "y", (left, z1), ("minus_x", "minus_z"),
                            (z1 - lo, z1 - lo), y, op))
    return features


def v_outside(prefix, upper, lower, z, x_left, y, op="cut"):
    """x >= x_left、z の範囲で、V の 2 直線の -x 側の領域。"""
    zp = (lower - upper) / 2
    x_left = min(x_left, (upper + lower) / 2 - 1.0)   # 頂点より左から削る
    features = []
    lo, hi = z
    if hi > zp:
        z0 = max(lo, zp)
        x0 = z0 + upper
        features.append(Feature(f"{prefix}_upper", box((x_left, x0), y, (z0, hi)), "generic", op))
        features.append(tri(f"{prefix}_upper_slope", "y", (x0, hi), ("plus_x", "minus_z"),
                            (hi - z0, hi - z0), y, op))
    if lo < zp:
        z1 = min(hi, zp)
        x1 = lower - z1
        features.append(Feature(f"{prefix}_lower", box((x_left, x1), y, (lo, z1)), "generic", op))
        features.append(tri(f"{prefix}_lower_slope", "y", (x1, lo), ("plus_x", "plus_z"),
                            (z1 - lo, z1 - lo), y, op))
    return features


def mirrored(features, prefix):
    return [Feature(f"{prefix}{f.id}", mirror_shape(f.shape, "x"), f.role, f.operation) for f in features]


def offset(c, distance):
    """V の直線 x -/+ z = c を、カメラから distance だけ外 (-x 側) へ平行移動した c。"""
    return c - distance * ROOF


CAVITY = (offset(UPPER, FIT), offset(LOWER, FIT))
OUTER = (offset(UPPER, FIT + WALL), offset(LOWER, FIT + WALL))
WINDOW = (offset(UPPER, -LIP), offset(LOWER, -LIP))
INNER_X = HEAD_HALF + FIT       # 造形面側の壁の内面
SLEEVE_Y = (-SLEEVE_BACK, FRONT_OUTER)
CHANNEL_Y = (-CHANNEL_END, -SLEEVE_BACK)
LEFT_WALL_X = -6.0              # 後部の -x 側の壁の外形を置く範囲の右端 (空洞の cut で内側を抜く)


def holder_features():
    """ホルダ (カメラ座標)。前の筒 (SLEEVE_Y) は全周を囲み、後ろの溝 (CHANNEL_Y) は床と低い壁だけにする。

    造形面は +x の外面 (x = SIDE_REACH) で、-x 側の V の 45° の面が造形時の上側になる。
    """
    f = []
    f += v_inside("sleeve", *OUTER, (OUTER_BOTTOM, SURFACE), SIDE_REACH, SLEEVE_Y)
    f += v_inside("channel_floor", *OUTER, (OUTER_BOTTOM, FLOOR), SIDE_REACH, CHANNEL_Y)
    f += v_inside("channel_left", *OUTER, (FLOOR, OPEN_TOP), LEFT_WALL_X, CHANNEL_Y)
    # 壁の上端を水平に切ると、外側の角が 45° の刃になる。刃先を x 一定の面で 1 mm 落とす。
    outer_top = OUTER[1] - OPEN_TOP
    f.append(cut("channel_left_blunt", box((outer_top - 1.0, outer_top + 1.0), (-CHANNEL_END - 1.0, -SLEEVE_BACK),
                                           (OPEN_TOP - 1.0, OPEN_TOP + 1.0))))
    # 造形面側の壁の下部 (床の高さ〜板ばねの下の切れ目) は溝の全長に置く。
    f.append(add("channel_side", box((INNER_X, SIDE_REACH), CHANNEL_Y, (FLOOR, TAB_Z[0] - TAB_SLIT))))
    # 板ばねと爪
    f.append(add("tab_beam", box((SIDE_REACH - TAB_T, SIDE_REACH), (-CHANNEL_END, TAB_ROOT_Y), TAB_Z)))
    f.append(add("tab_hook", box((HOOK_TIP_X, SIDE_REACH - TAB_T), (CATCH_Y - HOOK_T, CATCH_Y), HOOK_Z)))
    tooth = HOOK_TIP_X + TOOTH
    f.append(tri("tab_tooth_tip", "z", (tooth, CATCH_Y - HOOK_T), ("minus_x", "minus_y"), (TOOTH, TOOTH), HOOK_Z))
    f.append(tri("tab_tooth_root", "z", (tooth, CATCH_Y - HOOK_T), ("plus_x", "minus_y"), (TOOTH, TOOTH), HOOK_Z))
    # 空洞
    f += v_inside("cavity", *CAVITY, (FLOOR, CAVITY_TOP), INNER_X, (-SLEEVE_BACK - 1.0, FRONT_Y), "cut")
    f += v_inside("channel_cavity", *CAVITY, (FLOOR, OPEN_TOP + 1.0), LEFT_WALL_X + 2.0,
                  (-CHANNEL_END - 1.0, -SLEEVE_BACK + 1.0), "cut")
    # 前の窓 (レンズの前): 頭の前面の輪郭を LIP だけ内側へ寄せた 45° の八角形
    window = v_window()
    f += window
    return tuple(f)


def v_window():
    """前面の窓。左右対称の 8 角形で、-x 側は V を LIP 内側へ寄せた 2 直線、+x 側はその鏡像。"""
    upper, lower = WINDOW
    zp = (lower - upper) / 2
    lo, hi = WINDOW_Z
    y = (FRONT_Y - 0.5, FRONT_OUTER + 0.5)
    left_top, left_bottom = hi + upper, lower - lo
    f = [
        cut("window_upper", box((left_top, -left_top), y, (zp, hi))),
        cut("window_lower", box((left_bottom, -left_bottom), y, (lo, zp))),
    ]
    for name, x, toward_x in (("l", left_top, "minus_x"), ("r", -left_top, "plus_x")):
        f.append(tri(f"window_upper_{name}", "y", (x, zp), (toward_x, "plus_z"), (hi - zp, hi - zp), y, "cut"))
    for name, x, toward_x in (("l", left_bottom, "minus_x"), ("r", -left_bottom, "plus_x")):
        f.append(tri(f"window_lower_{name}", "y", (x, zp), (toward_x, "minus_z"), (zp - lo, zp - lo), y, "cut"))
    return f


HOLDER_SNAP = dict(beam="tab_beam", hook="tab_hook", hook_features=("tab_tooth_tip", "tab_tooth_root"))


# ---- カメラ (カメラ座標、検査用) ----
def camera_features():
    """C615 の外形。正面の輪郭の行の間を、2 行の幅の大きい方の直方体で積む。頭は側面の輪郭の行の間を
    同じく積み、台座は側面の推定範囲 (STAND_FRONT〜STAND_BACK) に置く。-x 側は V の 2 直線 (隙間 0) の外を
    削る (輪郭は V に内側から接する)。"""
    f = []
    side = {d: (fr, bk) for d, fr, bk in SIDE}
    side_depths = [d for d, _, _ in SIDE]

    def head_y(d0, d1):
        rows = [side[d] for d in side_depths if d0 <= d <= d1]
        rows += [interp_side(d0), interp_side(d1)]
        return (-max(b for _, b in rows), -min(fr for fr, _ in rows))

    for i, ((d0, w0), (d1, w1)) in enumerate(zip(FRONT, FRONT[1:])):
        w = max(w0, w1)
        z = (TOP - d1, TOP - d0)
        if d0 < HEAD_BOTTOM:
            f.append(add(f"head_{i:02d}", box((-w, w), head_y(d0, min(d1, side_depths[-1])), z), "base"))
        if d1 > STAND_TOP:
            f.append(add(f"stand_{i:02d}", box((-w, w), (-STAND_BACK, -STAND_FRONT), z), "base"))
    f += v_outside("trim", UPPER, LOWER, (BOTTOM - 1.0, TOP + 1.0), -HEAD_HALF - 2.0, (-STAND_BACK - 1.0, 1.0))
    return tuple(f)


def interp_side(depth):
    rows = SIDE
    if depth <= rows[0][0]:
        return rows[0][1:]
    for (d0, f0, b0), (d1, f1, b1) in zip(rows, rows[1:]):
        if d0 <= depth <= d1:
            t = (depth - d0) / (d1 - d0)
            return (f0 + t * (f1 - f0), b0 + t * (b1 - b0))
    return rows[-1][1:]


# ---- 帯 (グリッパ座標) ----
def band_features():
    x = (BAND_BACK, BAND_INNER)
    f = [
        # 背面の壁。板ばねの周りを 1 mm の切れ目で囲む。
        add("back_root", box(x, (MINUS_Y_OUTER, TONGUE_ROOT_Y), BAND_Z)),
        add("back_low", box(x, (TONGUE_ROOT_Y, PLUS_Y_OUTER), (BAND_Z[0], TONGUE_Z[0] - SLIT))),
        add("back_high", box(x, (TONGUE_ROOT_Y, PLUS_Y_OUTER), (TONGUE_Z[1] + SLIT, BAND_Z[1]))),
        add("back_tip", box(x, (TONGUE_TIP_Y + SLIT, PLUS_Y_OUTER), (TONGUE_Z[0] - SLIT, TONGUE_Z[1] + SLIT))),
        add("tongue", box((BAND_BACK, BAND_BACK + TONGUE_T), (TONGUE_ROOT_Y, TONGUE_TIP_Y), TONGUE_Z)),
        add("post", box((BAND_BACK + TONGUE_T, BACK_X + POST_INTO_BORE), POST_Y, POST_Z)),
        # ±y の腕
        add("arm_plus", box((BAND_BACK, BAND_END[1]), (PLUS_Y_INNER, PLUS_Y_OUTER), BAND_Z)),
        add("arm_minus", box((BAND_BACK, BAND_END[-1]), (MINUS_Y_OUTER, MINUS_Y_INNER), BAND_Z)),
    ]
    # ひし形ピン。造形で最も下になる -x の角は、根元 (腕の内面) から 45° で引き上げる。
    y = (PLUS_Y_INNER - PEG_LENGTH, PLUS_Y_INNER)
    for i, (hx, hz) in enumerate(HOLES):
        for sx, tx in ((-1, "minus_x"), (1, "plus_x")):
            for sz, tz in ((-1, "minus_z"), (1, "plus_z")):
                f.append(tri(f"peg_{i}_{tx}_{tz}", "y", (hx, hz), (tx, tz), (PEG_HALF, PEG_HALF_Z), y))
        f.append(tri(f"peg_{i}_lift", "z", (hx - PEG_HALF, y[0]), ("plus_x", "plus_y"), (PEG_LENGTH, PEG_LENGTH),
                     (hz - PEG_HALF_Z - 0.5, hz + PEG_HALF_Z + 0.5), "cut"))
    # 座ぐりネジへのドライバの通り道。腕の先まで抜き、造形で下を向く面を作らない。
    top = BAND_Z[1] + 1.0
    for (sx, sign) in SCREW_HEADS:
        tag = "plus" if sign > 0 else "minus"
        y = (PLUS_Y_INNER - 0.5, PLUS_Y_OUTER + 0.5) if sign > 0 else (MINUS_Y_OUTER - 0.5, MINUS_Y_INNER + 0.5)
        f.append(cut(f"driver_{tag}", box((sx - DRIVER_HOLE / 2, BAND_END[sign] + 1.0), y, (DRIVER_BOTTOM, top))))
    return tuple(f)


BAND_SNAP = dict(beam="tongue", hook="post")


# ---- ホルダをグリッパ座標へ置く ----
def to_gripper(feature):
    """カメラ座標の Feature をグリッパ座標へ。y 軸まわりに 180°、x 軸まわりに -(90 + TILT)° 回し、
    レンズ中心を LENS_POSITION に置く。"""
    turned = rotate_feature(feature, "y", 180)
    moved = translate_feature(turned, LENS_POSITION)
    return tilt_feature(moved, "x", -(90.0 + TILT), pivot=LENS_POSITION)


def to_camera(feature):
    """to_gripper の逆。グリッパ座標の Feature をカメラ座標へ。"""
    tilted = tilt_feature(feature, "x", 90.0 + TILT, pivot=LENS_POSITION)
    moved = translate_feature(tilted, tuple(-v for v in LENS_POSITION))
    return rotate_feature(moved, "y", 180)


def to_gripper_point(p):
    """to_gripper と同じ変換を点に施す。"""
    x, y, z = p
    s, c = math.sin(math.radians(TILT)), math.cos(math.radians(TILT))
    lx, ly, lz = LENS_POSITION
    return (lx - x, ly - y * s - z * c, lz - y * c + z * s)


# ---- 支柱 (グリッパ座標) ----
def convex_hull(points):
    pts = sorted(set(points))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def right_triangle_x(id, right, u, v, span):
    """x 軸に沿う直角三角柱。right は直角の頂点 (y, z)、u, v はそこから他の 2 頂点への (y, z) のベクトル。

    Chamfer の脚 (+y, ±z) を x 軸まわりに回して u, v に合わせる。"""
    a, b = math.hypot(*u), math.hypot(*v)
    angle = math.degrees(math.atan2(u[1], u[0]))
    # u を +y に合わせたとき v が +z と -z のどちらを向くか
    turn = u[0] * v[1] - u[1] * v[0]
    toward = ("plus_y", "plus_z" if turn > 0 else "minus_z")
    shape = Chamfer("x", right, (a, b), span, toward)
    return Feature(id, shape, "generic", "add", Rotation("x", angle, (0.0, right[0], right[1])))


def strut_polygon():
    points = [to_gripper_point((0.0, y, z))[1:] for y, z in STRUT_HOLDER_POINTS] + list(STRUT_BAND_POINTS)
    return convex_hull(points)


def strut_features():
    """凸多角形の断面を扇形に 3 角形へ分け、各 3 角形を最長辺への垂線で 2 つの直角三角形に分ける。"""
    poly = strut_polygon()
    span = (BAND_BACK, STRUT_X)
    f = []
    for i in range(1, len(poly) - 1):
        tri3 = (poly[0], poly[i], poly[i + 1])
        # 最長辺の対頂点から垂線を下ろす
        sides = [(math.dist(tri3[(k + 1) % 3], tri3[(k + 2) % 3]), k) for k in range(3)]
        _, k = max(sides)
        apex, p, q = tri3[k], tri3[(k + 1) % 3], tri3[(k + 2) % 3]
        d = (q[0] - p[0], q[1] - p[1])
        t = ((apex[0] - p[0]) * d[0] + (apex[1] - p[1]) * d[1]) / (d[0] ** 2 + d[1] ** 2)
        foot = (p[0] + t * d[0], p[1] + t * d[1])
        to_apex = (apex[0] - foot[0], apex[1] - foot[1])
        for j, end in enumerate((p, q)):
            to_end = (end[0] - foot[0], end[1] - foot[1])
            if math.hypot(*to_end) < 1e-6:
                continue
            f.append(right_triangle_x(f"strut_{i}{'ab'[j]}", foot, to_end, to_apex, span))
    return tuple(f)


def mount_features():
    return band_features() + strut_features() + tuple(to_gripper(f) for f in holder_features())


# ---- グリッパの胴体 (検査用) ----
def gripper_features():
    f = [add(f"body_{i}", box(x, y, BODY_Z), "base") for i, (x, y) in enumerate(BODY_BOXES)]
    for i, (hx, hz) in enumerate(HOLES):
        f.append(Feature(f"m3_{i}", Cylinder("y", (hx, hz), HOLE_DIAMETER / 2, (FACE_Y - HOLE_DEPTH, FACE_Y + 0.1)),
                         "mount", "cut"))
    f.append(Feature("bore", Cylinder("x", BORE, BORE_DIAMETER / 2, (BACK_X - 1.0, BORE_END)), "mount", "cut"))
    return tuple(f)


# ---- モデル ----
def plan(up):
    return ManufacturingPlan(id="fdm", process=FDM, source=FDM_SOURCE, orientation=Orientation(up=up))


FIT_RULES = ("valid_solid", "single_solid", "part_interference", "disassembly_path", "disassembly_separation",
             "snap_fit")


def fit_model(voxel_mm=0.5):
    mount = Part("mount", mount_features(), material="pla", manufacturing=(plan("plus_x"),), adopted="fdm")
    gripper = Part("gripper", gripper_features(), manufacturing=(plan("plus_z"),), adopted="fdm")
    step = Step("remove_mount", ("mount",), (Move("plus_y", SHIFT), Move("minus_x", "exit")), TONGUE_FIT)
    snap = SnapFit("band_tongue", part="mount", length_direction="plus_y", deflection="minus_x",
                   deflection_mm=TONGUE_DEFLECTION, mate="gripper", step="remove_mount", **BAND_SNAP)
    return Model(parts=(mount, gripper), materials=(PLA,), assembly=Assembly(steps=(step,)), snap_fits=(snap,),
                 policy=Policy(min_feature_mm=MIN_FEATURE, voxel_mm=voxel_mm, required=FIT_RULES))


def print_features():
    """造形の検査用に、マウントをカメラ座標で表した Feature。ホルダの 45° の面が格子に沿う。"""
    return holder_features() + tuple(to_camera(f) for f in band_features() + strut_features())


PRINT_RULES = ("feature_thickness", "valid_solid", "single_solid", "final_wall_thickness", "neck_section",
               "closed_cavity", "support_free")


def print_model(voxel_mm=0.3):
    """マウント単体の造形の検査。造形の上はカメラ座標の -x (グリッパ座標の +x)。"""
    mount = Part("mount", print_features(), material="pla", manufacturing=(plan("minus_x"),), adopted="fdm")
    return Model(parts=(mount,), materials=(PLA,),
                 policy=Policy(min_feature_mm=MIN_FEATURE, voxel_mm=voxel_mm, required=PRINT_RULES))


def camera_model(voxel_mm=0.5):
    holder = Part("holder", holder_features(), material="pla", manufacturing=(plan("minus_x"),), adopted="fdm")
    camera = Part("camera", camera_features(), manufacturing=(plan("plus_z"),), adopted="fdm")
    step = Step("remove_camera", ("camera",), (Move("minus_y", "exit"),), TAB_FIT)
    snap = SnapFit("camera_tab", part="holder", length_direction="minus_y", deflection="plus_x",
                   deflection_mm=TAB_DEFLECTION, mate="camera", step="remove_camera", **HOLDER_SNAP)
    return Model(parts=(holder, camera), materials=(PLA,), assembly=Assembly(steps=(step,)), snap_fits=(snap,),
                 policy=Policy(min_feature_mm=MIN_FEATURE, voxel_mm=voxel_mm, required=FIT_RULES))
