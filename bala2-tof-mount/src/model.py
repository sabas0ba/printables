"""BALA2 Fire 用チルト付き Unit Mini ToF-90° マウントの typedsolid モデル。

印刷部品 (台座 bracket・金具 servo_holder・センサ腕 sensor_arm) を前側ユニットの組立位置
(車体座標、チルト 0) で定義し、相手部品 (サーボ・ホイール・センサ・ケーブル・BALA2) を keepout で置く。
センサ腕に付いて回るもの (ホイール・センサ・Grove ケーブル) は attached_to で腕に付け、チルト軸まわりの
回転関節で首振りの全域を検査する。

後側ユニットは前側を y で反転した位置に付き、センサ腕は上下逆さになる。検査は前側の座標で行う。
固定部品は前側と同じ形で、可動部は前側の腕をチルト軸の高さの水平面で上下に反転した形になる
(後側の上向きのチルトも、この座標では前側と同じ向きの回転になる)。
"""
from __future__ import annotations

import math

from typedsolid import (
    Box,
    Chamfer,
    Clearance,
    Cylinder,
    Fdm,
    Feature,
    Fillet,
    Joint,
    Keepout,
    ManufacturingPlan,
    Model,
    Orientation,
    Part,
    Policy,
    RevoluteJoint,
    bevel_edge,
    hole,
    inner_chamfer,
    mirror_shape,
)

from params import *  # noqa: F403  寸法の一覧は params.py にある

AXES = ("x", "y", "z")
TOUCH = Clearance(default=0.0)   # 相手部品に接して付くもの

FDM = Fdm(
    min_wall_mm=0.6,
    overhang_angle_deg=45.0,
    bridge_max_mm=5.0,
)
FDM_SOURCE = ("Bambu Lab A2L、0.4 mm ノズル、PLA。45° までの張り出しと 5 mm までのブリッジを支持なしで造形し、"
              "0.6 mm の爪は 1 本線で造形する")


def box(x, y, z):
    """x, y, z の範囲 (各 (下限, 上限)) の直方体。"""
    return Box((x[0], y[0], z[0]), (x[1], y[1], z[1]))


def add(id, shape, role="generic"):
    return Feature(id, shape, role, "add")


def cut(id, shape, role="generic"):
    return Feature(id, shape, role, "cut")


def _direction(index, sign):
    return ("plus_" if sign > 0 else "minus_") + AXES[index]


def teardrop(id, axis, center, diameter, span, up):
    """軸平行の横穴。印刷時に上になる側 (up) を 45° の屋根にし、頂部を半径の TEARDROP_CUT 倍で平らに落とす。

    屋根は、円と、中央の直方体と、45° の斜辺を持つ直角三角柱 2 本の和で表す。
    """
    axis_index = AXES.index(axis)
    plane = [i for i in range(3) if i != axis_index]
    up_index, up_sign = AXES.index(up[-1]), 1 if up.startswith("plus") else -1
    slot = plane.index(up_index)
    lateral_slot = 1 - slot
    r = diameter / 2
    h0 = r / math.sqrt(2)
    h1 = TEARDROP_CUT * r
    w1 = r * math.sqrt(2) - h1

    def at(up_offset, lateral_offset):
        point = [0.0, 0.0]
        point[slot] = center[slot] + up_sign * up_offset
        point[lateral_slot] = center[lateral_slot] + lateral_offset
        return tuple(point)

    lo, hi = at(0.0, -w1), at(h1, w1)
    roof = [min(lo[0], hi[0]), max(lo[0], hi[0])], [min(lo[1], hi[1]), max(lo[1], hi[1])]
    roof_min, roof_max = [0.0] * 3, [0.0] * 3
    roof_min[axis_index], roof_max[axis_index] = span
    for k, index in enumerate(plane):
        roof_min[index], roof_max[index] = roof[k]
    features = [
        cut(f"{id}_bore", Cylinder(axis, center, r, span), "mount"),
        cut(f"{id}_roof", Box(tuple(roof_min), tuple(roof_max)), "mount"),
    ]
    for side in (1, -1):
        toward = [None, None]
        toward[slot] = _direction(up_index, up_sign)
        toward[lateral_slot] = _direction(plane[lateral_slot], side)
        features.append(cut(f"{id}_roof_{'p' if side > 0 else 'n'}",
                            Chamfer(axis, at(h0, side * w1), (h1 - h0, h1 - h0), span, tuple(toward)),
                            "mount"))
    return features


# ---- 台座 ----
# アーム前面に 3 本、金具の耳に 2 本の Technic ピンで固定する。金具の穴は軸ずれの向き 2 通りの 4 個。
# +x 側のフィンでケーブルを留める (チルト軸上でセンサ側の Grove ケーブル、台座の中で両方のケーブル)。
def bracket_features():
    fin_z = (AXIS_Z - FIN_H / 2, AXIS_Z + FIN_H / 2)
    y = (ARM_FACE_Y, CLAMP_BACK_Y)
    features = [
        add("plate", box(BR_X, y, BR_Z), "base"),
        add("fin_root", box((BR_X[1], FIN_X[0]), y, fin_z), "rib"),
        add("fin", box(FIN_X, (ARM_FACE_Y, AXIS_Y + FIN_TIP), fin_z), "rib"),
    ]
    for k, dy in enumerate(FIN_TIE_Y):
        for s in (1, -1):
            zc = AXIS_Z + s * TIE_DZ
            features.append(cut(f"fin_tie_{k}_{'p' if s > 0 else 'n'}",
                                box(FIN_X, (AXIS_Y + dy - TIE_SLOT[0] / 2, AXIS_Y + dy + TIE_SLOT[0] / 2),
                                    (zc - TIE_SLOT[1] / 2, zc + TIE_SLOT[1] / 2))))
    for k, zz in enumerate(ARM_HOLE_Z):
        features.append(hole(f"arm_pin_{k}", "y", (ARM_HOLE_X, zz), PIN_D, y))
        features.append(hole(f"arm_pin_{k}_cb", "y", (ARM_HOLE_X, zz), CB_D, (ARM_FACE_Y, ARM_FACE_Y + CB_H)))
    for pos in SERVO_POSITIONS:
        for s in (1, -1):
            zz = clamp_zc(pos) + s * CLAMP_HOLE_P / 2
            name = f"clamp_pin_{'a' if pos > 0 else 'b'}{'p' if s > 0 else 'n'}"
            features.append(hole(name, "y", (CLAMP_HOLE_X, zz), PIN_D, y))
            features.append(hole(f"{name}_cb", "y", (CLAMP_HOLE_X, zz), CB_D, (CLAMP_BACK_Y - CB_H, CLAMP_BACK_Y)))
    return tuple(features)


# ---- 印刷金具 ----
# 金具の座標 (u, v, w): 原点は金具の背面・本体底面・長さ方向の中心。u は本体の高さ方向 (軸側が正)、
# v は奥行き、w は長さ。車体座標では x = CLAMP_X0 - u、y = CLAMP_BACK_Y + v、z = clamp_zc(pos) + w。
def _holder_box(pos, u, v, w):
    zc = clamp_zc(pos)
    return box((CLAMP_X0 - u[1], CLAMP_X0 - u[0]), (CLAMP_BACK_Y + v[0], CLAMP_BACK_Y + v[1]),
               (zc + w[0], zc + w[1]))


def holder_features(pos):
    pv = (SG90_BACK, SG90_BACK + HD_POCKET[1])
    zc = clamp_zc(pos)
    hb = lambda u, v, w: _holder_box(pos, u, v, w)  # noqa: E731
    features = [
        add("back", hb((-HD_FLOOR, HD_H), (0, SG90_BACK), (-HD_HALF, HD_HALF)), "base"),
        add("floor", hb((-HD_FLOOR, 0), (0, CLAMP_DEPTH), (-HD_HALF, HD_HALF)), "wall"),
    ]
    ear_low_u = CLAMP_HOLE_H - PIN_D / 2 - 1
    for s, tag in ((1, "p"), (-1, "n")):
        span = lambda a, b: (a, b) if s > 0 else (-b, -a)  # noqa: E731
        features += [
            add(f"end_wall_{tag}", hb((-HD_FLOOR, HD_H), (0, CLAMP_DEPTH), span(HD_HALF - HD_WALL, HD_HALF)), "wall"),
            # 耳: 穴の周りは奥行き 8、その下はケーブルを避けて奥行き 4.5
            add(f"ear_low_{tag}", hb((-HD_FLOOR, HD_EAR_TOP), (0, HD_EAR_LOW), span(HD_HALF, CLAMP_LEN / 2)), "mount"),
            add(f"ear_{tag}", hb((ear_low_u, HD_EAR_TOP), (0, HD_EAR_Y), span(HD_HALF, CLAMP_LEN / 2)), "mount"),
            # 耳のピン穴は壁の外面に近いため、耳の高さまで壁を上げて穴の内側の肉を確保する
            add(f"ear_inner_{tag}", hb((HD_H, HD_EAR_TOP), (0, HD_EAR_Y), span(HD_HALF - HD_WALL, HD_HALF)), "mount"),
            # 爪: 押し込み側を面取りし、奥側の面は 45° (印刷時の下面)
            add(f"lip_{tag}", hb((HD_H - HD_LIP_H, HD_H), (pv[1], CLAMP_DEPTH),
                                 span(HD_POCKET[0] / 2 - HD_LIP, HD_POCKET[0] / 2)), "rib"),
        ]
        x = (CLAMP_X0 - HD_H, CLAMP_X0 - (HD_H - HD_LIP_H))
        lip_w = zc + s * (HD_POCKET[0] / 2 - HD_LIP)
        features += [
            bevel_edge(f"lip_{tag}_under", "x", (CLAMP_BACK_Y + pv[1], lip_w), HD_LIP, x,
                       ("plus_y", "plus_z" if s > 0 else "minus_z")),
            bevel_edge(f"lip_{tag}_lead", "x", (CLAMP_BACK_Y + CLAMP_DEPTH, lip_w), (0.5, HD_LIP - 0.15), x,
                       ("minus_y", "plus_z" if s > 0 else "minus_z")),
            # ケーブル出口の溝 (前縁まで開け、サーボと一緒に前から入れる)
            cut(f"cable_slot_{tag}", hb((SV_CABLE_H - SV_CABLE_T / 2 - 0.5, SV_CABLE_H + SV_CABLE_T / 2 + 0.5),
                                        (SV_CABLE_Y[0], CLAMP_DEPTH), span(HD_HALF - HD_WALL, HD_HALF))),
            hole(f"pin_{tag}", "y", (CLAMP_HOLE_X, zc + s * CLAMP_HOLE_P / 2), PIN_D,
                 (CLAMP_BACK_Y, CLAMP_BACK_Y + HD_EAR_Y)),
            # 結束バンドの溝: 背板の背面と底の外面に沿う。バンドは前を回ってサーボ本体の上面へ掛ける
            cut(f"tie_back_{tag}", hb((-HD_FLOOR, HD_H), (0, HD_TIE[1]),
                                      (s * HD_TIE_DZ - HD_TIE[0] / 2, s * HD_TIE_DZ + HD_TIE[0] / 2))),
            cut(f"tie_floor_{tag}", hb((-HD_FLOOR, -HD_FLOOR + HD_TIE[1]), (0, CLAMP_DEPTH),
                                       (s * HD_TIE_DZ - HD_TIE[0] / 2, s * HD_TIE_DZ + HD_TIE[0] / 2))),
        ]
    features.append(cut("pocket", hb((0, HD_H), pv, (-HD_POCKET[0] / 2, HD_POCKET[0] / 2))))
    return tuple(features)


# ---- センサ腕 (前側、チルト 0) ----
# ハブから梁で前へ棚を出し、センサを棚に寝かせて載せる。棚の後縁の +x 側に、Grove ケーブルを
# 後面に沿わせる壁を立てる。印刷時はハブの外面 (-x) を下にする。
def arm_features():
    shelf_z = (SENSOR_Z0 - SHELF_T, SENSOR_Z0)
    hub = (HUB_X0, HUB_X1)
    beam_y1 = AXIS_Y + SHELF_Y0 + 4
    wall_z = (AXIS_Z - FIN_H / 2, AXIS_Z + FIN_H / 2)
    wall_y = (AXIS_Y + WALL_Y0, AXIS_Y + WALL_Y0 + FIN_T)
    features = [
        add("hub", Cylinder("x", (AXIS_Y, AXIS_Z), HUB_R, hub), "base"),
        add("beam", box(hub, (AXIS_Y, beam_y1), (AXIS_Z + BEAM_Z[0], AXIS_Z + BEAM_Z[1])), "rib"),
        bevel_edge("beam_top", "x", (beam_y1, AXIS_Z + BEAM_Z[1]), AXIS_Z + BEAM_Z[1] - SENSOR_Z0,
                   (HUB_X0, HUB_X1 + BEAM_GUSSET), ("minus_y", "minus_z")),
        # 梁の下面は前へ向けて棚の下面まで緩く上げ、首振りの下端で車体の前下の角から離す
        bevel_edge("beam_bottom", "x", (beam_y1, AXIS_Z + BEAM_Z[0]),
                   (beam_y1 - AXIS_Y - BEAM_SLOPE_Y0, shelf_z[0] - AXIS_Z - BEAM_Z[0]), hub,
                   ("minus_y", "plus_z")),
        add("shelf", box((HUB_X0, SHELF_X1), (AXIS_Y + SHELF_Y0, SENSOR_FRONT_Y), shelf_z), "base"),
        # 梁の +x 側面と棚の上面の内角を埋め、梁から棚へ曲げを渡す所の応力集中を下げる
        inner_chamfer("beam_gusset", "y", (HUB_X1, SENSOR_Z0), BEAM_GUSSET, (AXIS_Y + SHELF_Y0, beam_y1),
                      ("plus_x", "plus_z"), "rib"),
        # センサ固定ピンのボス。印刷時に下になる -x 側を 45° に落とす。
        add("boss", box(BOSS_X, BOSS_Y, (SENSOR_Z0 - BOSS_D, SENSOR_Z0)), "mount"),
        inner_chamfer("boss_slope", "y", (BOSS_X[0], shelf_z[0]), BOSS_D - SHELF_T, BOSS_Y,
                      ("minus_x", "minus_z"), "mount"),
        # ケーブルを留める壁と、壁を棚につなぐ帯。壁の -x 端は、印刷時に棚の上面から 45° で立ち上げる。
        add("wall", box((WALL_X0, FIN_X[1]), wall_y, wall_z), "wall"),
        bevel_edge("wall_end", "y", (WALL_X0, wall_z[1]), wall_z[1] - SENSOR_Z0, wall_y, ("plus_x", "minus_z")),
        add("band", box((SHELF_X1, FIN_X[1]), (AXIS_Y + SHELF_Y0, wall_y[1]), shelf_z), "rib"),
        hole("hub_center", "x", (AXIS_Y, AXIS_Z), HUB_CENTER_D, hub),
    ]
    # ホイールへのピン穴 4 個 (使うのは向かい合う 2 個) とつばのざぐり
    for k in range(4):
        a = math.radians(90 * k)
        center = (AXIS_Y + SV_WHEEL_HOLE_R * math.cos(a), AXIS_Z + SV_WHEEL_HOLE_R * math.sin(a))
        features.append(hole(f"wheel_pin_{k}", "x", center, PIN_D, hub))
        features.append(hole(f"wheel_pin_{k}_cb", "x", center, CB_D, (HUB_X1 - CB_H, HUB_X1)))
    for x in WALL_TIE_X:
        for s in (1, -1):
            zc = AXIS_Z + s * TIE_DZ
            features.append(cut(f"wall_tie_{x:g}_{'p' if s > 0 else 'n'}",
                                box((x - TIE_SLOT[0] / 2, x + TIE_SLOT[0] / 2), wall_y,
                                    (zc - TIE_SLOT[1] / 2, zc + TIE_SLOT[1] / 2))))
    # センサの LEGO 穴へのピン穴とつばのざぐり (棚の上面側)。印刷時に上になる +x 側を屋根にする。
    for s in (1, -1):
        center = (s * S_HOLE_DX, S_HOLE_Y)
        tag = "p" if s > 0 else "n"
        features += teardrop(f"sensor_pin_{tag}", "z", center, PIN_D, (SENSOR_Z0 - BOSS_D, SENSOR_Z0), "plus_x")
        features += teardrop(f"sensor_pin_{tag}_cb", "z", center, CB_D, (SENSOR_Z0 - CB_H, SENSOR_Z0), "plus_x")
    return tuple(features)


def plan(up):
    return ManufacturingPlan(id="fdm", process=FDM, source=FDM_SOURCE, orientation=Orientation(up=up))


def printed_parts(pos=1, flip=False):
    """印刷部品。flip は後側ユニットの腕を前側の座標へ移した形 (上下反転) にする。"""
    arm = arm_features()
    if flip:
        arm = tuple(Feature(f.id, mirror_shape(f.shape, "z", AXIS_Z), f.role, f.operation) for f in arm)
    return (
        Part("bracket", bracket_features(), manufacturing=(plan("plus_y"),), adopted="fdm"),
        Part("servo_holder", holder_features(pos), manufacturing=(plan("plus_y"),), adopted="fdm"),
        Part("sensor_arm", arm, manufacturing=(plan("plus_x"),), adopted="fdm"),
    )


# ---- 相手部品 ----
def servo_shapes(pos):
    """サーボ本体 (軸の台座までを直方体とみなす)、取付耳の高さの占有域、ケーブル出口。"""
    zc = clamp_zc(pos)
    end = zc - pos * SG90_LEN / 2         # 軸側の本体端
    tip = zc - pos * (CLAMP_LEN / 2 + SV_CABLE_LEN)
    return {
        "servo_body": box((WHEEL_IN_X, CLAMP_X0), (CLAMP_BACK_Y + SG90_BACK, CLAMP_BACK_Y + SG90_BACK + SG90_THK),
                          (zc - SG90_LEN / 2, zc + SG90_LEN / 2)),
        # 取付耳と配線のある上部は、付属の金具の外形 (長さ 40、奥行き 16.6) いっぱいを占めるとみなす
        "servo_upper": box((WHEEL_IN_X, CLAMP_X0 - SG90_TAB_MIN), (CLAMP_BACK_Y, CLAMP_BACK_Y + CLAMP_DEPTH),
                           (zc - CLAMP_LEN / 2, zc + CLAMP_LEN / 2)),
        "servo_cable_exit": box(SV_CABLE_X, (CLAMP_BACK_Y + SV_CABLE_Y[0], CLAMP_BACK_Y + SV_CABLE_Y[1]),
                                (min(end, tip), max(end, tip))),
    }


def servo_route_shapes(pos):
    """サーボケーブルの想定経路: 出口の先から +x へ出して台座の +x 端の先で後ろへ曲げ、
    台座の厚さの中央 (フィン根元の結束位置の真下) で +x へ回し、フィンの +x 面に沿って結束位置まで上げる。

    首振りで腕と Grove ケーブルが通る範囲 (チルト軸から前方 ±100° の扇形) の外か、その内側の半径を通す。
    """
    h = SV_ROUTE_HALF
    tip = clamp_zc(1) - (CLAMP_LEN / 2 + SV_CABLE_LEN)
    z = (tip, tip + 2 * h)
    y0 = CLAMP_BACK_Y + sum(SV_CABLE_Y) / 2
    y1 = ARM_FACE_Y + BR_T / 2
    x0 = sum(SV_CABLE_X) / 2
    x1 = FIN_X[1] + h
    shapes = {
        "servo_route_out": box((x0 - h, SV_ROUTE_X + h), (y0 - h, y0 + h), z),
        "servo_route_back": box((SV_ROUTE_X - h, SV_ROUTE_X + h), (y1 - h, y0 + h), z),
        "servo_route_side": box((SV_ROUTE_X - h, x1 + h), (y1 - h, y1 + h), z),
        "servo_route_up": box((x1 - h, x1 + h), (y1 - h, y1 + h), (z[0], AXIS_Z + h)),
    }
    if pos < 0:
        shapes = {k: mirror_shape(v, "z", AXIS_Z) for k, v in shapes.items()}
    return shapes


def sensor_shapes():
    """センサのケースを包む直方体と Grove プラグ (前側、チルト 0)。"""
    back = AXIS_Y + SENSOR_BACK
    return {
        "sensor": box((-S_WID / 2, S_WID / 2), (back, back + S_LEN), (SENSOR_Z0, SENSOR_Z0 + S_THK)),
        "grove_plug": box((-PLUG_W / 2, PLUG_W / 2), (back - PLUG_OUT, back + PLUG_IN),
                          (SENSOR_Z0 + S_THK - PLUG_H, SENSOR_Z0 + S_THK)),
    }


def grove_cable_shapes():
    """センサ腕に沿う Grove ケーブル (前側、チルト 0): プラグから後ろへ出して壁の後面へ回し、壁に沿って +x へ、
    壁の端でフィンの +x 面へ曲げる。チルト軸の近くでフィンに結束する部分は腕と一緒に回らないため含めない。
    """
    r = CABLE_R
    behind = AXIS_Y + WALL_Y0
    plug_z = SENSOR_Z0 + S_THK - PLUG_H / 2
    # フィンの外形はチルト軸から半径 fin_r 以内にある。腕と一緒に回る部分はその外に置く。
    fin_r = math.hypot(AXIS_Y - ARM_FACE_Y, FIN_H / 2)
    return {
        "grove_from_plug": box((-r, r), (behind - 2 * r, AXIS_Y + SENSOR_BACK - PLUG_OUT),
                               (AXIS_Z - r, max(AXIS_Z + r, plug_z + r))),
        "grove_along_wall": box((-r, CABLE_X + r), (behind - 2 * r, behind), (AXIS_Z - r, AXIS_Z + r)),
        "grove_along_fin": box((CABLE_X - r, CABLE_X + r), (AXIS_Y + fin_r + TILT_CLEARANCE + 0.1, behind),
                               (AXIS_Z - r, AXIS_Z + r)),
    }


def robot_shapes():
    """BALA2 Fire の外形 (公式写真からの推定値)。"""
    shapes = {"robot_body": box((-BODY_HALF, BODY_HALF), (-BODY_HALF, BODY_HALF), (BASE_Z, TOP_Z))}
    for tag, y in (("front", (BODY_HALF, ARM_FACE_Y)), ("rear", (-ARM_FACE_Y, -BODY_HALF))):
        shapes[f"robot_arm_{tag}"] = box((-ARM_HALF_W, ARM_HALF_W), y, ARM_Z)
    for tag, x in (("right", (WHEEL_X_IN, WHEEL_X_OUT)), ("left", (-WHEEL_X_OUT, -WHEEL_X_IN))):
        shapes[f"robot_wheel_{tag}"] = Cylinder("x", (0.0, WHEEL_R), WHEEL_R, x)
    return shapes


def robot_keepouts():
    """keepout は直方体だけを取るため、車輪は外接する直方体で置く (安全側)。"""
    shapes = robot_shapes()
    for k, v in shapes.items():
        if isinstance(v, Cylinder):
            (cy, cz), r = v.center, v.radius
            shapes[k] = box(v.span, (cy - r, cy + r), (cz - r, cz + r))
    return shapes


def servo_wheel_shape():
    return Cylinder("x", (AXIS_Y, AXIS_Z), SV_WHEEL_D / 2, (WHEEL_OUT_X, WHEEL_IN_X))


def moving_shapes(flip=False):
    """センサ腕と一緒に回る相手部品。サーボホイールはチルト軸と同軸の円板で、回しても占める領域が
    変わらないため含めず、固定部品と重ならないことを build.py で別に確かめる。"""
    shapes = {**sensor_shapes(), **grove_cable_shapes()}
    if flip:
        shapes = {k: mirror_shape(v, "z", AXIS_Z) for k, v in shapes.items()}
    return shapes


def fixed_shapes(pos):
    return {**servo_shapes(pos), **servo_route_shapes(pos), **robot_keepouts()}


def keepouts(pos=1, flip=False):
    items = [Keepout(k, s, TOUCH) for k, s in fixed_shapes(pos).items()]
    items += [Keepout(k, s, TOUCH, attached_to="sensor_arm") for k, s in moving_shapes(flip).items()]
    return tuple(items)


def tilt_joint():
    return Joint(
        "tilt", part="sensor_arm", base="servo_holder",
        kind=RevoluteJoint("x", (AXIS_Y, AXIS_Z), TILT_RANGE, contact_radius_mm=SV_WHEEL_D / 2),
        clearance_mm=TILT_CLEARANCE,
    )


def unit_model(pos=1, flip=False, voxel_mm=0.2):
    """1 ユニット分の検査用モデル。造形の検査 (support_free など) は前側・金具位置 1 のモデルで行う。"""
    default = Policy().required
    return Model(
        parts=printed_parts(pos, flip),
        keepouts=keepouts(pos, flip),
        joints=(tilt_joint(),),
        policy=Policy(min_feature_mm=MIN_FEATURE, voxel_mm=voxel_mm, min_neck_mm=1.2,
                      required=(*default, "mechanism_motion")),
    )


def variants():
    """検査する組み合わせ: (名前, 金具の位置, 後側か)。"""
    return [(f"{'rear' if flip else 'front'}_pos{pos:+d}", pos, flip)
            for flip in (False, True) for pos in SERVO_POSITIONS]


# ---- 表示用の外形 (組み立て手順ページ) ----
def sensor_display_features():
    """角の丸み、LEGO 穴、受光窓と Grove 端子の切り欠きを付けたセンサ外形。"""
    back = AXIS_Y + SENSOR_BACK
    x, y, z = (-S_WID / 2, S_WID / 2), (back, back + S_LEN), (SENSOR_Z0, SENSOR_Z0 + S_THK)
    features = [add("case", box(x, y, z), "base")]
    for sx in (0, 1):
        for sy in (0, 1):
            features.append(Feature(f"corner_{sx}{sy}", Fillet("z", (x[sx], y[sy]), S_CORNER_R, z,
                                                               ("plus_x" if sx == 0 else "minus_x",
                                                                "plus_y" if sy == 0 else "minus_y")),
                                    "generic", "cut"))
    for s in (1, -1):
        features.append(hole(f"lego_{'p' if s > 0 else 'n'}", "z", (s * S_HOLE_DX, S_HOLE_Y), S_HOLE_D, z))
    features.append(cut("window", box((-WIN_SIZE[0] / 2, WIN_SIZE[0] / 2), (y[1] - 1, y[1]),
                                      (AXIS_Z - WIN_SIZE[1] / 2, AXIS_Z + WIN_SIZE[1] / 2))))
    features.append(cut("grove", box((-PLUG_W / 2, PLUG_W / 2), (back, back + PLUG_IN), (z[1] - PLUG_H, z[1]))))
    return tuple(features)


def display_parts():
    """組み立て手順ページと確認画像に使う相手部品の外形 (前側、組立位置、金具位置 1)。"""
    servo = servo_shapes(1)
    zc = clamp_zc(1)
    end = zc - SG90_LEN / 2
    tip = zc - (CLAMP_LEN / 2 + SV_CABLE_LEN)
    robot = robot_shapes()
    return {
        "servo": (add("body", servo["servo_body"], "base"),
                  add("cable", box(SV_CABLE_X, (CLAMP_BACK_Y + SV_CABLE_Y[0], CLAMP_BACK_Y + SV_CABLE_Y[1]),
                                   (tip, end)))),
        "servo_wheel": (add("wheel", servo_wheel_shape(), "base"),),
        "sensor": sensor_display_features(),
        "robot": tuple(add(k, v, "base") for k, v in robot.items()),
    }


def display_model():
    parts = tuple(Part(k, v) for k, v in display_parts().items())
    return Model(parts=parts, policy=Policy(voxel_mm=1.0, required=()))
