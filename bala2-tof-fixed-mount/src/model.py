"""BALA2 Fire 用の水平固定 Unit Mini ToF-90° マウントの typedsolid モデル。

印刷部品 holder を前側ユニットの組立位置 (車体座標) で定義し、相手部品 (センサ・Grove プラグと
ケーブル・BALA2) を keepout で置く。Grove ケーブルの曲げの区間は円弧のため keepout (直方体) に入れず、
build.py で掃引した立体として OCCT の距離で確かめる。
"""
from __future__ import annotations

import math

from typedsolid import (Box, Chamfer, Clearance, Cylinder, Fdm, Feature, Keepout, ManufacturingPlan, Model,
                        Orientation, Part, Policy, Sweep, hole, inner_chamfer)

from params import *  # noqa: F403  寸法の一覧は params.py にある

AXES = ("x", "y", "z")
TOUCH = Clearance(default=0.0)
FDM = Fdm(min_wall_mm=0.6, overhang_angle_deg=45.0, bridge_max_mm=5.0)
FDM_SOURCE = "Bambu Lab A2L、0.4 mm ノズル、PLA。45° までの張り出しと 5 mm までのブリッジを支持なしで造形する"
PRINT_UP = "plus_y"        # アームに当てる面を下にして印刷する


def box(x, y, z):
    return Box((x[0], y[0], z[0]), (x[1], y[1], z[1]))


def add(id, shape, role="generic"):
    return Feature(id, shape, role, "add")


def cut(id, shape, role="generic"):
    return Feature(id, shape, role, "cut")


def _direction(index, sign):
    return ("plus_" if sign > 0 else "minus_") + AXES[index]


def teardrop(id, axis, center, diameter, span, up):
    """軸平行の横穴。印刷時に上になる側 (up) を 45° の屋根にし、頂部を半径の TEARDROP_CUT 倍で平らに落とす。"""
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
    features = [cut(f"{id}_bore", Cylinder(axis, center, r, span), "mount"),
                cut(f"{id}_roof", Box(tuple(roof_min), tuple(roof_max)), "mount")]
    for side in (1, -1):
        toward = [None, None]
        toward[slot] = _direction(up_index, up_sign)
        toward[lateral_slot] = _direction(plane[lateral_slot], side)
        features.append(cut(f"{id}_roof_{'p' if side > 0 else 'n'}",
                            Chamfer(axis, at(h0, side * w1), (h1 - h0, h1 - h0), span, tuple(toward)), "mount"))
    return features


def holder_features():
    """アームの面に当てる板と、前へ出した棚。板はアームの穴 4 個にピンで留め、センサは棚のボスにピン 2 本で留める。"""
    shelf_z = (SENSOR_Z0 - SHELF_T, SENSOR_Z0)
    boss_z = (SENSOR_Z0 - BOSS_D, SENSOR_Z0)
    features = [
        add("plate", box((-PLATE_X, PLATE_X), PLATE_Y, PLATE_Z), "base"),
        add("shelf", box((-SHELF_X, SHELF_X), (PLATE_Y[1], SENSOR_FRONT_Y), shelf_z), "base"),
        # 板の前面と棚の下面の内角を埋め、棚の付け根の曲げの応力集中を下げる
        inner_chamfer("gusset", "x", (PLATE_Y[1], shelf_z[0]), GUSSET, (-SHELF_X, SHELF_X),
                      ("plus_y", "minus_z"), "rib"),
        add("boss", box((-BOSS_X, BOSS_X), BOSS_Y, boss_z), "mount"),
        # 印刷時に下を向くボスの後面を 45° に落とす
        inner_chamfer("boss_slope", "x", (BOSS_Y[0], shelf_z[0]), BOSS_D - SHELF_T, (-BOSS_X, BOSS_X),
                      ("minus_y", "minus_z"), "mount"),
    ]
    for sx in (1, -1):
        for k, zz in enumerate(PLATE_PIN_Z):
            name = f"arm_pin_{'p' if sx > 0 else 'n'}{k}"
            center = (sx * ARM_HOLE_X, zz)
            features.append(hole(name, "y", center, PIN_D, PLATE_Y))
            features.append(hole(f"{name}_cb", "y", center, CB_D, (ARM_FACE_Y, ARM_FACE_Y + CB_H)))
        tag = "p" if sx > 0 else "n"
        center = (sx * S_HOLE_DX, S_HOLE_Y)
        features += teardrop(f"sensor_pin_{tag}", "z", center, PIN_D, boss_z, PRINT_UP)
        features += teardrop(f"sensor_pin_{tag}_cb", "z", center, CB_D, (SENSOR_Z0 - CB_H, SENSOR_Z0), PRINT_UP)
    return tuple(features)


def holder_part():
    plan = ManufacturingPlan(id="fdm", process=FDM, source=FDM_SOURCE, orientation=Orientation(up=PRINT_UP))
    return Part("holder", holder_features(), manufacturing=(plan,), adopted="fdm")


# ---- 相手部品 (前側ユニット) ----
def sensor_shapes():
    back = SENSOR_BACK_Y
    return {
        "sensor": box((-S_WID / 2, S_WID / 2), (back, SENSOR_FRONT_Y), (SENSOR_Z0, SENSOR_Z0 + S_THK)),
        "grove_plug": box((-PLUG_W / 2, PLUG_W / 2), (back - PLUG_OUT, back + PLUG_IN),
                          (SENSOR_Z0 + S_THK - PLUG_H, SENSOR_Z0 + S_THK)),
    }


def cable_straight_shapes():
    """Grove ケーブルの直線の区間: プラグから後ろへ出る部分と、曲げたあと上へ立てる部分。"""
    r = CABLE_R
    return {
        "grove_out": box((-r, r), (RISER_Y + CABLE_BEND_R, SENSOR_BACK_Y - PLUG_OUT), (PLUG_Z - r, PLUG_Z + r)),
        "grove_riser": box((-r, r), (RISER_Y - r, RISER_Y + r), (PLUG_Z + CABLE_BEND_R, CABLE_TOP_Z)),
    }


def cable_path(samples=19):
    """Grove ケーブルの中心線 (前側): プラグ → 直線 → 半径 CABLE_BEND_R で上へ曲げる → BALA2 の上面の高さまで。"""
    pts = [(0.0, SENSOR_BACK_Y - PLUG_OUT, PLUG_Z)]
    cy, cz = RISER_Y + CABLE_BEND_R, PLUG_Z + CABLE_BEND_R
    for k in range(samples):
        a = math.radians(-90 - 90 * k / (samples - 1))
        pts.append((0.0, cy + CABLE_BEND_R * math.cos(a), cz + CABLE_BEND_R * math.sin(a)))
    pts.append((0.0, RISER_Y, CABLE_TOP_Z))
    return pts


def robot_shapes():
    """BALA2 Fire の外形 (公式写真からの推定値)。bala2-tof-mount と同じ。"""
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


def plug_sweep():
    """センサを棚に留めたまま Grove プラグを抜き差しする経路。プラグの外に出た部分の左右と上に指の厚さ
    FINGER を足した包絡を、差し込みの深さ PLUG_IN だけ後ろへ動かす。"""
    back = SENSOR_BACK_Y
    envelope = box((-PLUG_W / 2 - FINGER, PLUG_W / 2 + FINGER), (back - PLUG_OUT, back),
                   (SENSOR_Z0 + S_THK - PLUG_H, SENSOR_Z0 + S_THK + FINGER))
    return Sweep("grove_plug_pull", "minus_y", shape=envelope, distance_mm=PLUG_IN)


def model(voxel_mm=0.2):
    items = {**sensor_shapes(), **cable_straight_shapes(), **robot_keepouts()}
    return Model(parts=(holder_part(),), keepouts=tuple(Keepout(k, s, TOUCH) for k, s in items.items()),
                 sweeps=(plug_sweep(),),
                 policy=Policy(min_feature_mm=MIN_FEATURE, voxel_mm=voxel_mm, min_neck_mm=1.2))
