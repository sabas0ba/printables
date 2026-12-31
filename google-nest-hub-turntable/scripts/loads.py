"""荷重と動きの検査。

- typedsolid の線形弾性解析: 回転板が本体の重さ (公式の 558 g) と自重を、すべり面で受けるときの応力とたわみ。
  格子を細かくしても値が収束しないときは、下段の円板を片持ちの帯とみなした手計算の上限 (plate_estimate) で判定する。
- typedsolid の転倒解析: 台座、回転板、本体を合わせた重心と、机の上での静的な転倒角。
- 手で押したときの力の境目 (剛体のつり合い): 本体の上端を水平に押したとき、回転板がすべり面の縁を支点に浮く力、
  組全体が台座の縁を支点に倒れる力、回転板が回り出す力。机に直に置いた本体が倒れる力も並べる。

本体の重心は公式の情報がないので、底面の中心の真上、高さの半分にあると仮定する (HUB_COM_HEIGHT_RATIO)。
画面を触る力は計測の文献 (TOUCH_SOURCE) の平均と標準偏差を使い、画面の端を触ったときに回転板が回り出すか、
傾くかを求める。画面の端で回ることは利用者が許容しているので、結果は報告だけで判定はしない。
"""
import dataclasses
import json
import math

import numpy as np
import cadquery as cq
from typedsolid import Analyses, Box, Elastic, Force, Material, Payload, StabilityCase, StructuralCase
from typedsolid.cadquery import build

import params as P
import model

GRAVITY = 9.81
HUB_COM_HEIGHT_RATIO = 0.5    # 本体の重心の高さ / 本体の高さ (仮定)
VOXEL = 2.0                   # mm, 解析の格子 (typedsolid は 2 倍と 4 倍の格子でも解いて収束を見る。1 mm は未知数の上限を超える)
SAFETY_FACTOR = 2.0
DESK_FRICTION = 0.3           # 台座の下面 (PLA) と机の摩擦係数 (仮定。机の材料で変わる)
MAX_DEFLECTION = 0.1          # mm, すべり面の外の隙間 (1 mm 以上) に比べて十分小さい量

# 画面を触る力: タブレットでの計測 (13 人)、合力の平均と標準偏差 (N)
TOUCH_SOURCE = "https://www.pubmed.gov/28314216/ (Elsevier 2017、指先の力の計測、13 人)"
TAP_N = (0.50, 0.09)
SLIDE_N = (1.18, 0.47)        # スライドの 4 方向のうち最大の平均
# 画面の幅: 公式の仕様の 7 インチ (対角)、1024 x 600 px から
SCREEN_HALF_WIDTH = 7 * 25.4 * 1024 / math.hypot(1024, 600) / 2

# 公開データシートの値 (typedsolid の例と同じ): Prusament PLA Technical Data Sheet
PLA = Material(
    id="pla", name="PLA", source="Prusament PLA Technical Data Sheet (rho=1240 kg/m3, E=2300 MPa)",
    allowable_strain=0.015, elastic=Elastic(youngs_modulus_mpa=2300.0, poisson_ratio=0.35),
    allowable_stress_mpa=30.0, interlayer_allowable_stress_mpa=14.0, thermal_conductivity_w_per_mk=0.13,
    density_kg_per_m3=1240.0, thermal_expansion_per_k=6.8e-5)


def _z0(kit):
    return P.PLATTER_Z0 if kit.name == "new" else P.B_PLATTER_Z0


def analysis_model(kit, width, depth, shift):
    seat = kit.seat
    base = model.foot_model(kit, width, depth, shift, VOXEL)
    parts = tuple(dataclasses.replace(p, material=PLA.id) for p in base.parts)
    z0 = _z0(kit)
    a = kit.land[1] / math.sqrt(2)   # すべり面の円に内接する正方形 (支える面を小さく取る側)
    support = Box((-a, -a, z0 - 0.3), (a, a, z0 + 0.3))
    half = width / 2 + abs(shift)
    front = Box((-half, P.SEAT_FLOOR_DEPTH / 2 - 1.0, seat.deck_z - 0.5), (half, seat.in_y + 1.0, seat.top_z + 0.5))
    rear = Box((-half, -seat.in_y - 1.0, seat.deck_z - 0.5), (half, -P.SEAT_FLOOR_DEPTH / 2 + 1.0, seat.top_z + 0.5))
    weight = P.HUB_MASS_G / 1000 * GRAVITY
    structural = StructuralCase(
        "hub_weight", "platter", supports=(support,),
        forces=(Force(front, (0.0, 0.0, -weight / 2)), Force(rear, (0.0, 0.0, -weight / 2))),
        safety_factor=SAFETY_FACTOR, max_deflection_mm=MAX_DEFLECTION, voxel_mm=VOXEL,
        acceleration_m_per_s2=(0.0, 0.0, -GRAVITY))
    hub_z = seat.deck_z + seat.rest_height(depth) + P.HUB_HEIGHT * HUB_COM_HEIGHT_RATIO
    stability = StabilityCase("on_desk", ("base", "platter"), min_tip_angle_deg=0.0,
                              payloads=(Payload("nest_hub", P.HUB_MASS_G, (shift, 0.0, hub_z)),), voxel_mm=VOXEL)
    return dataclasses.replace(
        base, parts=parts, materials=(PLA,), analyses=Analyses(structural=(structural,), stability=(stability,)),
        policy=dataclasses.replace(base.policy, required=(*base.policy.required, "strength", "stability")))


def _checks(result, prefix):
    return [c for c in result.report["checks"] if str(c.get("target", "")).startswith(prefix)]


def com(shape):
    c = cq.Shape.centerOfMass(shape)
    return np.array([c.x, c.y, c.z])


def plate_estimate(kit, platter):
    """回転板の下段の円板を、すべり面の外縁から片持ちの帯とみなした曲げ応力とたわみの上限 (手計算)。

    本体と回転板 (中実) の重さの全部が円板の外縁にかかり、すべり面の外縁の円周で受けるとする。円板の上に
    載る受け皿の台の剛さは数えない。どちらも応力とたわみを大きく見積もる側。
    """
    r_in = kit.land[1]
    r_out, t = ((P.PLATTER_RADIUS, P.PLATTER_THICKNESS) if kit.name == "new"
                else (P.B_DISC_RADIUS, P.B_DISC_TOP - P.B_PLATTER_Z0))
    load = (P.HUB_MASS_G + platter.Volume() / 1000 * P.PLA_DENSITY) / 1000 * GRAVITY
    moment = load * (r_out - r_in) / (2 * math.pi * r_in)        # N·mm / mm
    stress = 6 * moment / t ** 2                                   # MPa
    limit = PLA.interlayer_allowable_stress_mpa / SAFETY_FACTOR   # 層の間の許容値で見る (小さい側)
    # 幅 1 mm の片持ち梁の先端に q = load / (2π r_in) がかかるときのたわみ q L^3 / (3 E I)、I = t^3 / 12
    q = load / (2 * math.pi * r_in)
    span = r_out - r_in
    deflection = 4 * q * span ** 3 / (PLA.elastic.youngs_modulus_mpa * t ** 3)
    return {"load_N": round(load, 2), "support_radius_mm": r_in, "edge_radius_mm": r_out, "thickness_mm": round(t, 2),
            "bending_stress_MPa": round(stress, 3), "limit_MPa": limit,
            "deflection_mm": round(deflection, 4), "deflection_limit_mm": MAX_DEFLECTION,
            "passed": stress < limit and deflection < MAX_DEFLECTION}


def desk_contact(base):
    """台座の下面の、机に接する面 (最も低い下向きの面) の面積 [mm2] と、摩擦の有効半径 (∫r dA / A) [mm]。"""
    z_min = base.BoundingBox().zmin
    area = moment = 0.0
    for face in base.Faces():
        bb = face.BoundingBox()
        if bb.zmax - z_min > 1e-6 or face.normalAt().z > -0.999:
            continue
        verts, tris = face.tessellate(0.05, 0.1)
        for i, j, k in tris:
            a, b, c = (np.array(verts[n].toTuple()[:2]) for n in (i, j, k))
            u, v = b - a, c - a
            t_area = abs(u[0] * v[1] - u[1] * v[0]) / 2
            area += t_area
            moment += t_area * np.linalg.norm((a + b + c) / 3)
    return float(area), float(moment / area)


def load_report(kit, platter, base, platter_mass_g, base_mass_g, friction_torque_nm, cache_dir):
    name, width, depth, shift = model.variants()[0]
    result = build(analysis_model(kit, width, depth, shift), cache_dir=cache_dir)
    fea = _checks(result, "hub_weight/")
    tip = _checks(result, "on_desk")
    failed = [c for c in fea + tip if c["status"] == "fail"]
    assert not failed, failed
    plate = plate_estimate(kit, platter)
    status = {c["target"].split("/")[1]: c["status"] for c in fea}
    # 解析が格子で収束しないとき (組 B) は、手計算の上限で判定する
    assert status.get("stress") == "pass" or plate["passed"], (fea, plate)
    assert status.get("deflection") == "pass" or plate["passed"], (fea, plate)

    seat = kit.seat
    g = GRAVITY / 1000
    rest = seat.deck_z + seat.rest_height(depth)
    hub = np.array([0.0, 0.0, rest + P.HUB_HEIGHT * HUB_COM_HEIGHT_RATIO])
    top = rest + P.HUB_HEIGHT
    m_p, m_b, m_h = platter_mass_g, base_mass_g, P.HUB_MASS_G
    moving = (m_p * com(platter) + m_h * hub) / (m_p + m_h)
    whole = (m_p * com(platter) + m_h * hub + m_b * com(base)) / (m_p + m_h + m_b)
    z0 = _z0(kit)
    off_moving = float(np.hypot(*moving[:2]))
    off_whole = float(np.hypot(*whole[:2]))
    w_moving = (m_p + m_h) * g
    w_whole = (m_p + m_h + m_b) * g
    bb = base.BoundingBox()
    base_r = min(bb.xmax, -bb.xmin, bb.ymax, -bb.ymin)   # 机に接する円の半径 (下面は円)
    rock = w_moving * (kit.land[1] - off_moving) / (top - z0)
    topple = w_whole * (base_r - off_whole) / top
    turn = friction_torque_nm / (P.HUB_WIDTH / 2 / 1000)
    bare = P.HUB_MASS_G * g * (P.FOOT_DEPTH[0] / 2) / P.HUB_HEIGHT
    r_in, r_out = kit.land
    r_eff = 2 / 3 * (r_out ** 3 - r_in ** 3) / (r_out ** 2 - r_in ** 2) / 1000
    friction_printed = P.FRICTION * w_moving * r_eff
    arm = (SCREEN_HALF_WIDTH + P.side_play(P.FOOT_WIDTH[0])) / 1000   # 本体が受け皿の中で最も横に寄った位置
    forces = {"tap_mean": TAP_N[0], "tap_mean_plus_2sd": TAP_N[0] + 2 * TAP_N[1],
              "slide_mean": SLIDE_N[0], "slide_mean_plus_2sd": SLIDE_N[0] + 2 * SLIDE_N[1]}
    touch = {name: {"force_N": round(f, 2), "torque_at_screen_edge_Nm": round(f * arm, 4),
                    "turns_with_printed_mass": f * arm > friction_printed,
                    "turns_with_solid_mass": f * arm > friction_torque_nm,
                    "rocks_platter_if_at_hub_top": f > rock}
             for name, f in forces.items()}
    contact_area, contact_r = desk_contact(base)
    desk_slip = DESK_FRICTION * w_whole * contact_r / 1000
    return {
        "desk_slip": {"desk_friction": DESK_FRICTION, "contact_area_mm2": round(contact_area, 0),
                      "contact_effective_radius_mm": round(contact_r, 1),
                      "base_slip_torque_Nm": round(desk_slip, 4),
                      "over_land_friction_solid_mass": round(desk_slip / friction_torque_nm, 2),
                      "note": "台座の下面の全体が机に接し、摩擦係数 0.3 (仮定) とした。回転板のすべり面の摩擦 (中実の質量) を上回れば、台座は机の上で止まったまま回転板が回る"},
        "assumptions": {"hub_com": "底面の中心の真上、本体の高さの半分 (一次情報なし)",
                        "push": "本体の上端を水平に押したときの境目の力。画面を触る力との比べは touch",
                        "masses": "台座と回転板は印刷の質量の概算 (外壁 1.2 mm、充填 15 %)、重心は中実の形の重心"},
        "plate_bending_upper_bound": plate,
        "fea_hub_weight": {c["target"].split("/")[1]: {"status": c["status"], "message": c["message"]} for c in fea},
        "stability_on_desk": [{"target": c["target"], "status": c["status"], "message": c["message"]} for c in tip],
        "com_mm": {"platter_and_hub": [round(v, 1) for v in moving], "whole": [round(v, 1) for v in whole]},
        "push_at_hub_top_N": {
            "platter_lifts_off_land": round(rock, 2),
            "whole_turntable_tips_over": round(topple, 2),
            "bare_hub_on_desk_tips_over": round(bare, 2),
        },
        "tangential_push_at_hub_side_to_turn_N": round(turn, 2),
        "hub_top_height_mm": round(top, 1),
        "touch": {"source": TOUCH_SOURCE, "screen_half_width_mm": round(SCREEN_HALF_WIDTH, 1),
                  "lever_arm_mm": round(arm * 1000, 1),
                  "friction_torque_Nm": {"printed_mass": round(friction_printed, 4), "solid_mass": round(friction_torque_nm, 4)},
                  "forces": touch,
                  "note": "力を全部画面に垂直とし、本体が受け皿の中で横に最も寄ったときの画面の端で受ける (回転軸から最も遠い)。画面の端で回ることは許容 (利用者の判断)"},
    }
