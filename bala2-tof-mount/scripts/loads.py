"""荷重の解析: センサ腕・台座・金具を typedsolid の線形弾性解析 (StructuralCase) で解く。

材料は Bambu Lab PLA Basic の技術データシートの値を使い、許容応力は積層方向 (Z) の引張強さとする。
データシートの試験片は充填 100% のため、解析した部品は充填 100% で印刷する前提である。

荷重ケース (前側ユニット、チルト 0、金具の位置 +1):
- 腕の自重とセンサ: 3 g の加速度を下向きに掛ける。倒立の揺れ (振幅数度、数 Hz) の加速度は 1 m/s² 未満で、
  3 g はそれを含む。
- 転倒: 車体が直立から前へ倒れ、センサ腕の先端が床に当たる。衝撃の力は、腕の先端の剛性 k を同じ解析で
  1 N を掛けて求め、倒れる運動エネルギー E をすべて腕のばねが受けるとして F = sqrt(2 k E) とする
  (サーボを剛とみなすため上限側)。
- 台座と金具: 転倒の力 F とそのチルト軸まわりのモーメントを、サーボを介して受ける。
"""
from __future__ import annotations

import json
import math
import sys
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))

from typedsolid import Analyses, Box, Cylinder, Elastic, Force, Material, Model, Policy, StructuralCase  # noqa: E402
from typedsolid.cadquery import build  # noqa: E402

import model  # noqa: E402
import params as P  # noqa: E402

G = 9.81
WORK = ROOT / ".work" / "loads"
OUTPUT = ROOT / "output" / "loads.json"

PLA = Material(
    "pla_basic", "Bambu Lab PLA Basic",
    "Bambu PLA Basic Technical Data Sheet: ヤング率 X-Y 2680 MPa・Z 2160 MPa、引張強さ X-Y 39 MPa・Z 35 MPa"
    " (ISO 527、充填 100%)、密度 1.24 g/cm³ (ISO 1183)。解析は小さい側の値を使う",
    elastic=Elastic(youngs_modulus_mpa=2160.0, poisson_ratio=0.35),
    allowable_stress_mpa=35.0,
    interlayer_allowable_stress_mpa=35.0,
    density_kg_per_m3=1240.0,
)
# ポアソン比はデータシートに無い。PLA の一般的な値 0.35 を置く (応力の分布への影響は小さい)。

SAFETY = 2.0
ROBOT_MASS_G = 161.0          # 公式の製品重量
UNIT_MASS_G = 32.9            # README の 1 ユニットの既知分
# 重心の高さは公式資料に無い。製品の高さ 65 mm (公式) を上限として置き、倒れるエネルギーを大きく見る。
CM_HEIGHT_MAX_MM = 65.0
TILT_USE = (-26.0, 100.0)     # 使うチルト角。下側は車体を立てたまま床に当たらない範囲 (README)
VOXEL = 0.4


def region(x, y, z):
    return Box((x[0], y[0], z[0]), (x[1], y[1], z[1]))


def ring_supports():
    """ハブの面のうち、ホイールの円板 (直径 24) が当たり、ピン穴の外にある環 (半径 10.6〜12) を 4 本の帯で拘束する。"""
    x = (P.HUB_X1 - 0.2, P.HUB_X1 + 0.2)
    a, b = 10.6, 12.0
    y0, z0 = P.AXIS_Y, P.AXIS_Z
    return (region(x, (y0 + a, y0 + b), (z0 - 6, z0 + 6)), region(x, (y0 - b, y0 - a), (z0 - 6, z0 + 6)),
            region(x, (y0 - 6, y0 + 6), (z0 + a, z0 + b)), region(x, (y0 - 6, y0 + 6), (z0 - b, z0 - a)))


def arm_supports(mode="both"):
    if mode == "ring":
        return ring_supports()
    """ホイールへのピン 2 本 (向かい合う 0 番と 2 番の穴) の穴の壁と、ホイールに当たるハブの面。"""
    items = [] if mode == "pins" else [region((P.HUB_X1 - 0.2, P.HUB_X1 + 0.2), (P.AXIS_Y - 12, P.AXIS_Y + 12), (P.AXIS_Z - 12, P.AXIS_Z + 12))]
    for k in (0, 2) if mode != "face" else ():
        a = math.radians(90 * k)
        cy, cz = P.AXIS_Y + P.SV_WHEEL_HOLE_R * math.cos(a), P.AXIS_Z + P.SV_WHEEL_HOLE_R * math.sin(a)
        r = P.PIN_D / 2 + 0.3
        items.append(region((P.HUB_X0 - 1, P.HUB_X1 + 1), (cy - r, cy + r), (cz - r, cz + r)))
    return tuple(items)


def arm_tip_region():
    """チルト 0 の転倒で床に当たる、棚の前端の下面。"""
    z0 = P.SENSOR_Z0 - P.SHELF_T
    return region((P.HUB_X0 - 1, P.SHELF_X1 + 1), (P.SENSOR_FRONT_Y - 3, P.SENSOR_FRONT_Y + 0.1), (z0 - 0.2, z0 + 0.2))


def sensor_seat_region():
    back = P.AXIS_Y + P.SENSOR_BACK
    z = P.SENSOR_Z0
    return region((-P.S_WID / 2, P.S_WID / 2), (back, back + P.S_LEN), (z - 0.2, z + 0.2))


def single_part_model(part, cases):
    part = replace(part, material=PLA.id)
    return Model(parts=(part,), materials=(PLA,), analyses=Analyses(structural=tuple(cases)),
                 policy=Policy(min_feature_mm=P.MIN_FEATURE, voxel_mm=0.2, required=("valid_solid", "strength")))


def run(part, cases, tag):
    result = build(single_part_model(part, cases), cache_dir=WORK / "typedsolid-cache")
    rows = {}
    for c in result.report["checks"]:
        if c["rule"] in ("strength", "deflection") or c["rule"].startswith("strength"):
            rows.setdefault(c.get("target", tag), []).append({"rule": c["rule"], "status": c["status"],
                                                             "message": c["message"],
                                                             "measured": c.get("measured")})
    return rows, result


def parts():
    """解析用の部品。ピンのつばのざぐり (深さ 0.8) は応力の経路に寄与しないが、格子の細分を拘束面に
    重ねるため除く (材料が 0.8 だけ増える向きの簡略化)。"""
    out = {}
    for p in model.printed_parts(1, False):
        out[p.id] = replace(p, features=tuple(f for f in p.features if not f.id.endswith("_cb")))
    return out


def _corners(shape):
    """直方体と円柱を包む直方体の 8 隅。面取りの三角は元の直方体の内側にあるため除いてよい。"""
    if isinstance(shape, Box):
        lo, hi = shape.min, shape.max
    elif isinstance(shape, Cylinder):
        ax = "xyz".index(shape.axis)
        (c0, c1), r = shape.center, shape.radius
        others = [i for i in range(3) if i != ax]
        lo, hi = [0.0] * 3, [0.0] * 3
        lo[ax], hi[ax] = shape.span
        lo[others[0]], hi[others[0]] = c0 - r, c0 + r
        lo[others[1]], hi[others[1]] = c1 - r, c1 + r
    else:
        return []
    return [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def unit_points(pos=1):
    """前側ユニットの、首振りで回る点と回らない点 (部品の足す形と相手部品の隅)。"""
    printed = {p.id: p for p in model.printed_parts(pos, False)}
    moving = [c for f in printed["sensor_arm"].features if f.operation == "add" for c in _corners(f.shape)]
    moving += [c for s in model.moving_shapes(False).values() for c in _corners(s)]
    fixed = [c for pid in ("bracket", "servo_holder") for f in printed[pid].features if f.operation == "add"
             for c in _corners(f.shape)]
    # 車輪は倒れる間も床に接したまま回るため除く
    fixed += [c for k, s in model.fixed_shapes(pos).items() if not k.startswith("robot_wheel")
              for c in _corners(s)]
    return moving, fixed


def _rot(y, z, cy, cz, a):
    c, s = math.cos(a), math.sin(a)
    return cy + (y - cy) * c - (z - cz) * s, cz + (y - cy) * s + (z - cz) * c


def _contact_pitch(points):
    """車軸まわりに前へ倒したとき、点の集まりが最初に床に触れる傾き (deg) とその点。"""
    best = (math.inf, None)
    for x, y, z in points:
        dy, dz = y, z - P.WHEEL_R
        rho = math.hypot(dy, dz)
        if rho <= P.WHEEL_R:
            continue
        # 点は車軸まわりの角 phi から減る向きに回り、phi = -asin(R / rho) で床に触れる。
        # 後ろ下の点 (phi + asin < 0) は前へ倒すと上がるため触れない。
        th = math.degrees(math.atan2(dz, dy) + math.asin(P.WHEEL_R / rho))
        if th < 0:
            continue
        best = min(best, (th, (x, y, z)), key=lambda t: t[0])
    return best


def fall_contacts(pos=1, step=2.0):
    """チルト角ごとに、前へ倒れて最初に床に触れる部分 (腕側か固定側か)、その傾き、腕の座標での床反力の向き。"""
    moving, fixed = unit_points(pos)
    fixed_th, fixed_pt = _contact_pitch(fixed)
    rows = []
    t = TILT_USE[0]
    while t <= TILT_USE[1] + 1e-9:
        a = math.radians(t)
        turned = [(x, *_rot(y, z, P.AXIS_Y, P.AXIS_Z, a)) for x, y, z in moving]
        th, pt = _contact_pitch(turned)
        if th <= fixed_th:
            # 腕の座標で、床の法線 (+z) は +y から 90° + 倒れ角 - チルト角 の向き
            rows.append({"tilt_deg": t, "pitch_deg": th, "hits": "sensor_arm", "dir_deg": 90 + th - t})
        else:
            rows.append({"tilt_deg": t, "pitch_deg": fixed_th, "hits": "fixed", "point": fixed_pt,
                         "arm_pitch_deg": th})
        t += step
    return rows


def fall_energy_nmm(pitch_deg):
    """直立で静止した車体が前へ倒れ、傾き pitch_deg で床に触れるまでに得る運動エネルギー (N·mm)。
    重心は車軸の真上、高さは上限の CM_HEIGHT_MAX_MM とする。"""
    m = (ROBOT_MASS_G + 2 * UNIT_MASS_G) / 1000
    return m * G * (CM_HEIGHT_MAX_MM - P.WHEEL_R) * (1 - math.cos(math.radians(pitch_deg)))


SENSOR_MASS_G = 1.7           # 公式ドキュメント
ACCEL_G = 3.0                 # 倒立の揺れと走行の加減速を含めて見る加速度 (重力込み)
SG90_STALL_NM = 1.6 * G / 100  # 仕様表のトルク 1.6 kg·cm (4.8 V)


def gravity_case():
    """腕の自重とセンサの重さに 3 g を下向きに掛ける (チルト 0、腕が水平で軸まわりの腕の長さが最大)。"""
    a = (0.0, 0.0, -ACCEL_G * G)
    sensor = Force(sensor_seat_region(), (0.0, 0.0, -SENSOR_MASS_G / 1000 * ACCEL_G * G))
    return StructuralCase("arm_3g", "sensor_arm", ring_supports(), forces=(sensor,), safety_factor=SAFETY,
                          acceleration_m_per_s2=a, voxel_mm=VOXEL, max_deflection_mm=0.5)


def servo_torque_nm(arm_mass_g, arm_cm_y):
    """3 g で腕とセンサがチルト軸に掛けるトルク。センサは座面の中心にあるとする。"""
    sensor_y = P.AXIS_Y + P.SENSOR_BACK + P.S_LEN / 2
    moment = arm_mass_g * (arm_cm_y - P.AXIS_Y) + SENSOR_MASS_G * (sensor_y - P.AXIS_Y)
    return moment / 1000 * ACCEL_G * G / 1000


def main():
    WORK.mkdir(parents=True, exist_ok=True)
    arm = parts()["sensor_arm"]
    rows, result = run(arm, (gravity_case(),), "arm_3g")
    checks = [{k: c[k] for k in ("target", "status", "message")} for c in result.report["checks"]
              if c["rule"] == "strength"]
    for c in checks:
        print(c["target"], c["status"], c["message"][:400])
    print(json.dumps({k: v for k, v in result.report.items() if k in ("mass", "mass_properties")}, ensure_ascii=False)[:600])


if __name__ == "__main__":
    main()

