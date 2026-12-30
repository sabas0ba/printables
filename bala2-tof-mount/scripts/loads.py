"""荷重の解析: センサ腕を typedsolid の線形弾性解析 (StructuralCase) で解き、金具・ピン・サーボを手計算で確かめる。

材料は Bambu Lab PLA Basic の技術データシートの値を使い、許容応力は積層方向 (Z) の引張強さとする。
データシートの試験片は充填 100% のため、印刷部品は充填 100% で印刷する前提である。

荷重 (前側ユニット、チルト 0 で腕が水平、金具の位置 +1):
- 腕の自重とセンサの重さに、下向き 3 g の加速度を掛ける。倒立の揺れと走行の加減速の大きさは公式資料に無く、
  実機でしか分からないため、重力の 3 倍を置いて安全率 2 で判定する。
- 転倒時の衝撃は考慮しない (利用者の指示)。
- 金具とピン: 同じ 3 g の重さによる、BALA2 のアームの面と金具の締め付け面でのモーメントを、面の下端を支点に
  ピンの引き抜きで受けるとして各ピンの力を求める。印刷したピンが LEGO の穴から抜ける力は一次情報が無い。
- サーボ: 腕とセンサがチルト軸に掛けるトルクを、仕様表の停動トルクと比べる。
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

from typedsolid import Analyses, Box, Elastic, Force, Material, Model, Policy, StructuralCase  # noqa: E402
import cadquery as cq  # noqa: E402
from typedsolid.cadquery import _shape_of, build  # noqa: E402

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


SENSOR_MASS_G = 1.7           # 公式ドキュメント
ACCEL_G = 3.0                 # 倒立の揺れと走行の加減速を含めて見る加速度 (重力込み)
SG90_STALL_NM = 1.6 * G / 100  # 仕様表のトルク 1.6 kg·cm (4.8 V)


def gravity_case():
    """腕の自重とセンサの重さに 3 g を下向きに掛ける (チルト 0、腕が水平で軸まわりの腕の長さが最大)。"""
    a = (0.0, 0.0, -ACCEL_G * G)
    sensor = Force(sensor_seat_region(), (0.0, 0.0, -SENSOR_MASS_G / 1000 * ACCEL_G * G))
    return StructuralCase("arm_3g", "sensor_arm", ring_supports(), forces=(sensor,), safety_factor=SAFETY,
                          acceleration_m_per_s2=a, voxel_mm=VOXEL, max_deflection_mm=0.5)


SERVO_MASS_G = 9.0             # 公式ドキュメント


def unit_masses():
    """前側ユニットの質量 (g) と重心の y。印刷部品は充填 100% の体積と密度 1.24 から、サーボは本体の箱の中心。"""
    data = json.loads(model.unit_model(1, False).to_json())
    out = {}
    for part in data["parts"]:
        shape = _shape_of(part["features"])
        out[part["id"]] = (shape.Volume() * PLA.density_kg_per_m3 * 1e-6, cq.Shape.centerOfMass(shape).y)
    body = model.servo_shapes(1)["servo_body"]
    out["servo"] = (SERVO_MASS_G, (body.min[1] + body.max[1]) / 2)
    out["sensor"] = (SENSOR_MASS_G, P.AXIS_Y + P.SENSOR_BACK + P.S_LEN / 2)
    return out


def pin_pull(masses, parts_beyond, face_y, pin_z, pivot_z):
    """3 g の下向きの重さが面 face_y の前にあるとき、x 軸まわりのモーメントを面の下端 pivot_z を支点に
    ピンの引き抜き力で受けるとして、各ピンの力 (N)。力は支点からの高さに比例して分かれるとする。"""
    moment = sum(masses[k][0] * (masses[k][1] - face_y) for k in parts_beyond) / 1000 * ACCEL_G * G
    arms = [z - pivot_z for z in pin_z]
    scale = moment / sum(a * a for a in arms)
    return moment, [scale * a for a in arms]


def hand_checks(masses):
    """金具とピンの手計算。ピンの引き抜きに耐える力は一次情報がなく、実機でしか分からない。"""
    weight = sum(m for m, _ in masses.values()) / 1000 * ACCEL_G * G
    arm_m, arm_pins = pin_pull(masses, ("bracket", "servo_holder", "sensor_arm", "servo", "sensor"),
                               P.ARM_FACE_Y, P.ARM_HOLE_Z, P.ARM_Z[0])
    zc = P.clamp_zc(1)
    clamp_z = (zc - P.CLAMP_HOLE_P / 2, zc + P.CLAMP_HOLE_P / 2)
    clamp_m, clamp_pins = pin_pull(masses, ("servo_holder", "sensor_arm", "servo", "sensor"),
                                   P.CLAMP_BACK_Y, clamp_z, clamp_z[0])
    pin_area = math.pi * (P.PIN_D / 2) ** 2
    torque = sum(masses[k][0] * (masses[k][1] - P.AXIS_Y) for k in ("sensor_arm", "sensor")) / 1000 * ACCEL_G * G / 1000
    return {
        "unit_weight_3g_n": round(weight, 3),
        "arm_face_moment_3g_nmm": round(arm_m, 2), "arm_pin_pull_3g_n": [round(f, 3) for f in arm_pins],
        "clamp_face_moment_3g_nmm": round(clamp_m, 2), "clamp_pin_pull_3g_n": [round(f, 3) for f in clamp_pins],
        "pin_shear_3g_mpa": round(weight / len(P.ARM_HOLE_Z) / pin_area, 4),
        "servo_torque_3g_nm": round(torque, 4), "servo_torque_ratio_to_spec": round(torque / SG90_STALL_NM, 3),
    }


def main():
    WORK.mkdir(parents=True, exist_ok=True)
    masses = unit_masses()
    hand = hand_checks(masses)
    arm = parts()["sensor_arm"]
    _, result = run(arm, (gravity_case(),), "arm_3g")
    fea = {c["target"]: {"status": c["status"], "message": c["message"]} for c in result.report["checks"]
           if c["rule"] == "strength"}
    report = {"material": PLA.source, "infill_percent": 100, "acceleration_g": ACCEL_G, "safety_factor": SAFETY,
              "masses_g_and_cm_y": {k: [round(m, 2), round(y, 2)] for k, (m, y) in masses.items()},
              "hand_checks": hand, "sensor_arm_fea": fea}
    OUTPUT.write_text(json.dumps(report, indent=1, ensure_ascii=False) + "\n")
    print(json.dumps(hand, ensure_ascii=False, indent=1))
    for k, v in fea.items():
        print(k, v["status"], v["message"][:200])


if __name__ == "__main__":
    main()

