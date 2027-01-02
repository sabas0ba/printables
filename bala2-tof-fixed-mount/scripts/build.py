"""typedsolid で holder を作って検査し、STL・validation.json・確認用の外形を出力する。

リポジトリのルートで、typedsolid の開発環境の Python から実行する。ピンと試験片は
bala2-tof-mount/src/pin.scad から OpenSCAD で作る (README 参照)。

検査の内容:
- typedsolid の検査: 造形 (サポートなし)、肉厚、首の断面、センサ・ケーブルの直線区間・BALA2 との重なり、
  プラグの抜き差しの経路、3 g の荷重での応力 (線形弾性解析)。
- Grove ケーブルを曲げ半径どおりに掃引した立体と、holder・BALA2 (車輪は円柱) の最小距離 (OCCT)。
- 受光窓の視野 25° を、前後のユニットと BALA2 が遮らないこと。視野が床に入る距離。
- 車体を前後へ傾けたとき、ユニットが床に触れる角度。
- 質量、BALA2 のアームのピンに掛かる力 (手計算)。
"""
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import re
import subprocess

import numpy as np
import cadquery as cq
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
import typedsolid
from typedsolid import Analyses, Box, Elastic, Force, Material, Model, Policy, StructuralCase
from typedsolid.cadquery import build

from common import OUT, PARTS, ROOT, SCENES, WORK, inspect, scene, surface_points
import params as P
import model

TYPEDSOLID_REV = "b9a44eebcc716d8ddf0f57c3e8bf44da5f8b4da8"
SERVO_DESIGN = ROOT.parent / "bala2-tof-mount"
PIN_SOURCE = SERVO_DESIGN / "src" / "pin.scad"
PINS_PER_UNIT = 6             # アーム 4、センサ 2
STL_TOLERANCE = (0.01, 0.1)
SCENE_TOLERANCE = (0.05, 0.2)
G = 9.81
SENSOR_MASS = 1.7             # g, 公式ドキュメント
ROBOT_MASS = 161.0            # g, 公式ドキュメント
ACCEL_G = 3.0                 # 倒立の揺れと加減速を含めて見る加速度 (重力込み)。実際の値は実機で確かめる
SAFETY = 2.0
PLA = Material(
    "pla_basic", "Bambu Lab PLA Basic",
    "Bambu PLA Basic Technical Data Sheet: ヤング率 Z 2160 MPa、引張強さ Z 35 MPa (ISO 527、充填 100%)、"
    "密度 1.24 g/cm³。ポアソン比はデータシートに無く、一般的な値 0.35 を置く",
    elastic=Elastic(youngs_modulus_mpa=2160.0, poisson_ratio=0.35),
    allowable_stress_mpa=35.0, interlayer_allowable_stress_mpa=35.0, density_kg_per_m3=1240.0,
)


# ---- 環境と写しの確認 ----
def typedsolid_revision():
    root = Path(typedsolid.__file__).resolve().parents[2]
    git = ["git", "-C", str(root)]
    rev = subprocess.run([*git, "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
    dirty = subprocess.run([*git, "status", "--porcelain", "--", "python", "crates"], capture_output=True,
                           text=True, check=True).stdout.strip()
    if rev != TYPEDSOLID_REV or dirty:
        raise SystemExit(f"typedsolid は {TYPEDSOLID_REV} の変更のない checkout を使う (現在 {rev})")
    return rev


def check_shared():
    """BALA2・センサ・ピン穴の値がサーボ版と同じで、ピンが穴に収まることを確かめる。"""
    spec = importlib.util.spec_from_file_location("servo_params", SERVO_DESIGN / "src" / "params.py")
    servo = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(servo)
    for name in P.SHARED:
        if getattr(servo, name) != getattr(P, name):
            raise SystemExit(f"{name} がサーボ版 ({getattr(servo, name)}) と違う ({getattr(P, name)})")
    text = PIN_SOURCE.read_text()
    pin = {k: float(re.search(rf"^{k}\s*=\s*([-\d.]+)", text, re.M)[1]) for k in ("pin_half", "pin_collar_t")}
    assert pin["pin_half"] + pin["pin_collar_t"] <= min(P.PLATE_T, P.BOSS_D), pin


# ---- 形状 ----
def solid(shape):
    if shape.kind == "box":
        size = [b - a for a, b in zip(shape.min, shape.max)]
        return cq.Solid.makeBox(*size, pnt=cq.Vector(*shape.min))
    axis = "xyz".index(shape.axis)
    plane = [i for i in range(3) if i != axis]
    origin, direction = [0.0] * 3, [0.0] * 3
    origin[axis], direction[axis] = shape.span[0], 1.0
    for slot, index in enumerate(plane):
        origin[index] = shape.center[slot]
    return cq.Solid.makeCylinder(shape.radius, shape.span[1] - shape.span[0], pnt=cq.Vector(*origin),
                                 dir=cq.Vector(*direction))


def cable_solid():
    """Grove ケーブル (前側) を、中心線 (直線・半径 CABLE_BEND_R の 1/4 円・直線) に沿って円断面で掃引した立体。"""
    y0, z0 = P.SENSOR_BACK_Y - P.PLUG_OUT, P.PLUG_Z
    cy, cz, r = P.RISER_Y + P.CABLE_BEND_R, P.PLUG_Z + P.CABLE_BEND_R, P.CABLE_BEND_R
    mid = math.radians(225)
    path = (cq.Workplane("YZ").moveTo(y0, z0).lineTo(cy, z0)
            .threePointArc((cy + r * math.cos(mid), cz + r * math.sin(mid)), (P.RISER_Y, cz))
            .lineTo(P.RISER_Y, P.CABLE_TOP_Z))
    profile = cq.Workplane(cq.Plane(origin=(0, y0, z0), xDir=(1, 0, 0), normal=(0, -1, 0))).circle(P.CABLE_R)
    return profile.sweep(path, transition="round").val()


def cable_length():
    straight = (P.SENSOR_BACK_Y - P.PLUG_OUT) - (P.RISER_Y + P.CABLE_BEND_R)
    rise = P.CABLE_TOP_Z - (P.PLUG_Z + P.CABLE_BEND_R)
    return straight + math.pi / 2 * P.CABLE_BEND_R + rise


def rear(shape):
    """前側の外形を後側へ (z 軸まわりに 180°)。"""
    return shape.rotate(cq.Vector(), cq.Vector(0, 0, 1), 180)


def compound(shapes):
    return cq.Compound.makeCompound(list(shapes))


def distance(a, b):
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    assert d.IsDone()
    return float(d.Value())


def to_print(shape):
    """印刷姿勢 (車体の +y を上) へ回し、最下点を z = 0 に置く。"""
    shape = shape.rotate(cq.Vector(), cq.Vector(1, 0, 0), 90)
    low = shape.BoundingBox(tolerance=1e-6).zmin
    return shape.translate(cq.Vector(0, 0, -low)), -low


def write_stl(shape, path, tolerance, binary):
    path.parent.mkdir(parents=True, exist_ok=True)
    assert shape.exportStl(str(path), tolerance=tolerance[0], angularTolerance=tolerance[1], ascii=not binary)


def openscad(part, target):
    result = subprocess.run(["openscad", "-o", str(target), "-D", f'part="{part}"', str(PIN_SOURCE)],
                            capture_output=True, text=True)
    (WORK / f"{target.stem}.log").write_text(result.stdout + result.stderr)
    result.check_returncode()


# ---- 荷重 ----
def region(x, y, z):
    return Box((x[0], y[0], z[0]), (x[1], y[1], z[1]))


def structural_case():
    """3 g を下向きに掛ける。拘束は板の裏面 (アームに当たる面) の、左右のピン列の間 (x ±12、上下の縁から 0.6 内側)。
    板はピンでアームに押さえられ、裏面で棚のモーメントを受けるとみなす。穴の縁は格子が細かくなり、拘束を
    掛けると解析が成り立たないため、ピン穴のまわりは拘束に含めない。"""
    y = (P.ARM_FACE_Y - 0.2, P.ARM_FACE_Y + 0.2)
    supports = (region((-12.0, 12.0), y, (P.PLATE_Z[0] + 0.6, P.PLATE_Z[1] - 0.6)),)
    seat = region((-P.S_WID / 2, P.S_WID / 2), (P.SENSOR_BACK_Y, P.SENSOR_FRONT_Y),
                  (P.SENSOR_Z0 - 0.2, P.SENSOR_Z0 + 0.2))
    sensor = Force(seat, (0.0, 0.0, -SENSOR_MASS / 1000 * ACCEL_G * G))
    return StructuralCase("holder_3g", "holder", supports, forces=(sensor,), safety_factor=SAFETY,
                          acceleration_m_per_s2=(0.0, 0.0, -ACCEL_G * G), voxel_mm=0.4, max_deflection_mm=0.5)


def strength(part):
    from dataclasses import replace
    m = Model(parts=(replace(part, material=PLA.id,
                             features=tuple(f for f in part.features if not f.id.endswith("_cb"))),),
              materials=(PLA,), analyses=Analyses(structural=(structural_case(),)),
              policy=Policy(min_feature_mm=P.MIN_FEATURE, voxel_mm=0.2, required=("valid_solid", "strength")))
    result = build(m, cache_dir=WORK / "typedsolid-cache")
    return {c.get("target", c["rule"]): {"status": c["status"], "message": c["message"]}
            for c in result.report["checks"] if c["rule"] == "strength"}


def pin_pull(unit_mass_g, cm_y):
    """3 g の重さによるアームの面のモーメントを、板の下端を支点に 4 本のピンの引き抜きで受ける (各段 2 本)。"""
    moment = unit_mass_g / 1000 * ACCEL_G * G * (cm_y - P.ARM_FACE_Y)
    arms = [z - P.PLATE_Z[0] for z in P.PLATE_PIN_Z]
    scale = moment / (2 * sum(a * a for a in arms))
    return round(moment, 2), [round(scale * a, 3) for a in arms]


def shelf_root_stress(unit_mass_g, cm_y):
    """3 g の重さが棚の付け根 (板の前面) に作る曲げ応力。全質量が重心にあり、断面は棚 (幅 28、厚さ 3) だけで
    受けるとみなす安全側の手計算 (ガセットとボスは見込まない)。棚の長手は積層を横切るため層間の許容値と比べる。"""
    moment = unit_mass_g / 1000 * ACCEL_G * G * (cm_y - P.PLATE_Y[1])
    stress = 6 * moment / (2 * P.SHELF_X * P.SHELF_T ** 2)
    limit = PLA.interlayer_allowable_stress_mpa / SAFETY
    assert stress < limit, (stress, limit)
    return {"moment_nmm": round(moment, 2), "stress_mpa": round(stress, 3), "limit_mpa": limit}


# ---- 視野と床 ----
def floor_in_view_tilted(tilt_deg):
    """本体が車軸まわりに tilt_deg 前へ傾いたとき、前側の視野の下縁が床に届く、窓からの水平距離。
    後ろへ傾いたときの後側も対称で同じ値になる。"""
    t = math.radians(tilt_deg)
    dy, dz = P.SENSOR_FRONT_Y, P.WINDOW_Z - P.WHEEL_R
    y = dy * math.cos(t) + dz * math.sin(t)
    z = P.WHEEL_R - dy * math.sin(t) + dz * math.cos(t) - P.WINDOW_RADIUS * math.cos(t)
    edge = math.radians(P.BEAM_HALF_ANGLE) + t
    return round(z / math.tan(edge), 1)

def in_cone(points, center, normal, radius=P.WINDOW_RADIUS):
    tan = math.tan(math.radians(P.BEAM_HALF_ANGLE))
    rel = points - (center - normal * (radius / tan))
    axial = rel @ normal
    radial = np.linalg.norm(rel - axial[:, None] * normal, axis=1)
    return int(((axial > radius / tan + 0.05) & (radial < axial * tan - 0.05)).sum())


def first_contact_tilt(points, direction):
    """車軸まわりに前 (+1) か後ろ (-1) へ傾けたとき、点が床に届く最小角 (deg)。"""
    r = P.WHEEL_R
    for deg in np.arange(0, 90.01, 0.1):
        t = np.radians(deg)
        if ((points[:, 2] - r) * np.cos(t) - direction * points[:, 1] * np.sin(t) <= -r).any():
            return round(float(deg), 1)
    return None


def main():
    OUT.mkdir(exist_ok=True)
    WORK.mkdir(parents=True, exist_ok=True)
    rev = typedsolid_revision()
    check_shared()
    result = build(model.model(0.2), cache_dir=WORK / "typedsolid-cache")
    checks = result.report["checks"]
    failed = [f"{c['rule']} {c.get('target', '')}: {c['message']}" for c in checks if c["status"] == "fail"]
    if failed:
        raise SystemExit("typedsolid の検査に失敗:\n" + "\n".join(failed))
    holder = result.shapes["holder"]

    report = {}
    placed, shift = to_print(holder)
    write_stl(placed, OUT / "holder.stl", STL_TOLERANCE, binary=False)
    report["holder"] = {"quantity": PARTS["holder"], "print_z_shift_mm": round(shift, 6), **inspect(OUT / "holder.stl")}
    for part in ("pin", "coupon"):
        openscad(part, OUT / f"{part}.stl")
        report[part] = {"quantity": PARTS[part], **inspect(OUT / f"{part}.stl")}

    # 前後 2 ユニット分の外形
    sensor = compound(solid(v) for v in model.sensor_shapes().values())
    cable = cable_solid()
    robot = {k: solid(v) for k, v in model.robot_shapes().items()}
    front = {"holders": holder, "sensors": sensor, "cables": cable}
    for name, shape in front.items():
        write_stl(compound([shape, rear(shape)]), WORK / "scenes" / f"{name}.stl", SCENE_TOLERANCE, True)
    write_stl(compound(robot.values()), WORK / "scenes" / "robot.stl", SCENE_TOLERANCE, True)

    # Grove ケーブル
    plug = solid(model.sensor_shapes()["grove_plug"])
    gaps = {"holder": distance(cable, holder), "sensor_case": distance(cable, solid(model.sensor_shapes()["sensor"])),
            **{k: distance(cable, v) for k, v in robot.items()}}
    assert distance(cable, plug) < 1e-6
    nearest = min(gaps, key=gaps.get)
    assert gaps[nearest] >= P.CABLE_CLEARANCE - 0.01, gaps
    cable_report = {
        "diameter_mm": P.CABLE_D, "bend_radius_mm": P.CABLE_BEND_R, "bend_radius_to_diameter": P.CABLE_BEND_R / P.CABLE_D,
        "riser_y": P.RISER_Y, "top_z": P.CABLE_TOP_Z, "length_from_plug_mm": round(cable_length(), 1),
        "min_clearance_mm": round(gaps[nearest], 2), "nearest": nearest,
        "clearance_mm": {k: round(v, 2) for k, v in gaps.items()},
    }

    # 視野: 前後の受光窓の視野に、両ユニットの部品・センサ (自分を除く)・ケーブル・BALA2 が入らない
    pts = {n: surface_points(scene(n), 1.5 if n == "robot" else 0.8) for n in SCENES}
    blockers = np.concatenate([pts["robot"], pts["holders"], pts["cables"]])
    views = {}
    for tag, sign in (("front", 1), ("rear", -1)):
        center = np.array([0.0, sign * P.SENSOR_FRONT_Y, P.WINDOW_Z])
        normal = np.array([0.0, float(sign), 0.0])
        others = pts["sensors"][pts["sensors"][:, 1] * sign < 0]
        views[tag] = in_cone(blockers, center, normal) + in_cone(others, center, normal)
        assert views[tag] == 0, (tag, views[tag])
    floor = (P.WINDOW_Z - P.WINDOW_RADIUS) / math.tan(math.radians(P.BEAM_HALF_ANGLE))

    unit = np.concatenate([pts[n] for n in ("holders", "sensors", "cables")])
    body = surface_points(scene("robot"), 1.5)
    body = body[np.abs(body[:, 0]) < P.WHEEL_X_IN]      # 車輪を除いた車体とアーム
    volume_cm3 = holder.Volume() / 1000
    holder_g = volume_cm3 * PLA.density_kg_per_m3 / 1000
    cm_y = cq.Shape.centerOfMass(holder).y
    pin_g = report["pin"]["solid_volume_cm3"] * PLA.density_kg_per_m3 / 1000
    unit_g = holder_g + SENSOR_MASS + PINS_PER_UNIT * pin_g
    unit_cm_y = (holder_g * cm_y + SENSOR_MASS * (P.SENSOR_BACK_Y + P.S_LEN / 2)
                 + PINS_PER_UNIT * pin_g * P.PLATE_Y[0]) / unit_g
    moment, pulls = pin_pull(unit_g, unit_cm_y)
    report["assembly_checks"] = {
        "typedsolid": {"revision": rev, "voxel_mm": 0.2,
                       "passed": sum(c["status"] == "pass" for c in checks),
                       "not_evaluated": sorted({c["rule"] for c in checks if c["status"] == "not_evaluated"})},
        "layout_mm": {"window_z": P.WINDOW_Z, "sensor_back_y": P.SENSOR_BACK_Y, "sensor_front_y": P.SENSOR_FRONT_Y,
                      "plate_z": [round(z, 2) for z in P.PLATE_Z], "arm_pins": [[x, z] for x in (-16, 16)
                                                                              for z in P.PLATE_PIN_Z]},
        "grove_cable": cable_report,
        "view_obstruction_points": views,
        "floor_in_view_from_window_mm": round(floor, 1),
        "floor_in_view_by_body_tilt_mm": {str(t): floor_in_view_tilted(t) for t in (0, 5, 10, 15)},
        "body_tilt_to_ground_deg": {"forward": first_contact_tilt(unit, 1), "backward": first_contact_tilt(unit, -1),
                                    "robot_without_units": first_contact_tilt(body, 1)},
        "mass_g": {"holder_100_percent_infill": round(holder_g, 2), "pin": round(pin_g, 2), "sensor": SENSOR_MASS,
                   "per_unit": round(unit_g, 1), "robot": ROBOT_MASS},
        "loads_3g": {"arm_face_moment_nmm": moment, "arm_pin_pull_n_by_row": pulls,
                     "shelf_root_hand_calc": shelf_root_stress(unit_g, unit_cm_y),
                     "holder_fea": strength(model.holder_part())},
    }
    for name, item in report["assembly_checks"]["loads_3g"]["holder_fea"].items():
        assert item["status"] != "fail", (name, item)
    (OUT / "validation.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(report["assembly_checks"], indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
