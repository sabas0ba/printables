"""typedsolid でマウントとピン 2 本を作って検査し、output/*.stl と output/validation.json を書く。

リポジトリのルートで、typedsolid の開発環境の Python から実行する (README 参照)。SO-101 の上流データ
(reference.toml) を初回だけ ../.work/so-arm100/ へ取得するため、ネットワークを使う。

検査の内容:
- typedsolid の検査 (model.py)。帯の嵌合と付け外し・背面の板ばね (fit)、マウントとピンの造形 (print, pin_a,
  pin_b)、カメラとピンの出し入れとピンの返し (camera)、板ばねを押し切った剛な当たり (rigid)。必須の規則に失敗が
  あれば止める。
- カメラの保持 (holding.py)。剛な当たりに対するカメラの全方向のがた、畳んだ台座の蝶番の開き、寸法の誤差の最大の
  カメラが入ること、板ばねのひずみと押し付け力。帯のグリッパに対するがたとひし形ピンの差し込み。
- 腕の加減速によるカメラの加速度の上限 (dynamics.py) と、その慣性力による支柱・ホルダの根元・ピン・帯の断面の
  応力 (sections.py)。
- SO-101 の実形状 (Wrist_Roll_Follower_SO101.step と MuJoCo モデルの mesh) に対する検査。typedsolid の
  検査で使うグリッパの胴体は帯の高さで実形状の内側に収まる直方体なので、実形状との干渉はここで確かめる。
  取付穴と外形の一致、胴体への食い込み、モータ・可動爪・手首・前腕との隙間、付ける経路、視野。
"""
import argparse
import json
import math
from pathlib import Path
import subprocess

import cadquery as cq
import numpy as np
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.TopAbs import TopAbs_IN
from OCP.gp import gp_Pnt
import typedsolid
from typedsolid.cadquery import build

from common import (CACHE, OUT, PARTS, REFERENCE, STEP, WORK, Arm, fetch, inside_outline, inspect, min_distance,
                    near_points, segment_hits, surface_samples, to_gripper_points)
import params as P
import model
import dynamics
import holding
import sections

TYPEDSOLID_REV = "df20763f743533f45c8475b87a81ac8354cccc88"
STL_TOLERANCE = (0.01, 0.1)    # 印刷用 STL の弦の誤差 (mm) と角度の誤差 (rad)
MESH_TOLERANCE = (0.05, 0.2)   # 検査と画像のメッシュ
VOXEL = {"fit": 0.5, "print": 0.3, "camera": 0.5, "rigid": 0.5, "pin_a": 0.2, "pin_b": 0.2}
MODELS = {"fit": model.fit_model, "print": model.print_model, "camera": model.camera_model,
          "rigid": lambda v: model.camera_model(v, state="rigid"),
          "pin_a": lambda v: model.pin_print_model("a", v), "pin_b": lambda v: model.pin_print_model("b", v)}
SAFETY_FACTOR = 2.0            # 断面の応力の安全率の基準。規格ではなく、はりの式の近似と造形のばらつきに対する本設計の値

DIAGONAL_FOV = (74.0, 78.0)    # 公表の対角画角 (support.logi.com と製品終了ページ)。画面内の判定は狭い方
ASPECT = (16, 9)
MOVING_CLEARANCE = 1.0         # マウントに対して動く部品との最小の隙間
SLIDE = 42.0                   # 付ける経路の +x の移動量。帯の腕の先は 40.2 mm で胴体の背面を越える
ARM_LIMIT = 10.0               # 手首・前腕との隙間はこの値まで測る
INSIDE_RADIUS = 6.0            # マウントの最も厚い部分の半分以上。食い込みの判定はこの距離の点だけ行う


# ---- 環境 ----
def typedsolid_revision():
    """typedsolid が固定した版の、変更のない checkout であることを確かめる。"""
    root = Path(typedsolid.__file__).resolve().parents[2]
    git = ["git", "-C", str(root)]
    rev = subprocess.run([*git, "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
    dirty = subprocess.run([*git, "status", "--porcelain", "--", "python", "crates"], capture_output=True,
                           text=True, check=True).stdout.strip()
    if rev != TYPEDSOLID_REV or dirty:
        raise SystemExit(f"typedsolid は {TYPEDSOLID_REV} の変更のない checkout を使う (現在 {rev}"
                         f"{'、変更あり' if dirty else ''})")
    return rev


# ---- 形状 ----
def mesh(shape, tolerance=MESH_TOLERANCE):
    vertices, faces = shape.tessellate(*tolerance)
    v = np.array([[p.x, p.y, p.z] for p in vertices])
    return v[np.array(faces)]


def single(shape):
    solids = shape.Solids()
    assert len(solids) == 1, len(solids)
    return solids[0]


def to_print(shape):
    """造形の上 (グリッパ座標の +x) を +z へ回し、最下点を z = 0 に置く。z の移動量も返す。"""
    shape = shape.rotate(cq.Vector(), cq.Vector(0, 1, 0), -90)
    low = shape.BoundingBox(tolerance=1e-6).zmin
    return shape.translate(cq.Vector(0, 0, -low)), -low


def write_stl(shape, path, tolerance=STL_TOLERANCE, binary=False):
    path.parent.mkdir(parents=True, exist_ok=True)
    assert shape.exportStl(str(path), tolerance=tolerance[0], angularTolerance=tolerance[1], ascii=not binary), path


def penetration(shape, points, depth=0.1):
    """shape の内部に depth より深く入る点の数。"""
    box = shape.BoundingBox()
    lo, hi = np.array([box.xmin, box.ymin, box.zmin]), np.array([box.xmax, box.ymax, box.zmax])
    candidates = points[np.all((points > lo) & (points < hi), axis=1)]
    classifier = BRepClass3d_SolidClassifier(shape.wrapped)
    count = 0
    for p in candidates:
        classifier.Perform(gp_Pnt(*p), 1e-3)
        if classifier.State() == TopAbs_IN and shape.distance(cq.Vertex.makeVertex(*p)) > depth:
            count += 1
    return count


# ---- typedsolid の検査 ----
def run_checks():
    results, summary = {}, {}
    for name, make in MODELS.items():
        result = build(make(VOXEL[name]), cache_dir=WORK / "typedsolid-cache")
        checks = result.report["checks"]
        required = set(result.report["required"])
        failed = [f"{c['rule']} {c.get('target', '')}: {c['message']}" for c in checks
                  if c["status"] == "fail" and c["rule"] in required]
        if failed:
            raise SystemExit(f"typedsolid の必須の検査に失敗 ({name}):\n" + "\n".join(failed))
        summary[name] = {
            "voxel_mm": VOXEL[name], "required": sorted(required),
            "passed": sum(c["status"] == "pass" for c in checks),
            "failed_not_required": sorted({c["rule"] for c in checks
                                           if c["status"] == "fail" and c["rule"] not in required}),
            "not_evaluated": sorted({c["rule"] for c in checks if c["status"] == "not_evaluated"}),
            "snap_fit": [c["message"] for c in checks if c["rule"] == "snap_fit"],
        }
        results[name] = result
        print(f"Passed typedsolid checks: {name}", flush=True)
    return results, summary


# ---- 実形状の検査 ----
def check_step():
    """Wrist_Roll_Follower_SO101.step の M3 穴・Ø10 穴・外面を測り、params.py の値と比べる。

    STEP からグリッパ座標へは x -> x、y -> -y - 0.218、z -> -z + 0.950 (MuJoCo モデルの geom の配置)。"""
    shape = cq.importers.importStep(str(CACHE / STEP)).val()
    holes, bores = set(), set()
    for face in shape.Faces():
        if face.geomType() != "CYLINDER":
            continue
        surface = face._geomAdaptor().Cylinder()
        r, axis, loc = surface.Radius(), surface.Axis().Direction(), surface.Location()
        if abs(r - P.HOLE_DIAMETER / 2) < 0.05 and abs(abs(axis.Y()) - 1) < 1e-6:
            holes.add((round(loc.X(), 3), round(-loc.Z() + 0.950, 3)))
        if abs(r - P.BORE_DIAMETER / 2) < 0.05 and abs(abs(axis.X()) - 1) < 1e-6:
            bores.add((round(-loc.Y() - 0.218, 3), round(-loc.Z() + 0.950, 3)))
    box = shape.BoundingBox()
    face_y, back_x = round(-box.ymin - 0.218, 3), round(box.xmin, 3)
    holes = sorted(holes)
    ok = (len(holes) == 2 and all(abs(m[0] - h[0]) < 0.05 and abs(m[1] - h[1]) < 0.05
                                  for m, h in zip(holes, sorted(P.HOLES)))
          and len(bores) == 1 and all(abs(a - b) < 0.05 for a, b in zip(next(iter(bores)), P.BORE))
          and abs(face_y - P.FACE_Y) < 0.05 and abs(back_x - P.BACK_X) < 0.05)
    return {"m3_holes_xz": holes, "bore_yz": sorted(bores), "outer_face_y": face_y, "back_x": back_x,
            "matches_params": ok}


def camera_axes():
    lens = to_gripper_points(np.zeros(3))
    return (lens, to_gripper_points(np.array([0.0, 1.0, 0.0])) - lens,
            to_gripper_points(np.array([0.0, 0.0, 1.0])) - lens, to_gripper_points(np.array([1.0, 0.0, 0.0])) - lens)


def fov_rays(fov, count=48):
    """カメラ座標で、矩形の画角の縁を向く単位ベクトル。"""
    half = math.tan(math.radians(fov / 2))
    w, h = half * ASPECT[0] / math.hypot(*ASPECT), half * ASPECT[1] / math.hypot(*ASPECT)
    out = []
    for t in np.linspace(0, 4, count, endpoint=False):
        side, f = int(t), t - int(t)
        u, v = [(-w + 2 * w * f, h), (w, h - 2 * h * f), (w - 2 * w * f, -h), (-w, -h + 2 * h * f)][side]
        d = np.array([u, 1.0, v])
        out.append(d / np.linalg.norm(d))
    return np.array(out)


def install_path():
    """付ける経路のマウントの変位 (グリッパ座標)。外す経路 (model.fit_model の remove_mount) の逆で、
    +y へ SHIFT ずらしたまま -x 側から +x へ差し込み、最後に -y へ戻してピンを M3 穴に入れる。"""
    slide = [(-t, P.SHIFT, 0.0) for t in np.arange(SLIDE, -1e-9, -1.0)]
    shift = [(0.0, s, 0.0) for s in np.arange(P.SHIFT - 0.5, -1e-9, -0.5)]
    return np.array(slide + shift)


def arm_checks(arm, mount, holder_tris, camera_tris, pin_tris):
    """実形状との食い込み・隙間と付ける経路。"""
    out = {}
    gripper = dict(arm.triangles("gripper", np.eye(4)))
    body = surface_samples(gripper["wrist_roll_follower_so101_v1"], 0.5)
    motor = surface_samples(gripper["sts3215_03a_v1"], 0.5)
    mount_tris = mesh(mount)
    fine = {"mount": surface_samples(mount_tris), "camera": surface_samples(camera_tris),
            "pins": surface_samples(pin_tris)}

    # 帯が囲む範囲 (帯の高さで腕の先まで) の胴体の点が BODY_OUTLINE の内側にあること
    arm_end = np.where(body[:, 1] >= 0, P.BAND_END[1], P.BAND_END[-1])
    in_band = body[(body[:, 2] >= P.BAND_Z[0] - 0.5) & (body[:, 2] <= P.BAND_Z[1] + 0.5) & (body[:, 0] <= arm_end + 0.5)]
    out["body_points_outside_outline"] = int((~inside_outline(in_band, P.BODY_OUTLINE)).sum())
    print("gripper body", flush=True)
    out["body_points_inside_mount"] = penetration(mount, near_points(fine["mount"], body, INSIDE_RADIUS))
    out["gripper_motor_min_gap"] = {k: round(min_distance(v, motor), 2) for k, v in fine.items()}

    print("moving jaw", flush=True)
    jaw_range = arm.joints["gripper"]
    gap = {k: 20.0 for k in fine}
    for angle in np.linspace(*jaw_range, 23):
        for _, points in arm.samples("moving_jaw_so101_v1", arm.jaw(angle), 0.5):
            for k in gap:
                gap[k] = min(gap[k], min_distance(fine[k], points))
    out["moving_jaw_min_gap"] = {"range_deg": [round(math.degrees(v), 1) for v in jaw_range],
                                 **{k: round(v, 2) for k, v in gap.items()}}

    coarse = np.concatenate([surface_samples(mount_tris, 1.0), surface_samples(camera_tris, 1.0),
                             surface_samples(pin_tris, 1.0)])
    rolls = np.linspace(*arm.joints["wrist_roll"], 25)
    flexes = np.linspace(*arm.joints["wrist_flex"], 19)
    reach = max(np.linalg.norm(coarse, axis=1)) + ARM_LIMIT
    gaps = {}
    for roll in rolls:
        print(f"wrist roll {math.degrees(roll):.0f} deg", flush=True)
        sets = [arm.samples("wrist", arm.gripper_from_wrist(roll), 1.0)]
        sets += [arm.samples("lower_arm", arm.gripper_from_lower_arm(roll, flex), 1.0) for flex in flexes]
        for parts in sets:
            for key, points in parts:
                points = points[np.linalg.norm(points, axis=1) < reach]
                gaps[key] = min(gaps.get(key, ARM_LIMIT), min_distance(coarse, points, ARM_LIMIT))
    out["min_gap_to_arm"] = {
        "range_deg": {k: [round(math.degrees(v), 1) for v in arm.joints[k]] for k in ("wrist_roll", "wrist_flex")},
        "capped_at_mm": ARM_LIMIT, **{k: round(v, 2) for k, v in sorted(gaps.items())}}

    print("install path", flush=True)
    # 背面の板ばねと柱は付ける途中で -x へたわむ (typedsolid の snap fit の検査)。食い込みの判定から除く。
    tongue = cq.Solid.makeBox(P.BACK_X + P.POST_INTO_BORE + 1.0 - (P.BAND_BACK - 1.0),
                              P.TONGUE_TIP_Y - P.TONGUE_ROOT_Y, P.TONGUE_Z[1] - P.TONGUE_Z[0],
                              cq.Vector(P.BAND_BACK - 1.0, P.TONGUE_ROOT_Y, P.TONGUE_Z[0]))
    rigid = single(mount.cut(tongue))
    rigid_points = surface_samples(mesh(rigid), 0.5)
    carried = np.concatenate([surface_samples(holder_tris, 1.0), surface_samples(camera_tris, 1.0),
                              surface_samples(pin_tris, 1.0)])
    fixed = np.concatenate([body, motor])
    jaws = [np.concatenate([p for _, p in arm.samples("moving_jaw_so101_v1", arm.jaw(a), 1.0)])
            for a in (0.0, jaw_range[1])]
    path = install_path()
    inside, carried_gap, jaw_gap = 0, ARM_LIMIT, ARM_LIMIT
    for offset in path:
        moved = rigid_points + offset
        jaw_gap = min(jaw_gap, *(min_distance(moved, j, ARM_LIMIT) for j in jaws),
                      *(min_distance(t.reshape(-1, 3) + offset, j, ARM_LIMIT)
                        for j in jaws for t in (camera_tris, pin_tris)))
        carried_gap = min(carried_gap, min_distance(carried + offset, fixed, ARM_LIMIT))
        inside += penetration(rigid, near_points(moved, fixed, 2.0) - offset, depth=0.05)
    best = None
    for roll in rolls:
        wrist = np.concatenate([p for _, p in arm.samples("wrist", arm.gripper_from_wrist(roll), 1.0)])
        g = min(min_distance(coarse + o, wrist, ARM_LIMIT) for o in path[::2])
        if best is None or g > best[1]:
            best = (math.degrees(roll), g)
    out["install_path"] = {
        "slide_plus_x_mm": SLIDE, "at_y_offset_mm": P.SHIFT, "then_minus_y_mm": P.SHIFT,
        "gripper_points_inside_mount_without_tongue": inside,
        "holder_camera_and_pins_min_gap_to_gripper": round(carried_gap, 2),
        "mount_camera_and_pins_min_gap_to_moving_jaw_closed_and_open": round(jaw_gap, 2),
        "best_wrist_roll_deg": round(best[0], 1), "min_gap_to_wrist_at_that_roll": round(best[1], 2)}
    return out, gripper, fine


def view_checks(arm, gripper, mount_tris):
    lens, forward, up, right = camera_axes()
    half_diagonal = math.tan(math.radians(min(DIAGONAL_FOV) / 2))
    half_h = math.degrees(math.atan(half_diagonal * ASPECT[0] / math.hypot(*ASPECT)))
    half_v = math.degrees(math.atan(half_diagonal * ASPECT[1] / math.hypot(*ASPECT)))

    def angles(point):
        d = point - lens
        return (math.degrees(math.atan2(d @ right, d @ forward)), math.degrees(math.atan2(d @ up, d @ forward)))

    body = gripper["wrist_roll_follower_so101_v1"].reshape(-1, 3)
    low = body[body[:, 2] < body[:, 2].min() + 3.0]
    closed = arm.triangles("moving_jaw_so101_v1", arm.jaw(0.0))[0][1].reshape(-1, 3)
    tip_index = int(np.argmin(np.where(closed[:, 2] < closed[:, 2].min() + 3.0, -closed[:, 1], np.inf)))
    targets = {"fingertip": arm.sites["gripperframe"], "fixed_jaw_tip": low[np.argmax(low[:, 1])],
               "moving_jaw_tip": closed[tip_index]}
    occluders = np.concatenate([gripper["wrist_roll_follower_so101_v1"], gripper["sts3215_03a_v1"], mount_tris])
    rim = [np.zeros(3)] + [P.LENS_APERTURE / 2 * np.array([math.cos(a), 0.0, math.sin(a)])
                           for a in np.linspace(0, 2 * math.pi, 12, endpoint=False)]
    hits = sum(segment_hits(to_gripper_points(s), to_gripper_points(s + 30.0 * d), mount_tris, stop_short=0.0)
               for s in rim for d in fov_rays(max(DIAGONAL_FOV)))
    view = {"lens_position": [round(float(c), 1) for c in lens],
            "fov_deg": {"diagonal": min(DIAGONAL_FOV), "horizontal": round(2 * half_h, 1),
                        "vertical": round(2 * half_v, 1)},
            "fov_edge_rays_meeting_the_mount": hits, "fov_edge_rays_deg": max(DIAGONAL_FOV),
            "fingertip_distance_mm": round(float(np.linalg.norm(targets["fingertip"] - lens)), 1)}
    for name, point in targets.items():
        h, v = angles(point)
        view[name] = {"image_deg": [round(h, 1), round(v, 1)], "in_frame": abs(h) <= half_h and abs(v) <= half_v,
                      "visible": segment_hits(lens, point, occluders) == 0}
    in_frame = 0.0
    for angle in np.linspace(0.0, arm.joints["gripper"][1], 41):
        jaw = arm.triangles("moving_jaw_so101_v1", arm.jaw(angle))[0][1].reshape(-1, 3)
        h, v = angles(jaw[tip_index])
        if abs(h) > half_h or abs(v) > half_v:
            break
        in_frame = angle
    view["moving_jaw_tip_in_frame_up_to_deg"] = round(math.degrees(in_frame), 1)
    return view


def failures(report):
    f = []
    step, arm, view = report["step"], report["arm"], report["view"]
    if not step["matches_params"]:
        f.append("STEP の取付穴・外形が params.py と違う")
    if arm["body_points_outside_outline"]:
        f.append("帯の高さで胴体が BODY_OUTLINE の外に出る")
    if arm["body_points_inside_mount"]:
        f.append("マウントが胴体に食い込む")
    for k, v in arm["gripper_motor_min_gap"].items():
        if v < MOVING_CLEARANCE:
            f.append(f"{k} がグリッパのモータに近すぎる")
    for k, v in arm["moving_jaw_min_gap"].items():
        if k != "range_deg" and v < MOVING_CLEARANCE:
            f.append(f"{k} が可動爪に近すぎる")
    for k, v in arm["min_gap_to_arm"].items():
        if isinstance(v, float) and k != "capped_at_mm" and v < MOVING_CLEARANCE:
            f.append(f"{k} に近すぎる")
    path = arm["install_path"]
    if path["gripper_points_inside_mount_without_tongue"]:
        f.append("付ける途中で帯か支柱がグリッパに当たる")
    if path["holder_camera_and_pins_min_gap_to_gripper"] < MOVING_CLEARANCE:
        f.append("付ける途中でホルダかカメラがグリッパに当たる")
    if path["mount_camera_and_pins_min_gap_to_moving_jaw_closed_and_open"] < MOVING_CLEARANCE:
        f.append("付ける途中で可動爪に当たる")
    if path["min_gap_to_wrist_at_that_roll"] < MOVING_CLEARANCE:
        f.append("どの手首の回転でも付ける途中で手首に当たる")
    hold = report["holding"]
    for k, v in hold["translation_play_mm"].items():
        if v is None:
            f.append(f"カメラが {k} へ {holding.REACH_MM} mm 動いても当たらない (抜ける)")
    for hinge, rows in hold["hinge_play_deg"].items():
        for k, v in rows.items():
            if v is None:
                f.append(f"蝶番 {hinge} の {k} が {holding.REACH_DEG}° 回っても当たらない (台座が開く)")
    if not hold["largest_camera"]["fits"]:
        f.append("寸法の誤差の最大のカメラが入らない")
    for k, v in hold["springs"].items():
        if max(v["strain_at_max_preload"], v["strain_at_full"]) > P.ALLOWABLE_STRAIN:
            f.append(f"板ばね {k} のひずみが許容値を超える")
    weight = P.CAMERA_MASS * dynamics.GRAVITY
    for k, v in hold["spring_min_force_n"].items():
        if v <= weight:
            f.append(f"板ばねの {k} の最小の押し付け力がカメラの重さ以下")
    band = report["band_play"]
    for k, v in band["translation_mm"].items():
        if v is None:
            f.append(f"帯が {k} へ動いても当たらない")
    if band["translation_mm"]["plus_y"] is not None and band["translation_mm"]["plus_y"] >= band["peg_length_mm"]:
        f.append("帯の +y のがたがひし形ピンの差し込み以上で、ピンが抜ける")
    for k, v in band["rotation_deg"].items():
        if v is None:
            f.append(f"帯が {k} に回っても当たらない")
    if not report["sections"]["passes"]:
        f.append(f"断面の安全率が {SAFETY_FACTOR} を下回る")
    for name in ("fingertip", "fixed_jaw_tip", "moving_jaw_tip"):
        if not (view[name]["in_frame"] and view[name]["visible"]):
            f.append(f"{name} がカメラに映らない")
    if view["fov_edge_rays_meeting_the_mount"]:
        f.append("マウントかピンが視野に入る")
    return f


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    OUT.mkdir(exist_ok=True)
    (WORK / "scenes").mkdir(parents=True, exist_ok=True)
    rev = typedsolid_revision()
    fetch()
    results, summary = run_checks()
    mount = single(results["fit"].shapes["mount"])
    holder_local = single(results["camera"].shapes["holder"])
    camera_local = results["camera"].shapes["camera"]
    pins_local = {n: single(results["camera"].shapes[f"pin_{n}"]) for n in model.PINS}

    report = {}
    placed, shift = to_print(mount)
    write_stl(placed, OUT / "mount.stl")
    report["mount"] = {"quantity": PARTS["mount"], "print_z_shift_mm": round(shift, 6), **inspect(OUT / "mount.stl")}
    for n, pin in pins_local.items():
        # ピンの造形の上はカメラ座標の +x。to_print は +x を +z へ回す
        placed, shift = to_print(pin)
        write_stl(placed, OUT / f"pin_{n}.stl")
        report[f"pin_{n}"] = {"quantity": PARTS[f"pin_{n}"], "print_z_shift_mm": round(shift, 6),
                              **inspect(OUT / f"pin_{n}.stl")}
    print("Validated: mount and pins", flush=True)

    holder_tris = to_gripper_points(mesh(holder_local))
    camera_tris = to_gripper_points(mesh(camera_local))
    pin_tris = np.concatenate([to_gripper_points(mesh(p)) for p in pins_local.values()])
    np.save(WORK / "scenes" / "camera_local.npy", mesh(camera_local))
    np.save(WORK / "scenes" / "holder_local.npy", mesh(holder_local))
    for n, pin in pins_local.items():
        np.save(WORK / "scenes" / f"pin_{n}_local.npy", mesh(pin))

    arm = Arm()
    report["typedsolid"] = {"revision": rev, "models": summary}
    report["upstream"] = REFERENCE["upstream"]
    report["step"] = check_step()
    report["arm"], gripper, _ = arm_checks(arm, mount, holder_tris, camera_tris, pin_tris)
    print("holding", flush=True)
    report["holding"] = holding.run(results["rigid"].shapes)
    report["band_play"] = holding.band_play(results["fit"].shapes)
    print("dynamics", flush=True)
    pins_volume = sum(p.Volume() for p in pins_local.values())
    report["dynamics"] = dynamics.run(mount.Volume() + pins_volume, mount.Center().toTuple())
    print("sections", flush=True)
    force = (P.CAMERA_MASS + report["dynamics"]["mount_mass_kg"]) * report["dynamics"]["peak_m_s2"]
    report["sections"] = sections.run(mount, dynamics.camera_corners_m() * 1000.0, force,
                                      report["dynamics"]["camera_force_n"], SAFETY_FACTOR)
    report["sections"]["force_n"] = round(force, 2)
    print("view", flush=True)
    report["view"] = view_checks(arm, gripper, np.concatenate([mesh(mount), pin_tris]))
    report["failures"] = failures(report)
    (OUT / "validation.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps({k: v for k, v in report.items() if k != "typedsolid"}, indent=2, ensure_ascii=False))
    if report["failures"]:
        raise SystemExit("検査に失敗:\n" + "\n".join(report["failures"]))


if __name__ == "__main__":
    main()
