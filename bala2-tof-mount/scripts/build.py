"""typedsolid で部品を作って検査し、STL・組立メッシュ・validation.json を出力する。

リポジトリのルートで、typedsolid の開発環境の Python から実行する。ピンと試験片は OpenSCAD で作るため、
OpenSCAD 2021.01 を PATH に置く (README 参照)。

検査の内容:
- typedsolid の検査 (造形・干渉・相手部品との隙間・首振り)。前後のユニットと金具の位置 2 通りの 4 組。
- 首振りの全域を 1° 刻みで回し、可動部と固定側の最小距離を OCCT の厳密な距離で求める。BALA2 の車輪は
  円柱のまま扱う (typedsolid の keepout では外接する直方体)。
- 視野の遮り、視野が床に入る距離、床に当たるチルト角と車体の傾き、サーボホイールとサーボケーブルの経路、
  質量の概算。
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess

import numpy as np
import cadquery as cq
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
import typedsolid
from typedsolid.cadquery import build

from common import (ASSEMBLY, ASSEMBLY_MESHES, BEAM_HALF_ANGLE, OUT, PARTS, ROOT, SWEEP_STEP, TILTS,
                    WINDOW_RADIUS, WORK, inspect, scene, surface_points, tilt_points, triangles, window)
import params as P
import model

TYPEDSOLID_REV = "b9a44eebcc716d8ddf0f57c3e8bf44da5f8b4da8"
PIN_SOURCE = ROOT / "src" / "pin.scad"
# pin.scad に写した相手の寸法と、params.py の名前
PIN_COPIES = {"cb_d": "CB_D", "cb_h": "CB_H", "br_t": "BR_T", "hub_t": "HUB_T", "boss_d": "BOSS_D",
              "hd_ear_y": "HD_EAR_Y", "pin_d_shaft": "PIN_SHAFT_D"}
PINS_PER_UNIT = 9             # アーム 3、金具 2、ホイール 2、センサ 2
STL_TOLERANCE = (0.01, 0.1)   # 印刷用 STL の弦の誤差 (mm) と角度の誤差 (rad)
SCENE_TOLERANCE = (0.05, 0.2)
PLA_DENSITY = 1.24      # g/cm3
SENSOR_MASS = 1.7       # g, Unit Mini ToF-90° 1 個 (公式仕様)
SERVO_MASS = 9.0        # g, サーボ 1 個 (公式仕様)
ROBOT_MASS = 161.0      # g, BALA2 Fire (公式仕様)
AXIS_POINT = cq.Vector(0, P.AXIS_Y, P.AXIS_Z)
VOXEL = 0.2             # mm, typedsolid の造形検査の格子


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


def check_pin_copies():
    text = PIN_SOURCE.read_text()
    for name, key in PIN_COPIES.items():
        value = float(re.search(rf"^{name}\s*=\s*([-\d.]+)", text, re.M)[1])
        if abs(value - getattr(P, key)) > 1e-9:
            raise SystemExit(f"pin.scad の {name} = {value} が params.py の {key} = {getattr(P, key)} と違う")


# ---- 形状の操作 ----
def solid(shape):
    """typedsolid の Box・Cylinder を cadquery の立体にする。"""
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


def tilted(shape, deg):
    """前側のチルト軸まわりに deg 度回す (前側で上向きが正)。"""
    return shape if deg == 0 else shape.rotate(AXIS_POINT, AXIS_POINT + cq.Vector(1, 0, 0), deg)


def mirror_y(shape):
    return shape.mirror("XZ")


def flip_z(shape):
    return shape.mirror(cq.Vector(0, 0, 1), cq.Vector(0, 0, P.AXIS_Z))


def rear_tilted(shape, deg):
    """前側の可動部を、後側でチルト角 deg の位置へ移す (チルト軸の高さで上下を反転し、y を反転)。"""
    return mirror_y(flip_z(tilted(shape, -deg)))


def compound(shapes):
    return cq.Compound.makeCompound(list(shapes))


def distance(a, b):
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    assert d.IsDone(), "距離を計算できない"
    return float(d.Value())


def to_print(shape, up):
    """印刷姿勢 (up を +z) へ回し、最下点を z = 0 に置く。z の移動量も返す。"""
    if up == "plus_x":
        shape = shape.rotate(cq.Vector(), cq.Vector(0, 1, 0), -90)
    elif up == "plus_y":
        shape = shape.rotate(cq.Vector(), cq.Vector(1, 0, 0), 90)
    else:
        assert up == "plus_z", up
    low = shape.BoundingBox(tolerance=1e-6).zmin
    return shape.translate(cq.Vector(0, 0, -low)), -low


def write_stl(shape, path, tolerance, binary):
    path.parent.mkdir(parents=True, exist_ok=True)
    ok = shape.exportStl(str(path), tolerance=tolerance[0], angularTolerance=tolerance[1], ascii=not binary)
    assert ok, path


def mesh(shape, tolerance=SCENE_TOLERANCE):
    vertices, faces = shape.tessellate(tolerance[0], tolerance[1])
    v = np.array([[p.x, p.y, p.z] for p in vertices])
    return v[np.array(faces)]


# ---- OpenSCAD (ピンと試験片) ----
def openscad(part, target, binary=False):
    export = ["--export-format", "binstl"] if binary else []
    target.parent.mkdir(parents=True, exist_ok=True)
    result = subprocess.run(["openscad", "-o", str(target), *export, "-D", f'part="{part}"', str(PIN_SOURCE)],
                            capture_output=True, text=True)
    (WORK / f"{target.stem}.log").write_text(result.stdout + result.stderr)
    result.check_returncode()


def ground_ascii(path):
    """ASCII STL の最下点を z = 0 に移し、z の移動量を返す。"""
    low = float(triangles(path)[:, :, 2].min())
    if abs(low) > 1e-9:
        def move(match):
            return f"vertex {match[1]} {match[2]} {float(match[3]) - low:.9g}"
        path.write_text(re.sub(r"vertex\s+([-\d.e+]+)\s+([-\d.e+]+)\s+([-\d.e+]+)", move, path.read_text()))
    return -low


# ---- typedsolid の検査 ----
def run_checks():
    """4 組のモデルを、0.6 mm の爪を解像できる格子 (VOXEL) で検査する。"""
    results, summary = {}, {}
    for name, pos, flip in model.variants():
        result = build(model.unit_model(pos, flip, VOXEL), cache_dir=WORK / "typedsolid-cache")
        checks = result.report["checks"]
        failed = [f"{c['rule']} {c.get('target', '')}: {c['message']}" for c in checks if c["status"] == "fail"]
        summary[name] = {
            "servo_pos": pos, "rear": flip, "voxel_mm": VOXEL,
            "passed": sum(c["status"] == "pass" for c in checks),
            "failed": len(failed),
            "not_evaluated": sorted({c["rule"] for c in checks if c["status"] == "not_evaluated"}),
            "mechanism_motion": [c["message"] for c in checks if c["rule"] == "mechanism_motion"],
        }
        if failed:
            raise SystemExit(f"typedsolid の検査に失敗 ({name}):\n" + "\n".join(failed))
        results[name] = result
        print(f"Passed typedsolid checks: {name}", flush=True)
    return results, summary


# ---- 首振りの細かい検査 ----
def moving_solids(result, flip):
    shapes = {k: solid(v) for k, v in model.moving_shapes(flip).items()}
    return {"sensor_arm": result.shapes["sensor_arm"], **shapes}


def fixed_solids(result, pos):
    """固定側。BALA2 の車輪は円柱のまま置く。"""
    items = {"bracket": result.shapes["bracket"], "servo_holder": result.shapes["servo_holder"]}
    items.update({k: solid(v) for k, v in model.fixed_shapes(pos).items()})
    items.update({k: solid(v) for k, v in model.robot_shapes().items()})
    return items


def fine_sweep(result, pos, flip):
    """TILT_RANGE を SWEEP_STEP 刻みで回し、可動部と固定側の最小距離を求める。"""
    movers, fixed = moving_solids(result, flip), fixed_solids(result, pos)
    moving_all, fixed_all = compound(movers.values()), compound(fixed.values())
    angles = np.arange(P.TILT_RANGE[0], P.TILT_RANGE[1] + 1e-9, SWEEP_STEP)
    gaps = [distance(tilted(moving_all, float(a)), fixed_all) for a in angles]
    at = float(angles[int(np.argmin(gaps))])
    gap, mk, fk = min((distance(tilted(m, at), f), mk, fk) for mk, m in movers.items() for fk, f in fixed.items())
    return {"min_clearance_mm": round(gap, 3), "at_deg": at, "between": [mk, fk],
            "clearance_by_10deg_mm": {f"{a:g}": round(g, 2) for a, g in zip(angles, gaps) if a % 10 == 0}}


def floor_contact(result, flip):
    """車体を立てたまま首を振ったとき、可動部が床 (z = 0) に届く上向き・下向きのチルト角。届かなければ None。"""
    points = np.concatenate([surface_points(mesh(s), 0.8) for s in moving_solids(result, flip).values()])
    reach = max(abs(a) for a in P.TILT_RANGE)
    contact = {}
    for key, sign in (("up_deg", 1), ("down_deg", -1)):
        contact[key] = next((round(float(d), 1) for d in np.arange(0, reach + 1e-9, 0.1)
                             if tilt_points(points, sign * d)[:, 2].min() <= 0), None)
    return contact


def lean_to_ground(result, flip, down_deg, step=2.0):
    """下向きのチルト角ごとに、可動部 (腕・センサ・ケーブル) が床に触れる車体の前傾 (後側は後傾) の角度。
    倒立の揺れや加減速で車体がこの角度まで傾くと腕が床に触れるため、下向きの指令の上限を決める表になる。"""
    points = np.concatenate([surface_points(mesh(s), 0.8) for s in moving_solids(result, flip).values()])
    fixed = np.concatenate([surface_points(mesh(s), 0.8) for k, s in fixed_solids(result, 1).items()
                            if not k.startswith("robot_")])
    table = {}
    for d in np.arange(0.0, down_deg + 1e-9, step):
        table[f"{-d:g}" if d else "0"] = first_contact_tilt(tilt_points(points, -d), 1)
    return {"fixed_parts": first_contact_tilt(fixed, 1), "moving_parts_by_down_tilt": table}


def servo_wheel_report(result, pos):
    """サーボホイール (チルト軸と同軸の円板) と、サーボ本体以外の固定側の最小距離。"""
    wheel = solid(model.servo_wheel_shape())
    fixed = {k: v for k, v in fixed_solids(result, pos).items()
             if k not in ("servo_body", "servo_upper", "servo_cable_exit")}
    gaps = {k: distance(wheel, v) for k, v in fixed.items()}
    name = min(gaps, key=gaps.get)
    return {"min_clearance_mm": round(gaps[name], 2), "nearest": name}


def servo_cable_report(pos):
    """サーボケーブルの想定経路 (typedsolid では固定側の keepout) と BALA2 の車輪 (円柱) の最小距離。"""
    route = compound(solid(v) for v in model.servo_route_shapes(pos).values())
    wheels = compound(solid(v) for k, v in model.robot_shapes().items() if k.startswith("robot_wheel"))
    return {"robot_wheel_clearance_mm": round(distance(route, wheels), 2)}


def pin_play_report():
    """センサ腕をホイールに留める 2 本のピンのがたによる、チルトの回転のがた。

    ピンの軸と、ホイールの穴・腕の穴の径の差の半分ずつを足した分だけ、ピンが周方向へずれるとみなす
    (山の締めしろは見込まない安全側)。サーボの可動範囲の端にこのがたを足した角が、首振りの検査範囲
    (TILT_RANGE) に収まることを確かめる。"""
    slip = (P.SV_WHEEL_HOLE_D - P.PIN_SHAFT_D) / 2 + (P.PIN_D - P.PIN_SHAFT_D) / 2
    play = float(np.degrees(slip / P.SV_WHEEL_HOLE_R))
    reach = P.SERVO_TRAVEL + play
    assert reach <= min(abs(a) for a in P.TILT_RANGE), (reach, P.TILT_RANGE)
    return {"pin_slip_mm": round(slip, 3), "play_deg": round(play, 2),
            "play_at_window_mm": round(float(np.radians(play)) * (P.SENSOR_FRONT_Y - P.AXIS_Y), 2),
            "servo_travel_plus_play_deg": round(reach, 2), "checked_range_deg": list(P.TILT_RANGE)}


# ---- 表示・解析用の外形 ----
def scenes(shapes, display):
    """確認画像と解析に使う、前後のユニットの外形 (車体座標) を WORK/scenes へ書く。"""
    def both(moving=(), still=(), tilt=0):
        return compound([*still, *(mirror_y(s) for s in still), *(tilted(s, tilt) for s in moving),
                         *(rear_tilted(s, tilt) for s in moving)])

    sensor_boxes = compound(solid(v) for v in model.sensor_shapes().values())
    servo_boxes = compound(solid(v) for k, v in model.servo_shapes(1).items() if k != "servo_upper")
    wheel = solid(model.servo_wheel_shape())
    fixed = [shapes["bracket"], shapes["servo_holder"]]
    out = {"robot_0": display["robot"]}
    for tilt in TILTS:
        out[f"printed_{tilt}"] = both([shapes["sensor_arm"]], fixed, tilt)
        out[f"sensors_{tilt}"] = both([sensor_boxes], tilt=tilt)
        out[f"servos_{tilt}"] = both([wheel], [servo_boxes], tilt)
        out[f"servo_model_{tilt}"] = both([display["servo_wheel"]], [display["servo"]], tilt)
        out[f"sensor_model_{tilt}"] = both([display["sensor"]], tilt=tilt)
    for key, shape in out.items():
        write_stl(shape, WORK / "scenes" / f"{key}.stl", SCENE_TOLERANCE, binary=True)


# ---- 視野・床・質量 ----
def in_cones(points, deg, radius=WINDOW_RADIUS):
    """受光窓の視野 25° の円錐 (窓の大きさを含む) に入る点の数。"""
    tan = np.tan(np.radians(BEAM_HALF_ANGLE))
    center, normal = window(deg)
    rel = points - (center - normal * (radius / tan))
    axial = rel @ normal
    radial = np.linalg.norm(rel - axial[:, None] * normal, axis=1)
    return int(((axial > radius / tan + 0.05) & (radial < axial * tan - 0.05)).sum())


def floor_reach(deg, radius=WINDOW_RADIUS):
    """受光窓の前面から、視野の下端が床に届くまでの水平距離 (mm)。届かなければ None。"""
    lower = np.radians(deg - BEAM_HALF_ANGLE)
    if lower >= 0:
        return None
    center, _ = window(deg)
    edge_z = center[2] - radius * np.cos(np.radians(deg))
    return round(float(edge_z / np.tan(-lower)), 1)


def first_contact_tilt(points, direction):
    """車軸まわりに前 (+1) または後ろ (-1) へ傾けたとき、点が床に届く最小角 (deg)。"""
    r = P.WHEEL_R
    for deg in np.arange(0, 90.01, 0.1):
        t = np.radians(deg)
        z = (points[:, 2] - r) * np.cos(t) - direction * points[:, 1] * np.sin(t)
        if (z <= -r).any():
            return round(float(deg), 1)
    return None


def print_mass(tris, shell=1.2, infill=0.15, voxel=0.25):
    """外殻 shell mm を中実、内部を infill の割合とみなした印刷質量の概算 (g)。

    スライサの壁 3 本 (約 1.2 mm) と充填率 15% を想定した目安で、実際の値は印刷後に量る。
    """
    low = tris.reshape(-1, 3).min(axis=0) - voxel
    high = tris.reshape(-1, 3).max(axis=0) + voxel
    nx, ny, nz = np.ceil((high - low) / voxel).astype(int)
    xs = low[0] + (np.arange(nx) + 0.5) * voxel + 1.3e-4
    ys = low[1] + (np.arange(ny) + 0.5) * voxel + 1.7e-4
    zs = low[2] + (np.arange(nz) + 0.5) * voxel
    hits = [[[] for _ in range(ny)] for _ in range(nx)]
    for a, b, c in tris:
        d = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(d) < 1e-12:
            continue
        i0, i1 = np.searchsorted(xs, [min(a[0], b[0], c[0]), max(a[0], b[0], c[0])])
        j0, j1 = np.searchsorted(ys, [min(a[1], b[1], c[1]), max(a[1], b[1], c[1])])
        if i0 >= i1 or j0 >= j1:
            continue
        gx, gy = np.meshgrid(xs[i0:i1], ys[j0:j1], indexing="ij")
        l1 = ((b[1] - c[1]) * (gx - c[0]) + (c[0] - b[0]) * (gy - c[1])) / d
        l2 = ((c[1] - a[1]) * (gx - c[0]) + (a[0] - c[0]) * (gy - c[1])) / d
        l3 = 1 - l1 - l2
        inside = (l1 >= 0) & (l2 >= 0) & (l3 >= 0)
        z = l1 * a[2] + l2 * b[2] + l3 * c[2]
        for i, j in zip(*np.nonzero(inside)):
            hits[i0 + i][j0 + j].append(z[i, j])
    filled = np.zeros((nx, ny, nz), dtype=bool)
    for i in range(nx):
        for j in range(ny):
            zz = sorted(hits[i][j])
            for k in range(0, len(zz) - 1, 2):
                filled[i, j] |= (zs > zz[k]) & (zs < zz[k + 1])
    core = filled.copy()
    for _ in range(int(round(shell / voxel))):
        eroded = core.copy()
        for axis in range(3):
            for step in (1, -1):
                eroded &= np.roll(core, step, axis=axis)
        core = eroded
    shell_cm3 = (filled & ~core).sum() * voxel ** 3 / 1000
    core_cm3 = core.sum() * voxel ** 3 / 1000
    return round(float((shell_cm3 + infill * core_cm3) * PLA_DENSITY), 1)


def view_report():
    tilts = {}
    for tilt in TILTS:
        others = np.concatenate([surface_points(scene("printed", tilt)), surface_points(scene("servos", tilt)),
                                 surface_points(scene("robot", 0), 1.5)])
        sensors = surface_points(scene("sensors", tilt))
        unit = np.concatenate([surface_points(scene(n, tilt)) for n in ("printed", "sensors", "servos")])
        tilts[str(tilt)] = {
            "view_obstruction_points": in_cones(others, tilt) + in_cones(sensors[sensors[:, 1] < 0], tilt),
            "floor_in_view_from_face_mm": floor_reach(tilt),
            "body_tilt_to_ground_deg": first_contact_tilt(unit, 1),
        }
    return tilts


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    OUT.mkdir(exist_ok=True)
    WORK.mkdir(parents=True, exist_ok=True)
    rev = typedsolid_revision()
    check_pin_copies()
    results, checks = run_checks()
    shapes = results["front_pos+1"].shapes
    ups = {part.id: part.manufacturing[0].orientation.up for part in model.printed_parts()}

    report = {}
    for part, quantity in PARTS.items():
        target = OUT / f"{part}.stl"
        if part in ups:
            placed, shift = to_print(shapes[part], ups[part])
            write_stl(placed, target, STL_TOLERANCE, binary=False)
        else:
            openscad(part, target)
            shift = ground_ascii(target)
        report[part] = {"quantity": quantity, "print_z_shift_mm": round(shift, 6), **inspect(target)}
        print(f"Validated: {part}", flush=True)

    display = build(model.display_model(), cache_dir=WORK / "typedsolid-cache").shapes
    sources = {**display, **{k: shapes[k] for k in ("bracket", "servo_holder", "sensor_arm")}}
    report["assembly_meshes"] = {}
    for name in ASSEMBLY_MESHES:
        target = ASSEMBLY / f"{name}.stl"
        if name == "pin":
            openscad("asm_pin", target, binary=True)
        else:
            write_stl(sources[name], target, SCENE_TOLERANCE, binary=True)
        report["assembly_meshes"][name] = hashlib.sha256(target.read_bytes()).hexdigest()
    scenes(shapes, display)

    sweeps = {}
    for name, pos, flip in model.variants():
        sweeps[name] = fine_sweep(results[name], pos, flip)
        print(f"Sweep {name}: {sweeps[name]['min_clearance_mm']} mm at {sweeps[name]['at_deg']} deg "
              f"{sweeps[name]['between']}", flush=True)
    worst = min(sweeps, key=lambda k: sweeps[k]["min_clearance_mm"])
    assert sweeps[worst]["min_clearance_mm"] >= P.TILT_CLEARANCE, sweeps[worst]
    contact = {"front": floor_contact(results["front_pos+1"], False),
               "rear": floor_contact(results["rear_pos+1"], True)}
    lean = {"front": lean_to_ground(results["front_pos+1"], False, contact["front"]["down_deg"] or 0),
            "rear": lean_to_ground(results["rear_pos+1"], True, contact["rear"]["down_deg"] or 0)}
    wheel = {f"servo_pos{pos:+d}": servo_wheel_report(results[f"front_pos{pos:+d}"], pos)
             for pos in P.SERVO_POSITIONS}
    cable = {f"servo_pos{pos:+d}": servo_cable_report(pos) for pos in P.SERVO_POSITIONS}
    for item in (*wheel.values(), *cable.values()):
        assert min(v for v in item.values() if isinstance(v, float)) > 0, item
    tilts = view_report()
    for tilt, item in tilts.items():
        assert item["view_obstruction_points"] == 0, (tilt, item)

    upright = np.concatenate([surface_points(scene(n, 0)) for n in ("printed", "sensors", "servos")])
    sensor0 = scene("sensors", 0)
    m = {part: print_mass(triangles(OUT / f"{part}.stl"), voxel=0.1 if part == "pin" else 0.25)
         for part in ("bracket", "sensor_arm", "servo_holder", "pin")}
    unit = m["bracket"] + m["sensor_arm"] + m["servo_holder"] + PINS_PER_UNIT * m["pin"] + SENSOR_MASS + SERVO_MASS
    report["assembly_checks"] = {
        "typedsolid": {"revision": rev, "variants": checks},
        "layout_mm": {"tilt_axis_y": round(P.AXIS_Y, 3), "tilt_axis_z": P.AXIS_Z, "cable_x": P.CABLE_X,
                      "sensor_back_y": round(P.AXIS_Y + P.SENSOR_BACK, 3),
                      "front_y": round(float(sensor0[:, :, 1].max()), 2),
                      "overall_width": round(float(upright[:, 0].max() - upright[:, 0].min()), 1)},
        "tilt_sweep": {"range_deg": list(P.TILT_RANGE), "step_deg": SWEEP_STEP,
                       "required_clearance_mm": P.TILT_CLEARANCE,
                       "min_clearance_mm": sweeps[worst]["min_clearance_mm"], "worst_variant": worst,
                       "variants": sweeps},
        "floor_contact_tilt_deg": contact,
        "lean_to_ground_deg_by_down_tilt": lean,
        "servo_wheel": wheel,
        "servo_cable_route": cable,
        "tilt_pin_play": pin_play_report(),
        "tilts": tilts,
        "forward_tilt_to_ground_deg": first_contact_tilt(upright, 1),
        "backward_tilt_to_ground_deg": first_contact_tilt(upright, -1),
        "mass_g": {"bracket_print_estimate": m["bracket"], "sensor_arm_print_estimate": m["sensor_arm"],
                   "servo_holder_print_estimate": m["servo_holder"], "pin_print_estimate": m["pin"],
                   "pins_per_unit": PINS_PER_UNIT, "sensor": SENSOR_MASS, "servo": SERVO_MASS,
                   "per_unit_with_printed_holder_pins_without_wheel": round(unit, 1), "robot": ROBOT_MASS},
    }
    (OUT / "validation.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    summary = {k: v for k, v in report["assembly_checks"].items() if k not in ("tilt_sweep", "typedsolid")}
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
