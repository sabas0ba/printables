"""OpenSCAD で STL を生成し、メッシュ・干渉・首振り範囲・視野・質量を検査して validation.json に記録する。

リポジトリのルートで実行する。OpenSCAD 2021.01 を PATH に置く (README 参照)。
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "output"
WORK = ROOT.parent / ".work" / ROOT.name
SOURCE = ROOT / "src" / "mount.scad"
PARTS = {"bracket": 2, "sensor_arm": 2, "servo_holder": 2, "pin": 18, "coupon": 0}
# 組み立て手順ページ (assembly.toml) が読む、組立位置のメッシュ (バイナリ STL)。
ASSEMBLY = OUT / "assembly"
ASSEMBLY_MESHES = ("bracket", "servo_holder", "servo", "servo_wheel", "sensor_arm", "sensor",
                   "robot", "pin")
PINS_PER_UNIT = 9            # アーム 3、金具 2、ホイール 2、センサ 2
TILTS = (-30, 0, 30)          # deg, 検査と確認画像に使うチルト角 (上向きが正)
SERVO_POSITIONS = (1, -1)     # サーボ金具の取り付け位置 (軸のずれの向き 2 通り)
SCENES = [(name, tilt) for tilt in TILTS for name in ("printed", "sensors", "servos", "servo_model")]
SCENES += [("robot", 0), ("moving", 0), ("moving_rear", 0)]
CHECKS = [("check_bracket", 0, 1), ("check_sensor", 0, 1)]
CHECKS += [("check_holder", 0, pos) for pos in SERVO_POSITIONS]
CHECKS += [(name, tilt, pos) for name in ("check_robot", "check_moving", "check_moving_rear")
           for tilt in TILTS for pos in SERVO_POSITIONS]

PLA_DENSITY = 1.24      # g/cm3
SENSOR_MASS = 1.7       # g, Unit Mini ToF-90° 1 個 (公式仕様)
SERVO_MASS = 9.0        # g, サーボ 1 個 (公式仕様)
ROBOT_MASS = 161.0      # g, BALA2 Fire (公式仕様)
BEAM_HALF_ANGLE = 12.5  # deg, 公式仕様の視野角 25°
WINDOW_RADIUS = 4.5     # mm, 受光窓 (8 x 4) を包む円の半径
ARM_TOP_Z = 48.0        # mm, mount.scad の arm_z の上端
SWEEP_MARGIN = 1.0      # mm, 首振り範囲を決める最小隙間
SWEEP_STEP = 0.5        # deg
MIN_SWEEP = 30.0        # deg, 上下とも少なくともこの角度まで振れること


def parameter(name):
    text = SOURCE.read_text()
    return float(re.search(rf"^{name}\s*=\s*([-\d.]+)", text, re.M)[1])


def vector(name):
    text = SOURCE.read_text()
    return json.loads(re.search(rf"^{name}\s*=\s*(\[[^\]]*\])", text, re.M)[1])


def layout():
    """bracket の生成ログに出した LAYOUT 行の値。"""
    line = re.search(r"LAYOUT (.*)\"", (WORK / "bracket.log").read_text())[1]
    return {key: json.loads(value)
            for key, value in re.findall(r"(\w+)=(\[[^\]]*\]|[-\d.]+)", line)}


def openscad(part, target, tilt=0, pos=1, binary=False):
    export = ["--export-format", "binstl"] if binary else []
    result = subprocess.run(["openscad", "-o", str(target), *export, "-D", f'part="{part}"',
                             "-D", f"tilt={tilt}", "-D", f"servo_pos={pos}", str(SOURCE)],
                            capture_output=True, text=True)
    (WORK / f"{target.stem}.log").write_text(result.stdout + result.stderr)
    return result


def triangles(path):
    """ASCII STL を (N, 3, 3) の配列で返す。"""
    values = re.findall(r"vertex\s+([-\d.e+]+)\s+([-\d.e+]+)\s+([-\d.e+]+)", path.read_text())
    return np.array(values, dtype=float).reshape(-1, 3, 3)


def ground(path):
    """最下点を Z=0 に移し、移動量を返す。"""
    low = triangles(path)[:, :, 2].min()
    if abs(low) > 1e-9:
        def move(match):
            return f"vertex {match[1]} {match[2]} {float(match[3]) - low:.9g}"
        path.write_text(re.sub(r"vertex\s+([-\d.e+]+)\s+([-\d.e+]+)\s+([-\d.e+]+)",
                               move, path.read_text()))
    return float(low)


def volume(tris):
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    return float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6)


def inspect(path):
    """閉じた単一メッシュであることと外形・体積を確かめる。"""
    tris = triangles(path)
    assert len(tris), path
    keys = [tuple(p) for p in np.round(tris.reshape(-1, 3), 6)]
    index = {}
    ids = np.array([index.setdefault(k, len(index)) for k in keys]).reshape(-1, 3)
    edges = np.sort(np.concatenate([ids[:, [0, 1]], ids[:, [1, 2]], ids[:, [2, 0]]]), axis=1)
    _, counts = np.unique(edges, axis=0, return_counts=True)
    assert (counts == 2).all(), f"開いたメッシュ: {path}"
    parent = list(range(len(index)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for a, b in edges:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb
    components = len({find(i) for i in range(len(index))})
    assert components == 1, f"分離した部品: {path}"
    solid = volume(tris)
    assert solid > 0, path
    low, high = tris.reshape(-1, 3).min(axis=0), tris.reshape(-1, 3).max(axis=0)
    assert abs(low[2]) < 1e-3, (path, low)
    size = [round(float(x), 3) for x in high - low]
    assert all(s <= 256 for s in size), (path, size)
    return {"size_mm": size, "solid_volume_cm3": round(solid / 1000, 3),
            "triangles": len(tris), "watertight": True, "components": components,
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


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
    solid = np.zeros((nx, ny, nz), dtype=bool)
    for i in range(nx):
        for j in range(ny):
            zz = sorted(hits[i][j])
            for k in range(0, len(zz) - 1, 2):
                solid[i, j] |= (zs > zz[k]) & (zs < zz[k + 1])
    core = solid.copy()
    for _ in range(int(round(shell / voxel))):
        eroded = core.copy()
        for axis in range(3):
            for step in (1, -1):
                eroded &= np.roll(core, step, axis=axis)
        core = eroded
    shell_cm3 = (solid & ~core).sum() * voxel ** 3 / 1000
    core_cm3 = core.sum() * voxel ** 3 / 1000
    return round(float((shell_cm3 + infill * core_cm3) * PLA_DENSITY), 1)


def surface_points(tris, step=0.8):
    """三角形の頂点・辺・面上の点を step 程度の間隔で返す。"""
    points = [tris.reshape(-1, 3)]
    for tri in tris:
        a, b, c = tri
        n = int(max(np.linalg.norm(b - a), np.linalg.norm(c - a), np.linalg.norm(c - b)) / step) + 1
        if n < 2:
            continue
        u, v = np.meshgrid(np.linspace(0, 1, n + 1), np.linspace(0, 1, n + 1))
        keep = u + v <= 1 + 1e-9
        u, v = u[keep], v[keep]
        points.append(a + u[:, None] * (b - a) + v[:, None] * (c - a))
    return np.concatenate(points)


def scene(name, tilt=0):
    return triangles(WORK / f"{name}_{tilt}.stl")


def tilt_points(points, deg, lay):
    """チルト軸 (x 方向、位置 axis_y, axis_z) まわりに deg 度回す (前側で上向きが正)。"""
    t = np.radians(deg)
    out = points.copy()
    dy, dz = points[:, 1] - lay["axis_y"], points[:, 2] - lay["axis_z"]
    out[:, 1] = lay["axis_y"] + dy * np.cos(t) - dz * np.sin(t)
    out[:, 2] = lay["axis_z"] + dy * np.sin(t) + dz * np.cos(t)
    return out


def box_distance(points, low, high):
    """点から直方体までの距離 (内部は負)。"""
    low, high = np.asarray(low, float), np.asarray(high, float)
    q = np.abs(points - (low + high) / 2) - (high - low) / 2
    return np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(axis=1), 0)


def obstacles(lay, pos):
    """前側の可動部が避けるもの。mount.scad の bracket・servo_body・robot と同じ直方体。

    servo は印刷金具の底 (金具底面より外) までを含める。
    """
    arm_face, half = parameter("arm_face_y"), parameter("clamp_len") / 2
    clamp_back = arm_face + parameter("br_t")
    zc = lay["axis_z"] + pos * (half - parameter("shaft_end"))
    body, arm_w = parameter("body_half"), parameter("arm_half_w")
    cable_y = vector("sv_cable_y")
    cable_z = lay["sv_cable_zp" if pos > 0 else "sv_cable_zn"]
    return {
        "bracket": ([lay["br_x"][0], arm_face, lay["br_z"][0]],
                    [lay["br_x"][1], clamp_back, lay["br_z"][1]]),
        "servo": ([lay["wheel_in_x"], clamp_back, zc - half],
                  [parameter("clamp_x0") + parameter("hd_floor"), clamp_back + parameter("clamp_depth"), zc + half]),
        "servo_cable": ([lay["sv_cable_x"][0], clamp_back + cable_y[0], cable_z[0]],
                        [lay["sv_cable_x"][1], clamp_back + cable_y[1], cable_z[1]]),
        "cable_fin": ([lay["br_x"][1], arm_face, lay["fin_z"][0]],
                      [lay["fin_x"][1], lay["fin_y"][1], lay["fin_z"][1]]),
        "robot_body": ([-body, -body, parameter("base_z")], [body, body, parameter("top_z")]),
        "robot_arm": ([-arm_w, body, 24.0], [arm_w, arm_face, ARM_TOP_Z]),
    }


def clearance(points, lay, pos):
    """可動部の点と障害物・床・サーボホイールの最小距離 (mm)。"""
    result = {name: float(box_distance(points, *box).min())
              for name, box in obstacles(lay, pos).items()}
    result["floor"] = float(points[:, 2].min())
    wheel = (points[:, 0] > lay["wheel_out_x"] + 0.05) & (points[:, 0] < lay["wheel_in_x"])
    if wheel.any():
        r = np.hypot(points[wheel, 1] - lay["axis_y"], points[wheel, 2] - lay["axis_z"])
        result["servo_wheel"] = float(r.min() - parameter("sv_wheel_d") / 2)
    return result


def worst(points, lay):
    """両方の金具位置での最小隙間と、それを決めたもの。"""
    items = {}
    for pos in SERVO_POSITIONS:
        for name, value in clearance(points, lay, pos).items():
            key = f"{name}_pos{pos:+d}" if name in ("servo", "servo_cable") else name
            items[key] = min(value, items.get(key, value))
    name = min(items, key=items.get)
    return items[name], name


def unit_points(moving, rear, deg, lay):
    """チルト角 deg の前側と後側の可動部の点 (前側の座標)。

    rear は後側の可動部を前側の座標へ移した点 (前側を上下に反転した形)。この座標では、後側の上向きの
    tilt も前側と同じ向きの回転になる。
    """
    return np.concatenate([tilt_points(moving, deg, lay), tilt_points(rear, deg, lay)])


def sweep(moving, rear, lay):
    """前後とも隙間 SWEEP_MARGIN 以上を保てる上下のチルト角 (deg) と、その先で当たるもの。"""
    result = {}
    for direction, key in ((1, "up"), (-1, "down")):
        angle = 0.0
        while angle < 90:
            gap, name = worst(unit_points(moving, rear, direction * (angle + SWEEP_STEP), lay), lay)
            if gap < SWEEP_MARGIN:
                break
            angle += SWEEP_STEP
        result[f"{key}_deg"] = angle
        result[f"{key}_limited_by"] = name if angle < 90 else None
    return result


def servo_cable_route(lay, pos, step=0.5):
    """前側のサーボケーブルの想定経路の点列: 出口の先端から +x へ出し、フィン根元の結束位置まで。"""
    clamp_back = parameter("arm_face_y") + parameter("br_t")
    cable_y = vector("sv_cable_y")
    cable_z = lay["sv_cable_zp" if pos > 0 else "sv_cable_zn"]
    x0, y0 = sum(lay["sv_cable_x"]) / 2, clamp_back + sum(cable_y) / 2
    z0 = cable_z[0] if pos > 0 else cable_z[1]
    x1 = lay["fin_x"][1] + parameter("cable_r")
    corners = np.array([[x0, y0, z0], [x1, y0, z0],
                        [x1, parameter("arm_face_y") + parameter("br_t") / 2, lay["axis_z"]]])
    points = []
    for a, b in zip(corners[:-1], corners[1:]):
        n = max(int(np.linalg.norm(b - a) / step), 1)
        points.append(a + (b - a) * np.linspace(0, 1, n, endpoint=False)[:, None])
    return np.concatenate(points + [corners[-1:]])


def servo_cable_report(moving, rear, lay, limits):
    """想定経路と、首振り範囲内の可動部・BALA2 の車輪との最小距離 (ケーブルの半厚を引いた値)。"""
    half = parameter("sv_cable_t") / 2
    angles = np.arange(-limits["down_deg"], limits["up_deg"] + 1e-9, 1.5)
    result = {}
    for pos in SERVO_POSITIONS:
        route = servo_cable_route(lay, pos)
        gap = min(float(np.sqrt(((unit_points(moving, rear, a, lay)[:, None, :] - route[None]) ** 2)
                                .sum(axis=2)).min()) for a in angles)
        on_wheel = (route[:, 0] > parameter("wheel_x_in")) & (route[:, 0] < parameter("wheel_x_out"))
        wheel = float(np.hypot(route[on_wheel, 1], route[on_wheel, 2] - parameter("wheel_r")).min()
                      - parameter("wheel_r")) if on_wheel.any() else None
        result[f"servo_pos{pos:+d}"] = {"moving_clearance_mm": round(gap - half, 2),
                                        "robot_wheel_clearance_mm":
                                            None if wheel is None else round(wheel - half, 2)}
    return result


def window(lay, deg):
    """前側の受光窓の中心と向き (床基準の座標)。窓は x = 0、チルト軸の高さにある。"""
    front = lay["sensor_front_y"]
    t = np.radians(deg)
    normal = np.array([0.0, np.cos(t), np.sin(t)])
    return tilt_points(np.array([[0.0, front, lay["axis_z"]]]), deg, lay)[0], normal


def in_cones(points, lay, deg, radius=WINDOW_RADIUS):
    """受光窓の視野 25° の円錐 (窓の大きさを含む) に入る点の数。"""
    tan = np.tan(np.radians(BEAM_HALF_ANGLE))
    center, normal = window(lay, deg)
    rel = points - (center - normal * (radius / tan))
    axial = rel @ normal
    radial = np.linalg.norm(rel - axial[:, None] * normal, axis=1)
    return int(((axial > radius / tan + 0.05) & (radial < axial * tan - 0.05)).sum())


def floor_reach(lay, deg, radius=WINDOW_RADIUS):
    """受光窓の前面から、視野の下端が床に届くまでの水平距離 (mm)。届かなければ None。"""
    lower = np.radians(deg - BEAM_HALF_ANGLE)
    if lower >= 0:
        return None
    center, _ = window(lay, deg)
    edge_z = center[2] - radius * np.cos(np.radians(deg))
    return round(float(edge_z / np.tan(-lower)), 1)


def first_contact_tilt(points, direction):
    """車軸まわりに前 (+1) または後ろ (-1) へ傾けたとき、点が床に届く最小角 (deg)。"""
    r = parameter("wheel_r")
    for deg in np.arange(0, 90.01, 0.1):
        t = np.radians(deg)
        z = (points[:, 2] - r) * np.cos(t) - direction * points[:, 1] * np.sin(t)
        if (z <= -r).any():
            return round(float(deg), 1)
    return None


def assembly_report():
    lay = layout()
    moving = surface_points(scene("moving"), 0.6)
    rear = surface_points(scene("moving_rear"), 0.6)
    tilts = {}
    for tilt in TILTS:
        others = np.concatenate([surface_points(scene("printed", tilt)),
                                 surface_points(scene("servos", tilt)),
                                 surface_points(scene("robot"), 1.5)])
        sensors = surface_points(scene("sensors", tilt))
        gap, name = worst(unit_points(moving, rear, tilt, lay), lay)
        unit = np.concatenate([surface_points(scene(n, tilt)) for n in ("printed", "sensors", "servos")])
        tilts[str(tilt)] = {
            "min_clearance_mm": round(gap, 2), "nearest": name,
            "view_obstruction_points": in_cones(others, lay, tilt)
                                       + in_cones(sensors[sensors[:, 1] < 0], lay, tilt),
            "floor_in_view_from_face_mm": floor_reach(lay, tilt),
            "body_tilt_to_ground_deg": first_contact_tilt(unit, 1),
        }
    upright = np.concatenate([surface_points(scene(n, 0)) for n in ("printed", "sensors", "servos")])
    sensor0 = scene("sensors", 0)
    limits = sweep(moving, rear, lay)
    m_bracket = print_mass(triangles(OUT / "bracket.stl"))
    m_arm = print_mass(triangles(OUT / "sensor_arm.stl"))
    m_holder = print_mass(triangles(OUT / "servo_holder.stl"))
    m_pin = print_mass(triangles(OUT / "pin.stl"), voxel=0.1)
    unit = m_bracket + m_arm + m_holder + PINS_PER_UNIT * m_pin + SENSOR_MASS + SERVO_MASS
    return {
        "layout_mm": {"tilt_axis_y": lay["axis_y"], "tilt_axis_z": lay["axis_z"],
                      "cable_x": lay["fin_x"][1] + parameter("cable_r"),
                      "sensor_back_y": lay["sensor_back_y"],
                      "front_y": round(float(sensor0[:, :, 1].max()), 2),
                      "overall_width": round(float(upright[:, 0].max() - upright[:, 0].min()), 1)},
        "interference": {"bracket_servo": False, "sensor_arm_sensor": False, "holder_servo_bracket": False,
                         "parts_robot": False, "moving_parts": False},
        "tilt_range": {**limits, "margin_mm": SWEEP_MARGIN},
        "servo_cable_route": servo_cable_report(moving, rear, lay, limits),
        "tilts": tilts,
        "forward_tilt_to_ground_deg": first_contact_tilt(upright, 1),
        "backward_tilt_to_ground_deg": first_contact_tilt(upright, -1),
        "mass_g": {"bracket_print_estimate": m_bracket, "sensor_arm_print_estimate": m_arm,
                   "servo_holder_print_estimate": m_holder,
                   "pin_print_estimate": m_pin, "pins_per_unit": PINS_PER_UNIT,
                   "sensor": SENSOR_MASS, "servo": SERVO_MASS,
                   "per_unit_with_printed_holder_pins_without_wheel": round(unit, 1),
                   "robot": ROBOT_MASS},
    }


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    OUT.mkdir(exist_ok=True)
    WORK.mkdir(parents=True, exist_ok=True)
    report = {}
    for part, quantity in PARTS.items():
        target = OUT / f"{part}.stl"
        openscad(part, target).check_returncode()
        shift = -ground(target)
        report[part] = {"quantity": quantity, "print_z_shift_mm": round(shift, 6), **inspect(target)}
        print(f"Validated: {part}", flush=True)
    ASSEMBLY.mkdir(exist_ok=True)
    report["assembly_meshes"] = {}
    for name in ASSEMBLY_MESHES:
        target = ASSEMBLY / f"{name}.stl"
        openscad(f"asm_{name}", target, binary=True).check_returncode()
        report["assembly_meshes"][name] = hashlib.sha256(target.read_bytes()).hexdigest()
    for name, tilt in SCENES:
        openscad(name, WORK / f"{name}_{tilt}.stl", tilt).check_returncode()
    for name, tilt, pos in CHECKS:
        target = WORK / f"{name}_{tilt}_{pos}.stl"
        target.unlink(missing_ok=True)
        result = openscad(name, target, tilt, pos)
        # 相手の外形を check_inset だけ縮めてあるため、面の接触は交差にならない。
        assert "Current top level object is empty" in result.stderr, (name, tilt, pos, result.stderr)
        print(f"Passed: {name} tilt={tilt} servo_pos={pos}", flush=True)
    assembly = assembly_report()
    for tilt, item in assembly["tilts"].items():
        assert item["view_obstruction_points"] == 0, (tilt, item)
    limits = assembly["tilt_range"]
    assert min(limits["up_deg"], limits["down_deg"]) >= MIN_SWEEP, limits
    for pos, item in assembly["servo_cable_route"].items():
        assert item["moving_clearance_mm"] >= SWEEP_MARGIN, (pos, item)
        assert item["robot_wheel_clearance_mm"] is None or item["robot_wheel_clearance_mm"] > 0, (pos, item)
    report["assembly_checks"] = assembly
    (OUT / "validation.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(assembly, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
