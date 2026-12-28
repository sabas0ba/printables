"""build.py・check.py・render.py が共有する定数とメッシュの処理。typedsolid と OpenSCAD は使わない。"""
import hashlib
from pathlib import Path
import re
import struct
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "output"
WORK = ROOT.parent / ".work" / ROOT.name
sys.path.insert(0, str(ROOT / "src"))

import params  # noqa: E402

PARTS = {"bracket": 2, "sensor_arm": 2, "servo_holder": 2, "pin": 18, "coupon": 0}
# 組み立て手順ページ (assembly.toml) が読む、組立位置のメッシュ (バイナリ STL)。
ASSEMBLY = OUT / "assembly"
ASSEMBLY_MESHES = ("bracket", "servo_holder", "servo", "servo_wheel", "sensor_arm", "sensor",
                   "robot", "pin")
TILTS = (-20, 0, 30)          # deg, 視野と床の確認に使うチルト角 (前側で上向きが正、下向きは床に当たる手前)
BEAM_HALF_ANGLE = 12.5        # deg, 公式仕様の視野角 25°
WINDOW_RADIUS = 4.5           # mm, 受光窓 (8 x 4) を包む円の半径
SWEEP_STEP = 1.0              # deg, 首振りの細かい検査の刻み

VERTEX = re.compile(r"vertex\s+([-\d.e+]+)\s+([-\d.e+]+)\s+([-\d.e+]+)")


def triangles(path):
    """STL (ASCII またはバイナリ) を (N, 3, 3) の配列で返す。"""
    data = Path(path).read_bytes()
    if len(data) >= 84:
        count = struct.unpack_from("<I", data, 80)[0]
        if len(data) == 84 + 50 * count:
            records = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)),
                                                          ("a", "<u2")]), count=count, offset=84)
            return records["v"].astype(float)
    values = VERTEX.findall(data.decode())
    return np.array(values, dtype=float).reshape(-1, 3, 3)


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
            "sha256": hashlib.sha256(Path(path).read_bytes()).hexdigest()}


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


def tilt_points(points, deg):
    """チルト軸 (x 方向) まわりに deg 度回す (前側で上向きが正)。"""
    t = np.radians(deg)
    out = points.copy()
    dy, dz = points[..., 1] - params.AXIS_Y, points[..., 2] - params.AXIS_Z
    out[..., 1] = params.AXIS_Y + dy * np.cos(t) - dz * np.sin(t)
    out[..., 2] = params.AXIS_Z + dy * np.sin(t) + dz * np.cos(t)
    return out


def scene_path(name, tilt=0):
    return WORK / "scenes" / f"{name}_{tilt}.stl"


def scene(name, tilt=0):
    """build.py が書いた表示・検査用の外形 (車体座標)。"""
    return triangles(scene_path(name, tilt))


def window(deg):
    """前側の受光窓の中心と向き。窓は x = 0、チルト軸の高さにある。"""
    t = np.radians(deg)
    normal = np.array([0.0, np.cos(t), np.sin(t)])
    center = tilt_points(np.array([[0.0, params.SENSOR_FRONT_Y, params.AXIS_Z]]), deg)[0]
    return center, normal


def grove_cable_path(deg):
    """前側の Grove ケーブルの中心線: プラグから後ろへ出して壁の後面を +x へ通し、壁の端でフィンの +x 面へ
    曲げてチルト軸の上で結束し、アームの面まで。チルト軸より前は腕と一緒に回る。"""
    x, z, r = params.CABLE_X, params.AXIS_Z, params.CABLE_R
    plug_z = params.SENSOR_Z0 + params.S_THK - params.PLUG_H / 2
    plug_end = params.AXIS_Y + params.SENSOR_BACK - params.PLUG_OUT
    behind = params.AXIS_Y + params.WALL_Y0 - r
    moving = np.array([[0, plug_end, plug_z], [0, plug_end - 2.5, z], [params.WALL_X0 - 3, behind, z],
                       [x - 2, behind, z], [x, behind - 2, z], [x, params.AXIS_Y + 6, z]])
    fixed = np.array([[x, params.AXIS_Y, z], [x, params.ARM_FACE_Y, z]])
    return np.concatenate([tilt_points(moving, deg), fixed])


def servo_cable_path(pos=1):
    """前側のサーボケーブルの想定経路の中心線 (model.servo_route_shapes と同じ経路)。"""
    p = params
    tip = p.clamp_zc(1) - (p.CLAMP_LEN / 2 + p.SV_CABLE_LEN)
    z = tip + p.SV_ROUTE_HALF
    end = p.clamp_zc(1) - p.SG90_LEN / 2
    y0 = p.CLAMP_BACK_Y + sum(p.SV_CABLE_Y) / 2
    y1 = p.ARM_FACE_Y + p.BR_T / 2
    x0 = sum(p.SV_CABLE_X) / 2
    x1 = p.FIN_X[1] + p.SV_ROUTE_HALF
    points = np.array([[x0, y0, end], [x0, y0, z], [p.SV_ROUTE_X, y0, z], [p.SV_ROUTE_X, y1, z],
                       [x1, y1, z], [x1, y1, p.AXIS_Z]])
    if pos < 0:
        points[:, 2] = 2 * p.AXIS_Z - points[:, 2]
    return points
