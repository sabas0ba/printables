"""build.py・check.py・render.py が共有する定数とメッシュの処理。typedsolid は使わない。"""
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

PARTS = {"base": 1, "platter": 1, "old-base": 0, "platter-old-base": 0}   # 組 A を 1 組。組 B は数 0 (別の組)
PREVIEW_DEG = 35.0      # 確認画像で回転板を回しておく角度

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
    """閉じた単一メッシュで、ベッドに接し、造形範囲に収まることを確かめ、外形と体積を返す。"""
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
    assert all(s <= b for s, b in zip(size, params.BED)), (path, size)
    return {"size_mm": size, "solid_volume_cm3": round(solid / 1000, 3),
            "triangles": len(tris), "watertight": True, "components": components,
            "sha256": hashlib.sha256(Path(path).read_bytes()).hexdigest()}


def rotate_z(points, deg):
    t = np.radians(deg)
    c, s = np.cos(t), np.sin(t)
    out = points.copy()
    out[..., 0] = c * points[..., 0] - s * points[..., 1]
    out[..., 1] = s * points[..., 0] + c * points[..., 1]
    return out


def stadium(width, depth, n=24):
    """長円 (直線の辺と半円の端) の輪郭。中心が原点で、長い辺が x 方向。"""
    r = depth / 2
    half = width / 2 - r
    a = np.linspace(-np.pi / 2, np.pi / 2, n)
    right = np.column_stack([half + r * np.cos(a), r * np.sin(a)])
    left = np.column_stack([-half - r * np.cos(a), -r * np.sin(a)])
    return np.concatenate([right, left])
