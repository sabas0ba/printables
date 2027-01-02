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

PARTS = {"holder": 2, "pin": 12, "coupon": 0}
SCENES = ("robot", "holders", "sensors", "cables")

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
    return np.array(VERTEX.findall(data.decode()), dtype=float).reshape(-1, 3, 3)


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
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    solid = float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6)
    assert solid > 0, path
    low, high = tris.reshape(-1, 3).min(axis=0), tris.reshape(-1, 3).max(axis=0)
    assert abs(low[2]) < 1e-3, (path, low)
    size = [round(float(x), 3) for x in high - low]
    assert all(s <= 256 for s in size), (path, size)
    return {"size_mm": size, "solid_volume_cm3": round(solid / 1000, 3), "triangles": len(tris),
            "watertight": True, "components": components,
            "sha256": hashlib.sha256(Path(path).read_bytes()).hexdigest()}


def surface_points(tris, step=0.8):
    """三角形の頂点・辺・面上の点を step 程度の間隔で返す。"""
    points = [tris.reshape(-1, 3)]
    for a, b, c in tris:
        n = int(max(np.linalg.norm(b - a), np.linalg.norm(c - a), np.linalg.norm(c - b)) / step) + 1
        if n < 2:
            continue
        u, v = np.meshgrid(np.linspace(0, 1, n + 1), np.linspace(0, 1, n + 1))
        keep = u + v <= 1 + 1e-9
        u, v = u[keep], v[keep]
        points.append(a + u[:, None] * (b - a) + v[:, None] * (c - a))
    return np.concatenate(points)


def scene(name):
    """build.py が書いた前後 2 ユニット分の外形 (車体座標)。"""
    return triangles(WORK / "scenes" / f"{name}.stl")
