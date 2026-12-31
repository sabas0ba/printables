"""build.py・check.py・render.py が共有するパス、STL とメッシュの処理、SO-101 の上流データ。typedsolid は使わない。"""
import hashlib
import math
from pathlib import Path
import struct
import sys
import tomllib
import urllib.request
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "output"
WORK = ROOT.parent / ".work" / ROOT.name
CACHE = ROOT.parent / ".work" / "so-arm100"
REFERENCE = tomllib.loads((ROOT / "reference.toml").read_text(encoding="utf-8"))
MUJOCO = "Simulation/SO101/so101_new_calib.xml"
STEP = "STEP/SO101/Follower_Specific/Wrist_Roll_Follower_SO101.step"
sys.path.insert(0, str(ROOT / "src"))

import params as P  # noqa: E402

PARTS = {"mount": 1, "pin_a": 1, "pin_b": 1}


# ---- STL ----
def triangles(path):
    """STL (ASCII またはバイナリ) を (N, 3, 3) の配列で返す。"""
    data = Path(path).read_bytes()
    if len(data) >= 84:
        count = struct.unpack_from("<I", data, 80)[0]
        if len(data) == 84 + 50 * count:
            records = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)),
                                                          ("a", "<u2")]), count=count, offset=84)
            return records["v"].astype(float)
    values = [line.split()[1:] for line in data.decode().splitlines() if line.strip().startswith("vertex")]
    return np.array(values, dtype=float).reshape(-1, 3, 3)


def volume(tris):
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    return float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6)


def inspect(path):
    """閉じた単一メッシュで、最下点が z = 0 にあることを確かめ、外形・体積・SHA-256 を返す。"""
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
    size = [round(float(x), 2) for x in high - low]
    assert all(s <= 256 for s in size), (path, size)
    return {"size_mm": size, "solid_volume_cm3": round(solid / 1000, 2), "triangles": len(tris),
            "watertight": True, "components": components,
            "sha256": hashlib.sha256(Path(path).read_bytes()).hexdigest()}


def flat_normals(tris):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)


# ---- 座標 ----
def to_gripper_points(points):
    """カメラ座標の点 (..., 3) をグリッパ座標へ (model.to_gripper と同じ変換)。"""
    s, c = math.sin(math.radians(P.TILT)), math.cos(math.radians(P.TILT))
    lx, ly, lz = P.LENS_POSITION
    x, y, z = points[..., 0], points[..., 1], points[..., 2]
    return np.stack([lx - x, ly - y * s - z * c, lz - y * c + z * s], axis=-1)


def from_print(tris, shift):
    """印刷姿勢の STL (上が +z) をグリッパ座標へ戻す (build.to_print の逆)。"""
    out = tris.copy()
    out[..., 2] -= shift
    return np.stack([out[..., 2], out[..., 1], -out[..., 0]], axis=-1)


# ---- 点群 ----
def surface_samples(tris, step=0.7):
    """三角形の上に step 程度の間隔で取った点と頂点。半分の大きさの格子ごとに 1 点に間引く。"""
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    longest = np.max(np.stack([np.linalg.norm(b - a, axis=1), np.linalg.norm(c - b, axis=1),
                               np.linalg.norm(a - c, axis=1)]), axis=0)
    divisions = np.ceil(longest / step).astype(int)
    points = [tris.reshape(-1, 3)]
    for n in np.unique(divisions):
        if n < 2:
            continue
        mask = divisions == n
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1), indexing="ij")
        keep = i + j <= n
        wa, wb = (i[keep] / n)[:, None], (j[keep] / n)[:, None]
        pts = a[mask][:, None] * (1 - wa - wb)[None] + b[mask][:, None] * wa[None] + c[mask][:, None] * wb[None]
        points.append(pts.reshape(-1, 3))
    points = np.concatenate(points)
    _, first = np.unique(np.floor(points / (step / 2)).astype(np.int64), axis=0, return_index=True)
    return points[np.sort(first)]


def near_points(a, b, radius):
    """b のうち、a のどれかの点から radius 以内の格子にある点。"""
    b = b[np.all((b >= a.min(axis=0) - radius) & (b <= a.max(axis=0) + radius), axis=1)]
    if len(b) == 0:
        return b
    keys = {tuple(k) for k in np.unique(np.floor(a / radius).astype(np.int64), axis=0)}
    offsets = [(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1)]
    mask = np.array([any((k[0] + i, k[1] + j, k[2] + l) in keys for i, j, l in offsets)
                     for k in map(tuple, np.floor(b / radius).astype(np.int64))], dtype=bool)
    return b[mask]


def min_distance(a, b, limit=20.0):
    """2 つの点群の最小距離。limit で打ち切る。"""
    for _ in range(2):
        lo, hi = a.min(axis=0) - limit, a.max(axis=0) + limit
        b = b[np.all((b >= lo) & (b <= hi), axis=1)]
        if len(b) == 0:
            return limit
        a, b = b, a
    keys = np.floor(b / limit).astype(np.int64)
    order = np.lexsort(keys.T)
    keys, b = keys[order], b[order]
    unique, start, count = np.unique(keys, axis=0, return_index=True, return_counts=True)
    index = {tuple(k): (s, s + c) for k, s, c in zip(unique, start, count)}
    a_keys = np.floor(a / limit).astype(np.int64)
    best = limit
    for key in np.unique(a_keys, axis=0):
        near = [index[k] for k in ((key[0] + i, key[1] + j, key[2] + l)
                                   for i in (-1, 0, 1) for j in (-1, 0, 1) for l in (-1, 0, 1)) if k in index]
        if not near:
            continue
        group = a[np.all(a_keys == key, axis=1)]
        others = np.concatenate([b[s:e] for s, e in near])
        for i in range(0, len(others), 4000):
            chunk = others[i:i + 4000]
            d2 = ((group[:, None, :] - chunk[None, :, :]) ** 2).sum(axis=2)
            best = min(best, float(np.sqrt(d2.min())))
    return best


def inside_outline(points, outline):
    """点 (x, y) が反時計回りの凸多角形 outline の内側か辺の上にあるか。"""
    poly = np.asarray(outline)
    edges = np.roll(poly, -1, axis=0) - poly
    rel = points[:, None, :2] - poly[None]
    cross = edges[None, :, 0] * rel[..., 1] - edges[None, :, 1] * rel[..., 0]
    return np.all(cross >= -0.05, axis=1)


def segment_hits(origin, target, tris, stop_short=2.0):
    """origin から target の stop_short mm 手前までの線分が横切る三角形の数。"""
    d = target - origin
    end = 1 - stop_short / np.linalg.norm(d)
    e1 = tris[:, 1] - tris[:, 0]
    e2 = tris[:, 2] - tris[:, 0]
    p = np.cross(d, e2)
    det = (e1 * p).sum(axis=1)
    ok = np.abs(det) > 1e-12
    inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
    s = origin - tris[:, 0]
    a = (s * p).sum(axis=1) * inv
    q = np.cross(s, e1)
    b = (q * d).sum(axis=1) * inv
    t = (q * e2).sum(axis=1) * inv
    return int((ok & (a >= 0) & (b >= 0) & (a + b <= 1) & (t > 1e-6) & (t < end)).sum())


# ---- SO-101 の上流データ (reference.toml) ----
def fetch():
    """reference.toml のファイルを固定した commit から CACHE へ取得し、SHA-256 を照合する。"""
    upstream = REFERENCE["upstream"]
    for entry in REFERENCE["files"]:
        path = CACHE / entry["path"]
        if not path.exists():
            url = f"https://raw.githubusercontent.com/{upstream['repository']}/{upstream['commit']}/{entry['path']}"
            path.parent.mkdir(parents=True, exist_ok=True)
            with urllib.request.urlopen(url, timeout=60) as response:
                path.write_bytes(response.read())
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        if digest != entry["sha256"]:
            raise SystemExit(f"{entry['path']}: SHA-256 {digest} が reference.toml と違う")


def _quaternion(q):
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    m = np.eye(4)
    m[:2, :2] = [[c, -s], [s, c]]
    return m


def _pose(element):
    m = np.eye(4)
    m[:3, :3] = _quaternion([float(v) for v in element.get("quat", "1 0 0 0").split()])
    m[:3, 3] = [float(v) * 1000 for v in element.get("pos", "0 0 0").split()]
    return m


class Arm:
    """MuJoCo モデルの body・関節・site (mm)。"""

    def __init__(self):
        root = ET.parse(CACHE / MUJOCO).getroot()
        files = {m.get("name") or Path(m.get("file")).stem: m.get("file") for m in root.iter("mesh")}
        self.bodies, self.joints, self.sites = {}, {}, {}
        for body in root.iter("body"):
            geoms = [(g.get("mesh"), _pose(g)) for g in body.findall("geom")
                     if g.get("class") == "visual" and g.get("mesh")]
            self.bodies[body.get("name")] = (_pose(body), geoms)
            joint = body.find("joint")
            if joint is not None:
                self.joints[joint.get("name")] = [float(v) for v in joint.get("range").split()]
            for site in body.findall("site"):
                self.sites[site.get("name")] = np.array([float(v) * 1000 for v in site.get("pos").split()])
        self.meshes = {}
        for name, file in files.items():
            path = CACHE / Path(MUJOCO).parent / "assets" / file
            if path.exists():
                self.meshes[name] = triangles(path) * 1000
        self._samples = {}

    def triangles(self, body, transform):
        """body の mesh を transform で置いた (名前, 三角形) の一覧。"""
        out = []
        for mesh, local in self.bodies[body][1]:
            m = transform @ local
            out.append((mesh, self.meshes[mesh] @ m[:3, :3].T + m[:3, 3]))
        return out

    def samples(self, body, transform, step):
        out = []
        for mesh, local in self.bodies[body][1]:
            key = (mesh, step)
            if key not in self._samples:
                self._samples[key] = surface_samples(self.meshes[mesh], step)
            m = transform @ local
            out.append((f"{body}/{mesh}", self._samples[key] @ m[:3, :3].T + m[:3, 3]))
        return out

    def gripper_from_wrist(self, roll):
        return np.linalg.inv(self.bodies["gripper"][0] @ rot_z(roll))

    def gripper_from_lower_arm(self, roll, flex):
        return self.gripper_from_wrist(roll) @ np.linalg.inv(self.bodies["wrist"][0] @ rot_z(flex))

    def jaw(self, angle):
        return self.bodies["moving_jaw_so101_v1"][0] @ rot_z(angle)
