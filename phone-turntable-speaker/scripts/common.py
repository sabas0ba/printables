"""Constants and mesh handling shared by build.py, check.py and render.py. No typedsolid here."""
import hashlib
from pathlib import Path
import struct
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "output"
WORK = ROOT.parent / ".work" / ROOT.name
sys.path.insert(0, str(ROOT / "src"))

import params  # noqa: E402

# Printed files and how many of each. The four spacers are one shape.
PARTS = {"base": 1, "divider": 1, "deck": 1, "tonearm": 1, "spacer": 4}
# Meshes in their assembled place for the figures (binary STL in OUT / "assembly").
ASSEMBLY = OUT / "assembly"
ASSEMBLY_MESHES = ("base", "divider", "deck", "tonearm", "spacers", "iphone_16_pro", "iphone_17")


def triangles(path):
    """Binary STL as an (N, 3, 3) array."""
    data = Path(path).read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    assert len(data) == 84 + 50 * count, f"not a binary STL: {path}"
    records = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
                            count=count, offset=84)
    return records["v"].astype(float)


def volume(tris):
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    return float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6)


def inspect(path):
    """A closed single mesh on z = 0 that fits the printer; its size and volume."""
    tris = triangles(path)
    assert len(tris), path
    keys = [tuple(p) for p in np.round(tris.reshape(-1, 3), 5)]
    index = {}
    ids = np.array([index.setdefault(k, len(index)) for k in keys]).reshape(-1, 3)
    edges = np.sort(np.concatenate([ids[:, [0, 1]], ids[:, [1, 2]], ids[:, [2, 0]]]), axis=1)
    _, counts = np.unique(edges, axis=0, return_counts=True)
    assert (counts == 2).all(), f"open mesh: {path}"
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
    assert components == 1, f"separate pieces: {path}"
    solid = volume(tris)
    assert solid > 0, path
    low, high = tris.reshape(-1, 3).min(axis=0), tris.reshape(-1, 3).max(axis=0)
    assert abs(low[2]) < 1e-3, (path, low)
    size = [round(float(x), 2) for x in high - low]
    bed = sorted(params.BUILD_VOLUME[:2])
    assert sorted(size[:2])[0] <= bed[0] and sorted(size[:2])[1] <= bed[1] and size[2] <= params.BUILD_VOLUME[2], \
        (path, size)
    return {"size_mm": size, "solid_volume_cm3": round(solid / 1000, 2), "triangles": len(tris),
            "watertight": True, "components": components,
            "sha256": hashlib.sha256(Path(path).read_bytes()).hexdigest()}
