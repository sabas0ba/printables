"""Check the printed parts against the official shapes of the motors, CoreS3 and Base DIN.

check.py works with simplified envelopes. This script places the official STL
files in the assembly and looks for surface points inside the printed parts. It
downloads the files listed in reference.toml, so it is not part of the offline
check in generate_all.py. The result is written to reference.json.
"""

import hashlib
import json
from pathlib import Path
import tomllib
import urllib.request

import numpy as np

import check
import generate as g


CACHE = g.DIRECTORY.parent / ".work" / "m5-hardware"
DEPTH = 0.1                    # mm; closer points count as contact


def load(name):
    """Triangles of one official file, verified against its recorded hash."""
    data = tomllib.loads((g.DIRECTORY / "reference.toml").read_text(encoding="utf-8"))
    entry = data["files"][name]
    path = CACHE / f"{name}.stl"
    if not path.is_file():
        CACHE.mkdir(parents=True, exist_ok=True)
        url = f"{data['repository'].replace('github.com', 'raw.githubusercontent.com')}/{data['commit']}/{entry['path']}"
        with urllib.request.urlopen(url, timeout=60) as response:
            path.write_bytes(response.read())
    content = path.read_bytes()
    if hashlib.sha256(content).hexdigest() != entry["sha256"]:
        raise ValueError(f"{path} does not match reference.toml")
    record = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
    return np.frombuffer(content, dtype=record, offset=84)["vertices"].astype(float)


def select(triangles, low, high):
    """Triangles that lie completely inside a box of the file's coordinates."""
    inside = ((triangles >= np.array(low) - 0.01) & (triangles <= np.array(high) + 0.01)).all(axis=(1, 2))
    return triangles[inside]


def sample(triangles, step=1.5):
    """Points on the triangles about one step apart."""
    result = [triangles.reshape(-1, 3)]
    longest = np.max([np.linalg.norm(triangles[:, i] - triangles[:, i - 1], axis=1) for i in range(3)], axis=0)
    counts = np.ceil(longest / step).astype(int)
    for count in np.unique(counts[counts > 1]):
        i, j = np.meshgrid(np.arange(count + 1), np.arange(count + 1))
        keep = i + j <= count
        u, v = (i[keep] / count)[None, :, None], (j[keep] / count)[None, :, None]
        a, b, c = (triangles[counts == count][:, k][:, None, :] for k in range(3))
        result.append((a + u * (b - a) + v * (c - a)).reshape(-1, 3))
    return np.unique(np.round(np.concatenate(result), 2), axis=0)


def surface(workplane):
    """Triangles of a printed part, without those that are vertical."""
    vertices, faces = g.shape_of(workplane).tessellate(0.05, 0.6)
    corners = np.array([v.toTuple() for v in vertices])[np.array(faces)]
    a, b, c = corners[:, 0], corners[:, 1], corners[:, 2]
    area = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
    return corners[np.abs(area) > 1e-9]


def inside(cloud, corners, tile=6.0):
    """Points inside a closed surface, by counting the faces above each point."""
    # A small fixed offset keeps the rays off edges and vertices.
    points = cloud + np.array([1.37e-4, 2.11e-4, 0])
    result = np.zeros(len(points), dtype=bool)
    low, high = corners[:, :, :2].min(axis=1), corners[:, :, :2].max(axis=1)
    cells, index = np.unique(np.floor(points[:, :2] / tile), axis=0, return_inverse=True)
    for number, cell in enumerate(cells):
        chosen = np.flatnonzero(index.ravel() == number)
        near = ((high >= cell * tile) & (low <= (cell + 1) * tile)).all(axis=1)
        a, b, c = (corners[near][:, k] for k in range(3))
        p = points[chosen][:, None, :]
        area = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
        u = ((p[..., 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (p[..., 1] - a[:, 1]) * (c[:, 0] - a[:, 0])) / area
        v = ((b[:, 0] - a[:, 0]) * (p[..., 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (p[..., 0] - a[:, 0])) / area
        height = a[:, 2] + u * (b[:, 2] - a[:, 2]) + v * (c[:, 2] - a[:, 2])
        above = (u >= 0) & (v >= 0) & (u + v <= 1) & (height > p[..., 2])
        result[chosen] = above.sum(axis=1) % 2 == 1
    return result


def deep_points(cloud, corners):
    """Number of points more than DEPTH inside the closed surface."""
    low, high = corners.reshape(-1, 3).min(axis=0), corners.reshape(-1, 3).max(axis=0)
    cloud = cloud[((cloud > low) & (cloud < high)).all(axis=1)]
    for shift in np.concatenate([np.eye(3), -np.eye(3)]) * DEPTH:
        if not len(cloud):
            break
        cloud = cloud[inside(cloud + shift, corners)]
    return len(cloud)


def motor(name):
    """Official housing in the drive frame, its plug side away from the output."""
    # One assembled unit per file: x from -21.1 to 18.9, bottom at z = -42.25.
    triangles = select(load(name), (-21.2, -20.1, -42.3), (19.0, 20.1, -2.2))
    x, y, z = triangles[..., 0] + 1.1, triangles[..., 1], triangles[..., 2] + 42.25
    start = g.corner_plane(name) - g.MOTOR_CORNER
    return np.stack([z + start, -x - g.CENTRE, -y + g.WHEEL_Z], axis=-1)


def stack():
    """Official CoreS3 and Base DIN with the PwrCAN height between them, in the world."""
    triangles = load("cores3")
    core = select(triangles, (221.3, -22.3, -27.1), (275.5, -6.6, 27.1))
    din = select(triangles, (127.4, -35.9, -27.7), (181.5, -18.8, 26.5))

    def turn(part, centre_x, centre_z, top, depth):
        """The camera edge goes to -x and the USB edge up."""
        return np.stack([-(part[..., 2] - centre_z), depth + top - part[..., 1],
                         g.STACK_WIDTH / 2 - (part[..., 0] - centre_x)], axis=-1)
    local = np.concatenate([turn(core, 248.39, 0.0, -6.7, 0.0), turn(din, 154.47, -0.63, -19.85, 28.7)])
    # Same transformation as generate.stack_frame, on arrays.
    angle = np.radians(-g.LEAN)
    y, z = local[..., 1] - g.STACK_DEPTH, local[..., 2]
    return np.stack([local[..., 0] + g.STACK_X, y * np.cos(angle) - z * np.sin(angle) + g.STACK_REAR[0],
                     y * np.sin(angle) + z * np.cos(angle) + g.STACK_REAR[1]], axis=-1)


def main():
    report = {}
    for name, body in (("rollercan-lite", g.polar_head()), ("roller485", g.dec_head())):
        cloud, body = sample(motor(name)), surface(body)
        low, high = cloud.min(axis=0), cloud.max(axis=0)
        plane = g.corner_plane(name)
        report[name] = {
            "points": len(cloud),
            "size_mm": [round(float(v), 1) for v in high - low],
            "inside_block": deep_points(cloud, body),
            "inside_clamp": deep_points(cloud, surface(check.drive_clamp(name))),
            "inside_worm": deep_points(cloud, surface(check.drive_worm(name))),
            # Negative control: the housing pushed 1 mm toward the worm must hit the block.
            "control_shifted_1mm": deep_points(cloud + [1.0, 0, 0], body),
            "corner_faces_mm_from_wall": round(float(np.abs(cloud[:, 0] - plane).min()), 2),
        }
    cloud, base = sample(stack()), surface(g.base())
    report["cores3 and base din"] = {
        "points": len(cloud), "inside_base": deep_points(cloud, base),
        "control_shifted_1mm": deep_points(cloud + [0, 0, -1.0], base)}
    problems = [f"{part}: {key}" for part, item in report.items() for key, value in item.items()
                if key.startswith("inside") and value]
    problems += [f"{part}: control" for part, item in report.items() if not item["control_shifted_1mm"]]
    print(json.dumps(report, indent=2))
    if problems:
        raise SystemExit("Reference checks failed: " + "; ".join(problems))
    (g.DIRECTORY / "reference.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
