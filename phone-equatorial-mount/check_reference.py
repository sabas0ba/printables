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
    return np.stack([z + start, -x - g.CENTRE, -y + g.DRIVES[name].WHEEL_Z], axis=-1)


def stack(travel=(0.0, 0.0)):
    """Official CoreS3 and Base DIN with the PwrCAN height between them, in the world.

    In the file x runs to the right of the screen, y out of the screen and z to the lower edge.
    """
    triangles = load("cores3")
    core = select(triangles, (221.3, -22.3, -27.1), (275.5, -6.6, 27.1))
    din = select(triangles, (127.4, -35.9, -27.7), (181.5, -18.8, 26.5))

    def turn(part, centre_x, low_z, front, depth):
        return np.stack([part[..., 0] - centre_x + g.STACK_X, g.SCREEN_Y + depth + front - part[..., 1],
                         g.STACK_Z + low_z - part[..., 2]], axis=-1)
    return np.concatenate([turn(core, 248.39, 27.0, -6.7, 0.0), turn(din, 154.47, 26.37, -19.85, 28.7)])


def openings():
    """Share of the case's outer skin inside each opening of ports.py that the official shape covers.

    The window is the inner part of the opening; 0 means open or recessed. As a control, the same
    window is moved by one and a half openings along the side.
    """
    local = sample(stack(), 0.6) - np.array([g.STACK_X - 27.0, g.SCREEN_Y, g.STACK_Z])
    result = {}
    for port in g.ports.PORTS:
        if "B" not in port.source or port.use == "control":
            continue
        axis, face = {"left": (0, 0.0), "bottom": (2, 0.0), "top": (2, 54.0)}[port.side]
        along = 2 if port.side == "left" else 0
        skin = local[np.abs(local[:, axis] - face) < 0.25]
        shares = []
        for shift in (0.0, 1.5 * port.opening[0], -1.5 * port.opening[0]):
            window = ((np.abs(skin[:, along] - port.along - shift) < 0.35 * port.opening[0])
                      & (np.abs(skin[:, 1] - port.depth) < 0.35 * port.opening[1]))
            shares.append(int(window.sum()))
        result[port.name] = {"points_in_opening": shares[0], "points_beside": max(shares[1:])}
    return result


def main():
    report = {}
    for name in ("rollercan-lite", "roller485"):
        cloud, body = sample(motor(name)), surface(g.carrier(name))
        low, high = cloud.min(axis=0), cloud.max(axis=0)
        parts = check.drive_parts(name)
        report[name] = {
            "points": len(cloud),
            "size_mm": [round(float(v), 1) for v in high - low],
            "inside_carrier": deep_points(cloud, body),
            "inside_clamp": deep_points(cloud, surface(parts["clamp"])),
            "inside_coupler": deep_points(cloud, surface(parts["coupler"])),
            # Negative control: the housing pushed 1 mm toward the worm must hit the carrier.
            "control_shifted_1mm": deep_points(cloud + [1.0, 0, 0], body),
            "corner_faces_mm_from_wall": round(float(np.abs(cloud[:, 0] - g.corner_plane(name)).min()), 2),
        }
    cloud, rail = sample(stack()), surface(g.core_rail())
    report["cores3 and base din"] = {
        "points": len(cloud), "inside_rail": deep_points(cloud, rail),
        "control_shifted_1mm": deep_points(cloud + [0, 1.0, 0], rail)}
    ports = openings()
    problems = [f"{part}: {key}" for part, item in report.items() for key, value in item.items()
                if key.startswith("inside") and value]
    problems += [f"{part}: control" for part, item in report.items() if not item["control_shifted_1mm"]]
    problems += [f"opening of {name}: {item}" for name, item in ports.items() if item["points_in_opening"] or not item["points_beside"]]
    report["openings"] = ports
    print(json.dumps(report, indent=2))
    if problems:
        raise SystemExit("Reference checks failed: " + "; ".join(problems))
    (g.DIRECTORY / "reference.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
