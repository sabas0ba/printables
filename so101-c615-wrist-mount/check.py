"""Check the mount and the camera in it against the SO-101 reference data; writes validation.json and usage.png.

Needs network access once: the upstream files listed in reference.toml are
downloaded at the pinned commit into .work/so-arm100/ at the repository root
and verified by SHA-256. CI does not run this script; its outputs are
committed, and generate_all.py does not regenerate them.

Checks:
- the M3 holes and the face of Wrist_Roll_Follower_SO101.step match the
  interface constants of generate.py, and the gripper body mesh stays inside
  BODY_OUTLINE over the band height;
- the mount does not enter the wrist roll part, and the mount and the camera
  stay clear of the gripper motor, of the moving jaw over its full range, and
  of the wrist and the lower arm over the wrist roll and wrist flex ranges;
- the holder leaves the +y band arm room to bend over the pegs;
- the mount, with the camera in place, can slide onto the gripper along +x
  without touching it;
- the camera (the visual hull of its photo outlines, generate.camera) fits the
  holder, slides in from the back without touching it except for the catch,
  which it pushes down, and the catch then sits behind the folded stand;
- the field of view clears the window, and the fingertip and the jaw tips are
  in it and not hidden by the gripper, for the lens position in the photos.
"""

import hashlib
import json
import math
from pathlib import Path
import struct
import sys
import tomllib
import urllib.request
import xml.etree.ElementTree as ET

import cadquery as cq
import numpy as np

import generate as g


DIRECTORY = Path(__file__).resolve().parent
ROOT = DIRECTORY.parent
CACHE = ROOT / ".work" / "so-arm100"
REFERENCE = tomllib.loads((DIRECTORY / "reference.toml").read_text())
MODEL = "Simulation/SO101/so101_new_calib.xml"
STEP = "STEP/SO101/Follower_Specific/Wrist_Roll_Follower_SO101.step"

# Lens: at the centre of the width, LENS_DOWN below the head top (front photo), looking
# along the camera frame's y axis.
DIAGONAL_FOV = (74.0, 78.0)
SLIDE_STEPS = 8
INSIDE_RADIUS = 6.0   # mm; at least half the thickest wall of the mount        # support.logi.com and the EOL page; the narrower one decides
                                   # what is in frame, the wider one the window margin
ASPECT = (16, 9)
SAMPLE = 0.7                       # surface sampling step for clearances, mm
MOVING_CLEARANCE = 1.0             # required gap to parts that move relative to the mount
BEND_CLEARANCE = 1.0               # room beyond the peg height for the +y band arm
SLIDE = 42.0                       # slide-on travel: the band clears the body beyond 40.2 mm
ARM_LIMIT = 10.0                   # clearances to the arm are reported up to this value


def fetch():
    upstream = REFERENCE["upstream"]
    for entry in REFERENCE["files"]:
        path = CACHE / entry["path"]
        if not path.exists():
            url = (f"https://raw.githubusercontent.com/{upstream['repository']}/"
                   f"{upstream['commit']}/{entry['path']}")
            path.parent.mkdir(parents=True, exist_ok=True)
            with urllib.request.urlopen(url, timeout=60) as response:
                data = response.read()
            path.write_bytes(data)
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        if digest != entry["sha256"]:
            raise SystemExit(f"{entry['path']}: SHA-256 {digest} differs from reference.toml")


def read_stl(path):
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + 50 * count:
        raise ValueError(f"{path.name}: expected a binary STL")
    records = np.frombuffer(data, dtype=np.dtype([("normal", "<f4", (3,)),
                                                   ("vertices", "<f4", (3, 3)),
                                                   ("attribute", "<u2")]), offset=84)
    return records["vertices"].astype(np.float64)


def quaternion(q):
    w, x, y, z = np.asarray(q, dtype=np.float64) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    m = np.eye(4)
    m[:2, :2] = [[c, -s], [s, c]]
    return m


def pose(element):
    m = np.eye(4)
    m[:3, :3] = quaternion([float(v) for v in element.get("quat", "1 0 0 0").split()])
    m[:3, 3] = [float(v) * 1000 for v in element.get("pos", "0 0 0").split()]
    return m


class Model:
    """The bodies of the MuJoCo model that matter here, in mm."""

    def __init__(self):
        root = ET.parse(CACHE / MODEL).getroot()
        meshes = {m.get("name") or Path(m.get("file")).stem: m.get("file")
                  for m in root.iter("mesh")}
        self.bodies, self.joints, self.sites = {}, {}, {}
        for body in root.iter("body"):
            geoms = []
            for geom in body.findall("geom"):
                if geom.get("class") == "visual" and geom.get("mesh"):
                    geoms.append((geom.get("mesh"), pose(geom)))
            self.bodies[body.get("name")] = (pose(body), geoms)
            joint = body.find("joint")
            if joint is not None:
                self.joints[joint.get("name")] = [float(v) for v in joint.get("range").split()]
            for site in body.findall("site"):
                self.sites[site.get("name")] = np.array([float(v) * 1000 for v in
                                                         site.get("pos").split()])
        self.meshes = {}
        for name, file in meshes.items():
            path = CACHE / Path(MODEL).parent / "assets" / file
            if path.exists():
                self.meshes[name] = read_stl(path) * 1000
        self.samples = {}

    def triangles(self, body, transform):
        out = []
        for mesh, local in self.bodies[body][1]:
            m = transform @ local
            tri = self.meshes[mesh]
            out.append((mesh, tri @ m[:3, :3].T + m[:3, 3]))
        return out


def gripper_from_wrist(model, roll):
    return np.linalg.inv(model.bodies["gripper"][0] @ rot_z(roll))


def gripper_from_lower_arm(model, roll, flex):
    return gripper_from_wrist(model, roll) @ np.linalg.inv(model.bodies["wrist"][0] @ rot_z(flex))


def jaw_in_gripper(model, angle):
    return model.bodies["moving_jaw_so101_v1"][0] @ rot_z(angle)


def surface_samples(triangles, step=SAMPLE):
    """Points on every triangle at roughly `step` spacing, plus the vertices."""
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    longest = np.max(np.stack([np.linalg.norm(b - a, axis=1), np.linalg.norm(c - b, axis=1),
                               np.linalg.norm(a - c, axis=1)]), axis=0)
    points = [triangles.reshape(-1, 3)]
    for n in range(2, int(np.ceil(longest.max() / step)) + 2):
        mask = (np.ceil(longest / step) + 1 >= n) & (np.ceil(longest / step) + 1 < n + 1)
        if not np.any(mask):
            continue
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1), indexing="ij")
        keep = i + j <= n
        wa, wb = (i[keep] / n)[:, None], (j[keep] / n)[:, None]
        pts = (a[mask][:, None] * (1 - wa - wb)[None] + b[mask][:, None] * wa[None]
               + c[mask][:, None] * wb[None])
        points.append(pts.reshape(-1, 3))
    points = np.concatenate(points)
    # Keep one point per cell of half the step, so slivers do not dominate.
    _, first = np.unique(np.floor(points / (step / 2)).astype(np.int64), axis=0,
                         return_index=True)
    return points[np.sort(first)]


def near_points(a, b, radius):
    """Points of b that lie within `radius` of some point of a."""
    b = b[np.all((b >= a.min(axis=0) - radius) & (b <= a.max(axis=0) + radius), axis=1)]
    keys = {tuple(k) for k in np.unique(np.floor(a / radius).astype(np.int64), axis=0)}
    b_keys = np.floor(b / radius).astype(np.int64)
    offsets = [(i, j, l) for i in (-1, 0, 1) for j in (-1, 0, 1) for l in (-1, 0, 1)]
    mask = np.array([any((k[0] + i, k[1] + j, k[2] + l) in keys for i, j, l in offsets)
                     for k in map(tuple, b_keys)], dtype=bool)
    return b[mask]


def min_distance(a, b, limit=20.0):
    """Smallest distance between two point clouds, capped at `limit`."""
    for _ in range(2):
        lo, hi = a.min(axis=0) - limit, a.max(axis=0) + limit
        b = b[np.all((b >= lo) & (b <= hi), axis=1)]
        if len(b) == 0:
            return limit
        a, b = b, a
    # Bucket b into cubes of side `limit`; compare each point of a with its 27 neighbours.
    cell = limit
    keys = np.floor(b / cell).astype(np.int64)
    order = np.lexsort(keys.T)
    keys, b = keys[order], b[order]
    unique, start, count = np.unique(keys, axis=0, return_index=True, return_counts=True)
    index = {tuple(k): (s, s + c) for k, s, c in zip(unique, start, count)}
    a_keys = np.floor(a / cell).astype(np.int64)
    best = limit
    for key in np.unique(a_keys, axis=0):
        near = [index[k] for k in ((key[0] + i, key[1] + j, key[2] + l)
                                   for i in (-1, 0, 1) for j in (-1, 0, 1) for l in (-1, 0, 1))
                if k in index]
        if not near:
            continue
        group = a[np.all(a_keys == key, axis=1)]
        others = np.concatenate([b[s:e] for s, e in near])
        for start_index in range(0, len(others), 4000):
            chunk = others[start_index:start_index + 4000]
            d2 = ((group[:, None, :] - chunk[None, :, :]) ** 2).sum(axis=2)
            best = min(best, float(np.sqrt(d2.min())))
    return best


def mesh_triangles(shape, tolerance=0.05):
    vertices, triangles = shape.tessellate(tolerance, 0.2)
    v = np.array([[p.x, p.y, p.z] for p in vertices])
    return v[np.array(triangles)]


def check_step():
    """Measure the M3 holes and the outer face of the wrist roll part."""
    shape = cq.importers.importStep(str(CACHE / STEP)).val()
    holes = []
    for face in shape.Faces():
        if face.geomType() == "CYLINDER":
            surface = face._geomAdaptor().Cylinder()
            radius = surface.Radius()
            axis = surface.Axis().Direction()
            loc = surface.Location()
            if abs(radius - 1.6) < 0.05 and abs(abs(axis.Y()) - 1) < 1e-6:
                holes.append((round(loc.X(), 3), round(loc.Z(), 3)))
    holes = sorted(set(holes))
    box = shape.BoundingBox()
    # STEP to gripper frame: x -> x, y -> -y - 0.218, z -> -z + 0.950 (geom pose in the model).
    measured = [(x, round(-z + 0.950, 3)) for x, z in holes]
    face_y = round(-box.ymin - 0.218, 3)
    ok = (len(measured) == 2
          and all(abs(m[0] - h[0]) < 0.05 and abs(m[1] - h[1]) < 0.05
                  for m, h in zip(sorted(measured), sorted(g.HOLES)))
          and abs(face_y - g.FACE_Y) < 0.05)
    return {"holes_gripper_frame": measured, "outer_face_y": face_y, "matches_generate": ok}


def segment_hits(origin, target, triangles, stop_short=2.0):
    """Triangles crossed by the segment from origin to `stop_short` mm before target."""
    d = target - origin
    end = 1 - stop_short / np.linalg.norm(d)
    e1 = triangles[:, 1] - triangles[:, 0]
    e2 = triangles[:, 2] - triangles[:, 0]
    p = np.cross(d, e2)
    det = (e1 * p).sum(axis=1)
    ok = np.abs(det) > 1e-12
    inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
    s = origin - triangles[:, 0]
    a = (s * p).sum(axis=1) * inv
    q = np.cross(s, e1)
    b = (q * d).sum(axis=1) * inv
    t = (q * e2).sum(axis=1) * inv
    hit = ok & (a >= 0) & (b >= 0) & (a + b <= 1) & (t > 1e-6) & (t < end)
    return int(hit.sum())


def placed_samples(model, body, transform, step):
    out = []
    for mesh, local in model.bodies[body][1]:
        key = (mesh, step)
        if key not in model.samples:
            model.samples[key] = surface_samples(model.meshes[mesh], step)
        m = transform @ local
        out.append((f"{body}/{mesh}", model.samples[key] @ m[:3, :3].T + m[:3, 3]))
    return out


def inside_outline(points, outline):
    """Points (x, y) inside or on the convex polygon `outline` (counter-clockwise)."""
    poly = np.asarray(outline)
    edges = np.roll(poly, -1, axis=0) - poly
    rel = points[:, None, :2] - poly[None]
    cross = edges[None, :, 0] * rel[..., 1] - edges[None, :, 1] * rel[..., 0]
    return np.all(cross >= -0.05, axis=1)


def holder_axes():
    lens = np.array(g.holder_frame_point(0, 0, 0))
    forward = np.array(g.holder_frame_point(0, 1, 0)) - lens
    up = np.array(g.holder_frame_point(0, 0, 1)) - lens
    right = np.array(g.holder_frame_point(1, 0, 0)) - lens
    return lens, forward, up, right


def to_gripper_points(points):
    """Camera frame points (n, 3) to the gripper frame, as generate.holder_frame_point."""
    s, c = math.sin(math.radians(g.TILT)), math.cos(math.radians(g.TILT))
    lx, ly, lz = g.lens_position()
    x, y, z = points.T
    return np.stack([lx - x, ly - y * s - z * c, lz - y * c + z * s], axis=1)


def fov_rays(fov, aspect, count=48):
    """Unit directions (camera frame) on the edge of a rectangular field of view."""
    half = math.tan(math.radians(fov / 2))
    w = half * aspect[0] / math.hypot(*aspect)
    h = half * aspect[1] / math.hypot(*aspect)
    out = []
    for t in np.linspace(0, 4, count, endpoint=False):
        side, f = int(t), t - int(t)
        u, v = [(-w + 2 * w * f, h), (w, h - 2 * h * f), (w - 2 * w * f, -h),
                (-w, -h + 2 * h * f)][side]
        d = np.array([u, 1.0, v])
        out.append(d / np.linalg.norm(d))
    return np.array(out)


def main():
    fetch()
    model = Model()
    result = {"upstream": REFERENCE["upstream"], "step": check_step()}

    mount = g.finish(g.build().val())
    bare = g.finish(g.build(ribs=False).val())   # without the crush ribs, which press in by design
    holder = g.to_gripper(g.holder()).val()
    strut = g.strut().cut(g.body_clearance()).val()
    band = g.band().val()
    camera_local = mesh_triangles(g.camera().val())
    camera_tris = to_gripper_points(camera_local.reshape(-1, 3)).reshape(-1, 3, 3)
    tris = {"mount": mesh_triangles(mount), "band": mesh_triangles(band), "camera": camera_tris}
    fine = {name: surface_samples(t) for name, t in tris.items()}
    coarse = np.concatenate([surface_samples(tris["mount"], 1.0),
                             surface_samples(tris["camera"], 1.0)])
    print(f"samples: {sum(len(v) for v in fine.values())} fine, {len(coarse)} coarse", flush=True)

    gripper_parts = dict(model.triangles("gripper", np.eye(4)))
    wrist_roll = gripper_parts["wrist_roll_follower_so101_v1"]
    body_points = surface_samples(wrist_roll, 0.5)
    motor_points = surface_samples(gripper_parts["sts3215_03a_v1"], 0.5)
    # Body points the band wraps: within its height and short of its arm ends.
    arm_end = np.where(body_points[:, 1] >= 0, g.BAND_END[1], g.BAND_END[-1])
    in_band = body_points[(body_points[:, 2] >= g.BAND_Z[0] - 0.5)
                          & (body_points[:, 2] <= g.BAND_Z[1] + 0.5)
                          & (body_points[:, 0] <= arm_end + 0.5)]
    result["body_points_outside_outline"] = int((~inside_outline(in_band, g.BODY_OUTLINE)).sum())
    print("wrist roll part", flush=True)
    result["wrist_roll_part_points_inside"] = {
        "mount_without_crush_ribs": penetration(bare, body_points)}
    result["crush_rib_interference_mm"] = g.RIB_INTERFERENCE
    result["gripper_motor_min_gap"] = {
        k: round(min_distance(fine[k], motor_points), 2) for k in ("mount", "camera")}
    arm_part = band.intersect(g.box(g.STRUT_X, 10, 0, 40, -40, 0).val())
    holder_points = surface_samples(mesh_triangles(holder), 0.7)
    result["holder_to_plus_y_band_arm"] = round(min_distance(
        holder_points, surface_samples(mesh_triangles(arm_part), 0.5)), 2)
    result["plus_y_arm_strain_sliding_on"] = round(
        3 * g.PEG_HEIGHT * g.BAND_WALL / (2 * (g.HOLES[0][0] - g.STRUT_X) ** 2), 4)
    result["tab_strain_while_the_stand_passes"] = round(
        3 * g.CATCH_HEIGHT * g.WALL / (2 * g.TAB_LENGTH ** 2), 4)

    print("moving jaw", flush=True)
    jaw_range = model.joints["gripper"]
    jaw_gap = {"mount": 20.0, "camera": 20.0}
    for angle in np.linspace(*jaw_range, 23):
        for _, points in placed_samples(model, "moving_jaw_so101_v1",
                                        jaw_in_gripper(model, angle), 0.5):
            for k in jaw_gap:
                jaw_gap[k] = min(jaw_gap[k], min_distance(fine[k], points))
    result["moving_jaw_min_gap"] = {k: round(v, 2) for k, v in jaw_gap.items()}

    roll_range = model.joints["wrist_roll"]
    flex_range = model.joints["wrist_flex"]
    rolls = np.linspace(*roll_range, 25)
    flexes = np.linspace(*flex_range, 19)
    reach = max(np.linalg.norm(coarse, axis=1)) + ARM_LIMIT
    arm_gaps = {}
    for roll in rolls:
        print(f"wrist roll {math.degrees(roll):.0f} deg", flush=True)
        sets = [placed_samples(model, "wrist", gripper_from_wrist(model, roll), 1.0)]
        sets += [placed_samples(model, "lower_arm", gripper_from_lower_arm(model, roll, flex), 1.0)
                 for flex in flexes]
        for parts in sets:
            for key, points in parts:
                points = points[np.linalg.norm(points, axis=1) < reach]
                arm_gaps[key] = min(arm_gaps.get(key, ARM_LIMIT),
                                    min_distance(coarse, points, ARM_LIMIT))
    result["min_gap_to_arm"] = {"joint_range_deg": {
        "wrist_roll": [round(math.degrees(v), 1) for v in roll_range],
        "wrist_flex": [round(math.degrees(v), 1) for v in flex_range]},
        **{k: round(v, 2) for k, v in sorted(arm_gaps.items())}}

    print("sliding on", flush=True)
    # The band (without its pegs and crush ribs) and the strut slide along the body at
    # the band fit; the holder and the camera must stay clear by MOVING_CLEARANCE.
    carried = np.concatenate([surface_samples(mesh_triangles(holder), 2.0),
                              surface_samples(tris["camera"], 2.0)])
    fitted = np.concatenate([surface_samples(mesh_triangles(g.band(False, False).val()), 0.5),
                             surface_samples(mesh_triangles(strut), 0.5)])
    moving = np.concatenate([carried, fitted])
    fixed = np.concatenate([body_points, motor_points])
    jaws = [np.concatenate([p for _, p in placed_samples(model, "moving_jaw_so101_v1",
                                                          jaw_in_gripper(model, a), 1.0)])
            for a in (0.0, jaw_range[1])]
    fitted_solid = g.band(False, False).union(g.strut().cut(g.body_clearance())).val()
    slide_gap = ARM_LIMIT
    jaw_gap = ARM_LIMIT
    fitted_inside = 0
    for travel in np.arange(0.0, SLIDE + 0.1, 1.0):
        shifted = carried - [travel, 0.0, 0.0]
        slide_gap = min(slide_gap, min_distance(shifted, fixed, ARM_LIMIT),
                        *(min_distance(shifted, j, ARM_LIMIT) for j in jaws))
        shifted = fitted - [travel, 0.0, 0.0]
        jaw_gap = min(jaw_gap, *(min_distance(shifted, j, ARM_LIMIT) for j in jaws))
        # Gripper points inside the fitted parts, tested in the parts' frame.
        near = near_points(shifted, fixed, 2.0) + [travel, 0.0, 0.0]
        fitted_inside += penetration(fitted_solid, near, depth=0.05)
    wrist_best = None
    for roll in rolls:
        wrist = np.concatenate([p for _, p in placed_samples(
            model, "wrist", gripper_from_wrist(model, roll), 1.0)])
        gap = min(min_distance(moving - [t, 0.0, 0.0], wrist, ARM_LIMIT)
                  for t in np.arange(0.0, SLIDE + 0.1, 2.0))
        if wrist_best is None or gap > wrist_best[1]:
            wrist_best = (math.degrees(roll), gap)
    result["slide_on"] = {
        "travel_mm": SLIDE,
        "holder_and_camera_min_gap_to_gripper": round(slide_gap, 2),
        "band_and_strut_points_inside_gripper": fitted_inside,
        "band_and_strut_min_gap_to_moving_jaw": round(jaw_gap, 2),
        "note": "band without pegs and crush ribs, which bend the +y arm out while sliding on",
        "best_wrist_roll_deg": round(wrist_best[0], 1),
        "min_gap_to_wrist_at_that_roll": round(wrist_best[1], 2)}

    print("camera", flush=True)
    # Only points near a surface of the mount can lie inside it: no wall is thicker than
    # 2 * INSIDE_RADIUS, so the solid classifier only runs on those.
    camera_points = surface_samples(tris["camera"], 0.5)
    inside_now = penetration(mount, near_points(fine["mount"], camera_points, INSIDE_RADIUS),
                             depth=0.05)
    # Sliding in along the camera's -y axis, in the camera frame against the holder alone.
    # The cavity has one section from the window back to the open end (generate.holder_cuts),
    # so the camera is tested at SLIDE_STEPS positions out to the open end.
    local_points = surface_samples(camera_local, 1.0)
    holder_local = {True: g.holder().val(), False: g.holder(catch=False).val()}
    holder_samples = {k: surface_samples(mesh_triangles(v), 0.5) for k, v in holder_local.items()}
    travels = np.linspace(0.0, g.CHANNEL_END + 1.0, SLIDE_STEPS)
    blocked = [penetration(holder_local[False],
                           near_points(holder_samples[False], local_points - [0.0, t, 0.0],
                                       INSIDE_RADIUS), depth=0.05) for t in travels]
    # 2 mm back from home, the stand back is over the catch: the catch must be in its way.
    engaged = penetration(holder_local[True],
                          near_points(holder_samples[True], local_points - [0.0, 2.0, 0.0],
                                      INSIDE_RADIUS), depth=0.05) > 0
    stand_low = g.LENS_DOWN - g.FRONT[-1][0]
    result["camera_in_holder"] = {
        "camera_model": "visual hull of the front and side photo silhouettes "
                        "(generate.camera); the folded stand is estimated",
        "points_inside_mount": inside_now,
        "min_gap_to_mount": round(min_distance(camera_points, fine["mount"], 5.0), 2),
        "fit_clearance_mm": g.FIT,
        "slides_in_from_back_mm": round(g.CHANNEL_END, 1),
        "slide_positions_tested_mm": [round(float(t), 1) for t in travels],
        "points_inside_mount_while_sliding_in_without_catch": int(max(blocked)),
        "catch_in_the_way_of_the_stand_2mm_back": engaged,
        "catch_height_mm": g.CATCH_HEIGHT,
        "catch_top_below_head_mm": round(g.LENS_DOWN - g.HEAD_BOTTOM
                                         - (g.FLOOR + g.CATCH_HEIGHT), 2),
        "catch_gap_behind_stand_mm": g.CATCH_GAP,
        "floor_gap_under_stand_mm": round(stand_low - g.FLOOR, 2)}

    print("view", flush=True)
    lens, forward, up, right = holder_axes()
    half_diagonal = math.tan(math.radians(min(DIAGONAL_FOV) / 2))
    half_h = math.degrees(math.atan(half_diagonal * ASPECT[0] / math.hypot(*ASPECT)))
    half_v = math.degrees(math.atan(half_diagonal * ASPECT[1] / math.hypot(*ASPECT)))

    def image_angles(point):
        d = point - lens
        return (math.degrees(math.atan2(d @ right, d @ forward)),
                math.degrees(math.atan2(d @ up, d @ forward)))

    def camera_side_tip(tri):
        flat = tri.reshape(-1, 3)
        low = flat[flat[:, 2] < flat[:, 2].min() + 3.0]
        return low[np.argmax(low[:, 1])]

    closed = model.triangles("moving_jaw_so101_v1", jaw_in_gripper(model, 0.0))[0][1]
    flat_closed = closed.reshape(-1, 3)
    tip_index = int(np.argmin(np.where(flat_closed[:, 2] < flat_closed[:, 2].min() + 3.0,
                                       -flat_closed[:, 1], np.inf)))
    tip = model.sites["gripperframe"]
    targets = {"fingertip": tip, "fixed_jaw_tip": camera_side_tip(wrist_roll),
               "moving_jaw_tip": flat_closed[tip_index]}
    occluders = np.concatenate([wrist_roll, gripper_parts["sts3215_03a_v1"], tris["mount"]])
    # Rays from the rim of the lens opening along the edge of the wider field of view,
    # 30 mm out: none may meet the mount.
    rim = [np.zeros(3)] + [g.LENS_APERTURE / 2 * np.array([math.cos(a), 0.0, math.sin(a)])
                           for a in np.linspace(0, 2 * math.pi, 12, endpoint=False)]
    rays = fov_rays(max(DIAGONAL_FOV), ASPECT)
    ray_hits = 0
    for start in rim:
        origin = to_gripper_points(start[None])[0]
        for d in rays:
            end = to_gripper_points((start + 30.0 * d)[None])[0]
            ray_hits += segment_hits(origin, end, tris["mount"], stop_short=0.0)
    view = {"lens": "centre of the width, 17.5 mm below the head top on the front face "
                    "(front photo), axis along the camera frame y axis",
            "lens_position": [round(float(c), 1) for c in lens],
            "fov_deg": {"diagonal": min(DIAGONAL_FOV), "horizontal": round(2 * half_h, 1),
                        "vertical": round(2 * half_v, 1)},
            "window": "head outline inset by %.1f mm" % g.LIP,
            "fov_edge_rays_meeting_the_mount": ray_hits,
            "fov_edge_rays_deg": max(DIAGONAL_FOV),
            "fingertip_distance": round(float(np.linalg.norm(tip - lens)), 1)}
    for name, point in targets.items():
        horizontal, vertical = image_angles(point)
        view[name] = {"image_deg": [round(horizontal, 1), round(vertical, 1)],
                      "in_frame": abs(horizontal) <= half_h and abs(vertical) <= half_v,
                      "visible": segment_hits(lens, point, occluders) == 0}
    in_frame = 0.0
    for angle in np.linspace(0.0, jaw_range[1], 41):
        jaw = model.triangles("moving_jaw_so101_v1", jaw_in_gripper(model, angle))[0][1]
        horizontal, vertical = image_angles(jaw.reshape(-1, 3)[tip_index])
        if abs(horizontal) <= half_h and abs(vertical) <= half_v:
            in_frame = angle
        else:
            break
    view["moving_jaw_tip_in_frame_up_to_deg"] = round(math.degrees(in_frame), 1)
    result["view"] = view
    result["targets"] = {k: [round(float(c), 1) for c in v] for k, v in targets.items()}

    failures = []
    if not result["step"]["matches_generate"]:
        failures.append("STEP interface differs from generate.py")
    if result["body_points_outside_outline"]:
        failures.append("gripper body leaves BODY_OUTLINE over the band height")
    for k, v in result["wrist_roll_part_points_inside"].items():
        if v:
            failures.append(f"{k} enters the wrist roll part")
    for k, v in result["moving_jaw_min_gap"].items():
        if v < MOVING_CLEARANCE:
            failures.append(f"{k} too close to the moving jaw")
    for k, v in result["min_gap_to_arm"].items():
        if k != "joint_range_deg" and v < MOVING_CLEARANCE:
            failures.append(f"too close to {k}")
    if result["holder_to_plus_y_band_arm"] < g.PEG_HEIGHT + BEND_CLEARANCE:
        failures.append("holder leaves the +y band arm no room to bend")
    if result["slide_on"]["holder_and_camera_min_gap_to_gripper"] < MOVING_CLEARANCE:
        failures.append("the holder or the camera hits the gripper while sliding on")
    if result["slide_on"]["band_and_strut_points_inside_gripper"]:
        failures.append("the band or the strut hits the gripper while sliding on")
    if result["slide_on"]["band_and_strut_min_gap_to_moving_jaw"] < MOVING_CLEARANCE:
        failures.append("the band or the strut hits the moving jaw while sliding on")
    if result["slide_on"]["min_gap_to_wrist_at_that_roll"] < MOVING_CLEARANCE:
        failures.append("the wrist blocks sliding the mount on at every roll")
    for name in targets:
        if not (view[name]["in_frame"] and view[name]["visible"]):
            failures.append(f"{name} not seen by the camera")
    fit = result["camera_in_holder"]
    if fit["points_inside_mount"]:
        failures.append("the camera enters the mount")
    if fit["points_inside_mount_while_sliding_in_without_catch"]:
        failures.append("the camera hits the holder while sliding in")
    if not fit["catch_in_the_way_of_the_stand_2mm_back"]:
        failures.append("the catch does not reach the stand")
    if fit["catch_top_below_head_mm"] < 0.5:
        failures.append("the catch touches the head while it slides in")
    if view["fov_edge_rays_meeting_the_mount"]:
        failures.append("the mount cuts into the field of view")
    result["failures"] = failures
    render_usage(model, mount, tris["camera"])
    (DIRECTORY / "validation.json").write_text(json.dumps(result, indent=2, ensure_ascii=False)
                                               + "\n")
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 1 if failures else 0


def render_usage(model, mount, camera_tris):
    """Mount on the gripper at wrist roll 0, jaw slightly open, camera model inside."""
    import render as r
    from PIL import Image

    def part(tri, color):
        e1, e2 = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
        n = np.cross(e1, e2)
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        return r.with_color(tri, n, color)

    arm = (70, 74, 80)
    scene = [part(tri, (232, 232, 226)) for _, tri in model.triangles("gripper", np.eye(4))
             if _ == "wrist_roll_follower_so101_v1"]
    scene += [part(tri, arm) for name, tri in model.triangles("gripper", np.eye(4))
              if name != "wrist_roll_follower_so101_v1"]
    scene += [part(tri, (232, 232, 226)) for _, tri in
              model.triangles("moving_jaw_so101_v1", jaw_in_gripper(model, 0.3))]
    scene += [part(tri, (190, 190, 184)) for _, tri in
              model.triangles("wrist", gripper_from_wrist(model, 0.0))]
    scene.append(part(mesh_triangles(mount), (226, 112, 48)))
    scene.append(part(camera_tris, (40, 42, 46)))
    image = Image.new("RGB", (1600, 1000), "#e9eef0")
    r.draw_scene(image, scene, (24, 24, 900, 952), *r.camera((0.75, 0.80, 0.35)),
                 "ON THE GRIPPER  ·  CAMERA FROM ITS PHOTO OUTLINES")
    r.draw_scene(image, scene, (948, 24, 628, 952), (0, 1, 0), (0, 0, 1), (1, 0, 0),
                 "SIDE  ·  FINGERS DOWN")
    image.save(DIRECTORY / "usage.png", optimize=True)


def penetration(shape, points, depth=0.1):
    """Points of another part that lie inside the shape by more than `depth`."""
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.TopAbs import TopAbs_IN
    from OCP.gp import gp_Pnt
    box = shape.BoundingBox()
    lo = np.array([box.xmin, box.ymin, box.zmin])
    hi = np.array([box.xmax, box.ymax, box.zmax])
    candidates = points[np.all((points > lo) & (points < hi), axis=1)]
    classifier = BRepClass3d_SolidClassifier(shape.wrapped)
    count = 0
    for p in candidates:
        classifier.Perform(gp_Pnt(*p), 1e-3)
        if classifier.State() == TopAbs_IN:
            if shape.distance(cq.Vertex.makeVertex(*p)) > depth:
                count += 1
    return count


if __name__ == "__main__":
    sys.exit(main())
