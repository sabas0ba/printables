"""Check the mount against the SO-101 reference data; writes validation.json and usage.png.

Needs network access once: the upstream files listed in reference.toml are
downloaded at the pinned commit into .work/so-arm100/ at the repository root
and verified by SHA-256. CI does not run this script; its outputs are
committed, and generate_all.py does not regenerate them.

Checks:
- the M3 holes and the face of Wrist_Roll_Follower_SO101.step match the
  interface constants of generate.py;
- the mount does not enter the wrist roll part and stays clear of the
  moving jaw over its full range;
- the mount, and a box standing in for the camera on its clip, stay clear of
  the wrist and the lower arm over the wrist roll and wrist flex ranges;
- the fingertip and the jaw tips are in the camera's field of view and the
  line of sight is not blocked by the gripper.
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

# Camera stand-in: Logitech C615 with its clip folded, published outer size.
CAMERA_SIZE = (68.5, 40.4, 34.4)   # along x, down the pad slope, along the pad normal
CAMERA_HEIGHTS = (17.2, 45.0)      # optical axis above the pad: clip folded, clip opened (estimate)
DIAGONAL_FOV = 74.0                # support.logi.com; the EOL page gives 78
ASPECT = (16, 9)
SAMPLE = 0.7                       # surface sampling step for clearances, mm
MOVING_CLEARANCE = 1.0             # required gap to parts that move relative to the mount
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


def camera_box(height):
    """Corners of the camera stand-in, bottom on the pad when the clip is folded."""
    n = np.array([0.0, g.N_Y, g.N_Z])
    v = np.array([0.0, g.V_Y, g.V_Z])
    u = np.array([1.0, 0.0, 0.0])
    top = np.array([g.BOLT_X, *g.pad_point(0.0, 0.0)])
    center = top + n * height
    w, d, h = (s / 2 for s in CAMERA_SIZE)
    corners = [center + su * w * u + sv * d * v + sn * h * n
               for su in (-1, 1) for sv in (-1, 1) for sn in (-1, 1)]
    faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    tris = []
    for f in faces:
        tris += [[corners[f[0]], corners[f[1]], corners[f[2]]],
                 [corners[f[0]], corners[f[2]], corners[f[3]]]]
    return np.array(tris), center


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


def angle_between(a, b):
    return math.degrees(math.acos(np.clip(np.dot(a, b) / np.linalg.norm(a) / np.linalg.norm(b),
                                          -1, 1)))


def placed_samples(model, body, transform, step):
    out = []
    for mesh, local in model.bodies[body][1]:
        key = (mesh, step)
        if key not in model.samples:
            model.samples[key] = surface_samples(model.meshes[mesh], step)
        m = transform @ local
        out.append((f"{body}/{mesh}", model.samples[key] @ m[:3, :3].T + m[:3, 3]))
    return out


def main():
    fetch()
    model = Model()
    model.samples = {}
    result = {"upstream": REFERENCE["upstream"], "step": check_step()}

    mount = g.finish(g.build().val())
    mount_tris = mesh_triangles(mount)
    mount_points = surface_samples(mount_tris)
    mount_coarse = surface_samples(mount_tris, 1.0)
    print(f"mount samples: {len(mount_points)} fine, {len(mount_coarse)} coarse", flush=True)
    roll_range = model.joints["wrist_roll"]
    flex_range = model.joints["wrist_flex"]
    jaw_range = model.joints["gripper"]
    rolls = np.linspace(*roll_range, 25)
    flexes = np.linspace(*flex_range, 19)

    gripper_parts = dict(model.triangles("gripper", np.eye(4)))
    wrist_roll = gripper_parts["wrist_roll_follower_so101_v1"]
    print("wrist roll part", flush=True)
    result["wrist_roll_part_points_inside_mount"] = penetration(
        mount, surface_samples(wrist_roll, 0.5))
    result["gripper_motor_min_gap"] = round(min_distance(
        mount_points, surface_samples(gripper_parts["sts3215_03a_v1"], 0.5)), 2)

    print("moving jaw", flush=True)
    jaw_gap = 20.0
    for angle in np.linspace(*jaw_range, 23):
        for _, points in placed_samples(model, "moving_jaw_so101_v1",
                                        jaw_in_gripper(model, angle), 0.5):
            jaw_gap = min(jaw_gap, min_distance(mount_points, points))
    result["moving_jaw_min_gap"] = round(jaw_gap, 2)

    cameras = {h: camera_box(h) for h in CAMERA_HEIGHTS}
    camera_points = {h: surface_samples(tri, 2.0) for h, (tri, _) in cameras.items()}
    reach = max(np.linalg.norm(np.concatenate([mount_points, *camera_points.values()]),
                               axis=1)) + ARM_LIMIT
    mount_gaps = {}
    wrist_hits = {h: set() for h in CAMERA_HEIGHTS}
    arm_hits = {h: set() for h in CAMERA_HEIGHTS}
    for i, roll in enumerate(rolls):
        print(f"wrist roll {math.degrees(roll):.0f} deg", flush=True)
        sets = [(None, placed_samples(model, "wrist", gripper_from_wrist(model, roll), 1.0))]
        sets += [(j, placed_samples(model, "lower_arm", gripper_from_lower_arm(model, roll, flex),
                                    1.0)) for j, flex in enumerate(flexes)]
        for j, parts in sets:
            for key, points in parts:
                points = points[np.linalg.norm(points, axis=1) < reach]
                mount_gaps[key] = min(mount_gaps.get(key, ARM_LIMIT),
                                      min_distance(mount_coarse, points, ARM_LIMIT))
                for h in CAMERA_HEIGHTS:
                    if min_distance(camera_points[h], points, 2.0) < 1.0:
                        (wrist_hits[h].add(i) if j is None else arm_hits[h].add((i, j)))
    result["mount_min_gap_to_arm"] = {k: round(v, 2) for k, v in sorted(mount_gaps.items())}

    camera_results = {}
    for h in CAMERA_HEIGHTS:
        free = [flexes[j] for j in range(len(flexes))
                if not wrist_hits[h] and all((i, j) not in arm_hits[h] for i in range(len(rolls)))]
        hit_rolls = sorted(math.degrees(rolls[i]) for i in wrist_hits[h])
        camera_results[str(h)] = {
            "wrist_roll_hitting_wrist_deg": [round(r, 1) for r in hit_rolls],
            "wrist_flex_free_at_every_roll_deg": (
                [round(math.degrees(min(free)), 1), round(math.degrees(max(free)), 1)]
                if free else None),
            "wrist_flex_free_at_roll_0_deg": free_at_zero(rolls, flexes, wrist_hits[h],
                                                          arm_hits[h]),
        }
    result["camera_clearance"] = {"joint_range_deg": {
        "wrist_roll": [round(math.degrees(v), 1) for v in roll_range],
        "wrist_flex": [round(math.degrees(v), 1) for v in flex_range]}, **camera_results}

    tip = model.sites["gripperframe"]

    def camera_side_tip(tri):
        flat = tri.reshape(-1, 3)
        low = flat[flat[:, 2] < flat[:, 2].min() + 3.0]
        return low[np.argmax(low[:, 1])]

    closed = model.triangles("moving_jaw_so101_v1", jaw_in_gripper(model, 0.0))[0][1]
    flat_closed = closed.reshape(-1, 3)
    tip_index = int(np.argmin(np.where(flat_closed[:, 2] < flat_closed[:, 2].min() + 3.0,
                                       -flat_closed[:, 1], np.inf)))
    half_diagonal = math.tan(math.radians(DIAGONAL_FOV / 2))
    half_h = math.degrees(math.atan(half_diagonal * ASPECT[0] / math.hypot(*ASPECT)))
    half_v = math.degrees(math.atan(half_diagonal * ASPECT[1] / math.hypot(*ASPECT)))
    view = {"fov_deg": {"horizontal": round(2 * half_h, 1), "vertical": round(2 * half_v, 1)},
            "aim": "camera centre to the gripperframe site, image width along gripper x"}
    occluders = np.concatenate([wrist_roll, gripper_parts["sts3215_03a_v1"], mount_tris])
    targets = {"fingertip": tip, "fixed_jaw_tip": camera_side_tip(wrist_roll),
               "moving_jaw_tip": flat_closed[tip_index]}
    normal = np.array([0.0, g.N_Y, g.N_Z])
    for h, (_, center) in cameras.items():
        aim = tip - center
        forward = aim / np.linalg.norm(aim)
        right = np.array([1.0, 0.0, 0.0]) - forward[0] * forward
        right /= np.linalg.norm(right)
        up = np.cross(right, forward)

        def image_angles(point):
            d = point - center
            return (math.degrees(math.atan2(d @ right, d @ forward)),
                    math.degrees(math.atan2(d @ up, d @ forward)))

        entry = {"camera_center": [round(float(c), 1) for c in center],
                 "fingertip_distance": round(float(np.linalg.norm(aim)), 1),
                 "aim_from_pad_normal_deg": round(angle_between(aim, normal), 1)}
        for name, point in targets.items():
            horizontal, vertical = image_angles(point)
            entry[name] = {"image_deg": [round(horizontal, 1), round(vertical, 1)],
                           "visible": segment_hits(center, point, occluders) == 0}
        in_frame = 0.0
        for angle in np.linspace(0.0, jaw_range[1], 41):
            jaw = model.triangles("moving_jaw_so101_v1", jaw_in_gripper(model, angle))[0][1]
            horizontal, vertical = image_angles(jaw.reshape(-1, 3)[tip_index])
            if abs(horizontal) <= half_h and abs(vertical) <= half_v:
                in_frame = angle
            else:
                break
        entry["moving_jaw_tip_in_frame_up_to_deg"] = round(math.degrees(in_frame), 1)
        view[str(h)] = entry
    result["view"] = view
    result["targets"] = {k: [round(float(c), 1) for c in v] for k, v in targets.items()}
    failures = []
    if not result["step"]["matches_generate"]:
        failures.append("STEP interface differs from generate.py")
    if result["wrist_roll_part_points_inside_mount"]:
        failures.append("mount enters the wrist roll part")
    if result["moving_jaw_min_gap"] < MOVING_CLEARANCE:
        failures.append("mount too close to the moving jaw")
    for key, gap in result["mount_min_gap_to_arm"].items():
        if gap < MOVING_CLEARANCE:
            failures.append(f"mount too close to {key}")
    for h in CAMERA_HEIGHTS:
        if not view[str(h)]["fingertip"]["visible"]:
            failures.append(f"fingertip hidden from the camera at {h} mm")
    result["failures"] = failures
    render_usage(model, mount, cameras[CAMERA_HEIGHTS[0]][0])
    (DIRECTORY / "validation.json").write_text(json.dumps(result, indent=2, ensure_ascii=False)
                                               + "\n")
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 1 if failures else 0


def render_usage(model, mount, camera_tris):
    """Mount on the gripper at wrist roll 0, jaw closed, with the camera stand-in."""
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
                 "ON THE GRIPPER  ·  CAMERA AS A 68.5 x 40.4 x 34.4 BOX")
    r.draw_scene(image, scene, (948, 24, 628, 952), (0, 1, 0), (0, 0, 1), (1, 0, 0),
                 "SIDE  ·  FINGERS DOWN")
    image.save(DIRECTORY / "usage.png", optimize=True)


def free_at_zero(rolls, flexes, wrist_hits, arm_hits):
    i = int(np.argmin(np.abs(rolls)))
    if i in wrist_hits:
        return None
    free = [flexes[j] for j in range(len(flexes)) if (i, j) not in arm_hits]
    return [round(math.degrees(min(free)), 1), round(math.degrees(max(free)), 1)] if free else None


def penetration(shape, points, depth=0.1):
    """Points of another part that lie inside the mount by more than `depth`."""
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
