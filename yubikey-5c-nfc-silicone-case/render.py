"""Render sleeve.stl into views, sections and a preview.

sleeve.stl is stored in print orientation (spine on the bed, +Y up) and is
turned back into the model axes of generate.py here. The key is a stand-in of
the key in its silicone cover at the estimated covered size (dark body, gold
touch disc, silver USB-C plug) and the
split ring is a steel-blue torus through the shared keyring hole; both show the
placement and swing motion, not the exact product shape.
"""

import math
from pathlib import Path
import struct

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from generate import (BUMP_X0, BUMP_X1, CAVITY_HALF_Z, KEY_BACK_X, KEY_HOLE_DIAMETER,
                      KEY_LENGTH, KEY_SHOULDER_X, KEY_THICKNESS, KEY_TIP_X, KEY_WIDTH,
                      OPEN_ANGLE, OUTER_HALF_Z, PLUG_THICKNESS, PLUG_WIDTH, TOUCH_DIAMETER,
                      TOUCH_X, Y_SPINE_OUTER)


DIRECTORY = Path(__file__).resolve().parent
LIGHT = np.array([-0.32, 0.52, 0.79])
LIGHT /= np.linalg.norm(LIGHT)

SLEEVE_COLOR = (210, 224, 229)
KEY_COLOR = (52, 56, 62)
PLUG_COLOR = (160, 170, 180)
TOUCH_COLOR = (216, 166, 42)
RING_COLOR = (70, 112, 186)

SLEEVE_LINE = "#25333c"
FACE_LINE = "#92a5b0"
KEY_LINE = "#525862"
TOUCH_LINE = "#c48a10"
RING_LINE = "#3864b4"

RING_MAJOR_R = 9.0
RING_WIRE_R = 0.85


def read_binary_stl(path):
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError("STL is truncated")
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + 50 * count:
        raise ValueError("Expected an unmodified binary STL")
    records = np.frombuffer(
        data, dtype=np.dtype([("normal", "<f4", (3,)),
                              ("vertices", "<f4", (3, 3)),
                              ("attribute", "<u2")]), offset=84,
    )
    return records["vertices"].astype(np.float64), records["normal"].astype(np.float64)


def font(size):
    return ImageFont.load_default(size=size)


def with_color(vertices, normals, color):
    return (vertices, normals, np.array(color, dtype=np.float64))


def rotated_z(part, angle_deg):
    rad = math.radians(angle_deg)
    c, s = math.cos(rad), math.sin(rad)
    rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return (part[0] @ rot.T, part[1] @ rot.T, part[2])


def box(lo, hi, color):
    """Axis-aligned box as triangles with outward normals."""
    lo, hi = np.asarray(lo, dtype=np.float64), np.asarray(hi, dtype=np.float64)
    triangles, normals = [], []
    for axis in range(3):
        u, v = (axis + 1) % 3, (axis + 2) % 3
        for sign, level in ((-1.0, lo[axis]), (1.0, hi[axis])):
            corners = []
            for a, b in ((0, 0), (1, 0), (1, 1), (0, 1)):
                point = np.empty(3)
                point[axis] = level
                point[u] = (lo[u], hi[u])[a]
                point[v] = (lo[v], hi[v])[b]
                corners.append(point)
            if sign < 0:
                corners = corners[::-1]
            normal = np.zeros(3)
            normal[axis] = sign
            triangles += [[corners[0], corners[1], corners[2]],
                          [corners[0], corners[2], corners[3]]]
            normals += [normal, normal]
    return with_color(np.array(triangles), np.array(normals), color)


def cylinder_z_mesh(cx, cy, radius, z0, z1, color, sides=28):
    """Closed cylinder along Z as triangles."""
    angles = np.linspace(0.0, 2.0 * math.pi, sides, endpoint=False)
    triangles, normals = [], []
    for i in range(sides):
        a0, a1 = angles[i], angles[(i + 1) % sides]
        p0 = np.array([cx + radius * math.cos(a0), cy + radius * math.sin(a0)])
        p1 = np.array([cx + radius * math.cos(a1), cy + radius * math.sin(a1)])
        b0 = np.array([p0[0], p0[1], z0])
        b1 = np.array([p1[0], p1[1], z0])
        t0 = np.array([p0[0], p0[1], z1])
        t1 = np.array([p1[0], p1[1], z1])
        mid = 0.5 * (a0 + a1)
        side_n = np.array([math.cos(mid), math.sin(mid), 0.0])
        triangles += [[b0, b1, t1], [b0, t1, t0]]
        normals += [side_n, side_n]
        triangles.append([np.array([cx, cy, z1]), t0, t1])
        normals.append(np.array([0.0, 0.0, 1.0]))
        triangles.append([np.array([cx, cy, z0]), b1, b0])
        normals.append(np.array([0.0, 0.0, -1.0]))
    return with_color(np.array(triangles), np.array(normals), color)


def holed_plate_mesh(x0, x1, y0, y1, z0, z1, hole_r, color, hole_sides=24):
    """Rectangular body [x0, x1] x [y0, y1] x [z0, z1] with a through-hole at (0, 0)."""
    corners_2d = np.array([[x1, y1], [x0, y1], [x0, y0], [x1, y0]], dtype=np.float64)
    angles = np.linspace(0.0, 2.0 * math.pi, hole_sides, endpoint=False)
    triangles, normals = [], []

    # Outer 4 side walls
    wall_normals = [(0, 1, 0), (-1, 0, 0), (0, -1, 0), (1, 0, 0)]
    for k in range(4):
        c0, c1 = corners_2d[k], corners_2d[(k + 1) % 4]
        b0, b1 = np.array([c0[0], c0[1], z0]), np.array([c1[0], c1[1], z0])
        t0, t1 = np.array([c0[0], c0[1], z1]), np.array([c1[0], c1[1], z1])
        n = np.array(wall_normals[k], dtype=np.float64)
        triangles += [[b0, b1, t1], [b0, t1, t0]]
        normals += [n, n]

    # Inner hole wall + top/bottom faces fanned from hole vertices to nearest corner/edge
    def project_to_rect(dx, dy):
        tx = (x1 / dx if dx > 0 else x0 / dx) if abs(dx) > 1e-9 else 1e9
        ty = (y1 / dy if dy > 0 else y0 / dy) if abs(dy) > 1e-9 else 1e9
        t = min(tx, ty)
        return np.array([dx * t, dy * t], dtype=np.float64)

    # Merge hole directions with the 4 corner angles so the outer boundary is exact
    corner_angles = [math.atan2(c[1], c[0]) % (2.0 * math.pi) for c in corners_2d]
    all_angles = sorted(set(float(a) for a in angles) | set(corner_angles))
    m = len(all_angles)
    for i in range(m):
        a0, a1 = all_angles[i], all_angles[(i + 1) % m]
        in0 = np.array([hole_r * math.cos(a0), hole_r * math.sin(a0)])
        in1 = np.array([hole_r * math.cos(a1), hole_r * math.sin(a1)])
        out0 = project_to_rect(math.cos(a0), math.sin(a0))
        out1 = project_to_rect(math.cos(a1), math.sin(a1))

        # Inner hole cylinder wall (inward normal)
        mid = 0.5 * (a0 + (a1 if a1 > a0 else a1 + 2.0 * math.pi))
        in_n = np.array([-math.cos(mid), -math.sin(mid), 0.0])
        ib0, ib1 = np.array([in0[0], in0[1], z0]), np.array([in1[0], in1[1], z0])
        it0, it1 = np.array([in0[0], in0[1], z1]), np.array([in1[0], in1[1], z1])
        triangles += [[ib0, it0, it1], [ib0, it1, ib1]]
        normals += [in_n, in_n]

        # Top face (+Z)
        ot0, ot1 = np.array([out0[0], out0[1], z1]), np.array([out1[0], out1[1], z1])
        n_top = np.array([0.0, 0.0, 1.0])
        triangles += [[it0, ot0, ot1], [it0, ot1, it1]]
        normals += [n_top, n_top]

        # Bottom face (-Z)
        ob0, ob1 = np.array([out0[0], out0[1], z0]), np.array([out1[0], out1[1], z0])
        n_bot = np.array([0.0, 0.0, -1.0])
        triangles += [[ib0, ib1, ob1], [ib0, ob1, ob0]]
        normals += [n_bot, n_bot]

    return with_color(np.array(triangles), np.array(normals), color)


def key_stand_in(angle_deg=0.0):
    """List of coloured mesh parts representing the YubiKey rotated by angle_deg."""
    hz = KEY_THICKNESS / 2
    body = holed_plate_mesh(KEY_BACK_X, KEY_SHOULDER_X, -KEY_WIDTH / 2, KEY_WIDTH / 2,
                            -hz, hz, KEY_HOLE_DIAMETER / 2, KEY_COLOR)
    plug = box((KEY_SHOULDER_X, -PLUG_WIDTH / 2, -PLUG_THICKNESS / 2),
               (KEY_TIP_X, PLUG_WIDTH / 2, PLUG_THICKNESS / 2), PLUG_COLOR)
    disc = cylinder_z_mesh(TOUCH_X, 0.0, TOUCH_DIAMETER / 2 - 0.5,
                           hz - 0.02, hz + 0.06, TOUCH_COLOR)
    parts = [body, plug, disc]
    if abs(angle_deg) > 1e-6:
        parts = [rotated_z(p, angle_deg) for p in parts]
    return parts


def split_ring_stand_in(angle_deg=180.0, major_steps=32, minor_steps=12):
    """Torus passing vertically through the shared keyring hole, extending along angle_deg."""
    # Place torus in the XZ plane with one inner rim passing near x = -0.8 mm inside the hole,
    # so the ring hangs toward -X (180 deg) before rotating to angle_deg.
    cx = -(RING_MAJOR_R - 0.9)
    u_angles = np.linspace(0.0, 2.0 * math.pi, major_steps, endpoint=False)
    v_angles = np.linspace(0.0, 2.0 * math.pi, minor_steps, endpoint=False)
    triangles, normals = [], []

    def pt_and_n(u, v):
        cu, su = math.cos(u), math.sin(u)
        cv, sv = math.cos(v), math.sin(v)
        r = RING_MAJOR_R + RING_WIRE_R * cv
        p = np.array([cx + r * cu, RING_WIRE_R * sv, r * su], dtype=np.float64)
        n = np.array([cv * cu, sv, cv * su], dtype=np.float64)
        return p, n

    for i in range(major_steps):
        u0, u1 = u_angles[i], u_angles[(i + 1) % major_steps]
        for j in range(minor_steps):
            v0, v1 = v_angles[j], v_angles[(j + 1) % minor_steps]
            p00, n00 = pt_and_n(u0, v0)
            p10, n10 = pt_and_n(u1, v0)
            p11, n11 = pt_and_n(u1, v1)
            p01, n01 = pt_and_n(u0, v1)
            n_a = 0.5 * (n00 + n11)
            n_a /= np.linalg.norm(n_a)
            n_b = 0.5 * (n00 + n01)
            n_b /= np.linalg.norm(n_b)
            triangles += [[p00, p10, p11], [p00, p11, p01]]
            normals += [n_a, n_b]

    ring = with_color(np.array(triangles), np.array(normals), RING_COLOR)
    return rotated_z(ring, angle_deg - 180.0)


def draw_scene(image, parts, region, u, v, depth, label, padding=60):
    """Z-buffered flat shading with a colour per part."""
    x0, y0, width, height = region
    u, v, depth = (np.asarray(axis, dtype=np.float64) for axis in (u, v, depth))
    u, v, depth = u / np.linalg.norm(u), v / np.linalg.norm(v), depth / np.linalg.norm(depth)
    vertices = np.concatenate([part[0] for part in parts])
    normals = np.concatenate([part[1] for part in parts])
    colors = np.concatenate([np.tile(part[2], (len(part[0]), 1)) for part in parts])

    projected = np.stack([vertices @ u, vertices @ v], axis=-1)
    lo, hi = projected.min(axis=(0, 1)), projected.max(axis=(0, 1))
    scale = min((width - 2 * padding) / (hi[0] - lo[0]),
                (height - 2 * padding - 24) / (hi[1] - lo[1]))
    points = (projected - (lo + hi) / 2) * scale
    points[..., 0] += x0 + width / 2
    points[..., 1] = y0 + height / 2 - points[..., 1] + 12
    depths = vertices @ depth

    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((x0, y0, x0 + width, y0 + height), radius=18, fill="#ffffff")
    z_buffer = np.full((image.height, image.width), -np.inf)
    pixels = np.asarray(image).copy()
    for triangle, triangle_depth, normal, color in zip(points, depths, normals, colors):
        min_x = max(x0, int(np.floor(triangle[:, 0].min())))
        max_x = min(x0 + width - 1, int(np.ceil(triangle[:, 0].max())))
        min_y = max(y0, int(np.floor(triangle[:, 1].min())))
        max_y = min(y0 + height - 1, int(np.ceil(triangle[:, 1].max())))
        if min_x > max_x or min_y > max_y:
            continue
        a, b, c = triangle
        denominator = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(denominator) < 1e-8:
            continue
        yy, xx = np.ogrid[min_y:max_y + 1, min_x:max_x + 1]
        x, y = xx + 0.5, yy + 0.5
        wa = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / denominator
        wb = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / denominator
        wc = 1.0 - wa - wb
        z = wa * triangle_depth[0] + wb * triangle_depth[1] + wc * triangle_depth[2]
        current = z_buffer[min_y:max_y + 1, min_x:max_x + 1]
        visible = (wa >= 0) & (wb >= 0) & (wc >= 0) & (z > current)
        if not np.any(visible):
            continue
        brightness = float(np.clip(0.66 + 0.30 * abs(np.dot(normal, LIGHT)), 0.38, 0.97))
        current[visible] = z[visible]
        pixels[min_y:max_y + 1, min_x:max_x + 1][visible] = (color * brightness).astype(np.uint8)
    image.paste(Image.fromarray(pixels))
    ImageDraw.Draw(image).text((x0 + 22, y0 + 16), label, fill="#25333c", font=font(21))


def section_segments(vertices, axis, value):
    """Line segments where the plane axis = value cuts the mesh, as (u, v) pairs."""
    others = [i for i in range(3) if i != axis]
    segments = []
    for triangle in vertices:
        side = triangle[:, axis] - value
        points = []
        for i in range(3):
            a, b = triangle[i], triangle[(i + 1) % 3]
            sa, sb = side[i], side[(i + 1) % 3]
            if (sa < 0) != (sb < 0):
                t = sa / (sa - sb)
                point = a + t * (b - a)
                points.append((point[others[0]], point[others[1]]))
        if len(points) == 2:
            segments.append(points)
    return segments


def draw_section(image, layers, region, label, swap_uv=False, flip_v=False, padding=70):
    """Draw section segments, one colour per layer, scaled to fit the region."""
    x0, y0, width, height = region
    mapped_layers = []
    for segments, color in layers:
        if swap_uv:
            segments = [((a[1], a[0]), (b[1], b[0])) for a, b in segments]
        if segments:
            mapped_layers.append((segments, color))
    flat = np.array([p for segments, _ in mapped_layers for segment in segments for p in segment])
    lo, hi = flat.min(axis=0), flat.max(axis=0)
    scale = min((width - 2 * padding) / (hi[0] - lo[0]),
                (height - 2 * padding - 24) / (hi[1] - lo[1]))
    centre = (lo + hi) / 2
    sign = -1 if flip_v else 1

    def to_pixel(point):
        return (x0 + width / 2 + (point[0] - centre[0]) * scale,
                y0 + height / 2 + 12 - sign * (point[1] - centre[1]) * scale)

    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((x0, y0, x0 + width, y0 + height), radius=18, fill="#ffffff")
    for segments, color in mapped_layers:
        for a, b in segments:
            draw.line([to_pixel(a), to_pixel(b)], fill=color, width=3)
    draw.text((x0 + 22, y0 + 16), label, fill="#25333c", font=font(21))


def camera(viewer):
    """Screen axes (right, up, toward viewer) for a viewer at the given direction."""
    toward = np.asarray(viewer, dtype=np.float64)
    toward /= np.linalg.norm(toward)
    right = np.array([-toward[1], toward[0], 0.0])
    right /= np.linalg.norm(right)
    return right, np.cross(toward, right), toward


def size_of(part):
    flat = part[0].reshape(-1, 3)
    return flat.max(axis=0) - flat.min(axis=0)


def render_sections(sleeve, closed_key, closed_ring):
    """Cross-sections at the touch relief, snap detent, and mid-plane Z = 0."""
    # axis=0 (X = const) produces (Y, Z); swap_uv=True plots Z horizontally and Y vertically
    # so the spine (-Y) sits at the bottom and the open side (+Y) points up.
    key_body, key_plug, key_disc = closed_key
    touch_cut = [
        (section_segments(sleeve[0], 0, TOUCH_X), SLEEVE_LINE),
        (section_segments(key_body[0], 0, TOUCH_X), KEY_LINE),
        (section_segments(key_disc[0], 0, TOUCH_X), TOUCH_LINE),
    ]
    bump_cx = 0.5 * (BUMP_X0 + BUMP_X1)
    detent_cut = [
        (section_segments(sleeve[0], 0, bump_cx), SLEEVE_LINE),
        (section_segments(key_body[0], 0, bump_cx), KEY_LINE),
    ]
    # Mid-plane Z = 0 plus the +Z ear/wall silhouette (Z = mid wall) so the shared hole
    # and the internal spine/shoulder-seat/USB-C hood appear together.
    z_wall = 0.5 * (CAVITY_HALF_Z + OUTER_HALF_Z)
    midplane = [
        (section_segments(sleeve[0], 2, z_wall), FACE_LINE),
        (section_segments(sleeve[0], 2, 0.001), SLEEVE_LINE),
        (section_segments(key_body[0], 2, 0.001), KEY_LINE),
        (section_segments(key_plug[0], 2, 0.001), KEY_LINE),
        (section_segments(closed_ring[0], 2, 0.001), RING_LINE),
    ]

    canvas = Image.new("RGB", (1600, 1300), "#e9eef0")
    draw_section(canvas, touch_cut, (24, 24, 760, 620),
                 "ACROSS AT THE TOUCH AREA  ·  RELIEF CLEARS GOLD DISC", swap_uv=True)
    draw_section(canvas, detent_cut, (808, 24, 768, 620),
                 "ACROSS AT THE SNAP FLAPS  ·  CLOSED GATE ABOVE KEY", swap_uv=True)
    draw_section(canvas, midplane, (24, 668, 1552, 608),
                 "MID-PLANE (Z = 0) AND EAR WALL  ·  SHARED HOLE, SHOULDER SEAT AND HOOD")
    canvas.save(DIRECTORY / "sections.png", optimize=True)


def main():
    vertices, normals = read_binary_stl(DIRECTORY / "sleeve.stl")
    # Print orientation (x_p = x, y_p = -z, z_p = y - Y_SPINE_OUTER) back to model axes.
    turn = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
    model_vertices = vertices @ turn.T + np.array([0.0, Y_SPINE_OUTER, 0.0])
    sleeve = with_color(model_vertices, normals @ turn.T, SLEEVE_COLOR)

    closed_key = key_stand_in(0.0)
    closed_ring = split_ring_stand_in(180.0)
    open_key = key_stand_in(OPEN_ANGLE)
    open_ring = split_ring_stand_in(-125.0)
    sleeve_size = size_of(sleeve)

    views = Image.new("RGB", (1600, 1010), "#e9eef0")
    draw_scene(views, [sleeve], (24, 24, 1000, 470), (1, 0, 0), (0, 1, 0), (0, 0, 1),
               f"SLEEVE  ·  SIDE  ·  {sleeve_size[0]:.1f} x {sleeve_size[1]:.1f} mm")
    draw_scene(views, [sleeve, *closed_key, closed_ring], (24, 518, 1000, 468),
               (1, 0, 0), (0, 1, 0), (0, 0, 1),
               "CLOSED  ·  SHARED HOLE AND THUMB PUSH EDGE")
    draw_scene(views, [sleeve], (1048, 24, 528, 470), (1, 0, 0), (0, 0, 1), (0, 1, 0),
               f"SLEEVE  ·  OPEN SIDE  ·  {sleeve_size[0]:.1f} x {sleeve_size[2]:.1f} mm")
    draw_scene(views, [sleeve, *closed_key, closed_ring], (1048, 518, 528, 468),
               *camera((-0.52, 0.62, 0.59)), "CLOSED  ·  ISOMETRIC")
    views.save(DIRECTORY / "views.png", optimize=True)

    render_sections(sleeve, closed_key, closed_ring)

    preview = Image.new("RGB", (1600, 950), "#e9eef0")
    draw_scene(preview, [sleeve, *open_key, open_ring],
               (25, 25, 1550, 900), *camera((-0.45, 0.65, 0.61)),
               f"YUBIKEY 5C NFC IN SILICONE  ·  KEY OUT {OPEN_ANGLE:.0f} DEG ON SHARED RING",
               padding=85)
    preview.save(DIRECTORY / "preview.png", optimize=True)


if __name__ == "__main__":
    main()
