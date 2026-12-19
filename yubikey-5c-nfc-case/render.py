"""Render sleeve.stl and tray.stl into views, sections and a preview.

sleeve.stl is stored in print orientation and is turned back into the model
axes of generate.py here. The key is a dark stand-in box of the nominal key
size and the cord is a red stand-in of boxes; both show the placement, not
the product shape.
"""

from pathlib import Path
import struct

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from generate import (BUMP_X, CAVITY_LENGTH, CAVITY_WIDTH, CORD, FLOOR, FRONT_WALL,
                      HOLE_X, KEY_LENGTH, KEY_THICKNESS, KEY_WIDTH, MID_Z, OUTER_Z0,
                      OUTER_Z1, POCKET_LENGTH, TAB_RADIUS, TRAY_HEIGHT, TRAY_LENGTH,
                      cord_segments)


DIRECTORY = Path(__file__).resolve().parent
LIGHT = np.array([-0.30, 0.55, 0.78])
LIGHT /= np.linalg.norm(LIGHT)
SLEEVE_COLOR = (213, 227, 231)
TRAY_COLOR = (236, 196, 120)
KEY_COLOR = (52, 56, 62)
CORD_COLOR = (196, 58, 48)
KEY_LINE = "#8a9098"
CORD_LINE = "#c43a30"
SLEEVE_LINE = "#25333c"
TRAY_LINE = "#c07a10"
OPEN_TRAVEL = TRAY_LENGTH + 8.0  # tray fully out, held by the cord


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


def moved(part, offset):
    return (part[0] + np.asarray(offset, dtype=np.float64), part[1], part[2])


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


def key_stand_in():
    x0 = FRONT_WALL + (POCKET_LENGTH - KEY_LENGTH) / 2
    return box((x0, -KEY_WIDTH / 2, FLOOR), (x0 + KEY_LENGTH, KEY_WIDTH / 2,
                                            FLOOR + KEY_THICKNESS), KEY_COLOR)


def cord_stand_in(travel=0.0):
    """Cord boxes from generate.cord_segments, with the tray pulled out by travel.

    The parts that ride on the tray move with it; the run from the tray back to
    the sleeve end wall stretches to cover the gap.
    """
    parts = []
    for name, segment in cord_segments().items():
        bound = segment.val().BoundingBox()
        lo = [bound.xmin, bound.ymin, bound.zmin]
        hi = [bound.xmax, bound.ymax, bound.zmax]
        if name != "through the sleeve":
            lo[0] -= travel
            hi[0] -= travel
        if name == "through the tray":
            hi[0] = TRAY_LENGTH - travel
        parts.append(box(lo, hi, CORD_COLOR))
    if travel > 0:
        r = CORD / 2
        parts.append(box((TRAY_LENGTH - travel, -CORD, MID_Z - r),
                         (CAVITY_LENGTH, CORD, MID_Z + r), CORD_COLOR))
    return parts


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
        brightness = float(np.clip(0.68 + 0.28 * abs(np.dot(normal, LIGHT)), 0.39, 0.96))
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


def clip(segments, lo, hi):
    """Clip the segments to the window lo..hi (Liang-Barsky)."""
    clipped = []
    for a, b in segments:
        a, b = np.asarray(a, dtype=np.float64), np.asarray(b, dtype=np.float64)
        d = b - a
        t0, t1 = 0.0, 1.0
        for axis in range(2):
            for p, q in ((-d[axis], a[axis] - lo[axis]), (d[axis], hi[axis] - a[axis])):
                if abs(p) < 1e-12:
                    if q < 0:
                        t0, t1 = 1.0, 0.0
                    continue
                t = q / p
                if p < 0:
                    t0 = max(t0, t)
                else:
                    t1 = min(t1, t)
        if t0 < t1:
            clipped.append((tuple(a + t0 * d), tuple(a + t1 * d)))
    return clipped


def draw_section(image, layers, region, label, flip_v=False, padding=70):
    """Draw section segments, one colour per layer, scaled to fit the region."""
    x0, y0, width, height = region
    flat = np.array([p for segments, _ in layers for segment in segments for p in segment])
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
    for segments, color in layers:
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


def render_sections(sleeve, tray, key, cord):
    """Across at the detent, plan of one detent, and the cord path lengthwise."""
    across = [(section_segments(sleeve[0], 0, BUMP_X), SLEEVE_LINE),
              (section_segments(tray[0], 0, BUMP_X), TRAY_LINE)]
    level = TRAY_HEIGHT / 2
    window = ((-6.0, CAVITY_WIDTH / 2 - 8.0), (22.0, CAVITY_WIDTH / 2 + 3.0))
    plan = [(clip(section_segments(sleeve[0], 2, level), *window), SLEEVE_LINE),
            (clip(section_segments(tray[0], 2, level), *window), TRAY_LINE)]
    window = ((36.0, OUTER_Z0 - 0.5), (HOLE_X + TAB_RADIUS + 0.5, OUTER_Z1 + 0.5))
    lengthwise = [(clip(section_segments(part[0], 1, 0.0), *window), color)
                  for part, color in [(sleeve, SLEEVE_LINE), (tray, TRAY_LINE),
                                      (key, KEY_LINE)] + [(c, CORD_LINE) for c in cord]]
    canvas = Image.new("RGB", (1600, 1300), "#e9eef0")
    draw_section(canvas, across, (24, 24, 760, 712),
                 "ACROSS AT THE DETENT  ·  CLOSED")
    draw_section(canvas, plan, (808, 24, 768, 712),
                 "PLAN AT MID HEIGHT  ·  ONE DETENT, CLOSED")
    draw_section(canvas, lengthwise, (24, 760, 1552, 516),
                 "CENTRE LINE AT THE CLOSED END  ·  CLOSED, KEY AND CORD AS STAND-INS")
    canvas.save(DIRECTORY / "sections.png", optimize=True)


def main():
    vertices, normals = read_binary_stl(DIRECTORY / "sleeve.stl")
    # Print orientation (open end down) back to model axes: x = z, z = -x.
    turn = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])
    sleeve = with_color(vertices @ turn.T, normals @ turn.T, SLEEVE_COLOR)
    tray_vertices, tray_normals = read_binary_stl(DIRECTORY / "tray.stl")
    tray = with_color(tray_vertices, tray_normals, TRAY_COLOR)
    key = key_stand_in()
    sleeve_size, tray_size = size_of(sleeve), size_of(tray)

    views = Image.new("RGB", (1600, 1010), "#e9eef0")
    draw_scene(views, [tray], (24, 24, 1000, 470), (1, 0, 0), (0, 1, 0), (0, 0, 1),
               f"TRAY  ·  TOP  ·  {tray_size[0]:.1f} x {tray_size[1]:.1f} mm")
    draw_scene(views, [sleeve], (24, 518, 1000, 468), (1, 0, 0), (0, 1, 0), (0, 0, 1),
               f"SLEEVE  ·  TOP  ·  {sleeve_size[0]:.1f} x {sleeve_size[1]:.1f} mm")
    draw_scene(views, [sleeve], (1048, 24, 528, 470), (0, 1, 0), (0, 0, 1), (-1, 0, 0),
               f"SLEEVE  ·  OPEN END  ·  {sleeve_size[1]:.1f} x {sleeve_size[2]:.1f} mm")
    draw_scene(views, [sleeve, tray], (1048, 518, 528, 468), *camera((-0.55, -0.60, 0.58)),
               "CLOSED")
    views.save(DIRECTORY / "views.png", optimize=True)
    render_sections(sleeve, tray, key, cord_stand_in())

    preview = Image.new("RGB", (1600, 950), "#e9eef0")
    draw_scene(preview, [sleeve, moved(tray, (-OPEN_TRAVEL, 0, 0)),
                         moved(key, (-OPEN_TRAVEL, 0, 0))] + cord_stand_in(OPEN_TRAVEL),
               (25, 25, 1550, 900), *camera((-0.55, -0.60, 0.58)),
               "YUBIKEY 5C NFC  ·  SLIDE CASE, TRAY OUT ON ITS CORD", padding=90)
    preview.save(DIRECTORY / "preview.png", optimize=True)


if __name__ == "__main__":
    main()
