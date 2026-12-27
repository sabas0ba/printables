"""Render base.stl and platter.stl into views, sections and a preview.

platter.stl is stored in print orientation and is moved back onto the base
here. The display is drawn only as a wire box of Google's published overall
size (2nd gen) standing on the nominal estimated foot, outlined as a stadium,
not as the product's shape. Projections and rotations use
plain multiply-add and the math module, so the images do not depend on the
CPU's vector units.
"""

import math
from pathlib import Path
import struct

import cadquery as cq
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from generate import (BASE_RADIUS, BASE_TOP, CABLE_DIAMETER, DECK_Z, FOOT_DEPTH, FOOT_WIDTH,
                      GROOVE_FLOOR, NEST_HUB, PLATTER_RADIUS, PLATTER_Z0, SEAT_HEIGHT,
                      SPIGOT_R_IN, STOP_RADIUS, rest_height)


DIRECTORY = Path(__file__).resolve().parent
LIGHT = (0.30, -0.42, 0.86)
BACKGROUND = "#e9eef0"
PANEL = "#ffffff"
TEXT = "#25333c"
BASE_COLOR = (96, 108, 118)
PLATTER_COLOR = (214, 226, 231)
CUT_BASE = (150, 92, 72)
CUT_PLATTER = (232, 170, 92)
DEVICE_LINE = "#3f6fb5"
CABLE_LINE = "#202020"
PREVIEW_TURN = 35.0
LABEL_HEIGHT = 52
FOOT_W, FOOT_D = FOOT_WIDTH[1], FOOT_DEPTH[1]
FOOT_Z = DECK_Z + rest_height(FOOT_W, FOOT_D)
SEAT_SECTION_X = 20.0


def unit(v):
    length = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    return (v[0] / length, v[1] / length, v[2] / length)


def dot3(array, v):
    """array[..., 3] . v with separate multiply and add steps."""
    return array[..., 0] * v[0] + array[..., 1] * v[1] + array[..., 2] * v[2]


def read_binary_stl(path):
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + 50 * count:
        raise ValueError("Expected an unmodified binary STL")
    records = np.frombuffer(
        data, dtype=np.dtype([("normal", "<f4", (3,)),
                              ("vertices", "<f4", (3, 3)),
                              ("attribute", "<u2")]), offset=84,
    )
    return records["vertices"].astype(np.float64), records["normal"].astype(np.float64)


def from_shape(shape):
    """Triangles and normals of a CadQuery shape (for the section views)."""
    vertices, triangles = shape.tessellate(0.05, 0.2)
    points = np.array([v.toTuple() for v in vertices], dtype=np.float64)
    tris = points[np.array(triangles, dtype=np.int64)]
    e1 = tris[:, 1] - tris[:, 0]
    e2 = tris[:, 2] - tris[:, 0]
    n = np.stack([e1[:, 1] * e2[:, 2] - e1[:, 2] * e2[:, 1],
                  e1[:, 2] * e2[:, 0] - e1[:, 0] * e2[:, 2],
                  e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0]], axis=-1)
    length = np.sqrt(n[:, 0] * n[:, 0] + n[:, 1] * n[:, 1] + n[:, 2] * n[:, 2])
    keep = length > 1e-12
    return tris[keep], n[keep] / length[keep, None]


def rotate_z(vertices, normals, angle_deg):
    c, s = math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))

    def turn(a):
        out = a.copy()
        out[..., 0] = a[..., 0] * c - a[..., 1] * s
        out[..., 1] = a[..., 0] * s + a[..., 1] * c
        return out
    return turn(vertices), turn(normals)


def font(size):
    return ImageFont.load_default(size=size)


class View:
    """Orthographic projection of one panel; fits the given extent."""

    def __init__(self, region, u, v, depth, extent, padding=36):
        self.region = region
        self.u, self.v, self.depth = unit(u), unit(v), unit(depth)
        x0, y0, width, height = region
        (lo_u, hi_u), (lo_v, hi_v) = extent
        self.scale = min((width - 2 * padding) / (hi_u - lo_u),
                         (height - 2 * padding - 28) / (hi_v - lo_v))
        self.center = ((lo_u + hi_u) / 2, (lo_v + hi_v) / 2)
        self.origin = (x0 + width / 2, y0 + height / 2 + 14)

    def project(self, points):
        points = np.asarray(points, dtype=np.float64)
        px = (dot3(points, self.u) - self.center[0]) * self.scale + self.origin[0]
        py = self.origin[1] - (dot3(points, self.v) - self.center[1]) * self.scale
        return np.stack([px, py], axis=-1)


def extent_of(parts, u, v):
    u, v = unit(u), unit(v)
    pu = np.concatenate([dot3(p[0], u).ravel() for p in parts])
    pv = np.concatenate([dot3(p[0], v).ravel() for p in parts])
    return (pu.min(), pu.max()), (pv.min(), pv.max())


def panel(image, region, label):
    x0, y0, width, height = region
    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((x0, y0, x0 + width, y0 + height), radius=18, fill=PANEL)
    draw.text((x0 + 22, y0 + 16), label, fill=TEXT, font=font(21))


def rasterize(image, view, parts, depth_cue=0.0):
    """parts: (vertices, normals, color). depth_cue darkens faces farther from the eye."""
    x0, y0, width, height = view.region
    y0, height = y0 + LABEL_HEIGHT, height - LABEL_HEIGHT
    z_buffer = np.full((image.height, image.width), -np.inf)
    pixels = np.asarray(image).copy()
    near = max(float(dot3(p[0], view.depth).max()) for p in parts)
    far = min(float(dot3(p[0], view.depth).min()) for p in parts)
    for vertices, normals, color in parts:
        points = view.project(vertices)
        depths = dot3(vertices, view.depth)
        centre = (depths[:, 0] + depths[:, 1] + depths[:, 2]) / 3.0
        cue = 1.0 - depth_cue * (near - centre) / (near - far)
        shade = np.clip(0.66 + 0.30 * dot3(normals, LIGHT), 0.38, 0.97)
        for i in range(len(vertices)):
            tri = points[i]
            min_x = max(x0, int(math.floor(tri[:, 0].min())))
            max_x = min(x0 + width - 1, int(math.ceil(tri[:, 0].max())))
            min_y = max(y0, int(math.floor(tri[:, 1].min())))
            max_y = min(y0 + height - 1, int(math.ceil(tri[:, 1].max())))
            if min_x > max_x or min_y > max_y:
                continue
            a, b, c = tri
            den = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
            if abs(den) < 1e-8:
                continue
            yy, xx = np.ogrid[min_y:max_y + 1, min_x:max_x + 1]
            x, y = xx + 0.5, yy + 0.5
            wa = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / den
            wb = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / den
            wc = 1.0 - wa - wb
            z = wa * depths[i, 0] + wb * depths[i, 1] + wc * depths[i, 2]
            current = z_buffer[min_y:max_y + 1, min_x:max_x + 1]
            visible = (wa >= 0) & (wb >= 0) & (wc >= 0) & (z > current)
            if not np.any(visible):
                continue
            k = float(shade[i]) * float(cue[i])
            current[visible] = z[visible]
            pixels[min_y:max_y + 1, min_x:max_x + 1][visible] = (
                int(color[0] * k), int(color[1] * k), int(color[2] * k))
    image.paste(Image.fromarray(pixels))


def lines(image, view, segments, fill, width=3):
    """Draw 3D segments, clipped to the panel below its label."""
    x0, y0, w, h = view.region
    box = (x0, y0 + LABEL_HEIGHT, x0 + w, y0 + h)
    layer = image.copy()
    draw = ImageDraw.Draw(layer)
    for p, q in segments:
        a, b = view.project([p, q])
        draw.line((a[0], a[1], b[0], b[1]), fill=fill, width=width)
    image.paste(layer.crop(box), box[:2])


def envelope_edges(name, angle_deg):
    """Overall box with its rear on the foot's rear, plus the foot outline."""
    size = NEST_HUB[name]
    hx, y0 = size["width"] / 2, -FOOT_D / 2
    y1, z0, z1 = y0 + size["depth"], FOOT_Z, FOOT_Z + size["height"]
    corners = [(x, y, z) for z in (z0, z1) for y in (y0, y1) for x in (-hx, hx)]
    pairs = [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7),
             (0, 4), (1, 5), (2, 6), (3, 7)]
    edges = [(corners[a], corners[b]) for a, b in pairs]
    a, r = (FOOT_W - FOOT_D) / 2, FOOT_D / 2
    outline = []
    for side in (1, -1):
        for step in range(19):
            t = math.radians(-90 + 10 * step)
            outline.append((side * (a + r * math.cos(t)), side * r * math.sin(t), FOOT_Z))
    outline.append(outline[0])
    edges += list(zip(outline[:-1], outline[1:]))
    c, s = math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))
    return [tuple((x * c - y * s, x * s + y * c, z) for x, y, z in edge) for edge in edges]


def load_parts():
    base_v, base_n = read_binary_stl(DIRECTORY / "base.stl")
    plat_v, plat_n = read_binary_stl(DIRECTORY / "platter.stl")
    plat_v = plat_v.copy()
    plat_v[..., 2] += PLATTER_Z0
    return (base_v, base_n), (plat_v, plat_n)


def render_preview(base, platter):
    canvas = Image.new("RGB", (1600, 1000), BACKGROUND)
    region = (25, 25, 1550, 950)
    panel(canvas, region, f"GOOGLE NEST HUB TURNTABLE  -  turned {PREVIEW_TURN:.0f} deg, "
                          "blue: 2nd gen overall size on the nominal foot")
    pv, pn = rotate_z(platter[0], platter[1], PREVIEW_TURN)
    parts = [(base[0], base[1], BASE_COLOR), (pv, pn, PLATTER_COLOR)]
    u, v, d = (0.80, -0.60, 0.0), (0.27, 0.36, 0.89), (-0.53, -0.71, 0.45)
    edges = envelope_edges("2nd gen", PREVIEW_TURN)
    box_pts = np.array([p for e in edges for p in e])
    ext_parts = parts + [(box_pts[None], None, None)]
    view = View(region, u, v, d, extent_of(ext_parts, u, v), padding=70)
    rasterize(canvas, view, parts)
    lines(canvas, view, edges, DEVICE_LINE, 3)
    canvas.save(DIRECTORY / "preview.png", optimize=True)


def render_views(base, platter):
    canvas = Image.new("RGB", (1600, 1300), BACKGROUND)
    flip_v = (platter[0] * np.array([1.0, -1.0, -1.0]), platter[1] * np.array([1.0, -1.0, -1.0]))
    flip_b = (base[0] * np.array([1.0, -1.0, -1.0]), base[1] * np.array([1.0, -1.0, -1.0]))
    panels = [
        ((24, 24, 868, 600), "PLATTER TOP  -  dia 160 mm, stadium seat", platter, PLATTER_COLOR),
        ((24, 648, 868, 628), "PLATTER UNDERSIDE  -  stop channel and dam", flip_v,
         PLATTER_COLOR),
        ((916, 24, 660, 600), "BASE TOP  -  dia 160 mm", base, BASE_COLOR),
        ((916, 648, 660, 628), "BASE UNDERSIDE  -  cable groove", flip_b, BASE_COLOR),
    ]
    u, v, d = (1, 0, 0), (0, 1, 0), (0, 0, 1)
    for region, label, part, color in panels:
        panel(canvas, region, label)
        view = View(region, u, v, d, extent_of([part], u, v))
        rasterize(canvas, view, [(part[0], part[1], color)], depth_cue=0.45)
    canvas.save(DIRECTORY / "views.png", optimize=True)


def render_sections():
    """Section on the plane x = 0, seen from -X (front of the display at right)."""
    import generate
    base = generate.make_base()
    platter = generate.make_platter()

    def cut_faces(x):
        keep = generate.box(x, 200, -200, 200, -10, 200).val()
        parts = []
        for shape, cut_color in ((base, CUT_BASE), (platter, CUT_PLATTER)):
            verts, normals = from_shape(shape.intersect(keep))
            facing = (normals[:, 0] < -0.999) & (np.abs(verts[..., 0] - x).max(axis=1) < 1e-6)
            parts.append((verts[facing], normals[facing], cut_color))
        return parts

    parts = cut_faces(0.0)
    u, v, d = (0, 1, 0), (0, 0, 1), (-1, 0, 0)

    def foot_outline(x):
        y = FOOT_D / 2
        return [((x, -y, FOOT_Z), (x, y, FOOT_Z)), ((x, y, FOOT_Z), (x, y, FOOT_Z + 30)),
                ((x, -y, FOOT_Z), (x, -y, FOOT_Z + 30))]

    outline = foot_outline(0.0)
    r = CABLE_DIAMETER / 2
    cable = [((0, -PLATTER_RADIUS - 8, GROOVE_FLOOR + r + 6), (0, -PLATTER_RADIUS + 2, GROOVE_FLOOR + r)),
             ((0, -PLATTER_RADIUS + 2, GROOVE_FLOOR + r), (0, -SPIGOT_R_IN + r, GROOVE_FLOOR + r)),
             ((0, -SPIGOT_R_IN + r, GROOVE_FLOOR + r), (0, -SPIGOT_R_IN + r, r + 0.3)),
             ((0, -SPIGOT_R_IN + r, r + 0.3), (0, -BASE_RADIUS - 10, r + 0.3))]

    canvas = Image.new("RGB", (1600, 1756), BACKGROUND)
    full = (24, 24, 1552, 560)
    panel(canvas, full, "SECTION x = 0  -  base dark, platter light, front of the display to the right, "
                        "cable black, nominal foot outline blue")
    view = View(full, u, v, d, ((-BASE_RADIUS - 12, BASE_RADIUS + 4), (-2, DECK_Z + 42)))
    rasterize(canvas, view, parts)
    lines(canvas, view, outline, DEVICE_LINE, 3)
    lines(canvas, view, cable, CABLE_LINE, 4)

    details = [
        ((24, 608, 760, 548), "CENTRE  -  spigot, thrust land, cable", (-34, 20), (-2, DECK_Z + 3)),
        ((808, 608, 768, 548), "FRONT  -  stop block in the channel, rim",
         (STOP_RADIUS - 10, BASE_RADIUS + 3), (BASE_TOP - 4, DECK_Z + 2)),
    ]
    for region, label, ur, vr in details:
        panel(canvas, region, label)
        view = View(region, u, v, d, (ur, vr))
        rasterize(canvas, view, parts)
        lines(canvas, view, cable, CABLE_LINE, 6)

    seat = (24, 1184, 1552, 548)
    panel(canvas, seat, f"SEAT  -  section x = {SEAT_SECTION_X:.0f} mm, 45 deg slopes holding the "
                        f"nominal foot ({FOOT_W:.0f} x {FOOT_D:.0f} mm) front and rear")
    view = View(seat, u, v, d, ((-52, 52), (BASE_TOP - 2, DECK_Z + SEAT_HEIGHT + 14)))
    rasterize(canvas, view, cut_faces(SEAT_SECTION_X))
    lines(canvas, view, foot_outline(SEAT_SECTION_X), DEVICE_LINE, 4)
    canvas.save(DIRECTORY / "sections.png", optimize=True)


if __name__ == "__main__":
    base, platter = load_parts()
    render_preview(base, platter)
    render_views(base, platter)
    render_sections()
