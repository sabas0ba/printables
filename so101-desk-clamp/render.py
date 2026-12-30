"""Render the SO-101 desk clamp STLs into preview, views, sections, and usage images.

Reads the six committed STL files in their print orientations, places them back
into the model axes of generate.py, and draws deterministic Z-buffered views and
cross-sections using only NumPy and Pillow. The SO-101 base and desk slab are
simplified stand-ins showing placement and clearances.
"""

import math
from pathlib import Path
import struct

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from generate import (ALL_HOLES, BASE_CABLE_HALF_X, BASE_CABLE_Z0, BASE_CABLE_Z1,
                      BASE_FLANGE_H, BASE_FRONT_HOLE_X, BASE_FRONT_HOLE_Y,
                      BASE_HOLE_DIAM, BASE_REAR_HOLE_X, BASE_REAR_HOLE_Y,
                      BASE_SETBACK, BASE_TOWER_H, BASE_TOWER_HALF_X, BASE_TOWER_Y_MAX,
                      DESK_MAX, DESK_MIN, KNOB_HEIGHT, NUT_Z_BOT, NUT_Z_TOP,
                      PAD_FLOOR, PIN_FLAT, PIN_TIP_DEPTH, RIB_SPINE_Y0, RIB_UPPER_Y1,
                      RIB_UPPER_Z_REAR, RIB_WIDTH, RIB_X_CENTER, RIB_Z_MIN,
                      SADDLE_Y0, SADDLE_Y1, SADDLE_Z0, SADDLE_Z1, SCREW_Y,
                      THREAD_PITCH, screw_z_for_desk)


DIRECTORY = Path(__file__).resolve().parent
LIGHT = np.array([-0.34, 0.48, 0.81])
LIGHT /= np.linalg.norm(LIGHT)

# Distinct, clean colour palette
RIB_COLOR = (196, 214, 222)
BRIDGE_COLOR = (146, 178, 192)
SCREW_COLOR = (224, 174, 96)
PAD_COLOR = (206, 152, 74)
PIN_COLOR = (104, 146, 174)
BASE_COLOR = (68, 74, 84)
DESK_COLOR = (224, 206, 178)

RIB_LINE = "#233642"
BRIDGE_LINE = "#2c5f78"
SCREW_LINE = "#b57214"
PAD_LINE = "#8a520a"
PIN_LINE = "#29688a"
BASE_LINE = "#494f58"
DESK_LINE = "#a68a64"


def read_binary_stl(path):
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError(f"{path.name} is truncated")
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + 50 * count:
        raise ValueError(f"{path.name}: expected an unmodified binary STL")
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


def translate(part, offset):
    return (part[0] + np.asarray(offset, dtype=np.float64), part[1], part[2])


def rotate_x(part, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    m = np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
    return (part[0] @ m.T, part[1] @ m.T, part[2])


def rotate_y(part, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    m = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    return (part[0] @ m.T, part[1] @ m.T, part[2])


def rotate_z(part, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    m = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return (part[0] @ m.T, part[1] @ m.T, part[2])


def bbox(part):
    flat = part[0].reshape(-1, 3)
    return flat.min(axis=0), flat.max(axis=0)


def box_mesh(lo, hi, color):
    lo, hi = np.asarray(lo, dtype=np.float64), np.asarray(hi, dtype=np.float64)
    triangles, normals = [], []
    for axis in range(3):
        u, v = (axis + 1) % 3, (axis + 2) % 3
        for sign, level in ((-1.0, lo[axis]), (1.0, hi[axis])):
            corners = []
            for a, b in ((0, 0), (1, 0), (1, 1), (0, 1)):
                pt = np.empty(3)
                pt[axis] = level
                pt[u] = (lo[u], hi[u])[a]
                pt[v] = (lo[v], hi[v])[b]
                corners.append(pt)
            if sign < 0:
                corners = corners[::-1]
            n = np.zeros(3)
            n[axis] = sign
            triangles += [[corners[0], corners[1], corners[2]],
                          [corners[0], corners[2], corners[3]]]
            normals += [n, n]
    return with_color(np.array(triangles), np.array(normals), color)


def prism_z_mesh(poly_xy, z0, z1, color):
    """Extrude a convex/star-shaped 2D CCW polygon in XY along [z0, z1] as triangles."""
    pts = np.asarray(poly_xy, dtype=np.float64)
    cx, cy = pts.mean(axis=0)
    n_pts = len(pts)
    triangles, normals = [], []
    for i in range(n_pts):
        p0, p1 = pts[i], pts[(i + 1) % n_pts]
        b0, b1 = np.array([p0[0], p0[1], z0]), np.array([p1[0], p1[1], z0])
        t0, t1 = np.array([p0[0], p0[1], z1]), np.array([p1[0], p1[1], z1])
        edge = p1 - p0
        sn = np.array([edge[1], -edge[0], 0.0])
        sn /= np.linalg.norm(sn) + 1e-12
        triangles += [[b0, b1, t1], [b0, t1, t0]]
        normals += [sn, sn]
        triangles.append([np.array([cx, cy, z1]), t0, t1])
        normals.append(np.array([0.0, 0.0, 1.0]))
        triangles.append([np.array([cx, cy, z0]), b1, b0])
        normals.append(np.array([0.0, 0.0, -1.0]))
    return with_color(np.array(triangles), np.array(normals), color)


def base_so101_stand_in():
    """Stand-in meshes representing Base_SO101 (twin wings + tower with cable window)."""
    off = 16.0 + BASE_SETBACK
    # Right wing polygon (CCW) and mirrored left wing polygon
    wing_r = [
        (10.50, 27.98 + off),
        (10.50, 47.84 + off),
        (22.76, 69.75 + off),
        (24.93, 71.00 + off),
        (30.63, 71.00 + off),
        (32.79, 69.75 + off),
        (55.46, 29.81 + off),
        (55.46, 21.80 + off),
        (43.26, -0.67 + off),
        (43.26, -13.50 + off),
        (40.76, -16.00 + off),
        (10.50, -16.00 + off),
    ]
    # Note: wing_r is CW in XY, reverse for CCW outward normals
    wing_r_ccw = list(reversed(wing_r))
    wing_l_ccw = [(-x, y) for x, y in wing_r]
    center_base = box_mesh((-10.6, BASE_SETBACK, 0.0),
                           (10.6, BASE_SETBACK + 43.98, BASE_FLANGE_H), BASE_COLOR)
    # Motor tower above flange, split around rear cable window (z in [9.4, 28.2])
    tx = BASE_TOWER_HALF_X
    ty0, ty1 = BASE_SETBACK, BASE_SETBACK + BASE_TOWER_Y_MAX
    tower_l = box_mesh((-tx, ty0, BASE_FLANGE_H), (-BASE_CABLE_HALF_X, ty1, BASE_CABLE_Z1), BASE_COLOR)
    tower_r = box_mesh((BASE_CABLE_HALF_X, ty0, BASE_FLANGE_H), (tx, ty1, BASE_CABLE_Z1), BASE_COLOR)
    tower_mid = box_mesh((-BASE_CABLE_HALF_X, ty0 + 24.0, BASE_FLANGE_H),
                         (BASE_CABLE_HALF_X, ty1, BASE_CABLE_Z1), BASE_COLOR)
    tower_top = box_mesh((-tx, ty0, BASE_CABLE_Z1), (tx, ty1, BASE_TOWER_H), BASE_COLOR)
    return [
        prism_z_mesh(wing_r_ccw, 0.0, BASE_FLANGE_H, BASE_COLOR),
        prism_z_mesh(wing_l_ccw, 0.0, BASE_FLANGE_H, BASE_COLOR),
        center_base, tower_l, tower_r, tower_mid, tower_top,
    ]


def desk_stand_in(thickness):
    """Desk corner slab spanning y in [0, 130], z in [-thickness, 0]."""
    return box_mesh((-82.0, 0.0, -thickness), (82.0, 128.0, 0.0), DESK_COLOR)


def load_parts_model_space():
    """Load all 6 STLs and inverse-transform from print orientation back to model axes."""
    # rib.stl: print_rib rotated -90 deg around Y ((x,y,z)->(-z,y,x)) and centred
    raw_rib = with_color(*read_binary_stl(DIRECTORY / "rib.stl"), RIB_COLOR)
    rib_rot = rotate_y(raw_rib, 90)
    lo, hi = bbox(rib_rot)
    # Align X centre to 0, Y min to RIB_SPINE_Y0, Z min to RIB_Z_MIN
    rib = translate(rib_rot, (-(lo[0] + hi[0]) / 2, RIB_SPINE_Y0 - lo[1], RIB_Z_MIN - lo[2]))

    # saddle.stl: printed upright, Y centred, Z min at 0
    raw_saddle = with_color(*read_binary_stl(DIRECTORY / "saddle.stl"), BRIDGE_COLOR)
    lo, hi = bbox(raw_saddle)
    saddle = translate(raw_saddle, (0.0, SADDLE_Y0 - lo[1], SADDLE_Z0 - lo[2]))

    # nut-bridge.stl: printed upside-down (rotated 180 deg around X)
    raw_nut = with_color(*read_binary_stl(DIRECTORY / "nut-bridge.stl"), BRIDGE_COLOR)
    nut_rot = rotate_x(raw_nut, 180)
    lo, hi = bbox(nut_rot)
    nut_bridge = translate(nut_rot, (0.0, SCREW_Y - (lo[1] + hi[1]) / 2, NUT_Z_TOP - hi[2]))

    # screw.stl: printed upright with knob bottom at z = 0
    screw = with_color(*read_binary_stl(DIRECTORY / "screw.stl"), SCREW_COLOR)

    # pad.stl: printed upside-down with desk-contact face at z = 0
    pad = with_color(*read_binary_stl(DIRECTORY / "pad.stl"), PAD_COLOR)

    # pin.stl: printed rotated -90 deg around Y
    raw_pin = with_color(*read_binary_stl(DIRECTORY / "pin.stl"), PIN_COLOR)
    pin_rot = rotate_y(raw_pin, 90)
    lo, hi = bbox(pin_rot)
    z_tip = SADDLE_Z0 - PIN_TIP_DEPTH
    pin = translate(pin_rot, (-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, z_tip - lo[2]))

    return {
        "rib": rib,
        "saddle": saddle,
        "nut_bridge": nut_bridge,
        "screw": screw,
        "pad": pad,
        "pin": pin,
        "print_raw": {
            "rib": raw_rib,
            "saddle": raw_saddle,
            "nut_bridge": raw_nut,
            "screw": screw,
            "pad": pad,
            "pin": raw_pin,
        },
    }


def assembled_scene(parts, desk_thickness, include_base=True, include_desk=True):
    """Assemble all printed parts in model axes clamped onto a desk of desk_thickness."""
    rib_l = translate(parts["rib"], (-RIB_X_CENTER, 0.0, 0.0))
    rib_r = translate(parts["rib"], (RIB_X_CENTER, 0.0, 0.0))
    pins = [translate(parts["pin"], (hx, hy, 0.0)) for hx, hy in ALL_HOLES]

    z_screw = screw_z_for_desk(desk_thickness)
    dz_phase = (z_screw + KNOB_HEIGHT) - (NUT_Z_BOT - 1.0)
    rot_deg = -(dz_phase / THREAD_PITCH) * 360.0
    screw_pos = translate(rotate_z(parts["screw"], rot_deg), (0.0, SCREW_Y, z_screw))
    pad_pos = translate(rotate_x(parts["pad"], 180), (0.0, SCREW_Y, -desk_thickness))

    scene = [rib_l, rib_r, parts["saddle"], parts["nut_bridge"], screw_pos, pad_pos, *pins]
    if include_base:
        scene += base_so101_stand_in()
    if include_desk:
        scene.append(desk_stand_in(desk_thickness))
    return scene


def print_plate_scene(raw):
    """Arrange one full arm set in print orientations on a virtual build plate (z = 0)."""
    def place_at(part, cx, cy):
        lo, hi = bbox(part)
        return translate(part, (cx - (lo[0] + hi[0]) / 2, cy - (lo[1] + hi[1]) / 2, -lo[2]))

    # Two ribs at left (each 167 x 109 mm), saddle + nut-bridge in middle, screw + pad + 4 pins at right
    items = [
        place_at(raw["rib"], -95.0, 66.0),
        place_at(raw["rib"], -95.0, -66.0),
        place_at(raw["saddle"], 52.0, 62.0),
        place_at(raw["nut_bridge"], 52.0, -24.0),
        place_at(raw["screw"], 144.0, 52.0),
        place_at(raw["pad"], 144.0, -28.0),
    ]
    for i in range(4):
        items.append(place_at(raw["pin"], 24.0 + i * 32.0, -82.0))
    return items


def draw_scene(image, parts, region, u, v, depth, label, padding=56):
    """Z-buffered flat shading with a colour per part."""
    x0, y0, width, height = region
    u, v, depth = (np.asarray(axis, dtype=np.float64) for axis in (u, v, depth))
    u, v, depth = u / np.linalg.norm(u), v / np.linalg.norm(v), depth / np.linalg.norm(depth)
    vertices = np.concatenate([p[0] for p in parts])
    normals = np.concatenate([p[1] for p in parts])
    colors = np.concatenate([np.tile(p[2], (len(p[0]), 1)) for p in parts])

    projected = np.stack([vertices @ u, vertices @ v], axis=-1)
    lo, hi = projected.min(axis=(0, 1)), projected.max(axis=(0, 1))
    scale = min((width - 2 * padding) / max(1e-6, hi[0] - lo[0]),
                (height - 2 * padding - 24) / max(1e-6, hi[1] - lo[1]))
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
        brightness = float(np.clip(0.64 + 0.32 * abs(np.dot(normal, LIGHT)), 0.36, 0.97))
        current[visible] = z[visible]
        pixels[min_y:max_y + 1, min_x:max_x + 1][visible] = (color * brightness).astype(np.uint8)
    image.paste(Image.fromarray(pixels))
    ImageDraw.Draw(image).text((x0 + 22, y0 + 16), label, fill="#25333c", font=font(21))


def section_segments(vertices, axis, value):
    """Line segments where the plane axis = value cuts the mesh, as (u, v) pairs."""
    others = [i for i in range(3) if i != axis]
    segments = []
    # Vectorised pre-filter of triangles crossing the plane
    side = vertices[:, :, axis] - value
    has_pos = np.any(side > 0, axis=1)
    has_neg = np.any(side < 0, axis=1)
    crossing = np.where(has_pos & has_neg)[0]
    for idx in crossing:
        tri = vertices[idx]
        s = side[idx]
        pts = []
        for i in range(3):
            a, b = tri[i], tri[(i + 1) % 3]
            sa, sb = s[i], s[(i + 1) % 3]
            if (sa < 0) != (sb < 0):
                t = sa / (sa - sb)
                pt = a + t * (b - a)
                pts.append((float(pt[others[0]]), float(pt[others[1]])))
        if len(pts) == 2:
            segments.append(pts)
    return segments


def draw_section(image, layers, region, label, padding=64):
    x0, y0, width, height = region
    mapped = [(segs, color) for segs, color in layers if segs]
    flat = np.array([p for segs, _ in mapped for seg in segs for p in seg])
    lo, hi = flat.min(axis=0), flat.max(axis=0)
    scale = min((width - 2 * padding) / max(1e-6, hi[0] - lo[0]),
                (height - 2 * padding - 24) / max(1e-6, hi[1] - lo[1]))
    centre = (lo + hi) / 2

    def to_px(pt):
        return (x0 + width / 2 + (pt[0] - centre[0]) * scale,
                y0 + height / 2 + 12 - (pt[1] - centre[1]) * scale)

    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((x0, y0, x0 + width, y0 + height), radius=18, fill="#ffffff")
    for segs, color in mapped:
        for a, b in segs:
            draw.line([to_px(a), to_px(b)], fill=color, width=3)
    draw.text((x0 + 22, y0 + 16), label, fill="#25333c", font=font(21))


def camera(viewer):
    """Screen axes (right, up, toward viewer) for a viewer at the given direction."""
    toward = np.asarray(viewer, dtype=np.float64)
    toward /= np.linalg.norm(toward)
    right = np.array([-toward[1], toward[0], 0.0])
    right /= np.linalg.norm(right)
    return right, np.cross(toward, right), toward


def render_sections(parts):
    desk_t = 30.0
    rib_l = translate(parts["rib"], (-RIB_X_CENTER, 0.0, 0.0))
    rib_r = translate(parts["rib"], (RIB_X_CENTER, 0.0, 0.0))
    saddle = parts["saddle"]
    nut = parts["nut_bridge"]
    pins = [translate(parts["pin"], (hx, hy, 0.0)) for hx, hy in ALL_HOLES]

    z_screw = screw_z_for_desk(desk_t)
    dz_phase = (z_screw + KNOB_HEIGHT) - (NUT_Z_BOT - 1.0)
    rot_deg = -(dz_phase / THREAD_PITCH) * 360.0
    screw_pos = translate(rotate_z(parts["screw"], rot_deg), (0.0, SCREW_Y, z_screw))
    pad_pos = translate(rotate_x(parts["pad"], 180), (0.0, SCREW_Y, -desk_t))
    base_parts = base_so101_stand_in()
    desk = desk_stand_in(desk_t)

    # 1) Mid-plane X = 0 (plots Y horizontally, Z vertically): thread, swivel pad, cable window
    mid_layers = [
        (section_segments(desk[0], 0, 0.01), DESK_LINE),
        *[(section_segments(b[0], 0, 0.01), BASE_LINE) for b in base_parts],
        (section_segments(saddle[0], 0, 0.01), BRIDGE_LINE),
        (section_segments(nut[0], 0, 0.01), BRIDGE_LINE),
        (section_segments(screw_pos[0], 0, 0.01), SCREW_LINE),
        (section_segments(pad_pos[0], 0, 0.01), PAD_LINE),
    ]

    # 2) Transverse section at screw axis Y = SCREW_Y (plots X horizontally, Z vertically):
    # shows both 45-deg V-groove dovetails, tower clearance, nut bridge, and Tr22x5 screw!
    trans_layers = [
        (section_segments(desk[0], 1, SCREW_Y), DESK_LINE),
        *[(section_segments(b[0], 1, SCREW_Y), BASE_LINE) for b in base_parts],
        (section_segments(rib_l[0], 1, SCREW_Y), RIB_LINE),
        (section_segments(rib_r[0], 1, SCREW_Y), RIB_LINE),
        (section_segments(saddle[0], 1, SCREW_Y), BRIDGE_LINE),
        (section_segments(nut[0], 1, SCREW_Y), BRIDGE_LINE),
        (section_segments(screw_pos[0], 1, SCREW_Y), SCREW_LINE),
        (section_segments(pad_pos[0], 1, SCREW_Y), PAD_LINE),
    ]

    # 3) Longitudinal section through right rib & rear pin X = BASE_REAR_HOLE_X (31.75 mm):
    # shows C-frame profile, rear pin trapped under rib upper jaw, lower dovetail & snap latch!
    x_pin = BASE_REAR_HOLE_X
    rib_layers = [
        (section_segments(desk[0], 0, x_pin), DESK_LINE),
        *[(section_segments(b[0], 0, x_pin), BASE_LINE) for b in base_parts],
        (section_segments(rib_r[0], 0, x_pin), RIB_LINE),
        (section_segments(saddle[0], 0, x_pin), BRIDGE_LINE),
        (section_segments(nut[0], 0, x_pin), BRIDGE_LINE),
        *[(section_segments(p[0], 0, x_pin), PIN_LINE) for p in pins],
    ]

    canvas = Image.new("RGB", (1600, 1280), "#e9eef0")
    draw_section(canvas, mid_layers, (24, 24, 764, 608),
                 "MID-PLANE (X = 0)  ·  TR22x5 THREAD, SWIVEL PAD, CABLE GAP")
    draw_section(canvas, trans_layers, (812, 24, 764, 608),
                 f"ACROSS AT SCREW (Y = {SCREW_Y:.0f} mm)  ·  45-DEG DOVETAILS AND TOWER GAP")
    draw_section(canvas, rib_layers, (24, 656, 1552, 600),
                 f"THROUGH RIGHT RIB (X = {x_pin:.1f} mm)  ·  C-FRAME, TRAPPED PIN AND LOWER LATCH")
    canvas.save(DIRECTORY / "sections.png", optimize=True)


def main():
    parts = load_parts_model_space()

    # 1) Hero preview (isometric view on 30 mm desk with Base_SO101)
    preview_scene = assembled_scene(parts, desk_thickness=30.0)
    preview = Image.new("RGB", (1600, 980), "#e9eef0")
    draw_scene(preview, preview_scene, (24, 24, 1552, 932),
               *camera((0.68, -0.62, 0.39)),
               "SO-101 DESK CLAMP  ·  ALL-PRINTED, TOOL-FREE, 15-65 mm DESKS (30 mm SHOWN)",
               padding=72)
    preview.save(DIRECTORY / "preview.png", optimize=True)

    # 2) Multi-view + print plate (views.png)
    views = Image.new("RGB", (1600, 1060), "#e9eef0")
    draw_scene(views, preview_scene, (24, 24, 764, 496),
               (0, 1, 0), (0, 0, 1), (1, 0, 0),
               "SIDE VIEW (+X)  ·  C-FRAME AND 30 mm DESK")
    draw_scene(views, preview_scene, (812, 24, 764, 496),
               (1, 0, 0), (0, 0, 1), (0, -1, 0),
               "REAR VIEW (-Y)  ·  OPEN CABLE WINDOW AND TWIN RIBS")
    draw_scene(views, assembled_scene(parts, 30.0, include_desk=False), (24, 544, 764, 492),
               (1, 0, 0), (0, 1, 0), (0, 0, 1),
               "TOP VIEW (+Z)  ·  SADDLE CLEAR OF TOWER, 4 PINS UNDER RIBS")
    draw_scene(views, print_plate_scene(parts["print_raw"]), (812, 544, 764, 492),
               *camera((0.45, -0.68, 0.58)),
               "PRINT ORIENTATIONS (1 ARM SET)  ·  SUPPORT-FREE, FITS 180x180 mm")
    views.save(DIRECTORY / "views.png", optimize=True)

    # 3) Engineering cross-sections (sections.png)
    render_sections(parts)

    # 4) Usage comparison across thin/standard vs thick desk (usage.png)
    usage = Image.new("RGB", (1600, 820), "#e9eef0")
    draw_scene(usage, assembled_scene(parts, desk_thickness=20.0), (24, 24, 764, 772),
               *camera((0.76, -0.56, 0.33)),
               "STANDARD DESK (20 mm)  ·  SINGLE SCREW, FULL KNOB CLEARANCE")
    draw_scene(usage, assembled_scene(parts, desk_thickness=60.0), (812, 24, 764, 772),
               *camera((0.76, -0.56, 0.33)),
               "THICK DESK (60 mm)  ·  SAME CLAMP AND SCREW (UP TO 65 mm)")
    usage.save(DIRECTORY / "usage.png", optimize=True)
    print("Rendered preview.png, views.png, sections.png, usage.png")


if __name__ == "__main__":
    main()
