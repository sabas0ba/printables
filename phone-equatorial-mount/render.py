"""Render the assembly, its motion and the printed parts from the generated geometry.

Devices are drawn as the envelopes used in check.py, not as product models.
"""

import math
from pathlib import Path

import cadquery as cq
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import check
import generate as g


DIRECTORY = Path(__file__).resolve().parent
LIGHT = np.array([0.45, -0.55, 0.70])
LIGHT /= np.linalg.norm(LIGHT)
BACKGROUND = "#e9eef0"
FIXED, POLAR, DEC = (206, 218, 224), (120, 170, 196), (240, 178, 104)
CLAMP, DEVICE, DARK = (214, 120, 84), (92, 100, 108), (60, 66, 74)
WORM, SCREEN, LENS = (90, 160, 140), (70, 130, 190), (20, 22, 26)
COLORS = {"base": FIXED, "polar-head": (180, 196, 204), "arm": POLAR, "arm bolts": CLAMP,
          "dec-head": POLAR, "polar spindle": (92, 146, 176), "dec spindle": (222, 150, 70),
          "cradle": DEC, "ledges": CLAMP, "ledge bolts": FIXED, "jaw-left": CLAMP,
          "jaw-right": CLAMP, "screw": FIXED, "knob": CLAMP, "phone": DARK, "screen": SCREEN,
          "camera": LENS, "hand screws": CLAMP, "azimuth plate": (150, 168, 178), "stack": DEVICE, "display": SCREEN}


def color_of(name):
    if name in COLORS:
        return COLORS[name]
    if "worm" in name:
        return WORM
    if "clamp" in name:
        return FIXED
    return DEVICE if "motor" in name else (150, 134, 110)


def mesh(shape, name=""):
    """Triangles and outward normals of a shape; twisted surfaces are drawn coarser."""
    twisted = any(word in name for word in ("worm", "spindle", "screw", "bolt", "head", "jaw", "ledge"))
    vertices, triangles = g.shape_of(shape).tessellate(*((0.3, 1.0) if twisted else (0.15, 0.4)))
    corners = np.array([v.toTuple() for v in vertices])[np.array(triangles)]
    normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    length = np.linalg.norm(normals, axis=1)
    keep = length > 1e-12
    return corners[keep], normals[keep] / length[keep, None]


def font(size):
    return ImageFont.load_default(size=size)


def with_color(vertices, normals, color):
    return (vertices, normals, np.array(color, dtype=np.float64))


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


def camera(viewer):
    """Screen axes (right, up, toward viewer) for a viewer at the given direction."""
    toward = np.asarray(viewer, dtype=np.float64)
    toward /= np.linalg.norm(toward)
    right = np.array([-toward[1], toward[0], 0.0])
    right /= np.linalg.norm(right)
    return right, np.cross(toward, right), toward


def turn(part, axis, angle, center=(0.0, 0.0, 0.0), shift=(0.0, 0.0, 0.0)):
    vertices, normals, color = part
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    matrix = np.array({"x": [[1, 0, 0], [0, c, -s], [0, s, c]],
                       "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis], dtype=np.float64)
    center = np.array(center)
    return (vertices - center) @ matrix.T + np.array(shift), normals @ matrix.T, color


def pose(meshes, latitude=35.0, hour=0.0, dec=0.0, hidden=()):
    """All parts in the world for one latitude, hour angle and declination (degrees)."""
    result = [part for name, part in meshes["world"].items() if name not in hidden]
    for group in ("fixed", "turning", "pointing"):
        for name, part in meshes[group].items():
            if name in hidden:
                continue
            if group == "pointing":
                axis = (0, 0, g.DEC_Z)
                part = turn(part, "x", -dec, axis, axis)
            if group != "fixed":
                part = turn(part, "z", -hour)
            result.append(turn(part, "x", latitude - 90, (0, *g.HINGE), (0, 0, g.HINGE_Z)))
    return result


def print_layout():
    """One of each printed part in its print orientation."""
    positions = {"base": (0, 0), "azimuth-plate": (0, -205), "adjuster": (540, -60), "polar-head": (150, 45), "dec-head": (150, -60), "arm": (290, 65),
                 "cradle": (300, -45), "spindle": (420, 50), "worm-rollercan-lite": (420, -10),
                 "worm-roller485": (465, -10), "motor-clamp": (505, 45), "ledge": (505, -15),
                 "jaw-right": (420, -60), "jaw-left": (455, -60), "screw": (290, 120),
                 "knob": (490, -60), "bolt": (515, -60)}
    parts = []
    for name, workplane in g.printed_parts().items():
        vertices, normals = mesh(workplane, name)
        color = COLORS.get(name) or {"spindle": (92, 146, 176), "ledge": CLAMP, "bolt": CLAMP, "adjuster": CLAMP,
                                     "azimuth-plate": (150, 168, 178),
                                     "motor-clamp": FIXED}.get(name, WORM)
        parts.append(with_color(vertices + np.array([*positions[name], 0.0]), normals, color))
    return parts


def main():
    size = {"width": 78.0, "thickness": 9.0, "length": 163.0}
    scene = check.scene(**size)
    scene["pointing"]["screen"] = g.cradle_place(g.box((-36, 36), (4.5, 4.8), (-78, 78)))
    scene["pointing"]["camera"] = g.cradle_place(check.compound(
        [g.cylinder("y", (x, -7.5, z), 13, 3) for x, z in ((25, -66), (9, -66), (17, -51))]))
    half = g.STACK_WIDTH / 2
    (y, z), direction = g.latitude_screw(35.0)
    hand = g.place(g.adjuster().translate((0, 0, g.ADJUSTER_LENGTH)), (g.LATITUDE_SCREW_X, y, z),
                   (1, 0, 0), (0, -direction[0], -direction[1]))
    sides = [g.place(g.adjuster().translate((0, 0, g.ADJUSTER_LENGTH)),
                     (side * g.AZIMUTH_TAB, *g.AZIMUTH_SCREW), (0, 1, 0), (side, 0, 0)) for side in (-1, 1)]
    scene["world"] = {"base": g.base(), "azimuth plate": g.azimuth_plate(),
                      "hand screws": check.compound([hand, *sides]), "stack": check.stack(),
                      "display": g.stack_frame(g.box((-half + 6, half - 6), (-0.4, 0), (6, 48)))}
    meshes = {group: {name: with_color(*mesh(part, name), color_of(name)) for name, part in parts.items()}
              for group, parts in scene.items()}

    preview = Image.new("RGB", (1600, 900), BACKGROUND)
    draw_scene(preview, pose(meshes, hour=-20, dec=15), (20, 20, 770, 860), *camera((0.8, -1.0, 0.50)),
               "SOUTH-EAST  ·  LATITUDE 35 deg", padding=45)
    draw_scene(preview, pose(meshes, hour=-20, dec=15), (810, 20, 770, 860), *camera((-0.9, 0.8, 0.45)),
               "NORTH-WEST  ·  SCREEN SIDE", padding=45)
    preview.save(DIRECTORY / "preview.png", optimize=True)

    motion = Image.new("RGB", (1800, 1240), BACKGROUND)
    for column, hour in enumerate((-60, 0, 60)):
        draw_scene(motion, pose(meshes, hour=hour, dec=15), (20 + 595 * column, 20, 575, 590),
                   *camera((0.35, -1.0, 0.45)), f"HOUR ANGLE {hour / 15:+.0f} h  ·  DEC +15 deg", padding=40)
    for column, dec in enumerate((-40, 30, 90)):
        draw_scene(motion, pose(meshes, dec=dec), (20 + 595 * column, 630, 575, 590),
                   *camera((1.0, -0.25, 0.25)), f"DECLINATION {dec:+d} deg  ·  FROM EAST", padding=40)
    motion.save(DIRECTORY / "motion.png", optimize=True)

    drive = Image.new("RGB", (1600, 760), BACKGROUND)
    inside = [meshes["fixed"][n] for n in ("polar worm", "polar motor")] + [meshes["turning"]["polar spindle"]]
    draw_scene(drive, inside, (20, 20, 770, 720), *camera((0.35, -1.0, -0.75)),
               "WORM DRIVE, 60 : 1", padding=50)
    draw_scene(drive, [meshes["fixed"][n] for n in ("polar-head", "polar worm", "polar motor", "polar clamp")]
               + [meshes["turning"]["polar spindle"]], (810, 20, 770, 720), *camera((0.55, -1.0, -0.8)),
               "IN THE POLAR HEAD", padding=50)
    drive.save(DIRECTORY / "drive.png", optimize=True)

    layout = Image.new("RGB", (1800, 1240), BACKGROUND)
    draw_scene(layout, print_layout(), (20, 20, 1760, 1200), *camera((-0.1, -1.0, 1.1)),
               "PRINTED PARTS IN PRINT ORIENTATION", padding=50)
    layout.save(DIRECTORY / "parts.png", optimize=True)


if __name__ == "__main__":
    main()
