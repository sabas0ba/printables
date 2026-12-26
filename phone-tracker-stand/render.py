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
LIGHT = np.array([0.30, -0.55, 0.78])
LIGHT /= np.linalg.norm(LIGHT)
BACKGROUND = "#e9eef0"
FIXED = (196, 212, 219)
TURNING = (120, 170, 196)
TILTING = (240, 178, 104)
SCREW = (214, 120, 84)
DEVICE = (92, 100, 108)
PLUG = (150, 134, 110)
PHONE = (60, 66, 74)
SCREEN = (70, 130, 190)
CABLE = (190, 60, 60)
COLORS = {"base": FIXED, "race-lower": (160, 182, 192), "race-upper": (160, 182, 192),
          "turntable": (92, 146, 176), "rollers": (240, 200, 120), "bolts": (214, 120, 84), "yoke": TURNING, "frame": TILTING,
          "jaw-left": SCREW, "jaw-right": SCREW, "screw": FIXED, "knob": SCREW,
          "stack": DEVICE, "roller_fixed": DEVICE, "roller_rotor": (70, 76, 84),
          "servo": DEVICE, "wheel": (70, 150, 130), "phone": PHONE,
          "dc_plug": PLUG, "rs485_plug": PLUG, "port_a_plug": PLUG, "roller_plug": PLUG}
TILTED = ("frame", "jaw-left", "jaw-right", "screw", "knob", "wheel", "phone")
TURNED = ("turntable", "yoke", "servo", "roller_rotor")


def mesh(shape):
    """Triangles and outward normals of a shape."""
    vertices, triangles = check.shape_of(shape).tessellate(0.1, 0.35)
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


def rotate(part, axis, angle, center=(0.0, 0.0, 0.0)):
    vertices, normals, color = part
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    matrix = {"x": [[1, 0, 0], [0, c, -s], [0, s, c]],
              "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis]
    matrix, center = np.array(matrix, dtype=np.float64), np.array(center)
    return (vertices - center) @ matrix.T + center, normals @ matrix.T, color


def pose(parts, pan=0.0, tilt=0.0, hidden=()):
    result = []
    for name, part in parts.items():
        if name in hidden:
            continue
        base_name = "phone" if name == "screen" else name
        if base_name in TILTED:
            part = rotate(part, "x", tilt, (0, 0, g.AXIS_Z))
        if base_name in TILTED + TURNED:
            part = rotate(part, "z", pan)
        result.append(part)
    return result


def tube(points, color, radius=1.6):
    """Cable drawn as a chain of short six-sided prisms."""
    shapes = []
    for a, b in zip(points[:-1], points[1:]):
        a, b = np.array(a, float), np.array(b, float)
        shapes.append(mesh(cq.Workplane().add(cq.Solid.makeCylinder(
            radius, float(np.linalg.norm(b - a)), cq.Vector(*a), cq.Vector(*(b - a))))))
    return with_color(np.concatenate([s[0] for s in shapes]),
                      np.concatenate([s[1] for s in shapes]), color)


def cable_route():
    """Schematic route of the servo lead at pan 0: Port A, two posts, neck, beam, servo."""
    x = g.ear_x()
    back, post = g.YOKE_BACK, g.POST_Y
    return [(g.PORT_A_X, -34, 74), (10, -40, 74), (46, -14, 58), (50, 0, 50), (60, 0, 48),
            (44, 50, 48), (8, post + 8, 48), (0, post + 8, 48), (0, post - 3, 48),
            (-14, 48, 52), (-14, 34, 58), (0, back + 3, 60), (0, back + 3, 70), (18, back + 3, 78),
            (48, 12, 80), (x - 8, 12, 80), (x + 9, 12, 100), (x + 9, 2, g.AXIS_Z - g.SERVO_SHAFT_END - 9)]


def print_layout():
    """Printed parts side by side in their print orientation."""
    positions = {"base": (0, 0), "yoke": (185, 5), "frame": (370, 60), "race-lower": (335, -10),
                 "race-upper": (420, -10), "turntable": (490, 45), "jaw-right": (480, -20),
                 "jaw-left": (530, -20), "screw": (350, -75), "knob": (430, -75), "bolt": (470, -75), "roller": (505, -75)}
    parts = []
    for name, workplane in g.printed_parts().items():
        vertices, normals = mesh(workplane)
        parts.append(with_color(vertices + np.array([*positions[name], 0.0]), normals,
                                COLORS.get(name, COLORS.get(name + "s"))))
    return parts


def main():
    shapes = check.scene()
    parts = {name: with_color(*mesh(shape), COLORS[name]) for name, shape in shapes.items()}
    screen = check.raise_to_axis(g.box((-33.5, 33.5), (-4.3, -3.9), (-80, 80)))
    parts["screen"] = with_color(*mesh(screen), SCREEN)
    half = g.STACK_WIDTH / 2
    display = g.stack_frame(g.box((-half + 6, half - 6), (-0.4, 0), (6, 48)))
    parts["display"] = with_color(*mesh(display), SCREEN)
    cable = tube(cable_route(), CABLE)

    preview = Image.new("RGB", (1600, 1000), BACKGROUND)
    draw_scene(preview, pose(parts) + [cable], (20, 20, 770, 960), *camera((-0.55, -1.0, 0.35)),
               "FRONT  ·  PHONE 71.5 x 170 x 8 mm")
    draw_scene(preview, pose(parts, hidden=("phone", "screen")) + [cable], (810, 20, 770, 960),
               *camera((0.75, 1.0, 0.45)), "REAR  ·  PHONE HIDDEN, SERVO LEAD IN RED")
    preview.save(DIRECTORY / "preview.png", optimize=True)

    # Half of the lower stand cut away through the roller race.
    keep = cq.Workplane("XY").box(200, 100, 60, centered=(True, False, False)).translate((0, 0, -1))
    cut = [with_color(*mesh(shapes[name].intersect(keep)), COLORS[name]) for name in
           ("base", "race-lower", "race-upper", "turntable", "rollers", "roller_fixed",
            "roller_rotor", "yoke")]
    section = Image.new("RGB", (1600, 760), BACKGROUND)
    draw_scene(section, cut, (20, 20, 1560, 720), (1, 0, 0), (0, 0, 1), (0, -1, 0),
               "SECTION AT y = 0  ·  ROLLERS CARRY THE WEIGHT, THIN ARMS TURN THE TABLE", padding=50)
    section.save(DIRECTORY / "section.png", optimize=True)

    motion = Image.new("RGB", (1800, 1240), BACKGROUND)
    for column, tilt in enumerate((-45, 0, 45)):
        draw_scene(motion, pose(parts, tilt=tilt), (20 + 595 * column, 20, 575, 640),
                   (0, -1, 0), (0, 0, 1), (1, 0, 0), f"TILT {tilt:+d} deg", padding=45)
    for column, pan in enumerate((-90, 90, 180)):
        draw_scene(motion, pose(parts, pan=pan), (20 + 595 * column, 680, 575, 540),
                   *camera((-0.35, -1.0, 0.55)), f"PAN {pan:+d} deg", padding=45)
    motion.save(DIRECTORY / "motion.png", optimize=True)

    layout = Image.new("RGB", (1800, 760), BACKGROUND)
    draw_scene(layout, print_layout(), (20, 20, 1760, 720), *camera((-0.1, -1.0, 1.1)),
               "PRINTED PARTS IN PRINT ORIENTATION", padding=50)
    layout.save(DIRECTORY / "parts.png", optimize=True)


if __name__ == "__main__":
    main()
