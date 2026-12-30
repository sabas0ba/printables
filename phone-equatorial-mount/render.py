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
CARRIER, SHAFT_COLOR = (150, 168, 178), (92, 146, 176)
COLORS = {"base": FIXED, "polar-head": (180, 196, 204), "arm": POLAR, "arm bolts": CLAMP,
          "dec-head": POLAR, "polar spindle": SHAFT_COLOR, "dec spindle": (222, 150, 70),
          "cradle": DEC, "ledges": CLAMP, "ledge bolts": FIXED, "jaw-left": CLAMP,
          "jaw-right": CLAMP, "screw": FIXED, "knob": CLAMP, "phone": DARK, "screen": SCREEN,
          "camera": LENS, "wires": (200, 60, 60), "XT30 cable": (60, 60, 66), "hand screws": CLAMP,
          "azimuth plate": CARRIER, "CoreS3": DEVICE, "display": SCREEN, "core-stand": CARRIER,
          "core-holder": POLAR, "stand bolts": CLAMP, "hinge bolts": CLAMP}
BY_WORD = {"worm": WORM, "coupler": CLAMP, "bushing": (200, 80, 70), "carrier": CARRIER, "cap": DEC, "clamp": FIXED,
           "bolts": CLAMP, "motor": DEVICE, "plug": (150, 134, 110)}


def color_of(name):
    if name == "lead":
        name = "wires"
    if name in COLORS:
        return COLORS[name]
    return next(color for word, color in BY_WORD.items() if word in name)


def mesh(shape, name=""):
    """Triangles and outward normals of a shape; twisted surfaces are drawn coarser."""
    twisted = any(word in name for word in ("worm", "spindle", "screw", "bolt", "jaw", "ledge", "wires", "lead", "cable", "head", "adjuster"))
    vertices, triangles = g.shape_of(shape).tessellate(*((0.1, 0.5) if "hand" in name else (0.3, 1.0) if twisted else (0.15, 0.4)))
    corners = np.array([v.toTuple() for v in vertices])[np.array(triangles)]
    normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    length = np.linalg.norm(normals, axis=1)
    keep = length > 1e-12
    return corners[keep], normals[keep] / length[keep, None]


def font(size):
    return ImageFont.load_default(size=size)


def with_color(vertices, normals, color):
    return (vertices, normals, np.array(color, dtype=np.float64))


def draw_scene(image, parts, region, u, v, depth, label, padding=60, closeup=None):
    """Z-buffered flat shading with a colour per part; closeup is (centre point, width in mm)."""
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
    middle = (lo + hi) / 2
    if closeup:
        middle = np.array([np.dot(closeup[0], u), np.dot(closeup[0], v)])
        scale = width / closeup[1]
    left, right, top, bottom = ((x0 + 16, x0 + width - 16, y0 + 52, y0 + height - 16) if closeup
                                else (x0, x0 + width, y0, y0 + height))
    points = (projected - middle) * scale
    points[..., 0] += x0 + width / 2
    points[..., 1] = y0 + height / 2 - points[..., 1] + 12
    depths = vertices @ depth

    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((x0, y0, x0 + width, y0 + height), radius=18, fill="#ffffff")
    z_buffer = np.full((image.height, image.width), -np.inf)
    pixels = np.asarray(image).copy()
    for triangle, triangle_depth, normal, color in zip(points, depths, normals, colors):
        min_x = max(left, int(np.floor(triangle[:, 0].min())))
        max_x = min(right - 1, int(np.ceil(triangle[:, 0].max())))
        min_y = max(top, int(np.floor(triangle[:, 1].min())))
        max_y = min(bottom - 1, int(np.ceil(triangle[:, 1].max())))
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


def tube(points, radius):
    """Cable drawn as a chain of short cylinders."""
    parts = []
    for a, b in zip(points[:-1], points[1:]):
        a, b = np.array(a, float), np.array(b, float)
        parts.append(cq.Workplane().add(cq.Solid.makeCylinder(
            radius, float(np.linalg.norm(b - a)), cq.Vector(*a), cq.Vector(*(b - a)))))
        parts.append(cq.Workplane("XY").sphere(radius).translate(tuple(b)))
    return check.compound(parts)


def cable_parts():
    """Suggested routes at hour angle 0 and latitude 35 degrees."""
    def center(shape):
        return g.shape_of(shape).Center().toTuple()

    def dot(x, y, z):
        return g.box((x - 0.1, x + 0.1), (y - 0.1, y + 0.1), (z - 0.1, z + 0.1))

    top = g.AXIAL_PLAY + g.ARM_THICKNESS - 5.2
    # Along the outside of the declination carrier to the plug of Roller485.
    back = g.CARRIER_Y - g.WIRES / 2
    outer = g.corner_plane("roller485") - g.MOTOR_CORNER + 6.5
    along = [center(g.dec_place(dot(*p))) for p in (
        (outer, -g.CENTRE, g.WHEEL_Z - 42), (outer, -g.CENTRE, g.WHEEL_Z - 52), (outer + 4, back - 2, g.WHEEL_Z - 46),
        (g.TIE_X[0], back, g.TIE_Z), (g.TIE_X[1], back, g.TIE_Z))]
    turning = tube([*along, (g.DEC_X + 14, 33, 22), (30, 32, 12), (0, 26, top), (0, 8, top), (0, 0, top - 3),
                    (0, 0, -62)], g.WIRES / 2)
    hinge = center(g.world(dot(0, 0, -62), 35.0))
    eye = (-g.TOWER[0] + (g.EYE[0] - 2) / 2, g.TOWER_EYE_Y, g.HINGE_Z - 76 + g.EYE[0] + g.EYE[3])
    terminal = center(g.stack_frame(dot(-27, 22, 34)))
    fixed = tube([hinge, (-16, 6, eye[2] + 12), eye, (eye[0], g.TOWER_EYE_Y, eye[2] - 20), (eye[0], 0, 50),
                  (terminal[0] - 14, terminal[1] + 14, terminal[2] - 8), (terminal[0] - 14, terminal[1], terminal[2]), terminal],
                 g.WIRES / 2)
    socket = center(g.stack_frame(dot(-9, 22, 54)))
    bottom = g.corner_plane("rollercan-lite") - g.MOTOR_CORNER
    end = center(g.world(dot(bottom + 6.5, -g.CENTRE, g.WHEEL_Z - 20), 35.0))
    middle = tuple((a + b) / 2 + d for a, b, d in zip(socket, end, (-8, -10, -4)))
    return turning, fixed, tube([socket, (socket[0], socket[1], socket[2] + 14), middle, end], 3.0)


def print_layout():
    """One of each printed part in its print orientation, in rows."""
    rows = (("azimuth-plate", "base"), ("polar-head", "dec-head", "carrier-rollercan-lite", "carrier-roller485", "arm"),
            ("cradle", "spindle", "core-holder", "core-stand", "bearing-cap"),
            ("motor-clamp", "worm", "coupler-rollercan-lite", "coupler-roller485", "ledge", "jaw-right", "jaw-left",
             "bushing", "adjuster", "knob", "screw", "bolt"))
    if sorted(n for row in rows for n in row) != sorted(g.PARTS):
        raise ValueError("the layout must show every printed part once")
    colors = {"spindle": SHAFT_COLOR, "ledge": CLAMP, "bolt": CLAMP, "adjuster": CLAMP, "azimuth-plate": CARRIER}
    parts, x = [], 0.0
    for row in rows:
        y, widest = 0.0, 0.0
        column = 0.0
        for name in row:
            vertices, normals = mesh(g.printed(name), name)
            low, high = vertices.min(axis=(0, 1)), vertices.max(axis=(0, 1))
            if name in row[7:] and column == 0.0:      # small parts in a second column
                column, y = widest + 8, 0.0
            shift = np.array([x + column - low[0], -y - high[1], 0.0])
            parts.append(with_color(vertices + shift, normals, colors.get(name) or color_of(name)))
            y += high[1] - low[1] + 10
            if column == 0.0:
                widest = max(widest, high[0] - low[0])
            else:
                widest = max(widest, column + high[0] - low[0])
        x += widest + 16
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
    wires, lead, power = cable_parts()
    scene["turning"]["wires"] = wires
    scene["world"] = {"lead": lead, "XT30 cable": power, **check.control(), "hinge bolts": check.hinge_bolts(35.0),
                      "base": g.base(), "azimuth plate": g.azimuth_plate(),
                      "hand screws": check.compound([hand, *sides]),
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
    names = ("polar carrier", "polar worm", "polar motor", "polar coupler", "polar clamp", "polar bushing")
    inside = [meshes["fixed"][n] for n in names] + [meshes["turning"]["polar spindle"]]
    draw_scene(drive, inside, (20, 20, 770, 720), *camera((0.45, 0.8, -0.8)),
               "WORM DRIVE, 60 : 1  ·  CARRIER WITH THE ECCENTRIC BUSHING", padding=50)
    whole = [meshes["fixed"][n] for n in (*names, "polar-head", "polar cap", "polar bolts")]
    draw_scene(drive, whole + [meshes["turning"]["polar spindle"]], (810, 20, 770, 720), *camera((0.5, 0.9, 0.7)),
               "SHAFT IN THE V BLOCK UNDER ITS CAP", padding=50)
    drive.save(DIRECTORY / "drive.png", optimize=True)

    guides = Image.new("RGB", (1800, 1850), BACKGROUND)
    everything = pose(meshes, hour=0, dec=30)
    draw_scene(guides, everything, (20, 20, 870, 590), *camera((-1.0, -0.45, 0.35)),
               "WIRES THROUGH THE POLAR SHAFT", padding=40)
    head = [meshes["fixed"][n] for n in ("polar-head", "polar cap", "polar bolts")] + [
        *(meshes["turning"][n] for n in ("arm", "dec-head", "dec carrier", "dec motor", "dec plug", "dec clamp", "wires"))]
    draw_scene(guides, head, (910, 20, 870, 590), *camera((-0.35, 0.8, 0.75)),
               "HOUR SCALE AND POINTER", closeup=((-7, 27, 0), 85))
    joint = [meshes["turning"][n] for n in ("dec-head", "dec cap")] + [turn(meshes["pointing"][n], "x", -30, (0, 0, g.DEC_Z), (0, 0, g.DEC_Z))
                                              for n in ("cradle", "ledges")]
    draw_scene(guides, joint, (20, 630, 870, 590), *camera((-0.75, -0.25, 1.0)),
               "DECLINATION SCALE AT +30 deg  ·  PHONE LENGTH MARKS",
               closeup=((g.DEC_X - 42, 0, g.DEC_Z + 12), 150))
    ground = [meshes["world"][n] for n in ("azimuth plate", "base", "hand screws")]
    core = [meshes["world"][n] for n in ("CoreS3", "display", "core-stand", "core-holder", "stand bolts", "lead", "XT30 cable")]
    draw_scene(guides, ground + core, (910, 630, 870, 590), *camera((-0.9, -0.6, 0.6)),
               "ADJUSTABLE HOLDER OF CoreS3  ·  CABLE EYES", padding=40)
    draw_scene(guides, ground, (20, 1240, 870, 590), *camera((0.1, -0.75, 1.0)),
               "AZIMUTH SCALE", closeup=((0, g.AZIMUTH_SCREW[0] - 5, 2), 60))
    draw_scene(guides, head, (910, 1240, 870, 590), *camera((-0.75, 0.6, 0.35)),
               "WIRES IN THE ARM AND ALONG THE DECLINATION DRIVE", padding=40)
    guides.save(DIRECTORY / "guides.png", optimize=True)

    layout = Image.new("RGB", (1800, 1240), BACKGROUND)
    draw_scene(layout, print_layout(), (20, 20, 1760, 1200), *camera((-0.1, -1.0, 1.1)),
               "PRINTED PARTS IN PRINT ORIENTATION", padding=50)
    layout.save(DIRECTORY / "parts.png", optimize=True)


if __name__ == "__main__":
    main()
