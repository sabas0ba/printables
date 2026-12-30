"""Render the STL files into views, sections, a usage image and acoustic plots.

The STL files are stored in their assembled position except the tonearm,
which is stored lying on its side for printing; the assembled tonearm is
rebuilt here from generate.py. usage.png adds a plain box with the largest
supported phone size as a stand-in for the phone; it shows the placement,
not a product shape. acoustics.png plots the design area law against the
areas measured on the solids (verification.json) and the throat resistance
of the one-dimensional model in acoustics.py.
"""

import json
from pathlib import Path
import struct

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

import acoustics  # noqa: E402
import generate  # noqa: E402
import layout as L  # noqa: E402


DIRECTORY = Path(__file__).resolve().parent
LIGHT = np.array([-0.30, 0.55, 0.78])
LIGHT /= np.linalg.norm(LIGHT)
BACKGROUND = "#e9eef0"
INK = "#25333c"
PART_COLORS = {
    "base": (196, 204, 210),
    "divider": (232, 186, 112),
    "deck": (214, 222, 226),
    "hood": (120, 132, 142),
    "platter": (58, 62, 68),
    "tonearm-base": (150, 160, 168),
    "tonearm-arm": (236, 238, 240),
}
PHONE_COLOR = (44, 47, 52)
SCREEN_COLOR = (24, 26, 30)
PHONE = (L.PHONE_MAX_WIDTH, L.PHONE_MAX_LENGTH, L.PHONE_MAX_THICKNESS)
EXPLODE = {"base": 0.0, "divider": 40.0, "deck": 80.0, "hood": 120.0, "platter": 120.0,
           "tonearm-base": 120.0, "tonearm-arm": 120.0}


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


def assembled_arm():
    """The tonearm in its assembled position, tessellated from generate.py."""
    vertices, triangles = generate.make_tonearm_arm().tessellate(0.05, 0.2)
    points = np.array([(v.x, v.y, v.z) for v in vertices])
    tris = points[np.array(triangles)]
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    return tris, normals


def font(size):
    return ImageFont.load_default(size=size)


def with_color(vertices, normals, color):
    return (vertices, normals, np.array(color, dtype=np.float64))


def shifted(part, dz):
    vertices, normals, color = part
    return (vertices + np.array([0.0, 0.0, dz]), normals, color)


def box_part(x0, x1, y0, y1, z0, z1, color):
    corners = np.array([[x, y, z] for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)])
    faces = [(0, 2, 3, 1, (0, 0, -1)), (4, 5, 7, 6, (0, 0, 1)), (0, 1, 5, 4, (0, -1, 0)),
             (2, 6, 7, 3, (0, 1, 0)), (0, 4, 6, 2, (-1, 0, 0)), (1, 3, 7, 5, (1, 0, 0))]
    triangles, normals = [], []
    for a, b, c, d, normal in faces:
        triangles += [[corners[a], corners[b], corners[c]], [corners[a], corners[c], corners[d]]]
        normals += [normal, normal]
    return with_color(np.array(triangles), np.array(normals, dtype=np.float64), color)


def phone_stand_in():
    """Box of the largest supported phone, bottom edge against the hood ceiling."""
    width, length, thickness = PHONE
    x0, x1 = L.PHONE_X - width / 2, L.PHONE_X + width / 2
    y0 = L.phone_edge_y(thickness)
    z0 = L.PHONE_REST_Z
    body = box_part(x0, x1, y0, y0 + length, z0, z0 + thickness - 0.5, PHONE_COLOR)
    screen = box_part(x0 + 2, x1 - 2, y0 + 2, y0 + length - 2, z0 + thickness - 0.5,
                      z0 + thickness, SCREEN_COLOR)
    return [body, screen]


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
    ImageDraw.Draw(image).text((x0 + 22, y0 + 16), label, fill=INK, font=font(21))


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


def draw_section(image, layers, region, label, flip_u=False, padding=50):
    """Draw section segments per part colour, scaled to fit the region."""
    x0, y0, width, height = region
    flat = np.array([p for segments, _ in layers for segment in segments for p in segment])
    if flip_u:
        flat[:, 0] *= -1
    lo, hi = flat.min(axis=0), flat.max(axis=0)
    scale = min((width - 2 * padding) / (hi[0] - lo[0]),
                (height - 2 * padding - 24) / (hi[1] - lo[1]))
    centre = (lo + hi) / 2

    def to_pixel(point):
        u = -point[0] if flip_u else point[0]
        return (x0 + width / 2 + (u - centre[0]) * scale,
                y0 + height / 2 + 12 - (point[1] - centre[1]) * scale)

    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((x0, y0, x0 + width, y0 + height), radius=18, fill="#ffffff")
    for segments, color in layers:
        for a, b in segments:
            draw.line([to_pixel(a), to_pixel(b)], fill=color, width=2)
    draw.text((x0 + 22, y0 + 16), label, fill=INK, font=font(21))
    return to_pixel


def darker(color):
    return tuple(int(c * 0.62) for c in color)


def render_sections(parts, phone):
    """Long section through the throat and a plan section of the upper layer."""
    meshes = {name: part[0] for name, part in parts.items()}
    long_layers = [(section_segments(mesh, 0, L.PHONE_X), darker(PART_COLORS[name]))
                   for name, mesh in meshes.items()]
    long_layers += [(section_segments(part[0], 0, L.PHONE_X), (70, 76, 84)) for part in phone]
    upper_z = (L.DIVIDER_TOP_Z + L.DECK_BOTTOM_Z) / 2
    upper_layers = [(section_segments(meshes["divider"], 2, upper_z),
                     darker(PART_COLORS["divider"]))]
    cross_layers = [(section_segments(meshes[name], 1, 0.0), darker(PART_COLORS[name]))
                    for name in ("base", "divider", "deck", "platter")]
    cross_layers += [(section_segments(part[0], 1, 0.0), (70, 76, 84)) for part in phone]

    canvas = Image.new("RGB", (1600, 1500), BACKGROUND)
    draw_section(canvas, long_layers, (24, 24, 1552, 520),
                 f"LONG SECTION  ·  x = {L.PHONE_X:.0f} mm, FRONT LEFT  ·  "
                 "THROAT, UPPER LAYER, REAR TURN, LOWER LAYER, GRILLE")
    draw_section(canvas, upper_layers, (24, 568, 1552, 440),
                 f"UPPER LAYER  ·  z = {upper_z:.1f} mm, TOP VIEW, FRONT DOWN")
    draw_section(canvas, cross_layers, (24, 1032, 1552, 444),
                 "CROSS SECTION  ·  y = 0 mm, SEEN FROM THE FRONT  ·  "
                 "UPPER CHANNEL, LOWER LAYER WITH FINS")
    canvas.save(DIRECTORY / "sections.png", optimize=True)


def camera(viewer):
    """Screen axes (right, up, toward viewer) for a viewer at the given direction."""
    toward = np.asarray(viewer, dtype=np.float64)
    toward /= np.linalg.norm(toward)
    right = np.array([-toward[1], toward[0], 0.0])
    right /= np.linalg.norm(right)
    return right, np.cross(toward, right), toward


def render_parts(stored):
    """Each part as printed: STL orientation, seen from above at an angle."""
    names = list(stored)
    canvas = Image.new("RGB", (1600, 1040), BACKGROUND)
    view = camera((0.40, -0.60, 0.70))
    cells = [(24, 24, 760, 500), (816, 24, 760, 500),
             (24, 548, 760, 468), (816, 548, 370, 228), (1206, 548, 370, 228),
             (816, 788, 370, 228), (1206, 788, 370, 228)]
    for name, cell in zip(names, cells):
        vertices = stored[name][0]
        size = vertices.reshape(-1, 3).max(axis=0) - vertices.reshape(-1, 3).min(axis=0)
        label = f"{name.upper()}  ·  {size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f}"
        draw_scene(canvas, [stored[name]], cell, *view, label, padding=40)
    canvas.save(DIRECTORY / "parts.png", optimize=True)


def render_acoustics():
    report = json.loads((DIRECTORY / "verification.json").read_text())
    frequencies = acoustics.FREQUENCIES
    horn = acoustics.throat_impedance()
    bare = acoustics.bare_throat_impedance()
    s = np.linspace(0.0, L.HORN_LENGTH, 400)

    # Ignore any matplotlibrc on the host; DejaVu Sans ships with Matplotlib.
    matplotlib.rcdefaults()
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11})
    figure, (left, right) = plt.subplots(1, 2, figsize=(14, 5.2), dpi=110)
    left.plot(s, L.area(s), color="#3a6f8f", label="design S0 exp(m s)")
    rows = report["measured_areas"]
    left.plot([r["s"] for r in rows], [r["measured_mm2"] for r in rows], "o",
              color="#d0703a", label="measured on the solids")
    left.axvline(L.UPPER_LENGTH, color="#888888", linewidth=0.8)
    left.axvline(L.UPPER_LENGTH + L.BEND_LENGTH, color="#888888", linewidth=0.8)
    left.set_yscale("log")
    left.set_xlabel("path length from the throat s [mm]")
    left.set_ylabel("cross-section area [mm²]")
    left.set_title(f"Horn area: throat {L.THROAT_AREA:.0f} mm², mouth {L.MOUTH_AREA:.0f} mm², "
                   f"m = {L.FLARE * 1000:.2f} /m")
    left.legend(loc="upper left")
    left.grid(True, which="both", alpha=0.3)

    right.semilogx(frequencies, horn.real, color="#3a6f8f", label="Re Z, horn")
    right.semilogx(frequencies, horn.imag, color="#3a6f8f", linestyle="--", label="Im Z, horn")
    right.semilogx(frequencies, bare.real, color="#d0703a", label="Re Z, throat without horn")
    summary = report["acoustics"]
    right.axvline(summary["mouth_frequency_hz"], color="#888888", linewidth=0.8)
    right.axvspan(*summary["band_hz"], color="#3a6f8f", alpha=0.06)
    right.set_xlim(frequencies[0], frequencies[-1])
    right.set_ylim(-1.5, 3.0)
    right.set_xlabel("frequency [Hz]")
    right.set_ylabel("throat impedance / (ρc / S0)")
    right.set_title(f"1D model, desk image: mouth limit {summary['mouth_frequency_hz']:.0f} Hz, "
                    f"flare cutoff {summary['flare_cutoff_hz']:.0f} Hz")
    right.legend(loc="upper right")
    right.grid(True, which="both", alpha=0.3)
    figure.tight_layout()
    figure.savefig(DIRECTORY / "acoustics.png", metadata={"Software": None})
    plt.close(figure)


def main():
    stored = {}
    for name in PART_COLORS:
        vertices, normals = read_binary_stl(DIRECTORY / f"{name}.stl")
        stored[name] = with_color(vertices, normals, PART_COLORS[name])
    assembled = dict(stored)
    assembled["tonearm-arm"] = with_color(*assembled_arm(), PART_COLORS["tonearm-arm"])
    parts = list(assembled.values())
    phone = phone_stand_in()
    flat = np.concatenate([p[0] for p in parts]).reshape(-1, 3)
    size = flat.max(axis=0) - flat.min(axis=0)

    oblique = camera((0.42, -0.62, 0.66))
    preview = Image.new("RGB", (1600, 950), BACKGROUND)
    draw_scene(preview, parts, (25, 25, 1550, 900), *oblique,
               f"PHONE TURNTABLE HORN SPEAKER  ·  {size[0]:.0f} x {size[1]:.0f} x "
               f"{size[2]:.0f} mm", padding=90)
    preview.save(DIRECTORY / "preview.png", optimize=True)

    usage = Image.new("RGB", (1600, 1100), BACKGROUND)
    scene = parts + phone
    draw_scene(usage, scene, (24, 24, 1552, 640), *oblique,
               "IN USE  ·  PHONE FACE UP, BOTTOM EDGE INTO THE HOOD")
    draw_scene(usage, scene, (24, 688, 764, 388), (1, 0, 0), (0, 1, 0), (0, 0, 1),
               "IN USE  ·  TOP")
    draw_scene(usage, scene, (812, 688, 764, 388), (1, 0, 0), (0, 0, 1), (0, -1, 0),
               "IN USE  ·  FRONT, GRILLE")
    usage.save(DIRECTORY / "usage.png", optimize=True)

    exploded = [shifted(assembled[name], EXPLODE[name]) for name in assembled]
    views = Image.new("RGB", (1600, 1000), BACKGROUND)
    draw_scene(views, exploded, (24, 24, 1552, 952), *camera((0.40, -0.65, 0.45)),
               "ASSEMBLY  ·  BASE, DIVIDER, DECK, HOOD, PLATTER, TONEARM", padding=70)
    views.save(DIRECTORY / "views.png", optimize=True)

    render_sections(assembled, phone)
    render_parts(stored)
    render_acoustics()


if __name__ == "__main__":
    main()
