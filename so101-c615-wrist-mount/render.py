"""Render mount.stl and clip.stl into views and an assembled preview.

The STLs are stored in their print orientation (see generate.py); the
preview turns them back into the gripper frame. usage.png, which shows the
parts on the SO-101 gripper with the camera envelope, is written by check.py
because it needs the upstream meshes.
"""

from pathlib import Path
import struct

import math

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import generate as g


DIRECTORY = Path(__file__).resolve().parent
LIGHT = np.array([-0.30, 0.55, 0.78])
LIGHT /= np.linalg.norm(LIGHT)
PART_COLOR = (213, 227, 231)
CLIP_COLOR = (150, 190, 230)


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


def mount_in_gripper(vertices):
    """Inverse of generate.mount_to_print."""
    return np.stack([vertices[..., 2] + g.band_back(), vertices[..., 0], vertices[..., 1]],
                    axis=-1)


def clip_in_gripper(vertices):
    """Inverse of generate.clip_to_print, then the holder frame to the gripper frame."""
    x = g.A + g.CLIP_PLATE - vertices[..., 2]
    y = -vertices[..., 0]
    z = vertices[..., 1]
    t = math.radians(g.TILT)
    return np.stack([g.CENTER[0] + x,
                     g.CENTER[1] - y * math.sin(t) + z * math.cos(t),
                     g.CENTER[2] - y * math.cos(t) - z * math.sin(t)], axis=-1)


def flat_normals(triangles):
    n = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)


def main():
    vertices, normals = read_binary_stl(DIRECTORY / "mount.stl")
    clip_vertices, clip_normals = read_binary_stl(DIRECTORY / "clip.stl")
    mount = [with_color(vertices, normals, PART_COLOR)]
    clip = [with_color(clip_vertices, clip_normals, CLIP_COLOR)]
    flat = vertices.reshape(-1, 3)
    size = flat.max(axis=0) - flat.min(axis=0)
    clip_size = np.ptp(clip_vertices.reshape(-1, 3), axis=0)

    views = Image.new("RGB", (1600, 1010), "#e9eef0")
    draw_scene(views, mount, (24, 24, 760, 470), (1, 0, 0), (0, 1, 0), (0, 0, 1),
               f"MOUNT TOP (PRINT)  ·  {size[0]:.0f} x {size[1]:.0f} mm")
    draw_scene(views, mount, (816, 24, 760, 470), (1, 0, 0), (0, 0, 1), (0, -1, 0),
               f"MOUNT FRONT (PRINT)  ·  {size[0]:.0f} x {size[2]:.0f} mm")
    draw_scene(views, mount, (24, 518, 760, 468), *camera((-0.55, -0.45, 0.70)),
               "MOUNT  ·  BAND, PEGS AND CAMERA WINDOW")
    draw_scene(views, clip, (816, 518, 760, 468), *camera((0.55, -0.60, 0.60)),
               f"END CLIP (PRINT)  ·  {clip_size[0]:.0f} x {clip_size[1]:.0f} x "
               f"{clip_size[2]:.0f} mm")
    views.save(DIRECTORY / "views.png", optimize=True)

    assembled_mount = mount_in_gripper(vertices)
    assembled_clip = clip_in_gripper(clip_vertices)
    assembly = [with_color(assembled_mount, flat_normals(assembled_mount), PART_COLOR),
                with_color(assembled_clip, flat_normals(assembled_clip), CLIP_COLOR)]
    preview = Image.new("RGB", (1600, 950), "#e9eef0")
    draw_scene(preview, assembly, (25, 25, 1550, 900), *camera((0.55, -0.40, -0.73)),
               "SO-101 C615 WRIST HOLDER  ·  FOLDED CAMERA, SNAP-ON END CLIP", padding=90)
    preview.save(DIRECTORY / "preview.png", optimize=True)


if __name__ == "__main__":
    main()
