"""build.py が書いた STL と外形から確認画像 (output/views.png, pins.png, preview.png, usage.png) を作る。

usage.png は SO-ARM100 の mesh (reference.toml) を使う。build.py の後に、同じ環境で実行する。
"""
import json

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from common import OUT, WORK, Arm, fetch, flat_normals, from_print, to_gripper_points, triangles

LIGHT = np.array([-0.30, 0.55, 0.78]) / np.linalg.norm([-0.30, 0.55, 0.78])
PART = (213, 227, 231)
MOUNT = (226, 112, 48)
CAMERA = (58, 60, 66)
GRIPPER = (232, 232, 226)
ARM = (70, 74, 80)
WRIST = (190, 190, 184)


def part(tris, color):
    return tris, flat_normals(tris), np.array(color, dtype=float)


def draw_scene(image, parts, region, u, v, depth, label, padding=60):
    """z バッファで、部品ごとの色の平面陰影を描く。"""
    x0, y0, width, height = region
    u, v, depth = (np.asarray(a, dtype=float) / np.linalg.norm(a) for a in (u, v, depth))
    vertices = np.concatenate([p[0] for p in parts])
    normals = np.concatenate([p[1] for p in parts])
    colors = np.concatenate([np.tile(p[2], (len(p[0]), 1)) for p in parts])
    projected = np.stack([vertices @ u, vertices @ v], axis=-1)
    lo, hi = projected.min(axis=(0, 1)), projected.max(axis=(0, 1))
    scale = min((width - 2 * padding) / (hi[0] - lo[0]), (height - 2 * padding - 24) / (hi[1] - lo[1]))
    points = (projected - (lo + hi) / 2) * scale
    points[..., 0] += x0 + width / 2
    points[..., 1] = y0 + height / 2 - points[..., 1] + 12
    depths = vertices @ depth
    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((x0, y0, x0 + width, y0 + height), radius=18, fill="#ffffff")
    z_buffer = np.full((image.height, image.width), -np.inf)
    pixels = np.asarray(image).copy()
    for tri, tri_depth, normal, color in zip(points, depths, normals, colors):
        min_x, max_x = max(x0, int(np.floor(tri[:, 0].min()))), min(x0 + width - 1, int(np.ceil(tri[:, 0].max())))
        min_y, max_y = max(y0, int(np.floor(tri[:, 1].min()))), min(y0 + height - 1, int(np.ceil(tri[:, 1].max())))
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
        z = wa * tri_depth[0] + wb * tri_depth[1] + wc * tri_depth[2]
        current = z_buffer[min_y:max_y + 1, min_x:max_x + 1]
        visible = (wa >= 0) & (wb >= 0) & (wc >= 0) & (z > current)
        if not np.any(visible):
            continue
        brightness = float(np.clip(0.68 + 0.28 * abs(np.dot(normal, LIGHT)), 0.39, 0.96))
        current[visible] = z[visible]
        pixels[min_y:max_y + 1, min_x:max_x + 1][visible] = (color * brightness).astype(np.uint8)
    image.paste(Image.fromarray(pixels))
    ImageDraw.Draw(image).text((x0 + 22, y0 + 16), label, fill="#25333c", font=ImageFont.load_default(size=21))


def viewer(direction):
    """視線の向き direction から見た画面の軸 (右, 上, 手前)。"""
    toward = np.asarray(direction, dtype=float) / np.linalg.norm(direction)
    right = np.array([-toward[1], toward[0], 0.0])
    right /= np.linalg.norm(right)
    return right, np.cross(toward, right), toward


def main():
    report = json.loads((OUT / "validation.json").read_text(encoding="utf-8"))
    printed = triangles(OUT / "mount.stl")
    size = printed.reshape(-1, 3).max(axis=0) - printed.reshape(-1, 3).min(axis=0)
    mount = from_print(printed, report["mount"]["print_z_shift_mm"])
    camera_local = np.load(WORK / "scenes" / "camera_local.npy")
    holder_local = np.load(WORK / "scenes" / "holder_local.npy")
    camera = to_gripper_points(camera_local)
    pins_local = [np.load(WORK / "scenes" / f"pin_{n}_local.npy") for n in ("a", "b")]
    pins = np.concatenate([to_gripper_points(p) for p in pins_local])

    views = Image.new("RGB", (1600, 1010), "#e9eef0")
    flat = [part(printed, PART)]
    draw_scene(views, flat, (24, 24, 760, 470), (1, 0, 0), (0, 1, 0), (0, 0, 1),
               f"PRINT  ·  TOP  ·  {size[0]:.0f} x {size[1]:.0f} mm")
    draw_scene(views, flat, (816, 24, 760, 470), (0, 1, 0), (0, 0, 1), (1, 0, 0),
               f"PRINT  ·  SIDE  ·  {size[1]:.0f} x {size[2]:.0f} mm")
    draw_scene(views, [part(mount, PART)], (24, 518, 760, 468), *viewer((-0.55, -0.45, 0.70)),
               "BAND, BACK SPRING AND PEGS")
    draw_scene(views, [part(holder_local, PART), *(part(p, MOUNT) for p in pins_local), part(camera_local, CAMERA)],
               (816, 518, 760, 468),
               *viewer((0.75, -0.55, -0.35)), "HOLDER FROM BEHIND  ·  SPRINGS AND PIN TIPS")
    views.save(OUT / "views.png", optimize=True)

    pin_view = Image.new("RGB", (1600, 520), "#e9eef0")
    for i, n in enumerate(("a", "b")):
        printed_pin = triangles(OUT / f"pin_{n}.stl")
        draw_scene(pin_view, [part(printed_pin, MOUNT)], (24 + i * 792, 24, 760, 472), *viewer((0.45, -0.55, 0.70)),
                   f"PIN {n.upper()}  ·  PRINT ORIENTATION")
    pin_view.save(OUT / "pins.png", optimize=True)

    preview = Image.new("RGB", (1600, 950), "#e9eef0")
    draw_scene(preview, [part(mount, PART), part(pins, MOUNT), part(camera, CAMERA)], (25, 25, 1550, 900),
               *viewer((0.55, -0.40, -0.73)), "SO-101 C615 WRIST HOLDER  ·  MOUNT AND 2 PINS, NO HARDWARE", padding=90)
    preview.save(OUT / "preview.png", optimize=True)

    fetch()
    arm = Arm()
    gripper = arm.triangles("gripper", np.eye(4))
    scene = [part(t, GRIPPER if name == "wrist_roll_follower_so101_v1" else ARM) for name, t in gripper]
    scene += [part(t, GRIPPER) for _, t in arm.triangles("moving_jaw_so101_v1", arm.jaw(0.3))]
    scene += [part(t, WRIST) for _, t in arm.triangles("wrist", arm.gripper_from_wrist(0.0))]
    scene += [part(mount, MOUNT), part(pins, MOUNT), part(camera, CAMERA)]
    usage = Image.new("RGB", (1600, 1000), "#e9eef0")
    draw_scene(usage, scene, (24, 24, 900, 952), *viewer((0.75, 0.80, 0.35)), "ON THE GRIPPER")
    draw_scene(usage, scene, (948, 24, 628, 952), (0, 1, 0), (0, 0, 1), (1, 0, 0), "SIDE  ·  FINGERS DOWN")
    usage.save(OUT / "usage.png", optimize=True)


if __name__ == "__main__":
    main()
