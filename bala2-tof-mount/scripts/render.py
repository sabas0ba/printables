"""build.py が出力した STL から確認画像 (output/preview.png, output/parts.png) を作る。"""
import json

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from build import (BEAM_HALF_ANGLE, OUT, TILTS, WINDOW_RADIUS, layout, parameter, scene,
                   servo_cable_route, tilt_points, triangles, window)

BG = "#f3f5f7"
GROVE, SERVO_CABLE = "#c0392b", "#e67e22"
COLORS = {"printed": "#527387", "servo_model": "#3d3d44", "sensors": "#d6a557", "robot": "#b9c0c7"}
SCENE = ("robot", "printed", "servo_model", "sensors")


def load(name, tilt=0):
    return scene(name, 0 if name == "robot" else tilt)


def printed_part(name):
    tris = triangles(OUT / f"{name}.stl").copy()
    report = json.loads((OUT / "validation.json").read_text())
    tris[:, :, 2] -= report[name]["print_z_shift_mm"]
    return tris


def shaded(tris, color, alpha=1.0):
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    norms = np.maximum(np.linalg.norm(normals, axis=1), 1e-9)
    shade = .62 + .38 * np.abs(normals @ np.array([.35, -.55, .75])) / norms
    rgb = np.array(matplotlib.colors.to_rgb(color))
    return np.column_stack([shade[:, None] * rgb, np.full(len(shade), alpha)])


def cable_path(lay, tilt):
    """前側の Grove ケーブルの中心線 (プラグから壁の後面を通り、アーム前面まで)。"""
    x, axis_y, z = lay["fin_x"][1] + parameter("cable_r"), lay["axis_y"], lay["axis_z"]
    plug_z = z - parameter("win_h") + parameter("s_thk") - parameter("plug_h") / 2
    plug_end = lay["sensor_back_y"] - parameter("plug_out")
    behind = axis_y + parameter("wall_y0") - parameter("cable_r")
    moving = np.array([[0, plug_end, plug_z],
                       [0, plug_end - 2.5, z],
                       [parameter("wall_x0") - 3, behind, z],
                       [x - 2, behind, z],
                       [x, behind - 2, z]])
    fixed = np.array([[x, axis_y, z], [x, parameter("arm_face_y"), z]])
    return np.concatenate([tilt_points(moving, tilt, lay), fixed])


def draw_3d(ax, items, elev, azim, title, zoom=1.0, lines=()):
    tris = [t for t, _ in items]
    colors = [c for _, c in items]
    ax.add_collection3d(Poly3DCollection(np.concatenate(tris), facecolors=np.concatenate(colors),
                                         linewidth=0, antialiased=False))
    p = np.concatenate(tris).reshape(-1, 3)
    low, high = p.min(axis=0) - 2, p.max(axis=0) + 2
    for line, color in lines:
        ax.plot(line[:, 0], line[:, 1], line[:, 2], color=color, lw=2.2)
    ax.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), zlim=(low[2], high[2]))
    ax.set_box_aspect(high - low, zoom=zoom)
    ax.set_proj_type("ortho")
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    ax.set_facecolor(BG)
    ax.set_title(title, fontsize=12)


def side_view(ax, tilt, lay):
    """右 (+x) から見た外形と、前後の視野 (25°) の範囲、前側の Grove ケーブル。床は z = 0。"""
    for name in SCENE:
        t = load(name, tilt)
        area = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])[:, 0]
        for tri in t[np.abs(area) > 1e-9]:
            ax.fill(tri[:, 1], tri[:, 2], color=COLORS[name], lw=0,
                    alpha=.6 if name == "robot" else 1.0)
    tan = np.tan(np.radians(BEAM_HALF_ANGLE))
    for side in (1, -1):
        center, normal = window(lay, tilt)
        center = center * [1, side, 1]
        normal = normal * [1, side, 1]
        perp = np.array([0, -normal[2], normal[1]])
        for sign in (1, -1):
            start = center + sign * WINDOW_RADIUS * perp
            direction = normal + sign * tan * perp
            far = 200 / np.linalg.norm(direction)
            if direction[2] < 0:
                far = min(far, -start[2] / direction[2])
            end = start + far * direction
            ax.plot([start[1], end[1]], [start[2], end[2]], color="#b5852f", lw=.8)
    cable = cable_path(lay, tilt)
    ax.plot(cable[:, 1], cable[:, 2], color=GROVE, lw=1.6)
    servo_cable = servo_cable_route(lay, 1)
    ax.plot(servo_cable[:, 1], servo_cable[:, 2], color=SERVO_CABLE, lw=1.6)
    ax.axhline(0, color="#596673", lw=1)
    ax.set_xlim(-170, 170)
    ax.set_ylim(-5, 110)
    ax.set_aspect("equal")
    ax.set_facecolor(BG)
    ax.tick_params(labelsize=8)
    ax.grid(color="white", lw=.8)
    ax.set_title(f"SIDE (RIGHT), TILT {tilt:+d} deg, FIELD OF VIEW 25 deg (mm)", fontsize=11)


def main():
    lay = layout()
    fig = plt.figure(figsize=(15, 11), facecolor=BG)
    fig.suptitle("BALA2 FIRE / UNIT MINI TOF-90 (VL53L0X) x2 TILT MOUNT", fontsize=21, fontweight="bold",
                 y=.975)
    grid = fig.add_gridspec(3, 2, height_ratios=[1.3, 1, 1])
    items = [(load(n), shaded(load(n), COLORS[n], .55 if n == "robot" else 1.0)) for n in SCENE]
    draw_3d(fig.add_subplot(grid[0, 0], projection="3d"), items, 22, -58,
            "ASSEMBLY, TILT 0 (ROBOT = ESTIMATED ENVELOPE)", 1.25)
    front = [(t[t[:, :, 1].min(axis=1) > 20], None) for t, _ in items[1:]]
    front = [(t, shaded(t, COLORS[n])) for (t, _), n in zip(front, SCENE[1:])]
    draw_3d(fig.add_subplot(grid[0, 1], projection="3d"), front, 25, -40,
            "FRONT UNIT FROM BEHIND-RIGHT (CABLES: RED GROVE, ORANGE SERVO)", 1.0,
            [(cable_path(lay, 0), GROVE), (servo_cable_route(lay, 1), SERVO_CABLE)])
    for index, tilt in enumerate(sorted(TILTS, reverse=True)):
        side_view(fig.add_subplot(grid[1 + index // 2, index % 2]), tilt, lay)
    ax = fig.add_subplot(grid[2, 1])
    ax.set_axis_off()
    ax.set_facecolor(BG)
    report = json.loads((OUT / "validation.json").read_text())["assembly_checks"]
    sweep = report["tilt_range"]
    lines = [
        f"Tilt range with {sweep['margin_mm']} mm clearance: up {sweep['up_deg']} deg, "
        f"down {sweep['down_deg']} deg",
        f"Body tilt until a part touches the floor: forward {report['forward_tilt_to_ground_deg']} deg, "
        f"backward {report['backward_tilt_to_ground_deg']} deg",
        f"Sensor front at y = {report['layout_mm']['front_y']} mm (axle = 0)",
        "Blue: printed parts.  Dark: servo body (official size) and wheel (official drawing).",
        "Gold: sensor and Grove plug (plug estimated).  Gray: BALA2 Fire estimated from photos.",
        "Red: Grove cable, tied on the tilt axis. Route from the arm face to the port: not designed.",
        "Orange: assumed servo cable route from the exit (scaled from the drawing) to the fin root.",
    ]
    ax.text(0, .9, "\n".join(lines), fontsize=11, va="top", color="#2f3b45", linespacing=1.8)
    fig.subplots_adjust(left=.04, right=.98, top=.93, bottom=.03, wspace=.08, hspace=.18)
    fig.savefig(OUT / "preview.png", dpi=100, facecolor=BG)

    fig = plt.figure(figsize=(22, 5), facecolor=BG)
    fig.suptitle("PRINTED PARTS (PRINT AS SHOWN, Z UP, NO SUPPORTS)", fontsize=18,
                 fontweight="bold", y=.97)
    names = [("bracket", "BRACKET x2"), ("sensor_arm", "SENSOR ARM x2"),
             ("servo_holder", "SERVO HOLDER x2"),
             ("pin", "SPLIT PIN x18 (LYING ON ITS FLAT)"),
             ("coupon", "PIN HOLE COUPON 4.8 / 4.9 / 5.0 / 5.1")]
    for index, (name, title) in enumerate(names):
        t = printed_part(name)
        draw_3d(fig.add_subplot(1, len(names), index + 1, projection="3d"),
                [(t, shaded(t, COLORS["printed"]))], 28, -55, title)
    fig.subplots_adjust(left=.02, right=.98, top=.85, bottom=.03, wspace=.05)
    fig.savefig(OUT / "parts.png", dpi=110, facecolor=BG)


if __name__ == "__main__":
    main()
