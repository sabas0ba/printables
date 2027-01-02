"""build.py が出力した STL から確認画像 (output/preview.png, output/parts.png) を作る。"""
import json
import math

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from common import OUT, SCENES, scene, triangles
import params as P

BG = "#f3f5f7"
COLORS = {"robot": "#b9c0c7", "holders": "#527387", "sensors": "#d6a557", "cables": "#2e9e48"}


def shaded(tris, color, alpha=1.0):
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    norms = np.maximum(np.linalg.norm(normals, axis=1), 1e-9)
    shade = .62 + .38 * np.abs(normals @ np.array([.35, -.55, .75])) / norms
    rgb = np.array(matplotlib.colors.to_rgb(color))
    return np.column_stack([shade[:, None] * rgb, np.full(len(shade), alpha)])


def draw_3d(ax, items, elev, azim, title, zoom=1.0):
    ax.add_collection3d(Poly3DCollection(np.concatenate([t for t, _ in items]),
                                         facecolors=np.concatenate([c for _, c in items]),
                                         linewidth=0, antialiased=False))
    p = np.concatenate([t for t, _ in items]).reshape(-1, 3)
    low, high = p.min(axis=0) - 2, p.max(axis=0) + 2
    ax.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), zlim=(low[2], high[2]))
    ax.set_box_aspect(high - low, zoom=zoom)
    ax.set_proj_type("ortho")
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    ax.set_facecolor(BG)
    ax.set_title(title, fontsize=12)


def side_view(ax):
    """右 (+x) から見た外形と、前後の視野 (25°) の範囲。床は z = 0。"""
    for name in SCENES:
        t = scene(name)
        area = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])[:, 0]
        for tri in t[np.abs(area) > 1e-9]:
            ax.fill(tri[:, 1], tri[:, 2], color=COLORS[name], lw=0, alpha=.6 if name == "robot" else 1.0)
    tan = math.tan(math.radians(P.BEAM_HALF_ANGLE))
    for side in (1, -1):
        for sign in (1, -1):
            z0 = P.WINDOW_Z + sign * P.WINDOW_RADIUS
            length = 200 if sign > 0 else z0 / tan
            ax.plot([side * P.SENSOR_FRONT_Y, side * (P.SENSOR_FRONT_Y + length)], [z0, z0 + sign * tan * length],
                    color="#b5852f", lw=.8)
    ax.axhline(0, color="#596673", lw=1)
    ax.set_xlim(-240, 240)
    ax.set_ylim(-5, 90)
    ax.set_aspect("equal")
    ax.set_facecolor(BG)
    ax.tick_params(labelsize=8)
    ax.grid(color="white", lw=.8)
    ax.set_title("SIDE (RIGHT), FIELD OF VIEW 25 deg (mm)", fontsize=11)


def main():
    report = json.loads((OUT / "validation.json").read_text())
    checks = report["assembly_checks"]
    fig = plt.figure(figsize=(15, 12.5), facecolor=BG)
    fig.suptitle("BALA2 FIRE / UNIT MINI TOF-90 (VL53L0X) x2 FIXED MOUNT", fontsize=20, fontweight="bold", y=.985)
    grid = fig.add_gridspec(3, 2, height_ratios=[1.4, .75, .6])
    items = [(scene(n), shaded(scene(n), COLORS[n], .55 if n == "robot" else 1.0)) for n in SCENES]
    draw_3d(fig.add_subplot(grid[0, 0], projection="3d"), items, 22, -58,
            "ASSEMBLY (ROBOT = ESTIMATED ENVELOPE)", 1.25)
    front = [(t[t[:, :, 1].min(axis=1) > 20], None) for t, _ in items[1:]]
    front = [(t, shaded(t, COLORS[n])) for (t, _), n in zip(front, SCENES[1:])]
    draw_3d(fig.add_subplot(grid[0, 1], projection="3d"), front, 25, -40, "FRONT UNIT FROM BEHIND-RIGHT", 1.0)
    side_view(fig.add_subplot(grid[1, :]))
    ax = fig.add_subplot(grid[2, :])
    ax.set_axis_off()
    cable = checks["grove_cable"]
    tilt = checks["body_tilt_to_ground_deg"]
    lines = [
        f"Sensor window at z = {P.WINDOW_Z} mm, facing straight ahead; front face at y = {P.SENSOR_FRONT_Y:g} mm",
        f"Field of view clear of both units and the robot; floor enters at {checks['floor_in_view_from_window_mm']} mm",
        f"Body tilt until a unit touches the floor: {tilt['forward']} deg (robot alone {tilt['robot_without_units']} deg)",
        f"Grove cable: bend radius {cable['bend_radius_mm']:g} mm (5 x {cable['diameter_mm']} mm, diameter estimated), "
        f"min clearance {cable['min_clearance_mm']} mm",
        f"Cable shown up to z = {cable['top_z']:g} mm; the route to the port is not designed yet.",
        "Blue: printed holder.  Gold: sensor and Grove plug.  Green: Grove cable.  Gray: BALA2 Fire (estimated).",
    ]
    ax.text(.03, .95, "\n".join(lines), fontsize=11.5, va="top", color="#2f3b45", linespacing=1.6)
    fig.subplots_adjust(left=.05, right=.97, top=.92, bottom=.02, wspace=.08, hspace=.22)
    fig.savefig(OUT / "preview.png", dpi=100, facecolor=BG)

    fig = plt.figure(figsize=(15, 5), facecolor=BG)
    fig.suptitle("PRINTED PARTS (PRINT AS SHOWN, Z UP, NO SUPPORTS)", fontsize=18, fontweight="bold", y=.97)
    names = [("holder", "HOLDER x2 (ARM FACE DOWN)"), ("pin", "SPLIT PIN x12 (LYING ON ITS FLAT)"),
             ("coupon", "PIN HOLE COUPON 4.8 / 4.9 / 5.0 / 5.1")]
    for index, (name, title) in enumerate(names):
        t = triangles(OUT / f"{name}.stl")
        draw_3d(fig.add_subplot(1, len(names), index + 1, projection="3d"),
                [(t, shaded(t, COLORS["holders"]))], 28, -55, title)
    fig.subplots_adjust(left=.02, right=.98, top=.85, bottom=.03, wspace=.05)
    fig.savefig(OUT / "parts.png", dpi=110, facecolor=BG)


if __name__ == "__main__":
    main()
