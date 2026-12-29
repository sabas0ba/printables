"""build.py が出力した STL から確認画像 (output/preview.png, views.png, sections.png) を作る。"""
import json

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from common import OUT, PARTS, PREVIEW_DEG, rotate_z, stadium, triangles
import params as P

BG = "#f3f5f7"
COLORS = {"base": "#8a96a3", "platter": "#527387"}
FOOT, HUB, CABLE = "#c0392b", "#2c3e50", "#e67e22"
plt.rcParams.update({"font.family": "DejaVu Sans", "svg.hashsalt": "nest-hub", "path.simplify": False})


def placed(part):
    """組立位置のメッシュ (印刷姿勢で下げた分を戻す)。"""
    tris = triangles(OUT / f"{part}.stl").copy()
    report = json.loads((OUT / "validation.json").read_text())
    tris[:, :, 2] -= report[part]["print_z_shift_mm"]
    return tris


def shaded(tris, color):
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    norms = np.maximum(np.linalg.norm(normals, axis=1), 1e-9)
    shade = .55 + .45 * np.abs(normals @ np.array([.35, -.55, .75])) / norms
    rgb = np.array(matplotlib.colors.to_rgb(color))
    return np.clip(shade[:, None] * rgb, 0, 1)


def foot_loop(deg, z):
    width, depth = P.FOOT_WIDTH[1], P.FOOT_DEPTH[1]
    loop = np.column_stack([stadium(width, depth), np.full(len(stadium(width, depth)), z)])
    return rotate_z(np.vstack([loop, loop[:1]]), deg)


def hub_edges(deg, z0):
    """本体の公称外形 (直方体) の辺。形ではなく大きさの目安。"""
    x, y = P.HUB_WIDTH / 2, P.HUB_DEPTH / 2
    z1 = z0 + P.HUB_HEIGHT
    corners = np.array([[sx * x, sy * y, z] for z in (z0, z1) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    corners = rotate_z(corners, deg)
    lines = []
    for k in range(4):
        lines.append(corners[[k, (k + 1) % 4]])
        lines.append(corners[[4 + k, 4 + (k + 1) % 4]])
        lines.append(corners[[k, 4 + k]])
    return lines


def cable_path(deg):
    """電源ケーブルの想定経路の中心線: ジャックから後ろへ、上面の溝で中心へ、軸の中を下り、台座の下を後ろへ。"""
    z = P.DECK_Z + P.rest_height(P.FOOT_DEPTH[1])
    y_plug = -P.FOOT_DEPTH[1] / 2 - P.PLUG_LENGTH
    g = P.GROOVE_FLOOR + P.CABLE_DIAMETER / 2
    moving = np.array([[P.JACK_X, -P.FOOT_DEPTH[1] / 2, z + 8], [P.JACK_X, y_plug, z + 8],
                       [P.JACK_X, P.GROOVE_BACK_Y, g], [0, P.GROOVE_BACK_Y, g], [0, 0, g]])
    fixed = np.array([[0, 0, g], [0, 0, 2], [0, -P.BASE_RADIUS - 8, 2]])
    return rotate_z(moving, deg), fixed


def preview():
    fig = plt.figure(figsize=(9, 7), dpi=110, facecolor=BG)
    ax = fig.add_subplot(projection="3d", computed_zorder=False)
    tris = [placed("base"), rotate_z(placed("platter"), PREVIEW_DEG)]
    colors = [shaded(tris[0], COLORS["base"]), shaded(tris[1], COLORS["platter"])]
    ax.add_collection3d(Poly3DCollection(np.concatenate(tris), facecolors=np.concatenate(colors), linewidth=0))
    z = P.DECK_Z + P.rest_height(P.FOOT_DEPTH[1])
    loop = foot_loop(PREVIEW_DEG, z)
    ax.plot(*loop.T, color=FOOT, lw=2)
    for line in hub_edges(PREVIEW_DEG, z + P.SCREEN_LIFT):
        ax.plot(*line.T, color=HUB, lw=1, alpha=.6)
    moving, fixed = cable_path(PREVIEW_DEG)
    ax.plot(*moving.T, color=CABLE, lw=2.2)
    ax.plot(*fixed.T, color=CABLE, lw=2.2, ls="--")
    ax.set(xlim=(-100, 100), ylim=(-100, 100), zlim=(0, 160))
    ax.set_box_aspect((200, 200, 160), zoom=1.05)
    ax.set_proj_type("ortho")
    ax.view_init(elev=24, azim=-62)
    ax.set_axis_off()
    ax.set_facecolor(BG)
    ax.set_title(f"Rotated {PREVIEW_DEG:g} deg: foot (red, nominal 121 x 67), hub envelope (grey box), "
                 "cable (orange)", fontsize=10)
    fig.savefig(OUT / "preview.png", facecolor=BG, metadata={"Software": None})
    plt.close(fig)


def plan(ax, tris, title, from_below=False):
    """真上 (または真下) から見た面を、面の高さで塗る。"""
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    keep = normals[:, 2] < -1e-9 if from_below else normals[:, 2] > 1e-9
    faces = tris[keep]
    height = faces[:, :, 2].mean(axis=1)
    order = np.argsort(-height if from_below else height)
    faces, height = faces[order], height[order]
    xy = faces[:, :, :2].copy()
    if from_below:
        xy[:, :, 0] *= -1
    span = np.ptp(tris[:, :, 2])
    shade = plt.cm.Blues(0.35 + 0.55 * ((height - tris[:, :, 2].min()) / span if not from_below
                                        else (tris[:, :, 2].max() - height) / span))
    from matplotlib.collections import PolyCollection
    ax.add_collection(PolyCollection(xy, facecolors=shade, edgecolors=shade, linewidths=0.2))
    ax.set(xlim=(-96, 96), ylim=(-96, 96), aspect="equal", title=title)
    ax.axhline(0, color="k", lw=.3)
    ax.axvline(0, color="k", lw=.3)
    ax.tick_params(labelsize=7)


def views():
    fig, axes = plt.subplots(2, 2, figsize=(10, 10), dpi=100, facecolor=BG)
    base, platter = placed("base"), placed("platter")
    plan(axes[0, 0], platter, "Platter, top (+y: display front, tab); nominal foot in red")
    plan(axes[0, 1], platter, "Platter, underside (mirrored in x)", True)
    plan(axes[1, 0], base, "Base, top (post at -y)")
    plan(axes[1, 1], base, "Base, underside (mirrored in x, cable groove)", True)
    loop = stadium(P.FOOT_WIDTH[1], P.FOOT_DEPTH[1])
    axes[0, 0].plot(*np.vstack([loop, loop[:1]]).T, color=FOOT, lw=1)
    fig.tight_layout()
    fig.savefig(OUT / "views.png", facecolor=BG, metadata={"Software": None})
    plt.close(fig)


def section_segments(tris, axis, value):
    """三角形メッシュを axis = value の平面で切った線分 (残りの 2 軸の座標)。"""
    d = tris[:, :, axis] - value
    keep = (d.min(axis=1) < 0) & (d.max(axis=1) > 0)
    other = [i for i in range(3) if i != axis]
    segments = []
    for tri, dist in zip(tris[keep], d[keep]):
        points = []
        for i, j in ((0, 1), (1, 2), (2, 0)):
            if (dist[i] < 0) != (dist[j] < 0):
                t = dist[i] / (dist[i] - dist[j])
                points.append(tri[i] + t * (tri[j] - tri[i]))
        if len(points) == 2:
            segments.append([[p[other[0]], p[other[1]]] for p in points])
    return np.array(segments)


def section(ax, axis, value, title, xlim, ylim, foot=True):
    from matplotlib.collections import LineCollection
    for part in PARTS:
        segs = section_segments(placed(part), axis, value)
        ax.add_collection(LineCollection(segs, colors=COLORS[part], linewidths=1.4))
    if foot:
        z = P.DECK_Z + P.rest_height(P.FOOT_DEPTH[1])
        if axis == 0:
            half = P.FOOT_DEPTH[1] / 2
        else:
            half = P.FOOT_WIDTH[1] / 2
        ax.plot([-half, half, half, -half, -half], [z, z, z + P.SCREEN_LIFT, z + P.SCREEN_LIFT, z], color=FOOT, lw=1)
    ax.set(xlim=xlim, ylim=ylim, aspect="equal", title=title)
    ax.grid(lw=.3)
    ax.tick_params(labelsize=7)


def sections():
    fig, axes = plt.subplots(3, 1, figsize=(10, 12), dpi=100, facecolor=BG)
    section(axes[0], 0, 0.01, "Section x = 0 (y to the right, +y front): seat slopes, centre groove, bore, spigot",
            (-95, 95), (-2, 40))
    section(axes[1], 0, 0.01, "Detail: spigot, bore and thrust land", (-30, 30), (-1, 25), foot=False)
    section(axes[2], 1, 0.01, "Section y = 0 (x to the right): end walls, nominal foot (red)", (-95, 95), (-2, 40))
    fig.tight_layout()
    fig.savefig(OUT / "sections.png", facecolor=BG, metadata={"Software": None})
    plt.close(fig)


def main():
    preview()
    views()
    sections()


if __name__ == "__main__":
    main()
