"""受け皿の中で本体だけを回すのに要するトルク (底面のずれも自由にした検査)。

底面は受け皿の中で左右に遊び、前後にもずれられるので、回すときの底面の中心は決まらない。
受け皿の上面を高さの格子にし、底面の長円を角度 deg に回したうえで、左右と前後のずれを
格子で探して、受け皿と重ならない最も低い高さを求める。回す前の最も低い高さとの差が
持ち上がりで、本体の重さ W で 1° 回すのに要するトルクは W·(持ち上がり)/(角度 [rad])。
回転のどの中心をとっても、この最小の持ち上がりより低くは回せない。
"""
import numpy as np

import params as P

GRID = 0.1          # 高さの格子 [mm]
SHIFT_STEP = 0.25   # 左右のずれの刻み [mm]
DY_RANGE = 1.5      # 前後のずれを探す幅 [mm]
DY_STEP = 0.05
ANGLES = (-3, -2, -1, 1, 2, 3)


def heightfield(platter, x_range, y_range):
    """回転板の上面の高さ (格子の各点で最も高い面)。"""
    verts, faces = platter.tessellate(0.02, 0.1)
    v = np.array([(p.x, p.y, p.z) for p in verts])
    tris = v[np.array(faces)]
    xs = np.arange(x_range[0], x_range[1] + 1e-9, GRID)
    ys = np.arange(y_range[0], y_range[1] + 1e-9, GRID)
    z = np.full((len(ys), len(xs)), -np.inf)
    for a, b, c in tris:
        d = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(d) < 1e-12:
            continue
        t = np.array([a, b, c])
        i0 = max(0, int(np.ceil((t[:, 0].min() - xs[0]) / GRID)))
        i1 = min(len(xs) - 1, int(np.floor((t[:, 0].max() - xs[0]) / GRID)))
        j0 = max(0, int(np.ceil((t[:, 1].min() - ys[0]) / GRID)))
        j1 = min(len(ys) - 1, int(np.floor((t[:, 1].max() - ys[0]) / GRID)))
        if i1 < i0 or j1 < j0:
            continue
        X, Y = np.meshgrid(xs[i0:i1 + 1], ys[j0:j1 + 1])
        l1 = ((b[1] - c[1]) * (X - c[0]) + (c[0] - b[0]) * (Y - c[1])) / d
        l2 = ((c[1] - a[1]) * (X - c[0]) + (a[0] - c[0]) * (Y - c[1])) / d
        l3 = 1 - l1 - l2
        inside = (l1 >= -1e-9) & (l2 >= -1e-9) & (l3 >= -1e-9)
        h = l1 * a[2] + l2 * b[2] + l3 * c[2]
        sub = z[j0:j1 + 1, i0:i1 + 1]
        sub[inside] = np.maximum(sub[inside], h[inside])
    return xs, ys, z


def foot_points(width, depth, step=1.0):
    """底面の長円の外周 (0.25° 刻み相当の 1440 点) と内側の点 (1 mm 格子)。受け皿の面は外へ向かって上がるので、効くのはほぼ外周。"""
    r, half = depth / 2, (width - depth) / 2
    gx, gy = np.meshgrid(np.arange(-width / 2, width / 2 + 1e-9, step), np.arange(-r, r + 1e-9, step))
    p = np.c_[gx.ravel(), gy.ravel()]
    dx = np.maximum(np.abs(p[:, 0]) - half, 0)
    inner = p[dx ** 2 + p[:, 1] ** 2 <= r ** 2]
    a = np.linspace(0, 2 * np.pi, 1440, endpoint=False)
    rim = np.c_[np.where(np.cos(a) >= 0, half, -half) + r * np.cos(a), r * np.sin(a)]
    return np.vstack([inner, rim])


class Seat:
    def __init__(self, platter, seat):
        x = P.SEAT_END_X
        self.wall = x
        self.xs, self.ys, z = heightfield(platter, (-x - 1, x + 1), (-seat.out_y - 1, seat.out_y + 1))
        self.z = np.where(np.isinf(z), seat.groove_floor, z)

    def lowest(self, pts):
        """点群 (N×2、複数の配置を並べたもの) の下にある受け皿の最も高い面 (双一次補間)。"""
        fx = (pts[..., 0] - self.xs[0]) / GRID
        fy = (pts[..., 1] - self.ys[0]) / GRID
        i = np.clip(np.floor(fx).astype(int), 0, len(self.xs) - 2)
        j = np.clip(np.floor(fy).astype(int), 0, len(self.ys) - 2)
        tx, ty = fx - i, fy - j
        z = self.z
        return (z[j, i] * (1 - tx) * (1 - ty) + z[j, i + 1] * tx * (1 - ty)
                + z[j + 1, i] * (1 - tx) * ty + z[j + 1, i + 1] * tx * ty)

    def rest(self, pts, width, deg):
        """角度 deg で、ずれを探して最も低く置ける高さと、そのときのずれ。"""
        c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
        rot = np.c_[c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1]]
        extent = np.abs(rot[:, 0]).max()
        play = self.wall - extent
        best = (np.inf, 0.0, 0.0)
        if play < 0:
            return best
        dys = np.arange(-DY_RANGE, DY_RANGE + 1e-9, DY_STEP)
        for dx in np.arange(-play, play + 1e-9, SHIFT_STEP):
            moved = rot[None, :, :] + np.c_[np.full(len(dys), dx), dys][:, None, :]
            h = self.lowest(moved).max(axis=1)
            k = int(np.argmin(h))
            if h[k] < best[0]:
                best = (float(h[k]), float(dx), float(dys[k]))
        return best


def hold_report(kit, platter, friction_Nm, weight_N):
    """各底面について、ずれ自由の最小の持ち上がりとトルクの摩擦トルクに対する比。"""
    seat = Seat(platter, kit.seat)
    items = {}
    import model   # noqa: E402  (build.py が src を path に足してから読む)
    for name, width, depth, shift in model.variants():
        if shift:
            continue   # ずれは探すので、壁に寄せた底面は重複になる
        pts = foot_points(width, depth)
        z0, dx0, dy0 = seat.rest(pts, width, 0)
        per_deg = {}
        for deg in ANGLES:
            z, dx, dy = seat.rest(pts, width, deg)
            per_deg[f"{deg:+d}"] = {"lift_mm": round(z - z0, 3), "shift_mm": [round(dx, 2), round(dy, 2)]}
        lift_rate = min(v["lift_mm"] / abs(int(k)) for k, v in per_deg.items())
        torque = weight_N * lift_rate / 1000 / np.radians(1.0)
        items[name] = {"rest_z_mm": round(z0, 3), "rest_shift_mm": [round(dx0, 2), round(dy0, 2)],
                       "by_angle": per_deg, "min_lift_per_deg_mm": round(float(lift_rate), 3),
                       "turn_torque_Nm": round(float(torque), 4), "torque_over_friction": round(float(torque / friction_Nm), 2)}
        print(f"Hold {kit.name} {name}: lift/deg {lift_rate:.3f}, torque/friction {torque / friction_Nm:.2f}", flush=True)
    worst = min(items, key=lambda k: items[k]["torque_over_friction"])
    return {"method": "底面の左右・前後のずれを自由にし、受け皿の上面の高さの格子 (0.1 mm) で最も低く置ける高さを探す",
            "angles_deg": list(ANGLES), "friction_torque_Nm": friction_Nm,
            "worst_variant": worst, "min_torque_over_friction": float(items[worst]["torque_over_friction"]),
            "variants": items}
