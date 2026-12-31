"""電源ケーブルの通り道の検査。

ケーブルの中心線を次の区間で定め、管 (太さ CABLE_DIAMETER) として部品との干渉を OCCT で見る。

- 回り込み (回転板に付く): プラグの先から、受け皿の後ろの床の上を半径 CABLE_BEND_RADIUS 以上で回り込み、
  x = 0 で受け皿の後ろの壁の外へ +y 向きに着くまで。プラグの位置 (ジャックの見積もりの幅、底面の大きさと
  左右の遊び、プラグの長さ) の全組み合わせで、床に収まる経路を Dubins 経路 (最小回転半径の円弧と直線の
  組み合わせ) から選ぶ。
- 上面の溝 (回転板に付く): x = 0 を +y 向きに中心の穴まで。
- 上の曲げ (回転板に付く): 中心の穴の中で半径 CABLE_BEND_RADIUS で下へ曲がり、回転軸の上で垂直になる。
- 軸 (回転しても位置が変わらない): 回転軸の上を垂直に下りる。
- 下の曲げと下面の溝 (台座に固定): 半径 CABLE_BEND_RADIUS で -y 向きに曲がり、台座の下面の溝を外へ出る。

回転板に付く区間と台座に固定の区間は回転軸の上でつながり、そこで中心線は軸に沿う。回転で動くのはつなぎ目より
上の区間全体なので、どの角度でも中心線の長さと曲げ半径は変わらない。回転で変わるのは、つなぎ目の上下の
曲げの向き (ケーブルのねじれ) だけである。
"""
import math

import numpy as np
import cadquery as cq

import params as P

C = P.CABLE_DIAMETER / 2
R = P.CABLE_BEND_RADIUS
PLUG_LENGTHS = (15.0, P.PLUG_LENGTH)   # プラグの長さは上限だけを仮定するので、短い場合も見る
# 回り込みの水平の回転半径。プラグの高さから床へ下りる曲げが重なっても 3 次元で R を下回らないよう、R より大きく取る。
LOOP_R = 1.1 * R


# ---- Dubins 経路 (Dubins 1957、最小回転半径 r の円弧と直線からなる最短経路の候補) ----
def _mod(a):
    return a % (2 * math.pi)


def dubins_words(q0, q1, r):
    """q = (x, y, 向き) の間の CSC 型の 4 候補。各候補は (型, 区間の長さ (r 単位) の 3 つ組)。"""
    dx, dy = (q1[0] - q0[0]) / r, (q1[1] - q0[1]) / r
    d, th = math.hypot(dx, dy), math.atan2(dy, dx)
    a, b = _mod(q0[2] - th), _mod(q1[2] - th)
    sa, sb, ca, cb, cab = math.sin(a), math.sin(b), math.cos(a), math.cos(b), math.cos(a - b)
    words = []
    p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb)
    if p2 >= 0:
        t = math.atan2(cb - ca, d + sa - sb)
        words.append(("LSL", (_mod(-a + t), math.sqrt(p2), _mod(b - t))))
    p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa)
    if p2 >= 0:
        t = math.atan2(ca - cb, d - sa + sb)
        words.append(("RSR", (_mod(a - t), math.sqrt(p2), _mod(-b + t))))
    p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        t = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2, p)
        words.append(("LSR", (_mod(-a + t), p, _mod(-b + t))))
    p2 = -2 + d * d + 2 * cab - 2 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        t = math.atan2(ca + cb, d - sa - sb) - math.atan2(2, p)
        words.append(("RSL", (_mod(a - t), p, _mod(b - t))))
    return words


def _step(q, kind, length, r):
    x, y, t = q
    if kind == "S":
        return (x + r * length * math.cos(t), y + r * length * math.sin(t), t)
    if kind == "L":
        return (x + r * (math.sin(t + length) - math.sin(t)), y + r * (math.cos(t) - math.cos(t + length)), t + length)
    return (x + r * (math.sin(t) - math.sin(t - length)), y + r * (math.cos(t - length) - math.cos(t)), t - length)


def dubins_segments(q0, word, r):
    """区間ごとの (種類, 始点, 中点, 終点)。始点と終点は (x, y, 向き)。"""
    kinds, lengths = word
    segments, q = [], q0
    for kind, length in zip(kinds, lengths):
        if length < 1e-9:
            continue
        segments.append((kind, q, _step(q, kind, length / 2, r), _step(q, kind, length, r)))
        q = segments[-1][3]
    return segments


def sample(segments, r, step=0.5):
    points = []
    for kind, start, _, end in segments:
        length = math.hypot(end[0] - start[0], end[1] - start[1]) if kind == "S" else abs(end[2] - start[2]) * r
        n = max(2, int(math.ceil(length / step)))
        for i in range(n + 1):
            frac = i / n
            if kind == "S":
                points.append((start[0] + (end[0] - start[0]) * frac, start[1] + (end[1] - start[1]) * frac))
            else:
                q = _step(start, kind, abs(end[2] - start[2]) * frac, r)
                points.append(q[:2])
    return np.array(points)


def path_length(segments, r):
    return sum(math.hypot(e[0] - s[0], e[1] - s[1]) if k == "S" else abs(e[2] - s[2]) * r for k, s, _, e in segments)


# ---- 回り込みの床 ----
def tray_margin(kit, points):
    """中心線の点列について、ケーブルの外面から床の縁と受け皿の後ろの壁までの最小の余り (mm)。"""
    x, y = points[:, 0], points[:, 1]
    wall = -kit.seat.out_y - (y + C)            # 受け皿の後ろの壁の外面まで
    if kit.name == "new":
        edge = P.PLATTER_RADIUS - (np.hypot(x, y) + C)
    else:
        edge = np.minimum.reduce([x - C - P.B_TRAY_X[0], P.B_TRAY_X[1] - x - C, y - C - P.B_TRAY_Y])
    return float(min(wall.min(), edge.min()))


def plug_cases(kit):
    """(名前, プラグの先の x, y, z): ジャックの見積もりの幅の両端と中央 × 底面の検査の全通り × プラグの長さ
    × プラグの高さ (プラグの通り道の箱の下端と上端に寄せた 2 通り。下端は残した斜面の上)。"""
    import model
    items = []
    p = P.PLUG_DIAMETER / 2
    for jack in (P.JACK_X_RANGE[0], P.JACK_X, P.JACK_X_RANGE[1]):
        for name, width, depth, shift in model.variants():
            rest = kit.seat.deck_z + kit.seat.rest_height(depth)
            for length in PLUG_LENGTHS:
                for label, h in (("low", kit.seat.plug_floor(depth) + p), ("high", P.PLUG_HEIGHT - p)):
                    items.append((f"jack{jack:.0f}_{name}_plug{length:.0f}_{label}",
                                  jack + shift, -depth / 2 - length, rest + h))
    return items


def floor_z(kit):
    return kit.seat.groove_floor + C


def segment_curvature(segments):
    """(区間の長さ, 水平の曲率) の列。"""
    out = []
    for kind, start, _, end in segments:
        if kind == "S":
            out.append((math.hypot(end[0] - start[0], end[1] - start[1]), 0.0))
        else:
            out.append((abs(end[2] - start[2]) * LOOP_R, 1.0 / LOOP_R))
    return out


def descent(segments, z0, z1, step=0.25):
    """水平の経路に沿って、高さを z0 から z1 へ (1 - cos) の形で下げたときの、3 次元の最小曲げ半径。

    水平の経路の長さを s、水平の曲率を k、高さを z(s) とすると、曲線の曲率は
    sqrt(k^2 (1 + z'^2) + z''^2) / (1 + z'^2)^(3/2)。
    """
    parts = segment_curvature(segments)
    total = sum(length for length, _ in parts)
    dz = z1 - z0
    worst, s0 = math.inf, 0.0
    for length, k in parts:
        for frac in np.linspace(0.0, 1.0, max(2, int(math.ceil(length / step))) + 1):
            t = (s0 + length * frac) / total
            d1 = dz * math.pi / (2 * total) * math.sin(math.pi * t)
            d2 = dz * math.pi ** 2 / (2 * total ** 2) * math.cos(math.pi * t)
            kappa = math.sqrt(k * k * (1 + d1 * d1) + d2 * d2) / (1 + d1 * d1) ** 1.5
            if kappa > 0:
                worst = min(worst, 1.0 / kappa)
        s0 += length
    return worst, total


def points3d(segments, z0, z1, step=2.0):
    pts = sample(segments, LOOP_R, step)
    seg = np.r_[0.0, np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]
    z = z0 + (z1 - z0) * (1 - np.cos(math.pi * seg / seg[-1])) / 2
    keep = np.r_[True, np.diff(seg) > 1e-6]
    return np.c_[pts, z][keep]


LEADS = np.arange(0.0, 60.1, 4.0)   # プラグの先から、また壁の手前でまっすぐ通す長さの候補 (mm)
FINE = np.arange(-4.0, 4.01, 0.5)    # 最良の候補のまわりを細かく見る幅 (mm)


def _candidates(kit, start, goal, leads_in, leads_out):
    out = []
    for lead_in in leads_in:
        a = (start[0], start[1] - lead_in, start[2])
        for lead_out in leads_out:
            b = (goal[0], goal[1] - lead_out, goal[2])
            for word in dubins_words(a, b, LOOP_R):
                segments = [("S", start, None, a)] if lead_in > 0 else []
                segments += dubins_segments(a, word, LOOP_R)
                if lead_out > 0:
                    segments.append(("S", b, None, goal))
                out.append({"word": word[0], "lead_in_mm": float(lead_in), "lead_out_mm": float(lead_out),
                            "segments": segments, "margin_mm": tray_margin(kit, sample(segments, LOOP_R))})
    return out


def loop_paths(kit):
    """プラグの位置ごとに、床に収まり、曲げ半径が CABLE_BEND_RADIUS 以上の回り込みの経路。

    水平の経路は、プラグの先から -y へまっすぐ (長さ lead_in)、Dubins 経路、壁の手前で +y へまっすぐ
    (長さ lead_out)。長さの候補を 4 mm 刻みで見たあと、最良の候補のまわりを 0.5 mm 刻みで見直す。
    高さはプラグの先から床の上の溝の入口まで (1 - cos) の形で下げ、3 次元の曲げ半径を確かめる。
    床の縁までの余りが TRAY_MARGIN 以上で曲げ半径を満たすもののうち、余りが最も大きいものを選ぶ。
    """
    goal = (0.0, -kit.seat.out_y - C - P.TRAY_MARGIN, math.pi / 2)
    chosen = {}
    for name, x, y, z in plug_cases(kit):
        start = (x, y, -math.pi / 2)
        found = None
        pool = _candidates(kit, start, goal, LEADS, LEADS)
        for _ in range(2):
            pool.sort(key=lambda c: -c["margin_mm"])
            for c in pool:
                if c["margin_mm"] < P.TRAY_MARGIN - 1e-6:
                    break
                radius, flat = descent(c["segments"], z, floor_z(kit))
                if radius >= R - 1e-6:
                    found = dict(c, min_bend_radius_mm=radius, plug_z=z,
                                 length_mm=float(np.sum(np.linalg.norm(np.diff(points3d(c["segments"], z, floor_z(kit), 0.25), axis=0), axis=1))))
                    break
            if found is not None:
                break
            best = pool[0]
            pool = _candidates(kit, start, goal, [v for v in best["lead_in_mm"] + FINE if v >= 0],
                               [v for v in best["lead_out_mm"] + FINE if v >= 0]) + pool
        if found is None:
            # 粗い刻みで見つからないときは、余りの大きい順に上位の候補のまわりを細かく見る
            pool.sort(key=lambda c: -c["margin_mm"])
            for top in pool[:12]:
                for c in sorted(_candidates(kit, start, goal, [v for v in top["lead_in_mm"] + FINE if v >= 0],
                                            [v for v in top["lead_out_mm"] + FINE if v >= 0]), key=lambda c: -c["margin_mm"]):
                    if c["margin_mm"] < P.TRAY_MARGIN - 1e-6:
                        break
                    radius, _ = descent(c["segments"], z, floor_z(kit))
                    if radius >= R - 1e-6 and (found is None or c["margin_mm"] > found["margin_mm"]):
                        found = dict(c, min_bend_radius_mm=radius, plug_z=z,
                                     length_mm=float(np.sum(np.linalg.norm(np.diff(points3d(c["segments"], z, floor_z(kit), 0.25), axis=0), axis=1))))
                        break
        assert found is not None, (kit.name, name)
        chosen[name] = found
    return chosen


# ---- 管 ----
def _v(*xyz):
    return cq.Vector(*map(float, xyz))


def tube(edges):
    """edges (cq.Edge の列、つながったもの) に沿う太さ CABLE_DIAMETER の管。"""
    path = cq.Wire.assembleEdges(edges)
    start = edges[0].startPoint()
    normal = edges[0].tangentAt(0)
    profile = cq.Wire.makeCircle(C, start, normal)
    solid = cq.Solid.sweep(profile, [], path, makeSolid=True, isFrenet=False, transitionMode="round")
    assert solid.isValid(), "ケーブルの管を作れない"
    return solid


def chain_tube(points):
    """点列を結ぶ円柱と、つなぎ目の球からなる管 (点の間隔 2 mm で、円弧との差は 0.03 mm 未満)。"""
    solids = []
    for a, b in zip(points[:-1], points[1:]):
        d = b - a
        solids.append(cq.Solid.makeCylinder(C, float(np.linalg.norm(d)), _v(*a), _v(*d)))
    solids += [cq.Solid.makeSphere(C, _v(*p), angleDegrees1=-90, angleDegrees2=90) for p in points[1:-1]]
    return cq.Compound.makeCompound(solids)


def loop_tube(kit, loop):
    return chain_tube(points3d(loop["segments"], loop["plug_z"], floor_z(kit)))


def platter_edges(kit):
    """上面の溝と上の曲げ (回転板に付く)。後ろの床との境から回転軸の上まで。"""
    z = floor_z(kit)
    s = math.sqrt(0.5)
    entry = -kit.seat.out_y - C - P.TRAY_MARGIN
    return [cq.Edge.makeLine(_v(0, entry, z), _v(0, -R, z)),
            cq.Edge.makeThreePointArc(_v(0, -R, z), _v(0, -R + R * s, z - R + R * s), _v(0, 0, z - R))]


def fixed_edges(kit):
    """軸と下の曲げと下面の溝 (台座に固定)。回転軸の上から台座の外まで。"""
    top = kit.seat.groove_floor + C - R
    s = math.sqrt(0.5)
    low = P.CABLE_LOW_Z
    edges = []
    if top - P.SHAFT_BEND_Z > 1e-6:
        edges.append(cq.Edge.makeLine(_v(0, 0, top), _v(0, 0, P.SHAFT_BEND_Z)))
    edges += [cq.Edge.makeThreePointArc(_v(0, 0, P.SHAFT_BEND_Z), _v(0, -R + R * s, low + R - R * s), _v(0, -R, low)),
              cq.Edge.makeLine(_v(0, -R, low), _v(0, -kit.base_radius - 2.0, low))]
    return edges


def edge_length(edges):
    return sum(e.Length() for e in edges)


def preview_path(kit, loops):
    """図に描く中心線: 公称の底面、ジャックの公称の位置、長いプラグ、低い側の高さ。"""
    import model
    name = f"jack{P.JACK_X:.0f}_{model.variants()[0][0]}_plug{P.PLUG_LENGTH:.0f}_low"
    loop = loops[name]
    moving = points3d(loop["segments"], loop["plug_z"], floor_z(kit)).tolist()
    for e in platter_edges(kit):
        moving += [list(e.positionAt(t).toTuple()) for t in np.linspace(0, 1, 9)[1:]]
    fixed = []
    for e in fixed_edges(kit):
        fixed += [list(e.positionAt(t).toTuple()) for t in np.linspace(0, 1, 9)]
    return {"case": name, "moving": [[round(v, 2) for v in p] for p in moving],
            "fixed": [[round(v, 2) for v in p] for p in fixed]}


# ---- 検査 ----
def cable_report(kit, platter, base, distance, overlap, turned, angles):
    """管の干渉、回転中の隙間、曲げ半径、プラグの全位置での回り込み、ねじれを調べる。"""
    loops = loop_paths(kit)
    upper, lower = platter_edges(kit), fixed_edges(kit)
    upper_tube, lower_tube = tube(upper), tube(lower)
    own = {"upper_in_platter_mm3": overlap(upper_tube, platter), "lower_in_base_mm3": overlap(lower_tube, base)}
    # 回り込みの管: 余りが最も小さい位置、x の両端、経路が最も長い位置
    picks = {min(loops, key=lambda k: loops[k]["margin_mm"]),
             min(loops, key=lambda k: loops[k]["min_bend_radius_mm"]),
             min(loops, key=lambda k: loops[k]["segments"][0][1][0]),
             max(loops, key=lambda k: loops[k]["segments"][0][1][0]),
             max(loops, key=lambda k: loops[k]["length_mm"]),
             max(loops, key=lambda k: loops[k]["plug_z"])}
    loop_tubes = {k: loop_tube(kit, loops[k]) for k in sorted(picks)}
    for k, t in loop_tubes.items():
        own[f"loop_{k}_in_platter_mm3"] = overlap(t, platter)
    assert all(v < 1e-3 for v in own.values()), own
    moving = [upper_tube, *loop_tubes.values()]
    gaps = {"platter_cable_to_base_mm": min(distance(turned(t, float(a)), base) for t in moving for a in angles),
            "base_cable_to_platter_mm": min(distance(lower_tube, turned(platter, float(a))) for a in angles)}
    assert min(gaps.values()) >= P.RUN_CLEARANCE, gaps

    # 長さ: 回転板の区間はつなぎ目 (回転軸の上) を中心に回るだけなので、どの角度でも始点からの長さは同じ。
    joint = np.array([0.0, 0.0, kit.seat.groove_floor + C - R])
    joint_moves = max(float(np.linalg.norm(turned(cq.Vertex.makeVertex(*joint), float(a)).toTuple() - joint))
                      for a in (angles[0], 0.0, angles[-1]))
    assert joint_moves < 1e-6, joint_moves
    shared = edge_length(upper) + edge_length(lower)
    lengths = [v["length_mm"] + shared for v in loops.values()]
    theta = math.radians(P.MIN_TRAVEL_DEG)
    shortest = min(lengths)
    # 回転軸のまわりのねじれは、上下の曲げのあいだ (溝で向きが決まる区間のあいだ) に集まる場合が最も厳しい。
    shaft = math.pi / 2 * R * 2 + max(0.0, kit.seat.groove_floor + C - R - P.SHAFT_BEND_Z)
    return {
        "bend_radius_required_mm": R, "bend_radius_basis": "HD 516 S2 / DIN VDE 0298-300、外径 8 mm 以下の可とうケーブルを動かす用途で 4D",
        "min_bend_radius_mm": round(min(R, min(v["min_bend_radius_mm"] for v in loops.values())), 2),
        "overlap_with_own_part_mm3": {k: round(v, 6) for k, v in own.items()},
        "min_clearance_while_turning_mm": {k: round(v, 3) for k, v in gaps.items()},
        "joint_on_axis_moves_mm": round(joint_moves, 9),
        "loop": {"plug_cases": len(loops),
                 "min_margin_to_tray_edge_mm": round(min(v["margin_mm"] for v in loops.values()), 2),
                 "worst_case": min(loops, key=lambda k: loops[k]["margin_mm"]),
                 "words": sorted({v["word"] for v in loops.values()}),
                 "min_bend_radius_mm": round(min(v["min_bend_radius_mm"] for v in loops.values()), 2),
                 "plug_tip_z_mm": [round(min(v["plug_z"] for v in loops.values()), 1),
                                   round(max(v["plug_z"] for v in loops.values()), 1)],
                 "checked_as_tubes": sorted(loop_tubes)},
        "preview_path": preview_path(kit, loops),
        "length_plug_to_base_edge_mm": [round(min(lengths), 1), round(max(lengths), 1)],
        "twist": {"travel_deg": P.MIN_TRAVEL_DEG,
                  "worst_free_length_mm": round(shaft, 1),
                  "worst_rate_deg_per_m": round(P.MIN_TRAVEL_DEG / (shaft / 1000), 0),
                  "worst_surface_shear_strain": round(C * theta / shaft, 4),
                  "spread_over_inside_length_mm": round(shortest, 1),
                  "spread_rate_deg_per_m": round(P.MIN_TRAVEL_DEG / (shortest / 1000), 0),
                  "spread_surface_shear_strain": round(C * theta / shortest, 4),
                  "bending_strain_at_min_radius": round(C / R, 4)},
    }
