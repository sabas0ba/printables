"""SO-101 フォロワーの手先に C615 を付けるマウントの typedsolid モデル。

印刷部品はマウント 1 点とピン 2 本 (A, B)。マウントは帯 (band)・支柱 (strut)・ホルダ (holder) からなる。
帯と支柱はグリッパ座標、ホルダとピンはカメラ座標で書き、to_gripper でグリッパ座標へ置く。

検査は次のモデルで行う。
- fit_model: マウントとグリッパの胴体 (帯の高さで内側に収まる直方体と M3 穴・Ø10 穴)。帯の嵌合、
  背面の板ばね (snap fit) と付け外しの経路。
- print_model, pin_print_model: マウントとピンの単体。造形の検査 (支持なし、肉厚、首の断面など)。
- camera_model: カメラ座標のホルダ・カメラ・ピン。ピンとカメラの出し入れとピンの返し (snap fit)。
  snap fit の梁は回転していない直方体である必要があるため、ホルダを置く前の座標で検査する。state で
  板ばねのパッドを印刷の形 (free)・カメラに押し当てた形 (assembled)・押し切った剛な当たり (rigid) にする。
"""
from __future__ import annotations

import math

from typedsolid import (
    Assembly,
    Box,
    Chamfer,
    Cylinder,
    Fdm,
    Feature,
    ManufacturingPlan,
    Material,
    Model,
    Move,
    Orientation,
    Part,
    Policy,
    Rotation,
    SnapFit,
    Step,
    mirror_shape,
    rotate_feature,
    tilt_feature,
    translate_feature,
)

from params import *  # noqa: F403  寸法の一覧は params.py にある

FDM = Fdm(min_wall_mm=0.6, overhang_angle_deg=45.0, bridge_max_mm=5.0)
FDM_SOURCE = ("Bambu Lab A2L、0.4 mm ノズル、PLA。45° までの張り出しと 5 mm までのブリッジを支持なしで造形し、"
              "0.6 mm の壁は 1 本線で造形する")
PLA = Material("pla", "PLA (Bambu Lab PLA Basic)", PLA_SOURCE, allowable_strain=ALLOWABLE_STRAIN)
MIN_FEATURE = 1.0              # 切れ目の幅 1.0 mm を primitive の最小寸法として許す


def box(x, y, z):
    """x, y, z の範囲 (各 (下限, 上限)) の直方体。"""
    return Box((x[0], y[0], z[0]), (x[1], y[1], z[1]))


def add(id, shape, role="generic", rotation=None):
    return Feature(id, shape, role, "add", rotation)


def cut(id, shape, role="generic"):
    return Feature(id, shape, role, "cut")


def tri(id, axis, vertex, toward, legs, span, op="add"):
    """直角三角柱。vertex は直角の頂点 (軸に垂直な平面の 2 座標)、toward は 2 本の脚の向き。"""
    return Feature(id, Chamfer(axis, vertex, legs, span, toward), "generic", op)


# ---- 断面の座標 (カメラ座標) ----
def pbox(x, yb, d):
    """x の範囲と、頭の前面からの奥行き yb・頭の上面からの深さ d の範囲の直方体。"""
    return box(x, (-yb[1], -yb[0]), (TOP - d[1], TOP - d[0]))


def front_interp(d):
    """正面の輪郭の幅の半分を d で線形補間する。"""
    rows = FRONT
    if d <= rows[0][0]:
        return rows[0][1]
    for (d0, w0), (d1, w1) in zip(rows, rows[1:]):
        if d0 <= d <= d1:
            return w0 + (w1 - w0) * (d - d0) / (d1 - d0)
    return rows[-1][1]


def front_bands(d0, d1):
    """d の範囲を正面の輪郭の行で区切り、各区間の (d0, d1, 幅の半分の最大) を返す。"""
    ds = [d0] + [d for d, _ in FRONT if d0 < d < d1] + [d1]
    return [(a, b, max(front_interp(a), front_interp(b))) for a, b in zip(ds, ds[1:])]


# ---- カメラ (カメラ座標、検査用) ----
def camera_part_features(name, prefix=""):
    yb, d, half = CAMERA_PARTS[name]
    if half is not None:
        return [add(f"{prefix}{name}", pbox((-half, half), yb, d), "base")]
    return [add(f"{prefix}{name}_{i:02d}", pbox((-w, w), yb, (a, b)), "base")
            for i, (a, b, w) in enumerate(front_bands(*d))]


def camera_features(groups=tuple(CAMERA_GROUPS), prefix=""):
    """C615 の机置きの姿勢の外形。部品ごとの直方体で、幅は部品の値か正面の輪郭 (奥行き方向の最大) を使う。"""
    f = []
    for group in groups:
        for name in CAMERA_GROUPS[group]:
            f += camera_part_features(name, prefix)
    return tuple(f)


# ---- ホルダ (カメラ座標) ----
X_SPAN = (HOLDER_X0, SIDE_REACH)
CAVITY = (   # 断面の空洞 (yb, d)
    ((FRONT_IN, REAR_IN), (TOP_IN, LIP_BOTTOM)),        # 頭
    ((FRONT_IN, END_IN), (LIP_BOTTOM, FLOOR_IN)),       # 上板・畳んだ後ろ板・台座
    ((FRONT_IN, DEEP_BACK), (FLOOR_IN, DEEP_IN)),       # 前板と台座の下
)
PAD_FACES = {   # パッドの面の位置: 自由状態 (印刷)、組んだ状態 (カメラに押し当てた)、剛な当たり (押し切った)
    "rear": {"free": REAR_PAD, "assembled": HEAD_DEPTH + CONTACT_GAP, "rigid": REAR_IN},
    "floor": {"free": FLOOR_PAD, "assembled": BACK_WALL_BOTTOM + CONTACT_GAP, "rigid": FLOOR_IN},
    "end": {"free": END_PAD, "assembled": front_half(*END_PAD_D) + CONTACT_GAP, "rigid": END_WALL_IN},
}


def walls():
    x = X_SPAN
    return [
        add("front_wall", pbox(x, (FRONT_OUT, FRONT_IN), (TOP_OUT, DEEP_OUT))),
        add("top_wall", pbox(x, (FRONT_OUT, REAR_OUT), (TOP_OUT, TOP_IN))),
        add("rear_wall", pbox(x, (REAR_IN, REAR_OUT), (TOP_OUT, LIP_BOTTOM))),
        add("lip", pbox(x, (REAR_IN, END_OUT), (LIP_TOP, LIP_BOTTOM))),
        add("end_wall", pbox(x, (END_IN, END_OUT), (LIP_TOP, FLOOR_OUT))),
        add("floor", pbox(x, (DEEP_BACK, END_OUT), (FLOOR_IN, FLOOR_OUT))),
        add("deep_floor", pbox(x, (FRONT_OUT, DEEP_BACK + WALL), (DEEP_IN, DEEP_OUT))),
        add("riser", pbox(x, (DEEP_BACK, DEEP_BACK + WALL), (FLOOR_IN, DEEP_OUT))),
    ] + [add(f"side_wall_{i}", pbox((END_WALL_IN, SIDE_REACH), yb, d)) for i, (yb, d) in enumerate(CAVITY)]


def window():
    """前の窓。造形で上になる -x 側は 45° で尖らせ、張り出しを作らない。"""
    h = (WINDOW_D[1] - WINDOW_D[0]) / 2
    zc = TOP - (WINDOW_D[0] + h)
    xa = -WINDOW_HALF + h
    yb = (FRONT_OUT - 0.5, FRONT_IN + 0.5)
    y = (-yb[1], -yb[0])
    return [cut("window", pbox((xa, WINDOW_HALF), yb, WINDOW_D)),
            tri("window_up", "y", (xa, zc), ("minus_x", "plus_z"), (h, h), y, "cut"),
            tri("window_down", "y", (xa, zc), ("minus_x", "minus_z"), (h, h), y, "cut")]


def pin_hole(id, face, width, d, yb):
    return cut(id, pbox((face - width - PIN_HOLE_FIT, face + PIN_HOLE_FIT), yb,
                        (d[0] - PIN_HOLE_FIT, d[1] + PIN_HOLE_FIT)))


def lead_pad(id, axis, x, normal, base, face, span):
    """舌の上の、x に沿う両端が 45° のパッド。normal は面の向き ("y" か "z")、base は舌の面、face はパッドの面の
    座標 (カメラ座標の y か z)。axis は 45° の面の稜の向き。"""
    lo, hi = x
    h = abs(face - base)
    sign = 1 if face > base else -1
    toward = "plus_" + normal if sign > 0 else "minus_" + normal
    lead = min(PAD_LEAD, h)
    rng = (min(base, face), max(base, face))
    if normal == "y":
        flat = Box((lo, rng[0], span[0]), (hi, rng[1], span[1]))
    else:
        flat = Box((lo, span[0], rng[0]), (hi, span[1], rng[1]))
    return [Feature(id, flat, "generic", "add"),
            tri(f"{id}_lead_lo", axis, (lo, base), ("minus_x", toward), (lead, lead), span),
            tri(f"{id}_lead_hi", axis, (hi, base), ("plus_x", toward), (lead, lead), span)]


def x_tongue(prefix, tip, root, width, normal, inner, outer):
    """造形の上下 (x) に沿う舌。壁は normal (カメラ座標の "y" か "z") の向きに inner (カメラ側の面) から outer
    (外の面) まで。舌は width (normal と x に垂直な座標の範囲) の帯で、x の tip (上) から root (下) まで。
    舌の外側を SPRING_T を残して削り、3 方を SLIT で切る。先の上の切れ目は 45° の山形で、張り出しを作らない。
    typedsolid は add の和から cut を引くので、cut は舌とパッドに重ねない。"""
    w0, w1 = width
    c, half = (w0 + w1) / 2, (w1 - w0) / 2 + SLIT
    sign = 1 if outer > inner else -1
    face_out = inner + sign * SPRING_T            # 舌の外側の面
    through = tuple(sorted((inner - sign * 0.1, outer + sign * 0.1)))
    recess = tuple(sorted((face_out, outer + sign * 0.1)))

    def b(x, w, n):
        if normal == "y":
            return Box((x[0], n[0], w[0]), (x[1], n[1], w[1]))
        return Box((x[0], w[0], n[0]), (x[1], w[1], n[1]))

    top = tip - SLIT
    axis = "y" if normal == "y" else "z"
    w_dir = "z" if normal == "y" else "y"
    return [
        Feature(f"{prefix}_slit_lo", b((top, root), (w0 - SLIT, w0), through), "generic", "cut"),
        Feature(f"{prefix}_slit_hi", b((top, root), (w1, w1 + SLIT), through), "generic", "cut"),
        Feature(f"{prefix}_slit_top", b((top, tip), (w0 - SLIT, w1 + SLIT), through), "generic", "cut"),
        tri(f"{prefix}_arch_lo", axis, (top, c), ("minus_x", f"minus_{w_dir}"), (half, half), through, "cut"),
        tri(f"{prefix}_arch_hi", axis, (top, c), ("minus_x", f"plus_{w_dir}"), (half, half), through, "cut"),
    ] + ([Feature(f"{prefix}_recess", b((tip, root), (w0, w1), recess), "generic", "cut")]
         if SPRING_T < abs(outer - inner) - 1e-9 else [])


def pad(prefix, tip, width, normal, inner, face):
    """舌の先の近くのパッド。x の両端は 45° (カメラを差し込むと押し下げる)。"""
    if abs(face - inner) < 1e-9:
        return []
    x = (tip + PAD_LEAD, tip + PAD_LEAD + PAD_LEN)
    return lead_pad(prefix, "z" if normal == "y" else "y", x, normal, inner, face, width)


def springs(state):
    f = []
    rear_inner, rear_outer = -REAR_IN, -REAR_OUT     # カメラ座標の y
    zr = (TOP - REAR_SPRING_D[1], TOP - REAR_SPRING_D[0])
    for i, (tip, root) in enumerate(REAR_SPRINGS):
        f += x_tongue(f"rear_spring_{i}", tip, root, zr, "y", rear_inner, rear_outer)
        if state != "rigid":
            f += pad(f"rear_pad_{i}", tip, zr, "y", rear_inner, -PAD_FACES["rear"][state])
    floor_inner, floor_outer = TOP - FLOOR_IN, TOP - FLOOR_OUT
    for i, ((y0, y1), tip, root) in enumerate(FLOOR_SPRINGS):
        yr = (-y1, -y0)
        f += x_tongue(f"floor_spring_{i}", tip, root, yr, "z", floor_inner, floor_outer)
        if state != "rigid":
            f += pad(f"floor_pad_{i}", tip, yr, "z", floor_inner, TOP - PAD_FACES["floor"][state])
    # +x の端の壁の舌: 造形面側 (外側) に厚さ SPRING_T を残し、内側をパッドの所を除いて削る (壁と同じ厚さなら削らない)
    yb, d, pd = END_SPRING_Y, END_SPRING_D, END_PAD_D
    through = (END_WALL_IN - 0.1, SIDE_REACH + 0.1)
    face_in = SIDE_REACH - SPRING_T
    f += [cut("end_spring_slit_lo", pbox(through, (yb[0] - SLIT, yb[0]), (d[0], d[1] + SLIT))),
          cut("end_spring_slit_hi", pbox(through, (yb[1], yb[1] + SLIT), (d[0], d[1] + SLIT))),
          cut("end_spring_slit_tip", pbox(through, (yb[0] - SLIT, yb[1] + SLIT), (d[1], d[1] + SLIT)))]
    if face_in > END_WALL_IN + 1e-9:
        f.append(cut("end_spring_recess", pbox((END_WALL_IN - 0.1, face_in), yb, (d[0], pd[0]))))
    if pd[1] < d[1] and face_in > END_WALL_IN + 1e-9:
        f.append(cut("end_spring_recess_tip", pbox((END_WALL_IN - 0.1, face_in), yb, (pd[1], d[1]))))
    face = PAD_FACES["end"][state]
    if face < face_in - 1e-9:
        f.append(add("end_pad", pbox((face, face_in), yb, pd)))
    return f


def holder_features(state="free"):
    """ホルダ (カメラ座標)。state は板ばねのパッドの位置 ("free": 印刷する形、"assembled": カメラを入れた状態、
    "rigid": パッドを押し切った剛な当たり)。"""
    f = walls()
    f += window()
    f.append(cut("cable_slot", pbox((HOLDER_X0 - 1.0, SLOT_X_END), (REAR_IN - 0.5, REAR_OUT + 0.5), SLOT_D)))
    for name, (face, d, wall_out, width) in PINS.items():
        rear = (wall_out - WALL, wall_out)
        f.append(pin_hole(f"pin_{name}_front_hole", face, width, d, (FRONT_OUT - 0.5, FRONT_IN + 0.5)))
        f.append(pin_hole(f"pin_{name}_rear_hole", face, width, d, (rear[0] - 0.5, rear[1] + 0.5)))
    f += springs(state)
    # 支柱 (mount_features で足す) の、頭の空洞へ入る部分を除く
    strut_x0 = SIDE_REACH - (STRUT_X - BAND_BACK)
    f.append(cut("strut_clear", pbox((strut_x0 - 0.5, END_WALL_IN), (FRONT_IN, REAR_IN),
                                     (TOP_IN, TOP - STRUT_HOLDER_POINTS[2][1] + 0.5))))
    return tuple(f)


# ---- ピン (カメラ座標) ----
# (+x 面, d の範囲, 返しが掛かる壁の外面 y_b, x の幅)
PINS = {"a": (PIN_A_FACE, PIN_A_D, REAR_OUT, PIN_W), "b": (PIN_B_FACE, PIN_B_D, END_OUT, PIN_B_W)}


def pin_features(name):
    face, d, wall_out, width = PINS[name]
    x = (face - width, face)
    z0, z1 = TOP - d[1], TOP - d[0]
    zc = (z0 + z1) / 2
    catch = wall_out + PIN_CATCH_GAP          # 返しの掛かり面 (yb)
    tip = catch + PIN_BARB_L
    root = tip - PIN_PRONG_L
    p = f"pin_{name}"
    f = [
        add(f"{p}_head", pbox((x[0], x[1] + PIN_HEAD_OVER), (FRONT_OUT - PIN_HEAD_T, FRONT_OUT),
                              (d[0] - PIN_HEAD_OVER, d[1] + PIN_HEAD_OVER))),
        add(f"{p}_shaft", pbox(x, (FRONT_OUT - 0.5, root), d)),
        add(f"{p}_prong_upper", box(x, (-tip, -root), (zc + PIN_SLOT / 2, z1))),
        add(f"{p}_prong_lower", box(x, (-tip, -root), (z0, zc - PIN_SLOT / 2))),
    ]
    r = PIN_BARB_ROOT
    for side, z, toward, base in (("upper", (z1 - r, z1 + PIN_BARB), "plus_z", z1 - r),
                                  ("lower", (z0 - PIN_BARB, z0 + r), "minus_z", z0 + r)):
        f.append(add(f"{p}_barb_{side}", box(x, (-(catch + PIN_HOOK_L), -catch), z)))
        f.append(tri(f"{p}_ramp_{side}", "x", (-(catch + PIN_HOOK_L), base), ("minus_y", toward),
                     (PIN_BARB_L - PIN_HOOK_L, PIN_BARB + r), x))
    return tuple(f)


def pin_snaps(name, step):
    p = f"pin_{name}"
    return tuple(SnapFit(f"{p}_{side}", part=p, beam=f"{p}_prong_{side}", hook=f"{p}_barb_{side}",
                         hook_features=(f"{p}_ramp_{side}",), length_direction="minus_y",
                         deflection="minus_z" if side == "upper" else "plus_z", deflection_mm=PIN_DEFLECTION,
                         mate="holder", step=step) for side in ("upper", "lower"))


# ---- 帯 (グリッパ座標) ----
def band_features():
    x = (BAND_BACK, BAND_INNER)
    f = [
        # 背面の壁。板ばねの周りを 1 mm の切れ目で囲む。
        add("back_root", box(x, (MINUS_Y_OUTER, TONGUE_ROOT_Y), BAND_Z)),
        add("back_low", box(x, (TONGUE_ROOT_Y, PLUS_Y_OUTER), (BAND_Z[0], TONGUE_Z[0] - SLIT))),
        add("back_high", box(x, (TONGUE_ROOT_Y, PLUS_Y_OUTER), (TONGUE_Z[1] + SLIT, BAND_Z[1]))),
        add("back_tip", box(x, (TONGUE_TIP_Y + SLIT, PLUS_Y_OUTER), (TONGUE_Z[0] - SLIT, TONGUE_Z[1] + SLIT))),
        add("tongue", box((BAND_BACK, BAND_BACK + TONGUE_T), (TONGUE_ROOT_Y, TONGUE_TIP_Y), TONGUE_Z)),
        add("post", box((BAND_BACK + TONGUE_T, BACK_X + POST_INTO_BORE), POST_Y, POST_Z)),
        # ±y の腕
        add("arm_plus", box((BAND_BACK, BAND_END[1]), (PLUS_Y_INNER, PLUS_Y_OUTER), BAND_Z)),
        add("arm_minus", box((BAND_BACK, BAND_END[-1]), (MINUS_Y_OUTER, MINUS_Y_INNER), BAND_Z)),
    ]
    # ひし形ピン。造形で最も下になる -x の角は、根元 (腕の内面) から 45° より立てて引き上げる。
    y = (PLUS_Y_INNER - PEG_LENGTH, PLUS_Y_INNER)
    for i, (hx, hz) in enumerate(HOLES):
        for sx, tx in ((-1, "minus_x"), (1, "plus_x")):
            for sz, tz in ((-1, "minus_z"), (1, "plus_z")):
                f.append(tri(f"peg_{i}_{tx}_{tz}", "y", (hx, hz), (tx, tz), (PEG_HALF, PEG_HALF_Z), y))
        f.append(tri(f"peg_{i}_lift", "z", (hx - PEG_HALF, y[0]), ("plus_x", "plus_y"), PEG_LIFT,
                     (hz - PEG_HALF_Z - 0.5, hz + PEG_HALF_Z + 0.5), "cut"))
    # 座ぐりネジへのドライバの通り道。腕の先まで抜き、造形で下を向く面を作らない。
    top = BAND_Z[1] + 1.0
    for (sx, sign) in SCREW_HEADS:
        tag = "plus" if sign > 0 else "minus"
        y = (PLUS_Y_INNER - 0.5, PLUS_Y_OUTER + 0.5) if sign > 0 else (MINUS_Y_OUTER - 0.5, MINUS_Y_INNER + 0.5)
        f.append(cut(f"driver_{tag}", box((sx - DRIVER_HOLE / 2, BAND_END[sign] + 1.0), y, (DRIVER_BOTTOM, top))))
    return tuple(f)


BAND_SNAP = dict(beam="tongue", hook="post")


# ---- ホルダをグリッパ座標へ置く ----
def to_gripper(feature):
    """カメラ座標の Feature をグリッパ座標へ。y 軸まわりに 180°、x 軸まわりに -(90 + TILT)° 回し、
    レンズ中心を LENS_POSITION に置く。"""
    turned = rotate_feature(feature, "y", 180)
    moved = translate_feature(turned, LENS_POSITION)
    return tilt_feature(moved, "x", -(90.0 + TILT), pivot=LENS_POSITION)


def to_camera(feature):
    """to_gripper の逆。グリッパ座標の Feature をカメラ座標へ。"""
    tilted = tilt_feature(feature, "x", 90.0 + TILT, pivot=LENS_POSITION)
    moved = translate_feature(tilted, tuple(-v for v in LENS_POSITION))
    return rotate_feature(moved, "y", 180)


def to_gripper_point(p):
    """to_gripper と同じ変換を点に施す。"""
    x, y, z = p
    s, c = math.sin(math.radians(TILT)), math.cos(math.radians(TILT))
    lx, ly, lz = LENS_POSITION
    return (lx - x, ly - y * s - z * c, lz - y * c + z * s)


# ---- 支柱 (グリッパ座標) ----
def convex_hull(points):
    pts = sorted(set(points))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def right_triangle_x(id, right, u, v, span):
    """x 軸に沿う直角三角柱。right は直角の頂点 (y, z)、u, v はそこから他の 2 頂点への (y, z) のベクトル。

    Chamfer の脚 (+y, ±z) を x 軸まわりに回して u, v に合わせる。"""
    a, b = math.hypot(*u), math.hypot(*v)
    angle = math.degrees(math.atan2(u[1], u[0]))
    # u を +y に合わせたとき v が +z と -z のどちらを向くか
    turn = u[0] * v[1] - u[1] * v[0]
    toward = ("plus_y", "plus_z" if turn > 0 else "minus_z")
    shape = Chamfer("x", right, (a, b), span, toward)
    return Feature(id, shape, "generic", "add", Rotation("x", angle, (0.0, right[0], right[1])))


def strut_polygon():
    points = [to_gripper_point((0.0, y, z))[1:] for y, z in STRUT_HOLDER_POINTS] + list(STRUT_BAND_POINTS)
    return convex_hull(points)


def strut_features():
    """凸多角形の断面を扇形に 3 角形へ分け、各 3 角形を最長辺への垂線で 2 つの直角三角形に分ける。"""
    poly = strut_polygon()
    span = (BAND_BACK, STRUT_X)
    f = []
    for i in range(1, len(poly) - 1):
        tri3 = (poly[0], poly[i], poly[i + 1])
        # 最長辺の対頂点から垂線を下ろす
        sides = [(math.dist(tri3[(k + 1) % 3], tri3[(k + 2) % 3]), k) for k in range(3)]
        _, k = max(sides)
        apex, p, q = tri3[k], tri3[(k + 1) % 3], tri3[(k + 2) % 3]
        d = (q[0] - p[0], q[1] - p[1])
        t = ((apex[0] - p[0]) * d[0] + (apex[1] - p[1]) * d[1]) / (d[0] ** 2 + d[1] ** 2)
        foot = (p[0] + t * d[0], p[1] + t * d[1])
        to_apex = (apex[0] - foot[0], apex[1] - foot[1])
        for j, end in enumerate((p, q)):
            to_end = (end[0] - foot[0], end[1] - foot[1])
            if math.hypot(*to_end) < 1e-6:
                continue
            f.append(right_triangle_x(f"strut_{i}{'ab'[j]}", foot, to_end, to_apex, span))
    return tuple(f)


def mount_features():
    return band_features() + strut_features() + tuple(to_gripper(f) for f in holder_features())


# ---- グリッパの胴体 (検査用) ----
def gripper_features():
    f = [add(f"body_{i}", box(x, y, BODY_Z), "base") for i, (x, y) in enumerate(BODY_BOXES)]
    for i, (hx, hz) in enumerate(HOLES):
        f.append(Feature(f"m3_{i}", Cylinder("y", (hx, hz), HOLE_DIAMETER / 2, (FACE_Y - HOLE_DEPTH, FACE_Y + 0.1)),
                         "mount", "cut"))
    f.append(Feature("bore", Cylinder("x", BORE, BORE_DIAMETER / 2, (BACK_X - 1.0, BORE_END)), "mount", "cut"))
    return tuple(f)


# ---- モデル ----
def plan(up):
    return ManufacturingPlan(id="fdm", process=FDM, source=FDM_SOURCE, orientation=Orientation(up=up))


FIT_RULES = ("valid_solid", "single_solid", "part_interference", "disassembly_path", "disassembly_separation",
             "snap_fit")


def fit_model(voxel_mm=0.5):
    mount = Part("mount", mount_features(), material="pla", manufacturing=(plan("plus_x"),), adopted="fdm")
    gripper = Part("gripper", gripper_features(), manufacturing=(plan("plus_z"),), adopted="fdm")
    step = Step("remove_mount", ("mount",), (Move("plus_y", SHIFT), Move("minus_x", "exit")), TONGUE_FIT)
    snap = SnapFit("band_tongue", part="mount", length_direction="plus_y", deflection="minus_x",
                   deflection_mm=TONGUE_DEFLECTION, mate="gripper", step="remove_mount", **BAND_SNAP)
    return Model(parts=(mount, gripper), materials=(PLA,), assembly=Assembly(steps=(step,)), snap_fits=(snap,),
                 policy=Policy(min_feature_mm=MIN_FEATURE, voxel_mm=voxel_mm, required=FIT_RULES))


def print_features():
    """造形の検査用に、マウントをカメラ座標で表した Feature。ホルダの 45° の面が格子に沿う。"""
    return holder_features() + tuple(to_camera(f) for f in band_features() + strut_features())


PRINT_RULES = ("feature_thickness", "valid_solid", "single_solid", "final_wall_thickness", "neck_section",
               "closed_cavity", "support_free")


def print_model(voxel_mm=0.3):
    """マウント単体の造形の検査。造形の上はカメラ座標の -x (グリッパ座標の +x)。"""
    mount = Part("mount", print_features(), material="pla", manufacturing=(plan("minus_x"),), adopted="fdm")
    return Model(parts=(mount,), materials=(PLA,),
                 policy=Policy(min_feature_mm=MIN_FEATURE, voxel_mm=voxel_mm, required=PRINT_RULES))


def pin_print_model(name, voxel_mm=0.2):
    """ピン単体の造形の検査。造形の上はカメラ座標の +x (頭の板は -x 側が平らで造形面に着く)。"""
    pin = Part(f"pin_{name}", pin_features(name), material="pla", manufacturing=(plan("plus_x"),), adopted="fdm")
    return Model(parts=(pin,), materials=(PLA,),
                 policy=Policy(min_feature_mm=MIN_FEATURE, voxel_mm=voxel_mm, required=PRINT_RULES))


def camera_model(voxel_mm=0.5, state="assembled"):
    """カメラ座標のホルダ・カメラ・ピン 2 本。ピンを抜き (+y へ)、カメラを -x へ抜く分解の経路と、ピンの返しの
    snap fit を検査する。"""
    holder = Part("holder", holder_features(state), material="pla", manufacturing=(plan("minus_x"),), adopted="fdm")
    camera = Part("camera", camera_features(), manufacturing=(plan("plus_z"),), adopted="fdm")
    pins = tuple(Part(f"pin_{n}", pin_features(n), material="pla", manufacturing=(plan("plus_x"),), adopted="fdm")
                 for n in PINS)
    steps = (Step("remove_pin_a", ("pin_a",), (Move("plus_y", "exit"),), PIN_FIT),
             Step("remove_pin_b", ("pin_b",), (Move("plus_y", "exit"),), PIN_FIT),
             Step("remove_camera", ("camera",), (Move("minus_x", "exit"),), CONTACT_GAP))
    snaps = pin_snaps("a", "remove_pin_a") + pin_snaps("b", "remove_pin_b")
    return Model(parts=(holder, camera) + pins, materials=(PLA,), assembly=Assembly(steps=steps), snap_fits=snaps,
                 policy=Policy(min_feature_mm=MIN_FEATURE, voxel_mm=voxel_mm, required=FIT_RULES))
