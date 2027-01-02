"""荷重の通り道の断面の応力 (はりの式)。build.py から使う。

typedsolid の強度解析 (格子の有限要素) は、このマウントでは局所の細分の格子が上限を超えて評価できない
(格子 1 mm で 1200 万 cell 超) ため、組み上げた形 (グリッパ座標) を平面で切った実際の断面の面積・図心・
断面二次モーメントから、その先にある質量の慣性力による応力を求める。

断面は、その平面の片側に荷重 (カメラ・ホルダ・ピン)、反対側に支え (帯) がすべてある位置で取る。
- 支柱: 帯の腕と、ホルダの支柱側の稜線の間で、その稜線に平行な平面。
- ホルダの根元: 支柱の +x 面 (グリッパの x = STRUT_X)。ホルダの側 (帯の腕より外) の断面だけを使う。
- ピン A・B: 両側の壁で単純支持したはり。帯: ひし形ピン 2 本と背面の柱のせん断。
力は加速度の上限 × その先の質量 (dynamics.py) を、向きを球面上で振り、ホルダの外形の箱の角のうち断面の
図心から最も遠い点に掛ける (重心がどこでも大きい側)。応力は、軸力と 2 軸の曲げの垂直応力の断面の頂点での
最大、ねじりは薄肉の開断面 (J = Σ A t² / 3、t = 2A / 周長) の式、せん断は 2 V / A で見積もり、
von Mises の式で合わせる。各成分の最大を同じ点で足すので大きい側。
造形の層はグリッパの x に垂直なので、x に垂直な断面 (ホルダの根元) は層の間の強さ (Z の引張) と比べる。
"""
import math

import numpy as np
import cadquery as cq
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

import params as P
import model

DIRECTIONS = 2000


def sphere(n=DIRECTIONS):
    i = np.arange(n) + 0.5
    phi = np.arccos(1 - 2 * i / n)
    theta = math.pi * (1 + 5 ** 0.5) * i
    return np.stack([np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)], axis=1)


def cut(shape, origin, normal, size=400.0):
    """shape と平面の共通部分の面の一覧。"""
    plane = cq.Face.makePlane(size, size, cq.Vector(*origin), cq.Vector(*normal))
    common = BRepAlgoAPI_Common(shape.wrapped, plane.wrapped)
    common.Build()
    return cq.Shape.cast(common.Shape()).Faces()


def properties(faces, normal):
    """面の集まりの面積・図心・面内の 2 軸 (u, v) の断面二次モーメント・頂点・ねじり定数。"""
    n = np.asarray(normal, float) / np.linalg.norm(normal)
    u = np.cross(n, [1.0, 0, 0] if abs(n[0]) < 0.9 else [0, 1.0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    area = sum(f.Area() for f in faces)
    centre = sum(np.array(f.Center().toTuple()) * f.Area() for f in faces) / area
    inertia = np.zeros((3, 3))
    torsion = 0.0
    thickest = 0.0
    for f in faces:
        props = GProp_GProps()
        BRepGProp.SurfaceProperties_s(f.wrapped, props)
        m = props.MatrixOfInertia()           # 面の図心まわり
        tensor = np.array([[m.Value(i, j) for j in range(1, 4)] for i in range(1, 4)])
        d = np.array(f.Center().toTuple()) - centre
        tensor += f.Area() * (np.dot(d, d) * np.eye(3) - np.outer(d, d))   # 平行軸
        inertia += tensor
        perimeter = sum(e.Length() for e in f.Edges())
        t = 2 * f.Area() / perimeter
        torsion += f.Area() * t * t / 3
        thickest = max(thickest, t)
    # 面内の 2 軸の二次モーメント: I_uu = ∫ v² dA など (慣性テンソルは ∫ (r² I - r rᵀ) dA)
    second = np.trace(inertia) / 2 * np.eye(3) - inertia     # ∫ r rᵀ dA (面内)
    iuu, ivv, iuv = v @ second @ v, u @ second @ u, u @ second @ v
    vertices = np.array([vx.toTuple() for f in faces for vx in f.Vertices()])
    return {"area": area, "centre": centre, "n": n, "u": u, "v": v, "i_uu": iuu, "i_vv": ivv, "i_uv": iuv,
            "torsion": torsion, "thickness": thickest, "vertices": vertices}


def stress(prop, force_n, points):
    """全方向の力について、断面の最大の von Mises 相当応力 (MPa) とそのときの垂直応力。"""
    forces = sphere() * force_n
    r = max((np.asarray(p) - prop["centre"] for p in points), key=np.linalg.norm)
    moments = np.cross(r, forces)
    n, u, v = prop["n"], prop["u"], prop["v"]
    axial = forces @ n / prop["area"]
    mu, mv, mt = moments @ u, moments @ v, moments @ n
    det = prop["i_uu"] * prop["i_vv"] - prop["i_uv"] ** 2
    rel = prop["vertices"] - prop["centre"]
    pu, pv = rel @ u, rel @ v
    # u 軸まわりの M_u は v に比例する応力、v 軸まわりの M_v は -u に比例する応力 (図心の主軸でない一般の式)
    a = (mu[:, None] * prop["i_vv"] + mv[:, None] * prop["i_uv"]) / det
    b = (mv[:, None] * prop["i_uu"] + mu[:, None] * prop["i_uv"]) / det
    sigma = np.abs(axial[:, None] + a * pv[None, :] - b * pu[None, :]).max(axis=1)
    shear = 2 * np.linalg.norm(forces - np.outer(forces @ n, n), axis=1) / prop["area"]
    tau = np.abs(mt) * prop["thickness"] / prop["torsion"] + shear
    vm = np.sqrt(sigma ** 2 + 3 * tau ** 2)
    k = int(vm.argmax())
    return float(vm[k]), float(sigma[k]), float(tau[k]), float(np.linalg.norm(r))


def strut_plane():
    """ホルダの支柱側の稜線 (グリッパの y-z) に平行で、帯の腕の外の角とその稜線の中間を通る平面。"""
    near = [model.to_gripper_point((0.0, y, z))[1:] for y, z in P.STRUT_HOLDER_POINTS[:2]]
    edge = np.subtract(near[1], near[0])
    normal_yz = np.array([edge[1], -edge[0]]) / np.linalg.norm(edge)
    if normal_yz @ (np.mean(near, axis=0) - np.array([P.PLUS_Y_OUTER, P.BAND_Z[0]])) < 0:
        normal_yz = -normal_yz
    band = max(normal_yz @ np.array([y, z]) for y in (P.PLUS_Y_INNER, P.PLUS_Y_OUTER) for z in P.BAND_Z)
    holder = normal_yz @ np.asarray(near[0])
    offset = (band + holder) / 2
    point = normal_yz * offset
    return (0.0, point[0], point[1]), (0.0, normal_yz[0], normal_yz[1]), {"band_side": round(band, 2),
                                                                          "holder_side": round(holder, 2)}


def pin_stress(force_n):
    """ピン A・B を両側の壁で単純支持したはりとし、どこか 1 点に x の集中荷重が掛かるときの最大の曲げ応力
    (MPa)。軸 (幅 × 高さ 4 mm) の断面は中央の曲げモーメント F·L/4、爪 (2 本、間に切れ目) の断面はその根元で
    荷重が根元にあるときの F·s(L - s)/L で調べる。"""
    out = {}
    prong = (P.PIN_H - P.PIN_SLOT) / 2
    for name, (_, _, wall_out, width) in model.PINS.items():
        prong_modulus = 2 * prong * width ** 2 / 6    # x へ曲げる断面係数
        shaft_modulus = P.PIN_H * width ** 2 / 6
        support = P.FRONT_OUT + P.WALL / 2           # 前の壁の中心 (y_b)
        span = (wall_out - P.WALL / 2) - support
        root = wall_out + P.PIN_CATCH_GAP + P.PIN_BARB_L - P.PIN_PRONG_L - support
        shaft = force_n * span / 4 / shaft_modulus
        prongs = force_n * root * (span - root) / span / prong_modulus
        out[name] = {"span_mm": round(span, 2), "prong_root_from_support_mm": round(root, 2),
                     "shaft_bending_mpa": round(shaft, 2), "prong_root_bending_mpa": round(prongs, 2),
                     "max_bending_mpa": round(max(shaft, prongs), 2)}
    return out


def band_stress(force_n):
    """帯のひし形ピン 2 本と背面の柱のせん断応力 (MPa)。"""
    peg_area = 2 * P.PEG_HALF * P.PEG_HALF_Z        # ひし形の面積 = 対角の積 / 2
    post_area = (P.POST_Y[1] - P.POST_Y[0]) * (P.POST_Z[1] - P.POST_Z[0])
    return {"peg_shear_mpa": round(force_n / (2 * peg_area), 2), "post_shear_mpa": round(force_n / post_area, 2)}


def run(mount_shape, load_points, force_n, camera_force_n, safety_factor):
    """mount_shape はグリッパ座標のマウント。load_points はホルダの外形の箱の角 (mm)。force_n は
    支柱とホルダの根元の先にあるカメラ・マウント全体・ピンの慣性力の上限 (N)、camera_force_n はカメラだけの
    慣性力の上限 (ピンに掛かる)。帯のピンと柱にはマウント全体の力 force_n を掛ける。"""
    rows = {}
    origin, normal, gap = strut_plane()
    faces = cut(mount_shape, origin, normal)
    faces = [f for f in faces if f.Center().x < P.STRUT_X + 1e-3]
    prop = properties(faces, normal)
    vm, sigma, tau, lever = stress(prop, force_n, load_points)
    rows["strut"] = {"plane_offsets_mm": gap, "faces": len(faces), "area_mm2": round(prop["area"], 1),
                     "lever_mm": round(lever, 1), "max_von_mises_mpa": round(vm, 2),
                     "allowable_mpa": P.PLA_TENSILE_MPA}
    faces = cut(mount_shape, (P.STRUT_X + 0.01, 0, 0), (1.0, 0, 0))
    holder = [f for f in faces if f.BoundingBox().ymin > P.PLUS_Y_OUTER - 1.0]
    others = [f for f in faces if f not in holder]
    gap_to_band = min(h.distance(o) for h in holder for o in others) if others else None
    prop = properties(holder, (1.0, 0, 0))
    vm, sigma, tau, lever = stress(prop, force_n, load_points)
    rows["holder_root"] = {"faces": len(holder), "gap_to_band_mm": None if gap_to_band is None else round(gap_to_band, 2),
                           "area_mm2": round(prop["area"], 1), "lever_mm": round(lever, 1),
                           "max_von_mises_mpa": round(vm, 2), "max_normal_mpa": round(sigma, 2),
                           "allowable_mpa": P.PLA_TENSILE_Z_MPA}
    pins = pin_stress(camera_force_n)
    rows["pins"] = {"max_bending_mpa": max(v["max_bending_mpa"] for v in pins.values()), "detail": pins,
                    "allowable_mpa": P.PLA_TENSILE_MPA}
    band = band_stress(force_n)
    rows["band_pegs_and_post"] = {"max_von_mises_mpa": round(math.sqrt(3) * max(band.values()), 2),
                                  "shear_mpa": band, "allowable_mpa": P.PLA_TENSILE_MPA}
    rows["pins"]["max_von_mises_mpa"] = rows["pins"]["max_bending_mpa"]
    for row in rows.values():
        row["safety_factor"] = round(row["allowable_mpa"] / row["max_von_mises_mpa"], 2)
    rows["required_safety_factor"] = safety_factor
    rows["passes"] = all(r["safety_factor"] >= safety_factor for k, r in rows.items() if isinstance(r, dict))
    return rows
