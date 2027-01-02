"""カメラの保持の検査 (カメラ座標)。build.py から使う。

- 剛な当たり (板ばねを押し切った状態) のホルダとピンに対し、カメラ全体を ±x・±y・±z へ動かし、当たるまでの
  距離を測る。どの向きにも当たりがあれば、腕がどの姿勢でもカメラは抜けない。
- 蝶番 160・170・180 の軸のまわりに片側の剛体を回し、当たるまでの角度を測る (畳んだ台座が開かないこと)。
- 寸法の誤差の最大のカメラが、剛な当たりのホルダとピンに食い込まずに入ること。
- 板ばね 5 枚の押し込み量の範囲 (寸法の誤差の両端)、押し切ったときのひずみ、最小の押し付け力。
"""
import math

import cadquery as cq

import params as P
import model

STEP_MM, STEP_DEG = 0.25, 0.25
REACH_MM, REACH_DEG = 20.0, 30.0
TOLERANCE_MM, TOLERANCE_DEG = 0.01, 0.02
CONTACT_MM3 = 1e-3


def camera_boxes(y_scale=1.0, back_wall_shift=0.0, half_add=0.0):
    """グループごとのカメラの直方体 (カメラ座標の (min, max))。寸法の誤差を足した形も作る。"""
    out = {}
    for group, names in P.CAMERA_GROUPS.items():
        boxes = []
        for name in names:
            yb, d, half = P.CAMERA_PARTS[name]
            yb = (yb[0] * y_scale, yb[1] * y_scale)
            if name == "back_wall":
                d = (d[0], d[1] + back_wall_shift)
            bands = [(d[0], d[1], half)] if half is not None else model.front_bands(*d)
            for a, b, w in bands:
                w += half_add
                boxes.append(((-w, -yb[1], P.TOP - b), (w, -yb[0], P.TOP - a)))
        out[group] = boxes
    return out


def solid(boxes):
    solids = [cq.Solid.makeBox(*(hi[i] - lo[i] for i in range(3)), cq.Vector(*lo)) for lo, hi in boxes]
    shape = solids[0]
    for s in solids[1:]:
        shape = shape.fuse(s)
    return shape.clean()


class Obstacle:
    def __init__(self, shapes):
        self.shape = shapes[0]
        for s in shapes[1:]:
            self.shape = self.shape.fuse(s)

    def hits(self, shape):
        common = self.shape.intersect(shape)
        return common.Volume() > CONTACT_MM3


def first_contact(hits, step, reach, tolerance):
    """hits(t) が初めて真になる t (0 から step ずつ進め、二分法で詰める)。reach までなければ None。"""
    if hits(0.0):
        return 0.0
    lo, t = 0.0, step
    while t <= reach + 1e-9:
        if hits(t):
            hi = t
            while hi - lo > tolerance:
                mid = (lo + hi) / 2
                lo, hi = (lo, mid) if hits(mid) else (mid, hi)
            return round(hi, 3)
        lo, t = t, t + step
    return None


DIRECTIONS = {"plus_x": (1, 0, 0), "minus_x": (-1, 0, 0), "plus_y": (0, 1, 0), "minus_y": (0, -1, 0),
              "plus_z": (0, 0, 1), "minus_z": (0, 0, -1)}


def hinge_axis(name):
    axis, yb, d = P.HINGES[name]
    if axis == "z":
        return cq.Vector(0, -yb, 0), cq.Vector(0, 0, 1)
    return cq.Vector(0, -yb, P.TOP - d), cq.Vector(1, 0, 0)


HINGE_SIDES = {   # 蝶番の両側の剛体のまとまり
    "160": (("head",), ("base", "plate", "back_wall")),
    "170": (("head", "base"), ("plate", "back_wall")),
    "180": (("head", "base", "plate"), ("back_wall",)),
}


def translation_play(obstacle, camera):
    out = {}
    for name, d in DIRECTIONS.items():
        v = cq.Vector(*d)
        out[name] = first_contact(lambda t: obstacle.hits(camera.translate(v * t)), STEP_MM, REACH_MM, TOLERANCE_MM)
        print(f"camera play {name}: {out[name]}", flush=True)
    return out


def band_play(fit_shapes):
    """帯 (マウント全体) をグリッパに対して 6 方向へ動かし、また帯の中心を通る 3 軸のまわりに回したときの
    最初の当たり。舌は剛なものとする (ばねとして逃げるのは外すときだけ)。ひし形ピンの差し込み (PEG_LENGTH) より
    +y のがたが小さければ、荷重で帯がずれてもピンは穴から抜けない。"""
    obstacle = Obstacle([fit_shapes["gripper"]])
    mount = fit_shapes["mount"]
    out = {"translation_mm": {}, "rotation_deg": {}}
    for name, d in DIRECTIONS.items():
        v = cq.Vector(*d)
        out["translation_mm"][name] = first_contact(lambda t: obstacle.hits(mount.translate(v * t)),
                                                    STEP_MM, REACH_MM, TOLERANCE_MM)
    centre = cq.Vector((P.BAND_BACK + max(P.BAND_END.values())) / 2, 0, sum(P.BAND_Z) / 2)
    for name, axis in (("x", (1, 0, 0)), ("y", (0, 1, 0)), ("z", (0, 0, 1))):
        for sign, label in ((1, "plus"), (-1, "minus")):
            end = centre + cq.Vector(*axis)
            out["rotation_deg"][f"{name}_{label}"] = first_contact(
                lambda a: obstacle.hits(mount.rotate(centre, end, sign * a)), STEP_DEG, REACH_DEG, TOLERANCE_DEG)
    out["peg_length_mm"] = P.PEG_LENGTH
    print(f"band play: {out}", flush=True)
    return out


def hinge_play(obstacle, groups):
    out = {}
    for hinge, sides in HINGE_SIDES.items():
        origin, axis = hinge_axis(hinge)
        out[hinge] = {}
        for side in sides:
            shape = solid([b for g in side for b in groups[g]])
            for sign, label in ((1, "plus"), (-1, "minus")):
                key = f"{'+'.join(side)}_{label}"
                out[hinge][key] = first_contact(
                    lambda a: obstacle.hits(shape.rotate(origin, origin + axis, sign * a)),
                    STEP_DEG, REACH_DEG, TOLERANCE_DEG)
                print(f"hinge {hinge} {key}: {out[hinge][key]}", flush=True)
    return out


def largest_camera_fits(obstacle):
    """寸法の誤差の最大のカメラを、ばねが押し付ける側の剛な当たり (前の壁・天井・ピン A) へ寄せて置く。"""
    groups = camera_boxes(P.Y_SCALE_ERROR + 1.0, P.BACK_WALL_ERROR, P.X_ERROR)
    shape = solid([b for g in groups.values() for b in g])
    # 頭の -x の側をピン A の面に、前面を前の壁の内面に、上面を天井の内面に合わせる
    left = P.front_half(*P.PIN_A_D) + P.X_ERROR
    shift = cq.Vector(P.PIN_A_FACE + left, -P.FRONT_IN, -P.TOP_IN)
    placed = shape.translate(shift)
    common = obstacle.shape.intersect(placed).Volume()
    return {"y_scale": 1.0 + P.Y_SCALE_ERROR, "back_wall_lower_mm": P.BACK_WALL_ERROR,
            "half_width_added_mm": P.X_ERROR, "placed_shift_xyz_mm": [round(c, 3) for c in shift.toTuple()],
            "overlap_mm3": round(common, 4), "fits": common <= CONTACT_MM3}


# ---- 板ばね ----
def spring_rows():
    """(名前, 幅, 腕の長さ, 押し込み量の最小, 普段の最大, 押し切り)。押し切りはパッドの面が剛な当たりの面に
    来るとき (カメラがどれだけ強く押しても舌はそこで止まる)。"""
    rows = []
    for i, (tip, root) in enumerate(P.REAR_SPRINGS):
        arm = abs(root - (tip + P.PAD_LEAD + P.PAD_LEN / 2))
        lo = P.FRONT_IN + P.y_min(P.HEAD_DEPTH) - P.REAR_PAD
        hi = P.FRONT_IN + P.y_max(P.HEAD_DEPTH) - P.REAR_PAD
        rows.append((f"rear_{i}", P.REAR_SPRING_D[1] - P.REAR_SPRING_D[0], arm, lo, hi, P.REAR_IN - P.REAR_PAD))
    for i, ((y0, y1), tip, root) in enumerate(P.FLOOR_SPRINGS):
        arm = abs(root - (tip + P.PAD_LEAD + P.PAD_LEN / 2))
        # 頭の上面が天井 (TOP_IN) に当たる位置から、上板が天井の縁 (LIP_BOTTOM) に当たる位置までカメラは上下する
        lo = P.BACK_WALL_BOTTOM - P.BACK_WALL_ERROR + P.TOP_IN - P.FLOOR_PAD
        hi = P.BACK_WALL_BOTTOM + P.BACK_WALL_ERROR - P.FLOOR_PAD
        rows.append((f"floor_{i}", y1 - y0, arm, lo, hi, P.FLOOR_IN - P.FLOOR_PAD))
    arm = abs(sum(P.END_PAD_D) / 2 - P.END_SPRING_D[0])
    w = P.front_half(*P.END_PAD_D)
    lo = w - 2 * P.X_ERROR - P.PIN_A_GAP - P.END_PAD
    hi = w + 2 * P.X_ERROR - P.PIN_A_GAP - P.END_PAD
    rows.append(("end", P.END_SPRING_Y[1] - P.END_SPRING_Y[0], arm, lo, hi, P.END_WALL_IN - P.END_PAD))
    return rows


def spring_checks(youngs_mpa):
    out = {}
    t = P.SPRING_T
    for name, width, arm, lo, hi, full in spring_rows():
        rate = 3 * youngs_mpa * (width * t ** 3 / 12) / arm ** 3

        def strain(d):
            return 1.5 * t * d / arm ** 2
        out[name] = {"width_mm": round(width, 2), "thickness_mm": t, "arm_mm": round(arm, 2),
                     "preload_range_mm": [round(lo, 3), round(hi, 3)], "full_deflection_mm": round(full, 3),
                     "rate_n_per_mm": round(rate, 3), "min_force_n": round(rate * lo, 3),
                     "strain_at_max_preload": round(strain(hi), 5), "strain_at_full": round(strain(full), 5)}
    return out


def spring_forces(springs):
    """向きごとの最小の押し付け力の合計 (カメラ座標)。背面のばねはカメラを +y (前) へ、床のばねは +z (上) へ、
    端のばねは -x へ押す。"""
    total = {"plus_y": 0.0, "plus_z": 0.0, "minus_x": 0.0}
    for name, s in springs.items():
        key = "plus_y" if name.startswith("rear") else "plus_z" if name.startswith("floor") else "minus_x"
        total[key] += s["min_force_n"]
    return {k: round(v, 3) for k, v in total.items()}


def run(rigid_shapes):
    """rigid_shapes は model.camera_model(state="rigid") の typedsolid の結果の shapes。"""
    obstacle = Obstacle([rigid_shapes["holder"], rigid_shapes["pin_a"], rigid_shapes["pin_b"]])
    groups = camera_boxes()
    camera = solid([b for g in groups.values() for b in g])
    report = {"translation_play_mm": translation_play(obstacle, camera)}
    report["hinge_play_deg"] = hinge_play(obstacle, groups)
    report["largest_camera"] = largest_camera_fits(obstacle)
    report["springs"] = spring_checks(P.PLA_E_MPA)
    report["spring_min_force_n"] = spring_forces(report["springs"])
    return report
