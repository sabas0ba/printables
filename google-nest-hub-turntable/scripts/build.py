"""typedsolid で台座と回転板を作って検査し、STL と validation.json を出力する。

リポジトリのルートで、typedsolid の開発環境の Python から実行する (README 参照)。

検査の内容:
- typedsolid の検査 (造形・干渉・相手部品との重なり・組み立ての経路・回転)。本体の底面の公称と想定範囲の
  四隅、四隅では左右の壁に寄せた位置も含めた 13 通り。
- 本体の底面を長円柱 (実形状) として置き、受け皿の前後の斜面に載る高さと、受け皿の中で回したときに
  持ち上がる量を OCCT で求める。持ち上げに要するトルクを、すべり面の摩擦トルクと比べる。
- 回転板を 1° 刻みで回し、軸受 (すべり面) を除いた台座との最小距離を OCCT の厳密な距離で求める。
  ストッパに当たる角度を二分法で求める。
- 質量の概算。
"""
import argparse
import json
from pathlib import Path
import subprocess

import numpy as np
import cadquery as cq
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
import typedsolid
from typedsolid.cadquery import build

from common import OUT, PARTS, WORK, inspect, triangles, volume
import params as P
import model

TYPEDSOLID_REV = "b9a44eebcc716d8ddf0f57c3e8bf44da5f8b4da8"
STL_TOLERANCE = (0.01, 0.1)   # 印刷用 STL の弦の誤差 (mm) と角度の誤差 (rad)
VOXEL = 0.25                  # mm, typedsolid の造形検査の格子
SWEEP_STEP = 1.0              # deg
GRAVITY = 9.81
OVERLAP = 1e-3                # mm3, 重なりとみなさない体積
HOLD_RATIO = 2.0              # 本体を受け皿の中で回すのに要するトルクを、回転板の摩擦トルクの何倍以上にするか


# ---- 環境 ----
def typedsolid_revision():
    """typedsolid が固定した版の、変更のない checkout であることを確かめる。"""
    root = Path(typedsolid.__file__).resolve().parents[2]
    git = ["git", "-C", str(root)]
    rev = subprocess.run([*git, "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
    dirty = subprocess.run([*git, "status", "--porcelain", "--", "python", "crates"], capture_output=True,
                           text=True, check=True).stdout.strip()
    if rev != TYPEDSOLID_REV or dirty:
        raise SystemExit(f"typedsolid は {TYPEDSOLID_REV} の変更のない checkout を使う (現在 {rev}"
                         f"{'、変更あり' if dirty else ''})")
    return rev


# ---- 形状の操作 ----
def distance(a, b):
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    assert d.IsDone(), "距離を計算できない"
    return float(d.Value())


def overlap(a, b):
    return a.intersect(b).Volume()


def turned(shape, deg):
    return shape if deg == 0 else shape.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), deg)


def to_print(shape):
    """印刷姿勢 (plus_z) のまま最下点を z = 0 に置く。z の移動量も返す。"""
    low = shape.BoundingBox(tolerance=1e-6).zmin
    return shape.translate(cq.Vector(0, 0, -low)), -low


def write_stl(shape, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    ok = shape.exportStl(str(path), tolerance=STL_TOLERANCE[0], angularTolerance=STL_TOLERANCE[1], ascii=True)
    assert ok, path


def foot_solid(width, depth, z, shift_x=0.0, deg=0.0, height=P.SCREEN_LIFT):
    """本体の底面の長円柱。中心 (shift_x, 0)、下面 z、本体の中心まわりに deg 回したもの。"""
    solid = (cq.Workplane("XY", origin=(0, 0, z)).slot2D(width, depth).extrude(height).val())
    solid = solid.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), deg)
    return solid.translate(cq.Vector(shift_x, 0, 0))


# ---- typedsolid の検査 ----
def run_checks():
    results, summary = {}, {}
    for name, width, depth, shift in model.variants():
        result = build(model.foot_model(width, depth, shift, VOXEL), cache_dir=WORK / "typedsolid-cache")
        checks = result.report["checks"]
        failed = [f"{c['rule']} {c.get('target', '')}: {c['message']}" for c in checks if c["status"] == "fail"]
        summary[name] = {
            "foot_mm": [width, depth], "shift_x_mm": round(shift, 3), "voxel_mm": VOXEL,
            "passed": sum(c["status"] == "pass" for c in checks),
            "failed": len(failed),
            "not_evaluated": sorted({c["rule"] for c in checks if c["status"] == "not_evaluated"}),
            "mechanism_motion": [c["message"] for c in checks if c["rule"] == "mechanism_motion"],
        }
        if failed:
            raise SystemExit(f"typedsolid の検査に失敗 ({name}):\n" + "\n".join(failed))
        results[name] = result
        print(f"Passed typedsolid checks: {name}", flush=True)
    return results, summary


# ---- 本体の底面 ----
def lift_for(platter, width, depth, shift, deg):
    """底面を deg 回したとき、受け皿と重ならない最も低い高さの、回す前の高さからの上がり (二分法)。"""
    rest = P.DECK_Z + P.rest_height(depth)
    low, high = -0.05, 12.0
    clear = lambda dz: overlap(foot_solid(width, depth, rest + dz, shift, deg), platter) < OVERLAP
    assert clear(high), (width, depth, deg)
    for _ in range(30):
        mid = (low + high) / 2
        if clear(mid):
            high = mid
        else:
            low = mid
    return high


def foot_report(platter, platter_mass_g):
    """底面が前後の斜面に載ること、受け皿の中で回すと持ち上がる量と、それに要するトルク。"""
    weight = P.HUB_MASS_G / 1000 * GRAVITY
    r_in, r_out = P.BORE_RADIUS, P.LAND_RADIUS
    r_eff = 2 / 3 * (r_out ** 3 - r_in ** 3) / (r_out ** 2 - r_in ** 2)
    friction = P.FRICTION * (weight + platter_mass_g / 1000 * GRAVITY) * r_eff / 1000
    front = cq.Solid.makeBox(400, 200, 100, pnt=cq.Vector(-200, 0, 0))
    rear = cq.Solid.makeBox(400, 200, 100, pnt=cq.Vector(-200, -200, 0))
    items = {}
    for name, width, depth, shift in model.variants():
        rest = P.DECK_Z + P.rest_height(depth)
        seated = foot_solid(width, depth, rest + 0.02, shift)
        assert overlap(seated, platter) < OVERLAP, (name, "底面が受け皿と重なる")
        lowered = foot_solid(width, depth, rest - 0.2, shift).intersect(platter)
        touch = {"front": overlap(lowered, front) > OVERLAP, "rear": overlap(lowered, rear) > OVERLAP}
        assert all(touch.values()), (name, "底面が前後の斜面の両方に載らない", touch)
        lifts = {f"{deg:+.0f}": round(lift_for(platter, width, depth, shift, deg), 3) for deg in (-2, -1, 1, 2)}
        # 1° 回すのに底面を持ち上げる仕事から求めた、回すのに要するトルク (弱い向き)
        torque = weight * min(lifts["+1"], lifts["-1"]) / 1000 / np.radians(1.0)
        ratio = torque / friction
        assert ratio >= HOLD_RATIO, (name, ratio)
        items[name] = {"rest_height_above_deck_mm": round(P.rest_height(depth), 3),
                       "side_play_mm": round(P.side_play(width) - abs(shift), 3),
                       "lift_by_turn_deg_mm": lifts, "turn_torque_Nm": round(torque, 3),
                       "torque_over_friction": round(ratio, 2)}
        print(f"Foot {name}: lift {lifts}, torque/friction {ratio:.2f}", flush=True)
    worst = min(items, key=lambda k: items[k]["torque_over_friction"])
    return {"friction": P.FRICTION, "land_effective_radius_mm": round(r_eff, 2),
            "friction_torque_Nm": round(friction, 4), "required_ratio": HOLD_RATIO,
            "worst_variant": worst, "min_torque_over_friction": items[worst]["torque_over_friction"],
            "variants": items}


# ---- 回転 ----
def running_base(base):
    """すべり面 (軸受) を除いた台座。中心の軸のうちすべり面の高さより上は残す。"""
    mask = cq.Solid.makeCylinder(P.LAND_RADIUS + 0.5, P.PLATTER_Z0 + 0.5 - (P.BASE_TOP - 0.1),
                                 pnt=cq.Vector(0, 0, P.BASE_TOP - 0.1))
    return base.cut(mask)


def stop_angle(platter, base, sign):
    """回転板のタブが台座の柱に当たる角度 (二分法)。"""
    low, high = P.MIN_TRAVEL_DEG, 180.0
    assert overlap(turned(platter, sign * low), base) < OVERLAP
    assert overlap(turned(platter, sign * high), base) > OVERLAP
    for _ in range(25):
        mid = (low + high) / 2
        if overlap(turned(platter, sign * mid), base) < OVERLAP:
            low = mid
        else:
            high = mid
    return round(low, 3)


def fine_sweep(platter, base):
    moving = running_base(base)
    angles = np.arange(P.TRAVEL_RANGE[0], P.TRAVEL_RANGE[1] + 1e-9, SWEEP_STEP)
    gaps = [distance(turned(platter, float(a)), moving) for a in angles]
    at = float(angles[int(np.argmin(gaps))])
    return {"range_deg": list(P.TRAVEL_RANGE), "step_deg": SWEEP_STEP, "required_clearance_mm": P.RUN_CLEARANCE,
            "min_clearance_mm": round(min(gaps), 3), "at_deg": at,
            "clearance_by_22deg_mm": {f"{a:g}": round(g, 2) for a, g in zip(angles, gaps) if a % 22 == 0}}


def print_mass(tris, shell=1.2, infill=0.15, voxel=0.5):
    """外殻 shell mm を中実、内部を infill の割合とみなした印刷質量の概算 (g)。"""
    low = tris.reshape(-1, 3).min(axis=0) - voxel
    high = tris.reshape(-1, 3).max(axis=0) + voxel
    nx, ny, nz = np.ceil((high - low) / voxel).astype(int)
    xs = low[0] + (np.arange(nx) + 0.5) * voxel + 1.3e-4
    ys = low[1] + (np.arange(ny) + 0.5) * voxel + 1.7e-4
    zs = low[2] + (np.arange(nz) + 0.5) * voxel
    hits = [[[] for _ in range(ny)] for _ in range(nx)]
    for a, b, c in tris:
        d = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(d) < 1e-12:
            continue
        i0, i1 = np.searchsorted(xs, [min(a[0], b[0], c[0]), max(a[0], b[0], c[0])])
        j0, j1 = np.searchsorted(ys, [min(a[1], b[1], c[1]), max(a[1], b[1], c[1])])
        if i0 >= i1 or j0 >= j1:
            continue
        gx, gy = np.meshgrid(xs[i0:i1], ys[j0:j1], indexing="ij")
        l1 = ((b[1] - c[1]) * (gx - c[0]) + (c[0] - b[0]) * (gy - c[1])) / d
        l2 = ((c[1] - a[1]) * (gx - c[0]) + (a[0] - c[0]) * (gy - c[1])) / d
        l3 = 1 - l1 - l2
        inside = (l1 >= 0) & (l2 >= 0) & (l3 >= 0)
        z = l1 * a[2] + l2 * b[2] + l3 * c[2]
        for i, j in zip(*np.nonzero(inside)):
            hits[i0 + i][j0 + j].append(z[i, j])
    filled = np.zeros((nx, ny, nz), dtype=bool)
    for i in range(nx):
        for j in range(ny):
            zz = sorted(hits[i][j])
            for k in range(0, len(zz) - 1, 2):
                filled[i, j] |= (zs > zz[k]) & (zs < zz[k + 1])
    core = filled.copy()
    for _ in range(int(round(shell / voxel))):
        eroded = core.copy()
        for axis in range(3):
            for step in (1, -1):
                eroded &= np.roll(core, step, axis=axis)
        core = eroded
    shell_cm3 = (filled & ~core).sum() * voxel ** 3 / 1000
    core_cm3 = core.sum() * voxel ** 3 / 1000
    return round(float((shell_cm3 + infill * core_cm3) * P.PLA_DENSITY), 1)


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    OUT.mkdir(exist_ok=True)
    WORK.mkdir(parents=True, exist_ok=True)
    rev = typedsolid_revision()
    results, checks = run_checks()
    shapes = results[model.variants()[0][0]].shapes
    base, platter = shapes["base"], shapes["platter"]

    report = {}
    for part, quantity in PARTS.items():
        target = OUT / f"{part}.stl"
        placed, shift = to_print(shapes[part])
        write_stl(placed, target)
        report[part] = {"quantity": quantity, "print_z_shift_mm": round(shift, 6), **inspect(target)}
        print(f"Validated: {part}", flush=True)

    mass = {part: print_mass(triangles(OUT / f"{part}.stl")) for part in PARTS}
    solid_mass = {part: round(volume(triangles(OUT / f"{part}.stl")) / 1000 * P.PLA_DENSITY, 1) for part in PARTS}
    feet = foot_report(platter, solid_mass["platter"])
    sweep = fine_sweep(platter, base)
    print(f"Sweep: {sweep['min_clearance_mm']} mm at {sweep['at_deg']} deg", flush=True)
    assert sweep["min_clearance_mm"] >= P.RUN_CLEARANCE, sweep
    stops = {"plus_deg": stop_angle(platter, base, 1), "minus_deg": -stop_angle(platter, base, -1)}
    assert min(stops["plus_deg"], -stops["minus_deg"]) >= P.MIN_TRAVEL_DEG, stops
    # 本体を押して回転板が傾いたとき、外周が台座の上面に当たるまでの角度 (軸と穴の隙間を含む)
    tilt = np.degrees(np.arctan((P.LAND_HEIGHT + P.BORE_CLEARANCE * P.LAND_HEIGHT / P.LAND_RADIUS)
                                / P.PLATTER_RADIUS))

    report["assembly_checks"] = {
        "typedsolid": {"revision": rev, "variants": checks},
        "foot": feet,
        "turn_sweep": sweep,
        "stop_deg": stops,
        "max_platter_tilt_deg": round(float(tilt), 2),
        "mass_g": {"base_print_estimate": mass["base"], "platter_print_estimate": mass["platter"],
                   "base_solid": solid_mass["base"], "platter_solid": solid_mass["platter"],
                   "hub": P.HUB_MASS_G},
    }
    (OUT / "validation.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    summary = {k: v for k, v in report["assembly_checks"].items() if k not in ("typedsolid",)}
    summary["foot"] = {k: v for k, v in feet.items() if k != "variants"}
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
