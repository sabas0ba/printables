"""typedsolid で 2 組の台座と回転板を作って検査し、STL と validation.json を出力する。

リポジトリのルートで、typedsolid の開発環境の Python から実行する (README 参照)。組 A は新しい台座 base と
回転板 platter、組 B は PR 21 で印刷済みの台座 old-base (STL は印刷したものをそのまま収め、出力しない) と
回転板 platter-old-base。組ごとに次を検査する。

- typedsolid の検査 (造形・干渉・相手部品との重なり・組み立ての経路・回転)。本体の底面の公称と想定範囲の
  四隅、四隅では左右の壁に寄せた位置も含めた 13 通り。
- 本体の底面を長円柱 (実形状) として置き、受け皿の前後の斜面に載る高さと、受け皿の中で回したときに
  持ち上がる量を OCCT で求める。持ち上げに要するトルクを、すべり面の摩擦トルクと比べる。
- 回転板を 1° 刻みで回し、軸受 (すべり面) を除いた台座との最小距離を OCCT の厳密な距離で求める。
  ストッパに当たる角度を二分法で求める。組 B の台座は実形状 (old_base.py) で見る。
- ケーブル (cable.py): 軸の中と回転板・台座の溝の経路、プラグの先から受け皿の後ろの床への回り込み (ジャックの
  位置・底面・プラグの長さと高さの 156 通り) が曲げ半径 4D 以上で部品と重ならず、回転中に相手の部品と
  RUN_CLEARANCE 以上離れること。ねじれの量を報告する。
- 荷重 (loads.py): 本体の重さでの回転板の応力とたわみ (typedsolid の線形弾性解析)、転倒角、押したときと画面を
  触ったときの浮き・回り出しの力。
- 組 B の台座の実形状が、収めた old-base.stl と一致すること。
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
from old_base import old_base
import cable
import hold
import loads

TYPEDSOLID_REV = "b9a44eebcc716d8ddf0f57c3e8bf44da5f8b4da8"
STL_TOLERANCE = (0.01, 0.1)   # 印刷用 STL の弦の誤差 (mm) と角度の誤差 (rad)
VOXEL = 0.25                  # mm, typedsolid の造形検査の格子
SWEEP_STEP = 1.0              # deg
CABLE_STEP = 4.0              # deg, ケーブルの管と相手の部品の距離を見る回転の刻み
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
def run_checks(kit):
    results, summary = {}, {}
    for name, width, depth, shift in model.variants():
        result = build(model.foot_model(kit, width, depth, shift, VOXEL), cache_dir=WORK / "typedsolid-cache")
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
            raise SystemExit(f"typedsolid の検査に失敗 ({kit.name} {name}):\n" + "\n".join(failed))
        results[name] = result
        print(f"Passed typedsolid checks: {kit.name} {name}", flush=True)
    return results, summary


# ---- 本体の底面 ----
def foot_report(kit, platter, platter_mass_g):
    """底面が前後の斜面に載ること、受け皿の中で回すと持ち上がる量と、それに要するトルク。

    持ち上がりは hold.py で、底面の左右・前後のずれを自由にして (回転の中心を決めずに) 求める。
    """
    seat = kit.seat
    weight = P.HUB_MASS_G / 1000 * GRAVITY
    r_in, r_out = kit.land
    r_eff = 2 / 3 * (r_out ** 3 - r_in ** 3) / (r_out ** 2 - r_in ** 2)
    friction = P.FRICTION * (weight + platter_mass_g / 1000 * GRAVITY) * r_eff / 1000
    front = cq.Solid.makeBox(400, 200, 100, pnt=cq.Vector(-200, 0, 0))
    rear = cq.Solid.makeBox(400, 200, 100, pnt=cq.Vector(-200, -200, 0))
    seated_items = {}
    for name, width, depth, shift in model.variants():
        rest = seat.deck_z + seat.rest_height(depth)
        seated = foot_solid(width, depth, rest + 0.02, shift)
        assert overlap(seated, platter) < OVERLAP, (name, "底面が受け皿と重なる")
        lowered = foot_solid(width, depth, rest - 0.2, shift).intersect(platter)
        touch = {"front": overlap(lowered, front) > OVERLAP, "rear": overlap(lowered, rear) > OVERLAP}
        assert all(touch.values()), (name, "底面が前後の斜面の両方に載らない", touch)
        seated_items[name] = {"rest_height_above_deck_mm": round(seat.rest_height(depth), 3),
                              "side_play_mm": round(P.side_play(width) - abs(shift), 3)}
    held = hold.hold_report(kit, platter, friction, weight)
    for name, item in held["variants"].items():
        assert item["torque_over_friction"] >= HOLD_RATIO, (kit.name, name, item)
    return {"seat_slope_deg": round(seat.slope_deg, 3), "friction": P.FRICTION,
            "rear_slope_kept_in_plug_opening_mm": round(seat.keep_height, 3),
            "land_radius_mm": [r_in, r_out], "land_effective_radius_mm": round(r_eff, 2),
            "friction_torque_Nm": round(friction, 4), "required_ratio": HOLD_RATIO,
            "seated": seated_items, "hold": held,
            "worst_variant": held["worst_variant"], "min_torque_over_friction": float(held["min_torque_over_friction"])}


# ---- 回転 ----
def running_base(kit, base):
    """すべり面 (軸受) を除いた台座。中心の軸のうちすべり面の高さより上は残す。"""
    z0 = kit.base_top - 0.1
    mask = cq.Solid.makeCylinder(kit.land[1] + 0.5, kit.base_top + kit.gap + 0.5 - z0, pnt=cq.Vector(0, 0, z0))
    return base.cut(mask)


def stop_angle(platter, base, sign):
    """回転板のストッパ (組 A はタブ、組 B は歯) が台座のストッパに当たる角度 (二分法)。"""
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


def fine_sweep(kit, platter, base):
    moving = running_base(kit, base)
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


def check_old_base(base):
    """収めた old-base.stl が PR 21 の STL のままで、実形状 (old_base.py) と一致すること。"""
    path = OUT / "old-base.stl"
    record = inspect(path)
    assert record["sha256"] == P.OLD_BASE_STL_SHA256, "old-base.stl が PR 21 の STL と違う"
    points = np.unique(np.round(triangles(path).reshape(-1, 3), 5), axis=0)
    shell = cq.Shell.makeShell(base.Faces())
    worst = 0.0
    for p in points[:: max(1, len(points) // 1500)]:
        worst = max(worst, distance(cq.Vertex.makeVertex(*map(float, p)), shell))
    bb = base.BoundingBox()
    low, high = points.min(axis=0), points.max(axis=0)
    size_error = float(np.abs(np.array([bb.xlen, bb.ylen, bb.zlen]) - (high - low)).max())
    volume_error = abs(record["solid_volume_cm3"] * 1000 - base.Volume()) / base.Volume()
    assert worst < 1e-3 and size_error < 0.1 and volume_error < 0.005, (worst, size_error, volume_error)
    return record, {"stl_vertex_to_model_max_mm": round(worst, 6), "size_difference_max_mm": round(size_error, 3),
                    "volume_difference_ratio": round(volume_error, 5)}


def kit_checks(kit, report):
    """組 kit を作って検査し、STL を書き、report に部品の記録を足して組の検査の結果を返す。"""
    results, checks = run_checks(kit)
    shapes = results[model.variants()[0][0]].shapes
    base_file, platter_file = kit.files
    platter = shapes["platter"]
    if kit.name == "printed":
        base = old_base()
        record, match = check_old_base(base)
        report[base_file] = {"quantity": PARTS[base_file], "print_z_shift_mm": 0.0, **record,
                             "source": "PR 21 で出力して印刷した base.stl", "model_match": match}
        print(f"Validated: {base_file} {match}", flush=True)
        outputs = {platter_file: platter}
    else:
        base = shapes["base"]
        outputs = {base_file: base, platter_file: platter}
    for part, shape in outputs.items():
        target = OUT / f"{part}.stl"
        placed, shift = to_print(shape)
        write_stl(placed, target)
        report[part] = {"quantity": PARTS[part], "print_z_shift_mm": round(shift, 6), **inspect(target)}
        print(f"Validated: {part}", flush=True)

    mass = {part: print_mass(triangles(OUT / f"{part}.stl")) for part in kit.files}
    solid_mass = {part: round(volume(triangles(OUT / f"{part}.stl")) / 1000 * P.PLA_DENSITY, 1) for part in kit.files}
    feet = foot_report(kit, platter, solid_mass[platter_file])
    sweep = fine_sweep(kit, platter, base)
    print(f"Sweep {kit.name}: {sweep['min_clearance_mm']} mm at {sweep['at_deg']} deg", flush=True)
    assert sweep["min_clearance_mm"] >= P.RUN_CLEARANCE, sweep
    stops = {"plus_deg": stop_angle(platter, base, 1), "minus_deg": -stop_angle(platter, base, -1)}
    assert min(stops["plus_deg"], -stops["minus_deg"]) >= P.MIN_TRAVEL_DEG, stops
    angles = np.arange(P.TRAVEL_RANGE[0], P.TRAVEL_RANGE[1] + 1e-9, CABLE_STEP)
    cables = cable.cable_report(kit, platter, base, distance, overlap, turned, angles)
    print(f"Cable {kit.name}: {json.dumps(cables, ensure_ascii=False)}", flush=True)
    load = loads.load_report(kit, platter, base, mass[platter_file], mass[base_file], feet["friction_torque_Nm"],
                             WORK / "typedsolid-cache")
    print(f"Loads {kit.name}: {json.dumps(load, ensure_ascii=False)}", flush=True)
    # 本体を押して回転板がすべり面の外縁を支点に傾いたとき、下面の外周が台座の上面に当たるまでの角度の上限
    tilt = np.degrees(np.arctan(kit.gap / (kit.edge_radius - kit.land[1])))
    return {
        "files": list(kit.files),
        "typedsolid": {"revision": typedsolid_revision(), "variants": checks},
        "foot": feet,
        "turn_sweep": sweep,
        "stop_deg": stops,
        "cable": cables,
        "loads": load,
        "max_platter_tilt_deg": round(float(tilt), 2),
        "mass_g": {"base_print_estimate": mass[base_file], "platter_print_estimate": mass[platter_file],
                   "base_solid": solid_mass[base_file], "platter_solid": solid_mass[platter_file],
                   "hub": P.HUB_MASS_G},
    }


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    OUT.mkdir(exist_ok=True)
    WORK.mkdir(parents=True, exist_ok=True)
    typedsolid_revision()
    report = {}
    kits = {kit.name: kit_checks(kit, report) for kit in model.KITS}
    report = {part: report[part] for part in PARTS}
    report["assembly_checks"] = kits
    (OUT / "validation.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    for name, checks in kits.items():
        summary = {k: v for k, v in checks.items() if k not in ("typedsolid",)}
        summary["foot"] = {k: v for k, v in checks["foot"].items() if k not in ("seated", "hold")}
        print(name, json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
