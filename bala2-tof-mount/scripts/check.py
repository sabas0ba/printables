"""保存済み STL を validation.json の記録と照合する。typedsolid と OpenSCAD は不要。"""
import hashlib
import json

from common import ASSEMBLY, ASSEMBLY_MESHES, OUT, PARTS, inspect
import params


def main():
    report = json.loads((OUT / "validation.json").read_text(encoding="utf-8"))
    for part, quantity in PARTS.items():
        actual = inspect(OUT / f"{part}.stl")
        for key, value in actual.items():
            if report[part][key] != value:
                raise SystemExit(f"{part}: validation.json の {key} が STL と一致しない")
        if report[part]["quantity"] != quantity:
            raise SystemExit(f"{part}: validation.json の quantity が一致しない")
        print(f"Validated snapshot: {part}")
    if sorted(report["assembly_meshes"]) != sorted(ASSEMBLY_MESHES):
        raise SystemExit("validation.json の組立メッシュの一覧が一致しない")
    for name, digest in report["assembly_meshes"].items():
        if hashlib.sha256((ASSEMBLY / f"{name}.stl").read_bytes()).hexdigest() != digest:
            raise SystemExit(f"assembly/{name}.stl が validation.json と一致しない")
    print("Validated assembly meshes")
    checks = report["assembly_checks"]
    variants = checks["typedsolid"]["variants"]
    if len(variants) != 4 or any(item["failed"] for item in variants.values()):
        raise SystemExit("記録上の typedsolid の検査に失敗がある")
    if any(item["view_obstruction_points"] for item in checks["tilts"].values()):
        raise SystemExit("記録上の視野の遮りがある")
    sweep = checks["tilt_sweep"]
    if (tuple(sweep["range_deg"]) != params.TILT_RANGE or len(sweep["variants"]) != 4
            or sweep["min_clearance_mm"] < params.TILT_CLEARANCE):
        raise SystemExit("記録上の首振りの範囲か隙間が足りない")
    print("Validated assembly checks")


if __name__ == "__main__":
    main()
