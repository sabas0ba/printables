"""保存済み STL を validation.json の記録と照合する。OpenSCAD は不要。"""
import hashlib
import json

from build import ASSEMBLY, ASSEMBLY_MESHES, MIN_SWEEP, OUT, PARTS, inspect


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
    if any(checks["interference"].values()):
        raise SystemExit("記録上の干渉がある")
    if any(item["view_obstruction_points"] for item in checks["tilts"].values()):
        raise SystemExit("記録上の視野の遮りがある")
    limits = checks["tilt_range"]
    if min(limits["up_deg"], limits["down_deg"]) < MIN_SWEEP:
        raise SystemExit("記録上の首振り範囲が足りない")
    print("Validated assembly checks")


if __name__ == "__main__":
    main()
