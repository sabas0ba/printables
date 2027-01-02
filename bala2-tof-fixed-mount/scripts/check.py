"""保存済み STL を validation.json の記録と照合する。typedsolid と OpenSCAD は不要。"""
import json

from common import OUT, PARTS, inspect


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
    checks = report["assembly_checks"]
    if any(checks["view_obstruction_points"].values()):
        raise SystemExit("記録上の視野の遮りがある")
    if checks["grove_cable"]["min_clearance_mm"] < 0.99:
        raise SystemExit("記録上のケーブルの隙間が足りない")
    if any(v["status"] == "fail" for v in checks["loads_3g"]["holder_fea"].values()):
        raise SystemExit("記録上の荷重の解析に失敗がある")
    print("Validated assembly checks")


if __name__ == "__main__":
    main()
