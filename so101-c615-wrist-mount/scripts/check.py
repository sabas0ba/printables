"""保存済みの STL を validation.json の記録と照合する。typedsolid と上流データは使わない。"""
import json

from common import OUT, PARTS, inspect


def main():
    report = json.loads((OUT / "validation.json").read_text(encoding="utf-8"))
    for name, quantity in PARTS.items():
        actual = inspect(OUT / f"{name}.stl")
        for key, value in actual.items():
            if report[name][key] != value:
                raise SystemExit(f"{name}: validation.json の {key} が STL と一致しない")
        if report[name]["quantity"] != quantity:
            raise SystemExit(f"{name}: validation.json の quantity が一致しない")
        print(f"Validated snapshot: {name}")
    if report["failures"]:
        raise SystemExit("記録上の検査に失敗がある: " + ", ".join(report["failures"]))
    models = report["typedsolid"]["models"]
    expected = ["camera", "fit", "pin_a", "pin_b", "print", "rigid"]
    if sorted(models) != expected:
        raise SystemExit(f"記録上の typedsolid の検査が {len(expected)} つそろっていない")
    print("Validated checks")


if __name__ == "__main__":
    main()
