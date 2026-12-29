"""保存済み STL を validation.json の記録と照合する。typedsolid は不要。"""
import json

from common import OUT, PARTS, inspect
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
    checks = report["assembly_checks"]
    variants = checks["typedsolid"]["variants"]
    if len(variants) != 13 or any(item["failed"] for item in variants.values()):
        raise SystemExit("記録上の typedsolid の検査に失敗がある")
    sweep = checks["turn_sweep"]
    if tuple(sweep["range_deg"]) != params.TRAVEL_RANGE or sweep["min_clearance_mm"] < params.RUN_CLEARANCE:
        raise SystemExit("記録上の回転の範囲か隙間が足りない")
    if min(checks["stop_deg"]["plus_deg"], -checks["stop_deg"]["minus_deg"]) < params.MIN_TRAVEL_DEG:
        raise SystemExit("記録上のストッパの角度が足りない")
    foot = checks["foot"]
    if len(foot["variants"]) != 13 or foot["min_torque_over_friction"] < foot["required_ratio"]:
        raise SystemExit("記録上の回り止めが足りない")
    print("Validated assembly checks")


if __name__ == "__main__":
    main()
