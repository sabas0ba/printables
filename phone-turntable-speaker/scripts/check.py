"""Check the saved STLs against output/validation.json. Needs neither typedsolid nor CadQuery."""
import hashlib
import json

from common import ASSEMBLY, ASSEMBLY_MESHES, OUT, PARTS, inspect
import params as P


def main():
    report = json.loads((OUT / "validation.json").read_text(encoding="utf-8"))
    for part, quantity in PARTS.items():
        recorded = report["printing"][part]
        for key, value in inspect(OUT / f"{part}.stl").items():
            if recorded[key] != value:
                raise SystemExit(f"{part}: {key} in validation.json does not match the STL")
        if recorded["quantity"] != quantity:
            raise SystemExit(f"{part}: quantity in validation.json does not match")
        print(f"Validated snapshot: {part}")
    if sorted(report["assembly_meshes"]) != sorted(ASSEMBLY_MESHES):
        raise SystemExit("the assembled meshes in validation.json do not match the list")
    for name, digest in report["assembly_meshes"].items():
        if hashlib.sha256((ASSEMBLY / f"{name}.stl").read_bytes()).hexdigest() != digest:
            raise SystemExit(f"assembly/{name}.stl does not match validation.json")
    print("Validated assembly meshes")
    variants = report["typedsolid"]["variants"]
    if len(variants) != 1 + len(P.PHONE_BOXES) or any(v["failed"] for v in variants.values()):
        raise SystemExit("the recorded typedsolid checks are incomplete or failed")
    if sorted(report["phones"]) != sorted(P.REAL_PHONES):
        raise SystemExit("the recorded phones do not match params.REAL_PHONES")
    for name, row in report["phones"].items():
        if any(v > 1e-3 for v in row["overlap_mm3"].values()) or row["front_at_floor_y"] < P.UPPER_START_Y:
            raise SystemExit(f"{name}: the recorded pose interferes or covers the slot")
    if any(abs(r["error_percent"]) > 3 for r in report["horn"]["measured_areas"]):
        raise SystemExit("a recorded horn area is off the law by more than 3 %")
    print("Validated assembly checks")


if __name__ == "__main__":
    main()
