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
    if sorted(variants) != ["assembly"] or any(v["failed"] for v in variants.values()):
        raise SystemExit("the recorded typedsolid checks are incomplete or failed")
    if sorted(report["phones"]) != sorted(P.REAL_PHONES) or len(report["phone_boxes"]) != len(P.PHONE_BOXES):
        raise SystemExit("the recorded phones do not match params.REAL_PHONES and params.PHONE_BOXES")
    for name, row in {**report["phone_boxes"], **report["phones"]}.items():
        if any(v > 1e-3 for v in row["overlap_mm3"].values()) or min(row["side_gap_mm"]) < P.PHONE_SIDE_CLEARANCE:
            raise SystemExit(f"{name}: the recorded pose interferes or is too tight at the sides")
        if any(m["max_overlap_mm3"] > 1e-3 for m in row["slide_in_out"].values()):
            raise SystemExit(f"{name}: the recorded insertion path meets the cradle")
    stands = report["stability"]["phones"]
    if sorted(stands) != sorted({**report["phone_boxes"], **report["phones"]}):
        raise SystemExit("the recorded stability rows do not match the phones")
    design = report["stability"]["design_push_n"]
    if abs(design - round(P.DESIGN_PUSH, 2)) > 1e-9 or any(
            min(row[k] for k in ("into_screen_n", "down_screen_n", "across_n", "backrest_allowed_push_n")) < design
            for row in stands.values()):
        raise SystemExit("a recorded tipping or backrest force is below params.DESIGN_PUSH")
    if any(abs(r["error_percent"]) > 3 for r in report["horn"]["measured_areas"]):
        raise SystemExit("a recorded horn area is off the law by more than 3 %")
    print("Validated assembly checks")


if __name__ == "__main__":
    main()
