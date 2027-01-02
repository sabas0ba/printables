"""Compare the committed STL files with validation.json. Needs neither typedsolid nor CadQuery.

generate.py needs the typedsolid environment, which the container of this
repository does not have; scripts/generate_all.py runs this script instead.
"""

import hashlib
import json
from pathlib import Path
import tomllib


DIRECTORY = Path(__file__).resolve().parent


def main():
    report = json.loads((DIRECTORY / "validation.json").read_text(encoding="utf-8"))
    design = tomllib.loads((DIRECTORY / "design.toml").read_text(encoding="utf-8"))
    guide = tomllib.loads((DIRECTORY / "assembly.toml").read_text(encoding="utf-8"))
    listed = {Path(part["file"]).stem: part["quantity"] for part in design["parts"]}
    recorded = {name: part["quantity"] for name, part in report["parts"].items()}
    if listed != recorded or set(recorded) != {p.stem for p in DIRECTORY.glob("*.stl")}:
        raise SystemExit("design.toml, validation.json and the STL files list different parts or quantities")
    for name, part in report["parts"].items():
        if hashlib.sha256((DIRECTORY / f"{name}.stl").read_bytes()).hexdigest() != part["sha256"]:
            raise SystemExit(f"{name}.stl does not match validation.json")
    if {str(p.relative_to(DIRECTORY)) for p in (DIRECTORY / "assembly").glob("*.stl")} != set(guide["meshes"].values()):
        raise SystemExit("assembly.toml and the meshes in assembly/ differ")
    print(f"Verified {len(recorded)} parts of the phone equatorial mount")


if __name__ == "__main__":
    main()
