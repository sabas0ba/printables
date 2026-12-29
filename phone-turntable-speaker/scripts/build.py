"""Build the parts with typedsolid, check them, and write the STLs, the assembled meshes and validation.json.

Run from the repository root with the Python of the typedsolid development environment (README).

Checks:
- typedsolid: printability (walls, overhangs, bridges, necks), interference of the parts, the order of
  disassembly, the screwdriver paths, the screws (through holes, bearing, thread engagement, tip clearance,
  boss walls), and envelope boxes of the phones as keepouts with their spacers.
- Horn: open cross-section of the solids on planes y = const against the exponential law.
- Phones from Apple's dimensional drawings (rounded corners and edges, camera plateau and lenses): resting
  pose on the platter, contact with the chamber ceiling, no interference, the slot left open at the floor,
  the speaker openings inside the chamber.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess

import cadquery as cq
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
import typedsolid
from typedsolid.cadquery import build

from common import ASSEMBLY, OUT, PARTS, ROOT, WORK, inspect
import acoustics
import params as P
import model

TYPEDSOLID_REV = "b9a44eebcc716d8ddf0f57c3e8bf44da5f8b4da8"
STL_TOLERANCE = (0.02, 0.1)     # chord (mm) and angle (rad) of the printed STLs
SCENE_TOLERANCE = (0.1, 0.3)
AREA_TOLERANCE = 0.03           # measured horn area against the law
SLAB = 0.2                      # thickness of the slabs that measure the horn area
CONTACT = 0.02                  # phone to ceiling when the phone is counted as touching
FLOOR_BAND = 0.2                # height above the floor where the slot must stay uncovered


# ---- Environment ----
def typedsolid_revision():
    """typedsolid must be the pinned revision, with no changes in python/ and crates/."""
    root = Path(typedsolid.__file__).resolve().parents[2]
    git = ["git", "-C", str(root)]
    rev = subprocess.run([*git, "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
    dirty = subprocess.run([*git, "status", "--porcelain", "--", "python", "crates"], capture_output=True,
                           text=True, check=True).stdout.strip()
    if rev != TYPEDSOLID_REV or dirty:
        raise SystemExit(f"use typedsolid {TYPEDSOLID_REV} with no changes (found {rev}"
                         f"{', changed' if dirty else ''})")
    return rev


# ---- Shapes ----
def compound(shapes):
    return cq.Compound.makeCompound(list(shapes))


def distance(a, b):
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    assert d.IsDone(), "distance not computed"
    return float(d.Value())


def overlap(a, b):
    return a.intersect(b).Volume()


def slab_box(x, y, z):
    return cq.Solid.makeBox(x[1] - x[0], y[1] - y[0], z[1] - z[0], pnt=cq.Vector(x[0], y[0], z[0]))


def to_print(shape, up):
    """Turn the shape so that up is +z and put its lowest point on z = 0."""
    if up == "plus_x":
        shape = shape.rotate(cq.Vector(), cq.Vector(0, 1, 0), -90)
    elif up == "minus_x":
        shape = shape.rotate(cq.Vector(), cq.Vector(0, 1, 0), 90)
    else:
        assert up == "plus_z", up
    box = shape.BoundingBox(tolerance=1e-6)
    return shape.translate(cq.Vector(-box.center.x, -box.center.y, -box.zmin))


def write_stl(shape, path, tolerance=STL_TOLERANCE):
    path.parent.mkdir(parents=True, exist_ok=True)
    ok = shape.exportStl(str(path), tolerance=tolerance[0], angularTolerance=tolerance[1], ascii=False)
    assert ok, path


# ---- typedsolid ----
def run_checks():
    results, summary = {}, {}
    for name, m in model.variants():
        print(f"typedsolid: {name}", flush=True)
        result = build(m, cache_dir=WORK / "cache")
        checks = result.report["checks"]
        failed = [f"{c['rule']} {c.get('target', '')}: {c['message']}" for c in checks if c["status"] == "fail"]
        if failed:
            raise SystemExit(f"{name}: typedsolid checks failed\n  " + "\n  ".join(failed))
        summary[name] = {
            "passed": sum(c["status"] == "pass" for c in checks),
            "failed": 0,
            "not_evaluated": sorted({c["rule"] for c in checks if c["status"] == "not_evaluated"}),
        }
        results[name] = result
    return results, summary


def fastener_report(result):
    rows = {}
    for c in result.report["checks"]:
        if c["rule"] == "fastener_fit":
            rows.setdefault(c["target"].split(":")[0], []).append(c["message"])
    return {k: v for k, v in sorted(rows.items())}


# ---- Horn ----
def measured_areas(base, divider):
    """Open cross-section of the horn on planes y = const, measured on the solids."""
    rows = []
    for y in (P.UPPER_START_Y + 5.0, -40.0, 0.0, 15.0, 40.0, 80.0, P.DIVIDER_REAR_Y - 3.0):
        s = float(P.upper_s(y))
        left, right = P.upper_walls(s)
        air = slab_box((left - 1, right + 1), (y - SLAB / 2, y + SLAB / 2), (P.DIVIDER_TOP_Z, P.DECK_BOTTOM_Z))
        air = air.cut(divider)
        rows.append(("upper", y, s, air.Volume() / SLAB))
    for y in (P.DIVIDER_REAR_Y - 3.0, 60.0, 0.0, -60.0, -P.INNER_Y + 3.0):
        s = float(P.lower_s(y))
        air = slab_box((-P.INNER_X, P.INNER_X), (y - SLAB / 2, y + SLAB / 2), (0.0, P.DIVIDER_BOTTOM_Z)).cut(base)
        rows.append(("lower", y, s, air.Volume() / SLAB))
    result = []
    for layer, y, s, measured in rows:
        design = float(P.area(s))
        error = measured / design - 1
        if abs(error) > AREA_TOLERANCE:
            raise SystemExit(f"{layer} area at y = {y:.1f}: {measured:.0f} mm2 against {design:.0f} mm2")
        result.append({"layer": layer, "y": round(y, 1), "s": round(s, 1), "design_mm2": round(design, 1),
                       "measured_mm2": round(measured, 1), "error_percent": round(100 * error, 2)})
    return result


# ---- Phones from the dimensional drawings ----
def phone_solid(spec):
    """Phone in its own frame: x across (centred), y from the bottom edge (0) to the top, z from the back
    glass (0) to the display. The camera stands below the back at the top end, on the +x side when the
    phone lies face up. Returns the body and the camera (plateau and lenses) as separate solids."""
    w, length, t = spec["size"]
    body = (cq.Workplane("XY").box(w, length, t, centered=(True, False, False))
            .edges("|Z").fillet(spec["corner"])
            .faces(">Z or <Z").edges().fillet(spec["edge"]))
    (px0, px1), (py0, py1), plateau_h = spec["plateau"]
    plateau = (cq.Workplane("XY").box(px1 - px0, py1 - py0, plateau_h, centered=False)
               .translate((w / 2 - px1, length - py1, -plateau_h)))
    camera = plateau
    for (lx, ly), d in spec["lenses"]:
        lens = (cq.Workplane("XY").circle(d / 2).extrude(spec["lens_height"])
                .translate((w / 2 - lx, length - ly, -spec["lens_height"])))
        camera = camera.union(lens)
    return body.val(), camera.val()


def ports(spec):
    """Speaker and microphone openings on the bottom face: both sides of the connector are listed,
    since the drawing gives the distances from one side only."""
    w = spec["size"][0]
    xs = []
    for d in spec["speaker_x"]:
        xs += [w / 2 - d, d - w / 2]
    return [cq.Vector(x, 0.0, spec["port_z"]) for x in xs]


def posed(shape, tilt, x, y, z):
    """Tilt the top end up by tilt degrees (about x through the frame origin), then move."""
    return shape.rotate(cq.Vector(), cq.Vector(1, 0, 0), tilt).translate(cq.Vector(x, y, z))


def rest_tilt(body, camera):
    """Tilt at which the camera and the bottom of the body both touch the same plane."""
    lo, hi = 0.0, 10.0
    for _ in range(40):
        mid = (lo + hi) / 2
        b = posed(body, mid, 0, 0, 0).BoundingBox(tolerance=1e-4).zmin
        c = posed(camera, mid, 0, 0, 0).BoundingBox(tolerance=1e-4).zmin
        lo, hi = (lo, mid) if c > b else (mid, hi)
    return (lo + hi) / 2


def ceiling_region(deck):
    """The hood above the floor: what a phone pushed forward meets first."""
    x = (P.HOOD_X0 - 1, P.HOOD_X1 + 1)
    return deck.intersect(slab_box(x, (P.HOOD_Y0 - 1, P.HOOD_Y1 + 1), (P.PHONE_REST_Z + 0.5, P.HOOD_TOP_Z + 1)))


def real_phone(name, spec, shapes):
    body, camera = phone_solid(spec)
    w, length, t = spec["size"]
    spacers = P.spacer_count(w)
    left, right = P.open_chamber(spacers)
    x = (left + right) / 2
    tilt = rest_tilt(body, camera)
    phone = body.fuse(camera)
    z = P.PHONE_REST_Z - posed(phone, tilt, 0, 0, 0).BoundingBox(tolerance=1e-4).zmin
    ceiling = ceiling_region(shapes["deck"])
    # Push the phone forward from behind the contact until it meets the ceiling.
    far, near = P.phone_edge_y(t) + 3.0, P.APEX_Y
    assert distance(posed(phone, tilt, x, far, z), ceiling) > 0.5
    for _ in range(40):
        mid = (far + near) / 2
        d = distance(posed(phone, tilt, x, mid, z), ceiling)
        far, near = (mid, near) if d > CONTACT / 2 else (far, mid)
    y = far
    pose = posed(phone, tilt, x, y, z)
    gap = distance(pose, ceiling)
    assert gap <= CONTACT, (name, gap)
    lifted = pose.translate(cq.Vector(0, 0, 0.01))
    others = {k: v for k, v in shapes.items() if k == "deck" or k == "tonearm"
              or (k.startswith("spacer") and k in spacer_ids(spacers))}
    hits = {k: round(overlap(lifted, v), 4) for k, v in others.items()}
    if any(v > 1e-3 for v in hits.values()):
        raise SystemExit(f"{name} enters {hits}")
    side = min(distance(lifted, v) for k, v in others.items() if k.startswith("spacer")) if spacers else None
    walls = (pose.BoundingBox().xmin - P.CHAMBER_X[0], P.CHAMBER_X[1] - pose.BoundingBox().xmax)
    floor = pose.intersect(slab_box((-200, 200), (-200, 300), (P.PHONE_REST_Z - 1, P.PHONE_REST_Z + FLOOR_BAND)))
    floor_front = floor.BoundingBox().ymin
    if floor_front < P.UPPER_START_Y:
        raise SystemExit(f"{name} covers the slot at the floor ({floor_front:.2f} < {P.UPPER_START_Y:.2f})")
    front = pose.BoundingBox().ymin
    openings = []
    for p in ports(spec):
        c, s_ = math.cos(math.radians(tilt)), math.sin(math.radians(tilt))
        q = cq.Vector(p.x + x, p.y * c - p.z * s_ + y, p.y * s_ + p.z * c + z)
        openings.append({"x": round(q.x, 2), "y": round(q.y, 2), "z_above_floor": round(q.z - P.PHONE_REST_Z, 2),
                         "below_ceiling_mm": round(model.ceiling_z(q.y) - q.z, 2)})
        if not (left < q.x < right and model.ceiling_z(q.y) - q.z > 1.0 and q.y > P.APEX_Y):
            raise SystemExit(f"{name}: an opening at {q} is outside the chamber")
    return pose, {
        "size_mm": list(spec["size"]),
        "spacers": spacers,
        "rest_tilt_deg": round(tilt, 2),
        "front_face_y": round(front, 2),
        "front_at_floor_y": round(floor_front, 2),
        "slot_rear_edge_y": round(P.UPPER_START_Y, 2),
        "ceiling_gap_mm": round(gap, 3),
        "overlap_mm3": hits,
        "side_gap_mm": round(side, 2) if side is not None else None,
        "hood_wall_gap_mm": [round(v, 2) for v in walls],
        "rests_on_hood_floor_mm": round(P.HOOD_Y1 - front, 1),
        "openings": openings,
    }


def spacer_ids(count):
    return {model.spacer_id(side, index) for side, index in P.spacer_places(count)}


# ---- Main ----
def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.parse_args()
    rev = typedsolid_revision()
    results, summary = run_checks()
    assembly = results["assembly"]
    shapes = dict(assembly.shapes)
    plans = {p.id: p.manufacturing[0].orientation.up for p in model.assembly_model().parts}

    printing = {}
    for name in PARTS:
        source = "spacer_left_0" if name == "spacer" else name
        path = OUT / f"{name}.stl"
        write_stl(to_print(shapes[source], plans[source]), path)
        printing[name] = {"quantity": PARTS[name], "print_up": plans[source], **inspect(path)}

    areas = measured_areas(shapes["base"], shapes["divider"])
    phones, poses = {}, {}
    for name, spec in P.REAL_PHONES.items():
        print(f"phone: {name}", flush=True)
        poses[name], phones[name] = real_phone(name, spec, shapes)

    scene = {"base": shapes["base"], "divider": shapes["divider"], "deck": shapes["deck"],
             "tonearm": shapes["tonearm"],
             "spacers": compound(shapes[k] for k in sorted(spacer_ids(P.spacer_count(P.REAL_PHONES["iphone_17"]["size"][0])))),
             **poses}
    meshes = {}
    for name, shape in scene.items():
        write_stl(shape, ASSEMBLY / f"{name}.stl", SCENE_TOLERANCE)
        meshes[name] = hashlib.sha256((ASSEMBLY / f"{name}.stl").read_bytes()).hexdigest()

    report = {
        "typedsolid": {"revision": rev, "variants": summary},
        "fasteners": {
            "frame": f"{len(P.FRAME_SCREWS)} x M3x{P.FRAME_SCREW_LENGTH:g} ISO 4762, deck and divider into the base walls",
            "deck": f"{len(P.DECK_SCREWS)} x M3x{P.DECK_SCREW_LENGTH:g} ISO 4762, deck into the divider",
            "tonearm": f"1 x M3x{P.TONEARM_SCREW_LENGTH:g} ISO 4762, tonearm hub into the post",
            "checks": fastener_report(assembly),
        },
        "horn": {
            "throat_mm": [P.THROAT_WIDTH, P.THROAT_DEPTH],
            "flare_per_m": round(P.FLARE * 1000, 3),
            "path_length_mm": round(P.HORN_LENGTH, 1),
            "mouth_mm": [round(P.OPEN_WIDTH, 1), round(P.MOUTH_HEIGHT, 1)],
            "measured_areas": areas,
        },
        "acoustics": acoustics.summary(),
        "phones": phones,
        "printing": printing,
        "assembly_meshes": meshes,
        "outer_size_mm": [P.OUTER_WIDTH, P.OUTER_DEPTH, round(P.HOOD_TOP_Z, 1)],
    }
    (OUT / "validation.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    for name, row in printing.items():
        print(f"{name}: {row['size_mm']} mm, {row['solid_volume_cm3']} cm3")
    for name, row in phones.items():
        print(f"{name}: tilt {row['rest_tilt_deg']} deg, front {row['front_face_y']}, "
              f"at floor {row['front_at_floor_y']} (slot edge {row['slot_rear_edge_y']})")


if __name__ == "__main__":
    main()
