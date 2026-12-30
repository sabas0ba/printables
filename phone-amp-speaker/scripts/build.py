"""Build the parts with typedsolid, check them, and write the STLs, the assembled meshes and validation.json.

Run from the repository root with the Python of the typedsolid development environment (README).

Checks:
- typedsolid: printability (walls, overhangs, bridges, necks), interference of the parts, the order of
  disassembly, the screwdriver paths and the screws (through holes, bearing, thread engagement, tip
  clearance, boss walls).
- Horn: open cross-section of the solids against the exponential law, on planes y = const in the upper
  and lower layers and z = const in the back slab.
- Phones standing in the cradle, as envelope boxes and as phones from Apple's dimensional drawings
  (rounded corners and edges, camera plateau and lenses): back on the backrest, slid down until the
  bottom touches the ceiling of the V; no interference with the lid and the spacers, side gaps, the
  speaker openings in the chamber, and the band of the screen behind the hood.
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

from common import ASSEMBLY, OUT, PARTS, WORK, inspect
import acoustics
import params as P
import model

TYPEDSOLID_REV = "b9a44eebcc716d8ddf0f57c3e8bf44da5f8b4da8"
STL_TOLERANCE = (0.02, 0.1)     # chord (mm) and angle (rad) of the printed STLs
SCENE_TOLERANCE = (0.1, 0.3)
AREA_TOLERANCE = 0.03           # measured horn area against the law
SLAB = 0.2                      # thickness of the slabs that measure the horn area
CONTACT = 0.02                  # phone to ceiling when the phone is counted as touching
PORT_CLEARANCE = 1.0            # least distance from a speaker opening to the cradle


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
def measured_areas(shapes):
    """Open cross-section of the horn, measured on the solids."""
    tub, core, deck = shapes["tub"], shapes["core"], shapes["deck"]
    rows = []
    for y in (P.UPPER_START_Y + 3.0, -40.0, -15.0, 20.0, 45.0, P.DECK_REAR_Y - 3.0):
        s = float(P.upper_s(y))
        air = slab_box((-P.INNER_X, P.INNER_X), (y - SLAB / 2, y + SLAB / 2), (P.DECK_Z, P.LID_Z))
        rows.append(("upper", f"y = {y:.1f}", s, air.cut(deck).cut(tub).Volume() / SLAB))
    for z in (P.SLAB_TOP_Z - 6.0, 160.0, 140.0, 120.0, P.CORE_Z + 3.0):
        s = float(P.slab_s(z))
        air = slab_box((-P.INNER_X, P.INNER_X), (float(P.slab_y(z)) - 2.0, P.INNER_Y), (z - SLAB / 2, z + SLAB / 2))
        rows.append(("slab", f"z = {z:.1f}", s, air.cut(core).cut(deck).cut(tub).Volume() / SLAB))
    for y in (P.LOWER_Y - 3.0, 40.0, 0.0, -40.0, -P.INNER_Y + 3.0):
        s = float(P.lower_s(y))
        air = slab_box((-P.INNER_X, P.INNER_X), (y - SLAB / 2, y + SLAB / 2), (0.0, P.CORE_Z))
        rows.append(("lower", f"y = {y:.1f}", s, air.cut(tub).Volume() / SLAB))
    result = []
    for layer, plane, s, measured in rows:
        design = float(P.area(s))
        error = measured / design - 1
        if abs(error) > AREA_TOLERANCE:
            raise SystemExit(f"{layer} area at {plane}: {measured:.0f} mm2 against {design:.0f} mm2")
        result.append({"layer": layer, "plane": plane, "s": round(s, 1), "design_mm2": round(design, 1),
                       "measured_mm2": round(measured, 1), "error_percent": round(100 * error, 2)})
    return result


# ---- Phones ----
def box_phone(width, length, thickness):
    """Envelope box in the phone's own frame (see phone_solid)."""
    return slab_box((-width / 2, width / 2), (0.0, length), (0.0, thickness)), None


def phone_solid(spec):
    """Phone in its own frame: x across (centred), y from the bottom edge (0) to the top, z from the back
    glass (0) to the display. The camera stands below the back at the top end. Returns the body and the
    camera (plateau and lenses)."""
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
    """Speaker and microphone openings on the bottom face (frame coordinates): both sides of the
    connector are listed, since the drawing gives the distances from one side only."""
    w = spec["size"][0]
    xs = []
    for d in spec["speaker_x"]:
        xs += [w / 2 - d, d - w / 2]
    return [(x, 0.0, spec["port_z"]) for x in xs]


def to_world(point, x, along):
    """Phone frame to the cabinet: back on the backrest plane, bottom edge `along` mm up it from the apex."""
    px, py, pz = point
    fy, fz = P.ALONG
    ny, nz = P.NORMAL
    return (px + x, P.APEX_Y + (along + py) * fy + pz * ny, P.APEX_Z + (along + py) * fz + pz * nz)


def posed(shape, x, along):
    y, z = to_world((0.0, 0.0, 0.0), 0.0, along)[1:]
    return shape.rotate(cq.Vector(), cq.Vector(1, 0, 0), P.PHONE_ANGLE).translate(cq.Vector(x, y, z))


def ceiling_region(lid):
    """The hood in front of the apex, between the side walls: what the bottom of a phone sliding down
    the backrest meets."""
    return lid.intersect(slab_box(P.CHAMBER_X, (P.HOOD_FRONT_Y - 1, P.APEX_Y), (P.APEX_Z, P.HOOD_TOP_Z + 1)))


def stand(name, phone, thickness, x, ceiling):
    """Slide the phone down the backrest until its bottom touches the ceiling of the V."""
    high, low = thickness + 5.0, 0.0
    assert distance(posed(phone, x, high), ceiling) > 0.5, name
    for _ in range(40):
        mid = (high + low) / 2
        d = distance(posed(phone, x, mid), ceiling)
        high, low = (mid, low) if d > CONTACT / 2 else (high, mid)
    pose = posed(phone, x, high)
    gap = distance(pose, ceiling)
    assert gap <= CONTACT, (name, gap)
    return high, pose, gap


def check_phone(name, phone, camera, size, shapes, openings=()):
    """Pose and checks of one phone; raises SystemExit if it does not fit."""
    w, length, t = size
    spacers = P.spacer_count(w)
    left, right = P.open_chamber(spacers)
    x = (left + right) / 2
    whole = phone if camera is None else phone.fuse(camera)
    along, pose, gap = stand(name, phone, t, x, ceiling_region(shapes["lid"]))
    pose = posed(whole, x, along)
    # Off the backrest and the ceiling by a hundredth, to test for overlap rather than contact.
    ny, nz = P.NORMAL
    fy, fz = P.ALONG
    lifted = pose.translate(cq.Vector(0, 0.01 * ny + 0.02 * fy, 0.01 * nz + 0.02 * fz))
    others = {"lid": shapes["lid"], **{k: shapes[k] for k in spacer_ids(spacers)}}
    hits = {k: round(overlap(lifted, v), 4) for k, v in others.items()}
    if any(v > 1e-3 for v in hits.values()):
        raise SystemExit(f"{name} enters {hits}")
    bb = pose.BoundingBox()
    side = (round(bb.xmin - left, 2), round(right - bb.xmax, 2))
    if min(side) < P.PHONE_SIDE_CLEARANCE - 1e-6:
        raise SystemExit(f"{name}: side gap {side} below {P.PHONE_SIDE_CLEARANCE}")
    # The screen above the hood: the front face meets the plane z = hood top this far up the phone.
    ny, nz = P.NORMAL
    _, front_y, front_z = to_world((0.0, 0.0, t), x, along)
    hidden = max(0.0, (P.HOOD_TOP_Z - front_z) / P.ALONG[1])
    rows = []
    for p in openings:
        q = to_world(p, x, along)
        point = cq.Vertex.makeVertex(*q)
        clear = distance(point, shapes["lid"])
        inside = (left < q[0] < right and P.ceiling_y(q[2]) < q[1] < P.backrest_y(q[2]) and q[2] < P.HOOD_TOP_Z)
        rows.append({"x": round(q[0], 2), "y": round(q[1], 2), "z": round(q[2], 2),
                     "to_cradle_mm": round(clear, 2)})
        if not inside or clear < PORT_CLEARANCE:
            raise SystemExit(f"{name}: an opening at {q} is outside the chamber or against the cradle")
    row = {
        "size_mm": list(size),
        "spacers": spacers,
        "bottom_edge_up_backrest_mm": round(along, 2),
        "ceiling_gap_mm": round(gap, 3),
        "overlap_mm3": hits,
        "side_gap_mm": list(side),
        "screen_behind_hood_mm": round(hidden, 1),
        "top_z_mm": round(bb.zmax, 1),
    }
    if openings:
        row["openings"] = rows
    return pose, row


def spacer_ids(count):
    return [model.spacer_id(side, index) for side, index in P.spacer_places(count)]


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

    print("horn areas", flush=True)
    areas = measured_areas(shapes)
    boxes = {}
    for size in P.PHONE_BOXES:
        name = "box_{:g}x{:g}x{:g}".format(*size)
        print(f"phone: {name}", flush=True)
        boxes[name] = check_phone(name, *box_phone(*size), size, shapes)[1]
    phones, poses = {}, {}
    for name, spec in P.REAL_PHONES.items():
        print(f"phone: {name}", flush=True)
        body, camera = phone_solid(spec)
        poses[name], phones[name] = check_phone(name, body, camera, spec["size"], shapes, ports(spec))

    shown = spacer_ids(P.spacer_count(P.REAL_PHONES["iphone_17"]["size"][0]))
    scene = {"tub": shapes["tub"], "core": shapes["core"], "deck": shapes["deck"], "lid": shapes["lid"],
             "spacers": compound(shapes[k] for k in shown), **poses}
    meshes = {}
    for name, shape in scene.items():
        write_stl(shape, ASSEMBLY / f"{name}.stl", SCENE_TOLERANCE)
        meshes[name] = hashlib.sha256((ASSEMBLY / f"{name}.stl").read_bytes()).hexdigest()

    report = {
        "typedsolid": {"revision": rev, "variants": summary},
        "fasteners": {
            "frame": f"{len(P.FRAME_SCREWS)} x M3x{P.FRAME_SCREW_LENGTH:g} ISO 4762, lid into the tub walls",
            "lid": f"{len(P.LID_SCREWS)} x M3x{P.LID_SCREW_LENGTH:g} ISO 4762, lid into the deck",
            "deck": f"{len(P.DECK_SCREWS)} x M3x{P.DECK_SCREW_LENGTH:g} ISO 4762, deck into the core",
            "checks": fastener_report(assembly),
        },
        "horn": {
            "throat_mm": [P.THROAT_WIDTH, P.THROAT_DEPTH],
            "flare_per_m": round(P.FLARE * 1000, 3),
            "path_length_mm": round(P.HORN_LENGTH, 1),
            "mouth_mm": [round(P.OPEN_WIDTH, 1), round(P.MOUTH_HEIGHT, 1)],
            "grille_open_area_mm2": round(P.grille_open_area(P.FLOOR_MIN, P.CORE_Z), 1),
            "measured_areas": areas,
        },
        "acoustics": acoustics.summary(),
        "phone_boxes": boxes,
        "phones": phones,
        "printing": printing,
        "assembly_meshes": meshes,
        "outer_size_mm": [P.OUTER_WIDTH, P.OUTER_DEPTH, round(P.BACKREST_TOP_Z, 1)],
    }
    (OUT / "validation.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    for name, row in printing.items():
        print(f"{name}: {row['size_mm']} mm, {row['solid_volume_cm3']} cm3")
    for name, row in {**boxes, **phones}.items():
        print(f"{name}: up {row['bottom_edge_up_backrest_mm']} mm, side {row['side_gap_mm']}, "
              f"screen behind hood {row['screen_behind_hood_mm']} mm")


if __name__ == "__main__":
    main()
