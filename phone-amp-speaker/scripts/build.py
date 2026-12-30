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
- Insertion and removal: the phone slid along the backrest, centred and against either side, until it is
  above the spacers, without meeting the cradle; and how far it tilts forward on its bottom edge.
- USB-C plug: the drawing's connector keepout at the port of the standing phone, its overlap with the lid.
- Tipping and strength (mechanics.py): params.DESIGN_PUSH at the top of the phone into the screen, down it
  and across it does not tip the speaker or take the backrest over the allowed stress.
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

from common import ASSEMBLY, ASSEMBLY_MESHES, OUT, PARTS, WORK, inspect
import acoustics
import params as P
import model
import mechanics

TYPEDSOLID_REV = "b9a44eebcc716d8ddf0f57c3e8bf44da5f8b4da8"
STL_TOLERANCE = (0.02, 0.1)     # chord (mm) and angle (rad) of the printed STLs
SCENE_TOLERANCE = (0.1, 0.3)
AREA_TOLERANCE = 0.03           # measured horn area against the law
SLAB = 0.2                      # thickness of the slabs that measure the horn area
CONTACT = 0.02                  # phone to ceiling when the phone is counted as touching
PORT_CLEARANCE = 1.0            # least distance from a speaker opening to the cradle
SLIDE_STEP = 0.5
SIDE_TOUCH = 0.05       # mm left beside the phone when it is pushed to one side of the cradle
TILT_STEP = 1.0         # degrees
TILT_MAX = 30.0                # mm between the positions of the insertion check (features are 0.6 mm or more)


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
    """Phone in its own frame: x across (centred, the camera side at +x), y from the bottom edge (0) to the
    top, z from the back glass (0) to the display. The camera stands below the back at the top end.
    Returns the body and the camera (plateau and lenses)."""
    w, length, t = spec["size"]
    body = (cq.Workplane("XY").box(w, length, t, centered=(True, False, False))
            .edges("|Z").fillet(spec["corner"])
            .faces(">Z or <Z").edges().fillet(spec["edge"]))
    camera = None
    if spec["plateau"] is not None:
        (px0, px1), (py0, py1), plateau_h = spec["plateau"]
        camera = (cq.Workplane("XY").box(px1 - px0, py1 - py0, plateau_h, centered=False)
                  .translate((w / 2 - px1, length - py1, -plateau_h)))
    for (lx, ly), d in spec["lenses"]:
        lens = (cq.Workplane("XY").circle(d / 2).extrude(spec["lens_height"])
                .translate((w / 2 - lx, length - ly, -spec["lens_height"])))
        camera = lens if camera is None else camera.union(lens)
    return body.val(), camera.val()


def ports(spec):
    """Speaker and microphone openings on the bottom face (frame coordinates), from the drawing's datum."""
    w = spec["size"][0]
    return [(d - w / 2, 0.0, spec["port_z"]) for d in spec["openings"]]


def plug_solid(spec):
    """USB-C plug envelope below the bottom face (frame coordinates): the drawing's connector keepout."""
    w = spec["size"][0]
    width, thickness, depth = P.PLUG_KEEPOUT
    plug = (cq.Workplane("XY").box(width, depth, thickness, centered=(True, False, True))
            .edges("|Y").fillet(3.25)
            .translate((spec["connector"] - w / 2, -depth, spec["port_z"])))
    return plug.val()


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


def cradle_region(lid):
    """The part of the lid that a phone sliding along the backrest can reach: hood, V and backrest."""
    return lid.intersect(slab_box((-P.HOOD_HALF - 2, P.HOOD_HALF + 2),
                                  (P.HOOD_FRONT_Y - 1, P.backrest_rear_y(P.BACKREST_TOP_Z) + 1),
                                  (P.LID_TOP_Z - 0.5, P.BACKREST_TOP_Z + 1)))


def slide(whole, x, along, others, lift):
    """Insertion and removal: the phone slides along the backrest plane from its seat until its lowest point
    is above the spacer grips. Largest overlap with the cradle and the spacers at each SLIDE_STEP."""
    clear_z = P.HOOD_TOP_Z + P.SPACER_GRIP + 1.0
    worst, steps, a = 0.0, 0, along
    while True:
        pose = posed(whole, x, a).translate(lift)
        worst = max([worst] + [overlap(pose, v) for v in others.values()])
        steps += 1
        if pose.BoundingBox().zmin > clear_z:
            return {"path_mm": round(a - along, 1), "positions": steps, "max_overlap_mm3": round(worst, 4)}
        a += SLIDE_STEP


def tilt_out(whole, x, along, thickness, edge, others, lift):
    """Seated, the phone turns forward (top away from the backrest), rolling on its rounded bottom front edge
    on the ceiling of the V: about the centre of that edge's arc (the edge itself on a box). The largest angle,
    in TILT_STEP up to TILT_MAX, reached without meeting the cradle or the spacers."""
    pivot = cq.Vector(*to_world((0.0, edge, thickness - edge), x, along)) + lift
    seated = posed(whole, x, along).translate(lift)
    angle = 0.0
    while angle + TILT_STEP <= TILT_MAX + 1e-9:
        turned = seated.rotate(pivot, pivot + cq.Vector(1, 0, 0), angle + TILT_STEP)
        if any(overlap(turned, v) > 1e-3 for v in others.values()):
            break
        angle += TILT_STEP
    return angle


def check_phone(name, phone, camera, size, shapes, openings=(), plug=None, edge=0.0):
    """Pose and checks of one phone; raises SystemExit if it does not fit or cannot slide in and out."""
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
    lift = cq.Vector(0, 0.01 * ny + 0.02 * fy, 0.01 * nz + 0.02 * fz)
    lifted = pose.translate(lift)
    others = {"lid": shapes["lid"], **{k: shapes[k] for k in spacer_ids(spacers)}}
    hits = {k: round(overlap(lifted, v), 4) for k, v in others.items()}
    if any(v > 1e-3 for v in hits.values()):
        raise SystemExit(f"{name} enters {hits}")
    bb = pose.BoundingBox()
    side = (round(bb.xmin - left, 2), round(right - bb.xmax, 2))
    reach = {"lid": shapes["cradle"], **{k: shapes[k] for k in spacer_ids(spacers)}}
    # Along the backrest, centred and against either side of the cradle.
    moves = {f"{tag}": slide(whole, x + dx, along, reach, lift)
             for tag, dx in (("centre", 0.0), ("left", -(side[0] - SIDE_TOUCH)), ("right", side[1] - SIDE_TOUCH))}
    if any(m["max_overlap_mm3"] > 1e-3 for m in moves.values()):
        raise SystemExit(f"{name}: the phone meets the cradle while sliding in or out ({moves})")
    tilt = tilt_out(whole, x, along, t, edge, reach, lift)
    if min(side) < P.PHONE_SIDE_CLEARANCE - 1e-6:
        raise SystemExit(f"{name}: side gap {side} below {P.PHONE_SIDE_CLEARANCE}")
    # The screen above the hood: the front face meets the plane z = hood top this far up the phone.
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
    plugged = posed(plug, x, along).translate(lift)
    plug_hit = overlap(plugged, shapes["lid"])
    row = {
        "size_mm": list(size),
        "spacers": spacers,
        "bottom_edge_up_backrest_mm": round(along, 2),
        "ceiling_gap_mm": round(gap, 3),
        "overlap_mm3": hits,
        "slide_in_out": moves,
        "tilt_forward_deg": tilt,
        "side_gap_mm": list(side),
        "screen_behind_hood_mm": round(hidden, 1),
        "top_z_mm": round(bb.zmax, 1),
        "usb_c_plug_overlap_mm3": round(plug_hit, 1),
        "x_mm": round(x, 2),
        "along_mm": round(along, 3),
    }
    if camera is not None:
        row["camera_to_lid_mm"] = round(distance(posed(camera, x, along), shapes["lid"]), 1)
    if openings:
        row["openings"] = rows
    return pose, row


def spacer_ids(count):
    return [model.spacer_id(side, index) for side, index in P.spacer_places(count)]


def mechanics_report(shapes, boxes, phones):
    """Tipping of the speaker and stress in the backrest for every phone; raises SystemExit if a push of
    params.DESIGN_PUSH at the top of the phone tips the speaker or takes the backrest over the allowed stress."""
    feet = mechanics.footprint(shapes["tub"])
    cases = {name: (P.BOX_MASS, P.PHONE_BOXES[k]) for k, name in enumerate(boxes)}
    cases.update({name: (spec["mass"], spec["size"]) for name, spec in P.REAL_PHONES.items()})
    result = {}
    for name, (mass, size) in cases.items():
        row = {**boxes, **phones}[name]
        w, length, t = size
        x, along = row["x_mm"], row["along_mm"]
        centre = to_world((0.0, length / 2, t / 2), x, along)
        top = to_world((0.0, length, t), x, along)
        parts = [shapes[k] for k in ("tub", "core", "deck", "lid")] + [shapes[k] for k in spacer_ids(row["spacers"])]
        tip = mechanics.tipping(parts, mass, centre, top[1:], feet)
        rest = mechanics.backrest(shapes["lid"], mass, along, length)
        least = min(tip["into_screen_n"], tip["down_screen_n"], tip["across_n"], rest["allowed_push_n"])
        if least < P.DESIGN_PUSH:
            raise SystemExit(f"{name}: {least} N at the top of the phone tips the speaker or overloads the backrest")
        result[name] = {"phone_mass_kg": mass, **tip, "lift_out_push_n": mechanics.lift_out(mass),
                        "backrest_allowed_push_n": rest["allowed_push_n"],
                        "backrest_worst_section": rest["worst_section"]}
    return {"design_push_n": round(P.DESIGN_PUSH, 2), "allowed_stress_mpa": P.TENSILE_Z / P.STRENGTH_FACTOR,
            "phones": result}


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
    shapes["cradle"] = cradle_region(shapes["lid"])
    boxes = {}
    for size in P.PHONE_BOXES:
        name = "box_{:g}x{:g}x{:g}".format(*size)
        print(f"phone: {name}", flush=True)
        plug = plug_solid({"size": size, "connector": size[0] / 2, "port_z": size[2] / 2})
        boxes[name] = check_phone(name, *box_phone(*size), size, shapes, plug=plug)[1]
    phones, poses = {}, {}
    for name, spec in P.REAL_PHONES.items():
        print(f"phone: {name}", flush=True)
        body, camera = phone_solid(spec)
        poses[name], phones[name] = check_phone(name, body, camera, spec["size"], shapes, ports(spec),
                                                plug_solid(spec), spec["edge"])

    print("mass, tipping and backrest", flush=True)
    stands = mechanics_report(shapes, boxes, phones)

    shown = spacer_ids(P.spacer_count(P.REAL_PHONES["iphone_17"]["size"][0]))
    scene = {"tub": shapes["tub"], "core": shapes["core"], "deck": shapes["deck"], "lid": shapes["lid"],
             "spacers": compound(shapes[k] for k in shown),
             **{k: poses[k] for k in ASSEMBLY_MESHES if k in poses}}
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
        "stability": stands,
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
