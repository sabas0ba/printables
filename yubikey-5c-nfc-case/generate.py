"""Slide case for one YubiKey 5C NFC, millimetres.

A sleeve, closed at one end with a strap tab, and a tray that slides into it.
A bump on a cantilever arm on each side of the tray drops into a groove in the
sleeve wall when the case is closed.

Model axes: X is the slide direction (x = 0 is the open end of the sleeve and
the inner face of the tray cap when closed; +X goes into the sleeve), Y is the
width (centred) and Z the thickness (z = 0 is the underside of the tray floor).
sleeve.stl is exported in print orientation (open end down, +X up) and
tray.stl as modelled (floor down).
"""

import math
from pathlib import Path

import cadquery as cq


DIRECTORY = Path(__file__).resolve().parent

# YubiKey 5C NFC. Nominal values from Yubico's product page
# ("Dimensions (mm): 18 x 45 x 3.7"), read as width x length x thickness.
# Replace with caliper measurements of the actual key.
KEY_LENGTH = 45.0        # overall length including the USB-C plug
KEY_WIDTH = 18.0
KEY_THICKNESS = 3.7
KEY_CORNER_RADIUS = 1.0  # assumed plan-view corner radius
KEY_CLEARANCE_XY = 0.3   # per side, length and width
KEY_CLEARANCE_Z = 0.4    # above the key, below the sleeve ceiling

# Tray
FLOOR = 1.0              # under the key
POCKET_WALL = 1.0        # side wall next to the pocket
ARM_SLOT = 0.6           # slot that frees the detent arm from the pocket wall
ARM_THICKNESS = 1.0      # detent arm (Y)
FRONT_WALL = 1.0         # between the cap and the pocket
BACK_WALL = 1.2          # closed end of the pocket
CAP_LENGTH = 4.0         # cap outside the sleeve (X)
CAP_GROOVE_RADIUS = 0.8  # finger groove across the cap top
PUSH_HOLE = (16.0, 7.0)  # slot in the floor to push the key up (X, Y)

# Detent
ARM_X0 = 3.0             # start of the transverse cut (free end of the arm)
ARM_CUT = 0.6            # width of the transverse cut
ARM_LENGTH = 12.0        # free length of the arm
BUMP_HEIGHT = 0.55       # above the arm face
BUMP_BASE = 2.0          # bump length at the arm face (X)
BUMP_TOP = 0.4           # flat top of the bump (X)
BUMP_FROM_END = 1.2      # bump centre from the free end of the arm
BUMP_Z_MARGIN = 0.5      # bump stops short of the top face; it starts on the bed
GROOVE_EXTRA = 0.25      # groove depth beyond the bump tip
GROOVE_CLEARANCE = 0.4   # extra groove length (X) on each side of the bump

# Sleeve
SLIDE_GAP = 0.25         # per side, Y and Z, between tray and sleeve
END_GAP = 0.4            # between the tray back and the sleeve end wall
SIDE_WALL = 1.6
FACE_WALL = 1.6          # top and bottom
END_WALL = 1.6
OUTER_RADIUS = 1.5       # rounding of the long edges
ENTRY_CHAMFER = 0.6
TAB_THICKNESS = 4.0      # strap tab, centred on the sleeve thickness
TAB_RADIUS = 4.5
STRAP_HOLE = 3.5         # teardrop, point toward +X (up when printed)
TAB_HOLE_GAP = 1.0       # material between the end wall and the hole

# Derived dimensions
POCKET_LENGTH = KEY_LENGTH + 2 * KEY_CLEARANCE_XY
POCKET_WIDTH = KEY_WIDTH + 2 * KEY_CLEARANCE_XY
POCKET_RADIUS = KEY_CORNER_RADIUS + KEY_CLEARANCE_XY
SIDE = POCKET_WALL + ARM_SLOT + ARM_THICKNESS
TRAY_WIDTH = POCKET_WIDTH + 2 * SIDE
TRAY_HEIGHT = FLOOR + KEY_THICKNESS + KEY_CLEARANCE_Z
TRAY_LENGTH = FRONT_WALL + POCKET_LENGTH + BACK_WALL

CAVITY_WIDTH = TRAY_WIDTH + 2 * SLIDE_GAP
CAVITY_Z0 = -SLIDE_GAP
CAVITY_Z1 = TRAY_HEIGHT + SLIDE_GAP
CAVITY_LENGTH = TRAY_LENGTH + END_GAP

OUTER_WIDTH = CAVITY_WIDTH + 2 * SIDE_WALL
OUTER_Z0 = CAVITY_Z0 - FACE_WALL
OUTER_Z1 = CAVITY_Z1 + FACE_WALL
SLEEVE_LENGTH = CAVITY_LENGTH + END_WALL
MID_Z = (OUTER_Z0 + OUTER_Z1) / 2

BUMP_X = ARM_X0 + ARM_CUT + BUMP_FROM_END   # bump centre, closed position
HOLE_X = SLEEVE_LENGTH + TAB_HOLE_GAP + STRAP_HOLE / 2
SLIDE_INTERFERENCE = BUMP_HEIGHT - SLIDE_GAP  # per side while the bump slides

MIN_INTERFERENCE = 0.2
MAX_INTERFERENCE = 0.4
BRIDGE_LIMIT = 8.0       # longest unsupported span at the sleeve end


def check_parameters():
    if not MIN_INTERFERENCE <= SLIDE_INTERFERENCE <= MAX_INTERFERENCE:
        raise ValueError(f"Detent interference {SLIDE_INTERFERENCE:.2f} mm is outside "
                         f"{MIN_INTERFERENCE}-{MAX_INTERFERENCE} mm")
    if BUMP_X + BUMP_BASE / 2 + GROOVE_CLEARANCE > ARM_X0 + ARM_CUT + ARM_LENGTH:
        raise ValueError("The bump must sit on the free part of the arm")
    if CAVITY_Z1 - CAVITY_Z0 > BRIDGE_LIMIT:
        raise ValueError("The cavity end is too wide to bridge")
    if TAB_THICKNESS > OUTER_Z1 - OUTER_Z0:
        raise ValueError("The strap tab is thicker than the sleeve")


def yz_box(x0, length, half_width, z0, z1, radius):
    """Box from x0 along +X with its long edges (parallel to X) rounded."""
    return (cq.Workplane("YZ", origin=(x0, 0, (z0 + z1) / 2))
            .rect(2 * half_width, z1 - z0).extrude(length)
            .edges("|X").fillet(radius))


def box(x0, x1, y0, y1, z0, z1):
    return (cq.Workplane("XY", origin=(x0, y0, z0))
            .rect(x1 - x0, y1 - y0, centered=False).extrude(z1 - z0))


def trapezoid_prism(x, y, side, base, top, height, z0, z1):
    """Trapezoid with its base on the plane y and its top toward side * Y."""
    points = [(x - base / 2, y), (x + base / 2, y),
              (x + top / 2, y + side * height), (x - top / 2, y + side * height)]
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(points).close().extrude(z1 - z0)


def teardrop(x, y, diameter, z0, z1):
    """Teardrop in the XY plane with its point toward +X."""
    r = diameter / 2
    c = r / math.sqrt(2)
    profile = (cq.Workplane("XY", origin=(0, 0, z0))
               .moveTo(x + c, y + c).threePointArc((x - r, y), (x + c, y - c))
               .lineTo(x + r * math.sqrt(2), y).close())
    return profile.extrude(z1 - z0)


def make_tray():
    body = box(0, TRAY_LENGTH, -TRAY_WIDTH / 2, TRAY_WIDTH / 2, 0, TRAY_HEIGHT)
    # The cap has the outer width of the sleeve. It is built from below z = 0
    # to keep its upper edges round, then cut flat at the floor.
    cap = (yz_box(-CAP_LENGTH, CAP_LENGTH, OUTER_WIDTH / 2, -OUTER_RADIUS, OUTER_Z1,
                  OUTER_RADIUS)
           .cut(box(-CAP_LENGTH - 1, 1, -OUTER_WIDTH, OUTER_WIDTH, -10, 0)))
    tray = body.union(cap)
    for side in (1, -1):
        tray = tray.union(trapezoid_prism(BUMP_X, side * TRAY_WIDTH / 2, side, BUMP_BASE,
                                          BUMP_TOP, BUMP_HEIGHT, 0,
                                          TRAY_HEIGHT - BUMP_Z_MARGIN))

    pocket = (cq.Workplane("XY", origin=(FRONT_WALL + POCKET_LENGTH / 2, 0, FLOOR))
              .rect(POCKET_LENGTH, POCKET_WIDTH).extrude(TRAY_HEIGHT)
              .edges("|Z").fillet(POCKET_RADIUS))
    push_hole = (cq.Workplane("XY", origin=(FRONT_WALL + POCKET_LENGTH / 2, 0, -1))
                 .slot2D(PUSH_HOLE[0], PUSH_HOLE[1]).extrude(FLOOR + 2))
    finger_groove = cq.Workplane("XY").add(cq.Solid.makeCylinder(
        CAP_GROOVE_RADIUS, OUTER_WIDTH + 2,
        cq.Vector(-CAP_LENGTH / 2, -OUTER_WIDTH / 2 - 1, OUTER_Z1), cq.Vector(0, 1, 0)))
    tray = tray.cut(pocket).cut(push_hole).cut(finger_groove)

    inner = TRAY_WIDTH / 2 - ARM_THICKNESS - ARM_SLOT
    for side in (1, -1):
        y_slot = (inner, inner + ARM_SLOT) if side > 0 else (-inner - ARM_SLOT, -inner)
        y_cut = (inner, TRAY_WIDTH / 2 + 1) if side > 0 else (-TRAY_WIDTH / 2 - 1, -inner)
        tray = tray.cut(box(ARM_X0, ARM_X0 + ARM_CUT + ARM_LENGTH, *y_slot,
                            -1, TRAY_HEIGHT + 1))
        tray = tray.cut(box(ARM_X0, ARM_X0 + ARM_CUT, *y_cut, -1, TRAY_HEIGHT + 1))
    return finish(tray)


def make_sleeve():
    shell = yz_box(0, SLEEVE_LENGTH, OUTER_WIDTH / 2, OUTER_Z0, OUTER_Z1, OUTER_RADIUS)
    tab = (cq.Workplane("XY", origin=(0, 0, MID_Z - TAB_THICKNESS / 2))
           .center((SLEEVE_LENGTH - 1 + HOLE_X) / 2, 0)
           .rect(HOLE_X - SLEEVE_LENGTH + 1, 2 * TAB_RADIUS).extrude(TAB_THICKNESS)
           .union(cq.Workplane("XY", origin=(HOLE_X, 0, MID_Z - TAB_THICKNESS / 2))
                  .circle(TAB_RADIUS).extrude(TAB_THICKNESS)))
    sleeve = shell.union(tab)

    cavity = box(-1, CAVITY_LENGTH, -CAVITY_WIDTH / 2, CAVITY_WIDTH / 2,
                 CAVITY_Z0, CAVITY_Z1)
    # 45 degree entry chamfer, from x = -c (oversize) to x = +c (cavity size).
    c = ENTRY_CHAMFER
    height = CAVITY_Z1 - CAVITY_Z0
    chamfer = (cq.Workplane("YZ", origin=(-c, 0, (CAVITY_Z0 + CAVITY_Z1) / 2))
               .rect(CAVITY_WIDTH + 4 * c, height + 4 * c)
               .workplane(offset=2 * c).rect(CAVITY_WIDTH, height).loft())
    sleeve = sleeve.cut(cavity).cut(chamfer)
    for side in (1, -1):
        sleeve = sleeve.cut(trapezoid_prism(
            BUMP_X, side * TRAY_WIDTH / 2, side, BUMP_BASE + 2 * GROOVE_CLEARANCE,
            BUMP_TOP + 2 * GROOVE_CLEARANCE, BUMP_HEIGHT + GROOVE_EXTRA,
            CAVITY_Z0, CAVITY_Z1))
    sleeve = sleeve.cut(teardrop(HOLE_X, 0, STRAP_HOLE, MID_Z - TAB_THICKNESS / 2 - 1,
                                 MID_Z + TAB_THICKNESS / 2 + 1))
    return finish(sleeve)


def key_dummy():
    """Rounded box of the nominal key size, centred in the pocket."""
    return finish(cq.Workplane("XY", origin=(FRONT_WALL + POCKET_LENGTH / 2, 0, FLOOR))
                  .rect(KEY_LENGTH, KEY_WIDTH).extrude(KEY_THICKNESS)
                  .edges("|Z").fillet(KEY_CORNER_RADIUS))


def finish(workplane):
    shape = workplane.val().clean()
    if not shape.isValid() or len(shape.Solids()) != 1:
        raise ValueError("The part is not a valid single solid")
    return shape


def print_sleeve(sleeve):
    """Open end down: model +X becomes +Z."""
    return sleeve.rotate((0, 0, 0), (0, 1, 0), -90)


def check_fit(sleeve, tray):
    closed = sleeve.intersect(tray).Volume()
    if closed > 1e-6:
        raise ValueError(f"Sleeve and tray overlap by {closed:.4f} mm^3 when closed")
    key = tray.intersect(key_dummy()).Volume()
    if key > 1e-6:
        raise ValueError(f"The key dummy overlaps the tray by {key:.4f} mm^3")
    # Tray pulled out until the bumps sit halfway between groove and open end.
    sliding = sleeve.intersect(tray.translate((-BUMP_X / 2, 0, 0)))
    box_ = sliding.BoundingBox()
    reach = max(box_.ymax, -box_.ymin) - CAVITY_WIDTH / 2
    if abs(reach - SLIDE_INTERFERENCE) > 1e-3:
        raise ValueError(f"Sliding interference {reach:.3f} mm, expected "
                         f"{SLIDE_INTERFERENCE:.3f} mm")
    print(f"fit: closed 0 mm^3, key 0 mm^3, sliding {reach:.2f} mm per side")


def overhangs(shape, limit_deg=45.0, tolerance=0.05):
    """Area (mm^2) by height of faces steeper than limit_deg from vertical."""
    vertices, triangles = shape.tessellate(tolerance, 0.2)
    threshold = -math.cos(math.radians(limit_deg)) - 1e-3
    areas = {}
    for a, b, c in triangles:
        p, q, s = vertices[a], vertices[b], vertices[c]
        normal = (q - p).cross(s - p)
        area = normal.Length / 2
        if area < 1e-9:
            continue
        if normal.z / normal.Length < threshold and min(p.z, q.z, s.z) > 0.2:
            level = round(min(p.z, q.z, s.z), 2)
            areas[level] = areas.get(level, 0.0) + area
    return areas


def check_printable(name, shape, bridge_z=None):
    """Only the flat bridge over the cavity end may face down."""
    for level, area in overhangs(shape).items():
        if bridge_z is not None and abs(level - bridge_z) < 0.01:
            continue
        if area > 1.0:
            raise ValueError(f"{name}: {area:.1f} mm^2 at z = {level} needs support")


def report(name, shape):
    vertices, _ = shape.tessellate(0.05, 0.2)
    points = [v.toTuple() for v in vertices]
    size = [max(p[i] for p in points) - min(p[i] for p in points) for i in range(3)]
    print(f"{name}: {size[0]:.2f} x {size[1]:.2f} x {size[2]:.2f} mm, "
          f"{shape.Volume() / 1000:.2f} cm^3, {shape.Volume() / 1000 * 1.24:.1f} g solid PLA")


if __name__ == "__main__":
    check_parameters()
    sleeve = make_sleeve()
    tray = make_tray()
    check_fit(sleeve, tray)
    printed = print_sleeve(sleeve)
    check_printable("sleeve.stl", printed, bridge_z=CAVITY_LENGTH)
    check_printable("tray.stl", tray)
    for name, part in (("sleeve.stl", printed), ("tray.stl", tray)):
        report(name, part)
        cq.exporters.export(part, str(DIRECTORY / name),
                            tolerance=0.05, angularTolerance=0.2)
