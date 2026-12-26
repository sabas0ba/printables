"""SO-101 follower: wrist mount for a Logitech C615 on its tripod-ready clip, mm.

The mount is a plate screwed to the outer face of the wrist roll part (the
gripper base) through its two M3 holes, with the nuts in the hex recesses
behind them, and a pad tilted toward the fingertips. A 1/4"-20 hex head bolt
slides sideways into a T-slot under the pad and its shank goes into the
tripod socket of the C615 clip, so the camera itself is not modified.

Coordinates: the gripper body frame of the SO-101 MuJoCo model, in mm. The
fingers point toward -z, the fixed jaw is on the -x side and the moving jaw
on the +x side. The plate sits on the +y face of the gripper. The STL is
written in its print orientation: the gripper x axis becomes z, so the plate
edge at the fixed-jaw side lies on the bed and the T-slot opens upward.

Interface values come from the SO-ARM100 repository (Apache-2.0), see
reference.toml and the README. No SO-ARM100 geometry is copied into the part.
"""

import math
from pathlib import Path

import cadquery as cq


DIRECTORY = Path(__file__).resolve().parent

# Gripper interface (Wrist_Roll_Follower_SO101.step, placed in the gripper frame).
FACE_Y = 24.0                  # outer flat face around the M3 holes
WALL = 3.5                     # wall between the face and the nut recess
NUT_RECESS = 3.3               # depth of the hex recess behind the wall
HOLES = ((-5.0, -23.4), (3.1, -23.4))   # (x, z) of the two M3 holes
FACE_X = (-10.1, 6.0)          # usable width of the face; +x side stays clear of the moving jaw
FACE_Z = (-27.75, -8.55)
NOTCH_X = -5.4                 # relief over the counterbored screw at the fixed-jaw edge
NOTCH_Z = (-15.65, -10.65)

# Screws: ISO 4762 M3 x 10 with ISO 4032 nuts (2.4 mm).
SCREW_LENGTH = 10.0
NUT_HEIGHT = 2.4
CLEARANCE_DIAMETER = 3.4
HEAD_BORE = 6.0                # counterbore and driver access for the 5.5 mm head
CLAMP = 3.6                    # plate under the screw head

# Camera bolt: 1/4"-20 UNC hex head bolt, 3/8" long (ASME B18.2.1 limits).
BOLT_ACROSS_FLATS = 11.13      # maximum (0.438 in)
BOLT_ACROSS_CORNERS = 12.29    # minimum (0.484 in): the pocket must be narrower to stop rotation
BOLT_HEAD_HEIGHT = 4.78        # maximum (0.188 in)
BOLT_SHANK = 6.35
BOLT_LENGTH = 9.525
POCKET_WIDTH = 11.6            # head pocket across the slot
POCKET_HEIGHT = 5.1
SLOT_WIDTH = 6.8
PAD_THICKNESS = 5.0            # pad material above the head; the bolt protrudes the rest
POCKET_FLOOR = 2.5

# Pad.
TILT = 35.0                    # pad normal tilted from +y toward -z (toward the fingertips)
PAD_ORIGIN = (39.0, -16.0)     # (y, z) of the pad top on the bolt axis
BOLT_X = -1.8
PAD_BELOW = 5.0                # pad reach from the bolt axis toward the fingers (down the slope)
PAD_ABOVE = 9.0                # pad reach toward the wrist
TOP_Z = -3.0                   # wrist parts sweep out to radius 38 mm from z = -1 (check.py)

PLATE_TOP = FACE_Y + 5.0

N_Y, N_Z = math.cos(math.radians(TILT)), -math.sin(math.radians(TILT))   # pad normal
V_Y, V_Z = -math.sin(math.radians(TILT)), -math.cos(math.radians(TILT))  # down the slope


def pad_point(along, depth):
    """(y, z) of a point `along` down the slope from the bolt axis, `depth` under the pad top."""
    oy, oz = PAD_ORIGIN
    return (oy + along * V_Y - depth * N_Y, oz + along * V_Z - depth * N_Z)


BOLT_PROTRUSION = BOLT_LENGTH - PAD_THICKNESS
BLOCK_DEPTH = PAD_THICKNESS + POCKET_HEIGHT + POCKET_FLOOR


def check_parameters():
    engagement = SCREW_LENGTH - CLAMP
    if not WALL + NUT_HEIGHT <= engagement <= WALL + NUT_RECESS - 0.1:
        raise ValueError(f"M3 x {SCREW_LENGTH} does not fill the nut without touching the motor")
    if BOLT_PROTRUSION > 5.0:
        raise ValueError("Bolt protrudes more than a shallow tripod socket")
    if POCKET_WIDTH < BOLT_ACROSS_FLATS + 0.3 or POCKET_HEIGHT < BOLT_HEAD_HEIGHT + 0.3:
        raise ValueError("Bolt head pocket too small")
    if POCKET_WIDTH > BOLT_ACROSS_CORNERS - 0.5:
        raise ValueError("Bolt head pocket lets the bolt turn")
    bore_top = max(z for _, z in HOLES) + HEAD_BORE / 2
    if pad_point(PAD_BELOW, 0.0)[1] < bore_top + 0.2:
        raise ValueError("The screw access bores would cut the pad top")


def section(points):
    """Polygon in the y-z plane, extruded over the face width along x."""
    width = FACE_X[1] - FACE_X[0]
    return (cq.Workplane("YZ", origin=(FACE_X[0], 0, 0))
            .polyline(points).close().extrude(width))


def convex_hull(points):
    points = sorted(set(points))
    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1])
                                     - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 0:
                out.pop()
            out.append(p)
        return out
    lower, upper = half(points), half(reversed(points))
    return lower[:-1] + upper[:-1]


def outline():
    plate = [(FACE_Y, FACE_Z[0]), (PLATE_TOP, FACE_Z[0]),
             (PLATE_TOP, FACE_Z[1]), (FACE_Y, FACE_Z[1])]
    pad = [pad_point(-PAD_ABOVE, 0.0), pad_point(PAD_BELOW, 0.0),
           pad_point(-PAD_ABOVE, BLOCK_DEPTH), pad_point(PAD_BELOW, BLOCK_DEPTH)]
    hull = convex_hull(plate + pad)
    return hull


def clip_below_face(shape):
    """Keep y >= FACE_Y (outside the gripper) and z <= TOP_Z (clear of the wrist)."""
    keep = (cq.Workplane("XY").box(100, 100, 100, centered=(True, False, False))
            .translate((0, FACE_Y, TOP_Z - 100)))
    return shape.intersect(keep)


def pad_plane(depth):
    """Local x along the slot (+x), local y down the slope, normal out of the pad."""
    y, z = pad_point(0.0, depth)
    return cq.Plane(origin=(BOLT_X, y, z), xDir=(1, 0, 0), normal=(0, N_Y, N_Z))


def slot_cutters():
    """Head pocket and shank slot, open toward +x (upward in the print)."""
    reach = FACE_X[1] - BOLT_X + 1.0
    closed = BOLT_ACROSS_FLATS / math.sqrt(3) + 0.25   # half the largest across corners plus clearance
    pocket = (cq.Workplane(pad_plane(PAD_THICKNESS + POCKET_HEIGHT))
              .center((reach - closed) / 2, 0).rect(reach + closed, POCKET_WIDTH)
              .extrude(POCKET_HEIGHT))
    slot = (cq.Workplane(pad_plane(PAD_THICKNESS + 0.2)).circle(SLOT_WIDTH / 2)
            .extrude(PAD_THICKNESS + 1.0)
            .union(cq.Workplane(pad_plane(PAD_THICKNESS + 0.2)).center(reach / 2, 0)
                   .rect(reach, SLOT_WIDTH).extrude(PAD_THICKNESS + 1.0)))
    return pocket.union(slot)


def teardrop(diameter, y0, y1, x, z):
    """Hole along y; the point faces +x, which is up in the print."""
    r = diameter / 2
    tip = r * math.sqrt(2)
    s = r / math.sqrt(2)
    plane = cq.Plane(origin=(x, y0, z), xDir=(0, 0, 1), normal=(0, 1, 0))
    # local x = gripper z, local y = normal x xDir = gripper x
    profile = (cq.Workplane(plane).circle(r).extrude(y1 - y0)
               .union(cq.Workplane(plane).polyline([(-s, s), (0, tip), (s, s)]).close()
                      .extrude(y1 - y0)))
    return profile


def screw_cutters():
    cut = None
    for x, z in HOLES:
        hole = teardrop(CLEARANCE_DIAMETER, FACE_Y - 1.0, FACE_Y + CLAMP + 0.1, x, z)
        bore = teardrop(HEAD_BORE, FACE_Y + CLAMP, FACE_Y + 60.0, x, z)
        both = hole.union(bore)
        cut = both if cut is None else cut.union(both)
    return cut


def notch_cutter():
    width = NOTCH_X - FACE_X[0] + 1.0
    height = NOTCH_Z[1] - NOTCH_Z[0]
    return (cq.Workplane("XY").box(width, PLATE_TOP - FACE_Y + 1.0, height, centered=False)
            .translate((FACE_X[0] - 1.0, FACE_Y - 1.0, NOTCH_Z[0])))


def build():
    check_parameters()
    body = clip_below_face(section(outline()))
    slot, screws = slot_cutters(), screw_cutters()
    if slot.intersect(screws).val().Volume() > 1e-6:
        raise ValueError("The screw access bores cut into the bolt slot")
    body = body.cut(slot).cut(screws).cut(notch_cutter())
    return body


def finish(shape):
    shape = shape.clean()
    if not shape.isValid() or len(shape.Solids()) != 1:
        raise ValueError("The part is not a valid single solid")
    return shape


def to_print(shape):
    """Gripper frame to print frame: gripper (x, y, z) -> print (y, z, x), bed at z = 0."""
    turned = shape.transformGeometry(cq.Matrix([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, -FACE_X[0]]]))
    return turned


def overhang_area(shape, limit_deg=45.0, tolerance=0.05):
    """Area (mm^2) of downward faces steeper than limit_deg from vertical, off the bed."""
    vertices, triangles = shape.tessellate(tolerance, 0.2)
    threshold = -math.cos(math.radians(limit_deg)) - 1e-3
    total = 0.0
    for a, b, c in triangles:
        p, q, s = vertices[a], vertices[b], vertices[c]
        normal = (q - p).cross(s - p)
        area = normal.Length / 2
        if area < 1e-9:
            continue
        if normal.z / normal.Length < threshold and min(p.z, q.z, s.z) > 0.2:
            total += area
    return total


def report(name, shape):
    box = shape.BoundingBox()
    grams = shape.Volume() / 1000 * 1.24  # solid PLA
    print(f"{name}: {box.xlen:.1f} x {box.ylen:.1f} x {box.zlen:.1f} mm, "
          f"{shape.Volume() / 1000:.1f} cm^3, {grams:.0f} g solid PLA")


if __name__ == "__main__":
    part = finish(build().val())
    box = part.BoundingBox()
    print("gripper frame", round(box.xmin, 2), round(box.xmax, 2), round(box.ymin, 2),
          round(box.ymax, 2), round(box.zmin, 2), round(box.zmax, 2))
    printed = finish(to_print(part))
    overhang = overhang_area(printed)
    print(f"overhang beyond 45 degrees: {overhang:.1f} mm^2")
    report("mount.stl", printed)
    cq.exporters.export(cq.Workplane().add(printed), str(DIRECTORY / "mount.stl"),
                        tolerance=0.02, angularTolerance=0.1)
