"""SO-101 follower: holder for a folded Logitech C615 on the gripper, mm.

Two printed parts and no other hardware. The mount is a band that wraps the
fixed-jaw end of the gripper body (the wrist roll part) and snaps two pegs
into the M3 holes of its +y face, joined behind the fixed jaw to a holder that
encloses the camera with its clip folded. The camera slides into the holder
from the +x end, which the end clip then closes; the clip's arms snap behind
ridges on the holder. The holder cavity is the published outer size of the
C615 plus a fit clearance on every side, so the folded clip cannot open past
the cavity walls.

Coordinates: the gripper body frame of the SO-101 MuJoCo model, in mm. The
fingers point toward -z, the fixed jaw is on the -x side and the moving jaw
on the +x side. The holder uses a local frame: x along the camera width
(gripper x), y along the lens axis, z along the camera height. Its lens axis
is tilted TILT degrees from -z toward -y, toward the fingertips.

The STLs are written in their print orientation. The mount stands on the
fixed-jaw end (gripper x becomes z), the end clip on its outer face.

Interface values come from the SO-ARM100 repository (Apache-2.0), see
reference.toml and the README. BODY_OUTLINE is the convex outline of sections
of Wrist_Roll_Follower_SO101.step measured by check.py's source data; no
SO-ARM100 geometry is copied into the parts.
"""

import math
from pathlib import Path

import cadquery as cq


DIRECTORY = Path(__file__).resolve().parent

# Gripper body (Wrist_Roll_Follower_SO101.step in the gripper frame).
# Convex outline (x, y) of its sections between z = -31 and -11, for x <= 6.
BODY_OUTLINE = (
    (-35.20, -12.83), (-35.17, -13.18), (-35.11, -13.53), (-34.96, -14.04), (-34.82, -14.36),
    (-34.65, -14.68), (-34.46, -14.97), (-34.11, -15.37), (-33.84, -15.60), (-33.55, -15.80),
    (-33.23, -15.96), (-13.64, -23.45), (-13.25, -23.59), (-12.85, -23.71), (-12.37, -23.83),
    (-12.04, -23.89), (-11.65, -23.95), (-11.34, -23.98), (-10.99, -24.00), (1.05, -24.00),
    (1.38, -23.96), (1.71, -23.90), (2.03, -23.80), (2.34, -23.67), (2.63, -23.51),
    (2.91, -23.32), (3.16, -23.10), (3.39, -22.85), (3.68, -22.44), (3.83, -22.14),
    (3.95, -21.83), (4.03, -21.50), (4.07, -21.17), (5.99, 17.20), (5.98, 24.00),
    (-10.96, 24.00), (-11.45, 23.97), (-11.87, 23.92), (-12.26, 23.85), (-12.63, 23.77),
    (-13.05, 23.65), (-13.48, 23.51), (-33.07, 15.59), (-33.39, 15.45), (-33.70, 15.27),
    (-33.98, 15.05), (-34.23, 14.81), (-34.46, 14.53), (-34.74, 14.09), (-34.89, 13.77),
    (-35.06, 13.26), (-35.14, 12.92), (-35.20, 12.39)
)
FACE_Y = 24.0                  # flat outer faces at y = +-24 for x >= -13.6
HOLES = ((-5.0, -23.4), (3.1, -23.4))   # (x, z) of the two M3 holes in the +y face
SCREW_HEADS = ((-8.8, 1), (-12.6, -1))  # (x, side) of counterbored screws at z = SCREW_Z
SCREW_Z = -13.1

# Band around the body.
BAND_Z = (-30.0, -12.0)
BAND_FIT = 0.25                # clearance to the body outline
BAND_WALL = 3.0
BAND_END = {1: 5.0, -1: -4.5}  # x where the +y and -y arms end, short of the moving jaw
PEG_DIAMETER = 3.0             # into the 3.2 mm holes
PEG_HEIGHT = 1.0               # snap depth; the +y arm bends out by this much while sliding on
DRIVER_HOLE = 4.6              # access to the counterbored screws next to the band top
RIB_Z = (-28.5, -17.5)         # crush ribs along x on the inner flat faces of both arms
RIB_X = {1: (-10.5, 4.5), -1: (-10.5, -5.0)}   # inside the arm ends
RIB_BASE = 0.8
RIB_INTERFERENCE = 0.1         # rib crest past the body face; the ribs take up the band fit
STRUT_X = -30.0                # the holder joins the band only behind this x, so the +y arm can bend

# Camera: Logitech C615 with its clip folded, published outer size (support.logi.com).
CAMERA = (68.5, 40.4, 34.4)    # width (local x), depth (local y, lens axis), height (local z)
FIT = 0.3                      # cavity clearance on every side
WALL = 2.0
LIP = 3.0                      # frame around the front window
CABLE_SLOT = 7.0               # slot along the back wall, from the centre to the +x end
TILT = 35.0
CENTER = (-1.9, 56.0, -28.0)   # camera centre in the gripper frame

# End clip and the ridges it snaps behind.
CLIP_PLATE = 2.0
ARM_Y = 12.0                   # arm centres, +- along the lens axis
ARM_WIDTH = 8.0
ARM_THICKNESS = 1.6
ARM_LENGTH = 14.0              # from the clip plate to the hook tip
HOOK = 1.2                     # hook length along x
RIDGE_HEIGHT = 0.8
RIDGE_TOP = 1.0
RIDGE_RAMP = 30.0              # ramp angle on the insertion side, degrees from the wall
GAP = 0.1
SIDE_LIP = 1.5                 # clip lips over the front and back walls
SIDE_LIP_REACH = 3.0

A = CAMERA[0] / 2 + FIT        # cavity half sizes in the holder frame
B = CAMERA[1] / 2 + FIT
H = CAMERA[2] / 2 + FIT
SURFACE = H + WALL             # outer face of the top and bottom walls
RIDGE_X = A - ARM_LENGTH + HOOK + GAP   # catch face of the ridges


def box(x0, x1, y0, y1, z0, z1):
    return (cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False)
            .translate((x0, y0, z0)))


def prism_xz(points, y0, y1):
    """Polygon in the x-z plane, extruded from y0 to y1."""
    return cq.Workplane("XZ", origin=(0, y1, 0)).polyline(points).close().extrude(y1 - y0)


def mirror_z(points):
    return [(x, -z) for x, z in reversed(points)]


def check_parameters():
    if PEG_HEIGHT > (BAND_WALL + 0.5) / 2:
        raise ValueError("Pegs too tall for the band to bend over")
    strain = 3 * PEG_HEIGHT * BAND_WALL / (2 * (HOLES[0][0] - STRUT_X) ** 2)
    if strain > 0.012:
        raise ValueError(f"+y arm strain {strain:.3f} while sliding on is too high")
    arm_strain = 3 * RIDGE_HEIGHT * ARM_THICKNESS / (2 * ARM_LENGTH ** 2)
    if arm_strain > 0.012:
        raise ValueError(f"Clip arm strain {arm_strain:.3f} is too high")
    if RIDGE_X + RIDGE_TOP + RIDGE_HEIGHT / math.tan(math.radians(RIDGE_RAMP)) > A - 1.0:
        raise ValueError("Ridges reach the end of the holder")
    if ARM_Y + ARM_WIDTH / 2 > B + WALL - 1.0 or ARM_Y - ARM_WIDTH / 2 < CABLE_SLOT / 2:
        raise ValueError("Clip arms do not fit across the holder")
    for side, (x0, x1) in RIB_X.items():
        if x1 > BAND_END[side] - 0.5:
            raise ValueError("Crush ribs run past the band arm")
    if CENTER[0] - A - WALL > band_back() + 0.01:
        raise ValueError("Holder end must reach the band back so both stand on the bed")


def band_back():
    return min(x for x, _ in BODY_OUTLINE) - BAND_FIT - BAND_WALL


def band(ribs=True, pegs=True):
    height = BAND_Z[1] - BAND_Z[0]
    profile = cq.Workplane("XY").polyline(BODY_OUTLINE).close()
    inner = profile.offset2D(BAND_FIT).extrude(height).translate((0, 0, BAND_Z[0]))
    outer = (cq.Workplane("XY").polyline(BODY_OUTLINE).close()
             .offset2D(BAND_FIT + BAND_WALL, "intersection")
             .extrude(height).translate((0, 0, BAND_Z[0])))
    ring = outer.cut(inner)
    ring = ring.cut(box(BAND_END[1], 60, 0, 40, -60, 20))
    ring = ring.cut(box(BAND_END[-1], 60, -40, 0, -60, 20))
    face = FACE_Y + BAND_FIT
    for x, z in HOLES if pegs else ():
        peg = (cq.Workplane("XZ", origin=(x, face + 0.5, z)).circle(PEG_DIAMETER / 2)
               .extrude(PEG_HEIGHT + 0.5))
        # 45 degree lead-in on the +x side; straight catch face on the -x side.
        keep = (cq.Workplane("XY").box(20, 20, 20).translate((0, 10, 0))
                .rotate((0, 0, 0), (0, 0, 1), 45).translate((x - 0.3, face - PEG_HEIGHT, z)))
        keep = keep.union(box(x - 20.3, x - 0.3, face - PEG_HEIGHT, face + 20, z - 10, z + 10))
        ring = ring.union(peg.intersect(keep))
    if ribs:
        for side in (1, -1):
            base = side * (FACE_Y + BAND_FIT + 0.2)
            crest = side * (FACE_Y - RIB_INTERFERENCE)
            for z in RIB_Z:
                section = [(base, z - RIB_BASE / 2), (crest, z), (base, z + RIB_BASE / 2)]
                x0, x1 = RIB_X[side]
                ring = ring.union(cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(section)
                                  .close().extrude(x1 - x0))
    for x, side in SCREW_HEADS:
        ring = ring.cut(cq.Workplane("XZ", origin=(x, 40 * side, SCREW_Z))
                        .circle(DRIVER_HOLE / 2).extrude(20 * side))
    return ring


def body_clearance():
    """The body outline grown by the band fit, over the full height of the parts."""
    return (cq.Workplane("XY").polyline(BODY_OUTLINE).close().offset2D(BAND_FIT)
            .extrude(120).translate((0, 0, -100)))


def to_gripper(shape):
    """Holder frame to gripper frame."""
    return (shape.rotate((0, 0, 0), (1, 0, 0), -(90.0 + TILT)).translate(CENTER))


def holder_frame_point(x, y, z):
    t = math.radians(TILT)
    return (CENTER[0] + x,
            CENTER[1] - y * math.sin(t) + z * math.cos(t),
            CENTER[2] - y * math.cos(t) - z * math.sin(t))


def ridge(top):
    run = RIDGE_HEIGHT / math.tan(math.radians(RIDGE_RAMP))
    points = [(RIDGE_X, SURFACE - 0.2), (RIDGE_X, SURFACE + RIDGE_HEIGHT),
              (RIDGE_X + RIDGE_TOP, SURFACE + RIDGE_HEIGHT),
              (RIDGE_X + RIDGE_TOP + run, SURFACE - 0.2)]
    if not top:
        points = mirror_z(points)
    return points


def holder():
    shell = box(-A - WALL, A, -B - WALL, B + WALL, -SURFACE, SURFACE)
    shell = shell.cut(box(-A, A + 1, -B, B, -H, H))
    shell = shell.cut(box(-A + LIP, A - LIP, B - 1, B + WALL + 1, -H + LIP, H - LIP))
    shell = shell.cut(box(0, A + 1, -B - WALL - 1, -B + 1, -CABLE_SLOT / 2, CABLE_SLOT / 2))
    for top in (True, False):
        for side in (1, -1):
            y = side * ARM_Y
            shell = shell.union(prism_xz(ridge(top), y - ARM_WIDTH / 2 - 0.5,
                                         y + ARM_WIDTH / 2 + 0.5))
    return shell


def strut():
    """Block between the band back and the holder bottom, behind STRUT_X."""
    bottom = [holder_frame_point(0, y, -SURFACE)[1:] for y in (-B - WALL, B + WALL)]
    points = [(y, z) for y, z in bottom]
    points += [(8.0, BAND_Z[0]), (8.0, BAND_Z[1])]
    hull = convex_hull(points)
    x0 = band_back()
    block = (cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(hull).close()
             .extrude(STRUT_X - x0))
    return block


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


def end_clip():
    """In the holder frame."""
    zc = SURFACE + RIDGE_HEIGHT + GAP + ARM_THICKNESS
    reach = B + WALL + GAP + SIDE_LIP
    plate = box(A, A + CLIP_PLATE, -reach, reach, -zc, zc)
    for side in (1, -1):
        y0 = B + WALL + GAP if side > 0 else -B - WALL - GAP - SIDE_LIP
        plate = plate.union(box(A - SIDE_LIP_REACH, A + CLIP_PLATE, y0, y0 + SIDE_LIP,
                                -SURFACE, SURFACE))
    under = SURFACE + RIDGE_HEIGHT + GAP          # arm underside
    tip = A - ARM_LENGTH
    hook_bottom = SURFACE + GAP
    for top in (True, False):
        arm = [(tip, under), (tip, hook_bottom + 0.6), (tip + 0.6, hook_bottom),
               (tip + HOOK, hook_bottom), (tip + HOOK, under),
               (A + 0.1, under), (A + 0.1, zc), (tip, zc)]
        if not top:
            arm = mirror_z(arm)
        for side in (1, -1):
            y = side * ARM_Y
            plate = plate.union(prism_xz(arm, y - ARM_WIDTH / 2, y + ARM_WIDTH / 2))
    # Notch matching the cable slot in the back wall, through the plate and the back lip.
    return plate.cut(box(A - SIDE_LIP_REACH - 1, A + CLIP_PLATE + 1, -reach - 1, -B + 1,
                         -CABLE_SLOT / 2, CABLE_SLOT / 2))


def build(ribs=True):
    check_parameters()
    mount = band(ribs).union(strut().cut(body_clearance())).union(to_gripper(holder()))
    return mount


def build_clip():
    return to_gripper(end_clip())


def finish(shape):
    shape = shape.clean()
    if not shape.isValid() or len(shape.Solids()) != 1:
        raise ValueError("The part is not a valid single solid")
    return shape


def mount_to_print(shape):
    """Gripper (x, y, z) -> print (y, z, x - band back): the fixed-jaw end on the bed."""
    return (shape.rotate((0, 0, 0), (0, 0, 1), -90).rotate((0, 0, 0), (1, 0, 0), -90)
            .translate((0, 0, -band_back())))


def clip_to_print(shape):
    """Holder frame (x, y, z) -> print (-y, z, A + plate - x): the plate's outer face on the bed."""
    return (shape.rotate((0, 0, 0), (0, 0, 1), 90).rotate((0, 0, 0), (1, 0, 0), -90)
            .translate((0, 0, A + CLIP_PLATE)))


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
    box_ = shape.BoundingBox()
    grams = shape.Volume() / 1000 * 1.24  # solid PLA
    print(f"{name}: {box_.xlen:.1f} x {box_.ylen:.1f} x {box_.zlen:.1f} mm, "
          f"{shape.Volume() / 1000:.1f} cm^3, {grams:.0f} g solid PLA, "
          f"overhang beyond 45 degrees {overhang_area(shape):.1f} mm^2")


if __name__ == "__main__":
    mount = finish(build().val())
    box_ = mount.BoundingBox()
    print("gripper frame", *(round(v, 2) for v in (box_.xmin, box_.xmax, box_.ymin,
                                                   box_.ymax, box_.zmin, box_.zmax)))
    clip = finish(end_clip().val())
    for name, shape in (("mount.stl", finish(mount_to_print(mount))),
                        ("clip.stl", finish(clip_to_print(clip)))):
        report(name, shape)
        cq.exporters.export(cq.Workplane().add(shape), str(DIRECTORY / name),
                            tolerance=0.02, angularTolerance=0.1)
