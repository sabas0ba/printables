"""SO-101 follower: holder for a Logitech C615 on the gripper, mm.

One printed part and no other hardware. A band wraps the fixed-jaw end of the
gripper body (the wrist roll part) and snaps two pegs into the M3 holes of its
+y face; behind the fixed jaw it carries a holder for the camera standing as
it does on a desk: head upright and its clip folded into a stand under the
head. The camera slides into the holder from the back along its lens axis.
The holder is a sleeve of the camera's front outline plus a fit clearance, so
the camera passes through it; a frame in front of the head stops it, and a tab
in the holder floor snaps up behind the folded stand. The floor under the
stand and the tab behind it keep the clip from opening.

Coordinates: the gripper body frame of the SO-101 MuJoCo model, in mm. The
fingers point toward -z, the fixed jaw is on the -x side and the moving jaw
on the +x side. The holder uses the camera frame: origin at the lens on the
front face, x across the width, y along the lens axis (forward positive), z up
toward the head top. Its lens axis is tilted TILT degrees from -z toward -y,
toward the fingertips, and the head top faces the gripper, so the image is
upside down (rotate it by 180 degrees in software).

The STL is written in its print orientation: standing on the fixed-jaw end
(gripper x becomes z).

Interface values come from the SO-ARM100 repository (Apache-2.0), see
reference.toml and the README. BODY_OUTLINE is the convex outline of sections
of Wrist_Roll_Follower_SO101.step measured by check.py's source data; no
SO-ARM100 geometry is copied into the parts. The camera outline is measured
from Logitech's product photos, see FRONT and SIDE.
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

# Camera: Logitech C615 standing with its clip folded (the shooting position).
# Outlines measured from the front and side views in Logitech's product photos,
# scaled to the published width of 68.5 mm (support.logi.com); the side view by
# the head height of the front view. Depths are below the head top.
FRONT = (   # (depth, half width) of the front silhouette: head, then the folded stand
    (0.0, 6.7), (0.5, 15.7), (1.0, 20.4), (1.5, 23.8), (2.0, 25.8), (2.5, 27.3), (3.5, 29.2),
    (4.6, 30.4), (5.6, 31.3), (6.6, 31.9), (7.6, 32.4), (8.6, 32.8), (9.6, 33.0), (10.7, 33.3),
    (11.7, 33.5), (12.7, 33.7), (13.7, 33.8), (14.7, 33.9), (15.7, 34.1), (16.7, 34.2),
    (23.9, 34.2), (24.9, 34.1), (25.9, 33.9), (26.9, 33.8), (27.9, 33.7), (28.9, 33.4),
    (29.9, 33.2), (30.9, 32.9), (32.0, 32.7), (33.5, 31.9), (34.5, 31.4), (35.5, 30.5),
    (36.5, 29.6), (37.0, 28.9), (37.5, 28.1), (38.1, 26.8), (38.6, 25.3), (39.1, 23.1),
    (39.6, 21.1), (40.6, 20.9), (41.6, 20.7), (42.6, 20.5), (43.6, 20.1), (44.6, 19.7),
    (45.7, 19.0), (46.2, 18.6), (46.7, 17.9), (47.2, 17.2), (47.7, 16.2), (48.2, 14.5),
    (48.7, 12.6), (49.2, 8.9), (49.6, 6.2))
SIDE = (    # (depth, front, back) of the head's side silhouette, behind the front face
    (0.0, 4.2, 7.5), (0.6, 2.3, 9.5), (1.1, 1.4, 10.4), (1.7, 1.1, 10.8), (3.5, 0.9, 10.8),
    (4.0, 0.9, 11.9), (4.6, 0.7, 14.5), (5.2, 0.7, 16.3), (5.8, 0.6, 16.6), (6.9, 0.6, 16.8),
    (8.1, 0.4, 17.0), (9.2, 0.4, 17.1), (10.4, 0.3, 17.3), (11.5, 0.3, 17.4), (13.2, 0.1, 17.6),
    (16.1, 0.0, 17.6), (19.0, 0.0, 17.6), (19.6, 0.0, 17.8), (20.1, 0.0, 18.1), (20.7, 0.0, 19.9),
    (21.3, 0.0, 20.1), (24.8, 0.1, 20.3), (25.3, 0.1, 17.8), (26.5, 0.1, 17.3), (27.1, 0.1, 16.8),
    (28.2, 0.1, 16.7), (28.8, 0.3, 16.6), (29.4, 0.3, 16.1), (29.9, 0.3, 14.7), (30.5, 0.3, 11.5),
    (31.1, 0.3, 11.2), (32.2, 0.7, 11.1), (37.4, 0.9, 11.1), (38.0, 1.1, 10.4), (38.6, 1.9, 9.9),
    (39.1, 3.3, 8.6))
HEAD_BOTTOM = 38.6             # the head ends here in the front view; the stand shows below it
LENS_DOWN = 17.5               # lens centre below the head top, at the centre of the width
LENS_APERTURE = 5.0            # lens opening in the front photo
CABLE_DOWN = 21.9              # cable leaves the back of the head here, at the centre
# Folded stand, estimated: the clip plate and its rear leg as seen with the clip opened,
# folded under the head. Its bottom is the bottom of the front silhouette.
STAND_FRONT = 11.0             # behind the front face
STAND_BACK = 49.5
STAND_TOP = 32.7               # below the head top

FIT = 0.3                      # cavity clearance around the front silhouette
WALL = 2.0
LIP = 3.0                      # frame over the rim of the head front
SLEEVE_BACK = 19.0             # the sleeve walls end this far behind the front face
CHANNEL_TOP = 31.0             # behind the sleeve, walls only below this depth
TILT = 35.0
LENS_YZ = (44.4, -44.5)        # lens position in the gripper frame; its x puts the holder
                               # side on the print bed next to the band back

# Tab in the floor that snaps up behind the folded stand.
TAB_HALF = 5.0                 # half width at the floor surface; the slits widen it outward at 45 deg
TAB_LENGTH = 24.0
SLIT = 1.0
CATCH_GAP = 0.3                # behind the stand back
CATCH_HEIGHT = 2.0
CATCH_ANGLE = 55.0             # catch face, degrees from the floor
CATCH_TOP = 0.8
RAMP_ANGLE = 30.0              # insertion side

SURFACE = LENS_DOWN + FIT + WALL                     # outer face of the top wall
FLOOR = LENS_DOWN - FRONT[-1][0] - FIT               # cavity floor under the stand
CATCH_Y = -(STAND_BACK + CATCH_GAP)
CHANNEL_END = (STAND_BACK + CATCH_GAP + CATCH_HEIGHT / math.tan(math.radians(CATCH_ANGLE))
               + CATCH_TOP + CATCH_HEIGHT / math.tan(math.radians(RAMP_ANGLE)))
SIDE_REACH = max(w for _, w in FRONT) + FIT + WALL   # holder half width


def box(x0, x1, y0, y1, z0, z1):
    return (cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False)
            .translate((x0, y0, z0)))


def check_parameters():
    if PEG_HEIGHT > (BAND_WALL + 0.5) / 2:
        raise ValueError("Pegs too tall for the band to bend over")
    strain = 3 * PEG_HEIGHT * BAND_WALL / (2 * (HOLES[0][0] - STRUT_X) ** 2)
    if strain > 0.012:
        raise ValueError(f"+y arm strain {strain:.3f} while sliding on is too high")
    tab_strain = 3 * CATCH_HEIGHT * WALL / (2 * TAB_LENGTH ** 2)
    if tab_strain > 0.012:
        raise ValueError(f"Tab strain {tab_strain:.3f} is too high")
    if FLOOR + CATCH_HEIGHT > LENS_DOWN - HEAD_BOTTOM - 1.0:
        raise ValueError("The catch reaches the head while it slides in")
    if TAB_LENGTH > CHANNEL_END - STAND_FRONT - 5.0:
        raise ValueError("The tab runs past the stand front")
    for side, (x0, x1) in RIB_X.items():
        if x1 > BAND_END[side] - 0.5:
            raise ValueError("Crush ribs run past the band arm")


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


def lens_position():
    return (band_back() + SIDE_REACH, *LENS_YZ)


def to_gripper(shape):
    """Camera frame to gripper frame: head top toward the gripper, lens toward the fingertips."""
    return (shape.rotate((0, 0, 0), (0, 1, 0), 180).rotate((0, 0, 0), (1, 0, 0), -(90.0 + TILT))
            .translate(lens_position()))


def holder_frame_point(x, y, z):
    s, c = math.sin(math.radians(TILT)), math.cos(math.radians(TILT))
    lx, ly, lz = lens_position()
    return (lx - x, ly - y * s - z * c, lz - y * c + z * s)


def outline(rows=FRONT, bottom=None):
    """Front silhouette in the camera frame (x, z), counter-clockwise from the top."""
    rows = [r for r in rows if bottom is None or r[0] <= bottom]
    right = [(w, LENS_DOWN - d) for d, w in rows]
    return [(-x, z) for x, z in right] + [(x, z) for x, z in reversed(right)]


def head_outline():
    return outline(bottom=HEAD_BOTTOM)


def section(points, y0, y1, offset=0.0):
    """Polygon in the x-z plane, grown by `offset`, extruded from y0 to y1."""
    sketch = cq.Workplane("XZ", origin=(0, y1, 0)).polyline(points).close()
    if offset:
        sketch = sketch.offset2D(offset)
    return sketch.extrude(y1 - y0)


def side_section(points, x0, x1):
    """Polygon in the y-z plane, extruded from x0 to x1."""
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(points).close().extrude(x1 - x0)


def offset_points(points, distance, count=900):
    wire = cq.Workplane("XY").polyline(points).close().offset2D(distance).val()
    return [(p.x, p.y) for p in (wire.positionAt(i / count) for i in range(count))]


def camera():
    """Visual hull of the camera in its frame: front silhouette times side silhouette."""
    width = SIDE_REACH + 5
    profile = ([(-f, LENS_DOWN - d) for d, f, _ in SIDE]
               + [(-b, LENS_DOWN - d) for d, _, b in reversed(SIDE)])
    head = section(head_outline(), -40, 5).intersect(side_section(profile, -width, width))
    stand_side = [(-STAND_FRONT, LENS_DOWN - STAND_TOP), (-STAND_BACK, LENS_DOWN - STAND_TOP),
                  (-STAND_BACK, LENS_DOWN - FRONT[-1][0] - 0.01),
                  (-STAND_FRONT, LENS_DOWN - FRONT[-1][0] - 0.01)]
    stand = section(outline(), -60, 5).intersect(side_section(stand_side, -width, width))
    return head.union(stand)


def holder_outer():
    """Outer section: the convex hull of the silhouette grown by fit and wall, with 45 degree
    slopes on the +x side, which faces the print bed."""
    points = offset_points(outline(), FIT + WALL)
    bed = max(x for x, _ in points)
    high = max(x + z for x, z in points) - bed
    low = bed - max(x - z for x, z in points)
    return convex_hull(points + [(bed, high), (bed, low)])


def cavity_roof():
    """The cavity's -x side, which is the top when printing, closed by two 45 degree faces
    tangent to the silhouette instead of a flat ceiling; they still locate the camera."""
    points = [p for p in offset_points(outline(), FIT) if p[0] <= 0]
    upper = min(x - z for x, z in points)
    lower = min(x + z for x, z in points)
    peak = ((upper + lower) / 2, (lower - upper) / 2)
    return convex_hull(points + [peak])


def catch_section():
    run = CATCH_HEIGHT / math.tan(math.radians(CATCH_ANGLE))
    ramp = CATCH_HEIGHT / math.tan(math.radians(RAMP_ANGLE))
    top = FLOOR + CATCH_HEIGHT
    return [(CATCH_Y, FLOOR - 0.3), (CATCH_Y, FLOOR), (CATCH_Y - run, top),
            (CATCH_Y - run - CATCH_TOP, top), (CATCH_Y - run - CATCH_TOP - ramp, FLOOR),
            (CATCH_Y - run - CATCH_TOP - ramp, FLOOR - 0.3)]


def slits():
    inside, outside = FLOOR + 2.4, FLOOR - 8.0
    cut = None
    for side in (1, -1):
        def x(offset, z):
            return side * (TAB_HALF + offset + FLOOR - z)
        points = [(x(0, inside), inside), (x(SLIT, inside), inside),
                  (x(SLIT, outside), outside), (x(0, outside), outside)]
        slit = section(points, -CHANNEL_END - 1, -(CHANNEL_END - TAB_LENGTH))
        cut = slit if cut is None else cut.union(slit)
    return cut


def holder_cuts():
    """Cavity and window, and the space in front of the window."""
    cavity = section(outline(), -CHANNEL_END - 1, FIT, FIT)
    cavity = cavity.union(section(cavity_roof(), -CHANNEL_END - 1, FIT))
    window = section(head_outline(), -1, FIT + WALL + 15, -LIP)
    return cavity.union(window)


def holder(catch=True):
    y0, y1 = -CHANNEL_END, FIT + WALL
    shell = section(holder_outer(), y0, y1)
    shell = shell.cut(box(-60, 60, y0 - 1, -SLEEVE_BACK, LENS_DOWN - CHANNEL_TOP, 60))
    shell = shell.cut(holder_cuts()).cut(slits())
    if catch:
        shell = shell.union(side_section(catch_section(), -TAB_HALF + 0.5, TAB_HALF - 0.5))
    return shell


def strut():
    """Block between the band back and the top of the holder, behind STRUT_X."""
    points = [holder_frame_point(0, y, z)[1:] for y in (FIT + WALL, -SLEEVE_BACK)
              for z in (SURFACE, SURFACE - 10.0)]
    points += [(8.0, BAND_Z[0]), (8.0, BAND_Z[1])]
    x0 = band_back()
    return (cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(convex_hull(points)).close()
            .extrude(STRUT_X - x0))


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


def build(ribs=True, catch=True):
    check_parameters()
    mount = band(ribs).union(strut().cut(body_clearance())).union(to_gripper(holder(catch)))
    return mount.cut(to_gripper(holder_cuts()))


def finish(shape):
    shape = shape.clean()
    if not shape.isValid() or len(shape.Solids()) != 1:
        raise ValueError("The part is not a valid single solid")
    return shape


def mount_to_print(shape):
    """Gripper (x, y, z) -> print (y, z, x - band back): the fixed-jaw end on the bed."""
    return (shape.rotate((0, 0, 0), (0, 0, 1), -90).rotate((0, 0, 0), (1, 0, 0), -90)
            .translate((0, 0, -band_back())))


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
    shape = finish(mount_to_print(mount))
    report("mount.stl", shape)
    cq.exporters.export(cq.Workplane().add(shape), str(DIRECTORY / "mount.stl"),
                        tolerance=0.02, angularTolerance=0.1)
