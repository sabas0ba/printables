"""Side-swing sheath case for one YubiKey 5C NFC worn in a silicone cover, millimetres.

The same one-part side-swing sheath as ../yubikey-5c-nfc-case, sized for the
key inside a silicone cover. The fitted object is modelled as the bare key
grown by one uniform silicone wall on every side of the plastic body, with the
USB-C plug protruding from the cover's front face. The cover's plug cap is not
modelled: it stays off the plug while the key is in the sheath.

One printed part (sleeve.stl). The sleeve and the key share a single keyring
hole at the back end, so a split ring or small carabiner stays through both
parts permanently. The spine side (-Y) and the front USB-C hood (+X) enclose
the key when closed; pushing the covered key's exposed side edge (+Y) clicks it
past a pair of flexible snap flaps near the front corner and swings the key 110
degrees out around the shared hole to expose the USB-C plug and the gold touch
disc. Recessed inner reliefs on both faces keep plastic off the gold touch
area regardless of which way up the key is inserted, and an internal shoulder
seat stops the covered body so a nose-first drop never loads the USB-C plug.

Model axes: the origin (0, 0, 0) is the centre of the shared keyring hole at
mid-thickness. +X runs toward the USB-C plug when closed, +Y is the open swing
side (-Y is the closed spine), and Z is the thickness (centred). sleeve.stl is
exported in print orientation with the flat spine (-Y) on the bed and +Y up,
printing without supports or bridges.
"""

import math
from pathlib import Path

import cadquery as cq


DIRECTORY = Path(__file__).resolve().parent

# Bare YubiKey 5C NFC. Overall size from Yubico's product page
# ("Dimensions (mm): 18 x 45 x 3.7"), read as width x length x thickness.
# Sub-features are nominal assumptions; replace with caliper measurements.
BARE_LENGTH = 45.0        # overall length including the USB-C plug
BARE_WIDTH = 18.0
BARE_THICKNESS = 3.7
BARE_CORNER_RADIUS = 1.0  # plan-view corner radius of the plastic body
BARE_PLUG_LENGTH = 6.7    # protruding USB-C metal tongue
BARE_HOLE_OFFSET = 4.5    # rear edge of the key to the keyring hole centre
BARE_TOUCH_FROM_BACK = 22.0  # rear edge of the key to the gold touch disc centre

# Silicone cover. The overall thickness of the covered key is an estimate
# (about 6 mm); the same wall is assumed on the sides, the back and the
# front face around the plug.
COVERED_THICKNESS = 6.0
SILICONE_WALL = (COVERED_THICKNESS - BARE_THICKNESS) / 2

# Fitted object: the key in its silicone cover.
KEY_LENGTH = BARE_LENGTH + SILICONE_WALL     # back wall added, front wall eats into the plug
KEY_WIDTH = BARE_WIDTH + 2 * SILICONE_WALL
KEY_THICKNESS = COVERED_THICKNESS
KEY_CORNER_RADIUS = BARE_CORNER_RADIUS + SILICONE_WALL
PLUG_LENGTH = BARE_PLUG_LENGTH - SILICONE_WALL  # plug protrusion past the cover's front face
PLUG_WIDTH = 8.3
PLUG_THICKNESS = 2.4
KEY_HOLE_DIAMETER = 4.5   # keyring hole in the key body (the cover's opening is wider)
KEY_HOLE_OFFSET = BARE_HOLE_OFFSET + SILICONE_WALL
TOUCH_FROM_BACK = BARE_TOUCH_FROM_BACK + SILICONE_WALL
TOUCH_DIAMETER = 10.0     # conservative keep-out circle for the gold touch area

# Clearances
KEY_CLEARANCE_XY = 0.30   # around the body width, shoulder seat and rear swing arc
KEY_CLEARANCE_Z = 0.25    # per side at the guide rails
END_CLEARANCE = 0.50      # radial gap between the USB-C tip arc and the hood
TOUCH_RELIEF = 0.45       # extra per-side Z recess over the touch-disc sweep

# Sleeve shell
FACE_WALL = 1.45          # top and bottom wall thickness at the guide rails
MIN_FACE_WALL = 0.80      # minimum wall left inside the touch relief
SPINE_WALL = 1.70         # closed -Y side wall (sits flat on the print bed)
END_WALL = 1.65           # closed +X wall around the USB-C tip
EAR_RADIUS = 6.00         # rounded rear ear around the shared keyring hole
STRAP_HOLE = 4.20         # teardrop hole (point toward +Y, up when printed)
REAR_SLOPE_DEG = 43.0     # rear nose slope to the bed (< 45 deg overhang limit)
THUMB_CUTOUT_Y = 8.15     # +Y rim height at the thumb push cutout (2 mm of cover edge exposed)
THUMB_CUTOUT_END = 17.5   # X where the +Y rim begins ramping up to the flap
HOOD_TOP_Y = 12.45        # +Y rim height over the detent flap and USB-C hood
TOP_CORNER_RADIUS = 2.0   # rounding of the top-front (+X, +Y) outer corner
OUTER_CHAMFER = 0.45      # perimeter chamfer on the +/-Z outer faces

# Snap detent flaps (at the +Y front rim, flexing in +/-Z along continuous X perimeters)
FLEX_SLOT_WIDTH = 0.80    # vertical slot freeing the front edge of the flaps
FLEX_SLOT_BOTTOM_Y = -2.0 # bottom of the vertical flex slot
SLIDE_INTERFERENCE = 0.40 # per-side Z pinch while the key swings through the gate
BUMP_CLEARANCE_Y = 0.05   # extra Y gap between the closed key and the bump foot
BUMP_TOP_MARGIN_Y = 0.10  # flat rim land left above the bump top ramp
BUMP_RAMP_SLOPE = 1.12    # dy / dz of the bump ramps (> 1 keeps overhangs < 45 deg)
BUMP_LENGTH_X = 4.40      # bump span along X near the free tip of the flap
BUMP_TIP_MARGIN = 0.40    # margin from the flex slot to the bump end

# Derived dimensions
BODY_LENGTH = KEY_LENGTH - PLUG_LENGTH
KEY_BACK_X = -KEY_HOLE_OFFSET
KEY_SHOULDER_X = BODY_LENGTH - KEY_HOLE_OFFSET
KEY_TIP_X = KEY_LENGTH - KEY_HOLE_OFFSET
TOUCH_X = TOUCH_FROM_BACK - KEY_HOLE_OFFSET

CAVITY_HALF_Z = KEY_THICKNESS / 2 + KEY_CLEARANCE_Z
OUTER_HALF_Z = CAVITY_HALF_Z + FACE_WALL
Y_CAVITY_MIN = -(KEY_WIDTH / 2 + KEY_CLEARANCE_XY)
Y_SPINE_OUTER = Y_CAVITY_MIN - SPINE_WALL

R_REAR_MAX = math.hypot(KEY_HOLE_OFFSET, KEY_WIDTH / 2)
R_REAR_CLEAR = R_REAR_MAX + KEY_CLEARANCE_XY + 0.15
X_SPINE_START = math.sqrt(max(0.0, R_REAR_CLEAR ** 2 - Y_CAVITY_MIN ** 2)) + 0.30

R_BODY_CORNER = (math.hypot(KEY_SHOULDER_X - KEY_CORNER_RADIUS,
                            KEY_WIDTH / 2 - KEY_CORNER_RADIUS) + KEY_CORNER_RADIUS)
R_SHOULDER_SEAT = R_BODY_CORNER + KEY_CLEARANCE_XY + 0.05
Y_SHOULDER_SEAT_TOP = -(PLUG_WIDTH / 2 + KEY_CLEARANCE_XY + 0.30)

R_PLUG_MAX = math.hypot(KEY_TIP_X, PLUG_WIDTH / 2)
R_END_INNER = R_PLUG_MAX + END_CLEARANCE
X_FRONT_OUTER = R_END_INNER + END_WALL

FLAP_RAMP_X1 = THUMB_CUTOUT_END + (HOOD_TOP_Y - THUMB_CUTOUT_Y)
FLEX_SLOT_X0 = KEY_SHOULDER_X - 0.20
FLEX_SLOT_X1 = FLEX_SLOT_X0 + FLEX_SLOT_WIDTH

BUMP_HEIGHT = KEY_CLEARANCE_Z + SLIDE_INTERFERENCE
BUMP_Y0 = KEY_WIDTH / 2 + KEY_CLEARANCE_XY + BUMP_CLEARANCE_Y
BUMP_Y1 = HOOD_TOP_Y - BUMP_TOP_MARGIN_Y
BUMP_RAMP_Y = BUMP_HEIGHT * BUMP_RAMP_SLOPE
BUMP_X1 = FLEX_SLOT_X0 - BUMP_TIP_MARGIN
BUMP_X0 = BUMP_X1 - BUMP_LENGTH_X

RELIEF_X0 = max(EAR_RADIUS + 1.5, TOUCH_X - TOUCH_DIAMETER / 2 - 4.0)
RELIEF_X1 = min(BUMP_X0 - 1.5, TOUCH_X + TOUCH_DIAMETER / 2 + 3.5)
RELIEF_Y0 = -(TOUCH_DIAMETER / 2 + 0.5)

OPEN_ANGLE = 110.0        # degrees the key swings out for USB-C use
MIN_INTERFERENCE = 0.20
MAX_INTERFERENCE = 0.40


def check_parameters():
    if not MIN_INTERFERENCE <= SLIDE_INTERFERENCE <= MAX_INTERFERENCE:
        raise ValueError(f"Detent interference {SLIDE_INTERFERENCE:.2f} mm is outside "
                         f"{MIN_INTERFERENCE}-{MAX_INTERFERENCE} mm")
    if FACE_WALL - TOUCH_RELIEF < MIN_FACE_WALL:
        raise ValueError("The touch relief leaves less than MIN_FACE_WALL in the sleeve")
    if STRAP_HOLE > KEY_HOLE_DIAMETER:
        raise ValueError("STRAP_HOLE is wider than KEY_HOLE_DIAMETER")
    if EAR_RADIUS - STRAP_HOLE / 2 < 1.5:
        raise ValueError("Less than 1.5 mm of wall remains around the shared hole")
    if THUMB_CUTOUT_Y < TOUCH_DIAMETER / 2 + 0.5:
        raise ValueError("The thumb cutout exposes the gold touch area when closed")
    if THUMB_CUTOUT_Y > KEY_WIDTH / 2 - 2.0:
        raise ValueError("The thumb cutout leaves less than 2 mm of key edge to push")
    if BUMP_Y1 - BUMP_Y0 < 2 * BUMP_RAMP_Y + 0.35:
        raise ValueError("HOOD_TOP_Y is too low for the 45-degree detent bump ramps")
    if BUMP_X0 < FLAP_RAMP_X1 + 1.0:
        raise ValueError("The detent bump runs into the thumb cutout ramp")
    if RELIEF_X1 <= RELIEF_X0 + 4.0:
        raise ValueError("Touch relief window is too narrow")
    if Y_SHOULDER_SEAT_TOP <= Y_CAVITY_MIN + 1.0:
        raise ValueError("PLUG_WIDTH leaves no room for the body shoulder seat")


def box(x0, x1, y0, y1, z0, z1):
    return (cq.Workplane("XY", origin=(x0, y0, z0))
            .rect(x1 - x0, y1 - y0, centered=False).extrude(z1 - z0))


def cylinder_z(radius, z0, z1):
    return cq.Workplane("XY", origin=(0, 0, z0)).circle(radius).extrude(z1 - z0)


def teardrop_y(x, y, diameter, z0, z1):
    """Teardrop in the XY plane with its 45-degree point toward +Y."""
    r = diameter / 2
    c = r / math.sqrt(2)
    profile = (cq.Workplane("XY", origin=(0, 0, z0))
               .moveTo(x - c, y + c)
               .threePointArc((x, y - r), (x + c, y + c))
               .lineTo(x, y + r * math.sqrt(2))
               .close())
    return profile.extrude(z1 - z0)


def outer_blank():
    """2D XY silhouette extruded across the sleeve thickness and chamfered."""
    alpha = math.radians(REAR_SLOPE_DEG)
    tx = -EAR_RADIUS * math.cos(alpha)
    ty = -EAR_RADIUS * math.sin(alpha)
    x_bed_back = tx + (ty - Y_SPINE_OUTER) * math.tan(alpha)
    mid_angle = 0.5 * (math.pi / 2 + (math.pi + alpha))
    arc_mid = (EAR_RADIUS * math.cos(mid_angle), EAR_RADIUS * math.sin(mid_angle))
    r_top = TOP_CORNER_RADIUS
    c = r_top / math.sqrt(2)

    profile = (cq.Workplane("XY", origin=(0, 0, -OUTER_HALF_Z))
               .moveTo(0.0, EAR_RADIUS)
               .threePointArc(arc_mid, (tx, ty))
               .lineTo(x_bed_back, Y_SPINE_OUTER)
               .lineTo(X_FRONT_OUTER, Y_SPINE_OUTER)
               .lineTo(X_FRONT_OUTER, HOOD_TOP_Y - r_top)
               .threePointArc((X_FRONT_OUTER - r_top + c, HOOD_TOP_Y - r_top + c),
                              (X_FRONT_OUTER - r_top, HOOD_TOP_Y))
               .lineTo(FLAP_RAMP_X1, HOOD_TOP_Y)
               .lineTo(THUMB_CUTOUT_END, THUMB_CUTOUT_Y)
               .close())
    solid = profile.extrude(2 * OUTER_HALF_Z)
    if OUTER_CHAMFER > 0:
        # Chamfer at 42 deg in Z (0.45 in XY x 0.50 in Z) so the spine edges on
        # the bed stay comfortably shallower than the 45-degree overhang limit.
        solid = solid.faces(">Z or <Z").edges().chamfer(OUTER_CHAMFER, OUTER_CHAMFER * 1.12)
    return solid


def detent_bump(side):
    """Inward snap bump on one flap (side = +1 on +Z wall, -1 on -Z wall).

    Built by lofting a base rectangle on the inner wall to a smaller top
    rectangle inset on all four sides, with a 0.05 mm root pad embedded into
    the wall so the union is clean without protruding past BUMP_Y1.
    """
    z_base = side * CAVITY_HALF_Z
    bevel_x = BUMP_HEIGHT * BUMP_RAMP_SLOPE
    cx = 0.5 * (BUMP_X0 + BUMP_X1)
    cy = 0.5 * (BUMP_Y0 + BUMP_Y1)
    w0, h0 = BUMP_X1 - BUMP_X0, BUMP_Y1 - BUMP_Y0
    w1, h1 = w0 - 2 * bevel_x, h0 - 2 * BUMP_RAMP_Y
    if side > 0:
        frustum = (cq.Workplane("XY", origin=(cx, cy, z_base - BUMP_HEIGHT))
                   .rect(w1, h1).workplane(offset=BUMP_HEIGHT).rect(w0, h0).loft())
        pad = cq.Workplane("XY", origin=(cx, cy, z_base)).rect(w0, h0).extrude(0.05)
    else:
        frustum = (cq.Workplane("XY", origin=(cx, cy, z_base))
                   .rect(w0, h0).workplane(offset=BUMP_HEIGHT).rect(w1, h1).loft())
        pad = cq.Workplane("XY", origin=(cx, cy, z_base - 0.05)).rect(w0, h0).extrude(0.05)
    return frustum.union(pad)


def make_sleeve():
    sleeve = outer_blank()

    # Main slot cavity: bounded at the front by the USB-C tip sweep cylinder
    # r = R_END_INNER, stepped inward to r = R_SHOULDER_SEAT below the USB-C
    # plug so the plastic body shoulder stops before the USB-C tip touches the
    # hood, bounded along the spine by y = Y_CAVITY_MIN, and open for
    # x < X_SPINE_START so the key's rear corner swings between the ears.
    plug_sweep = cylinder_z(R_END_INNER, -CAVITY_HALF_Z, CAVITY_HALF_Z).intersect(
        box(-R_END_INNER - 1, R_END_INNER + 1, Y_SHOULDER_SEAT_TOP, HOOD_TOP_Y + 2,
            -CAVITY_HALF_Z, CAVITY_HALF_Z))
    body_sweep = cylinder_z(R_SHOULDER_SEAT, -CAVITY_HALF_Z, CAVITY_HALF_Z).intersect(
        box(-R_SHOULDER_SEAT - 1, R_SHOULDER_SEAT + 1, Y_CAVITY_MIN, HOOD_TOP_Y + 2,
            -CAVITY_HALF_Z, CAVITY_HALF_Z))
    rear_escape = box(-EAR_RADIUS - 2, X_SPINE_START, Y_SPINE_OUTER - 1, HOOD_TOP_Y + 2,
                      -CAVITY_HALF_Z, CAVITY_HALF_Z)
    sleeve = sleeve.cut(plug_sweep).cut(body_sweep).cut(rear_escape)

    # Touch-area relief on both inner faces so neither face ever touches the
    # gold capacitive disc when closed or during the swing.
    relief_half_z = CAVITY_HALF_Z + TOUCH_RELIEF
    touch_pocket = cylinder_z(R_SHOULDER_SEAT, -relief_half_z, relief_half_z).intersect(
        box(RELIEF_X0, RELIEF_X1, RELIEF_Y0, HOOD_TOP_Y + 2,
            -relief_half_z, relief_half_z))
    sleeve = sleeve.cut(touch_pocket)

    # Shared keyring hole through both rear ears.
    sleeve = sleeve.cut(teardrop_y(0.0, 0.0, STRAP_HOLE,
                                   -OUTER_HALF_Z - 1, OUTER_HALF_Z + 1))

    # Vertical open-top flex slot freeing the front edge of the two snap flaps.
    sleeve = sleeve.cut(box(FLEX_SLOT_X0, FLEX_SLOT_X1,
                            FLEX_SLOT_BOTTOM_Y, HOOD_TOP_Y + 2,
                            -OUTER_HALF_Z - 1, OUTER_HALF_Z + 1))

    for side in (1, -1):
        sleeve = sleeve.union(detent_bump(side))

    return finish(sleeve)


def key_dummy():
    """Covered key solid (silicone-covered body with keyring hole + USB-C plug)."""
    body = (cq.Workplane("XY", origin=(KEY_BACK_X + BODY_LENGTH / 2, 0, -KEY_THICKNESS / 2))
            .rect(BODY_LENGTH, KEY_WIDTH).extrude(KEY_THICKNESS)
            .edges("|Z").fillet(KEY_CORNER_RADIUS))
    plug = box(KEY_SHOULDER_X - 0.5, KEY_TIP_X,
               -PLUG_WIDTH / 2, PLUG_WIDTH / 2,
               -PLUG_THICKNESS / 2, PLUG_THICKNESS / 2)
    hole = cylinder_z(KEY_HOLE_DIAMETER / 2, -KEY_THICKNESS, KEY_THICKNESS)
    return finish(body.union(plug).cut(hole))


def touch_keepout_dummy():
    """Cylinder protruding 0.35 mm proud of both key faces over the touch disc."""
    half_z = KEY_THICKNESS / 2 + 0.35
    return finish(cq.Workplane("XY", origin=(TOUCH_X, 0, -half_z))
                  .circle(TOUCH_DIAMETER / 2).extrude(2 * half_z))


def finish(workplane):
    shape = workplane.val().clean()
    if not shape.isValid() or len(shape.Solids()) != 1:
        raise ValueError("The part is not a valid single solid")
    return shape


def print_sleeve(sleeve):
    """Spine (-Y) on the bed (z = 0), open side (+Y) pointing up (+Z)."""
    rotated = sleeve.rotate((0, 0, 0), (1, 0, 0), 90)
    return rotated.translate((0, 0, -Y_SPINE_OUTER))


def check_fit(sleeve):
    key = key_dummy()
    touch = touch_keepout_dummy()

    closed = sleeve.intersect(key).Volume()
    if closed > 1e-6:
        raise ValueError(f"Sleeve and key overlap by {closed:.4f} mm^3 when closed")

    # Verify the shoulder seat catches the body before the USB-C plug hits the hood
    # if the key is pushed +X by END_CLEARANCE.
    pushed = sleeve.intersect(key.translate((END_CLEARANCE, 0, 0)))
    if pushed.Volume() <= 1e-4 or pushed.BoundingBox().xmax > KEY_SHOULDER_X + 1.0:
        raise ValueError("The shoulder seat does not arrest +X push before the USB-C plug")

    # Sweep the key from 0 to 135 degrees around the shared keyring hole.
    # Overlap may occur ONLY inside the detent bump envelope while passing the
    # gate, and the gold touch keep-out must have zero overlap at every angle.
    bump_zone = box(BUMP_X0 - 0.2, BUMP_X1 + 0.2, BUMP_Y0 - 0.2, BUMP_Y1 + 0.2,
                    -CAVITY_HALF_Z - 0.1, CAVITY_HALF_Z + 0.1).val()
    peak_reach = 0.0
    for deg in list(range(0, 45, 2)) + list(range(45, 136, 5)):
        turned_key = key.rotate((0, 0, 0), (0, 0, 1), deg)
        turned_touch = touch.rotate((0, 0, 0), (0, 0, 1), deg)

        touch_hit = sleeve.intersect(turned_touch).Volume()
        if touch_hit > 1e-6:
            raise ValueError(f"Gold touch keep-out hits the sleeve at {deg} deg "
                             f"({touch_hit:.4f} mm^3)")

        hit = sleeve.intersect(turned_key)
        vol = hit.Volume()
        if vol <= 1e-6:
            continue
        outside_bumps = hit.cut(bump_zone).Volume()
        if outside_bumps > 1e-5:
            raise ValueError(f"Sleeve hits the key outside the detent bumps at {deg} deg "
                             f"({outside_bumps:.4f} mm^3)")
        if deg >= 40:
            raise ValueError(f"Key has not cleared the detent by {deg} deg ({vol:.4f} mm^3)")
        for solid in hit.Solids():
            peak_reach = max(peak_reach, solid.BoundingBox().zlen)

    if abs(peak_reach - SLIDE_INTERFERENCE) > 0.02:
        raise ValueError(f"Detent pinch {peak_reach:.3f} mm per side, expected "
                         f"{SLIDE_INTERFERENCE:.3f} mm")

    print(f"fit: closed 0 mm^3, touch 0 mm^3 (0-135 deg), "
          f"detent {peak_reach:.2f} mm per side")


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


def check_printable(name, shape):
    """No downward-facing overhangs or bridges anywhere above the bed."""
    for level, area in overhangs(shape).items():
        if area > 0.5:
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
    check_fit(sleeve)
    printed = print_sleeve(sleeve)
    check_printable("sleeve.stl", printed)
    report("sleeve.stl", printed)
    cq.exporters.export(printed, str(DIRECTORY / "sleeve.stl"),
                        tolerance=0.05, angularTolerance=0.2)
