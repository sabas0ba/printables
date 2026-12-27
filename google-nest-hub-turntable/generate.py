"""Two-part printed turntable for a Google Nest Hub (2nd gen), millimetres.

base.stl sits on the table. Its flat annular thrust land carries the platter,
a hollow spigot centres it, and a low outer rim catches it if the display is
pushed and the platter starts to tilt. platter.stl carries the display's
stadium-shaped foot in a stadium seat with 45-degree walls: the foot rests on
the front and rear slopes, which centre it, and turning the foot in the seat
lifts it up the slopes, so the display drives the platter. A stop block on the
base runs in a channel under the platter and meets a dam in that channel,
limiting the turn to just under half a turn each way so the power cable never
winds up.

The power jack sits in the display's rear, off centre. The cable leaves it
through an opening in the rear of the seat wall, runs along an open groove in
the platter top to the centre, down through the spigot and out of the base
along an open groove in the base underside. An arrow engraved in the deck
marks the side the display faces.

Model axes: the origin is on the table at the rotation axis. +Z is up and +Y
is the direction the display faces at the centre of its travel; the cable
leaves toward -Y. Seen from the display's rear, +X is to the right. base.stl is exported as modelled (underside on the bed).
platter.stl is exported in print orientation, with its flat underside on the
bed (z = 0). Both parts print without supports or bridges.
"""

import math
from pathlib import Path

import cadquery as cq


DIRECTORY = Path(__file__).resolve().parent

# Google Nest Hub, overall size from Google's specifications (Width, Depth,
# Height) and device weight.
NEST_HUB = {
    "1st gen": {"width": 178.5, "depth": 67.3, "height": 118.0, "mass_g": 480},
    "2nd gen": {"width": 177.4, "depth": 69.5, "height": 120.4, "mass_g": 558},
}

# Foot of the display. Google publishes no footprint. The foot is a stadium
# (straight sides, semicircular ends) narrower than the display. Width and
# depth are (min, nominal, max) ranges estimated from photos of a 2nd gen
# resting in a printed test seat of known size, and the seat is sized to
# centre any foot inside them.
FOOT_WIDTH = (115.0, 121.0, 127.0)
FOOT_DEPTH = (64.0, 67.0, 70.0)
SCREEN_LIFT = 10.0         # lowest estimated height of the display's lower edge above the foot

# Bambu Lab A2L build volume (X, Y, Z) from Bambu Lab.
BED = (330.0, 320.0, 325.0)

# Assumed cable sizes (Google publishes only the cable length).
CABLE_DIAMETER = 4.0       # upper bound for the thin DC cable
PLUG_DIAMETER = 14.0       # upper bound for the DC plug and its strain relief

# Seat for the foot: a stadium recess whose walls slope out at 45 degrees.
SEAT_FLOOR_WIDTH = 117.0   # stadium at the seat floor (deck top)
SEAT_FLOOR_DEPTH = 61.0
SEAT_HEIGHT = 8.0          # wall height; the top stadium is larger by 2 * SEAT_HEIGHT
SEAT_WALL = 3.0            # flat top of the seat wall
SEAT_CHAMFER = 0.8         # on the outer top edge of the seat wall
JACK_X = 30.0              # power jack centre, right of the foot centre seen from the rear
PLUG_LENGTH = 25.0         # plug and strain relief, straight back from the foot's rear
CABLE_OPENING_WIDTH = 30.0 # opening in the rear of the seat wall, centred on JACK_X
MARK_SIZE = 10.0           # front arrow engraved in the deck
MARK_DEPTH = 0.6
LIFT_LOCK = 0.5            # foot rise that defines the reported locking angle

# Platter
PLATTER_RADIUS = 80.0
PLATTER_THICKNESS = 12.0
DECK_CHAMFER = 1.0
CABLE_GROOVE_WIDTH = 6.0
CABLE_GROOVE_DEPTH = 5.0

# Base
BASE_RADIUS = 80.0
BASE_TOP = 10.0            # top of the base plate
BASE_CHAMFER = 0.8         # 45-degree chamfer on the top outer edge of the rim
THRUST_R_IN = 26.0         # flat annular land carrying the platter
THRUST_R_OUT = 30.0
THRUST_HEIGHT = 1.5        # land top above BASE_TOP; the platter underside sits here
SPIGOT_R_IN = 11.0         # hollow centring spigot; the cable runs through it
SPIGOT_R_OUT = 15.0
SPIGOT_HEIGHT = 6.0        # into the platter bore, above the platter underside
SPIGOT_CHAMFER = 0.5
SPIGOT_CLEARANCE = 0.4     # radial, between the spigot and the platter bore
RIM_R_IN = 72.0            # anti-tilt rim, normally clear of the platter
RIM_GAP = 0.4
BASE_GROOVE_WIDTH = 7.0    # cable groove under the base, gable roof at 45 degrees
BASE_GROOVE_WALL = 3.0

# Rotation stop
STOP_RADIUS = 66.0         # centre radius of the stop channel
CHANNEL_WIDTH = 6.0        # radial width of the stop channel under the platter
CHANNEL_WALL = 1.5         # vertical part of the channel side walls
STOP_CLEARANCE = 0.6       # block to channel, radially and to the roof
BLOCK_WIDTH = 4.0          # tangential width of the stop block on the base
DAM_WIDTH = 4.0            # chord width of the dam left in the stop channel
MIN_TRAVEL_DEG = 176.0     # required turn each way from the centre position

MIN_SKIN = 2.0

# Derived dimensions
PLATTER_Z0 = BASE_TOP + THRUST_HEIGHT          # platter underside in the assembly
DECK_Z = PLATTER_Z0 + PLATTER_THICKNESS        # deck top (seat floor) in the assembly
SEAT_TOP_WIDTH = SEAT_FLOOR_WIDTH + 2 * SEAT_HEIGHT
SEAT_TOP_DEPTH = SEAT_FLOOR_DEPTH + 2 * SEAT_HEIGHT
SEAT_OUTER_WIDTH = SEAT_TOP_WIDTH + 2 * SEAT_WALL
SEAT_OUTER_DEPTH = SEAT_TOP_DEPTH + 2 * SEAT_WALL
BORE_RADIUS = SPIGOT_R_OUT + SPIGOT_CLEARANCE
SPIGOT_TOP = PLATTER_Z0 + SPIGOT_HEIGHT
RIM_TOP = PLATTER_Z0 - RIM_GAP
GROOVE_FLOOR = DECK_Z - CABLE_GROOVE_DEPTH
CHANNEL_R_IN = STOP_RADIUS - CHANNEL_WIDTH / 2
CHANNEL_R_OUT = STOP_RADIUS + CHANNEL_WIDTH / 2
CHANNEL_PEAK = PLATTER_Z0 + CHANNEL_WALL + CHANNEL_WIDTH / 2
BLOCK_HALF = CHANNEL_WIDTH / 2 - STOP_CLEARANCE
BLOCK_SHOULDER = PLATTER_Z0 + CHANNEL_WALL
BLOCK_PEAK = BLOCK_SHOULDER + BLOCK_HALF
BASE_GROOVE_PEAK = BASE_GROOVE_WALL + BASE_GROOVE_WIDTH / 2
# The deck groove runs from the centre to the point behind the plug where the cable bends down.
GROOVE_ANGLE = math.degrees(math.atan2(-(FOOT_DEPTH[1] / 2 + PLUG_LENGTH), JACK_X))
MARK_Y0 = (SEAT_OUTER_DEPTH / 2 + PLATTER_RADIUS - MARK_SIZE) / 2      # arrow base line


def foot_cases():
    """Corners and centre of the estimated foot range, (width, depth)."""
    cases = [(w, d) for w in (FOOT_WIDTH[0], FOOT_WIDTH[2]) for d in (FOOT_DEPTH[0], FOOT_DEPTH[2])]
    return [(FOOT_WIDTH[1], FOOT_DEPTH[1])] + cases


def check_parameters():
    if GROOVE_FLOOR - CHANNEL_PEAK < MIN_SKIN:
        raise ValueError("The cable groove leaves too thin a skin over the stop channel")
    if GROOVE_FLOOR < SPIGOT_TOP + 0.5:
        raise ValueError("The spigot top is not below the platter cable groove floor")
    if BASE_TOP - BASE_GROOVE_PEAK < MIN_SKIN:
        raise ValueError("The base cable groove leaves too thin a base plate")
    if CABLE_GROOVE_WIDTH < CABLE_DIAMETER + 1.0 or CABLE_GROOVE_DEPTH < CABLE_DIAMETER + 0.5:
        raise ValueError("The platter cable groove is too small for CABLE_DIAMETER")
    if BASE_GROOVE_WIDTH < CABLE_DIAMETER + 1.0 or BASE_GROOVE_WALL < CABLE_DIAMETER - 1.0:
        raise ValueError("The base cable groove is too small for CABLE_DIAMETER")
    if 2 * SPIGOT_R_IN < PLUG_DIAMETER + 4.0:
        raise ValueError("The plug does not pass through the spigot")
    if CHANNEL_R_OUT + 1.0 > RIM_R_IN or CHANNEL_R_IN < THRUST_R_OUT + 2.0:
        raise ValueError("The stop channel overlaps the rim or the thrust land")
    if BLOCK_PEAK > CHANNEL_PEAK - STOP_CLEARANCE + 1e-9:
        raise ValueError("The stop block reaches the channel roof")
    if SEAT_OUTER_WIDTH / 2 > PLATTER_RADIUS - DECK_CHAMFER - 1.0:
        raise ValueError("The seat wall runs past the platter edge")
    if SEAT_FLOOR_DEPTH > FOOT_DEPTH[0] - 1.0 or SEAT_TOP_DEPTH < FOOT_DEPTH[2] + 1.0:
        raise ValueError("The front and rear slopes do not cover FOOT_DEPTH")
    if SEAT_TOP_WIDTH < FOOT_WIDTH[2] + 1.0:
        raise ValueError("The seat is narrower than the widest foot")
    if CABLE_OPENING_WIDTH < PLUG_DIAMETER + 6.0:
        raise ValueError("The cable opening is too narrow")
    if JACK_X - CABLE_OPENING_WIDTH / 2 < 2.0:
        raise ValueError("The cable opening leaves no rear wall on the left")
    if SEAT_OUTER_DEPTH / 2 + 2.0 > MARK_Y0 or MARK_Y0 + MARK_SIZE > PLATTER_RADIUS - 3.0:
        raise ValueError("The front arrow does not fit between the seat and the deck edge")


def box(x0, x1, y0, y1, z0, z1):
    return (cq.Workplane("XY", origin=(x0, y0, z0))
            .rect(x1 - x0, y1 - y0, centered=False).extrude(z1 - z0))


def revolve_profile(points):
    """Solid of revolution about Z from (r, z) points in the XZ plane."""
    return cq.Workplane("XZ").polyline(points).close().revolve(360, (0, 0, 0), (0, 1, 0))


def wedge(center_deg, half_angle_rad, radius, z0, z1):
    """Sector in XY with radial faces, centred on center_deg."""
    c = math.radians(center_deg)
    a0, a1 = c - half_angle_rad, c + half_angle_rad
    points = [(0.0, 0.0),
              (radius * math.cos(a0), radius * math.sin(a0)),
              (radius * math.cos(c), radius * math.sin(c)),
              (radius * math.cos(a1), radius * math.sin(a1))]
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(points).close().extrude(z1 - z0)


def finish(workplane):
    shape = workplane.val().clean()
    if not shape.isValid() or len(shape.Solids()) != 1:
        raise ValueError("The part is not a valid single solid")
    return shape


def make_base():
    c = BASE_CHAMFER
    s = SPIGOT_CHAMFER
    profile = [
        (SPIGOT_R_IN, 0.0),
        (BASE_RADIUS, 0.0),
        (BASE_RADIUS, RIM_TOP - c),
        (BASE_RADIUS - c, RIM_TOP),
        (RIM_R_IN, RIM_TOP),
        (RIM_R_IN, BASE_TOP),
        (THRUST_R_OUT, BASE_TOP),
        (THRUST_R_OUT, PLATTER_Z0),
        (THRUST_R_IN, PLATTER_Z0),
        (THRUST_R_IN, BASE_TOP),
        (SPIGOT_R_OUT, BASE_TOP),
        (SPIGOT_R_OUT, SPIGOT_TOP - s),
        (SPIGOT_R_OUT - s, SPIGOT_TOP),
        (SPIGOT_R_IN + s, SPIGOT_TOP),
        (SPIGOT_R_IN, SPIGOT_TOP - s),
    ]
    base = revolve_profile(profile)

    # Open cable groove under the base toward -Y, with a 45-degree gable roof.
    w = BASE_GROOVE_WIDTH / 2
    groove = (cq.Workplane("XZ", origin=(0, 1.0, 0))
              .polyline([(-w, -0.1), (w, -0.1), (w, BASE_GROOVE_WALL),
                         (0.0, BASE_GROOVE_PEAK), (-w, BASE_GROOVE_WALL)])
              .close().extrude(BASE_RADIUS + 2.0))
    base = base.cut(groove)

    # Stop block on the +Y side, inside the platter's stop channel.
    h = BLOCK_HALF
    block = (cq.Workplane("YZ", origin=(-BLOCK_WIDTH / 2, 0, 0))
             .polyline([(STOP_RADIUS - h, BASE_TOP - 0.5), (STOP_RADIUS + h, BASE_TOP - 0.5),
                        (STOP_RADIUS + h, BLOCK_SHOULDER), (STOP_RADIUS, BLOCK_PEAK),
                        (STOP_RADIUS - h, BLOCK_SHOULDER)])
             .close().extrude(BLOCK_WIDTH))
    return finish(base.union(block))


def stadium(width, depth, z0, height):
    """Stadium prism, end to end width along X, depth along Y."""
    return cq.Workplane("XY", origin=(0, 0, z0)).slot2D(width, depth).extrude(height)


def seat_cut():
    """45-degree stadium funnel from the seat floor to above the wall top."""
    rise = SEAT_HEIGHT + 1.0
    return (cq.Workplane("XY", origin=(0, 0, DECK_Z))
            .slot2D(SEAT_FLOOR_WIDTH, SEAT_FLOOR_DEPTH)
            .workplane(offset=rise)
            .slot2D(SEAT_FLOOR_WIDTH + 2 * rise, SEAT_FLOOR_DEPTH + 2 * rise)
            .loft(ruled=True))


def make_platter():
    """Platter in assembly position (underside at PLATTER_Z0)."""
    platter = (cq.Workplane("XY", origin=(0, 0, PLATTER_Z0)).circle(PLATTER_RADIUS)
               .extrude(PLATTER_THICKNESS).faces(">Z").edges().chamfer(DECK_CHAMFER))

    # Seat wall: starts inside the slab, flat top, sloped inner face.
    wall = (stadium(SEAT_OUTER_WIDTH, SEAT_OUTER_DEPTH, DECK_Z - 0.5, SEAT_HEIGHT + 0.5)
            .faces(">Z").edges().chamfer(SEAT_CHAMFER))
    platter = platter.union(wall).cut(seat_cut())

    # Opening in the rear of the seat wall behind the power jack.
    n = CABLE_OPENING_WIDTH / 2
    platter = platter.cut(box(JACK_X - n, JACK_X + n, -SEAT_OUTER_DEPTH / 2 - 1.0,
                              -SEAT_FLOOR_DEPTH / 2 + 1.0, DECK_Z, DECK_Z + SEAT_HEIGHT + 1.0))

    # Bore for the spigot and the cable.
    platter = platter.cut(cq.Workplane("XY", origin=(0, 0, PLATTER_Z0 - 1))
                          .circle(BORE_RADIUS).extrude(PLATTER_THICKNESS + 2))

    # Open cable groove in the deck from the centre out through the opening.
    g = CABLE_GROOVE_WIDTH / 2
    groove = box(0.0, PLATTER_RADIUS + 2, -g, g, GROOVE_FLOOR, DECK_Z + SEAT_HEIGHT + 1.0)
    platter = platter.cut(groove.rotate((0, 0, 0), (0, 0, 1), GROOVE_ANGLE))

    # Arrow engraved in the deck, pointing the way the display faces.
    half = MARK_SIZE / 2
    arrow = (cq.Workplane("XY", origin=(0, 0, DECK_Z - MARK_DEPTH))
             .polyline([(-half, MARK_Y0), (half, MARK_Y0), (0.0, MARK_Y0 + MARK_SIZE)]).close()
             .extrude(MARK_DEPTH + 1.0))
    platter = platter.cut(arrow)

    # Stop channel under the platter, interrupted by the dam on the -Y side.
    channel = revolve_profile([
        (CHANNEL_R_IN, PLATTER_Z0 - 0.1), (CHANNEL_R_OUT, PLATTER_Z0 - 0.1),
        (CHANNEL_R_OUT, PLATTER_Z0 + CHANNEL_WALL), (STOP_RADIUS, CHANNEL_PEAK),
        (CHANNEL_R_IN, PLATTER_Z0 + CHANNEL_WALL),
    ])
    dam_half = math.asin(DAM_WIDTH / 2 / STOP_RADIUS)
    channel = channel.cut(wedge(-90.0, dam_half, PLATTER_RADIUS + 5,
                                PLATTER_Z0 - 1, CHANNEL_PEAK + 1))
    platter = platter.cut(channel)
    return finish(platter)


def rest_height(width, depth, angle_deg=0.0, shift_x=0.0):
    """Height of a stadium foot above the seat floor where the slopes hold it.

    A stadium is a segment grown by a disc. The foot (half length a, radius r)
    fits the seat at height z (half length A, radius R0 + z) when both ends of
    its segment lie within R0 + z - r of the seat's segment.
    """
    a, r = (width - depth) / 2, depth / 2
    big_a, r0 = (SEAT_FLOOR_WIDTH - SEAT_FLOOR_DEPTH) / 2, SEAT_FLOOR_DEPTH / 2
    t = math.radians(angle_deg)
    reach = 0.0
    for sign in (1, -1):
        x = shift_x + sign * a * math.cos(t)
        y = sign * a * math.sin(t)
        reach = max(reach, math.hypot(max(0.0, abs(x) - big_a), y))
    return max(0.0, reach + r - r0)


def foot(width, depth, z, angle_deg=0.0):
    shape = stadium(width, depth, DECK_Z + z, 30.0).val()
    if angle_deg:
        shape = shape.rotate((0, 0, 0), (0, 0, 1), angle_deg)
    return shape


def overlap(a, b):
    return a.intersect(b).Volume()


def turned(platter, angle_deg):
    return platter.rotate((0, 0, 0), (0, 0, 1), angle_deg)


def stop_angle(base, platter, direction):
    """Largest turn (degrees) in one direction before the block meets the dam."""
    lo, hi = 170.0, 180.0
    if overlap(base, turned(platter, direction * lo)) > 1e-6:
        raise ValueError(f"The stop engages before {lo} deg")
    if overlap(base, turned(platter, direction * hi)) <= 1e-6:
        raise ValueError(f"The stop does not engage by {hi} deg")
    while hi - lo > 0.01:
        mid = (lo + hi) / 2
        if overlap(base, turned(platter, direction * mid)) > 1e-6:
            hi = mid
        else:
            lo = mid
    return lo


def check_assembly(base, platter):
    results = {}

    # Seated position: the parts touch only on the thrust land.
    seated = overlap(base, platter)
    if seated > 1e-6:
        raise ValueError(f"Base and platter overlap by {seated:.4f} mm^3 when seated")
    thrust_zone = revolve_profile([(THRUST_R_IN - 0.01, BASE_TOP), (THRUST_R_OUT + 0.01, BASE_TOP),
                                   (THRUST_R_OUT + 0.01, DECK_Z), (THRUST_R_IN - 0.01, DECK_Z)])\
        .val()
    lowered = base.intersect(platter.translate((0, 0, -(RIM_GAP - 0.05))))
    if lowered.Volume() <= 1e-3 or lowered.cut(thrust_zone).Volume() > 1e-6:
        raise ValueError("The platter does not rest on the thrust land alone")
    rim_zone = revolve_profile([(RIM_R_IN - 0.01, BASE_TOP), (BASE_RADIUS + 0.01, BASE_TOP),
                                (BASE_RADIUS + 0.01, DECK_Z), (RIM_R_IN - 0.01, DECK_Z)]).val()
    dropped = base.intersect(platter.translate((0, 0, -(RIM_GAP + 0.05))))
    if dropped.cut(thrust_zone).cut(rim_zone).Volume() > 1e-6 or \
            dropped.intersect(rim_zone).Volume() <= 1e-4:
        raise ValueError("The anti-tilt rim gap is not RIM_GAP")
    results["rim_gap_mm"] = RIM_GAP

    # Radial play of the spigot in the bore: shifted by the clearance it just touches.
    for dx in (SPIGOT_CLEARANCE - 0.05,):
        if overlap(base, platter.translate((dx, 0, 0))) > 1e-6:
            raise ValueError("The spigot clearance is smaller than SPIGOT_CLEARANCE")
    if overlap(base, platter.translate((SPIGOT_CLEARANCE + 0.05, 0, 0))) <= 1e-6:
        raise ValueError("The spigot does not locate the platter")

    # Free turn, then the stop.
    for deg in range(-170, 171, 10):
        if overlap(base, turned(platter, deg)) > 1e-6:
            raise ValueError(f"Base and platter collide at {deg} deg")
    limits = [stop_angle(base, platter, d) for d in (1, -1)]
    if min(limits) < MIN_TRAVEL_DEG:
        raise ValueError(f"Travel {min(limits):.2f} deg is below {MIN_TRAVEL_DEG} deg")
    results["travel_deg"] = [round(limits[0], 2), round(-limits[1], 2)]
    print(f"assembly: seated on the thrust land, rim gap {RIM_GAP} mm, "
          f"spigot play {SPIGOT_CLEARANCE} mm, travel +{limits[0]:.2f} / -{limits[1]:.2f} deg")

    # Feet across the estimated range in the seat.
    rear = box(-200, 200, -200, 0, 0, 200).val()
    front = box(-200, 200, 0, 200, 0, 200).val()
    lowest = None
    for width, depth in foot_cases():
        z = rest_height(width, depth)
        if z <= 0.0 or z > SEAT_HEIGHT - 0.5:
            raise ValueError(f"Foot {width} x {depth} rests at {z:.2f} mm, off the slopes")
        if overlap(platter, foot(width, depth, z + 0.05)) > 1e-6:
            raise ValueError(f"Foot {width} x {depth} does not clear the seat at {z:.2f} mm")
        held = platter.intersect(foot(width, depth, z - 0.2))
        if held.intersect(front).Volume() <= 1e-4 or held.intersect(rear).Volume() <= 1e-4:
            raise ValueError(f"Foot {width} x {depth} is not held at the front and the rear")
        lock = next((tenth / 10 for tenth in range(1, 200)
                     if rest_height(width, depth, tenth / 10) - z >= LIFT_LOCK), None)
        if lock is None or overlap(platter, foot(width, depth, z + 0.05, lock)) <= 1e-6:
            raise ValueError(f"Foot {width} x {depth} turns in the seat")
        big_a = (SEAT_FLOOR_WIDTH - SEAT_FLOOR_DEPTH) / 2
        play = max(0.0, big_a - (width - depth) / 2)
        lowest = z if lowest is None else min(lowest, z)
        print(f"foot {width:.0f} x {depth:.0f}: rests {z:.1f} mm up the slopes, "
              f"side play {play:.1f} mm, lifts {LIFT_LOCK} mm by {lock:.1f} deg of turn")
        results[f"foot {width:.0f} x {depth:.0f}"] = {
            "rest_mm": round(z, 2), "side_play_mm": round(play, 2), "lock_deg": lock}
        # Corridor of the plug straight back from the jack, from the foot's underside up.
        p = PLUG_DIAMETER / 2
        plug = box(JACK_X - p, JACK_X + p, -depth / 2 - PLUG_LENGTH, -depth / 2,
                   DECK_Z + z, DECK_Z + z + 30.0).val()
        if overlap(platter, plug) > 1e-6:
            raise ValueError(f"The plug runs into the seat wall with foot {width} x {depth}")
    if lowest + SCREEN_LIFT < SEAT_HEIGHT + 1.0:
        raise ValueError("The display's lower edge may touch the seat wall")
    print(f"plug corridor {PLUG_DIAMETER:.0f} x {PLUG_LENGTH:.0f} mm at x = {JACK_X:.0f} mm clear of the seat wall "
          f"for every foot, deck groove at {GROOVE_ANGLE:.1f} deg")
    print(f"seat wall {SEAT_HEIGHT:.1f} mm, display lower edge at least "
          f"{lowest + SCREEN_LIFT:.1f} mm above the seat floor")
    return results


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
    """No downward-facing overhangs or bridges above the bed; fits the A2L."""
    for level, area in overhangs(shape).items():
        if area > 0.5:
            raise ValueError(f"{name}: {area:.1f} mm^2 at z = {level} needs support")
    lo, hi = extent(shape)
    if abs(lo[2]) > 1e-6:
        raise ValueError(f"{name}: not on the bed")
    if any(hi[i] - lo[i] > BED[i] for i in range(3)):
        raise ValueError(f"{name}: does not fit the build volume")


def extent(shape):
    """Exact (min, max) corners from the tessellated vertices."""
    vertices, _ = shape.tessellate(0.05, 0.2)
    points = [v.toTuple() for v in vertices]
    return ([min(p[i] for p in points) for i in range(3)],
            [max(p[i] for p in points) for i in range(3)])


def report(name, shape):
    lo, hi = extent(shape)
    size = [hi[i] - lo[i] for i in range(3)]
    print(f"{name}: {size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} mm, "
          f"{shape.Volume() / 1000:.1f} cm^3, {shape.Volume() / 1000 * 1.24:.0f} g solid PLA")


def print_platter(platter):
    return platter.translate((0, 0, -PLATTER_Z0))


if __name__ == "__main__":
    check_parameters()
    base = make_base()
    platter = make_platter()
    check_assembly(base, platter)
    printed = {"base.stl": base, "platter.stl": print_platter(platter)}
    for name, shape in printed.items():
        check_printable(name, shape)
        report(name, shape)
        cq.exporters.export(shape, str(DIRECTORY / name), tolerance=0.05, angularTolerance=0.2)
