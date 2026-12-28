"""Two-axis equatorial phone mount for M5Stack CoreS3, RollerCAN Lite and Roller485, mm.

Frames
  polar    z is the polar axis toward the pole, x the declination axis at hour
           angle 0, y points down and north. The rear camera looks to -y at
           declination 0 and to +z at declination 90.
  drive    one worm drive: the output shaft on z with its shoulder at z = 0, the
           worm along x at y = -CENTRE, the motor on the -x side. The polar drive
           coincides with the polar frame; the declination drive sits on the arm.
  cradle   x across the phone, y from the rear camera (-) to the screen side (+),
           z along the phone. The phone plane is y = 0.
  world    z up, y north, x east.

Both axes use the same drive. The shaft carries the load in a printed journal
and the motor only turns the worm. Interface values come from the official
drawings and STL files listed in the README; no upstream geometry is copied.
"""

from functools import cache
import json
import math
from pathlib import Path

import cadquery as cq


DIRECTORY = Path(__file__).resolve().parent

# Motors. Both have the same 40 x 40 body with corner faces 12 mm above the
# bottom and a 41 mm rotor; the output face is 30 or 40 mm above the bottom.
# seat: height of the countersunk head's top over the output face, through:
# depth of the output cap that the screw crosses before the motor thread.
MOTOR_BODY = 40.0
MOTOR_CORNER = 12.0
MOTOR_ROTOR = 41.0
MOTOR_SCREW_CIRCLE = 20.0
MOTOR_THREAD_DEPTH = 2.5
MOTORS = {
    "rollercan-lite": {"face": 30.0, "seat": 2.8, "screw": 5.0, "through": 0.0, "mass": 72.2},
    "roller485": {"face": 40.0, "seat": 2.0, "screw": 14.0, "through": 10.0, "mass": 82.9},
}
MOTOR_FIT = 0.25

# Worm drive.
MODULE = 1.25
TEETH = 60
WORM_PITCH_DIAMETER = 15.0
PRESSURE_ANGLE = 30.0          # wide flanks print without support
ADDENDUM = MODULE
DEDENDUM = 1.2 * MODULE
TOOTH_THINNING = 0.10          # per part, on the pitch line
MESH_GAP = 0.10                # added centre distance
WORM_HALF = 15.0
WHEEL_WIDTH = 12.0
WHEEL_RADIUS = MODULE * TEETH / 2
CENTRE = WHEEL_RADIUS + WORM_PITCH_DIAMETER / 2 + MESH_GAP
AXIAL_PITCH = math.pi * MODULE
LEAD_ANGLE = math.degrees(math.atan(MODULE / WORM_PITCH_DIAMETER))

SHAFT = 30.0
SHAFT_FIT = 0.35               # on the diameter
BEARING = 44.0
AXIAL_PLAY = 0.2
WHEEL_Z = -(BEARING + AXIAL_PLAY + WHEEL_WIDTH / 2)
TENON = 6.0
TENON_FLAT = 12.0
JOINT_CIRCLE = 9.0             # radius of the four joint screws
FLANGE_X = -31.0               # inner end of the worm flange
FLANGE = 5.0
WORM_TAIL = (17.5, 27.0)
TAIL_DIAMETER = 8.0
BLOCK = 30.0                   # half size of the motor block
BLOCK_WALL = 4.0
MOTOR_OPENING = 43.0
CLAMP_SCREW = 25.0
CLAMP_THICKNESS = 4.0
CLAMP_PRELOAD = 0.3
HALF = 23.0                    # half width of the drive body
WEB_BOTTOM = -(BEARING - 2.0)

NUT_FLATS = 5.7
NUT_SLOT = 2.8
CSK_HEAD = 6.4
SCREW_CLEARANCE = 3.4
HEAD = (6.2, 3.2)

# Printed bolts and the clamp screw share one thread form.
THREAD_RADIUS = 4.0
THREAD_OFFSET = 0.6
THREAD_PITCH = 3.0
THREAD_FIT = 0.3
BOLT_LENGTH = 26.0
BOLT_HEAD = (13.0, 5.0)
BOLT_CUT = 3.6
BOLT_HOLE = 10.0

# Arm and declination axis.
DEC_X = 58.0                   # shoulder of the declination shaft
DEC_Z = 85.0                   # height of the declination axis over the polar shaft
ARM_THICKNESS = 13.4
ARM_BOLTS = ((-13.5, -11.0), (13.5, -11.0), (-13.5, -31.0), (13.5, -31.0))
ARM_RECESS = 5.4

# Cradle.
PHONE_X = -45.0                # phone centre along the declination axis
CRADLE_AXIS = 35.0             # declination axis behind the phone plane
JOINT_Z = DEC_X - PHONE_X
JOINT_HEAD = TENON + 3.0 + HEAD[1]
SPINE = (27.0, 43.0)
SPINE_HALF = 15.0
FRAME_HALF = 18.0
FRAME_X = 54.0
SCREW_Y = 19.0
JAW_HALF = 11.0
TAB = 3.0
JAW_INNER = 15.0
JAW_WALL = 4.0
GROOVE = 8.0
SLIDE_FIT = 0.3
APEX_ASSEMBLY = 24.5
APEX_RANGE = (32.0, 50.0)
NOTCH = (9.2, 21.0)
SCREW_END = 52.0
SCREW_CUT = 4.0
HEX = 9.6
KNOB_DIAMETER = 21.0
KNOB_WIDTH = 9.0
LEDGE_FOOT = 22.0
LEDGE_WALL = 5.0
LEDGE_SLOT = (44.0, 80.0)

PHONE_LENGTHS = (120.0, 170.0)
PHONE_WIDTHS = (58.0, 86.0)
PHONE_THICKNESS = (6.5, 14.0)

# Base. CoreS3 15.5 + PwrCAN 13.2 + Base DIN 16 deep, turned 90 degrees.
HINGE = (2.0, -22.0)           # (y, z) of the latitude hinge in the polar frame
LOCK_RADIUS = 27.0
CHEEK_X = 41.5
CHEEK_Z = -36.0
TOWER = (42.0, 52.0)
HINGE_Z = 150.0
LATITUDES = (24.0, 46.0)
PLATE_X = 70.0
PLATE_Y = (-92.0, 92.0)
FLOOR = 5.0

# Cables and scales. The Roller485 wires run through the bore of the polar shaft.
WIRES = 4.5                    # largest diameter of the four-wire bundle
ARM_BORE = 10.0
WIRE_GROOVE = (5.8, 6.0, 1.2)  # width, depth, thickness of the bars that keep the wires in
DIAL_RADIUS = 31.5
DIAL_RIM = 2.5
POINTER_ANGLE = 120.0          # from +x; the arm hides the scale from 5 to 11 h east
MARK = (0.9, 0.6)              # width and depth of a scale groove
LOOP = (8.0, 12.0, 7.0, 6.0)   # reach, width, opening, straight height

# Fine adjustment. The latitude screw pushes a lever on the polar head; the
# azimuth screws push a tab of the base between two posts of the plate below.
ADJUSTER_LENGTH = 37.0
ADJUSTER_KNOB = (22.0, 10.0)
LEVER = 45.0                   # hinge to the latitude screw
LEVER_X = (19.0, 41.5)
LATITUDE_SCREW_X = 30.0
LATITUDE_MIDDLE = 35.0         # latitude at which the screw is square to the lever
LATITUDE_BLOCK_Y = (4.0, 15.0)
AZIMUTH_RANGE = 4.0            # degrees each way
AZIMUTH_PIVOT = (10.0, 24.0)   # y, diameter
AZIMUTH_SCREW = (-106.0, 13.0) # y, height over the plate
AZIMUTH_TAB = 8.0              # half width
AZIMUTH_POST = (17.5, 29.5)
AZIMUTH_PLATE = 6.0
STACK_WIDTH = 54.0
STACK_DEPTH = 15.5 + 13.2 + 16.0
STACK_FIT = 0.25
LEAN = 15.0
STACK_X = -25.0
STACK_REAR = (-40.0, 42.0)     # raised, so that the 10 cm XT30 cable reaches the polar motor
WALL = 3.0
LIP = 2.2
LIP_THICKNESS = 2.5


# Primitives --------------------------------------------------------------------

def box(x, y, z):
    return (cq.Workplane("XY").box(x[1] - x[0], y[1] - y[0], z[1] - z[0], centered=False)
            .translate((x[0], y[0], z[0])))


def cylinder(axis, center, diameter, length):
    """Cylinder starting at center and running along +axis."""
    normal = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}[axis]
    side = {"x": (0, 1, 0), "y": (0, 0, 1), "z": (1, 0, 0)}[axis]
    return (cq.Workplane(cq.Plane(origin=center, xDir=side, normal=normal))
            .circle(diameter / 2).extrude(length))


def union(shapes):
    result = shapes[0]
    for shape in shapes[1:]:
        result = result.union(shape)
    return result


def shape_of(workplane):
    return workplane.val() if len(workplane.vals()) == 1 else workplane.combine().val()


def place(workplane, origin, x_dir, z_dir):
    """Move a part so that its x and z axes point along the given directions."""
    plane = cq.Plane(origin=origin, xDir=x_dir, normal=z_dir)
    return cq.Workplane().add(shape_of(workplane).moved(plane.location))


def countersunk(center, x_dir, normal, length):
    """M3 countersunk hole with the head top at center, running against normal."""
    depth = (CSK_HEAD - SCREW_CLEARANCE) / 2
    plane = cq.Plane(origin=center, xDir=x_dir, normal=normal)
    cone = (cq.Workplane(plane).circle(CSK_HEAD / 2).workplane(offset=-depth)
            .circle(SCREW_CLEARANCE / 2).loft(combine=True))
    return cone.union(cq.Workplane(plane).circle(SCREW_CLEARANCE / 2).extrude(-length))


def rope(radius, length, hand=1):
    """Rounded single-start thread: an offset circle twisted around the axis z."""
    turns = 360.0 * length / THREAD_PITCH * hand
    # moveTo keeps the twist centred on the axis; center() would move the axis too.
    return cq.Workplane("XY").moveTo(THREAD_OFFSET, 0).circle(radius).twistExtrude(length, turns)


def cable_loop():
    """Eye on a wall at y = 0 that reaches toward +y; z is up in the print."""
    reach, width, opening, height = LOOP
    body = (cq.Workplane("YZ", origin=(-width / 2, 0, 0))
            .polyline([(-1, -1), (0, 0), (reach, reach), (reach, reach + height), (-1, reach + height)])
            .close().extrude(width))
    return body.cut(box((-opening / 2, opening / 2), (0, reach - 2), (-1, 99)))


def radial_mark(radius, length, angle, top):
    """Groove in a face at z = top, running outward from radius at the angle (degrees from +x)."""
    width, depth = MARK
    return (box((radius, radius + length), (-width / 2, width / 2), (top - depth, top + 1))
            .rotate((0, 0, 0), (0, 0, 1), angle))


# Gearing -------------------------------------------------------------------------

def involute(angle):
    return math.tan(angle) - angle


def tooth_half_angle(radius):
    """Half of the angle that a wheel tooth covers at the given radius."""
    pressure = math.radians(PRESSURE_ANGLE)
    base = WHEEL_RADIUS * math.cos(pressure)
    thickness = AXIAL_PITCH / 2 - TOOTH_THINNING
    return (thickness / (2 * WHEEL_RADIUS) + involute(pressure)
            - involute(math.acos(min(1.0, base / radius))))


def worm_radius(axial):
    """Radius of the worm surface at an axial distance from the ridge centre."""
    axial = abs((axial + AXIAL_PITCH / 2) % AXIAL_PITCH - AXIAL_PITCH / 2)
    flank = (AXIAL_PITCH / 4 - TOOTH_THINNING / 2 - axial) / math.tan(math.radians(PRESSURE_ANGLE))
    return WORM_PITCH_DIAMETER / 2 + max(-DEDENDUM, min(ADDENDUM, flank))


# Rotation of the wheel's teeth along its axis, degrees per mm; right hand like the worm.
WHEEL_TWIST = math.degrees(math.tan(math.radians(LEAD_ANGLE)) / WHEEL_RADIUS)


def wheel():
    """Helical worm wheel around z; in its middle plane z = 0 a gap faces -y."""
    radii = [WHEEL_RADIUS - DEDENDUM + k * (ADDENDUM + DEDENDUM) / 3 for k in range(4)]
    outline = []
    for index in range(TEETH):
        middle = -math.pi / 2 + (index + 0.5) * 2 * math.pi / TEETH
        flank = [(r, middle - tooth_half_angle(r)) for r in radii]
        flank += [(r, middle + tooth_half_angle(r)) for r in reversed(radii)]
        outline += [(r * math.cos(a), r * math.sin(a)) for r, a in flank]
    twist = WHEEL_TWIST * WHEEL_WIDTH
    return (cq.Workplane("XY").polyline(outline).close().twistExtrude(WHEEL_WIDTH, twist)
            .translate((0, 0, -WHEEL_WIDTH / 2)).rotate((0, 0, 0), (0, 0, 1), -twist / 2))


def worm_thread(half):
    """Right-hand worm on z; at z = 0 a ridge faces +x."""
    slope = math.tan(math.radians(PRESSURE_ANGLE))
    middle = AXIAL_PITCH / 4 - TOOTH_THINNING / 2
    tip, foot = middle - ADDENDUM * slope, middle + DEDENDUM * slope
    flank = [tip + (foot - tip) * k / 8 for k in range(9)]
    axial = [0.0, *flank, *(AXIAL_PITCH - a for a in reversed(flank))]
    outline = []
    for distance in axial:
        angle = 2 * math.pi * distance / AXIAL_PITCH
        radius = worm_radius(distance)
        outline.append((radius * math.cos(angle), radius * math.sin(angle)))
    turns = 360.0 * 2 * half / AXIAL_PITCH
    return (cq.Workplane("XY").polyline(outline).close().twistExtrude(2 * half, turns)
            .translate((0, 0, -half)).rotate((0, 0, 0), (0, 0, 1), -turns / 2))


@cache
def worm(motor):
    """Worm with the flange for one motor, on its own axis x (motor at -x).

    At x = 0 a ridge faces +y, toward the wheel.
    """
    seat = MOTORS[motor]["seat"]
    face = FLANGE_X - FLANGE
    thread = worm_thread(WORM_HALF).rotate((0, 0, 0), (0, 1, 0), 90).rotate((0, 0, 0), (1, 0, 0), 90)
    core = WORM_PITCH_DIAMETER - 2 * DEDENDUM - 0.6   # inside the thread's root
    body = union([thread,
                  cylinder("x", (face, 0, 0), 38, FLANGE),
                  cylinder("x", (FLANGE_X - 1, 0, 0), core, WORM_TAIL[0] - FLANGE_X + 1),
                  cylinder("x", (WORM_TAIL[0] - 1, 0, 0), TAIL_DIAMETER,
                           WORM_TAIL[1] - WORM_TAIL[0] + 1)])
    offset = MOTOR_SCREW_CIRCLE / 2 / math.sqrt(2)
    for y in (-offset, offset):
        for z in (-offset, offset):
            body = body.cut(countersunk((face + seat, y, z), (0, 1, 0), (1, 0, 0), seat + 1))
            body = body.cut(cylinder("x", (face + seat, y, z), CSK_HEAD + 0.4, FLANGE))
    return body


# Drive ---------------------------------------------------------------------------

@cache
def spindle():
    """Output shaft with the worm wheel; the tenon goes into the driven part."""
    tenon = cylinder("z", (0, 0, -1), SHAFT, TENON + 1).intersect(
        box((-20, 20), (-TENON_FLAT, TENON_FLAT), (-2, TENON + 1)))
    body = union([cylinder("z", (0, 0, WHEEL_Z), SHAFT, -WHEEL_Z), tenon,
                  wheel().translate((0, 0, WHEEL_Z))])
    body = body.cut(cylinder("z", (0, 0, -99), 11, 200))
    for angle in range(0, 360, 60):
        body = body.cut(cylinder("z", (25.5, 0, -99), 15, 99 - BEARING).rotate(
            (0, 0, 0), (0, 0, 1), angle + 30))
    for angle in (45, 135, 225, 315):
        hole = cylinder("z", (JOINT_CIRCLE, 0, TENON - 14), SCREW_CLEARANCE, 20)
        nut = box((JOINT_CIRCLE - NUT_FLATS / math.sqrt(3), 20), (-NUT_FLATS / 2, NUT_FLATS / 2),
                  (0, NUT_SLOT))
        body = body.cut(hole.union(nut).rotate((0, 0, 0), (0, 0, 1), angle))
    return body


def socket(grip):
    """Cutter for the driven part, from the shoulder z = 0 up: tenon, screws, heads."""
    fit = 0.15
    cutter = cylinder("z", (0, 0, -1), SHAFT + 2 * fit, TENON + 1).intersect(
        box((-20, 20), (-TENON_FLAT - fit, TENON_FLAT + fit), (-2, 20)))
    for angle in (45, 135, 225, 315):
        x = JOINT_CIRCLE * math.cos(math.radians(angle))
        y = JOINT_CIRCLE * math.sin(math.radians(angle))
        cutter = cutter.union(cylinder("z", (x, y, 0), SCREW_CLEARANCE, 30))
        cutter = cutter.union(cylinder("z", (x, y, TENON + grip), HEAD[0], 30))
    return cutter


def corner_plane(motor):
    """x of the motor's corner faces in the drive frame."""
    return FLANGE_X - FLANGE - (MOTORS[motor]["face"] - MOTOR_CORNER)


def drive_body(motor, floor):
    """Journal, motor block and worm tail bearing. floor: lowest y of the main body."""
    plane = corner_plane(motor)
    rear = plane - MOTOR_CORNER + CLAMP_PRELOAD
    front = plane + BLOCK_WALL
    low, high = -CENTRE - BLOCK, -CENTRE + BLOCK
    solid = union([
        box((-HALF, HALF), (floor, HALF), (WEB_BOTTOM, 0)),
        box((-HALF, HALF), (-HALF, HALF), (-BEARING, 0)),
        box((front - 1, -HALF), (low, high), (WEB_BOTTOM, 0)),
        box((rear, front), (low, high), (WHEEL_Z - BLOCK, 0)),
        box((WORM_TAIL[0] + 0.7, WORM_TAIL[1] + 1), (-CENTRE - 10, -CENTRE + 9), (WHEEL_Z - 9, 0)),
    ])
    pocket = MOTOR_BODY / 2 + MOTOR_FIT
    cutters = [
        cylinder("z", (0, 0, -99), SHAFT + SHAFT_FIT, 120),
        cylinder("z", (0, 0, -99), 2 * (WHEEL_RADIUS + ADDENDUM + 1.0), 99 - BEARING),
        cylinder("x", (plane - 1, -CENTRE, WHEEL_Z), MOTOR_OPENING, FLANGE_X + 2.5 - plane),
        cylinder("x", (FLANGE_X, -CENTRE, WHEEL_Z), WORM_PITCH_DIAMETER + 2 * ADDENDUM + 3,
                 WORM_TAIL[0] + 0.7 - FLANGE_X),
        cylinder("x", (0, -CENTRE, WHEEL_Z), TAIL_DIAMETER + 0.3, 50),
        box((plane - 30, plane), (-CENTRE - pocket, -CENTRE + pocket),
            (WHEEL_Z - pocket, WHEEL_Z + pocket)),
        # The rotor is wider than the body and has to pass through the pocket.
        cylinder("x", (plane - 30, -CENTRE, WHEEL_Z), MOTOR_ROTOR + 0.8, 30),
        # Plug side, away from the output; also removes the top that would need support.
        box((plane - 30, plane), (-CENTRE - 14, -CENTRE + 14), (-120, WHEEL_Z)),
        box((plane - 1, front + 1), (-CENTRE - 10, -CENTRE + 10), (-120, WHEEL_Z)),
        # Openings along z that only save material.
        box((-17, 17), (-CENTRE - 3, -HALF - 2.5), (-120, 9)),
        box((front + 4, -HALF - 4), (-CENTRE - BLOCK + 6, -CENTRE + BLOCK - 6), (-120, 9)),
        box((plane - 11, plane - 1), (-CENTRE - 15, -CENTRE + 15), (WHEEL_Z, 9)),
    ]
    for side in (-1, 1):
        y, z = -CENTRE + side * CLAMP_SCREW, WHEEL_Z + side * CLAMP_SCREW
        cutters.append(cylinder("x", (rear - 1, y, z), SCREW_CLEARANCE, 13))
        reach = sorted((y - side * NUT_FLATS / math.sqrt(3), y + side * 12))
        cutters.append(box((rear + 4.6, rear + 4.6 + NUT_SLOT), reach,
                           (z - NUT_FLATS / 2, z + NUT_FLATS / 2)))
    return solid, cutters


@cache
def motor_clamp():
    """Rear plate over the motor; its inner face is x = 0, the motor is at +x."""
    body = box((-CLAMP_THICKNESS, 0), (-BLOCK, BLOCK), (-BLOCK, BLOCK)).edges("|X").fillet(3)
    body = body.cut(cylinder("x", (-9, 0, 0), 34, 12))      # display and button
    body = body.cut(box((-9, 1), (-14, 14), (-40, -10)))
    for side in (-1, 1):
        body = body.cut(countersunk((-CLAMP_THICKNESS, side * CLAMP_SCREW, side * CLAMP_SCREW),
                                    (0, 1, 0), (-1, 0, 0), 9))
    return body


def thread_hole(center, normal, x_dir, length):
    """Cutter for a printed bolt that enters against normal at center."""
    hole = rope(THREAD_RADIUS + THREAD_FIT, length + 1)
    return place(hole.translate((0, 0, -length)), center, x_dir, normal)


@cache
def polar_head():
    """Fixed polar drive with the cheeks for the latitude hinge."""
    body, cutters = drive_body("rollercan-lite", -CENTRE - BLOCK + 5)
    for side in (-1, 1):
        x = sorted((side * (HALF - 1), side * CHEEK_X))
        body = body.union(box(x, (HINGE[0] - 11, HINGE[0] + LOCK_RADIUS + 9), (CHEEK_Z, 0)))
    # Lever for the latitude screw; its lower face passes through the hinge.
    body = body.union(box(LEVER_X, (HINGE[0], HINGE[0] + LEVER + 8), (HINGE[1], 0)))
    for cutter in cutters:
        body = body.cut(cutter)
    for side in (-1, 1):
        for y in (HINGE[0], HINGE[0] + LOCK_RADIUS):
            body = body.cut(thread_hole((side * CHEEK_X, y, HINGE[1]), (side, 0, 0), (0, 1, 0), 17))
    return body


DEC_FOOT = -DEC_Z + ARM_THICKNESS + AXIAL_PLAY


@cache
def dec_head():
    """Declination drive in its drive frame; stands on the arm with four printed bolts."""
    body, cutters = drive_body("roller485", DEC_FOOT)
    for cutter in cutters:
        body = body.cut(cutter)
    for x, z in ARM_BOLTS:
        body = body.cut(thread_hole((x, DEC_FOOT, z), (0, -1, 0), (1, 0, 0),
                                    BOLT_LENGTH - (ARM_THICKNESS - ARM_RECESS) + 1))
    # Eyes for the motor's wires on the side of the motor block that faces the polar drive.
    for x, z in ((-42.0, -6.0), (-67.8, -34.0), (-67.8, -62.0)):
        body = body.union(place(cable_loop(), (x, -CENTRE - BLOCK, z), (1, 0, 0), (0, 0, -1)))
    # Index of the declination scale: a groove from the shaft to the edge, away from the arm.
    return body.cut(box((-MARK[0] / 2, MARK[0] / 2), (21.2, HALF + 1), (-MARK[1], 1)))


def dec_place(shape):
    """Declination drive frame to polar frame."""
    return place(shape, (DEC_X, 0, DEC_Z), (0, -1, 0), (-1, 0, 0))


def dial():
    """Hour scale around the arm's foot: a groove per hour, long every 6 h, double at 0 h.

    The 0 h mark meets the pointer when the hour angle is 0.
    """
    low = AXIAL_PLAY
    slope = DIAL_RADIUS - 22.0
    body = cylinder("z", (0, 0, low), 2 * DIAL_RADIUS, DIAL_RIM)
    body = body.union(cq.Workplane("XY", origin=(0, 0, low + DIAL_RIM)).circle(DIAL_RADIUS)
                      .workplane(offset=slope).circle(22.0).loft(combine=True))
    for hour in range(24):
        length = 4.5 if hour % 6 == 0 else 2.5
        for shift in ((-1.6, 1.6) if hour == 0 else (0.0,)):
            # The rim is vertical and the cone lies behind it: one cut marks both.
            cut = box((DIAL_RADIUS - MARK[1], DIAL_RADIUS + 1), (-MARK[0] / 2, MARK[0] / 2),
                      (low - 1, low + DIAL_RIM + MARK[1]))
            cone = box((DIAL_RADIUS - length, DIAL_RADIUS + 1), (-MARK[0] / 2, MARK[0] / 2),
                       (-MARK[1] * 1.4, 9)).rotate((DIAL_RADIUS, 0, 0), (DIAL_RADIUS, 1, 0), 45)
            cone = cone.translate((0, 0, low + DIAL_RIM)).intersect(box((0, 99), (-9, 9), (low + DIAL_RIM - 1, 40)))
            body = body.cut(cut.union(cone).rotate((0, 0, 0), (0, 0, 1), POINTER_ANGLE + 15 * hour + shift))
    return body


@cache
def hour_pointer():
    """Block pressed between the hinge cheeks of the polar head; its line reads the hour scale."""
    x = (-HALF + 1.05, LEVER_X[0] - 0.05)
    body = box(x, (HALF + 0.2, HINGE[0] + LOCK_RADIUS + 9), (-14, -0.4))
    body = body.cut(box((x[0] + 5, x[1] - 5), (HALF - 1, 32), (-15, -3)))
    return body.cut(radial_mark(DIAL_RADIUS - 1, 60, POINTER_ANGLE, -0.4))


@cache
def arm():
    """Bar from the polar shaft to the declination drive, polar frame."""
    z = (AXIAL_PLAY, AXIAL_PLAY + ARM_THICKNESS)
    end, half = DEC_X + BEARING - 2, HALF - 0.3
    body = union([box((-20, end), (-21, 21), z), box((DEC_X, end), (-half, half), z),
                  cylinder("z", (0, 0, z[0]), 44, ARM_THICKNESS), dial()])
    body = body.cut(socket(4.0))
    # Bore and groove for the wires; two bars across the groove keep them in.
    width, depth, bar = WIRE_GROOVE
    groove = box((-width / 2, width / 2), (0, 40), (z[1] - depth, z[1] + 1))
    for y in ((11, 14), (17.5, 20.5)):
        groove = groove.cut(box((-9, 9), y, (z[1] - bar, z[1] + 2)))
    body = body.cut(cylinder("z", (0, 0, -1), ARM_BORE, 30)).cut(groove)
    for x, depth in ARM_BOLTS:
        body = body.cut(cylinder("z", (DEC_X - depth, -x, -1), BOLT_HOLE, 30))
        body = body.cut(cylinder("z", (DEC_X - depth, -x, -1), 15.8, 1 + AXIAL_PLAY + ARM_RECESS))
    return body


# Cradle ----------------------------------------------------------------------------

def cradle_place(shape):
    """Cradle frame to polar frame at declination 0."""
    return place(shape, (PHONE_X, -CRADLE_AXIS, DEC_Z), (0, 0, -1), (1, 0, 0))


@cache
def cradle():
    """Jaw rails, spine for the end stops and the joint to the declination shaft."""
    y0, y1 = SPINE
    end = JOINT_Z - AXIAL_PLAY
    body = box((-FRAME_X, FRAME_X), (y0, y0 + 5), (-FRAME_HALF, FRAME_HALF))
    wide, narrow = JAW_HALF + TAB + SLIDE_FIT, JAW_HALF + SLIDE_FIT
    rail = [(17, narrow), (y0 - 3.8 - TAB, narrow), (y0 - 3.8, wide), (y0, wide),
            (y0, FRAME_HALF), (17, FRAME_HALF)]
    for side in (-1, 1):
        body = body.union(cq.Workplane("YZ", origin=(-FRAME_X, 0, 0))
                          .polyline([(y, side * z) for y, z in rail]).close().extrude(2 * FRAME_X))
        # Feet that carry the rails while printing and stiffen the wings.
        body = body.union(box((-FRAME_X, FRAME_X), (y0, y1),
                              sorted((side * (FRAME_HALF - 4), side * FRAME_HALF))))
    body = body.cut(box((-9, 9), (0, y0), (-30, 30)))
    for side in (-1, 1):
        notch = sorted((side * NOTCH[0], side * NOTCH[1]))
        body = body.cut(box(notch, (0, y0), (-wide, wide)))
        wall = sorted((side * 5.0, side * 9.0))
        support = box(wall, (13, y0), (-9, 9))
        slot = 2 * (THREAD_RADIUS + THREAD_OFFSET) + 0.6
        support = support.cut(cylinder("x", (wall[0] - 1, SCREW_Y, 0), slot, 9))
        support = support.cut(box((wall[0] - 1, wall[1] + 1), (0, SCREW_Y), (-slot / 2, slot / 2)))
        body = body.union(support)
    for side in (-1, 1):
        body = body.cut(box(sorted((side * 24, side * 49)), (y0 - 1, y1 + 1), (-9, 9)))
    spine = box((-SPINE_HALF, SPINE_HALF), SPINE, (-90, end))
    head = cylinder("z", (0, CRADLE_AXIS, JOINT_Z - JOINT_HEAD), 42, JOINT_HEAD - AXIAL_PLAY)
    body = union([body, spine, head.intersect(box((-30, 30), (0, y1), (0, 200)))])
    body = body.cut(box((-6, 6), (0, SCREW_Y + KNOB_DIAMETER / 2 + 0.7), (-12, 12)))
    for side in (-1, 1):
        slots = sorted((side * LEDGE_SLOT[0], side * LEDGE_SLOT[1]))
        body = body.cut(box((-BOLT_HOLE / 2, BOLT_HOLE / 2), (0, 60), slots))
    body = body.cut(place(socket(3.0), (0, CRADLE_AXIS, JOINT_Z), (1, 0, 0), (0, 0, -1)))
    # Declination scale on the rim of the joint: every 10 degrees from -20 to 90, long every 30.
    for declination in range(-20, 91, 10):
        length = 8.0 if declination % 30 == 0 else 5.0
        for shift in ((-2.2, 2.2) if declination == 0 else (0.0,)):
            mark = box((21 - MARK[1], 23), (-MARK[0] / 2, MARK[0] / 2), (end - length, end + 1))
            body = body.cut(mark.rotate((0, 0, 0), (0, 0, 1), 180 + declination + shift)
                            .translate((0, CRADLE_AXIS, 0)))
    # Phone length at the inner edge of each end stop: every 5 mm from 120 to 170, long every 10.
    for length in range(int(PHONE_LENGTHS[0]), int(PHONE_LENGTHS[1]) + 1, 5):
        z = length / 2 - LEDGE_FOOT
        for side in (-1, 1):
            x = (7.0 if length % 10 == 0 else 10.5, SPINE_HALF + 1)
            body = body.cut(box(x, (y0 - 1, y0 + MARK[1]), sorted((side * z - MARK[0] / 2, side * z + MARK[0] / 2))))
    return body


@cache
def ledge():
    """End stop on the spine: foot, wall and front lip. The phone ends at z = 0."""
    wide = SPINE_HALF + 3.3
    foot = box((-wide, wide), (15, SPINE[0] + 6), (-LEDGE_FOOT, LEDGE_WALL))
    foot = foot.cut(box((-SPINE_HALF - 0.3, SPINE_HALF + 0.3), (SPINE[0], 60), (-99, 99)))
    wall = box((-14, 14), (-11, 20), (0, LEDGE_WALL))
    lip = (cq.Workplane("YZ", origin=(-14, 0, 0))
           .polyline([(-11, 1), (-11, -3), (-10, -3), (-7, 0), (-7, 1)]).close().extrude(28))
    return union([foot, wall, lip]).cut(
        thread_hole((0, SPINE[0], -LEDGE_FOOT / 2), (0, 1, 0), (1, 0, 0), 13))


def threaded_half(side, radius, start, end):
    """Thread along x between |x| = start and end; right hand on +x, left hand on -x."""
    shape = rope(radius, end - start, side).rotate((0, 0, 0), (0, 0, 1),
                                                   360.0 * start / THREAD_PITCH * side)
    return shape.translate((0, 0, start)).rotate((0, 0, 0), (0, 1, 0), 90 * side)


@cache
def screw():
    """Double screw along x, centred on its own axis."""
    middle = cq.Workplane("YZ", origin=(-5, 0, 0)).polygon(6, HEX / math.cos(math.pi / 6)).extrude(10)
    body = middle.rotate((0, 0, 0), (1, 0, 0), 30)
    for side in (-1, 1):
        body = body.union(threaded_half(side, THREAD_RADIUS, 4.5, SCREW_END))
    return body.intersect(box((-60, 60), (-20, 20), (-SCREW_CUT, 20)))


@cache
def knob():
    body = cylinder("x", (-KNOB_WIDTH / 2, 0, 0), KNOB_DIAMETER, KNOB_WIDTH)
    for index in range(12):
        angle = math.radians(30 * index)
        body = body.cut(cylinder("x", (-9, KNOB_DIAMETER / 2 * math.cos(angle),
                                       KNOB_DIAMETER / 2 * math.sin(angle)), 2.6, 18))
    bore = (cq.Workplane("YZ", origin=(-9, 0, 0))
            .polygon(6, (HEX + 0.3) / math.cos(math.pi / 6)).extrude(18)
            .rotate((0, 0, 0), (1, 0, 0), 30))
    return body.cut(bore)


def jaw(side, apex=0.0):
    """Jaw on the +x (side = 1) or -x side with its groove apex at |x| = apex."""
    return jaw_at_origin(side).translate((side * apex, 0, 0))


@cache
def jaw_at_origin(side):
    back = SPINE[0] - SLIDE_FIT
    profile = [(JAW_WALL, -11), (-GROOVE, -11), (-GROOVE, -GROOVE), (0, 0), (-GROOVE, GROOVE),
               (-GROOVE, 10), (-JAW_INNER, 10), (-JAW_INNER, back), (JAW_WALL, back)]
    body = (cq.Workplane("XY", origin=(0, 0, -JAW_HALF)).polyline(profile).close()
            .extrude(2 * JAW_HALF))
    tab_end = -JAW_INNER + 8.0
    for direction in (-1, 1):
        slope = [(back, JAW_HALF - 1), (back, JAW_HALF + TAB), (back - 3.5, JAW_HALF + TAB),
                 (back - 3.5 - TAB, JAW_HALF), (back - 3.5 - TAB, JAW_HALF - 1)]
        tab = (cq.Workplane("YZ", origin=(-JAW_INNER, 0, 0))
               .polyline([(y, direction * z) for y, z in slope]).close().extrude(8 + TAB))
        # 45 degree underside: the outer face of the jaw is on the bed.
        trim = (cq.Workplane("XZ", origin=(0, 40, 0))
                .polyline([(tab_end + TAB, direction * JAW_HALF), (tab_end, direction * (JAW_HALF + TAB)),
                           (tab_end, direction * 20), (tab_end + 9, direction * 20),
                           (tab_end + 9, direction * JAW_HALF)]).close().extrude(80))
        body = body.union(tab.cut(trim))
    if side < 0:
        body = body.mirror("YZ")
    start = APEX_ASSEMBLY - JAW_INNER - 1
    thread = (threaded_half(side, THREAD_RADIUS + THREAD_FIT, start, start + 21)
              .translate((-side * APEX_ASSEMBLY, SCREW_Y, 0)))
    return body.cut(thread)


@cache
def bolt():
    """Printed bolt on z, the head seat at z = 0 and the thread below; coin slot in the head."""
    thread = rope(THREAD_RADIUS, BOLT_LENGTH + 1).translate((0, 0, -BOLT_LENGTH))
    head = (cq.Workplane("XY").polygon(6, BOLT_HEAD[0] / math.cos(math.pi / 6)).extrude(BOLT_HEAD[1]))
    head = head.cut(box((-20, 20), (-1.1, 1.1), (BOLT_HEAD[1] - 2.5, 9)))
    return thread.union(head).intersect(box((-BOLT_CUT, 20), (-20, 20), (-99, 99)))


@cache
def adjuster():
    """Hand screw on z: the knob's seat at z = 0, the tip at z = -ADJUSTER_LENGTH."""
    thread = rope(THREAD_RADIUS, ADJUSTER_LENGTH + 1).translate((0, 0, -ADJUSTER_LENGTH))
    head = cylinder("z", (0, 0, 0), *ADJUSTER_KNOB)
    for index in range(12):
        angle = math.radians(30 * index)
        radius = ADJUSTER_KNOB[0] / 2
        head = head.cut(cylinder("z", (radius * math.cos(angle), radius * math.sin(angle), -1), 2.6, 20))
    # Conical tip: the lever tilts against the latitude screw.
    keep = (cq.Workplane("XZ").polyline([(0, -ADJUSTER_LENGTH), (1.6, -ADJUSTER_LENGTH), (6, -ADJUSTER_LENGTH + 4.4),
                                         (6, 1), (0, 1)]).close().revolve(360, (0, 0, 0), (0, 1, 0)))
    return thread.intersect(keep).union(head)


# Base --------------------------------------------------------------------------------

def world(shape, latitude):
    """Polar frame to world, tilted around the hinge to the given latitude."""
    moved = shape.translate((0, -HINGE[0], -HINGE[1]))
    return moved.rotate((0, 0, 0), (1, 0, 0), latitude - 90).translate((0, 0, HINGE_Z))


def stack_frame(shape):
    """(x, depth behind the screen, height along the screen) to the world."""
    placed = shape.translate((0, -STACK_DEPTH, 0)).rotate((0, 0, 0), (1, 0, 0), -LEAN)
    return placed.translate((STACK_X, *STACK_REAR))


def holder():
    half = STACK_WIDTH / 2 + STACK_FIT
    outer, back = half + WALL, STACK_DEPTH + 2 * STACK_FIT
    channel = box((-outer, outer), (-LIP_THICKNESS, back + WALL), (-80, 40))
    pocket = box((-half, half), (0, back), (0, 80))
    window = box((-half + LIP, half - LIP), (-9, 1), (LIP, 80))
    # The side with the DC jacks, the RS485 terminal, the SD slot and the reset
    # button stays open behind a narrow strip at the screen.
    ports = box((-outer - 1, -half + 0.01), (3.5, back), (8, 80))
    corner = box((-outer - 1, -half + 6), (back - 0.01, back + 9), (8, 80))
    slots = [box((x, x + 5), (-9, 12), (-7, -2.5)) for x in (-8, 0, 8)]
    speaker = union([box((-8, 13), (4, 12), (-7, 1)), *slots])
    channel = channel.cut(pocket).cut(window).cut(ports).cut(corner).cut(speaker)
    channel = stack_frame(channel).intersect(box((-99, 99), (PLATE_Y[0] + 2, 99), (0, 130)))
    # Tunnel under the stack for spare cable, with a 45 degree roof.
    tunnel = (cq.Workplane("XZ", origin=(STACK_X, 99, 0)).polyline(
        [(-20, FLOOR), (20, FLOOR), (20, FLOOR + 7), (3, FLOOR + 24), (-3, FLOOR + 24), (-20, FLOOR + 7)])
        .close().extrude(300))
    return channel.cut(tunnel)


def azimuth_shift(degrees):
    """Sideways movement of the tab at the azimuth screws."""
    return (AZIMUTH_PIVOT[0] - AZIMUTH_SCREW[0]) * math.tan(math.radians(degrees))


def latitude_screw(latitude):
    """Tip of the latitude screw and its direction in the world y-z plane."""
    middle = math.radians(LATITUDE_MIDDLE)
    direction = (math.cos(middle), math.sin(middle))
    travel = -LEVER * math.tan(math.radians(LATITUDE_MIDDLE - latitude))
    tip = (LEVER * math.sin(middle) + travel * direction[0],
           HINGE_Z - LEVER * math.cos(middle) + travel * direction[1])
    return tip, direction


def latitude_block():
    """Threaded block on the inside of the east tower; the underside is 45 degrees."""
    y, top, low, inner = LATITUDE_BLOCK_Y, HINGE_Z - 35.5, HINGE_Z - 62.0, LATITUDE_SCREW_X - 10.0
    outer = TOWER[0] + 1
    block = (cq.Workplane("XZ", origin=(0, y[1], 0))
             .polyline([(outer, top), (inner, top), (inner, low), (outer, low - (outer - inner))])
             .close().extrude(y[1] - y[0]))
    # The top follows the screw, so that the hinge cheek passes above it.
    block = block.intersect(cq.Workplane("YZ", origin=(inner - 1, 0, 0)).polyline(
        [(y[0], 0), (y[1], 0), (y[1], HINGE_Z - 36.5), (y[0], HINGE_Z - 44.2)]).close().extrude(40))
    tip, direction = latitude_screw(LATITUDE_MIDDLE)
    start = tuple(c - 45 * d for c, d in zip(tip, direction))
    hole = rope(THREAD_RADIUS + THREAD_FIT, 50)
    return block, place(hole, (LATITUDE_SCREW_X, *start), (1, 0, 0), (0, *direction))


@cache
def azimuth_plate():
    """Plate under the base with the pivot and the posts of the azimuth screws; top at z = 0."""
    y0 = AZIMUTH_SCREW[0] - 10
    body = box((-PLATE_X, PLATE_X), (y0, PLATE_Y[1]), (-AZIMUTH_PLATE, 0)).edges("|Z").fillet(10)
    for x in ((-58, -6), (6, 58)):
        for y in ((-84, -20), (34, 80)):
            body = body.cut(box(x, y, (-9, 1)))
    body = body.union(cylinder("z", (0, AZIMUTH_PIVOT[0], -1), AZIMUTH_PIVOT[1], FLOOR + 0.6))
    for side in (-1, 1):
        x = sorted(side * v for v in AZIMUTH_POST)
        post = box(x, (AZIMUTH_SCREW[0] - 8, AZIMUTH_SCREW[0] + 8), (-1, AZIMUTH_SCREW[1] + 8))
        # Post first, then its thread.
        hole = rope(THREAD_RADIUS + THREAD_FIT, 20)
        body = body.union(post).cut(place(hole, (x[0] - 4, *AZIMUTH_SCREW), (0, 1, 0), (1, 0, 0)))
    # Azimuth scale in front of the base's tab: every degree, long at 0.
    reach = AZIMUTH_PIVOT[0] - AZIMUTH_SCREW[0] + 6.4
    for degree in range(-4, 5):
        mark = radial_mark(reach, 3.3 if degree == 0 else 2.0, degree - 90, 0)
        body = body.cut(mark.translate((0, AZIMUTH_PIVOT[0], 0)))
    return body


@cache
def base():
    plate = box((-PLATE_X, PLATE_X), PLATE_Y, (0, FLOOR)).edges("|Z").fillet(10)
    parts = [plate, holder()]
    # The north edge stays under the plane that the arm sweeps at the lowest latitude.
    outline = [(-18, 0), (46, 0), (46, HINGE_Z - 62), (28, HINGE_Z - 18), (11, HINGE_Z + 11),
               (-11, HINGE_Z + 11), (-14, HINGE_Z - 20)]
    for side in (-1, 1):
        x = sorted((side * TOWER[0], side * TOWER[1]))
        tower = cq.Workplane("YZ", origin=(x[0], 0, 0)).polyline(outline).close().extrude(x[1] - x[0])
        for y in (0, 40):
            rib = (cq.Workplane("XZ", origin=(0, y + 6, 0))
                   .polyline([(side * (TOWER[1] - 1), 0), (side * (PLATE_X - 1), 0),
                              (side * (TOWER[1] - 1), 90)]).close().extrude(6))
            tower = tower.union(rib)
        parts.append(tower)
    block, hole = latitude_block()
    tab = box((-AZIMUTH_TAB, AZIMUTH_TAB), (AZIMUTH_SCREW[0] - 6, PLATE_Y[0] + 1), (0, 20))
    body = union([*parts, block, tab]).cut(hole)
    body = body.cut(cylinder("z", (0, AZIMUTH_PIVOT[0], -1), AZIMUTH_PIVOT[1] + 0.4, FLOOR + 2))
    # Latitude scale on the outer faces: a groove every 5 degrees, read at the lock bolt.
    for side in (-1, 1):
        for latitude in range(25, 46, 5):
            mark = box((-0.7, 0.7), (LOCK_RADIUS + 9, LOCK_RADIUS + (14 if latitude % 10 else 12)), (-0.6, 1))
            angle = math.radians(latitude)
            out = (0, math.sin(angle), -math.cos(angle))
            along = (0, side * out[2], -side * out[1])
            body = body.cut(place(mark, (side * TOWER[1], 0, HINGE_Z), along, (side, 0, 0)))
    # Cable eyes: one on the west tower below the polar shaft, two on the plate.
    body = body.union(place(cable_loop(), (-TOWER[0], 6, HINGE_Z - 68), (0, -1, 0), (0, 0, 1)))
    for y in (-70, 60):
        eye = box((-68, -54), (y, y + 8), (FLOOR - 1, FLOOR + 9))
        body = body.union(eye.cut(box((-64.5, -57.5), (y - 1, y + 9), (FLOOR, FLOOR + 7))))
    # Meridian line with an arrow to the north, and the index of the azimuth scale.
    lines = [box((-MARK[0] / 2, MARK[0] / 2), (30, 86), (FLOOR - MARK[1], 9)),
             box((-MARK[0] / 2, MARK[0] / 2), (AZIMUTH_SCREW[0] - 7, AZIMUTH_SCREW[0] - 6 + MARK[1]), (-1, 30))]
    for side in (-1, 1):
        lines.append(box((-MARK[0] / 2, MARK[0] / 2), (-14, 0), (FLOOR - MARK[1], 9))
                     .rotate((0, 0, 0), (0, 0, 1), side * 35).translate((0, 86, 0)))
    for line in lines:
        body = body.cut(line)
    steps = 24
    first, last = LATITUDES[0] - 1, LATITUDES[1] + 1
    for side in (-1, 1):
        x = min(side * TOWER[0], side * TOWER[1]) - 1
        body = body.cut(cylinder("x", (x, 0, HINGE_Z), BOLT_HOLE, 12))
        # The lock bolt points 90 degrees minus the latitude below north.
        slot = [cylinder("x", (x, LOCK_RADIUS * math.sin(math.radians(a)),
                               HINGE_Z - LOCK_RADIUS * math.cos(math.radians(a))), BOLT_HOLE, 12)
                for a in (first + k * (last - first) / steps for k in range(steps + 1))]
        body = body.cut(union(slot))
    return body


# Output ------------------------------------------------------------------------------

def check_parameters():
    for name, motor in MOTORS.items():
        bite = motor["screw"] - motor["seat"] - motor["through"]
        if not 1.5 <= bite <= MOTOR_THREAD_DEPTH - 0.2:
            raise ValueError(f"{name}: the output screws engage {bite} of {MOTOR_THREAD_DEPTH} mm")
    for width, thickness in ((PHONE_WIDTHS[0], PHONE_THICKNESS[0]),
                             (PHONE_WIDTHS[1], PHONE_THICKNESS[1])):
        if not APEX_RANGE[0] <= (width + thickness) / 2 <= APEX_RANGE[1]:
            raise ValueError("The jaws do not reach the phone width range")
    if APEX_RANGE[0] - JAW_INNER + 8.0 < NOTCH[1] + 3.5:
        raise ValueError("The jaw tab leaves the rail at the narrowest phone")
    for length in PHONE_LENGTHS:
        if not LEDGE_SLOT[0] + 5 <= length / 2 - LEDGE_FOOT / 2 <= LEDGE_SLOT[1] - 5:
            raise ValueError("The end stops do not reach the phone length range")
    if WIRES > WIRE_GROOVE[1] - WIRE_GROOVE[2] or WIRES > min(ARM_BORE, WIRE_GROOVE[0], LOOP[0] - 2) - 1:
        raise ValueError("The wires do not fit their guides")
    span = LEVER * math.tan(math.radians(max(LATITUDE_MIDDLE - LATITUDES[0], LATITUDES[1] - LATITUDE_MIDDLE)))
    middle = math.radians(LATITUDE_MIDDLE)
    outer = (LEVER * math.sin(middle) - LATITUDE_BLOCK_Y[0]) / math.cos(middle)
    if outer + span > ADJUSTER_LENGTH:
        raise ValueError("The latitude screw is too short for the range")
    if AZIMUTH_POST[1] - AZIMUTH_TAB + azimuth_shift(AZIMUTH_RANGE) > ADJUSTER_LENGTH:
        raise ValueError("The azimuth screws are too short for the range")
    if AZIMUTH_TAB + azimuth_shift(AZIMUTH_RANGE) > AZIMUTH_POST[0] - 1:
        raise ValueError("The tab reaches the azimuth posts")
    if PHONE_LENGTHS[1] / 2 + LEDGE_WALL > JOINT_Z - JOINT_HEAD:
        raise ValueError("The end stop hits the joint of the declination shaft")


def on_bed(shape):
    low = shape_of(shape).BoundingBox()
    return shape.translate((-(low.xmin + low.xmax) / 2, -(low.ymin + low.ymax) / 2, -low.zmin))


def printed_parts():
    def turn(shape, axis, angle):
        return on_bed(shape.rotate((0, 0, 0), axis, angle))
    x, y = (1, 0, 0), (0, 1, 0)
    return {
        "base": on_bed(base()),
        "azimuth-plate": on_bed(azimuth_plate()),
        "adjuster": turn(adjuster(), x, 180),
        "polar-head": turn(polar_head(), x, 180),
        "arm": turn(arm(), x, 180),
        "hour-pointer": turn(hour_pointer(), x, 180),
        "dec-head": turn(dec_head(), x, 180),
        "spindle": on_bed(spindle()),
        "worm-rollercan-lite": turn(worm("rollercan-lite"), y, -90),
        "worm-roller485": turn(worm("roller485"), y, -90),
        "motor-clamp": turn(motor_clamp(), y, -90),
        "cradle": turn(cradle(), x, -90),
        "ledge": turn(ledge(), x, 180),
        "jaw-right": turn(jaw(1), y, 90),
        "jaw-left": turn(jaw(-1), y, -90),
        "screw": on_bed(screw()),
        "knob": turn(knob(), y, 90),
        "bolt": turn(bolt(), y, -90),
    }


THREADED = ("base", "azimuth-plate", "adjuster", "polar-head", "dec-head", "ledge", "screw", "jaw-left", "jaw-right", "bolt",
            "worm-rollercan-lite", "worm-roller485")


def finish(name, workplane):
    shape = shape_of(workplane)
    if not shape.isValid() or len(shape.Solids()) != 1:
        raise ValueError(f"{name} is not a valid single solid")
    return shape


def overhang_area(shape, limit_deg=45.0):
    """Area (mm^2) of downward faces beyond limit_deg from vertical, off the bed."""
    vertices, triangles = shape.tessellate(0.05, 0.6)
    threshold = -math.cos(math.radians(limit_deg)) - 0.02
    total = 0.0
    for a, b, c in triangles:
        p, q, s = vertices[a], vertices[b], vertices[c]
        normal = (q - p).cross(s - p)
        if normal.Length < 1e-9:
            continue
        if normal.z / normal.Length < threshold and min(p.z, q.z, s.z) > 0.2:
            total += normal.Length / 2
    return total


def main():
    check_parameters()
    import check
    parts = {}
    for name, workplane in printed_parts().items():
        shape = finish(name, workplane)
        size = shape.BoundingBox()
        parts[name] = {
            "size_mm": [round(v, 1) for v in (size.xlen, size.ylen, size.zlen)],
            "volume_cm3": round(shape.Volume() / 1000, 1),
            "overhang_beyond_45deg_mm2": int(round(overhang_area(shape), -1)),
        }
        coarse = name in THREADED      # keeps these files small
        cq.exporters.export(cq.Workplane().add(shape), str(DIRECTORY / f"{name}.stl"),
                            tolerance=0.05 if coarse else 0.03, angularTolerance=0.6 if coarse else 0.15)
        print(name, parts[name], flush=True)
    report = {"parts": parts, **check.assembly_report()}
    (DIRECTORY / "validation.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
