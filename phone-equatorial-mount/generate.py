"""Parametric source of the equatorial phone mount.

The bodies are typedsolid models (src/drive.py, src/frame.py). This module adds
what typedsolid cannot describe - gear teeth, printed threads, the inclined
latitude screw, eyes and scales - and exports the printed parts. Run it with the
Python of the typedsolid development environment; see README.md.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from functools import cache, wraps
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys

import cadquery as cq

DIRECTORY = Path(__file__).resolve().parent
sys.path.insert(0, str(DIRECTORY / "src"))

import drive as d                                              # noqa: E402
import frame as f                                              # noqa: E402
import ports                                                   # noqa: E402
from drive import *                                            # noqa: E402,F403
from frame import *                                            # noqa: E402,F403

# Output screws. seat: height of the countersunk head's top over the output face,
# through: depth of the output cap that the screw crosses before the motor thread.
MOTOR_SCREW_CIRCLE, MOTOR_THREAD_DEPTH = 20.0, 2.5
MOTORS = {
    "rollercan-lite": {"face": 30.0, "seat": 2.8, "screw": 5.0, "through": 0.0, "mass": 72.2},
    "roller485": {"face": 40.0, "seat": 2.0, "screw": 14.0, "through": 10.0, "mass": 82.9},
}

# Teeth.
PRESSURE_ANGLE = 30.0          # wide flanks print without support
ADDENDUM, DEDENDUM = MODULE, 1.2 * MODULE
TOOTH_THINNING = 0.10          # per part, on the pitch line
AXIAL_PITCH = math.pi * MODULE
LEAD_ANGLE = math.degrees(math.atan(MODULE / WORM_PITCH_DIAMETER))
SHAFT = 2 * SHAFT_R
CSK_HEAD = 6.4

# Printed bolts, hand screws and the clamp screw share one thread form.
THREAD_RADIUS, THREAD_OFFSET, THREAD_PITCH, THREAD_FIT = 4.0, 0.6, 3.0, 0.3
BOLT_HEIGHT, BOLT_CUT = 5.0, 3.6
APEX_ASSEMBLY, APEX_RANGE = 24.5, (32.0, 50.0)
SCREW_END, SCREW_CUT, HEX = 52.0, 4.0, 9.6
KNOB_DIAMETER, KNOB_WIDTH = KNOB
ADJUSTER_LENGTH, ADJUSTER_KNOB = 44.0, (20.0, 10.0)

# Ranges.
LATITUDES, LATITUDE_MIDDLE, AZIMUTH_RANGE = (24.0, 46.0), 35.0, 4.0
PHONE_LENGTHS, PHONE_WIDTHS, PHONE_THICKNESS = (120.0, 170.0), (58.0, 86.0), (6.5, 14.0)
POINTER_ANGLE = 105.0          # from +x of the polar frame
TOWER_EYE = (-6.0, HINGE_Z - 90.0)   # y and lower end of the eye on the west tower
MARK = (0.9, 0.6)              # width and depth of a scale groove


# Primitives --------------------------------------------------------------------

def box(x, y, z):   # noqa: F811 - a workplane, not a typedsolid shape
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


def radial_mark(radius, length, angle, top):
    """Groove in a face at z = top, running outward from radius at the angle (degrees from +x)."""
    width, depth = MARK
    return (box((radius, radius + length), (-width / 2, width / 2), (top - depth, top + 1))
            .rotate((0, 0, 0), (0, 0, 1), angle))

SHAPES = DIRECTORY.parent / ".work" / "equatorial-shapes"


@cache
def source_digest():
    files = [Path(__file__), DIRECTORY / "src" / "drive.py", DIRECTORY / "src" / "frame.py"]
    return hashlib.sha256(b"".join(p.read_bytes() for p in files)).hexdigest()[:16]


def stored(function):
    """Cache a part in memory and, keyed by the sources, as a BREP file in .work/."""
    @cache
    @wraps(function)
    def wrapper(*args):
        name = "-".join([function.__name__, *map(str, args), source_digest()])
        path = SHAPES / f"{name}.brep"
        if path.is_file():
            return cq.Workplane().add(cq.Shape.importBrep(str(path)))
        shape = shape_of(function(*args))
        SHAPES.mkdir(parents=True, exist_ok=True)
        partial = path.with_suffix(f".{os.getpid()}")
        shape.exportBrep(str(partial))
        partial.replace(path)
        # Read it back, so that the first and later runs work on the same shape.
        return cq.Workplane().add(cq.Shape.importBrep(str(path)))
    return wrapper


def solid(features):
    """Body of a typedsolid part as a workplane: all additions minus all cuts."""
    from typedsolid import Model, Part, Policy
    from typedsolid.cadquery import build
    result = build(Model(parts=(Part("part", tuple(features)),), policy=Policy(voxel_mm=1.0, required=())))
    return cq.Workplane().add(result.shapes["part"])


def cable_loop():
    """Eye on a wall at y = 0 that reaches toward +y; z is up in the print."""
    reach, width, opening, height = EYE
    body = (cq.Workplane("YZ", origin=(-width / 2, 0, 0))
            .polyline([(-1, -1), (0, 0), (reach, reach), (reach, reach + height), (-1, reach + height)])
            .close().extrude(width))
    return body.cut(box((-opening / 2, opening / 2), (0, reach - 2), (-1, 99)))


def thread_hole(center, normal, x_dir, length):
    """Cutter for a printed bolt that enters against normal at center."""
    hole = rope(THREAD_RADIUS + THREAD_FIT, length + 1)
    return place(hole.translate((0, 0, -length)), center, x_dir, normal)


def threaded(body, holes):
    for hole in holes:
        body = body.cut(thread_hole(*hole))
    return body


# Teeth ---------------------------------------------------------------------------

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


# Drive ---------------------------------------------------------------------------

@stored
def worm():
    """Worm on its own axis x, the coupling at -x; at x = 0 a ridge faces +y, toward the wheel."""
    thread = worm_thread(WORM_HALF).rotate((0, 0, 0), (0, 1, 0), 90).rotate((0, 0, 0), (1, 0, 0), 90)
    # A cone under the far collar: the worm is printed with its coupling on the bed.
    start, _, radius = WORM_COLLAR
    cone = cq.Workplane("YZ", origin=(start - 3.0, 0, 0)).circle(radius - 3.0).workplane(offset=3.0).circle(radius).loft()
    body = solid(d.worm_core()).union(thread).union(cone)
    return body


@stored
def coupler(motor):
    """Disc on the output face of one motor; countersunk holes open away from the motor."""
    seat = MOTORS[motor]["seat"]
    body = solid(d.coupler())
    offset = MOTOR_SCREW_CIRCLE / 2 / math.sqrt(2)
    for y in (-offset, offset):
        for z in (-offset, offset):
            body = body.cut(countersunk((seat, y, z), (0, 1, 0), (1, 0, 0), seat + 1))
            body = body.cut(cylinder("x", (seat, y, z), CSK_HEAD + 0.4, 9))
    if motor == "roller485":    # one notch on the rim tells the two discs apart
        body = body.cut(cylinder("x", (-1, 0, COUPLER[1]), 4, 9))
    return body


@stored
def spindle(motor):
    """Output shaft with the worm wheel; the tenon goes into the driven part."""
    w = DRIVES[motor]
    body = solid(w.spindle_core(TENON, TENON_FLAT, JOINT_CIRCLE, SHAFT_BORE, JOINT_SEAT, HEAD[0])).union(
        wheel().translate((0, 0, w.WHEEL_Z)).cut(cylinder("z", (0, 0, -99), 2 * SHAFT_R - 1, 200)))
    for angle in range(0, 360, 60):
        body = body.cut(cylinder("z", (25.5, 0, -99), 15, 99 - w.BEARING).rotate((0, 0, 0), (0, 0, 1), angle + 30))
    return body


def socket():
    """Cutter for the driven part, from the shoulder z = 0 up: tenon and screws."""
    fit = 0.15
    cutter = cylinder("z", (0, 0, -1), SHAFT + 2 * fit, TENON + 1).intersect(
        box((-20, 20), (-TENON_FLAT - fit, TENON_FLAT + fit), (-2, 20)))
    for x, y in joint_screws():
        cutter = cutter.union(cylinder("z", (x, y, 0), SCREW_CLEARANCE, 16))
    return cutter


def joint_screws():
    offset = JOINT_CIRCLE / math.sqrt(2)
    return [(x, y) for x in (-offset, offset) for y in (-offset, offset)]


def head_threads(w):
    holes = [((x, w.BODY_Y[1], z), (0, 1, 0), (1, 0, 0), 18) for x, z in w.CAP_BOLTS]
    holes += [((x, y, w.FACE_Z), (0, 0, -1), (1, 0, 0), 18) for x, y in w.CARRIER_BOLTS]
    return holes + [((*w.BUSHING_AT, w.FACE_Z), (0, 0, -1), (1, 0, 0), 19)]


@stored
def polar_head():
    """Fixed polar drive with the cheeks for the latitude hinge."""
    y, z = HINGE
    holes = head_threads(POLAR)
    for side in (-1, 1):
        for at, depth in ((y, 17.5), (y + LOCK_RADIUS, 14.5)):
            holes.append(((side * CHEEK_X[1], at, z), (side, 0, 0), (0, 1, 0), depth))
    return threaded(solid(f.polar_head()), holes)


@stored
def dec_head():
    """Declination drive in its drive frame; stands on the arm with four printed bolts."""
    holes = head_threads(DECLINATION) + [((x, COLUMN_Y, z), (0, -1, 0), (1, 0, 0), 18.5) for x, z in ARM_BOLTS]
    return threaded(solid(f.dec_head()), holes)


@stored
def bearing_cap(motor):
    """Cap of the shaft bearing: pointer of the hour scale, index of the declination scale."""
    body = solid(DRIVES[motor].bearing_cap()).cut(radial_mark(DIAL_RADIUS - 1, 60, POINTER_ANGLE, 0))
    return body.cut(box((-MARK[0] / 2, MARK[0] / 2), (SHAFT_R + 6, 60), (-MARK[1], 1)))


@stored
def carrier(motor):
    return solid(DRIVES[motor].carrier(motor))


@stored
def motor_clamp():
    body = solid(d.motor_clamp())
    for y, z in CLAMP_SCREWS:
        body = body.cut(countersunk((-CLAMP_THICKNESS, y, z), (0, 1, 0), (-1, 0, 0), 9))
    return body


@stored
def bushing():
    """Eccentric stop with a hexagon to turn it; a dot marks the side with the longer reach."""
    hexagon = (cq.Workplane("XY", origin=(0, 0, -BUSHING[2] - BUSHING_HEAD[1]))
               .polygon(6, BUSHING_HEAD[0] / math.cos(math.pi / 6)).extrude(BUSHING_HEAD[1]))
    bore = cylinder("z", (0, BUSHING[1], -30), BOLT_HOLE, 40)
    dot = cylinder("z", (0, -7.1, -BUSHING[2] - 6), 1.4, 1.8)
    return solid(d.bushing()).union(hexagon).cut(bore).cut(dot)


def dec_place(shape):
    """Declination drive frame to polar frame."""
    return place(shape, (DEC_X, 0, DEC_Z), (0, -1, 0), (-1, 0, 0))


@stored
def arm():
    """Bar from the polar shaft to the declination drive, polar frame, with the hour scale."""
    low = AXIAL_PLAY
    slope = DIAL_RADIUS - 22.0
    body = solid(f.arm())
    cone = (cq.Workplane("XY", origin=(0, 0, low + DIAL_RIM)).circle(DIAL_RADIUS)
            .workplane(offset=slope).circle(22.0).loft(combine=True))
    body = body.union(cone.cut(cylinder("z", (0, 0, -1), 40, 40)))
    for hour in range(24):
        length = 4.5 if hour % 6 == 0 else 2.5
        for shift in ((-1.6, 1.6) if hour == 0 else (0.0,)):
            # The rim is vertical and the cone lies behind it: one cut marks both.
            cut = box((DIAL_RADIUS - MARK[1], DIAL_RADIUS + 1), (-MARK[0] / 2, MARK[0] / 2),
                      (low - 1, low + DIAL_RIM + MARK[1]))
            face = box((DIAL_RADIUS - length, DIAL_RADIUS + 1), (-MARK[0] / 2, MARK[0] / 2),
                       (-MARK[1] * 1.4, 9)).rotate((DIAL_RADIUS, 0, 0), (DIAL_RADIUS, 1, 0), 45)
            face = face.translate((0, 0, low + DIAL_RIM)).intersect(box((0, 99), (-9, 9), (low + DIAL_RIM - 1, 40)))
            body = body.cut(cut.union(face).rotate((0, 0, 0), (0, 0, 1), POINTER_ANGLE + 15 * hour + shift))
    body = body.cut(socket())
    for x, y in joint_screws():     # hexagonal pockets, open on top
        nut = cq.Workplane("XY", origin=(x, y, ARM_NUT)).polygon(6, NUT_FLATS / math.cos(math.pi / 6)).extrude(9)
        body = body.cut(nut)
    return body


# Cradle ----------------------------------------------------------------------------

def cradle_place(shape):
    """Cradle frame to polar frame at declination 0."""
    return place(shape, (PHONE_X, -CRADLE_AXIS, DEC_Z), (0, 0, -1), (1, 0, 0))


@stored
def cradle():
    """Jaw rails, spine for the end stops and the joint to the declination shaft."""
    end = JOINT_Z - AXIAL_PLAY
    y0 = SPINE[0]
    joint = socket()
    for x, y in joint_screws():     # nuts slide in from the front and back faces of the spine
        joint = joint.union(box((x - NUT_FLATS / 2, x + NUT_FLATS / 2),
                                sorted((y - math.copysign(NUT_FLATS / math.sqrt(3), y), math.copysign(20, y))),
                                (CRADLE_NUT, CRADLE_NUT + NUT_SLOT)))
    body = solid(f.cradle()).cut(place(joint, (0, CRADLE_AXIS, JOINT_Z), (1, 0, 0), (0, 0, -1)))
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


@stored
def ledge():
    """End stop on the spine: foot, wall and front lip. The phone ends at z = 0."""
    return threaded(solid(f.ledge()), [((0, SPINE[0], -LEDGE_FOOT / 2), (0, 1, 0), (1, 0, 0), 13)])


def jaw(side, apex=0.0):
    """Jaw on the +x (side = 1) or -x side with its groove apex at |x| = apex."""
    return jaw_at_origin(side).translate((side * apex, 0, 0))


@stored
def jaw_at_origin(side):
    body = solid(f.jaw())
    if side < 0:
        body = body.mirror("YZ")
    start = APEX_ASSEMBLY - JAW_INNER - 1
    return body.cut(threaded_half(side, THREAD_RADIUS + THREAD_FIT, start, start + 21)
                    .translate((-side * APEX_ASSEMBLY, SCREW_Y, 0)))



def threaded_half(side, radius, start, end):
    """Thread along x between |x| = start and end; right hand on +x, left hand on -x."""
    shape = rope(radius, end - start, side).rotate((0, 0, 0), (0, 0, 1),
                                                   360.0 * start / THREAD_PITCH * side)
    return shape.translate((0, 0, start)).rotate((0, 0, 0), (0, 1, 0), 90 * side)


@stored
def screw():
    """Double screw along x, centred on its own axis."""
    middle = cq.Workplane("YZ", origin=(-5, 0, 0)).polygon(6, HEX / math.cos(math.pi / 6)).extrude(10)
    body = middle.rotate((0, 0, 0), (1, 0, 0), 30)
    for side in (-1, 1):
        body = body.union(threaded_half(side, THREAD_RADIUS, 4.5, SCREW_END))
    return body.intersect(box((-60, 60), (-20, 20), (-SCREW_CUT, 20)))


@stored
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


@stored
def bolt():
    """Printed bolt on z, the head seat at z = 0 and the thread below; coin slot in the head."""
    thread = rope(THREAD_RADIUS, BOLT_LENGTH + 1).translate((0, 0, -BOLT_LENGTH))
    head = (cq.Workplane("XY").polygon(6, BOLT_HEAD / math.cos(math.pi / 6)).extrude(BOLT_HEIGHT))
    head = head.cut(box((-20, 20), (-1.1, 1.1), (BOLT_HEIGHT - 2.5, 9)))
    return thread.union(head).intersect(box((-BOLT_CUT, 20), (-20, 20), (-99, 99)))


@stored
def adjuster():
    """Hand screw on z: the knob's seat at z = 0, the tip at z = -ADJUSTER_LENGTH."""
    tip, core = 2.5, THREAD_RADIUS - THREAD_OFFSET
    head = cylinder("z", (0, 0, 0), *ADJUSTER_KNOB)
    for index in range(12):
        angle = math.radians(30 * index)
        radius = ADJUSTER_KNOB[0] / 2
        head = head.cut(cylinder("z", (radius * math.cos(angle), radius * math.sin(angle), -1), 2.6, 20))
    thread = rope(THREAD_RADIUS, ADJUSTER_LENGTH - tip + 1).translate((0, 0, tip - ADJUSTER_LENGTH))
    # Conical tip: the lever tilts against the latitude screw.
    cone = (cq.Workplane("XY", origin=(0, 0, -ADJUSTER_LENGTH)).circle(1.6).workplane(offset=tip).circle(core - 0.1)
            .loft().union(cylinder("z", (0, 0, tip - ADJUSTER_LENGTH), 2 * core - 0.2, 2)))
    return thread.union(head).union(cone)


# Base --------------------------------------------------------------------------------

def world(shape, latitude):
    """Polar frame to world, tilted around the hinge to the given latitude."""
    moved = shape.translate((0, -HINGE[0], -HINGE[1]))
    return moved.rotate((0, 0, 0), (1, 0, 0), latitude - 90).translate((0, 0, HINGE_Z))


def stack_frame(shape, y=0.0, z=0.0):
    """(x, depth behind the screen, height over the stack's lower edge) to the world."""
    return shape.translate((STACK_X, SCREEN_Y + y, STACK_Z + z))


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
    y, top, low, inner = LATITUDE_BLOCK_Y, HINGE_Z - 35.5, HINGE_Z - 62.0, LATITUDE_SCREW_X - 8.0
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


@stored
def azimuth_plate():
    """Plate under the base with the pivot and the posts of the azimuth screws; top at z = 0."""
    body = solid(f.azimuth_plate())
    for side in (-1, 1):
        x = min(side * v for v in AZIMUTH_POST)
        body = body.cut(place(rope(THREAD_RADIUS + THREAD_FIT, 20), (x - 4, *AZIMUTH_SCREW), (0, 1, 0), (1, 0, 0)))
    # Azimuth scale in front of the base's tab: every degree, long at 0.
    reach = AZIMUTH_PIVOT[0] - AZIMUTH_SCREW[0] + 6.4
    for degree in range(-4, 5):
        mark = radial_mark(reach, 3.3 if degree == 0 else 2.0, degree - 90, 0)
        body = body.cut(mark.translate((0, AZIMUTH_PIVOT[0], 0)))
    return body


@stored
def base():
    """Towers for the latitude hinge, bosses for the stand of CoreS3, eyes and scales."""
    block, hole = latitude_block()
    body = solid(f.base()).union(block).cut(hole)
    body = threaded(body, [((dx, STAND_FOOT_Y, STAND_TOP), (0, 0, 1), (1, 0, 0), STAND_TOP - 2)
                           for dx in STAND_BOLTS])
    # Latitude scale on the outer faces: a groove every 5 degrees, read at the lock bolt.
    for side in (-1, 1):
        for latitude in range(25, 46, 5):
            mark = box((-0.7, 0.7), (LOCK_RADIUS + 9, LOCK_RADIUS + (14 if latitude % 10 else 12)), (-0.6, 1))
            angle = math.radians(latitude)
            out = (0, math.sin(angle), -math.cos(angle))
            along = (0, side * out[2], -side * out[1])
            body = body.cut(place(mark, (side * TOWER[1], 0, HINGE_Z), along, (side, 0, 0)))
    # Eye on the west tower below the polar shaft.
    body = body.union(place(cable_loop(), (-TOWER[0], *TOWER_EYE), (0, -1, 0), (0, 0, 1)))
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


@stored
def core_stand():
    return solid(f.core_stand())


@stored
def core_rail():
    """DIN rail on its plate in the middle of the travel; countersunk holes for the screws into Base DIN."""
    body = threaded(solid(f.core_rail()), [((STACK_X + dx, PLATE_FACE + PLATE, HOLDER_BOLT), (0, 1, 0), (1, 0, 0), 19)
                                           for dx in STAND_BOLTS])
    head = RAIL_Y + INSERT_SCREW - INSERT_GRIP
    for dx in (-ports.INSERTS / 2, ports.INSERTS / 2):
        body = body.cut(countersunk((STACK_X + dx, head, STACK_Z + STACK_WIDTH / 2), (1, 0, 0), (0, 1, 0), 1.8))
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
    if WIRES > min(SHAFT_BORE, EYE[0] - 2, EYE[2]) - 0.5:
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


# Printed parts: number of pieces, turn onto the bed (axis, degrees) and shape.
X, Y = (1, 0, 0), (0, 1, 0)
PARTS = {
    "base": (1, None, lambda: base()),
    "azimuth-plate": (1, None, lambda: azimuth_plate()),
    "adjuster": (3, (X, 180), lambda: adjuster()),
    "core-stand": (1, None, lambda: core_stand()),
    "core-rail": (1, (Y, -90), lambda: core_rail()),
    "polar-head": (1, (X, 180), lambda: polar_head()),
    "dec-head": (1, (X, 180), lambda: dec_head()),
    "bearing-cap-polar": (1, (X, 180), lambda: bearing_cap("rollercan-lite")),
    "bearing-cap-dec": (1, (X, 180), lambda: bearing_cap("roller485")),
    "spindle-polar": (1, None, lambda: spindle("rollercan-lite")),
    "spindle-dec": (1, None, lambda: spindle("roller485")),
    "carrier-rollercan-lite": (1, (X, 90), lambda: carrier("rollercan-lite")),
    "carrier-roller485": (1, (X, 90), lambda: carrier("roller485")),
    "motor-clamp": (2, (Y, -90), lambda: motor_clamp()),
    "coupler-rollercan-lite": (1, (Y, -90), lambda: coupler("rollercan-lite")),
    "coupler-roller485": (1, (Y, -90), lambda: coupler("roller485")),
    "worm": (2, (Y, -90), lambda: worm()),
    "bushing": (2, None, lambda: bushing()),
    "arm": (1, (X, 180), lambda: arm()),
    "cradle": (1, (X, -90), lambda: cradle()),
    "ledge": (2, (X, 180), lambda: ledge()),
    "jaw-right": (1, (Y, 90), lambda: jaw(1)),
    "jaw-left": (1, (Y, -90), lambda: jaw(-1)),
    "screw": (1, None, lambda: screw()),
    "knob": (1, (Y, 90), lambda: knob()),
    "bolt": (26, (Y, -90), lambda: bolt()),
}


def printed(name):
    """One part in its print orientation, on the bed."""
    _, turn, make = PARTS[name]
    shape = make()
    return on_bed(shape.rotate((0, 0, 0), *turn) if turn else shape)


# Jobs --------------------------------------------------------------------------------

TYPEDSOLID_REV = "b9a44eebcc716d8ddf0f57c3e8bf44da5f8b4da8"
JOBS = DIRECTORY.parent / ".work" / "equatorial-jobs"
CHECKS = ("drive", *(f"ground-{k}" for k in range(5)), *(f"ports-{k}" for k in range(5)), "phones", "clearance", "loads", "adjustment", "cable-wires", "cable-24", "cable-29.5",
          "cable-35", "cable-40.5", "cable-46", "view")
# Finished parts may keep this much unsupported material (mm3): thread flanks, edges of round
# holes and, on the cradle, the flat of the socket.
UNSUPPORTED = 35.0


def typedsolid_revision():
    """The pinned checkout of typedsolid, without local changes."""
    import typedsolid
    git = ["git", "-C", str(Path(typedsolid.__file__).resolve().parents[2])]
    revision = subprocess.run([*git, "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
    changes = subprocess.run([*git, "status", "--porcelain", "--", "python", "crates"],
                             capture_output=True, text=True, check=True).stdout.strip()
    if revision != TYPEDSOLID_REV or changes:
        raise SystemExit(f"typedsolid must be an unchanged checkout of {TYPEDSOLID_REV}, found {revision}")
    return revision


# Parts with threads: a coarser angle keeps their files small, the chord error stays at 0.05 mm.
COARSE = ("base", "azimuth-plate", "adjuster", "core-rail", "polar-head", "dec-head", "worm", "ledge", "jaw-right",
          "jaw-left", "screw", "bolt")


def print_checks(name, path, size):
    """typedsolid's checks of the finished STL file in its print orientation."""
    import assembly
    from typedsolid import Policy
    from typedsolid.external import inspect_file
    voxel = 0.4 if size[0] * size[1] * size[2] > 3e5 else 0.2
    results = {c["rule"]: c for c in inspect_file(path, Policy(voxel_mm=voxel), name, None, assembly.PLAN)}
    found = re.match(r"([\d.]+) mm³ unsupported", results["support_free"]["message"])
    loose = float(found[1]) if found and results["support_free"]["status"] == "fail" else 0.0
    if loose > UNSUPPORTED:
        raise ValueError(f"{name}: {results['support_free']['message']}")
    if results["closed_cavity"]["status"] != "pass":
        raise ValueError(f"{name}: {results['closed_cavity']['message']}")
    return {"voxel_mm": voxel, "unsupported_mm3": round(loose, 1)}


def part_job(name):
    shape = shape_of(printed(name))
    if not shape.isValid() or len(shape.Solids()) != 1:
        raise ValueError(f"{name} is not a valid single solid")
    box_ = shape.BoundingBox()
    size = [round(v, 1) for v in (box_.xlen, box_.ylen, box_.zlen)]
    path = DIRECTORY / f"{name}.stl"
    cq.exporters.export(cq.Workplane().add(shape), str(path), tolerance=0.05, angularTolerance=0.6 if name in COARSE else 0.3)
    return {"quantity": PARTS[name][0], "size_mm": size, "volume_cm3": round(shape.Volume() / 1000, 1),
            "print": print_checks(name, path, size), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def model_job(name):
    """One typedsolid model of src/assembly.py; every declared rule must pass."""
    import assembly
    from typedsolid.cadquery import build
    checks = [c for c in build(assembly.MODELS[name]()).report["checks"] if c["rule"] in assembly.RULES]
    failed = [f"{c['rule']} {c.get('target', '')}: {c['message']}" for c in checks if c["status"] != "pass"]
    if failed:
        raise ValueError(f"{name}: " + "; ".join(failed))
    return {rule: sum(c["rule"] == rule for c in checks) for rule in assembly.RULES
            if any(c["rule"] == rule for c in checks)}


def run_job(job):
    kind, name = job.split(":")
    if kind == "check":
        import check
        result = check.run(name)
    else:
        result = {"part": part_job, "model": model_job}[kind](name)
    JOBS.mkdir(parents=True, exist_ok=True)
    (JOBS / f"{kind}-{name}.json").write_text(json.dumps(result), encoding="utf-8")


def run_all(jobs):
    """Each job in its own process: the CAD kernel does not survive a fork."""
    def start(job):
        done = subprocess.run([sys.executable, __file__, "--job", job], capture_output=True, text=True)
        print(f"{'passed' if done.returncode == 0 else 'FAILED'} {job}", flush=True)
        return job, done
    with ThreadPoolExecutor(min(4, os.cpu_count() or 1)) as pool:
        done = list(pool.map(start, jobs))
    failed = [f"{job}\n{result.stderr[-3000:]}" for job, result in done if result.returncode]
    if failed:
        raise SystemExit("\n".join(failed))
    results = {}
    for job in jobs:
        kind, name = job.split(":")
        results.setdefault(kind, {})[name] = json.loads((JOBS / f"{kind}-{name}.json").read_text(encoding="utf-8"))
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--job", help="run one job, for example part:arm; used by the full run")
    arguments = parser.parse_args()
    if arguments.job:
        run_job(arguments.job)
        return
    check_parameters()
    from assembly import MODELS
    revision = typedsolid_revision()
    # The parts come first: the checks read their stored shapes.
    parts = run_all([f"part:{name}" for name in PARTS])["part"]
    rest = run_all([f"model:{name}" for name in MODELS] + [f"check:{name}" for name in CHECKS])
    report = {"typedsolid": {"revision": revision, "passed": rest["model"]}, "parts": parts}
    for name in CHECKS:
        for key, value in rest["check"][name].items():
            group = "cables" if key.startswith("cables_") else key
            report[group] = {**report[group], **value} if group in report else value
    (DIRECTORY / "validation.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
