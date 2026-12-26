"""Two-axis phone tracking stand for M5Stack CoreS3, PwrCAN, Roller485 and Servo Kit 180, mm.

Coordinates: the pan axis is z, the table is z = 0, the viewer looks from -y.
The phone stands in portrait in the plane y = 0 with its centre on the tilt
axis (parallel to x, through y = 0, z = AXIS_Z), so its weight puts no torque
on the servo. The cradle and jaws are modelled relative to the tilt axis.

Weight does not rest on the actuators. A roller race around the Roller485 carries
the turning parts and the motor drives them through flexible arms; a saddle on
the yoke carries the tilting frame beside the servo.

Interface values come from the official drawings and STL files listed in the
README. No upstream geometry is copied into the parts.
"""

from functools import cache
import json
import math
from pathlib import Path

import cadquery as cq


DIRECTORY = Path(__file__).resolve().parent

# CoreS3 (54 x 54 x 15.5) on Module13.2 PwrCAN (54 x 54 x 13.2). The stack is
# turned 90 degrees clockwise: Port A and USB-C face up, the DC jack and the
# RS485 terminal face -x.
STACK_WIDTH = 54.0
STACK_DEPTH = 15.5 + 13.2
STACK_FIT = 0.25               # per side
LEAN = 15.0
STACK_REAR = (-52.0, 5.5)      # (y, z) of the rear bottom edge of the stack
WALL = 3.0
LIP = 2.2                      # bezel overlap at the screen edge
LIP_THICKNESS = 2.5
CHANNEL_HEIGHT = 45.0
REAR_HEIGHT = 36.0
PORT_A_X = -14.0
PORT_A_W = 9.1                 # depth behind the screen

# Unit Roller485: 40 x 40 lower flange with its corner faces 12 mm above the
# bottom, 41 mm motor from 15.2 to 30, output cap up to 40.
ROLLER_WIDTH = 40.0
ROLLER_FLANGE = 12.0
ROLLER_HEIGHT = 40.0
MOTOR_DIAMETER = 41.0
ROLLER_FIT = 0.25
CAP_SCREW_CIRCLE = 20.0        # four M3 screws into the motor
OFFICIAL_FLANGE = 2.0          # flange under the bundled M3 x 14 screws

FLOOR = 4.0
PLATE_X = 70.0
PLATE_Y = (-90.0, 74.0)
BLOCK = 37.0                   # half width of the Roller485 block
RING_SCREW = 30.0
RING_PRELOAD = 0.3             # gap between block and ring before tightening
RING_BORE = 43.2
NUT_FLATS = 5.7
NUT_SLOT = 2.8

# Crossed roller race: printed cylinders between 45 degree faces, their axes
# leaning in and out in turn, so the race takes weight, uplift and tilting
# moment. The fixed race is split at the roller centre.
ROLLER = 6.0
ROLLER_LENGTH = 5.4
ROLLER_CHAMFER = 0.4
ROLLER_CIRCLE = 29.0           # radius of the roller centres
RACE_Z = 24.0
RACE_FIT = 0.1                 # clearance normal to each face
ROLLER_COUNT = 26
RACE_GAP = 1.0                 # radial gap from the roller circle to either race
RACE_LIP_TOP = 19.0            # clamping lip of the lower race over the Roller485
RACE_TOP = 31.0

# Printed bolts for the race, same thread form as the clamp screw.
BOLT_HOLE = 10.0
BOLT_LENGTH = 26.0
BOLT_HEAD = (13.0, 5.0)        # across flats, height
BOLT_CUT = 3.6                 # flat for printing it lying down

# Turntable: skirt around the motor, rigid rim, flexible arms to the motor.
SKIRT_BORE = 22.0
SKIRT_BOTTOM = 19.8
RIM_RADIUS = 29.5              # passes through the upper race
RIM_BOTTOM = 33.0
ARM_COUNT = 3
ARM_THICKNESS = 1.2
ARM_RADII = (15.7, 19.7)
ARM_ANGLE = 104.0
HUB_RADIUS = 14.2
YOKE_SCREWS = (19.3, 16.8)     # M3 x 12 countersunk, nuts in the rim
YOKE_NUT_FLOOR = 40.0

POST_Y = 64.0                  # rear cable post
CSK_HEAD = 6.4
SCREW_CLEARANCE = 3.4

# Yoke.
CAP_TOP = FLOOR + ROLLER_HEIGHT
TABLE_TOP = CAP_TOP + OFFICIAL_FLANGE
YOKE_FLANGE = 5.0
YOKE_BACK = 22.0               # rear face, on the bed when printed
NECK_X = 15.0                  # half width of the neck
NECK_FRONT = -13.0
NECK_WALL = 4.0
BEAM_Z = 82.0
BEAM_THICKNESS = 12.0
BEAM_FRONT = 3.0
AXIS_Z = 187.0
SADDLE = (64.6, 68.4)          # x range of the plate that carries the frame
SADDLE_FIT = 0.2
WEB_FRONT = 18.0
NECK_WINDOW = 58.0

# Servo Kit 180: clamp 40 x 16.6, wheel face 35.86 above the clamp bottom,
# ear holes 4.85 on a 32 pitch 11.67 above the bottom, shaft 14.62 from the
# clamp end and 8.48 from the clamp back, wheel 24 with 5 mm holes on 16.
SERVO_LENGTH = 40.0
SERVO_DEPTH = 16.6
SERVO_HEIGHT = 35.86
SERVO_BODY = 26.61
SERVO_EAR = 11.67
SERVO_EAR_PITCH = 32.0
SERVO_SHAFT_END = 14.62
SERVO_SHAFT_BACK = 8.48
WHEEL_DIAMETER = 24.0
WHEEL_HOLES = 8.0
PIN_HOLE = 4.9
PIN_COLLAR = (6.3, 0.9)

# Cradle and clamp.
EAR_IN, EAR_OUT = 56.0, 64.0
JOURNAL_RADIUS = 15.0
JOURNAL_END = 69.0             # wheel face; the journal runs from EAR_OUT to here
PIVOT_GAP = 0.5
IDLE_POST = 5.5
PIVOT_SCREW = 14.0             # M3 x 14 socket head
FRAME_BACK = (27.0, 31.0)
FRAME_HALF = 18.0
SCREW_Y = 19.0
JAW_HALF = 11.0
TAB = 3.0
JAW_INNER = 15.0               # from the groove apex to the inner end of the foot
JAW_WALL = 4.0
GROOVE = 8.0
SLIDE_FIT = 0.3
APEX_ASSEMBLY = 24.5
APEX_RANGE = (32.0, 50.0)
NOTCH = (9.2, 21.0)
THREAD_RADIUS = 4.0
THREAD_OFFSET = 0.6
THREAD_PITCH = 3.0
THREAD_FIT = 0.3
SCREW_END = 52.0
SCREW_CUT = 4.0                # flat under the screw for printing it lying down
HEX = 9.6
KNOB_DIAMETER = 21.0
KNOB_WIDTH = 9.0

# Phone envelope, including a case.
PHONE_LENGTH = 170.0
PHONE_WIDTHS = (58.0, 86.0)
PHONE_THICKNESS = (6.5, 14.0)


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


def stack_frame(shape):
    """(x, depth behind the screen, height along the screen) to the stand frame."""
    placed = shape.translate((0, -STACK_DEPTH, 0)).rotate((0, 0, 0), (1, 0, 0), -LEAN)
    return placed.translate((0, *STACK_REAR))


def countersunk(x, y, top, length):
    """M3 countersunk screw hole with the head top at z = top, running down."""
    depth = (CSK_HEAD - SCREW_CLEARANCE) / 2
    cone = (cq.Workplane("XY", origin=(x, y, top)).circle(CSK_HEAD / 2)
            .workplane(offset=-depth).circle(SCREW_CLEARANCE / 2).loft(combine=True))
    return cone.union(cylinder("z", (x, y, top - length), SCREW_CLEARANCE, length))


def check_parameters():
    if RACE_TOP - BOLT_LENGTH < FLOOR + 0.5 - RING_PRELOAD:
        raise ValueError("The printed bolts reach the bottom of their holes")
    if TABLE_TOP + YOKE_FLANGE - 12.0 > YOKE_NUT_FLOOR - 0.5:
        raise ValueError("M3 x 12 does not pass through the nut in the turntable")
    groove = ROLLER / math.sqrt(2)
    if ROLLER_CIRCLE - groove - SKIRT_BORE < 2.5 or BLOCK - ROLLER_CIRCLE - groove < 2.5:
        raise ValueError("The race groove leaves too little material")
    if RIM_RADIUS > ROLLER_CIRCLE + RACE_GAP - 0.4:
        raise ValueError("The upper race cannot be put over the turntable")
    if 2 * math.pi * (ROLLER_CIRCLE - ROLLER_LENGTH / 2 / math.sqrt(2)) < ROLLER_COUNT * ROLLER + 3:
        raise ValueError("Too many rollers for the race")
    if RING_BORE < MOTOR_DIAMETER + 2.0:
        raise ValueError("The ring touches the motor")
    tip = EAR_OUT + PIVOT_GAP + IDLE_POST - PIVOT_SCREW
    if not EAR_IN - 0.01 <= tip <= EAR_OUT - 5.0:
        raise ValueError("The pivot screw does not stay inside the ear")
    for width, thickness in ((PHONE_WIDTHS[0], PHONE_THICKNESS[0]),
                             (PHONE_WIDTHS[1], PHONE_THICKNESS[1])):
        if not APEX_RANGE[0] <= (width + thickness) / 2 <= APEX_RANGE[1]:
            raise ValueError("The jaws do not reach the phone width range")
    if APEX_RANGE[1] + JAW_WALL > EAR_IN - 1.4:
        raise ValueError("The open jaw touches the ear")
    if APEX_RANGE[0] - JAW_INNER + 8.0 < NOTCH[1] + 3.5:
        raise ValueError("The jaw tab leaves the rail at the narrowest phone")
    if AXIS_Z - math.hypot(PHONE_LENGTH, PHONE_THICKNESS[1]) / 2 < BEAM_Z + BEAM_THICKNESS + 5:
        raise ValueError("The phone hits the beam")


@cache
def base():
    plate = box((-PLATE_X, PLATE_X), PLATE_Y, (0, FLOOR)).edges("|Z").fillet(10)
    half = STACK_WIDTH / 2 + STACK_FIT
    outer, back = half + WALL, STACK_DEPTH + 2 * STACK_FIT
    channel = box((-outer, outer), (-LIP_THICKNESS, back + WALL), (-14, CHANNEL_HEIGHT))
    pocket = box((-half, half), (0, back), (0, 80))
    window = box((-half + LIP, half - LIP), (-9, 1), (LIP, 80))
    above_rear = box((-outer - 1, outer + 1), (back - 0.01, back + 9), (REAR_HEIGHT, 80))
    # The side with the DC jack, the RS485 terminal, the SD slot and the reset
    # button stays open behind a narrow strip at the screen.
    ports = box((-outer - 1, -half + 0.01), (3.5, back), (10, 80))
    corner = box((-outer - 1, -half + 6), (back - 0.01, back + 9), (10, 80))
    slots = [box((x, x + 5), (-9, 12), (-7, -2.5)) for x in (-8, 0, 8)]
    speaker = union([box((-8, 13), (4, 12), (-7, 1)), *slots])
    channel = stack_frame(channel.cut(pocket).cut(window).cut(above_rear).cut(ports)
                          .cut(corner).cut(speaker))
    channel = channel.intersect(box((-99, 99), (-99, 99), (0, 99)))

    rim = FLOOR + ROLLER_FLANGE - RING_PRELOAD
    seat = ROLLER_WIDTH / 2 + ROLLER_FIT
    block = box((-BLOCK, BLOCK), (-BLOCK, BLOCK), (0, rim)).edges("|Z").fillet(3)
    body = union([plate, channel, block])
    body = body.cut(box((-seat, seat), (-seat, seat), (FLOOR, 99)))
    body = body.cut(box((-BLOCK - 9, -seat + 1), (-9.5, 9.5), (FLOOR, 99)))   # PWR485 plug
    body = body.cut(box((-7, 7), (seat - 1, BLOCK + 1), (FLOOR, 99)))         # Grove port
    body = body.cut(box((-8.5, 8.5), (-19, 8), (-1, FLOOR + 1)))              # display, button
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = sx * RING_SCREW, sy * RING_SCREW
            body = body.cut(rope(THREAD_RADIUS + THREAD_FIT, rim + 1 - FLOOR, 1)
                            .translate((x, y, FLOOR)))
    # Cable posts: the servo lead is woven through two windows, without a tie.
    rear = box((-9, 9), (POST_Y, POST_Y + 5), (0, 60)).cut(
        cable_windows("y", (0, POST_Y + 2), (44, 52)))
    side = box((52, 57), (-9, 9), (0, 60)).cut(cable_windows("x", (54, 0), (44, 52)))
    # Tray for the 5 V converter of the servo.
    tray = (box((42, 65), (30, 65), (0, 12)).cut(box((44, 63), (32, 63), (FLOOR, 13)))
            .cut(box((40, 45), (38, 46), (FLOOR, 13))))
    return union([body, rear, side, tray])


def cable_windows(axis, center, heights):
    """Two 9 x 4 windows along the given horizontal axis."""
    x, y = center
    sizes = {"x": ((x - 9, x + 9), (y - 4.5, y + 4.5)), "y": ((x - 4.5, x + 4.5), (y - 9, y + 9))}
    return union([box(*sizes[axis], (z, z + 4)) for z in heights])


def groove():
    """Diamond ring that cuts the race grooves; the rollers run on its four faces."""
    reach = (ROLLER / 2 + RACE_FIT) * math.sqrt(2)
    return (cq.Workplane("XZ").polyline([(ROLLER_CIRCLE - reach, RACE_Z), (ROLLER_CIRCLE, RACE_Z - reach),
                                         (ROLLER_CIRCLE + reach, RACE_Z), (ROLLER_CIRCLE, RACE_Z + reach)])
            .close().revolve(360, (0, 0, 0), (0, 1, 0)))


def race(z0, z1):
    body = box((-BLOCK, BLOCK), (-BLOCK, BLOCK), (z0, z1)).edges("|Z").fillet(3)
    for x in (-RING_SCREW, RING_SCREW):
        for y in (-RING_SCREW, RING_SCREW):
            body = body.cut(cylinder("z", (x, y, z0 - 1), BOLT_HOLE, 30))
    return body.cut(cylinder("z", (0, 0, RACE_LIP_TOP), 2 * (ROLLER_CIRCLE + RACE_GAP), 30)).cut(groove())


@cache
def race_lower():
    """Lower half of the fixed race; its lip clamps the corners of the Roller485 flange."""
    return race(FLOOR + ROLLER_FLANGE, RACE_Z).cut(cylinder("z", (0, 0, 0), RING_BORE, 40))


@cache
def race_upper():
    return race(RACE_Z, RACE_TOP)


@cache
def roller():
    """One roller, standing on its end; every second one leans the other way in the race."""
    return (cylinder("z", (0, 0, 0), ROLLER, ROLLER_LENGTH)
            .faces("<Z or >Z").chamfer(ROLLER_CHAMFER))


@cache
def bolt():
    """Printed race bolt on the z axis at its height in the assembly."""
    bottom = RACE_TOP - BOLT_LENGTH
    # Same phase as the thread in the base, which starts at z = FLOOR.
    thread = (rope(THREAD_RADIUS, BOLT_LENGTH + 1, 1)
              .rotate((0, 0, 0), (0, 0, 1), 360 * (bottom - FLOOR) / THREAD_PITCH)
              .translate((0, 0, bottom)))
    head = (cq.Workplane("XY", origin=(0, 0, RACE_TOP))
            .polygon(6, BOLT_HEAD[0] / math.cos(math.pi / 6)).extrude(BOLT_HEAD[1]))
    return thread.union(head).intersect(box((-BOLT_CUT, 20), (-20, 20), (0, 99)))


def sector(r0, r1, a0, a1, z0, z1):
    """Annular sector between the radii and angles (degrees)."""
    points = [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a)))
              for r, angles in ((r1, (a0, (a0 + a1) / 2, a1)), (r0, (a1, (a0 + a1) / 2, a0)))
              for a in angles]
    return (cq.Workplane("XY", origin=(0, 0, z0)).moveTo(*points[0])
            .threePointArc(points[1], points[2]).lineTo(*points[3])
            .threePointArc(points[4], points[5]).close().extrude(z1 - z0))


@cache
def turntable():
    """Inner race, carried by the rollers and turned by the motor through flexible arms."""
    body = cylinder("z", (0, 0, RIM_BOTTOM), 2 * RIM_RADIUS, TABLE_TOP - RIM_BOTTOM)
    body = body.union(cylinder("z", (0, 0, SKIRT_BOTTOM), 2 * (ROLLER_CIRCLE - RACE_GAP),
                               RIM_BOTTOM - SKIRT_BOTTOM + 1))
    body = body.cut(cylinder("z", (0, 0, 0), 2 * SKIRT_BORE, 99)).cut(groove())
    hub = cylinder("z", (0, 0, CAP_TOP), 2 * HUB_RADIUS, OFFICIAL_FLANGE)
    hub = hub.cut(cylinder("z", (0, 0, 0), 9, 99))
    z = (TABLE_TOP - ARM_THICKNESS, TABLE_TOP)
    inner, outer = ARM_RADII
    for index in range(ARM_COUNT):
        start = 360 / ARM_COUNT * index
        hub = hub.union(sector(inner, outer, start, start + ARM_ANGLE, *z))
        hub = hub.union(sector(HUB_RADIUS - 1, inner + 1, start, start + 14, *z))
        hub = hub.union(sector(outer - 1, SKIRT_BORE + 1, start + ARM_ANGLE - 12,
                               start + ARM_ANGLE, *z))
    body = body.union(hub)
    offset = CAP_SCREW_CIRCLE / 2 / math.sqrt(2)
    for sx in (-1, 1):
        for sy in (-1, 1):
            body = body.cut(countersunk(sx * offset, sy * offset, TABLE_TOP, 9))
            x, y = sx * YOKE_SCREWS[0], sy * YOKE_SCREWS[1]
            body = body.cut(cylinder("z", (x, y, YOKE_NUT_FLOOR - 2), SCREW_CLEARANCE, 20))
            slot = box((-NUT_FLATS / math.sqrt(3), 12), (-NUT_FLATS / 2, NUT_FLATS / 2),
                       (YOKE_NUT_FLOOR, YOKE_NUT_FLOOR + NUT_SLOT))
            angle = math.degrees(math.atan2(y, x))
            body = body.cut(slot.rotate((0, 0, 0), (0, 0, 1), angle).translate((x, y, 0)))
    return body


def gusset(x0, x1, z0, z1, y):
    """Triangle in the x-z plane with the right angle at (x0, z0)."""
    return (cq.Workplane("XZ", origin=(0, y[1], 0)).polyline([(x0, z0), (x1, z0), (x0, z1)])
            .close().extrude(y[1] - y[0]))


def ear_x():
    return JOURNAL_END + SERVO_HEIGHT - SERVO_EAR


def ear_heights():
    middle = SERVO_LENGTH / 2 - SERVO_SHAFT_END
    return (AXIS_Z + middle - SERVO_EAR_PITCH / 2, AXIS_Z + middle + SERVO_EAR_PITCH / 2)


@cache
def yoke():
    top, back = BEAM_Z + BEAM_THICKNESS, YOKE_BACK
    foot = TABLE_TOP + YOKE_FLANGE
    flange = (cylinder("z", (0, 0, TABLE_TOP), 2 * RIM_RADIUS, YOKE_FLANGE)
              .intersect(box((-28, 28), (-back, back), (0, 99))))
    neck = box((-NECK_X, NECK_X), (NECK_FRONT, back), (TABLE_TOP, top)).edges("|Z").chamfer(4)
    inner = ((NECK_WALL - NECK_X, NECK_X - NECK_WALL), (NECK_FRONT + NECK_WALL, back - NECK_WALL))
    hollow = box(*inner, (TABLE_TOP - 1, top + 1))
    idle_in, idle_out = EAR_OUT + PIVOT_GAP, EAR_OUT + PIVOT_GAP + IDLE_POST
    rib_out = idle_out + 5
    post = (ear_x() - 6, ear_x() + 6)
    beam = box((-rib_out, post[1]), (BEAM_FRONT, back), (BEAM_Z, top))
    # Idle side: plate for the pivot bolt with a rib behind the bolt head.
    idle = (box((-idle_out, -idle_in), (0, back), (BEAM_Z, AXIS_Z + 8))
            .union(cylinder("x", (-idle_out, 0, AXIS_Z), 16, IDLE_POST))
            .union(box((-rib_out, -idle_in), (10, back), (BEAM_Z, AXIS_Z + 8))))
    # Servo side: saddle plate and servo post, tied by a web at the back.
    radius = JOURNAL_RADIUS + SADDLE_FIT
    saddle = (box(SADDLE, (BEAM_FRONT, back), (BEAM_Z, AXIS_Z))
              .union(box(SADDLE, (-radius / math.sqrt(2), back), (AXIS_Z - 26, AXIS_Z)))
              .cut(cylinder("x", (SADDLE[0] - 1, 0, AXIS_Z), 2 * radius, 9)))
    servo_post = box(post, (SERVO_SHAFT_BACK, back), (BEAM_Z, ear_heights()[1] + 6))
    web = box((SADDLE[0], post[1]), (WEB_FRONT, back), (BEAM_Z, AXIS_Z - 12))
    body = union([neck.cut(hollow), beam.cut(hollow), idle, saddle, servo_post, web,
                  gusset(SADDLE[0], SADDLE[0] - 16, top, top + 24, (BEAM_FRONT, back)),
                  gusset(-idle_in, -idle_in + 16, top, top + 24, (BEAM_FRONT, back)),
                  gusset(NECK_X, NECK_X + 12, BEAM_Z, BEAM_Z - 12, (BEAM_FRONT, back)),
                  gusset(-NECK_X, -NECK_X - 12, BEAM_Z, BEAM_Z - 12, (BEAM_FRONT, back)),
                  flange.cut(cylinder("z", (0, 0, 0), 28, 99))])
    # Room for the flexible arms and the screw heads of the motor.
    body = body.cut(cylinder("z", (0, 0, TABLE_TOP - 1), 2 * SKIRT_BORE + 1, 2.2))
    for x in (-YOKE_SCREWS[0], YOKE_SCREWS[0]):
        for y in (-YOKE_SCREWS[1], YOKE_SCREWS[1]):
            body = body.cut(countersunk(x, y, foot, 9))
            body = body.cut(cylinder("z", (x, y, foot), CSK_HEAD + 0.6, 24))
    for z in ear_heights():
        body = body.cut(cylinder("y", (ear_x(), 0, z), PIN_HOLE, 30))
        body = body.cut(cylinder("y", (ear_x(), SERVO_SHAFT_BACK - 1, z), PIN_COLLAR[0],
                                 PIN_COLLAR[1] + 1))
    body = body.cut(cylinder("x", (-idle_out - 1, 0, AXIS_Z), SCREW_CLEARANCE, 12))
    body = body.cut(cq.Workplane("YZ", origin=(-idle_in - 2.6, 0, AXIS_Z))
                    .polygon(6, NUT_FLATS / math.cos(math.pi / 6)).extrude(5))
    body = body.cut(cable_windows("y", (0, back), (NECK_WINDOW, NECK_WINDOW + 8)))
    body = body.cut(cable_windows("y", (77.5, back), (122, 130)))
    return body.cut(union([box((x, x + 4), (8, 17), (0, 99)) for x in (50, 58)]))


@cache
def frame():
    """Tilting frame, relative to the tilt axis."""
    y0, y1 = FRAME_BACK
    body = box((-EAR_OUT, EAR_OUT), (y0, y1), (-FRAME_HALF, FRAME_HALF))
    wide, narrow = JAW_HALF + TAB + SLIDE_FIT, JAW_HALF + SLIDE_FIT
    rail = [(17, narrow), (y0 - 3.8 - TAB, narrow), (y0 - 3.8, wide), (y0, wide),
            (y0, FRAME_HALF), (17, FRAME_HALF)]
    for side in (-1, 1):
        body = body.union(cq.Workplane("YZ", origin=(-EAR_OUT, 0, 0))
                          .polyline([(y, side * z) for y, z in rail]).close()
                          .extrude(2 * EAR_OUT))
    body = body.cut(box((-9, 9), (0, y0), (-30, 30)))              # room to turn the knob
    for side in (-1, 1):
        notch = sorted((side * NOTCH[0], side * NOTCH[1]))
        body = body.cut(box(notch, (0, y0), (-wide, wide)))
        wall = sorted((side * 5.0, side * 9.0))
        support = box(wall, (13, y0), (-9, 9))
        slot = 2 * (THREAD_RADIUS + THREAD_OFFSET) + 0.6
        support = support.cut(cylinder("x", (wall[0] - 1, SCREW_Y, 0), slot, 9))
        support = support.cut(box((wall[0] - 1, wall[1] + 1), (0, SCREW_Y), (-slot / 2, slot / 2)))
        body = body.union(support)
        inner, outer = sorted((side * EAR_IN, side * EAR_OUT))
        ear = (cylinder("x", (inner, 0, 0), 26, outer - inner)
               .union(box((inner, outer), (0, y1), (-13, 13))))
        body = body.union(ear)
    # Journal that rests in the saddle; trimmed at 45 degrees where it overhangs the bed.
    journal = cylinder("x", (EAR_OUT - 1, 0, 0), 2 * JOURNAL_RADIUS, JOURNAL_END - EAR_OUT + 1)
    trim = (cq.Workplane("XY", origin=(0, 0, -20))
            .polyline([(EAR_OUT, 16), (EAR_OUT + 6, 10), (EAR_OUT + 6, 20), (EAR_OUT, 20)])
            .close().extrude(40))
    body = body.union(journal.cut(trim))
    for y, z in ((WHEEL_HOLES, 0), (-WHEEL_HOLES, 0), (0, WHEEL_HOLES), (0, -WHEEL_HOLES)):
        body = body.cut(cylinder("x", (EAR_IN - 1, y, z), PIN_HOLE, 20))
        body = body.cut(cylinder("x", (JOURNAL_END - PIN_COLLAR[1], y, z), PIN_COLLAR[0], 2))
    body = body.cut(cylinder("x", (EAR_IN - 1, 0, 0), 7.5, 20))
    body = body.cut(cylinder("x", (-EAR_OUT - 1, 0, 0), 3.3, 10))
    window = 6.0
    return body.cut(box((-window, window), (y0 - 1, y1 + 1), (-13, 13)))


def rope(radius, length, hand):
    """Rounded single-start thread: an offset circle twisted around the axis z."""
    turns = 360.0 * length / THREAD_PITCH * hand
    # moveTo keeps the twist centred on the axis; center() would move the axis too.
    return (cq.Workplane("XY").moveTo(THREAD_OFFSET, 0).circle(radius)
            .twistExtrude(length, turns))


def threaded_half(side, radius, start, end):
    """Thread along x between |x| = start and end; right hand on +x, left hand on -x.

    The angle is tied to x, so screw and jaw stay in phase in the assembly.
    """
    hand = side
    shape = rope(radius, end - start, hand).rotate((0, 0, 0), (0, 0, 1),
                                                   360.0 * start / THREAD_PITCH * hand)
    shape = shape.translate((0, 0, start))
    return shape.rotate((0, 0, 0), (0, 1, 0), 90 * side)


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
    back = FRAME_BACK[0] - SLIDE_FIT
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
    # Thread cut in phase with the screw at the assembly position.
    start = APEX_ASSEMBLY - JAW_INNER - 1
    thread = (threaded_half(side, THREAD_RADIUS + THREAD_FIT, start, start + 20)
              .translate((-side * APEX_ASSEMBLY, SCREW_Y, 0)))
    return body.cut(thread)


# Print orientation ------------------------------------------------------------

def on_bed(shape):
    low = shape.val().BoundingBox()
    return shape.translate((-(low.xmin + low.xmax) / 2, -(low.ymin + low.ymax) / 2, -low.zmin))


def printed_parts():
    def back_down(shape):
        return on_bed(shape.rotate((0, 0, 0), (1, 0, 0), -90))
    return {
        "base": on_bed(base()),
        "race-lower": on_bed(race_lower()),
        "race-upper": on_bed(race_upper().rotate((0, 0, 0), (1, 0, 0), 180)),
        "roller": on_bed(roller()),
        "bolt": on_bed(bolt().rotate((0, 0, 0), (0, 1, 0), -90)),
        "turntable": on_bed(turntable().rotate((0, 0, 0), (1, 0, 0), 180)),
        "yoke": back_down(yoke()),
        "frame": back_down(frame()),
        "screw": on_bed(screw()),
        "knob": on_bed(knob().rotate((0, 0, 0), (0, 1, 0), 90)),
        "jaw-right": on_bed(jaw(1).rotate((0, 0, 0), (0, 1, 0), 90)),
        "jaw-left": on_bed(jaw(-1).rotate((0, 0, 0), (0, 1, 0), -90)),
    }


def finish(name, workplane):
    shape = workplane.val() if len(workplane.vals()) == 1 else workplane.combine().val()
    if not shape.isValid() or len(shape.Solids()) != 1:
        raise ValueError(f"{name} is not a valid single solid")
    return shape


def overhang_area(shape, limit_deg=45.0):
    """Area (mm^2) of downward faces beyond limit_deg from vertical, off the bed."""
    vertices, triangles = shape.tessellate(0.05, 0.2)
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
        overhang = overhang_area(shape)
        parts[name] = {
            "size_mm": [round(v, 1) for v in (size.xlen, size.ylen, size.zlen)],
            "volume_cm3": round(shape.Volume() / 1000, 1),
            "overhang_beyond_45deg_mm2": int(round(overhang, -1)),
        }
        threaded = name in ("base", "bolt", "screw", "jaw-left", "jaw-right")   # keeps these files small
        cq.exporters.export(cq.Workplane().add(shape), str(DIRECTORY / f"{name}.stl"),
                            tolerance=0.05 if threaded else 0.03,
                            angularTolerance=0.4 if threaded else 0.15)
        print(name, parts[name], flush=True)
    report = {"parts": parts, **check.assembly_report()}
    (DIRECTORY / "validation.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
