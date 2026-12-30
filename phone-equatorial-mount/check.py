"""Assembly checks for the equatorial mount; called by generate.py, offline.

Devices are envelopes built from the dimensions in the official drawings. Where
a part turns through a full range, both sides are projected to (distance from
the axis, position along the axis); the distance there is a lower bound for any
angle, so no angle has to be sampled.
"""

from functools import cache
import math

import cadquery as cq
import numpy as np

import generate as g


PLA = 1.24                     # g/cm3
GRAVITY = 9.81
PHONE_MASS = 300.0             # g, design value including a case
STACK_MASS = 78.2 + 27.8       # g, CoreS3 with Base DIN, PwrCAN
SOLID_SHARE = 0.55             # printed mass over solid mass for the moving parts

# Drive. The motor torque at 12 V is not specified; the rating is for 16 V.
MOTOR_TORQUE = 0.065           # N m
SUPPLY_FACTOR = 0.75           # assumed for 12 V
GEAR_FRICTION = 0.25           # assumed, dry printed gears
JOURNAL_FRICTION = 0.30        # assumed
SAFETY = 2.0

# Structure, assumptions on the low side for printed walls.
MODULUS = 2000.0               # MPa
SHEAR = 750.0
ALLOWED_STRESS = 10.0
MAX_BEND = 0.25                # degrees at the phone, any gravity direction

HOUR_ANGLES = 60.0             # degrees each way that must be free at every latitude
GROUND_CLEARANCE = 3.0
MIN_CLEARANCE = 1.0
MIN_TIP_ANGLE = 12.0
XT30_CABLE = 100.0             # mm, the cable that comes with the motor
LATITUDES = (g.LATITUDES[0], 35.0, g.LATITUDES[1])


# Helpers ---------------------------------------------------------------------------

def overlap(a, b):
    """Common volume in mm^3."""
    return round(sum(s.Volume() for s in a.intersect(b).vals() if hasattr(s, "Volume")), 2)


def compound(shapes):
    return cq.Workplane().add(cq.Compound.makeCompound([g.shape_of(s) for s in shapes]))


def points(workplane, step=1.5):
    """Points on the surface about one step apart."""
    vertices, triangles = g.shape_of(workplane).tessellate(0.15, 0.35)
    corners = np.array([v.toTuple() for v in vertices])[np.array(triangles)]
    result = [corners.reshape(-1, 3)]
    longest = np.max([np.linalg.norm(corners[:, i] - corners[:, i - 1], axis=1) for i in range(3)], axis=0)
    counts = np.ceil(longest / step).astype(int)
    for count in np.unique(counts[counts > 1]):
        i, j = np.meshgrid(np.arange(count + 1), np.arange(count + 1))
        keep = i + j <= count
        u, v = (i[keep] / count)[None, :, None], (j[keep] / count)[None, :, None]
        a, b, c = (corners[counts == count][:, k][:, None, :] for k in range(3))
        result.append((a + u * (b - a) + v * (c - a)).reshape(-1, 3))
    return np.concatenate(result)


def swept(cloud, axis):
    """(radius, position along the axis), thinned to a 0.25 mm grid."""
    radial = np.hypot(*(cloud[:, k] for k in range(3) if k != axis))
    return np.unique(np.round(np.stack([radial, cloud[:, axis]], axis=1) * 4), axis=0) / 4


def gap(first, second, cell=3.0):
    """Smallest distance between two point sets in the swept plane."""
    def cells(values):
        return np.unique(np.round(values / cell), axis=0, return_inverse=True)

    def distances(a, b):
        return np.sqrt(((a[:, None, :] - b[None, :, :]) ** 2).sum(axis=2))
    (cells_a, index_a), (cells_b, index_b) = cells(first), cells(second)
    coarse = distances(cells_a * cell, cells_b * cell)
    near = coarse <= coarse.min() + 2 * math.sqrt(2) * cell
    kept_a = first[near.any(axis=1)[index_a.ravel()]]
    kept_b = second[near.any(axis=0)[index_b.ravel()]]
    return round(min(float(distances(kept_a[i:i + 256], kept_b).min())
                     for i in range(0, len(kept_a), 256)), 1)


# Envelopes -------------------------------------------------------------------------

def motor(name):
    """Body and rotor in the drive frame."""
    plane, face = g.corner_plane(name), g.COUPLER_FACE
    y, z, half = -g.CENTRE, g.WHEEL_Z, g.MOTOR_BODY / 2
    bottom = plane - g.MOTOR_CORNER
    body = g.box((bottom, plane), (y - half, y + half), (z - half, z + half)).edges("|X").fillet(5)
    body = body.union(g.cylinder("x", (plane, y, z), 40, 3.2))
    body = body.union(g.cylinder("x", (plane + 3.2, y, z), g.MOTOR_ROTOR, 14.8))
    if face - bottom > 30.5:
        body = body.union(g.cylinder("x", (bottom + 30, y, z), 40, 10))
    return body


def plug(name):
    """Power plug on the side away from the output; the size is an estimate."""
    bottom = g.corner_plane(name) - g.MOTOR_CORNER
    y, z = -g.CENTRE, g.WHEEL_Z - g.MOTOR_BODY / 2
    return g.box((bottom + 1.5, bottom + 11.5), (y - 8, y + 8), (z - 22, z + 1))


def drive_worm():
    return g.worm().translate((0, -g.CENTRE, g.WHEEL_Z))


@cache
def bolt():
    """Envelope of the printed bolt: the thread's outer cylinder and the head's corners."""
    head = 2 * g.BOLT_HEAD / math.sqrt(3)
    return g.cylinder("z", (0, 0, -g.BOLT_LENGTH), g.BOLT_MAJOR, g.BOLT_LENGTH + 1).union(
        g.cylinder("z", (0, 0, 0), head, g.BOLT_HEIGHT))


def bolts(places):
    """Printed bolts: (seat, direction from the head to the tip)."""
    result = []
    for seat, tip in places:
        side = (1, 0, 0) if abs(tip[0]) < 0.5 else (0, 1, 0)
        result.append(g.place(bolt(), seat, side, tuple(-t for t in tip)))
    return compound(result)


def drive_parts(name):
    """Everything on one head except the shaft, drive frame, the carrier in the middle of its range."""
    axis = (0, -g.CENTRE, g.WHEEL_Z)
    rear = g.corner_plane(name) - g.MOTOR_CORNER
    # The bushing is turned so that its bore lies beside the cam's centre.
    stop = (g.bushing().rotate((0, 0, 0), (0, 0, 1), -90)
            .translate((-g.BUSHING[1], g.BUSHING_Y, g.FACE_Z)))
    seat = g.FACE_Z - g.BUSHING[2] - 5
    return {
        "carrier": g.carrier(name), "cap": g.bearing_cap(), "worm": drive_worm(),
        "coupler": g.coupler(name).translate((g.COUPLER_FACE, *axis[1:])),
        "motor": motor(name), "plug": plug(name), "bushing": stop,
        "clamp": g.motor_clamp().translate((rear, *axis[1:])),
        "bolts": bolts([((x, g.CAP_EAR, z), (0, -1, 0)) for x, z in g.CAP_BOLTS]
                       + [((x, y, g.RAIL[1]), (0, 0, 1)) for x, y in g.CARRIER_BOLTS]
                       + [((0, g.BUSHING_Y, seat), (0, 0, 1))]),
    }


def phone(width, thickness, length):
    return g.box((-width / 2, width / 2), (-thickness / 2, thickness / 2), (-length / 2, length / 2))


# Corners and middle of the travel of CoreS3: (north, up).
TRAVEL = [(0, 0)] + [(y, z) for y in (-g.STAND_RANGE, g.STAND_RANGE) for z in (-g.HOLDER_RANGE, g.HOLDER_RANGE)]


def stack(y=0.0, z=0.0):
    half = g.STACK_WIDTH / 2
    return g.stack_frame(g.box((-half, half), (0, g.STACK_DEPTH), (0, g.STACK_WIDTH)), y, z)


def control(y=0.0, z=0.0):
    """CoreS3 with its holder, the stand and their bolts at a position of the travel."""
    centre, screen, bottom = g.f.holder_frame()
    wall = g.STAND_Y + g.STAND_WALL + y
    places = [((g.STACK_X + dx, wall, bottom + g.HOLDER_BOLT + z), (0, -1, 0)) for dx in g.STAND_BOLTS]
    places += [((g.STACK_X + dx, g.STAND_FOOT_Y, g.STAND_TOP + g.STAND_FOOT_T), (0, 0, -1)) for dx in g.STAND_BOLTS]
    return {"CoreS3": stack(y, z), "core-stand": g.core_stand().translate((0, y, 0)),
            "core-holder": g.core_holder().translate((0, y, z)), "stand bolts": bolts(places)}


# Free space for plugs: DC jack and RS485 terminal on the west side, XT30 on top. The plugs'
# sizes are estimates; the length includes 25 mm for the bend of the cable.
PLUG_ROOM = {"west plugs": ((-27.0 - 55.0, -27.0), (15.5, 28.7), (4.0, 50.0)),
             "XT30 plug": ((-20.0, 2.0), (15.5, 28.7), (54.0, 54.0 + 25.0)),
             # CoreS3 goes in from the south, lifted over the lip of its holder.
             "way of CoreS3": ((-27.0, 27.0), (-80.0, 44.7), (10.0, 54.0 + 11.0))}


def plug_room(name, y=0.0, z=0.0):
    return g.stack_frame(g.box(*PLUG_ROOM[name]), y, z)


def screw_angle(apex):
    """Rotation of the clamp screw about +x (degrees) that moves both jaws to apex."""
    return -360.0 * (apex - g.APEX_ASSEMBLY) / g.THREAD_PITCH


def cradle_parts(width=78.0, thickness=9.0, length=163.0):
    """Tilting parts in the cradle frame."""
    apex = (width + thickness) / 2
    end = g.ledge().translate((0, 0, length / 2))
    pin = g.place(bolt(), (0, g.SPINE[1], length / 2 - g.LEDGE_FOOT / 2), (1, 0, 0), (0, 1, 0))
    return {
        "cradle": g.cradle(),
        "jaw-right": g.jaw(1, apex), "jaw-left": g.jaw(-1, apex),
        "screw": (g.screw().rotate((0, 0, 0), (1, 0, 0), screw_angle(apex))
                  .translate((0, g.SCREW_Y, 0))),
        "knob": g.knob().translate((0, g.SCREW_Y, 0)),
        "ledges": compound([end, end.rotate((0, 0, 0), (0, 1, 0), 180)]),
        "ledge bolts": compound([pin, pin.rotate((0, 0, 0), (0, 1, 0), 180)]),
        "phone": phone(width, thickness, length),
    }


def arm_bolts():
    return compound([g.place(bolt(), (g.DEC_X - z, -x, g.AXIAL_PLAY + g.ARM_RECESS), (1, 0, 0),
                             (0, 0, -1)) for x, z in g.ARM_BOLTS])


def scene(**size):
    """Parts by group, polar frame, hour angle and declination 0."""
    fixed = {"polar-head": g.polar_head()}
    fixed.update({f"polar {n}": p for n, p in drive_parts("rollercan-lite").items()})
    turning = {"polar spindle": g.spindle(), "arm": g.arm(), "arm bolts": arm_bolts(),
               "dec-head": g.dec_place(g.dec_head())}
    turning.update({f"dec {n}": g.dec_place(p) for n, p in drive_parts("roller485").items()})
    pointing = {name: g.cradle_place(part) for name, part in cradle_parts(**size).items()}
    # The tenon's flats follow the cradle, a quarter turn from the drive frame.
    pointing["dec spindle"] = g.dec_place(g.spindle().rotate((0, 0, 0), (0, 0, 1), 90))
    return {"fixed": fixed, "turning": turning, "pointing": pointing}


# Gear mesh -------------------------------------------------------------------------

TOOTH = (np.linspace(g.WHEEL_RADIUS - 2 * g.MODULE, g.WHEEL_RADIUS + 1.5 * g.MODULE, 200),)
TOOTH += (np.array([g.tooth_half_angle(r) for r in TOOTH[0]]),)


def mesh(worm_cloud, turn, wheel_turn, shift=0.0):
    """Smallest gap on both flanks between the worm and the wheel, mm.

    worm_cloud: vertices of the worm on its own axis. The distance to the tooth
    is measured along the wheel's circumference.
    """
    cos, sin = math.cos(math.radians(turn)), math.sin(math.radians(turn))
    x, y, z = worm_cloud.T
    y, z = y * cos - z * sin - g.CENTRE - shift, y * sin + z * cos
    keep = (np.abs(z) < g.WHEEL_WIDTH / 2) & (y > -g.CENTRE)
    x, y, z = x[keep], y[keep], z[keep]
    radius = np.hypot(x, y)
    outer = g.WHEEL_RADIUS + g.ADDENDUM
    inside = radius < outer
    x, y, z, radius = x[inside], y[inside], z[inside], radius[inside]
    pitch = 2 * math.pi / g.TEETH
    angle = np.arctan2(y, x) + math.pi / 2 - np.radians(wheel_turn + g.WHEEL_TWIST * z)
    # Angle from the middle of the nearest gap; teeth start at half a pitch.
    angle = (angle + pitch / 2) % pitch - pitch / 2
    half = np.interp(radius, *TOOTH)
    free = pitch / 2 - half
    bottom = float((radius - (g.WHEEL_RADIUS - g.DEDENDUM)).min())
    return (float((radius * (free - angle)).min()), float((radius * (free + angle)).min()), bottom)


def mesh_report(shift=0.0):
    """Mesh through one turn of the worm, the wheel following at 1:60; shift moves the worm away."""
    vertices = g.shape_of(g.worm()).tessellate(0.08, 0.25)[0]
    cloud = np.array([v.toTuple() for v in vertices])
    # Only the thread: the shoulders at its ends stay outside the wheel.
    cloud = cloud[(np.abs(cloud[:, 0]) < g.WORM_HALF - 2.0) & (np.hypot(cloud[:, 1], cloud[:, 2]) > 5.8)]
    states = [mesh(cloud, turn, -turn / g.TEETH, shift) for turn in range(0, 360, 30)]
    left, right, bottom = (min(s[k] for s in states) for k in range(3))
    play = min(s[0] + s[1] for s in states)
    return {"flank_gap_mm": [round(left, 2), round(right, 2)], "tip_gap_mm": round(bottom, 2),
            "backlash_deg": round(math.degrees(play / g.WHEEL_RADIUS), 2)}


def mesh_range():
    """Nominal mesh and the ends of the adjustment, with the error that the closest position takes up."""
    report = {"nominal": mesh_report(), "carrier 0.15 mm closer": mesh_report(-0.15),
              "carrier 0.8 mm away": mesh_report(g.CENTRE_RANGE)}
    return report


def drive_numbers():
    lead = math.radians(g.LEAD_ANGLE)
    normal = math.cos(math.radians(g.PRESSURE_ANGLE))
    friction = math.atan(GEAR_FRICTION / normal)
    efficiency = math.tan(lead) / math.tan(lead + friction)
    torque = MOTOR_TORQUE * SUPPLY_FACTOR * g.TEETH * efficiency
    return {"ratio": g.TEETH, "lead_angle_deg": round(g.LEAD_ANGLE, 2),
            "efficiency": round(efficiency, 2), "output_torque_Nm": round(torque, 2),
            "self_locking_above_friction": round(math.tan(lead) * normal, 2),
            "worm_rpm_at_sidereal_rate": round(g.TEETH * 360.9856 / 360 / 1440, 4),
            "command_step_deg": round(0.01 / g.TEETH, 5)}


# Loads -----------------------------------------------------------------------------

MEASURED = {}


def mass_items(parts):
    """(mass in g, centre) of a group in the polar frame."""
    result = []
    for name, part in parts.items():
        if id(part) in MEASURED:
            result.append(MEASURED[id(part)][1])
            continue
        if name.endswith("plug"):
            continue
        shape = g.shape_of(part)
        center = np.array(cq.Shape.centerOfMass(shape).toTuple())
        if name == "phone":
            mass = PHONE_MASS
        elif name.endswith("motor"):
            mass = g.MOTORS["roller485" if name.startswith("dec") else "rollercan-lite"]["mass"]
        else:
            mass = shape.Volume() / 1000 * PLA * SOLID_SHARE
        MEASURED[id(part)] = (part, (mass, center))     # keeps the part, so the id stays unique
        result.append((mass, center))
    return result


def total(items):
    mass = sum(m for m, _ in items)
    return mass, sum(m * c for m, c in items) / mass


def loads(parts, torque):
    """Worst torque on both axes over all pointings, with and without a phone."""
    report = {}
    turning = mass_items(parts["turning"])
    for label in ("with_phone", "without_phone"):
        group = {k: v for k, v in parts["pointing"].items() if k != "phone" or label == "with_phone"}
        tilt_mass, tilt_center = total(mass_items(group))
        arm_y, arm_z = tilt_center[1], tilt_center[2] - g.DEC_Z
        dec = tilt_mass * math.hypot(arm_y, arm_z) * GRAVITY / 1e6
        polar = 0.0
        turn_mass, turn_center = total(turning)
        for angle in range(-40, 91, 10):
            a = math.radians(-angle)
            y = arm_y * math.cos(a) - arm_z * math.sin(a)
            x = (turn_mass * turn_center[0] + tilt_mass * tilt_center[0])
            polar = max(polar, math.hypot(x, turn_mass * turn_center[1] + tilt_mass * y) * GRAVITY / 1e6)
        # The polar shaft lies flattest at the lowest latitude.
        polar *= math.cos(math.radians(g.LATITUDES[0]))
        weight = (turn_mass + tilt_mass) * GRAVITY / 1000
        journal = JOURNAL_FRICTION * g.SHAFT / 2 / 1000
        # Overhung load: both ends of the journal react to the moment.
        reach = abs((turn_mass * turn_center[2] + tilt_mass * tilt_center[2]) / (turn_mass + tilt_mass))
        polar += journal * weight * (1 + 2 * reach / g.BEARING)
        overhang = abs(tilt_center[0] - g.DEC_X)
        dec += journal * tilt_mass * GRAVITY / 1000 * (1 + 2 * overhang / g.BEARING)
        report[label] = {"polar_torque_Nm": round(polar, 2), "dec_torque_Nm": round(dec, 2),
                         "polar_safety": round(torque / polar, 1), "dec_safety": round(torque / dec, 1),
                         "turning_mass_g": round(turn_mass + tilt_mass)}
    return report


def tipping(parts):
    """Smallest tilt of the table that turns the stand over."""
    fixed = mass_items(parts["fixed"])
    turning, pointing = mass_items(parts["turning"]), mass_items(parts["pointing"])
    base = g.shape_of(g.base())
    ground = [(base.Volume() / 1000 * PLA * 0.35, np.array(cq.Shape.centerOfMass(base).toTuple())),
              (STACK_MASS, np.array(cq.Shape.centerOfMass(g.shape_of(stack())).toTuple()))]
    for part in (g.core_stand(), g.core_holder()):
        shape = g.shape_of(part)
        ground.append((shape.Volume() / 1000 * PLA * 0.35, np.array(cq.Shape.centerOfMass(shape).toTuple())))
    worst = 90.0
    for latitude in LATITUDES:
        tilt = math.radians(latitude - 90)
        for hour in range(-90, 91, 15):
            h = math.radians(-hour)
            moved = [(m, np.array([c[0] * math.cos(h) - c[1] * math.sin(h),
                                   c[0] * math.sin(h) + c[1] * math.cos(h), c[2]]))
                     for m, c in turning + pointing] + fixed
            world = []
            for m, c in moved:
                y, z = c[1] - g.HINGE[0], c[2] - g.HINGE[1]
                world.append((m, np.array([c[0], y * math.cos(tilt) - z * math.sin(tilt),
                                           y * math.sin(tilt) + z * math.cos(tilt) + g.HINGE_Z])))
            mass, center = total(world + ground)
            margin = min(g.PLATE_X - abs(center[0]), center[1] - g.PLATE_Y[0], g.PLATE_Y[1] - center[1])
            worst = min(worst, math.degrees(math.atan2(margin, center[2])))
    return {"total_mass_g": round(mass), "min_tip_angle_deg": round(worst, 1)}


# Structure -------------------------------------------------------------------------

def beam_matrix(length, area, inertia_y, inertia_z, torsion):
    """Stiffness of a straight beam element along its local x axis (12 x 12)."""
    matrix = np.zeros((12, 12))

    def add(indices, block):
        matrix[np.ix_(indices, indices)] += block
    pair = np.array([[1, -1], [-1, 1]])
    add([0, 6], MODULUS * area / length * pair)
    add([3, 9], SHEAR * torsion / length * pair)
    l1, l2 = 6 * length, length ** 2
    bend = np.array([[12, l1, -12, l1], [l1, 4 * l2, -l1, 2 * l2],
                     [-12, -l1, 12, -l1], [l1, 2 * l2, -l1, 4 * l2]]) * MODULUS / length ** 3
    add([1, 5, 7, 11], bend * inertia_z)
    flip = np.diag([1, -1, 1, -1])
    add([2, 4, 8, 10], flip @ bend @ flip * inertia_y)
    return matrix


def solve_frame(nodes, beams, fixed, loads_at):
    """Linear beam model. beams: (node, node, depth y', width z', local y' axis).

    Returns displacements and rotations per node and the largest stress.
    """
    count = 6 * len(nodes)
    stiffness, force = np.zeros((count, count)), np.zeros(count)
    stored = []
    for a, b, depth, width, side in beams:
        along = np.array(nodes[b], float) - np.array(nodes[a], float)
        length = float(np.linalg.norm(along))
        x, y = along / length, np.array(side, float)
        rotation = np.zeros((12, 12))
        for k in range(4):
            rotation[3 * k:3 * k + 3, 3 * k:3 * k + 3] = [x, y, np.cross(x, y)]
        long, short = max(depth, width), min(depth, width)
        torsion = long * short ** 3 * (1 / 3 - 0.21 * short / long)
        local = beam_matrix(length, depth * width, depth * width ** 3 / 12,
                            width * depth ** 3 / 12, torsion)
        index = [6 * a + k for k in range(6)] + [6 * b + k for k in range(6)]
        stiffness[np.ix_(index, index)] += rotation.T @ local @ rotation
        stored.append((index, local @ rotation, depth, width))
    for node, vector in loads_at.items():
        force[6 * node:6 * node + 3] += vector
    free = [k for k in range(count) if k // 6 not in fixed]
    moved = np.zeros(count)
    moved[free] = np.linalg.solve(stiffness[np.ix_(free, free)], force[free])
    stress = 0.0
    for index, local, depth, width in stored:
        end = local @ moved[index]
        for k in (0, 6):
            stress = max(stress, abs(end[k]) / (depth * width)
                         + 6 * abs(end[k + 5]) / (width * depth ** 2)
                         + 6 * abs(end[k + 4]) / (depth * width ** 2))
    moved = moved.reshape(-1, 6)
    return moved[:, :3], moved[:, 3:], stress


def structure(parts):
    """Polar shaft, arm, declination column and shaft, spine under gravity from any side.

    Sections leave out the openings' ribs and all fillets. Joints and journals are taken as rigid.
    """
    y, z = (0, 1, 0), (0, 0, 1)
    top = g.ARM_THICKNESS / 2
    column = g.DEC_X - g.FACE_Z / 2
    nodes = [(0, 0, -g.BEARING / 2), (0, 0, top), (column, 0, top), (column, 0, g.DEC_Z),
             (g.DEC_X, 0, g.DEC_Z), (g.PHONE_X, 0, g.DEC_Z)]
    square = g.SHAFT * (3 * math.pi / 16) ** 0.25      # same bending stiffness as the shaft
    wall = ((2 * g.COLUMN_X) ** 3 - 28 ** 3) ** (1 / 3)  # column with its window
    beams = [(0, 1, square, square, y), (1, 2, 42, g.ARM_THICKNESS, y),
             (2, 3, wall, -g.FACE_Z, y), (3, 4, square, square, y),
             (4, 5, 2 * g.SPINE_HALF - g.BOLT_HOLE, g.SPINE[1] - g.SPINE[0], y)]
    tilt_mass = total(mass_items(parts["pointing"]))[0] / 1000
    head = {k: v for k, v in parts["turning"].items() if k.startswith("dec")}
    head_mass = total(mass_items(head))[0] / 1000
    result = {}
    for name, direction in (("across", (0, 1, 0)), ("along_polar_axis", (0, 0, -1)),
                            ("along_dec_axis", (1, 0, 0))):
        pull = np.array(direction, float) * GRAVITY
        moved, turned, stress = solve_frame(nodes, beams, {0}, {5: pull * tilt_mass, 3: pull * head_mass})
        result[name] = {"phone_moves_mm": round(float(np.linalg.norm(moved[5])), 2),
                        "phone_turns_deg": round(math.degrees(float(np.linalg.norm(turned[5]))), 3),
                        "stress_MPa": round(float(stress), 2)}
    return result


# Clearances ------------------------------------------------------------------------

def dec_envelope(cloud):
    """Points that the pointing parts can reach at any declination, polar frame."""
    relative = cloud - np.array([0, 0, g.DEC_Z])
    rings = np.unique(np.round(swept(relative, 0) / 3), axis=0) * 3
    angles = np.radians(np.arange(0, 360, 6))
    radius, along = rings[:, 0][:, None], rings[:, 1][:, None]
    x = np.broadcast_to(along, (len(rings), len(angles)))
    return np.stack([x, radius * np.cos(angles), radius * np.sin(angles) + g.DEC_Z], axis=2).reshape(-1, 3)


def lowest(cloud, latitude, hour):
    """Lowest world height of a turning cloud."""
    h, tilt = math.radians(-hour), math.radians(latitude - 90)
    y = cloud[:, 0] * math.sin(h) + cloud[:, 1] * math.cos(h) - g.HINGE[0]
    z = cloud[:, 2] - g.HINGE[1]
    return float((y * math.sin(tilt) + z * math.cos(tilt)).min()) + g.HINGE_Z


def clearances(parts):
    clouds = {group: {n: points(p) for n, p in parts[group].items()} for group in parts}
    largest = cradle_parts(g.PHONE_WIDTHS[1], g.PHONE_THICKNESS[1], g.PHONE_LENGTHS[1])
    for name in ("phone", "jaw-left", "jaw-right", "ledges"):
        clouds["pointing"][name] = points(g.cradle_place(largest[name]))
    shift = np.array([0, 0, g.DEC_Z])

    # Declination: everything that turns with the cradle against the arm.
    dec = {}
    for name in ("cradle", "phone", "jaw-left", "ledges", "ledge bolts"):
        moving = swept(clouds["pointing"][name] - shift, 0)
        for other in ("arm", "dec-head", "dec cap", "dec bolts", "dec carrier", "dec motor", "dec clamp"):
            dec[f"{name} / {other}"] = gap(moving, swept(clouds["turning"][other] - shift, 0))

    # Polar axis: arm group and the reach of the cradle against the fixed drive.
    reach = dec_envelope(np.concatenate(list(clouds["pointing"].values())))
    outside = {n: c for n, c in clouds["turning"].items() if n not in ("polar spindle", "dec plug")}
    arm_group = np.concatenate(list(outside.values()))
    head = np.concatenate([c for c in clouds["fixed"].values()])
    polar = {"arm group / polar drive": gap(swept(arm_group, 2), swept(head, 2)),
             "cradle at any declination / polar drive": gap(swept(reach, 2), swept(head, 2))}

    # World: towers and CoreS3 against the turning parts, and the ground.
    everything = np.concatenate([arm_group, reach])
    base = points(g.base(), 3.0)
    base = np.concatenate([base[base[:, 2] > g.FLOOR + 0.5], *(points(p, 3.0) for at in TRAVEL for p in control(*at).values())])
    free = {}
    for latitude in LATITUDES:
        tilt = math.radians(90 - latitude)
        y, z = base[:, 1], base[:, 2] - g.HINGE_Z
        local = np.stack([base[:, 0], y * math.cos(tilt) - z * math.sin(tilt) + g.HINGE[0],
                          y * math.sin(tilt) + z * math.cos(tilt) + g.HINGE[1]], axis=1)
        polar[f"turning parts / towers and CoreS3, latitude {latitude:.0f}"] = gap(
            swept(everything, 2), swept(local, 2))
        hours = {}
        for side in (-1, 1):
            angle = 0
            while angle < 180 and lowest(everything, latitude, side * (angle + 5)) > g.FLOOR + GROUND_CLEARANCE:
                angle += 5
            hours[side] = side * angle
        free[f"latitude {latitude:.0f}"] = [hours[-1], hours[1]]
    return dec, polar, free


def adjuster_envelope(tip, direction):
    """Hand screw as two cylinders, the tip at the given point."""
    # Up to 11 degrees of tilt lifts the edge of the 1.6 mm tip by 0.35 mm.
    radius, end = g.THREAD_RADIUS + g.THREAD_OFFSET, g.ADJUSTER_LENGTH - 0.35
    screw = (cq.Workplane("XZ").polyline([(0, 0), (radius, 0), (radius, end - radius + 1.6), (1.6, end), (0, end)])
             .close().revolve(360, (0, 0, 0), (0, 1, 0)))
    screw = screw.union(g.cylinder("z", (0, 0, -g.ADJUSTER_KNOB[1]), *g.ADJUSTER_KNOB))
    screw = screw.translate((0, 0, -g.ADJUSTER_LENGTH))
    side = (1, 0, 0) if abs(direction[0]) < 0.5 else (0, 1, 0)
    return g.place(screw, tip, side, direction)


def adjustment(parts):
    """Fine adjustment: screws against their surroundings, travel and load."""
    plate, base = g.azimuth_plate(), g.base()
    cores = compound([p for at in TRAVEL for p in control(*at).values()])
    result, clear = {}, {}
    for latitude in LATITUDES:
        (y, z), direction = g.latitude_screw(latitude)
        screw = adjuster_envelope((g.LATITUDE_SCREW_X, y, z), (0, *direction))
        block = g.box((g.LATITUDE_SCREW_X - 11, g.TOWER[0] - 0.01), (-60, 60), (0, 200))
        clear[f"latitude screw / towers, latitude {latitude:.0f}"] = overlap(screw, base.cut(block))
        clear[f"latitude screw / CoreS3, latitude {latitude:.0f}"] = overlap(screw, cores)
        for name in ("polar-head", "polar cap", "polar bolts", "polar motor", "polar spindle"):
            part = parts["fixed"].get(name) or parts["turning"][name]
            clear[f"latitude screw / {name}, latitude {latitude:.0f}"] = overlap(screw, g.world(part, latitude))
    pivot = (0, g.AZIMUTH_PIVOT[0], 0)
    for angle in (-g.AZIMUTH_RANGE, 0, g.AZIMUTH_RANGE):
        turned = base.rotate(pivot, (0, g.AZIMUTH_PIVOT[0], 1), angle)
        clear[f"base / azimuth plate, {angle:+.0f} deg"] = overlap(turned, plate)
        shift = g.azimuth_shift(angle)
        for side in (-1, 1):
            tip = (side * (g.AZIMUTH_TAB + 0.6) + shift, *g.AZIMUTH_SCREW)
            screw = adjuster_envelope(tip, (-side, 0, 0))
            clear[f"azimuth screw {side:+d} / base, {angle:+.0f} deg"] = overlap(screw, turned)
    result["overlap_mm3"] = clear
    items = mass_items(parts["fixed"]) + mass_items(parts["turning"]) + mass_items(parts["pointing"])
    push = []
    for latitude in LATITUDES:
        tilt = math.radians(latitude - 90)
        for flip in (-1, 1):       # hour angle 0 and 12 h, worst offsets in y
            moment = sum(m * ((flip * c[1] if index >= sum(not n.endswith("plug") for n in parts["fixed"]) else c[1]) - g.HINGE[0])
                         * math.cos(tilt) - m * (c[2] - g.HINGE[1]) * math.sin(tilt)
                         for index, (m, c) in enumerate(items))
            push.append(moment * GRAVITY / 1000 / g.LEVER)
    turn = math.degrees(g.THREAD_PITCH / g.LEVER)
    result["latitude_screw_force_N"] = [round(float(min(push)), 1), round(float(max(push)), 1)]
    result["latitude_deg_per_turn"] = round(turn, 1)
    result["azimuth_deg_per_turn"] = round(math.degrees(g.THREAD_PITCH / (g.AZIMUTH_PIVOT[0]
                                                                         - g.AZIMUTH_SCREW[0])), 1)
    return result


def cables(parts):
    """Cable lengths and room for plugs over the travel of CoreS3, and the wires' way through the shaft."""
    # XT30 sockets: on the upper side of the PwrCAN module and at the motor's plug side.
    socket = np.array(g.shape_of(g.stack_frame(
        g.box((-9.1, -8.9), (22.0, 22.2), (54.0, 54.2)))).Center().toTuple())
    bottom = g.corner_plane("rollercan-lite") - g.MOTOR_CORNER
    motor_socket = g.box((bottom + 6.4, bottom + 6.6), (-g.CENTRE - 0.1, -g.CENTRE + 0.1),
                         (g.WHEEL_Z - 20.1, g.WHEEL_Z - 19.9))
    straight = {}
    for latitude in LATITUDES:
        end = np.array(g.shape_of(g.world(motor_socket, latitude)).Center().toTuple())
        distance = [float(np.linalg.norm(end - socket - np.array([0, *at]))) for at in TRAVEL]
        straight[f"latitude {latitude:.0f}"] = {"middle": round(distance[0]), "travel": [round(min(distance)), round(max(distance))]}
    wire = g.cylinder("z", (0, 0, -80), g.WIRES, 80 + g.ARM_THICKNESS)
    blocked = {name: overlap(wire, part) for name, part in
               (("polar-head", parts["fixed"]["polar-head"]), ("arm", parts["turning"]["arm"]),
                ("polar spindle", parts["turning"]["polar spindle"]))}
    # Bottom of the shaft to the eye on the tower: with the bore, the length that takes the twist.
    eye = np.array([-g.TOWER[0] + g.EYE[0] / 2, g.TOWER_EYE_Y, g.HINGE_Z - 76 + g.EYE[0] + g.EYE[3]])
    twist = []
    for latitude in LATITUDES:
        end = np.array(g.shape_of(g.world(g.box((-0.1, 0.1), (-0.1, 0.1), (-57.1, -56.9)), latitude))
                       .Center().toTuple())
        twist.append(float(np.linalg.norm(end - eye)) + 57 + g.ARM_THICKNESS)
    base, room = g.base(), {}
    above = [g.world(p, a) for a in LATITUDES
             for n, p in {**parts["fixed"], "spindle": parts["turning"]["polar spindle"]}.items() if n != "polar plug"]
    for y, z in TRAVEL:
        for name in PLUG_ROOM:
            space = plug_room(name, y, z)
            hits = overlap(space, base) + sum(overlap(space, p) for n, p in control(y, z).items() if n != "CoreS3")
            hits += sum(overlap(space, p) for p in above if near(space, p))
            room[f"{name}, north {y:+.0f}, up {z:+.0f}"] = round(hits, 1)
    return {"xt30_straight_mm": straight, "shaft_overlap_mm3": blocked, "plug_room_overlap_mm3": room,
            "twisting_length_mm": round(min(twist)),
            "twist_at_6h_deg_per_mm": round(90 / min(twist), 1)}


def camera_view(parts, phone_length=163.0, phone_width=78.0):
    """Lowest declination at which nothing of the mount stands in the camera's view.

    The camera is assumed near the phone's end away from the shaft, at the worst
    corner. Views are cones with the given half angle, at any hour angle.
    """
    fixed = np.concatenate([points(p, 3.0) for n, p in {**parts["fixed"], **parts["turning"]}.items()
                            if n != "polar spindle"])
    head = np.concatenate([points(p, 3.0) for p in parts["fixed"].values()])
    fixed, head = (np.unique(np.round(c / 2), axis=0) * 2 for c in (fixed, head))
    result = {}
    for half in (37.0, 20.0, 10.0):
        lowest_free = None
        for declination in range(90, -61, -5):
            d = math.radians(declination)
            look = np.array([0, -math.cos(d), math.sin(d)])
            across = np.array([0, math.sin(d), math.cos(d)])
            blocked = False
            for side in (-1, 1):
                eye = (np.array([g.PHONE_X - phone_length / 2 + 15, 0, g.DEC_Z])
                       + look * (g.CRADLE_AXIS + 6) + across * side * (phone_width / 2 - 14))
                clouds = [fixed]
                for hour in range(-180, 180, 30):
                    h = math.radians(hour)
                    x, y = head[:, 0], head[:, 1]
                    clouds.append(np.stack([x * math.cos(h) - y * math.sin(h),
                                            x * math.sin(h) + y * math.cos(h), head[:, 2]], axis=1))
                for cloud in clouds:
                    ray = cloud - eye
                    depth = ray @ look
                    blocked |= bool(np.any(depth > np.linalg.norm(ray, axis=1)
                                           * math.cos(math.radians(half))))
            if blocked:
                break
            lowest_free = declination
        result[f"{2 * half:.0f} deg view"] = lowest_free
    return result


# Pairs that are screwed together: their threads turn into each other.
SCREWED = {("polar-head", "polar bolts"), ("dec-head", "dec bolts"), ("dec-head", "arm bolts"),
           ("ledges", "ledge bolts"), ("jaw-left", "screw"), ("jaw-right", "screw"),
           ("core-holder", "stand bolts"), ("base", "stand bolts"), ("polar-head", "hinge bolts"),
           # The plug sits in the motor's socket.
           ("polar motor", "polar plug"), ("dec motor", "dec plug")}


def near(a, b):
    p, q = (g.shape_of(x).BoundingBox() for x in (a, b))
    return (p.xmin < q.xmax and q.xmin < p.xmax and p.ymin < q.ymax and q.ymin < p.ymax
            and p.zmin < q.zmax and q.zmin < p.zmax)


def screwed(a, b):
    return (a, b) in SCREWED or (b, a) in SCREWED


def hinge_bolts(latitude):
    """The four bolts of the latitude hinge, world frame."""
    a = math.radians(latitude)
    lock = (g.LOCK_RADIUS * math.sin(a), g.HINGE_Z - g.LOCK_RADIUS * math.cos(a))
    return bolts([((side * g.TOWER[1], y, z), (-side, 0, 0)) for side in (-1, 1) for y, z in ((0, g.HINGE_Z), lock)])


def drive_interference(parts):
    """Overlap volumes of every pair of parts on the polar head whose bounding boxes meet."""
    everything = {**parts["fixed"], **parts["turning"], **parts["pointing"]}
    names = list(everything)
    result = {f"{a} / {b}": overlap(everything[a], everything[b])
              for i, a in enumerate(names) for b in names[i + 1:]
              if not screwed(a, b) and near(everything[a], everything[b])}
    return result


def ground_interference(parts):
    """The same between base, CoreS3 at the ends of its travel and the polar drive at three latitudes."""
    result, base = {}, g.base()
    for y, z in TRAVEL:
        ground = {"base": base, **control(y, z)}
        names = list(ground)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                if not screwed(a, b) and near(ground[a], ground[b]):
                    result[f"{a} / {b}, north {y:+.0f}, up {z:+.0f}"] = overlap(ground[a], ground[b])
        for latitude in LATITUDES:
            polar = {n: g.world(p, latitude) for n, p in parts["fixed"].items()}
            polar["polar spindle"] = g.world(parts["turning"]["polar spindle"], latitude)
            locks = hinge_bolts(latitude)
            for name, placed in polar.items():
                if (y, z) == (0, 0) and not screwed(name, "hinge bolts") and near(placed, locks):
                    result[f"hinge bolts / {name}, latitude {latitude:.0f}"] = overlap(placed, locks)
                for other, thing in ground.items():
                    if (other != "base" or (y, z) == (0, 0)) and near(placed, thing):
                        result[f"{other} / {name}, latitude {latitude:.0f}, north {y:+.0f}, up {z:+.0f}"] = overlap(thing, placed)
    return result


def fail(problems):
    if problems:
        raise ValueError("Assembly checks failed: " + "; ".join(problems))


def run(name):
    """One group of checks; raises when a condition is not met."""
    parts = scene()
    if name in ("drive", "ground"):
        overlaps = {"drive": drive_interference, "ground": ground_interference}[name](parts)
        fail([f"{k}: {v} mm3" for k, v in overlaps.items() if v > 0.5])
        return {f"{name}_pairs_without_overlap": len(overlaps)}
    if name == "clearance":
        dec, polar, free = clearances(parts)
        sliding = ("cradle / dec-head", "cradle / dec cap")
        fail([k for k, v in dec.items() if v < (0.15 if k in sliding else MIN_CLEARANCE)]
             + [k for k, v in polar.items() if v < (0.15 if "polar drive" in k else MIN_CLEARANCE)]
             + [f"hour angle at {k}" for k, v in free.items() if min(-v[0], v[1]) < HOUR_ANGLES])
        return {"dec_clearance_any_angle_mm": dec, "polar_clearance_any_angle_mm": polar, "free_hour_angle_deg": free}
    if name == "loads":
        drive, teeth = drive_numbers(), mesh_range()
        load, bend, stand = loads(parts, drive["output_torque_Nm"]), structure(parts), tipping(parts)
        problems = [f"gear mesh, {k}" for k, v in teeth.items() if
                    (min(v["flank_gap_mm"]) < 0.02 or v["tip_gap_mm"] < 0.1)]
        problems += [f"torque {k}" for k, v in load.items() if min(v["polar_safety"], v["dec_safety"]) < SAFETY]
        problems += [f"structure {k}" for k, v in bend.items()
                     if v["phone_turns_deg"] > MAX_BEND or v["stress_MPa"] > ALLOWED_STRESS]
        fail(problems + (["tipping"] if stand["min_tip_angle_deg"] < MIN_TIP_ANGLE else []))
        return {"motors": g.MOTORS, "gear_mesh": teeth, "drive": drive, "loads": load, "structure": bend, "stand": stand}
    if name == "adjustment":
        fine = adjustment(parts)
        fail([k for k, v in fine["overlap_mm3"].items() if v > 0.5]
             + (["the weight does not hold the polar head on the latitude screw"]
                if fine["latitude_screw_force_N"][0] < 1.0 else []))
        fine["pairs_without_overlap"] = len(fine.pop("overlap_mm3"))
        return {"fine_adjustment": fine}
    if name == "cables":
        wiring = cables(parts)
        fail([f"wires in {k}" for k, v in wiring["shaft_overlap_mm3"].items() if v > 0]
             + [f"{k}: no room" for k, v in wiring["plug_room_overlap_mm3"].items() if v > 0.5]
             + [f"XT30 cable, {k}" for k, v in wiring["xt30_straight_mm"].items()
                if v["middle"] > XT30_CABLE - 25 or v["travel"][0] < 25])
        wiring["free_plug_positions"] = len(wiring.pop("plug_room_overlap_mm3"))
        del wiring["shaft_overlap_mm3"]
        return {"cables": wiring}
    return {"lowest_free_declination_deg": camera_view(parts)}
