"""Assembly checks for the equatorial mount; called by generate.py, offline.

Devices are envelopes built from the dimensions in the official drawings. Where
a part turns through a full range, both sides are projected to (distance from
the axis, position along the axis); the distance there is a lower bound for any
angle, so no angle has to be sampled.
"""

import json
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
    plane, face = g.corner_plane(name), g.FLANGE_X - g.FLANGE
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


def drive_worm(name):
    return g.worm(name).translate((0, -g.CENTRE, g.WHEEL_Z))


def drive_clamp(name):
    rear = g.corner_plane(name) - g.MOTOR_CORNER
    return g.motor_clamp().translate((rear, -g.CENTRE, g.WHEEL_Z))


def phone(width, thickness, length):
    return g.box((-width / 2, width / 2), (-thickness / 2, thickness / 2), (-length / 2, length / 2))


def stack():
    half = g.STACK_WIDTH / 2
    return g.stack_frame(g.box((-half, half), (0, g.STACK_DEPTH), (0, g.STACK_WIDTH)))


def screw_angle(apex):
    """Rotation of the clamp screw about +x (degrees) that moves both jaws to apex."""
    return -360.0 * (apex - g.APEX_ASSEMBLY) / g.THREAD_PITCH


def cradle_parts(width=78.0, thickness=9.0, length=163.0):
    """Tilting parts in the cradle frame."""
    apex = (width + thickness) / 2
    end = g.ledge().translate((0, 0, length / 2))
    bolt = g.place(g.bolt(), (0, g.SPINE[1], length / 2 - g.LEDGE_FOOT / 2), (1, 0, 0), (0, 1, 0))
    return {
        "cradle": g.cradle(),
        "jaw-right": g.jaw(1, apex), "jaw-left": g.jaw(-1, apex),
        "screw": (g.screw().rotate((0, 0, 0), (1, 0, 0), screw_angle(apex))
                  .translate((0, g.SCREW_Y, 0))),
        "knob": g.knob().translate((0, g.SCREW_Y, 0)),
        "ledges": compound([end, end.rotate((0, 0, 0), (0, 1, 0), 180)]),
        "ledge bolts": compound([bolt, bolt.rotate((0, 0, 0), (0, 1, 0), 180)]),
        "phone": phone(width, thickness, length),
    }


def arm_bolts():
    return compound([g.place(g.bolt(), (g.DEC_X - z, -x, g.AXIAL_PLAY + g.ARM_RECESS), (1, 0, 0),
                             (0, 0, -1)) for x, z in g.ARM_BOLTS])


def scene(**size):
    """Parts by group, polar frame, hour angle and declination 0."""
    lite, ring = "rollercan-lite", "roller485"
    fixed = {"polar-head": g.polar_head(), "polar worm": drive_worm(lite), "polar motor": motor(lite),
             "polar clamp": drive_clamp(lite), "hour pointer": g.hour_pointer(),
             "polar plug": plug(lite)}
    turning = {"polar spindle": g.spindle(), "arm": g.arm(), "arm bolts": arm_bolts(),
               "dec-head": g.dec_place(g.dec_head()), "dec worm": g.dec_place(drive_worm(ring)),
               "dec motor": g.dec_place(motor(ring)), "dec clamp": g.dec_place(drive_clamp(ring)),
               "dec plug": g.dec_place(plug(ring))}
    pointing = {name: g.cradle_place(part) for name, part in cradle_parts(**size).items()}
    # The tenon's flats follow the cradle, a quarter turn from the drive frame.
    pointing["dec spindle"] = g.dec_place(g.spindle().rotate((0, 0, 0), (0, 0, 1), 90))
    return {"fixed": fixed, "turning": turning, "pointing": pointing}


# Gear mesh -------------------------------------------------------------------------

TOOTH = (np.linspace(g.WHEEL_RADIUS - 2 * g.MODULE, g.WHEEL_RADIUS + 1.5 * g.MODULE, 200),)
TOOTH += (np.array([g.tooth_half_angle(r) for r in TOOTH[0]]),)


def mesh(worm_cloud, turn, wheel_turn):
    """Smallest gap on both flanks between the worm and the wheel, mm.

    worm_cloud: vertices of the worm on its own axis. The distance to the tooth
    is measured along the wheel's circumference.
    """
    cos, sin = math.cos(math.radians(turn)), math.sin(math.radians(turn))
    x, y, z = worm_cloud.T
    y, z = y * cos - z * sin - g.CENTRE, y * sin + z * cos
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


def mesh_report():
    """Mesh through one turn of the worm, the wheel following at 1:60."""
    vertices = g.shape_of(g.worm("rollercan-lite")).tessellate(0.08, 0.25)[0]
    cloud = np.array([v.toTuple() for v in vertices])
    cloud = cloud[np.abs(cloud[:, 0]) < g.WORM_HALF - 0.2]
    states = [mesh(cloud, turn, -turn / g.TEETH) for turn in range(0, 360, 30)]
    left, right, bottom = (min(s[k] for s in states) for k in range(3))
    play = min(s[0] + s[1] for s in states)
    return {"flank_gap_mm": [round(left, 2), round(right, 2)], "tip_gap_mm": round(bottom, 2),
            "backlash_deg": round(math.degrees(play / g.WHEEL_RADIUS), 2)}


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
    column = g.DEC_X + g.BEARING / 2
    nodes = [(0, 0, -g.BEARING / 2), (0, 0, top), (column, 0, top), (column, 0, g.DEC_Z),
             (g.DEC_X, 0, g.DEC_Z), (g.PHONE_X, 0, g.DEC_Z)]
    square = g.SHAFT * (3 * math.pi / 16) ** 0.25      # same bending stiffness as the shaft
    wall = ((2 * g.HALF) ** 3 - 34 ** 3) ** (1 / 3)      # hollow column, bending about its wide side
    beams = [(0, 1, square, square, y), (1, 2, 42, g.ARM_THICKNESS, y),
             (2, 3, wall, g.BEARING, y), (3, 4, square, square, y),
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
        for other in ("arm", "dec-head", "dec motor", "dec clamp"):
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
    base = np.concatenate([base[base[:, 2] > g.FLOOR + 0.5], points(stack(), 3.0)])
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
    plate, base, cores = g.azimuth_plate(), g.base(), stack()
    result, clear = {}, {}
    for latitude in LATITUDES:
        (y, z), direction = g.latitude_screw(latitude)
        screw = adjuster_envelope((g.LATITUDE_SCREW_X, y, z), (0, *direction))
        block = g.box((g.LATITUDE_SCREW_X - 11, g.TOWER[0] - 0.01), (-60, 60), (0, 200))
        clear[f"latitude screw / towers, latitude {latitude:.0f}"] = overlap(screw, base.cut(block))
        clear[f"latitude screw / CoreS3, latitude {latitude:.0f}"] = overlap(screw, cores)
        for name in ("polar-head", "polar motor", "polar spindle"):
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
    """Cable lengths and the wires' way through the polar shaft."""
    # XT30 sockets: on the upper side of the PwrCAN module and at the motor's plug side.
    socket = np.array(g.shape_of(g.stack_frame(
        g.box((-9.1, -8.9), (22.0, 22.2), (54.0, 54.2)))).Center().toTuple())
    bottom = g.corner_plane("rollercan-lite") - g.MOTOR_CORNER
    motor_socket = g.box((bottom + 6.4, bottom + 6.6), (-g.CENTRE - 0.1, -g.CENTRE + 0.1),
                         (g.WHEEL_Z - 20.1, g.WHEEL_Z - 19.9))
    straight = {}
    for latitude in LATITUDES:
        end = np.array(g.shape_of(g.world(motor_socket, latitude)).Center().toTuple())
        straight[f"latitude {latitude:.0f}"] = round(float(np.linalg.norm(end - socket)))
    wire = g.cylinder("z", (0, 0, -80), g.WIRES, 80 + g.ARM_THICKNESS)
    blocked = {name: overlap(wire, part) for name, part in
               (("polar-head", parts["fixed"]["polar-head"]), ("arm", parts["turning"]["arm"]),
                ("polar spindle", parts["turning"]["polar spindle"]))}
    # Bottom of the shaft to the eye on the tower: with the bore, the length that takes the twist.
    eye = np.array([-g.TOWER[0] + g.LOOP[0] / 2, 6, g.HINGE_Z - 68 + g.LOOP[0] + g.LOOP[3]])
    twist = []
    for latitude in LATITUDES:
        end = np.array(g.shape_of(g.world(g.box((-0.1, 0.1), (-0.1, 0.1), (-57.1, -56.9)), latitude))
                       .Center().toTuple())
        twist.append(float(np.linalg.norm(end - eye)) + 57 + g.ARM_THICKNESS)
    return {"xt30_straight_mm": straight, "shaft_overlap_mm3": blocked,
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


def interference(parts):
    """Overlap volumes in the assembled position."""
    everything = {**parts["fixed"], **parts["turning"], **parts["pointing"]}
    pairs = [("polar-head", "polar worm"), ("polar-head", "polar motor"), ("polar-head", "polar clamp"),
             ("polar-head", "polar plug"), ("polar clamp", "polar motor"), ("polar-head", "polar spindle"),
             ("polar motor", "polar spindle"), ("polar worm", "polar motor"), ("polar-head", "arm"),
             ("hour pointer", "polar-head"), ("hour pointer", "arm"), ("hour pointer", "polar spindle"),
             ("polar spindle", "arm"), ("arm", "arm bolts"), ("arm", "dec-head"), ("arm", "dec spindle"),
             ("arm", "dec clamp"), ("dec-head", "dec worm"), ("dec-head", "dec motor"),
             ("dec-head", "dec clamp"), ("dec-head", "dec plug"), ("dec-head", "dec spindle"),
             ("dec motor", "dec spindle"), ("dec worm", "dec motor"), ("dec-head", "cradle"),
             ("cradle", "dec spindle"), ("cradle", "jaw-left"), ("cradle", "jaw-right"),
             ("cradle", "knob"), ("cradle", "screw"), ("cradle", "ledges"), ("cradle", "ledge bolts"),
             ("cradle", "phone"), ("jaw-left", "phone"), ("jaw-right", "phone"), ("ledges", "phone"),
             ("ledges", "jaw-left"), ("ledges", "jaw-right"), ("knob", "phone")]
    result = {f"{a} / {b}": overlap(everything[a], everything[b]) for a, b in pairs}
    base, cores = g.base(), stack()
    result["base / CoreS3 stack"] = overlap(base, cores)
    for latitude in LATITUDES:
        for name, part in parts["fixed"].items():
            if name == "polar worm":
                continue
            placed = g.world(part, latitude)
            result[f"base / {name}, latitude {latitude:.0f}"] = overlap(base, placed)
            result[f"CoreS3 / {name}, latitude {latitude:.0f}"] = overlap(cores, placed)
    return result


def assembly_report():
    parts = scene()
    overlaps = interference(parts)
    dec, polar, free = clearances(parts)
    drive, teeth = drive_numbers(), mesh_report()
    load = loads(parts, drive["output_torque_Nm"])
    bend, stand = structure(parts), tipping(parts)
    fine, wiring = adjustment(parts), cables(parts)
    report = {"motors": {n: {"corner_plane_x_mm": g.corner_plane(n), **m} for n, m in g.MOTORS.items()},
              "overlap_mm3": overlaps, "gear_mesh": teeth, "drive": drive,
              "dec_clearance_any_angle_mm": dec, "polar_clearance_any_angle_mm": polar,
              "free_hour_angle_deg": free, "lowest_free_declination_deg": camera_view(parts), "loads": load, "structure": bend, "stand": stand, "fine_adjustment": fine, "cables": wiring}
    problems = [k for k, v in overlaps.items() if v > 0.5]
    problems += [k for k, v in dec.items() if v < 0.15 or (v < MIN_CLEARANCE and k != "cradle / dec-head")]
    problems += [k for k, v in polar.items() if v < 0.15 or (v < MIN_CLEARANCE and "polar drive" not in k)]
    problems += [f"hour angle at {k}" for k, v in free.items() if min(-v[0], v[1]) < HOUR_ANGLES]
    if min(teeth["flank_gap_mm"]) < 0.02 or teeth["tip_gap_mm"] < 0.1:
        problems.append("gear mesh")
    for label, item in load.items():
        if min(item["polar_safety"], item["dec_safety"]) < SAFETY:
            problems.append(f"torque {label}")
    for name, item in bend.items():
        if item["phone_turns_deg"] > MAX_BEND or item["stress_MPa"] > ALLOWED_STRESS:
            problems.append(f"structure {name}")
    problems += [k for k, v in fine["overlap_mm3"].items() if v > 0.5]
    problems += [f"wires in {k}" for k, v in wiring["shaft_overlap_mm3"].items() if v > 0]
    if max(wiring["xt30_straight_mm"].values()) > XT30_CABLE - 10:
        problems.append("XT30 cable")
    if fine["latitude_screw_force_N"][0] < 1.0:
        problems.append("the weight does not hold the polar head on the latitude screw")
    if stand["min_tip_angle_deg"] < MIN_TIP_ANGLE:
        problems.append("tipping")
    if problems:
        raise ValueError("Assembly checks failed: " + "; ".join(problems) + "\n"
                         + json.dumps(report, indent=1))
    return report
