"""Assembly checks for the phone tracking stand; called by generate.py, offline.

Devices are envelopes built from the dimensions in the official drawings.
Pan and tilt clearances are lower bounds over the whole rotation: both sides
are projected to (distance from the axis, position along the axis) and the
distance is taken there, so no angle has to be sampled.
"""

import math

import cadquery as cq
import numpy as np

import generate as g


PLA = 1.24                     # g/cm3
GRAVITY = 9.81
PHONE_MASS = 300.0             # g, design value including a case
MASS = {"roller485": 82.9, "pwrcan": 27.8, "servo_kit_half": 48.6 / 2}
CORES3_MASS = 40.0             # g, assumed low (78.2 g is with the DIN base)
FRICTION = 0.3                 # printed saddle, assumed
SERVO_TORQUE = 1.6             # kgf cm at 4.8 V (stall)
PHONE_OFFSET = 7.0             # mm, allowed misplacement along the phone
CABLE_RADIUS = 2.0
CABLE_FREE = 115.0             # mm of cable between the rear post and the neck
EXTENSION = 300.0              # mm, one of the two extension cables of the kit
PAN_RANGE = 180.0
POST_WINDOW = 48.0             # mean height of the windows in the cable posts
MIN_CLEARANCE = 1.5
MIN_RACE_CLEARANCE = 0.8
MIN_TIP_ANGLE = 15.0

# Structure. PLA values are assumptions on the low side for printed walls.
MODULUS = 2000.0               # MPa
SHEAR = 750.0                  # MPa
ALLOWED_STRESS = 10.0          # MPa
PUSH = 5.0                     # N at the phone centre, more than tips the stand
HANDLING = 3.0                 # weight factor
MAX_SAG = 0.5                  # mm under weight alone
MAX_PUSH_DEFLECTION = 2.0      # mm
MAX_MOTOR_LOAD = 2.0           # N
RACE_MISMATCH = 0.3            # mm, height error between race and motor


def stack():
    half = g.STACK_WIDTH / 2
    return g.stack_frame(g.box((-half, half), (0, g.STACK_DEPTH), (0, g.STACK_WIDTH)))


def plugs():
    """Plugs on the stack and on the Roller485; sizes are estimates."""
    left = -g.STACK_WIDTH / 2
    dc_depth = g.STACK_DEPTH - 6.6
    dc = g.stack_frame(g.cylinder("x", (left - 38, dc_depth, 27 - 9), 11, 38))
    bus = g.stack_frame(g.box((left - 22, left), (15.5, 27.5), (27 - 1, 27 + 15)))
    grove = g.stack_frame(g.box((g.PORT_A_X - 6, g.PORT_A_X + 6),
                                (g.PORT_A_W - 3, g.PORT_A_W + 3), (54, 54 + 15)))
    roller = g.box((-42, -20), (-8, 8), (g.FLOOR + 1.5, g.FLOOR + 11.5))
    return {"dc_plug": dc, "rs485_plug": bus, "port_a_plug": grove, "roller_plug": roller}


def roller_fixed():
    z = g.FLOOR
    half = g.ROLLER_WIDTH / 2
    lower = g.box((-half, half), (-half, half), (z, z + g.ROLLER_FLANGE)).edges("|Z").fillet(5)
    return lower.union(g.cylinder("z", (0, 0, z), 40, 15.2))


def roller_rotor():
    return (g.cylinder("z", (0, 0, g.FLOOR + 15.2), g.MOTOR_DIAMETER, 14.8)
            .union(g.cylinder("z", (0, 0, g.FLOOR + 30), 40, 10)))


def servo():
    """Servo, clamp and lead, fixed to the yoke."""
    x1 = g.JOURNAL_END + g.SERVO_HEIGHT
    x0 = x1 - g.SERVO_BODY
    z0 = g.AXIS_Z - g.SERVO_SHAFT_END
    y1 = g.SERVO_SHAFT_BACK
    body = g.box((x0, x1), (y1 - g.SERVO_DEPTH, y1), (z0, z0 + g.SERVO_LENGTH))
    lead = g.box((x1 - 6.5, x1 - 2), (-4, 3), (z0 - 10, z0))
    return body.union(lead)


def wheel():
    """Servo wheel, turning with the cradle (relative to the tilt axis)."""
    return (g.cylinder("x", (g.JOURNAL_END, 0, 0), g.WHEEL_DIAMETER, 6.2)
            .union(g.cylinder("x", (g.JOURNAL_END + 6.2, 0, 0), 8, 2.5)))


def rollers():
    """Rollers in the race, axes leaning by +45 and -45 degrees in turn."""
    items = []
    for index in range(g.ROLLER_COUNT):
        lean = 45 if index % 2 else -45
        items.append(g.roller().translate((0, 0, -g.ROLLER_LENGTH / 2))
                     .rotate((0, 0, 0), (0, 1, 0), lean)
                     .translate((g.ROLLER_CIRCLE, 0, g.RACE_Z))
                     .rotate((0, 0, 0), (0, 0, 1), 360 * index / g.ROLLER_COUNT).val())
    return cq.Workplane().add(cq.Compound.makeCompound(items))


def bolts():
    places = [(x, y) for x in (-g.RING_SCREW, g.RING_SCREW) for y in (-g.RING_SCREW, g.RING_SCREW)]
    return cq.Workplane().add(cq.Compound.makeCompound(
        [shape_of(g.bolt()).translate(cq.Vector(x, y, 0)) for x, y in places]))


def bolt_thread_gap(turn=0.0):
    """Radial gap between the printed bolt, turned by turn degrees, and the base."""
    axis = np.array([g.RING_SCREW, g.RING_SCREW, 0])
    limit = g.THREAD_RADIUS + g.THREAD_OFFSET + g.THREAD_FIT + 0.05
    hole, shank = vertices(g.base()) - axis, vertices(g.bolt().rotate((0, 0, 0), (0, 0, 1), turn))
    top = g.FLOOR + g.ROLLER_FLANGE - g.RING_PRELOAD

    def radius(cloud):
        cloud = cloud[(np.hypot(cloud[:, 0], cloud[:, 1]) < limit)
                      & (cloud[:, 2] > g.FLOOR + 0.1) & (cloud[:, 2] < top + 0.01)]
        angle = np.radians(360.0 * (cloud[:, 2] - g.FLOOR) / g.THREAD_PITCH)
        x, y = cloud[:, 0], cloud[:, 1]
        return np.hypot(x * np.cos(angle) + y * np.sin(angle) - g.THREAD_OFFSET,
                        y * np.cos(angle) - x * np.sin(angle))
    return round(float(radius(hole).min() - radius(shank).max()), 2)


def phone(width, thickness):
    return g.box((-width / 2, width / 2), (-thickness / 2, thickness / 2),
                 (-g.PHONE_LENGTH / 2, g.PHONE_LENGTH / 2))


def shape_of(workplane):
    return workplane.val() if len(workplane.vals()) == 1 else workplane.combine().val()


def points(workplane, step=1.0):
    """Points on the surface about one step apart."""
    vertices, triangles = shape_of(workplane).tessellate(0.1, 0.3)
    corners = np.array([v.toTuple() for v in vertices])[np.array(triangles)]
    result = []
    for a, b, c in corners:
        longest = max(np.linalg.norm(b - a), np.linalg.norm(c - b), np.linalg.norm(a - c))
        count = max(1, math.ceil(longest / step))
        i, j = np.meshgrid(np.arange(count + 1), np.arange(count + 1))
        keep = i + j <= count
        i, j = i[keep, None] / count, j[keep, None] / count
        result.append(a + i * (b - a) + j * (c - a))
    return np.concatenate(result)


def swept(cloud, axis):
    """(radius, position along the axis), thinned to a 0.25 mm grid."""
    along = cloud[:, axis]
    radial = np.hypot(*(cloud[:, k] for k in range(3) if k != axis))
    return np.unique(np.round(np.stack([radial, along], axis=1) * 4), axis=0) / 4


def gap(first, second, cell=2.0):
    """Smallest distance between two point sets in the swept plane."""
    def cells(values):
        return np.unique(np.round(values / cell), axis=0, return_inverse=True)

    def distances(a, b):
        return np.sqrt(((a[:, None, :] - b[None, :, :]) ** 2).sum(axis=2))
    # Only points in cells that can hold the closest pair are compared.
    (cells_a, index_a), (cells_b, index_b) = cells(first), cells(second)
    coarse = distances(cells_a * cell, cells_b * cell)
    near = coarse <= coarse.min() + 2 * math.sqrt(2) * cell
    kept_a = first[near.any(axis=1)[index_a.ravel()]]
    kept_b = second[near.any(axis=0)[index_b.ravel()]]
    return round(min(float(distances(kept_a[i:i + 256], kept_b).min())
                     for i in range(0, len(kept_a), 256)), 1)


def overlap(a, b):
    """Common volume in mm^3."""
    return round(sum(s.Volume() for s in a.intersect(b).vals() if hasattr(s, "Volume")), 2)


def raise_to_axis(shape):
    return shape.translate((0, 0, g.AXIS_Z))


def untwisted_radius(cloud, side, shift):
    """Distance from the thread's own centre line after undoing the twist.

    cloud is relative to the screw axis. The jaw thread and the screw thread are
    both circles around the same point here if they are in phase.
    """
    x, y, z = cloud.T
    # threaded_half maps its local (x, y, z) to stand (z, y, -x) for +x and (-z, y, x) for -x.
    local_x, local_y, along = -side * z, y, side * x - shift
    angle = np.radians(side * 360.0 * along / g.THREAD_PITCH)
    u = local_x * np.cos(angle) + local_y * np.sin(angle)
    v = -local_x * np.sin(angle) + local_y * np.cos(angle)
    return np.hypot(u - g.THREAD_OFFSET, v)


def vertices(workplane):
    return np.array([v.toTuple() for v in shape_of(workplane).tessellate(0.05, 0.2)[0]])


def thread_gap(screw_vertices, side, apex, angle):
    """Radial gap between the screw turned by angle (degrees) and the jaw at apex."""
    axis = np.array([0, g.SCREW_Y, 0])
    bore = vertices(g.jaw(side, apex)) - axis
    limit = g.THREAD_RADIUS + g.THREAD_OFFSET + g.THREAD_FIT + 0.05
    bore = bore[np.hypot(bore[:, 1], bore[:, 2]) < limit]
    low, high = bore[:, 0].min(), bore[:, 0].max()
    cos, sin = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    x, y, z = screw_vertices.T
    turned = np.stack([x, y * cos - z * sin, y * sin + z * cos], axis=1)
    turned = turned[(x > low) & (x < high)]
    shift = apex - g.APEX_ASSEMBLY
    return round(float(untwisted_radius(bore, side, shift).min()
                       - untwisted_radius(turned, side, shift).max()), 2)


def screw_angle(apex):
    """Rotation of the screw about +x (degrees) that moves both jaws to apex."""
    return -360.0 * (apex - g.APEX_ASSEMBLY) / g.THREAD_PITCH


def clamp_checks():
    """Screw, jaws and frame at the assembly position and over the clamping range."""
    frame, screw_vertices = g.frame(), vertices(g.screw())
    result = {}
    for apex in (g.APEX_ASSEMBLY, g.APEX_RANGE[0], 41.3, g.APEX_RANGE[1]):
        result[f"{apex:.1f}"] = {
            "jaw_frame_overlap_mm3": sum(overlap(frame, g.jaw(s, apex)) for s in (-1, 1)),
            "thread_gap_mm": min(thread_gap(screw_vertices, s, apex, screw_angle(apex))
                                 for s in (-1, 1))}
    return result


def interference(parts):
    """Overlap volumes in the assembled position (pan 0, tilt 0)."""
    pairs = [("base", "stack"), ("base", "roller_fixed"), ("base", "race-lower"),
             ("race-lower", "race-upper"), ("race-lower", "roller_fixed"),
             ("race-lower", "roller_rotor"), ("race-lower", "turntable"),
             ("race-upper", "turntable"), ("turntable", "roller_rotor"),
             ("turntable", "yoke"), ("yoke", "roller_rotor"), ("rollers", "race-lower"),
             ("rollers", "race-upper"), ("bolts", "race-lower"),
             ("bolts", "race-upper"), ("bolts", "stack"), ("rollers", "turntable"),
             ("yoke", "servo"), ("yoke", "frame"), ("servo", "frame"), ("yoke", "wheel"),
             ("stack", "roller_fixed"), ("stack", "roller_rotor"),
             ("stack", "race-lower"), ("stack", "race-upper")]
    pairs += [("base", name) for name in plugs()] + [("race-lower", "roller_plug")]
    pairs += [("roller_plug", "rs485_plug"), ("roller_plug", "dc_plug"), ("roller_plug", "stack")]
    return {f"{a} / {b}": overlap(parts[a], parts[b]) for a, b in pairs}


def hull(points_2d):
    ordered = sorted(set(points_2d))

    def half(sequence):
        out = []
        for p in sequence:
            while len(out) > 1 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1])
                                    - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 0:
                out.pop()
            out.append(p)
        return out
    lower, upper = half(ordered), half(reversed(ordered))
    return lower[:-1] + upper[:-1]


def taut_length(pan):
    """Shortest cable from the rear post to the neck window, wrapped around the neck."""
    half, cut = g.NECK_X + CABLE_RADIUS, 4.0
    back, front = g.YOKE_BACK + CABLE_RADIUS, g.NECK_FRONT - CABLE_RADIUS
    corners = [(half, back - cut), (half - cut, back), (cut - half, back), (-half, back - cut),
               (-half, front + cut), (cut - half, front), (half - cut, front), (half, front + cut)]
    angle = math.radians(pan)
    cos, sin = math.cos(angle), math.sin(angle)
    neck = [(x * cos - y * sin, x * sin + y * cos) for x, y in corners]
    exit_point = (-back * sin, back * cos)
    post = (0.0, g.POST_Y - CABLE_RADIUS)
    neck.append(exit_point)
    outline = hull(neck + [post])
    # The exit window lies on a flat, so insert it into the outline there.
    ring = []
    for p, q in zip(outline, outline[1:] + outline[:1]):
        ring.append(p)
        length = math.dist(p, q)
        t = ((exit_point[0] - p[0]) * (q[0] - p[0]) + (exit_point[1] - p[1]) * (q[1] - p[1]))
        t /= length ** 2
        near = (p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]))
        if 1e-6 < t < 1 - 1e-6 and math.dist(near, exit_point) < 1e-6:
            ring.append(exit_point)
    direct = math.dist(post, exit_point)
    if exit_point in ring and post in ring:
        start = ring.index(post)
        ring = ring[start:] + ring[:start]
        stop = ring.index(exit_point)
        loop = ring + [post]
        ways = [sum(map(math.dist, loop[:stop], loop[1:stop + 1])),
                sum(map(math.dist, loop[stop:-1], loop[stop + 1:]))]
        # Counter-clockwise pan pulls the cable around the neck counter-clockwise.
        direct = ways[0] if pan >= 0 else ways[1]
    return math.hypot(direct, g.NECK_WINDOW + 2 - POST_WINDOW)


def cable():
    lengths = [taut_length(a) for a in np.arange(-PAN_RANGE, PAN_RANGE + 1, 5)]
    port = np.array([g.PORT_A_X, g.STACK_REAR[0] + 5, 66.0])
    side, rear = np.array([54.0, 0, POST_WINDOW]), np.array([0.0, g.POST_Y + 2, POST_WINDOW])
    fixed = np.linalg.norm(side - port) + np.linalg.norm(rear - side)
    moving = (g.BEAM_Z - 60) + (g.ear_x() - g.NECK_X) + (g.AXIS_Z - g.SERVO_SHAFT_END - g.BEAM_Z)
    return {"taut_neutral_mm": round(taut_length(0)), "taut_max_mm": round(max(lengths)),
            "free_length_mm": CABLE_FREE,
            "fixed_side_mm": round(float(fixed)), "moving_side_mm": round(float(moving)),
            "total_mm": round(float(fixed + CABLE_FREE + moving)),
            "available_extensions_mm": 2 * EXTENSION}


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


def solve_frame(nodes, beams, fixed, loads):
    """Linear beam model. beams: (node, node, depth y', width z', local y' axis).

    Returns node displacements and the largest bending plus axial stress.
    """
    count = 6 * len(nodes)
    stiffness, force = np.zeros((count, count)), np.zeros(count)
    stored = []
    for a, b, depth, width, side in beams:
        along = np.array(nodes[b], float) - np.array(nodes[a], float)
        length = float(np.linalg.norm(along))
        x = along / length
        y = np.array(side, float)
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
    for node, vector in loads.items():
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
    return moved.reshape(-1, 6)[:, :3], stress


def structure(tilt_mass):
    """Yoke under the weight of phone and frame, handling, and a push at the phone.

    The race is taken as rigid. The servo post and the web are left out, and
    the frame joins the two bearings as a beam, so the result is on the safe
    side for the servo side.
    """
    mid = (g.BEAM_FRONT + g.YOKE_BACK) / 2
    beam_z = g.BEAM_Z + g.BEAM_THICKNESS / 2
    idle_x = -(g.EAR_OUT + g.PIVOT_GAP + g.IDLE_POST / 2)
    saddle_x = sum(g.SADDLE) / 2
    neck_y = (g.NECK_FRONT + g.YOKE_BACK) / 2
    nodes = [(0, neck_y, g.TABLE_TOP + g.YOKE_FLANGE), (0, neck_y, beam_z), (0, mid, beam_z),
             (idle_x, mid, beam_z), (saddle_x, mid, beam_z),
             (idle_x, mid, g.AXIS_Z), (saddle_x, mid, g.AXIS_Z),
             (idle_x, 0, g.AXIS_Z), (saddle_x, 0, g.AXIS_Z), (0, 0, g.AXIS_Z)]
    depth = g.YOKE_BACK - g.BEAM_FRONT
    y, z = (0, 1, 0), (0, 0, 1)
    # Solid section with the bending stiffness of the hollow neck about its weak axis.
    outer_x, outer_y = 2 * g.NECK_X, g.YOKE_BACK - g.NECK_FRONT
    inner_x, inner_y = outer_x - 2 * g.NECK_WALL, outer_y - 2 * g.NECK_WALL
    weak = min((outer_y * outer_x ** 3 - inner_y * inner_x ** 3) / 12,
               (outer_x * outer_y ** 3 - inner_x * inner_y ** 3) / 12)
    neck = (12 * weak) ** 0.25
    beams = [(0, 1, neck, neck, y), (1, 2, neck, neck, z),
             (2, 3, g.BEAM_THICKNESS, depth, z), (2, 4, g.BEAM_THICKNESS, depth, z),
             (3, 5, depth, g.IDLE_POST, y), (4, 6, depth, g.SADDLE[1] - g.SADDLE[0], y),
             (5, 7, 16, g.IDLE_POST, z), (6, 8, 16, g.SADDLE[1] - g.SADDLE[0], z),
             (7, 9, 16, 16, z), (9, 8, 16, 16, z)]
    weight = (PHONE_MASS + tilt_mass) / 1000 * GRAVITY
    cases = {"weight": (0, 0, -weight), "handling_3g": (0, 0, -HANDLING * weight),
             "push_back_5N": (0, PUSH, -weight), "push_side_5N": (PUSH, 0, -weight)}
    result = {}
    for name, load in cases.items():
        moved, stress = solve_frame(nodes, beams, {0}, {9: np.array(load, float)})
        result[name] = {"phone_centre_moves_mm": round(float(np.linalg.norm(moved[9])), 2),
                        "stress_MPa": round(float(stress), 2)}
    return result


def motor_arms():
    """Force that a height error between the roller race and the motor puts on the motor."""
    inner, outer = g.ARM_RADII
    length = math.radians(g.ARM_ANGLE - 26) * (inner + outer) / 2
    inertia = (outer - inner) * g.ARM_THICKNESS ** 3 / 12
    stiffness = g.ARM_COUNT * 12 * MODULUS * inertia / length ** 3
    return {"arm_free_length_mm": round(length, 1), "axial_stiffness_N_per_mm": round(stiffness, 1),
            "motor_load_at_0.3mm_error_N": round(stiffness * RACE_MISMATCH, 1)}


def printed_mass(shape, solid):
    volume = shape.Volume() / 1000
    if solid:
        return volume * PLA
    skin = min(volume, shape.Area() * 1.2 / 1000)      # 1.2 mm walls, 15 % infill
    return (skin + 0.15 * (volume - skin)) * PLA


def balance(parts):
    """Load on both axes and tipping. Moving parts count as solid, the base as 15 % infill."""
    def item(name, mass=None, solid=True):
        shape = shape_of(parts[name])
        center = cq.Shape.centerOfMass(shape)
        return (printed_mass(shape, solid) if mass is None else mass, np.array(center.toTuple()))
    tilting = [item(n) for n in ("frame", "jaw-left", "jaw-right", "screw", "knob")]
    turning = tilting + [item("yoke"), item("turntable"), item("rollers"), item("servo", MASS["servo_kit_half"]),
                         item("phone", PHONE_MASS)]
    fixed = [item("base", solid=False), item("race-lower", solid=False),
             item("race-upper", solid=False), item("bolts"),
             item("stack", CORES3_MASS + MASS["pwrcan"]),
             item("roller_fixed", MASS["roller485"])]

    def total(items):
        mass = sum(m for m, _ in items)
        return mass, sum(m * c for m, c in items) / mass
    tilt_mass, tilt_center = total(tilting)
    arm = np.hypot(tilt_center[1], tilt_center[2] - g.AXIS_Z)
    cradle_torque = tilt_mass * arm / 1e4                        # kgf cm
    phone_torque = PHONE_MASS * PHONE_OFFSET / 1e4
    # Half of the tilting weight slides in the saddle.
    saddle_torque = FRICTION * (tilt_mass + PHONE_MASS) / 2 * g.JOURNAL_RADIUS / 1e4
    turn_mass, turn_center = total(turning)
    fixed_mass, fixed_center = total(fixed)
    radius = math.hypot(turn_center[0], turn_center[1])
    mass = turn_mass + fixed_mass
    height = (turn_mass * turn_center[2] + fixed_mass * fixed_center[2]) / mass
    worst, push = 90.0, math.inf
    for pan in range(0, 360, 5):
        angle = math.radians(pan)
        x = (fixed_mass * fixed_center[0] + turn_mass * radius * math.cos(angle)) / mass
        y = (fixed_mass * fixed_center[1] + turn_mass * radius * math.sin(angle)) / mass
        margin = min(g.PLATE_X - abs(x), y - g.PLATE_Y[0], g.PLATE_Y[1] - y)
        worst = min(worst, math.degrees(math.atan2(margin, height)))
        push = min(push, mass / 1000 * GRAVITY * margin / g.AXIS_Z)
    return {
        "phone_mass_g": PHONE_MASS,
        "rotating_mass_g": round(turn_mass),
        "tilting_parts_without_phone_g": round(tilt_mass),
        "cradle_torque_kgfcm": round(cradle_torque, 2),
        "phone_offset_torque_kgfcm": round(phone_torque, 2),
        "saddle_friction_torque_kgfcm": round(saddle_torque, 2),
        "servo_stall_ratio": round((cradle_torque + phone_torque + saddle_torque) / SERVO_TORQUE, 2),
        "total_mass_g": round(mass), "center_of_mass_height_mm": round(float(height)),
        "min_tip_angle_deg": round(worst, 1),
        "push_at_phone_centre_to_tip_N": round(push, 1),
    }


def scene(width=71.5, thickness=8.0):
    """All parts and envelopes in the stand frame for a phone of the given size."""
    apex = (width + thickness) / 2
    screw = g.screw().rotate((0, 0, 0), (1, 0, 0), screw_angle(apex)).translate((0, g.SCREW_Y, 0))
    parts = {"base": g.base(), "race-lower": g.race_lower(),
             "race-upper": g.race_upper(), "turntable": g.turntable(), "rollers": rollers(), "bolts": bolts(),
             "yoke": g.yoke(),
             "frame": raise_to_axis(g.frame()), "screw": raise_to_axis(screw),
             "knob": raise_to_axis(g.knob().translate((0, g.SCREW_Y, 0))),
             "jaw-left": raise_to_axis(g.jaw(-1, apex)), "jaw-right": raise_to_axis(g.jaw(1, apex)),
             "stack": stack(), "roller_fixed": roller_fixed(), "roller_rotor": roller_rotor(),
             "servo": servo(), "wheel": raise_to_axis(wheel()),
             "phone": raise_to_axis(phone(width, thickness)), **plugs()}
    return parts


def assembly_report():
    parts = scene()
    overlaps = interference(parts)
    clamp = clamp_checks()

    clouds = {name: points(parts[name]) for name in
              ("base", "race-lower", "race-upper", "bolts", "turntable", "stack", "yoke", "servo", "frame", "port_a_plug",
               "dc_plug", "rs485_plug")}
    wide = raise_to_axis(phone(g.PHONE_WIDTHS[1], g.PHONE_THICKNESS[1]))
    jaws = [raise_to_axis(g.jaw(side, g.APEX_RANGE[1])) for side in (-1, 1)]
    clouds["phone"] = points(wide, 2.0)
    clouds["jaws"] = np.concatenate([points(j) for j in jaws])

    # Pan: everything above the Roller485 against everything fixed.
    turning = {n: clouds[n] for n in ("turntable", "yoke", "servo")}
    # Tilting parts reach any point within their radius of the tilt axis.
    lowest = g.AXIS_Z - max(float(np.hypot(c[:, 1], c[:, 2] - g.AXIS_Z).max())
                            for c in (clouds["frame"], clouds["phone"], clouds["jaws"]))
    fixed = {n: swept(clouds[n], 2) for n in
             ("base", "race-lower", "race-upper", "bolts", "stack", "port_a_plug", "dc_plug", "rs485_plug")}
    pan = {}
    for name, cloud in turning.items():
        moving = swept(cloud, 2)
        for other, still in fixed.items():
            pan[f"{name} / {other}"] = gap(moving, still)
    highest = max(float(still[:, 1].max()) for still in fixed.values())
    pan["tilting parts / highest fixed point"] = round(lowest - highest, 1)

    # Tilt: cradle and phone against the yoke and the servo, for any angle.
    def about_axis(cloud):
        return swept(cloud - np.array([0, 0, g.AXIS_Z]), 0)
    tilt = {f"{a} / {b}": gap(about_axis(clouds[a]), about_axis(clouds[b]))
            for a in ("frame", "jaws", "phone") for b in ("yoke", "servo")}

    wires, load = cable(), balance(parts)
    strength, arms = structure(load["tilting_parts_without_phone_g"]), motor_arms()
    report = {"overlap_mm3": overlaps, "clamp_by_groove_position_mm": clamp,
              "pan_clearance_any_angle_mm": pan, "tilt_clearance_any_angle_mm": tilt,
              "servo_cable": wires, "balance": load,
              "yoke_structure": strength, "motor_coupling": arms,
              "race_bolt_thread_gap_mm": bolt_thread_gap()}
    problems = [k for k, v in overlaps.items() if v > 0.5]
    problems += [f"clamp at {k}" for k, v in clamp.items()
                 if v["jaw_frame_overlap_mm3"] > 0.5 or v["thread_gap_mm"] < 0.15]
    problems += [k for k, v in pan.items() if v < (MIN_RACE_CLEARANCE if "race" in k else MIN_CLEARANCE)]
    problems += [k for k, v in tilt.items() if v < g.PIVOT_GAP - 0.3]
    if wires["taut_max_mm"] + 10 > CABLE_FREE or wires["total_mm"] > 2 * EXTENSION:
        problems.append("servo cable length")
    if report["race_bolt_thread_gap_mm"] < 0.15:
        problems.append("race bolt thread")
    if strength["weight"]["phone_centre_moves_mm"] > MAX_SAG:
        problems.append("sag")
    for name, case in strength.items():
        if case["stress_MPa"] > ALLOWED_STRESS or case["phone_centre_moves_mm"] > MAX_PUSH_DEFLECTION:
            problems.append(f"yoke strength: {name}")
    if load["servo_stall_ratio"] > 0.35:
        problems.append("servo torque")
    if arms["motor_load_at_0.3mm_error_N"] > MAX_MOTOR_LOAD:
        problems.append("motor coupling")
    if load["min_tip_angle_deg"] < MIN_TIP_ANGLE:
        problems.append("tipping")
    if problems:
        import json
        raise ValueError("Assembly checks failed: " + "; ".join(problems) + "\n"
                         + json.dumps(report, indent=1))
    return report
