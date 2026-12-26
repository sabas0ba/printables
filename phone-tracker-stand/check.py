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
ROLLER_MAX_LOAD = 500.0        # g, "maximum load" in the specification
SERVO_TORQUE = 1.6             # kgf cm at 4.8 V (stall)
PHONE_OFFSET = 7.0             # mm, allowed misplacement along the phone
CABLE_RADIUS = 2.0
CABLE_FREE = 110.0             # mm of cable between the rear post and the neck
EXTENSION = 300.0              # mm, one of the two extension cables of the kit
PAN_RANGE = 180.0
MIN_CLEARANCE = 1.5
MIN_TIP_ANGLE = 15.0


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
    x1 = g.EAR_OUT + g.SERVO_HEIGHT
    x0 = x1 - g.SERVO_BODY
    z0 = g.AXIS_Z - g.SERVO_SHAFT_END
    y1 = g.SERVO_SHAFT_BACK
    body = g.box((x0, x1), (y1 - g.SERVO_DEPTH, y1), (z0, z0 + g.SERVO_LENGTH))
    lead = g.box((x1 - 6.5, x1 - 2), (-4, 3), (z0 - 10, z0))
    return body.union(lead)


def wheel():
    """Servo wheel, turning with the cradle (relative to the tilt axis)."""
    return (g.cylinder("x", (g.EAR_OUT, 0, 0), g.WHEEL_DIAMETER, 6.2)
            .union(g.cylinder("x", (g.EAR_OUT + 6.2, 0, 0), 8, 2.5)))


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
    pairs = [("base", "stack"), ("base", "roller_fixed"), ("base", "ring"),
             ("ring", "roller_fixed"), ("ring", "roller_rotor"), ("yoke", "roller_rotor"),
             ("yoke", "servo"), ("yoke", "frame"), ("servo", "frame"), ("yoke", "wheel"),
             ("stack", "roller_fixed"), ("stack", "roller_rotor"), ("stack", "ring")]
    pairs += [("base", name) for name in plugs()] + [("ring", "roller_plug")]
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
    half, cut = g.NECK + CABLE_RADIUS, 4.0
    corners = [(half, half - cut), (half - cut, half), (cut - half, half), (-half, half - cut),
               (-half, cut - half), (cut - half, -half), (half - cut, -half), (half, cut - half)]
    angle = math.radians(pan)
    cos, sin = math.cos(angle), math.sin(angle)
    neck = [(x * cos - y * sin, x * sin + y * cos) for x, y in corners]
    exit_point = (-half * sin, half * cos)
    post = (0.0, 52.0 - CABLE_RADIUS)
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
    return math.hypot(direct, 60.0 - 34.0)


def cable():
    lengths = [taut_length(a) for a in np.arange(-PAN_RANGE, PAN_RANGE + 1, 5)]
    port = np.array([g.PORT_A_X, -20.0, 60.0])
    fixed = (np.linalg.norm(np.array([46.0, 0, 34]) - port)
             + np.linalg.norm(np.array([0.0, 54, 34]) - np.array([48.0, 0, 34])))
    moving = (g.BEAM_Z - 60) + (g.ear_x() - g.NECK) + (g.AXIS_Z - g.SERVO_SHAFT_END - g.BEAM_Z)
    return {"taut_neutral_mm": round(taut_length(0)), "taut_max_mm": round(max(lengths)),
            "free_length_mm": CABLE_FREE,
            "fixed_side_mm": round(float(fixed)), "moving_side_mm": round(float(moving)),
            "total_mm": round(float(fixed + CABLE_FREE + moving)),
            "available_extensions_mm": 2 * EXTENSION}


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
    turning = tilting + [item("yoke"), item("servo", MASS["servo_kit_half"]),
                         item("phone", PHONE_MASS)]
    fixed = [item("base", solid=False), item("ring", solid=False),
             item("stack", CORES3_MASS + MASS["pwrcan"]),
             item("roller_fixed", MASS["roller485"])]

    def total(items):
        mass = sum(m for m, _ in items)
        return mass, sum(m * c for m, c in items) / mass
    tilt_mass, tilt_center = total(tilting)
    arm = np.hypot(tilt_center[1], tilt_center[2] - g.AXIS_Z)
    cradle_torque = tilt_mass * arm / 1e4                        # kgf cm
    phone_torque = PHONE_MASS * PHONE_OFFSET / 1e4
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
        "phone_mass_limit_by_roller_g": round(ROLLER_MAX_LOAD - turn_mass + PHONE_MASS),
        "tilting_parts_without_phone_g": round(tilt_mass),
        "cradle_torque_kgfcm": round(cradle_torque, 2),
        "phone_offset_torque_kgfcm": round(phone_torque, 2),
        "servo_stall_ratio": round((cradle_torque + phone_torque) / SERVO_TORQUE, 2),
        "total_mass_g": round(mass), "center_of_mass_height_mm": round(float(height)),
        "min_tip_angle_deg": round(worst, 1),
        "push_at_phone_centre_to_tip_N": round(push, 1),
    }


def scene(width=71.5, thickness=8.0):
    """All parts and envelopes in the stand frame for a phone of the given size."""
    apex = (width + thickness) / 2
    screw = g.screw().rotate((0, 0, 0), (1, 0, 0), screw_angle(apex)).translate((0, g.SCREW_Y, 0))
    parts = {"base": g.base(), "ring": g.ring(), "yoke": g.yoke(),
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
              ("base", "ring", "stack", "yoke", "servo", "frame", "port_a_plug",
               "dc_plug", "rs485_plug")}
    wide = raise_to_axis(phone(g.PHONE_WIDTHS[1], g.PHONE_THICKNESS[1]))
    jaws = [raise_to_axis(g.jaw(side, g.APEX_RANGE[1])) for side in (-1, 1)]
    clouds["phone"] = points(wide, 2.0)
    clouds["jaws"] = np.concatenate([points(j) for j in jaws])

    # Pan: everything above the Roller485 against everything fixed.
    turning = {"yoke": clouds["yoke"], "servo": clouds["servo"]}
    # Tilting parts reach any point within their radius of the tilt axis.
    lowest = g.AXIS_Z - max(float(np.hypot(c[:, 1], c[:, 2] - g.AXIS_Z).max())
                            for c in (clouds["frame"], clouds["phone"], clouds["jaws"]))
    fixed = {n: swept(clouds[n], 2) for n in
             ("base", "ring", "stack", "port_a_plug", "dc_plug", "rs485_plug")}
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
    report = {"overlap_mm3": overlaps, "clamp_by_groove_position_mm": clamp,
              "pan_clearance_any_angle_mm": pan, "tilt_clearance_any_angle_mm": tilt,
              "servo_cable": wires, "balance": load}
    problems = [k for k, v in overlaps.items() if v > 0.5]
    problems += [f"clamp at {k}" for k, v in clamp.items()
                 if v["jaw_frame_overlap_mm3"] > 0.5 or v["thread_gap_mm"] < 0.15]
    problems += [k for k, v in pan.items() if v < MIN_CLEARANCE]
    problems += [k for k, v in tilt.items() if v < g.PIVOT_GAP - 0.3]
    if wires["taut_max_mm"] + 10 > CABLE_FREE or wires["total_mm"] > 2 * EXTENSION:
        problems.append("servo cable length")
    if load["rotating_mass_g"] > ROLLER_MAX_LOAD:
        problems.append("Roller485 load")
    if load["servo_stall_ratio"] > 0.35:
        problems.append("servo torque")
    if load["min_tip_angle_deg"] < MIN_TIP_ANGLE:
        problems.append("tipping")
    if problems:
        import json
        raise ValueError("Assembly checks failed: " + "; ".join(problems) + "\n"
                         + json.dumps(report, indent=1))
    return report
