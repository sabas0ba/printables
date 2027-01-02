"""typedsolid models of the assembly: fasteners, tool access, order of removal, motion.

Each model lists the steps of taking its parts apart; the assembly order is the
reverse. Tools are cylinders swept out of the assembly at the step where they
are used. Threads and teeth are left out: a thread is its pilot hole, the worm
wheel a plain disc below the tooth roots.
"""

from typedsolid import (Assembly, Box, Clearance, Cylinder, Fastener, Fdm, Joint, Keepout, ManufacturingPlan, Model, Move,
                        Orientation, Part, Placement, Policy, PrismaticJoint, Release, RevoluteJoint, Screw,
                        SelfTapping, Step, Sweep)

import drive as d
import frame as f
import ports

RULES = ("valid_solid", "single_solid", "part_interference", "access_clearance", "disassembly_path",
         "disassembly_separation", "fastener_fit", "fastener_release", "mechanism_motion", "keepout_clearance")
PRINTED_BOLT = Screw(length_mm=d.BOLT_LENGTH, major_mm=d.BOLT_MAJOR, head_mm=d.BOLT_HEAD)
# The coin slot is 13 mm wide and a hexagon of 13 mm is 15 mm over its corners.
BOLT_TOOL = 15.4
HEX_KEY = 5.0                  # room for a straight driver on an M3 screw
WHEEL_BLANK = d.WHEEL_RADIUS - 1.2 * d.MODULE - 0.1
DEC = Placement(origin=(f.DEC_X, 0.0, f.DEC_Z), z_dir="minus_x", turn_deg=270)


def moved(features, x, y, z, place=None):
    result = Placement(origin=(x, y, z)).features(features)
    return place.features(result) if place else result


def printed_bolt(id, base, clamp, direction, center, seat, joint, after=None):
    """A printed bolt; clamp is empty for slotted holes, whose edge is not a full ring."""
    return Fastener(id=id, base=base, clamp=clamp, direction=direction, center=center, seat_mm=seat, joint_mm=joint,
                    screw=PRINTED_BOLT, through_mm=d.BOLT_HOLE, anchor=SelfTapping(d.BOLT_PILOT),
                    min_engagement_mm=9.0, min_boss_wall_mm=1.5, release=Release(after_step=after))


def tool(id, axis, center, radius, start, direction, after=None):
    """A straight tool leaving along direction from the head at start."""
    sign = 1 if direction.startswith("plus") else -1
    span = tuple(sorted((start, start + sign * 5.0)))
    return Sweep(id=id, direction=direction, shape=Cylinder(axis, center, radius, span), after_step=after)


def out(id, parts, *path):
    return Step(id=id, parts=parts, path=tuple(Move(direction, distance) for direction, distance in path))


def drive_model(name, head):
    """One complete drive on its head."""
    d = f.DRIVES[name]
    axis = (-d.CENTRE, d.WHEEL_Z)
    rear = d.corner_plane(name) - d.MOTOR_CORNER
    offset = 10.0 / 2 ** 0.5        # M3 screws on a circle of 20 mm
    parts = {
        "head": head,
        "cap": d.bearing_cap(),
        "spindle": d.spindle_core(f.TENON, f.TENON_FLAT, f.JOINT_CIRCLE, f.SHAFT_BORE, f.JOINT_SEAT, f.HEAD[0], WHEEL_BLANK),
        "carrier": d.carrier(name),
        "worm": moved(d.worm_core(), 0.0, *axis),
        "clamp": moved(d.motor_clamp(), rear, *axis),
        "coupler": moved(d.coupler(), d.COUPLER_FACE, *axis),
        "motor": d.motor(name),
    }
    fasteners = [printed_bolt(f"cap_{k}", "head", ("cap",), "minus_y", (x, z), d.CAP_EAR, d.BODY_Y[1])
                 for k, (x, z) in enumerate(d.CAP_BOLTS)]
    # Slotted: the carrier moves under these two while the mesh is set.
    fasteners += [printed_bolt(f"carrier_{k}", "head", (), "plus_z", (x, y), d.RAIL[1], d.FACE_Z, "spindle_out")
                  for k, (x, y) in enumerate(d.CARRIER_BOLTS)]
    tools = [tool(f"cap_tool_{k}", "y", (x, z), BOLT_TOOL / 2, d.CAP_EAR + 0.1, "plus_y")
             for k, (x, z) in enumerate(d.CAP_BOLTS)]
    # The mesh is set with the wheel in place, so these must be free in the complete drive.
    tools += [tool(f"carrier_tool_{k}", "z", (x, y), BOLT_TOOL / 2, d.RAIL[1] - 0.1, "minus_z")
              for k, (x, y) in enumerate(d.CARRIER_BOLTS)]
    tools.append(tool("bushing_tool", "z", d.BUSHING_AT, 9.9, d.RAIL[1] - 0.1, "minus_z"))
    tools += [tool(f"clamp_tool_{k}", "x", (axis[0] + y, axis[1] + z), HEX_KEY / 2, rear - d.CLAMP_THICKNESS - 0.1, "minus_x")
              for k, (y, z) in enumerate(d.CLAMP_SCREWS)]
    tools += [tool(f"output_tool_{i}{j}", "x", (axis[0] + y, axis[1] + z), HEX_KEY / 2,
                   d.COUPLER_FACE + d.COUPLER[0] + 0.1, "plus_x", "carrier_off")
              for i, y in enumerate((-offset, offset)) for j, z in enumerate((-offset, offset))]
    steps = (
        out("cap_off", ("cap",), ("plus_y", "exit")),
        out("spindle_out", ("spindle",), ("plus_y", "exit")),
        out("head_off", ("head",), ("plus_z", "exit")),
        out("clamp_off", ("clamp",), ("minus_x", "exit")),
        out("worm_out", ("worm",), ("plus_y", "exit")),
        out("carrier_off", ("carrier",), ("plus_x", "exit")),
    )
    return Model(parts=tuple(Part(k, tuple(v)) for k, v in parts.items()), fasteners=tuple(fasteners),
                 sweeps=tuple(tools), assembly=Assembly(steps=steps),
                 policy=Policy(voxel_mm=0.5, required=RULES))


def arm_model():
    """Arm, declination head and the two driven joints, polar frame."""
    # The tenon and its socket are left out: a socket with two flats is not a sum of plain cuts.
    dec = f.DECLINATION
    dec_spindle, polar_spindle = (w.spindle_core(0.1, f.TENON_FLAT, f.JOINT_CIRCLE, f.SHAFT_BORE, 0.0, f.HEAD[0], WHEEL_BLANK) for w in (dec, d))
    parts = {
        "arm": f.arm(),
        "dec_head": DEC.features(f.dec_head()),
        "dec_cap": DEC.features(dec.bearing_cap()),
        "dec_spindle": DEC.features(dec_spindle),
        "dec_carrier": DEC.features(dec.carrier("roller485")),
        "polar_spindle": polar_spindle,
    }
    seat = d.AXIAL_PLAY + f.ARM_RECESS
    offset = f.JOINT_CIRCLE / 2 ** 0.5
    corners = [(x, y) for x in (-offset, offset) for y in (-offset, offset)]
    fasteners = [printed_bolt(f"arm_{k}", "dec_head", ("arm",), "plus_z", (f.DEC_X - deep, -x), seat,
                              d.AXIAL_PLAY + f.ARM_THICKNESS, "polar_shaft_off")
                 for k, (x, deep) in enumerate(f.ARM_BOLTS)]
    tools = [tool(f"arm_tool_{k}", "z", (f.DEC_X - deep, -x), BOLT_TOOL / 2, seat - 0.1, "minus_z", "polar_shaft_off")
             for k, (x, deep) in enumerate(f.ARM_BOLTS)]
    tools += [tool(f"polar_joint_tool_{k}", "z", (x, y), f.HEAD[0] / 2 - 0.1, f.JOINT_SEAT - 3.3 - 5.0, "minus_z")
              for k, (x, y) in enumerate(corners)]
    # Along the declination shaft: the wheel side points to +x.
    tools += [tool(f"dec_joint_tool_{k}", "x", (y, f.DEC_Z + z), f.HEAD[0] / 2 - 0.1, f.DEC_X - f.JOINT_SEAT + 3.3 + 5.0, "plus_x")
              for k, (y, z) in enumerate(corners)]
    steps = (out("polar_shaft_off", ("polar_spindle",), ("minus_z", "exit")),
             out("arm_off", ("arm",), ("minus_z", "exit")))
    return Model(parts=tuple(Part(k, tuple(v)) for k, v in parts.items()), fasteners=tuple(fasteners),
                 sweeps=tuple(tools), assembly=Assembly(steps=steps), policy=Policy(voxel_mm=0.5, required=RULES))


def control_model():
    """Rail and stand of CoreS3 on the base: adjustment, tools and every port."""
    left, screen, bottom = f.STACK_X - f.STACK_WIDTH / 2, f.SCREEN_Y, f.STACK_Z

    def place(ranges):
        (x0, x1), (y0, y1), (z0, z1) = ranges
        return Box((left + x0, screen + y0, bottom + z0), (left + x1, screen + y1, bottom + z1))

    # Base DIN without its groove: the part in front of the rail, and the end blocks above and below.
    floor = f.STACK_DEPTH - ports.GROOVE_DEPTH
    low, high = ports.GROOVE_LOW, ports.GROOVE_LOW + ports.GROOVE_WIDTH
    body = {"cores3": ((0, 54), (0, floor), (0, 54)), "block_low": ((0, 54), (floor, f.STACK_DEPTH), (0, low)),
            "block_high": ((0, 54), (floor, f.STACK_DEPTH), (high, 54))}
    parts = {"base": f.base(), "stand": f.core_stand(), "rail": f.core_rail()}
    wall, foot = f.STAND_FACE + f.STAND_WALL, f.STAND_TOP + f.STAND_FOOT_T
    xs = [f.STACK_X + dx for dx in f.STAND_BOLTS]
    fasteners = [printed_bolt(f"foot_{k}", "base", (), "minus_z", (x, f.STAND_FOOT_Y), foot, f.STAND_TOP, "rail_off")
                 for k, x in enumerate(f.STAND_BOLTS)]
    fasteners += [printed_bolt(f"wall_{k}", "rail", (), "minus_y", (x, f.HOLDER_BOLT), wall, f.STAND_FACE) for k, x in enumerate(xs)]
    tools = [tool(f"foot_tool_{k}", "z", (x, f.STAND_FOOT_Y), BOLT_TOOL / 2, foot + 0.1, "plus_z") for k, x in enumerate(f.STAND_BOLTS)]
    tools += [tool(f"wall_tool_{k}", "y", (x, f.HOLDER_BOLT), BOLT_TOOL / 2, wall + 0.1, "plus_y") for k, x in enumerate(xs)]
    head = f.RAIL_Y + f.INSERT_SCREW - f.INSERT_GRIP
    tools += [tool(f"insert_tool_{k}", "y", (f.STACK_X + dx, bottom + f.STACK_WIDTH / 2), HEX_KEY / 2, head + 0.1, "plus_y")
              for k, dx in enumerate((-ports.INSERTS / 2, ports.INSERTS / 2))]
    ways = {"left": "minus_x", "right": "plus_x", "bottom": "minus_z", "top": "plus_z"}
    for k, port in enumerate(ports.PORTS):
        start = place(ports.corridor(port, 5.0))
        tools.append(Sweep(id=f"port_{k}", direction=ways[port.side], shape=start, distance_mm=port.straight + port.bend - 5.0))
    steps = (out("rail_off", ("rail",), ("minus_y", "exit")), out("stand_off", ("stand",), ("plus_z", "exit")))
    joints = (Joint("up_down", part="rail", base="stand", kind=PrismaticJoint("plus_z", (-f.HOLDER_RANGE, f.HOLDER_RANGE))),)
    return Model(parts=tuple(Part(k, tuple(v)) for k, v in parts.items()),
                 keepouts=tuple(Keepout(k, place(v), Clearance(default=0.0), attached_to="rail") for k, v in body.items()),
                 fasteners=tuple(fasteners), sweeps=tuple(tools), assembly=Assembly(steps=steps), joints=joints,
                 policy=Policy(voxel_mm=0.5, required=RULES))


MODELS = {
    "polar-drive": lambda: drive_model("rollercan-lite", f.polar_head()),
    "dec-drive": lambda: drive_model("roller485", f.dec_head()),
    "arm": arm_model,
    "control": control_model,
}


# Print process of the parts, for the checks of the finished STL files --------------------------

FDM = Fdm(min_wall_mm=0.8, overhang_angle_deg=45.0, bridge_max_mm=10.0)
PLAN = ManufacturingPlan(id="fdm", process=FDM, orientation=Orientation(up="plus_z"),
                         source="0.4 mm nozzle, PLA or PETG; bridges up to 10 mm are printed without support")
