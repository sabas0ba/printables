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
    tools.append(tool("bushing_tool", "z", (0.0, d.BUSHING_Y), 12.0, d.FACE_Z - d.BUSHING[2] - 0.1, "minus_z"))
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
    dec_spindle = d.spindle_core(0.1, f.TENON_FLAT, f.JOINT_CIRCLE, f.SHAFT_BORE, 0.0, f.HEAD[0], WHEEL_BLANK)
    parts = {
        "arm": f.arm(),
        "dec_head": DEC.features(f.dec_head()),
        "dec_cap": DEC.features(d.bearing_cap()),
        "dec_spindle": DEC.features(dec_spindle),
        "dec_carrier": DEC.features(d.carrier("roller485")),
        "polar_spindle": dec_spindle,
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


# Plugs of PwrCAN in the stack's frame: the sizes are estimates.
def control_model():
    """Holder and stand of CoreS3 on the base: adjustment, tools and room for plugs."""
    centre, screen, bottom = f.holder_frame()
    half = f.STACK_WIDTH / 2
    stack = Box((centre - half, screen, bottom), (centre + half, screen + f.STACK_DEPTH, bottom + f.STACK_WIDTH))
    parts = {"base": f.base(), "stand": f.core_stand(), "holder": f.core_holder()}
    wall = f.STAND_Y + f.STAND_WALL
    foot = f.STAND_TOP + f.STAND_FOOT_T
    xs = [f.STACK_X + dx for dx in f.STAND_BOLTS]
    fasteners = [printed_bolt(f"foot_{k}", "base", (), "minus_z", (x, f.STAND_FOOT_Y), foot, f.STAND_TOP, "holder_off")
                 for k, x in enumerate(xs)]
    fasteners += [printed_bolt(f"wall_{k}", "holder", (), "minus_y", (x, bottom + f.HOLDER_BOLT), wall, f.STAND_Y)
                  for k, x in enumerate(xs)]
    tools = [tool(f"foot_tool_{k}", "z", (x, f.STAND_FOOT_Y), BOLT_TOOL / 2, foot + 0.1, "plus_z", "holder_off")
             for k, x in enumerate(xs)]
    tools += [tool(f"wall_tool_{k}", "y", (x, bottom + f.HOLDER_BOLT), BOLT_TOOL / 2, wall + 0.1, "plus_y") for k, x in enumerate(xs)]
    west = Box((centre - half - 5.0, screen + 15.5, bottom + 4.0), (centre - half, screen + 28.7, bottom + 50.0))
    top = Box((centre - 20.0, screen + 15.5, bottom + f.STACK_WIDTH), (centre + 2.0, screen + 28.7, bottom + f.STACK_WIDTH + 5.0))
    tools += [Sweep(id="west_plugs", direction="minus_x", shape=west, distance_mm=50.0),
              Sweep(id="xt30_plug", direction="plus_z", shape=top, distance_mm=35.0)]
    # Lifted by 10 mm the stack leaves over the lip to the south.
    way = Box((centre - half, screen - 60.0, bottom + 10.0), (centre + half, screen + f.STACK_DEPTH, bottom + f.STACK_WIDTH + 11.0))
    tools.append(Sweep(id="cores3_way", direction="minus_y", shape=way, distance_mm=20.0))
    steps = (out("holder_off", ("holder",), ("minus_y", "exit")), out("stand_off", ("stand",), ("plus_z", "exit")))
    joints = (Joint("up_down", part="holder", base="stand",
                    kind=PrismaticJoint("plus_z", (-f.HOLDER_RANGE, f.HOLDER_RANGE))),
              )
    return Model(parts=tuple(Part(k, tuple(v)) for k, v in parts.items()),
                 keepouts=(Keepout("cores3", stack, Clearance(default=0.3), attached_to="holder"),),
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
