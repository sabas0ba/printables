"""typedsolid model of one axis drive: V-block bearing, worm carrier and motor.

Drive frame: z is the output shaft, its shoulder at z = 0 and the wheel below;
the worm lies along x at y = -CENTRE, the motor at its -x end. Both axes use the
same parts except for the head, which holds the drive on the hinge or on the arm.
"""

import math
from pathlib import Path
from types import ModuleType

from typedsolid import Box, Chamfer, Cylinder, Feature


# Motors. Both have the same 40 x 40 body with corner faces 12 mm above the
# bottom and a 41 mm rotor; the output face is 30 or 40 mm above the bottom.
MOTOR_BODY, MOTOR_CORNER, MOTOR_ROTOR = 40.0, 12.0, 41.0
MOTOR_FIT = 0.25
MOTOR_FACE = {"rollercan-lite": 30.0, "roller485": 40.0}

# Worm drive.
MODULE, TEETH, WORM_PITCH_DIAMETER = 1.25, 60, 9.2
WHEEL_RADIUS = MODULE * TEETH / 2
WHEEL_WIDTH = 12.0
CENTRE = WHEEL_RADIUS + WORM_PITCH_DIAMETER / 2 + 0.10
CENTRE_RANGE = 0.8             # the eccentric bushing moves the carrier this far each way
WORM_HALF = 15.0
WORM_COLLAR = (16.5, 19.7, 7.5)      # start, end, radius of the thrust shoulders
WORM_JOURNAL = (7.0, 5.0, 29.5)       # radius at the coupling and at the tip, end
JOURNAL_FIT = 0.15             # radius
THRUST_PLAY = 0.15             # at each end
HUB = (-36.2, -30.0, 13.0)     # start, end, radius
TONGUE = (7.0, 24.0, 4.2)      # width, length, depth of the coupling
TONGUE_FIT = 0.15
COUPLER_FACE = -41.5           # output face of the motor
COUPLER = (5.0, 19.0)          # thickness, radius

# Output shaft in a V block.
SHAFT_R = 15.0
AXIAL_PLAY = 0.2
BEARING = globals().get("BEARING", 72.0)     # length of the journal; variant() makes another
LAND = 14.0                    # length of the V at each end; relieved between
WHEEL_Z = -(BEARING + AXIAL_PLAY + WHEEL_WIDTH / 2)
V_HALF = 15.4                  # half width of the slot above the V
V_APEX = -SHAFT_R * math.sqrt(2)
BODY_X = 29.5
BODY_Y = (-27.0, 4.0)
CAP_GAP = 0.6                  # travel of the cap when its bolts are tightened
CAP_X, CAP_EAR, CAP_TOP = 30.3, 20.0, 27.0
CAP_HUMP = 15.6
CAP_BOLTS = tuple((x, z) for x in (-23.5, 23.5) for z in (10.0 - BEARING, -10.0))
TIP_Z = -36.0                  # height of the latitude bolts, whose tips the cap must clear
POINTER_TAB = ((-15.0, 3.0), 39.0, -8.0)

# Column behind the worm and the carrier that slides on its face.
COLUMN_X, FACE_Z = 28.0, 8.0 - BEARING
CARRIER_Y = -CENTRE - 31.0
RAIL = (CARRIER_Y + 24.1, FACE_Z - 10.0)   # top y, seat z of the bolts
CARRIER_BOLTS = ((9.7, CARRIER_Y + 12.05),)          # in a slot along y
# Eccentric bushing around the second bolt: it turns in a slot along x and so moves the carrier along y.
BUSHING = (7.5, 1.0, 9.7)      # radius, eccentricity, length
BUSHING_AT = (-9.0, CARRIER_Y + 12.05)
BUSHING_HEAD = (17.0, 5.0)     # hexagon across its flats, height; clamps the carrier
COLUMN_Y = CARRIER_Y - 1.6
BOX_HALF = 31.0                # motor box, along z
BOX_TOP = -CENTRE + 27.0
BOX_FRONT = 4.0
CLAMP_SCREWS = ((-18.0, -25.0), (18.0, 25.0))    # (y, z) from the motor axis
CLAMP_PRELOAD = 0.3
CLAMP_THICKNESS = 4.0
CLAMP_HOOK = (12.0, 8.0, 3.5)  # half width, reach, thickness
TIE_X, TIE_Z = (-58.0, -40.0), WHEEL_Z - 20.0  # slots for cable ties
SCREW_CLEARANCE = 3.4
NUT_FLATS, NUT_SLOT = 5.7, 2.8

# Printed bolts: thread envelope and core, pilot and clearance holes.
BOLT_MAJOR, BOLT_PILOT, BOLT_HOLE, BOLT_HEAD, BOLT_LENGTH = 9.2, 7.0, 10.0, 13.0, 26.0


def corner_plane(motor):
    """x of the motor's corner faces."""
    return COUPLER_FACE - (MOTOR_FACE[motor] - MOTOR_CORNER)


# Features ----------------------------------------------------------------------

def box(x, y, z):
    return Box((x[0], y[0], z[0]), (x[1], y[1], z[1]))


def add(id, shape, role="generic"):
    return Feature(id, shape, role, "add")


def cut(id, shape, role="generic"):
    return Feature(id, shape, role, "cut")


def tube(id, axis, center, radius, span):
    return cut(id, Cylinder(axis, center, radius, span), "mount")


def v_block(z, height):
    """Slot for the shaft: a V below, straight walls above; relieved between two lands."""
    low = V_APEX + V_HALF
    features = [cut("slot", box((-V_HALF, V_HALF), (low - 0.01, height), z)),
                cut("v_root", box((-2.0, 2.0), (V_APEX - 1.0, low), z))]
    for side, tag in ((1, "p"), (-1, "n")):
        toward = ("plus_x" if side > 0 else "minus_x", "minus_y")
        features.append(cut(f"v_{tag}", Chamfer("z", (0.0, low), (V_HALF, V_HALF), z, toward)))
        features.append(cut(f"v_relief_{tag}", Chamfer("z", (0.0, low), (V_HALF + 1.0, V_HALF + 1.0),
                                                       (LAND - BEARING, -LAND), toward)))
    return features


def head_core():
    """V block, column and all threads that the carrier and the cap use."""
    features = [
        add("body", box((-BODY_X, BODY_X), BODY_Y, (-BEARING, 0.0)), "base"),
        add("column", box((-COLUMN_X, COLUMN_X), (COLUMN_Y, BODY_Y[0] + 1), (FACE_Z, 0.0)), "base"),
        *v_block((-BEARING - 1, 1.0), 9.0),
        # Room between the arm bolts and the V block that only saves material.
        cut("column_window", box((-17.0, 17.0), (CARRIER_Y + 27.0, -29.0), (FACE_Z - 1, 1.0))),
    ]
    for k, (x, z) in enumerate(CAP_BOLTS):
        features.append(tube(f"cap_thread_{k}", "y", (x, z), BOLT_PILOT / 2, (-14.0, BODY_Y[1] + 1)))
    for k, (x, y) in enumerate(CARRIER_BOLTS):
        features.append(tube(f"carrier_thread_{k}", "z", (x, y), BOLT_PILOT / 2, (FACE_Z - 1, FACE_Z + 18)))
    features.append(tube("bushing_thread", "z", BUSHING_AT, BOLT_PILOT / 2, (FACE_Z - 1, FACE_Z + 19)))
    return features


def bearing_cap():
    """Presses the shaft into the V; also carries the pointer of the hour scale."""
    low = BODY_Y[1] + CAP_GAP
    (x0, x1), reach, tab = POINTER_TAB
    features = [
        add("ears", box((-CAP_X, CAP_X), (low, CAP_EAR), (-BEARING, 0.0)), "base"),
        add("hump", box((-CAP_HUMP, CAP_HUMP), (low, CAP_TOP), (-BEARING, 0.0)), "base"),
        add("pointer", box((x0, x1), (CAP_TOP - 1, reach), (tab, 0.0))),
        cut("slot", box((-V_HALF, V_HALF), (low - 1, SHAFT_R), (-BEARING - 1, 1.0))),
    ]
    for side, tag in ((1, "p"), (-1, "n")) if BEARING > 50 else ():   # the tips of the latitude lock bolts end here
        features.append(cut(f"tip_{tag}", box(tuple(sorted((side * 28.3, side * 31.0))), (11.0, 21.0), (TIP_Z - 5.3, TIP_Z + 5.3))))
    for k, (x, z) in enumerate(CAP_BOLTS):
        features.append(tube(f"bolt_{k}", "y", (x, z), BOLT_HOLE / 2, (low - 1, CAP_EAR + 1)))
    return features


def slotted(id, x, y, radius, z):
    """Hole along z, longer by the adjustment range along y."""
    r = CENTRE_RANGE + 0.4
    return [cut(f"{id}_slot", box((x - radius, x + radius), (y - r, y + r), z)),
            tube(f"{id}_low", "z", (x, y - r), radius, z), tube(f"{id}_high", "z", (x, y + r), radius, z)]


def carrier(motor):
    """Worm bearings open toward the wheel, rail with slotted holes, and the motor box."""
    plane = corner_plane(motor)
    rear, front = plane - MOTOR_CORNER + CLAMP_PRELOAD, plane + BOX_FRONT
    low, high = WHEEL_Z - BOX_HALF, WHEEL_Z + BOX_HALF
    end = WORM_JOURNAL[2]
    inner = WORM_COLLAR[1] + THRUST_PLAY
    slab = CARRIER_Y + 7.0
    pocket = MOTOR_BODY / 2 + MOTOR_FIT
    features = [
        add("rail", box((-end, end), (CARRIER_Y, RAIL[0]), (RAIL[1], FACE_Z)), "base"),
        add("slab", box((rear, -end + 2), (CARRIER_Y, slab), (low, FACE_Z)), "base"),
        add("slab_high", box((rear, -end - 1), (CARRIER_Y, slab), (FACE_Z - 1, high)), "base"),
        add("box", box((rear, front), (CARRIER_Y, BOX_TOP), (low, high)), "wall"),
        # Motor: square pocket open on top, rotor opening with a 45 degree roof.
        cut("pocket", box((rear - 1, plane), (-CENTRE - pocket, BOX_TOP + 1), (WHEEL_Z - pocket, WHEEL_Z + pocket))),
        cut("rotor_pocket", Cylinder("x", (-CENTRE, WHEEL_Z), MOTOR_ROTOR / 2 + 0.6, (rear - 1, plane + 0.01))),
        cut("opening", Cylinder("x", (-CENTRE, WHEEL_Z), 21.5, (plane - 1, front + 1))),
        # Side with the plug.
        cut("plug", box((rear - 1, front + 1), (-CENTRE - 13, BOX_TOP + 1), (low - 1, WHEEL_Z - 14))),
    ]
    r = 21.5
    h0, h1 = r / math.sqrt(2), 1.05 * r
    w1 = r * math.sqrt(2) - h1
    roof = (plane - 1, front + 1)
    features.append(cut("roof", box(roof, (-CENTRE, BOX_TOP + 1), (WHEEL_Z - w1, WHEEL_Z + w1))))
    # Without the corner over the plug, which would stand alone.
    features.append(cut("corner", box(roof, (-CENTRE, BOX_TOP + 1), (low - 1, WHEEL_Z - w1))))
    for side, tag in ((1, "p"), (-1, "n")):
        features.append(cut(f"roof_{tag}", Chamfer("x", (-CENTRE + h0, WHEEL_Z + side * w1), (h1 - h0, h1 - h0),
                                                   roof, ("plus_y", "plus_z" if side > 0 else "minus_z"))))
        x = (inner, end) if side > 0 else (-end, -inner)
        bore = WORM_JOURNAL[1 if side > 0 else 0] + JOURNAL_FIT
        features += [
            add(f"bearing_{tag}", box(x, (CARRIER_Y, -CENTRE + 4.0), (WHEEL_Z - 11.5, FACE_Z)), "mount"),
            cut(f"bore_{tag}", Cylinder("x", (-CENTRE, WHEEL_Z), bore, (x[0] - 0.1, x[1] + 0.1)), "mount"),
            cut(f"mouth_{tag}", box((x[0] - 0.1, x[1] + 0.1), (-CENTRE, -CENTRE + 9), (WHEEL_Z - bore, WHEEL_Z + bore))),
        ]
    for k, (x, y) in enumerate(CARRIER_BOLTS):
        features += slotted(f"bolt_{k}", x, y, BOLT_HOLE / 2, (RAIL[1] - 1, FACE_Z + 1))
    (x, y), r = BUSHING_AT, BUSHING[0] + 0.1
    # Slot for the bushing, its upper corners at 45 degrees so that the bridge stays below 10 mm.
    wide, z, corner = r + 1.3, (RAIL[1] - 1, FACE_Z + 1), 4.0
    features += [cut("bushing", box((x - wide, x + wide), (y - r, y + r - corner), z)),
                 cut("bushing_top", box((x - wide + corner, x + wide - corner), (y, y + r), z))]
    for side, tag in ((1, "p"), (-1, "n")):
        features.append(cut(f"bushing_corner_{tag}", Chamfer(
            "z", (x + side * (wide - corner), y + r - corner), (corner, corner), z, ("plus_x" if side > 0 else "minus_x", "plus_y"))))
    if motor == "roller485":
        # Pairs of slots for cable ties: they hold wire bundles of any thickness.
        for k, x in enumerate(TIE_X):
            for side, tag in ((1, "p"), (-1, "n")):
                z = tuple(sorted((TIE_Z + side * 6.0, TIE_Z + side * 8.4)))
                features.append(cut(f"tie_{k}{tag}", box((x - 2.4, x + 2.4), (CARRIER_Y - 1, slab + 1), z)))
    for k, (dy, dz) in enumerate(CLAMP_SCREWS):
        y, z = -CENTRE + dy, WHEEL_Z + dz
        side = 1 if dz > 0 else -1
        features.append(tube(f"clamp_{k}", "x", (y, z), SCREW_CLEARANCE / 2, (rear - 1, rear + 12)))
        reach = sorted((z - side * NUT_FLATS / math.sqrt(3), z + side * 12))
        features.append(cut(f"nut_{k}", box((rear + 4.6, rear + 4.6 + NUT_SLOT),
                                            (y - NUT_FLATS / 2, y + NUT_FLATS / 2), reach)))
    return features


def motor_clamp():
    """Rear plate on the motor's back at x = 0, motor at +x; the hook holds the open top."""
    half, reach, thick = CLAMP_HOOK
    top = MOTOR_BODY / 2 + 0.1
    features = [
        add("plate", box((-CLAMP_THICKNESS, 0.0), (-24.0, top + thick), (-BOX_HALF, BOX_HALF)), "base"),
        add("hook", box((-CLAMP_THICKNESS, reach), (top, top + thick), (-half, half)), "rib"),
        cut("display", Cylinder("x", (0.0, 0.0), 17.0, (-9.0, 3.0))),
        cut("plug", box((-9.0, 1.0), (-14.0, 14.0), (-40.0, -10.0))),
    ]
    for k, (y, z) in enumerate(CLAMP_SCREWS):
        features.append(tube(f"screw_{k}", "x", (y, z), SCREW_CLEARANCE / 2, (-9.0, 1.0)))
    return features


def worm_core():
    """Worm without its thread, on its axis x."""
    start, stop, radius = WORM_COLLAR
    near, far, end = WORM_JOURNAL
    width, _, depth = TONGUE
    axis = (0.0, 0.0)
    return [
        add("root", Cylinder("x", axis, WORM_PITCH_DIAMETER / 2 - 1.2 * MODULE - 0.3, (-start - 1, start + 1)), "base"),
        add("collar_n", Cylinder("x", axis, radius, (-stop, -start)), "base"),
        add("collar_p", Cylinder("x", axis, radius, (start, stop)), "base"),
        add("journal_n", Cylinder("x", axis, near, (-end - 1, -stop + 1)), "mount"),
        add("journal_p", Cylinder("x", axis, far, (stop - 1, end)), "mount"),
        add("hub", Cylinder("x", axis, HUB[2], HUB[:2]), "mount"),
        cut("coupling", box((HUB[0] - 1, HUB[0] + depth + 0.3), (-20.0, 20.0),
                            (-width / 2 - TONGUE_FIT, width / 2 + TONGUE_FIT))),
    ]


def coupler():
    """Disc on the motor's output face, x = 0, with the tongue for the worm toward +x."""
    thickness, radius = COUPLER
    width, length, depth = TONGUE
    reach = HUB[0] - COUPLER_FACE + depth
    return [
        add("disc", Cylinder("x", (0.0, 0.0), radius, (0.0, thickness)), "base"),
        add("tongue", box((thickness - 1, reach), (-length / 2, length / 2), (-width / 2, width / 2)), "mount"),
    ]


def bushing():
    """Eccentric in the carrier: turn it by the hexagon, then tighten its bolt."""
    radius, eccentricity, length = BUSHING
    return [
        add("cam", Cylinder("z", (0.0, 0.0), radius, (-length, 0.0)), "base"),
        tube("bore", "z", (0.0, eccentricity), BOLT_HOLE / 2, (-20.0, 1.0)),
    ]


def spindle_core(tenon, flat, circle, bore, seat, head, wheel=None):
    """Output shaft; the teeth are added later. The joint screws go in from the wheel's side."""
    bottom = WHEEL_Z - WHEEL_WIDTH / 2
    features = [
        add("shaft", Cylinder("z", (0.0, 0.0), SHAFT_R, (bottom, tenon)), "mount"),
        cut("flat_p", box((-20.0, 20.0), (flat, 20.0), (0.0, tenon + 1))),
        cut("flat_n", box((-20.0, 20.0), (-20.0, -flat), (0.0, tenon + 1))),
        tube("bore", "z", (0.0, 0.0), bore / 2, (bottom - 1, tenon + 1)),
    ]
    if wheel:                      # plain blank instead of the teeth, for the assembly checks
        features.append(add("wheel", Cylinder("z", (0.0, 0.0), wheel, (bottom, -BEARING - AXIAL_PLAY)), "base"))
    offset = circle / math.sqrt(2)
    for i, x in enumerate((-offset, offset)):
        for j, y in enumerate((-offset, offset)):
            features += [tube(f"joint_{i}{j}", "z", (x, y), SCREW_CLEARANCE / 2, (seat - 1, tenon + 1)),
                         tube(f"driver_{i}{j}", "z", (x, y), head / 2, (bottom - 1, seat))]
    return features


def motor(name):
    """The motor as a part of the assembly checks, drive frame."""
    plane = corner_plane(name)
    bottom, top = plane - MOTOR_CORNER, COUPLER_FACE
    half = MOTOR_BODY / 2
    axis = (-CENTRE, WHEEL_Z)
    features = [
        add("body", box((bottom, plane), (axis[0] - half, axis[0] + half), (axis[1] - half, axis[1] + half)), "base"),
        add("neck", Cylinder("x", axis, half, (plane - 1, plane + 4.2))),
        add("rotor", Cylinder("x", axis, MOTOR_ROTOR / 2, (plane + 3.2, plane + 18.0)), "base"),
        add("plug", box((bottom + 1.5, bottom + 11.5), (axis[0] - 8, axis[0] + 8), (axis[1] - half - 21, axis[1] - half + 1))),
    ]
    if top > plane + 18.5:
        features.append(add("cover", Cylinder("x", axis, half, (plane + 17.0, top))))
    return features


def variant(bearing):
    """This module with another length of the journal; every dimension that depends on it follows."""
    module = ModuleType(f"drive_{bearing:g}")
    module.__file__, module.BEARING = __file__, bearing
    exec(compile(Path(__file__).read_text(encoding="utf-8"), __file__, "exec"), module.__dict__)
    return module
