"""typedsolid model of the parts around the two drives.

Frames: the polar frame has z along the polar axis and x along the declination
axis, y pointing down to the north. The world frame has x east, y north, z up.
"""

import math

from typedsolid import Box, Chamfer, Cylinder, Fillet

import drive as d
from drive import add, box, cut, tube


# Joint between an output shaft and the driven part.
TENON, TENON_FLAT = 6.0, 12.0
JOINT_CIRCLE = 10.3
JOINT_SEAT = 0.8               # z of the screw heads' seat inside the shaft
ARM_NUT, CRADLE_NUT = 10.5, 8.6        # z of the nuts' seats in the driven parts
HEAD = (6.2, 3.2)

# Wires of the second motor: they run through the shaft, a groove and eyes.
WIRES = 8.0                    # largest diameter of the bundle with its sleeve
SHAFT_BORE = 11.0
GROOVE = (9.2, 9.8, 1.2)       # width, depth, thickness of the bars over it
EYE = (11.0, 15.0, 9.0, 9.0)   # reach, width, opening, straight height

# Latitude hinge on the polar head.
HINGE = (-8.0, -22.0)          # (y, z)
LOCK_RADIUS = 27.0
CHEEK_X = (32.0, 45.5)
CHEEK_Z = -36.0
LEVER = 45.0
LEVER_X = CHEEK_X
LATITUDE_SCREW_X = 35.5

# Arm and declination axis.
DEC_X = 54.0
ARM_THICKNESS = 13.4
DEC_Z = -d.COLUMN_Y + ARM_THICKNESS + d.AXIAL_PLAY
ARM_BOLTS = ((-13.5, -11.0), (13.5, -11.0), (-13.5, -29.0), (13.5, -29.0))
ARM_RECESS = 5.4
DIAL_RADIUS, DIAL_RIM = 31.5, 2.5

# Cradle.
PHONE_X = -50.5
CRADLE_AXIS = 35.0
JOINT_Z = DEC_X - PHONE_X
JOINT_HEAD = 14.2
SPINE, SPINE_HALF = (27.0, 43.0), 15.0
FRAME_HALF, FRAME_X = 18.0, 54.0
SCREW_Y = 19.0
JAW_HALF, TAB, SLIDE_FIT = 11.0, 3.0, 0.3
JAW_INNER, JAW_WALL, JAW_GROOVE = 15.0, 4.0, 8.0
NOTCH = (9.2, 21.0)
KNOB = (21.0, 9.0)
LEDGE_FOOT, LEDGE_WALL = 22.0, 5.0
LEDGE_SLOT = (44.0, 80.0)
THREAD_SLOT = 9.8

# Base.
TOWER = (46.0, 55.0)
HINGE_Z = 150.0
PLATE_X, PLATE_Y, FLOOR = 72.0, (-92.0, 92.0), 5.0
AZIMUTH_PIVOT = (10.0, 24.0)
AZIMUTH_SCREW = (-106.0, 13.0)
AZIMUTH_TAB = 8.0
AZIMUTH_POST = (17.5, 29.5)
AZIMUTH_PLATE = 6.0
LATITUDE_BLOCK_Y = (4.0, 15.0)

# CoreS3 on PwrCAN and Base DIN, upright; the holder moves up and down on a stand,
# the stand moves north and south on the base.
STACK_WIDTH, STACK_DEPTH = 54.0, 15.5 + 13.2 + 16.0
STACK_FIT = 0.4
HOLDER_FLOOR, HOLDER_WALL, HOLDER_LIP = 4.0, 3.0, 2.5
HOLDER_BACK = 18.5             # depth of the threads behind the stack
STACK_X = -14.0
STAND_Y, STAND_RANGE = -18.0, 10.0     # stand's south face, travel each way
HOLDER_Z, HOLDER_RANGE = 49.5, 9.0    # stack's lower edge, travel each way
STAND_WALL = 8.0
STAND_FOOT_T = 10.0
STAND_TOP = 20.0               # top of the bosses on the base
STAND_BOLTS = (-16.0, 16.0)    # x from the stack's centre


def round_corners(id, x, y, z, radius):
    """Cuts that round the four vertical edges of a box."""
    return [cut(f"{id}_{i}{j}", Fillet("z", (x[i], y[j]), radius, z,
                                       ("minus_x" if i else "plus_x", "minus_y" if j else "plus_y")))
            for i in (0, 1) for j in (0, 1)]


# Heads -------------------------------------------------------------------------

def polar_head():
    y0, z0 = HINGE
    lock = y0 + LOCK_RADIUS
    features = d.head_core()
    for side, tag in ((1, "p"), (-1, "n")):
        x = sorted((side * CHEEK_X[0], side * CHEEK_X[1]))
        features += [
            add(f"cheek_{tag}", box(x, (y0 - 11, lock + 9), (CHEEK_Z, 0.0)), "mount"),
            add(f"cheek_root_{tag}", box(sorted((side * (d.BODY_X - 1), side * (CHEEK_X[0] + 1))),
                                         (y0 - 11, d.BODY_Y[1]), (CHEEK_Z, 0.0)), "rib"),
        ]
        for k, y in enumerate((y0, lock)):
            features.append(tube(f"hinge_{k}_{tag}", "x", (y, z0), d.BOLT_PILOT / 2,
                                 tuple(sorted((side * (CHEEK_X[1] + 1), side * (CHEEK_X[1] - (17.5 if k == 0 else 14.5)))))))
    features.append(add("lever", box(LEVER_X, (y0, y0 + LEVER + 8), (z0, 0.0)), "rib"))
    return features


def dec_head():
    features = d.head_core()
    for k, (x, z) in enumerate(ARM_BOLTS):
        features.append(tube(f"arm_thread_{k}", "y", (x, z), d.BOLT_PILOT / 2, (d.COLUMN_Y - 1, d.COLUMN_Y + 18.5)))
    return features


# Arm ---------------------------------------------------------------------------

def arm():
    z = (d.AXIAL_PLAY, d.AXIAL_PLAY + ARM_THICKNESS)
    end = DEC_X - d.FACE_Z + 3.0
    width, depth, bar = GROOVE
    features = [
        add("bar", box((-20.0, end), (-21.0, 21.0), z), "base"),
        add("foot", box((DEC_X, end), (-d.COLUMN_X, d.COLUMN_X), z), "base"),
        add("hub", Cylinder("z", (0.0, 0.0), 22.0, z), "mount"),
        add("dial", Cylinder("z", (0.0, 0.0), DIAL_RADIUS, (z[0], z[0] + DIAL_RIM)), "base"),
        tube("bore", "z", (0.0, 0.0), SHAFT_BORE / 2, (-1.0, 20.0)),
        cut("wire_floor", box((-width / 2, width / 2), (0.0, 40.0), (z[1] - depth, z[1] - bar))),
        cut("wire_mouth", box((-width / 2, width / 2), (0.0, 10.5), (z[1] - depth, z[1] + 1))),
        cut("wire_gap", box((-width / 2, width / 2), (13.5, 17.5), (z[1] - depth, z[1] + 1))),
        cut("wire_exit", box((-width / 2, width / 2), (20.5, 40.0), (z[1] - depth, z[1] + 1))),
    ]
    for k, (x, deep) in enumerate(ARM_BOLTS):
        center = (DEC_X - deep, -x)
        features += [tube(f"bolt_{k}", "z", center, d.BOLT_HOLE / 2, (-1.0, 20.0)),
                     tube(f"head_{k}", "z", center, 8.2, (-1.0, d.AXIAL_PLAY + ARM_RECESS))]
    return features


# Cradle ------------------------------------------------------------------------

def cradle():
    """Cradle frame: the phone's plane is y = 0, its length along z, the joint at +z."""
    y0, y1 = SPINE
    end = JOINT_Z - d.AXIAL_PLAY
    wide, narrow = JAW_HALF + TAB + SLIDE_FIT, JAW_HALF + SLIDE_FIT
    top = 17.0
    neck = y0 - 3.8 - TAB
    x = (-FRAME_X, FRAME_X)
    features = [
        add("frame", box(x, (top, y0 + 5), (-FRAME_HALF, FRAME_HALF)), "base"),
        add("spine", box((-SPINE_HALF, SPINE_HALF), SPINE, (-90.0, end)), "base"),
        add("joint", Cylinder("z", (0.0, CRADLE_AXIS), 21.0, (JOINT_Z - JOINT_HEAD, end)), "mount"),
        cut("joint_face", box((-30.0, 30.0), (y1, 80.0), (JOINT_Z - JOINT_HEAD - 1, end + 1))),
        # Room for the knob in the middle of the spine.
        cut("knob", box((-6.0, 6.0), (0.0, SCREW_Y + KNOB[0] / 2 + 0.7), (-12.0, 12.0))),
    ]
    for side, tag in ((1, "p"), (-1, "n")):
        s = lambda a, b: tuple(sorted((side * a, side * b)))   # noqa: E731
        features += [
            add(f"foot_{tag}", box(x, (y0, y1), s(FRAME_HALF - 4, FRAME_HALF)), "rib"),
            # 45 degree corners shorten the bridge between the feet to 10 mm.
            add(f"foot_corner_{tag}", Chamfer("x", (y0 + 5, side * (FRAME_HALF - 4)), (9.0, 9.0), x,
                                              ("plus_y", "minus_z" if side > 0 else "plus_z")), "rib"),
            # Rail: narrow neck, 45 degree shoulder, wide channel for the jaw's tabs. The
            # supports of the clamp screw stand between |x| = 5 and 9, so cut around them.
            cut(f"notch_{tag}", box(s(*NOTCH), (0.0, y0), (-wide, wide))),
            cut(f"rail_{tag}", box(s(NOTCH[0] - 0.2, FRAME_X + 1), (0.0, y0), (-narrow, narrow))),
            cut(f"wing_{tag}", box(s(24.0, 49.0), (y0 - 1, y1 + 1), (-9.0, 9.0))),
            cut(f"ledge_slot_{tag}", box((-d.BOLT_HOLE / 2, d.BOLT_HOLE / 2), (0.0, 60.0), s(*LEDGE_SLOT))),
            cut(f"screw_{tag}", Cylinder("x", (SCREW_Y, 0.0), THREAD_SLOT / 2 + 0.1, s(4.0, 10.0))),
            cut(f"screw_mouth_{tag}", box(s(4.0, 10.0), (0.0, SCREW_Y), (-THREAD_SLOT / 2 - 0.1, THREAD_SLOT / 2 + 0.1))),
            cut(f"support_side_{tag}", box(s(5.0, 9.3), (0.0, y0), (9.0, 30.0))),
            cut(f"support_side2_{tag}", box(s(5.0, 9.3), (0.0, y0), (-30.0, -9.0))),
        ]
        for other, name in ((1, "p"), (-1, "n")):
            direction = "plus_z" if other > 0 else "minus_z"
            span = s(NOTCH[0] - 0.2, FRAME_X + 1)
            features += [
                cut(f"channel_{tag}{name}", box(span, (y0 - 3.8, y0), tuple(sorted((other * (narrow - 1), other * wide))))),
                cut(f"shoulder_{tag}{name}", Chamfer("x", (y0 - 3.8, other * narrow), (TAB, TAB), span,
                                                     ("minus_y", direction))),
            ]
    # Clear between the two screw supports.
    features.append(cut("screw_room", box((-5.0, 5.0), (0.0, y0), (-30.0, 30.0))))
    return features


def ledge():
    """End stop: the phone ends at z = 0, its plane is y = 0."""
    wide = SPINE_HALF + 3.3
    return [
        add("foot", box((-wide, wide), (15.0, SPINE[0] + 6), (-LEDGE_FOOT, LEDGE_WALL)), "base"),
        add("wall", box((-14.0, 14.0), (-11.0, 20.0), (0.0, LEDGE_WALL)), "wall"),
        add("lip", box((-14.0, 14.0), (-11.0, -10.0), (-3.0, 1.0))),
        add("lip_slope", Chamfer("x", (-10.0, 0.0), (3.0, 3.0), (-14.0, 14.0), ("plus_y", "minus_z"))),
        cut("spine", box((-SPINE_HALF - 0.3, SPINE_HALF + 0.3), (SPINE[0], 60.0), (-99.0, 99.0))),
        tube("thread", "y", (0.0, -LEDGE_FOOT / 2), d.BOLT_PILOT / 2, (SPINE[0] - 13, SPINE[0] + 1)),
    ]


def jaw():
    """Jaw on the +x side with the apex of its V groove at the origin."""
    back = SPINE[0] - SLIDE_FIT
    z = (-JAW_HALF, JAW_HALF)
    tab_end = -JAW_INNER + 8.0
    features = [
        add("wall", box((0.0, JAW_WALL), (-11.0, back), z), "wall"),
        add("upper", box((-JAW_GROOVE, 0.5), (-11.0, -JAW_GROOVE), z)),
        add("lower", box((-JAW_GROOVE, 0.5), (JAW_GROOVE, 10.5), z)),
        add("block", box((-JAW_INNER, 0.5), (10.0, back), z), "base"),
        add("v_upper", Chamfer("z", (0.0, -JAW_GROOVE), (JAW_GROOVE, JAW_GROOVE), z, ("minus_x", "plus_y"))),
        add("v_lower", Chamfer("z", (0.0, JAW_GROOVE), (JAW_GROOVE, JAW_GROOVE), z, ("minus_x", "minus_y"))),
        cut("thread", Cylinder("x", (SCREW_Y, 0.0), d.BOLT_PILOT / 2, (-JAW_INNER - 1, 5.0)), "mount"),
    ]
    for side, tag in ((1, "p"), (-1, "n")):
        reach = tuple(sorted((side * (JAW_HALF - 1), side * (JAW_HALF + TAB))))
        direction = "minus_z" if side > 0 else "plus_z"
        features += [
            add(f"tab_{tag}", box((-JAW_INNER, tab_end + TAB), (back - 3.5, back), reach), "rib"),
            add(f"tab_slope_{tag}", Chamfer("x", (back - 3.5, side * JAW_HALF), (TAB, TAB), (-JAW_INNER, tab_end),
                                            ("minus_y", "plus_z" if side > 0 else "minus_z"))),
            # 45 degree underside: the jaw's outer face is on the bed.
            cut(f"tab_under_{tag}", Chamfer("y", (tab_end + TAB, side * (JAW_HALF + TAB)), (TAB, TAB),
                                            (back - 9.0, back + 1), ("minus_x", direction))),
        ]
    return features


# Base --------------------------------------------------------------------------

def base():
    """Towers with the latitude hinge, bosses for the stand of CoreS3 and the azimuth tab."""
    top = HINGE_Z + 11.0
    south, north = -18.0, 44.0
    x = (-PLATE_X, PLATE_X)
    features = [
        add("plate", box(x, PLATE_Y, (0.0, FLOOR)), "base"),
        add("tab", box((-AZIMUTH_TAB, AZIMUTH_TAB), (AZIMUTH_SCREW[0] - 6, PLATE_Y[0] + 1), (0.0, 20.0)), "mount"),
        tube("pivot", "z", (0.0, AZIMUTH_PIVOT[0]), AZIMUTH_PIVOT[1] / 2 + 0.4, (-1.0, FLOOR + 1)),
        *round_corners("corner", x, PLATE_Y, (-1.0, FLOOR + 1), 10.0),
    ]
    for side, tag in ((1, "p"), (-1, "n")):
        s = lambda a, b: tuple(sorted((side * a, side * b)))   # noqa: E731
        span = s(*TOWER)
        wide = s(TOWER[0] - 1, TOWER[1] + 1)
        features += [
            add(f"tower_{tag}", box(span, (south, north), (0.0, top)), "wall"),
            # The north edge stays under the plane that the arm sweeps.
            cut(f"tower_north_{tag}", Chamfer("x", (north, top), (north - 17.0, 73.0), wide, ("minus_y", "minus_z"))),
            cut(f"tower_south_{tag}", Chamfer("x", (south, top), (7.0, 40.0), wide, ("plus_y", "minus_z"))),
        ]
        for k, y in enumerate((-8.0, 30.0)):
            features.append(add(f"rib_{tag}{k}", Chamfer(
                "y", (side * (TOWER[1] - 0.5), FLOOR - 0.5), (PLATE_X - TOWER[1] - 1.0, 85.0), (y, y + 6.0),
                ("plus_x" if side > 0 else "minus_x", "plus_z")), "rib"))
    # Bosses for the stand and rails that keep it straight.
    half = 9.0
    y = (STAND_FOOT_Y - half, STAND_FOOT_Y + half)
    for k, dx in enumerate(STAND_BOLTS):
        features.append(add(f"boss_{k}", box((STACK_X + dx - 8, STACK_X + dx + 8), y, (0.0, STAND_TOP)), "mount"))
        features.append(tube(f"stand_thread_{k}", "z", (STACK_X + dx, STAND_FOOT_Y), d.BOLT_PILOT / 2,
                             (2.0, STAND_TOP + 1)))
    # Eyes on the plate for cables that leave the mount.
    for k, y0 in enumerate((-70.0, 58.0)):
        features += [add(f"eye_{k}", box((-71.0, -54.5), (y0, y0 + 8), (FLOOR - 1, FLOOR + 11))),
                     cut(f"eye_hole_{k}", box((-68.0, -57.5), (y0 - 1, y0 + 9), (FLOOR, FLOOR + 8.5)))]
    return features


# The stand's foot lies south of its wall.
STAND_FOOT = (-42.0, 0.0)      # y from the wall's south face
STAND_FOOT_Y = STAND_Y + sum(STAND_FOOT) / 2


def azimuth_plate():
    """Plate under the base, top at z = 0, with the pivot and the posts of the azimuth screws."""
    y = (AZIMUTH_SCREW[0] - 10, PLATE_Y[1])
    x = (-PLATE_X, PLATE_X)
    features = [
        add("plate", box(x, y, (-AZIMUTH_PLATE, 0.0)), "base"),
        add("pivot", Cylinder("z", (0.0, AZIMUTH_PIVOT[0]), AZIMUTH_PIVOT[1] / 2, (-1.0, FLOOR - 0.5)), "mount"),
        *round_corners("corner", x, y, (-AZIMUTH_PLATE - 1, 1.0), 10.0),
    ]
    for i, wx in enumerate(((-58.0, -6.0), (6.0, 58.0))):
        for j, wy in enumerate(((-84.0, -20.0), (34.0, 80.0))):
            features.append(cut(f"window_{i}{j}", box(wx, wy, (-9.0, 1.0))))
    for side, tag in ((1, "p"), (-1, "n")):
        px = tuple(sorted((side * AZIMUTH_POST[0], side * AZIMUTH_POST[1])))
        features += [
            add(f"post_{tag}", box(px, (AZIMUTH_SCREW[0] - 8, AZIMUTH_SCREW[0] + 8), (-1.0, AZIMUTH_SCREW[1] + 8)), "mount"),
            tube(f"screw_{tag}", "x", (AZIMUTH_SCREW[0], AZIMUTH_SCREW[1]), d.BOLT_PILOT / 2, (px[0] - 1, px[1] + 1)),
        ]
    return features


# Stand and holder for CoreS3 -----------------------------------------------------

def core_stand(y=0.0):
    """Angle between base and holder, world frame; y is its travel from the middle."""
    wall = STAND_Y + y
    x = (STACK_X - 27.0, STACK_X + 27.0)
    foot = (wall + STAND_FOOT[0], wall + STAND_WALL)
    top = HOLDER_Z + HOLDER_BOLT + HOLDER_RANGE + 9.0
    features = [
        add("foot", box(x, foot, (STAND_TOP, STAND_TOP + STAND_FOOT_T)), "base"),
        add("wall", box(x, (wall, wall + STAND_WALL), (STAND_TOP, top)), "wall"),
    ]
    for k, dx in enumerate(STAND_BOLTS):
        cx = STACK_X + dx
        middle = wall + sum(STAND_FOOT) / 2
        r, reach = d.BOLT_HOLE / 2, STAND_RANGE
        features += [
            cut(f"foot_slot_{k}", box((cx - r, cx + r), (middle - reach, middle + reach), (STAND_TOP - 1, STAND_TOP + STAND_FOOT_T + 1))),
            tube(f"foot_low_{k}", "z", (cx, middle - reach), r, (STAND_TOP - 1, STAND_TOP + STAND_FOOT_T + 1)),
            tube(f"foot_high_{k}", "z", (cx, middle + reach), r, (STAND_TOP - 1, STAND_TOP + STAND_FOOT_T + 1)),
        ]
        z = (HOLDER_Z + HOLDER_BOLT - HOLDER_RANGE, HOLDER_Z + HOLDER_BOLT + HOLDER_RANGE)
        features += [
            cut(f"wall_slot_{k}", box((cx - r, cx + r), (wall - 1, wall + STAND_WALL + 1), z)),
            tube(f"wall_low_{k}", "y", (cx, z[0]), r, (wall - 1, wall + STAND_WALL + 1)),
            tube(f"wall_high_{k}", "y", (cx, z[1]), r, (wall - 1, wall + STAND_WALL + 1)),
        ]
    return features


HOLDER_BOLT = 16.0             # height of the bolts over the stack's lower edge


def holder_frame():
    """World coordinates of the stack: x of its centre, y of the screen, z of its lower edge."""
    return STACK_X, STAND_Y - HOLDER_BACK - STACK_FIT - STACK_DEPTH, HOLDER_Z


def core_holder(y=0.0, z=0.0):
    """Tray for the stack: open on top and on the west side, where cables leave."""
    cx, screen, bottom = holder_frame()
    screen, bottom = screen + y, bottom + z
    half = STACK_WIDTH / 2 + STACK_FIT
    back = screen + STACK_DEPTH + STACK_FIT
    x = (cx - half - HOLDER_WALL, cx + half + HOLDER_WALL)
    front = screen - STACK_FIT
    floor = bottom - STACK_FIT
    low = floor - HOLDER_FLOOR
    features = [
        add("floor", box(x, (front - HOLDER_LIP, back + HOLDER_BACK), (low, floor)), "base"),
        add("back", box((cx - half + 6, cx + half - 6), (back, back + HOLDER_BACK), (low, bottom + 26)), "wall"),
        add("lip", box(x, (front - HOLDER_LIP, front), (low, bottom + 9)), "rib"),
        add("east", box((cx + half, x[1]), (front - HOLDER_LIP, back + 6), (low, bottom + 30)), "wall"),
        # Low step on the west side; everything above it is free for plugs and cables.
        add("west", box((x[0], cx - half), (front - HOLDER_LIP, back), (low, bottom + 2.5)), "rib"),
        cut("window", box((cx - half + 4, cx + half - 4), (front - HOLDER_LIP - 1, front + 0.01), (bottom + 2.5, bottom + 40))),
    ]
    for k, dx in enumerate(STAND_BOLTS):
        features.append(tube(f"thread_{k}", "y", (cx + dx, bottom + HOLDER_BOLT), d.BOLT_PILOT / 2,
                             (back + 0.01 - 1, back + HOLDER_BACK + 1)))
    return features
