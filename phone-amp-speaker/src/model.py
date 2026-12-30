"""typedsolid model of the phone amp speaker.

Printed parts in their assembled place (x right, y back, z up, mm):

- tub: floor, side and back walls and the front grille as one piece. The
  lower layer of the horn is cut into it down to a sloped floor; the fins
  between its four ducts are the material left standing. The outer corners
  of the two bends are fills of the walls.
- core: an open-top box that fills the cabinet between the lower layer and
  the deck, which closes it. Its floor is the ceiling of the lower layer and
  its rear wall the front of the back slab.
- deck: a plate on the core with the upper layer cut into its top. The fins
  of the upper layer are the material left standing.
- lid: the top plate, closing the upper layer, with the cradle, the knobs
  and the throat slot.
- spacer_*: width spacers in the cradle beside a narrow phone.

typedsolid unites all added shapes of a part before it cuts, so every part
is a block with air cut out of it; nothing is added back into a cut.

The curved walls of the upper channel, the sloped floors and the rear face
of the core are straight pieces between points of the exponential law
(params.upper_points, params.lower_points, params.slab_points): each piece
is a box with a right triangle (Chamfer) on the side that slopes.

All screws go in from the top: M3 x 12 through the lid into the tub walls
and into the deck, and M3 x 16 through the deck into the core.
"""
from __future__ import annotations

import math

from typedsolid import (
    Assembly,
    Box,
    Chamfer,
    Clearance,
    Cylinder,
    Fdm,
    Feature,
    Fillet,
    ManufacturingPlan,
    Model,
    Move,
    Orientation,
    Part,
    Policy,
    Release,
    Step,
    hole,
)
from typedsolid.fastening import ScrewSpec, screw_fixing

from params import *  # noqa: F403  dimensions are listed in params.py

TOUCH = Clearance(default=0.0)
TINY = 1e-3                  # pieces thinner than this are left out; overlap of neighbouring cuts
OVERRUN = 1.0                # cuts reach this far past the faces they open

FDM = Fdm(min_wall_mm=MIN_WALL, overhang_angle_deg=45.0, bridge_max_mm=5.0)
FDM_SOURCE = ("Bambu Lab A2L, 0.4 mm nozzle, PLA: walls from two lines (1.2 mm), overhangs to 45 degrees "
              "and bridges to 5 mm without support")

SCREW_SOURCE = "ISO 4762 M3 socket head cap screw: head 5.5 x 3.0; 2.5 mm pilot for self-tapping into PLA"


def screw(length):
    return ScrewSpec(name=f"M3x{length:g} ISO 4762", source=SCREW_SOURCE, length_mm=length,
                     major_mm=SCREW_MAJOR, head_mm=SCREW_HEAD, through_mm=SCREW_THROUGH,
                     driver_mm=SCREW_HEAD, pilot_mm=SCREW_PILOT)


def box(x, y, z):
    """Box over the ranges x, y, z, each (low, high)."""
    return Box((x[0], y[0], z[0]), (x[1], y[1], z[1]))


def add(id, shape, role="generic"):
    return Feature(id, shape, role, "add")


def cut(id, shape, role="generic"):
    return Feature(id, shape, role, "cut")


OUTER_X = (-OUTER_WIDTH / 2, OUTER_WIDTH / 2)
OUTER_Y = (-OUTER_DEPTH / 2, OUTER_DEPTH / 2)
INNER = (-INNER_X, INNER_X)
FITTED_X = (-INNER_X + FIT, INNER_X - FIT)      # core and deck in the tub
FITTED_FRONT = -INNER_Y + FIT


def rounded_corners(id, z):
    """Cuts that round the four vertical outer corners of the cabinet."""
    features = []
    for i, sx in enumerate(("plus_x", "minus_x")):
        for j, sy in enumerate(("plus_y", "minus_y")):
            features.append(cut(f"{id}_{i}{j}", Fillet("z", (OUTER_X[i], OUTER_Y[j]), CORNER, z, (sx, sy))))
    return features


# ---- Straight pieces of the horn ----
def plan_piece(id, a, b, z):
    """Cut of the quadrilateral between the x ranges a at y0 and b at y1 (a = (y0, x0, x1)).

    A box over the x range common to both ends, and a right triangle on each
    side whose wall moves in x between the ends.
    """
    (y0, l0, r0), (y1, l1, r1) = a, b
    features = [cut(id, box((max(l0, l1), min(r0, r1)), (y0, y1), z))]
    if abs(l1 - l0) > TINY:
        if l1 < l0:   # widening to the left: the triangle is at the rear
            features.append(cut(f"{id}_l", Chamfer("z", (l0, y1), (l0 - l1, y1 - y0), z, ("minus_x", "minus_y"))))
        else:
            features.append(cut(f"{id}_l", Chamfer("z", (l1, y0), (l1 - l0, y1 - y0), z, ("minus_x", "plus_y"))))
    if abs(r1 - r0) > TINY:
        if r1 > r0:
            features.append(cut(f"{id}_r", Chamfer("z", (r0, y1), (r1 - r0, y1 - y0), z, ("plus_x", "minus_y"))))
        else:
            features.append(cut(f"{id}_r", Chamfer("z", (r1, y0), (r0 - r1, y1 - y0), z, ("plus_x", "plus_y"))))
    return features


def upper_duct_features():
    """Air of the upper layer in the deck: the slot, the channel of constant height, then the ducts
    with the falling floor."""
    top = LID_Z + OVERRUN
    flat = (LID_Z - UPPER_HEIGHT, top)
    features = [cut("upper_slot", box(CHAMBER_X, (SLOT_FRONT_Y, UPPER_START_Y + TINY), flat))]
    points = upper_points()
    start = upper_fin_start()
    for i in range(len(points) - 1):
        s0, s1 = points[i], points[i + 1]
        y0, y1 = UPPER_START_Y + s0, UPPER_START_Y + s1
        if s1 <= UPPER_FULL_S + TINY:
            if s1 <= start + TINY:
                # In front of the fin noses: one duct between the channel walls.
                features += plan_piece(f"upper_{i}", (y0, *upper_walls(s0)), (y1, *upper_walls(s1)), flat)
                continue
            for k, (a, b) in enumerate(zip(upper_ducts(s0), upper_ducts(s1))):
                features += plan_piece(f"upper_{i}_{k}", (y0, *a), (y1, *b), flat)
            continue
        # Full width: the floor falls toward the rear.
        f0, f1 = upper_floor_z(s0), upper_floor_z(s1)
        rear = y1 + (OVERRUN if i == len(points) - 2 else TINY)
        for k, x in enumerate(upper_ducts(s1)):
            x = (x[0] - (OVERRUN if k == 0 else 0.0), x[1] + (OVERRUN if k == FIN_COUNT else 0.0))
            features.append(cut(f"upper_{i}_{k}", box(x, (y0 - TINY, rear), (f0, top))))
            features.append(cut(f"upper_{i}_{k}_floor",
                                Chamfer("x", (y1, f0), (y1 - y0, f0 - f1), x, ("minus_y", "minus_z"))))
    features += fin_nose_features(flat)
    return features


def fin_nose_features(z):
    """Square the front ends of the upper fins across their own direction.

    The fins run at an angle in plan, so the nose would end in an acute
    corner. A right triangle cut at that corner leaves an end perpendicular
    to the fin.
    """
    features = []
    s = upper_fin_start()
    ducts = upper_ducts(s)
    step = 0.5
    slopes = [(a - b) / step for a, b in zip(upper_fin_centres(s + step), upper_fin_centres(s))]
    y = UPPER_START_Y + s
    for k, m in enumerate(slopes):
        x_a, x_b = ducts[k][1], ducts[k + 1][0]
        w = x_b - x_a
        if abs(m) < 0.02:
            continue
        if m > 0:      # leaning right: acute corner on the left side of the nose
            edge, x_dir = (x_a, y), "plus_x"
        else:
            edge, x_dir = (x_b, y), "minus_x"
        features.append(cut(f"fin_{k}_nose", Chamfer("z", edge, (w, abs(m) * w), z, (x_dir, "plus_y"))))
    return features


def lower_duct_features():
    """Air of the lower layer in the tub: four ducts down to the sloped floor, and the bottom bend."""
    top = CORE_Z - CORE_GAP + TINY
    points = lower_points()
    features = []
    for k, x in enumerate(lower_ducts()):
        for i in range(len(points) - 1):
            y0, y1 = points[i], points[i + 1]
            f0, f1 = float(lower_floor_z(y0)), float(lower_floor_z(y1))
            front = y0 - (OVERRUN if i == 0 else TINY)
            features.append(cut(f"lower_{k}_{i}", box(x, (front, y1 + TINY), (f1, top))))
            if f1 - f0 > TINY:
                features.append(cut(f"lower_{k}_{i}_floor",
                                    Chamfer("x", (y0, f1), (y1 - y0, f1 - f0), x, ("plus_y", "minus_z"))))
    # Bottom bend: full width behind the fins, with a 45 degree fill in the outer corner.
    floor, c = LOWER_FLOOR_REAR_Z, BOTTOM_BEND_CHAMFER
    features += [
        cut("bend", box(INNER, (LOWER_Y - TINY, INNER_Y - c), (floor, top))),
        cut("bend_rear", box(INNER, (INNER_Y - c - TINY, INNER_Y), (floor + c, top))),
        cut("bend_corner", Chamfer("x", (INNER_Y - c, floor + c), (c, c), INNER, ("plus_y", "minus_z"))),
    ]
    return features


def cavity_features():
    """Air above the lower fins, where the core, the deck and the back slab are, with the fill in the
    outer corner of the top bend left on the back wall."""
    c = TOP_BEND_CHAMFER
    h = TOP_BEND_CHAMFER * TOP_CHAMFER_STEEP + TOP_CHAMFER_LAND
    low = CORE_Z - CORE_GAP
    return [
        cut("cavity", box(INNER, (-INNER_Y - TINY, INNER_Y - c), (low, LID_Z + OVERRUN))),
        cut("cavity_rear", box(INNER, (INNER_Y - c - TINY, INNER_Y), (low, LID_Z - h))),
        cut("cavity_corner", Chamfer("x", (INNER_Y - c, LID_Z - h), (c, h - TOP_CHAMFER_LAND), INNER,
                                     ("plus_y", "plus_z"))),
    ]


def grille_features():
    """Slots through the front wall: a rectangle and a pointed top of two 50 degree slopes."""
    y = (OUTER_Y[0] - OVERRUN, -INNER_Y + TINY)
    features = []
    for i, (a, b) in enumerate(grille_columns()):
        mid, half = (a + b) / 2, (b - a) / 2
        for j, (z0, shoulder, peak) in enumerate(grille_rows()):
            features.append(cut(f"grille_{i}_{j}", box((a, b), y, (z0, shoulder + TINY))))
            for side, x_dir in (("l", "minus_x"), ("r", "plus_x")):
                features.append(cut(f"grille_{i}_{j}_{side}",
                                    Chamfer("y", (mid, shoulder), (half, peak - shoulder), y, (x_dir, "plus_z"))))
    return features


def slab_face(id, x, z_low, z_high, front=FITTED_FRONT, inset=0.0, make=None):
    """The region from `front` to the rear face of the core and deck (less `inset` in y), between two heights.

    Pieces between the points of params.slab_points: a box to the face at the
    lower point and a right triangle up to the face at the upper point.
    `make` is add (the solid) or cut (a pocket inside it).
    """
    make = make or (lambda i, shape: add(i, shape, "base"))
    marks = [z for z in slab_points() if z_low + TINY < z < z_high - TINY]
    zs = [z_high] + marks + [z_low]
    features = []
    for i in range(len(zs) - 1):
        z1, z0 = zs[i + 1], zs[i]
        y_low, y_high = float(slab_y(z1)) - inset, float(slab_y(z0)) - inset
        if y_high - y_low < MIN_FEATURE:
            # A slope too small to print: a vertical face at the middle.
            y_low = y_high = (y_low + y_high) / 2
        features.append(make(f"{id}_{i}", box(x, (front, y_low), (z1, z0))))
        if y_high - y_low > TINY:
            features.append(make(f"{id}_{i}_slope", Chamfer("x", (y_low, z0), (y_high - y_low, z0 - z1), x,
                                                         ("plus_y", "minus_z"))))
    return features


def core_pockets():
    """Open-top cells inside the core: walls and a floor CORE_WALL and CORE_FLOOR thick, ribs over the
    lower fins, and square columns at the side walls that take the deck screws."""
    x0, x1 = FITTED_X[0] + CORE_WALL, FITTED_X[1] - CORE_WALL
    front = FITTED_FRONT + CORE_WALL
    edges = [x0]
    for c in lower_fin_centres():
        edges += [c - CORE_RIB / 2, c + CORE_RIB / 2]
    edges.append(x1)
    cells = [(edges[2 * k], edges[2 * k + 1]) for k in range(len(edges) // 2)]
    z = (CORE_Z + CORE_FLOOR, DECK_Z + OVERRUN)
    half = CORE_COLUMN / 2
    columns = sorted({y for _, y in DECK_SCREWS})
    features = []
    for k, (a, b) in enumerate(cells):
        sides = [x for x, _ in DECK_SCREWS if a < x < b]
        if not sides:
            features += slab_face(f"pocket_{k}", (a, b), *z, front=front, inset=CORE_WALL,
                                  make=lambda i, shape: cut(i, shape))
            continue
        # A side cell: bands in y, narrower in x beside each column.
        side = sides[0]
        narrow = (side + half, b) if side < 0 else (a, side - half)
        y = front
        for j, cy in enumerate(columns):
            lo, hi = max(front, cy - half), cy + half
            if lo > y + TINY:
                features.append(cut(f"pocket_{k}_{j}_open", box((a, b), (y - TINY, lo + TINY), z)))
            features.append(cut(f"pocket_{k}_{j}_column", box(narrow, (lo - TINY, hi + TINY), z)))
            y = hi
        features += slab_face(f"pocket_{k}_rear", (a, b), *z, front=y - TINY, inset=CORE_WALL,
                              make=lambda i, shape: cut(i, shape))
    return features


# ---- Cradle on the lid ----
def cradle_features():
    """The V that holds the phone's bottom edge, the hood in front of it and the backrest.

    A block over the whole cradle, from which are cut: the air in front of
    the backrest plane above the hood, the air of the V between the ceiling
    and the backrest planes, the air behind the backrest, and (in
    lid_features) the slot.
    """
    x = (-HOOD_HALF, HOOD_HALF)
    wide = (-HOOD_HALF - OVERRUN, HOOD_HALF + OVERRUN)
    top = BACKREST_TOP_Z
    rear_top = backrest_y(top) + BACKREST_THICKNESS / math.sin(math.radians(PHONE_ANGLE))
    features = [add("cradle", box(x, (HOOD_FRONT_Y, rear_top), (LID_TOP_Z - TINY, top)), "wall")]
    # In front of the backrest above the hood.
    zt = top + OVERRUN
    y_hood = backrest_y(HOOD_TOP_Z)
    features += [
        cut("face", box(wide, (HOOD_FRONT_Y - OVERRUN, y_hood + TINY), (HOOD_TOP_Z, zt))),
        cut("face_slope", Chamfer("x", (y_hood, zt), (backrest_y(zt) - y_hood, zt - HOOD_TOP_Z), wide,
                                  ("plus_y", "minus_z"))),
    ]
    # The V between the side walls.
    zv = HOOD_TOP_Z + OVERRUN
    features += [
        cut("v_rear", Chamfer("x", (APEX_Y, zv), (backrest_y(zv) - APEX_Y, zv - APEX_Z), CHAMBER_X,
                              ("plus_y", "minus_z"))),
        cut("v_front", Chamfer("x", (APEX_Y, zv), (APEX_Y - ceiling_y(zv), zv - APEX_Z), CHAMBER_X,
                               ("minus_y", "minus_z"))),
    ]
    # Behind the backrest: its rear face rises from the lid behind the slot to its top.
    features.append(cut("back", Chamfer("x", (rear_top, LID_TOP_Z), (rear_top - BACKREST_FOOT_Y, top - LID_TOP_Z),
                                        wide, ("minus_y", "plus_z"))))
    # Rounded front corners of the hood.
    hood_z = (LID_TOP_Z - TINY, HOOD_TOP_Z + TINY)
    for i, sx in enumerate(("plus_x", "minus_x")):
        features.append(cut(f"hood_corner_{i}", Fillet("z", (x[i], HOOD_FRONT_Y), HOOD_CORNER, hood_z,
                                                       (sx, "plus_y"))))
    return features


def knob_features():
    features = []
    w, length, depth = KNOB_MARK
    top = LID_TOP_Z + KNOB_HEIGHT
    front = KNOB_Y - KNOB_DIAMETER / 2
    for k, kx in enumerate(sorted(side * v for side in (-1, 1) for v in KNOB_X)):
        features.append(add(f"knob_{k}", Cylinder("z", (kx, KNOB_Y), KNOB_DIAMETER / 2, (LID_TOP_Z - TINY, top)),
                            "rib"))
        features.append(cut(f"knob_{k}_mark", box((kx - w / 2, kx + w / 2), (front - OVERRUN, front + length),
                                                  (top - depth, top + OVERRUN))))
    return features


# ---- Fasteners ----
def fixing(id, length, base, clamp, center, top, joint, release):
    return screw_fixing(
        id, screw(length), base=base, clamp=clamp, direction="minus_z", center=center,
        seat_mm=top - COUNTERBORE[1], joint_mm=joint, min_engagement_mm=MIN_ENGAGEMENT,
        min_boss_wall_mm=MIN_BOSS_WALL, tip_clearance_mm=TIP_CLEARANCE,
        counterbore_mm=COUNTERBORE[0], counterbore_from_mm=top, release=release)


def fixings():
    """All screws, each a typedsolid ScrewFixing."""
    items = []
    for k, p in enumerate(FRAME_SCREWS):
        items.append(fixing(f"frame_{k}", FRAME_SCREW_LENGTH, "tub", ("lid",), p, LID_TOP_Z, LID_Z, Release(None)))
    for k, p in enumerate(LID_SCREWS):
        items.append(fixing(f"lid_{k}", LID_SCREW_LENGTH, "deck", ("lid",), p, LID_TOP_Z, LID_Z, Release(None)))
    for k, p in enumerate(DECK_SCREWS):
        items.append(fixing(f"deck_{k}", DECK_SCREW_LENGTH, "core", ("deck",), p, LID_Z, DECK_Z,
                            Release("remove_lid")))
    return items


def fixing_features(part):
    features = []
    for f in fixings():
        if f.fastener.base == part:
            features += f.base_features
        if part in f.fastener.clamp:
            features += [Feature(f"{x.id}_{part}", x.shape, x.role, x.operation) for x in f.clamp_features]
    return features


def pegs(id, points, z):
    return [add(f"{id}_{k}", Cylinder("z", p, PEG_DIAMETER / 2, (z - TINY, z + PEG_HEIGHT)), "mount")
            for k, p in enumerate(points)]


def peg_holes(id, points, z):
    return [hole(f"{id}_{k}", "z", p, PEG_HOLE_DIAMETER, (z - OVERRUN, z + PEG_HOLE_DEPTH))
            for k, p in enumerate(points)]


# ---- Parts ----
def tub_features():
    return tuple([add("block", box(OUTER_X, OUTER_Y, (0.0, LID_Z)), "base")]
                 + pegs("peg", TUB_PEGS, LID_Z)
                 + rounded_corners("corner", (-OVERRUN, LID_Z + OVERRUN))
                 + cavity_features()
                 + lower_duct_features()
                 + grille_features()
                 + fixing_features("tub"))


def core_features():
    return tuple(slab_face("block", FITTED_X, CORE_Z, DECK_Z) + core_pockets() + fixing_features("core"))


def deck_features():
    features = slab_face("block", FITTED_X, DECK_Z, SLAB_TOP_Z)
    features.append(add("top", box(FITTED_X, (FITTED_FRONT, DECK_REAR_Y), (SLAB_TOP_Z - TINY, LID_Z)), "base"))
    features += upper_duct_features()
    features += fixing_features("deck")
    return tuple(features)


def lid_features():
    features = [add("plate", box(OUTER_X, OUTER_Y, (LID_Z, LID_TOP_Z)), "base")]
    features += cradle_features()
    features += knob_features()
    features += rounded_corners("corner", (LID_Z - OVERRUN, LID_TOP_Z + OVERRUN))
    features.append(cut("slot", box(CHAMBER_X, (SLOT_FRONT_Y, UPPER_START_Y), (LID_Z - OVERRUN, SLOT_TOP_Z + TINY))))
    features += peg_holes("peg_hole", TUB_PEGS, LID_Z)
    features += fixing_features("lid")
    return tuple(features)


def spacer_x(side, index):
    if side < 0:
        x0 = CHAMBER_X[0] + index * SPACER_PITCH
    else:
        x0 = CHAMBER_X[1] - index * SPACER_PITCH - SPACER_THICKNESS
    return (x0, x0 + SPACER_THICKNESS)


def spacer_features(side, index):
    """Plate in the V beside the phone: its lower edges lie on the ceiling and backrest planes."""
    x = spacer_x(side, index)
    front, rear = ceiling_y(HOOD_TOP_Z), backrest_y(HOOD_TOP_Z)
    bottom, top = SPACER_BOTTOM_Z, HOOD_TOP_Z + SPACER_GRIP
    return (
        add("plate", box(x, (front, rear), (bottom, top)), "base"),
        cut("front", Chamfer("x", (front, bottom), (ceiling_y(bottom) - front, HOOD_TOP_Z - bottom), x,
                             ("plus_y", "plus_z"))),
        cut("rear", Chamfer("x", (rear, bottom), (rear - backrest_y(bottom), HOOD_TOP_Z - bottom), x,
                            ("minus_y", "plus_z"))),
    )


def spacer_id(side, index):
    return f"spacer_{'left' if side < 0 else 'right'}_{index}"


def plan(up):
    return ManufacturingPlan(id="fdm", process=FDM, source=FDM_SOURCE, orientation=Orientation(up=up))


def printed_parts(spacers=2 * SPACER_MAX_PER_SIDE):
    parts = [
        Part("tub", tub_features(), manufacturing=(plan("plus_z"),), adopted="fdm"),
        Part("core", core_features(), manufacturing=(plan("plus_z"),), adopted="fdm"),
        Part("deck", deck_features(), manufacturing=(plan("plus_z"),), adopted="fdm"),
        Part("lid", lid_features(), manufacturing=(plan("plus_z"),), adopted="fdm"),
    ]
    for side, index in spacer_places(spacers):
        parts.append(Part(spacer_id(side, index), spacer_features(side, index),
                          manufacturing=(plan("plus_x" if side < 0 else "minus_x"),), adopted="fdm"))
    return tuple(parts)


def assembly(spacers):
    steps = []
    for side, index in reversed(spacer_places(spacers)):
        steps.append(Step(f"remove_{spacer_id(side, index)}", (spacer_id(side, index),), (Move("plus_z"),)))
    steps += [
        Step("remove_lid", ("lid",), (Move("plus_z"),)),
        Step("remove_deck", ("deck",), (Move("plus_z"),)),
        Step("remove_core", ("core",), (Move("plus_z"),)),
    ]
    return Assembly(steps=tuple(steps))


def policy(voxel_mm, required=None):
    default = Policy().required
    return Policy(min_feature_mm=MIN_FEATURE, voxel_mm=voxel_mm, min_neck_mm=MIN_WALL,
                  required=default if required is None else required)


def assembly_model(voxel_mm=VOXEL):
    """All parts with the most spacers, the screws and the order of disassembly."""
    spacers = 2 * SPACER_MAX_PER_SIDE
    items = fixings()
    return Model(
        parts=printed_parts(spacers),
        assembly=assembly(spacers),
        sweeps=tuple(f.sweep for f in items),
        fasteners=tuple(f.fastener for f in items),
        policy=policy(voxel_mm),
    )


def variants():
    """(name, model) of everything build.py checks with typedsolid.

    The phones stand at an angle, which typedsolid keepouts (axis-aligned)
    cannot describe; build.py checks them on the solids instead.
    """
    return [("assembly", assembly_model())]
