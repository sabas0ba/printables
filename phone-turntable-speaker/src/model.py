"""typedsolid model of the phone turntable speaker.

Printed parts in their assembled place (x right, y back, z up, mm):

- base: the lower layer of the horn. A solid block with four ducts cut down
  to a sloped floor; the fins between the ducts are the material left
  standing. The front wall is the grille.
- divider: a plate over the lower layer and, on it, the upper layer as a
  solid block with the channel and its four ducts cut out.
- deck: the top plate with the hood, the platter and the tonearm post as
  one piece. The throat slot runs through the hood floor and the deck.
- tonearm: held on the post by one screw and a peg against turning.
- spacer_*: width spacers in the hood beside a narrow phone.

The curved walls of the upper channel and the sloped floor of the lower
layer are straight pieces between points of the exponential law
(params.upper_points, params.lower_points): each piece is a box with a right
triangle (Chamfer) on the side that slopes.

All screws go in from the top: M3 x 20 through the deck and the divider into
the side and rear walls of the base, M3 x 10 through the deck into the
divider, M3 x 12 through the tonearm hub into the post.
"""
from __future__ import annotations

from typedsolid import (
    Assembly,
    Box,
    Chamfer,
    Clearance,
    Cylinder,
    Fdm,
    Feature,
    Fillet,
    Keepout,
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
TINY = 1e-3                  # pieces of the wall or floor thinner than this are left out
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


def outer(z):
    return box((-OUTER_WIDTH / 2, OUTER_WIDTH / 2), (-OUTER_DEPTH / 2, OUTER_DEPTH / 2), z)


def ceiling_z(y):
    """Chamber ceiling at y: 45 degrees up from the apex."""
    return PHONE_REST_Z + (y - APEX_Y)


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
    """Air of the upper layer: the slot area, then the ducts between the points of the law."""
    z = (DIVIDER_TOP_Z, DECK_BOTTOM_Z + OVERRUN)
    features = [cut("upper_slot", box(CHAMBER_X, (APEX_Y, UPPER_START_Y + TINY), z))]
    points = upper_points()
    start = upper_fin_start()
    for i in range(len(points) - 1):
        s0, s1 = points[i], points[i + 1]
        y0, y1 = UPPER_START_Y + s0, UPPER_START_Y + s1
        if s1 <= start + TINY:
            # In front of the fin noses: one duct between the channel walls.
            features += plan_piece(f"upper_{i}", (y0, *upper_walls(s0)), (y1, *upper_walls(s1)), z)
            continue
        for k, (a, b) in enumerate(zip(upper_ducts(s0), upper_ducts(s1))):
            features += plan_piece(f"upper_{i}_{k}", (y0, *a), (y1, *b), z)
    features += fin_end_features(z)
    return features


def fin_end_features(z):
    """Square the ends of the upper fins across their own direction.

    The fins run at an angle in plan, so the nose (at the fin start) and the
    tail (at the rear edge of the divider) would end in an acute corner. A
    right triangle cut at that corner leaves an end perpendicular to the fin.
    """
    features = []
    ends = (("nose", upper_fin_start(), 1.0), ("tail", UPPER_LENGTH, -1.0))
    for name, s, inward in ends:
        ducts = upper_ducts(s)
        step = 0.5 * inward
        # dx per mm toward +y of each fin centre line, taken toward the inside of the fin
        slopes = [(a - b) / step for a, b in zip(upper_fin_centres(s + step), upper_fin_centres(s))]
        y = UPPER_START_Y + s
        y_dir = "plus_y" if inward > 0 else "minus_y"
        for k, m in enumerate(slopes):
            x_a, x_b = ducts[k][1], ducts[k + 1][0]
            w = x_b - x_a
            if abs(m) < 0.02:
                continue
            leaning_right = m > 0
            if (inward > 0) == leaning_right:   # acute corner on the left side of the end
                edge, x_dir = (x_a, y), "plus_x"
            else:
                edge, x_dir = (x_b, y), "minus_x"
            features.append(cut(f"fin_{k}_{name}", Chamfer("z", edge, (w, abs(m) * w), z, (x_dir, y_dir))))
    return features


def lower_duct_features():
    """Air of the lower layer: four ducts down to the sloped floor, the rear bend and the grille slots."""
    top = DIVIDER_BOTTOM_Z + OVERRUN
    points = lower_points()
    features = []
    for k, x in enumerate(lower_ducts()):
        for i in range(len(points) - 1):
            y0, y1 = points[i], points[i + 1]
            f0, f1 = float(floor_z(y0)), float(floor_z(y1))
            features.append(cut(f"lower_{k}_{i}", box(x, (y0 - TINY, y1 + TINY), (f1, top))))
            if f1 - f0 > TINY:
                features.append(cut(f"lower_{k}_{i}_floor",
                                    Chamfer("x", (y0, f1), (y1 - y0, f1 - f0), x, ("plus_y", "minus_z"))))
    rear_floor = float(floor_z(DIVIDER_REAR_Y))
    features.append(cut("rear_bend", box((-INNER_X, INNER_X), (DIVIDER_REAR_Y, INNER_Y), (rear_floor, top))))
    # Grille: slots through the front wall between the bars.
    bars = grille_bars()
    edges = [-INNER_X] + [v for c in bars for v in (c - GRILLE_BAR / 2, c + GRILLE_BAR / 2)] + [INNER_X]
    for k in range(len(bars) + 1):
        features.append(cut(f"grille_{k}", box((edges[2 * k], edges[2 * k + 1]),
                                               (-OUTER_DEPTH / 2 - OVERRUN, -INNER_Y + TINY), (FLOOR_MIN, top))))
    return features


# ---- Fasteners ----
def fixings():
    """All screws: (fixing, part it threads into, parts it clamps)."""
    items = []
    for k, (x, y) in enumerate(FRAME_SCREWS):
        items.append(screw_fixing(
            f"frame_{k}", screw(FRAME_SCREW_LENGTH), base="base", clamp=("deck", "divider"),
            direction="minus_z", center=(x, y), seat_mm=DECK_TOP_Z - COUNTERBORE[1], joint_mm=DIVIDER_BOTTOM_Z,
            min_engagement_mm=MIN_ENGAGEMENT, min_boss_wall_mm=MIN_BOSS_WALL, tip_clearance_mm=TIP_CLEARANCE,
            counterbore_mm=COUNTERBORE[0], counterbore_from_mm=DECK_TOP_Z, release=Release("remove_tonearm")))
    for k, (x, y) in enumerate(DECK_SCREWS):
        items.append(screw_fixing(
            f"deck_{k}", screw(DECK_SCREW_LENGTH), base="divider", clamp=("deck",),
            direction="minus_z", center=(x, y), seat_mm=DECK_TOP_Z - COUNTERBORE[1], joint_mm=DECK_BOTTOM_Z,
            min_engagement_mm=MIN_ENGAGEMENT, min_boss_wall_mm=MIN_BOSS_WALL, tip_clearance_mm=TIP_CLEARANCE,
            counterbore_mm=COUNTERBORE[0], counterbore_from_mm=DECK_TOP_Z, release=Release("remove_tonearm")))
    hub_top = POST_TOP_Z + HUB_HEIGHT
    items.append(screw_fixing(
        "tonearm", screw(TONEARM_SCREW_LENGTH), base="deck", clamp=("tonearm",),
        direction="minus_z", center=TONEARM_PIVOT, seat_mm=hub_top - COUNTERBORE[1], joint_mm=POST_TOP_Z,
        min_engagement_mm=MIN_ENGAGEMENT, min_boss_wall_mm=MIN_BOSS_WALL, tip_clearance_mm=TIP_CLEARANCE,
        counterbore_mm=COUNTERBORE[0], counterbore_from_mm=hub_top, release=Release(None)))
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
    return [add(f"{id}_{k}", Cylinder("z", p, PEG_DIAMETER / 2, (z, z + PEG_HEIGHT)), "mount")
            for k, p in enumerate(points)]


def peg_holes(id, points, z):
    return [hole(f"{id}_{k}", "z", p, PEG_HOLE_DIAMETER, (z - OVERRUN, z + PEG_HOLE_DEPTH))
            for k, p in enumerate(points)]


# ---- Parts ----
def base_features():
    return tuple([add("block", outer((0.0, DIVIDER_BOTTOM_Z)), "base")]
                 + lower_duct_features()
                 + pegs("peg", BASE_PEGS, DIVIDER_BOTTOM_Z)
                 + fixing_features("base"))


def divider_features():
    features = [add("block", outer((DIVIDER_BOTTOM_Z, DECK_BOTTOM_Z)), "base")]
    features += upper_duct_features()
    features.append(cut("rear_gap", box((-INNER_X, INNER_X), (DIVIDER_REAR_Y, INNER_Y),
                                        (DIVIDER_BOTTOM_Z - OVERRUN, DECK_BOTTOM_Z + OVERRUN))))
    features += peg_holes("peg_hole", BASE_PEGS, DIVIDER_BOTTOM_Z)
    features += pegs("peg", DIVIDER_PEGS, DECK_BOTTOM_Z)
    features += fixing_features("divider")
    return tuple(features)


def hood_features():
    x, y, z = (HOOD_X0, HOOD_X1), (HOOD_Y0, HOOD_Y1), (DECK_TOP_Z - TINY, HOOD_TOP_Z)
    features = [add("hood", box(x, y, z), "wall")]
    r = HOOD_CORNER
    for i, sx in enumerate(("plus_x", "minus_x")):
        for j, sy in enumerate(("plus_y", "minus_y")):
            features.append(cut(f"hood_corner_{i}{j}", Fillet("z", (x[i], y[j]), r, z, (sx, sy))))
    for i, sx in enumerate(("plus_x", "minus_x")):
        features.append(cut(f"hood_top_side_{i}", Fillet("y", (x[i], HOOD_TOP_Z), r, y, (sx, "minus_z"))))
    features.append(cut("hood_top_front", Fillet("x", (HOOD_Y0, HOOD_TOP_Z), r, x, ("plus_y", "minus_z"))))
    # Chamber: floor at the platter top, ceiling at 45 degrees from the apex, open at the rear.
    rise = HOOD_Y1 + OVERRUN - APEX_Y
    features.append(cut("chamber", Chamfer("x", (HOOD_Y1 + OVERRUN, PHONE_REST_Z), (rise, rise), CHAMBER_X,
                                           ("minus_y", "plus_z"))))
    return features


def deck_features():
    cx, cy = PLATTER_CENTER
    top = DECK_TOP_Z + PLATTER_THICKNESS
    features = [add("plate", outer((DECK_BOTTOM_Z, DECK_TOP_Z)), "base")]
    features += hood_features()
    features += [
        add("platter", Cylinder("z", PLATTER_CENTER, PLATTER_DIAMETER / 2, (DECK_TOP_Z - TINY, top)), "base"),
        cut("label", Cylinder("z", PLATTER_CENTER, LABEL_DIAMETER / 2, (top - LABEL_DEPTH, top + OVERRUN))),
        hole("spindle", "z", PLATTER_CENTER, SPINDLE_DIAMETER, (top - SPINDLE_DEPTH, top + OVERRUN), "generic"),
        cut("slot", box(CHAMBER_X, (APEX_Y, UPPER_START_Y), (DECK_BOTTOM_Z - OVERRUN, PHONE_REST_Z + TINY))),
        add("post", Cylinder("z", TONEARM_PIVOT, POST_DIAMETER / 2, (DECK_TOP_Z - TINY, POST_TOP_Z)), "mount"),
        add("arm_rest", Cylinder("z", (TONEARM_PIVOT[0], REST_Y), REST_DIAMETER / 2,
                                 (DECK_TOP_Z - TINY, POST_TOP_Z - REST_GAP)), "rib"),
    ]
    features += pegs("key", ((TONEARM_PIVOT[0] + KEY_OFFSET, TONEARM_PIVOT[1]),), POST_TOP_Z)
    features += peg_holes("peg_hole", DIVIDER_PEGS, DECK_BOTTOM_Z)
    features += fixing_features("deck")
    return tuple(features)


def tonearm_features():
    px, py = TONEARM_PIVOT
    z0 = POST_TOP_Z
    arm_x = (px - ARM_WIDTH / 2, px + ARM_WIDTH / 2)
    front = py - ARM_FRONT
    weight_y0 = py + HUB_DIAMETER / 2 + WEIGHT_GAP
    features = [
        add("hub", Cylinder("z", TONEARM_PIVOT, HUB_DIAMETER / 2, (z0, z0 + HUB_HEIGHT)), "base"),
        add("arm", box(arm_x, (front, weight_y0 + TINY), (z0, z0 + ARM_HEIGHT)), "rib"),
        add("headshell", box((arm_x[1] - SHELL[0], arm_x[1]), (front, front + SHELL[1]), (z0, z0 + SHELL[2])), "rib"),
        add("weight", box((px - WEIGHT[0] / 2, px + WEIGHT[0] / 2), (weight_y0, weight_y0 + WEIGHT[1]),
                          (z0, z0 + WEIGHT[2])), "rib"),
    ]
    features += peg_holes("key_hole", ((px + KEY_OFFSET, py),), z0)
    features += fixing_features("tonearm")
    return tuple(features)


def spacer_features(side, index):
    """Spacer standing on the hood floor against the side wall (index 0) or the spacer before it."""
    if side < 0:
        x0 = CHAMBER_X[0] + index * SPACER_PITCH
    else:
        x0 = CHAMBER_X[1] - index * SPACER_PITCH - SPACER_THICKNESS
    x = (x0, x0 + SPACER_THICKNESS)
    y = (SPACER_FRONT_Y, HOOD_Y1 + SPACER_GRIP)
    top = ceiling_z(HOOD_Y1) - SPACER_TOP_GAP
    drop = HOOD_Y1 - SPACER_FRONT_Y
    return (
        add("plate", box(x, y, (PHONE_REST_Z, top)), "base"),
        cut("slope", Chamfer("x", (SPACER_FRONT_Y, top), (drop, drop), x, ("plus_y", "minus_z"))),
    )


def spacer_id(side, index):
    return f"spacer_{'left' if side < 0 else 'right'}_{index}"


def plan(up):
    return ManufacturingPlan(id="fdm", process=FDM, source=FDM_SOURCE, orientation=Orientation(up=up))


def printed_parts(spacers=2 * SPACER_MAX_PER_SIDE):
    parts = [
        Part("base", base_features(), manufacturing=(plan("plus_z"),), adopted="fdm"),
        Part("divider", divider_features(), manufacturing=(plan("plus_z"),), adopted="fdm"),
        Part("deck", deck_features(), manufacturing=(plan("plus_z"),), adopted="fdm"),
        Part("tonearm", tonearm_features(), manufacturing=(plan("plus_z"),), adopted="fdm"),
    ]
    for side, index in spacer_places(spacers):
        parts.append(Part(spacer_id(side, index), spacer_features(side, index),
                          manufacturing=(plan("plus_x" if side < 0 else "minus_x"),), adopted="fdm"))
    return tuple(parts)


def assembly(spacers):
    steps = [Step("remove_tonearm", ("tonearm",), (Move("plus_z"),))]
    for side, index in reversed(spacer_places(spacers)):
        steps.append(Step(f"remove_{spacer_id(side, index)}", (spacer_id(side, index),), (Move("plus_y"),)))
    steps += [
        Step("remove_deck", ("deck",), (Move("plus_z"),)),
        Step("remove_divider", ("divider",), (Move("plus_z"),)),
    ]
    return Assembly(steps=tuple(steps))


# ---- Phones as envelope boxes ----
def phone_keepout(width, length, thickness, spacers):
    """Phone lying on the platter, bottom edge pushed under the hood until its top edge meets the ceiling."""
    left, right = open_chamber(spacers)
    centre = (left + right) / 2
    edge = phone_edge_y(thickness) + PHONE_EDGE_GAP
    return Keepout("phone", box((centre - width / 2, centre + width / 2), (edge, edge + length),
                                (PHONE_REST_Z, PHONE_REST_Z + thickness)), TOUCH)


def policy(voxel_mm, required=None):
    default = Policy().required
    return Policy(min_feature_mm=MIN_FEATURE, voxel_mm=voxel_mm, min_neck_mm=MIN_WALL,
                  required=default if required is None else required)


def assembly_model(voxel_mm=VOXEL):
    """All parts with the most spacers, screws and the order of assembly."""
    spacers = 2 * SPACER_MAX_PER_SIDE
    items = fixings()
    return Model(
        parts=printed_parts(spacers),
        assembly=assembly(spacers),
        sweeps=tuple(f.sweep for f in items),
        fasteners=tuple(f.fastener for f in items),
        policy=policy(voxel_mm),
    )


PHONE_RULES = ("valid_solid", "single_solid", "keepout_clearance", "part_interference")


def phone_model(width, length, thickness):
    """The parts that a phone of this size meets, with its spacers and the phone as a keepout."""
    spacers = spacer_count(width)
    parts = tuple(p for p in printed_parts(spacers) if p.id in ("deck", "tonearm") or p.id.startswith("spacer"))
    return Model(parts=parts, keepouts=(phone_keepout(width, length, thickness, spacers),),
                 policy=policy(VOXEL, PHONE_RULES))


def variants():
    """(name, model) of everything build.py checks."""
    items = [("assembly", assembly_model())]
    for w, l, t in PHONE_BOXES:
        items.append((f"phone_{w:g}x{l:g}x{t:g}", phone_model(w, l, t)))
    return items
