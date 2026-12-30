"""Dimensions, horn geometry and part layout of the phone amp speaker, mm.

Coordinates: x to the right, y toward the back, z up; the cabinet stands on
z = 0 and its footprint is centred on the origin. The phone stands on the lid
in portrait, leaning back at PHONE_ANGLE from the desk, screen to the front,
with its bottom edge in the V of the cradle.

Sound path:

1. The bottom-edge speaker faces down into the V of the cradle. The V is
   formed by the backrest plane (the phone's back lies on it) and a ceiling
   plane 45 degrees in front of it; the phone slides down until the front edge
   of its bottom face touches the ceiling, which closes the chamber. Spacers
   beside a narrow phone close the rest of the chamber width.
2. The throat slot (84 x 7 mm) runs down from the bottom of the V through the
   lid into the upper layer.
3. The upper layer runs back under the lid in the top of the deck: first 7 mm
   high with its width growing in plan from 84 mm to the full inner width,
   then full width with its floor falling.
4. At the rear it turns down into the back slab, between the rear face of the
   deck and core and the back wall; the slab gets deeper toward the bottom.
5. At the bottom it turns forward into the lower layer, between the floor of
   the tub and the underside of the core; the floor falls toward the front.
6. The mouth is the lower part of the front grille.

The cross-sectional area follows one exponential law S(s) = S0 exp(m s)
along the centre line from the end of the slot to the mouth. The flare m is
chosen; the depth of the slab and the height of the core follow from the
law and the fixed height of the tub, and the mouth from the law at the end.
The typedsolid model (model.py) draws curved walls and sloped floors as
straight pieces between points SEGMENT mm apart on this law.

This module does not depend on a geometry library; model.py, the build and
check scripts and render.py read it.
"""

import math

import numpy as np


# Phones covered: standing in portrait, bottom edge in the cradle.
PHONE_MAX_WIDTH = 80.0
PHONE_MAX_LENGTH = 170.0
PHONE_MIN_LENGTH = 146.0
PHONE_MIN_THICKNESS = 7.0
PHONE_MAX_THICKNESS = 12.0

SPEED_OF_SOUND = 343.0          # m/s, 20 C
AIR_DENSITY = 1.204             # kg/m^3, 20 C

# Cabinet.
OUTER_WIDTH = 260.0             # x
OUTER_DEPTH = 190.0             # y
WALL = 8.0                      # side walls, back wall, and the grille in front
INNER_WIDTH = OUTER_WIDTH - 2 * WALL
INNER_DEPTH = OUTER_DEPTH - 2 * WALL
INNER_X = INNER_WIDTH / 2
INNER_Y = INNER_DEPTH / 2       # the mouth plane is y = -INNER_Y
CORNER = 6.0                    # radius of the vertical outer corners of tub and lid
FLOOR_MIN = 3.0                 # tub floor under the mouth
LID_Z = 190.0                   # top of the tub walls and underside of the lid
LID_THICKNESS = 6.0             # 3.4 mm counterbores leave 2.6 mm under the screw heads
LID_TOP_Z = LID_Z + LID_THICKNESS
FIT = 0.3                       # gap between the core or deck and the tub walls, each side
CORE_GAP = 0.2                  # between the lower fins and the underside of the core

# Horn.
THROAT_WIDTH = 84.0             # x, along the phone's bottom edge
THROAT_DEPTH = 7.0              # y
THROAT_AREA = THROAT_WIDTH * THROAT_DEPTH
FLARE = 9.0e-3                  # 1/mm; cut-off m c / (4 pi) = 246 Hz
UPPER_HEIGHT = 7.0              # upper layer while its width grows
DECK_FLOOR = 3.0                # deck under the deepest point of the upper layer
FIN_THICKNESS = 2.0
FIN_COUNT = 3                   # the wide parts of the upper and lower layers in four ducts
FIN_START_WIDTH = 150.0         # upper fins begin where the open width reaches this
OPEN_WIDTH = INNER_WIDTH - FIN_COUNT * FIN_THICKNESS
FULL_AREA = OPEN_WIDTH * UPPER_HEIGHT

# Cradle on the lid. The V: the backrest plane rises from the apex at
# PHONE_ANGLE toward the back, the ceiling plane at PHONE_ANGLE + WEDGE_ANGLE.
PHONE_ANGLE = 65.0              # phone from the desk
WEDGE_ANGLE = 45.0              # ceiling from the backrest plane
PHONE_X = 0.0
APEX_Y = -78.0
APEX_Z = LID_TOP_Z + 3.0
SLOT_FRONT_Y = APEX_Y - 2.0     # the ceiling stays whole in front of this
UPPER_START_Y = APEX_Y + 5.0    # rear edge of the slot: s = 0
HOOD_HALF = THROAT_WIDTH / 2 + 3.0
HOOD_FRONT_Y = APEX_Y - 14.0
HOOD_TOP_Z = APEX_Z + 18.0      # front block and side walls of the cradle
HOOD_CORNER = 3.0
BACKREST_REACH = 85.0           # along the backrest plane from the apex; below the camera of the phones
BACKREST_THICKNESS = 5.0        # across the plane, at the top
BACKREST_FOOT_Y = UPPER_START_Y + 12.0   # rear face of the backrest at the lid, behind the slot
CHAMBER_X = (PHONE_X - THROAT_WIDTH / 2, PHONE_X + THROAT_WIDTH / 2)

_C, _S = math.cos(math.radians(PHONE_ANGLE)), math.sin(math.radians(PHONE_ANGLE))
_CEILING = PHONE_ANGLE + WEDGE_ANGLE
ALONG = (_C, _S)                # (y, z) up the phone from the bottom edge
NORMAL = (-_S, _C)              # (y, z) out of the screen
BACKREST_TOP_Z = APEX_Z + BACKREST_REACH * _S


def backrest_y(z):
    """y of the backrest plane (the phone's back) at height z."""
    return APEX_Y + (z - APEX_Z) / math.tan(math.radians(PHONE_ANGLE))


def ceiling_y(z):
    """y of the ceiling plane at height z (it leans forward)."""
    return APEX_Y + (z - APEX_Z) / math.tan(math.radians(_CEILING))


def ceiling_z(y):
    """Height of the ceiling plane at y (in front of the apex)."""
    return APEX_Z + (y - APEX_Y) * math.tan(math.radians(_CEILING))


def backrest_rear_y(z):
    """y of the rear face of the backrest at height z."""
    return backrest_y(z) + BACKREST_THICKNESS / _S


SLOT_TOP_Z = APEX_Z + (UPPER_START_Y - APEX_Y) * math.tan(math.radians(PHONE_ANGLE))
SLOT_LENGTH = APEX_Z - LID_Z    # vertical part of the throat duct below the apex


def elementwise(function, values):
    """Apply a math function to a scalar or an array.

    NumPy's own exp, log, sin and cos pick SIMD code by CPU and can differ in
    the last bit between machines; the math module gives the same value on
    every x86-64 CPU, so the geometry and the STL bytes do not depend on it.
    """
    array = np.asarray(values, dtype=np.float64)
    if array.ndim == 0:
        return function(float(array))
    flat = np.fromiter((function(float(v)) for v in array.ravel()), dtype=np.float64,
                       count=array.size)
    return flat.reshape(array.shape)


def area(s):
    """Design cross-sectional area (mm^2) at path coordinate s (mm) from the slot."""
    return elementwise(lambda v: THROAT_AREA * math.exp(FLARE * v), s)


def _area(s):
    return THROAT_AREA * math.exp(FLARE * s)


def cutoff_frequency():
    """Flare cut-off of the exponential law, Hz."""
    return FLARE * 1000.0 * SPEED_OF_SOUND / (4 * math.pi)


def _bend(a, b):
    """Centre-line length of a quarter turn between ducts a and b mm wide."""
    return math.pi * (a + b) / 8


def solve_layout():
    """Positions along the path that make the folds consistent with the law.

    The upper layer ends at the rear face of the deck, which is set back from
    the back wall by the slab depth at the top of the slab; the core underside
    is the top of the mouth. Each depends on the others through the law, so
    the values are found by iteration.
    """
    slab_top = 10.0
    lower_start = 20.0
    core_bottom = 100.0
    for _ in range(200):
        upper = INNER_Y - slab_top - UPPER_START_Y
        rear_height = _area(upper) / OPEN_WIDTH
        top_bend = _bend(rear_height, slab_top)
        slab_start = upper + top_bend
        slab_top_z = LID_Z - rear_height
        slab = slab_top_z - core_bottom
        slab_bottom = _area(slab_start + slab) / INNER_WIDTH
        bottom_bend = _bend(slab_bottom, lower_start)
        lower_start_s = slab_start + slab + bottom_bend
        lower_y = INNER_Y - slab_bottom
        length = lower_start_s + lower_y + INNER_Y
        mouth = _area(length) / OPEN_WIDTH
        new = (_area(slab_start) / INNER_WIDTH, _area(lower_start_s) / OPEN_WIDTH, FLOOR_MIN + mouth)
        if max(abs(a - b) for a, b in zip(new, (slab_top, lower_start, core_bottom))) < 1e-10:
            break
        slab_top, lower_start, core_bottom = new
    else:
        raise ValueError("the fold layout does not converge for this flare")
    return {
        "upper_length": upper, "rear_height": rear_height, "top_bend": top_bend,
        "slab_start": slab_start, "slab_top_z": slab_top_z, "slab_length": slab,
        "slab_top_depth": slab_top, "slab_bottom_depth": slab_bottom,
        "bottom_bend": bottom_bend, "lower_start": lower_start_s, "lower_start_height": lower_start,
        "lower_y": lower_y, "length": length, "mouth_height": mouth, "core_bottom": core_bottom,
    }


LAYOUT = solve_layout()
UPPER_LENGTH = LAYOUT["upper_length"]
REAR_HEIGHT = LAYOUT["rear_height"]
SLAB_START = LAYOUT["slab_start"]
SLAB_TOP_Z = LAYOUT["slab_top_z"]
SLAB_LENGTH = LAYOUT["slab_length"]
LOWER_START = LAYOUT["lower_start"]
LOWER_Y = LAYOUT["lower_y"]                 # rear end of the lower layer under the core
HORN_LENGTH = LAYOUT["length"]
MOUTH_HEIGHT = LAYOUT["mouth_height"]
MOUTH_AREA = OPEN_WIDTH * MOUTH_HEIGHT
CORE_Z = LAYOUT["core_bottom"]              # underside of the core, top of the mouth
DECK_Z = SLAB_TOP_Z - DECK_FLOOR            # underside of the deck, top of the core
DECK_REAR_Y = INNER_Y - LAYOUT["slab_top_depth"]
UPPER_FULL_S = math.log(FULL_AREA / THROAT_AREA) / FLARE   # the upper layer reaches full width
LOWER_FLOOR_REAR_Z = CORE_Z - LAYOUT["lower_start_height"]  # floor under the back slab


# ---- The three layers as functions of position ----
def upper_s(y):
    return np.asarray(y, dtype=np.float64) - UPPER_START_Y


def upper_floor_z(s):
    """Floor of the upper layer at s: 7 mm below the lid, then lower at full width."""
    if s <= UPPER_FULL_S:
        return LID_Z - UPPER_HEIGHT
    return LID_Z - _area(s) / OPEN_WIDTH


def slab_s(z):
    return SLAB_START + (SLAB_TOP_Z - np.asarray(z, dtype=np.float64))


def slab_y(z):
    """Rear face of the deck and the core (front of the slab) at height z."""
    return INNER_Y - area(slab_s(z)) / INNER_WIDTH


def lower_s(y):
    return LOWER_START + (LOWER_Y - np.asarray(y, dtype=np.float64))


def lower_floor_z(y):
    """Top of the tub floor in the lower layer at y."""
    y = np.clip(np.asarray(y, dtype=np.float64), -INNER_Y, LOWER_Y)
    return CORE_Z - area(lower_s(y)) / OPEN_WIDTH


def upper_fin_start():
    return math.log(FIN_START_WIDTH * UPPER_HEIGHT / THROAT_AREA) / FLARE


def fin_thickness(s):
    """Thickness of an upper fin at s (none before the fins begin)."""
    return FIN_THICKNESS if s >= upper_fin_start() else 0.0


def upper_walls(s):
    """Inner faces (x_left, x_right) of the upper channel at s; the tub walls at full width."""
    if s >= UPPER_FULL_S:
        return -INNER_X, INNER_X
    open_width = _area(s) / UPPER_HEIGHT
    width = open_width + FIN_COUNT * fin_thickness(s)
    return PHONE_X - width / 2, PHONE_X + width / 2


def upper_fin_centres(s):
    left, right = upper_walls(s)
    t = fin_thickness(s)
    duct = (right - left - FIN_COUNT * t) / (FIN_COUNT + 1)
    return [left + (k + 1) * duct + (k + 0.5) * t for k in range(FIN_COUNT)]


def upper_ducts(s):
    """(x_left, x_right) of each duct of the upper layer at s, left to right."""
    left, right = upper_walls(s)
    if s < upper_fin_start():
        return [(left, right)]
    t = fin_thickness(s)
    step = 0.5
    end = UPPER_LENGTH
    ahead = upper_fin_centres(min(s + step, end))
    behind = upper_fin_centres(max(s - step, upper_fin_start()))
    span = min(s + step, end) - max(s - step, upper_fin_start())
    centres = upper_fin_centres(s)
    # half of each fin in x, so that its thickness across its own direction is t
    half = [t / 2 * math.hypot(1.0, (a - b) / span) for a, b in zip(ahead, behind)]
    edges = [left] + [c - h for c, h in zip(centres, half)] + [right]
    starts = [left] + [c + h for c, h in zip(centres, half)]
    return [(starts[k], edges[k + 1]) for k in range(len(centres) + 1)]


def lower_fin_centres():
    duct = OPEN_WIDTH / (FIN_COUNT + 1)
    return [-INNER_X + (k + 1) * duct + (k + 0.5) * FIN_THICKNESS for k in range(FIN_COUNT)]


def lower_ducts():
    edges = [-INNER_X]
    for c in lower_fin_centres():
        edges += [c - FIN_THICKNESS / 2, c + FIN_THICKNESS / 2]
    edges.append(INNER_X)
    return [(edges[2 * k], edges[2 * k + 1]) for k in range(FIN_COUNT + 1)]


# ---- Bends: fills in the outer corners ----
def bend_chamfer(a, b):
    """Leg of the 45 degree fill in the outer corner of a turn between ducts a and b mm wide.

    A square corner is sqrt(2) times as wide across its diagonal as the ducts;
    a fill of leg (2 - sqrt(2)) w brings the diagonal back to w.
    """
    return (2 - math.sqrt(2)) * (a + b) / 2


TOP_BEND_CHAMFER = bend_chamfer(REAR_HEIGHT, LAYOUT["slab_top_depth"])
BOTTOM_BEND_CHAMFER = bend_chamfer(LAYOUT["slab_bottom_depth"], LAYOUT["lower_start_height"])
TOP_CHAMFER_STEEP = 1.25        # the top fill hangs over the bend: its vertical leg is longer
TOP_CHAMFER_LAND = 1.0          # vertical face at the top of the fill, against the lid


# ---- Pieces of the typedsolid model ----
SEGMENT = 10.0                  # mm between the points of the straight wall and floor pieces (area off the law by 0.1 % at most)


def upper_points():
    """Path coordinates s of the straight pieces of the upper layer.

    The fins begin and the layer reaches full width exactly at a point.
    """
    marks = sorted({0.0, upper_fin_start(), UPPER_FULL_S, UPPER_LENGTH})
    points = [0.0]
    for a, b in zip(marks, marks[1:]):
        n = max(1, int(math.ceil((b - a) / SEGMENT)))
        points += [a + (b - a) * i / n for i in range(1, n + 1)]
    return points


def slab_points():
    """z of the straight pieces of the slab face, top to bottom."""
    n = max(1, int(math.ceil((SLAB_TOP_Z - CORE_Z) / SEGMENT)))
    return [SLAB_TOP_Z - (SLAB_TOP_Z - CORE_Z) * i / n for i in range(n + 1)]


def lower_points():
    """y of the straight pieces of the sloped floor, front to rear."""
    n = int(math.ceil((LOWER_Y + INNER_Y) / SEGMENT))
    return [-INNER_Y + (LOWER_Y + INNER_Y) * i / n for i in range(n + 1)]


# ---- Grille: vertical bars, tied in rows; each slot ends in a pointed top ----
GRILLE_BAR = 2.4
GRILLE_PITCH_MAX = 10.5
GRILLE_TOP_RAIL = 14.0          # solid band under the lid
GRILLE_ROWS = 6
GRILLE_TIE = 3.0                # least height of the band between two rows of slots
GRILLE_ROOF = 1.2               # rise over half the slot width at the top of a slot (50 degrees)


def grille_columns():
    """(x_left, x_right) of each slot."""
    count = int(math.ceil(INNER_WIDTH / GRILLE_PITCH_MAX))
    pitch = INNER_WIDTH / count
    return [(-INNER_X + k * pitch + (GRILLE_BAR / 2 if k else 0.0),
             -INNER_X + (k + 1) * pitch - (GRILLE_BAR / 2 if k + 1 < count else 0.0)) for k in range(count)]


def grille_rows():
    """(z_bottom, z_shoulder, z_peak) of each row of slots, bottom to top."""
    bottom, top = FLOOR_MIN, LID_Z - GRILLE_TOP_RAIL
    cell = (top - bottom + GRILLE_TIE) / GRILLE_ROWS
    width = max(b - a for a, b in grille_columns())
    roof = GRILLE_ROOF * width / 2
    rows = []
    for k in range(GRILLE_ROWS):
        z0 = bottom + k * cell
        peak = z0 + cell - GRILLE_TIE
        rows.append((z0, peak - roof, peak))
    return rows


def grille_open_area(z_low, z_high):
    """Open area of the grille slots between two heights, mm^2."""
    total = 0.0
    for a, b in grille_columns():
        w = b - a
        for z0, shoulder, peak in grille_rows():
            total += w * max(0.0, min(shoulder, z_high) - max(z0, z_low))
            lo, hi = max(shoulder, z_low), min(peak, z_high)
            if hi > lo:
                # the pointed top narrows linearly to the peak
                total += w * ((peak - lo) + (peak - hi)) / (2 * (peak - shoulder)) * (hi - lo)
    return total


# ---- Fasteners: ISO 4762 M3 socket head cap screws, self-tapping into printed pilot holes ----
SCREW_MAJOR = 3.0
SCREW_HEAD = 5.5                # ISO 4762 M3 head diameter
SCREW_HEAD_HEIGHT = 3.0         # ISO 4762 M3 head height
SCREW_THROUGH = 3.4
SCREW_PILOT = 2.5
COUNTERBORE = (6.2, 3.4)        # diameter and depth: the head sits 0.4 mm below the surface
MIN_ENGAGEMENT = 6.0
MIN_BOSS_WALL = 1.6
TIP_CLEARANCE = 1.0
# Through the lid into the tub walls (corners, sides, and the rail over the grille).
FRAME_SCREW_LENGTH = 12.0
FRAME_SCREWS = ((-124.2, -89.2), (124.2, -89.2), (-124.2, 89.2), (124.2, 89.2),
                (-125.0, 0.0), (125.0, 0.0), (-70.0, -90.0), (70.0, -90.0))
# Through the lid into the deck beside the narrow part of the upper layer.
LID_SCREW_LENGTH = 12.0
LID_SCREWS = ((-95.0, -62.0), (95.0, -62.0), (-100.0, -12.0), (100.0, -12.0))
# Through the deck into columns in the core.
DECK_SCREW_LENGTH = 16.0
DECK_SCREWS = ((-115.8, -80.8), (115.8, -80.8), (-115.8, -30.0), (115.8, -30.0))

# Locating pegs on the tub walls into the lid.
PEG_DIAMETER = 4.0
PEG_HEIGHT = 2.5
PEG_HOLE_DIAMETER = 4.4
PEG_HOLE_DEPTH = 3.0
TUB_PEGS = ((-126.0, -45.0), (126.0, 45.0))

# Core: an open box under the deck, cut into four cells by ribs over the lower fins.
CORE_WALL = 2.4
CORE_FLOOR = 3.0
CORE_RIB = 2.4
CORE_COLUMN = 7.0               # square columns in the side cells under the deck screws

# ---- Knobs on the lid (appearance) ----
KNOB_DIAMETER = 16.0
KNOB_HEIGHT = 9.0
KNOB_Y = 68.0
KNOB_X = (70.0, 94.0, 118.0)
KNOB_MARK = (1.6, 6.0, 1.0)     # pointer groove on the top: width, length, depth

# ---- Width spacers in the cradle beside a narrow phone ----
# A spacer fills the V between the side wall (or the spacer before it) and the
# phone, above the slot, and stands out of the cradle as a grip.
SPACER_THICKNESS = 2.9
SPACER_PITCH = 3.0
SPACER_BOTTOM_Z = SLOT_TOP_Z + 1.0
SPACER_GRIP = 8.0               # above the cradle walls
SPACER_MAX_PER_SIDE = 2
PHONE_SIDE_CLEARANCE = 0.5      # least gap beside the phone, each side


def spacer_count(width):
    """Spacers for a phone of this width: as many as leave the side clearance."""
    count = int((THROAT_WIDTH - width - 2 * PHONE_SIDE_CLEARANCE) // SPACER_PITCH)
    return max(0, min(2 * SPACER_MAX_PER_SIDE, count))


def spacer_places(count):
    """(side, index) of each spacer: left gets the odd one."""
    left = (count + 1) // 2
    return [(-1, k) for k in range(left)] + [(1, k) for k in range(count - left)]


def open_chamber(count):
    """x range left free for the phone by count spacers."""
    left = (count + 1) // 2
    right = count - left
    return CHAMBER_X[0] + left * SPACER_PITCH, CHAMBER_X[1] - right * SPACER_PITCH


# ---- Phones ----
# Envelope boxes checked in the cradle: width, length, thickness.
PHONE_BOXES = ((80.0, 170.0, 12.0), (80.0, 170.0, 7.0), (75.0, 160.0, 9.5),
               (70.0, 146.0, 7.0), (70.0, 146.0, 12.0))
BOX_MASS = 0.30                 # kg, taken for the envelope boxes in the tipping check (no drawing)

# USB-C plug envelope from Apple's drawings ("recommended connector keepout",
# the same on every drawing): a stadium of this width and thickness with
# R3.25 ends, centred on the connector, kept clear this far out of the
# bottom face ("mating connector keepout area ... outward 14.0 mm").
PLUG_KEEPOUT = (12.45, 6.60, 14.0)


def envelope_radius(points):
    """Largest arc, tangent to both faces of a rounded corner or edge, that keeps every drawn profile
    point inside the modelled solid. points: (u, v) insets of the profile from the two faces."""
    radius = math.inf
    for u, v in points:
        radius = min(radius, u + v + math.sqrt(2 * u * v))
    return radius


def corner_points(values):
    """Corner profile of Apple's detail A: the listed offsets pair as (a_i, a_(n-i))."""
    return list(zip(values, reversed(values)))


def edge_points(half, pairs):
    """Edge profile of Apple's detail B: (height from mid-thickness, inset from the side) to (u, v)."""
    return [(inset, half - z) for z, inset in pairs]


def spaced(first, last, count):
    """Openings drawn at an even pitch with only the end ones dimensioned."""
    return tuple(first + (last - first) * k / (count - 1) for k in range(count))


# Phones drawn from Apple's dimensional drawings (developer.apple.com,
# accessories/dimensional-drawings), checked with their rounded corners and
# edges, the camera, the bottom-edge openings and the USB-C plug envelope.
# Frame of each drawing: the bottom view puts its datum (0.00) on the side
# away from the camera; openings and connector are distances from it.
# corner, edge: envelope_radius of the drawn profiles (detail A, detail B; the
# smaller of the two faces where they differ). plateau: x and y ranges from
# the back view (origin at the top corner on the camera side) and its height
# above the back glass; lenses: centre and diameter from detail D;
# lens_height: camera glass above the back glass. mass: Apple tech specs.
REAL_PHONES = {
    "iphone_17": {
        "drawing": "iPhone 17, 2025-09-09", "size": (71.45, 149.61, 7.95), "mass": 0.177,
        "corner": envelope_radius(corner_points((0.0, 0.02, 0.48, 2.26, 5.56, 9.87, 14.53, 19.23))),
        "edge": envelope_radius(edge_points(7.95 / 2, ((1.69, 0.0), (2.27, 0.0), (2.85, 0.05), (3.39, 0.27),
                                                       (3.78, 0.70), (3.93, 1.27)))),
        "plateau": ((1.18, 26.06), (1.34, 43.62), 1.78),
        "lenses": (((13.62, 13.62), 16.0), ((13.62, 31.34), 16.0)), "lens_height": 3.45,
        "openings": (19.71, 22.0, 24.22) + spaced(47.23, 56.25, 5), "opening_d": 1.35,
        "port_z": 3.97, "connector": 71.45 - 35.72,
    },
    "iphone_17_pro_max": {
        "drawing": "iPhone 17 Pro Max, 2025-09-09", "size": (77.98, 163.43, 8.75), "mass": 0.233,
        "corner": envelope_radius(corner_points((0.0, 0.04, 0.92, 3.80, 8.46, 13.90, 19.43))),
        "edge": min(envelope_radius(edge_points(8.75 / 2, ((1.50, 0.01), (2.99, 0.15), (4.24, 0.90),
                                                           (4.29, 1.20), (4.375, 2.61)))),
                    envelope_radius(edge_points(8.75 / 2, ((1.44, 0.0), (2.86, 0.17), (4.01, 0.97),
                                                           (4.35, 2.35), (4.375, 3.79))))),
        "plateau": ((1.0, 76.98), (1.0, 46.6), 2.55),
        "lenses": (((14.37, 14.37), 16.2), ((14.37, 33.61), 16.2), ((32.36, 23.99), 16.2)),
        "lens_height": 2.55 + 1.88,
        "openings": (15.41, 17.65, 19.91, 22.16, 24.42, 26.67, 51.30, 53.56, 55.81, 58.07, 60.32, 62.57),
        "opening_d": 1.53, "port_z": 4.375, "connector": 77.98 - 38.99,
    },
    "iphone_16_pro": {
        "drawing": "iPhone 16 Pro, 2024-09-19", "size": (71.45, 149.61, 8.25), "mass": 0.199,
        "corner": envelope_radius(corner_points((0.0, 0.04, 0.89, 3.74, 8.36, 13.75, 19.23))),
        "edge": envelope_radius(edge_points(8.25 / 2, ((1.84, 0.0), (2.86, 0.07), (3.76, 0.58), (4.10, 1.47),
                                                       (4.12, 2.41)))),
        "plateau": ((1.04, 45.22), (1.04, 46.54), 2.05),
        "lenses": (((14.17, 14.17), 16.2), ((14.17, 33.41), 16.2), ((32.16, 23.79), 16.2)),
        "lens_height": 4.28,
        "openings": (19.70, 22.0, 24.21) + spaced(47.23, 56.25, 5), "opening_d": 1.35,
        "port_z": 4.12, "connector": 71.45 - 35.72,
    },
    "iphone_16": {
        "drawing": "iPhone 16, 2024-09-19", "size": (71.63, 147.64, 7.81), "mass": 0.170,
        "corner": envelope_radius(corner_points((0.0, 0.04, 0.59, 2.29, 5.24, 9.06, 13.21, 17.40))),
        "edge": envelope_radius(edge_points(7.81 / 2, ((1.62, 0.0), (2.12, 0.0), (2.61, 0.02), (3.09, 0.13),
                                                       (3.50, 0.40), (3.77, 0.81)))),
        "plateau": ((1.09, 26.16), (1.25, 43.72), 1.85),
        "lenses": (((13.62, 13.62), 16.0), ((13.62, 31.34), 16.0)), "lens_height": 3.48,
        "openings": (19.75, 22.0, 24.26) + spaced(47.37, 56.39, 5), "opening_d": 1.35,
        "port_z": 3.91, "connector": 71.63 - 35.81,
    },
    "iphone_16e": {
        "drawing": "iPhone 16e, 2025-03-17", "size": (71.52, 146.71, 7.80), "mass": 0.167,
        "corner": envelope_radius([(15.89, 0.0), (11.38, 0.07), (6.97, 0.95), (3.22, 3.40), (0.70, 7.20),
                                   (0.06, 11.63), (0.0, 16.14)]),
        "edge": envelope_radius(edge_points(7.80 / 2, ((2.71, 0.0), (3.14, 0.01), (3.54, 0.14), (3.79, 0.49),
                                                       (3.82, 0.91)))),
        "plateau": None,
        "lenses": (((13.32, 13.32), 14.97),), "lens_height": 1.68,
        "openings": spaced(18.79, 24.83, 3) + spaced(46.69, 57.24, 5), "opening_d": 1.53,
        "port_z": 3.90, "connector": 71.52 - 35.76,
    },
}
# Read off the drawings to scale, as nothing dimensions them: the middle
# opening of the three on the datum side of iPhone 17, 16 Pro and 16 (22.0)
# and the lower edge of the iPhone 17 Pro Max camera plateau (46.6), and the
# inset of the iPhone 16e corner profile at 7.20 (0.70). The openings between
# the two dimensioned ends of each row are taken as evenly spaced.

# ---- Printing ----
# Material: Bambu PLA Basic, technical data sheet (typical values, ISO 1183 and
# ISO 527 on specimens printed at 100 % infill).
DENSITY = 1.24e-3               # g/mm^3
TENSILE_Z = 35.0                # MPa, across the layers
STRENGTH_FACTOR = 2.0           # the stress allowed is TENSILE_Z / this
# Print settings that the strength and mass checks take (README): two walls
# of 0.42 mm lines and 15 % sparse infill. Only the walls are counted in the
# strength check; the mass is walls over the whole surface plus the infill.
PRINT_WALL = 2 * 0.42           # mm
PRINT_INFILL = 0.15
GRAVITY = 9.81
# Fingertip force on a touchscreen, Asakawa et al. 2017 (PubMed 28314216): tap 0.50 +- 0.09 N, sliding gestures
# 0.79 +- 0.32 to 1.18 +- 0.47 N. The tipping and backrest checks take the largest mean plus three SD, at the
# top edge of the phone, in each direction.
DESIGN_PUSH = 1.18 + 3 * 0.47

BUILD_VOLUME = (330.0, 320.0, 325.0)   # Bambu Lab A2L, published value (W x D x H)
MIN_WALL = 1.2
MIN_FEATURE = 0.6               # least size of an added primitive
VOXEL = 0.4                     # grid of the printability checks
