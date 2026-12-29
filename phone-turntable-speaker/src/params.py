"""Dimensions, horn geometry and part layout of the phone turntable speaker, mm.

Coordinates: x to the right, y toward the back, z up; the plinth stands on
z = 0 and its footprint is centred on the origin. The phone lies face up on
the platter with its bottom edge toward the front (-y), and its bottom edge
slides under the hood at the front of the platter.

Sound path, all bends about the x axis (the long side of the throat):

1. The phone's bottom-edge speaker faces -y into the wedge chamber under the
   hood. The chamber ceiling rises at 45 degrees toward the phone, so the top
   edge of any phone 7 to 12 mm thick touches it and closes the chamber.
   Spacers beside a narrow phone close the rest of the chamber width.
2. The throat slot (84 x 7 mm) in the chamber floor runs down through the
   deck.
3. The upper layer (7 mm high, between divider and deck) runs back under the
   phone; its width grows in plan from 84 to 290 mm.
4. At the rear the sound turns down past the divider edge.
5. The lower layer (full width, between base floor and divider) runs to the
   front; its height grows from about 8 to 37 mm on a sloped floor.
6. The mouth is the full-width grille in the front face of the base.

The cross-sectional area follows one exponential law S(s) = S0 exp(m s)
from the end of the slot to the mouth. m is not chosen freely: it is fixed
by the throat area, the width of the upper layer at the rear and the length
available under the phone. The mouth height then follows from the same law.
The typedsolid model (model.py) draws the curved walls and the sloped floor
as straight pieces between points SEGMENT mm apart on this law.

This module does not depend on a geometry library; model.py, the build and
check scripts and render.py read it.
"""

import math

import numpy as np


# Phones covered: lying flat, face up, bottom edge toward the hood.
PHONE_MAX_WIDTH = 80.0
PHONE_MAX_LENGTH = 170.0
PHONE_MIN_THICKNESS = 7.0
PHONE_MAX_THICKNESS = 12.0

SPEED_OF_SOUND = 343.0          # m/s, 20 C
AIR_DENSITY = 1.204             # kg/m^3, 20 C

# Plinth.
WALL = 10.0                     # outer wall of base and divider rim
INNER_WIDTH = 290.0             # x
INNER_DEPTH = 230.0             # y
OUTER_WIDTH = INNER_WIDTH + 2 * WALL
OUTER_DEPTH = INNER_DEPTH + 2 * WALL
INNER_X = INNER_WIDTH / 2
INNER_Y = INNER_DEPTH / 2
FLOOR_MIN = 3.0                 # base floor under the mouth
DIVIDER_THICKNESS = 3.0
UPPER_HEIGHT = 7.0              # upper layer, between divider and deck
DECK_THICKNESS = 6.0             # 3.4 mm counterbores leave 2.6 mm under the screw heads
CHANNEL_WALL = 2.4              # side walls of the upper layer channel
FIN_THICKNESS = 2.0
FIN_COUNT = 3                   # splitting the wide part of the horn into 4 ducts
FIN_START_WIDTH = 150.0         # upper fins begin where the open width reaches this
FIN_NOSE = 20.0                 # fins taper from FIN_NOSE_THICKNESS over this length
FIN_NOSE_THICKNESS = 2.0       # no taper: the nose is squared across the fin

# Throat and hood.
THROAT_WIDTH = 84.0             # x, along the phone's bottom edge
THROAT_DEPTH = 7.0              # y; equal to PHONE_MIN_THICKNESS so no phone covers it
THROAT_AREA = THROAT_WIDTH * THROAT_DEPTH
WEDGE_ANGLE = 45.0              # chamber ceiling, degrees from the floor
HOOD_FLOOR = 4.0                # hood floor and platter above the deck top
HOOD_WALL = 3.0
HOOD_FRONT = 8.0                # material in front of the chamber apex
HOOD_REACH = 22.0               # chamber length from the apex toward the phone
HOOD_ROOF = 4.0                 # roof above the highest point of the ceiling
PHONE_X = -40.0                 # centre of the phone, throat and platter in x
APEX_Y = -75.0                  # front end of the chamber and of the slot

# Grille in the mouth: vertical bars in the front wall of the base.
GRILLE_BAR = 2.4
GRILLE_PITCH_MAX = 10.5         # the bars stand on the lower fins, so the pitch divides the fin spacing

# Platter and tonearm (appearance; the platter also carries the phone).
PLATTER_DIAMETER = 150.0
PLATTER_THICKNESS = HOOD_FLOOR
PLATTER_GAP = 1.0               # between the platter and the rear of the hood

# Derived positions.
UPPER_START_Y = APEX_Y + THROAT_DEPTH       # rear edge of the slot: s = 0
SLOT_LENGTH = HOOD_FLOOR + DECK_THICKNESS   # vertical part of the throat duct
FIN_WIDTH_TOTAL = FIN_COUNT * FIN_THICKNESS
OPEN_WIDTH = INNER_WIDTH - FIN_WIDTH_TOTAL  # open width of the lower layer
UPPER_END_AREA = OPEN_WIDTH * UPPER_HEIGHT


def _bend(flare, divider_rear):
    """Length of the rear bend and the lower-layer height where it ends."""
    upper = divider_rear - UPPER_START_Y
    height = UPPER_END_AREA / OPEN_WIDTH
    for _ in range(50):
        offset = UPPER_HEIGHT / 2 + DIVIDER_THICKNESS + height / 2
        length = math.pi * offset / 2
        height = UPPER_END_AREA * math.exp(flare * length) / OPEN_WIDTH
    return length, height, upper


def solve_layout():
    """Flare rate, rear gap and bend length that make the geometry consistent.

    The upper layer must open from the throat to OPEN_WIDTH exactly at the
    rear edge of the divider; the gap behind that edge carries the area at
    the middle of the bend, and that gap in turn moves the edge.
    """
    gap = 8.0
    for _ in range(100):
        divider_rear = INNER_Y - gap
        upper = divider_rear - UPPER_START_Y
        flare = math.log(UPPER_END_AREA / THROAT_AREA) / upper
        bend, lower_start_height, _ = _bend(flare, divider_rear)
        middle_area = UPPER_END_AREA * math.exp(flare * bend / 2)
        new_gap = middle_area / INNER_WIDTH
        if abs(new_gap - gap) < 1e-9:
            break
        gap = new_gap
    return {
        "flare": flare,                       # 1/mm
        "gap": gap,
        "divider_rear": divider_rear,
        "upper_length": upper,
        "bend_length": bend,
        "lower_start_height": lower_start_height,
    }


LAYOUT = solve_layout()
FLARE = LAYOUT["flare"]
DIVIDER_REAR_Y = LAYOUT["divider_rear"]
UPPER_LENGTH = LAYOUT["upper_length"]
BEND_LENGTH = LAYOUT["bend_length"]
REAR_GAP = LAYOUT["gap"]
LOWER_LENGTH = DIVIDER_REAR_Y + INNER_Y     # from the divider edge to the mouth plane
HORN_LENGTH = UPPER_LENGTH + BEND_LENGTH + LOWER_LENGTH
MOUTH_HEIGHT = THROAT_AREA * math.exp(FLARE * HORN_LENGTH) / OPEN_WIDTH
MOUTH_AREA = MOUTH_HEIGHT * OPEN_WIDTH

# Heights of the stack.
DIVIDER_BOTTOM_Z = FLOOR_MIN + MOUTH_HEIGHT
DIVIDER_TOP_Z = DIVIDER_BOTTOM_Z + DIVIDER_THICKNESS
DECK_BOTTOM_Z = DIVIDER_TOP_Z + UPPER_HEIGHT
DECK_TOP_Z = DECK_BOTTOM_Z + DECK_THICKNESS
PHONE_REST_Z = DECK_TOP_Z + HOOD_FLOOR       # platter top and chamber floor

# Hood and platter in plan.
HOOD_X0 = PHONE_X - THROAT_WIDTH / 2 - HOOD_WALL
HOOD_X1 = PHONE_X + THROAT_WIDTH / 2 + HOOD_WALL
HOOD_Y0 = APEX_Y - HOOD_FRONT
HOOD_Y1 = APEX_Y + HOOD_REACH
HOOD_TOP_Z = PHONE_REST_Z + HOOD_REACH * math.tan(math.radians(WEDGE_ANGLE)) + HOOD_ROOF
PLATTER_CENTER = (PHONE_X, HOOD_Y1 + PLATTER_GAP + PLATTER_DIAMETER / 2)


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


def cutoff_frequency():
    """Flare cut-off of the exponential law, Hz."""
    return FLARE * 1000.0 * SPEED_OF_SOUND / (4 * math.pi)


def upper_s(y):
    return np.asarray(y, dtype=np.float64) - UPPER_START_Y


def lower_s(y):
    return UPPER_LENGTH + BEND_LENGTH + (DIVIDER_REAR_Y - np.asarray(y, dtype=np.float64))


def fin_count(open_width):
    return FIN_COUNT if open_width >= FIN_START_WIDTH else 0


def upper_fin_start():
    """Path coordinate where the upper fins begin."""
    return math.log(FIN_START_WIDTH * UPPER_HEIGHT / THROAT_AREA) / FLARE


def fin_thickness(s):
    """Thickness of an upper fin at s: tapered nose, then FIN_THICKNESS."""
    start = upper_fin_start()
    if s < start:
        return 0.0
    t = (s - start) / FIN_NOSE
    return FIN_NOSE_THICKNESS + min(t, 1.0) * (FIN_THICKNESS - FIN_NOSE_THICKNESS)


def upper_walls(s):
    """Inner faces (x_left, x_right) of the upper channel at path coordinate s."""
    open_width = float(area(s)) / UPPER_HEIGHT
    width = open_width + FIN_COUNT * fin_thickness(s)
    start_width = THROAT_WIDTH
    fraction = (width - start_width) / (INNER_WIDTH - start_width)
    centre = PHONE_X * (1.0 - fraction)
    return centre - width / 2, centre + width / 2


def upper_fin_centres(s):
    """x of the upper fin centre lines at s; their spacing leaves equal ducts."""
    left, right = upper_walls(s)
    t = fin_thickness(s)
    duct = (right - left - FIN_COUNT * t) / (FIN_COUNT + 1)
    return [left + (k + 1) * duct + (k + 0.5) * t for k in range(FIN_COUNT)]


def lower_fin_centres():
    duct = OPEN_WIDTH / (FIN_COUNT + 1)
    return [-INNER_X + (k + 1) * duct + (k + 0.5) * FIN_THICKNESS for k in range(FIN_COUNT)]


def lower_height(y):
    """Height of the lower layer at y (front of the divider edge)."""
    return area(lower_s(y)) / OPEN_WIDTH


def floor_z(y):
    """Top of the base floor at y."""
    y = np.asarray(y, dtype=np.float64)
    clipped = np.clip(y, -INNER_Y, DIVIDER_REAR_Y)
    return DIVIDER_BOTTOM_Z - lower_height(clipped)


def phone_edge_y(thickness):
    """y of the phone's bottom edge when its top edge touches the ceiling."""
    return APEX_Y + thickness / math.tan(math.radians(WEDGE_ANGLE))


# ---- Pieces of the typedsolid model ----
SEGMENT = 5.0                   # mm between the points of the straight wall and floor pieces


def upper_points():
    """Path coordinates s of the straight pieces of the upper layer.

    The fins begin exactly at a point, so their blunt nose is a step and the
    pieces on each side follow the law on their own side.
    """
    start = upper_fin_start()
    before = max(1, int(math.ceil(start / SEGMENT)))
    after = max(1, int(math.ceil((UPPER_LENGTH - start) / SEGMENT)))
    points = [start * i / before for i in range(before + 1)]
    points += [start + (UPPER_LENGTH - start) * i / after for i in range(1, after + 1)]
    return points


def upper_ducts(s):
    """(x_left, x_right) of each duct of the upper layer at s, left to right."""
    left, right = upper_walls(s)
    if fin_count(float(area(s)) / UPPER_HEIGHT) == 0 or s < upper_fin_start():
        return [(left, right)]
    t = fin_thickness(s)
    centres = upper_fin_centres(s)
    step = 0.5
    ahead = upper_fin_centres(min(s + step, UPPER_LENGTH))
    behind = upper_fin_centres(max(s - step, upper_fin_start()))
    span = min(s + step, UPPER_LENGTH) - max(s - step, upper_fin_start())
    # half of each fin in x, so that its thickness across its own direction is t
    half = [t / 2 * math.hypot(1.0, (a - b) / span) for a, b in zip(ahead, behind)]
    edges = [left] + [c - h for c, h in zip(centres, half)] + [right]
    starts = [left] + [c + h for c, h in zip(centres, half)]
    return [(starts[k], edges[k + 1]) for k in range(len(centres) + 1)]


def lower_points():
    """y of the straight pieces of the sloped floor, front to rear."""
    count = int(math.ceil(LOWER_LENGTH / SEGMENT))
    return [-INNER_Y + LOWER_LENGTH * i / count for i in range(count + 1)]


def lower_ducts():
    """(x_left, x_right) of the four ducts of the lower layer."""
    edges = [-INNER_X]
    for c in lower_fin_centres():
        edges += [c - FIN_THICKNESS / 2, c + FIN_THICKNESS / 2]
    edges.append(INNER_X)
    return [(edges[2 * k], edges[2 * k + 1]) for k in range(FIN_COUNT + 1)]


def grille_pitch():
    """Bar pitch: the fin spacing in equal parts no wider than GRILLE_PITCH_MAX."""
    spacing = lower_fin_centres()[1] - lower_fin_centres()[0]
    return spacing / math.ceil(spacing / GRILLE_PITCH_MAX)


def grille_bars():
    """x of the grille bar centres: one on each lower fin and the fin spacing divided between."""
    pitch = grille_pitch()
    centre = lower_fin_centres()[FIN_COUNT // 2]
    count = int((INNER_X - GRILLE_BAR - abs(centre)) // pitch)
    return [centre + k * pitch for k in range(-count, count + 1)]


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
# Through the deck and the divider into the side and rear walls of the base.
# The front wall is the grille and takes no screw.
FRAME_SCREW_LENGTH = 20.0
FRAME_SCREWS = ((-150.0, -110.0), (150.0, -110.0), (-150.0, 0.0), (150.0, 0.0),
                (-150.0, 110.0), (150.0, 110.0), (-75.0, 120.0), (75.0, 120.0))
# Through the deck into the solid of the divider outside the upper channel.
DECK_SCREW_LENGTH = 10.0
DECK_SCREWS = ((-125.0, -100.0), (-125.0, -30.0), (-125.0, 30.0), (-40.0, -105.0),
               (40.0, -100.0), (115.0, -100.0), (115.0, -20.0), (115.0, 40.0))

# Locating pegs: on the base top into the divider, on the divider top into the deck.
PEG_DIAMETER = 4.0
PEG_HEIGHT = 2.5
PEG_HOLE_DIAMETER = 4.4
PEG_HOLE_DEPTH = 3.0
BASE_PEGS = ((-150.0, 60.0), (150.0, -60.0))
DIVIDER_PEGS = ((-110.0, 120.0), (110.0, -120.0))

# ---- Platter, tonearm (fixed, at rest beside the platter) ----
LABEL_DIAMETER = 50.0           # recessed centre label of the platter
LABEL_DEPTH = 0.6
SPINDLE_DIAMETER = 7.0          # spindle hole in the label (appearance)
SPINDLE_DEPTH = 2.0
TONEARM_PIVOT = (100.0, 70.0)
POST_DIAMETER = 24.0
POST_HEIGHT = 14.0
POST_TOP_Z = DECK_TOP_Z + POST_HEIGHT
HUB_DIAMETER = 20.0
HUB_HEIGHT = 8.0
ARM_WIDTH = 6.0
ARM_HEIGHT = 5.0
ARM_FRONT = 110.0               # from the pivot to the front of the arm tube
SHELL = (12.0, 18.0, 5.0)       # headshell x, y, z; its +x side is flush with the arm
WEIGHT = (14.0, 18.0, 10.0)     # counterweight x, y, z behind the hub
WEIGHT_GAP = 4.0                # between the hub and the counterweight
KEY_OFFSET = 5.5                # anti-rotation peg on the post, toward +x from the pivot (beside the arm)
REST_Y = TONEARM_PIVOT[1] - 85.0  # arm rest under the arm tube
REST_DIAMETER = 8.0
TONEARM_SCREW_LENGTH = 12.0

# ---- Width spacers in the hood beside a narrow phone ----
# A spacer fills the chamber between the side wall and the phone from the
# rear edge of the slot to the hood rear, under the ceiling, and sticks out
# behind the hood as a grip. Up to two stand on each side.
SPACER_THICKNESS = 2.9          # printed thickness
SPACER_PITCH = 3.0              # place of each further spacer
SPACER_FRONT_Y = UPPER_START_Y  # rear edge of the slot: the slot stays open
SPACER_GRIP = 6.0               # behind the hood rear
SPACER_TOP_GAP = 0.3            # below the ceiling
SPACER_MAX_PER_SIDE = 2
CHAMBER_X = (PHONE_X - THROAT_WIDTH / 2, PHONE_X + THROAT_WIDTH / 2)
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
# Envelope boxes for the typedsolid checks: width, length, thickness.
PHONE_BOXES = ((80.0, 170.0, 12.0), (80.0, 170.0, 7.0), (75.0, 160.0, 9.5),
               (70.0, 146.0, 7.0), (70.0, 146.0, 12.0))
# Phones drawn from Apple's dimensional drawings (Accessory Design Guidelines,
# "iPhone 17" dated 2025-09-09 and "iPhone 16 Pro" dated 2024-09-19), checked
# with their rounded corners and edges and the camera on the back.
# corner: plan radius of the outline (circle through the 45 degree point of
# the drawn corner profile); edge: radius of the rounded edges (circle
# through the drawn edge profile, which it meets within 0.15 mm); plateau:
# x and y ranges from the back view (origin at the top corner on the camera
# side, x across, y down the phone) and its height above the back glass;
# lens_height: the camera glass above the back glass, from the drawing.
# The lens centres and diameters are estimates (centred in the plateau,
# spaced along it); the lowest lens sets the tilt of the phone on the
# platter. speaker_x: distances of the bottom-edge openings from one side;
# port_z: their height above the back glass (mid-thickness).
REAL_PHONES = {
    "iphone_17": {
        "size": (71.45, 149.61, 7.95), "corner": 12.8, "edge": 2.24,
        "plateau": ((1.18, 26.06), (1.34, 43.62), 1.78),
        "lenses": (((13.62, 13.62), 8.0), ((13.62, 31.34), 8.0)), "lens_height": 3.45,
        "speaker_x": (42.65, 53.0), "port_z": 3.97,
    },
    "iphone_16_pro": {
        "size": (71.45, 149.61, 8.25), "corner": 12.8, "edge": 2.3,
        "plateau": ((1.04, 45.22), (1.04, 46.54), 2.05),
        "lenses": (((14.17, 14.17), 8.1), ((14.17, 33.41), 8.1), ((32.16, 23.79), 8.1)),
        "lens_height": 4.28,
        "speaker_x": (42.64, 53.0), "port_z": 4.12,
    },
}

# ---- Model ----
HOOD_CORNER = 3.0               # radius of the hood's vertical corners and top edges
REST_GAP = 0.3                  # between the arm rest and the arm
PHONE_EDGE_GAP = 0.05           # envelope boxes stop this short of the ceiling

# ---- Printing ----
BUILD_VOLUME = (330.0, 320.0, 325.0)   # Bambu Lab A2L, published value (W x D x H)
MIN_WALL = 1.2
MIN_FEATURE = 0.6               # least size of an added primitive
VOXEL = 0.4                     # grid of the printability checks
