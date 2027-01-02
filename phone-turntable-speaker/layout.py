"""Dimensions and horn geometry of the phone turntable speaker, mm.

Coordinates: x to the right, y toward the back, z up; the plinth stands on
z = 0 and its footprint is centred on the origin. The phone lies face up on
the platter with its bottom edge toward the front (-y), and its bottom edge
slides under the hood at the front of the platter.

Sound path, all bends about the x axis (the long side of the throat):

1. The phone's bottom-edge speaker faces -y into the wedge chamber under the
   hood. The chamber ceiling rises at 45 degrees toward the phone, so the top
   edge of any phone 7 to 12 mm thick touches it and closes the chamber.
2. The throat slot (84 x 7 mm) in the chamber floor runs down through the
   hood floor and the deck.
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
DECK_THICKNESS = 4.0
CHANNEL_WALL = 2.4              # side walls of the upper layer channel
FIN_THICKNESS = 2.0
FIN_COUNT = 3                   # splitting the wide part of the horn into 4 ducts
FIN_START_WIDTH = 150.0         # upper fins begin where the open width reaches this
FIN_NOSE = 20.0                 # fins taper from FIN_NOSE_THICKNESS over this length
FIN_NOSE_THICKNESS = 0.6

# Throat and hood.
THROAT_WIDTH = 84.0             # x, along the phone's bottom edge
THROAT_DEPTH = 7.0              # y; equal to PHONE_MIN_THICKNESS so no phone covers it
THROAT_AREA = THROAT_WIDTH * THROAT_DEPTH
WEDGE_ANGLE = 45.0              # chamber ceiling, degrees from the floor
HOOD_FLOOR = 4.0                # equal to the platter thickness
HOOD_WALL = 3.0
HOOD_FRONT = 8.0                # material in front of the chamber apex
HOOD_REACH = 22.0               # chamber length from the apex toward the phone
HOOD_ROOF = 4.0                 # roof above the highest point of the ceiling
PHONE_X = -40.0                 # centre of the phone, throat and platter in x
APEX_Y = -75.0                  # front end of the chamber and of the slot

# Grille in the mouth: vertical bars in the front wall of the base.
GRILLE_BAR = 2.4
GRILLE_PITCH = 10.0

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
