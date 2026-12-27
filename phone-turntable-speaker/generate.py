"""Phone turntable horn speaker: CadQuery geometry, checks and STL export, mm.

A passive folded exponential horn in a turntable-shaped plinth. The phone
lies face up on the platter; its bottom-edge speaker feeds the wedge chamber
under the hood, and the horn runs back under the phone in the upper layer,
turns down at the rear and comes forward in the lower layer to the grille.
Horn dimensions are derived in layout.py; this file builds the parts from
them, checks the parts and writes them as STL files.

Parts are exported in their assembled position (z up), which is also their
print orientation, except the tonearm, which is exported lying on its side.
verification.json records the checks: horn areas measured on the solids
against the design law, part sizes against the printer, overhangs, phone
fit and part interference.
"""

import json
import math
from pathlib import Path

import cadquery as cq

import acoustics
import layout as L


DIRECTORY = Path(__file__).resolve().parent

# Bambu Lab A2L build volume, published value (W x D x H).
BUILD_VOLUME = (330.0, 320.0, 325.0)

# Fasteners: M3 socket head screws hold the divider to the base, M3 flat
# head screws hold the deck to the divider; both cut their own thread.
PILOT_DIAMETER = 2.5
CLEARANCE_DIAMETER = 3.4
HEAD_COUNTERBORE = (6.2, 3.4)       # diameter, depth for an M3 socket head
COUNTERSINK_DIAMETER = 6.6          # 90 degree countersink for an M3 flat head
DIVIDER_SCREWS = ((-150.0, -90.0), (150.0, -90.0), (-150.0, 50.0), (150.0, 50.0),
                  (-75.0, 120.0), (75.0, 120.0))
DECK_SCREWS = ((-150.0, -118.0), (150.0, -118.0), (-150.0, 118.0), (150.0, 118.0),
               (-150.0, -20.0), (150.0, -20.0), (-80.0, -120.0), (80.0, -120.0),
               (0.0, 120.0))
DIVIDER_SCREW_LENGTH = 16.0
DECK_SCREW_LENGTH = 10.0

# Locating pegs on the deck and their holes in the parts that sit on it.
PEG_DIAMETER = 4.0
PEG_HEIGHT = 2.5
PEG_HOLE_DIAMETER = 4.3
PEG_HOLE_DEPTH = 3.0
HOOD_PEGS = ((L.PHONE_X - 30.0, L.APEX_Y - L.HOOD_FRONT / 2),
             (L.PHONE_X + 30.0, L.APEX_Y - L.HOOD_FRONT / 2))

# Appearance parts.
PLATTER_GROOVES = tuple(24.0 + 4.0 * i for i in range(12))   # radii of the rings
GROOVE_WIDTH = 0.8
GROOVE_DEPTH = 0.6
TONEARM_PIVOT = (100.0, 70.0)
TONEARM_TIP = (62.0, -40.0)
TONEARM_BASE_DIAMETER = 32.0
TONEARM_BASE_HEIGHT = 18.0
TENON = (6.0, 10.0, 8.0)            # thickness, length along the arm, depth
TENON_CLEARANCE = 0.3
ARM_THICKNESS = 6.0

STEP = 1.0                          # sampling of the horn walls, mm
OVERHANG_LIMIT = 45.0
MAX_BRIDGE_AREA = 40.0              # mm^2 of flat ceilings over peg holes
AREA_TOLERANCE = 0.03               # measured horn area against the law
MIN_WALL = 2.0


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate(
        (x0, y0, z0))


def plan_prism(points, z0, z1):
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(points).close().extrude(z1 - z0)


def yz_prism(points, x0, x1):
    """Polygon in the (y, z) plane extruded along +x from x0 to x1."""
    return (cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(points).close()
            .extrude(x1 - x0))


def samples(length):
    count = max(2, int(math.ceil(length / STEP)))
    return [length * i / count for i in range(count + 1)]


# Horn channels -----------------------------------------------------------------

def upper_channel_outline():
    """Inside faces of the upper channel in plan, from the slot to the divider edge."""
    left, right = [], []
    x0 = L.PHONE_X - L.THROAT_WIDTH / 2
    x1 = L.PHONE_X + L.THROAT_WIDTH / 2
    left.append((x0, L.APEX_Y))
    right.append((x1, L.APEX_Y))
    for s in samples(L.UPPER_LENGTH):
        xl, xr = L.upper_walls(s)
        y = L.UPPER_START_Y + s
        left.append((max(xl, -L.INNER_X), y))
        right.append((min(xr, L.INNER_X), y))
    return left + right[::-1]


def upper_walls_solid():
    inner = upper_channel_outline()
    z0, z1 = L.DIVIDER_TOP_Z, L.DECK_BOTTOM_Z
    channel = plan_prism(inner, z0, z1)
    outer = (cq.Workplane("XY", origin=(0, 0, z0)).polyline(inner).close()
             .offset2D(L.CHANNEL_WALL, "intersection").extrude(z1 - z0))
    walls = outer.cut(channel)
    # Keep the walls inside the rim and in front of the rear bend.
    return walls.intersect(box(-L.INNER_X, L.INNER_X, -L.INNER_Y, L.DIVIDER_REAR_Y, z0, z1))


def fin_outline(index):
    """Plan outline of one upper fin, offset from its centre line along the normal."""
    start = L.upper_fin_start()
    path = [start + s for s in samples(L.UPPER_LENGTH - start)]
    centre = [(L.upper_fin_centres(s)[index], L.UPPER_START_Y + s) for s in path]
    sides = ([], [])
    for i, s in enumerate(path):
        a = centre[max(i - 1, 0)]
        b = centre[min(i + 1, len(centre) - 1)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        norm = math.hypot(dx, dy)
        nx, ny = dy / norm, -dx / norm
        half = L.fin_thickness(s) / 2
        sides[0].append((centre[i][0] - nx * half, centre[i][1] - ny * half))
        sides[1].append((centre[i][0] + nx * half, centre[i][1] + ny * half))
    return sides[0] + sides[1][::-1]


def upper_fins_solid():
    fins = None
    for index in range(L.FIN_COUNT):
        fin = plan_prism(fin_outline(index), L.DIVIDER_TOP_Z, L.DECK_BOTTOM_Z)
        fins = fin if fins is None else fins.union(fin)
    return fins.intersect(box(-L.INNER_X, L.INNER_X, -L.INNER_Y, L.DIVIDER_REAR_Y,
                              L.DIVIDER_TOP_Z, L.DECK_BOTTOM_Z))


def lower_cavity():
    """Air of the lower layer, the rear bend floor and the mouth, before fins and bars."""
    front = -L.INNER_Y - L.WALL - 1.0
    top = L.DIVIDER_BOTTOM_Z + 1.0
    points = [(front, L.FLOOR_MIN), (-L.INNER_Y, L.FLOOR_MIN)]
    for s in samples(L.LOWER_LENGTH)[1:]:
        y = -L.INNER_Y + s
        points.append((y, float(L.floor_z(y))))
    rear_floor = float(L.floor_z(L.DIVIDER_REAR_Y))
    points += [(L.INNER_Y, rear_floor), (L.INNER_Y, top), (front, top)]
    return yz_prism(points, -L.INNER_X, L.INNER_X)


def lower_fins():
    fins = None
    for x in L.lower_fin_centres():
        fin = box(x - L.FIN_THICKNESS / 2, x + L.FIN_THICKNESS / 2,
                  -L.INNER_Y, L.DIVIDER_REAR_Y, 0.0, L.DIVIDER_BOTTOM_Z)
        fins = fin if fins is None else fins.union(fin)
    return fins


def grille_bars():
    bars = None
    count = int(L.INNER_WIDTH // L.GRILLE_PITCH)
    for k in range(1, count):
        x = -L.INNER_X + k * L.GRILLE_PITCH
        bar = box(x - L.GRILLE_BAR / 2, x + L.GRILLE_BAR / 2,
                  -L.INNER_Y - L.WALL, -L.INNER_Y, 0.0, L.DIVIDER_BOTTOM_Z)
        bars = bar if bars is None else bars.union(bar)
    return bars


# Parts --------------------------------------------------------------------------

def holes(workplane_z, points, diameter, depth):
    cutter = None
    for x, y in points:
        hole = (cq.Workplane("XY", origin=(x, y, workplane_z - depth))
                .circle(diameter / 2).extrude(depth + 0.01))
        cutter = hole if cutter is None else cutter.union(hole)
    return cutter


def make_base():
    outer_x, outer_y = L.OUTER_WIDTH / 2, L.OUTER_DEPTH / 2
    body = box(-outer_x, outer_x, -outer_y, outer_y, 0.0, L.DIVIDER_BOTTOM_Z)
    air = lower_cavity().cut(lower_fins()).cut(grille_bars())
    base = body.cut(air)
    base = base.cut(holes(L.DIVIDER_BOTTOM_Z, DIVIDER_SCREWS, PILOT_DIAMETER, 12.0))
    return finish("base", base)


def make_divider():
    outer_x, outer_y = L.OUTER_WIDTH / 2, L.OUTER_DEPTH / 2
    plate = box(-outer_x, outer_x, -outer_y, outer_y, L.DIVIDER_BOTTOM_Z, L.DIVIDER_TOP_Z)
    plate = plate.cut(box(-L.INNER_X, L.INNER_X, L.DIVIDER_REAR_Y, L.INNER_Y,
                          L.DIVIDER_BOTTOM_Z - 1, L.DIVIDER_TOP_Z + 1))
    rim = (box(-outer_x, outer_x, -outer_y, outer_y, L.DIVIDER_TOP_Z, L.DECK_BOTTOM_Z)
           .cut(box(-L.INNER_X, L.INNER_X, -L.INNER_Y, L.INNER_Y,
                    L.DIVIDER_TOP_Z - 1, L.DECK_BOTTOM_Z + 1)))
    divider = plate.union(rim).union(upper_walls_solid()).union(upper_fins_solid())
    top = L.DECK_BOTTOM_Z
    divider = divider.cut(holes(top, DIVIDER_SCREWS, CLEARANCE_DIAMETER, top - L.DIVIDER_BOTTOM_Z))
    divider = divider.cut(holes(top, DIVIDER_SCREWS, HEAD_COUNTERBORE[0], HEAD_COUNTERBORE[1]))
    divider = divider.cut(holes(top, DECK_SCREWS, PILOT_DIAMETER, 8.0))
    return finish("divider", divider)


def countersinks(points, z_top):
    cutter = None
    depth = (COUNTERSINK_DIAMETER - CLEARANCE_DIAMETER) / 2
    for x, y in points:
        cone = cq.Solid.makeCone(CLEARANCE_DIAMETER / 2, COUNTERSINK_DIAMETER / 2, depth,
                                 cq.Vector(x, y, z_top - depth))
        shaft = (cq.Workplane("XY", origin=(x, y, z_top - L.DECK_THICKNESS - 0.01))
                 .circle(CLEARANCE_DIAMETER / 2).extrude(L.DECK_THICKNESS + 0.02))
        piece = shaft.union(cq.Workplane().add(cone))
        cutter = piece if cutter is None else cutter.union(piece)
    return cutter


def deck_pegs():
    points = list(HOOD_PEGS) + [L.PLATTER_CENTER, TONEARM_PIVOT]
    pegs = None
    for x, y in points:
        peg = (cq.Workplane("XY", origin=(x, y, L.DECK_TOP_Z))
               .circle(PEG_DIAMETER / 2).extrude(PEG_HEIGHT))
        pegs = peg if pegs is None else pegs.union(peg)
    return pegs


def slot_cutter(z0, z1):
    return box(L.PHONE_X - L.THROAT_WIDTH / 2, L.PHONE_X + L.THROAT_WIDTH / 2,
               L.APEX_Y, L.UPPER_START_Y, z0, z1)


def make_deck():
    outer_x, outer_y = L.OUTER_WIDTH / 2, L.OUTER_DEPTH / 2
    deck = box(-outer_x, outer_x, -outer_y, outer_y, L.DECK_BOTTOM_Z, L.DECK_TOP_Z)
    deck = deck.cut(slot_cutter(L.DECK_BOTTOM_Z - 1, L.DECK_TOP_Z + 1))
    deck = deck.cut(countersinks(DECK_SCREWS, L.DECK_TOP_Z))
    deck = deck.union(deck_pegs())
    return finish("deck", deck)


def ceiling_height(y):
    return (y - L.APEX_Y) * math.tan(math.radians(L.WEDGE_ANGLE))


def make_hood():
    hood = box(L.HOOD_X0, L.HOOD_X1, L.HOOD_Y0, L.HOOD_Y1, L.DECK_TOP_Z, L.HOOD_TOP_Z)
    rear = L.HOOD_Y1 + 1.0
    chamber = yz_prism([(L.APEX_Y, L.PHONE_REST_Z), (rear, L.PHONE_REST_Z),
                        (rear, L.PHONE_REST_Z + ceiling_height(rear))],
                       L.PHONE_X - L.THROAT_WIDTH / 2, L.PHONE_X + L.THROAT_WIDTH / 2)
    hood = hood.cut(chamber).cut(slot_cutter(L.DECK_TOP_Z - 1, L.PHONE_REST_Z))
    hood = hood.cut(holes(L.DECK_TOP_Z + PEG_HOLE_DEPTH, HOOD_PEGS, PEG_HOLE_DIAMETER,
                          PEG_HOLE_DEPTH))
    hood = hood.faces(">Z").edges().fillet(3.0)
    return finish("hood", hood)


def make_platter():
    cx, cy = L.PLATTER_CENTER
    z0, z1 = L.DECK_TOP_Z, L.DECK_TOP_Z + L.PLATTER_THICKNESS
    platter = (cq.Workplane("XY", origin=(cx, cy, z0))
               .circle(L.PLATTER_DIAMETER / 2).extrude(L.PLATTER_THICKNESS)
               .faces(">Z").edges().fillet(1.0))
    for radius in PLATTER_GROOVES:
        ring = (cq.Workplane("XY", origin=(cx, cy, z1 - GROOVE_DEPTH))
                .circle(radius + GROOVE_WIDTH / 2).circle(radius - GROOVE_WIDTH / 2)
                .extrude(GROOVE_DEPTH + 0.01))
        platter = platter.cut(ring)
    platter = platter.cut(holes(z0 + PEG_HOLE_DEPTH, [L.PLATTER_CENTER], PEG_HOLE_DIAMETER,
                                PEG_HOLE_DEPTH))
    return finish("platter", platter)


def tonearm_direction():
    dx = TONEARM_TIP[0] - TONEARM_PIVOT[0]
    dy = TONEARM_TIP[1] - TONEARM_PIVOT[1]
    length = math.hypot(dx, dy)
    return dx / length, dy / length, length, math.degrees(math.atan2(dy, dx))


def make_tonearm_base():
    x, y = TONEARM_PIVOT
    z0 = L.DECK_TOP_Z
    top = z0 + TONEARM_BASE_HEIGHT
    base = (cq.Workplane("XY", origin=(x, y, z0))
            .circle(TONEARM_BASE_DIAMETER / 2).extrude(TONEARM_BASE_HEIGHT))
    base = base.faces(">Z").edges().fillet(2.0)
    _, _, _, angle = tonearm_direction()
    socket = (cq.Workplane("XY", origin=(x, y, top - TENON[2]))
              .rect(TENON[1] + TENON_CLEARANCE, TENON[0] + TENON_CLEARANCE)
              .extrude(TENON[2] + 1.0)
              .rotate((x, y, 0), (x, y, 1), angle))
    base = base.cut(socket)
    base = base.cut(holes(z0 + PEG_HOLE_DEPTH, [TONEARM_PIVOT], PEG_HOLE_DIAMETER,
                          PEG_HOLE_DEPTH))
    return finish("tonearm_base", base)


def tonearm_profile():
    """Arm outline in (u, z): u along the arm from the pivot, z from the base top."""
    _, _, length, _ = tonearm_direction()
    half = TENON[1] / 2
    return [(-half, -TENON[2]), (half, -TENON[2]), (half, 4.0),
            (length - 20.0, 4.0), (length - 20.0, -6.0), (length, -6.0),
            (length, 9.0), (half, 9.0), (-6.0, 12.0),
            (-24.0, 12.0), (-24.0, 1.0), (-half, 1.0)]


def make_tonearm_arm():
    """Arm in its assembled place; the tenon stands in the socket of the base."""
    dx, dy, _, angle = tonearm_direction()
    top = L.DECK_TOP_Z + TONEARM_BASE_HEIGHT
    arm = (cq.Workplane("XZ", origin=(0, ARM_THICKNESS / 2, 0)).polyline(tonearm_profile())
           .close().extrude(ARM_THICKNESS))
    arm = arm.rotate((0, 0, 0), (0, 0, 1), angle).translate(
        (TONEARM_PIVOT[0], TONEARM_PIVOT[1], top))
    return finish("tonearm_arm", arm)


def arm_print_pose(arm):
    """Arm laid on its side for printing: the flat face on the bed."""
    _, _, _, angle = tonearm_direction()
    top = L.DECK_TOP_Z + TONEARM_BASE_HEIGHT
    flat = (arm.translate((-TONEARM_PIVOT[0], -TONEARM_PIVOT[1], -top))
            .rotate((0, 0, 0), (0, 0, 1), -angle)
            .rotate((0, 0, 0), (1, 0, 0), -90.0))
    box_ = flat.BoundingBox()
    return flat.translate((-box_.center.x, -box_.center.y, -box_.zmin))


def finish(name, workplane):
    shape = workplane.val() if isinstance(workplane, cq.Workplane) else workplane
    shape = shape.clean()
    if not shape.isValid() or len(shape.Solids()) != 1:
        raise ValueError(f"{name} is not a valid single solid")
    return shape


# Checks -------------------------------------------------------------------------

def overhang_area(shape, limit_deg=OVERHANG_LIMIT, tolerance=0.1):
    """Area (mm^2) of faces facing down steeper than limit_deg from vertical, off the bed."""
    vertices, triangles = shape.tessellate(tolerance, 0.2)
    zmin = shape.BoundingBox().zmin
    threshold = -math.cos(math.radians(limit_deg)) - 1e-3
    total = 0.0
    for a, b, c in triangles:
        p, q, s = vertices[a], vertices[b], vertices[c]
        normal = (q - p).cross(s - p)
        area = normal.Length / 2
        if area < 1e-9:
            continue
        if normal.z / normal.Length < threshold and min(p.z, q.z, s.z) > zmin + 0.2:
            total += area
    return total


def slab(y, z0, z1, thickness):
    return box(-L.INNER_X, L.INNER_X, y - thickness / 2, y + thickness / 2, z0, z1).val()


def measured_areas(base, divider):
    """Open cross-section of the horn on planes y = const, from the solids."""
    thickness = 0.2
    rows = []
    for y in (L.UPPER_START_Y + 5.0, -40.0, 0.0, 40.0, 80.0, L.DIVIDER_REAR_Y - 3.0):
        s = float(L.upper_s(y))
        left, right = L.upper_walls(s)
        air = slab(y, L.DIVIDER_TOP_Z, L.DECK_BOTTOM_Z, thickness).cut(divider)
        volume = sum(solid.Volume() for solid in air.Solids()
                     if left - 0.5 <= solid.Center().x <= right + 0.5)
        rows.append(("upper", y, s, volume / thickness))
    for y in (L.DIVIDER_REAR_Y - 3.0, 60.0, 0.0, -60.0, -L.INNER_Y + 3.0):
        s = float(L.lower_s(y))
        air = slab(y, 0.0, L.DIVIDER_BOTTOM_Z, thickness).cut(base)
        rows.append(("lower", y, s, air.Volume() / thickness))
    result = []
    for layer, y, s, measured in rows:
        design = float(L.area(s))
        error = measured / design - 1
        if abs(error) > AREA_TOLERANCE:
            raise ValueError(f"{layer} area at y={y:.1f}: {measured:.0f} mm^2 "
                             f"against {design:.0f} mm^2")
        result.append({"layer": layer, "y": round(y, 1), "s": round(s, 1),
                       "design_mm2": round(design, 1), "measured_mm2": round(measured, 1),
                       "error_percent": round(100 * error, 2)})
    return result


def check_layout():
    if L.THROAT_DEPTH > L.PHONE_MIN_THICKNESS / math.tan(math.radians(L.WEDGE_ANGLE)) + 1e-9:
        raise ValueError("The thinnest phone would cover part of the slot")
    if L.THROAT_WIDTH < L.PHONE_MAX_WIDTH + 2.0:
        raise ValueError("The chamber is narrower than the widest phone")
    rest = L.HOOD_Y1 - L.phone_edge_y(L.PHONE_MAX_THICKNESS)
    if rest < 5.0:
        raise ValueError("The thickest phone rests less than 5 mm on the hood floor")
    if ceiling_height(L.HOOD_Y1) < L.PHONE_MAX_THICKNESS + 5.0:
        raise ValueError("The chamber opening is too low for the thickest phone")
    for s in samples(L.UPPER_LENGTH):
        left, right = L.upper_walls(s)
        if left < -L.INNER_X - 1e-6 or right > L.INNER_X + 1e-6:
            raise ValueError(f"Upper channel leaves the plinth at s={s:.1f}")
    for value, name in ((L.CHANNEL_WALL, "channel wall"), (L.DIVIDER_THICKNESS, "divider"),
                        (L.FIN_THICKNESS, "fin"), (L.GRILLE_BAR, "grille bar"),
                        (L.HOOD_WALL, "hood wall"), (L.FLOOR_MIN, "floor")):
        if value < MIN_WALL:
            raise ValueError(f"{name} is thinner than {MIN_WALL} mm")
    floor_rear = float(L.floor_z(L.DIVIDER_REAR_Y))
    if floor_rear < L.FLOOR_MIN:
        raise ValueError("The floor at the rear is below the minimum")
    # Screws: thread length in the part below the joint.
    divider_thread = DIVIDER_SCREW_LENGTH - (L.DECK_BOTTOM_Z - HEAD_COUNTERBORE[1]
                                             - L.DIVIDER_BOTTOM_Z)
    deck_thread = DECK_SCREW_LENGTH - L.DECK_THICKNESS
    if divider_thread < 6.0 or divider_thread > 12.0 or deck_thread < 5.0 or deck_thread > 8.0:
        raise ValueError("Screw lengths do not fit the pilot holes")
    return {"divider_screw_thread_mm": round(divider_thread, 1),
            "deck_screw_thread_mm": round(deck_thread, 1)}


def front_chamber():
    """Volume of the wedge chamber in front of the phone edge, and its HF limit."""
    rows = []
    rho_c_ratio = L.SPEED_OF_SOUND * 1000.0  # mm/s
    for thickness in (L.PHONE_MIN_THICKNESS, L.PHONE_MAX_THICKNESS):
        reach = L.phone_edge_y(thickness) - L.APEX_Y
        volume = 0.5 * reach * ceiling_height(L.APEX_Y + reach) * L.THROAT_WIDTH
        limit = rho_c_ratio * L.THROAT_AREA / (2 * math.pi * volume)
        rows.append({"phone_thickness_mm": thickness, "volume_cm3": round(volume / 1000, 2),
                     "high_frequency_limit_hz": round(limit, 0)})
        if limit < 4000.0:
            raise ValueError("The wedge chamber limits the response below 4 kHz")
    return rows


PHONES = ((L.PHONE_MAX_WIDTH, L.PHONE_MAX_LENGTH, L.PHONE_MAX_THICKNESS),
          (L.PHONE_MAX_WIDTH, L.PHONE_MAX_LENGTH, L.PHONE_MIN_THICKNESS),
          (70.0, 146.0, L.PHONE_MIN_THICKNESS),
          (70.0, 146.0, L.PHONE_MAX_THICKNESS))


def phone_box(width, length, thickness, shift=0.0):
    edge = L.phone_edge_y(thickness) - shift
    return box(L.PHONE_X - width / 2, L.PHONE_X + width / 2, edge, edge + length,
               L.PHONE_REST_Z, L.PHONE_REST_Z + thickness).val()


def check_phones(parts):
    """Each phone box rests at its contact position without entering any part,
    and touches the hood ceiling (moving it 0.3 mm further in hits the hood)."""
    rows = []
    for width, length, thickness in PHONES:
        phone = phone_box(width, length, thickness)
        for name, part in parts.items():
            overlap = phone.intersect(part).Volume()
            if overlap > 0.01:
                raise ValueError(f"Phone {width}x{length}x{thickness} enters {name}")
        pushed = phone_box(width, length, thickness, shift=0.3).intersect(parts["hood"]).Volume()
        if pushed < 0.01:
            raise ValueError(f"Phone {width}x{length}x{thickness} does not reach the ceiling")
        edge = L.phone_edge_y(thickness)
        rows.append({"phone_mm": [width, length, thickness],
                     "edge_y": round(edge, 1),
                     "rests_on_hood_floor_mm": round(L.HOOD_Y1 - edge, 1),
                     "overhang_behind_platter_mm":
                         round(edge + length - (L.PLATTER_CENTER[1] + L.PLATTER_DIAMETER / 2), 1)})
    return rows


def check_interference(parts):
    names = list(parts)
    worst = 0.0
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            overlap = parts[a].intersect(parts[b]).Volume()
            worst = max(worst, overlap)
            if overlap > 0.01:
                raise ValueError(f"{a} and {b} overlap by {overlap:.2f} mm^3")
    return round(worst, 4)


def check_print(name, shape):
    box_ = shape.BoundingBox()
    size = sorted((box_.xlen, box_.ylen))
    bed = sorted(BUILD_VOLUME[:2])
    if size[0] > bed[0] or size[1] > bed[1] or box_.zlen > BUILD_VOLUME[2]:
        raise ValueError(f"{name} does not fit the build volume")
    overhang = overhang_area(shape)
    if overhang > MAX_BRIDGE_AREA:
        raise ValueError(f"{name}: {overhang:.1f} mm^2 would need support")
    return {"part": name, "size_mm": [round(box_.xlen, 1), round(box_.ylen, 1),
                                      round(box_.zlen, 1)],
            "volume_cm3": round(shape.Volume() / 1000, 1),
            "downward_faces_mm2": round(overhang, 1)}


def main():
    layout_checks = check_layout()
    chamber = front_chamber()
    base, divider, deck = make_base(), make_divider(), make_deck()
    hood, platter = make_hood(), make_platter()
    tonearm_base, tonearm_arm = make_tonearm_base(), make_tonearm_arm()
    assembled = {"base": base, "divider": divider, "deck": deck, "hood": hood,
                 "platter": platter, "tonearm_base": tonearm_base, "tonearm_arm": tonearm_arm}
    areas = measured_areas(base, divider)
    interference = check_interference(assembled)
    phones = check_phones(assembled)
    exports = dict(assembled)
    exports["tonearm_arm"] = arm_print_pose(tonearm_arm)
    printing = [check_print(name, shape) for name, shape in exports.items()]
    acoustic = acoustics.summary()
    report = {
        "horn": {
            "throat_mm": [L.THROAT_WIDTH, L.THROAT_DEPTH],
            "throat_area_mm2": round(L.THROAT_AREA, 1),
            "flare_per_m": round(L.FLARE * 1000, 3),
            "upper_length_mm": round(L.UPPER_LENGTH, 1),
            "bend_length_mm": round(L.BEND_LENGTH, 1),
            "rear_gap_mm": round(L.REAR_GAP, 2),
            "lower_length_mm": round(L.LOWER_LENGTH, 1),
            "path_length_mm": round(L.HORN_LENGTH, 1),
            "mouth_mm": [round(L.OPEN_WIDTH, 1), round(L.MOUTH_HEIGHT, 1)],
            "mouth_area_mm2": round(L.MOUTH_AREA, 1),
        },
        "acoustics": acoustic,
        "measured_areas": areas,
        "front_chamber": chamber,
        "phones": phones,
        "max_part_overlap_mm3": interference,
        "printing": printing,
        "fasteners": {"divider": f"{len(DIVIDER_SCREWS)} x M3x{DIVIDER_SCREW_LENGTH:.0f} socket head",
                      "deck": f"{len(DECK_SCREWS)} x M3x{DECK_SCREW_LENGTH:.0f} flat head",
                      **layout_checks},
        "outer_size_mm": [L.OUTER_WIDTH, L.OUTER_DEPTH, round(L.DECK_TOP_Z, 1)],
    }
    for name, shape in exports.items():
        cq.exporters.export(shape, str(DIRECTORY / f"{name.replace('_', '-')}.stl"),
                            tolerance=0.05, angularTolerance=0.2)
    (DIRECTORY / "verification.json").write_text(json.dumps(report, indent=2) + "\n")
    for row in printing:
        print(f"{row['part']}: {row['size_mm']} mm, {row['volume_cm3']} cm^3")


if __name__ == "__main__":
    main()
