"""Routes of the cables between their plugs and ties.

Both ends of a cable are held in position and direction. A route is a smooth curve;
the search looks for one with the length of the supplied cable, or a short one where
the wires are cut to length, that nowhere bends tighter than BEND and stays GAP away
from every part. If there is none, the check fails.
"""

from functools import cache

import numpy as np

import check
import generate as g


BEND = 12.0                    # smallest radius of the bundle of four silicone wires and of the XT30 cable
GAP = 1.0                      # free distance to parts
XT30_RADIUS = 3.5              # four wires in their tape, datasheet photo


class Around:
    """Nearest surface point for every cell of a grid around one cable, by jump flooding."""

    def __init__(self, cloud, ends, margin=60.0, cell=2.5):
        ends = np.asarray(ends, float)
        self.low, self.cell = ends.min(axis=0) - margin, cell
        shape = tuple(np.ceil((ends.max(axis=0) + margin - self.low) / cell).astype(int))
        index = np.floor((cloud - self.low) / cell).astype(int)
        inside = ((index >= 0) & (index < shape)).all(axis=1)
        self.cloud, index = cloud[inside], index[inside]
        self.shape = np.array(shape)
        if not len(self.cloud):          # nothing near: one point far away
            self.cloud, index = self.low[None] - 1e3, np.zeros((1, 3), dtype=int)
        grid = np.full(shape, -1, dtype=np.int32)
        grid[tuple(index.T)] = np.arange(len(index))
        centres = np.stack(np.meshgrid(*(np.arange(n) for n in shape), indexing="ij"), axis=-1) * cell + self.low + cell / 2
        best = np.where(grid >= 0, ((self.cloud[grid] - centres) ** 2).sum(axis=-1), np.inf)
        for step in (8, 4, 2, 1, 1):
            for axis in range(3):
                for sign in (-1, 1):
                    other = np.roll(grid, sign * step, axis=axis)
                    edge = [slice(None)] * 3
                    edge[axis] = slice(0, step) if sign > 0 else slice(-step, None)
                    other[tuple(edge)] = -1
                    distance = np.where(other >= 0, ((self.cloud[other] - centres) ** 2).sum(axis=-1), np.inf)
                    closer = distance < best
                    grid[closer], best[closer] = other[closer], distance[closer]
        self.grid = grid

    def nearest(self, points):
        """Nearest surface points; far away where the grid ends or is empty."""
        index = np.floor((points - self.low) / self.cell).astype(int)
        inside = ((index >= 0) & (index < self.shape)).all(axis=1)
        found = np.full(len(points), -1)
        found[inside] = self.grid[tuple(index[inside].T)]
        return np.where((found >= 0)[:, None], self.cloud[found], points + 1e3)


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def curves(points, count=90):
    """Many quintic curves at once: positions and radii of curvature. points: (n, 6, 3)."""
    t = np.linspace(0, 1, count)
    binomial = (1, 5, 10, 10, 5, 1)
    basis = np.stack([b * t ** k * (1 - t) ** (5 - k) for k, b in enumerate(binomial)])
    first = np.stack([b * t ** k * (1 - t) ** (4 - k) for k, b in enumerate((1, 4, 6, 4, 1))])
    second = np.stack([b * t ** k * (1 - t) ** (3 - k) for k, b in enumerate((1, 3, 3, 1))])
    where = np.einsum("nkd,kt->ntd", points, basis)
    speed = 5 * np.einsum("nkd,kt->ntd", np.diff(points, axis=1), first)
    turn = 20 * np.einsum("nkd,kt->ntd", np.diff(points, n=2, axis=1), second)
    size = np.linalg.norm(speed, axis=2)
    bend = np.linalg.norm(np.cross(speed, turn), axis=2)
    return where, size ** 3 / np.maximum(bend, 1e-9), size.mean(axis=1)


def measure(points, around, radius):
    where, radii, length = curves(points)
    inner = where[:, 4:-4]
    gap = np.linalg.norm(inner - around.nearest(inner.reshape(-1, 3)).reshape(inner.shape), axis=2).min(axis=1) - radius
    return where, radii.min(axis=1), gap, length


def good(result):
    return result["min_bend_radius_mm"] >= BEND and result["min_gap_mm"] >= GAP and abs(result["length_error_mm"]) <= 1.0


def route(start, start_way, end, end_way, cloud, radius, length=None, seed=1):
    """Smooth cable from start (leaving along start_way) to end (arriving along end_way).

    With a given length the cable must have it; otherwise a short one is looked for.
    Cross-entropy search over the control points of a quintic curve, repeatable by its seed.
    """
    start, end, start_way, end_way = np.asarray(start, float), np.asarray(end, float), unit(start_way), unit(end_way)
    around, direct = Around(cloud, (start, end)), float(np.linalg.norm(end - start))
    random, best = np.random.default_rng(seed), None

    def build(x):
        points = np.empty((len(x), 6, 3))
        points[:, 0], points[:, 5] = start, end
        points[:, 1] = start + start_way * np.abs(x[:, :1])
        points[:, 4] = end - end_way * np.abs(x[:, 1:2])
        points[:, 2], points[:, 3] = x[:, 2:5], x[:, 5:8]
        return points

    for _ in range(6):
        reach = max(direct, 40.0) / 3
        middle = np.concatenate([[reach / 2, reach / 2], start + start_way * reach, end - end_way * reach])
        spread = np.concatenate([[reach / 2] * 2, [0.6 * max(direct, 50.0)] * 6])
        for _ in range(45):
            x = middle + spread * random.standard_normal((220, 8))
            where, bend, gap, long = measure(build(x), around, radius)
            cost = 10 * np.clip(1.15 * BEND / bend - 1, 0, 3) + 3 * np.clip(GAP + 0.5 - gap, 0, 5)
            cost += np.abs(long - length) if length else long / 400
            order = np.argsort(cost)
            elite = x[order[:22]]
            middle, spread = elite.mean(axis=0), elite.std(axis=0) + 0.02
            if best is None or cost[order[0]] < best[0]:
                k = order[0]
                best = (cost[k], where[k], {"length_mm": round(float(long[k]), 1), "length_error_mm": round(float(long[k] - (length or long[k])), 1),
                                           "min_bend_radius_mm": round(float(bend[k]), 1), "min_gap_mm": round(float(gap[k]), 1)})
        if good(best[2]):
            break
    return best[1], best[2]


def spot(shape):
    return np.array(g.shape_of(shape).Center().toTuple())


def dot(x, y, z):
    return g.box((x - 0.1, x + 0.1), (y - 0.1, y + 0.1), (z - 0.1, z + 0.1))


def placed(position, way, place):
    """A point and a direction given in a frame, both in the world of that frame's placement."""
    a, b = spot(place(dot(*position))), spot(place(dot(*(np.asarray(position, float) + np.asarray(way, float)))))
    return a, b - a


def port(name, y=0.0, z=0.0):
    """End of the plug in one port of the stack, and the direction in which its cable leaves."""
    p = next(p for p in g.ports.PORTS if p.name == name)
    way = {"left": (-1, 0, 0), "right": (1, 0, 0), "bottom": (0, 0, -1), "top": (0, 0, 1)}[p.side]
    at = {"left": (-27 - p.straight, p.depth, p.along), "bottom": (p.along - 27, p.depth, -p.straight),
          "top": (p.along - 27, p.depth, 54 + p.straight)}[p.side]
    return placed(at, way, lambda s: g.stack_frame(s, y, z))


def motor_plug(name, place):
    height, (_, _, out) = g.ports.MOTOR_SOCKET[name]
    bottom = g.corner_plane(name) - g.MOTOR_CORNER
    return placed((bottom + height, -g.CENTRE, g.DRIVES[name].WHEEL_Z - g.MOTOR_BODY / 2 - out), (0, 0, -1), place)


@cache
def clouds():
    parts = check.scene()
    return {name: check.points(part, 1.5) for group in parts.values() for name, part in group.items()}


def tower_eye():
    """Middle of the eye on the west tower; the wires pass it upward."""
    y, low = g.TOWER_EYE
    return np.array([-g.TOWER[0] + (g.EYE[0] - 2) / 2, y, low + g.EYE[0] + g.EYE[3] / 2])


def polar_cloud(latitude, names):
    import math
    tilt = math.radians(latitude - 90)
    cloud = np.concatenate([clouds()[n] for n in names])
    y, z = cloud[:, 1] - g.HINGE[0], cloud[:, 2] - g.HINGE[1]
    return np.stack([cloud[:, 0], y * math.cos(tilt) - z * math.sin(tilt), y * math.sin(tilt) + z * math.cos(tilt) + g.HINGE_Z], axis=1)


FIXED = ("polar-head", "polar carrier", "polar cap", "polar bolts", "polar motor", "polar clamp", "polar bushing", "polar worm",
         "polar coupler", "polar spindle")


def ground_cloud(y=0.0, z=0.0, spaces=()):
    parts = [g.base(), *check.control(y, z).values()]
    parts += [check.port_space(p, y, z) for p in g.ports.PORTS if p.name in spaces]
    return np.concatenate([check.points(p, 1.5) for p in parts])


def xt30(latitude, y=0.0, z=0.0, plugs_included=True):
    """Supplied 10 cm cable between PwrCAN and RollerCAN Lite, with the charging plugs in place."""
    around = np.concatenate([ground_cloud(y, z, ("USB-C", "power button")), polar_cloud(latitude, FIXED)])
    end, way = motor_plug("rollercan-lite", lambda s: g.world(s, latitude))
    length = g.ports.XT30_CABLE - (28.0 if plugs_included else 0.0)
    best = None
    for name in ("XT30 upper", "XT30 lower"):
        start, leave = port(name, y, z)
        chain, result = route(start, leave, end, -way, around, XT30_RADIUS, length)
        result["socket"] = name
        if best is None or result["min_bend_radius_mm"] > best[1]["min_bend_radius_mm"]:
            best = (chain, result)
        if good(result):
            return chain, result
    return best


def shaft_side(latitude):
    """Roller485 wires from the lower end of the polar shaft to the eye on the tower: this part twists."""
    around = np.concatenate([ground_cloud(), polar_cloud(latitude, [n for n in FIXED if n != "polar spindle"]),
                                    polar_cloud(latitude, ("polar spindle",))])
    start, way = placed((0, 0, g.WHEEL_Z - 7), (0, 0, -1), lambda s: g.world(s, latitude))
    return route(start, way, tower_eye(), (0, 0, -1), around, g.WIRES / 2)


def terminal_side(y=0.0, z=0.0):
    """Roller485 wires from PwrCAN to the eye on the tower, clear of every plug below the stack."""
    around = ground_cloud(y, z, ("PwrCAN DC", "Base DIN DC", "reset button", "microSD"))
    start, way = port("PWR485", y, z)
    return route(start, way, tower_eye() - np.array([0, 0, 4.0]), (0, 0, 1), around, g.WIRES / 2)


TURNING = ("arm", "dec-head", "dec carrier", "dec bolts", "dec bushing", "dec motor", "dec clamp", "dec worm", "dec coupler", "dec cap")


def arm_side():
    """Three pieces that turn with the arm: shaft to the tie on the arm, on to the ties of the carrier, to the plug."""
    # The cradle with the largest phone at any declination counts as an obstacle too.
    around = np.concatenate([*(clouds()[n] for n in TURNING), check.dec_envelope(np.concatenate(
        [clouds()[n] for n in ("cradle", "phone", "jaw-left", "jaw-right", "ledges", "ledge bolts")]))])
    w, back = g.DECLINATION, g.CARRIER_Y - g.WIRES / 2 - 0.8
    top = g.AXIAL_PLAY + g.ARM_THICKNESS
    tie = np.array([g.ARM_TIE[0], g.ARM_TIE[1], top + g.WIRES / 2 + 0.8])
    first, way = placed((g.TIE_X[1], back, w.TIE_Z), (-1, 0, 0), g.dec_place)
    second, _ = placed((g.TIE_X[0], back, w.TIE_Z), (-1, 0, 0), g.dec_place)
    plug, out = motor_plug("roller485", g.dec_place)
    return {"shaft to arm": route((0, 0, top), (0, 0, 1), tie, (0, 1, 0), around, g.WIRES / 2),
            "arm to carrier": route(tie, (0, 1, 0), first, way, around, g.WIRES / 2),
            "carrier to plug": route(second, way, plug, -out, around, g.WIRES / 2)}
