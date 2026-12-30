"""Mass, tipping and backrest strength of the assembled speaker with a phone in the cradle.

Called by build.py with the typedsolid shapes. Mass: walls of params.PRINT_WALL over the whole surface of
each part plus params.PRINT_INFILL of the rest. Tipping: params.DESIGN_PUSH at the top edge of the phone into
the screen, down the screen and across it, against the weight about the edges of the footprint. Backrest: the
push and the phone's weight lean the phone on the top edge of the backrest; the bending stress in the printed
walls of each section across the backrest against the strength across the layers.
"""
import math

import cadquery as cq
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt

import params as P

SECTION_STEP = 1.0          # mm between the backrest sections, from SECTION_STEP / 2
SECTION_DEPTH = 40.0        # behind the backrest plane, enough to take the whole backrest
SLICE = 0.05                # thickness of the slab that cuts a section
MARGIN = 1.0                # the slab is widened by this to tell its own cut edges from the part's surface
# Perimeters are laid flat: across the 65 degree faces of the backrest they are this thick.
WALL = P.PRINT_WALL * math.sin(math.radians(P.PHONE_ANGLE))


def _props(shape, surface):
    props = GProp_GProps()
    if surface:
        BRepGProp.SurfaceProperties_s(shape.wrapped, props)
    else:
        BRepGProp.VolumeProperties_s(shape.wrapped, props)
    return props


def part_mass(shape):
    """Mass (kg) and centre of mass of a printed part: walls over the surface, sparse infill inside."""
    surface, solid = _props(shape, True), _props(shape, False)
    wall = min(surface.Mass() * P.PRINT_WALL, solid.Mass())
    infill = (solid.Mass() - wall) * P.PRINT_INFILL
    cs, cv = surface.CentreOfMass(), solid.CentreOfMass()
    # The infill and the walls taken at the centroids of the volume and of the surface.
    total = wall + infill
    centre = [(wall * a + infill * b) / total for a, b in ((cs.X(), cv.X()), (cs.Y(), cv.Y()), (cs.Z(), cv.Z()))]
    return total * P.DENSITY / 1000, centre


def footprint(tub):
    """x and y extent of the footprint (the tub on the desk)."""
    foot = tub.intersect(cq.Solid.makeBox(400, 400, 0.5, pnt=cq.Vector(-200, -200, 0))).BoundingBox()
    return (foot.xmin, foot.xmax), (foot.ymin, foot.ymax)


def tipping(parts, phone_mass, phone_centre, push_point, feet):
    """Least push (N) at push_point that tips the speaker, for a push into the screen (over the rear edge),
    down the screen (over the front edge) and across it (over a side edge). No friction limits the push."""
    masses = [part_mass(s) for s in parts] + [(phone_mass, phone_centre)]
    total = sum(m for m, _ in masses)
    weight = total * P.GRAVITY
    xc, yc = (sum(m * c[k] for m, c in masses) / total for k in (0, 1))
    (x0, x1), (front, rear) = feet
    c, s = P.ALONG
    yp, zp = push_point
    into = weight * (rear - yc) / (zp * s - (rear - yp) * c)        # direction (+s, -c) in (y, z)
    down = weight * (yc - front) / (zp * c - (yp - front) * s)      # direction (-c, -s)
    across = weight * min(x1 - xc, xc - x0) / zp
    return {"mass_kg": round(total, 3), "centre_mm": [round(xc, 1), round(yc, 1)],
            "into_screen_n": round(into, 1), "down_screen_n": round(down, 1), "across_n": round(across, 1)}


def _local(shape, s):
    """Shape in the backrest frame of section s: x, y along the backrest from s, z out of the screen."""
    return shape.translate(cq.Vector(0, -P.APEX_Y, -P.APEX_Z)).rotate(cq.Vector(), cq.Vector(1, 0, 0),
                                                                     -P.PHONE_ANGLE).translate(cq.Vector(0, -s, 0))


def _world_slab(s, depth, grow=0.0):
    half = P.HOOD_HALF + 2 + grow
    box = cq.Solid.makeBox(2 * half, depth, SECTION_DEPTH + grow, pnt=cq.Vector(-half, s, -SECTION_DEPTH - grow))
    return box.rotate(cq.Vector(), cq.Vector(1, 0, 0), P.PHONE_ANGLE).translate(cq.Vector(0, P.APEX_Y, P.APEX_Z))


def _plane_faces(lid, s, grow):
    piece = _local(lid.intersect(_world_slab(s, SLICE, grow)), s)
    return [f for f in piece.Faces() if abs(f.Center().y) < 1e-6 and abs(abs(f.normalAt().y) - 1) < 1e-6]


def _core(face):
    """The part of a section face farther than WALL from its edges: infill, not walls."""
    outer = [cq.Face.makeFromWires(w) for w in face.outerWire().offset2D(-WALL, "intersection")]
    if not outer:
        return None
    core = cq.Compound.makeCompound(outer)
    for hole in face.innerWires():
        for w in hole.offset2D(WALL, "intersection"):
            core = core.cut(cq.Face.makeFromWires(w))
    return core


def _moments(face):
    """Area, first and second moments in the out-of-screen coordinate of a face in a section plane (local)."""
    props = _props(face, True)
    area = props.Mass()
    zc = props.CentreOfMass().Z()
    second = props.MomentOfInertia(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)))
    return area, area * zc, second


def section(lid, s):
    """Printed walls of the lid across the plane s mm up the backrest from the apex, behind the backrest plane
    and within the hood's width: area, neutral axis, second moment (mm^4) and the farthest fibre (mm), in the
    frame of _local. Walls are taken along the part's own surface only: the edges where the slab cuts the
    part are not surface, so the infill reaches them."""
    faces = _plane_faces(lid, s, 0.0)
    if not faces:
        return None
    big = [_core(f) for f in _plane_faces(lid, s, MARGIN)]
    cores = [c for c in big if c is not None]
    area = first = second = 0.0
    low, high = math.inf, -math.inf
    for face in faces:
        a, q, i = _moments(face)
        area, first, second = area + a, first + q, second + i
        box = face.BoundingBox()
        low, high = min(low, box.zmin), max(high, box.zmax)
        for core in cores:
            inside = face.intersect(core)
            if _props(inside, True).Mass() > 0:
                a, q, i = _moments(inside)
                area, first, second = area - a, first - q, second - i
    zc = first / area
    return {"area": area, "neutral": zc, "second": second - area * zc ** 2,
            "fibre": max(high - zc, zc - low)}


def backrest(lid, phone_mass, along, length, push=1.0):
    """Bending stress at each section of the backrest: from the phone's weight, and per newton of push into
    the screen at the phone's top edge. A phone longer than the backrest pivots on its bottom edge in the V
    and leans on the top edge of the backrest; a shorter one lies on the backrest, its weight at its middle
    and the push at its top."""
    reach = P.BACKREST_REACH - along                  # bottom edge of the phone to the top of the backrest
    weight = phone_mass * P.GRAVITY * P.ALONG[0]       # across the backrest plane
    if length >= reach:
        weight_loads = [(weight * (length / 2) / reach, P.BACKREST_REACH)]
        push_loads = [(push * length / reach, P.BACKREST_REACH)]
    else:
        weight_loads = [(weight, along + length / 2)]
        push_loads = [(push, along + length)]
    allowed = P.TENSILE_Z / P.STRENGTH_FACTOR
    rows, worst = [], None
    s = SECTION_STEP / 2
    while s < P.BACKREST_REACH:
        sec = section(lid, s)
        if sec is not None:
            per = sec["fibre"] / sec["second"]
            w = sum(f * max(0.0, at - s) for f, at in weight_loads) * per
            n = sum(f * max(0.0, at - s) for f, at in push_loads) * per
            row = {"s_mm": round(s, 1), "walls_area_mm2": round(sec["area"], 1),
                   "weight_mpa": round(w, 3), "per_newton_mpa": round(n, 3),
                   "allowed_push_n": round((allowed - w) / n, 1) if n > 0 else None}
            rows.append(row)
            if n > 0 and (worst is None or row["allowed_push_n"] < worst["allowed_push_n"]):
                worst = row
        s += SECTION_STEP
    return {"allowed_mpa": allowed, "worst_section": worst, "allowed_push_n": worst["allowed_push_n"],
            "sections": rows}


def lift_out(phone_mass):
    """Push up the screen that lifts the phone out of the V, with no friction on the backrest."""
    return round(phone_mass * P.GRAVITY * P.ALONG[1], 2)
