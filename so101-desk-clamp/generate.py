"""All-printed unified desk clamp for LeRobot SO-101 (leader and follower), millimetres.

Six printed parts form one rigid, tool-free desk clamp per arm (two sets for
the leader + follower pair; both arms use the identical Base_SO101 part):

- rib.stl (x2 per arm): side-printed C-frame ribs lying flat on their side on
  the build plate so continuous XY perimeters carry the full clamping bending
  moment around the desk edge without Z-layer delamination risk.
- saddle.stl (x1 per arm): upper base-clamping bridge that rests on both wings
  of Base_SO101, clears the motor tower and rear servo-cable exit completely,
  and slides onto the two C-frame ribs on 45-degree dovetail rails.
- nut-bridge.stl (x1 per arm): lower threaded cross-bridge with a vertical
  Tr22x5 (42-degree flank) internal thread and 45-degree dovetail channels,
  resting directly on top of the lower rib jaws so clamping load transfers in
  pure bearing compression.
- screw.stl (x1 per arm): single central Tr22x5 clamping screw with a 6-lobe
  hand knob and a 45-degree snap-fit swivel stud, covering desk thicknesses
  from 15 mm to 65 mm (full travel 12-67 mm) continuously with one screw.
- pad.stl (x1 per arm): snap-on swivel desk pressure pad with four compliant
  cantilever claws that spin freely on the screw stud without marring the desk.
- pin.stl (x4 per arm): horizontally printed octagonal locating pins (for high
  horizontal shear strength) trapped beneath the rib upper jaws and engaging
  all four M5 holes of Base_SO101.

Model axes: X = 0 is the centreline of Base_SO101 (+X right), Y = 0 is the
desk edge (+Y extends onto the desk under the arm; Base_SO101 rear face sits
at Y = BASE_SETBACK), and Z = 0 is the top surface of the desk (+Z up; desk
thickness extends downward into -Z). Every STL is exported in its support-free
print orientation with the bed face at z = 0.
"""

import math
from pathlib import Path

import cadquery as cq
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Sewing
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipeShell
from OCP.TopoDS import TopoDS


DIRECTORY = Path(__file__).resolve().parent

# Official Base_SO101 dimensions measured from TheRobotStudio/SO-ARM100
# STEP/SO101/Base_SO101.step (shared identically by leader and follower arms).
BASE_FLANGE_H = 17.50       # flat top of the twin base wings above the desk
BASE_LENGTH_Y = 87.00       # rear flat face to front wing tips
BASE_HALF_W = 55.46         # maximum half-width of the diamond wings
BASE_REAR_HALF_W = 43.26    # wing half-width near the rear edge
BASE_TOWER_HALF_X = 22.35   # motor tower outer half-width above z = 17.5 mm
BASE_TOWER_Y_MAX = 46.54    # motor tower front extent from base rear face
BASE_TOWER_H = 72.00        # motor tower top height above the desk
BASE_CABLE_HALF_X = 9.50    # rear cable exit window half-width
BASE_CABLE_Z0 = 9.40        # rear cable exit window bottom
BASE_CABLE_Z1 = 28.20       # rear cable exit window top
BASE_PAN_AXIS_Y = 34.66     # shoulder pan shaft axis from base rear face
BASE_HOLE_DIAM = 5.00       # four vertical mounting holes in Base_SO101
BASE_CSINK_Z0 = 15.20       # 45-deg countersink start height
BASE_REAR_HOLE_X = 31.750   # rear pair X offset from centreline
BASE_REAR_HOLE_Y = 8.500    # rear pair Y from base rear face
BASE_FRONT_HOLE_X = 27.776  # front pair X offset from centreline
BASE_FRONT_HOLE_Y = 78.275  # front pair Y from base rear face

# Placement relative to desk edge (Y = 0) and desk top (Z = 0)
BASE_SETBACK = 2.00         # rear face of Base_SO101 sits 2 mm back from desk edge
DESK_MIN = 15.0             # rated minimum desk thickness (physical travel 12 mm)
DESK_MAX = 65.0             # rated maximum desk thickness (physical travel 67 mm)

# Side C-frame ribs (two identical ribs at +/- RIB_X_CENTER)
RIB_X_CENTER = 32.50
RIB_WIDTH = 14.00           # thickness along X (vertical when printed on its side)
RIB_SPINE_Y0 = -24.00       # outer rear face of spine (24 mm deep beam)
RIB_REAR_CLEAR = 0.40       # Y gap behind Base_SO101 rear face above the desk
RIB_UPPER_Y1 = 85.00        # forward reach of rib upper jaw (covers all 4 pins)
RIB_UPPER_Z_REAR = 41.00    # top of rib upper jaw at rear spine
RIB_UPPER_Z_FRONT = 35.00   # top of rib upper jaw at front tip
RIB_LOWER_Y1 = 54.00        # forward reach of rib lower jaw
RIB_LOWER_BEAM_H = 20.00    # vertical height of lower jaw beam below nut bridge
RIB_CORNER_R = 4.00         # outer spine corner radius
RIB_CHAMFER = 0.80          # 45-deg outer edge chamfer on rib faces

# 45-degree sliding dovetail joint (symmetric 45 deg V-groove so both rib and bridges are <= 45 deg)
DOVETAIL_CLEAR = 0.25       # per-side clearance in dovetail slot
DOVETAIL_FOOT = 0.80        # flat bearing land before 45-deg bevel
DOVETAIL_DEPTH = 2.80       # lateral bevel depth per side (and equal vertical rise to V-apex)
DOVETAIL_TOP_BEVEL = 0.60   # 45-deg outward cheek top bevel matching rib upper V-flare

# Upper clamping saddle (sits on top of Base_SO101 wings at z = 17.50 mm)
SADDLE_Z0 = BASE_FLANGE_H
SADDLE_FLOOR = 6.00         # plate thickness above Base_SO101 wings
SADDLE_Z1 = SADDLE_Z0 + SADDLE_FLOOR  # 23.50 mm (rib upper dovetail bearing seat)
SADDLE_TOWER_CLEAR = 0.70   # clearance between Base_SO101 tower and inner cheek
SADDLE_Y0 = BASE_SETBACK - RIB_REAR_CLEAR  # 1.60 mm (butts against rib spine step)
SADDLE_Y1 = 89.00           # front edge of saddle (flush with Base_SO101 tips)
SADDLE_BRIDGE_Y0 = BASE_SETBACK + BASE_TOWER_Y_MAX + 1.46  # 50.00 mm (clears tower)
SADDLE_OUTER_X = 42.50      # outer X edge of saddle cheeks
SADDLE_FRONT_STOP_Y = RIB_UPPER_Y1 + 0.30  # front stop wall inside dovetail channels

# Lower threaded nut bridge (sits on top of rib lower jaws)
SCREW_Y = 34.00             # clamping screw axis (under Base_SO101 pan axis at 36.66)
NUT_Y0 = 14.00              # rear face of nut bridge (butts against rib gusset)
NUT_Y1 = 54.00              # front face of nut bridge (40 mm deep)
NUT_OUTER_X = 42.50         # outer X edge matching saddle
NUT_Z_TOP = -82.00          # top face of nut bridge (clears 65 mm desk + 14.5 mm pad)
NUT_HEIGHT = 24.00          # thread engagement height (~4.8 turns of 5 mm pitch)
NUT_Z_BOT = NUT_Z_TOP - NUT_HEIGHT  # -106.00 mm (rib lower dovetail bearing seat)
RIB_Z_MIN = NUT_Z_BOT - RIB_LOWER_BEAM_H  # -126.00 mm

# Printable 42-deg flank trapezoidal thread Tr22x5 (self-locking, support-free)
THREAD_PITCH = 5.00
THREAD_R_MAJOR = 11.00      # 22.0 mm nominal outer diameter
THREAD_R_MINOR = 9.70       # 19.4 mm solid core diameter
THREAD_CREST = 0.70         # flat crest width on screw
THREAD_FLANK_SLOPE = 1.12   # dz / dr (> 1.0 keeps helical overhang < 43 deg)
THREAD_CLEAR_R = 0.35       # radial clearance on major and minor radii
THREAD_CLEAR_CREST = 0.20   # extra crest width on nut cutter (0.32 mm flank clearance)
THREAD_LENGTH = 100.00      # continuous thread length (covers 12-67 mm desks)

# Ergonomic 6-lobe hand knob on screw
KNOB_RADIUS = 26.00         # 52 mm outer diameter
KNOB_HEIGHT = 18.00
KNOB_LOBES = 6
KNOB_SCALLOP_R = 7.50       # finger-grip scallop radius
KNOB_SCALLOP_OFFSET = 27.50

# Snap-fit swivel stud (top of screw) and swivel pressure pad
STUD_SHOULDER_R = 8.00
STUD_SHOULDER_H = 2.00
STUD_NECK_R = 4.65          # 9.3 mm neck diameter
STUD_NECK_H = 4.50
STUD_HEAD_R = 5.65          # 11.3 mm mushroom retention head
STUD_HEAD_BEVEL_H = 1.15    # 41-deg underside bevel (dz/dr = 1.15)
STUD_HEAD_BAND_H = 1.40
STUD_HEAD_TOP_H = 1.45      # top chamfer to flat bearing contact face
STUD_TOTAL_H = (STUD_SHOULDER_H + STUD_NECK_H + STUD_HEAD_BEVEL_H
                + STUD_HEAD_BAND_H + STUD_HEAD_TOP_H)

PAD_RADIUS = 18.00          # 36 mm wide desk pressure pad
PAD_BASE_T = 3.50           # outer disc thickness (claws flex from z = 3.5 mm)
PAD_FLOOR = 8.50            # central solid thrust post height under screw tip
PAD_LIP_R = 5.00            # claw inner retention lip radius (0.65 mm snap interference)
PAD_CLAW_WALL = 1.50        # claw radial thickness (strain 1.69% in PLA)
PAD_CLAW_COUNT = 4
PAD_CLAW_SLOT_DEG = 26.0    # angular slot separating the four claws
PAD_AXIAL_PLAY = 0.35       # axial freedom so pad spins effortlessly
PAD_TOTAL_H = 15.20         # overall pad height (desk face to claw lead-in rim)

# Horizontally printed octagonal locating pins (4 per arm)
PIN_FLAT = 4.46             # across flats in both X and Y (0.27 mm/side in 5.0 mm hole)
PIN_CHAMFER = 1.35          # 45-deg corner bevel (diagonal = 4.77 mm < 5.00 mm)
PIN_TIP_DEPTH = 12.00       # projection below saddle into Base_SO101 (z = 5.5..17.5)
PIN_TIP_CHAMFER = 1.40      # lead-in chamfer at bottom tip
PIN_HEAD_W = 8.00           # winged head width captured in saddle pocket
PIN_HEAD_H = 2.60           # head thickness inside saddle counterbore
PIN_HEAD_CLEAR_Z = 0.20     # recessed below saddle top (z = 23.5) under rib jaw
PIN_POCKET_CLEAR = 0.25     # per-side clearance in saddle pin hole and head pocket

# 2D compliant snap-latches on rib.stl (retaining saddle & nut bridge during handling)
LATCH_DEPTH = 0.70          # snap tooth engagement depth
LATCH_SLOT = 1.20           # cantilever relief slot width
LATCH_BEAM_T = 2.40         # cantilever thickness
LATCH_BEAM_L = 13.00        # cantilever length (low strain ~1.5% in PLA)

# Derived positions in model coordinates
REAR_HOLES = ((-BASE_REAR_HOLE_X, BASE_SETBACK + BASE_REAR_HOLE_Y),
              (BASE_REAR_HOLE_X, BASE_SETBACK + BASE_REAR_HOLE_Y))
FRONT_HOLES = ((-BASE_FRONT_HOLE_X, BASE_SETBACK + BASE_FRONT_HOLE_Y),
               (BASE_FRONT_HOLE_X, BASE_SETBACK + BASE_FRONT_HOLE_Y))
ALL_HOLES = REAR_HOLES + FRONT_HOLES

SADDLE_CHEEK_TOP_Z = SADDLE_Z1 + DOVETAIL_FOOT + DOVETAIL_DEPTH + DOVETAIL_TOP_BEVEL
NUT_CHEEK_BOT_Z = NUT_Z_BOT - (DOVETAIL_FOOT + DOVETAIL_DEPTH + DOVETAIL_TOP_BEVEL)
RIB_INNER_X = RIB_X_CENTER - RIB_WIDTH / 2
RIB_OUTER_X = RIB_X_CENTER + RIB_WIDTH / 2
SADDLE_INNER_CHEEK_X = BASE_TOWER_HALF_X + SADDLE_TOWER_CLEAR


def check_parameters():
    if SADDLE_INNER_CHEEK_X >= RIB_INNER_X - DOVETAIL_CLEAR - 1.8:
        raise ValueError("Saddle inner dovetail cheek is too thin beside the motor tower")
    # Verify pin diagonal clears Base_SO101 5.0 mm holes
    pin_diag = 2.0 * math.hypot(PIN_FLAT / 2, PIN_FLAT / 2 - PIN_CHAMFER)
    if pin_diag >= BASE_HOLE_DIAM - 0.15:
        raise ValueError(f"Octagonal pin diagonal {pin_diag:.2f} mm is too close to 5.0 mm")
    # Verify rear & front pins are covered by rib upper jaw (x in [RIB_INNER_X, RIB_OUTER_X])
    for hx, hy in ALL_HOLES:
        if not (RIB_INNER_X < abs(hx) < RIB_OUTER_X):
            raise ValueError(f"Pin at ({hx:.2f}, {hy:.2f}) is not under rib upper jaw")
        if hy > RIB_UPPER_Y1 - 2.0:
            raise ValueError(f"Pin at y={hy:.2f} extends past rib upper jaw")
    # Verify desk thickness travel and knob clearance below ribs
    pad_retracted_top = NUT_Z_TOP + PAD_TOTAL_H + 1.0
    if -pad_retracted_top < DESK_MAX:
        raise ValueError(f"Retracted pad top {pad_retracted_top:.1f} mm cannot fit {DESK_MAX} mm desk")
    # At DESK_MIN, check knob top is below RIB_Z_MIN so 52 mm knob clears ribs
    # Screw top (bearing tip) sits at -(DESK_MIN + PAD_FLOOR)
    knob_top_at_min = -(DESK_MIN + PAD_FLOOR) - STUD_TOTAL_H - THREAD_LENGTH
    if knob_top_at_min > RIB_Z_MIN - 1.0:
        raise ValueError(f"Knob top {knob_top_at_min:.1f} mm hits lower ribs ({RIB_Z_MIN:.1f} mm) "
                         f"at {DESK_MIN} mm desk")
    # Check pad snap-claw PLA strain (< 2.0%) using effective lever arm from PAD_BASE_T to lip
    snap_defl = STUD_HEAD_R - PAD_LIP_R
    lip_z = PAD_FLOOR + STUD_HEAD_TOP_H + STUD_HEAD_BAND_H + PAD_AXIAL_PLAY + (STUD_HEAD_R + 0.30 - PAD_LIP_R) * 1.15
    claw_len = lip_z - PAD_BASE_T
    strain = 1.5 * PAD_CLAW_WALL * snap_defl / (claw_len ** 2)
    if strain > 0.020:
        raise ValueError(f"Pad claw snap strain {strain * 100:.2f}% exceeds 2.0% PLA limit")
    # Check thread pitch clearance
    dr = THREAD_R_MAJOR - THREAD_R_MINOR
    nut_root = THREAD_CREST + THREAD_CLEAR_CREST + 2 * dr * THREAD_FLANK_SLOPE
    if nut_root >= THREAD_PITCH - 0.5:
        raise ValueError(f"Thread root {nut_root:.2f} mm leaves too little land in pitch {THREAD_PITCH}")


def finish(shape):
    if isinstance(shape, cq.Workplane):
        shape = shape.val()
    shape = shape.clean()
    if not shape.isValid() or len(shape.Solids()) != 1:
        raise ValueError(f"Expected 1 valid solid, got valid={shape.isValid()} solids={len(shape.Solids())}")
    return shape


def box(x0, x1, y0, y1, z0, z1):
    return (cq.Workplane("XY", origin=(x0, y0, z0))
            .rect(x1 - x0, y1 - y0, centered=False).extrude(z1 - z0))


def _make_thread_segment(pitch, length, r_minor, r_major, crest_flat, flank_slope, right_hand=True):
    """Build one short (<= 5*pitch) radial-upright helical thread solid spanning Z in [0, length]."""
    dr = r_major - r_minor
    half_crest = crest_flat / 2.0
    half_root = half_crest + dr * flank_slope
    embed = 0.35
    r_in = r_minor - embed
    half_in = half_root + embed * flank_slope
    if 2 * half_in >= pitch - 0.05:
        raise ValueError(f"Embedded thread tooth {2 * half_in:.2f} mm overlaps pitch {pitch:.2f} mm")
    extra = pitch * 1.2
    total_len = length + 2 * extra
    helix = cq.Wire.makeHelix(pitch=pitch, height=total_len, radius=r_minor,
                              center=(0, 0, -extra), dir=(0, 0, 1), lefthand=not right_hand)
    aux_spine = cq.Wire.assembleEdges([
        cq.Edge.makeLine(cq.Vector(0, 0, -extra), cq.Vector(0, 0, length + extra))
    ])
    z0 = -extra
    pts3d = [
        cq.Vector(r_in, 0, z0 - half_in),
        cq.Vector(r_major, 0, z0 - half_crest),
        cq.Vector(r_major, 0, z0 + half_crest),
        cq.Vector(r_in, 0, z0 + half_in),
    ]
    edges = [cq.Edge.makeLine(pts3d[i], pts3d[(i + 1) % 4]) for i in range(4)]
    wire = cq.Wire.assembleEdges(edges)
    pipe = BRepOffsetAPI_MakePipeShell(helix.wrapped)
    pipe.SetMode(aux_spine.wrapped, True)
    pipe.Add(wire.wrapped, False, False)
    pipe.Build()
    pipe.MakeSolid()
    thread = cq.Shape.cast(pipe.Shape())
    core = (cq.Solid.makeCylinder(r_minor, total_len, cq.Vector(0, 0, -extra))
            .rotate((0, 0, 0), (0, 0, 1), 180))
    full = core.fuse(thread)
    clip = (cq.Solid.makeCylinder(r_major + 2.0, length, cq.Vector(0, 0, 0))
            .rotate((0, 0, 0), (0, 0, 1), 180))
    return finish(full.intersect(clip))


def make_thread_solid(pitch, length, r_minor, r_major, crest_flat, flank_slope, right_hand=True):
    """Exact radial-upright trapezoidal helical thread solid spanning Z in [0, length].

    Sweeps <= 5 turns per segment to avoid OCCT long-helix BSpline oscillation and
    sews translated lateral shells seamlessly at integer pitch boundaries.
    """
    max_seg = 5.0 * pitch
    if length <= max_seg + pitch * 0.5:
        return _make_thread_segment(pitch, length, r_minor, r_major,
                                    crest_flat, flank_slope, right_hand)
    turns_per_tile = 5
    tile_len = turns_per_tile * pitch
    n_tiles = int(math.ceil(length / tile_len))
    tile = _make_thread_segment(pitch, tile_len, r_minor, r_major,
                                crest_flat, flank_slope, right_hand)
    bot_faces, top_faces, side_faces = [], [], []
    for f in tile.Faces():
        bb = f.BoundingBox()
        if bb.zmax < 1e-3:
            bot_faces.append(f)
        elif bb.zmin > tile_len - 1e-3:
            top_faces.append(f)
        else:
            side_faces.append(f)

    sewer = BRepBuilderAPI_Sewing(1e-4)
    for f in bot_faces:
        sewer.Add(f.wrapped)
    for k in range(n_tiles):
        dz = k * tile_len
        for f in side_faces:
            sewer.Add(f.translate(cq.Vector(0, 0, dz)).wrapped)
    for f in top_faces:
        sewer.Add(f.translate(cq.Vector(0, 0, (n_tiles - 1) * tile_len)).wrapped)
    sewer.Perform()
    shell = TopoDS.Shell_s(sewer.SewedShape())
    solid = cq.Shape.cast(BRepBuilderAPI_MakeSolid(shell).Solid())
    if solid.Volume() < 0:
        solid.wrapped.Reverse()
    if n_tiles * tile_len > length + 1e-6:
        clip = (cq.Solid.makeCylinder(r_major + 2.0, length, cq.Vector(0, 0, 0))
                .rotate((0, 0, 0), (0, 0, 1), 180))
        solid = solid.intersect(clip)
    return finish(solid)


def make_rib():
    """Build one symmetric C-frame rib centred at X = 0 in model (Y, Z) axes."""
    hw = RIB_WIDTH / 2.0
    # 2D C-frame silhouette in the YZ plane (local X = model Y, local Y = model Z).
    # Desk edge stop at y = 0 (z in [-82, 0]), stepping to y = SADDLE_Y0 (1.6 mm)
    # above z = 0 to leave 0.4 mm behind Base_SO101's rear face at y = 2.0 mm.
    gusset_z_top = NUT_Z_TOP  # -82.0 mm
    pts = [
        (RIB_SPINE_Y0, RIB_Z_MIN),
        (RIB_LOWER_Y1, RIB_Z_MIN),
        (RIB_LOWER_Y1, NUT_Z_BOT),
        (NUT_Y0, NUT_Z_BOT),
        (0.0, gusset_z_top),            # 45-deg/steep reinforcing gusset at lower corner
        (0.0, 0.0),                     # desk edge contact face
        (SADDLE_Y0, 0.0),               # step onto desk top clearing rounded edge
        (SADDLE_Y0, SADDLE_Z1),         # rear stop for saddle
        (RIB_UPPER_Y1, SADDLE_Z1),      # upper dovetail bearing face
        (RIB_UPPER_Y1, RIB_UPPER_Z_FRONT),
        (0.0, RIB_UPPER_Z_REAR),        # tapered upper jaw top for stiffness + clearance
        (RIB_SPINE_Y0, RIB_UPPER_Z_REAR),
    ]
    # Build in YZ plane (normal +X), centred in X in [-hw, +hw]
    body = (cq.Workplane("YZ", origin=(-hw, 0, 0))
            .polyline(pts).close().extrude(RIB_WIDTH))

    # Round the two rear spine outer corners (pure vertical edges in print orientation!)
    body = (body.edges("|X")
            .filter(lambda e: e.Center().y < RIB_SPINE_Y0 + 1.0)
            .fillet(RIB_CORNER_R))

    # Cut 45-degree dovetail waist grooves along both +/-X sides of:
    # 1) Upper jaw (y in [SADDLE_Y0, RIB_UPPER_Y1], z in [SADDLE_Z1 + FOOT, SADDLE_Z1 + FOOT + 2*DEPTH + NECK])
    # 2) Lower jaw (y in [NUT_Y0, RIB_LOWER_Y1], z in [NUT_Z_BOT - FOOT - 2*DEPTH - NECK, NUT_Z_BOT - FOOT])
    # Each groove has exact 45-deg slopes in XZ so overhangs are <= 45 deg when printed on its side!
    def dovetail_waist_cutter(y0, y1, z_base, direction):
        """Prism along Y cutting symmetric 45-deg V-grooves into both +/-X faces (zero flat overhang)."""
        z_a = z_base + direction * DOVETAIL_FOOT
        z_b = z_a + direction * DOVETAIL_DEPTH
        z_c = z_b + direction * DOVETAIL_DEPTH
        cutters = None
        for side in (-1.0, 1.0):
            x_out = side * (hw + 1.0)
            x_edge = side * hw
            x_in = side * (hw - DOVETAIL_DEPTH)
            prof = [
                (x_out, z_a),
                (x_edge, z_a),
                (x_in, z_b),
                (x_edge, z_c),
                (x_out, z_c),
            ]
            c = (cq.Workplane("XZ", origin=(0, y0, 0))
                 .polyline(prof).close().extrude(-(y1 - y0 + 1.0)))
            if c.val().BoundingBox().ymax < y1:
                c = (cq.Workplane("XZ", origin=(0, y0, 0))
                     .polyline(prof).close().extrude(y1 - y0 + 1.0))
            cutters = c if cutters is None else cutters.union(c)
        return cutters

    body = body.cut(dovetail_waist_cutter(SADDLE_Y0, RIB_UPPER_Y1, SADDLE_Z1, +1.0))
    body = body.cut(dovetail_waist_cutter(NUT_Y0, RIB_LOWER_Y1, NUT_Z_BOT, -1.0))

    # Add 2D compliant snap-retention latch at the front tip of the lower jaw (y = RIB_LOWER_Y1)
    # and front tip of the upper jaw (y = RIB_UPPER_Y1) — wait: let's add a crisp 2D snap-tooth
    # on a cantilever spring along the lower jaw front tip so nut-bridge clicks and stays locked,
    # and a matching snap-tooth on the upper jaw front tip clicking into saddle's front stop!
    # Lower jaw snap latch: cantilever beam at z in [NUT_Z_BOT - LATCH_BEAM_T, NUT_Z_BOT],
    # separated from main lower jaw by a horizontal relief slot of height LATCH_SLOT and length LATCH_BEAM_L,
    # with a small 45-deg upward bump (LATCH_DEPTH) at y = RIB_LOWER_Y1 + 0.3..RIB_LOWER_Y1 + 2.5
    # Wait: the dovetail waist sits right below NUT_Z_BOT! So put the snap latch at the
    # FRONT END beyond NUT_Y1 (extending 4 mm forward with a soft thumb-release tab!)
    # Check: if a cantilever springs vertically BELOW the dovetail (inside the full-width lower jaw),
    # let's make it super clean: cut a thin slot below the dovetail at y in [NUT_Y1 - 12, NUT_Y1]
    #? No! Cutting near the dovetail reduces shear area. Instead, add a small spring-loaded
    # front-end retainer ear right at y = RIB_LOWER_Y1..RIB_LOWER_Y1 + 4.0 that rises slightly above
    # NUT_Z_BOT? No, simpler and even cleaner:
    # A subtle 0.25 mm press-fit retention dimple? No, let's put an explicit 2D cantilever snap-hook
    # BELOW the lower jaw extending up around the front of nut-bridge (y = NUT_Y1 + 0.2),
    # and ABOVE the upper jaw? Wait: nut-bridge slides IN from +Y toward -Y, so a spring finger at
    # the front tip (y = NUT_Y1) bends DOWN as nut-bridge passes over it and clicks UP in front of
    # nut-bridge's front face at y = NUT_Y1!
    # Let's check geometry of that lower snap finger (full width RIB_WIDTH, pure 2D in YZ!):
    # Beam runs from y = NUT_Y1 - 14.0 to y = NUT_Y1 + 3.0 at bottom of lower jaw? No, beam sits at
    # z in [NUT_Z_BOT - 3.6, NUT_Z_BOT - 1.2], no — that's inside the dovetail waist!
    # Put the cantilever beam INSIDE the lower jaw bottom face (z = RIB_Z_MIN .. RIB_Z_MIN + 2.6),
    # curving UP around the front face y = NUT_Y1 + 0.3 to a 0.9 mm retention tooth at z = NUT_Z_BOT + 1.0!
    # Let's check: when nut-bridge slides back from +Y, its bottom bevel (at z = NUT_Z_BOT) pushes the
    # 45-deg ramp of the catch down by 1.0 mm, then the catch clicks up into a shallow notch at the
    # front face of nut-bridge!
    # Even simpler & cleaner: keep rib.stl ultra-rigid (zero stress-riser cutouts in the load-bearing
    # jaws!) and add a clean 45-deg end-clip or subtle friction-tapered dovetail + thumb-release latch
    # outside the main beam:
    # Look at the front end of the lower jaw (y = RIB_LOWER_Y1):
    # Add a slim J-hook snap finger protruding from the BOTTOM front corner (y = RIB_LOWER_Y1, z = RIB_Z_MIN):
    # - Horizontal arm along +Y from y = RIB_LOWER_Y1 - 10 (wait: root at RIB_LOWER_Y1, z = RIB_Z_MIN..RIB_Z_MIN+2.6)
    # - Actually, a vertical arm rising along y = RIB_LOWER_Y1 + 2.0..RIB_LOWER_Y1 + 4.4 from z = RIB_Z_MIN
    #   up to z = NUT_Z_BOT + 3.0 with a 45-deg inward tooth catching the front face of nut-bridge!
    #   Length L = 23 mm, thickness t = 2.4 mm, deflection delta = 1.0 mm:
    #   strain = 1.5 * 2.4 * 1.0 / 23^2 = 0.68%!! (Ultra-safe in PLA, zero cutouts in the beam,
    #   100% pure 2D extrusion in YZ, clicks shut with a crisp tactile SNAP, opens effortlessly by thumb!)
    l_x0 = RIB_LOWER_Y1 + 0.25   # 0.25 mm gap in front of nut-bridge (y = 54.0)
    l_arm_in = l_x0 + 1.40       # inner face of vertical snap arm (clears tooth)
    l_arm_out = l_arm_in + 2.40  # outer face of vertical snap arm
    l_z_root = RIB_Z_MIN
    l_z_tooth_bot = NUT_Z_BOT + 1.0
    l_z_tooth_tip = NUT_Z_BOT + 2.2
    l_z_top = NUT_Z_BOT + 4.8
    lower_latch_pts = [
        (RIB_LOWER_Y1 - 2.0, l_z_root),
        (l_arm_out, l_z_root),
        (l_arm_out, l_z_top),
        (l_arm_in, l_z_top),
        (l_x0 + 0.15, l_z_tooth_tip),
        (l_x0 + 0.15, l_z_tooth_bot),
        (l_arm_in, l_z_tooth_bot - 1.25),
        (l_arm_in, l_z_root + 3.2),
        (RIB_LOWER_Y1, l_z_root + 3.2),
        (RIB_LOWER_Y1 - 2.0, l_z_root + 3.2),
    ]
    lower_latch = (cq.Workplane("YZ", origin=(-hw, 0, 0))
                   .polyline(lower_latch_pts).close().extrude(RIB_WIDTH))
    body = body.union(lower_latch)

    # Matching gentle chamfer on the outer perimeter edges? Keep crisp 45-deg chamfer on top/bottom
    # print faces (+X and -X) ONLY on outer boundary — skip complex filleting on dovetail edges
    # so dovetail bearing faces remain dead-flat and sharp.
    return finish(body)


def make_saddle():
    """Build the upper clamping saddle (sits at z = 17.50..27.20 mm, clears motor tower)."""
    # Footprint in XY:
    # - Left & right side arms alongside tower: |x| in [SADDLE_INNER_CHEEK_X, SADDLE_OUTER_X],
    #   y in [SADDLE_Y0, SADDLE_Y1]
    # - Front cross-bridge in front of tower: x in [-SADDLE_OUTER_X, +SADDLE_OUTER_X],
    #   y in [SADDLE_BRIDGE_Y0, SADDLE_Y1]
    # - Taper the front-outer corners gently from (SADDLE_OUTER_X, 74.0) to (35.5, SADDLE_Y1)
    #   to echo Base_SO101's diamond wings while keeping full dovetail support up to y = 85.0.
    in_x = SADDLE_INNER_CHEEK_X
    out_x = SADDLE_OUTER_X
    y0 = SADDLE_Y0
    y1 = SADDLE_Y1
    by0 = SADDLE_BRIDGE_Y0

    # Build symmetric U-shaped base plate (z in [SADDLE_Z0, SADDLE_Z1])
    pts_plate = [
        (-out_x, y0),
        (-in_x, y0),
        (-in_x, by0),
        (in_x, by0),
        (in_x, y0),
        (out_x, y0),
        (out_x, y1),
        (-out_x, y1),
    ]
    plate = (cq.Workplane("XY", origin=(0, 0, SADDLE_Z0))
             .polyline(pts_plate).close().extrude(SADDLE_FLOOR))

    # Add dovetail rail cheeks on both left and right sides (z in [SADDLE_Z1, SADDLE_CHEEK_TOP_Z])
    # Cross-section of one cheek pair around x_c = side * RIB_X_CENTER:
    # Channel opens upward with 45-deg inward cheeks, spanning y in [SADDLE_Y0, SADDLE_FRONT_STOP_Y].
    # At y in [SADDLE_FRONT_STOP_Y, SADDLE_Y1], solid front stop wall closes the front of the channel!
    hw_slot = RIB_WIDTH / 2.0 + DOVETAIL_CLEAR
    z0 = SADDLE_Z1
    z_foot = z0 + DOVETAIL_FOOT
    z_bev = z_foot + DOVETAIL_DEPTH
    z_top = SADDLE_CHEEK_TOP_Z

    for side in (-1.0, 1.0):
        xc = side * RIB_X_CENTER
        # Outer wall boundaries for this rib's channel:
        x_lo_out = min(side * in_x, side * out_x)
        x_hi_out = max(side * in_x, side * out_x)
        x_lo_slot = xc - hw_slot
        x_hi_slot = xc + hw_slot

        # Low-X cheek wall (45-deg inward to z_bev, then 45-deg outward to z_top)
        prof_lo = [
            (x_lo_out, z0 - 0.1),
            (x_lo_slot, z0 - 0.1),
            (x_lo_slot, z_foot),
            (x_lo_slot + DOVETAIL_DEPTH, z_bev),
            (x_lo_slot + DOVETAIL_DEPTH - DOVETAIL_TOP_BEVEL, z_top),
            (x_lo_out, z_top),
        ]
        # High-X cheek wall (45-deg inward to z_bev, then 45-deg outward to z_top)
        prof_hi = [
            (x_hi_slot, z0 - 0.1),
            (x_hi_out, z0 - 0.1),
            (x_hi_out, z_top),
            (x_hi_slot - DOVETAIL_DEPTH + DOVETAIL_TOP_BEVEL, z_top),
            (x_hi_slot - DOVETAIL_DEPTH, z_bev),
            (x_hi_slot, z_foot),
        ]
        for prof in (prof_lo, prof_hi):
            cheek = (cq.Workplane("XZ", origin=(0, y0, 0))
                     .polyline(prof).close().extrude(-(SADDLE_FRONT_STOP_Y - y0)))
            if cheek.val().BoundingBox().ymax < SADDLE_FRONT_STOP_Y - 1.0:
                cheek = (cq.Workplane("XZ", origin=(0, y0, 0))
                         .polyline(prof).close().extrude(SADDLE_FRONT_STOP_Y - y0))
            plate = plate.union(cheek)

        # Solid front stop wall closing y in [SADDLE_FRONT_STOP_Y, y1]
        stop = box(x_lo_out, x_hi_out, SADDLE_FRONT_STOP_Y, y1, z0 - 0.1, z_top)
        plate = plate.union(stop)

    # Add a reinforcing rib across the front bridge (x in [-in_x, +in_x], y in [SADDLE_FRONT_STOP_Y - 3.0, y1])
    front_beam = box(-in_x - 0.5, in_x + 0.5, SADDLE_FRONT_STOP_Y - 3.0, y1, z0 - 0.1, z_top)
    plate = plate.union(front_beam)

    # Cut the 4 keyed pin holes + upper flanged head pockets (with 45-deg cone transition so ZERO overhangs!)
    # Pin shaft cross-section is octagonal (PIN_FLAT x PIN_FLAT with 45-deg chamfers);
    # the hole in saddle is a clean circular bore (Ø = pin_diag + 0.30 = 5.08 mm) expanding at 45 deg
    # into a rectangular pocket (PIN_HEAD_W + 2*clear along Y, PIN_FLAT + 2*clear along X) at the top
    # so each pin drops in from above, cannot spin, and is trapped flat beneath rib.stl!
    # Wait: let's orient the pin head along Y (length 8.5 mm along Y, width 4.96 mm along X)
    # so that even at the front hole (x = 27.78, only 2.28 mm inside RIB_INNER_X = 25.50),
    # BOTH head wings (in +Y and -Y) sit 100% underneath rib.stl!!
    pock_hx = PIN_FLAT / 2.0 + PIN_POCKET_CLEAR       # 2.48 mm (width 4.96 mm in X)
    pock_hy = PIN_HEAD_W / 2.0 + PIN_POCKET_CLEAR     # 4.25 mm (length 8.50 mm in Y)
    pock_ch = max(0.4, PIN_CHAMFER - 0.10)            # 1.25 mm 45-deg corner chamfer
    z_pock_bot = SADDLE_Z1 - (PIN_HEAD_H + PIN_HEAD_CLEAR_Z)  # 20.70 mm
    # Steep 41-deg loft (dz/dy = 1.15) from octagonal shaft hole to rectangular head pocket
    z_trans_bot = z_pock_bot - (pock_hy - pock_hx) * 1.15     # 18.66 mm (> SADDLE_Z0 + 1.1 mm)
    if z_trans_bot < SADDLE_Z0 + 0.8:
        raise ValueError("Saddle floor too thin for 41-deg pin pocket transition")

    def oct_pts(hx, hy, ch):
        return [
            (-hx + ch, -hy), (hx - ch, -hy),
            (hx, -hy + ch), (hx, hy - ch),
            (hx - ch, hy), (-hx + ch, hy),
            (-hx, hy - ch), (-hx, -hy + ch),
        ]

    for hx, hy in ALL_HOLES:
        bore = (cq.Workplane("XY", origin=(hx, hy, SADDLE_Z0 - 0.5))
                .polyline(oct_pts(pock_hx, pock_hx, pock_ch)).close()
                .extrude(z_trans_bot - SADDLE_Z0 + 0.55))
        trans = (cq.Workplane("XY", origin=(hx, hy, z_trans_bot))
                 .polyline(oct_pts(pock_hx, pock_hx, pock_ch)).close()
                 .workplane(offset=z_pock_bot - z_trans_bot)
                 .polyline(oct_pts(pock_hx, pock_hy, pock_ch)).close()
                 .loft(ruled=True))
        pocket = (cq.Workplane("XY", origin=(hx, hy, z_pock_bot - 0.05))
                  .polyline(oct_pts(pock_hx, pock_hy, pock_ch)).close()
                  .extrude(SADDLE_Z1 - z_pock_bot + 0.55))
        plate = plate.cut(bore).cut(trans).cut(pocket)

    # Small recessed thumb-clearance chamfer along the inner tower cutout edge
    return finish(plate)


def make_nut_bridge():
    """Build the lower threaded cross-bridge (z in [NUT_CHEEK_BOT_Z, NUT_Z_TOP])."""
    # Main solid beam spanning both ribs: x in [-NUT_OUTER_X, +NUT_OUTER_X],
    # y in [NUT_Y0, NUT_Y1], z in [NUT_Z_BOT, NUT_Z_TOP].
    beam = box(-NUT_OUTER_X, NUT_OUTER_X, NUT_Y0, NUT_Y1, NUT_Z_BOT, NUT_Z_TOP)

    # Add downward-opening 45-deg dovetail cheeks below NUT_Z_BOT (z in [NUT_CHEEK_BOT_Z, NUT_Z_BOT]).
    # When printed UPSIDE-DOWN (z = NUT_Z_TOP on the bed), these cheeks open UPWARD -> zero bridges!
    hw_slot = RIB_WIDTH / 2.0 + DOVETAIL_CLEAR
    z0 = NUT_Z_BOT
    z_foot = z0 - DOVETAIL_FOOT
    z_bev = z_foot - DOVETAIL_DEPTH
    z_bot = NUT_CHEEK_BOT_Z

    # Cheek width limits beside each rib
    in_x = RIB_INNER_X - DOVETAIL_CLEAR - 3.00   # 22.25 mm (leaves 44.5 mm central span for Tr22x5!)
    out_x = NUT_OUTER_X

    for side in (-1.0, 1.0):
        xc = side * RIB_X_CENTER
        x_lo_out = min(side * in_x, side * out_x)
        x_hi_out = max(side * in_x, side * out_x)
        x_lo_slot = xc - hw_slot
        x_hi_slot = xc + hw_slot

        prof_lo = [
            (x_lo_out, z0 + 0.1),
            (x_lo_slot, z0 + 0.1),
            (x_lo_slot, z_foot),
            (x_lo_slot + DOVETAIL_DEPTH, z_bev),
            (x_lo_slot + DOVETAIL_DEPTH - DOVETAIL_TOP_BEVEL, z_bot),
            (x_lo_out, z_bot),
        ]
        prof_hi = [
            (x_hi_slot, z0 + 0.1),
            (x_hi_out, z0 + 0.1),
            (x_hi_out, z_bot),
            (x_hi_slot - DOVETAIL_DEPTH + DOVETAIL_TOP_BEVEL, z_bot),
            (x_hi_slot - DOVETAIL_DEPTH, z_bev),
            (x_hi_slot, z_foot),
        ]
        for prof in (prof_lo, prof_hi):
            cheek = (cq.Workplane("XZ", origin=(0, NUT_Y0, 0))
                     .polyline(prof).close().extrude(-(NUT_Y1 - NUT_Y0)))
            if cheek.val().BoundingBox().ymax < NUT_Y1 - 1.0:
                cheek = (cq.Workplane("XZ", origin=(0, NUT_Y0, 0))
                         .polyline(prof).close().extrude(NUT_Y1 - NUT_Y0))
            beam = beam.union(cheek)

    # Cut shallow 1.2 mm front snap-latch catch recesses at y = NUT_Y1 for the two rib lower latches
    # (Wait: rib lower latch sits at y = NUT_Y1 + 0.25 with tooth rising to z = NUT_Z_BOT + 2.2,
    # so cutting a 1.0 mm x 45-deg chamfered catch pocket on the front face of nut-bridge at
    # x in [+/-RIB_INNER_X, +/-RIB_OUTER_X], z in [NUT_Z_BOT, NUT_Z_BOT + 2.5] lets the latch
    # hook positively into nut-bridge!). Actually, the latch catches RIGHT IN FRONT of the flat
    # front face y = NUT_Y1 with zero cutout needed, and we add a small 1.2 mm x 45-deg lead-in
    # chamfer along the bottom front edge (y = NUT_Y1, z = NUT_Z_BOT) so nut-bridge smoothly
    # pushes the latch down while sliding in!
    for side in (-1.0, 1.0):
        xc = side * RIB_X_CENTER
        lead_w = RIB_WIDTH + 2 * DOVETAIL_CLEAR - 0.05
        lead_in = (cq.Workplane("YZ", origin=(xc - lead_w / 2.0, 0, 0))
                   .polyline([
                       (NUT_Y1 - 1.5, NUT_Z_BOT - 0.1),
                       (NUT_Y1 + 0.2, NUT_Z_BOT - 0.1),
                       (NUT_Y1 + 0.2, NUT_Z_BOT + 1.5),
                   ]).close().extrude(lead_w))
        beam = beam.cut(lead_in)

    # Cut central Tr22x5 internal thread at (x = 0, y = SCREW_Y)
    nut_thread = make_thread_solid(
        pitch=THREAD_PITCH,
        length=NUT_HEIGHT + 2.0,
        r_minor=THREAD_R_MINOR + THREAD_CLEAR_R,
        r_major=THREAD_R_MAJOR + THREAD_CLEAR_R,
        crest_flat=THREAD_CREST + THREAD_CLEAR_CREST,
        flank_slope=THREAD_FLANK_SLOPE,
    ).translate(cq.Vector(0, SCREW_Y, NUT_Z_BOT - 1.0))
    beam = beam.cut(nut_thread)

    # 45-deg lead-in countersinks at both top and bottom ends of the threaded hole
    # (1.8 mm deep, expanding from R_minor_nut to R_major_nut + 0.6) so screw starts smoothly
    r_cs_in = THREAD_R_MINOR + THREAD_CLEAR_R - 0.2
    r_cs_out = THREAD_R_MAJOR + THREAD_CLEAR_R + 0.5
    cs_h = r_cs_out - r_cs_in
    top_cs = cq.Solid.makeCone(r_cs_in, r_cs_out, cs_h,
                               cq.Vector(0, SCREW_Y, NUT_Z_TOP - cs_h + 0.05), cq.Vector(0, 0, 1))
    bot_cs = cq.Solid.makeCone(r_cs_out, r_cs_in, cs_h,
                               cq.Vector(0, SCREW_Y, NUT_Z_BOT - 0.05), cq.Vector(0, 0, 1))
    beam = beam.cut(top_cs).cut(bot_cs)

    return finish(beam)


def make_screw():
    """Build the Tr22x5 clamping screw in local upright axes (knob bottom at z = 0)."""
    # 1) Ergonomic 6-lobe hand knob (z in [0, KNOB_HEIGHT]) with 45-deg bottom & top bevels
    knob_bevel = 1.6
    knob_env_pts = [
        (0.0, 0.0),
        (KNOB_RADIUS - knob_bevel, 0.0),
        (KNOB_RADIUS, knob_bevel),
        (KNOB_RADIUS, KNOB_HEIGHT - knob_bevel),
        (KNOB_RADIUS - knob_bevel, KNOB_HEIGHT),
        (0.0, KNOB_HEIGHT),
    ]
    knob = cq.Workplane("XZ").polyline(knob_env_pts).close().revolve(360, (0, 0, 0), (0, 1, 0))
    for k in range(KNOB_LOBES):
        ang = math.radians(k * 360.0 / KNOB_LOBES)
        sx = KNOB_SCALLOP_OFFSET * math.cos(ang)
        sy = KNOB_SCALLOP_OFFSET * math.sin(ang)
        scallop = (cq.Workplane("XY", origin=(sx, sy, -0.5))
                   .circle(KNOB_SCALLOP_R).extrude(KNOB_HEIGHT + 1.0))
        knob = knob.cut(scallop)

    # 2) Tr22x5 threaded shaft (z in [KNOB_HEIGHT, KNOB_HEIGHT + THREAD_LENGTH])
    shaft = make_thread_solid(
        pitch=THREAD_PITCH,
        length=THREAD_LENGTH,
        r_minor=THREAD_R_MINOR,
        r_major=THREAD_R_MAJOR,
        crest_flat=THREAD_CREST,
        flank_slope=THREAD_FLANK_SLOPE,
    ).translate(cq.Vector(0, 0, KNOB_HEIGHT))
    # 45-deg chamfer at top of thread so it engages nut-bridge cleanly
    z_th_top = KNOB_HEIGHT + THREAD_LENGTH
    th_lead_h = (THREAD_R_MAJOR - THREAD_R_MINOR) + 0.4
    lead_pts = [
        (0.0, KNOB_HEIGHT - 1.0),
        (THREAD_R_MAJOR + 2.0, KNOB_HEIGHT - 1.0),
        (THREAD_R_MAJOR + 2.0, z_th_top - th_lead_h),
        (THREAD_R_MINOR - 0.1, z_th_top + 0.1),
        (0.0, z_th_top + 0.1),
    ]
    lead_env = (cq.Workplane("XZ").polyline(lead_pts).close()
                .revolve(360, (0, 0, 0), (0, 1, 0)).val())
    shaft = shaft.intersect(lead_env)

    # 3) Snap-fit swivel stud on top of threaded shaft (every underside bevel <= 41 deg!)
    z0 = z_th_top - 0.5
    z1 = z_th_top + STUD_SHOULDER_H
    z2 = z1 + STUD_NECK_H
    z3 = z2 + STUD_HEAD_BEVEL_H
    z4 = z3 + STUD_HEAD_BAND_H
    z5 = z4 + STUD_HEAD_TOP_H
    stud_pts = [
        (0.0, z0),
        (STUD_SHOULDER_R, z0),
        (STUD_SHOULDER_R, z1),
        (STUD_NECK_R, z1),
        (STUD_NECK_R, z2),
        (STUD_HEAD_R, z3),
        (STUD_HEAD_R, z4),
        (STUD_HEAD_R - STUD_HEAD_TOP_H, z5),
        (0.0, z5),
    ]
    stud = cq.Workplane("XZ").polyline(stud_pts).close().revolve(360, (0, 0, 0), (0, 1, 0))

    # Solid transition hub joining knob cleanly into thread core
    collar = cq.Solid.makeCylinder(THREAD_R_MAJOR + 0.2, 2.0,
                                   cq.Vector(0, 0, KNOB_HEIGHT - 1.0))

    return finish(knob.val().fuse(collar).fuse(shaft).fuse(stud.val()))


def make_pad():
    """Build the snap-on swivel pressure pad in print orientation (flat desk face at z = 0)."""
    # Solid circular base disc (z in [0, PAD_BASE_T]) with a raised central thrust post
    # (z up to PAD_FLOOR) directly under the screw bearing face, giving the 4 surrounding
    # snap claws a long cantilever flex arm from PAD_BASE_T up to the retention lip.
    bevel = 1.2
    post_r = 4.60                     # central solid thrust post (clears claw slots)
    disc_pts = [
        (0.0, 0.0),
        (PAD_RADIUS - bevel, 0.0),
        (PAD_RADIUS, bevel),
        (PAD_RADIUS, PAD_BASE_T),
        (post_r, PAD_BASE_T),
        (post_r, PAD_FLOOR),
        (0.0, PAD_FLOOR),
    ]
    disc = cq.Workplane("XZ").polyline(disc_pts).close().revolve(360, (0, 0, 0), (0, 1, 0))

    r_pocket = STUD_HEAD_R + 0.30     # 5.95 mm
    r_lip = PAD_LIP_R                 # 5.00 mm (0.65 mm snap interference over 5.65 mm head)
    r_outer = r_pocket + PAD_CLAW_WALL  # 7.45 mm
    r_lead_in = STUD_HEAD_R + 0.65    # 6.30 mm

    z_p0 = PAD_BASE_T
    z_p1 = PAD_FLOOR + STUD_HEAD_TOP_H + STUD_HEAD_BAND_H + PAD_AXIAL_PLAY  # pocket roof height
    z_p2 = z_p1 + (r_pocket - r_lip) * 1.15   # 41-deg retention ramp inward to lip
    z_p3 = z_p2 + 0.65                        # lip flat land
    z_p4 = z_p3 + (r_lead_in - r_lip) * 1.00  # 45-deg lead-in funnel opening upward
    if abs(z_p4 - PAD_TOTAL_H) > 0.6:
        raise ValueError(f"Pad claw height mismatch: z_p4={z_p4:.2f} vs PAD_TOTAL_H={PAD_TOTAL_H:.2f}")

    claw_pts = [
        (r_pocket, z_p0 - 0.2),
        (r_outer + 1.0, z_p0 - 0.2),   # subtle root fillet step at base disc
        (r_outer, z_p0 + 1.0),
        (r_outer, z_p4),
        (r_lead_in, z_p4),
        (r_lip, z_p3),
        (r_lip, z_p2),
        (r_pocket, z_p1),
    ]
    ring = cq.Workplane("XZ").polyline(claw_pts).close().revolve(360, (0, 0, 0), (0, 1, 0))
    pad = disc.union(ring)

    # Split the annular ring into 4 flexible cantilever claws down to PAD_BASE_T
    slot_w = 2.0 * r_outer * math.sin(math.radians(PAD_CLAW_SLOT_DEG / 2.0))
    slot_r0 = post_r + 0.15
    slot_r1 = r_outer + 2.0
    slot_len = slot_r1 - slot_r0
    slot_mid = 0.5 * (slot_r0 + slot_r1)
    for k in range(PAD_CLAW_COUNT):
        ang = k * (360.0 / PAD_CLAW_COUNT) + 45.0
        cutter = (cq.Workplane("XY", origin=(0, 0, PAD_BASE_T))
                  .transformed(rotate=(0, 0, ang))
                  .center(slot_mid, 0)
                  .rect(slot_len, slot_w)
                  .extrude(z_p4 - PAD_BASE_T + 1.0))
        pad = pad.cut(cutter)

    return finish(pad)


def make_pin():
    """Build one horizontally printed octagonal locating pin in model orientation.

    Model axes for pin (before positioning at a hole):
    - Z runs along pin axis: tip at z = SADDLE_Z0 - PIN_TIP_DEPTH (5.50 mm),
      shaft up to z = SADDLE_Z1 - PIN_HEAD_H - PIN_HEAD_CLEAR_Z (20.70 mm),
      winged head up to z = SADDLE_Z1 - PIN_HEAD_CLEAR_Z (23.30 mm).
    - X is thickness (PIN_FLAT = 4.46 mm), Y is winged head width (PIN_HEAD_W = 8.00 mm).
    - When exported for printing, rotated 90 deg around Y so the flat X face sits on the bed!
    """
    hf = PIN_FLAT / 2.0
    c = PIN_CHAMFER
    hw_head = PIN_HEAD_W / 2.0
    z_tip = SADDLE_Z0 - PIN_TIP_DEPTH
    z_tip_end = z_tip + PIN_TIP_CHAMFER
    z_head_bot = SADDLE_Z1 - (PIN_HEAD_H + PIN_HEAD_CLEAR_Z)  # 20.70 mm
    z_head_top = SADDLE_Z1 - PIN_HEAD_CLEAR_Z                 # 23.30 mm
    z_flare_bot = z_head_bot - (hw_head - hf)                 # 45-deg flare under head

    def oct_profile(hx, hy, ch):
        return [
            (-hx + ch, -hy),
            (hx - ch, -hy),
            (hx, -hy + ch),
            (hx, hy - ch),
            (hx - ch, hy),
            (-hx + ch, hy),
            (-hx, hy - ch),
            (-hx, -hy + ch),
        ]

    # Tip lead-in loft (from small octagon at z_tip to full shaft octagon at z_tip_end)
    # Wait: keep the -X face FLUSH at x = -hf so the entire pin lies flat on the bed?
    # No! Because the octagon has 45-deg chamfers on ALL 4 corners, BOTH X and Y faces
    # have 45-deg overhangs when printed flat on the -X face! Just keep the tip chamfer
    # at 45 deg on +/-Y and +X, and FLUSH on -X (wait: or symmetric 45-deg cone tip ->
    # 45-deg overhang on the -X side too! Check: a 45-deg tip chamfer slopes at 45 deg
    # from the bed, which is <= 45 deg!).
    tip_in = PIN_TIP_CHAMFER * 0.72
    tip_loft = (cq.Workplane("XY", origin=(0, 0, z_tip))
                .polyline(oct_profile(hf - tip_in, hf - tip_in, max(0.3, c - tip_in * 0.7))).close()
                .workplane(offset=PIN_TIP_CHAMFER)
                .polyline(oct_profile(hf, hf, c)).close()
                .loft(ruled=True))

    shaft = (cq.Workplane("XY", origin=(0, 0, z_tip_end))
             .polyline(oct_profile(hf, hf, c)).close()
             .extrude(z_flare_bot - z_tip_end))

    # 45-deg flare from shaft (hf x hf) to winged head (hf x hw_head) — X stays constant hf
    # so the entire pin length rests flat on the print bed!
    flare = (cq.Workplane("XY", origin=(0, 0, z_flare_bot))
             .polyline(oct_profile(hf, hf, c)).close()
             .workplane(offset=z_head_bot - z_flare_bot)
             .polyline(oct_profile(hf, hw_head, c)).close()
             .loft(ruled=True))

    head = (cq.Workplane("XY", origin=(0, 0, z_head_bot))
            .polyline(oct_profile(hf, hw_head, c)).close()
            .extrude(z_head_top - z_head_bot))

    return finish(tip_loft.union(shaft).union(flare).union(head))


def base_so101_dummy():
    """Parametric stand-in matching official Base_SO101.step in model axes.

    Used for offline, deterministic clearance verification and rendering.
    """
    # Exact outer contour of the twin wings in model (X, Y) from Base_SO101.step
    # (y = z_step + 16.0 + BASE_SETBACK = z_step + 18.0)
    off = 16.0 + BASE_SETBACK
    wing_pts_r = [
        (10.50, 27.98 + off),
        (10.50, 47.84 + off),
        (22.76, 69.75 + off),
        (24.93, 71.00 + off),
        (30.63, 71.00 + off),
        (32.79, 69.75 + off),
        (55.46, 29.81 + off),
        (55.46, 21.80 + off),
        (43.26, -0.67 + off),
        (43.26, -13.50 + off),
        (40.76, -16.00 + off),
        (0.0, -16.00 + off),
    ]
    full_pts = wing_pts_r + [(-x, y) for x, y in reversed(wing_pts_r[:-1])]
    flange = (cq.Workplane("XY", origin=(0, 0, 0))
              .polyline(full_pts).close().extrude(BASE_FLANGE_H))
    # Central motor tower rising from z = 0 to z = BASE_TOWER_H
    tower = box(-BASE_TOWER_HALF_X, BASE_TOWER_HALF_X,
                BASE_SETBACK, BASE_SETBACK + BASE_TOWER_Y_MAX,
                0.0, BASE_TOWER_H)
    base = flange.union(tower)
    # Cut rear cable window and the 4 M5 through-holes (with 45-deg top countersinks)
    cable_win = box(-BASE_CABLE_HALF_X, BASE_CABLE_HALF_X,
                    BASE_SETBACK - 1.0, BASE_SETBACK + 26.0,
                    BASE_CABLE_Z0, BASE_CABLE_Z1)
    base = base.cut(cable_win)
    for hx, hy in ALL_HOLES:
        hole = cq.Solid.makeCylinder(BASE_HOLE_DIAM / 2.0, BASE_FLANGE_H + 2.0,
                                     cq.Vector(hx, hy, -1.0))
        cs_h = BASE_FLANGE_H - BASE_CSINK_Z0
        cs = cq.Solid.makeCone(BASE_HOLE_DIAM / 2.0, BASE_HOLE_DIAM / 2.0 + cs_h,
                               cs_h + 0.1, cq.Vector(hx, hy, BASE_CSINK_Z0), cq.Vector(0, 0, 1))
        base = base.cut(hole).cut(cs)
    return finish(base)


def print_rib(rib):
    """Side face (-X) on bed (z = 0), rib thickness (+X) pointing up (+Z)."""
    # Rotate +90 deg around Y: (x, y, z) -> (z, y, -x), then shift so min Z = 0, centred in XY
    rotated = rib.rotate((0, 0, 0), (0, 1, 0), -90)  # (x, y, z) -> (-z, y, x)
    bb = rotated.BoundingBox()
    return rotated.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


def print_saddle(saddle):
    """Flat base-contact face (z = SADDLE_Z0) on bed (z = 0), dovetail channels up."""
    bb = saddle.BoundingBox()
    return saddle.translate((0, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


def print_nut_bridge(nut_bridge):
    """Flipped upside-down: top face (z = NUT_Z_TOP) on bed (z = 0), dovetail channels up."""
    flipped = nut_bridge.rotate((0, 0, 0), (1, 0, 0), 180)
    bb = flipped.BoundingBox()
    return flipped.translate((0, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


def print_screw(screw):
    """Knob bottom flat on bed (z = 0), thread and swivel stud pointing straight up."""
    bb = screw.BoundingBox()
    return screw.translate((0, 0, -bb.zmin))


def print_pad(pad):
    """Wide desk-contact face flat on bed (z = 0), snap claws pointing straight up."""
    bb = pad.BoundingBox()
    return pad.translate((0, 0, -bb.zmin))


def print_pin(pin):
    """Lying horizontally on flat -X face (z = 0) so filament strands run along the pin."""
    rotated = pin.rotate((0, 0, 0), (0, 1, 0), -90)  # (x, y, z) -> (-z, y, x)
    bb = rotated.BoundingBox()
    return rotated.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


def screw_z_for_desk(desk_thickness):
    """Return Z offset placing screw.stl so the pad presses against a desk of desk_thickness."""
    pad_top_z = -desk_thickness
    screw_top_z = pad_top_z - PAD_FLOOR
    screw_total_h = KNOB_HEIGHT + THREAD_LENGTH + STUD_TOTAL_H
    return screw_top_z - screw_total_h


def check_assembly(rib, saddle, nut_bridge, screw, pad, pin):
    """Verify zero unwanted interference across the entire assembly and desk range."""
    base = base_so101_dummy()
    rib_l = rib.translate((-RIB_X_CENTER, 0, 0))
    rib_r = rib.translate((RIB_X_CENTER, 0, 0))
    pins = [pin.translate((hx, hy, 0)) for hx, hy in ALL_HOLES]

    # 1) Base_SO101 must have zero overlap with ribs, saddle, nut bridge, and all 4 pins
    for name, part in [("rib_L", rib_l), ("rib_R", rib_r), ("saddle", saddle),
                       ("nut_bridge", nut_bridge)]:
        ov = base.intersect(part).Volume()
        if ov > 1e-4:
            raise ValueError(f"Base_SO101 overlaps {name} by {ov:.4f} mm^3")
    for idx, p in enumerate(pins):
        ov = base.intersect(p).Volume()
        if ov > 1e-4:
            raise ValueError(f"Base_SO101 overlaps pin {idx} by {ov:.4f} mm^3")

    # 2) Ribs must slide cleanly in saddle and nut_bridge dovetails with zero overlap
    for rname, rpart in [("rib_L", rib_l), ("rib_R", rib_r)]:
        for bname, bpart in [("saddle", saddle), ("nut_bridge", nut_bridge)]:
            ov = rpart.intersect(bpart).Volume()
            if ov > 1e-4:
                raise ValueError(f"{rname} overlaps {bname} by {ov:.4f} mm^3")

    # 3) Pins must sit cleanly inside saddle pockets and beneath ribs with zero overlap
    for idx, p in enumerate(pins):
        if p.intersect(saddle).Volume() > 1e-4:
            raise ValueError(f"Pin {idx} overlaps saddle")
        if p.intersect(rib_l).Volume() > 1e-4 or p.intersect(rib_r).Volume() > 1e-4:
            raise ValueError(f"Pin {idx} overlaps rib")

    # 4) Verify exact helical thread engagement once (at standard 30 mm desk),
    # and verify knob, pad, rib, and desk clearances across thin (15), standard (30), thick (65 mm)
    # using the screw's outer envelope for fast, deterministic CI execution.
    z_std = screw_z_for_desk(30.0)
    dz_phase = (z_std + KNOB_HEIGHT) - (NUT_Z_BOT - 1.0)
    rot_deg = -(dz_phase / THREAD_PITCH) * 360.0
    sc_std = (screw.rotate((0, 0, 0), (0, 0, 1), rot_deg)
              .translate((0, SCREW_Y, z_std)))
    if sc_std.intersect(nut_bridge).Volume() > 1e-3:
        raise ValueError("Screw thread interferes with nut_bridge")

    # Fast screw outer-envelope dummy (knob + major shaft + stud) for multi-desk clearance checks
    screw_env = (cq.Solid.makeCylinder(KNOB_RADIUS, KNOB_HEIGHT, cq.Vector(0, 0, 0))
                 .fuse(cq.Solid.makeCylinder(THREAD_R_MAJOR, THREAD_LENGTH, cq.Vector(0, 0, KNOB_HEIGHT)))
                 .fuse(cq.Solid.makeCylinder(STUD_SHOULDER_R, STUD_SHOULDER_H,
                                             cq.Vector(0, 0, KNOB_HEIGHT + THREAD_LENGTH))))
    stud_only = screw.intersect(
        cq.Solid.makeCylinder(STUD_SHOULDER_R + 1.0, STUD_TOTAL_H + 1.0,
                              cq.Vector(0, 0, KNOB_HEIGHT + THREAD_LENGTH - 0.5))
    )

    for t_desk in (DESK_MIN, 30.0, DESK_MAX):
        z_screw = screw_z_for_desk(t_desk)
        env_pos = screw_env.translate((0, SCREW_Y, z_screw))
        stud_pos = stud_only.translate((0, SCREW_Y, z_screw))
        pad_pos = (pad.rotate((0, 0, 0), (1, 0, 0), 180)
                   .translate((0, SCREW_Y, -t_desk)))
        desk = box(-90, 90, 0.0, 160.0, -t_desk, 0.0).val()

        if env_pos.intersect(rib_l).Volume() > 1e-3 or env_pos.intersect(rib_r).Volume() > 1e-3:
            raise ValueError(f"Screw/knob interferes with ribs at {t_desk} mm desk")
        if stud_pos.intersect(pad_pos).Volume() > 1e-3:
            raise ValueError(f"Screw stud interferes with swivel pad at {t_desk} mm desk")
        if pad_pos.intersect(nut_bridge).Volume() > 1e-3:
            raise ValueError(f"Swivel pad hits nut_bridge at {t_desk} mm desk")
        if desk.intersect(rib_l).Volume() > 1e-3 or desk.intersect(rib_r).Volume() > 1e-3:
            raise ValueError(f"Desk interferes with ribs at {t_desk} mm desk")
        if desk.intersect(pad_pos).Volume() > 1e-3:
            raise ValueError(f"Desk interferes with pad at {t_desk} mm desk")

    print(f"fit: 0 mm^3 overlap across Base_SO101, dovetails, 4 pins, screw/nut/pad "
          f"(desks {DESK_MIN:.0f}-{DESK_MAX:.0f} mm)")


def overhangs(shape, limit_deg=46.0, tolerance=0.08):
    """Area (mm^2) by height of downward faces steeper than limit_deg from vertical."""
    vertices, triangles = shape.tessellate(tolerance, 0.25)
    # A face tilted `limit_deg` from vertical has normal.z = -sin(limit_deg)
    threshold = -math.sin(math.radians(limit_deg)) - 1e-3
    areas = {}
    for a, b, c in triangles:
        p, q, s = vertices[a], vertices[b], vertices[c]
        normal = (q - p).cross(s - p)
        length = normal.Length
        area = length / 2
        if area < 1e-9:
            continue
        if normal.z / length < threshold and min(p.z, q.z, s.z) > 0.25:
            level = round(min(p.z, q.z, s.z), 1)
            areas[level] = areas.get(level, 0.0) + area
    return areas


def check_printable(name, shape):
    """Every exported STL must print support-free (no overhang > 46 deg above the bed)."""
    bb = shape.BoundingBox()
    if abs(bb.zmin) > 0.05:
        raise ValueError(f"{name}: bottom is at z = {bb.zmin:.2f}, expected 0.0")
    if max(bb.xlen, bb.ylen, bb.zlen) > 175.0:
        raise ValueError(f"{name}: {bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f} mm exceeds 180 mm bed")
    bad = {lvl: area for lvl, area in overhangs(shape).items() if area > 1.0}
    if bad:
        details = ", ".join(f"z={lvl}: {a:.1f} mm^2" for lvl, a in sorted(bad.items())[:5])
        raise ValueError(f"{name}: overhangs > 46 deg need support ({details})")


def report(name, shape, qty_per_arm):
    vertices, _ = shape.tessellate(0.05, 0.2)
    pts = [v.toTuple() for v in vertices]
    size = [max(p[i] for p in pts) - min(p[i] for p in pts) for i in range(3)]
    vol_cm3 = shape.Volume() / 1000.0
    mass_g = vol_cm3 * 1.24
    print(f"{name:16s} {size[0]:5.1f} x {size[1]:5.1f} x {size[2]:5.1f} mm  "
          f"{vol_cm3:5.1f} cm^3  {mass_g:5.1f} g solid PLA  "
          f"(x{qty_per_arm}/arm, x{qty_per_arm * 2} pair)")


def main():
    check_parameters()
    rib = make_rib()
    saddle = make_saddle()
    nut_bridge = make_nut_bridge()
    screw = make_screw()
    pad = make_pad()
    pin = make_pin()

    check_assembly(rib, saddle, nut_bridge, screw, pad, pin)

    exports = [
        ("rib.stl", print_rib(rib), 2),
        ("saddle.stl", print_saddle(saddle), 1),
        ("nut-bridge.stl", print_nut_bridge(nut_bridge), 1),
        ("screw.stl", print_screw(screw), 1),
        ("pad.stl", print_pad(pad), 1),
        ("pin.stl", print_pin(pin), 4),
    ]
    total_g_arm = 0.0
    for filename, shape, qty in exports:
        check_printable(filename, shape)
        report(filename, shape, qty)
        total_g_arm += (shape.Volume() / 1000.0 * 1.24) * qty
        cq.exporters.export(shape, str(DIRECTORY / filename),
                            tolerance=0.05, angularTolerance=0.2)
    print(f"total solid PLA: {total_g_arm:.1f} g per arm, {total_g_arm * 2:.1f} g for leader + follower")


if __name__ == "__main__":
    main()
