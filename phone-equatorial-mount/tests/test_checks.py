"""Negative controls: the checks must report faults that are put in on purpose.

Run with the Python of the typedsolid development environment; see README.md.
"""

import math
from dataclasses import replace
from pathlib import Path
import sys
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check  # noqa: E402
import generate as g  # noqa: E402
import assembly  # noqa: E402


LITE, RING = "rollercan-lite", "roller485"


class Overlap(unittest.TestCase):
    def test_shifted_devices_are_detected(self):
        lite = check.drive_parts(LITE)
        cases = (("motor in its box", lite["motor"], lite["carrier"], (0, -1, 0)),
                 ("motor against its corners", lite["motor"], lite["carrier"], (1, 0, 0)),
                 ("worm in its bearings", lite["worm"], lite["carrier"], (0, -1, 0)),
                 ("shaft in the V", g.spindle(LITE), g.polar_head(), (0, -0.5, 0)),
                 ("stack on its rail", check.stack(), g.core_rail(), (0, 2, 0)),
                 ("lip behind the rail", check.stack(), g.core_rail(), (0, -1, 0)),
                 ("cradle rails", g.jaw(1, 41.0), g.cradle(), (0, -2, 0)))
        for name, device, part, shift in cases:
            with self.subTest(name):
                self.assertLess(check.overlap(device, part), 0.5)
                self.assertGreater(check.overlap(device.translate(shift), part), 1.0)


class AssemblyOrder(unittest.TestCase):
    """typedsolid must reject faults in the order, the tools and the fasteners."""

    def failures(self, model):
        from typedsolid.cadquery import build
        report = build(model)
        return {c["rule"] for c in report.report["checks"] if c["status"] == "fail"}

    def test_control_model_passes_and_reports_a_bolt_that_is_too_short(self):
        model = assembly.MODELS["control"]()
        self.assertFalse(self.failures(model) & set(assembly.RULES))
        short = replace(model.fasteners[0], screw=replace(model.fasteners[0].screw, length_mm=16.0))
        self.assertIn("fastener_fit", self.failures(replace(model, fasteners=(short, *model.fasteners[1:]))))

    def test_cradle_screws_from_the_phone_side_would_not_be_reachable(self):
        """The reason why the joint screws enter from the wheel's side."""
        offset = g.JOINT_CIRCLE / math.sqrt(2)
        tool = g.cylinder("z", (offset, g.CRADLE_AXIS + offset, 0), 5, g.JOINT_Z - g.JOINT_HEAD)
        self.assertGreater(check.overlap(tool, g.cradle()), 100.0)


class Hinge(unittest.TestCase):
    def test_the_lock_slot_has_a_wall_all_around(self):
        """The bolt's head rests on the tower: a ring of 2 mm around the hole must be solid."""
        for latitude in (g.LATITUDES[0], 35.0, g.LATITUDES[1]):
            a = math.radians(latitude)
            y, z = g.LOCK_RADIUS * math.sin(a), g.HINGE_Z - g.LOCK_RADIUS * math.cos(a)
            # Without the slot itself, which runs along the arc.
            for turn in (a, a + math.pi):
                out = (math.sin(turn), -math.cos(turn))
                probe = g.cylinder("x", (g.TOWER[0] + 1, y + 6.2 * out[0], z + 6.2 * out[1]), 1.6, 7)
                self.assertGreater(check.overlap(probe, g.base()), 0.95 * math.pi * 0.8 ** 2 * 7, (latitude, turn))


class Mesh(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        vertices = g.shape_of(g.worm()).tessellate(0.1, 0.3)[0]
        cloud = np.array([v.toTuple() for v in vertices])
        cls.cloud = cloud[(np.abs(cloud[:, 0]) < g.WORM_HALF - 2) & (np.hypot(cloud[:, 1], cloud[:, 2]) > 2.9)]

    def test_wheel_follows_the_worm(self):
        for turn in (0, 100, 250):
            self.assertGreater(min(check.mesh(self.cloud, turn, -turn / g.TEETH)), 0.05)

    def test_wrong_direction_is_detected(self):
        self.assertLess(min(check.mesh(self.cloud, 90, 90 / g.TEETH)), 0)

    def test_wrong_hand_is_detected(self):
        with mock.patch.object(g, "WHEEL_TWIST", -g.WHEEL_TWIST):
            self.assertLess(min(check.mesh(self.cloud, 0, 0)), 0)

    def test_centre_distance_error_is_detected(self):
        """The range of the bushing covers an error that would jam the teeth."""
        self.assertLess(min(check.mesh(self.cloud, 0, 0, -0.4)[:2]), 0.02)
        self.assertGreater(g.CENTRE_RANGE, 0.4)

    def test_wheel_solid_has_the_checked_profile(self):
        vertices = g.shape_of(g.wheel()).tessellate(0.05, 0.2)[0]
        x, y, z = np.array([v.toTuple() for v in vertices]).T
        radius = np.hypot(x, y)
        flank = (radius > g.WHEEL_RADIUS - g.DEDENDUM + 0.1) & (radius < g.WHEEL_RADIUS + g.ADDENDUM - 0.1)
        pitch = 2 * math.pi / g.TEETH
        angle = np.arctan2(y, x) + math.pi / 2 - np.radians(g.WHEEL_TWIST * z)
        angle = np.abs((angle % pitch) - pitch / 2)
        half = np.array([g.tooth_half_angle(r) for r in radius])
        self.assertTrue(flank.any())
        self.assertLess(np.abs((angle - half) * radius)[flank].max(), 0.05)


class FineAdjustment(unittest.TestCase):
    def test_latitude_screw_tip_lies_on_the_lever(self):
        for latitude in (24.0, 30.0, 35.0, 46.0):
            (y, z), _ = g.latitude_screw(latitude)
            angle = math.radians(latitude)
            height = y * math.cos(angle) + (z - g.HINGE_Z) * math.sin(angle)
            reach = y * math.sin(angle) - (z - g.HINGE_Z) * math.cos(angle)
            self.assertAlmostEqual(height, 0, places=9)
            self.assertLess(reach, g.LEVER + 3)

    def test_lever_presses_on_the_screw(self):
        """The head must hit the screw when the latitude is lowered, not when it is raised."""
        (y, z), direction = g.latitude_screw(35.0)
        screw = check.adjuster_envelope((g.LATITUDE_SCREW_X, y, z), (0, *direction))
        self.assertGreater(check.overlap(screw, g.world(g.polar_head(), 32.0)), 1.0)
        self.assertLess(check.overlap(screw, g.world(g.polar_head(), 38.0)), 0.5)

    def test_base_turns_only_as_far_as_the_posts(self):
        pivot, axis = (0, g.AZIMUTH_PIVOT[0], 0), (0, g.AZIMUTH_PIVOT[0], 1)
        plate = g.azimuth_plate()
        self.assertGreater(check.overlap(g.base().rotate(pivot, axis, 7), plate), 1.0)
        self.assertGreater(check.overlap(g.base().translate((1, 0, 0)), plate), 1.0)


class Scales(unittest.TestCase):
    """The marks must stand at the index when the axis is at the marked angle."""

    def groove(self, part, probe):
        """True if the probe point is cut out of the part."""
        x, y, z = probe
        size = 0.15
        return check.overlap(part, g.box((x - size, x + size), (y - size, y + size),
                                         (z - size, z + size))) < 0.5 * (2 * size) ** 3

    def test_hour_scale_follows_the_hour_angle(self):
        depth = g.DIAL_RADIUS - g.MARK[1] / 2
        height = g.AXIAL_PLAY + 1.2
        angle = math.radians(g.POINTER_ANGLE)
        probe = (depth * math.cos(angle), depth * math.sin(angle), height)
        line = (36 * math.cos(angle), 36 * math.sin(angle), -g.MARK[1] / 2)
        self.assertTrue(self.groove(g.bearing_cap(LITE), line))
        for hour in (1, 3, 6, -2, -4):
            # An object that moves west turns the arm by minus the hour angle around z.
            turned = g.arm().rotate((0, 0, 0), (0, 0, 1), -15 * hour)
            self.assertTrue(self.groove(turned, probe), hour)
            self.assertFalse(self.groove(turned.rotate((0, 0, 0), (0, 0, 1), 7.5), probe), hour)

    def test_declination_scale_follows_the_declination(self):
        x = g.DEC_X - g.AXIAL_PLAY - 1.5
        radius = 21 - g.MARK[1] / 2
        cradle = g.cradle_place(g.cradle())
        for declination in (10, 60, 90, -20):
            turned = cradle.rotate((0, 0, g.DEC_Z), (1, 0, g.DEC_Z), -declination)
            self.assertTrue(self.groove(turned, (x, 0, g.DEC_Z + radius)), declination)
            off = turned.rotate((0, 0, g.DEC_Z), (1, 0, g.DEC_Z), -5)
            self.assertFalse(self.groove(off, (x, 0, g.DEC_Z + radius)))

    def test_azimuth_index_meets_the_degree_marks(self):
        pivot, axis = (0, g.AZIMUTH_PIVOT[0], 0), (0, g.AZIMUTH_PIVOT[0], 1)
        for degree in (-3, 0, 2):
            point = g.shape_of(g.box((-0.1, 0.1), (-113.4, -113.2), (-0.3, -0.1)).rotate(pivot, axis, degree))
            self.assertTrue(self.groove(g.azimuth_plate(), point.Center().toTuple()), degree)

    def test_length_marks_follow_the_end_stop(self):
        for length in (120, 150, 165):
            z = length / 2 - g.LEDGE_FOOT
            self.assertTrue(self.groove(g.cradle(), (12.5, g.SPINE[0] + 0.3, z)), length)
            self.assertFalse(self.groove(g.cradle(), (12.5, g.SPINE[0] + 0.3, z + 1.25)), length)


class Ports(unittest.TestCase):
    """The space of a port must be reported when something stands in it, and a route when it is too short."""

    def test_part_in_front_of_a_port_is_found(self):
        space = check.port_space(next(p for p in g.ports.PORTS if p.name == "USB-C"))
        b = g.shape_of(space).BoundingBox()
        wall = g.box((b.xmin + 5, b.xmin + 7), (b.ymin - 20, b.ymax + 20), (b.zmin - 20, b.zmax + 20))
        self.assertGreater(check.overlap(space, wall), 1.0)
        self.assertGreater(check.inside([check.points(wall)], space), 0)

    def test_every_side_of_the_drawings_is_covered(self):
        sides = {side: sum(p.side == side for p in g.ports.PORTS) for side in ("left", "right", "bottom", "top")}
        self.assertEqual(sides, {"left": 5, "right": 0, "bottom": 6, "top": 2})

    def test_cable_that_is_too_short_or_blocked_fails(self):
        import cables
        empty = np.array([[500.0, 500.0, 500.0]])
        ends = ((0, 0, 0), (-1, 0, 0), (-25, 0, 60), (0, 1, 0))
        self.assertTrue(cables.good(cables.route(*ends, empty, 3.5, 110.0)[1]))
        self.assertFalse(cables.good(cables.route(*ends, empty, 3.5, 66.0)[1]))
        y, z = np.meshgrid(np.arange(-90, 90, 1.5), np.arange(-90, 150, 1.5))
        wall = np.stack([np.full(y.size, -12.0), y.ravel(), z.ravel()], axis=1)
        self.assertFalse(cables.good(cables.route(*ends, wall, 3.5, 110.0)[1]))


class Loads(unittest.TestCase):
    def test_torque_constant_and_friction(self):
        self.assertAlmostEqual(check.TORQUE_PER_AMPERE, 0.0413, places=3)
        # No overhang: the whole force on the flat cap.
        self.assertAlmostEqual(check.bearing_friction(10.0, 0.0, 60.0, 0.0), 0.30 * 0.015 * 10.0)
        self.assertGreater(check.bearing_friction(10.0, 60.0, 60.0, 0.0), 3 * 0.30 * 0.015 * 10.0)


class Structure(unittest.TestCase):
    def test_cantilever_matches_the_closed_form(self):
        load, length, depth, width = 2.0, 100.0, 10.0, 5.0
        moved, turned, stress = check.solve_frame([(0, 0, 0), (length, 0, 0)],
                                                  [(0, 1, depth, width, (0, 1, 0))], {0},
                                                  {1: np.array([0, load, 0])})
        inertia = width * depth ** 3 / 12
        self.assertAlmostEqual(moved[1][1], load * length ** 3 / (3 * check.MODULUS * inertia))
        self.assertAlmostEqual(turned[1][2], load * length ** 2 / (2 * check.MODULUS * inertia))
        self.assertAlmostEqual(stress, 6 * load * length / (width * depth ** 2))


class Frames(unittest.TestCase):
    def test_pole_and_equator_in_the_world(self):
        for latitude in (24.0, 35.0, 46.0):
            origin = np.array(g.shape_of(g.world(g.box((-1, 1), (-1, 1), (-1, 1)), latitude)).Center().toTuple())
            pole = g.world(g.box((-1, 1), (-1, 1), (99, 101)), latitude)
            south = g.world(g.box((-1, 1), (-101, -99), (-1, 1)), latitude)
            rise = [np.array(g.shape_of(s).Center().toTuple()) - origin for s in (pole, south)]
            self.assertAlmostEqual(math.degrees(math.atan2(rise[0][2], rise[0][1])), latitude, places=6)
            self.assertAlmostEqual(math.degrees(math.atan2(rise[1][2], -rise[1][1])), 90 - latitude, places=6)

    def test_ground_clearance_uses_the_same_world(self):
        cloud = np.array([[80.0, 10.0, 5.0], [-30.0, 60.0, 40.0]])
        part = check.compound([g.box((79.9, 80.1), (9.9, 10.1), (4.9, 5.1)),
                               g.box((-30.1, -29.9), (59.9, 60.1), (39.9, 40.1))])
        turned = part.rotate((0, 0, 0), (0, 0, 1), -40)
        expected = g.shape_of(g.world(turned, 30.0)).BoundingBox().zmin
        self.assertAlmostEqual(check.lowest(cloud, 30.0, 40.0), expected, delta=0.3)


class Parameters(unittest.TestCase):
    def test_accepted_as_committed(self):
        g.check_parameters()

    def test_rejects_values_that_do_not_fit(self):
        for name, value in (("PHONE_LENGTHS", (120.0, 185.0)), ("PHONE_WIDTHS", (58.0, 96.0)),
                            ("MOTOR_THREAD_DEPTH", 2.0),
                            ("ADJUSTER_LENGTH", 30.0), ("AZIMUTH_RANGE", 6.0), ("WIRES", 10.5), ("DEC_X", 28.0)):
            with self.subTest(name), mock.patch.object(g, name, value):
                if name == "DEC_X":
                    with mock.patch.object(g, "JOINT_Z", value - g.PHONE_X):
                        self.assertRaises(ValueError, g.check_parameters)
                else:
                    self.assertRaises(ValueError, g.check_parameters)


if __name__ == "__main__":
    unittest.main()
