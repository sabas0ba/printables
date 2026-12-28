"""Negative controls: the assembly checks must report faults that are put in on purpose."""

import math
from pathlib import Path
import sys
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check  # noqa: E402
import generate as g  # noqa: E402


LITE, RING = "rollercan-lite", "roller485"


class Overlap(unittest.TestCase):
    def test_shifted_devices_are_detected(self):
        cases = (("motor in block", check.motor(LITE), g.polar_head(), (0, 0, 1)),
                 ("motor against corners", check.motor(LITE), g.polar_head(), (1, 0, 0)),
                 ("worm tail", check.drive_worm(LITE), g.polar_head(), (0, 1, 0)),
                 ("stack", check.stack(), g.base(), (0, 0, -2)),
                 ("cradle rails", g.jaw(1, 41.0), g.cradle(), (0, -2, 0)))
        for name, device, part, shift in cases:
            with self.subTest(name):
                self.assertLess(check.overlap(device, part), 0.5)
                self.assertGreater(check.overlap(device.translate(shift), part), 1.0)


class AssemblyOrder(unittest.TestCase):
    """Parts moved along their insertion path must not hit what is already in place."""

    def clear(self, part, others, direction, distances):
        for distance in distances:
            moved = part.translate(tuple(distance * d for d in direction))
            for other in others:
                self.assertLess(check.overlap(moved, other), 0.5, distance)

    def test_worm_and_motor_slide_in_from_the_side(self):
        for name, body in ((LITE, g.polar_head()), (RING, g.dec_head())):
            with self.subTest(name):
                self.clear(check.drive_worm(name), (body,), (-1, 0, 0), (3, 10, 25, 45, 70))
                self.clear(check.motor(name), (body,), (-1, 0, 0), (3, 10, 20))

    def test_spindle_slides_in_from_the_wheel_side(self):
        for body in (g.polar_head(), g.dec_head()):
            self.clear(g.spindle(), (body,), (0, 0, -1), (3, 15, 30, 50))

    def test_core_slides_into_the_holder(self):
        lean = math.radians(g.LEAN)
        self.clear(check.stack(), (g.base(),), (0, math.sin(lean), math.cos(lean)), (5, 20, 40))


class Mesh(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        vertices = g.shape_of(g.worm(LITE)).tessellate(0.1, 0.3)[0]
        cloud = np.array([v.toTuple() for v in vertices])
        cls.cloud = cloud[np.abs(cloud[:, 0]) < g.WORM_HALF - 0.2]

    def test_wheel_follows_the_worm(self):
        for turn in (0, 100, 250):
            self.assertGreater(min(check.mesh(self.cloud, turn, -turn / g.TEETH)), 0.05)

    def test_wrong_direction_is_detected(self):
        self.assertLess(min(check.mesh(self.cloud, 90, 90 / g.TEETH)), 0)

    def test_wrong_hand_is_detected(self):
        with mock.patch.object(g, "WHEEL_TWIST", -g.WHEEL_TWIST):
            self.assertLess(min(check.mesh(self.cloud, 0, 0)), 0)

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
        line = (34 * math.cos(angle), 34 * math.sin(angle), -0.4 - g.MARK[1] / 2)
        self.assertTrue(self.groove(g.hour_pointer(), line))
        for hour in (1, 3, 6, -3, -5):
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
                            ("ADJUSTER_LENGTH", 30.0), ("AZIMUTH_RANGE", 6.0), ("WIRES", 5.5), ("DEC_X", 50.0)):
            with self.subTest(name), mock.patch.object(g, name, value):
                if name == "DEC_X":
                    with mock.patch.object(g, "JOINT_Z", value - g.PHONE_X):
                        self.assertRaises(ValueError, g.check_parameters)
                else:
                    self.assertRaises(ValueError, g.check_parameters)


if __name__ == "__main__":
    unittest.main()
