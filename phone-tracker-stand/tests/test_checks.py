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


class Overlap(unittest.TestCase):
    def test_shifted_devices_are_detected(self):
        cases = (("stack", check.stack(), g.base(), (0, 0, -2)),
                 ("roller in base", check.roller_fixed(), g.base(), (2, 0, 0)),
                 ("roller in race", check.roller_fixed(), g.race_lower(), (0, 0, 1)),
                 ("motor in turntable", check.roller_rotor(), g.turntable(), (3, 0, 0)),
                 ("servo", check.servo(), g.yoke(), (0, 2, 0)),
                 ("frame in saddle", check.raise_to_axis(g.frame()), g.yoke(), (0, 0, -1)))
        for name, device, part, shift in cases:
            with self.subTest(name):
                self.assertLess(check.overlap(device, part), 0.5)
                self.assertGreater(check.overlap(device.translate(shift), part), 1.0)

    def test_jaw_cannot_leave_the_rail_forward(self):
        pulled = g.jaw(1, 41.0).translate((0, -2, 0))
        self.assertGreater(check.overlap(pulled, g.frame()), 1.0)

    def test_jaw_drops_in_at_the_assembly_position(self):
        for step in range(0, 30, 5):
            lifted = g.jaw(1, g.APEX_ASSEMBLY).translate((0, -step, 0))
            self.assertLess(check.overlap(lifted, g.frame()), 0.5)


class Race(unittest.TestCase):
    def test_rollers_hold_the_turntable_in_every_direction(self):
        """Lifting, dropping or tilting the turntable presses rollers against both races."""
        rollers = check.rollers()
        table = g.turntable()
        fixed = g.race_lower().union(g.race_upper())
        for shift in ((0, 0, 0.5), (0, 0, -0.5), (0.5, 0, 0)):
            with self.subTest(shift):
                self.assertGreater(check.overlap(rollers, table.translate(shift)), 0.5)
                self.assertGreater(check.overlap(rollers.translate(shift), fixed), 0.5)
        self.assertGreater(check.overlap(rollers, table.rotate((0, 0, g.RACE_Z), (1, 0, g.RACE_Z), 1.0)), 0.5)


    def test_neighbouring_rollers_do_not_touch(self):
        solids = check.shape_of(check.rollers()).Solids()
        self.assertEqual(len(solids), g.ROLLER_COUNT)
        for first, second in zip(solids[:2], solids[1:3]):
            self.assertGreater(first.distance(second), 0.05)


class AssemblyOrder(unittest.TestCase):
    """Parts moved along their insertion path must not hit what is already in place."""

    def clear(self, part, others, direction, distances):
        for distance in distances:
            moved = part.translate(tuple(distance * d for d in direction))
            for other in others:
                self.assertLess(check.overlap(moved, other), 0.5, distance)

    def test_race_and_turntable(self):
        steps = (2, 6, 12, 20, 30)
        rollers = (check.roller_fixed(), check.roller_rotor())
        self.clear(g.race_lower(), rollers, (0, 0, 1), steps)
        self.clear(g.turntable(), (*rollers, g.race_lower()), (0, 0, 1), steps)
        self.clear(g.race_upper(), (*rollers, g.race_lower(), g.turntable()), (0, 0, 1), steps)

    def test_frame_drops_into_the_saddle(self):
        self.clear(check.raise_to_axis(g.frame()), (g.yoke(),), (0, 0, 1), (2, 6, 12, 20, 40))

    def test_core_slides_in_under_the_yoke(self):
        lean = math.radians(g.LEAN)
        self.clear(check.stack(), (g.base(), g.yoke(), g.turntable()),
                   (0, math.sin(lean), math.cos(lean)), (5, 15, 30, 45, 55))


class Structure(unittest.TestCase):
    def test_cantilever_matches_the_closed_form(self):
        load, length, depth, width = 2.0, 100.0, 10.0, 5.0
        moved, stress = check.solve_frame([(0, 0, 0), (length, 0, 0)],
                                          [(0, 1, depth, width, (0, 1, 0))], {0},
                                          {1: np.array([0, load, 0])})
        inertia = width * depth ** 3 / 12
        self.assertAlmostEqual(moved[1][1], load * length ** 3 / (3 * check.MODULUS * inertia))
        self.assertAlmostEqual(stress, 6 * load * length / (width * depth ** 2))


class Thread(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.screw = check.vertices(g.screw())

    def test_one_turn_direction_moves_both_jaws(self):
        for side in (-1, 1):
            self.assertGreater(check.thread_gap(self.screw, side, 41.3, check.screw_angle(41.3)), 0.15)

    def test_wrong_phase_is_detected(self):
        for side in (-1, 1):
            self.assertLess(check.thread_gap(self.screw, side, 41.3, check.screw_angle(42.8)), 0)


class RaceBolt(unittest.TestCase):
    def test_thread_fits_in_phase_only(self):
        self.assertGreater(check.bolt_thread_gap(), 0.15)
        self.assertLess(check.bolt_thread_gap(180), 0)


class Sweep(unittest.TestCase):
    def test_gap(self):
        first = np.array([[0.0, 0.0], [10.0, 0.0], [50.0, 50.0]])
        second = np.array([[13.0, 4.0], [-9.0, 0.0]])
        self.assertAlmostEqual(check.gap(first, second), 5.0)

    def test_swept_projection_uses_the_radius(self):
        self.assertEqual(check.swept(np.array([[3.0, 4.0, 7.0]]), 2).tolist(), [[5.0, 7.0]])


class Cable(unittest.TestCase):
    def test_neutral_is_straight(self):
        straight = g.POST_Y - g.YOKE_BACK - 2 * check.CABLE_RADIUS
        rise = g.NECK_WINDOW + 2 - check.POST_WINDOW
        self.assertAlmostEqual(check.taut_length(0), math.hypot(straight, rise), places=6)

    def test_longest_at_both_ends_and_symmetric(self):
        lengths = [check.taut_length(a) for a in range(0, 181, 10)]
        self.assertEqual(lengths, sorted(lengths))
        self.assertAlmostEqual(check.taut_length(180), check.taut_length(-180), places=6)


class Parameters(unittest.TestCase):
    def test_accepted_as_committed(self):
        g.check_parameters()

    def test_rejects_values_that_do_not_fit(self):
        for name, value in (("PHONE_LENGTH", 190.0), ("PHONE_WIDTHS", (58.0, 96.0)),
                            ("RING_BORE", 41.5), ("RIM_RADIUS", 31.0),
                            ("ROLLER_COUNT", 29), ("BOLT_LENGTH", 28.0),
                            ("PIVOT_SCREW", 16.0)):
            with self.subTest(name), mock.patch.object(g, name, value):
                self.assertRaises(ValueError, g.check_parameters)


if __name__ == "__main__":
    unittest.main()
