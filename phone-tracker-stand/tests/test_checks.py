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
                 ("roller in ring", check.roller_fixed(), g.ring(), (0, 0, 1)),
                 ("motor in ring", check.roller_rotor(), g.ring(), (3, 0, 0)),
                 ("servo", check.servo(), g.yoke(), (0, 2, 0)))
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


class Sweep(unittest.TestCase):
    def test_gap(self):
        first = np.array([[0.0, 0.0], [10.0, 0.0], [50.0, 50.0]])
        second = np.array([[13.0, 4.0], [-9.0, 0.0]])
        self.assertAlmostEqual(check.gap(first, second), 5.0)

    def test_swept_projection_uses_the_radius(self):
        self.assertEqual(check.swept(np.array([[3.0, 4.0, 7.0]]), 2).tolist(), [[5.0, 7.0]])


class Cable(unittest.TestCase):
    def test_neutral_is_straight(self):
        straight = 50.0 - (g.NECK + check.CABLE_RADIUS)
        self.assertAlmostEqual(check.taut_length(0), math.hypot(straight, 26.0), places=6)

    def test_longest_at_both_ends_and_symmetric(self):
        lengths = [check.taut_length(a) for a in range(0, 181, 10)]
        self.assertEqual(lengths, sorted(lengths))
        self.assertAlmostEqual(check.taut_length(180), check.taut_length(-180), places=6)


class Parameters(unittest.TestCase):
    def test_accepted_as_committed(self):
        g.check_parameters()

    def test_rejects_values_that_do_not_fit(self):
        for name, value in (("PHONE_LENGTH", 190.0), ("PHONE_WIDTHS", (58.0, 96.0)),
                            ("RING_BORE", 41.5), ("PIVOT_SCREW", 16.0), ("NUT_FLOOR", 7.0)):
            with self.subTest(name), mock.patch.object(g, name, value):
                self.assertRaises(ValueError, g.check_parameters)


if __name__ == "__main__":
    unittest.main()
