"""Regression checks for the oscilloscope trigger and incline controller."""

import unittest

from .compensation import trigger_phase
from .incline import observed_slip


class SensorClocks(unittest.TestCase):
    def test_scope_edges_after_accumulating_float_seconds(self):
        time_s = 0.0
        for n in range(1, 30_000):
            time_s += 0.0005
            self.assertEqual(trigger_phase(time_s, 0.0005), (n // 2, (n % 2) / 2))

    def test_incline_uses_elapsed_observation_time(self):
        for n in (0, 1, 2, 3):
            self.assertFalse(observed_slip(n, 50))
        self.assertTrue(observed_slip(4, 50))
        self.assertFalse(observed_slip(5, 100))
        self.assertTrue(observed_slip(6, 100))
