"""S22 must preserve the reference stock in its free-body response."""

import unittest

import numpy as np

from engine.milli_scientific.workcells.expanded.tensile import stock_inertia
from tools.probe_scientific_coupon import impulse


class TensileStock(unittest.TestCase):
    def test_constant_width_limit(self):
        profile = np.array([[15.0, 2.5], [55.0, 2.5]])
        dims = np.array([5.0, 4.0, 110.0]) * 0.001
        expected = 0.0047 * (dims @ dims - dims**2) / 12
        np.testing.assert_allclose(stock_inertia(profile, 4.7), expected, rtol=1e-11, atol=0)

    def test_dogbone_matches_surface_integral(self):
        data = impulse()
        for key in ("inertia_relative_error", "speed_relative_error"):
            np.testing.assert_allclose(data[key], 0, atol=1e-10)
