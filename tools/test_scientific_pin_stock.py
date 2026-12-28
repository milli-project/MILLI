"""The two S18 free pivots must respect their stepped cylindrical envelopes."""

import unittest

import numpy as np

from tools.probe_scientific_kelvin_pin import HEADS, impulse


class PinStock(unittest.TestCase):
    def test_each_free_pin_has_its_own_solid_inertia(self):
        for key in HEADS:
            with self.subTest(head=key):
                row = impulse(key)
                self.assertLess(row["axial_bound_ratio"], 1)
                np.testing.assert_allclose(row["compiled_kg_m2"], row["uniform_kg_m2"], rtol=1e-9)
                np.testing.assert_allclose(row["speed_rad_s"], row["reference_rad_s"], rtol=1e-9)
