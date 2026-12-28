"""S28 transverse and axial inertias must match the physical occluder."""

import unittest

from tools.probe_scientific_photogate import CASES, free_swing


class BobInertia(unittest.TestCase):
    def test_chamfered_solid(self):
        for values in CASES:
            with self.subTest(values=values):
                row = free_swing(*values)
                self.assertLess(row["max_relative_error"], 1e-6)
                self.assertLess(abs(row["error_us"]), 10.0)
