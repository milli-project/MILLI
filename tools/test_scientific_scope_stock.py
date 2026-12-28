"""Installed microscope extensions use their adjoining stock, with drive inertia separate."""

import unittest

import numpy as np

from tools.probe_scientific_scope_drive import CELLS, survey


class MicroscopeStock(unittest.TestCase):
    def test_stock_and_bearing(self):
        for cell in CELLS:
            for name, wheel in survey(cell).items():
                with self.subTest(cell=cell, wheel=name):
                    g = wheel["solid"]
                    self.assertAlmostEqual(g["mass_g"], 53)
                    self.assertLess(g["z_variance_mm2"], g["variance_bound_mm2"])
                    self.assertAlmostEqual(g["z_com_mm"], g["uniform_z_mm"])
                    np.testing.assert_allclose(g["axial_kg_m2"], g["uniform_kg_m2"], rtol=1e-9)
                    self.assertEqual(g["armature_kg_m2"], 1.1e-5)
                    expected = g["uniform_kg_m2"] + g["armature_kg_m2"]
                    for result in wheel["couple"]:
                        np.testing.assert_allclose(result["inferred_kg_m2"], expected, rtol=1e-9)
