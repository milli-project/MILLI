"""Regression witnesses for the original M3 double seam and the paired interventions."""

import io
import unittest

import numpy as np

import milli_sim
from tools.study_guide_seam import compare, records


class GuideSeam(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with milli_sim.session():
            cls.report = compare()
        cls.rows = {row["step"]: row for row in cls.report["rows"]}

    def test_archived_state_and_energy_are_distinct_from_the_force_peak(self):
        self.assertEqual(set(self.rows), {1942, 1961, 1992, 1997, 2023})
        self.assertAlmostEqual(self.rows[2023]["archived_energy_uJ"], 5.095222, places=5)
        self.assertLess(self.rows[1992]["archived_energy_uJ"], 0)
        peak = self.rows[1992]["original"]
        self.assertEqual(peak["contacts"], 47)
        self.assertAlmostEqual(peak["normal_N"], 101.09837, places=3)
        self.assertAlmostEqual(peak["resultant_N"], 0.302235, places=4)
        self.assertGreater(self.rows[1997]["original"]["contact_power_W"], 0.049)

    def test_finite_shared_faces_have_opposed_normals(self):
        peak = self.rows[1992]["original"]
        matches = peak["cut_witnesses"]
        self.assertEqual(len(matches), 4)
        self.assertAlmostEqual(sum(row["normal_N"] for row in matches), peak["tangential_normal_N"])
        signs = []
        for row in matches:
            for face in ("wall_face", "tooth_face"):
                plane_um, boundary_um, alignment = row[face]
                self.assertLess(abs(plane_um), 0.001)
                self.assertLess(boundary_um, 0.03)
                self.assertGreater(abs(alignment), 0.998)
            signs.append(int(np.sign(row["tooth_face"][2])))
        self.assertEqual(sorted(signs), [-1, -1, 1, 1])

    def test_geometry_and_impedance_have_different_effects(self):
        self.assertAlmostEqual(self.report["edge_extension_um"], 300, places=3)
        for row in self.rows.values():
            original, softer = row["original"], row["impedance_only"]
            self.assertEqual(original["mixed_d0"], [0.995])
            self.assertEqual(softer["mixed_d0"], [0.9475])
            self.assertEqual(original["contacts"], softer["contacts"])
            self.assertGreater(softer["tangential_normal_N"], 0.001)
            self.assertLess(softer["tangential_normal_N"], original["tangential_normal_N"])
            self.assertEqual(row["geometry_only"]["tangential_normal_N"], 0)
            self.assertEqual(row["current"]["tangential_normal_N"], 0)
        peak = self.rows[1992]
        self.assertGreater(peak["geometry_only"]["normal_N"], 50)
        self.assertLess(peak["current"]["normal_N"], 6)
        self.assertLess(peak["original"]["cut_witnesses"][0]["normal_R"], 4)
        self.assertGreater(peak["impedance_only"]["cut_witnesses"][0]["normal_R"], 38)

    def test_different_archive_cannot_masquerade_as_the_failure(self):
        with self.assertRaisesRegex(ValueError, "full contact interval"):
            records(full=True)
        buffer = io.BytesIO()
        np.savez(buffer, **{f"11_3_{name}": np.zeros(4) for name in ("poses", "forces", "velocity")})
        buffer.seek(0)
        with self.assertRaisesRegex(ValueError, "archived original"):
            records(buffer)


if __name__ == "__main__":
    unittest.main()
