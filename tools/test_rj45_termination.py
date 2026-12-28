"""Geometry checks for the eight insulated conductors in the moving plug."""
from collections import Counter
import unittest

import numpy as np

from engine.ethernet.termination import PAIRS, RADIUS, jacket, paths
from tools.check_rj45_termination import inspect, segment_lower


class WirePaths(unittest.TestCase):
    def test_pair_order_and_entry(self):
        self.assertEqual([pair for pair, *_ in PAIRS], [(0, 1), (2, 5), (3, 4), (6, 7)])
        xyz = paths()
        np.testing.assert_allclose(xyz[:, -1, 2], 1.02*(np.arange(8)-3.5))
        np.testing.assert_allclose(xyz[:, -1, 1], 2.16)
        self.assertTrue(np.all(np.diff(xyz[:, :, 0]) > 0))
        self.assertTrue(np.all(xyz[:, 0, 0] < -22.5))
        self.assertTrue(np.all(np.abs(xyz[:, :, 1])+RADIUS < 2.81))
        self.assertTrue(np.all(np.abs(xyz[:, :, 2])+RADIUS < 4.23))

    def test_all_conductors_separated_in_three_dimensions(self):
        result = inspect()
        self.assertEqual(len(result["clearances"]), 28)
        self.assertAlmostEqual(result["old_entry_overlap_mm"], .405)
        self.assertGreater(result["min_gap_bound_um"], 50.)
        self.assertLess(result["jacket_envelope_mm"], result["outer_radius_mm"])
        self.assertGreater(result["min_sampled_bend_radius_mm"], RADIUS)

    def test_subsegment_intersection_defeats_endpoint_only(self):
        a = np.array([[-1., 0., 0.], [1., 0., 0.]])
        b = np.array([[0., -1., 0.], [0., 1., 0.]])
        self.assertEqual(segment_lower(a, b), 0.)

    def test_each_joint_and_core_disk_is_manifold(self):
        for path in paths():
            vertices, faces = jacket(path)
            directed = Counter((a, b) for f in faces for a, b in zip(f, f[1:]+f[:1]))
            self.assertTrue(all(n == directed[b, a] == 1 for (a, b), n in directed.items()))
            self.assertEqual(len(vertices) - len(directed)//2 + len(faces), 2)
            rear, front = faces[-2:]
            for sign, face in ((-1., rear), (1., front)):
                p, q, r = vertices[face[:3]]
                self.assertGreater(sign*np.cross(q-p, r-p)[0], 0.)
