"""M3 render geometry against the actual support. No Blender worker required."""

import os
import unittest
from contextlib import closing
from unittest.mock import patch

import numpy as np

import milli_sim
from engine.fastener.appearance import lamp_target, plate_depth, plate_inserts


def _centres(boxes, fixture=(0, 0), feed=(0, 0), reference=True):
    return {(382 + i * 25, -54 + j * 25): radius
            for i, j, _, radius in plate_inserts(boxes, fixture, feed, reference)}


def _column(x, y, half=(19., 7.), yaw=0.):
    t = np.eye(4)
    c, s = np.cos(yaw), np.sin(yaw)
    t[:2, :2] = [[c, -s], [s, c]]
    t[:2, 3] = x, y
    return [{"name": "rack_column", "transform": t.tolist(), "size": [*half, 17.25]}]


class FastenerAppearance(unittest.TestCase):
    def test_original_profiles_keep_nominal_mask(self):
        old = _centres([], reference=False)
        self.assertEqual(len(old), 13 * 9 - 2)
        self.assertNotIn((332, -29), old)
        self.assertNotIn((357, -29), old)
        self.assertEqual(old, _centres(_column(432, -104), reference=False))

    def test_moved_column(self):
        current = _centres(_column(314.77, -75.71))
        self.assertIn((332, -29), current)
        self.assertIn((357, -29), current)
        self.assertNotIn((307, -79), current)
        self.assertNotIn((332, -79), current)

    def test_rim_intersection_and_yaw(self):
        # The centre is outside, only the rim touches the near face or corner.
        self.assertNotIn((382, -54), _centres(_column(382, -44)))
        self.assertIn((382, -54), _centres(_column(382, -43)))
        self.assertIn((382, -54), _centres(_column(404, -44)))
        self.assertNotIn((382, -54), _centres(_column(403, -45)))
        self.assertIn((382, -54), _centres(_column(382, -34)))
        self.assertNotIn((382, -54), _centres(_column(382, -34, yaw=np.pi / 2)))
        # Corner bolts have a 5.43 mm rim rather than the inserts' 3.28 mm.
        self.assertNotIn((232, -154), _centres(_column(232, -142)))

    def test_reference_requires_a_unique_support(self):
        for boxes in ([], _column(0, 0) * 2):
            with self.assertRaises(ValueError):
                _centres(boxes)

    def test_lighting_is_fixed_only_for_reference(self):
        with milli_sim.session():
            for name in ("legacy", "light", "material", "realistic", "fast", "cinematic", "reference"):
                with self.subTest(profile=name), patch.dict(os.environ, MILLI_VISUAL_PROFILE=name):
                    for pos in ((371., -157., 40.), (459., -60., 40.)):
                        expected = (382., -54., 40.) if name == "reference" else pos
                        self.assertEqual(lamp_target(pos), expected)

    def test_plate_covers_extreme_layouts_including_the_column(self):
        self.assertEqual(plate_depth(False), 239.)
        for lo, hi, radius in [(-157, -60, 25), (-62, 55, 11), (-123, 50, 7)]:
            self.assertGreater(plate_depth(True) / 2, max(abs(lo + 54), abs(hi + 54)) + radius)

    def test_random_support_against_independent_mujoco_geometry(self):
        with milli_sim.session():
            from fastener.capture import objects
            from milli_layouts import task

            with closing(task(4).open("proprio", "joint", horizon=1, hz=20)) as env:
                for seed in range(30):
                    with self.subTest(seed=seed):
                        env.reset(seed=seed)
                        m, d = env.native.a.m, env.native.a.d
                        support = d.geom("rack_column")
                        np.testing.assert_allclose(support.xmat.reshape(3, 3), np.eye(3))
                        centre = support.xpos[:2] * 1000
                        half = m.geom("rack_column").size[:2] * 1000
                        lo, hi = centre - half, centre + half
                        fixture = d.body("fixture").xpos[:2] * 1000
                        feed = d.body("feed").xpos[:2] * 1000
                        for y, radius in ((centre[1], half[1]), (fixture[1], 25), (feed[1], 11)):
                            self.assertLess(abs(y + 54) + radius, plate_depth(True) / 2)
                        observed = _centres(objects(m)["key"]["boxes"], fixture, feed)
                        expected = {}
                        for x in range(232, 533, 25):
                            for y in range(-154, 47, 25):
                                p = np.array([x, y])
                                if np.max(abs(p - fixture)) < 30 or np.max(abs(p - feed)) < 16:
                                    continue
                                r = 5.43 if x in (232, 532) and y in (-154, 46) else 3.28
                                closest = np.clip(p, lo, hi)
                                if np.linalg.norm(closest - p) > r:
                                    expected[x, y] = r
                        self.assertEqual(observed, expected)


if __name__ == "__main__":
    unittest.main()
