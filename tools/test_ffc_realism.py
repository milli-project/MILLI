"""Verify FFC optics against contact solids and challenge the latch on a linear stage."""
import os
import unittest
from unittest.mock import patch

import numpy as np
import milli_sim
from tools.check_ffc_realism import probe


class FlexLock(unittest.TestCase):
    def test_socket_head_is_closed_and_scale_is_supported(self):
        from collections import Counter
        from engine.flexlock.fastening import graduations, socket_head
        verts, faces = socket_head(2.75, 3.)
        edges = Counter((a, b) for face in faces for a, b in zip(face, face[1:]+face[:1]))
        self.assertTrue(all(n == 1 and edges[b, a] == 1 for (a, b), n in edges.items()))
        v = np.array(verts)
        self.assertAlmostEqual(np.linalg.norm(v[:, :2], axis=1).max(), 2.75)
        self.assertEqual((v[:, 2].min(), v[:, 2].max()), (0., 3.))
        self.assertTrue(np.allclose(v[faces[-1], 2], 2.15))
        for root in (-62., -40., -24.):
            ticks = list(graduations(root))
            self.assertGreater(len(ticks), 0)
            self.assertGreater(min(x for i, x in ticks), -82.8)

    def test_spring_inventory_and_capsule_extent(self):
        with milli_sim.session():
            from flexlock.bench import Survey, design
            from flexlock.solids import solids
            for variant in ("nominal", "missing"):
                pallet = Survey(design(variant=variant))
                surfaces = solids(pallet)
                pins = [s for s in surfaces if s["part"].startswith("spring")]
                active = [i for i in range(12) if i != pallet.c.missing]
                self.assertEqual([p["n"] for p in pins], [f"crown{i:02}" for i in active])
                self.assertEqual(len([s for s in surfaces if s["n"].startswith("tail")]), 12)
                for pin in pins:
                    self.assertEqual(pin["kind"], "capsule")
                    axis = np.abs(np.array(pin["coord"])[:3, 2])
                    np.testing.assert_allclose(axis, [0, 1, 0], atol=1e-8)
                    self.assertAlmostEqual(2 * sum(pin["half"][:2]), .332)

    def test_lamps_track_only_in_older_profiles(self):
        with milli_sim.session():
            from flexlock.appearance import lamp_target
            from flexlock.bench import design
            nominal = tuple(design().at)
            p = (310., -46., 51.)
            with patch.dict(os.environ, MILLI_VISUAL_PROFILE="reference"):
                self.assertEqual(lamp_target(p), nominal)
                self.assertEqual(lamp_target((384., 40., 51.)), nominal)
            with patch.dict(os.environ, MILLI_VISUAL_PROFILE="realistic"):
                self.assertEqual(lamp_target(p), p)

    def test_contact_count_and_depth_are_independent(self):
        with milli_sim.session():
            for case, seated, count in (("nominal", True, 12), ("short", False, 12),
                                        ("missing_5", True, 11), ("reversed", True, 0)):
                with self.subTest(case=case):
                    sample = probe(case, 20)
                    self.assertTrue(sample["closed"])
                    self.assertEqual(sample["seated"], seated)
                    self.assertEqual(sample["unloaded_matches"], count)


if __name__ == "__main__":
    unittest.main()
