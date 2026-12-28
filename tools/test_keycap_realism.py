"""Geometry and contact checks for the opt-in keyboard appearance and the isolated rig."""
from contextlib import redirect_stdout
from io import StringIO
from itertools import combinations
import os
import unittest
from unittest.mock import patch

import numpy as np
from shapely.geometry import Polygon, box

from milli_sim import environment
from tools.check_keycap import BOARD, probe, setup, support_probe
from milli_living.domestic import geometry
from milli_living.keyboard_case import SLOTS, iso_return, sections
from milli_living.keycap import _keys


def drawing(seed=4, feet=False):
    scene, model, _ = setup(seed, feet=feet)
    return {p["label"]: p for p in geometry(model, scene)}


class CaseGeometry(unittest.TestCase):
    def test_seams_and_stabilizers_clear_switches(self):
        parts = drawing()
        w, d, _ = parts["keyboard/case"]["size"]
        rear = parts["keyboard/rear"]
        y = rear["pos"][1] - rear["size"][1]
        bottom, plate, shoulders = sections(w, d, y)
        np.testing.assert_allclose((w * 2, d * 2), BOARD[:2])
        for level in (bottom, plate, shoulders):
            for poly in map(Polygon, level):
                self.assertTrue(poly.is_valid and poly.exterior.is_ccw)
                self.assertTrue(box(-w, -d, w, d).covers(poly))
            for a, b in combinations(map(Polygon, level), 2):
                self.assertTrue(a.disjoint(b))
        self.assertTrue(Polygon(shoulders[2]).disjoint(Polygon(plate[0])))
        self.assertTrue(Polygon(shoulders[2]).disjoint(Polygon(plate[1])))
        panels = list(map(Polygon, plate))
        slots = [box(x - a/2, y - b/2, x + a/2, y + b/2) for x, y, a, b in SLOTS]
        self.assertEqual(len(slots), 6)
        for socket in [box(x-7, y-7, x+7, y+7) for _, _, x, y, _ in _keys()]:
            self.assertTrue(any(side.contains(socket) for side in panels))
            self.assertTrue(all(socket.disjoint(slot) for slot in slots))
        for slot in slots:
            self.assertTrue(any(side.contains(slot) for side in panels))

    def test_iso_return_is_closed_and_in_the_two_lobes(self):
        parts = drawing()
        upper, lower = parts["keyboard/return0"], parts["keyboard/return1"]
        verts, faces = iso_return(upper, lower)
        # Two oppositely wound faces at every edge and one connected shell.
        directed = [(a, b) for face in faces for a, b in zip(face, face[1:] + face[:1])]
        edges = set(directed)
        self.assertEqual(len(edges), len(directed))
        self.assertEqual(edges, {(b, a) for a, b in edges})
        self.assertEqual(len(verts) - len(edges) // 2 + len(faces), 2)
        self.assertAlmostEqual(max(p[2] for p in verts), 8.1)
        # Only the narrow 0.81 mm gap between the two approximations is bridged.
        rectangles = []
        for piece in (upper, lower):
            (x, y, _), (a, b, _) = piece["pos"], piece["size"]
            rectangles.append(box(x-a, y-b, x+a, y+b))
        proxy = rectangles[0].union(rectangles[1]).buffer(0.41)
        for height in {p[2] for p in verts}:
            ring = Polygon([(x, y) for x, y, z in verts if z == height])
            self.assertTrue(ring.is_valid and ring.exterior.is_ccw and proxy.covers(ring))


class BenchChecks(unittest.TestCase):
    def test_foot_drawings_follow_the_contact_cylinders(self):
        self.assertFalse(any(k.startswith("keyboard/pad/") for k in drawing()))
        scene, model, d = setup(13, feet=True)
        pads = [p for p in geometry(model, scene) if p["label"].startswith("keyboard/pad/")]
        self.assertEqual(len(pads), 4)
        for p in pads:
            self.assertEqual(p["frame"], "keyboard")
            np.testing.assert_allclose(p["size"], (4, 1.25, 0))
            self.assertAlmostEqual(p["pos"][2], -1.25)
            world = d.geom(p["label"]).xpos
            self.assertAlmostEqual(world[2] * 1000, p["size"][1], places=3)
        self.assertEqual(scene.layout["source_revision"], "mimkb-keyv2-mx-feet-v1")

    def test_four_loaded_feet_and_free_slide(self):
        for seed in (4, 13, 21):
            flat = support_probe(seed, False, 0)
            light = support_probe(seed, True, 3)
            heavy = support_probe(seed, True, 5.5)
            self.assertEqual(set(flat["initial_reaction_n"]), {"keyboard/case"})
            self.assertEqual(len(light["initial_reaction_n"]), 4)
            for label, newtons in light["initial_reaction_n"].items():
                self.assertTrue(label.startswith("keyboard/pad/") and newtons > 0)
            self.assertAlmostEqual(sum(light["initial_reaction_n"].values()),
                                   sum(flat["initial_reaction_n"].values()), places=3)
            self.assertLess(abs(light["travel_mm"]), 0.01)
            self.assertEqual(light["minimum_loaded"], 4)
            self.assertGreater(heavy["travel_mm"], 1.0)
            self.assertEqual(heavy["steps"], 600)
            self.assertTrue(np.isfinite([heavy["peak_lift_mm"], heavy["peak_tilt_deg"]]).all())
            self.assertEqual(heavy["minimum_loaded"] == 0, heavy["unloaded_samples"] > 0)

    def test_similar_stroke_can_hide_a_bad_fit(self):
        for feet in (False, True):
            with redirect_stdout(StringIO()):
                good, centered = probe(0.0, feet=feet)
                bad, offset = probe(1.0, feet=feet)
            self.assertTrue(good and centered["returned"] and centered["seated"])
            self.assertFalse(bad or offset["seated"])
            self.assertLess(abs(centered["max_travel_mm"] - offset["max_travel_mm"]), 0.1)
            self.assertGreater(offset["tilt_deg"], 10.0)
            self.assertFalse(centered["success"] or offset["success"])

    def test_appearance_does_not_select_a_different_support(self):
        def fixed_actions(profile):
            with patch.dict(os.environ, MILLI_VISUAL_PROFILE=profile):
                with environment("life/keycap", observation="proprio", command="joint",
                                 horizon=2, hz=20) as (_, env):
                    obs, _ = env.reset(seed=4)
                    command = np.column_stack((obs["target_q"].reshape(2, -1),
                                               obs["target_gripper"])).ravel()
                    for _ in range(2):
                        env.step(command)
                    self.assertEqual(env.scene.layout["source_revision"], "mimkb-keyv2-mx-v1")
                    return env.d.qpos.copy(), env.report()

        a, report = fixed_actions("realistic")
        b, candidate = fixed_actions("reference")
        np.testing.assert_array_equal(a, b)
        self.assertEqual(report, candidate)


if __name__ == "__main__":
    unittest.main()
