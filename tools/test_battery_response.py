"""Off-score AA diagnostics and reproducibility checks."""

import json
import unittest
from pathlib import Path

import numpy as np

import milli_sim
from tools.check_battery_response import CASES, basis, compare, desk_model

DOCS = Path(__file__).resolve().parents[1] / "docs/realism"


class BatteryTests(unittest.TestCase):
    def test_local_axes(self):
        rot = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        np.testing.assert_allclose(basis(rot), rot.T)
        with self.assertRaises(ValueError):
            basis(rot[[2, 0, 1]])

    def test_jacket_control_preserves_outer_shape_and_inertia(self):
        with milli_sim.session():
            split, joined = [desk_model(4, joined) for joined in (False, True)]
        self.assertEqual(split.ngeom, joined.ngeom + 1)
        for field in ("qpos0", "body_mass", "body_inertia", "body_ipos"):
            np.testing.assert_array_equal(getattr(split, field), getattr(joined, field))
        left, right = split.geom("aa1/jacket"), split.geom("aa1/band")
        jacket = joined.geom("aa1/jacket")
        self.assertAlmostEqual(left.pos[0] - left.size[1], jacket.pos[0] - jacket.size[1])
        self.assertAlmostEqual(right.pos[0] + right.size[1], jacket.pos[0] + jacket.size[1])
        self.assertEqual(left.size[0], jacket.size[0])
        self.assertEqual(right.size[0], jacket.size[0])

    def test_reproduce_recorded_world_push(self):
        old = {
            r["seed"]: r
            for r in map(json.loads, (DOCS / "everyday-response.jsonl").read_text().splitlines())
            if r["task"] == "remote"
        }
        with milli_sim.session():
            for seed in (4, 13):
                row = compare(seed)
                trials = row["trials"]
                self.assertAlmostEqual(
                    trials["world_x"]["peak_mm"], max(old[seed]["separation_mm"]), places=4
                )
                self.assertGreater(trials["cross"]["peak_mm"], 10 * trials["axial"]["peak_mm"])
                self.assertGreater(trials["cross"]["end_mm"][1], 0)
                self.assertLess(trials["reverse_cross"]["end_mm"][1], 0)
                self.assertLess(abs(trials["cross"]["end_mm"][1] - trials["cross"]["end_mm"][3]), 0.05)

    def test_survey(self):
        rows = list(map(json.loads, (DOCS / "battery-response.jsonl").read_text().splitlines()))
        self.assertEqual([r["seed"] for r in rows], list(range(24)))
        for row in rows:
            self.assertEqual(set(row["trials"]), set(CASES))
            for sample in row["trials"].values():
                self.assertEqual(sample["steps"], 150)
                self.assertEqual(sample["other"], 0)
                self.assertLessEqual(sample["overlap"], sample["support"])
                self.assertLessEqual(sample["support"], sample["steps"])
            for key in ("axial", "cross", "world_x"):
                self.assertLess(abs(row["trials"][key]["peak_mm"] - row["desk_split_mm"][key]), 0.01)
                self.assertLess(abs(row["desk_split_mm"][key] - row["desk_joined_mm"][key]), 0.01)
