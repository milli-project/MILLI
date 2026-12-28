"""Door-key standby interference and reset equivalence checks."""

import json
import unittest
from contextlib import closing
from pathlib import Path

import mujoco as mj
import numpy as np

import milli_sim
from engine.milli_robots import available, motion
from tools import study_door_key_start as start


class DoorKeyStart(unittest.TestCase):
    def test_settle_can_hide_an_initial_overlap(self):
        with milli_sim.session():
            row = start.trial("dual_piper", 31)
        self.assertEqual(row["lifted"], ["left"])
        self.assertEqual(row["twice"], [])
        self.assertGreater(row["home"]["worst"]["depth_mm"], 30.0)
        self.assertEqual(row["raw_settle"]["end_contacts"], 0)
        self.assertGreater(row["raw_settle"]["error_rad"]["left"], 2.0)
        self.assertLess(row["settle"]["error_rad"]["left"], 1.0e-10)
        self.assertEqual(row["settle"]["contact_ms"], 0.0)

    def test_tall_support_needs_a_second_lift(self):
        with milli_sim.session():
            for seed, side in ((79, "left"), (113, "right")):
                row = start.trial("aloha2", seed)
                self.assertEqual(row["twice"], [side])
                self.assertIn("carcase/case/top", row["first_lift"]["worst"]["pair"])
                self.assertGreater(row["first_lift"]["worst"]["depth_mm"], 2.0)
                self.assertEqual(row["parked"]["arm_contacts"], 0)
                self.assertEqual(row["settle"]["contact_ms"], 0.0)
                self.assertFalse(row["settle"]["forced"])

    def test_reject_if_the_second_lift_is_outside_the_joint_limit(self):
        with milli_sim.session():
            from milli_living import task
            from milli_living.cabinet import DoorKey

            with closing(task(start.KEY, "aloha2").open("proprio", "joint")) as env:
                env.prepare(79)
                d = mj.MjData(env.m)
                left, right = env.arms
                motion.standby(env.m, d, "aloha2", env.arms)
                other = d.qpos[right.qpos].copy()
                # Narrow the test arm's allowable range, leaving the shared model untouched.
                left.low = left.low.copy()
                left.low[1] = -1.0
                with self.assertRaises(motion.ReachError):
                    DoorKey(79).clear_standby(env.m, d, "aloha2", env.arms)
                self.assertGreaterEqual(d.qpos[left.qpos[1]], left.low[1])
                np.testing.assert_array_equal(other, d.qpos[right.qpos])

    def test_static_mesh_and_standby_sides(self):
        with milli_sim.session():
            result = start.screen("aloha2", (0, 31, 79, 113))
        self.assertTrue(result["mesh_valid"])
        self.assertEqual(result["roof_seeds"], [79, 113])
        self.assertEqual(result["second"], {"left": 1, "right": 1})

    def test_archive_coverage(self):
        base = Path(__file__).resolve().parents[1] / "docs/realism/studies"

        def read(name):
            return [
                json.loads(line)
                for line in (base / f"door-key-{name}.jsonl").read_text().splitlines()
            ]

        rows = read("start")
        screens = read("screen")
        platforms = available("everyday", start.KEY)
        expected = {(p, s) for p in platforms for s in start.default_seeds(p)}
        self.assertEqual(len(expected), len(rows))
        self.assertEqual(expected, {(row["platform"], row["seed"]) for row in rows})
        for row in rows:
            self.assertEqual(row["home"]["sides"], row["lifted"])
            self.assertEqual((row["first_lift"] or {}).get("sides", []), row["twice"])
            self.assertEqual(row["parked"]["arm_contacts"], 0)
            self.assertEqual(row["settle"]["contact_ms"], 0.0)
            self.assertEqual(row["settle"]["end_contacts"], 0)
            self.assertFalse(row["settle"]["forced"])
            self.assertLess(max(row["settle"]["error_rad"].values()), 1.0e-10)
            if not row["lifted"]:
                self.assertEqual(row["raw_settle"], row["settle"])
        self.assertEqual(set(platforms), {r["platform"] for r in screens})
        for r in screens:
            self.assertEqual(r["count"], 4096)
            self.assertEqual(r["seed_range"], [0, 4095])
            self.assertTrue(r["mesh_valid"])
            self.assertFalse(r["mesh_witnesses"])
            expected_seeds = set(r["roof_seeds"]) | {x["seed"] for x in r["deepest"].values()}
            self.assertEqual(expected_seeds, {x["seed"] for x in r["fresh_resets"]})
            for reset in r["fresh_resets"]:
                self.assertTrue(reset["mesh_valid"] and reset["geometry_valid"])
                self.assertFalse(reset["forced"] or reset["end_contacts"])
                self.assertLess(reset["max_error_rad"], 1e-10)
            if r["platform"] == "aloha2":
                self.assertTrue(set(start.ROOF).issubset(r["roof_seeds"]))


if __name__ == "__main__":
    unittest.main()
