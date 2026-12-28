"""Geometry and simulation probes for the Everyday reference passes."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

import milli_sim
from tools.check_living_response import BODIES, compare

ROOT = Path(__file__).resolve().parents[1]


class EverydayReference(unittest.TestCase):
    def test_physical_coverage(self):
        tasks = {json.loads(f.read_text())["tasks"][0]
                 for f in (ROOT / "scenes/everyday").glob("*.json")} - {"keycap"}
        self.assertEqual(tasks, set(BODIES))
        records = (ROOT / "docs/realism/everyday-response.jsonl").read_text().splitlines()
        pairs = set()
        for row in map(json.loads, records):
            key = row["task"], row["seed"]
            self.assertNotIn(key, pairs)
            pairs.add(key)
            self.assertEqual(row["body"], BODIES[row["task"]])
            self.assertTrue(row["valid"], key)
            control, push = row["control"], row["push"]
            self.assertEqual(control["start_m"], push["start_m"])
            self.assertEqual(control["model"], push["model"])
            self.assertEqual(control["force_N"], 0.)
            self.assertGreater(push["force_N"], 0.)
            for run in (control, push):
                self.assertTrue(run["geometry"] and run["mesh"], key)
                self.assertFalse(run["success"] or run["complete"] or run["warning"] or run["fault"], key)
                self.assertEqual(np.shape(run["path_mm"]), (3, 3))
            offset = np.subtract(push["path_mm"], control["path_mm"])
            np.testing.assert_allclose(row["separation_mm"], np.linalg.norm(offset, axis=1))
        self.assertEqual(pairs, {(task, seed) for task in tasks for seed in (4, 13)})

    def test_plain_weave(self):
        with milli_sim.session():
            from milli_living.filter_weave import threads
            strands = list(threads())
        warp, weft = [np.array([p[1:-1] for k, _, p in strands if k == name])
                      for name in ("lint", "milky")]
        self.assertEqual(warp.shape, (57, 141, 3))
        np.testing.assert_array_equal(warp[:, :, :2], weft.transpose(1, 0, 2)[:, :, :2])
        delta = warp[:, :, 2] - weft[:, :, 2].T
        np.testing.assert_allclose(delta[:, 1:], -delta[:, :-1])
        np.testing.assert_allclose(delta[1:, :], -delta[:-1, :])
        # Each thread moves only in z and its own longitudinal axis.
        # Bound closest approach anywhere on both piecewise-linear strands
        # via Cauchy-Schwarz with their largest observed slopes.
        slopes = []
        for name, r, points in strands:
            line = np.array(points)
            self.assertGreater(line[:, 2].min()-r, 3.235)
            self.assertLess(line[:, 2].max()+r, 5.44)
            axis = 1 if name == "lint" else 0
            self.assertEqual(np.ptp(line[:, 1-axis]), 0.)
            diff = np.diff(line, axis=0)
            self.assertTrue(np.all(diff[:, axis] > 0))
            slopes.append(np.max(np.abs(diff[:, 2]/diff[:, axis])))
        lower = np.abs(delta).min()/np.sqrt(1+max(slopes[:57])**2+max(slopes[57:])**2)
        self.assertGreater(lower-strands[0][1]-strands[-1][1], .009)

    def test_dynamic_query(self):
        with milli_sim.session():
            for task in ("remote", "lint-filter"):
                with self.subTest(task=task):
                    result = compare(task, 4)
                    self.assertTrue(result["valid"], result)
                    self.assertGreater(max(result["separation_mm"]), 0.)

    def test_notebook_planar_normals(self):
        from contextlib import closing
        with milli_sim.session(), TemporaryDirectory() as folder:
            from milli_living import task
            from milli_living.render import description
            with closing(task("life/mac-mag").open("proprio", "joint")) as env:
                env.reset(seed=4)
                for profile in ("legacy", "realistic", "reference-r1", "reference"):
                    with patch.dict("os.environ", MILLI_VISUAL_PROFILE=profile):
                        cfg = description(env.m, Path(folder), "ac", env.scene)
                    by_name = {title: angle for _, title, _, angle in cfg["product"]}
                    for part in ("palmrest", "display housing", "trackpad"):
                        if profile == "reference":
                            self.assertEqual(by_name[part], 5.)
                        else:
                            self.assertIs(by_name[part], True)

    def test_finish_families(self):
        with milli_sim.session():
            from milli_living.workpiece_finish import PARTS, F
            from milli_living.workpiece_context import SURFACES
        self.assertEqual(set(PARTS), set(SURFACES) | {
            "door_key", "bottle", "zip_bag", "laundry", "yellow_leaf"})
        for names in PARTS.values():
            self.assertTrue(names)
            for kind in names.values():
                (low, high), pitch, relief, *_ = F[kind]
                self.assertTrue(0 <= low <= high <= 1)
                self.assertGreater(pitch*1000, relief)


if __name__ == "__main__":
    unittest.main()
