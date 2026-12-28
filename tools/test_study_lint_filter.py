"""Geometry, control and contact checks for the independent two-foot bench."""

import json
import unittest
from contextlib import closing
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import numpy as np

import milli_sim
from tools.study_lint_filter import (
    CASES,
    HZ,
    KEY,
    SEEDS,
    Observer,
    bearing_area,
    load_bearing,
    plan_for,
    pull_targets,
    study_case,
    trial,
)


class FilterStudy(unittest.TestCase):
    def test_force_direction_and_timing(self):
        slide = SimpleNamespace(
            mass=0.0042, damping=2.4, stiffness=713.0, limits=(0.0, 3.2), rest=-0.00018
        )
        a = np.zeros((10, 11))
        a[:, 8] = np.linspace(0.3, 0.39, 10)
        a[:, 7] = a[:, 8] + 0.01
        a[:, 10] = 0.02 * 2.4 + 713 * (a[:, 8] + 0.18) * 0.001
        self.assertLess(Observer.balance(slide, a, 0.0005), 1.0e-10)
        a[:, 10] *= -1
        with self.assertRaisesRegex(ValueError, "slide contact"):
            Observer.balance(slide, a, 0.0005)

    def test_side_rub_is_not_support(self):
        rub = {"normal_down_N": 0.02, "normal_horizontal_N": 0.38}
        seated = {"normal_down_N": 0.2, "normal_horizontal_N": 0.01}
        self.assertFalse(load_bearing(0.3, rub))
        self.assertFalse(load_bearing(0.0, seated))
        self.assertTrue(load_bearing(0.3, seated))

    def test_footprint_clips_instead_of_counting_centres(self):
        # Nominal toe top in lip coordinates. Gap to underside is 1.375 mm.
        top = np.array(
            [
                [x, y, -3.055]
                for x, y in ((-3.275, -2.59), (3.275, -2.59), (3.275, 5.19), (-3.275, 5.19))
            ]
        )
        lip = np.array([4.75, 3.075, 1.68])
        self.assertAlmostEqual(bearing_area(top, lip), 6.55 * 5.665)
        self.assertAlmostEqual(bearing_area(top + [0, 5.665, 0], lip), 0.0)
        self.assertAlmostEqual(bearing_area(top + [0, 0, 1.38], lip), 0.0)
        tilted = top.copy()
        tilted[:, 2] = -1.68 + tilted[:, 0] / 4
        self.assertAlmostEqual(bearing_area(tilted, lip), 6.55 * 5.665 / 2)

    def test_pull_has_a_true_unloaded_window(self):
        coarse = pull_targets(2.5, 0.0005)
        fine = pull_targets(2.5, 0.00025)
        np.testing.assert_array_equal(coarse, fine[::2])
        self.assertTrue(np.all(coarse[:80] == 0.0))
        self.assertTrue(np.all(coarse[240:360] == 2.5))
        self.assertTrue(np.all(coarse[520:] == 0.0))
        self.assertTrue(np.all(pull_targets(0.0, 0.0005) == 0.0))

    def test_cases_do_not_patch_the_task_or_pick(self):
        with milli_sim.session():
            from milli_living import task
            from milli_living.laundry import Laundry

            with closing(task(KEY).open("proprio", "joint", hz=HZ)) as env:
                env.prepare(37)
                q = env.d.qpos.copy()
                nominal, labels = plan_for(env, "normal")
                for name, change in (
                    ("shallow", "seat"),
                    ("skew", "tilt"),
                    ("roll", "tilt"),
                    ("miss", "under_lips"),
                ):
                    altered, _ = plan_for(env, name)
                    i = labels.tolist().index(change)
                    np.testing.assert_array_equal(nominal[:i], altered[:i])
                np.testing.assert_array_equal(q, env.d.qpos)
                self.assertIs(study_case("normal").scene, Laundry)
                self.assertIsNot(study_case("short0").scene, Laundry)
                self.assertIs(task(KEY).scene, Laundry)
                self.assertAlmostEqual(env.m.geom("frame/toe0").size[1] * 2000, 7.78)

    def test_live_released_corner_pull_and_integrity(self):
        with TemporaryDirectory() as temp, milli_sim.session():
            out = Path(temp)
            normal = trial(out, 37, "normal")
            short = trial(out, 37, "short0")
            self.assertTrue(normal["proof_pass"])
            self.assertTrue(short["strict"] and all(short["hooks"]))
            self.assertFalse(short["proof_pass"])
            self.assertEqual(short["supported"], [False, True])
            self.assertEqual(short["area_mm2"][0], 0.0)
            self.assertEqual(short, trial(out, 37, "short0", True))
            log = out / "37-short0.json"
            record = json.loads(log.read_text())
            record["summary"]["proof_pass"] = True
            log.write_text(json.dumps(record))
            with self.assertRaisesRegex(ValueError, "summary mismatch"):
                trial(out, 37, "short0", True)

    def test_multiseed_records(self):
        archive = Path(__file__).resolve().parents[1] / "docs/realism/studies/lint-filter.jsonl"
        rows = [json.loads(s) for s in archive.read_text().splitlines()]
        table = {(r["seed"], r["case"]): r for r in rows}
        self.assertEqual(len(rows), len(table))
        for seed in SEEDS:
            for case in CASES:
                row = table[seed, case]
                self.assertTrue(row["released"])
                if case in ("normal", "skew"):
                    self.assertTrue(row["strict"])
                    self.assertEqual(row["supported"], [True, True])
                if case in ("miss", "shallow", "nose"):
                    self.assertFalse(row["strict"] or row["proof_pass"])
                if case in ("lip0", "lip1", "both", "short0", "short1"):
                    expected = [case != "both" and not case.endswith(str(i)) for i in (0, 1)]
                    self.assertTrue(row["strict"] and all(row["hooks"]))
                    self.assertEqual(row["supported"], expected)
                    self.assertFalse(row["proof_pass"])
                    normal = table[seed, "normal"]
                    self.assertEqual(row["commands_sha256"], normal["commands_sha256"])
                    if case in ("lip0", "lip1", "both"):
                        self.assertEqual(row["samples_sha256"], normal["samples_sha256"])
                        self.assertNotEqual(row["model_sha"], normal["model_sha"])
                    for i in range(2):
                        if not expected[i]:
                            self.assertEqual(row["area_mm2"][i], 0.0)
                            self.assertEqual(row["fine"]["hold_lip_N"][i], 0.0)


if __name__ == "__main__":
    unittest.main()
