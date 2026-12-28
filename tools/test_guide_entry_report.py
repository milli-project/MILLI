"""Paired guide release regression and archive integrity."""
import json
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

import milli_sim
from tools.guide_entry_report import FILES, paired
from tools.realism_state import physics
from tools.study_guide_entry import (
    metrics,
    properties,
    release,
    skew_cases,
    specimen,
    trial,
)


class GuideSurface(unittest.TestCase):
    def test_reported_failure_from_rest(self):
        with milli_sim.session():
            for original in (True, False):
                m, d, x, g, _ = specimen("bore_030", original=original)
                pose, expected = release(g, (80, -2, 0))
                raw = trial(m, d, x, pose, 15.625, "wall")
                measured = metrics(*raw, step_us=15.625, predicted=expected, **properties(m, g))
                if original:
                    baseline = (x, expected, m.body("fixture").mass.item())
                    # Old solver results at a grazing contact can vary by CPU.
                    self.assertIsNotNone(measured["touch_ms"])
                    continue
                np.testing.assert_array_equal(x, baseline[0])
                self.assertAlmostEqual(expected, baseline[1], places=5)
                self.assertAlmostEqual(m.body("fixture").mass.item(), baseline[2], places=12)
                self.assertEqual(measured["energy_excess_uJ"], 0)
                self.assertLess(measured["tangential_normal_peak_N"], .001)
                self.assertLess(measured["overlap_um"], 30)
                self.assertLess(measured["normal_peak_N"], 5)
                self.assertGreater(measured["normal_peak_N"], .01)

    def test_guide_routing(self):
        for key, loaded in [("base/04-ac-n00", False), ("base/06-ac-c0", True)]:
            with milli_sim.environment(key, observation="proprio",
                                       command="joint", horizon=1, hz=20) as (case, env):
                env.reset(seed=case.seed)
                m, _ = physics(env)
                self.assertEqual(m.geom("wall0").solimp[0], .995 if loaded else .9)
                self.assertEqual(m.geom("helix0").solimp[0], .995)
                self.assertEqual(m.geom("liner0").solimp[0], .995)

    def test_angular_perturbation(self):
        with milli_sim.session():
            m, _, _, g, _ = specimen("bore_030")
            base, first = release(g, (80, -2, 0))
            rotated, second = release(g, (80, -2, 0), 90)
            np.testing.assert_allclose(rotated[:2], [-base[1], base[0]], atol=1e-12)
            self.assertAlmostEqual(first, second, places=6)
            self.assertEqual(m.body("fixture").dofnum.item(), 0)

    def test_skew_bearings_decouple_tip_from_axis(self):
        with milli_sim.session():
            m, d, x, g, _ = specimen("bore_045")
            for bearing, lean in [(0, 90), (90, 0), (139, 217)]:
                pose, predicted = release(g, (75, 2, 61), bearing, lean)
                axis = Rotation.from_quat(np.roll(pose[3:], -1)).as_matrix()[:, 2]
                tip = pose[:3] * 1e3 - axis * g.span_mm
                u, v = np.deg2rad([bearing, lean])
                np.testing.assert_allclose(tip, [.075*np.cos(u), .075*np.sin(u), .2], atol=1e-12)
                np.testing.assert_allclose(axis[:2], np.sin(np.deg2rad(2))*np.array([np.cos(v), np.sin(v)]),
                                           atol=1e-12)
                raw = trial(m, d, x, pose, 125, "wall")
                result = metrics(*raw, step_us=125, predicted=predicted, **properties(m, g))
                self.assertIsNotNone(result["touch_ms"])

    def test_stratification_is_fixed_across_diameters(self):
        cases = np.asarray(skew_cases())
        self.assertEqual(cases.shape, (24, 5))
        self.assertEqual(skew_cases(), skew_cases())
        for column, span in zip(cases.T, [180, 3, 360, 360, 360], strict=True):
            np.testing.assert_equal(np.floor(np.sort(column)*24/span), np.arange(24))
        self.assertTrue(np.all(cases[:, 3] != cases[:, 4]))


class EntryArchive(unittest.TestCase):
    def setUp(self):
        base = Path(__file__).resolve().parents[1]/"docs/realism/studies"
        self.inputs = dict(zip(FILES, (json.loads((base/f"guide-{name}.json").read_bytes())
                                      for name in ["entry", "revised", "azimuth-original", "azimuth-revised"]),
                               strict=True))

    def test_pairing(self):
        stats = paired(self.inputs)
        primary, holdout = stats["groups"]
        self.assertEqual([len(primary["rows"]), len(holdout["rows"])], [320, 240])
        self.assertGreater(primary["before"]["excess"], 0)
        for group in stats["groups"]:
            self.assertEqual(group["after"]["seams"], 0)
            self.assertEqual(group["after"]["excess"], 0)

    def test_does_not_count_missing_or_duplicate_trials(self):
        records = self.inputs[FILES[1]]["rows"]
        last = records.pop()
        with self.assertRaisesRegex(ValueError, "Incomplete"):
            paired(self.inputs)
        records.append(records[0])
        with self.assertRaisesRegex(ValueError, "Unmatched"):
            paired(self.inputs)
        records[-1] = last
        records[0]["prediction_mm"] = 2.
        with self.assertRaisesRegex(ValueError, "geometry changed"):
            paired(self.inputs)

    def test_no_implicit_change_to_the_screw_or_solver(self):
        self.inputs[FILES[1]]["contacts"]["helix0"]["friction"][0] *= .95
        with self.assertRaisesRegex(ValueError, "Mismatched"):
            paired(self.inputs)

    def test_missed_hole_cannot_be_reported_as_entered(self):
        records = self.inputs["axial-revised"]["rows"]
        miss = next(r for r in records if r["offset_um"] == 5000)
        self.assertEqual(miss["status"], "supported")
        miss["status"] = "entered"
        with self.assertRaisesRegex(ValueError, "Unmatched"):
            paired(self.inputs)
        miss["status"] = "supported"
        miss["tail_loaded_ms"] = 0
        with self.assertRaisesRegex(ValueError, "Unmatched"):
            paired(self.inputs)

    def test_images_require_the_same_fixture_reset(self):
        first = self.inputs["axial-original"]
        photos = {"seed": first["fixture_seed"], "records": [{"state": first["initial_sha256"]}]}
        paired(self.inputs, photos)
        photos["records"][0]["state"] = "0"*64
        with self.assertRaisesRegex(ValueError, "fixture"):
            paired(self.inputs, photos)
        photos["records"][0]["state"] = first["initial_sha256"]
        photos["seed"] += 1
        with self.assertRaisesRegex(ValueError, "fixture"):
            paired(self.inputs, photos)


if __name__ == "__main__":
    unittest.main()
