"""Check roller equilibrium, time comparison and the archived S04 force pairs."""

import json
import os
import unittest
from pathlib import Path

import numpy as np

from engine.milli_scientific.workcells.grading import load
from engine.milli_scientific.workcells.verification import verify_pack
from tools.probe_scientific_ring_clock import commands, stats
from tools.probe_scientific_rollers import WEIGHT, dynamics, required_stiffness


class RollerPhysics(unittest.TestCase):
    def test_nominal_static_equilibrium(self):
        spring = required_stiffness() * 0.00017
        cos = np.cos(np.deg2rad(88))
        bottom = spring - 0.012 * 9.81
        side = spring + 0.012 * 9.81 * cos
        self.assertAlmostEqual(bottom - 2 * cos * side, WEIGHT)

    def test_control_interpolation_is_not_refined(self):
        samples = commands({"ctrls": np.array([[0.0], [10.0], [0.0]])})
        np.testing.assert_allclose(samples[:, 0], np.repeat([*range(1, 11), *range(9, -1, -1)], 4))

    def test_duration_uses_all_the_substeps(self):
        data = np.zeros((7200, 6))
        data[-734:-732, 0] = -0.25
        a = stats(data, 2)
        self.assertEqual(a["speed_suffix_ms"], 183)
        self.assertEqual(a["speed_excursions_last300ms"], 1)
        data[-734:-732, 0] = -0.24999
        self.assertEqual(stats(data, 2)["speed_suffix_ms"], 1800)


@unittest.skipUnless(os.getenv("S04_LOAD_ROOT"), "set S04_LOAD_ROOT for paired support validation")
class RollerPairs(unittest.TestCase):
    def test_recorded_reactions(self):
        root = Path(os.environ["S04_LOAD_ROOT"])
        x, y = [json.loads((root / (name + ".json")).read_bytes()) for name in ("before", "after")]
        self.assertLess(x["static"]["roller_share"], 0.13)
        self.assertEqual(x["static"]["load_slope"], 0)
        self.assertAlmostEqual(y["static"]["roller_share"], 1, delta=0.01)
        self.assertAlmostEqual(y["static"]["load_slope"], 1, delta=0.02)
        a, b = x["replay"], y["replay"]
        self.assertEqual(a["actions"], b["actions"])
        self.assertNotEqual(a["states"], b["states"])
        self.assertTrue(a["same_model"] and a["same_states"])
        self.assertAlmostEqual(b["support"]["terminal_share"], 1, delta=0.01)
        self.assertGreater(min(b["support"]["terminal_min_normal_N"]), 1)
        current = json.loads((root / "final.json").read_bytes())
        c = current["replay"]
        self.assertNotEqual(c["model"], b["model"])
        self.assertEqual(c["actions"], a["actions"])
        self.assertAlmostEqual(current["static"]["roller_share"], 1, delta=0.01)
        self.assertAlmostEqual(c["support"]["terminal_share"], 1, delta=0.01)
        for row, name in [(a, "before"), (b, "after"), (c, "final")]:
            self.assertTrue(row["strict"])
            (p,) = (root / name).glob("S04-*")
            ep = verify_pack(p)
            self.assertEqual(ep["action_hash"], row["actions"])
            self.assertEqual(ep["state_hash"], row["states"])
            with np.load(root / name / "forces.npz", allow_pickle=False) as pack:
                samples = pack["y_z_mm_rollers_external_other_N_acc"]
            trace = load(p / "measure.npz")
            self.assertEqual(dynamics(samples, trace), row["support"])
            np.testing.assert_allclose(
                samples[:, 2:7].sum(1), WEIGHT + 0.115 * samples[:, 7], atol=1e-10
            )

    def test_historical_failure_and_contact_tolerances(self):
        folder = Path(os.environ["S04_LOAD_ROOT"])
        report = json.loads((folder / "contact-clock.json").read_bytes())
        (p,) = (folder / "failure").glob("S04-*")
        ep = verify_pack(p)
        self.assertEqual(report["actions"], ep["action_hash"])
        self.assertEqual(report["archived_model"], ep["identity"]["compiled"])
        self.assertEqual(ep["evaluation"]["failures"], ["hold"])
        self.assertEqual(report["excursions"], [15274, 16608, 16762, 17154, 17751])
        rows = {x["ccd"]: x for x in report["contact_tolerances"]}
        self.assertEqual(rows[1e-6]["speed_suffix_ms"], ep["evaluation"]["hold_ms"])
        self.assertEqual(rows[1e-6]["speed_excursions"], 5)
        bad = rows[1e-6]["local"][-1]
        self.assertTrue(any(c["radial_cosine"] < 0 for c in bad["contacts"]))
        for tolerance in (1e-9, 1e-10, 1e-12):
            row = rows[tolerance]
            self.assertEqual(row["speed_excursions"], 0)
            self.assertLess(row["peak_dps"], 0.01)
            for event in row["local"]:
                self.assertLess(abs(event["speed_dps"]), 0.01)
                self.assertTrue(all(c["radial_cosine"] > 0.99 for c in event["contacts"]))
        for trial in rows[1e-10]["refinements"]:
            self.assertEqual(trial["speed_excursions"], 0)


if __name__ == "__main__":
    unittest.main()
