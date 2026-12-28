"""Independent S28 drawing, nonlinear reference and paired replay checks."""

import json
import math
import os
import unittest
from pathlib import Path
from unittest.mock import patch

import mujoco as mj
import numpy as np
from scipy.special import ellipk

from tools import probe_scientific_photogate as probe
from tools.test_scientific_precision_c import fixture


class Photogate(unittest.TestCase):
    def test_uniform_cylinder_limit(self):
        with patch.object(probe, "BEVEL", 0), patch.object(probe, "SIDES", 10**9):
            mass, radius, height = 0.108, 0.0125, 0.028
            ix = mass * (3 * radius**2 + height**2) / 12
            iz = mass * radius**2 / 2
            np.testing.assert_allclose(probe.tensor(108), [ix, ix, iz], rtol=1e-12, atol=0)

    def test_period_matches_undamped_elliptic_integral(self):
        mass, length = 0.108, 0.325
        inertia = mass * length**2 + probe.tensor(108)[0]
        for angle in (5, 10, 15):
            with patch.object(probe, "DRAG", 0.0):
                simulated = probe.reference(108, 325, angle)
            exact = (
                4
                * math.sqrt(inertia / (mass * 9.81 * length))
                * ellipk(math.sin(math.radians(angle) / 2) ** 2)
            )
            self.assertAlmostEqual(simulated, exact, places=10)

    def test_edges_are_paired_in_same_direction(self):
        self.assertAlmostEqual(probe.period([2, 7, 13, 19]), 11.5)
        for invalid in [[0, 1, 2], [2, 5, 8, 8], [2, 1, 0, -1]]:
            with self.assertRaisesRegex(ValueError, "four successive"):
                probe.period(invalid)

    def test_independent_chamfer_ray_matches_compiled_contact_solid(self):
        m, d, s = fixture("S28")
        eye_hits = 0
        for height in (-14.2, -13.95, -13.65, 0, 13.7, 13.95, 14.2):
            d.joint("lift").qpos[0] = (height + 7.5) / 1000
            for a in np.linspace(-2.4, 2.4, 121):
                d.joint("swing").qpos[0] = math.radians(a)
                mj.mj_forward(m, d)
                actual, bad = s.sense(m, d)
                body_y = (325 - height) * math.sin(math.radians(a))
                body_z = 325 - (325 - height) * math.cos(math.radians(a))
                eye = 14 < body_z < 20 and abs(body_y) < 2
                self.assertEqual(bad, eye)
                if bad:
                    self.assertEqual(m.geom(s.hit[0]).name, "eye")
                    eye_hits += 1
                self.assertEqual(actual, bool(probe.blocked(a, 91 + height)), (height, a))
        self.assertEqual(eye_hits, 19)


@unittest.skipUnless(os.getenv("S28_DYNAMICS_ROOT"), "set S28_DYNAMICS_ROOT for paired replay")
class PairedDynamics(unittest.TestCase):
    def test_release_and_observations(self):
        root = Path(os.environ["S28_DYNAMICS_ROOT"])
        before, after = [
            json.loads((root / (name + ".json")).read_bytes()) for name in ("before", "after")
        ]
        self.assertEqual(len(before["free"]), len(probe.CASES))
        for a, b in zip(before["free"], after["free"], strict=True):
            self.assertEqual(a["reference_ms"], b["reference_ms"])
            self.assertGreater(a["max_relative_error"], 0.33)
            self.assertLess(b["max_relative_error"], 1e-6)
            self.assertGreater(abs(a["error_us"]), 60)
            self.assertLess(abs(b["error_us"]), 10)
        a, b = before["replay"], after["replay"]
        self.assertEqual(a["actions"], b["actions"])
        self.assertTrue(a["same_model"] and a["same_states"])
        self.assertNotEqual(a["model"], b["model"])
        self.assertNotEqual(a["states"], b["states"])
        self.assertGreater(a["timing"]["error_us"], 60)
        self.assertLess(abs(b["timing"]["error_us"]), 2)
        for row, name in ((a, "before"), (b, "after")):
            self.assertTrue(row["strict"])
            self.assertEqual(row["steps"], 28040)
            self.assertEqual(row["score"]["passes"], 4)
            self.assertEqual(row["timing"]["beam_checks"], 4741)
            self.assertEqual(row["timing"]["public_checks"], 119)
            self.assertEqual(row["timing"]["beam_mismatches"], 0)
            self.assertEqual(row["timing"]["shifted_beam_mismatches"], 8)
            self.assertLess(row["timing"]["max_offset_error_mm"], 1e-9)
            self.assertEqual(row["timing"]["public_mismatches"], 0)
            self.assertEqual(row["timing"]["public_leading_edge_ms"], 1150)
            (path,) = (root / name).glob("S28-*")
            ep = probe.verify_pack(path)
            self.assertEqual(ep["identity"]["compiled"], row["model"])
            self.assertEqual(ep["state_hash"], row["states"])
            self.assertEqual(ep["action_hash"], row["actions"])
            display = np.zeros(row["steps"] // 40, bool)
            for start, stop in row["timing"]["public_passes_ticks"]:
                display[start - 1 : stop - 1] = True
            self.assertEqual(row["timing"], probe.timing(probe.load(path / "measure.npz"), display))


if __name__ == "__main__":
    unittest.main()
