"""Independent geometry and dynamics checks for S18, including historical archives."""

import json
import os
import unittest
from pathlib import Path

import numpy as np
import trimesh

from engine.milli_scientific.workcells.grading import load
from engine.milli_scientific.workcells.verification import verify_pack
from tools import probe_scientific_kelvin_pin as pin
from tools.scientific_inertial_replay import inertia_l1


class Pin(unittest.TestCase):
    def test_profile_solid(self):
        # Independent single revolved contour, in millimetres, along mesh z.
        part = trimesh.creation.revolve(
            [
                [0, -14],
                [2.78, -14],
                [2.78, -13],
                [3.8, -13],
                [3.8, 13],
                [2.78, 13],
                [2.78, 14],
                [0, 14],
            ],
            sections=1024,
        )
        self.assertTrue(part.is_volume)
        self.assertEqual(part.euler_number, 2)
        self.assertEqual(part.body_count, 1)
        expected = part.moment_inertia.diagonal()[[2, 0, 1]] * (6e-9 / part.volume)
        for key in pin.HEADS:
            row = pin.impulse(key)
            np.testing.assert_allclose(row["volume_mm3"], part.volume, rtol=1e-5)
            np.testing.assert_allclose(row["uniform_kg_m2"], expected, rtol=1e-5)
            self.assertAlmostEqual(row["axial_bound_kg_m2"] * 1e9, 6 * 3.8**2, places=9)

    def test_defective_caps(self):
        m = pin.isolated("high")
        cap = m.geom("high/cap1")
        cap.pos[0] -= 0.0001
        with self.assertRaisesRegex(ValueError, "overlapping"):
            pin.reference(m, "high")
        cap.pos[1] += 0.0001
        with self.assertRaisesRegex(ValueError, "coaxial"):
            pin.reference(m, "high")

    def test_independent_axis_impulse(self):
        for key in pin.HEADS:
            row = pin.impulse(key)
            momentum = np.array(row["speed_rad_s"]) * row["compiled_kg_m2"]
            np.testing.assert_allclose(momentum, row["torque_Nm"] * row["duration_s"], rtol=1e-10)
            self.assertLess(row["max_cross_axis_rad_s"], 1e-12)

    def test_projection_requires_excitation_and_includes_residuals(self):
        data = np.zeros((16, 4))
        with self.assertRaisesRegex(ValueError, "excitation"):
            pin.fit(data)
        data[:, 1] = np.tile([-50, 50], 8)
        data[:, 0] = data[:, 1] * 75e-9
        exact = pin.fit(data)
        self.assertLess(exact["max_residual_Nm"], 1e-18)
        self.assertAlmostEqual(exact["fitted_kg_m2"] * 1e9, 75)
        data[0, 0] += 1e-6
        self.assertGreater(pin.fit(data)["max_residual_Nm"], 9e-7)
        self.assertEqual(inertia_l1(data[:, 0], data[:, 1]), 75e-9)

    def test_absolute_fit_weights_by_absolute_acceleration(self):
        with self.assertRaisesRegex(ValueError, "zero acceleration"):
            inertia_l1([1, 2], [0, 0])
        self.assertEqual(inertia_l1([1, -1, 9, 1], [-1, 1, 3, 0]), 3)


@unittest.skipUnless(os.getenv("S18_PIN_ROOT"), "set S18_PIN_ROOT for the two recorded histories")
class ReturnAndTransfer(unittest.TestCase):
    def test_angular_response_and_physical_gap_are_separate(self):
        root = Path(os.environ["S18_PIN_ROOT"])
        for tag in ("before", "after"):
            data = json.loads((root / f"jaw-{tag}.json").read_bytes())["compliance"]
            ref = json.loads((root / f"reference-{tag}.json").read_bytes())
            checks = ref["rows"]["S18"]["0"]["trials"][:2]
            parked, mounted = [data[key] for key in ("parked", "mounted")]
            self.assertGreater(parked["rest_source_sense_N"][0], 0.2)
            self.assertEqual(parked["rest_source_sense_N"][1:], [0, 0])
            self.assertGreater(min(mounted["rest_source_sense_N"][1:]), 1.4)
            for row in checks:
                (actual,) = [x for x in parked["series"] if x["step_us"] == row["fine_dt_us"]]
                self.assertAlmostEqual(actual["peak_mrad"], row["fine_peak"], places=10)
                self.assertAlmostEqual(actual["delta_mrad"], row["delta_max"], places=10)
            for case in (parked, mounted):
                history = case["series"]
                self.assertEqual([x["step_us"] for x in history], [500 / 2**i for i in range(8)])
                delta = np.array([x["gap_delta_um"] for x in history[1:]])
                self.assertTrue((np.diff(delta) < 0).all())
                self.assertLess(delta[-1] / history[-1]["gap_peak_um"], 0.001)

    def test_matched_actions_and_torque(self):
        root = Path(os.environ["S18_PIN_ROOT"])
        rows = [json.loads((root / f"{tag}.json").read_bytes()) for tag in ("before", "after")]
        old, new = [r["replay"] for r in rows]
        self.assertEqual(old["model"], old["source_model"])
        self.assertEqual(old["states"], old["source_states"])
        self.assertNotEqual(old["model"], new["model"])
        self.assertNotEqual(old["states"], new["states"])
        self.assertEqual(old["actions"], new["actions"])
        for tag, row in zip(("before", "after"), rows, strict=True):
            replay = row["replay"]
            self.assertTrue(replay["strict"])
            self.assertEqual(replay["steps"], 57920)
            self.assertEqual(replay["source_model"], old["model"])
            self.assertEqual(replay["source_states"], old["states"])
            (path,) = (root / tag).glob("S18-*")
            ep = verify_pack(path)
            self.assertEqual(ep["identity"]["compiled"], replay["model"])
            self.assertEqual(ep["state_hash"], replay["states"])
            self.assertEqual(ep["action_hash"], replay["actions"])
            self.assertEqual(ep["evaluation"], replay["score"])
            trace = load(path / "measure.npz")
            with np.load(root / tag / "pins.npz", allow_pickle=False) as raw:
                samples = raw["torque_acc_speed_lag"]
            self.assertEqual(samples.shape, (57920, 2, 4))
            for i, key in enumerate(pin.HEADS):
                solid = row["pins"][key]
                if tag == "before":
                    self.assertGreater(solid["axial_bound_ratio"], 1.5)
                else:
                    self.assertLess(solid["axial_bound_ratio"], 0.5)
                    np.testing.assert_allclose(solid["speed_rad_s"], solid["reference_rad_s"])
                held = np.any(
                    [
                        trace.samples[:, trace.index[f"held/{key}/{jaw}/grip"]] > 0
                        for jaw in ("source", "sense")
                    ],
                    axis=0,
                )
                for label, data in (("all", samples[:, i]), ("held", samples[held, i])):
                    actual = pin.fit(data)
                    self.assertEqual(actual, replay["pins"][key][label])
                    # Retain the least-squares residual in the report. Check the
                    # slope also by absolute deviation over the entire data.
                    torque, acceleration = data[:, :2].T
                    np.testing.assert_allclose(
                        inertia_l1(torque, acceleration), solid["compiled_kg_m2"][0], rtol=1e-7
                    )
            self.assertEqual(len(row["landing"]), 8)
            for hit in row["landing"]:
                self.assertGreater(hit["first_ms"], 0)
                stop = "high/park_stop1" if hit["lateral_mm_s"] > 0 else "high/park_stop-1"
                self.assertEqual(hit["first_pairs"][0][0], stop)
                np.testing.assert_allclose(
                    hit["fitted_kg_m2"], row["pins"]["high"]["compiled_kg_m2"][0], rtol=1e-4
                )
