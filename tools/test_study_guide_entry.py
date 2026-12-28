"""Independent geometry, free-body and timing checks for the M3 entry bench."""

import unittest

import mujoco as mj
import numpy as np

import milli_sim
from tools.study_guide_entry import (
    DURATION_MS,
    HEIGHT_MM,
    TAIL_MS,
    clipped_min_z,
    metrics,
    outcome,
    properties,
    release,
    specimen,
    trial,
)


class GuideEntry(unittest.TestCase):
    def test_first_touch_is_on_an_edge(self):
        points = np.array([[0, 0, 0], [2, 0, 6], [0, 1, 8]], float)
        edges = np.array([[0, 1], [1, 2], [2, 0]])
        axes = np.eye(2)
        self.assertEqual(clipped_min_z(points, edges, axes, [1, 2]), 3)
        self.assertIsNone(clipped_min_z(points, edges, axes, [3, 2]))
        self.assertEqual(clipped_min_z(points, edges, axes, [3, 0.5]), 4)

    def test_unfinished_free_motion_is_not_a_supported_stop(self):
        depth = np.full(33, 0.1)
        force = np.zeros(32)
        force[0] = 2
        self.assertEqual(outcome(depth, force, 4), ("unresolved", None))
        force[-TAIL_MS * 4 :] = 0.02
        self.assertEqual(outcome(depth, force, 4), ("supported", None))
        depth[-1] += 0.03
        self.assertEqual(outcome(depth, force, 4), ("unresolved", None))
        depth[20] = 3
        self.assertEqual(outcome(depth, force, 4), ("returned", 5.0))

    def test_compiled_threshold_and_free_fall(self):
        with milli_sim.session():
            m, d, x, g, _ = specimen("nominal")
            _, depth = release(g, (80, 0, 0))
            # First flank at angle zero. At full crest, z = pitch/2 - pitch/16.
            self.assertAlmostEqual(depth, 0.05 + 0.25 - 0.5 / 16 - 0.01 / np.sqrt(3), places=6)
            self.assertGreater(release(g, (80, 0, 180))[1], depth + 0.2)
            self.assertLess(release(g, (80, 2, 0))[1], depth)
            self.assertGreater(release(g, (80, -2, 0))[1], depth)
            wide, wd, other, wg, _ = specimen("bore_100")
            np.testing.assert_array_equal(x, other)
            for model, data, gauge, offset in ((m, d, g, 0), (wide, wd, wg, 80)):
                pose, predicted = release(gauge, (offset, 0, 0))
                self.assertIsNone(predicted)
                trace = trial(model, data, x, pose, 125, "wall")
                row = metrics(*trace, step_us=125, predicted=None, **properties(model, gauge))
                self.assertEqual(row["status"], "entered")
                self.assertIsNone(row["touch_ms"])
                self.assertFalse(trace[1].any())
                t = DURATION_MS / 1000
                self.assertAlmostEqual(row["end_mm"], 4905 * t * (t + 0.000125) - HEIGHT_MM, places=5)
                self.assertAlmostEqual(row["end_radial_um"], offset)

    def test_large_offset_and_sign_error(self):
        with milli_sim.session():
            m, d, initial, g, _ = specimen("nominal")
            pose, predicted = release(g, (550, 0, 0))
            self.assertAlmostEqual(predicted, 0.05, places=6)
            trace = trial(m, d, initial, pose, 125, "wall")
            args = {"step_us": 125, "predicted": predicted, **properties(m, g)}
            row = metrics(*trace, **args)
            self.assertEqual(row["status"], "supported")
            self.assertGreater(row["impulse_z_uNs"], 350)
            self.assertLess(row["momentum_error_uNs"], 1)
            self.assertLess(row["angular_error_nNms"], 1)
            self.assertEqual(row["energy_excess_uJ"], 0)
            # A transient gain can vanish before terminal momentum is checked.
            trace[2][10, 0] = 0.2
            self.assertGreater(metrics(*trace, **args)["energy_excess_uJ"], 20)
            trace[2][10, 0] = 0
            trace[1][:, 5] *= -1
            with self.assertRaisesRegex(ArithmeticError, "momentum"):
                metrics(*trace, **args)
            with self.assertRaisesRegex(ValueError, "Unexpected screw contact"):
                trial(m, d, initial, pose, 125, "land")

    def test_native_witness_same_pre_step_contacts(self):
        with milli_sim.session():
            from fastener.sensing import ROOT, Native, load
            from runtime_paths import native_name

            if not (ROOT / native_name("measure")).is_file():
                self.skipTest("Native M3 witness has not been built")
            m, d, initial, g, _ = specimen("nominal")
            pose, predicted = release(g, (80, -2, 0))
            trace = trial(m, d, initial, pose, 125, "wall")
            row = metrics(*trace, step_us=125, predicted=predicted, **properties(m, g))
            self.assertIsNotNone(row["touch_ms"])
            mj.mj_resetData(m, d)
            load(d, initial)
            d.qpos[8:15] = pose
            d.qpos[8:11] += m.body("fixture").pos
            witness = Native(m)
            witness.reset(d)
            values = np.empty((len(trace[1]), witness.width))
            witness.measure(d, values)
            self.assertFalse(values[:, [15, 19]].any())
            # Independent C++ witness sees contact count, normal, penetration (µm) and signed Z.
            np.testing.assert_allclose(
                values[:, [16, 34, 43, 48]],
                trace[1][:, [0, 1, 2, 5]] * [1, 1, 1e6, 1],
                rtol=1e-9,
                atol=1e-10,
            )


if __name__ == "__main__":
    unittest.main()
