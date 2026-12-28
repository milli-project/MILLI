"""Focused checks for the standalone retaining ring experiment."""
import unittest

import milli_sim
import mujoco as mj
import numpy as np

from tools.study_spindle import COLUMNS, prepare, reactions, simulate, summarize


class SpindleStudy(unittest.TestCase):
    def test_compiled_pair(self):
        with milli_sim.session():
            m, d, c, base = prepare(43, "convergence", "nominal", True)
            other, reference, _, negative = prepare(43, "convergence", "nominal", False)
            np.testing.assert_array_equal(d.qpos, reference.qpos)
            self.assertEqual(base["errors_um"], negative["errors_um"])
            self.assertEqual(d.ncon, 0)
            self.assertEqual(other.neq, 0)
            self.assertGreater(m.geom("retaining_lip").size[0], m.geom("channel").size[0])
            self.assertEqual(mj.mj_name2id(other, mj.mjtObj.mjOBJ_GEOM, "retaining_lip"), -1)
            self.assertAlmostEqual(m.geom("channel").size[1]*2000-c.t, base["play_mm"])
            self.assertAlmostEqual(base["stop_mm"], .216)
            self.assertAlmostEqual(base["ring_g"], 1.31029, places=4)
            self.assertGreaterEqual(base["groove_mm"], 18.87)
            self.assertLessEqual(base["groove_mm"], 19.)

    def test_shoulder_weight_and_direction(self):
        with milli_sim.session():
            m, d, c, info = prepare(73, "convergence", "short_race", True)
            self.assertAlmostEqual(info["stop_mm"], .264)
            # Return the clip to its free state on the original tray so that
            # gravity is the sole source of load on the shoulder.
            d.joint("ring").qpos[:] = mj.MjData(m).joint("ring").qpos
            for side in "pm":
                for j in range(1, c.n+1):
                    d.joint(f"arc{side}{j}").qpos[0] = 0.
            # Keep the free ring clear of its tray during this short drop.
            d.joint("ring").qpos[2] += .001
            mj.mj_step(m, d, nstep=200)
            support, *forces, overlap = reactions(m, d, np.empty(6))
            self.assertAlmostEqual(support, info["race_g"]*.00981, places=4)
            np.testing.assert_array_equal(forces, 0.)
            self.assertLess(overlap, 1.)
            self.assertFalse(d.warning.number.any())

    def test_release_precedes_pull(self):
        with milli_sim.session():
            info, trace = simulate(53, "convergence", "nominal", True, release_only=True)
        result = summarize(info, trace)
        self.assertEqual(result["steps"], 500)
        np.testing.assert_array_equal(trace[:, COLUMNS.index("pull_N")], 0.)
        self.assertIsNone(result["hold"])
        self.assertIsNone(result["end"])
        self.assertGreater(result["max_channel_N"], 28.)
        self.assertEqual(result["screen_failures"], [])

    def test_excess_load_is_not_averaged_away(self):
        data = np.zeros((120, len(COLUMNS)))
        data[:, 0] = np.arange(120)
        data[20, COLUMNS.index("channel_normal_N")] = 365.
        data[80, COLUMNS.index("penetration_um")] = 33.
        data[100, COLUMNS.index("rise_mm")] = .25
        result = summarize({"stop_mm": .216, "step_us": 1000}, data)
        self.assertEqual(result["screen_failures"], ["ring_load", "overlap"])
        self.assertEqual(result["first_overtravel_ms"], 100.)
        self.assertEqual(result["hold"]["penetration_um"], 0.)
        self.assertEqual(result["peak_ms"], 80.)


if __name__ == "__main__":
    unittest.main()
