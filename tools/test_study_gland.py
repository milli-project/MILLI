"""Regression tests for the isolated curved O-ring slide."""
import unittest

import milli_sim
import numpy as np

from tools.study_gland import blank_summary, fixture


class SealSlide(unittest.TestCase):
    def test_offset_changes_only_slide_position(self):
        with milli_sim.session():
            x, p, meta = fixture(10601, "aligned", "full")
            y, q, other = fixture(10601, "r070", "full")
            self.assertEqual(meta["profile_mm"], other["profile_mm"])
            self.assertAlmostEqual(np.hypot(q.dx, q.dy), .7)
            self.assertAlmostEqual(p.dx, 0.)
            self.assertAlmostEqual(p.dy, 0.)
            self.assertEqual(x.d.ncon, 0)
            self.assertEqual(x.c.n, 40)
            self.assertEqual(x.c.subarc, 3)
            self.assertEqual(x.c.n*x.c.subarc, sum(x.m.geom_contype == 1))
            np.testing.assert_array_equal(x.d.qpos, y.d.qpos)
            np.testing.assert_array_equal(x.m.geom_size, y.m.geom_size)
            np.testing.assert_allclose(y.d.site("face").xpos*1000, [q.dx, q.dy, p.start])
            self.assertAlmostEqual(meta["installed_id_stretch_pct"], 3.2)
            plate = meta["profile_mm"]
            self.assertAlmostEqual(plate["top"]-plate["bottom"], 3.3, places=5)
            self.assertAlmostEqual(plate["bore"], 12.9)
            self.assertAlmostEqual(x.m.geom("cord0").size[0]*2000, 2.5)

    def test_return_changes_only_after_hold(self):
        with milli_sim.session():
            from pistongland.sleeve import Rig

            x, p, normal = fixture(10537, "aligned", "full")
            y, q, slow = fixture(10537, "aligned", "full", leave_ms=664)
            self.assertEqual(normal["model"], slow["model"])
            a, b = list(Rig.profile(x, p)), list(Rig.profile(y, q))
            i = next(i for i, (phase, _) in enumerate(a) if phase == "back")
            self.assertEqual(a[:i], b[:i])
            self.assertEqual(len(b)-len(a), 332)
            self.assertEqual(a[-1], b[-1])

    def test_return_force_counts_a_single_bad_tick(self):
        from types import SimpleNamespace

        data = np.zeros((100, 3))
        data[17] = (4.63, 38., 14.)
        s = blank_summary("probe", 1, SimpleNamespace(step=10., dt=1.e-5),
                          data, ["lead", "upper"])
        self.assertEqual(s["over_steps"], 1)
        self.assertEqual(s["peak_N"], 52.)
        self.assertAlmostEqual(s["peak_ms"], .17)
        self.assertEqual(s["peak_components_N"]["upper"], 14.)

    def test_free_drop_is_supported_by_cone(self):
        with milli_sim.session():
            x, p, _ = fixture(10607, "r070", "full")
            c = x.c
            x.d.ctrl[0] = c.gravity*(p.mass+8*c.pusher_mass)/p.kp
            samples = np.empty((round(.035/c.dt), x.meter.width))
            x.meter.advance(x.d, samples)
            self.assertEqual(samples[0, 34], 0.)
            self.assertGreater(samples[:, 34].max(), .001)
            np.testing.assert_array_equal(samples[:, [36, 38, 40, 48, 76, 79]], 0.)
            self.assertAlmostEqual(samples[-500:, 35].mean()/(c.mass*c.gravity), 1., delta=.11)
            self.assertFalse(x.d.warning.number.any())


if __name__ == "__main__":
    unittest.main()
