"""Compiled board geometry and a physical near-miss versus terminal strike."""
import unittest

import mujoco as mj
import numpy as np

from milli_panel import environment
from milli_panel.reference import plan


class InspectionTests(unittest.TestCase):
    def test_tail_pockets_and_open_drills(self):
        with environment("inspect", difficulty="hard") as env:
            env.reset(seed=31)
            s, m, d = env.scene, env.m, env.d

            def gap(a, b):
                return 1000*mj.mj_geomDistance(m, d, m.geom(a).id, m.geom(b).id, .005, None)

            # A square post corner sits opposite a vertex shared by two bore
            # facets. The clearance normal to either face is slightly smaller
            # than the radial gap to the ideal circular bore.
            clearance = (.95-.635*np.sqrt(2))*.5*np.cos(np.pi/16)
            for j in range(3):
                for pin in range(1, 7):
                    sectors = [f"bore/{j}/{pin}/{i}" for i in range(16)]
                    for name in sectors:
                        self.assertTrue(m.geom(name).contype[0])
                    if (j, pin) == (s.defect, s.pin):
                        continue  # The empty position still has a drilled cell.
                    tail = f"icsp/{j}/tail{pin}"
                    self.assertAlmostEqual(gap(tail, f"case/{j}"), .66, places=5)
                    self.assertAlmostEqual(min(gap(tail, wall) for wall in sectors),
                                           clearance, places=5)

    def test_components_touch_their_pads_and_board(self):
        with environment("inspect") as env:
            env.reset(seed=0)
            m, d = env.m, env.d

            def connected(*names):
                for first, second in zip(names, names[1:]):
                    a, b = m.geom(first).id, m.geom(second).id
                    gap = 1000*mj.mj_geomDistance(m, d, a, b, .005, None)
                    self.assertAlmostEqual(gap, 0., places=5, msg=f"{first} to {second}")

            for k in range(4):
                connected(f"mount/0/{k}", "pcb/0" if k < 2 else "laminate/0/x1")
            for side in (-1, 1):
                for k in range(3):
                    connected(f"chip/0/{k}", f"termination/0/{k}/{side}",
                              f"land/0/{k}/{side}", "pcb/0")
                for i in range(4):
                    connected("ic/0", *(f"leg/0/{i}/{side}/{k}" for k in range(3)),
                              f"land/0/ic/{i}/{side}", "laminate/0/x1")

    def test_terminal_strike_invalidates_an_otherwise_correct_sort(self):
        # The fingertip projects 6.07 mm below the TCP. Relative to the carrier
        # origin, a 20.382 mm post should first touch it at a TCP z of 26.452 mm.
        for height, hit in ((26.90, False), (26.34, True)):
            with self.subTest(height=height), environment("inspect", difficulty="hard") as env:
                env.reset(seed=2)
                from milli_living.reference import Path, yaw
                s = env.scene
                j = (s.defect+1)%3
                path = Path(env.d, env.arms, env.protocol.hz)
                for key, z, seconds in (("approach", 65., 1.4), ("lower", 28., .65),
                                        ("probe", height, .42), ("wait", height, .14),
                                        ("withdraw", 50., .38)):
                    path.move(env.arms[0], key, seconds, s.point(s.source[j]+[0, 0, z]),
                              yaw(s.yaws[j]), .001)
                for cmd in path.commands:
                    env.step(cmd)
                for cmd in plan(env):
                    _, _, done, timeout, _ = env.step(cmd)
                    if done or timeout:
                        break
                r = env.report()
                self.assertTrue(r["geometry"]["valid"] and r["grasped"] and r["lifted"])
                self.assertFalse(r["fault"])
                self.assertLess(r["good_displacement_mm"], .05)
                self.assertGreater(r["tray_margin_mm"], 9.)
                self.assertLess(r["bin_error_mm"], .1)
                self.assertEqual(r["success"], not hit)
                self.assertEqual(r["failure"], "lead_contact" if hit else "")
                trace = env.contact_trace()
                v = dict(zip(trace["columns"], trace["samples"].T))
                self.assertAlmostEqual(v["post_load_N"].max(), r["peak_post_N"])
                self.assertAlmostEqual(v["max_post_N"].max(), r["peak_single_post_N"])
                self.assertAlmostEqual(v["post_load_N"].sum()*1000/trace["hz"],
                                       r["post_impulse_mNs"])
                if hit:
                    first = r["first_post_contact"]
                    self.assertTrue(first["terminal"].startswith(f"icsp/{j}/post"))
                    i = np.flatnonzero(v["max_post_N"] >= s.layout["post_contact_limit_N"])[0]
                    self.assertAlmostEqual(first["time_s"], v["time_s"][i])
                    self.assertAlmostEqual(first["force_N"], v["max_post_N"][i])
                    self.assertEqual(v["post_load_N"][-1], 0.)
                else:
                    self.assertIsNone(r["first_post_contact"])
                    self.assertEqual(r["post_impulse_mNs"], 0.)


if __name__ == "__main__":
    unittest.main()
