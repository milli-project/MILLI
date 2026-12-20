"""Independent load-path checks on the dial's actual MuJoCo contact samples."""
import unittest

import numpy as np

from milli_panel import environment
from milli_panel.reference import plan


class DialTests(unittest.TestCase):
    def test_off_center_push_moves_the_dial_but_cannot_score(self):
        with environment("dial", difficulty="hard") as env:
            env.reset(seed=1)
            from milli_living.reference import Path, yaw
            path = Path(env.d, env.arms, env.protocol.hz)
            # Approach with closed jaws and push one face off-axis. No stroke
            # override, finger teleport or write to the shaft is needed.
            for label, seconds, y, z in (("approach", 1.35, -19, 89),
                                         ("descend", .5, -19, 39), ("push", .3, -5, 39)):
                path.move(env.arms[0], label, seconds, env.scene.point([14, y, z]), yaw(0.), .001)
            for cmd in path.commands:
                env.step(cmd)
            report = env.report()
            self.assertTrue(report["geometry"]["valid"])
            self.assertFalse(report["success"])
            self.assertEqual(report["failure"], "unpinched_rotation")
            self.assertGreater(report["unpinched_deg"], 10.)
            self.assertAlmostEqual(report["driven_deg"], 0.)

    def test_signed_contact_work_matches_dissipation_in_both_directions(self):
        directions = set()
        for seed in (1, 2):
            with self.subTest(seed=seed), environment("dial", difficulty="hard") as env:
                env.reset(seed=seed)
                for cmd in plan(env):
                    _, _, done, timeout, _ = env.step(cmd)
                    if done or timeout:
                        break
                report = env.report()
                self.assertTrue(report["success"])
                trace = env.contact_trace()
                cols = dict(zip(trace["columns"], trace["samples"].T))
                angle = np.deg2rad(cols["angle_deg"])
                directions.add(np.sign(angle[-1]))
                ds = np.diff(angle, prepend=0.)
                measured = cols["torque_Nm"] @ ds
                # At rest at both ends, the net change of rotational kinetic
                # energy is negligible. Friction and damper dissipate the input.
                params = env.scene.layout
                expected = (params["friction_Nm"]*np.abs(ds).sum()
                            + params["damping_Nms"]*(ds @ ds)*trace["hz"])
                self.assertAlmostEqual(measured, expected, delta=expected*.01)
                self.assertAlmostEqual(report["work_J"], measured)
                self.assertLess(report["unpinched_deg"], .1)
                self.assertGreater(cols["opposed_grip_N"].max(), params["min_face_N"])
                self.assertEqual(cols["opposed_grip_N"][-1], 0.)
        self.assertEqual(directions, {-1, 1})


if __name__ == "__main__":
    unittest.main()
