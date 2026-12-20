"""The powered rollers must move the part through friction and only credit a live pick."""
import unittest

import numpy as np

from milli_panel import environment


class ConveyorTests(unittest.TestCase):
    def test_indexed_stop_with_no_pick(self):
        with environment("conveyor", difficulty="hard") as env:
            env.reset(seed=2)
            s = env.scene
            initial = s.local()
            wait = env.arms[0].read(env.d)
            for _ in range(env.protocol.horizon):
                _, _, done, timeout, _ = env.step(wait)
            self.assertTrue(timeout and not done)
            values = env.contact_trace()
            trace = dict(zip(values["columns"], values["samples"].T))
            self.assertFalse(env.report()["moving_pick"])
            self.assertAlmostEqual(trace["belt_mm"][-1], s.layout["travel_mm"], delta=.1)
            self.assertAlmostEqual(s.local()[1]-initial[1], trace["belt_mm"][-1], delta=.5)
            self.assertLess(np.max(np.abs(trace["z_mm"]-initial[2])), .05)
            self.assertLess(np.max(np.abs(trace["payload_mm_s"][-2000:])), .1)
            self.assertLessEqual(trace["drive_N"].max(), s.layout["drive_limit_N"]+1.e-8)
            self.assertGreater(trace["drive_N"].max(), 0.)

    def test_loss_of_traction_separates_part_from_rollers(self):
        with environment("conveyor", horizon=25) as env:
            env.reset(seed=2)
            s = env.scene
            initial = s.local()
            # An evaluator-side counterfactual. MuJoCo combines both surfaces'
            # coefficients, so remove tangential friction on both members.
            for name in ["payload", *s.rolls]:
                env.m.geom(name).friction[0] = 1.e-5
            for _ in range(25):
                env.step(env.arms[0].read(env.d))
            self.assertGreater(s.travel, 18.)
            self.assertLess(abs(s.local()[1]-initial[1]), .1)
            self.assertIsNone(s.last_carried)

    def test_late_pick_and_placement_do_not_count(self):
        with environment("conveyor", difficulty="hard") as env:
            env.reset(seed=1)
            from milli_living.reference import Path, yaw
            s = env.scene
            arm, = env.arms
            path = Path(env.d, env.arms, env.protocol.hz)
            start = s.source+[0, s.layout["travel_mm"], 0]
            path.move(arm, "wait", 4.7)
            for phase, duration, xyz, jaw in (
                    ("approach", 1.7, start+[0, 0, 45], .044), ("down", .5, start, .044),
                    ("close", .3, start, .019), ("lift", .56, start+[0, 0, 42], .019),
                    ("transfer", 1.2, [*s.destination, 78], .019), ("place", .68, [*s.destination, 17], .019),
                    ("open", .36, [*s.destination, 17], .043), ("settle", .36, [*s.destination, 17], .043)):
                path.move(arm, phase, duration, s.point(xyz), yaw(0), jaw)
            for action in path.commands:
                env.step(action)
            r = env.report()
            self.assertTrue(r["geometry"]["valid"] and r["lifted"])
            self.assertGreater(r["tray_margin_mm"], 0.)
            self.assertIn("bin/floor", s.supports)
            self.assertFalse(r["moving_pick"] or r["success"])


if __name__ == "__main__":
    unittest.main()
