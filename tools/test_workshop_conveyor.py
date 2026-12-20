"""The powered rollers must move the part through friction and only credit a live pick."""
import unittest

import numpy as np

from milli_panel import environment


class ConveyorTests(unittest.TestCase):
    def test_each_steel_journal_meets_an_aligned_fixed_bushing(self):
        with environment("conveyor", horizon=8) as env:
            env.reset(seed=2)
            m, d, s = env.m, env.d, env.scene
            bearing = d.geom("bearing/0/-1").xmat.copy()
            shaft = d.geom("spindle_tip/0/-1").xmat.copy()
            for _ in range(6):
                env.step(env.arms[0].read(d))
            np.testing.assert_array_equal(bearing, d.geom("bearing/0/-1").xmat)
            self.assertGreater(np.linalg.norm(shaft-d.geom("spindle_tip/0/-1").xmat), .1)
            # Walk out along each axis. Adjacent exposed surfaces must meet at
            # their end faces. The shaft's enclosed span equals the rail width.
            for j in range(s.layout["roller_count"]):
                roll = d.geom(f"roller/{j}")
                for side in (-1, 1):
                    end = m.geom(f"roller/{j}").size[1]
                    for name in ("hub", "journal", "guide", "bearing", "seal", "spindle_tip"):
                        rail = name == "guide"
                        key = f"guide/{side}" if rail else f"{name}/{j}/{side}"
                        g = d.geom(key)
                        if not rail:
                            np.testing.assert_allclose(g.xpos[1:], roll.xpos[1:], atol=1.e-12)
                            np.testing.assert_allclose(g.xmat.reshape(3, 3)[:, 2], [1, 0, 0], atol=1.e-12)
                        x = side*(g.xpos[0]-roll.xpos[0])
                        half = m.geom(key).size[0 if rail else 1]
                        self.assertAlmostEqual(x-half, end, delta=1.e-10)
                        end = x+half
                    self.assertAlmostEqual(2000*end, s.layout["shaft_length_mm"], places=7)

    def test_composite_roller_and_payload_inertia(self):
        with environment("conveyor") as env:
            env.reset(seed=2)
            m = env.m
            # SI volume integrals of the shaft, core annulus and tread annulus.
            lo = np.array([0., 1., 3.15])*.001
            hi = np.array([1., 3.15, 3.8])*.001
            length = np.array([90.4, 75.5, 74.])*.001
            volume = np.pi*(hi**2-lo**2)*length
            mass = volume*[7850., 2700., 1150.]
            axial = mass @ ((lo**2+hi**2)/2)
            transverse = mass @ ((3*(lo**2+hi**2)+length**2)/12)
            roller = m.body("roll/0")
            self.assertAlmostEqual(roller.mass.item(), mass.sum(), places=10)
            np.testing.assert_allclose(roller.inertia, [axial, transverse, transverse], rtol=1.e-9)
            # Housing, gasket, lid, film and four screw heads in mm and kg.
            stock = np.array([28*24*20, 25.5*20.5*.5, 26*21*2.5, 15*10*.4, 4*np.pi*1.25**2*.98])
            weights = stock*[2700., 1220., 2700., 1380., 7850.]*1.e-9
            part = m.body("part")
            self.assertAlmostEqual(part.mass.item(), weights.sum(), places=10)
            z = weights @ [-2., 8.25, 9.75, 11.2, 11.49]/weights.sum()
            np.testing.assert_allclose(part.ipos, [0., 0., z*.001], atol=1.e-12)
            self.assertLess(z, 0.)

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
