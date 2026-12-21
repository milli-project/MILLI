"""Independent load-path checks on the dial's actual MuJoCo contact samples."""
import unittest

import mujoco as mj
import numpy as np

from milli_panel import environment
from milli_panel.reference import plan


class DialTests(unittest.TestCase):
    def test_stop_pins_physically_limit_both_directions(self):
        with environment("dial", difficulty="hard") as env:
            env.reset(seed=2)
            m = env.m
            d = mj.MjData(m)
            for sign in (-1, 1):
                lug, pin = m.geom("lug").id, m.geom(f"endstop/{sign}").id
                for clearance in (1., 0.):
                    d.joint("shaft").qpos[:] = sign*(env.scene.layout["travel_rad"]-np.deg2rad(clearance))
                    mj.mj_forward(m, d)
                    gap = 1000*mj.mj_geomDistance(m, d, lug, pin, .005, None)
                    if clearance:
                        self.assertGreater(gap, .5)
                    else:
                        self.assertAlmostEqual(gap, 0., delta=.001)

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


class IndexTests(unittest.TestCase):
    def test_compiled_ball_contacts_both_flanks_and_clears_the_crest(self):
        for level, count in zip(("easy", "nominal", "hard"), (12, 18, 24)):
            with self.subTest(level=level), environment("index", difficulty=level) as env:
                env.reset(seed=1)
                s, m = env.scene, env.m
                self.assertEqual(s.teeth, count)
                ball = m.geom("detent/ball").id
                cam = [m.geom(f"cam/{i}").id for i in range(count)]
                # Only this separate static metrology data is posed by hand.
                # The two commanded trials below start at their natural reset.
                d = mj.MjData(m)
                for angle, lift, contacts in ((0., 0., 2), (.5*s.pitch, s.rise, 1)):
                    d.joint("shaft").qpos[:] = np.deg2rad(angle)
                    d.joint("follower").qpos[:] = lift*.001
                    mj.mj_forward(m, d)
                    dist = np.array([mj.mj_geomDistance(m, d, ball, i, .05, None) for i in cam])*1000
                    self.assertEqual(int((abs(dist) < .00001).sum()), contacts)
                    self.assertGreaterEqual(float(min(dist)), -.00001)
                # Steel sphere and cylindrical shaft, in SI.
                mass = 7850*np.pi*(4*.0025**3/3 + .00165**2*.01)
                self.assertAlmostEqual(m.body("plunger").mass[0], mass, places=9)

    def test_correct_angle_with_broken_spring_cannot_score(self):
        tape = None
        for broken in (False, True):
            with self.subTest(broken=broken), environment("index", difficulty="hard") as env:
                env.reset(seed=1)
                if not broken:
                    tape = plan(env)
                else:
                    # A failed spring transmits no load. Reuse the exact joint
                    # commands and leave all inertia, damping and contact intact.
                    env.m.jnt_stiffness[env.m.joint("follower").id] = 0.
                for cmd in tape:
                    _, _, done, timeout, _ = env.step(cmd)
                    if done or timeout:
                        break
                r = env.report()
                self.assertTrue(r["geometry"]["valid"] and r["grasped"])
                self.assertFalse(r["failure"] or r["fault"])
                self.assertLess(r["error_deg"], .01)
                self.assertEqual(r["detent_engaged"], not broken)
                self.assertEqual(r["success"], not broken)
                trace = env.contact_trace()
                v = dict(zip(trace["columns"], trace["samples"].T))
                if broken:
                    self.assertGreater(v["ball_lift_mm"][-1], 1.)
                    self.assertEqual(v["cam_normal_N"][-1], 0.)
                    self.assertTrue((v["spring_N"] == 0).all())
                else:
                    self.assertEqual(r["crests_crossed"], abs(r["goal_index"]))
                    self.assertAlmostEqual(r["peak_lift_mm"], env.scene.rise, delta=.05)
                    self.assertLess(r["peak_cam_penetration_mm"], .05)
                    self.assertTrue(v["detent_engaged"][-400:].all())
                    # mj_step evaluates the spring at the pre-integration pose.
                    np.testing.assert_allclose(v["spring_N"][1:],
                                               env.scene.preload + env.scene.k*.001*v["ball_lift_mm"][:-1],
                                               atol=1.e-9)
                    self.assertAlmostEqual(v["opposed_grip_N"][-1], 0.)

    def test_adjacent_position_is_a_real_stable_detent(self):
        from milli_panel.__main__ import trial
        result = trial("index", "hard", 2, negative=True)
        r = result["report"]
        self.assertTrue(result["passed"] and r["detent_engaged"])
        self.assertEqual(r["crests_crossed"], abs(r["detent_index"]))
        self.assertAlmostEqual(r["error_deg"], 15., delta=.01)
        self.assertFalse(r["success"] or r["failure"])


if __name__ == "__main__":
    unittest.main()
