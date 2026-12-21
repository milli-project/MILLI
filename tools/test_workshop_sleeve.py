"""Compiled fit, unforced pickup, drop and wrong-shaft controls."""
import unittest

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from milli_panel import environment
from milli_panel.reference import plan


class SleeveTests(unittest.TestCase):
    def test_through_bore_and_minimum_play_against_compiled_meshes(self):
        masses = []
        for level, clearance in (("easy", .6), ("nominal", .3), ("hard", .15)):
            with self.subTest(level=level), environment("sleeve", difficulty=level) as env:
                from milli_panel.workshop.sleeve import N, STEP, margin_mm
                obs, _ = env.reset(seed=2)
                self.assertNotIn("goal_mm", obs)
                m, s = env.m, env.scene
                self.assertEqual(s.radial, clearance)
                self.assertEqual(len(s.flange), N)
                masses.append(m.body_mass[s.target_id])
                # Probe individual isolated configurations, never a running trial.
                d = mj.MjData(m)
                pin = m.geom("spindle/shaft").id
                bore = [m.geom(f"sleeve/barrel{i}").id for i in range(N)]
                for yaw, x in ((STEP/2, 0.), (0., .09), (STEP/2, clearance+.04)):
                    center = s.dest+[x, 0., 0.]
                    rot = Rotation.from_euler("z", yaw)
                    q = d.joint("sleeve/free").qpos
                    q[:3] = s.point(center)
                    q[3:] = np.roll(rot.as_quat(), 1)
                    mj.mj_forward(m, d)
                    distance = 1000*min(mj.mj_geomDistance(m, d, pin, g, .003, None) for g in bore)
                    analytic = margin_mm(s.dest, center, rot.as_matrix(), clearance)
                    self.assertAlmostEqual(distance, analytic, delta=2.e-5)
                    if x == 0.:
                        self.assertAlmostEqual(distance, clearance, delta=2.e-5)
                        self.assertFalse(any(pin in pair for pair in d.contact.geom))
                    if x > clearance:
                        self.assertLess(distance, 0.)
        self.assertTrue(.039 < masses[0] < masses[1] < masses[2] < .046)

    def test_seating_requires_supported_flange_on_correct_pin(self):
        with environment("sleeve", difficulty="hard") as env:
            for negative in (False, True):
                env.reset(seed=2)
                for action in plan(env, negative):
                    _, _, done, timeout, _ = env.step(action)
                    if done or timeout:
                        break
                r = env.report()
                self.assertTrue(r["geometry"]["valid"])
                self.assertFalse(r["fault"] or r["failure"])
                self.assertTrue(r["lifted"] and r["engaged"] and r["guided_to_seat"])
                self.assertEqual(r["wrong_seat"], negative)
                self.assertEqual(r["success"], not negative)
                self.assertAlmostEqual(r["face_support_N"], r["weight_N"], delta=.003)
                self.assertLess(abs(r["face_gap_mm"]), .02)
                self.assertAlmostEqual(r["engagement_mm"], 22.)
                self.assertLess(r["last_grip_gap_mm"], .8)
                self.assertEqual(r["goal_margin_mm"] > 0, not negative)
                trace = env.contact_trace()
                samples = dict(zip(trace["columns"], trace["samples"].T))
                self.assertEqual(samples["engagement_mm"][0], 0.)
                self.assertAlmostEqual(samples["pin_normal_N"].sum()/trace["hz"],
                                       r["pin_impulse_Ns"])
                self.assertGreater(min(samples["face_support_N"][-400:]), .5*r["weight_N"])

    def test_identical_offset_commands_measure_contact_guidance(self):
        # The 0.35 mm X error fits the easy bore without touching the pin.
        # The hard bore can seat only by moving sideways relative to the jaws.
        controls = []
        for level in ("easy", "hard"):
            with environment("sleeve", difficulty=level) as env:
                from milli_panel.workshop.sleeve import trajectory
                env.reset(seed=2)
                actions = trajectory(env, False, offset_mm=.35)
                controls.append(actions)
                for u in actions:
                    _, _, done, timeout, _ = env.step(u)
                    if done or timeout:
                        break
                r = env.report()
                self.assertTrue(r["success"])
                self.assertGreater(r["goal_margin_mm"], 0.)
                if level == "easy":
                    self.assertLess(r["peak_pin_N"], .01)
                    self.assertGreater(r["radial_error_mm"], .25)
                else:
                    self.assertGreater(r["peak_pin_N"], 1.)
                    self.assertGreater(r["pin_impulse_Ns"], .1)
                    self.assertLess(r["radial_error_mm"], .17)
        np.testing.assert_array_equal(*controls)

    def test_opening_above_the_pin_is_not_insertion(self):
        with environment("sleeve", difficulty="hard") as env:
            env.reset(seed=2)
            actions = plan(env)
            # Stop above the lead-in, then replay only the physical jaw opening.
            for a in actions[:round(4.66*env.protocol.hz)]:
                env.step(a)
            self.assertTrue(env.scene.lifted)
            opening = actions[-round(.76*env.protocol.hz):].copy()
            opening[:, :-1] = a[:-1]
            for u in opening:
                _, _, done, timeout, _ = env.step(u)
                if done or timeout:
                    break
            r = env.report()
            self.assertFalse(r["success"] or r["guided_to_seat"])
            self.assertEqual(r["failure"], "dropped_sleeve")


if __name__ == "__main__":
    unittest.main()
