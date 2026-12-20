"""Physics, scoring, replay and policy boundaries for the PiPER workcells."""
import unittest

import numpy as np

from milli_panel import environment, workshop
from milli_panel.__main__ import trial
from milli_panel.reference import plan
from milli_panel.workshop.vision import locate


class WorkshopTests(unittest.TestCase):
    def test_positive_and_targeted_negative_controls(self):
        for task in workshop.TASKS:
            for negative in (False, True):
                with self.subTest(task=task, negative=negative):
                    row = trial(task, "hard", 2, negative)
                    self.assertTrue(row["passed"], row["report"])
                    self.assertEqual(row["report"]["success"], not negative)
                    self.assertEqual(row["specification"]["version"], workshop.VERSION)
                    self.assertTrue(row["report"]["geometry"]["valid"])

    def test_mechanical_stop_rejects_overload_without_penetration(self):
        with environment("dial", difficulty="hard") as env:
            env.reset(seed=1)
            from milli_living.reference import Path, yaw
            path = Path(env.d, env.arms, env.protocol.hz)
            for label, seconds, z, jaw, angle in (
                    ("approach", 1.35, 89, .043, 0), ("descend", .5, 39, .043, 0),
                    ("close", .35, 39, .012, 0), ("turn", 1.6, 39, .012, 1.52)):
                path.move(env.arms[0], label, seconds, env.scene.point([0, 0, z]), yaw(angle), jaw)
            for cmd in path.commands:
                env.step(cmd)
            r = env.report()
            self.assertTrue(r["geometry"]["valid"])
            self.assertEqual(r["failure"], "over_torque")
            self.assertGreater(r["peak_torque_Nm"], .13)
            self.assertAlmostEqual(r["angle_deg"], np.degrees(1.45), delta=.2)

    def test_work_increases_with_brake_resistance(self):
        values = []
        for level in ("easy", "nominal", "hard"):
            r = trial("dial", level, 2)["report"]
            self.assertTrue(r["success"])
            self.assertAlmostEqual(r["driven_deg"], r["angle_deg"], delta=.2)
            values.append(r["work_J"])
        self.assertTrue(0 < values[0] < values[1] < values[2])

    def test_cable_bends_and_crosses_from_near_side(self):
        with environment("thread", difficulty="hard") as env:
            obs, _ = env.reset(seed=0)
            self.assertNotIn("qpos", obs)
            self.assertNotIn("placement", env.interface().calibration)
            self.assertLess(env.scene.tip()[0], -6)
            self.assertEqual(len(env.scene.bends), 10)
            for action in plan(env):
                _, _, done, timeout, _ = env.step(action)
                if done or timeout:
                    break
            r = env.report()
            self.assertTrue(r["through_eye"])
            self.assertGreater(r["max_bend_deg"], 5.)
            self.assertGreater(r["tip_mm"][0], 18)
            trace = env.contact_trace()
            self.assertEqual(len(trace["samples"]), r["ticks"])
            self.assertEqual(trace["hz"], 2000)
            self.assertAlmostEqual(trace["samples"][:, 4].sum()/2000, r["grip_impulse_Ns"])
            self.assertAlmostEqual(trace["samples"][-1, 0], r["elapsed_s"])
            env.reset(seed=0)
            self.assertEqual(len(env.contact_trace()["samples"]), 0)
            self.assertFalse(env.report()["through_eye"])

    def test_pull_requires_material_to_pass_the_exit_face(self):
        r = trial("pull", "hard", 0)["report"]
        self.assertGreaterEqual(r["drawn_links"], 4)
        self.assertGreater(r["peak_eye_N"], 0.)
        events = [e["event"] for e in r["events"] if e["event"].startswith("link/")]
        self.assertGreaterEqual(len(set(events)), r["drawn_links"])

    def test_friction_transports_ungrasped_free_body(self):
        with environment("conveyor", difficulty="nominal", horizon=25) as env:
            env.reset(seed=2)
            initial = env.scene.local()
            command = env.arms[0].read(env.d)
            for _ in range(25):
                env.step(command)
            report = env.report()
            self.assertGreater(report["belt_mm"], 18.)
            self.assertAlmostEqual(report["belt_mm"], env.scene.local()[1]-initial[1], delta=.5)
            self.assertFalse(report["moving_pick"] or report["success"])
            self.assertEqual(report["peak_grip_N"], 0.)

    def test_socket_recovery_requires_all_phases(self):
        r = trial("recover", "hard", 3)["report"]
        self.assertEqual([e["event"] for e in r["events"]], ["grasp", "withdrawn", "aligned"])
        self.assertAlmostEqual(r["depth_mm"], 24, delta=.5)
        self.assertLess(r["peak_socket_N"], 10.)

    def test_inspection_ambiguity_is_never_guessed(self):
        with self.assertRaisesRegex(ValueError, "fiducials"):
            locate(np.zeros((240, 320, 3), dtype=np.uint8), {}, [0, 0])


if __name__ == "__main__":
    unittest.main()
