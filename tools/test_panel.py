"""Clock, contact, protocol and end-to-end controls for the opt-in panel suite."""
import unittest

import numpy as np

from milli_panel import environment, LEVELS, TASKS
from milli_panel.__main__ import trial
from milli_panel.probe import paired
from milli_panel.reference import plan
from milli_panel.rules import Judge, KEYS


class TimingTests(unittest.TestCase):
    def setUp(self):
        self.dt = .0005
        self.down = {"red": {"right"}, "blue": {"left"}}

    def new(self, task, order):
        self.judge = Judge(task, LEVELS["nominal"], order, 18, self.dt)

    def run_samples(self, count, keys=(), hands=None, position=0., speed=0.):
        depths = {k: 4. if k in keys else 0. for k in KEYS}
        if hands is None:
            hands = {k: self.down[k] for k in keys}
        for _ in range(count):
            self.judge.sample(depths, position, speed, hands, float(len(hands)))

    def test_actuation_requires_finger_load_and_full_release(self):
        self.new("select", ["red"])
        self.run_samples(500, ["red"], {})
        self.assertFalse(self.judge.latched)
        self.run_samples(120, ["red"])
        self.assertTrue(self.judge.latched)
        self.run_samples(100, hands={"red": {"right"}})
        self.run_samples(99)
        self.assertFalse(self.judge.report()["success"])
        self.assertEqual(self.judge.report(), self.judge.report())
        self.run_samples(1)
        self.assertTrue(self.judge.report()["success"])

    def test_no_accumulating_short_holds_or_reusing_one_press(self):
        self.new("hold", ["red"])
        for _ in range(3):
            self.run_samples(1000, ["red"])
            self.run_samples(200)
        self.assertFalse(self.judge.report()["success"])
        self.new("double", ["red", "red"])
        self.run_samples(2200, ["red"])
        self.run_samples(100)
        self.assertEqual(self.judge.completed, 1)
        self.run_samples(1601)
        self.assertEqual(self.judge.failure, "double_timeout")

    def test_wrong_order_latches(self):
        self.new("sequence", ["red", "blue"])
        for key in ("blue", "red", "blue"):
            self.run_samples(200, [key])
            self.run_samples(200)
        self.assertEqual(self.judge.failure, "wrong_key")
        self.assertFalse(self.judge.report()["success"])

    def test_park_requires_contact_release_speed_and_continuity(self):
        self.new("confirm", ["red"])
        self.run_samples(500, position=18)
        self.run_samples(500, hands={"slider": {"right"}}, position=18)
        self.run_samples(500, position=18, speed=1.1)
        self.run_samples(399, position=18)
        self.assertFalse(self.judge.slider_ready)
        self.run_samples(1, position=18)
        self.assertTrue(self.judge.slider_ready)
        self.run_samples(1, position=20.01)
        self.assertEqual(self.judge.failure, "slider_disturbed")

    def test_dual_requires_distinct_hands_and_continuous_overlap(self):
        keys = ["red", "blue"]
        self.new("interlock", keys)
        self.run_samples(601, keys, {k: {"right"} for k in keys})
        self.assertEqual(self.judge.failure, "interlock_timeout")
        self.new("interlock", keys)
        self.run_samples(400, keys)
        self.run_samples(1, keys, {"red": {"right"}})
        self.run_samples(599, keys)
        self.assertFalse(self.judge.latched)
        self.run_samples(1, keys)
        self.assertTrue(self.judge.latched)
        self.new("interlock", keys)
        self.run_samples(400, keys)
        self.run_samples(1, ["red"])
        self.assertEqual(self.judge.failure, "interlock_broken")


class PanelTests(unittest.TestCase):
    def test_reference_and_physical_negative_control_per_task(self):
        for task in TASKS:
            for negative in (False, True):
                with self.subTest(task=task, negative=negative):
                    row = trial(task, "easy", 1, negative)
                    self.assertTrue(row["passed"], row["report"])
                    self.assertEqual(row["report"]["success"], not negative)

    def test_matched_draws_and_observation_boundary(self):
        placements = []
        for difficulty in LEVELS:
            with environment("sequence", difficulty=difficulty, language="en") as env:
                obs, _ = env.reset(seed=4)
                self.assertTrue(env.observation_space.contains(obs))
                self.assertNotIn("qpos", obs)
                self.assertNotIn("placement", env.interface().calibration)
                self.assertEqual(env.interface().task_id, "panel/sequence")
                layout = env.specification()["random_layout"]["placement"]
                self.assertEqual(layout.pop("difficulty"), difficulty)
                self.assertEqual(layout.pop("parameters")["width"], LEVELS[difficulty].width)
                placements.append(layout)
        self.assertEqual(placements[0], placements[1])
        self.assertEqual(placements[1], placements[2])

    def test_fixed_undershoot_separates_slider_tolerances(self):
        row = paired("slide", 0, dict(undershoot_mm=1.5))
        reports = [r["report"] for r in row["results"].values()]
        self.assertEqual([r["success"] for r in reports], [True, True, False])
        self.assertTrue(all(r["geometry"]["valid"] for r in reports))
        for report in reports:
            self.assertAlmostEqual(report["error_mm"], 1.5, delta=.2)

    def test_zero_motion_policy_via_standard_harness(self):
        with environment("interlock", horizon=3, command="delta_tool") as env:
            from precisionbench import Harness
            from precisionbench.evaluation import factory
            env.prepare(10)
            policy = factory("hold")(env.interface())
            report = Harness(env, policy).run(10)["metrics"]
            self.assertFalse(report["success"])
            self.assertTrue(report["geometry"]["valid"])
            self.assertEqual(report["peak_control_N"], 0.)
            self.assertEqual(report["ticks"], 120)

    def test_replay_and_force_integral(self):
        with environment("confirm", hz=20, difficulty="hard") as env:
            env.reset(seed=3)
            actions = plan(env)
            results = []
            for repetition in range(2):
                if repetition:
                    env.reset(seed=3)
                for action in actions:
                    _, _, done, timeout, _ = env.step(action)
                    if done or timeout:
                        break
                report = env.report()
                trace = env.contact_trace()
                self.assertTrue(report["success"])
                samples = trace["samples"]
                self.assertEqual(len(samples), report["ticks"])
                self.assertEqual(trace["hz"], 2000)
                self.assertAlmostEqual(samples[-1, 0], report["elapsed_s"])
                loads = samples[:, -4:].sum(axis=1)
                self.assertAlmostEqual(loads.sum()/trace["hz"], report["normal_impulse_Ns"])
                self.assertAlmostEqual(loads.max(), report["peak_control_N"])
                results.append(samples)
            np.testing.assert_array_equal(*results)


if __name__ == "__main__":
    unittest.main()
