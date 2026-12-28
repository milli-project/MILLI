"""Reproduction checks for the two torque-limited opening fixtures."""
import json
from pathlib import Path
import unittest

import numpy as np

from tools.study_furniture_opening import BRAKES, RELEASE, drive, ramp


class HouseholdOpening(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(__file__).resolve().parents[1]/"docs/realism/studies/furniture-opening.json"
        cls.rows = json.loads(path.read_text())

    def test_actuator_limits_and_release(self):
        self.assertEqual(ramp(.8, .8, 1.45), 0)
        self.assertEqual(ramp(2.8, .8, 1.45), 1)
        for cabinet in (True, False):
            for cap in (.40, .54):
                for t in (.4, 1., 2.4, RELEASE, 3.):
                    a, b = drive(t, [0., -.4], [0., 0.], True, cabinet, cap)
                    self.assertEqual(a, 0.)
                    self.assertEqual(b, cap if .8 <= t < RELEASE else 0.)

    def test_contents_latch_and_collision_controls(self):
        self.assertEqual(len(self.rows), 60)
        for r in self.rows:
            self.assertTrue(all(r["retained"]) and all(r["off_desk"]))
            self.assertEqual(r["step_s"]*r["steps"], 3.6)
            m = r["metrics"]
            if r["latched"]:
                self.assertLess(m["opening_peak_deg"], 1.)
                self.assertIsNone(m["first_40_ms"])
            else:
                self.assertGreater(m["rotor_before_opening_deg"], 80.)
            if r["cell"] == "cabinet-stocked" and not r["latched"]:
                if r["seed"] == 13 or r["raised"]:
                    self.assertEqual(m["max_arm_N"], 0.)
                    self.assertGreater(m["steady_deg"], 59.)
                else:
                    self.assertGreater(m["max_arm_N"], 0.)
                    self.assertLess(m["steady_deg"], 59.)
                    self.assertLess(abs(m["steady_Nm"] + m["steady_arm_Nm"]), .002)

    def test_opposing_moment_and_hold(self):
        for r in self.rows:
            if r["cell"] != "chest-stocked" or r["latched"]:
                continue
            m = r["metrics"]
            if "brake" not in r:
                self.assertLess(abs(m["steady_Nm"]+m["steady_gravity_Nm"]), .002)
                self.assertLess(m["released_deg"], 1.)
                continue
            b = r["brake"]
            spec = BRAKES[b["grade"]]
            self.assertAlmostEqual(b["rated_Nm"], spec)
            self.assertLessEqual(b["peak_Nm"], spec+1e-8)
            self.assertLess(b["friction_work_mJ"], 0.)
            holds = b["grade"] == "nominal" or (b["grade"] == "high" and r["hinge_capacity_Nm"] == .54)
            self.assertEqual(b["holds_40"], holds)
            if holds:
                self.assertGreater(m["released_deg"], 55.)

    def test_replayed_visibility_is_not_a_success_condition(self):
        for r in self.rows:
            views = r["visible"]
            if not views:
                continue
            self.assertEqual(len(views), 8)
            target = r["contents"][0]
            self.assertEqual(views[0]["pixels"][target], 0)
            if not r["latched"]:
                self.assertGreater(views[4]["pixels"][target], 0)
