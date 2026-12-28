"""Checks for the independent open-end zipper bench."""

import unittest
from contextlib import closing

import mujoco as mj
import numpy as np

import milli_sim
from tools.study_zipper import (
    FIELDS,
    HZ,
    check_report,
    contact_on,
    locked,
    plan_for,
    summarize,
)


class ZipperStudy(unittest.TestCase):
    def test_contact_sign_against_solver_in_rotated_frame(self):
        model = mj.MjModel.from_xml_string("""
        <mujoco><worldbody>
          <body><joint type="slide" axis="1 0 0"/><geom size=".01"/></body>
          <body pos=".019 0 0"><joint type="slide" axis="1 0 0"/><geom size=".01"/></body>
        </worldbody></mujoco>""")
        data = mj.MjData(model)
        mj.mj_forward(model, data)
        self.assertEqual(data.ncon, 1)
        wrench = np.empty(6)
        mj.mj_contactForce(model, data, 0, wrench)
        local = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        self.assertGreater(data.qfrc_constraint[1], 0.0)
        for i in (0, 1):
            force = contact_on(data.contact[0], i, wrench, local)
            np.testing.assert_allclose(
                force, [0.0, data.qfrc_constraint[i], 0.0], atol=1e-10
            )

    def test_strict_lock_intervals(self):
        samples = np.zeros((6, len(FIELDS) + 36))
        samples[:, len(FIELDS) : len(FIELDS) + 18] = 4.7
        samples[:2, len(FIELDS)] = [4.05, 5.36]
        samples[2:4, -1] = [-0.115, 0.115]
        samples[4:, -1] = [-0.114, 0.114]
        np.testing.assert_array_equal(
            locked(samples).all(axis=1), [False, False, False, False, True, True]
        )

    def test_dwell_checks_more_than_endpoint(self):
        samples = np.zeros((360, len(FIELDS) + 36))
        samples[:, 0] = 130.0
        samples[:, len(FIELDS) : len(FIELDS) + 18] = 4.5
        report = {
            "geometry": {"steps": 360, "valid": True, "mesh": {"valid": True}},
            "dt": 0.0005,
            "inserted": True,
            "stable_s": 0.18,
            "task_complete": True,
            "success": True,
            "strict": True,
            "n_closed": 18,
            "slider_mm": 130.0,
            "released": True,
        }
        check_report(report, samples)
        for col, value in [(0, 128.9), (2, 0.58), (3, 0.63), (-1, 0.115)]:
            changed = samples.copy()
            changed[-357, col] = value
            with self.assertRaisesRegex(ValueError, "unstable"):
                check_report(report, changed)
        report["geometry"]["mesh"]["valid"] = False
        with self.assertRaisesRegex(ValueError, "geometry"):
            check_report(report, samples)

    def test_pull_is_distinct_from_release(self):
        samples = np.zeros((80, len(FIELDS) + 36))
        phases = np.array(["pull", "release"])
        samples[:40, 5] = 2.0
        samples[40:, 5] = 50.0
        samples[:39, 8] = 0.3
        samples[40:, 7] = 0.2
        report = {
            "dt": 0.0005,
            "ticks": 80,
            "closed": [False] * 18,
            "n_closed": 0,
            "slider_mm": 0.0,
            "pin_xy_mm": [0.0, 0.0],
            "strict": False,
        }
        result = summarize(samples, phases, report)
        self.assertEqual(result["axial_peak_N"], 2.0)
        self.assertEqual(result["lever_s"], 0.0195)
        self.assertEqual(result["block_s"], 0.0)
        with self.assertRaisesRegex(ValueError, "incomplete"):
            summarize(samples[:-1], phases, report)

    def test_grasp_position_and_return(self):
        with milli_sim.session():
            from milli_living import task
            from milli_living.roster import yaw

            with closing(task("life/zipper").open("proprio", "joint", hz=HZ)) as env:
                env.prepare(53)
                q0 = env.d.qpos.copy()
                base, phases = plan_for(env, "straight")
                empty, _ = plan_for(env, "open")
                raised, labels = plan_for(env, "lever_lift")
                np.testing.assert_array_equal(env.d.qpos, q0)
                np.testing.assert_array_equal(labels, phases)
                np.testing.assert_array_equal(base[:, :-1], empty[:, :-1])
                np.testing.assert_allclose(empty[phases == "pull", -1], 0.021)
                np.testing.assert_allclose(raised[phases == "pull", -1], 0.00656)
                i = phases.tolist().index("reach_slider")
                np.testing.assert_array_equal(raised[:i], base[:i])
                for phase, delta in [
                    ("grasp_tab", [0, 19.67, 0]),
                    ("pull", [0, 19.67, 6]),
                    ("settle", [0, 0, 0]),
                ]:
                    j = np.flatnonzero(phases == phase)[-1]
                    arm = env.arms[-1]
                    p, _ = arm.at(base[j, -7:-1])
                    p2, _ = arm.at(raised[j, -7:-1])
                    np.testing.assert_allclose(
                        yaw(env.scene.angle).T @ (p2 - p) * 1000, delta, atol=0.003
                    )


if __name__ == "__main__":
    unittest.main()
