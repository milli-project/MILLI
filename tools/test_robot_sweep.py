"""Tests of passive cross-platform diagnostics, without a Cycles worker."""
from hashlib import sha256
import unittest

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from tools.check_m3_process import socket_measurement
from tools.check_robot_sweep import registered, residuals, run
from tools.realism_physics import reset_sample
from tools.realism_state import reset_identity


class Sweep(unittest.TestCase):
    def test_cross_product_uses_only_supported_robots(self):
        jobs = registered()
        self.assertEqual(len(set(jobs)), 591)
        self.assertEqual(sum(d == "scientific" for _, _, d in jobs), 156)
        self.assertEqual(registered(["m3-drive"], ["piper", "ac"]), [("m3-drive", "ac", "industrial")])
        with self.assertRaises(ValueError):
            registered(["m3-drive"], ["piper"])
        with self.assertRaises(ValueError):
            registered(["unknown"], None)

    def test_standby_before_gravity(self):
        # A deep initial overlap can eject the arm, then leave a collision-free
        # pose and a large, spurious movement on the first hold command.
        for task, platform, seed, lifted in [
                ("door-key", "dual_piper", 31, ["left"]),
                ("door-key", "aloha2", 31, ["left"]),
                ("door-key", "aloha2", 79, ["left"]),
                ("door-key", "piper", 60, ["right"]),
                ("door-key", "dual_piper", 0, []),
                ("scientific/balance-level", "piper", 13, [])]:
            with self.subTest(platform=platform, seed=seed):
                job, = registered([task], [platform])
                record = run(*job, seed, 5)
                self.assertFalse(record["strict"])
                self.assertEqual(record["standby_lifted"], lifted)
                self.assertLess(record["initial_target_gap_rad"], 1e-8)
                self.assertLess(record["joint_drift_rad"], 1e-8)
                self.assertEqual(record["steps"], 5)

    def test_tcp_residual_in_own_arm_base(self):
        class FK:
            def forward(self, q, side):
                return np.array([q[0], 0., 0.]), np.eye(3)
        poses = np.array([[.1, 0, 0, 0, 0, 0, -1.], [.2, 0, 0, 0, 0, 0, 1.]])
        obs = dict(q=np.array([.1, .2]), tcp=poses.ravel())
        self.assertEqual(residuals(FK(), ["left", "right"], obs).tolist(), [0., 0.])
        poses[1, 0] += .0001
        poses[1, 3:] = Rotation.from_euler("y", .01, degrees=True).as_quat()
        np.testing.assert_allclose(residuals(FK(), ["left", "right"], obs), [.1, .01], atol=1e-10)
        poses[1, 3:] = 0.
        with self.assertRaises(ValueError):
            residuals(FK(), ["left", "right"], obs)

    def test_loaded_archive_without_cached_force(self):
        for task in ("m3-loosen", "m3-return"):
            result = run(task, "ac", "industrial", 0, 1)
            self.assertEqual(result["steps"], 1)
            self.assertGreater(result["reset_normal_N"], 0.)
            self.assertFalse(result["fault"])
            self.assertFalse(result["strict"])
            self.assertLess(result["fk_position_mm"], 1e-6)


class InitialLoads(unittest.TestCase):
    def setUp(self):
        self.m = mj.MjModel.from_xml_string("""
          <mujoco><worldbody>
            <body name="screw"><geom type="box" size=".02 .02 .01"/></body>
            <body name="L_key" pos=".008 0 .0199"><freejoint/>
              <geom type="sphere" size=".01" mass=".01"/>
            </body>
          </worldbody></mujoco>""")
        self.d = mj.MjData(self.m)
        mj.mj_forward(self.m, self.d)

    def test_uncomputed_constraint_force_is_not_read(self):
        self.assertEqual(self.d.ncon, 1)
        before = reset_identity(self.m, self.d)
        warm = self.d.qacc_warmstart.copy()
        self.d.efc_force[:] = np.nan
        result = reset_sample(self.m, self.d, sha256())
        self.assertTrue(np.isnan(self.d.efc_force).all())
        np.testing.assert_array_equal(self.d.qacc_warmstart, warm)
        self.assertEqual(before, reset_identity(self.m, self.d))
        self.assertGreater(result["peak_normal_N"], 0.)
        self.assertAlmostEqual(result["deepest_mm"], .1)

    def test_downward_and_lateral_reaction_moment(self):
        mz, down, direct = socket_measurement(self.m, self.d, np.zeros(3))
        self.assertGreater(down, 0.)
        self.assertAlmostEqual(mz, 0.)
        self.assertEqual(direct, 0.)
        self.d.qvel[1] = .01
        mj.mj_forward(self.m, self.d)
        # The moving tool pulls the fixed screw along +Y at positive X.
        origin = self.d.body("screw").xpos
        moment, force, _ = socket_measurement(self.m, self.d, origin)
        self.assertGreater(moment, 0.)
        self.assertGreater(force, 0.)
        at_contact = socket_measurement(self.m, self.d, self.d.contact[0].pos)
        self.assertAlmostEqual(at_contact[0], 0.)


class Report(unittest.TestCase):
    def test_validate_matrix(self):
        import json
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from tools.robot_sweep_report import audit
        row = dict(task="t", domain="industrial", robot="a", seed=7, horizon=5, steps=5,
                   status="complete", strict=False, fault="", truncated=True, terminated=False,
                   sides=["left"], physical_reset_sha256="1"*64, trace="e"*64,
                   reset_method="mj_forward-copy", reset_normal_N=.3, reset_depth_mm=0., max_depth_mm=.05,
                   hz=20, timestep_s=.0005, max_normal_N=.6, fk_position_mm=0., fk_angle_deg=0., joint_drift_rad=.01)
        problem = dict(task="t", domain="industrial", robot="b", seed=7, horizon=5,
                       status="error", error="RuntimeError", message="probe fault")
        jobs = [("t", robot, "industrial") for robot in ("a", "b")]
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/"raw.jsonl"
            def save(*rows):
                path.write_text("".join(json.dumps(r)+"\n" for r in rows))
            save(row, problem)
            report, _ = audit([path], jobs)
            self.assertEqual(report["problems"], [problem])
            self.assertEqual(report["overall"]["steps"], 5)
            with self.assertRaises(ValueError):
                audit([path, path], jobs)
            for entries in [(row,), (row, problem, row), (row, dict(problem, seed=0)),
                            (dict(row, reset_normal_N=1.), problem), (dict(row, strict=True), problem),
                            (dict(row, timestep_s=.00051), problem), (dict(row, trace=""), problem)]:
                save(*entries)
                with self.assertRaises(ValueError):
                    audit([path], jobs)
