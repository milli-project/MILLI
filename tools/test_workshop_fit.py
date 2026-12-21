"""Compiled contact geometry and negative controls for the workshop models."""
import unittest

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from milli_panel import environment
from milli_panel.reference import plan
from milli_panel.workshop.vision import make


def vertices(env, name, frame):
    """Recover compiled mesh vertices in a named body frame, millimetres."""
    g = env.m.geom(name).id
    mesh = env.m.mesh(env.m.geom_dataid[g])
    start = mesh.vertadr[0]
    local = env.m.mesh_vert[start:start+mesh.vertnum[0]]
    world = local@env.d.geom_xmat[g].reshape(3, 3).T + env.d.geom_xpos[g]
    ref = env.d.body(frame)
    return 1000*(world-ref.xpos)@ref.xmat.reshape(3, 3)


class FitTests(unittest.TestCase):
    def test_shoulder_load_and_early_release_are_separate_checks(self):
        # Identical pickup and descent. In the negative control stop the arm
        # early, then replay its ordinary jaw opening without writing qpos.
        for early in (False, True):
            with self.subTest(early=early), environment("recover", difficulty="hard") as env:
                env.reset(seed=2)
                s = env.scene
                actions = plan(env)
                opening = 2*round(.36*env.protocol.hz)
                for action in actions[:-opening]:
                    env.step(action)
                    if early and s.aligned and s.local()[2] <= s.dest[2]+2.35:
                        break
                tail = actions[-opening:].copy()
                if early:
                    tail[:, :-1] = action[:-1]
                for action in tail:
                    _, _, done, timeout, _ = env.step(action)
                    if done or timeout:
                        break
                r = env.report()
                self.assertTrue(r["geometry"]["valid"] and r["aligned"])
                self.assertFalse(r["failure"] or r["fault"])
                self.assertAlmostEqual(r["depth_mm"], 24., delta=.02)
                self.assertAlmostEqual(r["shoulder_support_N"], s.weight_N, delta=.002)
                self.assertFalse(any(k.startswith("backplate") for k in s.supports))
                self.assertEqual(r["last_grip_gap_mm"] > s.layout["max_release_gap_mm"], early)
                self.assertEqual(r["guided_to_seat"], not early)
                self.assertEqual(r["success"], not early)
                data = env.contact_trace()
                trace = dict(zip(data["columns"], data["samples"].T))
                dwell = round(s.dwell*data["hz"])
                self.assertFalse(trace["bilateral_grip"][-dwell:].any())
                self.assertTrue((trace["shoulder_support_N"][-dwell:] >= .5*s.weight_N).all())

    def test_compiled_square_fit_and_lead_in(self):
        for level, total in (("easy", 2.4), ("nominal", 1.2), ("hard", .55)):
            with self.subTest(level=level), environment("recover", difficulty=level) as env:
                env.reset(seed=4)
                peg = vertices(env, "shank", "plug")
                self.assertAlmostEqual(np.ptp(peg[:, 0]), 16, places=4)
                tip = peg[np.isclose(peg[:, 2], -36)]
                self.assertAlmostEqual(np.ptp(tip[:, 0]), 14.6, places=4)
                walls = [vertices(env, f"socket/wall{i}", "socket") for i in range(4)]
                for i in range(2):
                    plus, minus = walls[i], walls[i+2]
                    for z, delta in ((2, 0), (24.5, 0), (26, 3)):
                        right = plus[np.isclose(plus[:, 2], z), i].min()
                        left = minus[np.isclose(minus[:, 2], z), i].max()
                        self.assertAlmostEqual(right-left-16, total+delta, places=4)

    def test_centered_tip_cannot_hide_yaw_or_shoulder_interference(self):
        with environment("recover"):
            from milli_panel.workshop.recovery import shaft_margin
            self.assertAlmostEqual(shaft_margin(np.zeros(3), np.eye(3), .275), .275)
            yaw = Rotation.from_euler("z", 3, degrees=True).as_matrix()
            self.assertLess(shaft_margin(np.zeros(3), yaw, .275), 0)
            tilt = Rotation.from_euler("x", 2, degrees=True).as_matrix()
            self.assertLess(shaft_margin(36*tilt[:, 2], tilt, .275), 0)

    def test_rotated_square_clearance_matches_signed_mesh_distance(self):
        with environment("recover", difficulty="hard") as env:
            from milli_panel.workshop.recovery import shaft_margin
            env.reset(seed=2)
            m, s = env.m, env.scene
            # Isolated metrology poses, halfway down the straight bore. No
            # contact state, control or trajectory of the real episode is used.
            d = mj.MjData(m)
            shank = m.geom("shank").id
            for dx, angle, fits in ((.24, 0, True), (.30, 0, False), (0, 2, True),
                                    (0, 2.5, False), (0, 1.5, True), (.10, 1.5, False)):
                with self.subTest(dx=dx, angle=angle):
                    R = Rotation.from_euler("z", angle, degrees=True).as_matrix()
                    shift = np.array([dx, 0, 10])
                    q = d.joint("plug/free").qpos
                    q[:3] = s.point(s.dest+s.frame.T@shift)
                    q[3:] = np.roll(Rotation.from_matrix(s.frame.T@R).as_quat(), 1)
                    mj.mj_forward(m, d)
                    measured = 1000*min(mj.mj_geomDistance(m, d, shank, wall, .005, None)
                                        for wall in s.walls)
                    self.assertEqual(measured > 0, fits)
                    self.assertAlmostEqual(measured, shaft_margin(shift, R, s.clearance), delta=1e-5)

    def test_header_uses_real_post_mesh_and_matching_missing_tail(self):
        with environment("inspect", difficulty="hard") as env:
            obs, _ = env.reset(seed=31)
            s = env.scene
            self.assertNotIn("missing_pin", obs)
            self.assertNotIn("reject", env.interface().calibration)
            names = {env.m.geom(i).name for i in range(env.m.ngeom)}
            weights = []
            for j in range(3):
                weights.append(env.m.body(f"housing/{j}").mass[0])
                for pin in range(1, 7):
                    present = (s.defect, s.pin) != (j, pin)
                    for end in ("post", "tail"):
                        self.assertEqual(f"icsp/{j}/{end}{pin}" in names, present)
                    if present:
                        v = vertices(env, f"icsp/{j}/post{pin}", f"housing/{j}")
                        self.assertAlmostEqual(np.ptp(v[:, 0]), .635, places=4)
                        self.assertAlmostEqual(v[:, 2].max(), 20.382, places=4)
                        self.assertAlmostEqual((v[:, 0].min()+v[:, 0].max())/2,
                                               1.27 if pin%2 == 0 else -1.27, places=4)
            self.assertEqual(np.argmin(weights), s.defect)
            self.assertAlmostEqual(np.ptp(weights), .00003635)

    def test_unreadable_image_holds_without_privileged_fallback(self):
        with environment("inspect", observation="rgb_proprio", command="pose_base") as env:
            # Avoid requiring OpenGL in the physics-only test suite.
            from unittest.mock import patch
            with patch("milli_panel.env.Cameras"):
                env.prepare(0)
                policy = make(env.interface())
                obs = env._signals()
                obs.update(images={"head": np.zeros((240, 320, 3), dtype=np.uint8)})
                for t in (0., .02):
                    obs["time_s"][0] = t
                    np.testing.assert_array_equal(policy(obs), np.r_[obs["tcp"], obs["gripper"]])


if __name__ == "__main__":
    unittest.main()
