"""Analytic shutter examples and occlusion regressions with real MuJoCo rays."""
from types import SimpleNamespace
import unittest
import mujoco as mj
import numpy as np
from tools.scientific_exposure import grid_hits, local_points, project_visible, sample_frame, trace


class Exposure(unittest.TestCase):
    def setUp(self):
        self.model = mj.MjModel.from_xml_string("""
        <mujoco><worldbody>
          <body name="flag" pos="0 0 -1">
            <joint type="slide" axis="1 0 0"/>
            <geom type="box" size=".2 .2 .01"/>
          </body>
          <body name="blind" pos="0 0 -.5">
            <joint type="slide" axis="1 0 0"/>
            <geom type="box" size=".15 .15 .01"/>
          </body>
        </worldbody></mujoco>""")
        self.data = mj.MjData(self.model)
        self.lens = self.move()
        self.samples = list(grid_hits(self.model, self.data, self.lens))
        self.assertGreater(len(self.samples), 1)

    def move(self, target=0., camera=0., blind=1.):
        self.data.qpos[:] = target, blind
        mj.mj_forward(self.model, self.data)
        return dict(xyz=[camera, 0., 0.], R=np.eye(3), K=[400., 400., 319.5, 239.5])

    def evaluate(self, pose):
        return trace(self.model, self.data, pose, dict(target=self.samples, missing=[]))

    def test_relative_motion_and_empty_surfaces(self):
        metrics = self.evaluate(lambda i: self.move(.0005*i, .0005*i))
        for frame in metrics.values():
            self.assertEqual(frame["missing"], dict(samples=0, continuous=0))
            self.assertEqual(frame["target"]["continuous"], len(self.samples))
            self.assertLess(frame["target"]["peak_px"], 1e-10)

    def test_pixel_velocity(self):
        metrics = self.evaluate(lambda i: self.move(.0005*i))
        for ms in (1, 5, 10, 20):
            row = metrics[str(ms)]["target"]
            self.assertEqual(row["continuous"], len(self.samples))
            self.assertAlmostEqual(row["peak_px"], .001*ms*400/.99)
            self.assertEqual(row["over_one_px"], 0 if ms == 1 else len(self.samples))

    def test_reversal_and_temporary_occlusion(self):
        metrics = self.evaluate(lambda i: self.move(.005 if i == 1 else 0.,
                                                     blind=0. if i == 4 else 1.))
        self.assertAlmostEqual(metrics["1"]["target"]["peak_px"], .005*400/.99)
        self.assertEqual(metrics["5"]["target"]["continuous"], 0)
        self.assertNotIn("peak_px", metrics["20"]["target"])

    def test_collision_proxy_neither_generates_scene_hits_nor_blocks_paths(self):
        # The nearer opaque blind is deliberately left in the physics model.
        # Its group alone decides whether the optical study can see it.
        self.model.geom_group[0] = 2
        _, bodies, local = local_points(self.model, self.data, self.samples)
        self.move(blind=0.)
        for group in (3, 4, 5, 2, 1, 0):
            with self.subTest(group=group):
                self.model.geom_group[1] = group
                points = list(grid_hits(self.model, self.data, self.lens))
                self.assertEqual({p[2] for p in points}, {0 if group >= 3 else 1})
                _, visible = project_visible(self.model, self.data, self.lens, bodies, local)
                self.assertEqual(int(visible.sum()), len(self.samples) if group >= 3 else 0)

    def test_target_scene_and_history_all_use_the_same_camera_groups(self):
        lens = dict(self.lens, name="head")
        rig = SimpleNamespace(poses=lambda _: [lens])
        trial = SimpleNamespace(m=self.model, d=self.data, rig=rig)
        # A 40 mm square at 0.99 m covers the central 16 x 16 pixels,
        # exercising the separate 64-point cap on target trajectories.
        self.model.geom_size[0, :2] = .02
        self.model.geom_group[:] = 2, 3
        history = np.zeros((41, 2))
        item = sample_frame(trial, history, 1, lens, "flag")
        self.assertEqual(item["groups"], [0, 1, 2])
        self.assertEqual(item["visibility"]["visible_px"], 16 * 16)
        self.assertEqual(item["visibility"]["blockers"], {})
        for record in item["windows"].values():
            self.assertEqual(record["scene"]["samples"], 0)
            self.assertEqual(record["target"]["continuous"], 64)
        self.model.geom_group[1] = 1
        hidden = sample_frame(trial, history, 1, lens, "flag")
        self.assertEqual(hidden["visibility"]["visible_px"], 0)
        self.assertEqual(hidden["visibility"]["blockers"], {"blind": 16 * 16})
        self.assertEqual(hidden["windows"]["20"]["target"]["samples"], 0)

    def test_behind_camera(self):
        _, bodies, points = local_points(self.model, self.data, self.samples)
        lens = dict(self.lens, xyz=[0., 0., -2.])
        _, visible = project_visible(self.model, self.data, lens, bodies, points)
        self.assertFalse(visible.any())

    def test_reject_inconsistent_calibration(self):
        with self.assertRaisesRegex(ValueError, "round trip"):
            self.evaluate(lambda _: self.move(camera=.001))


class ShutterEvidence(unittest.TestCase):
    def test_window_has_both_endpoints_and_no_future(self):
        from tools.study_shutter import window
        q = np.arange(121*3).reshape(121, 3).astype(float)
        measured = q[::40].copy()
        np.testing.assert_array_equal(window(q, measured, 2), q[40:81])
        for tick in (0, 4, True, 1.5):
            with self.assertRaises(ValueError):
                window(q, measured, tick)
        measured[2, 2] += .001
        with self.assertRaises(ValueError):
            window(q, measured, 2)

    def test_pose_order_and_valid_points(self):
        from tools.scientific_exposure import check_motion, WINDOWS_MS
        manifest = dict(body="analyzer", groups=[0, 1, 2], tick=34, states="states", lens="head", pixels="original",
                        index=1, occurrence=0, visibility=dict(
                            silhouette_px=3, visible_px=0, visible_fraction=0., blockers={"arm": 3}),
                        windows={str(t): dict(scene=dict(samples=3, continuous=2, peak_px=1.1,
                                 p95_px=1., p50_px=.2, over_one_px=1), target=dict(samples=0, continuous=0))
                                 for t in WINDOWS_MS})
        request = dict(tick=34, sensor="head", repeat=0)
        pic = dict(index=1, pixels="original", size=[640, 480])
        def verify():
            check_motion(manifest, request, pic, "S04", "states")
        verify()
        for groups in (None, [0, 1, 2, 3]):
            manifest["groups"] = groups
            with self.assertRaisesRegex(ValueError, "camera geometry groups"):
                verify()
        manifest["groups"] = [0, 1, 2]
        pic["index"] = 0
        with self.assertRaisesRegex(ValueError, "history"):
            verify()
        pic["index"] = 1
        manifest["windows"]["20"]["scene"]["continuous"] = 3
        with self.assertRaisesRegex(ValueError, "continuously visible"):
            verify()
        manifest["windows"]["20"]["scene"]["continuous"] = 2
        manifest["windows"]["10"]["scene"]["over_one_px"] = 0
        with self.assertRaisesRegex(ValueError, "displacement"):
            verify()
