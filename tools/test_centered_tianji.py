"""Tianji optical module geometry. Run python -m tools.test_centered_tianji."""

from io import BytesIO
import unittest

import h5py
import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull
import trimesh

from engine.milli_robots import motion, resolve, rig


def surface(m, d, g):
    mesh = m.geom_dataid[g]
    v, f = m.mesh_vertadr[mesh], m.mesh_faceadr[mesh]
    p = m.mesh_vert[v : v + m.mesh_vertnum[mesh]]
    faces = m.mesh_face[f : f + m.mesh_facenum[mesh]]
    return p @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g], faces


def outside_view(m, d, camera, palm, focal):
    """Verify each rigid triangle is excluded, even with the near plane at zero."""
    body = m.cam_bodyid[camera]
    cover = m.body_parentid[body]
    ids = np.flatnonzero(
        np.isin(m.geom_bodyid, [palm, cover, body]) & (m.geom_group == 2)
    )
    for g in ids:
        p, faces = surface(m, d, g)
        x, y, z = ((p - d.cam_xpos[camera]) @ d.cam_xmat[camera].reshape(3, 3)).T
        w, h = -320 * z / focal, -240 * z / focal
        planes = np.column_stack((-z, w + x, w - x, h + y, h - y))
        if np.any(np.all(planes[faces].max(axis=1) >= 0, axis=1)):
            raise AssertionError(f"Wrist part {g} may occlude the image")
    return ids


class CenteredTianji(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m, chains, cls.rig = rig.compile_model("tianji")
        cls.arms = [motion.Arm(cls.m, chain) for chain in chains]

    def setUp(self):
        self.d = mj.MjData(self.m)
        motion.standby(self.m, self.d, "tianji", self.arms)

    def test_wedge_solids(self):
        with h5py.File(resolve("tianji").folder / "robot.h5") as h:
            for arm in self.arms:
                for part in ("bracket0_visual", "lens0_visual", "bracket_collision"):
                    name = f"tcp_{arm.side}_{part}.stl"
                    with self.subTest(mesh=name):
                        data = h["source/assets"][name][:].tobytes()
                        obj = trimesh.load(BytesIO(data), file_type="stl")
                        self.assertTrue(obj.is_volume and obj.is_convex)
                        self.assertTrue(np.all(obj.area_faces > 0))

    def test_mount_and_projection(self):
        m, d = self.m, self.d
        self.assertEqual({arm.side for arm in self.arms}, {"left", "right"})
        self.assertAlmostEqual(m.vis.map.znear, 0.002, places=8)
        with h5py.File(resolve("tianji").folder / "robot.h5") as h:
            for arm in self.arms:
                with self.subTest(side=arm.side):
                    name = arm.side + "_wrist"
                    camera = m.camera(name).id
                    housing = m.cam_bodyid[camera]
                    cover = m.body_parentid[housing]
                    src = h["cameras"][name]
                    self.assertEqual(
                        m.cam_mode[camera], mj.mjtCamLight.mjCAMLIGHT_FIXED
                    )
                    self.assertEqual(m.body(housing).name, src.attrs["parent"])
                    self.assertEqual(m.body_parentid[arm.link], cover)
                    np.testing.assert_allclose(
                        m.cam_pos[camera], src["pos"][:], atol=1e-10
                    )
                    np.testing.assert_allclose(
                        m.cam_quat[camera], src["quat_wxyz"][:], atol=1e-10
                    )
                    self.assertAlmostEqual(m.cam_fovy[camera], 77)
                    k = np.asarray(self.rig.cameras[name].K640)
                    np.testing.assert_allclose(k, src["K640"][:])
                    np.testing.assert_allclose(
                        k, [301.72135174, 301.72135174, 319.5, 239.5]
                    )
                    origin = d.cam_xpos[camera]
                    axis = d.cam_xmat[camera].reshape(3, 3)
                    mount = (origin - d.xpos[cover]) @ d.xmat[cover].reshape(3, 3)
                    np.testing.assert_allclose(mount, [0.060, 0, 0.071822], atol=1e-10)
                    ids = outside_view(m, d, camera, arm.link, k[0])
                    self.assertEqual(len(ids), 5)
                    for gap in np.linspace(0, arm.chain.gap_max, 83):
                        d.qpos[arm.qpos[-2:]] = arm.chain.fingers(gap)
                        mj.mj_fwdPosition(m, d)
                        tcp = (d.site_xpos[arm.tcp] - origin) @ axis
                        self.assertGreater(-tcp[2], 0.100)
                        uv = tcp[:2] * [k[0], -k[1]] / -tcp[2] + k[2:]
                        np.testing.assert_allclose(
                            uv, [319.5, 239.5], rtol=0, atol=1e-6
                        )
                        # The two CAD slides have a small relative angular tolerance.
                        slides = d.xaxis[arm.indices[-2:]] @ axis
                        np.testing.assert_allclose(slides[:, 1:], 0, atol=1e-5)
                        np.testing.assert_allclose(slides[:, 0], [-1, 1], atol=1e-8)

    def test_clearances_and_contact_coverage(self):
        m, d = self.m, self.d
        for arm in self.arms:
            with self.subTest(side=arm.side):

                def part(suffix):
                    return m.geom(arm.side + "_" + suffix).id

                wedge = part("bracket_collision")
                housing = part("housing_collision")
                body = m.geom_bodyid[housing]
                cover = m.body_parentid[body]
                self.assertEqual(m.geom_bodyid[wedge], body)
                self.assertEqual(m.geom_group[wedge], 3)
                self.assertTrue(
                    m.geom_contype[wedge] and m.geom_conaffinity[wedge] & rig.PART
                )
                hull = ConvexHull(surface(m, d, wedge)[0]).equations
                for suffix in ("bracket0_visual", "lens0_visual"):
                    p, _ = surface(m, d, part(suffix))
                    self.assertLess((p @ hull[:, :3].T + hull[:, 3]).max(), 1e-7)

                def distance(g):
                    return mj.mj_geomDistance(m, d, wedge, g, 0.2, None)

                def contact_part(b):
                    (g,) = np.flatnonzero((m.geom_bodyid == b) & (m.geom_group == 3))
                    return g

                # Less than one micrometre at the mounting face. No penetration.
                self.assertTrue(0 <= distance(contact_part(cover)) < 1e-6)
                self.assertGreater(distance(contact_part(arm.link)), 0.0099)
                self.assertGreater(distance(housing), 0.002)
                fingers = [contact_part(b) for b in arm.pads]
                for gap in np.linspace(0, arm.chain.gap_max, 83):
                    d.qpos[arm.qpos[-2:]] = arm.chain.fingers(gap)
                    mj.mj_fwdPosition(m, d)
                    for g in fingers:
                        self.assertGreater(distance(g), 0.039)


if __name__ == "__main__":
    unittest.main()
