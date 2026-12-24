"""Regression tests for the AC-One physical wrist assembly and centre rays."""

import json
import unittest
from io import BytesIO

import h5py
import mujoco as mj
import numpy as np
import trimesh

from engine.milli_robots import motion, resolve, rig
from engine.milli_robots.optics import AC
from tools.build_centered_ac import REV, SIDES
from tools.check_robot_assets import check


def vertices(m, d, g):
    mesh = m.geom_dataid[g]
    assert mesh >= 0
    start = m.mesh_vertadr[mesh]
    local = m.mesh_vert[start : start + m.mesh_vertnum[mesh]]
    return local @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]


def pixel(points, K):
    assert (points[:, 2] < 0).all()
    return points[:, :2] * [K[0], -K[1]] / (-points[:, 2:]) + K[2:]


class CenteredAC(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.path = resolve("ac").folder / "robot.h5"
        cls.factory = json.loads(AC.read_text())
        cls.m, chains, mounts = rig.compile_model("ac")
        cls.d = mj.MjData(cls.m)
        motion.standby(cls.m, cls.d, "ac", [motion.Arm(cls.m, c) for c in chains])
        cls.rig = mounts

    def test_mount_and_image_centre(self):
        m, d = self.m, self.d
        with h5py.File(self.path) as src:
            self.assertEqual(src.attrs["wrist_mount"], REV)
            for name, lens in self.rig.cameras.items():
                expected = self.factory[name]
                np.testing.assert_array_equal(lens.K640, expected["K"])
                np.testing.assert_array_equal(
                    src["cameras"][name]["K640"][()], expected["K"]
                )
                i = lens.camera_id
                if name == "head":
                    np.testing.assert_allclose(
                        m.cam_pos[i], expected["xyz"], atol=1e-10
                    )
                    continue
                side = name.split("_")[0]
                self.assertEqual(m.cam_mode[i], 0)
                tcp = m.site(side + "_tcp").id
                self.assertEqual(m.site_bodyid[tcp], m.cam_bodyid[i])
                self.assertAlmostEqual(m.cam_pos[i, 1], m.site_pos[tcp, 1], places=12)
                C = d.cam_xmat[i].reshape(3, 3)
                right = -d.xmat[m.cam_bodyid[i]].reshape(3, 3)[:, 1]
                points = (
                    d.site_xpos[tcp] + np.linspace(-0.044, 0.044, 89)[:, None] * right
                )
                uv = pixel((points - d.cam_xpos[i]) @ C, lens.K640)
                np.testing.assert_allclose(uv[44], [319.5, 239.5], rtol=0, atol=1e-8)
                self.assertLess(np.ptp(uv[:, 1]), 1e-8)
                self.assertGreater(np.diff(uv[:, 0]).min(), 0)
                self.assertGreater(np.linalg.norm(uv[44] - lens.K640[2:]), 1.0)

    def test_d405_and_wedge(self):
        m, d = self.m, self.d
        with h5py.File(self.path) as src:
            for side in SIDES:
                cam = m.camera(side + "_wrist").id
                name = side + "_wedge"
                wedge = trimesh.load(
                    BytesIO(src["source/assets/" + name + ".stl"][:].tobytes()),
                    file_type="stl",
                )
                self.assertTrue(wedge.is_volume)
                self.assertEqual(len(wedge.faces), 12)
                self.assertTrue(wedge.is_convex)
                gid = m.geom(name + "_collision").id
                visual = m.geom(name + "_visual").id
                self.assertEqual(m.geom_dataid[gid], m.geom_dataid[visual])
                np.testing.assert_allclose(
                    d.geom_xpos[gid], d.geom_xpos[visual], atol=1e-10
                )
                np.testing.assert_allclose(
                    d.geom_xmat[gid], d.geom_xmat[visual], atol=1e-10
                )
                housing = m.geom(side + "_housing_collision").id
                bracket = m.geom(side + "_bracket_collision").id
                for k in [housing, bracket]:
                    self.assertLess(
                        abs(mj.mj_geomDistance(m, d, gid, k, 0.5, None)), 1e-6
                    )
                for k in np.flatnonzero(
                    (m.geom_bodyid == m.cam_bodyid[cam]) & (m.geom_group == 3)
                ):
                    for g in (housing, gid):
                        if k != g:
                            self.assertGreater(
                                mj.mj_geomDistance(m, d, g, k, 0.5, None), -1e-6
                            )
                for label in ("lens00", "lens10", "window0", "housing0"):
                    points = vertices(m, d, m.geom(f"{side}_{label}_visual").id)
                    proxy = (points - d.geom_xpos[housing]) @ d.geom_xmat[
                        housing
                    ].reshape(3, 3)
                    self.assertLess((np.abs(proxy) - m.geom_size[housing]).max(), 1e-6)
                    if label.startswith("lens"):
                        local = (points - d.cam_xpos[cam]) @ d.cam_xmat[cam].reshape(
                            3, 3
                        )
                        centre = 0.5 * (local.min(0) + local.max(0))
                        np.testing.assert_allclose(
                            centre[:2],
                            [0 if label == "lens00" else 0.018, 0],
                            atol=2e-6,
                        )
                palm = m.geom("vis_" + m.body(m.cam_bodyid[cam]).name).id
                local = (vertices(m, d, palm) - d.cam_xpos[cam]) @ d.cam_xmat[
                    cam
                ].reshape(3, 3)
                _, fy, _, cy = self.rig.cameras[side + "_wrist"].K640
                self.assertLess((local @ np.array([0, fy, cy - 479.5])).max(), 0)

    def test_contact_probes_and_clearance(self):
        d = mj.MjData(self.m)
        d.qpos[:] = self.d.qpos
        d.ctrl[:] = self.d.ctrl
        mj.mj_forward(self.m, d)
        report = check("ac", self.path, self.m, d)
        self.assertEqual(report["contact_and_release"], 27)
        for side in SIDES:
            tested = report["clearance"][side]
            self.assertEqual(tested["samples"], 89)
            self.assertGreater(tested["housing"]["min_mm"], 14.0)
            self.assertGreater(tested["support"]["min_mm"], 9.0)


if __name__ == "__main__":
    unittest.main()
