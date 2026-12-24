"""PiPER wrist geometry regressions. Run python -m tools.test_centered_piper."""

from io import BytesIO
import unittest

import h5py
import mujoco as mj
import numpy as np
import trimesh

from engine.milli_robots import motion, resolve, rig


def surface(m, d, g):
    mesh = m.geom_dataid[g]
    v, f = m.mesh_vertadr[mesh], m.mesh_faceadr[mesh]
    xyz = m.mesh_vert[v : v + m.mesh_vertnum[mesh]]
    triangles = m.mesh_face[f : f + m.mesh_facenum[mesh]]
    return xyz @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g], triangles


def visible_candidates(points, faces, focal, near):
    """A triangle outside any frustum plane cannot contribute even a single pixel."""
    x, y, z = points.T
    w, h = -320 * z / focal, -240 * z / focal
    planes = np.column_stack((-z - near, w + x, w - x, h + y, h - y))
    return np.all(planes[faces].max(axis=1) >= 0, axis=1)


class CenteredPiper(unittest.TestCase):
    def test_support_mesh(self):
        for robot in ("piper", "dual_piper"):
            with (
                self.subTest(robot=robot),
                h5py.File(resolve(robot).folder / "robot.h5") as h,
            ):
                stl = h["source/assets/bracket0.stl"][:].tobytes()
                mesh = trimesh.load(BytesIO(stl), file_type="stl")
                self.assertTrue(mesh.is_volume)
                self.assertEqual(len(mesh.split(only_watertight=False)), 1)
                self.assertTrue(np.all(mesh.area_faces > 0))
                # Splitting and shearing the rib preserves the clamp and seat volume.
                self.assertAlmostEqual(mesh.volume * 1e9, 22374.44, delta=0.01)

    def test_single(self):
        self.check_robot("piper")

    def test_dual(self):
        self.check_robot("dual_piper")

    def check_robot(self, robot):
        m, chains, onboard = rig.compile_model(robot)
        d = mj.MjData(m)
        arms = [motion.Arm(m, chain) for chain in chains]
        motion.standby(m, d, robot, arms)
        lenses = {pose["name"]: pose for pose in onboard.poses(d)}
        self.assertEqual(len(arms), 2 if robot == "dual_piper" else 1)
        self.assertAlmostEqual(m.vis.map.znear, 0.003, places=8)
        with h5py.File(resolve(robot).folder / "robot.h5") as h:
            for arm in arms:
                name = arm.side + "_wrist" if len(arms) == 2 else "wrist"
                with self.subTest(camera=name):
                    i = m.camera(name).id
                    cam = h["cameras"][name]
                    self.assertEqual(m.cam_bodyid[i], arm.link)
                    self.assertEqual(m.cam_mode[i], mj.mjtCamLight.mjCAMLIGHT_FIXED)
                    np.testing.assert_allclose(
                        m.cam_pos[i], [-0.055, 0, 0.050], atol=1e-10
                    )
                    np.testing.assert_allclose(m.cam_pos[i], cam["pos"][:], atol=1e-10)
                    np.testing.assert_allclose(
                        m.cam_quat[i], cam["quat_wxyz"][:], atol=1e-10
                    )
                    self.assertAlmostEqual(m.cam_fovy[i], 67)
                    focal = 240 / np.tan(np.deg2rad(67 / 2))
                    k = np.asarray(lenses[name]["K"])
                    np.testing.assert_allclose(k, [focal, focal, 319.5, 239.5])
                    np.testing.assert_allclose(k, cam["K640"][:])
                    self.check_mount(m, d, arm, i, focal)
                    self.check_jaws(m, d, arm, i, k)

    def check_mount(self, m, d, arm, i, focal):
        def part(name):
            return m.geom(arm.side + "_" + name).id

        bracket = part("bracket0_visual")
        support = part("bracket_collision")
        box = part("housing_collision")
        self.assertEqual(m.geom_type[box], mj.mjtGeom.mjGEOM_BOX)
        self.assertEqual(m.geom_dataid[bracket], m.geom_dataid[support])
        for attr in (m.geom_pos, m.geom_quat):
            np.testing.assert_allclose(attr[bracket], attr[support], atol=1e-10)
        for g in (support, box):
            self.assertEqual(m.geom_bodyid[g], arm.link)
            self.assertEqual(m.geom_group[g], 3)
            self.assertTrue(m.geom_contype[g] and m.geom_conaffinity[g] & rig.PART)

        wrist = d.xmat[arm.link].reshape(3, 3)
        camera = d.cam_xmat[i].reshape(3, 3)
        housing = d.geom_xmat[box].reshape(3, 3)
        np.testing.assert_allclose(camera[:, 0], -wrist[:, 1], atol=1e-10)
        visuals = np.flatnonzero((m.geom_bodyid == arm.link) & (m.geom_group == 2))
        shells = (part("housing0_visual"), part("housing1_visual"))
        self.assertTrue({bracket, *shells} < set(visuals))  # Also include the palm.
        for g in visuals:
            p, faces = surface(m, d, g)
            local = (p - d.cam_xpos[i]) @ camera
            # Test from 1 mm even if a scene has a more distant near plane.
            # A larger near plane must never be used to hide part of the palm.
            near = min(0.001, m.vis.map.znear * m.stat.extent)
            candidates = visible_candidates(local, faces, focal, near)
            self.assertFalse(candidates.any(), f"{arm.side}: visible wrist geom {g}")
            rel = (p - d.geom_xpos[box]) @ housing
            if g in shells:
                self.assertTrue(np.all(np.abs(rel) <= m.geom_size[box] + 1e-7))
            if g == bracket:
                x, _, z = ((p - d.xpos[arm.link]) @ wrist * 1000).T
                # Clamp at the palm's underside, translated outer camera platform.
                self.assertAlmostEqual(z[x > -40.1].max(), 48.0, delta=0.001)
                self.assertAlmostEqual(z[x < -50].max(), 31.465, delta=0.001)
                gap = -m.geom_size[box, 1] - rel[x < -50, 1].max()
                self.assertAlmostEqual(gap * 1000, 0.381, delta=0.01)

    def check_jaws(self, m, d, arm, i, k):
        proxies = [
            m.geom(arm.side + "_" + s + "_collision").id for s in ("housing", "bracket")
        ]
        guards = np.flatnonzero(np.isin(m.geom_bodyid, arm.pads) & (m.geom_group == 3))
        pads = [m.geom(name + "/pad_tip").id for name in arm.chain.pads]
        self.assertTrue(set(pads) <= set(guards))
        self.assertAlmostEqual(arm.chain.gap_max, 0.070)
        for gap in np.linspace(0, arm.chain.gap_max, 71):
            d.qpos[arm.qpos[-2:]] = arm.chain.fingers(gap)
            mj.mj_fwdPosition(m, d)
            tcp = d.site_xpos[arm.tcp]
            lateral = d.xmat[arm.link].reshape(3, 3)[:, 1]
            # Intersect the jaw axis at the TCP with both actual inner pad faces.
            offsets = []
            for g in pads:
                rot = d.geom_xmat[g].reshape(3, 3)
                n = rot[:, 2]
                h = n @ (d.geom_xpos[g] - tcp)
                offset = (h - np.copysign(m.geom_size[g, 2], h)) / (n @ lateral)
                face = (tcp + offset * lateral - d.geom_xpos[g]) @ rot
                self.assertTrue(np.all(np.abs(face) <= m.geom_size[g] + 1e-10))
                offsets.append(offset)
            np.testing.assert_allclose(sorted(offsets), [-gap / 2, gap / 2], atol=2e-6)
            midpoint = tcp + np.mean(offsets) * lateral
            points = np.stack((tcp, midpoint))
            local = (points - d.cam_xpos[i]) @ d.cam_xmat[i].reshape(3, 3)
            self.assertTrue(np.all(-local[:, 2] > m.vis.map.znear * m.stat.extent))
            uv = local[:, :2] * [k[0], -k[1]] / -local[:, 2:] + k[2:]
            np.testing.assert_allclose(uv, [k[2:], k[2:]], rtol=0, atol=1e-6)
            # Same-arm contacts are filtered. Measure the collision hulls directly.
            clearance = min(
                mj.mj_geomDistance(m, d, a, b, 0.1, None)
                for a in proxies
                for b in guards
            )
            self.assertGreater(clearance, 0.020)


if __name__ == "__main__":
    unittest.main()
