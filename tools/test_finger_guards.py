"""Guard coverage and calibration checks. Run python -m tools.test_finger_guards."""

from itertools import product
import unittest

import mujoco as mj
import numpy as np

from engine.milli_robots import motion, resolve, rig
from milli_sim import session
from tools.check_robot_assets import read
from tools.build_finger_guards import ROBOTS


def add_probe(root):
    body = rig.add(root.find("worldbody"), "body", name="probe", pos="0 0 3")
    rig.add(body, "freejoint")
    rig.add(
        body,
        "geom",
        name="probe",
        type="sphere",
        size=0.00025,
        mass=0.00003,
        contype=rig.PART,
        conaffinity=0,
    )


def check_vertices(actual, expected, finger):
    """Keep finger meshes bit-exact across the compiler and the HDF5 model."""
    if finger:
        np.testing.assert_array_equal(actual, expected)
        return
    # Recompiling the same non-hand mesh on another CPU can change the
    # float32 rounding of centred vertices, especially next to local zero.
    # Bound this by one float32 spacing plus double-precision cancellation,
    # capped at the absolute tolerance used for geom poses.
    budget = np.minimum(1e-10, np.abs(np.spacing(expected)) + 32*np.finfo(float).eps)
    delta = np.abs(actual.astype(float) - expected)
    np.testing.assert_array_less(delta, np.nextafter(budget.astype(float), np.inf))


def surface(m, d, i):
    """Include face interiors: a vertex-only test will miss gaps between hulls."""
    k = m.geom_dataid[i]
    start = m.mesh_vertadr[k]
    v = m.mesh_vert[start : start + m.mesh_vertnum[k]].astype(float)
    points = v @ d.geom_xmat[i].reshape(3, 3).T + d.geom_xpos[i]
    start = m.mesh_faceadr[k]
    faces = points[m.mesh_face[start : start + m.mesh_facenum[k]]]
    areas = np.linalg.norm(
        np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0]), axis=1
    )
    rng = np.random.default_rng(21)
    n = 2400
    sample = faces[rng.choice(len(areas), size=n, p=areas / areas.sum())]
    barycentric = rng.dirichlet(np.ones(3), size=n)
    return np.vstack([points, np.einsum("ijk,ij->ik", sample, barycentric)])


class FingerGuards(unittest.TestCase):
    def test_profile_and_opening(self):
        for robot in ROBOTS:
            with self.subTest(robot=robot):
                model, chains, _ = rig.compile_model(robot, add_probe)
                data = mj.MjData(model)
                arms = [motion.Arm(model, c) for c in chains]
                motion.standby(model, data, robot, arms)
                self.check_snapshot(robot, model, data, arms)
                for arm in arms:
                    self.check_hand(model, data, arm)

    def test_vertex_budget(self):
        vertex = np.array([0.00024, 0, -0.003], dtype=np.float32)
        adjacent = vertex.copy()
        adjacent[0] = np.nextafter(vertex[0], np.float32(1))
        check_vertices(adjacent, vertex, False)
        with self.assertRaises(AssertionError):
            check_vertices(adjacent, vertex, True)
        adjacent[2] = np.nextafter(vertex[2], np.float32(1))
        with self.assertRaises(AssertionError):
            check_vertices(adjacent, vertex, False)

    def check_snapshot(self, robot, m, d, arms):
        snapshot, initial = read(resolve(robot).folder / "robot.h5")
        np.testing.assert_allclose(initial.qpos, d.qpos[:-7], atol=1.0e-10)
        self.assertEqual(snapshot.ngeom + 1, m.ngeom)
        for key in (
            "geom_type",
            "geom_bodyid",
            "geom_group",
            "geom_contype",
            "geom_conaffinity",
            "geom_size",
            "geom_pos",
            "geom_quat",
        ):
            np.testing.assert_allclose(
                getattr(m, key)[:-1],
                getattr(snapshot, key),
                atol=1.0e-10,
                rtol=0,
                err_msg=key,
            )
        np.testing.assert_array_equal(m.geom_dataid[:-1], snapshot.geom_dataid)
        np.testing.assert_array_equal(m.mesh_vertadr, snapshot.mesh_vertadr)
        np.testing.assert_array_equal(m.mesh_vertnum, snapshot.mesh_vertnum)
        pads = [b for arm in arms for b in arm.pads]
        hand_geoms = np.isin(m.body_weldid[m.geom_bodyid], pads)
        fingers = set(m.geom_dataid[hand_geoms & (m.geom_type == mj.mjtGeom.mjGEOM_MESH)])
        self.assertTrue(fingers)
        for k, (a, n) in enumerate(zip(m.mesh_vertadr, m.mesh_vertnum)):
            check_vertices(m.mesh_vert[a:a+n], snapshot.mesh_vert[a:a+n], k in fingers)
        np.testing.assert_array_equal(m.mesh_face, snapshot.mesh_face)

    def check_hand(self, m, d, arm):
        probe = m.geom("probe").id
        weld = m.body_weldid[m.geom_bodyid]
        sides = []
        for b in arm.pads:
            name = m.body(b).name
            guard = m.body(name + "/guard").id
            self.assertEqual(m.body_weldid[guard], b)
            self.assertEqual(m.body_mass[guard], 0)
            groups = np.flatnonzero((weld == b) & (m.geom_group == 3))
            sides.append(groups)
            self.assertTrue(
                np.all(
                    m.geom_contype[groups]
                    == (rig.LEFT if arm.side == "left" else rig.RIGHT)
                )
            )
            self.assertTrue(np.all(m.geom_conaffinity[groups] & rig.PART))
            (visual,) = np.flatnonzero((m.geom_bodyid == b) & (m.geom_group == 2))
            points = surface(m, d, visual)
            pad = m.geom(name + "/pad_tip").id
            bottom = (
                d.geom_xpos[pad, 2]
                - abs(d.geom_xmat[pad].reshape(3, 3)[2]) @ m.geom_size[pad]
            )
            self.assertLess(abs(points[:, 2].min() - bottom), 1.0e-6)
            for p in points:
                d.qpos[-7:-4] = p
                mj.mj_fwdPosition(m, d)
                if not any(probe in c.geom and b in weld[c.geom] for c in d.contact):
                    self.fail(f"{name}: no contact within 0.25 mm of {p * 1000} mm")
        d.qpos[-7:-4] = [0.0, 0.0, 3.0]
        cameras = [
            m.geom(i).id
            for i in range(m.ngeom)
            if m.geom(i).name.startswith(arm.side + "_")
            and m.geom(i).name.endswith("_collision")
        ]
        self.assertTrue(cameras)
        for gap in np.linspace(
            0, arm.chain.gap_max, round(arm.chain.gap_max * 1000) + 1
        ):
            d.qpos[arm.qpos[-2:]] = arm.chain.fingers(gap)
            mj.mj_forward(m, d)

            # Same-arm collisions are masked, so ncon cannot certify clearance.
            def clearance(a, b):
                return min(
                    mj.mj_geomDistance(m, d, i, j, 0.5, None) for i, j in product(a, b)
                )

            self.assertGreaterEqual(clearance(*sides), -1.0e-7)
            self.assertGreater(clearance(np.concatenate(sides), cameras), 0.015)
            tips = [m.geom(m.body(b).name + "/pad_tip").id for b in arm.pads]
            self.assertAlmostEqual(
                mj.mj_geomDistance(m, d, *tips, 0.5, None), gap, delta=3.0e-6
            )

    def test_connector_calibration(self):
        with session():
            from toolspace.contact import surfaces
            from precisionheader.tool import measured

            for robot in ("piper", "l5"):
                with self.subTest(robot=robot):
                    self.assertEqual(sum(p.grip for p in surfaces(robot)), 2)
                    self.assertTrue(
                        all(f.clipped is not None for f in measured(robot).fingers)
                    )
                    # The industry-specific pad calibration must only affect its own tree.
                    root, _, chains, _ = rig.base(robot)
                    for pad in chains[0].pads:
                        self.assertIsNotNone(root.find(f".//body[@name='{pad}/guard']"))


if __name__ == "__main__":
    unittest.main()
