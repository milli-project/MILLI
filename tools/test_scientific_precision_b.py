"""Contact geometry and off-axis probes for the metrology and electronics workcells."""

from itertools import product
import math
import unittest

import mujoco as mj
import numpy as np

from engine.milli_scientific.workcells.benchtest import setup
from engine.milli_scientific.workcells.core import Trial, rot
from engine.milli_scientific.workcells.expanded import (
    coating,
    compensation,
    height,
    hook,
    kelvin,
    micrometer,
    multimeter,
    thickness,
)


def station(key, **variant):
    _, scene = setup(key, variant=variant)
    bench = Trial(scene)
    return bench.m, bench.d, scene


def box_vertices(m, d, name):
    geom = m.geom(name)
    offsets = np.array(list(product((-1, 1), repeat=3))) * geom.size
    return 1000 * (d.geom_xpos[geom.id] + offsets @ d.geom_xmat[geom.id].reshape(3, 3).T)


def mesh_vertices(m, d, name):
    geom = m.geom(name)
    shape = m.geom_dataid[geom.id]
    first = m.mesh_vertadr[shape]
    v = m.mesh_vert[first : first + m.mesh_vertnum[shape]]
    return 1000 * (d.geom_xpos[geom.id] + v @ d.geom_xmat[geom.id].reshape(3, 3).T)


def read_pose(m, d, scene):
    d.qvel.fill(0)
    mj.mj_forward(m, d)
    return scene.read(m, d)


class PrecisionInterfaces(unittest.TestCase):
    def test_bezel_ridge_valley_and_frustum(self):
        for tall in (False, True):
            with self.subTest(tall=tall):
                m, d, _ = station("S11", tall=tall)
                cone = m.geom("s11_cone")
                hit = m.geom("s11_cone_hit")
                self.assertEqual(m.geom_dataid[cone.id], m.geom_dataid[hit.id])
                self.assertEqual(hit.type[0], mj.mjtGeom.mjGEOM_MESH)
                np.testing.assert_array_equal(d.geom_xpos[cone.id], d.geom_xpos[hit.id])
                for i in range(144):
                    ridge = m.geom(f"s11_knurl{i}")
                    self.assertEqual(ridge.contype[0], 2)
                    self.assertEqual(ridge.conaffinity[0], 48)
                center = d.body("s11_bezel").xpos * 1000
                axis = d.body("s11_bezel").xmat.reshape(3, 3)[:, 1]

                def outer(name):
                    p = box_vertices(m, d, name) - center
                    return np.linalg.norm(np.cross(p, axis), axis=1).max()

                self.assertLessEqual(outer("s11_rim_hit0"), 28.26)
                self.assertGreater(outer("s11_knurl0") - outer("s11_rim_hit0"), 0.20)

    def test_spindle_lead_and_convex_race(self):
        m, d, scene = station("S12")
        (slot,) = np.flatnonzero(
            (m.eq_type == mj.mjtEq.mjEQ_JOINT)
            & (m.eq_obj1id == m.joint("screw/turn").id)
            & (m.eq_obj2id == m.joint("screw/feed").id)
        )
        self.assertAlmostEqual(2000 * math.pi / m.eq_data[slot, 1], 0.50)
        self.assertEqual(sum(tag == "tooth_N" for tag in scene.watched.values()), 48)
        self.assertEqual(m.geom("pawl").type[0], mj.mjtGeom.mjGEOM_SPHERE)
        center = 1000 * d.body("bearing").xpos
        basis = d.body("bearing").xmat.reshape(3, 3)
        verts = (np.vstack([mesh_vertices(m, d, k) for k in micrometer.BEARING]) - center) @ basis
        edge = verts[np.isclose(verts[:, 0], 3.2, atol=1e-5), 1:]
        angles = np.sort(np.arctan2(edge[:, 0], edge[:, 1]))
        worst = np.diff(np.r_[angles, angles[0] + 2 * math.pi]).max()
        self.assertLess(11.0 * (1 - math.cos(0.5 * worst)), 0.001)

    def test_every_drill_is_open_and_round(self):
        m, d, scene = station("S13")
        center = d.body("coupon").xpos * 1000
        basis = d.body("coupon").xmat.reshape(3, 3)
        drill = [m.geom(i).name for i in range(m.ngeom) if m.geom(i).name.startswith("drill/")]
        self.assertEqual(len(drill), 32 * len(thickness.DRILL))
        vertices = np.array([(mesh_vertices(m, d, name) - center) @ basis for name in drill])
        for u, v, diameter in thickness.DRILL:
            # Confirm no neighboring tile has inadvertently filled the opening.
            p = center + basis @ [v - 112, 104 - u, scene.h + 0.01]
            ray = -basis[:, 2].copy()
            hit = np.full(1, -1, dtype=np.int32)
            depth = mj.mj_ray(m, d, p * 0.001, ray, None, 1, -1, hit)
            self.assertTrue(depth < 0 or depth * 1000 > scene.h + 0.01)
            r = diameter / 2
            relative = vertices[:, :, :2] - (v - 112, 104 - u)
            radius = np.linalg.norm(relative, axis=2)
            sectors = np.isclose(radius, r, atol=1e-5).sum(axis=1) == 4
            self.assertEqual(sectors.sum(), 32)
            chord_centers = (
                relative[sectors][np.isclose(radius[sectors], r, atol=1e-5)]
                .reshape(32, 4, 2)
                .mean(axis=1)
            )
            self.assertGreater(np.linalg.norm(chord_centers, axis=1).min(), r - 0.00242)
        self.assertEqual(len(mesh_vertices(m, d, "lower/face")), 192)

    def test_tilted_ring_over_foil_edge(self):
        m, d, scene = station("S14")
        self.assertEqual(sum(tag.startswith("foil") for tag in scene.watched.values()), 8)
        self.assertEqual(len(mesh_vertices(m, d, "shoe/0")), 38)
        p = coating.CENTER + [*coating.FOIL_CENTER, 2.15]
        p[0] += coating.FOIL_HALF[0] + 1
        self.assertGreater(coating.shoe_clearance(p, [0, 0, 1]), 2)
        tilted = rot("y", 1.0)[:, 2]
        self.assertLess(coating.shoe_clearance(p, tilted), 2)
        p[0] += 5
        self.assertGreater(coating.shoe_clearance(p, tilted), 2)

    def test_height_clearance_uses_lowest_corner(self):
        m, d, scene = station("S15")
        printed = mesh_vertices(m, d, "NIST/print")
        for k in height.TOPS:
            for corner in box_vertices(m, d, "NIST/" + str(k))[1::2]:
                self.assertLess(np.linalg.norm(printed - corner, axis=1).min(), 0.00005)
        d.joint("base/pitch").qpos[:] = math.radians(0.45)
        d.joint("base/roll").qpos[:] = math.radians(-0.3)
        row = read_pose(m, d, scene)
        lower = box_vertices(m, d, "tip/sole")[::2]
        self.assertAlmostEqual(row["clear"], lower[:, 2].min() - height.C[2] - 17)
        for k in (15, 16):
            xy = ((lower - height.SPOTS[k]) @ height.T)[:, :2]
            self.assertAlmostEqual(row["edge" + str(k)], 5 - np.max(np.abs(xy)))

    def test_fiducial_is_not_a_valid_pad(self):
        m, d, scene = station("S16")
        for i, key in enumerate(multimeter.IDS):
            d.joint(key + "/travel").qpos[:] = 0
            marker = d.geom(key + "/fiducial1").xpos.copy()
            marker[2] += 0.000016
            d.joint(key + "/free").qpos[:] = [*marker, 1, 0, 0, 0]
            row = read_pose(m, d, scene)
            self.assertGreater(row["miss" + str(i)], 0.002)
            self.assertEqual(row["correct" + str(i)], 0.0)

    def test_neighbor_includes_bends_pins_and_solder(self):
        m, d, scene = station("S17")
        for piece in hook.NEIGHBOR:
            self.assertNotEqual(m.geom(piece).contype[0], 0)
            for target in hook.RAILS:
                pair = tuple(sorted((m.geom(piece).id, m.geom(target).id)))
                self.assertEqual(scene.watched[pair], "other_N")
        d.joint("axial").qpos[:] = -0.012
        d.joint("vertical").qpos[:] = 0.00147
        row = read_pose(m, d, scene)
        self.assertGreater(row["other_N"], 0.001)

    def test_kelvin_insert_bounds_include_insulating_layer(self):
        m, d, scene = station("S18", insulator="high/source")
        d.joint("high/source/pivot").qpos[:] = math.radians(10)
        d.joint("high/sense/pivot").qpos[:] = math.radians(10)
        row = read_pose(m, d, scene)
        axis = d.body("high").xmat.reshape(3, 3)[:, 1]
        jaws = []
        for side in kelvin.SIDES:
            tag = kelvin.branch("high", side)
            layers = ("contact", "oxide") if side == -1 else ("contact",)
            points = np.vstack(
                [
                    box_vertices(m, d, tag + "/" + layer + str(sign))
                    for layer in layers
                    for sign in kelvin.SIDES
                ]
            )
            jaws.append(points)
        self.assertAlmostEqual(row["high/gap"], (jaws[1] @ axis).min() - (jaws[0] @ axis).max())
        z = np.vstack(jaws)[:, 2]
        self.assertAlmostEqual(row["high/low"], z.min() - 29)
        self.assertAlmostEqual(row["high/high"], 46 - z.max())

    def test_bridge_contact_switch(self):
        m, d, scene = station("S19")
        d.joint("travel").qpos[:] = 0
        for shift, on in ((-7.029, False), (-7.032, False), (-7.050, True), (-7.029, False)):
            d.joint("down").qpos[:] = shift * 0.001
            row = read_pose(m, d, scene)
            self.assertEqual(row["touch"] > 0, shift < -7.030)
            self.assertEqual(row["touch"] > 0.015, on)
            self.assertEqual(row["copper"], 0)
            self.assertEqual(scene.transduce(m, d)[0] != 0, on)

    def test_trimmer_has_a_free_slot_and_tilt_sensitive_depth(self):
        m, d, scene = station("S20")

        def insert(axis, degrees):
            q = d.joint("screwdriver/free").qpos
            q[:3] = (compensation.AXIS - [0, 0, 0.80]) * 0.001
            mj.mju_mat2Quat(q[3:], rot(axis, degrees).ravel())
            return read_pose(m, d, scene)

        aligned = insert("z", 0.0)
        self.assertAlmostEqual(aligned["filling"], 0.8)
        self.assertEqual(aligned["wall_a"] + aligned["wall_b"], 0.0)
        turned = insert("z", 7)
        self.assertGreater(turned["wall_a"] + turned["wall_b"], 0.00035)
        tilted = insert("y", 2)
        self.assertAlmostEqual(tilted["filling"], 0.8 - 1.1 * math.sin(math.radians(2)))


if __name__ == "__main__":
    unittest.main()
