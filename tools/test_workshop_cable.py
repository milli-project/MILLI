"""Mechanical and anti-shortcut checks for the through-eye tasks."""
import unittest
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from milli_panel import environment


class CableTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Scene helpers live under the engine session's scoped module path.
        from milli_sim import session
        with session():
            from milli_panel.workshop import thread
            cls.cable = thread

    def test_transit_needs_three_ordered_crossings_and_actual_grip(self):
        def passage(xs, y=0., lost=None):
            stage = np.zeros(1, dtype=int)
            points = [np.array([[x, y, 34.]]) for x in xs]
            for i, (before, after) in enumerate(zip(points, points[1:])):
                self.cable.traverse(before, after, stage, 2.5, i != lost)
            return stage[0]

        self.assertEqual(passage([-7, -4, 3, 7]), 3)
        self.assertEqual(passage([-7, -4, 3, 7, 4]), 2)
        self.assertEqual(passage([-7, -4, 3, 7, 4, -3, -7]), 0)
        self.assertEqual(passage([-4, 3, 7]), 0)  # started inside
        self.assertEqual(passage([-7, 7]), 0)  # jumped over the bore
        self.assertEqual(passage([-7, -4, 3, 7], lost=1), 0)
        self.assertEqual(passage([-7, -4, 3, 7], y=3.), 0)  # fits only the lips

    def test_visible_tip_does_not_imply_shank_clearance(self):
        tip = np.array([20., 0., 34.])
        straight = np.array([1., 0., 0.])
        tilted = np.array([np.cos(.15), 0., np.sin(.15)])
        self.assertAlmostEqual(self.cable.shank_clearance(tip, straight, 6.5), 2.5)
        self.assertLess(self.cable.shank_clearance(tip, tilted, 6.5), 0.)

    def test_linkage_rejects_outside_and_folded_paths(self):
        def linked(xs, y):
            points = np.array([[x, y, 34.] for x in xs])
            return self.cable.linked(points, 6.5)
        self.assertTrue(linked([10, 1, -12], 0))
        self.assertFalse(linked([10, 1, -12], 25))
        self.assertFalse(linked([10, -4, 3, -12], 0))
        self.assertFalse(linked([10, 1, -1], 0))

    def test_cantilever_sag_against_discrete_static_solution(self):
        # Isolate the same physical lead. Clamp its terminal in space and use
        # one-tenth gravity so the small-deflection approximation applies.
        scene = self.cable.Thread("thread", "nominal", 0)
        world = ET.Element("worldbody")
        scene.build(world, ET.Element("body"))
        terminal = world.find("body[@name='terminal']")
        terminal.remove(terminal.find("freejoint"))
        root = ET.fromstring(
            '<mujoco><compiler angle="radian" autolimits="true"/>'
            '<option gravity="0 0 -.981" timestep=".0005" integrator="implicitfast"/>'
            '<worldbody/></mujoco>')
        root.find("worldbody").append(terminal)
        m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        d = mj.MjData(m)

        def height():
            mj.mj_forward(m, d)
            return 2*d.geom("jacket/9").xpos[2]-d.body("lead/9").xpos[2]

        start = height()
        mj.mj_step(m, d, 20_000)
        # At a hinge with j remaining links, gravity applies m*g*h*j²/2.
        # The corresponding rotation moves the tip by another factor j*h.
        pitch = .013
        link_mass = .029*pitch
        spring = .00016/pitch
        predicted = link_mass*.981*pitch**2*sum(j**3 for j in range(1, 11))/(2*spring)
        self.assertLess(np.max(np.abs(d.qvel)), 1.e-4)
        self.assertAlmostEqual(start-height(), predicted, delta=.01*predicted)

    def test_compiled_bore_inertia_and_constitutive_law(self):
        with environment("thread", difficulty="hard") as env:
            env.reset(seed=0)
            m, d = env.m, env.d
            # Check compiled geometry, including MuJoCo's mesh-axis realignment.
            geom = m.geom("eye/0").id
            mesh = m.geom_dataid[geom]
            start = m.mesh_vertadr[mesh]
            vertices = m.mesh_vert[start:start+m.mesh_vertnum[mesh]]
            local = (vertices@d.geom_xmat[geom].reshape(3, 3).T+d.geom_xpos[geom])*1000-env.scene.origin
            self.assertAlmostEqual(local[:, 1].min(), 6.5, places=4)
            ends = np.isclose(np.abs(local[:, 0]), 6.)
            self.assertAlmostEqual(local[ends, 1].min(), 7.5, places=4)
            mass = sum(m.body(f"lead/{i}").mass[0] for i in range(10))
            self.assertAlmostEqual(mass, .029*.130)
            self.assertAlmostEqual(m.joint("bend/0").stiffness[0]*.013, .00016)
            self.assertAlmostEqual(m.body("terminal").ipos[0], .037*4/28)
            # Ball-joint twist should not be reported as a cable bend.
            for q in env.scene.bends:
                q[:] = [1., 0., 0., 0.]
            env.scene.bends[0][:] = [np.cos(.1), np.sin(.1), 0., 0.]
            self.assertAlmostEqual(env.scene.bend(), 0.)
            env.scene.bends[0][:] = [np.cos(.1), 0., np.sin(.1), 0.]
            self.assertAlmostEqual(env.scene.bend(), np.degrees(.2))


if __name__ == "__main__":
    unittest.main()
