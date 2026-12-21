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

    def test_tilted_jacket_fits_midplane_but_clips_lip(self):
        # Compare with a single cylindrical capsule at controlled inclinations,
        # against the actual triangulated convex guide sectors in the solver.
        scene = self.cable.Pull("pull", "hard", 0)
        for slope, y, fits in ((.5, .50, True), (.5, .8, False), (-.5, .8, False)):
            points = np.array([[x, y+slope*x, 34.] for x in (12., -12.)])
            with self.subTest(slope=slope, y=y):
                self.assertLess(y+self.cable.JACKET, scene.radius)
                self.assertEqual(self.cable.linked(points, scene.radius), fits)
                root = ET.fromstring(
                    '<mujoco><compiler angle="radian" autolimits="true"/>'
                    '<option ccd_tolerance="1e-12"/><worldbody/></mujoco>')
                scene.add_assets(root)
                world = root.find("worldbody")
                scene.build(ET.Element("worldbody"), world)
                probe = ET.SubElement(world, "body")
                ET.SubElement(probe, "freejoint")
                ET.SubElement(probe, "geom", name="probe", type="capsule", size=".003",
                              fromto=" ".join(map(str, (points*.001).ravel())))
                m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
                d = mj.MjData(m)
                mj.mj_forward(m, d)
                measured = 1000*min(mj.mj_geomDistance(
                    m, d, m.geom("probe").id, m.geom(f"eye/{i}").id, .01, None)
                    for i in range(self.cable.SECTORS))
                # Radial clearance projected onto the normal to the tilted line.
                projected = self.cable.jacket_clearance(points, scene.radius)/np.hypot(1., slope)
                self.assertAlmostEqual(measured, projected, delta=2.e-4)
                self.assertEqual(measured > 0., fits)

    def test_hollow_ferrule_and_compound_inertia(self):
        # Re-integrate the exact solid geometry with MuJoCo's mass compiler.
        scene = self.cable.Thread("thread", "nominal", 0)
        root = ET.fromstring('<mujoco><compiler angle="radian"/><worldbody/></mujoco>')
        scene.add_assets(root)
        world = root.find("worldbody")
        scene.build(world, ET.Element("body"))
        end = world.find("body[@name='terminal']")
        end.remove(end.find("body"))  # flex is a separate inertial chain
        expected = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        end.remove(end.find("inertial"))
        for geom in end.findall("geom"):
            del geom.attrib["mass"]
            name = geom.get("name")
            density = (8450 if name.startswith("ferrule/") else
                       1100 if name.startswith("boot/") else .024/(.028*.024*.024))
            geom.set("density", str(density))
        m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        actual = m.body("terminal")
        reference = expected.body("terminal")
        self.assertAlmostEqual(actual.mass[0], reference.mass[0], delta=1.e-8)
        np.testing.assert_allclose(actual.ipos, reference.ipos, atol=1.e-8)
        np.testing.assert_allclose(np.sort(actual.inertia), np.sort(reference.inertia), rtol=1.e-6)
        # A ray entering the axial bore sees the moulding 56 mm away.
        # A neighbouring ray at r=3.7 mm hits the thin brass face at 10 mm.
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        for radius, distance, name in ((0., 56., "sleeve"), (3.7, 10., "ferrule/0")):
            gid = np.zeros(1, dtype=np.int32)
            origin = d.body("terminal").xpos + [.070, radius*.001, 0.]
            hit = mj.mj_ray(m, d, origin, np.array([-1., 0., 0.]), None, 1, -1, gid)
            self.assertAlmostEqual(hit*1000, distance, delta=1.e-4)
            self.assertEqual(m.geom(gid[0]).name, name)

    def test_crossing_the_side_clearance_changes_measured_contact(self):
        # Same hard fixture, pickup and slow probing motion. Alter only the
        # lateral command by 0.2 mm across the nominal 2.5 mm side clearance.
        for y, hits in ((2.4, False), (2.6, True)):
            with self.subTest(y=y), environment("thread", difficulty="hard") as env:
                from milli_living.reference import Path, yaw
                env.reset(seed=0)
                s, arm = env.scene, env.arms[0]
                path = Path(env.d, env.arms, env.protocol.hz)
                for label, duration, position, gap in (
                        ("approach", 1.35, s.source+[0, 0, 50], .043),
                        ("descend", .5, s.source, None), ("grasp", .32, None, .020),
                        ("hold", .1, None, None), ("lift", .52, [-78, s.source[1], 34], None),
                        ("align", .46, [-78, y, 34], None), ("probe", 1.4, [-62, y, 34], None)):
                    xyz = s.point(position) if position is not None else None
                    path.move(arm, label, duration, xyz, yaw(0.) if xyz is not None else None, gap)
                for action in path.commands:
                    _, _, done, timeout, _ = env.step(action)
                    if done or timeout or s.peak_eye > 1.:
                        break
                report = env.report()
                self.assertTrue(report["grasped"] and report["geometry"]["valid"])
                self.assertFalse(report["success"] or report["fault"] or report["failure"])
                self.assertEqual(report["peak_eye_N"] > 1., hits)
                self.assertLess(report["eye_penetration_mm"], .05)
                trace = env.contact_trace()
                samples = dict(zip(trace["columns"], trace["samples"].T))
                load = samples["eye_normal_N"]
                self.assertAlmostEqual(report["eye_impulse_Ns"], load.sum()/trace["hz"])
                self.assertAlmostEqual(report["eye_contact_s"], (load > 1.e-5).sum()/trace["hz"])
                if hits:
                    first = np.flatnonzero(load > 1.e-5)[0]
                    self.assertEqual(report["first_eye_s"], samples["time_s"][first])
                else:
                    self.assertIsNone(report["first_eye_s"])

    def test_cantilever_sag_against_discrete_static_solution(self):
        # Isolate the same physical lead. Clamp its terminal in space and use
        # one-tenth gravity so the small-deflection approximation applies.
        scene = self.cable.Thread("thread", "nominal", 0)
        root = ET.fromstring(
            '<mujoco><compiler angle="radian" autolimits="true"/>'
            '<option gravity="0 0 -.981" timestep=".0005" integrator="implicitfast"/>'
            '<worldbody/></mujoco>')
        scene.add_assets(root)
        world = ET.Element("worldbody")
        scene.build(world, ET.Element("body"))
        terminal = world.find("body[@name='terminal']")
        terminal.remove(terminal.find("freejoint"))
        root.find("worldbody").append(terminal)
        # Removing the free joint welds the parent to world. MuJoCo then
        # stops automatically filtering the adjacent jacket/boot pair.
        ET.SubElement(ET.SubElement(root, "contact"), "exclude",
                      body1="terminal", body2="lead/0")
        m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        d = mj.MjData(m)

        def height():
            mj.mj_forward(m, d)
            return 2*d.geom("jacket/9").xpos[2]-d.body("lead/9").xpos[2]

        start = height()
        self.assertEqual(d.ncon, 0)
        mj.mj_step(m, d, 60_000)
        self.assertEqual(d.ncon, 0)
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
            # The flexible jacket starts where the stepped boot ends.
            self.assertAlmostEqual(m.body("lead/0").pos[0], -.022)
            self.assertAlmostEqual(m.body("terminal").mass[0], .028568, delta=1.e-6)
            # Ball-joint twist should not be reported as a cable bend.
            for q in env.scene.bends:
                q[:] = [1., 0., 0., 0.]
            env.scene.bends[0][:] = [np.cos(.1), np.sin(.1), 0., 0.]
            self.assertAlmostEqual(env.scene.bend(), 0.)
            env.scene.bends[0][:] = [np.cos(.1), 0., np.sin(.1), 0.]
            self.assertAlmostEqual(env.scene.bend(), np.degrees(.2))


if __name__ == "__main__":
    unittest.main()
