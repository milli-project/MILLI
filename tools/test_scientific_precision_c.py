"""Static geometry and contact probes for the materials, mechanics and weighing benches.

Only isolated test fixtures receive imposed poses. Trajectory replay tests use the controller's
commands and never set the state of a moving part.
"""

import math
import unittest

import mujoco as mj
import numpy as np

from engine.milli_scientific.workcells.benchtest import Trial, setup
from engine.milli_scientific.workcells.expanded import incline, rotor, scanner, spring


def fixture(key):
    _, scene = setup(key)
    trial = Trial(scene)
    return trial.m, trial.d, scene


def gap(m, d, a, b):
    return 1000 * mj.mj_geomDistance(m, d, m.geom(a).id, m.geom(b).id, 0.02, None)


def measure(m, d, scene):
    mj.mj_forward(m, d)
    return scene.read(m, d)


def check_lead(m, angle, travel, lead_mm):
    """Verify the actual passive coupling in compiled SI units, not a controller constant."""
    indices = np.flatnonzero(
        (m.eq_type == mj.mjtEq.mjEQ_JOINT)
        & (m.eq_obj1id == m.joint(angle).id)
        & (m.eq_obj2id == m.joint(travel).id)
    )
    np.testing.assert_equal(indices.size, 1)
    i = indices.item()
    np.testing.assert_equal(m.eq_active0[i], 1)
    np.testing.assert_allclose(m.eq_data[i, :5], [0, 2000 * math.pi / lead_mm, 0, 0, 0], rtol=1e-7)


class ScientificPrecisionC(unittest.TestCase):
    def test_s21_independent_brake_release(self):
        m, d, s = fixture("S21")
        check_lead(m, "near/angle", "near/advance", 5.4)
        self.assertGreater(measure(m, d, s)["near/clamp"], 0.5)
        d.joint("near/angle").qpos[0] = math.radians(-28)
        d.joint("near/advance").qpos[0] = -0.000420
        r = measure(m, d, s)
        self.assertEqual(r["near/clamp"], 0)
        self.assertGreater(r["far/clamp"], 0.5)
        self.assertGreater(gap(m, d, "near/brake", "rail"), 0.40)

    def test_s22_pin_and_contact_footprint(self):
        m, d, s = fixture("S22")
        check_lead(m, "upper/turn", "upper/advance", 3.744)
        original = measure(m, d, s)
        a = math.radians(0.46)
        d.joint("upper/twist").qpos[0] = a
        r = measure(m, d, s)
        self.assertAlmostEqual(r["upper/pin"], 0.04)
        self.assertAlmostEqual(r["upper/pin_offset"], -11.7 * math.sin(a))
        self.assertGreater(abs(r["upper/pin_offset"]), 0.075)
        self.assertGreater(r["upper/guide"], 0)
        loss = 6 * math.sin(a) + 8 * (math.cos(a) - 1)
        self.assertAlmostEqual(original["upper/seat"] - r["upper/seat"], loss)

    def test_s23_flush_heads_and_seats(self):
        m, d, _ = fixture("S23")
        for row in range(2):
            for index in range(7):
                head = f"flush{row}/{index}"
                g = m.geom(head).id
                top = (d.geom_xpos[g, 2] + m.geom_size[g, 1]) * 1000
                self.assertAlmostEqual(top, scanner.LEVEL)
                for quadrant in range(4):
                    for facet in range(1, scanner.BORE_SIDES // 4):
                        wall = f"{head}/rim{quadrant}/{facet}"
                        self.assertNotEqual(m.geom_contype[m.geom(wall).id], 0)
                        self.assertAlmostEqual(gap(m, d, head, wall), 0.020, delta=0.0001)
                    self.assertAlmostEqual(
                        gap(m, d, head, f"{head}/seat{quadrant}/1"), 0, delta=0.0001
                    )

    def test_s24_crown_tangent_to_tilting_bed(self):
        m, d, _ = fixture("S24")
        check_lead(m, "crank", "rise", 17)
        for angle in (0, 6, 15):
            lift = incline.height(angle)
            d.joint("incidence").qpos[0] = math.radians(angle)
            d.joint("seat").qpos[0] = 0
            d.joint("rise").qpos[0] = lift / 1000
            d.joint("crank").qpos[0] = lift * 2 * math.pi / 17
            mj.mj_forward(m, d)
            self.assertAlmostEqual(gap(m, d, "crown", "incline"), 0, places=6)

    def test_s25_ground_ends_and_wire(self):
        m, d, s = fixture("S25")
        check_lead(m, "handwheel", "feed", 1.27)
        # Two adjacent trapezia meet at a common radial edge and carry no redundant area.
        for blocks in (spring.TOP, spring.BASE):
            self.assertEqual(len(blocks), 48)
            for j, name in enumerate(blocks):
                g = m.geom(name).id
                self.assertEqual(m.geom_type[g], mj.mjtGeom.mjGEOM_MESH)
                self.assertNotEqual(m.geom_contype[g], 0)
                self.assertAlmostEqual(gap(m, d, name, blocks[j - 1]), 0, delta=1e-4)
        self.assertGreater(measure(m, d, s)["stock"], 0.1)
        self.assertLess(spring.COIL_R * (1 - math.cos(math.pi / spring.SEGMENTS)), 0.016)
        self.assertEqual(len(spring.HELIX), 7 * 48)

    def test_s26_floor_releases_at_five_locations(self):
        m, d, s = fixture("S26")
        self.assertGreater(measure(m, d, s)["desk_N"], 0.5)
        R = d.xmat[s.tray].reshape(3, 3)
        for x, y in s.points:
            p = d.xpos[s.tray] + R @ np.array([x, y, -0.005]) / 1000
            d.joint("weight/free").qpos[:3] = p
            r = measure(m, d, s)
            self.assertGreater(r["sole_N"], 0)
            self.assertEqual(r["bad"], 0)
            d.joint("weight/free").qpos[:3] += 0.0032 * R[:, 2]
            self.assertEqual(measure(m, d, s)["sole_N"], 0)

    def test_s27_coarse_slot_and_floor(self):
        m, d, s = fixture("S27")
        self.assertGreater(measure(m, d, s)["seat/hundred"], 0.01)
        d.joint("lift/hundred").qpos[0] = 0.0035
        r = measure(m, d, s)
        self.assertEqual(r["seat/hundred"], 0)
        self.assertGreater(r["seat/ten"], 0.01)
        d.joint("pos/hundred").qpos[0] = 0.018
        d.joint("lift/hundred").qpos[0] = 0.00329
        r = measure(m, d, s)
        self.assertGreater(r["wall/hundred"], 0)
        self.assertEqual(r["seat/hundred"], 0)

    def test_s28_moving_bob_occludes_gate(self):
        m, d, s = fixture("S28")
        check_lead(m, "turn", "push", 6.48)
        self.assertEqual(s.sense(m, d), (True, False))
        d.joint("swing").qpos[0] = math.radians(9)
        mj.mj_forward(m, d)
        self.assertEqual(s.sense(m, d), (False, False))

    def test_s29_keyway_and_independent_shoe(self):
        m, d, s = fixture("S29")
        check_lead(m, "north/turn", "north/push", 2.808)
        for side in rotor.SIDES:
            names = {
                m.geom(i).name
                for i in range(m.ngeom)
                if m.geom(i).name.startswith(side + "/collar")
            }
            expected = {f"{side}/collar{i:02}" for i in range(100) if not 68 <= i <= 82}
            self.assertSetEqual(names, expected)
            for name in names:
                clearance = gap(m, d, name, "rod")
                self.assertGreaterEqual(clearance, 0.2999)
                self.assertLess(clearance, 0.3051)
        d.joint("north/push").qpos[0] = 0.000136
        d.joint("north/turn").qpos[0] = math.radians(136 / 7.8)
        r = measure(m, d, s)
        self.assertGreater(r["north/pressure"], 0)
        self.assertEqual(r["south/pressure"], 0)

    def test_s30_stem_runs_through_bore(self):
        m, d, s = fixture("S30")
        r = measure(m, d, s)
        for n in ("left", "right", "back"):
            self.assertGreater(r[n + "/load"], 0.1)
        for n in ("left", "right"):
            check_lead(m, n + "/angle", n + "/screw", 1.5)
            lower, upper = m.joint(n + "/angle").range
            for angle in (lower, 0, upper):
                d.joint(n + "/screw").qpos[0] = 0.0015 * angle / (2 * math.pi)
                d.joint(n + "/angle").qpos[0] = angle
                mj.mj_forward(m, d)
                for j in range(64):
                    clearance = gap(m, d, f"{n}/bearing/{j:02}", n + "/threads")
                    self.assertAlmostEqual(clearance, 0.020, delta=0.0002)


if __name__ == "__main__":
    unittest.main()
