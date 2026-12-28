"""Geometry, orientation, load balance and non-interference tests for ICSP metrology."""
import unittest

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

import milli_sim

from tools.check_icsp_gauge import DIAMETERS, PATTERNS, cases
from tools.icsp_gauge_calibration import measured_centres
from tools.icsp_gauge_onset import shoulder
from tools.icsp_gauge_refine import compare
from tools.icsp_gauge_report import axial_signatures, paired, verify_record
from tools.icsp_gauge_views import rim_access


def edge_margin(c, errors, delta):
    """Signed perpendicular distances to the edges of an explicit bore polygon."""
    theta = np.arange(c.sides)*2*np.pi/c.sides
    circle = c.diameter*.5*np.stack((np.cos(theta), np.sin(theta)), axis=1)
    next_edge = np.roll(circle, -1, axis=0) - circle
    corners = c.width*.5*np.array([[1., 1.], [-1., 1.], [-1., -1.], [1., -1.]])
    v = delta - errors[:, None, None, :] + corners[:, None, :] - circle
    cross = next_edge[:, 0]*v[..., 1] - next_edge[:, 1]*v[..., 0]
    return np.min(cross / np.linalg.norm(next_edge, axis=1))


def pose(c, xyz, yaw=0.):
    quat = Rotation.from_euler("z", c.angle+yaw, degrees=True).as_quat()
    return np.r_[c.world(xyz)*.001, np.roll(quat, 1)]


class ThroughHole(unittest.TestCase):
    def test_paired_design_rejects_changed_inputs_and_clearances(self):
        c = next(cases())
        r = dict(steps=40, commands=1, issued=1, halt=False, command_sha256="a",
                 issued_sha256="a", design_fails=[], design_pass=True, design_through=[True]*6,
                 observed_fit=True, observed_through=[True]*6, force_balance_error_N=0.,
                 centred_um=-12.)
        verify_record(c, r, "a")
        with self.assertRaises(ValueError):
            verify_record(c, r, "b")
        with self.assertRaises(ValueError):
            verify_record(c, dict(r, steps=39), "a")
        with self.assertRaises(ValueError):
            paired([r], [dict(r, centred_um=-11.)])
        self.assertEqual(paired([r], [r])["p"], 1.)

    def test_symmetry_optimum_and_paired_inputs(self):
        with milli_sim.session():
            from throughhole.gauge import Config, margin, registration
            self.assertEqual(len(list(cases())), 126)
            for seed in range(16):
                offsets = [registration(seed, mode) for mode in PATTERNS]
                np.testing.assert_array_equal(abs(offsets[0]), abs(offsets[1]))
                self.assertLessEqual(np.linalg.norm(offsets[0][0]), .05)
                for diameter in DIAMETERS:
                    c = Config(diameter=diameter)
                    self.assertAlmostEqual(margin(c, offsets[0]), margin(c, offsets[1]))
                    for off in offsets:
                        centre = off.mean(axis=0)
                        self.assertAlmostEqual(margin(c, off, centre), edge_margin(c, off, centre))
                        for delta in ([.01, 0.], [0., -.025], [-.03, .012]):
                            self.assertLessEqual(edge_margin(c, off, centre+delta),
                                                 margin(c, off, centre)+1.e-12)

    def test_refinement_is_matched_by_seed_and_rejects_repeated_trials(self):
        rows = []
        for seed in range(16):
            for mode in PATTERNS:
                for step in (25., 12.5):
                    fit = seed > 0 or step == 25.
                    case = dict(action="nominal", step=step, diameter=.95, seed=seed, mode=mode)
                    record = dict(command_sha256="command", offsets_mm=[[seed, 0.]]*6,
                                  observed_fit=fit, halt=not fit, design_pass=fit, design_fails=[],
                                  optimal_um=1., centred_um=1., deepest_apex=[1, 2, 3, 4, 5, 6])
                    rows.append(dict(case=case, result=record))
        result = compare(rows[::-1])
        self.assertEqual(result["patterns"]["common"]["lost"], [0])
        self.assertEqual(result["patterns"]["alternating"]["finer"]["passed"], 15)
        with self.assertRaises(ValueError):
            compare(rows+[rows[0]])
        with self.assertRaises(ValueError):
            compare(rows[1:])
        rows[1]["result"]["command_sha256"] = "different"
        with self.assertRaises(ValueError):
            compare(rows)

    def test_compiled_geometry_keeps_six_closed_rings(self):
        with milli_sim.session():
            from throughhole.gauge import Coupon, REFERENCE, registration
            from throughhole.model import PADS, scene
            fixed = Coupon(REFERENCE, np.zeros((6, 2)))
            self.assertEqual(fixed.xml, scene(REFERENCE))
            shifted = Coupon(REFERENCE, registration(4, "alternating"))
            np.testing.assert_allclose(measured_centres(shifted), PADS+shifted.offsets,
                                       rtol=0, atol=1.e-6)
            np.testing.assert_array_equal(fixed.d.qpos, shifted.d.qpos)
            np.testing.assert_array_equal(fixed.m.body_mass, shifted.m.body_mass)
            self.assertEqual(fixed.m.ngeom, shifted.m.ngeom)
            self.assertFalse(np.array_equal(fixed.m.mesh_vert, shifted.m.mesh_vert))
            with self.assertRaises(ValueError):
                Coupon(REFERENCE, np.full((6, 2), .05))

    def test_rim_occlusion_with_stationary_head(self):
        with milli_sim.session():
            from throughhole.gauge import Coupon, LAND, REFERENCE
            s = Coupon(REFERENCE, np.zeros((6, 2)))
            groups, colours = s.m.geom_group.copy(), s.m.geom_rgba.copy()
            empty = rim_access(s, "head")
            self.assertEqual(empty["in_frame"], 384)
            self.assertNotIn("header", empty["first_hit"])
            s.d.qpos[16:] = pose(s.c, [0., 0., LAND])
            mj.mj_forward(s.m, s.d)
            seated = rim_access(s, "head")
            self.assertGreater(seated["first_hit"]["header"], 0)
            self.assertLess(sum(seated["clear_per_hole"]), sum(empty["clear_per_hole"]))
            np.testing.assert_array_equal(s.m.geom_group, groups)
            np.testing.assert_array_equal(s.m.geom_rgba, colours)

    def test_force_references_match_compiled_shank_and_bevel(self):
        with milli_sim.session():
            from throughhole.gauge import Coupon, PADS, REFERENCE
            s = Coupon(REFERENCE, np.zeros((6, 2)))
            for i, p in enumerate(PADS):
                g = s.m.geom(f"tail{i+1}")
                k = g.dataid.item()
                start = s.m.mesh_vertadr[k]
                vertices = s.m.mesh_vert[start:start+s.m.mesh_vertnum[k]]
                R = Rotation.from_quat(np.roll(g.quat, -1)).as_matrix()
                v = (vertices @ R.T + g.pos)*1000 - np.r_[p, 0.]
                for level, radius in ((0., .3175), (-2.16, .3175), (-2.54, .145)):
                    corners = v[np.abs(v[:, 2]-level) < 1.e-6, :2]
                    self.assertEqual(len(corners), 4)
                    np.testing.assert_allclose(abs(corners), radius, rtol=0., atol=1.e-6)
                self.assertEqual(g.friction[0], .21)
                self.assertEqual(s.m.geom(f"barrel{i+1}_000").friction[0], .21)
            theory = axial_signatures([])
            self.assertEqual(theory["shank"], .21)
            self.assertLess(theory["bevel_face"], theory["bevel_corner"])

    def test_measured_hole_frame_and_tip_mapping(self):
        with milli_sim.session():
            from throughhole.gauge import Coupon, LAND, REFERENCE
            from throughhole.gauge_meter import apex_map, observed_holes
            from throughhole.audit import geometry
            off = np.tile([.05, 0.], (6, 1))
            s = Coupon(REFERENCE, off)
            for yaw, mapping in ((0., [1, 2, 3, 4, 5, 6]), (180., [6, 5, 4, 3, 2, 1])):
                q = pose(s.c, [.05, 0., LAND], yaw)
                original = q.copy()
                reference = geometry(s, q[None, :])
                measured, margins = observed_holes(s, q[None, :], reference)
                self.assertFalse(any(reference["through"]))
                self.assertTrue(all(measured))
                self.assertGreater(min(margins), 25.)
                self.assertEqual(apex_map(s, q), mapping)
                np.testing.assert_array_equal(original, q)
            wrong = pose(s.c, [.05, 2.54, 2.54])
            self.assertEqual(apex_map(s, wrong), [0, 0, 1, 2, 3, 4])
            short = pose(s.c, [.05, 0., .5])
            reference = geometry(s, short[None, :])
            self.assertFalse(any(observed_holes(s, short[None, :], reference)[0]))
            self.assertEqual(apex_map(s, short), [1, 2, 3, 4, 5, 6])

    def test_command_synthesis_does_not_edit_the_live_station(self):
        with milli_sim.session():
            from throughhole.gauge import Coupon, Plan, REFERENCE, commands_for
            s = Coupon(REFERENCE, np.zeros((6, 2)))
            before = s.d.qpos.copy()
            commands = np.stack([s.c.joints([0, 0, z], 6.45) for z in (3., 3., .32)])
            plan = Plan(commands, np.array(["align", "align", "enter"]), None, np.zeros(3))
            transformed, _ = commands_for(s, plan, "roll")
            np.testing.assert_array_equal(s.d.qpos, before)
            scratch = mj.MjData(s.m)
            frames = []
            for q in (commands[-1], transformed[-1]):
                scratch.qpos[s.active] = q
                mj.mj_forward(s.m, scratch)
                frames.append(scratch.site(s.tip).xmat.reshape(3, 3).copy())
            delta = Rotation.from_matrix(frames[1] @ frames[0].T).as_rotvec(degrees=True)
            np.testing.assert_allclose(s.c.R.T @ delta, [1.2, 0., 0.], atol=1.e-8)

    def test_projected_shank_clearance_before_contact(self):
        with milli_sim.session():
            from throughhole.gauge import LAND, REFERENCE, TAIL, registration
            from throughhole.model import TIP
            c = REFERENCE
            z = LAND+TAIL-TIP+.001
            for mode in PATTERNS:
                offsets = registration(0, mode)
                for dx in ([.003, .002], [.045, .030]):
                    r = shoulder(c, offsets, pose(c, [*dx, z]))
                    self.assertAlmostEqual(r["lowest_shoulder_above_land_um"], 1.)
                    self.assertAlmostEqual(r["projected_margin_um"], edge_margin(c, offsets, dx)*1000)
                turned = shoulder(c, offsets, pose(c, [0., 0., z], yaw=1.2))
                self.assertLess(turned["projected_margin_um"], 0.)

    def test_force_direction_on_panel_impact_and_side_contact(self):
        # Two isolated initial contact fixtures, never used to claim a full insertion.
        with milli_sim.session():
            from throughhole.gauge import Coupon, REFERENCE, TAIL
            from throughhole.gauge_meter import LeadForces, Meter
            for hit_board in (True, False):
                s = Coupon(REFERENCE, np.zeros((6, 2)))
                position = [0., 2.54, TAIL-.0005] if hit_board else [.036, 0., .6]
                s.d.qpos[16:] = pose(s.c, position)
                mj.mj_forward(s.m, s.d)
                meter = Meter(s)
                sensor = LeadForces(s)
                rows = np.zeros((2, 32))
                for i in range(2):
                    meter.interval(rows[i:i+1])
                    sensor.measure(s, rows[i])
                self.assertLess(sensor.balance_error, 1.e-8)
                if hit_board:
                    self.assertGreater(sensor.panel_peak, 0.)
                    self.assertEqual(sensor.wall_peak, 0.)
                    self.assertGreater(rows[0, 18], 0.)
                else:
                    self.assertGreater(sensor.lateral_peak, 0.)
                    self.assertEqual(sensor.panel_peak, 0.)
                    self.assertAlmostEqual(rows[:, 10:16].sum(axis=1).max(), sensor.wall_peak)


if __name__ == "__main__":
    unittest.main()
