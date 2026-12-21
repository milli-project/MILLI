"""Independent ICSP section and chamfer checks. No renderer or rollout required."""
from pathlib import Path
import json
import sys
from types import SimpleNamespace
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import milli_sim

with milli_sim.session():
    from throughhole.audit import geometry
    from throughhole.metrology import metrology, section_margin_um, static_limits
    from throughhole.model import Config, LAND, THICK, TAIL, TIP


def station(c):
    return SimpleNamespace(c=c, names=[f'tail{i}' for i in range(1, 7)])


def pose(c, xyz, tilt=0., yaw=0.):
    orient = c.R @ Rotation.from_euler('xz', [tilt, yaw], degrees=True).as_matrix()
    return np.r_[c.world(xyz)*.001, np.roll(Rotation.from_matrix(orient).as_quat(), 1)]


class ICSPMetrology(unittest.TestCase):
    def test_static_thresholds_straddle_both_face_audit(self):
        previous = 0.
        for diameter in (.91, .93, .95, 1.01):
            c = Config(diameter=diameter)
            limits = static_limits(c)
            self.assertGreater(limits['diagonal_um'], previous)
            previous = limits['diagonal_um']
            self.assertAlmostEqual(previous, 500*(diameter-np.sqrt(2.)*c.width), places=7)
            self.assertGreater(limits['axis_um'], limits['diagonal_um'])
            for sign in (-1, 1):
                axis = (limits['axis_um'] + sign*.1)/1000
                diag = (limits['diagonal_um'] + sign*.1)/np.sqrt(2.)/1000
                yaw = limits['yaw_deg'] + sign*.002
                for x, y, angle in ((axis, 0., 0.), (diag, diag, 0.), (0., 0., yaw)):
                    with self.subTest(diameter=diameter, x=x, y=y, yaw=angle):
                        q = pose(c, [x, y, LAND], yaw=angle)
                        a = geometry(station(c), q[None])
                        self.assertEqual(all(a['through']), sign < 0)

    def test_tilt_compensation_is_coupled_to_translation(self):
        c = Config(angle=33., sides=48)
        limits = static_limits(c)
        tilt = .5*(limits['tilt_x_deg']+limits['tilt_x_centered_deg'])
        offset = -.5*(LAND+THICK)*np.tan(np.deg2rad(tilt))
        self.assertLess(section_margin_um(c, tilt_x_deg=tilt), 0.)
        self.assertGreater(section_margin_um(c, (0., offset), tilt_x_deg=tilt), 0.)
        for y, yaw, angle in ((0., 0., tilt), (offset, 0., tilt), (.009, .12, -.41)):
            xyz = [.002, y, LAND]
            q = pose(c, xyz, tilt=angle, yaw=yaw)
            audited = geometry(station(c), q[None])
            self.assertAlmostEqual(section_margin_um(c, xyz[:2], yaw, angle),
                                   min(audited['radial_clearance_um']), delta=.0001)

    def test_diagonal_first_contact_has_closed_form(self):
        # A 45-degree ray strikes a polygon vertex. No facet code is needed.
        c = Config(angle=-41.)
        shift = .060
        expected = TIP*(.5*c.diameter/np.sqrt(2.) - shift - .145)/(.5*c.width - .145)
        raw = np.zeros((4, 32))
        raw[:, 0] = np.arange(4)*25.e-6
        raw[0, 10] = 1.e-6
        raw[1, [10, 14]] = [.14, .23]
        raw[2, 11] = 1.7
        for yaw in (0., 180.):
            self.assertAlmostEqual(section_margin_um(c, yaw_deg=yaw), section_margin_um(c))
            raw[:, 1:8] = pose(c, [shift, shift, LAND+TAIL-expected-.003], yaw=yaw)
            a = metrology(station(c), raw)
            json.dumps(a, allow_nan=False)
            first = a['first_contact']
            self.assertEqual(first['time_s'], raw[1, 0])
            self.assertEqual(first['pins'], [1, 5])
            self.assertAlmostEqual(first['normal_N'], .37)
            self.assertAlmostEqual(first['predicted_depth_um'], expected*1000, places=7)
            self.assertAlmostEqual(first['error_um'], 3., places=7)

    def test_tilted_contact_from_native_observer(self):
        # One recorded pre-step pose and contact from the 50 µs AC-One fixture,
        # Load.demo(gain=0, release_gap=8.2), nominal board, no reset after pickup.
        c = Config(X=408., Y=0., feed_x=-126., feed_y=-42.)
        raw = np.zeros((1, 32))
        raw[0, :8] = [2.30175, .4080650231034118, -.0000403479253805215, .03527358397513148,
                      .707106770976718, .0000360233311257331, -.000140885072190501, -.7071067764436957]
        raw[0, 14] = .5219648766331147
        first = metrology(station(c), raw)['first_contact']
        self.assertEqual(first['pins'], [5])
        self.assertGreater(first['tilt_deg'], .01)
        self.assertAlmostEqual(first['measured_depth_um'], 302.298, delta=.001)
        self.assertLess(abs(first['error_um']), .1)

    def test_inapplicable_cases_never_fabricate_depth(self):
        raw = np.zeros((2, 32))
        self.assertIsNone(metrology(station(Config()), raw)['first_contact'])
        for c in (Config(bend=4), Config(miss=3), Config(diameter=.85)):
            self.assertIsNone(static_limits(c))
        raw[1, 12] = .1
        for c, x, z in ((Config(), .04, LAND), (Config(), .42, 2.45),
                        (Config(bend=4), .08, 2.35), (Config(miss=3), .08, 2.35)):
            raw[:, 1:8] = pose(c, [x, 0., z])
            result = metrology(station(c), raw)
            json.dumps(result, allow_nan=False)
            self.assertIsNone(result['first_contact']['predicted_depth_um'])
            self.assertIsNone(result['first_contact']['error_um'])


if __name__ == '__main__':
    unittest.main()
