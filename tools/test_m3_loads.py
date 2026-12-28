"""Load reduction must preserve sign, travel weighting, peaks and stopped traces."""
import unittest

import numpy as np
from tools.m3_loads import motion, timeline


class Process(unittest.TestCase):
    def test_pitch_and_sign_in_both_directions(self):
        for mode, sign in [("drive", 1), ("undo", -1)]:
            r = np.zeros((12001, 64))
            r[:, 2] = sign*np.arange(len(r))*.001
            r[:, 1] = (6. if sign > 0 else 12.) + .5*r[:, 2]
            r[:, 8] = -2.*sign
            r[:, 3] = r[:, 51] = 1.
            result = motion(r, mode)
            self.assertAlmostEqual(result["pitch_mm"], .5)
            self.assertAlmostEqual(result["yaw_work_mJ"], 2.*12*2*np.pi)
            self.assertAlmostEqual(result["reverse_turns"], 0.)
            self.assertEqual(len(result["bands"]), 24)
            for band in result["bands"]:
                self.assertAlmostEqual(band["drive_mNm"], 2.)
                self.assertAlmostEqual(band["engaged_fraction"], 1.)
                self.assertAlmostEqual(band["travel_turns"], .5)

    def test_pause_does_not_change_travel_weighting(self):
        r = np.zeros((6, 64))
        r[:, 2] = [0., .3, .3, .3, .4, .1]
        r[:, 8] = [-1., 55., 55., -2., 0., 0.]
        result = motion(r, "drive")
        self.assertIsNone(result["pitch_mm"])
        self.assertAlmostEqual(result["reverse_turns"], .3)
        self.assertAlmostEqual(result["bands"][0]["drive_mNm"], 1.25)
        self.assertAlmostEqual(result["peak_abs_torque_mNm"], 55.)
        self.assertNotIn("bands", motion(r, "store"))

    def test_partial_window_and_opposite_spikes(self):
        r = np.zeros((6, 64))
        r[:, 0] = np.arange(6)*.000125
        r[:, 8] = [0., 1., -2., 0., 1., -2.]
        view = timeline(r, "drive", 4)
        self.assertEqual(view["time_s"], [0., .0005])
        self.assertEqual(view["drive_mNm"], [[-1., .25, 2.], [-1., .5, 2.]])
