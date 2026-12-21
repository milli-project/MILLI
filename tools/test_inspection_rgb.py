"""Image-only inspection checks. No renderer or privileged episode state."""
import unittest

import numpy as np

from milli_panel.workshop.inspection_rgb import locate, tray_center
from milli_panel.workshop.vision import AmbiguousImage


# A downward-looking camera. Forward projection here is deliberately independent
# of the inverse-calibration code used by the perception functions.
CAM = dict(fx_fy_cx_cy=(400., 400., 159.5, 119.5), xyz_m=[.338, .058, .116],
           xyzw=[0., 0., 0., 1.])
NOMINAL = np.array(CAM["xyz_m"][:2])
OFFSET = np.array([.004, -.002])


def footprint(x, y, height, tilt=0.):
    rows, cols = np.mgrid[:240, :320]
    rx, ry = (cols-159.5)/400, (119.5-rows)/400
    c, s = np.cos(tilt), np.sin(tilt)
    depth = (CAM["xyz_m"][2]+.042-height)/(c+rx*s)
    return (c*rx-s)*depth+.13*np.tan(tilt)-x, ry*depth-y


def carrier(angle, omitted=(), tilt=0.):
    """Rasterize the disk plane and the visible height of each shadowed post."""
    rgb = np.full((240, 320, 3), [23, 88, 82], dtype=np.uint8)
    for z in (.02806, .033, .034, .035, .0359):
        dx, dy = footprint(*OFFSET, z, tilt)
        u = np.cos(angle)*dx+np.sin(angle)*dy
        v = -np.sin(angle)*dx+np.cos(angle)*dy
        if z == .02806:
            rgb[(np.abs(u)-.012)**2+(np.abs(v)-.008)**2 <= .00145**2] = [177, 179, 172]
        else:
            x, y = .00127, .00254
            for pin, (px, py) in enumerate((a, b) for b in (y, 0, -y) for a in (-x, x)):
                if pin not in omitted:
                    rgb[(u-px)**2+(v-py)**2 <= .00045**2] = [69, 56, 32]
    # A much brighter reflection on an SMD pad near the ICSP footprint.
    rgb[114:117, 146:151] = 252
    return rgb


class InspectionRGBTests(unittest.TestCase):
    def test_shadowed_contacts_and_rotated_carrier(self):
        for pin in range(6):
            angle = np.deg2rad(8.8 if pin % 2 else -7.6)
            with self.subTest(omitted=pin):
                center, yaw, n = locate(carrier(angle, (pin,)), CAM, NOMINAL)
                self.assertEqual(n, 5)
                np.testing.assert_allclose(center, [*(NOMINAL+OFFSET), -.026], atol=.0001)
                self.assertAlmostEqual(yaw, angle, delta=.008)
        self.assertEqual(locate(carrier(0.), CAM, NOMINAL)[2], 6)

    def test_oblique_camera_needs_post_and_board_at_separate_depths(self):
        tilt = np.deg2rad(14.)
        camera = dict(CAM, xyzw=[0., np.sin(tilt/2), 0., np.cos(tilt/2)],
                      xyz_m=[NOMINAL[0]+.13*np.tan(tilt), NOMINAL[1], CAM["xyz_m"][2]])
        center, angle, count = locate(carrier(.1, (2,), tilt), camera, NOMINAL)
        self.assertEqual(count, 5)
        self.assertAlmostEqual(angle, .1, delta=.008)
        np.testing.assert_allclose(center[:2], NOMINAL+OFFSET, atol=.0001)

    def test_missing_or_excessive_evidence_is_inconclusive(self):
        with self.assertRaises(AmbiguousImage):
            locate(carrier(.04, (0, 5)), CAM, NOMINAL)
        image = carrier(.04)
        dx, dy = footprint(-.014, 0., .02806)
        image[dx**2+dy**2 < .00145**2] = 206
        with self.assertRaisesRegex(AmbiguousImage, "fiducials"):
            locate(image, CAM, NOMINAL)
        with self.assertRaisesRegex(AmbiguousImage, "fiducials"):
            locate(np.zeros_like(image), {}, NOMINAL)

    def test_tray_rejects_other_green_components_and_ties(self):
        image = np.full((240, 320, 3), [61, 96, 93], dtype=np.uint8)
        for i, x in enumerate((-.032, .032)):
            dx, dy = footprint(x, 0., .004)
            image[(np.abs(dx) < .026) & (np.abs(dy) < .026)] = [19, 106, 83]
            if not i:
                image[40:60, 210:240] = [18, 134, 93]
                result = tray_center(image, CAM)
                np.testing.assert_allclose(result, [.306, .058, -.026], atol=.0004)
        with self.assertRaises(AmbiguousImage):
            tray_center(image, CAM)
        with self.assertRaises(AmbiguousImage):
            tray_center(np.zeros_like(image), {})


if __name__ == "__main__":
    unittest.main()
