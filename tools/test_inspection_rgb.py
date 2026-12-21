"""Image-only inspection checks. No renderer or privileged episode state."""

import unittest

import numpy as np

from milli_panel.workshop.inspection_rgb import locate, tray_center
from milli_panel.workshop.vision import AmbiguousImage

# A downward-looking camera. Forward projection here is deliberately independent
# of the inverse-calibration code used by the perception functions.
CAM = {
    "fx_fy_cx_cy": (400.0, 400.0, 159.5, 119.5),
    "xyz_m": [0.338, 0.058, 0.116],
    "xyzw": [0.0, 0.0, 0.0, 1.0],
}
NOMINAL = np.array(CAM["xyz_m"][:2])
OFFSET = np.array([0.004, -0.002])


def footprint(x, y, height, tilt=0.0):
    rows, cols = np.mgrid[:240, :320]
    rx, ry = (cols - 159.5) / 400, (119.5 - rows) / 400
    c, s = np.cos(tilt), np.sin(tilt)
    depth = (CAM["xyz_m"][2] + 0.042 - height) / (c + rx * s)
    return (c * rx - s) * depth + 0.13 * np.tan(tilt) - x, ry * depth - y


def carrier(angle, omitted=(), tilt=0.0):
    """Rasterize the disk plane and the visible height of each shadowed post."""
    rgb = np.full((240, 320, 3), [23, 88, 82], dtype=np.uint8)
    for z in (0.02806, 0.033, 0.034, 0.035, 0.0359):
        dx, dy = footprint(*OFFSET, z, tilt)
        u = np.cos(angle) * dx + np.sin(angle) * dy
        v = -np.sin(angle) * dx + np.cos(angle) * dy
        if z == 0.02806:
            rgb[(np.abs(u) - 0.012) ** 2 + (np.abs(v) - 0.008) ** 2 <= 0.00145**2] = [177, 179, 172]
        else:
            x, y = 0.00127, 0.00254
            for pin, (px, py) in enumerate((a, b) for b in (y, 0, -y) for a in (-x, x)):
                if pin not in omitted:
                    rgb[(u - px) ** 2 + (v - py) ** 2 <= 0.00045**2] = [69, 56, 32]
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
                np.testing.assert_allclose(center, [*(NOMINAL + OFFSET), -0.026], atol=0.0001)
                self.assertAlmostEqual(yaw, angle, delta=0.008)
        self.assertEqual(locate(carrier(0.0), CAM, NOMINAL)[2], 6)

    def test_oblique_camera_needs_post_and_board_at_separate_depths(self):
        tilt = np.deg2rad(14.0)
        camera = dict(
            CAM,
            xyzw=[0.0, np.sin(tilt / 2), 0.0, np.cos(tilt / 2)],
            xyz_m=[NOMINAL[0] + 0.13 * np.tan(tilt), NOMINAL[1], CAM["xyz_m"][2]],
        )
        center, angle, count = locate(carrier(0.1, (2,), tilt), camera, NOMINAL)
        self.assertEqual(count, 5)
        self.assertAlmostEqual(angle, 0.1, delta=0.008)
        np.testing.assert_allclose(center[:2], NOMINAL + OFFSET, atol=0.0001)

    def test_extra_bright_pad_does_not_mask_a_unique_rectangle(self):
        image = carrier(0.04, (2,))
        dx, dy = footprint(OFFSET[0] + 0.004, OFFSET[1], 0.02806)
        # A solder reflection large enough to survive the disk area gate.
        image[dx**2 + dy**2 <= 0.00113**2] = [141, 155, 146]
        center, angle, count = locate(image, CAM, NOMINAL)
        self.assertEqual(count, 5)
        self.assertAlmostEqual(angle, 0.04, delta=0.008)
        np.testing.assert_allclose(center[:2], NOMINAL + OFFSET, atol=0.0001)

    def test_missing_or_excessive_evidence_is_inconclusive(self):
        with self.assertRaises(AmbiguousImage):
            locate(carrier(0.04, (0, 5)), CAM, NOMINAL)
        image = carrier(0.0)
        dx, dy = footprint(*OFFSET, 0.02806)
        # The extra row forms a second valid rectangle sharing two corners.
        image[(np.abs(dx) - 0.012) ** 2 + (dy - 0.024) ** 2 < 0.00145**2] = 206
        with self.assertRaisesRegex(AmbiguousImage, "Ambiguous PCB fiducials"):
            locate(image, CAM, NOMINAL)
        image = carrier(0.0)
        image[(dx - 0.012) ** 2 + (dy - 0.008) ** 2 < 0.0015**2] = 0
        with self.assertRaisesRegex(AmbiguousImage, "fiducials"):
            locate(image, CAM, NOMINAL)
        with self.assertRaisesRegex(AmbiguousImage, "fiducials"):
            locate(np.zeros_like(image), {}, NOMINAL)

    def test_rim_center_is_independent_of_shadowed_floor(self):
        tilt = np.deg2rad(23.0)
        camera = dict(
            CAM,
            xyzw=[0.0, np.sin(tilt / 2), 0.0, np.cos(tilt / 2)],
            xyz_m=[NOMINAL[0] + 0.130 * np.tan(tilt), NOMINAL[1], 0.116],
        )
        for half in (0.026, 0.030, 0.035):
            image = np.full((240, 320, 3), [61, 96, 93], dtype=np.uint8)
            dx, dy = footprint(-0.005, 0.002, 0.012, tilt)
            radius = np.maximum(np.abs(dx), np.abs(dy))
            image[radius < half + 0.004] = [171, 181, 184]
            image[radius < half] = [19, 106, 83]
            image[(radius < half) & (dx < -half + 0.008)] = [22, 38, 31]
            np.testing.assert_allclose(tray_center(image, camera), [0.333, 0.060, -0.026], atol=0.0003)
            image[(np.abs(dy) < 0.002) & (dx < -half + 0.001)] = 0
            with self.assertRaises(AmbiguousImage):
                tray_center(image, camera)

    def test_tray_rejects_other_green_components_and_ties(self):
        image = np.full((240, 320, 3), [61, 96, 93], dtype=np.uint8)
        for i, x in enumerate((-0.032, 0.032)):
            dx, dy = footprint(x, 0.0, 0.012)
            radius = np.maximum(np.abs(dx), np.abs(dy))
            image[radius < 0.030] = [171, 181, 184]
            image[radius < 0.026] = [19, 106, 83]
            if not i:
                image[40:60, 210:240] = [18, 134, 93]
                result = tray_center(image, CAM)
                np.testing.assert_allclose(result, [0.306, 0.058, -0.026], atol=0.0004)
        with self.assertRaises(AmbiguousImage):
            tray_center(image, CAM)
        with self.assertRaises(AmbiguousImage):
            tray_center(np.zeros_like(image), {})


if __name__ == "__main__":
    unittest.main()
