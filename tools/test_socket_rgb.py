"""Synthetic metrology tests for the head-camera-only socket detector."""
import unittest

import numpy as np

from milli_panel.workshop.socket_rgb import sockets
from milli_panel.workshop.vision import AmbiguousImage


def exposure(yaw, green, *, missing=False, displaced=False, stripe=True):
    """Rasterize visible features at three distinct heights, without a simulator."""
    camera = dict(fx_fy_cx_cy=(510., 510., 319.5, 239.5), xyz_m=(0., 0., .46),
                  xyzw=(0., 0., 0., 1.))
    row, col = np.indices((480, 640))
    rays = np.stack((col-319.5, 239.5-row), axis=-1)/510.
    image = np.full((480, 640, 3), [63, 96, 94], dtype=np.uint8)
    # Deliberate achromatic distractor away from the handle.
    image[20:44, 120:145] = [250, 250, 250]
    start, center = np.array([-.048, -.014]), np.array([.035, .013])
    c, s = np.cos(yaw), np.sin(yaw)
    xy = (rays*(.46+.042-.026)-center) @ [[c, -s], [s, c]]
    span = np.abs(xy).max(axis=2)
    image[span < .029] = green
    image[span < .009] = [1, 12, 9]
    bolts = (rays*(.46+.042-.02665)-center) @ [[c, -s], [s, c]]
    for x, y in ((-22, -22), (22, -22), (-22, 22), (22, 22)):
        if x == y == 22:
            if missing:
                continue
            if displaced:
                x -= 4
        image[np.linalg.norm(bolts-[x/1000, y/1000], axis=2) < .0028] = [114, 123, 126]
    x, y = np.moveaxis(rays*(.46+.042-.06725)-start, 2, 0)
    image[(abs(x) < .014) & (abs(y) < .012)] = [30, 82, 141]
    if stripe:
        image[(abs(x-.009) < .002) & (abs(y) < .009)] = [185, 190, 197]
    return image, camera, start, center


class SocketRGBTests(unittest.TestCase):
    def test_registration_under_different_reflections(self):
        for yaw, color in ((-.073, [4, 116, 88]), (.037, [99, 174, 146])):
            with self.subTest(yaw=yaw):
                image, camera, start, center = exposure(yaw, color)
                plug, goal, angle = sockets(image, camera)
                np.testing.assert_allclose(plug, [*start, .013], atol=.0004)
                np.testing.assert_allclose(goal, [*center, -.004], atol=.00025)
                self.assertAlmostEqual(angle, yaw, delta=np.deg2rad(.45))

    def test_missing_or_inconsistent_landmarks_hold_position(self):
        for fault in (dict(missing=True), dict(displaced=True), dict(stripe=False)):
            with self.subTest(fault=fault):
                image, camera, _, _ = exposure(.016, [4, 116, 88], **fault)
                with self.assertRaises(AmbiguousImage):
                    sockets(image, camera)


if __name__ == "__main__":
    unittest.main()
