"""Subpixel polar sampling of the moving needle and the two red bezel indexes."""

import numpy as np
import cv2
from .camera import project


def read_dial(image, lens, C, B):
    def sample(channel, angles, radii, depth):
        theta = np.radians(angles)[:, None]
        r = np.asarray(radii)[None, :]
        x, z = r * np.sin(theta), r * np.cos(theta)
        xyz = np.stack((x, np.full_like(x, depth), z), axis=-1) @ B.T + C
        uv = project(lens, xyz).astype(np.float32)
        return cv2.remap(np.asarray(channel, dtype=np.float32), uv, None, cv2.INTER_LINEAR)

    def locate(xs, profile, threshold):
        i = np.argmax(profile)
        if profile[i] < threshold:
            raise RuntimeError("dial is not legible")
        cluster = np.where(abs(xs - xs[i]) < 2.5, np.maximum(profile - 0.42 * profile[i], 0), 0)
        return float(np.average(xs, weights=cluster))

    R, G, Bchannel = image.astype(float).transpose((2, 0, 1))
    red = np.maximum(0, R - np.maximum(G, Bchannel))
    angles = np.linspace(-180.0, 180.0, 3601)
    ink = 255.0 - np.mean(image, axis=2)
    p = sample(ink, angles, np.linspace(6.5, 21.0, 56), -15.805)
    hand = locate(angles, np.median(p, axis=1), 85.0)
    index = np.linspace(-140.0, 100.0, 2401)
    a = sample(red, index - 18.0, np.linspace(25.3, 27.45, 12), -18.09).mean(1)
    b = sample(red, index + 18.0, np.linspace(25.3, 27.45, 12), -18.09).mean(1)
    bezel = locate(index, np.sqrt(a * b), 70.0)
    return dict(
        needle_deg=hand,
        bezel_deg=bezel,
        offset_deg=(hand - bezel + 180) % 360 - 180,
        needle_peak=float(np.median(p, axis=1).max()),
        index_peak=float(np.sqrt(a * b).max()),
    )
