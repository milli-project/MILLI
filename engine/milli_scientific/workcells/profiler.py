"""Virtual beam profilers in calibrated image space and a nominal optical response.
No screw angle, support force, hidden mask or target transform is exported.
"""

import numpy as np
from .core import rot

FIELD = 240
SCALE = 0.022  # mm per pixel


def footprints(centers, adjustments):
    """Nominal ray-matrix calibration from a 0.5 mm lead and 30 x 20 mm support triangle."""
    from .mirrors import BASIS, PORTS

    point = centers[0] + np.array([210.0, 0.0, 0.0])
    direction = np.array([-1.0, 0.0, 0.0])
    for c, B, (y, p) in zip(centers, BASIS, np.asarray(adjustments).reshape(2, 2) * (0.5 / 360.0)):
        Q = rot("XZ", [np.degrees(p / 20.0), np.degrees(-y / 30.0)])
        n = B @ Q @ [0, -1.0, 0]
        anchor = c + B @ (np.array([0.0, 5.75 + 0.5 * y + 0.425 * p, 0.0]) + Q @ [0.0, -5.75, 0.0])
        point += direction * ((anchor - point) @ n / (direction @ n))
        direction -= 2 * (direction @ n) * n
    s = (PORTS[:2] + centers[1][0] - point[0]) / direction[0]
    return (point[1:] - centers[1][1:]) + s[:, None] * direction[1:]


def calibration(centers):
    e = np.eye(4, dtype=float)
    return np.stack(
        [0.5 * (footprints(centers, row) - footprints(centers, -row)).ravel() for row in e], axis=1
    )


def images(yz, count, edge, index=0):
    # Aperture plane samplers. A clipped beam does not expose a downstream centroid.
    u = (np.arange(FIELD, dtype=float) - 0.5 * (FIELD - 1)) * SCALE
    rng = np.random.default_rng(31845 + index)
    result = []
    for i, point in enumerate(yz[:2]):
        frame = rng.normal(4.0, 0.65, (FIELD, FIELD))
        if count == 2 and edge > 0 and (not i or np.linalg.norm(yz[0]) + 0.5 <= 1.5):
            r = np.hypot(u[None, :] - point[0], -u[:, None] - point[1])
            frame += np.where(r < 0.5, 232.0 * np.exp(-2 * (r / 0.5) ** 2), 0.0)
        result.append(np.uint8(np.clip(frame + 0.5, 0, 255)))
    return result


def read(image):
    values = np.maximum(0.0, image.astype(float) - 8.0)
    v, u = np.indices(values.shape, dtype=float)
    if values.sum() < 3000:
        return None
    return np.array(
        [
            (np.average(u, weights=values) - (FIELD - 1) * 0.5) * SCALE,
            ((FIELD - 1) * 0.5 - np.average(v, weights=values)) * SCALE,
        ]
    )
