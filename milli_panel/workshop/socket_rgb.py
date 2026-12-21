"""Single-exposure square socket registration from a calibrated RGB head camera."""
import numpy as np
from scipy import ndimage

from .vision import AmbiguousImage, project


def _largest(mask, minimum, feature):
    groups, _ = ndimage.label(mask)
    sizes = np.bincount(groups.ravel())[1:]
    if not len(sizes) or sizes.max() < minimum:
        raise AmbiguousImage(f"Missing {feature}")
    return groups == (1+sizes.argmax())


def sockets(image, calibration):
    """Register the handle stripe and the four screw heads on the green seat.

    The two socket faces can differ considerably in brightness. Use chromatic
    contrast to find the green one, then recover its pose from the screw pattern
    without treating its vertical walls as part of the upper surface.
    """
    r, g, b = np.moveaxis(image.astype(float), 2, 0)
    scale = image.shape[1]/640.
    blue = (b > g+25) & (b > r+45)
    bright = np.minimum(np.minimum(r, g), b) > 145
    near_handle = ndimage.maximum_filter(blue, size=1+2*round(4*scale))
    stripe = _largest(bright & near_handle, max(4, 18*scale**2), "plug stripe")
    points = project(np.argwhere(stripe), calibration, .06725)
    # Physical stripe measures 4 x 18 mm on the top surface.
    dx, dy = np.ptp(points[:, :2], axis=0)
    if not (.001 < dx < .007 and .012 < dy < .022):
        raise AmbiguousImage("Inconsistent plug stripe")
    start = points.mean(axis=0)-[.009, 0, .01225]

    green = _largest((g > r+34) & (g > b+9) & (g > 65),
                     500*scale**2, "green socket")
    face = project(np.argwhere(green), calibration, .026)
    approx = face[:, :2].mean(axis=0)
    # Each of the four 5.6 mm fasteners is enclosed by green material.
    spread = np.ptp(image.astype(float), axis=2)
    metal = ndimage.binary_fill_holes(green) & (spread < 34) & (r > 60)
    groups, _ = ndimage.label(metal)
    sizes = np.bincount(groups.ravel())[1:]
    ids = 1+np.flatnonzero((sizes >= max(2, 6*scale**2)) & (sizes <= 35*scale**2))
    if len(ids) < 4:
        raise AmbiguousImage("Missing socket fastener")
    pixels = ndimage.center_of_mass(metal, groups, ids)
    fasteners = project(pixels, calibration, .02665)[:, :2]
    square = .022*np.array([[-1, -1], [-1, 1], [1, -1], [1, 1]])
    distances = np.linalg.norm(fasteners[:, None, :]-approx-square, axis=2)
    if distances.min(axis=0).max() > .007:
        raise AmbiguousImage("Incomplete socket pattern")
    observed = fasteners[distances.argmin(axis=0)]
    center = observed.mean(axis=0)
    centered = observed-center
    # Least-squares planar rotation for the known 44 mm bolt square.
    u, v = square.T
    x, y = centered.T
    yaw = np.arctan2(u@y-v@x, u@x+v@y)
    c, s = np.cos(yaw), np.sin(yaw)
    residual = centered-square @ [[c, s], [-s, c]]
    if abs(yaw) > np.radians(7) or np.linalg.norm(residual, axis=1).max() > .001:
        raise AmbiguousImage("Inconsistent socket pattern")
    return start, np.r_[center, .038-.042], yaw
