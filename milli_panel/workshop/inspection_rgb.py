"""Inspection from calibrated sensor RGB, including dim and specular brass.

Positions in metres. The board and tray dimensions are public fixture data.
Only the four printed disks, their spacing, and the pin pitch set the search
regions. An incomplete pattern or inconclusive pin causes the policy to hold.
"""
from itertools import product

import numpy as np
from scipy import ndimage
from scipy.spatial.transform import Rotation

from .vision import AmbiguousImage, project


def tray_center(image, calibration):
    """Identify the green tray, then fit the aperture in the metal rim plane."""
    r, g, b = np.moveaxis(image.astype(float), 2, 0)
    green = (g > 42) & (g > 1.7*r) & (b < .91*g)
    labels, n = ndimage.label(green)
    if not n:
        raise AmbiguousImage("No visible sorting tray")
    areas = np.bincount(labels.ravel())[1:]
    if areas.max() < 50 or (areas > .7*areas.max()).sum() != 1:
        raise AmbiguousImage("Ambiguous sorting tray")
    patch = labels == areas.argmax()+1
    # The tray floor is 4 mm above the bench. Its near side is occluded by
    # the lip, and the far wall reflects green. Use green only to identify
    # the aperture, then intersect the *inner rim* rays at 12 mm instead.
    metal = (image.min(axis=2) > 105) & (np.ptp(image, axis=2) < 35)
    openings, _ = ndimage.label(~metal)
    ids = np.bincount(openings[patch])
    region = int(ids.argmax())
    if not region or ids[region] < .9*patch.sum():
        raise AmbiguousImage("No consistent tray aperture")
    interior = openings == region
    if (interior[[0, -1], :].any() or interior[:, [0, -1]].any()
            or patch.sum() < .65*interior.sum()):
        raise AmbiguousImage("Open or obstructed tray rim")
    rim = interior & ~ndimage.binary_erosion(interior)
    points = project(np.argwhere(rim), calibration, .012)
    lo, hi = np.quantile(points, [.01, .99], axis=0)
    # Match a square opening of 52, 60 or 70 mm, allowing for pixel edges.
    size = (hi-lo)[:2]
    if not any(np.max(np.abs(size-width)) < .003 for width in (.052, .060, .070)):
        raise AmbiguousImage("Incomplete sorting tray")
    center = (lo+hi)/2
    center[2] = .016-.042
    return center


def _fiducials(image, calibration, nominal):
    """Fit the 24 by 16 mm mark pattern after rejecting off-size highlights."""
    dark, light = image.min(axis=2), image.max(axis=2)
    white = (dark > 110) & (light-dark < 55)
    labels, _ = ndimage.label(white)
    counts = np.bincount(labels.ravel())
    ids = np.flatnonzero(counts >= 4)
    ids = ids[ids != 0]
    if len(ids) < 4:
        raise AmbiguousImage("Missing PCB fiducials")
    marks = project(ndimage.center_of_mass(white, labels, ids), calibration, .02806)
    # Projected area of a horizontal disk using the camera's local Jacobian.
    fx, fy, *_ = calibration["fx_fy_cx_cy"]
    rays = marks-calibration["xyz_m"]
    depth = -Rotation.from_quat(calibration["xyzw"]).inv().apply(rays)[:, 2]
    expected = np.pi*.00145**2*fx*fy*np.abs(rays[:, 2])/depth**3
    ratio = counts[ids]/expected
    marks = marks[(ratio > .5) & (ratio < 1.55)]
    distance = np.linalg.norm(marks[:, :2]-nominal, axis=1)
    marks = marks[distance < .036]
    return _rectangle(marks)


def _rectangle(marks):
    """Find a unique 24 × 16 mm pattern, even in the presence of bright pads."""
    # A true corner pair shares a 24 mm edge. Across from each endpoint
    # the other two corners must be a short side and a diagonal away.
    distance = np.linalg.norm(marks[:, None, :2]-marks[None, :, :2], axis=2)
    long = np.abs(distance-.024) < .0013
    short = np.abs(distance-.016) < .0013
    diagonal = np.abs(distance-np.hypot(.024, .016)) < .0013
    pose = None
    for i, j in zip(*np.nonzero(np.triu(long, 1))):
        left = np.flatnonzero(short[i] & diagonal[j])
        right = np.flatnonzero(short[j] & diagonal[i])
        for k, m in product(left, right):
            # A rectangle has two long edges. Test it only from the first.
            if i >= min(k, m) or not long[k, m]:
                continue
            rect = marks[[i, j, k, m]]
            rect = rect[np.argsort(rect[:, 0])]
            axis = rect[2:].mean(axis=0)-rect[:2].mean(axis=0)
            center = rect.mean(axis=0)
            angle = np.arctan2(axis[1], axis[0])
            xy = Rotation.from_euler("z", -angle).apply(rect-center)[:, :2]
            if (np.max(np.abs(np.abs(xy)-[.012, .008])) > .00065
                    or len(np.unique(np.sign(xy), axis=0)) != 4):
                continue
            if pose is not None:
                raise AmbiguousImage("Ambiguous PCB fiducials")
            pose = center, angle
    if pose is None:
        raise AmbiguousImage("Inconsistent PCB fiducials")
    return pose


def _pin_sites(calibration, center, angle):
    """Project the upper 3 mm of each post, where the header cannot occlude it."""
    pitch = .00254
    sites = np.array([(x, y, 0.) for y in (1, 0, -1) for x in (-.5, .5)])*pitch
    tips = Rotation.from_euler("z", angle).apply(sites)+center
    tips[:, 2] = .0359-.042
    points = np.vstack([tips, tips-[0., 0., .003]])
    local = Rotation.from_quat(calibration["xyzw"]).inv().apply(points-calibration["xyz_m"])
    fx, fy, cx, cy = calibration["fx_fy_cx_cy"]
    x, y, z = local.T
    pixels = np.column_stack((cy+fy*y/z, cx-fx*x/z))
    # Enclose the 0.635 mm square, with margin for subpixel calibration error.
    radius = .00055*np.sqrt(fx*fy)/-z[:6]
    return zip(pixels[:6], pixels[6:], radius)


def locate(image, calibration, nominal):
    """Return the carrier pose and number of visibly occupied pin positions."""
    center, angle = _fiducials(image, calibration, nominal)
    present = 0
    for start, end, radius in _pin_sites(calibration, center, angle):
        low = np.floor(np.minimum(start, end)-radius).astype(int)
        high = np.ceil(np.maximum(start, end)+radius).astype(int)
        if radius < .8 or np.any(low < 0) or np.any(high >= image.shape[:2]):
            raise AmbiguousImage("Unresolved post position")
        pixels = np.mgrid[low[0]:high[0]+1, low[1]:high[1]+1].reshape(2, -1).T
        direction = end-start
        t = np.clip((pixels-start) @ direction/max(direction @ direction, 1.e-12), 0., 1.)
        distance = np.linalg.norm(pixels-start-t[:, None]*direction, axis=1)
        patch = pixels[distance <= radius]
        r, g, b = image[tuple(patch.T)].astype(float).T
        # In shade the metal can have a lower red channel than the light
        # solder mask. Require warm chroma across several pixels on the post.
        warm = (r-b > 13) & (g-b > 7) & (r > .82*g)
        if warm.sum() >= max(2, .25*len(patch)):
            present += 1
        elif warm.mean() > .1:
            raise AmbiguousImage("Uncertain contact colour")
    if present not in (5, 6):
        raise AmbiguousImage("Incomplete ICSP inspection")
    center[2] = .016-.042
    return center, angle, present
