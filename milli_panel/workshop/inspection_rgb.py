"""Inspection from calibrated sensor RGB, including dim and specular brass.

Positions in metres. The board and tray dimensions are public fixture data.
Only the four printed disks, their spacing, and the pin pitch set the search
regions. An incomplete pattern or inconclusive pin causes the policy to hold.
"""
import numpy as np
from scipy import ndimage
from scipy.spatial.transform import Rotation

from .vision import AmbiguousImage, project


def tray_center(image, calibration):
    """Find the dominant green patch and bound it on the tray floor plane."""
    r, g, b = np.moveaxis(image.astype(float), 2, 0)
    green = (g > 42) & (g > 1.7*r) & (b < .91*g)
    labels, n = ndimage.label(green)
    if not n:
        raise AmbiguousImage("No visible sorting tray")
    areas = np.bincount(labels.ravel())[1:]
    if areas.max() < 50 or (areas > .7*areas.max()).sum() != 1:
        raise AmbiguousImage("Ambiguous sorting tray")
    face = project(np.argwhere(labels == areas.argmax()+1), calibration, .004)
    lo, hi = np.quantile(face, [.01, .99], axis=0)
    # The three clear openings are 52 to 70 mm wide. The near rim hides
    # several millimetres of the floor in the oblique head camera.
    if np.any((hi-lo)[:2] < .037) or np.any((hi-lo)[:2] > .077):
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
    if len(marks) != 4:
        raise AmbiguousImage("Ambiguous PCB fiducials")
    # With a yaw of at most nine degrees the two X groups stay disjoint.
    marks = marks[np.argsort(marks[:, 0])]
    axis = marks[2:].mean(axis=0)-marks[:2].mean(axis=0)
    center = marks.mean(axis=0)
    angle = np.arctan2(axis[1], axis[0])
    xy = Rotation.from_euler("z", -angle).apply(marks-center)[:, :2]
    if (np.max(np.abs(np.abs(xy)-[.012, .008])) > .00065
            or len(np.unique(np.sign(xy), axis=0)) != 4):
        raise AmbiguousImage("Inconsistent PCB fiducials")
    return center, angle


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
