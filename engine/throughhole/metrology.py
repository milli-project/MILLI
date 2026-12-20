"""Independent fit and first-contact checks for the rigid six-post ICSP model.

Lengths inside this module are millimetres. The static limits concern the shanks
alone. Housing support, allowable tilt and forces remain separate audit gates.
The contact prediction is a geometry check at the observed lateral pose. It
does not predict a controller's accuracy, force magnitude or material yield.
"""
import numpy as np
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation

from .model import LAND, PADS, PITCH, TAIL, THICK, TIP, square


def _bore(c):
    # Each pair of neighbouring vertices defines a flat wall of the drilled hole.
    angles = (np.arange(c.sides) + .5) * (2*np.pi/c.sides)
    return np.stack((np.cos(angles), np.sin(angles)), axis=1), .5*c.diameter*np.cos(np.pi/c.sides)


def _corners(c, half, height):
    xy = (PADS*c.pitch/PITCH)[:, None, :] + square(half)
    return np.concatenate((xy, np.full((*xy.shape[:2], 1), height)), axis=2)


def _holes(rotation):
    # The header is unkeyed. A half-turn reverses the pin-to-hole assignment.
    return PADS if rotation[0, 0] >= 0 else PADS[::-1]


def section_margin_um(c, xy_mm=(0., 0.), yaw_deg=0., tilt_x_deg=0.):
    """Minimum signed wall clearance of straight, extended shanks at both faces.

    The spacer centre is at the top land, displaced by xy_mm. Tilt is about the
    local X axis before yaw. The shanks extend as lines so this metric is defined
    even when the tilted spacer itself would already hit the board.
    """
    if c.bend or c.miss:
        return None
    normals, radius = _bore(c)
    rotation = Rotation.from_euler('xz', [tilt_x_deg, yaw_deg], degrees=True).as_matrix()
    if rotation[2, 2] <= 1e-8:
        raise ValueError('Shanks must point down through the board')
    top = _corners(c, .5*c.width, 0.) @ rotation.T
    heights = np.array([0., -(LAND+THICK)])[:, None, None] - top[..., 2]
    slope = rotation[:2, 2]/rotation[2, 2]
    station = top[..., :2] + np.asarray(xy_mm) + heights[..., None]*slope
    offsets = station - _holes(rotation)[:, None, :]
    return float((radius - np.max(offsets @ normals.T))*1000.)


def static_limits(c):
    """One perturbation at a time, with zero play at the limiting position.

    tilt_x_centered_deg compensates translation to centre the shaft axis at
    mid-thickness, instead of pivoting at the top land as in tilt_x_deg.
    """
    center = section_margin_um(c)
    if center is None or center < 0.:
        return None

    def margin(x=0., y=0., yaw=0., tilt=0.):
        return section_margin_um(c, (x, y), yaw, tilt)

    def centered(angle):
        return margin(y=-.5*(LAND+THICK)*np.tan(np.deg2rad(angle)), tilt=angle)

    return dict(center_margin_um=center,
                axis_um=1000.*brentq(lambda d: margin(x=d), 0., 1.),
                diagonal_um=1000.*np.sqrt(2.)*brentq(lambda d: margin(d, d), 0., 1.),
                yaw_deg=brentq(lambda a: margin(yaw=a), 0., 30.),
                tilt_x_deg=brentq(lambda a: margin(tilt=a), 0., 60.),
                tilt_x_centered_deg=brentq(centered, 0., 60.))


def _bevel(c, xyz, rotation):
    """Compare the lowest tip's actual and predicted depth below the top land.

    Freeze lateral pose and orientation, then lower the rigid part vertically.
    At each bore facet, the first point outside the aperture is an edge/facet
    intersection on the chamfer. Intersect the sloped and upper perimeter edges.
    All tip faces must start inside their bores for this construction to apply.
    """
    if c.bend or c.miss or rotation[2, 2] < np.cos(np.deg2rad(1.5)):
        return None, None
    holes = _holes(rotation)
    normals, radius = _bore(c)
    # The measured depth uses the lowest *corner*, including tilt of the tip.
    bottom = _corners(c, .145, -TAIL) @ rotation.T
    shoulder = _corners(c, .5*c.width, -TAIL+TIP) @ rotation.T
    lowest = bottom[..., 2].min()
    depth = LAND - (xyz[2] + lowest)
    if depth < 0. or xyz[2] + shoulder[..., 2].max() < LAND:
        # For example a first load caused by dragging the part on withdrawal.
        return None, None

    def distances(vertices):
        return (vertices[..., :2] + xyz[:2] - holes[:, None, :]) @ normals.T - radius

    base, rim = distances(bottom), distances(shoulder)
    if np.any(base >= 0.) or np.all(rim < 0.):
        return float(depth*1000.), None

    def crossing(a, b, start, end):
        # A sloped edge is directed from its inner endpoint towards the wall.
        # Upper perimeter edges may cross a facet in either direction.
        valid = ((a <= 0.) & (b >= 0.)) | ((b <= 0.) & (a >= 0.))
        valid &= a != b
        t = np.divide(a, a-b, out=np.zeros_like(a), where=valid)
        z = start[..., None] + t*(end-start)[..., None]
        return float(np.min(z, where=valid, initial=np.inf))

    upper = shoulder[..., 2]
    hit = min(crossing(base, rim, bottom[..., 2], upper),
              crossing(rim, np.roll(rim, 1, axis=1), upper, np.roll(upper, 1, axis=1)))
    return float(depth*1000.), float((hit-lowest)*1000.) if np.isfinite(hit) else None


def metrology(s, raw):
    """Read native Meter rows, with pre-step pose and force for the same step.

    The first total normal load above 10 µN defines onset. Missing or bent pins,
    excessive tilt and contact outside the lead-in are outside the bevel model.
    Unavailable metrics use None. No observed contact gives first_contact=None.
    """
    raw = np.asarray(raw)
    if raw.ndim != 2 or raw.shape[1] != 32:
        raise ValueError('Expected an n by 32 ICSP Meter trace')
    c = s.c
    result = dict(static=static_limits(c), first_contact=None)
    loads = raw[:, 10:16].sum(axis=1)
    hits = np.flatnonzero(loads > 1.e-5)
    if not len(hits):
        return result
    i = hits[0]
    row = raw[i]
    xyz = c.R.T @ (row[1:4]*1000. - c.at)
    rotation = c.R.T @ Rotation.from_quat(np.roll(row[4:8], -1)).as_matrix()
    measured, predicted = _bevel(c, xyz, rotation)
    result['first_contact'] = dict(
        time_s=float(row[0]), pins=(np.flatnonzero(row[10:16] > 0.)+1).tolist(),
        normal_N=float(loads[i]),
        tilt_deg=float(np.rad2deg(np.arccos(np.clip(rotation[2, 2], -1., 1.)))),
        measured_depth_um=measured, predicted_depth_um=predicted,
        error_um=None if predicted is None else measured-predicted,
    )
    return result
