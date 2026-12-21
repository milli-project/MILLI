"""Calibrated RGB + proprioception baselines for sorting and recovery.

No simulator imports, seeds, object poses or planner state. The
nominal fixture dimensions and camera calibration are known.
"""
import numpy as np
from scipy import ndimage
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


class AmbiguousImage(ValueError):
    """No confident decision from this exposure. Hold instead of guessing."""


def project(pixels, calibration, height):
    """Intersect camera rays with a known horizontal plane, in PiPER base metres."""
    fx, fy, cx, cy = calibration["fx_fy_cx_cy"]
    rays = np.array([[(x-cx)/fx, (cy-y)/fy, -1] for y, x in pixels])
    rays = Rotation.from_quat(calibration["xyzw"]).apply(rays)
    eye = np.array(calibration["xyz_m"])
    return eye+rays*((height-.042-eye[2])/rays[:, 2:3])


def wrist_camera(port, tcp):
    """Compose mount-to-TCP and mount-to-camera calibration at a still exposure."""
    cam = port.calibration["cameras"]["wrist"]
    tool, = port.calibration["tcp"]
    rotation = Rotation.from_quat(tcp[3:])*Rotation.from_quat(tool["xyzw"]).inv()
    center = tcp[:3]+rotation.apply(np.array(cam["xyz_m"])-tool["xyz_m"])
    return dict(cam, xyz_m=center, xyzw=(rotation*Rotation.from_quat(cam["xyzw"])).as_quat())


def locate(image, calibration, nominal):
    """Recover the PCB from its four fiducials, then test each expected post."""
    r, g, b = np.moveaxis(image.astype(float), 2, 0)
    white = np.minimum(np.minimum(r, g), b) > 225
    labels, n = ndimage.label(white)
    ids = np.flatnonzero(np.bincount(labels.ravel()) >= 4)
    ids = ids[ids != 0]
    if len(ids) < 4:
        raise AmbiguousImage("Missing PCB fiducials")
    pixels = ndimage.center_of_mass(white, labels, ids)
    marks = project(pixels, calibration, .02806)
    distance = np.linalg.norm(marks[:, :2]-nominal, axis=1)
    marks = marks[np.argsort(distance)[:4]]
    # In the permitted +/-9 degree range the two +X marks remain on that edge.
    marks = marks[np.argsort(marks[:, 0])]
    axis = marks[2:].mean(axis=0)-marks[:2].mean(axis=0)
    center = marks.mean(axis=0)
    angle = np.arctan2(axis[1], axis[0])
    local = Rotation.from_euler("z", -angle)
    xy = local.apply(marks-center)[:, :2]
    if np.max(np.abs(np.abs(xy)-[.012, .008])) > .001:
        raise AmbiguousImage("Inconsistent PCB fiducials")
    gold = np.argwhere((r > 92) & (r > 1.25*g) & (g > 1.7*b))
    if not len(gold):
        raise AmbiguousImage("No visible contacts")
    points = local.apply(project(gold, calibration, .0359)-center)[:, :2]
    sites = np.array([(x, y) for y in (1, 0, -1) for x in (-.5, .5)])*.00254
    present = np.min(np.linalg.norm(points[:, None, :]-sites, axis=2), axis=0) < .00065
    center[2] = .016-.042
    return center, angle, int(present.sum())


def tray_center(image, calibration):
    r, g, b = np.moveaxis(image.astype(float), 2, 0)
    pixels = np.argwhere((g > 125) & (r < .2*g) & (b < .8*g))
    if len(pixels) < 50:
        raise AmbiguousImage("No visible sorting tray")
    face = project(pixels, calibration, .004)
    center = (face.min(axis=0)+face.max(axis=0))/2
    center[2] = .016-.042
    return center


def sockets(image, calibration):
    """Locate the white plug stripe and the green socket top independently."""
    r, g, b = np.moveaxis(image.astype(float), 2, 0)
    white = np.argwhere((r > 225) & (g > 225) & (b > 225))
    green = np.argwhere((g > 145) & (r < .3*g) & (b < .8*g))
    if len(white) < 3 or len(green) < 50:
        raise AmbiguousImage("Cannot localize both plug and socket")
    stripe = project(white, calibration, .06725).mean(axis=0)
    face = project(green, calibration, .026)
    # Minimum-area square after perspective correction. Exclude the chamfer
    # and the front wall by using only the illuminated horizontal surface.
    hull = face[ConvexHull(face[:, :2]).vertices, :2]
    angles = np.deg2rad(np.linspace(-7, 7, 281))
    axes = Rotation.from_euler("z", angles).as_matrix()[:, :2, :2]
    local = hull @ axes
    best = np.argmin(np.prod(np.ptp(local, axis=1), axis=1))
    bounds = local[best]
    center = axes[best] @ ((bounds.min(axis=0)+bounds.max(axis=0))/2)
    return stripe-[.009, 0, .01225], np.r_[center, .038-.042], angles[best]


def segment(start, end, duration, hz):
    """Interpolate base XYZ, yaw and jaw opening using quintic time scaling."""
    steps = max(1, round(duration*hz))
    for t in np.arange(1, steps+1)/steps:
        q = start+(end-start)*t**3*(10-15*t+6*t*t)
        yield np.r_[q[:3], 0., 0., np.sin(q[3]/2), np.cos(q[3]/2), q[-1]]


def make(port):
    """Original detector, retained for paired renderer comparisons."""
    return _make(port, sockets, tray_center, locate)


def make_cycles(port):
    """Photometric adaptation with the same controller and stop conditions."""
    from .socket_rgb import sockets as register
    from .inspection_rgb import tray_center as tray, locate as inspect
    return _make(port, register, tray, inspect)


def _make(port, register, tray, inspect):
    if port.action != "pose_base" or port.profile != "rgb_proprio":
        raise ValueError("Use pose_base and rgb_proprio")
    if port.task_id not in ("workshop/inspect", "workshop/recover"):
        raise ValueError("Choose inspect or recover")
    recovery = port.task_id == "workshop/recover"
    camera = port.calibration["cameras"]["head"]

    evidence = {}

    def routine(obs):
        current = np.r_[obs["tcp"][:3], 0., obs["gripper"]]

        def move(seconds, xyz, gap, angle=0.):
            nonlocal current
            target = np.r_[xyz, angle, gap]
            actions = list(segment(current, target, seconds, port.hz))
            current = target
            for i in range(0, len(actions), port.chunk):
                result = yield actions[i:i+port.chunk]
            return result

        if recovery:
            start, goal, heading = register(obs["images"]["head"], camera)
            angle = 0.
        else:
            heading = 0.
            goal = tray(obs["images"]["head"], camera)
            boards = []
            for j, y in enumerate((-.014, .058, .130)):
                # The scan uses the nominal rack, not the sampled board poses.
                scout = [.300, y-.032, .025]
                obs = yield from move(1.35 if not j else .62, scout, .008)
                earliest = obs["time_s"][0]+.12
                while obs["exposure_s"][0] < earliest:
                    obs = yield from move(.08, scout, .008)
                camera_pose = wrist_camera(port, obs["tcp"])
                boards.append(inspect(obs["images"]["wrist"], camera_pose, [.338, y]))
                evidence.setdefault("pin_counts", []).append(boards[-1][2])
            if sorted(n for _, _, n in boards) != [5, 6, 6]:
                raise AmbiguousImage("Ambiguous ICSP inspection")
            start, angle, _ = next(b for b in boards if b[2] == 5)
        evidence.update(start_m=start.tolist(), goal_m=goal.tolist(), yaw_rad=float(heading))
        yield from move(1.35, start+[0, 0, .05], .043, angle)
        yield from move(.5, start, .043, angle)
        obs = yield from move(.42, start, .020, angle)
        evidence["grasp_mm"] = float(obs["gripper"][0])*1000
        if .022 < obs["gripper"][0] < .026:
            safe_z = .040 if recovery else .036
            yield from move(.54, [*start[:2], safe_z], .020, angle)
            yield from move(1., [*goal[:2], safe_z], .020, heading)
            if recovery:
                yield from move(.60, [*goal[:2], .024], .020, heading)
                yield from move(.16, [*goal[:2], .024], .020, heading)
            seat = goal+[0, 0, .00035 if recovery else .0007]
            yield from move(3.70 if recovery else .84, seat, .020, heading)
            yield from move(.36, seat, .043, heading)
        while True:
            yield from move(.2, current[:3], current[-1], current[3])

    sequence = None

    def act(obs):
        nonlocal sequence
        try:
            if obs["time_s"][0] == 0:
                evidence.clear()
                sequence = routine(obs)
                return next(sequence)
            if sequence is not None:
                return sequence.send(obs)
        except AmbiguousImage as fault:
            evidence["abstention"] = str(fault)
            sequence = None
        return np.r_[obs["tcp"], obs["gripper"]]
    act.milli_diagnostics = lambda: dict(evidence)
    return act
