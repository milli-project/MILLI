"""Calibrated RGB + proprioception baselines for sorting and recovery.

No simulator imports, seeds, object poses or planner state. The
known PiPER riser height and part drawing define the pin plane and tray offset.
"""
import numpy as np
from scipy import ndimage
from scipy.spatial.transform import Rotation


def project(pixels, calibration, height):
    """Intersect camera rays with a known horizontal plane, in PiPER base metres."""
    fx, fy, cx, cy = calibration["fx_fy_cx_cy"]
    rays = np.array([[(x-cx)/fx, (cy-y)/fy, -1] for y, x in pixels])
    rays = Rotation.from_quat(calibration["xyzw"]).apply(rays)
    eye = np.array(calibration["xyz_m"])
    return eye+rays*((height-.042-eye[2])/rays[:, 2:3])


def locate(image, calibration):
    """Backproject gold blobs and use the two largest column gaps to group pins."""
    r, g, b = np.moveaxis(image.astype(float), 2, 0)
    mask = (r > 100) & (r > 1.25*g) & (g > 1.7*b)
    labels, n = ndimage.label(mask)
    centers = ndimage.center_of_mass(mask, labels, np.arange(1, n+1))
    if len(centers) != 11:
        raise ValueError(f"Expected eleven separated pins, detected {len(centers)}")
    # The visible shaft spans 29 to 36 mm above the bench.
    points = project(centers, calibration, .033)
    points = points[np.argsort(points[:, 1])]
    gaps = np.diff(points[:, 1])
    groups = np.split(points, np.sort(np.argsort(gaps)[-2:]+1))
    if sorted(map(len, groups)) != [3, 4, 4]:
        raise ValueError("Ambiguous pin grouping")
    # Min/max cancel the asymmetry from a missing corner.
    centers = np.array([(a.min(axis=0)+a.max(axis=0))/2 for a in groups])
    centers[:, 2] = .016-.042
    reject = next(i for i, group in enumerate(groups) if len(group) == 3)
    return centers[reject], centers[1]-[.104, 0, 0]


def sockets(image, calibration):
    """Locate the white plug stripe and the green socket top independently."""
    r, g, b = np.moveaxis(image.astype(float), 2, 0)
    white = np.argwhere((r > 225) & (g > 225) & (b > 225))
    green = np.argwhere((g > 145) & (r < .3*g) & (b < .8*g))
    if len(white) < 3 or len(green) < 50:
        raise ValueError("Cannot localize both plug and socket")
    stripe = project(white, calibration, .0675).mean(axis=0)
    face = project(green, calibration, .026)
    center = (face.min(axis=0)+face.max(axis=0))/2
    return stripe-[.009, 0, .0125], center+[0, 0, .012]


def make(port):
    if port.action != "pose_base" or port.profile != "rgb_proprio":
        raise ValueError("Use pose_base and rgb_proprio")
    if port.task_id not in ("workshop/inspect", "workshop/recover"):
        raise ValueError("Choose inspect or recover")
    recovery = port.task_id == "workshop/recover"
    commands = []
    grasp_end = 0

    def act(obs):
        nonlocal grasp_end
        if not commands:
            find = sockets if recovery else locate
            start, goal = find(obs["images"]["head"], port.calibration["cameras"]["head"])
            current = np.r_[obs["tcp"][:3], obs["gripper"]]
            pick = [(1.35, start+[0, 0, .05], .043), (.5, start, .043), (.42, start, .020)]
            grasp_end = sum(round(dt*port.hz) for dt, _, _ in pick)
            safe_z = .040 if recovery else .036
            seat = goal+[0, 0, .0007]
            carry = [(.54, [*start[:2], safe_z], .020), (1., [*goal[:2], safe_z], .020)]
            if recovery:
                # Let the lateral servo error decay 4 mm above the rim before
                # the slow final stroke. A fast descent can jam a tight fit.
                carry.append((.60, [*goal[:2], .024], .020))
            carry.extend([(1.55 if recovery else .84, seat, .020), (.36, seat, .043)])
            for seconds, xyz, jaw in pick+carry:
                target = np.r_[xyz, jaw]
                ticks = round(seconds*port.hz)
                for t in np.arange(1, ticks+1)/ticks:
                    q = current+(target-current)*t**3*(10-15*t+6*t*t)
                    commands.append(np.r_[q[:3], 0., 0., 0., 1., q[-1]])
                current = target
            commands.extend([commands[-1]]*port.horizon)
        i = round(obs["time_s"][0]*port.hz)
        # Never start a transfer on an empty or obstructed grasp.
        if i == grasp_end and not .022 < obs["gripper"][0] < .026:
            commands[grasp_end:] = [commands[grasp_end-1]]*port.horizon
        end = min(i+port.chunk, grasp_end) if i < grasp_end else i+port.chunk
        return commands[i:end]
    return act
